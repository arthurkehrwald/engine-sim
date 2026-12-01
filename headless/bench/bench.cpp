// Real-time benchmark for the headless engine-sim library.
//
// Runs the simulation on its background thread exactly as an application
// would, while a fake "audio device" thread pulls 512-sample blocks at
// 44.1 kHz. Reports dropouts (underruns) and CPU load, and optionally writes
// the produced audio to a WAV file.

#include "../include/engine_sim_api.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include <sys/resource.h>

static double processCpuSeconds() {
    rusage ru;
    getrusage(RUSAGE_SELF, &ru);
    return ru.ru_utime.tv_sec + ru.ru_utime.tv_usec * 1e-6 + ru.ru_stime.tv_sec + ru.ru_stime.tv_usec * 1e-6;
}

static void writeWav(const std::string &path, const std::vector<int16_t> &s) {
    std::ofstream f(path, std::ios::binary);
    auto u32 = [&](uint32_t v) { f.write(reinterpret_cast<const char *>(&v), 4); };
    auto u16 = [&](uint16_t v) { f.write(reinterpret_cast<const char *>(&v), 2); };
    const uint32_t bytes = static_cast<uint32_t>(s.size() * 2);
    f.write("RIFF", 4); u32(36 + bytes); f.write("WAVE", 4);
    f.write("fmt ", 4); u32(16); u16(1); u16(1); u32(44100); u32(44100 * 2); u16(2); u16(16);
    f.write("data", 4); u32(bytes);
    f.write(reinterpret_cast<const char *>(s.data()), bytes);
}

static void usage() {
    std::fprintf(stderr,
        "usage: engine-sim-bench SCRIPT.mr [options]\n"
        "  --es DIR         path to engine-sim 'es' directory\n"
        "  --freq N         physics steps per second (default: engine's value)\n"
        "  --freq-scale X   multiply the engine's own physics rate by X\n"
        "  --fluid N        fluid sub-steps per physics step (default 8)\n"
        "  --ir N           max impulse response samples (default 10000)\n"
        "  --latency S      synthesizer target latency in seconds (default 0.1)\n"
        "  --seconds S      run time (default 14)\n"
        "  --wav FILE       write produced audio to FILE\n"
        "  --dyno           steady-state scenario: dyno holds 20/45/70/90%% of\n"
        "                   redline for 3 s each at 80%% throttle (for A/B tests)\n");
}

int main(int argc, char **argv) {
    if (argc < 2) { usage(); return 1; }

    const char *script = argv[1];
    std::string esDir;
    std::string wavPath;
    double seconds = 14.0;
    bool dynoScenario = false;
    es_config cfg;
    es_default_config(&cfg);

    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> const char * {
            if (i + 1 >= argc) { usage(); std::exit(1); }
            return argv[++i];
        };
        if (a == "--es") esDir = next();
        else if (a == "--freq") cfg.simulation_frequency = std::atoi(next());
        else if (a == "--freq-scale") cfg.simulation_frequency_scale = std::atof(next());
        else if (a == "--fluid") cfg.fluid_simulation_steps = std::atoi(next());
        else if (a == "--ir") cfg.max_impulse_samples = std::atoi(next());
        else if (a == "--latency") cfg.target_latency = std::atof(next());
        else if (a == "--seconds") seconds = std::atof(next());
        else if (a == "--wav") wavPath = next();
        else if (a == "--dyno") { dynoScenario = true; seconds = 12.0; }
        else { usage(); return 1; }
    }

    es_handle *h = es_create(script, esDir.empty() ? nullptr : esDir.c_str(), &cfg);
    if (h == nullptr) {
        std::fprintf(stderr, "error: %s\n", es_last_error());
        return 1;
    }
    if (es_last_error()[0] != '\0') std::fprintf(stderr, "warning: %s\n", es_last_error());

    es_stats st;
    es_get_stats(h, &st);
    std::printf("engine: %s | cylinders: %d | exhausts: %d | redline: %.0f rpm | freq: %d Hz\n",
        es_get_engine_name(h), es_get_cylinder_count(h), es_get_exhaust_count(h),
        es_get_redline_rpm(h), st.simulation_frequency);

    es_set_ignition(h, 1);
    es_start(h);

    // Fake audio device: 512-sample callbacks at 44.1 kHz.
    std::atomic<bool> run{true};
    std::vector<int16_t> recorded;
    recorded.reserve(static_cast<size_t>(44100 * (seconds + 1)));
    std::thread audio([&] {
        const int block = 512;
        int16_t buf[block];
        auto next = std::chrono::steady_clock::now();
        const auto period = std::chrono::microseconds(block * 1000000LL / 44100);
        while (run) {
            next += period;
            std::this_thread::sleep_until(next);
            es_read_audio(h, buf, block);
            recorded.insert(recorded.end(), buf, buf + block);
        }
    });

    const double redline = es_get_redline_rpm(h);
    const auto t0 = std::chrono::steady_clock::now();
    const double cpu0 = processCpuSeconds();
    long long underrunBase = 0, readBase = 0;
    double maxRpm = 0;
    double tStart = -1.0;   // time the engine caught; scenario runs relative to it
    double loadSum = 0, loadPeak = 0;
    int loadCount = 0;
    int lastReport = -1;
    double lastCpu = cpu0;
    long long lastUnderrun = 0;
    std::printf("  t  phase        throttle    rpm  phys_us/step  phys_load  proc_cpu  synth_lat  dropouts\n");

    while (true) {
        const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        if (t >= seconds) break;

        // Scenario: crank, idle, full-throttle rev, lift, part throttle, blips.
        const char *phase;
        if (dynoScenario) {
            static const double fractions[] = { 0.2, 0.45, 0.7, 0.9 };
            static const char *names[] = { "dyno20", "dyno45", "dyno70", "dyno90" };
            const int seg = std::min(3, static_cast<int>(t / 3.0));
            phase = names[seg];
            es_set_dyno(h, 1, fractions[seg] * redline);
            es_set_throttle(h, 0.8);
        }
        else if (tStart < 0) {
            phase = "crank";
            es_set_starter(h, 1);
            es_set_throttle(h, 0.15);
            es_get_stats(h, &st);
            if ((t > 1.0 && st.rpm > 550) || t > 4.0) { tStart = t; es_set_starter(h, 0); }
        }
        else {
            const double u = t - tStart + 1.5;   // keep the original phase timings
            if (u < 3.5)       { phase = "idle";    es_set_throttle(h, 0.0); }
            else if (u < 6.0)  { phase = "wot";     es_set_throttle(h, 1.0); }
            else if (u < 8.0)  { phase = "lift";    es_set_throttle(h, 0.0); }
            else if (u < 11.0) { phase = "part";    es_set_throttle(h, 0.35); }
            else               { phase = "blips";   es_set_throttle(h, std::fmod(u, 0.6) < 0.2 ? 1.0 : 0.0); }
        }

        // Simple rev limiter so the test doesn't over-rev in neutral.
        es_get_stats(h, &st);
        if (!dynoScenario && st.rpm > redline) es_set_throttle(h, 0.0);
        if (tStart >= 0 || dynoScenario) maxRpm = std::max(maxRpm, st.rpm);

        if (t >= 1.0 && underrunBase == 0) { underrunBase = st.underrun_samples; readBase = st.samples_read; if (!underrunBase) underrunBase = -1; }

        const int sec = static_cast<int>(t);
        if (sec != lastReport) {
            const double cpu = processCpuSeconds();
            const double procLoad = lastReport < 0 ? 0 : (cpu - lastCpu);
            if (t >= 2.0) {
                loadSum += st.physics_load; ++loadCount;
                loadPeak = std::max(loadPeak, st.physics_load);
            }
            std::printf("%3d  %-10s  %6.2f  %7.0f  %10.2f  %9.0f%%  %7.0f%%  %7.0f ms  %8lld\n",
                sec, phase, st.throttle, st.rpm, st.physics_us_per_step,
                100 * st.physics_load, 100 * procLoad, 1000 * st.synth_latency,
                st.underrun_samples - lastUnderrun);
            std::fflush(stdout);
            lastCpu = cpu;
            lastUnderrun = st.underrun_samples;
            lastReport = sec;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const double cpu = processCpuSeconds() - cpu0;
    run = false;
    audio.join();
    es_get_stats(h, &st);
    es_destroy(h);

    if (underrunBase < 0) underrunBase = 0;
    const long long steadyUnderruns = st.underrun_samples - underrunBase;
    const long long steadyRead = st.samples_read - readBase;
    std::printf("\nSUMMARY freq=%d fluid=%d ir=%d latency=%.3f: physics thread avg %.0f%% peak %.0f%%, "
                "process CPU %.0f%% of one core, max rpm %.0f, dropouts after warm-up: %lld samples (%.2f%%)\n",
        st.simulation_frequency, cfg.fluid_simulation_steps ? cfg.fluid_simulation_steps : 8,
        cfg.max_impulse_samples ? cfg.max_impulse_samples : 10000,
        cfg.target_latency ? cfg.target_latency : 0.1,
        loadCount ? 100 * loadSum / loadCount : 0.0, 100 * loadPeak,
        100 * cpu / wall, maxRpm, steadyUnderruns,
        steadyRead > 0 ? 100.0 * steadyUnderruns / steadyRead : 0.0);

    if (!wavPath.empty()) {
        writeWav(wavPath, recorded);
        std::printf("wrote %s\n", wavPath.c_str());
    }
    return 0;
}
