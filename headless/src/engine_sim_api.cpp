#include "../include/engine_sim_api.h"
#include "wav_loader.h"

#include "../../include/simulator.h"
#include "../../include/piston_engine_simulator.h"
#include "../../include/engine.h"
#include "../../include/vehicle.h"
#include "../../include/transmission.h"
#include "../../include/exhaust_system.h"
#include "../../include/impulse_response.h"
#include "../../include/ignition_module.h"
#include "../../include/units.h"
#include "../../scripting/include/compiler.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <time.h>

namespace {
    thread_local std::string g_lastError;

    double threadCpuSeconds() {
        timespec ts;
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
        return ts.tv_sec + ts.tv_nsec * 1e-9;
    }
}

struct es_handle {
    Engine *engine = nullptr;
    Vehicle *vehicle = nullptr;
    Transmission *transmission = nullptr;
    Simulator *sim = nullptr;
    es_config cfg;
    std::string engineName;

    // Inputs written by the caller, consumed by the simulation thread.
    std::atomic<double> targetThrottle{0.0};
    std::atomic<double> targetClutch{1.0};
    std::atomic<double> brake{0.0};
    std::atomic<int> starter{0};
    std::atomic<int> ignition{0};
    std::atomic<int> pendingGear{INT_MIN};
    std::atomic<int> dynoEnabled{0};
    std::atomic<double> dynoRpm{0.0};
    std::atomic<double> volume{-1.0};

    // Smoothed values (simulation thread only).
    double throttle = 0.0;
    double clutch = 1.0;

    // Outputs.
    std::atomic<double> rpm{0.0};
    std::atomic<double> vehicleSpeed{0.0};
    std::atomic<double> appliedThrottle{0.0};
    std::atomic<double> appliedBrake{0.0};
    std::atomic<int> gear{-1};
    std::atomic<double> usPerStep{0.0};
    std::atomic<double> physicsLoad{0.0};
    std::atomic<long long> underruns{0};
    std::atomic<long long> samplesRead{0};

    std::mutex simMutex;
    std::thread thread;
    std::atomic<bool> running{false};
};

extern "C" {

void es_default_config(es_config *cfg) {
    cfg->simulation_frequency = 0;
    cfg->simulation_frequency_scale = 0.0;
    cfg->fluid_simulation_steps = 0;
    cfg->max_impulse_samples = 0;
    cfg->target_latency = 0.0;
    cfg->frame_rate = 0.0;
    cfg->throttle_smoothing = -1.0;
    cfg->clutch_smoothing = -1.0;
    cfg->max_brake_deceleration = 0.0;
}

const char *es_last_error(void) {
    return g_lastError.c_str();
}

es_handle *es_create(const char *script_path, const char *es_dir, const es_config *cfgIn) {
    es_config cfg;
    es_default_config(&cfg);
    if (cfgIn != nullptr) cfg = *cfgIn;
    if (cfg.target_latency <= 0) cfg.target_latency = 0.1;
    if (cfg.frame_rate <= 0) cfg.frame_rate = 240.0;
    if (cfg.throttle_smoothing < 0) cfg.throttle_smoothing = 0.01;
    if (cfg.clutch_smoothing < 0) cfg.clutch_smoothing = 0.001;
    if (cfg.max_brake_deceleration <= 0) cfg.max_brake_deceleration = 9.81;

    // The compiler's output is a process-wide singleton; clear stale results.
    *es_script::Compiler::output() = es_script::Compiler::Output();

    es_script::Compiler compiler;
    compiler.initialize();
    if (es_dir != nullptr && es_dir[0] != '\0') {
        std::string dir = es_dir;
        if (dir.back() != '/') dir += '/';
        compiler.addSearchPath(dir);
    }

    const bool compiled = compiler.compile(script_path);
    es_script::Compiler::Output output;
    if (compiled) output = compiler.execute();
    compiler.destroy();

    if (!compiled) {
        g_lastError = std::string("failed to compile ") + script_path + " (see error_log.log)";
        return nullptr;
    }

    if (output.engine == nullptr || output.vehicle == nullptr || output.transmission == nullptr) {
        g_lastError = "script did not define an engine, vehicle and transmission";
        return nullptr;
    }

    es_handle *h = new es_handle;
    h->cfg = cfg;
    h->engine = output.engine;
    h->vehicle = output.vehicle;
    h->transmission = output.transmission;
    h->engineName = h->engine->getName();

    h->sim = h->engine->createSimulator(h->vehicle, h->transmission);
    if (cfg.fluid_simulation_steps > 0) {
        if (auto *p = dynamic_cast<PistonEngineSimulator *>(h->sim)) {
            p->setFluidSimulationSteps(cfg.fluid_simulation_steps);
        }
    }

    h->engine->calculateDisplacement();
    int frequency = static_cast<int>(h->engine->getSimulationFrequency());
    if (cfg.simulation_frequency > 0) frequency = cfg.simulation_frequency;
    else if (cfg.simulation_frequency_scale > 0) {
        frequency = static_cast<int>(std::lround(frequency * cfg.simulation_frequency_scale));
    }
    h->sim->setSimulationFrequency(std::max(1000, frequency));
    h->sim->setTargetSynthesizerLatency(cfg.target_latency);

    Synthesizer::AudioParameters audioParams = h->sim->synthesizer().getAudioParameters();
    audioParams.inputSampleNoise = static_cast<float>(h->engine->getInitialJitter());
    audioParams.airNoise = static_cast<float>(h->engine->getInitialNoise());
    audioParams.dF_F_mix = static_cast<float>(h->engine->getInitialHighFrequencyGain());
    h->sim->synthesizer().setAudioParameters(audioParams);

    const unsigned int maxIr = cfg.max_impulse_samples > 0
        ? static_cast<unsigned int>(cfg.max_impulse_samples)
        : 10000U;
    for (int i = 0; i < h->engine->getExhaustSystemCount(); ++i) {
        ImpulseResponse *response = h->engine->getExhaustSystem(i)->getImpulseResponse();
        std::vector<int16_t> samples;
        std::string err;
        if (!loadWavMono16(response->getFilename(), &samples, &err)) {
            g_lastError = "impulse response: " + err;
            // Fall back to a unit impulse so the synthesizer is still usable.
            samples.assign(1, INT16_MAX);
        }

        const unsigned int n = std::min(static_cast<unsigned int>(samples.size()), maxIr);
        h->sim->synthesizer().initializeImpulseResponse(
            samples.data(), n, static_cast<float>(response->getVolume()), i);
    }

    h->sim->startAudioRenderingThread();
    return h;
}

static void applyControls(es_handle *h, double dt) {
    const double ts = dt / (dt + h->cfg.throttle_smoothing);
    h->throttle += (h->targetThrottle.load() - h->throttle) * ts;
    h->engine->setSpeedControl(h->throttle);

    const double cs = dt / (dt + h->cfg.clutch_smoothing);
    h->clutch += (h->targetClutch.load() - h->clutch) * cs;
    h->transmission->setClutchPressure(h->clutch);

    const double brake = h->brake.load();
    h->vehicle->setBrakeForce(brake * h->cfg.max_brake_deceleration * h->vehicle->getMass());
    h->appliedBrake = brake;

    h->sim->m_starterMotor.m_enabled = h->starter.load() != 0;
    h->engine->getIgnitionModule()->m_enabled = h->ignition.load() != 0;

    const int g = h->pendingGear.exchange(INT_MIN);
    if (g != INT_MIN) h->transmission->changeGear(g);

    const bool dyno = h->dynoEnabled.load() != 0;
    h->sim->m_dyno.m_enabled = dyno;
    h->sim->m_dyno.m_hold = dyno;
    h->sim->m_dyno.m_rotationSpeed = units::rpm(h->dynoRpm.load());

    const double vol = h->volume.exchange(-1.0);
    if (vol >= 0) {
        Synthesizer::AudioParameters p = h->sim->synthesizer().getAudioParameters();
        p.volume = static_cast<float>(vol);
        h->sim->synthesizer().setAudioParameters(p);
    }
}

static void runFrame(es_handle *h, double dt) {
    std::lock_guard<std::mutex> lock(h->simMutex);
    applyControls(h, dt);

    const double c0 = threadCpuSeconds();
    h->sim->startFrame(dt);
    const int steps = h->sim->simulationSteps();
    while (h->sim->simulateStep()) { /* void */ }
    h->sim->endFrame();
    const double cpu = threadCpuSeconds() - c0;

    if (steps > 0) {
        const double us = 1e6 * cpu / steps;
        h->usPerStep = h->usPerStep.load() * 0.95 + us * 0.05;
    }
    h->physicsLoad = h->physicsLoad.load() * 0.95 + (cpu / dt) * 0.05;

    h->rpm = h->engine->getRpm();
    h->vehicleSpeed = h->vehicle->getSpeed();
    h->appliedThrottle = h->throttle;
    h->gear = h->transmission->getGear();
}

int es_start(es_handle *h) {
    if (h->running) return 0;
    h->running = true;
    h->thread = std::thread([h] {
        using clock = std::chrono::steady_clock;
        const auto period = std::chrono::duration_cast<clock::duration>(
            std::chrono::duration<double>(1.0 / h->cfg.frame_rate));
        auto last = clock::now();
        auto next = last;
        while (h->running) {
            const auto now = clock::now();
            double dt = std::chrono::duration<double>(now - last).count();
            last = now;
            dt = std::clamp(dt, 1e-4, 0.05);

            runFrame(h, dt);

            next += period;
            const auto after = clock::now();
            if (next < after) next = after;   // fell behind: don't try to catch up
            std::this_thread::sleep_until(next);
        }
    });
    return 0;
}

void es_stop(es_handle *h) {
    if (!h->running) return;
    h->running = false;
    if (h->thread.joinable()) h->thread.join();
}

void es_update(es_handle *h, double dt) {
    runFrame(h, std::clamp(dt, 1e-4, 0.05));
}

void es_simulate(es_handle *h, double seconds) {
    const double timestep = h->sim->getTimestep();
    const double frame = 1.0 / h->cfg.frame_rate;
    std::vector<int16_t> discard(4096);

    h->sim->setLatencyControl(false);
    double remaining = seconds;
    while (remaining > 0.5 * timestep) {
        const double steps = std::max(1.0, std::round(std::min(frame, remaining) / timestep));
        const double dt = steps * timestep;
        runFrame(h, dt);
        remaining -= dt;

        // Keep the synthesizer's input (a 1 s ring buffer that silently wraps
        // around when full) small: drain the output so the renderer keeps
        // consuming input, and wait for it if it falls behind. The renderer
        // takes one chunk per input block and the latency is only updated at
        // the end of a block, so close an (empty) block on every iteration.
        for (;;) {
            while (h->sim->readAudioOutput(static_cast<int>(discard.size()), discard.data()) > 0) {
            }
            if (h->sim->getSynthesizerInputLatency() < 0.25) break;
            std::this_thread::sleep_for(std::chrono::microseconds(200));
            std::lock_guard<std::mutex> lock(h->simMutex);
            h->sim->endFrame();
        }
    }
    h->sim->setLatencyControl(true);
}

int es_read_audio(es_handle *h, int16_t *buffer, int samples) {
    const int n = h->sim->readAudioOutput(samples, buffer);
    h->samplesRead += samples;
    h->underruns += samples - n;
    return n;
}

int es_audio_available(es_handle *h) {
    Synthesizer &synth = h->sim->synthesizer();
    std::lock_guard<std::mutex> lock(synth.m_lock0);
    return static_cast<int>(synth.m_audioBuffer.size());
}

void es_set_throttle(es_handle *h, double v) { h->targetThrottle = std::clamp(v, 0.0, 1.0); }
void es_set_clutch(es_handle *h, double v) { h->targetClutch = std::clamp(v, 0.0, 1.0); }
void es_set_brake(es_handle *h, double v) { h->brake = std::clamp(v, 0.0, 1.0); }
void es_set_starter(es_handle *h, int enabled) { h->starter = enabled; }
void es_set_ignition(es_handle *h, int enabled) { h->ignition = enabled; }
void es_set_gear(es_handle *h, int gear) {
    h->pendingGear = std::clamp(gear, -1, h->transmission->getGearCount() - 1);
}
void es_set_dyno(es_handle *h, int enabled, double rpm) { h->dynoRpm = rpm; h->dynoEnabled = enabled; }
void es_set_volume(es_handle *h, double volume) { h->volume = std::max(0.0, volume); }

int es_get_gear_count(es_handle *h) { return h->transmission->getGearCount(); }
double es_get_redline_rpm(es_handle *h) { return units::toRpm(h->engine->getRedline()); }
int es_get_cylinder_count(es_handle *h) { return h->engine->getCylinderCount(); }
int es_get_exhaust_count(es_handle *h) { return h->engine->getExhaustSystemCount(); }
const char *es_get_engine_name(es_handle *h) { return h->engineName.c_str(); }

void es_get_stats(es_handle *h, es_stats *out) {
    out->rpm = h->rpm;
    out->vehicle_speed = h->vehicleSpeed;
    out->throttle = h->appliedThrottle;
    out->brake = h->appliedBrake;
    out->gear = h->gear;
    out->simulation_frequency = h->sim->getSimulationFrequency();
    out->physics_us_per_step = h->usPerStep;
    out->physics_load = h->physicsLoad;
    out->synth_latency = h->sim->getSynthesizerInputLatency();
    out->underrun_samples = h->underruns;
    out->samples_read = h->samplesRead;
}

void es_destroy(es_handle *h) {
    if (h == nullptr) return;
    es_stop(h);

    h->sim->endAudioRenderingThread();
    h->sim->releaseSimulation();
    delete h->sim;
    delete h->vehicle;
    delete h->transmission;
    h->engine->destroy();
    delete h->engine;
    delete h;
}

} /* extern "C" */
