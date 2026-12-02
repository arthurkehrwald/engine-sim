# engine-sim on a Raspberry Pi 5: findings, optimization and integration

This document covers:
1. what was done to run the engine-sim audio simulation on a Raspberry Pi 5,
2. what was measured,
3. how to use the engine from a Python application,
4. known issues and pitfalls.

Build and usage commands are also in `README.md`, next to this file.

Test hardware: Raspberry Pi 5 with 4 GB RAM, Debian 13 (trixie), gcc 14.2,
stock clocks, PipeWire audio, and a Thrustmaster T80 on USB.

---------------------------------------------------------------------------

## 1. Summary

- **It works.** The physics and audio synthesis core runs in real time on a
  Pi 5. No graphics are needed, and the original UI is not used at all.
- **With the original settings, only some engines keep up.**
  - The 4- and 6-cylinder engines, the V10 and the 412 T2 V12 run without
    dropouts, but they use 72–92% of one CPU core. That is too close to the
    limit.
  - The V8s (GM LS, Ferrari F136), the Radial 9 and the Merlin V12 exceed one
    core and produce audible dropouts (0.25–3.6% of the audio).
- **Two settings control almost all of the cost.** Lowering both a little
  ("balanced" preset) brings every shipped engine down to 49–72% of one core,
  with zero dropouts. The sound change is small: about 1 dB or less at mid and
  high RPM on most engines, and up to about 2–4 dB at low RPM.
- **Pedal-to-sound latency can be lowered.** The simulation's internal buffer
  target went from 100 ms to 20–30 ms without dropouts.

---------------------------------------------------------------------------

## 2. Porting to Linux / ARM

The original project builds only on Windows with MSVC. The audio core itself
does not depend on Windows. The obstacles were in the build setup and in
compiler leniency. Section 4 lists everything that was changed.

What was done:

1. **New headless build (`headless/CMakeLists.txt`).** It compiles only:
   - the simulation core (`src/`),
   - the script compiler (`scripting/`),
   - the piranha script language,
   - the 2D constraint solver,
   - a new C API and a benchmark.

   It leaves out delta-studio (the DirectX engine), Discord, video capture
   and gtest.
2. **Boost replaced.** Piranha used Boost only for paths. `shim/piranha_path_std.cpp`
   replaces `piranha/src/path.cpp` using `std::filesystem`, so no Boost is
   needed.
3. **flex/bison not needed on the target.** The piranha parser is
   pre-generated in `generated/`, together with the matching `FlexLexer.h`
   (flex 2.7.9).
4. **MSVC-only constructs fixed for GCC:**
   - `__forceinline` and `__int64`: handled by a force-included compat
     header, `shim/msvc_compat.h`.
   - Missing standard includes: added by the same header.
   - Backslash include paths: fixed in two files.
   - Explicit template specializations at class scope: moved to namespace
     scope, or turned into plain overloads.
   - `extern constexpr` in headers (caused multiple-definition link errors):
     changed to `inline constexpr`.
   - A nested-struct default member initializer used in a default argument
     (GCC rejects this): replaced with a constructor.
   - Members named after their own type: accepted by passing
     `-Wno-changes-meaning`.
5. **Submodule patch applied automatically.** The two piranha header fixes
   are stored in `patches/piranha-gcc.patch`. CMake applies the patch at
   configure time if it isn't applied yet.
6. **No root access needed on the Pi.** Only the cmake binary was missing, so
   it was installed into a Python venv (`pip install cmake ninja`). No sudo
   was required.

The build takes about 30 s on the Pi 5 (`-j4`).

---------------------------------------------------------------------------

## 3. Optimization process and results

### 3.1 How cost was measured

`engine-sim-bench` runs exactly the pipeline a real app uses:
- the simulation thread,
- the synthesizer thread,
- a fake audio device that reads 512-sample blocks at 44.1 kHz in real time.

It drives a fixed scenario (crank until the engine catches, idle, full
throttle, lift off, part throttle, throttle blips) and reports:
- **physics thread load**: CPU time of the simulation thread divided by wall
  time. This is the number that matters.
- **process CPU**: all threads together.
- **dropouts**: samples the audio device asked for but didn't get. Any value
  above zero is audible.

### 3.2 Where the time goes

The work is split between two threads:
- **Physics thread:** single-threaded. It must stay below 100% of one core,
  or the audio drops out.
- **Synthesizer thread:** runs the convolution with the exhaust "impulse
  response". It uses about 10–25% of a *different* core, so it was never the
  bottleneck.

Profile of the physics thread on the Pi (Ferrari F136, sampled stack traces):

| Part | Share | Scales with |
|---|---|---|
| Gas dynamics (`CombustionChamber::flow`, `GasSystem::*`) | about 70% | `fluid_steps` (default 8) |
| Rigid-body constraint solver (Gauss-Seidel, sparse matrix ops) | about 27% | `simulation_frequency` |

`fluid_steps` is the number of gas-flow sub-steps per physics step.
`simulation_frequency` is the number of physics steps per simulated second,
set per engine script (5,000–20,000 Hz).

### 3.3 Things that did NOT help

| Attempt | Result |
|---|---|
| Link-time optimization (`-flto`) | ±2%, i.e. noise |
| `-fno-math-errno` | ±2% |
| `-ffast-math` for the whole build | ±2% |
| Shorter impulse response (`--ir 3000`) | Only cuts synthesizer-thread CPU, which runs on another core. Did not fix dropouts. |

`-mcpu=native` and `-O3` are kept as defaults. `-ffast-math` is applied only
to the convolution filter file, so its multiply-add loop vectorizes.
Conclusion: the physics cost is in the algorithm, not in the compiler output.
The practical lever is the settings above.

### 3.4 Measuring the effect on sound

To measure how the settings change the sound, the bench has a `--dyno` mode.
It holds the engine at 20/45/70/90% of redline, at 80% throttle, for 3 s each.

`tools/compare_spectra.py` compares two such recordings. It computes 1/3-octave
band levels in the steady part of each segment and reports the mean absolute
dB difference to a reference recording.

Calibration of the method:
- Two runs with identical settings match exactly (0.0 dB), because the
  simulation is deterministic.
- A 1% change in physics rate gives 0.1 dB. That is the effective noise floor.
- A deviation is real, but under about 1 dB is very hard to hear.

### 3.5 Measured results (Pi 5)

Physics thread load (average over the run):

| Engine (atg-video-2) | Stock rate | Stock settings | balanced | fast |
|---|---:|---|---:|---:|
| Subaru EJ25 (I4)     | 20000 Hz | 92% | 60% | 46% |
| 2JZ (I6)             | 10000 Hz | 72% | 50% | 45% |
| 60° V6               | 10000 Hz | 73% | 49% | 39% |
| GM LS (V8)           | 10000 Hz | 100%, 1.6% dropouts | 69% | 56% |
| Ferrari F136 (V8)    | 10000 Hz | 101%, 3.6% dropouts | 70% | 57% |
| Radial 9             |  7500 Hz | 101%, 1.8% dropouts | 72% | 60% |
| Lexus LFA (V10)      |  6500 Hz | 92% | 65% | 54% |
| Merlin (V12)         |  7000 Hz | 97%, 0.25% dropouts | 63% | 49% |
| Ferrari 412 T2 (V12) |  5000 Hz | 90% | 63% | 54% |

The presets:
- **balanced:** `fluid_steps=6`, physics rate × 0.8.
- **fast:** `fluid_steps=4`, physics rate × 0.8.

No dropouts with either preset on any engine. The Pi peaked at 48 °C with no
thermal throttling, without a fan running at full speed.

Sound deviation from stock settings (mean over segments / worst segment):

| Engine | balanced | fast |
|---|---|---|
| EJ25  | 0.3 / 0.5 dB | 0.6 / 1.3 dB |
| 2JZ   | 1.1 / 3.0 dB | 2.2 / 6.5 dB |
| LS    | 1.5 / 2.1 dB | 1.8 / 2.2 dB |
| F136  | 1.1 / 2.5 dB | 2.2 / 6.5 dB |
| V10   | 2.6 / 3.8 dB | 6.5 / 15 dB  |

What these numbers show:
- The worst segment is always the low-RPM one (20% of redline). Mid and high
  RPM stay within about 1 dB, except on the V10.
- **Engines differ in which knob they are sensitive to.**
  - GM LS: `fluid_steps=6` changes the sound by only 0.3 dB, but 8000 Hz
    instead of 10000 Hz changes it by 1.5 dB.
  - LFA V10: `fluid_steps=6` changes it by 1.3 dB, while 6000 Hz instead of
    6500 Hz changes it by only 0.7 dB.
- Engines whose scripts already use a low physics rate (V10, V12s) don't
  tolerate further rate reductions well.
- **Recommendation:** use "balanced" as a starting point. For the car you
  actually ship, try one knob at a time (section 3.6) and listen.

Latency: with the balanced preset, synthesizer latency targets of 50, 30 and
20 ms all ran without dropouts on the EJ25 and the F136. The Python binding
defaults to 30 ms. The C API default stays at the original 100 ms.

The recordings used for these numbers are on the Pi in
`~/engine-sim/out/*_{full,balanced,fast}.wav`.

### 3.6 Tuning a specific engine

```sh
B=./build-headless/engine-sim-bench
S=my_engine_main.mr        # imports engine_sim.mr + the engine file, calls main()
$B $S --es es --dyno --wav ref.wav                       # reference
$B $S --es es --dyno --fluid 6 --wav a.wav
$B $S --es es --dyno --freq 8000 --wav b.wav
python3 headless/tools/compare_spectra.py ref.wav a.wav b.wav   # sound change (needs numpy)
$B $S --es es --fluid 6 --freq 8000                      # real-time load + dropouts
```

Aim for a physics load of about 75% or less. That leaves room for OS
scheduling jitter and for the rest of your application.

---------------------------------------------------------------------------

## 4. Changes to the original sources

Main repository:

| File | Change |
|---|---|
| `src/synthesizer.cpp` | Removed the unused `delta.h` include (the only link to delta-studio); `std::fpclassify` |
| `src/piston_engine_simulator.cpp` | Removed `static double lastValveLift[8]`. It was write-only and wrote past the end of the array on engines with more than 8 cylinders (memory corruption on the V10/V12s). |
| `include/gas_system.h` | `Mix` gets a constructor instead of default member initializers |
| `include/constants.h`, `include/units.h` | `extern constexpr` → `inline constexpr` |
| `include/transmission.h` | Added `getGearCount()` |
| `scripting/include/compiler.h`, `scripting/src/compiler.cpp` | Added `addSearchPath()` so scripts load from any working directory |
| `scripting/include/channel_types.h` | Removed `extern` from template (specializations) |
| `scripting/include/object_reference_node.h` | Renamed a shadowing template parameter |
| `src/engine.cpp`, `src/connecting_rod.cpp` | Backslash include paths → forward slashes |

Submodule: `dependencies/submodules/piranha` (`patches/piranha-gcc.patch`,
two headers).

All of these are standard C++17 and should still build with MSVC, but the
Windows build was **not** re-tested.

New files: everything under `headless/`.

---------------------------------------------------------------------------

## 5. Using the engine from a Python app

### 5.1 Build

```sh
git submodule update --init dependencies/submodules/piranha \
    dependencies/submodules/simple-2d-constraint-solver dependencies/submodules/csv-io
cmake -S headless -B build-headless -DCMAKE_BUILD_TYPE=Release
cmake --build build-headless -j4
```

The result is `build-headless/libenginesim.so`. `engine_sim.py` finds it
automatically. If the library is somewhere else, set `ENGINE_SIM_LIB`.

### 5.2 Minimal app

```python
import sys, time
sys.path.insert(0, "/home/ferrari/engine-sim/headless/python")
from engine_sim import EngineSim, AudioOutput

sim = EngineSim.from_engine(
    "/home/ferrari/engine-sim/assets/engines/atg-video-2/08_ferrari_f136_v8.mr",
    preset="balanced")                 # or fluid_steps=6, simulation_frequency=8000, ...

with sim, AudioOutput(sim):            # starts sim thread + audio output; both stop on exit
    sim.ignition = True
    sim.starter = True
    t0 = time.monotonic()
    while True:
        now = time.monotonic()
        if sim.starter and now - t0 > 1.0 and sim.rpm > 550:
            sim.starter = False        # engine caught
        sim.throttle = read_pedal()    # 0..1
        time.sleep(0.005)
```

### 5.3 API overview (`engine_sim.EngineSim`)

| Member | Meaning |
|---|---|
| `EngineSim(script, es_dir=None, preset=..., simulation_frequency=, frequency_scale=, fluid_steps=, max_impulse_samples=, target_latency=, frame_rate=, max_brake_deceleration=)` | Load a complete `.mr` script (one that calls `main()`). |
| `EngineSim.from_engine(engine_file, **kw)` | Load an engine file that defines `public node main` (all files in `assets/engines/...`). |
| `start()` / `stop()` / `close()`, or `with sim:` | Background simulation thread. |
| `update(dt)` | Manual stepping instead of `start()`. Don't mix the two. Simulated time follows audio consumption (see section 6). |
| `simulate(seconds)` | Offline stepping: exactly `seconds` of simulated time, as fast as possible, audio discarded. For tests and tuning. |
| `throttle` | 0..1 |
| `brake` | 0..1. Full brake decelerates at `max_brake_deceleration` (constructor argument, m/s², default 9.81 = 1 g). |
| `clutch` | 1 = engaged (pedal up), 0 = disengaged |
| `gear` | -1 = neutral, 0 = 1st … `gear_count - 1` |
| `starter`, `ignition` | Booleans |
| `set_dyno(enabled, rpm)` | Hold the engine at a fixed rpm (testing) |
| `set_volume(v)` | Synthesizer output gain (default 1.0) |
| `rpm`, `stats()` | `stats()` returns rpm, vehicle_speed (m/s), throttle, brake, gear, simulation_frequency, physics_us_per_step, physics_load, synth_latency, underrun_samples, samples_read |
| `name`, `redline_rpm`, `cylinder_count`, `gear_count` | Engine info |
| `read_audio_into(buf)`, `read_audio(n)`, `audio_available()` | Pull mono int16 samples at 44.1 kHz yourself |

Setting a control is cheap and thread-safe: it stores a value that the
simulation applies on its next batch, about 4 ms later. Throttle (10 ms) and
clutch (1 ms) are smoothed to avoid clicks.

### 5.4 Audio output

`AudioOutput(sim, backend="auto", block=256, latency=0.05, device=None)` picks
a backend in this order:
1. **`sounddevice`**, if the package is installed. A callback pulls samples
   directly. This is the best option, but it needs `libportaudio2`, which is
   not installed on the Pi.
2. **`pw-play`**. Raw PCM is piped into PipeWire. Works on stock Raspberry Pi
   OS; this is what was tested.
3. **`aplay`**. Same as pw-play, but through ALSA.

If you already have an audio engine (e.g. you mix other sounds), skip
`AudioOutput`. Instead, call `sim.read_audio_into(int16_buffer)` from your
audio callback. It always fills the buffer, padding with zeros if the
simulation fell behind.

To change the volume: use `sim.set_volume()` for the engine only, or for the
whole system: `wpctl set-volume @DEFAULT_AUDIO_SINK@ 0.7`.

### 5.5 Threads and CPU budget

Your app adds two threads to its process:

| Thread | CPU use | Notes |
|---|---|---|
| Physics (C++) | 49–72% of a core with "balanced" | The critical one |
| Synthesizer (C++) | 10–25% of a core | |
| AudioOutput pump (Python, pipe backends only) | Negligible | |

None of them hold the Python GIL while working, so a busy Python main loop
won't stall the audio. Avoid keeping all four cores busy with other work.

### 5.6 The T80 example (`python/t80_demo.py`)

- Reads the wheel from hidraw. The report layout is the one found
  experimentally in `t80_test.py`.
- Controls: D-pad up = start/stop, buttons 5/4 = shift up/down, throttle
  pedal = throttle, brake pedal = brake (`--brake-decel` sets full-pedal
  deceleration). Steering is read but not used.
- Uses an automatic clutch, because the T80 has no clutch pedal.

Options:
- `--engine FILE` and `--preset` choose the car.
- `--simulate` runs a scripted drive without hardware.
- `--audio-device` picks the output.

---------------------------------------------------------------------------

## 6. Known issues and pitfalls

### Simulation / engine behaviour

- **The ignition is off by default.** Set `ignition = True` and run the
  starter until rpm > about 550.
- **Some engines need a little throttle to start.** Example: the 2JZ cranks
  to about 270 rpm and dies at closed throttle. The benchmark and the demo
  crank with 8–15% throttle for up to 4 s.
- **The Merlin V12 never started in the benchmark's cranking routine.** Its
  load figures are still valid, because they come from cranking. It probably
  needs a longer or different start sequence.
- **Braking is a simple force model.** It was added in the headless work: see
  `Vehicle::setBrakeForce` and `VehicleDragConstraint`. The brake is a force
  that only opposes motion, so it stops the car and holds it at 0 km/h, but
  never pushes it backward. There is no tire grip, wheel lock-up or ABS,
  because the simulation has no wheels. The whole car is one rotating mass.
  Tested on the GM LS from 49 km/h: full brake stops in 1.37 s (≈ 1 g), half
  brake in 2.72 s (≈ 0.5 g), and the car holds at exactly 0 km/h with no
  judder.
- **Braking in gear with the clutch engaged stalls the engine.** That is
  realistic. The automatic clutch in `t80_demo.py` prevents it: tested braking
  from 210 km/h in 5th, the engine settles at about 970 rpm.
- **Stalling.** In gear with the clutch engaged, the engine stalls when the
  car is slow. You need clutch logic: a real pedal, or the automatic clutch in
  `t80_demo.py`. Its parameters (`idle_rpm`, engage curve, 150 ms shift
  window) were only tested with the scripted drive, not with real driving.
- **The throttle value is the engine's "speed control" input**
  (`Engine::setSpeedControl`). It goes through the engine script's throttle
  model or governor, so it is not necessarily a linear throttle-plate angle.
- **Settings are fixed at creation.** To change `fluid_steps` or the physics
  rate, create a new `EngineSim`.
- **Several engines at once in one process are untested.** The script
  compiler uses a process-wide singleton (reset in `es_create`), and the
  synthesizer uses the global `rand()`.
- **Loading writes `error_log.log` to the current working directory** (the
  original compiler code does this). Look there when a script fails to load.

### Performance / real-time

- **Simulated time is slaved to audio consumption.** `Simulator::startFrame`
  (original code) runs up to 10% more or fewer physics steps per frame to keep
  the synthesizer input at `target_latency`. This is deliberate: the audio
  device is the master clock. Consequences:
  - If nobody reads audio, the latency stays above target and the physics
    **stops advancing** (the car freezes). An app must keep calling
    `read_audio_into` even while its audio output is down.
  - `update(dt)` does not simulate exactly `dt`. Use `simulate(seconds)` for
    deterministic offline runs. It switches the latency control off and
    discards the audio.
  - The synthesizer input is a 1 s ring buffer that silently wraps when full,
    so never step faster than real time without draining audio.

- **Driving in gear costs more than the benchmark shows.** The benchmark
  revs the engine in neutral. In the T80 demo's scripted drive (Ferrari F136,
  balanced preset), the physics load reached 69–80% while accelerating in gear,
  versus a 70% average in the benchmark. Still no dropouts, but it is at the
  edge of the recommended budget. Consider `fast` or per-engine tuning for
  V8s.
- **Physics load is the number to watch, not total CPU.** Stay at about 75%
  or less. The fixed preset numbers were measured with nothing else running.
  Heavy work on other cores, or a hot, throttled Pi, reduces the headroom.
- **Pedal-to-sound latency adds up from three parts:**
  1. the simulation buffer (`target_latency`, 30 ms in Python),
  2. the synthesizer's output buffer (up to 2000 samples ≈ 45 ms, hard-coded
     in `Synthesizer::renderAudio`),
  3. the audio device buffer (`AudioOutput(latency=0.05)`).

  That gives roughly 80–125 ms in total. Lowering the hard-coded 2000 would
  be the next step if it feels sluggish.
- **The `underrun_samples` statistic only counts gaps seen by
  `read_audio_into`.** With the pipe backends, the pump waits for real samples
  instead, so a starved simulation shows up as a PipeWire/ALSA underrun, not
  in this counter. The benchmark and `sounddevice` count correctly.
- **The first ~1 s after start has a short dropout while buffers fill.** The
  benchmark excludes it from its totals.

### Build

- **Build in Release mode** (the default in `headless/CMakeLists.txt`). The
  original code never frees some members whose destructors `assert()` they
  were freed, so a Debug build (asserts on) aborts at shutdown. Release only
  leaks a little memory per destroyed engine.
- **`-mcpu=native` is on by default.** A library built on the Pi won't run on
  other ARM CPUs, and one built on x86 won't run on older x86 CPUs. Use
  `-DES_NATIVE=OFF` for portable binaries.
- **`generated/` is tied to flex 2.7.9.** If you regenerate the parser with
  another flex version, also copy that version's `FlexLexer.h` into
  `generated/`, or compilation fails with "FlexLexer.h version mismatch".
- **The piranha patch is applied to the submodule's working tree**, so
  `git status` shows the submodule as modified. That is expected. If you
  update the submodule and the patch no longer applies, CMake stops with an
  error.
- **Don't exclude `build*` when copying the source tree** (e.g. with rsync).
  It also matches `piranha/include/build_settings.h`, and the build fails.
  Exclude only the build directory.
- **There are no build packages on the Pi without sudo.** cmake and ninja
  come from pip in a venv. Nothing else is needed: no Boost, flex, bison or
  PortAudio.

### Input (T80)

- **The wheel's hidraw node needs read access.** On this Pi it is owned by the
  `input` group, and the user is a member, so it works. On other systems you
  may need `sudo setfacl -m u:$USER:r /dev/hidrawN` (lost on re-plug) or a
  udev rule.
- **The wheel only sends reports when something changes.** Until the first
  input, the demo assumes the throttle is released.
- **The report layout comes from experiment** (`t80_test.py`). Other T80
  firmware or modes (e.g. PlayStation vs PC mode) may differ.

### Tooling

- **`valgrind` does not run on the development PC** (CachyOS glibc crashes it
  at startup), and the Pi has no `perf`. The profile in 3.2 came from sampling
  stack traces with `gdb` on the Pi. That is coarse (74 samples) but enough
  to rank the hot spots.
- **`pgrep -f` / `pkill -f` over SSH match the SSH shell's own command line.**
  Use `pidof engine-sim-bench` instead.
