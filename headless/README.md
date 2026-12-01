# engine-sim headless (Linux / Raspberry Pi 5)

A UI-less build of the engine-sim **physics + audio synthesis** core, with a C
API and a Python (ctypes) binding. It does not need delta-studio, DirectX,
Boost or flex/bison.

Findings, the optimization process, integration guide and known issues are in
[NOTES.md](NOTES.md).

```
headless/
  CMakeLists.txt          build (core + script compiler + C API + benchmark)
  include/engine_sim_api.h  C API
  src/                    C API implementation, WAV loader
  shim/                   std::filesystem replacement for Boost, MSVC compat header
  generated/              pre-generated piranha parser (flex 2.7.9 / bison 3.8.2)
  patches/                piranha portability patch (applied automatically by CMake)
  bench/bench.cpp         real-time benchmark / WAV recorder
  tools/compare_spectra.py  A/B sound comparison of --dyno recordings
  python/engine_sim.py    Python binding + audio output
  python/t80_demo.py      example: Thrustmaster T80 pedals/paddles -> engine sound
```

## Build

```sh
git submodule update --init dependencies/submodules/piranha \
    dependencies/submodules/simple-2d-constraint-solver dependencies/submodules/csv-io
# cmake >= 3.13 and g++ (on the Pi without sudo: python3 -m venv ~/v && ~/v/bin/pip install cmake ninja)
cmake -S headless -B build-headless -DCMAKE_BUILD_TYPE=Release
cmake --build build-headless -j4      # ~30 s on a Pi 5
```

The build uses `-mcpu=native`. To build for another machine, pass `-DES_NATIVE=OFF`.

## Python

```python
import time
from engine_sim import EngineSim, AudioOutput

sim = EngineSim.from_engine("assets/engines/atg-video-2/08_ferrari_f136_v8.mr",
                            preset="balanced")
with sim, AudioOutput(sim):           # sim thread + audio output thread
    sim.ignition = True
    sim.starter = True                # release once sim.rpm > ~550
    ...
    sim.throttle = 0.6                # 0..1, from your pedal
    sim.gear = 0                      # -1 = neutral, 0 = 1st ...
    sim.clutch = 1.0                  # 1 = engaged, 0 = pedal down
    sim.brake = 0.3                   # 0..1, full = 1 g (max_brake_deceleration=)
    print(sim.stats())                # rpm, vehicle_speed, physics_load, ...
```

The simulation runs on its own C++ thread, and the synthesizer runs on a second
one. Neither holds the GIL. `AudioOutput` uses `sounddevice` if it is installed.
Otherwise it pipes PCM into `pw-play` (PipeWire) or `aplay`, which works on a
stock Raspberry Pi OS with no extra packages. To use the samples in your own
audio pipeline, call `sim.read_audio_into(int16_buffer)` instead (mono, 44.1 kHz).

`python/t80_demo.py` is a runnable example with an automatic clutch and paddle
shifting. Use `--probe` to find your wheel's axis and button codes, and
`--simulate` to run it without hardware.

## Benchmark

```sh
./build-headless/engine-sim-bench SCRIPT.mr --es es [--freq N | --freq-scale X] [--fluid N] \
    [--ir N] [--latency S] [--wav out.wav] [--dyno]
```

It runs the real-time pipeline with a simulated 512-sample audio callback, and
prints physics load, process CPU and **dropouts**. Any dropout is an audible
glitch.

## Raspberry Pi 5 results

These were measured on a Pi 5 (4 GB, stock clocks, 48 °C peak, no throttling)
with `engine-sim-bench`, 12 s real-time runs (crank, idle, WOT, lift, part
throttle, blips).

The cost is almost all in the **physics thread**, which is single-threaded and
must stay below 100% of one core. The synthesizer (convolution reverb) runs on
a second core at about 10–25%. Profile of the physics thread: about 70% gas
dynamics, which scales with `fluid_steps`, and about 30% rigid-body solver,
which scales with `simulation_frequency`. LTO and `-ffast-math` gave no
measurable gain.

Physics thread load (average). Anything near or above 100% drops out.

| engine (atg-video-2)  | stock rate | full (stock)   | balanced | fast |
|-----------------------|-----------:|----------------|---------:|-----:|
| Subaru EJ25 (I4)      | 20000 Hz   | 92%            | 60%      | 46%  |
| 2JZ (I6)              | 10000 Hz   | 72%            | 50%      | 45%  |
| 60° V6                | 10000 Hz   | 73%            | 49%      | 39%  |
| GM LS (V8)            | 10000 Hz   | 100%, **1.6% dropouts** | 69% | 56% |
| Ferrari F136 (V8)     | 10000 Hz   | 101%, **3.6% dropouts** | 70% | 57% |
| Radial 9              |  7500 Hz   | 101%, **1.8% dropouts** | 72% | 60% |
| Lexus LFA (V10)       |  6500 Hz   | 92%            | 65%      | 54%  |
| Merlin (V12)          |  7000 Hz   | 97%, 0.25% dropouts | 63% | 49%  |
| Ferrari 412 T2 (V12)  |  5000 Hz   | 90%            | 63%      | 54%  |

Presets in `engine_sim.PRESETS`:
- `balanced`: fluid steps 6, physics rate × 0.8
- `fast`: fluid steps 4, physics rate × 0.8

With `balanced`, every engine had 0 dropouts, and the synthesizer latency
target could go down to 20 ms. The Python binding uses 30 ms instead of the
original 100 ms, so the pedal feels responsive.

### Sound change

`tools/compare_spectra.py` measures the mean 1/3-octave deviation against
stock settings on `--dyno` recordings held at 20/45/70/90% of redline. The
run-to-run noise floor is about 0.1 dB, because the simulation is
deterministic.

| engine | balanced (mean / worst segment) | fast |
|--------|------|------|
| EJ25   | 0.3 / 0.5 dB | 0.6 / 1.3 dB |
| 2JZ    | 1.1 / 3.0 dB | 2.2 / 6.5 dB |
| LS     | 1.5 / 2.1 dB | 1.8 / 2.2 dB |
| F136   | 1.1 / 2.5 dB | 2.2 / 6.5 dB |
| LFA V10| 2.6 / 3.8 dB | 6.5 / 15 dB  |

Changes are concentrated in the low-RPM segment. Mid and high RPM stay
within about 1 dB, except on the V10. Engines differ in which setting they are
sensitive to:
- LS: `--fluid 6` changes the sound by 0.3 dB, `--freq 8000` by 1.5 dB.
- LFA V10: `--fluid 6` changes it by 1.3 dB, `--freq 6000` by 0.7 dB.

So for the car you actually use, tune both settings with `--dyno` + `compare_spectra.py`
(and your ears), then pass them as `fluid_steps=` / `simulation_frequency=`.
