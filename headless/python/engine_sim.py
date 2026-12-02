"""Python binding for the headless engine-sim library (libenginesim.so).

Dependency-free (ctypes + stdlib). Audio goes to `pw-play`/`aplay` through a
pipe by default, or to `sounddevice` if that package is installed.

    from engine_sim import EngineSim, AudioOutput

    with EngineSim.from_engine("assets/engines/atg-video-2/08_ferrari_f136_v8.mr",
                               preset="balanced") as sim, AudioOutput(sim):
        sim.ignition = True
        sim.starter = True
        ...
        sim.throttle = 0.7
"""

from __future__ import annotations

import ctypes
import os
import shutil
import subprocess
import tempfile
import threading
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
SAMPLE_RATE = 44100

# Cost presets. The physics thread must stay well below 100% of one core;
# see headless/README.md for measurements on a Raspberry Pi 5.
PRESETS = {
    "full": {},                                                  # engine script defaults
    "balanced": {"fluid_steps": 6, "frequency_scale": 0.8},       # ~35% cheaper, near-identical sound
    "fast": {"fluid_steps": 4, "frequency_scale": 0.8},           # ~50% cheaper, slight timbre change
}


class _Config(ctypes.Structure):
    _fields_ = [
        ("simulation_frequency", ctypes.c_int),
        ("simulation_frequency_scale", ctypes.c_double),
        ("fluid_simulation_steps", ctypes.c_int),
        ("max_impulse_samples", ctypes.c_int),
        ("target_latency", ctypes.c_double),
        ("frame_rate", ctypes.c_double),
        ("throttle_smoothing", ctypes.c_double),
        ("clutch_smoothing", ctypes.c_double),
        ("max_brake_deceleration", ctypes.c_double),
    ]


class _Stats(ctypes.Structure):
    _fields_ = [
        ("rpm", ctypes.c_double),
        ("vehicle_speed", ctypes.c_double),
        ("throttle", ctypes.c_double),
        ("brake", ctypes.c_double),
        ("gear", ctypes.c_int),
        ("simulation_frequency", ctypes.c_int),
        ("physics_us_per_step", ctypes.c_double),
        ("physics_load", ctypes.c_double),
        ("synth_latency", ctypes.c_double),
        ("underrun_samples", ctypes.c_longlong),
        ("samples_read", ctypes.c_longlong),
    ]


def _find_library() -> str:
    env = os.environ.get("ENGINE_SIM_LIB")
    if env:
        return env
    for d in ("build-headless", "headless/build", "build"):
        p = REPO_ROOT / d / "libenginesim.so"
        if p.exists():
            return str(p)
    raise FileNotFoundError(
        "libenginesim.so not found; build it with "
        "`cmake -S headless -B build-headless && cmake --build build-headless` "
        "or set ENGINE_SIM_LIB")


_lib = None


def _load():
    global _lib
    if _lib is not None:
        return _lib
    lib = ctypes.CDLL(_find_library())
    H = ctypes.c_void_p
    sig = {
        "es_default_config": (None, [ctypes.POINTER(_Config)]),
        "es_create": (H, [ctypes.c_char_p, ctypes.c_char_p, ctypes.POINTER(_Config)]),
        "es_destroy": (None, [H]),
        "es_last_error": (ctypes.c_char_p, []),
        "es_start": (ctypes.c_int, [H]),
        "es_stop": (None, [H]),
        "es_update": (None, [H, ctypes.c_double]),
        "es_simulate": (None, [H, ctypes.c_double]),
        "es_read_audio": (ctypes.c_int, [H, ctypes.POINTER(ctypes.c_int16), ctypes.c_int]),
        "es_audio_available": (ctypes.c_int, [H]),
        "es_set_throttle": (None, [H, ctypes.c_double]),
        "es_set_clutch": (None, [H, ctypes.c_double]),
        "es_set_brake": (None, [H, ctypes.c_double]),
        "es_set_starter": (None, [H, ctypes.c_int]),
        "es_set_ignition": (None, [H, ctypes.c_int]),
        "es_set_gear": (None, [H, ctypes.c_int]),
        "es_set_dyno": (None, [H, ctypes.c_int, ctypes.c_double]),
        "es_set_volume": (None, [H, ctypes.c_double]),
        "es_get_gear_count": (ctypes.c_int, [H]),
        "es_get_redline_rpm": (ctypes.c_double, [H]),
        "es_get_cylinder_count": (ctypes.c_int, [H]),
        "es_get_exhaust_count": (ctypes.c_int, [H]),
        "es_get_engine_name": (ctypes.c_char_p, [H]),
        "es_get_stats": (None, [H, ctypes.POINTER(_Stats)]),
    }
    for name, (res, args) in sig.items():
        fn = getattr(lib, name)
        fn.restype = res
        fn.argtypes = args
    _lib = lib
    return lib


class EngineSim:
    """One simulated engine + vehicle + transmission.

    Controls are plain attributes (thread-safe on the C++ side) and take
    effect on the next simulation batch (~4 ms).
    """

    def __init__(self, script: str | os.PathLike, es_dir: str | os.PathLike | None = None, *,
                 preset: str | None = None,
                 simulation_frequency: int = 0, frequency_scale: float = 0.0,
                 fluid_steps: int = 0, max_impulse_samples: int = 0,
                 target_latency: float = 0.0, frame_rate: float = 0.0,
                 throttle_smoothing: float = -1.0, clutch_smoothing: float = -1.0,
                 max_brake_deceleration: float = 0.0):
        lib = _load()
        opts = dict(PRESETS[preset]) if preset else {}
        explicit = dict(simulation_frequency=simulation_frequency, frequency_scale=frequency_scale,
                        fluid_steps=fluid_steps, max_impulse_samples=max_impulse_samples,
                        target_latency=target_latency, frame_rate=frame_rate)
        opts.update({k: v for k, v in explicit.items() if v})

        cfg = _Config()
        lib.es_default_config(ctypes.byref(cfg))
        cfg.simulation_frequency = int(opts.get("simulation_frequency", 0))
        cfg.simulation_frequency_scale = float(opts.get("frequency_scale", 0.0))
        cfg.fluid_simulation_steps = int(opts.get("fluid_steps", 0))
        cfg.max_impulse_samples = int(opts.get("max_impulse_samples", 0))
        # 30 ms keeps pedal response snappy; measured dropout-free on a Pi 5
        # down to 20 ms at the "balanced" preset (C default is 100 ms).
        cfg.target_latency = float(opts.get("target_latency", 0.03))
        cfg.frame_rate = float(opts.get("frame_rate", 0.0))
        cfg.throttle_smoothing = throttle_smoothing
        cfg.clutch_smoothing = clutch_smoothing
        cfg.max_brake_deceleration = float(max_brake_deceleration)  # m/s^2 at full brake, 0 = 1 g

        es_dir = Path(es_dir) if es_dir else REPO_ROOT / "es"
        self._h = lib.es_create(str(Path(script).resolve()).encode(), str(es_dir.resolve()).encode(),
                                ctypes.byref(cfg))
        if not self._h:
            raise RuntimeError(lib.es_last_error().decode())
        self._lib = lib
        self._started = False
        self._throttle = 0.0
        self._clutch = 1.0
        self._brake = 0.0
        self._starter = False
        self._ignition = False
        self._gear = -1

    @classmethod
    def from_engine(cls, engine_file: str | os.PathLike, **kwargs) -> "EngineSim":
        """Load an engine definition file (one that defines `public node main`),
        e.g. assets/engines/atg-video-2/08_ferrari_f136_v8.mr."""
        engine_file = Path(engine_file).resolve()
        with tempfile.NamedTemporaryFile("w", suffix=".mr", delete=False) as f:
            f.write(f'import "engine_sim.mr"\nimport "{engine_file.as_posix()}"\n\nmain()\n')
            path = f.name
        try:
            return cls(path, **kwargs)
        finally:
            os.unlink(path)

    # -- lifecycle ---------------------------------------------------------
    def start(self):
        """Run the simulation on a background C++ thread (no GIL involvement)."""
        if not self._started:
            self._lib.es_start(self._h)
            self._started = True

    def stop(self):
        if self._started:
            self._lib.es_stop(self._h)
            self._started = False

    def close(self):
        if self._h:
            self._lib.es_destroy(self._h)
            self._h = None

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, *exc):
        self.close()

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    def update(self, dt: float):
        """Manual stepping, as an alternative to start(). The simulated time
        follows audio consumption (+-10%), see es_update in engine_sim_api.h."""
        self._lib.es_update(self._h, dt)

    def simulate(self, seconds: float):
        """Offline stepping: exactly `seconds` of simulated time, as fast as
        possible, audio discarded. For tests and tuning; don't mix with start()."""
        self._lib.es_simulate(self._h, seconds)

    # -- audio -------------------------------------------------------------
    def read_audio_into(self, buf) -> int:
        """Fill a writable int16 buffer (array('h'), numpy int16, bytearray of
        even length, ...). Returns the number of real (non-padding) samples."""
        mv = memoryview(buf).cast("B")
        n = len(mv) // 2
        ptr = (ctypes.c_int16 * n).from_buffer(mv)
        return self._lib.es_read_audio(self._h, ptr, n)

    def audio_available(self) -> int:
        """Samples ready to read without zero padding."""
        return self._lib.es_audio_available(self._h)

    def read_audio(self, samples: int) -> bytes:
        """Return `samples` mono int16 little-endian samples @ 44.1 kHz."""
        buf = bytearray(samples * 2)
        self.read_audio_into(buf)
        return bytes(buf)

    # -- controls ----------------------------------------------------------
    @property
    def throttle(self) -> float:
        return self._throttle

    @throttle.setter
    def throttle(self, v: float):
        self._throttle = min(max(float(v), 0.0), 1.0)
        self._lib.es_set_throttle(self._h, self._throttle)

    @property
    def clutch(self) -> float:
        """Clutch pressure: 1 = engaged (pedal up), 0 = disengaged (pedal down)."""
        return self._clutch

    @clutch.setter
    def clutch(self, v: float):
        self._clutch = min(max(float(v), 0.0), 1.0)
        self._lib.es_set_clutch(self._h, self._clutch)

    @property
    def brake(self) -> float:
        """0..1; full brake decelerates at max_brake_deceleration (default 1 g)."""
        return self._brake

    @brake.setter
    def brake(self, v: float):
        self._brake = min(max(float(v), 0.0), 1.0)
        self._lib.es_set_brake(self._h, self._brake)

    @property
    def starter(self) -> bool:
        return self._starter

    @starter.setter
    def starter(self, on: bool):
        self._starter = bool(on)
        self._lib.es_set_starter(self._h, int(self._starter))

    @property
    def ignition(self) -> bool:
        return self._ignition

    @ignition.setter
    def ignition(self, on: bool):
        self._ignition = bool(on)
        self._lib.es_set_ignition(self._h, int(self._ignition))

    @property
    def gear(self) -> int:
        """-1 = neutral, 0 = first gear, ... gear_count-1."""
        return self._gear

    @gear.setter
    def gear(self, g: int):
        self._gear = min(max(int(g), -1), self.gear_count - 1)
        self._lib.es_set_gear(self._h, self._gear)

    def set_dyno(self, enabled: bool, rpm: float = 0.0):
        """Hold the engine at a fixed rpm (useful for testing)."""
        self._lib.es_set_dyno(self._h, int(enabled), float(rpm))

    def set_volume(self, volume: float):
        self._lib.es_set_volume(self._h, float(volume))

    # -- info --------------------------------------------------------------
    @property
    def gear_count(self) -> int:
        return self._lib.es_get_gear_count(self._h)

    @property
    def redline_rpm(self) -> float:
        return self._lib.es_get_redline_rpm(self._h)

    @property
    def cylinder_count(self) -> int:
        return self._lib.es_get_cylinder_count(self._h)

    @property
    def name(self) -> str:
        return self._lib.es_get_engine_name(self._h).decode()

    def stats(self) -> dict:
        s = _Stats()
        self._lib.es_get_stats(self._h, ctypes.byref(s))
        return {name: getattr(s, name) for name, _ in _Stats._fields_}

    @property
    def rpm(self) -> float:
        return self.stats()["rpm"]


class AudioOutput:
    """Streams an EngineSim to the default audio device on a Python thread.

    backend: "auto" (sounddevice if importable, else pw-play, else aplay),
             "sounddevice", "pw-play" or "aplay".
    The ctypes call releases the GIL, so this thread barely competes with the
    rest of the application.
    """

    def __init__(self, sim: EngineSim, backend: str = "auto", block: int = 256,
                 latency: float = 0.05, device: str | None = None):
        self.sim = sim
        self.block = block
        self.latency = latency
        self.device = device
        self.backend = self._pick(backend)
        self._stream = None
        self._proc = None
        self._thread = None
        self._run = False

    @staticmethod
    def _pick(backend):
        if backend != "auto":
            return backend
        try:
            import sounddevice  # noqa: F401
            return "sounddevice"
        except Exception:
            pass
        for exe in ("pw-play", "aplay"):
            if shutil.which(exe):
                return exe
        raise RuntimeError("no audio backend: install sounddevice, or pipewire/alsa-utils")

    def start(self):
        if self.backend == "sounddevice":
            import sounddevice as sd

            def cb(outdata, frames, _time, _status):
                self.sim.read_audio_into(outdata)

            self._stream = sd.RawOutputStream(samplerate=SAMPLE_RATE, channels=1, dtype="int16",
                                              blocksize=self.block, latency=self.latency,
                                              device=self.device, callback=cb)
            self._stream.start()
            return self

        if self.backend == "pw-play":
            cmd = ["pw-play", "--raw", "--format=s16", f"--rate={SAMPLE_RATE}", "--channels=1",
                   f"--latency={int(self.latency * SAMPLE_RATE)}"]
            if self.device:
                cmd.append(f"--target={self.device}")
            cmd.append("-")
        else:
            cmd = ["aplay", "-q", "-t", "raw", "-f", "S16_LE", "-r", str(SAMPLE_RATE), "-c", "1",
                   "-B", str(int(self.latency * 1e6))]
            if self.device:
                cmd += ["-D", self.device]
        self._proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, bufsize=0)
        try:
            # Keep the pipe small so it doesn't add ~0.7 s of latency.
            import fcntl
            fcntl.fcntl(self._proc.stdin, getattr(fcntl, "F_SETPIPE_SZ", 1031), 4096)
        except OSError:
            pass
        self._run = True
        self._thread = threading.Thread(target=self._pump, daemon=True)
        self._thread.start()
        return self

    def _pump(self):
        buf = bytearray(self.block * 2)
        while self._run:
            # Only forward real samples; padding would insert audible gaps.
            if self.sim.audio_available() < self.block:
                time.sleep(0.001)
                continue
            self.sim.read_audio_into(buf)
            try:
                self._proc.stdin.write(buf)      # blocks when the device buffer is full
            except (BrokenPipeError, ValueError):
                break

    def stop(self):
        if self._stream is not None:
            self._stream.stop()
            self._stream.close()
            self._stream = None
        if self._proc is not None:
            self._run = False
            if self._thread:
                self._thread.join(timeout=1)
            self._proc.stdin.close()
            self._proc.terminate()
            self._proc.wait(timeout=2)
            self._proc = None

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.stop()
