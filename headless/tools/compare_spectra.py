#!/usr/bin/env python3
"""Compare engine-sim recordings made with `engine-sim-bench --dyno`.

For each of the four steady-state dyno segments, computes 1/3-octave band
levels (40 Hz - 10 kHz) and reports how far each candidate deviates from the
reference recording (mean absolute dB difference across bands). Run two
reference recordings to see the run-to-run noise floor; candidates close to
that floor are perceptually very similar.

usage: compare_spectra.py REFERENCE.wav CANDIDATE.wav [CANDIDATE.wav ...]
"""

import sys
import wave

import numpy as np

SR = 44100
SEGMENTS = 4
SEG_LEN = 3.0
WINDOW = (1.2, 2.9)  # analysed part of each segment (s), skips the transition


def load(path):
    with wave.open(path, "rb") as w:
        assert w.getsampwidth() == 2 and w.getnchannels() == 1
        return np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).astype(np.float64) / 32768.0


def band_levels(x):
    n = 4096
    win = np.hanning(n)
    frames = [x[i:i + n] * win for i in range(0, len(x) - n, n // 2)]
    psd = np.mean([np.abs(np.fft.rfft(f)) ** 2 for f in frames], axis=0)
    freqs = np.fft.rfftfreq(n, 1 / SR)
    centers = 1000 * 2.0 ** (np.arange(-14, 11) / 3)  # ~40 Hz .. ~10 kHz
    levels = []
    for c in centers:
        lo, hi = c / 2 ** (1 / 6), c * 2 ** (1 / 6)
        m = (freqs >= lo) & (freqs < hi)
        levels.append(10 * np.log10(psd[m].sum() + 1e-20))
    return np.array(levels)


def analyse(path):
    x = load(path)
    out = []
    for s in range(SEGMENTS):
        a = int((s * SEG_LEN + WINDOW[0]) * SR)
        b = int((s * SEG_LEN + WINDOW[1]) * SR)
        seg = x[a:b]
        rms = 20 * np.log10(np.sqrt(np.mean(seg ** 2)) + 1e-12)
        silent = np.mean(seg == 0) > 0.01
        out.append((band_levels(seg), rms, silent))
    return out


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(1)

    ref = analyse(sys.argv[1])
    print(f"{'file':48s} " + " ".join(f"{'seg' + str(i):>13s}" for i in range(SEGMENTS)) + "   mean")
    print(f"{'':48s} " + " ".join(f"{'dB-dev (rms)':>13s}" for _ in range(SEGMENTS)))
    for path in sys.argv[2:]:
        cand = analyse(path)
        devs, cells = [], []
        for (rl, rr, _), (cl, cr, silent) in zip(ref, cand):
            d = float(np.mean(np.abs(cl - rl)))
            devs.append(d)
            cells.append(f"{d:5.1f} ({cr - rr:+4.1f}){'!' if silent else ' '}")
        print(f"{path[-48:]:48s} " + " ".join(f"{c:>13s}" for c in cells) + f"  {np.mean(devs):5.1f}")
    print("\n'!' = segment contains dropouts (zero samples)")


if __name__ == "__main__":
    main()
