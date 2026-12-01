#!/usr/bin/env python3
"""Drive engine-sim from a Thrustmaster T80 racing wheel.

    python3 t80_demo.py                         # wheel + pedals
    python3 t80_demo.py --engine assets/engines/atg-video-2/07_gm_ls.mr
    python3 t80_demo.py --simulate              # no hardware: scripted drive

Controls:
    D-pad up       start the engine (ignition on + crank); press again to switch off
    button 5       shift up   (neutral -> 1st -> ... )
    button 4       shift down (... -> 1st -> neutral)
    throttle       throttle
    brake          brake (full pedal = 1 g, see --brake-decel)

The T80 has no clutch pedal, so the demo uses an automatic clutch: it opens
when the engine drops toward idle (so you can brake to a stop in gear without
stalling and launch by pressing the throttle) and briefly during gear changes.

Input is read from the wheel's hidraw node (see t80_test.py for the report
layout), which is root-only by default:
    sudo setfacl -m u:$USER:r /dev/hidrawN
"""

from __future__ import annotations

import argparse
import math
import os
import select
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from engine_sim import REPO_ROOT, AudioOutput, EngineSim  # noqa: E402
from t80_test import find_node, pressed_buttons  # noqa: E402

DPAD_UP = 0


class T80:
    """Polls the T80's HID reports; tracks throttle and newly pressed buttons."""

    def __init__(self, node: str):
        try:
            self.fd = os.open(node, os.O_RDONLY | os.O_NONBLOCK)
        except PermissionError:
            sys.exit(f"No read access to {node}. Run:  sudo setfacl -m u:$USER:r {node}")
        self.throttle = 0.0
        self.brake = 0.0
        self.steer = 0.5
        self._buttons: set[int] = set()
        self._dpad_up = False
        self.pressed: list[int] = []     # buttons that went down since the last poll
        self.dpad_up_pressed = False

    def poll(self):
        self.pressed = []
        self.dpad_up_pressed = False
        while select.select([self.fd], [], [], 0)[0]:
            try:
                rep = os.read(self.fd, 64)
            except BlockingIOError:
                break
            if len(rep) < 49 or rep[0] != 1:
                continue
            self.steer = (rep[43] | rep[44] << 8) / 65535
            self.throttle = (65535 - (rep[45] | rep[46] << 8)) / 65535
            self.brake = (65535 - (rep[47] | rep[48] << 8)) / 65535

            buttons = set(pressed_buttons(rep))
            self.pressed += sorted(buttons - self._buttons)
            self._buttons = buttons

            dpad_up = (rep[5] & 0x0F) == DPAD_UP
            if dpad_up and not self._dpad_up:
                self.dpad_up_pressed = True
            self._dpad_up = dpad_up


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--engine", default=str(REPO_ROOT / "assets/engines/atg-video-2/08_ferrari_f136_v8.mr"))
    ap.add_argument("--preset", default="balanced", choices=["full", "balanced", "fast"])
    ap.add_argument("--device", help="hidraw node (default: autodetect)")
    ap.add_argument("--upshift", type=int, default=5, help="button number for shift up")
    ap.add_argument("--downshift", type=int, default=4, help="button number for shift down")
    ap.add_argument("--audio", default="auto", help="auto | sounddevice | pw-play | aplay")
    ap.add_argument("--audio-device", help="output device (pw-play target / aplay -D / sounddevice name)")
    ap.add_argument("--brake-decel", type=float, default=9.81,
                    help="deceleration at full brake in m/s^2 (default 9.81 = 1 g)")
    ap.add_argument("--simulate", action="store_true", help="scripted throttle instead of hardware")
    ap.add_argument("--seconds", type=float, default=0, help="exit after N seconds (0 = run forever)")
    args = ap.parse_args()

    wheel = None if args.simulate else T80(args.device or find_node())

    sim = EngineSim.from_engine(args.engine, preset=args.preset,
                                max_brake_deceleration=args.brake_decel)
    idle_rpm = 900.0
    print(f"{sim.name}: {sim.cylinder_count} cyl, redline {sim.redline_rpm:.0f} rpm, "
          f"{sim.gear_count} gears, physics {sim.stats()['simulation_frequency']} Hz")

    if wheel:
        print("D-pad up: start engine | button 5/4: shift up/down | Ctrl+C: quit")

    def start_engine(now):
        sim.ignition = True
        sim.starter = True
        return now

    with sim, AudioOutput(sim, backend=args.audio, device=args.audio_device):
        crank_start = start_engine(time.monotonic()) if not wheel else 0.0
        shift_until = 0.0
        t0 = last_print = time.monotonic()

        try:
            while True:
                now = time.monotonic()
                t = now - t0
                if args.seconds and t > args.seconds:
                    break

                if wheel:
                    wheel.poll()
                    throttle = wheel.throttle
                    sim.brake = wheel.brake
                    for code in wheel.pressed:
                        if code == args.upshift and sim.gear < sim.gear_count - 1:
                            sim.gear += 1
                            shift_until = now + 0.15
                        elif code == args.downshift and sim.gear > -1:
                            sim.gear -= 1
                            shift_until = now + 0.15
                    if wheel.dpad_up_pressed:
                        if sim.ignition and sim.rpm > 550:
                            sim.ignition = False          # engine running: switch off
                            sim.starter = False
                        else:
                            crank_start = start_engine(now)
                else:
                    # Scripted drive: launch in 1st, shift up through the gears,
                    # then brake to a stop from t = 16 s.
                    throttle = 0.0 if t < 3 or t > 16 else 0.5 + 0.5 * math.sin(t * 0.7) ** 2
                    sim.brake = 0.7 if t > 16 else 0.0
                    if t > 3 and sim.gear == -1:
                        sim.gear = 0
                    if (t < 16 and sim.gear >= 0 and sim.rpm > 0.85 * sim.redline_rpm
                            and sim.gear < sim.gear_count - 1 and now > shift_until + 0.5):
                        sim.gear += 1
                        shift_until = now + 0.15

                rpm = sim.rpm
                # Release the starter once the engine has caught (or after 4 s).
                if sim.starter and ((now - crank_start > 1.0 and rpm > 550) or now - crank_start > 4.0):
                    sim.starter = False

                # Automatic clutch: open near idle and while shifting.
                engage = min(max((rpm - idle_rpm * 1.1) / (idle_rpm * 0.8), 0.0), 1.0)
                if sim.gear < 0:
                    engage = 1.0
                if now < shift_until:
                    engage = 0.0
                sim.clutch = engage
                sim.throttle = max(throttle, 0.08 if sim.starter else 0.0)

                if now - last_print > 0.5:
                    s = sim.stats()
                    print(f"\rthr {throttle:4.2f}  brk {s['brake']:4.2f}  rpm {s['rpm']:6.0f}  gear {s['gear'] + 1 if s['gear'] >= 0 else 'N'}  "
                          f"{s['vehicle_speed'] * 3.6:5.1f} km/h  physics {100 * s['physics_load']:3.0f}%  "
                          f"dropouts {s['underrun_samples']}", end="", flush=True)
                    last_print = now
                time.sleep(0.005)
        except KeyboardInterrupt:
            pass
    print()


if __name__ == "__main__":
    main()
