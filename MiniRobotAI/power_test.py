#!/usr/bin/env python3
"""Pi 5 power test: CPU load in steps (0-4 cores) while the PMIC input voltage, board power, temperature and
throttle flags are logged every second. Every line is written to disk at once, so the log survives a power loss.
Run with the robot stack stopped: sudo python3 power_test.py [sound]   Stop: Ctrl+C
With "sound" the speaker plays pink noise without pauses during the whole test (set the volume beforehand).
With "monitor" there is no load: only the input voltage and the throttle flags, as fast as possible, until Ctrl+C.
Log: ~/power_test.log (after a shutdown: tail -30 ~/power_test.log)."""

import multiprocessing
import os
import re
import subprocess
import sys
import time

STEP_S = 30            # seconds per load step
STEPS = [0, 1, 2, 3, 4]
LOG = os.path.expanduser("~{}/power_test.log".format(os.environ.get("SUDO_USER", "")))


def busy():
    """Keeps one core at 100%."""
    while True:
        pass


def vc(*args):
    return subprocess.run(["vcgencmd", *args], capture_output=True, text=True).stdout


def sample():
    """EXT5V input voltage, board power from the PMIC rails, SoC temperature, throttle flags, ARM clock."""
    adc = vc("pmic_read_adc")
    amps = dict(re.findall(r"(\S+)_A current\(\d+\)=([\d.]+)A", adc))
    volts = dict(re.findall(r"(\S+)_V volt\(\d+\)=([\d.]+)V", adc))
    ext5v = float(volts.get("EXT5V", "nan"))
    power = sum(float(a) * float(volts[n]) for n, a in amps.items() if n in volts)
    temp = re.search(r"([\d.]+)", vc("measure_temp")).group(1)
    throttled = vc("get_throttled").strip().split("=")[-1]
    clock = int(vc("measure_clock", "arm").strip().split("=")[-1]) // 1_000_000
    return ext5v, power, temp, throttled, clock


def start_sound():
    """Endless pink noise on the speaker, run as the desktop user (root has no access to the user's PipeWire)."""
    user, uid = os.environ.get("SUDO_USER"), os.environ.get("SUDO_UID")
    cmd = ["speaker-test", "-D", "default", "-c", "2", "-t", "pink", "-l", "0"]
    if user and uid:
        cmd = ["runuser", "-u", user, "--", "env", f"XDG_RUNTIME_DIR=/run/user/{uid}"] + cmd
    # no terminal for the child: sudo would switch the terminal to raw mode and break the table
    return subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def monitor():
    """Fast logging without load: EXT5V and throttle flags as often as vcgencmd allows, every line on disk at once."""
    with open(LOG, "a", encoding="utf-8") as log:
        def write(line):
            print(line)
            log.write(line + "\n")
            log.flush()
            os.fsync(log.fileno())

        write(f"--- power monitor {time.strftime('%F %T')} ---")
        write("time          EXT5V V  throttled")
        try:
            while True:
                ext5v = re.search(r"=([\d.]+)V", vc("pmic_read_adc", "EXT5V_V"))
                throttled = vc("get_throttled").strip().split("=")[-1]
                now = time.time()
                write(f"{time.strftime('%T', time.localtime(now))}.{int(now % 1 * 1000):03d}  "
                      f"{float(ext5v.group(1)) if ext5v else float('nan'):7.3f}  {throttled:>9}")
        except KeyboardInterrupt:
            write("--- stopped ---")


def main():
    if "monitor" in sys.argv[1:]:
        monitor()
        return
    workers = []
    sound = start_sound() if "sound" in sys.argv[1:] else None
    with open(LOG, "a", encoding="utf-8") as log:
        def write(line):
            print(line)
            log.write(line + "\n")
            log.flush()
            os.fsync(log.fileno())  # on disk before the next sample: survives a sudden power loss

        write(f"--- power test {time.strftime('%F %T')}: steps {STEPS} cores, {STEP_S} s each"
              f"{', with sound' if sound else ''} ---")
        write("time      cores  EXT5V V  power W  temp °C  throttled  ARM MHz")
        try:
            for cores in STEPS:
                while len(workers) < cores:
                    p = multiprocessing.Process(target=busy, daemon=True)
                    p.start()
                    workers.append(p)
                for _ in range(STEP_S):
                    ext5v, power, temp, throttled, clock = sample()
                    write(f"{time.strftime('%T')}  {cores:5d}  {ext5v:7.3f}  {power:7.2f}  {temp:>7}  {throttled:>9}  {clock:7d}")
                    time.sleep(1)
            write("--- finished without shutdown ---")
        except KeyboardInterrupt:
            write("--- stopped ---")
        finally:
            for p in workers:
                p.terminate()
            if sound:
                subprocess.run(["pkill", "-f", "speaker-test -D default -c 2 -t pink"])


if __name__ == "__main__":
    main()
