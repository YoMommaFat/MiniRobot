#!/usr/bin/env python3
"""Pi 5 power test: CPU load in steps (0-4 cores) while the PMIC input voltage, board power, temperature and
throttle flags are logged every second. Every line is written to disk at once, so the log survives a power loss.
Run with the robot stack stopped: sudo python3 power_test.py [sound]   Stop: Ctrl+C
With "sound" the speaker plays pink noise without pauses during the whole test (set the volume beforehand).
With "monitor" there is no load: only the input voltage and the throttle flags, as fast as possible, until Ctrl+C.
With "wifi" the same monitor runs while UDP packets are sent to the default gateway as fast as possible (Wi-Fi TX load).
Log: ~/power_test.log (after a shutdown: tail -30 ~/power_test.log)."""

import multiprocessing
import os
import re
import socket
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


def wifi_blast():
    """Sends 1400-byte UDP packets to the default gateway's discard port without pause: keeps the Wi-Fi transmitter busy."""
    gateway = re.search(r"default via (\S+)", subprocess.run(["ip", "route"], capture_output=True, text=True).stdout).group(1)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    data = bytes(1400)
    while True:
        try:
            sock.sendto(data, (gateway, 9))
        except OSError:
            time.sleep(0.001)  # send buffer full: the radio is saturated


def tx_bytes():
    with open("/sys/class/net/wlan0/statistics/tx_bytes") as f:
        return int(f.read())


def monitor(wifi=False):
    """Fast logging: EXT5V, throttle flags and Wi-Fi TX rate as often as vcgencmd allows, every line on disk at once."""
    blaster = None
    if wifi:
        blaster = multiprocessing.Process(target=wifi_blast, daemon=True)
        blaster.start()
    with open(LOG, "a", encoding="utf-8") as log:
        def write(line):
            print(line)
            log.write(line + "\n")
            log.flush()
            os.fsync(log.fileno())

        write(f"--- power monitor {time.strftime('%F %T')}{', Wi-Fi TX load' if wifi else ''} ---")
        write("time          EXT5V V  throttled  Wi-Fi TX Mbit/s")
        last_t, last_b = time.time(), tx_bytes()
        try:
            while True:
                ext5v = re.search(r"=([\d.]+)V", vc("pmic_read_adc", "EXT5V_V"))
                throttled = vc("get_throttled").strip().split("=")[-1]
                now, b = time.time(), tx_bytes()
                rate = (b - last_b) * 8 / 1e6 / max(now - last_t, 1e-3)
                last_t, last_b = now, b
                write(f"{time.strftime('%T', time.localtime(now))}.{int(now % 1 * 1000):03d}  "
                      f"{float(ext5v.group(1)) if ext5v else float('nan'):7.3f}  {throttled:>9}  {rate:15.1f}")
        except KeyboardInterrupt:
            write("--- stopped ---")
        finally:
            if blaster:
                blaster.terminate()


def main():
    if "monitor" in sys.argv[1:] or "wifi" in sys.argv[1:]:
        monitor(wifi="wifi" in sys.argv[1:])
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
