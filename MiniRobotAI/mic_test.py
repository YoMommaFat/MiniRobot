#!/usr/bin/env python3
"""Microphone test: guided 5 s stereo recordings, then a level table per channel.
Steps: silence, own motor noise, own speaker, speech at 0.5 / 1 / 2 m (normal and loud), whisper, direction (left, right, behind).
Run with the robot stack stopped (the ASR holds the microphone, the bridge the serial port): python3 mic_test.py
Results: ~/mic_test/<time>/ (WAV files and result.txt).
Re-analysis of saved recordings without recording: python3 mic_test.py --analyse ~/mic_test/*"""

import os
import sys
import subprocess
import threading
import time
import wave

import numpy as np

RATE = 48000       # Hz, the sound card's own rate: no resampling in PipeWire
SECONDS = 5
CLIP = 32700       # |sample| at or above this counts as clipped (16-bit full scale is 32767)
MAX_LAG = 48       # samples (1 ms) searched for the left-right time difference
FRAME = 2400       # samples (50 ms) per level frame
NOISE_PCT = 10     # noise level: the quietest 10% of the frames (a single knock does not count)
SIGNAL_PCT = 80    # signal level: the loudest 20% of the frames (speech pauses do not count)
PORT = "/dev/ttyAMA0"
MOTOR_CMD = '{"cmd":"mot","val":[60,-60]}\n'  # slow turn on the spot, mm/s per wheel
SOUND = "/usr/share/sounds/alsa/Front_Center.wav"
STEPS = [          # (file name, instruction, action during the recording)
    ("csend", "Maradj csendben, a robot álljon.", None),
    ("motor", "Maradj csendben: a robot lassan forogni fog (tegyed szabad helyre).", "motor"),
    ("sajat_hang", "Maradj csendben: a robot hangot játszik le.", "sound"),
    ("normal_0.5m", "Beszélj NORMÁL hangon 0,5 m-ről, szemből, folyamatosan (például számolj).", None),
    ("hangos_0.5m", "Beszélj HANGOSAN 0,5 m-ről, szemből.", None),
    ("normal_1m", "Beszélj NORMÁL hangon 1 m-ről, szemből.", None),
    ("hangos_1m", "Beszélj HANGOSAN 1 m-ről, szemből.", None),
    ("normal_2m", "Beszélj NORMÁL hangon 2 m-ről, szemből.", None),
    ("hangos_2m", "Beszélj HANGOSAN 2 m-ről, szemből.", None),
    ("suttogas_1m", "SUTTOGJ 1 m-ről, szemből.", None),
    ("balrol_1m", "Beszélj NORMÁL hangon 1 m-ről, a robot BAL oldaláról (az ő balja).", None),
    ("jobbrol_1m", "Beszélj NORMÁL hangon 1 m-ről, a robot JOBB oldaláról (az ő jobbja).", None),
    ("hatulrol_1m", "Beszélj NORMÁL hangon 1 m-ről, a robot MÖGÜL.", None),
]


def dbfs(x):
    """Level relative to 16-bit full scale; 0 dBFS = the top of the range."""
    return 20 * np.log10(x / 32768) if x > 0 else -120.0


def lag_us(left, right):
    """Time difference between the channels in microseconds; positive: the sound reached the left microphone first."""
    a, b = left.astype(np.float64), right.astype(np.float64)
    n = len(a) - 2 * MAX_LAG
    best = max(range(-MAX_LAG, MAX_LAG + 1),
               key=lambda k: np.dot(a[MAX_LAG:MAX_LAG + n], b[MAX_LAG + k:MAX_LAG + k + n]))
    return best * 1e6 / RATE


def analyse(path):
    """Per channel: peak, noise and signal level in dBFS (from 50 ms frames), clipped samples in percent;
    plus the left-right time difference."""
    with wave.open(path) as w:
        ch = w.getnchannels()
        data = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).reshape(-1, ch)
    chans = []
    for c in range(ch):
        s = data[:, c].astype(np.int32)
        n = len(s) // FRAME
        frames = np.sqrt(np.mean(s[:n * FRAME].astype(np.float64).reshape(n, FRAME) ** 2, axis=1))
        noise = dbfs(float(np.percentile(frames, NOISE_PCT)))
        signal = dbfs(float(np.percentile(frames, SIGNAL_PCT)))
        chans.append((dbfs(int(np.max(np.abs(s)))), noise, signal, 100.0 * np.mean(np.abs(s) >= CLIP)))
    identical = ch == 2 and np.array_equal(data[:, 0], data[:, 1])
    lag = lag_us(data[:, 0], data[:, 1]) if ch == 2 and not identical else 0.0
    return chans, identical, lag


def motor_during(stop):
    """Sends the slow turn every 200 ms until stop is set (the firmware stops after 500 ms without it), then 0."""
    subprocess.run(["sudo", "stty", "-F", PORT, "115200", "raw", "-echo"], check=True)
    with open(PORT, "w") as port:
        while not stop.is_set():
            port.write(MOTOR_CMD)
            port.flush()
            time.sleep(0.2)
        port.write('{"cmd":"mot","val":[0,0]}\n')


def sound_during(stop):
    """Plays the test sound over and over until stop is set."""
    while not stop.is_set():
        subprocess.run(["aplay", "-q", "-D", "default", SOUND])


def record(path, action):
    stop = threading.Event()
    worker = None
    if action == "motor":
        worker = threading.Thread(target=motor_during, args=(stop,))
    elif action == "sound":
        worker = threading.Thread(target=sound_during, args=(stop,))
    if worker:
        worker.start()
        time.sleep(0.5)  # the motor or the sound is already running when the recording starts
    subprocess.run(["arecord", "-q", "-D", "default", "-f", "S16_LE", "-r", str(RATE), "-c", "2",
                    "-d", str(SECONDS), path], check=True)
    stop.set()
    if worker:
        worker.join()


def report(folder, results, out_name):
    """Prints the level table and saves it into the folder."""
    noise = results["csend"][0] if "csend" in results else None
    lines = ["felvétel     | csat. | csúcs dBFS | zaj dBFS | jel dBFS | jel-zaj dB | határon % | B-J szint dB | késés µs",
             "-------------|-------|------------|----------|----------|------------|-----------|--------------|---------"]
    for name, _, _ in STEPS:
        if name not in results:
            continue
        chans, identical, lag = results[name]
        level_diff = chans[0][2] - chans[1][2] if len(chans) == 2 else 0.0
        for c, (peak, nse, sig, clipped) in enumerate(chans):
            snr = "" if name == "csend" or noise is None else f"{sig - noise[c][1]:10.1f}"
            extra = f" | {level_diff:12.1f} | {lag:8.0f}" if c == 0 else " |              |"
            lines.append(f"{name:<13}| {'BJ'[c]:^5} | {peak:10.1f} | {nse:8.1f} | {sig:8.1f} | {snr:>10} | {clipped:9.3f}{extra}")
        if identical:
            lines.append(f"{'':<13}  (a két csatorna azonos: a PipeWire monóként veszi fel)")
    lines.append(f"zaj: a leghalkabb {NOISE_PCT}% 50 ms-os darab szintje; jel: a leghangosabb {100 - SIGNAL_PCT}% darabé; "
                 "jel-zaj: a jel a csend felvétel zajához képest.")
    lines.append("B-J szint: a bal csatorna mennyivel hangosabb; késés: pozitív = a hang a bal mikrofonhoz ért előbb.")
    table = "\n".join(lines)
    print(f"\n{folder}\n{table}")
    with open(os.path.join(folder, out_name), "w", encoding="utf-8") as f:
        f.write(table + "\n")


def reanalyse(folders):
    """Analyses saved recordings again with the current method."""
    for folder in folders:
        results = {name: analyse(os.path.join(folder, name + ".wav"))
                   for name, _, _ in STEPS if os.path.exists(os.path.join(folder, name + ".wav"))}
        if results:
            report(folder, results, "result_reanalysed.txt")


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "--analyse":
        reanalyse([os.path.expanduser(f) for f in sys.argv[2:] if os.path.isdir(os.path.expanduser(f))])
        return
    folder = os.path.expanduser(time.strftime("~/mic_test/%Y%m%d_%H%M%S"))
    os.makedirs(folder)
    print(f"Mikrofonmérés: {len(STEPS)} felvétel, egyenként {SECONDS} s. A robot rendszere ne fusson.\n")
    results = {}
    for name, text, action in STEPS:
        input(f"{text}\n  Enter, és indul a felvétel... ")
        path = os.path.join(folder, name + ".wav")
        record(path, action)
        results[name] = analyse(path)
        print("  kész\n")
    report(folder, results, "result.txt")
    print(f"\nFelvételek és táblázat: {folder}")


if __name__ == "__main__":
    main()
