#!/usr/bin/env python3
"""Microphone test: guided 5 s stereo recordings, then a level table per channel.
Steps: silence, own motor noise, own speaker, speech at 0.5 / 1 / 2 m (normal and loud), whisper, direction (left, right, behind).
Run with the robot stack stopped (the ASR holds the microphone, the bridge the serial port): python3 mic_test.py
Results: ~/mic_test/<time>/ (WAV files and result.txt)."""

import os
import subprocess
import threading
import time
import wave

import numpy as np

RATE = 48000       # Hz, the sound card's own rate: no resampling in PipeWire
SECONDS = 5
CLIP = 32700       # |sample| at or above this counts as clipped (16-bit full scale is 32767)
MAX_LAG = 48       # samples (1 ms) searched for the left-right time difference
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
    """Per channel: peak and RMS in dBFS, clipped samples in percent; plus the left-right time difference."""
    with wave.open(path) as w:
        ch = w.getnchannels()
        data = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).reshape(-1, ch)
    chans = []
    for c in range(ch):
        s = data[:, c].astype(np.int32)
        rms = float(np.sqrt(np.mean(s.astype(np.float64) ** 2)))
        chans.append((dbfs(int(np.max(np.abs(s)))), dbfs(rms), 100.0 * np.mean(np.abs(s) >= CLIP)))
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


def main():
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

    noise = results["csend"][0]
    lines = ["felvétel     | csat. | csúcs dBFS | RMS dBFS | jel-zaj dB | határon % | B-J szint dB | késés µs",
             "-------------|-------|------------|----------|------------|-----------|--------------|---------"]
    for name, _, _ in STEPS:
        chans, identical, lag = results[name]
        level_diff = chans[0][1] - chans[1][1] if len(chans) == 2 else 0.0
        for c, (peak, rms, clipped) in enumerate(chans):
            snr = "" if name == "csend" else f"{rms - noise[c][1]:10.1f}"
            extra = f" | {level_diff:12.1f} | {lag:8.0f}" if c == 0 else " |              |"
            lines.append(f"{name:<13}| {'BJ'[c]:^5} | {peak:10.1f} | {rms:8.1f} | {snr:>10} | {clipped:9.3f}{extra}")
        if identical:
            lines.append(f"{'':<13}  (a két csatorna azonos: a PipeWire monóként veszi fel)")
    lines.append("B-J szint: a bal csatorna mennyivel hangosabb; késés: pozitív = a hang a bal mikrofonhoz ért előbb.")
    table = "\n".join(lines)
    print(table)
    with open(os.path.join(folder, "result.txt"), "w", encoding="utf-8") as f:
        f.write(table + "\n")
    print(f"\nFelvételek és táblázat: {folder}")


if __name__ == "__main__":
    main()
