#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The combining receiver (--combine, src/ale_combine.h) in the real programs, on synthetic audio.

  python3 -I tests/test_ale_combine.py MAKE_ALE_WAV ALE_RX ALE_MULTI ALE_LINK

The call is one word repeated 32 times (make_ale_wav --sound BOB ... 32), as a scanning call or
sounding repeats it. Scratch goes under $TMPDIR. Addresses are made-up test values.
"""
import json
import math
import random
import socket
import subprocess
import sys
import tempfile
import wave
from array import array
from pathlib import Path

GEN, RX, MULTI, LINK = sys.argv[1:5]
WEAK, STRONG = -10, 10  # dB in 3 kHz
SEEDS = (1, 2, 3)
ALL = ["--combine", "4,8,16"]


def call(path, snr, seed, words=32):
    subprocess.run([GEN, "--sound", "BOB", str(path), str(snr), str(words), str(seed)],
                   check=True, capture_output=True, timeout=60)
    return path


def pcm(path):
    with wave.open(str(path)) as f:
        return f.readframes(f.getnframes())


def rows(program, args, data=None):
    out = subprocess.run([program, *args], input=data, check=True, capture_output=True, timeout=120).stdout
    return out, [json.loads(line) for line in out.splitlines()]


def save(path, samples):
    with wave.open(str(path), "wb") as f:
        f.setparams((1, 2, 8000, 0, "NONE", ""))
        f.writeframes(array("h", samples).tobytes())
    return path


def check(cond, *what):
    if not cond:
        raise AssertionError(what)


def test_weak_call(tmp):
    """The per-word receiver misses it; each K hears it, marked."""
    for seed in SEEDS:
        wav = call(tmp / f"weak{seed}.wav", WEAK, seed)
        _, plain = rows(RX, [wav])
        check(not [r for r in plain if r["chars"] == "BOB"], "per-word heard it: not a weak call", seed, plain)
        for k in (4, 8, 16):
            _, got = rows(RX, ["--combine", str(k), wav])
            found = [r for r in got if r.get("combined")]
            check([(r["type"], r["chars"], r["combined"]) for r in found] == [("TIS", "BOB", k)], seed, k, got)


def test_off_and_strong(tmp):
    """Off: no line is marked. A call the per-word receiver hears: the option adds nothing."""
    for seed in SEEDS:
        wav = call(tmp / f"strong{seed}.wav", STRONG, seed)
        out, plain = rows(RX, [wav])
        check(plain and not any("combined" in r for r in plain), seed, plain)
        with_option, _ = rows(RX, [*ALL, wav])
        check(with_option == out, "the combining window's words after a heard call", seed, with_option[-600:])


def test_no_words(tmp):
    """Noise, silence, carriers on each ALE tone, and 8-FSK that is not ALE give no word."""
    rng = random.Random(7)
    noise = tmp / "noise.wav"
    subprocess.run([GEN, "--pad", "60", str(noise), "0", "0", "5"], check=True, capture_output=True, timeout=60)
    n = 8000 * 30
    inputs = {"noise": noise, "silence": save(tmp / "silence.wav", [0] * n)}
    for hz in range(750, 2501, 250):
        inputs[f"carrier {hz}"] = save(tmp / f"c{hz}.wav",
                                       [round(8000 * math.sin(2 * math.pi * hz * i / 8000)) for i in range(n // 3)])
    tones, phase = [], 0.0
    for _ in range(n // 64):
        hz = 750 + 250 * rng.randrange(8)
        for _ in range(64):
            tones.append(round(8000 * math.sin(phase)))
            phase += 2 * math.pi * hz / 8000
    inputs["random 8-FSK"] = save(tmp / "fsk.wav", tones)
    for name, wav in inputs.items():
        _, got = rows(RX, [*ALL, wav])
        check(not [r for r in got if r.get("combined")], name, got)


def test_multi(tmp):
    """ale-multi takes the option: one channel, the audio as I with no Q, at 16000 S/s."""
    audio = array("h", pcm(call(tmp / "multi.wav", WEAK, 1)))
    iq = array("h", bytes(8 * len(audio)))
    iq[0::4] = audio
    iq[2::4] = array("h", [(a + b) // 2 for a, b in zip(audio, audio[1:] + audio[-1:])])
    args = ["--rate", "16000", "--center-khz", "5000", "--stats-secs", "0", "--t0", "1000000000", "5000"]
    _, plain = rows(MULTI, args, iq.tobytes())
    check(not [r for r in plain if r["chars"] == "BOB"], plain)
    _, got = rows(MULTI, ["--combine", "16", *args], iq.tobytes())
    check([(r["type"], r["chars"], r.get("combined")) for r in got if r["chars"] == "BOB"] == [("TIS", "BOB", 16)],
          got)


def test_link(tmp):
    """ale-link logs the word and does nothing else with it."""
    audio = pcm(call(tmp / "link.wav", WEAK, 1))
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    args = [LINK, "--self", "JOE", "--control", f"127.0.0.1:{port}", "--rate", "8000"]
    for extra, want in (([], 0), (["--combine", "16"], 1)):
        p = subprocess.run(args + extra, input=audio, check=True, capture_output=True, timeout=120)
        log = p.stderr.decode()
        check(log.count("combined word TIS BOB K=16") == want, extra, log[-2000:])
        check("frame from" not in log and "tx start" not in log and not p.stdout.strip(b"\0"), extra, log[-2000:])


def test_bad_values(tmp):
    for bad in ("3", "32", "4,4", "4,", "", "all"):
        p = subprocess.run([RX, "--combine", bad, "-"], input=b"", capture_output=True, timeout=30)
        check(p.returncode == 2, bad, p.returncode)


if __name__ == "__main__":
    failed = 0
    with tempfile.TemporaryDirectory() as d:
        for name, test in list(globals().items()):
            if not name.startswith("test_"):
                continue
            try:
                test(Path(d))
                print("ok", name, flush=True)
            except Exception as e:  # noqa: BLE001 - every test is reported
                failed += 1
                print("FAIL", name, type(e).__name__, str(e)[:700], flush=True)
    sys.exit(1 if failed else 0)
