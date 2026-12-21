# SPDX-License-Identifier: GPL-3.0-or-later
"""Check ALE file timing against generated samples, optionally compare an older reader."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile
import wave


def fixture(generator, path, snr, seed):
    slots = path.with_suffix(".txt")
    subprocess.run([generator, "--truth", slots, path, str(snr), "1", str(seed)],
                   capture_output=True, timeout=30, check=True)
    truth = [(int(n), word) for n, word in (line.split() for line in slots.read_text().splitlines())]
    if len(truth) != 4:
        raise AssertionError("fixture must have four words")
    with wave.open(str(path)) as f:
        if (f.getframerate(), f.getnchannels(), f.getsampwidth()) != (8000, 1, 2):
            raise AssertionError("invalid fixture PCM")
        return truth, f.readframes(f.getnframes())


def decode(decoder, path, audio, soft, raw):
    cmd = [decoder] + (["--soft"] if soft else [])
    if raw:
        data = subprocess.check_output([*cmd, "--raw", "-"], input=audio, timeout=30)
    else:
        with wave.open(str(path), "wb") as f:
            f.setparams((1, 2, 8000, 0, "NONE", ""))
            f.writeframes(audio)
        data = subprocess.check_output([*cmd, path], timeout=30)
    return [json.loads(line) for line in data.splitlines()]


def check_container(decoder, path):
    # A legal RIFF JUNK chunk can contain arbitrary bytes, even a second
    # recording. Only the silent data chunk is receiver input.
    with wave.open(str(path)) as f:
        call = f.readframes(f.getnframes())
    with wave.open(str(path), "wb") as f:
        f.setparams((1, 2, 8000, 0, "NONE", ""))
        f.writeframes(bytes(16000))
    silence = path.read_bytes()
    junk = b"JUNK" + len(call).to_bytes(4, "little") + call
    body = silence[8:] + junk
    path.write_bytes(b"RIFF" + len(body).to_bytes(4, "little") + body)
    if subprocess.check_output([decoder, path], timeout=30):
        raise AssertionError("decoded a word outside the WAV data chunk")
    # Odd PCM byte counts, declared data past RIFF and early EOF are failures.
    for broken in (silence[:-2], silence[:40] + (16002).to_bytes(4, "little") + silence[44:],
                   silence[:40] + (15999).to_bytes(4, "little") + silence[44:]):
        path.write_bytes(broken)
        if subprocess.run([decoder, path], capture_output=True, timeout=30).returncode != 1:
            raise AssertionError("accepted malformed WAV or crashed")
    result = subprocess.run([decoder, "--raw", "-"], input=bytes(129), capture_output=True, timeout=30)
    if result.returncode != 1:
        raise AssertionError("accepted an incomplete raw sample or crashed")


def word_data(rows):
    return [{k: v for k, v in row.items() if k not in ("t", "sample")} for row in rows]


def compare(generator, decoder, prior, path):
    errors = {"candidate": [], "prior": []}
    hits = dict.fromkeys(errors, 0)
    trials = 0
    # Shift the input within a 64-sample read block. The loss is a
    # 40-sample (5 ms) zero fill relative to the first word's true start.
    cases = [(0, 0), (19, 0)]
    fixtures = [(26, 16)]
    if prior:
        fixtures = [(snr, seed) for snr in (26, -3) for seed in (16, 17, 21, 33)]
        cases = [(0, None), (0, 0), (0, -40), (0, 40), (19, None), (55, None)]
    for snr, seed in fixtures:
        truth, original = fixture(generator, path, snr, seed)
        for shift, loss in cases:
            audio = bytearray(bytes(2 * shift) + original)
            if loss is not None:
                gap = truth[0][0] + shift - 3136 + loss
                audio[2 * gap:2 * (gap + 40)] = bytes(80)
            for soft in (False, True):
                case = snr, seed, shift, loss, soft
                rows = decode(decoder, path, audio, soft, shift != 0)
                if [r["word"] for r in rows] != [word for _, word in truth]:
                    raise AssertionError((case, "word sequence", rows))
                results = {"candidate": rows}
                if prior:
                    results["prior"] = decode(prior, path, audio, soft, shift != 0)
                    if word_data(results["prior"]) != word_data(rows):
                        raise AssertionError((case, "non-timing fields changed", results))
                for label, words in results.items():
                    for row, (end, _) in zip(words, truth):
                        delta = row["sample"] - (end + shift)
                        errors[label].append(delta)
                        if label == "candidate" and (abs(delta) > 32 or
                                abs(row["t"] - row["sample"] / 8000) > .000501):
                            raise AssertionError((case, "inaccurate word time", end + shift, row))
                    if loss is not None:
                        overlaps = [i for i, row in enumerate(words)
                                    if row["sample"] - 3136 < gap + 40 and gap < row["sample"]]
                        if label == "candidate" and overlaps != ([] if loss < 0 else [0]):
                            raise AssertionError((case, "gap attribution", overlaps))
                        if loss == 0:
                            hits[label] += int(0 in overlaps)
                trials += int(loss == 0)
    for label, program in (("candidate", decoder), ("prior", prior)):
        if program:
            offsets = errors[label]
            print(json.dumps(dict(reader=label, words=len(offsets), min_samples=min(offsets), max_samples=max(offsets),
                                  onset_hits=hits[label], onset_trials=trials,
                                  sha256=hashlib.sha256(program.read_bytes()).hexdigest()), sort_keys=True))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("generator", type=Path)
    parser.add_argument("decoder", type=Path)
    parser.add_argument("--compare", type=Path, help="also run the extended matrix with this prior ale-rx")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "call.wav"
        compare(args.generator, args.decoder, args.compare, path)
        check_container(args.decoder, path)
