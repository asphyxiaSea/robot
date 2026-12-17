#!/usr/bin/env python3
"""Synthesize a Chinese WAV with the local AISHELL3 model."""

import argparse
from pathlib import Path
from time import perf_counter

import soundfile

from aishell3 import Aishell3, MODEL_NAME


WORKSPACE = Path(__file__).resolve().parents[1]
MODEL_DIR = WORKSPACE.parents[1] / "data" / "models" / "tts" / MODEL_NAME


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("text", help="Chinese text to synthesize")
    parser.add_argument("--speaker", type=int, default=10, help="AISHELL3 speaker ID")
    parser.add_argument("--output", type=Path, default=WORKSPACE / "demo.wav")
    args = parser.parse_args()
    if not args.text.strip():
        parser.error("text must not be empty")

    try:
        tts = Aishell3(MODEL_DIR, speaker=args.speaker)
        started = perf_counter()
        audio = tts.generate(args.text)
        elapsed = perf_counter() - started
    except (OSError, ValueError, RuntimeError) as exc:
        parser.error(str(exc))

    soundfile.write(args.output, audio.samples, audio.sample_rate, subtype="PCM_16")
    duration = len(audio.samples) / audio.sample_rate
    print(f"{args.output} | {audio.sample_rate} Hz | {duration:.2f} s | synthesis {elapsed:.2f} s")


if __name__ == "__main__":
    main()
