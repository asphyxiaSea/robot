"""Shared AISHELL3 model loader for the CLI and HTTP service."""

from pathlib import Path

import sherpa_onnx


MODEL_NAME = "vits-icefall-zh-aishell3"
RULE_FILES = ("phone.fst", "date.fst", "number.fst", "new_heteronym.fst")


class Aishell3:
    def __init__(self, model_dir, speaker=10, num_threads=2):
        model_dir = Path(model_dir).expanduser()
        if num_threads < 1:
            raise ValueError("num_threads must be at least 1")

        for name in ("model.onnx", "lexicon.txt", "tokens.txt"):
            path = model_dir / name
            if not path.is_file():
                raise FileNotFoundError(f"Missing AISHELL3 model file: {path}")

        rules = [model_dir / name for name in RULE_FILES]
        pronunciation_rules = model_dir / "rule.far"
        vits = sherpa_onnx.OfflineTtsVitsModelConfig(
            model=str(model_dir / "model.onnx"),
            lexicon=str(model_dir / "lexicon.txt"),
            tokens=str(model_dir / "tokens.txt"),
        )
        config = sherpa_onnx.OfflineTtsConfig(
            model=sherpa_onnx.OfflineTtsModelConfig(
                vits=vits, num_threads=num_threads, provider="cpu",
            ),
            rule_fsts=",".join(str(path) for path in rules if path.is_file()),
            rule_fars=str(pronunciation_rules) if pronunciation_rules.is_file() else "",
        )
        if not config.validate():
            raise ValueError("Invalid AISHELL3 model configuration")

        self._tts = sherpa_onnx.OfflineTts(config)
        if not 0 <= speaker < self._tts.num_speakers:
            raise ValueError(f"speaker must be between 0 and {self._tts.num_speakers - 1}")
        self._speaker = speaker

    def generate(self, text, speaker=None):
        sid = self._speaker if speaker is None else speaker
        if not 0 <= sid < self._tts.num_speakers:
            raise ValueError("Invalid speaker")
        audio = self._tts.generate(text, sid=sid)
        if not len(audio.samples) or audio.sample_rate <= 0:
            raise ValueError("AISHELL3 returned no audio")
        return audio
