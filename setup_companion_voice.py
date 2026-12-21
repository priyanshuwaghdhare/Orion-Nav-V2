"""Download an optional local Piper companion voice, retaining existing models."""
from pathlib import Path
from urllib.request import urlopen
import json
import os
import tempfile

ROOT = Path(__file__).resolve().parent / "models" / "piper"
NAME = "en_US-hfc_female-medium"
BASE = ("https://huggingface.co/rhasspy/piper-voices/resolve/"
        "7f7248cb2292547173368a01e70853b8cb31e605/en/en_US/hfc_female/medium/")


def main():
    ROOT.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=ROOT) as directory:
        stage = Path(directory)
        for name in (NAME + ".onnx", NAME + ".onnx.json", "MODEL_CARD"):
            print("Downloading " + name, flush=True)
            with urlopen(BASE + name, timeout=90) as source, (stage / name).open("wb") as target:
                while True:
                    block = source.read(1024 * 1024)
                    if not block:
                        break
                    target.write(block)
        config = json.loads((stage / (NAME + ".onnx.json")).read_text(encoding="utf-8"))
        if config["audio"]["sample_rate"] != 22050 or (stage / (NAME + ".onnx")).stat().st_size < 1000000:
            raise ValueError("Downloaded voice is incomplete or has an unexpected sample rate.")
        os.replace(stage / (NAME + ".onnx"), ROOT / (NAME + ".onnx"))
        os.replace(stage / (NAME + ".onnx.json"), ROOT / (NAME + ".onnx.json"))
        os.replace(stage / "MODEL_CARD", ROOT / (NAME + ".MODEL_CARD"))
    print("Companion voice ready. Select Bright companion in Orion Chat.")


if __name__ == "__main__":
    main()
