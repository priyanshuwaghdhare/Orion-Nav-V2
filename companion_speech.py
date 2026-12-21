"""Synthesize local companion speech in the existing XIAO PCM format."""
import argparse
from pathlib import Path
import wave

import numpy as np
from scipy.signal import resample_poly

SAMPLE_RATE = 22050


def bright_pcm(samples, source_rate, bright=True):
    # A modest 6/5 pitch lift. Slower Piper synthesis compensates the speed change.
    if bright:
        samples = resample_poly(samples.astype(np.float32), 5, 6)
    if source_rate != SAMPLE_RATE:
        from math import gcd
        common = gcd(source_rate, SAMPLE_RATE)
        samples = resample_poly(samples.astype(np.float32),
                                SAMPLE_RATE // common, source_rate // common)
    return np.clip(np.rint(samples), -32768, 32767).astype("<i2")


def synthesize(models, output, text, style):
    import json
    import onnxruntime
    from piper import PiperVoice, SynthesisConfig
    from piper.config import PiperConfig
    bright = style == "companion"
    name = "en_US-hfc_female-medium" if bright else "en_US-ryan-medium"
    model = models / (name + ".onnx")
    if not model.is_file() and bright:
        # Preserve working audio before the optional companion model is downloaded.
        model = models / "en_US-ryan-medium.onnx"
    if not model.is_file() or not Path(str(model) + ".json").is_file():
        raise ValueError("Install the Piper voice model and its JSON configuration in models/piper.")
    options = onnxruntime.SessionOptions()
    options.intra_op_num_threads = 2
    options.inter_op_num_threads = 1
    config = json.loads(Path(str(model) + ".json").read_text(encoding="utf-8"))
    voice = PiperVoice(
        session=onnxruntime.InferenceSession(
            str(model), sess_options=options, providers=["CPUExecutionProvider"]),
        config=PiperConfig.from_dict(config), download_dir=models)
    chunks = list(voice.synthesize(text, syn_config=SynthesisConfig(length_scale=1.25 if bright else 1.0)))
    if not chunks:
        raise ValueError("Piper returned no audio.")
    source_rate = chunks[0].sample_rate
    samples = np.concatenate([np.frombuffer(chunk.audio_int16_bytes, dtype="<i2") for chunk in chunks])
    pcm = bright_pcm(samples, source_rate, bright)
    # Increase conversational volume while retaining peak headroom.
    audio = pcm.astype(np.float32)
    peak = float(np.max(np.abs(audio))) if audio.size else 0.0

    if peak > 0.0:
        gain = min(3.0, 30000.0 / peak)
        pcm = np.clip(
            np.rint(audio * gain), -32768, 32767
        ).astype("<i2")
    if not 0 < len(pcm) <= 30 * SAMPLE_RATE:
        raise ValueError("The spoken response exceeds the XIAO 30-second playback limit.")
    with wave.open(str(output), "wb") as stream:
        stream.setparams((1, 2, SAMPLE_RATE, 0, "NONE", "not compressed"))
        stream.writeframes(pcm.tobytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--models", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--style", choices=("companion", "original"), default="companion")
    parser.add_argument("--text", required=True)
    args = parser.parse_args()
    try:
        synthesize(args.models, args.output, args.text, args.style)
    except Exception as error:
        parser.exit(1, f"Companion speech: {error}\n")


if __name__ == "__main__":
    main()
