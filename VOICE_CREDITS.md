# Companion voice attribution

The optional voice is en_US-hfc_female-medium from the rhasspy/piper-voices collection, published by Michael Hansen/Rhasspy. Its model card describes training from the Hi-Fi-CAPTAIN dataset, fine-tuned from the US English Lessac voice, at 22,050 Hz.

The Bright companion preset slows speech slightly during synthesis and applies a modest pitch lift through resampling. Voice clarity and perceived pitch depend on the speaker and playback conditions.

The model card lists the dataset license as Creative Commons Attribution-NonCommercial-ShareAlike 4.0. The original model card is reproduced below. The setup helper also saves a copy beside the downloaded voice weights.

Model card and pinned model source:
https://huggingface.co/rhasspy/piper-voices/blob/7f7248cb2292547173368a01e70853b8cb31e605/en/en_US/hfc_female/medium/MODEL_CARD

Dataset:
https://ast-astrec.nict.go.jp/en/release/hi-fi-captain/

License:
https://creativecommons.org/licenses/by-nc-sa/4.0/

Piper API reference:
https://github.com/OHF-Voice/piper1-gpl/blob/main/docs/API_PYTHON.md

Original model card follows.

# Model card for hfc_female (medium)

* Language: en_US (English, United States)
* Speakers: 1
* Quality: medium
* Samplerate: 22,050Hz

## Dataset

* URL: https://ast-astrec.nict.go.jp/en/release/hi-fi-captain/
* License: https://creativecommons.org/licenses/by-nc-sa/4.0/deed.en

## Training

Finetuned from U.S. English lessac voice (medium quality).
