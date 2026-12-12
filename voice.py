"""
voice.py - get the customer's order as text.

  get_order_text("text")  -> you type the order (always works)
  get_order_text("voice") -> speak into the laptop mic; Vosk turns it into text OFFLINE

Voice setup (one time, see README):
  pip install vosk sounddevice
  download a small English model, e.g. "vosk-model-small-en-us-0.15", from
  https://alphacephei.com/vosk/models and unzip it into this folder as ./vosk-model
"""
import json
import os
import queue

from order_logic import VOCABULARY

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_DIR = os.path.join(HERE, "vosk-model")


def listen_vosk(seconds=5, model_dir=MODEL_DIR):
    """Record `seconds` of audio from the default microphone and return the words heard."""
    import sounddevice as sd
    from vosk import KaldiRecognizer, Model, SetLogLevel

    SetLogLevel(-1)
    if not os.path.isdir(model_dir):
        raise FileNotFoundError(f"No Vosk model at {model_dir} (see README, 'Voice ordering').")
    model = Model(model_dir)
    rate = 16000
    # Giving Vosk the list of words we expect makes recognition much more accurate.
    rec = KaldiRecognizer(model, rate, json.dumps(VOCABULARY + ["[unk]"]))
    audio = queue.Queue()

    def callback(indata, frames, time_info, status):
        audio.put(bytes(indata))

    print(f"Listening for {seconds} seconds... say e.g. 'bring a latte to table two'")
    with sd.RawInputStream(samplerate=rate, blocksize=8000, dtype="int16", channels=1,
                           callback=callback):
        for _ in range(int(seconds * rate / 8000)):
            rec.AcceptWaveform(audio.get())
    text = json.loads(rec.FinalResult()).get("text", "")
    print(f"Heard: {text!r}")
    return text


def get_order_text(mode="text"):
    if mode == "voice":
        try:
            return listen_vosk()
        except Exception as e:
            print(f"Voice didn't work ({type(e).__name__}: {e}). Please type the order instead.")
    return input("Customer order (e.g. 'bring a latte to table two'): ")
