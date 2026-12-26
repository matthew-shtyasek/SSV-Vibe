"""An Elgato Stream Deck as a macro keypad of the DPS: every button of the deck sends a line of keys to the external keyboard of the DPS.

    pip install streamdeck pillow           (and the HIDAPI library, see the documentation of the python-elgato-streamdeck)
    python streamdeck_example.py

The buttons are in MACROS (the number of the button counts from 0, from the top left). The text of the line is the same as in the command KEY: names of keys and characters.
This is an example, not a part of the mod: it is written without a Stream Deck at hand (the protocol is checked with ssv_keyboard.py), change the MACROS as you wish.
"""
from PIL import Image, ImageDraw
from StreamDeck.DeviceManager import DeviceManager
from StreamDeck.ImageHelpers import PILHelper

from ssv_keyboard import Keyboard

# button -> (the text on the button, the line of keys)
MACROS = {
    0: ("OPS\n201", "OPS 201 PRO"),
    1: ("OPS\n202", "OPS 202 PRO"),
    2: ("OPS\n301", "OPS 301 PRO"),
    3: ("OPS\n304", "OPS 304 PRO"),
    4: ("SPEC\n51", "SPEC 51 PRO"),
    5: ("SPEC\n50", "SPEC 50 PRO"),
    6: ("SPEC\n99", "SPEC 99 PRO"),
    7: ("ACK", "ACK"),
    8: ("MSG\nRESET", "MSG RESET"),
    9: ("FAULT\nSUMM", "FAULT SUMM"),
    10: ("RESUME", "RESUME"),
    11: ("SYS\nSUMM", "SYS SUMM"),
}


def draw(deck, button, text):
    image = PILHelper.create_image(deck)
    ImageDraw.Draw(image).multiline_text((image.width // 2, image.height // 2), text, anchor="mm", align="center", fill="white")
    deck.set_key_image(button, PILHelper.to_native_format(deck, image))


def main():
    kb = Keyboard()
    deck = DeviceManager().enumerate()[0]
    deck.open()
    deck.reset()
    for button, (text, _) in MACROS.items():
        if button < deck.key_count():
            draw(deck, button, text)

    def pressed(_deck, button, state):
        if state and button in MACROS:
            print(MACROS[button][1], "->", kb.keys(MACROS[button][1]))

    deck.set_key_callback(pressed)
    input("Stream Deck is ready, Enter to stop\n")
    deck.reset()
    deck.close()


if __name__ == "__main__":
    main()
