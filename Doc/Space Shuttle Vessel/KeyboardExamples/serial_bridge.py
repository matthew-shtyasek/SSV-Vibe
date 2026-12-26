"""The bridge between a keypad on a serial port (an Arduino, an ESP32, anything that writes lines of text to a COM port) and the external keyboard of the DPS.

    pip install pyserial
    python serial_bridge.py COM5            (9600 baud; --baud to change it, --keyboard to press the keys of CDR, PLT or MS)

The device writes one line per press: the name of a key ("EXEC", "ITEM", "5", "PLUS", "GPC/CRT") or several ("OPS 201 PRO"); the line goes to the keyboard as KEY <line>.
The line that starts with "SELECT " ("SELECT PLT") changes the keyboard. The answer of the plugin is written back to the device ("OK" / "REJECTED ..." / "ERR ..."),
so that the keypad can light a lamp. See arduino_keypad.ino.
"""
import argparse
import sys

import serial  # pip install pyserial

from ssv_keyboard import Keyboard


def main(argv):
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("port", help="the serial port, e.g. COM5")
    p.add_argument("--baud", type=int, default=9600)
    p.add_argument("--keyboard", choices=["CDR", "PLT", "MS"])
    p.add_argument("--address", default="127.0.0.1")
    p.add_argument("--udp-port", type=int, default=21500)
    a = p.parse_args(argv)
    kb = Keyboard(a.address, a.udp_port)
    with serial.Serial(a.port, a.baud, timeout=1) as port:
        print("listening on", a.port, "- Ctrl+C to stop")
        while True:
            line = port.readline().decode("ascii", "ignore").strip()
            if not line:
                continue
            if line.upper().startswith("SELECT "):
                answer = kb.send(line)
            else:
                answer = kb.keys(line, a.keyboard)
            answer = answer if answer is not None else "NOANSWER"
            print(line, "->", answer)
            port.write((answer + "\n").encode("ascii"))


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv[1:]))
    except KeyboardInterrupt:
        pass
