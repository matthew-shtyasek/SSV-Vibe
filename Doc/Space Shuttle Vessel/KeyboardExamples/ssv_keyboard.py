"""A client of the external keyboard of the DPS of Space Shuttle Vessel (the plugin SSV_Keyboard.dll, protocol: Doc\\Space Shuttle Vessel\\SSV_KEYBOARD_API_RU.md).

It needs only the standard library of Python 3. Use it as a module:

    from ssv_keyboard import Keyboard
    kb = Keyboard()                      # 127.0.0.1:21500, the default of Config\\SSV\\Keyboard.cfg
    kb.select("CDR")                     # the keyboard of the commander
    kb.keys("OPS 201 PRO")               # -> "OK" (or "REJECTED 3 of 5" when no IDP takes the keys: no power, wrong selector)
    print(kb.state())                    # the IDP that has the keyboard, its major function, SPEC, the scratch pad

or from the command line:

    python ssv_keyboard.py ping
    python ssv_keyboard.py keys ITEM 1 +5 EXEC
    python ssv_keyboard.py --keyboard PLT keys OPS 301 PRO
    python ssv_keyboard.py state
"""
import argparse
import socket
import sys

DEFAULT_ADDRESS = "127.0.0.1"
DEFAULT_PORT = 21500
TIMEOUT_S = 0.5


class Keyboard:
    def __init__(self, address=DEFAULT_ADDRESS, port=DEFAULT_PORT, timeout=TIMEOUT_S):
        self._to = (address, port)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.settimeout(timeout)

    def send(self, command):
        """One command (one datagram); the answer is a line of text, None if there is no answer in time (Orbiter is not running or the plugin is off)."""
        self._sock.sendto(command.encode("ascii"), self._to)
        try:
            return self._sock.recvfrom(1024)[0].decode("ascii", "replace").strip()
        except socket.timeout:
            return None

    def ping(self):
        return self.send("PING") == "PONG"

    def select(self, keyboard):
        """The keyboard of the window of the plugin and the default one of the commands without a keyboard: CDR, PLT or MS."""
        return self.send("SELECT " + keyboard)

    def keys(self, keys, keyboard=None):
        """Presses the keys one after another ("ITEM 1 +5 EXEC", "OPS201PRO"); keyboard: CDR, PLT, MS, None - the selected one."""
        return self.send("KEY " + ((keyboard + " ") if keyboard else "") + keys)

    def state(self, keyboard=None):
        """The state as a dictionary: VESSEL, KEYBOARD, IDP, POWERED (4 digits, IDP 1 to 4), MF, SPEC, DISP, PAD (the scratch pad)."""
        answer = self.send("STATE" + ((" " + keyboard) if keyboard else ""))
        return parse_state(answer) if answer else None


def parse_state(line):
    """'STATE VESSEL=1 KEYBOARD=CDR IDP=1 POWERED=1100 MF=GNC SPEC=-1 DISP=-1 PAD="ITEM 1"' -> a dictionary."""
    result = {}
    rest = line[len("STATE"):].strip() if line.startswith("STATE") else line
    while rest:
        name, _, rest = rest.partition("=")
        if rest.startswith('"'):
            value, _, rest = rest[1:].partition('"')
        else:
            value, _, rest = rest.partition(" ")
        result[name.strip()] = value
        rest = rest.strip()
    return result


def main(argv):
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--address", default=DEFAULT_ADDRESS)
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--keyboard", choices=["CDR", "PLT", "MS"], help="the keyboard of the command (the default: the one of the window)")
    p.add_argument("command", choices=["ping", "state", "select", "keys"])
    p.add_argument("args", nargs="*")
    a = p.parse_args(argv)
    kb = Keyboard(a.address, a.port)
    if a.command == "ping":
        answer = "PONG" if kb.ping() else None
    elif a.command == "state":
        answer = kb.send("STATE" + ((" " + a.keyboard) if a.keyboard else ""))
    elif a.command == "select":
        answer = kb.select(a.args[0] if a.args else "")
    else:
        answer = kb.keys(" ".join(a.args), a.keyboard)
    print(answer if answer is not None else "no answer: is Orbiter running with the plugin SSV_Keyboard?")
    return 0 if answer is not None else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
