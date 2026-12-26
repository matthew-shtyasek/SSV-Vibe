// A keypad on an Arduino (a 4 x 4 matrix of buttons) for the external keyboard of the DPS of Space Shuttle Vessel.
// The Arduino writes the name of a key to the USB serial port, serial_bridge.py (on the PC) sends it to Orbiter. The answer comes back as a line ("OK", "REJECTED 1 of 1"...):
// the lamp on pin LAMP_PIN lights for a second when the orbiter took the key (the IDP has electricity and the keyboard selected) and blinks when it did not.
// The library Keypad (Mark Stanley, Alexander Brevig) is needed.
#include <Keypad.h>

const byte ROWS = 4, COLS = 4;
// what the buttons send: the names of the keys of the keyboard (Doc\Space Shuttle Vessel\SSV_KEYBOARD_API_RU.md); the line may be longer: "OPS 201 PRO"
const char* const NAMES[ROWS][COLS] = {
	{"ITEM", "1", "2", "3"},
	{"EXEC", "4", "5", "6"},
	{"OPS", "7", "8", "9"},
	{"PRO", "PLUS", "0", "MINUS"}
};
char keymap[ROWS][COLS] = {{'a', 'b', 'c', 'd'}, {'e', 'f', 'g', 'h'}, {'i', 'j', 'k', 'l'}, {'m', 'n', 'o', 'p'}};// the codes of the library, the names are in NAMES
byte rowPins[ROWS] = {9, 8, 7, 6};
byte colPins[COLS] = {5, 4, 3, 2};
const byte LAMP_PIN = 13;

Keypad pad = Keypad( makeKeymap( keymap ), rowPins, colPins, ROWS, COLS );
unsigned long lampUntil = 0;
bool blinking = false;

void setup()
{
	Serial.begin( 9600 );
	pinMode( LAMP_PIN, OUTPUT );
}

void loop()
{
	const char k = pad.getKey();
	if (k)
	{
		const int i = k - 'a';
		Serial.println( NAMES[i / COLS][i % COLS] );
	}
	if (Serial.available())
	{
		const String answer = Serial.readStringUntil( '\n' );
		blinking = !answer.startsWith( "OK" );
		lampUntil = millis() + 1000;
	}
	const bool on = (millis() < lampUntil) && (!blinking || ((millis() / 100) % 2 == 0));
	digitalWrite( LAMP_PIN, on ? HIGH : LOW );
}
