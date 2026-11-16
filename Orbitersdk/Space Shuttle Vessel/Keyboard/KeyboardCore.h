/****************************************************************************
  This file is part of Space Shuttle Vessel
  The external keyboard of the DPS (the plugin SSV_Keyboard): the keys of the keyboard of the orbiter, the names of the keys, the keys of the keyboard of the PC, the lines of keys that are typed
  and the commands of the text protocol of the external input (UDP). No Orbiter and no Windows are needed here (the tests use this file).

  Space Shuttle Vessel is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.

  Space Shuttle Vessel is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with Space Shuttle Vessel; if not, write to the Free Software
  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA

  See https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html or
  file SSV-LICENSE.txt for more details.

  **************************************************************************/
#ifndef _SSV_KEYBOARD_CORE_H_
#define _SSV_KEYBOARD_CORE_H_


#include <SSV_ExternalAPI.h>
#include <string>
#include <vector>


namespace kbcore
{
	inline constexpr int ROWS = 8;
	inline constexpr int COLUMNS = 4;

	/** How a key looks: the function keys are dark, the keys of the data (the letters, the digits, the signs) are light. */
	enum KeyStyle
	{
		STYLE_FUNCTION = 0,
		STYLE_DATA = 1
	};

	struct KeyDef
	{
		int key;// ssvapi::Key
		const char* label;// what is written on the key (two lines are divided by '\n')
		const char* name;// the name in the commands (capital letters)
		int style;// KeyStyle
	};

	/** The keys in the order of the keyboard: row after row, from the left to the right (the row is (key - 1) / COLUMNS, the column (key - 1) % COLUMNS). */
	const KeyDef& Key( int key );

	inline int RowOf( int key ) {return (key - 1) / COLUMNS;}
	inline int ColumnOf( int key ) {return (key - 1) % COLUMNS;}

	/** The names of the keyboards: "CDR", "PLT", "MS" (the index of ssvapi::Keyboard); -1 for an unknown name (the letters are not case sensitive; "1", "2", "3" and "C2L", "C2R", "A12" are known as well). */
	int KeyboardFromName( const std::string& name );
	const char* KeyboardName( int keyboard );

	/** The key with a name ("EXEC", "ITEM", "FAULTSUMM", "FAULT SUMM", "GPC/CRT", "I/O RESET", "PLUS", "+", "5"...): 0 if there is none. */
	int KeyFromName( const std::string& name );

	/**
	 * The key that a key of the PC presses: the virtual key code of Windows and the state of the shift key; 0 if the key of the PC is not one of the keys of the keyboard.
	 * The table is the default one (F1 to F6 for the keys of the function, Enter, Backspace, I O S R P, A to F, the digits, + - .) until MapPcKeys changes it.
	 */
	int KeyFromVirtualKey( unsigned vk, bool shift );

	/** The virtual key code of a key of Orbiter (OAPI_KEY_*, the scan codes of DirectInput: the keys that Orbiter gives to the plugins), 0 if it is not one that the keyboard uses. */
	unsigned VirtualKeyFromOapiKey( unsigned oapiKey );
	/** The key that a key of Orbiter presses (through the table of the keys of the PC), 0: none. */
	int KeyFromOapiKey( unsigned oapiKey, bool shift );

	/** The virtual key code of a name of a key of the PC ("F7", "I", "5", "ENTER", "BACKSPACE", "SPACE", "NUM5", "NUM+", "NUM-", "NUM.", "=", "-", ".", ",", ";", "/"...; not case sensitive), 0 if the name is not known. */
	unsigned VirtualKeyFromName( const std::string& name );
	/** The short name of a key of the PC for the hint on a key ("F1", "I", "Ent", "BkSp"). */
	std::string VirtualKeyName( unsigned vk );

	/**
	 * The keys of the PC that press a key of the keyboard are the ones of the list ("F7, I": the names are those of VirtualKeyFromName); the keys of the list that other keys of the
	 * keyboard had are taken from them. An empty list takes the key off the PC keyboard. Tab, Escape and Shift can not be used (Tab starts the line, Escape closes the window).
	 * @return false if a name is not known (nothing changes then)
	 */
	bool MapPcKeys( int key, const std::string& list );
	/** The default table. */
	void ResetPcKeys();
	/** What the hint on the key shows: the first key of the PC that presses it, empty if it is the same as the label of the key (the digits, the letters) or if there is none. */
	std::string PcHint( int key );

	/** The key that a character typed on the PC presses (the letters of the keys: A to F, and the digits and the signs +, -, .); 0 if none. */
	int KeyFromChar( char c );

	/**
	 * A line of keys: the words that are the names of keys and the characters that are keys, one after another ("ITEM 1 +5 EXEC", "ops201pro", "spec 51 pro"). The longest name is taken first.
	 * @return false if the text has what is not a key (the position of it is in `errorAt`); the keys before it are in `keys`
	 */
	bool ParseKeys( const std::string& text, std::vector<int>& keys, size_t& errorAt );

	/** What a line of the text protocol asks for. */
	struct Command
	{
		enum Type {CMD_NONE, CMD_KEY, CMD_SELECT, CMD_STATE, CMD_PING, CMD_ERROR};
		Type type = CMD_NONE;
		int keyboard = -1;// the keyboard of the command, -1: the one of the window
		std::vector<int> keys;// CMD_KEY: the keys, one after another
		std::string error;// CMD_ERROR: what is wrong
	};

	/**
	 * A line of the protocol of the external input (UDP datagrams, one command in each, the letters are not case sensitive):
	 *   KEY [keyboard] <keys>     presses the keys one after another ("KEY CDR ITEM 1 EXEC", "KEY OPS 201 PRO": the first word is the keyboard if it is one)
	 *   SELECT <keyboard>         the keyboard of the window
	 *   STATE                     asks for the state (the answer is FormatState)
	 *   PING                      the answer is PONG
	 */
	Command ParseCommand( const std::string& line );

	/** The state in one line of the answer to STATE: "STATE VESSEL=1 KEYBOARD=CDR IDP=1 POWERED=1 MF=GNC SPEC=51 DISP=-1 PAD=\"ITEM 1 +5\" ..." (see Doc\\SSV Keyboard API.md). */
	std::string FormatState( bool vessel, const ssvapi::KeyboardState& state, int keyboard );

	/** The lines of the scratch pad of the window: the IDP that takes the keys of the keyboard, 0 if none. */
	int ReceivingIdp( const ssvapi::KeyboardState& state, int keyboard );
}


#endif// _SSV_KEYBOARD_CORE_H_
