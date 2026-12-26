/****************************************************************************
  This file is part of Space Shuttle Vessel
  The external keyboard of the DPS: see KeyboardCore.h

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
#include "KeyboardCore.h"
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>


namespace kbcore
{
	// the keys of the keyboard of the orbiter (the layout of the DEU keyboard, the numbers are those of dps_defs.h)
	static const KeyDef KEYS[ssvapi::KEY_COUNT] = {
		{ssvapi::KEY_FAULT_SUMM, "FAULT\nSUMM", "FAULTSUMM", STYLE_FUNCTION, "F1"},
		{ssvapi::KEY_SYS_SUMM, "SYS\nSUMM", "SYSSUMM", STYLE_FUNCTION, "F2"},
		{ssvapi::KEY_MSG_RESET, "MSG\nRESET", "MSGRESET", STYLE_FUNCTION, "F3"},
		{ssvapi::KEY_ACK, "ACK", "ACK", STYLE_FUNCTION, "F4"},
		{ssvapi::KEY_GPC_CRT, "GPC/\nCRT", "GPCCRT", STYLE_FUNCTION, "F5"},
		{ssvapi::KEY_A, "A", "A", STYLE_DATA, "A"},
		{ssvapi::KEY_B, "B", "B", STYLE_DATA, "B"},
		{ssvapi::KEY_C, "C", "C", STYLE_DATA, "C"},
		{ssvapi::KEY_IO_RESET, "I/O\nRESET", "IORESET", STYLE_FUNCTION, "F6"},
		{ssvapi::KEY_D, "D", "D", STYLE_DATA, "D"},
		{ssvapi::KEY_E, "E", "E", STYLE_DATA, "E"},
		{ssvapi::KEY_F, "F", "F", STYLE_DATA, "F"},
		{ssvapi::KEY_ITEM, "ITEM", "ITEM", STYLE_FUNCTION, "I"},
		{ssvapi::KEY_1, "1", "1", STYLE_DATA, "1"},
		{ssvapi::KEY_2, "2", "2", STYLE_DATA, "2"},
		{ssvapi::KEY_3, "3", "3", STYLE_DATA, "3"},
		{ssvapi::KEY_EXEC, "EXEC", "EXEC", STYLE_FUNCTION, "Enter"},
		{ssvapi::KEY_4, "4", "4", STYLE_DATA, "4"},
		{ssvapi::KEY_5, "5", "5", STYLE_DATA, "5"},
		{ssvapi::KEY_6, "6", "6", STYLE_DATA, "6"},
		{ssvapi::KEY_OPS, "OPS", "OPS", STYLE_FUNCTION, "O"},
		{ssvapi::KEY_7, "7", "7", STYLE_DATA, "7"},
		{ssvapi::KEY_8, "8", "8", STYLE_DATA, "8"},
		{ssvapi::KEY_9, "9", "9", STYLE_DATA, "9"},
		{ssvapi::KEY_SPEC, "SPEC", "SPEC", STYLE_FUNCTION, "S"},
		{ssvapi::KEY_MINUS, "-", "MINUS", STYLE_DATA, "-"},
		{ssvapi::KEY_0, "0", "0", STYLE_DATA, "0"},
		{ssvapi::KEY_PLUS, "+", "PLUS", STYLE_DATA, "+"},
		{ssvapi::KEY_RESUME, "RESUME", "RESUME", STYLE_FUNCTION, "R"},
		{ssvapi::KEY_CLEAR, "CLEAR", "CLEAR", STYLE_FUNCTION, "Backspace"},
		{ssvapi::KEY_DOT, ".", "DOT", STYLE_DATA, "."},
		{ssvapi::KEY_PRO, "PRO", "PRO", STYLE_FUNCTION, "P"}
	};

	// the keys of the PC that press the keys of the function (the others are the letters, the digits and the signs)
	struct PcKey
	{
		unsigned vk;
		int key;
	};
	static const PcKey PC_KEYS[] = {
		{0x70, ssvapi::KEY_FAULT_SUMM}, {0x71, ssvapi::KEY_SYS_SUMM}, {0x72, ssvapi::KEY_MSG_RESET}, {0x73, ssvapi::KEY_ACK}, {0x74, ssvapi::KEY_GPC_CRT}, {0x75, ssvapi::KEY_IO_RESET},// F1 to F6
		{0x0D, ssvapi::KEY_EXEC}, {0x08, ssvapi::KEY_CLEAR},// Enter, Backspace
		{0x6B, ssvapi::KEY_PLUS}, {0x6D, ssvapi::KEY_MINUS}, {0x6E, ssvapi::KEY_DOT},// the numeric keypad
		{0xBB, ssvapi::KEY_PLUS}, {0xBD, ssvapi::KEY_MINUS}, {0xBE, ssvapi::KEY_DOT},// = (+ with the shift), -, .
		{'I', ssvapi::KEY_ITEM}, {'O', ssvapi::KEY_OPS}, {'S', ssvapi::KEY_SPEC}, {'R', ssvapi::KEY_RESUME}, {'P', ssvapi::KEY_PRO}
	};

	const KeyDef& Key( int key )
	{
		return KEYS[(key >= 1 && key <= ssvapi::KEY_COUNT) ? (key - 1) : 0];
	}

	static std::string Upper( const std::string& s )
	{
		std::string r = s;
		for (char& c : r) c = static_cast<char>(toupper( static_cast<unsigned char>( c ) ));
		return r;
	}

	int KeyboardFromName( const std::string& name )
	{
		const std::string n = Upper( name );
		if ((n == "CDR") || (n == "C2L") || (n == "LEFT")) return ssvapi::KEYBOARD_CDR;
		if ((n == "PLT") || (n == "C2R") || (n == "RIGHT")) return ssvapi::KEYBOARD_PLT;
		if ((n == "MS") || (n == "A12") || (n == "A12A2") || (n == "AFT")) return ssvapi::KEYBOARD_MS;
		return -1;
	}

	const char* KeyboardName( int keyboard )
	{
		static const char* const NAMES[ssvapi::KEYBOARD_COUNT] = {"CDR", "PLT", "MS"};
		return ((keyboard >= 0) && (keyboard < ssvapi::KEYBOARD_COUNT)) ? NAMES[keyboard] : "";
	}

	/** the name with the spaces, the slashes and the underscores taken out ("FAULT SUMM", "GPC/CRT", "I/O RESET"), except for a name that is only a sign */
	static std::string Normalized( const std::string& name )
	{
		std::string r;
		for (char c : name)
		{
			if ((c != ' ') && (c != '/') && (c != '_')) r += static_cast<char>(toupper( static_cast<unsigned char>( c ) ));
		}
		return r;
	}

	int KeyFromName( const std::string& name )
	{
		const std::string n = Normalized( name );
		if (n.empty()) return 0;
		if (n == "ENTER") return ssvapi::KEY_EXEC;
		if ((n == "BACKSPACE") || (n == "DEL")) return ssvapi::KEY_CLEAR;
		if (n == "IO") return 0;
		if (n == "+") return ssvapi::KEY_PLUS;
		if (n == "-") return ssvapi::KEY_MINUS;
		if (n == ".") return ssvapi::KEY_DOT;
		for (const KeyDef& k : KEYS)
		{
			if (n == k.name) return k.key;
		}
		return 0;
	}

	int KeyFromChar( char c )
	{
		const char u = static_cast<char>(toupper( static_cast<unsigned char>( c ) ));
		return KeyFromName( std::string( 1, u ) );
	}

	int KeyFromVirtualKey( unsigned vk, bool shift )
	{
		for (const PcKey& p : PC_KEYS)
		{
			if (p.vk == vk) return p.key;
		}
		if ((vk >= '0') && (vk <= '9')) return shift ? 0 : KeyFromChar( static_cast<char>(vk) );// the digits of the row (with the shift they are signs)
		if ((vk >= 0x60) && (vk <= 0x69)) return KeyFromChar( static_cast<char>('0' + (vk - 0x60)) );// the numeric keypad
		if ((vk >= 'A') && (vk <= 'F')) return KeyFromChar( static_cast<char>(vk) );
		return 0;
	}

	bool ParseKeys( const std::string& text, std::vector<int>& keys, size_t& errorAt )
	{
		// the names that are typed with the separators of the label are taken first, then the long ones, then the characters
		static const char* const WORDS[] = {
			"FAULT SUMM", "FAULTSUMM", "SYS SUMM", "SYSSUMM", "MSG RESET", "MSGRESET", "GPC/CRT", "GPC CRT", "GPCCRT", "I/O RESET", "IO RESET", "IORESET",
			"RESUME", "CLEAR", "ENTER", "MINUS", "PLUS", "ITEM", "EXEC", "SPEC", "DOT", "OPS", "PRO", "ACK"
		};
		const std::string t = Upper( text );
		keys.clear();
		errorAt = 0;
		size_t i = 0;
		while (i < t.size())
		{
			const char c = t[i];
			if ((c == ' ') || (c == ',') || (c == '\t')) {i++; continue;}
			bool found = false;
			for (const char* w : WORDS)
			{
				const size_t n = strlen( w );
				if (t.compare( i, n, w ) == 0)
				{
					keys.push_back( KeyFromName( w ) );
					i += n;
					found = true;
					break;
				}
			}
			if (found) continue;
			const int key = KeyFromChar( c );
			if (key == 0)
			{
				errorAt = i;
				return false;
			}
			keys.push_back( key );
			i++;
		}
		return true;
	}

	static std::vector<std::string> Words( const std::string& line )
	{
		std::vector<std::string> w;
		size_t i = 0;
		while (i < line.size())
		{
			while ((i < line.size()) && isspace( static_cast<unsigned char>(line[i]) )) i++;
			size_t j = i;
			while ((j < line.size()) && !isspace( static_cast<unsigned char>(line[j]) )) j++;
			if (j > i) w.push_back( line.substr( i, j - i ) );
			i = j;
		}
		return w;
	}

	Command ParseCommand( const std::string& line )
	{
		Command c;
		const std::vector<std::string> words = Words( line );
		if (words.empty()) return c;
		const std::string verb = Upper( words[0] );
		if (verb == "PING")
		{
			c.type = Command::CMD_PING;
		}
		else if (verb == "STATE")
		{
			c.type = Command::CMD_STATE;
			if (words.size() > 1) c.keyboard = KeyboardFromName( words[1] );
		}
		else if (verb == "SELECT")
		{
			c.keyboard = (words.size() > 1) ? KeyboardFromName( words[1] ) : -1;
			if (c.keyboard < 0)
			{
				c.type = Command::CMD_ERROR;
				c.error = "SELECT needs a keyboard: CDR, PLT or MS";
			}
			else c.type = Command::CMD_SELECT;
		}
		else if (verb == "KEY")
		{
			size_t first = 1;
			if ((words.size() > 1) && (KeyboardFromName( words[1] ) >= 0))
			{
				c.keyboard = KeyboardFromName( words[1] );
				first = 2;
			}
			std::string rest;
			for (size_t i = first; i < words.size(); i++) rest += words[i] + " ";
			size_t at = 0;
			if (!ParseKeys( rest, c.keys, at ))
			{
				c.type = Command::CMD_ERROR;
				c.error = "not a key at position " + std::to_string( at );
			}
			else if (c.keys.empty())
			{
				c.type = Command::CMD_ERROR;
				c.error = "KEY needs keys";
			}
			else c.type = Command::CMD_KEY;
		}
		else
		{
			c.type = Command::CMD_ERROR;
			c.error = "unknown command " + verb;
		}
		return c;
	}

	int ReceivingIdp( const ssvapi::KeyboardState& state, int keyboard )
	{
		if ((keyboard < 0) || (keyboard >= ssvapi::KEYBOARD_COUNT)) return 0;
		return state.receivingIdp[keyboard];
	}

	std::string FormatState( bool vessel, const ssvapi::KeyboardState& state, int keyboard )
	{
		static const char* const MF[3] = {"GNC", "SM", "PL"};
		char buf[400];
		const int idp = vessel ? ReceivingIdp( state, keyboard ) : 0;
		std::string s = "STATE VESSEL=" + std::string( vessel ? "1" : "0" ) + " KEYBOARD=" + KeyboardName( keyboard );
		snprintf( buf, sizeof( buf ), " IDP=%d", idp );
		s += buf;
		s += " POWERED=";
		for (int i = 0; i < ssvapi::IDP_COUNT; i++) s += (vessel && state.idp[i].powered) ? "1" : "0";
		if (idp > 0)
		{
			const ssvapi::IdpState& d = state.idp[idp - 1];
			snprintf( buf, sizeof( buf ), " MF=%s SPEC=%d DISP=%d PAD=\"%s\"", ((d.majorFunction >= 0) && (d.majorFunction <= 2)) ? MF[d.majorFunction] : "?", d.spec, d.disp, d.powered ? d.scratchPad : "" );
			s += buf;
		}
		return s;
	}
}
