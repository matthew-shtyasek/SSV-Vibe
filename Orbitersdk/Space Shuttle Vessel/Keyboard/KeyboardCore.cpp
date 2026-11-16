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
		{ssvapi::KEY_FAULT_SUMM, "FAULT\nSUMM", "FAULTSUMM", STYLE_FUNCTION},
		{ssvapi::KEY_SYS_SUMM, "SYS\nSUMM", "SYSSUMM", STYLE_FUNCTION},
		{ssvapi::KEY_MSG_RESET, "MSG\nRESET", "MSGRESET", STYLE_FUNCTION},
		{ssvapi::KEY_ACK, "ACK", "ACK", STYLE_FUNCTION},
		{ssvapi::KEY_GPC_CRT, "GPC/\nCRT", "GPCCRT", STYLE_FUNCTION},
		{ssvapi::KEY_A, "A", "A", STYLE_DATA},
		{ssvapi::KEY_B, "B", "B", STYLE_DATA},
		{ssvapi::KEY_C, "C", "C", STYLE_DATA},
		{ssvapi::KEY_IO_RESET, "I/O\nRESET", "IORESET", STYLE_FUNCTION},
		{ssvapi::KEY_D, "D", "D", STYLE_DATA},
		{ssvapi::KEY_E, "E", "E", STYLE_DATA},
		{ssvapi::KEY_F, "F", "F", STYLE_DATA},
		{ssvapi::KEY_ITEM, "ITEM", "ITEM", STYLE_FUNCTION},
		{ssvapi::KEY_1, "1", "1", STYLE_DATA},
		{ssvapi::KEY_2, "2", "2", STYLE_DATA},
		{ssvapi::KEY_3, "3", "3", STYLE_DATA},
		{ssvapi::KEY_EXEC, "EXEC", "EXEC", STYLE_FUNCTION},
		{ssvapi::KEY_4, "4", "4", STYLE_DATA},
		{ssvapi::KEY_5, "5", "5", STYLE_DATA},
		{ssvapi::KEY_6, "6", "6", STYLE_DATA},
		{ssvapi::KEY_OPS, "OPS", "OPS", STYLE_FUNCTION},
		{ssvapi::KEY_7, "7", "7", STYLE_DATA},
		{ssvapi::KEY_8, "8", "8", STYLE_DATA},
		{ssvapi::KEY_9, "9", "9", STYLE_DATA},
		{ssvapi::KEY_SPEC, "SPEC", "SPEC", STYLE_FUNCTION},
		{ssvapi::KEY_MINUS, "-", "MINUS", STYLE_DATA},
		{ssvapi::KEY_0, "0", "0", STYLE_DATA},
		{ssvapi::KEY_PLUS, "+", "PLUS", STYLE_DATA},
		{ssvapi::KEY_RESUME, "RESUME", "RESUME", STYLE_FUNCTION},
		{ssvapi::KEY_CLEAR, "CLEAR", "CLEAR", STYLE_FUNCTION},
		{ssvapi::KEY_DOT, ".", "DOT", STYLE_DATA},
		{ssvapi::KEY_PRO, "PRO", "PRO", STYLE_FUNCTION}
	};

	// the keys of the PC that press the keys of the keyboard (the table can be changed with MapPcKeys, the lines "Map.ITEM = I" of the configuration)
	struct PcKey
	{
		unsigned vk;
		int key;
		bool noShift;// the key counts only without the shift (the digits of the row: with the shift they are signs)
	};

	static std::vector<PcKey> DefaultPcKeys()
	{
		std::vector<PcKey> t = {
			{0x70, ssvapi::KEY_FAULT_SUMM, false}, {0x71, ssvapi::KEY_SYS_SUMM, false}, {0x72, ssvapi::KEY_MSG_RESET, false}, {0x73, ssvapi::KEY_ACK, false}, {0x74, ssvapi::KEY_GPC_CRT, false}, {0x75, ssvapi::KEY_IO_RESET, false},// F1 to F6
			{0x0D, ssvapi::KEY_EXEC, false}, {0x08, ssvapi::KEY_CLEAR, false},// Enter, Backspace
			{0xBB, ssvapi::KEY_PLUS, false}, {0xBD, ssvapi::KEY_MINUS, false}, {0xBE, ssvapi::KEY_DOT, false},// = (+ with the shift), -, .
			{0x6B, ssvapi::KEY_PLUS, false}, {0x6D, ssvapi::KEY_MINUS, false}, {0x6E, ssvapi::KEY_DOT, false},// the numeric keypad
			{'I', ssvapi::KEY_ITEM, false}, {'O', ssvapi::KEY_OPS, false}, {'S', ssvapi::KEY_SPEC, false}, {'R', ssvapi::KEY_RESUME, false}, {'P', ssvapi::KEY_PRO, false}
		};
		for (char c = '0'; c <= '9'; c++)
		{
			const int key = KeyFromName( std::string( 1, c ) );
			t.push_back( {static_cast<unsigned>(c), key, true} );// the row of digits
			t.push_back( {static_cast<unsigned>(0x60 + (c - '0')), key, false} );// the numeric keypad
		}
		for (char c = 'A'; c <= 'F'; c++) t.push_back( {static_cast<unsigned>(c), KeyFromName( std::string( 1, c ) ), false} );
		return t;
	}

	static std::vector<PcKey>& PcTable()
	{
		static std::vector<PcKey> table = DefaultPcKeys();
		return table;
	}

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
		for (const PcKey& p : PcTable())
		{
			if ((p.vk == vk) && !(p.noShift && shift)) return p.key;
		}
		return 0;
	}

	struct VkName
	{
		const char* name;
		unsigned vk;
	};
	static const VkName VK_NAMES[] = {
		{"ENTER", 0x0D}, {"BACKSPACE", 0x08}, {"SPACE", 0x20}, {"DELETE", 0x2E}, {"INSERT", 0x2D}, {"HOME", 0x24}, {"END", 0x23}, {"PAGEUP", 0x21}, {"PAGEDOWN", 0x22},
		{"NUM+", 0x6B}, {"NUM-", 0x6D}, {"NUM.", 0x6E}, {"NUM*", 0x6A}, {"NUM/", 0x6F},
		{"=", 0xBB}, {",", 0xBC}, {"-", 0xBD}, {".", 0xBE}, {"/", 0xBF}, {";", 0xBA}, {"'", 0xDE}, {"[", 0xDB}, {"]", 0xDD}, {"\\", 0xDC}, {"`", 0xC0}
	};

	unsigned VirtualKeyFromName( const std::string& name )
	{
		const std::string n = Upper( name );
		if (n.empty()) return 0;
		if ((n.size() == 1) && (((n[0] >= 'A') && (n[0] <= 'Z')) || ((n[0] >= '0') && (n[0] <= '9')))) return static_cast<unsigned>(n[0]);
		if ((n[0] == 'F') && (n.size() >= 2) && (n.size() <= 3) && isdigit( static_cast<unsigned char>(n[1]) ))
		{
			const int f = atoi( n.c_str() + 1 );
			if ((f >= 1) && (f <= 12)) return static_cast<unsigned>(0x70 + f - 1);
		}
		if ((n.size() == 4) && (n.compare( 0, 3, "NUM" ) == 0) && isdigit( static_cast<unsigned char>(n[3]) )) return static_cast<unsigned>(0x60 + (n[3] - '0'));
		for (const VkName& v : VK_NAMES)
		{
			if (n == v.name) return v.vk;
		}
		return 0;
	}

	std::string VirtualKeyName( unsigned vk )
	{
		if (vk == 0x0D) return "Ent";
		if (vk == 0x08) return "BS";
		if (vk == 0x20) return "Spc";
		if ((vk >= 0x70) && (vk <= 0x7B)) return "F" + std::to_string( vk - 0x70 + 1 );
		if ((vk >= 0x60) && (vk <= 0x69)) return "N" + std::to_string( vk - 0x60 );
		for (const VkName& v : VK_NAMES)
		{
			if (v.vk == vk) return std::string( v.name ).compare( 0, 3, "NUM" ) == 0 ? "N" + std::string( v.name + 3 ) : v.name;
		}
		if (((vk >= 'A') && (vk <= 'Z')) || ((vk >= '0') && (vk <= '9'))) return std::string( 1, static_cast<char>(vk) );
		return "";
	}

	struct OapiVk
	{
		unsigned oapi;
		unsigned vk;
	};
	static const OapiVk OAPI_VKS[] = {
		{OAPI_KEY_A, 'A'}, {OAPI_KEY_B, 'B'}, {OAPI_KEY_C, 'C'}, {OAPI_KEY_D, 'D'}, {OAPI_KEY_E, 'E'}, {OAPI_KEY_F, 'F'}, {OAPI_KEY_G, 'G'}, {OAPI_KEY_H, 'H'}, {OAPI_KEY_I, 'I'},
		{OAPI_KEY_J, 'J'}, {OAPI_KEY_K, 'K'}, {OAPI_KEY_L, 'L'}, {OAPI_KEY_M, 'M'}, {OAPI_KEY_N, 'N'}, {OAPI_KEY_O, 'O'}, {OAPI_KEY_P, 'P'}, {OAPI_KEY_Q, 'Q'}, {OAPI_KEY_R, 'R'},
		{OAPI_KEY_S, 'S'}, {OAPI_KEY_T, 'T'}, {OAPI_KEY_U, 'U'}, {OAPI_KEY_V, 'V'}, {OAPI_KEY_W, 'W'}, {OAPI_KEY_X, 'X'}, {OAPI_KEY_Y, 'Y'}, {OAPI_KEY_Z, 'Z'},
		{OAPI_KEY_0, '0'}, {OAPI_KEY_1, '1'}, {OAPI_KEY_2, '2'}, {OAPI_KEY_3, '3'}, {OAPI_KEY_4, '4'}, {OAPI_KEY_5, '5'}, {OAPI_KEY_6, '6'}, {OAPI_KEY_7, '7'}, {OAPI_KEY_8, '8'}, {OAPI_KEY_9, '9'},
		{OAPI_KEY_F1, 0x70}, {OAPI_KEY_F2, 0x71}, {OAPI_KEY_F3, 0x72}, {OAPI_KEY_F4, 0x73}, {OAPI_KEY_F5, 0x74}, {OAPI_KEY_F6, 0x75}, {OAPI_KEY_F7, 0x76}, {OAPI_KEY_F8, 0x77},
		{OAPI_KEY_F9, 0x78}, {OAPI_KEY_F10, 0x79}, {OAPI_KEY_F11, 0x7A}, {OAPI_KEY_F12, 0x7B},
		{OAPI_KEY_NUMPAD0, 0x60}, {OAPI_KEY_NUMPAD1, 0x61}, {OAPI_KEY_NUMPAD2, 0x62}, {OAPI_KEY_NUMPAD3, 0x63}, {OAPI_KEY_NUMPAD4, 0x64}, {OAPI_KEY_NUMPAD5, 0x65}, {OAPI_KEY_NUMPAD6, 0x66},
		{OAPI_KEY_NUMPAD7, 0x67}, {OAPI_KEY_NUMPAD8, 0x68}, {OAPI_KEY_NUMPAD9, 0x69}, {OAPI_KEY_ADD, 0x6B}, {OAPI_KEY_SUBTRACT, 0x6D}, {OAPI_KEY_DECIMAL, 0x6E},
		{OAPI_KEY_RETURN, 0x0D}, {OAPI_KEY_NUMPADENTER, 0x0D}, {OAPI_KEY_BACK, 0x08}, {OAPI_KEY_SPACE, 0x20},
		{OAPI_KEY_EQUALS, 0xBB}, {OAPI_KEY_MINUS, 0xBD}, {OAPI_KEY_PERIOD, 0xBE}, {OAPI_KEY_COMMA, 0xBC}, {OAPI_KEY_SLASH, 0xBF}, {OAPI_KEY_SEMICOLON, 0xBA}, {OAPI_KEY_APOSTROPHE, 0xDE},
		{OAPI_KEY_LBRACKET, 0xDB}, {OAPI_KEY_RBRACKET, 0xDD}, {OAPI_KEY_BACKSLASH, 0xDC}, {OAPI_KEY_GRAVE, 0xC0}, {OAPI_KEY_DELETE, 0x2E}, {OAPI_KEY_INSERT, 0x2D}, {OAPI_KEY_HOME, 0x24},
		{OAPI_KEY_END, 0x23}, {OAPI_KEY_PRIOR, 0x21}, {OAPI_KEY_NEXT, 0x22}
	};

	unsigned VirtualKeyFromOapiKey( unsigned oapiKey )
	{
		for (const OapiVk& k : OAPI_VKS)
		{
			if (k.oapi == oapiKey) return k.vk;
		}
		return 0;
	}

	int KeyFromOapiKey( unsigned oapiKey, bool shift )
	{
		const unsigned vk = VirtualKeyFromOapiKey( oapiKey );
		return (vk == 0) ? 0 : KeyFromVirtualKey( vk, shift );
	}

	static bool Reserved( unsigned vk )
	{
		return (vk == 0x09) || (vk == 0x1B) || (vk == 0x10) || (vk == 0x11) || (vk == 0x12);// Tab, Escape, Shift, Ctrl, Alt
	}

	bool MapPcKeys( int key, const std::string& list )
	{
		if ((key < 1) || (key > ssvapi::KEY_COUNT)) return false;
		std::vector<unsigned> vks;
		size_t i = 0;
		while (i <= list.size())
		{
			size_t j = list.find( ',', i );
			if (j == std::string::npos) j = list.size();
			std::string item = list.substr( i, j - i );
			const size_t a = item.find_first_not_of( " \t" ), b = item.find_last_not_of( " \t" );
			item = (a == std::string::npos) ? "" : item.substr( a, b - a + 1 );
			if (!item.empty())
			{
				// a name that is only a comma is written as COMMA
				const unsigned vk = Upper( item ) == "COMMA" ? 0xBCu : VirtualKeyFromName( item );
				if ((vk == 0) || Reserved( vk )) return false;
				vks.push_back( vk );
			}
			i = j + 1;
		}
		std::vector<PcKey>& table = PcTable();
		table.erase( std::remove_if( table.begin(), table.end(), [&]( const PcKey& p ) {
			if (p.key == key) return true;
			return std::find( vks.begin(), vks.end(), p.vk ) != vks.end();
		} ), table.end() );
		for (unsigned vk : vks) table.push_back( {vk, key, false} );
		return true;
	}

	void ResetPcKeys()
	{
		PcTable() = DefaultPcKeys();
	}

	std::string PcHint( int key )
	{
		for (const PcKey& p : PcTable())
		{
			if (p.key != key) continue;
			const std::string name = VirtualKeyName( p.vk );
			const std::string label = Key( key ).label;
			return (name == label) ? "" : name;
		}
		return "";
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
		snprintf( buf, sizeof( buf ), " MM=%d IDP=%d", vessel ? state.majorMode : 0, idp );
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
