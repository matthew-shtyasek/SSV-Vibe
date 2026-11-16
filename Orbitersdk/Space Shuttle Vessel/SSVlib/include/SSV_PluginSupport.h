/****************************************************************************
  This file is part of Space Shuttle Vessel
  What the plugins of SSV (the external keyboard, the external MDU) have in common: the files of configuration with the lines "Name = value".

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
#ifndef _SSV_PLUGIN_SUPPORT_H_
#define _SSV_PLUGIN_SUPPORT_H_


#include <cstdio>
#include <functional>
#include <string>


namespace ssvplugin
{
	inline std::string Trimmed( const std::string& s )
	{
		const size_t a = s.find_first_not_of( " \t\r\n" ), b = s.find_last_not_of( " \t\r\n" );
		return (a == std::string::npos) ? "" : s.substr( a, b - a + 1 );
	}

	/**
	 * Reads a file of lines "Name = value" (the text after ';' is a comment, the lines without '=' are skipped) and calls `onLine` for each of them (the name and the value are trimmed).
	 * @return false if the file does not exist (the plugins work with their defaults then)
	 */
	inline bool ReadKeyValueFile( const char* path, const std::function<void( const std::string& name, const std::string& value )>& onLine )
	{
		FILE* f = nullptr;
		if ((fopen_s( &f, path, "r" ) != 0) || (f == nullptr)) return false;
		char line[256];
		while (fgets( line, sizeof( line ), f ))
		{
			std::string l = line;
			const size_t comment = l.find( ';' );
			if (comment != std::string::npos) l.erase( comment );
			const size_t eq = l.find( '=' );
			if (eq == std::string::npos) continue;
			onLine( Trimmed( l.substr( 0, eq ) ), Trimmed( l.substr( eq + 1 ) ) );
		}
		fclose( f );
		return true;
	}
}


#endif// _SSV_PLUGIN_SUPPORT_H_
