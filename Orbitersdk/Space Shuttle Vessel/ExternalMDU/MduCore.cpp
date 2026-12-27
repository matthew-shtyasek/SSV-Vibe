/****************************************************************************
  This file is part of Space Shuttle Vessel
  The external MDU (the plugin SSV_MDU): see MduCore.h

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
#include "MduCore.h"
#include <algorithm>
#include <cctype>
#include <cstring>


namespace mducore
{
	unsigned HashPicture( const void* bits, int bytes )
	{
		// 32-bit word loop (DIB sections are 4-byte aligned); FNV-1a style mixing on words is much faster than per-byte
		const unsigned* w = static_cast<const unsigned*>( bits );
		const int n = bytes / static_cast<int>( sizeof( unsigned ) );
		unsigned h = 2166136261u;
		for (int k = 0; k < n; k++) { h ^= w[k]; h *= 16777619u; }
		return h;
	}

	namespace
	{
		// where the display draws the keys of its edge menu in its picture (MDU::PaintEdgeMenu): the first one is centered at x = 66, the next ones are 76 pixels on; the frame is 72 wide, from y = 484 to 510
		constexpr int EDGE_FIRST_CENTER = 66;
		constexpr int EDGE_PITCH = 76;
		constexpr int EDGE_HALF_WIDTH = 36;
		constexpr int EDGE_TOP = 484;
		constexpr int EDGE_BOTTOM = 510;
		constexpr int ARROW_WIDTH = 28;

		// (the macros min and max of windows.h are in the way of std::min)
		int Smaller( int a, int b ) {return (a < b) ? a : b;}
		int Larger( int a, int b ) {return (a > b) ? a : b;}
	}

	Box BarBox( int w, int h )
	{
		return Box{0, 0, w, Smaller( BAR_HEIGHT, h )};
	}

	Box PictureBox( int w, int h )
	{
		const int availW = Larger( 0, w - (2 * MARGIN) );
		const int availH = Larger( 0, h - BAR_HEIGHT - MARGIN );
		const int size = Smaller( availW, availH );
		return Box{(w - size) / 2, BAR_HEIGHT + ((availH - size) / 2), size, size};
	}

	Box ArrowBox( int which, int w )
	{
		(void)w;
		return Box{MARGIN + (which * 96), 4, ARROW_WIDTH, BAR_HEIGHT - 8};// the name of the display is between the arrows
	}

	Box EdgeKeyBox( int w, int h, int key )
	{
		const Box p = PictureBox( w, h );
		const double s = static_cast<double>(p.w) / ssvapi::MDU_SIZE;
		const int left = EDGE_FIRST_CENTER + (key * EDGE_PITCH) - EDGE_HALF_WIDTH;
		return Box{p.x + static_cast<int>(left * s), p.y + static_cast<int>(EDGE_TOP * s), static_cast<int>((2 * EDGE_HALF_WIDTH) * s), static_cast<int>((EDGE_BOTTOM - EDGE_TOP) * s)};
	}

	int HitEdgeKey( int w, int h, int x, int y )
	{
		for (int k = 0; k < ssvapi::MDU_BUTTON_COUNT; k++)
		{
			if (EdgeKeyBox( w, h, k ).Contains( x, y )) return k;
		}
		return -1;
	}

	int HitArrow( int w, int h, int x, int y )
	{
		(void)h;
		for (int a = 0; a < 2; a++)
		{
			if (ArrowBox( a, w ).Contains( x, y )) return a;
		}
		return -1;
	}

	int NextMdu( int mdu, int dir )
	{
		const int n = ssvapi::MDU_COUNT;
		return (((mdu + dir) % n) + n) % n;
	}

	int MduFromName( const std::string& name )
	{
		std::string u = name;
		for (char& c : u) c = static_cast<char>(toupper( static_cast<unsigned char>( c ) ));
		for (int i = 0; i < ssvapi::MDU_COUNT; i++)
		{
			if (u == ssvapi::MduName( i )) return i;
		}
		return -1;
	}

	std::vector<int> ParseDisplays( const std::string& text, int* bad )
	{
		std::vector<int> list;
		if (bad != nullptr) *bad = 0;
		size_t i = 0;
		while (i <= text.size())
		{
			size_t j = text.find( ',', i );
			if (j == std::string::npos) j = text.size();
			const std::string item = text.substr( i, j - i );
			const size_t a = item.find_first_not_of( " \t" ), b = item.find_last_not_of( " \t" );
			if (a != std::string::npos)
			{
				const int mdu = MduFromName( item.substr( a, b - a + 1 ) );
				if (mdu >= 0) list.push_back( mdu );
				else if (bad != nullptr) (*bad)++;
			}
			i = j + 1;
		}
		return list;
	}

	int PickDisplay( const std::vector<int>& list, const bool open[ssvapi::MDU_COUNT] )
	{
		if (list.empty()) return -1;
		for (int mdu : list)
		{
			if (!open[mdu]) return mdu;
		}
		return list[0];
	}

	const char* PageName( int page )
	{
		static const char* const NAMES[8] = {"DPS", "A/E PFD", "ORBIT PFD", "OMS/MPS", "HYD/APU", "SPI", "CST MENU", "IDP CST"};
		return ((page >= 0) && (page < 8)) ? NAMES[page] : "?";
	}

	int EdgeKeyFromChar( char c )
	{
		return ((c >= '1') && (c < ('1' + ssvapi::MDU_BUTTON_COUNT))) ? (c - '1') : -1;
	}
}
