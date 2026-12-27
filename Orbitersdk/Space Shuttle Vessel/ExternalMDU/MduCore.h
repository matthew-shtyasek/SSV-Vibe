/****************************************************************************
  This file is part of Space Shuttle Vessel
  The external MDU (the plugin SSV_MDU): the geometry of the window (the bar, the picture, the keys of the edge menu), the choice of the display and the names of the pages.
  No Orbiter and no Windows are needed here (the tests use this file).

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
#ifndef _SSV_MDU_CORE_H_
#define _SSV_MDU_CORE_H_


#include <SSV_ExternalAPI.h>
#include <string>
#include <vector>


namespace mducore
{
	/** Fast 32-bit hash of the 32-bit pixels of an offscreen MDU picture (for skipping redraws of unchanged screens). */
	unsigned HashPicture( const void* bits, int bytes );

	/** Decides whether a timer-driven repaint is needed; explicit WM_PAINT events paint unconditionally without asking. */
	struct RepaintTracker
	{
		unsigned hash = 0, extra = 0;
		int w = 0, h = 0, hover = -1, pressed = -1;
		bool valid = false;

		bool ShouldRepaint( unsigned pictureHash, int width, int height, int hoverKey, int pressedKey, unsigned statusKey = 0u )
		{
			const bool changed = !valid || (hash != pictureHash) || (extra != statusKey) || (w != width) || (h != height) || (hover != hoverKey) || (pressed != pressedKey);
			hash = pictureHash;
			extra = statusKey;
			w = width;
			h = height;
			hover = hoverKey;
			pressed = pressedKey;
			valid = true;
			return changed;
		}
	};

	struct Box
	{
		int x, y, w, h;
		bool Contains( int px, int py ) const {return (px >= x) && (px < (x + w)) && (py >= y) && (py < (y + h));}
	};

	inline constexpr int BAR_HEIGHT = 36;// the bar above the picture (the arrows, the name, the lamps)
	inline constexpr int MARGIN = 8;

	/** The square of the picture in a window of w x h pixels (client area): the biggest one under the bar, in the middle. */
	Box PictureBox( int w, int h );
	/** The bar above the picture. */
	Box BarBox( int w, int h );
	/** The arrows of the choice of the display: 0 the one that goes back, 1 the one that goes on. */
	Box ArrowBox( int which, int w );

	/** The key of the edge menu at a point of the window (0 to ssvapi::MDU_BUTTON_COUNT - 1), -1: none. The keys are where the display draws them (the bottom of the picture). */
	int HitEdgeKey( int w, int h, int x, int y );
	/** The area of an edge key in the window. */
	Box EdgeKeyBox( int w, int h, int key );
	/** The arrow at a point: 0, 1, -1: none. */
	int HitArrow( int w, int h, int x, int y );

	/** The display after (dir = 1) or before (dir = -1) a display, round the list. */
	int NextMdu( int mdu, int dir );
	/** The display with a name ("CDR1", "plt2"...), -1 if there is none. */
	int MduFromName( const std::string& name );
	/** The displays of a list of names ("CDR1, plt1 , MFD2"); a name that is not one is skipped (`bad` counts them). */
	std::vector<int> ParseDisplays( const std::string& text, int* bad = nullptr );
	/** The display for a new window: the first of the list that no window shows, else the first of the list (all of them are shown); -1 for an empty list. `open` has a flag for each display. */
	int PickDisplay( const std::vector<int>& list, const bool open[ssvapi::MDU_COUNT] );
	/** The name of a page of the display ("DPS", "A/E PFD"...), "?" if it is not known. */
	const char* PageName( int page );
	/** The key of the edge menu that a key of the PC presses ('1' to '5'), -1: none. */
	int EdgeKeyFromChar( char c );
}


#endif// _SSV_MDU_CORE_H_
