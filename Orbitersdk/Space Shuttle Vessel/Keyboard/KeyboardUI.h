/****************************************************************************
  This file is part of Space Shuttle Vessel
  The window of the external keyboard of the DPS: what it draws and where its keys are (GDI, in the style of the DEU keyboard of the orbiter). It has no Orbiter calls: the tests and the tool that
  draws a picture of the window use it as well.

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
#ifndef _SSV_KEYBOARD_UI_H_
#define _SSV_KEYBOARD_UI_H_


#include <windows.h>
#include "KeyboardCore.h"
#include <string>


namespace kbui
{
	/** The size of the window in the units of the drawing (the window can have any size: the drawing is scaled and stays in the middle). */
	inline constexpr int DESIGN_WIDTH = 340;
	inline constexpr int DESIGN_HEIGHT = 864;

	/** The two looks of the window: the dark one with the lit keys, and the one of the keyboard in the cockpit (the grey plate with the screws, black keys with white letters). */
	enum Skin
	{
		SKIN_MODERN = 0,
		SKIN_SHUTTLE = 1,
		SKIN_COUNT = 2
	};

	/** The name of a look ("MODERN", "SHUTTLE"), the look with a name (not case sensitive), -1 if there is none. */
	const char* SkinName( int skin );
	int SkinFromName( const std::string& name );

	/** Everything that is drawn. */
	struct UiState
	{
		bool vessel = false;// an orbiter of SSV is there to talk to
		ssvapi::KeyboardState api = {};// what the orbiter said last
		int keyboard = ssvapi::KEYBOARD_CDR;// the keyboard that the window works as
		int pressedKey = 0;// the key that is down (it is down for a moment after a press), 0: none
		int rejectedKey = 0;// the key that no IDP took (a red mark for a moment), 0: none
		int hoverKey = 0;// the key under the mouse
		bool typing = false;// the line of the fast entry is being typed
		std::string line;// the line of the fast entry
		bool udpListening = false;// the external input listens
		int udpPort = 0;
		int udpActivity = 0;// a command came a moment ago (the lamp of the external input)
		unsigned frame = 0;// counts the frames (the cursor flashes)
		int skin = SKIN_MODERN;// Skin
		bool showHints = false;// the keys of the PC are shown on the keys (a badge in the corner)
		bool capture = false;// the keys of the PC are taken in the window of the simulation too (see SSVKeyboard.cpp)
	};

	/** The key at a point of the window (the client area, w x h pixels), 0: none. */
	int HitKey( int w, int h, int x, int y );
	/** The position of the selector of the keyboard at a point (CDR, PLT, MS: 0 to 2), -1: none. */
	int HitSelector( int w, int h, int x, int y );
	/** The look at a point of the switch of the looks (the two halves of it in the header), -1: none. */
	int HitSkin( int w, int h, int x, int y );
	/** The switches under the line of the entry: TOGGLE_HINTS (the badges with the keys of the PC) and TOGGLE_CAPTURE (the keys of the PC in the window of the simulation), -1: none. */
	inline constexpr int TOGGLE_HINTS = 0;
	inline constexpr int TOGGLE_CAPTURE = 1;
	int HitToggle( int w, int h, int x, int y );
	/** True if the point is on the line of the fast entry. */
	bool HitLine( int w, int h, int x, int y );

	/** Draws the window into a device context (w x h pixels). */
	void Paint( HDC hdc, int w, int h, const UiState& s );
	/** Releases the fonts cached by Paint (called when the plugin unloads). */
	void DestroyCachedFonts( void );
}


#endif// _SSV_KEYBOARD_UI_H_
