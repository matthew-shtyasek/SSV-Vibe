/****************************************************************************
  This file is part of Space Shuttle Vessel
  The window of the external keyboard of the DPS: see KeyboardUI.h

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
#include "KeyboardUI.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>


namespace kbui
{
	// ---- the places (the units of the drawing) ----
	static const RECT DISPLAY = {16, 46, 324, 122};
	static const RECT SELECTOR_PANEL = {16, 128, 324, 184};
	static const int SEGMENT_TOP = 146;
	static const int SEGMENT_BOTTOM = 178;
	static const int SEGMENT_LEFT = 26;
	static const int SEGMENT_WIDTH = 92;
	static const int SEGMENT_GAP = 6;
	static const RECT KEY_PLATE = {13, 192, 327, 794};// the plate under the keys
	static const int KEY_LEFT = 29;
	static const int KEY_TOP = 208;
	static const int KEY_SIZE = 66;// the keys are square, as the keys of the keyboard of the cockpit
	static const int KEY_GAP = 6;
	static const RECT LINE_BOX = {16, 802, 324, 828};
	static const RECT TOGGLE_BOX[2] = {{16, 834, 116, 856}, {122, 834, 222, 856}};
	static const RECT SKIN_SWITCH = {176, 6, 298, 26};// two halves: MODERN | SHUTTLE

	// ---- the colours (the dark grey of the panels of the orbiter, the green of the CRT, the amber of the lamps) ----
	static const COLORREF BEZEL = RGB( 34, 36, 38 );
	static const COLORREF PANEL = RGB( 58, 61, 64 );
	static const COLORREF PANEL_EDGE = RGB( 20, 21, 22 );
	static const COLORREF PANEL_LIGHT = RGB( 88, 92, 96 );
	static const COLORREF WHITE_TEXT = RGB( 232, 232, 228 );
	static const COLORREF DIM_TEXT = RGB( 130, 134, 138 );
	static const COLORREF CRT_BACK = RGB( 6, 12, 8 );
	static const COLORREF CRT_TEXT = RGB( 70, 238, 120 );
	static const COLORREF CRT_DIM = RGB( 22, 70, 38 );
	static const COLORREF AMBER = RGB( 255, 170, 20 );
	static const COLORREF LAMP_GREEN = RGB( 60, 220, 110 );
	static const COLORREF LAMP_GREEN_DARK = RGB( 18, 52, 30 );
	static const COLORREF RED = RGB( 230, 50, 40 );
	static const COLORREF KEY_FUNCTION_FACE = RGB( 78, 82, 86 );
	static const COLORREF KEY_FUNCTION_TEXT = RGB( 238, 238, 234 );
	static const COLORREF KEY_DATA_FACE = RGB( 208, 208, 200 );
	static const COLORREF KEY_DATA_TEXT = RGB( 28, 28, 28 );
	static const COLORREF LAMP_OFF_TEXT = RGB( 130, 134, 138 );

	/** The colours that differ between the looks. */
	struct Palette
	{
		bool shuttle;
		COLORREF window, plate, plateLight, text, dim;
		COLORREF functionFace, functionText, dataFace, dataText;
		COLORREF hintBack, hintText;
	};

	static Palette PaletteOf( int skin )
	{
		if (skin == SKIN_SHUTTLE)
		{
			// the plate of the panels of the cockpit: light grey, the keys black with white letters
			return Palette{true, RGB( 84, 86, 84 ), RGB( 150, 152, 148 ), RGB( 186, 188, 184 ), RGB( 22, 22, 22 ), RGB( 52, 54, 52 ),
				RGB( 14, 14, 14 ), RGB( 240, 240, 236 ), RGB( 14, 14, 14 ), RGB( 240, 240, 236 ), RGB( 232, 232, 226 ), RGB( 24, 24, 24 )};
		}
		return Palette{false, BEZEL, PANEL, PANEL_LIGHT, WHITE_TEXT, DIM_TEXT,
			KEY_FUNCTION_FACE, KEY_FUNCTION_TEXT, KEY_DATA_FACE, KEY_DATA_TEXT, RGB( 30, 31, 33 ), AMBER};
	}

	const char* SkinName( int skin )
	{
		return (skin == SKIN_SHUTTLE) ? "SHUTTLE" : "MODERN";
	}

	int SkinFromName( const std::string& name )
	{
		for (int i = 0; i < SKIN_COUNT; i++)
		{
			if (_stricmp( name.c_str(), SkinName( i ) ) == 0) return i;
		}
		return -1;
	}

	static COLORREF Mix( COLORREF a, COLORREF b, double t )
	{
		auto m = []( int x, int y, double k ) {return static_cast<int>(x + ((y - x) * k));};
		return RGB( m( GetRValue( a ), GetRValue( b ), t ), m( GetGValue( a ), GetGValue( b ), t ), m( GetBValue( a ), GetBValue( b ), t ) );
	}

	// ---- the drawing: a drawing of DESIGN_WIDTH x DESIGN_HEIGHT units in the middle of the window ----
	struct Scale
	{
		double s;
		int ox, oy;
	};

	static Scale ScaleOf( int w, int h )
	{
		Scale c;
		c.s = (std::min)( static_cast<double>(w) / DESIGN_WIDTH, static_cast<double>(h) / DESIGN_HEIGHT );
		if (c.s <= 0.0) c.s = 1.0;
		c.ox = static_cast<int>((w - (DESIGN_WIDTH * c.s)) / 2.0);
		c.oy = static_cast<int>((h - (DESIGN_HEIGHT * c.s)) / 2.0);
		return c;
	}

	static POINT ToDesign( int w, int h, int x, int y )
	{
		const Scale c = ScaleOf( w, h );
		POINT p;
		p.x = static_cast<LONG>(std::floor( (x - c.ox) / c.s ));
		p.y = static_cast<LONG>(std::floor( (y - c.oy) / c.s ));
		return p;
	}

	static RECT KeyRect( int key )
	{
		const int r = kbcore::RowOf( key ), c = kbcore::ColumnOf( key );
		RECT rc;
		rc.left = KEY_LEFT + (c * (KEY_SIZE + KEY_GAP));
		rc.top = KEY_TOP + (r * (KEY_SIZE + KEY_GAP));
		rc.right = rc.left + KEY_SIZE;
		rc.bottom = rc.top + KEY_SIZE;
		return rc;
	}

	static RECT SegmentRect( int keyboard )
	{
		RECT rc;
		rc.left = SEGMENT_LEFT + (keyboard * (SEGMENT_WIDTH + SEGMENT_GAP));
		rc.top = SEGMENT_TOP;
		rc.right = rc.left + SEGMENT_WIDTH;
		rc.bottom = SEGMENT_BOTTOM;
		return rc;
	}

	int HitKey( int w, int h, int x, int y )
	{
		const POINT p = ToDesign( w, h, x, y );
		for (int k = 1; k <= ssvapi::KEY_COUNT; k++)
		{
			const RECT r = KeyRect( k );
			if (PtInRect( &r, p )) return k;
		}
		return 0;
	}

	int HitSelector( int w, int h, int x, int y )
	{
		const POINT p = ToDesign( w, h, x, y );
		for (int k = 0; k < ssvapi::KEYBOARD_COUNT; k++)
		{
			const RECT r = SegmentRect( k );
			if (PtInRect( &r, p )) return k;
		}
		return -1;
	}

	int HitSkin( int w, int h, int x, int y )
	{
		const POINT p = ToDesign( w, h, x, y );
		if (!PtInRect( &SKIN_SWITCH, p )) return -1;
		return (p.x < ((SKIN_SWITCH.left + SKIN_SWITCH.right) / 2)) ? SKIN_MODERN : SKIN_SHUTTLE;
	}

	int HitToggle( int w, int h, int x, int y )
	{
		const POINT p = ToDesign( w, h, x, y );
		for (int i = 0; i < 2; i++)
		{
			if (PtInRect( &TOGGLE_BOX[i], p )) return i;
		}
		return -1;
	}

	bool HitLine( int w, int h, int x, int y )
	{
		const POINT p = ToDesign( w, h, x, y );
		return PtInRect( &LINE_BOX, p ) != FALSE;
	}

	// ---- the helpers ----
	static void Fill( HDC dc, const RECT& r, COLORREF c, int radius = 0 )
	{
		HBRUSH b = CreateSolidBrush( c );
		HPEN pen = CreatePen( PS_NULL, 0, 0 );
		HGDIOBJ ob = SelectObject( dc, b ), op = SelectObject( dc, pen );
		if (radius > 0) RoundRect( dc, r.left, r.top, r.right + 1, r.bottom + 1, radius * 2, radius * 2 );
		else Rectangle( dc, r.left, r.top, r.right + 1, r.bottom + 1 );
		SelectObject( dc, ob );
		SelectObject( dc, op );
		DeleteObject( b );
		DeleteObject( pen );
	}

	static void Frame( HDC dc, const RECT& r, COLORREF c, int width, int radius = 0 )
	{
		HPEN pen = CreatePen( PS_SOLID, width, c );
		HGDIOBJ op = SelectObject( dc, pen ), ob = SelectObject( dc, GetStockObject( NULL_BRUSH ) );
		if (radius > 0) RoundRect( dc, r.left, r.top, r.right + 1, r.bottom + 1, radius * 2, radius * 2 );
		else Rectangle( dc, r.left, r.top, r.right + 1, r.bottom + 1 );
		SelectObject( dc, op );
		SelectObject( dc, ob );
		DeleteObject( pen );
	}

	static HFONT Font( int height, int weight, const char* face )
	{
		return CreateFontA( -height, 0, 0, 0, weight, FALSE, FALSE, FALSE, DEFAULT_CHARSET, OUT_TT_PRECIS, CLIP_DEFAULT_PRECIS, ANTIALIASED_QUALITY, DEFAULT_PITCH | FF_DONTCARE, face );
	}

	static void Text( HDC dc, const RECT& r, const char* text, HFONT font, COLORREF colour, UINT flags )
	{
		HGDIOBJ old = SelectObject( dc, font );
		SetTextColor( dc, colour );
		SetBkMode( dc, TRANSPARENT );
		RECT rc = r;
		DrawTextA( dc, text, -1, &rc, flags | DT_NOPREFIX );
		SelectObject( dc, old );
	}

	static void Lamp( HDC dc, const RECT& r, const char* label, bool lit, COLORREF on, COLORREF off, HFONT font )
	{
		Fill( dc, r, PANEL_EDGE, 5 );
		RECT inner = {r.left + 2, r.top + 2, r.right - 2, r.bottom - 2};
		Fill( dc, inner, lit ? on : off, 4 );
		Text( dc, inner, label, font, lit ? RGB( 12, 14, 12 ) : LAMP_OFF_TEXT, DT_CENTER | DT_VCENTER | DT_SINGLELINE );
	}

	/** The fonts of the drawing (made once for a frame). */
	struct Fonts
	{
		HFONT title, label, big, word, twoLine, hint, mono, monoSmall;
	};

	Fonts g_fontCache[2] = {};
	bool g_fontCached[2] = {false, false};

	void DestroyCachedFonts( void )
	{
		for (int i = 0; i < 2; i++)
		{
			if (!g_fontCached[i]) continue;
			HFONT* f = reinterpret_cast<HFONT*>( &g_fontCache[i] );
			for (int k = 0; k < 8; k++) if (f[k] != NULL) DeleteObject( f[k] );
			g_fontCache[i] = Fonts{};
			g_fontCached[i] = false;
		}
	}

	static void DrawKey( HDC dc, int key, const UiState& s, const Palette& pal, const Fonts& f, bool powered )
	{
		const kbcore::KeyDef& def = kbcore::Key( key );
		RECT r = KeyRect( key );
		const bool down = (s.pressedKey == key);
		const bool hover = (s.hoverKey == key);
		COLORREF face = (def.style == kbcore::STYLE_DATA) ? pal.dataFace : pal.functionFace;
		COLORREF text = (def.style == kbcore::STYLE_DATA) ? pal.dataText : pal.functionText;
		if (!powered)
		{
			face = Mix( face, pal.plate, 0.35 );
			text = Mix( text, pal.plate, 0.35 );
		}
		if (hover && !down) face = Mix( face, RGB( 255, 255, 255 ), pal.shuttle ? 0.18 : 0.12 );
		RECT cap;
		if (pal.shuttle)
		{
			// a flat black square key in the plate: a thin edge, no shine
			RECT hole = {r.left - 1, r.top - 1, r.right + 1, r.bottom + 1};
			Fill( dc, hole, RGB( 70, 72, 70 ), 3 );
			cap = RECT{r.left + (down ? 1 : 0), r.top + (down ? 1 : 0), r.right - (down ? 1 : 0), r.bottom - (down ? 1 : 0)};
			Fill( dc, cap, face, 2 );
		}
		else
		{
			// the key stands in a hole of the panel: the shadow, the side of the key, the cap
			RECT hole = {r.left - 2, r.top - 2, r.right + 2, r.bottom + 3};
			Fill( dc, hole, PANEL_EDGE, 6 );
			const int lift = down ? 0 : 4;
			RECT side = {r.left, r.top + (down ? 2 : 0), r.right, r.bottom};
			Fill( dc, side, Mix( face, RGB( 0, 0, 0 ), 0.45 ), 5 );
			cap = RECT{r.left, r.top + (down ? 2 : 0), r.right, r.bottom - lift};
			Fill( dc, cap, face, 5 );
			RECT shine = {cap.left + 4, cap.top + 2, cap.right - 4, cap.top + 5};
			Fill( dc, shine, Mix( face, RGB( 255, 255, 255 ), 0.28 ), 2 );
		}
		if (down) Frame( dc, cap, AMBER, 2, pal.shuttle ? 2 : 5 );
		if (s.rejectedKey == key) Frame( dc, cap, RED, 2, pal.shuttle ? 2 : 5 );
		RECT tr = {cap.left + 2, cap.top + 3, cap.right - 2, cap.bottom - 2};
		const bool two = (strchr( def.label, '\n' ) != NULL);
		// DrawText takes \r\n as a line break
		std::string t = def.label;
		size_t at = t.find( '\n' );
		if (at != std::string::npos) t.replace( at, 1, "\r\n" );
		const bool word = !two && (t.size() > 2);
		Text( dc, tr, t.c_str(), two ? f.twoLine : (word ? f.word : f.big), text, DT_CENTER | DT_VCENTER | (two ? 0 : DT_SINGLELINE) );
		// the key of the PC that presses it: a small badge in the lower corner (when the hints are on)
		if (s.showHints)
		{
			const std::string hint = kbcore::PcHint( key );
			if (!hint.empty())
			{
				const int width = 8 + (static_cast<int>(hint.size()) * 7);
				RECT badge = {cap.right - width - 3, cap.bottom - 17, cap.right - 3, cap.bottom - 3};
				Fill( dc, badge, pal.hintBack, 4 );
				Text( dc, badge, hint.c_str(), f.hint, pal.hintText, DT_CENTER | DT_VCENTER | DT_SINGLELINE );
			}
		}
	}

	static void DrawScrew( HDC dc, int x, int y )
	{
		RECT r = {x - 6, y - 6, x + 6, y + 6};
		Fill( dc, r, RGB( 92, 94, 92 ), 6 );
		RECT in = {x - 4, y - 4, x + 4, y + 4};
		Fill( dc, in, RGB( 168, 170, 166 ), 4 );
		HPEN pen = CreatePen( PS_SOLID, 2, RGB( 70, 72, 70 ) );
		HGDIOBJ op = SelectObject( dc, pen );
		MoveToEx( dc, x - 3, y + 2, NULL );
		LineTo( dc, x + 3, y - 2 );
		SelectObject( dc, op );
		DeleteObject( pen );
	}

	/** The selector of the keyboard: three segments side by side; the one that is chosen is lit, under each name is the IDP that takes the keys of that keyboard. */
	static void DrawSelector( HDC dc, const UiState& s, const Palette& pal, const Fonts& f )
	{
		Fill( dc, SELECTOR_PANEL, PANEL_EDGE, 8 );
		RECT sel = {SELECTOR_PANEL.left + 3, SELECTOR_PANEL.top + 3, SELECTOR_PANEL.right - 3, SELECTOR_PANEL.bottom - 3};
		Fill( dc, sel, pal.plate, 6 );
		RECT caption = {SEGMENT_LEFT, SELECTOR_PANEL.top + 5, SELECTOR_PANEL.right - 12, SEGMENT_TOP - 1};
		Text( dc, caption, "KEYBOARD", f.label, pal.dim, DT_LEFT | DT_VCENTER | DT_SINGLELINE );
		static const char* const NAMES[ssvapi::KEYBOARD_COUNT] = {"CDR", "PLT", "MS"};
		for (int k = 0; k < ssvapi::KEYBOARD_COUNT; k++)
		{
			const RECT r = SegmentRect( k );
			const bool chosen = (s.keyboard == k);
			const int idp = s.vessel ? kbcore::ReceivingIdp( s.api, k ) : 0;
			const bool powered = (idp > 0) && (s.api.idp[idp - 1].powered != 0);
			RECT hole = {r.left - 1, r.top - 1, r.right + 1, r.bottom + 1};
			Fill( dc, hole, PANEL_EDGE, 5 );
			Fill( dc, r, chosen ? AMBER : (pal.shuttle ? RGB( 14, 14, 14 ) : KEY_FUNCTION_FACE), 4 );
			RECT name = {r.left, r.top + 2, r.right, r.top + 18};
			Text( dc, name, NAMES[k], f.word, chosen ? RGB( 20, 20, 20 ) : RGB( 238, 238, 234 ), DT_CENTER | DT_VCENTER | DT_SINGLELINE );
			char route[24];
			if (idp > 0) snprintf( route, sizeof( route ), powered ? "IDP %d" : "IDP %d  OFF", idp );
			else snprintf( route, sizeof( route ), "NO IDP" );
			RECT rt = {r.left, r.top + 17, r.right, r.bottom - 1};
			COLORREF routeColour = chosen ? RGB( 60, 40, 0 ) : (powered ? LAMP_GREEN : RGB( 150, 154, 158 ));
			Text( dc, rt, route, f.label, routeColour, DT_CENTER | DT_VCENTER | DT_SINGLELINE );
		}
	}

	static void DrawToggle( HDC dc, int i, const char* label, bool on, const Palette& pal, const Fonts& f )
	{
		Fill( dc, TOGGLE_BOX[i], PANEL_EDGE, 6 );
		RECT in = {TOGGLE_BOX[i].left + 2, TOGGLE_BOX[i].top + 2, TOGGLE_BOX[i].right - 2, TOGGLE_BOX[i].bottom - 2};
		Fill( dc, in, on ? AMBER : (pal.shuttle ? RGB( 60, 62, 60 ) : RGB( 46, 48, 50 )), 4 );
		Text( dc, in, label, f.label, on ? RGB( 20, 20, 20 ) : RGB( 170, 174, 178 ), DT_CENTER | DT_VCENTER | DT_SINGLELINE );
	}

	void Paint( HDC hdc, int w, int h, const UiState& s )
	{
		const Scale sc = ScaleOf( w, h );
		const Palette pal = PaletteOf( s.skin );
		// the background of the whole window
		RECT all = {0, 0, w, h};
		Fill( hdc, all, pal.window );
		const int saved = SaveDC( hdc );
		SetGraphicsMode( hdc, GM_ADVANCED );
		SetMapMode( hdc, MM_ANISOTROPIC );
		SetWindowExtEx( hdc, DESIGN_WIDTH, DESIGN_HEIGHT, NULL );
		SetViewportExtEx( hdc, static_cast<int>(DESIGN_WIDTH * sc.s), static_cast<int>(DESIGN_HEIGHT * sc.s), NULL );
		SetViewportOrgEx( hdc, sc.ox, sc.oy, NULL );

		const int kb = s.keyboard;
		const int idp = s.vessel ? kbcore::ReceivingIdp( s.api, kb ) : 0;
		const bool powered = s.vessel && (idp > 0) && (s.api.idp[idp - 1].powered != 0);
		// fonts are cached per skin (created once, not 8 CreateFont/DeleteObject calls on every 20 Hz window paint)
		Fonts* cache = g_fontCache;
		bool* cached = g_fontCached;
		const int ci = pal.shuttle ? 1 : 0;
		if (!cached[ci])
		{
			Fonts& c = cache[ci];
			c.title = Font( 17, FW_BOLD, "Segoe UI" );
			c.label = Font( 11, FW_SEMIBOLD, "Segoe UI" );
			c.big = pal.shuttle ? Font( 28, FW_NORMAL, "Bahnschrift SemiCondensed" ) : Font( 22, FW_BOLD, "Segoe UI" );
			c.word = pal.shuttle ? Font( 16, FW_NORMAL, "Bahnschrift SemiCondensed" ) : Font( 15, FW_BOLD, "Segoe UI" );
			c.twoLine = pal.shuttle ? Font( 13, FW_NORMAL, "Bahnschrift SemiCondensed" ) : Font( 11, FW_BOLD, "Segoe UI" );
			c.hint = Font( 11, FW_BOLD, "Segoe UI" );
			c.mono = Font( 22, FW_BOLD, "Consolas" );
			c.monoSmall = Font( 13, FW_NORMAL, "Consolas" );
			cached[ci] = true;
		}
		const Fonts& f = cache[ci];

		// ---- the plate of the panel ----
		RECT plate = {6, 6, DESIGN_WIDTH - 6, DESIGN_HEIGHT - 6};
		Fill( hdc, plate, pal.plate, 10 );
		Frame( hdc, plate, pal.plateLight, 1, 10 );

		// ---- the header: the name, the switch of the looks, the external input ----
		RECT title = {16, 10, 170, 28};
		Text( hdc, title, "DPS  KEYBOARD", f.title, pal.text, DT_LEFT | DT_VCENTER | DT_SINGLELINE );
		RECT sub = {16, 28, 170, 44};
		Text( hdc, sub, s.vessel ? "DPS OF THE ORBITER" : "NO ORBITER OF SSV", f.label, s.vessel ? pal.dim : RGB( 160, 90, 0 ), DT_LEFT | DT_VCENTER | DT_SINGLELINE );
		Fill( hdc, SKIN_SWITCH, PANEL_EDGE, 6 );
		for (int i = 0; i < SKIN_COUNT; i++)
		{
			const int half = (SKIN_SWITCH.right - SKIN_SWITCH.left) / 2;
			RECT seg = {SKIN_SWITCH.left + 2 + (i * half), SKIN_SWITCH.top + 2, SKIN_SWITCH.left + ((i + 1) * half) - 2, SKIN_SWITCH.bottom - 2};
			Fill( hdc, seg, (s.skin == i) ? AMBER : RGB( 46, 48, 50 ), 4 );
			Text( hdc, seg, SkinName( i ), f.label, (s.skin == i) ? RGB( 20, 20, 20 ) : RGB( 150, 154, 158 ), DT_CENTER | DT_VCENTER | DT_SINGLELINE );
		}
		char ext[48];
		snprintf( ext, sizeof( ext ), s.udpListening ? "EXT  UDP %d" : "EXT  OFF", s.udpPort );
		RECT extText = {176, 28, 298, 44};
		Text( hdc, extText, ext, f.label, pal.dim, DT_RIGHT | DT_VCENTER | DT_SINGLELINE );
		RECT extLamp = {306, 12, 322, 24};
		Lamp( hdc, extLamp, "", s.udpListening && ((s.udpActivity > 0) || ((s.frame / 20) % 6 == 0)), LAMP_GREEN, LAMP_GREEN_DARK, f.label );

		// ---- the CRT: the status of the IDP and the scratch pad ----
		Fill( hdc, DISPLAY, PANEL_EDGE, 8 );
		RECT crt = {DISPLAY.left + 5, DISPLAY.top + 5, DISPLAY.right - 5, DISPLAY.bottom - 5};
		Fill( hdc, crt, CRT_BACK, 5 );
		RECT statusText = {crt.left + 8, crt.top + 4, crt.right - 8, crt.top + 20};
		RECT padText = {crt.left + 8, crt.top + 24, crt.right - 8, crt.bottom - 4};
		if (powered)
		{
			const ssvapi::IdpState& d = s.api.idp[idp - 1];
			static const char* const MF[3] = {"GNC", "SM", "PL"};
			char spec[16], disp[16], mm[16], info[120];
			snprintf( spec, sizeof( spec ), d.spec >= 0 ? "%d" : "--", d.spec );
			snprintf( disp, sizeof( disp ), d.disp >= 0 ? "%d" : "--", d.disp );
			snprintf( mm, sizeof( mm ), s.api.majorMode > 0 ? "%d" : "---", s.api.majorMode );
			snprintf( info, sizeof( info ), "IDP%d %s  MM %s  SPEC %s  DISP %s", idp, ((d.majorFunction >= 0) && (d.majorFunction <= 2)) ? MF[d.majorFunction] : "?", mm, spec, disp );
			Text( hdc, statusText, info, f.monoSmall, CRT_DIM, DT_LEFT | DT_SINGLELINE );
			std::string pad = d.scratchPad;
			if (((s.frame / 12) % 2 == 0) && (d.completeLine == 0 || pad.empty())) pad += "_";
			Text( hdc, padText, pad.c_str(), f.mono, CRT_TEXT, DT_LEFT | DT_VCENTER | DT_SINGLELINE | DT_END_ELLIPSIS );
		}
		else
		{
			// no power: the CRT is dark
			Text( hdc, statusText, s.vessel ? ((idp > 0) ? "" : "NO IDP HAS THIS KEYBOARD") : "", f.monoSmall, CRT_DIM, DT_LEFT | DT_SINGLELINE );
		}

		// ---- the selector of the keyboard ----
		DrawSelector( hdc, s, pal, f );

		// ---- the keys ----
		if (pal.shuttle)
		{
			// the plate of the keyboard of the cockpit: a frame and the screws in the corners
			Fill( hdc, KEY_PLATE, RGB( 60, 62, 60 ), 4 );
			RECT in = {KEY_PLATE.left + 2, KEY_PLATE.top + 2, KEY_PLATE.right - 2, KEY_PLATE.bottom - 2};
			Fill( hdc, in, pal.plateLight, 3 );
			RECT mid = {KEY_PLATE.left + 10, KEY_PLATE.top + 10, KEY_PLATE.right - 10, KEY_PLATE.bottom - 10};
			Fill( hdc, mid, RGB( 120, 122, 118 ), 2 );
			DrawScrew( hdc, KEY_PLATE.left + 8, KEY_PLATE.top + 8 );
			DrawScrew( hdc, KEY_PLATE.right - 8, KEY_PLATE.top + 8 );
			DrawScrew( hdc, KEY_PLATE.left + 8, KEY_PLATE.bottom - 8 );
			DrawScrew( hdc, KEY_PLATE.right - 8, KEY_PLATE.bottom - 8 );
		}
		for (int k = 1; k <= ssvapi::KEY_COUNT; k++) DrawKey( hdc, k, s, pal, f, powered );

		// ---- the line of the fast entry ----
		Fill( hdc, LINE_BOX, PANEL_EDGE, 6 );
		RECT lineIn = {LINE_BOX.left + 3, LINE_BOX.top + 3, LINE_BOX.right - 3, LINE_BOX.bottom - 3};
		Fill( hdc, lineIn, s.typing ? Mix( CRT_BACK, AMBER, 0.12 ) : CRT_BACK, 4 );
		RECT lineText = {lineIn.left + 8, lineIn.top, lineIn.right - 8, lineIn.bottom};
		if (s.typing)
		{
			std::string t = s.line;
			if ((s.frame / 12) % 2 == 0) t += "_";
			Text( hdc, lineText, t.c_str(), f.monoSmall, AMBER, DT_LEFT | DT_VCENTER | DT_SINGLELINE | DT_END_ELLIPSIS );
		}
		else
		{
			Text( hdc, lineText, "Tab: type a line (ITEM 1 +5 EXEC)", f.monoSmall, DIM_TEXT, DT_LEFT | DT_VCENTER | DT_SINGLELINE | DT_END_ELLIPSIS );
		}

		// ---- the switches: the hints on the keys, the keys of the PC in the window of the simulation ----
		DrawToggle( hdc, TOGGLE_HINTS, "PC KEY HINTS", s.showHints, pal, f );
		DrawToggle( hdc, TOGGLE_CAPTURE, s.capture ? "SIM KEYS: ON" : "SIM KEYS: OFF", s.capture, pal, f );

		RestoreDC( hdc, saved );
	}
}
