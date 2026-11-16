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
#include <cmath>
#include <cstdio>


namespace kbui
{
	// ---- the places (the units of the drawing) ----
	static const RECT HEADER = {0, 0, DESIGN_WIDTH, 44};
	static const RECT DISPLAY = {20, 52, 500, 132};
	static const RECT SELECTOR_PANEL = {20, 142, 500, 254};
	static const POINT KNOB_CENTRE = {104, 208};
	static const int KNOB_RADIUS = 28;
	static const POINT KNOB_LABELS[ssvapi::KEYBOARD_COUNT] = {{54, 168}, {104, 160}, {154, 168}};
	static const int LABEL_HALF_WIDTH = 28;
	static const int LABEL_HALF_HEIGHT = 16;
	static const int KEY_LEFT = 24;
	static const int KEY_TOP = 272;
	static const int KEY_WIDTH = 112;
	static const int KEY_HEIGHT = 40;
	static const int KEY_GAP = 8;
	static const RECT LINE_BOX = {24, 660, 496, 692};
	static const RECT SKIN_SWITCH = {326, 28, 496, 46};// two halves: MODERN | SHUTTLE
	static const RECT KEY_PLATE = {12, 260, DESIGN_WIDTH - 12, 656};// the plate under the keys (the look of the cockpit)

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
	static const COLORREF AMBER_DARK = RGB( 78, 52, 8 );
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
		COLORREF knob;
		COLORREF functionFace, functionText, dataFace, dataText;
		COLORREF hintBack, hintText;
	};

	static Palette PaletteOf( int skin )
	{
		if (skin == SKIN_SHUTTLE)
		{
			// the plate of the panels of the cockpit: light grey, the keys black with white letters
			return Palette{true, RGB( 84, 86, 84 ), RGB( 150, 152, 148 ), RGB( 186, 188, 184 ), RGB( 22, 22, 22 ), RGB( 52, 54, 52 ),
				RGB( 20, 20, 20 ), RGB( 14, 14, 14 ), RGB( 240, 240, 236 ), RGB( 14, 14, 14 ), RGB( 240, 240, 236 ), RGB( 232, 232, 226 ), RGB( 24, 24, 24 )};
		}
		return Palette{false, BEZEL, PANEL, PANEL_LIGHT, WHITE_TEXT, DIM_TEXT, KEY_FUNCTION_FACE,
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
		rc.left = KEY_LEFT + (c * (KEY_WIDTH + KEY_GAP));
		rc.top = KEY_TOP + (r * (KEY_HEIGHT + KEY_GAP));
		rc.right = rc.left + KEY_WIDTH;
		rc.bottom = rc.top + KEY_HEIGHT;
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
			RECT r = {KNOB_LABELS[k].x - LABEL_HALF_WIDTH, KNOB_LABELS[k].y - LABEL_HALF_HEIGHT, KNOB_LABELS[k].x + LABEL_HALF_WIDTH, KNOB_LABELS[k].y + LABEL_HALF_HEIGHT};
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

	static void DrawKey( HDC dc, int key, const UiState& s, const Palette& pal, bool powered, HFONT fontLabel, HFONT fontSmall, HFONT fontHint )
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
			// a flat black key in the plate: a thin edge, no shine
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
			const int lift = down ? 0 : 3;
			RECT side = {r.left, r.top + (down ? 2 : 0), r.right, r.bottom};
			Fill( dc, side, Mix( face, RGB( 0, 0, 0 ), 0.45 ), 5 );
			cap = RECT{r.left, r.top + (down ? 2 : 0), r.right, r.bottom - lift};
			Fill( dc, cap, face, 5 );
			RECT shine = {cap.left + 3, cap.top + 2, cap.right - 3, cap.top + 5};
			Fill( dc, shine, Mix( face, RGB( 255, 255, 255 ), 0.28 ), 2 );
		}
		if (down) Frame( dc, cap, AMBER, 2, pal.shuttle ? 2 : 5 );
		if (s.rejectedKey == key) Frame( dc, cap, RED, 2, pal.shuttle ? 2 : 5 );
		RECT tr = {cap.left + 3, cap.top + 4, cap.right - 3, cap.bottom - 2};
		const bool two = (strchr( def.label, '\n' ) != NULL);
		// DrawText takes \r\n as a line break
		std::string t = def.label;
		size_t at = t.find( '\n' );
		if (at != std::string::npos) t.replace( at, 1, "\r\n" );
		Text( dc, tr, t.c_str(), two ? fontSmall : fontLabel, text, DT_CENTER | DT_VCENTER | (two ? 0 : DT_SINGLELINE) );
		// the key of the PC that presses it: a small badge in the corner
		const std::string hint = kbcore::PcHint( key );
		if (!hint.empty())
		{
			const int width = 8 + (static_cast<int>(hint.size()) * 7);
			RECT badge = {cap.right - width - 3, cap.top + 3, cap.right - 3, cap.top + 17};
			Fill( dc, badge, pal.hintBack, 4 );
			Text( dc, badge, hint.c_str(), fontHint, pal.hintText, DT_CENTER | DT_VCENTER | DT_SINGLELINE );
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

	void Paint( HDC hdc, int w, int h, const UiState& s )
	{
		const Scale sc = ScaleOf( w, h );
		// the background of the whole window
		RECT all = {0, 0, w, h};
		const Palette pal = PaletteOf( s.skin );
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
		HFONT fTitle = Font( 17, FW_BOLD, "Segoe UI" );
		HFONT fSmall = Font( 11, FW_SEMIBOLD, "Segoe UI" );
		HFONT fKey = pal.shuttle ? Font( 24, FW_NORMAL, "Bahnschrift SemiCondensed" ) : Font( 17, FW_BOLD, "Segoe UI" );
		HFONT fKeySmall = pal.shuttle ? Font( 13, FW_NORMAL, "Bahnschrift SemiCondensed" ) : Font( 11, FW_BOLD, "Segoe UI" );
		HFONT fHint = Font( 11, FW_BOLD, "Segoe UI" );
		HFONT fLamp = Font( 17, FW_BOLD, "Segoe UI" );// the numbers of the lamps do not change with the look
		HFONT fMono = Font( 24, FW_BOLD, "Consolas" );
		HFONT fMonoSmall = Font( 13, FW_NORMAL, "Consolas" );

		// ---- the plate of the panel ----
		RECT plate = {6, 6, DESIGN_WIDTH - 6, DESIGN_HEIGHT - 6};
		Fill( hdc, plate, pal.plate, 10 );
		Frame( hdc, plate, pal.plateLight, 1, 10 );

		// ---- the header ----
		RECT title = {24, 12, 300, 40};
		Text( hdc, title, "DPS  KEYBOARD", fTitle, pal.text, DT_LEFT | DT_VCENTER | DT_SINGLELINE );
		RECT sub = {24, 30, 300, 46};
		Text( hdc, sub, s.vessel ? "ORBITER  DATA PROCESSING SYSTEM" : "NO ORBITER OF SSV IN FOCUS", fSmall, s.vessel ? pal.dim : RGB( 160, 90, 0 ), DT_LEFT | DT_VCENTER | DT_SINGLELINE );
		char ext[48];
		snprintf( ext, sizeof( ext ), s.udpListening ? "EXT  UDP %d" : "EXT  OFF", s.udpPort );
		RECT extText = {350, 8, 470, 26};
		Text( hdc, extText, ext, fSmall, pal.dim, DT_RIGHT | DT_VCENTER | DT_SINGLELINE );
		RECT extLamp = {478, 12, 496, 24};
		Lamp( hdc, extLamp, "", s.udpListening && ((s.udpActivity > 0) || ((s.frame / 20) % 6 == 0)), LAMP_GREEN, LAMP_GREEN_DARK, fSmall );

		// ---- the switch of the looks ----
		Fill( hdc, SKIN_SWITCH, PANEL_EDGE, 6 );
		for (int i = 0; i < SKIN_COUNT; i++)
		{
			const int half = (SKIN_SWITCH.right - SKIN_SWITCH.left) / 2;
			RECT seg = {SKIN_SWITCH.left + 2 + (i * half), SKIN_SWITCH.top + 2, SKIN_SWITCH.left + (i + 1) * half - 2, SKIN_SWITCH.bottom - 2};
			Fill( hdc, seg, (s.skin == i) ? AMBER : RGB( 46, 48, 50 ), 4 );
			Text( hdc, seg, SkinName( i ), fSmall, (s.skin == i) ? RGB( 20, 20, 20 ) : RGB( 150, 154, 158 ), DT_CENTER | DT_VCENTER | DT_SINGLELINE );
		}

		// ---- the CRT with the scratch pad ----
		Fill( hdc, DISPLAY, PANEL_EDGE, 8 );
		RECT crt = {DISPLAY.left + 5, DISPLAY.top + 5, DISPLAY.right - 5, DISPLAY.bottom - 5};
		Fill( hdc, crt, CRT_BACK, 5 );
		RECT padLabel = {crt.left + 10, crt.top + 4, crt.right - 10, crt.top + 20};
		RECT padText = {crt.left + 10, crt.top + 22, crt.right - 10, crt.top + 56};
		RECT padInfo = {crt.left + 10, crt.bottom - 20, crt.right - 10, crt.bottom - 4};
		if (powered)
		{
			const ssvapi::IdpState& d = s.api.idp[idp - 1];
			Text( hdc, padLabel, "SCRATCH PAD", fMonoSmall, CRT_DIM, DT_LEFT | DT_SINGLELINE );
			std::string pad = d.scratchPad;
			if (((s.frame / 12) % 2 == 0) && (d.completeLine == 0 || pad.empty())) pad += "_";
			Text( hdc, padText, pad.c_str(), fMono, CRT_TEXT, DT_LEFT | DT_VCENTER | DT_SINGLELINE | DT_END_ELLIPSIS );
			static const char* const MF[3] = {"GNC", "SM", "PL"};
			char info[96];
			char spec[16], disp[16];
			snprintf( spec, sizeof( spec ), d.spec >= 0 ? "%d" : "--", d.spec );
			snprintf( disp, sizeof( disp ), d.disp >= 0 ? "%d" : "--", d.disp );
			snprintf( info, sizeof( info ), "IDP %d   %s   SPEC %s   DISP %s", idp, ((d.majorFunction >= 0) && (d.majorFunction <= 2)) ? MF[d.majorFunction] : "?", spec, disp );
			Text( hdc, padInfo, info, fMonoSmall, CRT_TEXT, DT_LEFT | DT_SINGLELINE );
		}
		else
		{
			// no power: the CRT is dark
			Text( hdc, padLabel, s.vessel ? ((idp > 0) ? "" : "NO IDP HAS THIS KEYBOARD") : "", fMonoSmall, CRT_DIM, DT_LEFT | DT_SINGLELINE );
		}

		// ---- the selectors ----
		Fill( hdc, SELECTOR_PANEL, PANEL_EDGE, 8 );
		RECT sel = {SELECTOR_PANEL.left + 3, SELECTOR_PANEL.top + 3, SELECTOR_PANEL.right - 3, SELECTOR_PANEL.bottom - 3};
		Fill( hdc, sel, pal.plate, 6 );
		RECT kbTitle = {30, 148, 180, 162};
		Text( hdc, kbTitle, "KEYBOARD", fSmall, pal.dim, DT_LEFT | DT_SINGLELINE );
		static const char* const KB_LABELS[ssvapi::KEYBOARD_COUNT] = {"CDR", "PLT", "MS"};
		for (int k = 0; k < ssvapi::KEYBOARD_COUNT; k++)
		{
			RECT lr = {KNOB_LABELS[k].x - LABEL_HALF_WIDTH + 4, KNOB_LABELS[k].y - 10, KNOB_LABELS[k].x + LABEL_HALF_WIDTH - 4, KNOB_LABELS[k].y + 10};
			Text( hdc, lr, KB_LABELS[k], fSmall, (k == kb) ? (pal.shuttle ? RGB( 190, 90, 0 ) : AMBER) : pal.text, DT_CENTER | DT_VCENTER | DT_SINGLELINE );
		}
		// the rotary selector: the knob with a pointer to the keyboard (CDR left, PLT up, MS right)
		RECT knobBase = {KNOB_CENTRE.x - KNOB_RADIUS - 5, KNOB_CENTRE.y - KNOB_RADIUS - 5, KNOB_CENTRE.x + KNOB_RADIUS + 5, KNOB_CENTRE.y + KNOB_RADIUS + 5};
		Fill( hdc, knobBase, PANEL_EDGE, KNOB_RADIUS + 5 );
		RECT knob = {KNOB_CENTRE.x - KNOB_RADIUS, KNOB_CENTRE.y - KNOB_RADIUS, KNOB_CENTRE.x + KNOB_RADIUS, KNOB_CENTRE.y + KNOB_RADIUS};
		Fill( hdc, knob, pal.knob, KNOB_RADIUS );
		RECT knobTop = {knob.left + 6, knob.top + 6, knob.right - 6, knob.bottom - 6};
		Fill( hdc, knobTop, Mix( pal.knob, RGB( 255, 255, 255 ), 0.12 ), KNOB_RADIUS - 6 );
		const double angle = (kb == ssvapi::KEYBOARD_CDR) ? 215.0 : ((kb == ssvapi::KEYBOARD_PLT) ? 270.0 : 325.0);// degrees, 0 = to the right, up is 270 on the screen
		const double rad = angle * 3.14159265358979 / 180.0;
		HPEN pen = CreatePen( PS_SOLID, 4, AMBER );
		HGDIOBJ op = SelectObject( hdc, pen );
		MoveToEx( hdc, KNOB_CENTRE.x, KNOB_CENTRE.y, NULL );
		LineTo( hdc, KNOB_CENTRE.x + static_cast<int>(std::cos( rad ) * (KNOB_RADIUS - 4)), KNOB_CENTRE.y + static_cast<int>(std::sin( rad ) * (KNOB_RADIUS - 4)) );
		SelectObject( hdc, op );
		DeleteObject( pen );

		RECT idpTitle = {236, 148, 480, 162};
		Text( hdc, idpTitle, "IDP  (CRT)", fSmall, pal.dim, DT_LEFT | DT_SINGLELINE );
		for (int i = 0; i < ssvapi::IDP_COUNT; i++)
		{
			RECT lr = {236 + (i * 62), 166, 236 + (i * 62) + 56, 192};
			char name[8];
			snprintf( name, sizeof( name ), "%d", i + 1 );
			const bool on = s.vessel && s.api.idp[i].powered;
			const bool takes = s.vessel && (idp == (i + 1));
			// the lamp of an IDP: green when it has power, amber (a frame and the text KBD under it) when it takes the keys of this keyboard
			Lamp( hdc, lr, name, on, LAMP_GREEN, LAMP_GREEN_DARK, fLamp );
			if (takes)
			{
				Frame( hdc, lr, AMBER, 2, 5 );
				RECT tag = {lr.left, lr.bottom + 1, lr.right, lr.bottom + 13};
				Text( hdc, tag, "KBD", fSmall, AMBER, DT_CENTER | DT_SINGLELINE );
			}
		}
		RECT mfTitle = {236, 214, 480, 228};
		Text( hdc, mfTitle, "COMPUTER  (MAJOR FUNCTION)", fSmall, pal.dim, DT_LEFT | DT_SINGLELINE );
		static const char* const MFN[3] = {"GNC", "SM", "PL"};
		for (int m = 0; m < 3; m++)
		{
			RECT lr = {236 + (m * 62), 230, 236 + (m * 62) + 56, 252 - 4};
			Lamp( hdc, lr, MFN[m], powered && (s.api.idp[idp - 1].majorFunction == m), AMBER, AMBER_DARK, fSmall );
		}

		// ---- the keys ----
		if (pal.shuttle)
		{
			// the plate of the keyboard of the cockpit: a frame and the screws in the corners
			Fill( hdc, KEY_PLATE, RGB( 60, 62, 60 ), 4 );
			RECT in = {KEY_PLATE.left + 2, KEY_PLATE.top + 2, KEY_PLATE.right - 2, KEY_PLATE.bottom - 2};
			Fill( hdc, in, pal.plateLight, 3 );
			RECT mid = {KEY_PLATE.left + 12, KEY_PLATE.top + 12, KEY_PLATE.right - 12, KEY_PLATE.bottom - 12};
			Fill( hdc, mid, RGB( 120, 122, 118 ), 2 );
			DrawScrew( hdc, KEY_PLATE.left + 8, KEY_PLATE.top + 8 );
			DrawScrew( hdc, KEY_PLATE.right - 8, KEY_PLATE.top + 8 );
			DrawScrew( hdc, KEY_PLATE.left + 8, KEY_PLATE.bottom - 8 );
			DrawScrew( hdc, KEY_PLATE.right - 8, KEY_PLATE.bottom - 8 );
		}
		for (int k = 1; k <= ssvapi::KEY_COUNT; k++) DrawKey( hdc, k, s, pal, powered, fKey, fKeySmall, fHint );

		// ---- the line of the fast entry ----
		Fill( hdc, LINE_BOX, PANEL_EDGE, 6 );
		RECT lineIn = {LINE_BOX.left + 3, LINE_BOX.top + 3, LINE_BOX.right - 3, LINE_BOX.bottom - 3};
		Fill( hdc, lineIn, s.typing ? Mix( CRT_BACK, AMBER, 0.12 ) : CRT_BACK, 4 );
		RECT lineText = {lineIn.left + 8, lineIn.top, lineIn.right - 8, lineIn.bottom};
		if (s.typing)
		{
			std::string t = s.line;
			if ((s.frame / 12) % 2 == 0) t += "_";
			Text( hdc, lineText, t.c_str(), fMonoSmall, AMBER, DT_LEFT | DT_VCENTER | DT_SINGLELINE | DT_END_ELLIPSIS );
		}
		else
		{
			Text( hdc, lineText, "PC: the letter on the key.  Tab: a line (ITEM 1 +5 EXEC)", fMonoSmall, DIM_TEXT, DT_LEFT | DT_VCENTER | DT_SINGLELINE | DT_END_ELLIPSIS );
		}

		DeleteObject( fTitle );
		DeleteObject( fSmall );
		DeleteObject( fKey );
		DeleteObject( fKeySmall );
		DeleteObject( fHint );
		DeleteObject( fLamp );
		DeleteObject( fMono );
		DeleteObject( fMonoSmall );
		RestoreDC( hdc, saved );
	}
}
