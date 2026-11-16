/****************************************************************************
  This file is part of Space Shuttle Vessel
  The external MDU (the plugin SSV_MDU): the picture of a display of the orbiter (CDR1, PLT1, the CRTs, the aft display...) in a window of its own. The orbiter paints the picture
  (the pages of the DPS, the flight instruments) through the message MSG_MDU_PAINT of SSV_ExternalAPI.h, so the picture is what the glass of the cockpit shows, and it is black when the
  display has no power. The keys of the edge menu are pressed with the mouse or with the keys 1 to 5.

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
#define STRICT
#define ORBITER_MODULE
#include <Orbitersdk.h>
#include <SSV_PluginSupport.h>
#include "MduCore.h"
#include "resource.h"
#include <cstdio>
#include <vector>


namespace
{
	constexpr const char* CONFIG_FILE = "Config\\SSV\\ExternalMDU.cfg";
	constexpr int MAX_WINDOWS = 8;// the windows that can be open at the same time
	constexpr int TIMER_ID = 1;
	constexpr int DEFAULT_PERIOD_MS = 100;// the picture is made again 10 times a second
	constexpr int MIN_PERIOD_MS = 33;
	constexpr int PRESS_TICKS = 3;// how long the key of the edge menu that was pressed stays lit

	// the look: the bezel and the lamps of the other plugin (the keyboard)
	constexpr COLORREF BEZEL = RGB( 34, 36, 38 );
	constexpr COLORREF PANEL = RGB( 52, 54, 57 );
	constexpr COLORREF PANEL_EDGE = RGB( 18, 19, 20 );
	constexpr COLORREF TEXT_DIM = RGB( 130, 134, 138 );
	constexpr COLORREF AMBER = RGB( 255, 176, 32 );
	constexpr COLORREF GREEN = RGB( 70, 230, 110 );
	constexpr COLORREF RED = RGB( 220, 60, 50 );
	constexpr COLORREF CYAN = RGB( 80, 220, 230 );

	struct Config
	{
		int period = DEFAULT_PERIOD_MS;
		bool gdi = false;// Picture = Gdi: the pages of GDI (without the Sketchpad of the cockpit)
		std::vector<int> displays = {ssvapi::MDU_CDR1, ssvapi::MDU_CDR2, ssvapi::MDU_PLT1, ssvapi::MDU_PLT2, ssvapi::MDU_MFD1, ssvapi::MDU_MFD2, ssvapi::MDU_CRT1, ssvapi::MDU_CRT2, ssvapi::MDU_CRT3, ssvapi::MDU_CRT4, ssvapi::MDU_AFD1};// the displays that new windows take, one after another
	};

	/** One window. */
	struct Slot
	{
		HWND dlg = NULL;
		int mdu = 0;
		HDC memDc = NULL;// the picture of the display, 512 x 512
		HBITMAP bitmap = NULL;
		HGDIOBJ oldBitmap = NULL;
		OBJHANDLE vessel = NULL;
		bool haveVessel = false;
		ssvapi::MduPaint info = {};
		int hoverKey = -1;
		int pressedKey = -1;
		int pressTicks = 0;
		unsigned frame = 0;
	};

	HINSTANCE g_inst = NULL;
	Config g_config;
	Slot g_slot[MAX_WINDOWS];
	DWORD g_command = 0;

	void ReadConfig()
	{
		ssvplugin::ReadKeyValueFile( CONFIG_FILE, []( const std::string& key, const std::string& value ) {
			if (!_stricmp( key.c_str(), "RefreshMs" ))
			{
				g_config.period = atoi( value.c_str() );
				if (g_config.period < MIN_PERIOD_MS) g_config.period = MIN_PERIOD_MS;
			}
			else if (!_stricmp( key.c_str(), "Picture" )) g_config.gdi = !_stricmp( value.c_str(), "Gdi" );
			else if (!_stricmp( key.c_str(), "Displays" ))
			{
				// "Displays = CDR1, PLT1, MFD1": the displays that the windows take when they are opened, one after another
				int bad = 0;
				const std::vector<int> list = mducore::ParseDisplays( value, &bad );
				if (bad > 0) oapiWriteLogV( "(SSV_MDU) the line is not understood: %s = %s", key.c_str(), value.c_str() );
				else if (!list.empty()) g_config.displays = list;
			}
		} );
	}

	// ---------------------------------------------------------------- the picture of the display
	bool CreatePicture( Slot& s )
	{
		HDC screen = ::GetDC( NULL );
		s.memDc = CreateCompatibleDC( screen );
		BITMAPINFO bi = {};
		bi.bmiHeader.biSize = sizeof( BITMAPINFOHEADER );
		bi.bmiHeader.biWidth = ssvapi::MDU_SIZE;
		bi.bmiHeader.biHeight = -ssvapi::MDU_SIZE;// from the top
		bi.bmiHeader.biPlanes = 1;
		bi.bmiHeader.biBitCount = 32;
		bi.bmiHeader.biCompression = BI_RGB;
		void* bits = NULL;
		s.bitmap = CreateDIBSection( screen, &bi, DIB_RGB_COLORS, &bits, NULL, 0 );
		::ReleaseDC( NULL, screen );
		if ((s.memDc == NULL) || (s.bitmap == NULL))
		{
			if (s.memDc != NULL) DeleteDC( s.memDc );
			s.memDc = NULL;
			return false;
		}
		s.oldBitmap = SelectObject( s.memDc, s.bitmap );
		return true;
	}

	void DestroyPicture( Slot& s )
	{
		if (s.memDc == NULL) return;
		SelectObject( s.memDc, s.oldBitmap );
		DeleteObject( s.bitmap );
		DeleteDC( s.memDc );
		s.memDc = NULL;
		s.bitmap = NULL;
	}

	/** Asks the orbiter for the picture of the display of the window. */
	void Refresh( Slot& s )
	{
		s.vessel = ssvapi::FindVessel( s.vessel );
		s.haveVessel = false;
		s.info = {};
		if ((s.vessel == NULL) || (s.memDc == NULL)) return;
		ssvapi::MduPaint p = {};
		p.version = ssvapi::API_VERSION;
		p.size = static_cast<int>(sizeof( p ));
		p.mdu = s.mdu;
		p.hdc = s.memDc;
		p.flags = g_config.gdi ? ssvapi::MDU_PAINT_GDI : 0;
		if (static_cast<VESSEL3*>(oapiGetVesselInterface( s.vessel ))->clbkGeneric( ssvapi::MSG_MDU_PAINT, 0, &p ) == 1)
		{
			s.info = p;
			s.haveVessel = true;
		}
	}

	void SetMdu( Slot& s, int mdu )
	{
		s.mdu = mdu;
		s.hoverKey = -1;
		char title[64];
		sprintf_s( title, "SSV MDU - %s", ssvapi::MduName( mdu ) );
		if (s.dlg != NULL) SetWindowTextA( s.dlg, title );
		Refresh( s );
	}

	void PressEdgeKey( Slot& s, int key )
	{
		if ((key < 0) || (key >= ssvapi::MDU_BUTTON_COUNT) || (s.vessel == NULL)) return;
		ssvapi::MduButton b = {s.mdu, key, 0};
		static_cast<VESSEL3*>(oapiGetVesselInterface( s.vessel ))->clbkGeneric( ssvapi::MSG_MDU_BUTTON, 0, &b );
		s.pressedKey = key;
		s.pressTicks = PRESS_TICKS;
		Refresh( s );
	}

	// ---------------------------------------------------------------- drawing
	HFONT MakeFont( int height, int weight, const char* face )
	{
		return CreateFontA( -height, 0, 0, 0, weight, FALSE, FALSE, FALSE, DEFAULT_CHARSET, OUT_TT_PRECIS, CLIP_DEFAULT_PRECIS, ANTIALIASED_QUALITY, DEFAULT_PITCH | FF_DONTCARE, face );
	}

	void FillBox( HDC dc, const RECT& r, COLORREF colour, int radius )
	{
		HBRUSH brush = CreateSolidBrush( colour );
		HPEN pen = CreatePen( PS_SOLID, 1, colour );
		HGDIOBJ ob = SelectObject( dc, brush ), op = SelectObject( dc, pen );
		if (radius > 0) RoundRect( dc, r.left, r.top, r.right, r.bottom, radius, radius );
		else Rectangle( dc, r.left, r.top, r.right, r.bottom );
		SelectObject( dc, ob );
		SelectObject( dc, op );
		DeleteObject( brush );
		DeleteObject( pen );
	}

	void FrameBox( HDC dc, const RECT& r, COLORREF colour, int width )
	{
		HPEN pen = CreatePen( PS_SOLID, width, colour );
		HGDIOBJ op = SelectObject( dc, pen ), ob = SelectObject( dc, GetStockObject( NULL_BRUSH ) );
		Rectangle( dc, r.left, r.top, r.right, r.bottom );
		SelectObject( dc, op );
		SelectObject( dc, ob );
		DeleteObject( pen );
	}

	RECT ToRect( const mducore::Box& b )
	{
		return RECT{b.x, b.y, b.x + b.w, b.y + b.h};
	}

	void PutText( HDC dc, const RECT& r, const char* text, HFONT font, COLORREF colour, UINT flags )
	{
		HGDIOBJ old = SelectObject( dc, font );
		SetTextColor( dc, colour );
		SetBkMode( dc, TRANSPARENT );
		RECT rc = r;
		DrawTextA( dc, text, -1, &rc, flags | DT_NOPREFIX | DT_SINGLELINE | DT_VCENTER );
		SelectObject( dc, old );
	}

	void DrawArrow( HDC dc, const RECT& r, bool right, bool hot )
	{
		FillBox( dc, r, hot ? RGB( 70, 73, 77 ) : PANEL, 6 );
		FrameBox( dc, r, PANEL_EDGE, 1 );
		const int cx = (r.left + r.right) / 2, cy = (r.top + r.bottom) / 2, d = right ? 5 : -5;
		POINT tri[3] = {{cx - d, cy - 7}, {cx + d, cy}, {cx - d, cy + 7}};
		HBRUSH brush = CreateSolidBrush( AMBER );
		HPEN pen = CreatePen( PS_SOLID, 1, AMBER );
		HGDIOBJ ob = SelectObject( dc, brush ), op = SelectObject( dc, pen );
		Polygon( dc, tri, 3 );
		SelectObject( dc, ob );
		SelectObject( dc, op );
		DeleteObject( brush );
		DeleteObject( pen );
	}

	void DrawLamp( HDC dc, const RECT& r, const char* text, bool on, COLORREF colour, HFONT font )
	{
		const COLORREF dark = RGB( GetRValue( colour ) / 5, GetGValue( colour ) / 5, GetBValue( colour ) / 5 );
		FillBox( dc, r, on ? colour : dark, 5 );
		FrameBox( dc, r, PANEL_EDGE, 1 );
		PutText( dc, r, text, font, on ? RGB( 12, 12, 12 ) : RGB( GetRValue( colour ) / 2, GetGValue( colour ) / 2, GetBValue( colour ) / 2 ), DT_CENTER );
	}

	void Paint( HDC dc, int w, int h, const Slot& s )
	{
		const RECT all = {0, 0, w, h};
		FillBox( dc, all, BEZEL, 0 );
		HFONT fName = MakeFont( 19, FW_BOLD, "Consolas" );
		HFONT fSmall = MakeFont( 11, FW_SEMIBOLD, "Segoe UI" );

		// ---- the bar: the arrows with the name of the display, the lamps ----
		const mducore::Box bar = mducore::BarBox( w, h );
		RECT barRect = ToRect( bar );
		FillBox( dc, barRect, PANEL, 0 );
		const RECT left = ToRect( mducore::ArrowBox( 0, w ) ), right = ToRect( mducore::ArrowBox( 1, w ) );
		DrawArrow( dc, left, false, false );
		DrawArrow( dc, right, true, false );
		RECT nameRect = {left.right + 4, 0, right.left - 4, bar.h};
		PutText( dc, nameRect, ssvapi::MduName( s.mdu ), fName, AMBER, DT_CENTER );

		const bool powered = s.haveVessel && s.info.available && s.info.powered;
		RECT pwr = {right.right + 12, 8, right.right + 12 + 70, bar.h - 8};
		DrawLamp( dc, pwr, powered ? "POWER" : "NO POWER", powered || s.haveVessel, powered ? GREEN : RED, fSmall );
		if (s.haveVessel && s.info.available && s.info.idp > 0)
		{
			char idp[16];
			sprintf_s( idp, "IDP %d", s.info.idp );
			RECT r = {pwr.right + 8, 8, pwr.right + 8 + 46, bar.h - 8};
			DrawLamp( dc, r, idp, powered, GREEN, fSmall );
			if (powered)
			{
				RECT pg = {r.right + 10, 0, w - mducore::MARGIN, bar.h};
				PutText( dc, pg, mducore::PageName( s.info.page ), fSmall, TEXT_DIM, DT_LEFT );
			}
		}

		// ---- the picture ----
		const mducore::Box pic = mducore::PictureBox( w, h );
		if (pic.w > 0)
		{
			RECT frame = {pic.x - 3, pic.y - 3, pic.x + pic.w + 3, pic.y + pic.h + 3};
			FillBox( dc, frame, PANEL_EDGE, 8 );
			if (s.haveVessel && s.info.available)
			{
				SetStretchBltMode( dc, HALFTONE );
				SetBrushOrgEx( dc, 0, 0, NULL );
				StretchBlt( dc, pic.x, pic.y, pic.w, pic.h, s.memDc, 0, 0, ssvapi::MDU_SIZE, ssvapi::MDU_SIZE, SRCCOPY );
				// the keys of the edge menu: the one under the mouse and the one that was pressed
				if (powered)
				{
					if (s.hoverKey >= 0) FrameBox( dc, ToRect( mducore::EdgeKeyBox( w, h, s.hoverKey ) ), CYAN, 1 );
					if (s.pressedKey >= 0) FrameBox( dc, ToRect( mducore::EdgeKeyBox( w, h, s.pressedKey ) ), AMBER, 2 );
				}
			}
			else
			{
				RECT black = {pic.x, pic.y, pic.x + pic.w, pic.y + pic.h};
				FillBox( dc, black, RGB( 0, 0, 0 ), 0 );
				const char* message = !s.haveVessel ? "NO SSV ORBITER" : "THIS DISPLAY IS NOT IN THE ORBITER";
				PutText( dc, black, message, fSmall, TEXT_DIM, DT_CENTER );
			}
		}
		DeleteObject( fName );
		DeleteObject( fSmall );
	}

	// ---------------------------------------------------------------- the window
	Slot* SlotOf( HWND dlg )
	{
		return reinterpret_cast<Slot*>(GetWindowLongPtr( dlg, GWLP_USERDATA ));
	}

	void PaintWindow( HWND dlg, const Slot& s )
	{
		PAINTSTRUCT ps;
		HDC dc = BeginPaint( dlg, &ps );
		RECT rc;
		GetClientRect( dlg, &rc );
		const int w = rc.right - rc.left, h = rc.bottom - rc.top;
		if ((w > 0) && (h > 0))
		{
			HDC mem = CreateCompatibleDC( dc );
			HBITMAP bmp = CreateCompatibleBitmap( dc, w, h );
			HGDIOBJ old = SelectObject( mem, bmp );
			Paint( mem, w, h, s );
			BitBlt( dc, 0, 0, w, h, mem, 0, 0, SRCCOPY );
			SelectObject( mem, old );
			DeleteObject( bmp );
			DeleteDC( mem );
		}
		EndPaint( dlg, &ps );
	}

	void OnKeyDown( Slot& s, WPARAM vk )
	{
		if (vk == VK_ESCAPE) {oapiCloseDialog( s.dlg ); return;}
		if ((vk == VK_LEFT) || (vk == VK_PRIOR)) {SetMdu( s, mducore::NextMdu( s.mdu, -1 ) ); return;}
		if ((vk == VK_RIGHT) || (vk == VK_NEXT)) {SetMdu( s, mducore::NextMdu( s.mdu, 1 ) ); return;}
		if ((vk >= '1') && (vk <= '9')) PressEdgeKey( s, mducore::EdgeKeyFromChar( static_cast<char>(vk) ) );
		else if ((vk >= VK_NUMPAD1) && (vk <= VK_NUMPAD9)) PressEdgeKey( s, mducore::EdgeKeyFromChar( static_cast<char>('1' + (vk - VK_NUMPAD1)) ) );
	}

	INT_PTR CALLBACK DialogProc( HWND dlg, UINT message, WPARAM wParam, LPARAM lParam )
	{
		if (message == WM_INITDIALOG)
		{
			Slot* s = reinterpret_cast<Slot*>(lParam);
			SetWindowLongPtr( dlg, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(s) );
			s->dlg = dlg;
			s->hoverKey = -1;
			s->pressedKey = -1;
			if (!CreatePicture( *s )) oapiWriteLog( "(SSV_MDU) [ERROR] the picture of the display could not be created" );
			SetMdu( *s, s->mdu );
			SetTimer( dlg, TIMER_ID, static_cast<UINT>(g_config.period), NULL );
			return TRUE;
		}
		Slot* s = SlotOf( dlg );
		if (s == NULL) return oapiDefDialogProc( dlg, message, wParam, lParam );
		RECT rc;
		switch (message)
		{
			case WM_DESTROY:
				KillTimer( dlg, TIMER_ID );
				DestroyPicture( *s );
				s->dlg = NULL;
				return TRUE;
			case WM_GETMINMAXINFO:
			{
				MINMAXINFO* mm = reinterpret_cast<MINMAXINFO*>(lParam);
				mm->ptMinTrackSize.x = 300;
				mm->ptMinTrackSize.y = 360;
				return TRUE;
			}
			case WM_ERASEBKGND:
				SetWindowLongPtr( dlg, DWLP_MSGRESULT, 1 );
				return TRUE;
			case WM_PAINT:
				PaintWindow( dlg, *s );
				return TRUE;
			case WM_SIZE:
				InvalidateRect( dlg, NULL, FALSE );
				return TRUE;
			case WM_TIMER:
				Refresh( *s );
				s->frame++;
				if ((s->pressTicks > 0) && (--s->pressTicks == 0)) s->pressedKey = -1;
				InvalidateRect( dlg, NULL, FALSE );
				return TRUE;
			case WM_LBUTTONDOWN:
			{
				GetClientRect( dlg, &rc );
				const int x = static_cast<short>(LOWORD( lParam )), y = static_cast<short>(HIWORD( lParam ));
				const int arrow = mducore::HitArrow( rc.right, rc.bottom, x, y );
				const int key = mducore::HitEdgeKey( rc.right, rc.bottom, x, y );
				if (arrow >= 0) SetMdu( *s, mducore::NextMdu( s->mdu, arrow == 0 ? -1 : 1 ) );
				else if (key >= 0) PressEdgeKey( *s, key );
				InvalidateRect( dlg, NULL, FALSE );
				return TRUE;
			}
			case WM_MOUSEMOVE:
				GetClientRect( dlg, &rc );
				s->hoverKey = mducore::HitEdgeKey( rc.right, rc.bottom, static_cast<short>(LOWORD( lParam )), static_cast<short>(HIWORD( lParam )) );
				return TRUE;
			case WM_MOUSEWHEEL:
				SetMdu( *s, mducore::NextMdu( s->mdu, (GET_WHEEL_DELTA_WPARAM( wParam ) > 0) ? -1 : 1 ) );
				return TRUE;
			case WM_KEYDOWN:
				if (!(lParam & 0x40000000)) OnKeyDown( *s, wParam );
				InvalidateRect( dlg, NULL, FALSE );
				return TRUE;
			case WM_COMMAND:
				if (LOWORD( wParam ) == IDCANCEL) {oapiCloseDialog( dlg ); return TRUE;}
				break;
			case WM_CLOSE:
				oapiCloseDialog( dlg );
				return TRUE;
		}
		return oapiDefDialogProc( dlg, message, wParam, lParam );
	}

	void OpenWindow( void* context )
	{
		// a new window: the first free slot, with the first display of the list that no window shows
		Slot* free = nullptr;
		bool open[ssvapi::MDU_COUNT] = {};
		for (Slot& s : g_slot)
		{
			if (s.dlg != NULL) open[s.mdu] = true;
			else if (free == nullptr) free = &s;
		}
		if (free == nullptr)
		{
			oapiWriteLogV( "(SSV_MDU) %d windows are open, no more", MAX_WINDOWS );
			return;
		}
		free->mdu = mducore::PickDisplay( g_config.displays, open );
		oapiOpenDialogEx( g_inst, IDD_MDU, DialogProc, DLG_ALLOWMULTI, free );
	}
}


DLLCLBK void InitModule( HINSTANCE hDLL )
{
	g_inst = hDLL;
	ReadConfig();
	g_command = oapiRegisterCustomCmd( const_cast<char*>("SSV MDU"), const_cast<char*>("A display of the orbiter (MDU) in a window of its own: the picture of the glass of the cockpit, with its power. Every call opens another window."), OpenWindow, NULL );
}

DLLCLBK void ExitModule( HINSTANCE hDLL )
{
	oapiUnregisterCustomCmd( g_command );
	for (Slot& s : g_slot)
	{
		if (s.dlg != NULL) oapiCloseDialog( s.dlg );
	}
}
