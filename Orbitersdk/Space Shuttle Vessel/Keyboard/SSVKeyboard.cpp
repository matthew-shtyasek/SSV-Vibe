/****************************************************************************
  This file is part of Space Shuttle Vessel
  The external keyboard of the DPS: a plugin of Orbiter (SSV_Keyboard.dll) with a window that looks like the DEU keyboard of the orbiter. Its keys go into the IDPs of the orbiter like the keys of the
  cockpit, and it shows what the IDP shows in its scratch pad and whether it has power. The keys also come from the keyboard of the PC, from the typed line of keys and from the external input (UDP,
  see Doc\SSV Keyboard API.md). The window is opened by Ctrl-F4 ("SSV Keyboard" in the list of the custom functions).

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
#include "ExternalInput.h"
#include <SSV_PluginSupport.h>
#include "KeyboardUI.h"
#include <Orbitersdk.h>
#include "resource.h"
#include <cstdio>
#include <cstring>


namespace
{
	constexpr const char* CONFIG_FILE = "Config\\SSV\\Keyboard.cfg";
	constexpr int TIMER_ID = 1;
	constexpr int TICK_MS = 50;// the window is drawn 20 times a second
	constexpr int PRESS_TICKS = 3;// how long a key stays down in the picture
	constexpr int REJECT_TICKS = 8;// how long the mark of a key that no IDP took stays
	constexpr int ACTIVITY_TICKS = 6;
	constexpr ULONGLONG STATE_PERIOD_MS = 50;// how often the state of the orbiter is read
	constexpr ULONGLONG ENTER_PERIOD_MS = 40;// Enter and Escape can arrive twice (the dialog message and the key message): the second one in this time is ignored
	constexpr size_t MAX_LINE = 120;

	struct Config
	{
		bool udpEnabled = true;
		std::string udpAddress = "127.0.0.1";
		int udpPort = 21500;
		int keyboard = ssvapi::KEYBOARD_CDR;
		int skin = kbui::SKIN_MODERN;// the look of the window at the start (it is changed in the window)
		bool hints = false;// the keys of the PC are shown on the keys at the start (a switch of the window)
		unsigned captureKey = OAPI_KEY_SCROLL;// the key of Orbiter that turns the keys of the PC in the window of the simulation on and off
	};

	HINSTANCE g_inst = NULL;
	DWORD g_command = 0;
	HWND g_dialog = NULL;
	Config g_config;
	kbui::UiState g_ui;
	HDC g_backDc = NULL;
	HBITMAP g_backBmp = NULL;
	HGDIOBJ g_backOld = NULL;
	int g_backW = 0, g_backH = 0;
	// cached comparable snapshot of the visible state (excluding frame, which only drives the blink phase)
	bool g_drawnValid = false;
	ssvapi::KeyboardState g_drawnApi = {};
	std::string g_drawnLine;
	int g_drawnKb = -1, g_drawnPressed = -1, g_drawnRejected = -1, g_drawnHover = -1, g_drawnPort = -1, g_drawnAct = -1, g_drawnSkin = -1;
	bool g_drawnVessel = false, g_drawnTyping = false, g_drawnListen = false, g_drawnHints = false, g_drawnCapture = false;
	kbinput::UdpInput g_udp;
	OBJHANDLE g_vessel = NULL;
	ULONGLONG g_lastState = 0;
	ULONGLONG g_lastEnter = 0;
	int g_pressTicks = 0;
	int g_rejectTicks = 0;

	/** The keys that can turn the keys of the PC in the window of the simulation on and off: the ones that Orbiter does not use. */
	unsigned CaptureKeyFromName( const std::string& name )
	{
		static const struct {const char* name; unsigned key;} KEYS[] = {{"SCROLL", OAPI_KEY_SCROLL}, {"PAUSE", OAPI_KEY_PAUSE}, {"NUMLOCK", OAPI_KEY_NUMLOCK}, {"F11", OAPI_KEY_F11}, {"F12", OAPI_KEY_F12}, {"INSERT", OAPI_KEY_INSERT}, {"HOME", OAPI_KEY_HOME}, {"END", OAPI_KEY_END}};
		for (const auto& k : KEYS)
		{
			if (_stricmp( name.c_str(), k.name ) == 0) return k.key;
		}
		return 0;
	}

	/** Config\SSV\Keyboard.cfg: lines "Key = value" (UdpEnabled, UdpAddress, UdpPort, Keyboard, Map.<key> = <keys of the PC>), the text after ';' is a comment. */
	void ReadConfig()
	{
		ssvplugin::ReadKeyValueFile( CONFIG_FILE, []( const std::string& key, const std::string& value ) {
			if (!_stricmp( key.c_str(), "UdpEnabled" )) g_config.udpEnabled = (atoi( value.c_str() ) != 0);
			else if (!_stricmp( key.c_str(), "UdpAddress" )) g_config.udpAddress = value;
			else if (!_stricmp( key.c_str(), "UdpPort" )) g_config.udpPort = atoi( value.c_str() );
			else if (!_stricmp( key.c_str(), "Keyboard" ) && (kbcore::KeyboardFromName( value ) >= 0)) g_config.keyboard = kbcore::KeyboardFromName( value );
			else if (!_stricmp( key.c_str(), "Hints" )) g_config.hints = (atoi( value.c_str() ) != 0);
			else if (!_stricmp( key.c_str(), "CaptureKey" ))
			{
				const unsigned oapiKey = CaptureKeyFromName( value );
				if (oapiKey != 0) g_config.captureKey = oapiKey;
				else oapiWriteLogV( "(SSV_Keyboard) the line is not understood: %s = %s", key.c_str(), value.c_str() );
			}
			else if (!_stricmp( key.c_str(), "Style" ) && (kbui::SkinFromName( value ) >= 0)) g_config.skin = kbui::SkinFromName( value );
			else if (!_strnicmp( key.c_str(), "Map.", 4 ))
			{
				// "Map.ITEM = I, F7": the keys of the PC that press a key of the keyboard
				const int deuKey = kbcore::KeyFromName( key.substr( 4 ) );
				if ((deuKey == 0) || !kbcore::MapPcKeys( deuKey, value )) oapiWriteLogV( "(SSV_Keyboard) the line is not understood: %s = %s", key.c_str(), value.c_str() );
			}
		} );
	}

	void Refresh( bool force )
	{
		const ULONGLONG now = GetTickCount64();
		if (!force && ((now - g_lastState) < STATE_PERIOD_MS)) return;
		g_lastState = now;
		g_vessel = ssvapi::FindVessel( g_vessel );
		g_ui.vessel = false;
		if (g_vessel == NULL) return;
		ssvapi::KeyboardState state = {};
		state.version = ssvapi::API_VERSION;
		state.size = static_cast<int>(sizeof( state ));
		if (static_cast<VESSEL3*>(oapiGetVesselInterface( g_vessel ))->clbkGeneric( ssvapi::MSG_KEYBOARD_STATE, 0, &state ) == 1)
		{
			g_ui.api = state;
			g_ui.vessel = true;
		}
	}

	/** One press of a key of a keyboard: true if an IDP took it. */
	bool Press( int keyboard, int key )
	{
		if ((keyboard < 0) || (keyboard >= ssvapi::KEYBOARD_COUNT) || (key < 1) || (key > ssvapi::KEY_COUNT)) return false;
		Refresh( true );
		bool accepted = false;
		if (g_vessel != NULL)
		{
			ssvapi::KeyRequest request = {keyboard, key, 0};
			if (static_cast<VESSEL3*>(oapiGetVesselInterface( g_vessel ))->clbkGeneric( ssvapi::MSG_KEYBOARD_KEY, 0, &request ) == 1) accepted = (request.accepted != 0);
		}
		g_ui.pressedKey = key;
		g_pressTicks = PRESS_TICKS;
		if (!accepted)
		{
			g_ui.rejectedKey = key;
			g_rejectTicks = REJECT_TICKS;
		}
		Refresh( true );
		return accepted;
	}

	void PressKeys( int keyboard, const std::vector<int>& keys, int& accepted )
	{
		accepted = 0;
		for (int key : keys) if (Press( keyboard, key )) accepted++;
	}

	/** The commands of the external input. */
	void HandleMessage( const kbinput::Message& m )
	{
		g_ui.udpActivity = ACTIVITY_TICKS;
		const kbcore::Command c = kbcore::ParseCommand( m.text );
		const int keyboard = (c.keyboard >= 0) ? c.keyboard : g_ui.keyboard;
		switch (c.type)
		{
			case kbcore::Command::CMD_KEY:
			{
				int accepted = 0;
				PressKeys( keyboard, c.keys, accepted );
				g_udp.Reply( m, (accepted == static_cast<int>(c.keys.size())) ? "OK" : ("REJECTED " + std::to_string( c.keys.size() - accepted ) + " of " + std::to_string( c.keys.size() )) );
				break;
			}
			case kbcore::Command::CMD_SELECT:
				g_ui.keyboard = c.keyboard;
				g_udp.Reply( m, "OK" );
				break;
			case kbcore::Command::CMD_STATE:
				Refresh( true );
				g_udp.Reply( m, kbcore::FormatState( g_ui.vessel, g_ui.api, keyboard ) );
				break;
			case kbcore::Command::CMD_PING:
				g_udp.Reply( m, "PONG" );
				break;
			case kbcore::Command::CMD_ERROR:
				g_udp.Reply( m, "ERR " + c.error );
				break;
			default:
				break;
		}
	}

	/** What is done between the frames: the state of the orbiter, the commands that have come. */
	void Pump()
	{
		Refresh( false );
		for (const kbinput::Message& m : g_udp.Poll()) HandleMessage( m );
		g_ui.udpListening = g_udp.IsListening();
		g_ui.udpPort = g_udp.Port();
	}

	void SendLine()
	{
		std::vector<int> keys;
		size_t at = 0;
		if (kbcore::ParseKeys( g_ui.line, keys, at ))
		{
			int accepted = 0;
			PressKeys( g_ui.keyboard, keys, accepted );
			g_ui.line.clear();
		}
		else
		{
			MessageBeep( MB_ICONWARNING );
			g_ui.line.resize( at );// what is not a key goes away
		}
	}

	bool EnterTooSoon()
	{
		const ULONGLONG now = GetTickCount64();
		const bool soon = (now - g_lastEnter) < ENTER_PERIOD_MS;
		g_lastEnter = now;
		return soon;
	}

	void OnEnter()
	{
		if (EnterTooSoon()) return;
		if (g_ui.typing) SendLine();
		else Press( g_ui.keyboard, ssvapi::KEY_EXEC );
	}

	void OnEscape( HWND dlg )
	{
		if (EnterTooSoon()) return;
		if (g_ui.typing)
		{
			g_ui.typing = false;
			g_ui.line.clear();
		}
		else oapiCloseDialog( dlg );
	}

	void OnKeyDown( HWND dlg, WPARAM vk, LPARAM flags )
	{
		if (flags & 0x40000000) return;// the key is held: no repeat
		const bool shift = (GetKeyState( VK_SHIFT ) & 0x8000) != 0;
		if (vk == VK_RETURN) {OnEnter(); return;}
		if (vk == VK_ESCAPE) {OnEscape( dlg ); return;}
		if (g_ui.typing)
		{
			if (vk == VK_TAB) {g_ui.typing = false; g_ui.line.clear();}
			return;// the characters come in WM_CHAR
		}
		if ((vk == VK_TAB) || (vk == VK_OEM_2))
		{
			g_ui.typing = true;
			return;
		}
		const int key = kbcore::KeyFromVirtualKey( static_cast<unsigned>(vk), shift );
		if (key != 0) Press( g_ui.keyboard, key );
	}

	void OnChar( WPARAM ch )
	{
		if (!g_ui.typing) return;
		if (ch == 8)
		{
			if (!g_ui.line.empty()) g_ui.line.pop_back();
		}
		else if ((ch >= 32) && (ch < 127) && (g_ui.line.size() < MAX_LINE)) g_ui.line += static_cast<char>(ch);
	}

	bool VisualStateChanged( void )
	{
		const bool blink = ((g_ui.frame / 12) % 2) != 0;
		const bool udpLamp = (g_ui.udpActivity > 0) || ((g_ui.frame / 20) % 6 == 0);
		static int g_lastBlink = -1, g_lastUdpLamp = -1;
		if (g_drawnValid &&
			(memcmp( &g_drawnApi, &g_ui.api, sizeof( g_ui.api ) ) == 0) &&
			(g_drawnLine == g_ui.line) &&
			(g_drawnKb == g_ui.keyboard) && (g_drawnPressed == g_ui.pressedKey) &&
			(g_drawnRejected == g_ui.rejectedKey) && (g_drawnHover == g_ui.hoverKey) &&
			(g_drawnPort == g_ui.udpPort) && (g_drawnAct == g_ui.udpActivity) &&
			(g_drawnSkin == g_ui.skin) &&
			(g_drawnVessel == g_ui.vessel) && (g_drawnTyping == g_ui.typing) &&
			(g_drawnListen == g_ui.udpListening) && (g_drawnHints == g_ui.showHints) &&
			(g_drawnCapture == g_ui.capture) && (g_lastBlink == (blink ? 1 : 0)) && (g_lastUdpLamp == (udpLamp ? 1 : 0)))
			return false;
		g_drawnApi = g_ui.api;
		g_drawnLine = g_ui.line;
		g_drawnKb = g_ui.keyboard;
		g_drawnPressed = g_ui.pressedKey;
		g_drawnRejected = g_ui.rejectedKey;
		g_drawnHover = g_ui.hoverKey;
		g_drawnPort = g_ui.udpPort;
		g_drawnAct = g_ui.udpActivity;
		g_drawnSkin = g_ui.skin;
		g_drawnVessel = g_ui.vessel;
		g_drawnTyping = g_ui.typing;
		g_drawnListen = g_ui.udpListening;
		g_drawnHints = g_ui.showHints;
		g_drawnCapture = g_ui.capture;
		g_lastBlink = blink ? 1 : 0;
		g_lastUdpLamp = udpLamp ? 1 : 0;
		g_drawnValid = true;
		return true;
	}

	void FreeBackbuffer( void )
	{
		if (g_backDc != NULL)
		{
			SelectObject( g_backDc, g_backOld );
			DeleteObject( g_backBmp );
			DeleteDC( g_backDc );
			g_backDc = NULL;
			g_backBmp = NULL;
			g_backOld = NULL;
			g_backW = g_backH = 0;
		}
	}

	void PaintWindow( HWND dlg )
	{
		PAINTSTRUCT ps;
		HDC dc = BeginPaint( dlg, &ps );
		RECT rc;
		GetClientRect( dlg, &rc );
		const int w = rc.right - rc.left, h = rc.bottom - rc.top;
		if ((w > 0) && (h > 0))
		{
			if ((g_backDc == NULL) || (g_backW != w) || (g_backH != h))
			{
				FreeBackbuffer();
				BITMAPINFO bi = {};
				bi.bmiHeader.biSize = sizeof( BITMAPINFOHEADER );
				bi.bmiHeader.biWidth = w;
				bi.bmiHeader.biHeight = -h;
				bi.bmiHeader.biPlanes = 1;
				bi.bmiHeader.biBitCount = 32;
				bi.bmiHeader.biCompression = BI_RGB;
				void* bits = NULL;
				g_backBmp = CreateDIBSection( dc, &bi, DIB_RGB_COLORS, &bits, NULL, 0 );
				g_backDc = CreateCompatibleDC( dc );
				g_backOld = SelectObject( g_backDc, g_backBmp );
				g_backW = w;
				g_backH = h;
			}
			kbui::Paint( g_backDc, w, h, g_ui );
			BitBlt( dc, 0, 0, w, h, g_backDc, 0, 0, SRCCOPY );
		}
		EndPaint( dlg, &ps );
	}

	INT_PTR CALLBACK DialogProc( HWND dlg, UINT message, WPARAM wParam, LPARAM lParam )
	{
		RECT rc;
		switch (message)
		{
			case WM_INITDIALOG:
				g_dialog = dlg;
				SetWindowTextA( dlg, "SSV DPS Keyboard" );
				SetTimer( dlg, TIMER_ID, TICK_MS, NULL );
				Refresh( true );
				return TRUE;
			case WM_DESTROY:
				KillTimer( dlg, TIMER_ID );
				FreeBackbuffer();
				g_dialog = NULL;
				g_ui.typing = false;
				g_ui.line.clear();
				return TRUE;
			case WM_ERASEBKGND:
				SetWindowLongPtr( dlg, DWLP_MSGRESULT, 1 );
				return TRUE;
			case WM_PAINT:
				PaintWindow( dlg );
				return TRUE;
			case WM_SIZE:
				InvalidateRect( dlg, NULL, FALSE );
				return TRUE;
			case WM_TIMER:
				Pump();
				g_ui.frame++;
				if ((g_pressTicks > 0) && (--g_pressTicks == 0)) g_ui.pressedKey = 0;
				if ((g_rejectTicks > 0) && (--g_rejectTicks == 0)) g_ui.rejectedKey = 0;
				if (g_ui.udpActivity > 0) g_ui.udpActivity--;
				if (IsIconic( dlg )) return TRUE;
				if (VisualStateChanged()) InvalidateRect( dlg, NULL, FALSE );
				return TRUE;
			case WM_LBUTTONDOWN:
			{
				GetClientRect( dlg, &rc );
				const int x = static_cast<short>(LOWORD( lParam )), y = static_cast<short>(HIWORD( lParam ));
				const int key = kbui::HitKey( rc.right, rc.bottom, x, y );
				const int selector = kbui::HitSelector( rc.right, rc.bottom, x, y );
				if (key != 0) Press( g_ui.keyboard, key );
				else if (selector >= 0) g_ui.keyboard = selector;
				else if (kbui::HitSkin( rc.right, rc.bottom, x, y ) >= 0) g_ui.skin = kbui::HitSkin( rc.right, rc.bottom, x, y );
				else if (kbui::HitToggle( rc.right, rc.bottom, x, y ) == kbui::TOGGLE_HINTS) g_ui.showHints = !g_ui.showHints;
				else if (kbui::HitToggle( rc.right, rc.bottom, x, y ) == kbui::TOGGLE_CAPTURE) g_ui.capture = !g_ui.capture;
				else if (kbui::HitLine( rc.right, rc.bottom, x, y )) g_ui.typing = !g_ui.typing;
				InvalidateRect( dlg, NULL, FALSE );
				return TRUE;
			}
			case WM_MOUSEMOVE:
			{
				GetClientRect( dlg, &rc );
				const int hk = kbui::HitKey( rc.right, rc.bottom, static_cast<short>(LOWORD( lParam )), static_cast<short>(HIWORD( lParam )) );
				if (hk != g_ui.hoverKey) { g_ui.hoverKey = hk; InvalidateRect( dlg, NULL, FALSE ); }
			}
				return TRUE;
			case WM_MOUSELEAVE:
				g_ui.hoverKey = 0;
				return TRUE;
			case WM_KEYDOWN:
				OnKeyDown( dlg, wParam, lParam );
				InvalidateRect( dlg, NULL, FALSE );
				return TRUE;
			case WM_CHAR:
				OnChar( wParam );
				return TRUE;
			case WM_COMMAND:
				if (LOWORD( wParam ) == IDOK) {OnEnter(); return TRUE;}
				if (LOWORD( wParam ) == IDCANCEL) {OnEscape( dlg ); return TRUE;}
				break;
			case WM_CLOSE:
				oapiCloseDialog( dlg );
				return TRUE;
		}
		return oapiDefDialogProc( dlg, message, wParam, lParam );
	}

	void OpenWindow( void* context )
	{
		if (g_dialog != NULL)
		{
			SetForegroundWindow( g_dialog );
			return;
		}
		oapiOpenDialog( g_inst, IDD_KEYBOARD, DialogProc );
	}

	class KeyboardModule: public oapi::Module
	{
		public:
			explicit KeyboardModule( HINSTANCE h ):oapi::Module( h ) {}

			void clbkPostStep( double simt, double simdt, double mjd ) override
			{
				// the window has its timer; without it the external input still works
				if (g_dialog == NULL) Pump();
			}

			/**
			 * The keys of the PC in the window of the simulation. They are taken only when the mode is on (the key CaptureKey turns it on and off, the switch in the window too),
			 * and only the keys that are keys of the keyboard, without Ctrl and Alt: the chords of Orbiter and the other keys are left to it. In the window of the keyboard itself nothing is taken from Orbiter.
			 */
			bool clbkProcessKeyboardBuffered( DWORD key, char kstate[256], bool simRunning ) override
			{
				if (key == g_config.captureKey)
				{
					g_ui.capture = !g_ui.capture;
					return true;
				}
				if (!g_ui.capture) return false;
				if ((kstate[OAPI_KEY_LCONTROL] | kstate[OAPI_KEY_RCONTROL] | kstate[OAPI_KEY_LALT] | kstate[OAPI_KEY_RALT]) & 0x80) return false;
				const bool shift = ((kstate[OAPI_KEY_LSHIFT] | kstate[OAPI_KEY_RSHIFT]) & 0x80) != 0;
				const int deuKey = kbcore::KeyFromOapiKey( key, shift );
				if (deuKey == 0) return false;
				Press( g_ui.keyboard, deuKey );
				return true;
			}
	};

	KeyboardModule* g_module = nullptr;
}


DLLCLBK void InitModule( HINSTANCE hDLL )
{
	g_inst = hDLL;
	ReadConfig();
	g_ui.keyboard = g_config.keyboard;
	g_ui.skin = g_config.skin;
	g_ui.showHints = g_config.hints;
	if (g_config.udpEnabled)
	{
		if (!g_udp.Start( g_config.udpAddress, g_config.udpPort )) oapiWriteLogV( "(SSV_Keyboard) the external input does not work: %s", g_udp.Error().c_str() );
		else oapiWriteLogV( "(SSV_Keyboard) the external input listens at %s:%d", g_config.udpAddress.c_str(), g_config.udpPort );
	}
	g_module = new KeyboardModule( hDLL );
	oapiRegisterModule( g_module );
	g_command = oapiRegisterCustomCmd( const_cast<char*>("SSV Keyboard"), const_cast<char*>("The keyboard of the DPS of the orbiter in a window (CDR, PLT and MS keyboards, the keys of the PC, the external input)."), OpenWindow, NULL );
}

DLLCLBK void ExitModule( HINSTANCE hDLL )
{
	oapiUnregisterCustomCmd( g_command );
	if (g_dialog != NULL) oapiCloseDialog( g_dialog );
	g_udp.Stop();
	kbui::DestroyCachedFonts();
	// (Orbiter deletes the module that was registered)
	g_module = nullptr;
}

/** For other plugins (GetProcAddress( "SSVKeyboard_PutKey" )): one press of a key (ssvapi::Key) of a keyboard (ssvapi::Keyboard); 1 if an IDP took it. */
extern "C" __declspec(dllexport) int SSVKeyboard_PutKey( int keyboard, int key )
{
	return Press( keyboard, key ) ? 1 : 0;
}
