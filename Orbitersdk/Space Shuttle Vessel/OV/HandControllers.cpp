/****************************************************************************
  This file is part of Space Shuttle Vessel

  Hand controller input (RHC and THC) from game controllers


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
#define NOMINMAX
#define DIRECTINPUT_VERSION 0x0800
#include "HandControllers.h"
#include "ControllerMath.h"
#include <dinput.h>
#include <OrbiterAPI.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>


#pragma comment( lib, "dinput8.lib" )
#pragma comment( lib, "dxguid.lib" )


namespace
{
	using ctrlmath::SubDeviceType;
	using ctrlmath::SUB_AXIS;
	using ctrlmath::SUB_BUTTON;
	using ctrlmath::SUB_POV;
	using ctrlmath::AX_X;
	using ctrlmath::AX_Y;
	using ctrlmath::AX_Z;
	using ctrlmath::AX_RX;
	using ctrlmath::AX_RY;
	using ctrlmath::AX_RZ;
	using ctrlmath::AX_SLIDER0;
	using ctrlmath::AX_SLIDER1;

	constexpr const char* CONFIG_PATH = ".\\Config\\SSV\\Controllers\\";

	using ctrlmath::INPUT_NAMES;
	static_assert( ctrlmath::INPUT_NAME_COUNT == HandControllers::INPUT_COUNT, "the names of the inputs" );

	struct Connection
	{
		int device;
		int type;// SubDeviceType
		int id;// axis (AX_...), button number or POV number * 2 (+1 for the vertical direction)
		bool reverse;
		double deadzone;
		double expo;
		double center;
		bool checked = true;// false for a stick axis until its first reading: an axis that is not at its center then (the toe brake of a pedal) is not a stick
		bool rejected = false;// the axis was not at its center at the start: ignored (for the whole session)
	};

	struct Device
	{
		LPDIRECTINPUTDEVICE8 dev;// NULL while the controller is not connected (hot-plug): its configuration stays
		GUID guid;
		DIJOYSTATE2 state;
		std::string name;
		std::vector<std::string> axes;// names of the axes found, for the log of detected devices
		double axisnorm[8];// normalized raw axes (X, Y, Z, RX, RY, RZ, slider 0, slider 1)
		std::string cfgpath;// file that the configuration was read from (or will be written to), empty if none
		DIJOYSTATE2 learnState;// state at the moment of BeginLearn
		double learnAxes[8];
		bool valid = false;// the last reading of the state was good
		bool learnPending = false;// connected while the learning waits: its first state is the state to compare with
	};

	BOOL CALLBACK EnumAxesCallback( const DIDEVICEOBJECTINSTANCE* obj, VOID* ctx );
	BOOL CALLBACK EnumFoundCallback( const DIDEVICEINSTANCE* inst, VOID* ctx );

	constexpr ULONGLONG RESCAN_PERIOD_MS = 1000;// compare the list of the game controllers of Windows with the last one once per second

	std::string Trim( const std::string& s )
	{
		size_t a = s.find_first_not_of( " \t\r\n" );
		if (a == std::string::npos) return "";
		size_t b = s.find_last_not_of( " \t\r\n" );
		return s.substr( a, b - a + 1 );
	}

	std::string Lower( std::string s )
	{
		std::transform( s.begin(), s.end(), s.begin(), []( unsigned char c ) { return (char)std::tolower( c ); } );
		return s;
	}

	std::string FileSafe( std::string s )
	{
		for (auto& c : s)
		{
			if ((c == '\\') || (c == '/') || (c == ':') || (c == '*') || (c == '?') || (c == '"') || (c == '<') || (c == '>') || (c == '|')) c = '_';
		}
		return Trim( s );
	}

	double Clamp( double v ) { return std::max( -1.0, std::min( 1.0, v ) ); }

	// the usages of the HID devices that DirectInput lists as game controllers
	constexpr USHORT HID_PAGE_GENERIC_DESKTOP = 0x01;
	constexpr USHORT HID_USAGE_JOYSTICK = 0x04;
	constexpr USHORT HID_USAGE_GAMEPAD = 0x05;
	constexpr USHORT HID_USAGE_MULTI_AXIS = 0x08;
	constexpr USHORT HID_PAGE_SIMULATION = 0x02;// rudder pedals, throttles
	constexpr USHORT HID_PAGE_GAME = 0x05;

	/**
	 * The game controllers that Windows knows, as a text. The list is quick (a fraction of a millisecond), unlike the enumeration of DirectInput
	 * that takes 10 s or more with some drivers (measured: 10 to 15 s for two T.16000M, at every call), so a change of this text is the only
	 * reason to enumerate again.
	 */
	std::string ControllersSignature( void )
	{
		UINT count = 0;
		if (GetRawInputDeviceList( NULL, &count, sizeof( RAWINPUTDEVICELIST ) ) == (UINT)-1) return "?";
		if (count == 0) return "";
		std::vector<RAWINPUTDEVICELIST> list( count );
		count = GetRawInputDeviceList( list.data(), &count, sizeof( RAWINPUTDEVICELIST ) );
		if (count == (UINT)-1) return "?";

		std::vector<std::string> names;
		for (UINT i = 0; i < count; i++)
		{
			if (list[i].dwType != RIM_TYPEHID) continue;
			RID_DEVICE_INFO info;
			info.cbSize = sizeof( info );
			UINT size = sizeof( info );
			if (GetRawInputDeviceInfoA( list[i].hDevice, RIDI_DEVICEINFO, &info, &size ) == (UINT)-1) continue;
			const bool desktop = (info.hid.usUsagePage == HID_PAGE_GENERIC_DESKTOP) &&
				((info.hid.usUsage == HID_USAGE_JOYSTICK) || (info.hid.usUsage == HID_USAGE_GAMEPAD) || (info.hid.usUsage == HID_USAGE_MULTI_AXIS));
			if (!desktop && (info.hid.usUsagePage != HID_PAGE_SIMULATION) && (info.hid.usUsagePage != HID_PAGE_GAME)) continue;
			char name[512];
			UINT length = sizeof( name );
			if (GetRawInputDeviceInfoA( list[i].hDevice, RIDI_DEVICENAME, name, &length ) == (UINT)-1) continue;
			name[sizeof( name ) - 1] = '\0';
			names.push_back( name );
		}
		return ctrlmath::DeviceSignature( names );
	}

	std::string GuidToText( const GUID& g )
	{
		wchar_t w[64] = {};
		if (StringFromGUID2( g, w, 64 ) <= 0) return "";
		std::string s;
		for (const wchar_t* p = w; *p; p++) s += (char)*p;
		return s;
	}

	bool TextToGuid( const std::string& s, GUID& g )
	{
		const std::wstring w( s.begin(), s.end() );
		return (s.size() == 38) && (s[0] == '{') && SUCCEEDED( IIDFromString( w.c_str(), &g ) );
	}

	BOOL CALLBACK FindOwnWindow( HWND hwnd, LPARAM param )
	{
		DWORD pid = 0;
		GetWindowThreadProcessId( hwnd, &pid );
		if ((pid != GetCurrentProcessId()) || !IsWindowVisible( hwnd ) || (GetWindow( hwnd, GW_OWNER ) != NULL)) return TRUE;
		*reinterpret_cast<HWND*>(param) = hwnd;
		return FALSE;
	}

	/**
	 * The window of the simulation for the cooperative level of a controller. The foreground window can be another program (the user switched to
	 * it while the simulation loads): a controller made for that window never gets its data (the hand controller did not work, STS EDW22 final approach).
	 */
	HWND OrbiterWindow( void )
	{
		HWND hwnd = GetActiveWindow();
		if (hwnd != NULL) return hwnd;
		hwnd = GetForegroundWindow();
		if (hwnd != NULL)
		{
			DWORD pid = 0;
			GetWindowThreadProcessId( hwnd, &pid );
			if (pid == GetCurrentProcessId()) return hwnd;
		}
		hwnd = NULL;
		EnumWindows( FindOwnWindow, reinterpret_cast<LPARAM>(&hwnd) );
		return hwnd;
	}
}


struct HandControllers::Impl
{
	LPDIRECTINPUT8 di = NULL;
	bool initialized = false;
	// the look for connected and disconnected controllers is done by a thread of its own (enumerating can take a while with some drivers),
	// the main thread only takes its result and makes the devices
	std::thread scanner;
	std::atomic<bool> scannerStop{ false };
	std::mutex scanLock;
	std::vector<std::pair<GUID, std::string>> scanFound;// controllers that are connected (last result of the thread)
	std::atomic<unsigned int> scanVersion{ 0 };// number of results of the thread
	std::string scanFoundSignature;// ControllersSignature at the time of that result (under scanLock)
	std::string scanKnownSignature;// the signature of the controllers that the devices were made for before the thread started (the cache)
	bool scanKnown = false;// scanKnownSignature is valid: the thread enumerates only when the signature changes, not at its start
	unsigned int scanTaken = 0;// the last result that the main thread took
	void ScanThread( void );
	bool raw = false;// read the controllers even if none is configured
	int learning = -1;// input that waits for an assignment
	std::vector<Device> devices;
	std::vector<std::string> numberedUsed;// the files Joystick<N>.cfg that were given to a controller
	std::vector<Connection> conns[INPUT_COUNT];

	struct PanelBinding
	{
		std::string panel;
		std::string component;
		int action;
		std::vector<Connection> conns;
		bool pressed;
	};
	std::vector<PanelBinding> panelbindings;
	std::vector<PanelEvent> events;
	bool ParsePanelInput( const std::string& text, std::string& panel, std::string& component, int& action ) const;
	PanelBinding* FindBinding( const std::string& panel, const std::string& component, int action );
	double axisvalue[INPUT_COUNT] = {0.0};
	bool buttonvalue[INPUT_COUNT] = {false};

	void LoadConfig( int deviceindex );
	bool ParseSubDevice( const std::string& text, int& type, int& id ) const;
	double Evaluate( const Connection& c ) const;
	void WriteDetectedDevices( void ) const;
	void Setup( Device& d ) const;
	void Rescan( const std::vector<std::pair<GUID, std::string>>& found );
	bool LoadCache( std::string& signature, std::vector<std::pair<GUID, std::string>>& found ) const;
	void SaveCache( const std::string& signature, const std::vector<std::pair<GUID, std::string>>& found ) const;
};


namespace
{
	BOOL CALLBACK EnumAxesCallback( const DIDEVICEOBJECTINSTANCE* obj, VOID* ctx )
	{
		Device* d = static_cast<Device*>(ctx);

		// range -1000 to +1000 with no dead zone (it is applied later, with the configured values)
		DIPROPRANGE range;
		range.diph.dwSize = sizeof( DIPROPRANGE );
		range.diph.dwHeaderSize = sizeof( DIPROPHEADER );
		range.diph.dwHow = DIPH_BYID;
		range.diph.dwObj = obj->dwType;
		range.lMin = -1000;
		range.lMax = 1000;
		d->dev->SetProperty( DIPROP_RANGE, &range.diph );

		DIPROPDWORD deadzone;
		deadzone.diph.dwSize = sizeof( DIPROPDWORD );
		deadzone.diph.dwHeaderSize = sizeof( DIPROPHEADER );
		deadzone.diph.dwHow = DIPH_BYID;
		deadzone.diph.dwObj = obj->dwType;
		deadzone.dwData = 0;
		d->dev->SetProperty( DIPROP_DEADZONE, &deadzone.diph );

		if (IsEqualGUID( obj->guidType, GUID_XAxis )) d->axes.push_back( "Axis X" );
		else if (IsEqualGUID( obj->guidType, GUID_YAxis )) d->axes.push_back( "Axis Y" );
		else if (IsEqualGUID( obj->guidType, GUID_ZAxis )) d->axes.push_back( "Axis Z" );
		else if (IsEqualGUID( obj->guidType, GUID_RxAxis )) d->axes.push_back( "Axis RX" );
		else if (IsEqualGUID( obj->guidType, GUID_RyAxis )) d->axes.push_back( "Axis RY" );
		else if (IsEqualGUID( obj->guidType, GUID_RzAxis )) d->axes.push_back( "Axis RZ" );
		else if (IsEqualGUID( obj->guidType, GUID_Slider )) d->axes.push_back( "Slider" );
		return DIENUM_CONTINUE;
	}

	BOOL CALLBACK EnumFoundCallback( const DIDEVICEINSTANCE* inst, VOID* ctx )
	{
		// the controllers that are connected now: instance and name
		std::vector<std::pair<GUID, std::string>>* found = static_cast<std::vector<std::pair<GUID, std::string>>*>(ctx);
		found->push_back( std::make_pair( inst->guidInstance, FileSafe( inst->tszProductName ) ) );
		return DIENUM_CONTINUE;
	}
}


bool HandControllers::Impl::ParseSubDevice( const std::string& text, int& type, int& id ) const
{
	return ctrlmath::ParseSubDevice( text, type, id );
}

void HandControllers::Impl::LoadConfig( int deviceindex )
{
	// the configuration is looked for by the name of the controller, and then in the files Joystick1.cfg, Joystick2.cfg, ...
	// A file can name its device ("DEVICE<tab>part of the name"): it is for the first controller of that name that has no file yet, so the order of
	// the controllers (that Windows decides, and changes when one is connected to another port) does not matter: two sticks of the same model
	// get Joystick1.cfg and Joystick2.cfg in the order in which they are found, with or without the pedals between them.
	// A file without DEVICE is for the controller with its number (as before), whatever it is (for example a pedal when a stick is not connected).
	const std::string name = devices[deviceindex].name;
	auto deviceOf = [&]( const std::string& path, bool& exists ) -> std::string
	{
		std::ifstream f( path );
		exists = f.is_open();
		std::string wanted, l0;
		while (exists && std::getline( f, l0 ))
		{
			const std::vector<std::string> c0 = ctrlmath::SplitColumns( l0 );
			if ((c0.size() >= 2) && (Lower( c0[0] ) == "device"))
			{
				wanted = c0[1];
				break;
			}
		}
		return wanted;
	};
	auto matches = [&]( const std::string& wanted ) { return wanted.empty() || (Lower( name ).find( Lower( wanted ) ) != std::string::npos); };

	std::string used;
	bool exists = false;
	std::string path = std::string( CONFIG_PATH ) + name + ".cfg";
	std::string wanted = deviceOf( path, exists );
	if (exists && matches( wanted )) used = path;
	else
	{
		if (exists) oapiWriteLogV( "(SSV_OV) [INFO] Hand controllers: %s is for the controller \"%s\", not used for \"%s\"", path.c_str(), wanted.c_str(), name.c_str() );
		for (int n = 1; (n <= 9) && used.empty(); n++)
		{
			path = std::string( CONFIG_PATH ) + "Joystick" + std::to_string( n ) + ".cfg";
			wanted = deviceOf( path, exists );
			if (!exists) continue;
			if (std::find( numberedUsed.begin(), numberedUsed.end(), path ) != numberedUsed.end()) continue;
			if (wanted.empty())
			{
				if (n != (deviceindex + 1)) continue;// without DEVICE: for the controller with this number
			}
			else if (!matches( wanted )) continue;
			used = path;
			numberedUsed.push_back( path );
		}
	}
	if (used.empty())
	{
		oapiWriteLogV( "(SSV_OV) [INFO] Hand controllers: no configuration file for Joystick%d = \"%s\"", deviceindex + 1, name.c_str() );
		return;
	}
	std::ifstream file( used );
	if (!file.is_open()) return;
	devices[deviceindex].cfgpath = used;

	int count = 0;
	std::string line;
	while (std::getline( file, line ))
	{
		// columns separated by tabs or commas: INPUT, SUBDEVID, REVERSE, DEADZONE, EXPO, CENTER; "#" starts a comment
		const std::vector<std::string> col = ctrlmath::SplitColumns( line );
		if (col.size() < 2) continue;

		std::string inputname = col[0];
		std::transform( inputname.begin(), inputname.end(), inputname.begin(), []( unsigned char c ) { return (char)std::toupper( c ); } );
		if (inputname == "INPUT") continue;// header

		// a button that operates a switch or pushbutton of a panel
		if (inputname.compare( 0, 6, "PANEL " ) == 0)
		{
			std::string pnl, comp;
			int act;
			Connection pc;
			pc.device = deviceindex;
			if (ParsePanelInput( Trim( col[0] ), pnl, comp, act ) && ParseSubDevice( col[1], pc.type, pc.id ))
			{
				pc.reverse = (col.size() > 2) && (Lower( col[2] ) == "true");
				pc.deadzone = 0.0;
				pc.expo = 0.0;
				pc.center = 0.0;
				PanelBinding* b = FindBinding( pnl, comp, act );
				if (b == NULL)
				{
					PanelBinding nb;
					nb.panel = pnl;
					nb.component = comp;
					nb.action = act;
					nb.pressed = false;
					panelbindings.push_back( nb );
					b = &panelbindings.back();
				}
				b->conns.push_back( pc );
				count++;
			}
			continue;
		}

		int input = -1;
		for (int i = 0; i < HandControllers::INPUT_COUNT; i++)
		{
			if (inputname == INPUT_NAMES[i])
			{
				input = i;
				break;
			}
		}
		if (input < 0) continue;

		Connection c;
		c.device = deviceindex;
		if (!ParseSubDevice( col[1], c.type, c.id )) continue;
		c.reverse = (col.size() > 2) && (Lower( col[2] ) == "true");
		c.deadzone = (col.size() > 3) && !col[3].empty() ? atof( col[3].c_str() ) : 0.05;
		c.expo = (col.size() > 4) && !col[4].empty() ? atof( col[4].c_str() ) : 0.0;
		c.center = (col.size() > 5) && !col[5].empty() ? atof( col[5].c_str() ) : 0.0;
		c.deadzone = std::max( 0.0, std::min( 0.9, c.deadzone ) );
		c.expo = std::max( 0.0, std::min( 1.0, c.expo ) );
		c.center = std::max( -1.0, std::min( 1.0, c.center ) );

		// the stick axes (not the brakes, the speed brake or the throttle) rest at the center
		c.checked = !((c.type == SUB_AXIS) && (input < RMS_CAPTURE) && (input != SBTC) && (input != BRAKE_LEFT) && (input != BRAKE_RIGHT));

        if (c.type == SUB_AXIS && input <= RPTA)
        {
            int conflict = -1;
            for (int other = RHC_PITCH; other <= RPTA; ++other)
            {
                if (other == input) continue;
                if (std::any_of(conns[other].begin(), conns[other].end(), [&](const Connection& bound) {
                    return bound.type == SUB_AXIS && bound.device == c.device && bound.id == c.id;
                })) conflict = other;
            }
            if (conflict >= 0)
            {
                oapiWriteLogV("(SSV_OV) [WARNING] Hand controllers: %s ignored: axis already assigned to %s", INPUT_NAMES[input], INPUT_NAMES[conflict]);
                continue;
            }
        }
        conns[input].push_back(c);
        count++;
	}
	oapiWriteLogV( "(SSV_OV) [INFO] Hand controllers: %d connection(s) for \"%s\" read from %s", count, name.c_str(), used.c_str() );
	return;
}

bool HandControllers::Impl::ParsePanelInput( const std::string& text, std::string& panel, std::string& component, int& action ) const
{
	// the values of the actions are the same in both enumerations
	static_assert( (ctrlmath::ACT_UP == HandControllers::PA_UP) && (ctrlmath::ACT_DOWN == HandControllers::PA_DOWN) && (ctrlmath::ACT_MID == HandControllers::PA_MID) && (ctrlmath::ACT_TOGGLE == HandControllers::PA_TOGGLE) && (ctrlmath::ACT_HOLD_UP == HandControllers::PA_HOLD_UP) && (ctrlmath::ACT_HOLD_DOWN == HandControllers::PA_HOLD_DOWN) && (ctrlmath::ACT_PRESS == HandControllers::PA_PRESS), "the actions of the panel buttons" );
	return ctrlmath::ParsePanelInput( text, panel, component, action );
}

HandControllers::Impl::PanelBinding* HandControllers::Impl::FindBinding( const std::string& panel, const std::string& component, int action )
{
	for (auto& b : panelbindings)
	{
		if ((b.action == action) && (Lower( b.panel ) == Lower( panel )) && (Lower( b.component ) == Lower( component ))) return &b;
	}
	return NULL;
}

double HandControllers::Impl::Evaluate( const Connection& c ) const
{
	const DIJOYSTATE2& st = devices[c.device].state;
	double v = 0.0;

	if (c.type == SUB_BUTTON)
	{
		v = (st.rgbButtons[c.id] & 0x80) ? 1.0 : 0.0;
		return c.reverse ? -v : v;
	}

	if (c.type == SUB_POV)
	{
		double h, vert;
		if (!ctrlmath::PovToDirection( st.rgdwPOV[c.id >> 1], h, vert )) return 0.0;// centered
		v = (c.id & 1) ? vert : h;
		return c.reverse ? -v : v;
	}

	// axis
	switch (c.id)
	{
		case AX_X: v = st.lX; break;
		case AX_Y: v = st.lY; break;
		case AX_Z: v = st.lZ; break;
		case AX_RX: v = st.lRx; break;
		case AX_RY: v = st.lRy; break;
		case AX_RZ: v = st.lRz; break;
		case AX_SLIDER0: v = st.rglSlider[0]; break;
		case AX_SLIDER1: v = st.rglSlider[1]; break;
		default: return 0.0;
	}
	// center, direction, dead zone around the center (detent of the hand controller) and exponential curve
	return ctrlmath::ShapeAxis( v, c.center, c.reverse, c.deadzone, c.expo );
}

void HandControllers::Impl::WriteDetectedDevices( void ) const
{
	std::ofstream file( std::string( CONFIG_PATH ) + "DetectedDevices.txt" );
	if (!file.is_open()) return;

	file << "Game controllers found by SSV (written when the simulation starts)\n";
	file << "To use a controller, copy one of the .cfg.example files of this folder to \"<name>.cfg\" (name as listed below) or to \"Joystick<number>.cfg\",\n";
	file << "and edit it. See README.txt.\n\n";
	for (size_t i = 0; i < devices.size(); i++)
	{
		DIDEVCAPS caps;
		ZeroMemory( &caps, sizeof( caps ) );
		caps.dwSize = sizeof( DIDEVCAPS );
		if (devices[i].dev) devices[i].dev->GetCapabilities( &caps );
		file << "Joystick" << (i + 1) << ": " << devices[i].name << (devices[i].dev ? "" : " (not connected)") << "\n";
		file << "    axes: " << caps.dwAxes << " (";
		for (size_t k = 0; k < devices[i].axes.size(); k++) file << (k ? ", " : "") << devices[i].axes[k];
		file << "), buttons: " << caps.dwButtons << ", POV hats: " << caps.dwPOVs << "\n";
	}
	if (devices.empty()) file << "No game controllers found.\n";
	return;
}


HandControllers::HandControllers( void ):impl( new Impl() )
{
}

HandControllers::~HandControllers( void )
{
	impl->scannerStop = true;
	if (impl->scanner.joinable())
	{
		// an enumeration of DirectInput that is running cannot be stopped
		const auto t0 = std::chrono::steady_clock::now();
		impl->scanner.join();
		const long long ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
		if (ms > 500) oapiWriteLogV( "(SSV_OV) [WARNING] Hand controllers: waited %lld ms for the enumeration of the controllers to end (slow driver)", ms );
	}
	for (auto& d : impl->devices)
	{
		if (d.dev)
		{
			d.dev->Unacquire();
			d.dev->Release();
		}
	}
	if (impl->di) impl->di->Release();
	delete impl;
}

void HandControllers::Impl::Setup( Device& d ) const
{
	HWND hwnd = OrbiterWindow();
	d.axes.clear();
	d.dev->SetDataFormat( &c_dfDIJoystick2 );
	if (FAILED( d.dev->SetCooperativeLevel( hwnd, DISCL_NONEXCLUSIVE | DISCL_FOREGROUND ) )) d.dev->SetCooperativeLevel( GetDesktopWindow(), DISCL_NONEXCLUSIVE | DISCL_BACKGROUND );
	d.dev->EnumObjects( EnumAxesCallback, &d, DIDFT_AXIS );
	d.dev->Acquire();
}

void HandControllers::Impl::ScanThread( void )
{
	// own DirectInput object: nothing is shared with the main thread except the list of the result
	CoInitializeEx( NULL, COINIT_MULTITHREADED );
	LPDIRECTINPUT8 scanDi = NULL;
	if (SUCCEEDED( DirectInput8Create( oapiGetOrbiterInstance(), DIRECTINPUT_VERSION, IID_IDirectInput8, (void**)&scanDi, NULL ) ))
	{
		// the enumeration takes 10 s or more with some drivers: it is done at the start (if the cache of the last start does not hold) and
		// then only when the list of the game controllers of Windows (quick) changes
		bool known = scanKnown;
		std::string knownSignature = scanKnownSignature;
		while (!scannerStop)
		{
			const std::string signature = ControllersSignature();
			if (!known || (signature != knownSignature))
			{
				std::vector<std::pair<GUID, std::string>> found;
				if (SUCCEEDED( scanDi->EnumDevices( DI8DEVCLASS_GAMECTRL, EnumFoundCallback, &found, DIEDFL_ATTACHEDONLY ) ))
				{
					{
						std::lock_guard<std::mutex> lock( scanLock );
						scanFound = found;
						scanFoundSignature = signature;
					}
					scanVersion++;
				}
				// (the signature taken before the enumeration: a change during it starts another one)
				known = true;
				knownSignature = signature;
			}
			for (int i = 0; (i < (int)(RESCAN_PERIOD_MS / 50)) && !scannerStop; i++) std::this_thread::sleep_for( std::chrono::milliseconds( 50 ) );
		}
		scanDi->Release();
	}
	CoUninitialize();
}

void HandControllers::Impl::Rescan( const std::vector<std::pair<GUID, std::string>>& found )
{
	// hot-plug: controllers that are connected or disconnected while the simulation runs. A controller that went away keeps its place and
	// its configuration (it reads as centered); when it comes back (the same instance, or one of the same name) it gets them again.
	// A new controller gets the configuration like at the start.
	std::vector<bool> taken( found.size(), false );
	bool changed = false;

	// the controllers that were connected: still there, or lost
	for (size_t i = 0; i < devices.size(); i++)
	{
		Device& d = devices[i];
		if (!d.dev) continue;
		bool still = false;
		for (size_t k = 0; k < found.size(); k++)
		{
			if (!taken[k] && IsEqualGUID( found[k].first, d.guid ))
			{
				taken[k] = true;
				still = true;
				break;
			}
		}
		if (still) continue;
		d.dev->Unacquire();
		d.dev->Release();
		d.dev = NULL;
		d.valid = false;
		ZeroMemory( &d.state, sizeof( d.state ) );
		for (int k = 0; k < 4; k++) d.state.rgdwPOV[k] = 0xFFFFFFFF;
		for (int k = 0; k < 8; k++) d.axisnorm[k] = 0.0;
		oapiWriteLogV( "(SSV_OV) [INFO] Hand controllers: Joystick%d = \"%s\" disconnected", (int)(i + 1), d.name.c_str() );
		changed = true;
	}

	// the controllers that were not there
	for (size_t k = 0; k < found.size(); k++)
	{
		if (taken[k]) continue;
		LPDIRECTINPUTDEVICE8 dev = NULL;
		if (FAILED( di->CreateDevice( found[k].first, &dev, NULL ) )) continue;

		// a controller that was lost: the same instance, or else the first lost one with the same name
		int own = -1;
		for (size_t i = 0; (i < devices.size()) && (own < 0); i++)
		{
			if (!devices[i].dev && IsEqualGUID( devices[i].guid, found[k].first )) own = (int)i;
		}
		for (size_t i = 0; (i < devices.size()) && (own < 0); i++)
		{
			if (!devices[i].dev && (devices[i].name == found[k].second)) own = (int)i;
		}

		if (own >= 0)
		{
			Device& d = devices[own];
			d.dev = dev;
			d.guid = found[k].first;
			Setup( d );
			d.learnPending = true;
			oapiWriteLogV( "(SSV_OV) [INFO] Hand controllers: Joystick%d = \"%s\" connected again", own + 1, d.name.c_str() );
		}
		else
		{
			Device d;
			d.dev = dev;
			d.guid = found[k].first;
			d.name = found[k].second;
			ZeroMemory( &d.state, sizeof( d.state ) );
			for (int n = 0; n < 8; n++) d.axisnorm[n] = 0.0;
			devices.push_back( d );
			const int index = (int)devices.size() - 1;
			Setup( devices[index] );
			devices[index].learnPending = true;
			oapiWriteLogV( "(SSV_OV) [INFO] Hand controllers: Joystick%d = \"%s\" connected", index + 1, d.name.c_str() );
			LoadConfig( index );
		}
		changed = true;
	}

	if (changed) WriteDetectedDevices();
}

bool HandControllers::Impl::LoadCache( std::string& signature, std::vector<std::pair<GUID, std::string>>& found ) const
{
	found.clear();
	std::ifstream file( std::string( CONFIG_PATH ) + "DeviceCache.txt" );
	if (!file.is_open()) return false;
	std::stringstream text;
	text << file.rdbuf();
	std::vector<ctrlmath::CachedDevice> devices;
	if (!ctrlmath::ParseDeviceCache( text.str(), signature, devices )) return false;
	for (const auto& d : devices)
	{
		GUID g;
		if (!TextToGuid( d.guid, g ))
		{
			found.clear();
			return false;
		}
		found.push_back( std::make_pair( g, d.name ) );
	}
	return true;
}

void HandControllers::Impl::SaveCache( const std::string& signature, const std::vector<std::pair<GUID, std::string>>& found ) const
{
	std::vector<ctrlmath::CachedDevice> devices;
	for (const auto& f : found)
	{
		ctrlmath::CachedDevice d;
		d.guid = GuidToText( f.first );
		d.name = f.second;
		devices.push_back( d );
	}
	std::ofstream file( std::string( CONFIG_PATH ) + "DeviceCache.txt" );
	if (file.is_open()) file << ctrlmath::FormatDeviceCache( signature, devices );
}

void HandControllers::Init( void )
{
	if (impl->initialized) return;
	impl->initialized = true;

	if (FAILED( DirectInput8Create( oapiGetOrbiterInstance(), DIRECTINPUT_VERSION, IID_IDirectInput8, (void**)&impl->di, NULL ) ))
	{
		oapiWriteLog( "(SSV_OV) [WARNING] Hand controllers: DirectInput could not be initialized" );
		impl->di = NULL;
		return;
	}

	// The enumeration of DirectInput takes 10 to 15 s with some drivers (it froze the start of the simulation, and the window could change meanwhile).
	// If the set of the game controllers is the one of the last start, its list is taken from the cache; otherwise the thread enumerates.
	const std::string signature = ControllersSignature();
	std::string cachedSignature;
	std::vector<std::pair<GUID, std::string>> cached;
	const bool haveCache = impl->LoadCache( cachedSignature, cached ) && (cachedSignature == signature) && (signature != "?");
	if (haveCache)
	{
		impl->Rescan( cached );
		size_t made = 0;
		for (const auto& d : impl->devices) if (d.dev) made++;
		// (a controller of the cache that cannot be made: the cache is old, the thread enumerates)
		impl->scanKnown = (made == cached.size());
		impl->scanKnownSignature = signature;
		oapiWriteLogV( "(SSV_OV) [INFO] Hand controllers: %d controller(s) from the cache%s", (int)made, impl->scanKnown ? "" : " (not all: the enumeration runs)" );
	}
	else oapiWriteLog( "(SSV_OV) [INFO] Hand controllers: the list of the controllers is made by a thread in the background (the enumeration of DirectInput can take 10 s or more)" );
	impl->scanTaken = 0;
	impl->scanner = std::thread( &HandControllers::Impl::ScanThread, impl );
	impl->WriteDetectedDevices();
	return;
}

void HandControllers::Poll( void )
{
	if (!impl->di) return;
	const unsigned int version = impl->scanVersion;
	if (version != impl->scanTaken)
	{
		impl->scanTaken = version;
		std::vector<std::pair<GUID, std::string>> found;
		std::string signature;
		{
			std::lock_guard<std::mutex> lock( impl->scanLock );
			found = impl->scanFound;
			signature = impl->scanFoundSignature;
		}
		impl->Rescan( found );
		impl->SaveCache( signature, found );
	}
	if (impl->devices.empty()) return;

	bool any = !impl->panelbindings.empty();
	for (int i = 0; i < INPUT_COUNT; i++) if (!impl->conns[i].empty()) any = true;
	if (!any && !impl->raw) return;// no controller is configured

	for (auto& d : impl->devices)
	{
		if (!d.dev)
		{
			// not connected: centered
			d.valid = false;
			ZeroMemory( &d.state, sizeof( d.state ) );
			for (int k = 0; k < 4; k++) d.state.rgdwPOV[k] = 0xFFFFFFFF;
			continue;
		}
		HRESULT hr = d.dev->Poll();
		if (FAILED( hr ))
		{
			hr = d.dev->Acquire();
			if (SUCCEEDED( hr )) hr = d.dev->Poll();
		}
		d.valid = true;
		if (FAILED( d.dev->GetDeviceState( sizeof( DIJOYSTATE2 ), &d.state ) ))
		{
			// not available (for example, the window has no focus): centered controller
			d.valid = false;
			ZeroMemory( &d.state, sizeof( d.state ) );
			for (int k = 0; k < 4; k++) d.state.rgdwPOV[k] = 0xFFFFFFFF;
		}
	}

	for (auto& d : impl->devices)
	{
		d.axisnorm[AX_X] = Clamp( d.state.lX / 1000.0 );
		d.axisnorm[AX_Y] = Clamp( d.state.lY / 1000.0 );
		d.axisnorm[AX_Z] = Clamp( d.state.lZ / 1000.0 );
		d.axisnorm[AX_RX] = Clamp( d.state.lRx / 1000.0 );
		d.axisnorm[AX_RY] = Clamp( d.state.lRy / 1000.0 );
		d.axisnorm[AX_RZ] = Clamp( d.state.lRz / 1000.0 );
		d.axisnorm[AX_SLIDER0] = Clamp( d.state.rglSlider[0] / 1000.0 );
		d.axisnorm[AX_SLIDER1] = Clamp( d.state.rglSlider[1] / 1000.0 );
	}

	// a controller that was connected while an input waits for its assignment: its first state is the state to compare with
	for (auto& d : impl->devices)
	{
		if (!d.learnPending || !d.valid) continue;
		d.learnPending = false;
		d.learnState = d.state;
		for (int k = 0; k < 8; k++) d.learnAxes[k] = d.axisnorm[k];
	}

	// buttons connected to the panels: the changes are queued
	for (auto& b : impl->panelbindings)
	{
		bool pressed = false;
		for (const auto& c : b.conns)
		{
			if (impl->Evaluate( c ) > 0.7) pressed = true;
		}
		if (pressed != b.pressed)
		{
			b.pressed = pressed;
			PanelEvent e;
			e.panel = b.panel;
			e.component = b.component;
			e.action = b.action;
			e.pressed = pressed;
			impl->events.push_back( e );
		}
	}

	for (int i = 0; i < INPUT_COUNT; i++)
	{
		std::vector<Connection>& list = impl->conns[i];
		double best = 0.0;
		bool pressed = false;
		for (auto& c : list)
		{
			double v = impl->Evaluate( c );
			if (!c.checked && impl->devices[c.device].valid)
			{
				// an axis of a stick that is not at its center at its first reading is not a stick (or this is the configuration of another controller):
				// it is ignored for the whole session (it could not be told from a stick held at the end, but a stick is not held at the start)
				c.checked = true;
				if (fabs( v ) >= 0.5)
				{
					c.rejected = true;
					oapiWriteLogV( "(SSV_OV) [WARNING] Hand controllers: %s on Joystick%d (%s) is not at its center at the start (%.2f): ignored. Is this the configuration of this controller?", INPUT_NAMES[i], c.device + 1, impl->devices[c.device].name.c_str(), v );
				}
			}
			if (c.rejected || !c.checked) v = 0.0;
			if (fabs( v ) > fabs( best )) best = v;
			if (v > 0.7) pressed = true;
		}
		impl->axisvalue[i] = best;
		impl->buttonvalue[i] = pressed;
	}

	if ((impl->learning >= 0) && LearnStep( impl->learning )) impl->learning = -1;
	return;
}

bool HandControllers::HasInput( int input ) const
{
	if ((input < 0) || (input >= INPUT_COUNT)) return false;
	return !impl->conns[input].empty();
}

double HandControllers::GetAxis( int input ) const
{
	if ((input < 0) || (input >= INPUT_COUNT)) return 0.0;
	return impl->axisvalue[input];
}

bool HandControllers::GetButton( int input ) const
{
	if ((input < 0) || (input >= INPUT_COUNT)) return false;
	return impl->buttonvalue[input];
}

bool HandControllers::PopPanelEvent( PanelEvent& e )
{
	if (impl->events.empty()) return false;
	e = impl->events.front();
	impl->events.erase( impl->events.begin() );
	return true;
}

void HandControllers::CalibrateCenters( void )
{
	for (int i = 0; i < INPUT_COUNT; i++)
	{
		for (auto& c : impl->conns[i])
		{
			if (c.type != SUB_AXIS) continue;
			double raw = impl->devices[c.device].axisnorm[c.id];
			c.center = Clamp( raw );
			oapiWriteLogV( "(SSV_OV) [INFO] Hand controllers: center of %s on Joystick%d (%s) = %.3f, use it in the CENTER column", INPUT_NAMES[i], c.device + 1, impl->devices[c.device].name.c_str(), c.center );
		}
	}
	return;
}

std::string HandControllers::GetStatusText( void ) const
{
	static const char* const axisnames[8] = {"X", "Y", "Z", "RX", "RY", "RZ", "S0", "S1"};
	char buf[256];
	std::string t = "SSV game controllers (Ctrl+J: close, Ctrl+Shift+J: take the current position of the axes as center)\n";
	if (impl->devices.empty()) t += "no game controllers found\n";
	for (size_t i = 0; i < impl->devices.size(); i++)
	{
		const Device& d = impl->devices[i];
		sprintf_s( buf, 256, "Joystick%d: %s\n  ", (int)(i + 1), d.name.c_str() );
		t += buf;
		for (int k = 0; k < 8; k++)
		{
			sprintf_s( buf, 256, "%s %+.2f  ", axisnames[k], d.axisnorm[k] );
			t += buf;
		}
		t += "\n  buttons:";
		for (int k = 0; k < 128; k++) if (d.state.rgbButtons[k] & 0x80) t += " " + std::to_string( k );
		t += "\n";
	}
	t += "inputs:\n";
	for (int i = 0; i < INPUT_COUNT; i++)
	{
		if (impl->conns[i].empty()) continue;
		if (i < RMS_CAPTURE) sprintf_s( buf, 256, "  %s = %+.2f\n", INPUT_NAMES[i], impl->axisvalue[i] );
		else sprintf_s( buf, 256, "  %s = %s\n", INPUT_NAMES[i], impl->buttonvalue[i] ? "ON" : "off" );
		t += buf;
	}
	for (const auto& b : impl->panelbindings)
	{
		sprintf_s( buf, 256, "  PANEL %s/%s = %s\n", b.panel.c_str(), b.component.c_str(), b.pressed ? "ON" : "off" );
		t += buf;
	}
	return t;
}


const char* HandControllers::InputName( int input )
{
	return ((input >= 0) && (input < INPUT_COUNT)) ? INPUT_NAMES[input] : "?";
}

int HandControllers::DeviceCount( void ) const
{
	return (int)impl->devices.size();
}

std::string HandControllers::DeviceName( int index ) const
{
	if ((index < 0) || (index >= (int)impl->devices.size())) return "";
	return impl->devices[index].name;
}

void HandControllers::SetRawPolling( bool on )
{
	impl->raw = on;
}

std::string HandControllers::DescribeInput( int input ) const
{
	if ((input < 0) || (input >= INPUT_COUNT) || impl->conns[input].empty()) return "-";
	std::string t;
	for (const auto& c : impl->conns[input])
	{
		if (!t.empty()) t += ", ";
		t += "J" + std::to_string( c.device + 1 ) + " " + ctrlmath::FormatSubDevice( c.type, c.id );
		if (c.reverse) t += " (rev)";
	}
	return t;
}

void HandControllers::BeginLearn( void )
{
	for (auto& d : impl->devices)
	{
		d.learnState = d.state;
		for (int k = 0; k < 8; k++) d.learnAxes[k] = d.axisnorm[k];
	}
}

bool HandControllers::LearnStep( int input )
{
	if ((input < 0) || (input >= INPUT_COUNT) || !impl->di) return false;

	int dev = -1;
	int type = SUB_AXIS;
	int id = 0;
	bool reverse = false;

	for (size_t i = 0; (i < impl->devices.size()) && (dev < 0); i++)
	{
		const Device& d = impl->devices[i];
		// a controller that reads as centered (disconnected, or no state) has not moved: an axis that it had out of its center would look like a movement
		if (!d.valid) continue;
		if (IsAxisInput( input ))
		{
			const int a = ctrlmath::DetectAxisMove( d.learnAxes, d.axisnorm, 8, 0.5 );
			if (a >= 0)
			{
				dev = (int)i;
				type = SUB_AXIS;
				id = a;
			}
		}
		else
		{
			for (int k = 0; k < 128; k++)
			{
				if (((d.state.rgbButtons[k] & 0x80) != 0) && ((d.learnState.rgbButtons[k] & 0x80) == 0))
				{
					dev = (int)i;
					type = SUB_BUTTON;
					id = k;
					break;
				}
			}
			for (int p = 0; (p < 4) && (dev < 0); p++)
			{
				double h, v;
				double h0, v0;
				if (!ctrlmath::PovToDirection( d.state.rgdwPOV[p], h, v )) continue;
				if (ctrlmath::PovToDirection( d.learnState.rgdwPOV[p], h0, v0 )) continue;// was not at rest
				dev = (int)i;
				type = SUB_POV;
				if (fabs( h ) > 0.5)
				{
					id = p * 2;
					reverse = (h < 0.0);
				}
				else
				{
					id = (p * 2) + 1;
					reverse = (v < 0.0);
				}
			}
		}
	}
	if (dev < 0) return false;

	Connection c;
	c.device = dev;
	c.type = type;
	c.id = id;
	c.reverse = reverse;
	c.deadzone = (type == SUB_AXIS) ? ctrlmath::DefaultDeadzone( INPUT_NAMES[input] ) : 0.0;
	c.expo = 0.0;
	c.center = 0.0;
    // Learning a flight axis transfers its exclusive assignment. Other axes
    // and other devices retain their independent bindings.
    if (type == SUB_AXIS && input <= RPTA)
    {
        for (int other = RHC_PITCH; other <= RPTA; ++other)
        {
            if (other == input) continue;
            auto& bindings = impl->conns[other];
            const auto before = bindings.size();
            bindings.erase(std::remove_if(bindings.begin(), bindings.end(), [&](const Connection& bound) {
                return bound.type == SUB_AXIS && bound.device == dev && bound.id == id;
            }), bindings.end());
            if (before != bindings.size())
            {
                impl->axisvalue[other] = 0.0;
                impl->buttonvalue[other] = false;
            }
        }
    }
    impl->conns[input].clear();
    impl->conns[input].push_back(c);
    impl->axisvalue[input] = 0.0;
    impl->buttonvalue[input] = false;
	oapiWriteLogV( "(SSV_OV) [INFO] Hand controllers: %s assigned to Joystick%d %s", INPUT_NAMES[input], dev + 1, ctrlmath::FormatSubDevice( type, id ).c_str() );
	return true;
}

void HandControllers::StartLearn( int input )
{
	if ((input < 0) || (input >= INPUT_COUNT)) return;
	BeginLearn();
	impl->learning = input;
}

void HandControllers::StopLearn( void )
{
	impl->learning = -1;
}

int HandControllers::LearningInput( void ) const
{
	return impl->learning;
}

void HandControllers::ClearInput( int input )
{
	if ((input < 0) || (input >= INPUT_COUNT)) return;
	impl->conns[input].clear();
	impl->axisvalue[input] = 0.0;
	impl->buttonvalue[input] = false;
}

bool HandControllers::ToggleReverse( int input )
{
	if ((input < 0) || (input >= INPUT_COUNT) || impl->conns[input].empty()) return false;
	for (auto& c : impl->conns[input]) c.reverse = !c.reverse;
	return true;
}

bool HandControllers::SaveConfigs( std::string& message )
{
	int written = 0;
	bool ok = true;
	for (size_t i = 0; i < impl->devices.size(); i++)
	{
		Device& d = impl->devices[i];
		std::vector<std::string> lines;
		for (int input = 0; input < INPUT_COUNT; input++)
		{
			for (const auto& c : impl->conns[input])
			{
				if (c.device != (int)i) continue;
				lines.push_back( ctrlmath::FormatConfigLine( INPUT_NAMES[input], c.type, c.id, c.reverse, c.deadzone, c.expo, c.center ) );
			}
		}
		for (const auto& b : impl->panelbindings)
		{
			for (const auto& c : b.conns)
			{
				if (c.device != (int)i) continue;
				lines.push_back( ctrlmath::FormatConfigLine( "PANEL " + b.panel + "/" + b.component + ":" + ctrlmath::ActionName( b.action ), c.type, c.id, c.reverse, 0.0, 0.0, 0.0 ) );
			}
		}
		if (lines.empty() && d.cfgpath.empty()) continue;

		const std::string path = d.cfgpath.empty() ? (std::string( CONFIG_PATH ) + "Joystick" + std::to_string( i + 1 ) + ".cfg") : d.cfgpath;
		if (!d.cfgpath.empty()) CopyFileA( path.c_str(), (path + ".bak").c_str(), TRUE );// the first version stays as .bak

		std::ofstream file( path );
		if (!file.is_open())
		{
			ok = false;
			continue;
		}
		file << "# Written by the controllers page of the SSV settings MFD for: " << d.name << "\n";
		file << "# The file is used only for a controller whose name contains the text of the line DEVICE\n";
		file << "DEVICE\t" << d.name << "\n";
		file << "# INPUT\tSUBDEVID\tREVERSE\tDEADZONE\tEXPO\tCENTER\n";
		for (const auto& l : lines) file << l << "\n";
		d.cfgpath = path;
		written++;
	}
	message = ok ? ("Saved " + std::to_string( written ) + " file(s) in Config\\SSV\\Controllers") : "A file could not be written";
	return ok;
}
