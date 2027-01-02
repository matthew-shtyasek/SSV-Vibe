// Opt-in flight acceptance driver. The plan only operates ordinary flight controls.
#ifndef _FLIGHTACCEPTANCE_H_
#define _FLIGHTACCEPTANCE_H_

#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <cmath>
#include <SSV_ExternalAPI.h>

class FlightAcceptance
{
public:
	struct Action
	{
		std::string clock, command;
		double target;
		std::vector<std::string> args;
	};
	std::vector<Action> actions;
	size_t next = 0;
	std::string path;
	std::ofstream events;
	bool failed = false;
	bool brake = false;
	ULONGLONG lastHeartbeat = 0;
	double minStep = 1.0e9, maxStep = 0.0;

	explicit FlightAcceptance( const char* plan ) : path( plan ), events( path + ".events", std::ios::out | std::ios::trunc )
	{
		std::ifstream input( plan );
		std::string line;
		while (std::getline( input, line ))
		{
			if (line.empty() || line[0] == '#') continue;
			std::istringstream row( line );
			Action a;
			std::string number, arg;
			if (!std::getline( row, a.clock, '\t' ) || !std::getline( row, number, '\t' ) || !std::getline( row, a.command, '\t' )) { failed = true; break; }
			try
			{
				size_t end = 0;
				a.target = std::stod( number, &end );
				if (end != number.size() || !std::isfinite( a.target )) { failed = true; break; }
			}
			catch (const std::exception&) { failed = true; break; }
			while (std::getline( row, arg, '\t' )) a.args.push_back( arg );
			if (a.clock != "SIM" && a.clock != "MET" && a.clock != "AGL305" && a.clock != "MM" && a.clock != "CONTACT") { failed = true; break; }
			actions.push_back( a );
		}
		if (!input.eof() || !events || actions.empty()) failed = true;
		if (failed) events << "ERROR invalid_plan" << std::endl;
	}

	bool Due( const Action& a, double simt, double met, double agl, unsigned mm, bool contact ) const
	{
		if (a.clock == "SIM") return simt >= a.target;
		if (a.clock == "MET") return met >= a.target;
		if (a.clock == "AGL305") return mm == 305 && agl <= a.target;
		if (a.clock == "CONTACT") return contact;
		return mm == a.target;
	}

	bool Capture( VESSEL4* vessel, int mdu, size_t index, bool requireBase )
	{
		if (mdu < 0 || mdu >= ssvapi::MDU_COUNT) return false;
		constexpr LONG size = ssvapi::MDU_SIZE;
		BITMAPINFO info = {};
		info.bmiHeader.biSize = sizeof( BITMAPINFOHEADER );
		info.bmiHeader.biWidth = size;
		info.bmiHeader.biHeight = -size;
		info.bmiHeader.biPlanes = 1;
		info.bmiHeader.biBitCount = 32;
		info.bmiHeader.biCompression = BI_RGB;
		void* pixels = NULL;
		HDC dc = CreateCompatibleDC( NULL );
		if (!dc) return false;
		HBITMAP bitmap = CreateDIBSection( dc, &info, DIB_RGB_COLORS, &pixels, NULL, 0 );
		if (!bitmap) { DeleteDC( dc ); return false; }
		HGDIOBJ previous = SelectObject( dc, bitmap );
		ssvapi::MduPaint paint = {};
		paint.version = ssvapi::API_VERSION;
		paint.size = sizeof( paint );
		paint.mdu = mdu;
		paint.hdc = dc;
		paint.flags = ssvapi::MDU_PAINT_GDI;
		const bool painted = vessel->clbkGeneric( ssvapi::MSG_MDU_PAINT, 0, &paint ) == 1 && paint.available;
		GdiFlush();
		bool written = false;
		bool correctPage = !requireBase;
		if (painted)
		{
			BITMAPFILEHEADER header = {};
			header.bfType = 0x4D42;
			header.bfOffBits = sizeof( header ) + sizeof( info.bmiHeader );
			const DWORD bytes = size * size * 4;
			header.bfSize = header.bfOffBits + bytes;
			std::ofstream file( path + "." + std::to_string( index ) + ".bmp", std::ios::binary );
			file.write( reinterpret_cast<const char*>( &header ), sizeof( header ) );
			file.write( reinterpret_cast<const char*>( &info.bmiHeader ), sizeof( info.bmiHeader ) );
			file.write( static_cast<const char*>( pixels ), bytes );
			written = file.good();
			ssvapi::KeyboardState keyboard = {};
			keyboard.version = ssvapi::API_VERSION;
			keyboard.size = sizeof( keyboard );
			const bool hasState = vessel->clbkGeneric( ssvapi::MSG_KEYBOARD_STATE, 0, &keyboard ) == 1 && paint.idp >= 1 && paint.idp <= ssvapi::IDP_COUNT;
			const auto& idp = keyboard.idp[hasState ? paint.idp - 1 : 0];
			if (requireBase) correctPage = hasState && paint.page == 0 && idp.spec == -1 && idp.disp == -1 && idp.majorFunction == ssvapi::MAJOR_FUNCTION_GNC;
			events << "MDU index=" << index << " slot=" << mdu << " powered=" << paint.powered << " idp=" << paint.idp << " page=" << paint.page
				<< " spec=" << (hasState ? idp.spec : -2) << " disp=" << (hasState ? idp.disp : -2) << " major_function=" << (hasState ? idp.majorFunction : -2) << std::endl;
		}
		SelectObject( dc, previous );
		DeleteObject( bitmap );
		DeleteDC( dc );
		return written && paint.powered && correctPage;
	}
};

#endif
