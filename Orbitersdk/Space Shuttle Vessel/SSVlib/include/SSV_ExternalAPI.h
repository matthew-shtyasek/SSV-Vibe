/****************************************************************************
  This file is part of Space Shuttle Vessel
  The messages between the orbiter (SSV_OV) and the plugins that work with it from outside (the external keyboard, the external display): what the plugin may ask and what it gets.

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
#ifndef _SSV_EXTERNAL_API_H_
#define _SSV_EXTERNAL_API_H_


#include <OrbiterAPI.h>
#include <VesselAPI.h>
#include <cstring>


/**
 * The way to talk to the orbiter: `static_cast<VESSEL3*>(oapiGetVesselInterface( hVessel ))->clbkGeneric( message, 0, &data )` (the vessel has to be of the class "SSV_OV"). The call is made in the
 * main thread of Orbiter (the callbacks of the plugin), not in another one. The call returns 1 when the orbiter has answered the message, 0 when it is not an orbiter of SSV or does not know the message.
 */
namespace ssvapi
{
	/** The version of this interface; it grows when a structure changes. */
	inline constexpr int API_VERSION = 1;
	inline constexpr const char* VESSEL_CLASS = "SSV_OV";

	inline constexpr int MSG_KEYBOARD_STATE = VMSG_USER + 0x4001;// context: KeyboardState*
	inline constexpr int MSG_KEYBOARD_KEY = VMSG_USER + 0x4002;// context: KeyRequest*
	inline constexpr int MSG_MDU_PAINT = VMSG_USER + 0x4003;// context: MduPaint*
	inline constexpr int MSG_MDU_BUTTON = VMSG_USER + 0x4004;// context: MduButton*

	inline constexpr int IDP_COUNT = 4;
	inline constexpr int KEYBOARD_COUNT = 3;
	inline constexpr int KEY_COUNT = 32;
	inline constexpr int SCRATCH_PAD_SIZE = 64;
	inline constexpr int MDU_COUNT = 11;
	inline constexpr int MDU_SIZE = 512;// the picture of an MDU is MDU_SIZE x MDU_SIZE pixels
	inline constexpr int MDU_BUTTON_COUNT = 5;// the keys of the edge menu below the picture
	inline constexpr int MDU_PAINT_GDI = 1;// MduPaint::flags

	/** The three keyboards of the orbiter: the commander's and the pilot's on panel C2 and the one of the mission specialist on the aft panel A12A2. */
	enum Keyboard
	{
		KEYBOARD_CDR = 0,
		KEYBOARD_PLT = 1,
		KEYBOARD_MS = 2
	};

	/** The major function of an IDP (the GPC that it works with). */
	enum MajorFunction
	{
		MAJOR_FUNCTION_GNC = 0,
		MAJOR_FUNCTION_SM = 1,
		MAJOR_FUNCTION_PL = 2
	};

	/** The keys: the numbers are those of the keys of the orbiter (dps_defs.h, SSV_KEY_*), from 1; the rows of the keyboard from the top left to the bottom right. */
	enum Key
	{
		KEY_FAULT_SUMM = 1, KEY_SYS_SUMM = 2, KEY_MSG_RESET = 3, KEY_ACK = 4,
		KEY_GPC_CRT = 5, KEY_A = 6, KEY_B = 7, KEY_C = 8,
		KEY_IO_RESET = 9, KEY_D = 10, KEY_E = 11, KEY_F = 12,
		KEY_ITEM = 13, KEY_1 = 14, KEY_2 = 15, KEY_3 = 16,
		KEY_EXEC = 17, KEY_4 = 18, KEY_5 = 19, KEY_6 = 20,
		KEY_OPS = 21, KEY_7 = 22, KEY_8 = 23, KEY_9 = 24,
		KEY_SPEC = 25, KEY_MINUS = 26, KEY_0 = 27, KEY_PLUS = 28,
		KEY_RESUME = 29, KEY_CLEAR = 30, KEY_DOT = 31, KEY_PRO = 32
	};

	/** What one IDP (the integrated display processor, 1 to 4, that has a CRT) knows. */
	struct IdpState
	{
		int powered;// the switch IDP/CRT POWER is on and the main bus of the IDP has its voltage (without it the CRT is dark and no key is taken)
		int majorFunction;// MajorFunction
		int spec;// the SPEC page on its CRT, -1: none
		int disp;// the DISP page, -1: none
		int keyboards;// the keyboards that the IDP takes the keys of (the selectors on panel C2): the bits 1 << Keyboard
		int completeLine;// the scratch pad line is complete (the next key starts a new line)
		char scratchPad[SCRATCH_PAD_SIZE];// the scratch pad line as it is on the CRT ("ITEM 1 +5 EXEC"), the keys in words, with the end 0
	};

	/** MSG_KEYBOARD_STATE: the module fills in `version` and `size` (sizeof) before the call. */
	struct KeyboardState
	{
		int version;// API_VERSION (in) and the one of the orbiter (out)
		int size;// sizeof( KeyboardState ) of the module that asks
		IdpState idp[IDP_COUNT];
		int receivingIdp[KEYBOARD_COUNT];// the IDP (1 to 4) that takes the keys of the keyboard now, 0: none
		int majorMode;// the major mode of the GPCs (for example 201), 0: none
	};

	/** MSG_KEYBOARD_KEY: one press of a key (the key goes into the scratch pad of the IDP that has the keyboard selected, as a press with the mouse on the keyboard of the cockpit does). */
	struct KeyRequest
	{
		int keyboard;// Keyboard
		int key;// Key
		int accepted;// out: an IDP took the key (it is powered and has the keyboard selected)
	};

	/** The displays of the orbiter: the numbers are those of the MDUs of the cockpit (vc_defs.h, MDUID_*). */
	enum Mdu
	{
		MDU_CDR1 = 0, MDU_CDR2 = 1, MDU_PLT1 = 2, MDU_PLT2 = 3,
		MDU_CRT1 = 4, MDU_CRT2 = 5, MDU_CRT3 = 6, MDU_CRT4 = 7,
		MDU_MFD1 = 8, MDU_MFD2 = 9, MDU_AFD1 = 10
	};

	inline const char* MduName( int mdu )
	{
		static const char* const NAMES[MDU_COUNT] = {"CDR1", "CDR2", "PLT1", "PLT2", "CRT1", "CRT2", "CRT3", "CRT4", "MFD1", "MFD2", "AFD1"};
		return ((mdu >= 0) && (mdu < MDU_COUNT)) ? NAMES[mdu] : "";
	}

	/**
	 * MSG_MDU_PAINT: the display is painted by the orbiter (the pages of the DPS, the flight instruments...) on a device context of the module, MDU_SIZE x MDU_SIZE pixels from (0, 0).
	 * The picture is black when the display has no power (its main bus, the breaker, the power knob of the bezel, the IDP that drives it), as the glass of the cockpit is.
	 * The module fills in `version`, `size` (sizeof), `mdu` and `hdc` (a memory DC with a bitmap of 512 x 512 or more, the same process) before the call.
	 */
	struct MduPaint
	{
		int version;// API_VERSION (in) and the one of the orbiter (out)
		int size;// sizeof( MduPaint ) of the module that asks
		int mdu;// Mdu
		HDC hdc;// where to paint
		int flags;// in: MDU_PAINT_GDI to paint with GDI (the pages of the inline client) and not as the cockpit does
		int available;// out: the display exists in this orbiter (it was painted)
		int powered;// out: the display has power (without it the picture is black)
		int idp;// out: the IDP (1 to 4) that drives it, 0: none
		int page;// out: the page of the display (0 DPS, 1 A/E PFD, 2 ORBIT PFD, 3 OMS/MPS, 4 HYD/APU, 5 SPI, 6 CST menu, 7 IDP CST)
		int menu;// out: the menu of the edge keys
	};

	/** MSG_MDU_BUTTON: a press of a key of the edge menu of a display (the keys below the picture, 0 to MDU_BUTTON_COUNT - 1 from the left; the same as the click on the bezel of the cockpit). */
	struct MduButton
	{
		int mdu;// Mdu
		int button;// 0 to MDU_BUTTON_COUNT - 1
		int accepted;// out: the orbiter has the display
	};

	/** The orbiter of SSV that a module works with: `preferred` if it is one, else the one in focus, else the first one that there is; NULL if none. */
	inline OBJHANDLE FindVessel( OBJHANDLE preferred = NULL )
	{
		auto isSsv = []( OBJHANDLE h ) {
			if ((h == NULL) || !oapiIsVessel( h )) return false;
			VESSEL* v = oapiGetVesselInterface( h );
			return (v != NULL) && (strcmp( v->GetClassName(), VESSEL_CLASS ) == 0);
		};
		if (isSsv( preferred )) return preferred;
		OBJHANDLE focus = oapiGetFocusObject();
		if (isSsv( focus )) return focus;
		for (DWORD i = 0; i < oapiGetVesselCount(); i++)
		{
			OBJHANDLE h = oapiGetVesselByIndex( i );
			if (isSsv( h )) return h;
		}
		return NULL;
	}
}


#endif// _SSV_EXTERNAL_API_H_
