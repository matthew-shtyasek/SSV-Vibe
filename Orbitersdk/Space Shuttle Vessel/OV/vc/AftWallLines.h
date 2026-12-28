/****************************************************************************
  This file is part of Space Shuttle Vessel
  The discrete lines of the panels of the lower aft wall (A11, A12, A13, A14, A15): which line of which bundle carries which position of which switch.
  Without calls of Orbiter, the panels set the lines and the systems read them.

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
#ifndef _VC_AFTWALLLINES_H_
#define _VC_AFTWALLLINES_H_


namespace vc
{
	namespace aftlines
	{
		// ---- A12 (Crew Operations Manual, 2.1: APU heaters, hydraulic heaters, hydraulic circulation pumps) ----
		/** APU HEATER TANK/FUEL LINE/H2O SYS 1A, 1B, 2A, 2B, 3A, 3B (AUTO up, OFF down) and GAS GEN/FUEL PUMP 1, 2, 3 (A AUTO up, B AUTO down, OFF center): "line set" = the heater system is powered (its thermostat controls it). */
		inline constexpr const char* A12_APU_HEATERS = "A12_APU_HEATERS";
		inline constexpr int A12_TANK_AUTO = 0;// + 2 * (APU - 1) + (0 for the heater system A, 1 for B)
		inline constexpr int A12_GAS_GEN_AUTO = 6;// + 2 * (APU - 1) + (0 for A AUTO, 1 for B AUTO)
		/** APU HEATER LUBE OIL LINE 1, 2, 3 (A AUTO up, B AUTO down) and HYDRAULIC HEATER rudder/speed brake, body flap, elevon, aft fuselage (A, B: AUTO up, OFF down). */
		inline constexpr const char* A12_LINE_HEATERS = "A12_LINE_HEATERS";
		inline constexpr int A12_LUBE_AUTO = 0;// + 2 * (APU - 1) + (0 for A AUTO, 1 for B AUTO)
		inline constexpr int A12_HYD_HEATER_AUTO = 6;// + 2 * (area 0 to 3: rudder/speed brake, body flap, elevon, aft fuselage) + (0 for A, 1 for B)
		/** HYD CIRC PUMP POWER 1, 2, 3 (panel A12): maintained two-position switch without OFF center (COM A12 figure): up = MN A/MN B/MN C, down = MN B/MN C/MN A. */
		inline constexpr const char* A12_CIRC_PUMPS = "A12_CIRC_PUMPS";
		inline constexpr int A12_CIRC_UP = 0;// + 2 * (pump - 1)
		inline constexpr int A12_CIRC_DOWN = 1;// + 2 * (pump - 1)
		inline constexpr int A12_CIRC_PANEL = 15;// the panel A12 is in the vehicle (set by it): without the panel the pumps have their own buses

		/** FC 3 STRUCT RTN (the structure return of the fuel cell 3; under a cover): ON up, OFF down; the indicator DS4 shows ON. */
		inline constexpr const char* A12_FC3_BUNDLE = "A12_FC3_RTN";
		inline constexpr int A12_FC3_RTN_ON = 0;
		inline constexpr int A12_FC3_RTN_OFF = 1;

		/** The main bus (0 = MN A, 1 = MN B, 2 = MN C) that the circulation pump (1 to 3) has by the position of its switch; -1 = OFF (both lines or none are set). */
		inline int CircPumpBus( int pump, bool up, bool down )
		{
			if (up == down) return -1;
			return up ? (pump - 1) : (pump % 3);
		}

		// ---- A14 (the heaters of the RCS and OMS, the RCS jets, the pyro of the Ku antenna and of the RMS; Crew Operations Manual 2.1 and 2.4) ----
		/** FWD RCS (0), OMS KIT (1), CRSFD LINES A (2) and B (3) heaters: line 2 * k = A AUTO (up), 2 * k + 1 = B AUTO (down), OFF is the center. */
		inline constexpr const char* A14_HEATERS = "A14_HEATERS";
		/** FWD RCS JET 1 to 5 (A14_FWD_JET_AUTO + j) and AFT RCS JET 1 to 5 (A14_AFT_JET_AUTO + j): AUTO (up); OFF (down) has no line. */
		inline constexpr const char* A14_JETS = "A14_RCS_JETS";
		inline constexpr int A14_FWD_JET_AUTO = 0;
		inline constexpr int A14_AFT_JET_AUTO = 5;
		/** PYRO KU ANT ARM and JETT: the lines of the deployed assembly of the Ku-band antenna (comm/DeployedAssembly.cpp reads the same bundle by its name). */
		inline constexpr const char* A14_KU_PYRO = "KU_PYRO";
		inline constexpr int A14_KU_ARM = 0;
		inline constexpr int A14_KU_JETT = 1;
		/** PYRO PORT and STARBOARD RMS: ARM, SHLDR, LATCHES FWD, MID, AFT: line 2 * i = JETT (up), 2 * i + 1 = GUILLOTINE (down); the port RMS LATCHES switch has GND RESET on line 10 and DEADFACE on 11 (RMS.cpp). */
		inline constexpr const char* A14_RMS_PYRO[2] = {"RMS_PYRO", "RMS_PYRO_STBD"};

		// ---- A13 (GPS and orbiter audio) ----
		inline constexpr const char* A13_GPS = "A13_GPS";
		inline constexpr int A13_PRE_UC_MNA = 0;// GPS PRE AMPL UC: MN A (up)
		inline constexpr int A13_PRE_UC_MNC = 1;// MN C (down)
		inline constexpr int A13_PRE_LC_MNC = 2;// GPS PRE AMPL LC: MN C (up)
		inline constexpr int A13_PRE_LC_MNA = 3;// MN A (down)
		inline constexpr int A13_RCV_ON = 4;// + (receiver - 1): RECEIVER/PROCESSOR ASSY POWER 1, 2: ON (up)
		inline constexpr int A13_MODE_RUN = 6;// + 2 * (receiver - 1): MODE RUN (up)
		inline constexpr int A13_MODE_DUMP = 7;// + 2 * (receiver - 1): MODE DUMP (down; HALT is the center)
		inline constexpr int A13_SPKR_MIC = 10;// OS AUDIO SPKR PWR SPKR/MIC (up)
		inline constexpr int A13_SPKR = 11;// SPKR (center; OFF is down)
		/** the buses of the GPS: the preamplifiers by the switches, the receivers (estimate [E]: the baseline does not say) from MN A and MN B */
		inline constexpr int A13_RCV_BUS[2] = {0, 1};
		/** OS AUDIO MASTER SPEAKER VOLUME (R2): the voltage of the line is 5 V times the position of the knob (0 = MIN, 1 = MAX). */
		inline constexpr const char* A13_AUDIO = "A13_AUDIO";
		inline constexpr int A13_VOLUME = 0;

		// ---- A11 and A15 (the cryogenic tank sets of the mid deck and of the payload bay, the payload specialist power) ----
		inline constexpr const char* A11_CRYO = "A11_CRYO";
		inline constexpr int A11_TK4_AUTO = 0;// O2 TK 4 heaters (AUTO up, ON down)
		inline constexpr int A11_TK4_ON = 1;
		inline constexpr int A11_TK5_AUTO = 2;
		inline constexpr int A11_TK5_ON = 3;
		inline constexpr int A11_RESET = 4;// TK 4/5 RESET (up)
		inline constexpr int A11_TEST = 5;// TEST (down)
		inline constexpr int A11_H2A_AUTO = 6;
		inline constexpr int A11_H2A_ON = 7;
		inline constexpr int A11_H2B_AUTO = 8;
		inline constexpr int A11_H2B_ON = 9;
		inline constexpr int A11_MS_CCU_ON = 10;// MS COMM CCU PWR
		inline constexpr int A11_MS_MNC_ON = 11;// DC UTILITY POWER MN C
		inline constexpr const char* A15_CRYO = "A15_CRYO";// the tank sets 5 to 9: sets[k]: O2 A AUTO, O2 A ON, O2 B AUTO, O2 B ON, RESET, TEST, H2 A AUTO, H2 A ON, H2 B AUTO, H2 B ON = 10 lines of a set in the bundle "A15_CRYO<k>"
		inline constexpr int CRYO_SET_LINES = 10;
		inline constexpr const char* A15_POWER = "A15_POWER";
		inline constexpr int A15_PP_MNA = 0;// PALLET POWER MN A ON
		inline constexpr int A15_PP_MNB = 1;
		inline constexpr int A15_PH_A_AUTO = 2;// PALLET HEATERS A AUTO
		inline constexpr int A15_PH_B_AUTO = 3;
		inline constexpr int A15_PS_COMM_ON = 4;// PS COMM CCU PWR ON
		inline constexpr int A15_PS_DC_ON = 5;// DC UTILITY POWER MN C ON
		inline constexpr int A15_PS_AC_ON = 6;// AC UTILITY POWER AC 3 ON
		inline constexpr int A15_PP_OFF = 7;// + 0 for MN A, + 1 for MN B: PALLET POWER OFF (down): the indicators PPCA-1, PPCA-2 show OFF
		/** The circuit breakers CB1 to CB26 of A15 (the pallet cryo tank sets 6 to 9 and the control power of the PPCAs): the line of CB number n (1 to 26) is (n - 1) % 16 of the bundle A15_BREAKERS[(n - 1) / 16];
		    the voltage is 28 V when the breaker is in, 0 when it is out. */
		inline constexpr const char* A15_BREAKERS[2] = {"A15_CB_1_16", "A15_CB_17_26"};
		inline constexpr int BUNDLE_LINES = 16;
	}
}


#endif// _VC_AFTWALLLINES_H_
