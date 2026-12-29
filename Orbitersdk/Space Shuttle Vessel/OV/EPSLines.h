/****************************************************************************
  This file is part of Space Shuttle Vessel

  Lines of the discrete bundles between the panel R1 and the electrical power system (eps::PowerSystem): the switches of the panel (outputs of
  the switches, inputs of the system) and the talkbacks (outputs of the system, inputs of the talkbacks)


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
#ifndef _EPSLINES_H_
#define _EPSLINES_H_


namespace epslines
{
	inline constexpr int LINES_PER_BUNDLE = 16;

	// switches: the line of the first unit (A, B, C or 1, 2, 3) of each group; the others follow it. The momentary switches have a line for each end.
	enum SwitchLine
	{
		SW_FCBUS_OFF = 0,// FC/MAIN BUS A, B, C (down)
		SW_FCBUS_ON = 3,// (up)
		SW_TIE_OFF = 6,// MN BUS TIE A, B, C
		SW_TIE_ON = 9,
		SW_INVPWR_OFF = 12,// INV PWR 1, 2, 3
		SW_INVPWR_ON = 15,
		SW_INVAC_OFF = 18,// INV/AC BUS 1, 2, 3
		SW_INVAC_ON = 21,
		SW_SNSR_MONITOR = 24,// AC BUS SNSR 1, 2, 3 (three positions)
		SW_SNSR_OFF = 27,
		SW_SNSR_AUTO = 30,
		SW_ESS_FC = 33,// ESS BUS SOURCE FC 1, 2, 3 (ON)
		SW_ESS_MN = 36,// ESS BUS SOURCE MN B/C, C/A, A/B (ON)
		SW_FC_STOP = 39,// FUEL CELL 1, 2, 3 (down)
		SW_FC_START = 42,// (up)
		CB_AC_CONTR = 45,// AC CONTR AC1 A, B, C, AC2 A, B, C, AC3 A, B, C (closed)
		SW_CNTL_RESET = 54,// CONTROL BUS PWR MN A, B, C (momentary RESET, position 1)
		SW_PL_CABIN_B = 57,// PAYLOAD CABIN position 0 (MN B)
		SW_PL_CABIN_A = 58,// PAYLOAD CABIN position 2 (MN A)
		SW_PL_PRI_MNB = 59,// PAYLOAD PRI MN B ON (position 2)
		SW_PL_PRI_FC3 = 60,// PAYLOAD PRI FC 3 ON (position 2)
		SW_PL_PRI_MNC = 61,// PAYLOAD PRI MN C ON (position 2)
		SW_PL_AUX = 62,// PAYLOAD AUX ON (position 1)
		SW_PL_AFT_MNB = 63,// PAYLOAD AFT MN B ON (position 1)
		SW_PL_AFT_MNC = 64,// PAYLOAD AFT MN C ON (position 1)
		SW_PL_PRI_MNB_OFF = 65,// PAYLOAD PRI MN B OFF (position 0 of momentary switch; contactor opens on command)
		SW_PL_PRI_FC3_OFF = 66,// PAYLOAD PRI FC 3 OFF (position 0)
		SW_PL_PRI_MNC_OFF = 67,// PAYLOAD PRI MN C OFF (position 0)
		SW_LINES = 68
	};

	// talkbacks: the line of the first unit of each group
	enum TalkbackLine
	{
		TBL_FCBUS = 0,// FC MAIN BUS A, B, C: set = ON
		TBL_TIE = 3,// MN BUS TIE A, B, C: set = ON
		TBL_INVPWR = 6,// INV PWR 1, 2, 3: set = ON (USA005437 Fig. 4-16: ON flag in the upper half, OFF in the lower half when clear)
		TBL_INVAC = 9,// INV/AC BUS 1, 2, 3: set = ON
		TBL_READY = 12,// FUEL CELL READY FOR LOAD 1, 2, 3: set = gray (ready)
		TBL_COOLANT = 15,// FUEL CELL COOLANT PUMP dP 1, 2, 3: set = gray (the pump works)
		TBL_PRI_MNB = 18,// PAYLOAD PRI MN B: set = gray (MNB contactor closed to PRI PL)
		TBL_PRI_FC3 = 19,// PAYLOAD PRI FC 3: set = gray (FC 3 contactor closed to PRI PL)
		TBL_PRI_MNC = 20,// PAYLOAD PRI MN C: set = gray (MNC contactor closed to PRI PL)
		TBL_LINES = 21
	};

	inline constexpr int BundleCount( int lines ) { return (lines + LINES_PER_BUNDLE - 1) / LINES_PER_BUNDLE; }
	inline constexpr int SW_BUNDLES = BundleCount( SW_LINES );
	inline constexpr int TB_BUNDLES = BundleCount( TBL_LINES );
	inline constexpr int BundleOf( int line ) { return line / LINES_PER_BUNDLE; }
	inline constexpr int LineOf( int line ) { return line % LINES_PER_BUNDLE; }
	inline constexpr const char* SW_BUNDLE_NAME = "EPS_SW_";// + number
	inline constexpr const char* TB_BUNDLE_NAME = "EPS_TB_";// + number
}


#endif// _EPSLINES_H_
