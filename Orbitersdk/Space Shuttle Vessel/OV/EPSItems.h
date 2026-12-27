/****************************************************************************
  This file is part of Space Shuttle Vessel

  Loads of the electrical power system by position (item of the equipment baseline), without Orbiter calls so it can be tested alone

  Source of the numbers: NASA JSC-12561 (77-FM-23 Rev 5, August 1980), Orbiter Electrical Equipment Utilization Baseline, NTRS 19800020910;
  the table is read in H:\!SSV\docs\eps (JSC-12561_equipment_items_OCR.csv). The first column of an item is its ID NO of the baseline.
  [E] = estimate of the project (the baseline does not say): which bus feeds the item, the rule that turns it on when the baseline only gives the
  phase of the flight in a text, the equipment that the table lost in the recognition (taken equal to its twin).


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
#ifndef _EPSITEMS_H_
#define _EPSITEMS_H_


#include <cmath>


namespace epsitems
{
	// phases of the flight by major mode: the baseline gives the use of most of the avionics by phase
	enum Phase {PH_ASCENT = 0, PH_POST, PH_ORBIT, PH_DEORBIT, PH_ENTRY, PH_COUNT};

	/** Phase of the flight of a major mode (0 and unknown modes are taken as on orbit). */
	inline int PhaseOf( int mm )
	{
		if ((mm >= 101) && (mm <= 103)) return PH_ASCENT;
		if ((mm >= 104) && (mm <= 106)) return PH_POST;
		if ((mm >= 301) && (mm <= 303)) return PH_DEORBIT;
		if (((mm >= 304) && (mm <= 305)) || ((mm >= 601) && (mm <= 603))) return PH_ENTRY;
		return PH_ORBIT;
	}

	/**
	 * The avionics that works only on the ascent and on the entry (the controllers of the main engines, the drivers of the thrust vector control and of the aerosurfaces, the master events
	 * controllers, the air data and the landing aids), [W] by phase. The ascent is calibrated to the 26.7 kW of the whole vehicle at the liftoff (PLAN 16.1; 5 GPCs in RUN and all the MDMs on give
	 * 17.7 kW without it); the entry to 1.5 times the power of the orbit (2 GPCs, 15.8 kW), the lower end of the "1.5 to 2 times" [E]; the other two phases are in between [E].
	 */
	inline constexpr double PHASE_AVIONICS_W[PH_COUNT] = {6665.6, 4000.0, 0.0, 3000.0, 6000.0};// ascent lumped remainder after itemizing MEC/SRB/CNTL/ET loads below (calibrated to the 26.7 kW liftoff total with itemized loads on)

	enum Rule
	{
		R_PHASE = 0,// w[phase]
		R_RMS_ON,// the arm is selected and has power
		R_RMS_BACKUP,// RMS POWER in BACKUP only
		R_RMS_MOTORS,// the electrical power of the motors of the joints from their work (RMSMotors.h); w[0] is the baseline value that calibrates it
		R_MPM_MOTOR,// arg = motor (0, 1) of the MPM deploy/stow drive: w[0] times its use
		R_MRL_MOTOR,// arg = 2 * latch (FWD, MID, AFT) + motor
		R_PL_MOTOR,// arg = 2 * payload (1 to 3) + motor: the retention latches
		R_FLOOD,// arg = mask of the lines of PLB_LIGHTS: w[0] times the share of the lines that are on
		R_FLOOD_DOCK// docking light: bright (line 8) all, dim (line 7) half [E]
	};

	struct Item
	{
		const char* id;
		const char* name;
		int rule;
		int arg;
		bool ac;// on the AC buses (the baseline gives the power at its terminals)
		double w[PH_COUNT];
	};

	// ascent, post insertion, orbit, deorbit, entry
	#define EPS_PH(a, p, o, d, e) {a, p, o, d, e}
	#define EPS_W(x) {x, 0.0, 0.0, 0.0, 0.0}

	// guidance and navigation (table A-I); the use by phase is read from the text of the baseline (the page 37 and 38 of the PDF): the IMU 1 operates from the
	// power transfer until 6.5 min after stoproll, the IMU 2 and 3 operate until 30 min after OMS-2 and from 1.5 hr prior to deorbit, the IMU 2 is in standby
	// in between; [E] the burns, the stationkeeping and the EVAs that put the IMU 2 in operate in orbit, and the two hours of the ADTA, RGA and ASA after OMS-2
	// are not kept, the equipment of the ascent is off in OPS 2
	inline constexpr Item ITEMS[] =
	{
		{"01010100", "IMU #1 OPERATE", R_PHASE, 0, false, EPS_PH( 121.0, 121.0, 121.0, 121.0, 121.0 )},
		{"01010200", "IMU #2 OPERATE (STANDBY in orbit 51 W)", R_PHASE, 0, false, EPS_PH( 121.0, 121.0, 51.0, 121.0, 121.0 )},
		{"01010300", "IMU #3 OPERATE", R_PHASE, 0, false, EPS_PH( 121.0, 121.0, 0.0, 121.0, 121.0 )},
		{"01040100", "ADTA #1", R_PHASE, 0, false, EPS_PH( 64.0, 64.0, 0.0, 64.0, 64.0 )},
		{"01040200", "ADTA #2", R_PHASE, 0, false, EPS_PH( 64.0, 64.0, 0.0, 64.0, 64.0 )},
		{"01040300", "ADTA #3", R_PHASE, 0, false, EPS_PH( 64.0, 64.0, 0.0, 64.0, 64.0 )},
		{"01040400", "ADTA #4", R_PHASE, 0, false, EPS_PH( 64.0, 64.0, 0.0, 64.0, 64.0 )},
		{"01130100", "RGA #1 OPR", R_PHASE, 0, false, EPS_PH( 25.0, 25.0, 0.0, 25.0, 25.0 )},
		{"01130200", "RGA #2 OPR", R_PHASE, 0, false, EPS_PH( 25.0, 25.0, 0.0, 25.0, 25.0 )},
		{"01130300", "RGA #3 OPR", R_PHASE, 0, false, EPS_PH( 25.0, 25.0, 0.0, 25.0, 25.0 )},
		{"01130400", "RGA #4 OPR", R_PHASE, 0, false, EPS_PH( 25.0, 25.0, 0.0, 25.0, 25.0 )},
		{"01090100", "ASA1 PWR SUP LOGIC", R_PHASE, 0, false, EPS_PH( 52.0, 52.0, 0.0, 52.0, 52.0 )},
		{"01090200", "ASA2 PWR SUP LOGIC", R_PHASE, 0, false, EPS_PH( 52.0, 52.0, 0.0, 52.0, 52.0 )},
		{"01090300", "ASA3 PWR SUP LOGIC", R_PHASE, 0, false, EPS_PH( 52.0, 52.0, 0.0, 52.0, 52.0 )},
		{"01090400", "ASA4 PWR SUP LOGIC", R_PHASE, 0, false, EPS_PH( 52.0, 52.0, 0.0, 52.0, 52.0 )},
		{"01101100", "ASA 1 ACTUATORS", R_PHASE, 0, false, EPS_PH( 36.0, 17.0, 0.0, 17.0, 36.0 )},
		{"01101200", "ASA 2 ACTUATORS", R_PHASE, 0, false, EPS_PH( 36.0, 17.0, 0.0, 17.0, 36.0 )},
		{"01101300", "ASA 3 ACTUATORS", R_PHASE, 0, false, EPS_PH( 36.0, 17.0, 0.0, 17.0, 36.0 )},
		{"01101400", "ASA 4 ACTUATORS", R_PHASE, 0, false, EPS_PH( 17.0, 17.0, 0.0, 17.0, 17.0 )},
		{"01080100", "ATVC #1 PWR SUP", R_PHASE, 0, false, EPS_PH( 50.0, 39.0, 0.0, 0.0, 0.0 )},
		{"01080200", "ATVC #2 PWR SUP", R_PHASE, 0, false, EPS_PH( 50.0, 39.0, 0.0, 0.0, 0.0 )},
		{"01080300", "ATVC #3 PWR SUP", R_PHASE, 0, false, EPS_PH( 50.0, 39.0, 0.0, 0.0, 0.0 )},
		{"01080400", "ATVC #4 PWR SUP", R_PHASE, 0, false, EPS_PH( 50.0, 39.0, 0.0, 0.0, 0.0 )},
		{"01082100", "ATVC #1 ACTS", R_PHASE, 0, false, EPS_PH( 9.0, 3.0, 0.0, 0.0, 0.0 )},
		{"01082200", "ATVC #2 ACTS", R_PHASE, 0, false, EPS_PH( 9.0, 3.0, 0.0, 0.0, 0.0 )},
		{"01082300", "ATVC #3 ACTS", R_PHASE, 0, false, EPS_PH( 9.0, 3.0, 0.0, 0.0, 0.0 )},
		{"01082400", "ATVC #4 ACTS", R_PHASE, 0, false, EPS_PH( 9.0, 3.0, 0.0, 0.0, 0.0 )},

		// manipulator arm (table A-XVIII, the left arm: the right arm of table A-VIII has the same numbers); the state of the arm comes from the RMS
		{"51010100", "LH RMS MOTORS", R_RMS_MOTORS, 0, false, EPS_W( 634.0 )},
		{"51010200", "LH RMS ELECTRONICS", R_RMS_ON, 0, false, EPS_W( 211.0 )},
		{"51010310", "LH RMS B/U ELECT", R_RMS_BACKUP, 0, false, EPS_W( 60.0 )},
		{"51020000", "MANIP CTL INT UNIT", R_RMS_ON, 0, false, EPS_W( 150.0 )},
		{"51030100", "MANIP CNTL PANEL DC", R_RMS_ON, 0, false, EPS_W( 5.0 )},
		{"51030200", "MANIP CNTL PANEL AC", R_RMS_ON, 0, true, EPS_W( 113.0 )},
		{"51040100", "LH RMS POSIT MTR 1 (equal to the MTR 2)", R_MPM_MOTOR, 0, true, EPS_W( 70.0 )},
		{"51040200", "LH RMS POSIT MTR 2", R_MPM_MOTOR, 1, true, EPS_W( 70.0 )},
		{"51050100", "L MAN FWD RET LCH 1", R_MRL_MOTOR, 0, true, EPS_W( 60.0 )},
		{"51060200", "L MAN FWD RET LCH 2", R_MRL_MOTOR, 1, true, EPS_W( 60.0 )},
		{"51060300", "L MAN MID RET LCH 1", R_MRL_MOTOR, 2, true, EPS_W( 60.0 )},
		{"51060400", "L MAN MID RET LCH 2", R_MRL_MOTOR, 3, true, EPS_W( 60.0 )},
		{"51060500", "L MAN AFT RET LCH 1", R_MRL_MOTOR, 4, true, EPS_W( 60.0 )},
		{"51060600", "L MAN AFT RET LCH 2", R_MRL_MOTOR, 5, true, EPS_W( 60.0 )},

		// payload retention latches: three-phase AC motors from the mid motor control assemblies (JSC-12770 Vol. 2 3.3.3.3); JSC-12561 items 51070100..51070600 give 100 W for each motor position MT 1 and MT 2
		{"51070100", "PL RET LCH DR 1 MT 1", R_PL_MOTOR, 2, true, EPS_W( 100.0 )},
		{"51070200", "PL RET LCH DR 1 MT 2", R_PL_MOTOR, 3, true, EPS_W( 100.0 )},
		{"51070300", "PL RET LCH DR 2 MT 1", R_PL_MOTOR, 4, true, EPS_W( 100.0 )},
		{"51070400", "PL RET LCH DR 2 MT 2", R_PL_MOTOR, 5, true, EPS_W( 100.0 )},
		{"51070500", "PL RET LCH DR 3 MT 1", R_PL_MOTOR, 6, true, EPS_W( 100.0 )},
		{"51070600", "PL RET LCH DR 3 MT 2", R_PL_MOTOR, 7, true, EPS_W( 100.0 )},

		// floodlights of the payload bay (panel A7U, bundle PLB_LIGHTS): [E] the assemblies feed the lights in the order of the switches of the panel (the first
		// three, the other three), the baseline does not say it
		{"03480100", "PLB FLDLT ELEC ASY1", R_FLOOD, 0x07, false, EPS_W( 200.0 )},
		{"03480200", "PLB FLDLT ELEC ASY2", R_FLOOD, 0x38, false, EPS_W( 195.0 )},
		{"03540000", "FWD BULKHD FLDLT EA1", R_FLOOD, 0x40, false, EPS_W( 170.0 )},
		{"03510000", "OV DOCKING FLDLT EA2", R_FLOOD_DOCK, 0, false, EPS_W( 130.0 )},
		{"03500000", "LH RMS FLOODLIGHT", R_FLOOD, 0x200, false, EPS_W( 132.0 )},
		{"03501000", "LRMS FLDLT VOLT BSTR", R_FLOOD, 0x200, false, EPS_W( 41.0 )}

		// the power of the payloads is not here: the baseline leaves the payload auxiliary power A and B (08140100, 08140200) to be decided, and the draw
		// is the one of each payload (JSC-12770 Vol. 2: the payload takes the power of the buses PRI PL, SEC PL, AFT PL B and C, AUX PL A and B that the
		// orbiter offers); it has to be searched payload by payload (docs\eps\PAYLOAD_POWER.md)
	};
	inline constexpr int ITEM_COUNT = static_cast<int>(sizeof( ITEMS ) / sizeof( ITEMS[0]));

	#undef EPS_PH
	#undef EPS_W

	/** State of the orbiter that the items depend on. */
	struct Context
	{
		int mm;
		bool rmsOn, rmsBackup;
		double rmsMotorsW;// [W] electrical power of the motors of the joints (see RMS::GetMotorPower)
		double mpmMotor[2];// [0, 1] individual motors of the deploy/stow drive that run
		double mrlMotor[3][2];// [latch FWD/MID/AFT][motor 0/1] individual motors of the retention latches of the arm that run
		double plMotors[3][2];// [0, 1] motors of the retention latches of the payloads 1 to 3
		bool flood[10];// lines of PLB_LIGHTS
		int payloads;// payloads in the bay (not held by the arm)

		Context()
		{
			mm = 0;
			rmsOn = rmsBackup = false;
			rmsMotorsW = 0.0;
			mpmMotor[0] = mpmMotor[1] = 0.0;
			for (int i = 0; i < 3; i++)
			{
				mrlMotor[i][0] = mrlMotor[i][1] = 0.0;
				plMotors[i][0] = plMotors[i][1] = 0.0;
			}
			for (int i = 0; i < 10; i++) flood[i] = false;
			payloads = 0;
		}
	};

	/**
	 * AC bus (0, 1, 2 = AC 1, 2, 3) of a three-phase AC item (JSC-12770 Vol. 2 3.3.3.3: each motor control assembly has two AC buses and the redundant motors
	 * of a mechanism are fed from different halves). [E] Exact MCA channel of each item is not in the baseline: the three payload drives are balanced over AC 1..3
	 * and motor 1 and motor 2 of each drive are on different AC buses; MPM motor 1 on AC 1 and motor 2 on AC 2; MRL groups balanced with the two motors on different buses.
	 * Single-phase AC items keep the historical bus `fallback`.
	 */
	inline int AcBusOf( const Item& it, int fallback )
	{
		switch (it.rule)
		{
			case R_PL_MOTOR: return ((it.arg / 2) - 1 + (it.arg % 2)) % 3;
			case R_MPM_MOTOR: return it.arg % 3;
			case R_MRL_MOTOR: return ((it.arg / 2) + (it.arg % 2)) % 3;
			default: return fallback;
		}
	}

	inline double Clamp01( double x )
	{
		return (x < 0.0) ? 0.0 : ((x > 1.0) ? 1.0 : x);
	}

	/** Power of an item in the given state [W], zero if it is off. */
	inline double Watts( const Item& it, const Context& c )
	{
		switch (it.rule)
		{
			case R_PHASE: return it.w[PhaseOf( c.mm )];
			case R_RMS_ON: return c.rmsOn ? it.w[0] : 0.0;
			case R_RMS_BACKUP: return (c.rmsOn && c.rmsBackup) ? it.w[0] : 0.0;
			case R_RMS_MOTORS: return c.rmsOn ? ((c.rmsMotorsW < 0.0) ? 0.0 : c.rmsMotorsW) : 0.0;
			case R_MPM_MOTOR: return it.w[0] * Clamp01( c.mpmMotor[it.arg] );
			case R_MRL_MOTOR: return it.w[0] * Clamp01( c.mrlMotor[it.arg / 2][it.arg % 2] );
			case R_PL_MOTOR: return it.w[0] * Clamp01( c.plMotors[(it.arg / 2) - 1][it.arg % 2] );
			case R_FLOOD:
			{
				int n = 0, on = 0;
				for (int i = 0; i < 10; i++)
				{
					if ((it.arg & (1 << i)) == 0) continue;
					n++;
					if (c.flood[i]) on++;
				}
				return (n > 0) ? (it.w[0] * on / n) : 0.0;
			}
			case R_FLOOD_DOCK: return it.w[0] * (c.flood[8] ? 1.0 : (c.flood[7] ? 0.5 : 0.0));
		}
		return 0.0;
	}
}


#endif// _EPSITEMS_H_
