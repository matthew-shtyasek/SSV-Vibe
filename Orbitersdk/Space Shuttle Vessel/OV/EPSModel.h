/****************************************************************************
  This file is part of Space Shuttle Vessel

  Electrical power system (EPS): the network of the DC buses with the three fuel cells, the loads, the protection devices, the inverters
  and the sensors of the AC buses (no Orbiter calls, so it can be tested alone)

  Data of the Shuttle Flight Operations Manual, JSC-12770 Vol. 2 (Electrical Power Systems, 1984; "JSC" below), see EPS_PARAMS.md:
  - each fuel cell feeds a main bus (MNA, MNB, MNC); the buses can be tied; the fuel cells are dioded, so they share the load by their own
    voltage-current curves; the essential buses (ESS1BC, ESS2CA, ESS3AB) have each its fuel cell and the two other main buses as sources
  - the fuel cell: 36.5 V with no load, 27.5 to 32.5 V from 2 to 12 kW (curve of the figure 2-14), 7 kW continuous, 10 kW one hour,
    12 kW 15 minutes, the reactants are used in proportion to the current, the voltage falls between the purges (0.5 V = a purge is needed)
  - the buses: 24 V is the minimum for the equipment, MAIN BUS UNDERVOLTS at 26.4 V, SM ALERT at 27.0 V or less
  - the remote power controllers (RPC, 3 to 20 A) limit the current to 150% for 2 to 3 s and then trip, the fuses open on the overcurrent
  - nine inverters (one for each phase of the AC buses, 750 VA, 117 +3 -1 V, efficiency 76.5%); the AC bus sensor trips an inverter on
    overvoltage (123 to 127 V for 50 to 90 ms) or overload (14.5 A for 10 to 20 s, or 17.3 to 21.1 A for 4 to 6 s), and alarms the
    undervoltage (102 to 108 V for 6.5 to 8.5 s)
  Not published (estimates, marked [E]): the resistance of the cables and contactors, the power of every load, the behaviour of the
  electronics at low voltage, the no-load power of the inverters, the voltage at which an inverter drops out. Every value that has a
  range in the manual is a tolerance of the vehicle, taken inside the range from the seed; the others are given a spread.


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
#ifndef _EPSMODEL_H_
#define _EPSMODEL_H_


#include <cmath>
#include <cstdint>
#include "Dispersion.h"


namespace epsmodel
{
	// ---- fuel cell: U(I) = OCV + offset - degradation - TAFEL * ln(1 + I / I0) - R * I, fitted to the figure 2-14 of JSC (max error 0.08 V)
	inline constexpr double FC_OCV = 36.5;// [V] no load
	inline constexpr double FC_TAFEL = 1.014;// [V]
	inline constexpr double FC_I0 = 0.9;// [A]
	inline constexpr double FC_R = 0.00382;// [ohm] internal
	inline constexpr double FC_MAX_CURRENT = 800.0;// [A] [E] the cell collapses above (the curve of JSC ends at 750 A)
	inline constexpr double FC_START_TIME = 1500.0;// [s] "maximum time to obtain full capability: 25 minutes" (JSC 2.4.8): a cell that the scenarios leave running has run this long
	inline constexpr double FC_NOMINAL_MAX_I = 350.0;// [A] about 10 kW: the dual gas regulator can freeze above (JSC 2.4.5)
	inline constexpr double FC_O2_PER_AMP = 0.0216;// [lb/hr/A] from the table of JSC 2.4.2 (7 kW: 5.026 lb/hr at 234 A)
	inline constexpr double FC_H2_PER_AMP = 0.00272;// [lb/hr/A] (7 kW: 0.6335 lb/hr)
	inline constexpr double FC_DEG_PER_AH = 0.00096;// [V/Ah] [E] 1.2 V in 8 hours of the load of STS-1 (JSC 2.3.3: 29.71 V to 28.5 V)
	inline constexpr double FC_DEG_MAX = 3.0;// [V]
	inline constexpr int FC_FAULT_NONE = 0;
	inline constexpr int FC_FAULT_H2PUMP = 1;// the H2 pump/water separator failed: the cell floods, "it has to be shut down in 7 minutes" (JSC 2.4.10; STS-2)
	inline constexpr int FC_FAULT_COOLANT = 2;// the coolant pump failed: "the cell exceeds its design temperature in 6 minutes" (JSC 2.4.10)
	inline constexpr double FC_H2PUMP_DEAD_TIME = 420.0;// [s]
	inline constexpr double FC_COOLANT_DEAD_TIME = 360.0;// [s]
	inline constexpr double FC_AMBIENT_F = 70.0;// [F] [E] a cell that is not running reads this
	inline constexpr double FC_STACK_F = 204.0;// [F] stack out temperature of a running cell (the displays of JSC: +202 to +206)
	// a stopped cell: "the stack out temperature drops off rapidly for the first 30 minutes and then at a slower rate; the cell cools to ambient over several hours" (JSC-12770 2.6): two time constants [E]
	inline constexpr double FC_COOL_TAU_FAST = 1200.0;// [s] [E]
	inline constexpr double FC_COOL_TAU_SLOW = 7200.0;// [s] [E]
	inline constexpr double FC_COOL_FAST_SHARE = 0.5;// [E]
	inline constexpr double FC_STACK_TAU = 580.0;// [s] [E] the stack against the heat that it makes under load (the loop holds the set point); the approach to the set point after the startup heaters
	inline constexpr double FC_READY_STACK_F = 187.0;// [F] READY FOR LOAD: stack out above this and the 30 s timer done (JSC 2.4.8)
	inline constexpr double FC_READY_TIMER = 30.0;// [s]
	// the start: "apply 6 kW internal load to the cell; heat up from 40 F to 187 F in 15 minutes" (JSC-12770 2.4.12): the startup heaters heat the stack at a constant power until the heater turns
	// off (183 F at the coolant exit, the stack at 187 F, 2.4.9), then the cell goes on to the set point of the loop by itself
	inline constexpr double FC_COLD_F = 40.0;// [F]
	inline constexpr double FC_HEATER_OFF_F = FC_READY_STACK_F;// [F]
	inline constexpr double FC_WARM_RATE = (FC_HEATER_OFF_F - FC_COLD_F) / 900.0;// [F/s]
	inline constexpr double FC_WARM_TAU = 300.0;// [s] [E] from the end of the heating to the set point (the displays of JSC show 202 to 206 F when the cell runs)
	inline constexpr double FC_START_INTERNAL_W = 6000.0;// [W] the internal load of the start (startup heaters, pumps), taken from the cell while the heaters work
	// the resistance of the cell grows when the stack is cold: the conduction of the KOH electrolyte (the activation energy of about 12 kJ/mol over the gas constant) [E]; "a cell that runs hotter than the
	// others carries more of the load" (JSC-12770 2.6); at the set point the resistance is FC_R
	inline constexpr double FC_ION_EA_K = 1450.0;// [K] [E]
	inline constexpr double FC_EXIT_F = 150.0;// [F] coolant exit of a warm cell (displays of JSC)
	inline constexpr double FC_COOLANT_IN_F = 73.0;// [F] coolant inlet (displays of JSC)
	inline constexpr double FC_COOLANT_P = 61.0;// [psid] coolant pump (displays of JSC)
	inline constexpr double FC_COOLANT_HEAT_F = 60.0;// [F] [E] the stack heats up by this much in the dead time of a lost coolant pump
	inline constexpr double FC_PURGE_ALERT = 0.5;// [V] a purge is needed when the voltage is this much below the predicted

	// ---- the heat of a fuel cell (physics): what is not electricity is heat, Q = I (N Vtn - V); the stack has a heat capacity and a coolant loop of a given conductance. The numbers that the manual gives
	// are kept (the stack holds 204 F, a lost coolant pump heats it by 60 F in 6 minutes, 187 F after the warm-up); the heat capacity and the conductance come from them, not from a timer
	inline constexpr int FC_SERIES_CELLS = 32;// [E] cells of a substack in series (36.5 V with no load over 32 cells: 1.14 V a cell)
	inline constexpr double FC_CELL_TN_V = 1.48;// [V] thermoneutral voltage of a hydrogen and oxygen cell (higher heating value of hydrogen)
	inline constexpr double FC_REF_AMPS = 234.0, FC_REF_VOLTS = 29.9;// 7 kW of the table of JSC 2.4.2
	inline constexpr double FC_REF_HEAT_W = FC_REF_AMPS * ((FC_SERIES_CELLS * FC_CELL_TN_V) - FC_REF_VOLTS);// [W] heat of a cell at 7 kW
	inline constexpr double F_PER_K = 1.8;
	inline constexpr double FC_HEAT_CAP = FC_REF_HEAT_W * FC_COOLANT_DEAD_TIME / (FC_COOLANT_HEAT_F / F_PER_K);// [J/K] a lost coolant pump heats the stack by 60 F in 6 minutes at that heat (JSC 2.4.10)
	inline constexpr double FC_HX_CONDUCTANCE = FC_HEAT_CAP / FC_STACK_TAU;// [W/K] the coolant loop at full flow (the time constant of the warm-up of the stack)
	inline constexpr double FC_STACK_LIMIT_F = FC_STACK_F + FC_COOLANT_HEAT_F;// [F] the design temperature: "the cell exceeds its design temperature in 6 minutes" (JSC 2.4.10)
	// the dual gas regulator: the gas that flows through it (in proportion to the current) cools it by its expansion, the structure warms it; above the current of 350 A (10 kW) it ends below the freezing
	// point and freezes (JSC 2.4.5); the time constant is fitted to the 12 kW for 15 minutes of the manual
	inline constexpr double FC_REG_AMBIENT_F = 90.0;// [F] [E] temperature of the regulator with no flow
	inline constexpr double FC_REG_FREEZE_F = 32.0;// [F]
	inline constexpr double FC_REG_TAU = 600.0;// [s] [E]

	// ---- the heat of the conductors (physics): I^2 R heats a conductor of copper, which loses the heat to the air; the resistance grows with the temperature. The cross sections come from the
	// resistances of the model and the lengths; both are estimates [E] (the wiring is not published)
	inline constexpr double COPPER_RHO = 1.72e-8;// [ohm m] at 20 C
	inline constexpr double COPPER_ALPHA = 0.00393;// [1/K]
	inline constexpr double COPPER_DENSITY = 8960.0;// [kg/m^3]
	inline constexpr double COPPER_CP = 385.0;// [J/kg/K]
	inline constexpr double AMBIENT_C = 25.0;// [C] [E] the air of the bays; the resistances of the model are the ones of the cold cable at this temperature
	inline constexpr double CABLE_H = 8.0;// [W/m^2/K] [E] a cable in a bundle in a bay (convection and radiation to the structure)
	inline constexpr double CABLE_INSULATION_M = 0.003;// [m] [E] added to the diameter of the conductor
	inline constexpr double WIRE_SMOKE_C = 250.0;// [C] [E] the insulation (PTFE and polyimide) starts to give off the particles that the smoke detectors sense
	inline constexpr double WIRE_FIRE_C = 450.0;// [C] [E] the insulation burns
	inline constexpr double WIRE_OPEN_C = 800.0;// [C] [E] the conductor or the contact is burnt through: the circuit opens
	inline constexpr double WIRE_MAX_C = 1500.0;// [C] the iteration of the temperature does not look above
	inline constexpr double LEN_FC_MAIN = 10.0, LEN_ESS_FC = 8.0, LEN_TIE = 4.0;// [m] [E] of the cables

	// ---- the network
	enum Node {N_FC1 = 0, N_FC2, N_FC3, N_MNA, N_MNB, N_MNC, N_ESS1BC, N_ESS2CA, N_ESS3AB, N_PLPRI, NODE_COUNT};
	enum BranchId
	{
		BR_FC_MAIN = 0,// + fuel cell (0-2): the switch FC/MAIN BUS (contactor and cable), the fuel cell terminal to its main bus
		BR_TIE_AB = 3, BR_TIE_BC = 4, BR_TIE_CA = 5,// the contactors of the bus ties
		BR_ESS_FC = 6,// + fuel cell (0-2): the fuel cell to its essential bus (ESS BUS SOURCE FC)
		BR_ESS_MN = 9,// + 2 * essential bus + 0/1: the main buses to the essential bus through RPC and diodes (ESS1BC: MNB, MNC; ESS2CA: MNC, MNA; ESS3AB: MNA, MNB)
		BR_PL_FC3 = 15,// PRI PL source contactor from fuel cell 3 output node to the shared primary payload bus node (N_PLPRI)
		BR_PL_MNB = 16,// PRI PL source contactor from MN B to N_PLPRI
		BR_PL_MNC = 17,// PRI PL source contactor from MN C to N_PLPRI
		BRANCH_COUNT = 18
	};

	inline constexpr double R_FC_MAIN = 0.0013;// [ohm] [E] about 0.3 V of drop at 230 A (the difference between the fuel cell and the bus in the displays of JSC)
	inline constexpr double R_TIE = 0.0015;// [ohm] [E]
	inline constexpr double R_ESS_FC = 0.005;// [ohm] [E]
	inline constexpr double R_ESS_MN = 0.02;// [ohm] [E] RPC on resistance
	inline constexpr double VF_ESS_MN = 0.7;// [V] [E] diode
	inline constexpr double GMIN = 1.0e-4;// [S] leakage and monitoring of every bus (0.1 W at 30 V): a bus that nothing drives falls to zero, one that only diodes feed follows the highest source
	inline constexpr double J_REG = 1.0e-2;// [S] added to the diagonal of the Jacobian: a bus with no conductance does not jump in one step
	inline constexpr double DIODE_SOFT = 0.003;// [V] the diode turns on smoothly (softplus): the iteration needs a slope; the leakage of a bus that only diodes feed shows as an offset of about 15 mV

	inline constexpr int MAX_LOADS = 240;
	inline constexpr double PTC_SHIFT_START = 10.0;// [S] shift of the diagonal at the start of the pseudo-transient iteration (the capacitance of the buses over the time step)
	inline constexpr double PTC_SHIFT_MIN = 1.0e-9;// [S] smallest shift: the iteration ends as Newton's
	inline constexpr int PTC_ITERATIONS = 400;// steps of the pseudo-transient iteration at most
	inline constexpr double CONVERGED_NORM = 0.02;// [A] residual of the node currents that counts as a solution
	inline constexpr int MAX_SUBSTEPS = 40;// events inside one step: the rest of the step is taken in one piece after them
	inline constexpr double MIN_SUBSTEP = 1.0e-6;// [s]
	inline constexpr int INVERTER_COUNT = 9;// inverter = 3 * bus + phase
	inline constexpr int AC_BUS_COUNT = 3;

	// limits of the manual (JSC 3.3.1.1 and 3.5.1)
	inline constexpr double BUS_MIN_V = 24.0;// minimum voltage of the equipment
	inline constexpr double BUS_UNDERVOLT_CW = 26.4;
	inline constexpr double BUS_SM_ALERT = 27.0;
	inline constexpr double ESS_SM_ALERT = 25.0;
	inline constexpr double CNTL_SM_ALERT = 24.5;// [V] SM ALERT below 24.5 V on a control bus (JSC-12770 Vol. 2 3.3.1.3)
	inline constexpr double CNTL_AMPS = 5.0;// [A] control bus current rating (JSC 3.5.1)
	inline constexpr double CNTL_R = 0.02, CNTL_VF = 0.7;// [ohm], [V] [E] control bus RPC / diode feed resistance and diode drop
	inline constexpr double CNTL_DEFAULT_W = 15.0;// [W] [E] D&C switch/relay logic per control bus (control buses supply no operational system loads, JSC 3.3.1.3)
	// payload interface protection and feeders (JSC-12770 Vol. 2 3.3.4: PRI PL 7 kW cont / 12 kW peak from FC 3, 5/8 kW from MN B or C;
	// AFT PL 1.5 kW / 2 kW peak and >= 24 V; peak trip times are estimates [E] because the text gives no peak duration)
	inline constexpr double PRI_FC3_I = 260.0, PRI_FC3_TAU = 25.0;// [A], [s] 7 kW does not trip; sustained 12 kW (~428 A) trips in ~14 s [E]
	inline constexpr double PRI_MN_I = 185.0, PRI_MN_TAU = 20.0;// [A], [s] 5 kW does not trip; sustained 8 kW (~285 A) trips in ~15 s [E]
	inline constexpr double AFT_PL_I = 58.0, AFT_PL_TAU = 5.0;// [A], [s] pickup 63.8 A: 1.5 kW at 24 V (62.5 A) never trips; 2 kW at 28 V (~71 A) trips in ~20 s [E]
	inline constexpr double R_PAYLOAD_PRI_FC3 = 0.004, R_PAYLOAD_PRI_MN = 0.004, R_PAYLOAD_AFT = 0.01, R_PAYLOAD_CABIN = 0.01;// [ohm] [E] contactor and feeder resistance
	// GSE ground power through the T-0 umbilical (JSC-12770 Vol. 2 3.3.5): Thevenin ground converter with diode isolation to each main bus
	inline constexpr double GSE_VOLT = 32.5;// [V] [E] ground converter open-circuit voltage behind the umbilical contactor/diode
	inline constexpr double GSE_R = 0.004, GSE_VF = 0.6;// [ohm], [V] [E] combined converter/feeder resistance and isolation diode drop

	enum PlBus {PL_PRI = 0, PL_AFT_B, PL_AFT_C, PL_AUX, PL_CABIN, PL_BUS_COUNT};

	// protection: above the pick-up the heat of the device grows with (I / rated)^2 - PICKUP^2 and the device trips at 1; the RPC trips in 2.5 s at 150%
	inline constexpr double PICKUP = 1.1;// [E] a device never trips below 110% of its rating
	inline constexpr double RPC_LIMIT = 1.5;
	inline constexpr double RPC_TRIP_TIME = 2.5;// [s] 2 to 3 s (JSC 3.5.3)
	inline constexpr double RPC_TAU = RPC_TRIP_TIME * (RPC_LIMIT * RPC_LIMIT - PICKUP * PICKUP);// [s]
	inline constexpr double FUSE_TAU = 6.0;// [s] [E] a fuse opens in 2.2 s at 200%
	inline constexpr double V_MAX = 45.0;// [V] no source gives more: the iteration does not look above (a constant power load on a dead bus has a false root at high voltage)
	inline constexpr double PROTECTOR_COOL = 0.05;// [1/s] [E] the heat of the device goes away when the current is below the rating

	// feeders and starting currents [E]
	inline constexpr double PROTECT_MARGIN = 1.4;// the protection device of a load is the next standard size above this multiple of its design current
	inline constexpr double PROTECT_SIZES[] = {1.0, 2.0, 3.0, 5.0, 7.5, 10.0, 15.0, 20.0, 25.0, 35.0, 50.0, 75.0, 100.0, 150.0};// [A] (fuses of 1, 2, 3, 7.5, 50 A and the breakers of the IOA analyses)
	inline constexpr double MOTOR_INRUSH_K = 4.0;// the starting current of a motor over its steady one
	inline constexpr double MOTOR_INRUSH_TAU = 0.3;// [s]
	inline constexpr double FEED_DROP_V = 1.4;// [V] drop of the cable, connectors and contacts of the feeder of a load at its design current (the line losses of the orbiter are 5 percent of the energy of the loads: Spacelab 1, NTRS 19760025144, 193 of 3527 kWh)
	inline constexpr double FEED_DESIGN_V = 28.0;// [V]
	inline constexpr double INRUSH_SUBSTEP = 0.05;// [s] while a starting current decays the step of the solution is not longer
	inline constexpr double INRUSH_END = 5.0;// the starting current counts until this many time constants

	// electronics at low voltage [E]
	inline constexpr double LOAD_HOLD = 0.05;// [s] the capacitors keep the load for this time below the minimum voltage
	inline constexpr double LOAD_HOLD_RECOVERY = 0.25;// the time under the minimum voltage is paid back at this rate when the voltage is good: the capacitors charge slower than they discharge, so a voltage that is under the minimum at every other step still drops the load [E]
	inline constexpr double LOAD_RESTART_DELAY = 1.0;// [s] the load comes back after this time above the restart voltage
	inline constexpr double LOAD_RESTART_MARGIN = 1.5;// [V] above the minimum voltage

	/**
	 * The supply of the electronics from a main bus, as a consumer with two supplies sees it (an MDM is powered by two main buses, each GPC by three, COM 2.6): the supply is lost
	 * when the voltage of the bus stays under BUS_MIN_V for LOAD_HOLD, and is back after LOAD_RESTART_DELAY above BUS_MIN_V + LOAD_RESTART_MARGIN.
	 */
	struct SupplyState
	{
		bool lost = false;
		double underTime = 0.0, restartTime = 0.0;// [s]
	};

	inline void SupplyStep( SupplyState& st, double volt, double dt )
	{
		if (!st.lost)
		{
			if (volt < BUS_MIN_V)
			{
				st.underTime += dt;
				if (st.underTime >= LOAD_HOLD)
				{
					st.lost = true;
					st.restartTime = 0.0;
				}
			}
			else st.underTime = fmax( 0.0, st.underTime - (LOAD_HOLD_RECOVERY * dt) );
		}
		else if (volt >= (BUS_MIN_V + LOAD_RESTART_MARGIN))
		{
			st.restartTime += dt;
			if (st.restartTime >= LOAD_RESTART_DELAY)
			{
				st.lost = false;
				st.underTime = 0.0;
			}
		}
		else st.restartTime = 0.0;
	}

	// inverters
	inline constexpr double INV_VOUT = 118.0;// [V] 117 +3 -1: the middle of the range
	inline constexpr double INV_EFF = 0.8803;// share of the output power that comes back as input power: the loss is NO_LOAD + (1 / EFF - 1) * P; with INV_NO_LOAD it gives 76.4% at the full load (JSC: 76.5%)
	inline constexpr double INV_VA = 750.0;
	inline constexpr double INV_NO_LOAD = 117.0;// [W] from the curve of the design (figure 2.1-2 of NTRS 19760025144: 54% at 200 W, 82% from 1400 W)
	inline constexpr double INV_REG_MIN = 24.0;// [V] [E] regulation of the output holds above this input voltage; below, the output falls with it
	inline constexpr double INV_DROP_V = 18.0;// [V] [E] the inverter drops out below this input voltage
	inline constexpr double INV_AMPS_CONT = 6.41;// [A] 100% (JSC 3.3.2.1); 9.62 A 150% 30 minutes; 12.8 A 200% 2 minutes
	// AC cables behind the inverters (phase buses AC1..AC3, motor control assemblies and harnesses to the AC equipment) [E]: calibrated to the remaining ~0.9 percentage points of the 5.46% total orbiter line losses of Spacelab 1 (NTRS 19760025144 table 4.1-I: 192.5 kWh of 3526.8 kWh at the load bus at 21.2 kW orbiter+payload load, whereas the DC feeders and branches account for ~4.6% at that load and ~3.55% at ~12.5 kW orbiter-only load); at the rated continuous phase current 6.41 A (750 VA) the AC cable drop is 7.7 V (~110 V at a full-load 115 V AC appliance, ~2.6 V drop at the typical 2.2 A orbital phase current)
	inline constexpr double AC_FEED_R = 1.2;// [ohm] [E] nominal resistance of the AC distribution harness per phase
	inline constexpr double AC_OVER_V = 125.0, AC_OVER_V_SPREAD = 2.0;// [V] 123 to 127
	inline constexpr double AC_OVER_T = 0.070, AC_OVER_T_SPREAD = 0.020;// [s] 50 to 90 ms
	inline constexpr double AC_UNDER_V = 105.0, AC_UNDER_V_SPREAD = 3.0;// [V] 102 to 108
	inline constexpr double AC_UNDER_T = 7.5, AC_UNDER_T_SPREAD = 1.0;// [s] 6.5 to 8.5
	inline constexpr double AC_OVL1_I = 14.5;// [A]
	inline constexpr double AC_OVL1_T = 15.0, AC_OVL1_T_SPREAD = 5.0;// [s] 10 to 20
	inline constexpr double AC_OVL2_I = 19.2, AC_OVL2_I_SPREAD = 1.9;// [A] 17.3 to 21.1
	inline constexpr double AC_OVL2_T = 5.0, AC_OVL2_T_SPREAD = 1.0;// [s] 4 to 6

	// dispersions (1 sigma): where JSC gives a range, the value is taken around its middle with the half of the range at 3 sigma (the SPREAD constants above),
	// the others are estimates [E]
	inline constexpr double SIGMA_FC_V = 0.17;// [V] fuel cell to fuel cell variation 0.5 V (JSC 2.3.3)
	inline constexpr double SIGMA_FC_DEG = 0.15;// relative
	inline constexpr double SIGMA_R = 0.10;// relative; cables and contactors [E]
	inline constexpr double SIGMA_LOAD = 0.03;// relative; power of each load [E]
	inline constexpr double SIGMA_TAU = 0.06;// relative; the time of the protection devices (2 to 3 s for the RPC: 0.17 s of 2.5 s)
	inline constexpr double SIGMA_VMIN = 0.3;// [V] voltage where the electronics drop out [E]
	inline constexpr double SIGMA_INV_V = 2.0 / 3.0;// [V] 117 +3 -1 around 118
	inline constexpr double SIGMA_INV_EFF = 0.01;// relative [E]
	inline constexpr double SIGMA_INV_NOLOAD = 0.2;// relative [E]
	enum FcParam {TOL_FC_V = 0, TOL_FC_DEG};
	enum InvParam {TOL_INV_V = 0, TOL_INV_EFF, TOL_INV_NOLOAD, TOL_INV_R};
	enum AcParam {TOL_AC_OVER_V = 0, TOL_AC_OVER_T, TOL_AC_UNDER_V, TOL_AC_UNDER_T, TOL_AC_OVL1_T, TOL_AC_OVL2_I, TOL_AC_OVL2_T};
	enum LoadParam {TOL_LOAD_POWER = 0, TOL_LOAD_TAU, TOL_LOAD_VMIN};

	enum AcSensorMode {AC_AUTO_TRIP = 0, AC_MONITOR, AC_OFF};

	struct FuelCell
	{
		bool on;// started and running
		double runTime;// [s] since the start
		double offset;// [V] tolerance of the stack
		double degRate;// [V/Ah] degradation with the use since the last purge
		double ampHours;// [Ah] since the last purge
		double current;// [A] result of the last step
		double voltage;// [V] at the terminals, result of the last step
		double o2Used, h2Used, waterMade;// [lb]
		int fault;// FC_FAULT_*
		double faultTime;// [s] since the failure (the cell was running)
		double startT = FC_AMBIENT_F;// [F] stack out temperature at the start of the cell (a cell that was stopped a little ago is still warm)
		double offT = FC_AMBIENT_F;// [F] stack out temperature at the stop
		double offTime = 0.0;// [s] since the stop
		double overheatF = 0.0;// [F] the stack is this much above the set point of the coolant loop (the heat that the loop cannot take away)
		double regT = FC_REG_AMBIENT_F;// [F] temperature of the dual gas regulator
		bool coolantFlow = true;// the coolant pump turns (it needs two phases of its AC bus): without it the whole waste heat stays in the stack
	};

	inline double Degradation( const FuelCell& fc )
	{
		const double d = fc.degRate * fc.ampHours;
		return (d > FC_DEG_MAX) ? FC_DEG_MAX : d;
	}

	/** Stack out temperature [F]: first order warm-up of a running cell; a lost coolant pump heats it linearly in the dead time. */
	inline double FcStackTemp( const FuelCell& fc )
	{
		if (!fc.on)
		{
			const double decay = (FC_COOL_FAST_SHARE * exp( -fc.offTime / FC_COOL_TAU_FAST )) + ((1.0 - FC_COOL_FAST_SHARE) * exp( -fc.offTime / FC_COOL_TAU_SLOW ));
			return FC_AMBIENT_F + ((fc.offT - FC_AMBIENT_F) * decay);
		}
		// the startup heaters heat at a constant power until the stack is at the temperature of the end of the heating, then the first order approach to the set point
		double t;
		if (fc.startT >= FC_HEATER_OFF_F) t = FC_STACK_F - ((FC_STACK_F - fc.startT) * exp( -fc.runTime / FC_WARM_TAU ));
		else
		{
			const double heatTime = (FC_HEATER_OFF_F - fc.startT) / FC_WARM_RATE;
			if (fc.runTime < heatTime) t = fc.startT + (FC_WARM_RATE * fc.runTime);
			else t = FC_STACK_F - ((FC_STACK_F - FC_HEATER_OFF_F) * exp( -(fc.runTime - heatTime) / FC_WARM_TAU ));
		}
		t += fc.overheatF;
		if (fc.fault == FC_FAULT_COOLANT) t += FC_COOLANT_HEAT_F * (fc.faultTime / FC_COOLANT_DEAD_TIME);
		return t;
	}

	/** Starts a cell: the warm-up begins from the temperature that the stack has now. */
	inline void FcStart( FuelCell& fc )
	{
		fc.startT = FcStackTemp( fc );
		fc.overheatF = 0.0;
		fc.on = true;
		fc.runTime = 0.0;
	}

	/** Stops a cell: it cools down from the temperature that the stack has now. */
	inline void FcStop( FuelCell& fc )
	{
		fc.offT = FcStackTemp( fc );
		fc.overheatF = 0.0;
		fc.offTime = 0.0;
		fc.on = false;
		fc.runTime = 0.0;
	}

	/** The READY FOR LOAD talkback: the timer of 30 s done and the stack out temperature above 187 F. */
	inline bool FcReady( const FuelCell& fc )
	{
		return fc.on && (fc.runTime >= FC_READY_TIMER) && (FcStackTemp( fc ) >= FC_READY_STACK_F);
	}

	/** The startup heaters of a running cell work (the stack is not at the end of the heating): they take FC_START_INTERNAL_W from the cell. */
	inline bool FcStartupHeaterOn( const FuelCell& fc )
	{
		return fc.on && (fc.startT < FC_HEATER_OFF_F) && (fc.runTime < ((FC_HEATER_OFF_F - fc.startT) / FC_WARM_RATE));
	}

	/** Internal resistance of the cell at the temperature of its stack [ohm]: FC_R at the set point, more when the stack is cold. */
	inline double FcResistance( const FuelCell& fc )
	{
		const double tk = ((FcStackTemp( fc ) - 32.0) / F_PER_K) + 273.15;
		const double ref = ((FC_STACK_F - 32.0) / F_PER_K) + 273.15;
		return FC_R * exp( FC_ION_EA_K * ((1.0 / tk) - (1.0 / ref)) );
	}

	/** Voltage at the terminals for a current [V]. */
	inline double FcVoltage( const FuelCell& fc, double i )
	{
		return FC_OCV + fc.offset - Degradation( fc ) - (FC_TAFEL * log( 1.0 + (i / FC_I0) )) - (FcResistance( fc ) * i);
	}

	/** Largest current the cell gives now [A]. */
	inline double FcCap( const FuelCell& fc )
	{
		double cap = FC_MAX_CURRENT;
		if (fc.fault == FC_FAULT_H2PUMP)
		{
			// flooding: the cell gives less and less (the others take the load), nothing at the end of its time
			const double left = 1.0 - (fc.faultTime / FC_H2PUMP_DEAD_TIME);
			cap *= (left > 0.0) ? left : 0.0;
		}
		return cap;
	}

	/** Current that the cell gives at a terminal voltage (the diode: never negative). */
	inline double FcCurrent( const FuelCell& fc, double v )
	{
		if (!fc.on) return 0.0;
		if (v >= FcVoltage( fc, 0.0 )) return 0.0;
		const double cap = FcCap( fc );
		if (FcVoltage( fc, cap ) >= v) return cap;
		double lo = 0.0, hi = cap;
		for (int k = 0; k < 48; k++)
		{
			const double mid = 0.5 * (lo + hi);
			if (FcVoltage( fc, mid ) > v) lo = mid; else hi = mid;
		}
		return 0.5 * (lo + hi);
	}

	/** Slope of the current of the cell against the terminal voltage [S] (for the iteration: the slope at no load is kept where the diode blocks). */
	inline double FcSlope( const FuelCell& fc, double v )
	{
		if (!fc.on) return 0.0;
		const double i = FcCurrent( fc, v );
		if (i >= FcCap( fc )) return 0.0;
		return 1.0 / ((FC_TAFEL / (i + FC_I0)) + FcResistance( fc ));
	}

	/** Power of a cell at a current [W]. */
	inline double FcPower( const FuelCell& fc, double i )
	{
		return FcVoltage( fc, i ) * i;
	}

	/** Heat that a cell makes at a current [W]: the energy of the reaction that does not come out as electricity. */
	inline double FcWasteHeat( const FuelCell& fc, double i )
	{
		return i * ((FC_SERIES_CELLS * FC_CELL_TN_V) - FcVoltage( fc, i ));
	}

	/** Temperature [F] that the stack ends at with a current: the coolant loop holds the set point while it can take the heat away, above that the stack follows the heat that it cannot. */
	inline double FcStackSteadyTemp( const FuelCell& fc, double i )
	{
		const double t = FC_COOLANT_IN_F + (F_PER_K * FcWasteHeat( fc, i ) / FC_HX_CONDUCTANCE);
		return (t > FC_STACK_F) ? t : FC_STACK_F;
	}

	/** Temperature [F] that the dual gas regulator ends at with a current: the freezing point at the current of 10 kW, no flow: the temperature of its surroundings. */
	inline double FcRegulatorSteadyTemp( double i )
	{
		return FC_REG_AMBIENT_F - ((FC_REG_AMBIENT_F - FC_REG_FREEZE_F) * (i / FC_NOMINAL_MAX_I));
	}

	/** The voltage is this much below the one of a cell just purged: a purge is needed (the measure of JSC 2.3.3). */
	inline bool FcNeedsPurge( const FuelCell& fc )
	{
		return Degradation( fc ) >= FC_PURGE_ALERT;
	}

	struct Branch
	{
		int a, b;// from, to
		double r;// nominal [ohm]
		double tol;// factor of the resistance (tolerance and wear)
		bool closed;
		bool diode;// the current goes only from a to b, above vf
		double vf;
		double current;// result of the last step, from a to b [A]
		bool thermal = false;// a cable that heats (not the device with a given resistance, like the RPC)
		double tempC = AMBIENT_C;// [C] of the conductor
		double rTemp = 1.0;// factor of the resistance for the temperature
		double heatCap = 1.0;// [J/K]
		double cooling = 1.0;// [W/K]
		bool smoke = false, fire = false, burnt = false;
	};

	/** The cross section of a copper conductor of this resistance and length [m], its heat capacity and its cooling by the air (length 0: a device of a given resistance, nothing heats). */
	inline void CableSetup( Branch& b, double len )
	{
		b.thermal = (len > 0.0);
		if (!b.thermal) return;
		const double area = COPPER_RHO * len / b.r;// [m^2]
		const double diameter = 2.0 * sqrt( area / 3.14159265358979 );
		b.heatCap = COPPER_DENSITY * area * len * COPPER_CP;
		b.cooling = CABLE_H * 3.14159265358979 * (diameter + CABLE_INSULATION_M) * len;
	}

	/**
	 * The conductor of a branch for a step: C dT/dt = I^2 R0 (1 + a (T - ambient)) - G (T - ambient) is linear in T, so it has an exact solution for a current that is constant in the step (it grows
	 * without bound if the heat of the current outruns the cooling: the runaway). The insulation smokes, burns, and the circuit opens when the conductor burns through.
	 */
	inline void CableStep( Branch& b, double dt )
	{
		if (!b.thermal) return;
		const double i2 = b.closed ? (b.current * b.current) : 0.0;
		const double r0 = b.r * b.tol;
		const double a = b.cooling - (i2 * r0 * COPPER_ALPHA);// [W/K] net cooling
		const double heat = i2 * r0;// [W] at the ambient temperature
		double theta = b.tempC - AMBIENT_C;// [K]
		if (fabs( a ) < 1.0e-9) theta += heat * dt / b.heatCap;
		else
		{
			const double thetaInf = heat / a;
			theta = thetaInf + ((theta - thetaInf) * exp( -a * dt / b.heatCap ));
		}
		const double t = AMBIENT_C + theta;
		b.tempC = (t > WIRE_MAX_C) ? WIRE_MAX_C : ((t < AMBIENT_C) ? AMBIENT_C : t);
		b.rTemp = 1.0 + (COPPER_ALPHA * (b.tempC - AMBIENT_C));
		b.smoke = b.smoke || (b.tempC >= WIRE_SMOKE_C);
		b.fire = b.fire || (b.tempC >= WIRE_FIRE_C);
		if (b.tempC >= WIRE_OPEN_C)
		{
			b.burnt = true;
			b.closed = false;
		}
	}

	struct Load
	{
		bool used;
		int node;
		double power;// [W] nominal
		double tolPower;// factor
		double vMin;// [V] below it the load is resistive (brownout), and drops out after the hold time
		double tolVMin;// [V]
		bool on;// switch or circuit breaker closed
		bool dropped;// the electronics dropped out for low voltage
		double underTime, restartTime;// [s]
		double rated;// [A] the protection device; 0 = none
		double tau, tolTau;// [s]
		double heat;// [0, 1] of the protection device
		bool tripped;
		double shortR;// [ohm] fault: the load has a short (0 = no)
		double current;// [A] result of the last step
		double rFeed;// [ohm] feeder of the load (0 = the load sits on the bus)
		double inrushK, inrushTau;// the current at the start of a load is this multiple of the steady one and decays with this time constant [s] (1 = none)
		double onTime;// [s] since the load was switched on
		bool wasOn;
	};

	struct Inverter
	{
		int bus, phase;
		int load;// index of the load of its DC input
		bool pwrOn;// INV PWR
		bool acOn;// INV/AC BUS: the output is connected to the phase bus
		bool latched;// tripped out by the sensor of the AC bus
		double vSet;// [V]
		double eff;
		double noLoad;// [W]
		double loadVA, pf;// of the phase bus
		double vOut;// [V] at the inverter output / AC bus
		double vLoad;// [V] at the AC load terminals after the AC harness drop
		double iOut;// [A]
		double rAc;// [ohm] [E] resistance of the AC phase harness behind the inverter
		double pCableLoss;// [W] I^2 R dissipated in the AC phase harness
		double overAcc, underAcc, ovl1Acc, ovl2Acc;// [s] of the sensor
	};

	struct AcBus
	{
		int mode;// AC_AUTO_TRIP, AC_MONITOR, AC_OFF
		double overV, overT, underV, underT, ovl1I, ovl1T, ovl2I, ovl2T;
		bool voltageAlarm, overloadAlarm;
	};

		/** Passive branch feed of an auxiliary interface outside the main 9-node Newton matrix (computed algebraically from the main bus voltages). */
	struct AuxFeed
	{
		double r, vf;
		bool diode, closed, tripped;
		double current, heat, iLimit, iTau;
	};

	inline double AuxCurrent( const AuxFeed& b, double va, double vb )
	{
		if (!b.closed || b.tripped) return 0.0;
		if (!b.diode) return (va - vb) / b.r;
		const double d = va - vb - b.vf;
		const double x = d / DIODE_SOFT;
		return (x > 30.0) ? (d / b.r) : (DIODE_SOFT / b.r * log1p( exp( x ) ));
	}

class Eps
	{
	public:
		FuelCell fc[3];
		Branch br[BRANCH_COUNT];
		Load load[MAX_LOADS];
		Inverter inv[INVERTER_COUNT];
		AcBus ac[AC_BUS_COUNT];
		double volt[NODE_COUNT];// [V] result of the last step
		bool converged;

		// inputs and state of the auxiliary interfaces (modelled outside the 9-node Newton matrix or by interface loads on the main buses)
		bool gseOn = false;// ground support power on and connected through the T-0 umbilical
		double gseV = GSE_VOLT;
		bool cntlEnabled = true;
		bool r15ControlCb[3] = {true, true, true};// R15 breakers CONTROL BUS AB / BC / CA
		bool cntlReset[3] = {false, false, false};// CONTROL BUS PWR MN A, B, C held at RESET
		double cntlLoadW[9];// [W] load of each control bus (15 W default [E]); tests can raise one to overload its RPC feeds
		bool plControl = true;
		bool plPriMnb = false, plPriFc3 = false, plPriMnc = false;
		// momentary R1 switch commands for one step (edge from switch position 2 ON / position 0 OFF; switch springs back to center 1)
		bool plPriOnCmd[3] = {false, false, false};// index 0 = FC 3, 1 = MN B, 2 = MN C (same order as plPriLi and BR_PL_*)
		bool plPriOffCmd[3] = {false, false, false};
		// latched power contactor positions (independent per source, USA005437 Rev A 4.6.1.6: contactors hold after switch release)
		bool priClosed[3] = {false, false, false};
		bool plAftMnb = false, plAftMnc = false;
		bool plAux = false;
		int plCabin = -1;// PAYLOAD CABIN: -1 OFF, 0 MN A, 1 MN B
		double plLoadW[PL_BUS_COUNT];// [W] consumer demand on PRI PL, AFT B, AFT C, AUX, CABIN PL (0 by default: no payload profile invented)
		bool srbBusConnected = false, etIfConnected = false;

		Eps()
		{
			for (int k = 0; k < 3; k++)
			{
				FuelCell& f = fc[k];
				f.on = false;
				f.runTime = 0.0;
				f.startT = f.offT = FC_AMBIENT_F;
				f.offTime = 0.0;
				f.offset = 0.0;
				f.degRate = FC_DEG_PER_AH;
				f.ampHours = 0.0;
				f.current = 0.0;
				f.voltage = 0.0;
				f.o2Used = f.h2Used = f.waterMade = 0.0;
				f.fault = FC_FAULT_NONE;
				f.faultTime = 0.0;
				f.overheatF = 0.0;
				f.regT = FC_REG_AMBIENT_F;
			}
			for (int k = 0; k < BRANCH_COUNT; k++)
			{
				br[k].tol = 1.0;
				br[k].closed = false;
				br[k].diode = false;
				br[k].vf = 0.0;
				br[k].current = 0.0;
				br[k].tempC = AMBIENT_C;
				br[k].rTemp = 1.0;
				br[k].smoke = br[k].fire = br[k].burnt = false;
			}
			for (int k = 0; k < 3; k++)
			{
				SetBranch( BR_FC_MAIN + k, N_FC1 + k, N_MNA + k, R_FC_MAIN, false, 0.0 );
				SetBranch( BR_ESS_FC + k, N_FC1 + k, N_ESS1BC + k, R_ESS_FC, true, 0.0 );
			}
			SetBranch( BR_TIE_AB, N_MNA, N_MNB, R_TIE, false, 0.0 );
			SetBranch( BR_TIE_BC, N_MNB, N_MNC, R_TIE, false, 0.0 );
			SetBranch( BR_TIE_CA, N_MNC, N_MNA, R_TIE, false, 0.0 );
			// PRI PL contactors: three independent contactors feeding the shared primary payload bus node N_PLPRI. Several contactors
			// may be closed together (parallel sources; back-door bus tie MN B <-> MN C through PRI PL is possible, USA005437 4.6.1.6).
			SetBranch( BR_PL_FC3, N_FC3, N_PLPRI, R_PAYLOAD_PRI_FC3, false, 0.0 );
			SetBranch( BR_PL_MNB, N_MNB, N_PLPRI, R_PAYLOAD_PRI_MN, false, 0.0 );
			SetBranch( BR_PL_MNC, N_MNC, N_PLPRI, R_PAYLOAD_PRI_MN, false, 0.0 );
			// ESS1BC from MNB and MNC, ESS2CA from MNC and MNA, ESS3AB from MNA and MNB
			static const int SRC[3][2] = {{N_MNB, N_MNC}, {N_MNC, N_MNA}, {N_MNA, N_MNB}};
			for (int e = 0; e < 3; e++)
				for (int s = 0; s < 2; s++)
					SetBranch( BR_ESS_MN + (2 * e) + s, SRC[e][s], N_ESS1BC + e, R_ESS_MN, true, VF_ESS_MN );
			for (int k = 0; k < MAX_LOADS; k++) load[k].used = false;
			for (int k = 0; k < 3; k++) InitAuxFeed( gseBr[k], GSE_R, GSE_VF, true, 0.0 );
			for (int k = 0; k < 27; k++)
			{
				InitAuxFeed( cntlBr[k], CNTL_R, CNTL_VF, true, CNTL_AMPS );// 5 A control bus rating on each feed (JSC 3.5.1); third feed also behind the R15 breaker
				cntlBr[k].iTau = RPC_TAU;
			}
			for (int k = 0; k < 9; k++) { cntlVolt[k] = 0.0; cntlLoadW[k] = CNTL_DEFAULT_W; }
			cntlMainW[0] = cntlMainW[1] = cntlMainW[2] = 0.0;
			for (int k = 0; k < PL_BUS_COUNT; k++) plLoadW[k] = 0.0;
			loadCount = 0;
			for (int k = 0; k < INVERTER_COUNT; k++)
			{
				Inverter& iv = inv[k];
				iv.bus = k / 3;
				iv.phase = k % 3;
				iv.pwrOn = iv.acOn = iv.latched = false;
				iv.vSet = INV_VOUT;
				iv.eff = INV_EFF;
				iv.noLoad = INV_NO_LOAD;
				iv.loadVA = 0.0;
				iv.pf = 0.9;
				iv.vOut = iv.vLoad = iv.iOut = 0.0;
				iv.rAc = AC_FEED_R;
				iv.pCableLoss = 0.0;
				iv.overAcc = iv.underAcc = iv.ovl1Acc = iv.ovl2Acc = 0.0;
				iv.load = AddLoad( N_MNA + iv.bus, 0.0, 0.0, INV_DROP_V );
				load[iv.load].on = false;
			}
			// plPriLi[0..2]: protection state holders (I^2t heat/trip/tau/rated) for the three PRI PL contactor branches; their currents are
			// the contactor branch currents (handled explicitly, l.on stays false so they never draw load power a second time).
			// Actual payload demand plLoadW[PL_PRI] is one load on the shared node N_PLPRI (plPriBusLoad), fed by closed contactors.
			plPriLi[0] = AddLoad( N_FC3, 0.0, PRI_FC3_I, BUS_MIN_V, PRI_FC3_TAU );
			plPriLi[1] = AddLoad( N_MNB, 0.0, PRI_MN_I, BUS_MIN_V, PRI_MN_TAU );
			plPriLi[2] = AddLoad( N_MNC, 0.0, PRI_MN_I, BUS_MIN_V, PRI_MN_TAU );
			for (int k = 0; k < 3; k++) { load[plPriLi[k]].on = false; load[plPriLi[k]].power = 0.0; load[plPriLi[k]].tau = (k == 0) ? PRI_FC3_TAU : PRI_MN_TAU; load[plPriLi[k]].rFeed = 0.0; }
			plPriBusLoad = AddLoad( N_PLPRI, 0.0, 0.0, BUS_MIN_V, PRI_MN_TAU );
			load[plPriBusLoad].rFeed = 0.0;
			load[plPriBusLoad].on = false;
			plAftLi[0] = AddLoad( N_MNB, 0.0, AFT_PL_I, BUS_MIN_V, AFT_PL_TAU );
			plAftLi[1] = AddLoad( N_MNC, 0.0, AFT_PL_I, BUS_MIN_V, AFT_PL_TAU );
			plAuxLi = AddLoad( N_MNA, 0.0, AFT_PL_I, BUS_MIN_V, AFT_PL_TAU );
			plCabLi = AddLoad( N_MNA, 0.0, AFT_PL_I, BUS_MIN_V, AFT_PL_TAU );
			for (int k = 0; k < 2; k++) load[plAftLi[k]].rFeed = R_PAYLOAD_AFT;
			load[plAuxLi].rFeed = R_PAYLOAD_AFT;
			load[plCabLi].rFeed = R_PAYLOAD_CABIN;
			load[plAftLi[0]].on = load[plAftLi[1]].on = load[plAuxLi].on = load[plCabLi].on = false;
			for (int k = 0; k < 3; k++) priClosed[k] = false;
			cabSel = -1;
			auxClosed = false;
			for (int k = 0; k < 2; k++) aftClosed[k] = false;
			for (int b = 0; b < AC_BUS_COUNT; b++) SetAcDefaults( ac[b] );
			for (int n = 0; n < NODE_COUNT; n++) volt[n] = 0.0;
			converged = true;
		}

		/** Adds a load to a bus or to an essential bus; returns its index (-1 if there is no room). */
		int AddLoad( int node, double power, double rated = 0.0, double vMin = BUS_MIN_V, double tau = RPC_TAU )
		{
			if (loadCount >= MAX_LOADS) return -1;
			Load& l = load[loadCount];
			l.used = true;
			l.node = node;
			l.power = power;
			l.tolPower = 1.0;
			l.vMin = vMin;
			l.tolVMin = 0.0;
			l.on = true;
			l.dropped = false;
			l.underTime = l.restartTime = 0.0;
			l.rated = rated;
			l.tau = tau;
			l.tolTau = 1.0;
			l.heat = 0.0;
			l.tripped = false;
			l.shortR = 0.0;
			l.current = 0.0;
			l.rFeed = 0.0;
			l.inrushK = 1.0;
			l.inrushTau = 0.3;
			l.onTime = 1.0e9;
			l.wasOn = true;
			return loadCount++;
		}

		int LoadCount( void ) const {return loadCount;}

		/** A started, warm and connected vehicle: the cells on and ready, the switches FC/MAIN BUS closed, the ties open, the essential buses sourced. */
		void StartNominal( void )
		{
			for (int k = 0; k < 3; k++)
			{
				fc[k].on = true;
				fc[k].runTime = FC_START_TIME;
				fc[k].startT = FC_AMBIENT_F;
				br[BR_FC_MAIN + k].closed = true;
				br[BR_ESS_FC + k].closed = true;
			}
			for (int k = 0; k < 6; k++) br[BR_ESS_MN + k].closed = true;
			for (int n = 0; n < NODE_COUNT; n++) volt[n] = 30.0;
			Settle( 20 );
		}

		/** Sets the tolerances of the parts of this vehicle from its seed (all nominal when they are off); call after the loads are added. */
		void ApplyTolerances( uint64_t seed, const disp::Mode& mode )
		{
			const bool on = mode.tolerances;
			const double sc = mode.scale;
			for (int k = 0; k < 3; k++)
			{
				const uint32_t base = disp::id::EPS_FC + (16u * static_cast<uint32_t>(k));
				fc[k].offset = on ? disp::Abs( 0.0, SIGMA_FC_V, disp::Fixed( seed, base + TOL_FC_V ), sc ) : 0.0;
				fc[k].degRate = on ? disp::Rel( FC_DEG_PER_AH, SIGMA_FC_DEG, disp::Fixed( seed, base + TOL_FC_DEG ), sc ) : FC_DEG_PER_AH;
			}
			for (int k = 0; k < BRANCH_COUNT; k++)
				br[k].tol = on ? disp::Rel( 1.0, SIGMA_R, disp::Fixed( seed, disp::id::EPS_LINK + static_cast<uint32_t>(k) ), sc ) : 1.0;
			for (int k = 0; k < loadCount; k++)
			{
				Load& l = load[k];
				const uint32_t base = disp::id::EPS_LOAD + (4u * static_cast<uint32_t>(k));
				l.tolPower = on ? disp::Rel( 1.0, SIGMA_LOAD, disp::Fixed( seed, base + TOL_LOAD_POWER ), sc ) : 1.0;
				l.tolTau = on ? disp::Rel( 1.0, SIGMA_TAU, disp::Fixed( seed, base + TOL_LOAD_TAU ), sc ) : 1.0;
				l.tolVMin = on ? disp::Abs( 0.0, SIGMA_VMIN, disp::Fixed( seed, base + TOL_LOAD_VMIN ), sc ) : 0.0;
			}
			for (int k = 0; k < INVERTER_COUNT; k++)
			{
				Inverter& iv = inv[k];
				const uint32_t base = disp::id::EPS_INV + (16u * static_cast<uint32_t>(k));
				iv.vSet = on ? disp::Abs( INV_VOUT, SIGMA_INV_V, disp::Fixed( seed, base + TOL_INV_V ), sc ) : INV_VOUT;
				iv.eff = on ? disp::Rel( INV_EFF, SIGMA_INV_EFF, disp::Fixed( seed, base + TOL_INV_EFF ), sc ) : INV_EFF;
				iv.noLoad = on ? disp::Rel( INV_NO_LOAD, SIGMA_INV_NOLOAD, disp::Fixed( seed, base + TOL_INV_NOLOAD ), sc ) : INV_NO_LOAD;
				iv.rAc = on ? disp::Rel( AC_FEED_R, SIGMA_R, disp::Fixed( seed, base + TOL_INV_R ), sc ) : AC_FEED_R;
			}
			for (int b = 0; b < AC_BUS_COUNT; b++)
			{
				AcBus& a = ac[b];
				SetAcDefaults( a );
				if (!on) continue;
				const uint32_t base = disp::id::EPS_ACBUS + (16u * static_cast<uint32_t>(b));
				// the ranges of the manual, taken from limit to limit at 3 sigma
				a.overV = disp::Abs( AC_OVER_V, AC_OVER_V_SPREAD / 3.0, disp::Fixed( seed, base + TOL_AC_OVER_V ), sc );
				a.overT = disp::Abs( AC_OVER_T, AC_OVER_T_SPREAD / 3.0, disp::Fixed( seed, base + TOL_AC_OVER_T ), sc );
				a.underV = disp::Abs( AC_UNDER_V, AC_UNDER_V_SPREAD / 3.0, disp::Fixed( seed, base + TOL_AC_UNDER_V ), sc );
				a.underT = disp::Abs( AC_UNDER_T, AC_UNDER_T_SPREAD / 3.0, disp::Fixed( seed, base + TOL_AC_UNDER_T ), sc );
				a.ovl1T = disp::Abs( AC_OVL1_T, AC_OVL1_T_SPREAD / 3.0, disp::Fixed( seed, base + TOL_AC_OVL1_T ), sc );
				a.ovl2I = disp::Abs( AC_OVL2_I, AC_OVL2_I_SPREAD / 3.0, disp::Fixed( seed, base + TOL_AC_OVL2_I ), sc );
				a.ovl2T = disp::Abs( AC_OVL2_T, AC_OVL2_T_SPREAD / 3.0, disp::Fixed( seed, base + TOL_AC_OVL2_T ), sc );
			}
		}

		/** Purge of a fuel cell: the contaminants go out, the voltage of the stack comes back. */
		void Purge( int cell )
		{
			fc[cell].ampHours = 0.0;
		}

		/** Cycling the AC BUS SNSR switch to OFF and back: the tripped inverters of the bus can be connected again, the alarms go out. */
		void ResetAcSensor( int bus )
		{
			for (int p = 0; p < 3; p++)
			{
				Inverter& iv = inv[(3 * bus) + p];
				iv.latched = false;
				iv.overAcc = iv.underAcc = iv.ovl1Acc = iv.ovl2Acc = 0.0;
			}
			ac[bus].voltageAlarm = ac[bus].overloadAlarm = false;
		}

		/** Power of the load of a phase bus [VA] with its power factor (single-phase loads and the share of the three-phase ones). */
		void SetAcLoad( int bus, int phase, double va, double pf = 0.9 )
		{
			Inverter& iv = inv[(3 * bus) + phase];
			iv.loadVA = va;
			iv.pf = pf;
		}

		/** Resets the protection device of a load (switch cycled). */
		void ResetLoad( int k )
		{
			load[k].tripped = false;
			load[k].heat = 0.0;
		}

		double ControlBusVoltage( int index ) const {return (index >= 0 && index < 9) ? cntlVolt[index] : 0.0;}
		bool ControlBusPowered( int index ) const {return ControlBusVoltage( index ) >= BUS_MIN_V;}
		bool ControlGroupPowered( int group ) const
		{
			if ((group < 0) || (group > 2)) return false;
			for (int j = 0; j < 3; j++) if (ControlBusPowered( (3 * group) + j )) return true;
			return false;
		}
		bool ControlBusSmAlert( void ) const
		{
			for (int j = 0; j < 9; j++) if (cntlVolt[j] < CNTL_SM_ALERT) return true;
			return false;
		}
		bool CntlFeedTripped( int bus, int feed ) const {return cntlBr[(9 * (bus / 3)) + (3 * (bus % 3)) + feed].tripped;}
		bool CntlFeedClosed( int bus, int feed ) const
		{
			const AuxFeed& b = cntlBr[(9 * (bus / 3)) + (3 * (bus % 3)) + feed];
			return b.closed && !b.tripped;
		}
		/** Resets the RPC trips of the control-bus feeds supplied from main bus mainBus (0, 1, 2); R15 breaker feed is not an RPC. */
		void ResetControlBusFromMain( int mainBus )
		{
			static const int SRC[3][3] = {{0, 1, 2}, {1, 2, 0}, {2, 0, 1}};
			for (int c = 0; c < 3; c++)
				for (int j = 0; j < 3; j++)
					for (int f = 0; f < 2; f++)
						if (SRC[c][f] == mainBus)
						{
							AuxFeed& b = cntlBr[(9 * c) + (3 * j) + f];
							b.tripped = false;
							b.heat = 0.0;
						}
		}
		void ResetPayloadProtection( int group )
		{
			if (group == 0) for (int k = 0; k < 3; k++) ResetLoad( plPriLi[k] );
			else if (group == 1) for (int k = 0; k < 2; k++) ResetLoad( plAftLi[k] );
			else if (group == 2) ResetLoad( plCabLi );
			else if (group == 3) ResetLoad( plAuxLi );
		}
		/** True when source contactor k (0 = FC 3, 1 = MN B, 2 = MN C) is closed and not tripped open by its feeder protection. */
		bool PriPlContactorClosed( int k ) const
		{
			return (k >= 0) && (k < 3) && priClosed[k] && !load[plPriLi[k]].tripped;
		}
		/** Bitmask of closed PRI PL contactors (bit 0 = FC 3, bit 1 = MN B, bit 2 = MN C). Multiple bits can be set (parallel / back-door tie). */
		int PriPlClosedMask( void ) const
		{
			int m = 0;
			for (int k = 0; k < 3; k++) if (PriPlContactorClosed( k )) m |= (1 << k);
			return m;
		}
		/** Legacy single-source view: source index (0 FC 3, 1 MN B, 2 MN C) when exactly ONE contactor is closed, -1 otherwise (use PriPlClosedMask for parallel sources). */
		int PriPlSource( void ) const
		{
			const int m = PriPlClosedMask();
			if ((m == 1) || (m == 2) || (m == 4)) return (m == 1) ? 0 : ((m == 2) ? 1 : 2);
			return -1;
		}
		/** Load index of the shared PRI PL bus consumer (for load naming in logs). */
		int PriPlBusLoadIndex( void ) const {return plPriBusLoad;}
		/** Packed PRI PL latch state for scenario persistence: bits 0..2 priClosed, bits 3..5 protection trips. */
		unsigned int PriPlStateMask( void ) const
		{
			unsigned int m = 0;
			for (int k = 0; k < 3; k++)
			{
				if (priClosed[k]) m |= (1u << k);
				if (load[plPriLi[k]].tripped) m |= (1u << (3 + k));
			}
			return m;
		}
		void SetPriPlStateMask( unsigned int m )
		{
			for (int k = 0; k < 3; k++)
			{
				priClosed[k] = ((m >> k) & 1u) != 0;
				load[plPriLi[k]].tripped = ((m >> (3 + k)) & 1u) != 0;
				load[plPriLi[k]].heat = 0.0;
				br[BR_PL_FC3 + k].closed = priClosed[k] && !load[plPriLi[k]].tripped;
			}
			load[plPriBusLoad].power = plLoadW[PL_PRI];
			load[plPriBusLoad].on = (plLoadW[PL_PRI] > 0.0);
		}
		double PayloadVoltage( int which ) const
		{
			if (which == PL_PRI) return volt[N_PLPRI];
			if (which == PL_AFT_B || which == PL_AFT_C) { const int k = (which == PL_AFT_B) ? 0 : 1; return (!aftClosed[k] || load[plAftLi[k]].tripped || load[plAftLi[k]].dropped) ? 0.0 : LoadTerminal( load[plAftLi[k]], volt[N_MNB + k] ); }
			if (which == PL_AUX) return (!auxClosed || load[plAuxLi].tripped || load[plAuxLi].dropped) ? 0.0 : fmax( 0.0, LoadTerminal( load[plAuxLi], volt[load[plAuxLi].node] ) - 0.7 );
			if (which == PL_CABIN) return ((cabSel < 0) || load[plCabLi].tripped || load[plCabLi].dropped) ? 0.0 : LoadTerminal( load[plCabLi], volt[load[plCabLi].node] );
			return 0.0;
		}
		double ControlMainDrawW( int mainBus ) const {return (mainBus >= 0 && mainBus < 3) ? cntlMainW[mainBus] : 0.0;}
		/** Internal Load index of the 7 payload interface contactor entries (for naming in the log). */
		int InterfaceLoadIndex( int k ) const
		{
			if (k >= 0 && k < 3) return plPriLi[k];
			if (k >= 3 && k < 5) return plAftLi[k - 3];
			if (k == 5) return plAuxLi;
			return plCabLi;
		}
		unsigned int AuxPosMask( void ) const
		{
			// legacy 2-bit PRI field kept for format compatibility: single closed source code (k+1) only when exactly one source is closed; exact multi-source state is in PRIPL_ST
			int legacy = 0;
			const int mPri = PriPlClosedMask();
			if ((mPri == 1) || (mPri == 2) || (mPri == 4)) legacy = (mPri == 1) ? 1 : ((mPri == 2) ? 2 : 3);
			return static_cast<unsigned int>( legacy | ((cabSel + 1) << 2) | (aftClosed[0] ? (1 << 4) : 0) | (aftClosed[1] ? (1 << 5) : 0) | (auxClosed ? (1 << 6) : 0) );
		}
		/** Restores contactor selections latched in a saved scenario (used on first sync if ESS switch control power is absent). */
		void SetAuxPositions( unsigned int m )
		{
			const unsigned int legacyPri = m & 3u;// legacy priSel + 1 (1 = FC 3, 2 = MN B, 3 = MN C)
			for (int k = 0; k < 3; k++) priClosed[k] = (legacyPri == static_cast<unsigned int>(k + 1));
			cabSel = static_cast<int>( (m >> 2) & 3u ) - 1;
			if (cabSel > 1) cabSel = -1;
			auxPosJustLoaded = true;
			aftClosed[0] = ((m >> 4) & 1u) != 0;
			aftClosed[1] = ((m >> 5) & 1u) != 0;
			auxClosed = ((m >> 6) & 1u) != 0;
			for (int k = 0; k < 3; k++) br[BR_PL_FC3 + k].closed = priClosed[k] && !load[plPriLi[k]].tripped;
			// reflect immediately in the backing Loads for callers before the first step
			for (int k = 0; k < 2; k++) load[plAftLi[k]].on = aftClosed[k];
			load[plCabLi].on = (cabSel >= 0);
			if (cabSel >= 0) load[plCabLi].node = N_MNA + cabSel;
			load[plAuxLi].on = auxClosed;
		}
		double PrfltVoltage( int k ) const {return (gseOn && (k == 0 || k == 1)) ? fmax( 0.0, gseV - GSE_VF - (0.0001 * k) ) : 0.0;}
		double SrbBusVoltage( int which ) const
		{
			if (!srbBusConnected || (which < 0) || (which > 1)) return 0.0;
			return fmax( 0.0, fmax( volt[N_MNA + which], volt[N_MNC] ) - 0.7 - 0.002 * 20.0 );// diode and feeder drop [E]
		}
		double EtIfVoltage( void ) const
		{
			if (!etIfConnected) return 0.0;
			return fmax( 0.0, fmax( volt[N_MNA], fmax( volt[N_MNB], volt[N_MNC] ) ) - 0.7 - 0.002 * 20.0 );
		}
		/** Ground power delivered by GSE [W]. */
		double GsePower( void ) const
		{
			if (!gseOn) return 0.0;
			double i = 0.0;
			for (int k = 0; k < 3; k++) i += fmax( 0.0, AuxCurrent( gseBr[k], gseV, volt[N_MNA + k] ) );
			return gseV * i;
		}
		/** Losses in the GSE feeders [W] (power delivered by GSE already includes it in the source-to-bus balance via the diode branch current). */
		double GseFeederLoss( void ) const
		{
			double p = 0.0;
			for (int k = 0; k < 3; k++) { const double i = fmax( 0.0, AuxCurrent( gseBr[k], gseV, volt[N_MNA + k] ) ); p += i * i * GSE_R; }
			return p;
		}
		/** Packed latch state of CNTL RPC trips (27 bits) and interface Load trips (7 bits) for scenario persistence. */
		unsigned long long AuxTripMask( void ) const
		{
			unsigned long long m = 0;
			for (int k = 0; k < 27; k++) if (cntlBr[k].tripped) m |= (1ULL << k);
			int li[7] = {plPriLi[0], plPriLi[1], plPriLi[2], plAftLi[0], plAftLi[1], plAuxLi, plCabLi};
			for (int k = 0; k < 7; k++) if (load[li[k]].tripped) m |= (1ULL << (27 + k));
			return m;
		}
		void SetAuxTripMask( unsigned long long m )
		{
			for (int k = 0; k < 27; k++) { cntlBr[k].tripped = ((m >> k) & 1ULL) != 0; cntlBr[k].heat = 0.0; }
			int li[7] = {plPriLi[0], plPriLi[1], plPriLi[2], plAftLi[0], plAftLi[1], plAuxLi, plCabLi};
			for (int k = 0; k < 7; k++)
			{
				const bool tr = ((m >> (27 + k)) & 1ULL) != 0;
				load[li[k]].tripped = tr;
				load[li[k]].heat = 0.0;
			}
		}

		/**
		 * One step of any length (the time acceleration makes it long): the network is quasi static, so the cost does not depend on dt, but the events
		 * (a device that trips, the electronics that drop out, the timers of the AC sensors) are found and the step is cut at each of them,
		 * so a fault that the real device clears in a millisecond does not make the whole step sag.
		 */
		void Step( double dt )
		{
			Step( dt, []() {return false;} );
		}

		template<typename RouteLoads>
		void Step( double dt, RouteLoads routeLoads )
		{
			SyncAuxInputs();
			auto solveAndRoute = [&]()
			{
				UpdateInverters();
				converged = Solve();
				// Transfer redundant equipment feeds using the current solution before
				// advancing undervoltage protection or integrating current and energy.
				if (routeLoads()) converged = Solve();
				SolveAuxVoltages();
			};
			double left = dt;
			for (int n = 0; (n < MAX_SUBSTEPS) && (left > 1.0e-9); n++)
			{
				solveAndRoute();
				const double h = NextEvent( left );
				Update( h );
				left -= h;
			}
			if (left > 1.0e-9)
			{
				solveAndRoute();
				Update( left );
			}
			SolveAuxVoltages();
		}

		/** Runs steps of 0.1 s with nothing changing (to settle the dynamics of the electronics after a change). */
		void Settle( int steps )
		{
			for (int k = 0; k < steps; k++) Step( 0.1 );
		}

		// ---- results
		double BusVoltage( int node ) const {return volt[node];}
		double TerminalVoltage( int k ) const {return LoadTerminal( load[k], volt[load[k].node] );}// of the electronics of a load, after its feeder
		double InrushMultiple( int k ) const {return InrushFactor( load[k] );}
		double FuelCellCurrent( int k ) const {return fc[k].current;}
		/** Power drawn by all the loads and the inverters [W]. */
		double LoadPower( void ) const
		{
			double p = 0.0;
			for (int k = 0; k < loadCount; k++) p += load[k].current * volt[load[k].node];
			for (int n = 0; n < NODE_COUNT; n++) p += GMIN * volt[n] * volt[n];// the leakage of the buses
			return p;
		}
		/** Power lost in the feeders of the loads [W] (the current squared by the resistance of each). */
		double FeederLoss( void ) const
		{
			double p = 0.0;
			for (int k = 0; k < loadCount; k++) p += load[k].current * load[k].current * load[k].rFeed;
			return p;
		}
		/** Power lost in the AC cables behind the inverters [W] (I^2 R of each phase harness). */
		double AcCableLoss( void ) const
		{
			double p = 0.0;
			for (int k = 0; k < INVERTER_COUNT; k++) p += inv[k].pCableLoss;
			return p;
		}
		/** Power lost in the connections of the network: fuel cells to buses, ties, essential buses [W] (cables and contactors, and the drop of the diodes). */
		double BranchLoss( void ) const
		{
			double p = 0.0;
			for (int k = 0; k < BRANCH_COUNT; k++)
			{
				if (!br[k].closed) continue;
				p += br[k].current * br[k].current * br[k].r * br[k].tol * br[k].rTemp;
				if (br[k].diode) p += fabs( br[k].current ) * br[k].vf;
			}
			return p;
		}
		/** Power generated by the fuel cells [W]. */
		double GeneratedPower( void ) const
		{
			double p = 0.0;
			for (int k = 0; k < 3; k++) p += fc[k].current * fc[k].voltage;
			return p;
		}
		/** Live phases computed from the current inverter flags and bus voltages (not the cached vOut of the previous model step). */
		int LiveAcPhasesNow( int bus ) const
		{
			int n = 0;
			for (int p = 0; p < 3; p++)
			{
				const Inverter& iv = inv[(3 * bus) + p];
				const double vdc = volt[N_MNA + iv.bus];
				double vout = 0.0;
				if (iv.pwrOn && (vdc > INV_DROP_V)) vout = iv.vSet * ((vdc >= INV_REG_MIN) ? 1.0 : (vdc / INV_REG_MIN));
				if (iv.acOn && (vout > 100.0)) n++;
			}
			return n;
		}
		/** Number of phases of an AC bus that have power (3: all, 2: the three-phase loads work on two phases (JSC 3.3.2.1), less: they do not). */
		int LivePhases( int bus ) const
		{
			int n = 0;
			for (int p = 0; p < 3; p++)
				if (inv[(3 * bus) + p].acOn && (inv[(3 * bus) + p].vOut > 100.0)) n++;
			return n;
		}
		/** Alarms of the buses (C/W and SM ALERT of JSC 3.3.1.1). */
		bool MainBusUndervolts( void ) const {return (volt[N_MNA] < BUS_UNDERVOLT_CW) || (volt[N_MNB] < BUS_UNDERVOLT_CW) || (volt[N_MNC] < BUS_UNDERVOLT_CW);}
		bool SmAlertVoltage( void ) const
		{
			return (volt[N_MNA] <= BUS_SM_ALERT) || (volt[N_MNB] <= BUS_SM_ALERT) || (volt[N_MNC] <= BUS_SM_ALERT)
				|| (volt[N_ESS1BC] < ESS_SM_ALERT) || (volt[N_ESS2CA] < ESS_SM_ALERT) || (volt[N_ESS3AB] < ESS_SM_ALERT);
			// control-bus SM ALERT (< 24.5 V, JSC 3.3.1.3) is reported separately by ControlBusSmAlert() and ORed by PowerSystem
		}

	private:
		AuxFeed gseBr[3];
		AuxFeed cntlBr[27];
		double cntlVolt[9];
		double cntlMainW[3];
		int plPriLi[3], plAftLi[2], plAuxLi, plCabLi, plPriBusLoad = -1;
		int cabSel;
		bool aftClosed[2], auxClosed;
		bool prevCntlReset[3] = {false, false, false};
		bool auxPosJustLoaded = false;

		static void InitAuxFeed( AuxFeed& b, double r, double vf, bool diode, double iLim )
		{
			b.r = r; b.vf = vf; b.diode = diode; b.closed = false; b.tripped = false;
			b.current = 0.0; b.heat = 0.0; b.iLimit = iLim; b.iTau = RPC_TAU;
		}

		bool IsPriPlFeederLoad( int idx ) const { return (idx == plPriLi[0]) || (idx == plPriLi[1]) || (idx == plPriLi[2]); }

		/** Updates closed/on flags of the auxiliary branches and interface loads before the network step (keeps contactors latched when plControl is false). */
		void SyncAuxInputs( void )
		{
			for (int k = 0; k < 3; k++)
			{
				gseBr[k].closed = gseOn;
				if (prevCntlReset[k] && !cntlReset[k]) ResetControlBusFromMain( k );
				prevCntlReset[k] = cntlReset[k];
			}
			static const int SRC[3][3] = {{0, 1, 2}, {1, 2, 0}, {2, 0, 1}};
			for (int c = 0; c < 3; c++)
			{
				for (int j = 0; j < 3; j++)
				{
					for (int f = 0; f < 3; f++)
					{
						AuxFeed& b = cntlBr[(9 * c) + (3 * j) + f];
						if ((f == 2) && !r15ControlCb[c]) { b.tripped = false; b.heat = 0.0; }// cycling the R15 breaker resets its trip
						b.closed = cntlEnabled && ((f < 2) ? (!cntlReset[SRC[c][f]]) : r15ControlCb[c]);
					}
				}
			}

			if (plControl && !auxPosJustLoaded)
			{
				aftClosed[0] = plAftMnb;
				aftClosed[1] = plAftMnc;
				cabSel = plCabin;
				auxClosed = plAux;
			}
			auxPosJustLoaded = false;
			// PRI PL power contactors (USA005437 4.6.1.6): impulse commands latch each contactor independently; releasing the switch or losing
			// control power leaves positions unchanged. OFF command opens the contactor and resets its tripped feeder protection (OFF->ON cycle).
			if (plControl)
			{
				for (int k = 0; k < 3; k++)
				{
					if (plPriOffCmd[k]) { priClosed[k] = false; load[plPriLi[k]].tripped = false; load[plPriLi[k]].heat = 0.0; }
					else if (plPriOnCmd[k] && !load[plPriLi[k]].tripped) priClosed[k] = true;
				}
			}
			for (int k = 0; k < 3; k++) br[BR_PL_FC3 + k].closed = priClosed[k] && !load[plPriLi[k]].tripped;
			load[plPriBusLoad].power = plLoadW[PL_PRI];
			load[plPriBusLoad].on = (plLoadW[PL_PRI] > 0.0);
			for (int k = 0; k < 2; k++) { load[plAftLi[k]].power = plLoadW[PL_AFT_B + k]; load[plAftLi[k]].on = aftClosed[k]; }
			load[plCabLi].power = plLoadW[PL_CABIN];
			load[plCabLi].on = (cabSel >= 0);
			if (cabSel >= 0) load[plCabLi].node = N_MNA + cabSel;
			load[plAuxLi].power = plLoadW[PL_AUX];
			load[plAuxLi].on = auxClosed;
			load[plAuxLi].node = (volt[N_MNB] > volt[N_MNA]) ? N_MNB : N_MNA;
		}

		/** Algebraic solution of the nine control bus voltages from the main bus voltages and their feed currents (independent of the main Newton matrix). */
		void SolveAuxVoltages( void )
		{
			static const int SRC[3][3] = {{0, 1, 2}, {1, 2, 0}, {2, 0, 1}};
			cntlMainW[0] = cntlMainW[1] = cntlMainW[2] = 0.0;
			for (int c = 0; c < 3; c++)
				for (int j = 0; j < 3; j++)
				{
					const int u = (3 * c) + j;
					double hi = 0.0;
					for (int f = 0; f < 3; f++)
					{
						AuxFeed& b = cntlBr[(9 * c) + (3 * j) + f];
						if (b.closed && !b.tripped) hi = fmax( hi, volt[N_MNA + SRC[c][f]] );
					}
					double vc = 0.0;
					if (hi > 1.0)
					{
						auto F = [this, u, c, j]( double x ) -> double
						{
							static const int S[3][3] = {{0, 1, 2}, {1, 2, 0}, {2, 0, 1}};
							double isum = 0.0;
							for (int ff = 0; ff < 3; ff++) isum += AuxCurrent( cntlBr[(9 * c) + (3 * j) + ff], volt[N_MNA + S[c][ff]], x );
							const double il = (x >= BUS_MIN_V) ? (cntlLoadW[u] / x) : (cntlLoadW[u] * x / (BUS_MIN_V * BUS_MIN_V));
							return isum - il;
						};
						double lo = 0.45 * hi;
						if (F( lo ) < 0.0) lo = 0.0;
						for (int it = 0; it < 16; it++)
						{
							const double mid = 0.5 * (lo + hi);
							if (F( mid ) > 0.0) lo = mid; else hi = mid;
						}
						vc = 0.5 * (lo + hi);
					}
					cntlVolt[u] = vc;
					for (int ff = 0; ff < 3; ff++)
					{
						AuxFeed& b = cntlBr[(9 * c) + (3 * j) + ff];
						b.current = AuxCurrent( b, volt[N_MNA + SRC[c][ff]], vc );
						cntlMainW[SRC[c][ff]] += b.current * volt[N_MNA + SRC[c][ff]];
					}
				}
		}

		int loadCount;

		/** Length of the cable of a branch [m] (0: a device of a given resistance, no heating of a conductor). */
		static double BranchWireLength( int k )
		{
			if (k < BR_TIE_AB) return LEN_FC_MAIN;
			if (k < BR_ESS_FC) return LEN_TIE;
			if (k < BR_ESS_MN) return LEN_ESS_FC;
			return 0.0;
		}

		void SetBranchThermal( int k )
		{
			CableSetup( br[k], BranchWireLength( k ) );
		}

		void SetBranch( int k, int a, int b, double r, bool diode, double vf )
		{
			br[k].a = a;
			br[k].b = b;
			br[k].r = r;
			br[k].diode = diode;
			br[k].vf = vf;
			SetBranchThermal( k );
		}

		static void SetAcDefaults( AcBus& a )
		{
			a.mode = AC_AUTO_TRIP;
			a.overV = AC_OVER_V;
			a.overT = AC_OVER_T;
			a.underV = AC_UNDER_V;
			a.underT = AC_UNDER_T;
			a.ovl1I = AC_OVL1_I;
			a.ovl1T = AC_OVL1_T;
			a.ovl2I = AC_OVL2_I;
			a.ovl2T = AC_OVL2_T;
			a.voltageAlarm = a.overloadAlarm = false;
		}

		static double BranchCurrent( const Branch& b, double va, double vb )
		{
			if (!b.closed) return 0.0;
			const double r = b.r * b.tol * b.rTemp;
			if (!b.diode) return (va - vb) / r;
			const double d = va - vb - b.vf;
			const double x = d / DIODE_SOFT;
			return (x > 30.0) ? (d / r) : (DIODE_SOFT / r * log1p( exp( x ) ));
		}

		/** Multiple of the steady current that a load draws just after its start (a motor): 1 + (K - 1) exp(-t / tau). */
		static double InrushFactor( const Load& l )
		{
			if (l.inrushK <= 1.0) return 1.0;
			return 1.0 + ((l.inrushK - 1.0) * exp( -l.onTime / l.inrushTau ));
		}

		/** Current of the electronics of a load (without a short) at the voltage of its bus: constant power above its minimum voltage, resistive below
		 *  (a brownout); the feeder sits between the bus and the load, so the constant power load sees the voltage after its drop (the root of
		 *  v_t = v - R p / v_t). */
		static double LoadBase( const Load& l, double v )
		{
			if (!l.used || !l.on || l.tripped || l.dropped) return 0.0;
			const double vm = l.vMin + l.tolVMin;
			const double p = l.power * l.tolPower * InrushFactor( l );
			const double r = l.rFeed;
			if (r <= 0.0) return (v >= vm) ? (p / v) : (p * v / (vm * vm));
			const double d = (v * v) - (4.0 * r * p);
			const double ic = (d > 0.0) ? ((v - sqrt( d )) / (2.0 * r)) : (v / (2.0 * r));// no root: the voltage collapses, the current is the largest the feeder carries
			if ((v - (r * ic)) >= vm) return ic;
			return p * v / ((vm * vm) + (r * p));
		}

		/** Voltage at the terminals of the electronics of a load (after the feeder). */
		static double LoadTerminal( const Load& l, double v )
		{
			return v - (l.rFeed * LoadBase( l, v ));
		}

		/** Current that a load draws at the voltage of its bus. */
		static double LoadCurrent( const Load& l, double v )
		{
			if (!l.used || !l.on || l.tripped) return 0.0;
			double i = LoadBase( l, v );
			if (l.shortR > 0.0) i += v / (l.shortR + l.rFeed);
			return i;
		}

		/** Slope of the current of a load for the Jacobian: the secant (positive) above the minimum voltage, where a constant power load has a negative one. */
		static double LoadSlope( const Load& l, double v )
		{
			if (!l.used || !l.on || l.tripped) return 0.0;
			double s = 0.0;
			if (!l.dropped)
			{
				const double vm = l.vMin + l.tolVMin;
				const double p = l.power * l.tolPower * InrushFactor( l );
				if (l.rFeed > 0.0) s = LoadBase( l, v ) / ((v > 1.0) ? v : 1.0);
				else s = (v >= vm) ? (p / (v * v)) : (p / (vm * vm));
			}
			if (l.shortR > 0.0) s += 1.0 / (l.shortR + l.rFeed);
			return s;
		}

		/** Sum of the currents out of each node; withDevices false leaves out the fuel cells and the loads (their slopes are given in the Jacobian apart). */
		void Residual( const double* v, double* f, bool withDevices = true ) const
		{
			for (int n = 0; n < NODE_COUNT; n++) f[n] = GMIN * v[n];
			for (int k = 0; k < BRANCH_COUNT; k++)
			{
				const double i = BranchCurrent( br[k], v[br[k].a], v[br[k].b] );
				f[br[k].a] += i;
				f[br[k].b] -= i;
			}
			if (!withDevices) return;
			for (int k = 0; k < 3; k++) f[N_FC1 + k] -= FcCurrent( fc[k], v[N_FC1 + k] );
			if (gseOn) for (int k = 0; k < 3; k++) f[N_MNA + k] -= AuxCurrent( gseBr[k], gseV, v[N_MNA + k] );
			for (int k = 0; k < loadCount; k++) f[load[k].node] += LoadCurrent( load[k], v[load[k].node] );
		}

		static double Norm( const double* f )
		{
			double m = 0.0;
			for (int n = 0; n < NODE_COUNT; n++) m = (fabs( f[n] ) > m) ? fabs( f[n] ) : m;
			return m;
		}

		/** Gauss elimination with partial pivoting; false if the matrix is singular. */
		static bool LinearSolve( double a[NODE_COUNT][NODE_COUNT], double* x )
		{
			for (int c = 0; c < NODE_COUNT; c++)
			{
				int p = c;
				for (int r = c + 1; r < NODE_COUNT; r++)
					if (fabs( a[r][c] ) > fabs( a[p][c] )) p = r;
				if (fabs( a[p][c] ) < 1.0e-14) return false;
				if (p != c)
				{
					for (int k = 0; k < NODE_COUNT; k++)
					{
						const double t = a[c][k];
						a[c][k] = a[p][k];
						a[p][k] = t;
					}
					const double t = x[c];
					x[c] = x[p];
					x[p] = t;
				}
				for (int r = c + 1; r < NODE_COUNT; r++)
				{
					const double m = a[r][c] / a[c][c];
					if (m == 0.0) continue;
					for (int k = c; k < NODE_COUNT; k++) a[r][k] -= m * a[c][k];
					x[r] -= m * x[c];
				}
			}
			for (int r = NODE_COUNT - 1; r >= 0; r--)
			{
				double s = x[r];
				for (int k = r + 1; k < NODE_COUNT; k++) s -= a[r][k] * x[k];
				x[r] = s / a[r][r];
			}
			return true;
		}

		/** Jacobian of the node currents at v: the branches by differences, the cells and the loads by their slopes (the secant for a load), and the regularisation. */
		void Jacobian( double* v, double J[NODE_COUNT][NODE_COUNT] ) const
		{
			double f0[NODE_COUNT], f2[NODE_COUNT];
			Residual( v, f0, false );
			for (int j = 0; j < NODE_COUNT; j++)
			{
				const double h = 1.0e-5;
				const double keep = v[j];
				v[j] = keep + h;
				Residual( v, f2, false );
				v[j] = keep;
				for (int i = 0; i < NODE_COUNT; i++) J[i][j] = (f2[i] - f0[i]) / h;
			}
			for (int k = 0; k < 3; k++) J[N_FC1 + k][N_FC1 + k] += FcSlope( fc[k], v[N_FC1 + k] );
			if (gseOn) for (int k = 0; k < 3; k++) { const double vb = v[N_MNA + k]; const double s = -(AuxCurrent( gseBr[k], gseV, vb + 1.0e-5 ) - AuxCurrent( gseBr[k], gseV, vb )) / 1.0e-5; if (s > 0.0) J[N_MNA + k][N_MNA + k] += s; }
			for (int k = 0; k < loadCount; k++) J[load[k].node][load[k].node] += LoadSlope( load[k], v[load[k].node] );
			for (int n = 0; n < NODE_COUNT; n++) J[n][n] += J_REG;
			// a node with no closed branch and no drawing load (and no GSE feed) has the single exact residual equation GMIN*v[n] = 0:
			// its exact Newton diagonal is GMIN (extra J_REG would leave a slow geometric tail that blocks convergence and start selection)
			if (!gseOn)
			{
				for (int n = 0; n < NODE_COUNT; n++)
				{
					bool connected = false;
					for (int k = 0; k < BRANCH_COUNT; k++)
						if (br[k].closed && ((br[k].a == n) || (br[k].b == n))) { connected = true; break; }
					if (!connected)
						for (int k = 0; k < loadCount; k++)
							if ((load[k].node == n) && load[k].used && load[k].on && !load[k].tripped) { connected = true; break; }
					if (!connected) J[n][n] = GMIN;
				}
			}
		}

		/**
		 * Newton iteration from the voltages in v (secant Jacobian of the loads, full step first and then halves); returns the largest residual [A].
		 * With shiftCap > 0 it is the pseudo-transient iteration instead: the diagonal of the Jacobian gets a shift (the capacitance of the buses over the time step), which
		 * follows the residual down (the steps are taken as the buses would move, a bus that nothing feeds falls to zero, a bus that a source feeds rises to it) and goes to
		 * nothing at the end, so that the last steps are Newton's.
		 */
		double Newton( double* v, double shiftCap = 0.0 ) const
		{
			double f[NODE_COUNT], f2[NODE_COUNT], J[NODE_COUNT][NODE_COUNT], dx[NODE_COUNT], vt[NODE_COUNT];
			for (int n = 0; n < NODE_COUNT; n++) v[n] = (v[n] > V_MAX) ? V_MAX : ((v[n] < 0.0) ? 0.0 : v[n]);
			Residual( v, f );
			double norm = Norm( f );
			double shift = shiftCap;
			const int maxIt = (shiftCap > 0.0) ? PTC_ITERATIONS : 100;
			for (int it = 0; it < maxIt; it++)
			{
				if (norm < 1.0e-7) break;
				Jacobian( v, J );
				for (int n = 0; n < NODE_COUNT; n++) J[n][n] += shift;
				for (int i = 0; i < NODE_COUNT; i++) dx[i] = -f[i];
				if (!LinearSolve( J, dx )) break;
				if (shiftCap > 0.0)
				{
					// pseudo-time: every step is taken, a step that makes the residual larger only makes the time step smaller
					for (int i = 0; i < NODE_COUNT; i++) vt[i] = fmin( V_MAX, fmax( 0.0, v[i] + dx[i] ) );
					Residual( vt, f2 );
					const double n2 = Norm( f2 );
					shift = (n2 < norm) ? (shift * (n2 / norm)) : fmin( shiftCap, shift * 4.0 );
					if (shift < PTC_SHIFT_MIN) shift = PTC_SHIFT_MIN;
					for (int i = 0; i < NODE_COUNT; i++)
					{
						v[i] = vt[i];
						f[i] = f2[i];
					}
					norm = n2;
					continue;
				}
				// the full step first (a bus with no source goes to zero in one step: a constant power load has a residual that grows on the way)
				double step = 1.0;
				bool better = false;
				for (int ls = 0; ls < 10; ls++)
				{
					for (int i = 0; i < NODE_COUNT; i++)
					{
						vt[i] = v[i] + (step * dx[i]);
						if (vt[i] < 0.0) vt[i] = 0.0;
						if (vt[i] > V_MAX) vt[i] = V_MAX;
					}
					Residual( vt, f2 );
					if (Norm( f2 ) < norm)
					{
						better = true;
						break;
					}
					step *= 0.5;
				}
				if (!better) break;
				for (int i = 0; i < NODE_COUNT; i++)
				{
					v[i] = vt[i];
					f[i] = f2[i];
				}
				norm = Norm( f );
			}
			return norm;
		}

		/** Solves the node voltages: from the last solution first, then from other starts (after a switch or a fault the last one can be far); true if it converged. */
		bool Solve( void )
		{
			// the starts: the last solution (-1) and uniform voltages
			static const double STARTS[] = {-1.0, 30.0, 0.0, 22.0, 36.0};
			double best[NODE_COUNT];
			double bestNorm = 1.0e30;
			for (const double st : STARTS)
			{
				double v[NODE_COUNT];
				for (int n = 0; n < NODE_COUNT; n++) v[n] = (st < 0.0) ? volt[n] : st;
				const double norm = Newton( v );
				if (norm < bestNorm)
				{
					bestNorm = norm;
					for (int n = 0; n < NODE_COUNT; n++) best[n] = v[n];
				}
				if (bestNorm < 1.0e-4) break;
			}
			if (bestNorm >= 1.0e-4)
			{
				// no start led to a solution (a constant power load on a bus that a source has just left has a residual with no root close to the start):
				// the loads are brought in step by step, each solution is the start of the next one
				double saved[MAX_LOADS];
				for (int k = 0; k < loadCount; k++) saved[k] = load[k].tolPower;
				double v[NODE_COUNT];
				for (int n = 0; n < NODE_COUNT; n++) v[n] = volt[n];
				double norm = 1.0e30;
				static const double SCALE[] = {0.0, 0.25, 0.5, 0.75, 0.9, 1.0};
				for (const double lam : SCALE)
				{
					for (int k = 0; k < loadCount; k++) load[k].tolPower = saved[k] * lam;
					norm = Newton( v );
				}
				for (int k = 0; k < loadCount; k++) load[k].tolPower = saved[k];
				if (norm < bestNorm)
				{
					bestNorm = norm;
					for (int n = 0; n < NODE_COUNT; n++) best[n] = v[n];
				}
			}
			if (bestNorm >= 1.0e-4)
			{
				// still nothing (a bus fed by nothing above the voltage of its last source, a cell at its current limit): the pseudo-transient iteration from the last state
				// and from the dead network (everything at zero, the cells raise the buses)
				for (int from = 0; from < 2 && bestNorm >= 1.0e-4; from++)
				{
					double v[NODE_COUNT];
					for (int n = 0; n < NODE_COUNT; n++) v[n] = (from == 0) ? volt[n] : 0.0;
					const double norm = Newton( v, PTC_SHIFT_START );
					if (norm < bestNorm)
					{
						bestNorm = norm;
						for (int n = 0; n < NODE_COUNT; n++) best[n] = v[n];
					}
				}
			}
			for (int n = 0; n < NODE_COUNT; n++) volt[n] = best[n];
			// the residual is the sum of the currents of a node [A]: 20 mA left is a solution for the electricity of an orbiter (the currents are tens to hundreds of amperes); a step in which
			// a load drops out or an inrush ends can be left with a few mA, and the next step is exact
			return bestNorm < CONVERGED_NORM;
		}

		/** Time to the next event with the state of the last solution [s], at most `left`: a protection device that trips, a load that drops out or comes back, a timer of an AC sensor. */
		double NextEvent( double left ) const
		{
			double t = left;
			for (int k = 0; k < loadCount; k++)
			{
				const Load& l = load[k];
				if (!l.used || !l.on || l.tripped) continue;
				const double v = volt[l.node];
				if (l.rated > 0.0)
				{
					const double r = LoadCurrent( l, v ) / (l.rated * InrushFactor( l ));// the protection lets the starting current of a motor pass
					if (r > PICKUP)
					{
						const double te = (1.0 - l.heat) * l.tau * l.tolTau / ((r * r) - (PICKUP * PICKUP));
						if (te < t) t = te;
					}
				}
				const double vm = l.vMin + l.tolVMin;
				const double vt = LoadTerminal( l, v );
				if ((l.inrushK > 1.0) && (l.onTime < (INRUSH_END * l.inrushTau)) && (INRUSH_SUBSTEP < t)) t = INRUSH_SUBSTEP;
				if (!l.dropped)
				{
					if (vt < vm)
					{
						const double te = LOAD_HOLD - l.underTime;
						if (te < t) t = te;
					}
				}
				else if (vt >= (vm + LOAD_RESTART_MARGIN))
				{
					const double te = LOAD_RESTART_DELAY - l.restartTime;
					if (te < t) t = te;
				}
			}
			for (int k = 0; k < 27; k++)
			{
				const AuxFeed& b = cntlBr[k];
				if (!b.closed || b.tripped || (b.iLimit <= 0.0)) continue;
				const double r = fabs( b.current ) / b.iLimit;
				if (r > PICKUP)
				{
					const double te = (1.0 - b.heat) * b.iTau / ((r * r) - (PICKUP * PICKUP));
					if (te < t) t = te;
				}
			}
			// PRI PL contactor feeder trips (branch current computed from this step's solved voltages, not cached from the previous Update)
			for (int k = 0; k < 3; k++)
			{
				const Load& pl = load[plPriLi[k]];
				if (!priClosed[k] || pl.tripped || (pl.rated <= 0.0)) continue;
				const Branch& b = br[BR_PL_FC3 + k];
				const double r = fabs( BranchCurrent( b, volt[b.a], volt[b.b] ) ) / pl.rated;
				if (r > PICKUP)
				{
					const double te = ( 1.0 - pl.heat ) * pl.tau * pl.tolTau / ( ( r * r ) - ( PICKUP * PICKUP ) );
					if (te < t) t = te;
				}
			}
			for (int k = 0; k < INVERTER_COUNT; k++)
			{
				const Inverter& iv = inv[k];
				const AcBus& a = ac[iv.bus];
				if (!iv.acOn || (iv.vOut <= 1.0) || (a.mode == AC_OFF)) continue;
				if (iv.vOut > a.overV) t = fmin( t, a.overT - iv.overAcc );
				if (iv.vOut < a.underV) t = fmin( t, a.underT - iv.underAcc );
				if (iv.iOut > a.ovl1I) t = fmin( t, a.ovl1T - iv.ovl1Acc );
				if (iv.iOut > a.ovl2I) t = fmin( t, a.ovl2T - iv.ovl2Acc );
			}
			return (t < MIN_SUBSTEP) ? ((left < MIN_SUBSTEP) ? left : MIN_SUBSTEP) : t;
		}

		/** The AC side: the output of each inverter from the voltage of its main bus, the I^2 R loss of the AC phase cable, and its DC power from the load and cable loss of its phase bus. */
		void UpdateInverters( void )
		{
			for (int k = 0; k < INVERTER_COUNT; k++)
			{
				Inverter& iv = inv[k];
				Load& l = load[iv.load];
				const double vdc = volt[N_MNA + iv.bus];
				l.on = iv.pwrOn;
				double vout = 0.0;
				if (iv.pwrOn && (vdc > INV_DROP_V)) vout = iv.vSet * ((vdc >= INV_REG_MIN) ? 1.0 : (vdc / INV_REG_MIN));
				iv.vOut = vout;
				const bool connected = iv.acOn && (vout > 1.0);
				if (connected && (iv.loadVA > 0.0))
				{
					const double pf = (iv.pf < 0.0) ? 0.0 : ((iv.pf > 1.0) ? 1.0 : iv.pf);
					const double r = (iv.rAc > 0.0) ? iv.rAc : 0.0;
					double i = iv.loadVA / vout;
					double vl = vout;
					if (r > 0.0)
					{
						// V_out^2 = (V_load + I * R_ac * cos(phi))^2 + (I * R_ac * sin(phi))^2 = V_load^2 + 2 * S * pf * R_ac + (S * R_ac / V_load)^2
						const double s = iv.loadVA;
						const double b = (vout * vout) - (2.0 * s * pf * r);
						const double sr = s * r;
						const double disc = (b * b) - (4.0 * sr * sr);
						if ((b > 0.0) && (disc >= 0.0))
						{
							vl = sqrt( 0.5 * (b + sqrt( disc )) );
							i = s / vl;
						}
						else
						{
							// voltage collapse on an extreme AC short/overload: linear load impedance matching at the nominal voltage
							const double zLoad = (vout * vout) / s;
							const double zTot = sqrt( (zLoad * zLoad) + (2.0 * zLoad * r * pf) + (r * r) );
							i = vout / zTot;
							vl = i * zLoad;
						}
					}
					iv.vLoad = vl;
					iv.iOut = i;
					iv.pCableLoss = i * i * r;
					// apparent power actually delivered at the load terminals (equals loadVA in the normal branch; lower in the impedance-collapse branch)
					const double sActual = iv.iOut * iv.vLoad;
					const double pAc = (sActual * pf) + iv.pCableLoss;
					l.power = (pAc / iv.eff) + iv.noLoad;
				}
				else
				{
					iv.vLoad = connected ? vout : 0.0;
					iv.iOut = 0.0;
					iv.pCableLoss = 0.0;
					l.power = iv.noLoad;
				}
				l.tolPower = 1.0;
			}
		}

		/** True if every load that runs keeps its minimum voltage at its terminals, and the loads in idx (just restarted) keep the margin of the restart as well. */
		bool LoadsHold( const int* idx, int n ) const
		{
			for (int k = 0; k < loadCount; k++)
			{
				const Load& l = load[k];
				if (!l.used || !l.on || l.tripped || l.dropped) continue;
				if (LoadTerminal( l, volt[l.node] ) < (l.vMin + l.tolVMin)) return false;
			}
			for (int i = 0; i < n; i++)
			{
				const Load& l = load[idx[i]];
				if (LoadTerminal( l, volt[l.node] ) < (l.vMin + l.tolVMin + LOAD_RESTART_MARGIN)) return false;
			}
			return true;
		}

		/**
		 * The electronics that dropped out for low voltage come back when the sources hold them: the restart is tried (the network is solved with the loads back) and kept only if every
		 * load keeps its voltage. A bus that cannot carry all the loads (a fuel cell that is not warm yet) did drop them, recover, restart them and drop them again, and so on (every lamp
		 * and display flashing); now it settles with the loads that it can carry (the first half of the list, then the first quarter...) and the others wait for the next try. [E] no document
	 * describes the early connection of a cell: the order of the list is the priority.
		 */
		void RestartLoads( const int* idx, int n )
		{
			double saved[NODE_COUNT];
			for (int i = 0; i < NODE_COUNT; i++) saved[i] = volt[i];
			for (int tryN = n; tryN >= 1; tryN /= 2)
			{
				for (int i = 0; i < tryN; i++)
				{
					load[idx[i]].dropped = false;
					load[idx[i]].underTime = 0.0;
				}
				UpdateInverters();// the inverters that come back draw their power in the trial
				const bool solved = Solve();
				if (solved && LoadsHold( idx, tryN ))
				{
					for (int i = tryN; i < n; i++) load[idx[i]].restartTime = 0.0;
					return;
				}
				for (int i = 0; i < tryN; i++) load[idx[i]].dropped = true;
				for (int i = 0; i < NODE_COUNT; i++) volt[i] = saved[i];
				UpdateInverters();
			}
			for (int i = 0; i < n; i++) load[idx[i]].restartTime = 0.0;
		}

		void Update( double dt )
		{
			int ready[MAX_LOADS];// the loads that are ready to restart
			int readyCount = 0;
			// fuel cells
			for (int k = 0; k < 3; k++)
			{
				FuelCell& f = fc[k];
				f.voltage = volt[N_FC1 + k];
				f.current = FcCurrent( f, f.voltage );
				if (f.on) f.runTime += dt;
				else f.offTime += dt;
				if (f.on && (f.fault != FC_FAULT_NONE)) f.faultTime += dt;
				// the heat of the stack and the temperature of the regulator follow the current of the step (first order, exact for the step)
				const double tIn = f.on ? (FcStackSteadyTemp( f, f.current ) - FC_STACK_F) : 0.0;
				if (f.on && !f.coolantFlow && (f.fault != FC_FAULT_COOLANT)) f.overheatF += (FcWasteHeat( f, f.current ) / FC_HEAT_CAP) * F_PER_K * dt;// no flow: the heat of the cell stays in its mass (the failed pump has its own term in FcStackTemp)
				else f.overheatF += (tIn - f.overheatF) * (1.0 - exp( -dt / FC_STACK_TAU ));
				const double regT = f.on ? FcRegulatorSteadyTemp( f.current ) : FC_REG_AMBIENT_F;
				f.regT += (regT - f.regT) * (1.0 - exp( -dt / FC_REG_TAU ));
				f.ampHours += f.current * dt / 3600.0;
				f.o2Used += f.current * FC_O2_PER_AMP * dt / 3600.0;
				f.h2Used += f.current * FC_H2_PER_AMP * dt / 3600.0;
				f.waterMade += f.current * (FC_O2_PER_AMP + FC_H2_PER_AMP) * dt / 3600.0;
			}
			for (int k = 0; k < BRANCH_COUNT; k++) br[k].current = BranchCurrent( br[k], volt[br[k].a], volt[br[k].b] );
			for (int k = 0; k < BRANCH_COUNT; k++) CableStep( br[k], dt );
			for (int k = 0; k < 27; k++)
			{
				AuxFeed& b = cntlBr[k];
				if (!b.closed || b.tripped || (b.iLimit <= 0.0)) continue;
				const double r = fabs( b.current ) / b.iLimit;
				if (r > PICKUP) b.heat += dt * ((r * r) - (PICKUP * PICKUP)) / b.iTau;
				else b.heat -= dt * PROTECTOR_COOL;
				if (b.heat < 0.0) b.heat = 0.0;
				if (b.heat >= 1.0) b.tripped = true;
			}
			// loads: current, protection device, brownout of the electronics
			for (int k = 0; k < loadCount; k++)
			{
				Load& l = load[k];
				const double v = volt[l.node];
				const bool active = l.on && (l.power > 0.0);// a motor that starts: the switch closes or its power rises from nothing
				if (active && !l.wasOn) l.onTime = 0.0;
				else if (l.onTime < 1.0e8) l.onTime += dt;
				l.wasOn = active;
				l.current = LoadCurrent( l, v );
				const double vt = LoadTerminal( l, v );
				if ((l.rated > 0.0) && !IsPriPlFeederLoad( k ))// PRI PL branch protection heat is updated from branch currents below
				{
					const double r = l.current / (l.rated * InrushFactor( l ));
					if (r > PICKUP) l.heat += dt * ((r * r) - (PICKUP * PICKUP)) / (l.tau * l.tolTau);
					else l.heat -= dt * PROTECTOR_COOL;
					if (l.heat < 0.0) l.heat = 0.0;
					if (l.heat >= 1.0) l.tripped = true;
				}
				if (l.on && !l.tripped)
				{
					const double vm = l.vMin + l.tolVMin;
					if (!l.dropped)
					{
						if (vt < vm)
						{
							l.underTime += dt;
							if (l.underTime >= LOAD_HOLD)
							{
								l.dropped = true;
								l.restartTime = 0.0;
							}
						}
						else
						{
							l.underTime = fmax( 0.0, l.underTime - (LOAD_HOLD_RECOVERY * dt) );
						}
					}
					else
					{
						if (vt >= (vm + LOAD_RESTART_MARGIN))
						{
							l.restartTime += dt;
							if (l.restartTime >= LOAD_RESTART_DELAY) ready[readyCount++] = k;
						}
						else
						{
							l.restartTime = 0.0;
						}
					}
				}
			}
			if (readyCount > 0) RestartLoads( ready, readyCount );
			// PRI PL contactor feeder I^2t protection from the real current through each contactor branch (parallel and tie currents included)
			for (int k = 0; k < 3; k++)
			{
				Load& pl = load[plPriLi[k]];
				const bool closed = br[BR_PL_FC3 + k].closed;
				const double cur = closed ? fabs( br[BR_PL_FC3 + k].current ) : 0.0;
				if (pl.tripped || (pl.rated <= 0.0)) continue;
				const double r = cur / pl.rated;
				if (r > PICKUP) pl.heat += dt * ( ( r * r ) - ( PICKUP * PICKUP ) ) / ( pl.tau * pl.tolTau );
				else pl.heat -= dt * PROTECTOR_COOL;
				if (pl.heat < 0.0) pl.heat = 0.0;
				if (pl.heat >= 1.0) { pl.tripped = true; priClosed[k] = false; br[BR_PL_FC3 + k].closed = false; }
			}
			// sensors of the AC buses
			for (int k = 0; k < INVERTER_COUNT; k++)
			{
				Inverter& iv = inv[k];
				AcBus& a = ac[iv.bus];
				if (!iv.acOn || (iv.vOut <= 1.0))
				{
					iv.overAcc = iv.underAcc = iv.ovl1Acc = iv.ovl2Acc = 0.0;
					continue;
				}
				iv.overAcc = (iv.vOut > a.overV) ? (iv.overAcc + dt) : 0.0;
				iv.underAcc = (iv.vOut < a.underV) ? (iv.underAcc + dt) : 0.0;
				iv.ovl1Acc = (iv.iOut > a.ovl1I) ? (iv.ovl1Acc + dt) : 0.0;
				iv.ovl2Acc = (iv.iOut > a.ovl2I) ? (iv.ovl2Acc + dt) : 0.0;
				const bool over = iv.overAcc >= a.overT;
				const bool ovl = (iv.ovl1Acc >= a.ovl1T) || (iv.ovl2Acc >= a.ovl2T);
				if (a.mode == AC_OFF) continue;
				if (over || (iv.underAcc >= a.underT)) a.voltageAlarm = true;
				if (ovl) a.overloadAlarm = true;
				if ((a.mode == AC_AUTO_TRIP) && (over || ovl))
				{
					iv.acOn = false;
					iv.latched = true;
				}
			}
		}
	};
}


#endif// _EPSMODEL_H_
