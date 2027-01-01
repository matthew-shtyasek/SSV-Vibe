// Electrical power system: ties the network model of EPSModel.h to the switches, talkbacks and loads of the vehicle, and writes the EPS log.
#include "PowerSystem.h"
#include <DiscreteBundleManager.h>
#include "PRSD.h"
#include "../Atlantis.h"
#include "../SSVOptions.h"
#include "../APU.h"
#include "../WSB.h"
#include "../CabinLighting.h"
#include "../RCSFeed.h"
#include "../RMS.h"
#include "../EPSItems.h"
#include "../GPCPower.h"
#include "../DisplayPower.h"
#include "../dps/SimpleMDM.h"
#include "../dps/SimpleGPCSystem.h"
#include "../dps/MasterTimingUnit.h"
#include "../vc/AftWallLines.h"
#include "../ParameterValues.h"
#include "../../T0UmbilicalReference.h"
#include <OrbiterAPI.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdarg>
#include <cstdlib>
#include <cstring>


using namespace epslines;
using namespace epsmodel;


namespace eps
{
	// Consumers. The power of each group is the mean power of the equipment in the mission of Spacelab 1 (NTRS 19760025144, table 4.1-II: kWh of the equipment
	// over the 166 hours that the average of 22.4 kW of the three cells and the 3719 kWh at the terminals give), without the payload; the items that the
	// Crew Operations Manual (USA007587) gives by unit are used by unit: each GPC 560 W (the table gives 3.6 GPCs on average), each MDM under 80 W, each
	// modular/mass memory unit 83 W, each hydraulic circulation pump 2.4 kW (one at a time), the lighting of the cockpit 1 to 2 kW with all the lights on.
	// The heaters (thermal control, cryogenic) are their mean power until their systems are modeled. See EPS_PARAMS.md.
	namespace loads
	{
		struct Group {const char* name; double w;};
		// on the main buses (a third on each)
		inline constexpr Group DC_GROUPS[] = {
			{"TCS HEATERS", 2100.0},// 349 kWh
			{"POWER DISTRIBUTORS", 150.0},// 200 kWh, of which 1053 W are the no-load loss of the nine inverters (modeled in them)
			{"CRYO HEATERS", 1160.0},// 193 kWh, 5 tank sets
			{"OFI", 1050.0 - 307.0 - 31.0},// 174 kWh, operational flight instrumentation, without the seven instrumentation MDMs (307 W, itemized as MDM loads) and the 31 W MTU (item 04090010, itemized as LK_MTU on its ESS feeds)
			// (the CRTs, 610 W, 102 kWh, are loads of their own: the display units of the old cockpit or the IDPs and MDUs of the glass cockpit, DisplayPower.h)
			{"COMMUNICATIONS", 490.0},// 82 kWh, Ku-band and S-band
			{"REACTION JET DRIVERS", 200.0},// 33 kWh
			{"OTHER D&C", 64.0},// 38 kWh less the two memory units
			{"SMALL COMPONENTS", 240.0}// 40 kWh
		};
		// each GPC (CPU and IOP) by its mode: JSC-12561 (1980, AP-101B): CPU 313/308/246 W and IOP 340/313/313 W in RUN, STANDBY, HALT; the COM (AP-101S) gives 560 W
		inline constexpr double GPC_RUN_W = 313.0 + 340.0;
		inline constexpr double GPC_STBY_W = 308.0 + 313.0;
		inline constexpr double GPC_HALT_W = 246.0 + 313.0;
		inline constexpr double GPC_SLEEP_W = 56.0;// sleep mode: 56 W instead of 560 W (DPS Workbook USA005350, 2.1.1)
		inline constexpr int GPC_COUNT = 5;// each is on when its switch GPC POWER (panel O6) is ON; the 338 kWh of the table are 3.6 on average over the mission
		inline constexpr double CNTL_LOGIC_W = 15.0;// [W] [E] D&C switch and relay control logic on one control bus (control buses supply no operational system loads, JSC 3.3.1.3)
		inline constexpr double MEC_AVG_W = 84.0;// [W] JSC-12561 06030100 / 06030200 MEC #1/#2 average
		inline constexpr double TWO_CELL_LIMIT_W = 18000.0;// with a fuel cell lost the crew brings the load of the vehicle under this (the 18 kW rule of the powerdown, PLAN 16.1)
		inline constexpr double TWO_CELL_HOLD_S = 60.0;// [s] over the limit before the event of the log
		inline constexpr double MDM_MAX_W = 80.0;// each MDM takes less than this (COM 2.6); the power of each is a constant of its class (JSC-12561), the load is sized by this
		inline constexpr const char* MDM_IDS[] = {"FF1", "FF2", "FF3", "FF4", "FA1", "FA2", "FA3", "FA4", "OF1", "OF2", "OF3", "OF4", "OA1", "OA2", "OA3", "PF1", "PF2"};// the MDMs: the subsystems SimpleMDM_<id>
		inline constexpr double MMU_W = 83.0;// each, COM 2.6: two units on MNA and MNB
		inline constexpr double MTU_W = 31.0;// MTU in operation (JSC-12561 item 04090010 "MTU - OPER", 31.0 W), on ESS 1BC / ESS 2CA
		inline constexpr double GPS_RCVR_W = 80.0;// each GPS receiver/processor, JSC-12561 (items 02500100 and 02500200): on from the power transfer to the end of the mission
		inline constexpr double GPS_PREAMP_W = 2.0;// each preamplifier (item 02510300 and 02510400)
		inline constexpr double CIRC_PUMP_W = 2400.0;// each hydraulic circulation pump, COM 2.1
		inline constexpr double ESSENTIAL_W = 100.0;// [E] control on each essential bus
		inline constexpr double APU_W = 250.0;// [E] controller, fuel pump and heaters of a running APU
		inline constexpr double APU_RATED_A = 20.0;
		inline constexpr double APU_RUNNING_PCT = 10.0;// speed from which it counts as running
		// AC equipment, mean power at its terminals, shared by the nine phases: Freon pumps 194 kWh, avionics fans 134, cabin fan 105, water pumps 58, ECLSS 74
		inline constexpr double AC_EQUIPMENT_W = 1170.0 + 810.0 + 630.0 + 350.0 + 450.0;
		inline constexpr double FCP_AC_W = 670.0 / 3.0;// per cell: the operation of the cell (112 kWh), its pumps are three-phase
		inline constexpr double VALVE_VA = 50.0;// [E] per phase for each OMS/RCS valve that moves (three-phase motor)
		// [E] 35 W comes from JSC-12561, table A-II, IDs 02010100 and 02010200 (earlier B&W monitors).
		// Use as proxy for CTVM until color-monitor power measurements are available. Equal fixed and
		// brightness-dependent shares are an engineering estimate, normalized at the default 0.8.
		inline constexpr double CCTV_NOMINAL_W = 35.0;
		inline constexpr double CCTV_NOMINAL_BRIGHTNESS = 0.8;
		inline constexpr double LIGHT_FLOOD_W = 1100.0;// the floodlights all on; with the panel lights 1.5 kW (COM: 1 to 2 kW)
		inline constexpr double LIGHT_PANEL_W = 400.0;// panel, instrument and annunciator lights at the full level of their knobs
		inline constexpr double PF_BASE = 0.9;
		// share of the phases (rows: AC1, AC2, AC3; columns: A, B, C) in the equipment of the AC buses: the currents of the example of SM SYS SUMM 1 (COM 2.8: A 4.3 6.3 2.1, B 5.5 6.6 2.2, C 3.1 5.0 3.2) over their mean 4.2556 A
		inline constexpr double AC_PHASE_WEIGHT[3][3] = {{4.3 / 4.2556, 5.5 / 4.2556, 3.1 / 4.2556}, {6.3 / 4.2556, 6.6 / 4.2556, 5.0 / 4.2556}, {2.1 / 4.2556, 2.2 / 4.2556, 3.2 / 4.2556}};
		inline constexpr double PF_PUMP = 0.8;
		inline constexpr double CIRC_MIN_V = 20.0;// [V] [E] the motor of the circulation pump does not turn below this voltage; its speed follows the voltage over 28 V
		inline constexpr double FC_HEATER_MIN_V = 10.0;// [V] [E] the startup heaters are resistive: they work down to a low voltage
		inline constexpr double START_HOLD = 3.5;// [s] the START switch is held until the pump of the coolant shows its pressure: "approximately 3 to 4 seconds" (COM 2.8)
		inline constexpr double STARVE_TIME = 5.0;// [s] [E] a running cell with a reactant valve closed
		inline constexpr double PUMP_LOST_TIME = FC_COOLANT_DEAD_TIME;// [s] "if the coolant pump fails the fuel cell exceeds its limits in 6 minutes" (JSC 2.4.10)
		inline constexpr double LB2KG = 0.45359237;
		inline constexpr double FAULT_COOLANT_SHARE = 0.4;// share of the coolant pump among the failures at random; the rest is the H2 pump (STS-2)
		inline constexpr double LOG_PERIOD = 10.0;// [s] of simulated time
		inline constexpr double LOG_LOAD_PERIOD = 60.0;
	}

	PowerSystem::PowerSystem( AtlantisSubsystemDirector* _director ):AtlantisSubsystem( _director, "EPS" ),
		first( true ), tolApplied( false ), tolOn( false ), tolLogged( false ), tolScale( 1.0 ), tolSeed( 0 ), lightFactor( 1.0 ), logTime( -1.0e9 ), logLoadTime( -1.0e9 ),
		prevUndervolts( false ), prevSmAlert( false ), prevConverged( true )
	{
		for (int k = 0; k < SW_LINES; k++) swPrev[k] = false;
		for (int k = 0; k < 3; k++) { acItemW[k] = 0.0; acItemStartVa[k] = 0.0; }
		for (int k = 0; k < epsitems::ITEM_COUNT; k++) { acMotorTime[k] = 0.0; acMotorWasOn[k] = false; }
		for (int k = 0; k < 3; k++)
		{
			tieSwitch[k] = false;
			reacClosedTime[k] = pumpLostTime[k] = 0.0;
			prevO2[k] = prevH2[k] = 0.0;
			prevFcOn[k] = true;
			prevReac[k] = true;
			startHold[k] = 0.0;
			prevStartHeld[k] = false;
			prevAcVoltage[k] = prevAcOverload[k] = false;
		}
		for (int k = 0; k < MAX_LOADS; k++) prevTripped[k] = prevDropped[k] = false;
		for (int k = 0; k < INVERTER_COUNT; k++) prevAcOn[k] = prevLatched[k] = false;
		for (int k = 0; k < BRANCH_COUNT; k++) prevBr[k] = false;

		for (int g = 0; g < 4; g++) prevPlSwitchKey[g] = -99;
		for (int k = 0; k < MAX_LOADS; k++) loadSwPrev[k] = true;
		for (int k = 0; k < 3; k++) circLoad[k] = -1;
		for (auto& kind : protectedLoad) for (int& index : kind) index = -1;

		BuildConsumers();

		// the orbiter as the scenarios leave it: the cells running and ready, connected to their buses, the inverters on, the ties open
		model.StartNominal();
		for (int k = 0; k < INVERTER_COUNT; k++) model.inv[k].pwrOn = model.inv[k].acOn = true;
		for (int b = 0; b < AC_BUS_COUNT; b++)
			for (int p = 0; p < 3; p++) model.SetAcLoad( b, p, loads::AC_EQUIPMENT_W / (INVERTER_COUNT * loads::PF_BASE), loads::PF_BASE );
		model.Settle( 30 );
	}

	void PowerSystem::BuildConsumers( void )
	{
		static const char* BUS[3] = {"MNA", "MNB", "MNC"};
		static const char* ESS[3] = {"ESS1BC", "ESS2CA", "ESS3AB"};
		auto add = [this]( const std::string& what, int node, double w, double rated, int kind, int unit ) -> int
		{
			const int i = model.AddLoad( node, w, rated );
			if (i < 0) return -1;
			// the feeder of the load: [E] the drop at its design current is the same for all (cable, connectors, contacts); the design power is the nominal one,
			// the largest of the phases for an item (700 W when the item has only a rule)
			double design = (rated * epsmodel::FEED_DESIGN_V > w) ? (rated * epsmodel::FEED_DESIGN_V) : w;
			if (kind == LK_ITEM)
			{
				design = 0.0;
				for (int ph = 0; ph < epsitems::PH_COUNT; ph++)
					if (epsitems::ITEMS[unit].w[ph] > design) design = epsitems::ITEMS[unit].w[ph];
				if (design <= 0.0) design = 700.0;
			}
			if (design < 100.0) design = 100.0;
			// the protection of the load (RPC, fuse or breaker): the standard size above the design current with a margin, unless the load already has one; the loads
			// whose power follows a rule that is not bounded by the table (the motors of the arm) are left without
			bool bounded = true;
			if (kind == LK_ITEM) bounded = (epsitems::ITEMS[unit].rule != epsitems::R_RMS_MOTORS);
			if (bounded && (model.load[i].rated <= 0.0))
			{
				const double need = (design / epsmodel::FEED_DESIGN_V) * epsmodel::PROTECT_MARGIN;
				double size = epsmodel::PROTECT_SIZES[(sizeof( epsmodel::PROTECT_SIZES ) / sizeof( epsmodel::PROTECT_SIZES[0] )) - 1];
				for (double s : epsmodel::PROTECT_SIZES)
					if (s >= need)
					{
						size = s;
						break;
					}
				model.load[i].rated = size;
			}
			model.load[i].rFeed = epsmodel::FEED_DROP_V / (design / epsmodel::FEED_DESIGN_V);
			// the motor of the circulation pump starts with a current several times the steady one [E]
			if (kind == LK_CIRC)
			{
				model.load[i].inrushK = epsmodel::MOTOR_INRUSH_K;
				model.load[i].inrushTau = epsmodel::MOTOR_INRUSH_TAU;
			}
			Consumer c;
			c.index = i;
			c.kind = kind;
			c.unit = unit;
			c.name = what;
			c.nominalW = model.load[i].power;
			consumers.push_back( c );
			if (EquipmentBranch( kind ) && (unit >= 0) && (unit < PROTECTED_UNITS)) protectedLoad[kind][unit] = i;
			return i;
		};
		for (const loads::Group& g : loads::DC_GROUPS)
			for (int b = 0; b < 3; b++)
			{
				// TV monitors belong to communications; retain the nominal budget on each main bus.
				const double tv = (b < 2 && strcmp( g.name, "COMMUNICATIONS" ) == 0) ? loads::CCTV_NOMINAL_W : 0.0;
				const int kind = (strcmp( g.name, "REACTION JET DRIVERS" ) == 0) ? LK_RG : ((strcmp( g.name, "COMMUNICATIONS" ) == 0) ? LK_COMM : LK_FIXED);
				add( std::string( g.name ) + " " + BUS[b], N_MNA + b, g.w / 3.0 - tv, 0.0, kind, b );
			}
		for (int b = 0; b < 3; b++)
		{
			char n[48];
			sprintf_s( n, sizeof( n ), "APU %d", b + 1 );
			add( n, N_MNA + b, loads::APU_W, loads::APU_RATED_A, LK_APU, b );
			sprintf_s( n, sizeof( n ), "CONTROL %s", ESS[b] );
			add( n, N_ESS1BC + b, loads::ESSENTIAL_W, 0.0, LK_FIXED, b );
			sprintf_s( n, sizeof( n ), "HYD CIRC PUMP %d", b + 1 );
			circLoad[b] = add( n, N_MNA + b, loads::CIRC_PUMP_W, 0.0, LK_CIRC, b );
		}
		for (int g = 0; g < loads::GPC_COUNT; g++)
		{
			char n[16];
			sprintf_s( n, sizeof( n ), "GPC %d", g + 1 );
			add( n, N_MNA + (g % 3), loads::GPC_RUN_W, 0.0, LK_GPC, g );
		}
		// the avionics of the ascent and of the entry: a third on each main bus, on by the phase of the major mode (epsitems::PHASE_AVIONICS_W); the protection is sized by the largest phase
		double phaseMaxW = 0.0;
		for (double w : epsitems::PHASE_AVIONICS_W)
			if (w > phaseMaxW) phaseMaxW = w;
		for (int b = 0; b < 3; b++)
		{
			char n[40];
			sprintf_s( n, sizeof( n ), "ASCENT AND ENTRY AVIONICS %s", BUS[b] );
			add( n, N_MNA + b, phaseMaxW / 3.0, 0.0, LK_PHASE, b );
		}
		// each MDM (17) has two power inputs; every input is a load on the main bus that feeds it, with half of the power of the MDM (all of it when the other input is lost)
		for (int d = 0; d < MDM_COUNT; d++)
			for (int in = 0; in < 2; in++)
			{
				char n[32];
				sprintf_s( n, sizeof( n ), "MDM %s INPUT %d", loads::MDM_IDS[d], in + 1 );
				add( n, N_MNA, loads::MDM_MAX_W, 0.0, LK_MDM, (d * 2) + in );
			}
		for (int k = 0; k < MDM_COUNT * 2; k++) mdmBus[k] = -1;
		// the equipment by position (EPSItems.h): [E] the bus of each item is chosen in turn, the baseline does not say it
		for (int k = 0; k < epsitems::ITEM_COUNT; k++)
		{
			if (epsitems::ITEMS[k].ac) continue;// the AC items are added to the phases of the buses
			add( epsitems::ITEMS[k].name, N_MNA + (k % 3), 1.0, 0.0, LK_ITEM, k );
		}
		// the displays by the flight: the old cockpit has four display units with their CRTs (the 610 W of the table of Spacelab 1), the glass cockpit four IDPs and eleven MDUs [E]
		glassCockpit = STS()->HasGlassCockpit();
		for (int i = 0; i < displaypower::IDP_COUNT; i++)
		{
			char n[32];
			sprintf_s( n, sizeof( n ), glassCockpit ? "IDP %d" : "DEU/CRT %d", i + 1 );
			add( n, N_MNA + displaypower::IDP_MAIN_BUS[i], glassCockpit ? displaypower::IDP_W : displaypower::CRT_UNIT_W, 0.0, LK_IDP, i );
		}
		if (glassCockpit)
		{
			for (int i = 0; i < displaypower::MDU_COUNT; i++)
			{
				char n[32];
				sprintf_s( n, sizeof( n ), "MDU %d", i + 1 );
				add( n, N_MNA + displaypower::MDU_MAIN_BUS[i], displaypower::MDU_W, 0.0, LK_MDU, i );
			}
			// the ADCs of the glass cockpit: 1A and 2A on main A (breaker R14 ADC 1A/2A), 1B and 2B on main B (breaker R14 ADC 1B/2B)
			add( "ADC 1A/2A MNA", N_MNA, displaypower::ADC_GROUP_W, 0.0, LK_ADC, 0 );
			add( "ADC 1B/2B MNB", N_MNB, displaypower::ADC_GROUP_W, 0.0, LK_ADC, 1 );
		}
		// the master timing unit: two redundant feeds from ESS 1BC and ESS 2CA via the O13 breakers MTU A and MTU B (31 W total)
		add( "MTU A ESS 1BC", N_ESS1BC, loads::MTU_W, 0.0, LK_MTU, 0 );
		add( "MTU B ESS 2CA", N_ESS2CA, loads::MTU_W, 0.0, LK_MTU, 1 );
		add( "MMU 1 MNA", N_MNA, loads::MMU_W, 0.0, LK_MMU, 0 );
		add( "MMU 2 MNB", N_MNB, loads::MMU_W, 0.0, LK_MMU, 1 );
		// the GPS (panel A13): the receivers by their switches on a bus [E] (the baseline does not say which), the preamplifiers on the bus that the switch selects
		add( "GPS RCVR/PROC ASY 1", N_MNA + vc::aftlines::A13_RCV_BUS[0], loads::GPS_RCVR_W, 0.0, LK_GPS, 0 );
		add( "GPS RCVR/PROC ASY 2", N_MNA + vc::aftlines::A13_RCV_BUS[1], loads::GPS_RCVR_W, 0.0, LK_GPS, 1 );
		add( "GPS PREAMP ELECT UC", N_MNA, loads::GPS_PREAMP_W, 0.0, LK_GPS, 2 );
		add( "GPS PREAMP ELECT LC", N_MNC, loads::GPS_PREAMP_W, 0.0, LK_GPS, 3 );
		// the internal load of the start of a cell (JSC-12770 2.4.12: 6 kW): the startup heaters and the pumps take it from the cell itself, at its terminals, while the stack is heated
		for (int k = 0; k < 3; k++)
		{
			const int i = model.AddLoad( N_FC1 + k, epsmodel::FC_START_INTERNAL_W, 0.0, loads::FC_HEATER_MIN_V );
			if (i < 0) continue;
			model.load[i].on = false;
			Consumer c;
			c.index = i;
			c.kind = LK_FC_HEATER;
			c.unit = k;
			char n[40];
			sprintf_s( n, sizeof( n ), "FC%d STARTUP HEATERS", k + 1 );
			c.name = n;
			consumers.push_back( c );
		}
		add( "CCTV MONITOR 1", N_MNA, loads::CCTV_NOMINAL_W, 0.0, LK_CCTV, 0 );
		add( "CCTV MONITOR 2", N_MNB, loads::CCTV_NOMINAL_W, 0.0, LK_CCTV, 1 );

		// power drawn by the control-bus feeds from each main bus (accounting loads driven by the solved CNTL feed currents, no fixed fictitious draw)
		static const char* const CNM[3] = {"MNA", "MNB", "MNC"};
		for (int b = 0; b < 3; b++)
		{
			const std::string nm = std::string( "CNTL FEEDS " ) + CNM[b];
			const int i = model.AddLoad( N_MNA + b, 45.0, 0.0 );
			if (i >= 0)
			{
				model.load[i].rFeed = 0.0;
				Consumer c;
				c.index = i;
				c.kind = LK_CNTLD;
				c.unit = b;
				c.name = nm;
				c.nominalW = 45.0;
				consumers.push_back( c );
			}
		}
		// MEC 1 and 2 average power (JSC-12561 06030100 / 06030200), fed by main buses A and B [E] and switched by O17 MEC 1/2
		add( "MEC 1", N_MNA, loads::MEC_AVG_W, 0.0, LK_MEC, 0 );
		add( "MEC 2", N_MNB, loads::MEC_AVG_W, 0.0, LK_MEC, 1 );
		// SRB electrical buses (to SRB separation): JSC-12561 section 16 items; halves on SRB A and SRB B are an estimate [E]
		// MDMs: 16010100 (twin 16010200 [E]), 16010200, 16010300, 16010400 = 52 W each; RGA run: 16030100/16030400 18 W each;
		// HPU APU controllers 16180100..16180400 12 W each; FSM valves 16220100..4 26 W; fuel shutoff valves 16230100..4 42 W; fuel control valves 16240100..4 42 W at 65% duty (JSC usage text)
		add( "SRB MDM LL1", N_MNA, 52.0, 0.0, LK_SRB, 0 );
		add( "SRB MDM LL2", N_MNA, 52.0, 0.0, LK_SRB, 0 );
		add( "SRB MDM LR1", N_MNB, 52.0, 0.0, LK_SRB, 1 );
		add( "SRB MDM LR2", N_MNB, 52.0, 0.0, LK_SRB, 1 );
		for (int b = 0; b < 2; b++)
		{
			const int node = N_MNA + b;
			const char* side = b == 0 ? "SRB A" : "SRB B";
			char n[40];
			sprintf_s( n, sizeof( n ), "%s HPU CNTLR 1", side ); add( n, node, 12.0, 0.0, LK_SRB, b );
			sprintf_s( n, sizeof( n ), "%s HPU CNTLR 2", side ); add( n, node, 12.0, 0.0, LK_SRB, b );
			sprintf_s( n, sizeof( n ), "%s FSM VALVES", side ); add( n, node, 2.0 * 26.0, 0.0, LK_SRB, b );
			sprintf_s( n, sizeof( n ), "%s FUEL SOV", side ); add( n, node, 2.0 * 42.0, 0.0, LK_SRB, b );
			sprintf_s( n, sizeof( n ), "%s FUEL CTL VLV", side ); add( n, node, 2.0 * 42.0 * 0.65, 0.0, LK_SRB, b );
			sprintf_s( n, sizeof( n ), "%s RGA RUN", side ); add( n, node, 2.0 * 18.0, 0.0, LK_SRB, b );
		}
		// ET electrical interface loads from the main buses until ET separation: MPS ET-dependent valve solenoids (JSC-12561 20110100, 20120100, 20130100, 39 W each to MECO+7 s)
		add( "ET MPS INTERFACE VALVES", N_MNB, 3.0 * 39.0, 0.0, LK_ET, 0 );
		loadName.resize( MAX_LOADS );
		for (const Consumer& c : consumers) loadName[c.index] = c.name;
		static const char* const PL_LOAD_NAME[7] = {"PL PRI FC 3", "PL PRI MNB", "PL PRI MNC", "AFT PL B", "AFT PL C", "AUX PL", "CABIN PL"};
		for (int k = 0; k < 7; k++) loadName[model.InterfaceLoadIndex( k )] = PL_LOAD_NAME[k];
		loadName[model.PriPlBusLoadIndex()] = "PAYLOAD PRI";
		for (int k = 0; k < INVERTER_COUNT; k++)
		{
			char n[32];
			sprintf_s( n, sizeof( n ), "INVERTER AC%d phase %c", (k / 3) + 1, 'A' + (k % 3) );
			loadName[model.inv[k].load] = n;
		}
	}

	void PowerSystem::Realize()
	{
		for (int b = 0; b < SW_BUNDLES; b++)
		{
			char name[32];
			sprintf_s( name, sizeof( name ), "%s%d", SW_BUNDLE_NAME, b );
			discsignals::DiscreteBundle* pBundle = BundleManager()->CreateBundle( name, LINES_PER_BUNDLE );
			for (int l = 0; l < LINES_PER_BUNDLE; l++)
				if (((b * LINES_PER_BUNDLE) + l) < SW_LINES) sw[(b * LINES_PER_BUNDLE) + l].Connect( pBundle, l );
		}
		for (int b = 0; b < TB_BUNDLES; b++)
		{
			char name[32];
			sprintf_s( name, sizeof( name ), "%s%d", TB_BUNDLE_NAME, b );
			discsignals::DiscreteBundle* pBundle = BundleManager()->CreateBundle( name, LINES_PER_BUNDLE );
			for (int l = 0; l < LINES_PER_BUNDLE; l++)
				if (((b * LINES_PER_BUNDLE) + l) < TBL_LINES) tb[(b * LINES_PER_BUNDLE) + l].Connect( pBundle, l );
		}
		for (int g = 0; g < 5; g++)
		{
			char name[16];
			sprintf_s( name, sizeof( name ), "O6_GPC%d", g + 1 );
			discsignals::DiscreteBundle* pg = BundleManager()->CreateBundle( name, 16 );
			gpcPower[g].Connect( pg, 0 );
			gpcHalt[g].Connect( pg, 4 );
			gpcRun[g].Connect( pg, 5 );
			gpcSleep[g].Connect( pg, 9 );
		}
		discsignals::DiscreteBundle* pDisplays = BundleManager()->CreateBundle( "C2_A12A1_A12A2_IDP", 14 );
		for (int i = 0; i < displaypower::IDP_COUNT; i++) idpSwitch[i].Connect( pDisplays, static_cast<unsigned short>(i) );
		pDisplays = BundleManager()->CreateBundle( "R14_MDU_CB", 16 );
		for (int i = 0; i < displaypower::MDU_COUNT; i++) mduBreaker[i].Connect( pDisplays, static_cast<unsigned short>(i) );
		pDisplays = BundleManager()->CreateBundle( displaypower::MDU_KNOB_BUNDLE, 16 );
		for (int i = 0; i < displaypower::MDU_COUNT; i++) mduKnobOff[i].Connect( pDisplays, static_cast<unsigned short>(i) );
		pDisplays = BundleManager()->CreateBundle( displaypower::ADC_BREAKER_BUNDLE, 16 );
		pDisplays->SetDiscrete( 0, 28.0f );
		pDisplays->SetDiscrete( 1, 28.0f );
		for (int i = 0; i < 2; i++) adcCb[i].Connect( pDisplays, static_cast<unsigned short>(i) );
		pDisplays = BundleManager()->CreateBundle( dps::MTU_BREAKER_BUNDLE, 16 );
		pDisplays->SetDiscrete( 0, 28.0f );
		pDisplays->SetDiscrete( 1, 28.0f );
		for (int i = 0; i < 2; i++) mtuCb[i].Connect( pDisplays, static_cast<unsigned short>(i) );
		discsignals::DiscreteBundle* pMmu = BundleManager()->CreateBundle( "MMU_POWER", 16 );
		for (int m = 0; m < 2; m++) mmuPower[m].Connect( pMmu, m );
		discsignals::DiscreteBundle* pCirc = BundleManager()->CreateBundle( vc::aftlines::A12_CIRC_PUMPS, 16 );
		circPanel.Connect( pCirc, vc::aftlines::A12_CIRC_PANEL );
		for (int p = 0; p < 3; p++)
		{
			circUp[p].Connect( pCirc, vc::aftlines::A12_CIRC_UP + (2 * p) );
			circDown[p].Connect( pCirc, vc::aftlines::A12_CIRC_DOWN + (2 * p) );
		}
		discsignals::DiscreteBundle* pGps = BundleManager()->CreateBundle( vc::aftlines::A13_GPS, 16 );
		for (int l = 0; l < 12; l++) gpsLine[l].Connect( pGps, l );
		discsignals::DiscreteBundle* pHeat = BundleManager()->CreateBundle( vc::aftlines::A12_APU_HEATERS, 16 );
		for (int l = 0; l < 6; l++) apuHeater[l].Connect( pHeat, vc::aftlines::A12_TANK_AUTO + l );
		discsignals::DiscreteBundle* pCw = BundleManager()->CreateBundle( "EPS_CW", 16 );
		for (int l = 0; l < 15; l++) cwOut[l].Connect( pCw, l );
		pCw = BundleManager()->CreateBundle( "F9_SEL1", 16 );
		for (int l = 0; l < 9; l++) meterSel1[l].Connect( pCw, l );
		pCw = BundleManager()->CreateBundle( "F9_SEL2", 16 );
		for (int l = 0; l < 10; l++) meterSel2[l].Connect( pCw, l );
		pCw = BundleManager()->CreateBundle( "PanelO2", 16 );
		stackSel[0].Connect( pCw, 0 );
		stackSel[1].Connect( pCw, 1 );
		stackMeter.Connect( pCw, 7 );
		pCw = BundleManager()->CreateBundle( "EPS_METERS", 16 );
		for (int l = 0; l < 3; l++) meterOut[l].Connect( pCw, l );
		pCw = BundleManager()->CreateBundle( "EPS_CW2", 16 );
		for (int l = 0; l < 3; l++) cwPump[l].Connect( pCw, l );
		for (int l = 0; l < 3; l++) cwStack[l].Connect( pCw, 3 + l );
		pCw = BundleManager()->CreateBundle( "EPS_MAIN_LOST", 16 );
		for (int l = 0; l < 3; l++) mainLost[l].Connect( pCw, l );
		for (int l = 0; l < 3; l++) essLost[l].Connect( pCw, gpcpower::ESS_LOST_FIRST_LINE + l );
		discsignals::DiscreteBundle* pFlood = BundleManager()->CreateBundle( "PLB_LIGHTS", 16 );
		for (int l = 0; l < 10; l++) floodLine[l].Connect( pFlood, l );
		discsignals::DiscreteBundle* pPrsd = BundleManager()->CreateBundle( "PRSD_ValvePositions", 16 );
		pCw = BundleManager()->CreateBundle( "O17_MEC", 2 );
		mecSwitch[0].Connect( pCw, 0 );
		mecSwitch[1].Connect( pCw, 1 );
		for (int k = 0; k < 3; k++)
		{
			reacO2[k].Connect( pPrsd, 4 + k );
			reacH2[k].Connect( pPrsd, 7 + k );
		}
	}

	bool PowerSystem::Edge( int line ) const
	{
		return sw[line].IsSet() && !swPrev[line];
	}

	bool PowerSystem::PumpsWork( int cell ) const
	{
		return (model.LivePhases( cell ) >= 2) && (model.fc[cell].fault != FC_FAULT_COOLANT);
	}

	void PowerSystem::ApplyTolerances( void )
	{
		const disp::Mode dm = STS()->GetEPSDispersion();
		const uint64_t seed = STS()->GetToleranceSeed();
		if (tolApplied && (tolOn == dm.tolerances) && (tolScale == dm.scale) && (tolSeed == seed)) return;
		tolApplied = true;
		tolOn = dm.tolerances;
		tolScale = dm.scale;
		tolSeed = seed;
		model.ApplyTolerances( seed, dm );
	}

	void PowerSystem::FailFuelCell( int cell, int fault )
	{
		if ((cell < 0) || (cell > 2)) return;
		FuelCell& f = model.fc[cell];
		f.fault = fault;
		f.faultTime = 0.0;
		Event( oapiGetSimTime(), "FC%d FAULT %s", cell + 1, (fault == FC_FAULT_H2PUMP) ? "H2 pump/water separator failed: the cell floods and must be shut down in about 7 minutes (the load shifts to the other cells)" :
			((fault == FC_FAULT_COOLANT) ? "coolant pump failed: the cell overheats in 6 minutes unless it is shut down" : "cleared") );
	}

	void PowerSystem::SetPowerdownGroup( int group, bool on )
	{
		if ((group < 0) || (group > 2)) return;
		if (on)
		{
			pdGroups |= (1 << group);
			if (group > 0) pdGroups |= 1;// Groups B and C are only implemented after Group A (Willsey & Bailey)
		}
		else
		{
			pdGroups &= ~(1 << group);
			if (group == 0) pdGroups = 0;// clearing A backs out its dependent powerdowns
		}
	}

	void PowerSystem::ReadSwitches( double simt )
	{
		if (first)
		{
			for (int l = 0; l < SW_LINES; l++) swPrev[l] = sw[l].IsSet();
			first = false;
		}
		static const char* CELL[3] = {"A", "B", "C"};
		// the EPS switches are fed by the essential buses (COM 2.8: "essential buses supply power to switches that are necessary to restore power to a failed main DC or AC bus"): with none of them alive
		// a switch does nothing (the momentary command is lost, the contactor and its talkback stay where they were)
		const bool control = AnyEssentialBusPowered();
		// the power contactors and bus ties of bus k are also operated through control bus group k (AB for A, BC for B, CA for C [E]): if all three CNTL buses of the group are out, they lose control
		bool ctrlBus[3];
		for (int k = 0; k < 3; k++) ctrlBus[k] = control && model.ControlGroupPowered( k );
		for (int k = 0; k < 3; k++)
		{
			if (Edge( SW_FCBUS_ON + k ))
			{
				if (ctrlBus[k]) model.br[BR_FC_MAIN + k].closed = true;
				Event( simt, "SWITCH FC/MAIN BUS %s ON%s", CELL[k], ctrlBus[k] ? "" : ": no control power, nothing moves" );
			}
			if (Edge( SW_FCBUS_OFF + k ))
			{
				if (ctrlBus[k]) model.br[BR_FC_MAIN + k].closed = false;
				Event( simt, "SWITCH FC/MAIN BUS %s OFF%s", CELL[k], ctrlBus[k] ? "" : ": no control power, nothing moves" );
			}
			if (Edge( SW_TIE_ON + k ))
			{
				if (ctrlBus[k]) tieSwitch[k] = true;
				Event( simt, "SWITCH MN BUS TIE %s ON%s", CELL[k], ctrlBus[k] ? "" : ": no control power, nothing moves" );
			}
			if (Edge( SW_TIE_OFF + k ))
			{
				if (ctrlBus[k]) tieSwitch[k] = false;
				Event( simt, "SWITCH MN BUS TIE %s OFF%s", CELL[k], ctrlBus[k] ? "" : ": no control power, nothing moves" );
			}
			// the inverters of AC bus k+1: the control power of each phase is its AC CONTR circuit breaker
			for (int p = 0; p < 3; p++)
			{
				const int i = (3 * k) + p;
				const bool cb = Level( CB_AC_CONTR + i );
				Inverter& iv = model.inv[i];
				// the switches INV PWR and INV/AC BUS need the control power of the breaker AC CONTR (COM 2.8): once the AC power is established the breakers are opened,
				// so that no switch (or its failure) can disconnect the bus by mistake; an open breaker does not stop the inverter, it makes the switches useless
				if (cb && control)
				{
					if (Edge( SW_INVPWR_ON + k )) iv.pwrOn = true;
					if (Edge( SW_INVPWR_OFF + k )) iv.pwrOn = false;
					if (Edge( SW_INVAC_ON + k ) && !iv.latched) iv.acOn = true;
					if (Edge( SW_INVAC_OFF + k )) iv.acOn = false;
				}
			}
			if (Edge( SW_INVPWR_ON + k )) Event( simt, "SWITCH INV PWR %d ON", k + 1 );
			if (Edge( SW_INVPWR_OFF + k )) Event( simt, "SWITCH INV PWR %d OFF", k + 1 );
			if (Edge( SW_INVAC_ON + k )) Event( simt, "SWITCH INV/AC BUS %d ON%s", k + 1, model.inv[3 * k].latched ? " (tripped: the sensor must be cycled to OFF first)" : "" );
			if (Edge( SW_INVAC_OFF + k )) Event( simt, "SWITCH INV/AC BUS %d OFF", k + 1 );
		}
		model.br[BR_TIE_AB].closed = tieSwitch[0] && tieSwitch[1];
		model.br[BR_TIE_BC].closed = tieSwitch[1] && tieSwitch[2];
		model.br[BR_TIE_CA].closed = tieSwitch[2] && tieSwitch[0];
		// the switches that stay where they are put
		for (int k = 0; k < 3; k++)
		{
			const int mode = Level( SW_SNSR_AUTO + k ) ? AC_AUTO_TRIP : (Level( SW_SNSR_MONITOR + k ) ? AC_MONITOR : AC_OFF);
			if ((mode == AC_OFF) && (model.ac[k].mode != AC_OFF)) model.ResetAcSensor( k );
			model.ac[k].mode = mode;
			model.br[BR_ESS_FC + k].closed = Level( SW_ESS_FC + k );
			const bool mn = Level( SW_ESS_MN + k );
			model.br[BR_ESS_MN + (2 * k)].closed = mn;
			model.br[BR_ESS_MN + (2 * k) + 1].closed = mn;
		}
		// CONTROL BUS PWR MN A/B/C RESET (momentary): opens the RPC feeds while held and clears their trips on release
		for (int k = 0; k < 3; k++)
		{
			const bool reset = Level( SW_CNTL_RESET + k ) && control;
			if (reset && !model.cntlReset[k]) Event( simt, "CONTROL BUS PWR MN %s RESET", CELL[k] );
			model.cntlReset[k] = reset;
		}
		// payload switches on R1 (switch logic fed by ESS power; contactors keep position if that control power is lost)
		model.cntlEnabled = true;
		model.plControl = control;
		model.plPriMnb = Level( SW_PL_PRI_MNB );
		model.plPriFc3 = Level( SW_PL_PRI_FC3 );
		model.plPriMnc = Level( SW_PL_PRI_MNC );
		// momentary spring-loaded PRI PL switches: edges of ON (pos 2) and OFF (pos 0) lines give impulse commands to the latched contactors
		model.plPriOnCmd[1] = Edge( SW_PL_PRI_MNB ); model.plPriOffCmd[1] = Edge( SW_PL_PRI_MNB_OFF );
		model.plPriOnCmd[0] = Edge( SW_PL_PRI_FC3 ); model.plPriOffCmd[0] = Edge( SW_PL_PRI_FC3_OFF );
		model.plPriOnCmd[2] = Edge( SW_PL_PRI_MNC ); model.plPriOffCmd[2] = Edge( SW_PL_PRI_MNC_OFF );
		model.plAftMnb = Level( SW_PL_AFT_MNB );
		model.plAftMnc = Level( SW_PL_AFT_MNC );
		model.plAux = Level( SW_PL_AUX );
		model.plCabin = Level( SW_PL_CABIN_A ) ? 0 : (Level( SW_PL_CABIN_B ) ? 1 : -1);
		const int plKey[4] = {
			( ( model.plPriFc3 ? 1 : 0 ) | ( model.plPriMnb ? 2 : 0 ) | ( model.plPriMnc ? 4 : 0 ) |
			  ( model.plPriOffCmd[0] ? 8 : 0 ) | ( model.plPriOffCmd[1] ? 16 : 0 ) | ( model.plPriOffCmd[2] ? 32 : 0 ) ),
			(model.plAftMnb ? 1 : 0) + (model.plAftMnc ? 2 : 0),
			model.plCabin + 1,
			model.plAux ? 1 : 0
		};
		// PRI PL group 0 is excluded: its per-branch trips/heat reset only on that branch's own OFF command (plPriOffCmd in model),
		// so operating another PRI PL switch or releasing its spring never clears a protection trip or accumulated I2t of another source.
		for (int g = 1; g < 4; g++)
		{
			if ((prevPlSwitchKey[g] != -99) && (plKey[g] != prevPlSwitchKey[g]) && control) model.ResetPayloadProtection( g );
			prevPlSwitchKey[g] = plKey[g];
		}
		prevPlSwitchKey[0] = plKey[0];
		// stage and ground electrical interfaces: SRB buses disconnected at SRB SEP, ET interface at ET SEP, GSE only with T-0 umbilical connected before liftoff
		const int status = STS()->Get_status();
		model.srbBusConnected = (status < STATE_STAGE2);
		model.etIfConnected = (status < STATE_ORBITER) && !STS()->HasETSepReleased();
		T0UmbilicalReference* t0 = STS()->T0UmbRef();
		model.gseOn = gseEnabled && (t0 != NULL) && t0->IsConnected() && (status == STATE_PRELAUNCH);
		// a cable that burnt through stays open: no switch closes it
		for (int k = 0; k < BRANCH_COUNT; k++)
		{
			if (model.br[k].burnt) model.br[k].closed = false;
		}
	}

	void PowerSystem::UpdateFaults( double simt, double simdt )
	{
		// failures at random (option, to train): the two kinds that the flights had, the pump of the H2 (STS-2: the aspirator was plugged, the cell flooded) and the coolant pump
		const double rate = STS()->GetOptions()->EPSRandomFailureRate();
		if ((rate <= 0.0) || (simdt <= 0.0)) return;
		const double p = 1.0 - exp( -rate * simdt / 3600.0 );
		for (int k = 0; k < 3; k++)
		{
			const FuelCell& f = model.fc[k];
			if (f.on && (f.fault == FC_FAULT_NONE) && (oapiRand() < p)) FailFuelCell( k, (oapiRand() < loads::FAULT_COOLANT_SHARE) ? FC_FAULT_COOLANT : FC_FAULT_H2PUMP );
		}
	}

	void PowerSystem::UpdateFuelCells( double simt, double simdt )
	{
		PRSD* prsd = STS()->GetPRSD();
		const bool tanks = (prsd == NULL) || prsd->HasReactants();
		for (int k = 0; k < 3; k++)
		{
			FuelCell& f = model.fc[k];
			const bool reac = reacO2[k].IsSet() && reacH2[k].IsSet() && tanks;
			// START is a momentary switch that has to be held until the COOLANT PUMP dP talkback shows gray (3 to 4 s, in real time): the pump and the hydrogen pump get their
			// AC power from the controller of the cell while it is held
			// the electronics unit of the cell is on its essential bus: without it the lever does nothing (the cell runs on)
			const bool ecu = EcuPowered( k );
			f.coolantFlow = (model.LivePhases( k ) >= 2);// the pump is three-phase: the heat of a cell without it stays in the stack (the model heats it by the waste heat)
			const bool startHeld = sw[SW_FC_START + k].IsSet() && ecu;
			double rdt = oapiGetSysStep();
			if (rdt > 0.1) rdt = 0.1;
			if (startHeld && !prevStartHeld[k])
			{
				if (f.on) Event( simt, "FC%d START: the cell already runs", k + 1 );
				else if (!reac) Event( simt, "FC%d START refused: %s", k + 1, tanks ? "a reactant valve is closed" : "the tanks of the PRSD are empty" );
				else Event( simt, "FC%d START held: the lever has to stay %.1f s", k + 1, loads::START_HOLD );
			}
			if (!f.on && startHeld && reac)
			{
				startHold[k] += rdt;
				if (startHold[k] >= loads::START_HOLD)
				{
					FcStart( f );
					startHold[k] = 0.0;
					Event( simt, "FC%d START", k + 1 );
				}
			}
			else
			{
				if ((startHold[k] > 0.0) && !startHeld) Event( simt, "FC%d START released after %.1f s: the pump has no pressure yet, the start is cancelled", k + 1, startHold[k] );
				startHold[k] = 0.0;
			}
			prevStartHeld[k] = startHeld;
			if (Edge( SW_FC_STOP + k ) && !ecu) Event( simt, "FC%d STOP: the controller has no power (ESS bus), the cell runs on", k + 1 );
			else if (Edge( SW_FC_STOP + k ))
			{
				if (f.on)
				{
					FcStop( f );
					Event( simt, "FC%d STOP", k + 1 );
				}
				else Event( simt, "FC%d STOP: the cell is not running", k + 1 );
			}
			// the reactant valves (FUEL CELL REAC switches): only a change is written, to tell them from the START/STOP lever in the log
			if (reacO2[k].IsSet() != prevReac[k])
			{
				prevReac[k] = reacO2[k].IsSet();
				Event( simt, "FUEL CELL %d REAC %s", k + 1, prevReac[k] ? "OPEN" : "CLOSED" );
			}
			if (!f.on)
			{
				reacClosedTime[k] = pumpLostTime[k] = 0.0;
				continue;
			}
			// without a reactant the cell is empty in seconds
			reacClosedTime[k] = reac ? 0.0 : (reacClosedTime[k] + simdt);
			if (reacClosedTime[k] >= loads::STARVE_TIME)
			{
				FcStop( f );
				Event( simt, "FC%d LOST: %s", k + 1, tanks ? "a reactant valve is closed" : "the tanks of the PRSD are empty" );
				continue;
			}
			// the pumps are three-phase: with less than two phases of its AC bus, or with the coolant pump failed, the cell overheats in 6 minutes
			pumpLostTime[k] = PumpsWork( k ) ? 0.0 : (pumpLostTime[k] + simdt);
			if (pumpLostTime[k] >= loads::PUMP_LOST_TIME)
			{
				FcStop( f );
				Event( simt, "FC%d LOST: no coolant flow for %.0f s (overheated)", k + 1, loads::PUMP_LOST_TIME );
			}
			// the heat: the stack beyond its design temperature, the dual gas regulator frozen (the physics of the model: heat of the current, expansion of the gas)
			if (FcStackTemp( f ) >= FC_STACK_LIMIT_F)
			{
				Event( simt, "FC%d LOST: the stack reached %.0f F (design temperature %.0f F) at %.0f A", k + 1, FcStackTemp( f ), FC_STACK_LIMIT_F, f.current );
				FcStop( f );
				continue;
			}
			if (f.regT <= FC_REG_FREEZE_F)
			{
				Event( simt, "FC%d LOST: the dual gas regulator froze (%.0f A, over %.0f A)", k + 1, f.current, FC_NOMINAL_MAX_I );
				FcStop( f );
				continue;
			}
			// flooded (the H2 pump failed): it gives nothing at the end of its time
			if ((f.fault == FC_FAULT_H2PUMP) && (f.faultTime >= FC_H2PUMP_DEAD_TIME))
			{
				FcStop( f );
				Event( simt, "FC%d LOST: flooded (the H2 pump/water separator failed %.0f s ago)", k + 1, f.faultTime );
			}
		}
	}

	/** The cables that heat: smoke, fire and a burnt circuit are events (the smoke detectors and the fire fighting will read them). */
	void PowerSystem::UpdateCables( double simt )
	{
		for (int k = 0; k < BRANCH_COUNT; k++)
		{
			const Branch& b = model.br[k];
			if (b.smoke && !prevCableSmoke[k]) Event( simt, "CABLE %d: the insulation smokes (%.0f C at %.0f A)", k, b.tempC, b.current );
			if (b.fire && !prevCableFire[k]) Event( simt, "CABLE %d: FIRE (%.0f C)", k, b.tempC );
			if (b.burnt && !prevCableBurnt[k]) Event( simt, "CABLE %d: burnt through, the circuit is open (%.0f C)", k, b.tempC );
			prevCableSmoke[k] = b.smoke;
			prevCableFire[k] = b.fire;
			prevCableBurnt[k] = b.burnt;
		}
	}

	void PowerSystem::BindMdms( void )
	{
		if (mdmBound) return;
		mdmBound = true;
		for (int i = 0; i < MDM_COUNT; i++)
			mdm[i] = dynamic_cast<dps::SimpleMDM*>(director->GetSubsystemByName( std::string( "SimpleMDM_" ) + loads::MDM_IDS[i] ));
	}

	double PowerSystem::ConsumerPower( const std::string& name ) const
	{
		for (const Consumer& c : consumers)
			if (c.name == name)
			{
				const Load& l = model.load[c.index];
				return (l.on && !l.dropped && !l.tripped) ? l.power : 0.0;
			}
		return 0.0;
	}

	void PowerSystem::SetCCTVMonitorDemand( unsigned int monitor, bool switchedOn, double brightness )
	{
		if (monitor >= 2) return;
		const double b = (std::max)( 0.0, (std::min)( 1.0, brightness ) );
		cctvMonitorW[monitor] = switchedOn ? loads::CCTV_NOMINAL_W * (0.5 + 0.5 * b / loads::CCTV_NOMINAL_BRIGHTNESS) : 0.0;
	}

	int PowerSystem::CircBus( int pump ) const
	{
		if (!circPanel.IsSet()) return pump - 1;// no panel A12 (the test stand): the pump is on its own bus
		return vc::aftlines::CircPumpBus( pump, circUp[pump - 1].IsSet(), circDown[pump - 1].IsSet() );
	}

	int PowerSystem::ConsumerBus( const std::string& name ) const
	{
		const int index = ConsumerLoadIndex( name );
		return (index >= 0) ? model.load[index].node : -1;
	}

	int PowerSystem::ConsumerLoadIndex( const std::string& name ) const
	{
		for (const Consumer& c : consumers) if (c.name == name) return c.index;
		return -1;
	}

	bool PowerSystem::EquipmentBranch( int kind )
	{
		return (kind == LK_GPC) || (kind == LK_MDM) || (kind == LK_CIRC) || (kind == LK_IDP) || (kind == LK_MDU) ||
			(kind == LK_ADC) || (kind == LK_MMU) || (kind == LK_MTU) || (kind == LK_MEC) || (kind == LK_CCTV);
	}

	bool PowerSystem::BranchAvailable( int kind, int unit ) const
	{
		if (!EquipmentBranch( kind ) || (unit < 0) || (unit >= PROTECTED_UNITS)) return true;
		const int index = protectedLoad[kind][unit];
		return (index < 0) || (!model.load[index].tripped && !model.load[index].dropped);
	}

	bool PowerSystem::MdmBranchAvailable( const dps::SimpleMDM* device, int input ) const
	{
		for (int i = 0; i < MDM_COUNT; i++) if (mdm[i] == device) return BranchAvailable( LK_MDM, (2 * i) + input );
		return true;
	}

	bool PowerSystem::RouteGpcLoads( bool retainCurrent )
	{
		// A paired RPC needs both its main supply and essential control bus. Use
		// the live solved voltage as well as the equipment supply's restart state.
		auto supplied = [this]( int bus )
		{
			return BusElectronicsPowered( N_MNA + bus ) && BusElectronicsPowered( N_ESS1BC + bus );
		};
		auto eligible = [this, &supplied]( int bus )
		{
			return supplied( bus ) && BusPowered( N_MNA + bus ) && BusPowered( N_ESS1BC + bus );
		};
		bool changed = false;
		for (int g = 0; g < loads::GPC_COUNT; g++)
		{
			Load& l = model.load[protectedLoad[LK_GPC][g]];
			const int pref = g % 3;
			const int current = l.node - N_MNA;
			int best = (retainCurrent && eligible( current )) ? current : -1;
			if (best < 0)
			{
				best = eligible( pref ) ? pref : -1;
				for (int b = 0; b < 3; b++)
					if (eligible( b ) && ((best < 0) || ((model.volt[N_MNA + best] < BUS_UNDERVOLT_CW) && (model.volt[N_MNA + b] > model.volt[N_MNA + best] + 0.5)))) best = b;
			}
			// With no alternative, keep the current feed through its normal hold
			// interval so actual brownout and protection timers remain effective.
			if ((best < 0) && supplied( current )) best = current;
			const bool on = gpcPower[g].IsSet() && (best >= 0);
			if (on != l.on) changed = true;
			l.on = on;
			if (on && (l.node != N_MNA + best))
			{
				l.node = N_MNA + best;
				changed = true;
			}
		}
		return changed;
	}

	void PowerSystem::UpdateConsumers( double simdt )
	{
		BindMdms();
		epsitems::Context ctx;
		ctx.mm = static_cast<int>(STS()->GetGPCMajorMode());
		const RMS* rms = STS()->GetRMS();
		if (rms != NULL)
		{
			ctx.rmsOn = rms->IsPowered();
			ctx.rmsBackup = rms->IsBackupPower();
			ctx.rmsMotorsW = rms->GetMotorPower();
		ctx.mpmMotor[0] = rms->GetMpmMotorRunning( 0 );
		ctx.mpmMotor[1] = rms->GetMpmMotorRunning( 1 );
		for (int i = 0; i < 3; i++) for (int m = 0; m < 2; m++) ctx.mrlMotor[i][m] = rms->GetMrlMotorRunning( i, m );
		}
		STS()->GetPayloadLatchMotors( ctx.plMotors );
		ctx.payloads = STS()->GetPayloadsInBay();
		for (int l = 0; l < 10; l++) ctx.flood[l] = floodLine[l].IsSet();
		for (const Consumer& c : consumers)
		{
			Load& l = model.load[c.index];
			switch (c.kind)
			{
				case LK_APU:
				{
					APU* a = STS()->GetAPU( c.unit + 1 );
					l.on = (a != NULL) && (a->GetAPUSpeed() > loads::APU_RUNNING_PCT);
					break;
				}
				case LK_CCTV:
					l.power = cctvMonitorW[c.unit];
					l.on = (l.power > 0.0);
					break;
				case LK_FC_HEATER:
					l.on = epsmodel::FcStartupHeaterOn( model.fc[c.unit] );
					break;
				case LK_CIRC:
				{
					// R2 command demand -> A12 selected main bus -> EPS motor load (2.4 kW, motor inrush modelled). Demand is independent of rotation
					// state (WSB CirculationPumpRunning) so demand->load->bus voltage->pump rotation is a one-way chain with no startup deadlock.
					WSB* w = STS()->GetWSB( c.unit + 1 );
					const int bus = CircBus( c.unit + 1 );
					l.on = (w != NULL) && (bus >= 0) && w->CirculationPumpDemand() && !(pdGroups & 4);
					if (bus >= 0) l.node = N_MNA + bus;
					l.power = loads::CIRC_PUMP_W;
					break;
				}
				case LK_CNTLD:
					l.on = true;
					l.power = model.ControlMainDrawW( c.unit );// solved CNTL feed draw from this main bus (0 when the feeds are open or tripped)
					break;
				case LK_MEC:
					// MEC 1/2 electronics draw while powered by their O17 switch and their ET interface supply is present (before ET separation)
					l.on = mecSwitch[c.unit].IsSet() && model.etIfConnected;
					if (l.on) l.power = c.nominalW;
					break;
				case LK_SRB:
					l.on = model.srbBusConnected && (epsitems::PhaseOf( ctx.mm ) == epsitems::PH_ASCENT);
					if (l.on) l.power = c.nominalW;
					break;
				case LK_ET:
					l.on = model.etIfConnected && ((epsitems::PhaseOf( ctx.mm ) == epsitems::PH_ASCENT) || (mecoSinceS < 7.0));
					if (l.on) l.power = c.nominalW;
					break;
				case LK_RG:
					l.on = true;
					// Group B / C turn off the primary RJDF/RJDA driver logic (Willsey Fig. 2 steps 9-10, Fig. 3 steps 6-7; retained share [E])
					l.power = c.nominalW * ((pdGroups & 6) ? 0.5 : 1.0);
					break;
				case LK_COMM:
					l.on = true;
					// Group C unpowers Ku-band systems and UHF mode (Willsey Fig. 3 steps 12-13; fraction of the aggregate communications group [E])
					l.power = c.nominalW * ((pdGroups & 4) ? 0.5 : 1.0);
					break;
				case LK_MDM:
				{
					// the input is on when its switch is, and takes the power of the MDM from the bus that feeds it (the other one when its bus is lost); the MDM divides its power by the inputs that carry
					const int m = c.unit / 2;
					const dps::SimpleMDM* d = mdm[m];
					if (d == NULL)
					{
						l.on = false;
						break;
					}
					int requested = 0;
					int carrying = 0;
					for (int in = 0; in < 2; in++)
					{
						int& cur = mdmBus[(m * 2) + in];
						if (!d->InputOn( in ))
						{
							cur = -1;
							continue;
						}
						if ((cur < 0) || !BusElectronicsPowered( N_MNA + cur ))
						{
							cur = -1;
							for (int b = 0; b < 3; b++)
								if ((d->InputBuses( in ) & (1u << b)) && BusElectronicsPowered( N_MNA + b ) && ((cur < 0) || (model.volt[N_MNA + b] > model.volt[N_MNA + cur]))) cur = b;
						}
						if (cur >= 0)
						{
							requested++;
							if (BranchAvailable( LK_MDM, (2 * m) + in )) carrying++;
						}
					}
					const int bus = mdmBus[c.unit];
					l.on = (bus >= 0);
					if (bus >= 0)
					{
						l.node = N_MNA + bus;
						// A healthy feed carries the whole load if its partner is out. Keep
						// a dropped feed requested for the network's restart trial.
						const int share = (carrying == 0) ? requested : (carrying + (BranchAvailable( LK_MDM, c.unit ) ? 0 : 1));
						l.power = d->PowerWatts() / share;
					}
					break;
				}
				case LK_GPC:
				{
					// RouteGpcLoads chooses the live feed before protection is advanced.
					l.power = gpcSleep[c.unit].IsSet() ? loads::GPC_SLEEP_W : (gpcRun[c.unit].IsSet() ? loads::GPC_RUN_W : (gpcHalt[c.unit].IsSet() ? loads::GPC_HALT_W : loads::GPC_STBY_W));
					break;
				}
				case LK_IDP:
				{
					// the display unit or the IDP has power with its switch (the bus is its node)
					l.on = idpSwitch[c.unit].IsSet();
					if (l.on) l.power = glassCockpit ? displaypower::IDP_W : displaypower::CRT_UNIT_W;
					break;
				}
				case LK_MDU:
				{
					// the CRT units of the IDPs are powered by the switch of the IDP, the other MDUs by their breaker of the panel R14, and every MDU by its bezel POWER knob
					l.on = (displaypower::IsCrtMdu( c.unit ) ? idpSwitch[c.unit - displaypower::FIRST_CRT_MDU].IsSet() : mduBreaker[c.unit].IsSet()) && !mduKnobOff[c.unit].IsSet();
					if (l.on) l.power = displaypower::MDU_W;
					break;
				}
			case LK_ADC:
				{
					l.on = adcCb[c.unit].IsSet();
					if (l.on) l.power = displaypower::ADC_GROUP_W;
					break;
				}
			case LK_MTU:
				{
					// the feed draws from its essential bus when its O13 breaker is closed and the bus is alive; one live feed carries all 31 W
					auto feedOk = [this]( int k ) { return mtuCb[k].IsSet() && BusElectronicsPowered( N_ESS1BC + k ); };
					int requested = 0;
					int carrying = 0;
					for (int k = 0; k < 2; k++) if (feedOk( k ))
					{
						requested++;
						if (MtuBranchAvailable( k )) carrying++;
					}
					l.on = feedOk( c.unit );
					if (l.on)
					{
						const int share = (carrying == 0) ? requested : (carrying + (MtuBranchAvailable( c.unit ) ? 0 : 1));
						l.power = loads::MTU_W / share;
					}
					break;
				}
				case LK_GPS:
				{
					using namespace vc::aftlines;
					if (c.unit < 2)
					{
						l.on = gpsLine[A13_RCV_ON + c.unit].IsSet();
						break;
					}
					// the preamplifier UC: MN A up, MN C down; LC: MN C up, MN A down
					const bool uc = (c.unit == 2);
					const bool up = gpsLine[uc ? A13_PRE_UC_MNA : A13_PRE_LC_MNC].IsSet();
					const bool down = gpsLine[uc ? A13_PRE_UC_MNC : A13_PRE_LC_MNA].IsSet();
					l.on = (up != down);
					if (l.on) l.node = N_MNA + (up ? (uc ? 0 : 2) : (uc ? 2 : 0));
					break;
				}
				case LK_MMU:
				{
					// the mass memory has power when its switch is on (the node is its main bus, A for MMU 1 and B for MMU 2)
					l.on = mmuPower[c.unit].IsSet();
					if (l.on) l.power = loads::MMU_W;
					break;
				}
				case LK_PHASE:
				{
					double w = epsitems::PHASE_AVIONICS_W[epsitems::PhaseOf( ctx.mm )];
					// Group A powerdown removes ascent equipment not required on orbit (post-insertion avionics list; Willsey Group A)
					if ((pdGroups & 1) && (epsitems::PhaseOf( ctx.mm ) == epsitems::PH_POST)) w = 0.0;
					l.on = (w > 0.0);
					if (w > 0.0) l.power = w / 3.0;
					break;
				}
				case LK_ITEM:
				{
					const double w = epsitems::Watts( epsitems::ITEMS[c.unit], ctx );
					l.on = (w > 0.0);
					if (w > 0.0) l.power = w;
					break;
				}
				default:
					l.on = true;
			}
			// cycling a consumer switch or breaker OFF -> ON resets its tripped RPC / fuse (JSC 3.5.3)
			bool swPos = true;
			if (c.kind == LK_GPC) swPos = gpcPower[c.unit].IsSet();
			else if (c.kind == LK_MDM) swPos = (mdm[c.unit / 2] != NULL) && mdm[c.unit / 2]->InputOn( c.unit % 2 );
			else if (c.kind == LK_CCTV) swPos = cctvMonitorW[c.unit] > 0.0;
			else if (c.kind == LK_MMU) swPos = mmuPower[c.unit].IsSet();
			else if (c.kind == LK_IDP) swPos = idpSwitch[c.unit].IsSet();
			else if (c.kind == LK_MDU) swPos = displaypower::IsCrtMdu( c.unit ) ? idpSwitch[c.unit - displaypower::FIRST_CRT_MDU].IsSet() : mduBreaker[c.unit].IsSet();
			else if (c.kind == LK_MEC) swPos = mecSwitch[c.unit].IsSet();
			else if (c.kind == LK_MTU) swPos = mtuCb[c.unit].IsSet();
			else if (c.kind == LK_ADC) swPos = adcCb[c.unit].IsSet();
			else if (c.kind == LK_CIRC) swPos = (CircBus( c.unit + 1 ) >= 0);
			if (swPos && !loadSwPrev[c.index]) model.ResetLoad( c.index );
			loadSwPrev[c.index] = swPos;
		}
		// starting current of the AC motors: brief inrush (MOTOR_INRUSH_K, MOTOR_INRUSH_TAU) at a low starting power factor [E], on the AC phases of the motor
		constexpr double AC_MOTOR_START_PF = 0.4;
		for (int b = 0; b < AC_BUS_COUNT; b++) { acItemW[b] = 0.0; acItemStartVa[b] = 0.0; }
		for (int k = 0; k < epsitems::ITEM_COUNT; k++)
		{
			const epsitems::Item& it = epsitems::ITEMS[k];
			if (!it.ac) continue;
			const double w = epsitems::Watts( it, ctx );
			const bool motor = (it.rule == epsitems::R_MPM_MOTOR) || (it.rule == epsitems::R_MRL_MOTOR) || (it.rule == epsitems::R_PL_MOTOR);
			if (w <= 0.0)
			{
				acMotorTime[k] = 0.0;
				acMotorWasOn[k] = false;
				continue;
			}
			const int bus = epsitems::AcBusOf( it, k % 3 );
			acItemW[bus] += w;
			if (motor)
			{
				if (!acMotorWasOn[k]) acMotorTime[k] = 0.0;
				const double inrush = 1.0 + ((epsmodel::MOTOR_INRUSH_K - 1.0) * exp( -acMotorTime[k] / epsmodel::MOTOR_INRUSH_TAU ));
				acItemStartVa[bus] += (w * (inrush - 1.0)) / AC_MOTOR_START_PF;
				acMotorTime[k] += simdt;
				acMotorWasOn[k] = true;
			}
		}
		// the lighting: electrical demand follows the switches and knobs (not the brightness already dimmed by AC loss, which would give false load relief)
		CabinLighting* cl = STS()->GetCabinLighting();
		const double lightW = (cl != NULL) ? (((loads::LIGHT_FLOOD_W * cl->GetDemandFloodLevel()) + (loads::LIGHT_PANEL_W * cl->GetDemandPanelScale())) * PowerdownLightFactor()) : 0.0;
		// AC loads of the phase buses: the equipment (shared by the nine phases), the lighting, the pumps of the fuel cell of the bus, and the motors of the OMS/RCS valves that move
		const RCSFeed* rf = STS()->GetRCSFeed();
		for (int b = 0; b < AC_BUS_COUNT; b++)
		{
			// the equipment is not shared equally by the phases: the weights are the currents of the example of SM SYS SUMM 1 (COM 2.8), the mean of them is 1
			for (int ph = 0; ph < 3; ph++)
			{
				double pw = (((loads::AC_EQUIPMENT_W + lightW) / INVERTER_COUNT) * loads::AC_PHASE_WEIGHT[b][ph]) + (acItemW[b] / 3.0);// W per phase
				double va = (pw / loads::PF_BASE) + (acItemStartVa[b] / 3.0);
				if (PumpsWork( b ))
				{
					const double p = loads::FCP_AC_W / 3.0;
					pw += p;
					va += p / loads::PF_PUMP;
				}
				if (rf != NULL)
				{
					const double v = loads::VALVE_VA * rf->MovingValveShare( b );
					va += v;
					pw += v * loads::PF_BASE;
				}
				model.SetAcLoad( b, ph, va, pw / va );
			}
		}
	}

	void PowerSystem::UpdateDependencies( void )
	{
		// what the others get from the power: the pumps of the hydraulic circulation (they need their main bus), the lighting (the share of the phases that have AC)
		for (int s = 1; s <= 3; s++)
		{
			WSB* w = STS()->GetWSB( s );
			if (w == NULL) continue;
			const int bus = CircBus( s );
			const double v = (bus >= 0) ? model.volt[N_MNA + bus] : 0.0;
			const int li = circLoad[s - 1];
			const bool elecOk = (li >= 0) && model.load[li].on && !model.load[li].tripped && !model.load[li].dropped;
			// no mechanical circulation when the electrical protection tripped or the load dropped out (at the same minimum voltage as the load)
			w->SetCirculationPower( elecOk && !(pdGroups & 4) && (v >= loads::CIRC_MIN_V), (v >= 28.0) ? 1.0 : (v / 28.0) );
			// the heaters of the water lines of the system (TANK/FUEL LINE/H2O SYS A or B on AUTO) have power from the main bus of the system (A) or the next one (B) [E]
			const bool heatA = apuHeater[2 * (s - 1)].IsSet() && BusPowered( N_MNA + s - 1 );
			const bool heatB = apuHeater[(2 * (s - 1)) + 1].IsSet() && BusPowered( N_MNA + (s % 3) );
			w->SetLineHeaters( heatA || heatB );
		}
		int live = 0;
		for (int k = 0; k < INVERTER_COUNT; k++)
			if (model.inv[k].acOn && (model.inv[k].vLoad > 105.0)) live++;
		lightFactor = static_cast<double>(live) / INVERTER_COUNT;
		CabinLighting* cl = STS()->GetCabinLighting();
		if (cl != NULL) cl->SetPowerFactor( lightFactor * PowerdownLightFactor() );
	}

	void PowerSystem::UseReactants( void )
	{
		PRSD* prsd = STS()->GetPRSD();
		double o2 = 0.0, h2 = 0.0;
		for (int k = 0; k < 3; k++)
		{
			const FuelCell& f = model.fc[k];
			if (f.o2Used > prevO2[k]) o2 += f.o2Used - prevO2[k];
			if (f.h2Used > prevH2[k]) h2 += f.h2Used - prevH2[k];
			prevO2[k] = f.o2Used;
			prevH2[k] = f.h2Used;
		}
		if ((prsd != NULL) && ((o2 > 0.0) || (h2 > 0.0))) prsd->ConsumeReactants( o2 * loads::LB2KG, h2 * loads::LB2KG );
	}

	static double Normal( void )
	{
		// mean 0, sigma 1 (the sum of twelve uniform numbers)
		double s = -6.0;
		for (int i = 0; i < 12; i++) s += oapiRand();
		return s;
	}

	void PowerSystem::PublishMeters( void )
	{
		// the dials of the panel F9: AC 90 to 130 V, DC 20 to 45 V, amps 0 to 500 A
		int i1 = 0, i2 = 0;
		for (int l = 0; l < 9; l++)
			if (meterSel1[l].IsSet()) i1 = l;
		for (int l = 0; l < 10; l++)
			if (meterSel2[l].IsSet()) i2 = l;
		const Inverter& iv = model.inv[i1];// AC1 phases A, B, C, AC2, AC3: the order of the inverters

		// jitter [E]: the cells (the current more when it is higher), the buses that follow the cells, the inverters, each with its own part; the differences of the
		// assembly of every inverter are fixed. Only the meters have it, the model and the displays do not
		double dt = oapiGetSysStep();
		if (dt > 0.1) dt = 0.1;
		if (dt > 0.0)
		{
			for (int k = 0; k < 3; k++)
			{
				jFcV[k].Step( dt, 0.06, 0.6, Normal() );
				jFcI[k].Step( dt, (0.01 * model.fc[k].current) + 0.5, 0.6, Normal() );
				jBus[k].Step( dt, 0.03, 0.5, Normal() );
				jEss[k].Step( dt, 0.04, 0.5, Normal() );
			}
			for (int k = 0; k < 9; k++) jAc[k].Step( dt, 0.15, 0.5, Normal() );
		}
		const double vac = iv.acOn ? (iv.vOut + jAc[i1].x + epsnoise::AssemblyOffset( i1, 0.5 ) + (0.1 * jBus[i1 / 3].x)) : 0.0;
		double vdc = 0.0, amps = 0.0;
		if ((i2 >= 1) && (i2 <= 3)) vdc = model.volt[N_ESS1BC + (i2 - 1)] + jEss[i2 - 1].x + (0.4 * (jFcV[0].x + jFcV[1].x + jFcV[2].x) / 3.0);
		else if ((i2 >= 4) && (i2 <= 6)) vdc = model.volt[N_MNA + (i2 - 4)] + jBus[i2 - 4].x + (0.8 * jFcV[i2 - 4].x);
		else if (i2 >= 7)
		{
			const FuelCell& f = model.fc[i2 - 7];
			vdc = f.on ? (f.voltage + jFcV[i2 - 7].x) : 0.0;
			amps = f.on ? (f.current + jFcI[i2 - 7].x) : 0.0;
			if (amps < 0.0) amps = 0.0;
		}
		auto clamp5 = []( double x ) { return static_cast<float>((x < 0.0) ? 0.0 : ((x > 5.0) ? 5.0 : x)); };
		meterOut[0].SetLine( clamp5( (vac - 90.0) / 40.0 * 5.0 ) );
		meterOut[1].SetLine( clamp5( (vdc - 20.0) / 25.0 * 5.0 ) );
		meterOut[2].SetLine( clamp5( amps / 500.0 * 5.0 ) );

		// the meter of the stack out temperature on panel O2: the tape of the dial is -75 to 300 F (texture of the meters), the normal range is 190 to 225 F (COM 4.1)
		const int cell = stackSel[0].IsSet() ? 2 : (stackSel[1].IsSet() ? 0 : 1);
		stackMeter.SetLine( clamp5( (epsmodel::FcStackTemp( model.fc[cell] ) + 75.0) / 375.0 * 5.0 ) );
	}

	void PowerSystem::PublishTalkbacks( void )
	{
		PublishMeters();
		for (int k = 0; k < 3; k++)
		{
			auto put = [this]( int line, bool on ) { if (on) tb[line].SetLine(); else tb[line].ResetLine(); };
			put( TBL_FCBUS + k, model.br[BR_FC_MAIN + k].closed );
			put( TBL_TIE + k, tieSwitch[k] );
			const Inverter* iv = &model.inv[3 * k];
			put( TBL_INVPWR + k, iv[0].pwrOn && iv[1].pwrOn && iv[2].pwrOn );
			put( TBL_INVAC + k, iv[0].acOn && iv[1].acOn && iv[2].acOn );
			const FuelCell& f = model.fc[k];
			// READY FOR LOAD and COOLANT PUMP dP are sensors of the electronics unit: barberpole without the essential bus power (COM 2.8); the contactors, the inverters and the ties are latched, they keep their flags
			put( TBL_READY + k, FcReady( f ) && EcuPowered( k ) );
			put( TBL_COOLANT + k, PumpsWork( k ) && EcuPowered( k ) );

			// the C/W parameters: the limits of the PROM (0 to 5 V): the undervolt of a main bus is below 26.4 V = 3.3 V of 40 V full scale, the sensors of the AC
			// buses and the reactant valves are discretes, the pump of the cell below 4.8 V
			const double v = model.volt[N_MNA + k] / 8.0;
			cwOut[k].SetLine( static_cast<float>((v < 0.0) ? 0.0 : ((v > 5.0) ? 5.0 : v)) );
			cwOut[3 + k].SetLine( model.ac[k].voltageAlarm ? 5.0f : 0.0f );
			cwOut[6 + k].SetLine( model.ac[k].overloadAlarm ? 5.0f : 0.0f );
			cwOut[9 + k].SetLine( reacO2[k].IsSet() ? 5.0f : 0.0f );
			cwOut[12 + k].SetLine( reacH2[k].IsSet() ? 5.0f : 0.0f );
			cwPump[k].SetLine( PumpsWork( k ) ? 5.0f : 0.0f );
			// the stack temperature of the C/W: the scale is -75 F at 0 V and 75 F per volt (the limits of the C/W, 3.3 V and 4.25 V, are the 172.5 F and 243.7 F of the COM 4.1)
			{
				const double sv = (epsmodel::FcStackTemp( f ) + 75.0) / 75.0;
				cwStack[k].SetLine( static_cast<float>((sv < 0.0) ? 0.0 : ((sv > 5.0) ? 5.0 : sv)) );
			}
		}
			// each talkback follows its own contactor state (several sources may be connected in parallel, USA005437 4.6.1.6)
		if (model.PriPlContactorClosed( 1 )) tb[TBL_PRI_MNB].SetLine(); else tb[TBL_PRI_MNB].ResetLine();
		if (model.PriPlContactorClosed( 0 )) tb[TBL_PRI_FC3].SetLine(); else tb[TBL_PRI_FC3].ResetLine();
		if (model.PriPlContactorClosed( 2 )) tb[TBL_PRI_MNC].SetLine(); else tb[TBL_PRI_MNC].ResetLine();
}

	void PowerSystem::OnPreStep( double simt, double simdt, double mjd )
	{
		if (first)
		{
			for (int k = 0; k < 3; k++)
			{
				prevO2[k] = model.fc[k].o2Used;
				prevH2[k] = model.fc[k].h2Used;
			}
		}
		ApplyTolerances();
		ReadSwitches( simt );
		UpdateFaults( simt, simdt );
		UpdateFuelCells( simt, simdt );
		UpdateCables( simt );
		for (int l = 0; l < SW_LINES; l++) swPrev[l] = sw[l].IsSet();// after all that read the edges of the switches (the levers of the cells too)
		// MECO proxy for the MPS valve loads to MECO+7 s: first transition out of the ascent major modes after a phase in PH_ASCENT
		const bool ascPhase = (epsitems::PhaseOf( static_cast<int>( STS()->GetGPCMajorMode() ) ) == epsitems::PH_ASCENT);
		if (!mecoPhaseInit) { prevAscentPhase = ascPhase; mecoPhaseInit = true; }
		if (!ascPhase && prevAscentPhase) mecoSinceS = 0.0;
		if (mecoSinceS < 7.0) mecoSinceS += simdt;
		prevAscentPhase = ascPhase;
		UpdateConsumers( simdt );
		RouteGpcLoads( false );
		if (simdt > 0.0) model.Step( simdt, [this]() {return RouteGpcLoads( true );} );
		UpdateCntlSmAlerts();
		UpdateSupplies( simt, simdt );
		UseReactants();
		UpdateDependencies();
		// the 18 kW rule: with a fuel cell lost, two cells carry the vehicle only under this load; the crew powers down. The event is for the log and the debrief.
		{
			int running = 0;
			for (int k = 0; k < 3; k++)
				if (model.fc[k].on) running++;
			const bool over = (running >= 1) && (running < 3) && (model.LoadPower() > loads::TWO_CELL_LIMIT_W);
			twoCellOverTime = over ? (std::min)( twoCellOverTime + simdt, loads::TWO_CELL_HOLD_S ) : 0.0;
			if ((twoCellOverTime >= loads::TWO_CELL_HOLD_S) && !twoCellOverLogged)
			{
				twoCellOverLogged = true;
				Event( simt, "POWERDOWN REQUIRED: the load is %.1f kW with %d fuel cells running, over the %.0f kW of the rule", model.LoadPower() * 1.0e-3, running, loads::TWO_CELL_LIMIT_W * 1.0e-3 );
			}
			if (!over) twoCellOverLogged = false;
		}
		if (pdGroups != prevPdGroups)
		{
			static const char* const PN[3] = {"A", "B", "C"};
			for (int g = 0; g < 3; g++)
				if (((pdGroups >> g) & 1) != ((prevPdGroups >> g) & 1)) Event( simt, "POWERDOWN GROUP %s %s", PN[g], (pdGroups >> g) & 1 ? "ON" : "OFF" );
			prevPdGroups = pdGroups;
		}
		PublishTalkbacks();
		LogStep( simt );
	}

	void PowerSystem::UpdateCntlSmAlerts( void )
	{
		// JSC-12770 Vol. 2, 3.3.1.3: "an SM ALERT will occur for voltages less than 24.5 Vdc"; Fig. 3-20 gives the SM ALERT fault message "CNTL/ESS V"
		// (CRT names CNTL AB, CNTL BC, CNTL CA for buses 1..3 of each pair group AB, BC, CA). Posted once per low-voltage episode by the SM computer.
		unsigned int low = 0;
		for (int j = 0; j < 9; j++)
			if (model.ControlBusVoltage( j ) < epsmodel::CNTL_SM_ALERT) low |= (1u << j);
		cntlSmAlertPosted &= low;// a bus that recovered is armed again
		const unsigned int need = low & ~cntlSmAlertPosted;
		if (need == 0) return;
		dps::SimpleGPCSystem* gpc = dynamic_cast<dps::SimpleGPCSystem*>(director->GetSubsystemByName( "SimpleGPC2" ));
		if ((gpc == NULL) || !gpc->Alive()) gpc = dynamic_cast<dps::SimpleGPCSystem*>(director->GetSubsystemByName( "SimpleGPC1" ));
		if ((gpc == NULL) || !gpc->Alive()) return;// no running computer yet: the bus stays unposted and is reported when one runs
		static const char* const PAIR[3] = {"AB", "BC", "CA"};
		for (int j = 0; j < 9; j++)
		{
			if ((need & (1u << j)) == 0) continue;
			char msg[20];
			char tag[8];
			memset( msg, ' ', 19 );
			msg[19] = '\0';
			memcpy( msg, "    CNTL/ESS V", 14 );
			sprintf_s( tag, sizeof( tag ), "%s%d", PAIR[j / 3], 1 + (j % 3) );
			memcpy( msg + 15, tag, 3 );
			if (gpc->PostFault( msg, 3 )) { cntlSmAlertPosted |= (1u << j); cntlSmAlertPosts++; }
		}
	}

	void PowerSystem::UpdateSupplies( double simt, double simdt )
	{
		if (!suppliesValid)
		{
			// first update after construction / scenario load: start from the actual bus voltages, not from optimistic 'not lost' defaults
			suppliesValid = true;
			for (int k = 0; k < 3; k++)
			{
				supply[k].lost = (model.volt[epsmodel::N_MNA + k] < epsmodel::BUS_MIN_V);
				supply[k].underTime = supply[k].restartTime = 0.0;
				essSupply[k].lost = (model.volt[epsmodel::N_ESS1BC + k] < epsmodel::BUS_MIN_V);
				essSupply[k].underTime = essSupply[k].restartTime = 0.0;
			}
		}
		static const char* const NAMES[3] = {"A", "B", "C"};
		for (int k = 0; k < 3; k++)
		{
			const bool was = supply[k].lost;
			epsmodel::SupplyStep( supply[k], model.volt[epsmodel::N_MNA + k], simdt );
			if (supply[k].lost) mainLost[k].SetLine();
			else mainLost[k].ResetLine();
			if (supply[k].lost != was) Event( simt, "MAIN BUS %s electronics supply %s (%.2f V)", NAMES[k], supply[k].lost ? "LOST" : "RESTORED", model.volt[epsmodel::N_MNA + k] );
		}
		static const char* const ESS_NAMES[3] = {"1BC", "2CA", "3AB"};
		for (int k = 0; k < 3; k++)
		{
			const bool was = essSupply[k].lost;
			epsmodel::SupplyStep( essSupply[k], model.volt[epsmodel::N_ESS1BC + k], simdt );
			if (essSupply[k].lost) essLost[k].SetLine();
			else essLost[k].ResetLine();
			if (essSupply[k].lost != was) Event( simt, "ESSENTIAL BUS %s electronics supply %s (%.2f V)", ESS_NAMES[k], essSupply[k].lost ? "LOST" : "RESTORED", model.volt[epsmodel::N_ESS1BC + k] );
		}
	}

	void PowerSystem::Event( double simt, const char* format, ... )
	{
		char buf[256];
		va_list args;
		va_start( args, format );
		_vsnprintf_s( buf, sizeof( buf ), _TRUNCATE, format, args );
		va_end( args );
		flightlog::Writer* w = STS()->EpsLog();
		if (w != NULL) w->Line( "EVT t=%.2f %s", simt, buf );
	}

	void PowerSystem::LogStep( double simt )
	{
		flightlog::Writer* w = STS()->EpsLog();
		if (w == NULL)
		{
			tolLogged = false;
			return;
		}
		if (!tolLogged)
		{
			tolLogged = true;
			w->Line( "# tolerances=%d scale=%.2f seed=%llu", tolOn ? 1 : 0, tolScale, static_cast<unsigned long long>(tolSeed) );
		}

		// the changes
		for (int k = 0; k < model.LoadCount(); k++)
		{
			const Load& l = model.load[k];
			if (l.tripped != prevTripped[k])
			{
				Event( simt, "%s %s: %.1f A of %.1f A rated", l.tripped ? "TRIP" : "RESET", loadName[k].c_str(), l.current, l.rated );
				prevTripped[k] = l.tripped;
			}
			if (l.dropped != prevDropped[k])
			{
				Event( simt, "%s %s (bus %.2f V)", l.dropped ? "DROPOUT" : "RESTART", loadName[k].c_str(), model.volt[l.node] );
				prevDropped[k] = l.dropped;
			}
		}
		for (int k = 0; k < 3; k++)
		{
			if (model.fc[k].on != prevFcOn[k])
			{
				prevFcOn[k] = model.fc[k].on;
				if (!model.fc[k].on) Event( simt, "FC%d OFF (%.1f A when it stopped)", k + 1, model.fc[k].current );
			}
			if (model.ac[k].voltageAlarm != prevAcVoltage[k])
			{
				prevAcVoltage[k] = model.ac[k].voltageAlarm;
				Event( simt, "AC VOLTAGE C/W AC%d %s", k + 1, prevAcVoltage[k] ? "ON" : "OFF" );
			}
			if (model.ac[k].overloadAlarm != prevAcOverload[k])
			{
				prevAcOverload[k] = model.ac[k].overloadAlarm;
				Event( simt, "AC OVERLOAD C/W AC%d %s", k + 1, prevAcOverload[k] ? "ON" : "OFF" );
			}
		}
		for (int k = 0; k < INVERTER_COUNT; k++)
		{
			const Inverter& iv = model.inv[k];
			if (iv.latched != prevLatched[k])
			{
				prevLatched[k] = iv.latched;
				Event( simt, "INVERTER AC%d phase %c %s (%.1f A, %.1f V)", (k / 3) + 1, 'A' + (k % 3), iv.latched ? "TRIPPED by the sensor" : "released", iv.iOut, iv.vOut );
			}
			if (iv.acOn != prevAcOn[k])
			{
				prevAcOn[k] = iv.acOn;
				if (!iv.acOn && !iv.latched) Event( simt, "INVERTER AC%d phase %c disconnected", (k / 3) + 1, 'A' + (k % 3) );
			}
		}
		const bool uv = model.MainBusUndervolts(), sm = model.SmAlertVoltage() || model.ControlBusSmAlert();
		if (uv != prevUndervolts)
		{
			prevUndervolts = uv;
			Event( simt, "MAIN BUS UNDERVOLTS C/W %s (MNA %.2f, MNB %.2f, MNC %.2f V)", uv ? "ON" : "OFF", model.volt[N_MNA], model.volt[N_MNB], model.volt[N_MNC] );
		}
		if (sm != prevSmAlert)
		{
			prevSmAlert = sm;
			Event( simt, "SM ALERT low voltage %s", sm ? "ON" : "OFF" );
		}
		for (int k = 0; k < BRANCH_COUNT; k++)
		{
			if (model.br[k].closed != prevBr[k])
			{
				prevBr[k] = model.br[k].closed;
				static const char* NAME[15] = {"FC1-MNA", "FC2-MNB", "FC3-MNC", "TIE MNA-MNB", "TIE MNB-MNC", "TIE MNC-MNA", "FC1-ESS1BC", "FC2-ESS2CA", "FC3-ESS3AB",
					"MNB-ESS1BC", "MNC-ESS1BC", "MNC-ESS2CA", "MNA-ESS2CA", "MNA-ESS3AB", "MNB-ESS3AB"};
				char other[48];
				if (k >= 15) { sprintf_s( other, sizeof( other ), "EPS branch %d", k ); Event( simt, "CONNECTION %s %s", other, model.br[k].closed ? "CLOSED" : "OPEN" ); }
				else Event( simt, "CONNECTION %s %s", NAME[k], model.br[k].closed ? "CLOSED" : "OPEN" );
			}
		}
		// once when it happens (the network is solved every step)
		if (model.converged != prevConverged)
		{
			prevConverged = model.converged;
			Event( simt, model.converged ? "the network converges again" : "the network did not converge (the voltages are the best found)" );
		}

		// the periodic lines
		if ((simt - logTime) >= loads::LOG_PERIOD)
		{
			logTime = simt;
			double loss = 0.0;
			for (int k = 0; k < BRANCH_COUNT; k++) loss += model.br[k].current * (model.volt[model.br[k].a] - model.volt[model.br[k].b]);
			// the power lost in the distribution (the figure of JSC for a mission: 193 kWh of 3527 kWh, ~0.75-1.16 kW on average): DC feeders, branches and AC cables behind the inverters
			w->Line( "LOSS t=%.1f feeders=%.1f ac=%.1f branches=%.1f load=%.0f generated=%.0f", simt, model.FeederLoss(), model.AcCableLoss(), model.BranchLoss(), model.LoadPower(), model.GeneratedPower() );
			w->Line( "BUS t=%.1f MN %.2f %.2f %.2f ESS %.2f %.2f %.2f gen=%.3f kW load=%.3f kW loss=%.1f W light=%.2f conv=%d", simt, model.volt[N_MNA], model.volt[N_MNB], model.volt[N_MNC],
				model.volt[N_ESS1BC], model.volt[N_ESS2CA], model.volt[N_ESS3AB], model.GeneratedPower() * 1.0e-3, model.LoadPower() * 1.0e-3, loss, lightFactor, model.converged ? 1 : 0 );
			for (int k = 0; k < 3; k++)
			{
				const FuelCell& f = model.fc[k];
				w->Line( "FC t=%.1f cell=%d on=%d run=%.0f V=%.2f I=%.1f P=%.3f Ah=%.1f wear=%.3f O2=%.3f H2=%.4f fault=%d/%.0f T=%.0f reg=%.0f cable=%.0f", simt, k + 1, f.on ? 1 : 0, f.runTime, f.voltage, f.current, f.voltage * f.current * 1.0e-3,
					f.ampHours, Degradation( f ), f.o2Used, f.h2Used, f.fault, f.faultTime, epsmodel::FcStackTemp( f ), f.regT, model.br[BR_FC_MAIN + k].tempC );
				const Inverter* iv = &model.inv[3 * k];
				w->Line( "AC t=%.1f bus=%d V=%.1f/%.1f/%.1f I=%.2f/%.2f/%.2f cw_v=%d cw_o=%d mode=%d", simt, k + 1, iv[0].vOut, iv[1].vOut, iv[2].vOut, iv[0].iOut, iv[1].iOut, iv[2].iOut,
					model.ac[k].voltageAlarm ? 1 : 0, model.ac[k].overloadAlarm ? 1 : 0, model.ac[k].mode );
			}
		}
		if ((simt - logLoadTime) >= loads::LOG_LOAD_PERIOD)
		{
			logLoadTime = simt;
			for (int k = 0; k < model.LoadCount(); k++)
			{
				const Load& l = model.load[k];
				if (!l.on && !l.dropped && !l.tripped) continue;
				const double v = model.volt[l.node];
				w->Line( "LOAD t=%.1f %s V=%.2f I=%.2f P=%.0f %s", simt, loadName[k].c_str(), v, l.current, l.current * v, l.tripped ? "TRIPPED" : (l.dropped ? "DROPPED" : "ON") );
			}
		}
	}

	void PowerSystem::OnSaveState( FILEHANDLE scn ) const
	{
		char buf[256];
		for (int k = 0; k < 3; k++)
		{
			const FuelCell& f = model.fc[k];
			sprintf_s( buf, sizeof( buf ), "%d %d %.1f %.4f %.5f %.5f %.5f %d %.1f %.2f %.2f %.1f %.2f %.2f", k, f.on ? 1 : 0, f.runTime, f.ampHours, f.o2Used, f.h2Used, f.waterMade, f.fault, f.faultTime, f.startT, f.offT, f.offTime, f.overheatF, f.regT );
			oapiWriteScenario_string( scn, "FC", buf );
		}
		char br[BRANCH_COUNT + 1];
		for (int k = 0; k < BRANCH_COUNT; k++) br[k] = model.br[k].closed ? '1' : '0';
		br[BRANCH_COUNT] = '\0';
		oapiWriteScenario_string( scn, "CONNECTIONS", br );
		sprintf_s( buf, sizeof( buf ), "%d %d %d", tieSwitch[0] ? 1 : 0, tieSwitch[1] ? 1 : 0, tieSwitch[2] ? 1 : 0 );
		oapiWriteScenario_string( scn, "TIES", buf );
		char inv[(3 * INVERTER_COUNT) + 1];
		for (int k = 0; k < INVERTER_COUNT; k++)
		{
			inv[3 * k] = model.inv[k].pwrOn ? '1' : '0';
			inv[(3 * k) + 1] = model.inv[k].acOn ? '1' : '0';
			inv[(3 * k) + 2] = model.inv[k].latched ? '1' : '0';
		}
		inv[3 * INVERTER_COUNT] = '\0';
		oapiWriteScenario_string( scn, "INVERTERS", inv );
		// the heat of the cables: the temperature of each, and the flags (smoke, fire, burnt through) of each as three digits
		char cab[(BRANCH_COUNT * 16) + 1];
		int cn = 0;
		for (int k = 0; k < BRANCH_COUNT; k++)
		{
			const Branch& b = model.br[k];
			cn += sprintf_s( cab + cn, sizeof( cab ) - cn, "%s%.1f:%d%d%d", (k > 0) ? " " : "", b.tempC, b.smoke ? 1 : 0, b.fire ? 1 : 0, b.burnt ? 1 : 0 );
		}
		oapiWriteScenario_string( scn, "CABLES", cab );
		const unsigned long long auxMask = model.AuxTripMask();
		if (auxMask != 0) { sprintf_s( buf, sizeof( buf ), "%llx", auxMask ); oapiWriteScenario_string( scn, "AUX_TRIP", buf ); }
		sprintf_s( buf, sizeof( buf ), "%x", model.AuxPosMask() );
		oapiWriteScenario_string( scn, "AUX_POS", buf );
		sprintf_s( buf, sizeof( buf ), "%x", model.PriPlStateMask() );
		oapiWriteScenario_string( scn, "PRIPL_ST", buf );
		// Persist the protection of physical equipment feeds, independently of
		// the order of the numerical loads in different cockpit configurations.
		for (const Consumer& c : consumers)
		{
			if (!EquipmentBranch( c.kind )) continue;
			const Load& l = model.load[c.index];
			if (!l.tripped && !l.dropped && (l.heat == 0.0) && (l.underTime == 0.0) && (l.restartTime == 0.0)) continue;
			sprintf_s( buf, sizeof( buf ), "%d %d %d %d %.17g %.17g %.17g %d", c.kind, c.unit, l.tripped ? 1 : 0, l.dropped ? 1 : 0, l.heat, l.underTime, l.restartTime, loadSwPrev[c.index] ? 1 : 0 );
			oapiWriteScenario_string( scn, "LOAD_PROTECTION", buf );
		}
		sprintf_s( buf, sizeof( buf ), "%d", pdGroups );
		if (pdGroups != 0) oapiWriteScenario_string( scn, "PWRDN_GRPS", buf );
		sprintf_s( buf, sizeof( buf ), "%d", gseEnabled ? 1 : 0 );
		if (!gseEnabled) oapiWriteScenario_string( scn, "GSE_PWR", buf );
		if (twoCellOverTime > 0.0 || twoCellOverLogged)
		{
			sprintf_s( buf, sizeof( buf ), "%.17g %d", twoCellOverTime, twoCellOverLogged ? 1 : 0 );
			oapiWriteScenario_string( scn, "POWERDOWN", buf );
		}
	}

	bool PowerSystem::OnParseLine( const char* line )
	{
		if (!_strnicmp( line, "LOAD_PROTECTION ", 16 ))
		{
			int kind = 0, unit = 0, tripped = 0, dropped = 0, switchPrev = 1;
			double heat = 0.0, underTime = 0.0, restartTime = 0.0;
			if ((sscanf_s( line + 16, "%d %d %d %d %lf %lf %lf %d", &kind, &unit, &tripped, &dropped, &heat, &underTime, &restartTime, &switchPrev ) == 8) &&
				EquipmentBranch( kind ) && (unit >= 0) && (unit < PROTECTED_UNITS) &&
				((tripped == 0) || (tripped == 1)) && ((dropped == 0) || (dropped == 1)) && ((switchPrev == 0) || (switchPrev == 1)) &&
				std::isfinite( heat ) && (heat >= 0.0) && std::isfinite( underTime ) && (underTime >= 0.0) && std::isfinite( restartTime ) && (restartTime >= 0.0))
			{
				const int index = protectedLoad[kind][unit];
				if (index >= 0)
				{
					Load& l = model.load[index];
					l.tripped = (tripped != 0);
					l.dropped = (dropped != 0);
					l.heat = heat;
					l.underTime = underTime;
					l.restartTime = restartTime;
					loadSwPrev[index] = (switchPrev != 0);
				}
			}
			return true;
		}
		if (!_strnicmp( line, "AUX_POS ", 8 ))
		{
			unsigned int m = 0;
			if (sscanf_s( line + 8, "%x", &m ) == 1) model.SetAuxPositions( m );
			return true;
		}
		if (!_strnicmp( line, "PRIPL_ST ", 9 ))
		{
			unsigned int m = 0;
			if (sscanf_s( line + 9, "%x", &m ) == 1) model.SetPriPlStateMask( m );
			return true;
		}
		if (!_strnicmp( line, "AUX_TRIP ", 9 ))
		{
			unsigned long long m = 0;
			if (sscanf_s( line + 9, "%llx", &m ) == 1) model.SetAuxTripMask( m );
			return true;
		}
		if (!_strnicmp( line, "PWRDN_GRPS ", 11 ))
		{
			int m = 0;
			if (sscanf_s( line + 11, "%d", &m ) == 1)
			{
				pdGroups = m & 7;
				if (!(pdGroups & 1)) pdGroups &= ~6;// B and C only exist after A
				prevPdGroups = pdGroups;
			}
			return true;
		}
		if (!_strnicmp( line, "GSE_PWR ", 8 ))
		{
			int on = 1;
			if (sscanf_s( line + 8, "%d", &on ) == 1) gseEnabled = (on != 0);
			return true;
		}
		if (!_strnicmp( line, "POWERDOWN ", 10 ))
		{
			double elapsed = 0.0;
			int logged = 0;
			if ((sscanf_s( line + 10, "%lf %d", &elapsed, &logged ) == 2) &&
				std::isfinite( elapsed ) && (elapsed >= 0.0) && ((logged == 0) || (logged == 1)))
			{
				twoCellOverTime = (std::min)( elapsed, loads::TWO_CELL_HOLD_S );
				twoCellOverLogged = (logged == 1) && (twoCellOverTime >= loads::TWO_CELL_HOLD_S);
			}
			return true;
		}
		if (!_strnicmp( line, "FC ", 3 ))
		{
			int k = 0, on = 0, fault = 0;
			double run = 0.0, ah = 0.0, o2 = 0.0, h2 = 0.0, wa = 0.0, ft = 0.0;
			double st = FC_AMBIENT_F, ot = FC_AMBIENT_F, otime = 0.0, over = 0.0, reg = FC_REG_AMBIENT_F;
			const int n = sscanf_s( line + 3, "%d %d %lf %lf %lf %lf %lf %d %lf %lf %lf %lf %lf %lf", &k, &on, &run, &ah, &o2, &h2, &wa, &fault, &ft, &st, &ot, &otime, &over, &reg );
			if ((n >= 7) && (k >= 0) && (k < 3))
			{
				FuelCell& f = model.fc[k];
				f.on = (on != 0);
				f.runTime = run;
				f.ampHours = ah;
				f.o2Used = o2;
				f.h2Used = h2;
				f.waterMade = wa;
				f.fault = (n >= 9) ? fault : FC_FAULT_NONE;
				f.faultTime = (n >= 9) ? ft : 0.0;
				f.startT = (n >= 12) ? st : FC_AMBIENT_F;
				f.offT = (n >= 12) ? ot : FC_AMBIENT_F;
				f.offTime = (n >= 12) ? otime : 0.0;
				f.overheatF = (n >= 14) ? over : 0.0;
				f.regT = (n >= 14) ? reg : FC_REG_AMBIENT_F;
				prevFcOn[k] = f.on;
			}
			return true;
		}
		if (!_strnicmp( line, "CONNECTIONS ", 12 ))
		{
			const char* p = line + 12;
			for (int k = 0; (k < BRANCH_COUNT) && (p[k] != '\0'); k++) model.br[k].closed = (p[k] == '1');
			return true;
		}
		if (!_strnicmp( line, "TIES ", 5 ))
		{
			int a = 0, b = 0, c = 0;
			if (sscanf_s( line + 5, "%d %d %d", &a, &b, &c ) == 3)
			{
				tieSwitch[0] = (a != 0);
				tieSwitch[1] = (b != 0);
				tieSwitch[2] = (c != 0);
			}
			return true;
		}
		if (!_strnicmp( line, "CABLES ", 7 ))
		{
			const char* p = line + 7;
			for (int k = 0; (k < BRANCH_COUNT) && (*p != '\0'); k++)
			{
				double t = AMBIENT_C;
				int flags = 0;
				int used = 0;
				if (sscanf_s( p, "%lf:%d%n", &t, &flags, &used ) < 2) break;
				p += used;
				while (*p == ' ') p++;
				Branch& b = model.br[k];
				b.tempC = (t < AMBIENT_C) ? AMBIENT_C : t;
				b.rTemp = 1.0 + (COPPER_ALPHA * (b.tempC - AMBIENT_C));
				b.smoke = (flags / 100) != 0;
				b.fire = ((flags / 10) % 10) != 0;
				b.burnt = (flags % 10) != 0;
				if (b.burnt) b.closed = false;
			}
			return true;
		}
		if (!_strnicmp( line, "INVERTERS ", 10 ))
		{
			const char* p = line + 10;
			for (int k = 0; (k < INVERTER_COUNT) && (p[3 * k] != '\0') && (p[(3 * k) + 1] != '\0') && (p[(3 * k) + 2] != '\0'); k++)
			{
				model.inv[k].pwrOn = (p[3 * k] == '1');
				model.inv[k].acOn = (p[(3 * k) + 1] == '1');
				model.inv[k].latched = (p[(3 * k) + 2] == '1');
			}
			return true;
		}
		suppliesValid = false;
		return false;
	}
}
