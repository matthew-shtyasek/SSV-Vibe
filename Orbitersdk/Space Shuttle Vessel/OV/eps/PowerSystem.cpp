// Electrical power system: ties the network model of EPSModel.h to the switches, talkbacks and loads of the vehicle, and writes the EPS log.
#include "PowerSystem.h"
#include "PRSD.h"
#include "../Atlantis.h"
#include "../SSVOptions.h"
#include "../APU.h"
#include "../WSB.h"
#include "../CabinLighting.h"
#include "../RCSFeed.h"
#include "../RMS.h"
#include "../EPSItems.h"
#include <OrbiterAPI.h>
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
			{"OFI", 1050.0},// 174 kWh, operational flight instrumentation
			{"CRTs", 610.0},// 102 kWh
			{"COMMUNICATIONS", 490.0},// 82 kWh, Ku-band and S-band
			{"REACTION JET DRIVERS", 200.0},// 33 kWh
			{"OTHER D&C", 64.0},// 38 kWh less the two memory units
			{"SMALL COMPONENTS", 240.0}// 40 kWh
		};
		// each GPC (CPU and IOP) by its mode: JSC-12561 (1980, AP-101B): CPU 313/308/246 W and IOP 340/313/313 W in RUN, STANDBY, HALT; the COM (AP-101S) gives 560 W
		inline constexpr double GPC_RUN_W = 313.0 + 340.0;
		inline constexpr double GPC_STBY_W = 308.0 + 313.0;
		inline constexpr double GPC_HALT_W = 246.0 + 313.0;
		inline constexpr int GPC_COUNT = 5;// each is on when its switch GPC POWER (panel O6) is ON; the 338 kWh of the table are 3.6 on average over the mission
		inline constexpr double MDM_W = 66.0;// each: the 54 kWh of the flight critical MDMs are 5 of "less than 80 W"
		inline constexpr int MDM_COUNT = 5;
		inline constexpr double MMU_W = 83.0;// each, COM 2.6: two units on MNA and MNB
		inline constexpr double CIRC_PUMP_W = 2400.0;// each hydraulic circulation pump, COM 2.1
		inline constexpr double ESSENTIAL_W = 100.0;// [E] control on each essential bus
		inline constexpr double APU_W = 250.0;// [E] controller, fuel pump and heaters of a running APU
		inline constexpr double APU_RATED_A = 20.0;
		inline constexpr double APU_RUNNING_PCT = 10.0;// speed from which it counts as running
		// AC equipment, mean power at its terminals, shared by the nine phases: Freon pumps 194 kWh, avionics fans 134, cabin fan 105, water pumps 58, ECLSS 74
		inline constexpr double AC_EQUIPMENT_W = 1170.0 + 810.0 + 630.0 + 350.0 + 450.0;
		inline constexpr double FCP_AC_W = 670.0 / 3.0;// per cell: the operation of the cell (112 kWh), its pumps are three-phase
		inline constexpr double VALVE_VA = 50.0;// [E] per phase for each OMS/RCS valve that moves (three-phase motor)
		inline constexpr double LIGHT_FLOOD_W = 1100.0;// the floodlights all on; with the panel lights 1.5 kW (COM: 1 to 2 kW)
		inline constexpr double LIGHT_PANEL_W = 400.0;// panel, instrument and annunciator lights at the full level of their knobs
		inline constexpr double PF_BASE = 0.9;
		// share of the phases (rows: AC1, AC2, AC3; columns: A, B, C) in the equipment of the AC buses: the currents of the example of SM SYS SUMM 1 (COM 2.8: A 4.3 6.3 2.1, B 5.5 6.6 2.2, C 3.1 5.0 3.2) over their mean 4.2556 A
		inline constexpr double AC_PHASE_WEIGHT[3][3] = {{4.3 / 4.2556, 5.5 / 4.2556, 3.1 / 4.2556}, {6.3 / 4.2556, 6.6 / 4.2556, 5.0 / 4.2556}, {2.1 / 4.2556, 2.2 / 4.2556, 3.2 / 4.2556}};
		inline constexpr double PF_PUMP = 0.8;
		inline constexpr double CIRC_MIN_V = 20.0;// [V] [E] the motor of the circulation pump does not turn below this voltage; its speed follows the voltage over 28 V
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
		prevUndervolts( false ), prevSmAlert( false )
	{
		for (int k = 0; k < SW_LINES; k++) swPrev[k] = false;
		for (int k = 0; k < 3; k++) acItemW[k] = 0.0;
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
		auto add = [this]( const std::string& what, int node, double w, double rated, int kind, int unit )
		{
			const int i = model.AddLoad( node, w, rated );
			if (i < 0) return;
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
			// the motors of the retention latches, of the MPMs and of the MRLs start with a current several times the steady one [E]
			if ((kind == LK_ITEM) && ((epsitems::ITEMS[unit].rule == epsitems::R_MPM_MOTOR) || (epsitems::ITEMS[unit].rule == epsitems::R_MRL_MOTOR) || (epsitems::ITEMS[unit].rule == epsitems::R_PL_MOTOR)))
			{
				model.load[i].inrushK = epsmodel::MOTOR_INRUSH_K;
				model.load[i].inrushTau = epsmodel::MOTOR_INRUSH_TAU;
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
			consumers.push_back( c );
		};
		for (const loads::Group& g : loads::DC_GROUPS)
			for (int b = 0; b < 3; b++) add( std::string( g.name ) + " " + BUS[b], N_MNA + b, g.w / 3.0, 0.0, LK_FIXED, b );
		for (int b = 0; b < 3; b++)
		{
			char n[48];
			sprintf_s( n, sizeof( n ), "APU %d", b + 1 );
			add( n, N_MNA + b, loads::APU_W, loads::APU_RATED_A, LK_APU, b );
			sprintf_s( n, sizeof( n ), "CONTROL %s", ESS[b] );
			add( n, N_ESS1BC + b, loads::ESSENTIAL_W, 0.0, LK_FIXED, b );
			sprintf_s( n, sizeof( n ), "HYD CIRC PUMP %d", b + 1 );
			add( n, N_MNA + b, loads::CIRC_PUMP_W, 0.0, LK_CIRC, b );
		}
		for (int g = 0; g < loads::GPC_COUNT; g++)
		{
			char n[16];
			sprintf_s( n, sizeof( n ), "GPC %d", g + 1 );
			add( n, N_MNA + (g % 3), loads::GPC_RUN_W, 0.0, LK_GPC, g );
		}
		for (int d = 0; d < loads::MDM_COUNT; d++)
		{
			char n[24];
			sprintf_s( n, sizeof( n ), "FLIGHT CRITICAL MDM %d", d + 1 );
			add( n, N_MNA + (d % 3), loads::MDM_W, 0.0, LK_REDUNDANT, d % 3 );
		}
		// the equipment by position (EPSItems.h): [E] the bus of each item is chosen in turn, the baseline does not say it
		for (int k = 0; k < epsitems::ITEM_COUNT; k++)
		{
			if (epsitems::ITEMS[k].ac) continue;// the AC items are added to the phases of the buses
			add( epsitems::ITEMS[k].name, N_MNA + (k % 3), 1.0, 0.0, LK_ITEM, k );
		}
		add( "MMU 1 MNA", N_MNA, loads::MMU_W, 0.0, LK_FIXED, 0 );
		add( "MMU 2 MNB", N_MNB, loads::MMU_W, 0.0, LK_FIXED, 1 );
		loadName.resize( MAX_LOADS );
		for (const Consumer& c : consumers) loadName[c.index] = c.name;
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
		}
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
		discsignals::DiscreteBundle* pFlood = BundleManager()->CreateBundle( "PLB_LIGHTS", 16 );
		for (int l = 0; l < 10; l++) floodLine[l].Connect( pFlood, l );
		discsignals::DiscreteBundle* pPrsd = BundleManager()->CreateBundle( "PRSD_ValvePositions", 16 );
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

	void PowerSystem::ReadSwitches( double simt )
	{
		if (first)
		{
			for (int l = 0; l < SW_LINES; l++) swPrev[l] = sw[l].IsSet();
			first = false;
		}
		static const char* CELL[3] = {"A", "B", "C"};
		for (int k = 0; k < 3; k++)
		{
			if (Edge( SW_FCBUS_ON + k ))
			{
				model.br[BR_FC_MAIN + k].closed = true;
				Event( simt, "SWITCH FC/MAIN BUS %s ON", CELL[k] );
			}
			if (Edge( SW_FCBUS_OFF + k ))
			{
				model.br[BR_FC_MAIN + k].closed = false;
				Event( simt, "SWITCH FC/MAIN BUS %s OFF", CELL[k] );
			}
			if (Edge( SW_TIE_ON + k ))
			{
				tieSwitch[k] = true;
				Event( simt, "SWITCH MN BUS TIE %s ON", CELL[k] );
			}
			if (Edge( SW_TIE_OFF + k ))
			{
				tieSwitch[k] = false;
				Event( simt, "SWITCH MN BUS TIE %s OFF", CELL[k] );
			}
			// the inverters of AC bus k+1: the control power of each phase is its AC CONTR circuit breaker
			for (int p = 0; p < 3; p++)
			{
				const int i = (3 * k) + p;
				const bool cb = Level( CB_AC_CONTR + i );
				Inverter& iv = model.inv[i];
				if (!cb && (iv.acOn || iv.pwrOn))
				{
					// without the control power the contactors of the phase open: the inverter drops (the switches must be set again once the breaker is closed) [E]
					iv.acOn = false;
					iv.pwrOn = false;
					Event( simt, "AC CONTR AC%d phase %c breaker open: the inverter is disconnected", k + 1, 'A' + p );
				}
				if (Edge( SW_INVPWR_ON + k ) && cb) iv.pwrOn = true;
				if (Edge( SW_INVPWR_OFF + k )) iv.pwrOn = false;
				if (Edge( SW_INVAC_ON + k ) && cb && !iv.latched) iv.acOn = true;
				if (Edge( SW_INVAC_OFF + k )) iv.acOn = false;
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
			const bool startHeld = sw[SW_FC_START + k].IsSet();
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
			if (Edge( SW_FC_STOP + k ))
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
			// flooded (the H2 pump failed): it gives nothing at the end of its time
			if ((f.fault == FC_FAULT_H2PUMP) && (f.faultTime >= FC_H2PUMP_DEAD_TIME))
			{
				FcStop( f );
				Event( simt, "FC%d LOST: flooded (the H2 pump/water separator failed %.0f s ago)", k + 1, f.faultTime );
			}
		}
	}

	void PowerSystem::UpdateConsumers( void )
	{
		epsitems::Context ctx;
		ctx.mm = static_cast<int>(STS()->GetGPCMajorMode());
		const RMS* rms = STS()->GetRMS();
		if (rms != NULL)
		{
			ctx.rmsOn = rms->IsPowered();
			ctx.rmsBackup = rms->IsBackupPower();
			ctx.rmsMotorsW = rms->GetMotorPower();
			ctx.mpmMotors = rms->GetMpmMotorsRunning();
			for (int i = 0; i < 3; i++) ctx.mrlMotors[i] = rms->GetMrlMotorsRunning( i );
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
				case LK_CIRC:
				{
					WSB* w = STS()->GetWSB( c.unit + 1 );
					l.on = (w != NULL) && w->CirculationPumpRunning();
					break;
				}
				case LK_GPC:
				case LK_REDUNDANT:
				{
					// powered through RPCs from the three main buses: it uses its own and takes another one when its bus is lost
					const int pref = (c.kind == LK_GPC) ? (c.unit % 3) : c.unit;
					int best = N_MNA + pref;
					double bv = model.volt[best];
					if (bv < BUS_UNDERVOLT_CW)
						for (int b = 0; b < 3; b++)
							if (model.volt[N_MNA + b] > (bv + 0.5))
							{
								best = N_MNA + b;
								bv = model.volt[best];
							}
					l.node = best;
					l.on = (c.kind == LK_GPC) ? gpcPower[c.unit].IsSet() : true;
					if (c.kind == LK_GPC) l.power = gpcRun[c.unit].IsSet() ? loads::GPC_RUN_W : (gpcHalt[c.unit].IsSet() ? loads::GPC_HALT_W : loads::GPC_STBY_W);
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
		}
		for (int b = 0; b < AC_BUS_COUNT; b++) acItemW[b] = 0.0;
		for (int k = 0; k < epsitems::ITEM_COUNT; k++)
		{
			if (epsitems::ITEMS[k].ac) acItemW[k % 3] += epsitems::Watts( epsitems::ITEMS[k], ctx );
		}
		// the lighting: its power follows the floodlights that are on and the knobs of the panel lights
		CabinLighting* cl = STS()->GetCabinLighting();
		const double lightW = (cl != NULL) ? ((loads::LIGHT_FLOOD_W * cl->GetMeanFloodLevel()) + (loads::LIGHT_PANEL_W * cl->GetMeanPanelScale())) : 0.0;
		// AC loads of the phase buses: the equipment (shared by the nine phases), the lighting, the pumps of the fuel cell of the bus, and the motors of the OMS/RCS valves that move
		const RCSFeed* rf = STS()->GetRCSFeed();
		for (int b = 0; b < AC_BUS_COUNT; b++)
		{
			// the equipment is not shared equally by the phases: the weights are the currents of the example of SM SYS SUMM 1 (COM 2.8), the mean of them is 1
			for (int ph = 0; ph < 3; ph++)
			{
				double pw = (((loads::AC_EQUIPMENT_W + lightW) / INVERTER_COUNT) * loads::AC_PHASE_WEIGHT[b][ph]) + (acItemW[b] / 3.0);// W per phase
				double va = pw / loads::PF_BASE;
				if (model.fc[b].on && (model.fc[b].fault != FC_FAULT_COOLANT))
				{
					const double p = loads::FCP_AC_W / 3.0;
					pw += p;
					va += p / loads::PF_PUMP;
				}
				if (rf != NULL)
				{
					const double v = loads::VALVE_VA * rf->MovingValves( b );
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
			const double v = model.volt[N_MNA + s - 1];
			w->SetCirculationPower( v >= loads::CIRC_MIN_V, (v >= 28.0) ? 1.0 : (v / 28.0) );
		}
		int live = 0;
		for (int k = 0; k < INVERTER_COUNT; k++)
			if (model.inv[k].acOn && (model.inv[k].vOut > 100.0)) live++;
		lightFactor = static_cast<double>(live) / INVERTER_COUNT;
		CabinLighting* cl = STS()->GetCabinLighting();
		if (cl != NULL) cl->SetPowerFactor( lightFactor );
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
			put( TBL_INVPWR_OFF + k, !(iv[0].pwrOn && iv[1].pwrOn && iv[2].pwrOn) );
			put( TBL_INVAC + k, iv[0].acOn && iv[1].acOn && iv[2].acOn );
			const FuelCell& f = model.fc[k];
			put( TBL_READY + k, FcReady( f ) );
			put( TBL_COOLANT + k, f.on && PumpsWork( k ) );

			// the C/W parameters: the limits of the PROM (0 to 5 V): the undervolt of a main bus is below 26.4 V = 3.3 V of 40 V full scale, the sensors of the AC
			// buses and the reactant valves are discretes, the pump of the cell below 4.8 V
			const double v = model.volt[N_MNA + k] / 8.0;
			cwOut[k].SetLine( static_cast<float>((v < 0.0) ? 0.0 : ((v > 5.0) ? 5.0 : v)) );
			cwOut[3 + k].SetLine( model.ac[k].voltageAlarm ? 5.0f : 0.0f );
			cwOut[6 + k].SetLine( model.ac[k].overloadAlarm ? 5.0f : 0.0f );
			cwOut[9 + k].SetLine( reacO2[k].IsSet() ? 5.0f : 0.0f );
			cwOut[12 + k].SetLine( reacH2[k].IsSet() ? 5.0f : 0.0f );
			cwPump[k].SetLine( (f.on && PumpsWork( k )) ? 5.0f : 0.0f );
			// the stack temperature of the C/W: the scale is -75 F at 0 V and 75 F per volt (the limits of the C/W, 3.3 V and 4.25 V, are the 172.5 F and 243.7 F of the COM 4.1)
			{
				const double sv = (epsmodel::FcStackTemp( f ) + 75.0) / 75.0;
				cwStack[k].SetLine( static_cast<float>((sv < 0.0) ? 0.0 : ((sv > 5.0) ? 5.0 : sv)) );
			}
		}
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
		for (int l = 0; l < SW_LINES; l++) swPrev[l] = sw[l].IsSet();// after all that read the edges of the switches (the levers of the cells too)
		UpdateConsumers();
		if (simdt > 0.0) model.Step( simdt );
		UseReactants();
		UpdateDependencies();
		PublishTalkbacks();
		LogStep( simt );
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
		const bool uv = model.MainBusUndervolts(), sm = model.SmAlertVoltage();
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
				static const char* NAME[BRANCH_COUNT] = {"FC1-MNA", "FC2-MNB", "FC3-MNC", "TIE MNA-MNB", "TIE MNB-MNC", "TIE MNC-MNA", "FC1-ESS1BC", "FC2-ESS2CA", "FC3-ESS3AB",
					"MNB-ESS1BC", "MNC-ESS1BC", "MNC-ESS2CA", "MNA-ESS2CA", "MNA-ESS3AB", "MNB-ESS3AB"};
				Event( simt, "CONNECTION %s %s", NAME[k], model.br[k].closed ? "CLOSED" : "OPEN" );
			}
		}
		if (!model.converged) Event( simt, "the network did not converge (the voltages are the best found)" );

		// the periodic lines
		if ((simt - logTime) >= loads::LOG_PERIOD)
		{
			logTime = simt;
			double loss = 0.0;
			for (int k = 0; k < BRANCH_COUNT; k++) loss += model.br[k].current * (model.volt[model.br[k].a] - model.volt[model.br[k].b]);
			// the power lost in the distribution (the figure of JSC for a mission: 124 kWh, 0.75 kW on average): calibration of the resistances of the feeders
			w->Line( "LOSS t=%.1f feeders=%.1f branches=%.1f load=%.0f generated=%.0f", simt, model.FeederLoss(), model.BranchLoss(), model.LoadPower(), model.GeneratedPower() );
			w->Line( "BUS t=%.1f MN %.2f %.2f %.2f ESS %.2f %.2f %.2f gen=%.3f kW load=%.3f kW loss=%.1f W light=%.2f conv=%d", simt, model.volt[N_MNA], model.volt[N_MNB], model.volt[N_MNC],
				model.volt[N_ESS1BC], model.volt[N_ESS2CA], model.volt[N_ESS3AB], model.GeneratedPower() * 1.0e-3, model.LoadPower() * 1.0e-3, loss, lightFactor, model.converged ? 1 : 0 );
			for (int k = 0; k < 3; k++)
			{
				const FuelCell& f = model.fc[k];
				w->Line( "FC t=%.1f cell=%d on=%d run=%.0f V=%.2f I=%.1f P=%.3f Ah=%.1f wear=%.3f O2=%.3f H2=%.4f fault=%d/%.0f T=%.0f", simt, k + 1, f.on ? 1 : 0, f.runTime, f.voltage, f.current, f.voltage * f.current * 1.0e-3,
					f.ampHours, Degradation( f ), f.o2Used, f.h2Used, f.fault, f.faultTime, epsmodel::FcStackTemp( f ) );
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
			sprintf_s( buf, sizeof( buf ), "%d %d %.1f %.4f %.5f %.5f %.5f %d %.1f %.2f %.2f %.1f", k, f.on ? 1 : 0, f.runTime, f.ampHours, f.o2Used, f.h2Used, f.waterMade, f.fault, f.faultTime, f.startT, f.offT, f.offTime );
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
	}

	bool PowerSystem::OnParseLine( const char* line )
	{
		if (!_strnicmp( line, "FC ", 3 ))
		{
			int k = 0, on = 0, fault = 0;
			double run = 0.0, ah = 0.0, o2 = 0.0, h2 = 0.0, wa = 0.0, ft = 0.0;
			double st = FC_AMBIENT_F, ot = FC_AMBIENT_F, otime = 0.0;
			const int n = sscanf_s( line + 3, "%d %d %lf %lf %lf %lf %lf %d %lf %lf %lf %lf", &k, &on, &run, &ah, &o2, &h2, &wa, &fault, &ft, &st, &ot, &otime );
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
		return false;
	}
}
