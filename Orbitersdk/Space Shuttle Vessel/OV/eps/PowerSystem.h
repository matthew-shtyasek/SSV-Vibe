/****************************************************************************
  This file is part of Space Shuttle Vessel

  Electrical power system of the orbiter: the model of the network (EPSModel.h) with the switches and the talkbacks of the panel R1, the
  consumers of the other systems, the failures of the fuel cells, the use of the reactants of the PRSD and the log of the system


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
#ifndef _eps_POWERSYSTEM_H_
#define _eps_POWERSYSTEM_H_


#include "../AtlantisSubsystem.h"
#include "../EPSModel.h"
#include "../EPSItems.h"
#include "../EPSLines.h"
#include "../EPSNoise.h"
#include <DiscInPort.h>
#include <DiscOutPort.h>
#include <string>
#include <vector>


namespace dps
{
	class SimpleMDM;
}

namespace eps
{
	class PowerSystem: public AtlantisSubsystem
	{
	public:
		explicit PowerSystem( AtlantisSubsystemDirector* _director );

		bool SingleParamParseLine() const override {return true;};
		void Realize() override;
		void OnPreStep( double simt, double simdt, double mjd ) override;
		void OnSaveState( FILEHANDLE scn ) const override;
		bool OnParseLine( const char* line ) override;

		const epsmodel::Eps& Model( void ) const {return model;}
						epsmodel::Eps& Model( void ) {return model;}
		/** The power [W] that the consumer of that name takes now from its bus (0 when it is off or dropped out); for the tests. */
		double ConsumerPower( const std::string& name ) const;
		/** Number of low-voltage CNTL class-3 SM ALERT messages queued to a GPC so far. */
		uint32_t CntlSmAlertPostCount( void ) const {return cntlSmAlertPosts;}
	void SetCCTVMonitorDemand( unsigned int monitor, bool switchedOn, double brightness );
		/** The bus (epsmodel::Node) that the consumer of that name is on now (-1: no consumer of that name); for the tests. */
		int ConsumerBus( const std::string& name ) const;
		int ConsumerLoadIndex( const std::string& name ) const;
		// A branch that has tripped or dropped out cannot supply its device even
		// while the parent bus is healthy. Requests remain controlled by switches.
		bool GpcBranchAvailable( int unit ) const {return BranchAvailable( LK_GPC, unit );}
		bool MmuBranchAvailable( int unit ) const {return BranchAvailable( LK_MMU, unit );}
		bool IdpBranchAvailable( int unit ) const {return BranchAvailable( LK_IDP, unit );}
		bool MduBranchAvailable( int unit ) const {return BranchAvailable( LK_MDU, unit );}
		bool AdcBranchAvailable( int unit ) const {return BranchAvailable( LK_ADC, unit );}
		bool MtuBranchAvailable( int unit ) const {return BranchAvailable( LK_MTU, unit );}
		bool CctvBranchAvailable( int unit ) const {return BranchAvailable( LK_CCTV, unit );}
		bool MdmBranchAvailable( const dps::SimpleMDM* device, int input ) const;
		/** Voltage of a bus [V] (epsmodel::Node). */
		double BusVoltage( int node ) const {return model.volt[node];}
		bool ReacOpen( int cell ) const {return reacO2[cell].IsSet() && reacH2[cell].IsSet();}
		bool CoolantPumpOk( int cell ) const {return PumpsWork( cell );}
		/** The bus has power (its voltage is above the minimum of the equipment). */
		bool BusPowered( int node ) const {return model.volt[node] >= epsmodel::BUS_MIN_V;}
		/** Electronic equipment supply on a main or ESS bus: same SupplyStep hysteresis (hold, restart delay and margin) as GPCs/IDPs and EPS loads. */
		bool BusElectronicsPowered( int node ) const
		{
			if (!suppliesValid) return BusPowered( node );
			if (node >= epsmodel::N_MNA && node <= epsmodel::N_MNC) return !supply[node - epsmodel::N_MNA].lost;
			if (node >= epsmodel::N_ESS1BC && node <= epsmodel::N_ESS3AB) return !essSupply[node - epsmodel::N_ESS1BC].lost;
			return BusPowered( node );
		}
		/** Any of the three main buses and the three essential buses has power: the control buses of the switches, the lamps, the cameras and the displays are fed from them (a vessel with none is dark and its switches do nothing). */
		bool AnyDcBusPowered( void ) const
		{
			for (int n = epsmodel::N_MNA; n <= epsmodel::N_ESS3AB; n++)
				if (BusPowered( n )) return true;
			return false;
		}
		/** Any of the three main buses has power: the pyro circuits (the jettison of the RMS and of the Ku-band antenna) need it [E] (the pyro buses are not in the model). */
		bool AnyMainBusPowered( void ) const {return BusPowered( epsmodel::N_MNA ) || BusPowered( epsmodel::N_MNB ) || BusPowered( epsmodel::N_MNC );}
		/** An essential bus has power: it feeds the EPS switches, the GPC switches, the C/W, the emergency lighting, the audio panel and the master timing unit (COM 2.8: "essential buses supply power to switches that are
		 *  necessary to restore power to a failed main DC or AC bus and to essential electrical loads"). */
		bool AnyEssentialBusPowered( void ) const {return BusPowered( epsmodel::N_ESS1BC ) || BusPowered( epsmodel::N_ESS2CA ) || BusPowered( epsmodel::N_ESS3AB );}
		/** The master timing unit is powered by ESS 1BC (the cb MTU A) and by ESS 2CA (the cb MTU B): either of them keeps it (COM 2.6). */
		bool MtuPowered( void ) const {return (mtuCb[0].IsSet() && BusElectronicsPowered( epsmodel::N_ESS1BC ) && MtuBranchAvailable( 0 )) || (mtuCb[1].IsSet() && BusElectronicsPowered( epsmodel::N_ESS2CA ) && MtuBranchAvailable( 1 ));}
		/** The electronics unit of a fuel cell (0-2) has power: its essential bus (ESS 1BC, 2CA, 3AB for the cells 1, 2, 3 [E]); without it the cell runs but cannot be started, stopped or read (COM 2.8). */
		bool EcuPowered( int cell ) const {return BusPowered( epsmodel::N_ESS1BC + cell );}
		/** A fuel cell (0-2) fails: epsmodel::FC_FAULT_H2PUMP (flooded in about 7 minutes) or epsmodel::FC_FAULT_COOLANT (overheated in 6 minutes). For the scenarios and the training. */
		void FailFuelCell( int cell, int fault );

		/** Control buses of group (0 AB, 1 BC, 2 CA): any of the three above 24 V; SM ALERT of control buses below 24.5 V. */
		bool ControlGroupPowered( int group ) const {return model.ControlGroupPowered( group );}
		bool ControlBusPowered( int index ) const {return model.ControlBusPowered( index );}
		bool ControlBusSmAlert( void ) const {return model.ControlBusSmAlert();}
		/** MEC 1 (0) / MEC 2 (1) supply from main bus A / B [E] above 24 V (the O17 switch is checked by the MEC itself). */
		bool MecPowerOk( int mec ) const {return (mec >= 0) && (mec < 2) && (model.volt[epsmodel::N_MNA + mec] >= epsmodel::BUS_MIN_V) && BranchAvailable( LK_MEC, mec );}
		/** Ground power enabled by the ground power control (JSC 3.3.5); current flows only with the T-0 umbilical connected before liftoff. */
		bool GseEnabled( void ) const {return gseEnabled;}
		void SetGseEnabled( bool on ) {gseEnabled = on;}
		double GsePower( void ) const {return model.GsePower();}
		/** Source contactor to PRI PL: 0 FC 3, 1 MN B, 2 MN C, -1 none. */
		int PriPlSource( void ) const {return model.PriPlSource();}
		bool PriPlContactorClosed( int k ) const {return model.PriPlContactorClosed( k );}
		int PriPlClosedMask( void ) const {return model.PriPlClosedMask();}
		/** Per-vessel thermal GPC circulation pump priority owner (0 = none, 1..3 = pump number). Instance state, never process-global. */
		int GpcCircOwner( void ) const {return gpcCircOwner;}
		void SetGpcCircOwner( int o ) {gpcCircOwner = o;}
		/** Switchable NASA powerdown groups A (0), B (1), C (2) (Willsey & Bailey NTRS 20110000783: B and C only after A, C independent of B). */
		bool PowerdownGroup( int group ) const {return (group >= 0) && (group < 3) && (((pdGroups >> group) & 1) != 0);}
		void SetPowerdownGroup( int group, bool on );

	private:
		int gpcCircOwner = 0;// per-vessel SM GPC thermal circulation priority owner
		enum LoadKind {LK_FIXED = 0, LK_APU, LK_MDM, LK_CIRC, LK_GPC, LK_ITEM, LK_PHASE, LK_FC_HEATER, LK_CCTV, LK_MMU, LK_IDP, LK_MDU, LK_GPS,
			LK_MEC, LK_SRB, LK_ET, LK_RG, LK_COMM, LK_CNTLD, LK_MTU, LK_ADC};

		struct Consumer
		{
			int index;// in the model
			int kind;
			int unit;// APU, bus, hydraulic system; item of epsitems::ITEMS
			std::string name;
			double nominalW = 0.0;
		};

		epsmodel::Eps model;
		std::vector<Consumer> consumers;
		std::vector<std::string> loadName;
		// Indexed only for uniquely identified equipment feeds (largest group: 34 MDM inputs).
		static constexpr int PROTECTED_UNITS = 34;
		int protectedLoad[LK_ADC + 1][PROTECTED_UNITS];
		bool BranchAvailable( int kind, int unit ) const;
		static bool EquipmentBranch( int kind );

		discsignals::DiscInPort sw[epslines::SW_LINES];
		bool swPrev[epslines::SW_LINES];
		double startHold[3];// [s] that the START lever of each fuel cell is held (the cell starts when the pump of the coolant has its pressure, COM 2.8)
		bool prevStartHeld[3];
		discsignals::DiscOutPort tb[epslines::TBL_LINES];
		discsignals::DiscInPort reacO2[3], reacH2[3];// the reactant valves of each fuel cell are open (PRSD)
		discsignals::DiscInPort floodLine[10];// PLB_LIGHTS: the floodlights of the bay, the docking light and the light of the arm (panel A7U)
		discsignals::DiscOutPort cwOut[15];// C/W parameters (0 to 5 V): bus voltages / 8, AC voltage and overload sensors, reactant valves (bundle EPS_CW)
		discsignals::DiscInPort meterSel1[9], meterSel2[10];// panel F9: AC (AC1 to AC3 by phase) and DC (signal strength, ESS, main, fuel cell) selectors
		discsignals::DiscInPort stackSel[2];// panel O2: FUEL CELL STACK TEMP selector (pin 0: FC 3, pin 1: FC 1, none: FC 2)
		discsignals::DiscOutPort stackMeter;// panel O2: the stack out temperature (0 to 5 V of the dial)
		discsignals::DiscOutPort meterOut[3];// panel F9: AC volts, DC volts, DC amps (0 to 5 V of the dial)
		discsignals::DiscOutPort cwStack[3];// C/W parameters: stack out temperature of each fuel cell (bundle EPS_CW2, lines 3-5)
		discsignals::DiscOutPort cwPump[3];// C/W parameters: coolant pump of each fuel cell works (bundle EPS_CW2)
		discsignals::DiscOutPort mainLost[3];// the supply of the electronics of the main bus A, B, C is lost (bundle EPS_MAIN_LOST: the MDMs read it; no line set = supplied)
		epsmodel::SupplyState supply[3];
		discsignals::DiscOutPort essLost[3];// the same for the essential buses 1BC, 2CA, 3AB (lines 3 to 5 of EPS_MAIN_LOST: the GPCs read them, they control the RPCs of the GPCs)
		epsmodel::SupplyState essSupply[3];
		bool suppliesValid = false;
		void UpdateSupplies( double simt, double simdt );
		/** The main bus (0 to 2) of the circulation pump 1 to 3 by the switch of the panel A12; -1 = OFF. */
		int CircBus( int pump ) const;
		double acItemW[3];// [W] the AC equipment of the items that is on, by AC bus (AC 1..3, spread over its three phases for three-phase loads)
		double acItemStartVa[3];// [VA] additional starting apparent power of the AC motors by AC bus
		double acMotorTime[epsitems::ITEM_COUNT];// [s] running time of each AC motor item
		bool acMotorWasOn[epsitems::ITEM_COUNT];
		static constexpr int MDM_COUNT = 17;// the MDMs of the vehicle (dps::SimpleMDM_*): each takes its power from two power inputs
		dps::SimpleMDM* mdm[MDM_COUNT] = {};// found at the first step (all the subsystems are made then)
		int mdmBus[MDM_COUNT * 2];// the main bus (0 = A, 1 = B, 2 = C; -1 none) that each power input of each MDM uses now
		bool mdmBound = false;// the MDMs are looked up once, at the first step
		void BindMdms( void );
		discsignals::DiscInPort gpcPower[5];// GPC POWER 1-5 of the panel O6 (ON)
		discsignals::DiscInPort gpcHalt[5], gpcRun[5];// GPC MODE 1-5 of the panel O6: HALT, RUN (neither: STBY)
		discsignals::DiscInPort idpSwitch[4];// the switches IDP/CRT POWER 1 to 4 (bundle C2_A12A1_A12A2_IDP, lines 0 to 3)
		discsignals::DiscInPort mduBreaker[11];// the breakers of the MDUs (panel R14, bundle R14_MDU_CB, the line is the number of the MDU)
		discsignals::DiscInPort mduKnobOff[11];// bezel POWER knob OFF of each MDU (bundle MDU_KNOB_OFF, line set = off)
		discsignals::DiscInPort adcCb[2];// breakers of the ADC pair groups on R14 (bundle R14_ADC_CB: 0 = ADC 1A/2A MN A, 1 = ADC 1B/2B MN B)
		discsignals::DiscInPort mtuCb[2];// breakers MTU A and MTU B on O13 (bundle MTU_CB lines 0 and 1)
		uint32_t cntlSmAlertPosted = 0;// bitmask of control buses (0 to 8) whose low-voltage class 3 fault has been posted and not yet recovered
		uint32_t cntlSmAlertPosts = 0;// number of low-voltage CNTL class-3 faults queued to a GPC (diagnostics and tests)
		void UpdateCntlSmAlerts( void );
		bool glassCockpit = false;// the flight has the glass cockpit (the loads of the displays are those of the IDPs and the MDUs)
		discsignals::DiscInPort mmuPower[2];// the switches MMU 1 and MMU 2 (panels O14 and O15, bundle MMU_POWER)
		discsignals::DiscInPort circPanel;// the panel A12 is there (without it every pump is on its own bus)
		discsignals::DiscInPort circUp[3], circDown[3];// IDC CIRC PUMP POWER 1 to 3 of the panel A12 (bundle A12_CIRC_PUMPS): up = the main bus of the same number, down = the next one, none = OFF
		discsignals::DiscInPort gpsLine[12];// the switches of the GPS on the panel A13 (bundle A13_GPS, vc::aftlines)
		discsignals::DiscInPort apuHeater[6];// APU HEATER TANK/FUEL LINE/H2O SYS 1A, 1B, 2A, 2B, 3A, 3B of the panel A12 on AUTO (bundle A12_APU_HEATERS)
		discsignals::DiscInPort gpcSleep[5];// the GPC is in sleep mode (HALT for 4.5 minutes; set by the computer hardware on the bundle of the GPC)
		bool first;
		double mecoSinceS = 1.0e9;// seconds since leaving the ascent MM group (MECO proxy for the MECO+7 s valve loads [E]); huge when not applicable
		bool mecoPhaseInit = false, prevAscentPhase = false;
		int pdGroups = 0, prevPdGroups = 0;// bitmask of active powerdown groups A, B, C
		bool gseEnabled = true;
		int prevPlSwitchKey[4];// last switch combination of PRI, AFT, CABIN, AUX for resetting tripped interface contactors on a switch cycle
		bool loadSwPrev[epsmodel::MAX_LOADS];// previous switch position of switch-fed consumers for RPC reset on cycling
		int circLoad[3];// model load index of each hydraulic circulation pump
		discsignals::DiscInPort mecSwitch[2];// O17 MEC 1 and MEC 2 switches
		double PowerdownLightFactor( void ) const {return (pdGroups & 4) ? 0.10 : ((pdGroups & 2) ? 0.15 : 1.0);}
		double twoCellOverTime = 0.0;// [s] that the load has been over the limit of two cells with a cell lost
		bool twoCellOverLogged = false;
		bool tieSwitch[3];// MN BUS TIE A, B, C
		double reacClosedTime[3];// [s] a fuel cell without a reactant
		double pumpLostTime[3];// [s] a fuel cell with no AC power for its pumps
		double prevO2[3], prevH2[3];// reactants used when the PRSD was last charged [lb]
		bool tolApplied, tolOn, tolLogged;
		double tolScale;
		uint64_t tolSeed;
		double lightFactor;// share of the lighting that has AC power
		// Until a cockpit monitor publishes its state, retain the previous aggregate load.
		double cctvMonitorW[2]{35.0, 35.0};
		epsnoise::Jitter jFcV[3], jFcI[3], jBus[3], jEss[3], jAc[9];// jitter of the meters of the panel F9 (the needles are never perfectly still)

		// the log
		double logTime, logLoadTime;
		bool prevTripped[epsmodel::MAX_LOADS], prevDropped[epsmodel::MAX_LOADS];
		bool prevReac[3];// the reactant valves at the last step (log)
		bool prevFcOn[3], prevAcOn[epsmodel::INVERTER_COUNT], prevLatched[epsmodel::INVERTER_COUNT];
		bool prevCableSmoke[epsmodel::BRANCH_COUNT] = {}, prevCableFire[epsmodel::BRANCH_COUNT] = {}, prevCableBurnt[epsmodel::BRANCH_COUNT] = {};
		bool prevUndervolts, prevSmAlert, prevAcVoltage[3], prevAcOverload[3], prevConverged;
		bool prevBr[epsmodel::BRANCH_COUNT];

		void BuildConsumers( void );
		void ReadSwitches( double simt );
		void UpdateConsumers( double simdt );
		bool RouteGpcLoads( bool retainCurrent );
		void UpdateFuelCells( double simt, double simdt );
		void UpdateCables( double simt );
		void UpdateFaults( double simt, double simdt );
		void UpdateDependencies( void );
		void UseReactants( void );
		void PublishTalkbacks( void );
		void PublishMeters( void );
		void ApplyTolerances( void );
		void Event( double simt, const char* format, ... );
		void LogStep( double simt );
		bool Edge( int line ) const;
		bool Level( int line ) const {return sw[line].IsSet();}
		bool PumpsWork( int cell ) const;
	};
}


#endif// _eps_POWERSYSTEM_H_
