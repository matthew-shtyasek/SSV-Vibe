/****************************************************************************
  This file is part of Space Shuttle Vessel

  Hardware of the five general purpose computers (GPC): power, mode, initial program load

  Space Shuttle Vessel is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.

  See https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html or
  file SSV-LICENSE.txt for more details.

  **************************************************************************/
#ifndef _GPCHARDWARE_H_
#define _GPCHARDWARE_H_


#include "../AtlantisSubsystem.h"
#include <discsignals.h>


using namespace discsignals;


namespace dps
{
	/**
	 * The five GPCs as hardware (DPS Workbook USA005350, sections 2.1 and 3.1; PASS User's Guide OI-20; Flight Rule A7-7). Each unit has:
	 * - power: the switch GPC POWER (panel O6) and the RPCs from the main buses under the control of the essential buses (GPCPower.h). The AP-101S CMOS memory is volatile, but the internal
	 *   rechargeable BBU keeps it powered while GPC power is removed (without ECC correction); it is erased when the BBU charge runs out or overwritten by an IPL (Flight Rule A7-7, SCOM 2.6).
	 * - mode: the switch MODE (HALT, STBY, RUN). HALT is the hardware control (the firmware reads the switches; only an IPL can be done), STBY and RUN are the software control; a unit moded to RUN
	 *   starts the processing in OPS 0 (also after STBY or HALT). Power-up of a retained-memory unit is done in HALT (PASS User's Guide 2.3-1).
	 * - initial program load (IPL): in HALT with an MMU selected on IPL SOURCE the IPL pushbutton starts the microcode that loads the bootstrap loader (talkback IPL, then barberpole); the
	 *   mode switch to STBY loads the system software (OPS 0) from the MMU; the talkback goes to RUN when the load is complete. A load that cannot start (no MMU selected or the MMU has no
	 *   power) keeps the talkback in IPL until the power switch is cycled (JSC-12770, IPL microcode locks down the GPC).
	 * - sleep mode: a GPC powered ON in HALT with IPL SOURCE OFF for 4.5 minutes draws 56 W (ECC keeps running); IPL pushbutton is ignored in SLEEP (PASS User's Guide 2.3-1).
	 * Unit 1 hosts PASS GNC software, unit 2 PASS SM software and unit 5 BFS software (SimpleGPCSystem); units 3 and 4 have the same hardware and run no modeled software.
	 */
	class GPCHardware : public AtlantisSubsystem
	{
		public:
			static constexpr int UNIT_COUNT = 5;
			static constexpr double IPL_BOOTSTRAP_S = 6.0;// [s] [E] the microcode loads the bootstrap loader (the limit of the tape MMUs of the procedures is 2 minutes)
			static constexpr double IPL_SYSTEM_LOAD_S = 25.0;// [s] [E] the load of the system software (OPS 0) from the MMU, after the mode switch to STBY
			static constexpr double SLEEP_DELAY_S = 270.0;// [s] a GPC in HALT goes to sleep mode after 4.5 minutes (DPS Workbook, 2.1.1)
			static constexpr double BBU_FULL_BACKUP_S = 3600.0;// [s] [E] charge reserve of a full BBU for memory retention with power off (NASA gives no hour figure: A7-7 specifies risk growth, not a hard limit)
			static constexpr double BBU_RECHARGE_S = 3600.0;// [s] [E] time to recharge an empty BBU to full while GPC main power is applied ([E]: NASA states only that BBU charges with power applied)

			/** What the memory of a unit holds. */
			enum class Memory {EMPTY = 0, LOADER = 1, SYSTEM = 2};
			/** Who controls the unit. */
			enum class Phase {HARDWARE = 0, IPL_BOOT = 1, IPL_LOCKED = 2, LOADING = 3, SOFTWARE = 4};

			explicit GPCHardware( AtlantisSubsystemDirector* _director );

			void Realize( void ) override;
			void OnPreStep( double simt, double simdt, double mjd ) override;
			bool OnParseLine( const char* line ) override;
			bool SingleParamParseLine( void ) const override { return true; }
			void OnSaveState( FILEHANDLE scn ) const override;

			/** @param unit 1 to 5 */
			bool Powered( int unit ) const;
			/** @return true if the unit processes software: powered, under software control and with the switch MODE in RUN */
			bool Running( int unit ) const;
			/** @return true if the unit can output to the flight-critical buses: running, and the switch OUTPUT in NORMAL (not TERMINATE, not BACKUP) */
			bool OutputEnabled( int unit ) const;
			bool Sleeping( int unit ) const;
			Phase GetPhase( int unit ) const;
			Memory GetMemory( int unit ) const;
			/** @return how many times the unit has started the processing in OPS 0 (IPL and mode RUN, or STBY or HALT and mode RUN again); the first start of a scenario does not count */
			unsigned int RestartCount( int unit ) const;
			/** @return how many times the unit has left its set without the orderly STBY (power lost, or RUN directly to HALT): the GPCs that remain vote it out */
			unsigned int FailCount( int unit ) const;
			/** @return true if the unit (1 to 4: the PASS GPCs of the common set; the unit 5 is the BFS GPC) voted against the target unit (1 to 4): a vote is made when a unit leaves the set without the orderly STBY */
			bool Voted( int voter, int target ) const;
			/** @return the number of units that voted against the unit (1 to 4) */
			int VotesAgainst( int target ) const;
			/** @return true if the unit lights its own light on the GPC STATUS matrix (CAM, panel O1): two or more votes against it, and it has power */
			bool DiagonalLit( int unit ) const;
			/** The unit forgets the votes that it made (at the OPS transitions of the GNC computers in which it takes part, DPS Workbook 3.2.4.1). */
			void ResetVotes( int voter );
			/** @param mmu 1 or 2 @return true if the MMU has its power (switch on panels O14/O15 on and main bus A/B alive) and its data bus to the GPCs is not failed */
			bool MMUReady( int mmu ) const;
			/** Injects or clears an MMU 1/2 data bus failure (GPC <-> MMU bus; switch and power unchanged). */
			void SetMMUDataBusFailed( int mmu, bool failed );
			bool MMUDataBusFailed( int mmu ) const;
			/** BFS engage state of the backup flight controller latch (GPC 5 engaged). */
			bool BFSEngaged( void ) const {return bfsEngaged;}
			/** Momentary RHC button press, queued so even a short click reaches the BFC. side: 0 CDR, 1 PLT. */
			void RequestBfsEngage( unsigned int side );
			/** True if the unit MODE switch is in STBY. */
			bool InStandby( int unit ) const;
			/** @param mmu 1 or 2 @return true if the switch IPL SOURCE (panel O6) selects the MMU: it is reserved for an IPL */
			bool IPLSourceSelects( int mmu ) const;
			/** @return fraction of the BBU charge remaining, 0 to 1 (for diagnostics and tests) */
			double GetBBUCharge( int unit ) const;
			/** @return duration of the current continuous loss of main power [s] (0 while powered) */
			double GetPowerOffDuration( int unit ) const;
			/** @return epoch of the memory image: incremented when the memory is overwritten by IPL or lost on BBU depletion (not on power loss with a charged BBU) */
			unsigned int GetMemoryEpoch( int unit ) const;
			/** @return switch MODE position: 0 = HALT, 1 = STBY, 2 = RUN */
			int ModeSwitchPosition( int unit ) const;
			/** True while the unit is holding off software start after power application until MODE HALT is selected (retained memory not in HALT on power-up). */
			bool IsPowerOnHold( int unit ) const;

		private:
			enum class Mode {HALT, STBY, RUN};

			struct Unit
			{
				DiscInPort sw, halt, run, terminate, backup, iplPb;
				DiscOutPort outputTb, runTb, iplTb, sleepOut;
				bool powered = true;
				Memory memory = Memory::SYSTEM;
				Phase phase = Phase::SOFTWARE;
				double timer = 0.0;// [s] left in the bootstrap load or the system load
				double haltTime = 0.0;// [s] in HALT
				bool handover = true;// the software has the unit (talkback RUN), also in STBY after HALT
				bool processing = true;// the last step: software control and mode RUN
				bool iplPrev = false;
				unsigned int restarts = 0;
				unsigned int fails = 0;
				double bbuCharge = 1.0;// [0..1] remaining charge of the internal battery backup unit
				double powerOffS = 0.0;// [s] continuous duration without GPC main power
				unsigned int memEpoch = 0;// increments when memory content is invalidated (IPL overwrite, BBU exhausted)
				bool powerOnHold = false;// retained memory is held out of execution until MODE is seen in HALT
			};

			static constexpr int PASS_UNITS = 4;// the units of the common set of PASS (the unit 5 runs the BFS and does not take part in the votes)
			static constexpr int CAM_LIGHTS = 25;// the matrix of the panel O1: 5 rows (the voter) by 5 columns (the unit that is voted against), the diagonal is the self-fail light

			Unit unit[UNIT_COUNT];
			bool vote[PASS_UNITS][PASS_UNITS] = {};// [voter][target]
			unsigned int failsSeen[PASS_UNITS] = {0, 0, 0, 0};
			unsigned int restartsSeen[PASS_UNITS] = {0, 0, 0, 0};
			DiscOutPort camLight[CAM_LIGHTS];// the lights of the CAM (ADU_A and ADU_B, read by the panel O1)
			DiscOutPort gpcLamp;// the light GPC of the C/W matrix of the panel F7: any diagonal light of the CAM (GPC_HW_FAIL, read by the C/W electronics)
			void UpdateVotes( void );
			DiscInPort mmuSwitch[2];// the switches MMU 1 and MMU 2 (MMU_POWER)
			DiscInPort lost[6];// EPS_MAIN_LOST: main buses A, B, C and essential buses 1BC, 2CA, 3AB
			DiscInPort iplSource[2];// IPL SOURCE: MMU 1, MMU 2
			bool initialized = false;
			bool restored[UNIT_COUNT] = {false, false, false, false, false};
			bool mmuBusFailed[2] = {false, false};// MMU 1 and MMU 2 data bus failures (MMU_DBUS scenario mask)
			bool bfsEngaged = false;// BFS engage latch (set by BFS ENGAGE pushbutton on BFS bundle line 0, reset by DISENGAGE line 1 or loss of engage conditions)
			DiscInPort bfsEngageIn, bfsDisIn;// BFS bundle lines 0 (BFC engage signal) and 1 (BFC disengage signal)
			DiscInPort rhcPower[2], rhcBreaker[2][2];
			bool bfsEngageRequested[2] = {};
			bool RHCPowered( unsigned int side ) const;
			void UpdateBfsEngage( void );

			Mode ModeOf( const Unit& u ) const;
			bool HasPower( const Unit& u ) const;
			bool IsSleepingUnit( const Unit& u ) const;
			void StartIPL( Unit& u );
			void StepUnit( Unit& u, double dt, bool bfs );
			void Publish( Unit& u );
	};
}


#endif// _GPCHARDWARE_H_
