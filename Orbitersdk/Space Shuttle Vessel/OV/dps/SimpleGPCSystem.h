/****************************************************************************
  This file is part of Space Shuttle Vessel

  Simple GPC System definition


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
/******* SSV File Modification Notice *******
Date         Developer
2020/03/20   GLS
2020/04/01   GLS
2020/05/01   GLS
2020/05/08   GLS
2020/05/10   GLS
2020/06/20   GLS
2020/06/28   GLS
2021/07/03   GLS
2021/07/17   GLS
2021/07/24   GLS
2021/07/31   GLS
2021/08/23   GLS
2021/08/24   GLS
2022/05/19   GLS
2022/08/05   GLS
2022/08/13   GLS
2022/08/17   GLS
2022/08/20   GLS
2022/09/29   GLS
2022/10/25   GLS
2022/12/01   indy91
2022/12/18   indy91
2022/12/23   GLS
********************************************/
/****************************************************************************
  This file is part of Space Shuttle Ultra

  Simple GPS System definition



  Space Shuttle Ultra is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.

  Space Shuttle Ultra is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with Space Shuttle Ultra; if not, write to the Free Software
  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA

  See https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html or
  file Doc\Space Shuttle Ultra\GPL.txt for more details.

  **************************************************************************/
#ifndef _SIMPLEGPCSYSTEM_H_
#define _SIMPLEGPCSYSTEM_H_


#include "../AtlantisSubsystem.h"
#include "dps_defs.h"
#include "SimpleBTU.h"
#include <DiscOutPort.h>
#include <cstdint>
#include "Software/COMPOOL.h"
#include <vector>
#include <map>
#include <string>


namespace vc
{
	class MDU;
}

namespace dps
{
	class SimpleGPCSoftware;
	class SimpleFCOS_IO;
	class GeneralDisplays;
	class GPCHardware;

/**
 * Simple class to simulate GPC and associated software.
 * Will eventually be replaced by proper GPC simulation
 * Similar to SubsystemDirector/Subsystem structure; GPC calls functions on different software classes.
 */
class SimpleGPCSystem : public AtlantisSubsystem, public dps::SimpleBTU
{
private:
	// the states of the data buses that a scenario had (applied in the first step, when the bus is connected)
	unsigned int scnFailedMask = 0;
	unsigned int scnPortModeMask = 0;
	unsigned int scnEchoMask = 0;
	bool scnBusPending = false;

	// the hardware of the computer (power, mode, IPL): the computer processes software only while its unit is running; the unit is the physical GPC 1 (GNC) or 2 (SM)
	GPCHardware* pHW = NULL;
	unsigned short physicalID = 1;// physical GPC unit (1 GNC, 2 SM, 5 BFS)
	bool bfsMode = false;// this instance runs the BFS software on physical GPC 5
	bool bfsTracking = false;// pre-engage BFS tracking PASS (in sync, >=2 healthy FC strings, OPS 1/3/6)
	bool bfsTrackPrev = true;// diagnostics logging of tracking loss/recovery per instance
	bool bfsEngagedPrev = false;
	bool bfcPortsBound = false;
	SimpleGPCSystem* pPassGnc = NULL;// PASS GNC computer (physical GPC 1) that BFS listens to
	discsignals::DiscOutPort bfcLightF2, bfcLightF4;// BFC lights on panels F2 and F4
	void BfsPreStep( double simt, double simdt, double mjd );
	void BfsPostStep( double simt, double simdt, double mjd );
	void BfsSyncClockFromSource( void );// sync BFS clock from MTU/PASS GMT-MET source (pre-engage tracking / first start only)
	double bfsClockSec = 0.0;// independent BFS MET [s]
	double bfsGmtSec = 0.0;// independent BFS GMT [s]
	bool bfsClockSynced = false;
	bool bfsGmtSynced = false;
	int bfsClockDisplay = -1;// default selects GMT before liftoff and MET after; 0 GMT, 1 MET
	int bfsManualMM = -1;// BFS manual pre-engage MM from OPS xxx PRO when BFS is not tracking PASS (-1 = follow PASS)
	bool bfsOwnIoWindow = false;// true only inside engaged BFS own pFCOS_IO->input() call (own bus replies accepted, PASS broadcasts ignored)
	uint64_t bfsOwnBusReadCount = 0;// diagnostic: number of bus reply blocks consumed by BFS's own input() polls
	SimpleGPCSystem* pBfsPeer = NULL;// for PASS GPC 1 only: the BFS GPC 5 instance listening on DK (looked up lazily in the director)
	unsigned int memEpochSeen = 0;// memory-image epoch in GPCHardware that this COMPOOL/software state belongs to
	bool scnLoaded = false;// scenario state was read; validated against GPCHardware memory on the first step
	// Pre-ENGAGE BFS synchronization only (never called once BFSEngaged): target/runway/phase status inputs and one-time state-vector snapshot
	void SyncBfsStatusInputsFromPass( const SimpleGPCSystem* pass, bool fullTargets );
	void BfsSnapshotStateVectorFromPass( const SimpleGPCSystem* pass );
	void BfsAdoptPhaseFlagsForSync( void );
	bool hwSynced = false;
	unsigned int hwRestarts = 0;// the restarts of the unit that this computer has taken into account
	unsigned int failsSeen[4] = {0, 0, 0, 0};// the failures of each unit of the common set (1 to 4) that this computer has voted on

	// DPS UTILITY (SPEC 1): the mass memories (MMU) that the major functions use, the source of the overlays of the OPS transitions, and the mask of the IPL source discretes
	unsigned short mmuAssign[4] = {1, 1, 1, 1};// the MMU (1 or 2) of the GNC, SM and PL major functions and of OPS 0 (initialized to MMU 1)
	unsigned short overlaySource = 9;// item 9 (GPC or MMU), 10 (MMU, forced) or 11 (GPC over the launch data bus); initialized to 9
	bool iplSourceMasked = true;// the software ignores the IPL SOURCE switch for the loads that are not an IPL (initialized to unmasked after an IPL, masked by GNC OPS 1)

	// the load of an overlay of an OPS transition: the computer is in OPS 0 (the page GPC MEMORY) until it is done
	unsigned short overlayTarget = 0;// the major mode that is being loaded (0: none)
	double overlayTime = 0.0;// [s] left
	unsigned int overlayCount = 0;// the transitions that needed an overlay (the dispersion of their times)
	double simMjd = 0.0;// the date of the simulation (the type of the MMUs of the vehicle depends on it)

	/** @return true if the OPS transition (the keyboard) has to load an overlay: another OPS, but not OPS 0 and not GNC OPS 3 (the G3 archive is in the upper memory of the GPC) */
	bool NeedsOverlay( unsigned short newMM ) const;
	/** The load of an overlay from the MMU assigned to the major function; if it is not available (no power, or reserved for an IPL) the other one is tried and assigned (DPS Workbook, 3.2.14);
	 * class 3 "OFF/BSY MMUx" for each MMU that is not available. @return false if neither is available */
	bool LoadOverlayFromMMU( bool& retried );

	/** The unit starts the processing in OPS 0 (after an IPL, or after STBY or HALT): the software begins again in OPS 0 with no commfaults, the ports of its strings are primary again. */
	void RestartInOPS0( void );
	void BuildSoftwareImage();
	void DiscardSoftwareImage();
	/** Builds the active software list of a resident major mode without starting a transition (scenario load). */
	void SetActiveSoftwareForMM( unsigned int mm );
	/** Another unit of the common set has left it without an orderly STBY (power lost, RUN directly to HALT): this computer votes it out: class 2 "GPC X * Y" and the master alarm. */
	void VoteOnPartner( void );
	void AnnounceUnitVote( int other );

	std::vector<SimpleGPCSoftware*> vSoftware; // all software
	std::vector<SimpleGPCSoftware*> vActiveSoftware; // software used in current major mode
	std::vector<SimpleGPCSoftware*> loadedSoftware;// scenario software blocks retained until first activation
	std::map<std::string,std::string> loadedILOADs;// mission image parameters retained across RAM erasure

	SimpleFCOS_IO* pFCOS_IO;
	GeneralDisplays* pSystemDisplays;
	GeneralDisplays* pUserDisplays;

	bool GNC;
	uint64_t busWriteCommands = 0;// forwarded bus write command count

	bool IsValidMajorModeTransition_GNC( unsigned short newMajorMode ) const;
	bool IsValidMajorModeTransition_SM( unsigned short newMajorMode ) const;

	bool IsValidSPEC_GNC( unsigned short spec ) const;
	bool IsValidSPEC_SM( unsigned short spec ) const;

	bool IsValidDISP_GNC( unsigned short disp ) const;
	bool IsValidDISP_SM( unsigned short disp ) const;

	/**
	 * Returns true if the specified SPEC is valid in the current OPS/MM.
	 */
	bool IsValidSPEC( unsigned short spec ) const;

	/**
	 * Returns true if the specified DISP is valid in the current OPS/MM.
	 */
	bool IsValidDISP( unsigned short disp ) const;

	/**
	 * Returns true if transition to major mode passed is valid.
	 */
	bool IsValidMajorModeTransition( unsigned short newMajorMode ) const;

public:
	SimpleGPCSystem( AtlantisSubsystemDirector* _director, const string& _ident, bool _GNC, int _physicalID = 0 );
	virtual ~SimpleGPCSystem();

	void busCommand( const SIMPLEBUS_COMMAND_WORD& cw, SIMPLEBUS_COMMANDDATA_WORD* cdw ) override;
	void busRead( const SIMPLEBUS_COMMAND_WORD& cw, SIMPLEBUS_COMMANDDATA_WORD* cdw ) override;

	/** @return true if the computer processes software: its unit is powered, in RUN and under software control (no hardware: always) */
	bool Alive( void ) const;
	bool CanCommandFlight() const;
	/** Hardware model of the GPCs (power, modes, MMU readiness and BFS engage latch), NULL before Realize. */
	GPCHardware* GetHardware( void ) const {return pHW;}
	/** True for the BFS software instance on physical GPC 5. */
	bool IsBFS( void ) const {return bfsMode;}
	/** Pre-engage BFS tracking PASS: in sync and listening to at least two healthy FC strings in OPS 1/3/6. */
	bool BfsTracking( void ) const {return bfsTracking;}
	/** BFS independent clock state [s] and split DDD/HH:MM:SS fields (COM 2.6 BFS TIME UPDATES; post-engage never read from PASS GPC 1). */
	double BfsClockSeconds( void ) const {return bfsClockSec;}
	double BfsGmtSeconds( void ) const {return bfsGmtSec;}
	void SetBfsClockSeconds( double totalSec );
	void SetBfsGmtSeconds( double totalSec );
	void SetBfsClockDisplay( bool met ) {bfsClockDisplay = met ? 1 : 0;}
	bool BfsShowsMet( void ) const;
	void GetBfsClockFields( unsigned short& day, unsigned short& hour, unsigned short& min, unsigned short& sec ) const;
	/** Number of bus write commands (cdw != NULL) forwarded to the data bus by busCommand (diagnostics/tests). */
	uint64_t BusWriteCommandCount( void ) const {return busWriteCommands;}
	/** Diagnostics for BFS independence tests: passive COMPOOL copies from PASS and own FC bus read blocks received. */
	uint64_t BfsOwnBusReadCount( void ) const {return bfsOwnBusReadCount;}

	// The time of the load of an overlay (DPS Workbook USA005350, 3.1.8: an OPS transition may take as long as 70 s with tape MMUs; JSC-12770 4.2.9: less than 15 s without errors, up to 75 s with
	// errors; DPS Workbook 2.4.1: with the SSMMs "a time comparable to that of expanding the redundant set", a few seconds [E]; the page GPC MEMORY is shown during the load). Each load has its
	// own time within the limits, from the seed of the vehicle.
	static constexpr double TAPE_LOAD_MEAN_S = 12.0, TAPE_LOAD_SIGMA_S = 1.5, TAPE_LOAD_MIN_S = 10.0, TAPE_LOAD_MAX_S = 14.5;// [E] inside the "less than 15 s"
	static constexpr double SSMM_LOAD_MEAN_S = 4.5, SSMM_LOAD_SIGMA_S = 0.7, SSMM_LOAD_MIN_S = 3.0, SSMM_LOAD_MAX_S = 6.0;// [E]
	static constexpr double RETRY_ON_THE_OTHER_MMU_S = 60.0;// [E] with tape MMUs the retry on the other MMU brings the transition to about 75 s (JSC-12770)
	static constexpr double FIRST_SSMM_YEAR = 2000.0;// [E] the vehicles before it have tape MMUs (the flight data of the SSMM era: the Workbook gives only "if this vehicle is equipped with SSMMs")

	/** @return true if the MMUs of the vehicle at the date of the simulation are solid state (SSMM), not tape */
	bool HasSolidStateMMUs( void ) const;
	/** @param retried the first MMU was not available and the load is retried on the other @return the time [s] of the load of the next overlay */
	double OverlayLoadTime( bool retried ) const;
	/** The time [s] of a load of an overlay for the type of the MMUs, with the retry on the other MMU, from a number z of a normal distribution (the limits of the type are kept). */
	static double OverlayLoadTimeFor( bool solidState, bool retried, double z );
	/** @return the time [s] that the load of the overlay that is going on still needs (0: none) */
	double OverlayTimeLeft( void ) const { return (overlayTarget != 0) ? overlayTime : 0.0; }

	static constexpr unsigned int MMU_FUNCTION_GNC = 0, MMU_FUNCTION_SM = 1, MMU_FUNCTION_PL = 2, MMU_FUNCTION_OPS0 = 3, MMU_FUNCTION_COUNT = 4;
	/** DPS UTILITY items 1 to 8: the MMU (1 or 2) that a major function uses (MMU_FUNCTION_...). */
	unsigned short GetMMUAssignment( unsigned int function ) const { return (function < MMU_FUNCTION_COUNT) ? mmuAssign[function] : 1; }
	void SetMMUAssignment( unsigned int function, unsigned short mmu );
	/** DPS UTILITY items 9 to 11: the source of the overlays (9, 10 or 11). */
	unsigned short GetOverlaySource( void ) const { return overlaySource; }
	void SetOverlaySource( unsigned short item );
	/** DPS UTILITY item 38: the IPL SOURCE discretes are ignored by the software (the asterisk). */
	bool IsIPLSourceMasked( void ) const { return iplSourceMasked; }
	void ToggleIPLSourceMask( void ) { iplSourceMasked = !iplSourceMasked; }
	/** @return true if the MMU (1 or 2) can serve the computer for a load that is not an IPL: it has its power, and the IPL SOURCE switch does not reserve it (unless the discretes are masked) */
	bool MMUAvailable( int mmu ) const;

	unsigned short SimpleCOMPOOL[SIMPLECOMPOOL_SIZE];
	unsigned int WriteBufferAddress;
	unsigned int WriteBufferLength;
	unsigned int SubSystemAddress;

	/**
	 * Returns 0 if display not valid, 1 if SPEC, 2 if DISP.
	 */
	unsigned short SetSPECDISP( unsigned short spec, unsigned short crt );
	bool SetMajorModeKB( unsigned short newMM, unsigned short crt );
	void SetMajorMode( unsigned short newMM );

	unsigned short GetMajorMode() const { return ReadCOMPOOL_IS( SCP_MM ); };
	double ReadClock() const { return ReadCOMPOOL_SD(SCP_CLOCK); };

	void Realize() override;

	void OnPreStep(double simt, double simdt, double mjd) override;
	void OnPostStep(double simt, double simdt, double mjd) override;
	void OnPropagate(double simt, double simdt, double mjd) override;

	bool OnReadState(FILEHANDLE scn) override;
	void OnSaveState(FILEHANDLE scn) const override;

	/**
	 * Handles Item entry on shuttle's keyboard.
	 * @param spec spec currently displayed
	 * @param item ITEM number
	 * @param Data string containing data entered
	 * @param crt source CRT
	 */
	bool ItemInput( int spec, int item, const char* Data, unsigned short crt );

	// HACK temporary function for I/O RESET key
	void IORESET( void );
	/** The I/O RESET of the MDMs of a unit that was port moded (1 to 4: the strings with their FF and FA MDMs, 5: the PL MDMs): the faults of their communication are cleared, the others stay. */
	void ResetPortFaults( unsigned int unit );
	/** The data bus of the DPS that the GPC is connected to. */
	dps::SimpleShuttleBus* GetDataBus( void ) const { return GetBus(); }

	/**
	 * Called when EXEC is pressed and no data has been entered.
	 * Returns true if keypress was handled.
	 */
	bool ExecPressed(int spec);

	// HACK temporary functions for CW until DK bus is implemented
	void AckPressed( void );
	void MsgResetPressed( unsigned short crt );
	void GetFaultMsg( char* msg, bool& flash, unsigned short crt ) const;

	/**
	 * Draws display on MDU.
	 * Returns true if data was drawn; false otherwise
	 */
	bool OnPaint( int spec, vc::MDU* pMDU ) const;

	SimpleGPCSoftware* FindSoftware(const std::string& identifier) const;

	unsigned short ReadCOMPOOL_IS( unsigned int addr ) const;
	unsigned int ReadCOMPOOL_ID( unsigned int addr ) const;
	float ReadCOMPOOL_SS( unsigned int addr ) const;
	double ReadCOMPOOL_SD(unsigned int addr) const;
	MATRIX3 ReadCOMPOOL_MS( unsigned int addr ) const;
	MATRIX3 ReadCOMPOOL_MD(unsigned int addr) const;
	float ReadCOMPOOL_MS( unsigned int addr, unsigned int m, unsigned int n, unsigned int msize = 3, unsigned int nsize = 3 ) const;
	VECTOR3 ReadCOMPOOL_VS( unsigned int addr ) const;
	VECTOR3 ReadCOMPOOL_VD(unsigned int addr) const;
	float ReadCOMPOOL_VS( unsigned int addr, unsigned int n, unsigned int nsize = 3 ) const;
	void ReadCOMPOOL_C( unsigned int addr, char* val, unsigned int size ) const;
	unsigned short ReadCOMPOOL_AIS( unsigned int addr, unsigned int idx, unsigned int size ) const;
	void ReadCOMPOOL_AC( unsigned int addr, unsigned int idx, char* val, unsigned int size_a, unsigned int size_c ) const;

	void WriteCOMPOOL_IS( unsigned int addr, unsigned short val );
	void WriteCOMPOOL_ID( unsigned int addr, unsigned int val );
	void WriteCOMPOOL_SS( unsigned int addr, float val );
	void WriteCOMPOOL_SD(unsigned int addr, double val );
	void WriteCOMPOOL_MS( unsigned int addr, MATRIX3& val );
	void WriteCOMPOOL_MD(unsigned int addr, MATRIX3& val);
	void WriteCOMPOOL_MS( unsigned int addr, unsigned int m, unsigned int n, float val, unsigned int msize = 3, unsigned int nsize = 3 );
	void WriteCOMPOOL_VS( unsigned int addr, VECTOR3& val );
	void WriteCOMPOOL_VD(unsigned int addr, VECTOR3& val);
	void WriteCOMPOOL_VS( unsigned int addr, unsigned int n, float val, unsigned int nsize = 3 );
	void WriteCOMPOOL_C( unsigned int addr, const char* val, unsigned int size );
	void WriteCOMPOOL_AIS( unsigned int addr, unsigned int idx, unsigned short val, unsigned int size );
	void WriteCOMPOOL_AC( unsigned int addr, unsigned int idx, const char* val, unsigned int size_a, unsigned int size_c );

	/**
	 * Puts a fault message in the fault queue that the annunciation software of the GPC reads (the same queue as the software of the GPC uses):
	 * class 2 lights the C&W alarm, class 3 lights SM ALERT and sounds the SM tone, and the message goes on the fault line of the CRT.
	 * @param msg		message text (up to FAULT_MSG_SIZE characters, the first four are left blank by convention)
	 * @param cwclass	2 or 3
	 * @return	false if the queue is full (the message is lost, as in the software)
	 */
	bool PostFault( const char* msg, unsigned short cwclass );

	/**
	 * Gets I-LOADs from mission class and uses them to initialize COMPOOL and then passes them to SimpleGPCSoftware classes for their initialization.
	 * @param ILOADlist	I-LOAD list
	 */
	void LoadILOADs( const std::map<std::string,std::string>& ILOADlist );

	void SimpleCOMPOOLReadILOADs( const std::map<std::string,std::string>& ILOADs );

	unsigned short GetPhysicalID( void ) const;
};

}

#endif// _SIMPLEGPCSYSTEM_H_
