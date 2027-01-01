#include "GPCHardware.h"
#include "../GPCPower.h"
#include "../eps/PowerSystem.h"
#include "../Atlantis.h"
#include <cstdio>
#include <cstring>


namespace dps
{
	GPCHardware::GPCHardware( AtlantisSubsystemDirector* _director ):AtlantisSubsystem( _director, "GPCHardware" )
	{
	}

	void GPCHardware::Realize( void )
	{
		// panel O6, one bundle for each GPC: the switches (0 POWER, 1 and 2 OUTPUT backup and terminate, 3 IPL pushbutton, 4 and 5 MODE halt and run) and the lights
		// (6 OUTPUT talkback gray, 7 MODE talkback RUN, 8 MODE talkback IPL, 9 sleep mode for the EPS)
		for (int g = 0; g < UNIT_COUNT; g++)
		{
			char name[16];
			sprintf_s( name, sizeof( name ), "O6_GPC%d", g + 1 );
			DiscreteBundle* pBundle = BundleManager()->CreateBundle( name, 16 );
			Unit& u = unit[g];
			u.sw.Connect( pBundle, 0 );
			u.backup.Connect( pBundle, 1 );
			u.terminate.Connect( pBundle, 2 );
			u.iplPb.Connect( pBundle, 3 );
			u.halt.Connect( pBundle, 4 );
			u.run.Connect( pBundle, 5 );
			u.outputTb.Connect( pBundle, 6 );
			u.runTb.Connect( pBundle, 7 );
			u.iplTb.Connect( pBundle, 8 );
			u.sleepOut.Connect( pBundle, 9 );
		}
		// the CAM of the panel O1 (the annunciator driver bundles of the panel) and the light GPC of the panel F7 (through the C/W electronics)
		DiscreteBundle* pCam = BundleManager()->CreateBundle( "ADU_A", 16 );
		for (int i = 0; i < 16; i++) camLight[i].Connect( pCam, i );
		pCam = BundleManager()->CreateBundle( "ADU_B", 16 );
		for (int i = 16; i < CAM_LIGHTS; i++) camLight[i].Connect( pCam, i - 16 );
		pCam = BundleManager()->CreateBundle( "GPC_HW_FAIL", 16 );
		gpcLamp.Connect( pCam, 0 );
		DiscreteBundle* pBundle = BundleManager()->CreateBundle( "O6_IPL", 16 );
		iplSource[0].Connect( pBundle, 0 );
		iplSource[1].Connect( pBundle, 1 );
		pBundle = BundleManager()->CreateBundle( "MMU_POWER", 16 );
		mmuSwitch[0].Connect( pBundle, 0 );
		mmuSwitch[1].Connect( pBundle, 1 );
		pBundle = BundleManager()->CreateBundle( "EPS_MAIN_LOST", 16 );
		for (int l = 0; l < 6; l++) lost[l].Connect( pBundle, l );
		pBundle = BundleManager()->CreateBundle( "BFS", 16 );
		bfsEngageIn.Connect( pBundle, 0 );// BFS ENGAGE momentary pushbutton
		bfsDisIn.Connect( pBundle, 1 );// BFC DISENGAGE input
		pBundle = BundleManager()->CreateBundle( "DDU_POWER", 16 );
		for (unsigned int i = 0; i < 2; i++)
		{
			rhcPower[i].Connect( pBundle, 3 + 4 * i );
			rhcBreaker[i][0].Connect( pBundle, 4 * i );
			rhcBreaker[i][1].Connect( pBundle, 4 * i + 1 );
		}
	}

	GPCHardware::Mode GPCHardware::ModeOf( const Unit& u ) const
	{
		if (u.halt.IsSet()) return Mode::HALT;
		if (u.run.IsSet()) return Mode::RUN;
		return Mode::STBY;
	}

	bool GPCHardware::HasPower( const Unit& u ) const
	{
		bool essLost[gpcpower::RPC_COUNT], mainLost[gpcpower::RPC_COUNT];
		for (int k = 0; k < gpcpower::RPC_COUNT; k++)
		{
			mainLost[k] = lost[k].IsSet();
			essLost[k] = lost[gpcpower::ESS_LOST_FIRST_LINE + k].IsSet();
		}
		const eps::PowerSystem* eps = STS()->GetPowerSystem();
		return gpcpower::HasPower( u.sw.IsSet(), essLost, mainLost ) && ((eps == NULL) || eps->GpcBranchAvailable( static_cast<int>(&u - unit) ));
	}

	bool GPCHardware::MMUReady( int mmu ) const
	{
		if ((mmu < 1) || (mmu > 2)) return false;
		const eps::PowerSystem* eps = STS()->GetPowerSystem();
		return mmuSwitch[mmu - 1].IsSet() && !lost[mmu - 1].IsSet() && !mmuBusFailed[mmu - 1] && ((eps == NULL) || eps->MmuBranchAvailable( mmu - 1 ));
	}

	void GPCHardware::SetMMUDataBusFailed( int mmu, bool failed )
	{
		if ((mmu < 1) || (mmu > 2)) return;
		mmuBusFailed[mmu - 1] = failed;
	}

	bool GPCHardware::MMUDataBusFailed( int mmu ) const
	{
		if ((mmu < 1) || (mmu > 2)) return false;
		return mmuBusFailed[mmu - 1];
	}

	bool GPCHardware::IPLSourceSelects( int mmu ) const
	{
		if ((mmu < 1) || (mmu > 2)) return false;
		return iplSource[mmu - 1].IsSet();
	}

	void GPCHardware::StartIPL( Unit& u )
	{
		// the microcode overwrites the memory with the fixed pattern; the selected MMU (exactly one) has to answer, or the microcode does not release the unit
		if (u.memory != Memory::EMPTY) u.memEpoch++;
		u.memory = Memory::EMPTY;
		u.haltTime = 0.0;
		u.powerOnHold = false;
		const bool one = (IPLSourceSelects( 1 ) != IPLSourceSelects( 2 ));
		const int mmu = IPLSourceSelects( 1 ) ? 1 : 2;
		if (one && MMUReady( mmu ))
		{
			u.phase = Phase::IPL_BOOT;
			u.timer = IPL_BOOTSTRAP_S;
		}
		else u.phase = Phase::IPL_LOCKED;
	}

	bool GPCHardware::IsSleepingUnit( const Unit& u ) const
	{
		// SLEEP (PASS User's Guide 2.3-1, DPS Workbook 2.1.1): Power ON, MODE HALT, IPL SOURCE OFF for 4.5 min; ECC continues to correct errors
		return u.powered && (u.phase == Phase::HARDWARE) && (ModeOf( u ) == Mode::HALT) && (u.haltTime >= SLEEP_DELAY_S) && !IPLSourceSelects( 1 ) && !IPLSourceSelects( 2 );
	}

	void GPCHardware::StepUnit( Unit& u, double dt, bool bfs )
	{
		const Mode mode = ModeOf( u );
		const bool power = HasPower( u );
		const bool pbEdge = u.iplPb.IsSet() && !u.iplPrev;
		u.iplPrev = u.iplPb.IsSet();
		const bool wasPowered = u.powered;

		if (!power)
		{
			// AP-101S CMOS memory is retained by the internal BBU; without ECC correction memory integrity degrades with time (A7-7), and once BBU energy is spent memory is lost
			if (wasPowered)
			{
				if (u.phase == Phase::IPL_BOOT)
				{
					// interrupted bootstrap load never produced a valid loader image
					if (u.memory != Memory::EMPTY) u.memEpoch++;
					u.memory = Memory::EMPTY;
				}
				u.phase = Phase::HARDWARE;
				u.timer = 0.0;
				u.haltTime = 0.0;
				u.handover = false;
			}
			u.powered = false;
			u.powerOnHold = true;
			u.powerOffS += dt;
			u.bbuCharge -= dt / BBU_FULL_BACKUP_S;
			if (u.bbuCharge < 0.0) u.bbuCharge = 0.0;
			if ((u.bbuCharge <= 0.0) && (u.memory != Memory::EMPTY))
			{
				u.memory = Memory::EMPTY;
				u.memEpoch++;
			}
		}
		else
		{
			u.powered = true;
			u.powerOffS = 0.0;
			u.bbuCharge += dt / BBU_RECHARGE_S;
			if (u.bbuCharge > 1.0) u.bbuCharge = 1.0;
			// PASS User's Guide 2.3-1: a GPC with retained memory must be powered up in HALT (otherwise it is held out of processing until MODE HALT is selected)
			if (power && !wasPowered && (u.memory != Memory::EMPTY)) u.powerOnHold = true;
			if (u.powerOnHold)
			{
				if (mode == Mode::HALT) u.powerOnHold = false;
				else
				{
					u.phase = Phase::HARDWARE;
					u.handover = false;
					u.timer = 0.0;
				}
			}
			const bool oneSource = (IPLSourceSelects( 1 ) != IPLSourceSelects( 2 ));
			const bool sourceReady = oneSource && MMUReady( IPLSourceSelects( 1 ) ? 1 : 2 );
			if (!u.powerOnHold) switch (u.phase)
			{
				case Phase::IPL_LOCKED:
					break;// only the power switch releases the microcode
				case Phase::IPL_BOOT:
					u.timer -= dt;
					if (u.timer <= 0.0)
					{
						u.memory = Memory::LOADER;
						u.phase = Phase::HARDWARE;
					}
					break;
				case Phase::LOADING:
					if (mode == Mode::HALT)
					{
						u.phase = Phase::HARDWARE;// the hardware takes the unit back; the loader is still in the memory
						break;
					}
					if (sourceReady) u.timer -= dt;// no MMU: the load waits
					if (u.timer <= 0.0)
					{
						u.memory = Memory::SYSTEM;
						u.phase = Phase::SOFTWARE;
						u.handover = true;
					}
					break;
				case Phase::HARDWARE:
					if (mode == Mode::HALT)
					{
						u.haltTime += dt;
						u.handover = false;
						// a GPC in SLEEP mode does not respond to the IPL pushbutton (PASS User's Guide 2.3-1)
						if (pbEdge && !IsSleepingUnit( u )) StartIPL( u );
					}
					else
					{
						// the mode switch hands the unit over to the software, if there is software in the memory (retained memory: no MMU access)
						u.haltTime = 0.0;
						if (u.memory == Memory::SYSTEM)
						{
							u.phase = Phase::SOFTWARE;
							u.handover = true;
						}
						else if (u.memory == Memory::LOADER)
						{
							u.phase = Phase::LOADING;
							u.timer = IPL_SYSTEM_LOAD_S;
						}
					}
					break;
				case Phase::SOFTWARE:
					if (mode == Mode::HALT)
					{
						u.phase = Phase::HARDWARE;
						u.haltTime = 0.0;
						u.handover = false;
					}
					break;
			}
		}

		// BFS (GPC 5) executes all its software in STBY as well as RUN; PASS does not process in STBY (COM 2.6)
		const bool processing = power && (u.phase == Phase::SOFTWARE) && ((mode == Mode::RUN) || (bfs && (mode == Mode::STBY)));
		if (processing && !u.processing) u.restarts++;
		if (u.processing && !processing && (!power || (mode == Mode::HALT))) u.fails++;
		// PASS RUN to STBY: talkback to barberpole; BFS stays in RUN on the MODE talkback in both STBY and RUN (COM 2.6 BFS)
		if (u.processing && (mode != Mode::RUN) && !bfs) u.handover = false;
		if (processing) u.handover = true;
		u.processing = processing;
	}

	bool GPCHardware::RHCPowered( unsigned int side ) const
	{
		// DDU left: MN B or A; DDU right: MN C or B. RHC electronics are fed by the DDU power output.
		return rhcPower[side].IsSet() && ((rhcBreaker[side][0].IsSet() && !lost[side + 1].IsSet()) ||
			(rhcBreaker[side][1].IsSet() && !lost[side].IsSet()));
	}

	void GPCHardware::RequestBfsEngage( unsigned int side )
	{
		if (side < 2 && RHCPowered( side )) bfsEngageRequested[side] = true;
	}

	void GPCHardware::UpdateBfsEngage( void )
	{
		const Unit& u5 = unit[4];
		// engage requires BFS GPC running (RUN or STBY, system software resident) and O6 OUTPUT 5 in BACKUP (not TERMINATE) (COM 2.6 BFS ENGAGE)
		const bool canEngage = u5.processing && u5.backup.IsSet() && !u5.terminate.IsSet();
		// Each powered RHC button makes all three BFC contacts; individual contact failures are not modeled.
		const bool engage = bfsEngageIn.IsSet() || (bfsEngageRequested[0] && RHCPowered( 0 )) || (bfsEngageRequested[1] && RHCPowered( 1 ));
		bfsEngageRequested[0] = bfsEngageRequested[1] = false;
		if (!canEngage || bfsDisIn.IsSet()) bfsEngaged = false;
		else if (engage) bfsEngaged = true;
	}

	bool GPCHardware::InStandby( int unitNo ) const
	{
		if ((unitNo < 1) || (unitNo > UNIT_COUNT)) return false;
		return ModeOf( unit[unitNo - 1] ) == Mode::STBY;
	}

	void GPCHardware::Publish( Unit& u )
	{
		const int idx = static_cast<int>(&u - unit);// 0 to 4 (unit 5 is BFS)
		const bool isBfsUnit = (idx == 4);
		// while BFS is engaged all PASS OUTPUT and MODE talkbacks are barberpole; BFS MODE stays RUN and BFS OUTPUT turns gray (COM 2.6)
		const bool run = u.powered && (u.phase == Phase::SOFTWARE) && u.handover && (isBfsUnit || !bfsEngaged);
		const bool ipl = u.powered && ((u.phase == Phase::IPL_BOOT) || (u.phase == Phase::IPL_LOCKED));
		const bool output = OutputEnabled( idx + 1 );
		const bool sleep = IsSleepingUnit( u );
		if (run) u.runTb.SetLine();
		else u.runTb.ResetLine();
		if (ipl) u.iplTb.SetLine();
		else u.iplTb.ResetLine();
		if (output) u.outputTb.SetLine();
		else u.outputTb.ResetLine();
		if (sleep) u.sleepOut.SetLine();
		else u.sleepOut.ResetLine();
	}

	bool GPCHardware::Voted( int voter, int target ) const
	{
		return (voter >= 1) && (voter <= PASS_UNITS) && (target >= 1) && (target <= PASS_UNITS) && vote[voter - 1][target - 1];
	}

	int GPCHardware::VotesAgainst( int target ) const
	{
		int n = 0;
		for (int v = 1; v <= PASS_UNITS; v++)
			if ((v != target) && Voted( v, target )) n++;
		return n;
	}

	bool GPCHardware::DiagonalLit( int unitNo ) const
	{
		return Powered( unitNo ) && (unitNo >= 1) && (unitNo <= PASS_UNITS) && (VotesAgainst( unitNo ) >= 2);
	}

	void GPCHardware::ResetVotes( int voter )
	{
		if ((voter < 1) || (voter > PASS_UNITS)) return;
		for (int t = 0; t < PASS_UNITS; t++) vote[voter - 1][t] = false;
	}

	void GPCHardware::UpdateVotes( void )
	{
		for (int u = 0; u < PASS_UNITS; u++)
		{
			// a unit that starts again has no votes and nobody has votes on it; a unit that left the set without the orderly STBY gets the votes of the units that are still in the set
			if (unit[u].restarts != restartsSeen[u])
			{
				restartsSeen[u] = unit[u].restarts;
				for (int v = 0; v < PASS_UNITS; v++)
				{
					vote[u][v] = false;
					vote[v][u] = false;
				}
			}
			if (unit[u].fails != failsSeen[u])
			{
				failsSeen[u] = unit[u].fails;
				for (int v = 0; v < PASS_UNITS; v++)
					if ((v != u) && unit[v].processing) vote[v][u] = true;
			}
		}
		// the unit with two or more votes against it lights its own light and resets the votes that it had made (DPS Workbook, 3.2.4.1)
		for (int u = 0; u < PASS_UNITS; u++)
			if (DiagonalLit( u + 1 )) ResetVotes( u + 1 );
		// off-diagonal lights are the fail-vote output lines of the voting GPCs (driven while the voter r has power; COM 2.6: "if GPC 2 sends out a
		// failure vote against GPC 3, the second white light in the third column is illuminated"); yellow diagonals are self-fail and need target power
		bool anyDiagonal = false;
		for (int r = 0; r < UNIT_COUNT; r++)
			for (int c = 0; c < UNIT_COUNT; c++)
			{
				bool on = false;
				if ((r < PASS_UNITS) && (c < PASS_UNITS))
				{
					const bool diag = (r == c) && DiagonalLit( c + 1 );
					// all four PASS diagonals also light while BFS is engaged (does not trigger the F7 self-fail GPC lamp)
					if (r == c) on = diag || (bfsEngaged && unit[r].powered);
					else on = vote[r][c] && unit[r].powered && unit[c].powered;
					if (diag) anyDiagonal = true;
				}
				if (on) camLight[(r * UNIT_COUNT) + c].SetLine();
				else camLight[(r * UNIT_COUNT) + c].ResetLine();
			}
		if (anyDiagonal) gpcLamp.SetLine();
		else gpcLamp.ResetLine();
	}

	void GPCHardware::OnPreStep( double simt, double simdt, double mjd )
	{
		if (!initialized)
		{
			// the first step: a unit that the scenario did not describe is loaded and in the state that its switches ask (the scenarios made before the hardware was modeled are like that)
			for (int g = 0; g < UNIT_COUNT; g++)
			{
				Unit& u = unit[g];
				const Mode mode = ModeOf( u );
				if (!restored[g])
				{
					u.memory = Memory::SYSTEM;
					u.phase = (mode == Mode::HALT) ? Phase::HARDWARE : Phase::SOFTWARE;
					u.handover = (mode != Mode::HALT);
					u.powered = true;
				}
				u.processing = HasPower( u ) && (u.phase == Phase::SOFTWARE) && ((mode == Mode::RUN) || ((g == 4) && (mode == Mode::STBY)));
				u.iplPrev = u.iplPb.IsSet();
				if (g < PASS_UNITS)
				{
					failsSeen[g] = u.fails;
					restartsSeen[g] = u.restarts;
				}
			}
			initialized = true;
		}
		for (int g = 0; g < UNIT_COUNT; g++) StepUnit( unit[g], simdt, (g == 4) );
		UpdateBfsEngage();
		for (int g = 0; g < UNIT_COUNT; g++) Publish( unit[g] );
		UpdateVotes();
	}

	bool GPCHardware::Powered( int unitNo ) const
	{
		return (unitNo >= 1) && (unitNo <= UNIT_COUNT) && unit[unitNo - 1].powered;
	}

	bool GPCHardware::Running( int unitNo ) const
	{
		return (unitNo >= 1) && (unitNo <= UNIT_COUNT) && unit[unitNo - 1].processing;
	}

	bool GPCHardware::OutputEnabled( int unitNo ) const
	{
		if (!Running( unitNo )) return false;
		const Unit& u = unit[unitNo - 1];
		// BFS OUTPUT in BACKUP precludes output only until BFS is engaged; engaged BFS outputs with OUTPUT in BACKUP (COM 2.6)
		if (unitNo == 5) return !u.terminate.IsSet() && (bfsEngaged || !u.backup.IsSet());
		return !bfsEngaged && !u.terminate.IsSet() && !u.backup.IsSet();
	}

	bool GPCHardware::Sleeping( int unitNo ) const
	{
		if ((unitNo < 1) || (unitNo > UNIT_COUNT)) return false;
		return IsSleepingUnit( unit[unitNo - 1] );
	}

	double GPCHardware::GetBBUCharge( int unitNo ) const
	{
		return ((unitNo >= 1) && (unitNo <= UNIT_COUNT)) ? unit[unitNo - 1].bbuCharge : 0.0;
	}

	double GPCHardware::GetPowerOffDuration( int unitNo ) const
	{
		return ((unitNo >= 1) && (unitNo <= UNIT_COUNT)) ? unit[unitNo - 1].powerOffS : 0.0;
	}

	unsigned int GPCHardware::GetMemoryEpoch( int unitNo ) const
	{
		return ((unitNo >= 1) && (unitNo <= UNIT_COUNT)) ? unit[unitNo - 1].memEpoch : 0;
	}

	int GPCHardware::ModeSwitchPosition( int unitNo ) const
	{
		if ((unitNo < 1) || (unitNo > UNIT_COUNT)) return 0;
		const Mode m = ModeOf( unit[unitNo - 1] );
		return (m == Mode::HALT) ? 0 : ((m == Mode::STBY) ? 1 : 2);
	}

	bool GPCHardware::IsPowerOnHold( int unitNo ) const
	{
		return ((unitNo >= 1) && (unitNo <= UNIT_COUNT)) && unit[unitNo - 1].powerOnHold;
	}

	GPCHardware::Phase GPCHardware::GetPhase( int unitNo ) const
	{
		return ((unitNo >= 1) && (unitNo <= UNIT_COUNT)) ? unit[unitNo - 1].phase : Phase::HARDWARE;
	}

	GPCHardware::Memory GPCHardware::GetMemory( int unitNo ) const
	{
		return ((unitNo >= 1) && (unitNo <= UNIT_COUNT)) ? unit[unitNo - 1].memory : Memory::EMPTY;
	}

	unsigned int GPCHardware::RestartCount( int unitNo ) const
	{
		return ((unitNo >= 1) && (unitNo <= UNIT_COUNT)) ? unit[unitNo - 1].restarts : 0;
	}

	unsigned int GPCHardware::FailCount( int unitNo ) const
	{
		return ((unitNo >= 1) && (unitNo <= UNIT_COUNT)) ? unit[unitNo - 1].fails : 0;
	}

	bool GPCHardware::OnParseLine( const char* line )
	{
		// UNITn memory phase timer haltTime handover powered
		if (!_strnicmp( line, "BFS_ENG", 7 ))
		{
			int v = 0;
			if (sscanf_s( line + 7, "%d", &v ) != 1) return false;
			bfsEngaged = (v != 0);
			return true;
		}
		if (!_strnicmp( line, "MMU_DBUS", 8 ))
		{
			unsigned int mask = 0;
			if (sscanf_s( line + 8, "%u", &mask ) != 1) return false;
			mmuBusFailed[0] = (mask & 1u) != 0;
			mmuBusFailed[1] = (mask & 2u) != 0;
			return true;
		}
		if (!_strnicmp( line, "VOTES", 5 ))
		{
			// the votes of the CAM as a mask: bit 4 * voter + target
			unsigned int mask = 0;
			if (sscanf_s( line + 5, "%u", &mask ) != 1) return false;
			for (int v = 0; v < PASS_UNITS; v++)
				for (int t = 0; t < PASS_UNITS; t++) vote[v][t] = ((mask >> ((4 * v) + t)) & 1u) != 0;
			return true;
		}
		// BBUn bbuCharge powerOffS memEpoch powerOnHold (BBU reserve and memory-image epoch; separate key to keep the UNITn format unchanged)
		if (!_strnicmp( line, "BBU", 3 ) && (line[3] >= '1') && (line[3] <= '5'))
		{
			const int g = line[3] - '1';
			double charge = 1.0, powerOff = 0.0;
			unsigned int epoch = 0;
			int hold = 0;
			if (sscanf_s( line + 4, "%lf %lf %u %d", &charge, &powerOff, &epoch, &hold ) != 4) return false;
			if ((charge < 0.0) || (charge > 1.0) || (powerOff < 0.0)) return false;
			Unit& u = unit[g];
			u.bbuCharge = charge;
			u.powerOffS = powerOff;
			u.memEpoch = epoch;
			u.powerOnHold = (hold != 0);
			return true;
		}
		if (_strnicmp( line, "UNIT", 4 ) != 0) return false;
		const int g = line[4] - '1';
		if ((g < 0) || (g >= UNIT_COUNT)) return false;
		int memory, phase, handover, powered;
		double timer, haltTime;
		if (sscanf_s( line + 5, "%d %d %lf %lf %d %d", &memory, &phase, &timer, &haltTime, &handover, &powered ) != 6) return false;
		if ((memory < 0) || (memory > 2) || (phase < 0) || (phase > 4)) return false;
		Unit& u = unit[g];
		u.memory = static_cast<Memory>(memory);
		u.phase = static_cast<Phase>(phase);
		u.timer = timer;
		u.haltTime = haltTime;
		u.handover = (handover != 0);
		u.powered = (powered != 0);
		restored[g] = true;
		return true;
	}

	void GPCHardware::OnSaveState( FILEHANDLE scn ) const
	{
		unsigned int mask = 0;
		for (int v = 0; v < PASS_UNITS; v++)
			for (int t = 0; t < PASS_UNITS; t++)
				if (vote[v][t]) mask |= 1u << ((4 * v) + t);
		if (bfsEngaged) oapiWriteScenario_int( scn, "BFS_ENG", 1 );
		if (mask != 0) oapiWriteScenario_int( scn, "VOTES", static_cast<int>(mask) );
		unsigned int mmuMask = (mmuBusFailed[0] ? 1u : 0u) | (mmuBusFailed[1] ? 2u : 0u);
		if (mmuMask != 0) oapiWriteScenario_int( scn, "MMU_DBUS", static_cast<int>(mmuMask) );
		for (int g = 0; g < UNIT_COUNT; g++)
		{
			if (!initialized && !restored[g]) continue;// before the first step the switches have not been read: nothing to say
			const Unit& u = unit[g];
			char key[8], value[96];
			sprintf_s( key, sizeof( key ), "UNIT%d", g + 1 );
			sprintf_s( value, sizeof( value ), "%d %d %.3f %.3f %d %d", static_cast<int>(u.memory), static_cast<int>(u.phase), u.timer, u.haltTime, u.handover ? 1 : 0, u.powered ? 1 : 0 );
			oapiWriteScenario_string( scn, key, value );
			sprintf_s( key, sizeof( key ), "BBU%d", g + 1 );
			sprintf_s( value, sizeof( value ), "%.6f %.3f %u %d", u.bbuCharge, u.powerOffS, u.memEpoch, u.powerOnHold ? 1 : 0 );
			oapiWriteScenario_string( scn, key, value );
		}
	}
}
