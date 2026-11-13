#include "GPCHardware.h"
#include "../GPCPower.h"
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
		DiscreteBundle* pBundle = BundleManager()->CreateBundle( "O6_IPL", 16 );
		iplSource[0].Connect( pBundle, 0 );
		iplSource[1].Connect( pBundle, 1 );
		pBundle = BundleManager()->CreateBundle( "EPS_MAIN_LOST", 16 );
		for (int l = 0; l < 6; l++) lost[l].Connect( pBundle, l );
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
		return gpcpower::HasPower( u.sw.IsSet(), essLost, mainLost );
	}

	bool GPCHardware::MMUReady( int mmu ) const
	{
		if ((mmu < 1) || (mmu > 2)) return false;
		return !lost[mmu - 1].IsSet();
	}

	bool GPCHardware::IPLSourceSelects( int mmu ) const
	{
		if ((mmu < 1) || (mmu > 2)) return false;
		return iplSource[mmu - 1].IsSet();
	}

	void GPCHardware::StartIPL( Unit& u )
	{
		// the microcode overwrites the memory; the selected MMU (exactly one) has to answer, or the microcode does not release the unit
		u.memory = Memory::EMPTY;
		const bool one = (IPLSourceSelects( 1 ) != IPLSourceSelects( 2 ));
		const int mmu = IPLSourceSelects( 1 ) ? 1 : 2;
		if (one && MMUReady( mmu ))
		{
			u.phase = Phase::IPL_BOOT;
			u.timer = IPL_BOOTSTRAP_S;
		}
		else u.phase = Phase::IPL_LOCKED;
	}

	void GPCHardware::StepUnit( Unit& u, double dt )
	{
		const Mode mode = ModeOf( u );
		const bool power = HasPower( u );
		const bool pbEdge = u.iplPb.IsSet() && !u.iplPrev;
		u.iplPrev = u.iplPb.IsSet();

		if (!power)
		{
			// the memory is volatile: the unit starts again from nothing
			u.powered = false;
			u.memory = Memory::EMPTY;
			u.phase = Phase::HARDWARE;
			u.timer = 0.0;
			u.haltTime = 0.0;
			u.handover = false;
		}
		else
		{
			u.powered = true;
			const bool oneSource = (IPLSourceSelects( 1 ) != IPLSourceSelects( 2 ));
			const bool sourceReady = oneSource && MMUReady( IPLSourceSelects( 1 ) ? 1 : 2 );
			switch (u.phase)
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
						if (pbEdge) StartIPL( u );
					}
					else
					{
						// the mode switch hands the unit over to the software, if there is software in the memory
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

		const bool processing = power && (u.phase == Phase::SOFTWARE) && (mode == Mode::RUN);
		if (processing && !u.processing) u.restarts++;
		if (u.processing && !processing && (!power || (mode == Mode::HALT))) u.fails++;
		// RUN to STBY: the talkback goes to barberpole (PASS has shut down); STBY from HALT keeps RUN (the handover from the hardware to the software)
		if (u.processing && (mode != Mode::RUN)) u.handover = false;
		if (processing) u.handover = true;
		u.processing = processing;
	}

	void GPCHardware::Publish( Unit& u )
	{
		const bool run = u.powered && (u.phase == Phase::SOFTWARE) && u.handover;
		const bool ipl = u.powered && ((u.phase == Phase::IPL_BOOT) || (u.phase == Phase::IPL_LOCKED));
		const bool output = u.powered && (u.phase == Phase::SOFTWARE) && u.processing && !u.terminate.IsSet() && !u.backup.IsSet();
		const bool sleep = u.powered && (u.phase == Phase::HARDWARE) && (ModeOf( u ) == Mode::HALT) && (u.haltTime >= SLEEP_DELAY_S);
		if (run) u.runTb.SetLine();
		else u.runTb.ResetLine();
		if (ipl) u.iplTb.SetLine();
		else u.iplTb.ResetLine();
		if (output) u.outputTb.SetLine();
		else u.outputTb.ResetLine();
		if (sleep) u.sleepOut.SetLine();
		else u.sleepOut.ResetLine();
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
				u.processing = HasPower( u ) && (u.phase == Phase::SOFTWARE) && (mode == Mode::RUN);
				u.iplPrev = u.iplPb.IsSet();
			}
			initialized = true;
		}
		for (int g = 0; g < UNIT_COUNT; g++)
		{
			StepUnit( unit[g], simdt );
			Publish( unit[g] );
		}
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
		return !u.terminate.IsSet() && !u.backup.IsSet();
	}

	bool GPCHardware::Sleeping( int unitNo ) const
	{
		if ((unitNo < 1) || (unitNo > UNIT_COUNT)) return false;
		const Unit& u = unit[unitNo - 1];
		return u.powered && (u.phase == Phase::HARDWARE) && (ModeOf( u ) == Mode::HALT) && (u.haltTime >= SLEEP_DELAY_S);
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
		for (int g = 0; g < UNIT_COUNT; g++)
		{
			if (!initialized && !restored[g]) continue;// before the first step the switches have not been read: nothing to say
			const Unit& u = unit[g];
			char key[8], value[96];
			sprintf_s( key, sizeof( key ), "UNIT%d", g + 1 );
			sprintf_s( value, sizeof( value ), "%d %d %.3f %.3f %d %d", static_cast<int>(u.memory), static_cast<int>(u.phase), u.timer, u.haltTime, u.handover ? 1 : 0, u.powered ? 1 : 0 );
			oapiWriteScenario_string( scn, key, value );
		}
	}
}
