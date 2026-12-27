// Propellant valves of the OMS and RCS: valve motors and talkbacks of the panels O7 and O8, and the source of the propellant of every jet (see RCSValves.h).
#include "RCSFeed.h"
#include "Atlantis.h"
#include "eps/PowerSystem.h"
#include <cstdio>
#include <cmath>
#include <cstdlib>


using namespace rcsvalves;


RCSFeed::RCSFeed( AtlantisSubsystemDirector* _director ):AtlantisSubsystem( _director, "RCSFeed" ), tiedOms( false ), tiedRcs( false )
{
	for (int sw = 0; sw < SW_COUNT; sw++)
	{
		valve[sw] = NominalValve( sw );
		moveFrac[sw] = 0.0;
		gpcCommand[sw] = -1.0;
	}
	const rcsjets::Def* jets = rcsjets::Jets();
	for (int j = 0; j < rcsjets::COUNT; j++)
	{
		source[j] = SRC_NONE;
		const char c = jets[j].name[0];
		jetSide[j] = (c == 'L') ? 0 : ((c == 'R') ? 1 : 2);
		jetManifold[j] = jets[j].name[1] - '0';
	}
}

void RCSFeed::Realize()
{
	for (int b = 0; b < BUNDLE_COUNT; b++)
	{
		char name[32];
		sprintf_s( name, sizeof( name ), "RCSFEED_SW_%d", b );
		discsignals::DiscreteBundle* pBundle = BundleManager()->CreateBundle( name, BUNDLE_LINES );
		sprintf_s( name, sizeof( name ), "RCSFEED_TB_%d", b );
		discsignals::DiscreteBundle* pTbBundle = BundleManager()->CreateBundle( name, BUNDLE_LINES );
		for (int sw = b * SWITCHES_PER_BUNDLE; (sw < ((b + 1) * SWITCHES_PER_BUNDLE)) && (sw < SW_COUNT); sw++)
		{
			swClose[sw].Connect( pBundle, LineClose( sw ) );
			swOpen[sw].Connect( pBundle, LineOpen( sw ) );
			tbClose[sw].Connect( pTbBundle, LineClose( sw ) );
			tbOpen[sw].Connect( pTbBundle, LineOpen( sw ) );
		}
	}
}

int RCSFeed::MovingValves( int bus ) const
{
	int n = 0;
	for (int sw = bus; sw < SW_COUNT; sw += 3)
		if (HasValve( sw ) && (moveFrac[sw] > 0.0)) n++;
	return n;
}

double RCSFeed::MovingValveShare( int bus ) const
{
	double s = 0.0;
	for (int sw = bus; sw < SW_COUNT; sw += 3)
		if (HasValve( sw ) && (moveFrac[sw] > 0.0)) s += moveFrac[sw];
	return s;
}

int RCSFeed::GetSwitchPosition( int sw ) const
{
	if ((sw < 0) || (sw >= SW_COUNT)) return POS_GPC;
	if (swOpen[sw].IsSet()) return POS_OPEN;
	if (swClose[sw].IsSet()) return POS_CLOSE;
	return POS_GPC;
}

void RCSFeed::OnPreStep( double simt, double simdt, double mjd )
{
	// the valves go to the position that the switches (or the software) ask for, in 1.5 s, only while their three-phase AC bus can drive the motor
	const eps::PowerSystem* ps = STS()->GetPowerSystem();
	for (int sw = 0; sw < SW_COUNT; sw++)
	{
		moveFrac[sw] = 0.0;
		if (!HasValve( sw )) continue;
		const int acBus = sw % 3;// [E] same AC bus grouping as MovingValves (real MCA bus distribution not in the documents)
		const bool acPowered = (ps == NULL) || (ps->Model().LiveAcPhasesNow( acBus ) >= 2);
		if (acPowered && (simdt > 0.0))
		{
			const double before = valve[sw];
			const double target = ValveTarget( GetSwitchPosition( sw ), gpcCommand[sw], valve[sw] );
			valve[sw] = StepValve( valve[sw], target, simdt );
			// exact motor-on time inside the step when travel finishes before the step end (StepValve moves linearly at 1/TRAVEL_TIME)
			const double fullTravel = simdt / rcsvalves::TRAVEL_TIME;
			const double moved = fabs( valve[sw] - before );
			moveFrac[sw] = (fullTravel > 0.0) ? fmin( 1.0, moved / fullTravel ) : 0.0;
		}

		// the talkback of the valve: OP, CL, or both off in transit (the barber pole)
		const int tb = Talkback( valve[sw] );
		if (tb == 1) tbOpen[sw].SetLine(); else tbOpen[sw].ResetLine();
		if (tb == 0) tbClose[sw].SetLine(); else tbClose[sw].ResetLine();
	}

	// the path of the propellant of every jet: the valve positions decide the tank that feeds it, or that it has none (the jet does not work)
	const Paths paths = ResolvePaths( valve );
	for (int j = 0; j < rcsjets::COUNT; j++)
	{
		const int s = ManifoldSource( valve, paths, jetSide[j], jetManifold[j] );
		if (s != source[j])
		{
			source[j] = s;
			STS()->SetRCSJetFeed( j, s );
		}
	}

	// tied tanks: the pressures must be equal (RCS Workbook 4.3.4); logged once
	const bool oms = rcsvalves::OmsTiedToRcs( paths );
	const bool rcs = rcsvalves::RcsTiedToRcs( paths );
	if (oms && !tiedOms) oapiWriteLog( "(SSV_OV) [WARNING] RCS: an OMS tank is tied to an RCS tank by open valves (the pressures must be equal and the difference less than 50 psi)" );
	if (rcs && !tiedRcs) oapiWriteLog( "(SSV_OV) [INFO] RCS: the left and right RCS tanks are tied by open valves (do not leave both tank isolation valves open with the crossfeed)" );
	tiedOms = oms;
	tiedRcs = rcs;
}

void RCSFeed::OnSaveState( FILEHANDLE scn ) const
{
	// positions of the valves of the 50 switches
	char buf[SW_COUNT * 6 + 8];
	int n = 0;
	for (int sw = 0; sw < SW_COUNT; sw++) n += sprintf_s( buf + n, sizeof( buf ) - n, "%.2f ", valve[sw] );
	oapiWriteScenario_string( scn, "Valves", buf );
}

bool RCSFeed::OnParseLine( const char* line )
{
	if (!_strnicmp( line, "Valves", 6 ))
	{
		const char* p = line + 6;
		for (int sw = 0; sw < SW_COUNT; sw++)
		{
			char* end = NULL;
			const double v = strtod( p, &end );
			if (end == p) break;
			p = end;
			valve[sw] = (v < 0.0) ? 0.0 : ((v > 1.0) ? 1.0 : v);
		}
		return true;
	}
	return false;
}
