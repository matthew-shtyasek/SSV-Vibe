// The part of the class Atlantis that the stand of the subsystems needs (see OrbiterFake.h): the data that the subsystems read and the calls that they make.
// Atlantis.cpp (the vessel with all its systems) is not compiled in the stand.
#include "OrbiterFake.h"
#include <DiscreteBundleManager.h>
#include <map>// (the standard headers first: the macro below must not change them)
#include <string>
#include <vector>
#include <StepProfiler.h>
// Atlantis keeps the flight state and the pointers to its systems in private members and has no setters (the real constructor and the real sequence of the flight set
// them). The stand sets them: the members are public only in this file (the layout of the class does not change with the access of the members).
#define private public
#include "../../OV/Atlantis.h"
#undef private
#include "../../OV/APU.h"
#include "../../OV/AtlantisSubsystemDirector.h"
#include "../../OV/CabinLighting.h"
#include "../../OV/RCSFeed.h"
#include "../../OV/RCSMath.h"
#include "../../OV/RMS.h"
#include "../../OV/ActiveLatchGroup.h"
#include "../../OV/SSVOptions.h"
#include "../../OV/WSB.h"
#include "../../OV/dps/IDP.h"
#include "../../OV/dps/MasterTimingUnit.h"
#include "../../OV/mission/Mission.h"
#include "../../OV/eps/PRSD.h"
#include "../../OV/eps/PowerSystem.h"
#include "../../OV/vc/DimmerKnob.h"
#include "../../OV/vc/MDU.h"
#include "../../T0UmbilicalReference.h"

Atlantis::Atlantis( OBJHANDLE hVessel, int fmodel )
	: VESSEL4( hVessel, fmodel )
{
	// the memory is zeroed by the stand (the fixture Shuttle) before the construction: the pointers and the numbers that this constructor does not set are zero
	options = new SSVOptions();
	bundleManager = new DiscreteBundleManager();
}

Atlantis::~Atlantis()
{
	delete options;
	delete bundleManager;
}

DiscreteBundleManager* Atlantis::BundleManager() const
{
	return bundleManager;
}

SSVOptions* Atlantis::GetOptions( void ) const
{
	return options;
}

const VECTOR3& Atlantis::GetOrbiterCoGOffset( void ) const
{
	return orbiter_ofs;
}

XRSound* Atlantis::GetSound( void ) const
{
	return NULL;// no sound
}

VISHANDLE Atlantis::Get_vis( void ) const
{
	return NULL;// no visual: the subsystems do not animate the mesh
}

// the arm and the payload MPM that the fixture made (the real class has them as members that the real constructor fills)
static MPM_Base* g_portMPM = NULL;
static MPM_Base* g_starboardMPM = NULL;

void fake::SetMPMs( MPM_Base* port, MPM_Base* starboard )
{
	g_portMPM = port;
	g_starboardMPM = starboard;
}

MPM_Base* Atlantis::GetPortMPM( void ) const
{
	return g_portMPM;
}

MPM_Base* Atlantis::GetStarboardMPM( void ) const
{
	return g_starboardMPM;
}

gcCore* Atlantis::D3D9( void ) const
{
	return NULL;// no graphics client
}

int Atlantis::GetVCMode( void ) const
{
	return 0;
}

void fake::SetFlightState( Atlantis* sts, int state )
{
	sts->status = state;
}

static dps::IDP* dummyIdpBlocks[4] = {NULL, NULL, NULL, NULL};// the blocks that Wire made

void fake::Wire( Atlantis* sts, const Wiring& w )
{
	sts->psubsystems = w.director;
	for (int i = 0; i < 3; i++) sts->pAPU[i] = w.apu[i];
	sts->pRCSFeed = w.rcsFeed;
	sts->pPRSD = w.prsd;
	sts->pCabinLighting = w.cabinLighting;
	sts->pPowerSystem = w.power;
	for (int i = 0; i < 4; i++)
	{
		if (w.idp[i] != NULL) sts->pIDP[i] = w.idp[i];
		else if (w.dummyIdp && (sts->pIDP[i] == NULL))
		{
			sts->pIDP[i] = static_cast<dps::IDP*>(calloc( 1, sizeof( dps::IDP ) ));
			dummyIdpBlocks[i] = sts->pIDP[i];
		}
	}
	if (w.mtu != NULL) sts->pMTU = w.mtu;
	if (w.rms != NULL) sts->pRMS = w.rms;
	if (w.mission != NULL) sts->pMission = w.mission;
}

void fake::Unwire( Atlantis* sts )
{
	for (int i = 0; i < 4; i++)
	{
		free( dummyIdpBlocks[i] );
		dummyIdpBlocks[i] = NULL;
		sts->pIDP[i] = NULL;
	}
}


// ---- the systems: the ones that the stand has are found as in the vessel, the others are not there (the systems that call them work without them)
APU* Atlantis::GetAPU( int apu ) const
{
	return pAPU[apu - 1];
}

WSB* Atlantis::GetWSB( int system ) const
{
	if ((system < 1) || (system > 3) || (psubsystems == NULL)) return NULL;
	char name[8];
	sprintf_s( name, sizeof( name ), "WSB%d", system );
	return dynamic_cast<WSB*>(psubsystems->GetSubsystemByName( name ));
}

// one run for all the tests; the line that begins a part of a log is not written (the tests read the lines of the systems)
uint64_t Atlantis::GetRunId( void ) const
{
	return fake::TEST_RUN_ID;
}

void Atlantis::LogSegment( flightlog::Writer&, bool ) const
{
}

void Atlantis::LogEnd( flightlog::Writer& ) const
{
}

bool Atlantis::HasGlassCockpit( void ) const
{
	return fake::GlassCockpit();
}

// the dispersions are off (the numbers do not depend on a seed)
uint64_t Atlantis::GetToleranceSeed( void ) const
{
	return 1;
}

disp::Mode Atlantis::GetEPSDispersion( void ) const
{
	return disp::Mode();
}

disp::Mode Atlantis::GetHydraulicDispersion( void ) const
{
	return disp::Mode();
}

namespace fake
{
	static unsigned int majorMode = 201;
	void SetMajorMode( unsigned int mm ) {majorMode = mm;}
	static bool glassCockpit = false;
	void SetGlassCockpit( bool on ) {glassCockpit = on;}
	bool GlassCockpit( void ) {return glassCockpit;}
	unsigned int MajorMode( void ) {return majorMode;}
}

unsigned int Atlantis::GetGPCMajorMode() const
{
	return fake::MajorMode();
}

static ActiveLatchGroup* fakeActiveLatchGroups[16] = {};
static int fakeActiveLatchGroupCount = 0;

void fake::ClearActiveLatchGroups( void )
{
	for (int i = 0; i < 16; i++) fakeActiveLatchGroups[i] = NULL;
	fakeActiveLatchGroupCount = 0;
}

void fake::AddActiveLatchGroup( ActiveLatchGroup* group )
{
	if ((group != NULL) && (fakeActiveLatchGroupCount < 16)) fakeActiveLatchGroups[fakeActiveLatchGroupCount++] = group;
}

void Atlantis::GetPayloadLatchMotors( double motors[3][2] ) const
{
	for (int i = 0; i < 3; i++) motors[i][0] = motors[i][1] = 0.0;
	for (int i = 0; i < fakeActiveLatchGroupCount; i++)
		if (fakeActiveLatchGroups[i] != NULL) fakeActiveLatchGroups[i]->AddMotorsRunning( motors );
}

int Atlantis::GetPayloadsInBay( void ) const
{
	return 0;
}


// ---- the flight logs: real writers, in a folder of the stand (fake::FlightLogLines gives the lines)
flightlog::Writer* Atlantis::RotLog( void )
{
	return &fake::LogWriter( "rot" );
}

flightlog::Writer* Atlantis::EpsLog( void )
{
	return &fake::LogWriter( "eps" );
}

flightlog::Writer* Atlantis::HydLog( void )
{
	return &fake::LogWriter( "hyd" );
}

flightlog::Writer* Atlantis::NavLog( void )
{
	return &fake::LogWriter( "nav" );
}

void Atlantis::LogFaultMessage( unsigned int cwclass, const char* text )
{
	fake::LogWriter( "nav" ).Line( "MSG class=%u text=\"%s\"", cwclass, text );
}

void Atlantis::LogAlarm( const char* kind )
{
	fake::LogWriter( "nav" ).Line( "CW kind=%s", kind );
}

void Atlantis::LogLanding( bool, bool, bool )
{
}

void Atlantis::LogPayload( const char* latch, const char* payload, double mass, bool attached )
{
	fake::LogWriter( "nav" ).Line( "PAYLOAD op=%s latch=%s name=%s mass=%.0f", attached ? "attach" : "release", latch, payload, mass );
}

void Atlantis::LogDocking( const char* event, const char* target )
{
	fake::LogWriter( "nav" ).Line( "DOCK event=%s target=%s", event, target );
}

void Atlantis::LogArm( const double[6], const char* )
{
}


// ---- what the systems ask of the vessel and the cabin (kept for the tests)
void Atlantis::SetRCSJetFeed( int jet, int source )
{
	fake::Outputs().jetFeed[jet] = source;
}

void Atlantis::SetPanelLighting( int channel, double scale )
{
	fake::Outputs().panelLighting[channel] = scale;
}

void Atlantis::SetCabinBrightness( double scale, double middeckScale )
{
	fake::Outputs().cabinScale = scale;
	fake::Outputs().middeckScale = middeckScale;
}

UINT Atlantis::OVmesh( void ) const
{
	return 0;// the mesh of the orbiter is the first one of the vessel
}

DEVMESHHANDLE Atlantis::GetOVDevMesh( void ) const
{
	return NULL;
}

void Atlantis::DefineTouchdownPoints( void )
{
	fake::Outputs().touchdownUpdates++;
}

bool Atlantis::SetSSMEGimbalAngles( unsigned usMPSNo, double degPitch, double degYaw )
{
	fake::Outputs().gimbal[(int)usMPSNo] = std::make_pair( degPitch, degYaw );
	return true;
}

// ---- the systems of the vessel that the stand does not have: the answers of a quiet vessel on the pad (virtual methods that the subsystems call)
dps::IDP* Atlantis::GetIDP( unsigned short usIDPNumber ) const
{
	return pIDP[usIDPNumber - 1];
}

void Atlantis::RefreshGncSoftwareBindings()
{
	// The fake vessel doesn't use the cached RSLS/SSME/ATVC callbacks.
}

vc::MDU* Atlantis::GetMDU( unsigned short ) const
{
	return NULL;
}

bool Atlantis::RegisterMDU( unsigned short, vc::MDU* )
{
	return true;
}

double Atlantis::GetHydSysPress( int sys ) const
{
	return (pAPU[sys - 1] != NULL) ? pAPU[sys - 1]->GetHydraulicPressure() : 0.0;
}

bool Atlantis::HydraulicsOK( void ) const
{
	for (int i = 0; i < 3; i++)
		if ((pAPU[i] != NULL) && (pAPU[i]->GetHydraulicPressure() >= 2800)) return true;
	return false;
}

void Atlantis::GetBrakePosition( double& CDRLeft, double& CDRRight, double& PLTLeft, double& PLTRight ) const
{
	CDRLeft = CDRRight = PLTLeft = PLTRight = 0.0;
}

void Atlantis::GetRHCPosition( unsigned short ID, double& Pitch, double& Roll, double& Yaw, short& TrimPitch, short& TrimRoll ) const
{
	const fake::VesselOutputs& o = fake::Outputs();
	Pitch = o.rhc[ID][0];
	Roll = o.rhc[ID][1];
	Yaw = o.rhc[ID][2];
	TrimPitch = TrimRoll = 0;
}

void Atlantis::GetTHCPosition( unsigned short ID, short& X, short& Y, short& Z ) const
{
	const fake::VesselOutputs& o = fake::Outputs();
	X = o.thc[ID][0];
	Y = o.thc[ID][1];
	Z = o.thc[ID][2];
}

void Atlantis::GetRPTAPosition( double& pos ) const
{
	pos = 0.0;
}

void Atlantis::GetSBTCPosition( unsigned short, double& pos, bool& TO ) const
{
	pos = 0.0;
	TO = false;
}

double Atlantis::GetMET() const
{
	if (pMTU != NULL)
		return pMTU->GetMETDay( 0 ) * 86400.0 + pMTU->GetMETHour( 0 ) * 3600.0 + pMTU->GetMETMin( 0 ) * 60.0 + pMTU->GetMETSec( 0 ) + pMTU->GetMETMilli( 0 ) / 1000.0;
	return met;
}

unsigned short Atlantis::GetGPCMET( unsigned short, unsigned short& usDay, unsigned short& usHour, unsigned short& usMin, unsigned short& usSec )
{
	usDay = usHour = usMin = usSec = 0;
	return 0;
}

void Atlantis::RecordLaunch( double launchMjd )
{
	fake::Outputs().launchRecordedMjd = launchMjd;
}

unsigned short Atlantis::GetGPCClock( unsigned short, unsigned short& usDay, unsigned short& usHour, unsigned short& usMin, unsigned short& usSec )
{
	usDay = usHour = usMin = usSec = 0;
	return 0;
}

void Atlantis::SetSSMEActPos( int num, double Ppos, double Ypos )
{
	fake::Outputs().gimbal[num] = std::make_pair( Ppos, Ypos );
}

// the launch (nothing of it exists in the stand)
double Atlantis::GetETLH2UllagePressure( void ) const { return 0.0; }
double Atlantis::GetETLOXUllagePressure( void ) const { return 0.0; }
short Atlantis::GetETPropellant() const { return 0; }
double Atlantis::GetETPropellant_B( void ) const { return 0.0; }
int Atlantis::GetHeRegPress( int ) const { return 0; }
int Atlantis::GetHeTankPress( int ) const { return 0; }
unsigned int Atlantis::GetHoldFlags( void ) const { return 0; }
bool Atlantis::GetLaunchSequenceAbortFlag( void ) const { return false; }
double Atlantis::GetLH2ManifPress( void ) const { return 0.0; }
double Atlantis::GetLOXManifPress( void ) const { return 0.0; }
PROPELLANT_HANDLE Atlantis::GetLH2Tank( void ) const { return NULL; }
PROPELLANT_HANDLE Atlantis::GetLOXTank( void ) const { return NULL; }
bool Atlantis::GetRSCountdownHoldFlag( void ) const { return false; }
double Atlantis::GetSRBChamberPressure( void ) { return 0.0; }
void Atlantis::HeFillTank( int, double ) {}
void Atlantis::PSN4( void ) {}
void Atlantis::SetGMTLO( double ) {}
void Atlantis::SetGMTLOSetCommandFlag( bool ) {}
void Atlantis::SetLPSCountdownHoldFlag( bool ) {}
void Atlantis::SetLPSGoForAutoSequenceStartFlag( bool ) {}
void Atlantis::SetLPSGoForEngineStartFlag( bool ) {}
void Atlantis::SetResumeCountCommandFlag( bool ) {}
T0UmbilicalReference* Atlantis::T0UmbRef( void ) const { return NULL; }

// ---- what the software commands in the vessel: kept for the tests (the engines and the jets are not simulated)
void Atlantis::SetEntryJets( bool on )
{
	fake::Outputs().entryJets = on;
}

void Atlantis::SetRotationJets( int axis, bool a, bool b )
{
	fake::Outputs().rotationJets[axis] = std::make_pair( a, b );
}

bool Atlantis::RCSRailsConsume( double a, double b )
{
	fake::Outputs().rcsRailsUsed += a + b;
	return true;
}

double Atlantis::RCSPropellantTotal( void ) const
{
	return fake::Outputs().rcsPropellantTotal;
}

void Atlantis::LogRCSCommand( const char*, int, double ) {}
void Atlantis::LogTransitionCommand( int, double, double, double, double, double, double ) {}

bool Atlantis::SetSSMEThrustLevel( unsigned short engine, double level )
{
	fake::Outputs().ssmeThrust[engine] = level;
	return true;
}

double Atlantis::GetSSMEThrustLevel( unsigned short engine )
{
	return fake::Outputs().ssmeThrust[engine];
}

bool Atlantis::SetSSMEParams( unsigned short, double, double, double )
{
	return true;
}

void Atlantis::SetSSMEMesh( unsigned short, MESHHANDLE )
{
}

void Atlantis::SetSSMEGH2burn( int, bool )
{
}

void Atlantis::SetMPSDumpLevel( unsigned int which, double level )
{
	fake::Outputs().mpsDumpLevel[(int)which] = level;
}

void Atlantis::UpdateMPSManifold( void )
{
}

double Atlantis::CalcNetSSMEThrust( void ) const
{
	return (fake::Outputs().ascentThrustN >= 0.0) ? fake::Outputs().ascentThrustN : 0.0;
}

void Atlantis::CalcSSMEThrustAngles( unsigned int, double& pitch, double& yaw ) const
{
	pitch = yaw = 0.0;
}

void Atlantis::SetOMSThrustLevel( unsigned short engine, double level )
{
	fake::Outputs().omsThrust[engine] = level;
}

double Atlantis::GetOMSThrustLevel( unsigned short engine ) const
{
	const auto it = fake::Outputs().omsThrust.find( engine );
	return (it != fake::Outputs().omsThrust.end()) ? it->second : 0.0;
}

void Atlantis::GimbalOMS( unsigned int engine, double pitch, double yaw )
{
	fake::Outputs().omsGimbal[(int)engine] = std::make_pair( pitch, yaw );
}

void Atlantis::SetSRBGimbalAngles( SIDE, double, double )
{
}

void Atlantis::IgniteSRBs( void )
{
	fake::Outputs().srbIgnitions++;
}

void Atlantis::SeparateBoosters( double )
{
	fake::Outputs().boosterSeparations++;
}

void Atlantis::SeparateTank( void )
{
	fake::VesselData& d = fake::Data( this );
	if (d.etSepReleaseTime >= 0.0) return;
	fake::Outputs().tankSeparations++;
	d.etSepReleaseTime = oapiGetSimTime();
	if (d.etSepPostMass > 0.0)
	{
		d.mass = d.etSepPostMass;
		d.pmi = d.etSepPostPMI;
		d.rcsCG = d.etSepPostCG;
	}
}

double Atlantis::GetETSepThrustStart( void ) const
{
	return fake::Data( this ).etSepThrustStart;
}

bool Atlantis::HasETSepReleased( void ) const
{
	return fake::Data( this ).etSepReleaseTime >= 0.0;
}

bool Atlantis::HasETSepAutoJets( void ) const
{
	return rcsjets::HasETSepAutoJets( fake::Data( this ).rcsExcluded );
}

VECTOR3 Atlantis::ChooseOrbitVernierCommands( const VECTOR3& error, const VECTOR3& limits, double simdt )
{
	const auto& d = fake::Data(this);
	uint64_t sets[3][2];
	for (int a = 0; a < 3; ++a)
	{
		sets[a][0] = rcsjets::SelectRotation(a, -1, 2, true, d.rcsExcluded, _V(0.0,0.0,0.0));
		sets[a][1] = rcsjets::SelectRotation(a, 1, 2, true, d.rcsExcluded, _V(0.0,0.0,0.0));
	}
	return rcsjets::ChooseVernierCommands(sets, d.etSepValves, d.rcsExcluded, d.rcsUseCG ? d.rcsCG : _V(0.0,0.0,0.0),
		d.pmi * d.mass, simdt, rcsmath::ThrustReduction(oapiGetTimeAcceleration()), error, limits);
}

VECTOR3 Atlantis::GetETSepPendingRates( double simdt )
{
	const auto& d = fake::Data( this );
	return rcsjets::PredictETSepRateChange( d.etSepValves, d.rcsExcluded, d.rcsCG, d.pmi * d.mass, simdt, rcsmath::ThrustReduction( oapiGetTimeAcceleration() ) );
}

double Atlantis::GetTransitionRCSTorque( int axis, int sign, double level )
{
	const auto& d = fake::Data( this );
	bool vernier;
	const int k = rcsjets::RotationJetCount( axis, level, vernier );
	VECTOR3 force, moment;
	rcsjets::SetWrench( rcsjets::SelectRotation( axis, sign, k, vernier, d.rcsExcluded, d.rcsCG, d.pmi ), d.rcsCG, force, moment );
	const VECTOR3 direction = rcsjets::RotationAxis( axis, sign );
	const auto* bundle = BundleManager()->FindBundle( "THRUSTER_CMD" );
	if (bundle && (bundle->GetVoltage( 5 ) < -0.5))
	{
		const VECTOR3 inertia = d.pmi * d.mass;
		const double requested = (std::max)( 1.0, rcsjets::Dot3( moment, direction ) ) / inertia.data[axis];
		const uint64_t set = rcsjets::SelectETSep( d.rcsExcluded, d.rcsCG, inertia, direction * requested );
		rcsjets::SetWrench( set, d.rcsCG, force, moment );
	}
	return (std::max)( 0.0, rcsjets::Dot3( moment, direction ) );
}

void Atlantis::ETPressurization( double, double )
{
}

PROPELLANT_HANDLE Atlantis::GetPropellantTank( int ) const
{
	return nullptr;// the harness has no Orbiter propellant resources
}

double Atlantis::GetPropellantLevel( PROPELLANT_HANDLE ) const
{
	return 1.0;
}

int Atlantis::Get_status( void ) const
{
	return status;
}

AtlantisSubsystemDirector* Atlantis::SubsystemDirector( void ) const
{
	return psubsystems;
}

bool Atlantis::DcPowerAvailable( void ) const
{
	return (pPowerSystem == NULL) || pPowerSystem->AnyDcBusPowered();
}

bool Atlantis::MtuPowered( void ) const
{
	return (pPowerSystem == NULL) || pPowerSystem->MtuPowered();
}

dps::MasterTimingUnit* Atlantis::MTU( void ) const
{
	return pMTU;
}

mission::Mission* Atlantis::GetMissionData() const
{
	return pMission;
}

// the panels and the umbilical (the stand has none)
bool vc::MDU::SetPrimaryIDP( dps::IDP* )
{
	return true;
}

bool vc::MDU::SetSecondaryIDP( dps::IDP* )
{
	return true;
}

// VC-only MDU methods referenced by CRT.cpp in the stand (no vc::MDU is instantiated by harness tests)
bool vc::MDU::IsDisplayPowered( void ) const
{
	return false;
}

void vc::MDU::PaintDisplay( oapi::Sketchpad*, int, int )
{
}

void T0UmbilicalReference::FireHDPPICs( void )
{
}

void T0UmbilicalReference::FireT0UmbilicalPICs( void )
{
}

// the knobs of the panels (the stand has none)
void vc::DimmerKnob::RefreshAll( void )
{
}
