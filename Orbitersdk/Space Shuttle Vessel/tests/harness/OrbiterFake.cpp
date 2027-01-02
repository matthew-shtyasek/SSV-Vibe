// The fake of the Orbiter API for the stand of the subsystems (see OrbiterFake.h).
#include "OrbiterFake.h"
#include <MFDAPI.h>
#include "../../OV/FlightLog.h"
#include "../../OV/RMSArmPose.h"
#include <algorithm>
#include <direct.h>
#include <filesystem>
#include <fstream>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <map>

namespace fake
{
	static std::map<const VESSEL*, std::unique_ptr<VesselData>> g_vessels;
	static std::vector<std::unique_ptr<VesselData>> g_created;// vessels made by the code (no VESSEL interface)
	static std::vector<std::unique_ptr<VesselData>> g_bodies;// the celestial bodies (the Earth) that oapiGetObjectByName finds
	static std::vector<std::string> g_log;
	static std::vector<Created> g_createdInfo;
	static std::vector<rmsjettison::Pose> g_rmsCreated;
	static double g_timeAcc = 1.0;
	static double g_simt = 0.0, g_dt = 0.05;
	static double epochMjd = 51544.0;
	static bool g_timeAccChanged = false;

	static std::string g_root;
	static std::map<std::string, std::unique_ptr<flightlog::Writer>> g_writers;

	void SetRepositoryRoot( const char* root )
	{
		g_root = (root != NULL) ? root : "";
	}

	static VesselOutputs g_outputs;

	void Reset( void )
	{
		// The code reads its data and writes its logs relative to the folder of Orbiter. The stand has a folder of its own (in the temporary folder) for that, with junctions to the
		// folders of the data of the repository (Config, Missions, Scenarios), made once; the logs of a test (SSV_FlightLogs) are removed at the start of the next one. Only that
		// folder is removed: a recursive removal must not go through a junction into the repository.
		ClearActiveLatchGroups();
		g_writers.clear();
		// a folder of its own for the build with the AddressSanitizer: the two builds can run at the same time (they share the logs of a test otherwise: the test of the lines of the log of the APU failed)
#ifdef __SANITIZE_ADDRESS__
		const std::filesystem::path work = std::filesystem::temp_directory_path() / "ssv_harness_work_asan";
#else
		const std::filesystem::path work = std::filesystem::temp_directory_path() / "ssv_harness_work";
#endif
		std::error_code ec;
		std::filesystem::create_directories( work, ec );
		_chdir( work.string().c_str() );
		std::filesystem::remove_all( work / flightlog::FOLDER, ec );
		if (!g_root.empty())
		{
			for (const char* folder : {"Config", "Missions", "Scenarios"})
			{
				if (std::filesystem::exists( work / folder, ec ) || !std::filesystem::exists( std::filesystem::path( g_root ) / folder, ec )) continue;
				const std::string command = std::string( "mklink /J \"" ) + (work / folder).string() + "\" \"" + (std::filesystem::path( g_root ) / folder).string() + "\" >nul";
				system( ("\"" + command + "\"").c_str() );
			}
		}
		g_outputs = VesselOutputs();
		g_vessels.clear();
		g_created.clear();
		g_bodies.clear();
		g_bodies.emplace_back( new VesselData() );
		g_bodies.back()->name = "Earth";
		g_bodies.back()->mass = 5.97e24;
		g_log.clear();
		g_createdInfo.clear();
		g_rmsCreated.clear();
		g_timeAcc = 1.0;
		g_timeAccChanged = false;
		g_simt = 0.0;
		epochMjd = 51544.0;
		g_dt = 0.05;
	}

	flightlog::Writer& LogWriter( const char* kind )
	{
		std::unique_ptr<flightlog::Writer>& w = g_writers[kind];
		if (!w) w.reset( new flightlog::Writer() );
		if (!w->IsOpen()) w->Open( TEST_RUN_ID, kind );
		return *w;
	}

	std::vector<std::string> FlightLogLines( const char* kind )
	{
		std::vector<std::string> lines;
		auto it = g_writers.find( kind );
		if (it != g_writers.end()) it->second->Close();
		std::vector<std::filesystem::path> files;
		char folder[96];
		flightlog::RunFolder( folder, sizeof( folder ), TEST_RUN_ID );
		for (const auto& e : std::filesystem::directory_iterator( folder ))
		{
			if (e.path().filename().string() == std::string( kind ) + ".log") files.push_back( e.path() );
		}
		std::sort( files.begin(), files.end() );
		for (const auto& f : files)
		{
			std::ifstream in( f );
			std::string line;
			while (std::getline( in, line )) if (!line.empty() && (line[0] != '#')) lines.push_back( line );
		}
		return lines;
	}

	VesselOutputs& Outputs( void )
	{
		return g_outputs;
	}

	// Earth.cfg at the fixture epoch. GNCUtilities propagates this orientation
	// to the requested GMT using the flight software Earth rate.
	void SetEarthEpoch( double mjd )
	{
		epochMjd = mjd;
		const double days = mjd - 51544.5;
		const double node = PI2 * days / -9413040.4;
		const double spin = 4.88948754 + PI2 * days * 86400.0 / 86164.10132;
		const double tilt = 0.4090928023;
		auto longitude = []( double a ) { return _M( cos( a ), 0, -sin( a ), 0, 1, 0, sin( a ), 0, cos( a ) ); };
		const MATRIX3 obliquity = _M( 1, 0, 0, 0, cos( tilt ), -sin( tilt ), 0, sin( tilt ), cos( tilt ) );
		g_bodies.front()->grot = mul( longitude( node ), mul( obliquity, longitude( spin ) ) );
	}

	void SetTime( double simt, double dt )
	{
		g_simt = simt;
		g_dt = dt;
	}

	VesselData& Add( VESSEL* v, const char* name )
	{
		std::unique_ptr<VesselData>& d = g_vessels[v];
		if (!d) d.reset( new VesselData() );
		d->iface = v;
		d->name = name;
		return *d;
	}

	VesselData& Data( const VESSEL* v )
	{
		std::unique_ptr<VesselData>& d = g_vessels[v];
		if (!d)
		{
			d.reset( new VesselData() );
			d->iface = const_cast<VESSEL*>(v);
			d->name = "vessel";
		}
		return *d;
	}

	OBJHANDLE Handle( const VESSEL* v )
	{
		return &Data( v );
	}

	const std::vector<std::string>& Log( void )
	{
		return g_log;
	}

	bool LogContains( const char* text )
	{
		for (const std::string& l : g_log) if (l.find( text ) != std::string::npos) return true;
		return false;
	}

	void SetTimeAcceleration( double a )
	{
		g_timeAcc = a;
	}

	bool TimeAccelerationChanged( void )
	{
		return g_timeAccChanged;
	}

	const std::vector<Created>& CreatedVessels( void )
	{
		return g_createdInfo;
	}

	const std::vector<rmsjettison::Pose>& CreatedRmsPoses( void )
	{
		return g_rmsCreated;
	}

	static VesselData* Vd( OBJHANDLE h )
	{
		return static_cast<VesselData*>(h);
	}
}


// ---- log
void oapiWriteLog( char* line )
{
	fake::g_log.push_back( line );
}

void oapiWriteLogV( const char* format, ... )
{
	char buf[1024];
	va_list args;
	va_start( args, format );
	vsnprintf( buf, sizeof( buf ), format, args );
	va_end( args );
	fake::g_log.push_back( buf );
}


// ---- time, random numbers
double oapiGetTimeAcceleration( void )
{
	return fake::g_timeAcc;
}

void oapiSetTimeAcceleration( double warp )
{
	fake::g_timeAcc = warp;
	fake::g_timeAccChanged = true;
}

double oapiGetSimTime( void )
{
	return fake::g_simt;
}

bool oapiCameraInternal( void )
{
	return false;// the camera of the stand is outside of the vessel (the bang of an explosion is heard)
}

double oapiGetSysStep( void )
{
	return fake::g_dt;
}

double oapiRand( void )
{
	return rand() / (double)RAND_MAX;
}


// ---- scenario files
void oapiWriteScenario_string( FILEHANDLE scn, char* item, char* string )
{
	fake::File* f = static_cast<fake::File*>(scn);
	f->text += item;
	f->text += ' ';
	f->text += string;
	f->text += '\n';
}

void oapiWriteScenario_int( FILEHANDLE scn, char* item, int i )
{
	char buf[64];
	snprintf( buf, sizeof( buf ), "%d", i );
	oapiWriteScenario_string( scn, item, buf );
}

void oapiWriteScenario_float( FILEHANDLE scn, char* item, double d )
{
	char buf[64];
	snprintf( buf, sizeof( buf ), "%.9g", d );
	oapiWriteScenario_string( scn, item, buf );
}

void oapiWriteLine( FILEHANDLE scn, char* line )
{
	fake::File* f = static_cast<fake::File*>(scn);
	f->text += line;
	f->text += '\n';
}

bool oapiReadScenario_nextline( FILEHANDLE scn, char*& line )
{
	fake::File* f = static_cast<fake::File*>(scn);
	if (f->readPos >= f->text.size()) return false;
	size_t end = f->text.find( '\n', f->readPos );
	if (end == std::string::npos) end = f->text.size();
	const size_t n = std::min<size_t>( end - f->readPos, sizeof( f->line ) - 1 );
	memcpy( f->line, f->text.c_str() + f->readPos, n );
	f->line[n] = '\0';
	f->readPos = end + 1;
	// Orbiter's oapiReadScenario_nextline skips leading spaces and tabs (and CR of CRLF): subsystem OnReadState keyword loops
	// rely on line[0] being the first keyword character. Without this, indented lines of real .scn files never matched keywords.
	size_t first = 0;
	while (( f->line[first] == ' ' ) || ( f->line[first] == '\t' )) first++;
	if ( first > 0 ) memmove( f->line, f->line + first, n - first + 1 );
	line = f->line;
	return true;
}

void WriteScenario_state( FILEHANDLE scn, char* tag, const AnimState& s )
{
	char buf[64];
	// Orbiter's scenario format stores CLOSED as 0 and OPEN as 1, whereas
	// the SDK AnimState::Action enum starts with STOPPED at zero.
	snprintf( buf, sizeof( buf ), "%d %.4f", static_cast<int>(s.action) - 1, s.pos );
	oapiWriteScenario_string( scn, tag, buf );
}

void sscan_state( char* str, AnimState& s )
{
	int a = 0;
	double p = 0.0;
	if (sscanf( str, "%d %lf", &a, &p ) == 2) s.Set( static_cast<AnimState::Action>(a + 1), p );
}


// ---- vessels and objects
const MESHHANDLE oapiLoadMeshGlobal( const char* )
{
	static int mesh;
	return &mesh;
}

int oapiEditMeshGroup( DEVMESHHANDLE, DWORD, GROUPEDITSPEC* )
{
	return 0;
}

VESSEL* oapiGetVesselInterface( OBJHANDLE h )
{
	return fake::Vd( h )->iface;
}

DWORD oapiGetVesselCount( void )
{
	return (DWORD)fake::g_vessels.size();
}

OBJHANDLE oapiGetVesselByIndex( int i )
{
	if ((i < 0) || (i >= (int)fake::g_vessels.size())) return NULL;
	auto it = fake::g_vessels.begin();
	std::advance( it, i );
	return it->second.get();
}

OBJHANDLE oapiGetVesselByName( char* name )
{
	for (auto& v : fake::g_vessels) if (v.second->name == name) return v.second.get();
	return NULL;
}

OBJHANDLE oapiCreateVesselEx( const char* name, const char* classname, const void* status )
{
	fake::g_created.emplace_back( new fake::VesselData() );
	fake::g_created.back()->name = name;
	fake::g_createdInfo.push_back( {name, classname, *static_cast<const VESSELSTATUS2*>(status)} );
	if (rmsjettison::spawning && !_stricmp( classname, "SSV_RMS_Jettisoned" )) fake::g_rmsCreated.push_back( *rmsjettison::spawning );
	return fake::g_created.back().get();
}

double oapiGetSize( OBJHANDLE h )
{
	if ((h != NULL) && (fake::Vd( h )->name == "Earth")) return 6.37101e6;// [m] the radius of the Earth of Orbiter
	return 20.0;// (a vessel)
}

void oapiGetPlanetAtmParams( OBJHANDLE planet, double radius, ATMPARAM* air )
{
	const double altitude = (std::max)( 0.0, radius - oapiGetSize( planet ) );
	air->T = (std::max)( 200.0, 288.15 - 0.0065 * altitude );
	air->rho = 1.225 * exp( -altitude / 7800.0 );
	air->p = air->rho * 287.05 * air->T;
}

double oapiGetPlanetPeriod( OBJHANDLE )
{
	return 86164.0905;// [s] sidereal rotation period of the Earth
}

void oapiGetGlobalPos( OBJHANDLE h, VECTOR3* pos )
{
	*pos = fake::Vd( h )->gpos;
}

void oapiGetRotationMatrix( OBJHANDLE h, MATRIX3* rot )
{
	*rot = fake::Vd( h )->grot;
}

void oapiGetPlanetObliquityMatrix( OBJHANDLE, MATRIX3* rot )
{
	*rot = _M( 1, 0, 0, 0, 1, 0, 0, 0, 1 );
}

void oapiGlobalToLocal( OBJHANDLE h, const VECTOR3* glob, VECTOR3* loc )
{
	*loc = tmul( fake::Vd( h )->grot, *glob - fake::Vd( h )->gpos );
}


// ---- VESSEL
const OBJHANDLE VESSEL::GetHandle( void ) const
{
	return fake::Handle( this );
}

char* VESSEL::GetName( void ) const
{
	return const_cast<char*>(fake::Data( this ).name.c_str());
}

double VESSEL::GetMass( void ) const
{
	return fake::Data( this ).mass;
}

void VESSEL::GetPMI( VECTOR3& pmi ) const
{
	pmi = fake::Data( this ).pmi;
}

DWORD VESSEL::GetFlightStatus( void ) const
{
	return fake::Data( this ).flightStatus;
}

bool VESSEL::GroundContact( void ) const
{
	return fake::Data( this ).groundContact;
}

void VESSEL::GetStatusEx( void* status ) const
{
	auto* vs = static_cast<VESSELSTATUS2*>(status);
	const auto& data = fake::Data( this );
	vs->rpos = data.gpos;
	vs->rvel = data.gvel;
	vs->vrot = data.angularVel;
	vs->status = data.flightStatus;
}

void VESSEL::GetGlobalPos( VECTOR3& pos ) const
{
	pos = fake::Data( this ).gpos;
}

void VESSEL::GetRelativePos( OBJHANDLE ref, VECTOR3& pos ) const
{
	pos = fake::Data( this ).gpos - fake::Vd( ref )->gpos;
}

void VESSEL::GetRelativeVel( OBJHANDLE ref, VECTOR3& vel ) const
{
	vel = fake::Data( this ).gvel - fake::Vd( ref )->gvel;
}

void VESSEL::GetRotationMatrix( MATRIX3& rot ) const
{
	rot = fake::Data( this ).grot;
}

void VESSEL::Global2Local( const VECTOR3& glob, VECTOR3& loc ) const
{
	const fake::VesselData& d = fake::Data( this );
	loc = tmul( d.grot, glob - d.gpos );
}

void VESSEL::Local2Global( const VECTOR3& loc, VECTOR3& glob ) const
{
	const fake::VesselData& d = fake::Data( this );
	glob = mul( d.grot, loc ) + d.gpos;
}

void VESSEL::GlobalRot( const VECTOR3& glob, VECTOR3& loc ) const
{
	loc = tmul( fake::Data( this ).grot, glob );
}

void VESSEL::AddForce( const VECTOR3& F, const VECTOR3& r ) const
{
	fake::Data( this ).forces.push_back( {F, r} );
}


// ---- meshes and animations (nothing is drawn: the indices and the states are kept)
UINT VESSEL::AddMesh( MESHHANDLE, const VECTOR3* ) const
{
	return fake::Data( this ).meshCount++;
}

void VESSEL::SetMeshVisibilityMode( UINT, WORD ) const
{
}

DEVMESHHANDLE VESSEL::GetDevMesh( VISHANDLE, UINT ) const
{
	return NULL;
}

UINT VESSEL::CreateAnimation( double initial_state ) const
{
	fake::VesselData& d = fake::Data( this );
	d.animations.push_back( initial_state );
	return (UINT)(d.animations.size() - 1);
}

ANIMATIONCOMPONENT_HANDLE VESSEL::AddAnimationComponent( UINT, double, double, MGROUP_TRANSFORM*, ANIMATIONCOMPONENT_HANDLE ) const
{
	static int component;
	return &component;
}

bool VESSEL::SetAnimation( UINT anim, double state ) const
{
	fake::VesselData& d = fake::Data( this );
	if (anim >= d.animations.size()) return false;
	d.animations[anim] = state;
	return true;
}


// ---- attachments
ATTACHMENTHANDLE VESSEL::CreateAttachment( bool toparent, const VECTOR3& pos, const VECTOR3& dir, const VECTOR3& rot, const char* id, bool ) const
{
	fake::VesselData& d = fake::Data( this );
	d.attachments.emplace_back( new fake::Attachment() );
	fake::Attachment& a = *d.attachments.back();
	a.toparent = toparent;
	a.pos = pos;
	a.dir = dir;
	a.rot = rot;
	a.id = id;
	return &a;
}

void VESSEL::SetAttachmentParams( ATTACHMENTHANDLE ah, const VECTOR3& pos, const VECTOR3& dir, const VECTOR3& rot ) const
{
	fake::Attachment* a = static_cast<fake::Attachment*>(ah);
	a->pos = pos;
	a->dir = dir;
	a->rot = rot;
}

void VESSEL::GetAttachmentParams( ATTACHMENTHANDLE ah, VECTOR3& pos, VECTOR3& dir, VECTOR3& rot ) const
{
	const fake::Attachment* a = static_cast<fake::Attachment*>(ah);
	pos = a->pos;
	dir = a->dir;
	rot = a->rot;
}

const char* VESSEL::GetAttachmentId( ATTACHMENTHANDLE ah ) const
{
	return static_cast<fake::Attachment*>(ah)->id.c_str();
}

OBJHANDLE VESSEL::GetAttachmentStatus( ATTACHMENTHANDLE ah ) const
{
	return static_cast<fake::Attachment*>(ah)->attached;
}

DWORD VESSEL::AttachmentCount( bool toparent ) const
{
	DWORD n = 0;
	for (auto& a : fake::Data( this ).attachments) if (a->toparent == toparent) n++;
	return n;
}

ATTACHMENTHANDLE VESSEL::GetAttachmentHandle( bool toparent, DWORD i ) const
{
	for (auto& a : fake::Data( this ).attachments)
	{
		if (a->toparent != toparent) continue;
		if (i == 0) return a.get();
		i--;
	}
	return NULL;
}

DWORD VESSEL::GetAttachmentIndex( ATTACHMENTHANDLE ah ) const
{
	DWORD i = 0;
	for (auto& a : fake::Data( this ).attachments)
	{
		if (a.get() == ah) return i;
		if (a->toparent == static_cast<fake::Attachment*>(ah)->toparent) i++;
	}
	return 0;
}

bool VESSEL::AttachChild( OBJHANDLE child, ATTACHMENTHANDLE attachment, ATTACHMENTHANDLE child_attachment ) const
{
	fake::Attachment* a = static_cast<fake::Attachment*>(attachment);
	fake::Attachment* c = static_cast<fake::Attachment*>(child_attachment);
	if ((a->attached != NULL) || (c->attached != NULL)) return false;
	a->attached = child;
	a->other = c;
	c->attached = fake::Handle( this );
	c->other = a;
	return true;
}

bool VESSEL::DetachChild( ATTACHMENTHANDLE attachment, double ) const
{
	fake::Attachment* a = static_cast<fake::Attachment*>(attachment);
	if (a->attached == NULL) return false;
	fake::Attachment* c = static_cast<fake::Attachment*>(a->other);
	if (c != NULL)
	{
		c->attached = NULL;
		c->other = NULL;
	}
	a->attached = NULL;
	a->other = NULL;
	return true;
}


// ---- the base classes of the vessel (the constructors that Orbiter implements)
VESSEL::VESSEL( OBJHANDLE, int )
{
}

VESSEL2::VESSEL2( OBJHANDLE hVessel, int fmodel )
	: VESSEL( hVessel, fmodel )
{
}

VESSEL3::VESSEL3( OBJHANDLE hVessel, int fmodel )
	: VESSEL2( hVessel, fmodel )
{
}

VESSEL4::VESSEL4( OBJHANDLE hVessel, int fmodel )
	: VESSEL3( hVessel, fmodel )
{
}

// the class is exported by the SDK headers (OAPI_IMPLEMENTATION), so every object file asks for its constructor, although nothing uses it
MFD::MFD( DWORD, DWORD, VESSEL* )
{
}


// ---- lights (the light is kept as a block of memory that the fake never reads: the calls only count)
LightEmitter* VESSEL::AddSpotLight( const VECTOR3&, const VECTOR3&, double, double, double, double, double, double, COLOUR4, COLOUR4, COLOUR4 ) const
{
	static std::vector<std::unique_ptr<char[]>> lights;
	lights.emplace_back( new char[sizeof( SpotLight )]() );
	return reinterpret_cast<LightEmitter*>(lights.back().get());
}

bool VESSEL::DelLightEmitter( LightEmitter* ) const
{
	return true;
}

void LightEmitter::Activate( bool )
{
}

void LightEmitter::SetIntensity( double )
{
}

void LightEmitter::SetPosition( const VECTOR3& )
{
}

void LightEmitter::SetDirection( const VECTOR3& )
{
}

LightEmitter* VESSEL::AddPointLight( const VECTOR3&, double, double, double, double, COLOUR4, COLOUR4, COLOUR4 ) const
{
	static std::vector<std::unique_ptr<char[]>> lights;
	lights.emplace_back( new char[sizeof( PointLight )]() );
	return reinterpret_cast<LightEmitter*>(lights.back().get());
}


// ---- the state of the world, the particles and the objects (nothing is drawn: the calls only answer)
double VESSEL::GetAtmPressure( void ) const
{
	return fake::Data( this ).atmPressure;
}

double VESSEL::GetDynPressure( void ) const
{
	return fake::Data( this ).dynPressure;
}

double VESSEL::GetAltitude( void ) const
{
	return fake::Data( this ).altitude;
}

double VESSEL::GetThrusterGroupLevel( THGROUP_TYPE ) const
{
	return fake::Data( this ).thrusterGroupLevel;
}

const OBJHANDLE VESSEL::GetSurfaceRef( void ) const
{
	return oapiGetObjectByName( const_cast<char*>("Earth") );
}

PSTREAM_HANDLE VESSEL::AddParticleStream( PARTICLESTREAMSPEC*, const VECTOR3&, const VECTOR3&, double* ) const
{
	static int stream;
	return &stream;
}

SURFHANDLE oapiRegisterParticleTexture( char* )
{
	static int texture;
	return &texture;
}

OBJHANDLE oapiGetObjectByIndex( int )
{
	return NULL;
}

// ---- thrusters (the stand has none: the vessel creates them, with the engines)
DWORD VESSEL::GetThrusterCount( void ) const { return 0; }
THRUSTER_HANDLE VESSEL::GetThrusterHandleByIndex( DWORD ) const { return NULL; }
double VESSEL::GetThrusterIsp( THRUSTER_HANDLE ) const { return 0.0; }
double VESSEL::GetThrusterLevel( THRUSTER_HANDLE ) const { return 0.0; }
double VESSEL::GetThrusterMax( THRUSTER_HANDLE ) const { return 0.0; }
void VESSEL::GetThrusterDir( THRUSTER_HANDLE, VECTOR3& dir ) const { dir = _V( 0.0, 0.0, 1.0 ); }
void VESSEL::GetThrusterRef( THRUSTER_HANDLE, VECTOR3& ref ) const { ref = _V( 0.0, 0.0, 0.0 ); }

// ---- the state of the flight of the vessel (a vessel at rest in orbit: the tests set what they need in VesselData)
bool VESSEL::GetAirspeedVector( REFFRAME, VECTOR3& v ) const
{
	v = _V( 0.0, 0.0, fake::Data( this ).airspeed );
	return true;
}

bool VESSEL::GetGroundspeedVector( REFFRAME, VECTOR3& v ) const
{
	v = _V( 0.0, 0.0, fake::Data( this ).groundspeed );
	return true;
}

bool VESSEL::GetDragVector( VECTOR3& v ) const { v = fake::Data( this ).drag; return true; }
bool VESSEL::GetForceVector( VECTOR3& v ) const { v = fake::Data( this ).force; return true; }
bool VESSEL::GetLiftVector( VECTOR3& v ) const { v = fake::Data( this ).lift; return true; }
bool VESSEL::GetThrustVector( VECTOR3& v ) const
{
	// The real Orbiter API returns the current engine thrust in vessel coordinates; OMS guidance integrates it into VS/VGO.
	constexpr double OMS_THRUST_N = 26689.0;
	double thrust = 0.0;
	for (const auto& e : fake::Outputs().omsThrust) thrust += e.second * OMS_THRUST_N;
	const auto& d = fake::Data( this );
	if (fake::Outputs().ascentThrustN >= 0.0) thrust += fake::Outputs().ascentThrustN;
	v = _V( 0.0, 0.0, thrust );
	if (d.etSepPostMass > 0.0) v = v + d.rcsThrust;
	return true;
}
bool VESSEL::GetWeightVector( VECTOR3& v ) const { v = _V( 0.0, -fake::Data( this ).mass * 9.80665, 0.0 ); return true; }
bool VESSEL::NonsphericalGravityEnabled( void ) const { return false; }
bool VESSEL::Playback( void ) const { return false; }

double VESSEL::GetAltitude( AltitudeMode mode, int* )
{
	const auto& d = fake::Data( this );
	if (mode == ALTMODE_GROUND && d.groundAltitude > -1.0e99) return d.groundAltitude;
	return d.altitude;
}

double VESSEL::GetBank( void ) const { return fake::Data( this ).bank; }
double VESSEL::GetYaw( void ) const { return fake::Data( this ).yaw; }
double VESSEL::GetSlipAngle( void ) const { return fake::Data( this ).slipAngle; }
double VESSEL::GetMachNumber( void ) const { return fake::Data( this ).mach; }

OBJHANDLE VESSEL::GetEquPos( double& lng, double& lat, double& rad ) const
{
	const VECTOR3 p = fake::Data( this ).gpos;
	rad = length( p );
	if (rad > 1.0e5)
	{
		lat = asin( (std::min)( 1.0, (std::max)( -1.0, p.y / rad ) ) );// global Y is the polar axis
		lng = atan2( p.z, p.x );
	}
	else lng = lat = rad = 0.0;
	return GetSurfaceRef();
}

const OBJHANDLE VESSEL::GetGravityRef( void ) const
{
	return oapiGetObjectByName( const_cast<char*>("Earth") );
}

void VESSEL::DefSetStateEx( const void* ) const
{
}

void VESSEL::GetAngularVel( VECTOR3& w ) const
{
	w = fake::Data( this ).angularVel;
}

void VESSEL::SetAngularVel( const VECTOR3& w ) const
{
	fake::Data( this ).angularVel = w;
}

void VESSEL::GetCameraOffset( VECTOR3& ofs ) const
{
	ofs = _V( 0.0, 0.0, 0.0 );
}

void VESSEL::HorizonRot( const VECTOR3& local, VECTOR3& horizon ) const
{
	horizon = local;// the horizon frame is the local frame (no planet)
}

double oapiGetMass( OBJHANDLE h )
{
	return fake::Vd( h )->mass;
}

double oapiGetSimMJD( void )
{
	return fake::epochMjd + (fake::g_simt / 86400.0);
}

double oapiGetSysMJD( void )
{
	return oapiGetSimMJD();
}

double oapiSurfaceElevation( OBJHANDLE, double, double )
{
	return 0.0;
}

BOOL oapiGetHeading( OBJHANDLE h, double* heading )
{
	*heading = fake::Vd( h )->yaw;
	return TRUE;
}

OBJHANDLE oapiGetObjectByName( char* name )
{
	for (auto& b : fake::g_bodies) if (b->name == name) return b.get();
	return oapiGetVesselByName( name );
}

void oapiEquToLocal( OBJHANDLE, double lng, double lat, double rad, VECTOR3* loc )
{
	// the frame of the planet of Orbiter: the pole on the y axis, the longitude 0 on the x axis and east towards z
	*loc = _V( rad * cos( lat ) * cos( lng ), rad * sin( lat ), rad * cos( lat ) * sin( lng ) );
}

void oapiWriteScenario_vec( FILEHANDLE scn, char* item, const VECTOR3& v )
{
	char buf[128];
	snprintf( buf, sizeof( buf ), "%.9g %.9g %.9g", v.x, v.y, v.z );
	oapiWriteScenario_string( scn, item, buf );
}

bool oapiSetHUDMode( int )
{
	return true;
}

void oapiSetHUDIntensity( double )
{
}

oapi::Font* oapiCreateFont( int, bool, const char*, FontStyle, int )
{
	return NULL;// no fonts: the code that draws is not run
}

void oapiReleaseFont( oapi::Font* )
{
}

void MFD::InvalidateDisplay( void )
{
}


// ---- docking ports (the vessels dock when a test calls Dock; nothing brings them together by itself)
DOCKHANDLE VESSEL::CreateDock( const VECTOR3& pos, const VECTOR3& dir, const VECTOR3& rot ) const
{
	fake::VesselData& d = fake::Data( this );
	d.docks.emplace_back( new fake::Dock() );
	fake::Dock& p = *d.docks.back();
	p.owner = fake::Handle( this );
	p.pos = pos;
	p.dir = dir;
	p.rot = rot;
	return &p;
}

void VESSEL::MoveDock( DOCKHANDLE hDock, const VECTOR3& pos, const VECTOR3& dir, const VECTOR3& rot )
{
	fake::Dock* p = static_cast<fake::Dock*>(hDock);
	p->pos = pos;
	p->dir = dir;
	p->rot = rot;
}

void VESSEL::GetDockParams( DOCKHANDLE hDock, VECTOR3& pos, VECTOR3& dir, VECTOR3& rot ) const
{
	const fake::Dock* p = static_cast<fake::Dock*>(hDock);
	pos = p->pos;
	dir = p->dir;
	rot = p->rot;
}

OBJHANDLE VESSEL::GetDockStatus( DOCKHANDLE hDock ) const
{
	return static_cast<fake::Dock*>(hDock)->docked;
}

int VESSEL::GetDockIndex( DOCKHANDLE hDock ) const
{
	const fake::VesselData& d = fake::Data( this );
	for (size_t i = 0; i < d.docks.size(); i++) if (d.docks[i].get() == hDock) return (int)i;
	return -1;
}

DOCKHANDLE VESSEL::GetProxyDock( DOCKHANDLE ) const
{
	return NULL;// no vessel is near
}

bool VESSEL::GetTargetDockAlignment( DOCKHANDLE, DOCKHANDLE, VECTOR3*, VECTOR3*, VECTOR3*, VECTOR3* ) const
{
	return false;
}

int VESSEL::Dock( OBJHANDLE target, UINT n, UINT tgtn, UINT ) const
{
	fake::VesselData& me = fake::Data( this );
	fake::VesselData* tgt = static_cast<fake::VesselData*>(target);
	if ((n >= me.docks.size()) || (tgtn >= tgt->docks.size())) return 1;// no such port
	fake::Dock& a = *me.docks[n];
	fake::Dock& b = *tgt->docks[tgtn];
	if (a.docked != NULL) return 4;// the port is in use
	if (b.docked != NULL) return 2;
	a.docked = target;
	a.other = &b;
	b.docked = fake::Handle( this );
	b.other = &a;
	return 0;
}

bool VESSEL::Undock( UINT n, const OBJHANDLE ) const
{
	fake::VesselData& me = fake::Data( this );
	if (n >= me.docks.size()) return false;
	fake::Dock& a = *me.docks[n];
	if (a.docked == NULL) return false;
	if (a.other != NULL)
	{
		a.other->docked = NULL;
		a.other->other = NULL;
	}
	a.docked = NULL;
	a.other = NULL;
	return true;
}

OBJHANDLE oapiGetDockOwner( DOCKHANDLE hDock )
{
	return static_cast<fake::Dock*>(hDock)->owner;
}

void oapiSetAutoCapture( DOCKHANDLE, bool )
{
}

void oapiGetObjectName( OBJHANDLE h, char* name, int n )
{
	strncpy_s( name, n, fake::Vd( h )->name.c_str(), _TRUNCATE );
}

int oapiGetMeshGroup( DEVMESHHANDLE, DWORD, GROUPREQUESTSPEC* )
{
	return 1;// no such mesh group in the stand
}

void VESSEL::RegisterAnimation( void ) const
{
}

double VESSEL::GetAirspeed( void ) const
{
	return fake::Data( this ).airspeed;
}

double VESSEL::GetGroundspeed( void ) const
{
	return fake::Data( this ).groundspeed;
}

double VESSEL::GetAOA( void ) const
{
	return fake::Data( this ).aoa;
}

double VESSEL::GetPitch( void ) const
{
	return fake::Data( this ).pitch;
}

double VESSEL::GetWheelbrakeLevel( int which ) const
{
	return fake::Data( this ).wheelbrake[which];
}

void VESSEL::SetWheelbrakeLevel( double level, int which, bool ) const
{
	fake::VesselData& d = fake::Data( this );
	// 0 = both wheels, 1 = left, 2 = right (as Orbiter): "both" sets the two
	if (which == 0) d.wheelbrake[1] = d.wheelbrake[2] = level;
	else d.wheelbrake[which] = level;
	d.wheelbrake[0] = (d.wheelbrake[1] > d.wheelbrake[2]) ? d.wheelbrake[1] : d.wheelbrake[2];
}

void VESSEL::SetMaxWheelbrakeForce( double force ) const
{
	fake::Data( this ).maxWheelbrakeForce = force;
}

void VESSEL::CreateVariableDragElement( const double* drag, double factor, const VECTOR3& ref ) const
{
	fake::Data( this ).dragElements.push_back( {drag, factor, ref} );
}

void VESSEL::Local2Rel( const VECTOR3& local, VECTOR3& rel ) const
{
	// position relative to the reference body (the stand has it at the origin of the global frame)
	Local2Global( local, rel );
}

UINT VESSEL::AddMesh( const char*, const VECTOR3* ) const
{
	return fake::Data( this ).meshCount++;
}
