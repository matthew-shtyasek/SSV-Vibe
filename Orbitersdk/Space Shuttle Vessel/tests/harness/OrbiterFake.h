// The stand of the subsystems without Orbiter: a fake of the part of the Orbiter API that the subsystems (RMS, ...) call, with a world that the tests can look at.
// The real sources of the subsystems are compiled in the stand; only the functions of Orbiter (VESSEL::..., oapi...) and of the class Atlantis are replaced
// (OrbiterFake.cpp). The functions that a subsystem calls and that the fake does not have are not linked: tests\run_tests.ps1 -Suite harness stops the build and lists them.
#pragma once
#include <OrbiterAPI.h>
#include <VesselAPI.h>
#include <map>
#include <memory>
#include <string>
#include <vector>

class MPM_Base;
class Atlantis;
namespace flightlog { class Writer; }
class AtlantisSubsystemDirector;
class APU;
class RCSFeed;
class RMS;
class CabinLighting;
namespace eps { class PRSD; class PowerSystem; }
namespace dps { class IDP; class MasterTimingUnit; }
namespace mission { class Mission; }
namespace rcsjets { struct Valve; }

class ActiveLatchGroup;

namespace fake
{
	/** The major mode that the fake vessel reports (a test sets it; 201 is the orbit). */
	void SetMajorMode( unsigned int mm );
	/** The flight of the fake vessel has the glass cockpit (MEDS) or the old display units (the default). */
	void SetGlassCockpit( bool on );
	bool GlassCockpit( void );
	unsigned int MajorMode( void );

	/** The run of the logs of the tests (the folder SSV_FlightLogs\<this>). */
	inline constexpr uint64_t TEST_RUN_ID = 0xABC00000DEFULL;

	/** An attachment point of a vessel (the other end is `attached`). */
	struct Attachment
	{
		bool toparent = false;
		VECTOR3 pos = {0, 0, 0}, dir = {0, 0, 1}, rot = {0, 1, 0};
		std::string id;
		OBJHANDLE attached = NULL;// the vessel at the other end
		ATTACHMENTHANDLE other = NULL;// the attachment of that vessel
	};

	/** A docking port of a vessel. */
	struct Dock
	{
		OBJHANDLE owner = NULL;
		VECTOR3 pos = {0, 0, 0}, dir = {0, 0, 1}, rot = {0, 1, 0};
		OBJHANDLE docked = NULL;// the vessel at the other end
		Dock* other = NULL;
	};

	struct Force
	{
		VECTOR3 force, pos;
	};

	/** What the fake keeps of a vessel. */
	struct VesselData
	{
		VESSEL* iface = NULL;
		std::string name;
		double mass = 1.0e5;// [kg]
		VECTOR3 pmi = {87.0, 90.0, 11.0};// [m^2] principal moments of inertia per unit mass (Orbiter's GetPMI): 8.7e6, 9.0e6 and 1.1e6 kg m^2 of an orbiter with the bay empty (RCSJets.h) over 1e5 kg
		VECTOR3 gpos = {0, 0, 0};// [m] position in the global frame
		VECTOR3 gvel = {0, 0, 0};// [m/s] velocity relative to the reference body (GetRelativeVel)
		MATRIX3 grot = {1, 0, 0, 0, 1, 0, 0, 0, 1};// local to global
		unsigned long flightStatus = 0;
		bool groundContact = false;
		std::vector<std::unique_ptr<Attachment>> attachments;
		std::vector<std::unique_ptr<Dock>> docks;
		std::vector<double> animations;// the state of each animation
		unsigned meshCount = 0;
		std::vector<Force> forces;// the forces applied by AddForce since ClearForces
		double atmPressure = 0.0;// [Pa] what GetAtmPressure returns
		double dynPressure = 0.0;// [Pa] what GetDynPressure returns
		double altitude = 0.0;// [m] what GetAltitude returns (atmosphere/reference-body altitude)
		double groundAltitude = -1.0e100;// [m] optional ALTMODE_GROUND terrain AGL; sentinel preserves legacy single-altitude tests
		double thrusterGroupLevel = 0.0;// what GetThrusterGroupLevel returns for any group
		double airspeed = 0.0, groundspeed = 0.0;// [m/s] what GetAirspeed and GetGroundspeed return
		double aoa = 0.0, pitch = 0.0;// [rad] what GetAOA and GetPitch return
		double bank = 0.0, yaw = 0.0, slipAngle = 0.0;// [rad]
		double mach = 0.0;
		VECTOR3 lift = {0, 0, 0}, drag = {0, 0, 0}, force = {0, 0, 0};// [N] what GetLiftVector, GetDragVector and GetForceVector return (the aerodynamic forces of the entry)
		VECTOR3 angularVel = {0, 0, 0};// [rad/s]
		VECTOR3 rcsThrust = {0, 0, 0};
		VECTOR3 rcsCG = {0, 0, 0};
		bool rcsUseCG = false;
		uint64_t rcsExcluded = 0;
		const rcsjets::Valve* etSepValves = nullptr;
		double etSepThrustStart = -1.0;
		double etSepReleaseTime = -1.0;
		double etSepPostMass = 0.0;// opt-in configuration transition for the separation rig
		VECTOR3 etSepPostPMI = {0, 0, 0};
		VECTOR3 etSepPostCG = {0, 0, 0};
		double etSepIntegratedDV = 0.0;
		double wheelbrake[3] = {0.0, 0.0, 0.0};// what SetWheelbrakeLevel set (both, left, right: index 0, 1, 2 for the arguments 0, 1, 2)
		double maxWheelbrakeForce = 0.0;// [N] what SetMaxWheelbrakeForce set
		/** The drag elements that the code made (CreateVariableDragElement): the area is read from the variable of the code every time. */
		struct DragElement
		{
			const double* area;
			double radius;
			VECTOR3 pos;
		};
		std::vector<DragElement> dragElements;
	};

	/** A scenario file in memory: the writes append to the text; the reads go through the lines. */
	struct File
	{
		std::string text;
		size_t readPos = 0;
		char line[1024];
	};

	/** The MPMs that Atlantis::GetPortMPM and GetStarboardMPM return. */
	void SetMPMs( MPM_Base* port, MPM_Base* starboard );

	/** Active latch groups of the current fixture for Atlantis::GetPayloadLatchMotors. */
	void ClearActiveLatchGroups( void );
	void AddActiveLatchGroup( ActiveLatchGroup* group );

	/** The systems of the vessel that the stand has (the pointers that the real Atlantis keeps); NULL = not there. */
	struct Wiring
	{
		AtlantisSubsystemDirector* director = NULL;
		APU* apu[3] = {NULL, NULL, NULL};
		RCSFeed* rcsFeed = NULL;
		eps::PRSD* prsd = NULL;
		CabinLighting* cabinLighting = NULL;
		eps::PowerSystem* power = NULL;
		dps::IDP* idp[4] = {NULL, NULL, NULL, NULL};// the display processors (real ones, AddDps)
		bool dummyIdp = false;// the display processors that are NULL are blocks of memory that only answer the questions of the airframe (they have no state)
		dps::MasterTimingUnit* mtu = NULL;
		RMS* rms = NULL;// the arm (the GPC software finds it through the vessel)
		mission::Mission* mission = NULL;
	};
	void Wire( Atlantis* sts, const Wiring& wiring );
	/** Frees what Wire made (the blocks of the display processors). */
	void Unwire( Atlantis* sts );

	/** The flight states of the vessel (the enum of Atlantis.h): the states before STATE_ORBITER load the arm with the gravity. */
	constexpr int STATE_PRELAUNCH = 0;
	constexpr int STATE_ORBITER = 3;
	void SetFlightState( Atlantis* sts, int state );

	/** The folder of the repository: the folders of data (Config, Missions, Scenarios) are visible to the code from the working folder of the stand. Set before the first Reset. */
	void SetRepositoryRoot( const char* root );

	/** Clears the world: log, time acceleration, vessels. */
	void Reset( void );

	/** Registers a vessel (created by the test) in the world; returns its data. The handle of the vessel is `Handle( v )`. */
	VesselData& Add( VESSEL* v, const char* name );
	VesselData& Data( const VESSEL* v );
	OBJHANDLE Handle( const VESSEL* v );

	/** The lines that the code wrote to Orbiter.log since Reset. */
	const std::vector<std::string>& Log( void );
	bool LogContains( const char* text );

	/** The simulation time and the step that oapiGetSimTime and oapiGetSysStep return (the fixture sets them in every step). */
	void SetTime( double simt, double dt );
	void SetEarthEpoch( double mjd );

	/** Time acceleration that the code reads (oapiGetTimeAcceleration) and the last one that it set. */
	void SetTimeAcceleration( double a );
	/** True if the code asked to change the time acceleration since Reset. */
	bool TimeAccelerationChanged( void );

	/** The lines of a flight log of the code (kind: "eps", "hyd", "rot"; the lines that start with '#' are the description and are left out). The writer is closed first (it
	 *  writes to the disk in a thread), so these are all the lines written until now. */
	std::vector<std::string> FlightLogLines( const char* kind );

	/** The writer of a flight log (opens the file in the folder SSV_FlightLogs of a folder of the stand that Reset empties). */
	flightlog::Writer& LogWriter( const char* kind );

	/** What the vessel did that the tests look at: the feed of the jets of the RCS (SetRCSJetFeed), the lighting that the cabin sets (SetPanelLighting, SetCabinBrightness). */
	struct VesselOutputs
	{
		std::map<int, int> jetFeed;// jet -> source
		std::map<int, double> panelLighting;// channel -> scale
		double cabinScale = -1.0, middeckScale = -1.0;
		/** The hand controllers: what the cabin gives the vessel (INPUT, set by the tests): RHC[id][pitch, roll, yaw] in degrees of deflection (full deflection is about 19.5) (id 1 left, 2 right, 3 aft), THC[id][x, y, z] in -1, 0, 1. */
		double rhc[4][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
		short thc[4][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
		bool entryJets = false;// SetEntryJets (the RCS jets of the entry: JetSelectionLogic)
		std::map<int, std::pair<bool, bool>> rotationJets;// axis -> the two directions (SetRotationJets)
		std::map<int, double> ssmeThrust;// engine (1-3) -> level (SetSSMEThrustLevel)
		std::map<int, double> omsThrust;// engine -> level (SetOMSThrustLevel)
		std::map<int, std::pair<double, double>> omsGimbal;// engine -> pitch, yaw (GimbalOMS)
		std::map<int, double> mpsDumpLevel;// (SetMPSDumpLevel)
		int srbIgnitions = 0, boosterSeparations = 0, tankSeparations = 0;
		double launchRecordedMjd = 0.0;// [MJD] of the time of liftoff recorded for the other add-ons (RecordLaunch)
		double rcsPropellantTotal = 1000.0;// [kg] what RCSPropellantTotal returns
		double rcsRailsUsed = 0.0;// sum of the two arguments of RCSRailsConsume
		int touchdownUpdates = 0;// calls of DefineTouchdownPoints (the gear and the body flap change the contact points)
		std::map<int, std::pair<double, double>> gimbal;// engine -> pitch, yaw [deg] (SetSSMEGimbalAngles)
		// Opt-in closed-loop ascent stand propulsion model [N]: when >= 0, CalcNetSSMEThrust and GetThrustVector report this thrust
		// so ascent guidance integrates the same thrust that the test's flight dynamics applies. Negative = legacy stand behaviour.
		double ascentThrustN = -1.0;
	};
	VesselOutputs& Outputs( void );

	/** The vessels created by the code (oapiCreateVesselEx): their name, class and status. */
	struct Created
	{
		std::string name, classname;
		VESSELSTATUS2 status = {};
	};
	const std::vector<Created>& CreatedVessels( void );
}
