// The fixture of the stand: a fake Atlantis with the director of subsystems, the subsystems under test and the scenario file in memory.
#pragma once
#include "OrbiterFake.h"
#include "../check.h"
#include "../../OV/Atlantis.h"
#include "../../OV/AtlantisSubsystemDirector.h"
#include "../../OV/APU.h"
#include "../../OV/ActiveLatchGroup.h"
#include "../../OV/AeroSurfaces.h"
#include "../../OV/AirDataProbes.h"
#include "../../OV/MPS_TVC.h"
#include "../../OV/Payload_MPM.h"
#include "../../OV/PayloadBay.h"
#include "../../OV/SPDS.h"
#include "../../OV/DragChute.h"
#include "../../OV/LandingGear.h"
#include "../../OV/CabinLighting.h"
#include "../../OV/RCSFeed.h"
#include "../../OV/PDRSProtocol.h"
#include "../../OV/RMS.h"
#include "../../OV/dps/IDP.h"
#include "../../OV/dps/MasterTimingUnit.h"
#include "../../OV/dps/SimpleGPCSystem.h"
#include "../../OV/dps/GPCHardware.h"
#include "../../OV/dps/SimpleShuttleBus.h"
#include "../../OV/mission/Mission.h"
#include "../../OV/WSB.h"
#include "../../OV/eps/PRSD.h"
#include "../../OV/eps/PowerSystem.h"
#include <DiscreteBundleManager.h>
#include <cstdlib>
#include <new>

namespace fake
{
	/**
	 * An Atlantis (without the systems that the subsystems under test do not use), its director of subsystems and the subsystems.
	 * Each test makes its own with `Shuttle shuttle;` (the world is cleared first).
	 */
	class Shuttle
	{
		public:
			Atlantis* sts;
			AtlantisSubsystemDirector* director;
			RMS* rms;// the port arm; NULL until AddRMS
			eps::PowerSystem* eps;// the electrical power system; NULL until AddEPS
			double simt;// [s]
			Wiring wiring;// the systems that the vessel knows (see AddSystems)
			std::vector<VESSEL4*> payloads;// the payloads of AddPayload
			pdrs::Logic* gpc = NULL;// the software of the GPC for the arm (AddGpcSoftware)
			double gpcTime = 0.0;// [s] since the last cycle of the software

			Shuttle()
			{
				SetRepositoryRoot( g_root );
				Reset();
				// zeroed memory for the constructor: the fake constructor of Atlantis does not set the members that the subsystems under test do not read
				void* mem = calloc( 1, sizeof( Atlantis ) );
				sts = new (mem) Atlantis( NULL, 1 );
				Add( sts, "Atlantis" );
				SetFlightState( sts, STATE_ORBITER );
				director = new AtlantisSubsystemDirector( sts );
				memset( &missionPayloads, 0, sizeof( missionPayloads ) );
				memset( &plbCameras, 0, sizeof( plbCameras ) );
				wiring.director = director;
				Wire( sts, wiring );
				rms = NULL;
				eps = NULL;
				simt = 0.0;
			}

			~Shuttle()
			{
				fake::ClearActiveLatchGroups();
				if (rms != NULL) rms->SetGpcLogic( NULL );
				delete gpc;
				delete director;// deletes the subsystems
				delete bus;
				delete missionData;
				for (VESSEL4* p : payloads)
				{
					p->~VESSEL4();
					free( p );
				}
				Unwire( sts );
				sts->~Atlantis();
				free( sts );
			}

			/** Adds the video control unit that the arm connects its cameras to, then the port arm. */
			RMS* AddRMS( void );

			/**
			 * A payload with a grapple fixture (attachment "GF") at the end effector of the arm: the position and the direction of the fixture are the ones of the end effector
			 * (opposite), so the arm can grapple it. The vessel is registered in the world of the stand. Step moves the payload with the arm while it is attached.
			 */
			VESSEL* AddPayload( const char* name, double mass );

			/**
			 * The software of the GPC for the arm (PDRS_SOP in the vessel): the logic of the computer supported modes, which Step runs every cycle (pdrs::RunCycle), as the
			 * software does. The stand has no GPC.
			 */
			pdrs::Logic* AddGpcSoftware( void );

			/**
			 * The rotation of the vessel under the commands of the DAP: every step the jets that the vessel would fire for the commands on the bundle THRUSTER_CMD
			 * (selected and weighed as Atlantis::UpdateRCSJets does, with the geometry of RCSJets.h and the inertia of an orbiter with the bay empty) change the angular
			 * velocity of the vessel and its attitude. Off by default.
			 */
			bool rcsDynamics = false;
			/**
			 * With rcsDynamics: every jet has the valve of the vessel (rcsjets::StepValve: the delays of the valve to open and to close, and the minimum on-time of a firing of 0.08 s), so the DAP
			 * sees the impulse of a firing that is longer than its step, as in the game. Off by default (the thrust of the commanded jets follows the command at once).
			 */
			bool rcsValves = false;
			rcsjets::Valve rcsValve[rcsjets::COUNT];
			unsigned int rcsFirings = 0;// firings of the valves (a new command of a jet), with rcsValves
			/** With rcsDynamics: the gravity gradient turns the vessel (the moment of the difference of the moments of inertia about the vertical, from the position of the vessel). Orbiter has it; off by default. */
			bool gravityGradient = false;
			double rcsPropellantKg = 0.0;// propellant that the open valves used (thrust over the exhaust velocity of the jet), with rcsValves; at the time acceleration of 1
			void StepRcsDynamics( double dt );

			/**
			 * The OMS engines push the vessel: every step the thrust that the vessel was told (SetOMSThrustLevel, 6000 lbf per engine) accelerates it along its axis z (the
			 * velocity relative to the Earth, VesselData::gvel). Off by default.
			 */
			bool omsDynamics = false;
			/**
			 * With omsDynamics: the gimbal of the engines (GimbalOMS, position relative to the center of gravity of the orbiter of the log of a flight) turns the vessel with the moment
			 * of the thrust about the c.g. Off by default.
			 */
			bool omsTorque = false;
			void StepOmsDynamics( double dt );

			/** Puts the attached payloads where the attachments are (Orbiter does it with the attachment; the payload follows the arm). */
			void FollowAttachments( void );
			eps::PowerSystem* AddEPS( void );

			/** Adds the three APUs (with the injector water), the three water spray boilers, the RCS feed, the PRSD (one set of tanks, no EDO) and the cabin lighting. The systems
			 *  that are added get found by the others as in the vessel (Atlantis::GetAPU, GetWSB, GetRCSFeed, GetPRSD, GetCabinLighting). */
			void AddSystems( void );

			/** Adds a payload MPM on the starboard side (the shoulder attachment, no pedestals). */
			Payload_MPM* AddPayloadMpm( void );

			/**
			 * Adds the data processing system as the vessel makes it: the master timing unit, the four display processors, the converters, the two GPCs (GNC and SM, with all their
			 * software) and the MDMs, and the data of the mission (the defaults, no file).
			 */
			void AddDps( void );

			/** Adds all the subsystems of the vessel, as Atlantis::CreateSubsystems does (the data of the mission are the defaults of mission::Mission). */
			void AddVessel( void );

			dps::SimpleShuttleBus* bus = NULL;// the bus of the units of the DPS (AddVessel)
			dps::SimpleGPCSystem* gncGpc = NULL;
			dps::SimpleGPCSystem* smGpc = NULL;
			dps::SimpleGPCSystem* bfsGpc = NULL;// BFS software instance on GPC 5 (AddVessel)
			mission::Mission* missionData = NULL;

			/** Adds the payload bay (doors, radiators, latches; no cameras, no liner, no Ku antenna). */
			PayloadBay* AddPayloadBay( void );

			/** Adds the group 0 of the active latches of the bay with one payload at the PLID 154 (longeron port 1) whose latch 1 of PL SEL 1 is installed (bundle PL_1_SEL_LATCH_1). */
			ActiveLatchGroup* AddActiveLatch( void );

			/** Adds the payload deployment system on the port side (one payload, PLID 154). */
			SPDS* AddSpds( void );

			/** Adds the aerosurfaces, the landing gear (with the four display processors that it asks), the doors and probes of the airframe, the SSME gimbal and the drag chute. */
			void AddAirframe( void );

			AeroSurfaces* aero = NULL;
			LandingGear* gear = NULL;
			DragChute* chute = NULL;
			AirDataProbes* probes = NULL;
			PayloadBay* bay = NULL;
			mission::PLB_Cameras plbCameras;// no cameras (the bay keeps a reference)
			Payload_MPM* plmpm = NULL;
			ActiveLatchGroup* latches = NULL;
			mission::MissionPayloads missionPayloads;// the payloads of the mission (the latches keep a reference)
			SPDS* spds = NULL;
			MPS_TVC* tvc = NULL;

			APU* apu( int i ) const { return wiring.apu[i - 1]; }
			RCSFeed* rcsFeed( void ) const { return wiring.rcsFeed; }
			eps::PRSD* prsd( void ) const { return wiring.prsd; }
			CabinLighting* cabinLighting( void ) const { return wiring.cabinLighting; }

			/** Realize of all the subsystems (the bundles are made and connected). The panel O6 of the computers is as in flight: the five GPCs powered, with the mode RUN (the switches of the scenarios). */
			void Realize( void )
			{
				director->RealizeAll();
				NominalPanels();
			}

			/** The switches that the scenarios of the game have: the five GPCs on, in RUN; the essential buses on their fuel cells (ESS BUS SOURCE FC 1, 2, 3). */
			void NominalPanels( void ) const;

			/** The positions of the switch MODE of a GPC (panel O6). */
			enum {GPC_MODE_HALT = 0, GPC_MODE_STBY = 1, GPC_MODE_RUN = 2};

			/** Sets the switches GPC POWER and GPC MODE (GPC_MODE_HALT, GPC_MODE_STBY, GPC_MODE_RUN) of a GPC 1 to 5 on the panel O6. */
			void GpcSwitches( int gpcNo, bool power, int mode ) const
			{
				char name[16];
				sprintf_s( name, sizeof( name ), "O6_GPC%d", gpcNo );
				Set( name, 0, power );
				Set( name, 4, mode == GPC_MODE_HALT );
				Set( name, 5, mode == GPC_MODE_RUN );
			}

			/** The hardware of the GPCs. */
			dps::GPCHardware* gpcHardware( void ) const { return dynamic_cast<dps::GPCHardware*>(director->GetSubsystemByName( "GPCHardware" )); }

			/** One step of the simulation. */
			void Step( double dt, StepProfiler* profile = nullptr )
			{
				SetTime( simt, dt );
				director->PreStep( simt, dt, 51544.0 + (simt / 86400.0), profile );
				simt += dt;
				director->PostStep( simt, dt, 51544.0 + (simt / 86400.0), profile );
				FollowAttachments();
				if (omsDynamics) StepOmsDynamics( dt );// before the attitude follows the rates (the rate of the step is the one after the torque)
				if (rcsDynamics) StepRcsDynamics( dt );
				if (gpc != NULL)
				{
					gpcTime += dt;
					if (gpcTime >= pdrs::GPC_CYCLE)
					{
						gpcTime = fmod( gpcTime, pdrs::GPC_CYCLE );
						pdrs::RunCycle( rms->GetMailbox(), *gpc );
					}
				}
			}

			/** Steps for `seconds` in steps of `dt`. */
			void Run( double seconds, double dt = 0.05 )
			{
				const double end = simt + seconds;
				while (simt < end - (dt * 0.5)) Step( dt );
			}

			/** Sets a line of a bundle of discretes (a switch, a signal): 5 V or 0 V. */
			void Set( const char* bundle, unsigned short line, bool on ) const { Bundle( bundle )->SetDiscrete( line, on ? 5.0f : 0.0f ); }

			/** The voltage of a line of a bundle of discretes. */
			float Get( const char* bundle, unsigned short line ) const { return Bundle( bundle )->GetVoltage( line ); }

			/** The line of a bundle of discretes (NULL if the bundle does not exist). */
			discsignals::DiscreteBundle* Bundle( const char* name ) const { return sts->BundleManager()->FindBundle( name ); }
	};
}
