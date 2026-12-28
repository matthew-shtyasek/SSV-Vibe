// The subsystems that the fixture Shuttle adds (Shuttle.h): the arm with the video control unit that it connects its cameras to, and the electrical power system.
#include "Shuttle.h"
#include "../../OV/RCSJets.h"
#include "../../OV/ParameterValues.h"
#include "../../OV/RCSMath.h"
#include "../../OV/APU.h"
#include "../../OV/dps/ADC.h"
#include "../../OV/dps/SimpleMDM_FA1.h"
#include "../../OV/dps/SimpleMDM_FA2.h"
#include "../../OV/dps/SimpleMDM_FA3.h"
#include "../../OV/dps/SimpleMDM_FA4.h"
#include "../../OV/dps/SimpleMDM_FF1.h"
#include "../../OV/dps/SimpleMDM_FF2.h"
#include "../../OV/dps/SimpleMDM_FF3.h"
#include "../../OV/dps/SimpleMDM_FF4.h"
#include "../../OV/dps/SimpleMDM_OA1.h"
#include "../../OV/dps/SimpleMDM_OA2.h"
#include "../../OV/dps/SimpleMDM_OA3.h"
#include "../../OV/dps/SimpleMDM_OF1.h"
#include "../../OV/dps/SimpleMDM_OF2.h"
#include "../../OV/dps/SimpleMDM_OF3.h"
#include "../../OV/dps/SimpleMDM_OF4.h"
#include "../../OV/dps/SimpleMDM_PF1.h"
#include "../../OV/dps/SimpleMDM_PF2.h"
#include "../../OV/ActiveLatchGroup.h"
#include "../../OV/AirDataProbes.h"
#include "../../OV/ETUmbilicalDoors.h"
#include "../../OV/MPS_TVC.h"
#include "../../OV/StarTrackerDoors.h"
#include "../../OV/VentDoors.h"
#include "../../OV/Payload_MPM.h"
#include "../../OV/PayloadBay.h"
#include "../../OV/SPDS.h"
#include "../../OV/CabinLighting.h"
#include "../../OV/RCSFeed.h"
#include "../../OV/VideoControlUnit.h"
#include "../../OV/WSB.h"
#include "../../OV/eps/PRSD.h"
#include "../../OV/mission/Mission.h"

namespace fake
{
	RMS* Shuttle::AddRMS( void )
	{
		if (director->GetSubsystemByName( "VideoControlUnit" ) == NULL) director->AddSubsystem( new VideoControlUnit( director ) );
		mission::MissionRMS cfg;
		cfg.SN = 0;
		cfg.Elbow = 0;
		cfg.Wrist = 0;
		cfg.ElbowIlluminator = false;
		cfg.WristIlluminator = false;
		rms = new RMS( director, "PORT_RMS", true, cfg );
		director->AddSubsystem( rms );
		rms->CreateAttachment();// (the vessel does it when its class is set up, before the subsystems are realized)
		SetMPMs( rms, plmpm );
		wiring.rms = rms;
		Wire( sts, wiring );
		return rms;
	}

	Payload_MPM* Shuttle::AddPayloadMpm( void )
	{
		mission::MissionPayloadMPM cfg;
		cfg.attachment = 0;
		cfg.Shoulder.IsUsed = cfg.Forward.IsUsed = cfg.Mid.IsUsed = cfg.Aft.IsUsed = false;
		cfg.Shoulder.MRL = cfg.Forward.MRL = cfg.Mid.MRL = cfg.Aft.MRL = 0;
		plmpm = new Payload_MPM( director, cfg, false );
		director->AddSubsystem( plmpm );
		plmpm->CreateAttachment();
		SetMPMs( rms, plmpm );
		return plmpm;
	}

	PayloadBay* Shuttle::AddPayloadBay( void )
	{
		bay = new PayloadBay( director, missionPayloads, plbCameras, "Atlantis", false, false, false, false, false, false, false );
		director->AddSubsystem( bay );
		bay->CreateAttachments();
		return bay;
	}

	ActiveLatchGroup* Shuttle::AddActiveLatch( void )
	{
		if (latches == NULL) fake::ClearActiveLatchGroups();
		missionPayloads.active[0].IsUsed = true;
		missionPayloads.active[0].PLID[0] = 154;
		missionPayloads.active[0].IsAttachment[0] = true;
		missionPayloads.active[0].Latches[0].PL = 1;
		missionPayloads.active[0].Latches[0].Latch = 1;
		latches = new ActiveLatchGroup( director, "ActiveLatch0", 0, missionPayloads );
		director->AddSubsystem( latches );
		latches->CreateAttachment();
		fake::AddActiveLatchGroup( latches );
		return latches;
	}

	SPDS* Shuttle::AddSpds( void )
	{
		mission::MissionSPDS cfg;
		for (int i = 0; i < 5; i++) cfg.PLID[i] = 0;
		for (int i = 0; i < 4; i++) cfg.Reversed[i] = false;
		cfg.PLID[0] = 154;// longeron port 1: the PLID of the first position of the bay 1
		spds = new SPDS( director, cfg, true );
		director->AddSubsystem( spds );
		spds->CreateAttachment();
		return spds;
	}

	void Shuttle::NominalPanels( void ) const
	{
		if (director->GetSubsystemByName( "GPCHardware" ) != NULL)
			for (int g = 1; g <= dps::GPCHardware::UNIT_COUNT; g++) GpcSwitches( g, true, GPC_MODE_RUN );
		if (Bundle( "O6_GPC5" ) != NULL)
		{
			Set( "O6_GPC5", 1, true );// GPC 5 OUTPUT normally in BACKUP before BFS engagement (COM 2.6)
			Set( "O6_GPC5", 2, false );
		}
		if (Bundle( "R14_MDU_CB" ) != NULL)
			for (unsigned short mdu = 0; mdu < 11; mdu++) Set( "R14_MDU_CB", mdu, true );// the breakers of the MDUs closed (the CRT lines are not used)
		if (Bundle( "MMU_POWER" ) != NULL)
		{
			Set( "MMU_POWER", 0, true );// MMU 1 and MMU 2 on (panels O14 and O15)
			Set( "MMU_POWER", 1, true );
		}
		if (Bundle( "C2_A12A1_A12A2_IDP" ) != NULL)
			for (int idp = 1; idp <= 4; idp++) Set( "C2_A12A1_A12A2_IDP", static_cast<unsigned short>(idp - 1), true );// IDP/CRT 1 to 4 POWER on (lines 0 to 3)
		if (Bundle( "CW_SW_2" ) != NULL)
		{
			Set( "CW_SW_2", 11, true );// C&W A and C&W B circuit breakers closed (panel O13)
			Set( "CW_SW_2", 12, true );
		}
		if (Bundle( "MTU_CB" ) != NULL)
		{
			Set( "MTU_CB", 0, true );// MTU A and MTU B breakers closed (panel O13)
			Set( "MTU_CB", 1, true );
		}
		if (Bundle( "R14_ADC_CB" ) != NULL)
		{
			Set( "R14_ADC_CB", 0, true );// ADC 1A/2A and 1B/2B breakers closed (panel R14)
			Set( "R14_ADC_CB", 1, true );
		}
		if (wiring.power != NULL)
		{
			for (int k = 0; k < 3; k++)
			{
				const int line = epslines::SW_ESS_FC + k;
				char bundle[32];
				sprintf_s( bundle, sizeof( bundle ), "%s%d", epslines::SW_BUNDLE_NAME, epslines::BundleOf( line ) );
				Set( bundle, static_cast<unsigned short>(epslines::LineOf( line )), true );
			}
		}
	}

	void Shuttle::AddDps( void )
	{
		if (missionData == NULL) missionData = new mission::Mission( "" );
		wiring.mission = missionData;
		wiring.mtu = new dps::MasterTimingUnit( director );
		director->AddSubsystem( wiring.mtu );
		for (int i = 0; i < 4; i++)
		{
			char name[8];
			sprintf_s( name, sizeof( name ), "IDP%d", i + 1 );
			wiring.idp[i] = new dps::IDP( director, name, (unsigned short)(i + 1) );
			director->AddSubsystem( wiring.idp[i] );
		}
		Wire( sts, wiring );
		for (const char* name : {"ADC1A", "ADC1B", "ADC2A", "ADC2B"}) director->AddSubsystem( new dps::ADC( director, name ) );
		director->AddSubsystem( new dps::GPCHardware( director ) );
		gncGpc = new dps::SimpleGPCSystem( director, "SimpleGPC1", true );
		director->AddSubsystem( gncGpc );
		smGpc = new dps::SimpleGPCSystem( director, "SimpleGPC2", false );
		director->AddSubsystem( smGpc );
		director->AddSubsystem( new dps::SimpleMDM_FF1( director ) );
		director->AddSubsystem( new dps::SimpleMDM_FF2( director ) );
		director->AddSubsystem( new dps::SimpleMDM_FF3( director ) );
		director->AddSubsystem( new dps::SimpleMDM_FF4( director ) );
		director->AddSubsystem( new dps::SimpleMDM_FA1( director ) );
		director->AddSubsystem( new dps::SimpleMDM_FA2( director ) );
		director->AddSubsystem( new dps::SimpleMDM_FA3( director ) );
		director->AddSubsystem( new dps::SimpleMDM_FA4( director ) );
		director->AddSubsystem( new dps::SimpleMDM_PF1( director ) );
		director->AddSubsystem( new dps::SimpleMDM_PF2( director ) );
		director->AddSubsystem( new dps::SimpleMDM_OF1( director ) );
		director->AddSubsystem( new dps::SimpleMDM_OF2( director ) );
		director->AddSubsystem( new dps::SimpleMDM_OF3( director ) );
		director->AddSubsystem( new dps::SimpleMDM_OF4( director ) );
		director->AddSubsystem( new dps::SimpleMDM_OA1( director ) );
		director->AddSubsystem( new dps::SimpleMDM_OA2( director ) );
		director->AddSubsystem( new dps::SimpleMDM_OA3( director ) );
	}

	void Shuttle::AddAirframe( void )
	{
		probes = new AirDataProbes( director );
		director->AddSubsystem( probes );
		director->AddSubsystem( new ETUmbilicalDoors( director ) );
		tvc = new MPS_TVC( director );
		director->AddSubsystem( tvc );
		director->AddSubsystem( new StarTrackerDoors( director ) );
		director->AddSubsystem( new VentDoors( director, true ) );
		gear = new LandingGear( director );
		director->AddSubsystem( gear );
		aero = new AeroSurfaces( director );
		director->AddSubsystem( aero );
		chute = new DragChute( director );
		director->AddSubsystem( chute );
		wiring.dummyIdp = true;
		Wire( sts, wiring );
	}

	pdrs::Logic* Shuttle::AddGpcSoftware( void )
	{
		gpc = new pdrs::Logic();
		rms->SetGpcLogic( gpc );
		return gpc;
	}

	VESSEL* Shuttle::AddPayload( const char* name, double mass )
	{
		void* mem = calloc( 1, sizeof( VESSEL4 ) );
		VESSEL4* p = new (mem) VESSEL4( NULL, 1 );
		payloads.push_back( p );
		VesselData& d = Add( p, name );
		d.mass = mass;
		// the fixture where the end effector is, facing it
		VECTOR3 pos, dir, rot, gpos;
		sts->GetAttachmentParams( rms->GetEEAttachment(), pos, dir, rot );
		sts->Local2Global( pos, gpos );
		d.gpos = gpos;
		p->CreateAttachment( true, _V( 0.0, 0.0, 0.0 ), -dir, rot, "GF" );
		return p;
	}

	// Orbiter's frame is left-handed: the angular velocity that it reports for a moment computed with the right-handed M = r x F is the opposite (nose up is a negative rotation about
	// the x axis in the angular velocity of Orbiter: the DAP reads "positive: pitching down"). With the other sign the loop of the DAP is unstable.
	constexpr double LEFT_HANDED = -1.0;

	void Shuttle::StepRcsDynamics( double dt )
	{
		if (director->GetSubsystemByName( "SimpleGPC1" ) == NULL) return;
		using namespace rcsjets;
		VesselData& d = Data( sts );
		d.etSepValves = rcsValves ? rcsValve : nullptr;
		const int axes[3] = {ROT_PITCH, ROT_YAW, ROT_ROLL};
		// Match the inertia that the DAP reads through GetMass/GetPMI, including an attached ET or a payload.
		const double inertia[3] = {d.mass*d.pmi.x, d.mass*d.pmi.y, d.mass*d.pmi.z};
		double w[3] = {d.angularVel.x, d.angularVel.y, d.angularVel.z};
		// with the time acceleration the DAP divides the level of the jets by it (the vessel multiplies it back to choose the jets) and the thrust is as many times smaller
		const double red = rcsmath::ThrustReduction( oapiGetTimeAcceleration() );
		d.rcsThrust = _V( 0.0, 0.0, 0.0 );
		const bool transition = gncGpc->GetMajorMode() == 103;
		const bool etSep = transition && (Get( "THRUSTER_CMD", 5 ) < -0.5);
		VECTOR3 requested = _V( 0.0, 0.0, 0.0 );
		uint64_t on = 0;
		for (int i = 0; i < 3; i++)
		{
			const double cmd = Get( "THRUSTER_CMD", (unsigned short)axes[i] );
			if (fabs( cmd ) < 0.0001) continue;
			const int sign = (cmd > 0.0) ? 1 : -1;
			bool vernier;
			const int k = RotationJetCount( i, fabs( cmd ) * red, vernier );
			const uint64_t set = etSep ? SelectRotation( i, sign, k, vernier, d.rcsExcluded, d.rcsCG, d.pmi ) :
				SelectRotation( i, sign, k, vernier, d.rcsExcluded, _V( 0.0, 0.0, 0.0 ) );
			if (etSep) requested = requested + RotationAxis( i, sign ) * (sts->GetTransitionRCSTorque( i, sign, fabs( cmd ) * red ) / inertia[i]);
			on |= set; // A shared physical jet produces one impulse, as in Atlantis.
		}
		if (!rcsValves)
		{
			VECTOR3 force, moment;
			SetWrench( on, (transition || d.rcsUseCG) ? d.rcsCG : _V( 0.0, 0.0, 0.0 ), force, moment );
			const double m[3] = {moment.x, moment.y, moment.z};
			for (int a = 0; a < 3; a++) w[a] += LEFT_HANDED * (m[a] / inertia[a]) * (dt / red);
		}
		if (rcsValves)
		{
			if (etSep) on = SelectETSep( d.rcsExcluded, d.rcsCG, d.pmi * d.mass, requested );
			else d.etSepThrustStart = -1.0;
			// the jets through their valves (as Atlantis::UpdateRCSJets: the command is kept for the minimum on-time, the valve opens and closes after its delay)
			const Def* jets = Jets();
			for (int j = 0; j < COUNT; j++)
			{
				const bool command = (on & Bit( j )) != 0;
				if (command && !rcsValve[j].requested) rcsFirings++;
				const double share = StepValve( rcsValve[j], command, dt, jets[j].vernier ? VERNIER_DELAY_ON : PRIMARY_DELAY_ON, jets[j].vernier ? VERNIER_DELAY_OFF : PRIMARY_DELAY_OFF );
				if (share <= 0.0) continue;
				if (etSep && command)
				{
					const double onset = simt + dt * (1.0 - share);
					if ((d.etSepThrustStart < 0.0) || (onset < d.etSepThrustStart)) d.etSepThrustStart = onset;
				}
				rcsPropellantKg += share * dt * jets[j].thrust / (red * (jets[j].vernier ? VERNIER_ISP : PRIMARY_ISP) * 9.80665);
				VECTOR3 force, moment;
				SetWrench( Bit( j ), (transition || d.rcsUseCG) ? d.rcsCG : _V( 0.0, 0.0, 0.0 ), force, moment );
				d.rcsThrust = d.rcsThrust + force * (share / red);
				const double m[3] = {moment.x, moment.y, moment.z};
				for (int a = 0; a < 3; a++) w[a] += LEFT_HANDED * (m[a] / inertia[a]) * share * (dt / red);
			}
		}
		if (d.etSepPostMass > 0.0)
		{
			d.gvel = d.gvel + mul( d.grot, d.rcsThrust ) * (dt / d.mass);
			d.etSepIntegratedDV += d.rcsThrust.y * dt / d.mass;
		}
		if (gravityGradient)
		{
			constexpr double MU = 3.986004418e14;// [m^3/s^2] of the Earth
			const double r = length( d.gpos );
			const VECTOR3 up = tmul( d.grot, d.gpos / r );// the radius vector in the body frame
			const VECTOR3 moment = crossp( up, _V( inertia[0] * up.x, inertia[1] * up.y, inertia[2] * up.z ) ) * (3.0 * MU / (r * r * r));
			const double m[3] = {moment.x, moment.y, moment.z};
			for (int a = 0; a < 3; a++) w[a] += LEFT_HANDED * (m[a] / inertia[a]) * dt;
		}
		d.angularVel = _V( w[0], w[1], w[2] );
		// the attitude follows the rates (first order; the matrix is made orthonormal again)
		const MATRIX3 R = d.grot;
		// (in the left-handed frame of Orbiter the same angular velocity turns the vessel the other way round than the right-handed formula: the sign of the rates)
		const double h = LEFT_HANDED;
		const MATRIX3 dR = _M( 1.0, -h * w[2] * dt, h * w[1] * dt, h * w[2] * dt, 1.0, -h * w[0] * dt, -h * w[1] * dt, h * w[0] * dt, 1.0 );
		MATRIX3 N = mul( R, dR );
		VECTOR3 c0 = _V( N.m11, N.m21, N.m31 ), c1 = _V( N.m12, N.m22, N.m32 );
		c0 = c0 / length( c0 );
		c1 = c1 - (c0 * dotp( c0, c1 ));
		c1 = c1 / length( c1 );
		const VECTOR3 c2 = crossp( c0, c1 );
		d.grot = _M( c0.x, c1.x, c2.x, c0.y, c1.y, c2.y, c0.z, c1.z, c2.z );
	}

	void Shuttle::StepOmsDynamics( double dt )
	{
		constexpr double OMS_THRUST_N = 26689.0;// [N] 6000 lbf per engine (COM: OMS engine)
		VesselData& d = Data( sts );
		double thrust = 0.0;
		for (const auto& e : Outputs().omsThrust) thrust += e.second * OMS_THRUST_N;
		if (thrust <= 0.0) return;
		d.gvel = d.gvel + (mul( d.grot, _V( 0.0, 0.0, 1.0 ) ) * (thrust / d.mass * dt));
		if (!omsTorque) return;
		// [m] the c.g. of the orbiter relative to the origin of the mesh: z as in the log of a flight (COG), x and y on the thrust lines of the engines at the trim that the burn software loads
		// (0.4 deg of pitch, parallel in yaw: the engines are aimed through the c.g.; the c.g. of the log gives a moment that the gimbal of +-6 deg cannot hold, so its y is not the one of this frame)
		const VECTOR3 cog = _V( 0.0, -3.24, 4.25 );
		VECTOR3 moment = _V( 0.0, 0.0, 0.0 );
		for (const auto& e : Outputs().omsThrust)
		{
			const auto g = Outputs().omsGimbal.find( e.first );
			const std::pair<double, double> angles = (g != Outputs().omsGimbal.end()) ? g->second : std::make_pair( 0.0, 0.0 );
			const VECTOR3 ref = (e.first == 0) ? L_OMS_REF : R_OMS_REF;
			moment = moment + crossp( ref - cog, CalcOMSThrustDir( (unsigned int)e.first, angles.first, angles.second ) * (e.second * OMS_THRUST_N) );
		}
		const double m[3] = {moment.x, moment.y, moment.z};
		const double inertia[3] = {d.pmi.x * d.mass, d.pmi.y * d.mass, d.pmi.z * d.mass};
		double w[3] = {d.angularVel.x, d.angularVel.y, d.angularVel.z};
		for (int a = 0; a < 3; a++) w[a] += LEFT_HANDED * (m[a] / inertia[a]) * dt;
		d.angularVel = _V( w[0], w[1], w[2] );
	}

	void Shuttle::FollowAttachments( void )
	{
		VesselData& parent = Data( sts );
		for (const std::unique_ptr<Attachment>& a : parent.attachments)
		{
			if (a->toparent || (a->attached == NULL) || (a->other == NULL)) continue;
			VesselData* child = static_cast<VesselData*>(a->attached);
			const Attachment* c = static_cast<const Attachment*>(a->other);
			VECTOR3 g;
			sts->Local2Global( a->pos, g );
			child->gpos = g - mul( child->grot, c->pos );
		}
	}

	eps::PowerSystem* Shuttle::AddEPS( void )
	{
		eps = new eps::PowerSystem( director );
		director->AddSubsystem( eps );
		wiring.power = eps;
		Wire( sts, wiring );
		return eps;
	}

	void Shuttle::AddSystems( void )
	{
		director->AddSubsystem( new APUInjectorWater( director, "APUWATER" ) );
		for (int i = 1; i <= 3; i++)
		{
			char name[8];
			sprintf_s( name, sizeof( name ), "APU%d", i );
			wiring.apu[i - 1] = new APU( director, name, i );
			director->AddSubsystem( wiring.apu[i - 1] );
		}
		for (int i = 1; i <= 3; i++)
		{
			char name[8];
			sprintf_s( name, sizeof( name ), "WSB%d", i );
			director->AddSubsystem( new WSB( director, name, (unsigned short)i ) );
		}
		wiring.rcsFeed = new RCSFeed( director );
		director->AddSubsystem( wiring.rcsFeed );
		wiring.prsd = new eps::PRSD( 1, false, 0, director );
		director->AddSubsystem( wiring.prsd );
		wiring.cabinLighting = new CabinLighting( director, "CABINLIGHTING" );
		director->AddSubsystem( wiring.cabinLighting );
		Wire( sts, wiring );
	}
}
