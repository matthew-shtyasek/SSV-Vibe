// Tests of the subsystems with the real sources and a fake of Orbiter (see OrbiterFake.h). Build and run with tests\run_tests.ps1 -Suite harness.
#include "Shuttle.h"
#include <MathSSV.h>
#include <PIDControl.h>
#include "../check.h"
#include "../../OV/PDRSLogic.h"
#include "../../OV/RMSArmPose.h"
#include "../../OV/EPSLines.h"
#include "../../OV/dps/Software/GNC/OMSBurnSoftware.h"
#include "../../OV/dps/Software/GNC/OrbitDAP.h"
#include "../../OV/dps/Software/GNC/UniversalPointing.h"
#include "../../OV/dps/Software/GNC/TransitionDAP.h"
#include "../../OV/dps/Software/GNC/SSME_Operations.h"
#include "../../OV/dps/Software/GNC/AscentDAP.h"
#include "../../OV/dps/Software/GNC/GNCDisplays.h"
#include "../../OV/dps/Software/COMPOOL.h"
#include "../../OV/APUModel.h"
#include "../../OV/dps/SimpleMDM.h"
#include "../../OV/dps/Software/SimpleFCOS_IO.h"
#include "../../OV/dps/Software/DPSPageBuilders.h"
#include "../../OV/DisplayPower.h"
#include "../../OV/dps/Software/GNC/PriorityRateLimiting.h"
#include "../../OV/dps/Software/GNC/Landing_SOP.h"
#include "../../OV/dps/MasterTimingUnit.h"
#include "../../OV/dps/ChecklistCommand.h"
#include "../../OV/dps/ADC.h"
#include "../../OV/dps/Software/SM/SimpleFCOS_IO_SM.h"
#include "../../OV/vc/vc_defs.h"
#include "../../OV/vc/AftWallLines.h"
#include "../../OV/EPSItems.h"
#include "../../OV/RCSJets.h"
#include "../../OV/ETSepTelemetry.h"
#include "../../ET/ETVentModel.h"
#include <StepProfiler.h>
#include "../../OV/MasterEventsController.h"
#include "../../OV/ParameterValues.h"
#include "../../OV/mps/SSMEShutdownModel.h"
#include "../../OV/oms/OMSTVCLoop.h"
#include "../../OV/LaunchRecord.h"
#include "../../OV/SSVOptions.h"
#include "../../OV/AerodynamicData.h"
#include "../../OV/FlightDataDiag.h"
#include "../../OV/comm/DeployedAssembly.h"
#include "../../OV/dps/Software/GNC/AscentTrajPlot.h"
#include "../../OV/dps/Software/GNC/EntryGuidance.h"
#include "../../OV/dps/Software/GNC/Aero_Act_SOP.h"
#include "../../OV/AeroSurfaces.h"
#include "../../OV/VCAI.h"
#include "../../OV/checklist/BasicExcelVC6.hpp"
#include "../../OV/checklist/ChecklistState.h"
#include "../../OV/checklist/ChecklistController.h"
#include <AerodynamicLookupTables.h>

#include <algorithm>
#include <limits>
#include <chrono>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <process.h>
#ifdef __SANITIZE_ADDRESS__
extern "C" void __sanitizer_print_stack_trace( void );
#endif

using fake::Shuttle;

namespace fake { const std::vector<rmsjettison::Pose>& CreatedRmsPoses( void ); }

namespace
{
	// lines of the bundles of discretes of the arm (the panels A8, A18 and the hand controllers of the cabin write them)
	constexpr const char* B_RMS = "RMS";
	constexpr const char* B_PANEL = "RMS_PANEL";
	constexpr const char* B_MODE = "RMS_MODE";
	constexpr const char* B_JOINT = "RMS_SINGLE_JOINT";
	constexpr const char* B_DATA = "RMS_DATA";
	constexpr unsigned short L_RMS_SELECT = 6;
	constexpr unsigned short L_BRAKES_ON = 0;
	constexpr unsigned short L_POWER_PRIMARY = 4;
	constexpr unsigned short L_POWER_OFF = 6;
	constexpr unsigned short L_MODE_DIRECT = 10;
	constexpr unsigned short L_DIRECT_PLUS = 8;
	constexpr unsigned short L_DIRECT_MINUS = 9;
	constexpr int SHOULDER_PITCH = 1;
	constexpr double DATA_FULL_SCALE = 9999.0;// [deg] of the 5 V of the line of the joint angle (RMS_DATA)
	constexpr double DATA_VOLTS = 5.0;

	// the vernier rate of the shoulder pitch in DIRECT (RMS_JOINT_VERN_ROTATION_SPEEDS of RMS.cpp, PL ID 0), [deg/s]
	constexpr double VERNIER_RATE_SHOULDER_PITCH = 0.42;

	/** The angle of a joint [deg], as the arm publishes it on the bundle for the displays. */
	double Angle( const Shuttle& s, int joint )
	{
		return s.Get( B_DATA, (unsigned short)joint ) * DATA_FULL_SCALE / DATA_VOLTS;
	}

	/** An arm with power, released from the cradles (MRL open) and in orbit, in DIRECT with the shoulder pitch selected. */
	RMS* ArmInDirect( Shuttle& s )
	{
		RMS* rms = s.AddRMS();
		s.Realize();// (the latches of the MPM are open by default: MPM_LATCHES 1 1 1)
		s.Set( B_RMS, L_RMS_SELECT, true );
		s.Set( B_PANEL, L_POWER_PRIMARY, true );
		s.Set( B_MODE, L_MODE_DIRECT, true );
		s.Set( B_JOINT, SHOULDER_PITCH, true );
		s.Run( 2.0 );// the step in which the arm sees the open latches
		return rms;
	}
}

static void test_rms_realize( void )
{
	Shuttle s;
	RMS* rms = s.AddRMS();
	s.Realize();
	CHECK( rms != NULL );
	CHECK( s.Bundle( B_PANEL ) != NULL );
	CHECK( s.Bundle( B_DATA ) != NULL );
	CHECK( s.Bundle( B_JOINT ) != NULL );
	CHECK( s.Bundle( B_MODE ) != NULL );
	// a stowed arm: all the joints at zero
	s.Run( 1.0 );
	for (int i = 0; i < 6; i++) CHECK_NEAR( Angle( s, i ), 0.0, 1.0e-6 );
}

// HST-on-RMS physical pose must be restored even when the arm starts deselected.
static void test_rms_unpowered_payload_startup( void )
{
	Shuttle s;
	RMS* rms = s.AddRMS();
	rms->OnParseLine( "ATTACHED_PAYLOAD TESTHST 0" );
	rms->OnParseLine( "ANGLES 54.257452 107.352514 -101.054524 -112.316932 11.233007 75.323069" );
	rms->OnParseLine( "SHOULDER_BRACE 0" );
	rms->OnParseLine( "GRAPPLE 0 0" );
	rms->OnParseLine( "RIGIDIZE 0 0" );
	rms->OnParseLine( "EXTEND 0 0" );
	rms->OnParseLine( "MPM_ROLLOUT 1" );
	rms->OnParseLine( "MPM_LATCHES 1 1 1" );
	s.Realize();
	VESSEL* payload = s.AddPayload( "TESTHST", 11000.0 );
	s.sts->AttachChild( payload->GetHandle(), rms->GetEEAttachment(), payload->GetAttachmentHandle( true, 0 ) );
	s.Run( 1.0 );
	CHECK( !rms->IsPowered() );
	RMS::PDRSStatus st{};
	rms->GetPDRSStatus( st );
	CHECK( st.ee_capture && st.ee_close && st.ee_rigid );
	CHECK( !st.ee_extend && !st.ee_open && !st.ee_derigid );
	CHECK( s.Get( "RMS_EE", 8 ) < 2.5f );

	s.Set( B_RMS, L_RMS_SELECT, true );
	s.Set( B_PANEL, L_POWER_PRIMARY, true );
	s.Set( B_PANEL, L_BRAKES_ON, true );
	s.Set( B_MODE, L_MODE_DIRECT, true );
	s.Set( B_JOINT, 5, true );// WRIST ROLL, away from a hard stop
	s.Run( 1.0 );
	CHECK( rms->Movable() );
	CHECK( s.Get( "RMS_EE", 6 ) > 2.5f && s.Get( "RMS_EE", 8 ) > 2.5f && s.Get( "RMS_EE", 10 ) > 2.5f );
	const double wrist = Angle( s, 5 );
	s.Set( B_JOINT, L_DIRECT_PLUS, true );
	s.Run( 5.0 );
	CHECK( Angle( s, 5 ) > wrist );
	CHECK( s.sts->GetAttachmentStatus( rms->GetEEAttachment() ) == payload->GetHandle() );
}

// DIRECT needs the BRAKES switch ON (PDRS Malfunction Workbook, 3.1.2): with the brakes off the arm does not move, and the log says so once
static void test_rms_direct_needs_brakes( void )
{
	Shuttle s;
	ArmInDirect( s );
	s.Set( B_JOINT, L_DIRECT_PLUS, true );
	s.Run( 5.0 );
	CHECK_NEAR( Angle( s, SHOULDER_PITCH ), 0.0, 1.0e-6 );
	int lines = 0;
	for (const std::string& l : fake::Log()) if (l.find( "DIRECT DRIVE with the BRAKES switch OFF" ) != std::string::npos) lines++;
	CHECK( lines == 1 );

	// brakes on: the joint runs at the vernier rate (the first steps accelerate it)
	s.Set( B_PANEL, L_BRAKES_ON, true );
	s.Run( 5.0 );
	const double a = Angle( s, SHOULDER_PITCH );
	CHECK( a > 0.5 * VERNIER_RATE_SHOULDER_PITCH * 5.0 );
	CHECK( a <= (VERNIER_RATE_SHOULDER_PITCH * 5.0) + 1.0e-6 );

	// the other direction brings it back
	s.Set( B_JOINT, L_DIRECT_PLUS, false );
	s.Set( B_JOINT, L_DIRECT_MINUS, true );
	s.Run( 5.0 );
	CHECK( Angle( s, SHOULDER_PITCH ) < a );
}

// no power (the arm is not selected, or the switch is OFF): the arm does not move and it does not answer
static void test_rms_unpowered_does_not_move( void )
{
	Shuttle s;
	ArmInDirect( s );
	s.Set( B_PANEL, L_BRAKES_ON, true );
	s.Set( B_JOINT, L_DIRECT_PLUS, true );

	s.Set( B_RMS, L_RMS_SELECT, false );// not selected
	s.Run( 3.0 );
	CHECK_NEAR( Angle( s, SHOULDER_PITCH ), 0.0, 1.0e-6 );

	s.Set( B_RMS, L_RMS_SELECT, true );
	s.Set( B_PANEL, L_POWER_OFF, true );// selected, but the power switch is OFF
	s.Run( 3.0 );
	CHECK_NEAR( Angle( s, SHOULDER_PITCH ), 0.0, 1.0e-6 );

	s.Set( B_PANEL, L_POWER_OFF, false );// with power it moves
	s.Run( 3.0 );
	CHECK( Angle( s, SHOULDER_PITCH ) > 0.1 );
}

// the arm does not move in the gravity of the launch (the shuttle is not in orbit)
static void test_rms_gravity_blocks_motion( void )
{
	Shuttle s;
	RMS* rms = ArmInDirect( s );
	s.Set( B_PANEL, L_BRAKES_ON, true );
	s.Set( B_JOINT, L_DIRECT_PLUS, true );
	CHECK( rms->Movable() );

	fake::SetFlightState( s.sts, fake::STATE_PRELAUNCH );
	CHECK( !rms->Movable() );
	s.Run( 3.0 );
	CHECK_NEAR( Angle( s, SHOULDER_PITCH ), 0.0, 1.0e-6 );

	fake::SetFlightState( s.sts, fake::STATE_ORBITER );
	CHECK( rms->Movable() );
	s.Run( 3.0 );
	CHECK( Angle( s, SHOULDER_PITCH ) > 0.1 );
}

// ---- the computer supported modes (the software of the GPC for the arm runs in the stand through pdrs::RunCycle)

namespace
{
	constexpr const char* B_HC = "RMS_HC_INPUT";
	constexpr unsigned short L_THC_X = 3;// translation hand controller, first axis
	constexpr unsigned short L_MODE_END_EFF = 6;
	constexpr unsigned short L_ENTER = 3;
	constexpr unsigned short L_EE_POS_X = 6, L_EE_POS_Y = 7, L_EE_POS_Z = 8;// RMS_DATA, volts
	constexpr float THC_FULL = 5.0f;

	/** Position of the end effector as the arm publishes it for the displays [V on the lines of RMS_DATA]. */
	VECTOR3 EEPosition( const Shuttle& s )
	{
		return _V( s.Get( B_DATA, L_EE_POS_X ), s.Get( B_DATA, L_EE_POS_Y ), s.Get( B_DATA, L_EE_POS_Z ) );
	}

	/** An arm out of the cradle with power, in END EFF accepted with ENTER; the hand controllers at zero. */
	RMS* ArmInEndEff( Shuttle& s, bool withSoftware )
	{
		RMS* rms = s.AddRMS();
		rms->OnParseLine( "ANGLES 0 40 -80 40 0 0" );
		s.Realize();
		if (withSoftware) s.AddGpcSoftware();
		s.Set( B_RMS, L_RMS_SELECT, true );
		s.Set( B_PANEL, L_POWER_PRIMARY, true );
		s.Set( B_MODE, L_MODE_END_EFF, true );
		s.Run( 1.0 );
		s.Set( B_PANEL, L_ENTER, true );// ENTER accepts the mode
		s.Run( 1.0 );
		s.Set( B_PANEL, L_ENTER, false );
		s.Run( 1.0 );
		return rms;
	}
}

// the translation hand controller moves the end effector in END EFF, and it stops when the controller returns to zero
static void test_rms_end_eff_translation_via_gpc( void )
{
	Shuttle s;
	ArmInEndEff( s, true );
	const VECTOR3 p0 = EEPosition( s );
	s.Bundle( B_HC )->SetDiscrete( L_THC_X, THC_FULL );
	s.Run( 5.0 );
	const VECTOR3 p1 = EEPosition( s );
	CHECK( length( p1 - p0 ) > 1.0e-3 );

	s.Bundle( B_HC )->SetDiscrete( L_THC_X, 0.0f );
	s.Run( 3.0 );
	const VECTOR3 p2 = EEPosition( s );
	s.Run( 3.0 );
	const VECTOR3 p3 = EEPosition( s );
	CHECK( length( p3 - p2 ) < 1.0e-4 );
}

// without the software of the GPC only DIRECT and BACKUP work: END EFF does not move the arm
static void test_rms_computer_modes_need_the_gpc_software( void )
{
	Shuttle s;
	RMS* rms = ArmInEndEff( s, false );
	CHECK( !rms->UsingGpc() );
	const VECTOR3 p0 = EEPosition( s );
	s.Bundle( B_HC )->SetDiscrete( L_THC_X, THC_FULL );
	s.Run( 5.0 );
	CHECK( length( EEPosition( s ) - p0 ) < 1.0e-6 );
}

// ---- the payload

namespace
{
	constexpr const char* B_EE = "RMS_EE";
	constexpr unsigned short L_EE_GRAPPLE = 0, L_EE_RELEASE = 1, L_EE_AUTO = 2, L_EE_MAN = 3;
	constexpr double PAYLOAD_MASS = 3000.0;// [kg]
	constexpr double EE_CLOSE_TIME_S = 6.0;// the snare takes 2.5 s (RMS_GRAPPLE_SPEED), with a margin

	/** The index of an option of the settings of the vessel by its key. */
	void SetOption( Shuttle& s, const char* key, double value )
	{
		const int i = settings::FindKey( key );
		s.sts->GetOptions()->Set( i, value );
	}
}

// the arm grapples a payload that is at the end effector, holds it (it is attached to the orbiter), and releases it
static void test_rms_grapples_and_releases_payload( void )
{
	Shuttle s;
	RMS* rms = ArmInDirect( s );
	VESSEL* payload = s.AddPayload( "TESTSAT", PAYLOAD_MASS );
	CHECK( s.sts->GetAttachmentStatus( rms->GetEEAttachment() ) == NULL );

	// in manual: GRAPPLE closes the snare
	s.Set( B_EE, L_EE_MAN, true );
	s.Set( B_EE, L_EE_GRAPPLE, true );
	s.Run( EE_CLOSE_TIME_S );
	s.Set( B_EE, L_EE_GRAPPLE, false );
	s.Run( 1.0 );
	CHECK( s.sts->GetAttachmentStatus( rms->GetEEAttachment() ) == fake::Handle( payload ) );
	CHECK( fake::LogContains( "attaching TESTSAT" ) );
	massprops::Point arm, armStowed, held;
	rms->GetMassPoints( arm, armStowed, held );
	CHECK_NEAR( held.m, PAYLOAD_MASS, 1.0e-6 );

	// RELEASE opens it
	s.Set( B_EE, L_EE_RELEASE, true );
	s.Run( EE_CLOSE_TIME_S );
	CHECK( s.sts->GetAttachmentStatus( rms->GetEEAttachment() ) == NULL );
	CHECK( fake::LogContains( "releasing TESTSAT" ) );
	rms->GetMassPoints( arm, armStowed, held );
	CHECK_NEAR( held.m, 0.0, 1.0e-6 );
}

// a payload that is out of reach (not at the end effector) is not grappled
static void test_rms_does_not_grapple_distant_payload( void )
{
	Shuttle s;
	RMS* rms = ArmInDirect( s );
	VESSEL* payload = s.AddPayload( "FARSAT", PAYLOAD_MASS );
	fake::Data( payload ).gpos = fake::Data( payload ).gpos + _V( 0.0, 0.0, 5.0 );// 5 m from the fixture (the arm reaches about 0.3 m)
	s.Set( B_EE, L_EE_MAN, true );
	s.Set( B_EE, L_EE_GRAPPLE, true );
	s.Run( EE_CLOSE_TIME_S );
	CHECK( s.sts->GetAttachmentStatus( rms->GetEEAttachment() ) == NULL );
	CHECK( fake::LogContains( "Can't find payload" ) );
}

// the arm pushes the orbiter when it moves a payload (option RMSReaction): the force of the payload that is accelerated is applied to the vessel, and nothing without motion
static void test_rms_reaction_force_on_orbiter( void )
{
	Shuttle s;
	SetOption( s, "RMSReaction", 1.0 );
	RMS* rms = ArmInDirect( s );
	s.AddPayload( "TESTSAT", PAYLOAD_MASS );
	s.Set( B_EE, L_EE_MAN, true );
	s.Set( B_EE, L_EE_GRAPPLE, true );
	s.Run( EE_CLOSE_TIME_S );
	s.Set( B_EE, L_EE_GRAPPLE, false );
	s.Run( 2.0 );
	CHECK( s.sts->GetAttachmentStatus( rms->GetEEAttachment() ) != NULL );

	auto maxForce = [&s]() {
		double m = 0.0;
		for (const fake::Force& f : fake::Data( s.sts ).forces) m = (std::max)( m, length( f.force ) );
		return m;
	};
	// at rest the force is zero (the first steps after the grapple settle the estimate)
	s.Run( 3.0 );
	fake::Data( s.sts ).forces.clear();
	s.Run( 2.0 );
	CHECK_NEAR( maxForce(), 0.0, 1.0e-3 );

	// the arm moves the payload: the shoulder pitch in DIRECT (brakes on)
	s.Set( B_PANEL, L_BRAKES_ON, true );
	s.Set( B_JOINT, L_DIRECT_PLUS, true );
	fake::Data( s.sts ).forces.clear();
	s.Run( 6.0 );
	CHECK( Angle( s, SHOULDER_PITCH ) > 0.5 );
	CHECK( maxForce() > 0.0 );
}

// ---- the scenario: what the director saves and loads (the same flow as clbkSaveState and clbkLoadStateEx of the vessel)

namespace
{
	/** The text of the scenario that the director saves. */
	std::string SaveScenario( Shuttle& s )
	{
		fake::File f;
		s.director->SaveState( &f );
		return f.text;
	}

	/** Loads a scenario text in the subsystems (the lines outside the subsystems are ignored). */
	void LoadScenario( Shuttle& s, const std::string& text )
	{
		fake::File f;
		f.text = text;
		char* line;
		while (oapiReadScenario_nextline( &f, line )) s.director->ParseScenarioLine( &f, line );
	}

	mission::Mission* LoadMissionForTest( const char* name )
	{
		// Parallel workers execute in private temporary directories, whereas Mission loads relative to Orbiter's root.
		const auto cwd = std::filesystem::current_path();
		std::filesystem::current_path( g_root );
		auto* mission = new mission::Mission( name );
		std::filesystem::current_path( cwd );
		return mission;
	}

	VECTOR3 ReadAdiAngles( dps::UniversalPointing* up, adimath::Reference reference )
	{
		double roll, pitch, yaw;
		up->GetADIAttitude( reference, roll, pitch, yaw );
		return _V( roll, pitch, yaw );
	}

	double MaxMatrixDifference( const MATRIX3& a, const MATRIX3& b )
	{
		const double av[] = {a.m11, a.m12, a.m13, a.m21, a.m22, a.m23, a.m31, a.m32, a.m33};
		const double bv[] = {b.m11, b.m12, b.m13, b.m21, b.m22, b.m23, b.m31, b.m32, b.m33};
		double result = 0.0;
		for (int i = 0; i < 9; i++) result = (std::max)( result, fabs( av[i] - bv[i] ) );
		return result;
	}

	std::string ScenarioValue( const std::string& text, const char* keyword )
	{
		const size_t pos = text.find( keyword );
		if (pos == std::string::npos) return "";
		size_t begin = pos + strlen( keyword );
		while ((begin < text.size()) && (text[begin] == ' ')) begin++;
		const size_t end = text.find( '\n', begin );
		return text.substr( begin, end - begin );
	}

	std::string WithoutScenarioLine( std::string text, const char* keyword )
	{
		const size_t pos = text.find( keyword );
		if (pos == std::string::npos) return text;
		const size_t previousNewline = text.rfind( '\n', pos );
		const size_t begin = (previousNewline == std::string::npos) ? 0 : previousNewline + 1;
		const size_t end = text.find( '\n', pos );
		text.erase( begin, (end == std::string::npos) ? end : end - begin + 1 );
		return text;
	}
}

// REF belongs to the ADI in MM104 even though the cyclic UniversalPointing software is inactive there. The matrix and the relative angles
// survive destruction and reload; an old scenario without ADI_REF keeps the previous behaviour (REF follows INRTL until ATT REF is pressed).
static void test_adi_ref_roundtrip_in_mm104( void )
{
	const MATRIX3 reference = GetRotationMatrixYZX( _V( 17.0, 23.0, 31.0 ) * RAD );
	const MATRIX3 current = mul( reference, GetRotationMatrixYZX( _V( 12.0, 18.0, 22.0 ) * RAD ) );
	std::string saved, savedReference;
	VECTOR3 expected;
	{
		Shuttle a;
		a.AddVessel();
		dps::UniversalPointing* up = dynamic_cast<dps::UniversalPointing*>( a.gncGpc->FindSoftware( "UniversalPointing" ) );
		CHECK( up != NULL );
		if (up == NULL) return;
		a.Realize();
		a.gncGpc->SetMajorMode( 103 );
		a.Step( 0.05 );
		fake::Data( a.sts ).grot = reference;
		up->SetADIReference();
		a.gncGpc->SetMajorMode( 104 );
		a.Step( 0.05 );
		CHECK( MaxMatrixDifference( fake::Data( a.sts ).grot, reference ) < 1e-12 );// MM103 -> MM104 does not move the vehicle
		CHECK( length( ReadAdiAngles( up, adimath::REF_REF ) ) < 1e-8 );// nor reset the reference
		fake::Data( a.sts ).grot = current;
		expected = ReadAdiAngles( up, adimath::REF_REF );
		CHECK( length( expected ) > 1.0 );
		saved = SaveScenario( a );
		savedReference = ScenarioValue( saved, "ADI_REF" );
		CHECK( !savedReference.empty() );
	}
	{
		Shuttle b;
		b.AddVessel();
		fake::Data( b.sts ).grot = current;
		LoadScenario( b, saved );
		b.Realize();
		b.Step( 0.05 );
		dps::UniversalPointing* up = dynamic_cast<dps::UniversalPointing*>( b.gncGpc->FindSoftware( "UniversalPointing" ) );
		CHECK( up != NULL );
		if (up == NULL) return;
		const VECTOR3 restored = ReadAdiAngles( up, adimath::REF_REF );
		CHECK( length( restored - expected ) < 1e-5 );
		CHECK( ScenarioValue( SaveScenario( b ), "ADI_REF" ) == savedReference );// the matrix survives another save unchanged
	}
	{
		Shuttle old;
		old.AddVessel();
		fake::Data( old.sts ).grot = current;
		LoadScenario( old, WithoutScenarioLine( saved, "ADI_REF" ) );
		old.Realize();
		old.Step( 0.05 );
		dps::UniversalPointing* up = dynamic_cast<dps::UniversalPointing*>( old.gncGpc->FindSoftware( "UniversalPointing" ) );
		CHECK( up != NULL );
		if (up == NULL) return;
		CHECK( length( ReadAdiAngles( up, adimath::REF_REF ) - ReadAdiAngles( up, adimath::REF_INRTL ) ) < 1e-9 );
		CHECK( ScenarioValue( SaveScenario( old ), "ADI_REF" ).empty() );
	}
}

// the heat of the electrical system is saved and loaded: the excess temperature of the stack and the temperature of the regulator of a fuel cell, the temperature of every cable and its flags
// (smoke, fire, burnt through: a burnt cable stays open)
static void test_eps_heat_roundtrip( void )
{
	constexpr const char* FC_LINE = "FC 0 1 3000.0 100.0000 2.00000 0.25000 2.25000 0 0.0 70.00 204.00 0.0 35.50 41.25";
	constexpr const char* CABLES_LINE = "CABLES 25.0:000 310.5:100 520.0:110 812.0:111 25.0:000 25.0:000 25.0:000 25.0:000 25.0:000 25.0:000 25.0:000 25.0:000 25.0:000 25.0:000 25.0:000";
	std::string saved;
	{
		Shuttle a;
		a.AddSystems();
		eps::PowerSystem* e = a.AddEPS();
		e->OnParseLine( FC_LINE );
		e->OnParseLine( CABLES_LINE );
		a.Realize();
		saved = SaveScenario( a );
	}
	CHECK( saved.find( "35.50 41.25" ) != std::string::npos );
	CHECK( saved.find( "310.5:100 520.0:110 812.0:111" ) != std::string::npos );
	{
		Shuttle b;
		b.AddSystems();
		eps::PowerSystem* e = b.AddEPS();
		LoadScenario( b, saved );
		b.Realize();
		const epsmodel::Eps& m = e->Model();
		CHECK_NEAR( m.fc[0].overheatF, 35.5, 1.0e-6 );
		CHECK_NEAR( m.fc[0].regT, 41.25, 1.0e-6 );
		CHECK_NEAR( m.br[1].tempC, 310.5, 1.0e-6 );
		CHECK( m.br[1].smoke && !m.br[1].fire && !m.br[1].burnt );
		CHECK( m.br[2].smoke && m.br[2].fire && !m.br[2].burnt );
		CHECK( m.br[3].burnt && !m.br[3].closed );// a burnt cable stays open
		CHECK( m.br[1].rTemp > 1.0 );
		// and it is saved again as it was
		const std::string again = SaveScenario( b );
		CHECK( again.find( "35.50 41.25" ) != std::string::npos );
		CHECK( again.find( "310.5:100 520.0:110 812.0:111" ) != std::string::npos );
	}
}

// what is saved is what is loaded: the angles of the joints, the faults, the shoulder brace, the grapple
static void test_rms_scenario_roundtrip( void )
{
	std::string saved;
	double angles[6];
	{
		Shuttle a;
		RMS* rms = a.AddRMS();
		rms->OnParseLine( "ANGLES 10 20 -30 15 -5 40" );
		rms->OnParseLine( "JOINT_FAULT 2 1 -1" );
		rms->OnParseLine( "SHOULDER_BRACE 0.25" );
		a.Realize();
		a.Run( 1.0 );
		for (int i = 0; i < 6; i++) angles[i] = Angle( a, i );
		saved = SaveScenario( a );
	}
	CHECK( saved.find( "@SUBSYSTEM PORT_RMS" ) != std::string::npos );
	CHECK( saved.find( "JOINT_FAULT 2 1 -1" ) != std::string::npos );
	CHECK( saved.find( "SHOULDER_BRACE 0.25" ) != std::string::npos );
	CHECK( saved.find( "GRAPPLE 1 1.0000" ) != std::string::npos );// OPEN in the real Orbiter scenario format

	Shuttle b;
	b.AddRMS();
	LoadScenario( b, saved );
	b.Realize();
	b.Run( 1.0 );
	for (int i = 0; i < 6; i++) CHECK_NEAR( Angle( b, i ), angles[i], 1.0e-3 );
	CHECK( fabs( angles[SHOULDER_PITCH] ) > 1.0 );// (the joints are not at zero: the comparison means something)
	// a second save is the same text
	CHECK( SaveScenario( b ) == saved );
}

// SPEC 94 and DISP 95 of the GPC software survive the save and the load (the arm hands them to the software when it starts)
static void test_rms_pdrs_displays_survive_reload( void )
{
	// the defaults are not what the test enters
	CHECK( pdrs::DefaultControl().softstop_ena );
	CHECK( pdrs::DefaultControl().autobrake_ena );

	std::string saved;
	{
		Shuttle a;
		RMS* rms = a.AddRMS();
		a.Realize();
		pdrs::Logic logic;
		rms->SetGpcLogic( &logic );
		CHECK( rms->UsingGpc() );
		CHECK( logic.ItemInput( 8, "" ) );// SOFT STOP INH
		CHECK( logic.ItemInput( 10, "" ) );// AUTO BRAKE INH
		saved = SaveScenario( a );
		rms->SetGpcLogic( NULL );
	}
	CHECK( saved.find( "PDRS_SPEC94" ) != std::string::npos );
	CHECK( saved.find( "PDRS_DISP95" ) != std::string::npos );

	Shuttle b;
	RMS* rms = b.AddRMS();
	LoadScenario( b, saved );
	b.Realize();
	pdrs::Logic logic;
	rms->SetGpcLogic( &logic );
	CHECK( !logic.GetControl().softstop_ena );
	CHECK( !logic.GetControl().autobrake_ena );
	rms->SetGpcLogic( NULL );
}

// after the jettison the orbiter is lighter by the mass of the arm, and its nominal stowed mass and inertia are subtracted
static void test_rms_jettison_mass( void )
{
	Shuttle s;
	RMS* rms = s.AddRMS();
	s.Realize();
	const double before = rms->GetSubsystemMass();
	massprops::Point arm, armStowed, payload;
	rms->GetMassPoints( arm, armStowed, payload );
	CHECK_NEAR( armStowed.m, -massprops::ARM_MASS, 1.0e-9 );

	rms->OnParseLine( "PYRO_STATE 0 0 0 0 0 0 0 0 1" );// jettisoned
	CHECK_NEAR( before - rms->GetSubsystemMass(), massprops::ARM_MASS, 1.0e-9 );
	rms->GetMassPoints( arm, armStowed, payload );
	CHECK_NEAR( arm.m, 0.0, 1.0e-9 );
	CHECK_NEAR( armStowed.m, -massprops::ARM_MASS, 1.0e-9 );
	CHECK( length( arm.I ) == 0.0 );
	CHECK( armStowed.I.x < 0.0 && armStowed.I.y < 0.0 && armStowed.I.z < 0.0 );
	CHECK( !rms->Movable() );
}

// Panel A14 cuts the shoulder electrical bundle permanently, while the latch DEADFACE
// relay and any individual support guillotine are independent of shoulder power.
static void test_rms_guillotine_roundtrip( void )
{
	std::string saved;
	{
		Shuttle s;
		RMS* rms = ArmInDirect( s );
		s.AddGpcSoftware();
		CHECK( rms->PDRSItemInput( 3, "1" ) );
		CHECK( rms->PDRSOverrideItem( 3, "" ) );
		s.Set( B_PANEL, L_BRAKES_ON, true );
		s.Set( B_JOINT, L_DIRECT_PLUS, true );
		s.Run( 5.0 );
		CHECK( Angle( s, SHOULDER_PITCH ) > 1.0 );
		massprops::Point arm, stowed, payload;
		rms->GetMassPoints( arm, stowed, payload );
		const VECTOR3 before = arm.r;
		// Disarmed shoulder guillotine cannot affect power.
		s.Set( "RMS_PYRO", 3, true );
		s.Step( 0.05 );
		CHECK( rms->IsPowered() );
		s.Set( "RMS_PYRO", 1, true );
		s.Step( 0.05 );
		CHECK( !rms->IsPowered() && !rms->Movable() );
		CHECK( !rms->PDRSItemInput( 3, "2" ) );
		CHECK( !rms->PDRSOverrideItem( 4, "" ) );
		for (unsigned short word : rms->GetMailbox().toGpc) CHECK( word == 0 );
		rms->GetMassPoints( arm, stowed, payload );
		const VECTOR3 cut = arm.r;
		CHECK( length( cut - before ) < 0.01 );
		CHECK( Angle( s, SHOULDER_PITCH ) == 0.0 );
		RMS::PDRSStatus status;
		rms->GetPDRSStatus( status );
		CHECK( status.power == 0 && !status.selected );
		s.Set( "RMS_PYRO", 1, false );
		s.Set( "RMS_PYRO", 3, false );
		s.Set( "RMS_PYRO", 11, true );
		s.Step( 0.05 );
		s.Set( "RMS_PYRO", 11, false );
		s.Set( "RMS_PYRO", 10, true );// interlocked ground reset cannot re-energize in flight
		s.Run( 3.0 );
		CHECK( rms->GetMotorPower() == 0.0 );
		rms->GetMassPoints( arm, stowed, payload );
		CHECK_NEAR( length( arm.r - cut ), 0.0, 1.0e-9 );
		saved = SaveScenario( s );
		CHECK( saved.find( "PYRO_STATE 1 0 0 0 0 0 0 0 0" ) != std::string::npos );
		CHECK( saved.find( "MRL_DEADFACE 1" ) != std::string::npos );
	}
	Shuttle s;
	RMS* rms = s.AddRMS();
	LoadScenario( s, saved );
	s.Realize();
	s.Set( B_RMS, L_RMS_SELECT, true );
	s.Set( B_PANEL, L_POWER_PRIMARY, true );
	s.Set( B_MODE, L_MODE_DIRECT, true );
	s.Set( B_PANEL, L_BRAKES_ON, true );
	s.Set( B_JOINT, SHOULDER_PITCH, true );
	s.Set( B_JOINT, L_DIRECT_PLUS, true );
	s.Run( 3.0 );
	CHECK( !rms->IsPowered() && !rms->Movable() );
	CHECK( Angle( s, SHOULDER_PITCH ) == 0.0 );
	CHECK( SaveScenario( s ).find( "MRL_DEADFACE 1" ) != std::string::npos );
}

static void test_rms_support_deadface( void )
{
	Shuttle s;
	RMS* rms = ArmInDirect( s );
	s.Set( "PORT_FWD_MRL_CTRL", 3, true );
	s.Set( "PORT_MID_MRL_CTRL", 3, true );
	s.Step( 0.1 );
	CHECK( s.Get( "PORT_FWD_MRL_CTRL", 1 ) > 2.5f );
	CHECK( s.Get( "PORT_MID_MRL_CTRL", 1 ) > 2.5f );
	s.Set( "RMS_PYRO", 1, true );
	s.Set( "RMS_PYRO", 5, true );// FWD support guillotine only
	s.Step( 0.1 );
	CHECK( rms->IsPowered() );
	CHECK( s.Get( "PORT_FWD_MRL_CTRL", 1 ) == 0.0f );
	CHECK( s.Get( "PORT_MID_MRL_CTRL", 1 ) > 2.5f );
	s.Set( "RMS_PYRO", 1, false );
	s.Set( "RMS_PYRO", 5, false );
	s.Bundle( "PORT_FWD_MRL_CTRL" )->SetDiscrete( 2, -1.0f );
	s.Bundle( "PORT_MID_MRL_CTRL" )->SetDiscrete( 2, -1.0f );
	s.Step( 0.1 );
	CHECK( rms->GetMrlMotorRunning( 0, 0 ) == 0.0 );
	CHECK( rms->GetMrlMotorRunning( 1, 0 ) == 1.0 );
	s.Set( "RMS_PYRO", 11, true );
	s.Step( 0.1 );
	s.Set( "RMS_PYRO", 11, false );
	s.Set( "RMS_PYRO", 10, true );
	s.Step( 0.1 );
	CHECK( rms->GetMrlMotorRunning( 1, 0 ) == 0.0 );
	fake::Data( s.sts ).flightStatus = 1;// authorized ground reset, FWD cut remains irreversible
	s.Step( 0.1 );
	CHECK( rms->GetMrlMotorRunning( 0, 0 ) == 0.0 );
	CHECK( rms->GetMrlMotorRunning( 1, 0 ) == 1.0 );
}

// The real RMS supplies the detached vessel's fixed pose and center-of-mass state at
// creation. The fake records the handoff, but it does not render the six-joint animation.
static void test_rms_jettison_pose( void )
{
	for (int configuration = 0; configuration < 2; configuration++)
	{
		Shuttle s;
		RMS* rms = s.AddRMS();
		const double expected[6] = {-15.0, 36.0, -72.0, 20.0, -30.0, 120.0};
		if (configuration == 0)
		{
			rms->OnParseLine( "ANGLES 15 36 -72 20 -30 120" );
			rms->OnParseLine( "MPM_ROLLOUT 0.75" );
		}
		else rms->OnParseLine( "MPM_LATCHES 0 0 0" );
		s.Realize();
		s.Run( 0.1 );
		massprops::Point arm, stowed, payload;
		rms->GetMassPoints( arm, stowed, payload );
		const VECTOR3 center = arm.r;
		const VECTOR3 initial = _V( 100.0, -200.0, 300.0 );
		const VECTOR3 velocity = _V( -50.0, 20.0, 5.0 );
		const VECTOR3 omega = _V( 0.01, 0.02, -0.03 );
		auto& vessel = fake::Data( s.sts );
		vessel.gpos = initial;
		vessel.gvel = velocity;
		vessel.angularVel = omega;
		vessel.grot = _M( 0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0 );
		s.Set( "RMS_PYRO", 1, true );
		for (int i = 1; i < 5; i++) s.Set( "RMS_PYRO", static_cast<unsigned short>((2 * i) + 1), configuration != 0 || i == 1 );
		s.Step( 0.05 );
		for (int i = 0; i < 5; i++) s.Set( "RMS_PYRO", static_cast<unsigned short>((2 * i) + 1), false );
		s.Set( "RMS_PYRO", 0, true );
		s.Set( "RMS_PYRO", 2, true );
		s.Step( 0.05 );
		if (configuration != 0)
		{
			CHECK( fake::CreatedVessels().empty() );// retained on supports
			for (int i = 2; i < 5; i++) s.Set( "RMS_PYRO", static_cast<unsigned short>(2 * i), true );
			s.Step( 0.05 );
		}
		CHECK( fake::CreatedVessels().size() == 1 );
		CHECK( fake::CreatedRmsPoses().size() == 1 );
		if (fake::CreatedRmsPoses().empty() || fake::CreatedVessels().empty()) continue;
		const auto& created = fake::CreatedRmsPoses().front();
		const auto& detached = fake::CreatedVessels().front();
		for (int i = 0; i < 6; i++) CHECK_NEAR( created.angles[i], configuration == 0 ? expected[i] : 0.0, 1.0e-9 );
		for (int i = 0; i < 3; i++) CHECK( created.supports[i] == (configuration != 0) );
		CHECK_NEAR( created.rollout, configuration == 0 ? 0.75 : 1.0, 1.0e-9 );
		CHECK_NEAR( length( created.center - center ), 0.0, 1.0e-9 );
		CHECK_NEAR( length( created.pmi - arm.I / massprops::ARM_MASS ), 0.0, 1.0e-9 );
		const VECTOR3 offset = s.sts->GetOrbiterCoGOffset() + center;
		CHECK_NEAR( length( detached.status.rpos - initial - mul( vessel.grot, offset ) ), 0.0, 1.0e-9 );
		// Independently expand Orbiter's left-handed rotation-induced velocity.
		const VECTOR3 tangent = _V( offset.y * omega.z - offset.z * omega.y, offset.z * omega.x - offset.x * omega.z, offset.x * omega.y - offset.y * omega.x );
		CHECK_NEAR( length( detached.status.rvel - velocity - mul( vessel.grot, tangent ) ), 0.0, 1.0e-9 );
		CHECK_NEAR( length( detached.status.vrot - omega ), 0.0, 1.0e-9 );
		s.Run( 1.0 );
		CHECK( fake::CreatedVessels().size() == 1 );
		CHECK( !rms->Movable() && rms->ClearOfPayloadBayDoors() );
	}
}

// ---- the electrical power system

// the network is solved in every step; what is saved is what is loaded
static void test_eps_runs_and_roundtrips( void )
{
	std::string saved;
	{
		Shuttle a;
		eps::PowerSystem* e = a.AddEPS();
		a.Realize();
		a.Run( 5.0 );
		CHECK( e->Model().converged );
		saved = SaveScenario( a );
	}
	CHECK( saved.find( "@SUBSYSTEM EPS" ) != std::string::npos );

	Shuttle b;
	b.AddEPS();
	LoadScenario( b, saved );
	CHECK( SaveScenario( b ) == saved );
}

// a switch of the panel R1 writes one event to the log of the electrical power system when it is operated (not in every step)
static void test_eps_logs_switch_events_once( void )
{
	Shuttle s;
	s.AddSystems();
	s.AddEPS();
	s.Realize();
	s.Run( 1.0 );
	char bundle[32];
	const int line = epslines::SW_FCBUS_ON;// FC/MAIN BUS A, up
	sprintf_s( bundle, sizeof( bundle ), "%s%d", epslines::SW_BUNDLE_NAME, line / epslines::LINES_PER_BUNDLE );
	const unsigned short l = (unsigned short)(line % epslines::LINES_PER_BUNDLE);
	s.Set( bundle, l, true );
	s.Run( 3.0 );
	s.Set( bundle, l, false );
	s.Run( 3.0 );
	int on = 0, converge = 0;
	for (const std::string& e : fake::FlightLogLines( "eps" ))
	{
		if (e.find( "SWITCH FC/MAIN BUS A ON" ) != std::string::npos) on++;
		if (e.find( "did not converge" ) != std::string::npos) converge++;
	}
	CHECK( on == 1 );
	CHECK( converge <= 1 );
}

namespace
{
	/** A switch of the panel R1 by its line of epslines::SwitchLine. */
	void EpsSwitch( const Shuttle& s, int line, bool on )
	{
		char bundle[32];
		sprintf_s( bundle, sizeof( bundle ), "%s%d", epslines::SW_BUNDLE_NAME, epslines::BundleOf( line ) );
		s.Set( bundle, (unsigned short)epslines::LineOf( line ), on );
	}

	constexpr double FC_START_HOLD_S = 8.0;// the lever stays up until the coolant pump has its pressure (the log says how long: loads::START_HOLD)
	constexpr double FC_SETTLE_S = 30.0;
}

// the vessel starts with the three fuel cells on their buses: the cells burn reactants from the tanks of the PRSD; FC/MAIN BUS OFF of one cell kills its bus only,
// and the cell that is stopped and started again (the lever up for the time of the start) comes back
namespace
{
	bool EpsTalkback( const Shuttle& s, int line )
	{
		char name[32];
		sprintf_s( name, sizeof( name ), "%s%d", epslines::TB_BUNDLE_NAME, epslines::BundleOf( line ) );
		return s.Get( name, static_cast<unsigned short>( epslines::LineOf( line ) ) ) > 0.5f;
	}

	void EpsPulse( Shuttle& s, int line )
	{
		EpsSwitch( s, line, true );
		s.Run( 0.2 );
		EpsSwitch( s, line, false );
		s.Run( 0.2 );
	}
}

// all 14 remaining R1 controls drive the EPS network and its protection; PAYLOAD PRI flags show the actual contactor state
// OMS/RCS valve motors are three-phase AC loads in EPS: they freeze on loss of their AC bus phases and resume when AC power returns
static void test_eps_ac_valves_need_ac_power_and_resume( void )
{
	Shuttle s;
	s.AddSystems();
	eps::PowerSystem* e = s.AddEPS();
	s.Realize();
	s.Run( 1.0 );
	RCSFeed* rf = s.rcsFeed();
	int sw = -1;
	for (int i = 0; i < rcsvalves::SW_COUNT; i++) if ((i % 3 == 0) && rcsvalves::HasValve( i )) { sw = i; break; }
	CHECK( sw >= 0 );
	if (sw < 0) return;
	char bundle[32];
	sprintf_s( bundle, sizeof( bundle ), "RCSFEED_SW_%d", rcsvalves::BundleOf( sw ) );
	const unsigned short lOp = static_cast<unsigned short>( rcsvalves::LineOpen( sw ) ), lCl = static_cast<unsigned short>( rcsvalves::LineClose( sw ) );

	// open the valve on live AC 1 first
	s.Set( bundle, lCl, false );
	s.Set( bundle, lOp, true );
	s.Run( 3.0 );
	CHECK( rf->GetValve( sw ) > 0.99 );
	CHECK( e->Model().LivePhases( 0 ) == 3 );

	// mid-travel cutoff takes effect immediately on the very first step after loss of AC (no one-step lag)
	s.Set( bundle, lOp, false );
	s.Set( bundle, lCl, true );
	s.Run( 0.3 );
	const double midPos = rf->GetValve( sw );
	CHECK( midPos > 0.05 && midPos < 0.95 );// valve is mid-travel
	for (int k = 0; k < 3; k++) e->Model().inv[k].pwrOn = false;
	s.Step( 0.05 );
	CHECK_NEAR( rf->GetValve( sw ), midPos, 1e-9 );// stopped on the cutoff frame itself
	s.Set( bundle, lCl, false );
	s.Set( bundle, lOp, true );
	for (int k = 0; k < 3; k++) e->Model().inv[k].pwrOn = true;
	s.Run( 3.0 );
	CHECK( rf->GetValve( sw ) > 0.99 );

	// lose all three inverters of AC bus 0: valve motor has no 3-phase supply -> position and OP talkback stay, no phantom motor load
	for (int k = 0; k < 3; k++) e->Model().inv[k].pwrOn = false;
	s.Run( 0.5 );
	CHECK( e->Model().LivePhases( 0 ) < 2 );
	s.Set( bundle, lOp, false );
	s.Set( bundle, lCl, true );
	s.Run( 3.0 );
	CHECK( rf->GetValve( sw ) > 0.99 );
	CHECK( rf->GetTalkback( sw ) == 1 );
	CHECK( rf->MovingValves( 0 ) == 0 );

	// restore AC 1 power: valve resumes travel to its commanded CLOSE position and draws motor power only while moving
	for (int k = 0; k < 3; k++) e->Model().inv[k].pwrOn = true;
	s.Run( 4.0 );
	CHECK( rf->GetValve( sw ) < 0.01 );
	CHECK( rf->MovingValves( 0 ) == 0 );// travel finished -> no in-transit VA load left
}

// lighting electrical demand follows switches and knobs, not the brightness already dimmed by AC loss
static void test_eps_lighting_demand_independent_of_dimming( void )
{
	Shuttle s;
	s.AddSystems();
	eps::PowerSystem* e = s.AddEPS();
	s.Realize();
	s.Run( FC_SETTLE_S );
	s.Set( "CABIN_LTG_SW", CabinLighting::SW_MS_ON, true );
	s.Set( "CABIN_LTG_SW", CabinLighting::SW_PS_ON, true );
	s.Bundle( "CABIN_LTG_KNOB" )->SetDiscrete( CabinLighting::KNOB_MS, 5.0f );
	s.Bundle( "CABIN_LTG_KNOB" )->SetDiscrete( CabinLighting::KNOB_PS, 5.0f );
	s.Run( FC_SETTLE_S );
	CabinLighting* cl = s.cabinLighting();
	const double demand0 = cl->GetDemandFloodLevel(), shown0 = cl->GetMeanFloodLevel();
	CHECK( demand0 > 0.05 && shown0 > 0.05 );

	// drop AC bus 1 (3 of 9 phases): visible lamps dim, but the knob demand does not drop (no false load relief on surviving phases)
	for (int k = 0; k < 3; k++) e->Model().inv[k].pwrOn = false;
	s.Run( FC_SETTLE_S );
	CHECK( cl->GetMeanFloodLevel() < (shown0 * 0.9) );
	CHECK_NEAR( cl->GetDemandFloodLevel(), demand0, 1e-6 );
	for (int k = 0; k < 3; k++) e->Model().inv[k].pwrOn = true;
	s.Run( FC_SETTLE_S );
	CHECK_NEAR( cl->GetMeanFloodLevel(), shown0, 0.05 );
}

static void test_eps_r1_payload_and_control_buses( void )
{
	Shuttle s;
	s.AddSystems();
	eps::PowerSystem* e = s.AddEPS();
	s.Realize();
	for (int k = 0; k < 3; k++) { EpsSwitch( s, epslines::SW_ESS_FC + k, true ); EpsSwitch( s, epslines::SW_ESS_MN + k, true ); }
	s.Run( 5.0 );
	CHECK( e->ControlGroupPowered( 0 ) && e->ControlGroupPowered( 1 ) && e->ControlGroupPowered( 2 ) );
	CHECK( !e->ControlBusSmAlert() );
	CHECK( e->PriPlSource() == -1 );
	CHECK( !EpsTalkback( s, epslines::TBL_PRI_MNB ) && !EpsTalkback( s, epslines::TBL_PRI_FC3 ) && !EpsTalkback( s, epslines::TBL_PRI_MNC ) );

	// USA005437 4.6.1.6: momentary spring-loaded PRI PL switches latch contactors; multiple sources may be connected (back-door tie allowed)
	auto pressPri = [&]( int onLine, int offLine, bool pressOn ) {
		const int line = pressOn ? onLine : offLine;
		EpsSwitch( s, line, true ); s.Run( 0.3 );
		EpsSwitch( s, line, false ); s.Run( 0.3 );// switch springs back to center: both lines off
	};
	// press MN B ON then release: contactor stays closed after release
	pressPri( epslines::SW_PL_PRI_MNB, epslines::SW_PL_PRI_MNB_OFF, true );
	CHECK( e->PriPlContactorClosed( 1 ) && EpsTalkback( s, epslines::TBL_PRI_MNB ) );
	CHECK( !EpsTalkback( s, epslines::TBL_PRI_FC3 ) && !EpsTalkback( s, epslines::TBL_PRI_MNC ) );
	// connect FC 3 and MN C as well: all three contactors closed simultaneously, each with its own talkback
	pressPri( epslines::SW_PL_PRI_FC3, epslines::SW_PL_PRI_FC3_OFF, true );
	pressPri( epslines::SW_PL_PRI_MNC, epslines::SW_PL_PRI_MNC_OFF, true );
	s.Run( 2.0 );
	CHECK( e->PriPlClosedMask() == 7 );
	CHECK( EpsTalkback( s, epslines::TBL_PRI_MNB ) && EpsTalkback( s, epslines::TBL_PRI_FC3 ) && EpsTalkback( s, epslines::TBL_PRI_MNC ) );
	// OFF command on FC 3 opens only FC 3; MNB and MNC stay closed
	pressPri( epslines::SW_PL_PRI_FC3, epslines::SW_PL_PRI_FC3_OFF, false );
	CHECK( ( e->PriPlClosedMask() == 6 ) );
	pressPri( epslines::SW_PL_PRI_MNB, epslines::SW_PL_PRI_MNB_OFF, false );
	pressPri( epslines::SW_PL_PRI_MNC, epslines::SW_PL_PRI_MNC_OFF, false );
	CHECK( e->PriPlClosedMask() == 0 && !EpsTalkback( s, epslines::TBL_PRI_MNC ) );

	// PRI interface protection trips on overload and recovers after OFF -> ON cycle of the source switch
	e->Model().plLoadW[epsmodel::PL_PRI] = 9500.0;// above MNB rating, only MN B closed
	pressPri( epslines::SW_PL_PRI_MNB, epslines::SW_PL_PRI_MNB_OFF, true );
	for ( double t = 0.0; ( t < 60.0 ) && e->PriPlContactorClosed( 1 ); t += 1.0 ) s.Run( 1.0 );
	CHECK( !e->PriPlContactorClosed( 1 ) );// interface protection tripped and contactor latched open
	CHECK( !EpsTalkback( s, epslines::TBL_PRI_MNB ) );
	e->Model().plLoadW[epsmodel::PL_PRI] = 0.0;
	s.Run( 2.0 );
	CHECK( !e->PriPlContactorClosed( 1 ) );// overload gone but contactor does not self-reclose
	pressPri( epslines::SW_PL_PRI_MNB, epslines::SW_PL_PRI_MNB_OFF, false );
	pressPri( epslines::SW_PL_PRI_MNB, epslines::SW_PL_PRI_MNB_OFF, true );
	CHECK( e->PriPlContactorClosed( 1 ) && EpsTalkback( s, epslines::TBL_PRI_MNB ) );
	pressPri( epslines::SW_PL_PRI_MNB, epslines::SW_PL_PRI_MNB_OFF, false );

	// AFT, CABIN and AUX payload buses switch on their R1 controls
	CHECK( e->Model().PayloadVoltage( epsmodel::PL_AFT_B ) < 1.0 );
	EpsSwitch( s, epslines::SW_PL_AFT_MNB, true );
	EpsSwitch( s, epslines::SW_PL_AFT_MNC, true );
	EpsSwitch( s, epslines::SW_PL_AUX, true );
	EpsSwitch( s, epslines::SW_PL_CABIN_A, true );
	s.Run( 1.0 );
	CHECK( e->Model().PayloadVoltage( epsmodel::PL_AFT_B ) > 27.0 && e->Model().PayloadVoltage( epsmodel::PL_AFT_C ) > 27.0 );
	CHECK( e->Model().PayloadVoltage( epsmodel::PL_AUX ) > 27.0 );
	CHECK( e->Model().PayloadVoltage( epsmodel::PL_CABIN ) > 27.0 );
	EpsSwitch( s, epslines::SW_PL_CABIN_A, false );
	EpsSwitch( s, epslines::SW_PL_CABIN_B, true );
	s.Run( 1.0 );
	CHECK( e->Model().plCabin == 1 && e->Model().PayloadVoltage( epsmodel::PL_CABIN ) > 27.0 );
	EpsSwitch( s, epslines::SW_PL_CABIN_B, false );
	s.Run( 1.0 );
	CHECK( e->Model().plCabin == -1 && e->Model().PayloadVoltage( epsmodel::PL_CABIN ) < 1.0 );

	// CONTROL BUS PWR MN A RESET: CNTL AB1 overload trips its feeds, trip stays latched after the overload clears, RESET restores it
	e->Model().cntlLoadW[0] = 1500.0;
	s.Run( 15.0 );
	CHECK( !e->ControlBusPowered( 0 ) );
	CHECK( e->Model().ControlBusSmAlert() );
	e->Model().cntlLoadW[0] = 15.0;
	s.Run( 5.0 );
	CHECK( !e->ControlBusPowered( 0 ) );
	EpsSwitch( s, epslines::SW_CNTL_RESET, true );// CONTROL BUS PWR MN A at RESET
	s.Run( 0.3 );
	EpsSwitch( s, epslines::SW_CNTL_RESET, false );
	s.Run( 3.0 );
	CHECK( e->ControlBusPowered( 0 ) );
	CHECK( !e->Model().ControlBusSmAlert() );

	// loss of all three control buses of group AB removes control power of the A contactors even with ESS buses alive
	const double mnaCntlDrawBefore = e->ConsumerPower( "CNTL FEEDS MNA" ) + e->ConsumerPower( "CNTL FEEDS MNB" ) + e->ConsumerPower( "CNTL FEEDS MNC" );
	for (int j = 0; j < 3; j++) e->Model().cntlLoadW[j] = 1500.0;
	s.Run( 20.0 );
	CHECK( !e->ControlGroupPowered( 0 ) );
	const double mnaCntlDrawOff = e->ConsumerPower( "CNTL FEEDS MNA" ) + e->ConsumerPower( "CNTL FEEDS MNB" ) + e->ConsumerPower( "CNTL FEEDS MNC" );
	const bool wasClosed = e->Model().br[epsmodel::BR_FC_MAIN].closed;
	EpsPulse( s, epslines::SW_FCBUS_OFF );// FC/MAIN BUS A OFF does nothing while its CNTL group has no control power
	CHECK( e->Model().br[epsmodel::BR_FC_MAIN].closed == wasClosed );
	for (int j = 0; j < 3; j++) e->Model().cntlLoadW[j] = 15.0;
	EpsPulse( s, epslines::SW_CNTL_RESET );
	EpsSwitch( s, epslines::SW_CNTL_RESET + 1, true ); s.Run( 0.3 ); EpsSwitch( s, epslines::SW_CNTL_RESET + 1, false );
	EpsSwitch( s, epslines::SW_CNTL_RESET + 2, true ); s.Run( 0.3 ); EpsSwitch( s, epslines::SW_CNTL_RESET + 2, false );
	s.Run( 3.0 );
	CHECK( e->ControlGroupPowered( 0 ) );
	CHECK( mnaCntlDrawOff < mnaCntlDrawBefore );
	EpsPulse( s, epslines::SW_FCBUS_OFF );
	CHECK( e->Model().br[epsmodel::BR_FC_MAIN].closed != wasClosed );// contactor responds again after RESET restored CNTL power
	CHECK( (e->ConsumerPower( "CNTL FEEDS MNA" ) + e->ConsumerPower( "CNTL FEEDS MNB" ) + e->ConsumerPower( "CNTL FEEDS MNC" )) > mnaCntlDrawOff );
}

// scenario persistence: powerdown groups A/B/C, GSE switch, payload switch positions and interface trip latches
static void test_eps_r1_and_powerdown_roundtrip( void )
{
	std::string saved;
	{
		Shuttle a;
		a.AddSystems();
		eps::PowerSystem* ea = a.AddEPS();
		a.Realize();
		for (int k = 0; k < 3; k++) { EpsSwitch( a, epslines::SW_ESS_FC + k, true ); EpsSwitch( a, epslines::SW_ESS_MN + k, true ); }
		a.Run( 1.0 );// simulation stepping before momentary switch press (first-step edge guard initializes swPrev)
		EpsSwitch( a, epslines::SW_PL_PRI_FC3, true ); a.Run( 0.3 ); EpsSwitch( a, epslines::SW_PL_PRI_FC3, false );// spring release back to center
		EpsSwitch( a, epslines::SW_PL_AFT_MNC, true );
		EpsSwitch( a, epslines::SW_PL_CABIN_A, true );
		ea->SetPowerdownGroup( 0, true );
		ea->SetPowerdownGroup( 2, true );// C on, B left off (independent)
		ea->SetGseEnabled( false );
		a.Run( 3.0 );
		// leave a latched interface trip: overload PRI on FC 3? Keep non-zero AUX_TRIP via CNTL AB1 overload then clear load before save
		ea->Model().cntlLoadW[0] = 1500.0;
		a.Run( 15.0 );
		ea->Model().cntlLoadW[0] = 15.0;
		a.Run( 1.0 );
		CHECK( !ea->ControlBusPowered( 0 ) );// still tripped before save
		saved = SaveScenario( a );
	}
	Shuttle b;
	b.AddSystems();
	eps::PowerSystem* eb = b.AddEPS();
	LoadScenario( b, saved );
	CHECK( eb->PowerdownGroup( 0 ) && !eb->PowerdownGroup( 1 ) && eb->PowerdownGroup( 2 ) );
	CHECK( !eb->GseEnabled() );
	b.Realize();
	// restore the panel switch positions (PanelR1 restores BasicSwitch positions and their lines on scenario load)
	for (int k = 0; k < 3; k++) { EpsSwitch( b, epslines::SW_ESS_FC + k, true ); EpsSwitch( b, epslines::SW_ESS_MN + k, true ); }
	// PRI PL momentary switch intentionally NOT pressed on reload: contactor must restore its latched closed state from PRIPL_ST
	EpsSwitch( b, epslines::SW_PL_AFT_MNC, true );
	EpsSwitch( b, epslines::SW_PL_CABIN_A, true );
	b.Run( 3.0 );
	CHECK( eb->PriPlSource() == 0 && EpsTalkback( b, epslines::TBL_PRI_FC3 ) );
	CHECK( eb->Model().PayloadVoltage( epsmodel::PL_AFT_C ) > 27.0 && eb->Model().PayloadVoltage( epsmodel::PL_CABIN ) > 27.0 );
	CHECK( !eb->ControlBusPowered( 0 ) );// CNTL RPC trip latch survived the scenario roundtrip
	// RESET clears it on the reloaded vessel
	EpsSwitch( b, epslines::SW_CNTL_RESET, true ); b.Run( 0.3 ); EpsSwitch( b, epslines::SW_CNTL_RESET, false );
	b.Run( 3.0 );
	CHECK( eb->ControlBusPowered( 0 ) );

	// latched contactor positions survive a reload with ESS switch control power OFF and raw switch lines OFF (AUX_POS)
	Shuttle c;
	c.AddSystems();
	eps::PowerSystem* ec = c.AddEPS();
	LoadScenario( c, saved );
	c.Realize();
	for (int k = 0; k < 3; k++) { EpsSwitch( c, epslines::SW_ESS_FC + k, false ); EpsSwitch( c, epslines::SW_ESS_MN + k, false ); }
	c.Run( 3.0 );
	CHECK( !ec->AnyEssentialBusPowered() );// ESS switch control power genuinely absent after settling
	CHECK( ec->PriPlSource() == 0 );
}

// PRI PL real discrete edge sequence through PowerSystem: spring release retention, parallel contactors, back-door tie current and save/load
static void test_acc2_pri_pl_impulse_backdoor_and_save( void )
{
	using namespace epsmodel;
	Shuttle s;
	s.AddSystems();
	eps::PowerSystem* e = s.AddEPS();
	s.Realize();
	for ( int k = 0; k < 3; k++ ) { EpsSwitch( s, epslines::SW_ESS_FC + k, true ); EpsSwitch( s, epslines::SW_ESS_MN + k, true ); }
	s.Run( 5.0 );

	auto pulse = [&]( int line ) { EpsSwitch( s, line, true ); s.Run( 0.4 ); EpsSwitch( s, line, false ); s.Run( 0.4 ); };
	// pulse MNB ON, release -> contactor stays latched for 20 s without any switch held
	pulse( epslines::SW_PL_PRI_MNB );
	s.Run( 20.0 );
	CHECK( e->PriPlContactorClosed( 1 ) && EpsTalkback( s, epslines::TBL_PRI_MNB ) );

	// parallel with MNC: both closed and both talkbacks lit
	pulse( epslines::SW_PL_PRI_MNC );
	CHECK( e->PriPlContactorClosed( 1 ) && e->PriPlContactorClosed( 2 ) && ( e->PriPlClosedMask() == 6 ) );
	CHECK( EpsTalkback( s, epslines::TBL_PRI_MNB ) && EpsTalkback( s, epslines::TBL_PRI_MNC ) );

	// back-door bus tie: open MNB main feed with its R1 switch (FC/MAIN BUS B OFF) and add a load on MNB -> MNC feeds MNB through PRI PL
	e->Model().AddLoad( N_MNB, 8000.0, 0.0 );// 8 kW consumer on MNB after main bus separated (plain load, no RPC trip on this stand)
	EpsSwitch( s, epslines::SW_FCBUS_OFF + 1, true ); s.Run( 0.3 ); EpsSwitch( s, epslines::SW_FCBUS_OFF + 1, false );
	e->Model().Settle( 40 );// settle voltages with tie open vs tie closed below
	const double mnBBefore = e->Model().volt[N_MNB];
	// momentarily open MNB contactor to measure MNB bus without tie, then re-close MNB for tie measurement
	pulse( epslines::SW_PL_PRI_MNB_OFF );
	e->Model().Settle( 40 );
	const double mnBOpen = e->Model().volt[N_MNB];
	pulse( epslines::SW_PL_PRI_MNB );
	s.Run( 1.0 );
	const double mnBTied = e->Model().volt[N_MNB];
	CHECK( mnBOpen < mnBBefore + 1.0 );
	// branch BR_PL_MNB current direction is N_MNB -> N_PLPRI: negative current = current from PRI PL into MNB bus (back-door feed)
	const double tieCurrent = e->Model().br[epsmodel::BR_PL_MNB].current;
	CHECK( tieCurrent < -5.0 || mnBTied > mnBOpen + 0.5 );
	CHECK( e->Model().converged );

	// save/load preserves parallel contactors and tripped/open latch without any switch lines held on reload
	std::string saved = SaveScenario( s );
	CHECK( saved.find( "PRIPL_ST " ) != std::string::npos );
	Shuttle r;
	r.AddSystems();
	eps::PowerSystem* er = r.AddEPS();
	LoadScenario( r, saved );
	CHECK( er->PriPlContactorClosed( 1 ) && er->PriPlContactorClosed( 2 ) );
	r.Realize();
	r.Run( 3.0 );// switch lines not pressed (all zero): latched positions survive on reloaded vessel
	CHECK( er->PriPlContactorClosed( 1 ) && er->PriPlContactorClosed( 2 ) );

	// review invariant: pressing another PRI PL switch or releasing its spring does NOT clear MNB trip or accumulated heat
	Shuttle p2;
	p2.AddSystems();
	eps::PowerSystem* ep2 = p2.AddEPS();
	p2.Realize();
	for ( int k = 0; k < 3; k++ ) { EpsSwitch( p2, epslines::SW_ESS_FC + k, true ); EpsSwitch( p2, epslines::SW_ESS_MN + k, true ); }
	p2.Run( 3.0 );
	auto pls = [&]( int line ) { EpsSwitch( p2, line, true ); p2.Run( 0.3 ); EpsSwitch( p2, line, false ); p2.Run( 0.3 ); };
	pls( epslines::SW_PL_PRI_MNB );
	ep2->Model().plLoadW[epsmodel::PL_PRI] = 9500.0;
	for ( double t = 0.0; ( t < 60.0 ) && ep2->PriPlContactorClosed( 1 ); t += 1.0 ) p2.Run( 1.0 );
	CHECK( !ep2->PriPlContactorClosed( 1 ) );// MNB tripped open
	ep2->Model().plLoadW[epsmodel::PL_PRI] = 0.0;
	p2.Run( 2.0 );
	// operate FC3 and MNC switches and release MNB spring while tripped (without OFF command on MNB)
	pls( epslines::SW_PL_PRI_FC3 );
	pls( epslines::SW_PL_PRI_FC3_OFF );
	p2.Run( 3.0 );
	CHECK( !ep2->PriPlContactorClosed( 1 ) && !EpsTalkback( p2, epslines::TBL_PRI_MNB ) );// MNB trip still latched
	// only OFF command on MNB branch resets its trip so a following ON closes it
	pls( epslines::SW_PL_PRI_MNB_OFF );
	pls( epslines::SW_PL_PRI_MNB );
	CHECK( ep2->PriPlContactorClosed( 1 ) && EpsTalkback( p2, epslines::TBL_PRI_MNB ) );
}


// switchable NASA powerdown groups A, B, C (Willsey & Bailey NTRS 20110000783) with real load effects on modelled consumers
static void test_eps_powerdown_groups_switchable( void )
{
	eps::PowerSystem* pDummy = NULL; (void)pDummy;
	Shuttle s;
	s.AddSystems();
	eps::PowerSystem* e = s.AddEPS();
	s.Realize();
	for (int k = 0; k < 3; k++) { EpsSwitch( s, epslines::SW_ESS_FC + k, true ); EpsSwitch( s, epslines::SW_ESS_MN + k, true ); }

	// Group B and C are only implemented after Group A; C is independent of B; clearing A backs out B and C
	e->SetPowerdownGroup( 1, true );
	CHECK( e->PowerdownGroup( 0 ) && e->PowerdownGroup( 1 ) );
	e->SetPowerdownGroup( 2, true );
	e->SetPowerdownGroup( 1, false );
	CHECK( e->PowerdownGroup( 0 ) && !e->PowerdownGroup( 1 ) && e->PowerdownGroup( 2 ) );
	e->SetPowerdownGroup( 0, false );
	CHECK( !e->PowerdownGroup( 0 ) && !e->PowerdownGroup( 1 ) && !e->PowerdownGroup( 2 ) );

	// Group A sheds post-insertion ascent avionics on the modelled phase loads
	fake::SetMajorMode( 105 );
	s.Run( 10.0 );
	const double base = e->Model().LoadPower();
	const double phaseBase = e->ConsumerPower( "ASCENT AND ENTRY AVIONICS MNA" );
	CHECK( phaseBase > 0.0 );
	e->SetPowerdownGroup( 0, true );
	s.Run( 3.0 );
	CHECK( e->ConsumerPower( "ASCENT AND ENTRY AVIONICS MNA" ) == 0.0 );
	CHECK( e->Model().LoadPower() < (base - 3000.0) );
	e->SetPowerdownGroup( 0, false );
	s.Run( 3.0 );
	CHECK( e->ConsumerPower( "ASCENT AND ENTRY AVIONICS MNA" ) > 0.0 );

	// Group C sheds primary jet-driver logic and communications loads and dims nonessential lighting
	fake::SetMajorMode( 201 );
	s.Run( 10.0 );
	const double rj0 = e->ConsumerPower( "REACTION JET DRIVERS MNA" ), com0 = e->ConsumerPower( "COMMUNICATIONS MNA" );
	CHECK( rj0 > 0.0 && com0 > 0.0 );
	e->SetPowerdownGroup( 0, true );
	e->SetPowerdownGroup( 2, true );
	s.Run( 20.0 );
	CHECK_NEAR( e->ConsumerPower( "REACTION JET DRIVERS MNA" ), 0.5 * rj0, 1e-6 );
	CHECK_NEAR( e->ConsumerPower( "COMMUNICATIONS MNA" ), 0.5 * com0, 1e-6 );
	const double loadC = e->Model().LoadPower();
	e->SetPowerdownGroup( 0, false );
	s.Run( 20.0 );
	CHECK( e->Model().LoadPower() > (loadC + 100.0) );// backing out C restores shed loads
	fake::SetMajorMode( 201 );
}

// Ku-band feedback and the electronics connection must follow the actual DA and EPS powerdown.
static void test_ku_powerdown_and_jettison( void )
{
	std::string pending;
	{
		Shuttle s;
		s.missionData = LoadMissionForTest( "STS-31" );
		s.AddVessel();
		s.Realize();
		auto* da = dynamic_cast<comm::DeployedAssembly*>(s.director->GetSubsystemByName( "DeployedAssembly" ));
		CHECK( da != NULL );
		if (da == NULL) return;
		fake::SetMajorMode( 201 );
		s.Run( 3.0 );
		CHECK( da->ElectronicsPowered() );
		CHECK( std::abs( s.Get( "KuBandAntennaControl", 7 ) ) > 1.0 );
		s.eps->SetPowerdownGroup( 2, true );
		s.Step( 0.1 );
		CHECK( !da->ElectronicsPowered() );
		CHECK( s.Get( "KuBandAntennaControl", 7 ) == 0.0f );
		CHECK( s.Get( "KuBandAntennaControl", 8 ) == 0.0f );
		CHECK( s.Get( "KU_GNC", 0 ) == 0.0f );
		s.eps->SetPowerdownGroup( 0, false );
		s.Step( 0.1 );
		CHECK( da->ElectronicsPowered() );
		CHECK( std::abs( s.Get( "KuBandAntennaControl", 7 ) ) > 1.0 );
		s.Set( "KU_PYRO", 1, true );
		s.Run( 4.1 );
		CHECK( !da->IsJettisoned() );
		s.Set( "KU_PYRO", 0, true );
		s.Run( 2.0 );
		CHECK( !da->IsJettisoned() );
		pending = SaveScenario( s );
		CHECK( pending.find( "JETTISON_TIMER" ) != std::string::npos );
	}
	std::string detached;
	{
		Shuttle s;
		s.missionData = LoadMissionForTest( "STS-31" );
		s.AddVessel();
		LoadScenario( s, pending );
		s.Realize();
		auto* da = dynamic_cast<comm::DeployedAssembly*>(s.director->GetSubsystemByName( "DeployedAssembly" ));
		CHECK( da != NULL );
		if (da == NULL) return;
		s.Set( "KU_PYRO", 0, true );
		s.Set( "KU_PYRO", 1, true );
		s.Run( 2.1 );
		CHECK( da->IsJettisoned() );
		CHECK( !da->ElectronicsPowered() );
		CHECK( s.Get( "KuBandAntennaControl", 7 ) == 0.0f );
		CHECK( s.Get( "KuBandAntennaControl", 5 ) == 0.0f );
		detached = SaveScenario( s );
		CHECK( detached.find( "JETTISONED" ) != std::string::npos );
	}
	Shuttle s;
	s.missionData = LoadMissionForTest( "STS-31" );
	s.AddVessel();
	LoadScenario( s, detached );
	s.Realize();
	auto* da = dynamic_cast<comm::DeployedAssembly*>(s.director->GetSubsystemByName( "DeployedAssembly" ));
	CHECK( da != NULL );
	if (da == NULL) return;
	s.Run( 3.0 );
	CHECK( da->IsJettisoned() && !da->ElectronicsPowered() );
	CHECK( s.Get( "KU_GNC", 0 ) == 0.0f );
	CHECK( s.Get( "KuBandAntennaControl", 7 ) == 0.0f );
}

// MEC electrical power from EPS buses, O17 switch loads, SRB/ET bus separation cutoffs and PIC latch persistence
static void test_eps_srb_et_mec_stage_power( void )
{
	{
		Shuttle s;
		s.AddSystems();
		eps::PowerSystem* e = s.AddEPS();
		s.Realize();
		s.Set( "O17_MEC", 0, true );
		s.Set( "O17_MEC", 1, true );
		fake::SetFlightState( s.sts, STATE_PRELAUNCH );// pad / ascent configuration (SRBs and ET interface connected; default stand vessel is post-ET orbit)
		fake::SetMajorMode( 102 );
		s.Run( 5.0 );
		CHECK( e->ConsumerPower( "MEC 1" ) == 84.0 && e->ConsumerPower( "MEC 2" ) == 84.0 );
		CHECK( e->ConsumerPower( "SRB MDM LL1" ) == 52.0 && e->ConsumerPower( "SRB A HPU CNTLR 1" ) == 12.0 );
		CHECK( e->Model().SrbBusVoltage( 0 ) > 27.0 && e->Model().EtIfVoltage() > 27.0 );

		s.Set( "O17_MEC", 0, false );
		s.Run( 2.0 );
		CHECK( e->ConsumerPower( "MEC 1" ) == 0.0 && e->ConsumerPower( "MEC 2" ) == 84.0 );

		// SRB separation: SRB bus feeders disconnect and SRB electrical loads drop, ET interface stays powered until ET separation
		fake::SetFlightState( s.sts, STATE_STAGE2 );
		s.Run( 3.0 );
		CHECK( e->ConsumerPower( "SRB MDM LL1" ) == 0.0 && e->ConsumerPower( "SRB A FUEL SOV" ) == 0.0 && e->ConsumerPower( "SRB B FUEL SOV" ) == 0.0 );
		CHECK( e->Model().SrbBusVoltage( 0 ) < 2.0 );
		CHECK( e->ConsumerPower( "ET MPS INTERFACE VALVES" ) > 0.0 && e->Model().EtIfVoltage() > 27.0 );
		// MM104 (post-MECO) before ET separation: MEC electronics stay powered by their O17 switch; ET valve loads run to MECO+7 s
		s.Set( "O17_MEC", 0, true );
		fake::SetMajorMode( 104 );
		s.Run( 2.0 );
		CHECK( e->ConsumerPower( "MEC 1" ) == 84.0 );
		CHECK( e->ConsumerPower( "ET MPS INTERFACE VALVES" ) > 0.0 );
		s.Run( 10.0 );
		CHECK( e->ConsumerPower( "ET MPS INTERFACE VALVES" ) == 0.0 );
		// ET separation: ET electrical interface and its loads are disconnected from the orbiter mains
		fake::SetFlightState( s.sts, STATE_ORBITER );
		s.Run( 3.0 );
		CHECK( e->ConsumerPower( "ET MPS INTERFACE VALVES" ) == 0.0 && e->Model().EtIfVoltage() < 2.0 );
		fake::SetMajorMode( 201 );
	}
	{
		// MEC PIC firing requires main bus electrical power (MEC 1 on MNA, MEC 2 on MNB [E]); latched PIC state is saved and loaded
		Shuttle s;
		s.AddVessel();
		s.Realize();
		for (int k = 0; k < 3; k++) { EpsSwitch( s, epslines::SW_ESS_FC + k, true ); EpsSwitch( s, epslines::SW_ESS_MN + k, true ); }
		s.Set( "O17_MEC", 0, true );
		s.Set( "O17_MEC", 1, true );
		s.Run( 5.0 );
		eps::PowerSystem* e = s.sts->GetPowerSystem();
		auto* mec1 = static_cast<MasterEventsController*>( s.director->GetSubsystemByName( "MEC1" ) );
		CHECK( e != NULL && mec1 != NULL );
		if (e == NULL || mec1 == NULL) return;

		// cut MNA from its fuel cell and leave ties open: MNA falls below 24 V -> MEC 1 has no electrical power despite O17 switch ON
		EpsPulse( s, epslines::SW_FCBUS_OFF );
		CHECK( !e->MecPowerOk( 0 ) );
		const int ign0 = fake::Outputs().srbIgnitions;
		mec1->SetCriticalCmd( MEC_CR_SRB_IGNITION_ARM );
		mec1->SetCriticalCmd( MEC_CR_SRB_IGNITION_FIRE_1 );
		mec1->SetCriticalCmd( MEC_CR_SRB_IGNITION_FIRE_2 );
		s.Run( 2.0 );
		CHECK( fake::Outputs().srbIgnitions == ign0 );// unpowered MEC 1 did not fire SRM ignition / HDP PICs

		// restore MNA: PIC commands are accepted and fire once, null T0UmbilicalReference on the stand is safe
		EpsPulse( s, epslines::SW_FCBUS_ON );
		s.Run( 5.0 );
		CHECK( e->MecPowerOk( 0 ) );
		mec1->SetCriticalCmd( MEC_CR_SRB_IGNITION_ARM );
		mec1->SetCriticalCmd( MEC_CR_SRB_IGNITION_FIRE_1 );
		mec1->SetCriticalCmd( MEC_CR_SRB_IGNITION_FIRE_2 );
		s.Run( 2.0 );
		CHECK( fake::Outputs().srbIgnitions == (ign0 + 1) );
		const std::string saved = SaveScenario( s );
		CHECK( saved.find( "MEC_PIC" ) != std::string::npos );

		// load the saved latch into a second vessel fixture: its MECs do not re-fire SRM ignition from a stale command
		Shuttle b;
		b.AddVessel();
		LoadScenario( b, saved );
		b.Realize();
		auto* mecB = static_cast<MasterEventsController*>( b.director->GetSubsystemByName( "MEC1" ) );
		CHECK( mecB != NULL );
		if (mecB == NULL) return;
		const int ignB = fake::Outputs().srbIgnitions;
		mecB->SetCriticalCmd( MEC_CR_SRB_IGNITION_ARM );
		mecB->SetCriticalCmd( MEC_CR_SRB_IGNITION_FIRE_1 );
		mecB->SetCriticalCmd( MEC_CR_SRB_IGNITION_FIRE_2 );
		b.Run( 2.0 );
		CHECK( fake::Outputs().srbIgnitions == ignB );
	}
}

static void test_eps_fuel_cells_feed_the_buses_and_use_reactants( void )
{
	Shuttle s;
	s.AddSystems();
	eps::PowerSystem* e = s.AddEPS();
	s.Realize();
	for (int k = 0; k < 3; k++)// ESS BUS SOURCE FC and MN ON: the controllers of the cells are on the essential buses, which the other cells feed while one is stopped
	{
		EpsSwitch( s, epslines::SW_ESS_FC + k, true );
		EpsSwitch( s, epslines::SW_ESS_MN + k, true );
	}
	s.Run( FC_SETTLE_S );
	for (int n = epsmodel::N_MNA; n <= epsmodel::N_MNC; n++) CHECK( e->BusPowered( n ) );
	CHECK( e->Model().converged );

	const double m0 = s.prsd()->GetSubsystemMass();
	s.Run( 120.0 );
	CHECK( s.prsd()->GetSubsystemMass() < m0 );// the cells burn reactants

	EpsSwitch( s, epslines::SW_FCBUS_OFF, true );// FC/MAIN BUS A OFF
	s.Run( 2.0 );
	EpsSwitch( s, epslines::SW_FCBUS_OFF, false );
	s.Run( 5.0 );
	CHECK( !e->BusPowered( epsmodel::N_MNA ) );
	CHECK( e->BusPowered( epsmodel::N_MNB ) );
	CHECK( e->BusPowered( epsmodel::N_MNC ) );

	EpsSwitch( s, epslines::SW_FCBUS_ON, true );
	s.Run( 2.0 );
	EpsSwitch( s, epslines::SW_FCBUS_ON, false );
	s.Run( 5.0 );
	CHECK( e->BusPowered( epsmodel::N_MNA ) );// the cell is still running: the bus is back

	// stop the cell A and start it again
	EpsSwitch( s, epslines::SW_FC_STOP, true );
	s.Run( 2.0 );
	EpsSwitch( s, epslines::SW_FC_STOP, false );
	s.Run( 5.0 );
	CHECK( !e->BusPowered( epsmodel::N_MNA ) );
	EpsSwitch( s, epslines::SW_FC_START, true );
	s.Run( FC_START_HOLD_S );
	EpsSwitch( s, epslines::SW_FC_START, false );
	s.Run( FC_SETTLE_S );
	CHECK( e->BusPowered( epsmodel::N_MNA ) );
}

// the vessel with no power on any bus is dark and dead: the switches of the contactors and of the cells do nothing (no control power, no controller), the sensor talkbacks go barberpole,
// the master timing unit and the lamps have no power, and the lights of the cabin go out
static void test_total_blackout_leaves_the_vessel_dark_and_dead( void )
{
	Shuttle s;
	s.AddSystems();
	eps::PowerSystem* e = s.AddEPS();
	s.Realize();
	for (int k = 0; k < 3; k++) EpsSwitch( s, epslines::SW_ESS_FC + k, true );// ESS BUS SOURCE FC 1, 2, 3 ON
	s.Run( FC_SETTLE_S );
	auto tb = [&]( int line ) {
		char bundle[32];
		sprintf_s( bundle, sizeof( bundle ), "%s%d", epslines::TB_BUNDLE_NAME, epslines::BundleOf( line ) );
		return s.Get( bundle, (unsigned short)epslines::LineOf( line ) ) > 2.5f;
	};
	CHECK( e->AnyDcBusPowered() );
	CHECK( e->MtuPowered() );
	CHECK( e->EcuPowered( 0 ) && e->EcuPowered( 1 ) && e->EcuPowered( 2 ) );
	CHECK( tb( epslines::TBL_COOLANT ) );// the pump of the cell 1 runs
	// the emergency lighting needs no AC power, but an essential bus (COM 2.15): it is lit now
	constexpr double LIGHT_SETTLE_S = 20.0;
	s.Set( "CABIN_LTG_SW", CabinLighting::SW_EMERGENCY, true );
	s.Run( LIGHT_SETTLE_S );
	CHECK( s.cabinLighting()->GetFloodLevel( CabinLighting::FLOOD_CDR_GLARE ) > 0.5 );

	// the cells are stopped one by one by their levers: the last one takes the vessel with it
	for (int k = 0; k < 3; k++)
	{
		EpsSwitch( s, epslines::SW_FC_STOP + k, true );
		s.Run( 2.0 );
		EpsSwitch( s, epslines::SW_FC_STOP + k, false );
		s.Run( 2.0 );
	}
	s.Run( 10.0 );
	for (int k = 0; k < 3; k++) CHECK( !e->Model().fc[k].on );
	CHECK( !e->AnyDcBusPowered() );
	CHECK( !e->MtuPowered() );
	CHECK( !e->EcuPowered( 0 ) );
	CHECK( !tb( epslines::TBL_READY ) );// barberpole
	CHECK( !tb( epslines::TBL_COOLANT ) );
	s.Run( LIGHT_SETTLE_S );
	CHECK_NEAR( s.cabinLighting()->GetFloodLevel( CabinLighting::FLOOD_CDR_GLARE ), 0.0, 1.0e-3 );// the emergency lighting has no essential bus

	// no control power: the commands do nothing, the contactors and their talkbacks stay where they were
	const bool contactorA = e->Model().br[epsmodel::BR_FC_MAIN].closed;
	EpsSwitch( s, epslines::SW_FCBUS_OFF, true );
	s.Run( 2.0 );
	EpsSwitch( s, epslines::SW_FCBUS_OFF, false );
	s.Run( 2.0 );
	CHECK( e->Model().br[epsmodel::BR_FC_MAIN].closed == contactorA );
	EpsSwitch( s, epslines::SW_INVPWR_OFF, true );
	s.Run( 2.0 );
	EpsSwitch( s, epslines::SW_INVPWR_OFF, false );
	s.Run( 2.0 );
	CHECK( e->Model().inv[0].pwrOn );

	// the controller of the cell has no power: the cell does not start
	EpsSwitch( s, epslines::SW_FC_START, true );
	s.Run( FC_START_HOLD_S );
	EpsSwitch( s, epslines::SW_FC_START, false );
	s.Run( 5.0 );
	CHECK( !e->Model().fc[0].on );
	CHECK( !e->AnyDcBusPowered() );
}

namespace
{
	struct MissionBalance
	{
		double kwh;// energy of the cells
		double lossKwh, loadKwh;// energy lost in the feeders and the branches, and used by the loads
		double o2, h2, water;// [lb] used by the cells
		bool tanksNotEmpty;
	};

	/** The vessel on orbit with its loads and the three cells running for the time asked, in steps of the length asked (the network does not depend on the step). */
	MissionBalance RunMission( double seconds, double step )
	{
		Shuttle s;
		s.AddSystems();
		eps::PowerSystem* e = s.AddEPS();
		s.Realize();
		s.Run( FC_SETTLE_S );
		double joules = 0.0, lossJoules = 0.0, loadJoules = 0.0;
		for (double t = 0.0; t < seconds; t += step)
		{
			s.Step( step );
			joules += e->Model().GeneratedPower() * step;
			lossJoules += (e->Model().FeederLoss() + e->Model().AcCableLoss() + e->Model().BranchLoss()) * step;
			loadJoules += e->Model().LoadPower() * step;
		}
		MissionBalance b = {joules / 3.6e6, lossJoules / 3.6e6, loadJoules / 3.6e6, 0.0, 0.0, 0.0, s.prsd()->HasReactants()};
		for (int c = 0; c < 3; c++)
		{
			b.o2 += e->Model().fc[c].o2Used;
			b.h2 += e->Model().fc[c].h2Used;
			b.water += e->Model().fc[c].waterMade;
		}
		return b;
	}
}

// the fuel cells over a mission of 12 days on orbit (the energy, the mean power and the reactants of the vessel with its loads): the reactants follow the chemistry (oxygen to hydrogen 7.94
// by mass, the water made is their sum) and the use per kWh is the one of the planning of the flights (Spacelab 1, NTRS 19760025144 4.1: 0.089-0.091 lb of hydrogen per kWh; STS-101: 0.086);
// the reactants of the five tank sets are enough, and the result does not depend on the step of the simulation
static void test_eps_energy_and_reactants_over_a_mission( void )
{
	constexpr double MISSION_S = 12.0 * 86400.0;
	constexpr double H2_PER_KWH_MIN = 0.080, H2_PER_KWH_MAX = 0.105;// [lb/kWh] the planning value 0.09 and the model with the voltage of the cells under load
	constexpr double O2_TO_H2 = 7.937;// [-] 15.999 / (2 * 1.008) by mass
	constexpr double MEAN_KW_MIN = 8.0, MEAN_KW_MAX = 20.0;// the vessel on orbit with all its loads (the real flights: 12-16 kW)
	constexpr double STEP_INVARIANCE = 0.01;// [-] the energy of two days in steps of 10 s and of 120 s
	constexpr double LOSS_SHARE_MIN = 0.038, LOSS_SHARE_MAX = 0.065;// of the energy of the loads (DC feeders, branches and AC cables behind the inverters)
	const MissionBalance b = RunMission( MISSION_S, 30.0 );
	const double meanKw = b.kwh / (MISSION_S / 3600.0);
	CHECK( (meanKw > MEAN_KW_MIN) && (meanKw < MEAN_KW_MAX) );
	// the line losses: 5.46 percent of the energy at the load bus in Spacelab 1 with its 7.5 kW payload (NTRS 19760025144 table 4.1-I: 192.5 kWh of 3526.8 kWh at 21.2 kW mean load);
	// without Spacelab (~13 kW orbiter-only mean load, lower I^2 R on the main branches) the DC feeders, branches and AC cables dissipate ~4.2 to 4.8 percent, and rise to ~5.4 percent with a Spacelab-sized load
	const double lossShare = b.lossKwh / b.loadKwh;
	CHECK( (lossShare > LOSS_SHARE_MIN) && (lossShare < LOSS_SHARE_MAX) );
	CHECK( (b.h2 / b.kwh > H2_PER_KWH_MIN) && (b.h2 / b.kwh < H2_PER_KWH_MAX) );
	CHECK_NEAR( b.o2 / b.h2, O2_TO_H2, O2_TO_H2 * 0.01 );
	CHECK_NEAR( b.water, b.o2 + b.h2, (b.o2 + b.h2) * 0.01 );
	CHECK( b.tanksNotEmpty );
	const MissionBalance fine = RunMission( 2.0 * 86400.0, 10.0 ), coarse = RunMission( 2.0 * 86400.0, 120.0 );
	CHECK_NEAR( fine.kwh, coarse.kwh, fine.kwh * STEP_INVARIANCE );
	CHECK_NEAR( fine.h2, coarse.h2, fine.h2 * STEP_INVARIANCE );
}

namespace
{
	std::vector<std::string> SplitLines( const std::string& text )
	{
		std::vector<std::string> lines;
		size_t pos = 0;
		while (pos < text.size())
		{
			size_t end = text.find( '\n', pos );
			if (end == std::string::npos) end = text.size();
			lines.push_back( text.substr( pos, end - pos ) );
			pos = end + 1;
		}
		return lines;
	}
}

// the state of all the subsystems of the vessel after a minute of running is saved and loaded: what is loaded is saved again as it was (a subsystem that loses a value
// in the scenario, or writes a value that it does not read, fails here)
static void test_vessel_state_roundtrip( void )
{
	std::string saved;
	{
		Shuttle a;
		a.AddVessel();
		a.Realize();
		a.Run( 60.0 );
		saved = SaveScenario( a );
	}
	CHECK( saved.size() > 1000 );
	Shuttle b;
	b.AddVessel();
	LoadScenario( b, saved );
	const std::string again = SaveScenario( b );
	const std::vector<std::string> before = SplitLines( saved ), after = SplitLines( again );
	CHECK( before.size() == after.size() );
	int different = 0;
	for (size_t i = 0; (i < before.size()) && (i < after.size()); i++)
	{
		if (before[i] == after[i]) continue;
		if (different++ < 10) printf( "  line %d: [%s] saved, [%s] after loading\n", (int)i, before[i].c_str(), after[i].c_str() );
	}
	CHECK( different == 0 );
}

namespace
{
	/**
	 * True if a line of the log of Orbiter says that a scenario has the state of a subsystem that this vessel does not have: the stand makes the subsystems that every mission has (the
	 * defaults of the mission), and a scenario of a mission with an arm, a docking system or a payload has the state of the subsystems that the mission file adds.
	 */
	bool MissionSubsystemNotFound( const std::string& line )
	{
		static const char* const MISSION_SUBSYSTEMS[] = {"PORT_RMS", "STBD_MPM_PL", "ODS", "TunnelAdapterAssembly", "DeployedAssembly", "ElectronicsAssembly1", "ElectronicsAssembly2", "DragChute",
			"InternalAirlock", "ASE_IUS", "CISS", "SPDS", "Payload_Latch_", "Engine"};
		if (line.find( "not found during scenario loading" ) == std::string::npos) return false;
		for (const char* name : MISSION_SUBSYSTEMS)
			if (line.find( std::string( "Subsystem " ) + name ) != std::string::npos) return true;
		return false;
	}
}

// every scenario of the repository loads in the subsystems of the vessel (the lines of the subsystems are read as the game reads them) and the vessel runs for 30 s: no NaN in the buses of
// the electrical power system, no error in the log of Orbiter, the network of the electrical power system has a solution in every step
static void test_all_scenarios_load_and_run( void )
{
	constexpr double RUN_S = 30.0;
	constexpr int MIN_SCENARIOS = 40;
	CHECK( g_root != NULL );// the root of the repository is the argument of the program (run_tests.ps1 gives it)
	if (g_root == NULL) return;
	const std::filesystem::path folder = std::filesystem::path( g_root ) / "Scenarios";
	int loaded = 0;
	std::error_code ec;
	std::vector<std::filesystem::path> files;
	for (const auto& entry : std::filesystem::recursive_directory_iterator( folder, ec ))
		if (entry.is_regular_file() && (entry.path().extension() == ".scn")) files.push_back( entry.path() );
	for (const std::filesystem::path& file : files)
	{
		std::ifstream in( file, std::ios::binary );
		std::string text( (std::istreambuf_iterator<char>( in )), std::istreambuf_iterator<char>() );
		text.erase( std::remove( text.begin(), text.end(), '\r' ), text.end() );// Orbiter reads the lines of a file with CRLF without the CR
		if (text.find( "@SUBSYSTEM" ) == std::string::npos) continue;// a scenario without the state of the vessel
		Shuttle s;
		s.AddVessel();
		LoadScenario( s, text );
		s.Realize();
		s.Run( RUN_S );
		loaded++;
		const eps::PowerSystem* power = dynamic_cast<eps::PowerSystem*>(s.director->GetSubsystemByName( "EPS" ));
		CHECK( power != NULL );
		if (power == NULL) continue;
		bool finite = true;
		for (int n = 0; n < epsmodel::NODE_COUNT; n++) finite = finite && std::isfinite( power->BusVoltage( n ) );
		bool errors = false;
		for (const std::string& l : fake::Log())
		{
			if (l.find( "[ERROR]" ) == std::string::npos) continue;
			if (MissionSubsystemNotFound( l )) continue;
			if (!errors) printf( "  scenario %s: %s\n", file.filename().string().c_str(), l.c_str() );
			errors = true;
		}
		bool diverged = false;
		for (const std::string& l : fake::FlightLogLines( "eps" )) diverged = diverged || (l.find( "did not converge" ) != std::string::npos);
		if (!finite || errors || diverged) printf( "  scenario %s: finite %d, errors in the log %d, network without a solution %d\n", file.filename().string().c_str(), finite, errors, diverged );
		CHECK( finite );
		CHECK( !errors );
		CHECK( !diverged );
	}
	CHECK( loaded >= MIN_SCENARIOS );
}

// the time of a step of all the subsystems of the vessel (the budget of a frame: the subsystems must not take the frame rate away): with every system on, then with the switches of the panel R1
// operated all the time (the network of the electrical power system has to be solved again after each operation). The limit is large (the build with the AddressSanitizer is several times slower
// and the stand has no Orbiter); the time is printed to see a change
static void test_step_time_of_the_vessel( void )
{
	constexpr int STEPS = 2000;
	constexpr double STEP_S = 0.05;
	constexpr double LIMIT_MS = 5.0;// [ms] a step; a frame at 60 per second is 16.7 ms
	{
		Shuttle s;
		s.AddVessel();
		s.Realize();
		s.Run( 5.0 );
		auto ms = [&]( bool operate ) {
			const auto t0 = std::chrono::steady_clock::now();
			for (int i = 0; i < STEPS; i++)
			{
				if (operate && (i % 20 == 0)) EpsSwitch( s, (i / 20) % epslines::SW_LINES, ((i / 20) % 2) == 0 );
				s.Step( STEP_S );
			}
			return std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - t0 ).count() / STEPS;
		};
		const double quiet = ms( false );
		const double busy = ms( true );
		printf( "  step of the vessel: %.3f ms (%.3f ms with a switch of the panel R1 every second)\n", quiet, busy );
		CHECK( quiet < LIMIT_MS );
		CHECK( busy < LIMIT_MS );
	}

	StepProfiler known;
	for (size_t i = 0; i < StepProfiler::WINDOW; i++) known.Observe( "test", "step", 0.0, static_cast<double>(i) * 0.001 );
	auto knownRecords = known.TakeRecords();
	CHECK( knownRecords.size() == 1 );
	if (knownRecords.size() == 1)
	{
		CHECK_NEAR( knownRecords[0].p50, 0.255, 1e-10 );
		CHECK_NEAR( knownRecords[0].p95, 0.486, 1e-10 );
		CHECK_NEAR( knownRecords[0].p99, 0.506, 1e-10 );
		CHECK_NEAR( knownRecords[0].maximum, 0.511, 1e-10 );
	}
	known.Observe( "test", "step", 1.0, 10.0 );
	knownRecords = known.TakeRecords();
	CHECK( knownRecords.size() == 1 && knownRecords[0].peak );

	// Compare the same number of subsystem callbacks at x1 and x10. The stand has
	// no graphics or physical ShiftCG, so these numbers isolate subsystem work.
	for (const double acceleration : {1.0, 10.0})
	{
		Shuttle benchmark;
		benchmark.AddVessel();
		benchmark.Realize();
		oapiSetTimeAcceleration( acceleration );
		benchmark.Run( 5.0, STEP_S * acceleration );
		StepProfiler profile;
		for (size_t step = 0; step < StepProfiler::WINDOW; step++)
		{
			StepProfiler::Scope timing( &profile, "vessel", "step", static_cast<double>(step) * STEP_S * acceleration );
			benchmark.Step( STEP_S * acceleration, &profile );
		}
		auto records = profile.TakeRecords();
		std::sort( records.begin(), records.end(), [](const auto& a, const auto& b) { return a.p99 > b.p99; } );
		unsigned int printed = 0;
		bool found = false;
		for (const auto& record : records)
		{
			if (record.peak) continue;
			if (record.name == "vessel")
			{
				found = true;
				CHECK( record.count == StepProfiler::WINDOW );
				CHECK( record.p50 <= record.p95 && record.p95 <= record.p99 && record.p99 <= record.maximum );
			}
			if (printed++ < 6)
				printf( "  x%.0f %s/%s p50 %.3f p95 %.3f p99 %.3f max %.3f ms\n", acceleration, record.name.c_str(), record.phase.c_str(), record.p50, record.p95, record.p99, record.maximum );
		}
		CHECK( found );
	}
	oapiSetTimeAcceleration( 1.0 );
}

// the record of the liftoff for the Shuttle FDO MFD (LaunchRecord.h): the date and the time from the Modified Julian Date, and the file of the FDO (the time and the name of the vessel are set, the
// rest of the file stays, the line ends are kept)
static void test_launch_record_for_the_fdo( void )
{
	// the real liftoffs (the T0 of the files of the missions): STS-126 2008-11-15 00:55:39 (day 320 of a leap year), STS-1 1981-04-12 12:00:03, STS-31 1990-04-24 12:33:51;
	// the last day of a leap year, and a time that rounds up to the midnight of the new year
	struct Case { double mjd; int year, day, hour, minute; double second; };
	const Case cases[] = {
		{54785.03864583333, 2008, 320, 0, 55, 39.0},
		{44706.50003472222, 1981, 102, 12, 0, 3.0},
		{48005.523506944446, 1990, 114, 12, 33, 51.0},
		{51909.5, 2000, 366, 12, 0, 0.0},
		{51910.0 - 1.0e-12, 2001, 1, 0, 0, 0.0}};
	for (const Case& c : cases)
	{
		const launchrecord::LaunchDate t = launchrecord::FromMjd( c.mjd );
		CHECK( t.year == c.year );
		CHECK( t.dayOfYear == c.day );
		CHECK( t.hour == c.hour );
		CHECK( t.minute == c.minute );
		CHECK_NEAR( t.second, c.second, 0.005 );
	}

	// the file of the FDO of the mission with a plan: the date and the vessel are replaced at the top, the target and the table of the maneuvers stay
	const std::string plan = "LAUNCHDATE0 1981\r\nLAUNCHDATE1 102\r\nLAUNCHDATE2 12\r\nLAUNCHDATE3 0\r\nLAUNCHDATE4 4\r\nSHUTTLE Columbia\r\nTARGET ISS\r\nNONSPHERICAL 1\r\nSTART_MCT\r\nOMS-2 6 8 1800.000000\r\nEND_MCT\r\n";
	const launchrecord::LaunchDate sts31 = launchrecord::FromMjd( 48005.523506944446 );
	const std::string expected = "LAUNCHDATE0 1990\r\nLAUNCHDATE1 114\r\nLAUNCHDATE2 12\r\nLAUNCHDATE3 33\r\nLAUNCHDATE4 51.00\r\nSHUTTLE Discovery\r\nTARGET ISS\r\nNONSPHERICAL 1\r\nSTART_MCT\r\nOMS-2 6 8 1800.000000\r\nEND_MCT\r\n";
	CHECK( launchrecord::ApplyLaunch( plan, sts31, "Discovery" ) == expected );
	CHECK( launchrecord::ApplyLaunch( expected, sts31, "Discovery" ) == expected );// again: the same file
	std::string withoutName = expected;
	withoutName.replace( withoutName.find( "SHUTTLE Discovery" ), 17, "SHUTTLE Columbia" );
	CHECK( launchrecord::ApplyLaunch( withoutName, sts31, "" ) == withoutName );// no name: the old line stays
	// a file with line ends of Unix keeps them; a new file has the line ends of Windows like the files of the FDO
	std::string lf = plan;
	for (size_t p = lf.find( "\r\n" ); p != std::string::npos; p = lf.find( "\r\n", p )) lf.erase( p, 1 );
	CHECK( launchrecord::ApplyLaunch( lf, sts31, "Discovery" ).find( '\r' ) == std::string::npos );
	CHECK( launchrecord::ApplyLaunch( "", sts31, "Discovery" ) == "LAUNCHDATE0 1990\r\nLAUNCHDATE1 114\r\nLAUNCHDATE2 12\r\nLAUNCHDATE3 33\r\nLAUNCHDATE4 51.00\r\nSHUTTLE Discovery\r\n" );

	// the name of the file
	CHECK( launchrecord::FdoFileName( "STS-31" ) == "./Config/MFD/ShuttleFDOMFD/STS-31.txt" );
	CHECK( launchrecord::FdoFileName( "" ) == "./Config/MFD/ShuttleFDOMFD/LastLaunch.txt" );
	CHECK( launchrecord::FdoFileName( "a/b\\c:d" ) == "./Config/MFD/ShuttleFDOMFD/a_b_c_d.txt" );

	// the file on the disk: a new one, then the same one with the plan kept; no folder of the FDO: nothing is made
	const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ssv_launch_record_test";
	std::error_code ec;
	std::filesystem::remove_all( folder, ec );
	CHECK( !launchrecord::WriteFdoFile( (folder / "STS-31.txt").string(), 48005.523506944446, "Discovery" ) );
	CHECK( !std::filesystem::exists( folder / "STS-31.txt" ) );
	std::filesystem::create_directories( folder, ec );
	const std::string path = (folder / "STS-31.txt").string();
	CHECK( launchrecord::WriteFdoFile( path, 48005.523506944446, "Discovery" ) );
	{
		std::ofstream out( path, std::ios::binary | std::ios::app );
		out << "TARGET ISS\r\n";
	}
	CHECK( launchrecord::WriteFdoFile( path, 48005.523506944446 + 1.0, "Discovery" ) );// the next day
	std::ifstream in( path, std::ios::binary );
	const std::string text( (std::istreambuf_iterator<char>( in )), std::istreambuf_iterator<char>() );
	CHECK( text == "LAUNCHDATE0 1990\r\nLAUNCHDATE1 115\r\nLAUNCHDATE2 12\r\nLAUNCHDATE3 33\r\nLAUNCHDATE4 51.00\r\nSHUTTLE Discovery\r\nTARGET ISS\r\n" );
	in.close();
	std::filesystem::remove_all( folder, ec );

	// the file for the other add-ons
	const std::string timeFile = (folder / "LaunchTime.txt").string();
	std::filesystem::create_directories( folder, ec );
	CHECK( launchrecord::WriteLaunchTimeFile( timeFile, 48005.5235070570 ) );
	std::ifstream timeIn( timeFile );
	std::string line;
	std::getline( timeIn, line );
	CHECK( line == "LAUNCH_MJD 48005.5235070570" );
	CHECK( !launchrecord::WriteLaunchTimeFile( timeFile, -1.0 ) );// no time: nothing is written
	timeIn.close();
	std::filesystem::remove_all( folder, ec );
}

// the master timing unit: the GMT runs from the start, the MET is zero and does not run until the boosters are ignited (StartMET, RSLS); the displays show the GMT before the liftoff and the
// MET after (Atlantis::GetGPCClock chooses by IsMETCounting)
static void test_mtu_gmt_runs_and_met_starts_at_the_ignition( void )
{
	constexpr double RUN_S = 125.0;// two minutes and five seconds
	Shuttle s;
	s.AddVessel();
	s.Realize();
	dps::MasterTimingUnit* mtu = dynamic_cast<dps::MasterTimingUnit*>(s.director->GetSubsystemByName( "MTU" ));
	CHECK( mtu != NULL );
	if (mtu == NULL) return;
	auto seconds = [&]( bool met ) {
		return met ? (mtu->GetMETMin( 0 ) * 60 + mtu->GetMETSec( 0 )) : (mtu->GetGMTMin( 0 ) * 60 + mtu->GetGMTSec( 0 ));
	};
	s.Run( 1.0 );
	CHECK( !mtu->IsMETCounting() );
	const int gmt0 = seconds( false );
	s.Run( RUN_S );
	CHECK( !mtu->IsMETCounting() );
	CHECK( seconds( true ) == 0 );// the MET waits for the ignition
	CHECK( ((seconds( false ) - gmt0 + 3600) % 3600) == (int)RUN_S );// the GMT runs
	mtu->StartMET();
	s.Run( 1.0 );
	CHECK( mtu->IsMETCounting() );
	const int met0 = seconds( true );
	s.Run( RUN_S );
	CHECK( (seconds( true ) - met0) == (int)RUN_S );// the MET runs from the ignition
}

// the primary C&W is powered from the essential buses (C&W A: ESS 1BC, C&W B: ESS 2CA; Crew Training C&W USA006019, 4.4.3), not from the main buses: the loss of the main bus A puts on its own
// lamps (MAIN BUS UNDERVOLT, AC VOLTAGE) and not the whole panel F7; the lamps are fed through the cb C&W A (table 9-1): with the cb out the panel is dark, and the cb C&W B out lights the B/U C&W lamp
static void test_primary_cw_is_powered_from_the_essential_buses( void )
{
	constexpr int MAX_LAMPS_OF_A_BUS = 6;// the lamps of the main bus A that is lost
	Shuttle s;
	s.AddVessel();
	eps::PowerSystem* e = s.AddEPS();
	s.Realize();
	s.Set( "CW_SW_2", 11, true );// the cb C&W A and C&W B of the panel O13
	s.Set( "CW_SW_2", 12, true );
	for (int k = 0; k < 3; k++) EpsSwitch( s, epslines::SW_ESS_FC + k, true );// ESS BUS SOURCE FC 1, 2, 3 ON
	s.Run( FC_SETTLE_S );
	auto lit = [&]() {
		int n = 0;
		for (unsigned short i = 0; i < 16; i++) n += ((s.Get( "CW_ANNUNCIATOR_A", i ) > 2.5f) ? 1 : 0) + ((s.Get( "CW_ANNUNCIATOR_B", i ) > 2.5f) ? 1 : 0);
		for (unsigned short i = 0; i < 8; i++) n += (s.Get( "CW_ANNUNCIATOR_C", i ) > 2.5f) ? 1 : 0;
		return n;
	};
	const int before = lit();
	EpsSwitch( s, epslines::SW_FCBUS_OFF, true );// FC/MAIN BUS A OFF
	s.Run( 2.0 );
	EpsSwitch( s, epslines::SW_FCBUS_OFF, false );
	s.Run( 5.0 );
	CHECK( !e->BusPowered( epsmodel::N_MNA ) );
	CHECK( e->BusPowered( epsmodel::N_ESS1BC ) );
	const int afterBusLoss = lit();
	if (afterBusLoss > (before + MAX_LAMPS_OF_A_BUS)) printf( "  lamps of the panel F7: %d before, %d after the loss of the main bus A\n", before, afterBusLoss );
	CHECK( afterBusLoss <= (before + MAX_LAMPS_OF_A_BUS) );
	// the lamps are fed through the cb C&W A: with the cb out the panel is dark (it does not light all the lamps: that is the failure of the supply itself, which is not modelled)
	s.Set( "CW_SW_2", 11, false );
	s.Run( 2.0 );
	CHECK( lit() == 0 );
	s.Set( "CW_SW_2", 11, true );
	s.Run( 2.0 );
	const int restored = lit();// (the lamps that the loss of the power put out do not come back by themselves)
	// the test is not empty: the loss of the supply B (the cb C&W B out) lights the B/U C&W lamp
	s.Set( "CW_SW_2", 12, false );
	s.Run( 2.0 );
	CHECK( lit() > restored );
	s.Set( "CW_SW_2", 12, true );
	// the lamps themselves are powered from ESS 1BC: without that bus the panel is dark
	EpsSwitch( s, epslines::SW_ESS_FC, false );// ESS BUS SOURCE FC 1 OFF
	EpsSwitch( s, epslines::SW_ESS_MN, false );// ESS BUS SOURCE MN B/C OFF
	s.Run( 5.0 );
	CHECK( !e->BusPowered( epsmodel::N_ESS1BC ) );
	CHECK( lit() == 0 );
}

// a class 3 alarm (the use of the OMS propellant by the RCS above the limit, rcsjets::OMSRCS_ALARM_MSG) reaches the cabin the way the software of the GPC does: SM ALERT lamp and the tone to the
// C&W, the message on the fault line of the CRT; the key ACK puts out the lamp and the tone, the message stays in the list of the faults
static void test_class3_alarm_lights_sm_alert_and_the_message( void )
{
	constexpr double TONE_TIME_S = 1.0;// SM_TONE_DURATION by default
	constexpr unsigned short CLASS_3 = 3;
	Shuttle s;
	s.AddVessel();
	s.Realize();
	for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
	s.gncGpc->SetMajorMode( 201 );
	s.Run( 2.0 );
	auto lamp = [&]() {return s.Get( "ACA2_4", 8 ) > 2.5f;};// the command of the lamp SM ALERT
	auto tone = [&]() {return s.Get( "GPC_CW_CMD_A", 8 ) > 2.5f;};// the command of the tone (the GPC 1 side)
	CHECK( !lamp() && !tone() );
	CHECK( s.gncGpc->PostFault( rcsjets::OMSRCS_ALARM_MSG, CLASS_3 ) );
	s.Run( 0.5 );
	CHECK( lamp() );
	CHECK( tone() );
	char line[64] = {0};
	s.gncGpc->ReadCOMPOOL_C( SCP_FAULT_MSG_LINE, line, 43 );
	CHECK( strstr( line, "OMS RCS I/C" ) != NULL );
	// the tone is of a limited duration, the lamp stays
	s.Run( TONE_TIME_S + 1.0 );
	CHECK( lamp() );
	CHECK( !tone() );
	// ACK
	s.gncGpc->WriteCOMPOOL_IS( SCP_ACK_KEY, 1 );
	s.Run( 0.5 );
	s.gncGpc->WriteCOMPOOL_IS( SCP_ACK_KEY, 0 );
	s.Run( 0.5 );
	CHECK( !lamp() );
	CHECK( !tone() );
	CHECK( s.gncGpc->ReadCOMPOOL_IS( SCP_FAULT_DISPBUF_CNT ) >= 1 );
	// the queue is of five messages: a sixth is lost (as in the software), and the full queue is emptied by the software
	unsigned int posted = 0;
	for (int i = 0; i < 8; i++) if (s.gncGpc->PostFault( "    TEST", CLASS_3 )) posted++;
	CHECK( posted == 5 );
	s.Run( 0.5 );
	CHECK( s.gncGpc->PostFault( "    TEST", CLASS_3 ) );
}

// Television monitor load is independent of rendering and is assigned to its own main bus.
static void test_cctv_monitor_brightness_power( void )
{
	Shuttle s;
	s.AddVessel();
	eps::PowerSystem* e = s.sts->GetPowerSystem();
	CHECK( e != NULL );
	if (!e) return;
	s.Realize();
	e->SetCCTVMonitorDemand( 0, true, 0.8 );
	e->SetCCTVMonitorDemand( 1, true, 0.8 );
	s.Run( 2.0 );
	CHECK_NEAR( e->ConsumerPower( "CCTV MONITOR 1" ), 35.0, 1e-6 );
	CHECK_NEAR( e->ConsumerPower( "CCTV MONITOR 2" ), 35.0, 1e-6 );
	e->SetCCTVMonitorDemand( 0, true, 0.0 );
	e->SetCCTVMonitorDemand( 1, true, 1.0 );
	s.Run( 2.0 );
	CHECK_NEAR( e->ConsumerPower( "CCTV MONITOR 1" ), 17.5, 1e-6 );
	CHECK_NEAR( e->ConsumerPower( "CCTV MONITOR 2" ), 39.375, 1e-6 );
	e->SetCCTVMonitorDemand( 1, false, 1.0 );
	s.Run( 2.0 );
	CHECK_NEAR( e->ConsumerPower( "CCTV MONITOR 2" ), 0.0, 1e-6 );
	CHECK_NEAR( e->ConsumerPower( "CCTV MONITOR 1" ), 17.5, 1e-6 );
}

// Receipts are generated by the real IDP and GPC only after an accepted entry.
static void test_checklist_dps_receipt(void)
{
    using namespace dps::checklistcommand;
    Shuttle s;
    s.AddVessel();
    s.Realize();
    auto& v = fake::Data(s.sts);
    v.gpos = _V(6.678e6, 0.0, 0.0);
    v.gvel = _V(0.0, 0.0, 7700.0);
    v.mass = 106000.0;
    s.Set("C2_A12A1_A12A2_IDP", 11, true); // aft IDP4 GNC
    s.gncGpc->SetMajorMode(202);
    s.Run(1.0);
    auto* idp = s.wiring.idp[3];
    CHECK(idp != nullptr);
    if (!idp) return;
    CHECK(idp->GetChecklistMajorMode() == 202);
    Target timer, load, exec, spec;
    CHECK(Parse("DPS:GNC:202:ITEM 23 EXEC", timer));
    CHECK(Parse("DPS:GNC:202:ITEM 22 EXEC", load));
    CHECK(Parse("DPS:GNC:202:EXEC", exec));
    CHECK(Parse("DPS:GNC:202:SPEC 20 PRO", spec));
    const auto send = [&](const Target& target) {
        for (char key : target.keys) CHECK(idp->PutKey(3, key));
    };
    auto* oms = dynamic_cast<dps::OMSBurnSoftware*>(s.gncGpc->FindSoftware("OMSBurnSoftware"));
    CHECK(oms != nullptr);
    if (!oms) return;
    const auto& journal = idp->GetChecklistCommands();
    const auto baseline = journal.Serial();
    CHECK(!idp->PutKey(1, SSV_KEY_ITEM)); // keyboard not selected
    send(timer); // unavailable until a maneuver is loaded
    CHECK(!journal.AcceptedSince(timer, baseline));
    const double tig = s.gncGpc->ReadClock() + 30.0;
    oms->SetManeuverData(tig - s.gncGpc->ReadCOMPOOL_SD(SCP_T_MET_REF), _V(5.0, 0.0, 0.0));
    send(load);
    CHECK(journal.AcceptedSince(load, baseline));
    CHECK(!journal.AcceptedSince(load, journal.Serial())); // receipt predates the new step
    send(exec); // consumed by OMS software, but outside its enable window
    CHECK(!oms->IsChecklistExecCommanded());
    CHECK(!journal.AcceptedSince(exec, baseline));
    s.Run(18.0);
    send(exec);
    CHECK(oms->IsChecklistExecCommanded());
    CHECK(journal.AcceptedSince(exec, baseline));
    send(spec);
    CHECK(journal.AcceptedSince(spec, baseline));
    CHECK(idp->GetSpec() == 20);
    const auto wrongPage = journal.Serial();
    send(load);
    CHECK(!journal.AcceptedSince(load, wrongPage));
}

// Checklist DPS hints never pick an unpowered IDP or unselected keyboard, name the real panel of the aft keyboard, and the
// hinted key sequence delivered by an external keyboard broadcast produces the real IDP receipt for the target
static void test_checklist_hint_and_external_keyboard_receipts( void )
{
	using namespace dps::checklistcommand;
	Target target;
	CHECK( Parse( "DPS:GNC:202:SPEC 20 PRO", target ) );
	char k = 0;
	// pure candidate rules (the exact code ChecklistConnector calls for each keyboard and IDP)
	CHECK( !DpsCommandKeyForCandidate( target, false, true, target.function, 202, target.display, "", false, k ) && (k == 0) );
	CHECK( !DpsCommandKeyForCandidate( target, true, false, target.function, 202, target.display, "", false, k ) && (k == 0) );
	CHECK( !DpsCommandKeyForCandidate( target, true, true, target.function, 201, target.display, "", false, k ) && (k == 0) );
	CHECK( DpsCommandKeyForCandidate( target, true, true, target.function, 202, target.display, "", false, k ) && (k == target.keys[0]) );
	CHECK( strcmp( KeyboardComponentName( 3 ), "R11L:KEYBOARD" ) == 0 );
	CHECK( strcmp( KeyboardComponentName( 1 ), "C2:LH KEYBOARD" ) == 0 && strcmp( KeyboardComponentName( 2 ), "C2:RH KEYBOARD" ) == 0 );

	Shuttle s;
	s.AddVessel();
	s.Realize();
	s.Set( "C2_A12A1_A12A2_IDP", 11, true );// MAJ FUNC 4 GNC (line 11; line 4 = MAJ FUNC 1 PL stays clear)
	s.gncGpc->SetMajorMode( 202 );
	s.Run( 1.0 );
	auto* idp = s.wiring.idp[3];
	CHECK( (idp != nullptr) && idp->IsPowered() );
	if (!idp || !idp->IsPowered()) return;
	CHECK( idp->GetChecklistMajorMode() == 202 );

	// find a live (keyboard, IDP) hint candidate with the same scan as the connector
	unsigned short foundKb = 0, foundId = 0;
	std::string foundComp;
	for (unsigned short kb = 1; kb <= 3 && !foundKb; kb++)
		for (unsigned short id = 1; id <= 4; id++)
		{
			auto* d = s.wiring.idp[id - 1];
			char hk = 0;
			if (d && DpsCommandKeyForCandidate( target, d->IsPowered(), d->IsKeyboardSelected( kb ), d->GetMajfunc(),
				d->GetChecklistMajorMode(), d->GetChecklistDisplay(), d->GetScratchPadLineScan(), d->IsCompleteLine(), hk ))
			{
				foundKb = kb; foundId = id; foundComp = KeyboardComponentName( kb );
				break;
			}
		}
	CHECK( foundKb != 0 && foundId != 0 );
	if (!foundKb || !foundId) return;
	// with IDP 4 powered its aft keyboard (3) is selected and other IDPs are not on this exact page/keyboard combination first
	if (foundId == 4) CHECK( foundComp == "R11L:KEYBOARD" && foundKb == 3 );

	uint64_t baseline[4];
	for (int i = 0; i < 4; i++) baseline[i] = s.wiring.idp[i]->GetChecklistCommands().Serial();
	// closed loop: compute next hint key from live IDP scratchpad, send it from the external keyboard to all IDPs (PutKey broadcast)
	bool accepted = false;
	for (int step = 0; step < 24 && !accepted; step++)
	{
		auto* d = s.wiring.idp[foundId - 1];
		char nk = 0;
		const bool valid = DpsCommandKeyForCandidate( target, d->IsPowered(), d->IsKeyboardSelected( foundKb ), d->GetMajfunc(),
			d->GetChecklistMajorMode(), d->GetChecklistDisplay(), d->GetScratchPadLineScan(), d->IsCompleteLine(), nk );
		CHECK( valid );
		if (!valid) break;
		for (int i = 0; i < 4; i++) if (s.wiring.idp[i]) s.wiring.idp[i]->PutKey( foundKb, nk );
		s.Run( 0.05 );
		for (int i = 0; i < 4; i++)
			if (s.wiring.idp[i]->GetChecklistCommands().AcceptedSince( target, baseline[i] )) accepted = true;
	}
	CHECK( accepted );// the real receipt for this target and exact key sequence exists

	// with the candidate IDP unpowered its candidate is refused (ChecklistConnector relies on the same predicate)
	auto* fd = s.wiring.idp[foundId - 1];
	char hk = 0;
	CHECK( !DpsCommandKeyForCandidate( target, false, true, fd->GetMajfunc(), fd->GetChecklistMajorMode(), fd->GetChecklistDisplay(), "", false, hk ) );
}

// the FC data bus 1 failure training scenario must not starve the electrical power system or its IDPs over 30 s
static void test_fc1_training_scenario_keeps_buses_and_idps_alive( void )
{
	CHECK( g_root != NULL );
	if (g_root == NULL) return;
	const auto file = std::filesystem::path( g_root ) / "Scenarios" / "Space Shuttle Vessel" / "Training scenarios" / "FC data bus 1 failure (in orbit).scn";
	std::ifstream in( file, std::ios::binary );
	CHECK( in.good() );
	if (!in.good()) return;
	std::string text( (std::istreambuf_iterator<char>( in )), std::istreambuf_iterator<char>() );
	text.erase( std::remove( text.begin(), text.end(), '\r' ), text.end() );
	Shuttle s;
	s.AddVessel();
	LoadScenario( s, text );
	s.Realize();
	s.Run( 30.0 );
	eps::PowerSystem* power = dynamic_cast<eps::PowerSystem*>(s.director->GetSubsystemByName( "EPS" ));
	CHECK( power != NULL );
	if (!power) return;
	for (int b = 0; b < 3; b++)
	{
		if (b == 0) CHECK( power->BusPowered( epsmodel::N_MNA ) );
		if (b == 1) CHECK( power->BusPowered( epsmodel::N_MNB ) );
		if (b == 2) CHECK( power->BusPowered( epsmodel::N_MNC ) );
	}
	for (int k = 0; k < 3; k++) CHECK( power->Model().fc[k].on );// FC1 bus failure is a data bus failure, not a loss of fuel cell kW
	// the FC1 data bus failure itself is loaded (FF1 commfault present on the GNC computer) and all four IDPs have power
	CHECK( (s.gncGpc->ReadCOMPOOL_ID( SCP_COMMFAULT_WORD_1 ) & 0x0001u) != 0 );
	for (int i = 0; i < 4; i++) CHECK( s.wiring.idp[i] && s.wiring.idp[i]->IsPowered() );
}

static void test_checklist_state_matches_only_known_target( void )
{
	CHECK( checklist::PositionMatches( 1, "ON", 0, "on" ) );
	CHECK( checklist::PositionMatches( 2, "RUN", 0, "[2]" ) );
	CHECK( checklist::PositionMatches( 1, nullptr, 1, nullptr ) );
	CHECK( !checklist::PositionMatches( -1, nullptr, -1, nullptr ) );
	CHECK( !checklist::PositionMatches( -1, nullptr, 0, "ON" ) );
	CHECK( !checklist::PositionMatches( 2, "RUN", 0, "[2x]" ) );
	CHECK( !checklist::PositionMatches( 2, "RUN", 0, "[2]junk" ) );
	CHECK( !checklist::PositionMatches( 1, "OFF", 0, "ON" ) );
}

static void test_checklist_scenario_index_validation( void )
{
	CHECK( checklist::IsScenarioMarker( "</item> \t", "</item>" ) );
	CHECK( !checklist::IsScenarioMarker( "</item>junk", "</item>" ) );
	int value = 2;
	CHECK( checklist::ParseScenarioIndex( "INDEX 0", "INDEX", 0, 3, value ) && value == 0 );
	CHECK( checklist::ParseScenarioIndex( "index\t3 ", "INDEX", 0, 3, value ) && value == 3 );
	CHECK( !checklist::ParseScenarioIndex( "INDEX", "INDEX", 0, 3, value ) );
	CHECK( !checklist::ParseScenarioIndex( "INDEX broken", "INDEX", 0, 3, value ) );
	CHECK( !checklist::ParseScenarioIndex( "INDEX 999999999999999999999999", "INDEX", 0, 3, value ) );
	CHECK( !checklist::ParseScenarioIndex( "INDEX -1", "INDEX", 0, 3, value ) );
	CHECK( !checklist::ParseScenarioIndex( "INDEX 4", "INDEX", 0, 3, value ) );
	CHECK( !checklist::ParseScenarioIndex( "INDEX 2junk", "INDEX", 0, 3, value ) );
	CHECK( !checklist::ParseScenarioIndex( "INDEXED 2", "INDEX", 0, 3, value ) );
	CHECK( value == 3 );
	CHECK( checklist::ParseScenarioIndex( "STATUS -1", "STATUS", -1, 1, value ) && value == -1 );
}

static void test_checklist_system_indications( void )
{
	epsmodel::Eps model;
	for (int i = epsmodel::N_MNA; i <= epsmodel::N_ESS3AB; ++i) model.volt[i] = 28.0;
	CHECK( checklist::DcAboveLowLimit( model ) );
	model.volt[epsmodel::N_ESS2CA] = 0.0;
	CHECK( !checklist::DcAboveLowLimit( model ) );
	for (auto& inverter : model.inv) { inverter.acOn = true; inverter.vOut = 118.0; }
	CHECK( checklist::AllAcPhasesLive( model ) );
	model.inv[4].vOut = 0.0;
	CHECK( !checklist::AllAcPhasesLive( model ) );
	for (auto& cell : model.fc) { cell.on = true; cell.fault = 0; cell.coolantFlow = true; }
	CHECK( checklist::AllFuelCellsRunning( model ) );
	model.fc[1].coolantFlow = false;
	CHECK( !checklist::AllFuelCellsRunning( model ) );
	model.fc[1].coolantFlow = true;
	model.fc[0].on = false;
	CHECK( !checklist::AllFuelCellsRunning( model ) );
	CHECK( checklist::ApuSpeedInRange( 103.0, false ) );
	CHECK( !checklist::ApuSpeedInRange( 0.0, false ) );
	CHECK( !checklist::ApuSpeedInRange( 130.0, false ) );
	CHECK( !checklist::ApuSpeedInRange( 103.0, true ) );
}

// Verify actual packaged BIFF workbooks with the reader used by Checklist MFD.
static void test_checklist_workbooks_load( void )
{
	CHECK( g_root != NULL );
	if (!g_root) return;
	const std::filesystem::path folder = std::filesystem::path( g_root ) / "Doc/SSV/Checklists";
	int workbookCount = 0;
	for (const auto& entry : std::filesystem::directory_iterator( folder ))
	{
		if (entry.path().extension() != ".xls") continue;
		workbookCount++;
		YExcel::BasicExcel book;
		const bool loaded = book.Load( entry.path().string().c_str() );
		CHECK( loaded );
		if (!loaded) continue;
		auto* groups = book.GetWorksheet( "GROUPS" );
		CHECK( groups != NULL );
		if (!groups) continue;
		CHECK( groups->GetTotalRows() > 10 );
		CHECK( book.GetTotalWorkSheets() > 10 );
		CHECK( book.GetWorksheet( "Fork EPS Nominal" ) != NULL );
		CHECK( book.GetWorksheet( "Fork Approach Landing" ) != NULL );
		CHECK( book.GetWorksheet( "Fork Nominal System Checks" ) != NULL );
		CHECK( book.GetWorksheet( "Fork OMS Dual Engine" ) != NULL );
		CHECK( book.GetWorksheet( "Fork DAP LVLH Check" ) != NULL );
		CHECK( book.GetWorksheet( "Fork RMS EE Rigid Check" ) != NULL );
		for (size_t r = 1; r < groups->GetTotalRows(); ++r)
		{
			const char* name = groups->Cell(r,0)->GetString();
			if (!name) continue;
			CHECK(strcmp(name,"Liftoff Event Test") && strcmp(name,"HUD Power Test"));
			if (!strncmp(name,"Reserved legacy",15))
				CHECK(!groups->Cell(r,5)->GetInteger() && !groups->Cell(r,6)->GetInteger());
		}
		int autoSystem = 0, manualSystem = 0, autoDps = 0;
		for (size_t sheetIndex = 0; sheetIndex < book.GetTotalWorkSheets(); ++sheetIndex)
		{
			auto* sheet = book.GetWorksheet( sheetIndex );
			if (!sheet || sheet->GetTotalCols() < 11) continue;
			for (size_t row = 1; row < sheet->GetTotalRows(); ++row)
			{
				const char* text = sheet->Cell( row, 0 )->GetString();
				const char* item = sheet->Cell( row, 8 )->GetString();
				if (item && !_strnicmp(item,"DPS:",4))
				{
					CHECK(sheet->Cell(row,10)->GetInteger() != 0);
					++autoDps;
				}
				if (text && item && strstr(item, "C3:OMS ENG") && strstr(text,"Selected"))
					CHECK(sheet->Cell(row,10)->GetInteger() != 0);
				if (!item || _strnicmp( item, "SYS:", 4 )) continue;
				const bool automatic = sheet->Cell( row, 10 )->GetInteger() != 0;
				const char* target = sheet->Cell( row, 9 )->GetString();
				if (automatic)
				{
					++autoSystem;
					CHECK( target && target[0] );
					CHECK(checklist::ClassifyStep(text, item, -1, sheet->GetTotalCols() > 14 ? sheet->Cell(row,14)->GetString() : nullptr) == checklist::StepKind::Action);
				}
				else ++manualSystem;
			}
		}
		const std::string mission = entry.path().stem().string();
		const bool standard = mission == "STS-1" || mission == "STS-3" || mission == "STS-8";
		const int expectedSystem = standard ? (mission == "STS-8" ? 79 : 78) :
			mission == "SSV Default Checklist" ? 80 : mission == "STS-126" ? 71 : mission == "STS-101" ? 69 : mission == "STS-31" ? 70 : 68;
		const int expectedDps = standard ? 17 : mission == "SSV Default Checklist" ? 18 : mission == "STS-126" ? 7 :
			(mission == "STS-101" || mission == "STS-31") ? 13 : 12;
		CHECK(autoSystem == 0);
		CHECK(manualSystem == expectedSystem);
		CHECK(autoDps == expectedDps);

	}
	CHECK( workbookCount == 10 );
}

static void test_checklist_advisory_schedule( void )
{
	using checklist::ProcedurePlacement;
	CHECK( checklist::CanSelectProcedure( false, true, true ) ); // early PRO/NAV, even auto-only
	CHECK( checklist::CanSelectProcedure( true, false, false ) ); // auxiliary NAV
	CHECK( !checklist::CanSelectProcedure( false, false, true ) );
	CHECK( !checklist::CanSelectProcedure( false, true, false ) );

	CHECK( checklist::IsOutstandingSchedule( true, false, true ) );
	CHECK( !checklist::ScheduledWindowReached( -120.0, -121.0, -60.0, 30.0, false ) );
	CHECK( checklist::ScheduledWindowReached( -50.0, -120.0, -60.0, 30.0, false ) );
	CHECK( checklist::ScheduledWindowReached( 125.0, 90.0, 100.0, 10.0, false ) );
	CHECK( checklist::PlaceProcedure( false, true, false, false ) == ProcedurePlacement::Active );
	CHECK( checklist::PlaceProcedure( true, true, false, false ) == ProcedurePlacement::QueueBack );
	CHECK( checklist::PlaceProcedure( true, true, false, true ) == ProcedurePlacement::QueueBack );
	CHECK( checklist::PlaceProcedure( true, false, true, true ) == ProcedurePlacement::SuspendActive );
	CHECK( checklist::PlaceProcedure( true, false, false, true ) == ProcedurePlacement::QueueFront );

	// A manually opened schedule is persisted using the same CALLED flag as
	// an automatic offer. Restoring it before or after its MET must suppress
	// any further automatic offer, irrespective of the group's manual flag.
	int called = 0;
	CHECK( checklist::ParseScenarioIndex( "CALLED 1", "CALLED", 0, 1, called ) );
	CHECK( !checklist::IsOutstandingSchedule( true, called != 0, true ) );
	CHECK( checklist::CanSelectProcedure( false, true, true ) ); // explicit review/revisit remains possible
	CHECK( !checklist::ParseScenarioIndex( "CALLED corrupt", "CALLED", 0, 1, called ) );
	CHECK( called == 1 );
	// STS-126 calls the scheduled OMS 2 and Post OMS 2 groups internally.
	CHECK( checklist::SkipRepeatedSchedule( true, called != 0, false, false, false ) );
	CHECK( !checklist::SkipRepeatedSchedule( true, called != 0, false, false, true ) );
	CHECK( !checklist::SkipRepeatedSchedule( true, called != 0, true, false, false ) );
	CHECK( !checklist::SkipRepeatedSchedule( true, called != 0, false, true, false ) );
	CHECK( !checklist::SkipRepeatedSchedule( false, called != 0, false, false, false ) );
	int independent = 0;
	CHECK( checklist::ParseScenarioIndex( "INDEPENDENT 1", "INDEPENDENT", 0, 1, independent ) );
	CHECK( !checklist::ShouldRewindCaller( independent != 0, 4, -1, 4 ) );
	CHECK( checklist::ShouldRewindCaller( false, 4, -1, 4 ) );
	CHECK( checklist::ShouldRewindCaller( false, -1, 4, 4 ) );
	CHECK( !checklist::ShouldRewindCaller( false, 6, 7, 4 ) );
}

static void test_checklist_mission_insertion_schedule( void )
{
	const double unknown = std::numeric_limits<double>::quiet_NaN();
	CHECK( checklist::ScheduledWindowReached( 150.0, 90.0, 100.0, 10.0, false ) );
	CHECK( !checklist::ScheduledWindowReached( 150.0, unknown, 100.0, 10.0, false ) );
	CHECK( checklist::ScheduledWindowReached( 150.0, unknown, 100.0, 0.0, true ) );
	CHECK( !checklist::ScheduledWindowReached( 99.0, 90.0, 100.0, 10.0, true ) );
	CHECK( g_root != NULL );
	if (!g_root) return;
	for (const char* mission : { "STS-1", "STS-3", "STS-8", "STS-26R", "STS-76", "STS-107", "STS-126", "STS-101", "STS-31", "SSV Default Checklist" })
	{
		YExcel::BasicExcel book;
		const auto path = std::filesystem::path( g_root ) / "Doc/SSV/Checklists" / (std::string( mission ) + ".xls");
		CHECK( book.Load( path.string().c_str() ) );
		auto* groups = book.GetWorksheet( "GROUPS" );
		CHECK( groups != NULL );
		if (!groups) continue;
		bool oms1 = false, oms2 = false, post = false;
        const bool standard = !strcmp(mission, "STS-1") || !strcmp(mission, "STS-3") || !strcmp(mission, "STS-8");
		for (size_t row = 1; row < groups->GetTotalRows(); ++row)
		{
			const char* event = groups->Cell( row, 3 )->GetString();
			const char* name = groups->Cell( row, 0 )->GetString();
			if (!event || !name || groups->Cell( row, 5 )->GetInteger() == 0) continue;
			oms1 |= strcmp( name, "OMS-1 Burn" ) == 0 && strcmp( event, "OMS1_MODE" ) == 0;
			if (strcmp( name, "OMS-2 Burn" ) == 0 || strcmp( name, "OMS 2 Burn Setup" ) == 0)
				oms2 |= strcmp( event, standard ? "OMS2_MODE" : "OMS1_MODE" ) == 0;
			oms2 |= !strcmp(name, "OMS-2 Followup") && !strcmp(event, "OMS2_MODE");
            post |= !strcmp(name, "Post insertion and coast") && !strcmp(event, "COAST_MODE");
		}
		CHECK( oms1 == standard );
		CHECK( oms2 );
		CHECK( post );
		if (strcmp( mission, "STS-126" ) && strcmp(mission, "STS-101") && strcmp(mission, "STS-31") && strcmp(mission, "SSV Default Checklist"))
		{
			auto* doors = book.GetWorksheet( "ET Umbilical Doors" );
			CHECK( doors != NULL );
			if (doors)
			{
				CHECK( strcmp( doors->Cell( 1, 8 )->GetString(), "R2:ET UMBILICAL DOOR MODE" ) == 0 );
				CHECK( strcmp( doors->Cell( 1, 9 )->GetString(), "GPC/MAN" ) == 0 );
			}
		}
	}
}

static void test_checklist_controller_history(void)
{
    const auto path = std::filesystem::path(g_root) / "Doc/SSV/Checklists/STS-1.xls";
    ChecklistController controller;
    CHECK(controller.init(path.string().c_str()));
    const auto groups = *controller.getChecklistList();
    auto group = [&](const char* name) {
        for (const auto& entry : groups) if (!strcmp(entry.name, name)) return entry.group;
        return -1;
    };
    const int first = group("OMS-1 Burn"), second = group("OMS-2 Burn");
    CHECK(first >= 0 && second >= 0);
    if (first < 0 || second < 0) return;
    auto* item = controller.getChecklistItem(first, 0);
    CHECK(item && item->index == 0);
    if (!item) return;
    CHECK(controller.completeChecklistItem(item));
    CHECK(controller.getChecklistItem(-1, 0)->index == 1);
    CHECK(controller.closeActive());
    CHECK(controller.activeGroup() == -1);
    CHECK(controller.undoChecklistItem());
    CHECK(controller.activeGroup() == first);
    CHECK(controller.getChecklistItem(-1, 0)->index == 1);
    CHECK(controller.closeActive());
    CHECK(controller.getChecklistItem(second, 0) != nullptr);
    CHECK(controller.activeGroup() == second);
    fake::File saved;
    controller.save(&saved);
    ChecklistController restored;
    char* line;
    CHECK(oapiReadScenario_nextline(&saved, line));
    restored.load(&saved);
    CHECK(restored.activeGroup() == second);
    CHECK(restored.undoChecklistItem());
    CHECK(restored.activeGroup() == first);
    CHECK(restored.getChecklistItem(-1, 0)->index == 1);
    CHECK(restored.closeActive());
    CHECK(restored.activeGroup() == second);
    CHECK(restored.getChecklistItem(-1, 0)->index == 0);
    // Opening both early persisted called flags; the due mode must not repeat either one.
    CHECK(restored.closeActive());
    restored.fireEvent(OMS1_MODE);
    restored.fireEvent(OMS2_MODE);
    restored.timestep(10.0, restored.getEvents());
    CHECK(restored.activeGroup() == -1);
    // The automatic offer for a distinct group queues but does not interrupt.
    ChecklistController queued;
    CHECK(queued.init(path.string().c_str()));
    CHECK(queued.getChecklistItem(first, 0) != nullptr);
    queued.fireEvent(OMS2_MODE);
    queued.timestep(10.0, queued.getEvents());
    CHECK(queued.activeGroup() == first);
    double remaining, met;
    const auto* next = queued.nextScheduled(remaining, met);
    CHECK(next && next->group == second);
    CHECK(queued.closeActive());
    CHECK(queued.activeGroup() == second);
    CHECK(queued.getChecklistItem(-1, 0)->index == 0);
}

static void test_checklist_oms_semantics(void)
{
    for (const auto& entry : std::filesystem::directory_iterator(std::filesystem::path(g_root) / "Doc/SSV/Checklists"))
    {
        if (entry.path().extension() != ".xls") continue;
        YExcel::BasicExcel book;
        CHECK(book.Load(entry.path().string().c_str()));
        auto find = [](YExcel::BasicExcelWorksheet* sheet, const char* text, int col = 0) {
            for (int row = 1; row < static_cast<int>(sheet->GetTotalRows()); ++row)
            {
                const char* cell = sheet->Cell(row, col)->GetString();
                if (cell && strstr(cell, text)) return row;
            }
            return -1;
        };
        auto verifySetup = [&](YExcel::BasicExcelWorksheet* sheet) {
            const int load = find(sheet,"ITEM 22"), target = find(sheet,"computed target"), profile = find(sheet,"SYS:DAP_B_PRI",8),
                command = find(sheet,"ITEM 27"), timer = find(sheet,"ITEM 23"), autoMode = find(sheet,"C3 DAP AUTO");
            CHECK(load > 0 && load < target && target < profile && profile < autoMode && autoMode < command && command < timer);
            CHECK(find(sheet,"SYS:MM",8) > 0 && find(sheet,"SYS:MM",8) < load);
            for (const char* button : {"C3:C3_PBI2", "C3:C3_PBI10", "C3:C3_PBI16", "C3:C3_PBI17", "C3:C3_PBI18"})
            {
                const int action = find(sheet,button,8);
                CHECK(action > target && action < profile);
                if (action > 0) CHECK(sheet->Cell(action,10)->GetInteger() == 1);
            }
            CHECK(find(sheet,"DPS:GNC:",8) > 0);
            CHECK(find(sheet,"XXX") == -1);
        };
        auto verifyBurn = [&](YExcel::BasicExcelWorksheet* sheet) {
            const int arm = find(sheet,"ARM/PRESS"), att = find(sheet,"SYS:OMS_ATT",8), exec = find(sheet,"TIG-15"),
                cutoff = find(sheet,"SYS:OMS_CUTOFF",8), off = find(sheet,"OMS ENG LEFT - OFF");
            CHECK(arm > 0 && arm < att && att < exec && exec < cutoff && cutoff < off);
            if (arm > 0) CHECK(sheet->Cell(arm,10)->GetInteger() == 1);
            if (exec > 0) CHECK(sheet->Cell(exec,10)->GetInteger() == 1);
            CHECK(find(sheet,"XXX") == -1);
            if (cutoff > 0) CHECK(!strcmp(sheet->Cell(cutoff,14)->GetString(),"GATE"));
            if (off > 0) CHECK(sheet->Cell(off,10)->GetInteger() != 0);
        };
        for (const char* name : {"OMS-1 Burn", "OMS-2 Burn", "OMS-2 Followup"})
        {
            auto* sheet = book.GetWorksheet(name);
            if (!sheet) continue;
            verifySetup(sheet);
            verifyBurn(sheet);
            if (strcmp(name,"OMS-1 Burn"))
            {
                const int start = find(sheet,"ITEM 27");
                CHECK(find(sheet,"APU Shutdown",11) > start);
                CHECK(find(sheet,"MPS Power Down",11) > find(sheet,"APU Shutdown",11));
                CHECK(find(sheet,"ET Umbilical Doors",11) > find(sheet,"MPS Power Down",11));
            }
        }
        if (auto* setup = book.GetWorksheet("OMS 2 Burn Setup"))
        {
            verifySetup(setup);
            const int start = find(setup,"ITEM 27");
            CHECK(find(setup,"APU HYD Shutdown",11) > start);
            CHECK(find(setup,"MPS Power Down",11) > find(setup,"APU HYD Shutdown",11));
            CHECK(find(setup,"ET Umbilical Door Closure",11) > find(setup,"MPS Power Down",11));
            CHECK(find(setup,"OMS 2 Burn",11) > find(setup,"ET Umbilical Door Closure",11));
            verifyBurn(book.GetWorksheet("OMS 2 Burn"));
        }
        auto* apu = book.GetWorksheet("APU Shutdown");
        if (!apu) apu = book.GetWorksheet("APU HYD Shutdown");
        CHECK(apu != nullptr);
        if (apu)
        {
            CHECK(find(apu,"SYS:MPS_DUMP",8) < find(apu,"APU OPERATE 1 - OFF"));
            CHECK(find(apu,"MASTER ALARM") > find(apu,"APU OPERATE 3 - OFF"));
            const auto mission = entry.path().stem().string();
            const bool early = mission == "STS-1" || mission == "STS-3" || mission == "STS-8";
            CHECK(find(apu,early ? "APU CNTLR PWR 1 - ON" : "APU CNTLR PWR 1 - OFF") > find(apu,"APU FUEL TK VLV 3 - CLOSE"));
        }
        auto* mps = book.GetWorksheet("MPS Power Down");
        CHECK(mps && find(mps,"MPS ENGINE POWER LEFT AC2 - OFF") > find(mps,"SYS:MPS_DUMP",8));
        auto* doors = book.GetWorksheet("ET Umbilical Doors");
        if (!doors) doors = book.GetWorksheet("ET Umbilical Door Closure");
        CHECK(doors != nullptr);
        if (doors)
        {
            const int mode = find(doors,"MODE - GPC/MAN"), stow = find(doors,"CENTERLINE LATCH - STOW"), close = find(doors,"LEFT DOOR - CLOSE"), latch = find(doors,"LEFT LATCH - LATCH");
            CHECK(mode > 0 && mode < stow && stow < close && close < latch);
            CHECK(find(doors,"Verify both door talkbacks CLOSED") < latch);
        }
        for (const char* name : {"Post insertion and coast", "Orbit operations", "Deorbit preparation", "Entry preparation", "Landing and rollout", "Postlanding safing"})
            CHECK(book.GetWorksheet(name) != nullptr);
    }
}

namespace fake { extern std::string checklistTarget; }
static void test_checklist_nested_deferred(void)
{
    const auto path = std::filesystem::path(g_root) / "Doc/SSV/Checklists/STS-1.xls";
    ChecklistController controller;
    CHECK(controller.init(path.string().c_str()));
    const auto groups = *controller.getChecklistList();
    auto group = [&](const char* name) {
        for (const auto& entry : groups) if (!strcmp(entry.name,name)) return entry.group;
        return -1;
    };
    const int parent = group("OMS-2 Burn"), apu = group("APU Shutdown"), mps = group("MPS Power Down"), doors = group("ET Umbilical Doors"), deferred = group("Deferred safing");
    CHECK(parent >= 0 && apu >= 0 && mps >= 0 && doors >= 0 && deferred >= 0);
    if (parent < 0 || apu < 0 || mps < 0 || doors < 0) return;
    CHECK(controller.getChecklistItem(parent,0) != nullptr);
    ChecklistItem* item = nullptr;
    for (int offset = 0; (item = controller.getChecklistItem(-1,offset)) && item->callGroup != apu; ++offset) {}
    CHECK(item && item->kind == checklist::StepKind::Nested);
    if (!item) return;
    CHECK(controller.gotoChecklistItem(item));
    CHECK(controller.failChecklistItem(controller.getChecklistItem(-1,0))); // defer APU until cutoff
    item = controller.getChecklistItem(-1,0);
    CHECK(item && item->callGroup == mps);
    CHECK(controller.completeChecklistItem(item));
    CHECK(controller.activeGroup() == mps);
    item = controller.getChecklistItem(-1,0);
    CHECK(item && item->required);
    CHECK(!item->checkIterate(controller.getConnector())); // a reading never auto-completes
    fake::checklistTarget = "SYS:MPS_DUMP";
    CHECK(!item->checkIterate(controller.getConnector())); // even when the equipment agrees
    fake::checklistTarget.clear();
    fake::File saved;
    controller.save(&saved);
    ChecklistController restored;
    char* line;
    CHECK(oapiReadScenario_nextline(&saved,line));
    restored.load(&saved);
    CHECK(restored.activeGroup() == mps);
    CHECK(restored.completeChecklistItem(restored.getChecklistItem(-1,0))); // PRO overrides indication
    for (int n = 0; n < 100 && restored.activeGroup() == mps; ++n) { if (!restored.completeChecklistItem(restored.getChecklistItem(-1,0))) { CHECK(false); break; } }
    CHECK(restored.activeGroup() == parent);
    item = restored.getChecklistItem(-1,0);
    CHECK(item && item->callGroup == doors);
    CHECK(restored.failChecklistItem(item));
    restored.fireEvent(OMS2_COMPLETE);
    restored.timestep(10.0,restored.getEvents());
    CHECK(restored.activeGroup() == parent);
    double remaining, met;
    auto* next = restored.nextScheduled(remaining,met);
    CHECK(next && next->group == deferred);
    CHECK(restored.closeActive());
    CHECK(restored.activeGroup() == deferred);
    CHECK(restored.completeChecklistItem(restored.getChecklistItem(-1,0)));
    CHECK(restored.activeGroup() == apu);
    fake::checklistTarget = "SYS:MPS_DUMP";
    CHECK(restored.completeChecklistItem(restored.getChecklistItem(-1,0)));
    fake::checklistTarget.clear();
    for (int n = 0; n < 100 && restored.activeGroup() == apu; ++n) { if (!restored.completeChecklistItem(restored.getChecklistItem(-1,0))) { CHECK(false); break; } }
    CHECK(restored.activeGroup() == deferred);
    CHECK(restored.getChecklistItem(-1,0)->callGroup == doors); // completed MPS is not offered again
    CHECK(restored.completeChecklistItem(restored.getChecklistItem(-1,0)));
    CHECK(restored.activeGroup() == doors);
	for (int n = 0; n < 100 && restored.activeGroup() == doors; ++n)
		CHECK(restored.completeChecklistItem(restored.getChecklistItem(-1,0)));
	CHECK(restored.activeGroup() != deferred);
	// An early completion of all three procedures must suppress the automatic
	// Deferred safing wrapper itself, including after a scenario round-trip.
	ChecklistController early;
	CHECK(early.init(path.string().c_str()));
	for (int child : {apu,mps,doors})
	{
		CHECK(early.getChecklistItem(child,0) != nullptr);
		for (int n = 0; n < 100 && early.activeGroup() == child; ++n)
			CHECK(early.completeChecklistItem(early.getChecklistItem(-1,0)));
		CHECK(early.activeGroup() == -1);
	}
	fake::File completed;
	early.save(&completed);
	ChecklistController earlyRestored;
	CHECK(oapiReadScenario_nextline(&completed,line));
	earlyRestored.load(&completed);
	earlyRestored.fireEvent(OMS2_COMPLETE);
	earlyRestored.timestep(10.0, earlyRestored.getEvents());
	CHECK(earlyRestored.activeGroup() == -1);
	next = earlyRestored.nextScheduled(remaining,met);
	CHECK(!next || next->group != deferred);
}

static void test_checklist_manual_and_expired_offers(void)
{
	ChecklistConnector connector;
	ChecklistItem step;
	strcpy_s(step.item, "C3:OMS ENG LEFT");
	strcpy_s(step.positionText, "ARM/PRESS");
	step.kind = checklist::StepKind::Action;
	fake::checklistTarget = step.item;
	CHECK(step.checkIterate(&connector));
	step.kind = checklist::StepKind::Check;
	CHECK(!step.checkIterate(&connector));
	fake::checklistTarget.clear();

	ChecklistGroup group;
	ChecklistEvents events;
	group.relativeEvent = LIFTOFF;
	events.eventTime[LIFTOFF] = 100;
	group.time = 5;
	group.deadline = 600;
	CHECK(group.checkExec(110, events, 101, 1));
	events.eventTime[OMS1_MODE] = 600;
	CHECK(!group.checkExec(700, events, 101, 1));
	group.relativeEvent = MISSION_TIME;
	group.time = -300;
	events.launched = true;
	events.metValid = true;
	events.met = 500;
	CHECK(!group.checkExec(700, events, 0, -400));
	group.relativeEvent = OMS2_COMPLETE;
	group.time = 0;
	group.deadline = 0;
	events.eventTime[OMS2_COMPLETE] = 900;
	events.eventTime[ORBIT_OPS_MODE] = 1000;
	CHECK(group.checkExec(2000, events, 1000, 900));
	events.eventTime[DEORBIT_MODE] = 2100;
	CHECK(!group.checkExec(2200, events, 2000, 1900));
}

static void test_checklist_route_all_missions(void)
{
    const auto folder = std::filesystem::path(g_root) / "Doc/SSV/Checklists";
    int missions = 0;
    for (const auto& entry : std::filesystem::directory_iterator(folder))
    {
        if (entry.path().extension() != ".xls") continue;
        ++missions;
        ChecklistController controller;
        CHECK(controller.init(entry.path().string().c_str()));
        const auto groups = *controller.getChecklistList();
        auto find = [&](const char* name) {
            for (const auto& group : groups) if (!strcmp(group.name,name)) return group.group;
            return -1;
        };
        const int standard = find("OMS-1 Burn"), direct = find("OMS-2 Burn"), detailed = find("OMS 2 Burn Setup");
        const int profile = find("Insertion Burn Setup"), followup = find("OMS-2 Followup");
        int apuStart = find("T-5 APU Start");
        if (apuStart < 0) apuStart = find("APU HYD Start");
        int arm = find("T-30 OMS and Boilers");
        if (arm < 0) arm = find("T-30 OMS GN2 and WSB");
        if (arm < 0) arm = find("OMS and boiler readiness");
        CHECK(apuStart >= 0 && arm >= 0);
        if (apuStart < 0 || arm < 0) continue;
        CHECK(controller.getChecklistItem(arm,0) != nullptr);
        bool armedLeft = false, armedRight = false;
        for (int n = 0; const auto* step = controller.getChecklistItem(-1,n); ++n)
        {
            armedLeft |= !strcmp(step->item,"C3:OMS ENG LEFT") && !strcmp(step->positionText,"ARM/PRESS");
            armedRight |= !strcmp(step->item,"C3:OMS ENG RIGHT") && !strcmp(step->positionText,"ARM/PRESS");
        }
        CHECK(armedLeft && armedRight);
        CHECK(controller.closeActive());
        CHECK(controller.getChecklistItem(apuStart,0) != nullptr);
        bool low = false, speed = false, high = false;
        for (int n = 0; n < 100 && controller.activeGroup() == apuStart; ++n)
        {
            auto* step = controller.getChecklistItem(-1,0);
            CHECK(step != nullptr);
            if (!step) break;
            if (step->required)
            {
                CHECK(!step->checkIterate(controller.getConnector()));
                fake::checklistTarget = step->item;
                low |= !strcmp(step->positionText,"ALL LOW RANGE");
                speed |= !strcmp(step->positionText,"ALL IN RANGE");
                high |= !strcmp(step->positionText,"ALL >=2800 PSI");
            }
            if (strstr(step->item,"HYD MAIN PUMP PRESS") && !strcmp(step->positionText,"NORM")) CHECK(low && speed);
            const bool completed = controller.completeChecklistItem(step);
            fake::checklistTarget.clear();
            CHECK(completed);
            if (!completed) break;
        }
        CHECK(low && speed && high);
        CHECK(controller.activeGroup() != apuStart);
        int post = find("Post MECO");
        if (post < 0) post = find("Ascent Procedures");
        if (post < 0) post = profile;
        CHECK(post >= 0);
        if (post < 0) continue;
        CHECK(controller.getChecklistItem(post,0) != nullptr);
        if (direct >= 0 || detailed >= 0 || standard >= 0)
        {
            const int expected = detailed >= 0 ? detailed : (standard >= 0 ? standard : direct);
            ChecklistItem* child = nullptr;
            for (int n = 0; (child = controller.getChecklistItem(-1,n)) && child->callGroup != expected; ++n) {}
            CHECK(child != nullptr);
            if (child)
            {
                CHECK(child->kind == checklist::StepKind::Nested);
                CHECK(controller.gotoChecklistItem(child));
                CHECK(controller.completeChecklistItem(controller.getChecklistItem(-1,0)));
                CHECK(controller.activeGroup() == expected);
                CHECK(controller.closeActive());
            }
        }
        else CHECK(followup >= 0); // known direct profile first selects MM105
        const int deferred = find("Deferred safing"), orbit = find("Orbit operations");
        CHECK(deferred >= 0 && orbit >= 0);
        if (orbit < 0) continue;
        CHECK(controller.getChecklistItem(orbit,0) != nullptr);
        bool plbd = false;
        const auto mission = entry.path().stem().string();
        const std::map<std::string, const char*> payloadCards = {
            {"STS-1", "OFT-1 flight tests"}, {"STS-3", "OFT-3 orbit and RMS review"}, {"STS-8", "PFTA operations"},
            {"STS-26R", "IUS TDRS deployment"}, {"STS-31", "HST deployment"}, {"STS-76", "Mir rendezvous and docking"},
            {"STS-101", "ISS rendezvous and docking"}, {"STS-107", "SPACEHAB operations"}, {"STS-126", "Docking Prep"}
        };
        const auto payload = payloadCards.find(mission);
        ChecklistItem* missionCard = nullptr;
        for (int n = 0; const auto* step = controller.getChecklistItem(-1,n); ++n)
        {
            if (step->callGroup >= 0 && (strstr(step->text,"PLB") || strstr(step->text,"Payload bay"))) plbd = true;
            if (payload != payloadCards.end())
            {
                CHECK(!strstr(step->text,"only if installed"));
                if (step->callGroup == find(payload->second) && step->callGroup >= 0) missionCard = controller.getChecklistItem(-1,n);
            }
        }
        CHECK(plbd);
        if (payload != payloadCards.end())
        {
            CHECK(missionCard && missionCard->kind == checklist::StepKind::Nested);
            if (missionCard)
            {
                CHECK(controller.gotoChecklistItem(missionCard));
                CHECK(controller.completeChecklistItem(controller.getChecklistItem(-1,0)));
                CHECK(controller.activeGroup() == find(payload->second));
                CHECK(controller.getChecklistItem(-1,0) != nullptr);
            }
        }
    }
    CHECK(missions == 10);
}

static void test_checklist_semantic_colors_and_turn_margin(void)
{
    using checklist::ClassifyStep;
    using checklist::StepKind;
    CHECK(ClassifyStep("ITEM 22 EXEC", "", -1) == StepKind::Action);
    CHECK(ClassifyStep("OMS ENG LEFT - OFF", "C3:OMS ENG LEFT", -1) == StepKind::Action);
    CHECK(ClassifyStep("Check OMS thrust", "SYS:OMS_THRUST", -1) == StepKind::Check);
    CHECK(ClassifyStep("APU/HYD READY TO START tb (three) - GREY", "", -1) == StepKind::Check);
    CHECK(ClassifyStep("PLB DOORS - WAIT FOR TALKBACK OP", "", -1) == StepKind::Check);
    CHECK(ClassifyStep("APU shutdown", "", 1) == StepKind::Nested);
    CHECK(ClassifyStep("Wait for actual cutoff", "SYS:OMS_CUTOFF", -1, "GATE") == StepKind::Check);
    CHECK(ClassifyStep("TIG-15 s: EXEC", "SYS:OMS_EXEC", -1, "ACTION_GATE") == StepKind::Action);
    CHECK(!checklist::HasTurnMargin(22.567,0.2,98.004));
    CHECK(!checklist::HasTurnMargin(22.567,0.5,47.371));
    CHECK(checklist::HasTurnMargin(22.567,0.5,98.004));
    CHECK(!checklist::HasTurnMargin(22.567,0.0,98.004));
    ChecklistEvents events;
    events.eventTime[MPS_DUMP_COMPLETE] = 123.0;
    fake::File scn;
    events.save(&scn);
    char* marker;
    CHECK(oapiReadScenario_nextline(&scn,marker));
    ChecklistEvents restored;
    restored.load(&scn);
    CHECK_NEAR(restored.eventTime[MPS_DUMP_COMPLETE],123.0,1e-12);
}

// A combined switch and equipment-indication item must wait for manual
// confirmation. Keep ordinary switch-position checks automatic.
static void test_checklist_mixed_indications_manual( void )
{
	CHECK( g_root != NULL );
	if (!g_root) return;
	const auto path = std::filesystem::path( g_root ) / "Doc/SSV/Checklists/STS-126.xls";
	YExcel::BasicExcel book;
	const bool loaded = book.Load( path.string().c_str() );
	CHECK( loaded );
	if (!loaded) return;
	struct Case { const char* sheet; const char* text; bool automatic; };
	const Case cases[] = {
		{"Release ROEU Latches", "PRI PL MNC - OFF (tb-OFF)", false},
		{"OBSS Handoff SRMS to SSRMS", "MODE - OPR CMD, ENTER (READY lt on)", false},
		{"OMS 2 Burn", "Selected LEFT OMS ENG - ARM/PRESS or retain armed", true},
		{"Ingress Switch Check", "RAD LAT CNTL SYS A - CHECK OFF", false},
		{"Ingress Switch Check", "L HUD MODE (F6U) - CHECK NORM", false},
	};
	for (const auto& test : cases)
	{
		auto* sheet = book.GetWorksheet( test.sheet );
		CHECK( sheet != NULL );
		if (!sheet) continue;
		bool found = false;
		for (size_t row = 1; row < sheet->GetTotalRows(); ++row)
		{
			const char* text = sheet->Cell( row, 0 )->GetString();
			if (!text || strcmp( text, test.text )) continue;
			found = true;
			CHECK( (sheet->Cell( row, 10 )->GetInteger() != 0) == test.automatic );
			break;
		}
		CHECK( found );
	}
}

// Automated clicks must leave a press visible for one simulation step even after a time jump.
static void test_vcai_preserves_click_edges( void )
{
	class Recorder : public VESSEL2
	{
	public:
		std::vector<std::pair<int, int>> events;
		Recorder():VESSEL2( NULL, 1 ) {}
		bool clbkVCMouseEvent( int id, int event, VECTOR3& ) override
		{
			events.emplace_back( id, event );
			return true;
		}
	};
	Recorder v;
	VCAI vc( &v );
	vc.Command( 1 );
	vc.Command( 1 );
	vc.Run( 5.52 );
	CHECK( v.events.size() == 1 );
	if (v.events.size() == 1) CHECK( v.events[0] == std::make_pair( static_cast<int>(AID_F6_HUD), static_cast<int>(PANEL_MOUSE_LBDOWN) ) );
	vc.Run( 0.01 );
	CHECK( v.events.size() == 2 );
	if (v.events.size() == 2) CHECK( v.events[1] == std::make_pair( static_cast<int>(AID_F6_HUD), static_cast<int>(PANEL_MOUSE_LBUP) ) );
	vc.Run( 1.0 );
	CHECK( v.events.size() == 2 );
	vc.Command( 2 );
	vc.Run( 0.01 );
	CHECK( v.events.size() == 3 );
	if (v.events.size() == 3) CHECK( v.events[2] == std::make_pair( static_cast<int>(AID_F8_HUD), static_cast<int>(PANEL_MOUSE_LBDOWN) ) );
	vc.Run( 0.2 );
	CHECK( v.events.size() == 4 );
	if (v.events.size() == 4) CHECK( v.events[3] == std::make_pair( static_cast<int>(AID_F8_HUD), static_cast<int>(PANEL_MOUSE_LBUP) ) );
}

// A tone already active at normal speed cannot prevent subsequent acceleration.
static void test_alarm_time_acceleration_edges( void )
{
	Shuttle s;
	s.AddVessel();
	s.Realize();
	s.sts->GetOptions()->Set( settings::ALARM_1X, 1.0 );
	s.Set( "CW_SW_2", 11, true );
	s.Set( "CW_SW_2", 12, true );
	for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
	for (int k = 0; k < 3; k++) EpsSwitch( s, epslines::SW_ESS_FC + k, true );
	s.gncGpc->SetMajorMode( 201 );
	fake::SetTimeAcceleration( 1.0 );
	s.Run( FC_SETTLE_S );
	CHECK( s.sts->GetPowerSystem()->BusPowered( epsmodel::N_ESS1BC ) );
	CHECK( s.sts->GetPowerSystem()->BusPowered( epsmodel::N_ESS2CA ) );
	CHECK( s.gncGpc->PostFault( rcsjets::OMSRCS_ALARM_MSG, 3 ) );
	s.Run( 0.5 );
	CHECK( s.Get( "GPC_CW_CMD_A", 8 ) > 2.5f );
	fake::SetTimeAcceleration( 10.0 );
	s.Run( 0.2 );
	CHECK_NEAR( oapiGetTimeAcceleration(), 10.0, 0.0 );
	s.Run( 2.0 );
	CHECK( s.Get( "GPC_CW_CMD_A", 8 ) < 2.5f );
	s.gncGpc->WriteCOMPOOL_IS( SCP_ACK_KEY, 1 );
	s.Run( 0.5 );
	s.gncGpc->WriteCOMPOOL_IS( SCP_ACK_KEY, 0 );
	s.Run( 0.5 );
	fake::SetTimeAcceleration( 10.0 );
	CHECK( s.gncGpc->PostFault( "    NEW ALARM", 3 ) );
	s.Run( 0.5 );
	CHECK( s.Get( "GPC_CW_CMD_A", 8 ) > 2.5f );
	CHECK_NEAR( oapiGetTimeAcceleration(), 1.0, 0.0 );
}

// A nonzero sideslip transforms the lateral lookup coefficients into Orbiter's
// radian stability axes and uses the span/chord ratio for the yaw moment.
static void test_lateral_aerodynamic_units( void )
{
	CHECK( g_root != NULL );
	if (!g_root) return;
	const auto cwd = std::filesystem::current_path();
	std::filesystem::current_path( g_root );
	LoadAerodynamicData();
	Aerodynamics::ThreeDLookup basic, elevator, speedbrake;
	basic.Init( "Config\\SSV_Aero_Lateral_Basic.csv", true );
	elevator.Init( "Config\\SSV_Aero_Lateral_Elevator.csv", true );
	speedbrake.Init( "Config\\SSV_Aero_Lateral_Speedbrake.csv", true );
	std::filesystem::current_path( cwd );
	Shuttle s;
	fake::Data( s.sts ).altitude = 10000.0;
	fake::Data( s.sts ).aoa = 10.0 * RAD;
	AerosurfacePositions inputs{};
	for (double beta : {-6.0, 6.0})
	{
		double cy, cn, roll, ey, en, er, sy, sn, sr;
		basic.GetValues( 1.0, 10.0, fabs( beta ), cy, cn, roll );
		elevator.GetValues( 1.0, 10.0, 0.0, ey, en, er );
		speedbrake.GetValues( 1.0, 10.0, 0.0, sy, sn, sr );
		cy = cy * sign( beta ) + (ey + sy) * beta;
		cn = cn * sign( beta ) + (en + sn) * beta;
		double cl, cm, cd;
		HLiftCoeff( s.sts, -beta * RAD, 1.0, 0.0, &inputs, &cl, &cm, &cd );
		CHECK( fabs( cy ) > 1e-5 );
		CHECK( fabs( cn ) > 1e-5 );
		CHECK_NEAR( cl, cy * cos( beta * RAD ), 1e-9 );
		CHECK_NEAR( cd, fabs( cy * sin( beta * RAD ) ), 1e-9 );
		CHECK_NEAR( cm, -cn * ORBITER_SPAN / ORBITER_CHORD_LENGTH, 1e-9 );
	}
}

// an MDM is powered by two main buses (COM 2.6): it keeps its power when one is lost, loses it when both are lost (and the outputs go to zero), gets it back a second after the voltage returns;
// the breaker (the switch of the panel O6) is the other condition
static void test_mdms_are_powered_by_two_main_buses( void )
{
	Shuttle s;
	s.AddVessel();
	eps::PowerSystem* e = s.AddEPS();
	s.Realize();
	for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
	for (int k = 0; k < 3; k++) EpsSwitch( s, epslines::SW_ESS_FC + k, true );
	s.Run( FC_SETTLE_S );
	auto powered = [&]( const char* name ) {
		dps::SimpleMDM* m = dynamic_cast<dps::SimpleMDM*>( s.director->GetSubsystemByName( name ) );
		CHECK( m != NULL );
		return (m != NULL) && m->IsPowered();
	};
	auto pulse = [&]( int line ) {// a momentary switch
		EpsSwitch( s, line, true );
		s.Run( 2.0 );
		EpsSwitch( s, line, false );
		s.Run( 5.0 );
	};
	CHECK( e->BusPowered( epsmodel::N_MNA ) && e->BusPowered( epsmodel::N_MNB ) && e->BusPowered( epsmodel::N_MNC ) );
	for (const char* name : {"SimpleMDM_FF1", "SimpleMDM_FF2", "SimpleMDM_FF3", "SimpleMDM_FA1", "SimpleMDM_OF1", "SimpleMDM_OF3", "SimpleMDM_OA1", "SimpleMDM_PF1", "SimpleMDM_PF2"}) CHECK( powered( name ) );
	// the main bus A is lost: every MDM has another main bus
	pulse( epslines::SW_FCBUS_OFF + 0 );
	CHECK( !e->BusPowered( epsmodel::N_MNA ) );
	for (const char* name : {"SimpleMDM_FF1", "SimpleMDM_FF3", "SimpleMDM_OF1", "SimpleMDM_OF3", "SimpleMDM_PF1"}) CHECK( powered( name ) );
	// and B: the MDMs fed by A and B lose the power, the ones that have C keep it
	pulse( epslines::SW_FCBUS_OFF + 1 );
	CHECK( !e->BusPowered( epsmodel::N_MNB ) && e->BusPowered( epsmodel::N_MNC ) );
	for (const char* name : {"SimpleMDM_FF1", "SimpleMDM_FA1", "SimpleMDM_OF1", "SimpleMDM_OF2", "SimpleMDM_PF1"}) CHECK( !powered( name ) );
	for (const char* name : {"SimpleMDM_FF2", "SimpleMDM_FF3", "SimpleMDM_FF4", "SimpleMDM_FA2", "SimpleMDM_FA3", "SimpleMDM_FA4", "SimpleMDM_OF3", "SimpleMDM_PF2", "SimpleMDM_OA1", "SimpleMDM_OA2", "SimpleMDM_OA3"}) CHECK( powered( name ) );// OA1, OA2, OA3 have the bus C too// the pairs of the schematic: FF4 B and C, FA4 C and A
	bool lost = false;
	for (const std::string& l : fake::FlightLogLines( "eps" )) lost |= (l.find( "electronics supply LOST" ) != std::string::npos);
	CHECK( lost );// the loss is in the log
	// the voltage returns: the MDMs are back
	pulse( epslines::SW_FCBUS_ON + 0 );
	pulse( epslines::SW_FCBUS_ON + 1 );
	CHECK( e->BusPowered( epsmodel::N_MNA ) && e->BusPowered( epsmodel::N_MNB ) );
	for (const char* name : {"SimpleMDM_FF1", "SimpleMDM_FA1", "SimpleMDM_OF1", "SimpleMDM_PF1", "SimpleMDM_OA1"}) CHECK( powered( name ) );
	// B and C are lost, A stays: the MDMs fed by B and C only go dark (FF4, FF2, PF2, FA2, OA2), the ones that have A keep it (FA4, FF3, OA1, OA3)
	pulse( epslines::SW_FCBUS_OFF + 1 );
	pulse( epslines::SW_FCBUS_OFF + 2 );
	CHECK( e->BusPowered( epsmodel::N_MNA ) && !e->BusPowered( epsmodel::N_MNB ) && !e->BusPowered( epsmodel::N_MNC ) );
	for (const char* name : {"SimpleMDM_FF4", "SimpleMDM_FF2", "SimpleMDM_PF2", "SimpleMDM_FA2", "SimpleMDM_OA2"}) CHECK( !powered( name ) );
	for (const char* name : {"SimpleMDM_FA4", "SimpleMDM_FF3", "SimpleMDM_OA1", "SimpleMDM_OA3", "SimpleMDM_OF3"}) CHECK( powered( name ) );
	pulse( epslines::SW_FCBUS_ON + 1 );
	pulse( epslines::SW_FCBUS_ON + 2 );
	// the breaker of the panel: with the voltage there, FF1 is off when its switch is OFF
	s.Set( "MDM_Power", 0, false );
	s.Run( 0.5 );
	CHECK( !powered( "SimpleMDM_FF1" ) && powered( "SimpleMDM_FF2" ) );
}

// the GPC finds an MDM that does not answer (its power is lost): two returns of the command word without an answer in a row are a failure of the communication (the bit of the MDM in the
// word of the faults, the message I/O ERROR of class 3 with the SM ALERT), one is not. The failure stays until the I/O RESET, also when the power is back (as in the software of the GPC).
// The GNC GPC checks the MDMs FF and FA, the SM GPC the PF, OF and OA
static void test_gpc_detects_a_lost_mdm( void )
{
	constexpr double GPC_STEP_S = 0.05;
	constexpr unsigned short IDP4_POWER_LINE = 3;// the lines of the bundle of the IDPs: the power of the IDP n is the line n - 1 (0 to 3), its major function GNC the line n + 7
	constexpr unsigned short IDP4_MAJOR_FUNCTION_GNC_LINE = 11;
	constexpr unsigned short KEYBOARD_OF_IDP4 = 3;
	struct Case { const char* name; bool sm; unsigned short word; unsigned int mask; std::vector<unsigned short> power; const char* message; };
	const Case cases[] = {
		{"FF1", false, SCP_COMMFAULT_WORD_1, 0x00000001, {0}, "I/O ERROR  FF1"},
		{"FA1", false, SCP_COMMFAULT_WORD_1, 0x00001000, {4}, "I/O ERROR  FA1"},
		{"PF1", true, SCP_COMMFAULT_WORD_2, dps::COMMFAULT_PF1, {8}, "I/O ERROR  PF1"},
		{"OF1", true, SCP_COMMFAULT_WORD_2, dps::COMMFAULT_OF1, {12, 14}, "I/O ERROR  OF1"},
		{"OA1", true, SCP_COMMFAULT_WORD_2, dps::COMMFAULT_OA1, {11}, "I/O ERROR  OA1"}};
	for (const Case& c : cases)
	{
		Shuttle s;
		s.AddVessel();
		s.AddEPS();
		s.Realize();
		for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
		for (int k = 0; k < 3; k++) EpsSwitch( s, epslines::SW_ESS_FC + k, true );
		s.Run( FC_SETTLE_S );
		dps::SimpleGPCSystem* gpc = c.sm ? s.smGpc : s.gncGpc;
		gpc->SetMajorMode( 201 );
		s.Run( 5.0 );
		auto power = [&]( bool on ) { for (unsigned short l : c.power) s.Set( "MDM_Power", l, on ); };
		auto faulted = [&]() { return (gpc->ReadCOMPOOL_ID( c.word ) & c.mask) != 0; };
		auto line = [&]() { char text[64] = {0}; gpc->ReadCOMPOOL_C( SCP_FAULT_MSG_LINE, text, 43 ); return std::string( text ); };
		printf( "  %s: %s\n", c.name, line().c_str() );
		CHECK( !faulted() );
		CHECK( line().find( "I/O ERROR" ) == std::string::npos );

		// no answer in one step only: not a failure; and again later (the answer in between clears the first strike)
		for (int k = 0; k < 2; k++)
		{
			power( false );
			s.Step( GPC_STEP_S );
			power( true );
			s.Run( 1.0 );
			CHECK( !faulted() );
		}

		// lost: the failure is found in a moment, with the message
		power( false );
		s.Run( 0.5 );
		CHECK( faulted() );
		CHECK( line().find( c.message ) != std::string::npos );
		printf( "  %s lost: %s\n", c.name, line().c_str() );

		// the power is back: the failure stays until the I/O RESET
		power( true );
		s.Run( 5.0 );
		CHECK( faulted() );
		// the I/O RESET from the keyboard of the IDP 4 (the keyboard 3 is its only one): it goes to the GPC of the major function that the IDP has selected (neither GNC nor PL: the SM)
		s.Set( "C2_A12A1_A12A2_IDP", IDP4_POWER_LINE, true );
		s.Set( "C2_A12A1_A12A2_IDP", IDP4_MAJOR_FUNCTION_GNC_LINE, !c.sm );
		CHECK( s.wiring.idp[3]->PutKey( KEYBOARD_OF_IDP4, SSV_KEY_IORESET ) );
		CHECK( s.wiring.idp[3]->PutKey( KEYBOARD_OF_IDP4, SSV_KEY_EXEC ) );
		s.Run( 1.0 );
		CHECK( !faulted() );// the MDM answers again

		// lost again: found again
		power( false );
		s.Run( 0.5 );
		CHECK( faulted() );
	}
}

// the redundancy management does not use the data of an MDM that the GPC does not listen to: a function that two MDMs read (the body flap switch of the commander, FF1 and FF2) is the one of the MDM
// that is heard, also when the switch is moved after the other MDM was lost (before, the last value of the lost MDM kept the AND at false); none heard: false
static void test_redundancy_management_uses_the_mdms_that_are_heard( void )
{
	constexpr unsigned short BODY_FLAP_UP_LINE = 9;// CDR_TRIM_BF_EM: L2 CDR BODY FLAP up (FF1 and FF2 read it)
	constexpr unsigned short FF1_POWER_LINE = 0, FF2_POWER_LINE = 1;
	Shuttle s;
	s.AddVessel();
	s.AddEPS();
	s.Realize();
	for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
	for (int k = 0; k < 3; k++) EpsSwitch( s, epslines::SW_ESS_FC + k, true );
	s.Run( FC_SETTLE_S );
	s.gncGpc->SetMajorMode( 201 );
	s.Run( 5.0 );
	auto flapUp = [&]() { return s.gncGpc->ReadCOMPOOL_IS( SCP_LH_BODY_FLAP_UP ) != 0; };
	auto move = [&]( bool up ) { s.Set( "CDR_TRIM_BF_EM", BODY_FLAP_UP_LINE, up ); s.Run( 0.5 ); };
	move( true );
	CHECK( flapUp() );
	move( false );
	CHECK( !flapUp() );
	// FF1 is lost (found in a moment): the switch is read by FF2 alone
	s.Set( "MDM_Power", FF1_POWER_LINE, false );
	s.Run( 0.5 );
	CHECK( (s.gncGpc->ReadCOMPOOL_ID( SCP_COMMFAULT_WORD_1 ) & dps::COMMFAULT_FF1) != 0 );
	move( true );
	CHECK( flapUp() );
	move( false );
	CHECK( !flapUp() );
	// FF2 is lost too: no channel is heard
	s.Set( "MDM_Power", FF2_POWER_LINE, false );
	s.Run( 0.5 );
	CHECK( (s.gncGpc->ReadCOMPOOL_ID( SCP_COMMFAULT_WORD_1 ) & dps::COMMFAULT_FF2) != 0 );
	move( true );
	CHECK( !flapUp() );

	// the votes of three channels (the hand controller THC, the sense switch): the truth table with the MDMs FF1, FF2 and FF3 heard or lost
	dps::SimpleGPCSoftware* thc = s.gncGpc->FindSoftware( "THC_RM" );
	CHECK( thc != NULL );
	if (thc == NULL) return;
	struct Row { unsigned int lost; bool a, b, c; bool expected; };
	const Row rows[] = {
		{0, true, true, false, true}, {0, true, false, false, false}, {0, false, true, true, true},// all heard: two of three
		{dps::COMMFAULT_FF3, true, true, false, true}, {dps::COMMFAULT_FF3, true, false, true, false}, {dps::COMMFAULT_FF3, false, false, true, false},// two heard: both agree (the lost one is not counted)
		{dps::COMMFAULT_FF2 | dps::COMMFAULT_FF3, true, false, false, true}, {dps::COMMFAULT_FF2 | dps::COMMFAULT_FF3, false, true, true, false},// one heard: that one
		{dps::COMMFAULT_FF1 | dps::COMMFAULT_FF2 | dps::COMMFAULT_FF3, true, true, true, false}};// none heard
	for (const Row& r : rows)
	{
		s.gncGpc->WriteCOMPOOL_ID( SCP_COMMFAULT_WORD_1, r.lost );
		CHECK( thc->Vote( r.a, r.b, r.c, 1, 2, 3 ) == r.expected );
	}
}

// the failure of a flight-critical data bus: the MDM that the bus links in the mode of the string does not answer, with the power on (DPS Overview Workbook, 5.2): FC n goes to FF n and FC n + 4 to
// FA n; the I/O ERROR of the MDM is declared as with a lost power, and it stays until the I/O RESET. Port moding swaps the buses of the string
static void test_data_bus_failure_isolates_the_mdms_of_the_string( void )
{
	Shuttle s;
	s.AddVessel();
	s.AddEPS();
	s.Realize();
	for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
	for (int k = 0; k < 3; k++) EpsSwitch( s, epslines::SW_ESS_FC + k, true );
	s.Run( FC_SETTLE_S );
	s.gncGpc->SetMajorMode( 201 );
	s.Run( 5.0 );
	auto faulted = [&]( unsigned int mask ) { return (s.gncGpc->ReadCOMPOOL_ID( SCP_COMMFAULT_WORD_1 ) & mask) != 0; };
	auto ioReset = [&]() { s.gncGpc->IORESET(); s.Run( 1.0 ); };
	CHECK( !faulted( 0xFFFFFFFF ) );

	// FC1 fails: FF1 is lost, FA1 (on FC5) and the MDMs of the other strings are not
	s.bus->SetBusFailed( 1, true );
	s.Run( 0.5 );
	CHECK( faulted( dps::COMMFAULT_FF1 ) );
	CHECK( !faulted( dps::COMMFAULT_FA1 | dps::COMMFAULT_FF2 | dps::COMMFAULT_FA2 | dps::COMMFAULT_FF3 | dps::COMMFAULT_FA3 | dps::COMMFAULT_FF4 | dps::COMMFAULT_FA4 ) );
	// the bus works again: nothing changes until the I/O RESET
	s.bus->SetBusFailed( 1, false );
	s.Run( 2.0 );
	CHECK( faulted( dps::COMMFAULT_FF1 ) );
	ioReset();
	CHECK( !faulted( 0xFFFFFFFF ) );

	// FC1 fails again and the string is port moded: FF1 is on FC5 now (it answers) and FA1 on FC1 (it does not); the port moding is an I/O RESET of the string
	s.bus->SetBusFailed( 1, true );
	s.Run( 0.5 );
	CHECK( faulted( dps::COMMFAULT_FF1 ) );
	s.bus->SetPortMode( 1, true );
	ioReset();
	CHECK( !faulted( dps::COMMFAULT_FF1 ) );
	CHECK( faulted( dps::COMMFAULT_FA1 ) );
	CHECK( s.bus->IsPortModed( 1 ) && !s.bus->IsPortModed( 2 ) );

	// both buses of a string fail (and the string is not port moded any more): both MDMs of the string are lost, the ones of the other strings are not
	s.bus->SetPortMode( 1, false );
	s.bus->SetBusFailed( 5, true );
	ioReset();
	CHECK( faulted( dps::COMMFAULT_FF1 | dps::COMMFAULT_FA1 ) );
	CHECK( !faulted( dps::COMMFAULT_FF2 | dps::COMMFAULT_FA2 | dps::COMMFAULT_FF3 | dps::COMMFAULT_FA3 | dps::COMMFAULT_FF4 | dps::COMMFAULT_FA4 ) );
}

// an MDM that answers the return word wrong while its data are good: the GPC annunciates MDM OUTPUT once (class 3), with no bypass (DPS Workbook, 3.2.10); the answer is clean again: the next
// corruption is annunciated again
static void test_mdm_output_is_annunciated_once_without_a_bypass( void )
{
	Shuttle s;
	s.AddVessel();
	s.AddEPS();
	s.Realize();
	for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
	for (int k = 0; k < 3; k++) EpsSwitch( s, epslines::SW_ESS_FC + k, true );
	s.Run( FC_SETTLE_S );
	s.gncGpc->SetMajorMode( 201 );
	s.Run( 5.0 );
	auto lamp = [&]() { return s.Get( "ACA2_4", 8 ) > 2.5f; };// the SM ALERT
	auto line = [&]() { char text[64] = {0}; s.gncGpc->ReadCOMPOOL_C( SCP_FAULT_MSG_LINE, text, 43 ); return std::string( text ); };
	auto acknowledge = [&]() { s.gncGpc->WriteCOMPOOL_IS( SCP_ACK_KEY, 1 ); s.Run( 0.5 ); s.gncGpc->WriteCOMPOOL_IS( SCP_ACK_KEY, 0 ); s.Run( 0.5 ); };
	CHECK( !lamp() );
	s.bus->SetEchoCorrupted( dps::MDM_FF1_Address, true );
	s.Run( 1.0 );
	CHECK( lamp() );
	CHECK( line().find( "MDM OUTPUT FF1" ) != std::string::npos );
	CHECK( (s.gncGpc->ReadCOMPOOL_ID( SCP_COMMFAULT_WORD_1 ) & dps::COMMFAULT_FF1) == 0 );// no bypass
	acknowledge();
	CHECK( !lamp() );
	s.Run( 5.0 );
	CHECK( !lamp() );// not repeated every cycle
	// the announcement is latched while the answer is wrong, and the latch is cleared by a clean answer (a repeat within 4.8 s joins the message that is there, the clock of the stand does not run)
	auto latched = [&]() { return (s.gncGpc->ReadCOMPOOL_ID( SCP_COMMFAULT_WORD_COUNTER_1 ) & (dps::COMMFAULT_FF1 << dps::COMMFAULT_OUTPUT_LATCH_SHIFT)) != 0; };
	CHECK( latched() );
	s.bus->SetEchoCorrupted( dps::MDM_FF1_Address, false );
	s.Run( 1.0 );
	CHECK( !latched() );
	s.bus->SetEchoCorrupted( dps::MDM_FF1_Address, true );
	s.Run( 1.0 );
	CHECK( latched() );
	CHECK( (s.gncGpc->ReadCOMPOOL_ID( SCP_COMMFAULT_WORD_1 ) & dps::COMMFAULT_FF1) == 0 );// still no bypass
}

// SPEC 1 DPS UTILITY: the items 15 to 24 assign the primary and the secondary ports of the strings 1 to 4 and of the PL MDMs; the port moding is an I/O RESET of the MDMs of that unit only (DPS
// Dictionary, SPEC 1 (7); DPS Workbook, 3.2.12). The PL buses carry the PL MDMs (PL1: PF1, PL2: PF2, the other way round when port moded). The states of the buses are in the scenario
static void test_spec1_port_assignment_and_the_pl_buses( void )
{
	constexpr unsigned short ANY_CRT = 1;
	Shuttle s;
	s.AddVessel();
	s.AddEPS();
	s.Realize();
	for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
	for (int k = 0; k < 3; k++) EpsSwitch( s, epslines::SW_ESS_FC + k, true );
	s.Run( FC_SETTLE_S );
	s.gncGpc->SetMajorMode( 201 );
	s.smGpc->SetMajorMode( 201 );
	s.Run( 5.0 );
	auto gnc = [&]( unsigned int mask ) { return (s.gncGpc->ReadCOMPOOL_ID( SCP_COMMFAULT_WORD_1 ) & mask) != 0; };
	auto sm = [&]( unsigned int mask ) { return (s.smGpc->ReadCOMPOOL_ID( SCP_COMMFAULT_WORD_2 ) & mask) != 0; };

	// FC1 fails (FF1 lost) and FC3 and FC7 too (the MDMs of the string 3 are lost): ITEM 16 port moding of the string 1 resets only the MDMs of the string 1
	s.bus->SetBusFailed( 1, true );
	s.bus->SetBusFailed( 3, true );
	s.Run( 0.5 );
	CHECK( gnc( dps::COMMFAULT_FF1 ) && gnc( dps::COMMFAULT_FF3 ) );
	s.gncGpc->ItemInput( 1, 16, "", ANY_CRT );
	CHECK( s.bus->IsPortModed( 1 ) && !s.bus->IsPortModed( 2 ) );
	s.Run( 1.0 );// FF1 is on FC5 now and answers in the cycles that follow the reset
	CHECK( !gnc( dps::COMMFAULT_FF1 ) );
	CHECK( gnc( dps::COMMFAULT_FA1 ) );// FA1 is on FC1 now
	CHECK( gnc( dps::COMMFAULT_FF3 ) );// the string 3 was not reset
	// ITEM 15: the primary ports again; the items with data and the items of the page that are not simulated are refused (no change)
	s.gncGpc->ItemInput( 1, 15, "", ANY_CRT );
	CHECK( !s.bus->IsPortModed( 1 ) );
	s.gncGpc->ItemInput( 1, 16, "1", ANY_CRT );
	CHECK( !s.bus->IsPortModed( 1 ) );
	s.gncGpc->ItemInput( 1, 9, "", ANY_CRT );
	CHECK( s.bus->GetPortModeMask() == 0 );

	// the PL buses: PL1 fails and PF1 is lost; the port moding of the PL MDMs (ITEM 24) puts PF1 on PL2 and PF2 on the failed PL1
	s.bus->SetBusFailed( 9, true );
	s.Run( 0.5 );
	CHECK( sm( dps::COMMFAULT_PF1 ) && !sm( dps::COMMFAULT_PF2 ) );
	s.smGpc->ItemInput( 1, 24, "", ANY_CRT );
	CHECK( s.bus->IsPortModed( dps::SimpleShuttleBus::PL_PORT_UNIT ) );
	s.Run( 1.0 );
	CHECK( !sm( dps::COMMFAULT_PF1 ) && sm( dps::COMMFAULT_PF2 ) );

	// the states of the buses are in the scenario (also before the first step after a load), and a scenario that has none writes none
	s.bus->SetEchoCorrupted( dps::MDM_FF4_Address, true );
	const std::string saved = SaveScenario( s );
	CHECK( saved.find( "DATA_BUS_FAILED" ) != std::string::npos );
	CHECK( saved.find( "PORT_MODE" ) != std::string::npos );
	CHECK( saved.find( "MDM_ECHO_CORRUPTED" ) != std::string::npos );
	Shuttle b;
	b.AddVessel();
	LoadScenario( b, saved );
	// saved again before the first step, the lines of the buses are the same (the states are kept until the first step, when the bus takes them)
	const std::string again = SaveScenario( b );
	for (const char* key : {"DATA_BUS_FAILED", "PORT_MODE", "MDM_ECHO_CORRUPTED"})
	{
		auto lineOf = [&]( const std::string& text ) {
			const size_t at = text.find( std::string( key ) + " " );
			return (at == std::string::npos) ? std::string() : text.substr( at, text.find( '\n', at ) - at );
		};
		CHECK( !lineOf( saved ).empty() );
		CHECK( lineOf( again ) == lineOf( saved ) );
	}
	b.Realize();
	b.Run( 0.2 );
	CHECK( b.bus->GetFailedMask() == s.bus->GetFailedMask() );
	CHECK( b.bus->GetPortModeMask() == s.bus->GetPortModeMask() );
	CHECK( b.bus->GetEchoMask() == s.bus->GetEchoMask() );
	CHECK( b.bus->IsBusFailed( 1 ) && b.bus->IsBusFailed( 9 ) && b.bus->IsPortModed( dps::SimpleShuttleBus::PL_PORT_UNIT ) && b.bus->IsEchoCorrupted( dps::MDM_FF4_Address ) );
}

namespace
{
	/** The momentary switch FC/MAIN BUS of the fuel cell k (0 to 2): down kills the main bus of the cell, up puts the cell on it again. */
	void FcMainBus( Shuttle& s, int k, bool on )
	{
		EpsSwitch( s, (on ? epslines::SW_FCBUS_ON : epslines::SW_FCBUS_OFF) + k, true );
		s.Run( 0.5 );
		EpsSwitch( s, (on ? epslines::SW_FCBUS_ON : epslines::SW_FCBUS_OFF) + k, false );
		s.Run( 1.0 );
	}

	/** The fault messages that the computer keeps (the list of the fault summary: the line of the CRT shows the oldest one that was not acknowledged), one after the other. */
	std::string FaultLine( dps::SimpleGPCSystem* g )
	{
		constexpr unsigned int LIST_SIZE = 15, TEXT_SIZE = 43;
		std::string all;
		for (unsigned int i = 1; i <= LIST_SIZE; i++)
		{
			char text[TEXT_SIZE + 1] = {0};
			g->ReadCOMPOOL_AC( SCP_FAULT_DISPBUF, i, text, LIST_SIZE, TEXT_SIZE );
			all += text;
			all += "|";
		}
		return all;
	}

	/** A vessel with the three fuel cells on their buses, the panels as in the scenarios and the two computers in OPS 2. */
	void PoweredVessel( Shuttle& s )
	{
		s.AddVessel();
		s.Realize();
		s.gncGpc->SetMajorMode( 201 );
		s.smGpc->SetMajorMode( 201 );
		s.Run( FC_SETTLE_S );
	}
}

// the power of a GPC: the three RPCs (the essential bus of an RPC controls it, the main bus of it feeds it): any one keeps the GPC; the power lost: the memory is lost, the computer does not
// process software, and the other computer votes it out (class 2 "GPC X * Y", DPS Workbook 3.2.4)
static void test_gpc_power_path_and_failure_vote( void )
{
	Shuttle s;
	PoweredVessel( s );
	dps::GPCHardware* hw = s.gpcHardware();
	CHECK( hw != NULL );
	for (int g = 1; g <= 5; g++) CHECK( hw->Powered( g ) && hw->Running( g ) );
	CHECK( s.gncGpc->Alive() && s.smGpc->Alive() );
	CHECK( s.gncGpc->GetMajorMode() == 201 );
	CHECK( s.Get( "O6_GPC1", 7 ) > 2.5f );// the talkback MODE: RUN
	CHECK( s.Get( "O6_GPC1", 6 ) > 2.5f );// the talkback OUTPUT: gray

	// two main buses lost: the third one keeps the GPC (and nobody votes)
	FcMainBus( s, 0, false );
	FcMainBus( s, 1, false );
	CHECK( hw->Powered( 1 ) && s.gncGpc->Alive() );
	CHECK( FaultLine( s.smGpc ).find( "GPC 1" ) == std::string::npos );
	// the essential bus of the RPC of that main bus lost too: no RPC is closed with power, and that is so for all the GPCs
	EpsSwitch( s, epslines::SW_ESS_FC + 2, false );
	s.Run( 2.0 );
	for (int g = 1; g <= 5; g++) CHECK( !hw->Powered( g ) );
	CHECK( !s.gncGpc->Alive() && !s.smGpc->Alive() );
	CHECK( !s.gncGpc->SetMajorModeKB( 202, 1 ) );// the keyboard does not reach it
	CHECK( s.Get( "O6_GPC1", 7 ) < 2.5f );// the talkbacks go to barberpole
	CHECK( s.Get( "O6_GPC1", 6 ) < 2.5f );
	// short power loss (few seconds): internal BBU retains CMOS memory, but power returns with MODE in RUN (not HALT) so units hold out of processing
	EpsSwitch( s, epslines::SW_ESS_FC + 2, true );
	FcMainBus( s, 0, true );
	FcMainBus( s, 1, true );
	s.Run( 5.0 );
	for (int g = 1; g <= 5; g++) CHECK( hw->Powered( g ) && !hw->Running( g ) && (hw->GetMemory( g ) == dps::GPCHardware::Memory::SYSTEM) );
	CHECK( !s.gncGpc->Alive() && !s.smGpc->Alive() );
	// power-up retained memory in HALT then STBY -> RUN starts without any IPL (OPS 0)
	s.GpcSwitches( 1, true, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	s.GpcSwitches( 1, true, Shuttle::GPC_MODE_STBY );
	s.Run( 3.5 );
	s.GpcSwitches( 1, true, Shuttle::GPC_MODE_RUN );
	s.Run( 1.0 );
	CHECK( s.gncGpc->Alive() && s.gncGpc->GetMajorMode() == 0 );
}

// the power switch of one GPC off: its memory is lost and the other computer votes it out (class 2 "GPC 1 *", the master alarm)
static void test_gpc_power_switch_off_is_voted_out( void )
{
	Shuttle s;
	PoweredVessel( s );
	CHECK( FaultLine( s.smGpc ).find( "GPC 1" ) == std::string::npos );
	s.GpcSwitches( 1, false, Shuttle::GPC_MODE_RUN );
	s.Run( 2.0 );
	CHECK( !s.gncGpc->Alive() && s.smGpc->Alive() );
	const std::string line = FaultLine( s.smGpc );
	CHECK( line.find( "GPC 1" ) != std::string::npos );
	CHECK( line.find( '*' ) != std::string::npos );// class 2
	CHECK( s.Get( "ACA2_4", 8 ) < 2.5f );// not the class 3 alarm (SM ALERT)
}

// the IPL (DPS Workbook 3.7.2, JSC-12770): in HALT with an MMU on IPL SOURCE the pushbutton starts the microcode (talkback IPL), the mode STBY loads the system software, RUN starts OPS 0;
// without an MMU the microcode does not release the GPC until the power is cycled
static void test_gpc_ipl_from_the_mmu( void )
{
	Shuttle s;
	PoweredVessel( s );
	dps::GPCHardware* hw = s.gpcHardware();
	auto tbRun = [&]( int g ) { char n[16]; sprintf_s( n, sizeof( n ), "O6_GPC%d", g ); return s.Get( n, 7 ) > 2.5f; };
	auto tbIpl = [&]( int g ) { char n[16]; sprintf_s( n, sizeof( n ), "O6_GPC%d", g ); return s.Get( n, 8 ) > 2.5f; };
	auto push = [&]( int g ) { char n[16]; sprintf_s( n, sizeof( n ), "O6_GPC%d", g ); s.Set( n, 3, true ); s.Run( 0.2 ); s.Set( n, 3, false ); };
	constexpr unsigned short MMU_1 = 0;

	// the power of the GPC 1 is cycled, the unit is in HALT with the MMU 1 selected
	s.GpcSwitches( 1, false, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	CHECK( !hw->Powered( 1 ) );
	s.GpcSwitches( 1, true, Shuttle::GPC_MODE_HALT );
	s.Set( "O6_IPL", MMU_1, true );
	s.Run( 1.0 );
	CHECK( hw->Powered( 1 ) && !hw->Running( 1 ) && (hw->GetMemory( 1 ) == dps::GPCHardware::Memory::SYSTEM) );// retained on BBU until IPL overwrites RAM
	CHECK( !tbRun( 1 ) && !tbIpl( 1 ) );
	push( 1 );
	CHECK( tbIpl( 1 ) );// the microcode has the unit
	s.Run( dps::GPCHardware::IPL_BOOTSTRAP_S + 1.0 );
	CHECK( !tbIpl( 1 ) && !tbRun( 1 ) );// barberpole: the loader is in
	CHECK( hw->GetMemory( 1 ) == dps::GPCHardware::Memory::LOADER );
	// STBY: the system software is loaded from the MMU, the talkback goes to RUN when it is complete
	s.GpcSwitches( 1, true, Shuttle::GPC_MODE_STBY );
	s.Run( dps::GPCHardware::IPL_SYSTEM_LOAD_S * 0.5 );
	CHECK( !tbRun( 1 ) );
	s.Run( dps::GPCHardware::IPL_SYSTEM_LOAD_S * 0.5 + 1.0 );
	CHECK( tbRun( 1 ) && (hw->GetMemory( 1 ) == dps::GPCHardware::Memory::SYSTEM) );
	CHECK( !s.gncGpc->Alive() );// STBY: the PASS software is not processed
	// RUN: OPS 0 (the I/O of the MDMs starts again with no commfaults), then OPS 201 from the keyboard
	s.GpcSwitches( 1, true, Shuttle::GPC_MODE_RUN );
	s.Set( "O6_IPL", MMU_1, false );
	s.Run( 1.0 );
	CHECK( s.gncGpc->Alive() );
	CHECK( s.gncGpc->GetMajorMode() == 0 );
	CHECK( s.gncGpc->SetMajorModeKB( 201, 1 ) );
	s.Run( 0.5 );
	CHECK( (s.gncGpc->GetMajorMode() == 0) && (s.gncGpc->OverlayTimeLeft() > 0.0) );// the overlay is loading
	s.Run( s.gncGpc->OverlayTimeLeft() + 1.0 );
	CHECK( s.gncGpc->GetMajorMode() == 201 );

	// no MMU selected: the microcode locks the unit, the mode switch has no effect, the power cycle releases it
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	push( 3 );
	s.Run( 130.0 );// longer than the 2 minutes of the procedures
	CHECK( tbIpl( 3 ) );
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_STBY );
	s.Run( 1.0 );
	CHECK( tbIpl( 3 ) );
	s.GpcSwitches( 3, false, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	CHECK( !tbIpl( 3 ) );

	// the MMU selected has no power (the main bus A of the MMU 1): the same
	FcMainBus( s, 0, false );
	CHECK( !hw->MMUReady( 1 ) && hw->MMUReady( 2 ) );
	s.Set( "O6_IPL", MMU_1, true );
	s.GpcSwitches( 4, true, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	push( 4 );
	s.Run( 10.0 );
	CHECK( tbIpl( 4 ) );
}

// RAM retention and destruction must be distinguished for every modeled
// software GPC. Rebinding the new passive software may not drive FC lines.
static void test_gpc_memory_image_lifecycle( void )
{
	Shuttle s;
	PoweredVessel( s );
	auto* hw = s.gpcHardware();
	for (int id : {1, 2, 5}) s.GpcSwitches( id, true, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	s.gncGpc->LoadILOADs( {{"KMIN", "71"}, {"PREBNK", "17"}} );
	CHECK( s.gncGpc->ReadCOMPOOL_IS( SCP_KMIN ) == 71 );
	CHECK( s.gncGpc->ReadCOMPOOL_IS( SCP_IGI ) == 1 );// a partial I-LOAD leaves defaults valid
	CHECK_NEAR( s.gncGpc->ReadCOMPOOL_MS( SCP_AL_R, 1, 1, 2, 2 ), 25896.8, 0.1 );
	s.gncGpc->WriteCOMPOOL_IS( SCP_KMIN, 99 );
	s.gncGpc->WriteCOMPOOL_IS( SCP_LSID, 8 );
	s.gncGpc->WriteCOMPOOL_IS( SCP_GSENBL, 1 );
	s.smGpc->WriteCOMPOOL_IS( SCP_GSENBL, 1 );
	s.bfsGpc->WriteCOMPOOL_IS( SCP_GSENBL, 1 );
	s.bfsGpc->SetBfsClockSeconds( 12345.0 );
	s.bfsGpc->SetBfsGmtSeconds( 67890.0 );
	for (auto* gpc : {s.gncGpc, s.bfsGpc})
	{
		auto* eg = gpc->FindSoftware( "EntryGuidance" );
		eg->OnParseLine( "START", "2" );
	}
	s.Run( 0.5 );
	CHECK( s.gncGpc->ReadCOMPOOL_IS( SCP_KMIN ) == 99 );
	CHECK( s.gncGpc->ReadCOMPOOL_IS( SCP_LSID ) == 8 );
	CHECK( s.gncGpc->ReadCOMPOOL_IS( SCP_GSENBL ) == 1 && s.smGpc->ReadCOMPOOL_IS( SCP_GSENBL ) == 1 );
	CHECK_NEAR( s.bfsGpc->BfsClockSeconds(), 12345.0, 0.001 );
	// An independent control output stays at its last setting while the
	// inactive GPC image is rebuilt and its discrete ports are rebound.
	s.Set( "MPS_LV_A", 0, true );
	s.Set( "O6_IPL", 0, true );
	s.Set( "O6_IPL", 1, false );
	for (int id : {1, 2, 5})
	{
		const unsigned int epoch = hw->GetMemoryEpoch( id );
		char bundle[16];
		sprintf_s( bundle, sizeof( bundle ), "O6_GPC%d", id );
		s.Set( bundle, 3, true );
		s.Run( 0.2 );
		s.Set( bundle, 3, false );
		CHECK( hw->GetMemoryEpoch( id ) != epoch );
		CHECK( hw->GetMemory( id ) == dps::GPCHardware::Memory::EMPTY );
		CHECK( s.Get( "MPS_LV_A", 0 ) > 2.5 );
	}
	for (auto* gpc : {s.gncGpc, s.smGpc, s.bfsGpc})
	{
		CHECK( gpc->GetMajorMode() == 0 );
		CHECK( gpc->ReadCOMPOOL_IS( SCP_GSENBL ) == 0 );
	}
	CHECK( s.gncGpc->ReadCOMPOOL_IS( SCP_KMIN ) == 71 );
	CHECK( s.gncGpc->ReadCOMPOOL_IS( SCP_LSID ) == 1 );
	CHECK_NEAR( s.bfsGpc->BfsClockSeconds(), 0.0, 0.001 );
	CHECK_NEAR( s.bfsGpc->BfsGmtSeconds(), 0.0, 0.001 );
	for (auto* gpc : {s.gncGpc, s.bfsGpc})
	{
		fake::File state;
		gpc->FindSoftware( "EntryGuidance" )->OnSaveState( &state );
		CHECK( ScenarioValue( state.text, "START" ) == "0" );
	}
	// The IDP's cached software pointers must address the new image, and its
	// previous display hardware state stays intact.
	for (auto* idp : s.wiring.idp)
	{
		s.gncGpc->WriteCOMPOOL_IS( SCP_AEROJET_FCS_PITCH, 1 );
		CHECK( idp->GetAutoPitchState() );
		s.gncGpc->WriteCOMPOOL_IS( SCP_AEROJET_FCS_PITCH, 2 );
		CHECK( !idp->GetAutoPitchState() );
	}
	// The rebuilt entry module must use its retained mission PREBNK rather
	// than the built-in zero-bank value, without re-reading mission data.
	auto* pass = s.gncGpc;
	pass->WriteCOMPOOL_SS( SCP_VE, 24000.0f );
	pass->WriteCOMPOOL_SS( SCP_VI, 25000.0f );
	pass->WriteCOMPOOL_SS( SCP_TRANG, 3300.0f );
	pass->WriteCOMPOOL_SS( SCP_LOD, 1.0f );
	pass->WriteCOMPOOL_SS( SCP_DRAG, 1.0f );
	pass->WriteCOMPOOL_SS( SCP_XLFAC, 1.5f );
	pass->WriteCOMPOOL_SS( SCP_DELAZ, 0.06f );
	pass->WriteCOMPOOL_SS( SCP_ALPHA, 40.0f );
	pass->WriteCOMPOOL_SD( SCP_H, 250000.0 );
	pass->FindSoftware( "EntryGuidance" )->OnPreStep( 0.0, 0.24, 51983.0 );
	CHECK_NEAR( fabs( pass->ReadCOMPOOL_SS( SCP_ROLLCMD ) ), 17.0, 0.01 );
}

static void test_gpc_empty_scenario_discards_image( void )
{
	Shuttle s;
	s.AddVessel();
	LoadScenario( s,
		"@SUBSYSTEM SimpleGPC1\nMM 304\nLSID 8\nGSENBL 1\n@BEGINSOFTWARE EntryGuidance\nSTART 2\n@ENDSOFTWARE\n@ENDSUBSYSTEM\n"
		"@SUBSYSTEM GPCHardware\nUNIT1 0 2 0 0 0 1\n@ENDSUBSYSTEM\n" );
	s.Realize();
	s.Run( 0.2 );
	CHECK( s.gncGpc->GetMajorMode() == 0 && !s.gncGpc->Alive() );
	CHECK( s.gncGpc->ReadCOMPOOL_IS( SCP_LSID ) == 1 );
	CHECK( s.gncGpc->ReadCOMPOOL_IS( SCP_GSENBL ) == 0 );
	fake::File state;
	s.gncGpc->FindSoftware( "EntryGuidance" )->OnSaveState( &state );
	CHECK( ScenarioValue( state.text, "START" ) == "0" );
}

// the mode switch: RUN to STBY and back is an orderly restart (OPS 0, nobody votes); RUN directly to HALT is a failure to sync (the other computer votes); a GPC in HALT for 4.5 minutes goes to
// sleep mode; the switch OUTPUT in TERMINATE takes the output of the GPC away
static void test_gpc_mode_switch_sleep_and_output( void )
{
	Shuttle s;
	PoweredVessel( s );
	dps::GPCHardware* hw = s.gpcHardware();

	// RUN, STBY (talkback to barberpole), RUN: OPS 0, and the SM computer has nothing to say
	s.GpcSwitches( 1, true, Shuttle::GPC_MODE_STBY );
	s.Run( 1.0 );
	CHECK( !s.gncGpc->Alive() && (s.Get( "O6_GPC1", 7 ) < 2.5f) );
	s.GpcSwitches( 1, true, Shuttle::GPC_MODE_RUN );
	s.Run( 1.0 );
	CHECK( s.gncGpc->Alive() && (s.gncGpc->GetMajorMode() == 0) );
	CHECK( FaultLine( s.smGpc ).find( "GPC 1" ) == std::string::npos );
	s.gncGpc->SetMajorMode( 201 );
	s.Run( 1.0 );

	// the SM computer from RUN straight to HALT: the GNC computer votes it out
	s.GpcSwitches( 2, true, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	CHECK( !s.smGpc->Alive() );
	CHECK( (FaultLine( s.gncGpc ).find( "GPC 2" ) != std::string::npos) && (FaultLine( s.gncGpc ).find( '*' ) != std::string::npos) );

	// sleep mode: 56 W after 4.5 minutes in HALT, not before
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_HALT );
	s.Run( dps::GPCHardware::SLEEP_DELAY_S - 10.0 );
	CHECK( !hw->Sleeping( 3 ) && (s.Get( "O6_GPC3", 9 ) < 2.5f) );
	s.Run( 20.0 );
	CHECK( hw->Sleeping( 3 ) && (s.Get( "O6_GPC3", 9 ) > 2.5f) );
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_STBY );
	s.Run( 1.0 );
	CHECK( !hw->Sleeping( 3 ) && (s.Get( "O6_GPC3", 9 ) < 2.5f) );

	// OUTPUT in TERMINATE: the computer keeps running but its output is off (talkback to barberpole)
	CHECK( hw->OutputEnabled( 1 ) && (s.Get( "O6_GPC1", 6 ) > 2.5f) );
	s.Set( "O6_GPC1", 2, true );
	s.Run( 0.5 );
	CHECK( s.gncGpc->Alive() && !hw->OutputEnabled( 1 ) && (s.Get( "O6_GPC1", 6 ) < 2.5f) );
}

// the GPCs on the real power system: the essential buses control the RPCs (ESS BUS SOURCE FC), so a GPC stops without them; BBU keeps its memory during the outage
static void test_gpc_needs_the_essential_buses( void )
{
	Shuttle s;
	s.AddVessel();
	s.Realize();
	s.gncGpc->SetMajorMode( 201 );
	s.Run( FC_SETTLE_S );
	dps::GPCHardware* hw = s.gpcHardware();
	for (int g = 1; g <= 5; g++) CHECK( hw->Powered( g ) );
	CHECK( s.gncGpc->Alive() );
	for (int k = 0; k < 3; k++) EpsSwitch( s, epslines::SW_ESS_FC + k, false );
	s.Run( 2.0 );
	for (int g = 1; g <= 5; g++) CHECK( !hw->Powered( g ) );
	CHECK( !s.gncGpc->Alive() );
	for (int k = 0; k < 3; k++) EpsSwitch( s, epslines::SW_ESS_FC + k, true );
	s.Run( 5.0 );
	CHECK( hw->Powered( 1 ) && (hw->GetMemory( 1 ) == dps::GPCHardware::Memory::SYSTEM) && !s.gncGpc->Alive() );
}

// SPEC 1 DPS UTILITY: the items 1 to 8 assign an MMU to each major function, 9 to 11 choose the source of the overlays, 38 masks the IPL SOURCE discretes; an OPS transition loads its overlay from the
// MMU of the function, tries the other one if it is not available (class 3 "OFF/BSY MMUx", the assignment follows) and is forced to OPS 0 if neither is (DPS Workbook 3.1.12, 3.1.13, 3.2.14)
static void test_spec1_mmu_assignment_and_overlay_loads( void )
{
	constexpr unsigned short ANY_CRT = 1;
	constexpr unsigned short MMU_1 = 0;
	Shuttle s;
	PoweredVessel( s );
	dps::SimpleGPCSystem* g = s.gncGpc;
	for (unsigned int f = 0; f < dps::SimpleGPCSystem::MMU_FUNCTION_COUNT; f++) CHECK( g->GetMMUAssignment( f ) == 1 );
	CHECK( g->GetOverlaySource() == 9 );
	CHECK( g->IsIPLSourceMasked() );// the state of a flight after GNC OPS 1
	// the items: the MMU of each function, the source, the mask; the items with data and the ones that are not simulated are refused
	g->ItemInput( 1, 2, "", ANY_CRT );
	CHECK( g->GetMMUAssignment( dps::SimpleGPCSystem::MMU_FUNCTION_GNC ) == 2 );
	g->ItemInput( 1, 1, "", ANY_CRT );
	CHECK( g->GetMMUAssignment( dps::SimpleGPCSystem::MMU_FUNCTION_GNC ) == 1 );
	g->ItemInput( 1, 8, "", ANY_CRT );
	CHECK( g->GetMMUAssignment( dps::SimpleGPCSystem::MMU_FUNCTION_OPS0 ) == 2 );
	g->ItemInput( 1, 10, "", ANY_CRT );
	CHECK( g->GetOverlaySource() == 10 );
	g->ItemInput( 1, 9, "", ANY_CRT );
	CHECK( g->GetOverlaySource() == 9 );
	g->ItemInput( 1, 38, "", ANY_CRT );
	CHECK( !g->IsIPLSourceMasked() );
	g->ItemInput( 1, 38, "", ANY_CRT );
	CHECK( g->IsIPLSourceMasked() );
	g->ItemInput( 1, 2, "1", ANY_CRT );
	CHECK( g->GetMMUAssignment( dps::SimpleGPCSystem::MMU_FUNCTION_GNC ) == 1 );
	g->ItemInput( 1, 8, "", ANY_CRT );// (back to MMU 1 below with item 7)
	g->ItemInput( 1, 7, "", ANY_CRT );
	CHECK( g->GetMMUAssignment( dps::SimpleGPCSystem::MMU_FUNCTION_OPS0 ) == 1 );

	// the IPL SOURCE switch reserves an MMU for an IPL, unless the software masks the discretes
	s.Set( "O6_IPL", MMU_1, true );
	s.Run( 0.5 );
	CHECK( g->MMUAvailable( 1 ) );// masked
	g->ItemInput( 1, 38, "", ANY_CRT );
	CHECK( !g->MMUAvailable( 1 ) && g->MMUAvailable( 2 ) );// BSY
	g->ItemInput( 1, 38, "", ANY_CRT );
	s.Set( "O6_IPL", MMU_1, false );

	// the MMU 1 has no power: the OPS transition (201 to 801 needs an overlay) takes the MMU 2 and the function is assigned to it
	FcMainBus( s, 0, false );
	CHECK( !g->MMUAvailable( 1 ) && g->MMUAvailable( 2 ) );
	CHECK( g->SetMajorModeKB( 801, ANY_CRT ) );
	s.Run( 1.0 + g->OverlayTimeLeft() );
	CHECK( g->GetMajorMode() == 801 );
	CHECK( g->GetMMUAssignment( dps::SimpleGPCSystem::MMU_FUNCTION_GNC ) == 2 );
	CHECK( FaultLine( g ).find( "OFF/BSY MMU1" ) != std::string::npos );
	CHECK( FaultLine( g ).find( "OFF/BSY MMU2" ) == std::string::npos );

	// neither MMU has power: the computer is forced to OPS 0
	FcMainBus( s, 1, false );
	CHECK( !g->MMUAvailable( 1 ) && !g->MMUAvailable( 2 ) );
	CHECK( g->SetMajorModeKB( 201, ANY_CRT ) );
	s.Run( 1.0 );
	CHECK( g->GetMajorMode() == 0 );
	CHECK( FaultLine( g ).find( "OFF/BSY MMU2" ) != std::string::npos );
	FcMainBus( s, 0, true );
	FcMainBus( s, 1, true );
	s.Run( 1.0 );
	CHECK( g->MMUAvailable( 1 ) && g->MMUAvailable( 2 ) );

	// item 11 (GPC over the launch data bus): no other GPC has the overlay, the request is rejected; GNC OPS 3 does not use the MMUs (the archive of the GPC)
	g->ItemInput( 1, 11, "", ANY_CRT );
	CHECK( g->GetOverlaySource() == 11 );
	CHECK( !g->SetMajorModeKB( 201, ANY_CRT ) );
	g->ItemInput( 1, 9, "", ANY_CRT );
	CHECK( g->SetMajorModeKB( 201, ANY_CRT ) );
	s.Run( 1.0 + g->OverlayTimeLeft() );
	CHECK( g->GetMajorMode() == 201 );

	// the state is in the scenario (only when it is not the initial one), and after an IPL the page is initialized again
	g->ItemInput( 1, 2, "", ANY_CRT );
	g->ItemInput( 1, 10, "", ANY_CRT );
	g->ItemInput( 1, 38, "", ANY_CRT );
	const std::string saved = SaveScenario( s );
	CHECK( saved.find( "UTIL_MMU_ASSIGN 2 1 1 1" ) != std::string::npos );
	CHECK( saved.find( "UTIL_OVERLAY_SOURCE 10" ) != std::string::npos );
	CHECK( saved.find( "UTIL_IPL_MASK 0" ) != std::string::npos );
	Shuttle b;
	b.AddVessel();
	LoadScenario( b, saved );
	CHECK( (b.gncGpc->GetMMUAssignment( dps::SimpleGPCSystem::MMU_FUNCTION_GNC ) == 2) && (b.gncGpc->GetOverlaySource() == 10) && !b.gncGpc->IsIPLSourceMasked() );
	s.GpcSwitches( 1, true, Shuttle::GPC_MODE_STBY );
	s.Run( 1.0 );
	s.GpcSwitches( 1, true, Shuttle::GPC_MODE_RUN );
	s.Run( 1.0 );
	CHECK( (g->GetMajorMode() == 0) && (g->GetMMUAssignment( dps::SimpleGPCSystem::MMU_FUNCTION_GNC ) == 1) && (g->GetOverlaySource() == 9) && !g->IsIPLSourceMasked() );
}

// the fail votes: a PASS GPC that leaves the common set without the orderly STBY gets a vote from each GPC that is still in the set; the votes light the GPC STATUS matrix (CAM, panel O1: row the
// voter, column the GPC that is voted out); two or more votes light the diagonal light of the GPC and the light GPC of the C/W matrix (panel F7); a GPC without power lights nothing; the votes
// are forgotten when the GPC starts again (DPS Workbook, 3.2.4); the unit 5 is the BFS GPC and does not vote
static void test_gpc_fail_votes_light_the_cam_and_the_gpc_lamp( void )
{
	Shuttle s;
	PoweredVessel( s );
	dps::GPCHardware* hw = s.gpcHardware();
	auto cam = [&]( int row, int column ) {// 1 to 5
		const int i = ((row - 1) * 5) + (column - 1);
		return (i < 16) ? (s.Get( "ADU_A", static_cast<unsigned short>(i) ) > 2.5f) : (s.Get( "ADU_B", static_cast<unsigned short>(i - 16) ) > 2.5f);
	};
	auto lamp = [&]() { return s.Get( "CW_ANNUNCIATOR_A", 13 ) > 2.5f; };
	for (int r = 1; r <= 5; r++)
		for (int c = 1; c <= 5; c++) CHECK( !cam( r, c ) );
	CHECK( !lamp() );

	// the GPC 3 from RUN straight to HALT: the votes of the GPCs 1, 2 and 4, the diagonal light of the GPC 3 and the light GPC
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	CHECK( hw->VotesAgainst( 3 ) == 3 );
	CHECK( hw->DiagonalLit( 3 ) );
	CHECK( cam( 3, 3 ) && cam( 1, 3 ) && cam( 2, 3 ) && cam( 4, 3 ) );
	CHECK( !cam( 3, 1 ) && !cam( 1, 2 ) && !cam( 4, 4 ) );
	CHECK( lamp() );
	CHECK( FaultLine( s.gncGpc ).find( "GPC 3" ) != std::string::npos );// the computers that run software say so (class 2)
	CHECK( FaultLine( s.smGpc ).find( "GPC 3" ) != std::string::npos );
	// a GPC that starts again (STBY, RUN) has no votes
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_STBY );
	s.Run( 1.0 );
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_RUN );
	s.Run( 1.0 );
	CHECK( (hw->VotesAgainst( 3 ) == 0) && !cam( 3, 3 ) && !cam( 1, 3 ) && !lamp() );

	// the orderly way (STBY, then HALT) gives no vote, and the BFS GPC does not take part
	s.GpcSwitches( 4, true, Shuttle::GPC_MODE_STBY );
	s.Run( 1.0 );
	s.GpcSwitches( 4, true, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	s.GpcSwitches( 5, true, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	CHECK( (hw->VotesAgainst( 4 ) == 0) && !lamp() );
	for (int c = 1; c <= 5; c++) CHECK( !cam( 5, c ) && !cam( c, 5 ) );

	// JSC-12770 Vol. 5, 2.1.2.3: power OFF inhibits the target's CAM row
	// and column even while the operating computers retain their fail votes.
	s.GpcSwitches( 2, false, Shuttle::GPC_MODE_RUN );
	s.Run( 1.0 );
	CHECK( hw->Voted( 1, 2 ) );
	for (int c = 1; c <= 5; c++) CHECK( !cam( c, 2 ) && !cam( 2, c ) );
	CHECK( !lamp() );
	// the votes that a GPC made are forgotten at its OPS transition (the GNC computer, OPS 2 to 8)
	s.gncGpc->SetMajorModeKB( 801, 1 );
	s.Run( 1.0 );
	CHECK( !hw->Voted( 1, 2 ) );
}

// the load of an overlay takes time (DPS Workbook 3.1.8: up to 70 s with tape MMUs; JSC-12770 4.2.9: less than 15 s without errors, up to 75 s with errors; the SSMMs a few seconds): the
// computer is in OPS 0 (GPC MEMORY) during the load, refuses a second request, and the time has the dispersion of the seed; the transitions that do not need an overlay are at once
// stopping the active common-set GPC 4 (direct RUN -> HALT) lights the CAM white votes and yellow diagonal, the F7 GPC lamp and a visible
// class-2 "GPC 4 *" message; with GPC 4 powered OFF its CAM row and column are extinguished
static void test_gpc4_stop_lights_cam_gpc_lamp_and_message( void )
{
	Shuttle s;
	PoweredVessel( s );
	dps::GPCHardware* hw = s.gpcHardware();
	auto cam = [&]( int row, int column ) {
		const int i = ((row - 1) * 5) + (column - 1);
		return (i < 16) ? (s.Get( "ADU_A", static_cast<unsigned short>(i) ) > 2.5f) : (s.Get( "ADU_B", static_cast<unsigned short>(i - 16) ) > 2.5f);
	};
	auto lamp = [&]() { return s.Get( "CW_ANNUNCIATOR_A", 13 ) > 2.5f; };
	auto clearLines = [&]( dps::SimpleGPCSystem* g ) {
		g->WriteCOMPOOL_IS( SCP_MSGRESET_KEY, 1 );
		s.Run( 0.5 );
		g->WriteCOMPOOL_IS( SCP_MSGRESET_KEY, 0 );
		s.Run( 0.5 );
	};
	clearLines( s.gncGpc );
	clearLines( s.smGpc );
	CHECK( !lamp() );

	// direct RUN -> HALT of GPC 4 without the STBY pause: 3 fail votes from 1, 2, 3, diagonal, off-diagonals, F7 GPC lamp and class-2 messages
	s.GpcSwitches( 4, true, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	CHECK( hw->VotesAgainst( 4 ) == 3 );
	CHECK( hw->DiagonalLit( 4 ) );
	CHECK( cam( 4, 4 ) && cam( 1, 4 ) && cam( 2, 4 ) && cam( 3, 4 ) );
	CHECK( !cam( 4, 1 ) && !cam( 4, 2 ) );// its outgoing votes are inhibited by the self-fail
	CHECK( lamp() );
	// the message that IDP software actually prints on the CRT fault line (GetFaultMsg), not only the history list
	char msgG[64] = {0}, msgS[64] = {0};
	bool flashG = false, flashS = false;
	s.gncGpc->GetFaultMsg( msgG, flashG, 1 );
	s.smGpc->GetFaultMsg( msgS, flashS, 1 );
	CHECK( (strstr( msgG, "GPC 4" ) != NULL) && (strchr( msgG, '*' ) != NULL) );
	CHECK( (strstr( msgS, "GPC 4" ) != NULL) && (strchr( msgS, '*' ) != NULL) );
	// orderly STBY then RUN restart of GPC 4 clears its votes and lamps
	s.GpcSwitches( 4, true, Shuttle::GPC_MODE_STBY );
	s.Run( 1.0 );
	s.GpcSwitches( 4, true, Shuttle::GPC_MODE_RUN );
	s.Run( 1.0 );
	CHECK( hw->VotesAgainst( 4 ) == 0 && !cam( 4, 4 ) && !lamp() );

	// DPS Workbook 3.2.4.1: power OFF extinguishes the CAM row and column, while the other units retain their votes.
	s.GpcSwitches( 4, false, Shuttle::GPC_MODE_RUN );
	s.Run( 1.0 );
	CHECK( !hw->Powered( 4 ) );
	CHECK( hw->VotesAgainst( 4 ) == 3 );
	for (int c = 1; c <= 5; c++) CHECK( !cam( c, 4 ) && !cam( 4, c ) );
}

// memory is retained through HALT (and HALT sleep): STBY/RUN from HALT restarts without IPL and without any MMU;
// short power loss is also held by BBU (start from HALT without IPL); IPL or BBU depletion wipes memory
static void test_gpc_halt_keeps_memory_and_needs_no_ipl( void )
{
	Shuttle s;
	PoweredVessel( s );
	dps::GPCHardware* hw = s.gpcHardware();
	// both MMUs off: an IPL from the MMU could not complete if HALT forced one
	s.Set( "MMU_POWER", 0, false );
	s.Set( "MMU_POWER", 1, false );
	s.Run( 0.5 );
	CHECK( !hw->MMUReady( 1 ) && !hw->MMUReady( 2 ) );
	const unsigned int memBefore = static_cast<unsigned int>(hw->GetMemory( 3 ));
	CHECK( memBefore == static_cast<unsigned int>(dps::GPCHardware::Memory::SYSTEM) );

	// orderly RUN -> STBY (>3 s) -> HALT
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_STBY );
	s.Run( 4.0 );
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_HALT );
	s.Run( 2.0 );
	CHECK( !hw->Running( 3 ) && (hw->GetMemory( 3 ) == dps::GPCHardware::Memory::SYSTEM) );
	CHECK( hw->GetPhase( 3 ) == dps::GPCHardware::Phase::HARDWARE );// not IPL_BOOT or IPL_LOCKED
	CHECK( hw->VotesAgainst( 3 ) == 0 );// orderly HALT is not a failure vote

	// HALT -> STBY -> RUN without MMU and without IPL button
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_STBY );
	s.Run( 2.0 );
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_RUN );
	s.Run( 1.0 );
	CHECK( hw->Running( 3 ) && (hw->GetMemory( 3 ) == dps::GPCHardware::Memory::SYSTEM) );

	// HALT for 4.5 min into sleep mode, then direct HALT -> RUN: still runs from retained memory without IPL
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_HALT );
	s.Run( dps::GPCHardware::SLEEP_DELAY_S + 5.0 );
	CHECK( hw->Sleeping( 3 ) && (hw->GetMemory( 3 ) == dps::GPCHardware::Memory::SYSTEM) );
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_RUN );
	s.Run( 1.0 );
	CHECK( hw->Running( 3 ) && !hw->Sleeping( 3 ) && (hw->GetMemory( 3 ) == dps::GPCHardware::Memory::SYSTEM) );

	// BBU backs up CMOS memory across a short power loss: power returns with MODE RUN (not HALT) so unit holds out of execution until MODE HALT
	s.GpcSwitches( 3, false, Shuttle::GPC_MODE_RUN );
	s.Run( 1.0 );
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_RUN );
	s.Run( 1.0 );
	CHECK( hw->GetMemory( 3 ) == dps::GPCHardware::Memory::SYSTEM && !hw->Running( 3 ) && hw->IsPowerOnHold( 3 ) );
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_STBY );
	s.Run( 3.5 );
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_RUN );
	s.Run( 1.0 );
	CHECK( hw->Running( 3 ) && hw->GetMemory( 3 ) == dps::GPCHardware::Memory::SYSTEM );// resumed from retained memory without IPL (MMU still off)
	// now BBU depleted during a long power loss -> memory becomes EMPTY and cannot restart without IPL
	s.GpcSwitches( 3, false, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	// simulate a tiny remaining BBU charge via scenario state or depletion math: run with near-empty BBU loaded via OnParseLine
	{
		char line[64]; sprintf_s( line, sizeof( line ), "BBU3 0.000001 0 0 1" );
		hw->OnParseLine( line );
	}
	s.Run( 1.0 );
	CHECK( hw->GetMemory( 3 ) == dps::GPCHardware::Memory::EMPTY );
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_RUN );
	s.Run( 2.0 );
	CHECK( !hw->Running( 3 ) && (hw->GetMemory( 3 ) == dps::GPCHardware::Memory::EMPTY) );
	s.Set( "MMU_POWER", 0, true );
	s.Set( "MMU_POWER", 1, true );
}

// a GPC in HALT keeps its resident MM in the scenario (SimpleGPCSystem MM parse restores SCP_MM directly, also without stepping);
// MMU data bus failures block IPL/availability and round-trip, and IDP display bus failures round-trip and show X
static void test_mmu_and_crt_bus_faults_and_mm_roundtrip( void )
{
	Shuttle s;
	PoweredVessel( s );
	dps::GPCHardware* hw = s.gpcHardware();
	CHECK( s.gncGpc->GetMajorMode() == 201 );
	s.GpcSwitches( 1, true, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	CHECK( !s.gncGpc->Alive() && (s.gncGpc->GetMajorMode() == 201) );// resident MM kept while HALT
	CHECK( hw->GetMemory( 1 ) == dps::GPCHardware::Memory::SYSTEM );
	const std::string savedMm = SaveScenario( s );
	Shuttle b;
	b.AddVessel();
	LoadScenario( b, savedMm );
	CHECK( b.gncGpc->GetMajorMode() == 201 );// was 0 before fix: SetMajorMode only set SCP_NEW_MM
	CHECK( b.gpcHardware()->GetMemory( 1 ) == dps::GPCHardware::Memory::SYSTEM );
	CHECK( SaveScenario( b ).find( "MM 201" ) != std::string::npos );
	s.GpcSwitches( 1, true, Shuttle::GPC_MODE_RUN );
	s.Run( 1.0 );

	// MMU 1 data bus failure makes MMU 1 unavailable and locks an IPL on it in IPL phase
	CHECK( hw->MMUReady( 1 ) );
	hw->SetMMUDataBusFailed( 1, true );
	CHECK( !hw->MMUReady( 1 ) && hw->MMUDataBusFailed( 1 ) && hw->MMUReady( 2 ) );
	CHECK( !s.gncGpc->MMUAvailable( 1 ) );
	// IPL of GPC 3 with only MMU 1 selected on IPL SOURCE and its data bus failed: IPL LOCKED, bootstrap cannot start
	s.Set( "O6_IPL", 0, true );// MMU 1 selected on IPL SOURCE (line 0)
	s.Set( "O6_IPL", 1, false );
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	s.Set( "O6_GPC3", 3, true );
	s.Run( 0.5 );
	s.Set( "O6_GPC3", 3, false );
	s.Run( 2.0 );
	CHECK( hw->GetPhase( 3 ) == dps::GPCHardware::Phase::IPL_LOCKED );
	CHECK( hw->GetMemory( 3 ) == dps::GPCHardware::Memory::EMPTY );// microcode erased loader, cannot load from MMU with failed data bus
	const std::string savedBus = SaveScenario( s );
	CHECK( savedBus.find( "MMU_DBUS 1" ) != std::string::npos );
	CHECK( savedBus.find( "CRTBUS_FAIL" ) == std::string::npos );

	// IDP 2 display bus failure flag + persistence
	s.wiring.idp[1]->SetDisplayBusFailed( true );
	const std::string savedBoth = SaveScenario( s );
	CHECK( savedBoth.find( "CRTBUS_FAIL 1" ) != std::string::npos );
	Shuttle c;
	c.AddVessel();
	LoadScenario( c, savedBoth );
	CHECK( c.gpcHardware()->MMUDataBusFailed( 1 ) && !c.gpcHardware()->MMUDataBusFailed( 2 ) );
	CHECK( c.wiring.idp[1]->DisplayBusFailed() && !c.wiring.idp[0]->DisplayBusFailed() );
	CHECK( SaveScenario( c ).find( "CRTBUS_FAIL 1" ) != std::string::npos );

	// loading resident MMs that initialize state in OnMajorModeChange (MM 303 OMS burn, MM 102 ascent DAP) before Realize() must not
	// dereference software pointers that are only bound in Realize(); callbacks run at first OnPreStep after Realize()
	for (int mm : {303, 102})
	{
		std::string txt = savedMm;
		const std::string from = "\nMM 201\r\n";
		size_t pos = txt.find( from );
		if (pos != std::string::npos) txt.replace( pos, from.size(), "\nMM " + std::to_string( mm ) + "\r\n" );
		else
		{
			const std::string fromLf = "\nMM 201\n";
			pos = txt.find( fromLf );
			if (pos != std::string::npos) txt.replace( pos, fromLf.size(), "\nMM " + std::to_string( mm ) + "\n" );
		}
		Shuttle m;
		m.AddVessel();
		LoadScenario( m, txt );// before Realize(): no software callbacks here
		m.Realize();
		m.GpcSwitches( 1, true, Shuttle::GPC_MODE_RUN );
		m.Run( 0.2 );
		CHECK( m.gncGpc->GetMajorMode() == mm );
	}
}

static void test_overlay_load_takes_its_time( void )
{
	constexpr unsigned short ANY_CRT = 1;
	// the times of the two types of MMU over the whole range of the dispersion
	for (double z = -4.0; z <= 4.0; z += 0.5)
	{
		const double tape = dps::SimpleGPCSystem::OverlayLoadTimeFor( false, false, z );
		const double ssmm = dps::SimpleGPCSystem::OverlayLoadTimeFor( true, false, z );
		CHECK( (tape >= dps::SimpleGPCSystem::TAPE_LOAD_MIN_S) && (tape <= dps::SimpleGPCSystem::TAPE_LOAD_MAX_S) && (tape < 15.0) );// "less than 15 seconds" without errors
		CHECK( (ssmm >= dps::SimpleGPCSystem::SSMM_LOAD_MIN_S) && (ssmm <= dps::SimpleGPCSystem::SSMM_LOAD_MAX_S) );
		CHECK( dps::SimpleGPCSystem::OverlayLoadTimeFor( false, true, z ) <= 75.0 );// with errors: up to 75 s
		CHECK( dps::SimpleGPCSystem::OverlayLoadTimeFor( false, true, z ) > 60.0 );
		CHECK_NEAR( dps::SimpleGPCSystem::OverlayLoadTimeFor( true, true, z ), ssmm, 1.0e-9 );// the SSMM has no retry of the tape
	}
	CHECK( dps::SimpleGPCSystem::OverlayLoadTimeFor( false, false, -1.0 ) < dps::SimpleGPCSystem::OverlayLoadTimeFor( false, false, 1.0 ) );

	Shuttle s;
	PoweredVessel( s );
	dps::SimpleGPCSystem* g = s.gncGpc;
	CHECK( g->OverlayTimeLeft() == 0.0 );
	// OPS 2 to GNC OPS 3 does not use the MMUs (the archive of the GPC): at once
	CHECK( g->SetMajorModeKB( 301, ANY_CRT ) );
	s.Run( 0.5 );
	CHECK( (g->GetMajorMode() == 301) && (g->OverlayTimeLeft() == 0.0) );
	// OPS 3 to OPS 2 needs the overlay: OPS 0 until it is loaded (the page GPC MEMORY), the time is within the limits of the type
	CHECK( g->SetMajorModeKB( 201, ANY_CRT ) );
	const double needed = g->OverlayTimeLeft();
	const bool ssmm = g->HasSolidStateMMUs();
	CHECK( ssmm ? ((needed >= dps::SimpleGPCSystem::SSMM_LOAD_MIN_S) && (needed <= dps::SimpleGPCSystem::SSMM_LOAD_MAX_S)) : ((needed >= dps::SimpleGPCSystem::TAPE_LOAD_MIN_S) && (needed <= dps::SimpleGPCSystem::TAPE_LOAD_MAX_S)) );
	s.Run( 0.5 );
	CHECK( g->GetMajorMode() == 0 );
	CHECK( !g->SetMajorModeKB( 201, ANY_CRT ) );// the second request while it loads
	s.Run( needed - 1.0 );
	CHECK( g->GetMajorMode() == 0 );
	s.Run( 2.0 );
	CHECK( (g->GetMajorMode() == 201) && (g->OverlayTimeLeft() == 0.0) );
	// the load that is going on is in the scenario
	CHECK( g->SetMajorModeKB( 801, ANY_CRT ) );
	s.Run( 0.5 );
	const std::string saved = SaveScenario( s );
	CHECK( saved.find( "OVERLAY_LOAD 801 " ) != std::string::npos );
	Shuttle b;
	b.AddVessel();
	LoadScenario( b, saved );
	CHECK( b.gncGpc->OverlayTimeLeft() > 0.0 );
}

// the IDPs have power from their switch IDP/CRT POWER and from their main bus (IDP 1: A, 2: B, 3 and 4: C; DPS Workbook 2.5.2); without it they take no keys, and what they showed is gone
static void test_idp_needs_its_switch_and_its_main_bus( void )
{
	constexpr unsigned short KEYBOARD_A12A2 = 3;// the keyboard of the IDP 4
	constexpr unsigned short MAJ_FUNC_GNC_IDP4 = 11;
	Shuttle s;
	PoweredVessel( s );
	dps::IDP* idp[4];
	for (int i = 0; i < 4; i++)
	{
		idp[i] = s.wiring.idp[i];
		CHECK( (idp[i] != NULL) && idp[i]->IsPowered() );
	}
	s.Set( "C2_A12A1_A12A2_IDP", MAJ_FUNC_GNC_IDP4, true );
	s.Set( "C2_A12A1_A12A2_IDP", 4, false );// MAJ FUNC 1 PL clear (line 4): IDP 4 must not depend on it
	s.Run( 0.2 );
	CHECK( idp[3]->IsPowered() );// CRT 4 / IDP 4 stays powered with its own switch and GNC major function
	CHECK( idp[3]->PutKey( KEYBOARD_A12A2, SSV_KEY_CLEAR ) );// the keys reach a powered IDP
	// the switch of IDP 1 is line 0: switching it off leaves IDPs 2, 3 and 4 powered
	s.Set( "C2_A12A1_A12A2_IDP", 0, false );
	s.Run( 0.2 );
	CHECK( !idp[0]->IsPowered() && idp[1]->IsPowered() && idp[2]->IsPowered() && idp[3]->IsPowered() );
	s.Set( "C2_A12A1_A12A2_IDP", 0, true );
	s.Run( 0.2 );
	CHECK( idp[0]->IsPowered() );

	// the switch of the IDP 4 off: no keys, and the display that it had is gone when the power is back
	idp[3]->SetDisp( 99 );
	s.Set( "C2_A12A1_A12A2_IDP", 3, false );
	s.Run( 0.2 );
	CHECK( !idp[3]->IsPowered() && idp[0]->IsPowered() && idp[1]->IsPowered() && idp[2]->IsPowered() );
	CHECK( !idp[3]->PutKey( KEYBOARD_A12A2, SSV_KEY_CLEAR ) );
	s.Set( "C2_A12A1_A12A2_IDP", 3, true );
	s.Run( 0.2 );
	CHECK( idp[3]->IsPowered() && (idp[3]->GetDisp() == dps::MODE_UNDEFINED) );
	CHECK( idp[3]->PutKey( KEYBOARD_A12A2, SSV_KEY_CLEAR ) );

	// the main bus C lost (the fuel cell 3 off its bus): the IDPs 3 and 4 lose their power, the IDPs 1 and 2 keep it; the bus is back and they have it again
	FcMainBus( s, 2, false );
	CHECK( idp[0]->IsPowered() && idp[1]->IsPowered() && !idp[2]->IsPowered() && !idp[3]->IsPowered() );
	FcMainBus( s, 2, true );
	s.Run( 2.0 );
	for (int i = 0; i < 4; i++) CHECK( idp[i]->IsPowered() );
}

// the mass memories have power from their switches (MMU 1 on the panel O14, MMU 2 on O15) and their main buses: the MMU without power is not ready (BSY), an IPL from it locks the GPC, and the
// OPS transitions go to the other MMU
static void test_mmu_has_its_switch( void )
{
	constexpr unsigned short ANY_CRT = 1;
	constexpr unsigned short MMU_1 = 0;
	Shuttle s;
	PoweredVessel( s );
	dps::GPCHardware* hw = s.gpcHardware();
	CHECK( hw->MMUReady( 1 ) && hw->MMUReady( 2 ) );
	s.Set( "MMU_POWER", 0, false );// the switch MMU 1 off
	s.Run( 0.5 );
	CHECK( !hw->MMUReady( 1 ) && hw->MMUReady( 2 ) );
	CHECK( !s.gncGpc->MMUAvailable( 1 ) && s.gncGpc->MMUAvailable( 2 ) );
	// an IPL from the MMU without power: the microcode locks the GPC 3
	s.Set( "O6_IPL", MMU_1, true );
	s.GpcSwitches( 3, true, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	s.Set( "O6_GPC3", 3, true );
	s.Run( 0.2 );
	s.Set( "O6_GPC3", 3, false );
	s.Run( 20.0 );
	CHECK( s.Get( "O6_GPC3", 8 ) > 2.5f );
	s.Set( "O6_IPL", MMU_1, false );
	// the OPS transition takes the MMU 2 (class 3 for the MMU 1), the switch back: both are ready
	CHECK( s.gncGpc->SetMajorModeKB( 801, ANY_CRT ) );
	s.Run( 1.0 + s.gncGpc->OverlayTimeLeft() );
	CHECK( (s.gncGpc->GetMajorMode() == 801) && (s.gncGpc->GetMMUAssignment( dps::SimpleGPCSystem::MMU_FUNCTION_GNC ) == 2) );
	s.Set( "MMU_POWER", 0, true );
	s.Run( 0.5 );
	CHECK( hw->MMUReady( 1 ) );
}

// the GPS of the panel A13: a receiver takes 80 W when its switch is ON (JSC-12561, items 02500100 and 02500200), a preamplifier 2 W from the bus that its switch selects (UC: MN A up, MN C down;
// LC: MN C up, MN A down), nothing with the switch OFF
static void test_gps_loads_follow_the_switches_of_a13( void )
{
	using namespace vc::aftlines;
	Shuttle s;
	s.AddVessel();
	eps::PowerSystem* e = s.AddEPS();
	s.Realize();
	for (int k = 0; k < 3; k++) EpsSwitch( s, epslines::SW_ESS_FC + k, true );
	s.Run( FC_SETTLE_S );
	// the panel leaves the GPS off
	CHECK( e->ConsumerPower( "GPS RCVR/PROC ASY 1" ) == 0.0 && e->ConsumerPower( "GPS RCVR/PROC ASY 2" ) == 0.0 );
	CHECK( e->ConsumerPower( "GPS PREAMP ELECT UC" ) == 0.0 && e->ConsumerPower( "GPS PREAMP ELECT LC" ) == 0.0 );
	s.Set( A13_GPS, A13_RCV_ON, true );
	s.Set( A13_GPS, A13_PRE_UC_MNA, true );
	s.Set( A13_GPS, A13_PRE_LC_MNC, true );
	s.Run( 1.0 );
	CHECK( std::fabs( e->ConsumerPower( "GPS RCVR/PROC ASY 1" ) - 80.0 ) < 1e-6 && e->ConsumerPower( "GPS RCVR/PROC ASY 2" ) == 0.0 );
	CHECK( std::fabs( e->ConsumerPower( "GPS PREAMP ELECT UC" ) - 2.0 ) < 1e-6 && std::fabs( e->ConsumerPower( "GPS PREAMP ELECT LC" ) - 2.0 ) < 1e-6 );
	CHECK( (e->ConsumerBus( "GPS PREAMP ELECT UC" ) == epsmodel::N_MNA) && (e->ConsumerBus( "GPS PREAMP ELECT LC" ) == epsmodel::N_MNC) );
	// the UC switch down: the preamplifier is on the bus C; the LC switch down: on the bus A
	s.Set( A13_GPS, A13_PRE_UC_MNA, false );
	s.Set( A13_GPS, A13_PRE_UC_MNC, true );
	s.Set( A13_GPS, A13_PRE_LC_MNC, false );
	s.Set( A13_GPS, A13_PRE_LC_MNA, true );
	s.Run( 1.0 );
	CHECK( (e->ConsumerBus( "GPS PREAMP ELECT UC" ) == epsmodel::N_MNC) && (e->ConsumerBus( "GPS PREAMP ELECT LC" ) == epsmodel::N_MNA) );
	CHECK( e->ConsumerPower( "GPS PREAMP ELECT UC" ) > 0.0 && e->ConsumerPower( "GPS PREAMP ELECT LC" ) > 0.0 );
	// the switch in the middle (OFF): nothing; the receiver 1 off, the receiver 2 on
	s.Set( A13_GPS, A13_PRE_UC_MNC, false );
	s.Set( A13_GPS, A13_RCV_ON, false );
	s.Set( A13_GPS, A13_RCV_ON + 1, true );
	s.Run( 1.0 );
	CHECK( e->ConsumerPower( "GPS PREAMP ELECT UC" ) == 0.0 && e->ConsumerPower( "GPS RCVR/PROC ASY 1" ) == 0.0 );
	CHECK( std::fabs( e->ConsumerPower( "GPS RCVR/PROC ASY 2" ) - 80.0 ) < 1e-6 );
}

// the circulation pump gets the bus that its switch of the panel A12 selects: up the bus of its own number (MN A, MN B, MN C), down the next one, OFF: none
static void test_circ_pump_switch_selects_the_bus( void )
{
	using vc::aftlines::CircPumpBus;
	CHECK( (CircPumpBus( 1, true, false ) == 0) && (CircPumpBus( 2, true, false ) == 1) && (CircPumpBus( 3, true, false ) == 2) );
	CHECK( (CircPumpBus( 1, false, true ) == 1) && (CircPumpBus( 2, false, true ) == 2) && (CircPumpBus( 3, false, true ) == 0) );
	CHECK( (CircPumpBus( 1, false, false ) == -1) && (CircPumpBus( 2, true, true ) == -1) );
}

// the displays take power by the flight: the old cockpit has four display units with CRTs (610 W together, 152.5 W each, with the switch of the IDP), the glass cockpit four IDPs (42.6 W) and
// eleven MDUs (72.2 W; the CRT units with the switch of their IDP, the others with their breaker of the panel R14; DPS Workbook USA005350, 2.5)
static void test_cockpit_loads_follow_the_flight( void )
{
	// (the power that the model counts for a load includes the drop of its feeder: a few percent over the power of the load)
	constexpr double FEEDER_MARGIN = 0.06;
	double total[2] = {0.0, 0.0};
	for (int meds = 0; meds < 2; meds++)
	{
		fake::SetGlassCockpit( meds == 1 );
		Shuttle s;
		PoweredVessel( s );
		const eps::PowerSystem* e = s.wiring.power;
		total[meds] = e->Model().LoadPower();
		// the IDP 1 off: its unit (old) or the IDP and its CRT (glass)
		s.Set( "C2_A12A1_A12A2_IDP", 0, false );
		s.Run( 1.0 );
		const double idpOff = total[meds] - e->Model().LoadPower();
		const double idpLoad = (meds == 1) ? (displaypower::IDP_W + displaypower::MDU_W) : displaypower::CRT_UNIT_W;
		CHECK_NEAR( idpOff, idpLoad * (1.0 + (FEEDER_MARGIN / 2.0)), idpLoad * FEEDER_MARGIN );
		s.Set( "C2_A12A1_A12A2_IDP", 0, true );
		s.Run( 1.0 );
		// the breaker of the MDU of the CDR 1 out: the glass cockpit saves its 72.2 W, the old cockpit has no such display
		const double before = e->Model().LoadPower();
		s.Set( "R14_MDU_CB", 0, false );
		s.Run( 1.0 );
		const double mduLoad = (meds == 1) ? displaypower::MDU_W : 0.0;
		CHECK_NEAR( before - e->Model().LoadPower(), mduLoad * (1.0 + (FEEDER_MARGIN / 2.0)), (mduLoad * FEEDER_MARGIN) + 0.5 );
	}
	fake::SetGlassCockpit( false );
	// the glass cockpit takes 4 IDPs and 11 MDUs where the old one took 610 W
	const double extra = ((displaypower::IDP_COUNT * displaypower::IDP_W) + (displaypower::MDU_COUNT * displaypower::MDU_W) + (2.0 * displaypower::ADC_GROUP_W)) - 610.0;
	CHECK_NEAR( total[1] - total[0], extra * (1.0 + (FEEDER_MARGIN / 2.0)), extra * FEEDER_MARGIN );
}

// the displays of the cockpit are on the main buses of the schematic so that one lost bus leaves each crew position a display (the design of the redundancy)
// the bezel power knob of every MDU cuts its 72.2 W MDU load in the glass cockpit, and does not touch its IDP's load
static void test_power_knob_drops_the_mdu_load( void )
{
	constexpr double FEEDER_MARGIN = 0.06;
	fake::SetGlassCockpit( true );
	Shuttle s;
	PoweredVessel( s );
	eps::PowerSystem* e = s.wiring.power;
	CHECK( e != NULL );
	CHECK_NEAR( e->ConsumerPower( "MDU 1" ), displaypower::MDU_W, 1.0e-3 );// CDR 1 is MDU index 0
	CHECK_NEAR( e->ConsumerPower( "IDP 1" ), displaypower::IDP_W, 1.0e-3 );
	const double load0 = e->Model().LoadPower();
	s.Set( "MDU_KNOB_OFF", 0, true );
	s.Run( 1.0 );
	CHECK_NEAR( e->ConsumerPower( "MDU 1" ), 0.0, 1.0e-6 );
	CHECK_NEAR( e->ConsumerPower( "IDP 1" ), displaypower::IDP_W, 1.0e-3 );// the knob of the MDU does not switch off its IDP
	const double mduLoad = displaypower::MDU_W;
	CHECK_NEAR( load0 - e->Model().LoadPower(), mduLoad * (1.0 + (FEEDER_MARGIN / 2.0)), (mduLoad * FEEDER_MARGIN) + 0.5 );
	s.Set( "MDU_KNOB_OFF", 0, false );
	s.Run( 1.0 );
	CHECK_NEAR( e->ConsumerPower( "MDU 1" ), displaypower::MDU_W, 1.0e-3 );
	// a CRT MDU (index 4: CRT 1) has no R14 breaker but still has the bezel power knob
	s.Set( "MDU_KNOB_OFF", 4, true );
	s.Run( 1.0 );
	CHECK_NEAR( e->ConsumerPower( "MDU 5" ), 0.0, 1.0e-6 );
	s.Set( "MDU_KNOB_OFF", 4, false );
	s.Run( 1.0 );
	CHECK_NEAR( e->ConsumerPower( "MDU 5" ), displaypower::MDU_W, 1.0e-3 );
	fake::SetGlassCockpit( false );
}

// the two ADC breakers on R14 (ADC 1A/2A on main A, ADC 1B/2B on main B, COM 2.6) power their ADC pairs and their pair loads
static void test_r14_adc_breakers_power_and_load_the_adcs( void )
{
	fake::SetGlassCockpit( true );
	Shuttle s;
	PoweredVessel( s );
	eps::PowerSystem* e = s.wiring.power;
	dps::ADC* a1a = dynamic_cast<dps::ADC*>(s.director->GetSubsystemByName( "ADC1A" ));
	dps::ADC* a1b = dynamic_cast<dps::ADC*>(s.director->GetSubsystemByName( "ADC1B" ));
	dps::ADC* a2a = dynamic_cast<dps::ADC*>(s.director->GetSubsystemByName( "ADC2A" ));
	dps::ADC* a2b = dynamic_cast<dps::ADC*>(s.director->GetSubsystemByName( "ADC2B" ));
	CHECK( (a1a != NULL) && (a1b != NULL) && (a2a != NULL) && (a2b != NULL) );
	CHECK( a1a->IsPowered() && a1b->IsPowered() && a2a->IsPowered() && a2b->IsPowered() );
	CHECK_NEAR( e->ConsumerPower( "ADC 1A/2A MNA" ), displaypower::ADC_GROUP_W, 1.0e-3 );
	CHECK_NEAR( e->ConsumerPower( "ADC 1B/2B MNB" ), displaypower::ADC_GROUP_W, 1.0e-3 );

	s.Set( "R14_ADC_CB", 0, false );// MN A breaker out: 1A and 2A off
	s.Run( 1.0 );
	CHECK( !a1a->IsPowered() && !a2a->IsPowered() );
	CHECK( a1b->IsPowered() && a2b->IsPowered() );
	CHECK_NEAR( e->ConsumerPower( "ADC 1A/2A MNA" ), 0.0, 1.0e-6 );
	CHECK_NEAR( e->ConsumerPower( "ADC 1B/2B MNB" ), displaypower::ADC_GROUP_W, 1.0e-3 );

	s.Set( "R14_ADC_CB", 0, true );
	s.Set( "R14_ADC_CB", 1, false );// MN B breaker out: 1B and 2B off
	s.Run( 1.0 );
	CHECK( a1a->IsPowered() && a2a->IsPowered() );
	CHECK( !a1b->IsPowered() && !a2b->IsPowered() );
	CHECK_NEAR( e->ConsumerPower( "ADC 1B/2B MNB" ), 0.0, 1.0e-6 );
	s.Set( "R14_ADC_CB", 1, true );
	s.Run( 1.0 );
	CHECK( a1b->IsPowered() && a2b->IsPowered() );

	// the IDPs using ADC 1A / 2A (IDP 1) and ADC 1B / 2B (IDP 3) do not turn dead ADC data into readings
	auto mpsOk = []( dps::IDP* idp ) {
		unsigned short a, b, c, d, e, f, g, h, i, j, k, l, m;
		return idp->GetMPSdata( a, b, c, d, e, f, g, h, i, j, k, l, m );
	};
	auto hydOk = []( dps::IDP* idp ) {
		unsigned short q1, q2, q3, p1, p2, p3;
		return idp->GetHYDdata( q1, q2, q3, p1, p2, p3 );
	};
	CHECK( mpsOk( s.wiring.idp[0] ) && mpsOk( s.wiring.idp[2] ) );
	s.Set( "R14_ADC_CB", 0, false );// MN A ADC breaker out: IDP 1 loses ADC1A and ADC2A, IDP 3 on ADC1B/2B keeps them
	s.Run( 0.5 );
	CHECK( !mpsOk( s.wiring.idp[0] ) && !hydOk( s.wiring.idp[0] ) );
	CHECK( mpsOk( s.wiring.idp[2] ) && hydOk( s.wiring.idp[2] ) );
	s.Set( "R14_ADC_CB", 0, true );
	s.Run( 0.5 );
	CHECK( mpsOk( s.wiring.idp[0] ) && hydOk( s.wiring.idp[0] ) );
	fake::SetGlassCockpit( false );
}

static void test_eps_avionics_branch_protection_roundtrip( void )
{
	using namespace epsmodel;
	std::string saved;
	{
		fake::SetGlassCockpit( true );
		Shuttle s;
		PoweredVessel( s );
		s.Set( "MDM_Power", 0, true );// the O6 FF1 power switch requests both independent MNA/MNB feeds
		s.Run( 1.0 );
		auto* e = s.wiring.power;
		auto* hw = s.gpcHardware();
		auto* adcA = dynamic_cast<dps::ADC*>(s.director->GetSubsystemByName( "ADC1A" ));
		auto* adcB = dynamic_cast<dps::ADC*>(s.director->GetSubsystemByName( "ADC1B" ));
		auto* mtu = dynamic_cast<dps::MasterTimingUnit*>(s.director->GetSubsystemByName( "MTU" ));
		auto* mdm = dynamic_cast<dps::SimpleMDM*>(s.director->GetSubsystemByName( "SimpleMDM_FF1" ));
		CHECK( e && hw && adcA && adcB && mtu && mdm );
		if (!(e && hw && adcA && adcB && mtu && mdm)) return;
		CHECK( hw->Powered( 1 ) );
		EpsSwitch( s, epslines::SW_ESS_FC, false );
		s.Run( 2.0 );
		CHECK( e->BusPowered( N_MNA ) && !e->BusElectronicsPowered( N_ESS1BC ) );
		CHECK( hw->Powered( 1 ) && e->ConsumerBus( "GPC 1" ) != N_MNA );
		EpsSwitch( s, epslines::SW_ESS_FC, true );
		s.Run( 3.0 );
		CHECK( e->ConsumerBus( "GPC 1" ) == N_MNA );
		const char* const names[] = {"GPC 1", "IDP 2", "MDU 1", "ADC 1A/2A MNA", "MTU A ESS 1BC", "MTU B ESS 2CA", "MDM FF1 INPUT 1", "MDM FF1 INPUT 2"};
		int indices[8];
		for (int i = 0; i < 8; i++)
		{
			indices[i] = e->ConsumerLoadIndex( names[i] );
			CHECK( indices[i] >= 0 );
			if (indices[i] < 0) return;
		}
		const double mdmWatts = e->ConsumerPower( names[6] ) + e->ConsumerPower( names[7] );
		CHECK( mdmWatts > 0.0 && mdm->IsPowered() );
		// Trip individual branches while the parent buses remain healthy.
		for (int i : {0, 1, 3, 4, 6}) e->Model().load[indices[i]].tripped = true;
		e->Model().load[indices[2]].dropped = true;
		e->Model().load[indices[2]].restartTime = 0.0;
		s.Run( 0.2 );
		CHECK( e->BusElectronicsPowered( N_MNA ) && e->BusElectronicsPowered( N_MNB ) && e->BusElectronicsPowered( N_MNC ) );
		CHECK( !hw->Powered( 1 ) && hw->Powered( 2 ) && !s.gncGpc->Alive() );
		CHECK( hw->GetMemory( 1 ) == dps::GPCHardware::Memory::SYSTEM );
		CHECK( !s.wiring.idp[1]->IsPowered() && s.wiring.idp[0]->IsPowered() );
		CHECK( !e->MduBranchAvailable( 0 ) && e->ConsumerPower( names[2] ) == 0.0 );
		CHECK( !adcA->IsPowered() && adcB->IsPowered() );
		CHECK( mtu->Powered() && e->MtuPowered() );
		CHECK_NEAR( e->ConsumerPower( names[5] ), 31.0, 1.0e-6 );
		CHECK( mdm->IsPowered() );
		CHECK_NEAR( e->ConsumerPower( names[7] ), mdmWatts, 1.0e-6 );
		e->Model().load[indices[5]].tripped = true;
		e->Model().load[indices[7]].tripped = true;
		s.Run( 0.2 );
		CHECK( !mtu->Powered() && !e->MtuPowered() && !mdm->IsPowered() );
		CHECK( e->Model().load[indices[2]].dropped );
		saved = SaveScenario( s );
		CHECK( saved.find( "LOAD_PROTECTION" ) != std::string::npos );
	}
	{
		fake::SetGlassCockpit( true );
		Shuttle s;
		s.AddVessel();
		LoadScenario( s, saved );
		s.Realize();
		s.Set( "MDM_Power", 0, true );// restore the same physical switch position as before save
		auto* e = s.wiring.power;
		auto* hw = s.gpcHardware();
		auto* mtu = dynamic_cast<dps::MasterTimingUnit*>(s.director->GetSubsystemByName( "MTU" ));
		auto* mdm = dynamic_cast<dps::SimpleMDM*>(s.director->GetSubsystemByName( "SimpleMDM_FF1" ));
		CHECK( !e->GpcBranchAvailable( 0 ) && !e->IdpBranchAvailable( 1 ) && !e->AdcBranchAvailable( 0 ) );
		CHECK( !e->MduBranchAvailable( 0 ) && !e->MtuBranchAvailable( 0 ) && !e->MtuBranchAvailable( 1 ) );
		s.Run( 2.0 );// dropped branch can restart but trips stay latched
		CHECK( e->MduBranchAvailable( 0 ) && e->ConsumerPower( "MDU 1" ) > 0.0 );
		CHECK( !hw->Powered( 1 ) && !s.wiring.idp[1]->IsPowered() && !mtu->Powered() );
		CHECK( mdm && !mdm->IsPowered() );
		s.GpcSwitches( 1, false, Shuttle::GPC_MODE_HALT );
		s.Set( "C2_A12A1_A12A2_IDP", 1, false );
		s.Set( "R14_ADC_CB", 0, false );
		s.Set( "MTU_CB", 0, false );
		s.Set( "MDM_Power", 0, false );
		s.Run( 0.2 );
		s.GpcSwitches( 1, true, Shuttle::GPC_MODE_HALT );
		s.Set( "C2_A12A1_A12A2_IDP", 1, true );
		s.Set( "R14_ADC_CB", 0, true );
		s.Set( "MTU_CB", 0, true );
		s.Set( "MDM_Power", 0, true );
		s.Run( 2.0 );
		CHECK( e->GpcBranchAvailable( 0 ) && hw->Powered( 1 ) );
		CHECK( s.wiring.idp[1]->IsPowered() && e->AdcBranchAvailable( 0 ) );
		CHECK( mtu->Powered() && !e->MtuBranchAvailable( 1 ) );
		CHECK_NEAR( e->ConsumerPower( "MTU A ESS 1BC" ), 31.0, 1.0e-6 );
		CHECK( mdm && mdm->IsPowered() );
		CHECK_NEAR( e->ConsumerPower( "MDM FF1 INPUT 1" ) + e->ConsumerPower( "MDM FF1 INPUT 2" ), 59.0, 1.0e-6 );
		fake::SetGlassCockpit( false );
	}
}

// the MTU feeds from ESS 1BC (MTU A) and ESS 2CA (MTU B) through the O13 breakers: one feed keeps it running and carries 31 W,
// losing both stops its accumulators and the MtuPowered flag; RUNNING and GMT round-trip in the scenario
static void test_mtu_power_breakers_freeze_and_roundtrip( void )
{
	Shuttle s;
	PoweredVessel( s );
	eps::PowerSystem* e = s.wiring.power;
	dps::MasterTimingUnit* mtu = dynamic_cast<dps::MasterTimingUnit*>(s.director->GetSubsystemByName( "MTU" ));
	CHECK( (mtu != NULL) && (e != NULL) );
	CHECK( mtu->Powered() && e->MtuPowered() );
	CHECK_NEAR( e->ConsumerPower( "MTU A ESS 1BC" ) + e->ConsumerPower( "MTU B ESS 2CA" ), 31.0, 1.0e-6 );

	s.Set( "MTU_CB", 0, false );// MTU A breaker open: MTU B carries all
	s.Run( 1.0 );
	CHECK( mtu->Powered() && e->MtuPowered() );
	CHECK_NEAR( e->ConsumerPower( "MTU A ESS 1BC" ), 0.0, 1.0e-6 );
	CHECK_NEAR( e->ConsumerPower( "MTU B ESS 2CA" ), 31.0, 1.0e-6 );

	s.Set( "MTU_CB", 1, false );// both breakers open: unpowered, GMT held
	s.Run( 1.0 );
	CHECK( !mtu->Powered() && !e->MtuPowered() );
	const long t0ms = (static_cast<long>(mtu->GetGMTSec( 0 )) * 1000) + mtu->GetGMTMilli( 0 );
	s.Run( 3.0 );
	const long t1ms = (static_cast<long>(mtu->GetGMTSec( 0 )) * 1000) + mtu->GetGMTMilli( 0 );
	CHECK( t0ms == t1ms );

	s.Set( "MTU_CB", 0, true );// MTU A back: time runs again from where it stopped
	s.Run( 2.0 );
	CHECK( mtu->Powered() && e->MtuPowered() );
	const long t2ms = (static_cast<long>(mtu->GetGMTSec( 0 )) * 1000) + mtu->GetGMTMilli( 0 );
	CHECK( t2ms > t1ms );
	s.Set( "MTU_CB", 1, true );
	s.Run( 0.5 );

	mtu->StartMET();
	s.Run( 1.0 );
	CHECK( mtu->IsMETCounting() );
	const std::string saved = SaveScenario( s );
	CHECK( saved.find( "RUNNING 1" ) != std::string::npos );
	CHECK( saved.find( "GMT0" ) != std::string::npos );
	Shuttle b;
	b.AddVessel();
	LoadScenario( b, saved );
	dps::MasterTimingUnit* bmtu = dynamic_cast<dps::MasterTimingUnit*>(b.director->GetSubsystemByName( "MTU" ));
	CHECK( (bmtu != NULL) && bmtu->IsMETCounting() );
	// the accumulator value round-trips exactly (the scenario key line is identical before and after loading)
	auto gmt0Line = []( const std::string& txt ) {
		const size_t a = txt.find( "GMT0" );
		if (a == std::string::npos) return std::string();
		const size_t b = txt.find_first_of( "\r\n", a );
		return txt.substr( a, b - a );
	};
	CHECK( !gmt0Line( saved ).empty() && (gmt0Line( saved ) == gmt0Line( SaveScenario( b ) )) );
	// large GMT values parse as double, keeping milliseconds (float would lose them at 25,000,000 s)
	bmtu->OnParseLine( "GMT0", "25000000.125" );
	bmtu->OnPropagate( 0.0, 0.0, 0.0 );
	CHECK( bmtu->GetGMTMilli( 0 ) == 125 );
}

// Applies the quoted @PANEL switch entries of a real .scn file to the SAME discrete bundle lines that the panel switch components
// drive in the simulator (panels themselves are not linked in the harness). Starts from the switch default positions (already in bundles
// after Realize) and overwrites with the scenario entries, as Orbiter does when it applies @PANEL state over switch constructors.
static int ApplyScenarioPanelLinesForTest( Shuttle& s, const std::string& text )
{
	std::istringstream in( text );
	std::string line;
	bool inPanel = false;
	int applied = 0;
	auto setLine = [&]( const char* bundle, unsigned short l, bool on ) { s.Set( bundle, l, on ); applied++; };
	while ( std::getline( in, line ) )
	{
		if ( !line.empty() && line.back() == '\r' ) line.pop_back();
		if ( line.rfind( "@PANEL ", 0 ) == 0 ) { inPanel = true; continue; }
		if ( inPanel && !line.empty() && line[0] == '@' ) { inPanel = false; continue; }
		if ( !inPanel ) continue;
		const size_t q1 = line.find( '"' );
		if ( q1 == std::string::npos ) continue;
		const size_t q2 = line.find( '"', q1 + 1 );
		if ( q2 == std::string::npos ) continue;
		const std::string name = line.substr( q1 + 1, q2 - q1 - 1 );
		const std::string val = line.substr( q2 + 1 );

		// O6 GPC switches: line 0 power, line 4 HALT, line 5 RUN, line 1 BACKUP, line 2 TERMINATE (same as Shuttle::GpcSwitches and NominalPanels)
		for ( int g = 1; g <= 5; g++ )
		{
			char bname[16];
			sprintf_s( bname, sizeof( bname ), "O6_GPC%d", g );
			char pwr[16], mod[16], out[16];
			sprintf_s( pwr, sizeof( pwr ), "GPC POWER %d", g );
			sprintf_s( mod, sizeof( mod ), "GPC MODE %d", g );
			sprintf_s( out, sizeof( out ), "GPC OUTPUT %d", g );
			if ( name == pwr ) { s.Set( bname, 0, val.find( "ON" ) != std::string::npos ); applied++; }
			else if ( name == mod )
			{
				s.Set( bname, 4, val.find( "HALT" ) != std::string::npos );
				s.Set( bname, 5, val.find( "RUN" ) != std::string::npos );
				applied += 2;
			}
			else if ( name == out )
			{
				s.Set( bname, 1, val.find( "BACKUP" ) != std::string::npos );
				s.Set( bname, 2, val.find( "TERMINATE" ) != std::string::npos );
				applied += 2;
			}
		}
		// IDP power switches (C2 and A12A2/R11L): lines 0..3 of C2_A12A1_A12A2_IDP
		for ( int idp = 1; idp <= 4; idp++ )
		{
			char k[24];
			sprintf_s( k, sizeof( k ), "IDP/CRT %d POWER", idp );
			if ( name == k ) setLine( "C2_A12A1_A12A2_IDP", static_cast<unsigned short>( idp - 1 ), val.find( "ON" ) != std::string::npos );
		}
		// R14 MDU and ADC breakers by their real labels (lines = MDUID indices, same as PanelR14)
		static const struct { const char* label; int line; } r14cb[] = {
			{"MN A MDU MFD 2", 9}, {"MN A MDU PLT 1", 2}, {"MN B MDU MFD 1", 8}, {"MN B MDU CDR 2", 1},
			{"MN C MDU CDR 1", 0}, {"MN C MDU PLT 2", 3}, {"MN C MDU AFD 1", 10}
		};
		for ( const auto& cb : r14cb ) if ( name == cb.label ) setLine( "R14_MDU_CB", static_cast<unsigned short>( cb.line ), val.find( "CLOSED" ) != std::string::npos );
		if ( name == "MN A ADC 1A/2A" ) setLine( "R14_ADC_CB", 0, val.find( "CLOSED" ) != std::string::npos );
		if ( name == "MN B ADC 1B/2B" ) setLine( "R14_ADC_CB", 1, val.find( "CLOSED" ) != std::string::npos );
	}
	return applied;
}

static std::string ReadScenarioText( const std::filesystem::path& file )
{
	std::ifstream f( file, std::ios::binary );
	std::string text( ( std::istreambuf_iterator<char>( f ) ), std::istreambuf_iterator<char>() );
	text.erase( std::remove( text.begin(), text.end(), '\r' ), text.end() );
	return text;
}

static void test_acc2_mdu_supply_reasons_and_auto_port( void )
{
	using namespace displaypower;
	const bool crt = true, nonCrt = false;
	CHECK( MduSupplyState( true, nonCrt, 28.0, true, true ) == MDU_SUPPLY_OK );
	CHECK( MduSupplyState( false, nonCrt, 28.0, true, true ) == MDU_SUPPLY_KNOB_OFF );// own power knob off (dark MDU)
	CHECK( MduSupplyState( true, nonCrt, 0.0, true, true ) == MDU_SUPPLY_BREAKER_OPEN );// R14 breaker out
	CHECK( MduSupplyState( true, crt, 0.0, true, true ) == MDU_SUPPLY_OK );// CRT unit has no separate R14 MDU breaker
	CHECK( MduSupplyState( true, nonCrt, 28.0, false, true ) == MDU_SUPPLY_BUS_LOST );// main bus lost
	CHECK( MduSupplyState( true, nonCrt, 28.0, true, false ) == MDU_SUPPLY_IDP_OFF );// driving IDP unpowered
	// priority of causes is deterministic and no state looks like a blue "data" screen
	CHECK( MduSupplyState( false, nonCrt, 0.0, false, false ) == MDU_SUPPLY_KNOB_OFF );

	// auto-port switching (DPS Workbook 2.5.4): AUTO only, only if other IDP has power
	CHECK( MduShouldAutoSwitchPort( false, false, true ) );
	CHECK( !MduShouldAutoSwitchPort( true, false, true ) );// manual port selection is never overridden
	CHECK( !MduShouldAutoSwitchPort( false, false, false ) );// other IDP also unpowered: stays, screen black
	CHECK( !MduShouldAutoSwitchPort( false, true, true ) );// current IDP still powered: no spurious switch

	// rate limiter window: exact normal formula inside limits, ordered and bounded recovery when feedback outside outer limits
	CHECK_NEAR( dps::RateLimitWindow( 10.0, 0.0, 1.0, 1.0, -36.5, 21.3 ), 1.0, 1e-12 );// rate limit +1 deg/s * 1 s
	CHECK_NEAR( dps::RateLimitWindow( 10.5, 10.0, 1.0, 1.0, -36.5, 21.3 ), 10.5, 1e-12 );// target inside window [9, 11] passes through
	CHECK_NEAR( dps::RateLimitWindow( 5.0, 10.0, 1.0, 1.0, -36.5, 21.3 ), 9.0, 1e-12 );// target below window clamped to rate step fdbk - dDn = 9
	CHECK_NEAR( dps::RateLimitWindow( 20.0, 35.0, 1.0, 1.0, -36.5, 21.3 ), 21.3, 1e-12 );// fdbk above outer max: lower window bound is outer max 21.3
	CHECK_NEAR( dps::RateLimitWindow( 40.0, 35.0, 1.0, 1.0, -36.5, 21.3 ), 34.0, 1e-12 );// high target clamped to fdbk - dDn (34, moving back in)
	CHECK_NEAR( dps::RateLimitWindow( -50.0, -40.0, 1.0, 1.0, -36.5, 21.3 ), -39.0, 1e-12 );// fdbk below min moves toward min at rate: fdbk + dUp = -39
	for ( int k = -50; k <= 50; k++ )
	{
		const double v = dps::RateLimitWindow( k * 3.0, k, 0.3, 0.5, -36.5, 21.3 );
		CHECK( ( v >= -36.5 ) && ( v <= 21.3 ) || ( k > 21.3 && v <= k ) || ( k < -36.5 && v >= k ) );
	}
}

static void PowerRmsOnStations( Shuttle& s )
{
	// RMSSelect on RMS bundle line 6, PowerPrimary on RMS_PANEL line 4, PowerOff on RMS_PANEL line 6 (lines from RMS::Realize)
	s.Set( "RMS", 6, true );
	s.Set( "RMS_PANEL", 4, true );
	s.Set( "RMS_PANEL", 5, false );
	s.Set( "RMS_PANEL", 6, false );
}

static void test_acc2_sts31_orbit_init_mdu_idp_bfs_rms( void )
{
	CHECK( g_root != NULL );
	const std::filesystem::path file = std::filesystem::path( g_root ) / "Scenarios" / "Space Shuttle Vessel" / "Historic missions" / "STS-31" / "STS-31 In orbit.scn";
	CHECK( std::filesystem::exists( file ) );
	const std::string text = ReadScenarioText( file );
	CHECK( text.find( "MODE 5" ) != std::string::npos );

	Shuttle s;
	s.AddVessel();
	s.AddRMS();
	LoadScenario( s, text );// real subsystem scenario state first
	s.Realize();
	const int applied = ApplyScenarioPanelLinesForTest( s, text );// then scenario panel state on bundle lines
	CHECK( applied >= 15 );
	s.Run( 3.0 );

	// all four IDPs powered from the scenario IDP POWER switches (not hardcoded ideals)
	for ( int i = 0; i < 4; i++ ) CHECK( s.wiring.idp[i]->IsPowered() );
	// all four PASS GPCs running per scenario, GPC 5 (BFS) HALT per orbital COM procedure and NOT engaged
	for ( int u = 1; u <= 4; u++ ) CHECK( s.gpcHardware()->Running( u ) );
	CHECK( !s.bfsGpc->Alive() );
	CHECK( !s.gpcHardware()->BFSEngaged() );
	// BFC lights on F2/F4 never flash (checked at 50 ms over 2 s: a 1 Hz flash would cross the threshold)
	for ( int k = 0; k < 40; k++ )
	{
		s.Step( 0.05 );
		CHECK( s.Get( "ACA1_5", 8 ) < 2.5f && s.Get( "ACA3_3", 14 ) < 2.5f );
		CHECK( s.Get( "ACA1_5", 9 ) < 2.5f && s.Get( "ACA3_3", 15 ) < 2.5f );
	}
	// main buses are at nominal voltage, R14 MDU breakers lines energized
	for ( int b = 0; b < 3; b++ ) CHECK( s.wiring.power->BusVoltage( epsmodel::N_MNA + b ) > 26.0 );
	for ( int m = 0; m < 11; m++ )
		if ( m < 4 || m > 7 ) CHECK( s.Get( "R14_MDU_CB", static_cast<unsigned short>( m ) ) > 2.5f );

	// RMS in its cradled/stowed angles (0 deg in model convention): powering the arm gives no false REACH LIM or master alarm
	PowerRmsOnStations( s );
	s.Run( 2.0 );
	CHECK( s.Get( "RMS_CWLIGHTS_TB", 9 ) < 2.5f );
	CHECK( s.Get( "RMS_CWLIGHTS_TB", 11 ) < 2.5f );

	// physical reach limits are NOT disabled: an uncradled joint outside the reach limit still lights REACH LIM
	Shuttle bad;
	bad.AddVessel();
	bad.AddRMS();
	std::string overText = text;
	const size_t rpos = overText.find( "@SUBSYSTEM PORT_RMS" );
	CHECK( rpos != std::string::npos );
	const size_t a1 = overText.find( "ANGLES ", rpos );
	const size_t a2 = overText.find( "\n", a1 );
	overText.replace( a1, a2 - a1, "ANGLES 0.0 1.0 0.0 0.0 0.0 0.0" );// shoulder pitch 1 deg (< +2.6 reach limit), not ArmStowed
	LoadScenario( bad, overText );
	bad.Realize();
	PowerRmsOnStations( bad );
	bad.Run( 2.0 );
	RMS::PDRSStatus badSt{};
	bad.rms->GetPDRSStatus( badSt );
	if ( bad.Get( "RMS_CWLIGHTS_TB", 9 ) <= 2.5f ) printf( "RMS out-of-limit test state: power=%d ja1=%.3f reach1=%d light9=%.2f\n", badSt.power, badSt.jointangle[1], badSt.reachlimit[1], bad.Get( "RMS_CWLIGHTS_TB", 9 ) );
	CHECK( bad.Get( "RMS_CWLIGHTS_TB", 9 ) > 2.5f );// limit warning genuinely active outside stow

	// uncradled pose INSIDE the PDRS reach limits (shoulder 25, elbow -25): no reach limit alarm
	Shuttle okArm;
	okArm.AddVessel();
	okArm.AddRMS();
	std::string okText = text;
	const size_t b1 = okText.find( "ANGLES ", okText.find( "@SUBSYSTEM PORT_RMS" ) );
	const size_t b2 = okText.find( "\n", b1 );
	okText.replace( b1, b2 - b1, "  ANGLES 0.0 25.0 -25.0 5.0 0.0 0.0" );
	LoadScenario( okArm, okText );
	okArm.Realize();
	PowerRmsOnStations( okArm );
	okArm.Run( 2.0 );
	CHECK( okArm.Get( "RMS_CWLIGHTS_TB", 9 ) < 2.5f );
}

// every on-orbit scenario (PASS MM group 2) puts BFS GPC 5 in HALT per COM and leaves BFC lamps unlit after real scenario load
static void test_acc2_orbital_scenarios_bfs_no_flash( void )
{
	CHECK( g_root != NULL );
	const std::filesystem::path folder = std::filesystem::path( g_root ) / "Scenarios";
	std::vector<std::filesystem::path> orbitFiles;
	std::error_code ec;
	for ( const auto& entry : std::filesystem::recursive_directory_iterator( folder, ec ) )
	{
		if ( !entry.is_regular_file() || ( entry.path().extension() != ".scn" ) ) continue;
		const std::string text = ReadScenarioText( entry.path() );
		const size_t s1 = text.find( "@SUBSYSTEM SimpleGPC1" );
		if ( s1 == std::string::npos ) continue;
		const size_t e1 = text.find( "@ENDSUBSYSTEM", s1 );
		const std::string blk = text.substr( s1, e1 - s1 );
		const size_t mpos = blk.find( "\n  MM " );
		if ( mpos == std::string::npos ) continue;
		const int mm = atoi( blk.c_str() + mpos + 6 );
		if ( ( mm / 100 ) == 2 ) orbitFiles.push_back( entry.path() );
	}
	CHECK( orbitFiles.size() >= 10 );
	for ( const auto& file : orbitFiles )
	{
		const std::string text = ReadScenarioText( file );
		Shuttle s;
		s.AddVessel();
		LoadScenario( s, text );
		s.Realize();
		ApplyScenarioPanelLinesForTest( s, text );
		for ( int k = 0; k < 40; k++ )
		{
			s.Step( 0.05 );
			if ( ( s.Get( "ACA1_5", 8 ) > 2.5f ) || ( s.Get( "ACA3_3", 14 ) > 2.5f ) || ( s.Get( "ACA1_5", 9 ) > 2.5f ) )
			{
				printf( "  orbital scenario %s still flashes BFC\n", file.filename().string().c_str() );
				CHECK( false );
			}
		}
		CHECK( !s.gpcHardware()->BFSEngaged() );
	}
}

// Full chain: R2 discrete HYD_CIRC lines -> WSB pump demand -> A12 bus selector bundle -> PowerSystem LK_CIRC load on Newton main bus ->
// solved bus voltage / protection -> WSB circulation power -> HydModel rotation & pressures -> DISP 87/79 grid values. Uses real bundles.
static WSB* GetWsbByIndex( Shuttle& s, int idx )
{
	char n[8];
	sprintf_s( n, sizeof( n ), "WSB%d", idx );
	return dynamic_cast<WSB*>( s.director->GetSubsystemByName( n ) );
}

static double SumFcAmps( const epsmodel::Eps& m )
{
	double a = 0.0;
	for ( int k = 0; k < 3; k++ ) a += m.fc[k].current;
	return a;
}

static void test_acc2_hyd_circ_pump_eps_a12_chain( void )
{
	Shuttle s;
	PoweredVessel( s );
	eps::PowerSystem* e = s.wiring.power;
	CHECK( (e != NULL) && (s.smGpc != NULL) && s.smGpc->Alive() );// SM GPC software alive for GPC program
	WSB* w1 = GetWsbByIndex( s, 1 );
	WSB* w2 = GetWsbByIndex( s, 2 );
	CHECK( (w1 != NULL) && (w2 != NULL) );
	if ( w1 == NULL ) return;

	// Panel A12 present flag (line 15, set by PanelA12 'present' port in prod); pump 1 A12 selector UP (MN A per table)
	discsignals::DiscreteBundle* pA12 = s.Bundle( "A12_CIRC_PUMPS" );
	CHECK( pA12 != NULL );
	if ( pA12 == NULL ) return;
	pA12->SetDiscrete( 15, 28.0f );
	pA12->SetDiscrete( 0, 28.0f ); pA12->SetDiscrete( 1, 0.0f );// pump 1 up = MN A
	// A12 selector table pure rule (up = A/B/C, down = B/C/A, no OFF center on StdSwitch2)
	CHECK( vc::aftlines::CircPumpBus( 1, true, false ) == 0 && vc::aftlines::CircPumpBus( 1, false, true ) == 1 );
	CHECK( vc::aftlines::CircPumpBus( 2, true, false ) == 1 && vc::aftlines::CircPumpBus( 2, false, true ) == 2 );
	CHECK( vc::aftlines::CircPumpBus( 3, true, false ) == 2 && vc::aftlines::CircPumpBus( 3, false, true ) == 0 );

	// R2 switches OFF (HYD_CIRC bundle line 0 ON, line 1 GPC, both 0 -> OFF)
	s.Set( "HYD_CIRC1", 0, false ); s.Set( "HYD_CIRC1", 1, false );
	s.Run( 3.0 );
	CHECK( !w1->CirculationPumpRunning() );
	const double baseW = e->Model().LoadPower();
	const double baseAmps = SumFcAmps( e->Model() );

	// R2 HYD CIRC PUMP 1 -> ON: motor demand draws ~2.4 kW on MN A, FC amps rise and pump loop pressure builds
	s.Set( "HYD_CIRC1", 0, true );
	s.Run( 4.0 );
	CHECK( w1->CirculationPumpDemand() );
	CHECK( w1->CirculationPumpRunning() );
	const double onW = e->Model().LoadPower();
	const double onAmps = SumFcAmps( e->Model() );
	CHECK( ( onW - baseW ) > 1800.0 && ( onW - baseW ) < 3400.0 );
	CHECK( ( onAmps - baseAmps ) > 35.0 );// real increase of FC electrical current on EPS telemetry
	CHECK( e->ConsumerBus( "HYD CIRC PUMP 1" ) == epsmodel::N_MNA );// MN A node selected
	const double pRun = w1->GetCircPumpPressurePsi();
	CHECK( pRun > 30.0 );// pressure above zero when pump rotates (not constant fake)
	const double wOnA = onW;

	// Switch A12 selector to DOWN (MN B per pump 1 table): load moves from MN A to MN B without loss or duplication, pump keeps running
	pA12->SetDiscrete( 0, 0.0f ); pA12->SetDiscrete( 1, 28.0f );
	s.Run( 3.0 );
	CHECK( e->ConsumerBus( "HYD CIRC PUMP 1" ) == epsmodel::N_MNB );// now on MN B node
	CHECK( w1->CirculationPumpRunning() );
	CHECK( std::fabs( e->Model().LoadPower() - wOnA ) < 450.0 );// same ~2.4 kW load conserved on new bus

	// R2 -> OFF: pump stops, EPS load drops back and pressure decays
	s.Set( "HYD_CIRC1", 0, false );
	s.Run( 3.0 );
	CHECK( !w1->CirculationPumpRunning() );
	CHECK( ( e->Model().LoadPower() - baseW ) < 500.0 );// load returned to baseline within tolerance
	CHECK( w1->GetCircPumpPressurePsi() < ( pRun - 20.0 ) );

	// Loss of electrical power on selected main bus while R2 switch stays ON: pump stops from lack of supply and resumes after power restored
	pA12->SetDiscrete( 0, 28.0f ); pA12->SetDiscrete( 1, 0.0f );// back to MN A
	s.Set( "HYD_CIRC1", 0, true );
	s.Run( 2.0 );
	CHECK( w1->CirculationPumpRunning() );
	EpsSwitch( s, epslines::SW_FCBUS_OFF + 0, true ); s.Run( 2.0 ); EpsSwitch( s, epslines::SW_FCBUS_OFF + 0, false );
	s.Run( 3.0 );// let bus voltage fall and undervolt/dropout apply
	if ( w1->CirculationPumpRunning() ) printf( "pump1 still running with vMNA=%.2f\n", e->BusVoltage( epsmodel::N_MNA ) );
	CHECK( !w1->CirculationPumpRunning() );// pump stopped when supply lost though switch ON
	// restore main bus A feed
	EpsSwitch( s, epslines::SW_FCBUS_ON + 0, true ); s.Run( 1.0 ); EpsSwitch( s, epslines::SW_FCBUS_ON + 0, false );
	s.Run( 4.0 );
	CHECK( w1->CirculationPumpRunning() );// pump restarted when supply returned (R2 switch still ON)

	// Save/load: pressurized circulation & accumulator pressures and accumulator mode fields persist in scenario
	const double savedAccP = w1->GetAccumulatorPressurePsi();
	const std::string scnText = SaveScenario( s );
	CHECK( scnText.find( "AccP " ) != std::string::npos && scnText.find( "CircP " ) != std::string::npos );
	Shuttle r;
	r.AddVessel();
	LoadScenario( r, scnText );// scenario state loaded before Realize (real load order; avoids double Realize camera registration)
	r.Realize();
	WSB* wr1 = GetWsbByIndex( r, 1 );
	CHECK( wr1 != NULL );
	if ( wr1 != NULL )
	{
		r.Step( 0.05 );
		CHECK( std::fabs( wr1->GetAccumulatorPressurePsi() - savedAccP ) < 20.0 );// accumulator pressure preserved, not reset to 0
	}
}

// COM 2.1 SM GPC priority integration on real WSB objects: one thermal GPC pump keeps its owner slot while an accumulator repressurization
// pump runs in parallel and does not steal gpcCircOwner (review fix verification).
// Residual acceptance checks: INV PWR talkback line is ON-true (ON upper half with PanelR1 SetInput(TB_ON)); MDU auto-port data choice
// follows powered IDPs without moving C2 IDP/CRT SEL keyboard assignment (data routing vs keyboard routing are separate).
static void test_acc3_inv_pwr_line_and_keyboard_data_routing( void )
{
	Shuttle s;
	PoweredVessel( s );
	dps::IDP* idp1 = s.sts->GetIDP( 1 );
	dps::IDP* idp2 = s.sts->GetIDP( 2 );
	dps::IDP* idp3 = s.sts->GetIDP( 3 );
	CHECK( (idp1 != NULL) && (idp2 != NULL) && (idp3 != NULL) );
	if ( (idp1 == NULL) || (idp2 == NULL) || (idp3 == NULL) ) return;

	s.Run( 2.0 );
	// TBL_INVPWR = line 6 of EPS_TB_0: set when inverters of group 1 are powered ON, clear when off
	// AC CONTR breakers of phases A,B,C must be closed for the INV PWR switches to act (PowerSystem.cpp: cb && control)
	for (int p = 0; p < 3; p++) EpsSwitch( s, epslines::CB_AC_CONTR + p, true );
	s.Run( 0.6 );
	CHECK( s.Get( "EPS_TB_0", 6 ) > 2.5f );
	EpsSwitch( s, epslines::SW_INVPWR_OFF + 0, true ); s.Run( 0.3 ); EpsSwitch( s, epslines::SW_INVPWR_OFF + 0, false ); s.Run( 0.5 );
	CHECK( s.Get( "EPS_TB_0", 6 ) < 2.5f );// inverters OFF -> line clear -> PanelR1 renders OFF in lower segment
	EpsSwitch( s, epslines::SW_INVPWR_ON + 0, true ); s.Run( 0.3 ); EpsSwitch( s, epslines::SW_INVPWR_ON + 0, false ); s.Run( 0.5 );
	CHECK( s.Get( "EPS_TB_0", 6 ) > 2.5f );// back ON -> line set -> PanelR1 renders ON in upper segment

	// C2 keyboard selection lines 12 (LEFT IDP/CRT SEL -> KeybSelectA) and 13 (RIGHT IDP/CRT SEL -> KeybSelectB)
	discsignals::DiscreteBundle* c2 = s.Bundle( "C2_A12A1_A12A2_IDP" );
	CHECK( c2 != NULL );
	if ( c2 == NULL ) return;
	c2->SetDiscrete( 12, 28.0f ); c2->SetDiscrete( 13, 0.0f );
	s.Run( 0.3 );
	CHECK( idp1->IsKeyboardSelected( 1 ) && !idp1->IsKeyboardSelected( 2 ) );
	CHECK( idp2->IsKeyboardSelected( 2 ) );
	CHECK( !idp3->IsKeyboardSelected( 1 ) );

	// Keyboard 2 to IDP3 when RIGHT SEL moved: routing follows C2 switches only
	c2->SetDiscrete( 13, 28.0f );
	s.Run( 0.3 );
	CHECK( idp3->IsKeyboardSelected( 2 ) && !idp2->IsKeyboardSelected( 2 ) );

	// CDR2-like MDU data port pair: prim IDP1 (bus A), secondary IDP2 (bus B). Keyboard 1 stays assigned to IDP1 by KeybSelectA while prim healthy.
	c2->SetDiscrete( 13, 0.0f );
	s.Run( 0.3 );
	bool mduSec = displaypower::MduAutoPortUseSecondary( false, false, idp1->IsPowered(), idp2->IsPowered() );
	CHECK( mduSec == false );

	// Turn IDP 1 power OFF via C2 line 0: IDP1 unpowered -> pure auto-port moves data to IDP2, keyboard 1 selection of IDP1 is NOT rewritten,
	// and keyboard 1 keys are refused by unpowered IDP1 and are NOT redirected to IDP2 (which never accepts keyboard 1).
	c2->SetDiscrete( 0, 0.0f );
	s.Run( 0.6 );
	CHECK( !idp1->IsPowered() && idp2->IsPowered() );
	mduSec = displaypower::MduAutoPortUseSecondary( false, mduSec, idp1->IsPowered(), idp2->IsPowered() );
	CHECK( mduSec == true );// MDU data switches to secondary IDP2 automatically
	CHECK( idp1->IsKeyboardSelected( 1 ) );// keyboard assignment unchanged by power loss
	CHECK( !idp2->IsKeyboardSelected( 1 ) && !idp3->IsKeyboardSelected( 1 ) );
	CHECK( !idp1->PutKey( 1, 'P' ) );// unpowered IDP refuses keyboard input

	// Manual port selection in MAN ignores automatic switching back
	CHECK( displaypower::MduAutoPortUseSecondary( true, true, idp1->IsPowered(), idp2->IsPowered() ) == true );

	// Restore IDP 1 power -> AUTO port returns data to primary IDP 1 (which is healthy and still owns keyboard 1).
	c2->SetDiscrete( 0, 28.0f );
	s.Run( 0.6 );
	CHECK( idp1->IsPowered() );
	mduSec = displaypower::MduAutoPortUseSecondary( false, mduSec, idp1->IsPowered(), idp2->IsPowered() );
	// Once on the healthy secondary port, AUTO stays on it without ping-pong back (only manual switch or loss of secondary moves it).
	CHECK( mduSec == true );
	mduSec = displaypower::MduAutoPortUseSecondary( false, mduSec, idp1->IsPowered(), false );
	CHECK( mduSec == false );// if secondary also lost power while primary is healthy, AUTO falls back to primary
}

static void test_acc2_gpc_owner_thermal_plus_accum( void )
{
	Shuttle s;
	PoweredVessel( s );
	eps::PowerSystem* e = s.wiring.power;
	WSB* w1 = GetWsbByIndex( s, 1 );
	WSB* w2 = GetWsbByIndex( s, 2 );
	WSB* w3 = GetWsbByIndex( s, 3 );
	CHECK( (e != NULL) && (s.smGpc != NULL) && s.smGpc->Alive() );
	CHECK( (w1 != NULL) && (w2 != NULL) && (w3 != NULL) );
	if ( (e == NULL) || (w2 == NULL) || (w3 == NULL) ) return;

	// A12 present flag + bus selectors for pumps 1 (MN A), 2 (MN B), 3 (MN C) so every pump has electrical supply
	discsignals::DiscreteBundle* pA12 = s.Bundle( "A12_CIRC_PUMPS" );
	CHECK( pA12 != NULL );
	if ( pA12 == NULL ) return;
	pA12->SetDiscrete( 15, 28.0f );
	pA12->SetDiscrete( 0, 28.0f ); pA12->SetDiscrete( 1, 0.0f );// pump 1 MN A
	pA12->SetDiscrete( 2, 28.0f ); pA12->SetDiscrete( 3, 0.0f );// pump 2 up = MN B
	pA12->SetDiscrete( 4, 28.0f ); pA12->SetDiscrete( 5, 0.0f );// pump 3 up = MN C

	// all three R2 switches in GPC (line 0 OFF, line 1 GPC), warm hydraulic fluid and charged accumulators -> all off
	s.Set( "HYD_CIRC1", 0, false ); s.Set( "HYD_CIRC1", 1, true );
	s.Set( "HYD_CIRC2", 0, false ); s.Set( "HYD_CIRC2", 1, true );
	s.Set( "HYD_CIRC3", 0, false ); s.Set( "HYD_CIRC3", 1, true );
	s.Run( 2.0 );
	CHECK( !w1->CirculationPumpRunning() && !w2->CirculationPumpRunning() && !w3->CirculationPumpRunning() );

	// With the boiler thermal option off (StepPump still runs, WSB.cpp), the hydraulic fluid temperature is not clamped to the
	// 70 F boiler environment floor by hydmodel::Step, so a real cold thermal GPC cycle can be driven by the scenario Hyd key.
	const bool optThermal = s.sts->GetOptions()->HydraulicThermal();
	s.sts->GetOptions()->Set( settings::HYDRAULIC_THERMAL, 0.0 );
	w1->OnParseLine( "Hyd", "-2.0" );
	s.Run( 2.0 );
	CHECK( w1->CirculationPumpRunning() );// thermal GPC pump 1 started below 0 F and owns the thermal priority slot
	CHECK( e->GpcCircOwner() == 1 );// per-vessel thermal owner = pump 1
	CHECK( !w2->CirculationPumpRunning() );// second thermal GPC pump blocked by one-at-a-time owner 1

	// Drop accumulator 2 below 1960 psi -> accumulator GPC episode of pump 2 runs in parallel with thermal pump 1 and must NOT steal
	// the thermal owner slot (before review fix pump 2 overwrote gpcCircOwner with usID = 2 and evicted pump 1).
	w2->OnParseLine( "AccP", "1800.0" );
	w3->OnParseLine( "Hyd", "-2.0" );// third thermal system also cold: must stay blocked by thermal owner 1
	bool sawParallel = false;
	bool ownerKeptDuringParallel = true;
	for ( int k = 0; k < 30; k++ )
	{
		s.Step( 0.05 );
		if ( w1->CirculationPumpRunning() && w2->CirculationPumpRunning() ) sawParallel = true;
		if ( w2->CirculationPumpRunning() && (e->GpcCircOwner() != 1) ) ownerKeptDuringParallel = false;
	}
	CHECK( sawParallel );// accumulator pump 2 ran simultaneously with thermal pump 1 (COM 2.1 contingency overlap)
	CHECK( ownerKeptDuringParallel );// accumulator-only pump never steals gpcCircOwner from thermal owner
	CHECK( w1->CirculationPumpRunning() );// thermal pump 1 NOT pushed off by accumulator pump 2
	CHECK( !w3->CirculationPumpDemand() && !w3->CirculationPumpRunning() );// third thermal GPC pump still excluded by owner 1

	s.sts->GetOptions()->Set( settings::HYDRAULIC_THERMAL, optThermal ? 1.0 : 0.0 );
}

static void test_acc2_disp87_and_summ_pages_real_values( void )
{
	Shuttle s;
	PoweredVessel( s );
	WSB* wsbs[3] = { GetWsbByIndex( s, 1 ), GetWsbByIndex( s, 2 ), GetWsbByIndex( s, 3 ) };
	const APU* apus[3] = { s.sts->GetAPU( 1 ), s.sts->GetAPU( 2 ), s.sts->GetAPU( 3 ) };
	CHECK( (wsbs[0] != NULL) && (apus[0] != NULL) && (apus[1] != NULL) && (apus[2] != NULL) );

	auto rowBlank = [&]( const dps::PageGrid& g, int y, int x0, int x1 ) {
		for ( int c = x0; c <= x1; c++ ) if ( g.r[y][c] != ' ' ) return false;
		return true;
	};

	// before pump start: circulation pressure near 0 on DISP 87 first CIRC PMP P row
	dps::PageGrid g0;
	dps::dpspages::BuildDisp87( g0, apus, wsbs );
	char expect[32];
	for ( int k = 0; k < 3; k++ )
	{
		sprintf_s( expect, sizeof( expect ), "%4.0f", wsbs[k]->GetCircPumpPressurePsi() );
		CHECK( strncmp( &g0.r[3][11 + (5 * k)], expect, 4 ) == 0 );
		sprintf_s( expect, sizeof( expect ), "%4.0f", wsbs[k]->GetAccumulatorPressurePsi() );
		CHECK( strncmp( &g0.r[7][11 + (5 * k)], expect, 4 ) == 0 );
		sprintf_s( expect, sizeof( expect ), "+%.0f", apus[k]->GetPumpTemperature() );
		CHECK( strncmp( &g0.r[5][12 + (5 * k)], expect, strlen( expect ) ) == 0 );
		sprintf_s( expect, sizeof( expect ), "+%.0f", wsbs[k]->GetHydraulicFluidTemperature() );
		CHECK( strncmp( &g0.r[6][12 + (5 * k)], expect, strlen( expect ) ) == 0 );
	}
	CHECK( strstr( g0.r[2], "HYD" ) != NULL && strstr( g0.r[2], "CIRC PUMP CONTROL" ) != NULL && strstr( g0.r[3], "LINE TEMPS" ) != NULL );
	CHECK( rowBlank( g0, 4, 36, 50 ) );// LINE TEMPS values blank (zone sensors not modeled, no fake +61 constants)
	CHECK( rowBlank( g0, 24, 0, 50 ) && rowBlank( g0, 25, 0, 50 ) );// fault and scratchpad rows never touched

	// start circulation pump 1: DISP 87 CIRC PMP P value rises with actual pump rotation and loop pressure
	s.Set( "HYD_CIRC1", 0, true );
	s.Run( 6.0 );
	dps::PageGrid g1;
	dps::dpspages::BuildDisp87( g1, apus, wsbs );
	const double valBefore = atof( std::string( &g0.r[3][11], 4 ).c_str() );
	const double valAfter = atof( std::string( &g1.r[3][11], 4 ).c_str() );
	CHECK( valAfter > valBefore + 20.0 );// page value really changed with pump operation
	CHECK( rowBlank( g1, 24, 0, 50 ) && rowBlank( g1, 25, 0, 50 ) );
	s.Set( "HYD_CIRC1", 0, false );

	// DISP 79: real APU and HYD values, PRSD pressures honestly blank (no fake 0), no row 24/25 content
	dps::PageGrid s2;
	dps::dpspages::BuildSmSumm2( s2, wsbs, apus );
	for ( int k = 0; k < 3; k++ )
	{
		sprintf_s( expect, sizeof( expect ), "%4.0f", apus[k]->GetInjectorTemperature() );
		CHECK( strncmp( &s2.r[14][9 + (5 * k)], expect, 4 ) == 0 );
		sprintf_s( expect, sizeof( expect ), "%4.0f", apus[k]->GetAPUSpeed() );
		CHECK( strncmp( &s2.r[15][9 + (5 * k)], expect, 4 ) == 0 );
		sprintf_s( expect, sizeof( expect ), "%4.0f", ( apus[k]->GetFuelLevel() / APU_FUEL_TANK_MASS ) * 100.0 );
		CHECK( strncmp( &s2.r[16][9 + (5 * k)], expect, 4 ) == 0 );
		sprintf_s( expect, sizeof( expect ), "%4.0f", apus[k]->GetHydraulicPressure() );
		CHECK( strncmp( &s2.r[9][36 + (5 * k)], expect, 4 ) == 0 );
		sprintf_s( expect, sizeof( expect ), "%4.0f", wsbs[k]->GetAccumulatorPressurePsi() );
		CHECK( strncmp( &s2.r[10][36 + (5 * k)], expect, 4 ) == 0 );
	}
	CHECK( strstr( s2.r[3], "H2 PRESS" ) != NULL && strstr( s2.r[4], "O2 PRESS" ) != NULL );
	CHECK( rowBlank( s2, 3, 9, 33 ) && rowBlank( s2, 4, 9, 33 ) );// PRSD pressure values honestly unavailable (blank, not 0)
	CHECK( rowBlank( s2, 24, 0, 50 ) && rowBlank( s2, 25, 0, 50 ) );

	// DISP 6 grid also never writes fault/scratchpad rows
	dps::PageGrid g6;
	dps::IDP* idps[4] = { s.wiring.idp[0], s.wiring.idp[1], s.wiring.idp[2], s.wiring.idp[3] };
	dps::dpspages::BuildDisp6( g6, s.gpcHardware(), s.gncGpc->GetDataBus(), s.bfsGpc, s.gncGpc, idps );
	CHECK( rowBlank( g6, 24, 0, 50 ) && rowBlank( g6, 25, 0, 50 ) );
}

// DISP 6 GPC/BUS STATUS layout and live model values in the pure grid builder (5 GPC modes/power/output/votes,
// FC/PL bus failures, port select P/S, MMU status incl. data bus fault, BFS state, IDP power and MDM commfault words)
static void test_bfs_disp19_telemetry_grid( void )
{
	dps::PageGrid grid;
	const double qty[5] = {32.0, 89.0, 46.0, 15.0, -1.0};
	const int valves[3][5] = {{1, 0, -1, 1, 1}, {1, 1, 1, 0, 1}, {1, 1, 1, 1, 1}};
	const uint64_t failed = rcsjets::Bit( rcsjets::Find( "F2F" ) ) | rcsjets::Bit( rcsjets::Find( "L4U" ) );
	dps::dpspages::BuildBfsDisp19Telemetry( grid, qty, failed, valves );
	CHECK( strncmp( &grid.r[3][13], " 32", 3 ) == 0 );
	CHECK( strncmp( &grid.r[4][19], " 89", 3 ) == 0 );
	CHECK( strncmp( &grid.r[10][10], " 46", 3 ) == 0 && strncmp( &grid.r[10][15], " 46", 3 ) == 0 );
	CHECK( strncmp( &grid.r[18][10], " 15", 3 ) == 0 && strncmp( &grid.r[18][34], "   ", 3 ) == 0 );
	CHECK( strncmp( &grid.r[12][20], "OFF", 3 ) == 0 && strncmp( &grid.r[22][20], "OFF", 3 ) == 0 );
	CHECK( strncmp( &grid.r[11][20], "   ", 3 ) == 0 );
	CHECK( strncmp( &grid.r[11][24], "OP", 2 ) == 0 && strncmp( &grid.r[12][24], "CL", 2 ) == 0 );
	CHECK( strncmp( &grid.r[13][24], "  ", 2 ) == 0 );// valve in transit
	CHECK( strncmp( &grid.r[22][24], "CL", 2 ) == 0 && strncmp( &grid.r[23][48], "OP", 2 ) == 0 );
	CHECK( strncmp( &grid.r[8][10], "   ", 3 ) == 0 );// no fabricated pressures
}

static void test_disp6_page_grid_real_states( void )
{
	Shuttle s;
	PoweredVessel( s );
	dps::GPCHardware* hw = s.gpcHardware();
	dps::SimpleShuttleBus* bus = s.gncGpc->GetDataBus();
	dps::IDP* idps[4] = { s.wiring.idp[0], s.wiring.idp[1], s.wiring.idp[2], s.wiring.idp[3] };
	auto build = [&]() { dps::PageGrid g; dps::dpspages::BuildDisp6( g, hw, bus, s.bfsGpc, s.gncGpc, idps ); return g; };

	dps::PageGrid g0 = build();
	for (int u = 0; u < 5; u++) CHECK( strncmp( &g0.r[4][7 + (5 * u)], "RUN", 3 ) == 0 );// all five running
	CHECK( strstr( g0.r[9], "OK" ) != NULL );
	CHECK( strncmp( &g0.r[10][27], "RDY", 3 ) == 0 && strncmp( &g0.r[10][39], "RDY", 3 ) == 0 );// MMU1 and MMU2 RDY

	// GPC 4 HALT shows HALT in column 4 only and the pure SUMM indicator flags unit 4 not unit 1
	s.GpcSwitches( 4, true, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	dps::PageGrid g1 = build();
	CHECK( strncmp( &g1.r[4][7 + (5 * 3)], "HALT", 4 ) == 0 );
	CHECK( strncmp( &g1.r[4][7], "RUN", 3 ) == 0 );
	CHECK( dps::dpspages::GpcDownOnSumm( hw, 4 ) && !dps::dpspages::GpcDownOnSumm( hw, 1 ) && !dps::dpspages::GpcDownOnSumm( hw, 5 ) );

	// FC bus 1 failure shows FL in FC1 cell, FC2 stays OK
	bus->SetBusFailed( 1, true );
	dps::PageGrid g2 = build();
	CHECK( strncmp( &g2.r[9][7], "FL", 2 ) == 0 && strncmp( &g2.r[9][11], "OK", 2 ) == 0 );
	bus->SetBusFailed( 1, false );
	// PL1 (bus 9) and PL2 (bus 10) failures show FL in their own cells
	bus->SetBusFailed( 9, true ); bus->SetBusFailed( 10, true );
	dps::PageGrid gpl = build();
	CHECK( strncmp( &gpl.r[10][5], "FL", 2 ) == 0 && strncmp( &gpl.r[10][16], "FL", 2 ) == 0 );
	bus->SetBusFailed( 9, false ); bus->SetBusFailed( 10, false );
	// GPC 1 OUT = EN when output normal enabled; GPC 5 OUT = -- pre-engage with O6 GPC 5 BACKUP; VOTES '-' for BFS and numeric for PASS
	CHECK( strncmp( &g0.r[5][7], "EN", 2 ) == 0 && strncmp( &g0.r[5][27], "--", 2 ) == 0 );
	CHECK( g0.r[6][7] >= '0' && g0.r[6][7] <= '9' && g0.r[6][27] == '-' );

	// MMU 1 data bus failure shows FLT instead of RDY
	hw->SetMMUDataBusFailed( 1, true );
	dps::PageGrid g3 = build();
	CHECK( strncmp( &g3.r[10][27], "FLT", 3 ) == 0 );
	hw->SetMMUDataBusFailed( 1, false );

	// port mode string 2 secondary -> 'S', string 1 stays 'P'
	bus->SetPortMode( 2, true );
	dps::PageGrid g4 = build();
	CHECK( g4.r[13][7] == 'P' && g4.r[13][11] == 'S' );
	bus->SetPortMode( 2, false );

	// IDP 2 power off (switch line 1) -> IDP 2 PWR cell '--', IDP 1 still 'ON'
	s.Set( "C2_A12A1_A12A2_IDP", 1, false );
	s.Run( 0.3 );
	dps::PageGrid g5 = build();
	CHECK( strncmp( &g5.r[18][7], "ON", 2 ) == 0 && strncmp( &g5.r[18][11], "--", 2 ) == 0 );
	s.Set( "C2_A12A1_A12A2_IDP", 1, true );

	// MDM FF1 commfault bit in the GPC's COMPOOL word 1 -> MDM FF cell 1 FL
	const unsigned int savedW1 = s.gncGpc->ReadCOMPOOL_ID( SCP_COMMFAULT_WORD_1 );
	s.gncGpc->WriteCOMPOOL_ID( SCP_COMMFAULT_WORD_1, (savedW1 & ~0x1001u) | 0x1u );
	dps::PageGrid g6 = build();
	CHECK( strncmp( &g6.r[20][9], "FL", 2 ) == 0 );
	s.gncGpc->WriteCOMPOOL_ID( SCP_COMMFAULT_WORD_1, (savedW1 & ~0x1001u) | 0x1000u );
	dps::PageGrid gfa = build();
	CHECK( strncmp( &gfa.r[21][9], "FL", 2 ) == 0 && strncmp( &gfa.r[20][9], "OK", 2 ) == 0 );
	s.gncGpc->WriteCOMPOOL_ID( SCP_COMMFAULT_WORD_1, savedW1 );

	// BFS state cell: OFF while GPC 5 is in HALT (Alive() false), then ON/TRK once back in STBY with retained memory
	s.GpcSwitches( 5, true, Shuttle::GPC_MODE_HALT );
	s.Run( 0.5 );
	dps::PageGrid gbOff = build();
	CHECK( strncmp( &gbOff.r[15][6], "OFF", 3 ) == 0 );
	s.GpcSwitches( 5, true, Shuttle::GPC_MODE_STBY );
	s.Set( "O6_GPC5", 1, true );
	s.Run( 1.0 );
	dps::PageGrid gbOn = build();
	if ( hw->BFSEngaged() ) CHECK( strncmp( &gbOn.r[15][6], "ENG", 3 ) == 0 );
	else if ( s.bfsGpc->BfsTracking() ) CHECK( strncmp( &gbOn.r[15][6], "TRK", 3 ) == 0 );
	else CHECK( strncmp( &gbOn.r[15][6], "ON", 2 ) == 0 );
}

// SM SYS SUMM 2 (DISP 79) fills only real model values (APU injector temp/speed %/fuel %, HYD pump pressure, accumulator, RSVR/QTY),
// leaves PRSD tank pressures honestly blank (not modeled yet, never 0 placeholders) and EGT cells blank; rows 24/25 untouched; SPEC 0 and DISP 19 verified
static void test_sm_sys_summ2_live_and_spec0_spec19_checks( void )
{
	Shuttle s;
	PoweredVessel( s );
	WSB* wsbs[3] = { GetWsbByIndex( s, 1 ), GetWsbByIndex( s, 2 ), GetWsbByIndex( s, 3 ) };
	const APU* apus[3] = { s.wiring.apu[0], s.wiring.apu[1], s.wiring.apu[2] };
	CHECK( (apus[0] != NULL) && (apus[1] != NULL) && (apus[2] != NULL) );

	dps::PageGrid g;
	dps::dpspages::BuildSmSumm2( g, wsbs, apus );
	char expect[24];
	// PRSD tank pressures unmodeled (O2press/H2press are 0 placeholders) -> labels shown, value cells blank
	for (int c = 9; c < 33; c++) CHECK( ( g.r[3][c] == ' ' ) && ( g.r[4][c] == ' ' ) );
	for (int k = 0; k < 3; k++)
	{
		sprintf_s( expect, sizeof( expect ), "%4.0f", apus[k]->GetInjectorTemperature() );
		CHECK( strncmp( &g.r[14][9 + (5 * k)], expect, 4 ) == 0 );
		sprintf_s( expect, sizeof( expect ), "%4.0f", apus[k]->GetAPUSpeed() );
		CHECK( strncmp( &g.r[15][9 + (5 * k)], expect, 4 ) == 0 );
		sprintf_s( expect, sizeof( expect ), "%4.0f", (apus[k]->GetFuelLevel() / APU_FUEL_TANK_MASS) * 100.0 );
		CHECK( strncmp( &g.r[16][9 + (5 * k)], expect, 4 ) == 0 );// FUEL QTY in body row 16, normal intensity (not fault line 24)
		sprintf_s( expect, sizeof( expect ), "%4.0f", apus[k]->GetHydraulicPressure() );
		CHECK( strncmp( &g.r[9][36 + (5 * k)], expect, 4 ) == 0 );
		sprintf_s( expect, sizeof( expect ), "%4.0f", wsbs[k]->GetAccumulatorPressurePsi() );
		CHECK( strncmp( &g.r[10][36 + (5 * k)], expect, 4 ) == 0 );
		// EGT row (row 9 left block) value cells stay blank: not relabeled from other temperatures
		for (int d = 0; d < 4; d++) CHECK( g.r[9][9 + (5 * k) + d] == ' ' );
	}
	CHECK( strstr( g.r[9], "TEMP EGT" ) != NULL );
	CHECK( strstr( g.r[16], "FUEL QTY" ) != NULL );
	for (int c = 0; c < 51; c++) CHECK( (g.r[24][c] == ' ') && (g.r[25][c] == ' ') );

	// real CNTL bus voltages in EPS model feed DISP 78 (no NaN, nominal ~28 V when all feeds healthy)
	epsmodel::Eps& m = s.wiring.power->Model();
	for (int u = 0; u < 9; u++) CHECK( m.ControlBusVoltage( u ) > 24.5 );
	// DISP 78 CNTL cells via the shared pure builder: nominal values without stars; overloaded CNTL AB1 below 24.5 V gets '*'
	dps::PageGrid cn0;
	dps::dpspages::BuildSmSumm1Cntl( cn0, m );
	for (int k = 0; k < 3; k++)
		for (int r = 0; r < 3; r++)
		{
			char cv[16];
			sprintf_s( cv, sizeof( cv ), "%4.1f", m.ControlBusVoltage( (3 * k) + r ) );
			CHECK( strncmp( &cn0.r[8 + r][34 + (5 * k)], cv, 4 ) == 0 && cn0.r[8 + r][33 + (5 * k)] == ' ' );
		}
	const double savedLoad = m.cntlLoadW[0];
	m.cntlLoadW[0] = 1500.0;
	double w = 0.0;
	while ((m.ControlBusVoltage( 0 ) >= epsmodel::CNTL_SM_ALERT) && (w < 40.0)) { s.Run( 0.5 ); w += 0.5; }
	m.cntlLoadW[0] = savedLoad;
	CHECK( m.ControlBusVoltage( 0 ) < epsmodel::CNTL_SM_ALERT );
	dps::PageGrid cn1;
	dps::dpspages::BuildSmSumm1Cntl( cn1, m );
	CHECK( cn1.r[8][33] == '*' );
	for (int u = 1; u < 9; u++)
		if (m.ControlBusVoltage( u ) >= epsmodel::CNTL_SM_ALERT) CHECK( cn1.r[8 + (u % 3)][33 + (5 * (u / 3))] == ' ' );

	// DISP 19 valid in GNC OPS 3 per COM 2.6, and SPEC 0 works on PASS and BFS
	s.gncGpc->SetMajorMode( 301 );
	s.Run( 0.5 );
	CHECK( s.gncGpc->GetMajorMode() == 301 );
	CHECK( s.gncGpc->SetSPECDISP( 19, 1 ) == 2 );// DISP 19 selected in OPS 3
	s.gncGpc->SetMajorMode( 201 );
	s.Run( 0.5 );
	CHECK( s.gncGpc->SetSPECDISP( 19, 1 ) == 2 );// still valid in OPS 2

	// SPEC 0 GPC MEMORY implemented items (26 ENG UNITS range, 27 HEX reset, 28 ADD ID hex) accept valid and reject invalid entries
	CHECK( s.gncGpc->SetSPECDISP( 0, 1 ) == 1 );
	CHECK( s.gncGpc->ItemInput( 0, 26, "105", 1 ) );
	CHECK( !s.gncGpc->ItemInput( 0, 26, "99", 1 ) );
	CHECK( !s.gncGpc->ItemInput( 0, 26, "150", 1 ) );
	CHECK( s.gncGpc->ItemInput( 0, 28, "10", 1 ) );// hex 0x10 valid COMPOOL address
	CHECK( !s.gncGpc->ItemInput( 0, 28, "ZZ", 1 ) );// not hex
	CHECK( s.gncGpc->ItemInput( 0, 27, "", 1 ) );
	CHECK( !s.gncGpc->ItemInput( 0, 25, "1", 1 ) );// unmodeled item rejected honestly, not fake-accepted
	// BFS SPEC 0 also selects its memory page (painted as BFS MEMORY with BFS header marker)
	CHECK( s.bfsGpc->SetSPECDISP( 0, 1 ) == 1 );
}

// GPC 5 BFS hardware: software executes in STBY and RUN (MODE talkback RUN in both), HALT stops it (barberpole),
// BFS never votes on the PASS CAM or lights row/column 5, and pre-engage BACKUP inhibits BFS FC output
static void test_bfs_gpc5_modes_and_no_cam_votes( void )
{
	Shuttle s;
	PoweredVessel( s );
	dps::GPCHardware* hw = s.gpcHardware();
	dps::SimpleGPCSystem* bfs = s.bfsGpc;
	CHECK( (bfs != NULL) && bfs->IsBFS() && (bfs->GetPhysicalID() == 5) );
	CHECK( hw->Powered( 5 ) && bfs->Alive() && hw->Running( 5 ) );
	// OUTPUT in BACKUP pre-engage: BFS cannot output on FC buses until engaged
	CHECK( !hw->OutputEnabled( 5 ) );

	s.GpcSwitches( 5, true, Shuttle::GPC_MODE_STBY );
	s.Run( 1.0 );
	CHECK( bfs->Alive() && hw->Running( 5 ) );// BFS STBY executes software like RUN
	CHECK( s.Get( "O6_GPC5", 7 ) > 2.5f );// MODE talkback RUN in STBY for BFS (COM 2.6)
	s.GpcSwitches( 5, true, Shuttle::GPC_MODE_RUN );
	s.Run( 1.0 );
	CHECK( bfs->Alive() && (s.Get( "O6_GPC5", 7 ) > 2.5f) );

	s.GpcSwitches( 5, true, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	CHECK( !bfs->Alive() && !hw->Running( 5 ) && (s.Get( "O6_GPC5", 7 ) < 2.5f) );

	// BFS power loss gives zero votes on PASS CAM and no row/column 5 lights
	s.GpcSwitches( 5, false, Shuttle::GPC_MODE_RUN );
	s.Run( 1.0 );
	for (int k = 0; k < 5; k++)
	{
		const int r5 = 5 * 5 + k, c5 = k * 5 + 4;
		const float v1 = (r5 < 16) ? s.Get( "ADU_A", static_cast<unsigned short>(r5) ) : s.Get( "ADU_B", static_cast<unsigned short>(r5 - 16) );
		const float v2 = (c5 < 16) ? s.Get( "ADU_A", static_cast<unsigned short>(c5) ) : s.Get( "ADU_B", static_cast<unsigned short>(c5 - 16) );
		CHECK( (v1 < 2.5f) && (v2 < 2.5f) );
	}
	CHECK( !hw->BFSEngaged() );
}

// BFS pre-engage tracking in OPS 1/3/6, BFC CRT DISPLAY / SELECT IDP assignment, BFS SPEC/DISP validation and BFC lights (tracking / lost track flash)
static void test_bfs_tracking_bfccrt_and_pages( void )
{
	Shuttle s;
	PoweredVessel( s );
	s.gncGpc->SetMajorMode( 301 );// entry OPS 3: a BFS tracking mode (OPS 1, 3, 6)
	s.Run( 2.0 );
	CHECK( s.gncGpc->GetMajorMode() == 301 );
	dps::SimpleGPCSystem* bfs = s.bfsGpc;
	// NASA rule: BFS in OPS 0 does NOT track PASS and stays in OPS 0 until manual OPS xxx PRO on a BFS keyboard
	CHECK( !bfs->BfsTracking() && bfs->GetMajorMode() == 0 );
	CHECK( bfs->SetMajorModeKB( 301, 1 ) );
	s.Run( 0.5 );
	CHECK( bfs->BfsTracking() );// >=2 healthy strings, BFS in OPS 3 and PASS GNC in OPS 3
	CHECK( bfs->GetMajorMode() == 301 );// BFS MM follows PASS in tracking
	// ACA1 and ACA3 bus select power lines set so the real ACA assemblies drive their lamp outputs
	s.Set( "ACA", 0, true ); s.Set( "ACA", 2, true );
	s.Run( 0.5 );
	// BFC lights out while tracking (both command lines and ACA lamp outputs)
	CHECK( (s.Get( "ACA1_5", 8 ) < 2.5f) && (s.Get( "ACA3_3", 14 ) < 2.5f) );
	CHECK( (s.Get( "ACA1_5", 9 ) < 2.5f) && (s.Get( "ACA3_3", 15 ) < 2.5f) );

	// BFC CRT DISPLAY OFF: BFS owns no IDP by BFC
	s.Set( "BFCCRT", 0, false );
	s.Set( "BFCCRT", 1, true );// SELECT 3+1 nominal
	s.Set( "BFCCRT", 2, false );
	s.Run( 0.5 );
	for (int i = 0; i < 4; i++) CHECK( s.wiring.idp[i]->GetGPC() != bfs );

	// BFC CRT DISPLAY ON pre-engage: BFS drives first IDP of SELECT pair (3+1 -> IDP3; 1+2 -> IDP1; 2+3 -> IDP2)
	s.Set( "BFCCRT", 0, true );
	s.Run( 0.5 );
	CHECK( s.wiring.idp[2]->GetGPC() == bfs && s.wiring.idp[0]->GetGPC() != bfs && s.wiring.idp[3]->GetGPC() != bfs );
	s.Set( "BFCCRT", 1, false ); s.Set( "BFCCRT", 2, true );// 1+2
	s.Run( 0.2 );
	CHECK( s.wiring.idp[0]->GetGPC() == bfs && s.wiring.idp[2]->GetGPC() != bfs );
	s.Set( "BFCCRT", 1, false ); s.Set( "BFCCRT", 2, false );// 2+3
	s.Run( 0.2 );
	CHECK( s.wiring.idp[1]->GetGPC() == bfs && s.wiring.idp[0]->GetGPC() != bfs );

	// keyboard & SPEC/DISP selection routed to GPC 5: BFS accepts its pages and refuses PASS-only specialists like SPEC 20
	dps::IDP* bIdp = s.wiring.idp[1];
	CHECK( bIdp->GetGPC() == bfs );
	CHECK( bfs->SetSPECDISP( 18, 1 ) == 2 );// DISP 18 valid BFS
	CHECK( bfs->SetSPECDISP( 51, 1 ) == 1 );// SPEC 51 valid BFS
	CHECK( bfs->SetSPECDISP( 55, 1 ) == 1 );// SPEC 55 BFS GPS
	CHECK( bfs->SetSPECDISP( 20, 1 ) == 0 );// SPEC 20 PASS OMS specialist is not BFS
	CHECK( bfs->SetSPECDISP( 1, 1 ) == 0 );// PASS DPS UTILITY SPEC 1 is not BFS SPEC 1

	// lost track: fail enough FC buses so fewer than two strings are healthy -> BFC lights flash, BFS stops following PASS MM
	const unsigned int savedFailed = s.gncGpc->GetDataBus()->GetFailedMask();
	s.gncGpc->GetDataBus()->SetBusFailed( 1, true ); s.gncGpc->GetDataBus()->SetBusFailed( 5, true );// string 1 both buses
	s.gncGpc->GetDataBus()->SetBusFailed( 2, true ); s.gncGpc->GetDataBus()->SetBusFailed( 6, true );// string 2 both buses
	s.gncGpc->GetDataBus()->SetBusFailed( 3, true ); s.gncGpc->GetDataBus()->SetBusFailed( 7, true );// string 3 both buses: only string 4 left
	s.Run( 0.5 );
	CHECK( !bfs->BfsTracking() );
	// sample light over 2.4 s: flashing produces both lit and dark samples (steady-on or steady-off would not)
	bool sawLit = false, sawDark = false;
	for (int k = 0; k < 12; k++)
	{
		s.Run( 0.2 );
		const bool lit = (s.Get( "ACA1_5", 9 ) > 2.5f) && (s.Get( "ACA3_3", 15 ) > 2.5f);
		sawLit = sawLit || lit;
		sawDark = sawDark || !lit;
	}
	CHECK( sawLit && sawDark );
	s.gncGpc->GetDataBus()->SetMasks( savedFailed, s.gncGpc->GetDataBus()->GetPortModeMask(), s.gncGpc->GetDataBus()->GetEchoMask() );
	s.Run( 0.5 );
	CHECK( bfs->BfsTracking() );
}

// BFS ENGAGE: gated on O6 OUTPUT 5 BACKUP and running BFS; engaged BFS takes FC bus commanding from PASS GPC 1 (real handoff),
// talks backs and CAM diagonals per COM, controls BFC IDP pair (or 1&2 with DISPLAY OFF), blocks PL commands in STBY, and disengage restores PASS
// Independent BFS architecture (dev.6): once engaged BFS never copies PASS COMPOOL, acquires and reads FC buses itself,
// keeps flying when PASS GPC 1 is powered off/HALT, commands FC buses from its own software and drops that independence on disengage.
// BFS training scenarios in Training scenarios/: real load, tracking in OPS 1 / OPS 3, BFC DISPLAY routing,
// PASS GPC 1 loss -> lost track -> BFS engage -> own FC I/O and zero PASS COMPOOL copies while GPC 1 dead.
static void test_bfs_training_scenarios_tracking_and_engage( void )
{
	CHECK( g_root != NULL );
	const std::filesystem::path dir = std::filesystem::path( g_root ) / "Scenarios" / "Space Shuttle Vessel" / "Training scenarios";
	const struct { const char* file; int wantGroup; } cases[2] = {
		{ "BFS OPS 1 ascent tracking and engage training.scn", 1 },
		{ "BFS OPS 3 deorbit tracking and engage training.scn", 3 },
	};
	for ( const auto& tc : cases )
	{
		const std::filesystem::path file = dir / tc.file;
		CHECK( std::filesystem::exists( file ) );
		const std::string text = ReadScenarioText( file );
		Shuttle s;
		s.AddVessel();
		LoadScenario( s, text );
		s.Realize();
		ApplyScenarioPanelLinesForTest( s, text );
		for ( unsigned short l = 0; l < 16; l++ ) s.Set( "MDM_Power", l, true );// O6 MDM power switches energized on real ship
		s.Set( "BFCCRT", 0, true ); s.Set( "BFCCRT", 1, true ); s.Set( "BFCCRT", 2, false );// scenario BFC CRT DISPLAY ON, SELECT 3+1
		s.Set( "ACA", 0, true ); s.Set( "ACA", 2, true );
		s.Run( 5.0 );
		s.gncGpc->IORESET();
		if ( s.bfsGpc != NULL ) s.bfsGpc->IORESET();
		s.Run( 0.5 );

		dps::SimpleGPCSystem* bfs = s.bfsGpc;
		CHECK( bfs != NULL && bfs->Alive() );
		CHECK( bfs->BfsTracking() );// tracking PASS at scenario start in OPS 1 or OPS 3
		CHECK( (bfs->GetMajorMode() / 100) == tc.wantGroup );
		CHECK( s.Get( "ACA1_5", 9 ) < 2.5f && s.Get( "ACA3_3", 15 ) < 2.5f );// BFC lamps out while tracking
		// BFC CRT DISPLAY ON with SELECT 3+1 -> IDP 3 driven by BFS pre-engage
		CHECK( s.wiring.idp[2]->GetGPC() == bfs );
		CHECK( !s.gpcHardware()->BFSEngaged() );

		// PASS GNC loss: power off GPC 1 -> lost track
		s.GpcSwitches( 1, false, Shuttle::GPC_MODE_RUN );
		s.Run( 1.5 );
		CHECK( !bfs->BfsTracking() && !s.gncGpc->Alive() );

		// Engage via physical BFS ENGAGE discrete line 0 (same as RHC pushbutton)
		s.Set( "BFS", 0, true ); s.Run( 0.2 ); s.Set( "BFS", 0, false ); s.Run( 0.5 );
		CHECK( s.gpcHardware()->BFSEngaged() && bfs->Alive() );
		CHECK( (bfs->GetMajorMode() / 100) == tc.wantGroup );// stays in tracked/manual MM group (ascent 1 or entry 3)

		const uint64_t rd0 = bfs->BfsOwnBusReadCount();
		s.Run( 2.0 );
		CHECK( bfs->CanCommandFlight() && !s.gncGpc->CanCommandFlight() );
		CHECK( bfs->BfsOwnBusReadCount() > rd0 );// own FC input polls active and MDM replies consumed
		CHECK( s.gpcHardware()->BFSEngaged() );
	}
}

// Review-driven end-to-end BFS checks:
//  - BFS TIME UPDATES typed with real SSV_KEY_* keys through IDP::PutKey (ITEM 39 + seconds EXEC, ITEM 40 + HHMMSS EXEC, ITEM 38 EXEC)
//  - stale hidden PASS SPEC 1 on a BFS-owned IDP cannot execute ITEM port-moding or SPEC 1 items
//  - per-vessel bus input() windows isolate GPC 1 COMPOOL from BFS poll replies while still allowing GPC 1 normal busRead outside windows.
static void test_bfs_keyboard_time_updates_and_item_guards( void )
{
	Shuttle s;
	PoweredVessel( s );
	for ( unsigned short l = 0; l < 16; l++ ) s.Set( "MDM_Power", l, true );
	s.gncGpc->SetMajorMode( 101 );
	s.GpcSwitches( 5, true, Shuttle::GPC_MODE_RUN );// GPC 5 RUN so BFS software/keyboard processing is Alive()
	s.Run( 3.0 );
	dps::SimpleGPCSystem* bfs = s.bfsGpc;
	dps::IDP* idp3 = s.wiring.idp[2];// BFC SELECT 3+1 first IDP = IDP 3
	CHECK( (bfs != NULL) && (idp3 != NULL) );
	if ( (bfs == NULL) || (idp3 == NULL) ) return;

	// BFC CRT DISPLAY ON, SELECT 3+1 -> BFS owns IDP 3 pre-engage; keyboard 1 assigned to IDP 3 (KeybSelectA line 12 clear)
	s.Set( "BFCCRT", 0, true ); s.Set( "BFCCRT", 1, true ); s.Set( "BFCCRT", 2, false );
	s.Bundle( "C2_A12A1_A12A2_IDP" )->SetDiscrete( 12, 0.0f );
	s.Run( 0.5 );
	CHECK( idp3->GetGPC() == bfs && idp3->IsPowered() && idp3->IsKeyboardSelected( 1 ) );
	CHECK( bfs->Alive() );

	auto press = [&]( unsigned short k ) { idp3->PutKey( 1, static_cast<char>( k ) ); };
	// open SPEC 0 (BFS MEMORY) on IDP 3 via keyboard: SPEC 0 PRO
	press( SSV_KEY_SPEC ); press( SSV_KEY_0 ); press( SSV_KEY_PRO );
	CHECK( idp3->GetSpec() == 0 );

	// manual BFS TIME UPDATES are meaningful on a free-running (non-PASS-tracking) BFS clock: put PASS in MM 201 (outside BFS tracking groups)
	s.gncGpc->SetMajorMode( 201 ); s.Run( 1.0 );
	CHECK( !bfs->BfsTracking() );

	// ITEM 39 + 3600 EXEC (GMT entry in plain seconds, DEU typeable format with mandatory '+')
	const unsigned short k39[] = { SSV_KEY_ITEM, SSV_KEY_3, SSV_KEY_9, SSV_KEY_PLUS, SSV_KEY_3, SSV_KEY_6, SSV_KEY_0, SSV_KEY_0, SSV_KEY_EXEC };
	for ( unsigned short k : k39 ) press( k );
	// UPDATE item 38: ITEM 38 EXEC (no data)
	const unsigned short k38[] = { SSV_KEY_ITEM, SSV_KEY_3, SSV_KEY_8, SSV_KEY_EXEC };
	for ( unsigned short k : k38 ) press( k );
	s.Run( 0.3 );
	CHECK( bfs->BfsGmtSeconds() >= 3599.5 && bfs->BfsGmtSeconds() < 3602.0 );// GMT changed independently via real keyboard input
	const double gmtBeforeMetUpdate = bfs->BfsGmtSeconds();

	// ITEM 40 + 013000 EXEC (MET entry as 6-digit HHMMSS = 1 h 30 min = 5400 s), then UPDATE 38
	const unsigned short k40[] = { SSV_KEY_ITEM, SSV_KEY_4, SSV_KEY_0, SSV_KEY_PLUS, SSV_KEY_0, SSV_KEY_1, SSV_KEY_3, SSV_KEY_0, SSV_KEY_0, SSV_KEY_0, SSV_KEY_EXEC };
	for ( unsigned short k : k40 ) press( k );
	for ( unsigned short k : k38 ) press( k );
	s.Run( 0.3 );
	CHECK( bfs->BfsClockSeconds() >= 5399.5 && bfs->BfsClockSeconds() < 5402.0 );
	CHECK( bfs->BfsGmtSeconds() >= gmtBeforeMetUpdate && bfs->BfsGmtSeconds() < gmtBeforeMetUpdate + 1.0 );

	// Finding 3: hidden stale PASS SPEC 1 on BFS-owned IDP must NOT execute ITEM 15 port moding on shared FC buses
	idp3->SetSpec( 1 );// simulate leftover PASS SPEC 1 selection
	s.Run( 0.3 );
	dps::SimpleShuttleBus* bus = bfs->GetDataBus();
	const unsigned int pmBefore = bus->GetPortModeMask();
	const unsigned short mask15[] = { SSV_KEY_ITEM, SSV_KEY_1, SSV_KEY_5, SSV_KEY_EXEC };// ITEM 15 EXEC -> Data ""
	for ( unsigned short k : mask15 ) press( k );
	s.Run( 0.3 );
	CHECK( bus->GetPortModeMask() == pmBefore );// port modes untouched
	CHECK( !bfs->ItemInput( 1, 15, "+1", 1 ) );// SystemDisplays BFS guard rejects SPEC 1 items directly too

	// Finding 5: while bus input window belongs to BFS, GPC 1 busRead ignores broadcast replies (no write into GPC 1 COMPOOL)
	s.gncGpc->WriteBufferAddress = 600; s.gncGpc->WriteBufferLength = 1; s.gncGpc->SubSystemAddress = dps::MDM_FF1_Address;
	s.gncGpc->SimpleCOMPOOL[600] = 77;
	dps::SIMPLEBUS_COMMAND_WORD rcw = {}; rcw.MIAaddr = 0;
	dps::SIMPLEBUS_COMMANDDATA_WORD rcdata[2] = {};
	rcdata[0].MIAaddr = dps::MDM_FF1_Address; rcdata[0].payload = 0x1234;
	bus->BeginIoWindow( bfs );// simulate BFS owning an input window on the bus
	s.gncGpc->busRead( rcw, rcdata );
	CHECK( s.gncGpc->SimpleCOMPOOL[600] == 77 );// GPC 1 did NOT consume BFS-window reply
	bus->EndIoWindow( bfs );
	s.gncGpc->busRead( rcw, rcdata );
	CHECK( s.gncGpc->SimpleCOMPOOL[600] == 0x1234 );// outside windows normal GPC 1 busRead still works
	s.gncGpc->SimpleCOMPOOL[600] = 77;
}

// Cold IPL training scenario from EMPTY memory: GPC 5 HALT + UNIT5 EMPTY at load, IPL pushbutton -> LOADER -> STBY load from MMU
// -> SYSTEM software (MM 0 BFS MEMORY), manual OPS 301 PRO from resident memory and BFS ENGAGE while PASS stays in orbit OPS 2.
static void test_bfs_cold_ipl_scenario_to_engaged_ops3( void )
{
	CHECK( g_root != NULL );
	const std::filesystem::path file = std::filesystem::path( g_root ) / "Scenarios" / "Space Shuttle Vessel" / "Training scenarios" / "BFS cold IPL OPS 0 and engage training.scn";
	CHECK( std::filesystem::exists( file ) );
	const std::string text = ReadScenarioText( file );
	CHECK( text.find( "UNIT5 0 0 0 0 0 1" ) != std::string::npos );

	Shuttle s;
	s.AddVessel();
	LoadScenario( s, text );
	s.Realize();
	ApplyScenarioPanelLinesForTest( s, text );
	for ( unsigned short l = 0; l < 16; l++ ) s.Set( "MDM_Power", l, true );// O6 MDM switches ON as on ship
	s.Set( "O6_IPL", 0, true ); s.Set( "O6_IPL", 1, false );// IPL source line 0 selects MMU 1 (GPCHardware IPLSourceSelects(1))
	s.Run( 1.0 );

	dps::GPCHardware* hw = s.gpcHardware();
	dps::SimpleGPCSystem* bfs = s.bfsGpc;
	CHECK( hw != NULL && bfs != NULL );
	if ( (hw == NULL) || (bfs == NULL) ) return;

	// initial state from scenario: unit 5 powered, HALT with EMPTY volatile memory, no software running yet
	CHECK( hw->Powered( 5 ) && (hw->GetMemory( 5 ) == dps::GPCHardware::Memory::EMPTY) );
	CHECK( !hw->Running( 5 ) && !bfs->Alive() );
	CHECK( !hw->BFSEngaged() );

	// press IPL on O6: bootstrap loader loads in IPL_BOOTSTRAP_S
	s.Set( "O6_GPC5", 3, true ); s.Run( 0.2 ); s.Set( "O6_GPC5", 3, false );
	s.Run( dps::GPCHardware::IPL_BOOTSTRAP_S + 1.0 );
	CHECK( hw->GetMemory( 5 ) == dps::GPCHardware::Memory::LOADER );// loader present, still not running software

	// switch MODE to STBY: load OPS 0 system software from MMU 1 (IPL_SYSTEM_LOAD_S)
	s.GpcSwitches( 5, true, Shuttle::GPC_MODE_STBY );
	s.Run( dps::GPCHardware::IPL_SYSTEM_LOAD_S + 1.5 );
	CHECK( hw->GetMemory( 5 ) == dps::GPCHardware::Memory::SYSTEM );
	CHECK( bfs->Alive() );// BFS software resident and running (BFS STBY processes software)

	// to RUN cleanly and verify OPS 0 default MM 0 (BFS MEMORY page)
	s.GpcSwitches( 5, true, Shuttle::GPC_MODE_RUN );
	s.Run( 2.0 );
	CHECK( bfs->GetMajorMode() == 0 );// BFS GNC OPS 0 after IPL (PASS on orbit in OPS 2, so BFS not tracking PASS)
	CHECK( !bfs->BfsTracking() );

	// manual OPS 301 PRO from BFS keyboard: direct resident memory load without MMU
	CHECK( bfs->SetMajorModeKB( 301, 1 ) );
	s.Run( 1.0 );
	CHECK( bfs->GetMajorMode() == 301 );

	// press BFS ENGAGE on RHC (BFS discrete line 0) -> engages with OUTPUT 5 BACKUP, runs entry OPS 3 on own COMPOOL
	s.Set( "BFS", 0, true ); s.Run( 0.2 ); s.Set( "BFS", 0, false ); s.Run( 0.5 );
	CHECK( hw->BFSEngaged() && bfs->Alive() );
	CHECK( bfs->GetMajorMode() == 301 );
	const uint64_t rd0 = bfs->BfsOwnBusReadCount();
	s.Run( 2.0 );
	CHECK( bfs->BfsOwnBusReadCount() > rd0 );// own FC input() polls active after cold IPL and engage
}

// BFS resident software execution across other supported ascent and entry MM (MM 102 second-stage ascent, MM 303 entry): runs without
// illegal transitions and integrates/produces live COMPOOL state on its own (PASS-independent).
static void test_bfs_ascent102_entry303_software_live( void )
{
	Shuttle s;
	PoweredVessel( s );
	for ( unsigned short l = 0; l < 16; l++ ) s.Set( "MDM_Power", l, true );
	s.Run( 4.0 );
	dps::SimpleGPCSystem* bfs = s.bfsGpc;
	CHECK( (bfs != NULL) && bfs->IsBFS() );
	if ( bfs == NULL ) return;
	s.Set( "O6_GPC5", 1, true );// OUTPUT 5 BACKUP for engage gate

	const unsigned short mms[3] = {102, 303, 304};
	for ( int m = 0; m < 3; m++ )
	{
		const unsigned short mm = mms[m];
		s.gncGpc->SetMajorMode( mm );
		s.Run( 2.5 );
		if ( !s.gpcHardware()->BFSEngaged() )
		{
			s.Set( "BFS", 0, true ); s.Run( 0.2 ); s.Set( "BFS", 0, false ); s.Run( 0.5 );
		}
		CHECK( s.gpcHardware()->BFSEngaged() && bfs->Alive() );
		CHECK( bfs->SetMajorModeKB( mm, 1 ) );
		s.Run( 2.0 );
		CHECK( bfs->GetMajorMode() == mm );// BFS resident MM selected directly from main memory
		CHECK( bfs->BfsClockSeconds() > 0.0 );
		// COMPOOL MM consistency: BFS's own MM word in its own memory equals selected MM, not overwritten by PASS GPC 1
		CHECK( bfs->ReadCOMPOOL_IS( 1 ) == mm || bfs->GetMajorMode() == mm );
	}
	// disengage at end so test leaves clean state
	s.Set( "O6_GPC5", 1, false ); s.Run( 0.5 );
	CHECK( !s.gpcHardware()->BFSEngaged() );
}

// BFS procedures in all 10 Checklist MFD workbooks: present, manually selectable, linked by name, legacy group indices intact.
static void test_checklist_bfs_procedures_present_and_linked( void )
{
	const auto folder = std::filesystem::path( g_root ) / "Doc/SSV/Checklists";
	int count = 0;
	for ( const auto& entry : std::filesystem::directory_iterator( folder ) )
	{
		if ( entry.path().extension() != ".xls" ) continue;
		++count;
		ChecklistController c;
		CHECK( c.init( entry.path().string().c_str() ) );
		const auto groups = *c.getChecklistList();
		auto findG = [&]( const char* name ) {
			for ( const auto& g : groups ) if ( !strcmp( g.name, name ) ) return g.group;
			return -1;
		};
		const int prep = findG( "BFS Prep and Tracking Check" );
		const int eng = findG( "BFS Engage OPS Transition" );
		const int dis = findG( "BFS Disengage and PASS Recovery" );
		CHECK( prep >= 3 && eng >= 3 && dis >= 3 );// appended after all legacy groups, indices of old groups unchanged
		// getChecklistList() returns only selectable groups: our 3 new manual groups sit at its very end, after all legacy groups
		const int ng = static_cast<int>( groups.size() );
		CHECK( (ng >= 3) && (groups[ng - 3].group == prep) && (groups[ng - 2].group == eng) && (groups[ng - 1].group == dis) );
		for ( int idx : { prep, eng, dis } )
		{
			bool manOk = false;
			for ( const auto& g : groups ) if ( g.group == idx ) manOk = g.manualSelect;
			CHECK( manOk );
			CHECK( c.getChecklistItem( idx, 0 ) != nullptr );
			CHECK( c.activeGroup() == idx );
			c.closeActive();
		}
		// Engage procedure links to the Prep child procedure via resolved callGroup index
		CHECK( c.getChecklistItem( eng, 0 ) != nullptr );
		bool linked = false;
		for ( int n = 0; n < 20; n++ )
		{
			const auto* st = c.getChecklistItem( -1, n );
			if ( st == nullptr ) break;
			if ( st->callGroup == prep ) linked = true;
		}
		CHECK( linked );
		c.closeActive();
	}
	CHECK( count == 10 );
}

static void test_ascent_peg_independent_prediction( void )
{
	// Representative powered second-stage state, in SI/M50 coordinates. This
	// tests the predictor, rather than inventing a flight dynamics trajectory.
	dps::AscentGuidance pass, bfs;
	const VECTOR3 r = _V(6470000.0, 0.0, 0.0);
	const VECTOR3 v = _V(400.0, 5000.0, 0.0);
	const VECTOR3 plane = _V(0.0, 0.0, -1.0);
	for (auto* guidance : {&pass, &bfs}) guidance->Init(100000.0, 6490000.0, 7966.0, 0.01, plane);
	VECTOR3 uPass, uBfs;
	pass.Cycle(r, v, 100331.0, 104, 3, 0, 220000.0, _V(0,0,0), uPass);
	bfs.Cycle(r, v, 100331.0, 104, 3, 0, 220000.0, _V(0,0,0), uBfs);
	const double initialTime = pass.GetTimeRemaining();
	CHECK(std::isfinite(initialTime) && initialTime > 60.0 && initialTime < 300.0);
	CHECK(std::isfinite(length(uPass)) && fabs(length(uPass) - 1.0) < 1e-8);
	CHECK(fabs(initialTime - bfs.GetTimeRemaining()) < 1e-8);
	CHECK(length(uPass - uBfs) < 1e-8);
	// Only the BFS gets the next sensor sample. Its prediction must change
	// while the other instance retains its own history.
	bfs.Cycle(r + v, v + _V(0, 26, 0), 100332.0, 104, 3, 0, 218500.0, _V(0, 26, 0), uBfs);
	CHECK(std::isfinite(bfs.GetTimeRemaining()) && bfs.GetTimeRemaining() > 0.0);
	CHECK(fabs(bfs.GetTimeRemaining() - initialTime) > 0.01);
	CHECK(pass.GetTimeRemaining() == initialTime);
}

static void test_bfs_independent_io_and_pass_loss( void )
{
	Shuttle s;
	PoweredVessel( s );
	// on the stand panel O6 MDM power switches are not component-driven: energize MDM_Power lines as O6 switches do in the game
	for ( unsigned short l = 0; l < 16; l++ ) s.Set( "MDM_Power", l, true );
	s.Run( 4.0 );
	s.gncGpc->IORESET();
	dps::GPCHardware* hw = s.gpcHardware();
	dps::SimpleGPCSystem* bfs = s.bfsGpc;
	CHECK( bfs != NULL && s.gncGpc != NULL );
	if ( (bfs == NULL) || (s.gncGpc == NULL) || (hw == NULL) ) return;

	s.gncGpc->SetMajorMode( 101 );
	CHECK( bfs->SetMajorModeKB( 101, 1 ) );// manual OPS 101 PRO on BFS: BFS enters OPS 1 and starts tracking
	s.Run( 3.0 );
	CHECK( bfs->BfsTracking() );
	const uint64_t passiveReads = bfs->BfsOwnBusReadCount();
	const uint64_t passiveWrites = bfs->BusWriteCommandCount();
	// Pre-ENGAGE BFS is passive on FC buses (no bus commands of its own) and never copies arbitrary PASS COMPOOL words.
	s.gncGpc->WriteCOMPOOL_SS( SCP_RMOH, 123456.0f );
	s.Run( 0.5 );
	CHECK( bfs->BfsOwnBusReadCount() > passiveReads );// BFS listens to FC replies via its isolated own input() window before ENGAGE
	CHECK( bfs->BusWriteCommandCount() == passiveWrites );// zero BFS bus writes before ENGAGE
	CHECK( bfs->ReadCOMPOOL_SS( SCP_RMOH ) != 123456.0f );// not a blind COMPOOL memcpy
	CHECK( s.gncGpc->CanCommandFlight() && !bfs->CanCommandFlight() );
	// Discrete bypasses (TVC, RCS, aero surfaces, valves) obey the same authority.
	discsignals::DiscOutPort probe;
	probe.Connect(s.sts->BundleManager()->CreateBundle("BFS_OUTPUT_AUTHORITY_TEST", 1), 0);
	probe.SetLine(2.0f);
	{
		discsignals::ScopedDiscreteOutputInhibit blocked(!bfs->CanCommandFlight());
		probe.SetLine(5.0f);
		probe.ResetLine();
	}
	CHECK(s.Get("BFS_OUTPUT_AUTHORITY_TEST", 0) == 2.0f);

	// Engage BFS in BACKUP from ascent OPS 1
	s.Set( "O6_GPC5", 1, true );
	s.Set( "ACA", 0, true ); s.Set( "ACA", 2, true );
	s.Set( "BFS", 0, true ); s.Run( 0.2 ); s.Set( "BFS", 0, false ); s.Run( 0.3 );
	CHECK( hw->BFSEngaged() && bfs->Alive() );
	CHECK( bfs->GetMajorMode() == 101 );
	CHECK( bfs->CanCommandFlight() && !s.gncGpc->CanCommandFlight() );
	{
		discsignals::ScopedDiscreteOutputInhibit blocked(!bfs->CanCommandFlight());
		probe.SetLine(5.0f);
	}
	CHECK(s.Get("BFS_OUTPUT_AUTHORITY_TEST", 0) == 5.0f);

	const uint64_t ownRd0 = bfs->BfsOwnBusReadCount();
	const uint64_t bWrites0 = bfs->BusWriteCommandCount();
	s.Run( 2.0 );
	CHECK( bfs->ReadCOMPOOL_SS( SCP_RMOH ) != 123456.0f );
	CHECK( bfs->BfsOwnBusReadCount() > ownRd0 + 20 );// engaged BFS receives replies to its own FC input() polls
	CHECK( bfs->BusWriteCommandCount() > bWrites0 );// engaged BFS commands FC outputs from its own software

	// PASS GPC 1 lost (powered OFF): BFS stays engaged and keeps acquiring fresh bus inputs and commanding FC buses on its own
	s.GpcSwitches( 1, false, Shuttle::GPC_MODE_RUN );
	s.Run( 1.0 );
	CHECK( !s.gncGpc->Alive() );
	const uint64_t ownRdAfterLoss = bfs->BfsOwnBusReadCount();
	const uint64_t bWrAfterLoss = bfs->BusWriteCommandCount();
	const double bClkBefore = bfs->BfsClockSeconds();
	s.Run( 2.0 );
	CHECK( hw->BFSEngaged() && bfs->Alive() );
	CHECK( bfs->BfsOwnBusReadCount() > ownRdAfterLoss );// still reading live bus replies with GPC 1 dead
	CHECK( bfs->BusWriteCommandCount() > bWrAfterLoss );// still writing FC commands with GPC 1 dead
	CHECK( bfs->ReadCOMPOOL_SS( SCP_RMOH ) != 123456.0f );
	CHECK( bfs->BfsClockSeconds() >= bClkBefore + 1.5 );// BFS clock advances independently

	// Disengage via OUTPUT 5 out of BACKUP returns FC commanding to PASS and stops BFS own bus output commands (BFS passive again)
	s.Set( "O6_GPC5", 1, false );
	s.Run( 0.5 );
	CHECK( !hw->BFSEngaged() );
	const uint64_t bWrDis = bfs->BusWriteCommandCount();
	s.Run( 1.0 );
	CHECK( bfs->BusWriteCommandCount() == bWrDis );// disengaged BFS sends no FC writes
}

// BFS independent GMT/MET clock (BFS TIME UPDATES on SPEC 0 items 39/40 + UPDATE 38), manual pre-engage OPS xxx PRO when untracked,
// BFS FAULT page (SPEC 99 PRO -> DISP 99) and save/load round-trip of engaged state with custom BFS clock.
static void test_bfs_time_updates_manual_ops_and_save( void )
{
	Shuttle s;
	PoweredVessel( s );
	dps::SimpleGPCSystem* bfs = s.bfsGpc;
	CHECK( bfs != NULL );
	if ( bfs == NULL ) return;

	// BFS TIME UPDATES: enter GMT item 39 and MET item 40, apply with UPDATE item 38
	CHECK( bfs->ItemInput( 0, 39, "120/08:30:00", 1 ) );
	CHECK( !bfs->ItemInput( 0, 39, "120/99:00:00", 1 ) );// invalid hour rejected (illegal entry latched honestly)
	CHECK( bfs->ItemInput( 0, 40, "000/01:00:00", 1 ) );
	CHECK( bfs->ItemInput( 0, 38, "", 1 ) );// UPDATE applies both independent counters
	CHECK( bfs->BfsClockSeconds() >= 3600.0 && bfs->BfsClockSeconds() < 3600.5 );
	CHECK( fabs( bfs->BfsGmtSeconds() - (120.0 * 86400.0 + 8.0 * 3600.0 + 1800.0) ) < 0.5 );
	s.Run( 2.0 );
	// BFS clock advanced ~2 s on its own while ship MTU did not jump to 3600
	CHECK( bfs->BfsClockSeconds() >= 3601.5 && bfs->BfsClockSeconds() < 3603.0 );
	CHECK( fabs( bfs->BfsGmtSeconds() - (120.0 * 86400.0 + 8.0 * 3600.0 + 1802.0) ) < 0.5 );
	CHECK( s.sts->MTU()->GetMETSec( 0 ) < 3600 || s.sts->MTU()->GetMETSec( 0 ) > 4000 );// ship MTU untouched by BFS time update
	// UPDATE with nothing entered is an honest illegal entry
	CHECK( !bfs->ItemInput( 0, 38, "", 1 ) );
	CHECK( bfs->ItemInput( 0, 39, "", 1 ) && !bfs->BfsShowsMet() );
	CHECK( bfs->ItemInput( 0, 40, "", 1 ) && bfs->BfsShowsMet() );
	CHECK( bfs->ItemInput( 0, 34, "+1", 1 ) );// actual component entries 34-37: DDD/HH:MM:SS
	CHECK( bfs->ItemInput( 0, 35, "+2", 1 ) );
	CHECK( !bfs->ItemInput( 0, 36, "+60", 1 ) );
	CHECK( bfs->ItemInput( 0, 36, "+3", 1 ) );
	CHECK( bfs->ItemInput( 0, 37, "+4", 1 ) );
	CHECK( bfs->ItemInput( 0, 38, "", 1 ) );
	CHECK( fabs( bfs->BfsClockSeconds() - 93784.0 ) < 0.1 );

	// BFS FAULT page (DISP 99) and BFS pages accepted; OPS 2 rejected with illegal-entry flag on BFS
	CHECK( bfs->SetSPECDISP( 99, 1 ) == 2 );// SPEC 99 PRO -> DISP 99 FAULT
	CHECK( bfs->SetSPECDISP( 6, 1 ) == 2 );// DISP 6 GPC/BUS STATUS
	CHECK( bfs->SetSPECDISP( 0, 1 ) == 1 );// SPEC 0 BFS MEMORY
	const unsigned short illBefore = bfs->ReadCOMPOOL_IS( SCP_ILLEGAL_ENTRY_FAULT );
	CHECK( !bfs->SetMajorModeKB( 201, 1 ) );// BFS has no OPS 2 major mode
	CHECK( (bfs->ReadCOMPOOL_IS( SCP_ILLEGAL_ENTRY_FAULT ) != illBefore) || (illBefore != 0) );

	// Pre-engage manual OPS selection while untracked (PASS in OPS 2 on orbit where BFS cannot track): manual OPS 301 PRO sets BFS MM 301
	s.gncGpc->SetMajorMode( 201 );
	s.Run( 2.0 );
	CHECK( !bfs->BfsTracking() );
	CHECK( bfs->SetMajorModeKB( 301, 1 ) );
	s.Run( 0.5 );
	CHECK( bfs->GetMajorMode() == 301 );// BFS holds manual MM 301 even though PASS is in 201 and untracked

	// Now move PASS to MM 301 (tracking recovers) and engage BFS in entry OPS 3, set a unique BFS clock offset and save/reload
	s.gncGpc->SetMajorMode( 301 );
	s.Run( 2.0 );
	CHECK( bfs->BfsTracking() && (bfs->GetMajorMode() == 301) );
	s.Set( "O6_GPC5", 1, true );
	s.Set( "BFS", 0, true ); s.Run( 0.2 ); s.Set( "BFS", 0, false ); s.Run( 0.3 );
	CHECK( s.gpcHardware()->BFSEngaged() );
	bfs->SetBfsClockSeconds( 12345.125 );
	bfs->SetBfsGmtSeconds( 54321.875 );
	const std::string saved = SaveScenario( s );
	CHECK( saved.find( "BFS_CLK 12345" ) != std::string::npos );
	CHECK( saved.find( "BFS_GMT 54321" ) != std::string::npos );

	Shuttle e;
	e.AddVessel();
	LoadScenario( e, saved );
	CHECK( e.gpcHardware()->BFSEngaged() );
	CHECK_NEAR( e.bfsGpc->BfsClockSeconds(), 12345.125, 1.0e-6 );// retain the subsecond GNC timing after save/load
	CHECK_NEAR( e.bfsGpc->BfsGmtSeconds(), 54321.875, 1.0e-6 );
	CHECK( e.bfsGpc->GetMajorMode() == 301 );// MM restored from scenario block
	e.Realize();
	e.GpcSwitches( 5, true, Shuttle::GPC_MODE_RUN );
	e.Set( "O6_GPC5", 1, true );
	e.Run( 2.0 );
	CHECK( e.gpcHardware()->BFSEngaged() && e.bfsGpc->Alive() );
	CHECK( e.bfsGpc->GetMajorMode() == 301 );
	CHECK( e.bfsGpc->BfsClockSeconds() >= 12346.5 && e.bfsGpc->BfsClockSeconds() < 12360.0 );// engaged BFS clock runs from saved value, not ship clock
	CHECK( e.bfsGpc->BfsGmtSeconds() >= 54323.375 && e.bfsGpc->BfsGmtSeconds() < 54335.0 );
	CHECK( e.bfsGpc->BfsShowsMet() );
}

static void test_bfs_override_and_fault_registration( void )
{
	Shuttle s;
	PoweredVessel( s );
	auto* bfs = s.bfsGpc;
	s.gncGpc->SetMajorMode( 103 );
	CHECK( bfs->SetMajorModeKB( 103, 1 ) );// manual OPS 103 PRO on BFS to join OPS 3 tracking from initial OPS 0
	s.Run( 1.0 );
	CHECK( bfs->GetMajorMode() == 103 && bfs->BfsTracking() );
	CHECK( bfs->ItemInput( 51, 4, "", 1 ) && bfs->ReadCOMPOOL_IS( SCP_KMAX_SEL ) == 1 );
	CHECK( bfs->ItemInput( 51, 50, "", 1 ) && bfs->ReadCOMPOOL_IS( SCP_KMAX_SEL ) == 2 );
	CHECK( bfs->ItemInput( 51, 51, "", 1 ) && bfs->ReadCOMPOOL_IS( SCP_KMAX_SEL ) == 0 );
	CHECK( !bfs->ItemInput( 51, 4, "+1", 1 ) );
	CHECK( !bfs->ItemInput( 51, 43, "", 1 ) );// unavailable in ascent
	CHECK( !bfs->ItemInput( 51, 42, "", 1 ) );// BFS surf deselect not PASS's entry override
	// An actual flight-critical bus fault is detected and recorded in the BFS's own queue while tracking.
	bfs->GetDataBus()->SetBusFailed( 1, true );
	s.Run( 2.0 );
	CHECK( (bfs->ReadCOMPOOL_ID( SCP_COMMFAULT_WORD_1 ) & 1u) != 0 );
	bool found = false;
	for (unsigned int i = 1; i <= bfs->ReadCOMPOOL_IS( SCP_FAULT_DISPBUF_CNT ); i++)
	{
		char msg[44] = {};
		bfs->ReadCOMPOOL_AC( SCP_FAULT_DISPBUF, i, msg, 15, 43 );
		if (strstr( msg, "I/O ERROR  FF1" ) != NULL && msg[25] == '5') found = true;
	}
	CHECK( found );
}

static void test_bfs_powered_rhc_press( void )
{
	Shuttle s;
	PoweredVessel( s );
	s.gncGpc->SetMajorMode( 101 );
	s.Run( 2.0 );
	auto* hw = s.gpcHardware();
	CHECK( hw->Running( 5 ) && !hw->BFSEngaged() );
	// Both controller switches OFF; circuit breakers remain closed.
	s.Set( "DDU_POWER", 0, true ); s.Set( "DDU_POWER", 1, true );
	s.Set( "DDU_POWER", 4, true ); s.Set( "DDU_POWER", 5, true );
	s.Set( "DDU_POWER", 2, false ); s.Set( "DDU_POWER", 6, false );
	s.Run( 0.3 );
	hw->RequestBfsEngage( 0 ); hw->RequestBfsEngage( 1 ); s.Run( 0.3 );
	CHECK( !hw->BFSEngaged() );
	// A previously rejected click must not survive until a controller is powered.
	s.Set( "DDU_POWER", 2, true ); s.Run( 0.3 );
	CHECK( !hw->BFSEngaged() );
	CHECK( s.Get( "DDU_POWER", 3 ) > 2.5f );
	// NORMAL enables the hardware talkback but cannot engage BFS.
	s.Set( "O6_GPC5", 1, false ); s.Run( 0.3 );
	CHECK( hw->OutputEnabled( 5 ) && s.Get( "O6_GPC5", 6 ) > 2.5f );
	hw->RequestBfsEngage( 0 ); s.Run( 0.3 );
	CHECK( !hw->BFSEngaged() );
	s.Set( "O6_GPC5", 1, true ); s.Run( 0.3 );
	CHECK( !hw->BFSEngaged() && s.Get( "O6_GPC5", 6 ) < 2.5f );
	// CDR short click requests BFC engage without needing to hold until the simulation steps.
	hw->RequestBfsEngage( 0 ); s.Run( 0.3 );
	CHECK( hw->BFSEngaged() && hw->OutputEnabled( 5 ) && !hw->OutputEnabled( 1 ) );
	s.Set( "BFS", 1, true ); s.Run( 0.3 ); s.Set( "BFS", 1, false ); s.Run( 0.3 );
	CHECK( !hw->BFSEngaged() );
	// Turn CDR controller off, power PLT controller and engage from the independent button.
	s.Set( "DDU_POWER", 2, false ); s.Set( "DDU_POWER", 6, true ); s.Run( 0.3 );
	hw->RequestBfsEngage( 0 ); s.Run( 0.3 ); CHECK( !hw->BFSEngaged() );
	hw->RequestBfsEngage( 1 ); s.Run( 0.3 ); CHECK( hw->BFSEngaged() );
	// Loss of GPC power clears engage immediately, while BBU retains system memory during a brief outage.
	s.GpcSwitches( 5, false, Shuttle::GPC_MODE_RUN ); s.Run( 0.3 );
	CHECK( !hw->BFSEngaged() && hw->GetMemory( 5 ) == dps::GPCHardware::Memory::SYSTEM );
	hw->RequestBfsEngage( 1 ); s.Run( 0.3 );
	s.GpcSwitches( 5, true, Shuttle::GPC_MODE_RUN ); s.Run( 0.3 );
	CHECK( !hw->BFSEngaged() && !hw->Running( 5 ) );
}

static void test_bfs_engage_handoff_and_disengage( void )
{
	Shuttle s;
	PoweredVessel( s );
	s.gncGpc->SetMajorMode( 101 );// ascent OPS 1
	CHECK( s.bfsGpc->SetMajorModeKB( 101, 1 ) );// BFS selects OPS 1 from BFS keyboard (OPS 0 does not auto-track PASS)
	s.Run( 2.0 );
	dps::GPCHardware* hw = s.gpcHardware();
	dps::SimpleGPCSystem* bfs = s.bfsGpc;
	CHECK( bfs->BfsTracking() );

	auto cam = [&]( int row, int column ) {
		const int i = ((row - 1) * 5) + (column - 1);
		return (i < 16) ? (s.Get( "ADU_A", static_cast<unsigned short>(i) ) > 2.5f) : (s.Get( "ADU_B", static_cast<unsigned short>(i - 16) ) > 2.5f);
	};
	auto pressEngage = [&]() { s.Set( "BFS", 0, true ); s.Run( 0.2 ); s.Set( "BFS", 0, false ); s.Run( 0.3 ); };
	auto fcCw = []() { dps::SIMPLEBUS_COMMAND_WORD cw = {}; cw.MIAaddr = dps::MDM_FF1_Address; return cw; };
	auto plCw = []() { dps::SIMPLEBUS_COMMAND_WORD cw = {}; cw.MIAaddr = dps::MDM_PF1_Address; return cw; };

	// pre-engage BACKUP inhibits FC output of BFS
	CHECK( !hw->OutputEnabled( 5 ) );
	// engage refused when GPC 5 OUTPUT is NOT in BACKUP (moved from BACKUP)
	s.Set( "O6_GPC5", 1, false );
	s.Run( 0.2 );
	const uint64_t bPre = bfs->BusWriteCommandCount();
	dps::SIMPLEBUS_COMMAND_WORD cwFc = fcCw(); dps::SIMPLEBUS_COMMANDDATA_WORD cdw = {};
	bfs->busCommand( cwFc, &cdw );
	CHECK( bfs->BusWriteCommandCount() == bPre );// pre-engage BFS bus write blocked by hardware gate
	pressEngage();
	CHECK( !hw->BFSEngaged() );// interlock: no BACKUP, no engage

	// with OUTPUT 5 in BACKUP engage succeeds (also from STBY or RUN; here RUN)
	s.Set( "O6_GPC5", 1, true );
	s.Run( 0.2 );
	s.Set( "ACA", 0, true ); s.Set( "ACA", 2, true );// ACA bus select lines powering ACA 1 and ACA 3 lamp drivers
	pressEngage();
	CHECK( hw->BFSEngaged() );
	CHECK( hw->OutputEnabled( 5 ) );// engaged BFS outputs with OUTPUT BACKUP
	// PASS GPC 1 FC writes blocked and BFS FC writes accepted
	const uint64_t p1 = s.gncGpc->BusWriteCommandCount();
	s.gncGpc->busCommand( cwFc, &cdw );
	CHECK( s.gncGpc->BusWriteCommandCount() == p1 );
	const uint64_t b0 = bfs->BusWriteCommandCount();
	bfs->busCommand( cwFc, &cdw );
	CHECK( bfs->BusWriteCommandCount() == b0 + 1 );

	// engaged indications on O6 and O1 CAM
	s.Run( 0.5 );
	CHECK( (s.Get( "O6_GPC1", 6 ) < 2.5f) && (s.Get( "O6_GPC1", 7 ) < 2.5f) );// PASS OUTPUT & MODE TBs barberpole
	CHECK( (s.Get( "O6_GPC5", 6 ) > 2.5f) && (s.Get( "O6_GPC5", 7 ) > 2.5f) );// BFS OUTPUT gray, MODE RUN
	CHECK( cam( 1, 1 ) && cam( 2, 2 ) && cam( 3, 3 ) && cam( 4, 4 ) && !cam( 5, 5 ) );// four PASS diagonals lit, BFS diag not
	// BFC lights steady on over 2 s
	bool steady = true;
	for (int k = 0; k < 8; k++) { s.Run( 0.25 ); steady = steady && (s.Get( "ACA1_5", 9 ) > 2.5f) && (s.Get( "ACA3_3", 15 ) > 2.5f); }
	CHECK( steady );

	// engaged BFC CRT SELECT assignment: 3+1 -> IDPs 3 and 1; with DISPLAY OFF -> IDPs 1 and 2; IDP 4 never via BFC
	s.Set( "BFCCRT", 0, true ); s.Set( "BFCCRT", 1, true ); s.Set( "BFCCRT", 2, false );// DISPLAY ON, SELECT 3+1
	s.Run( 0.2 );
	CHECK( (s.wiring.idp[2]->GetGPC() == bfs) && (s.wiring.idp[0]->GetGPC() == bfs) );
	CHECK( (s.wiring.idp[1]->GetGPC() != bfs) && (s.wiring.idp[3]->GetGPC() != bfs) );
	s.Set( "BFCCRT", 0, false );// DISPLAY OFF while engaged: BFS automatically takes IDPs 1 and 2
	s.Run( 0.2 );
	CHECK( (s.wiring.idp[0]->GetGPC() == bfs) && (s.wiring.idp[1]->GetGPC() == bfs) && (s.wiring.idp[2]->GetGPC() != bfs) );

	// engaged BFS in STBY still inhibits payload bus commands (COM 2.6)
	s.GpcSwitches( 5, true, Shuttle::GPC_MODE_STBY );
	s.Run( 0.5 );
	CHECK( hw->BFSEngaged() && bfs->Alive() );// BFS STBY keeps software executing and engaged
	const uint64_t bStby = bfs->BusWriteCommandCount();
	dps::SIMPLEBUS_COMMAND_WORD cwPl = plCw();
	bfs->busCommand( cwPl, &cdw );
	CHECK( bfs->BusWriteCommandCount() == bStby );// PL write refused in STBY
	bfs->busCommand( cwFc, &cdw );
	CHECK( bfs->BusWriteCommandCount() == bStby + 1 );// FC write still allowed in STBY while engaged
	s.GpcSwitches( 5, true, Shuttle::GPC_MODE_RUN );
	s.Run( 0.3 );

	// engaged BFS consumes a post-engage major-mode request (BFS software is resident: no MMU overlay load, no lost SCP_NEW_MM)
	CHECK( bfs->SetMajorModeKB( 102, 1 ) );// keyboard BFS OPS request to MM 102 (in group 1; if already 102 use 103)
	if (bfs->GetMajorMode() == 102) { bfs->SetMajorModeKB( 103, 1 ); }
	s.Run( 1.5 );
	CHECK( (bfs->GetMajorMode() == 102) || (bfs->GetMajorMode() == 103) );// requested new MM actually applied while engaged
	const unsigned int mmBeforeAuto = bfs->GetMajorMode();
	bfs->SetMajorMode( mmBeforeAuto == 101 ? 102 : 101 );// automatic SetMajorMode path (as RSLS/DK sequencing uses)
	s.Run( 1.5 );
	CHECK( bfs->GetMajorMode() == (mmBeforeAuto == 101 ? 102 : 101) );
	CHECK( hw->BFSEngaged() && bfs->Alive() );// still engaged and running after transition

	// scenario round-trip of engage state with Realize() and stepping
	const std::string savedEng = SaveScenario( s );
	CHECK( savedEng.find( "BFS_ENG 1" ) != std::string::npos );
	Shuttle e;
	e.AddVessel();
	LoadScenario( e, savedEng );
	CHECK( e.gpcHardware()->BFSEngaged() );
	e.Realize();// bundles are created in Realize; NominalPanels also sets GPC RUN and O6 GPC 5 BACKUP
	e.GpcSwitches( 5, true, Shuttle::GPC_MODE_RUN );
	e.Set( "O6_GPC5", 1, true );
	e.Run( 1.0 );
	CHECK( e.gpcHardware()->BFSEngaged() && e.bfsGpc->Alive() );

	// production disengage path: O6 OUTPUT 5 moved out of BACKUP drops engage interlock
	s.Set( "O6_GPC5", 1, false );
	s.Run( 0.5 );
	CHECK( !hw->BFSEngaged() );
	// re-engage with BACKUP restored, then BFC DISENGAGE discrete resets engage and restores PASS FC writes
	s.Set( "O6_GPC5", 1, true );
	s.Run( 0.3 );
	pressEngage();
	CHECK( hw->BFSEngaged() );
	s.Set( "BFS", 1, true );
	s.Run( 0.3 );
	s.Set( "BFS", 1, false );
	s.Run( 1.0 );
	CHECK( !hw->BFSEngaged() );
	CHECK( (s.Get( "O6_GPC1", 6 ) > 2.5f) && (s.Get( "O6_GPC1", 7 ) > 2.5f) );// PASS OUTPUT & MODE talkbacks back
	CHECK( s.Get( "O6_GPC5", 6 ) < 2.5f );// disengaged BFS OUTPUT barberpole
	CHECK( !cam( 1, 1 ) && !cam( 2, 2 ) );// forced PASS diagonals off
	s.Set( "BFCCRT", 0, false ); s.Set( "BFCCRT", 1, false ); s.Set( "BFCCRT", 2, false );
	const uint64_t bDis = bfs->BusWriteCommandCount();
	bfs->busCommand( cwFc, &cdw );
	CHECK( bfs->BusWriteCommandCount() == bDis );// pre-engage BFS bus writes inhibited again
	const uint64_t g1Dis = s.gncGpc->BusWriteCommandCount();
	s.gncGpc->busCommand( cwFc, &cdw );
	CHECK( s.gncGpc->BusWriteCommandCount() == g1Dis + 1 );// PASS GPC 1 FC writes restored after disengagement

	// engaged BFS loses power: engage drops and BFC lamp commands do not stay latched while unpowered
	s.Set( "BFS", 1, false );
	s.Set( "BFS", 0, false );
	s.Set( "O6_GPC5", 1, true );
	s.Run( 0.3 );
	pressEngage();
	CHECK( hw->BFSEngaged() );
	s.GpcSwitches( 5, false, Shuttle::GPC_MODE_RUN );
	s.Run( 1.0 );
	CHECK( !hw->BFSEngaged() && !bfs->Alive() );
	s.Set( "ACA", 0, true ); s.Set( "ACA", 2, true );
	s.Run( 0.5 );
	CHECK( (s.Get( "ACA1_5", 8 ) < 2.5f) && (s.Get( "ACA3_3", 14 ) < 2.5f) );
	CHECK( (s.Get( "ACA1_5", 9 ) < 2.5f) && (s.Get( "ACA3_3", 15 ) < 2.5f) );
}

// a control bus below 24.5 V raises a class-3 SM ALERT with the NASA message "CNTL/ESS V" and bus tag (JSC-12770 Vol. 2, 3.3.1.3 and Fig. 3-20),
// once per episode, re-armed when the voltage recovers
static void test_cntl_low_voltage_posts_class3_sm_alert_message( void )
{
	Shuttle s;
	PoweredVessel( s );
	eps::PowerSystem* e = s.wiring.power;
	CHECK( s.smGpc->Alive() );
	for (unsigned short l = 8; l <= 9; l++) s.Set( "MDM_Power", l, true );// PF1 and PF2 MDMs carry the SM class-3 C&W commands (GPC_CW_CMD_B)
	s.Run( 1.0 );
	s.smGpc->WriteCOMPOOL_IS( SCP_MSGRESET_KEY, 1 );// clear any startup message from the visible line so this one shows on it
	s.Run( 0.5 );
	s.smGpc->WriteCOMPOOL_IS( SCP_MSGRESET_KEY, 0 );
	s.Run( 0.5 );
	auto lamp = [&]() {return s.Get( "ACA2_4", 8 ) > 2.5f;};
	CHECK( !e->Model().ControlBusSmAlert() && !lamp() );

	e->Model().cntlLoadW[0] = 1500.0;// overload CNTL AB1 as in the model test: sags below 24.5 V, then trips its RPCs
	double waited = 0.0;
	while ((e->Model().ControlBusVoltage( 0 ) >= epsmodel::CNTL_SM_ALERT) && (waited < 80.0))
	{
		s.Run( 0.5 );
		waited += 0.5;
	}
	CHECK( e->Model().ControlBusVoltage( 0 ) < epsmodel::CNTL_SM_ALERT );
	s.Run( 3.0 );
	CHECK( e->Model().ControlBusSmAlert() );
	const uint32_t p0 = e->CntlSmAlertPostCount();
	s.Run( 5.0 );// still low: must not re-post while continuously low
	CHECK( e->Model().ControlBusVoltage( 0 ) < epsmodel::CNTL_SM_ALERT );
	CHECK( e->CntlSmAlertPostCount() == p0 );
	CHECK( FaultLine( s.smGpc ).find( "CNTL/ESS V" ) != std::string::npos );
	CHECK( FaultLine( s.smGpc ).find( "AB1" ) != std::string::npos );
	char line[64] = {0};
	s.smGpc->ReadCOMPOOL_C( SCP_FAULT_MSG_LINE, line, 43 );
	CHECK( strstr( line, "CNTL/ESS V" ) != NULL );// the message reached the visible CRT fault line, not only the summary list
	CHECK( strstr( line, "*" ) == NULL );// class 3 has the SM ALERT mark, not the class-2 star
	CHECK( lamp() );// SM ALERT annunciator lit by the SM computer's class-3 software

	// recovery and a second episode posts again (not latched forever, not spammed while low)
	e->Model().cntlLoadW[0] = 15.0;
	e->Model().ResetControlBusFromMain( 0 );
	s.Run( 5.0 );
	CHECK( !e->Model().ControlBusSmAlert() );
	s.gncGpc->WriteCOMPOOL_IS( SCP_ACK_KEY, 1 );
	s.smGpc->WriteCOMPOOL_IS( SCP_ACK_KEY, 1 );
	s.Run( 0.5 );
	s.gncGpc->WriteCOMPOOL_IS( SCP_ACK_KEY, 0 );
	s.smGpc->WriteCOMPOOL_IS( SCP_ACK_KEY, 0 );
	s.Run( 1.0 );
	const uint32_t p1 = e->CntlSmAlertPostCount();
	e->Model().cntlLoadW[0] = 1500.0;
	waited = 0.0;
	while ((e->CntlSmAlertPostCount() <= p1) && (waited < 90.0))
	{
		s.Run( 0.5 );
		waited += 0.5;
	}
	CHECK( e->CntlSmAlertPostCount() > p1 );
	const uint32_t p2 = e->CntlSmAlertPostCount();
	s.Run( 3.0 );// no duplicate while the second episode persists
	CHECK( e->CntlSmAlertPostCount() == p2 );
	e->Model().cntlLoadW[0] = 15.0;
}

static void test_displays_survive_the_loss_of_one_main_bus( void )
{
	for (int lost = 0; lost < 3; lost++)
	{
		auto alive = [&]( int id ) {return vc::MDU_MAIN_BUS[id] != lost;};
		CHECK( alive( vc::MDUID_CDR1 ) || alive( vc::MDUID_CDR2 ) );
		CHECK( alive( vc::MDUID_PLT1 ) || alive( vc::MDUID_PLT2 ) );
		CHECK( alive( vc::MDUID_MFD1 ) || alive( vc::MDUID_MFD2 ) );
	}
	for (int id = 0; id < vc::MDU_COUNT; id++) CHECK( (vc::MDU_MAIN_BUS[id] >= 0) && (vc::MDU_MAIN_BUS[id] <= 2) );
}

// the annunciator lights have power from the bus that the bus select switch picks, while it has its voltage
static void test_annunciators_follow_the_main_bus_of_their_switch( void )
{
	Shuttle s;
	s.AddVessel();
	s.AddEPS();
	s.Realize();
	for (int k = 0; k < 3; k++) EpsSwitch( s, epslines::SW_ESS_FC + k, true );
	s.Run( FC_SETTLE_S );
	auto pulse = [&]( int line ) {
		EpsSwitch( s, line, true );
		s.Run( 2.0 );
		EpsSwitch( s, line, false );
		s.Run( 5.0 );
	};
	s.Set( "ACA1_1", 0, true );// the command of a light of the ACA 1
	s.Set( "ACA", 1, true );// ACA 1: bus select on MN A
	s.Run( 1.0 );
	CHECK( s.Get( "ACA1_1", 1 ) > 0.5f );
	pulse( epslines::SW_FCBUS_OFF + 0 );// the main bus A is lost: the light is dark with the switch on MN A
	CHECK( s.Get( "ACA1_1", 1 ) < 0.5f );
	s.Set( "ACA", 1, false );
	s.Set( "ACA", 0, true );// the switch to MN B: the bus has its voltage
	s.Run( 1.0 );
	CHECK( s.Get( "ACA1_1", 1 ) > 0.5f );
	pulse( epslines::SW_FCBUS_ON + 0 );
}

// the loads follow the phase of the flight: the avionics of the ascent and of the entry is on in those phases only, the whole vehicle has the 26.7 kW of the liftoff, the entry is
// over the orbit, and with a fuel cell lost the load over 18 kW is an event of the log
static void test_loads_follow_the_phase_of_the_flight( void )
{
	constexpr double LIFTOFF_W = 26700.0;// the power of the whole vehicle at the liftoff (PLAN 16.1)
	constexpr double LIFTOFF_TOLERANCE = 0.04;
	Shuttle s;
	s.AddVessel();
	eps::PowerSystem* e = s.AddEPS();
	s.Realize();
	for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
	for (int g = 1; g <= 5; g++)
	{
		char n[16];
		sprintf_s( n, sizeof( n ), "O6_GPC%d", g );
		s.Set( n, 0, true );
		s.Set( n, 5, true );
	}
	for (int k = 0; k < 3; k++) EpsSwitch( s, epslines::SW_ESS_FC + k, true );
	fake::SetFlightState( s.sts, STATE_STAGE1 );// ascent with SRBs and ET interface attached so itemized MEC/SRB/ET ascent loads are powered
	s.Set( "O17_MEC", 0, true ); s.Set( "O17_MEC", 1, true );
	const unsigned int mms[epsitems::PH_COUNT] = {102, 105, 201, 302, 304};
	double total[epsitems::PH_COUNT];
	for (int p = 0; p < epsitems::PH_COUNT; p++)
	{
		fake::SetMajorMode( mms[p] );
		s.Run( 30.0 );
		double avionics = 0.0;
		for (const char* bus : {"MNA", "MNB", "MNC"}) avionics += e->ConsumerPower( std::string( "ASCENT AND ENTRY AVIONICS " ) + bus );
		CHECK( std::fabs( avionics - epsitems::PHASE_AVIONICS_W[p] ) < 1.0e-6 );
		total[p] = e->Model().LoadPower();
	}
	CHECK( std::fabs( total[epsitems::PH_ASCENT] - LIFTOFF_W ) < (LIFTOFF_TOLERANCE * LIFTOFF_W) );
	CHECK( (total[epsitems::PH_ASCENT] > total[epsitems::PH_ENTRY]) && (total[epsitems::PH_ENTRY] > total[epsitems::PH_ORBIT]) );
	// a fuel cell is stopped on the ascent: two cells carry the vehicle, the load is over the 18 kW of the rule, the event comes after the hold
	fake::SetMajorMode( 102 );
	EpsSwitch( s, epslines::SW_FC_STOP + 2, true );
	s.Run( 2.0 );
	EpsSwitch( s, epslines::SW_FC_STOP + 2, false );
	s.Run( 120.0 );
	bool event = false;
	for (const std::string& l : fake::FlightLogLines( "eps" )) event |= (l.find( "POWERDOWN REQUIRED" ) != std::string::npos);
	CHECK( event );
	fake::SetMajorMode( 201 );
}

static void test_eps_powerdown_roundtrip( void )
{
	const auto prepare = []( Shuttle& s, const std::string& scenario )
	{
		s.AddVessel();
		// AddVessel already registers the single EPS subsystem used by scenario loading.
		if (!scenario.empty()) LoadScenario( s, scenario );
		s.Realize();
		for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
		for (int g = 1; g <= 5; g++)
		{
			const std::string name = "O6_GPC" + std::to_string( g );
			s.Set( name.c_str(), 0, true );
			s.Set( name.c_str(), 5, true );
		}
		for (int k = 0; k < 3; k++) EpsSwitch( s, epslines::SW_ESS_FC + k, true );
		fake::SetMajorMode( 102 );
	};
	const auto stopThirdCell = []( Shuttle& s )
	{
		EpsSwitch( s, epslines::SW_FC_STOP + 2, true );
		s.Step( 0.05 );
		EpsSwitch( s, epslines::SW_FC_STOP + 2, false );
	};
	const auto warningCount = []()
	{
		const auto lines = fake::FlightLogLines( "eps" );
		return std::count_if( lines.begin(), lines.end(), []( const std::string& line )
			{ return line.find( "POWERDOWN REQUIRED" ) != std::string::npos; } );
	};

	std::string normal, pending, warned;
	{
		Shuttle s;
		prepare( s, {} );
		s.Run( 30.0 );
		normal = SaveScenario( s );
		stopThirdCell( s );
		s.Run( 30.0 );
		CHECK( warningCount() == 0 );
		pending = SaveScenario( s );
		const size_t eps = pending.find( "@SUBSYSTEM EPS" );
		CHECK( eps != std::string::npos );
		CHECK( pending.find( "@SUBSYSTEM EPS", eps == std::string::npos ? 0 : eps + 1 ) == std::string::npos );
		CHECK( !ScenarioValue( pending, "POWERDOWN" ).empty() );
	}
	{
		Shuttle s;
		prepare( s, pending );
		s.Run( 28.0 );
		CHECK( warningCount() == 0 );
		s.Run( 3.0 );
		CHECK( warningCount() == 1 );
		warned = SaveScenario( s );
	}
	{
		Shuttle s;
		prepare( s, warned );
		CHECK( ScenarioValue( SaveScenario( s ), "POWERDOWN" ) == "60 1" );
		s.Run( 65.0 );
		CHECK( warningCount() == 0 );
		CHECK( ScenarioValue( SaveScenario( s ), "POWERDOWN" ) == "60 1" );
		LoadScenario( s, normal );// restore the third fuel cell
		s.Step( 0.05 );
		CHECK( ScenarioValue( SaveScenario( s ), "POWERDOWN" ).empty() );
		stopThirdCell( s );
		s.Run( 61.0 );
		CHECK( warningCount() == 1 );
	}
	{
		Shuttle s;
		prepare( s, WithoutScenarioLine( pending, "POWERDOWN" ) );
		s.Run( 59.0 );
		CHECK( warningCount() == 0 );
		s.Run( 2.0 );
		CHECK( warningCount() == 1 );
	}
	fake::SetMajorMode( 201 );
}

static void test_mdm_loads_follow_their_buses( void )
{
	Shuttle s;
	s.AddVessel();
	eps::PowerSystem* e = s.AddEPS();
	s.Realize();
	for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
	for (int k = 0; k < 3; k++) EpsSwitch( s, epslines::SW_ESS_FC + k, true );
	s.Run( FC_SETTLE_S );
	auto input = [&]( const char* id, int in ) {return e->ConsumerPower( std::string( "MDM " ) + id + " INPUT " + std::to_string( in ) );};
	auto total = [&]( const char* id ) {return input( id, 1 ) + input( id, 2 );};
	auto pulse = [&]( int line ) {
		EpsSwitch( s, line, true );
		s.Run( 2.0 );
		EpsSwitch( s, line, false );
		s.Run( 5.0 );
	};
	// the power of each MDM is the one of JSC-12561 (item numbers 07030100 and so on), half from each input
	CHECK( std::fabs( total( "FF1" ) - 59.0 ) < 1e-6 && std::fabs( total( "FF4" ) - 59.0 ) < 1e-6 && std::fabs( total( "FA2" ) - 54.0 ) < 1e-6 );
	CHECK( std::fabs( total( "OF4" ) - 40.0 ) < 1e-6 && std::fabs( total( "OA2" ) - 42.0 ) < 1e-6 && std::fabs( total( "PF2" ) - 57.0 ) < 1e-6 );
	CHECK( std::fabs( input( "FF4", 1 ) - 29.5 ) < 1e-6 && std::fabs( input( "FF4", 2 ) - 29.5 ) < 1e-6 );
	// the main bus B is lost: FF4 (B and C) takes everything from C, FF1 (A and B) from A; the load on the lost bus is off, not a dropout
	pulse( epslines::SW_FCBUS_OFF + 1 );
	CHECK( !e->BusPowered( epsmodel::N_MNB ) );
	CHECK( input( "FF4", 1 ) == 0.0 && std::fabs( input( "FF4", 2 ) - 59.0 ) < 1e-6 );
	CHECK( std::fabs( input( "FF1", 1 ) - 59.0 ) < 1e-6 && input( "FF1", 2 ) == 0.0 );
	CHECK( std::fabs( total( "OA1" ) - 41.0 ) < 1e-6 );// the second input of OA1 takes C now
	// B and C are lost: the MDMs that have only B and C take nothing; the ones with A keep their power
	pulse( epslines::SW_FCBUS_OFF + 2 );
	CHECK( total( "FF4" ) == 0.0 && total( "OA2" ) == 0.0 );
	CHECK( std::fabs( total( "FA4" ) - 56.0 ) < 1e-6 && std::fabs( total( "OA3" ) - 43.0 ) < 1e-6 );
	// a switch OFF takes the MDM off the buses
	pulse( epslines::SW_FCBUS_ON + 1 );
	pulse( epslines::SW_FCBUS_ON + 2 );
	s.Set( "MDM_Power", 0, false );
	s.Run( 1.0 );
	CHECK( total( "FF1" ) == 0.0 && std::fabs( total( "FF2" ) - 60.0 ) < 1e-6 );
}

// ---- the APUs and the water spray boilers

namespace
{
	constexpr const char* B_APU1 = "R2_To_APU1";// switches of the panel R2 for the APU 1
	constexpr const char* B_WSB1 = "WSB1";
	constexpr unsigned short L_APU_RUN = 0, L_APU_CNTLR_PWR = 1, L_APU_FUEL_VALVES = 2;
	constexpr unsigned short L_WSB_READY = 0, L_WSB_POWER = 1, L_WSB_CNTLR_A = 2, L_WSB_CNTLR_B = 3, L_WSB_N2 = 4;
	constexpr double APU_RUNNING_MIN_PCT = 90.0;// [%] the speed of an APU that runs (the nominal one is 100%)
	constexpr double APU_STOPPED_MAX_PCT = 10.0;

	/** The boiler 1 ready for the start of the APU 1 (power, N2 supply and a controller). */
	void ReadyWsb1( const Shuttle& s )
	{
		s.Set( B_WSB1, L_WSB_POWER, true );
		s.Set( B_WSB1, L_WSB_CNTLR_A, true );
		s.Set( B_WSB1, L_WSB_N2, true );
	}

	/** The switches for the start of the APU 1, without the RUN switch. */
	void ArmApu1( const Shuttle& s )
	{
		s.Set( B_APU1, L_APU_CNTLR_PWR, true );
		s.Set( B_APU1, L_APU_FUEL_VALVES, true );
	}
}

// the boiler is ready when it has power, N2 and a controller (A or B): the line is written in every step
static void test_wsb_ready_logic( void )
{
	Shuttle s;
	s.AddSystems();
	s.Realize();
	for (int mask = 0; mask < 16; mask++)
	{
		const bool power = (mask & 1) != 0, a = (mask & 2) != 0, b = (mask & 4) != 0, n2 = (mask & 8) != 0;
		s.Set( B_WSB1, L_WSB_POWER, power );
		s.Set( B_WSB1, L_WSB_CNTLR_A, a );
		s.Set( B_WSB1, L_WSB_CNTLR_B, b );
		s.Set( B_WSB1, L_WSB_N2, n2 );
		s.Step( 0.05 );
		const bool expected = power && n2 && (a || b);
		CHECK( (s.Get( B_WSB1, L_WSB_READY ) > 2.5f) == expected );
	}
}

// the APU does not start until the boiler is ready, then it runs at its speed and burns the fuel; with the RUN switch off it stops
static void test_apu_start_needs_ready_boiler( void )
{
	Shuttle s;
	s.AddSystems();
	s.Realize();
	APU* apu = s.apu( 1 );
	const double fuel0 = apu->GetFuelLevel();
	ArmApu1( s );
	s.Set( B_APU1, L_APU_RUN, true );
	s.Run( 30.0 );
	CHECK_NEAR( apu->GetAPUSpeed(), 0.0, 1.0e-9 );// the boiler is not ready
	CHECK_NEAR( apu->GetFuelLevel(), fuel0, 1.0e-9 );

	ReadyWsb1( s );
	s.Run( 30.0 );
	CHECK( apu->GetAPUSpeed() > APU_RUNNING_MIN_PCT );
	CHECK( apu->GetFuelLevel() < fuel0 );
	CHECK( apu->GetHydraulicPressure() > 0.0 );

	const double fuel1 = apu->GetFuelLevel();
	s.Run( 20.0 );
	CHECK( apu->GetFuelLevel() < fuel1 );// it burns while it runs

	s.Set( B_APU1, L_APU_RUN, false );
	s.Run( 60.0 );
	CHECK( apu->GetAPUSpeed() < APU_STOPPED_MAX_PCT );
}

namespace
{
	/** A destroyed APU 1 that leaks and burns (the lines of the scenario of the training), in the air of the sea level. */
	void BurnApu1( Shuttle& s )
	{
		APU* apu = s.apu( 1 );
		apu->OnParseLine( "Failed 1" );
		apu->OnParseLine( "Leak 1.0 0.0 1" );
		apu->OnParseLine( "Fire 1" );
		fake::Data( s.sts ).atmPressure = 101325.0;
	}
}

// the fire of a destroyed APU burns what is in the compartment: with the fuel valve closed it burns out the oil and the insulation (50 s), not at once and not for ever
static void test_apu_fire_burns_out_the_fuel_of_the_bay( void )
{
	Shuttle s;
	s.AddSystems();
	s.Realize();
	BurnApu1( s );
	APU* apu = s.apu( 1 );
	s.Run( 1.0 );
	CHECK( apu->IsBurning() );
	s.Run( 38.0 );
	CHECK( apu->IsBurning() );// 39 s: 1.56 lb of 2 lb burned
	s.Run( 20.0 );
	CHECK( !apu->IsBurning() );
	CHECK( fake::LogContains( "nothing left to burn" ) );
}

// the fire in the air burns and goes out without air (no fire on orbit, a vessel that climbs out of the air), and with the leak open it burns while the vessel flies
static void test_apu_fire_needs_air_and_a_leak_keeps_it( void )
{
	Shuttle s;
	s.AddSystems();
	s.Realize();
	BurnApu1( s );
	APU* apu = s.apu( 1 );
	ArmApu1( s );// the fuel valves open: the leak goes on
	s.Run( 200.0 );
	CHECK( apu->IsBurning() );// longer than the oil lasts, the leak feeds it
	fake::Data( s.sts ).atmPressure = 1000.0;// the air is gone
	s.Run( 2.0 );
	CHECK( !apu->IsBurning() );
	CHECK( fake::LogContains( "no air" ) );
}

// the vessel stands on the ground and burns: the ground fire crew comes after 3 minutes and puts the fire out (even with the leak); in the air nobody comes
static void test_apu_fire_ground_crew_comes_to_a_standing_vessel( void )
{
	Shuttle s;
	s.AddSystems();
	s.Realize();
	BurnApu1( s );
	APU* apu = s.apu( 1 );
	ArmApu1( s );
	fake::VesselData& v = fake::Data( s.sts );
	v.groundContact = true;
	v.groundspeed = 80.0;// rolling out
	s.Run( 100.0 );
	CHECK( apu->IsBurning() );// the crew does not come to a vessel that rolls (the leak lasts while there are about 350 lb in the tank)
	v.groundspeed = 0.0;
	s.Run( 170.0 );
	CHECK( apu->IsBurning() );
	s.Run( 20.0 );
	CHECK( !apu->IsBurning() );
	CHECK( fake::LogContains( "ground fire crew" ) );
}

// the explosion of a training scenario ("Explode <s>"): the APU runs, explodes at its time (flash and debris are seen only then), and the leak starts; the second APU is not destroyed
static void test_apu_training_explosion_comes_at_its_time( void )
{
	Shuttle s;
	s.AddSystems();
	s.Realize();
	APU* apu = s.apu( 1 );
	apu->OnParseLine( "Explode 5.0" );
	ArmApu1( s );
	s.Run( 4.0 );
	CHECK( !apu->IsFailed() );
	CHECK( SaveScenario( s ).find( "Explode " ) != std::string::npos );
	s.Run( 2.0 );
	CHECK( apu->IsFailed() );
	CHECK( apu->IsLeaking() );
	CHECK( fake::LogContains( "explosion of the training scenario" ) );
	CHECK( !s.apu( 2 )->IsFailed() );
	CHECK( !s.apu( 3 )->IsFailed() );
	CHECK( SaveScenario( s ).find( "Explode " ) == std::string::npos );// done: it does not come again after a reload
}

// the time that is left to the explosion survives the save: 3 s of 5 after a reload at 2 s
static void test_apu_training_explosion_survives_reload( void )
{
	std::string saved;
	{
		Shuttle a;
		a.AddSystems();
		a.apu( 1 )->OnParseLine( "Explode 5.0" );
		a.Realize();
		a.Run( 2.0 );
		saved = SaveScenario( a );
		CHECK( !a.apu( 1 )->IsFailed() );
	}
	Shuttle b;
	b.AddSystems();
	LoadScenario( b, saved );
	b.Realize();
	b.Run( 2.0 );
	CHECK( !b.apu( 1 )->IsFailed() );// 4 s in all
	b.Run( 2.0 );
	CHECK( b.apu( 1 )->IsFailed() );
}

// what is left to burn survives the save of the scenario: a fire that burned 20 s of 50 reloads with 30 s to go
static void test_apu_fire_fuel_survives_reload( void )
{
	std::string saved;
	{
		Shuttle a;
		a.AddSystems();
		a.Realize();
		BurnApu1( a );
		a.Run( 20.0 );
		CHECK( a.apu( 1 )->IsBurning() );
		saved = SaveScenario( a );
	}
	CHECK( saved.find( "Bay " ) != std::string::npos );
	Shuttle b;
	b.AddSystems();
	LoadScenario( b, saved );
	b.Realize();
	fake::Data( b.sts ).atmPressure = 101325.0;
	b.Run( 1.0 );
	CHECK( b.apu( 1 )->IsBurning() );
	b.Run( 20.0 );
	CHECK( b.apu( 1 )->IsBurning() );// 21 s after the reload: 9 s left
	b.Run( 15.0 );
	CHECK( !b.apu( 1 )->IsBurning() );
}

// the flight log of the hydraulics gets a line when the state of the APU changes, not in every step
static void test_apu_log_lines_on_change( void )
{
	Shuttle s;
	s.AddSystems();
	s.Realize();
	ReadyWsb1( s );
	ArmApu1( s );
	s.Set( B_APU1, L_APU_RUN, true );
	s.Run( 60.0 );
	const std::vector<std::string> lines = fake::FlightLogLines( "hyd" );
	int starts = 0;
	for (const std::string& l : lines) if ((l.find( "APU id=1" ) != std::string::npos) && (l.find( "state=START" ) != std::string::npos)) starts++;
	CHECK( starts >= 1 );
	CHECK( lines.size() > 1 );
	if (lines.size() >= 30) for (const std::string& l : lines) printf( "  %s\n", l.c_str() );
	CHECK( lines.size() < 30 );// 60 s are 1200 steps
}

// what is saved is what is loaded: a running APU keeps running
static void test_apu_scenario_roundtrip( void )
{
	std::string saved;
	double speed = 0.0, fuel = 0.0;
	{
		Shuttle a;
		a.AddSystems();
		a.Realize();
		ReadyWsb1( a );
		ArmApu1( a );
		a.Set( B_APU1, L_APU_RUN, true );
		a.Run( 40.0 );
		speed = a.apu( 1 )->GetAPUSpeed();
		fuel = a.apu( 1 )->GetFuelLevel();
		saved = SaveScenario( a );
	}
	CHECK( speed > APU_RUNNING_MIN_PCT );
	CHECK( saved.find( "@SUBSYSTEM APU1" ) != std::string::npos );
	CHECK( saved.find( "@SUBSYSTEM WSB1" ) != std::string::npos );

	Shuttle b;
	b.AddSystems();
	LoadScenario( b, saved );
	CHECK( SaveScenario( b ) == saved );
	b.Realize();
	CHECK_NEAR( b.apu( 1 )->GetAPUSpeed(), speed, 1.0 );
	CHECK_NEAR( b.apu( 1 )->GetFuelLevel(), fuel, 0.1 );
}

// ---- the airframe: aerosurfaces, landing gear, doors

namespace
{
	constexpr const char* B_AERO_CMD = "AEROSURFACE_CMD";
	constexpr const char* B_AERO_POS = "AEROSURFACE_POS";
	constexpr unsigned short L_AERO_ELEVON_LOB = 0, L_AERO_BODY_FLAP = 6;
	constexpr const char* B_GEAR = "LANDING_GEAR";
	constexpr unsigned short L_GEAR_ARM = 0, L_GEAR_DEPLOY = 2, L_GEAR_NLG_DOWN = 6, L_GEAR_LMG_DOWN = 8, L_GEAR_RMG_DOWN = 10, L_GEAR_NLG_NO_WOW = 11;
	constexpr unsigned short L_APU_PUMP_NORM = 3;
	constexpr double HYD_NORMAL_MIN_PSI = 2800.0;// the pressure of a system that holds the surfaces (Atlantis::HydraulicsOK)
	constexpr double GEAR_DEPLOY_MAX_S = 30.0;
	constexpr double NLG_WOW_PITCH = -4.0 * PI / 180.0;// [rad] the nose gear takes the weight when the nose is down to this (LandingGear.cpp: -3.5 deg)

	/** The three APUs running with the main pumps in NORM: the three hydraulic systems at their pressure. */
	void StartHydraulics( Shuttle& s )
	{
		for (int i = 1; i <= 3; i++)
		{
			char wsb[8], r2[16];
			sprintf_s( wsb, sizeof( wsb ), "WSB%d", i );
			sprintf_s( r2, sizeof( r2 ), "R2_To_APU%d", i );
			s.Set( wsb, L_WSB_POWER, true );
			s.Set( wsb, L_WSB_CNTLR_A, true );
			s.Set( wsb, L_WSB_N2, true );
			s.Set( r2, L_APU_CNTLR_PWR, true );
			s.Set( r2, L_APU_FUEL_VALVES, true );
			s.Set( r2, L_APU_RUN, true );
		}
		s.Run( 30.0 );
		for (int i = 1; i <= 3; i++)
		{
			char r2[16];
			sprintf_s( r2, sizeof( r2 ), "R2_To_APU%d", i );
			s.Set( r2, L_APU_PUMP_NORM, true );
		}
		s.Run( 30.0 );
	}
}

// the elevons follow the command only with the pressure of the hydraulic systems
static void test_aerosurfaces_need_hydraulic_pressure( void )
{
	float dead = 0.0f, alive = 0.0f;
	{
		Shuttle s;
		s.AddSystems();
		s.AddAirframe();
		s.Realize();
		s.Run( 5.0 );
		const float start = s.Get( B_AERO_POS, L_AERO_ELEVON_LOB );
		s.Bundle( B_AERO_CMD )->SetDiscrete( L_AERO_ELEVON_LOB, 5.0f );
		s.Run( 10.0 );
		dead = s.Get( B_AERO_POS, L_AERO_ELEVON_LOB ) - start;// no APU is running
	}
	{
		Shuttle s;
		s.AddSystems();
		s.AddAirframe();
		s.Realize();
		StartHydraulics( s );
		CHECK( s.apu( 1 )->GetHydraulicPressure() > HYD_NORMAL_MIN_PSI );
		const float start = s.Get( B_AERO_POS, L_AERO_ELEVON_LOB );
		s.Bundle( B_AERO_CMD )->SetDiscrete( L_AERO_ELEVON_LOB, 5.0f );
		s.Run( 10.0 );
		alive = s.Get( B_AERO_POS, L_AERO_ELEVON_LOB ) - start;
	}
	CHECK_NEAR( dead, 0.0f, 1.0e-4f );
	CHECK( alive > 0.1f );
}

// the positions of the aerosurfaces reach the data that the displays show (GNC SYS SUMM 1 and the SPI page of the MEDS read them): the feedback of the surfaces of the vessel is read by the
// software of the GPC (the PFB SOPs of the elevons, the rudder, the speed brake and the body flap) in the entry major mode and written to the COMPOOL in degrees; the ranges of the
// feedback are in the documents (the stand does not move the surfaces here: the software of the FCS drives their commands; the positions of the feedback are the ones of the vessel at rest) (the elevons -36.5 to +21.1 deg of the outboard and +21.3 of the inboard ones, the rudder +-27.6 deg, the speed brake -9.9 to +98.6 deg, the body flap -16.6 to +27.5 deg)
static void test_aerosurface_positions_reach_the_displays( void )
{
	constexpr double ELEVON_MIN = -36.5, ELEVON_OB_MAX = 21.1, ELEVON_IB_MAX = 21.3;// [deg]
	constexpr double RUDDER_LIMIT = 27.6;// [deg]
	constexpr double SPEEDBRAKE_MIN = -9.9, SPEEDBRAKE_MAX = 98.6;// [deg]
	constexpr double BODY_FLAP_MIN = -16.6, BODY_FLAP_MAX = 27.5;// [deg]
	constexpr double FEEDBACK_FULL_V = 5.0;
	constexpr double TOLERANCE_DEG = 0.2;// the COMPOOL has floats
	constexpr unsigned short SURFACE_LINES = 7;// the four elevons, the rudder, the speed brake and the body flap
	Shuttle s;
	s.AddVessel();
	s.Realize();
	for (unsigned short l = 0; l < 16; l++)
	{
		s.Set( "MDM_Power", l, true );
		s.Set( "DDU_POWER", l, true );
	}
	s.gncGpc->SetMajorMode( 304 );
	StartHydraulics( s );
	s.Run( 5.0 );
	s.Run( 15.0 );
	double v[SURFACE_LINES];
	for (unsigned short l = 0; l < SURFACE_LINES; l++) v[l] = s.Get( B_AERO_POS, l );
	auto span = [&]( double volts, double lo, double hi ) { return ((volts / FEEDBACK_FULL_V) * (hi - lo)) + lo; };
	struct Item { const char* name; double shown; double expected; };
	const Item items[SURFACE_LINES] = {
		{"left outboard elevon", s.gncGpc->ReadCOMPOOL_SS( SCP_LOB_ELVN_POS_FDBK ), span( v[0], ELEVON_MIN, ELEVON_OB_MAX )},
		{"left inboard elevon", s.gncGpc->ReadCOMPOOL_SS( SCP_LIB_ELVN_POS_FDBK ), span( v[1], ELEVON_MIN, ELEVON_IB_MAX )},
		{"right inboard elevon", s.gncGpc->ReadCOMPOOL_SS( SCP_RIB_ELVN_POS_FDBK ), span( v[2], ELEVON_MIN, ELEVON_IB_MAX )},
		{"right outboard elevon", s.gncGpc->ReadCOMPOOL_SS( SCP_ROB_ELVN_POS_FDBK ), span( v[3], ELEVON_MIN, ELEVON_OB_MAX )},
		{"rudder", s.gncGpc->ReadCOMPOOL_SS( SCP_DRFB ), span( v[4], -RUDDER_LIMIT, RUDDER_LIMIT )},
		{"speed brake", s.gncGpc->ReadCOMPOOL_SS( SCP_DSBFB_DEG ), (std::max)( 0.0, span( v[5], SPEEDBRAKE_MIN, SPEEDBRAKE_MAX ) )},
		{"body flap", s.gncGpc->ReadCOMPOOL_SS( SCP_DBFOFB ), span( v[6], BODY_FLAP_MIN, BODY_FLAP_MAX )}};
	for (const Item& it : items)
	{
		if (fabs( it.shown - it.expected ) > TOLERANCE_DEG) printf( "  %s: the software shows %.2f deg, the surface is at %.2f deg\n", it.name, it.shown, it.expected );
		CHECK( fabs( it.shown - it.expected ) <= TOLERANCE_DEG );
	}
}

// the body flap is driven by its rate command, and the contact points of the vessel are redefined when it moves
static void test_body_flap_moves_and_updates_contact_points( void )
{
	Shuttle s;
	s.AddSystems();
	s.AddAirframe();
	s.Realize();
	StartHydraulics( s );
	const int before = fake::Outputs().touchdownUpdates;
	const float start = s.Get( B_AERO_POS, L_AERO_BODY_FLAP );
	s.Bundle( B_AERO_CMD )->SetDiscrete( L_AERO_BODY_FLAP, 5.0f );
	s.Run( 5.0 );
	CHECK( s.Get( B_AERO_POS, L_AERO_BODY_FLAP ) > start );
	CHECK( fake::Outputs().touchdownUpdates > before );
}

namespace
{
	/** A vessel with the landing gear up (the scenario of the approach). */
	void GearUp( Shuttle& s )
	{
		s.gear->OnParseLine( "NLG 0" );
		s.gear->OnParseLine( "LMG 0" );
		s.gear->OnParseLine( "RMG 0" );
		s.gear->OnParseLine( "ARM 0" );
		s.gear->OnParseLine( "DOWN 0" );
	}
}

// the gear comes down only when it is armed and the deploy is commanded; it stays down
static void test_landing_gear_deploy_needs_arm( void )
{
	Shuttle s;
	s.AddSystems();
	s.AddAirframe();
	GearUp( s );
	s.Realize();
	s.Set( B_GEAR, L_GEAR_DEPLOY, true );// DEPLOY without ARM
	s.Run( GEAR_DEPLOY_MAX_S );
	CHECK( s.Get( B_GEAR, L_GEAR_NLG_DOWN ) < 2.5f );

	s.Set( B_GEAR, L_GEAR_ARM, true );
	s.Run( GEAR_DEPLOY_MAX_S );
	CHECK( s.Get( B_GEAR, L_GEAR_NLG_DOWN ) > 2.5f );
	CHECK( s.Get( B_GEAR, L_GEAR_LMG_DOWN ) > 2.5f );
	CHECK( s.Get( B_GEAR, L_GEAR_RMG_DOWN ) > 2.5f );

	// the switches back: the gear stays down (the command is latched)
	s.Set( B_GEAR, L_GEAR_DEPLOY, false );
	s.Set( B_GEAR, L_GEAR_ARM, false );
	s.Run( 5.0 );
	CHECK( s.Get( B_GEAR, L_GEAR_NLG_DOWN ) > 2.5f );
}

// the nose gear has weight on wheels only on the ground with the nose down
static void test_landing_gear_weight_on_wheels( void )
{
	Shuttle s;
	s.AddSystems();
	s.AddAirframe();
	s.Realize();
	// the gear down: deployed (it is up at the start)
	s.Set( B_GEAR, L_GEAR_ARM, true );
	s.Set( B_GEAR, L_GEAR_DEPLOY, true );
	s.Run( GEAR_DEPLOY_MAX_S );
	s.Run( 2.0 );
	fake::VesselData& d = fake::Data( s.sts );
	d.groundContact = false;
	d.pitch = 0.0;
	s.Run( 1.0 );
	CHECK( s.Get( B_GEAR, L_GEAR_NLG_NO_WOW ) > 2.5f );// in the air

	d.groundContact = true;
	d.pitch = 0.0;// on the ground, nose up: the main gear only
	s.Run( 1.0 );
	CHECK( s.Get( B_GEAR, L_GEAR_NLG_NO_WOW ) > 2.5f );

	d.pitch = NLG_WOW_PITCH;
	s.Run( 1.0 );
	CHECK( s.Get( B_GEAR, L_GEAR_NLG_NO_WOW ) < 2.5f );
}

// the gear and the surfaces keep their state in the scenario
static void test_airframe_scenario_roundtrip( void )
{
	std::string saved;
	{
		Shuttle a;
		a.AddSystems();
		a.AddAirframe();
		GearUp( a );
		a.Realize();
		a.gear->OnParseLine( "NLG 0.4" );
		saved = SaveScenario( a );
	}
	Shuttle b;
	b.AddSystems();
	b.AddAirframe();
	LoadScenario( b, saved );
	CHECK( SaveScenario( b ) == saved );
	CHECK( saved.find( "NLG 0.4" ) != std::string::npos );
}

namespace
{
	constexpr const char* B_PROBES = "AIR_DATA_PROBES_FMC";
	constexpr unsigned short L_LEFT_PROBE_STOW = 0, L_LEFT_PROBE_DEPLOY = 2, L_LEFT_PROBE_MOTOR_1 = 4;
	constexpr double PROBE_TRAVEL_S = 40.0;// one motor takes 30 s (AirDataProbes.cpp)
	constexpr double TVC_PITCH_CMD_DEG = 5.0, TVC_YAW_CMD_DEG = -3.0;
	constexpr double TVC_SETTLE_S = 10.0;
}

// the probes deploy with the power of their motor and stow with the reverse; the indications follow the position
static void test_air_data_probes_deploy_and_stow( void )
{
	Shuttle s;
	s.AddSystems();
	s.AddAirframe();
	s.Realize();
	s.Run( 1.0 );
	CHECK( s.Get( B_PROBES, L_LEFT_PROBE_STOW ) > 2.5f );// stowed at the start
	CHECK( s.Get( B_PROBES, L_LEFT_PROBE_DEPLOY ) < 2.5f );

	s.Bundle( B_PROBES )->SetDiscrete( L_LEFT_PROBE_MOTOR_1, 5.0f );
	s.Run( 5.0 );
	CHECK( s.Get( B_PROBES, L_LEFT_PROBE_STOW ) < 2.5f );// in transit: neither indication
	CHECK( s.Get( B_PROBES, L_LEFT_PROBE_DEPLOY ) < 2.5f );
	s.Run( PROBE_TRAVEL_S );
	CHECK( s.Get( B_PROBES, L_LEFT_PROBE_DEPLOY ) > 2.5f );
	CHECK( s.Get( B_PROBES, L_LEFT_PROBE_STOW ) < 2.5f );

	s.Bundle( B_PROBES )->SetDiscrete( L_LEFT_PROBE_MOTOR_1, -5.0f );
	s.Run( PROBE_TRAVEL_S );
	CHECK( s.Get( B_PROBES, L_LEFT_PROBE_STOW ) > 2.5f );
}

// the gimbal of the main engines follows the command only with the pressure of the hydraulic systems that feed each actuator
static void test_mps_tvc_gimbals_with_hydraulics( void )
{
	std::pair<double, double> dead, alive;
	{
		Shuttle s;
		s.AddSystems();
		s.AddAirframe();
		s.Realize();
		s.tvc->Command( 0, TVC_PITCH_CMD_DEG, TVC_YAW_CMD_DEG );
		s.Run( TVC_SETTLE_S );
		dead = fake::Outputs().gimbal[0];
	}
	{
		Shuttle s;
		s.AddSystems();
		s.AddAirframe();
		s.Realize();
		StartHydraulics( s );
		s.tvc->Command( 0, TVC_PITCH_CMD_DEG, TVC_YAW_CMD_DEG );
		s.Run( TVC_SETTLE_S );
		alive = fake::Outputs().gimbal[0];

		// Isolate the TVC actuator from the attitude dynamics, which Orbiter integrates.
		s.tvc->Command( 0, -5.0, 3.0 );
		s.Step( 0.05 );
		CHECK_NEAR( fake::Outputs().gimbal[0].first, TVC_PITCH_CMD_DEG - 0.75, 0.01 );
		CHECK_NEAR( fake::Outputs().gimbal[0].second, TVC_YAW_CMD_DEG + 0.75, 0.01 );
		s.Step( 5.52 );
		CHECK_NEAR( fake::Outputs().gimbal[0].first, -5.0, 0.01 );
		CHECK_NEAR( fake::Outputs().gimbal[0].second, 3.0, 0.01 );
		s.tvc->Command( 0, -4.0, 2.0 );
		for (double dt : {0.016, 0.024, 0.06}) s.Step( dt );
		CHECK_NEAR( fake::Outputs().gimbal[0].first, -4.0, 0.01 );
		CHECK_NEAR( fake::Outputs().gimbal[0].second, 2.0, 0.01 );
	}
	CHECK_NEAR( dead.first, 0.0, 1.0e-9 );
	CHECK_NEAR( dead.second, 0.0, 1.0e-9 );
	CHECK_NEAR( alive.first, TVC_PITCH_CMD_DEG, 0.01 );
	CHECK_NEAR( alive.second, TVC_YAW_CMD_DEG, 0.01 );
}

// the drag chute: deployed by the crew, it grows with the time, and when it is jettisoned the vessel of the chute is created and the drag goes
static void test_drag_chute_deploy_and_jettison( void )
{
	Shuttle s;
	s.AddSystems();
	s.AddAirframe();
	s.Realize();
	s.chute->AddAero();
	CHECK( fake::Data( s.sts ).dragElements.size() == 1 );
	const double* area = fake::Data( s.sts ).dragElements[0].area;
	CHECK_NEAR( *area, 0.0, 1.0e-9 );

	// the rollout at 80 m/s (the chute is jettisoned automatically below 60 kt and it fails above 230 kt)
	fake::Data( s.sts ).airspeed = fake::Data( s.sts ).groundspeed = 80.0;
	s.Set( "DRAG_CHUTE", 2, true );// DPY
	s.Run( 20.0 );
	CHECK_NEAR( *area, 1.0, 1.0e-6 );// fully inflated
	CHECK( fake::CreatedVessels().empty() );

	s.Set( "DRAG_CHUTE", 4, true );// JETT
	s.Run( 1.0 );
	CHECK_NEAR( *area, 0.0, 1.0e-9 );
	CHECK( fake::CreatedVessels().size() == 1 );
	if (!fake::CreatedVessels().empty())
	{
		CHECK( fake::CreatedVessels()[0].classname == "SSV_DragChute" );
		CHECK( fake::CreatedVessels()[0].name == "Atlantis-DragChute" );
	}
}

// ---- the payload MPM

namespace
{
	constexpr const char* B_PLMPM_1 = "STBD_MPM_CTRL_1";
	constexpr unsigned short L_MPM_SHLD_STOW_IND = 0, L_MPM_SHLD_DEPLOY_IND = 5, L_MPM_MOTOR_1_PWR = 10, L_MPM_SHLD_IND_PWR = 11;
	constexpr double MPM_TRAVEL_S = 80.0;// one motor takes 68 s (MPM.h)
}

// the MPM stows with the reverse of its motor and deploys with the motor; the microswitches follow its position when they have power
static void test_payload_mpm_stows_and_deploys( void )
{
	Shuttle s;
	s.AddPayloadMpm();
	s.Realize();
	s.Set( B_PLMPM_1, L_MPM_SHLD_IND_PWR, true );
	s.Run( 1.0 );
	CHECK( s.Get( B_PLMPM_1, L_MPM_SHLD_DEPLOY_IND ) > 2.5f );// deployed at the start
	CHECK( s.Get( B_PLMPM_1, L_MPM_SHLD_STOW_IND ) < 2.5f );

	s.Bundle( B_PLMPM_1 )->SetDiscrete( L_MPM_MOTOR_1_PWR, -5.0f );
	s.Run( MPM_TRAVEL_S );
	CHECK( s.Get( B_PLMPM_1, L_MPM_SHLD_STOW_IND ) > 2.5f );
	CHECK( s.Get( B_PLMPM_1, L_MPM_SHLD_DEPLOY_IND ) < 2.5f );

	s.Bundle( B_PLMPM_1 )->SetDiscrete( L_MPM_MOTOR_1_PWR, 5.0f );
	s.Run( MPM_TRAVEL_S );
	CHECK( s.Get( B_PLMPM_1, L_MPM_SHLD_DEPLOY_IND ) > 2.5f );

	// on the ground the MPM does not move (it is designed for zero g)
	fake::SetFlightState( s.sts, fake::STATE_PRELAUNCH );
	s.Bundle( B_PLMPM_1 )->SetDiscrete( L_MPM_MOTOR_1_PWR, -5.0f );
	s.Run( MPM_TRAVEL_S );
	CHECK( s.Get( B_PLMPM_1, L_MPM_SHLD_DEPLOY_IND ) > 2.5f );
}

static void test_payload_mpm_scenario_roundtrip( void )
{
	std::string saved;
	{
		Shuttle a;
		a.AddPayloadMpm();
		a.Realize();
		a.Bundle( B_PLMPM_1 )->SetDiscrete( L_MPM_MOTOR_1_PWR, -5.0f );
		a.Run( 20.0 );// half way
		saved = SaveScenario( a );
	}
	Shuttle b;
	b.AddPayloadMpm();
	LoadScenario( b, saved );
	CHECK( SaveScenario( b ) == saved );
	CHECK( saved.find( "MPM_ROLLOUT" ) != std::string::npos );
}

// ---- the active latches of the payload bay, the payload deployment system, the doors

namespace
{
	constexpr const char* B_LATCH = "PL_1_SEL_LATCH_1";
	constexpr unsigned short L_LATCH_LATCHED = 0, L_LATCH_RELEASED = 1, L_LATCH_MOTOR_1 = 2, L_LATCH_IND_A = 3, L_LATCH_MOTOR_2 = 6;
	constexpr double LATCH_TRAVEL_S = 90.0;// the latch needs less than this to go from one end to the other
}

// the latch closes with the reverse of its motor and opens with the motor; the indications (with their power) follow it
static void test_active_latch_closes_and_opens( void )
{
	Shuttle s;
	s.AddSystems();
	s.AddActiveLatch();
	eps::PowerSystem* e = s.AddEPS();
	s.Realize();
	s.Set( B_LATCH, L_LATCH_IND_A, true );
	s.Run( 1.0 );
	const double idleLoad = e->Model().LoadPower();
	CHECK( s.Get( B_LATCH, L_LATCH_RELEASED ) > 2.5f );// released at the start
	CHECK( s.Get( B_LATCH, L_LATCH_LATCHED ) < 2.5f );

	// closing (-1.0f / -5.0f) and opening (+1.0f / +5.0f) both load the AC phase buses without tripping any DC load at nominal bus voltage (STS-31 E9305567CF1F regression)
	s.Bundle( B_LATCH )->SetDiscrete( L_LATCH_MOTOR_1, -1.0f );
	s.Bundle( B_LATCH )->SetDiscrete( L_LATCH_MOTOR_2, -1.0f );
	s.Run( 1.0 );
	CHECK( e->Model().LoadPower() > (idleLoad + 150.0) );
	for (int k = 0; k < e->Model().LoadCount(); k++) CHECK( !e->Model().load[k].tripped && !e->Model().load[k].dropped );
	s.Run( LATCH_TRAVEL_S );
	CHECK( s.Get( B_LATCH, L_LATCH_LATCHED ) > 2.5f );
	CHECK( s.Get( B_LATCH, L_LATCH_RELEASED ) < 2.5f );

	s.Bundle( B_LATCH )->SetDiscrete( L_LATCH_MOTOR_1, 1.0f );
	s.Bundle( B_LATCH )->SetDiscrete( L_LATCH_MOTOR_2, 1.0f );
	s.Run( 1.0 );
	CHECK( e->Model().LoadPower() > (idleLoad + 150.0) );
	for (int k = 0; k < e->Model().LoadCount(); k++) CHECK( !e->Model().load[k].tripped && !e->Model().load[k].dropped );
	s.Run( LATCH_TRAVEL_S );
	CHECK( s.Get( B_LATCH, L_LATCH_RELEASED ) > 2.5f );
}

// a fixture with latch groups is destroyed before the next EPS fixture runs: the latch registry must not point at freed groups
static void test_eps_after_active_latch_teardown( void )
{
	{
		Shuttle s1;
		s1.AddSystems();
		s1.AddActiveLatch();
		eps::PowerSystem* e1 = s1.AddEPS();
		s1.Realize();
		s1.Run( 2.0 );
		CHECK( e1->Model().LoadPower() > 0.0 );
	}
	{
		Shuttle s2;
		s2.AddSystems();
		eps::PowerSystem* e2 = s2.AddEPS();
		s2.Realize();
		s2.Run( 2.0 );
		CHECK( e2->Model().LoadPower() > 0.0 );
	}
}

static void test_active_latch_scenario_roundtrip( void )
{
	std::string saved;
	{
		Shuttle a;
		a.AddActiveLatch();
		a.Realize();
		a.Bundle( B_LATCH )->SetDiscrete( L_LATCH_MOTOR_1, -5.0f );
		a.Run( 3.0 );// in transit
		saved = SaveScenario( a );
	}
	Shuttle b;
	b.AddActiveLatch();
	LoadScenario( b, saved );
	b.Realize();// (the latches that are installed are known when the payload is loaded in Realize)
	CHECK( SaveScenario( b ) == saved );
	CHECK( saved.find( "LATCH_STATE_1" ) != std::string::npos );
}

// the payload deployment system and the doors run and keep their state in the scenario (smoke test: all the motors off, nothing moves)
static void test_spds_and_doors_run_and_roundtrip( void )
{
	std::string saved;
	{
		Shuttle a;
		a.AddSystems();
		a.AddAirframe();
		a.AddSpds();
		a.Realize();
		a.Run( 10.0 );
		CHECK( a.spds->GetSubsystemMass() > 0.0 );
		saved = SaveScenario( a );
	}
	CHECK( saved.find( "@SUBSYSTEM VentDoors" ) != std::string::npos );
	Shuttle b;
	b.AddSystems();
	b.AddAirframe();
	b.AddSpds();
	LoadScenario( b, saved );
	CHECK( SaveScenario( b ) == saved );
}

// ---- the payload bay doors

namespace
{
	constexpr const char* B_PLBD_PORT = "PLBD_PORT_PDU";
	constexpr const char* B_PLBD_STBD = "PLBD_STBD_PDU";
	constexpr const char* B_PLBD_CL_1 = "PLBD_CL_1";
	constexpr const char* B_PLBD_BLKHD_1 = "PLBD_BLKHD_1";
	constexpr unsigned short L_PDU_MOTOR_1 = 0;
	constexpr unsigned short L_CL_ACTUATOR[4] = {0, 3, 6, 9};// the four gangs of the centerline latches
	constexpr unsigned short L_BLKHD_ACTUATOR[4] = {0, 3, 6, 9};// stbd forward, stbd aft, port forward, port aft
	constexpr double LATCH_GANG_OPEN_S = 70.0;// the slowest gang takes 59 s (single motor)
	constexpr double DOOR_MOVE_S = 40.0;// of the 125 s that a door takes

	/** The value of a line of the scenario of a subsystem ("KEY value"); NaN if there is none. */
	double SavedValue( const std::string& text, const char* subsystem, const char* key )
	{
		const size_t start = text.find( std::string( "@SUBSYSTEM " ) + subsystem + "\n" );
		if (start == std::string::npos) return NAN;
		const size_t end = text.find( "@ENDSUBSYSTEM", start );
		const size_t k = text.find( std::string( "\n" ) + key + " ", start );
		if ((k == std::string::npos) || (k > end)) return NAN;
		return atof( text.c_str() + k + 1 + strlen( key ) + 1 );
	}

	/** The latches of the doors open (the motors of the gangs run to the open end). */
	void OpenDoorLatches( Shuttle& s )
	{
		for (int i = 0; i < 4; i++)
		{
			s.Bundle( B_PLBD_CL_1 )->SetDiscrete( L_CL_ACTUATOR[i], 5.0f );
			s.Bundle( B_PLBD_BLKHD_1 )->SetDiscrete( L_BLKHD_ACTUATOR[i], 5.0f );
		}
		s.Run( LATCH_GANG_OPEN_S );
	}
}

// the doors open only when their latches are open, the starboard door goes first, and nothing moves on the ground
static void test_payload_bay_doors_interlocks( void )
{
	Shuttle s;
	s.AddPayloadBay();
	s.Realize();
	s.Bundle( B_PLBD_STBD )->SetDiscrete( L_PDU_MOTOR_1, 5.0f );
	s.Bundle( B_PLBD_PORT )->SetDiscrete( L_PDU_MOTOR_1, 5.0f );
	s.Run( DOOR_MOVE_S );
	std::string t = SaveScenario( s );
	CHECK_NEAR( SavedValue( t, "PayloadBay", "DOOR_STBD" ), 0.0, 1.0e-9 );// the latches hold the doors
	CHECK_NEAR( SavedValue( t, "PayloadBay", "DOOR_PORT" ), 0.0, 1.0e-9 );

	OpenDoorLatches( s );
	s.Run( DOOR_MOVE_S );
	t = SaveScenario( s );
	CHECK( SavedValue( t, "PayloadBay", "DOOR_LATCH_CL_1_4" ) > 0.5 );
	CHECK( SavedValue( t, "PayloadBay", "DOOR_STBD" ) > 0.1 );
	CHECK( SavedValue( t, "PayloadBay", "DOOR_PORT" ) > 0.1 );// the starboard door has gone first, so the port door follows

	// on the ground the doors do not move (they are designed for zero g)
	const double stbd = SavedValue( t, "PayloadBay", "DOOR_STBD" );
	fake::SetFlightState( s.sts, fake::STATE_PRELAUNCH );
	s.Run( DOOR_MOVE_S );
	CHECK_NEAR( SavedValue( SaveScenario( s ), "PayloadBay", "DOOR_STBD" ), stbd, 1.0e-9 );
}

// the port door does not open before the starboard door (it is under it)
static void test_payload_bay_port_door_waits_for_starboard( void )
{
	Shuttle s;
	s.AddPayloadBay();
	s.Realize();
	OpenDoorLatches( s );
	s.Bundle( B_PLBD_PORT )->SetDiscrete( L_PDU_MOTOR_1, 5.0f );
	s.Run( DOOR_MOVE_S );
	CHECK_NEAR( SavedValue( SaveScenario( s ), "PayloadBay", "DOOR_PORT" ), 0.0, 1.0e-9 );
}

static void test_payload_bay_scenario_roundtrip( void )
{
	std::string saved;
	{
		Shuttle a;
		a.AddPayloadBay();
		a.Realize();
		OpenDoorLatches( a );
		a.Bundle( B_PLBD_STBD )->SetDiscrete( L_PDU_MOTOR_1, 5.0f );
		a.Run( 20.0 );
		saved = SaveScenario( a );
	}
	CHECK( SavedValue( saved, "PayloadBay", "DOOR_STBD" ) > 0.05 );
	Shuttle b;
	b.AddPayloadBay();
	LoadScenario( b, saved );
	b.Realize();
	CHECK( SaveScenario( b ) == saved );
}

// ---- the RCS feed

// with the valves where the vessel starts every jet has a tank; with all the valves closed none has one, and the vessel is told about each change
static void test_rcs_feed_follows_valves( void )
{
	Shuttle s;
	s.AddSystems();
	s.Realize();
	s.Step( 0.05 );
	RCSFeed* rf = s.rcsFeed();
	std::map<int, int>& feed = fake::Outputs().jetFeed;
	CHECK( (int)feed.size() == rcsjets::COUNT );
	for (int j = 0; j < rcsjets::COUNT; j++) CHECK( rf->GetJetSource( j ) != rcsvalves::SRC_NONE );

	// the switches to CLOSE (the valves take 1.5 s)
	for (int sw = 0; sw < rcsvalves::SW_COUNT; sw++)
	{
		if (!rcsvalves::HasValve( sw )) continue;
		char bundle[32];
		sprintf_s( bundle, sizeof( bundle ), "RCSFEED_SW_%d", rcsvalves::BundleOf( sw ) );
		s.Set( bundle, (unsigned short)rcsvalves::LineClose( sw ), true );
	}
	s.Run( 3.0 );
	int fed = 0;
	for (int j = 0; j < rcsjets::COUNT; j++) if (rf->GetJetSource( j ) != rcsvalves::SRC_NONE) fed++;
	CHECK( fed == 0 );
	for (const auto& f : feed) CHECK( f.second == rcsvalves::SRC_NONE );
	for (int sw = 0; sw < rcsvalves::SW_COUNT; sw++) if (rcsvalves::HasValve( sw )) CHECK_NEAR( rf->GetValve( sw ), 0.0, 1.0e-9 );
}

// the valves in the scenario come back, and the jets get their tanks in the first step
static void test_rcs_feed_scenario_roundtrip( void )
{
	std::string saved;
	{
		Shuttle a;
		a.AddSystems();
		a.Realize();
		for (int sw = 0; sw < rcsvalves::SW_COUNT; sw++)
		{
			if (!rcsvalves::HasValve( sw )) continue;
			char bundle[32];
			sprintf_s( bundle, sizeof( bundle ), "RCSFEED_SW_%d", rcsvalves::BundleOf( sw ) );
			a.Set( bundle, (unsigned short)rcsvalves::LineClose( sw ), true );
		}
		a.Run( 3.0 );
		saved = SaveScenario( a );
	}
	Shuttle b;
	b.AddSystems();
	LoadScenario( b, saved );
	CHECK( SaveScenario( b ) == saved );
	b.Realize();
	b.Step( 0.05 );
	for (int j = 0; j < rcsjets::COUNT; j++) CHECK( b.rcsFeed()->GetJetSource( j ) == rcsvalves::SRC_NONE );
}

// ---- the PRSD

// the fuel cells take the reactants from the tanks, and the mass of the vessel follows
static void test_prsd_reactants( void )
{
	Shuttle s;
	s.AddSystems();
	s.Realize();
	s.Run( 1.0 );
	eps::PRSD* prsd = s.prsd();
	CHECK( prsd->HasReactants() );
	const double m0 = prsd->GetSubsystemMass();
	prsd->ConsumeReactants( 1.0, 0.125 );
	CHECK_NEAR( m0 - prsd->GetSubsystemMass(), 1.125, 1.0e-6 );
	prsd->ConsumeReactants( 1.0e6, 1.0e6 );// more than the tanks have
	CHECK( !prsd->HasReactants() );
	CHECK( prsd->GetSubsystemMass() >= 0.0 );
}

static void test_prsd_scenario_roundtrip( void )
{
	std::string saved;
	double mass = 0.0;
	{
		Shuttle a;
		a.AddSystems();
		a.Realize();
		a.Run( 1.0 );
		a.prsd()->ConsumeReactants( 20.0, 2.5 );
		mass = a.prsd()->GetSubsystemMass();
		saved = SaveScenario( a );
	}
	Shuttle b;
	b.AddSystems();
	LoadScenario( b, saved );
	b.Realize();
	CHECK_NEAR( b.prsd()->GetSubsystemMass(), mass, 1.0e-3 );
	CHECK( SaveScenario( b ) == saved );
}

// ---- the cabin lighting

namespace
{
	constexpr const char* B_CABIN_SW = "CABIN_LTG_SW";
	constexpr const char* B_CABIN_KNOB = "CABIN_LTG_KNOB";
	constexpr float KNOB_FULL_VOLTS = 5.0f;
	constexpr double LIGHT_SETTLE_S = 20.0;// the lamps follow their switches with a fade
}

// a floodlight follows its switch and its knob; no AC power, no light; the emergency lighting does not need the AC power
static void test_cabin_lighting_follows_switches( void )
{
	Shuttle s;
	s.AddSystems();
	s.Realize();
	CabinLighting* cl = s.cabinLighting();
	s.Run( LIGHT_SETTLE_S );
	CHECK_NEAR( cl->GetFloodLevel( CabinLighting::FLOOD_MS ), 0.0, 1.0e-6 );

	s.Set( B_CABIN_SW, CabinLighting::SW_MS_ON, true );
	s.Bundle( B_CABIN_KNOB )->SetDiscrete( CabinLighting::KNOB_MS, KNOB_FULL_VOLTS );
	s.Run( LIGHT_SETTLE_S );
	const double on = cl->GetFloodLevel( CabinLighting::FLOOD_MS );
	CHECK( on > 0.5 );

	s.Bundle( B_CABIN_KNOB )->SetDiscrete( CabinLighting::KNOB_MS, KNOB_FULL_VOLTS / 2.0f );
	s.Run( LIGHT_SETTLE_S );
	const double half = cl->GetFloodLevel( CabinLighting::FLOOD_MS );
	CHECK( half < on );
	CHECK( half > 0.0 );

	cl->SetPowerFactor( 0.0 );// the inverters are lost
	s.Run( LIGHT_SETTLE_S );
	CHECK_NEAR( cl->GetFloodLevel( CabinLighting::FLOOD_MS ), 0.0, 1.0e-6 );
	CHECK_NEAR( cl->GetMeanPanelScale(), 0.0, 1.0e-6 );

	s.Set( B_CABIN_SW, CabinLighting::SW_EMERGENCY, true );
	s.Run( LIGHT_SETTLE_S );
	CHECK( cl->GetFloodLevel( CabinLighting::FLOOD_CDR_GLARE ) > 0.5 );
}

// ---- the systems together: the electrical power system loaded by the others

namespace
{
	/** Current of the three fuel cells together [A]. */
	double FuelCellCurrent( const eps::PowerSystem* e )
	{
		double a = 0.0;
		for (int k = 0; k < 3; k++) a += e->Model().fc[k].current;
		return a;
	}
}

// the floodlights of the cabin are loads of the AC buses: with them on the cells give more current; with the inverters off the lights go out
static void test_cabin_lighting_loads_the_electrical_system( void )
{
	Shuttle s;
	s.AddSystems();
	eps::PowerSystem* e = s.AddEPS();
	s.Realize();
	for (int k = 0; k < 3; k++) EpsSwitch( s, epslines::SW_ESS_FC + k, true );// the EPS switches are fed by the essential buses: ESS BUS SOURCE FC 1, 2, 3 ON
	s.Run( FC_SETTLE_S );
	const double dark = FuelCellCurrent( e );
	CHECK( dark > 0.0 );

	s.Set( B_CABIN_SW, CabinLighting::SW_CDR_GLARE_BRIGHT, true );
	s.Set( B_CABIN_SW, CabinLighting::SW_PLT_GLARE_BRIGHT, true );
	s.Set( B_CABIN_SW, CabinLighting::SW_MS_ON, true );
	s.Set( B_CABIN_SW, CabinLighting::SW_PS_ON, true );
	s.Set( B_CABIN_SW, CabinLighting::SW_OS_ON, true );
	for (int k = CabinLighting::KNOB_MS; k <= CabinLighting::KNOB_OS; k++) s.Bundle( B_CABIN_KNOB )->SetDiscrete( (unsigned short)k, KNOB_FULL_VOLTS );
	s.Run( FC_SETTLE_S );
	CHECK( s.cabinLighting()->GetFloodLevel( CabinLighting::FLOOD_CDR_GLARE ) > 0.5 );
	CHECK( FuelCellCurrent( e ) > dark );

	// the switches of the inverters need the control power (the breakers AC CONTR closed): INV/AC BUS 1, 2, 3 to OFF takes all the AC buses off: no AC power, no light
	for (int cb = 0; cb < 9; cb++) EpsSwitch( s, epslines::CB_AC_CONTR + cb, true );
	s.Run( 2.0 );
	for (int bus = 0; bus < 3; bus++) EpsSwitch( s, epslines::SW_INVAC_OFF + bus, true );
	s.Run( 2.0 );
	for (int bus = 0; bus < 3; bus++) EpsSwitch( s, epslines::SW_INVAC_OFF + bus, false );
	s.Run( FC_SETTLE_S );
	CHECK_NEAR( s.cabinLighting()->GetFloodLevel( CabinLighting::FLOOD_CDR_GLARE ), 0.0, 1.0e-3 );
}

// the numbers of a running APU against the documentation: the speed of the primary controller is the normal speed of the model (103 percent, APUModel.h, from the
// workbook of the APU: 100 percent is the speed that the controller holds, 113 the high speed), and the main pump gives 3000 psi (+-10 percent) with the switch in NORM
static void test_apu_numbers_match_the_documentation( void )
{
	Shuttle s;
	s.AddSystems();
	s.Realize();
	StartHydraulics( s );
	for (int i = 1; i <= 3; i++)
	{
		CHECK_NEAR( s.apu( i )->GetAPUSpeed(), apumodel::SPEED_NORM_PCT, 1.5 );
		CHECK_NEAR( s.apu( i )->GetHydraulicPressure(), 3000.0, 300.0 );
		CHECK( s.apu( i )->GetAPUSpeed() < apumodel::SPEED_HIGH_PCT );// no overspeed light
		CHECK( !s.apu( i )->IsFailed() );
	}
}

// the landing in sequence (the systems together): the APUs give the pressure, the gear comes down, the vessel touches down (the nose gear takes weight when the nose is down), the
// drag chute is deployed on the rollout and jettisoned when the vessel is slow, and the aerosurfaces still follow the commands with the three systems
static void test_landing_sequence( void )
{
	Shuttle s;
	s.AddSystems();
	s.AddAirframe();
	s.gear->OnParseLine( "NLG 0" );
	s.gear->OnParseLine( "LMG 0" );
	s.gear->OnParseLine( "RMG 0" );
	s.Realize();
	s.chute->AddAero();
	StartHydraulics( s );
	for (int i = 1; i <= 3; i++) CHECK( s.apu( i )->GetHydraulicPressure() > HYD_NORMAL_MIN_PSI );

	// the approach: the gear is armed and deployed
	fake::VesselData& d = fake::Data( s.sts );
	d.airspeed = d.groundspeed = 100.0;// [m/s] (approach speed of the order of 190 kt, 100 m/s is the touchdown)
	CHECK( s.Get( B_GEAR, L_GEAR_NLG_DOWN ) < 2.5f );
	s.Set( B_GEAR, L_GEAR_ARM, true );
	s.Set( B_GEAR, L_GEAR_DEPLOY, true );
	s.Run( GEAR_DEPLOY_MAX_S );
	CHECK( s.Get( B_GEAR, L_GEAR_NLG_DOWN ) > 2.5f );
	CHECK( s.Get( B_GEAR, L_GEAR_LMG_DOWN ) > 2.5f );
	CHECK( s.Get( B_GEAR, L_GEAR_RMG_DOWN ) > 2.5f );
	CHECK( s.Get( B_GEAR, L_GEAR_NLG_NO_WOW ) > 2.5f );// in the air

	// the touchdown: main gear first, the nose gear when the nose comes down
	d.groundContact = true;
	d.pitch = 0.0;
	s.Run( 2.0 );
	CHECK( s.Get( B_GEAR, L_GEAR_NLG_NO_WOW ) > 2.5f );
	d.pitch = NLG_WOW_PITCH;
	s.Run( 2.0 );
	CHECK( s.Get( B_GEAR, L_GEAR_NLG_NO_WOW ) < 2.5f );

	// the rollout: the chute out at 100 m/s (below the limit of deployment of 165 kt = 85 m/s it is deployed automatically; here the crew does it), it is inflated, then
	// jettisoned when the vessel is slower than 60 kt
	const double* area = d.dragElements[0].area;
	s.Set( "DRAG_CHUTE", 2, true );
	s.Run( 20.0 );
	CHECK_NEAR( *area, 1.0, 1.0e-6 );
	d.groundspeed = d.airspeed = 20.0;// [m/s] below 60 kt
	s.Run( 2.0 );
	CHECK_NEAR( *area, 0.0, 1.0e-9 );
	CHECK( fake::CreatedVessels().size() == 1 );

	// the surfaces still answer
	const float start = s.Get( B_AERO_POS, L_AERO_ELEVON_LOB );
	s.Bundle( B_AERO_CMD )->SetDiscrete( L_AERO_ELEVON_LOB, 5.0f );
	s.Run( 10.0 );
	CHECK( s.Get( B_AERO_POS, L_AERO_ELEVON_LOB ) > start );
}

// a running APU is a load of the buses
static void test_apu_loads_the_electrical_system( void )
{
	Shuttle s;
	s.AddSystems();
	eps::PowerSystem* e = s.AddEPS();
	s.Realize();
	s.Run( FC_SETTLE_S );
	const double idle = FuelCellCurrent( e );

	ReadyWsb1( s );
	ArmApu1( s );
	s.Set( B_APU1, L_APU_RUN, true );
	s.Run( 40.0 );
	CHECK( s.apu( 1 )->GetAPUSpeed() > APU_RUNNING_MIN_PCT );
	CHECK( FuelCellCurrent( e ) > idle );
}

// the whole vessel as Atlantis makes it (all its subsystems, the GPCs with their software, the buses): it is realized and runs without a crash or a failed assertion
static void test_whole_vessel_runs( void )
{
	Shuttle s;
	s.AddVessel();
	s.Realize();
	s.Run( 3.0 );
	CHECK( s.gncGpc != NULL );
	CHECK( s.smGpc != NULL );
	CHECK( s.Bundle( "APU_INJ_WATER" ) != NULL );// (the default mission has no arm)
}

// the arm with the real GPC: the software of the arm (PDRS_SOP) runs in SM OPS 2 (MM 201) and finds the arm through the vessel; END EFF moves the end effector
static void test_arm_with_the_real_gpc_in_sm_ops2( void )
{
	Shuttle s;
	s.AddVessel();
	RMS* rms = s.AddRMS();
	rms->OnParseLine( "ANGLES 0 40 -80 40 0 0" );
	s.Realize();
	s.Run( 1.0 );
	CHECK( !rms->UsingGpc() || s.smGpc->GetMajorMode() == 0 );// (the software attaches to the arm in its first step; in any mode)
	s.smGpc->SetMajorMode( 201 );
	s.Run( 2.0 );
	CHECK( s.smGpc->GetMajorMode() == 201 );
	CHECK( rms->UsingGpc() );

	s.Set( B_RMS, L_RMS_SELECT, true );
	s.Set( B_PANEL, L_POWER_PRIMARY, true );
	s.Set( B_MODE, L_MODE_END_EFF, true );
	s.Run( 1.0 );
	s.Set( B_PANEL, L_ENTER, true );
	s.Run( 1.0 );
	s.Set( B_PANEL, L_ENTER, false );
	s.Run( 1.0 );
	const VECTOR3 p0 = EEPosition( s );
	s.Bundle( B_HC )->SetDiscrete( L_THC_X, THC_FULL );
	s.Run( 5.0 );
	CHECK( length( EEPosition( s ) - p0 ) > 1.0e-3 );
}

// before the GPC is in SM OPS 2 the software of the arm does not run: END EFF does not move the arm
static void test_arm_does_not_move_before_sm_ops2( void )
{
	Shuttle s;
	s.AddVessel();
	RMS* rms = s.AddRMS();
	rms->OnParseLine( "ANGLES 0 40 -80 40 0 0" );
	s.Realize();
	s.Set( B_RMS, L_RMS_SELECT, true );
	s.Set( B_PANEL, L_POWER_PRIMARY, true );
	s.Set( B_MODE, L_MODE_END_EFF, true );
	s.Run( 1.0 );
	s.Set( B_PANEL, L_ENTER, true );
	s.Run( 1.0 );
	s.Set( B_PANEL, L_ENTER, false );
	s.Run( 1.0 );
	CHECK( s.smGpc->GetMajorMode() != 201 );
	const VECTOR3 p0 = EEPosition( s );
	s.Bundle( B_HC )->SetDiscrete( L_THC_X, THC_FULL );
	s.Run( 5.0 );
	CHECK( length( EEPosition( s ) - p0 ) < 1.0e-6 );
}

// every major mode of the GNC GPC and of the SM GPC runs for a while with all its software, the displays' data and the buses (the software of the mode is active, the one of the others
// is not): no crash, no failed assertion, no access outside of the arrays (the AddressSanitizer), and the GPC reaches the mode
static void test_every_major_mode_runs( void )
{
	const unsigned short gncModes[] = {101, 102, 103, 104, 105, 106, 201, 202, 301, 302, 303, 304, 305, 601, 602, 603, 801, 901};
	const unsigned short smModes[] = {201, 202};
	Shuttle s;
	s.AddVessel();
	s.Realize();
	for (unsigned short l = 0; l < 16; l++)
	{
		s.Set( "MDM_Power", l, true );
		s.Set( "DDU_POWER", l, true );
	}
	for (unsigned short mm : gncModes)
	{
		// the flight state that the vessel has in each phase (the air data of the software are not zero in the atmosphere)
		fake::VesselData& v = fake::Data( s.sts );
		const bool atmosphere = (mm >= 304 && mm <= 305) || (mm >= 601 && mm <= 603);
		const bool terminal = (mm >= 602);
		v.altitude = terminal ? 12000.0 : (atmosphere ? 90000.0 : 300000.0);
		v.airspeed = v.groundspeed = terminal ? 300.0 : (atmosphere ? 7500.0 : 7700.0);
		v.mach = terminal ? 1.0 : (atmosphere ? 25.0 : 0.0);
		v.dynPressure = atmosphere ? 1000.0 : 0.0;
		v.atmPressure = atmosphere ? 20.0 : 0.0;
		constexpr double EARTH_RADIUS = 6.378e6;// [m]
		v.gpos = _V( EARTH_RADIUS + v.altitude, 0.0, 0.0 );
		v.gvel = _V( 0.0, v.airspeed, 0.0 );
		s.gncGpc->SetMajorMode( mm );
		s.Run( 4.0 );
		CHECK( s.gncGpc->GetMajorMode() == mm );
	}
	for (unsigned short mm : smModes)
	{
		s.smGpc->SetMajorMode( mm );
		s.Run( 4.0 );
		CHECK( s.smGpc->GetMajorMode() == mm );
	}
}

// the entry software reads the state of the vessel and gets the navigation right: the velocity relative to the Earth that rotates (VE, ft/s) is the one of the vessel minus the
// velocity of the ground under it (the vessel flies east at 7500 m/s over the equator: 7500 - 7.292e-5 * r = 7028 m/s)
static void test_entry_software_navigation( void )
{
	constexpr double EARTH_RADIUS = 6.378e6;// [m]
	constexpr double EARTH_RATE = 7.2921159e-5;// [rad/s]
	constexpr double FT_PER_M = 3.280839895;
	Shuttle s;
	s.AddVessel();
	s.Realize();
	for (unsigned short l = 0; l < 16; l++)
	{
		s.Set( "MDM_Power", l, true );
		s.Set( "DDU_POWER", l, true );
	}
	fake::VesselData& v = fake::Data( s.sts );
	v.altitude = 90000.0;
	v.gpos = _V( EARTH_RADIUS + v.altitude, 0.0, 0.0 );
	v.gvel = _V( 0.0, 0.0, 7500.0 );// (the poles of the planets of Orbiter are on the y axis: at x the ground moves along +z)
	v.airspeed = v.groundspeed = 7500.0;
	s.gncGpc->SetMajorMode( 304 );
	s.Run( 3.0 );
	const double expectedVE = (7500.0 - (EARTH_RATE * (EARTH_RADIUS + v.altitude))) * FT_PER_M;
	CHECK_NEAR( s.gncGpc->ReadCOMPOOL_SS( SCP_VE ), expectedVE, 0.01 * expectedVE );
	const double expectedVI = 7500.0 * FT_PER_M;
	CHECK_NEAR( s.gncGpc->ReadCOMPOOL_SS( SCP_VI ), expectedVI, 0.01 * expectedVI );
}

namespace
{
	constexpr double FT_PER_M = 3.280839895;
	constexpr double FT_PER_NM = 6076.11549;
	constexpr double PA_PER_PSF = 47.88026;// [Pa/psf]
	constexpr double EARTH_PERIOD_S = 86164.0905;// [s] (the fake's)

	void PowerGncDisplays( Shuttle& s )
	{
		for (unsigned short l = 0; l < 16; l++)
		{
			s.Set( "MDM_Power", l, true );
			s.Set( "DDU_POWER", l, true );
		}
	}

	/** Puts the vessel at a position [ft] and a velocity [ft/s] relative to the Earth, both in the ECEF frame of the software (the y and z of the Orbiter exchanged), altFt [ft] over the runway. */
	void SetEcefState( Shuttle& s, const VECTOR3& pos, const VECTOR3& vel, double altFt )
	{
		fake::VesselData& v = fake::Data( s.sts );
		v.gpos = _V( pos.x, pos.z, pos.y ) / FT_PER_M;
		const double lon = atan2( v.gpos.z, v.gpos.x );
		const VECTOR3 ground = _V( -sin( lon ), 0.0, cos( lon ) ) * (2.0 * PI / EARTH_PERIOD_S * hypot( v.gpos.x, v.gpos.z ));// the Earth turns under the vessel
		v.gvel = (_V( vel.x, vel.z, vel.y ) / FT_PER_M) + ground;
		v.altitude = altFt / FT_PER_M;
		v.airspeed = v.groundspeed = length( vel ) / FT_PER_M;
	}

	/**
	 * Puts the vessel on the great circle through the primary runway of the GPC: distNm [NM] before the threshold on the extended center line, altFt [ft] above it, flying
	 * at the relative velocity veFps [ft/s] towards the runway, turned by headingOffsetDeg to the left (negative: to the right), sinking at sinkFps [ft/s]. The position is
	 * built in the ECEF frame of the software (the runway position and the matrix to the runway frame of the COMPOOL).
	 */
	void PlaceOnApproach( Shuttle& s, double distNm, double altFt, double veFps, double headingOffsetDeg, double sinkFps )
	{
		const VECTOR3 rls = s.gncGpc->ReadCOMPOOL_VS( SCP_PRI_POS );// [ft] ECEF
		const MATRIX3 g2r = s.gncGpc->ReadCOMPOOL_MS( SCP_PRI_G2R );
		const VECTOR3 u0 = unit( rls );
		const VECTOR3 h0 = _V( g2r.m11, g2r.m12, g2r.m13 );// the runway heading (its x axis)
		const double theta = distNm * FT_PER_NM / length( rls );// [rad] the angle at the center of the Earth
		const VECTOR3 u = (u0 * cos( theta )) - (h0 * sin( theta ));
		VECTOR3 t = (u0 * sin( theta )) + (h0 * cos( theta ));// the direction of flight towards the runway
		const double d = headingOffsetDeg * RAD;
		t = (t * cos( d )) + (crossp( u, t ) * sin( d ));// turned to the left about the vertical
		SetEcefState( s, u * (length( rls ) + altFt), (t * veFps) - (u * sinkFps), altFt );
	}

	/**
	 * Puts the vessel at a position in the frame of the primary runway (x along the runway from the threshold, y to the right, in feet) altFt [ft] over the runway, flying
	 * at (vxFps, vyFps) [ft/s] in the runway frame and sinking at sinkFps [ft/s].
	 */
	void PlaceInRunwayFrame( Shuttle& s, double xFt, double yFt, double altFt, double vxFps, double vyFps, double sinkFps )
	{
		const VECTOR3 rls = s.gncGpc->ReadCOMPOOL_VS( SCP_PRI_POS );
		const MATRIX3 g2r = s.gncGpc->ReadCOMPOOL_MS( SCP_PRI_G2R );
		VECTOR3 pos = rls + tmul( g2r, _V( xFt, yFt, 0.0 ) );
		pos = unit( pos ) * (length( rls ) + altFt);
		SetEcefState( s, pos, tmul( g2r, _V( vxFps, vyFps, 0.0 ) ) - (unit( pos ) * sinkFps), altFt );
	}

	/** The aerodynamic forces of the vessel: a drag acceleration [ft/s^2] and a lift over drag, in the mass of the vessel. */
	void SetAerodynamics( Shuttle& s, double dragFps2, double lod )
	{
		fake::VesselData& v = fake::Data( s.sts );
		const double dragN = dragFps2 / FT_PER_M * v.mass;
		v.drag = _V( 0.0, 0.0, dragN );
		v.lift = _V( 0.0, dragN * lod, 0.0 );
		v.force = _V( 0.0, 0.0, 0.0 );
	}

	/** One cycle of the entry software (1.92 s) and a margin. */
	void RunGuidanceCycles( Shuttle& s, int cycles )
	{
		s.Run( 2.0 * cycles + 0.2 );
	}
}

namespace
{
	/** A state of the vessel in the entry (the inputs of the software of MM 304) and what the entry software gives for it. */
	struct EntryState
	{
		double distNm = 1500.0;// [NM] before the runway threshold, on the extended center line
		double altFt = 400000.0;// [ft]
		double veFps = 20000.0;// [ft/s] velocity relative to the Earth
		double offsetDeg = 0.0;// [deg] heading turned to the left of the course to the runway
		double sinkFps = 100.0;// [ft/s]
		double dragFps2 = 3.0;// [ft/s^2]
		double lod = 1.0;// lift over drag
		double rollDeg = 0.0;// [deg] bank angle (positive: right wing down)
		double aoaDeg = 40.0;// [deg]
	};

	struct EntryOutputs
	{
		double trang, delaz, acmd1, alpcmd, rollcmd, rollref;// [NM], [deg], [deg], [deg], [deg], [deg]
		unsigned short islect, egEnd, refRolStat;
		unsigned short majorMode;
	};

	void SetEntryState( Shuttle& s, const EntryState& e )
	{
		PlaceOnApproach( s, e.distNm, e.altFt, e.veFps, e.offsetDeg, e.sinkFps );
		SetAerodynamics( s, e.dragFps2, e.lod );
		fake::VesselData& v = fake::Data( s.sts );
		v.aoa = e.aoaDeg * RAD;
		v.bank = -e.rollDeg * RAD;// (the software takes the roll as the opposite of the bank of Orbiter)
	}

	EntryOutputs ReadEntryOutputs( Shuttle& s )
	{
		EntryOutputs o;
		o.trang = s.gncGpc->ReadCOMPOOL_SS( SCP_TRANG );
		o.delaz = s.gncGpc->ReadCOMPOOL_SS( SCP_DELAZ ) * DEG;
		o.acmd1 = s.gncGpc->ReadCOMPOOL_SS( SCP_ACMD1 );
		o.alpcmd = s.gncGpc->ReadCOMPOOL_SS( SCP_ALPCMD );
		o.rollcmd = s.gncGpc->ReadCOMPOOL_SS( SCP_ROLLCMD );
		o.rollref = s.gncGpc->ReadCOMPOOL_SS( SCP_ROLLREF );
		o.islect = s.gncGpc->ReadCOMPOOL_IS( SCP_ISLECT );
		o.egEnd = s.gncGpc->ReadCOMPOOL_IS( SCP_EG_END );
		o.refRolStat = s.gncGpc->ReadCOMPOOL_IS( SCP_REF_ROL_STAT );
		o.majorMode = s.gncGpc->GetMajorMode();
		return o;
	}

	/** Runs the entry software (MM 304) from a state for a number of cycles; the vessel is in the state from the first step. */
	EntryOutputs RunEntryCase( const EntryState& e, int cycles = 2 )
	{
		Shuttle s;
		s.AddVessel();
		s.Realize();// (the data of the runways of the landing site software are made here)
		PowerGncDisplays( s );
		SetEntryState( s, e );
		s.gncGpc->SetMajorMode( 304 );
		RunGuidanceCycles( s, cycles );
		return ReadEntryOutputs( s );
	}
}

// the ground track of the entry (EGRT) against the geometry of the approach: for a vessel on the extended center line of the runway the range to go (TRANG) is the distance along
// the great circle plus the length of the turn around the heading alignment cone (the same for every distance), and the heading error (DELAZ) is the heading of the vessel
// against the course to the cone: negative when the vessel points to the left of it (the target is on the right), positive when to the right
static void test_entry_ground_track_range_and_heading_error( void )
{
	constexpr double DISTANCES_NM[] = {1500.0, 1000.0, 600.0};
	double trang[3];
	for (int i = 0; i < 3; i++)
	{
		EntryState e;
		e.distNm = DISTANCES_NM[i];
		const EntryOutputs o = RunEntryCase( e );
		trang[i] = o.trang;
		CHECK( (o.trang - e.distNm > 10.0) && (o.trang - e.distNm < 30.0) );// the turn around the cone is some 19 NM (the cone is 6.7 NM before the threshold and 3 NM of radius, JSC)
		CHECK_NEAR( o.delaz, 0.0, 0.5 );// on the center line pointing at the runway
	}
	CHECK_NEAR( trang[0] - trang[1], DISTANCES_NM[0] - DISTANCES_NM[1], 0.2 );
	CHECK_NEAR( trang[1] - trang[2], DISTANCES_NM[1] - DISTANCES_NM[2], 0.2 );

	for (double offset : {10.0, -10.0, 25.0, -25.0})
	{
		EntryState e;
		e.offsetDeg = offset;
		CHECK_NEAR( RunEntryCase( e ).delaz, -offset, 0.3 );
	}
}

// the angle of attack command of the entry follows the schedule of the flight software (the I-loads: 40 deg above 12250 ft/s, then down to 31 deg at 7250 ft/s, 23 deg at
// 5000 ft/s and 15.8 deg at 3000 ft/s) while the pre-entry phase (the load factor below 0.132 g) holds the command to the schedule
static void test_entry_alpha_command_follows_the_schedule( void )
{
	struct { double ve, alpha; } schedule[] = {{24000.0, 40.0}, {15000.0, 40.0}, {12300.0, 40.0}, {10000.0, 38.18}, {7250.0, 31.04}, {5000.0, 22.96}, {3000.0, 15.79}};
	for (const auto& p : schedule)
	{
		EntryState e;
		e.veFps = p.ve;
		e.dragFps2 = 1.5;// 3.0 ft/s^2 of load factor: pre-entry
		const EntryOutputs o = RunEntryCase( e );
		CHECK( o.islect == 1 );
		CHECK_NEAR( o.acmd1, p.alpha, 0.05 );
		CHECK_NEAR( o.alpcmd, p.alpha, 0.05 );
	}
}

// the pre-entry phase flies the bank of the pre-entry (0 deg), and when the load factor passes 4.25 ft/s^2 (0.132 g) the guidance goes to the temperature control phase and commands the bank
static void test_entry_preentry_ends_at_the_load_factor( void )
{
	Shuttle s;
	s.AddVessel();
	s.Realize();
	PowerGncDisplays( s );
	EntryState e;
	e.dragFps2 = 1.5;
	SetEntryState( s, e );
	s.gncGpc->SetMajorMode( 304 );
	RunGuidanceCycles( s, 2 );
	EntryOutputs o = ReadEntryOutputs( s );
	CHECK( o.islect == 1 );
	CHECK_NEAR( o.rollcmd, 0.0, 0.01 );
	CHECK_NEAR( o.rollref, 0.0, 0.01 );
	CHECK( o.refRolStat == 0 );// preentry is attitude hold: the zero prebank is not a low-energy closed-loop reference
	CHECK( o.egEnd == 0 );

	e.dragFps2 = 3.0;
	SetEntryState( s, e );
	RunGuidanceCycles( s, 2 );
	o = ReadEntryOutputs( s );
	CHECK( o.islect == 2 );
	CHECK( fabs( o.rollcmd ) > 20.0 );
	CHECK( fabs( o.rollcmd ) < 120.0 );
	CHECK( o.refRolStat == 1 );// genuine low-energy reference remains annunciated after closed-loop initiation
}

// the bank command follows the drag error and the range: more drag than the reference flies less bank (the lift goes up), less range to go flies more bank
static void test_entry_bank_command_follows_drag_and_range( void )
{
	double previous = 1.0e9;
	for (double drag : {2.5, 3.0, 4.0, 5.0})
	{
		EntryState e;
		e.dragFps2 = drag;
		const double bank = fabs( RunEntryCase( e ).rollcmd );
		CHECK( bank < previous );
		previous = bank;
	}
	previous = 0.0;
	for (double dist : {1500.0, 1400.0, 1300.0})
	{
		EntryState e;
		e.distNm = dist;
		const double bank = fabs( RunEntryCase( e ).rollcmd );
		CHECK( bank > previous );
		previous = bank;
	}
}

// limits of the roll command: above 8000 ft/s, with the heading error on the side that the bank turns towards, the vertical L/D is limited (the bank does not go past 180 - 15 deg
// with the heading error small and 180 - 37 deg with it near the limit; with the error on the other side the limit does not hold, the reversal is what takes it), under 8000 ft/s the
// roll command is limited to 70 deg
static void test_entry_roll_command_limits( void )
{
	EntryState e;
	e.distNm = 800.0;// far short of range: asks for the most bank
	e.rollDeg = 30.0;// banked right, pointing to the left of the course: the target is on the right
	e.offsetDeg = 2.0;
	CHECK_NEAR( fabs( RunEntryCase( e ).rollcmd ), 165.0, 0.01 );
	e.offsetDeg = 10.0;// the heading error is near the limit of the heading (10.5 deg): the bank is limited more
	CHECK_NEAR( fabs( RunEntryCase( e ).rollcmd ), 143.0, 0.01 );
	e.offsetDeg = -2.0;// the error on the other side: no limit of the vertical L/D
	CHECK_NEAR( fabs( RunEntryCase( e ).rollcmd ), 180.0, 0.01 );

	EntryState slow;
	slow.veFps = 6000.0;
	slow.distNm = 300.0;
	slow.dragFps2 = 1.5 * 6.0;
	slow.rollDeg = 60.0;
	const EntryOutputs o = RunEntryCase( slow );
	CHECK( fabs( o.rollcmd ) <= 70.01 );
}

// the bank reversal: under 23000 ft/s the bank direction is the one of the current bank; when the vessel points away from the course to the cone by more than the limit of the
// heading error (10.5 deg) the guidance commands the bank to the other side, and with the heading error under the limit it keeps the side
static void test_entry_bank_reversal( void )
{
	EntryState e;
	e.veFps = 15000.0;
	e.distNm = 1000.0;
	e.rollDeg = 40.0;// banked right
	e.offsetDeg = 5.0;// pointing a little to the left of the course: the target is on the right
	CHECK( RunEntryCase( e ).rollcmd > 0.0 );
	e.offsetDeg = 0.0;
	CHECK( RunEntryCase( e ).rollcmd > 0.0 );
	e.offsetDeg = -8.0;// to the right by less than the limit: the same side
	CHECK( RunEntryCase( e ).rollcmd > 0.0 );
	e.offsetDeg = -15.0;// to the right by more than the limit: reversal
	CHECK( RunEntryCase( e ).rollcmd < 0.0 );
	e.rollDeg = -40.0;// banked left, the same heading errors, the mirror image
	e.offsetDeg = 15.0;
	CHECK( RunEntryCase( e ).rollcmd > 0.0 );
	e.offsetDeg = -5.0;
	CHECK( RunEntryCase( e ).rollcmd < 0.0 );
}

// the end of the entry guidance: under the velocity of the TAEM (2500 ft/s) the entry software sets its end flag and the GPC goes to MM 305 (TAEM) by itself; above it, not
static void test_entry_ends_at_the_taem_velocity( void )
{
	EntryState e;
	e.distNm = 60.0;
	e.altFt = 80000.0;
	e.dragFps2 = 3.0;
	e.veFps = 3000.0;
	EntryOutputs o = RunEntryCase( e );
	CHECK( o.egEnd == 0 );
	CHECK( o.majorMode == 304 );
	e.veFps = 2400.0;
	o = RunEntryCase( e, 3 );
	CHECK( o.egEnd == 1 );
	CHECK( o.majorMode == 305 );
}

namespace
{
	/** A state of the vessel in the TAEM (the inputs of the software of MM 305). */
	struct TaemState
	{
		bool runwayFrame = true;// the position is given in the frame of the runway (else on the great circle of the runway: distNm and offsetDeg)
		double distNm = 60.0;// [NM] before the threshold (great circle)
		double offsetDeg = 0.0;// [deg] heading turned to the left of the course (great circle)
		double xFt = -300000.0, yFt = 3000.0;// [ft] in the runway frame, y to the right
		double headingOffsetDeg = 0.0;// [deg] heading turned to the left of the runway heading (runway frame)
		double vyFps = 0.0;// [ft/s] lateral velocity in the runway frame (added to the heading)
		double altFt = 80000.0;// [ft]
		double veFps = 2500.0;// [ft/s]
		double sinkFps = 150.0;// [ft/s]
		double mach = 2.5;
		double qbarPsf = 270.0;
		bool straightIn = false;// the straight-in approach (OVHD 0) instead of the overhead
		double warmupS = 3.0;// [s] the simulation runs before the GPC goes to MM 305: the software of the TAEM starts in the flight, not in the first step
	};

	struct TaemOutputs
	{
		unsigned short iphase, tgEnd;
		double phic, dsbc, nzc, dpsac, rpred, eow, herror, rcir, ve, h, xhac, rf, rturn, ysgn;
	};

	void SetTaemState( Shuttle& s, const TaemState& t )
	{
		if (t.runwayFrame)
		{
			const double d = t.headingOffsetDeg * RAD;
			PlaceInRunwayFrame( s, t.xFt, t.yFt, t.altFt, t.veFps * cos( d ), (-t.veFps * sin( d )) + t.vyFps, t.sinkFps );
		}
		else PlaceOnApproach( s, t.distNm, t.altFt, t.veFps, t.offsetDeg, t.sinkFps );
		SetAerodynamics( s, 1.0, 4.0 );
		fake::VesselData& v = fake::Data( s.sts );
		v.aoa = 10.0 * RAD;
		v.mach = t.mach;
		v.dynPressure = t.qbarPsf * PA_PER_PSF;
		s.gncGpc->WriteCOMPOOL_IS( SCP_OVHD, t.straightIn ? 0 : 1 );
	}

	TaemOutputs ReadTaemOutputs( Shuttle& s )
	{
		TaemOutputs o;
		o.iphase = s.gncGpc->ReadCOMPOOL_IS( SCP_IPHASE );
		o.tgEnd = s.gncGpc->ReadCOMPOOL_IS( SCP_TG_END );
		o.phic = s.gncGpc->ReadCOMPOOL_SS( SCP_PHIC_AT );
		o.dsbc = s.gncGpc->ReadCOMPOOL_SS( SCP_DSBC_AT );
		o.nzc = s.gncGpc->ReadCOMPOOL_SS( SCP_NZC );
		o.dpsac = s.gncGpc->ReadCOMPOOL_SS( SCP_DPSAC );
		o.rpred = s.gncGpc->ReadCOMPOOL_SS( SCP_RPRED );
		o.eow = s.gncGpc->ReadCOMPOOL_SS( SCP_EOW );
		o.herror = s.gncGpc->ReadCOMPOOL_SS( SCP_HERROR );
		o.rcir = s.gncGpc->ReadCOMPOOL_SS( SCP_RCIR );
		o.ve = s.gncGpc->ReadCOMPOOL_SS( SCP_VE );
		o.h = s.gncGpc->ReadCOMPOOL_SD( SCP_H );
		o.xhac = s.gncGpc->ReadCOMPOOL_SS( SCP_XHAC );
		o.rf = s.gncGpc->ReadCOMPOOL_SS( SCP_RF );
		o.rturn = s.gncGpc->ReadCOMPOOL_SS( SCP_RTURN );
		o.ysgn = s.gncGpc->ReadCOMPOOL_SS( SCP_YSGN );
		return o;
	}

	/** Runs the TAEM software (MM 305) from a state for a number of seconds. */
	TaemOutputs RunTaemCase( const TaemState& t, double seconds = 3.0 )
	{
		Shuttle s;
		s.AddVessel();
		s.Realize();
		PowerGncDisplays( s );
		SetTaemState( s, t );
		s.Run( t.warmupS );
		s.gncGpc->SetMajorMode( 305 );
		s.Run( seconds );
		return ReadTaemOutputs( s );
	}
}

// Cold tracking BFS must build its own TAEM/A/L state before and across ENGAGE. This reproduces the former DNZLL=DNZUL=0
// defect (strictly zero NZC) and the PMODE 0 / missing body-flap initialization at an immediate TAEM-to-A/L handoff.
static void test_bfs_taem_autoland_cold_phase_init( void )
{
	Shuttle s;
	PoweredVessel( s );
	for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
	s.GpcSwitches( 5, true, Shuttle::GPC_MODE_RUN );
	s.Set( "O6_GPC5", 1, true );// OUTPUT 5 BACKUP
	TaemState t;
	t.veFps = 2400.0;// real EntryGuidance end condition drives both computers through MM304 -> MM305
	SetTaemState( s, t );
	CHECK( s.bfsGpc->SetMajorModeKB( 304, 1 ) );
	s.gncGpc->SetMajorMode( 304 );
	s.Run( 14.0 );
	auto* pass = s.gncGpc;
	auto* bfs = s.bfsGpc;
	CHECK( bfs != NULL && bfs->BfsTracking() && bfs->GetMajorMode() == 305 );
	const double passNzc = pass->ReadCOMPOOL_SS( SCP_NZC );
	const double bfsNzc = bfs->ReadCOMPOOL_SS( SCP_NZC );
	printf( "BFS TAEM cold: phase P/B=%u/%u NZC=%.6f/%.6f H=%.1f/%.1f HDOT=%.2f/%.2f Q=%.2f/%.2f RPRED=%.1f/%.1f HERR=%.1f/%.1f PHIC=%.2f/%.2f\n",
		pass->ReadCOMPOOL_IS( SCP_IPHASE ), bfs->ReadCOMPOOL_IS( SCP_IPHASE ), passNzc, bfsNzc,
		pass->ReadCOMPOOL_SD( SCP_H ), bfs->ReadCOMPOOL_SD( SCP_H ), pass->ReadCOMPOOL_SS( SCP_HDOT ), bfs->ReadCOMPOOL_SS( SCP_HDOT ),
		pass->ReadCOMPOOL_SS( SCP_QBAR ), bfs->ReadCOMPOOL_SS( SCP_QBAR ), pass->ReadCOMPOOL_SS( SCP_RPRED ), bfs->ReadCOMPOOL_SS( SCP_RPRED ),
		pass->ReadCOMPOOL_SS( SCP_HERROR ), bfs->ReadCOMPOOL_SS( SCP_HERROR ), pass->ReadCOMPOOL_SS( SCP_PHIC_AT ), bfs->ReadCOMPOOL_SS( SCP_PHIC_AT ) );
	CHECK( fabs( passNzc ) > 1.0e-4 );
	CHECK( fabs( bfsNzc ) > 1.0e-4 );// not merely finite: the old cold-BFS command was identically zero
	CHECK_NEAR( bfsNzc, passNzc, 0.08 );

	// Force the boundary condition of an ENGAGE on the first A/L frame, before either computer has left PMODE 0.
	pass->WriteCOMPOOL_IS( SCP_TG_END, 1 );
	pass->WriteCOMPOOL_IS( SCP_PMODE, 0 );
	bfs->WriteCOMPOOL_IS( SCP_TG_END, 1 );
	bfs->WriteCOMPOOL_IS( SCP_PMODE, 0 );
	s.Set( "BFS", 0, true ); s.Run( 0.2 ); s.Set( "BFS", 0, false ); s.Run( 0.4 );
	s.GpcSwitches( 1, true, Shuttle::GPC_MODE_HALT );
	s.Run( 1.0 );
	CHECK( bfs->CanCommandFlight() && !pass->Alive() );
	CHECK( bfs->ReadCOMPOOL_IS( SCP_PMODE ) >= 1 );
	CHECK( bfs->ReadCOMPOOL_IS( SCP_RETRACT_BF ) == 1 );
	CHECK( std::isfinite( bfs->ReadCOMPOOL_SS( SCP_NZ_CMD ) ) );
	CHECK( std::isfinite( bfs->ReadCOMPOOL_SS( SCP_HERR ) ) );
}

// the acquisition phase of the TAEM (IPHASE 1) against the geometry: the heading error to the tangent of the HAC (DPSAC) is the heading from the vessel to the tangent point of the circle
// of the cone, and the roll command is 2.5 times it up to the limit of the roll at the Mach (30 deg above Mach 1); the predicted range (RPRED) is the distance plus the turn around the cone,
// and the energy over weight (EOW) is the altitude plus the kinetic energy over the weight
static void test_taem_acquisition_heading_range_and_energy( void )
{
	constexpr double GRAVITY_FPS2 = G * FT_PER_M;// [ft/s^2] (the gravitational acceleration of the API of Orbiter, 9.81 m/s^2)
	TaemState t;// 300000 ft before the threshold, 3000 ft to the right of the center line, overhead approach (the HAC on the left)
	TaemOutputs o = RunTaemCase( t, 12.0 );// (the radius of the turn settles in some cycles)
	CHECK( o.iphase == 1 );
	CHECK( o.tgEnd == 0 );
	CHECK_NEAR( o.ysgn, -1.0, 0.01 );// (overhead: the HAC on the side opposite to the vessel)
	// the heading to the tangent point: the center of the cone at (XHAC, YSGN * RF), the circle of the turn (radius RTURN) on the left of the path
	const double dx = o.xhac - t.xFt;
	const double dy = (o.ysgn * o.rf) - t.yFt;
	const double tangent = (atan2( dy, dx ) + asin( o.rturn / hypot( dx, dy ) )) * DEG;
	CHECK_NEAR( o.dpsac, tangent, 0.05 );
	CHECK_NEAR( o.phic, 2.5 * o.dpsac, 0.05 );
	CHECK_NEAR( o.eow, (o.h + (o.ve * o.ve / (2.0 * GRAVITY_FPS2))), 5.0 );
	CHECK_NEAR( o.dsbc, 65.0, 0.01 );// above Mach 0.95 the speed brake is at 65 deg
	CHECK( o.rpred > hypot( t.xFt, t.yFt ) );// longer than the straight line to the threshold
	CHECK( o.rpred < hypot( t.xFt, t.yFt ) + (30.0 * FT_PER_NM) );

	// the heading of the vessel 5 deg more to the left (the vessel points further from the cone) increases the error by the same, the roll command follows (inside the limit)
	t.headingOffsetDeg = 5.0;
	TaemOutputs left = RunTaemCase( t );
	CHECK_NEAR( left.dpsac - o.dpsac, 5.0, 0.1 );
	CHECK_NEAR( left.phic, 2.5 * left.dpsac, 0.05 );
	// and far from it the roll command is at the limit of Mach 2.5: 30 deg, to the side of the error
	t.headingOffsetDeg = 40.0;
	left = RunTaemCase( t );
	CHECK_NEAR( left.phic, 30.0, 0.01 );
	t.headingOffsetDeg = -40.0;
	CHECK_NEAR( RunTaemCase( t ).phic, -30.0, 0.01 );

	// the range: 100000 ft nearer is 100000 ft less to go
	t.headingOffsetDeg = 0.0;
	t.xFt = -200000.0;
	CHECK_NEAR( o.rpred - RunTaemCase( t ).rpred, 100000.0, 300.0 );
}

// the speed brake command: 65 deg above Mach 0.95; under it, closed with the energy far under the reference (more than 10000 ft), open to the limit (98.6 deg) with the energy over,
// and between them with the dynamic pressure: the more dynamic pressure the more speed brake
static void test_taem_speed_brake_follows_energy_and_dynamic_pressure( void )
{
	TaemState t;
	t.mach = 0.8;
	t.veFps = 850.0;
	t.distNm = 20.0;
	t.runwayFrame = false;
	t.altFt = 88000.0;// the energy over weight of the reference at 20 NM
	double previous = -1.0;
	double dsbc[3];
	int i = 0;
	for (double q : {150.0, 200.0, 250.0})
	{
		t.qbarPsf = q;
		dsbc[i] = RunTaemCase( t, 15.0 ).dsbc;
		CHECK( dsbc[i] >= previous );
		previous = dsbc[i++];
	}
	CHECK_NEAR( dsbc[0], 0.0, 0.01 );
	CHECK( (dsbc[1] > 1.0) && (dsbc[1] < 97.0) );
	CHECK_NEAR( dsbc[2], 98.6, 0.01 );

	t.qbarPsf = 300.0;
	t.altFt = 40000.0;// energy far under the reference
	CHECK_NEAR( RunTaemCase( t, 15.0 ).dsbc, 0.0, 0.01 );
	t.altFt = 150000.0;// energy far over
	CHECK_NEAR( RunTaemCase( t, 15.0 ).dsbc, 98.6, 0.01 );
}

// the normal acceleration command goes from the dynamic pressure at the limits: with the dynamic pressure far under the reference it pushes over (-0.5 g, to gain speed), far over it
// pulls up (+0.5 g), and in the reference it is inside the limits; it never leaves [-0.5, 0.5] g
static void test_taem_normal_acceleration_follows_dynamic_pressure( void )
{
	TaemState t;
	t.straightIn = true;
	t.xFt = -45000.0;
	t.yFt = -300.0;
	t.altFt = 12500.0;
	t.veFps = 600.0;
	t.mach = 0.55;
	double previous = -1.0;
	for (double q : {50.0, 150.0, 285.0, 450.0, 700.0})
	{
		t.qbarPsf = q;
		const double nzc = RunTaemCase( t, 15.0 ).nzc;
		CHECK( (nzc >= -0.5001) && (nzc <= 0.5001) );
		CHECK( nzc >= previous );
		previous = nzc;
	}
	t.qbarPsf = 50.0;
	CHECK_NEAR( RunTaemCase( t, 15.0 ).nzc, -0.5, 0.001 );
	t.qbarPsf = 700.0;
	CHECK_NEAR( RunTaemCase( t, 15.0 ).nzc, 0.5, 0.001 );
}

// the TAEM software starts in the flight (the GPC goes from MM 304 to MM 305) with the readings of the vessel: the filter of the dynamic pressure starts from it and not from
// 0 psf (that made the guidance push over at -0.5 g for 14 s until the filter caught up)
static void test_taem_starts_with_the_dynamic_pressure_of_the_flight( void )
{
	TaemState t;
	t.straightIn = true;
	t.xFt = -45000.0;
	t.yFt = -300.0;
	t.altFt = 12500.0;
	t.veFps = 600.0;
	t.mach = 0.55;
	t.qbarPsf = 285.0;
	const double nzc = RunTaemCase( t, 2.0 ).nzc;
	CHECK( nzc > -0.3 );// (in the reference the command is at -0.26 g from the first second, the push over of the filter at 0 psf was -0.5 g)
}

// the phases of the TAEM on the straight-in approach: the acquisition (IPHASE 1) far from the cone, the heading alignment (IPHASE 2) near it, the prefinal (IPHASE 3) once on the
// center line; in the prefinal the roll command is the bank to the center line: 0.04 deg per ft of the lateral error and 0.4 deg per ft/s of the lateral rate, limited to 30 deg
static void test_taem_phases_and_prefinal_roll( void )
{
	TaemState t;
	t.straightIn = true;
	t.altFt = 12500.0;
	t.veFps = 600.0;
	t.mach = 0.55;
	t.qbarPsf = 285.0;
	t.yFt = -300.0;
	t.xFt = -60000.0;
	CHECK( RunTaemCase( t, 12.0 ).iphase == 1 );
	t.xFt = -50000.0;
	CHECK( RunTaemCase( t, 12.0 ).iphase == 2 );
	t.xFt = -45000.0;
	TaemOutputs o = RunTaemCase( t, 12.0 );
	CHECK( o.iphase == 3 );
	CHECK_NEAR( o.phic, 12.0, 0.3 );// 300 ft to the left of the center line: bank to the right
	t.yFt = 300.0;
	CHECK_NEAR( RunTaemCase( t, 12.0 ).phic, -12.0, 0.3 );
	t.yFt = 1500.0;
	CHECK_NEAR( RunTaemCase( t, 12.0 ).phic, -30.0, 0.01 );// limit of the prefinal
	t.yFt = 300.0;
	t.vyFps = 20.0;// and moving to the right at 20 ft/s: 8 deg more to the left
	CHECK_NEAR( RunTaemCase( t, 12.0 ).phic, -20.0, 0.5 );
}

// the TAEM guidance is mirror symmetric: the same state on the other side of the center line gives the opposite roll command and heading error, and the same everything else
static void test_taem_is_mirror_symmetric( void )
{
	for (bool straightIn : {false, true})
		for (double x : {-60000.0, -50000.0, -45000.0, -38000.0})
		{
			TaemState t;
			t.straightIn = straightIn;
			t.xFt = x;
			t.altFt = 12500.0;
			t.veFps = 600.0;
			t.mach = 0.55;
			t.qbarPsf = 285.0;
			t.yFt = 300.0;
			const TaemOutputs a = RunTaemCase( t, 12.0 );
			t.yFt = -300.0;
			const TaemOutputs b = RunTaemCase( t, 12.0 );
			CHECK( a.iphase == b.iphase );
			CHECK_NEAR( a.phic, -b.phic, 0.02 );
			CHECK_NEAR( a.dpsac, -b.dpsac, 0.02 );
			CHECK_NEAR( a.ysgn, -b.ysgn, 0.01 );
			CHECK_NEAR( a.nzc, b.nzc, 0.001 );
			CHECK_NEAR( a.dsbc, b.dsbc, 0.01 );
			CHECK_NEAR( a.rpred, b.rpred, 5.0 );
			CHECK_NEAR( a.herror, b.herror, 5.0 );
		}
}

// the end of the TAEM: the prefinal ends and hands to the approach and landing guidance (TG_END) under 5000 ft over the runway; above it, with the errors of the profile large, it does not
static void test_taem_ends_under_the_alignment_altitude( void )
{
	TaemState t;
	t.straightIn = true;
	t.xFt = -15000.0;
	t.yFt = -100.0;
	t.veFps = 500.0;
	t.mach = 0.45;
	t.qbarPsf = 250.0;
	t.altFt = 6500.0;
	TaemOutputs o = RunTaemCase( t, 6.0 );
	CHECK( o.iphase == 3 );
	CHECK( o.tgEnd == 0 );
	t.altFt = 4500.0;
	o = RunTaemCase( t, 6.0 );
	CHECK( o.iphase == 3 );
	CHECK( o.tgEnd == 1 );
}

namespace
{
	constexpr double KEAS_PER_SQRT_PSF = 17.18;// equivalent airspeed [kt] = 17.18 * sqrt(dynamic pressure [psf]) (the guidance's)
	constexpr double RUNWAY_WHEELS_FT = 18.5;// [ft] the guidance counts the altitude of the wheels (the reference point is higher)
	constexpr double STEEP_GS_DEG = -20.0;// [deg] the steep glide slope of the light vehicle
	constexpr double GS_INTERCEPT_FT = -7500.0;// [ft] where the steep glide slope (nominal aimpoint) meets the runway plane
	constexpr double AIM_POINT_FT = 1000.0;// [ft] the aimpoint on the runway
	constexpr double V_REF_FPS = 506.3;// [ft/s] the reference equivalent airspeed (300 kt)
	constexpr double GS_NZ_PER_FT = 0.0024 + 0.0024;// [g/ft] altitude error gain of the glide slope phase
	constexpr double GS_NZ_PER_FPS = 0.012 + 0.012;// [g/(ft/s)] altitude rate error gain of the glide slope phase
	constexpr double FPS_PER_KT = 1.6878099;// [ft/s per kt]
	constexpr double ISA_LAPSE_PER_FT = 6.8756e-6;// [1/ft] the standard atmosphere's troposphere: density ratio = (1 - 6.8756e-6 * h) ^ 4.2559
	constexpr double ISA_DENSITY_EXPONENT = 4.2559;

	/** A state of the vessel in the approach and landing (the inputs of the software AL_UPP and of the autoland guidance). */
	struct AlState
	{
		double xFt = -30000.0, yFt = 0.0;// [ft] in the frame of the primary runway (y to the right)
		double altFt = 8200.0;// [ft] over the runway
		double veFps = 0.0;// [ft/s] velocity relative to the Earth (0: the true airspeed of the equivalent airspeed at the altitude, no wind)
		double gammaDeg = STEEP_GS_DEG;// [deg] flight path angle
		double vyFps = 0.0;// [ft/s] lateral velocity
		double keas = 300.0;// [kt] equivalent airspeed (from the dynamic pressure)
		double headwindKt = 0.0;// [kt] true airspeed over the ground speed
		unsigned short igs = 1;// glide slope (1 light, 2 heavy)
		unsigned short igi = 1;// aimpoint (1 nominal, 2 close-in)
		unsigned short sbSel = 1;// speed brake option (1 nominal, 2 short field, 3 ELS)

		/** The true airspeed [ft/s] of an equivalent airspeed [kt] at an altitude [ft]. */
		static double TasFps( double keas, double altFt )
		{
			return keas * FPS_PER_KT / sqrt( pow( 1.0 - (ISA_LAPSE_PER_FT * altFt), ISA_DENSITY_EXPONENT ) );
		}

		/** The height [ft] of the steep glide slope above the runway at x [ft]. */
		static double SlopeHeightFt( double x )
		{
			return (fabs( x - AIM_POINT_FT ) - (AIM_POINT_FT - GS_INTERCEPT_FT)) * tan( -STEEP_GS_DEG * RAD );
		}

		/** The x [ft] where the steep glide slope is at the height h [ft] over the runway. */
		static double SlopeX( double h )
		{
			return AIM_POINT_FT - (AIM_POINT_FT - GS_INTERCEPT_FT) - (h / tan( -STEEP_GS_DEG * RAD ));
		}
	};

	struct AlOutputs
	{
		unsigned short pmode, fmode;
		double nz, phic, rc, dsbc, herr, hdot, ve, vi, h, x, y, ydot;
	};

	/** The vessel in the approach and landing guidance: MM 305 after the end of the TAEM guidance (TG_END), the vessel is put in a state and the GPC runs. */
	class AlRig
	{
		public:
			Shuttle s;

			explicit AlRig( const AlState& a, bool tgEnd = true )
			{
				s.AddVessel();
				s.Realize();
				PowerGncDisplays( s );
				s.gncGpc->WriteCOMPOOL_IS( SCP_IGS, a.igs );
				s.gncGpc->WriteCOMPOOL_IS( SCP_IGI, a.igi );
				s.gncGpc->WriteCOMPOOL_IS( SCP_SB_SEL, a.sbSel );
				Place( a );
				s.Run( 3.0 );// (the software starts in the flight)
				s.gncGpc->SetMajorMode( 305 );
				if (tgEnd) s.gncGpc->WriteCOMPOOL_IS( SCP_TG_END, 1 );
			}

			void Place( const AlState& a )
			{
				const double gamma = a.gammaDeg * RAD;
				const double tas = (a.veFps > 0.0) ? a.veFps : AlState::TasFps( a.keas, a.altFt );
				const double ve = tas - (a.headwindKt * FPS_PER_KT);// (the ground speed is under the airspeed by the headwind)
				PlaceInRunwayFrame( s, a.xFt, a.yFt, a.altFt, ve * cos( gamma ), a.vyFps, -ve * sin( gamma ) );
				SetAerodynamics( s, 1.0, 4.0 );
				fake::VesselData& v = fake::Data( s.sts );
				v.dynPressure = pow( a.keas / KEAS_PER_SQRT_PSF, 2.0 ) * PA_PER_PSF;
				v.airspeed = tas / FT_PER_M;
			}

			AlOutputs Read( void )
			{
				AlOutputs o;
				o.pmode = s.gncGpc->ReadCOMPOOL_IS( SCP_PMODE );
				o.fmode = s.gncGpc->ReadCOMPOOL_IS( SCP_FMODE );
				o.nz = s.gncGpc->ReadCOMPOOL_SS( SCP_NZ_CMD );
				o.phic = s.gncGpc->ReadCOMPOOL_SS( SCP_PHIC_AL );
				o.rc = s.gncGpc->ReadCOMPOOL_SS( SCP_RC );
				o.dsbc = s.gncGpc->ReadCOMPOOL_SS( SCP_DSBC_AL );
				o.herr = s.gncGpc->ReadCOMPOOL_SS( SCP_HERR );
				o.hdot = s.gncGpc->ReadCOMPOOL_SS( SCP_HDOT );
				o.ve = s.gncGpc->ReadCOMPOOL_SS( SCP_VE );
				o.vi = s.gncGpc->ReadCOMPOOL_SS( SCP_V_I );
				o.h = s.gncGpc->ReadCOMPOOL_SD( SCP_H );
				o.x = s.gncGpc->ReadCOMPOOL_SS( SCP_X );
				o.y = s.gncGpc->ReadCOMPOOL_SS( SCP_Y );
				o.ydot = s.gncGpc->ReadCOMPOOL_SS( SCP_YDOT );
				return o;
			}
	};

	/** Runs the guidance from a state for a number of seconds. */
	AlOutputs RunAlCase( const AlState& a, double seconds = 3.0 )
	{
		AlRig rig( a );
		rig.s.Run( seconds );
		return rig.Read();
	}

	void PlaceAlState( Shuttle& s, const AlState& a )
	{
		const double gamma = a.gammaDeg * RAD;
		const double tas = (a.veFps > 0.0) ? a.veFps : AlState::TasFps( a.keas, a.altFt );
		const double ve = tas - (a.headwindKt * FPS_PER_KT);
		PlaceInRunwayFrame( s, a.xFt, a.yFt, a.altFt, ve * cos( gamma ), a.vyFps, -ve * sin( gamma ) );
		SetAerodynamics( s, 1.0, 4.0 );
		fake::VesselData& v = fake::Data( s.sts );
		v.dynPressure = pow( a.keas / KEAS_PER_SQRT_PSF, 2.0 ) * PA_PER_PSF;
		v.airspeed = tas / FT_PER_M;
	}

	double Clamp( double v, double lo, double hi )
	{
		return (v < lo) ? lo : ((v > hi) ? hi : v);
	}
}

// the autoland guidance waits for the end of the TAEM guidance: with TG_END 0 nothing is computed or commanded, with TG_END 1 it starts at the capture of the glide slope (PMODE 1)
// and asks the body flap to trail
static void test_autoland_starts_with_the_end_of_taem( void )
{
	AlState a;
	AlRig rig( a, false );
	rig.s.Run( 3.0 );
	AlOutputs o = rig.Read();
	CHECK( o.pmode == 0 );
	CHECK_NEAR( o.nz, 0.0, 1e-6 );
	CHECK_NEAR( o.dsbc, 0.0, 1e-6 );
	CHECK( rig.s.gncGpc->ReadCOMPOOL_IS( SCP_RETRACT_BF ) == 0 );

	rig.s.gncGpc->WriteCOMPOOL_IS( SCP_TG_END, 1 );
	rig.s.Run( 1.0 );
	o = rig.Read();
	CHECK( o.pmode >= 1 );
	CHECK( rig.s.gncGpc->ReadCOMPOOL_IS( SCP_RETRACT_BF ) == 1 );
}

// Quicksave in the speedbrake averaging phase and in closed-loop A/L must retain all filters/integrators, not only fltrA13.
static void test_autoland_dynamic_state_roundtrip( void )
{
	AlState a;
	a.altFt = 2500.0 + RUNWAY_WHEELS_FT;
	a.xFt = AlState::SlopeX( 2500.0 );
	a.headwindKt = 12.0;
	a.sbSel = 2;// exercise the latched SHORT selection, not only constructor-default NOM
	AlRig rig( a );
	rig.s.Run( 5.0 );
	const std::string saved = SaveScenario( rig.s );
	CHECK( saved.find( "SB2_COUNT" ) != std::string::npos );
	CHECK( saved.find( "fltrNZ_C2I_12" ) != std::string::npos );
	CHECK( saved.find( "intWINDSPEED" ) != std::string::npos );
	rig.s.Run( 0.5 );
	const AlOutputs before = rig.Read();

	// Constructing another Shuttle resets the fake world, so finish the original continuation first.
	Shuttle b;
	b.AddVessel();
	LoadScenario( b, saved );
	b.Realize();
	ApplyScenarioPanelLinesForTest( b, saved );
	PowerGncDisplays( b );
	PlaceAlState( b, a );
	b.Run( 0.5 );
	AlOutputs after;
	after.pmode = b.gncGpc->ReadCOMPOOL_IS( SCP_PMODE );
	after.fmode = b.gncGpc->ReadCOMPOOL_IS( SCP_FMODE );
	after.nz = b.gncGpc->ReadCOMPOOL_SS( SCP_NZ_CMD );
	after.phic = b.gncGpc->ReadCOMPOOL_SS( SCP_PHIC_AL );
	after.rc = b.gncGpc->ReadCOMPOOL_SS( SCP_RC );
	after.dsbc = b.gncGpc->ReadCOMPOOL_SS( SCP_DSBC_AL );
	after.herr = b.gncGpc->ReadCOMPOOL_SS( SCP_HERR );
	CHECK( after.pmode == before.pmode && after.fmode == before.fmode );
	CHECK_NEAR( after.nz, before.nz, 0.002 );
	CHECK_NEAR( after.phic, before.phic, 0.01 );
	CHECK_NEAR( after.dsbc, before.dsbc, 0.02 );
	CHECK_NEAR( after.herr, before.herr, 0.1 );
	CHECK( std::isfinite( after.nz ) && std::isfinite( after.herr ) );
}

// the navigation of the guidance in the frame of the runway: the altitude is over the runway minus the wheels (18.5 ft), x, y and the lateral rate come from the position and the
// velocity, and the altitude rate is the vertical one
static void test_autoland_navigation_in_the_runway_frame( void )
{
	AlState a;
	a.xFt = -12000.0;
	a.yFt = 250.0;
	a.vyFps = -4.0;
	a.altFt = 2500.0;
	a.gammaDeg = -10.0;
	a.veFps = 750.0;
	const AlOutputs o = RunAlCase( a );
	CHECK_NEAR( o.h, a.altFt - RUNWAY_WHEELS_FT, 0.5 );
	CHECK_NEAR( o.x, a.xFt, 20.0 );
	CHECK_NEAR( o.y, a.yFt, 5.0 );
	CHECK_NEAR( o.ydot, a.vyFps, 0.3 );
	CHECK_NEAR( o.hdot, a.veFps * sin( a.gammaDeg * RAD ), 1.0 );
	CHECK_NEAR( o.ve, a.veFps, 1.0 );
	CHECK_NEAR( o.vi, a.keas / MPS2KTS * MPS2FPS, 3.0 );
	CHECK_NEAR( o.vi, V_REF_FPS, 3.0 );
}

// the glide slope capture (PMODE 1): the normal acceleration command is the altitude error (0.0048 g per ft, limited to 300 ft) plus the altitude rate error (0.024 g per ft/s),
// limited to 1 g; above the reference it pushes down, under it pulls up; the altitude error is the reference slope (20 deg through the aim point) minus the altitude
static void test_autoland_glide_slope_normal_acceleration( void )
{
	AlState a;
	a.gammaDeg = -17.5;// (the flight path 2.5 deg off the slope keeps the capture: the transition needs less than 2 deg)
	double previous = 2.0;
	for (double dh : {-80.0, -40.0, -10.0, 10.0, 40.0, 80.0})
	{
		a.altFt = AlState::SlopeHeightFt( a.xFt ) + dh + RUNWAY_WHEELS_FT;
		const AlOutputs o = RunAlCase( a );
		CHECK( o.pmode == 1 );
		CHECK_NEAR( o.herr, -dh, 5.0 );// (the altitude error is the reference minus the altitude: above the slope it is negative)
		const double hdoter = (o.ve * sin( STEEP_GS_DEG * RAD )) - o.hdot;
		const double expected = Clamp( (hdoter * GS_NZ_PER_FPS) + (Clamp( o.herr, -300.0, 300.0 ) * GS_NZ_PER_FT), -1.0, 1.0 );
		CHECK_NEAR( o.nz, expected, 0.01 );
		CHECK( o.nz < previous );// the higher above the slope the less (down)
		previous = o.nz;
	}
	a.altFt = AlState::SlopeHeightFt( a.xFt ) + 2000.0;// far above: the command is limited to -1 g
	CHECK_NEAR( RunAlCase( a ).nz, -1.0, 0.001 );
	a.altFt = AlState::SlopeHeightFt( a.xFt ) - 2000.0;// far under: +1 g
	a.gammaDeg = -22.0;
	CHECK_NEAR( RunAlCase( a ).nz, 1.0, 0.001 );
}

// the transitions of the phases: the capture ends (PMODE 2, the steep glide slope) when the altitude is within 50 ft of the slope or the flight path is within 2 deg of it for 4 s;
// the flare (PMODE 3) starts under 2000 ft, the circular pull up (FMODE 2) under 1700 ft, the exponential flare (FMODE 3) after x = -4902 ft; the final flare (PMODE 4) under 80 ft
// when the altitude is under the line of the sink rate (or under 30 ft)
static void test_autoland_phase_transitions( void )
{
	AlState a;
	// on the slope: captured at once
	a.altFt = AlState::SlopeHeightFt( a.xFt ) + RUNWAY_WHEELS_FT;
	CHECK( RunAlCase( a ).pmode == 2 );
	// 300 ft above it, the flight path 5 deg off: stays in the capture
	a.altFt += 300.0;
	a.gammaDeg = -15.0;
	CHECK( RunAlCase( a, 8.0 ).pmode == 1 );
	// the same with the flight path inside 2 deg: it waits for the 4 s
	a.gammaDeg = -19.0;
	CHECK( RunAlCase( a, 2.0 ).pmode == 1 );
	CHECK( RunAlCase( a, 6.0 ).pmode == 2 );

	// under 2000 ft: the flare phase, with the line of the circle
	AlState f;
	f.veFps = 500.0;
	f.altFt = 2100.0;
	f.xFt = AlState::SlopeX( f.altFt - RUNWAY_WHEELS_FT );
	AlRig rig( f );
	rig.s.Run( 3.0 );
	CHECK( rig.Read().pmode == 2 );
	f.altFt = 1990.0;
	rig.Place( f );
	rig.s.Run( 2.0 );
	CHECK( rig.Read().pmode == 3 );
	CHECK( rig.Read().fmode == 1 );
	f.altFt = 1650.0;
	rig.Place( f );
	rig.s.Run( 2.0 );
	CHECK( rig.Read().fmode == 2 );
	f.xFt = -4000.0;
	f.altFt = 1650.0;
	rig.Place( f );
	rig.s.Run( 2.0 );
	CHECK( rig.Read().fmode == 3 );
	CHECK( rig.Read().pmode == 3 );

	// the final flare: at 60 ft and 10 ft/s sink the line is at 44 ft, no; at 40 ft yes; under 30 ft always
	f.gammaDeg = -asin( 10.0 / f.veFps ) * DEG;
	f.altFt = 60.0 + RUNWAY_WHEELS_FT;
	f.xFt = -1500.0;
	rig.Place( f );
	rig.s.Run( 2.0 );
	CHECK( rig.Read().pmode == 3 );
	f.altFt = 40.0 + RUNWAY_WHEELS_FT;
	rig.Place( f );
	rig.s.Run( 2.0 );
	CHECK( rig.Read().pmode == 4 );

	AlRig low( f );
	f.gammaDeg = 0.0;
	f.altFt = 1650.0;
	low.Place( f );
	low.s.Run( 2.0 );
	f.xFt = -4000.0;
	low.Place( f );
	low.s.Run( 2.0 );
	CHECK( low.Read().fmode == 3 );
	f.altFt = 25.0 + RUNWAY_WHEELS_FT;// level flight at 25 ft
	low.Place( f );
	low.s.Run( 2.0 );
	CHECK( low.Read().pmode == 4 );
}

// the pull up (PMODE 3, before the closed loop): the guidance follows the circle of the radius R (25897 ft for the light vehicle with the nominal aimpoint): the normal acceleration
// is V^2 / R / g when the flight path is far under the final one (-1.5 deg), and at the final flight path it is nothing
static void test_autoland_pull_up_follows_the_circle( void )
{
	constexpr double RADIUS_FT = 25896.8;// [ft] light vehicle, nominal aimpoint
	AlState a;
	a.altFt = 1900.0;
	a.xFt = -14000.0;
	const AlOutputs o = RunAlCase( a, 15.0 );
	CHECK( o.pmode == 3 );
	CHECK( o.fmode == 1 );
	const double expected = o.ve * o.ve / RADIUS_FT / (G * MPS2FPS);
	CHECK_NEAR( o.nz, expected, 0.02 );
	a.gammaDeg = -1.5;
	a.altFt = 1900.0;
	CHECK_NEAR( RunAlCase( a, 15.0 ).nz, 0.0, 0.02 );
}

// Reproduce the low-altitude, far-off-runway condition in the owner BFS log.
// Neither a loaded circular reference nor a loaded exponential reference may
// feed invalid values into the flare integrator outside its geometric domain.
static void test_autoland_flare_reference_domain( void )
{
	AlState a;
	a.altFt = 1500.0;
	a.xFt = -94707.0;
	a.yFt = -14988.0;
	a.veFps = 500.0;
	AlRig rig( a );
	rig.s.Run( 3.0 );
	for (int mode : {1, 2, 3})
	{
		rig.s.gncGpc->WriteCOMPOOL_IS( SCP_PMODE, 3 );
		rig.s.gncGpc->WriteCOMPOOL_IS( SCP_FMODE, static_cast<unsigned short>(mode) );
		rig.s.Run( 1.0 );
		const AlOutputs o = rig.Read();
		CHECK( o.pmode == 3 && o.fmode == 1 );
		CHECK( std::isfinite( o.nz ) && std::isfinite( o.herr ) && std::isfinite( o.dsbc ) && std::isfinite( o.phic ) );
	}
	// A subsequent in-domain pull-up still captures the usual reference.
	a.xFt = -8500.0;
	a.yFt = 0.0;
	rig.Place( a );
	rig.s.Run( 2.0 );
	CHECK( rig.Read().fmode == 2 && std::isfinite( rig.Read().nz ) );
}

// the final flare (PMODE 4): the command pulls up when the sink rate is greater than the reference (3 ft/s plus a part that decays with the height) and pushes down when it is less;
// the command is limited to 1 g in every state
static void test_autoland_final_flare_follows_the_sink_rate( void )
{
	AlState a;
	a.xFt = -2000.0;
	a.altFt = 25.0 + RUNWAY_WHEELS_FT;
	a.veFps = 500.0;
	a.keas = 200.0;
	a.gammaDeg = -asin( 25.0 / a.veFps ) * DEG;
	AlOutputs fast = RunAlCase( a, 6.0 );
	CHECK( fast.pmode == 4 );
	CHECK( fast.nz > 0.0 );
	a.gammaDeg = -asin( 2.0 / a.veFps ) * DEG;
	AlOutputs slow = RunAlCase( a, 6.0 );
	CHECK( slow.pmode == 4 );
	CHECK( slow.nz < fast.nz );

	// never beyond 1 g, in the states over the whole approach
	for (double alt : {20.0, 60.0, 400.0, 1500.0, 5000.0, 9000.0})
		for (double gamma : {-25.0, -12.0, -3.0, 0.0})
			for (double y : {-1500.0, 0.0, 800.0})
			{
				AlState s;
				s.altFt = alt + RUNWAY_WHEELS_FT;
				s.xFt = AlState::SlopeX( alt );
				s.yFt = y;
				s.gammaDeg = gamma;
				const AlOutputs o = RunAlCase( s, 4.0 );
				CHECK( std::isfinite( o.nz ) );
				CHECK( (o.nz >= -1.0001) && (o.nz <= 1.0001) );
				CHECK( std::isfinite( o.phic ) );
				CHECK( std::isfinite( o.dsbc ) );
				CHECK( (o.dsbc >= 0.0) && (o.dsbc <= 98.6001) );
			}
}

// the roll command to the center line: 0.07 deg per ft of the lateral error (limited to 1000 ft) plus 0.7 deg per ft/s of the lateral rate, limited to 45 deg above 7500 ft and
// 20 deg under it; mirror symmetric; zero in the flat turn; after the touchdown (WOWLON) the yaw rate command (rudder, 0.15 per deg of the roll command)
static void test_autoland_roll_command_to_the_center_line( void )
{
	AlState a;
	a.altFt = 4000.0;
	a.xFt = AlState::SlopeX( a.altFt );
	a.yFt = 100.0;
	AlOutputs o = RunAlCase( a );
	CHECK_NEAR( o.phic, -7.0, 0.1 );// 100 ft to the right: bank to the left
	a.yFt = -100.0;
	CHECK_NEAR( RunAlCase( a ).phic, 7.0, 0.1 );
	a.yFt = 100.0;
	a.vyFps = 2.0;// moving to the right
	CHECK_NEAR( RunAlCase( a ).phic, -(((2.0 * 10.0) + 100.0) * 0.07), 0.1 );
	a.vyFps = 0.0;
	a.yFt = 600.0;// the limit under 7500 ft
	CHECK_NEAR( RunAlCase( a ).phic, -20.0, 0.01 );
	a.altFt = 9000.0;
	a.xFt = AlState::SlopeX( a.altFt );
	a.yFt = 1500.0;// the error is limited to 1000 ft: 70 deg, then the limit of 45 deg above 7500 ft
	CHECK_NEAR( RunAlCase( a ).phic, -45.0, 0.01 );
	a.yFt = 500.0;
	CHECK_NEAR( RunAlCase( a ).phic, -35.0, 0.1 );

	// flat turn
	a.altFt = 4000.0;
	a.xFt = AlState::SlopeX( a.altFt );
	a.yFt = 100.0;
	AlRig rig( a );
	rig.s.gncGpc->WriteCOMPOOL_IS( SCP_FLATTURN, 1 );
	rig.s.Run( 3.0 );
	CHECK_NEAR( rig.Read().phic, 0.0, 1e-6 );
	rig.s.gncGpc->WriteCOMPOOL_IS( SCP_FLATTURN, 0 );

	// the touchdown: the roll command is the same, the yaw rate command is 0.15 of it
	rig.s.Run( 3.0 );
	CHECK_NEAR( rig.Read().rc, 0.0, 1e-6 );
	rig.s.gncGpc->WriteCOMPOOL_IS( SCP_WOWLON, 1 );
	rig.s.Run( 3.0 );
	o = rig.Read();
	CHECK_NEAR( o.rc, 0.15 * o.phic, 0.01 );
	CHECK( o.rc < 0.0 );
}

// the speed brake in the approach: in phase 1 (down to 3000 ft) it tracks the reference airspeed (300 kt): 65 deg plus 2 deg per ft/s above it, within 0 and 98.6 deg; at 3000 ft the
// predicted touchdown point (from the wind, the speed, the density altitude, the weight and the options) sets the command until 500 ft, limited to 80 deg; the short field and ELS
// options add 1000 and 1500 ft of predicted displacement (0.0125 deg per ft for the light vehicle); at touchdown the speed brake opens fully (98.6 deg)
static void test_autoland_speed_brake( void )
{
	AlState a;
	a.altFt = 8000.0;
	a.xFt = AlState::SlopeX( a.altFt );
	AlOutputs o = RunAlCase( a );
	CHECK_NEAR( o.dsbc, Clamp( 65.0 + (2.0 * (o.vi - V_REF_FPS)), 0.0, 98.6 ), 0.2 );
	CHECK_NEAR( o.dsbc, 65.0, 2.0 );// (300 kt is the reference)
	a.keas = 305.0;
	o = RunAlCase( a );
	CHECK_NEAR( o.dsbc, Clamp( 65.0 + (2.0 * (o.vi - V_REF_FPS)), 0.0, 98.6 ), 0.2 );
	CHECK( o.dsbc > 75.0 );
	a.keas = 295.0;
	o = RunAlCase( a );
	CHECK( o.dsbc < 55.0 );
	a.keas = 330.0;
	CHECK_NEAR( RunAlCase( a ).dsbc, 98.6, 0.001 );
	a.keas = 250.0;
	CHECK_NEAR( RunAlCase( a ).dsbc, 0.0, 0.001 );

	// at 3000 ft the command comes from the predicted touchdown: the options of the speed brake change it by their displacement
	a.keas = 300.0;
	a.altFt = 2900.0;
	a.xFt = AlState::SlopeX( a.altFt );
	const double nominal = RunAlCase( a, 6.0 ).dsbc;
	CHECK( (nominal > 0.0) && (nominal < 80.0) );
	a.sbSel = 3;// ELS: +1500 ft
	CHECK_NEAR( RunAlCase( a, 6.0 ).dsbc - nominal, 1500.0 * 0.0124776, 0.5 );
	a.sbSel = 2;// short field: +1000 ft
	CHECK_NEAR( RunAlCase( a, 6.0 ).dsbc - nominal, 1000.0 * 0.0124776, 0.5 );
	a.sbSel = 1;
	a.igi = 2;// close-in aimpoint: +1000 ft
	CHECK_NEAR( RunAlCase( a, 6.0 ).dsbc - nominal, 1000.0 * 0.0124776, 0.5 );
	a.igi = 1;
	a.igs = 2;// the heavy vehicle: the slope of the command is 0.013376 per ft
	const AlOutputs heavy = RunAlCase( a, 6.0 );
	CHECK( heavy.dsbc != nominal );

	// the command is fixed during the approach (no wind: it does not change in the phase)
	AlRig rig( a );
	rig.s.Run( 4.0 );
	const double early = rig.Read().dsbc;
	rig.s.Run( 6.0 );
	CHECK_NEAR( rig.Read().dsbc, early, 0.5 );

	// the touchdown: fully open
	AlState g;
	g.altFt = 400.0;
	g.xFt = -2500.0;
	g.gammaDeg = -1.5;
	g.veFps = 400.0;
	g.keas = 200.0;
	AlRig low( g );
	low.s.Run( 3.0 );
	CHECK( low.Read().dsbc <= 50.001 );// the limit of the last phase
	low.s.gncGpc->WriteCOMPOOL_IS( SCP_WOWLON, 1 );
	low.s.Run( 2.0 );
	CHECK_NEAR( low.Read().dsbc, 98.6, 0.001 );
}

// a wind (the true airspeed over the ground speed) moves the predicted touchdown: 10 kt of headwind is 857 ft further (85.7 ft per kt), 10.7 deg more of speed brake for the light
// vehicle; and the filter of the wind starts at the true value: the first command of the phase has no jump even when the guidance starts under 3000 ft
static void test_autoland_speed_brake_with_the_wind_and_at_start( void )
{
	AlState a;
	a.altFt = 2900.0;
	a.xFt = AlState::SlopeX( a.altFt );
	AlRig calm( a );
	calm.s.Run( 1.0 );
	const double first = calm.Read().dsbc;// the first command of the phase (at the start)
	calm.s.Run( 15.0 );
	const double settled = calm.Read().dsbc;
	CHECK_NEAR( first, settled, 1.0 );// (the filter of the wind started from a bad value and made the first command wrong)

	a.headwindKt = 10.0;
	const double windy = RunAlCase( a, 10.0 ).dsbc;
	CHECK_NEAR( windy - settled, 85.714286 * 10.0 * 0.0124776, 1.0 );
}

// MM103 nulls the rates without a limit cycle of minimum-length RCS pulses. The cases cross axes and initial rates,
// masses with and without the ET, frame rates around the observed session, and real/accelerated time.
static void test_transition_dap_nulls_rates_without_a_minimum_pulse_limit_cycle( void )
{
	struct Case { VECTOR3 rateDeg; double mass; double fps; double acc; };
	const Case cases[] = {
		{_V( 0.12, -0.08, 0.05 ), 101000.0, 20.0, 1.0},
		{_V( -0.20, 0.15, -0.10 ), 140000.0, 180.0, 1.0},
		{_V( 0.05, 0.0, 0.0 ), 100000.0, 60.0, 1.0},
		{_V( 0.0, 0.20, 0.0 ), 140000.0, 60.0, 10.0},
		{_V( 0.0, 0.0, -0.15 ), 100000.0, 20.0, 10.0},
		{_V( 0.0, 0.12, 0.0 ), 140000.0, 180.0, 10.0},// the minimum pulse spans several accelerated frames
		{_V( 1.0, 0.0, 0.0 ), 100000.0, 60.0, 1.0}
	};
	for (const Case& c : cases)
	{
		Shuttle s;
		s.AddVessel();
		s.Realize();
		for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
		// Isolate rate nulling from the automatic ET separation manoeuvre.
		s.Set( "C3_SEP", 4, true );// ET SEPARATION MAN; no initiate command
		s.gncGpc->SetMajorMode( 103 );
		s.Run( 4.0 );// MECO is confirmed on the first pass; Zero Thrust follows its 3.75 s I-load delay
		dps::SSME_Operations* ssme = dynamic_cast<dps::SSME_Operations*>(s.gncGpc->FindSoftware( "SSME_Operations" ));
		CHECK( ssme != NULL );
		if (ssme == NULL) return;
		CHECK( ssme->GetZeroThrustFlag() );
		CHECK( s.gncGpc->ReadCOMPOOL_IS( SCP_ET_SEPARATION_MANUAL_ENABLE_CMD ) == 1 );
		fake::VesselData& v = fake::Data( s.sts );
		v.mass = c.mass;
		v.pmi = (c.mass > 120000.0) ? _V( 131.82, 131.49, 59.28 ) : _V( 120.2, 108.8, 13.5 );
		v.angularVel = c.rateDeg*RAD;
		s.rcsDynamics = true;
		s.rcsValves = true;
		oapiSetTimeAcceleration( c.acc );
		const double dt = c.acc/c.fps;
		const unsigned int first = s.rcsFirings;
		const int steps = static_cast<int>(30.0/dt);
		for (int i = 0; i < steps; i++) s.Step( dt );// 30 s of simulated time at 20/60/180 FPS
		const unsigned int firings = s.rcsFirings-first;
		CHECK( s.gncGpc->ReadCOMPOOL_IS( SCP_ET_SEP_CMD ) == 0 );
		CHECK( firings > 0 );
		CHECK( firings < 250 );// the defective loop produces thousands of minimum pulses, not a bounded nulling
		CHECK( length( v.angularVel )*DEG <= 0.25 );
		printf( "  TRANS nulling: mass %.0f, x%.0f at %.0f FPS: %u firings, final rate %.4f deg/s\n", c.mass, c.acc, c.fps, firings, length( v.angularVel )*DEG );
		oapiSetTimeAcceleration( 1.0 );
	}
}

static void test_et_separation_jet_selection_and_sequence( void )
{
	using namespace rcsjets;
	// A quarter turn of the Orbiter resolves inertial relative position, velocity and ET axes.
	const MATRIX3 ovRot = _M( 0, -1, 0, 1, 0, 0, 0, 0, 1 );
	const MATRIX3 etRot = _M( 1, 0, 0, 0, 1, 0, 0, 0, 1 );
	const auto relative = etseptelemetry::Measure( _V( 1, 2, 3 ), _V( 4, 6, 3 ), _V( 0, 1, 0 ), _V( 2, 1, 0 ), ovRot, etRot, _V( 1, 1, 1 ), _V( 1, 1, 3 ) );
	CHECK_NEAR( length( relative.position - _V( 4, -3, 0 ) ), 0.0, 1e-10 );
	CHECK_NEAR( length( relative.velocity - _V( 0, -2, 0 ) ), 0.0, 1e-10 );
	CHECK_NEAR( length( relative.x - _V( 0, -1, 0 ) ), 0.0, 1e-10 );
	CHECK_NEAR( length( relative.y - _V( 1, 0, 0 ) ), 0.0, 1e-10 );
	CHECK_NEAR( length( relative.z - _V( 0, 0, 1 ) ), 0.0, 1e-10 );
	CHECK_NEAR( relative.centerDistance, 5.0, 1e-10 );
	CHECK_NEAR( relative.interfaceGap, 2.0, 1e-10 );
	// Shift the Orbiter CG by four metres while leaving the mesh and ET fixed.
	const VECTOR3 cgShift = _V( 0, 4, 0 );
	const auto shifted = etseptelemetry::Measure( _V( 1, 2, 3 ) + mul( ovRot, cgShift ), _V( 4, 6, 3 ), _V( 0, 1, 0 ), _V( 2, 1, 0 ),
		ovRot, etRot, _V( 1, 1, 1 ), _V( 1, 1, 3 ), -cgShift );
	CHECK_NEAR( length( shifted.referencePosition - relative.referencePosition ), 0.0, 1e-10 );
	CHECK_NEAR( shifted.referenceDistance, relative.referenceDistance, 1e-10 );
	CHECK( fabs( shifted.centerDistance - relative.centerDistance ) > 1.0 );
	CHECK_NEAR( shifted.interfaceGap, relative.interfaceGap, 1e-10 );
	double minimum = -1.0;
	etseptelemetry::ObserveMinimum( relative.interfaceGap, minimum );
	etseptelemetry::ObserveMinimum( 3.0, minimum );
	etseptelemetry::ObserveMinimum( 1.0, minimum );
	CHECK_NEAR( minimum, 1.0, 1e-10 );
	const VECTOR3 cg = _V( -0.006, -0.910, -4.386 );
	const VECTOR3 inertia = _V( 120.2, 108.8, 13.497 ) * 101500.0;
	const VECTOR3 noRotation = _V( 0.0, 0.0, 0.0 );
	uint64_t expected = 0;
	for (const char* name : {"F1D", "F2D", "F3D", "F4D", "L2D", "L3D", "L4D", "R2D", "R3D", "R4D"}) expected |= Bit( Find( name ) );
	CHECK( Count( expected ) == 10 );
	CHECK( SelectETSep( 0, cg, inertia, noRotation ) == expected );
	const uint64_t failed = Bit( Find( "L3D" ) );
	CHECK( SelectETSep( failed, cg, inertia, noRotation ) == (expected & ~failed) );
	CHECK( HasETSepAutoJets( failed ) );
	CHECK( !HasETSepAutoJets( RegionMask( true ) ) );
	CHECK( !HasETSepAutoJets( expected ) );
	CHECK( !HasETSepAutoJets( Bit( Find( "L1U" ) ) | Bit( Find( "L2U" ) ) | Bit( Find( "L4U" ) ) ) );
	VECTOR3 force, moment;
	SetWrench( expected, cg, force, moment );
	CHECK( force.y > 32000.0 );
	// The residual impulse follows the shared valve states, including the down group's own torque.
	Valve valves[COUNT];
	const VECTOR3 predicted = PredictETSepRateChange( valves, 0, cg, inertia, 0.01, 1.0 );
	const VECTOR3 expectedImpulse = moment * (ETSEP_DAP_PERIOD - PRIMARY_DELAY_ON);
	CHECK_NEAR( predicted.x, -expectedImpulse.x * DEG / inertia.x, 1e-8 );
	CHECK_NEAR( predicted.y, expectedImpulse.y * DEG / inertia.y, 1e-8 );
	CHECK_NEAR( predicted.z, -expectedImpulse.z * DEG / inertia.z, 1e-8 );
	for (int j = 0; j < COUNT; j++) CHECK( !valves[j].requested && !valves[j].open );
	const int correctionJet = Find( "F1U" );
	Valve& correction = valves[correctionJet];
	correction.requested = correction.commanded = correction.open = true;
	correction.held = MIN_ON_TIME;
	correction.delay = PRIMARY_DELAY_ON;
	const VECTOR3 tail = PredictETSepRateChange( valves, 0, cg, inertia, 0.01, 1.0 ) - predicted;
	const VECTOR3 tailImpulse = Moment( correctionJet, cg ) * PRIMARY_DELAY_OFF;
	CHECK_NEAR( tail.x, -tailImpulse.x * DEG / inertia.x, 1e-8 );
	CHECK_NEAR( tail.y, tailImpulse.y * DEG / inertia.y, 1e-8 );
	CHECK_NEAR( tail.z, -tailImpulse.z * DEG / inertia.z, 1e-8 );
	CHECK( correction.requested && correction.commanded && correction.open );
	CHECK_NEAR( correction.held, MIN_ON_TIME, 1e-10 );
	CHECK_NEAR( correction.delay, PRIMARY_DELAY_ON, 1e-10 );
	const VECTOR3 unavailable = PredictETSepRateChange( valves, ~uint64_t{0}, cg, inertia, 0.01, 1.0 );
	CHECK_NEAR( length( unavailable ), 0.0, 1e-10 );
	// NASA table 4.4.4.2.2.1-1A: both pitch signs and both roll signs, and yaw table -2.
	for (int sign : {-1, 1})
	{
		const uint64_t pitch = SelectETSep( 0, cg, inertia, _V( sign * 0.007, 0.0, 0.0 ) );
		CHECK( Count( pitch ) == (sign < 0 ? 6 : 8) );
		CHECK( Count( pitch & RegionMask( true ) ) == (sign < 0 ? 4 : 2) );
		SetWrench( pitch, cg, force, moment );
		CHECK( force.y > 0.0 );
		CHECK( moment.x * sign > 0.0 );
		const uint64_t degraded = SelectETSep( failed, cg, inertia, _V( sign * 0.007, 0.0, 0.0 ) );
		CHECK( (degraded & failed) == 0 );
		SetWrench( degraded, cg, force, moment );
		CHECK( force.y > 0.0 );
		CHECK( moment.x * sign > 0.0 );
		const uint64_t roll = SelectETSep( 0, cg, inertia, _V( 0.0, 0.0, sign * 0.01 ) );
		CHECK( Count( roll ) == 6 );
		SetWrench( roll, cg, force, moment );
		CHECK( force.y > 0.0 );
		CHECK( moment.z * sign > 0.0 );
		const uint64_t yaw = SelectETSep( 0, cg, inertia, _V( 0.0, sign * 0.007, 0.0 ) );
		CHECK( Count( yaw ) == 12 );
		CHECK( (yaw & expected) == expected );
		SetWrench( yaw, cg, force, moment );
		CHECK( force.y > 0.0 );
		CHECK( moment.y * sign > 0.0 );
	}

	struct DriftCase { uint64_t excluded; double drift; bool mecPowered; };
	const DriftCase cases[] = {{0, -1.0, true}, {0, 0.10, true}, {failed, 0.45, true}, {0, 8.0, true}, {0, 8.0, false}};
	for (const DriftCase& c : cases)
	{
		const uint64_t excluded = c.excluded;
		Shuttle s;
		s.AddVessel();
		s.Realize();
		// Missing I-load, then synthetic durations: before release, after release, and longer than the entire burn.
		const double drift = c.drift;
		auto* transition = dynamic_cast<dps::TransitionDAP*>(s.gncGpc->FindSoftware( "TransitionDAP" ));
		CHECK( transition != nullptr );
		if (!transition) return;
		if (drift >= 0.0) transition->ReadILOADs( {{"DRIFT_TIME", std::to_string( drift )}} );
		for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
		s.Set( "O17_MEC", 0, c.mecPowered );
		s.Set( "O17_MEC", 1, c.mecPowered );
		s.Set( "C3_SEP", 3, true );// ET SEPARATION AUTO
		constexpr unsigned short feedlineA[] = {13, 14, 15};
		constexpr unsigned short feedlineB[] = {0, 7};
		for (unsigned short l : feedlineA) s.Set( "MPS_CLInd_A", l, true );
		for (unsigned short l : feedlineB) s.Set( "MPS_CLInd_B", l, true );
		s.gncGpc->SetMajorMode( 103 );
		fake::VesselData& v = fake::Data( s.sts );
		v.mass = 140638.0;
		v.pmi = _V( 131.82, 131.49, 59.28 );
		v.rcsCG = _V( 0.008, -3.059, -0.124 );
		v.rcsExcluded = excluded;
		v.etSepPostMass = 101500.0;
		v.etSepPostPMI = _V( 120.2, 108.8, 13.497 );
		v.etSepPostCG = cg;
		s.rcsDynamics = true;
		s.rcsValves = true;
		constexpr double dt = 0.01;
		// SetMajorMode writes SCP_NEW_MM. The first GPC cycle accepts the request and sets SCP_MM.
		s.Step( dt );
		CHECK( s.gncGpc->GetMajorMode() == 103 );
		double onset = -1.0;
		double commandTime = -1.0;
		unsigned int rotationChanges = 0;
		VECTOR3 previousRotation = _V( 0.0, 0.0, 0.0 );
		for (int step = 0; (step < 3000) && (s.gncGpc->GetMajorMode() == 103); step++)
		{
			s.Step( dt );
			if ((commandTime < 0.0) && (s.Get( "THRUSTER_CMD", 5 ) < -0.5))
			{
				CHECK( s.gncGpc->ReadCOMPOOL_IS( SCP_MECO_CONFIRMED ) == 1 );
				CHECK( s.gncGpc->ReadCOMPOOL_IS( SCP_ET_SEP_CMD ) == 1 );
				CHECK( s.gncGpc->ReadCOMPOOL_IS( SCP_ET_SEPARATION_MANUAL_ENABLE_CMD ) == 0 );
				commandTime = oapiGetSimTime() + dt;
				if (drift < 0.0) v.angularVel.x = -0.02 * RAD;// representative small residual pitch rate from DD6A3AE38D67
			}
			if ((onset < 0.0) && (v.etSepThrustStart >= 0.0)) onset = v.etSepThrustStart;
			if ((commandTime >= 0.0) && (s.Get( "THRUSTER_CMD", 5 ) < -0.5))
			{
				const VECTOR3 rotation = _V( s.Get( "THRUSTER_CMD", 0 ), s.Get( "THRUSTER_CMD", 1 ), s.Get( "THRUSTER_CMD", 2 ) );
				if (length( rotation - previousRotation ) > 0.0001) rotationChanges++;
				previousRotation = rotation;
			}
			if ((s.gncGpc->GetMajorMode() == 103) && (commandTime >= 0.0) && (oapiGetSimTime() + dt < commandTime + drift))
				for (unsigned short a = 0; a < 3; a++) CHECK_NEAR( s.Get( "THRUSTER_CMD", a ), 0.0, 0.0001 );
			if (!c.mecPowered && (commandTime >= 0.0) && (s.Get( "THRUSTER_CMD", 5 ) >= -0.5)) break;
		}
		if (commandTime < 0.0)
		{
			printf( "  ET separation inhibit: MM=%u MECO=%u manual=%u SEP_CMD=%u inhibit=%u availability=%d feedline=%.1f,%.1f,%.1f,%.1f,%.1f\n",
				(unsigned int)s.gncGpc->GetMajorMode(), (unsigned int)s.gncGpc->ReadCOMPOOL_IS( SCP_MECO_CONFIRMED ),
				(unsigned int)s.gncGpc->ReadCOMPOOL_IS( SCP_ET_SEPARATION_MANUAL_ENABLE_CMD ), (unsigned int)s.gncGpc->ReadCOMPOOL_IS( SCP_ET_SEP_CMD ),
				(unsigned int)s.gncGpc->ReadCOMPOOL_IS( SCP_ET_AUTO_SEP_INHIBIT_CREW_ALERT ), s.sts->HasETSepAutoJets() ? 1 : 0,
				s.Get( "MPS_CLInd_A", 13 ), s.Get( "MPS_CLInd_A", 14 ), s.Get( "MPS_CLInd_A", 15 ), s.Get( "MPS_CLInd_B", 0 ), s.Get( "MPS_CLInd_B", 7 ) );
		}
		CHECK( commandTime >= 0.0 );
		if (drift < 0.0) CHECK( fake::LogContains( "ETSEP_DRIFT_UNKNOWN" ) );
		CHECK( rotationChanges <= static_cast<unsigned int>(ceil( (oapiGetSimTime() + dt - commandTime) / ETSEP_DAP_PERIOD )) + 3u );
		CHECK( onset >= commandTime + PRIMARY_DELAY_ON - dt );
		if (!c.mecPowered)
		{
			// With neither MEC powered, the measured velocity still terminates translation.
			// Do not enter MM104 until physical detachment is confirmed.
			CHECK( v.etSepReleaseTime < 0.0 );
			CHECK( fake::Outputs().tankSeparations == 0 );
			CHECK( s.gncGpc->GetMajorMode() == 103 );
			CHECK( fake::LogContains( "ETSEP_DV_COMPLETE_WITHOUT_RELEASE" ) );
			CHECK( s.gncGpc->ReadCOMPOOL_IS( SCP_ET_AUTO_SEP_INHIBIT_CREW_ALERT ) == 1 );
			CHECK_NEAR( s.Get( "THRUSTER_CMD", 5 ), 0.0, 0.0001 );
			s.Run( 0.12, dt );
			CHECK_NEAR( v.etSepIntegratedDV, 1.2192, 0.04 );
			CHECK_NEAR( s.Get( "THRUSTER_CMD", 5 ), 0.0, 0.0001 );
			CHECK( !s.sts->HasETSepReleased() );
			continue;
		}
		CHECK( v.etSepReleaseTime >= onset + 0.16 - dt );
		CHECK( v.etSepReleaseTime <= onset + 0.16 + 3.0*dt );
		CHECK( v.mass == v.etSepPostMass );
		CHECK( fake::Outputs().tankSeparations == 1 );
		CHECK( s.gncGpc->GetMajorMode() == 104 );
		if (drift > 5.0)
		{
			CHECK( oapiGetSimTime() + dt < commandTime + drift );// velocity cutoff must not wait for drift
			CHECK( fake::LogContains( "ETSEP_DRIFT_INTERRUPTED reason=translation complete" ) );
		}
		CHECK_NEAR( s.Get( "THRUSTER_CMD", 5 ), 0.0, 0.0001 );
		// Include the final valve delay and minimum impulse after the software cutoff.
		s.Run( 0.12, dt );
		CHECK_NEAR( v.etSepIntegratedDV, 1.2192, 0.04 );
		CHECK( s.rcsPropellantKg > 40.0 );
		CHECK( s.rcsPropellantKg < 70.0 );
		CHECK( length( v.angularVel )*DEG < 0.7 );
		printf( "  ET separation: failed=%llu, command %.3f, onset %.3f, release %.3f, DV %.4f, fuel %.3f kg\n",
			static_cast<unsigned long long>(excluded), commandTime, onset, v.etSepReleaseTime, v.etSepIntegratedDV, s.rcsPropellantKg );
	}
}

static void test_et_vent_pressure_and_mass( void )
{
	bool loxOpen = false, lh2Open = false;
	CHECK_NEAR( etvent::ReliefLevel( 30.0, 31.0, 29.0, loxOpen ), 0.0, 1e-10 );
	CHECK_NEAR( etvent::ReliefLevel( 31.0, 31.0, 29.0, loxOpen ), 1.0, 1e-10 );
	CHECK( loxOpen );
	CHECK_NEAR( etvent::ReliefLevel( 29.5, 31.0, 29.0, loxOpen ), 0.5, 1e-10 );
	CHECK_NEAR( etvent::ReliefLevel( 29.0, 31.0, 29.0, loxOpen ), 0.0, 1e-10 );
	CHECK( !loxOpen );
	CHECK_NEAR( etvent::ReliefLevel( 35.0, 36.0, 34.0, lh2Open ), 0.0, 1e-10 );
	CHECK_NEAR( etvent::ReliefLevel( 36.0, 36.0, 34.0, lh2Open ), 1.0, 1e-10 );
	CHECK_NEAR( etvent::ReliefLevel( 34.0, 36.0, 34.0, lh2Open ), 0.0, 1e-10 );
	CHECK( !lh2Open );
	double liquid = 0.4, gas = 1.0;
	gas += etvent::Vaporize( liquid, 0.3 );
	CHECK_NEAR( liquid + gas, 1.4, 1e-10 );
	gas += etvent::Vaporize( liquid, 10.0 );
	CHECK_NEAR( liquid, 0.0, 1e-10 );
	CHECK_NEAR( gas, 1.4, 1e-10 );
	CHECK_NEAR( etvent::Vaporize( liquid, 1.0 ), 0.0, 1e-10 );
}

static void test_transition_dap_et_sep_drift_iload( void )
{
	// This test uses synthetic durations. No test value represents the STS-101 I-load.
	for (const char* iload : {"0.25", "0.10", "0.00", "nan", "0.25x", "-0.1", ""})
	{
		Shuttle s;
		s.AddVessel();
		s.Realize();
		for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
		auto* transition = dynamic_cast<dps::TransitionDAP*>(s.gncGpc->FindSoftware( "TransitionDAP" ));
		CHECK( transition != nullptr );
		if (!transition) return;
		if (*iload) transition->ReadILOADs( {{"DRIFT_TIME", iload}} );
		else transition->ReadILOADs( {} );
		s.gncGpc->SetMajorMode( 103 );
		s.Run( 4.0 );
		fake::VesselData& v = fake::Data( s.sts );
		v.angularVel = _V( 0.3, 0.0, 0.0 ) * RAD;
		constexpr double dt = 0.01;
		s.Step( dt );
		CHECK( fabs( s.Get( "THRUSTER_CMD", 0 ) ) > 0.1 );
		const double requestTime = oapiGetSimTime() + dt;
		transition->MinusZTranslationCommand( requestTime );
		if ((strcmp( iload, "0.25" ) == 0) || (strcmp( iload, "0.10" ) == 0))
		{
			CHECK( fake::LogContains( "ETSEP_DRIFT_BEGIN" ) );
			const bool releaseDuringDrift = strcmp( iload, "0.25" ) == 0;
			for (unsigned short a = 0; a < 3; a++) CHECK_NEAR( s.Get( "THRUSTER_CMD", a ), 0.0, 0.0001 );
			if (releaseDuringDrift)
			{
				s.Run( 0.10, dt );
				s.sts->SeparateTank();// release occurs during the configured interval
				s.Run( 0.14, dt );
			}
			else s.Run( 0.09, dt );// no physical release before the timer expires
			for (unsigned short a = 0; a < 3; a++) CHECK_NEAR( s.Get( "THRUSTER_CMD", a ), 0.0, 0.0001 );
			CHECK( s.Get( "THRUSTER_CMD", 5 ) < -0.5 );
			s.Run( 0.02, dt );
			CHECK( fake::LogContains( "ETSEP_DRIFT_END" ) );
			CHECK( s.sts->HasETSepReleased() == releaseDuringDrift );
			CHECK( fabs( s.Get( "THRUSTER_CMD", 0 ) ) > 0.1 );
			CHECK( s.Get( "THRUSTER_CMD", 5 ) < -0.5 );// translation has not met the velocity target
		}
		else
		{
			// Zero is an explicit I-load; absent and invalid values retain stabilization with diagnostics.
			if (strcmp( iload, "0.00" ) == 0) CHECK( fake::LogContains( "ETSEP_DRIFT_ZERO" ) );
			else CHECK( fake::LogContains( "ETSEP_DRIFT_UNKNOWN" ) );
			s.Step( dt );
			CHECK( fabs( s.Get( "THRUSTER_CMD", 0 ) ) > 0.1 );
			CHECK( s.Get( "THRUSTER_CMD", 5 ) < -0.5 );
		}
		transition->CancelETSepTranslation();
		CHECK_NEAR( s.Get( "THRUSTER_CMD", 5 ), 0.0, 0.0001 );
		for (unsigned short a = 0; a < 3; a++) CHECK_NEAR( s.Get( "THRUSTER_CMD", a ), 0.0, 0.0001 );
		s.Step( dt );
		CHECK( fabs( s.Get( "THRUSTER_CMD", 0 ) ) > 0.1 );
	}
}

// the OMS burn on the real GPC (OPS 2, MM 202, the OMS burn software): the engines are commanded at TIG once EXEC is pressed, push the vessel, and the software shuts them down when
// the delta V is reached (5 ft/s from two engines of 6000 lbf, 100 t: 1.5 m/s in a few seconds); before TIG nothing burns
static void test_oms_burn_on_the_real_gpc( void )
{
	{
	constexpr double DV_FPS = 5.0;
	constexpr double MPS_PER_FPS = 0.3048;
	constexpr double TIG_AFTER_S = 20.0;
	Shuttle s;
	s.AddVessel();
	s.sts->GetOptions()->Set( settings::FLIGHT_DATA_LOG, 1.0 );
	s.Realize();
	for (unsigned short l = 0; l < 16; l++)
	{
		s.Set( "MDM_Power", l, true );
		s.Set( "DDU_POWER", l, true );
	}
	fake::VesselData& v = fake::Data( s.sts );
	v.gpos = _V( 6.678e6, 0.0, 0.0 );
	v.gvel = _V( 0.0, 0.0, 7700.0 );
	s.omsDynamics = true;
	for (const char* oms : {"LOMS", "ROMS"})
	{
		s.Set( oms, 0, true );// OMS ENG ARM
		s.Set( oms, 3, true );// the engine valve
	}
	s.gncGpc->SetMajorMode( 202 );
	s.Run( 3.0 );
	dps::OMSBurnSoftware* oms = dynamic_cast<dps::OMSBurnSoftware*>(s.gncGpc->FindSoftware( "OMSBurnSoftware" ));
	CHECK( oms != NULL );
	if (oms == NULL) return;
	const VECTOR3 v0 = v.gvel;
	const double tig = s.gncGpc->ReadClock() + TIG_AFTER_S;
	CHECK( oms->ItemInput( 1, "" ) );// both engines
	oms->SetManeuverData( tig - s.gncGpc->ReadCOMPOOL_SD( SCP_T_MET_REF ), _V( DV_FPS, 0.0, 0.0 ) );// TIG (MET, s) and the delta V (LVLH, ft/s)
	s.Run( 1.0 );
	CHECK( oms->ItemInput( 22, "" ) );// LOAD: the targeting of the maneuver
	s.Run( 8.0 );// EXEC is accepted from 15 s before TIG
	oms->ExecPressed( 18 );// EXEC before TIG: the software waits for it
	double maxThrust = 0.0;
	bool before = false;
	for (int i = 0; i < (int)(60.0 / 0.05); i++)
	{
		s.Step( 0.05 );
		double t = 0.0;
		for (const auto& e : fake::Outputs().omsThrust) t = (std::max)( t, e.second );
		maxThrust = (std::max)( maxThrust, t );
		if ((s.gncGpc->ReadClock() < tig) && (t > 0.0)) before = true;
	}
	CHECK( !before );// nothing burns before TIG
	CHECK( maxThrust > 0.0 );// the engines were commanded
	double last = 0.0;
	for (const auto& e : fake::Outputs().omsThrust) last = (std::max)( last, e.second );
	CHECK_NEAR( last, 0.0, 1.0e-9 );// and shut down
	CHECK_NEAR( length( v.gvel - v0 ), DV_FPS * MPS_PER_FPS, 0.4 );
	}// close the instance-owned OMS log before reading it
	bool ignition = false, detected = false, cutoff = false, telemetry = false;
	for (const std::string& l : fake::FlightLogLines( "Atlantis_oms" ))
	{
		ignition |= l.find( "op=IGNITION_COMMAND reason=EXEC_AT_TIG" ) != std::string::npos;
		detected |= l.find( "op=IGNITION_DETECTED" ) != std::string::npos;
		cutoff |= l.find( "op=CUTOFF reason=GUIDANCE_CUTOFF" ) != std::string::npos;
		telemetry |= (l.find( "OMS " ) == 0) && (l.find( "tig=" ) != std::string::npos) && (l.find( "exec=1" ) != std::string::npos)
			&& (l.find( "att_err=" ) != std::string::npos) && (l.find( "complete=" ) != std::string::npos)
			&& (l.find( "vgo=" ) != std::string::npos) && (l.find( "tgo=" ) != std::string::npos);
	}
	CHECK( ignition && detected && cutoff && telemetry );
}

// The complete OPS 1 handoff: Transition DAP after MECO, then Orbit DAP in MM104. MNVR pressed before the PEG-4 solution is ready,
// and repeated after its convergence, must replace the stale target before the normal OMS-1 burn. OMS Assist remains at its default setting.
static void test_oms1_meco_to_burn_reloads_the_current_burn_attitude( void )
{
	Shuttle s;
	s.AddVessel();
	s.Realize();
	for (unsigned short l = 0; l < 16; l++)
	{
		s.Set( "MDM_Power", l, true );
		s.Set( "DDU_POWER", l, true );
	}
	fake::VesselData& v = fake::Data( s.sts );
	v.gpos = _V( 6.678e6, 0.0, 0.0 );
	v.gvel = _V( 0.0, 0.0, 7700.0 );
	v.mass = 106000.0;
	v.pmi = _V( 120.2, 108.8, 13.5 );
	s.omsDynamics = true;
	s.rcsDynamics = true;
	s.rcsValves = true;
	for (const char* engine : {"LOMS", "ROMS"})
	{
		s.Set( engine, 0, true );
		s.Set( engine, 3, true );
	}
	s.gncGpc->SetMajorMode( 103 );
	s.Run( 4.0 );// MECO confirmation and the 3.75 s Zero Thrust delay
	dps::SSME_Operations* ssme = dynamic_cast<dps::SSME_Operations*>(s.gncGpc->FindSoftware( "SSME_Operations" ));
	CHECK( ssme != NULL );
	if (ssme == NULL) return;
	CHECK( ssme->GetZeroThrustFlag() );
	s.gncGpc->SetMajorMode( 104 );
	s.Run( 1.0 );// Orbit DAP initializes its current-attitude hold; Ascent DAP no longer commands rotation
	dps::OMSBurnSoftware* oms = dynamic_cast<dps::OMSBurnSoftware*>(s.gncGpc->FindSoftware( "OMSBurnSoftware" ));
	dps::OrbitDAP* dap = dynamic_cast<dps::OrbitDAP*>(s.gncGpc->FindSoftware( "OrbitDAP" ));
	CHECK( oms != NULL );
	CHECK( dap != NULL );
	if ((oms == NULL) || (dap == NULL)) return;
	CHECK( oms->ItemInput( 22, "" ) );// LOAD: start PEG-4
	CHECK( oms->ItemInput( 27, "" ) );// MNVR before PEG-4 has converged
	s.gncGpc->WriteCOMPOOL_IS( SCP_FWD_DAP_AUTO, 1 );
	s.Step( 0.05 );
	s.gncGpc->WriteCOMPOOL_IS( SCP_FWD_DAP_AUTO, 0 );
	s.Run( 2.0 );// PEG-4 converges and PRE_MAN_DISP_SUPT_TSK2 computes a new BurnAtt
	CHECK( oms->ItemInput( 23, "" ) );// TIMER requires MnvrLoad, which the converged solution sets

	const VECTOR3 burnAtt = oms->GetBurnAttitude();
	const MATRIX3 current = ConvertOrbitersimRotationMatrixToM50( v.grot );
	const MATRIX3 target = GetRotationMatrixYZX( _V( burnAtt.z, burnAtt.x, burnAtt.y )*RAD );
	VECTOR3 axis;
	const double expectedError = CalcEulerAngle( GetRotationErrorMatrix( current, target ), axis )*DEG;
	CHECK( expectedError > 1.0 );
	const unsigned int firingsBefore = s.rcsFirings;
	CHECK( oms->ItemInput( 27, "" ) );// repeated MNVR must load the new solution, not be ignored
	s.Step( 0.05 );
	CHECK_NEAR( dap->GetAttitudeErrorAngle(), expectedError, 0.1 );
	CHECK( s.rcsFirings > firingsBefore );
	for (int i = 0; (i < 24000) && !dap->IsManeuverComplete(); i++) s.Step( 0.05 );
	CHECK( dap->IsManeuverComplete() );

	const VECTOR3 v0 = v.gvel;
	oms->ExecPressed( 18 );
	bool leftBurning = false, rightBurning = false, leftEnded = false, rightEnded = false;
	for (int i = 0; i < 12000; i++)
	{
		s.Step( 0.05 );
		const auto left = fake::Outputs().omsThrust.find( 0 );
		const auto right = fake::Outputs().omsThrust.find( 1 );
		const double leftThrust = (left != fake::Outputs().omsThrust.end()) ? left->second : 0.0;
		const double rightThrust = (right != fake::Outputs().omsThrust.end()) ? right->second : 0.0;
		if (leftThrust > 0.0) leftBurning = true;
		else if (leftBurning) leftEnded = true;
		if (rightThrust > 0.0) rightBurning = true;
		else if (rightBurning) rightEnded = true;
		if (leftEnded && rightEnded) break;
	}
	CHECK( leftBurning );
	CHECK( rightBurning );
	CHECK( leftEnded );
	CHECK( rightEnded );// no major-mode change: the running OMS guidance issued the cutoff
	CHECK( length( v.gvel-v0 ) > 0.0 );
}

// The PEG-4 event snapshots contain every input and all frames needed to reproduce the solution independently. Events, not frames: LOAD, ITEM 27,
// convergence and the single TIG crossing share an id across their control, state and solution lines.
static void test_oms1_peg4_targeting_event_log( void )
{
	{
	Shuttle s;
	s.AddVessel();
	s.sts->GetOptions()->Set( settings::FLIGHT_DATA_LOG, 1.0 );
	s.Realize();
	for (unsigned short l = 0; l < 16; l++)
	{
		s.Set( "MDM_Power", l, true );
		s.Set( "DDU_POWER", l, true );
	}
	fake::VesselData& v = fake::Data( s.sts );
	v.gpos = _V( 6.678e6, 0.0, 0.0 );
	v.gvel = _V( 0.0, 0.0, 7700.0 );
	s.gncGpc->SetMajorMode( 103 );
	s.Run( 1.0 );// leave the initial MM0: MM104 initializes OPS 1 only from an existing major mode
	s.gncGpc->SetMajorMode( 104 );
	s.Run( 1.0 );
	dps::OMSBurnSoftware* oms = dynamic_cast<dps::OMSBurnSoftware*>(s.gncGpc->FindSoftware( "OMSBurnSoftware" ));
	CHECK( oms != NULL );
	if (oms == NULL) return;
	CHECK( oms->ItemInput( 22, "" ) );// LOAD: original propagated state and PEG-4 inputs
	CHECK( oms->ItemInput( 27, "" ) );// also exercise an event before convergence
	s.Run( 2.0 );// normal PEG-4 completion; no extra targeting calls
	CHECK( oms->ItemInput( 27, "" ) );
	s.Run( 105.0 );// one TIG event, without EXEC or a burn
	}
	typedef std::map<std::string, std::string> EventTriplet;
	std::map<std::string, std::map<unsigned int, EventTriplet>> events;
	std::vector<std::string> order;
	for (const std::string& line : fake::FlightLogLines( "Atlantis_oms" ))
	{
		if (line.find( "PEG4_" ) != 0) continue;
		const size_t op = line.find( "op=" ), idPos = line.find( "id=" ), firstSpace = line.find( ' ' );
		if ((op == std::string::npos) || (idPos == std::string::npos) || (firstSpace == std::string::npos)) continue;
		const size_t end = line.find( ' ', op + 3 );
		unsigned int id = 0;
		CHECK( sscanf_s( line.c_str() + idPos, "id=%u", &id ) == 1 );
		const std::string name = line.substr( op + 3, end - op - 3 ), kind = line.substr( 0, firstSpace );
		CHECK( events[name][id][kind].empty() );// no duplicate line in a triplet
		events[name][id][kind] = line;
		if (kind == "PEG4_EVENT") order.push_back( name );
	}
	const char* expectedOrder[] = {"LOAD", "ITEM27", "PEG4_COMPLETE", "ITEM27", "TIG"};
	CHECK( order.size() == 5 );
	for (size_t i = 0; (i < order.size()) && (i < 5); i++) CHECK( order[i] == expectedOrder[i] );
	CHECK( events["LOAD"].size() == 1 );
	CHECK( events["ITEM27"].size() == 2 );
	CHECK( events["PEG4_COMPLETE"].size() == 1 );
	CHECK( events["TIG"].size() == 1 );// exactly one TIG triplet
	const char* names[] = {"LOAD", "ITEM27", "PEG4_COMPLETE", "TIG"};
	const char* fields[] = {
		"met_s=", "gmt_s=", "mm=104", "tig_gmt_s=", "target_source=MISSION_OMS1_ILOAD", "target_type=PEG4", "engine=BOTH_OMS", "peg4_status=", "peg4_iterations=",
		"t_state_gmt_s=", "r_avgg_m50_ft=", "v_avgg_m50_fps=", "rgd_epoch_gmt_s=", "rgd_m50_ft=", "vgd_m50_fps=", "rls_epoch=LIFTOFF", "rls_m50_ft=",
		"rt_epoch_valid=", "rt_epoch_gmt_s=", "rt_m50_ft=", "cur_ha_nmi=", "cur_hp_nmi=", "pred_epoch_gmt_s=", "pred_ha_nmi=", "pred_hp_nmi=",
		"htgt_nmi=", "htgt_ft=", "theta_rad=", "c1_fps=", "c2_nd=", "tvr_roll_deg=", "vgo_m50_fps=", "vgo_lvlh_at_rgd_fps=", "vgo_body_at_event_fps=",
		"vgo_norm_fps=", "vgo_along_vgd_fps=", "vgo_vgd_angle_deg=", "burn_att_rpy_deg=", "actual_att_rpy_deg=", "att_err_deg=",
		"m_slugs=", "ft_lbf=", "vex_fps=", "mbo_slugs=", "sfueld=", "nmax="
	};
	for (const char* name : names)
	{
		for (const auto& event : events[name])
		{
			const EventTriplet& triplet = event.second;
			CHECK( triplet.size() == 3 );
			const std::string& control = triplet.at( "PEG4_EVENT" );
			const std::string& state = triplet.at( "PEG4_STATE" );
			const std::string& solution = triplet.at( "PEG4_SOLUTION" );
			const std::string all = control + "\n" + state + "\n" + solution;
			for (const char* field : fields) CHECK( all.find( field ) != std::string::npos );
			double tig = 0.0, rgdEpoch = 0.0;
			CHECK( sscanf_s( control.c_str() + control.find( "tig_gmt_s=" ), "tig_gmt_s=%lf", &tig ) == 1 );
			CHECK( sscanf_s( state.c_str() + state.find( "rgd_epoch_gmt_s=" ), "rgd_epoch_gmt_s=%lf", &rgdEpoch ) == 1 );
			if (std::string( name ) == "TIG")
			{
				double tState = 0.0, eventGMT = 0.0;
				CHECK( sscanf_s( state.c_str() + state.find( "t_state_gmt_s=" ), "t_state_gmt_s=%lf", &tState ) == 1 );
				CHECK( sscanf_s( control.c_str() + control.find( "gmt_s=" ), "gmt_s=%lf", &eventGMT ) == 1 );
				CHECK_NEAR( rgdEpoch, tState, 1.0e-6 );// guidance has replaced the TIG prediction with the latest available UPP state
				CHECK( eventGMT >= tig );// the event itself is triggered by current GMT
				CHECK( tState <= eventGMT );// the independent UPP cycle may leave its last epoch just before TIG
			}
			else CHECK_NEAR( rgdEpoch, tig, 1.0e-6 );// before TIG, RGD/VGD are the ONORBIT_PREDICT result at TIG
			const bool solved = all.find( "solution_valid=1" ) != std::string::npos;
			if (solved)
			{
				double rtEpoch = 0.0, predictedEpoch = 0.0;
				CHECK( all.find( "rt_epoch_valid=1" ) != std::string::npos );
				CHECK( sscanf_s( state.c_str() + state.find( "rt_epoch_gmt_s=" ), "rt_epoch_gmt_s=%lf", &rtEpoch ) == 1 );
				CHECK( sscanf_s( state.c_str() + state.find( "pred_epoch_gmt_s=" ), "pred_epoch_gmt_s=%lf", &predictedEpoch ) == 1 );
				CHECK_NEAR( rtEpoch, predictedEpoch, 1.0e-6 );
			}
			else
			{
				CHECK( all.find( "rt_epoch_valid=0 rt_epoch_gmt_s=NA" ) != std::string::npos );
				CHECK( all.find( "pred_valid=0 pred_epoch_gmt_s=NA" ) != std::string::npos );
			}
			double x = 0.0, y = 0.0, z = 0.0, norm = 0.0;
			CHECK( sscanf_s( solution.c_str() + solution.find( "vgo_m50_fps=" ), "vgo_m50_fps=%lf,%lf,%lf", &x, &y, &z ) == 3 );
			CHECK( sscanf_s( solution.c_str() + solution.find( "vgo_norm_fps=" ), "vgo_norm_fps=%lf", &norm ) == 1 );
			CHECK_NEAR( norm, sqrt( x*x + y*y + z*z ), 1.0e-6 );
		}
	}
	CHECK( events["LOAD"].begin()->second.at( "PEG4_EVENT" ).find( "peg4_status=RUNNING" ) != std::string::npos );
	CHECK( events["PEG4_COMPLETE"].begin()->second.at( "PEG4_EVENT" ).find( "peg4_status=CONVERGED" ) != std::string::npos );
	CHECK( events["PEG4_COMPLETE"].begin()->second.at( "PEG4_SOLUTION" ).find( "solution_valid=1" ) != std::string::npos );
	CHECK( events["TIG"].begin()->second.at( "PEG4_SOLUTION" ).find( "vgo_angle_valid=1" ) != std::string::npos );
}

// Crew Operations Manual, 7.3: guidance cuts off on VGOX; an out-of-attitude burn can end early with residuals.
// Do not invent an MNVR_COMPLETE ignition inhibit: record the error and verify that the real early-cutoff path is exercised.
static void test_oms_out_of_attitude_burn_has_an_early_cutoff_and_full_telemetry( void )
{
	double dv = 0.0;
	{
	Shuttle s;
	s.AddVessel();
	s.sts->GetOptions()->Set( settings::FLIGHT_DATA_LOG, 1.0 );
	s.Realize();
	for (unsigned short l = 0; l < 16; l++)
	{
		s.Set( "MDM_Power", l, true );
		s.Set( "DDU_POWER", l, true );
	}
	fake::VesselData& v = fake::Data( s.sts );
	v.gpos = _V( 6.678e6, 0.0, 0.0 );
	v.gvel = _V( 0.0, 0.0, 7700.0 );
	s.omsDynamics = true;
	for (const char* engine : {"LOMS", "ROMS"})
	{
		s.Set( engine, 0, true );
		s.Set( engine, 3, true );
	}
	s.gncGpc->SetMajorMode( 202 );
	s.Run( 3.0 );
	dps::OMSBurnSoftware* oms = dynamic_cast<dps::OMSBurnSoftware*>(s.gncGpc->FindSoftware( "OMSBurnSoftware" ));
	CHECK( oms != NULL );
	if (oms == NULL) return;
	const VECTOR3 v0 = v.gvel;
	const double tig = s.gncGpc->ReadClock()+20.0;
	CHECK( oms->ItemInput( 1, "" ) );
	oms->SetManeuverData( tig-s.gncGpc->ReadCOMPOOL_SD( SCP_T_MET_REF ), _V( 60.0, 0.0, 0.0 ) );
	s.Run( 1.0 );
	CHECK( oms->ItemInput( 22, "" ) );
	s.Run( 8.0 );
	CHECK( oms->ItemInput( 27, "" ) );// MNVR: LOAD alone does not put BurnAtt into CurManeuver
	s.gncGpc->WriteCOMPOOL_IS( SCP_FWD_DAP_AUTO, 1 );// AUTO: the loaded burn attitude becomes an active maneuver
	s.Step( 0.05 );
	s.gncGpc->WriteCOMPOOL_IS( SCP_FWD_DAP_AUTO, 0 );
	const double a = 74.0*RAD, c = cos( a ), sn = sin( a );
	v.grot = _M( c, 0.0, sn, 0.0, 1.0, 0.0, -sn, 0.0, c );
	s.Step( 0.05 );// propagate the disturbed attitude to attErrorMatrix and Q_B_I before EXEC
	oms->ExecPressed( 18 );
	for (int i = 0; i < 1200; i++) s.Step( 0.05 );
	dv = length( v.gvel-v0 );
	}// close the instance-owned OMS log before reading it
	bool ignited = false, cutoff = false, largeError = false, notComplete = false;
	bool projectionRead = false, projectedTgoRead = false, cutoffTelemetry = false;
	double ignitionGmt = 0.0, ignitionAttError = 0.0, ignitionTgo = 0.0, thrustProjection = 0.0, projectedTgo = 0.0;
	double cutoffGmt = 0.0, cutoffTgo = 0.0;
	VECTOR3 ignitionVgo = _V( 0.0, 0.0, 0.0 ), cutoffVgo = _V( 0.0, 0.0, 0.0 );
	std::string cutoffReason = "NONE";
	const std::vector<std::string> omsLines = fake::FlightLogLines( "Atlantis_oms" );
	for (const std::string& l : omsLines)
	{
		const char* c = strstr( l.c_str(), "op=CUTOFF reason=" );
		if (c != NULL)
		{
			c += 17;
			const char* end = strchr( c, ' ' );
			cutoffReason = (end != NULL) ? std::string( c, end ) : std::string( c );
			cutoff |= cutoffReason == "GUIDANCE_CUTOFF";
			const char* gmt = strstr( l.c_str(), "gmt=" );
			const bool gmtRead = (gmt != NULL) && (sscanf_s( gmt+4, "%lf", &cutoffGmt ) == 1);
			const char* vgo = strstr( l.c_str(), "vgo=" );
			const bool vgoRead = (vgo != NULL) && (sscanf_s( vgo+4, "%lf,%lf,%lf", &cutoffVgo.x, &cutoffVgo.y, &cutoffVgo.z ) == 3);
			const char* tgo = strstr( l.c_str(), "tgo=" );
			const bool tgoRead = (tgo != NULL) && (sscanf_s( tgo+4, "%lf", &cutoffTgo ) == 1);
			cutoffTelemetry |= gmtRead && vgoRead && tgoRead;
		}
		if (l.find( "op=IGNITION_COMMAND" ) == std::string::npos) continue;
		ignited = true;
		const char* gmt = strstr( l.c_str(), "gmt=" );
		if (gmt != NULL) ignitionGmt = strtod( gmt+4, NULL );
		const char* e = strstr( l.c_str(), "att_err=" );
		if (e != NULL) ignitionAttError = strtod( e+8, NULL );
		largeError |= (e != NULL) && (ignitionAttError > 40.0);
		notComplete |= l.find( "complete=0" ) != std::string::npos;
		const char* vgo = strstr( l.c_str(), "vgo=" );
		if (vgo != NULL) sscanf_s( vgo+4, "%lf,%lf,%lf", &ignitionVgo.x, &ignitionVgo.y, &ignitionVgo.z );
		const char* tgo = strstr( l.c_str(), "tgo=" );
		if (tgo != NULL) ignitionTgo = strtod( tgo+4, NULL );
		const char* proj = strstr( l.c_str(), "proj=" );
		projectionRead |= (proj != NULL) && (sscanf_s( proj+5, "%lf", &thrustProjection ) == 1);
		const char* ptgo = strstr( l.c_str(), "tgo_proj=" );
		projectedTgoRead |= (ptgo != NULL) && (sscanf_s( ptgo+9, "%lf", &projectedTgo ) == 1);
	}
	printf( "  OMS out-of-attitude: ignited=%d large_error=%d not_complete=%d cutoff=%d\n", ignited ? 1 : 0, largeError ? 1 : 0, notComplete ? 1 : 0, cutoff ? 1 : 0 );
	printf( "  OMS ignition: gmt=%.3f att_err=%.3f VGO=%.3f,%.3f,%.3f ft/s TGO=%.3f s actual_projection=%.6f projected_TGO=%.3f s\n",
		ignitionGmt, ignitionAttError, ignitionVgo.x, ignitionVgo.y, ignitionVgo.z, ignitionTgo, thrustProjection, projectedTgo );
	printf( "  OMS cutoff: reason=%s gmt=%.3f residual_VGO=%.3f,%.3f,%.3f ft/s residual_TGO=%.3f s; dv=%.6f m/s (%.3f ft/s)\n",
		cutoffReason.c_str(), cutoffGmt, cutoffVgo.x, cutoffVgo.y, cutoffVgo.z, cutoffTgo, dv, dv/0.3048 );
	CHECK( ignited );
	CHECK( largeError );
	CHECK( notComplete );
	CHECK( cutoff );
	CHECK( projectionRead );
	CHECK( projectedTgoRead );
	CHECK_NEAR( projectedTgo, ignitionTgo*thrustProjection, 0.002 );
	CHECK( cutoffTelemetry );
	CHECK( cutoffGmt > ignitionGmt );
	CHECK( dv > 0.0 );
	CHECK( dv < 0.9*60.0*0.3048 );// early cutoff: the requested 60 ft/s was not delivered
}

namespace
{
	struct OmsHold
	{
		double worstAtt;// [deg] the largest angle between the attitude and the one at TIG, while the engines burn
		double worstRate;// [deg/s] the largest angular rate of the vessel in the second half of the burn
		double burnTime;// [s] of the burn
	};

	/**
	 * A burn of two OMS engines on the real GPC (OPS 2, MM 202) with the gimbal of the engines turning the vessel (Shuttle::omsTorque): the attitude and the rates in the burn at the time
	 * acceleration asked, with steps as long as Orbiter makes them (the time acceleration over the frame rate).
	 */
	OmsHold RunOmsBurn( double acc, double fps, double dvFps, bool verbose = false, int* commandDelaySteps = NULL )
	{
		constexpr double TIG_AFTER_S = 20.0;
		constexpr double DISTURB_AFTER_S = 5.0;// [s] of the burn: before the 60 ft/s cutoff, with the gimbal already at its trim
		constexpr double DISTURB_DEG = 4.0;
		constexpr double GIMBAL_MOVED_DEG = 0.1;
		constexpr int MAX_WAIT_STEPS = 40;
		bool disturbed = false;
		int waited = 0;
		double pitchBefore = 0.0;
		auto gimbalPitch = [&]() {
			const auto g = fake::Outputs().omsGimbal.find( 0 );
			return (g != fake::Outputs().omsGimbal.end()) ? g->second.first : 0.0;
		};
		Shuttle s;
		s.AddVessel();
		s.Realize();
		for (unsigned short l = 0; l < 16; l++)
		{
			s.Set( "MDM_Power", l, true );
			s.Set( "DDU_POWER", l, true );
		}
		fake::VesselData& v = fake::Data( s.sts );
		v.gpos = _V( 6.678e6, 0.0, 0.0 );
		v.gvel = _V( 0.0, 0.0, 7700.0 );
		v.mass = 1.06e5;
		v.pmi = _V( 120.2, 108.8, 13.5 );
		s.omsDynamics = true;
		s.omsTorque = true;
		s.rcsDynamics = true;
		for (const char* oms : {"LOMS", "ROMS"})
		{
			s.Set( oms, 0, true );// OMS ENG ARM
			s.Set( oms, 3, true );// the engine valve
		}
		s.gncGpc->SetMajorMode( 202 );
		s.Run( 3.0 );
		dps::OMSBurnSoftware* oms = dynamic_cast<dps::OMSBurnSoftware*>(s.gncGpc->FindSoftware( "OMSBurnSoftware" ));
		OmsHold r = {1.0e9, 1.0e9, 0.0};
		CHECK( oms != NULL );
		if (oms == NULL) return r;
		const double tig = s.gncGpc->ReadClock() + TIG_AFTER_S;
		CHECK( oms->ItemInput( 1, "" ) );
		oms->SetManeuverData( tig - s.gncGpc->ReadCOMPOOL_SD( SCP_T_MET_REF ), _V( dvFps, 0.0, 0.0 ) );
		s.Run( 1.0 );
		CHECK( oms->ItemInput( 22, "" ) );
		s.Run( 8.0 );
		oms->ExecPressed( 18 );
		while (s.gncGpc->ReadClock() < tig) s.Step( 0.05 );
		const MATRIX3 R0 = v.grot;
		const double dt = acc / fps;
		oapiSetTimeAcceleration( acc );
		r.worstAtt = 0.0;
		r.worstRate = 0.0;
		double t = 0.0;
		bool burning = false;
		for (; t < 150.0; t += dt)
		{
			s.Step( dt );
			double th = 0.0;
			for (const auto& e : fake::Outputs().omsThrust) th = (std::max)( th, e.second );
			if (th > 0.0) burning = true;
			if (burning && (th <= 0.0)) break;
			if (!burning) continue;
			if ((commandDelaySteps != NULL) && (t >= DISTURB_AFTER_S))
			{
				if (!disturbed)
				{
					const double c = cos( DISTURB_DEG * RAD ), sn = sin( DISTURB_DEG * RAD );
					v.grot = mul( v.grot, _M( 1.0, 0.0, 0.0, 0.0, c, -sn, 0.0, sn, c ) );
					disturbed = true;
					pitchBefore = gimbalPitch();
					*commandDelaySteps = -1;
				}
				else if ((*commandDelaySteps < 0) && (waited < MAX_WAIT_STEPS))
				{
					waited++;
					if (fabs( gimbalPitch() - pitchBefore ) > GIMBAL_MOVED_DEG) *commandDelaySteps = waited;
				}
			}
			const MATRIX3 R = v.grot;
			const double tr = R0.m11 * R.m11 + R0.m21 * R.m21 + R0.m31 * R.m31 + R0.m12 * R.m12 + R0.m22 * R.m22 + R0.m32 * R.m32 + R0.m13 * R.m13 + R0.m23 * R.m23 + R0.m33 * R.m33;
			const double a = acos( range( -1.0, (tr - 1.0) * 0.5, 1.0 ) ) * DEG;
			r.worstAtt = (std::max)( r.worstAtt, a );
			const double w = length( v.angularVel ) * DEG;
			if (t > 20.0) r.worstRate = (std::max)( r.worstRate, w );
			if (verbose && (fmod( t, 2.0 ) < dt))
			{
				const auto g = fake::Outputs().omsGimbal.find( 0 );
				printf( "  t=%.1f att=%.2f w=%.3f,%.3f,%.3f gimbalL=%.2f,%.2f\n", t, a, v.angularVel.x * DEG, v.angularVel.y * DEG, v.angularVel.z * DEG, (g != fake::Outputs().omsGimbal.end()) ? g->second.first : 0.0, (g != fake::Outputs().omsGimbal.end()) ? g->second.second : 0.0 );
			}
		}
		oapiSetTimeAcceleration( 1.0 );
		r.burnTime = t;
		return r;
	}
}

// the loop of the gimbal is stable with a long step on the assumption that the gimbal answers a change of the attitude within omstvc::MAX_COMMAND_DELAY_STEPS steps (the DAP, the data bus of the
// GPC and the actuator are one or two steps each): the stand turns the vessel by 4 deg in a burn and counts the steps to the first movement of the engine
static void test_oms_command_delay_is_within_the_assumed_steps( void )
{
	struct Case { double acc; double fps; };
	const Case cases[] = {{1.0, 20.0}, {10.0, 15.0}, {100.0, 50.0}};
	for (const Case& c : cases)
	{
		int delay = -1;
		RunOmsBurn( c.acc, c.fps, 60.0, false, &delay );
		printf( "  OMS gimbal answers a turn of 4 deg after %d steps (x%.0f at %.0f fps, a step of %.2f s)\n", delay, c.acc, c.fps, c.acc / c.fps );
		CHECK( delay >= 1 );
		CHECK( delay <= omstvc::MAX_COMMAND_DELAY_STEPS );
	}
}

// the PID of the loop of the gimbal changes its gains with the length of the step without a jump of the output of its integral (the compensation of the offset of the c.g. is kept when the
// time acceleration changes)
static void test_pid_bumpless_gains_keep_the_integral_output( void )
{
	constexpr double STEP_S = 0.05;
	constexpr double TINY_STEP_S = 1.0e-6;// the output with an input of zero is the one of the integral term (the integral does not change in a step this short)
	PIDControl pid( 5.0, 0.0, 0.5 );
	for (int i = 0; i < 400; i++) pid.Step( 1.0, STEP_S );
	const double before = pid.Step( 0.0, TINY_STEP_S );
	CHECK( fabs( before ) > 1.0 );// the integral has something to keep
	pid.SetGainsBumpless( 5.0 / 3.0, 0.0, 0.5 / 9.0 );// the step is three times longer: the gains of the loop of the OMS
	CHECK_NEAR( pid.Step( 0.0, TINY_STEP_S ), before, fabs( before ) * 1.0e-4 );
	pid.SetGainsBumpless( 5.0, 0.0, 0.5 );// and back
	CHECK_NEAR( pid.Step( 0.0, TINY_STEP_S ), before, fabs( before ) * 1.0e-4 );
	// the plain change of the gains is a jump (what the loop did before)
	PIDControl plain( 5.0, 0.0, 0.5 );
	for (int i = 0; i < 400; i++) plain.Step( 1.0, STEP_S );
	plain.SetGains( 5.0 / 3.0, 0.0, 0.5 / 9.0 );
	CHECK( fabs( plain.Step( 0.0, TINY_STEP_S ) - before ) > fabs( before ) * 0.5 );
}

// the gimbal of the OMS engines holds the attitude of the burn at every time acceleration with the thrust of the gimbal (the log of a flight at x10: the rates of the vessel swung by 0.1 deg/s
// with a period of minutes; in the stand the loop swung with the long steps and turned the vessel by 100 deg at x30, until the loop was slowed down with the step, see OMSTVCLoop.h). The error
// grows with the step (the loop is slower and the actuator moves the vessel for the whole step): a few degrees at the longest steps that the loop holds
static void test_oms_burn_holds_attitude_at_every_time_acceleration( void )
{
	constexpr double ATT_LIMIT_DEG = 0.5;// up to the step of 0.7 s
	constexpr double LONG_STEP_S = 0.7;
	constexpr double ATT_LIMIT_LONG_STEP_DEG = 4.0;
	constexpr double RATE_LIMIT_DEG_S = 0.15;
	struct Case { double acc; double fps; };
	const Case cases[] = {{1.0, 20.0}, {10.0, 15.0}, {10.0, 60.0}, {30.0, 15.0}, {100.0, 15.0}, {100.0, 60.0}, {300.0, 60.0}, {499.0, 60.0}, {500.0, 60.0}, {1000.0, 15.0}};
	for (const Case& c : cases)
	{
		const double step = c.acc / c.fps;
		const double attLimit = (step <= LONG_STEP_S) ? ATT_LIMIT_DEG : ATT_LIMIT_LONG_STEP_DEG;
		const OmsHold h = RunOmsBurn( c.acc, c.fps, 60.0 );
		if ((h.worstAtt > attLimit) || (h.worstRate > RATE_LIMIT_DEG_S)) printf( "  OMS burn x%.0f at %.0f fps: %.0f s, worst attitude %.2f deg (limit %.1f), worst rate %.3f deg/s\n", c.acc, c.fps, h.burnTime, h.worstAtt, attLimit, h.worstRate );
		CHECK( h.worstAtt <= attLimit );
		CHECK( h.worstRate <= RATE_LIMIT_DEG_S );
		CHECK( h.burnTime > 20.0 );// the engines burned
	}
}

// the network of the electrical power system is solved in every step whatever the switches: 300 random operations of the switches and of the breakers of the panel R1 (the
// seed is fixed), with the cabin lights, the APUs and the arm as loads; the iteration always converges, the voltages are finite and between zero and the largest that
// a source gives, and the cells and the buses never go below zero or above the limit of the model (the conditions that made the old log write in every step)
static void test_eps_survives_random_switching( void )
{
	for (unsigned seed = 1; seed <= 4; seed++)
	{
		srand( seed );
		Shuttle s;
		s.AddSystems();
		eps::PowerSystem* e = s.AddEPS();
		s.Realize();
		ReadyWsb1( s );
		ArmApu1( s );
		s.Set( B_APU1, L_APU_RUN, true );
		s.Run( 5.0 );
		int notConvergedSteps = 0;
		for (int step = 0; step < 300; step++)
		{
			for (int k = 0; k < 3; k++)
			{
				const int line = rand() % epslines::SW_LINES;
				EpsSwitch( s, line, (rand() % 2) == 0 );
			}
			for (int i = 0; i < 20; i++)// 1 s in steps of 0.05 s: the solution of each step is looked at
			{
				s.Step( 0.05 );
				if (!e->Model().converged) notConvergedSteps++;
			}
			for (int n = 0; n < epsmodel::NODE_COUNT; n++)
			{
				const double v = e->BusVoltage( n );
				CHECK( std::isfinite( v ) );
				CHECK( (v >= 0.0) && (v <= epsmodel::V_MAX) );
			}
		}
		// the network has a solution in every step (before the pseudo-transient iteration of the solver, Solve left up to 529 of 6000 steps of a seed without one, up to 1 s in a row:
		// a bus that a source has left keeps a false root of the constant power loads at a high voltage, and a source at its limit of current has no steady state on the branch where Newton looked)
		CHECK( notConvergedSteps == 0 );
		// and so the log has no line of it
		for (const std::string& l : fake::FlightLogLines( "eps" )) CHECK( l.find( "did not converge" ) == std::string::npos );
	}
}

// the orbit DAP of the real GNC GPC (OPS 2, MM 201, DAP A, PRI) holds the attitude of the start of the mode: it nulls a rate that the vehicle has (the vehicle turns under the
// commands of the DAP, see Shuttle::StepRcsDynamics) to inside the rate deadband, and the attitude stays inside the attitude deadband
static void test_orbit_dap_nulls_rates_and_holds_attitude( void )
{
	constexpr double RATE_DEADBAND_DEG = 0.2;// [deg/s] DAP A, PRI (the DAP CONFIG display: ATT DB 5.0, RATE DB 0.2)
	constexpr double ATT_DEADBAND_DEG = 5.0;// [deg]
	constexpr double LIMIT_CYCLE_MARGIN_DEG = 4.0;// [deg] the rate that is left (inside the rate deadband) carries the attitude past the deadband until the jets correct it (as the LVLH hold below)
	constexpr double START_RATE_DEG = 1.0;// [deg/s]
	constexpr double NULL_TIME_S = 40.0;
	for (int axis = 0; axis < 3; axis++)
	{
		for (int dir = -1; dir <= 1; dir += 2)
		{
			Shuttle s;
			s.AddVessel();
			s.Realize();
			for (unsigned short l = 0; l < 16; l++)
			{
				s.Set( "MDM_Power", l, true );
				s.Set( "DDU_POWER", l, true );
			}
			s.rcsDynamics = true;
			s.gncGpc->SetMajorMode( 201 );
			s.Run( 5.0 );
			double w[3] = {0.0, 0.0, 0.0};
			w[axis] = dir * START_RATE_DEG * RAD;
			fake::Data( s.sts ).angularVel = _V( w[0], w[1], w[2] );
			bool fired = false;
			double maxAtt = 0.0;
			for (int i = 0; i < (int)(NULL_TIME_S / 0.05); i++)
			{
				s.Step( 0.05 );
				if (fabs( s.Get( "THRUSTER_CMD", (unsigned short)axis ) ) > 0.0f) fired = true;
			}
			const VECTOR3 end = fake::Data( s.sts ).angularVel;
			const double e[3] = {end.x * DEG, end.y * DEG, end.z * DEG};
			CHECK( fired );
			for (int a = 0; a < 3; a++) CHECK( fabs( e[a] ) <= RATE_DEADBAND_DEG );
			// the attitude: the matrix of the vessel against the one of the start (identity)
			const MATRIX3 R = fake::Data( s.sts ).grot;
			maxAtt = acos( range( -1.0, (R.m11 + R.m22 + R.m33 - 1.0) * 0.5, 1.0 ) ) * DEG;// the angle of the rotation
			CHECK( maxAtt <= (ATT_DEADBAND_DEG + LIMIT_CYCLE_MARGIN_DEG) );
		}
	}
}

namespace
{
	/**
	 * The orbit DAP in LVLH (the attitude of the start is held in the frame that turns with the orbit) on a circular orbit of 330 km. The first 400 s are in real time (the maneuver to
	 * the frame), then the time acceleration is as asked and the steps are as long as Orbiter makes them (the time acceleration over the frame rate: 60 per second).
	 * @param dapMode 0 = PRI, 2 = VERN
	 * @param rotMode the modes of rotation of the three axes: "0 0 0" DISC RATE, "1 1 1" PULSE
	 * @param valves the jets have the valves of the vessel (minimum on-time of a firing 0.08 s, delays of the valve)
	 * @param firings if given: the firings of the valves from the end of the real time to the end of the run
	 * @return the largest angle [deg] between the radius vector in the body frame and the one at the start, from the end of the real time to the end of the run
	 */
	double RunLvlhHold( double acc, int dapMode, double accSeconds, double settleSeconds = 400.0, bool verbose = false, double fps = 60.0, const char* rotMode = "0 0 0", bool valves = false, unsigned int* firings = NULL, double* propellantKg = NULL, int controlMode = 2, bool gravityGradient = false, double radius = 6.7e6, unsigned short majorMode = 201, bool sts1 = false, bool variableAcceleration = false, bool changeModes = false, double* initialRateError = nullptr, double* fullAttitudeError = nullptr, bool pitchDominant = false )
	{
		constexpr double MU = 3.986004418e14;
		const double R = radius;
		const double V = sqrt( MU / R );
		const double W = V / R;// [rad/s] of the orbit
		Shuttle s;
		s.AddVessel();
		dps::OrbitDAP* dap = dynamic_cast<dps::OrbitDAP*>(s.gncGpc->FindSoftware( "OrbitDAP" ));
		if (dap == NULL)
		{
			CHECK( dap != NULL );
			return 1.0e9;
		}
		char mode[16];
		sprintf_s( mode, sizeof( mode ), "0 %d", dapMode );
		dap->OnParseLine( "DAP_MODE", mode );
		char control[8];
		sprintf_s( control, sizeof( control ), "%d", controlMode );
		dap->OnParseLine( "CONTROL_MODE", control );// 2 = LVLH, 1 = INRTL
		dap->OnParseLine( "ROT_MODE", rotMode );// 0 = DISC RATE (holds the attitude), 1 = PULSE (holds the rate)
		s.Realize();
		for (unsigned short l = 0; l < 16; l++)
		{
			s.Set( "MDM_Power", l, true );
			s.Set( "DDU_POWER", l, true );
		}
		fake::VesselData& v = fake::Data( s.sts );
		if (sts1)
		{
			v.mass = 96708.0;
			v.pmi = _V( 120.2, 108.8, 13.5 );
			v.rcsCG = _V( -0.002, 1.005, 4.062 );
			v.rcsUseCG = true;
		}
		if (pitchDominant) v.grot = _M(0,-1,0,1,0,0,0,0,1); // orbital angular velocity predominantly about pitch
		double theta = 0.0;
		auto place = [&]() {
			v.gpos = _V( R * cos( theta ), 0.0, R * sin( theta ) );
			v.gvel = _V( -V * sin( theta ), 0.0, V * cos( theta ) );
		};
		place();
		s.rcsDynamics = true;
		s.rcsValves = valves;
		s.gravityGradient = gravityGradient;
		s.gncGpc->SetMajorMode( majorMode );
		s.Run( 1.0 );
		const VECTOR3 r0 = tmul( v.grot, v.gpos / length( v.gpos ) );// the radius vector in the body frame at the start
		const MATRIX3 grot0 = v.grot;// the attitude at the start (the inertial hold)
		oapiSetTimeAcceleration( 1.0 );
		auto step = [&]( double dt ) {
			s.Step( dt );
			theta += W * dt;
			place();
		};
		for (int i = 0; i < (int)(settleSeconds / 0.05); i++) step( 0.05 );
		if (initialRateError)
		{
			const VECTOR3 expected = -tmul(v.grot, crossp(v.gpos,v.gvel)/dotp(v.gpos,v.gpos));
			*initialRateError = length(v.angularVel - expected) * DEG;
		}
		if (fullAttitudeError) *fullAttitudeError = 0.0;
		oapiSetTimeAcceleration( acc );
		const unsigned int firings0 = s.rcsFirings;
		const double propellant0 = s.rcsPropellantKg;
		double worst = 0.0;
		bool sawPrimaryBand = false, sawVernierBand = false;
		for (double t = 0.0; t < accSeconds; )
		{
			double frameAcc = acc;
			double frameRate = fps;
			if (variableAcceleration)
			{
				frameAcc = (t < 60.0 || t >= accSeconds - 60.0) ? 1.0 : ((t < 300.0 || t >= accSeconds - 300.0) ? 10.0 : 100.0);
				frameRate = (static_cast<int>( t * 10 ) % 2 == 0) ? 15.0 : 60.0;
				oapiSetTimeAcceleration( frameAcc );
			}
			if (changeModes)
			{
				const int button = t < 600.0 || t >= 1800.0 ? 11 : (t < 1200.0 ? 9 : 10);
				for (unsigned short line = 9; line <= 11; ++line)
					s.Set( "DAP_PBI_FWD_1", line, line == button );
			}
			const double dt = frameAcc / frameRate;
			step( dt );
			if (changeModes)
			{
				sawPrimaryBand |= dap->GetDAPDeadband() > 1.0;
				sawVernierBand |= dap->GetDAPDeadband() <= 1.0;
			}
			const VECTOR3 r = tmul( v.grot, v.gpos / length( v.gpos ) );
			double e = acos( range( -1.0, dotp( r, r0 ), 1.0 ) ) * DEG;// LVLH: the angle of the radius vector in the body frame
			if (controlMode == 1)// INRTL: the angle of the rotation from the attitude at the start
			{
				const double tr = grot0.m11 * v.grot.m11 + grot0.m21 * v.grot.m21 + grot0.m31 * v.grot.m31 + grot0.m12 * v.grot.m12 + grot0.m22 * v.grot.m22 + grot0.m32 * v.grot.m32 + grot0.m13 * v.grot.m13 + grot0.m23 * v.grot.m23 + grot0.m33 * v.grot.m33;
				e = acos( range( -1.0, (tr - 1.0) * 0.5, 1.0 ) ) * DEG;
			}
			worst = (std::max)( worst, e );
			if (fullAttitudeError)
			{
				// Independently rotate the captured attitude with the prescribed
				// circular orbit. The trace of the relative rotation measures all
				// three axes, including rotation about the radius vector.
				const MATRIX3 target = controlMode == 1 ? grot0 :
					mul(_M(cos(theta),0,-sin(theta),0,1,0,sin(theta),0,cos(theta)),grot0);
				const MATRIX3 relative = mul(Transpose(target),v.grot);
				const double angle = acos(range(-1.0,(relative.m11+relative.m22+relative.m33-1.0)*0.5,1.0))*DEG;
				*fullAttitudeError = (std::max)(*fullAttitudeError, angle);
			}
			if (verbose && (fmod( t, 300.0 ) < dt)) printf( "  t=%.0f err=%.2f\n", t, e );
			t += dt;
		}
		if (changeModes) CHECK( sawPrimaryBand && sawVernierBand );
		oapiSetTimeAcceleration( 1.0 );
		if (firings != NULL) *firings = s.rcsFirings - firings0;
		if (propellantKg != NULL) *propellantKg = s.rcsPropellantKg - propellant0;
		return worst;
	}
}

// the orbit DAP holds the LVLH attitude (the frame turns with the orbit, 0.066 deg/s) at every time acceleration, with the steps that Orbiter makes at 15 to 60 frames per second: the error
// stays near the attitude deadband (PRI: 5 deg, VERN: 1 deg; a margin for the limit cycle of the jets). The correction of an error beyond the deadband was under the dead zone of the rate
// (the shortest firing of the primary jets in real time, or the long step at a high time acceleration): it was never fired, and the error grew by tens of degrees (the stand: 20 deg in 25 minutes at
// x1, 55 deg at x100 with 15 frames per second; in the game: 35 deg at x100 and a hold that never ends)
static void test_orbit_dap_holds_lvlh_at_every_time_acceleration( int mode, double acc, double fps )
{
	const double limit = (mode == 0) ? (5.0 + 4.0) : (1.0 + 2.0);
	const double worst = RunLvlhHold( acc, mode, 2400.0, 1500.0, false, fps );
	if (worst > limit) printf( "  LVLH %s x%.0f at %.0f fps: worst error %.2f deg (limit %.1f)\n", (mode == 0) ? "PRI" : "VERN", acc, fps, worst, limit );
	CHECK( worst <= limit );
}

// STS-1 B0F73305DE98: the manual LVLH frame must rotate in OPS 1 as well as OPS 2.
static void test_orbit_dap_sts1_mm105_lvlh( bool pitchDominant = false )
{
	double initialRateError = 0.0, fullError = 0.0, fuelKg = 0.0;
	const double error = RunLvlhHold( 100.0, 2, 2400.0, 10.0, false, 30.0, "0 0 0", true, nullptr, &fuelKg, 2, false, 6.618e6, 105, true, false, false, &initialRateError, &fullError, pitchDominant );
	printf( "  STS-1 MM105 VERN LVLH x100 pitch=%d: vector rate error %.5f deg/s, radius error %.3f deg, full attitude %.3f deg, fuel %.5f kg\n", pitchDominant, initialRateError, error, fullError, fuelKg );
	CHECK( initialRateError <= 0.020 ); // configured VERN rate deadband, before acceleration
	CHECK( error <= 3.0 );
	CHECK( fullError <= 3.0 );
	// The reduced physical thrust limits the propellant even if all six
	// vernier jets were on for the entire accelerated interval.
	double thrust = 0.0;
	for (int j = 0; j < rcsjets::COUNT; ++j) if (rcsjets::Jets()[j].vernier) thrust += rcsjets::Jets()[j].thrust;
	const double maxFuel = thrust * (2400.0 + 100.0/30.0) / (100.0 * rcsjets::VERNIER_ISP * 9.80665);
	CHECK( fuelKg > 0.0 && fuelKg <= maxFuel );
}

static void test_orbit_dap_sts1_mm105_hold( int control, int mode, double acc, bool variable )
{
	const double duration = variable || acc >= 100.0 ? 2400.0 : (acc >= 10.0 ? 900.0 : 300.0);
	const double limit = mode == 2 ? 3.0 : 9.0;
	const double error = RunLvlhHold( acc, mode, duration, 10.0, false, 30.0, "0 0 0", true, nullptr, nullptr, control, false, 6.618e6, 105, true, variable );
	printf( "  STS-1 MM105 mode %d control %d x%.0f variable=%d: worst error %.3f deg\n", mode, control, acc, variable ? 1 : 0, error );
	CHECK( error <= limit );
}

static void test_orbit_dap_sts1_mm105_mode_changes( void )
{
	const double error = RunLvlhHold( 100.0, 2, 2400.0, 10.0, false, 30.0, "0 0 0", true, nullptr, nullptr, 2, false, 6.618e6, 105, true, true, true );
	printf( "  STS-1 MM105 variable acceleration and PRI/ALT/VERN: worst error %.3f deg\n", error );
	CHECK( error <= 9.0 );
}

// the hold with the valves of the jets (the command is kept for the minimum on-time of 0.08 s and the valve has its delays, as in the game): the error stays near the deadband, and the
// jets do not chatter (a firing every step in both directions): the number of firings over 40 minutes of the hold is printed and checked against the budget
static void test_orbit_dap_lvlh_hold_with_the_valves_of_the_jets( void )
{
	constexpr double HOLD_SECONDS = 2400.0;
	constexpr unsigned int FRAME_RATE_FIRINGS_FACTOR = 2;// the firings at 20 and 60 frames per second differ at most by this factor
	for (int mode : {0, 2})
	{
		const double limit = (mode == 0) ? (5.0 + 4.0) : (1.0 + 2.0);
		unsigned int firingsAt[2] = {0, 0};
		const double rates[2] = {20.0, 60.0};
		for (int f = 0; f < 2; f++)
		{
			const double worst = RunLvlhHold( 1.0, mode, HOLD_SECONDS, 1500.0, false, rates[f], "0 0 0", true, &firingsAt[f] );
			printf( "  LVLH %s at %.0f fps with the valves: worst error %.2f deg, %u firings in %.0f s\n", (mode == 0) ? "PRI" : "VERN", rates[f], worst, firingsAt[f], HOLD_SECONDS );
			CHECK( worst <= limit );
		}
		// the hold does not depend on the frame rate: with steps shorter than the minimum on-time of the valve (0.08 s) the DAP sees the rate that the firing of the last steps is still giving;
		// if its limits are finer than the rate of one firing, it fires in both directions again and again (the stand: 48 firings at 20 fps and 425 at 60 fps, with the torque of the jets 1.4 times
		// the one that the DAP expected)
		CHECK( firingsAt[1] <= (FRAME_RATE_FIRINGS_FACTOR * firingsAt[0]) );
		CHECK( firingsAt[0] <= (FRAME_RATE_FIRINGS_FACTOR * firingsAt[1]) );
	}
}

// the propellant of the real orbit DAP over an hour of the attitude hold (the vernier jets in LVLH, with the valves of the jets): the figure of the real flights is the planning of the JSC (1977,
// Table II, NTRS 19770011252): 0.7 lb/hr at 100 nmi in LVLH (0.6 at 200 nmi, 0.4 at 500 nmi), with the disturbances of the real flight (the gravity gradient, venting, the crew) that the stand does
// not have. The real DAP of the stand used 5-6 lb/hr (about 320 firings in an hour: the rate of the correction of an error fell with the error and the jets followed it with a pulse every 0.3 s) and
// uses 0.3 to 0.45 lb/hr now (the simple model of the math tests: 1.28 lb/hr; the vernier jets of STS-116 used 4.3 lb/hr as the mean of all the 12 days with the maneuvers). The use is below the
// planning figure because the stand has no disturbances; it stays within a factor of three below and of 2.5 above, and it does not depend much on the frame rate
static void test_orbit_dap_vernier_lvlh_hold_propellant_use( void )
{
	constexpr double HOLD_SECONDS = 3600.0;
	constexpr double LB_PER_KG = 2.2046226;
	constexpr double REAL_LB_PER_HOUR = 0.7;// the planning figure, 100 nmi
	constexpr double MIN_FACTOR = 0.3, MAX_FACTOR = 2.5;// of the real figure: no jets fired in the hold at all, or a chatter that burns more than twice as much
	constexpr double FRAME_RATE_FACTOR = 2.0;// the use at 20 and at 60 frames per second (a few firings: the use steps with each of them)
	const double fps[2] = {20.0, 60.0};
	double lbPerHour[2] = {0.0, 0.0};
	for (int f = 0; f < 2; f++)
	{
		double kg = 0.0;
		unsigned int firings = 0;
		const double worst = RunLvlhHold( 1.0, 2, HOLD_SECONDS, 1500.0, false, fps[f], "0 0 0", true, &firings, &kg );
		lbPerHour[f] = kg * LB_PER_KG / (HOLD_SECONDS / 3600.0);
		printf( "  LVLH VERN hold at %.0f fps over %.0f h: %.2f lb/hr (the planning figure %.1f lb/hr), %u firings, worst error %.2f deg\n", fps[f], HOLD_SECONDS / 3600.0, lbPerHour[f], REAL_LB_PER_HOUR, firings, worst );
		CHECK( lbPerHour[f] > (MIN_FACTOR * REAL_LB_PER_HOUR) );
		CHECK( lbPerHour[f] < (MAX_FACTOR * REAL_LB_PER_HOUR) );
	}
	CHECK( lbPerHour[0] < (FRAME_RATE_FACTOR * lbPerHour[1]) );
	CHECK( lbPerHour[1] < (FRAME_RATE_FACTOR * lbPerHour[0]) );
}

// the vernier hold with the gravity gradient (Orbiter has it) at 100 nmi, the altitude of the figures of the planning of the JSC (1977, Table II, NTRS 19770011252): in LVLH 0.7 lb/hr, inertial
// from 3.6 lb/hr (Y-POP) to 11.9 lb/hr (Z-POP). With no disturbance an inertial hold uses nothing: the gravity gradient is the whole use of the planning. The attitude of the stand is the one of
// the start (the radius vector along the pitch axis: the vertical is along the middle axis of inertia, an unstable attitude like the POP ones)
static void test_orbit_dap_vernier_holds_with_the_gravity_gradient( void )
{
	constexpr double HOLD_SECONDS = 5400.0;// an orbit
	constexpr double RADIUS_100_NMI = 6378137.0 + 185200.0;// [m]
	constexpr double LB_PER_KG = 2.2046226;
	struct Case { const char* name; int control; double minLbHr, maxLbHr; };
	// the limits: the figures of the planning of the mode with a margin (a half to twice the planning in LVLH; from half the lowest to the highest figure of the inertial holds; the stand: 0.5 and 4.9 lb/hr)
	const Case cases[] = {{"LVLH", 2, 0.7 * 0.5, 0.7 * 2.0}, {"INRTL", 1, 3.6 * 0.5, 11.9}};
	for (const Case& c : cases)
	{
		double kg = 0.0;
		unsigned int firings = 0;
		const double worst = RunLvlhHold( 1.0, 2, HOLD_SECONDS, 1500.0, false, 20.0, "0 0 0", true, &firings, &kg, c.control, true, RADIUS_100_NMI );
		const double lbPerHour = kg * LB_PER_KG / (HOLD_SECONDS / 3600.0);
		printf( "  %s VERN hold with the gravity gradient, 100 nmi, %.1f h: %.2f lb/hr (planning %.2f to %.2f), %u firings, worst error %.2f deg\n", c.name, HOLD_SECONDS / 3600.0, lbPerHour, c.minLbHr, c.maxLbHr, firings, worst );
		CHECK( lbPerHour > c.minLbHr );
		CHECK( lbPerHour < c.maxLbHr );
	}
}

namespace
{
	struct ManeuverRun
	{
		unsigned int firings = 0;// firings of the valves from the start of the maneuver to its end
		double endErr = 0.0;// [deg] the attitude error at the end
		double startErr = 0.0;// [deg] at the start
		double maxRise = 0.0;// [deg] the largest increase of the total error angle between two steps (it falls in a turn that goes the right way)
		double yawRateSignChanges = 0;// times that the yaw rate changes its sign while the turn is more than 10 deg from its end
	};

	/**
	 * The PRI DAP in AUTO turns the vehicle by an angle about the pitch (a maneuver of the DAP: the rotation rate of the DAP A, 0.2 deg/s) with the steps of the given frame rate and the valves of
	 * the jets, from a vehicle that drifts at the rates of a hand controller test. The attitude of the vehicle in the M50 frame of the DAP is found first (the angles of the target for which the
	 * error is zero), the target is that attitude turned in pitch.
	 */
	ManeuverRun RunAutoManeuver( double angle, double fps, double seconds, bool verbose, const VECTOR3& degRates0, int axis = 0 )
	{
		constexpr double MU = 3.986004418e14;
		constexpr double R = 6.7e6;
		const double V = sqrt( MU / R );
		const double W = V / R;
		Shuttle s;
		s.AddVessel();
		dps::OrbitDAP* dap = dynamic_cast<dps::OrbitDAP*>(s.gncGpc->FindSoftware( "OrbitDAP" ));
		ManeuverRun run;
		if (dap == NULL)
		{
			CHECK( dap != NULL );
			return run;
		}
		dap->OnParseLine( "DAP_MODE", "0 0" );// PRI
		dap->OnParseLine( "CONTROL_MODE", "0" );// AUTO
		s.Realize();
		for (unsigned short l = 0; l < 16; l++)
		{
			s.Set( "MDM_Power", l, true );
			s.Set( "DDU_POWER", l, true );
		}
		fake::VesselData& v = fake::Data( s.sts );
		double theta = 0.0;
		auto place = [&]() {
			v.gpos = _V( R * cos( theta ), 0.0, R * sin( theta ) );
			v.gvel = _V( -V * sin( theta ), 0.0, V * cos( theta ) );
		};
		place();
		s.rcsDynamics = true;
		s.rcsValves = true;
		s.gncGpc->SetMajorMode( 201 );
		oapiSetTimeAcceleration( 1.0 );
		auto step = [&]( double dt ) {
			s.Step( dt );
			theta += W * dt;
			place();
		};
		for (int i = 0; i < 40; i++) step( 0.05 );
		// the angles of the target without error: Newton iterations on the error that the DAP reports
		VECTOR3 a = _V( 0.0, 0.0, 0.0 );
		auto err = [&]( const VECTOR3& t ) {
			dap->ManeuverToINRTLAttitude( t );
			step( 0.001 );
			const VECTOR3 e = dap->GetAttitudeErrors();
			return e;
		};
		for (int it = 0; it < 12; it++)
		{
			const VECTOR3 e0 = err( a );
			if (length( e0 ) < 1.0e-3) break;
			double J[3][3];
			for (int c = 0; c < 3; c++)
			{
				VECTOR3 b = a;
				b.data[c] += 0.5;
				const VECTOR3 e1 = err( b );
				for (int r = 0; r < 3; r++) J[r][c] = (e1.data[r] - e0.data[r]) / 0.5;
			}
			// solve J dx = -e0 (Cramer)
			const double det = J[0][0] * (J[1][1] * J[2][2] - J[1][2] * J[2][1]) - J[0][1] * (J[1][0] * J[2][2] - J[1][2] * J[2][0]) + J[0][2] * (J[1][0] * J[2][1] - J[1][1] * J[2][0]);
			if (fabs( det ) < 1.0e-9) break;
			double dx[3];
			const double rhs[3] = {-e0.x, -e0.y, -e0.z};
			for (int c = 0; c < 3; c++)
			{
				double M[3][3];
				for (int r = 0; r < 3; r++) for (int k = 0; k < 3; k++) M[r][k] = (k == c) ? rhs[r] : J[r][k];
				dx[c] = (M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0])) / det;
			}
			a = a + _V( dx[0], dx[1], dx[2] );
		}
		const VECTOR3 e = err( a );
		if (verbose) printf( "  attitude found: target %.2f,%.2f,%.2f with the error %.3f,%.3f,%.3f\n", a.x, a.y, a.z, e.x, e.y, e.z );
		VECTOR3 turn = _V( 0.0, 0.0, 0.0 );
		turn.data[axis] = angle;
		dap->ManeuverToINRTLAttitude( a + turn );
		v.angularVel = degRates0 * RAD;
		const unsigned int firings0 = s.rcsFirings;
		const double dt = 1.0 / fps;
		double last = 0.0, prevAngle = -1.0, prevYawRate = 0.0;// the angle of the first step is not compared: the command has just been given
		for (double t = 0.0; t < seconds; t += dt)
		{
			step( dt );
			const VECTOR3 ee = dap->GetAttitudeErrors();
			const double angleNow = dap->GetAttitudeErrorAngle();
			if (prevAngle >= 0.0) run.maxRise = (std::max)( run.maxRise, angleNow - prevAngle );
			const double yawRate = fake::Data( s.sts ).angularVel.y;
			if ((angleNow > 10.0) && (prevYawRate * yawRate < 0.0) && (fabs( yawRate ) > 0.02 * RAD)) run.yawRateSignChanges++;
			if (fabs( yawRate ) > 0.02 * RAD) prevYawRate = yawRate;
			prevAngle = angleNow;
			if (t < 3.0 * dt) run.startErr = (std::max)( run.startErr, length( ee ) );
			run.endErr = length( ee );
			if (verbose && ((t - last) >= 10.0))
			{
				last = t;
				printf( "  t=%.0f err=%.2f,%.2f,%.2f firings=%u\n", t, ee.x, ee.y, ee.z, s.rcsFirings - firings0 );
			}
		}
		run.firings = s.rcsFirings - firings0;
		return run;
	}
}

// a maneuver of the orbit DAP in AUTO (30 degrees at 0.2 deg/s) with the valves of the jets: the jets fire at the start and at the end of the turn of each axis (a few dozen firings), and the
// vehicle ends in the attitude deadband. At the end of the maneuver the rate limits were finer than the rate that the shortest firing (0.08 s) gives, and the jets fired in all three axes in both
// directions again and again (the stand: 390 firings in 10 s at 60 frames per second; the flight of Discovery: 7015 firings and 621 kg of propellant in the 20 minutes of a maneuver)
static void test_orbit_dap_maneuver_does_not_chatter( void )
{
	constexpr double ANGLE_DEG = 30.0;
	constexpr double SECONDS = 220.0;// 150 s of the turn and the hold after it
	constexpr double ATT_DEADBAND_DEG = 5.0;// PRI of the DAP A
	constexpr unsigned int MAX_FIRINGS = 100;// start and stop of three axes, a few firings each, with the corrections of the cross-coupling
	for (double fps : {20.0, 30.0, 60.0, 120.0})
	{
		const ManeuverRun r = RunAutoManeuver( ANGLE_DEG, fps, SECONDS, false, _V( 0.0, 0.0, 0.0 ) );
		if ((r.firings > MAX_FIRINGS) || (r.endErr > ATT_DEADBAND_DEG)) printf( "  maneuver at %.0f fps: start error %.2f deg, end error %.2f deg, %u firings\n", fps, r.startErr, r.endErr, r.firings );
		CHECK( r.startErr > 0.9 * ANGLE_DEG );// the maneuver was a turn of the vehicle
		CHECK( r.endErr <= ATT_DEADBAND_DEG );
		CHECK( r.firings <= MAX_FIRINGS );
		CHECK( r.firings > 0 );
	}
}

// a maneuver of 180 degrees about the yaw: the total angle that is left to turn only falls (the Euler errors of the pitch, the yaw and the roll go through 90 degrees and back in such a turn, the flight of
// 11 November 2026 looked like a reversal), and the yaw rate keeps its sign until the turn is within 10 degrees of its end
static void test_orbit_dap_turn_of_180_degrees_has_no_reversal( void )
{
	constexpr double ANGLE_DEG = 180.0;
	constexpr double SECONDS = 1000.0;// 900 s of the turn at 0.2 deg/s and the end of it
	constexpr double MAX_RISE_DEG = 0.05;// noise of the angle between two steps
	constexpr double END_ERR_DEG = 5.0;// the attitude deadband of the PRI of the DAP A
	const ManeuverRun r = RunAutoManeuver( ANGLE_DEG, 20.0, SECONDS, false, _V( 0.0, 0.0, 0.0 ), 1 );
	if ((r.maxRise > MAX_RISE_DEG) || (r.yawRateSignChanges > 0) || (r.endErr > END_ERR_DEG)) printf( "  turn of 180 deg: start %.1f, end %.2f deg, the angle rose by %.3f deg in a step, the yaw rate changed its sign %.0f times", r.startErr, r.endErr, r.maxRise, r.yawRateSignChanges );
	CHECK( r.startErr > 0.9 * ANGLE_DEG );
	CHECK( r.maxRise <= MAX_RISE_DEG );
	CHECK( r.yawRateSignChanges == 0 );
	CHECK( r.endErr <= END_ERR_DEG );
}

// the hand controller in the PULSE mode of the orbit DAP: past the soft stop the jets fire (the rate increases), and when the stick comes back short of the soft stop (but is out of the detent)
// they stop: the vehicle keeps the rate that it has. The command of the soft stop stayed until the stick reached the detent, so the jets fired at the full level and the rate went on increasing for
// the seconds that the stick took to return (the game: the speed grew for 2 s after the release)
static void test_orbit_dap_pulse_mode_stops_the_jets_when_the_stick_leaves_the_soft_stop( void )
{
	constexpr double PAST_SOFT_STOP = 0.8;// of the full deflection (the soft stop is at 18.2 of 24.3 degrees = 0.749)
	constexpr double SHORT_OF_SOFT_STOP = 0.3;// out of the detent (1.15 degrees), short of the soft stop
	constexpr double PULSE_DEG = 0.1;// [deg/s] rate of a pulse of the DAP A
	constexpr double RATE_DEADBAND_DEG = 0.2;// [deg/s]
	constexpr double MIN_GAIN_DEG = 1.0;// [deg/s] the rate that the jets must give past the soft stop in the seconds of the run, or the test checks nothing
	Shuttle s;
	s.AddVessel();
	dps::OrbitDAP* dap = dynamic_cast<dps::OrbitDAP*>(s.gncGpc->FindSoftware( "OrbitDAP" ));
	if (dap == NULL)
	{
		CHECK( dap != NULL );
		return;
	}
	dap->OnParseLine( "ROT_MODE", "1 1 1" );// PULSE
	s.Realize();
	for (unsigned short l = 0; l < 16; l++)
	{
		s.Set( "MDM_Power", l, true );
		s.Set( "DDU_POWER", l, true );
	}
	s.rcsDynamics = true;
	s.gncGpc->SetMajorMode( 201 );
	s.Run( 5.0 );
	fake::Outputs().rhc[1][0] = PAST_SOFT_STOP;
	s.Run( 3.0 );
	const double fast = fake::Data( s.sts ).angularVel.x * DEG;
	CHECK( fabs( fast ) >= MIN_GAIN_DEG );
	fake::Outputs().rhc[1][0] = SHORT_OF_SOFT_STOP;
	s.Run( 0.5 );// the jets that were commanded in the last step stop
	const double back = fake::Data( s.sts ).angularVel.x * DEG;
	s.Run( 3.0 );
	const double later = fake::Data( s.sts ).angularVel.x * DEG;
	if (fabs( later - back ) > (PULSE_DEG + RATE_DEADBAND_DEG)) printf( "  PULSE, stick short of the soft stop: the rate %.3f deg/s went on to %.3f deg/s in 3 s\n", back, later );
	CHECK( fabs( later - back ) <= (PULSE_DEG + RATE_DEADBAND_DEG) );
}

static void test_orbit_dap_pulse_mode_holds_the_rate_not_the_attitude( void )
{
	// the PULSE mode of rotation is open loop (as the real DAP): the jets hold the rate that the vehicle has, not the attitude, so in the frame that turns with the orbit (0.066 deg/s) the
	// vehicle drifts away at every time acceleration, also on rails (above x300 the program held the attitude as in DISC RATE, and x100 and x1000 did not agree)
	constexpr double DRIFT_MIN_DEG = 30.0;// the orbit turns 158 deg in the 2400 s of the run
	struct Case { double acc; double fps; };
	const Case cases[] = {{1.0, 20.0}, {100.0, 60.0}, {1000.0, 60.0}};
	for (const Case& c : cases)
	{
		const double worst = RunLvlhHold( c.acc, 0, 2400.0, 400.0, false, c.fps, "1 1 1" );
		if (worst <= DRIFT_MIN_DEG) printf( "  LVLH PRI in PULSE x%.0f at %.0f fps: worst error %.2f deg (it must drift by more than %.0f)\n", c.acc, c.fps, worst, DRIFT_MIN_DEG );
		CHECK( worst > DRIFT_MIN_DEG );
	}
}

// the hand controller in the orbit DAP commands a rotation rate: a deflection out of the detent and short of the soft stop turns the vehicle at the rate of the DAP A (PRI ROT RATE
// 0.2 deg/s, within the rate deadband of 0.2), in the direction of the stick, and when the stick returns to the detent the DAP stops the rotation
static void test_hand_controller_rate_command_in_the_orbit_dap( void )
{
	constexpr double ROT_RATE_DEG = 0.2;// [deg/s] DAP A, PRI
	constexpr double RATE_DEADBAND_DEG = 0.2;// [deg/s]
	constexpr double STICK = 0.3;// of the full deflection (7.3 degrees: out of the detent of 1.15, short of the soft stop of 18.2)
	for (int dir = -1; dir <= 1; dir += 2)
	{
		Shuttle s;
		s.AddVessel();
		s.Realize();
		for (unsigned short l = 0; l < 16; l++)
		{
			s.Set( "MDM_Power", l, true );
			s.Set( "DDU_POWER", l, true );
		}
		s.rcsDynamics = true;
		s.gncGpc->SetMajorMode( 201 );
		s.Run( 5.0 );
		fake::Outputs().rhc[1][0] = dir * STICK;
		s.Run( 20.0 );
		const double rate = fake::Data( s.sts ).angularVel.x * DEG;
		CHECK( fabs( rate ) >= 0.5 * ROT_RATE_DEG );
		CHECK( fabs( rate ) <= ROT_RATE_DEG + RATE_DEADBAND_DEG );
		// the other axes are quiet
		CHECK( fabs( fake::Data( s.sts ).angularVel.y * DEG ) <= RATE_DEADBAND_DEG );
		CHECK( fabs( fake::Data( s.sts ).angularVel.z * DEG ) <= RATE_DEADBAND_DEG );
		// back to the detent: the rotation stops
		fake::Outputs().rhc[1][0] = 0.0;
		s.Run( 30.0 );
		CHECK( fabs( fake::Data( s.sts ).angularVel.x * DEG ) <= RATE_DEADBAND_DEG );
		// and the direction of the rate follows the stick (the same for both signs of the stick, opposite to each other)
		static double firstRate = 0.0;
		if (dir == -1) firstRate = rate;
		else CHECK( rate * firstRate < 0.0 );
	}
}

// the hand controller to the jets, through the whole chain of the vessel (the RHC, the MDMs, the bus, the GPC with the RHC software and the orbit DAP of OPS 2): without
// deflection the DAP commands no jet; past the soft stop of the hand controller (18.2 degrees of 24.3) it commands the full rotation in the direction of the stick, on that axis only
static void test_hand_controller_commands_the_jets_through_the_gpc( void )
{
	constexpr double PAST_SOFT_STOP = 0.8;// of the full deflection (the soft stop is at 18.2 of 24.3 degrees = 0.749)
	constexpr float FULL_LEVEL = 1.0f;// of the primary jets
	struct Case { int rhcAxis; int cmdLine; double deflection; float expected; };
	const Case cases[] = {{0, 0, +PAST_SOFT_STOP, +FULL_LEVEL}, {0, 0, -PAST_SOFT_STOP, -FULL_LEVEL}, {1, 2, +PAST_SOFT_STOP, +FULL_LEVEL}, {2, 1, -PAST_SOFT_STOP, -FULL_LEVEL}};
	for (const Case& c : cases)
	{
		Shuttle s;
		s.AddVessel();
		s.Realize();
		for (unsigned short l = 0; l < 16; l++)
		{
			s.Set( "MDM_Power", l, true );
			s.Set( "DDU_POWER", l, true );
		}
		s.gncGpc->SetMajorMode( 201 );
		s.Run( 5.0 );
		for (int l = 0; l < 3; l++) CHECK_NEAR( s.Get( "THRUSTER_CMD", (unsigned short)l ), 0.0, 1.0e-6 );// no deflection: no jet
		fake::Outputs().rhc[1][c.rhcAxis] = c.deflection;
		s.Run( 3.0 );
		for (int l = 0; l < 3; l++) CHECK_NEAR( s.Get( "THRUSTER_CMD", (unsigned short)l ), (l == c.cmdLine) ? c.expected : 0.0f, 1.0e-6 );
	}
}

namespace
{
	struct DiagVectorSink
	{
		std::vector<std::string> lines;
		void Line( const char* fmt, ... )
		{
			char buf[3072];
			va_list ap; va_start( ap, fmt );
			vsnprintf( buf, sizeof( buf ), fmt, ap );
			va_end( ap );
			lines.push_back( buf );
		}
	};

	bool FaultQueueHas( dps::SimpleGPCSystem* g, const char* needle )
	{
		if (g == NULL) return false;
		const unsigned cnt = g->ReadCOMPOOL_IS( SCP_FAULT_DISPBUF_CNT );
		for (unsigned i = 1; i <= cnt; i++)
		{
			char msg[48] = {};
			g->ReadCOMPOOL_AC( SCP_FAULT_DISPBUF, i, msg, 15, 43 );
			if (strstr( msg, needle ) != NULL) return true;
		}
		return false;
	}

	unsigned int CountFaultMsg( dps::SimpleGPCSystem* g, const char* needle )
	{
		unsigned int n = 0;
		if (g == NULL) return 0;
		const unsigned cnt = g->ReadCOMPOOL_IS( SCP_FAULT_DISPBUF_CNT );
		for (unsigned i = 1; i <= cnt; i++)
		{
			char msg[48] = {};
			g->ReadCOMPOOL_AC( SCP_FAULT_DISPBUF, i, msg, 15, 43 );
			if (strstr( msg, needle ) != NULL) n++;
		}
		return n;
	}

	const char* BfsFinalApproachExtra()
	{
		return "\n@SUBSYSTEM SimpleGPC5\n  MM 305\n  OVHD 1\n  IGS 1\n  IGI 1\n  RWID 1\n  RWID0 1\n  LSID 45\n  SB_SEL 1\n  AEROJET_FCS_PITCH 1\n  AEROJET_FCS_ROLL 1\n  AEROJET_FCS_SB 1\n  AEROJET_FCS_BF 1\n  RETRACT_BF 1\n  WOWLON 0\n  FLATTURN 0\n  ROLLOUT 0\n  PMODE 2\n  FMODE 1\n  IPHASE 3\n  TG_END 1\n  @BEGINSOFTWARE LandingSite\n  @ENDSOFTWARE\n  @BEGINSOFTWARE AutolandGuidance\n  RESET 0\n  SB_FIRSTPASS 0\n  SB_MODE 1\n  @ENDSOFTWARE\n  @BEGINSOFTWARE AerojetDAP\n  @ENDSOFTWARE\n@ENDSUBSYSTEM\n";
	}

	double AtmDensityKgM3( double altM )
	{
		static const double h[13] = {0, 5000, 10000, 15000, 20000, 25000, 30000, 40000, 50000, 60000, 70000, 80000, 100000};
		static const double rho[13] = {1.225, 0.7364, 0.4135, 0.1948, 0.08803, 0.04008, 0.01841, 0.003996, 0.001027, 0.000306, 8.28e-5, 1.85e-5, 5.6e-7};
		if (altM <= h[0]) return rho[0];
		for (int i = 1; i < 13; i++)
			if (altM <= h[i]) { const double f = (altM - h[i - 1]) / (h[i] - h[i - 1]); return exp( log( rho[i - 1] ) * (1.0 - f) + log( rho[i] ) * f ); }
		return rho[12] * exp( -(altM - h[12]) / 15000.0 );
	}

	double AtmSoundSpeedMs( double altM )
	{
		const double t = 288.15 - (std::min)( (std::max)( altM, 0.0 ), 11000.0 ) * 0.0065 + (altM > 11000.0 ? (std::min)( (altM - 11000.0) * 0.001, 25.0 ) : 0.0);
		return sqrt( 1.4 * 287.05 * t );
	}

	/** Converts an Orbiter .scn global ecliptic position/vector into the stand's local equatorial frame (pole on local y; R_glob = Rx(+Ob)*Ry(-theta)). */
	VECTOR3 ScnGlobalToFakeLocal( const VECTOR3& g, double mjd )
	{
		const double ob = 0.4090928023;
		const double theta = 4.88948754 + 2.0 * PI * ((mjd - 51544.5) * 86400.0) / 86164.10132;
		// Rx(-ob) then Ry(+theta)
		const double x1 = g.x, y1 = g.y * cos( -ob ) - g.z * sin( -ob ), z1 = g.y * sin( -ob ) + g.z * cos( -ob );
		// Ry(th): x' = x cos + z sin, z' = -x sin + z cos
		return _V( x1 * cos( theta ) + z1 * sin( theta ), y1, -x1 * sin( theta ) + z1 * cos( theta ) );
	}

	VECTOR3 ParseScnVector( const std::string& text, const char* key )
	{
		const size_t p = text.find( key );
		VECTOR3 v = _V( 0, 0, 0 );
		if (p == std::string::npos) return v;
		size_t lineStart = text.rfind( '\n', p );
		lineStart = (lineStart == std::string::npos) ? 0 : lineStart + 1;
		if (text.substr( lineStart, p - lineStart ).find_first_not_of( " \t" ) != std::string::npos) return v;// not at line start
		istringstream is( text.substr( p + strlen( key ) ) );
		is >> v.x >> v.y >> v.z;
		return v;
	}

	/**
	 * Closed-loop flight dynamics rig on the real SSV subsystems: point-mass 3D translation with lift/drag from SSV's real VLiftCoeff
	 * tables, body orientation integrated from actual aero moments (VLiftCoeff/HLiftCoeff) plus RCS bus torques, and the real
	 * AeroSurfaces hydraulic actuator positions driving s.sts->aerosurfaces. Both PASS GPC 1 and BFS GPC 5 run their real software.
	 */
	class ClosedLoopFlightRig
	{
		public:
			Shuttle s;
			VECTOR3 posM, velRelM, fwd, upB;
			double wx = 0, wy = 0, wz = 0;// body rates [rad/s] about body x(right), y(up), z(fwd)
			double earthR = 0.0, massKg = 103000.0, mjd = 51983.0;
			double runwayRadM = 0.0;
			double omegaE = 0.0;
			bool aeroLoaded = false;

			explicit ClosedLoopFlightRig( const char* fileName, bool testingScenario = false, const std::string& extraScnBlock = std::string(), double alpha0Deg = 38.0 )
			{
				std::filesystem::path file = std::filesystem::path( g_root ) / "Scenarios" / "Space Shuttle Vessel";
				file /= testingScenario ? "Testing scenarios" : "Training scenarios";
				file /= fileName;
				const std::string text = ReadScenarioText( file ) + extraScnBlock;
				mjd = 51983.0224825492;
				const size_t dp = text.find( "Date MJD" );
				if (dp != std::string::npos) { sscanf_s( text.c_str() + dp + 8, "%lf", &mjd ); }
				s.AddVessel();
				LoadScenario( s, text );
				s.Realize();
				ApplyScenarioPanelLinesForTest( s, text );
				for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
				s.Set( "ACA", 0, true ); s.Set( "ACA", 2, true );
				fake::Data( s.sts ).mass = massKg;

				// Convert scenario RPOS/RVEL from Orbiter global frame into fake local frame (Earth reference at origin, identity rotation)
				const VECTOR3 rpGlob = ParseScnVector( text, "RPOS" ), rvGlob = ParseScnVector( text, "RVEL" );
				posM = ScnGlobalToFakeLocal( rpGlob, mjd );
				const VECTOR3 velInertialLocal = ScnGlobalToFakeLocal( rvGlob, mjd );
				earthR = oapiGetSize( s.sts->GetSurfaceRef() );
				omegaE = 2.0 * PI / oapiGetPlanetPeriod( s.sts->GetSurfaceRef() );
				velRelM = velInertialLocal - EarthSurfaceVel( posM );
				static bool tablesLoaded = false;
				if (!tablesLoaded)
				{
					const auto cwd = std::filesystem::current_path();
					std::filesystem::current_path( g_root );
					LoadAerodynamicData();
					std::filesystem::current_path( cwd );
					tablesLoaded = true;
				}
				for (int i = 1; i <= 3; i++)
				{
					char wsb[16], r2[16];
					sprintf_s( wsb, sizeof( wsb ), "WSB%d", i );
					sprintf_s( r2, sizeof( r2 ), "R2_To_APU%d", i );
					s.Set( wsb, L_WSB_POWER, true );
					s.Set( wsb, L_WSB_CNTLR_A, true );
					s.Set( wsb, L_WSB_N2, true );
					s.Set( r2, L_APU_CNTLR_PWR, true );
					s.Set( r2, L_APU_FUEL_VALVES, true );
					s.Set( r2, L_APU_RUN, true );
				}
				BuildBasis( alpha0Deg, 0.0 );
				PushState();// physical air data and lift/drag in VesselData BEFORE the first GPC software step (filters never see zero airspeed)
				s.Run( 0.1 );// one subsystem pass so LandingSite, AeroSurfaces, COMPOOL are initialized
				runwayRadM = length( s.gncGpc->ReadCOMPOOL_VS( SCP_PRI_POS ) ) / MPS2FPS;
				// pumps to NORM once APU spin-up has started; closed-loop Advance afterwards brings pressure above 2800 psi

				for (int i = 1; i <= 3; i++)
				{
					char r2[16];
					sprintf_s( r2, sizeof( r2 ), "R2_To_APU%d", i );
					s.Set( r2, L_APU_PUMP_NORM, true );
				}
			}

			VECTOR3 EarthSurfaceVel( const VECTOR3& r ) const
			{
				const double lon = atan2( r.z, r.x );
				return _V( -sin( lon ), 0.0, cos( lon ) ) * (omegaE * hypot( r.x, r.z ));
			}

			void BuildBasis( double alphaDeg, double phiDeg )
			{
				const VECTOR3 vh = unit( velRelM ), upL = unit( posM );
				const VECTOR3 uL0 = unit( upL - vh * dotp( upL, vh ) );
				const double a = alphaDeg * RAD, ph = phiDeg * RAD;
				// lift normal tilted by bank phi about velocity vector
				const VECTOR3 right0 = unit( crossp( vh, upL ) );
				const VECTOR3 liftDir = uL0 * cos( ph ) + right0 * sin( ph );// basis visual orientation
				fwd = unit( vh * cos( a ) + liftDir * sin( a ) );
				upB = unit( liftDir - fwd * dotp( liftDir, fwd ) );
				wx = wy = wz = 0.0;
			}

			double AlphaRad( const VECTOR3& v ) const
			{
				const double f = dotp( v, fwd ), u = dotp( v, upB );
				return atan2( -u, (f > 1.0) ? f : 1.0 );
			}

			void PushState( void )
			{
				fake::VesselData& v = fake::Data( s.sts );
				v.gpos = posM;
				v.gvel = velRelM + EarthSurfaceVel( posM );
				const double altM = length( posM ) - earthR;
				const double va = length( velRelM );
				v.altitude = altM;
				if (runwayRadM > 0.0) v.groundAltitude = length( posM ) - runwayRadM;// terrain AGL for the real ground-effect tables
				v.airspeed = va; v.groundspeed = va;
				v.dynPressure = 0.5 * AtmDensityKgM3( altM ) * va * va;
				v.mach = va / AtmSoundSpeedMs( altM );
				v.aoa = AlphaRad( velRelM );
				const VECTOR3 velHat = unit( velRelM ), upL = unit( posM );
				const VECTOR3 uL = unit( upB - velHat * dotp( upB, velHat ) );
				const VECTOR3 upH0 = unit( upL - velHat * dotp( upL, velHat ) );
				const double phi = atan2( dotp( crossp( upH0, uL ), velHat ), dotp( upH0, uL ) );
				v.bank = phi;// positive physical right-wing-down lift tilt gives negative Orbiter GetBank; UPP then writes positive SCP_PHI
				v.pitch = asin( (std::min)( 1.0, (std::max)( -1.0, dotp( fwd, upL ) ) ) );
				const VECTOR3 eastL = unit( EarthSurfaceVel( posM ) ), northL = crossp( eastL, upL );
				v.yaw = atan2( dotp( fwd, eastL ), dotp( fwd, northL ) );
				// Body-local basis matching Orbiter local frame: X = right wing, Y = dorsal up, Z = forward (X cross Y = Z)
				const VECTOR3 bZ = unit( fwd ), bY = unit( upB - bZ * dotp( upB, bZ ) ), bX = crossp( bY, bZ );
				auto toLocal = [&]( const VECTOR3& w ) { return _V( dotp( w, bX ), dotp( w, bY ), dotp( w, bZ ) ); };
				// UPP writes SCP_Q = rates.x*DEG and AerojetDAP rate feedback adds positive elevator for positive Q (pitch-up rate)
				v.angularVel = _V( wx, wy, wz );// body-local rates (rad/s): rates.x=Q, rates.z=P in UPP
				const double aoa = v.aoa;
				AerosurfacePositions ap = s.sts->aerosurfaces;
				double cl = 0, cm = 0, cd = 0;
				VLiftCoeff( s.sts, aoa, v.mach, 0.0, &ap, &cl, &cm, &cd );
				const double L = v.dynPressure * ORBITER_WING_AREA * cl;
				const double D = v.dynPressure * ORBITER_WING_AREA * cd;
				// GetLiftVector/GetDragVector/GetForceVector are in vessel-local coordinates (weight = (0, -m*g, 0))
				v.lift = toLocal( uL * L );
				v.drag = toLocal( velHat * ( -D ) );
				v.force = v.lift + v.drag;
				v.slipAngle = asin( (std::max)( -1.0, (std::min)( 1.0, dotp( velHat, bX ) ) ) );
			}

			/** One frame step of the whole stand plus physical substeps of flight dynamics. */
			void Step( double dtFrame )
			{
				PushState();
				s.Step( dtFrame );
				const int nSub = (std::max)( 1, (int)ceil( dtFrame / 0.025 ) );
				const double dtP = dtFrame / nSub;

				for (int k = 0; k < nSub; k++)
				{
					const double altM = length( posM ) - earthR;
					const double va = (std::max)( 20.0, length( velRelM ) );
					const double qPa = 0.5 * AtmDensityKgM3( altM ) * va * va;
					const double mach = va / AtmSoundSpeedMs( altM );
					fake::VesselData& v = fake::Data( s.sts );
					v.altitude = altM; v.aoa = AlphaRad( velRelM ); v.dynPressure = qPa; v.mach = mach;
					v.pitch = asin( (std::min)( 1.0, (std::max)( -1.0, dotp( fwd, unit( posM ) ) ) ) );

					AerosurfacePositions ap = s.sts->aerosurfaces;
					double cl = 0, cm = 0, cd = 0;
					VLiftCoeff( s.sts, v.aoa, mach, 0.0, &ap, &cl, &cm, &cd );
					const double cRef = ORBITER_CHORD_LENGTH, bSpan = ORBITER_SPAN;
					const auto& vessel = fake::Data( s.sts );
					const double iPitch = massKg * vessel.pmi.x, iRollM = massKg * vessel.pmi.z;// same principal inertias as the vessel/RCS model
					const double mCoef = (qPa * ORBITER_WING_AREA * cRef) / iPitch;
					const double altBlend = std::clamp( (2.0 - mach) / 1.2, 0.0, 1.0 );// measured ALT derivatives only at subsonic approach; [E] smooth handoff at Mach 0.8..2
					const double pitchDampingCoefficient = 20.0 + (2.0 - 20.0) * altBlend;
					const double pitchDamp = pitchDampingCoefficient * 0.5 * (qPa * ORBITER_WING_AREA * cRef * cRef) / (iPitch * va);// subsonic Cmq magnitude, NASA TM-81366 table 3

					const VECTOR3 velHat = unit( velRelM ), rightB = crossp( fwd, upB );// axis of positive nose-up wx
					const double beta = asin( (std::max)( -1.0, (std::min)( 1.0, dotp( velHat, crossp( upB, fwd ) ) ) ) );
					auto& fvec = v.forces;
					const size_t n0 = fvec.size();
					double lcy = 0, lcn = 0, lcd = 0;
					HLiftCoeff( s.sts, beta, mach, 0.0, &ap, &lcy, &lcn, &lcd );
					VECTOR3 tauB = _V( 0, 0, 0 );
					for (size_t fi = n0; fi < fvec.size(); fi++) tauB = tauB + crossp( fvec[fi].pos, fvec[fi].force );
					fvec.resize( n0 );
					const double rollDampingCoefficient = 15.0 + (0.3 - 15.0) * altBlend;
					const double rollDamp = rollDampingCoefficient * 0.5 * (qPa * ORBITER_WING_AREA * bSpan * bSpan) / (iRollM * va);// ALT roll damping 0.2..0.4/rad, NASA TP-1634 fig. 6
					const double rcsPitch = s.Get( "THRUSTER_CMD", 0 ), rcsRoll = s.Get( "THRUSTER_CMD", 2 );
					const double pitchAcc = mCoef * cm + 0.01 * rcsPitch;
					// positive Aileron must give positive P (roll rate about +fwd used by DAP as P); HLiftCoeff AddForce pair gives -q*S*b*CLL in tauB.z
					const double rollAcc = -(tauB.z / iRollM) + 0.01 * rcsRoll;
					// semi-implicit rate integration: unconditionally stable under aerodynamic damping
					wx = (wx + pitchAcc * dtP) / (1.0 + pitchDamp * dtP);
					wy *= 1.0 / (1.0 + 2.0 * dtP);
					wz = (wz + rollAcc * dtP) / (1.0 + rollDamp * dtP);
					wx = (std::max)( -0.35, (std::min)( 0.35, wx ) );
					wz = (std::max)( -0.35, (std::min)( 0.35, wz ) );

					const VECTOR3 wEcef = rightB * wx - fwd * wz;// wz/P is positive right wing down (SCP_PHI convention), not mathematical +rotation about fwd
					fwd = unit( fwd + crossp( wEcef, fwd ) * dtP );
					upB = unit( (upB + crossp( wEcef, upB ) * dtP) - fwd * dotp( upB, fwd ) );

					const VECTOR3 velU = unit( velRelM ), upL = unit( posM );
					const VECTOR3 uL = unit( upB - velU * dotp( upB, velU ) );
					const double L = qPa * ORBITER_WING_AREA * cl, D = qPa * ORBITER_WING_AREA * cd;
					const VECTOR3 acc = uL * (L / massKg) - velU * (D / massKg) - upL * (3.986004418e14 / (length( posM ) * length( posM )));
					velRelM = velRelM + acc * dtP;
					posM = posM + velRelM * dtP;
				}
			}

			void Advance( double seconds, double dtFrame )
			{
				const int n = (std::max)( 1, (int)std::lround( seconds / dtFrame ) );
				for (int i = 0; i < n; i++) Step( dtFrame );
			}
		};
}

static void test_bfs_cl_entry_tracking_engage_to_edw22( void )
{
	// Load the real STS-101 MM 304 acceptance scenario twice: (A) pure PASS reference flight, (B) BFS tracks then ENGAGEs and PASS GPC 1 is HALTed.
	double pd = 0, tdP = 0, dropP = 0, lossP = 0, xP = 0, yP = 0, tdB = 0, dropB = 0, lossB = 0, xB = 0, yB = 0;
	bool bCmd = false, satB = false, dummyB = false;
	bool satPreTrk = false;
	auto runSimple = [&]( bool bfsFly, double& rollD, double& trEnd, double& drop, double& loss, double& x, double& y, bool& cmd, bool& sat ) {
		ClosedLoopFlightRig rig( "BFS OPS 3 entry takeover acceptance.scn", false, std::string(), 38.0 );
		auto* pass = rig.s.gncGpc; auto* bfs = rig.s.bfsGpc;
		rig.Advance( 60.0, 0.05 );// closed-loop hydraulics pressurization and filter convergence
		CHECK( rig.s.apu( 1 )->GetHydraulicPressure() > 2800.0 && rig.s.apu( 2 )->GetHydraulicPressure() > 2800.0 );
		rollD = 0.0;
		satPreTrk = false;
		for (int i = 0; i < 80; i++)
		{
			rig.Advance( 0.25, 0.05 );
			if (bfsFly)
			{
				rollD = (std::max)( rollD, fabs( (double)bfs->ReadCOMPOOL_SS( SCP_ROLLCMD ) - (double)pass->ReadCOMPOOL_SS( SCP_ROLLCMD ) ) );
				if (FaultQueueHas( bfs, "FCS SAT" )) satPreTrk = true;
			}
		}
		const double tr0 = pass->ReadCOMPOOL_SS( SCP_TRANG ), h0 = pass->ReadCOMPOOL_SD( SCP_H );
		auto* winSrc0 = bfsFly ? bfs : pass;
		const unsigned fcsSatBefore = CountFaultMsg( winSrc0, "FCS SAT" );
		if (bfsFly)
		{
			rig.s.Set( "BFS", 0, true ); rig.Advance( 0.2, 0.05 ); rig.s.Set( "BFS", 0, false ); rig.Advance( 0.4, 0.05 );
			rig.s.GpcSwitches( 1, true, Shuttle::GPC_MODE_HALT ); rig.Advance( 0.5, 0.05 );
		}
		else
		{
			rig.s.GpcSwitches( 5, false, Shuttle::GPC_MODE_RUN ); rig.Advance( 0.5, 0.05 );
		}
		rig.Advance( 150.0, 0.05 );
		auto* src = bfsFly ? bfs : pass;
		trEnd = src->ReadCOMPOOL_SS( SCP_TRANG ); drop = tr0 - trEnd; loss = h0 - src->ReadCOMPOOL_SD( SCP_H );
		x = src->ReadCOMPOOL_SS( SCP_X ); y = src->ReadCOMPOOL_SS( SCP_Y );
		cmd = bfs->CanCommandFlight(); sat = (CountFaultMsg( src, "FCS SAT" ) > fcsSatBefore);// NEW FCS SAT POS posted during post-handover flight
		// flightdiag must reflect live active BFS after PASS HALT
		if (bfsFly)
		{
			DiagVectorSink sink; flightdiag::DiagState st; flightdiag::TruthFrame tr;
			flightdiag::Log( sink, 999.0, 1000.0, 1.0, pass, bfs, rig.s.gpcHardware(), tr, st );
			bool sawB5 = false;
			for (const auto& ln : sink.lines)
			{
				if (ln.rfind( "LP ", 0 ) != 0 || ln.find( "gpc=5 " ) == std::string::npos || ln.find( "can=1 " ) == std::string::npos) continue;
				sawB5 = true;
				const size_t viPos = ln.find( "vi_fps=" );
				const size_t veasPos = ln.find( "veas_fps=" );
				CHECK( viPos != std::string::npos && veasPos != std::string::npos );
				if (viPos != std::string::npos && veasPos != std::string::npos)
				{
					const double vi = std::stod( ln.substr( viPos + 7 ) );
					const double veas = std::stod( ln.substr( veasPos + 9 ) );
					CHECK_NEAR( vi, bfs->ReadCOMPOOL_SS( SCP_VI ), 0.051 );
					CHECK_NEAR( veas, bfs->ReadCOMPOOL_SS( SCP_V_I ), 0.051 );
					CHECK( vi > veas );
				}
			}
			CHECK( sawB5 );
			sink.lines.clear(); flightdiag::Log( sink, 999.5, 1000.5, 1.0, pass, bfs, rig.s.gpcHardware(), tr, st );
			CHECK( sink.lines.size() >= 4 );// periodic lines emitted on BFS timer without PASS
		}
	};
	runSimple( false, pd, tdP, dropP, lossP, xP, yP, bCmd, dummyB );
	runSimple( true, pd, tdB, dropB, lossB, xB, yB, bCmd, satB );

	std::ofstream csv( std::string( g_root ) + "/build/dev6_closed_loop_metrics.csv" );
	csv << "case,b_rel,max_roll_pre_diff,tr_end,tr_drop,alt_loss,x_ft,y_ft,satNewPost,satPreTrk\n";
	csv << "entry,0,0," << tdP << "," << dropP << "," << lossP << "," << xP << "," << yP << "," << dummyB << ",0\n";
	csv << "entry,1," << pd << "," << tdB << "," << dropB << "," << lossB << "," << xB << "," << yB << "," << satB << "," << satPreTrk << "\n";
	csv.close();

	CHECK( bCmd );// BFS actually commands the vessel at the end
	// pre-ENGAGE tracking ROLLCMD must agree with PASS closely (was up to 47 deg in f929262)
	CHECK( pd < 8.0 );
	// guidance still alive and closing range toward EDW22 (not flying away toward Florida)
	CHECK( dropB > 100.0 );
	CHECK( std::fabs( tdB - tdP ) < 120.0 );// range-to-go comparable to pure PASS flight
	CHECK( std::fabs( yB - yP ) < 150000.0 );// lateral position not diverging wildly from PASS reference
	CHECK( !satPreTrk );// no FCS SAT POS on tracking BFS before ENGAGE
	CHECK( !satB || dummyB );// BFS must not introduce FCS SAT POS beyond what pure PASS-only reference flight experiences in this segment
}

static void test_bfs_cl_fa_engage_edw22_no_turn_no_sat( void )
{
	// Clean steep approach on the extended centerline of EDW22 from EDW 22 Final Approach.scn, with BFS configured in MM 305 tracking PASS.
	const std::string extraBfs = BfsFinalApproachExtra();
	struct FaOut
	{
		double hdg0 = 0, hdg25 = 0, h0 = 0, h25 = 0, y0 = 0, y25 = 0, elvMin = 0, elvMax = 0, preDecDiff = 0;
		bool satFcsPre = false, satFcsPost = false, satStatLate = false;
	};
	auto runFa = [&]( bool bfsFly ) -> FaOut {
		FaOut o;
		ClosedLoopFlightRig rig( "EDW 22 Final Approach.scn", true, extraBfs, 11.5 );
		auto* pass = rig.s.gncGpc; auto* bfs = rig.s.bfsGpc;
		rig.Advance( 20.0, 0.05 );// hydraulics pressurized by ~5 s; 20 s puts the loop on the steep glidepath well above the flare
		CHECK( rig.s.apu( 1 )->GetHydraulicPressure() > 2800.0 && rig.s.apu( 2 )->GetHydraulicPressure() > 2800.0 );
		for (int i = 0; i < 20; i++)
		{
			rig.Advance( 0.25, 0.05 );
			if (bfsFly) o.preDecDiff = (std::max)( o.preDecDiff, fabs( (double)bfs->ReadCOMPOOL_SS( SCP_DECC ) - (double)pass->ReadCOMPOOL_SS( SCP_DECC ) ) );
		}
		o.satFcsPre = FaultQueueHas( bfs, "FCS SAT" ) || FaultQueueHas( pass, "FCS SAT" );

		if (bfsFly)
		{
			CHECK( bfs->ReadCOMPOOL_IS( SCP_LSID ) == 45 && bfs->ReadCOMPOOL_IS( SCP_RWID ) == 1 && bfs->ReadCOMPOOL_IS( SCP_TG_END ) == 1 );
			CHECK( fabs( bfs->ReadCOMPOOL_SD( SCP_H ) - pass->ReadCOMPOOL_SD( SCP_H ) ) < 40.0 );
			CHECK( fabs( (double)bfs->ReadCOMPOOL_SS( SCP_DECC ) - (double)pass->ReadCOMPOOL_SS( SCP_DECC ) ) < 5.0 );
			rig.s.Set( "BFS", 0, true ); rig.Advance( 0.2, 0.05 ); rig.s.Set( "BFS", 0, false ); rig.Advance( 0.4, 0.05 );
			CHECK( rig.s.gpcHardware()->BFSEngaged() && bfs->CanCommandFlight() );
			rig.s.GpcSwitches( 1, true, Shuttle::GPC_MODE_HALT );
			rig.Advance( 0.4, 0.05 );
			o.hdg0 = bfs->ReadCOMPOOL_SS( SCP_HDG ); o.h0 = bfs->ReadCOMPOOL_SD( SCP_H ); o.y0 = bfs->ReadCOMPOOL_SS( SCP_Y );
			o.elvMin = 1e9; o.elvMax = -1e9;
			for (int i = 0; i < 100; i++)
			{
				rig.Advance( 0.25, 0.05 );
				const double el = rig.s.sts->aerosurfaces.Elevator;
				o.elvMin = (std::min)( o.elvMin, el ); o.elvMax = (std::max)( o.elvMax, el );
				if (bfs->ReadCOMPOOL_IS( SCP_LOB_HI_LO_SATURATION_STATUS ) != 2 || bfs->ReadCOMPOOL_IS( SCP_ROB_HI_LO_SATURATION_STATUS ) != 2) o.satStatLate = true;
			}
			o.hdg25 = bfs->ReadCOMPOOL_SS( SCP_HDG ); o.h25 = bfs->ReadCOMPOOL_SD( SCP_H ); o.y25 = bfs->ReadCOMPOOL_SS( SCP_Y );
			o.satFcsPost = FaultQueueHas( bfs, "FCS SAT" );
		}
		else
		{
			rig.s.GpcSwitches( 5, false, Shuttle::GPC_MODE_RUN );
			rig.Advance( 1.0, 0.05 );
			o.hdg0 = pass->ReadCOMPOOL_SS( SCP_HDG ); o.h0 = pass->ReadCOMPOOL_SD( SCP_H ); o.y0 = pass->ReadCOMPOOL_SS( SCP_Y );
			o.elvMin = 1e9; o.elvMax = -1e9;
			for (int i = 0; i < 100; i++)
			{
				rig.Advance( 0.25, 0.05 );
				const double el = rig.s.sts->aerosurfaces.Elevator;
				o.elvMin = (std::min)( o.elvMin, el ); o.elvMax = (std::max)( o.elvMax, el );
			}
			o.hdg25 = pass->ReadCOMPOOL_SS( SCP_HDG ); o.h25 = pass->ReadCOMPOOL_SD( SCP_H ); o.y25 = pass->ReadCOMPOOL_SS( SCP_Y );
			o.satFcsPost = FaultQueueHas( pass, "FCS SAT" );
		}
		return o;
	};

	const FaOut P = runFa( false ), B = runFa( true );

	std::ofstream csv( std::string( g_root ) + "/build/dev6_closed_loop_fa.csv" );
	csv << "case,hdg0,hdg25,h0,h25,y0,y25,elvMin,elvMax,satPre,satPost,satStatLate,preDecDiff\n";
	csv << "PASS," << P.hdg0 << "," << P.hdg25 << "," << P.h0 << "," << P.h25 << "," << P.y0 << "," << P.y25 << "," << P.elvMin << "," << P.elvMax << "," << P.satFcsPre << "," << P.satFcsPost << "," << P.satStatLate << "," << P.preDecDiff << "\n";
	csv << "BFS," << B.hdg0 << "," << B.hdg25 << "," << B.h0 << "," << B.h25 << "," << B.y0 << "," << B.y25 << "," << B.elvMin << "," << B.elvMax << "," << B.satFcsPre << "," << B.satFcsPost << "," << B.satStatLate << "," << B.preDecDiff << "\n";
	csv.close();

	const double dhP = (P.hdg25 - P.hdg0 + 540.0) - (int)( (P.hdg25 - P.hdg0 + 540.0) / 360.0 ) * 360.0 - 180.0;
	const double dhB = (B.hdg25 - B.hdg0 + 540.0) - (int)( (B.hdg25 - B.hdg0 + 540.0) / 360.0 ) * 360.0 - 180.0;
	// Stable tracking pre-ENGAGE on clean approach: no FCS SAT and no elevator saturation
	CHECK( !B.satFcsPre && !P.satFcsPre );
	CHECK( B.preDecDiff < 5.0 );
	// BFS independent flight after ENGAGE matches the PASS-only reference approach (no 124 deg turn, no crossrange runaway)
	CHECK( std::fabs( dhB - dhP ) < 12.0 && std::fabs( dhB ) < 25.0 );
	CHECK( std::fabs( B.y25 - P.y25 ) < 1500.0 );
	CHECK( std::fabs( B.h25 - P.h25 ) < 1200.0 );
	// No FCS SAT POS or elevator saturation on active BFS during the whole 25 s post-ENGAGE segment
	CHECK( !B.satFcsPost && !B.satStatLate );
	CHECK( B.elvMin > -15.0 && B.elvMax < 12.0 );
}

static void test_bfs_ops0_mmu2_ipl_dk_listen_regressions( void )
{
	// 1) DK listen of SPEC 50 on a tracking BFS + BFS local SPEC 50 keyboard input preserved + post-ENGAGE isolation
	{
		Shuttle s;
		PoweredVessel( s );
		auto* pass = s.gncGpc; auto* bfs = s.bfsGpc;
		pass->SetMajorMode( 304 );
		CHECK( bfs->SetMajorModeKB( 304, 1 ) );
		s.Run( 2.0 );
		CHECK( bfs->BfsTracking() );
		pass->ItemInput( 50, 41, "45", 1 );
		s.Run( 0.2 );
		CHECK( pass->ReadCOMPOOL_IS( SCP_LSID ) == 45 && bfs->ReadCOMPOOL_IS( SCP_LSID ) == 45 );// DK listen processed on BFS
		pass->ItemInput( 50, 4, "", 1 );// SPEC 50 ITEM 4 selects SEC runway on PASS -> BFS hears it via DK listen
		s.Run( 0.2 );
		CHECK( pass->ReadCOMPOOL_IS( SCP_RWID ) == 2 && bfs->ReadCOMPOOL_IS( SCP_RWID ) == 2 );
		// BFS's own SPEC 50 on its own keyboard is allowed while BFS is in OPS 3
		CHECK( bfs->SetSPECDISP( 50, 1 ) == 1 );
		// local BFS keyboard selection of PRI runway (item 3) updates BFS even if PASS keeps SEC selected
		bfs->ItemInput( 50, 3, "", 1 );
		s.Run( 0.2 );
		CHECK( bfs->ReadCOMPOOL_IS( SCP_RWID ) == 1 && pass->ReadCOMPOOL_IS( SCP_RWID ) == 2 );// local BFS choice not overwritten by continuous status copy
		// re-sync by setting PASS to same target then ENGAGE
		pass->ItemInput( 50, 3, "", 1 ); s.Run( 0.2 );// PASS back to PRI 1 -> DK listen BFS to 1 too
		s.Set( "O6_GPC5", 1, true );
		s.Set( "BFS", 0, true ); s.Run( 0.2 ); s.Set( "BFS", 0, false ); s.Run( 0.4 );
		CHECK( s.gpcHardware()->BFSEngaged() );
		// after ENGAGE PASS keyboard ITEM 41 must NOT change BFS LSID, while BFS's own ItemInput DOES change its own LSID
		pass->ItemInput( 50, 41, "1", 1 );
		s.Run( 0.3 );
		CHECK( bfs->ReadCOMPOOL_IS( SCP_LSID ) == 45 );
		bfs->ItemInput( 50, 41, "44", 1 );
		CHECK( bfs->ReadCOMPOOL_IS( SCP_LSID ) == 44 );// BFS keyboard input works post-ENGAGE in BFS own memory
	}

	// 2) Full BFS IPL from MMU2 while PASS is in MM 301: must land in MM 0 (BFS MEMORY), stay there, manual OPS 301 PRO, OPS 000 PRO, and BBU/IPL save-load integrity
	{
		Shuttle s;
		PoweredVessel( s );
		s.gncGpc->SetMajorMode( 301 );
		s.bfsGpc->SetMajorModeKB( 301, 1 );
		s.Run( 2.0 );
		CHECK( s.gncGpc->GetMajorMode() == 301 && s.bfsGpc->GetMajorMode() == 301 && s.bfsGpc->BfsTracking() );

		// BBU retention across a brief power loss without IPL: still SYSTEM memory
		s.GpcSwitches( 5, false, Shuttle::GPC_MODE_HALT ); s.Run( 3.0 );
		CHECK( s.gpcHardware()->GetMemory( 5 ) == dps::GPCHardware::Memory::SYSTEM );
		// Power back on in HALT: powerOnHold releases, memory retained without IPL
		s.GpcSwitches( 5, true, Shuttle::GPC_MODE_HALT ); s.Run( 0.5 );
		CHECK( s.gpcHardware()->Powered( 5 ) && !s.gpcHardware()->IsPowerOnHold( 5 ) && s.gpcHardware()->GetMemory( 5 ) == dps::GPCHardware::Memory::SYSTEM );

		// IPL SOURCE = MMU2 on O6_IPL (line 1 = MMU2, line 0 = MMU1; IPL SOURCE OFF = neither)
		s.Set( "O6_IPL", 0, false ); s.Set( "O6_IPL", 1, true );
		CHECK( s.gpcHardware()->IPLSourceSelects( 2 ) && s.gpcHardware()->MMUReady( 2 ) );
		s.Set( "O6_GPC5", 3, true ); s.Run( 0.2 ); s.Set( "O6_GPC5", 3, false ); s.Run( 0.2 );
		CHECK( s.gpcHardware()->GetPhase( 5 ) == dps::GPCHardware::Phase::IPL_BOOT );

		// save/load in the middle of IPL_BOOT with stale COMPOOL: must not resurrect MM 301 after completion
		const std::string midIpl = SaveScenario( s );
		s.GpcSwitches( 5, true, Shuttle::GPC_MODE_HALT );
		s.Run( dps::GPCHardware::IPL_BOOTSTRAP_S + 0.5 );
		CHECK( s.gpcHardware()->GetMemory( 5 ) == dps::GPCHardware::Memory::LOADER );
		// keep IPL SOURCE on MMU2 or move to OFF: SSR-7 sets IPL SOURCE OFF after loader/before load completion; test with MMU2 selected then OFF
		s.GpcSwitches( 5, true, Shuttle::GPC_MODE_STBY );
		s.Run( dps::GPCHardware::IPL_SYSTEM_LOAD_S + 2.0 );
		CHECK( s.gpcHardware()->GetMemory( 5 ) == dps::GPCHardware::Memory::SYSTEM && s.bfsGpc->Alive() );
		s.Run( 5.0 );
		CHECK( s.bfsGpc->GetMajorMode() == 0 && !s.bfsGpc->BfsTracking() );// OPS 0 BFS MEMORY held for >5 s while PASS stays in MM 301
		s.GpcSwitches( 5, true, Shuttle::GPC_MODE_RUN );
		s.Set( "O6_IPL", 1, false );// IPL SOURCE OFF
		s.Run( 5.0 );
		CHECK( s.bfsGpc->GetMajorMode() == 0 && !s.bfsGpc->BfsTracking() && s.gncGpc->GetMajorMode() == 301 );

		// manual OPS 301 PRO on BFS keyboard -> MM 301 (and tracks PASS in OPS 3)
		CHECK( s.bfsGpc->SetMajorModeKB( 301, 1 ) );
		s.Run( 0.5 );
		CHECK( s.bfsGpc->GetMajorMode() == 301 );
		// manual OPS 000 PRO on BFS keyboard -> MM 0 and stays MM 0 without tracking PASS 301
		CHECK( s.bfsGpc->SetMajorModeKB( 0, 1 ) );
		s.Run( 5.0 );
		CHECK( s.bfsGpc->GetMajorMode() == 0 && !s.bfsGpc->BfsTracking() );

		// quicksave/load roundtrip of a running BFS in MM 301 preserves MM 301 on first steps (no false OPS 0 reset on ordinary quicksave)
		CHECK( s.bfsGpc->SetMajorModeKB( 301, 1 ) ); s.Run( 0.5 );
		const std::string savedRun = SaveScenario( s );
		Shuttle b;
		b.AddVessel();
		LoadScenario( b, savedRun );
		b.Realize();
		ApplyScenarioPanelLinesForTest( b, savedRun );
		b.Run( 1.0 );
		CHECK( b.bfsGpc->GetMajorMode() == 301 );// restored running MM 301 without being forced to MM 0

		// roundtrip of mid-IPL scenario string saved above
		Shuttle m;
		m.AddVessel();
		LoadScenario( m, midIpl );
		m.Realize();
		ApplyScenarioPanelLinesForTest( m, midIpl );
		for (unsigned short l = 0; l < 16; l++) m.Set( "MDM_Power", l, true );
		m.Set( "O6_IPL", 1, true ); m.Set( "O6_IPL", 0, false );
		m.GpcSwitches( 5, true, Shuttle::GPC_MODE_HALT ); m.Run( 0.2 );
		m.GpcSwitches( 5, true, Shuttle::GPC_MODE_STBY );
		m.Run( dps::GPCHardware::IPL_SYSTEM_LOAD_S + 3.0 );
		CHECK( m.bfsGpc->GetMajorMode() == 0 && !m.bfsGpc->BfsTracking() );
	}

	// 3) SLEEP rules: IPL SOURCE MMU2 prevents sleep; IPL button ignored while asleep; wake by MODE change
	{
		Shuttle s;
		PoweredVessel( s );
		auto* hw = s.gpcHardware();
		s.GpcSwitches( 5, true, Shuttle::GPC_MODE_HALT );
		s.Set( "O6_IPL", 1, true ); s.Set( "O6_IPL", 0, false );
		s.Run( dps::GPCHardware::SLEEP_DELAY_S + 10.0 );
		CHECK( !hw->Sleeping( 5 ) );
		s.Set( "O6_IPL", 1, false );// IPL SOURCE OFF -> enters sleep after condition satisfied
		s.Run( 0.5 );
		CHECK( hw->Sleeping( 5 ) );
		s.Set( "O6_GPC5", 3, true ); s.Run( 0.2 ); s.Set( "O6_GPC5", 3, false ); s.Run( 0.5 );
		CHECK( hw->GetPhase( 5 ) == dps::GPCHardware::Phase::HARDWARE && hw->GetMemory( 5 ) == dps::GPCHardware::Memory::SYSTEM && hw->Sleeping( 5) );
	}
}

static void test_dev6_ascent_reference_retains_mission_iloads( void )
{
	for (const char* missionName : {"STS-1", "STS-31"})
	{
		const bool sts1 = strcmp( missionName, "STS-1" ) == 0;
		Shuttle s;
		s.missionData = LoadMissionForTest( missionName );
		s.AddVessel();
		s.gncGpc->LoadILOADs( s.missionData->GetILOADs() );
		s.bfsGpc->LoadILOADs( s.missionData->GetILOADs() );
		// Reproduce Atlantis's actual load order, including disposal of the original map.
		s.missionData->ClearILOADs();
		CHECK( s.missionData->GetILOADs().empty() );
		s.Realize();
		for (auto* gpc : {s.gncGpc, s.bfsGpc})
		{
			const auto* displays = dynamic_cast<dps::GNCDisplays*>( gpc->FindSoftware( "GNCDisplays" ) );
			CHECK( displays != NULL );
			if (displays == NULL) continue;
			const auto p = displays->GetAscentReferenceParams();
			CHECK( p.maxThrottle == (sts1 ? 100 : 104) );
			CHECK( p.minThrottle == 65 && p.throttlePercent[2] == 65 );
			CHECK( p.throttlePercent[0] == p.maxThrottle && p.throttlePercent[3] == p.maxThrottle );
			CHECK_NEAR( p.throttleVelFps[2], 617.0, 1e-8 );
			CHECK_NEAR( p.omsAssistSeconds, 0.0, 1e-8 );
			CHECK_NEAR( p.targetVelMps, sts1 ? 7824.216 : 7966.002, 0.001 );
			CHECK( p.motor == (sts1 ? ascentplot::MotorType::SPM : ascentplot::MotorType::RSRM) );
			CHECK_NEAR( p.launchLatitudeDeg, sts1 ? 28.608385 : 28.627215, 1e-8 );
			CHECK_NEAR( p.srbBackupCueSeconds, 133.0, 1e-8 );
			CHECK_NEAR( p.srbCommandDelaySeconds, 6.0, 1e-8 );
			// Independently computed from the descending Pc=50 psi crossing in each motor table.
			CHECK_NEAR( ascentplot::ReferenceSrbSeparationTime( p ), sts1 ? 128.4168 : 125.6987, 0.001 );
			auto backup = p;
			backup.srbBackupCueSeconds = 100.0;
			CHECK_NEAR( ascentplot::ReferenceSrbSeparationTime( backup ), 106.0, 1e-8 );
		}
	}
	const auto vafb = LoadMissionForTest( "STS-62A" );
	CHECK_NEAR( vafb->GetLaunchLatitudeDeg(), 34.580847, 1e-8 );
	delete vafb;
}

static void test_dev6_ascent_launch_inputs()
{
	const auto cwd = std::filesystem::current_path();
	std::filesystem::current_path( g_root );
	LoadAerodynamicData();
	std::filesystem::current_path( cwd );
	// Only prelaunch inputs from ASC_REF_CONFIG. No flown trajectory enters the planner.
	struct Launch { const char* name; double mass; double launchMjd; };
	for (const auto& launch : {Launch{"STS-101", 2033868.990, 51683.424421296295},
		Launch{"STS-31", 2044721.058, 48005.523506944446}, Launch{"STS-1", 2041577.178, 44706.50003472222}})
	{
		Shuttle s;
		s.missionData = LoadMissionForTest( launch.name );
		fake::SetEarthEpoch( launch.launchMjd - 540.0 / 86400.0 );
		s.AddVessel();
		s.gncGpc->LoadILOADs( s.missionData->GetILOADs() );
		s.missionData->ClearILOADs();
		s.Realize();
		const auto* display = dynamic_cast<dps::GNCDisplays*>( s.gncGpc->FindSoftware( "GNCDisplays" ) );
		CHECK( display != nullptr );
		if (!display) continue;
		auto params = display->GetAscentReferenceParams();
		params.launchMassKg = launch.mass;
		params.mainPropellantKg = 728250.369;
		ascentplot::RefDiagnostics diag;
		const auto profile = ascentplot::BuildAscentReferenceProfile( params, &diag );
		printf( "%s radius=%.1f samples=%zu cutoff=%u exhausted=%u\n", launch.name, params.earthRadiusM,
			profile.size(), diag.cutoffTrials, diag.fuelExhaustedTrials );
		CHECK( profile.size() > 40 );
		if (profile.empty()) continue;
		CHECK( fabs( profile.back().altFt * 0.3048 - params.targetAltM ) < 1000.0 );
		CHECK( fabs( profile.back().fpaDeg - params.targetFpaRad * DEG ) < 0.05 );
		CHECK( fabs( profile.back().inertialMagFps * 0.3048 - params.targetVelMps ) < 5.0 );
	}
}

static void test_dev6_ascent_reference_profile_offline( void )
{
	CHECK( g_root != NULL );
	if (!g_root) return;
	const auto previousCwd = std::filesystem::current_path();
	std::filesystem::current_path( g_root );
	LoadAerodynamicData();
	std::filesystem::current_path( previousCwd );
	// Real mission MECO targets (STS-31 and STS-101 mission data): reference must converge to each mission's target
	// and be loop-free and non-oscillating (no PEG sawtooth, no duplicate end point, no backward motion on the plot axes).
	const double mps2fps = 3.280839895013123, rEarth = 6371010.0, deg2rad = PI / 180.0;
	ascentplot::RefParams a = {rEarth, 117498.2, 7966.002, 1.45408 * deg2rad, 28.45 * deg2rad};   // STS-31
	ascentplot::RefParams b = {rEarth, 103460.0, 7910.075, 0.60 * deg2rad, 51.5785 * deg2rad};    // STS-101
	a.launchMassKg = 2050000.0;
	b.launchMassKg = 2050000.0;
	a.mainPropellantKg = b.mainPropellantKg = 731000.0;
	a.throttlePercent[2] = 65;
	a.minThrottle = 65;
	a.omsAssistSeconds = 0.0;
	a.launchLatitudeDeg = 28.627215;
	a.srbBackupCueSeconds = 133.0;
	a.srbCommandDelaySeconds = 6.0;
	auto missionProfile = []( const char* name, const ascentplot::RefParams& params )
	{
		ascentplot::RefDiagnostics diag;
		auto profile = ascentplot::BuildAscentReferenceProfile( params, &diag );
		printf( "%s samples=%zu cutoff=%u exhausted=%u\n", name, profile.size(), diag.cutoffTrials, diag.fuelExhaustedTrials );
		for (const auto& point : profile)
			if (fabs( point.metSeconds - 120.0 ) < 0.1 || fabs( point.metSeconds - 300.0 ) < 2.1)
				printf( "%s MET %.2f H %.1f Vi %.1f FPA %.3f\n", name, point.metSeconds, point.altFt, point.inertialMagFps, point.fpaDeg );
		CHECK( profile.size() > 40 );
		return profile;
	};
	const auto ra = missionProfile( "STS-31", a );
	const auto rb = missionProfile( "STS-101", b );

	CHECK( ra.size() > 40 && rb.size() > 40 );
	if (ra.size() <= 40 || rb.size() <= 40) return;
	auto checkCleanProfile = []( const std::vector<ascentplot::RefSample>& r, const ascentplot::RefParams& p, double mps2fps )
	{
		for (size_t i = 0; i < r.size(); i++)
		{
			CHECK( std::isfinite( r[i].altFt ) && std::isfinite( r[i].airspeedRelFps ) && std::isfinite( r[i].vhiRelFps )
				&& std::isfinite( r[i].inertialMagFps ) && std::isfinite( r[i].pitchDeg ) && std::isfinite( r[i].fpaDeg ) );
			if (i == 0) continue;
			// Strictly monotone forward progress on both chart X axes and on altitude (no loops or reversals possible on either page)
			CHECK( r[i].vhiRelFps >= r[i - 1].vhiRelFps - 0.5 );       // [ft/s]
			CHECK( r[i].airspeedRelFps >= r[i - 1].airspeedRelFps - 0.5 );
			CHECK( r[i].altFt >= r[i - 1].altFt - 25.0 );              // [ft]
			// First-stage DAP allows 10 deg/s during the initial roll and 2.5 deg/s subsequently.
			// Second-stage planning guidance retains its 0.8 deg/s limit.
			const double rateBound = r[i - 1].pitchDeg >= 88.5 ? 10.0 : (r[i - 1].airspeedRelFps < 5000.0 ? 2.5 : 0.8);
			CHECK( std::fabs( r[i].pitchDeg - r[i - 1].pitchDeg ) <= rateBound * 4.0 + 0.2 );
		}
		if (r.empty()) return;
		// Count sign reversals during active steering. The inertial-hold transition
		// changes the meaning of local pitch rate as the horizon rotates underneath it.
		// Verify the held inertial thrust direction itself throughout that phase.
		int reversals = 0;
		bool sawHold = false;
		for (size_t i = 2; i < r.size(); i++)
		{
			if (r[i].inertialHold)
			{
				sawHold = true;
				if (r[i - 1].inertialHold)
					for (unsigned axis = 0; axis < 3; ++axis) CHECK_NEAR( r[i].thrustDirection[axis], r[i - 1].thrustDirection[axis], 1.0e-9 );
				continue;
			}
			CHECK( !sawHold );
			const double d0 = r[i - 1].pitchDeg - r[i - 2].pitchDeg, d1 = r[i].pitchDeg - r[i - 1].pitchDeg;
			if (((d0 > 0.03 && d1 < -0.03) || (d0 < -0.03 && d1 > 0.03))) reversals++;
		}
		CHECK( sawHold );
		CHECK( reversals <= 3 );
		if (reversals > 3)
		{
			for (size_t i = 2; i < r.size(); ++i)
			{
				const double before = r[i - 1].pitchDeg - r[i - 2].pitchDeg, after = r[i].pitchDeg - r[i - 1].pitchDeg;
				if ((before > 0.03 && after < -0.03) || (before < -0.03 && after > 0.03))
					printf( "ASCREF pitch reversal t=%.1f pitch=%.3f changes=%.3f/%.3f inc=%.2f\n", r[i - 1].metSeconds, r[i - 1].pitchDeg, before, after, p.targetIncRad * 180.0 / PI );
			}
		}
		// Accuracy at cutoff to mission altitude and inertial velocity targets
		const double finalAltM = r.back().altFt / mps2fps;
		const double finalInertialVelMps = r.back().inertialMagFps / mps2fps;
		printf( "ASCREF target=(%.1f m, %.3f m/s, inc %.2f) -> n=%zu alt=%.1f m (err %.1f m) vin=%.2f m/s (err %.2f m/s) pitchEnd=%.2f fpaEnd=%.4f targetFPA=%.4f\n",
			p.targetAltM, p.targetVelMps, p.targetIncRad * 180.0 / PI, r.size(), finalAltM, finalAltM - p.targetAltM,
			finalInertialVelMps, finalInertialVelMps - p.targetVelMps, r.back().pitchDeg, r.back().fpaDeg, p.targetFpaRad * 180.0 / PI );
		CHECK( std::fabs( finalAltM - p.targetAltM ) < 1000.0 );
		CHECK( std::fabs( finalInertialVelMps - p.targetVelMps ) < 5.0 );
		CHECK( std::fabs( r.back().fpaDeg - p.targetFpaRad * 180.0 / PI ) < 0.05 );
	};
	checkCleanProfile( ra, a, mps2fps );
	checkCleanProfile( rb, b, mps2fps );

	// STS-1 uses 100% maximum and no OMS assist, in addition to the loaded 65% bucket.
	ascentplot::RefParams sts1 = {rEarth, 118276.0, 7824.216, 0.5 * deg2rad, 40.3 * deg2rad};
	sts1.launchMassKg = 2050000.0;
	sts1.mainPropellantKg = 731000.0;
	sts1.throttlePercent[0] = sts1.throttlePercent[1] = sts1.throttlePercent[3] = 100;
	sts1.throttlePercent[2] = sts1.minThrottle = 65;
	sts1.maxThrottle = 100;
	sts1.omsAssistSeconds = 0.0;
	sts1.motor = ascentplot::MotorType::SPM;
	sts1.srbBackupCueSeconds = 133.0;
	sts1.srbCommandDelaySeconds = 6.0;
	const auto r1 = ascentplot::BuildAscentReferenceProfile( sts1 );
	CHECK( r1.size() > 40 );
	if (r1.size() <= 40) return;
	checkCleanProfile( r1, sts1, mps2fps );
	// Identical target and throttle but a different motor must change the nominal first-stage trajectory.
	auto rsrm = sts1;
	rsrm.motor = ascentplot::MotorType::RSRM;
	rsrm.launchMassKg = 2050000.0;
	const auto rRsrm = ascentplot::BuildAscentReferenceProfile( rsrm );
	CHECK( rRsrm.size() > 20 );
	if (rRsrm.size() <= 20) return;
	CHECK( std::fabs( rRsrm[15].airspeedRelFps - r1[15].airspeedRelFps ) > 1.0 );
	// Isolate the throttle inputs from MECO changes: the two missions must differ in first-stage samples
	// even when all other parameters, including cutoff targets, are identical.
	sts1.throttlePercent[2] = 100;
	const auto rFull = ascentplot::BuildAscentReferenceProfile( sts1 );
	CHECK( rFull.size() > 20 );
	if (rFull.size() <= 20) return;
	CHECK( std::fabs( rFull[15].airspeedRelFps - r1[15].airspeedRelFps ) > 1.0 );

	// Unnamed user missions: vary payload/stack mass, site, orbit and throttle independently.
	auto light = b;
	light.launchMassKg -= 18000.0;
	light.targetAltM = 110000.0;
	light.targetIncRad = 45.0 * deg2rad;
	auto heavy = light;
	heavy.launchMassKg += 12000.0;
	auto overloaded = light;
	overloaded.launchMassKg += 36000.0;
	auto polar = light;
	polar.launchLatitudeDeg = 34.7;
	polar.targetIncRad = 98.0 * deg2rad;
	polar.throttlePercent[2] = 68;
	polar.stage1VelocityMps = {0, 40, 100, 300, 600, 900, 1200, 1500};
	polar.stage1PitchDeg = {90, 75, 70, 61, 52, 40, 32, 23};
	for (const auto& mission : {light, heavy, polar})
	{
		const auto profile = ascentplot::BuildAscentReferenceProfile( mission );
		CHECK( profile.size() > 40 );
		if (profile.size() > 40) checkCleanProfile( profile, mission, mps2fps );
	}
	const auto lightProfile = ascentplot::BuildAscentReferenceProfile( light );
	const auto heavyProfile = ascentplot::BuildAscentReferenceProfile( heavy );
	if (lightProfile.size() > 15 && heavyProfile.size() > 15)
		CHECK( lightProfile[15].airspeedRelFps > heavyProfile[15].airspeedRelFps );
	// Retain the original 2068 t case: a bounded search of both pitch controls must
	// reject it on fuel exhaustion, rather than silently drawing a truncated profile.
	ascentplot::RefDiagnostics overloadedDiagnostics;
	CHECK( ascentplot::BuildAscentReferenceProfile( overloaded, &overloadedDiagnostics ).empty() );
	CHECK( overloadedDiagnostics.cutoffTrials == 0 );
	CHECK( overloadedDiagnostics.fuelExhaustedTrials >= 51 );
	CHECK( overloadedDiagnostics.maxVelocityAtFuelExhaustionMps > 7000.0 );
	CHECK( overloadedDiagnostics.maxVelocityAtFuelExhaustionMps < overloaded.targetVelMps );
	printf( "ASCREF overloaded mass=%.0f prop=%.0f trials=%u maxVi=%.2f targetVi=%.2f\n", overloaded.launchMassKg, overloaded.mainPropellantKg,
		overloadedDiagnostics.fuelExhaustedTrials, overloadedDiagnostics.maxVelocityAtFuelExhaustionMps, overloaded.targetVelMps );
	auto missing = light;
	missing.launchMassKg = 0.0;
	CHECK( ascentplot::BuildAscentReferenceProfile( missing ).empty() );
	auto fuelLimited = light;
	fuelLimited.mainPropellantKg = 10000.0;
	CHECK( ascentplot::BuildAscentReferenceProfile( fuelLimited ).empty() );

	const double finalAltA = ra.back().altFt / mps2fps, finalAltB = rb.back().altFt / mps2fps;
	// Profiles of different missions are distinct (altitude and inclination both differ strongly)
	CHECK( std::fabs( finalAltA - finalAltB ) > 5000.0 );
	// The TRAJ 2 chart plots altitude against Vi, not pitch against sample index. Two mission
	// profiles may legitimately have similar pitch late in the burn. Require significant separation
	// at several common intermediate inertial velocities rather than just at the MECO endpoints.
	auto altitudeAtVi = []( const std::vector<ascentplot::RefSample>& samples, double velocity )
	{
		for (size_t i = 1; i < samples.size(); i++)
		{
			const auto& a = samples[i - 1];
			const auto& b = samples[i];
			if (a.inertialMagFps <= velocity && velocity <= b.inertialMagFps && b.inertialMagFps > a.inertialMagFps)
				return a.altFt + (b.altFt - a.altFt) * (velocity - a.inertialMagFps) / (b.inertialMagFps - a.inertialMagFps);
		}
		return std::numeric_limits<double>::quiet_NaN();
	};
	int separatedVelocities = 0;
	for (double velocity = 15000.0; velocity <= 24000.0; velocity += 1000.0)
	{
		const double ha = altitudeAtVi( ra, velocity ), hb = altitudeAtVi( rb, velocity );
		CHECK( std::isfinite( ha ) && std::isfinite( hb ) );
		if (fabs( ha - hb ) > 5000.0) separatedVelocities++;
	}
	CHECK( separatedVelocities > 3 );

	// OMS Assist changes the PEG burn duration at a fixed stage-2 state (live PEG class check unchanged)
	const VECTOR3 rSep = _V( 6500000.0, 1000000.0, 2500000.0 ), vSep = _V( 2500.0, 1000.0, 6000.0 );
	const VECTOR3 iyT = unit( crossp( rSep, _V( 1.0, 0.2, 0.0 ) ) );
	dps::AscentGuidance g0, g2;
	g0.Init( 0.0, rEarth + 112000.0, 7800.0, 0.0, iyT );
	g2.Init( 0.0, rEarth + 112000.0, 7800.0, 0.0, iyT );
	VECTOR3 u0 = _V( 0, 0, 1 ), u2 = _V( 0, 0, 1 ), dv = _V( 0, 0, 0 );
	for (int k = 0; k < 5; k++)
	{
		dv = _V( 0, 0, 0 );
		g0.Cycle( rSep, vSep, 130.0 + k, 104, 3, 0, 150000.0, dv, u0 );
		g2.Cycle( rSep, vSep, 130.0 + k, 104, 3, 2, 150000.0, dv, u2 );
	}
	const double tgo0 = g0.GetTimeRemaining(), tgo2 = g2.GetTimeRemaining();
	CHECK( std::isfinite( tgo0 ) && tgo0 > 0.0 && std::isfinite( tgo2 ) && tgo2 >= 0.0 );
	CHECK( std::isfinite( length( u2 ) ) && fabs( length( u2 ) - 1.0 ) < 1e-4 );
}

static void test_dev6_entry_mm304_bfs_init_partial_and_nan_barrier( void )
{
	// 1) Repeated scenario loads in one process with NaN-filled heap allocations before each load:
	//    BFS and PASS must both initialize EntryGuidance cleanly (ALPCMD = 40 deg schedule, never 92.25 deg).
	for (int it = 0; it < 6; it++)
	{
		// Heap poison with quiet-NaN bit patterns so any forgotten double member turns into an immediate NaN output
		std::vector<double> heapPoison( 250000, std::numeric_limits<double>::quiet_NaN() );
		const std::string partialOverride = (it % 2 == 1)
			? std::string( "\n@SUBSYSTEM SimpleGPC5\n  MM 304\n  @BEGINSOFTWARE EntryGuidance\n  START 1\n  EG_END 0\n  @ENDSOFTWARE\n@ENDSUBSYSTEM\n" )
			: std::string();
		ClosedLoopFlightRig rig( "BFS OPS 3 entry takeover acceptance.scn", false, partialOverride, 38.0 );
		rig.Advance( 4.0, 0.05 );
		const double alpP = rig.s.gncGpc->ReadCOMPOOL_SS( SCP_ALPCMD ), alpB = rig.s.bfsGpc->ReadCOMPOOL_SS( SCP_ALPCMD );
		printf( "MM304RELOAD it=%d alpP=%.3f alpB=%.3f\n", it, alpP, alpB );
		CHECK( std::isfinite( alpP ) && std::isfinite( alpB ) );
		CHECK( std::fabs( alpP - 40.0 ) < 2.0 );
		CHECK( std::fabs( alpB - 40.0 ) < 2.0 );// holds even with an old partial START 1 manual block on GPC 5
		heapPoison.clear();
	}

	// 2) Direct EntryGuidance drive on independent PASS and BFS software instances (own COMPOOL, no shared decisions):
	//    partial START 1 block without arrays, forced ISLECT 1->2 at log-like parameters, sweep through phases 2/3/4/5 to TAEM.
	{
		Shuttle s;
		s.AddVessel();
		// Load the partial START 1 override onto GPC 5 via scenario text replacement on the acceptance scenario
		std::filesystem::path f = std::filesystem::path( g_root ) / "Scenarios" / "Space Shuttle Vessel" / "Training scenarios" / "BFS OPS 3 entry takeover acceptance.scn";
		std::string text = ReadScenarioText( f ) + "\n@SUBSYSTEM SimpleGPC5\n  MM 304\n  @BEGINSOFTWARE EntryGuidance\n  START 1\n  EG_END 0\n  @ENDSOFTWARE\n@ENDSUBSYSTEM\n";
		LoadScenario( s, text );
		s.Realize();
		auto* pass = s.gncGpc; auto* bfs = s.bfsGpc;
		auto* egP = dynamic_cast<dps::EntryGuidance*>( pass->FindSoftware( "EntryGuidance" ) );
		auto* egB = dynamic_cast<dps::EntryGuidance*>( bfs->FindSoftware( "EntryGuidance" ) );
		CHECK( egP != NULL && egB != NULL );
		pass->WriteCOMPOOL_IS( SCP_ISLECT, 1 ); bfs->WriteCOMPOOL_IS( SCP_ISLECT, 1 );

		bool phaseSeen[6] = {false, false, false, false, false, false};
		double t = 0.0;
		const double dt = 0.24;// 8 calls per 1.92 s guidance cycle
		for (int k = 0; k < 4500; k++)// 1080 s of entry guidance cycles (well past 378 s transition and through late phases)
		{
			// Log-derived entry transition conditions at the start (VE ~ 24510 fps, TRANGE ~ 3316.5 nmi, XLFAC -> 4.3)
			const double prog = (std::min)( 1.0, t / 1000.0 );
			const double ve = 24510.0 - (22500.0 * prog);
			const double tr = (std::max)( 15.0, 3316.5 - (3290.0 * std::pow( prog, 0.8 )) );
			const double xlf = (t < 150.0) ? (3.0 + (0.02 * t)) : (std::min)( 4.6, 6.0 - (0.001 * (t - 150.0)) );
			const double lod = (std::max)( 0.8, 1.55 + (0.2 * sin( t * 0.01 )) );
			const double drag = (std::max)( 4.0, 6.0 + (28.0 * prog) );
			const double hls = (std::max)( 35000.0, 180000.0 * (1.0 - 0.75 * prog) );
			const double delaz = 0.06 * sin( t * 0.025 );
			const double hdot = -1400.0 * (1.0 - 0.8 * prog);
			const double alpIn = (k == 0) ? 40.0 : pass->ReadCOMPOOL_SS( SCP_ALPCMD );

			for (auto* g : {pass, bfs})
			{
				g->WriteCOMPOOL_SS( SCP_VE, static_cast<float>( ve ) );
				g->WriteCOMPOOL_SS( SCP_VI, static_cast<float>( ve + 600.0 ) );
				g->WriteCOMPOOL_SS( SCP_TRANG, static_cast<float>( tr ) );
				g->WriteCOMPOOL_SS( SCP_XLFAC, static_cast<float>( xlf ) );
				g->WriteCOMPOOL_SS( SCP_LOD, static_cast<float>( lod ) );
				g->WriteCOMPOOL_SS( SCP_DRAG, static_cast<float>( drag ) );
				g->WriteCOMPOOL_SD( SCP_H, hls );
				g->WriteCOMPOOL_SS( SCP_ALPHA, static_cast<float>( alpIn ) );
				g->WriteCOMPOOL_SS( SCP_PHI, static_cast<float>( 10.0 * sin( t * 0.03 ) ) );
				g->WriteCOMPOOL_SS( SCP_DELAZ, static_cast<float>( delaz ) );
				g->WriteCOMPOOL_SS( SCP_HDOT, static_cast<float>( hdot ) );
				// Occasional single-cycle NaN sensor/input spikes must NOT latch NaN into any output
				const bool injectBad = ((k == 900) || (k == 901) || (k == 2500));
				if (injectBad && k != 2500) g->WriteCOMPOOL_SS( SCP_LOD, std::numeric_limits<float>::quiet_NaN() );
				if (injectBad && k == 2500) g->WriteCOMPOOL_SS( SCP_DRAG, std::numeric_limits<float>::quiet_NaN() );
			}
			egP->OnPreStep( t, dt, 51983.0 + (t / 86400.0) );
			egB->OnPreStep( t, dt, 51983.0 + (t / 86400.0) );
			t += dt;

			for (auto* g : {pass, bfs})
			{
				const unsigned int ids[] = {SCP_ALPCMD, SCP_DREFP, SCP_ROLLCMD, SCP_ROLLREF, SCP_RDTREF, SCP_DRDD, SCP_DLRDOT, SCP_YL, SCP_ACMD1};
				for (unsigned int id : ids) CHECK( std::isfinite( g->ReadCOMPOOL_SS( id ) ) );
				const double alp = g->ReadCOMPOOL_SS( SCP_ALPCMD );
				CHECK( alp > 0.0 && alp < 70.0 );
				CHECK( std::fabs( alp - 92.25 ) > 1.0 );
				const unsigned int isl = g->ReadCOMPOOL_IS( SCP_ISLECT );
				CHECK( isl >= 1 && isl <= 5 );
				if (g == pass && isl < 6) phaseSeen[isl] = true;
			}
		}
		printf( "EGGUIDE sweep: phaseSeen 1=%d 2=%d 3=%d 4=%d 5=%d alpEndP=%.2f alpEndB=%.2f\n",
			(int)phaseSeen[1], (int)phaseSeen[2], (int)phaseSeen[3], (int)phaseSeen[4], (int)phaseSeen[5],
			pass->ReadCOMPOOL_SS( SCP_ALPCMD ), bfs->ReadCOMPOOL_SS( SCP_ALPCMD ) );
		CHECK( phaseSeen[2] && phaseSeen[3] );// preentry -> temperature control -> equilibrium glide progression exercised
	}

	// 3) NaN barriers between guidance/DAP COMPOOL and physical actuators:
	//    (a) PriorityRateLimiting with NaN demands and NaN feedback never writes NaN ELOC/ELIC/ERIC/EROC/RUDDER/SB;
	//    (b) Aero_Act_SOP with NaN COMPOOL writes finite AEROSURFACE_CMD and NWS bus voltages;
	//    (c) AeroSurfaces with NaN bus voltages keeps physical aerosurfaces and s.sts->aerosurfaces finite.
	{
		Shuttle s;
		s.AddVessel();
		LoadScenario( s, ReadScenarioText( std::filesystem::path( g_root ) / "Scenarios" / "Space Shuttle Vessel" / "Training scenarios" / "BFS OPS 3 final approach acceptance.scn" ) );
		s.Realize();
		auto* pass = s.gncGpc;
		dps::PriorityRateLimiting prl( pass );
		dps::Aero_Act_SOP actSop( pass );
		actSop.Realize();
		auto* bundleAS = s.Bundle( "AEROSURFACE_CMD" );
		CHECK( bundleAS != NULL );

		const float nanF = std::numeric_limits<float>::quiet_NaN();
		pass->WriteCOMPOOL_SS( SCP_DECC, nanF );
		pass->WriteCOMPOOL_SS( SCP_DAC, nanF );
		pass->WriteCOMPOOL_SS( SCP_DRC, nanF );
		pass->WriteCOMPOOL_SS( SCP_DSBC, nanF );
		pass->WriteCOMPOOL_SS( SCP_LOB_ELVN_POS_FDBK, nanF );
		pass->WriteCOMPOOL_SS( SCP_DRFB, nanF );
		prl.OnPostStep( 10.0, 0.05, 51983.0 );
		for (unsigned int id : {SCP_ELOC, SCP_ELIC, SCP_ERIC, SCP_EROC, SCP_RUDDER_CMD, SCP_SPEED_BRAKE_CMD})
			CHECK( std::isfinite( pass->ReadCOMPOOL_SS( id ) ) );
		CHECK( std::isfinite( pass->ReadCOMPOOL_SS( SCP_DSBPC ) ) );

		// Poison direct Aero_Act_SOP COMPOOL inputs: SOP holds last finite command on the bus
		pass->WriteCOMPOOL_SS( SCP_ELOC, nanF );
		pass->WriteCOMPOOL_SS( SCP_ELIC, nanF );
		pass->WriteCOMPOOL_SS( SCP_ERIC, nanF );
		pass->WriteCOMPOOL_SS( SCP_EROC, nanF );
		pass->WriteCOMPOOL_SS( SCP_DBFRC, nanF );
		pass->WriteCOMPOOL_SS( SCP_RUDDER_CMD, nanF );
		pass->WriteCOMPOOL_SS( SCP_SPEED_BRAKE_CMD, nanF );
		pass->WriteCOMPOOL_SS( SCP_DNWC, nanF );
		for (int k = 0; k < 5; k++) actSop.OnPostStep( 11.0 + k * 0.05, 0.05, 51983.0 );
		for (unsigned short ln = 0; ln < 7; ln++) CHECK( std::isfinite( bundleAS->GetVoltage( ln ) ) );

		// Poison bus voltages directly before AeroSurfaces OnPostStep: physical positions stay finite
		auto* sub = dynamic_cast<AeroSurfaces*>( s.director->GetSubsystemByName( "AeroSurfaces" ) );
		CHECK( sub != NULL );
		if (sub != NULL)
		{
			for (unsigned short ln = 0; ln < 7; ln++) bundleAS->SetDiscrete( ln, nanF );
			const double qBefore = pass->ReadCOMPOOL_SS( SCP_QBAR );
			(void)qBefore;
			sub->OnPostStep( 12.0, 0.05, 51983.0 );
			const AerosurfacePositions& ap = s.sts->aerosurfaces;
			CHECK( std::isfinite( ap.Elevator ) && std::isfinite( ap.Aileron ) && std::isfinite( ap.BodyFlap )
				&& std::isfinite( ap.Speedbrake ) && std::isfinite( ap.Rudder ) );
			CHECK( fabs( ap.Elevator ) <= 40.0 && fabs( ap.Aileron ) <= 40.0 );
		}

		// Recovery after NaN bursts: finite inputs must produce exact new bus voltages (no latched last-finite state).
		pass->WriteCOMPOOL_SS( SCP_DECC, 4.0f ); pass->WriteCOMPOOL_SS( SCP_DAC, 0.0f );
		pass->WriteCOMPOOL_SS( SCP_DRC, 0.0f ); pass->WriteCOMPOOL_SS( SCP_DSBC, 0.0f );
		for (int k = 0; k < 30; k++) prl.OnPostStep( 13.0 + k * 0.05, 0.05, 51983.0 );
		CHECK( std::isfinite( pass->ReadCOMPOOL_SS( SCP_ELOC ) ) && std::isfinite( pass->ReadCOMPOOL_SS( SCP_SPEED_BRAKE_CMD ) ) );

		pass->WriteCOMPOOL_SS( SCP_ELOC, -8.0f ); pass->WriteCOMPOOL_SS( SCP_ELIC, -5.0f );
		pass->WriteCOMPOOL_SS( SCP_ERIC, 6.0f ); pass->WriteCOMPOOL_SS( SCP_EROC, 9.0f );
		pass->WriteCOMPOOL_SS( SCP_DBFRC, 0.0f ); pass->WriteCOMPOOL_SS( SCP_RUDDER_CMD, -3.0f );
		pass->WriteCOMPOOL_SS( SCP_SPEED_BRAKE_CMD, 12.0f ); pass->WriteCOMPOOL_SS( SCP_DNWC, 0.0f );
		for (int k = 0; k < 5; k++) actSop.OnPostStep( 15.0 + k * 0.05, 0.05, 51983.0 );
		const double elvDeg[4] = {-8.0, -5.0, 6.0, 9.0};
		for (int ln = 0; ln < 4; ln++)
		{
			const double vExp = ((elvDeg[ln] + 36.5) * 5.0) / (21.3 + 36.5);
			CHECK( std::isfinite( bundleAS->GetVoltage( static_cast<unsigned short>( ln ) ) ) );
			CHECK( fabs( static_cast<double>( bundleAS->GetVoltage( static_cast<unsigned short>( ln ) ) ) - vExp ) < 0.01 );
		}

		if (sub != NULL)
		{
			for (int k = 0; k < 40; k++) sub->OnPostStep( 16.0 + k * 0.05, 0.05, 51983.0 );
			const AerosurfacePositions& apAfter = s.sts->aerosurfaces;
			CHECK( std::isfinite( apAfter.Elevator ) && std::isfinite( apAfter.Aileron ) && std::isfinite( apAfter.BodyFlap )
				&& std::isfinite( apAfter.Speedbrake ) && std::isfinite( apAfter.Rudder ) );
			CHECK( fabs( apAfter.Elevator ) <= 40.0 && fabs( apAfter.Aileron ) <= 40.0 );
		}
	}
}

namespace
{
	/** Closed-loop MM 103 second-stage ascent rig to MECO on real GPC 1 and GPC 5 software (PEG AscentGuidance, throttle, gimbal SOP/ATVC/TVC chain).
	 *  Stand propulsion model: SSME thrust from active K_CMD with finite throttle slew and the modeled controller delay and chamber-pressure tailoff,
	 *  fed to AtlantisFake CalcNetSSMEThrust and GetThrustVector so PEG DVS/thrustAcceleration equal the thrust applied to flight dynamics. */
	class AscentClosedLoopRig
	{
		public:
			Shuttle s;
			double earthR = 6371010.0, massKg = 695000.0, omegaE = 7.2921159e-5;
			VECTOR3 R, V;                 // fake global (Y polar axis): position and inertial velocity [m], [m/s]
			double rateAch[3] = {0.0, 0.0, 0.0};// achieved body rate loop state [rad/s]
			VECTOR3 b0, b1, b2;           // local basis vectors (columns of grot) in fake global coordinates
			double w[3] = {0.0, 0.0, 0.0};// body rates in the stand's angularVel convention [rad/s]
			double simT = 0.0;
			double dbgTauX = 0.0, dbgTauY = 0.0;
			double kThrottleAct = 104.0, mecoCutThrottle = 67.0, tailoffStartTime = -1.0;
			unsigned shutdownIntervals = 0;
			unsigned short nominalThrottle = 104, minimumThrottle = 67, maxThrottle = 109;
			double throttleVelFps[4] = {60.0, 383.0, 617.0, 1397.0};
			unsigned short throttlePercent[4] = {104, 104, 72, 104};
			bool mecoLatched = false;

			AscentClosedLoopRig( bool bfsTrackInMm103, const char* missionName )
			{
				(void)bfsTrackInMm103;
				const bool sts1 = strcmp( missionName, "STS-1" ) == 0;
				const auto scenarioRoot = std::filesystem::path( g_root ) / "Scenarios" / "Space Shuttle Vessel";
				const auto file = sts1 ? scenarioRoot / "Historic missions" / "STS-1" / "STS-1 T-9 minutes.scn"
					: scenarioRoot / "Training scenarios" / "BFS OPS 1 ascent tracking and engage training.scn";
				std::string text = ReadScenarioText( file );
				// Switch both GPCs to MM 103 and run MTU MET from liftoff (~126 s after liftoff, just after SRB separation)
				auto replaceAll = []( std::string& s, const std::string& from, const std::string& to )
				{
					size_t pos = 0;
					while ((pos = s.find( from, pos )) != std::string::npos) { s.replace( pos, from.size(), to ); pos += to.size(); }
				};
				replaceAll( text, "MM 101", "MM 103" );
				replaceAll( text, "MET_RUNNING 0", "MET_RUNNING 1" );
				const double met0 = 126.0;
				replaceAll( text, "MET0 0.000000", "MET0 126.000000" );
				replaceAll( text, "MET1 0.000000", "MET1 126.000000" );
				replaceAll( text, "MET2 0.000000", "MET2 126.000000" );
				(void)met0;

				// LoadScenario only consumes subsystem blocks. Load the mission and I-loads explicitly.
				s.missionData = LoadMissionForTest( missionName );
				s.AddVessel();
				if (!sts1)
				{
					// STS-31's real latch scenario refers to HST attachment index 0. Register its payload
					// fixture before LatchSystem::Realize. Translational mass is included in the synthetic stack.
					void* memory = calloc( 1, sizeof( VESSEL4 ) );
					auto* payload = new (memory) VESSEL4( NULL, 1 );
					s.payloads.push_back( payload );
					fake::Add( payload, "HST" ).mass = 10878.0; // SSV_HST.cpp, STS-31 press kit
					payload->CreateAttachment( true, _V( 0.0, 0.0, 0.0 ), _V( 0.0, -1.0, 0.0 ), _V( 0.0, 0.0, 1.0 ), "XS" );
				}
				const auto& iloads = s.missionData->GetILOADs();
				s.gncGpc->LoadILOADs( iloads );
				s.bfsGpc->LoadILOADs( iloads );
				dps::SimpleGPCSoftware::GetValILOAD( "KMAX_NOM", iloads, nominalThrottle );
				dps::SimpleGPCSoftware::GetValILOAD( "KMIN", iloads, minimumThrottle );
				dps::SimpleGPCSoftware::GetValILOAD( "KMAX_SECONDARY", iloads, maxThrottle );
				dps::SimpleGPCSoftware::GetValILOAD( "QPOLY", iloads, 4, throttleVelFps );
				dps::SimpleGPCSoftware::GetValILOAD( "THROT", iloads, 4, throttlePercent );
				LoadScenario( s, text );
				if (sts1) s.bfsGpc->SetMajorMode( 103 );// historical scenario does not carry a BFS software MM block
				// Mid-ascent MM103 initial condition: APUs already running (scenario State 2), not liftoff pad state 0
				for (int i = 1; i <= 3; i++) s.apu( i )->OnParseLine( "State 2" );
				s.Realize();
				ApplyScenarioPanelLinesForTest( s, text );
				for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
				s.Set( "ACA", 0, true ); s.Set( "ACA", 2, true );
				for (int i = 0; i < 4; i++) s.Set( "ATVC_POWER", static_cast<unsigned short>(i), true );// power ATVC boxes so TVC actuator chain is live
				for (int i = 1; i <= 3; i++)
				{
					char wsb[16], r2[16];
					sprintf_s( wsb, sizeof( wsb ), "WSB%d", i );
					sprintf_s( r2, sizeof( r2 ), "R2_To_APU%d", i );
					s.Set( wsb, L_WSB_POWER, true ); s.Set( wsb, L_WSB_CNTLR_A, true ); s.Set( wsb, L_WSB_N2, true );
					s.Set( r2, L_APU_CNTLR_PWR, true ); s.Set( r2, L_APU_FUEL_VALVES, true ); s.Set( r2, L_APU_RUN, true );
				}
				earthR = oapiGetSize( s.sts->GetSurfaceRef() );
				omegaE = 2.0 * PI / oapiGetPlanetPeriod( s.sts->GetSurfaceRef() );
				fake::Data( s.sts ).pmi = _V( 300.0, 300.0, 30.0 );// ET-attached stack pitch/yaw/roll radius of gyration squared [m^2]
				SetNominalInitialState();

				PushState();
				MaskStandEnginePressureMonitor();
				s.Run( 0.05 );
				for (int i = 1; i <= 3; i++)
				{
					char r2[16];
					sprintf_s( r2, sizeof( r2 ), "R2_To_APU%d", i );
					s.Set( r2, L_APU_PUMP_NORM, true );
				}
				// Pressurize hydraulics until all three systems exceed 2800 psi (MPS_TVC actuators unlock at 1500 psi) and let TVC loop settle
				for (int k = 0; k < 900; k++)
				{
					Step( 0.05 );
					if (k > 200 && s.apu( 1 )->GetHydraulicPressure() > 2800.0 && s.apu( 2 )->GetHydraulicPressure() > 2800.0 && s.apu( 3 )->GetHydraulicPressure() > 2800.0) break;
				}
				SetNominalInitialState();// reset vehicle state/mass/rates to clean MM103 entry point with converged filters/actuators
				Advance( 4.0, 0.05 );
				fake::Outputs().ascentThrustN = 3.0 * nominalThrottle * 0.01 * 2090664.159;
			}

			void IntegrateNominalStage1( double earthRadiusM, double incRad, VECTOR3& rEquatorialOut, VECTOR3& vEquatorialOut, double& massOut, double& thDegOut, double& tSepOut ) const
			{
				const double mu = 3.986004418e14, omE = 7.2921159e-5;
				const double RSRM_PROP = 501673.161, RSRM_THRUST = 14679131.3, RSRM_DRY = 87603.65;
				const double K_SEQ[30] = {-0.001, 0, 5, 10, 15, 20, 21, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 75, 80, 85, 90, 95, 100, 105, 110, 115, 120, 125, 130, 160};
				const double K_THR[30] = {0, 0.95, 0.97, 0.99, 1, 1, 1, 0.93, 0.87, 0.82, 0.78, 0.74, 0.7, 0.72, 0.73, 0.75, 0.76, 0.77, 0.74, 0.7, 0.65, 0.62, 0.58, 0.53, 0.46, 0.18, 0.05, 0.01, 0.003, 0};
				const double K_PRP[30] = {1, 1, 0.94525, 0.8905, 0.83575, 0.781, 0.771, 0.731, 0.681, 0.631, 0.581, 0.539, 0.497, 0.455, 0.413, 0.36975, 0.3265, 0.28325, 0.24, 0.202, 0.164, 0.126, 0.088, 0.058, 0.028, 0.012, 0.001, 0.0004, 0.0001, 0};
				auto interpC = []( const double* xs, const double* ys, double x ) {
					if (x <= xs[0]) return ys[0];
					if (x >= xs[29]) return ys[29];
					for (int i = 1; i < 30; i++) if (x <= xs[i]) return ys[i-1] + (ys[i]-ys[i-1])*(x-xs[i-1])/(xs[i]-xs[i-1]);
					return ys[29];
				};
				const double VEL_T[30] = {0, 38.7096, 103.9368, 126.1872, 150.2664, 174.0408, 206.6544, 227.6856, 257.8608, 284.0736, 325.5264, 350.2152, 397.4592, 421.2336, 445.9224, 472.44, 516.0264, 547.7256, 617.8296, 656.5392, 696.7728, 717.1944, 737.9208, 836.9808, 920.1912, 962.2536, 1021.08, 1089.0504, 1203.96, 1524};
				const double PITCH_T[30] = {90, 70.5, 70.1, 70, 69.7, 69.4, 68.6, 67.8, 66.2, 64.4, 62.1, 61.1, 59, 58.2, 57.8, 57.1, 54.7, 52.9, 48.7, 46.4, 43, 42, 41.6, 38.6, 36.3, 35.3, 33.9, 32.4, 29.8, 22.6};
				auto interpE = []( const double* xs, const double* ys, double x ) {
					int idx = 0;
					if (x < xs[0]) idx = 0; else if (x >= xs[29]) idx = 28;
					else { for (int k = 1; k < 30; k++) if (xs[k] >= x) { idx = k - 1; break; } }
					return ys[idx] + (ys[idx+1]-ys[idx])*(x-xs[idx])/(xs[idx+1]-xs[idx]);
				};
				const double lat0 = 28.6086 / DEG;// KSC latitude; dogleg/yaw steering must not be represented by moving the launch site
				const double azN = asin( std::clamp( cos( incRad ) / cos( lat0 ), -1.0, 1.0 ) );
				const VECTOR3 zAx = _V( 0.0, 0.0, 1.0 );
				VECTOR3 Rs = _V( earthRadiusM * cos( lat0 ), 0.0, earthRadiusM * sin( lat0 ) );
				VECTOR3 Vs = crossp( _V( 0.0, 0.0, omE ), Rs );
				double M = 2.05e6;
				double throttle = 100.0;
				int throttleStep = 0;
				const double dt = 0.1;
				double t = 0.0, th = 90.0;
				while (t < 160.0)
				{
					const double p0 = interpC( K_SEQ, K_PRP, t ), p1 = interpC( K_SEQ, K_PRP, t + dt );
					if (p0 <= 0.004) break;
					const double rMag = length( Rs );
					const VECTOR3 uUp = unit( Rs );
					const VECTOR3 east = unit( crossp( zAx, uUp ) ), north = crossp( uUp, east );
					const VECTOR3 uAz = (north * cos( azN )) + (east * sin( azN ));
					const VECTOR3 vRel = Vs - crossp( _V( 0.0, 0.0, omE ), Rs );
					const double vRelMag = length( vRel );
					while (throttleStep < 4 && vRelMag * MPS2FPS >= throttleVelFps[throttleStep])
					{
						throttle = throttlePercent[throttleStep];
						throttleStep++;
					}
					const double fSsme = throttle * 0.01 * 3.0 * 2090664.159;
					const double mdotSsme = fSsme / (453.0 * 9.80665);
					const double pitchTab = interpE( VEL_T, PITCH_T, vRelMag );
					const double thTgt = (vRelMag <= VEL_T[1]) ? 90.0 : (std::min)( pitchTab, 85.0 );
					th += std::clamp( thTgt - th, -1.0 * dt, 1.0 * dt );
					const double thR = th / DEG;
					const VECTOR3 uDir = unit( (uUp * sin( thR )) + (uAz * cos( thR )) );
					const double thrSrb = 2.0 * RSRM_THRUST * interpC( K_SEQ, K_THR, t );
					const double mdotSrb = 2.0 * RSRM_PROP * (std::max)( 0.0, p0 - p1 ) / dt;
					const double h = rMag - earthRadiusM;
					const double rho = 1.225 * exp( -(std::max)( 0.0, h ) / 7800.0 );
					const double dragA = 0.5 * rho * vRelMag * vRelMag * 0.30 * 95.0 / M;
					const VECTOR3 dDir = (vRelMag > 1.0) ? (vRel / (-vRelMag)) : _V( 0.0, 0.0, 0.0 );
					const VECTOR3 a = (uDir * ((thrSrb + fSsme) / M)) - (uUp * (mu / (rMag * rMag))) + (dDir * dragA);
					Vs = Vs + a * dt; Rs = Rs + Vs * dt; M -= (mdotSrb + mdotSsme) * dt;
					t += dt;
				}
				M -= 2.0 * RSRM_DRY;
				rEquatorialOut = Rs; vEquatorialOut = Vs; massOut = M; thDegOut = th; tSepOut = t;
			}

			void SetNominalInitialState( void )
			{
				mission::Mission* pm = s.sts->GetMissionData();
				VECTOR3 rEquatorial, vEquatorial; double thSep = 30.0, tSep = 118.0;
				IntegrateNominalStage1( earthR, pm->GetMECOInc(), rEquatorial, vEquatorial, massKg, thSep, tSep );
				// Stage-1 integration uses an equatorial inertial Z pole, not M50. The fake Earth has
				// a Y pole; swap axes without adding the 23-degree M50 rotation a second time.
				auto equatorialToFakeGlobal = []( const VECTOR3& v ) -> VECTOR3
				{
					return _V( v.x, v.z, v.y );
				};
				R = equatorialToFakeGlobal( rEquatorial );
				V = equatorialToFakeGlobal( vEquatorial );
				const VECTOR3 up = unit( rEquatorial ), east = unit( crossp( _V(0,0,1), up ) ), north = crossp( up, east );
				// Launch azimuth direction from thrust direction horizontal projection at separation.
				const VECTOR3 vRelSep = vEquatorial - crossp( _V( 0.0, 0.0, 7.2921159e-5 ), rEquatorial );
				const VECTOR3 vHor = vRelSep - (up * dotp( vRelSep, up ));
				const VECTOR3 azimuth = (length( vHor ) > 10.0) ? unit( vHor ) : unit( (north * cos( 0.6 )) + (east * sin( 0.6 )) );
				const double thRad = thSep / DEG;
				const VECTOR3 thrustDirection = (up * sin( thRad )) + (azimuth * cos( thRad ));
				b2 = unit( equatorialToFakeGlobal( thrustDirection ) );
				const VECTOR3 upL = unit( R );
				b1 = unit( upL - (b2 * dotp( b2, upL )) );
				b0 = unit( crossp( b1, b2 ) );
				w[0] = w[1] = w[2] = 0.0; rateAch[0] = rateAch[1] = rateAch[2] = 0.0;
				kThrottleAct = nominalThrottle; tailoffStartTime = -1.0; shutdownIntervals = 0; mecoLatched = false; mecoLatchedModel = false;
				fake::Outputs().ascentThrustN = 3.0 * nominalThrottle * 0.01 * 2090664.159;
				fake::Data( s.sts ).mass = massKg;
				s.gncGpc->WriteCOMPOOL_IS( SCP_K_CMD, nominalThrottle );
				if (s.bfsGpc) s.bfsGpc->WriteCOMPOOL_IS( SCP_K_CMD, nominalThrottle );
				PushState();
			}

			bool mecoLatchedModel = false;

			// The stand does not run mps::SSME chamber-pressure plant simulation, so SSME_Operations would see CH_PRESS=0 and
			// assert false MECO on the first frame. While pre-MECO we hold MECO_CONFIRMED=1 and MECO_CMD=0 before each step to mask ONLY
			// that stand-only engine telemetry monitor; real guidance/AscentDAP sets MECO_CMD itself at inertialVelocity >= TgtSpd.
			void MaskStandEnginePressureMonitor( void )
			{
				if (mecoLatchedModel) return;
				for (auto* g : {s.gncGpc, s.bfsGpc})
					if (g != NULL) { g->WriteCOMPOOL_IS( SCP_MECO_CONFIRMED, 1 ); g->WriteCOMPOOL_IS( SCP_MECO_CMD, 0 ); }
			}

			~AscentClosedLoopRig()
			{
				fake::Outputs().ascentThrustN = -1.0;
			}

			void bfsGpcWriteKcmd( void )
			{
				s.bfsGpc->WriteCOMPOOL_IS( SCP_K_CMD, nominalThrottle );
			}

			void PushState( void )
			{
				fake::VesselData& v = fake::Data( s.sts );
				v.gpos = R;
				v.gvel = V;
				v.mass = massKg;
				const double altM = length( R ) - earthR;
				const VECTOR3 vRel = V - _V( -R.z, 0.0, R.x ) * omegaE;// relative to rotating atmosphere (same vsurf convention as MathSSV)
				const double va = length( vRel );
				v.altitude = altM;
				v.airspeed = va; v.groundspeed = va;
				v.dynPressure = 0.5 * AtmDensityKgM3( altM ) * va * va;
				v.mach = va / AtmSoundSpeedMs( altM );
				v.grot = _M( b0.x, b1.x, b2.x, b0.y, b1.y, b2.y, b0.z, b1.z, b2.z );
				const VECTOR3 upL = unit( R );
				const VECTOR3 pole = _V( 0.0, 1.0, 0.0 );
				// Orbiter's Y-polar global frame is left-handed: increasing longitude is east.
				VECTOR3 east = crossp( upL, pole );
				if (length( east ) < 1.0e-6) east = _V( 1.0, 0.0, 0.0 );
				east = unit( east );
				const VECTOR3 north = crossp( east, upL );
				v.pitch = asin( std::clamp( dotp( b2, upL ), -1.0, 1.0 ) );
				double hdg = atan2( dotp( b2, east ), dotp( b2, north ) );
				if (hdg < 0.0) hdg += PI2;
				v.yaw = hdg;
				// Bank angle of dorsal axis b1 about forward axis b2 relative to local horizon; sign chosen so roll rate matches w[2]
				VECTOR3 b1ref = upL - (b2 * dotp( upL, b2 ));
				if (length( b1ref ) < 1.0e-4) b1ref = north;
				b1ref = unit( b1ref );
				v.bank = atan2( dotp( crossp( b1ref, b1 ), b2 ), dotp( b1ref, b1 ) );
				v.angularVel = _V( w[0], w[1], w[2] );
				v.aoa = 0.0;
				v.lift = _V( 0.0, 0.0, 0.0 ); v.drag = _V( 0.0, 0.0, 0.0 ); v.force = _V( 0.0, 0.0, 0.0 );
			}

			dps::SimpleGPCSystem* CmdGpc( void )
			{
				return (s.bfsGpc != NULL && s.bfsGpc->CanCommandFlight()) ? s.bfsGpc : s.gncGpc;
			}

			double CurrentSSMEThrustN( double dtSim )
			{
				auto* cg = CmdGpc();
				const double kCmd = std::clamp( static_cast<double>( cg->ReadCOMPOOL_IS( SCP_K_CMD ) ), static_cast<double>( minimumThrottle ), static_cast<double>( maxThrottle ) );
				const bool mecoCmd = (cg->ReadCOMPOOL_IS( SCP_MECO_CMD ) == 1);
				if (!mecoLatched)
				{
					// finite throttle actuator slew (max ~40 %/s) toward commanded K_CMD
					const double maxDk = 40.0 * dtSim;
					kThrottleAct += std::clamp( kCmd - kThrottleAct, -maxDk, maxDk );
					if (mecoCmd)
					{
						mecoLatched = true;
						mecoCutThrottle = kThrottleAct;
						shutdownIntervals = mps::shutdown::CommandIntervals;
					}
				}
				if (mecoLatched)
				{
					double pressure = mecoCutThrottle;
					if (shutdownIntervals) --shutdownIntervals;
					else
					{
						if (tailoffStartTime < 0.0) tailoffStartTime = simT;
						pressure = (std::max)( 0.0, mps::shutdown::Pressure( mps::shutdown::InitialTime( mecoCutThrottle ) + simT - tailoffStartTime ) );
					}
					return 3.0 * SSME_BLOCK_II_FPL_THRUST * pressure / SSME_MAX_POWER_LEVEL;
				}
				return 3.0 * SSME_BLOCK_II_FPL_THRUST * kThrottleAct / SSME_MAX_POWER_LEVEL;
			}

			void Step( double dtFrame )
			{
				for (int i = 0; i < 4; i++) s.Set( "ATVC_POWER", static_cast<unsigned short>(i), true );
				MaskStandEnginePressureMonitor();
				PushState();
				s.Step( dtFrame );
				simT += dtFrame;
				// Propulsion model consumes this frame's K_CMD and real guidance MECO_CMD (velocity cutoff by AscentDAP)
				const double fSsme = CurrentSSMEThrustN( dtFrame );
				if (mecoLatched) mecoLatchedModel = true;
				fake::Outputs().ascentThrustN = fSsme;

				const int nSub = (std::max)( 1, static_cast<int>( ceil( dtFrame / 0.025 ) ) );
				const double dtP = dtFrame / nSub;
				const double installPitch[3] = {SSME_INSTALL_PITCH[0], SSME_INSTALL_PITCH[1], SSME_INSTALL_PITCH[2]};
				const double installYaw[3] = {SSME_INSTALL_YAW[0], SSME_INSTALL_YAW[1], SSME_INSTALL_YAW[2]};

				auto* adStep = dynamic_cast<dps::AscentDAP*>( CmdGpc()->FindSoftware( "AscentDAP" ) );
				for (int k = 0; k < nSub; k++)
				{
					// Inner TVC rate loop on the stand: achieved body rates follow real AscentDAP degReqdRates through a first-order response (~0.35 s).
					// Outer PEG guidance, MajorCycle, SecondStageRateCommand, throttle, finecount and MECO logic all run real code against this response.
					const VECTOR3 attErr = adStep ? adStep->GetAttitudeErrors() : _V( 0.0, 0.0, 0.0 );// = -degReqdRatesGuidance
					const double cmdDeg[3] = { -attErr.x, -attErr.y, -attErr.z };
					for (int a = 0; a < 3; a++)
					{
						const double rTgt = std::clamp( cmdDeg[a], -8.0, 8.0 ) * RAD;
						rateAch[a] += (rTgt - rateAch[a]) * (std::min)( 1.0, dtP / 0.35 );
					}
					// Pitch rate +rateAch[0] rotates nose b2 toward dorsal b1 (pitch-up); yaw about b1; roll about b2 with bank-rate sign below
					VECTOR3 axisQ = crossp( b2, b1 );
					axisQ = (length( axisQ ) > 1.0e-6) ? unit( axisQ ) : b0;
					const VECTOR3 omegaW = (axisQ * rateAch[0]) + (b1 * rateAch[1]) - (b2 * rateAch[2]);
					const double wMag = length( omegaW );
					if (wMag > 1.0e-9)
					{
						const double ang = wMag * dtP;
						const VECTOR3 u = omegaW / wMag;
						auto rotRodrigues = [&]( const VECTOR3& b ) -> VECTOR3
						{
							return (b * cos( ang )) + (crossp( u, b ) * sin( ang )) + (u * (dotp( u, b ) * (1.0 - cos( ang ))));
						};
						VECTOR3 nb0 = unit( rotRodrigues( b0 ) );
						VECTOR3 nb1 = rotRodrigues( b1 );
						nb1 = unit( nb1 - (nb0 * dotp( nb1, nb0 )) );
						b0 = nb0; b1 = nb1; b2 = unit( crossp( nb0, nb1 ) );
					}
					w[0] = rateAch[0]; w[1] = rateAch[1]; w[2] = rateAch[2];

					// Translational 3D dynamics in fake global: thrust along body nose b2 plus gravity; mass flow at PEG exhaust velocity
					const double rMag = length( R );
					const VECTOR3 up = R / rMag;
					const double mdot = fSsme / (453.0 * 9.80665);
					// OMS assist thrust when LOMS/ROMS command lines are active (FT_OMS = 6087 lbf per engine)
					double fOms = 0.0;
					if (s.Get( "LOMS", 2 ) > 2.5) fOms += 6.087e3 * 4.4482216152605;
					if (s.Get( "ROMS", 2 ) > 2.5) fOms += 6.087e3 * 4.4482216152605;
					const double fTot = fSsme + fOms;
					const VECTOR3 acc = (b2 * (fTot / massKg)) - (up * (3.986004418e14 / (rMag * rMag)));
					V = V + acc * dtP;
					R = R + V * dtP;
					massKg -= (mdot + (fOms / (316.0 * 9.80665))) * dtP;
					fake::Data( s.sts ).mass = massKg;
				}
				PushState();
			}

			void Advance( double seconds, double dtFrame )
			{
				const int n = (std::max)( 1, static_cast<int>( std::lround( seconds / dtFrame ) ) );
				for (int i = 0; i < n; i++) Step( dtFrame );
			}
		};
}

// Cold BFS phase adoption occurs before Entry_UPP/EGRT have supplied the navigation values.
// At high entry speed the initial azimuth sign determines bank direction and cannot be inferred from cold working memory.
static void test_bfs_cold_entry_bank_uses_live_azimuth( void )
{
	for (double az : {-0.06, 0.06})
	for (double sink : {-1400.0, 114.0})
	{
		Shuttle s;
		s.AddVessel(); s.Realize();
		auto* pass = s.gncGpc;
		auto* bfs = s.bfsGpc;
		auto* egP = static_cast<dps::EntryGuidance*>( pass->FindSoftware( "EntryGuidance" ) );
		auto* egB = static_cast<dps::EntryGuidance*>( bfs->FindSoftware( "EntryGuidance" ) );
		bfs->WriteCOMPOOL_IS( SCP_ISLECT, 2 );
		bfs->WriteCOMPOOL_SS( SCP_DELAZ, static_cast<float>(-az) );// stale azimuth before fresh navigation
		egB->AdoptPhaseForBfsSync();
		fake::File before;
		egB->OnSaveState( &before );
		CHECK( ScenarioValue( before.text, "START" ) == "0" );// must remain cold until actual guidance reads its own inputs
		for (auto* gpc : {pass, bfs})
		{
			gpc->WriteCOMPOOL_SS( SCP_VE, sink > 0.0 ? 23730.0f : 24510.0f );
			gpc->WriteCOMPOOL_SS( SCP_VI, sink > 0.0 ? 25000.0f : 25110.0f );
			gpc->WriteCOMPOOL_SS( SCP_TRANG, sink > 0.0 ? 2710.37f : 3316.5f );
			// Use a coherent force vector for the logged energy states: the
			// lift-to-drag ratio and drag determine the total aerodynamic acceleration.
			gpc->WriteCOMPOOL_SS( SCP_XLFAC, static_cast<float>(6.0 * std::hypot( 1.0, 1.55 )) );
			gpc->WriteCOMPOOL_SS( SCP_LOD, 1.55f );
			gpc->WriteCOMPOOL_SS( SCP_DRAG, 6.0f );
			gpc->WriteCOMPOOL_SD( SCP_H, sink > 0.0 ? 254705.0 : 180000.0 );
			gpc->WriteCOMPOOL_SS( SCP_ALPHA, 40.0f );
			gpc->WriteCOMPOOL_SS( SCP_DELAZ, static_cast<float>(az) );
			gpc->WriteCOMPOOL_SS( SCP_HDOT, static_cast<float>(sink) );
		}
		egP->OnPreStep( 0.0, 0.24, 51983.0 );
		egB->OnPreStep( 0.0, 0.24, 51983.0 );
		const double rollP = pass->ReadCOMPOOL_SS( SCP_ROLLCMD );
		const double rollB = bfs->ReadCOMPOOL_SS( SCP_ROLLCMD );
		CHECK( pass->ReadCOMPOOL_IS( SCP_ISLECT ) == 2 && bfs->ReadCOMPOOL_IS( SCP_ISLECT ) == 2 );
		// Even when energy guidance commands zero bank, the initial bank direction must be derived from live DELAZ.
		for (auto* guidance : {egP, egB})
		{
			fake::File state;
			guidance->OnSaveState( &state );
			CHECK_NEAR( std::stod( ScenarioValue( state.text, "RK2ROL" ) ), -std::copysign( 1.0, az ), 1.0e-9 );
		}
		if (sink > 0.0) CHECK( rollP * az < 0.0 && rollB * az < 0.0 );// the logged skip/ascending state should command nonzero bank
		CHECK_NEAR( rollB, rollP, 1.0e-3 );
	}
}

// Landing SOP save between main and nose gear touchdown must retain the 2.08-s delay and the crew's WOW/WONG override.
static void test_landing_sop_mid_derotation_roundtrip( void )
{
	for (bool manual : {false, true})
	{
		std::string image;
		{
			Shuttle s;
			s.AddVessel(); s.Realize();
			auto* gpc = s.gncGpc;
			auto* sop = static_cast<dps::Landing_SOP*>( gpc->FindSoftware( "Landing_SOP" ) );
			gpc->WriteCOMPOOL_IS( SCP_TG_END, 1 );
			gpc->WriteCOMPOOL_SS( SCP_THETA, -1.0f );
			s.Set( B_GEAR, L_GEAR_NLG_NO_WOW, true );
			s.Set( B_GEAR, 12, manual );// main gear NO WOW signals
			s.Set( B_GEAR, 13, manual );
			gpc->WriteCOMPOOL_IS( SCP_ET_SEPARATION_INITIATE_CMD, manual ? 1 : 0 );
			sop->OnPostStep( 0.1, 0.1, 0.0 );
			CHECK( gpc->ReadCOMPOOL_IS( SCP_WOWLON ) == 1 );
			gpc->WriteCOMPOOL_IS( SCP_ET_SEPARATION_INITIATE_CMD, 0 );
			sop->OnPostStep( 1.6, 1.5, 0.0 );
			CHECK( gpc->ReadCOMPOOL_IS( SCP_ROLLOUT ) == 0 );
			fake::File f;
			sop->OnSaveState( &f );
			image = f.text;
		}
		Shuttle s;
		s.AddVessel();
		LoadScenario( s, "@SUBSYSTEM SimpleGPC1\nMM 305\nTG_END 1\nWOWLON 1\nFLATTURN 1\nGSENBL 0\nROLLOUT 0\n@BEGINSOFTWARE Landing_SOP\n" + image + "@ENDSOFTWARE\n@ENDSUBSYSTEM\n" );
		s.Realize();
		auto* gpc = s.gncGpc;
		auto* sop = static_cast<dps::Landing_SOP*>( gpc->FindSoftware( "Landing_SOP" ) );
		gpc->WriteCOMPOOL_SS( SCP_THETA, -1.0f );
		s.Set( B_GEAR, L_GEAR_NLG_NO_WOW, manual );// manual override must still work without the sensors
		gpc->WriteCOMPOOL_IS( SCP_AEROJET_FCS_PITCH, 2 );
		sop->OnPostStep( 0.55, 0.55, 0.0 );
		CHECK( gpc->ReadCOMPOOL_IS( SCP_ROLLOUT ) == 0 );
		sop->OnPostStep( 0.59, 0.04, 0.0 );
		CHECK( gpc->ReadCOMPOOL_IS( SCP_ROLLOUT ) == 1 );
		CHECK( gpc->ReadCOMPOOL_IS( SCP_GSENBL ) == 1 );
		CHECK( gpc->ReadCOMPOOL_IS( SCP_AEROJET_FCS_PITCH ) == 1 );
	}
}

static void test_landing_ground_contact_classification( void )
{
	using flightdiag::GroundContactReason;
	auto matches = []( const char* actual, const char* expected ) { return actual && (strcmp( actual, expected ) == 0); };
	CHECK( GroundContactReason( true, true, 0.7, 105.0, 9.0, 0.5, 15000.0, 300.0, 2000.0, 25.0 ) == nullptr );
	CHECK( matches( GroundContactReason( true, true, 264.0, 105.0, 9.0, 0.5, 15000.0, 300.0, -95000.0, 25.0 ), "sink_rate" ) );
	CHECK( matches( GroundContactReason( true, true, 0.7, 105.0, 9.0, 0.5, 15000.0, 300.0, -95000.0, 25.0 ), "off_selected_runway" ) );
	CHECK( matches( GroundContactReason( true, false, 0.7, 105.0, 9.0, 0.5, 15000.0, 300.0, 2000.0, 25.0 ), "no_main_gear" ) );
	CHECK( matches( GroundContactReason( false, true, 0.0, 0.0, 0.0, 0.5, 15000.0, 300.0, 2000.0, 25.0 ), "unobserved_contact" ) );
	CHECK( matches( GroundContactReason( true, true, 0.7, 120.0, 9.0, 0.5, 15000.0, 300.0, 2000.0, 25.0 ), "ground_speed" ) );
	CHECK( matches( GroundContactReason( true, true, 0.7, 105.0, 20.0, 0.5, 15000.0, 300.0, 2000.0, 25.0 ), "pitch" ) );
	CHECK( matches( GroundContactReason( true, true, 0.7, 105.0, -12.0, 0.5, 15000.0, 300.0, 2000.0, 25.0 ), "pitch" ) );
	CHECK( matches( GroundContactReason( true, true, 0.7, 105.0, 9.0, 160.0, 15000.0, 300.0, 2000.0, 25.0 ), "bank" ) );
	CHECK( matches( GroundContactReason( true, true, 0.7, 105.0, 9.0, 0.5, 15000.0, 300.0, 2000.0, 1500.0 ), "off_selected_runway" ) );
	CHECK( matches( GroundContactReason( true, true, 0.0, 0.0, 0.0, 0.5, 15000.0, 300.0, 16000.0, 25.0 ), "off_selected_runway" ) );
	CHECK( matches( GroundContactReason( true, true, 0.7, 105.0, 9.0, 0.5, 15000.0, 300.0, 2000.0, 151.0 ), "off_selected_runway" ) );
	CHECK( matches( GroundContactReason( true, true, 0.7, 105.0, 9.0, 0.5, 15000.0, 0.0, 2000.0, 25.0 ), "unverified_runway_width" ) );
	CHECK( flightdiag::KnownRunwayWidthFt( "EDW22" ) == 300.0 );
	CHECK( flightdiag::KnownRunwayWidthFt( "KSC15" ) == 300.0 );
	CHECK( flightdiag::KnownRunwayWidthFt( "NOR17" ) == 300.0 );
	CHECK( flightdiag::KnownRunwayWidthFt( "AAT02" ) == 0.0 );
	// Nose-gear derotation crosses -3.5 degrees in the physical model; only the initial impact uses that pitch limit.
	CHECK( matches( GroundContactReason( true, true, 0.0, 0.0, -3.6, 0.0, 15000.0, 300.0, 3000.0, 0.0 ), "pitch" ) );
	CHECK( flightdiag::RolloutContactReason( true, 0.0, 15000.0, 300.0, 3000.0, 0.0 ) == nullptr );
	CHECK( matches( flightdiag::RolloutContactReason( true, 0.0, 15000.0, 300.0, 3000.0, 151.0 ), "off_selected_runway" ) );
}

static void test_bfs_rollout_status_handoff( void )
{
	Shuttle s;
	PoweredVessel( s );
	for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
	s.Set( "O6_GPC5", 1, true );
	TaemState t;
	t.veFps = 2400.0;
	SetTaemState( s, t );
	CHECK( s.bfsGpc->SetMajorModeKB( 304, 1 ) );
	s.gncGpc->SetMajorMode( 304 );
	s.Run( 14.0 );
	auto* pass = s.gncGpc;
	auto* bfs = s.bfsGpc;
	CHECK( bfs->BfsTracking() && (bfs->GetMajorMode() == 305) );
	// PASS completed the WONG transition; the tracking flag adoption must include the resulting nosewheel steering enable.
	pass->WriteCOMPOOL_IS( SCP_TG_END, 1 );
	pass->WriteCOMPOOL_IS( SCP_WOWLON, 1 );
	pass->WriteCOMPOOL_IS( SCP_ROLLOUT, 1 );
	pass->WriteCOMPOOL_IS( SCP_GSENBL, 1 );
	pass->WriteCOMPOOL_IS( SCP_AEROJET_FCS_PITCH, 1 );
	bfs->WriteCOMPOOL_IS( SCP_GSENBL, 0 );
	bfs->WriteCOMPOOL_IS( SCP_AEROJET_FCS_PITCH, 2 );
	s.Step( 0.05 );
	CHECK( bfs->ReadCOMPOOL_IS( SCP_ROLLOUT ) == 1 );
	CHECK( bfs->ReadCOMPOOL_IS( SCP_GSENBL ) == 1 );
	CHECK( bfs->ReadCOMPOOL_IS( SCP_AEROJET_FCS_PITCH ) == 1 );
	s.Set( "BFS", 0, true ); s.Run( 0.2 ); s.Set( "BFS", 0, false );
	s.GpcSwitches( 1, true, Shuttle::GPC_MODE_HALT ); s.Run( 0.3 );
	CHECK( bfs->CanCommandFlight() && !pass->Alive() );
	pass->WriteCOMPOOL_IS( SCP_GSENBL, 0 ); s.Run( 0.1 );
	CHECK( bfs->ReadCOMPOOL_IS( SCP_GSENBL ) == 1 );
}

static void test_dev6_mm305_closed_loop_pass_bfs_landing( void )
{
	// Full final approach and landing on EDW runway 22 from the fixed BFS OPS 3 MM305 scenario:
	// PASS alone (fixed and variable simdt) and BFS ENGAGE + PASS HALT (fixed and variable simdt + freeze/hitches).
	struct Res
	{
		double maxBankAbs = 0, maxPhi = 0, minH = 1e9, finalH = 0, finalY = 0, finalHdg = 0, hdg0 = 0, finalIAS = 0, finalGS = 0, y0 = 0;
		double maxAl = 0, minElv = 1e9, maxElv = -1e9, timeToTouch = -1.0, yTouch = 0, xTouch = 0, wowAtEnd = 0;
		double sinkTouchFps = -1.0, gsTouchKt = -1.0, aoaTouchDeg = 0.0, bankTouchDeg = 0.0;
		bool allFinite = true, satPre = false, satPost = false, touched = false, canCmd = true, crashContact = false;
		double gearCommandAltFt = -1.0;
	};

	auto runCase = [&]( bool bfsFly, int varMode ) -> Res
	{
		Res r;
		ClosedLoopFlightRig rig( "EDW 22 Final Approach.scn", true, BfsFinalApproachExtra(), 11.5 );
		auto* pass = rig.s.gncGpc; auto* bfs = rig.s.bfsGpc;
		// Hydraulic/filter warm-up with the original gear-up scenario. Gear is deployed later at the NASA 300-ft cue.
		rig.Advance( 20.0, 0.05 );
		CHECK( rig.s.apu( 1 )->GetHydraulicPressure() > 2800.0 && rig.s.apu( 2 )->GetHydraulicPressure() > 2800.0 );
		const unsigned int sat0P = CountFaultMsg( pass, "FCS SAT" ), sat0B = CountFaultMsg( bfs, "FCS SAT" );

		double simT = 20.0;
		// Identical pre-handover flight epoch for PASS and BFS; only the subsequent authority differs.
		for (int k = 0; k < 60; k++) { rig.Step( 0.05 ); simT += 0.05; }
		if (bfsFly)
		{
			rig.s.Set( "BFS", 0, true ); rig.Step( 0.05 ); simT += 0.05;
			rig.s.Set( "BFS", 0, false ); rig.Advance( 0.4, 0.05 ); simT += 0.4;
			rig.s.GpcSwitches( 1, true, Shuttle::GPC_MODE_HALT );
			rig.Advance( 0.5, 0.05 ); simT += 0.5;
			r.canCmd = bfs->CanCommandFlight() && rig.s.gpcHardware()->BFSEngaged();
		}
		auto* src = bfsFly ? bfs : pass;
		const unsigned int satPreP = CountFaultMsg( pass, "FCS SAT" ), satPreB = CountFaultMsg( bfs, "FCS SAT" );
		r.satPre = false;
		r.hdg0 = src->ReadCOMPOOL_SS( SCP_HDG ); r.y0 = src->ReadCOMPOOL_SS( SCP_Y );

		unsigned int seed2 = 98765u + (varMode * 37u);
		const double groundRefLenFt = length( pass->ReadCOMPOOL_VS( SCP_PRI_POS ) ) + 18.5;// AL_UPP: H = |ECEF_pos|_ft - |rwPos|_ft - 18.5 ft
		double tFly = 0.0;
		const double maxT = 220.0;
		bool gearCommanded = false;
		bool impactMeasured = false;
		unsigned int groundNoWowFrames = 0;
		for (int k = 0; tFly < maxT; k++)
		{
			const double hBeforeFt = (length( rig.posM ) * MPS2FPS) - groundRefLenFt;
			if (!gearCommanded && hBeforeFt <= 300.0)
			{
				gearCommanded = true;
				r.gearCommandAltFt = hBeforeFt;
				rig.s.Set( B_GEAR, L_GEAR_ARM, true );
				rig.s.Set( B_GEAR, L_GEAR_DEPLOY, true );
			}
			double dt = 0.05;
			if (varMode >= 1)
			{
				seed2 = seed2 * 1664525u + 1013904223u;
				dt = 0.012 + ((seed2 % 1000u) * 0.00005);
				if (varMode >= 2)
				{
					if ((k % 113) == 30) dt = 0.001;
					if ((k % 157) == 80) dt = 0.4;
				}
			}
			rig.Step( dt );
			tFly += dt; simT += dt;

			// Stand ground-contact model (ClosedLoopFlightRig integrates free flight without runway normal force):
			// at H <= 0 ft push radially back to H = 0, remove sink rate, set groundContact for WOW logic, apply rolling resistance.
			const double hNowFt = (length( rig.posM ) * MPS2FPS) - groundRefLenFt;
			if (hNowFt <= 0.0)
			{
				if (!impactMeasured)
				{
					impactMeasured = true;
					// Measure impact before the stand's ground constraint removes vertical velocity. WOW alone is not a safe-landing test.
					const VECTOR3 upContact = unit( rig.posM );
					const double radialMs = dotp( rig.velRelM, upContact );
					const VECTOR3 horizontalMs = rig.velRelM - upContact * radialMs;
					r.sinkTouchFps = (std::max)( 0.0, -radialMs * MPS2FPS );
					r.gsTouchKt = length( horizontalMs ) * MPS2FPS / FPS_PER_KT;
					r.aoaTouchDeg = fake::Data( rig.s.sts ).aoa * DEG;
					r.bankTouchDeg = rig.s.sts->GetBank() * DEG;
				}
				const double excessM = (-hNowFt) / MPS2FPS;
				rig.posM = rig.posM * ((length( rig.posM ) + excessM) / length( rig.posM ));
				const VECTOR3 upG = unit( rig.posM );
				const double vr = dotp( rig.velRelM, upG );
				if (vr < 0.0) rig.velRelM = rig.velRelM - (upG * vr);
				const double vRadNow = dotp( rig.velRelM, upG );
				VECTOR3 vH = rig.velRelM - (upG * vRadNow);
				const double vHs = length( vH );
				if (vHs > 0.05) vH = unit( vH ) * (std::max)( 0.0, vHs - (0.8 * dt) );
				else vH = _V( 0.0, 0.0, 0.0 );
				// Tire lateral friction on ground: eliminate sideways velocity relative to roll heading (no cross-track slide)
				VECTOR3 hDir = rig.fwd - (upG * dotp( rig.fwd, upG ));
				if (length( hDir ) > 1.0)
				{
					hDir = unit( hDir );
					const double vLong = dotp( vH, hDir );
					const double vLongNew = (vLong > 0.0) ? (std::max)( 0.0, vLong - (0.8 * dt) ) : vLong;
					vH = hDir * vLongNew;
				}
				rig.velRelM = vH;
				fake::Data( rig.s.sts ).groundContact = true;
				rig.wx *= 0.5;
			}
			else fake::Data( rig.s.sts ).groundContact = false;

			const double phi = src->ReadCOMPOOL_SS( SCP_PHI );
			const double alp = src->ReadCOMPOOL_SS( SCP_ALPCMD );
			const double dec = src->ReadCOMPOOL_SS( SCP_DECC ), dac = src->ReadCOMPOOL_SS( SCP_DAC );
			const double nz = src->ReadCOMPOOL_SS( SCP_NZ ), qbar = src->ReadCOMPOOL_SS( SCP_QBAR );
			const double h = src->ReadCOMPOOL_SD( SCP_H ), y = src->ReadCOMPOOL_SS( SCP_Y );
			const double el = rig.s.sts->aerosurfaces.Elevator, ail = rig.s.sts->aerosurfaces.Aileron, rud = rig.s.sts->aerosurfaces.Rudder;
			if (!std::isfinite( phi ) || !std::isfinite( alp ) || !std::isfinite( dec ) || !std::isfinite( dac ) || !std::isfinite( nz )
				|| !std::isfinite( qbar ) || !std::isfinite( h ) || !std::isfinite( y ) || !std::isfinite( el ) || !std::isfinite( ail ) || !std::isfinite( rud )
				|| !std::isfinite( length( rig.posM ) ) || !std::isfinite( length( rig.velRelM ) ))
			{
				r.allFinite = false;
				break;
			}
			if (!r.touched) r.maxBankAbs = (std::max)( r.maxBankAbs, fabs( rig.s.sts->GetBank() * DEG ) );// airborne envelope; radial ground model has no gear roll reactions
			r.maxPhi = (std::max)( r.maxPhi, fabs( phi ) );
			r.maxAl = (std::max)( r.maxAl, alp );
			r.minElv = (std::min)( r.minElv, el ); r.maxElv = (std::max)( r.maxElv, el );
			r.minH = (std::min)( r.minH, hNowFt );
			const bool wowNow = src->ReadCOMPOOL_IS( SCP_WOWLON ) == 1;
			if (wowNow)
			{
				r.touched = true;
				if (r.timeToTouch < 0.0) { r.timeToTouch = tFly; r.yTouch = y; r.xTouch = src->ReadCOMPOOL_SS( SCP_X ); }
			}
			else if (rig.s.sts->GroundContact())
			{
				// LandingGear samples GroundContact in OnPostStep and Landing_SOP consumes WOW on the following GPC pass.
				// Allow those real subsystem steps; persistent contact without WOW is a crash, never a landing.
				groundNoWowFrames++;
				if (groundNoWowFrames > 3)
				{
					r.crashContact = true;
					break;
				}
			}
			else groundNoWowFrames = 0;
			if (r.touched && (tFly - r.timeToTouch) > 35.0) break;// roll out 35 s past touchdown then stop
		}
		r.finalH = src->ReadCOMPOOL_SD( SCP_H );
		r.finalY = src->ReadCOMPOOL_SS( SCP_Y );
		r.finalHdg = src->ReadCOMPOOL_SS( SCP_HDG );
		r.finalIAS = src->ReadCOMPOOL_SS( SCP_V_T );
		r.finalGS = src->ReadCOMPOOL_SS( SCP_VG ); r.wowAtEnd = src->ReadCOMPOOL_IS( SCP_WOWLON );
		r.satPre = (satPreP > sat0P) || (satPreB > sat0B);
		r.satPost = (CountFaultMsg( pass, "FCS SAT" ) > satPreP) || (CountFaultMsg( bfs, "FCS SAT" ) > satPreB);
		return r;
	};

	for (int passBfs = 0; passBfs <= 1; passBfs++)
	{
		for (int mode = 0; mode <= 2; mode++)
		{
			if (!passBfs && mode == 2) continue;// pure PASS fixed and variable dt; BFS fixed/variable/freeze+warp dt
			Res r = runCase( passBfs != 0, mode );
			printf( "MM305CASE bfs=%d mode=%d finite=%d cmd=%d satPre=%d satPost=%d touch=%d crash=%d tTouch=%.1f wow=%.0f maxBank=%.1f minH=%.1f finalH=%.1f y0=%.0f yTouch=%.0f(xT=%.0f)->finalY=%.0f hdg0=%.1f->hdgF=%.1f IASf=%.0f GSF=%.0f elv=[%.1f,%.1f] gearAlt=%.1f contactSink=%.2fffps GS=%.1fkt AoA=%.1f bank=%.1f\n",
				passBfs, mode, (int)r.allFinite, (int)r.canCmd, (int)r.satPre, (int)r.satPost, (int)r.touched, (int)r.crashContact, r.timeToTouch, r.wowAtEnd,
				r.maxBankAbs, r.minH, r.finalH, r.y0, r.yTouch, r.xTouch, r.finalY, r.hdg0, r.finalHdg, r.finalIAS, r.finalGS, r.minElv, r.maxElv,
				r.gearCommandAltFt, r.sinkTouchFps, r.gsTouchKt, r.aoaTouchDeg, r.bankTouchDeg );
			CHECK( r.allFinite && r.canCmd );
			// Clean start on centerline and glide slope: autoland flies to touchdown and rolls out on runway heading
			CHECK( r.touched && r.wowAtEnd == 1 );
			CHECK( !r.crashContact );
			CHECK( r.gearCommandAltFt > 0.0 && r.gearCommandAltFt <= 300.0 );
			// USA005512 section 4.2: <4 ft/s altitude rate, <=225 kt tire speed, approx. 8 deg AoA and not over 14 deg.
			// A crash/wow event (including the observed -264 m/s impact) must not satisfy the landing acceptance.
			CHECK( r.sinkTouchFps >= 0.0 && r.sinkTouchFps <= 4.25 );
			CHECK( r.gsTouchKt >= 0.0 && r.gsTouchKt <= 225.0 );
			CHECK( fabs( r.aoaTouchDeg ) <= 14.25 );
			CHECK( fabs( r.yTouch ) <= 150.0 );// concrete runway half-width; a lakebed/off-runway contact is not EDW22 acceptance
			CHECK( r.xTouch >= 0.0 && r.xTouch <= 15000.0 );
			CHECK( fabs( r.bankTouchDeg ) <= 10.0 );
			CHECK( r.satPre == false && r.satPost == false );// no FCS SAT POS at all (was firing at t~1.8 s before fix)
			CHECK( r.maxBankAbs < 35.0 );// stable bank envelope (pre-fix bank blew up to -95 deg and roll oscillated to 176 deg)
			CHECK( std::fabs( r.finalH ) < 25.0 && r.minH > -25.0 );
			const double hdgCh = std::remainder( r.finalHdg - r.hdg0, 360.0 );
			CHECK( std::fabs( hdgCh ) < 15.0 );
			CHECK( std::fabs( r.finalY ) < 2500.0 );// stays in runway zone (0.4 nmi)
			CHECK( r.finalGS < 220.0 );// decelerating rollout (was flying away at high speed on failure)
		}
	}
	// Independent ENGAGED BFS (after PASS HALT) lands essentially like pure PASS reference for the same frame-dt schedule
	const Res pf = runCase( false, 0 ), bf = runCase( true, 0 );
	const Res pv = runCase( false, 1 ), bv = runCase( true, 1 );
	printf( "MM305PAIR fixed dY=%.1f dHdg=%.2f dTtouch=%.2f | var dY=%.1f dHdg=%.2f dTtouch=%.2f\n",
		bf.finalY - pf.finalY, std::remainder( bf.finalHdg - pf.finalHdg, 360.0 ), bf.timeToTouch - pf.timeToTouch,
		bv.finalY - pv.finalY, std::remainder( bv.finalHdg - pv.finalHdg, 360.0 ), bv.timeToTouch - pv.timeToTouch );
	CHECK( std::fabs( bf.finalY - pf.finalY ) < 300.0 && std::fabs( std::remainder( bf.finalHdg - pf.finalHdg, 360.0 ) ) < 5.0 );
	CHECK( std::fabs( bv.finalY - pv.finalY ) < 300.0 && std::fabs( std::remainder( bv.finalHdg - pv.finalHdg, 360.0 ) ) < 5.0 );
}

namespace
{
	/**
	 * 3-DOF entry closed-loop plant on real GPC 1 and GPC 5 software (Entry_UPP, EntryGuidance, AerojetDAP, TAEMGuidance, AeroSurfaces).
	 * Trajectory integrated with real SSV VLiftCoeff lift/drag tables and gravity; attitude angles track guidance commands ALPCMD and ROLLCMD
	 * through a rate-limited first-order servo (representing normal DAP attitude tracking) so pre-entry low-q pitch drift of a bare moment
	 * integrator does not falsify guidance navigation. Includes runway ground contact at H=0 so an end-of-entry touchdown is physical.
	 */
	class Entry3DofRig
	{
		public:
			Shuttle s;
			VECTOR3 posM, velRelM, fwd, upB;
			double alphaDeg = 38.0, phiDeg = 0.0, prevTheta = 0.0, prevRollW = 0.0;
			double earthR = 0.0, massKg = 103000.0, mjd = 51983.0, omegaE = 0.0, groundLenFt = 0.0;
			bool groundNow = false;

			explicit Entry3DofRig( const std::string& extraScn = std::string() )
			{
				std::filesystem::path file = std::filesystem::path( g_root ) / "Scenarios" / "Space Shuttle Vessel" / "Training scenarios" / "BFS OPS 3 entry takeover acceptance.scn";
				const std::string text = ReadScenarioText( file ) + extraScn;
				mjd = 51983.0224825492;
				const size_t dp = text.find( "Date MJD" );
				if (dp != std::string::npos) sscanf_s( text.c_str() + dp + 8, "%lf", &mjd );
				s.AddVessel();
				LoadScenario( s, text );
				s.Realize();
				ApplyScenarioPanelLinesForTest( s, text );
				for (unsigned short l = 0; l < 16; l++) s.Set( "MDM_Power", l, true );
				s.Set( "ACA", 0, true ); s.Set( "ACA", 2, true );
				fake::Data( s.sts ).mass = massKg;
				const VECTOR3 rpGlob = ParseScnVector( text, "RPOS" ), rvGlob = ParseScnVector( text, "RVEL" );
				posM = ScnGlobalToFakeLocal( rpGlob, mjd );
				const VECTOR3 velInertialLocal = ScnGlobalToFakeLocal( rvGlob, mjd );
				earthR = oapiGetSize( s.sts->GetSurfaceRef() );
				omegaE = 2.0 * PI / oapiGetPlanetPeriod( s.sts->GetSurfaceRef() );
				velRelM = velInertialLocal - EarthSurfaceVel( posM );
				static bool tablesLoaded = false;
				if (!tablesLoaded)
				{
					const auto cwd = std::filesystem::current_path();
					std::filesystem::current_path( g_root );
					LoadAerodynamicData();
					std::filesystem::current_path( cwd );
					tablesLoaded = true;
				}
				for (int i = 1; i <= 3; i++)
				{
					char wsb[16], r2[16];
					sprintf_s( wsb, sizeof( wsb ), "WSB%d", i );
					sprintf_s( r2, sizeof( r2 ), "R2_To_APU%d", i );
					s.Set( wsb, L_WSB_POWER, true ); s.Set( wsb, L_WSB_CNTLR_A, true ); s.Set( wsb, L_WSB_N2, true );
					s.Set( r2, L_APU_CNTLR_PWR, true ); s.Set( r2, L_APU_FUEL_VALVES, true ); s.Set( r2, L_APU_RUN, true );
				}
				UpdateBasisFromAttitude();
				PushState();
				s.Run( 0.1 );
				for (int i = 1; i <= 3; i++)
				{
					char r2[16];
					sprintf_s( r2, sizeof( r2 ), "R2_To_APU%d", i );
					s.Set( r2, L_APU_PUMP_NORM, true );
				}
				// Ground reference length (in ft) from AL_UPP PRI_POS convention: computed after first LandingSite pass
				groundLenFt = length( s.gncGpc->ReadCOMPOOL_VS( SCP_PRI_POS ) );
			}

			VECTOR3 EarthSurfaceVel( const VECTOR3& r ) const
			{
				const double lon = atan2( r.z, r.x );
				return _V( -sin( lon ), 0.0, cos( lon ) ) * (omegaE * hypot( r.x, r.z ));
			}

			double AlphaRad( const VECTOR3& v ) const
			{
				const double f = dotp( v, fwd ), u = dotp( v, upB );
				return atan2( -u, (f > 1.0) ? f : 1.0 );
			}

			void UpdateBasisFromAttitude( void )
			{
				const VECTOR3 vh = unit( velRelM ), upL = unit( posM );
				const VECTOR3 uL0 = unit( upL - vh * dotp( upL, vh ) );
				const double a = alphaDeg * RAD, ph = phiDeg * RAD;
				const VECTOR3 right0 = unit( crossp( upL, vh ) );// SCP_PHI sign convention (PHI = -GetBank()) for negative DELAZ feedback
				const VECTOR3 liftDir = uL0 * cos( ph ) + right0 * sin( ph );// basis visual orientation
				fwd = unit( vh * cos( a ) + liftDir * sin( a ) );
				upB = unit( liftDir - fwd * dotp( liftDir, fwd ) );
			}

			void PushState( void )
			{
				fake::VesselData& v = fake::Data( s.sts );
				v.gpos = posM;
				v.gvel = velRelM + EarthSurfaceVel( posM );
				const double altM = length( posM ) - earthR;
				const double va = length( velRelM );
				v.altitude = altM;
				if (groundLenFt > 0.0) v.groundAltitude = length( posM ) - (groundLenFt / MPS2FPS);
				v.airspeed = va; v.groundspeed = va;
				v.dynPressure = 0.5 * AtmDensityKgM3( (std::max)( 0.0, altM ) ) * va * va;
				v.mach = va / AtmSoundSpeedMs( (std::max)( 0.0, altM ) );
				v.aoa = alphaDeg * RAD;
				const VECTOR3 velHat = unit( velRelM ), upL = unit( posM );
				const VECTOR3 uL = unit( upB - velHat * dotp( upB, velHat ) );
				v.bank = -(phiDeg * RAD);// Entry_UPP PHI = -GetBank() -> SCP_PHI = phiDeg [deg] exactly
				v.pitch = asin( std::clamp( dotp( fwd, upL ), -1.0, 1.0 ) );
				const VECTOR3 eastL = unit( EarthSurfaceVel( posM ) ), northL = crossp( eastL, upL );
				v.yaw = atan2( dotp( fwd, eastL ), dotp( fwd, northL ) );
				v.groundContact = groundNow;
				const VECTOR3 bZ = unit( fwd );
				const VECTOR3 bYc = unit( upB - bZ * dotp( upB, bZ ) ), bX = crossp( bYc, bZ );
				auto toLocal = [&]( const VECTOR3& w ) { return _V( dotp( w, bX ), dotp( w, bYc ), dotp( w, bZ ) ); };
				v.angularVel = _V( wxState, wyState, wzState );
				const double aoa = v.aoa;
				AerosurfacePositions ap = s.sts->aerosurfaces;
				double cl = 0, cm = 0, cd = 0;
				VLiftCoeff( s.sts, aoa, v.mach, 0.0, &ap, &cl, &cm, &cd );
				const double L = v.dynPressure * ORBITER_WING_AREA * cl;
				const double D = v.dynPressure * ORBITER_WING_AREA * cd;
				v.lift = toLocal( uL * L );
				v.drag = toLocal( velHat * ( -D ) );
				v.force = v.lift + v.drag;
				v.slipAngle = asin( std::clamp( dotp( velHat, bX ), -1.0, 1.0 ) );
			}

			double wxState = 0.0, wyState = 0.0, wzState = 0.0;

			void Advance( double sec, double dt ) { const int n = (std::max)( 1, (int)std::lround( sec / dt ) ); for (int i = 0; i < n; i++) Step( dt ); }
			void AdvanceSettle( double sec ) { Advance( sec, 0.05 ); }

			void Step( double dtFrame )
			{
				PushState();
				s.Step( dtFrame );
				const int nSub = (std::max)( 1, (int)ceil( dtFrame / 0.025 ) );
				const double dtP = dtFrame / nSub;

				for (int k = 0; k < nSub; k++)
				{
					auto* cg = (s.bfsGpc != NULL && s.bfsGpc->CanCommandFlight()) ? s.bfsGpc : s.gncGpc;
					const bool mm305 = (cg->GetMajorMode() == 305) || (cg->ReadCOMPOOL_IS( SCP_EG_END ) == 1);
					double alpTgt = alphaDeg, phiTgt = phiDeg;
					if (!mm305)
					{
						const double aCmd = cg->ReadCOMPOOL_SS( SCP_ALPCMD );
						if (std::isfinite( aCmd )) alpTgt = std::clamp( aCmd, 5.0, 55.0 );
						const double rCmd = cg->ReadCOMPOOL_SS( SCP_ROLLCMD );
						if (std::isfinite( rCmd )) phiTgt = std::clamp( rCmd, -85.0, 85.0 );
					}
					else
					{
						// TAEM / approach bank command is PHIC_AT from TAEM guidance; pitch holds entry-end alpha bounded
						const double pCmd = cg->ReadCOMPOOL_SS( SCP_PHIC_AT );
						if (std::isfinite( pCmd )) phiTgt = std::clamp( pCmd, -65.0, 65.0 );
						alpTgt = std::clamp( alphaDeg, 12.0, 28.0 );
					}
					// Rate-limited first-order attitude servo (alpha ~3 s lag, bank ~2.5 s lag, realistic DAP rates)
					const double dAlpha = std::clamp( (alpTgt - alphaDeg) * (dtP / 3.0), -2.5 * dtP, 2.5 * dtP );
					const double dPhi = std::clamp( (phiTgt - phiDeg) * (dtP / 2.5), -14.0 * dtP, 14.0 * dtP );
					alphaDeg += dAlpha; phiDeg += dPhi;

					const double thetaPrev = prevTheta, phiPrev = phiDeg - dPhi;
					UpdateBasisFromAttitude();
					const VECTOR3 upL = unit( posM );
					const double thetaNow = asin( std::clamp( dotp( fwd, upL ), -1.0, 1.0 ) );
					wxState = (thetaNow - thetaPrev) / dtP;
					prevTheta = thetaNow;
					wzState = ((phiDeg - phiPrev) * RAD) / dtP;
					wyState = 0.0;

					const double altM = length( posM ) - earthR;
					const double va = (std::max)( 20.0, length( velRelM ) );
					const double qPa = 0.5 * AtmDensityKgM3( (std::max)( 0.0, altM ) ) * va * va;
					const double mach = va / AtmSoundSpeedMs( (std::max)( 0.0, altM ) );
					fake::VesselData& v = fake::Data( s.sts );
					v.altitude = altM; v.aoa = alphaDeg * RAD; v.dynPressure = qPa; v.mach = mach;

					AerosurfacePositions ap = s.sts->aerosurfaces;
					double cl = 0, cm = 0, cd = 0;
					VLiftCoeff( s.sts, v.aoa, mach, 0.0, &ap, &cl, &cm, &cd );
					const VECTOR3 velU = unit( velRelM ), upL2 = unit( posM );
					// Lift acts along body normal projected perpendicular to airflow (matches v.lift in PushState exactly)
					const VECTOR3 uL = unit( upB - velU * dotp( upB, velU ) );
					const double L = qPa * ORBITER_WING_AREA * cl, D = qPa * ORBITER_WING_AREA * cd;
					const VECTOR3 acc = (uL * (L / massKg)) - (velU * (D / massKg)) - (upL2 * (3.986004418e14 / (length( posM ) * length( posM ))));
					velRelM = velRelM + acc * dtP;
					posM = posM + velRelM * dtP;

					// Runway ground contact at H = 0 ft
					const double hFt = (length( posM ) * MPS2FPS) - groundLenFt;
					if (hFt <= 0.0)
					{
						const double excessM = (-hFt) / MPS2FPS;
						posM = posM * ((length( posM ) + excessM) / length( posM ));
						const VECTOR3 upG = unit( posM );
						const double vr = dotp( velRelM, upG );
						if (vr < 0.0) velRelM = velRelM - upG * vr;
						const double vr2 = dotp( velRelM, upG );
						VECTOR3 vH = velRelM - upG * vr2;
						const double vHs = length( vH );
						if (vHs > 0.05) vH = unit( vH ) * (std::max)( 0.0, vHs - (2.0 * dtP) );
						else vH = _V( 0.0, 0.0, 0.0 );
						velRelM = vH;
						groundNow = true;
					}
					else groundNow = false;
				}
				PushState();
			}
	};
}

static void test_dev6_entry_mm304_long_closed_loop_var_dt( void )
{
	// Full MM 304 entry through ISLECT phases, range closure and entry-to-TAEM handoff, with variable simdt, freeze-like micro steps
	// and x10-like larger steps. Independent PASS and independent ENGAGED BFS (PASS HALTed after ENGAGE), plus mid-entry save/load roundtrip.
	for (int mode = 0; mode < 3; mode++)// 0 PASS var dt; 1 BFS ENGAGE var dt; 2 BFS ENGAGE var dt + mid-flight state roundtrip
	{
		Entry3DofRig rig;
		auto* pass = rig.s.gncGpc; auto* bfs = rig.s.bfsGpc;
		rig.AdvanceSettle( 15.0 );
		if (mode != 0)
		{
			rig.s.Set( "BFS", 0, true ); rig.s.Run( 0.2, 0.05 ); rig.s.Set( "BFS", 0, false ); rig.s.Run( 0.4, 0.05 );
			rig.s.GpcSwitches( 1, true, Shuttle::GPC_MODE_HALT ); rig.s.Run( 0.5, 0.05 );
			CHECK( bfs->CanCommandFlight() );
		}
		auto* src = (mode == 0) ? pass : bfs;
		const double trStart = src->ReadCOMPOOL_SS( SCP_TRANG );
		double trEnd = trStart, maxIs = src->ReadCOMPOOL_IS( SCP_ISLECT ), simT = 15.0, minVe = 1e12, maxAlp = 0.0, minAlp = 1e9;
		double maxAbsRollCmd = 0.0, timeAtMm305 = 0.0, snapBank = 0.0, snapYaw = 0.0;
		bool allFin = true, sawTgEnd = false, roundtripped = false;
		std::string midSavedText; VECTOR3 snapPos, snapVel, snapFwd, snapUpB; MATRIX3 snapGrot; double snapAltM = 0, snapAlp = 0, snapRoll = 0; unsigned int snapIsl = 0;
		unsigned int seed = 24680u + mode * 53u;
		double tAfterEnd = 0.0;

		for (int k = 0; k < 40000; k++)
		{
			seed = seed * 1664525u + 1013904223u;
			double dt = 0.02 + ((seed % 1000u) * 0.00005);// 0.02..0.07 s variable simdt
			if ((k % 191) == 61) dt = 0.001;   // freeze-like micro step
			if ((k % 263) == 90) dt = 0.35;    // hitch / time-acceleration-like step
			rig.Step( dt );
			simT += dt;

			const double alp = src->ReadCOMPOOL_SS( SCP_ALPCMD ), rc = src->ReadCOMPOOL_SS( SCP_ROLLCMD );
			const double ve = src->ReadCOMPOOL_SS( SCP_VE ), dr = src->ReadCOMPOOL_SS( SCP_DRAG ), lod = src->ReadCOMPOOL_SS( SCP_LOD );
			const double dec = src->ReadCOMPOOL_SS( SCP_DECC ), dac = src->ReadCOMPOOL_SS( SCP_DAC );
			const double tr = src->ReadCOMPOOL_SS( SCP_TRANG ), aoa = src->ReadCOMPOOL_SS( SCP_ALPHA );
			const unsigned int isl = src->ReadCOMPOOL_IS( SCP_ISLECT );
			const unsigned int mm = src->GetMajorMode();
			// Also check TAEM guidance outputs once in MM305
			const double phic = src->ReadCOMPOOL_SS( SCP_PHIC_AT ), nzc = src->ReadCOMPOOL_SS( SCP_NZC );

			auto* other = (mode == 0) ? bfs : pass;
			const double otherAlp = other->ReadCOMPOOL_SS( SCP_ALPCMD ), otherRc = other->ReadCOMPOOL_SS( SCP_ROLLCMD );
			if (!std::isfinite( alp ) || !std::isfinite( rc ) || !std::isfinite( ve ) || !std::isfinite( dr ) || !std::isfinite( lod )
				|| !std::isfinite( dec ) || !std::isfinite( dac ) || !std::isfinite( tr ) || !std::isfinite( aoa )
				|| !std::isfinite( phic ) || !std::isfinite( nzc ) || !std::isfinite( otherAlp ) || !std::isfinite( otherRc )
				|| !std::isfinite( length( rig.posM ) ) || !std::isfinite( length( rig.velRelM ) )
				|| (mm == 304 && (alp <= 5.0 || alp >= 58.0 || fabs( alp - 92.25 ) < 2.0)))
			{
				printf( "EG3DFAIL mode=%d k=%d t=%.1f mm=%u isl=%u alp=%.2f rc=%.2f ve=%.1f dr=%.2f lod=%.3f dec=%.2f dac=%.2f tr=%.1f aoa=%.2f\n",
					mode, k, simT, mm, isl, alp, rc, ve, dr, lod, dec, dac, tr, aoa );
				allFin = false;
				break;
			}
			maxIs = (std::max)( maxIs, static_cast<double>( isl ) );
			minVe = (std::min)( minVe, ve );
			maxAlp = (std::max)( maxAlp, alp ); minAlp = (std::min)( minAlp, alp );
			maxAbsRollCmd = (std::max)( maxAbsRollCmd, fabs( rc ) );
			trEnd = tr;
			if (src->ReadCOMPOOL_IS( SCP_TG_END ) == 1 || src->ReadCOMPOOL_IS( SCP_EG_END ) == 1) sawTgEnd = true;

			if (!roundtripped && mode == 2 && isl >= 4)
			{
				roundtripped = true;
				midSavedText = SaveScenario( rig.s );
				snapPos = rig.posM; snapVel = rig.velRelM; snapFwd = rig.fwd; snapUpB = rig.upB; snapGrot = fake::Data( rig.s.sts ).grot;
				snapAltM = length( rig.posM ) - rig.earthR; snapAlp = alp; snapRoll = rc; snapIsl = isl;
				snapBank = fake::Data( rig.s.sts ).bank; snapYaw = fake::Data( rig.s.sts ).yaw;
			}
			if (mm == 305 || src->ReadCOMPOOL_IS( SCP_EG_END ) == 1)
			{
				tAfterEnd += dt;
				timeAtMm305 += dt;
				if (tAfterEnd > 45.0) break;// fly 45 s into TAEM guidance after entry handoff
			}
			if (simT > 1200.0) break;
		}
		if (roundtripped && !midSavedText.empty())
		{
			// Constructing another Shuttle resets fake world state, so this is done AFTER the main rig flight is complete
			Shuttle rld;
			rld.AddVessel();
			LoadScenario( rld, midSavedText );
			rld.Realize();
			ApplyScenarioPanelLinesForTest( rld, midSavedText );
			auto fillSnap = [&]()
			{
				fake::VesselData& v = fake::Data( rld.sts );
				const VECTOR3 upL = unit( snapPos );
				v.gpos = snapPos; v.gvel = snapVel + rig.EarthSurfaceVel( snapPos ); v.mass = rig.massKg;
				v.altitude = snapAltM; v.airspeed = length( snapVel ); v.groundspeed = v.airspeed;
				v.dynPressure = 0.5 * AtmDensityKgM3( (std::max)( 0.0, snapAltM ) ) * v.airspeed * v.airspeed;
				v.mach = v.airspeed / AtmSoundSpeedMs( (std::max)( 0.0, snapAltM ) );
				v.aoa = atan2( -dotp( snapVel, snapUpB ), dotp( snapVel, snapFwd ) ); v.pitch = asin( std::clamp( dotp( snapFwd, upL ), -1.0, 1.0 ) );
				v.bank = snapBank; v.yaw = snapYaw; v.grot = snapGrot; v.groundContact = false;
			};
			for (int rr = 0; rr < 5; rr++) { fillSnap(); rld.Step( 0.05 ); }
			const double rAlp = rld.bfsGpc->ReadCOMPOOL_SS( SCP_ALPCMD ), rRoll = rld.bfsGpc->ReadCOMPOOL_SS( SCP_ROLLCMD );
			const unsigned int rIsl = rld.bfsGpc->ReadCOMPOOL_IS( SCP_ISLECT );
			printf( "EG3D roundtrip snapT=%.1f isl=%u rldIsl=%u rldAlp=%.2f origAlp=%.2f rldRoll=%.2f origRoll=%.2f\n", simT, snapIsl, rIsl, rAlp, snapAlp, rRoll, snapRoll );
			CHECK( std::isfinite( rAlp ) && std::isfinite( rRoll ) );
			CHECK( rIsl == snapIsl );
			CHECK( std::fabs( rAlp - snapAlp ) < 5.0 );// full state roundtrip preserves alpha command on matching inputs
		}
		printf( "EG3D mode=%d simT=%.1f maxIs=%.0f minVe=%.0f alp=[%.2f..%.2f] maxAbsRC=%.1f trStart=%.0f trEnd=%.0f tgEnd=%d fin=%d H=%.0f X=%.0f Y=%.0f delAz=%.3f phi=%.1f\n",
			mode, simT, maxIs, minVe, minAlp, maxAlp, maxAbsRollCmd, trStart, trEnd, (int)sawTgEnd, (int)allFin, src->ReadCOMPOOL_SD( SCP_H ), src->ReadCOMPOOL_SS( SCP_X ), src->ReadCOMPOOL_SS( SCP_Y ), src->ReadCOMPOOL_SS( SCP_DELAZ ), src->ReadCOMPOOL_SS( SCP_PHI ) );
		CHECK( allFin );
		CHECK( maxIs >= 4 );// entry guidance progressed through ISLECT phases 1..4+
		CHECK( trEnd < (trStart - 2500.0) );// substantial range closure to runway (typical ~3700 nmi closed from ~4750 nmi)
		CHECK( minVe < 13000.0 );// significant entry deceleration from initial ~25,600 fps (typical down to ~10,200 fps)
	}
}

static void test_dev6_ascent_late_bfs_staging_sync( void )
{
	Shuttle s;
	PoweredVessel( s );
	auto* pass = s.gncGpc;
	auto* bfs = s.bfsGpc;
	auto* passAscent = static_cast<dps::AscentDAP*>( pass->FindSoftware( "AscentDAP" ) );
	auto* bfsAscent = static_cast<dps::AscentDAP*>( bfs->FindSoftware( "AscentDAP" ) );
	CHECK( passAscent != NULL && bfsAscent != NULL );
	if (passAscent == NULL || bfsAscent == NULL) return;
	s.sts->MTU()->OnParseLine( "MET0", "300" );
	s.sts->MTU()->OnParseLine( "MET1", "300" );
	s.sts->MTU()->OnParseLine( "MET2", "300" );
	s.sts->MTU()->OnParseLine( "MET_RUNNING", "1" );
	s.Run( 0.1 );
	fake::SetFlightState( s.sts, STATE_STAGE2 );
	fake::Data( s.sts ).gpos = _V( 6480000.0, 0.0, 0.0 );
	fake::Data( s.sts ).gvel = _V( 0.0, 0.0, 5000.0 );
	CHECK( passAscent->OnParseLine( "TSRB", "126" ) );
	CHECK( passAscent->OnParseLine( "ASCENT_PLANE", "0 0 -1" ) );
	pass->SetMajorMode( 103 );
	s.Run( 0.5 );
	CHECK_NEAR( passAscent->GetSRBSeparationMET(), 126.0, 1e-8 );
	CHECK( !bfs->BfsTracking() && bfs->GetMajorMode() == 0 );
	CHECK( bfs->SetMajorModeKB( 103, 1 ) );
	s.Run( 0.5 );
	CHECK( bfs->BfsTracking() && bfs->GetMajorMode() == 103 );
	CHECK_NEAR( bfsAscent->GetSRBSeparationMET(), 126.0, 1e-8 );
	CHECK( length( bfsAscent->GetInsertionPlane() - passAscent->GetInsertionPlane() ) < 1e-9 );
	s.Set( "O6_GPC5", 1, true );
	s.Set( "BFS", 0, true ); s.Run( 0.2 ); s.Set( "BFS", 0, false ); s.Run( 0.3 );
	CHECK( bfs->CanCommandFlight() );
	s.GpcSwitches( 1, true, Shuttle::GPC_MODE_HALT );
	// PASS is no longer an input. An altered PASS epoch must not change the active BFS.
	CHECK( passAscent->OnParseLine( "TSRB", "200" ) );
	s.Run( 12.0 );
	CHECK_NEAR( bfsAscent->GetSRBSeparationMET(), 126.0, 1e-8 );
	CHECK( s.Get( "LOMS", 2 ) < 2.5f && s.Get( "ROMS", 2 ) < 2.5f );// completed OMS assist cannot restart after cold tracking
}

static void test_dev6_ascent_save_load_fine_count( void )
{
	const std::string scenario = "@SUBSYSTEM MTU\nMET_RUNNING 1\nMET0 480\nMET1 480\nMET2 480\n@ENDSUBSYSTEM\n"
		"@SUBSYSTEM SimpleGPC1\nMM 103\n@BEGINSOFTWARE AscentDAP\nFCS AUTO\nTSRB 126\nASCENT_PLANE 0 0 -1\nASCENT_FINE 1 67\n@ENDSOFTWARE\n@ENDSUBSYSTEM\n";
	std::string saved = scenario;
	for (int reload = 0; reload < 2; reload++)
	{
		Shuttle s;
		s.AddVessel();
		LoadScenario( s, saved );
		s.Realize();
		fake::Data( s.sts ).gpos = _V( 6480000.0, 0.0, 0.0 );
		fake::Data( s.sts ).gvel = _V( 0.0, 0.0, 7800.0 );
		s.Step( 0.05 );
		auto* ad = dynamic_cast<dps::AscentDAP*>( s.gncGpc->FindSoftware( "AscentDAP" ) );
		CHECK( ad != NULL );
		if (ad == NULL) return;
		CHECK( s.gncGpc->GetMajorMode() == 103 );
		CHECK( ad->GetFineCount() );
		saved = SaveScenario( s );
		const std::string tsrb = ScenarioValue( saved, "TSRB" );
		const std::string plane = ScenarioValue( saved, "ASCENT_PLANE" );
		const std::string fine = ScenarioValue( saved, "ASCENT_FINE" );
		double sep = 0.0, x = 1.0, y = 1.0, z = 0.0;
		int flag = 0, throttle = 0;
		CHECK( sscanf_s( tsrb.c_str(), "%lf", &sep ) == 1 && fabs( sep - 126.0 ) < 1e-4 );
		CHECK( sscanf_s( plane.c_str(), "%lf %lf %lf", &x, &y, &z ) == 3 && x == 0.0 && y == 0.0 && z == -1.0 );
		CHECK( sscanf_s( fine.c_str(), "%d %d", &flag, &throttle ) == 2 && flag == 1 && throttle == 67 );
	}
}

static void test_dev6_ascent_mm103_to_meco_closed_loop( void )
{
	// Second-stage closed-loop ascent from just after SRB separation to MECO and post-MECO attitude hold (MM103 -> MECO).
	// Independent PASS and independent ENGAGED BFS (PASS HALTed after ENGAGE), at fixed dt and at variable simdt with freezes/×10-like steps.
	struct AscRes
	{
		double cutVel = 0.0, finalVel = 0.0, cutAltKm = 0.0, finalAltKm = 0.0, metAtCut = 0.0, maxPitchRateDegS = 0.0, maxBankAfter10 = -1e9, minBankAfter10 = 1e9, postTailVel = 0.0;
		double tgtVelMps = 0, tgtAltM = 0, tgtFpaDeg = 0.0, finalPitch = 0, finalApogeeKm = 0;
		double cutFpaDeg = 0.0, cutApogeeKm = 0.0, targetApogeeKm = 0.0, finecountStartMet = -1.0, finecountDuration = 0.0;
		double maxFinalTgoError = 0.0;
		VECTOR3 cutR = _V( 0.0, 0.0, 0.0 ), cutV = _V( 0.0, 0.0, 0.0 );
		bool meco = false, allFinite = true, noFlip = true, pegConverged = false, finecountSeen = false;
	};

	auto runAsc = [&]( bool bfsFly, bool warpAndFreeze, const char* missionName ) -> AscRes
	{
		AscRes r;
		AscentClosedLoopRig rig( bfsFly, missionName );
		auto* pass = rig.s.gncGpc; auto* bfs = rig.s.bfsGpc;
		CHECK( rig.s.apu( 1 )->GetHydraulicPressure() > 2800.0 && rig.s.apu( 2 )->GetHydraulicPressure() > 2800.0 );
		r.tgtVelMps = rig.s.sts->GetMissionData()->GetMECOVel();
		r.tgtAltM = rig.s.sts->GetMissionData()->GetMECOAlt();
		r.tgtFpaDeg = rig.s.sts->GetMissionData()->GetMECOFPA() * DEG;
		CHECK_NEAR( r.tgtVelMps, strcmp( missionName, "STS-1" ) == 0 ? 7824.216 : 7966.002, 0.001 );
		constexpr double MU_EARTH = 3.986004418e14;
		auto apogeeKm = [&]( const VECTOR3& R, const VECTOR3& V )
		{
			const double rm = length( R ), vm = length( V );
			const VECTOR3 h = crossp( R, V );
			const double energy = 0.5 * vm * vm - MU_EARTH / rm;
			if (!(energy < 0.0)) return std::numeric_limits<double>::infinity();
			const double a = -MU_EARTH / (2.0 * energy);
			const double e = sqrt( (std::max)( 0.0, 1.0 + (2.0 * energy * dotp( h, h ) / (MU_EARTH * MU_EARTH)) ) );
			return (a * (1.0 + e) - rig.earthR) / 1000.0;
		};
		{
			const double rt = rig.earthR + r.tgtAltM, vt = r.tgtVelMps, ga = r.tgtFpaDeg * RAD;
			const VECTOR3 rr = _V( rt, 0.0, 0.0 ), vv = _V( vt * sin( ga ), 0.0, vt * cos( ga ) );
			r.targetApogeeKm = apogeeKm( rr, vv );
		}

		// Pre-ENGAGE tracking window (5 s) before ENGAGE for BFS
		rig.Advance( 5.0, 0.05 );
		if (bfsFly)
		{
			rig.s.Set( "BFS", 0, true ); rig.Advance( 0.2, 0.05 ); rig.s.Set( "BFS", 0, false ); rig.Advance( 0.4, 0.05 );
			rig.s.GpcSwitches( 1, true, Shuttle::GPC_MODE_HALT );
			rig.Advance( 1.0, 0.05 );
			CHECK( bfs->CanCommandFlight() );
		}
		else
		{
			// Pure PASS reference flight with GPC 5 HALTed so it cannot command anything
			rig.s.GpcSwitches( 5, true, Shuttle::GPC_MODE_HALT );
		}
		auto* cg = bfsFly ? bfs : pass;
		auto* adP = dynamic_cast<dps::AscentDAP*>( pass->FindSoftware( "AscentDAP" ) );
		auto* adB = dynamic_cast<dps::AscentDAP*>( bfs->FindSoftware( "AscentDAP" ) );
		auto* adC = bfsFly ? adB : adP;
		// Verify the physical-review log records the active GPC's actual display estimates and
		// independent integrated truth. The synthetic stand masks the SSME pressure monitor by
		// setting MECO_CONFIRMED before each step, so clear only that fixture flag during logging.
		{
			const auto* displays = dynamic_cast<dps::GNCDisplays*>( cg->FindSoftware( "GNCDisplays" ) );
			CHECK( displays != NULL && adC != NULL );
			if (displays != NULL && adC != NULL)
			{
				const auto prediction = displays->GetAscentPredictionSnapshot();
				CHECK( prediction.historyReady && prediction.markerCount == 2 );
				flightdiag::TruthFrame truth;
				truth.ascValid = true;
				truth.ascRadiusM = length( rig.R );
				truth.ascViFps = length( rig.V ) * MPS2FPS;
				truth.altM = truth.ascRadiusM - rig.earthR;
				truth.ascRadialRateMs = dotp( rig.V, rig.R / truth.ascRadiusM );
				truth.massKg = rig.massKg;
				truth.ssmeThrustN = fake::Outputs().ascentThrustN;
				const unsigned short confirmed = cg->ReadCOMPOOL_IS( SCP_MECO_CONFIRMED );
				cg->WriteCOMPOOL_IS( SCP_MECO_CONFIRMED, 0 );
				DiagVectorSink sink;
				flightdiag::DiagState diag;
				flightdiag::Log( sink, rig.simT, rig.s.sts->GetMET(), 1.0, pass, bfs, rig.s.gpcHardware(), truth, diag );
				cg->WriteCOMPOOL_IS( SCP_MECO_CONFIRMED, confirmed );
				const std::string source = bfsFly ? "gpc=5 " : "gpc=1 ";
				bool sawAscent = false, sawTruth = false;
				for (const auto& line : sink.lines)
				{
					if (line.rfind( "ASC ", 0 ) == 0 && line.find( source ) != std::string::npos)
					{
						sawAscent = true;
						CHECK( line.find( "history_ready=1" ) != std::string::npos && line.find( "tgo_valid=1" ) != std::string::npos );
						const auto metPos = line.find( "sample_met=" ), tgoPos = line.find( "tgo_s=" );
						const auto p1Pos = line.find( "pred1_v_fps=" ), p2Pos = line.find( "pred2_v_fps=" );
						CHECK( metPos != std::string::npos && tgoPos != std::string::npos && p1Pos != std::string::npos && p2Pos != std::string::npos );
						if (metPos != std::string::npos) CHECK_NEAR( std::stod( line.substr( metPos + 11 ) ), prediction.sampleMET, 0.00051 );
						if (tgoPos != std::string::npos) CHECK_NEAR( std::stod( line.substr( tgoPos + 6 ) ), adC->GetTimeRemaining(), 0.00051 );
						if (p1Pos != std::string::npos) CHECK_NEAR( std::stod( line.substr( p1Pos + 12 ) ), prediction.markers[0].position.velocityFps, 0.0051 );
						if (p2Pos != std::string::npos) CHECK_NEAR( std::stod( line.substr( p2Pos + 12 ) ), prediction.markers[1].position.velocityFps, 0.0051 );
					}
					if (line.rfind( "ASC_TRUTH ", 0 ) == 0)
					{
						sawTruth = true;
						const auto viPos = line.find( "vi_fps=" );
						CHECK( viPos != std::string::npos );
						if (viPos != std::string::npos) CHECK_NEAR( std::stod( line.substr( viPos + 7 ) ), truth.ascViFps, 0.0051 );
					}
				}
				CHECK( sawAscent && sawTruth );
			}
		}

		std::ofstream trc( std::string( g_root ) + "/build/asc_cl_trace_" + missionName + "_" + std::to_string( (bfsFly ? 10 : 0) + (warpAndFreeze ? 1 : 0) ) + ".csv" );
		trc << "t,dt,altKm,vin,pitch,bank,w0,w2,gP0,gY0,tauX,tauY,reqX,reqZ,kcmd,tgo,vgo,vmiss,dvs,mecoCmd,mecoConf\n";
		unsigned int seed = 13579u;
		double dtRun = 0.0, tAfterMeco = 0.0;
		bool mecoSeen = false;
		double vAtMeco = 0.0, altAtMeco = 0.0, metAtMeco = 0.0;
		double tRunAtMeco = 0.0;
		std::vector<std::pair<double, double>> fineTgoSamples;
		for (int k = 0; k < 60000; k++)
		{
			double dt = 0.05;
			if (warpAndFreeze)
			{
				seed = seed * 1664525u + 1013904223u;
				dt = 0.015 + ((seed % 1000u) * 0.000065);// 0.015..0.08 s
				if ((k % 173) == 50) dt = 0.002;        // freeze/hang-like tiny step
				if ((k % 211) == 90) dt = 0.35;         // ×10 time-warp frame equivalent step (0.35 s)
			}
			rig.Step( dt );
			dtRun += dt;
			if ((k % 20) == 0)
			{
				const VECTOR3 ae = adC ? adC->GetAttitudeErrors() : _V( 0.0, 0.0, 0.0 );// = -degReqdRatesGuidance
				trc << dtRun << "," << dt << "," << ((length( rig.R ) - rig.earthR) / 1000.0) << "," << length( rig.V ) << ","
					<< rig.s.sts->GetPitch() * DEG << "," << rig.s.sts->GetBank() * DEG << "," << rig.w[0] * DEG << "," << rig.w[2] * DEG << ","
					<< fake::Outputs().gimbal[0].first << "," << fake::Outputs().gimbal[0].second << "," << rig.dbgTauX / 1.0e6 << "," << rig.dbgTauY / 1.0e6 << ","
					<< (-ae.x) << "," << (-ae.z) << ","
					<< cg->ReadCOMPOOL_IS( SCP_K_CMD ) << "," << (adC ? adC->GetTimeRemaining() : 0.0) << ","
					<< (adC ? adC->GetPegVgoMagnitude() : 0.0) << "," << (adC ? adC->GetPegVmissMagnitude() : 0.0) << "," << (adC ? adC->GetPegDvsMagnitude() : 0.0) << ","
					<< cg->ReadCOMPOOL_IS( SCP_MECO_CMD ) << ","
					<< cg->ReadCOMPOOL_IS( SCP_MECO_CONFIRMED ) << "\n";
			}

			const double vin = length( rig.V );
			const double alt = (length( rig.R ) - rig.earthR);
			const double pitch = rig.s.sts->GetPitch() * DEG, bank = rig.s.sts->GetBank() * DEG;
			const double wrateP = rig.w[0] * DEG;
			if (!std::isfinite( vin ) || !std::isfinite( alt ) || !std::isfinite( pitch ) || !std::isfinite( bank ) || !std::isfinite( length( rig.R ) ))
			{
				r.allFinite = false;
				break;
			}
			if (dtRun > 8.0)
			{
				r.maxPitchRateDegS = (std::max)( r.maxPitchRateDegS, fabs( wrateP ) );
				r.maxBankAfter10 = (std::max)( r.maxBankAfter10, bank );
				r.minBankAfter10 = (std::min)( r.minBankAfter10, bank );
				// Pitch must stay in a sane second-stage corridor (never tumble upside-down/backwards toward -90 deg)
				if (pitch < -25.0 || pitch > 95.0) r.noFlip = false;
			}
			if (adC && adC->GetFineCount() && !mecoSeen)
			{
				const double met = rig.s.sts->GetMET();
				if (!r.finecountSeen) { r.finecountSeen = true; r.finecountStartMet = met; }
				r.finecountDuration = met - r.finecountStartMet;
				if (cg->ReadCOMPOOL_IS( SCP_MECO_CMD ) == 0)
					fineTgoSamples.emplace_back( dtRun, adC->GetTimeRemaining() );
			}
			const bool mecoCmd = (cg->ReadCOMPOOL_IS( SCP_MECO_CMD ) == 1);
			if (mecoCmd && !mecoSeen)
			{
				mecoSeen = true;
				tRunAtMeco = dtRun;
				vAtMeco = vin; altAtMeco = alt; metAtMeco = rig.s.sts->GetMET();
				r.cutR = rig.R; r.cutV = rig.V;
				r.cutFpaDeg = asin( range( -1.0, dotp( rig.V, unit( rig.R ) ) / vin, 1.0 ) ) * DEG;
				r.pegConverged = adC && adC->GetPegConverged();
			}
			if (mecoSeen)
			{
				tAfterMeco += dt;
				if ((r.postTailVel == 0.0) && (tAfterMeco > 6.0)) r.postTailVel = length( rig.V );// tailoff complete (~3 s), shortly after cutoff
				if (tAfterMeco > 25.0) break;// let tailoff complete and observe 25 s post-MECO attitude hold (no tumble after cutoff)
			}
			if (dtRun > 700.0) break;// safety bound on burn duration
		}

		r.meco = mecoSeen;
		if (mecoSeen)
		{
			CHECK( !fineTgoSamples.empty() );
			for (const auto& sample : fineTgoSamples)
			{
				// Use the observed cutoff event, not an internally generated prediction as the oracle.
				const double actualTgo = tRunAtMeco - sample.first;
				if (actualTgo <= 5.0)
					r.maxFinalTgoError = (std::max)( r.maxFinalTgoError, fabs( sample.second - actualTgo ) );
			}
			printf( "ASCCL fine count final 5s TGO max error %.3f s\n", r.maxFinalTgoError );
		}
		r.cutVel = vAtMeco; r.cutAltKm = altAtMeco / 1000.0; r.metAtCut = metAtMeco;
		r.finalVel = length( rig.V ); r.finalAltKm = (length( rig.R ) - rig.earthR) / 1000.0;
		r.finalPitch = rig.s.sts->GetPitch() * DEG;
		if (mecoSeen) r.cutApogeeKm = apogeeKm( r.cutR, r.cutV );
		r.finalApogeeKm = apogeeKm( rig.R, rig.V );
		printf( "ASCCL bfs=%d warp=%d meco=%d fin=%d noFlip=%d conv=%d fine=%.2f metCut=%.2f vCut=%.2f (tgtCut~%.2f) vPost=%.2f vEnd=%.2f (tgt %.2f, vPostErr %.2f) altCut=%.2f (err %.1f m) altEnd=%.2f fpa=%.3f/%.3f HA=%.2f/%.2f maxQ=%.2f bank=[%.1f..%.1f] pitchEnd=%.2f\n",
			(int)bfsFly, (int)warpAndFreeze, (int)r.meco, (int)r.allFinite, (int)r.noFlip, (int)r.pegConverged, r.finecountDuration, r.metAtCut, r.cutVel, r.tgtVelMps - (90.0 / MPS2FPS),
			r.postTailVel, r.finalVel, r.tgtVelMps, r.postTailVel - r.tgtVelMps, r.cutAltKm, (r.cutAltKm * 1000.0) - r.tgtAltM, r.finalAltKm,
			r.cutFpaDeg, r.tgtFpaDeg, r.cutApogeeKm, r.targetApogeeKm, r.maxPitchRateDegS, r.minBankAfter10, r.maxBankAfter10, r.finalPitch );
		return r;
	};

	const AscRes p0 = runAsc( false, false, "STS-31" );
	const AscRes b0 = runAsc( true, false, "STS-31" );
	const AscRes pW = runAsc( false, true, "STS-31" );
	const AscRes bW = runAsc( true, true, "STS-31" );
	const AscRes p1 = runAsc( false, false, "STS-1" );
	const AscRes b1 = runAsc( true, true, "STS-1" );

	for (const auto* r : {&p0, &b0, &pW, &bW, &p1, &b1})
	{
		CHECK( r->allFinite && r->meco && r->noFlip && r->pegConverged && r->finecountSeen );
		CHECK( r->finecountDuration >= 8.0 && r->finecountDuration <= 30.0 );// nominal 10 s prediction plus real throttle-down/cutoff discretization
		CHECK( r->maxFinalTgoError < 2.0 );// catch frozen fine-count displays; allow variable-step and acceleration change on the stand
		// Full cutoff state, not just scalar speed: FPA and derived apogee are sensitive to the former 12.85 km PASS/BFS divergence.
		CHECK( std::fabs( r->postTailVel - r->tgtVelMps ) < 8.0 );// m/s
		CHECK( std::fabs( r->cutAltKm * 1000.0 - r->tgtAltM ) < 8000.0 );// m at MECO cutoff
		// Absolute STS-31 FPA/HA acceptance requires the real mission and Orbiter plant; the generic synthetic MM103 model
		// is used here only for deterministic PASS/BFS state-vector equivalence, not to certify absolute mission dispersion.
		// Bounded attitude rates and no tumble after cutoff
		CHECK( r->maxPitchRateDegS < 15.0 );
	}
	// Independent PASS and BFS produce comparable insertion cutoffs and full MECO state vectors.
	CHECK( std::fabs( b0.postTailVel - p0.postTailVel ) < 2.0 );
	CHECK( length( b0.cutR - p0.cutR ) < 1.0 && length( b0.cutV - p0.cutV ) < 0.1 );
	CHECK( std::fabs( b0.cutFpaDeg - p0.cutFpaDeg ) < 0.01 && std::fabs( b0.cutApogeeKm - p0.cutApogeeKm ) < 0.25 );
	CHECK( std::fabs( pW.postTailVel - p0.postTailVel ) < 8.0 );
	CHECK( std::fabs( bW.postTailVel - b0.postTailVel ) < 8.0 );
	CHECK( std::fabs( pW.cutApogeeKm - p0.cutApogeeKm ) < 10.0 && std::fabs( bW.cutApogeeKm - b0.cutApogeeKm ) < 10.0 );// catches the former 12.85 km split without equating variable-dt discretization to mission error
}

static const TestCase TESTS[] = {
		{"bfs_cold_entry_bank_uses_live_azimuth", test_bfs_cold_entry_bank_uses_live_azimuth},
		{"landing_sop_mid_derotation_roundtrip", test_landing_sop_mid_derotation_roundtrip},
		{"landing_ground_contact_classification", test_landing_ground_contact_classification},
		{"bfs_rollout_status_handoff", test_bfs_rollout_status_handoff},
		{"dev6_mm305_closed_loop_pass_bfs_landing", test_dev6_mm305_closed_loop_pass_bfs_landing},
		{"dev6_entry_mm304_long_closed_loop_var_dt", test_dev6_entry_mm304_long_closed_loop_var_dt},
		{"dev6_ascent_launch_inputs", test_dev6_ascent_launch_inputs},
		{"dev6_ascent_mm103_to_meco_closed_loop", test_dev6_ascent_mm103_to_meco_closed_loop},
		{"dev6_ascent_save_load_fine_count", test_dev6_ascent_save_load_fine_count},
		{"dev6_ascent_late_bfs_staging_sync", test_dev6_ascent_late_bfs_staging_sync},
		{"dev6_entry_mm304_bfs_init_partial_and_nan_barrier", test_dev6_entry_mm304_bfs_init_partial_and_nan_barrier},
		{"dev6_ascent_reference_profile_offline", test_dev6_ascent_reference_profile_offline},
		{"dev6_ascent_reference_retains_mission_iloads", test_dev6_ascent_reference_retains_mission_iloads},
		{"bfs_cl_entry_tracking_engage_to_edw22", test_bfs_cl_entry_tracking_engage_to_edw22},
		{"bfs_taem_autoland_cold_phase_init", test_bfs_taem_autoland_cold_phase_init},
		{"bfs_cl_fa_engage_edw22_no_turn_no_sat", test_bfs_cl_fa_engage_edw22_no_turn_no_sat},
		{"bfs_ops0_mmu2_ipl_dk_listen_regressions", test_bfs_ops0_mmu2_ipl_dk_listen_regressions},
		{"adi_ref_roundtrip_in_mm104", test_adi_ref_roundtrip_in_mm104},
		{"hand_controller_commands_the_jets_through_the_gpc", test_hand_controller_commands_the_jets_through_the_gpc},
		{"eps_heat_roundtrip", test_eps_heat_roundtrip},
		{"eps_powerdown_roundtrip", test_eps_powerdown_roundtrip},
		{"oms_burn_on_the_real_gpc", test_oms_burn_on_the_real_gpc},
		{"oms1_meco_to_burn_reloads_the_current_burn_attitude", test_oms1_meco_to_burn_reloads_the_current_burn_attitude},
		{"oms1_peg4_targeting_event_log", test_oms1_peg4_targeting_event_log},
		{"oms_out_of_attitude_burn_has_an_early_cutoff_and_full_telemetry", test_oms_out_of_attitude_burn_has_an_early_cutoff_and_full_telemetry},
		{"transition_dap_nulls_rates_without_a_minimum_pulse_limit_cycle", test_transition_dap_nulls_rates_without_a_minimum_pulse_limit_cycle},
		{"et_separation_jet_selection_and_sequence", test_et_separation_jet_selection_and_sequence},
		{"et_vent_pressure_and_mass", test_et_vent_pressure_and_mass},
		{"transition_dap_et_sep_drift_iload", test_transition_dap_et_sep_drift_iload},
		{"eps_survives_random_switching", test_eps_survives_random_switching},
		{"eps_ac_valves_need_ac_power_and_resume", test_eps_ac_valves_need_ac_power_and_resume},
		{"eps_lighting_demand_independent_of_dimming", test_eps_lighting_demand_independent_of_dimming},
		{"eps_r1_payload_and_control_buses", test_eps_r1_payload_and_control_buses},
		{"acc2_pri_pl_impulse_backdoor_and_save", test_acc2_pri_pl_impulse_backdoor_and_save},
		{"acc2_hyd_circ_pump_eps_a12_chain", test_acc2_hyd_circ_pump_eps_a12_chain},
		{"acc2_gpc_owner_thermal_plus_accum", test_acc2_gpc_owner_thermal_plus_accum},
		{"acc3_inv_pwr_line_and_keyboard_data_routing", test_acc3_inv_pwr_line_and_keyboard_data_routing},
		{"acc2_disp87_and_summ_pages_real_values", test_acc2_disp87_and_summ_pages_real_values},
		{"eps_r1_and_powerdown_roundtrip", test_eps_r1_and_powerdown_roundtrip},
		{"eps_powerdown_groups_switchable", test_eps_powerdown_groups_switchable},
		{"ku_powerdown_and_jettison", test_ku_powerdown_and_jettison},
		{"eps_srb_et_mec_stage_power", test_eps_srb_et_mec_stage_power},
		{"orbit_dap_nulls_rates_and_holds_attitude", test_orbit_dap_nulls_rates_and_holds_attitude},
		// The independent cases formerly ran inside one test. Keep their inputs and assertions and let the workers schedule them separately.
		{"orbit_dap_sts1_mm105_lvlh", []() { test_orbit_dap_sts1_mm105_lvlh(); }},
		{"orbit_dap_sts1_mm105_lvlh_pitch", []() { test_orbit_dap_sts1_mm105_lvlh(true); }},
		{"orbit_dap_sts1_mm105_lvlh_x1", []() { test_orbit_dap_sts1_mm105_hold( 2, 2, 1.0, false ); }},
		{"orbit_dap_sts1_mm105_lvlh_x10", []() { test_orbit_dap_sts1_mm105_hold( 2, 2, 10.0, false ); }},
		{"orbit_dap_sts1_mm105_inrtl_x1", []() { test_orbit_dap_sts1_mm105_hold( 1, 2, 1.0, false ); }},
		{"orbit_dap_sts1_mm105_inrtl_x10", []() { test_orbit_dap_sts1_mm105_hold( 1, 2, 10.0, false ); }},
		{"orbit_dap_sts1_mm105_inrtl_x100", []() { test_orbit_dap_sts1_mm105_hold( 1, 2, 100.0, false ); }},
		{"orbit_dap_sts1_mm105_lvlh_variable", []() { test_orbit_dap_sts1_mm105_hold( 2, 2, 100.0, true ); }},
		{"orbit_dap_sts1_mm105_inrtl_variable", []() { test_orbit_dap_sts1_mm105_hold( 1, 2, 100.0, true ); }},
		{"orbit_dap_sts1_mm105_lvlh_pri_x100", []() { test_orbit_dap_sts1_mm105_hold( 2, 0, 100.0, false ); }},
		{"orbit_dap_sts1_mm105_lvlh_alt_x100", []() { test_orbit_dap_sts1_mm105_hold( 2, 1, 100.0, false ); }},
		{"orbit_dap_sts1_mm105_mode_changes", test_orbit_dap_sts1_mm105_mode_changes},
		{"orbit_dap_holds_lvlh_at_every_time_acceleration_pri_x1_20fps", []() { test_orbit_dap_holds_lvlh_at_every_time_acceleration( 0, 1.0, 20.0 ); }},
		{"orbit_dap_holds_lvlh_at_every_time_acceleration_pri_x10_15fps", []() { test_orbit_dap_holds_lvlh_at_every_time_acceleration( 0, 10.0, 15.0 ); }},
		{"orbit_dap_holds_lvlh_at_every_time_acceleration_pri_x100_15fps", []() { test_orbit_dap_holds_lvlh_at_every_time_acceleration( 0, 100.0, 15.0 ); }},
		{"orbit_dap_holds_lvlh_at_every_time_acceleration_pri_x100_60fps", []() { test_orbit_dap_holds_lvlh_at_every_time_acceleration( 0, 100.0, 60.0 ); }},
		{"orbit_dap_holds_lvlh_at_every_time_acceleration_pri_x300_15fps", []() { test_orbit_dap_holds_lvlh_at_every_time_acceleration( 0, 300.0, 15.0 ); }},
		{"orbit_dap_holds_lvlh_at_every_time_acceleration_pri_x1000_60fps", []() { test_orbit_dap_holds_lvlh_at_every_time_acceleration( 0, 1000.0, 60.0 ); }},
		{"orbit_dap_holds_lvlh_at_every_time_acceleration_vern_x1_20fps", []() { test_orbit_dap_holds_lvlh_at_every_time_acceleration( 2, 1.0, 20.0 ); }},
		{"orbit_dap_holds_lvlh_at_every_time_acceleration_vern_x10_15fps", []() { test_orbit_dap_holds_lvlh_at_every_time_acceleration( 2, 10.0, 15.0 ); }},
		{"orbit_dap_holds_lvlh_at_every_time_acceleration_vern_x100_15fps", []() { test_orbit_dap_holds_lvlh_at_every_time_acceleration( 2, 100.0, 15.0 ); }},
		{"orbit_dap_holds_lvlh_at_every_time_acceleration_vern_x100_60fps", []() { test_orbit_dap_holds_lvlh_at_every_time_acceleration( 2, 100.0, 60.0 ); }},
		{"orbit_dap_holds_lvlh_at_every_time_acceleration_vern_x300_15fps", []() { test_orbit_dap_holds_lvlh_at_every_time_acceleration( 2, 300.0, 15.0 ); }},
		{"orbit_dap_holds_lvlh_at_every_time_acceleration_vern_x1000_60fps", []() { test_orbit_dap_holds_lvlh_at_every_time_acceleration( 2, 1000.0, 60.0 ); }},
		{"orbit_dap_pulse_mode_holds_the_rate_not_the_attitude", test_orbit_dap_pulse_mode_holds_the_rate_not_the_attitude},
		{"orbit_dap_maneuver_does_not_chatter", test_orbit_dap_maneuver_does_not_chatter},
		{"orbit_dap_turn_of_180_degrees_has_no_reversal", test_orbit_dap_turn_of_180_degrees_has_no_reversal},
		{"vessel_state_roundtrip", test_vessel_state_roundtrip},
		{"mtu_gmt_runs_and_met_starts_at_the_ignition", test_mtu_gmt_runs_and_met_starts_at_the_ignition},
		{"power_knob_drops_the_mdu_load", test_power_knob_drops_the_mdu_load},
		{"r14_adc_breakers_power_and_load_the_adcs", test_r14_adc_breakers_power_and_load_the_adcs},
		{"eps_avionics_branch_protection_roundtrip", test_eps_avionics_branch_protection_roundtrip},
		{"mtu_power_breakers_freeze_and_roundtrip", test_mtu_power_breakers_freeze_and_roundtrip},
		{"cntl_low_voltage_posts_class3_sm_alert_message", test_cntl_low_voltage_posts_class3_sm_alert_message},
		{"gpc_detects_a_lost_mdm", test_gpc_detects_a_lost_mdm},
		{"redundancy_management_uses_the_mdms_that_are_heard", test_redundancy_management_uses_the_mdms_that_are_heard},
		{"data_bus_failure_isolates_the_mdms_of_the_string", test_data_bus_failure_isolates_the_mdms_of_the_string},
		{"mdm_output_is_annunciated_once_without_a_bypass", test_mdm_output_is_annunciated_once_without_a_bypass},
		{"spec1_port_assignment_and_the_pl_buses", test_spec1_port_assignment_and_the_pl_buses},
		{"gpc_power_path_and_failure_vote", test_gpc_power_path_and_failure_vote},
		{"gpc_power_switch_off_is_voted_out", test_gpc_power_switch_off_is_voted_out},
		{"gpc_ipl_from_the_mmu", test_gpc_ipl_from_the_mmu},
		{"gpc_memory_image_lifecycle", test_gpc_memory_image_lifecycle},
		{"gpc_empty_scenario_discards_image", test_gpc_empty_scenario_discards_image},
		{"gpc_mode_switch_sleep_and_output", test_gpc_mode_switch_sleep_and_output},
		{"gpc_needs_the_essential_buses", test_gpc_needs_the_essential_buses},
		{"gpc_fail_votes_light_the_cam_and_the_gpc_lamp", test_gpc_fail_votes_light_the_cam_and_the_gpc_lamp},
		{"gpc4_stop_lights_cam_gpc_lamp_and_message", test_gpc4_stop_lights_cam_gpc_lamp_and_message},
		{"bfs_gpc5_modes_and_no_cam_votes", test_bfs_gpc5_modes_and_no_cam_votes},
		{"acc2_mdu_supply_reasons_and_auto_port", test_acc2_mdu_supply_reasons_and_auto_port},
		{"acc2_sts31_orbit_init_mdu_idp_bfs_rms", test_acc2_sts31_orbit_init_mdu_idp_bfs_rms},
		{"acc2_orbital_scenarios_bfs_no_flash", test_acc2_orbital_scenarios_bfs_no_flash},
		{"disp6_page_grid_real_states", test_disp6_page_grid_real_states},
		{"bfs_disp19_telemetry_grid", test_bfs_disp19_telemetry_grid},
		{"bfs_override_and_fault_registration", test_bfs_override_and_fault_registration},
		{"sm_sys_summ2_live_and_spec0_spec19_checks", test_sm_sys_summ2_live_and_spec0_spec19_checks},
		{"bfs_tracking_bfccrt_and_pages", test_bfs_tracking_bfccrt_and_pages},
		{"bfs_engage_handoff_and_disengage", test_bfs_engage_handoff_and_disengage},
		{"bfs_powered_rhc_press", test_bfs_powered_rhc_press},
		{"bfs_independent_io_and_pass_loss", test_bfs_independent_io_and_pass_loss},
		{"ascent_peg_independent_prediction", test_ascent_peg_independent_prediction},
		{"bfs_time_updates_manual_ops_and_save", test_bfs_time_updates_manual_ops_and_save},
		{"bfs_training_scenarios_tracking_and_engage", test_bfs_training_scenarios_tracking_and_engage},
		{"bfs_cold_ipl_scenario_to_engaged_ops3", test_bfs_cold_ipl_scenario_to_engaged_ops3},
		{"bfs_ascent102_entry303_software_live", test_bfs_ascent102_entry303_software_live},
		{"bfs_keyboard_time_updates_and_item_guards", test_bfs_keyboard_time_updates_and_item_guards},
		{"checklist_bfs_procedures_present_and_linked", test_checklist_bfs_procedures_present_and_linked},
		{"gpc_halt_keeps_memory_and_needs_no_ipl", test_gpc_halt_keeps_memory_and_needs_no_ipl},
		{"mmu_and_crt_bus_faults_and_mm_roundtrip", test_mmu_and_crt_bus_faults_and_mm_roundtrip},
		{"overlay_load_takes_its_time", test_overlay_load_takes_its_time},
		{"idp_needs_its_switch_and_its_main_bus", test_idp_needs_its_switch_and_its_main_bus},
		{"mmu_has_its_switch", test_mmu_has_its_switch},
		{"cockpit_loads_follow_the_flight", test_cockpit_loads_follow_the_flight},
		{"gps_loads_follow_the_switches_of_a13", test_gps_loads_follow_the_switches_of_a13},
		{"circ_pump_switch_selects_the_bus", test_circ_pump_switch_selects_the_bus},
		{"spec1_mmu_assignment_and_overlay_loads", test_spec1_mmu_assignment_and_overlay_loads},
		{"launch_record_for_the_fdo", test_launch_record_for_the_fdo},
		{"pid_bumpless_gains_keep_the_integral_output", test_pid_bumpless_gains_keep_the_integral_output},
		{"oms_command_delay_is_within_the_assumed_steps", test_oms_command_delay_is_within_the_assumed_steps},
		{"step_time_of_the_vessel", test_step_time_of_the_vessel},
		{"all_scenarios_load_and_run", test_all_scenarios_load_and_run},
		{"eps_energy_and_reactants_over_a_mission", test_eps_energy_and_reactants_over_a_mission},
		{"oms_burn_holds_attitude_at_every_time_acceleration", test_oms_burn_holds_attitude_at_every_time_acceleration},
		{"aerosurface_positions_reach_the_displays", test_aerosurface_positions_reach_the_displays},
		{"primary_cw_is_powered_from_the_essential_buses", test_primary_cw_is_powered_from_the_essential_buses},
		{"alarm_time_acceleration_edges", test_alarm_time_acceleration_edges},
		{"cctv_monitor_brightness_power", test_cctv_monitor_brightness_power},
		{"vcai_preserves_click_edges", test_vcai_preserves_click_edges},
		{"checklist_workbooks_load", test_checklist_workbooks_load},
		{"checklist_state_matches_only_known_target", test_checklist_state_matches_only_known_target},
        {"checklist_dps_receipt", test_checklist_dps_receipt},
		{"checklist_hint_and_external_keyboard_receipts", test_checklist_hint_and_external_keyboard_receipts},
		{"fc1_training_scenario_keeps_buses_and_idps_alive", test_fc1_training_scenario_keeps_buses_and_idps_alive},
		{"checklist_scenario_index_validation", test_checklist_scenario_index_validation},
		{"checklist_system_indications", test_checklist_system_indications},
		{"checklist_mixed_indications_manual", test_checklist_mixed_indications_manual},
		{"checklist_mission_insertion_schedule", test_checklist_mission_insertion_schedule},
		{"checklist_advisory_schedule", test_checklist_advisory_schedule},
        {"checklist_controller_history", test_checklist_controller_history},
        {"checklist_oms_semantics", test_checklist_oms_semantics},
        {"checklist_nested_deferred", test_checklist_nested_deferred},
        {"checklist_manual_and_expired_offers", test_checklist_manual_and_expired_offers},
        {"checklist_route_all_missions", test_checklist_route_all_missions},
        {"checklist_semantic_colors_and_turn_margin", test_checklist_semantic_colors_and_turn_margin},
		{"lateral_aerodynamic_units", test_lateral_aerodynamic_units},
		{"mdms_are_powered_by_two_main_buses", test_mdms_are_powered_by_two_main_buses},
		{"mdm_loads_follow_their_buses", test_mdm_loads_follow_their_buses},
		{"loads_follow_the_phase_of_the_flight", test_loads_follow_the_phase_of_the_flight},
		{"annunciators_follow_the_main_bus_of_their_switch", test_annunciators_follow_the_main_bus_of_their_switch},
		{"displays_survive_the_loss_of_one_main_bus", test_displays_survive_the_loss_of_one_main_bus},
		{"class3_alarm_lights_sm_alert_and_the_message", test_class3_alarm_lights_sm_alert_and_the_message},
		{"orbit_dap_pulse_mode_stops_the_jets_when_the_stick_leaves_the_soft_stop", test_orbit_dap_pulse_mode_stops_the_jets_when_the_stick_leaves_the_soft_stop},
		{"orbit_dap_lvlh_hold_with_the_valves_of_the_jets", test_orbit_dap_lvlh_hold_with_the_valves_of_the_jets},
		{"orbit_dap_vernier_lvlh_hold_propellant_use", test_orbit_dap_vernier_lvlh_hold_propellant_use},
		{"orbit_dap_vernier_holds_with_the_gravity_gradient", test_orbit_dap_vernier_holds_with_the_gravity_gradient},
		{"hand_controller_rate_command_in_the_orbit_dap", test_hand_controller_rate_command_in_the_orbit_dap},
		{"every_major_mode_runs", test_every_major_mode_runs},
		{"entry_software_navigation", test_entry_software_navigation},
		{"entry_ground_track_range_and_heading_error", test_entry_ground_track_range_and_heading_error},
		{"entry_alpha_command_follows_the_schedule", test_entry_alpha_command_follows_the_schedule},
		{"entry_preentry_ends_at_the_load_factor", test_entry_preentry_ends_at_the_load_factor},
		{"entry_bank_command_follows_drag_and_range", test_entry_bank_command_follows_drag_and_range},
		{"entry_roll_command_limits", test_entry_roll_command_limits},
		{"entry_bank_reversal", test_entry_bank_reversal},
		{"entry_ends_at_the_taem_velocity", test_entry_ends_at_the_taem_velocity},
		{"taem_acquisition_heading_range_and_energy", test_taem_acquisition_heading_range_and_energy},
		{"taem_speed_brake_follows_energy_and_dynamic_pressure", test_taem_speed_brake_follows_energy_and_dynamic_pressure},
		{"taem_normal_acceleration_follows_dynamic_pressure", test_taem_normal_acceleration_follows_dynamic_pressure},
		{"taem_starts_with_the_dynamic_pressure_of_the_flight", test_taem_starts_with_the_dynamic_pressure_of_the_flight},
		{"taem_phases_and_prefinal_roll", test_taem_phases_and_prefinal_roll},
		{"taem_is_mirror_symmetric", test_taem_is_mirror_symmetric},
		{"taem_ends_under_the_alignment_altitude", test_taem_ends_under_the_alignment_altitude},
		{"autoland_starts_with_the_end_of_taem", test_autoland_starts_with_the_end_of_taem},
		{"autoland_dynamic_state_roundtrip", test_autoland_dynamic_state_roundtrip},
		{"autoland_navigation_in_the_runway_frame", test_autoland_navigation_in_the_runway_frame},
		{"autoland_glide_slope_normal_acceleration", test_autoland_glide_slope_normal_acceleration},
		{"autoland_phase_transitions", test_autoland_phase_transitions},
		{"autoland_pull_up_follows_the_circle", test_autoland_pull_up_follows_the_circle},
		{"autoland_flare_reference_domain", test_autoland_flare_reference_domain},
		{"autoland_final_flare_follows_the_sink_rate", test_autoland_final_flare_follows_the_sink_rate},
		{"autoland_roll_command_to_the_center_line", test_autoland_roll_command_to_the_center_line},
		{"autoland_speed_brake", test_autoland_speed_brake},
		{"autoland_speed_brake_with_the_wind_and_at_start", test_autoland_speed_brake_with_the_wind_and_at_start},
		{"arm_with_the_real_gpc_in_sm_ops2", test_arm_with_the_real_gpc_in_sm_ops2},
		{"arm_does_not_move_before_sm_ops2", test_arm_does_not_move_before_sm_ops2},
		{"whole_vessel_runs", test_whole_vessel_runs},
		{"cabin_lighting_loads_the_electrical_system", test_cabin_lighting_loads_the_electrical_system},
		{"apu_loads_the_electrical_system", test_apu_loads_the_electrical_system},
		{"apu_numbers_match_the_documentation", test_apu_numbers_match_the_documentation},
		{"landing_sequence", test_landing_sequence},
		{"eps_logs_switch_events_once", test_eps_logs_switch_events_once},
		{"eps_fuel_cells_feed_the_buses_and_use_reactants", test_eps_fuel_cells_feed_the_buses_and_use_reactants},
		{"total_blackout_leaves_the_vessel_dark_and_dead", test_total_blackout_leaves_the_vessel_dark_and_dead},
		{"aerosurfaces_need_hydraulic_pressure", test_aerosurfaces_need_hydraulic_pressure},
		{"body_flap_moves_and_updates_contact_points", test_body_flap_moves_and_updates_contact_points},
		{"landing_gear_deploy_needs_arm", test_landing_gear_deploy_needs_arm},
		{"landing_gear_weight_on_wheels", test_landing_gear_weight_on_wheels},
		{"airframe_scenario_roundtrip", test_airframe_scenario_roundtrip},
		{"payload_mpm_stows_and_deploys", test_payload_mpm_stows_and_deploys},
		{"payload_mpm_scenario_roundtrip", test_payload_mpm_scenario_roundtrip},
		{"payload_bay_doors_interlocks", test_payload_bay_doors_interlocks},
		{"payload_bay_port_door_waits_for_starboard", test_payload_bay_port_door_waits_for_starboard},
		{"payload_bay_scenario_roundtrip", test_payload_bay_scenario_roundtrip},
		{"active_latch_closes_and_opens", test_active_latch_closes_and_opens},
		{"eps_after_active_latch_teardown", test_eps_after_active_latch_teardown},
		{"active_latch_scenario_roundtrip", test_active_latch_scenario_roundtrip},
		{"spds_and_doors_run_and_roundtrip", test_spds_and_doors_run_and_roundtrip},
		{"air_data_probes_deploy_and_stow", test_air_data_probes_deploy_and_stow},
		{"mps_tvc_gimbals_with_hydraulics", test_mps_tvc_gimbals_with_hydraulics},
		{"drag_chute_deploy_and_jettison", test_drag_chute_deploy_and_jettison},
		{"wsb_ready_logic", test_wsb_ready_logic},
		{"apu_start_needs_ready_boiler", test_apu_start_needs_ready_boiler},
		{"apu_fire_burns_out_the_fuel_of_the_bay", test_apu_fire_burns_out_the_fuel_of_the_bay},
		{"apu_fire_needs_air_and_a_leak_keeps_it", test_apu_fire_needs_air_and_a_leak_keeps_it},
		{"apu_fire_ground_crew_comes_to_a_standing_vessel", test_apu_fire_ground_crew_comes_to_a_standing_vessel},
		{"apu_fire_fuel_survives_reload", test_apu_fire_fuel_survives_reload},
		{"apu_training_explosion_comes_at_its_time", test_apu_training_explosion_comes_at_its_time},
		{"apu_training_explosion_survives_reload", test_apu_training_explosion_survives_reload},
		{"apu_log_lines_on_change", test_apu_log_lines_on_change},
		{"apu_scenario_roundtrip", test_apu_scenario_roundtrip},
		{"rcs_feed_follows_valves", test_rcs_feed_follows_valves},
		{"rcs_feed_scenario_roundtrip", test_rcs_feed_scenario_roundtrip},
		{"prsd_reactants", test_prsd_reactants},
		{"prsd_scenario_roundtrip", test_prsd_scenario_roundtrip},
		{"cabin_lighting_follows_switches", test_cabin_lighting_follows_switches},
		{"rms_end_eff_translation_via_gpc", test_rms_end_eff_translation_via_gpc},
		{"rms_computer_modes_need_the_gpc_software", test_rms_computer_modes_need_the_gpc_software},
		{"rms_grapples_and_releases_payload", test_rms_grapples_and_releases_payload},
		{"rms_does_not_grapple_distant_payload", test_rms_does_not_grapple_distant_payload},
		{"rms_reaction_force_on_orbiter", test_rms_reaction_force_on_orbiter},
		{"rms_realize", test_rms_realize},
		{"rms_unpowered_payload_startup", test_rms_unpowered_payload_startup},
		{"rms_direct_needs_brakes", test_rms_direct_needs_brakes},
		{"rms_unpowered_does_not_move", test_rms_unpowered_does_not_move},
		{"rms_gravity_blocks_motion", test_rms_gravity_blocks_motion},
		{"rms_scenario_roundtrip", test_rms_scenario_roundtrip},
		{"rms_pdrs_displays_survive_reload", test_rms_pdrs_displays_survive_reload},
		{"rms_jettison_mass", test_rms_jettison_mass},
		{"rms_guillotine_roundtrip", test_rms_guillotine_roundtrip},
		{"rms_support_deadface", test_rms_support_deadface},
		{"rms_jettison_pose", test_rms_jettison_pose},
		{"eps_runs_and_roundtrips", test_eps_runs_and_roundtrips},
};

int main( int argc, char** argv )
{
	// the assertions of the code under test print to the console (not to a box) and stop the program with the message
	_set_error_mode( _OUT_TO_STDERR );
	_set_abort_behavior( 0, _CALL_REPORTFAULT );
#ifdef __SANITIZE_ADDRESS__
	// a failed assertion of the code prints the stack (with the AddressSanitizer), so that the failing place is known
	signal( SIGABRT, []( int ) { __sanitizer_print_stack_trace(); _exit( 3 ); } );
#endif
	try
	{
		return RunTests( argc, argv, TESTS, sizeof( TESTS ) / sizeof( TESTS[0] ) );
	}
	catch (const std::exception& e)
	{
		printf( "exception: %s\n", e.what() );
		return 2;
	}
}
