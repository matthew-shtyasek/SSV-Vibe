// Tests of the math of the RMS (OV/RMSMath.h and the helpers of SSVlib it uses). No Orbiter is needed to run them.
// Build and run with tests\run_tests.ps1.
#include <OrbiterAPI.h>
#include <cstdio>
#include <cstdlib>
#include <set>
#include <limits>
#include <cmath>

// the SSVlib math is compiled in this file; the Orbiter calls it makes for debug output are removed
static char g_debugstring[1024];
#define oapiDebugString() g_debugstring
#define oapiWriteLog(x) ((void)0)
#include "../SSVlib/src/MathSSV.cpp"
#include "../OV/RMSMath.h"
#include "../OV/PTGMath.h"
#include "../OV/ControllerMath.h"
#include "../OV/dps/ChecklistCommand.h"
#include "../OV/RCSMath.h"
#include "../OV/ADIMath.h"
#include "../OV/APUModel.h"
#include "../OV/RMSReaction.h"
#include "../OV/RMSKin.h"
#include "../OV/PDRSLogic.h"
#include "../OV/PDRSProtocol.h"
#include "../OV/HydModel.h"
#include "../OV/Dispersion.h"
#include "../OV/HydActuator.h"
#include "../OV/RCSJets.h"
#include "../OV/RCSValves.h"
#include "../OV/EPSModel.h"
#include "../OV/DisplayPower.h"
#include "../OV/vc/TalkbackSegments.h"
#include "../OV/dps/BfsRules.h"
#include "../OV/vc/FdfBookMap.h"
#include "../OV/EPSItems.h"
#include "../OV/EPSNoise.h"
#include "../OV/RMSMotors.h"
#include "../OV/RMSDynamics.h"
#include "../OV/RelNavFilter.h"
#include "../OV/ParameterValues.h"
#include "../OV/SettingsModel.h"
#include "../OV/dps/Software/GNC/AscentTrajPlot.h"
#include "../OV/mps/SSMEShutdownModel.h"
#include "../OV/FreeMoveMath.h"
#include "../OV/LightingMath.h"
#include "../OV/CabinLightingData.h"
#include "../OV/MassProps.h"
#include "../OV/HandControllers.h"
#include "../Keyboard/KeyboardCore.cpp"
#include "../ExternalMDU/MduCore.cpp"
#include "../OV/FlightLog.h"
#include "../OV/PRLA_defs.h"
#include <fstream>
#include <cstring>
#include <ctime>
#include <map>
#include <sstream>
#include <tuple>
#include <string>
#include <vector>

#include "check.h"

static double frand( double a, double b )
{
	return a + ((b - a) * (rand() / (double)RAND_MAX));
}

static VECTOR3 randvec( double a, double b )
{
	return _V( frand( a, b ), frand( a, b ), frand( a, b ) );
}

static MATRIX3 randrot( void )
{
	VECTOR3 axis = randvec( -1.0, 1.0 );
	axis = axis / length( axis );
	return RMSMath::MatrixFromAxisAngle( axis, frand( 0.0, 3.0 ) );
}

static void near_vec( const VECTOR3& a, const VECTOR3& b, double tol, int line )
{
	g_checks++;
	if (length( a - b ) > tol)
	{
		g_failed++;
		printf( "FAILED line %d: (%.6f %.6f %.6f) != (%.6f %.6f %.6f)\n", line, a.x, a.y, a.z, b.x, b.y, b.z );
	}
}
#define CHECK_VEC( a, b, tol ) near_vec( (a), (b), (tol), __LINE__ )

// the IK frame is the body frame rolled by the rollout angle: the position conversion used by the RMS code must agree with it
static void test_frames( void )
{
	const double rollout = 19.48;
	for (int i = 0; i < 100; i++)
	{
		VECTOR3 v = randvec( -10.0, 10.0 );
		// RMS code: IK = Convert( RotateVectorZ( local, -rollout ) ), the controls use IK = RotateVectorX( body, rollout )
		VECTOR3 a = RotateVectorX( RMSMath::LocalToBody( v ), rollout );
		VECTOR3 b = RMSMath::LocalToBody( RotateVectorZ( v, -rollout ) );
		CHECK_VEC( a, b, 1e-9 );
	}
	// body axes to BACS: forward = -tail, starboard = -port, down = down
	CHECK_VEC( RMSMath::BodyToBACS( _V( 1.0, 2.0, 3.0 ) ), _V( -1.0, -2.0, 3.0 ), 1e-12 );
}

static void test_euler( void )
{
	for (double pitch = -80.0; pitch <= 80.0; pitch += 20.0)
	{
		for (double yaw = -60.0; yaw <= 60.0; yaw += 20.0)
		{
			for (double roll = -170.0; roll <= 170.0; roll += 20.0)
			{
				MATRIX3 m = GetRotationMatrixYZX( _V( roll, pitch, yaw ) * RAD );
				VECTOR3 a = GetYZX_PYRAnglesFromMatrix( m );
				CHECK_NEAR( a.data[PITCH] * DEG, pitch, 1e-6 );
				CHECK_NEAR( a.data[YAW] * DEG, yaw, 1e-6 );
				CHECK_NEAR( a.data[ROLL] * DEG, roll, 1e-6 );
			}
		}
	}
}

static void test_axis_angle( void )
{
	for (int i = 0; i < 200; i++)
	{
		VECTOR3 axis = randvec( -1.0, 1.0 );
		axis = axis / length( axis );
		double angle = frand( 0.05, 3.0 );
		MATRIX3 m = RMSMath::MatrixFromAxisAngle( axis, angle );

		// the matrix is a rotation, and it rotates the vectors in the right-handed direction
		VECTOR3 x = _V( 1.0, 0.0, 0.0 );
		CHECK_NEAR( length( mul( m, x ) ), 1.0, 1e-12 );
		CHECK_NEAR( dotp( mul( m, axis ), axis ), 1.0, 1e-12 );

		VECTOR3 axis2;
		double angle2;
		RMSMath::AxisAngleFromMatrix( m, axis2, angle2 );
		CHECK_NEAR( angle2, angle, 1e-9 );
		CHECK_VEC( axis2, axis, 1e-7 );
	}
	// 90 degrees about Z takes X to Y
	VECTOR3 r = mul( RMSMath::MatrixFromAxisAngle( _V( 0.0, 0.0, 1.0 ), PI / 2.0 ), _V( 1.0, 0.0, 0.0 ) );
	CHECK_VEC( r, _V( 0.0, 1.0, 0.0 ), 1e-12 );
}

// the error to the target, applied to the current state, gives the target
static void test_por_error( void )
{
	for (int i = 0; i < 200; i++)
	{
		MATRIX3 curM = randrot();
		VECTOR3 cur = randvec( -1500.0, 1500.0 );
		VECTOR3 porOffset = (i & 1) ? randvec( -3.0, 3.0 ) : _V( 0.0, 0.0, 0.0 );

		double tgtpos[3] = {frand( -1500.0, 1500.0 ), frand( -1500.0, 1500.0 ), frand( -1500.0, 1500.0 )};
		double tgtatt[3] = {frand( 0.0, 359.0 ), frand( 0.0, 80.0 ), frand( 0.0, 359.0 )};// pitch, yaw, roll

		VECTOR3 dB, axis;
		double angle;
		RMSMath::PORError( cur, curM, porOffset, tgtpos, tgtatt, dB, axis, angle );

		// attitude: the rotation of the error applied to the current attitude is the target attitude
		MATRIX3 tgtM = GetRotationMatrixYZX( _V( tgtatt[2], tgtatt[0], tgtatt[1] ) * RAD );
		MATRIX3 result = mul( RMSMath::MatrixFromAxisAngle( axis, angle ), curM );
		for (int k = 0; k < 3; k++)
		{
			VECTOR3 e = _V( (k == 0), (k == 1), (k == 2) );
			CHECK_VEC( mul( result, e ), mul( tgtM, e ), 1e-7 );
		}

		// position: moving the POR by the error puts it on the target
		VECTOR3 por = cur + (RMSMath::BodyToBACS( porOffset ) / RMSMath::IN2M_);
		VECTOR3 moved = por + (RMSMath::BodyToBACS( dB ) / RMSMath::IN2M_);
		CHECK_NEAR( moved.x, tgtpos[0], 1e-7 );
		CHECK_NEAR( moved.y, tgtpos[1], 1e-7 );
		CHECK_NEAR( moved.z, tgtpos[2], 1e-7 );
	}
}

// the rotation about the POR keeps the POR in place and rotates the EE
static void test_rotate_about_por( void )
{
	const double rollout = 19.48;
	const VECTOR3 id[3] = {_V( 1.0, 0.0, 0.0 ), _V( 0.0, 1.0, 0.0 ), _V( 0.0, 0.0, 1.0 )};
	for (int i = 0; i < 100; i++)
	{
		VECTOR3 dir = randvec( -1.0, 1.0 );
		dir = dir / length( dir );
		VECTOR3 rot = randvec( -1.0, 1.0 );
		rot = rot / length( rot );
		VECTOR3 pos = randvec( -8.0, 8.0 );
		VECTOR3 off = randvec( -3.0, 3.0 );
		VECTOR3 angles = randvec( -0.05, 0.05 );

		// POR in the IK frame, before and after
		VECTOR3 por0 = pos + RotateVectorX( off, rollout );

		VECTOR3 newPos = pos;
		VECTOR3 newDir, newRot;
		RMSMath::RotateAboutPOR( angles, id, true, off, rollout, dir, rot, newPos, newDir, newRot );

		VECTOR3 off2;
		RotateVector( off, angles, off2 );
		VECTOR3 por1 = newPos + RotateVectorX( off2, rollout );
		CHECK_VEC( por0, por1, 1e-9 );

		// the rotation does not change the lengths
		CHECK_NEAR( length( newDir ), 1.0, 1e-9 );
		CHECK_NEAR( length( newRot ), 1.0, 1e-9 );
		CHECK_NEAR( dotp( newDir, newRot ), dotp( dir, rot ), 1e-9 );

		// without POR the tip stays
		VECTOR3 tip = pos;
		RMSMath::RotateAboutPOR( angles, id, false, off, rollout, dir, rot, tip, newDir, newRot );
		CHECK_VEC( tip, pos, 1e-12 );
	}
}

// axes of FLY-PL (FPTS, FPRS): the frame of the camera reference attitude (items 21 to 23)
static void test_fly_axes( void )
{
	// attitude 0, 0, 0: the control axes are the IK axes
	const double zero[3] = { 0.0, 0.0, 0.0 };
	VECTOR3 ax[3];
	RMSMath::FlyAxes( zero, ax );
	CHECK_VEC( ax[0], _V( 1.0, 0.0, 0.0 ), 1e-12 );
	CHECK_VEC( ax[1], _V( 0.0, 1.0, 0.0 ), 1e-12 );
	CHECK_VEC( ax[2], _V( 0.0, 0.0, 1.0 ), 1e-12 );

	// any attitude: a right-handed orthonormal frame, the same as the target attitude of the POR error
	const double att[4][3] = { { 30.0, 0.0, 0.0 }, { 0.0, 45.0, 0.0 }, { 0.0, 0.0, 60.0 }, { 20.0, 300.0, 100.0 } };
	for (int k = 0; k < 4; k++)
	{
		RMSMath::FlyAxes( att[k], ax );
		for (int i = 0; i < 3; i++) CHECK_NEAR( length( ax[i] ), 1.0, 1e-9 );
		CHECK_NEAR( dotp( ax[0], ax[1] ), 0.0, 1e-9 );
		CHECK_NEAR( dotp( ax[0], ax[2] ), 0.0, 1e-9 );
		CHECK_NEAR( dotp( ax[1], ax[2] ), 0.0, 1e-9 );
		CHECK_NEAR( dotp( crossp( ax[0], ax[1] ), ax[2] ), 1.0, 1e-9 );
	}
}

// pointing frame and attitude of the UNIV PTG tracking
static void test_pointing( void )
{
	// the frame of the nadir with the LVLH reference is the LVLH frame itself (identity here)
	MATRIX3 f = ptg::PointingFrame( _V( 0.0, 0.0, 1.0 ), _V( 0.0, 1.0, 0.0 ) );
	CHECK_VEC( _V( f.m11, f.m21, f.m31 ), _V( 1.0, 0.0, 0.0 ), 1e-12 );
	CHECK_VEC( _V( f.m12, f.m22, f.m32 ), _V( 0.0, 1.0, 0.0 ), 1e-12 );
	CHECK_VEC( _V( f.m13, f.m23, f.m33 ), _V( 0.0, 0.0, 1.0 ), 1e-12 );

	for (int i = 0; i < 200; i++)
	{
		VECTOR3 u = randvec( -1.0, 1.0 );
		VECTOR3 yref = randvec( -1.0, 1.0 );
		if (i == 0) yref = u * 3.0;// reference along the direction
		MATRIX3 m = ptg::PointingFrame( u, yref );
		VECTOR3 x = _V( m.m11, m.m21, m.m31 );
		VECTOR3 y = _V( m.m12, m.m22, m.m32 );
		VECTOR3 z = _V( m.m13, m.m23, m.m33 );
		CHECK_NEAR( length( x ), 1.0, 1e-9 );
		CHECK_NEAR( length( y ), 1.0, 1e-9 );
		CHECK_NEAR( length( z ), 1.0, 1e-9 );
		CHECK_NEAR( dotp( x, y ), 0.0, 1e-9 );
		CHECK_NEAR( dotp( y, z ), 0.0, 1e-9 );
		CHECK_VEC( crossp( x, y ), z, 1e-9 );// right-handed
		CHECK_VEC( z, u / length( u ), 1e-9 );
		if (i != 0) CHECK( dotp( y, yref ) > -1e-9 );// nearest to the reference
	}

	// the body vector (from pitch and yaw) points at the target, whatever the roll about it (OM)
	for (int i = 0; i < 200; i++)
	{
		const double P = frand( 0.0, 359.0 );
		const double Y = frand( 0.0, 80.0 );
		const double OM = (i % 5 == 0) ? -1.0 : frand( 0.0, 359.0 );
		VECTOR3 u = randvec( -1.0, 1.0 );
		VECTOR3 yref = randvec( -1.0, 1.0 );
		MATRIX3 A = ptg::PointingAttitude( u, yref, ConvertPYOMToLVLH( P * RAD, Y * RAD, OM * RAD ) );
		// body vector in the body axes: first column of RotY( P ) * RotZ( Y )
		MATRIX3 RP, RY;
		GetRotMatrixY( P * RAD, RP );
		GetRotMatrixZ( Y * RAD, RY );
		MATRIX3 T = mul( RP, RY );
		VECTOR3 b = _V( T.m11, T.m21, T.m31 );
		CHECK_VEC( mul( A, b ), u / length( u ), 1e-7 );
		// a rotation matrix
		VECTOR3 c0 = _V( A.m11, A.m21, A.m31 );
		VECTOR3 c1 = _V( A.m12, A.m22, A.m32 );
		CHECK_NEAR( length( c0 ), 1.0, 1e-7 );
		CHECK_NEAR( dotp( c0, c1 ), 0.0, 1e-7 );
	}
}

static void test_celestial( void )
{
	CHECK_VEC( ptg::DirectionFromRADec( 0.0, 0.0 ), _V( 1.0, 0.0, 0.0 ), 1e-12 );
	CHECK_VEC( ptg::DirectionFromRADec( 90.0, 0.0 ), _V( 0.0, 1.0, 0.0 ), 1e-12 );
	CHECK_VEC( ptg::DirectionFromRADec( 123.0, 90.0 ), _V( 0.0, 0.0, 1.0 ), 1e-12 );
	for (int i = 0; i < 50; i++) CHECK_NEAR( length( ptg::DirectionFromRADec( frand( 0.0, 360.0 ), frand( -90.0, 90.0 ) ) ), 1.0, 1e-12 );

	// without precession and obliquity the DAP frame is the celestial frame (the two swaps of Y and Z cancel)
	const MATRIX3 I = _M( 1, 0, 0, 0, 1, 0, 0, 0, 1 );
	CHECK_VEC( ptg::CelestialToDAPFrame( _V( 0.3, 0.5, 0.8 ), I, I ), _V( 0.3, 0.5, 0.8 ), 1e-12 );
	CHECK_VEC( ptg::GlobalToDAPFrame( _V( 0.3, 0.5, 0.8 ), I ), _V( 0.3, 0.8, 0.5 ), 1e-12 );

	// the celestial pole is at the obliquity from the pole of the ecliptic (the Y axis of the Orbiter global frame, the Z axis here)
	const double eps = 23.4392911 * RAD;
	const MATRIX3 R = _M( 1, 0, 0, 0, cos( eps ), -sin( eps ), 0, sin( eps ), cos( eps ) );
	VECTOR3 pole = ptg::CelestialToDAPFrame( _V( 0.0, 0.0, 1.0 ), I, R );
	CHECK_NEAR( length( pole ), 1.0, 1e-12 );
	CHECK_NEAR( acos( pole.z ), eps, 1e-9 );

	// precession keeps the length of the vectors
	for (int i = 0; i < 50; i++)
	{
		VECTOR3 u = ptg::DirectionFromRADec( frand( 0.0, 360.0 ), frand( -90.0, 90.0 ) );
		CHECK_NEAR( length( ptg::CelestialToDAPFrame( u, M_J2000_to_M50, R ) ), 1.0, 1e-9 );
		CHECK_NEAR( length( ptg::GlobalToDAPFrame( u, M_J2000_to_M50 ) ), 1.0, 1e-9 );
	}
}

// axes, hats and lines of the configuration files of the game controllers
static void test_controller_axes( void )
{
	// full deflection, center, no dead zone
	CHECK_NEAR( ctrlmath::ShapeAxis( 1000.0, 0.0, false, 0.0, 0.0 ), 1.0, 1e-12 );
	CHECK_NEAR( ctrlmath::ShapeAxis( -1000.0, 0.0, false, 0.0, 0.0 ), -1.0, 1e-12 );
	CHECK_NEAR( ctrlmath::ShapeAxis( 0.0, 0.0, false, 0.05, 0.0 ), 0.0, 1e-12 );
	CHECK_NEAR( ctrlmath::ShapeAxis( 300.0, 0.0, false, 0.0, 0.0 ), 0.3, 1e-12 );
	// reverse
	CHECK_NEAR( ctrlmath::ShapeAxis( 300.0, 0.0, true, 0.0, 0.0 ), -0.3, 1e-12 );
	// dead zone: nothing inside, the rest of the range is rescaled to the full range
	CHECK_NEAR( ctrlmath::ShapeAxis( 40.0, 0.0, false, 0.05, 0.0 ), 0.0, 1e-12 );
	CHECK_NEAR( ctrlmath::ShapeAxis( -40.0, 0.0, false, 0.05, 0.0 ), 0.0, 1e-12 );
	CHECK_NEAR( ctrlmath::ShapeAxis( 1000.0, 0.0, false, 0.2, 0.0 ), 1.0, 1e-12 );
	CHECK_NEAR( ctrlmath::ShapeAxis( 600.0, 0.0, false, 0.2, 0.0 ), 0.5, 1e-12 );
	CHECK_NEAR( ctrlmath::ShapeAxis( -600.0, 0.0, false, 0.2, 0.0 ), -0.5, 1e-12 );
	// exponential curve: cubic at 1, the ends do not change
	CHECK_NEAR( ctrlmath::ShapeAxis( 500.0, 0.0, false, 0.0, 1.0 ), 0.125, 1e-12 );
	CHECK_NEAR( ctrlmath::ShapeAxis( 1000.0, 0.0, false, 0.0, 1.0 ), 1.0, 1e-12 );
	CHECK_NEAR( ctrlmath::ShapeAxis( 500.0, 0.0, false, 0.0, 0.5 ), 0.5 * (0.5 + 0.125), 1e-12 );
	// center of a throttle stick that does not return to zero
	CHECK_NEAR( ctrlmath::ShapeAxis( 500.0, 0.5, false, 0.0, 0.0 ), 0.0, 1e-12 );
	CHECK_NEAR( ctrlmath::ShapeAxis( 1000.0, 0.5, false, 0.0, 0.0 ), 0.5, 1e-12 );
	CHECK_NEAR( ctrlmath::ShapeAxis( -1000.0, 0.5, false, 0.0, 0.0 ), -1.0, 1e-12 );// the result stays in the range
	// monotonic and odd for any setting
	for (int i = 0; i < 100; i++)
	{
		const double dz = frand( 0.0, 0.5 );
		const double ex = frand( 0.0, 1.0 );
		const double a = frand( 0.0, 1000.0 );
		const double b = frand( a, 1000.0 );
		CHECK( ctrlmath::ShapeAxis( b, 0.0, false, dz, ex ) >= ctrlmath::ShapeAxis( a, 0.0, false, dz, ex ) );
		CHECK_NEAR( ctrlmath::ShapeAxis( -a, 0.0, false, dz, ex ), -ctrlmath::ShapeAxis( a, 0.0, false, dz, ex ), 1e-12 );
	}

	// levers and pedals that use the whole range of the axis
	CHECK_NEAR( ctrlmath::UnipolarFromAxis( -1.0 ), 0.0, 1e-12 );
	CHECK_NEAR( ctrlmath::UnipolarFromAxis( 0.0 ), 0.5, 1e-12 );
	CHECK_NEAR( ctrlmath::UnipolarFromAxis( 1.0 ), 1.0, 1e-12 );
	CHECK_NEAR( ctrlmath::UnipolarFromAxis( 3.0 ), 1.0, 1e-12 );
	CHECK_NEAR( ctrlmath::UnipolarFromAxis( -3.0 ), 0.0, 1e-12 );
}

static void test_controller_analog_rhc(void)
{
    bool analog = false;
    CHECK_NEAR(ctrlmath::AdvanceRhcPosition(0.0, 0.7, 0.0, 0.01, analog), 0.7, 1e-12);
    CHECK(analog);
    CHECK_NEAR(ctrlmath::AdvanceRhcPosition(0.7, -0.3, 0.0, 0.01, analog), -0.3, 1e-12);
    CHECK_NEAR(ctrlmath::AdvanceRhcPosition(-0.3, 0.0, 0.0, 0.01, analog), 0.0, 1e-12);
    CHECK(!analog);
    CHECK_NEAR(ctrlmath::AdvanceRhcPosition(0.0, 0.0, 1.0, 0.1, analog), 0.1, 1e-12);
    CHECK_NEAR(ctrlmath::AdvanceRhcPosition(0.5, 0.0, 0.0, 0.1, analog), 0.4, 1e-12);
}

static void test_checklist_dps_command(void)
{
    using namespace dps::checklistcommand;
    Target load, rms, ops, exec;
    CHECK(Parse("DPS:GNC:104:ITEM 22 EXEC", load));
    CHECK(load.keys == std::string({SSV_KEY_ITEM, SSV_KEY_2, SSV_KEY_2, SSV_KEY_EXEC}));
    CHECK(load.display == BaseDisplay);
    CHECK(Parse("DPS:SM:201:94:ITEM 5 EXEC", rms));
    CHECK(rms.display == 94);
    CHECK(Parse("DPS:GNC:104:OPS 105 PRO", ops));
    CHECK(ops.display == AnyDisplay);
    CHECK(Parse("DPS:GNC:104:EXEC", exec));
    CHECK(!Parse("DPS:GNC:104:ITEM 22 PRO", exec));
    CHECK(!Parse("DPS:GNC:104xyz:EXEC", exec));
    CHECK(!Parse("DPS:GNC:104:ITEM XXX EXEC", exec));
    CHECK(NextKey(load, {}, false) == SSV_KEY_ITEM);
    CHECK(NextKey(load, std::string({SSV_KEY_ITEM, SSV_KEY_2}), false) == SSV_KEY_2);
    CHECK(NextKey(load, std::string({SSV_KEY_ITEM, SSV_KEY_2, SSV_KEY_2}), false) == SSV_KEY_EXEC);
    CHECK(NextKey(load, std::string({SSV_KEY_ITEM, SSV_KEY_1}), false) == SSV_KEY_CLEAR);
    CHECK(NextKey(load, "previous complete line", true) == SSV_KEY_ITEM);
    Journal journal;
    journal.Record(dps::GNC, 104, BaseDisplay, load.keys);
    CHECK(journal.AcceptedSince(load, 0));
    const auto baseline = journal.Serial();
    CHECK(!journal.AcceptedSince(load, baseline));
    journal.Record(dps::GNC, 104, 20, load.keys);
    journal.Record(dps::GNC, 105, BaseDisplay, load.keys);
    journal.Record(dps::SM, 104, BaseDisplay, load.keys);
    CHECK(!journal.AcceptedSince(load, baseline));
    journal.Record(dps::GNC, 104, BaseDisplay, load.keys);
    journal.Record(dps::GNC, 104, BaseDisplay, exec.keys);
    CHECK(journal.AcceptedSince(load, baseline)); // later receipt doesn't erase it
    CHECK(journal.AcceptedSince(exec, baseline));
    journal.Record(dps::SM, 201, 93, rms.keys);
    CHECK(!journal.AcceptedSince(rms, baseline));
    journal.Record(dps::SM, 201, 94, rms.keys);
    CHECK(journal.AcceptedSince(rms, baseline));
}

static void test_controller_pov( void )
{
	double h, v;
	CHECK( !ctrlmath::PovToDirection( 0xFFFF, h, v ) );
	CHECK( !ctrlmath::PovToDirection( 0xFFFFFFFF, h, v ) );
	CHECK( (h == 0.0) && (v == 0.0) );
	CHECK( ctrlmath::PovToDirection( 0, h, v ) );// up
	CHECK_NEAR( h, 0.0, 1e-9 );
	CHECK_NEAR( v, -1.0, 1e-9 );
	CHECK( ctrlmath::PovToDirection( 9000, h, v ) );// right
	CHECK_NEAR( h, 1.0, 1e-9 );
	CHECK_NEAR( v, 0.0, 1e-9 );
	CHECK( ctrlmath::PovToDirection( 18000, h, v ) );// down
	CHECK_NEAR( h, 0.0, 1e-9 );
	CHECK_NEAR( v, 1.0, 1e-9 );
	CHECK( ctrlmath::PovToDirection( 27000, h, v ) );// left
	CHECK_NEAR( h, -1.0, 1e-9 );
	CHECK_NEAR( v, 0.0, 1e-9 );
	CHECK( ctrlmath::PovToDirection( 4500, h, v ) );// up and right, both at full value
	CHECK_NEAR( h, 1.0, 1e-9 );
	CHECK_NEAR( v, -1.0, 1e-9 );
	CHECK( ctrlmath::PovToDirection( 22500, h, v ) );// down and left
	CHECK_NEAR( h, -1.0, 1e-9 );
	CHECK_NEAR( v, 1.0, 1e-9 );
}

static void test_controller_config( void )
{
	std::vector<std::string> c = ctrlmath::SplitColumns( "RHC_PITCH\tAxis Y\ttrue\t0.05\t0.3\t0" );
	CHECK( c.size() == 6 );
	CHECK( (c.size() == 6) && (c[0] == "RHC_PITCH") && (c[1] == "Axis Y") && (c[2] == "true") && (c[5] == "0") );
	// commas, spaces around the columns and CRLF are accepted
	c = ctrlmath::SplitColumns( "THC_X , Axis Y , false\r" );
	CHECK( c.size() == 3 );
	CHECK( (c.size() == 3) && (c[0] == "THC_X") && (c[1] == "Axis Y") && (c[2] == "false") );
	// comments and empty lines
	CHECK( ctrlmath::SplitColumns( "# comment only" ).empty() );
	CHECK( ctrlmath::SplitColumns( "   \t  " ).empty() );
	CHECK( ctrlmath::SplitColumns( "" ).empty() );
	c = ctrlmath::SplitColumns( "RMS_CAPTURE\tButton 0\tfalse # trigger" );
	CHECK( c.size() == 3 );
	CHECK( (c.size() == 3) && (c[2] == "false") );
	// a panel button keeps the name of the component (with spaces) in the first column
	c = ctrlmath::SplitColumns( "PANEL A8A1/AUTO SEQ:TOGGLE\tButton 4" );
	CHECK( c.size() == 2 );
	CHECK( (c.size() == 2) && (c[0] == "PANEL A8A1/AUTO SEQ:TOGGLE") && (c[1] == "Button 4") );
	CHECK( ctrlmath::Trim( "  a b \r\n" ) == "a b" );
	CHECK( ctrlmath::Trim( " \t " ).empty() );
}

static void test_load_scale( void )
{
	// loaded rate limits (PDRS Overview Workbook, Appendix B): a tenth of the unloaded rates up to 32000 lb (14515 kg), a twentieth above
	CHECK_NEAR( RMSMath::LoadScale( 500.0, true, false ), 0.1, 1e-12 );
	CHECK_NEAR( RMSMath::LoadScale( 9724.0, true, false ), 0.1, 1e-12 );
	CHECK_NEAR( RMSMath::LoadScale( 14500.0, true, false ), 0.1, 1e-12 );
	CHECK_NEAR( RMSMath::LoadScale( 14600.0, true, false ), 0.05, 1e-12 );
	CHECK_NEAR( RMSMath::LoadScale( 29500.0, true, false ), 0.05, 1e-12 );
	// the limits are not used if the option is off, only with the LOADED RATE override
	CHECK_NEAR( RMSMath::LoadScale( 29500.0, false, false ), 1.0, 1e-12 );
	CHECK_NEAR( RMSMath::LoadScale( 9724.0, false, true ), 0.1, 1e-12 );
	CHECK_NEAR( RMSMath::LoadScale( 29500.0, false, true ), 0.05, 1e-12 );
	CHECK_NEAR( RMSMath::LoadScale( 9724.0, true, true ), 0.1, 1e-12 );
	for (double m = 0.0; m < 40000.0; m += 1000.0)
	{
		CHECK( RMSMath::LoadScale( m, true, false ) >= RMSMath::LoadScale( m + 1000.0, true, false ) );
	}
}

static void test_safing_and_brakes( void )
{
	// who the hand controllers operate: the RMS in its station, the RCS elsewhere, Ctrl+A inverts it
	CHECK( RMSMath::ControlsRMS( true, true, false ) );
	CHECK( !RMSMath::ControlsRMS( true, false, false ) );
	CHECK( !RMSMath::ControlsRMS( true, true, true ) );
	CHECK( RMSMath::ControlsRMS( true, false, true ) );
	CHECK( !RMSMath::ControlsRMS( false, true, false ) );// no RMS
	CHECK( !RMSMath::ControlsRMS( false, false, true ) );
	CHECK( !RMSMath::ControlsRMS( false, true, true ) );

	// SAFE brings the arm to rest, and it is maintained with the switch back in AUTO
	bool st = false;
	st = RMSMath::SafingLatch( st, false, false, false );
	CHECK( !st );
	st = RMSMath::SafingLatch( st, true, false, false );// SAFE
	CHECK( st );
	st = RMSMath::SafingLatch( st, false, false, false );// back in AUTO
	CHECK( st );
	st = RMSMath::SafingLatch( st, false, true, false );// CANCEL (momentary)
	CHECK( !st );
	st = RMSMath::SafingLatch( st, false, false, false );// the switch returns to AUTO
	CHECK( !st );
	// CANCEL has no effect while the switch is in SAFE (the condition is still there)
	st = RMSMath::SafingLatch( false, true, true, false );
	CHECK( st );
	// SAFING CAN of the PDRS OVERRIDE display: cancels, and masks the SAFE switch
	st = RMSMath::SafingLatch( true, false, false, true );
	CHECK( !st );
	st = RMSMath::SafingLatch( true, true, false, true );
	CHECK( !st );
	st = RMSMath::SafingLatch( false, true, false, true );
	CHECK( !st );
	// brakes
	CHECK( RMSMath::BrakesApplied( true, true ) );
	CHECK( !RMSMath::BrakesApplied( false, true ) );
	CHECK( RMSMath::BrakesApplied( false, false ) );// no power: the brakes clamp the joints
	CHECK( RMSMath::BrakesApplied( true, false ) );
}

// shutdown, cooldown and restart of the APUs
static void test_apu_model( void )
{
	using namespace apumodel;

	// the limits of the documents
	CHECK_NEAR( UNDERSPEED_PCT, 80.0, 1e-12 );
	CHECK_NEAR( OVERSPEED_PCT, 129.0, 1e-12 );
	CHECK_NEAR( STARTUP_DELAY, 10.5, 1e-12 );
	CHECK_NEAR( LIMIT_INJECTOR_F, 400.0, 1e-12 );
	CHECK_NEAR( LIMIT_PUMP_F, 210.0, 1e-12 );
	CHECK_NEAR( LIMIT_VALVE_F, 200.0, 1e-12 );
	CHECK_NEAR( TargetSpeed( false ), 103.0, 1e-12 );
	CHECK_NEAR( TargetSpeed( true ), 113.0, 1e-12 );

	// underspeed: only after the start delay; overspeed: no delay and strictly above the limit
	CHECK( !UnderspeedTrip( 50.0, 10.4 ) );
	CHECK( UnderspeedTrip( 79.9, 10.5 ) );
	CHECK( !UnderspeedTrip( 80.0, 100.0 ) );
	CHECK( !UnderspeedTrip( 103.0, 100.0 ) );
	CHECK( UnderspeedTrip( 0.0, 1000.0 ) );
	CHECK( OverspeedTrip( 129.1 ) );
	CHECK( !OverspeedTrip( 129.0 ) );
	CHECK( !OverspeedTrip( 113.0 ) );
	// the start ramp (15 %/s) reaches 80 % before the delay ends, so a normal start does not trip
	CHECK( !UnderspeedTrip( 15.0 * STARTUP_DELAY, STARTUP_DELAY ) );

	// lag
	CHECK_NEAR( Relax( 100.0, 500.0, 0.0, 1.0 ), 500.0, 1e-12 );
	CHECK_NEAR( Relax( 100.0, 500.0, 10.0, 0.0 ), 100.0, 1e-9 );
	CHECK_NEAR( Relax( 100.0, 500.0, 10.0, 1e6 ), 500.0, 1e-9 );
	CHECK_NEAR( Relax( 100.0, 500.0, 10.0, 10.0 ), 500.0 - (400.0 * exp( -1.0 )), 1e-9 );

	// a cold APU is safe to start, a running one too
	CHECK( SafeToStart( ColdThermal() ) );
	CHECK( SafeToStart( RunningThermal() ) );
	CHECK_NEAR( DetonationProbability( ColdThermal() ), 0.0, 1e-12 );

	// cooldown after a run: the injector is above the limit right after the shutdown (soakback) and gets to the limit after about 180 minutes
	Thermal t = RunningThermal();
	double tpeak = 0.0;
	bool unsafe10 = false;
	bool safe170 = true;
	bool safe190 = false;
	double inj120 = 0.0;
	for (int s = 1; s <= 200 * 60; s++)
	{
		ThermalStep( t, false, false, 1.0 );
		tpeak = (std::max)( tpeak, t.injector );
		if (s == (10 * 60)) unsafe10 = !SafeToStart( t );
		if (s == (120 * 60)) inj120 = t.injector;
		if (s == (170 * 60)) safe170 = SafeToStart( t );
		if (s == (190 * 60)) safe190 = SafeToStart( t );
		// the fuel pump and the valve module have passive cooling: they are inside the limits during the whole cooldown
		CHECK( t.pump <= LIMIT_PUMP_F );
		CHECK( t.valve <= LIMIT_VALVE_F );
	}
	CHECK( unsafe10 );
	CHECK( inj120 > LIMIT_INJECTOR_F );
	CHECK( !safe170 );
	CHECK( safe190 );
	CHECK( tpeak > 700.0 );
	CHECK( tpeak <= PEAK_INJECTOR_F + 1.0 );

	// a destroyed gas generator has no soakback: the temperatures only fall to the ambient
	{
		Thermal d = RunningThermal();
		d.destroyed = true;
		double prev = d.injector;
		for (int s = 0; s < 3600; s++)
		{
			ThermalStep( d, false, false, 1.0 );
			CHECK( d.injector <= prev + 1e-9 );
			prev = d.injector;
		}
		CHECK( d.injector < RUN_INJECTOR_F - 100.0 );
		CHECK( d.soak == 0.0 );
	}

	// water cooling of the injector: a hot injector gets below the limit in 3.5 minutes at most, and heats up again when the water stops
	for (int minutes = 1; minutes <= 150; minutes += 7)
	{
		Thermal h = RunningThermal();
		for (int s = 0; s < minutes * 60; s++) ThermalStep( h, false, false, 1.0 );
		const double before = h.injector;
		double time = 0.0;
		for (int s = 0; (s < 600) && (h.injector > LIMIT_INJECTOR_F); s++)
		{
			ThermalStep( h, false, true, 1.0 );
			time += 1.0;
		}
		if (before > LIMIT_INJECTOR_F)
		{
			CHECK( h.injector <= LIMIT_INJECTOR_F );
			CHECK( time <= COOLING_CYCLE );
		}
		// 3.5 minutes of cooling (the cycle of the checklist) is enough to restart
		for (int s = 0; s < (int)COOLING_CYCLE; s++) ThermalStep( h, false, true, 1.0 );
		CHECK( SafeToStart( h ) );
		// the cooling stops: the injector heats up quickly (more than 1 s before the start is risky)
		const double cooled = h.injector;
		for (int s = 0; s < 120; s++) ThermalStep( h, false, false, 1.0 );
		CHECK( h.injector >= cooled );
		if (minutes < 120) CHECK( h.injector > LIMIT_INJECTOR_F );
	}

	// running keeps the temperatures at the operating values
	Thermal r = ColdThermal();
	for (int s = 0; s < 3600; s++) ThermalStep( r, true, false, 1.0 );
	CHECK_NEAR( r.injector, RUN_INJECTOR_F, 1.0 );
	CHECK_NEAR( r.pump, RUN_PUMP_F, 1.0 );
	CHECK_NEAR( r.valve, RUN_VALVE_F, 1.0 );
	CHECK_NEAR( r.soak, 1.0, 1e-12 );

	// detonation: nothing inside the limits, growing above them, certain at the end of the scale
	Thermal d = ColdThermal();
	d.injector = 400.0;
	CHECK_NEAR( DetonationProbability( d ), 0.0, 1e-12 );
	d.injector = 450.0;
	CHECK_NEAR( DetonationProbability( d ), 1.0 - exp( -50.0 / 150.0 ), 1e-12 );// 28%
	d.injector = 600.0;
	CHECK_NEAR( DetonationProbability( d ), 1.0 - exp( -200.0 / 150.0 ), 1e-12 );// 74%
	d.injector = 5000.0;
	CHECK_NEAR( DetonationProbability( d ), DETONATION_MAX, 1e-12 );
	d = ColdThermal();
	d.pump = 240.0;
	CHECK_NEAR( DetonationProbability( d ), 1.0 - exp( -30.0 / 45.0 ), 1e-12 );
	d = ColdThermal();
	d.valve = 230.0;
	CHECK_NEAR( DetonationProbability( d ), 1.0 - exp( -30.0 / 45.0 ), 1e-12 );

	// leak of a destroyed APU: the scatter of the failure and the variation are limited around the rate of a working APU
	CHECK_NEAR( LeakFactor( 0.0 ), 1.0, 1e-12 );
	CHECK_NEAR( LeakFactor( -100.0 ), 0.5, 1e-12 );
	CHECK_NEAR( LeakFactor( 100.0 ), 1.8, 1e-12 );
	CHECK_NEAR( LeakFactor( 1.0 ), 1.3, 1e-12 );
	CHECK_NEAR( LeakRate( 1.0, 0.0 ), LEAK_RATE, 1e-12 );
	CHECK( (HYD_LOSS_EXPLOSION > HYD_LOSS_FIRE) && (HYD_LOSS_FIRE > 0.0) && (HYD_LOSS_EXPLOSION < 1.0) );

	// fire of a leak: needs air (not on orbit), starts at random, the random fire of the option follows the rate
	CHECK( !AirForFire( 0.0 ) );
	CHECK( !AirForFire( FIRE_MIN_PRESSURE - 1.0 ) );
	CHECK( AirForFire( 101325.0 ) );
	CHECK_NEAR( IgnitionProbability( 1.0, 0.0 ), 0.0, 1e-15 );
	CHECK_NEAR( IgnitionProbability( 1.0, 101325.0 ), 1.0 - std::exp( -IGNITION_RATE ), 1e-12 );
	CHECK_NEAR( IgnitionProbability( 0.0, 101325.0 ), 0.0, 1e-15 );
	CHECK_NEAR( RandomFireProbability( 3600.0, 0.0, 101325.0 ), 0.0, 1e-15 );
	CHECK_NEAR( RandomFireProbability( 3600.0, 1.0, 0.0 ), 0.0, 1e-15 );
	CHECK_NEAR( RandomFireProbability( 3600.0, 1.0, 101325.0 ), 1.0 - std::exp( -1.0 ), 1e-12 );
	CHECK( (EXPLOSION_IGNITES > 0.0) && (EXPLOSION_IGNITES < 1.0) && (BOOM_TIME > 0.0) && (DEBRIS_TIME > BOOM_TIME) );
	CHECK( LeakRate( 1.0, 100.0 ) <= (LEAK_RATE * 1.3 + 1e-12) );
	CHECK( LeakRate( 1.0, -100.0 ) >= (LEAK_RATE * 0.7 - 1e-12) );
	CHECK( (LEAK_RATE * FIRE_SPREAD_TIME) < 350.0 );// the fire check comes while there is still fuel
	CHECK_NEAR( COLLATERAL_EXPLOSION, 0.5, 1e-12 );
	CHECK_NEAR( COLLATERAL_FIRE, 0.15, 1e-12 );

	// the fire burns what is in the compartment: how long it lasts follows the fuel and the air, a leak keeps it, the ground fire crew puts it out
	{
		auto lasts = []( BayFire f, double pressure, double leakLb, bool onGround, FireResult& last )
		{
			int sec = 0;
			for (; sec < 100000; sec++)
			{
				last = FireStep( f, 1.0, pressure, leakLb, onGround );
				if (last != FIRE_ON) break;
			}
			return sec + 1;// seconds
		};
		FireResult res;
		BayFire f;
		CHECK_NEAR( lasts( f, SEA_LEVEL_PRESSURE, 0.0, false, res ), BAY_COMBUSTIBLES_LB / BURN_RATE_COMBUSTIBLES, 1.0 );// the oil and the insulation: 50 s
		CHECK( res == FIRE_OUT_FUEL );
		f.fuel += HYD_FLUID_FIRE_LB;// the hydraulic fluid of a broken system burns too: three times longer
		CHECK_NEAR( lasts( f, SEA_LEVEL_PRESSURE, 0.0, false, res ), (BAY_COMBUSTIBLES_LB + HYD_FLUID_FIRE_LB) / BURN_RATE_COMBUSTIBLES, 1.0 );
		BayFire g;
		g.fuel = 0.0;
		g.spill = 1.0;// the hydrazine left in the lines burns fast
		CHECK( lasts( g, SEA_LEVEL_PRESSURE, 0.0, false, res ) <= 1 + static_cast<int>(1.0 / BURN_RATE_HYDRAZINE) );
		// the burning is slower in thinner air (the share of the sea level pressure), and goes out when there is none
		BayFire h;
		const double half = lasts( h, SEA_LEVEL_PRESSURE / 2.0, 0.0, false, res );
		CHECK_NEAR( half, 2.0 * BAY_COMBUSTIBLES_LB / BURN_RATE_COMBUSTIBLES, 2.0 );
		CHECK( res == FIRE_OUT_FUEL );
		BayFire air;
		CHECK( lasts( air, FIRE_MIN_PRESSURE - 1.0, 0.0, false, res ) == 1 );
		CHECK( res == FIRE_OUT_AIR );
		// a leak that goes on keeps the fire after the oil is gone; the spill stays small while the leak is under the rate of the burning
		BayFire leak;
		for (int sec = 0; sec < 400; sec++) CHECK( FireStep( leak, 1.0, SEA_LEVEL_PRESSURE, LEAK_RATE, false ) == FIRE_ON );
		CHECK( leak.spill < 1.0e-9 );
		CHECK( leak.fuel < FIRE_OUT_LB );
		// a leak faster than the burning piles the hydrazine up, which burns out after the leak stops, in spill / rate
		BayFire big;
		big.fuel = 0.0;
		for (int sec = 0; sec < 10; sec++) FireStep( big, 1.0, SEA_LEVEL_PRESSURE, 3.0 * BURN_RATE_HYDRAZINE, false );
		CHECK_NEAR( big.spill, 10.0 * 2.0 * BURN_RATE_HYDRAZINE, 1e-9 );
		CHECK_NEAR( lasts( big, SEA_LEVEL_PRESSURE, 0.0, false, res ), 10.0 * 2.0, 1.0 );
		// the ground fire crew: after CREW_RESPONSE_S of the vessel standing (a leak keeps the fire up to then), the fuel is gone; moving resets the wait
		BayFire crew;
		FireResult cr = FIRE_ON;
		int sec = 0;
		for (; (sec < 1000) && (cr == FIRE_ON); sec++) cr = FireStep( crew, 1.0, SEA_LEVEL_PRESSURE, LEAK_RATE, true );
		CHECK( cr == FIRE_OUT_CREW );
		CHECK_NEAR( sec, CREW_RESPONSE_S, 1.0 );
		CHECK_NEAR( crew.fuel, 0.0, 1e-12 );
		BayFire moving;
		for (int k = 0; k < 600; k++) CHECK( FireStep( moving, 1.0, SEA_LEVEL_PRESSURE, LEAK_RATE, (k % 100) < 99 ) == FIRE_ON );
	}
	for (int i = 0; i < 100; i++)
	{
		Thermal a = ColdThermal();
		a.injector = frand( 70.0, 900.0 );
		Thermal b = a;
		b.injector = a.injector + frand( 0.0, 100.0 );
		CHECK( DetonationProbability( b ) >= DetonationProbability( a ) );
		CHECK( (DetonationProbability( a ) > 0.0) == !SafeToStart( a ) );
	}

	// the water of the injector cooling: 21 minutes of flow, six cycles of 3.5 minutes
	CHECK_NEAR( WATER_FLOW_TIME, 21.0 * 60.0, 1e-9 );
	double water = WATER_FLOW_TIME;
	for (int cycle = 0; cycle < 6; cycle++)
	{
		CHECK( water > 0.0 );
		for (int s = 0; s < (int)COOLING_CYCLE; s++) water = WaterAfter( water, 1, 1.0 );
	}
	CHECK_NEAR( water, 0.0, 1e-9 );
	CHECK_NEAR( WaterAfter( 100.0, 2, 10.0 ), 80.0, 1e-12 );// two valves use it twice as fast
	CHECK_NEAR( WaterAfter( 5.0, 3, 10.0 ), 0.0, 1e-12 );
	CHECK_NEAR( WaterAfter( 100.0, 0, 10.0 ), 100.0, 1e-12 );
}

// reaction of the payload that the arm moves on the orbiter
static void test_rms_reaction( void )
{
	using namespace rmsreact;

	// force and torque
	CHECK_VEC( ReactionForce( 1000.0, _V( 0.1, -0.2, 0.0 ) ), _V( -100.0, 200.0, 0.0 ), 1e-9 );
	CHECK_VEC( ReactionForce( 0.0, _V( 1.0, 1.0, 1.0 ) ), _V( 0.0, 0.0, 0.0 ), 1e-12 );
	CHECK_VEC( ReactionTorque( _V( 0.0, 10.0, 0.0 ), _V( 5.0, 0.0, 0.0 ) ), _V( 0.0, 0.0, -50.0 ), 1e-9 );

	// the estimator needs two steps of data
	AccelEstimator e;
	VECTOR3 a;
	CHECK( !e.Update( _V( 0.0, 0.0, 0.0 ), 0.1, a ) );
	CHECK( !e.Update( _V( 0.1, 0.0, 0.0 ), 0.1, a ) );
	CHECK( e.Update( _V( 0.2, 0.0, 0.0 ), 0.1, a ) );
	CHECK( !e.Update( _V( 0.3, 0.0, 0.0 ), 0.0, a ) );// no time step
	// a point that moves with constant velocity has no acceleration
	for (int i = 0; i < 100; i++) e.Update( _V( 0.1 * (3 + i), 0.0, 0.0 ), 0.1, a );
	CHECK_VEC( a, _V( 0.0, 0.0, 0.0 ), 1e-9 );
	// a point at rest has none
	AccelEstimator r;
	for (int i = 0; i < 50; i++)
	{
		const bool got = r.Update( _V( 1.0, 2.0, 3.0 ), 0.05, a );
		if (i >= 2)
		{
			CHECK( got );
			CHECK( length( a ) < 1e-12 );
		}
	}
	// reset
	e.Reset();
	CHECK( !e.Update( _V( 5.0, 5.0, 5.0 ), 0.1, a ) );

	// constant acceleration: the estimate converges to it
	AccelEstimator c;
	const double a0 = 0.03;
	const double dt = 0.05;
	for (int i = 0; i < 400; i++)
	{
		const double t = i * dt;
		c.Update( _V( 0.5 * a0 * t * t, 0.0, 0.0 ), dt, a );
	}
	CHECK_NEAR( a.x, a0, 1e-3 );

	// a jump of the position (the grapple, the release) is limited
	AccelEstimator j;
	for (int i = 0; i < 20; i++) j.Update( _V( 0.0, 0.0, 0.0 ), 0.05, a );
	j.Update( _V( 5.0, 0.0, 0.0 ), 0.05, a );
	CHECK( length( a ) <= MAX_ACCELERATION + 1e-12 );
	// ... and it gives no force at all, neither in that step nor after it (a velocity of 1000 m/s in the filter kept the limit of the acceleration for seconds)
	{
		AccelEstimator s;
		double impulse = 0.0;
		VECTOR3 p = _V( 0.0, 0.0, 0.0 );
		for (int i = 0; i < 2000; i++)
		{
			if (i == 3) p = _V( 11.7, 0.0, 0.0 );// jump of 11.7 m in a step of 0.01 s
			VECTOR3 acc;
			if (s.Update( p, 0.01, acc )) impulse += length( acc ) * 0.01;
			else CHECK( length( acc ) == 0.0 );
		}
		CHECK_NEAR( impulse, 0.0, 1e-9 );
	}

	// conservation of the momentum: the payload (m) moves relative to the orbiter (M) from rest to rest, the orbiter receives the opposite
	// impulses and the center of mass of both does not move
	const double M = 100000.0;
	const double m = 11000.0;
	const double T = 30.0;
	const double travel = 2.0;
	AccelEstimator est;
	double xs = 0.0;// orbiter position
	double vs = 0.0;// orbiter velocity
	double impulse = 0.0;
	double maxv = 0.0;
	double xrel_end = 0.0;
	for (int i = 0; i <= (int)((T + 20.0) / dt); i++)
	{
		const double t = i * dt;
		// payload relative to the orbiter: smooth move (cosine) of 2 m in 30 s
		const double xrel = (t >= T) ? travel : (travel * 0.5 * (1.0 - cos( 3.14159265358979 * t / T )));
		xrel_end = xrel;
		VECTOR3 acc;
		if (est.Update( _V( xrel, 0.0, 0.0 ), dt, acc ))
		{
			const VECTOR3 f = ReactionForce( m, acc );
			impulse += f.x * dt;
			vs += (f.x / M) * dt;
			xs += vs * dt;
			maxv = (std::max)( maxv, fabs( vs ) );
		}
	}
	// the net impulse is zero when the payload is at rest again, and so is the velocity of the orbiter
	CHECK_NEAR( impulse, 0.0, 5.0 );
	CHECK_NEAR( vs, 0.0, 1e-4 );
	CHECK( maxv > 1e-4 );// the orbiter did move
	// the orbiter moved opposite to the payload, in the ratio of the masses (a lag of the filter, a few percent)
	const double expected = -(m / M) * xrel_end;
	CHECK_NEAR( xs, expected, fabs( expected ) * 0.08 );
}

// the configuration files of the controllers of the repository (examples) must be valid: the names of the inputs, the columns and the numbers
static void test_controller_examples( const char* root )
{
	// the files of the repository: the root is the first argument of the program (run_tests.ps1 gives it)
	CHECK( (root != NULL) && (root[0] != 0) );
	if ((root == NULL) || (root[0] == 0)) return;
	const char* const files[] = {"FPV_Radio.cfg.example", "Gamepad_THC.cfg.example", "Joystick1.cfg.example", "Joystick2.cfg.example", "Pedals.cfg.example", "T16000M_RHC.cfg.example", "T16000M_THC.cfg.example"};
	for (const char* name : files)
	{
		const std::string path = std::string( root ) + "/Config/SSV/Controllers/" + name;
		std::ifstream f( path );
		CHECK( f.is_open() );
		if (!f.is_open()) continue;
		std::string line;
		int connections = 0;
		while (std::getline( f, line ))
		{
			const std::vector<std::string> col = ctrlmath::SplitColumns( line );
			if (col.empty()) continue;
			std::string input = col[0];
			for (auto& c : input) c = (char)toupper( (unsigned char)c );
			if (input == "INPUT") continue;// header
			CHECK( col.size() >= 2 );
			if (col.size() < 2) continue;

			int type = -1;
			int id = -1;
			CHECK( ctrlmath::ParseSubDevice( col[1], type, id ) );
			if (input.compare( 0, 6, "PANEL " ) == 0)
			{
				std::string panel, comp;
				int act = -1;
				CHECK( ctrlmath::ParsePanelInput( col[0], panel, comp, act ) );
			}
			else
			{
				bool known = false;
				for (int i = 0; i < ctrlmath::INPUT_NAME_COUNT; i++) known = known || (input == ctrlmath::INPUT_NAMES[i]);
				CHECK( known );
				if (!known) printf( "unknown input %s in %s\n", input.c_str(), name );
				// REVERSE, DEADZONE, EXPO and CENTER
				if ((col.size() > 2) && !col[2].empty()) CHECK( (ctrlmath::Lower( col[2] ) == "true") || (ctrlmath::Lower( col[2] ) == "false") );
				if ((col.size() > 3) && !col[3].empty()) { const double v = atof( col[3].c_str() ); CHECK( (v >= 0.0) && (v <= 0.9) ); }
				if ((col.size() > 4) && !col[4].empty()) { const double v = atof( col[4].c_str() ); CHECK( (v >= 0.0) && (v <= 1.0) ); }
				if ((col.size() > 5) && !col[5].empty()) { const double v = atof( col[5].c_str() ); CHECK( (v >= -1.0) && (v <= 1.0) ); }
			}
			connections++;
		}
		CHECK( connections > 0 );
	}
}

static void test_controller_parsers( void )
{
	int type = -1;
	int id = -1;
	CHECK( ctrlmath::ParseSubDevice( "Axis X", type, id ) && (type == ctrlmath::SUB_AXIS) && (id == ctrlmath::AX_X) );
	CHECK( ctrlmath::ParseSubDevice( "  axis rz ", type, id ) && (type == ctrlmath::SUB_AXIS) && (id == ctrlmath::AX_RZ) );
	CHECK( ctrlmath::ParseSubDevice( "Slider 0", type, id ) && (id == ctrlmath::AX_SLIDER0) );
	CHECK( ctrlmath::ParseSubDevice( "Slider 1", type, id ) && (id == ctrlmath::AX_SLIDER1) );
	CHECK( ctrlmath::ParseSubDevice( "Button 0", type, id ) && (type == ctrlmath::SUB_BUTTON) && (id == 0) );
	CHECK( ctrlmath::ParseSubDevice( "Button 127", type, id ) && (id == 127) );
	CHECK( !ctrlmath::ParseSubDevice( "Button 128", type, id ) );
	CHECK( !ctrlmath::ParseSubDevice( "Button -1", type, id ) );
	CHECK( !ctrlmath::ParseSubDevice( "Button x", type, id ) );
	CHECK( ctrlmath::ParseSubDevice( "POV 0H", type, id ) && (type == ctrlmath::SUB_POV) && (id == 0) );
	CHECK( ctrlmath::ParseSubDevice( "POV 0V", type, id ) && (id == 1) );
	CHECK( ctrlmath::ParseSubDevice( "POV 3V", type, id ) && (id == 7) );
	CHECK( !ctrlmath::ParseSubDevice( "POV 4H", type, id ) );
	CHECK( !ctrlmath::ParseSubDevice( "POV 0X", type, id ) );
	CHECK( !ctrlmath::ParseSubDevice( "Axis Q", type, id ) );
	CHECK( !ctrlmath::ParseSubDevice( "Slider 2", type, id ) );
	CHECK( !ctrlmath::ParseSubDevice( "", type, id ) );

	std::string panel, comp;
	int act = -1;
	CHECK( ctrlmath::ParsePanelInput( "PANEL A8A1/BRAKES:UP", panel, comp, act ) && (panel == "A8A1") && (comp == "BRAKES") && (act == ctrlmath::ACT_UP) );
	CHECK( ctrlmath::ParsePanelInput( "PANEL A8A1/AUTO SEQ:toggle", panel, comp, act ) && (comp == "AUTO SEQ") && (act == ctrlmath::ACT_TOGGLE) );
	CHECK( ctrlmath::ParsePanelInput( "PANEL A8A1/SAFING:HOLD_DOWN", panel, comp, act ) && (act == ctrlmath::ACT_HOLD_DOWN) );
	CHECK( ctrlmath::ParsePanelInput( "PANEL A8A1/ENTER:PRESS", panel, comp, act ) && (act == ctrlmath::ACT_PRESS) );
	CHECK( !ctrlmath::ParsePanelInput( "PANEL A8A1/ENTER", panel, comp, act ) );
	CHECK( !ctrlmath::ParsePanelInput( "PANEL A8A1:ENTER", panel, comp, act ) );
	CHECK( !ctrlmath::ParsePanelInput( "PANEL /ENTER:PRESS", panel, comp, act ) );
	CHECK( !ctrlmath::ParsePanelInput( "PANEL A8A1/ENTER:PUSH", panel, comp, act ) );
	CHECK( !ctrlmath::ParsePanelInput( "PANEL", panel, comp, act ) );
	// the names of the inputs are unique
	for (int i = 0; i < ctrlmath::INPUT_NAME_COUNT; i++)
	{
		for (int j = i + 1; j < ctrlmath::INPUT_NAME_COUNT; j++) CHECK( std::string( ctrlmath::INPUT_NAMES[i] ) != ctrlmath::INPUT_NAMES[j] );
	}
	// and agree with the enumeration of the inputs
	CHECK( ctrlmath::INPUT_NAME_COUNT == HandControllers::INPUT_COUNT );
	CHECK( std::string( ctrlmath::INPUT_NAMES[HandControllers::RHC_PITCH] ) == "RHC_PITCH" );
	CHECK( std::string( ctrlmath::INPUT_NAMES[HandControllers::RPTA] ) == "RPTA" );
	CHECK( std::string( ctrlmath::INPUT_NAMES[HandControllers::BRAKE_RIGHT] ) == "BRAKE_RIGHT" );
	CHECK( std::string( ctrlmath::INPUT_NAMES[HandControllers::RMS_CONTROL_TOGGLE] ) == "RMS_CONTROL_TOGGLE" );
	// the actions have the values of the enumeration of the code
	CHECK( ctrlmath::ACT_UP == HandControllers::PA_UP );
	CHECK( ctrlmath::ACT_PRESS == HandControllers::PA_PRESS );
}

// center of mass and inertia of the orbiter with the arm and its payload
static void test_mass_props( void )
{
	using namespace massprops;

	// the shares of the arm add up to the whole arm
	CHECK_NEAR( SHARE_SHOULDER + SHARE_UPPER_BOOM + SHARE_ELBOW + SHARE_LOWER_BOOM + SHARE_WRIST, 1.0, 1e-12 );
	// all the joints at one place: the center of mass is that place
	CHECK_VEC( ArmCoM( _V( 1.0, 2.0, 3.0 ), _V( 1.0, 2.0, 3.0 ), _V( 1.0, 2.0, 3.0 ), _V( 1.0, 2.0, 3.0 ) ), _V( 1.0, 2.0, 3.0 ), 1e-12 );
	// the arm along a line: the center is between the shoulder and the end
	{
		const VECTOR3 c = ArmCoM( _V( 0.0, 0.0, 7.0 ), _V( 0.0, 0.0, 0.6 ), _V( 0.0, 0.0, -6.5 ), _V( 0.0, 0.0, -8.3 ) );
		CHECK( (c.z < 7.0) && (c.z > -8.3) );
		const double expected = (7.0 * SHARE_SHOULDER) + (3.8 * SHARE_UPPER_BOOM) + (0.6 * SHARE_ELBOW) + (-2.95 * SHARE_LOWER_BOOM) + (-7.4 * SHARE_WRIST);
		CHECK_NEAR( c.z, expected, 1e-12 );
		CHECK_NEAR( c.x, 0.0, 1e-12 );
	}
	// the center of mass moves rigidly with the joints
	{
		const VECTOR3 sh = _V( 0.3, -0.2, 5.0 ), el = _V( 1.0, 2.0, -1.0 ), wr = _V( -3.0, 0.5, -4.0 ), ee = _V( -3.5, 0.6, -6.0 );
		const VECTOR3 d = _V( 10.0, -20.0, 5.0 );
		CHECK_VEC( ArmCoM( sh + d, el + d, wr + d, ee + d ), ArmCoM( sh, el, wr, ee ) + d, 1e-12 );
	}

	// two masses
	{
		const Point p[2] = {{100.0, _V( 0.0, 0.0, 0.0 )}, {300.0, _V( 4.0, 0.0, 8.0 )}};
		VECTOR3 cog;
		CHECK_NEAR( Combine( p, 2, cog ), 400.0, 1e-12 );
		CHECK_VEC( cog, _V( 3.0, 0.0, 6.0 ), 1e-12 );
		// nothing
		CHECK_NEAR( Combine( p, 0, cog ), 0.0, 1e-12 );
		CHECK_VEC( cog, _V( 0.0, 0.0, 0.0 ), 1e-12 );
		// a pair of equal and opposite masses has no mass, and no center: the origin
		const Point q[2] = {{5.0, _V( 1.0, 1.0, 1.0 )}, {-5.0, _V( 2.0, 2.0, 2.0 )}};
		CHECK_NEAR( Combine( q, 2, cog ), 0.0, 1e-12 );
		CHECK_VEC( cog, _V( 0.0, 0.0, 0.0 ), 1e-12 );
	}

	// moment of inertia of a point mass
	CHECK_VEC( PointInertia( 2.0, _V( 0.0, 3.0, 4.0 ), _V( 0.0, 0.0, 0.0 ) ), _V( 50.0, 32.0, 18.0 ), 1e-12 );
	CHECK_VEC( PointInertia( 2.0, _V( 1.0, 3.0, 4.0 ), _V( 1.0, 0.0, 0.0 ) ), _V( 50.0, 32.0, 18.0 ), 1e-12 );// only the distance counts
	CHECK_VEC( PointInertia( 0.0, _V( 10.0, 30.0, 40.0 ), _V( 0.0, 0.0, 0.0 ) ), _V( 0.0, 0.0, 0.0 ), 1e-12 );

	// no points: nothing changes
	{
		VECTOR3 cog;
		double mass;
		const VECTOR3 pmi = ComposePMI( _V( 120.0, 108.0, 13.5 ), 80000.0, _V( 0.1, -0.2, 0.3 ), NULL, 0, cog, mass );
		CHECK_VEC( pmi, _V( 120.0, 108.0, 13.5 ), 1e-9 );
		CHECK_VEC( cog, _V( 0.1, -0.2, 0.3 ), 1e-12 );
		CHECK_NEAR( mass, 80000.0, 1e-9 );
	}

	// a payload at the center of mass adds mass and no distance: the moments are the same, divided by the larger mass
	{
		VECTOR3 cog;
		double mass;
		const Point p = {10000.0, _V( 1.0, 2.0, 3.0 )};
		const VECTOR3 pmi = ComposePMI( _V( 100.0, 200.0, 300.0 ), 90000.0, _V( 1.0, 2.0, 3.0 ), &p, 1, cog, mass );
		CHECK_NEAR( mass, 100000.0, 1e-9 );
		CHECK_VEC( cog, _V( 1.0, 2.0, 3.0 ), 1e-12 );
		CHECK_VEC( pmi, _V( 90.0, 180.0, 270.0 ), 1e-9 );
	}

	// a payload away from the center: the center moves and the inertia is the sum with the parallel axes
	{
		VECTOR3 cog;
		double mass;
		const Point p = {100.0, _V( 0.0, 0.0, 10.0 )};
		const VECTOR3 pmi = ComposePMI( _V( 10.0, 20.0, 30.0 ), 1000.0, _V( 0.0, 0.0, 0.0 ), &p, 1, cog, mass );
		CHECK_NEAR( mass, 1100.0, 1e-9 );
		const double zc = 1000.0 / 1100.0;
		CHECK_VEC( cog, _V( 0.0, 0.0, zc ), 1e-12 );
		const double d1 = zc;// base from the new center
		const double d2 = 10.0 - zc;// payload
		CHECK_NEAR( pmi.x, ((1000.0 * (10.0 + (d1 * d1))) + (100.0 * d2 * d2)) / 1100.0, 1e-9 );
		CHECK_NEAR( pmi.y, ((1000.0 * (20.0 + (d1 * d1))) + (100.0 * d2 * d2)) / 1100.0, 1e-9 );
		CHECK_NEAR( pmi.z, 30.0 * 1000.0 / 1100.0, 1e-9 );// on the axis: the roll moment does not change
	}

	// the result does not depend on where the origin is
	{
		const Point p[2] = {{100.0, _V( 1.0, -2.0, 10.0 )}, {-30.0, _V( 0.5, 0.2, 3.0 )}};
		const VECTOR3 d = _V( 123.0, -45.0, 67.0 );
		const Point q[2] = {{100.0, p[0].r + d}, {-30.0, p[1].r + d}};
		VECTOR3 cog1, cog2;
		double m1, m2;
		const VECTOR3 a = ComposePMI( _V( 10.0, 20.0, 30.0 ), 1000.0, _V( 0.2, 0.3, -0.4 ), p, 2, cog1, m1 );
		const VECTOR3 b = ComposePMI( _V( 10.0, 20.0, 30.0 ), 1000.0, _V( 0.2, 0.3, -0.4 ) + d, q, 2, cog2, m2 );
		CHECK_VEC( a, b, 1e-9 );
		CHECK_VEC( cog1 + d, cog2, 1e-9 );
		CHECK_NEAR( m1, m2, 1e-12 );
	}

	// moving the arm as a displacement (mass where it is, minus mass where it was) is the same as the vessel made from the hull and the arm in the new place
	{
		const VECTOR3 hullPMI = _V( 110.0, 105.0, 12.0 );
		const double hullMass = 70000.0;
		const VECTOR3 hullCoG = _V( 0.0, 0.5, -1.0 );
		const double armMass = ARM_MASS;
		const VECTOR3 stowed = _V( -2.7, 0.7, 0.0 );
		const VECTOR3 now = _V( -2.0, 3.0, -9.0 );

		// the vessel in the default configuration (the arm stowed)
		VECTOR3 cog0;
		double mass0;
		const Point armStowedPoint = {armMass, stowed};
		const VECTOR3 pmi0 = ComposePMI( hullPMI, hullMass, hullCoG, &armStowedPoint, 1, cog0, mass0 );

		// the vessel built with the arm in the new place
		VECTOR3 cogDirect;
		double massDirect;
		const Point armNowPoint = {armMass, now};
		const VECTOR3 pmiDirect = ComposePMI( hullPMI, hullMass, hullCoG, &armNowPoint, 1, cogDirect, massDirect );

		// the displacement
		const Point disp[2] = {{armMass, now}, {-armMass, stowed}};
		VECTOR3 cogDisp;
		double massDisp;
		const VECTOR3 pmiDisp = ComposePMI( pmi0, mass0, cog0, disp, 2, cogDisp, massDisp );
		CHECK_NEAR( massDisp, massDirect, 1e-9 );
		CHECK_VEC( cogDisp, cogDirect, 1e-9 );
		CHECK_VEC( pmiDisp, pmiDirect, 1e-9 );

		// the arm where it was: nothing changes
		const Point none[2] = {{armMass, stowed}, {-armMass, stowed}};
		VECTOR3 cogNone;
		double massNone;
		const VECTOR3 pmiNone = ComposePMI( pmi0, mass0, cog0, none, 2, cogNone, massNone );
		CHECK_VEC( pmiNone, pmi0, 1e-9 );
		CHECK_VEC( cogNone, cog0, 1e-12 );
		CHECK_NEAR( massNone, mass0, 1e-9 );

		// the center moves in the direction of the displacement and in the right proportion
		CHECK_VEC( cogDisp - cog0, (now - stowed) * (armMass / mass0), 1e-9 );
	}

	// a payload on a long arm: more moment about the axes perpendicular to the arm, none about the arm itself
	{
		VECTOR3 cog;
		double mass;
		const Point hubble = {11000.0, _V( 0.0, 0.0, -15.0 )};
		const VECTOR3 pmi = ComposePMI( _V( 120.0, 109.0, 13.5 ), 78000.0, _V( 0.0, 0.0, 0.0 ), &hubble, 1, cog, mass );
		CHECK( pmi.x > 120.0 * 78000.0 / mass );// pitch
		CHECK( pmi.y > 109.0 * 78000.0 / mass );// yaw
		CHECK_NEAR( pmi.z, 13.5 * 78000.0 / mass, 1e-9 );// roll (the arm is along the roll axis)
		CHECK( cog.z < 0.0 );
	}

	// added inertia, with the mass already in the vessel
	{
		const Point p[2] = {{11000.0, _V( 0.0, 0.0, -15.0 )}, {0.0, _V( 1.0, 1.0, 1.0 )}};
		const VECTOR3 added = AddedPMI( p, 2, _V( 0.0, 0.0, 0.0 ), 100000.0 );
		CHECK_NEAR( added.x, 11000.0 * 225.0 / 100000.0, 1e-9 );
		CHECK_NEAR( added.y, 11000.0 * 225.0 / 100000.0, 1e-9 );
		CHECK_NEAR( added.z, 0.0, 1e-12 );
		CHECK_VEC( AddedPMI( p, 2, _V( 0.0, 0.0, 0.0 ), 0.0 ), _V( 0.0, 0.0, 0.0 ), 1e-12 );
		CHECK_VEC( AddedPMI( NULL, 0, _V( 0.0, 0.0, 0.0 ), 1000.0 ), _V( 0.0, 0.0, 0.0 ), 1e-12 );
		// the arm in the same place with opposite masses adds nothing
		const Point pair[2] = {{ARM_MASS, _V( 1.0, 2.0, 3.0 )}, {-ARM_MASS, _V( 1.0, 2.0, 3.0 )}};
		CHECK_VEC( AddedPMI( pair, 2, _V( 5.0, 5.0, 5.0 ), 80000.0 ), _V( 0.0, 0.0, 0.0 ), 1e-12 );
	}
}

// cabin lighting: levels of the floodlights and of the panels
static void test_lighting( void )
{
	using namespace lightmath;

	// knob and voltage
	CHECK_NEAR( KnobFromVolts( 0.0 ), 0.0, 1e-12 );
	CHECK_NEAR( KnobFromVolts( 2.5 ), 0.5, 1e-12 );
	CHECK_NEAR( KnobFromVolts( 5.0 ), 1.0, 1e-12 );
	CHECK_NEAR( KnobFromVolts( -3.0 ), 0.0, 1e-12 );
	CHECK_NEAR( KnobFromVolts( 9.0 ), 1.0, 1e-12 );

	// the level follows the knob: the OFF/DIM stop is the lowest level, BRT the full level, and it grows with the knob
	CHECK_NEAR( KnobLevel( 0.0 ), 0.0, 1e-12 );
	CHECK_NEAR( KnobLevel( 1.0 ), 1.0, 1e-12 );
	CHECK_NEAR( KnobLevel( 0.5 ), 0.25, 1e-12 );
	CHECK_NEAR( KnobLevel( -1.0 ), 0.0, 1e-12 );
	CHECK_NEAR( KnobLevel( 2.0 ), 1.0, 1e-12 );
	double last = -1.0;
	for (int i = 0; i <= 100; i++)
	{
		const double l = KnobLevel( i / 100.0 );
		CHECK( l >= last );
		CHECK( (l >= 0.0) && (l <= 1.0) );
		last = l;
	}

	// glareshield: BRIGHT, VAR (knob), OFF
	CHECK_NEAR( GlareshieldLevel( true, false, 0.0 ), 1.0, 1e-12 );// BRIGHT ignores the knob
	CHECK_NEAR( GlareshieldLevel( true, true, 0.3 ), 1.0, 1e-12 );// BRIGHT has priority
	CHECK_NEAR( GlareshieldLevel( false, true, 0.5 ), 0.25, 1e-12 );
	CHECK_NEAR( GlareshieldLevel( false, true, 1.0 ), 1.0, 1e-12 );
	CHECK_NEAR( GlareshieldLevel( false, true, 0.0 ), 0.0, 1e-12 );
	CHECK_NEAR( GlareshieldLevel( false, false, 1.0 ), 0.0, 1e-12 );// OFF ignores the knob

	// stations: ON/OFF and a knob
	CHECK_NEAR( SwitchedLevel( true, 1.0 ), 1.0, 1e-12 );
	CHECK_NEAR( SwitchedLevel( true, 0.5 ), 0.25, 1e-12 );
	CHECK_NEAR( SwitchedLevel( false, 1.0 ), 0.0, 1e-12 );

	// seat and console: one of them, never both
	CHECK( SeatConsoleSelect( true, false ) == SC_SEAT );
	CHECK( SeatConsoleSelect( false, true ) == SC_CONSOLE );
	CHECK( SeatConsoleSelect( false, false ) == SC_OFF );
	CHECK( SeatConsoleSelect( true, true ) == SC_OFF );

	// panels: BRT is the panel as it is in the mesh
	CHECK_NEAR( PanelScale( 1.0 ), 1.0, 1e-12 );
	CHECK_NEAR( PanelScale( 0.0 ), 0.0, 1e-12 );
	CHECK( PanelScale( 0.7 ) < PanelScale( 0.8 ) );

	// emitter
	CHECK_NEAR( EmitterIntensity( 0.5, 1.0 ), 0.5, 1e-12 );
	CHECK_NEAR( EmitterIntensity( 0.5, 3.0 ), 1.0, 1e-12 );
	CHECK_NEAR( EmitterIntensity( -0.5, 1.0 ), 0.0, 1e-12 );

	// ramp: the level does not jump and does not pass the target
	CHECK_NEAR( Ramp( 0.0, 1.0, 4.0, 0.1 ), 0.4, 1e-12 );
	CHECK_NEAR( Ramp( 0.9, 1.0, 4.0, 0.1 ), 1.0, 1e-12 );
	CHECK_NEAR( Ramp( 1.0, 0.0, 4.0, 0.1 ), 0.6, 1e-12 );
	CHECK_NEAR( Ramp( 0.1, 0.0, 4.0, 0.1 ), 0.0, 1e-12 );
	CHECK_NEAR( Ramp( 0.5, 0.5, 4.0, 0.1 ), 0.5, 1e-12 );
	{
		double l = 0.0;
		int steps = 0;
		while ((l < 1.0) && (steps < 1000))
		{
			l = Ramp( l, 1.0, 4.0, 0.05 );
			steps++;
		}
		CHECK( steps == 5 );// 0.25 s from dark to full
	}
}

// the table of the panels of the cabin lighting (made from the meshes by tools/gen-cabin-lighting-data.py)
static void test_panel_lighting_table( void )
{
	using namespace cabinlight;

	CHECK( PANEL_LIGHTING_COUNT > 40 );
	int perChannel[PNL_COUNT] = {0, 0, 0, 0, 0, 0, 0};
	for (int i = 0; i < PANEL_LIGHTING_COUNT; i++)
	{
		const PanelLightingEntry& e = PANEL_LIGHTING[i];
		const std::string name = e.mesh;
		CHECK( name.compare( 0, 5, "panel" ) == 0 );// the meshes are panelXX
		bool lower = true;
		for (char c : name) lower = lower && !((c >= 'A') && (c <= 'Z'));
		CHECK( lower );
		CHECK( (e.channel >= PNL_NONE) && (e.channel < PNL_COUNT) );
		CHECK( e.channel != PNL_NONE );// every panel has a channel
		CHECK( e.dimMask != 0 );// and something to dim: the first material of a panel mesh is the panel
		CHECK( (e.dimMask & 1) != 0 );
		perChannel[e.channel]++;
		// the names are unique
		for (int j = i + 1; j < PANEL_LIGHTING_COUNT; j++) CHECK( name != PANEL_LIGHTING[j].mesh );
	}
	// all the channels have panels (the knobs have something to dim)
	for (int c = PNL_LEFT_CTR; c < PNL_COUNT; c++) CHECK( perChannel[c] > 0 );
	// the panels of the controls are in their channels
	for (int i = 0; i < PANEL_LIGHTING_COUNT; i++)
	{
		const std::string name = PANEL_LIGHTING[i].mesh;
		if (name == "panelo6") CHECK( PANEL_LIGHTING[i].channel == PNL_LEFT_OVHD );
		if (name == "panelo8") CHECK( PANEL_LIGHTING[i].channel == PNL_RIGHT_OVHD );
		if (name == "panelr10") CHECK( PANEL_LIGHTING[i].channel == PNL_MS );
		if (name == "panela6u") CHECK( PANEL_LIGHTING[i].channel == PNL_OS );
	}
}

// free movement of the head in the cockpit
static void test_free_move( void )
{
	// the lower deck has no limits
	{
		VECTOR3 o = _V( 0.0, 0.0, 0.0 );
		VECTOR3 u = _V( 0.0, 0.0, 0.0 );
		for (int i = 0; i < 200; i++)
		{
			o = freemove::Move( o, 0.0, 1.0, 0.0, _V( 0.0, 0.0, 1.0 ), 0.1, true );
			u = freemove::Move( u, 0.0, 1.0, 0.0, _V( 0.0, 0.0, 1.0 ), 0.1, false );
		}
		CHECK( o.x > 2.0 );
		CHECK( u.x <= freemove::RADIUS_HORIZONTAL + 1e-9 );
	}
	using namespace freemove;

	// limits: inside is not changed, outside is moved to the surface on the line to the center
	CHECK_VEC( ClampOffset( _V( 0.1, 0.1, 0.1 ) ), _V( 0.1, 0.1, 0.1 ), 1e-12 );
	{
		const VECTOR3 o = ClampOffset( _V( 2.0, 0.0, 0.0 ) );
		CHECK_NEAR( o.x, RADIUS_HORIZONTAL, 1e-12 );
		CHECK_NEAR( o.y, 0.0, 1e-12 );
		CHECK( IsInside( o ) );
	}
	{
		const VECTOR3 o = ClampOffset( _V( 0.0, 5.0, 0.0 ) );
		CHECK_NEAR( o.y, RADIUS_UP, 1e-12 );
		const VECTOR3 d = ClampOffset( _V( 0.0, -5.0, 0.0 ) );
		CHECK_NEAR( d.y, -RADIUS_DOWN, 1e-12 );
	}
	{
		// the direction is kept
		const VECTOR3 o = ClampOffset( _V( 3.0, 0.0, 4.0 ) );
		CHECK_NEAR( o.x / o.z, 0.75, 1e-12 );
		CHECK_NEAR( sqrt( (o.x * o.x) + (o.z * o.z) ), RADIUS_HORIZONTAL, 1e-12 );
	}
	CHECK( IsInside( _V( 0.0, 0.0, 0.0 ) ) );
	CHECK( !IsInside( _V( 0.8, 0.0, 0.0 ) ) );
	CHECK( !IsInside( _V( 0.0, 0.5, 0.0 ) ) );
	CHECK( IsInside( _V( 0.0, -0.39, 0.0 ) ) );

	// random points: the clamp is always inside, and the points inside do not move
	for (int i = 0; i < 2000; i++)
	{
		const VECTOR3 o = _V( (rand() / (double)RAND_MAX - 0.5) * 3.0, (rand() / (double)RAND_MAX - 0.5) * 3.0, (rand() / (double)RAND_MAX - 0.5) * 3.0 );
		const VECTOR3 c = ClampOffset( o );
		CHECK( IsInside( c ) );
		if (IsInside( o )) CHECK_VEC( c, o, 1e-12 );
		CHECK_VEC( ClampOffset( c ), c, 1e-9 );// idempotent
	}

	// the direction of the view on the horizontal plane
	CHECK_VEC( HorizontalForward( _V( 0.0, 0.0, 1.0 ), _V( 0.0, 0.0, 1.0 ) ), _V( 0.0, 0.0, 1.0 ), 1e-12 );
	CHECK_VEC( HorizontalForward( _V( 1.0, 5.0, 1.0 ), _V( 0.0, 0.0, 1.0 ) ), _V( 0.70710678, 0.0, 0.70710678 ), 1e-7 );// the height of the view does not matter
	CHECK_VEC( HorizontalForward( _V( 0.0, 1.0, 0.0 ), _V( 1.0, 0.0, 0.0 ) ), _V( 1.0, 0.0, 0.0 ), 1e-12 );// looking up: the default direction
	CHECK_VEC( HorizontalForward( _V( 0.0, -1.0, 0.0 ), _V( 0.0, 0.0, 0.0 ) ), _V( 0.0, 0.0, 1.0 ), 1e-12 );// nothing: forward of the vessel
	// right of the view
	CHECK_VEC( RightOf( _V( 0.0, 0.0, 1.0 ) ), _V( 1.0, 0.0, 0.0 ), 1e-12 );
	CHECK_VEC( RightOf( _V( 1.0, 0.0, 0.0 ) ), _V( 0.0, 0.0, -1.0 ), 1e-12 );
	CHECK_VEC( RightOf( _V( 0.0, 0.0, -1.0 ) ), _V( -1.0, 0.0, 0.0 ), 1e-12 );

	// movement
	const VECTOR3 f = _V( 0.0, 0.0, 1.0 );
	{
		const VECTOR3 o = Move( _V( 0.0, 0.0, 0.0 ), 1.0, 0.0, 0.0, f, 0.1 );
		CHECK_VEC( o, _V( 0.0, 0.0, SPEED * 0.1 ), 1e-12 );// forward
		CHECK_VEC( Move( _V( 0.0, 0.0, 0.0 ), -1.0, 0.0, 0.0, f, 0.1 ), _V( 0.0, 0.0, -SPEED * 0.1 ), 1e-12 );
		CHECK_VEC( Move( _V( 0.0, 0.0, 0.0 ), 0.0, 1.0, 0.0, f, 0.1 ), _V( SPEED * 0.1, 0.0, 0.0 ), 1e-12 );// right
		CHECK_VEC( Move( _V( 0.0, 0.0, 0.0 ), 0.0, -1.0, 0.0, f, 0.1 ), _V( -SPEED * 0.1, 0.0, 0.0 ), 1e-12 );
		CHECK_VEC( Move( _V( 0.0, 0.0, 0.0 ), 0.0, 0.0, 1.0, f, 0.1 ), _V( 0.0, SPEED * 0.1, 0.0 ), 1e-12 );// up
	}
	// forward follows the view: looking to the right (+x) forward is +x and right is -z
	{
		const VECTOR3 v = _V( 1.0, 0.0, 0.0 );
		CHECK_VEC( Move( _V( 0.0, 0.0, 0.0 ), 1.0, 0.0, 0.0, v, 0.1 ), _V( SPEED * 0.1, 0.0, 0.0 ), 1e-12 );
		CHECK_VEC( Move( _V( 0.0, 0.0, 0.0 ), 0.0, 1.0, 0.0, v, 0.1 ), _V( 0.0, 0.0, -SPEED * 0.1 ), 1e-12 );
	}
	// opposite keys cancel
	CHECK_VEC( Move( _V( 0.1, 0.0, 0.0 ), 0.0, 0.0, 0.0, f, 0.1 ), _V( 0.1, 0.0, 0.0 ), 1e-12 );
	// the diagonal is not faster
	{
		const VECTOR3 o = Move( _V( 0.0, 0.0, 0.0 ), 1.0, 1.0, 1.0, f, 0.1 );
		CHECK_NEAR( sqrt( (o.x * o.x) + (o.y * o.y) + (o.z * o.z) ), SPEED * 0.1, 1e-12 );
	}
	// the step of time is limited, and a step without time does not move
	CHECK_VEC( Move( _V( 0.0, 0.0, 0.0 ), 1.0, 0.0, 0.0, f, 5.0 ), _V( 0.0, 0.0, SPEED * MAX_STEP ), 1e-12 );
	CHECK_VEC( Move( _V( 0.0, 0.0, 0.0 ), 1.0, 0.0, 0.0, f, 0.0 ), _V( 0.0, 0.0, 0.0 ), 1e-12 );
	// the limit stops the movement
	{
		VECTOR3 o = _V( 0.0, 0.0, 0.0 );
		for (int i = 0; i < 1000; i++)
		{
			o = Move( o, 1.0, 0.0, 0.0, f, 0.05 );
			CHECK( IsInside( o ) );
		}
		CHECK_NEAR( o.z, RADIUS_HORIZONTAL, 1e-9 );
		// and the way back is possible
		o = Move( o, -1.0, 0.0, 0.0, f, 0.1 );
		CHECK( o.z < RADIUS_HORIZONTAL );
	}
	// time to cross the range at the speed of the head (a little less than 3 s for half a meter)
	{
		VECTOR3 o = _V( 0.0, 0.0, 0.0 );
		int steps = 0;
		while ((o.z < (RADIUS_HORIZONTAL - 1e-9)) && (steps < 10000))
		{
			o = Move( o, 1.0, 0.0, 0.0, f, 0.01 );
			steps++;
		}
		CHECK( (steps * 0.01) > 1.0 );
		CHECK( (steps * 0.01) < 2.5 );
	}

	// stations that allow the movement
	CHECK( StationAllowsMove( 0, 12, 18, 200 ) );// CDR
	CHECK( StationAllowsMove( 11, 12, 18, 200 ) );// aft workstation
	CHECK( !StationAllowsMove( 12, 12, 18, 200 ) );// cameras
	CHECK( !StationAllowsMove( 17, 12, 18, 200 ) );
	CHECK( !StationAllowsMove( 18, 12, 18, 200 ) );
	CHECK( StationAllowsMove( 20, 12, 18, 200 ) );// panel positions
	CHECK( StationAllowsMove( 100, 12, 18, 200 ) );// middeck
	CHECK( !StationAllowsMove( 200, 12, 18, 200 ) );// airlock
}

// table of the options, operations on the values and the list of the settings MFD
static void test_settings( const char* root )
{
	using namespace settings;

	// the table
	for (int i = 0; i < COUNT; i++)
	{
		const Item& it = ITEMS[i];
		CHECK( (it.key != NULL) && (strlen( it.key ) > 0) );
		CHECK( (it.label != NULL) && (strlen( it.label ) > 0) && (strlen( it.label ) <= 28) );// it has to fit in a line of the MFD
		CHECK( (it.note != NULL) && (strlen( it.note ) > 0) && (strlen( it.note ) < 110) );// three lines of the MFD
		CHECK( (it.kind >= KIND_BOOL) && (it.kind <= KIND_CHOICE) );
		if (it.kind == KIND_CHOICE)
		{
			CHECK( it.choices != NULL );
			CHECK( (it.min == 0.0) && (it.step == 1.0) );
			for (int c = 0; c <= (int)it.max; c++) CHECK( (it.choices[c] != NULL) && (strlen( it.choices[c] ) > 0) && (strlen( it.choices[c] ) <= 20) );
		}
		else CHECK( it.choices == NULL );
		CHECK( it.min <= it.def );
		CHECK( it.def <= it.max );
		CHECK( it.step > 0.0 );
		CHECK( (it.group >= 0) && (it.group < GROUP_COUNT) );
		if (it.kind == KIND_BOOL) CHECK( (it.min == 0.0) && (it.max == 1.0) );
		for (int j = i + 1; j < COUNT; j++) CHECK( _stricmp( it.key, ITEMS[j].key ) != 0 );// unique keys
		CHECK( FindKey( it.key ) == i );
		// the groups are together
		if (i > 0)
		{
			if (ITEMS[i - 1].group != it.group)
			{
				for (int j = 0; j < i; j++) CHECK( ITEMS[j].group != it.group );
			}
		}
	}
	CHECK( FindKey( "rhcrate" ) == ITEM_RHC_RATE );// not case sensitive
	CHECK( FindKey( "Nothing" ) == -1 );
	int total = 0;
	for (int g = 0; g < GROUP_COUNT; g++) total += CountInGroup( g );
	CHECK( total == COUNT );
	CHECK( std::string( GroupName( GROUP_RMS ) ) == "RMS" );
	CHECK( std::string( GroupName( 99 ) ).empty() );

	// the defaults agree with the constants of the code
	CHECK_NEAR( ITEMS[ITEM_RHC_RATE].def, ::RHC_RATE, 1e-12 );
	CHECK_NEAR( ITEMS[ITEM_RPTA_RATE].def, ::RPTA_RATE, 1e-12 );
	CHECK_NEAR( ITEMS[ITEM_BRAKE_RATE].def, ::BRAKE_RATE, 1e-12 );

	// values
	CHECK_NEAR( Clamp( POSITION_LABEL_TIME, 3.4 ), 3.0, 1e-12 );
	CHECK_NEAR( Clamp( POSITION_LABEL_TIME, 3.6 ), 4.0, 1e-12 );
	CHECK_NEAR( Clamp( POSITION_LABEL_TIME, 100.0 ), 60.0, 1e-12 );
	CHECK_NEAR( Clamp( POSITION_LABEL_TIME, -5.0 ), 0.0, 1e-12 );
	CHECK_NEAR( Clamp( ITEM_RHC_RATE, 0.0 ), 0.05, 1e-12 );
	CHECK_NEAR( Clamp( ITEM_RHC_RATE, 9.0 ), 5.0, 1e-12 );
	CHECK_NEAR( Clamp( ITEM_RHC_RATE, 0.77 ), 0.77, 1e-12 );// a float is not rounded
	CHECK_NEAR( Clamp( CABIN_LIGHTING, 0.7 ), 1.0, 1e-12 );
	CHECK_NEAR( Clamp( CABIN_LIGHTING, 0.2 ), 0.0, 1e-12 );

	// steps
	CHECK_NEAR( Step( CABIN_LIGHTING, 1.0, 1 ), 0.0, 1e-12 );// a boolean toggles
	CHECK_NEAR( Step( CABIN_LIGHTING, 0.0, -1 ), 1.0, 1e-12 );
	CHECK_NEAR( Step( POSITION_LABEL_TIME, 3.0, 1 ), 4.0, 1e-12 );
	CHECK_NEAR( Step( POSITION_LABEL_TIME, 0.0, -1 ), 0.0, 1e-12 );// at the limit
	CHECK_NEAR( Step( POSITION_LABEL_TIME, 60.0, 1 ), 60.0, 1e-12 );
	CHECK( Step( ITEM_RHC_RATE, 0.75, 1 ) == 0.8 );// exactly on the grid, without the error of the sum
	CHECK( Step( ITEM_RHC_RATE, 0.8, -1 ) == 0.75 );
	{
		double v = 0.75;
		for (int i = 0; i < 100; i++) v = Step( ITEM_RHC_RATE, v, 1 );
		CHECK_NEAR( v, 5.0, 1e-12 );
		for (int i = 0; i < 200; i++) v = Step( ITEM_RHC_RATE, v, -1 );
		CHECK_NEAR( v, 0.05, 1e-12 );
	}
	CHECK( Step( ITEM_RHC_RATE, 0.77, 1 ) == 0.8 );// a value out of the grid goes to the grid
	CHECK( IsDefault( ITEM_RHC_RATE, 0.75 ) );
	CHECK( !IsDefault( ITEM_RHC_RATE, 0.8 ) );

	// the choice of the key: circular in both directions, with the names
	CHECK( FREE_MOVE_KEY_COUNT == 6 );
	CHECK_NEAR( ITEMS[VC_FREE_MOVE_KEY].max, FREE_MOVE_KEY_COUNT - 1, 1e-12 );
	CHECK_NEAR( Step( VC_FREE_MOVE_KEY, 0.0, 1 ), 1.0, 1e-12 );
	CHECK_NEAR( Step( VC_FREE_MOVE_KEY, FREE_MOVE_KEY_COUNT - 1, 1 ), 0.0, 1e-12 );
	CHECK_NEAR( Step( VC_FREE_MOVE_KEY, 0.0, -1 ), FREE_MOVE_KEY_COUNT - 1, 1e-12 );
	CHECK_NEAR( Clamp( VC_FREE_MOVE_KEY, 9.0 ), FREE_MOVE_KEY_COUNT - 1, 1e-12 );
	// the keys are different and are not the ones of the THC (arrows, Ins and Del without Ctrl are used, but Ctrl+Ins and Ctrl+Del are free)
	for (int c = 0; c < FREE_MOVE_KEY_COUNT; c++)
	{
		CHECK( freemove::ToggleKey( c ) != 0 );
		for (int d = c + 1; d < FREE_MOVE_KEY_COUNT; d++) CHECK( freemove::ToggleKey( c ) != freemove::ToggleKey( d ) );
		CHECK( freemove::ToggleKey( c ) != OAPI_KEY_M );// that one is Orbiter's map
	}
	CHECK( freemove::ToggleKey( 99 ) == 0 );

	// text
	char buf[32];
	FormatValue( CABIN_LIGHTING, 1.0, buf, sizeof( buf ) );
	CHECK( std::string( buf ) == "ON" );
	FormatValue( CABIN_LIGHTING, 0.0, buf, sizeof( buf ) );
	CHECK( std::string( buf ) == "OFF" );
	FormatValue( POSITION_LABEL_TIME, 3.0, buf, sizeof( buf ) );
	CHECK( std::string( buf ) == "3" );
	FormatValue( ITEM_RHC_RATE, 0.75, buf, sizeof( buf ) );
	CHECK( std::string( buf ) == "0.75" );

	// the list of the MFD
	{
		Editor e;
		CHECK( e.Cursor() == 0 );
		CHECK( !e.IsDirty() );
		for (int i = 0; i < COUNT; i++) CHECK_NEAR( e.Value( i ), ITEMS[i].def, 1e-12 );
		int lastMain = 0;
		for (int i = 0; i < COUNT; i++) lastMain = !IsRealismGroup( ITEMS[i].group ) ? i : lastMain;
		e.Move( -1 );// circular, the options of the page REALISM are not in this list
		CHECK( e.Cursor() == lastMain );
		e.Move( 1 );
		CHECK( e.Cursor() == 0 );
		for (int i = 0; i < e.Lines(); i++) e.Move( 1 );
		CHECK( e.Cursor() == 0 );
		CHECK( e.Lines() + [&]() { Editor r; r.SetRealism( true ); return r.Lines(); }() == COUNT );

		// change and reset of an option (RMS_REACTION is on the page REALISM)
		e.SetRealism( true );
		CHECK( ITEMS[e.Cursor()].group >= FIRST_REALISM_GROUP );
		while (e.Cursor() != RMS_REACTION) e.Move( 1 );
		CHECK( e.Change( 1 ) );
		CHECK_NEAR( e.Value( RMS_REACTION ), 1.0, 1e-12 );
		CHECK( e.IsDirty() );
		e.MarkSaved();
		CHECK( !e.IsDirty() );
		CHECK( e.ResetItem() );
		CHECK_NEAR( e.Value( RMS_REACTION ), 0.0, 1e-12 );
		CHECK( e.IsDirty() );
		CHECK( !e.ResetItem() );// it is already the default
		e.SetRealism( false );
		// a float at the limit does not change, and does not make the list dirty
		e.MarkSaved();
		while (e.Cursor() != POSITION_LABEL_TIME) e.Move( 1 );
		for (int i = 0; i < 70; i++) e.Change( 1 );
		CHECK_NEAR( e.Value( POSITION_LABEL_TIME ), 60.0, 1e-12 );
		e.MarkSaved();
		CHECK( !e.Change( 1 ) );
		CHECK( !e.IsDirty() );

		// all the defaults
		CHECK( e.ResetAll() );
		e.SetRealism( true );
		e.ResetAll();
		e.SetRealism( false );
		for (int i = 0; i < COUNT; i++) CHECK_NEAR( e.Value( i ), ITEMS[i].def, 1e-12 );
		CHECK( !e.ResetAll() );

		// values from the options (limited to the range)
		double v[COUNT];
		for (int i = 0; i < COUNT; i++) v[i] = 1000.0;
		e.SetValues( v );
		for (int i = 0; i < COUNT; i++) CHECK_NEAR( e.Value( i ), ITEMS[i].max, 1e-12 );
		CHECK( !e.IsDirty() );

		// windows: the selected line is always shown
		for (int view = 0; view < 2; view++)
		{
			for (int rows = 1; rows <= (COUNT + 3); rows++)
			{
				Editor w;
				w.SetRealism( view == 1 );
				const int n = w.Lines();
				for (int c = 0; c < n; c++)
				{
					const int first = w.FirstRow( rows );
					CHECK( first >= 0 );
					CHECK( (rows >= n) ? (first == 0) : ((first + rows) <= n) );
					// the position of the selected line in the list
					int pos = 0;
					while (w.IndexAt( pos ) != w.Cursor()) pos++;
					CHECK( (pos >= first) && (pos < (first + ((rows < n) ? rows : n))) );
					w.Move( 1 );
				}
			}
		}
	}

	// groups
	{
		Editor e;
		const int g0 = ITEMS[e.Cursor()].group;
		e.MoveGroup( 1 );
		CHECK( ITEMS[e.Cursor()].group != g0 );
		CHECK( (e.Cursor() == 0) || (ITEMS[e.Cursor() - 1].group != ITEMS[e.Cursor()].group) );// the first line of the group
		const int g1 = ITEMS[e.Cursor()].group;
		e.Move( 1 );
		e.MoveGroup( -1 );// to the first of the group
		CHECK( ITEMS[e.Cursor()].group == g1 );
		CHECK( (e.Cursor() == 0) || (ITEMS[e.Cursor() - 1].group != g1) );
		e.MoveGroup( -1 );// to the previous group
		CHECK( ITEMS[e.Cursor()].group == g0 );
		// going forward through all the groups comes back to the first
		Editor c;
		int groups = 1;
		for (int i = 1; i < COUNT; i++) groups += ((ITEMS[i].group != ITEMS[i - 1].group) && !IsRealismGroup( ITEMS[i].group )) ? 1 : 0;
		for (int i = 0; i < groups; i++) c.MoveGroup( 1 );
		CHECK( c.Cursor() == 0 );
		// the same on the page REALISM
		Editor r;
		r.SetRealism( true );
		const int r0 = r.Cursor();
		int rgroups = 0;
		for (int i = 1; i < COUNT; i++) rgroups += ((ITEMS[i].group != ITEMS[i - 1].group) && IsRealismGroup( ITEMS[i].group )) ? 1 : 0;
		CHECK( rgroups == (GROUP_COUNT - FIRST_REALISM_GROUP) );
		for (int i = 0; i < rgroups; i++) r.MoveGroup( 1 );
		CHECK( r.Cursor() == r0 );
		CHECK( FindKey( "HydraulicTolerances" ) == HYDRAULIC_TOLERANCES );
		CHECK( FindKey( "RCSNoise" ) == RCS_NOISE );
		CHECK( IsRealismGroup( ITEMS[HYDRAULIC_NOISE].group ) && IsRealismGroup( ITEMS[TOLERANCE_SCALE].group ) );
		CHECK( !IsRealismGroup( ITEMS[AUTO_ACTION_LANDING_GEAR].group ) );
	}

	// rows of the page of the failures: 3 systems with 6 kinds each
	CHECK( FAIL_ROWS == 18 );
	for (int row = 0; row < FAIL_ROWS; row++)
	{
		CHECK( (FailSystem( row ) >= 1) && (FailSystem( row ) <= FAIL_SYSTEMS) );
		CHECK( (FailKind( row ) >= 0) && (FailKind( row ) < FAIL_KINDS) );
		CHECK( (((FailSystem( row ) - 1) * FAIL_KINDS) + FailKind( row )) == row );
	}
	// pages of the MFD: circular in both directions
	{
		int p = PAGE_SETTINGS;
		for (int i = 0; i < PAGE_COUNT; i++) p = NextPage( p, 1 );
		CHECK( p == PAGE_SETTINGS );
		CHECK( NextPage( PAGE_SETTINGS, -1 ) == (PAGE_COUNT - 1) );
		CHECK( NextPage( PAGE_COUNT - 1, 1 ) == PAGE_SETTINGS );
	}

	// the options of the file of the repository agree with the table: the same keys and the same defaults
	if ((root != NULL) && (root[0] != 0))
	{
		const std::string path = std::string( root ) + "/Config/Vessels/SSV_OV.cfg";
		std::ifstream f( path );
		CHECK( f.is_open() );
		bool found[COUNT];
		for (int i = 0; i < COUNT; i++) found[i] = false;
		std::string line;
		while (f.is_open() && std::getline( f, line ))
		{
			if (line.empty() || (line[0] == ';')) continue;
			const size_t eq = line.find( '=' );
			if (eq == std::string::npos) continue;
			std::string key = line.substr( 0, eq );
			std::string val = line.substr( eq + 1 );
			while (!key.empty() && (key.back() == ' ')) key.pop_back();
			while (!val.empty() && ((val[0] == ' ') || (val[0] == '\t'))) val.erase( 0, 1 );
			while (!val.empty() && ((val.back() == ' ') || (val.back() == '\r'))) val.pop_back();
			if ((key == "ClassName") || (key == "Module")) continue;
			const int i = FindKey( key.c_str() );
			CHECK( i >= 0 );// every option of the file is in the table
			if (i < 0)
			{
				printf( "option %s of SSV_OV.cfg is not in the table\n", key.c_str() );
				continue;
			}
			found[i] = true;
			double v;
			if (ITEMS[i].kind == KIND_BOOL) v = (_stricmp( val.c_str(), "TRUE" ) == 0) ? 1.0 : 0.0;
			else v = atof( val.c_str() );
			CHECK_NEAR( v, ITEMS[i].def, 1e-9 );// the default of the table is the one of the file
			if (fabs( v - ITEMS[i].def ) > 1e-9) printf( "the default of %s differs in SSV_OV.cfg\n", key.c_str() );
		}
		for (int i = 0; i < COUNT; i++)
		{
			CHECK( found[i] );// every option of the table is in the file
			if (!found[i]) printf( "option %s is not in SSV_OV.cfg\n", ITEMS[i].key );
		}
	}
}

// heating and cooling of the hydraulic fluid and of the lube oil, water spray boiler, failures from overheating
static hydmodel::Input hyd_input( double speed, double load, int controller, bool n2 )
{
	hydmodel::Input in;
	in.speed = speed;
	in.pumpNorm = true;
	in.load = load;
	in.ambient = hydmodel::AMBIENT;
	in.powered = true;
	in.controller = controller;
	in.n2Open = n2;
	return in;
}

// advances the state with steps of a second; returns the time [s] until the condition is true (or the limit)
template <class Cond>
static double hyd_run( hydmodel::State& s, const hydmodel::Input& in, double limit, Cond cond )
{
	double t = 0.0;
	while (t < limit)
	{
		hydmodel::Step( s, in, 1.0 );
		t += 1.0;
		if (cond( s )) break;
	}
	return t;
}

static void test_hyd_model( void )
{
	using namespace hydmodel;

	// the numbers of the manual
	CHECK_NEAR( OIL_SETPOINT, 250.0, 1e-12 );
	CHECK_NEAR( HYD_SETPOINT, 208.0, 1e-12 );
	CHECK_NEAR( HYD_THROUGH, 210.0, 1e-12 );
	CHECK_NEAR( HYD_BYPASS, 190.0, 1e-12 );
	CHECK_NEAR( WATER_TANK, 142.0, 1e-12 );
	CHECK_NEAR( OIL_LIMIT, 290.0, 1e-12 );
	CHECK_NEAR( HYD_CAUTION, 230.0, 1e-12 );

	// the initial state
	{
		const State s = InitialState();
		CHECK_NEAR( s.hyd, AMBIENT, 1e-12 );
		CHECK_NEAR( s.oil, AMBIENT, 1e-12 );
		CHECK_NEAR( s.water, WATER_TANK, 1e-12 );
		CHECK_NEAR( s.hydQty, QTY_INITIAL, 1e-12 );
		CHECK( !s.seized );
		CHECK( HydraulicsOk( s ) );
		CHECK( !HydCaution( s ) );
		CHECK( !OilCaution( s ) );
	}

	// the commands of the controller
	CHECK_NEAR( HydSprayCommand( 200.0 ), 0.0, 1e-12 );
	CHECK_NEAR( HydSprayCommand( 208.0 ), 0.0, 1e-12 );
	CHECK_NEAR( HydSprayCommand( 211.0 ), 0.5, 1e-12 );
	CHECK_NEAR( HydSprayCommand( 230.0 ), 1.0, 1e-12 );
	CHECK_NEAR( OilSprayCommand( 240.0 ), 0.0, 1e-12 );
	CHECK_NEAR( OilSprayCommand( 254.0 ), 0.5, 1e-12 );
	CHECK_NEAR( OilSprayCommand( 300.0 ), 1.0, 1e-12 );
	// the bypass valve: hysteresis
	CHECK( !BypassLogic( false, 200.0 ) );
	CHECK( BypassLogic( false, 210.0 ) );
	CHECK( BypassLogic( true, 200.0 ) );// it stays through the boiler between 190 and 210
	CHECK( !BypassLogic( true, 190.0 ) );
	CHECK( !BypassLogic( false, 205.0 ) );
	// the nitrogen
	CHECK_NEAR( N2Effect( 1.0, true ), 1.0, 1e-12 );
	CHECK_NEAR( N2Effect( 0.15, true ), 0.5, 1e-12 );
	CHECK_NEAR( N2Effect( 0.0, true ), 0.0, 1e-12 );
	CHECK_NEAR( N2Effect( 1.0, false ), 0.0, 1e-12 );
	// the controller
	{
		State s = InitialState();
		Input in = hyd_input( 1.0, 0.5, 1, true );
		CHECK( ControllerWorks( s, in ) );
		in.controller = 0;
		CHECK( !ControllerWorks( s, in ) );
		in.controller = 2;
		CHECK( ControllerWorks( s, in ) );
		s.ctrlFail[1] = true;
		CHECK( !ControllerWorks( s, in ) );
		in.controller = 1;
		CHECK( ControllerWorks( s, in ) );
		in.powered = false;
		CHECK( !ControllerWorks( s, in ) );
	}
	// the units of the sensors
	CHECK_NEAR( TemperatureToVolts( 250.0 ), 2.5, 1e-12 );
	CHECK_NEAR( TemperatureToVolts( 900.0 ), 5.0, 1e-12 );
	CHECK_NEAR( TemperatureToVolts( -5.0 ), 0.0, 1e-12 );
	CHECK_NEAR( VoltsToTemperature( TemperatureToVolts( 213.0 ) ), 213.0, 1e-9 );
	// the C&W: the table of its limits has 2.9 V (290 F, 100 F per volt) for the lube oil and 4.2 V for the hydraulic fluid (230 F)
	CHECK_NEAR( TemperatureToVolts( OIL_LIMIT ), 2.9, 1e-12 );
	CHECK_NEAR( HydTemperatureToCwVolts( HYD_CAUTION ), 4.2, 1e-12 );
	CHECK( HydTemperatureToCwVolts( 229.0 ) < 4.2 );
	CHECK( HydTemperatureToCwVolts( 231.0 ) > 4.2 );
	CHECK_NEAR( HydTemperatureToCwVolts( 1000.0 ), 5.0, 1e-12 );
	CHECK_NEAR( HydTemperatureToCwVolts( -5.0 ), 0.0, 1e-12 );
	// load
	CHECK_NEAR( LoadFromFlight( 0.0, false ), 0.25, 1e-12 );
	CHECK_NEAR( LoadFromFlight( 3000.0, false ), 1.0, 1e-12 );
	CHECK_NEAR( LoadFromFlight( 30000.0, false ), 1.0, 1e-12 );
	CHECK_NEAR( LoadFromFlight( 0.0, true ), 0.7, 1e-12 );// the gimbals of the engines

	// a stopped system goes to the ambient temperature
	{
		State s = InitialState();
		s.hyd = 200.0;
		s.oil = 250.0;
		Input in = hyd_input( 0.0, 0.3, 1, true );
		for (int i = 0; i < 20000; i++) Step( s, in, 1.0 );
		CHECK_NEAR( s.hyd, AMBIENT, 1.0 );
		CHECK_NEAR( s.oil, AMBIENT, 1.0 );
		CHECK_NEAR( s.water, WATER_TANK, 1e-9 );// no spray: the temperatures are below the set points
	}

	// nominal run of an APU with the boiler: the temperatures stay at the set points, and the water lasts
	{
		State s = InitialState();
		const Input in = hyd_input( 1.0, 0.8, 1, true );
		const double tOil250 = hyd_run( s, in, 3600.0, []( const State& st ) {return st.oil >= OIL_SETPOINT;} );
		CHECK( (tOil250 > 600.0) && (tOil250 < 1200.0) );// 10 to 20 minutes, as in the ascent: the boiler starts to spray in the first minutes of flight
		for (int i = 0; i < 2400; i++) Step( s, in, 1.0 );// 40 more minutes
		CHECK( (s.oil > 245.0) && (s.oil < 262.0) );
		CHECK( (s.hyd > 195.0) && (s.hyd < 228.0) );
		CHECK( !HydCaution( s ) );
		CHECK( !OilCaution( s ) );
		CHECK( s.water > 0.0 );// there is water for more than an hour
		CHECK( s.water < WATER_TANK );
		CHECK( !s.seized );
		CHECK_NEAR( s.hydDamage, 0.0, 1e-12 );
		CHECK_NEAR( s.hydQty, QTY_INITIAL, 1e-12 );
		// the spray works with the lube oil (the lube oil needs more) and the water used is in the order of the manual
		const double used = WATER_TANK - s.water;
		CHECK( (used > 20.0) && (used < 140.0) );
	}

	// nothing cools: the lube oil gets to the limit in about 3 minutes from the operating temperature, and the bearings seize
	{
		State s = InitialState();
		s.oil = OIL_SETPOINT;
		s.hyd = 150.0;
		const Input in = hyd_input( 1.0, 0.5, 0, true );// no controller
		const double t290 = hyd_run( s, in, 3600.0, []( const State& st ) {return st.oil > OIL_LIMIT;} );
		CHECK( (t290 > 120.0) && (t290 < 240.0) );
		CHECK( OilCaution( s ) );
		CHECK( !s.seized );
		const double tSeize = hyd_run( s, in, 3600.0, []( const State& st ) {return st.seized;} );
		CHECK( (tSeize > 50.0) && (tSeize < 70.0) );// a minute above the limit
		CHECK( ((t290 + tSeize) > 120.0) && ((t290 + tSeize) < 300.0) );// 2 to 5 minutes from the operating temperature, as in the manual
		CHECK_NEAR( s.water, WATER_TANK, 1e-9 );// no spray
	}

	// the lube oil does not stay above the limit for the seizure if it is cooled in time (the controller is changed)
	{
		State s = InitialState();
		s.oil = OIL_SETPOINT;
		s.hyd = 150.0;
		s.ctrlFail[0] = true;// the controller A failed
		Input in = hyd_input( 1.0, 0.5, 1, true );// A selected
		hyd_run( s, in, 3600.0, []( const State& st ) {return st.oil > 270.0;} );
		CHECK( s.oil > 270.0 );
		CHECK( !s.seized );
		in.controller = 2;// the crew selects B
		for (int i = 0; i < 600; i++) Step( s, in, 1.0 );
		CHECK( (s.oil > 245.0) && (s.oil < 262.0) );// back to the set point
		CHECK( !s.seized );
		CHECK( s.oilOver < OIL_SEIZE_TIME );
		CHECK( s.water < WATER_TANK );
	}

	// failures of the boiler
	{
		// ice in the spray valve of the lube oil
		State s = InitialState();
		s.oil = OIL_SETPOINT;
		s.iceOil = true;
		const Input in = hyd_input( 1.0, 0.5, 1, true );
		hyd_run( s, in, 3600.0, []( const State& st ) {return st.oil > OIL_LIMIT;} );
		CHECK( s.oil > OIL_LIMIT );
		CHECK_NEAR( s.oilDuty, 0.0, 1e-12 );
	}
	{
		// the nitrogen supply is closed: no spray
		State s = InitialState();
		s.oil = OIL_SETPOINT;
		const Input in = hyd_input( 1.0, 0.5, 1, false );
		hyd_run( s, in, 3600.0, []( const State& st ) {return st.oil > OIL_LIMIT;} );
		CHECK( s.oil > OIL_LIMIT );
	}
	{
		// leak of the nitrogen: the spray goes down and it stops
		State s = InitialState();
		s.oil = OIL_SETPOINT;
		s.n2Leak = 1.0 / 900.0;
		const Input in = hyd_input( 1.0, 0.5, 1, true );
		for (int i = 0; i < 600; i++) Step( s, in, 1.0 );
		CHECK( (s.n2 > 0.0) && (s.n2 < 1.0) );
		CHECK( !s.seized );
		const double t = hyd_run( s, in, 7200.0, []( const State& st ) {return st.seized;} );
		CHECK( t < 7200.0 );// in the end the lube oil gets too hot
		CHECK_NEAR( s.n2, 0.0, 1e-9 );
	}
	{
		// no water left
		State s = InitialState();
		s.oil = OIL_SETPOINT;
		s.water = 0.5;
		const Input in = hyd_input( 1.0, 0.5, 1, true );
		hyd_run( s, in, 3600.0, []( const State& st ) {return st.oil > OIL_LIMIT;} );
		CHECK( s.oil > OIL_LIMIT );
		CHECK_NEAR( s.water, 0.0, 1e-12 );
	}

	// the hydraulic fluid: bypass valve and spray
	{
		State s = InitialState();
		const Input in = hyd_input( 1.0, 0.8, 1, true );
		bool through = false;
		bool never = true;
		for (int i = 0; i < 4800; i++)
		{
			Step( s, in, 1.0 );
			if (s.hyd < HYD_BYPASS) CHECK( !s.through );// below 190 F the fluid goes around the boiler
			if (s.through && (s.hyd > HYD_BYPASS)) through = true;
			if (s.hyd > 232.0) never = false;
		}
		CHECK( through );// it was sent through the boiler
		CHECK( never );
		CHECK( (s.hyd > 195.0) && (s.hyd < 225.0) );
	}

	// the heat of the pump at low pressure is less
	{
		Input hi = hyd_input( 1.0, 1.0, 0, true );
		Input lo = hi;
		lo.pumpNorm = false;
		CHECK( HydSteadyNoCooling( lo ) < HydSteadyNoCooling( hi ) );
		CHECK( HydSteadyNoCooling( hi ) > HYD_CAUTION );// at a high load, without cooling, the fluid is in caution
		Input idle = hyd_input( 1.0, 0.25, 0, true );
		CHECK( HydSteadyNoCooling( idle ) < HYD_CAUTION );
		Input stopped = hyd_input( 0.0, 1.0, 0, true );
		CHECK_NEAR( HydSteadyNoCooling( stopped ), AMBIENT, 1e-12 );
	}

	// no cooling of the hydraulic fluid at the highest load: caution at 230 F, and later the seals degrade, the system leaks and loses the pressure
	{
		State s = InitialState();
		s.hyd = 200.0;
		const Input in = hyd_input( 1.0, 1.0, 0, true );
		const double tCaution = hyd_run( s, in, 36000.0, []( const State& st ) {return HydCaution( st );} );
		CHECK( tCaution < 36000.0 );
		CHECK_NEAR( s.hydDamage, 0.0, 1e-12 );// there is no damage below 250 F
		CHECK( HydraulicsOk( s ) );
		hyd_run( s, in, 36000.0, []( const State& st ) {return st.hyd > HYD_SEAL_LIMIT + 1.0;} );
		CHECK( s.hyd > HYD_SEAL_LIMIT );
		const double tLoss = hyd_run( s, in, 100000.0, []( const State& st ) {return !HydraulicsOk( st );} );
		CHECK( tLoss < 100000.0 );
		CHECK( s.hydDamage > 0.0 );
		CHECK( s.hydQty < HYD_QTY_MIN_OK + 1e-3 );
		// the APU does not go on with a leak in the hydraulic system if the boiler works: with the cooling nothing of this happens
		State t = InitialState();
		t.hyd = 200.0;
		const Input good = hyd_input( 1.0, 1.0, 1, true );
		for (int i = 0; i < 3000; i++) Step( t, good, 1.0 );
		CHECK_NEAR( t.hydDamage, 0.0, 1e-12 );
		CHECK( HydraulicsOk( t ) );
		CHECK( t.hyd < HYD_CAUTION );
	}

	// leak of the hydraulic system (failure)
	{
		State s = InitialState();
		s.hydLeak = 1.0 / 900.0;
		const Input in = hyd_input( 0.0, 0.0, 0, true );
		const double t = hyd_run( s, in, 3600.0, []( const State& st ) {return !HydraulicsOk( st );} );
		CHECK( std::fabs( t - ((QTY_INITIAL - HYD_QTY_MIN_OK) * 900.0) ) < 5.0 );// what is above the minimum of the reservoir, in 15 minutes for the whole reservoir
	}

	// time acceleration: a long step gives (almost) what the short steps give
	{
		State a = InitialState();
		State b = InitialState();
		const Input in = hyd_input( 1.0, 0.8, 1, true );
		for (int i = 0; i < 300; i++) Step( a, in, 1.0 );
		for (int i = 0; i < 60; i++) Step( b, in, 5.0 );
		CHECK_NEAR( a.oil, b.oil, 2.0 );
		CHECK_NEAR( a.hyd, b.hyd, 2.0 );
	}
	// no step without time
	{
		State s = InitialState();
		s.oil = 123.0;
		Step( s, hyd_input( 1.0, 1.0, 1, true ), 0.0 );
		CHECK_NEAR( s.oil, 123.0, 1e-12 );
		Step( s, hyd_input( 1.0, 1.0, 1, true ), -1.0 );
		CHECK_NEAR( s.oil, 123.0, 1e-12 );
	}
}

// kinematics of the arm
static double kin_frand( double a, double b )
{
	return a + ((b - a) * (rand() / (double)RAND_MAX));
}

static void test_rms_kin( void )
{
	using namespace rmskin;

	// the arm stowed (all the joints at zero): the same pose that the RMS has at the start
	{
		const double q[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
		const Pose p = Forward( q );
		CHECK_VEC( p.posEE, EE_POS, 1e-9 );
		CHECK_VEC( p.dirEE, _V( 0.0, 0.0, -1.0 ), 1e-9 );
		CHECK_VEC( p.rotEE, EE_ROT, 1e-9 );
		const IKPose ik = ForwardIK( q );
		CHECK_VEC( ik.pos, _V( SP_JOINT.z - EE_POS.z, 0.0, 0.0 ), 1e-9 );
		CHECK_VEC( ik.dir, _V( 1.0, 0.0, 0.0 ), 1e-9 );
		CHECK_VEC( ik.rot, _V( 0.0, 0.0, 1.0 ), 1e-9 );
		// (the stowed pose is a pose of the cradle: the inverse kinematics of the booms in a plane does not give the zero angles, as it was)
	}

	// the dimensions of the arm
	CHECK_NEAR( SP_EP_DIST, 6.7, 0.5 );// the upper boom is about 6.4 m
	CHECK_NEAR( EP_WP_DIST, 7.1, 0.5 );// and the lower boom about 7 m
	// a straight arm reaches 15 m from the shoulder
	{
		const double zero[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
		CHECK_NEAR( length( ForwardIK( zero ).pos ), 15.316, 0.01 );
	}

	// the rotation of a joint moves the tip in a circle about its axis; the shoulder yaw keeps the distance to the shoulder
	{
		double q[6] = {0.0, 20.0, -30.0, 10.0, 5.0, 0.0};
		const double d0 = length( Forward( q ).posEE - SP_JOINT );
		q[SHOULDER_YAW] = 45.0;
		CHECK_NEAR( length( Forward( q ).posEE - SP_JOINT ), d0, 1e-3 );
		// the wrist roll does not move the tip, and rotates the roll vector about the direction
		const Pose a = Forward( q );
		q[WRIST_ROLL] = 90.0;
		const Pose b = Forward( q );
		CHECK_VEC( a.posEE, b.posEE, 1e-9 );
		CHECK_VEC( a.dirEE, b.dirEE, 1e-9 );
		CHECK_NEAR( dotp( a.rotEE, b.rotEE ), 0.0, 1e-6 );// perpendicular
	}

	// forward and inverse: a pose from random joints is reached again by the inverse kinematics (the pose, not the angles, as the same pose can
	// have different angles)
	int ok = 0;
	for (int i = 0; i < 400; i++)
	{
		const double q[6] = {kin_frand( -80.0, 80.0 ), kin_frand( 10.0, 100.0 ), kin_frand( -140.0, -20.0 ), kin_frand( -70.0, 70.0 ), kin_frand( -60.0, 60.0 ), kin_frand( -150.0, 150.0 )};
		const IKPose ik = ForwardIK( q );
		double a[6];
		if (!Inverse( ik.pos, ik.dir, ik.rot, q, a )) continue;
		ok++;
		const IKPose back = ForwardIK( a );
		CHECK_VEC( back.pos, ik.pos, 2e-3 );
		CHECK_VEC( back.dir, ik.dir, 2e-3 );
		CHECK_VEC( back.rot, ik.rot, 2e-3 );
	}
	CHECK( ok > 150 );// most of the poses of random joints are reachable by the inverse kinematics

	// the inverse kinematics of a point that is too far fails
	{
		const double q[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
		double a[6];
		CHECK( !Inverse( _V( 30.0, 0.0, 0.0 ), _V( 1.0, 0.0, 0.0 ), _V( 0.0, 0.0, 1.0 ), q, a ) );
	}
}

static pdrs::Input pdrs_input( const double q[6], int mode )
{
	pdrs::Input in;
	memset( &in, 0, sizeof( in ) );
	in.dt = 0.08;
	in.selected = true;
	in.powerPrimary = true;
	in.powered = true;
	in.modeSwitch = mode;
	in.jointSwitch = -1;
	in.armFree = true;
	in.rateCoarse = true;
	in.massEffect = false;
	in.porOffset = _V( 0.0, 0.0, 0.0 );
	for (int i = 0; i < 3; i++) in.payloadAxes[i] = _V( 0.0, 0.0, 0.0 );
	for (int i = 0; i < 6; i++) in.joint[i] = q[i];
	return in;
}

// the lines of the scenario with the items of SPEC 94 and the overrides of DISP 95: what is written is read back, a line that is not complete changes nothing
// the Xo of a PLID: the positions of the bay, and -1 for the ones that are not (the gaps, 0 = none, and the ones outside of the table, which the missions can name by mistake)
static void test_plid_xo_is_checked( void )
{
	CHECK_NEAR( PlidXo( PLID_Xo_base ), 608.80, 1.0e-9 );// the first position of the bay 1
	CHECK_NEAR( PlidXo( 161 ), -1.0, 0.0 );// a gap of the table
	CHECK_NEAR( PlidXo( 0 ), -1.0, 0.0 );
	CHECK_NEAR( PlidXo( -5 ), -1.0, 0.0 );
	CHECK_NEAR( PlidXo( PLID_Xo_base - 1 ), -1.0, 0.0 );
	const int count = static_cast<int>(sizeof( PLID_Xo ) / sizeof( PLID_Xo[0] ));
	CHECK( PlidXo( PLID_Xo_base + count - 1 ) > 0.0 );// the last one of the table
	CHECK_NEAR( PlidXo( PLID_Xo_base + count ), -1.0, 0.0 );
	CHECK_NEAR( PlidXo( 1000000 ), -1.0, 0.0 );
	// the positions grow with the PLID (where the table has one)
	double last = 0.0;
	for (int i = 0; i < count; i++)
	{
		const double xo = PlidXo( PLID_Xo_base + i );
		if (xo < 0.0) continue;
		CHECK( xo > last );
		last = xo;
	}
}

static void test_pdrs_scenario_lines( void )
{
	// the defaults of the software and of the arm are the same (one function)
	{
		pdrs::Logic logic;
		const pdrs::Control d = pdrs::DefaultControl();
		CHECK( pdrs::FormatSpec94( logic.GetControl() ) == pdrs::FormatSpec94( d ) );
		CHECK( pdrs::FormatDisp95( logic.GetOverride() ) == pdrs::FormatDisp95( pdrs::DefaultOverride() ) );
		CHECK( d.softstop_ena && d.autobrake_ena && d.posenc_ena && d.pohs_ena );
		CHECK( !d.endpos_valid[0] && !d.endatt_valid[2] );
	}
	// SPEC 94
	{
		pdrs::Control c = pdrs::DefaultControl();
		c.softstop_ena = false;
		c.autobrake_ena = false;
		c.posenc_ena = true;
		c.pohs_ena = false;
		c.autoseq[0] = 7;
		c.autoseq[3] = 19;
		c.wrrange = 2;
		c.orbldref = 2;
		c.endpos_valid[1] = true;
		c.endpos[1] = -123.456;
		c.endatt_valid[2] = true;
		c.endatt[2] = 359.5;
		const std::string line = pdrs::FormatSpec94( c );
		pdrs::Control r = pdrs::DefaultControl();
		CHECK( pdrs::ParseSpec94( line.c_str(), r ) );
		CHECK( !r.softstop_ena && !r.autobrake_ena && r.posenc_ena && !r.pohs_ena );
		CHECK( (r.autoseq[0] == 7) && (r.autoseq[1] == 2) && (r.autoseq[2] == 3) && (r.autoseq[3] == 19) );
		CHECK( (r.wrrange == 2) && (r.orbldref == 2) );
		CHECK( !r.endpos_valid[0] && r.endpos_valid[1] && !r.endpos_valid[2] );
		CHECK_NEAR( r.endpos[1], -123.456, 1e-9 );
		CHECK( !r.endatt_valid[0] && !r.endatt_valid[1] && r.endatt_valid[2] );
		CHECK_NEAR( r.endatt[2], 359.5, 1e-9 );
		CHECK( pdrs::FormatSpec94( r ) == line );
		// a line that is not complete, or with a bad value, changes nothing
		pdrs::Control u = pdrs::DefaultControl();
		const std::string before = pdrs::FormatSpec94( u );
		CHECK( !pdrs::ParseSpec94( "0 0 1 0 7 2 3 19 2", u ) );
		CHECK( !pdrs::ParseSpec94( "0 0 1 0 7 2 3 19 2 2 - - -", u ) );
		CHECK( !pdrs::ParseSpec94( "0 0 1 0 7 2 3 19 2 2 - x - - - -", u ) );
		CHECK( pdrs::FormatSpec94( u ) == before );
	}
	// DISP 95
	{
		pdrs::Override o = pdrs::DefaultOverride();
		o.mode_ena = true;
		o.mode = pdrs::MODE_ORB_LD;
		o.joint_ena = true;
		o.joint = rmskin::WRIST_YAW;
		o.rate_ena = true;
		o.rate_coarse = true;
		o.loaded_rate = true;
		o.hc_ena = true;
		const std::string line = pdrs::FormatDisp95( o );
		pdrs::Override r = pdrs::DefaultOverride();
		CHECK( pdrs::ParseDisp95( line.c_str(), r ) );
		CHECK( r.mode_ena && (r.mode == pdrs::MODE_ORB_LD) && r.joint_ena && (r.joint == rmskin::WRIST_YAW) );
		CHECK( r.rate_ena && r.rate_coarse && !r.auto_ena && !r.auto_proceed && r.loaded_rate && !r.stowed_ops && r.hc_ena );
		CHECK( pdrs::FormatDisp95( r ) == line );
		pdrs::Override u = pdrs::DefaultOverride();
		CHECK( !pdrs::ParseDisp95( "1 7 1", u ) );
		CHECK( pdrs::FormatDisp95( u ) == pdrs::FormatDisp95( pdrs::DefaultOverride() ) );
	}
	// the line is read into the data of the software itself (as the arm does with a logic that is already there)
	{
		pdrs::Logic logic;
		pdrs::Override o = pdrs::DefaultOverride();
		o.loaded_rate = true;
		CHECK( pdrs::ParseDisp95( pdrs::FormatDisp95( o ).c_str(), logic.GetOverride() ) );
		CHECK( logic.GetOverride().loaded_rate );
	}
}

static void test_pdrs_logic( void )
{
	// single joint drive: the commanded rate is the coarse rate of the joint, then the soft stop is reached
	{
		pdrs::Logic logic;
		double q[6] = {0.0, 10.0, -20.0, 0.0, 0.0, 0.0};
		pdrs::Output out;
		pdrs::Input in = pdrs_input( q, pdrs::MODE_SINGLE );
		in.jointSwitch = rmskin::SHOULDER_PITCH;
		in.directPlus = true;
		logic.Step( in, out );
		CHECK( logic.ModeIs( pdrs::MODE_SINGLE ) );
		CHECK_NEAR( out.rate[rmskin::SHOULDER_PITCH], pdrs::JOINT_COARSE_SPEED[rmskin::SHOULDER_PITCH], 1e-6 );
		CHECK_NEAR( out.rate[rmskin::ELBOW_PITCH], 0.0, 1e-9 );
		CHECK( !out.softStop );
	}

	// the mode of the switch is idle until ENTER is pushed
	{
		pdrs::Logic logic;
		double q[6] = {0.0, 10.0, -20.0, 0.0, 0.0, 0.0};
		pdrs::Output out;
		pdrs::Input in = pdrs_input( q, pdrs::MODE_SINGLE );
		logic.Step( in, out );
		in.modeSwitch = pdrs::MODE_END_EFF;
		logic.Step( in, out );
		CHECK( !logic.ModeIs( pdrs::MODE_END_EFF ) );
		in.enter = true;
		logic.Step( in, out );
		CHECK( logic.ModeIs( pdrs::MODE_END_EFF ) );
	}

	// NASA TD0385 3.2.1: stop at the enabled limit, idle, reenter SINGLE
	// to escape the stop, and reenable the stop on entering augmented mode.
	{
		pdrs::Logic logic;
		const int sp = rmskin::SHOULDER_PITCH;
		const double limit = rmskin::JOINT_SOFTSTOPS[1][sp];
		double q[6] = {0.0, limit - 0.01, -20.0, 0.0, 0.0, 0.0};
		pdrs::Output out;
		pdrs::Input in = pdrs_input( q, pdrs::MODE_SINGLE );
		in.jointSwitch = sp;
		logic.Step( in, out );
		CHECK( logic.ModeIs( pdrs::MODE_SINGLE ) );
		in.directPlus = true;
		logic.Step( in, out );
		CHECK( out.softStop && out.effMode == -1 );
		CHECK_NEAR( in.joint[sp] + out.rate[sp] * in.dt, limit, 1.0e-9 );
		in.joint[sp] = limit;
		in.directPlus = false;
		logic.Step( in, out );
		CHECK( out.softStop && out.effMode == -1 );
		in.enter = true;// same MODE position, new ENTER
		logic.Step( in, out );
		CHECK( logic.ModeIs( pdrs::MODE_SINGLE ) );
		CHECK( !out.softStop && !logic.GetControl().softstop_ena );
		in.enter = false;
		in.directMinus = true;
		logic.Step( in, out );
		CHECK( out.rate[sp] < 0.0 );
		in.directMinus = false;
		in.modeSwitch = pdrs::MODE_DIRECT;
		in.directPlus = true;
		logic.Step( in, out );
		CHECK( out.effMode == pdrs::MODE_DIRECT && out.softStop );
		CHECK( !logic.GetControl().softstop_ena );// DIRECT cue despite SINGLE's inhibited flag
		for (int i = 0; i < 6; i++) CHECK_NEAR( out.rate[i], 0.0, 1.0e-12 );// hardware drives the joint
		in.directPlus = false;
		in.modeSwitch = pdrs::MODE_END_EFF;
		in.enter = true;// still at the limit: no augmented entry
		logic.Step( in, out );
		CHECK( out.effMode == -1 );
		in.enter = false;
		logic.Step( in, out );
		in.joint[sp] = limit - 1.0;
		in.enter = true;
		logic.Step( in, out );
		CHECK( out.effMode == pdrs::MODE_END_EFF );
		CHECK( !out.softStop && logic.GetControl().softstop_ena );
	}

	// STS-8 cradled pose lies outside both pitch software limits. SINGLE
	// remains available after release and can drive each joint inside the envelope.
	{
		pdrs::Logic logic;
		double q[6] = {};
		pdrs::Output out;
		pdrs::Input in = pdrs_input( q, pdrs::MODE_END_EFF );
		logic.Step( in, out );
		CHECK( out.effMode == -1 && out.softStop );
		in.modeSwitch = pdrs::MODE_SINGLE;
		in.enter = true;
		logic.Step( in, out );
		CHECK( out.effMode == pdrs::MODE_SINGLE && !out.softStop );
		in.enter = false;
		in.jointSwitch = rmskin::SHOULDER_PITCH;
		in.directPlus = true;
		logic.Step( in, out );
		CHECK( out.rate[rmskin::SHOULDER_PITCH] > 0.0 );
		in.jointSwitch = rmskin::ELBOW_PITCH;
		in.directPlus = false;
		in.directMinus = true;
		logic.Step( in, out );
		CHECK( out.rate[rmskin::ELBOW_PITCH] < 0.0 );
	}

	// no power: no commands
	{
		pdrs::Logic logic;
		double q[6] = {0.0, 10.0, -20.0, 0.0, 0.0, 0.0};
		pdrs::Output out;
		pdrs::Input in = pdrs_input( q, pdrs::MODE_SINGLE );
		in.powered = false;
		in.jointSwitch = rmskin::SHOULDER_PITCH;
		in.directPlus = true;
		logic.Step( in, out );
		for (int i = 0; i < 6; i++) CHECK_NEAR( out.rate[i], 0.0, 1e-12 );
	}

	// closed loop: the software commands the rates, the arm integrates them
	{
		pdrs::Logic logic;
		double q[6] = {10.0, 30.0, -80.0, 20.0, 10.0, 0.0};
		pdrs::Output out;
		pdrs::Input in = pdrs_input( q, pdrs::MODE_ORB_UNL );
		logic.Step( in, out );// the mode is taken at the first cycle
		CHECK( logic.ModeIs( pdrs::MODE_ORB_UNL ) );
		VECTOR3 p0, p1;
		MATRIX3 a0;
		logic.GetEEState( p0, a0 );
		in.thc[0] = 5.0;// full deflection, coarse rate: 2 ft/s
		for (int i = 0; i < 50; i++)
		{
			for (int j = 0; j < 6; j++) in.joint[j] = q[j];
			logic.Step( in, out );
			for (int j = 0; j < 6; j++) q[j] += out.rate[j] * in.dt;
		}
		for (int j = 0; j < 6; j++) in.joint[j] = q[j];
		logic.Step( in, out );
		logic.GetEEState( p1, a0 );
		CHECK_NEAR( length( p1 - p0 ), 4.0 * 24.0, 10.0 );// 4 s at 24 in/s (a little less: the software slows the joints that would go too fast)

		// RATE HOLD keeps the rate with the hand controller in detent
		in.rateHoldPB = true;
		logic.Step( in, out );
		in.rateHoldPB = false;
		in.thc[0] = 0.0;
		CHECK( logic.IsRateHold() );
		logic.Step( in, out );
		CHECK( logic.IsRateHold() );
		CHECK( (fabs( out.rate[rmskin::ELBOW_PITCH] ) + fabs( out.rate[rmskin::SHOULDER_PITCH] )) > 0.0 );
	}

	// toward the edge of the workspace: no joint jumps or leaves its limits, the pose does not bend
	{
		const int dirs[3] = {0, 1, 2};
		for (int d = 0; d < 3; d++)
		{
			for (int sign = -1; sign <= 1; sign += 2)
			{
				pdrs::Logic logic;
				double q[6] = {10.0, 30.0, -80.0, 20.0, 10.0, 0.0};
				pdrs::Output out;
				pdrs::Input in = pdrs_input( q, pdrs::MODE_ORB_UNL );
				logic.Step( in, out );
				in.thc[dirs[d]] = 5.0 * sign;
				for (int i = 0; i < 600; i++)
				{
					for (int j = 0; j < 6; j++) in.joint[j] = q[j];
					logic.Step( in, out );
					for (int j = 0; j < 6; j++)
					{
						const double step = out.rate[j] * in.dt;
						CHECK( fabs( step ) <= (pdrs::JOINT_SOFTWARE_SPEED * in.dt) + 1e-3 );
						q[j] += step;
						CHECK( q[j] >= rmskin::JOINT_LIMITS[0][j] - 1e-6 );
						CHECK( q[j] <= rmskin::JOINT_LIMITS[1][j] + 1e-6 );
					}
				}
			}
		}
	}

	// OPR CMD: the arm goes to the entered position
	{
		pdrs::Logic logic;
		double q[6] = {10.0, 30.0, -80.0, 20.0, 10.0, 0.0};
		pdrs::Output out;
		pdrs::Input in = pdrs_input( q, pdrs::MODE_OPR_CMD );
		logic.Step( in, out );
		pdrs::Status st;
		logic.GetStatus( st );
		char buf[32];
		for (int i = 0; i < 3; i++)
		{
			sprintf_s( buf, "%.3f", st.pos[i] + ((i == 0) ? 10.0 : 0.0) );
			CHECK( logic.ItemInput( 18 + i, buf ) );
			sprintf_s( buf, "%.3f", st.att[i] );
			CHECK( logic.ItemInput( 21 + i, buf ) );
		}
		CHECK( logic.ItemInput( 25, "" ) );
		CHECK( logic.GetControl().cmdck == 1 );
		in.autoProceed = true;
		for (int i = 0; i < 2000; i++)
		{
			for (int j = 0; j < 6; j++) in.joint[j] = q[j];
			logic.Step( in, out );
			for (int j = 0; j < 6; j++) q[j] += out.rate[j] * in.dt;
			if (logic.GetAutoState() == pdrs::AUTO_IDLE && i > 2) break;
		}
		for (int j = 0; j < 6; j++) in.joint[j] = q[j];
		logic.Step( in, out );
		logic.GetStatus( st );
		for (int i = 0; i < 3; i++) CHECK_NEAR( st.pos[i], logic.GetControl().endpos[i], 0.5 );
		CHECK( logic.GetAutoState() == pdrs::AUTO_IDLE );
	}

	// FLY-PL and FLY-CAMR (items 32 and 33 of SPEC 94): only with ORB LD, CMD CK GOOD and PL ID equal to PL INIT ID; the axes of the attitude of the items 21 to 23, the opposite for FLY-CAMR
	{
		pdrs::Logic logic;
		double q[6] = {10.0, 30.0, -80.0, 20.0, 10.0, 0.0};
		pdrs::Output out;
		pdrs::Input in = pdrs_input( q, pdrs::MODE_OPR_CMD );
		logic.Step( in, out );
		CHECK( !logic.ItemInput( 33, "" ) );// not in ORB LD
		pdrs::Status st;
		logic.GetStatus( st );
		char buf[32];
		for (int i = 0; i < 3; i++)
		{
			sprintf_s( buf, "%.3f", st.pos[i] + ((i == 0) ? 10.0 : 0.0) );
			CHECK( logic.ItemInput( 18 + i, buf ) );
			sprintf_s( buf, "%.3f", st.att[i] );
			CHECK( logic.ItemInput( 21 + i, buf ) );
		}
		in.modeSwitch = pdrs::MODE_ORB_LD;
		in.enter = true;
		logic.Step( in, out );
		in.enter = false;
		CHECK( logic.ModeIs( pdrs::MODE_ORB_LD ) );
		CHECK( !logic.ItemInput( 33, "" ) );// no CMD CK
		CHECK( logic.ItemInput( 31, "" ) );// NORM is always legal
		CHECK( logic.ItemInput( 25, "" ) );
		CHECK( logic.GetControl().cmdck == 1 );

		// NORM: the Orbiter axes
		in.thc[0] = 5.0;
		in.rhc[2] = 5.0;
		logic.Step( in, out );
		logic.GetStatus( st );
		logic.Step( in, out );
		logic.GetStatus( st );
		CHECK_NEAR( st.trans_cmd[0], -2.0, 1e-6 );
		CHECK_NEAR( st.trans_cmd[1], 0.0, 1e-6 );
		CHECK_NEAR( st.trans_cmd[2], 0.0, 1e-6 );

		// FLY-PL: along the first axis of the frame of the items 21 to 23 (the status gives BACS: forward, starboard, down, as the arm does)
		VECTOR3 ax[3];
		RMSMath::FlyAxes( logic.GetControl().endatt, ax );
		CHECK( logic.ItemInput( 33, "" ) );
		logic.Step( in, out );
		pdrs::Status pl;
		logic.GetStatus( pl );
		logic.Step( in, out );
		logic.GetStatus( pl );
		CHECK_NEAR( pl.trans_cmd[0], -2.0 * ax[0].x, 1e-6 );
		CHECK_NEAR( pl.trans_cmd[1], -2.0 * ax[0].y, 1e-6 );
		CHECK_NEAR( pl.trans_cmd[2], 2.0 * ax[0].z, 1e-6 );

		// FLY-CAMR: the opposite, also for the rotation
		CHECK( logic.ItemInput( 32, "" ) );
		logic.Step( in, out );
		pdrs::Status cam;
		logic.GetStatus( cam );
		logic.Step( in, out );
		logic.GetStatus( cam );
		for (int i = 0; i < 3; i++)
		{
			CHECK_NEAR( cam.trans_cmd[i], -pl.trans_cmd[i], 1e-6 );
			CHECK_NEAR( cam.rot_cmd[i], -pl.rot_cmd[i], 1e-6 );
		}
		CHECK( (fabs( pl.rot_cmd[0] ) + fabs( pl.rot_cmd[1] ) + fabs( pl.rot_cmd[2] )) > 1.0 );

		// the items that are illegal while it is in use
		CHECK( !logic.ItemInput( 3, "1" ) );
		CHECK( !logic.ItemInput( 18, "100" ) );
		CHECK( !logic.ItemInput( 21, "10" ) );
		CHECK( !logic.ItemInput( 24, "1" ) );
		CHECK( !logic.ItemInput( 25, "" ) );
		CHECK( logic.ItemInput( 26, "4" ) );

		// leaving ORB LD ends it
		in.thc[0] = in.rhc[2] = 0.0;
		in.modeSwitch = pdrs::MODE_ORB_UNL;
		logic.Step( in, out );
		CHECK( logic.GetControl().orbldref == 0 );
		CHECK( logic.ItemInput( 18, "100" ) );
	}

	// AUTO BRAKE INH and AUTO BRAKE CK (items 10 and 27 of SPEC 94): the check is one command for the MCIU, the asterisk goes when the arm is free again
	{
		pdrs::Logic logic;
		double q[6] = {10.0, 30.0, -80.0, 20.0, 10.0, 0.0};
		pdrs::Output out;
		pdrs::Input in = pdrs_input( q, pdrs::MODE_ORB_UNL );
		logic.Step( in, out );
		CHECK( !out.autoBrakeCk );
		CHECK( logic.GetControl().autobrake_ena );
		CHECK( logic.ItemInput( 10, "" ) );
		CHECK( !logic.GetControl().autobrake_ena );
		CHECK( logic.ItemInput( 9, "" ) );
		CHECK( !logic.ItemInput( 27, "1" ) );
		CHECK( logic.ItemInput( 27, "" ) );
		CHECK( logic.GetControl().autobrakeck );
		logic.Step( in, out );
		CHECK( out.autoBrakeCk );
		logic.Step( in, out );
		CHECK( !out.autoBrakeCk );
		CHECK( logic.GetControl().autobrakeck );
		in.armFree = false;// the auto brakes are set
		logic.Step( in, out );
		CHECK( logic.GetControl().autobrakeck );
		in.armFree = true;// the BRAKES switch was cycled
		logic.Step( in, out );
		CHECK( !logic.GetControl().autobrakeck );
		CHECK( !out.autoBrakeCk );
	}

	// I/O OFF: the software does not command the arm
	{
		pdrs::Logic logic;
		double q[6] = {10.0, 30.0, -80.0, 20.0, 10.0, 0.0};
		pdrs::Output out;
		pdrs::Input in = pdrs_input( q, pdrs::MODE_ORB_UNL );
		in.thc[0] = 5.0;
		CHECK( logic.ItemInput( 6, "" ) );
		logic.Step( in, out );
		for (int i = 0; i < 6; i++) CHECK_NEAR( out.rate[i], 0.0, 1e-12 );
		CHECK( !logic.ModeIs( pdrs::MODE_ORB_UNL ) );
		CHECK( logic.ItemInput( 5, "" ) );
		logic.Step( in, out );
		logic.Step( in, out );
		CHECK( logic.ModeIs( pdrs::MODE_ORB_UNL ) );
		double sum = 0.0;
		for (int i = 0; i < 6; i++) sum += fabs( out.rate[i] );
		CHECK( sum > 0.0 );
	}

	// the frames of the bus
	{
		const double q[6] = {-123.4567, 12.3456, -99.9999, 150.0, -170.5, 300.25};
		pdrs::Input a = pdrs_input( q, pdrs::MODE_PL );
		a.jointSwitch = 4;
		a.enter = a.directMinus = a.rateHoldPB = a.safeSwitch = true;
		a.eeCapture = a.payload = a.massEffect = true;
		a.rhc[0] = 5.0; a.rhc[1] = -2.5; a.thc[2] = 0.123;
		a.payloadMass = 14500.55;
		a.porOffset = _V( 1.25, -0.5, 3.0 );
		a.payloadAxes[0] = _V( 1.0, 0.0, 0.0 );
		a.payloadAxes[1] = _V( 0.0, 0.6, 0.8 );
		a.payloadAxes[2] = _V( 0.0, -0.8, 0.6 );
		unsigned short frame[pdrs::FRAME_IN_WORDS];
		pdrs::PackInput( a, frame );
		pdrs::Input b;
		pdrs::UnpackInput( frame, b );
		CHECK( b.modeSwitch == pdrs::MODE_PL && b.jointSwitch == 4 );
		CHECK( b.enter && b.directMinus && !b.directPlus && b.rateHoldPB && b.safeSwitch && b.powered && b.armFree && b.selected );
		CHECK( b.eeCapture && !b.eeRigid && b.payload && b.massEffect );
		for (int i = 0; i < 6; i++) CHECK_NEAR( b.joint[i], q[i], 1e-4 );
		for (int i = 0; i < 3; i++) CHECK_NEAR( b.rhc[i], a.rhc[i], 2e-4 );
		CHECK_NEAR( b.thc[2], 0.123, 2e-4 );
		CHECK_NEAR( b.payloadMass, 14500.55, 0.01 );
		CHECK_VEC( b.porOffset, a.porOffset, 1e-5 );
		for (int i = 0; i < 3; i++) CHECK_VEC( b.payloadAxes[i], a.payloadAxes[i], 1e-6 );

		pdrs::Output o, p;
		for (int i = 0; i < 6; i++) o.rate[i] = (i - 2.5) * 1.2345;
		o.safingCancel = false; o.ready = true; o.inProg = false; o.softStop = true; o.rateMin = true; o.autoBrakeCk = true;
		o.effMode = pdrs::MODE_AUTO_3;
		unsigned short of[pdrs::FRAME_OUT_WORDS];
		pdrs::PackOutput( o, of );
		pdrs::UnpackOutput( of, p );
		for (int i = 0; i < 6; i++) CHECK_NEAR( p.rate[i], o.rate[i], 6e-4 );
		CHECK( !p.safingCancel && p.ready && !p.inProg && p.softStop && p.rateMin && p.autoBrakeCk && p.effMode == pdrs::MODE_AUTO_3 );
		o.effMode = -1;
		pdrs::PackOutput( o, of );
		pdrs::UnpackOutput( of, p );
		CHECK( p.effMode == -1 );

		// the MCIU: limits of the joints and of the rates, and no motion when the software does not answer
		double j[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
		const double r[6] = {1000.0, -1.0, 0.0, 0.0, 0.0, 0.0};
		pdrs::ApplyJointRates( r, false, 1.0, j );
		CHECK_NEAR( j[0], 0.0, 1e-12 );
		pdrs::ApplyJointRates( r, true, 1.0, j );
		CHECK_NEAR( j[0], pdrs::JOINT_MAX_SPEED[0], 1e-9 );
		CHECK_NEAR( j[1], -1.0, 1e-9 );
		for (int i = 0; i < 20; i++) pdrs::ApplyJointRates( r, true, 1.0, j );
		CHECK( j[0] <= rmskin::JOINT_LIMITS[1][0] );
	}

	// parser of the auto sequences
	{
		std::istringstream f( "# test\nSEQ 2\nPT 1 2 3 4 5 6 PAUSE\nPT 7 8 9 10 11 12\nSEQ 99\nPT 1 1 1 1 1 1\n" );
		std::vector<pdrs::AutoPoint> seq[20];
		CHECK( pdrs::ParseAutoSequences( f, seq ) == 1 );
		CHECK( seq[1].size() == 2 );
		CHECK( seq[1][0].pause && !seq[1][1].pause );
		CHECK_NEAR( seq[1][1].pos[2], 9.0, 1e-12 );
	}
}

static void test_hyd_environment( void )
{
	using namespace hydmodel;

	// shadow of the planet
	const double R = 6.371e6;
	CHECK( InPlanetShadow( 0.0, 0.0, -7.0e6, 0.0, 0.0, 1.0, R ) );
	CHECK( !InPlanetShadow( 0.0, 0.0, 7.0e6, 0.0, 0.0, 1.0, R ) );// sunlit side
	CHECK( !InPlanetShadow( 7.0e6, 0.0, -7.0e6, 0.0, 0.0, 1.0, R ) );// behind the planet but outside of the cylinder
	CHECK_NEAR( EnvironmentTemperature( false ), AMBIENT, 1e-12 );
	CHECK_NEAR( EnvironmentTemperature( true ), SHADE_ENV, 1e-12 );

	// the circulation pump (Crew Operations Manual): ON runs it; GPC starts it below 0 F and stops it above 20 F; off with the APU running
	{
		State s = InitialState();
		Input in = hyd_input( 0.0, 0.25, 1, true );
		CHECK( !CircPumpRuns( s, in ) );// the switch is off
		in.circOn = true;
		CHECK( CircPumpRuns( s, in ) );
		in.speed = 0.5;
		CHECK( !CircPumpRuns( s, in ) );// the APU runs: the pump is disconnected
		in.speed = 0.0;
		in.circOn = false;
		in.circGpc = true;
		s.hyd = 30.0;
		CHECK( !CircPumpRuns( s, in ) );// warm: does not start
		s.hyd = -5.0;
		CHECK( CircPumpRuns( s, in ) );// cold: starts
		in.circAllowed = false;
		CHECK( !CircPumpRuns( s, in ) );// another pump runs in GPC
		in.circAllowed = true;
		s.circ = true;
		s.hyd = 10.0;
		CHECK( CircPumpRuns( s, in ) );// between the limits: stays
		s.hyd = 25.0;
		CHECK( !CircPumpRuns( s, in ) );// warm: stops
		s.hyd = 10.0;
		s.circTime = in.circMaxRun + 1.0;
		CHECK( !CircPumpRuns( s, in ) );// the longest run
	}
	CHECK_NEAR( CIRC_MAX_RUN_SYS1, 900.0, 1e-12 );
	CHECK_NEAR( CIRC_MAX_RUN, 600.0, 1e-12 );

	// a stopped system in the shadow gets cold; with the pump in GPC it is kept around 0 to 20 F by the heat exchanger
	{
		State off = InitialState();
		State gpc = InitialState();
		Input in = hyd_input( 0.0, 0.25, 0, true );
		in.env = SHADE_ENV;
		Input ing = in;
		ing.circGpc = true;
		double lowest = 1000.0;
		int starts = 0;
		bool was = false;
		for (int t = 0; t < 20000; t++)
		{
			Step( off, in, 1.0 );
			Step( gpc, ing, 1.0 );
			if (gpc.hyd < lowest) lowest = gpc.hyd;
			if (gpc.circ && !was) starts++;
			was = gpc.circ;
		}
		CHECK( off.hyd < -15.0 );
		CHECK( !off.circ );
		CHECK( starts >= 1 );
		CHECK( lowest > -8.0 );// the pump starts at 0 F and warms the fluid
		CHECK( gpc.hyd > off.hyd );
	}

	// the timer stops the pump before the fluid reaches 20 F, and it waits for the fluid to recover before it starts again
	{
		State s = InitialState();
		s.hyd = -30.0;
		Input in = hyd_input( 0.0, 0.25, 0, true );
		in.env = -100.0;
		in.circGpc = true;
		in.circMaxRun = 100.0;
		int run = 0;
		bool timedOut = false;
		for (int t = 0; t < 1500; t++)
		{
			Step( s, in, 1.0 );
			if (s.circ) run++;
			else if (run > 0) timedOut = true;
		}
		CHECK( timedOut );
		CHECK( (run >= 99) && (run <= 102) );
		CHECK( s.circHold && !s.circ );
	}

	// the vent and the water lines freeze with no heater in the cold, and thaw with the heater on
	{
		State s = InitialState();
		Input in = hyd_input( 0.0, 0.25, 1, true );
		in.env = SHADE_ENV;
		in.heater = false;
		for (int t = 0; t < (int)(VENT_FREEZE_TIME - 10.0); t++) Step( s, in, 1.0 );
		CHECK( !s.ventIce );
		for (int t = 0; t < 20; t++) Step( s, in, 1.0 );
		CHECK( s.ventIce );
		// no spray, whatever the temperature
		s.hyd = 225.0;
		s.through = true;
		Step( s, in, 1.0 );
		CHECK_NEAR( s.hydDuty, 0.0, 1e-12 );
		in.heater = true;
		for (int t = 0; t < (int)(VENT_FREEZE_TIME / VENT_THAW_RATE) + 5; t++) Step( s, in, 1.0 );
		CHECK( !s.ventIce );
	}

	// the sunlit system does not freeze
	{
		State s = InitialState();
		Input in = hyd_input( 0.0, 0.25, 0, true );
		for (int t = 0; t < 7200; t++) Step( s, in, 1.0 );
		CHECK( !s.ventIce );
	}

	// the nitrogen is used as the water goes out
	{
		State s = InitialState();
		s.hyd = 225.0;
		s.through = true;
		Input in = hyd_input( 0.5, 0.5, 1, true );
		const double n2before = s.n2;
		const double waterBefore = s.water;
		for (int t = 0; t < 60; t++) Step( s, in, 1.0 );
		CHECK( s.water < waterBefore );
		CHECK_NEAR( n2before - s.n2, (waterBefore - s.water) * N2_PER_LB, 1e-9 );
	}

	// random failures: the dice are thrown at random intervals
	CHECK_NEAR( NextRollInterval( 0.0 ), ROLL_MIN, 1e-12 );
	CHECK_NEAR( NextRollInterval( 1.0 ), ROLL_MAX, 1e-12 );
	CHECK_NEAR( NextRollInterval( 0.5 ), 0.5 * (ROLL_MIN + ROLL_MAX), 1e-12 );
	CHECK_NEAR( NextRollInterval( 2.0 ), ROLL_MAX, 1e-12 );
	CHECK_NEAR( RollChance( 0.0 ), 0.0, 1e-12 );
	// the rate [1/hour] is kept: throws per hour (3600 s / mean interval) times the chance
	CHECK_NEAR( RollChance( 1.0 ) * 3600.0 / (0.5 * (ROLL_MIN + ROLL_MAX)), 1.0, 1e-9 );
	CHECK( RollChance( 0.05 ) < RollChance( 0.2 ) );
	CHECK( RollChance( 1000.0 ) <= 1.0 );
}

static void test_adi( void )
{
	using namespace adimath;

	// active rotations of the body about its axes (the body axes in the frame are the columns); the matrix M50 to body is the transpose
	const double pi = 3.14159265358979323846;
	auto rx = []( double a ) { Mat3 r = {{{1, 0, 0}, {0, std::cos( a ), -std::sin( a )}, {0, std::sin( a ), std::cos( a )}}}; return r; };
	auto ry = []( double a ) { Mat3 r = {{{std::cos( a ), 0, std::sin( a )}, {0, 1, 0}, {-std::sin( a ), 0, std::cos( a )}}}; return r; };
	auto rz = []( double a ) { Mat3 r = {{{std::cos( a ), -std::sin( a ), 0}, {std::sin( a ), std::cos( a ), 0}, {0, 0, 1}}}; return r; };
	double r, p, y;

	// the quaternion of the attitude processor is the one of the matrix M50 to body: the identity is 0, 0, 0
	Angles( FromQuaternion( 1.0, 0.0, 0.0, 0.0 ), r, p, y );
	CHECK_NEAR( r, 0.0, 1e-9 );
	CHECK_NEAR( p, 0.0, 1e-9 );
	CHECK_NEAR( y, 0.0, 1e-9 );

	// roll to the right, nose up, nose to the right: positive angles
	Angles( Transpose( rx( 30.0 * pi / 180.0 ) ), r, p, y );
	CHECK_NEAR( r, 30.0, 1e-9 );
	CHECK_NEAR( p, 0.0, 1e-9 );
	CHECK_NEAR( y, 0.0, 1e-9 );
	Angles( Transpose( ry( 40.0 * pi / 180.0 ) ), r, p, y );
	CHECK_NEAR( p, 40.0, 1e-9 );
	CHECK_NEAR( r, 0.0, 1e-9 );
	Angles( Transpose( rz( 20.0 * pi / 180.0 ) ), r, p, y );
	CHECK_NEAR( y, 20.0, 1e-9 );
	// negative angles are from 270 to 360
	Angles( Transpose( rx( -10.0 * pi / 180.0 ) ), r, p, y );
	CHECK_NEAR( r, 350.0, 1e-9 );
	// a quaternion of a roll of 30 degrees (the passive rotation is the one of -30)
	{
		const double a = -30.0 * pi / 180.0 / 2.0;
		Angles( FromQuaternion( std::cos( a ), std::sin( a ), 0.0, 0.0 ), r, p, y );
		CHECK_NEAR( r, 30.0, 1e-9 );
	}

	// LVLH: orbit in the plane x-y, circular, the velocity along +y
	const double R[3] = {7.0e6, 0.0, 0.0};
	const double V[3] = {0.0, 7500.0, 0.0};
	Mat3 lvlh;
	CHECK( LVLHFrame( R, V, lvlh ) );
	CHECK_NEAR( lvlh.m[0][1], 1.0, 1e-12 );// X along the velocity
	CHECK_NEAR( lvlh.m[2][0], -1.0, 1e-12 );// Z toward the center of the Earth
	CHECK_NEAR( lvlh.m[1][2], -1.0, 1e-12 );// Y against the angular momentum
	// the body in the LVLH attitude (nose along the velocity, belly to the Earth) is 0, 0, 0 in LVLH, and in inertial it is not
	Angles( Relative( lvlh, lvlh ), r, p, y );
	CHECK_NEAR( r, 0.0, 1e-9 );
	CHECK_NEAR( p, 0.0, 1e-9 );
	CHECK_NEAR( y, 0.0, 1e-9 );
	// the same nose up by 10 degrees relative to the LVLH, wherever it is in the orbit
	for (double ang = 0.0; ang < 6.2; ang += 1.3)
	{
		const double R2[3] = {7.0e6 * std::cos( ang ), 7.0e6 * std::sin( ang ), 0.0};
		const double V2[3] = {-7500.0 * std::sin( ang ), 7500.0 * std::cos( ang ), 0.0};
		Mat3 f;
		CHECK( LVLHFrame( R2, V2, f ) );
		const Mat3 body = Mul( Transpose( ry( 10.0 * pi / 180.0 ) ), f );
		Angles( Relative( body, f ), r, p, y );
		CHECK_NEAR( p, 10.0, 1e-9 );
		CHECK_NEAR( r, 0.0, 1e-9 );
		CHECK_NEAR( y, 0.0, 1e-9 );
	}
	// parallel position and velocity: no frame
	{
		const double rr[3] = {1.0e6, 0, 0}, vv[3] = {1.0e3, 0, 0};
		Mat3 f;
		CHECK( !LVLHFrame( rr, vv, f ) );
	}

	// REF: 0, 0, 0 at the press, then the angles relative to that attitude
	{
		const Mat3 pressed = Transpose( Mul( rz( 50.0 * pi / 180.0 ), ry( 20.0 * pi / 180.0 ) ) );
		Angles( Relative( pressed, pressed ), r, p, y );
		CHECK_NEAR( r, 0.0, 1e-9 );
		CHECK_NEAR( p, 0.0, 1e-9 );
		CHECK_NEAR( y, 0.0, 1e-9 );
		// then a roll of 15 degrees about the body axis X of the reference
		const Mat3 now = Transpose( Mul( Mul( rz( 50.0 * pi / 180.0 ), ry( 20.0 * pi / 180.0 ) ), rx( 15.0 * pi / 180.0 ) ) );
		Angles( Relative( now, pressed ), r, p, y );
		CHECK_NEAR( r, 15.0, 1e-9 );
		CHECK_NEAR( p, 0.0, 1e-9 );
		CHECK_NEAR( y, 0.0, 1e-9 );
	}
}

static void test_flight_log( void )
{
	char name[192];
	flightlog::RunFileName( name, sizeof( name ), 0xA3F09C12B7E4ULL, "SSV_OV:1" );
	CHECK( strcmp( name, "SSV_FlightLogs\\A3F09C12B7E4\\SSV_OV_1.log" ) == 0 );// the characters that a file name can not have are replaced
	flightlog::RunFileName( name, sizeof( name ), 0x1ULL, "" );
	CHECK( strcmp( name, "SSV_FlightLogs\\000000000001\\.log" ) == 0 );
	// the identifier of a run: 12 digits, written and read back, never 0, different for different entropy
	char digits[32];
	flightlog::FormatRunId( digits, sizeof( digits ), 0xA3F09C12B7E4ULL );
	CHECK( strcmp( digits, "A3F09C12B7E4" ) == 0 );
	uint64_t id = 0;
	CHECK( flightlog::ParseRunId( " a3f09c12b7e4\r\n", id ) && (id == 0xA3F09C12B7E4ULL) );
	CHECK( flightlog::ParseRunId( "1F", id ) && (id == 0x1FULL) );
	id = 7;
	CHECK( !flightlog::ParseRunId( "", id ) && !flightlog::ParseRunId( "0", id ) && !flightlog::ParseRunId( "000000000000", id ) );// none
	CHECK( !flightlog::ParseRunId( "A3F09C12B7E4F", id ) );// 13 digits
	CHECK( !flightlog::ParseRunId( "12G4", id ) );// a letter that is not a digit
	CHECK( id == 7 );// a text that is not an identifier does not change it
	CHECK( flightlog::ParseRunId( "12 34x", id ) && (id == 0x12) );// the number ends at a blank
	std::set<uint64_t> ids;
	for (uint64_t e = 0; e < 1000; e++)
	{
		const uint64_t made = flightlog::MakeRunId( e );
		CHECK( (made != 0) && ((made & ~flightlog::RUN_ID_MASK) == 0) );
		ids.insert( made );
	}
	CHECK( ids.size() == 1000 );
	CHECK( flightlog::NewRunId() != flightlog::NewRunId() );
	// the events of a docking port: the capture, the hard mate, the unlatching and the undocking, and nothing when the state does not change
	CHECK( strcmp( flightlog::DockEvent( flightlog::DOCK_FREE, flightlog::DOCK_CAPTURED ), "capture" ) == 0 );
	CHECK( strcmp( flightlog::DockEvent( flightlog::DOCK_CAPTURED, flightlog::DOCK_MATED ), "hard-mate" ) == 0 );
	CHECK( strcmp( flightlog::DockEvent( flightlog::DOCK_MATED, flightlog::DOCK_CAPTURED ), "unlatch" ) == 0 );
	CHECK( strcmp( flightlog::DockEvent( flightlog::DOCK_MATED, flightlog::DOCK_FREE ), "undock" ) == 0 );
	CHECK( strcmp( flightlog::DockEvent( flightlog::DOCK_CAPTURED, flightlog::DOCK_FREE ), "undock" ) == 0 );
	CHECK( strcmp( flightlog::DockEvent( flightlog::DOCK_FREE, flightlog::DOCK_MATED ), "hard-mate" ) == 0 );// a scenario that begins docked
	CHECK( flightlog::DockEvent( flightlog::DOCK_MATED, flightlog::DOCK_MATED ) == NULL );
	CHECK( flightlog::DOCK_RING_RETRACTED < flightlog::DOCK_RING_EXTENDED );// the ring has a hysteresis between the two
	// the tolerances of a new run are the ones of its identifier: the same for the same run, other for another run, and never 0 (0 means "none saved")
	CHECK( flightlog::SeedFromRunId( 5 ) == flightlog::SeedFromRunId( 5 ) );
	CHECK( flightlog::SeedFromRunId( 5 ) != flightlog::SeedFromRunId( 6 ) );
	CHECK( flightlog::SeedFromRunId( 0xFFFFFFFFFFFFULL ) != 0 );
	// the stage of the flight that a major mode belongs to
	CHECK( strcmp( flightlog::StageName( 101 ), "ascent" ) == 0 );
	CHECK( strcmp( flightlog::StageName( 201 ), "on-orbit" ) == 0 );
	CHECK( strcmp( flightlog::StageName( 304 ), "deorbit-entry" ) == 0 );
	CHECK( strcmp( flightlog::StageName( 602 ), "return-to-launch-site" ) == 0 );
	CHECK( strcmp( flightlog::StageName( 0 ), "unknown" ) == 0 );
	// the line NAV: every second in the air and in the first 140 km, every 30 s in orbit (a mission of days stays small)
	CHECK( flightlog::NavInterval( 0.0, 0.0 ) == flightlog::NAV_INTERVAL_FAST_S );
	CHECK( flightlog::NavInterval( 139000.0, 0.0 ) == flightlog::NAV_INTERVAL_FAST_S );
	CHECK( flightlog::NavInterval( 300000.0, 0.0 ) == flightlog::NAV_INTERVAL_SLOW_S );
	CHECK( flightlog::NavInterval( 300000.0, 2.0 ) == flightlog::NAV_INTERVAL_FAST_S );// a dynamic pressure at that height is a launch or a reentry
	// 10 days in orbit are a few hundred kilobytes of lines
	CHECK( (10.0 * 86400.0 / flightlog::NAV_INTERVAL_SLOW_S) < 50000.0 );
	// the load factor of the force without the gravity: 3 g on a vehicle of 100 t is 2.94 MN; nothing on a vehicle without mass
	CHECK_NEAR( flightlog::LoadFactor( 3.0 * 100000.0 * 9.80665, 100000.0 ), 3.0, 1.0e-9 );
	CHECK( flightlog::LoadFactor( 1000.0, 0.0 ) == 0.0 );
	// the program of the report is in a folder of the utilities of Orbiter
	CHECK( strstr( flightlog::REPORT_EXE, "Utils\\SSV_FlightReport\\" ) == flightlog::REPORT_EXE );
	// the option is on by default and is in the configuration file of the vehicle (test of the table of the options)
	CHECK( settings::ITEMS[settings::FLIGHT_REPORT_ON_EXIT].def == 1.0 );
	CHECK( settings::ITEMS[settings::FLIGHT_REPORT_PDF].def == 0.0 );// the pdf loads the PC for tens of seconds: only when it is asked for
	CHECK( settings::ITEMS[settings::FLIGHT_DATA_LOG].def == 1.0 );
}

static void test_rcs_reduction( void )
{
	using namespace rcsmath;

	// the thrust is divided by the time acceleration (1 in real time or slower): the impulse of a step does not depend on the acceleration
	CHECK_NEAR( ThrustReduction( 1.0 ), 1.0, 1e-12 );
	CHECK_NEAR( ThrustReduction( 0.5 ), 1.0, 1e-12 );
	CHECK_NEAR( ThrustReduction( 0.0 ), 1.0, 1e-12 );
	CHECK_NEAR( ThrustReduction( 10.0 ), 10.0, 1e-12 );
	CHECK_NEAR( ThrustReduction( 1000.0 ), 1000.0, 1e-12 );
	for (double acc = 1.0; acc <= 10000.0; acc *= 10.0)
	{
		const double step = acc / 30.0;
		CHECK_NEAR( step / ThrustReduction( acc ), 1.0 / 30.0, 1e-9 );
	}

	// on rails from the time acceleration of the option (0 or 1 = never)
	CHECK( !OnRails( 1000.0, 0.0 ) );
	CHECK( !OnRails( 1000.0, 1.0 ) );
	CHECK( !OnRails( 999.0, 1000.0 ) );
	CHECK( OnRails( 1000.0, 1000.0 ) );
	CHECK( OnRails( 10000.0, 1000.0 ) );
	// mean propellant use of the hold: the figures of the JSC planning (0.7 lb/hr in LVLH, 3.6 lb/hr inertial)
	CHECK_NEAR( RailsPropellantRate( true ), 0.7 * 0.4536, 0.02 );
	CHECK_NEAR( RailsPropellantRate( false ), 3.6 * 0.4536, 0.05 );

	// the torque of the vernier jets in the DAP: the true one of the 2 jets (not a tenth of the primary torque), smaller than the primary by more than 50 times
	for (int axis = 0; axis < 3; axis++)
	{
		const double t = rcsjets::VernierTorque( axis );
		const double ratio = rcsjets::VernierTorqueRatio( axis );
		CHECK( t > 100.0 );
		CHECK( ratio < 0.02 );
		if (axis != 2) CHECK( (t > 2000.0) && (t < 6000.0) );// 2 jets of 24 lbf with arms of 20 m
	}
}

static void test_rcs_valves( void )
{
	using namespace rcsvalves;
	CHECK( SW_COUNT == 50 );
	CHECK( !HasValve( SW_MASTER_XFEED ) );
	CHECK( HasValve( SW_AFT_HEPRESS_A ) && HasValve( SW_COUNT - 1 ) );

	// the lines of the switches in the bundles are all different
	for (int a = 0; a < SW_COUNT; a++)
	{
		CHECK( BundleOf( a ) < BUNDLE_COUNT );
		CHECK( LineOpen( a ) < BUNDLE_LINES );
		for (int b = a + 1; b < SW_COUNT; b++)
		{
			const bool same = (BundleOf( a ) == BundleOf( b )) && ((LineClose( a ) == LineClose( b )) || (LineOpen( a ) == LineOpen( b )));
			CHECK( !same );
		}
	}

	// the valve goes to the position of the switch, in 1.5 s; the GPC position keeps it where it is
	CHECK_NEAR( ValveTarget( POS_OPEN, -1.0, 0.0 ), 1.0, 1e-12 );
	CHECK_NEAR( ValveTarget( POS_CLOSE, -1.0, 1.0 ), 0.0, 1e-12 );
	CHECK_NEAR( ValveTarget( POS_GPC, -1.0, 0.3 ), 0.3, 1e-12 );
	CHECK_NEAR( ValveTarget( POS_GPC, 1.0, 0.3 ), 1.0, 1e-12 );
	CHECK_NEAR( StepValve( 0.0, 1.0, 0.75 ), 0.5, 1e-12 );
	CHECK_NEAR( StepValve( 0.0, 1.0, 5.0 ), 1.0, 1e-12 );
	CHECK_NEAR( StepValve( 1.0, 0.0, 0.75 ), 0.5, 1e-12 );
	CHECK( Talkback( 1.0 ) == 1 );
	CHECK( Talkback( 0.0 ) == 0 );
	CHECK( Talkback( 0.5 ) == -1 );

	double valve[SW_COUNT];
	auto nominal = [&valve]() { for (int i = 0; i < SW_COUNT; i++) valve[i] = NominalValve( i ); };

	// nominal: every aft manifold is fed by the tank of its pod, the forward ones by the forward tank, nothing is tied
	nominal();
	Paths p = ResolvePaths( valve );
	for (int m = 1; m <= 5; m++)
	{
		CHECK( ManifoldSource( valve, p, 0, m ) == SRC_RCS_LEFT );
		CHECK( ManifoldSource( valve, p, 1, m ) == SRC_RCS_RIGHT );
		CHECK( ManifoldSource( valve, p, 2, m ) == SRC_FWD_TANK );
	}
	CHECK( !OmsTiedToRcs( p ) && !RcsTiedToRcs( p ) );

	// OMS to RCS interconnect from the left pod (JSC 10588 3.1): the six aft tank isolation valves closed, the four RCS crossfeed valves open, the left OMS crossfeed open,
	// the right OMS crossfeed closed: both aft modules draw from the left OMS pod, the forward RCS is not touched
	nominal();
	for (int side = 0; side < 2; side++)
	{
		valve[AftSwitch( side, SW_AFT_TI_12 )] = 0.0;
		valve[AftSwitch( side, SW_AFT_TI_345A )] = 0.0;
		valve[AftSwitch( side, SW_AFT_TI_345B )] = 0.0;
		valve[AftSwitch( side, SW_AFT_XF_12 )] = 1.0;
		valve[AftSwitch( side, SW_AFT_XF_345 )] = 1.0;
	}
	valve[OmsCrossfeed( POD_LEFT, 0 )] = 1.0;
	valve[OmsCrossfeed( POD_LEFT, 1 )] = 1.0;
	p = ResolvePaths( valve );
	for (int m = 1; m <= 5; m++)
	{
		CHECK( ManifoldSource( valve, p, 0, m ) == SRC_OMS_LEFT );
		CHECK( ManifoldSource( valve, p, 1, m ) == SRC_OMS_LEFT );
		CHECK( ManifoldSource( valve, p, 2, m ) == SRC_FWD_TANK );
	}
	CHECK( !OmsTiedToRcs( p ) && !RcsTiedToRcs( p ) );
	// ... and from the right pod
	valve[OmsCrossfeed( POD_LEFT, 0 )] = 0.0;
	valve[OmsCrossfeed( POD_LEFT, 1 )] = 0.0;
	valve[OmsCrossfeed( POD_RIGHT, 0 )] = 1.0;
	p = ResolvePaths( valve );
	CHECK( ManifoldSource( valve, p, 0, 1 ) == SRC_OMS_RIGHT );
	CHECK( ManifoldSource( valve, p, 1, 5 ) == SRC_OMS_RIGHT );
	// both pods open: still fed (by the left one first), and the two OMS tanks are connected, not the RCS ones
	valve[OmsCrossfeed( POD_LEFT, 0 )] = 1.0;
	p = ResolvePaths( valve );
	CHECK( ManifoldSource( valve, p, 0, 3 ) == SRC_OMS_LEFT );
	CHECK( !OmsTiedToRcs( p ) );

	// the tank isolation valves closed with no crossfeed: the jets have no propellant
	nominal();
	for (int item = SW_AFT_TI_12; item <= SW_AFT_TI_345B; item++) valve[AftSwitch( 0, item )] = 0.0;
	p = ResolvePaths( valve );
	for (int m = 1; m <= 5; m++) CHECK( ManifoldSource( valve, p, 0, m ) == SRC_NONE );
	CHECK( ManifoldSource( valve, p, 1, 1 ) == SRC_RCS_RIGHT );

	// only the leg 1/2 closed: the manifolds 3, 4 and 5 are still fed, 1 and 2 are not
	nominal();
	valve[AftSwitch( 1, SW_AFT_TI_12 )] = 0.0;
	p = ResolvePaths( valve );
	CHECK( ManifoldSource( valve, p, 1, 1 ) == SRC_NONE );
	CHECK( ManifoldSource( valve, p, 1, 2 ) == SRC_NONE );
	CHECK( ManifoldSource( valve, p, 1, 3 ) == SRC_RCS_RIGHT );
	// the two valves of the leg 3/4/5 are in parallel: one closed is nothing
	nominal();
	valve[AftSwitch( 0, SW_AFT_TI_345A )] = 0.0;
	p = ResolvePaths( valve );
	CHECK( ManifoldSource( valve, p, 0, 4 ) == SRC_RCS_LEFT );

	// RCS to RCS crossfeed from the right (the left tank isolation valves closed, the crossfeed valves open): the left jets draw from the right tank
	nominal();
	for (int item = SW_AFT_TI_12; item <= SW_AFT_TI_345B; item++) valve[AftSwitch( 0, item )] = 0.0;
	valve[AftSwitch( 0, SW_AFT_XF_12 )] = 1.0;
	valve[AftSwitch( 0, SW_AFT_XF_345 )] = 1.0;
	valve[AftSwitch( 1, SW_AFT_XF_12 )] = 1.0;
	valve[AftSwitch( 1, SW_AFT_XF_345 )] = 1.0;
	p = ResolvePaths( valve );
	CHECK( ManifoldSource( valve, p, 0, 2 ) == SRC_RCS_RIGHT );
	CHECK( ManifoldSource( valve, p, 1, 2 ) == SRC_RCS_RIGHT );
	CHECK( !RcsTiedToRcs( p ) );// the left tank is isolated

	// a manifold isolation valve closed: that manifold has no propellant (and the forward one too)
	nominal();
	valve[AftSwitch( 0, SW_AFT_MI_2 )] = 0.0;
	valve[SW_FWD_MI_3] = 0.0;
	p = ResolvePaths( valve );
	CHECK( ManifoldSource( valve, p, 0, 2 ) == SRC_NONE );
	CHECK( ManifoldSource( valve, p, 0, 1 ) == SRC_RCS_LEFT );
	CHECK( ManifoldSource( valve, p, 2, 3 ) == SRC_NONE );
	CHECK( ManifoldSource( valve, p, 2, 4 ) == SRC_FWD_TANK );
	// the forward tank isolation valve of the leg 1/2
	nominal();
	valve[SW_FWD_TI_12] = 0.0;
	p = ResolvePaths( valve );
	CHECK( ManifoldSource( valve, p, 2, 1 ) == SRC_NONE );
	CHECK( ManifoldSource( valve, p, 2, 5 ) == SRC_FWD_TANK );

	// tied tanks: the OMS tank isolation valves and the RCS ones open with the crossfeed valves open (a wrong configuration)
	nominal();
	valve[AftSwitch( 0, SW_AFT_XF_12 )] = 1.0;
	valve[OmsCrossfeed( POD_LEFT, 0 )] = 1.0;
	p = ResolvePaths( valve );
	CHECK( OmsTiedToRcs( p ) );
	nominal();
	valve[AftSwitch( 0, SW_AFT_XF_12 )] = 1.0;
	valve[AftSwitch( 1, SW_AFT_XF_12 )] = 1.0;
	p = ResolvePaths( valve );
	CHECK( RcsTiedToRcs( p ) );
	CHECK( !OmsTiedToRcs( p ) );

	CHECK( rcsjets::OMSRCS_ALARM_LB == 1000.0 );
}

static void test_hyd_quantity( void )
{
	using namespace hydmodel;

	// the meter HYDRAULIC QUANTITY (COM 4.1): green from 40 to 80%, red above 95% and below 40%
	State s = InitialState();
	CHECK_NEAR( Quantity( s ), QTY_INITIAL, 1e-12 );// at the ambient temperature
	CHECK( (Quantity( s ) > 0.40) && (Quantity( s ) < 0.80) );

	// the fluid expands with the heat: dV = V * beta * dT, the reservoir takes it (the whole system holds about three reservoirs of fluid)
	CHECK_NEAR( QTY_PER_F, FLUID_EXPANSION * SYSTEM_VOLUME_RATIO, 1e-15 );
	s.hyd = AMBIENT + 100.0;
	CHECK_NEAR( Quantity( s ), QTY_INITIAL + (100.0 * FLUID_EXPANSION * SYSTEM_VOLUME_RATIO), 1e-12 );
	CHECK( Quantity( s ) > QTY_INITIAL );
	// the normal range of the temperature of the fluid (up to the spray of the boiler at 208 F) stays in the green range of the meter
	s.hyd = HYD_SETPOINT;
	CHECK( Quantity( s ) < 0.80 );
	s.hyd = 0.0;// cold: the fluid contracts
	CHECK( Quantity( s ) < QTY_INITIAL );
	CHECK( Quantity( s ) > 0.40 );
	// the quantity is never negative
	s.hydQty = 0.0;
	s.hyd = -200.0;
	CHECK_NEAR( Quantity( s ), 0.0, 1e-12 );

	// a leak takes from the volume (not from the expansion): the system with the fluid warm and leaking
	State w = InitialState();
	w.hyd = 200.0;
	w.hydLeak = 1.0 / 900.0;
	const double before = Quantity( w );
	Input in;
	in.speed = 0.0;
	in.env = AMBIENT;
	for (int t = 0; t < 60; t++) Step( w, in, 1.0 );
	CHECK( w.hydQty < QTY_INITIAL );
	CHECK( Quantity( w ) < before );
	// the pump can hold the pressure while there is fluid, even when it is cold
	State c = InitialState();
	c.hyd = -20.0;
	CHECK( HydraulicsOk( c ) );
	c.hydQty = 0.01;
	CHECK( !HydraulicsOk( c ) );
}

static void test_emergency_lighting( void )
{
	using namespace lightmath;

	// the emergency system puts its fixtures at full bright, whatever their controls say; without it nothing changes
	CHECK_NEAR( EmergencyLevel( 0.0, true ), 1.0, 1e-12 );
	CHECK_NEAR( EmergencyLevel( 0.3, true ), 1.0, 1e-12 );
	CHECK_NEAR( EmergencyLevel( 0.3, false ), 0.3, 1e-12 );
	CHECK_NEAR( EmergencyLevel( 0.0, false ), 0.0, 1e-12 );

	// the panels follow the cabin: the option is their glow with the lamps off, with the cabin lit they are as in the meshes
	CHECK_NEAR( PanelGlow( 0.5, 0.0 ), 0.5, 1e-12 );
	CHECK_NEAR( PanelGlow( 0.5, 1.0 ), 1.0, 1e-12 );
	CHECK_NEAR( PanelGlow( 0.5, 0.5 ), 0.75, 1e-12 );
	CHECK_NEAR( PanelGlow( 0.0, 0.0 ), 0.0, 1e-12 );
	CHECK_NEAR( PanelGlow( 1.0, 0.0 ), 1.0, 1e-12 );
	CHECK_NEAR( PanelGlow( -1.0, 3.0 ), 1.0, 1e-12 );
	CHECK_NEAR( PanelGlow( 2.0, -3.0 ), 1.0, 1e-12 );

	// the middeck floodlights
	CHECK_NEAR( MiddeckLevel( 0 ), 0.0, 1e-12 );
	CHECK_NEAR( MiddeckLevel( 1 ), 0.5, 1e-12 );
	CHECK_NEAR( MiddeckLevel( 2 ), 1.0, 1e-12 );
	CHECK_NEAR( MiddeckLevel( 7 ), 1.0, 1e-12 );
	CHECK_NEAR( MiddeckLevel( -1 ), 0.0, 1e-12 );
}

static void test_arm_links( void )
{
	using namespace massprops;

	// a rod: m L^2 / 12 about the axes perpendicular to it, nothing about its own axis
	{
		const VECTOR3 I = RodInertia( 12.0, _V( 0.0, 0.0, 0.0 ), _V( 2.0, 0.0, 0.0 ) );
		CHECK_NEAR( I.x, 0.0, 1e-12 );
		CHECK_NEAR( I.y, 4.0, 1e-12 );
		CHECK_NEAR( I.z, 4.0, 1e-12 );
		const VECTOR3 D = RodInertia( 12.0, _V( 0.0, 0.0, 0.0 ), _V( 1.0, 1.0, 0.0 ) );// diagonal: the share of each axis
		CHECK_NEAR( D.x, 1.0, 1e-12 );
		CHECK_NEAR( D.y, 1.0, 1e-12 );
		CHECK_NEAR( D.z, 2.0, 1e-12 );
	}

	// the arm stretched along x: no inertia about its own axis, the same about the other two
	const VECTOR3 sp = _V( 0.0, 0.0, 0.0 ), ep = _V( 6.4, 0.0, 0.0 ), wp = _V( 13.4, 0.0, 0.0 ), ee = _V( 15.0, 0.0, 0.0 );
	const VECTOR3 I = ArmInertia( sp, ep, wp, ee );
	CHECK_NEAR( I.x, 0.0, 1e-9 );
	CHECK( I.y > 1000.0 );
	CHECK_NEAR( I.y, I.z, 1e-9 );
	// folded, the arm has less inertia about the axis across the folded links than stretched
	const VECTOR3 Ifolded = ArmInertia( sp, _V( 6.4, 0.0, 0.0 ), _V( 0.0, 0.0, 0.0 ), _V( 1.6, 0.0, 0.0 ) );
	CHECK( Ifolded.y < I.y );

	// the arm as one body with this inertia is the same as its five pieces
	{
		const VECTOR3 hullPMI = _V( 50.0, 60.0, 70.0 );
		const double hullMass = 70000.0;
		const VECTOR3 hullCoG = _V( 0.0, 0.0, 0.0 );
		const VECTOR3 com = ArmCoM( sp, ep, wp, ee );
		const Point one = {ARM_MASS, com, I};
		const Point pieces[5] = {
			{ARM_MASS * SHARE_SHOULDER, sp, _V( 0.0, 0.0, 0.0 )},
			{ARM_MASS * SHARE_UPPER_BOOM, (sp + ep) * 0.5, RodInertia( ARM_MASS * SHARE_UPPER_BOOM, sp, ep )},
			{ARM_MASS * SHARE_ELBOW, ep, _V( 0.0, 0.0, 0.0 )},
			{ARM_MASS * SHARE_LOWER_BOOM, (ep + wp) * 0.5, RodInertia( ARM_MASS * SHARE_LOWER_BOOM, ep, wp )},
			{ARM_MASS * SHARE_WRIST, (wp + ee) * 0.5, RodInertia( ARM_MASS * SHARE_WRIST, wp, ee )}
		};
		VECTOR3 cog1, cog5;
		double mass1, mass5;
		const VECTOR3 pmi1 = ComposePMI( hullPMI, hullMass, hullCoG, &one, 1, cog1, mass1 );
		const VECTOR3 pmi5 = ComposePMI( hullPMI, hullMass, hullCoG, pieces, 5, cog5, mass5 );
		CHECK_NEAR( mass1, mass5, 1e-9 );
		CHECK_NEAR( pmi1.x, pmi5.x, 1e-9 );
		CHECK_NEAR( pmi1.y, pmi5.y, 1e-9 );
		CHECK_NEAR( pmi1.z, pmi5.z, 1e-9 );

		// the arm and the same arm taken away (negative mass and inertia) leave the vessel as it was
		const Point gone = {-ARM_MASS, com, _V( -I.x, -I.y, -I.z )};
		const Point both[2] = {one, gone};
		VECTOR3 cog2;
		double mass2;
		const VECTOR3 pmi2 = ComposePMI( hullPMI, hullMass, hullCoG, both, 2, cog2, mass2 );
		CHECK_NEAR( pmi2.x, hullPMI.x, 1e-9 );
		CHECK_NEAR( pmi2.y, hullPMI.y, 1e-9 );
		CHECK_NEAR( pmi2.z, hullPMI.z, 1e-9 );
		const VECTOR3 added = AddedPMI( both, 2, hullCoG, hullMass );
		CHECK_NEAR( added.x + added.y + added.z, 0.0, 1e-9 );
	}
}

// the cache of the enumeration of the game controllers (DirectInput needs 10 to 15 s for two T.16000M on the machine of the user, at every call)
static void test_controller_device_cache( void )
{
	// the signature does not depend on the order, and tells a different set
	const std::string a = "\\\\?\\HID#VID_044F&PID_B10A#7&2546c0ee&1&0000#{4d1e55b2-f16f-11cf-88cb-001111000030}";
	const std::string b = "\\\\?\\HID#VID_044F&PID_B10A#7&38007193&0&0000#{4d1e55b2-f16f-11cf-88cb-001111000030}";
	const std::string c = "\\\\?\\HID#VID_06A3&PID_0763#8&1a2b3c4d&0&0000#{4d1e55b2-f16f-11cf-88cb-001111000030}";
	CHECK( ctrlmath::DeviceSignature( {a, b} ) == ctrlmath::DeviceSignature( {b, a} ) );
	CHECK( ctrlmath::DeviceSignature( {a, b} ) != ctrlmath::DeviceSignature( {a} ) );
	CHECK( ctrlmath::DeviceSignature( {a, b} ) != ctrlmath::DeviceSignature( {a, c} ) );
	CHECK( ctrlmath::DeviceSignature( {a, b} ) != ctrlmath::DeviceSignature( {a, a} ) );
	CHECK( ctrlmath::DeviceSignature( {} ).empty() );
	CHECK( ctrlmath::DeviceSignature( {a} ) == a );

	// writing and reading give the same list
	std::vector<ctrlmath::CachedDevice> devices( 2 );
	devices[0].guid = "{3B2C0E40-1111-11EF-8001-444553540000}";
	devices[0].name = "T.16000M Joystick";
	devices[1].guid = "{3B2C0E40-2222-11EF-8002-444553540000}";
	devices[1].name = "T.16000M Joystick";
	const std::string sig = ctrlmath::DeviceSignature( {a, b} );
	std::string text = ctrlmath::FormatDeviceCache( sig, devices );
	std::string sigRead;
	std::vector<ctrlmath::CachedDevice> back;
	CHECK( ctrlmath::ParseDeviceCache( text, sigRead, back ) );
	CHECK( sigRead == sig );
	CHECK( back.size() == 2 );
	if (back.size() == 2)
	{
		CHECK( (back[0].guid == devices[0].guid) && (back[0].name == devices[0].name) );
		CHECK( (back[1].guid == devices[1].guid) && (back[1].name == devices[1].name) );
	}

	// no controllers: a cache of its own (nothing to enumerate again)
	text = ctrlmath::FormatDeviceCache( "", {} );
	CHECK( ctrlmath::ParseDeviceCache( text, sigRead, back ) && sigRead.empty() && back.empty() );

	// a file written on Windows (CRLF)
	std::string crlf;
	for (char ch : ctrlmath::FormatDeviceCache( sig, devices )) crlf += (ch == '\n') ? std::string( "\r\n" ) : std::string( 1, ch );
	CHECK( ctrlmath::ParseDeviceCache( crlf, sigRead, back ) && (sigRead == sig) && (back.size() == 2) && (back[1].name == "T.16000M Joystick") );

	// tabs and line breaks in a name cannot break the file
	devices[0].name = "Pedals\tV2\r\nline";
	text = ctrlmath::FormatDeviceCache( sig, devices );
	CHECK( ctrlmath::ParseDeviceCache( text, sigRead, back ) && (back.size() == 2) && (back[0].guid == devices[0].guid) && (back[0].name == "Pedals V2  line") );

	// not a cache: the controllers are enumerated (and no half list is left)
	CHECK( !ctrlmath::ParseDeviceCache( "", sigRead, back ) && back.empty() );
	CHECK( !ctrlmath::ParseDeviceCache( "garbage\n", sigRead, back ) && back.empty() );
	CHECK( !ctrlmath::ParseDeviceCache( "signature", sigRead, back ) );
	CHECK( !ctrlmath::ParseDeviceCache( "signature\t" + sig + "\ndevice\t{GUID}\n", sigRead, back ) && back.empty() );// no name field
	CHECK( !ctrlmath::ParseDeviceCache( "signature\t" + sig + "\ndevice\t\tname\n", sigRead, back ) && back.empty() );// empty GUID
	CHECK( !ctrlmath::ParseDeviceCache( "signature\t" + sig + "\ndevice\t{G1}\tn\nsomething else\n", sigRead, back ) && back.empty() );
	CHECK( !ctrlmath::ParseDeviceCache( "device\t{G1}\tn\n", sigRead, back ) );// no signature first

	// every cut of a good file gives either a good list or none, never a crash
	text = ctrlmath::FormatDeviceCache( sig, devices );
	int parsed = 0;
	for (size_t n = 0; n <= text.size(); n++)
	{
		if (ctrlmath::ParseDeviceCache( text.substr( 0, n ), sigRead, back )) parsed++;
		else CHECK( back.empty() );
	}
	CHECK( parsed > 0 );
}

static void test_controller_assign( void )
{
	// every input of a controller is written so it is read back as the same
	for (int type = 0; type < 3; type++)
	{
		const int ids[] = {0, 1, 5, 7};
		for (int id : ids)
		{
			int t = -1, i = -1;
			const std::string text = ctrlmath::FormatSubDevice( type, id );
			CHECK( ctrlmath::ParseSubDevice( text, t, i ) );
			CHECK( t == type );
			CHECK( i == id );
		}
	}

	// a line written for the file is read back by the loader
	const std::string line = ctrlmath::FormatConfigLine( "RHC_PITCH", ctrlmath::SUB_AXIS, ctrlmath::AX_RY, true, 0.05, 0.25, -0.125 );
	const std::vector<std::string> col = ctrlmath::SplitColumns( line );
	CHECK( col.size() == 6 );
	if (col.size() == 6)
	{
		int t, i;
		CHECK( col[0] == "RHC_PITCH" );
		CHECK( ctrlmath::ParseSubDevice( col[1], t, i ) && (t == ctrlmath::SUB_AXIS) && (i == ctrlmath::AX_RY) );
		CHECK( col[2] == "true" );
		CHECK_NEAR( atof( col[3].c_str() ), 0.05, 1e-9 );
		CHECK_NEAR( atof( col[4].c_str() ), 0.25, 1e-9 );
		CHECK_NEAR( atof( col[5].c_str() ), -0.125, 1e-9 );
	}

	// a button of a panel
	std::string pnl, comp;
	int act;
	const std::string pl = ctrlmath::FormatConfigLine( std::string( "PANEL A8A1/BRAKES:" ) + ctrlmath::ActionName( ctrlmath::ACT_HOLD_DOWN ), ctrlmath::SUB_BUTTON, 12, false, 0.0, 0.0, 0.0 );
	const std::vector<std::string> pc = ctrlmath::SplitColumns( pl );
	CHECK( pc.size() == 3 );
	CHECK( ctrlmath::ParsePanelInput( pc[0], pnl, comp, act ) && (pnl == "A8A1") && (comp == "BRAKES") && (act == ctrlmath::ACT_HOLD_DOWN) );

	// detection of the axis that is moved
	const double before[8] = {0.0, 0.0, -1.0, 0.1, 0.0, 0.0, 0.0, 0.0};
	double now[8] = {0.02, 0.1, -1.0, 0.1, 0.0, 0.0, 0.0, 0.0};
	CHECK( ctrlmath::DetectAxisMove( before, now, 8, 0.5 ) == -1 );
	now[2] = 0.2;// a throttle moved from the end
	now[4] = -0.7;
	CHECK( ctrlmath::DetectAxisMove( before, now, 8, 0.5 ) == 2 );// the largest movement
	now[2] = -1.0;
	CHECK( ctrlmath::DetectAxisMove( before, now, 8, 0.5 ) == 4 );

	CHECK_NEAR( ctrlmath::DefaultDeadzone( "SBTC" ), 0.0, 1e-12 );
	CHECK_NEAR( ctrlmath::DefaultDeadzone( "RHC_ROLL" ), 0.05, 1e-12 );
}

static void test_dispersion( void )
{
	// the tolerance of a part does not change, and depends on the seed and on the part
	CHECK( disp::Fixed( 12345, 7 ) == disp::Fixed( 12345, 7 ) );
	CHECK( disp::Fixed( 12345, 7 ) != disp::Fixed( 12346, 7 ) );
	CHECK( disp::Fixed( 12345, 7 ) != disp::Fixed( 12345, 8 ) );
	// the seeds that are near and the identifiers that are near are not alike
	int same = 0;
	for (uint32_t id = 0; id < 1000; id++) same += (fabs( disp::Fixed( 1, id ) - disp::Fixed( 2, id ) ) < 1e-6) ? 1 : 0;
	CHECK( same == 0 );

	// standard normal: mean 0, deviation 1 (limited to 3: 0.997)
	{
		const int n = 200000;
		double sum = 0.0, sum2 = 0.0, maxAbs = 0.0;
		for (int i = 0; i < n; i++)
		{
			const double z = disp::Fixed( 987654321ULL, static_cast<uint32_t>(i) );
			sum += z;
			sum2 += z * z;
			maxAbs = (std::max)( maxAbs, fabs( z ) );
		}
		const double mean = sum / n;
		const double sd = sqrt( (sum2 / n) - (mean * mean) );
		CHECK_NEAR( mean, 0.0, 0.01 );
		CHECK_NEAR( sd, 0.997, 0.005 );// the values above 3 are set to 3
		CHECK( maxAbs <= disp::TRUNCATION );
		CHECK( maxAbs > 2.8 );// the tails are there
	}

	// the noise: not the same value twice, the same sequence from the same seed, limited
	{
		disp::Noise a( 42 ), b( 42 ), c( 43 );
		bool allEqual = true, differs = false;
		double prev = 1e9;
		for (int i = 0; i < 1000; i++)
		{
			const double x = a.Normal(), y = b.Normal(), z = c.Normal();
			if (x != y) allEqual = false;
			if (x != z) differs = true;
			CHECK( fabs( x ) <= disp::TRUNCATION );
			CHECK( x != prev );
			prev = x;
		}
		CHECK( allEqual );
		CHECK( differs );
		for (int i = 0; i < 1000; i++)
		{
			const double u = a.Uniform();
			CHECK( (u > 0.0) && (u < 1.0) );
		}
	}

	// values with a dispersion
	CHECK_NEAR( disp::Rel( 100.0, 0.02, 1.5 ), 103.0, 1e-9 );
	CHECK_NEAR( disp::Rel( 100.0, 0.02, 1.5, 0.0 ), 100.0, 1e-12 );// scale 0: nominal
	CHECK_NEAR( disp::Abs( 3000.0, 30.0, -2.0, 0.5 ), 2970.0, 1e-9 );
	CHECK( disp::SeedFromText( "Discovery" ) == disp::SeedFromText( "Discovery" ) );
	CHECK( disp::SeedFromText( "Discovery" ) != disp::SeedFromText( "Atlantis" ) );
}


static void test_hyd_actuators( void )
{
	using namespace hydact;
	// power of a system
	CHECK_NEAR( Power( 3000.0 ), 1.0, 1e-12 );
	CHECK_NEAR( Power( 2800.0 ), 1.0, 1e-12 );
	CHECK_NEAR( Power( 900.0 ), 0.0, 1e-12 );
	CHECK_NEAR( Power( 1900.0 ), 0.5, 1e-12 );
	for (double p = 0.0; p < 3200.0; p += 50.0) CHECK( Power( p + 50.0 ) >= Power( p ) );

	// the switching valves of the elevons: the sources of DISP 87
	const double all[3] = {3000.0, 3000.0, 3000.0};
	CHECK( ElevonSystem( all, 0 ) == 2 );// left outboard: 3
	CHECK( ElevonSystem( all, 1 ) == 1 );// left inboard: 2
	CHECK( ElevonSystem( all, 2 ) == 2 );// right inboard: 3
	CHECK( ElevonSystem( all, 3 ) == 1 );// right outboard: 2
	const double no3[3] = {3000.0, 3000.0, 0.0};
	CHECK( ElevonSystem( no3, 0 ) == 0 );// the first standby: 1
	CHECK( ElevonSystem( no3, 2 ) == 0 );
	CHECK( ElevonSystem( no3, 1 ) == 1 );
	const double only2[3] = {0.0, 3000.0, 0.0};
	for (int e = 0; e < ELEVONS; e++) CHECK( ElevonSystem( only2, e ) == 1 );
	const double none[3] = {0.0, 500.0, 1200.0};
	for (int e = 0; e < ELEVONS; e++) CHECK( ElevonSystem( none, e ) == -1 );
	const double edge[3] = {1300.0, 1400.0, 1000.0};// the valve switches between 1200 and 1500
	CHECK( ElevonSystem( edge, 0 ) == 1 );// system 1 is below the switching pressure of 1350, the next source is 1 (index 0): 1300 no; index 1: 1400 yes
	CHECK( ElevonSystem( edge, 0, -100.0 ) == 0 );// a valve that switches at 1250 stays on the system 1 (1300)

	// rate: 20 deg/s, 13.9 deg/s with the four on the same system
	int sh[ELEVONS];
	ElevonSharing( all, nullptr, sh );
	for (int e = 0; e < ELEVONS; e++) CHECK( sh[e] == 2 );
	for (int e = 0; e < ELEVONS; e++) CHECK_NEAR( ElevonRate( sh[e] ), 20.0, 1e-12 );
	ElevonSharing( only2, nullptr, sh );
	for (int e = 0; e < ELEVONS; e++) CHECK( sh[e] == 4 );
	for (int e = 0; e < ELEVONS; e++) CHECK_NEAR( ElevonRate( sh[e] ), 13.9, 1e-12 );
	ElevonSharing( no3, nullptr, sh );
	for (int e = 0; e < ELEVONS; e++) CHECK( sh[e] == 2 );// the elevons of the lost system 3 go to the system 1, the others stay on the 2
	CHECK( ElevonRate( 3 ) < 20.0 );
	CHECK( ElevonRate( 3 ) > 13.9 );
	ElevonSharing( none, nullptr, sh );
	for (int e = 0; e < ELEVONS; e++) CHECK( sh[e] == 0 );

	// three motors
	const double full[3] = {1.0, 1.0, 1.0};
	const double two[3] = {1.0, 1.0, 0.0};
	const double one[3] = {0.0, 0.0, 1.0};
	const double zero[3] = {0.0, 0.0, 0.0};
	CHECK_NEAR( MotorDriveOutput( full ), 1.0, 1e-12 );
	CHECK_NEAR( MotorDriveOutput( two ), 0.8, 1e-12 );
	CHECK_NEAR( MotorDriveOutput( one ), 0.5, 1e-12 );// the manual: about half
	CHECK_NEAR( MotorDriveOutput( zero ), 0.0, 1e-12 );
	const double weak[3] = {1.0, 1.0, 0.5};// a system with a low pressure is between two and three motors
	CHECK( (MotorDriveOutput( weak ) > 0.8) && (MotorDriveOutput( weak ) < 1.0) );
	CHECK_NEAR( RSB_RATE_ONE_MOTOR / 0.5, 10.86, 0.01 );// full rate of the speedbrake

	// brakes: systems 1 and 2, the system 3 takes over one
	const double b123[3] = {3000.0, 3000.0, 3000.0};
	const double b12[3] = {3000.0, 3000.0, 0.0};
	const double b13[3] = {3000.0, 0.0, 3000.0};
	const double b3[3] = {0.0, 0.0, 3000.0};
	const double b1[3] = {3000.0, 0.0, 0.0};
	const double bn[3] = {0.0, 0.0, 0.0};
	CHECK_NEAR( BrakePower( b123 ), 1.0, 1e-12 );
	CHECK_NEAR( BrakePower( b12 ), 1.0, 1e-12 );
	CHECK_NEAR( BrakePower( b13 ), 1.0, 1e-12 );// the system 3 takes the place of the 2
	CHECK_NEAR( BrakePower( b3 ), 0.5, 1e-12 );// only one of the two lost systems is taken over
	CHECK_NEAR( BrakePower( b1 ), 0.5, 1e-12 );// the system 3 and one other lost: half
	CHECK_NEAR( BrakePower( bn ), 0.0, 1e-12 );
	// steering
	CHECK( SteeringPower( b123 ) );
	CHECK( SteeringPower( b13 ) );
	const double n2[3] = {0.0, 3000.0, 3000.0};
	CHECK( SteeringPower( n2 ) );
	const double n3[3] = {1200.0, 1000.0, 3000.0};
	CHECK( !SteeringPower( n3 ) );// caster mode

	// slew
	CHECK_NEAR( Slew( 0.0, 10.0, 3.0 ), 3.0, 1e-12 );
	CHECK_NEAR( Slew( 0.0, -10.0, 3.0 ), -3.0, 1e-12 );
	CHECK_NEAR( Slew( 0.0, 2.0, 3.0 ), 2.0, 1e-12 );

	// float with no pressure: toward the angle of the flow, faster with the dynamic pressure, never past it
	CHECK_NEAR( ElevonFloatAngle( 0.0 ), 0.0, 1e-12 );
	CHECK( ElevonFloatAngle( 30.0 ) < 0.0 );
	CHECK( ElevonFloatAngle( 200.0 ) >= FLOAT_MIN );
	double pos = 10.0;
	for (int i = 0; i < 2000; i++)
	{
		const double next = FloatStep( pos, -5.0, 3000.0, 0.1 );
		CHECK( next <= pos + 1e-12 );
		CHECK( next >= -5.0 - 1e-12 );
		pos = next;
	}
	CHECK_NEAR( pos, -5.0, 0.01 );
	CHECK( fabs( FloatStep( 10.0, 0.0, 5000.0, 1.0 ) ) < fabs( FloatStep( 10.0, 0.0, 500.0, 1.0 ) ) );// faster with more dynamic pressure
	// blowback: none with full power at moderate loads, all the load with no power
	CHECK_NEAR( BlowbackShare( 1.0, 3000.0, 10.0, 0.0 ), 0.0, 1e-12 );
	CHECK( BlowbackShare( 0.1, 8000.0, 20.0, 0.0 ) > 0.0 );
	CHECK( BlowbackShare( 0.0, 8000.0, 20.0, 0.0 ) > 0.99 );
	CHECK_NEAR( BlowbackShare( 0.0, 3000.0, 0.0, 0.0 ), 0.0, 1e-12 );// at the free angle there is no load
}


static void test_hyd_tolerances( void )
{
	using namespace hydmodel;
	disp::Mode off;
	disp::Mode on;
	on.tolerances = true;
	State a = InitialState();
	ApplyTolerances( a, 777, 0, off );
	CHECK_NEAR( a.tolOilHeat, 1.0, 1e-12 );
	CHECK_NEAR( a.tolHydCool, 1.0, 1e-12 );
	CHECK_NEAR( a.tolOilSet, 0.0, 1e-12 );
	ApplyTolerances( a, 777, 0, on );
	State b = InitialState();
	ApplyTolerances( b, 777, 1, on );
	CHECK( a.tolOilHeat != 1.0 );
	CHECK( a.tolOilHeat != b.tolOilHeat );// another system, other parts
	CHECK( (a.tolOilSet >= (-3.0 * SIGMA_OIL_SET)) && (a.tolOilSet <= (3.0 * SIGMA_OIL_SET)) );
	CHECK( (a.tolHydCool >= (1.0 - 3.0 * SIGMA_COOL)) && (a.tolHydCool <= (1.0 + 3.0 * SIGMA_COOL)) );
	State c = InitialState();
	ApplyTolerances( c, 777, 0, on );
	CHECK( c.tolHydHeat == a.tolHydHeat );// the same vehicle, the same parts
	disp::Mode zero = on;
	zero.scale = 0.0;
	ApplyTolerances( c, 777, 0, zero );
	CHECK_NEAR( c.tolHydHeat, 1.0, 1e-12 );
	CHECK_NEAR( c.tolHydSet, 0.0, 1e-12 );

	// the spray starts at the set point of this system, and cools with the flow of its bars
	Input in;
	in.speed = 1.0;
	in.pumpNorm = true;
	in.load = 1.0;
	in.ambient = AMBIENT;
	in.powered = true;
	in.controller = 1;
	in.n2Open = true;
	State nom = InitialState(), hot = InitialState(), strong = InitialState();
	nom.hyd = hot.hyd = strong.hyd = 215.0;
	nom.oil = hot.oil = strong.oil = 255.0;
	nom.through = hot.through = strong.through = true;
	hot.tolHydSet = 6.0;// the set point is higher: less spray at the same temperature
	strong.tolHydCool = 1.3;
	Step( nom, in, 0.1 );
	Step( hot, in, 0.1 );
	Step( strong, in, 0.1 );
	CHECK( hot.hydDuty < nom.hydDuty );
	CHECK_NEAR( strong.hydDuty, nom.hydDuty, 1e-12 );
	CHECK( (215.0 - strong.hyd) > (215.0 - nom.hyd) );// more cooling with more flow
	CHECK( (strong.water < nom.water) );// and more water used
}


static std::string jet_names( uint64_t set )
{
	std::string r;
	for (int i = 0; i < rcsjets::COUNT; i++)
	{
		if (set & rcsjets::Bit( i )) r += std::string( rcsjets::Jets()[i].name ) + " ";
	}
	return r;
}

static void test_rcs_jets( void )
{
	using namespace rcsjets;
	const int ROLL_AXIS = ROT_ROLL;
	const VECTOR3 cg = _V( 0.0, 0.0, 0.0 );
	CHECK( COUNT == 44 );
	int primary = 0, vernier = 0, fwd = 0;
	for (int i = 0; i < COUNT; i++)
	{
		primary += Jets()[i].vernier ? 0 : 1;
		vernier += Jets()[i].vernier ? 1 : 0;
		fwd += (Jets()[i].tank == TANK_FWD) ? 1 : 0;
		CHECK( (Len3( Jets()[i].dir ) > 0.9) && (Len3( Jets()[i].dir ) < 1.1) );// not exactly unit vectors in the data
		CHECK( Jets()[i].thrust > 90.0 );
		CHECK( Find( Jets()[i].name ) == i );
	}
	CHECK( primary == PRIMARY_COUNT );
	CHECK( vernier == 6 );
	CHECK( fwd == 16 );// 14 primary and 2 vernier
	CHECK( Find( "L2U" ) >= 0 );
	CHECK( Find( "XXX" ) == -1 );
	CHECK_NEAR( Jets()[Find( "F1F" )].thrust, 887.9 * 4.4482216, 5.0 );
	CHECK_NEAR( Jets()[Find( "L5D" )].thrust, 24.0 * 4.4482216, 1.0 );

	// rotations: the set turns about the axis, with little force and little moment about the other axes
	const char* axisName[3] = {"pitch", "yaw", "roll"};
	for (int axis = 0; axis < 3; axis++)
	{
		for (int sign = -1; sign <= 1; sign += 2)
		{
			for (int vern = 0; vern < 2; vern++)
			{
				const int k = vern ? 2 : 8;
				const uint64_t set = SelectRotation( axis, sign, k, vern != 0, 0, cg );
				CHECK( (Count( set ) >= 1) && (Count( set ) <= k) );
				VECTOR3 f, m;
				SetWrench( set, cg, f, m );
				const VECTOR3 a = RotationAxis( axis, sign );
				const double along = Dot3( m, a );
				CHECK( along > 0.0 );
				const VECTOR3 perp = m - (a * along);
				if (g_verbose) printf( "%s %+d %s: %s| along %.0f perp %.0f force %.0f\n", axisName[axis], sign, vern ? "vern" : "pri", jet_names( set ).c_str(), along, Len3( perp ), Len3( f ) );
				if (axis != ROLL_AXIS) CHECK( Len3( perp ) < ((vern ? 0.6 : 0.35) * along) );// the couple is clean (the roll is coupled with the others in the real vehicle too)
				CHECK( Len3( f ) < (0.5 * Jets()[0].thrust * k) );// the forces cancel (as far as the geometry allows)
				// the vernier jets are in the set of the vernier mode only
				for (int i = 0; i < COUNT; i++)
				{
					if (set & Bit( i )) CHECK( Jets()[i].vernier == (vern != 0) );
				}
			}
		}
	}
	// a jet that does not work is not selected, and the set still turns about the axis
	{
		const uint64_t all = SelectRotation( ROT_PITCH, 1, 8, false, 0, cg );
		const uint64_t failed = all & (~all + 1);// the lowest jet of the set
		const uint64_t other = SelectRotation( ROT_PITCH, 1, 8, false, failed, cg );
		CHECK( (other & failed) == 0 );
		CHECK( (Count( other ) >= 4) && (Count( other ) <= 8) );
	}
	// only the aft jets
	{
		const uint64_t aft = SelectRotation( ROT_PITCH, 1, 4, false, RegionMask( true ), cg );
		CHECK( (Count( aft ) >= 2) && (Count( aft ) <= 4) );
		CHECK( (aft & RegionMask( true )) == 0 );
	}
	// translations: force along the axis with little moment
	const char* trName[3] = {"fwd", "right", "up"};
	for (int axis = 0; axis < 3; axis++)
	{
		for (int sign = -1; sign <= 1; sign += 2)
		{
			const uint64_t set = SelectTranslation( axis, sign, 0, cg );
			CHECK( Count( set ) >= 2 );
			VECTOR3 f, m;
			SetWrench( set, cg, f, m );
			const VECTOR3 a = TranslationAxis( axis, sign );
			const double along = Dot3( f, a );
			if (g_verbose) printf( "trans %s %+d: %s| force %.0f of %.0f, moment %.0f\n", trName[axis], sign, jet_names( set ).c_str(), along, Len3( f ), Len3( m ) );
			CHECK( along > 3000.0 );
			CHECK( fabs( along - Len3( f ) ) < (0.1 * along) );// along the axis
			CHECK( Len3( m ) < (0.35 * along * LEVER) );
			for (int i = 0; i < COUNT; i++)
			{
				if (set & Bit( i )) CHECK( !Jets()[i].vernier );
			}
		}
	}
	// the vernier jets have a tenth of the moment or less
	for (int axis = 0; axis < 3; axis++)
	{
		const double r = VernierTorqueRatio( axis );
		CHECK( (r > 0.0) && (r < 0.1) );
	}

	// the valve: delays and minimum on-time
	{
		Valve v;
		double on = 0.0;
		const double dt = 0.001;
		// a command of 20 ms lasts at least the 80 ms (plus the delays of the valve)
		for (int i = 0; i < 1000; i++)
		{
			on += StepValve( v, (i < 20), dt, PRIMARY_DELAY_ON, PRIMARY_DELAY_OFF ) * dt;
		}
		CHECK_NEAR( on, MIN_ON_TIME - PRIMARY_DELAY_ON + PRIMARY_DELAY_OFF, 0.004 );// the command lasts 80 ms, the valve is open that time less the delay on, plus the delay off
		// a long command: its length (the delays on and off almost cancel each other)
		Valve w;
		double on2 = 0.0;
		for (int i = 0; i < 1000; i++) on2 += StepValve( w, (i < 400), dt, PRIMARY_DELAY_ON, PRIMARY_DELAY_OFF ) * dt;
		CHECK_NEAR( on2, 0.400 - PRIMARY_DELAY_ON + PRIMARY_DELAY_OFF, 0.004 );
		// the thrust is not on before the delay
		Valve z;
		double first = 0.0;
		for (int i = 0; i < 30; i++) first += StepValve( z, true, dt, PRIMARY_DELAY_ON, PRIMARY_DELAY_OFF );
		CHECK( first < 1.0 );
		// with a long step (time acceleration) the share is between 0 and 1
		Valve y;
		const double share = StepValve( y, true, 0.5, PRIMARY_DELAY_ON, PRIMARY_DELAY_OFF );
		CHECK( (share > 0.9) && (share < 1.0) );
	}

	// installation of the jets: tolerances change the direction a little, and the same seed gives the same
	disp::Mode on;
	on.tolerances = true;
	disp::Mode off;
	const int jet = Find( "L2U" );
	const VECTOR3 d0 = InstalledDirection( jet, 5, off );
	const VECTOR3 d1 = InstalledDirection( jet, 5, on );
	const VECTOR3 d2 = InstalledDirection( jet, 5, on );
	CHECK_NEAR( Len3( d1 ), 1.0, 1e-9 );
	CHECK( Len3( d1 - d0 ) > 0.0 );
	CHECK( Len3( d1 - d0 ) < (3.0 * 3.0 * SIGMA_ANGLE * 0.01745 * 1.5) );// at most 3 sigma about two axes
	CHECK( Len3( d1 - d2 ) == 0.0 );
	CHECK( Len3( InstalledPosition( jet, 5, on ) - Jets()[jet].pos ) < 0.05 );
	CHECK( Len3( InstalledPosition( jet, 5, off ) - Jets()[jet].pos ) == 0.0 );
}


/**
 * Simulation of the orbiter with the real jets: rigid body (mass and moments of inertia of an orbiter with the payload bay empty), the 44 jets
 * with their valves, the selection of the jets of the vessel (rcsjets::SelectRotation and SelectTranslation) and a phase plane controller that
 * does what the orbit DAP does (rate limits, level 1/3, 2/3, 1 by the size of the error, vernier mode with the level 0.1). It tests how the
 * jets and the control behave as a whole (the real DAP needs the Orbiter and is not in this test).
 */
struct RcsSim
{
	double mass = 100000.0;// [kg]
	double inertia[3] = {8.7e6, 9.0e6, 1.1e6};// [kg m^2] about x (pitch), y (yaw), z (roll)
	double theta[3] = {0.0, 0.0, 0.0};// attitude about the axes of the DAP (pitch up, yaw right, roll right) [deg]
	double rate[3] = {0.0, 0.0, 0.0};// [deg/s] the same axes
	double velocity[3] = {0.0, 0.0, 0.0};// [m/s] in the frame of the vessel
	double fuel = 0.0;// [kg]
	double jetSeconds = 0.0;
	double time = 0.0;
	rcsjets::Valve valve[rcsjets::COUNT];
	uint64_t failed = 0;
	bool tolerances = false;
	bool noise = false;
	uint64_t seed = 12345;
	disp::Noise gen;
	double tolThrust[rcsjets::COUNT], tolDelay[rcsjets::COUNT], fireThrust[rcsjets::COUNT], fireDelay[rcsjets::COUNT];
	std::map<std::tuple<int, int, int, int, uint64_t>, uint64_t> cache;
	double cmdRot[3] = {0.0, 0.0, 0.0};// level of the DAP with sign
	double trackRate[3] = {0.0, 0.0, 0.0};// [deg/s] rate that the attitude follows (LVLH: the orbital rate)
	double disturb[3] = {0.0, 0.0, 0.0};// [deg/s^2] angular acceleration of the environment (gravity gradient)
	int cmdTrans[3] = {0, 0, 0};// forward, right, down

	RcsSim( void )
	{
		for (int j = 0; j < rcsjets::COUNT; j++) tolThrust[j] = tolDelay[j] = fireThrust[j] = fireDelay[j] = 1.0;
	}

	void SetTolerances( bool tol, bool noiseOn )
	{
		tolerances = tol;
		noise = noiseOn;
		for (int j = 0; j < rcsjets::COUNT; j++)
		{
			const uint32_t b = disp::id::RCS_JET + (16u * (uint32_t)j);
			tolThrust[j] = tol ? disp::Rel( 1.0, rcsjets::SIGMA_THRUST, disp::Fixed( seed, b + rcsjets::TOL_THRUST ) ) : 1.0;
			tolDelay[j] = tol ? disp::Rel( 1.0, rcsjets::SIGMA_DELAY, disp::Fixed( seed, b + rcsjets::TOL_DELAY ) ) : 1.0;
		}
	}

	uint64_t RotationSet( int axis, int sign, int k, bool vernier )
	{
		const std::tuple<int, int, int, int, uint64_t> key( axis, sign, k, vernier ? 1 : 0, failed );
		const auto it = cache.find( key );
		if (it != cache.end()) return it->second;
		return cache[key] = rcsjets::SelectRotation( axis, sign, k, vernier, failed, _V( 0.0, 0.0, 0.0 ) );
	}

	uint64_t TranslationSet( int axis, int sign )
	{
		const std::tuple<int, int, int, int, uint64_t> key( axis + 10, sign, 0, 0, failed );
		const auto it = cache.find( key );
		if (it != cache.end()) return it->second;
		return cache[key] = rcsjets::SelectTranslation( axis, sign, failed, _V( 0.0, 0.0, 0.0 ) );
	}

	/** One step: the commands select the jets, the valves open, the body moves. */
	void Step( double dt )
	{
		using namespace rcsjets;
		uint64_t on = 0;
		for (int i = 0; i < 3; i++)
		{
			if (fabs( cmdRot[i] ) > 0.0001)
			{
				bool vern;
				const int k = RotationJetCount( i, fabs( cmdRot[i] ), vern );
				on |= RotationSet( i, (cmdRot[i] > 0.0) ? 1 : -1, k, vern );
			}
			if (cmdTrans[i] != 0) on |= TranslationSet( i, (i == 2) ? -cmdTrans[i] : cmdTrans[i] );
		}
		VECTOR3 f = _V( 0.0, 0.0, 0.0 ), m = _V( 0.0, 0.0, 0.0 );
		for (int j = 0; j < COUNT; j++)
		{
			const bool command = ((on & Bit( j )) != 0) && ((failed & Bit( j )) == 0);
			if (command && !valve[j].requested && noise)
			{
				fireThrust[j] = disp::Rel( 1.0, NOISE_THRUST, gen.Normal() );
				fireDelay[j] = disp::Rel( 1.0, NOISE_DELAY, gen.Normal() );
			}
			const bool vern = Jets()[j].vernier;
			const double dly = tolDelay[j] * fireDelay[j];
			const double share = StepValve( valve[j], command, dt, (vern ? VERNIER_DELAY_ON : PRIMARY_DELAY_ON) * dly, (vern ? VERNIER_DELAY_OFF : PRIMARY_DELAY_OFF) * dly );
			if (share <= 0.0) continue;
			const double level = share * tolThrust[j] * fireThrust[j];
			f = f + (Force( j ) * level);
			m = m + (Moment( j, _V( 0.0, 0.0, 0.0 ) ) * level);
			fuel += level * Jets()[j].thrust * dt / ((vern ? VERNIER_ISP : PRIMARY_ISP) * 9.80665);
			jetSeconds += share * dt;
		}
		// rotation in the frame of the vessel; the axes of the DAP: pitch up = -x, yaw right = +y, roll right = -z
		const double w[3] = {-rate[0], rate[1], -rate[2]};
		const double alpha[3] = {m.x / inertia[0], m.y / inertia[1], m.z / inertia[2]};// [rad/s^2]
		for (int i = 0; i < 3; i++)
		{
			const double sgn = (i == 1) ? 1.0 : -1.0;
			const double nw = w[i] + (alpha[i] * DEG * dt) + (sgn * disturb[i] * dt);
			const double sign = (i == 1) ? 1.0 : -1.0;
			theta[i] += sign * 0.5 * (w[i] + nw) * dt;
			rate[i] = sign * nw;
		}
		velocity[0] += f.x / mass * dt;
		velocity[1] += f.y / mass * dt;
		velocity[2] += f.z / mass * dt;
		time += dt;
	}

	// phase plane controller of the DAP (the logic of OrbitDAP::RotationControl): rate error against a limit, level by the size of the error
	double attDb = 1.0, rateDb = 0.2, rateLimit = 0.1, maxRate = 0.5, gain = 0.25;
	bool vernierMode = false;
	void Control( const double* target )
	{
		for (int i = 0; i < 3; i++)
		{
			const double err = target[i] - theta[i];
			double wdes = trackRate[i] + (gain * err);
			wdes = (wdes > maxRate) ? maxRate : ((wdes < -maxRate) ? -maxRate : wdes);
			if ((fabs( err ) < attDb) && (fabs( rate[i] - trackRate[i] ) < rateDb) && !vernierMode) wdes = trackRate[i];
			const double rerr = wdes - rate[i];
			const double limit = vernierMode ? 0.02 : (((fabs( err ) < attDb) && (fabs( wdes - trackRate[i] ) < 1e-9)) ? 0.05 : rateLimit);
			if (fabs( rerr ) > limit)
			{
				double level = vernierMode ? 0.1 : 1.0;
				if (!vernierMode)
				{
					const double scale = fabs( rerr ) / limit;
					if (scale < 2.0) level = 1.0 / 3.0;
					else if (scale < 5.0) level = 0.667;
				}
				cmdRot[i] = (rerr > 0.0) ? level : -level;
			}
			else cmdRot[i] = 0.0;
		}
	}

	void Run( double seconds, const double* target, double dt = 0.04 )
	{
		const int n = static_cast<int>(seconds / dt);
		double moving[3] = {target[0], target[1], target[2]};
		for (int i = 0; i < n; i++)
		{
			for (int a = 0; a < 3; a++) moving[a] = target[a] + (trackRate[a] * time);
			Control( moving );
			Step( dt );
		}
	}
};

static void test_rcs_closed_loop( void )
{
	using namespace rcsjets;
	const double zero[3] = {0.0, 0.0, 0.0};
	const char* an[3] = {"pitch", "yaw", "roll"};

	// 1. hold: an error of 2 degrees in each axis is removed, the rates settle in the deadband and the fuel use is small
	for (int mode = 0; mode < 3; mode++)
	{
		RcsSim sim;
		if (mode == 1) sim.SetTolerances( true, false );// tolerances of the parts
		if (mode == 2) sim.SetTolerances( true, true );// and noise of each firing
		sim.theta[0] = 2.0;
		sim.theta[1] = -2.0;
		sim.theta[2] = 1.5;
		sim.Run( 240.0, zero );
		if (g_verbose) printf( "hold %d: err %.2f %.2f %.2f rate %.3f %.3f %.3f fuel %.2f kg, jet seconds %.1f, v %.3f %.3f %.3f\n", mode, sim.theta[0], sim.theta[1], sim.theta[2], sim.rate[0], sim.rate[1], sim.rate[2], sim.fuel, sim.jetSeconds, sim.velocity[0], sim.velocity[1], sim.velocity[2] );
		for (int i = 0; i < 3; i++)
		{
			CHECK( fabs( sim.theta[i] ) < 1.2 );
			CHECK( fabs( sim.rate[i] ) < 0.3 );
		}
		CHECK( sim.fuel < 25.0 );// 6 degrees of error removed with the minimum pulses of 80 ms (a better controller uses less: the DAP will be tuned)
		CHECK( sim.fuel > 0.1 );
	}

	// 2. the vernier mode: a small error removed with the vernier jets, with much less fuel than the primary mode
	{
		RcsSim pri, ver;
		pri.theta[0] = ver.theta[0] = 0.8;
		pri.attDb = ver.attDb = 0.2;
		ver.vernierMode = true;
		pri.Run( 240.0, zero );
		ver.Run( 240.0, zero );
		if (g_verbose) printf( "vernier: err %.3f rate %.4f fuel %.3f kg (primary %.3f, err %.3f)\n", ver.theta[0], ver.rate[0], ver.fuel, pri.fuel, pri.theta[0] );
		CHECK( fabs( ver.theta[0] ) < 0.35 );
		CHECK( ver.fuel < pri.fuel );
		for (int j = 0; j < COUNT; j++) CHECK( (ver.valve[j].commanded == false) || Jets()[j].vernier );// only vernier jets
	}

	// 3. a rotation of 5 degrees in each axis: the target is reached and the cross coupling (translation) stays small
	{
		RcsSim sim;
		const double target[3] = {5.0, -5.0, 5.0};
		sim.Run( 300.0, target );
		if (g_verbose) printf( "maneuver: theta %.2f %.2f %.2f rate %.3f %.3f %.3f fuel %.2f v %.3f %.3f %.3f\n", sim.theta[0], sim.theta[1], sim.theta[2], sim.rate[0], sim.rate[1], sim.rate[2], sim.fuel, sim.velocity[0], sim.velocity[1], sim.velocity[2] );
		for (int i = 0; i < 3; i++)
		{
			CHECK( fabs( sim.theta[i] - target[i] ) < 1.2 );
			CHECK( fabs( sim.rate[i] ) < 0.3 );
		}
		const double dv = sqrt( (sim.velocity[0] * sim.velocity[0]) + (sim.velocity[1] * sim.velocity[1]) + (sim.velocity[2] * sim.velocity[2]) );
		CHECK( dv < 0.5 );// the jets of the rotations cancel their forces (as far as the geometry allows)
	}

	// 4. every jet that works can fail: the control still holds (the jets are selected again)
	{
		RcsSim healthy;
		healthy.theta[0] = 3.0;
		healthy.Run( 240.0, zero );
		int controllable = 0;
		for (int j = 0; j < PRIMARY_COUNT + 6; j++)
		{
			if (Jets()[j].vernier) continue;
			RcsSim sim;
			sim.failed = Bit( j );
			sim.theta[0] = 3.0;
			sim.theta[1] = -3.0;
			sim.theta[2] = 2.0;
			sim.Run( 240.0, zero );
			bool ok = true;
			for (int i = 0; i < 3; i++) ok = ok && (fabs( sim.theta[i] ) < 1.5) && (fabs( sim.rate[i] ) < 0.35);
			controllable += ok ? 1 : 0;
			if (!ok && g_verbose) printf( "jet %s failed: err %.2f %.2f %.2f rate %.3f %.3f %.3f\n", Jets()[j].name, sim.theta[0], sim.theta[1], sim.theta[2], sim.rate[0], sim.rate[1], sim.rate[2] );
		}
		CHECK( controllable == PRIMARY_COUNT );// any single failure: still controllable
		// the pods lost: the forward jets alone cannot turn the vehicle about the three axes (not a failure of the test: the vehicle is lost)
		RcsSim aftOnly;
		aftOnly.failed = RegionMask( true ) & ~0ULL;
		aftOnly.theta[0] = 3.0;
		aftOnly.Run( 240.0, zero );
		CHECK( fabs( aftOnly.theta[0] ) < 1.5 );// the pods alone turn the vehicle in pitch
	}

	// 5. translation: the acceleration of each axis and the rotation that it causes (the DAP corrects it)
	for (int axis = 0; axis < 3; axis++)
	{
		RcsSim sim;
		sim.cmdTrans[axis] = 1;
		for (int i = 0; i < 25; i++) sim.Step( 0.04 );// 1 s
		sim.cmdTrans[axis] = 0;
		const double speed = fabs( sim.velocity[(axis == 0) ? 2 : ((axis == 1) ? 0 : 1)] );
		double wmax = 0.0;
		for (int i = 0; i < 3; i++) wmax = (std::max)( wmax, fabs( sim.rate[i] ) );
		if (g_verbose) printf( "trans %d: speed %.3f m/s after 1 s, rotation %.3f deg/s\n", axis, speed, wmax );
		CHECK( speed > 0.1 );// 0.1 m/s in 1 s with the force of the jets
		CHECK( speed < 0.5 );
		CHECK( wmax < 0.6 );// the rotation that a translation causes can be corrected
	}

	// 5b. attitude hold in LVLH, payload bay to Earth with the principal axes along the axes of the orbit (ZLV, Y-POP): the gravity gradient
	// has only the torque of the product of inertia (3 w^2 Ixz, about 1.5 Nm), plus a disturbance of the environment (venting, crew) of 10 Nm
	// that changes sign every 5 minutes. Real data (planning of the JSC, 1977, Table II): the vernier hold in LVLH uses 0.7 lb/hr at 100 nmi
	// (0.32 kg/hr); the inertial hold 3.6 lb/hr (1.6 kg/hr). The primary jets are not used for the hold (no figure published).
	for (int vern = 0; vern < 2; vern++)
	{
		RcsSim sim;
		sim.vernierMode = (vern != 0);
		sim.gain = vern ? 0.01 : 0.25;
		sim.trackRate[0] = 360.0 / 5400.0;
		const double gg = (3.0 * pow( 6.283185307 / 5400.0, 2 ) * 0.3e6 / sim.inertia[0]) * DEG;
		const double env = (10.0 / sim.inertia[0]) * DEG;
		double fuelAt = 0.0;
		for (int block = 0; block < 12; block++)
		{
			sim.disturb[0] = gg + ((block % 2) ? env : -env);
			sim.Run( 300.0, zero );
		}
		fuelAt = sim.fuel;
		if (g_verbose) printf( "LVLH hold %s, 1 hour: fuel %.2f kg (%.2f lb/hr; the real vernier hold 0.7 lb/hr), error %.2f deg, jet seconds %.1f\n", vern ? "vernier" : "primary", fuelAt, fuelAt / 0.4536, sim.theta[0] - (sim.trackRate[0] * sim.time), sim.jetSeconds );
		CHECK( fabs( sim.theta[0] - (sim.trackRate[0] * sim.time) ) < 1.5 );// it follows the orbit
		if (vern) CHECK( fuelAt < 1.0 );// within a factor 3 of the real 0.32 kg/hr: the DAP is tuned against flights
	}

	// 6. impulse of a single pulse: the minimum on-time, the fuel of one pulse of the jets is small
	{
		RcsSim sim;
		sim.cmdRot[0] = 1.0 / 3.0;
		sim.Step( 0.04 );
		sim.cmdRot[0] = 0.0;
		for (int i = 0; i < 25; i++) sim.Step( 0.04 );
		if (g_verbose) printf( "one pulse: rate %.3f deg/s, fuel %.3f kg\n", sim.rate[0], sim.fuel );
		CHECK( sim.rate[0] > 0.0 );// the minimum impulse of 80 ms lasts beyond the 40 ms of the command
		CHECK( sim.fuel > 0.01 );
		CHECK( sim.fuel < 1.0 );
	}
}


/**
 * The vernier jets against the load of the arm and against empty tanks. The flight of 2026-11-01 (LDEF on the arm, 102757 kg, the tanks of the forward module and of the right pod empty)
 * is the model: the moments of inertia are the ones of the log of the DAP (pmi), the load of the arm is a constant torque about one axis (the limit of the arm at the end effector
 * is 12 lb of shear and 160 ft-lb of bending, about 1 kN m at the shoulder at most), the empty tanks take their jets out of the selection as the vessel does.
 */
static void test_rcs_arm_and_dry( void )
{
	using namespace rcsjets;
	const char* an[3] = {"pitch", "yaw", "roll"};
	const double zero[3] = {0.0, 0.0, 0.0};
	const double pmi[3] = {118.1, 112.3, 19.0};
	const double loadedMass = 102757.0;

	// authority of the vernier jets (the set of 2 that the DAP selects) and of the primary couple of the lowest level
	double ver[3];
	for (int a = 0; a < 3; a++)
	{
		ver[a] = VernierTorque( a );
		VECTOR3 f, m;
		SetWrench( SelectRotation( a, 1, (a == ROT_ROLL) ? 2 : 2, false, 0, _V( 0.0, 0.0, 0.0 ) ), _V( 0.0, 0.0, 0.0 ), f, m );
		if (g_verbose) printf( "authority %s: vernier %.0f N m (%.4f deg/s^2 with the loaded inertia), primary couple %.0f N m\n", an[a], ver[a], ver[a] / (loadedMass * pmi[a]) * (180.0 / 3.14159265358979), Dot3( m, RotationAxis( a, 1 ) ) );
		CHECK( ver[a] > 50.0 );
	}

	// the vernier jets: pitch and yaw have large authority, the roll has short arms (the values are the ones of the model of the 2026-11-01 flight)
	CHECK( ver[0] > 2000.0 );
	CHECK( ver[1] > 2000.0 );
	CHECK( ver[2] > 400.0 );
	CHECK( ver[2] < 600.0 );
	CHECK( ver[2] < (0.25 * ver[0]) );

	// 1. constant torque of the arm about one axis, vernier hold: below the authority it holds, above it the attitude leaves
	for (int a = 0; a < 3; a++)
	{
		const double loads[] = {0.0, 100.0, 200.0, 400.0, 600.0, 1000.0};
		for (double T : loads)
		{
			RcsSim sim;
			sim.mass = loadedMass;
			for (int i = 0; i < 3; i++) sim.inertia[i] = loadedMass * pmi[i];
			sim.vernierMode = true;
			sim.gain = 0.01;
			sim.disturb[a] = (T / sim.inertia[a]) * (180.0 / 3.14159265358979);
			double peak = 0.0;
			for (int block = 0; block < 24; block++)
			{
				sim.Run( 5.0, zero );
				peak = (std::max)( peak, fabs( sim.theta[a] ) );
			}
			if (g_verbose) printf( "arm load %s %5.0f N m (%.0f%% of the vernier): peak err %.2f deg, rate %.4f, fuel %.2f kg in 120 s\n", an[a], T, 100.0 * T / ver[a], peak, sim.rate[a], sim.fuel );
			if (T <= 0.5 * ver[a]) CHECK( peak < 3.0 );// the half of the authority is held
			if (T >= 1.2 * ver[a]) CHECK( peak > 10.0 );// beyond the authority the attitude leaves (the model is consistent)
		}
	}

	// 2. the vessel without the jets of the empty tanks: forward module and right pod (the flight of 2026-11-01) in vernier and primary mode
	uint64_t dry = RegionMask( true );
	for (int j = 0; j < COUNT; j++) if (Jets()[j].tank == TANK_RIGHT) dry |= Bit( j );
	for (int mode = 0; mode < 2; mode++)
	{
		for (int a = 0; a < 3; a++)
		{
			RcsSim sim;
			sim.mass = loadedMass;
			for (int i = 0; i < 3; i++) sim.inertia[i] = loadedMass * pmi[i];
			sim.vernierMode = (mode == 0);
			sim.gain = (mode == 0) ? 0.01 : 0.25;
			sim.failed = dry;
			sim.theta[a] = 2.0;
			sim.Run( 300.0, zero );
			// the vernier jets of the left pod alone cannot turn the vehicle both ways: nothing runs away
			if (mode == 0)
			{
				CHECK( fabs( sim.theta[a] ) < 2.5 );
				CHECK( fabs( sim.rate[a] ) < 0.05 );
				CHECK( sim.fuel < 0.5 );
			}
			const int jets = Count( SelectRotation( a, 1, 2, mode == 0, dry, _V( 0.0, 0.0, 0.0 ) ) ) + Count( SelectRotation( a, -1, 2, mode == 0, dry, _V( 0.0, 0.0, 0.0 ) ) );
			if (g_verbose) printf( "dry (forward + right pod) %s %s: jets selected (+/-) %d, err %.2f deg, rate %.4f, fuel %.2f kg\n", mode ? "primary" : "vernier", an[a], jets, sim.theta[a], sim.rate[a], sim.fuel );
		}
	}
	// what the jets that are left do about the axis and about the others (the left pod alone)
	if (g_verbose)
	{
		for (int a = 0; a < 3; a++)
		{
			for (int sign = -1; sign <= 1; sign += 2)
			{
				for (int vern = 0; vern < 2; vern++)
				{
					VECTOR3 f, m;
					const uint64_t set = SelectRotation( a, sign, vern ? 2 : 4, vern != 0, dry, _V( 0.0, 0.0, 0.0 ) );
					SetWrench( set, _V( 0.0, 0.0, 0.0 ), f, m );
					const double along = Dot3( m, RotationAxis( a, sign ) );
					const VECTOR3 perp = m - (RotationAxis( a, sign ) * along);
					printf( "left pod only, %s %+d %s: %d jets, along %.0f N m, other axes %.0f N m, net force %.0f N\n", an[a], sign, vern ? "vernier" : "primary", Count( set ), along, Len3( perp ), Len3( f ) );
				}
			}
		}
	}
	// the left pod alone: pitch and yaw?
	{
		RcsSim sim;
		sim.mass = loadedMass;
		for (int i = 0; i < 3; i++) sim.inertia[i] = loadedMass * pmi[i];
		sim.failed = dry;
		sim.theta[0] = 2.0; sim.theta[1] = -2.0; sim.theta[2] = 1.5;
		sim.Run( 300.0, zero );
		if (g_verbose) printf( "dry primary all axes: err %.2f %.2f %.2f rate %.4f %.4f %.4f fuel %.2f kg\n", sim.theta[0], sim.theta[1], sim.theta[2], sim.rate[0], sim.rate[1], sim.rate[2], sim.fuel );
		// with the left pod alone some commands are ignored (the jets would turn the vehicle about the other axes more than about the commanded one): the vehicle
		// does not spin up (before the rule: 16 to 20 deg/s), it only loses the control of those directions
		for (int i = 0; i < 3; i++) CHECK( fabs( sim.rate[i] ) < 0.3 );
		CHECK( sim.fuel < 50.0 );
		for (int sign = -1; sign <= 1; sign += 2)
		{
			CHECK( SelectRotation( ROT_PITCH, sign, 4, false, dry, _V( 0.0, 0.0, 0.0 ) ) == 0 );// no pitch with the primary jets of one pod
		}
		// the vernier jets have no such rule (the jet with the largest dot product): L5D gives the pitch down, nothing gives the pitch up
		CHECK( SelectRotation( ROT_PITCH, -1, 2, true, dry, _V( 0.0, 0.0, 0.0 ) ) == Bit( Find( "L5D" ) ) );
		CHECK( SelectRotation( ROT_PITCH, 1, 2, true, dry, _V( 0.0, 0.0, 0.0 ) ) == 0 );
	}

	// 3. primary hold under the load of the arm: the use of fuel (the flight showed 5 kg/s in the primary mode)
	double fuelAt1000[3] = {0.0, 0.0, 0.0};
	for (int a = 0; a < 3; a++)
	{
		for (double T : {0.0, 300.0, 1000.0})
		{
			RcsSim sim;
			sim.mass = loadedMass;
			for (int i = 0; i < 3; i++) sim.inertia[i] = loadedMass * pmi[i];
			sim.disturb[a] = (T / sim.inertia[a]) * (180.0 / 3.14159265358979);
			sim.Run( 120.0, zero );
			CHECK( fabs( sim.theta[a] ) < 2.0 );// the primary jets hold the loads of the arm
			CHECK( fabs( sim.rate[a] ) < 0.3 );
			if (T == 0.0) CHECK( sim.fuel < 0.01 );
			if (T == 1000.0) fuelAt1000[a] = sim.fuel;
			if (g_verbose) printf( "primary hold, arm load %s %5.0f N m: err %.2f deg, fuel %.2f kg in 120 s (%.3f kg/s)\n", an[a], T, sim.theta[a], sim.fuel, sim.fuel / 120.0 );
		}
	}
	CHECK( fuelAt1000[0] < (0.2 * 120.0) );// under 0.2 kg/s about pitch and yaw at the largest load
	CHECK( fuelAt1000[1] < (0.2 * 120.0) );
	CHECK( fuelAt1000[2] > (3.0 * fuelAt1000[0]) );// the roll costs much more fuel: short arms of the jets
}


/**
 * Check of the jet selection of the vessel against the tables of the real on-orbit digital autopilot design (CSDL-R-881, On-orbit Flight Control Algorithm
 * Description, tables 1.3.2.4.1-1, -2 and -4: X translation, yaw and pitch/roll without translation). The jets of the document have numbers 1 to 38 (table 4.3.2.4-1,
 * "FD-2" configuration); they are matched to the jets of the vessel by position.
 */
static int CsdlJet( int n )
{
	static const char* names[39] = {"",
		"F1F", "F3F", "F2F", "F1L", "F3L", "F1U", "F3U", "F2U", "F1D", "F3D", "F2R", "F4R", "F2D", "F4D",
		"L1A", "L3A", "L4L", "L2L", "L3L", "L1L", "L4U", "L2U", "L1U", "L4D", "L2D", "L3D",
		"R1A", "R3A", "R4R", "R2R", "R3R", "R1R", "R4U", "R2U", "R1U", "R4D", "R2D", "R3D"};
	return rcsjets::Find( names[n] );
}

static uint64_t CsdlSet( const char* list )
{
	uint64_t set = 0;
	const char* p = list;
	while (*p)
	{
		while (*p && !isdigit( (unsigned char)*p )) p++;
		if (!*p) break;
		const int n = atoi( p );
		while (isdigit( (unsigned char)*p )) p++;
		const int j = CsdlJet( n );
		if (j >= 0) set |= rcsjets::Bit( j );
	}
	return set;
}

static void test_rcs_csdl_tables( void )
{
	using namespace rcsjets;
	const VECTOR3 cg = _V( 0.0, 0.0, 0.0 );
	// the document numbers: 38 jets, all of them found
	for (int n = 1; n <= 38; n++) CHECK( CsdlJet( n ) >= 0 );

	struct Row { const char* what; int axis; int sign; const char* jets; };
	const uint64_t tailOnly = RegionMask( true ), noseOnly = RegionMask( false );
	const Row rows[] = {
		{"yaw +  high", ROT_YAW, +1, "4, 29"}, {"yaw +  nose", ROT_YAW, +1, "4"}, {"yaw +  tail", ROT_YAW, +1, "29"},
		{"yaw -  high", ROT_YAW, -1, "11, 17"}, {"yaw -  nose", ROT_YAW, -1, "11"}, {"yaw -  tail", ROT_YAW, -1, "17"},
		{"pitch + high (no roll)", ROT_PITCH, +1, "9, 13, 21, 33"}, {"pitch + nose (no roll)", ROT_PITCH, +1, "9, 13"}, {"pitch + tail (no roll)", ROT_PITCH, +1, "21, 33"},
		// the text of the scan gives 24, 26 for "pitch - tail": both on the left pod, against 21, 33 of "pitch +" and 24, 36 of "pitch - high": a misprint of 36
		{"pitch - high (no roll)", ROT_PITCH, -1, "6, 8, 24, 36"}, {"pitch - nose (no roll)", ROT_PITCH, -1, "6, 8"}, {"pitch - tail (no roll)", ROT_PITCH, -1, "24, 36"},
		{"roll + low", ROT_ROLL, +1, "24, 33"}, {"roll + high", ROT_ROLL, +1, "24, 25, 33, 34"},
		{"roll - low", ROT_ROLL, -1, "21, 36"}, {"roll - high", ROT_ROLL, -1, "21, 22, 36, 37"}};
	for (const Row& r : rows)
	{
		const uint64_t set = CsdlSet( r.jets );
		VECTOR3 f, m;
		SetWrench( set, cg, f, m );
		const VECTOR3 a = RotationAxis( r.axis, r.sign );
		const double along = Dot3( m, a );
		const VECTOR3 perp = m - (a * along);
		// what the selection of the vessel gives for the same number of jets of the same region
		const int k = Count( set );
		const uint64_t region = strstr( r.what, "nose" ) ? noseOnly : (strstr( r.what, "tail" ) ? tailOnly : 0);
		const uint64_t mine = SelectRotation( r.axis, r.sign, k, false, region, cg );
		VECTOR3 f2, m2;
		SetWrench( mine, cg, f2, m2 );
		const double along2 = Dot3( m2, a );
		const VECTOR3 perp2 = m2 - (a * along2);
		if (g_verbose) printf( "%-24s doc: along %7.0f other %6.0f force %5.0f | vessel (%d jets): along %7.0f other %6.0f force %5.0f %s\n", r.what, along, Len3( perp ), Len3( f ), k, along2, Len3( perp2 ), Len3( f2 ), jet_names( mine ).c_str() );
		CHECK( along > 0.0 );// the jets of the document turn the vehicle the right way
		CHECK( Count( mine ) == k );
		// the vessel turns the vehicle as much as the document, or up to 7% more (the jets with the longer arm), with no more side effects
		CHECK( along2 >= (0.999 * along) );
		CHECK( along2 <= (1.07 * along) );
		CHECK( Len3( perp2 ) <= (1.01 * Len3( perp )) );
		CHECK( Len3( f2 ) <= (1.01 * Len3( f )) );
		if (r.axis == ROT_ROLL) CHECK( mine == set );// the roll: the very jets of the document
	}
}

/**
 * The commands that are ignored because the jets that are left do more harm than good. CSDL-R-881: the DAP keeps the control in the 6 degrees of freedom with any 2 jet failures,
 * except for +Y or -Y when both nose jets of that side fail (that is the only case here); in normal operation nothing is ignored, whatever region the DAP uses.
 */
static void test_rcs_ignored_commands( void )
{
	using namespace rcsjets;
	const VECTOR3 cg = _V( 0.0, 0.0, 0.0 );

	// no failures: the primary jets of the forward module alone, of the pods alone and of both have jets for all the rotations, at the lowest level of the DAP (2 jets)
	for (int a = 0; a < 3; a++)
	{
		for (int sign = -1; sign <= 1; sign += 2)
		{
			CHECK( SelectRotation( a, sign, 2, false, 0, cg ) != 0 );
			CHECK( SelectRotation( a, sign, 2, false, RegionMask( true ), cg ) != 0 );
			CHECK( SelectRotation( a, sign, 2, false, RegionMask( false ), cg ) != 0 );
			CHECK( SelectRotation( a, sign, 2, true, 0, cg ) != 0 );
			CHECK( SelectTranslation( a, sign, 0, cg ) != 0 );
		}
	}

	// failures of the primary jets
	int ignored1 = 0, ignored2 = 0;
	uint64_t pairs[8];
	int signY[8];
	for (int i = 0; i < COUNT; i++)
	{
		if (Jets()[i].vernier) continue;
		for (int a = 0; a < 3; a++)
		{
			for (int sign = -1; sign <= 1; sign += 2)
			{
				if (SelectRotation( a, sign, 2, false, Bit( i ), cg ) == 0) ignored1++;
				if (SelectTranslation( a, sign, Bit( i ), cg ) == 0) ignored1++;
			}
		}
		for (int j = i + 1; j < COUNT; j++)
		{
			if (Jets()[j].vernier) continue;
			const uint64_t x = Bit( i ) | Bit( j );
			for (int a = 0; a < 3; a++)
			{
				for (int sign = -1; sign <= 1; sign += 2)
				{
					if (SelectRotation( a, sign, 2, false, x, cg ) == 0) ignored2 += 100;// no rotation is lost
					if (SelectTranslation( a, sign, x, cg ) == 0)
					{
						if ((ignored2 < 8) && (a == 1))
						{
							pairs[ignored2] = x;
							signY[ignored2] = sign;
						}
						ignored2++;
					}
				}
			}
		}
	}
	CHECK( ignored1 == 0 );
	CHECK( ignored2 == 2 );
	if (ignored2 == 2)
	{
		CHECK( (pairs[0] == (Bit( Find( "F1L" ) ) | Bit( Find( "F3L" ) ))) && (signY[0] == 1) );
		CHECK( (pairs[1] == (Bit( Find( "F2R" ) ) | Bit( Find( "F4R" ) ))) && (signY[1] == -1) );
	}

	// a failed vernier jet: the jets that are left still answer in all the directions (the selection of the vernier jets has no rule of harm: the largest dot product with the command)
	for (int i = 0; i < COUNT; i++)
	{
		if (!Jets()[i].vernier) continue;
		for (int a = 0; a < 3; a++)
		{
			for (int sign = -1; sign <= 1; sign += 2)
			{
				const uint64_t set = SelectRotation( a, sign, 2, true, Bit( i ), cg );
				CHECK( set != 0 );
				VECTOR3 f, m;
				SetWrench( set, cg, f, m );
				CHECK( Dot3( m, RotationAxis( a, sign ) ) > 0.0 );
			}
		}
	}
}

// the jets of the entry DAP (MM 304 and 305): COM 2.22, "only the four Y-axis and six Z-axis RCS jets on each aft RCS pod are used. No X-axis or vernier jets are used",
// "a maximum of four RCS jets per pod may be fired"
static void test_rcs_vernier_joint_prediction( void )
{
	using namespace rcsjets;
	const VECTOR3 cg = _V(-0.002,1.005,4.062), inertia = _V(120.2,108.8,13.5)*96708.0;
	const VECTOR3 error = _V(0.01235,-0.00160,-0.0598), limits = _V(0.0015,0.0015,0.0015);
	uint64_t sets[3][2];
	for (int a=0; a<3; ++a) for (int sign=-1; sign<=1; sign+=2)
		sets[a][sign>0 ? 1 : 0] = SelectRotation(a,sign,2,true,0,_V(0,0,0));
	const uint64_t naive = sets[0][1] | sets[1][0] | sets[2][0];
	auto impulse = [&](uint64_t mask) {
		VECTOR3 force,moment;
		SetWrench(mask,cg,force,moment);
		return _V(-moment.x/inertia.x,moment.y/inertia.y,-moment.z/inertia.z)*(DEG*(100.0/30.0)/100.0);
	};
	auto maskFor = [&](const VECTOR3& commands) {
		uint64_t mask = 0;
		for (int a=0;a<3;++a) if (commands.data[a]) mask |= sets[a][commands.data[a]>0 ? 1 : 0];
		return mask;
	};
	CHECK(impulse(naive).x < 0.0); // positive pitch request is reversed by the shared jet union
	const VECTOR3 commands = ChooseVernierCommands(sets,nullptr,0,cg,inertia,100.0/30.0,100.0,error,limits);
	const uint64_t selected = maskFor(commands);
	CHECK(selected != naive);
	CHECK(length(error-impulse(selected)) < length(error-impulse(naive)));
	CHECK(length(error-impulse(selected)) < length(error));
	CHECK(length(ChooseVernierCommands(sets,nullptr,0,cg,inertia,100.0/30.0,100.0,limits*0.5,limits)) == 0.0);
	// No unavailable jet may be requested and neither live valve state nor
	// maximum physical thrust may be modified by a prediction.
	Valve valves[COUNT];
	valves[0].requested = true;
	valves[0].commanded = true;
	valves[0].held = 0.04;
	const auto excluded = naive;
	for (int a=0; a<3; ++a) for (int sign=-1; sign<=1; sign+=2)
		sets[a][sign>0 ? 1 : 0] = SelectRotation(a,sign,2,true,excluded,_V(0,0,0));
	const auto allowed = ChooseVernierCommands(sets,valves,excluded,cg,inertia,100.0/30.0,100.0,error,limits);
	CHECK((maskFor(allowed)&excluded) == 0);
	CHECK(valves[0].requested && valves[0].commanded && valves[0].held == 0.04);
}

static void test_rcs_entry_jets( void )
{
	using namespace rcsjets;
	const VECTOR3 cg = _V( 0.0, 0.0, 0.0 );
	const uint64_t excluded = EntryExcludedMask();
	int y[2] = {0, 0}, z[2] = {0, 0};
	for (int i = 0; i < COUNT; i++)
	{
		const Def& d = Jets()[i];
		if (excluded & Bit( i ))
		{
			CHECK( (d.tank == TANK_FWD) || d.vernier || (d.name[2] == 'A') );
			continue;
		}
		CHECK( (d.tank != TANK_FWD) && !d.vernier );
		const int pod = (d.tank == TANK_LEFT) ? 0 : 1;
		if ((d.name[2] == 'L') || (d.name[2] == 'R')) y[pod]++;
		else if ((d.name[2] == 'U') || (d.name[2] == 'D')) z[pod]++;
		else CHECK( false );
	}
	for (int pod = 0; pod < 2; pod++)
	{
		CHECK( y[pod] == 4 );
		CHECK( z[pod] == 6 );
	}

	// every rotation at every level of the DAP (2 jets or more: RotationJetCount) has jets, which turn the right way, and at most 4 fire in a pod
	for (int a = 0; a < 3; a++)
	{
		for (int sign = -1; sign <= 1; sign += 2)
		{
			for (int k = 2; k <= 6; k++)
			{
				const uint64_t set = SelectRotation( a, sign, k, false, excluded, cg );
				CHECK( set != 0 );
				CHECK( (set & excluded) == 0 );
				VECTOR3 f, m;
				SetWrench( set, cg, f, m );
				CHECK( Dot3( m, RotationAxis( a, sign ) ) > 0.0 );
				int perPod[2] = {0, 0};
				for (int i = 0; i < COUNT; i++)
				{
					if (set & Bit( i )) perPod[(Jets()[i].tank == TANK_LEFT) ? 0 : 1]++;
				}
				CHECK( (perPod[0] <= 4) && (perPod[1] <= 4) );
				if (g_verbose) printf( "entry %d %+d k=%d: %s\n", a, sign, k, jet_names( set ).c_str() );
			}
		}
	}
}


// ---- electrical power system (EPSModel.h)
static void test_eps_fuel_cell( void )
{
	using namespace epsmodel;
	Eps e;
	FuelCell& fc = e.fc[0];
	fc.on = true;
	fc.runTime = FC_START_TIME;
	// the curve of the figure 2-14 of JSC-12770 (read from the figure: 0.12 V)
	static const double PTS[][2] = {{100, 31.4}, {200, 30.28}, {300, 29.38}, {400, 28.75}, {500, 28.2}, {600, 27.65}, {700, 27.15}};
	for (const auto& p : PTS) CHECK_NEAR( FcVoltage( fc, p[0] ), p[1], 0.12 );
	CHECK_NEAR( FcVoltage( fc, 0.0 ), 36.5, 1e-9 );// no load
	for (double i = 1.0; i < 700.0; i += 7.0) CHECK( FcVoltage( fc, i ) > FcVoltage( fc, i + 7.0 ) );
	for (double i : {10.0, 63.0, 234.0, 419.0, 577.0}) CHECK_NEAR( FcCurrent( fc, FcVoltage( fc, i ) ), i, 0.01 );
	CHECK( FcCurrent( fc, 5.0 ) == FcCap( fc ) );// a short: the cell gives its maximum
	CHECK( FcCurrent( fc, 37.0 ) == 0.0 );// the diode: no current into the cell
	// the powers of the manual: 2 kW = 63 A (31.9 V), 7 kW = 234 A, 12 kW = 419 A (the minimum of 27.5 V at 12 kW)
	for (double p : {2000.0, 7000.0, 10000.0, 12000.0})
	{
		double lo = 1.0, hi = 800.0;
		for (int k = 0; k < 60; k++)
		{
			const double mid = 0.5 * (lo + hi);
			if (FcPower( fc, mid ) < p) lo = mid; else hi = mid;
		}
		const double v = FcVoltage( fc, lo );
		CHECK( (v >= 27.5) && (v <= 32.5) );
		if (p == 2000.0) CHECK_NEAR( lo, 63.0, 3.0 );
		if (p == 7000.0) CHECK_NEAR( lo, 234.0, 6.0 );
		if (p == 10000.0) CHECK_NEAR( lo, 350.0, 12.0 );
		if (p == 12000.0) CHECK_NEAR( lo, 419.0, 8.0 );
	}
	// the reactants of the table of the manual (7 kW: 5.026 and 0.6335 lb/hr; 12 kW: 9.072 and 1.145)
	CHECK_NEAR( 234.0 * FC_O2_PER_AMP, 5.026, 0.1 );
	CHECK_NEAR( 234.0 * FC_H2_PER_AMP, 0.6335, 0.02 );
	CHECK_NEAR( 419.0 * FC_O2_PER_AMP, 9.072, 0.2 );
	CHECK_NEAR( 419.0 * FC_H2_PER_AMP, 1.145, 0.03 );
	CHECK_NEAR( 63.0 * FC_O2_PER_AMP, 1.372, 0.05 );
	// a cold cell (a start from 40 F): the resistance of the electrolyte is several times the one at the set point, so the voltage at a current is lower, but the cell is not dead: "a stopped cell
	// can give some power without a start procedure" (JSC-12770 2.6); the heating of the start: 40 F to 187 F in 15 minutes (2.4.12), the startup heaters work until then
	CHECK_NEAR( FcCap( fc ), FC_MAX_CURRENT, 1e-9 );
	{
		FuelCell cold{};
		cold.on = true;
		cold.startT = FC_COLD_F;
		cold.runTime = 0.0;
		CHECK( FcResistance( cold ) > 3.0 * FC_R );
		CHECK( FcVoltage( cold, 200.0 ) < FcVoltage( fc, 200.0 ) - 1.0 );
		CHECK( FcVoltage( cold, 200.0 ) > 24.0 );
		CHECK( FcStartupHeaterOn( cold ) );
		cold.runTime = 899.0;
		CHECK( FcStartupHeaterOn( cold ) );
		cold.runTime = 900.0;
		CHECK_NEAR( FcStackTemp( cold ), FC_READY_STACK_F, 0.5 );
		CHECK( !FcStartupHeaterOn( cold ) );
		CHECK_NEAR( FcResistance( fc ), FC_R, 0.01 * FC_R );
		cold.runTime = 3000.0;// the set point of the loop
		CHECK_NEAR( FcStackTemp( cold ), FC_STACK_F, 2.0 );
	}
	// the degradation between the purges: 1.2 V in 8 hours of a load of STS-1, 0.5 V asks for a purge, a purge brings it back
	const double v0 = FcVoltage( fc, 234.0 );
	fc.ampHours = 1250.0;
	CHECK_NEAR( v0 - FcVoltage( fc, 234.0 ), 1.2, 0.01 );
	CHECK( FcNeedsPurge( fc ) );
	fc.ampHours = 400.0;
	CHECK( !FcNeedsPurge( fc ) );
	e.Purge( 0 );
	CHECK_NEAR( FcVoltage( fc, 234.0 ), v0, 1e-12 );
	fc.ampHours = 1.0e9;
	CHECK_NEAR( Degradation( fc ), FC_DEG_MAX, 1e-12 );// the limit
	fc.on = false;
	CHECK( FcCurrent( fc, 20.0 ) == 0.0 );
}

// sum of the power dissipated in the branches (the drop on each one by its current)
static double eps_losses( const epsmodel::Eps& e )
{
	double p = 0.0;
	for (int k = 0; k < epsmodel::BRANCH_COUNT; k++) p += e.br[k].current * (e.volt[e.br[k].a] - e.volt[e.br[k].b]);
	return p;
}

static void test_eps_noise( void )
{
	// the jitter has the sigma that was asked for, a zero mean, and it is correlated in time (it is not white)
	epsnoise::Jitter j;
	unsigned int seed = 12345u;
	auto normal = [&seed]()
	{
		double s = 0.0;
		for (int i = 0; i < 12; i++)
		{
			seed = (seed * 1664525u) + 1013904223u;
			s += static_cast<double>(seed >> 8) / 16777216.0;
		}
		return s - 6.0;
	};
	double sum = 0.0, sum2 = 0.0, prod = 0.0, prev = 0.0;
	const int N = 200000;
	for (int i = 0; i < N; i++)
	{
		const double x = j.Step( 0.05, 2.0, 0.5, normal() );
		sum += x;
		sum2 += x * x;
		prod += x * prev;
		prev = x;
	}
	const double mean = sum / N;
	const double sd = std::sqrt( (sum2 / N) - (mean * mean) );
	CHECK( fabs( mean ) < 0.1 );
	CHECK( (sd > 1.8) && (sd < 2.2) );
	const double corr = (prod / N) / (sd * sd);
	CHECK( (corr > 0.85) && (corr < 0.95) );// exp(-0.05 / 0.5) = 0.905

	// the offsets of the assembly are fixed, inside the amplitude and not all the same
	bool same = true;
	for (int i = 0; i < 9; i++)
	{
		const double a = epsnoise::AssemblyOffset( i, 0.6 );
		CHECK( fabs( a ) <= 0.6 );
		CHECK( a == epsnoise::AssemblyOffset( i, 0.6 ) );
		if (fabs( a - epsnoise::AssemblyOffset( 0, 0.6 ) ) > 1.0e-9) same = false;
	}
	CHECK( !same );
}


static void test_eps_solver_stress( void )
{
	// the connections and the cells change at random (a worse use than any the crew makes): the solution is found in almost every step, and never a wrong one
	using namespace epsmodel;
	unsigned int seed = 7u;
	auto rnd = [&seed]( int n )
	{
		seed = (seed * 1664525u) + 1013904223u;
		return static_cast<int>((seed >> 8) % static_cast<unsigned int>(n));
	};
	int total = 0, bad = 0;
	for (int trial = 0; trial < 12; trial++)
	{
		Eps e;
		e.AddLoad( N_MNA, 5000.0 );
		e.AddLoad( N_MNB, 5200.0 );
		e.AddLoad( N_MNC, 4300.0 );
		e.AddLoad( N_ESS1BC, 300.0 );
		e.AddLoad( N_ESS2CA, 300.0 );
		e.AddLoad( N_ESS3AB, 300.0 );
		e.StartNominal();
		for (int s = 0; s < 300; s++)
		{
			if ((s % 30) == 0)
			{
				const int k = rnd( BRANCH_COUNT );
				e.br[k].closed = !e.br[k].closed;
			}
			e.Step( 1.0 / 30.0 );
			total++;
			if (!e.converged) bad++;
			for (int n = 0; n < NODE_COUNT; n++) CHECK( (e.volt[n] >= 0.0) && (e.volt[n] <= V_MAX + 1.0e-9) );
		}
	}
	CHECK( bad * 100 < total );// less than 1% of the steps
}


// the heat of the fuel cell (the waste heat of the reaction against a coolant loop of a given conductance, and the dual gas regulator that the flow cools) and of the cables (I^2 R against the
// cooling of the air, the resistance that grows with the temperature): the limits of the manual (7 kW without a limit in time, 12 kW for 15 minutes, 10 kW for an hour at the regulator) come
// out of the physics and not out of timers
// the supply of the electronics of a main bus: lost below the minimum voltage after the hold time, back a second after the voltage is over the minimum with the margin
static void test_eps_supply( void )
{
	epsmodel::SupplyState st;
	epsmodel::SupplyStep( st, 28.0, 1.0 );
	CHECK( !st.lost );
	epsmodel::SupplyStep( st, 20.0, epsmodel::LOAD_HOLD * 0.5 );// a dip shorter than the hold time is not felt
	epsmodel::SupplyStep( st, 28.0, 0.1 );
	CHECK( !st.lost && (st.underTime == 0.0) );
	epsmodel::SupplyStep( st, 20.0, epsmodel::LOAD_HOLD * 0.6 );
	epsmodel::SupplyStep( st, 20.0, epsmodel::LOAD_HOLD * 0.6 );// the sum is over the hold time
	CHECK( st.lost );
	// at the voltage between the minimum and the restart voltage it stays lost
	for (int i = 0; i < 100; i++) epsmodel::SupplyStep( st, epsmodel::BUS_MIN_V + (0.5 * epsmodel::LOAD_RESTART_MARGIN), 0.1 );
	CHECK( st.lost );
	// and returns after the delay (not before)
	double t = 0.0;
	while (st.lost && (t < 10.0))
	{
		epsmodel::SupplyStep( st, epsmodel::BUS_MIN_V + epsmodel::LOAD_RESTART_MARGIN + 0.1, 0.05 );
		t += 0.05;
	}
	CHECK( !st.lost );
	CHECK_NEAR( t, epsmodel::LOAD_RESTART_DELAY, 0.06 );
}

static void test_eps_heat( void )
{
	using namespace epsmodel;
	// the time that one cell carries a power until the stack reaches its design temperature, or the regulator freezes (the first of them), at the most the horizon
	struct Overload { double stackAt = -1.0, regulatorAt = -1.0, amps = 0.0, regulatorEnd = 0.0; };
	auto run = []( double powerPerBus, int cellsOn, double horizon ) {
		Eps e;
		for (int k = 0; k < 3; k++) e.AddLoad( N_MNA + k, powerPerBus );
		e.StartNominal();
		for (int k = 0; k < 3; k++) e.fc[k].on = (cellsOn == 3) || (k == 0) || ((cellsOn == 2) && (k == 2));
		e.br[BR_TIE_AB].closed = e.br[BR_TIE_BC].closed = e.br[BR_TIE_CA].closed = true;
		Overload o;
		for (double t = 0.0; t < horizon; t += 5.0)
		{
			e.Step( 5.0 );
			const FuelCell& f = e.fc[0];
			o.amps = f.current;
			o.regulatorEnd = f.regT;
			if ((o.stackAt < 0.0) && (FcStackTemp( f ) >= FC_STACK_LIMIT_F)) o.stackAt = t;
			if ((o.regulatorAt < 0.0) && (f.regT <= FC_REG_FREEZE_F)) o.regulatorAt = t;
		}
		return o;
	};
	constexpr double HOUR = 3600.0, MINUTE = 60.0;
	{
		// 7 kW a cell (the continuous power of the manual): for two hours nothing heats beyond the set point and nothing freezes
		const Overload o = run( 7000.0, 3, 2.0 * HOUR );
		CHECK( (o.amps > 220.0) && (o.amps < 250.0) );
		CHECK( o.stackAt < 0.0 );
		CHECK( o.regulatorAt < 0.0 );
		CHECK( o.regulatorEnd > FC_REG_FREEZE_F + 15.0 );
	}
	{
		// 12 kW a cell (two cells carry three buses: 8 kW on a bus): the manual allows 15 minutes: the stack is warm and under the limit, the regulator has not frozen
		const Overload o = run( 8000.0, 2, 15.0 * MINUTE );
		CHECK( (o.amps > 400.0) && (o.amps < 470.0) );
		CHECK( o.stackAt < 0.0 );
		CHECK( o.regulatorAt < 0.0 );
	}
	{
		// one cell on three buses (17 kW, over 600 A: far over the 16 kW of the manual): it is lost in minutes, by the heat of the stack (before the regulator freezes)
		const Overload o = run( 5700.0, 1, 30.0 * MINUTE );
		CHECK( o.amps > 600.0 );
		CHECK( o.stackAt > 0.0 );
		CHECK( (o.stackAt > 2.0 * MINUTE) && (o.stackAt < 10.0 * MINUTE) );
		CHECK( (o.regulatorAt < 0.0) || (o.regulatorAt > o.stackAt) );
	}
	{
		// a little over 350 A (10 kW): the stack stays under its limit, but the gas that flows cools the regulator below the freezing point, in tens of minutes
		Eps e;
		e.AddLoad( N_MNA, 11000.0 );
		e.StartNominal();
		e.fc[1].on = e.fc[2].on = false;
		double freezeAt = -1.0;
		for (double t = 0.0; t < 2.0 * HOUR; t += 5.0)
		{
			e.Step( 5.0 );
			if ((freezeAt < 0.0) && (e.fc[0].regT <= FC_REG_FREEZE_F)) freezeAt = t;
			CHECK( FcStackTemp( e.fc[0] ) < FC_STACK_LIMIT_F );
		}
		CHECK( e.fc[0].current > FC_NOMINAL_MAX_I );
		CHECK( (freezeAt > 10.0 * MINUTE) && (freezeAt < 1.5 * HOUR) );
	}
	{
		// the physics, not a timer: the waste heat is the energy of the reaction that is not electricity, and a cell that stops cools its stack and warms its regulator again
		FuelCell f{};
		f.on = true;
		f.startT = FC_STACK_F;
		f.runTime = FC_START_TIME;
		f.offset = 0.0; f.ampHours = 0.0; f.degRate = 0.0;
		CHECK_NEAR( FcWasteHeat( f, 0.0 ), 0.0, 1e-9 );
		CHECK( FcWasteHeat( f, 300.0 ) > FcWasteHeat( f, 200.0 ) );
		CHECK_NEAR( FcWasteHeat( f, FC_REF_AMPS ), FC_REF_AMPS * ((FC_SERIES_CELLS * FC_CELL_TN_V) - FcVoltage( f, FC_REF_AMPS )), 1e-6 );
		CHECK_NEAR( FcStackSteadyTemp( f, 100.0 ), FC_STACK_F, 1e-9 );// the loop holds the set point at a small heat
		CHECK( FcStackSteadyTemp( f, 600.0 ) > FC_STACK_LIMIT_F );// and cannot at the heat of 17 kW
		CHECK_NEAR( FcRegulatorSteadyTemp( FC_NOMINAL_MAX_I ), FC_REG_FREEZE_F, 1e-9 );
		CHECK_NEAR( FcRegulatorSteadyTemp( 0.0 ), FC_REG_AMBIENT_F, 1e-9 );
		// the heat capacity comes from the manual: a lost coolant pump heats the stack by 60 F in 6 minutes at the heat of 7 kW
		CHECK_NEAR( FC_REF_HEAT_W * FC_COOLANT_DEAD_TIME / FC_HEAT_CAP, FC_COOLANT_HEAT_F / F_PER_K, 1e-6 );
	}
	{
		// a cable: the same current heats it to the temperature that I^2 R and the cooling give; the resistance grows with it; the insulation smokes, burns, and the circuit opens
		Branch b;
		b.a = 0; b.b = 1; b.r = R_FC_MAIN; b.tol = 1.0; b.closed = true; b.diode = false; b.vf = 0.0;
		CableSetup( b, LEN_FC_MAIN );
		CHECK( b.thermal );
		b.current = 290.0;// the current of a cell at 8 kW
		for (int k = 0; k < 720; k++) CableStep( b, 10.0 );// two hours
		CHECK( (b.tempC > AMBIENT_C + 10.0) && (b.tempC < WIRE_SMOKE_C) );
		CHECK( b.rTemp > 1.0 );
		CHECK( !b.smoke && !b.fire && !b.burnt );
		// the steady temperature: C dT/dt = 0 at I^2 R0 (1 + a (T - ambient)) = G (T - ambient)
		const double i2r0 = b.current * b.current * b.r;
		const double steady = AMBIENT_C + (i2r0 / (b.cooling - (i2r0 * COPPER_ALPHA)));
		CHECK_NEAR( b.tempC, steady, 0.5 );
		// the current goes: it cools
		b.current = 0.0;
		for (int k = 0; k < 720; k++) CableStep( b, 10.0 );
		CHECK( b.tempC < AMBIENT_C + 1.0 );
		// 800 A (the largest current of the cell): the heat outruns the cooling, the insulation smokes, then burns, then the conductor opens the circuit
		b.current = 800.0;
		double smokeAt = -1.0, fireAt = -1.0, openAt = -1.0;
		for (int k = 0; (k < 4000) && (openAt < 0.0); k++)
		{
			CableStep( b, 5.0 );
			if (b.smoke && (smokeAt < 0.0)) smokeAt = k * 5.0;
			if (b.fire && (fireAt < 0.0)) fireAt = k * 5.0;
			if (b.burnt) openAt = k * 5.0;
		}
		CHECK( (smokeAt > 0.0) && (fireAt > smokeAt) && (openAt > fireAt) );
		CHECK( !b.closed );
		// a device with a given resistance (the RPC of an essential bus) is not a cable
		Branch d;
		d.a = 0; d.b = 1; d.r = R_ESS_MN; d.tol = 1.0; d.closed = true;
		CableSetup( d, 0.0 );
		CHECK( !d.thermal );
	}
	{
		// in the network: a load that is more than the cells give heats the cable of its cell until it smokes
		Eps e;
		e.AddLoad( N_MNA, 19000.0 );
		e.StartNominal();
		e.fc[1].on = e.fc[2].on = false;
		CHECK( e.br[BR_FC_MAIN].thermal );
		double t = 0.0;
		while ((t < 4.0 * 3600.0) && !e.br[BR_FC_MAIN].smoke)
		{
			e.Step( 10.0 );
			t += 10.0;
			e.fc[0].regT = FC_REG_AMBIENT_F;// (the regulator and the stack are not the subject here)
			e.fc[0].overheatF = 0.0;
		}
		CHECK( e.fc[0].current > 600.0 );
		CHECK( e.br[BR_FC_MAIN].tempC > AMBIENT_C + 100.0 );
	}
}

static void test_eps_network( void )
{
	using namespace epsmodel;
	{
		// three fuel cells, 7 kW on each main bus, the ties open: each cell carries its own bus
		Eps e;
		const int a = e.AddLoad( N_MNA, 7000.0 ), b = e.AddLoad( N_MNB, 7000.0 ), c = e.AddLoad( N_MNC, 7000.0 );
		e.StartNominal();
		CHECK( e.converged );
		for (int k = 0; k < 3; k++)
		{
			CHECK_NEAR( e.fc[k].current, e.fc[0].current, 0.01 );
			CHECK( (e.fc[k].current > 225.0) && (e.fc[k].current < 245.0) );
			CHECK( (e.volt[N_MNA + k] > 28.0) && (e.volt[N_MNA + k] < 30.0) );// the main bus of the manual: 28 to 30 V
			CHECK( e.volt[N_FC1 + k] > e.volt[N_MNA + k] );// the drop of the cable
			CHECK_NEAR( e.volt[N_FC1 + k] - e.volt[N_MNA + k], e.br[BR_FC_MAIN + k].current * R_FC_MAIN, 1e-4 );
			CHECK( e.volt[N_ESS1BC + k] > 28.5 );// the essential buses are on
		}
		CHECK_NEAR( e.load[a].current * e.volt[N_MNA], 7000.0, 1.0 );
		CHECK_NEAR( e.load[b].current * e.volt[N_MNB], 7000.0, 1.0 );
		CHECK_NEAR( e.load[c].current * e.volt[N_MNC], 7000.0, 1.0 );
		// the energy: what the cells make is what the loads use and the branches dissipate
		CHECK_NEAR( e.GeneratedPower() - e.LoadPower() - eps_losses( e ), 0.0, 1.0 );
		CHECK( !e.MainBusUndervolts() );
		CHECK( !e.SmAlertVoltage() );
		// the current of the cell of a bus
		CHECK_NEAR( e.br[BR_FC_MAIN].current, e.fc[0].current, 0.01 );
	}
	{
		// loss of a cell with the ties closed: the two others carry the load of three
		Eps e;
		e.AddLoad( N_MNA, 7000.0 );
		e.AddLoad( N_MNB, 7000.0 );
		e.AddLoad( N_MNC, 7000.0 );
		e.StartNominal();
		const double v3 = e.volt[N_MNB];
		e.fc[1].on = false;
		e.br[BR_TIE_AB].closed = e.br[BR_TIE_BC].closed = true;
		e.Settle( 30 );
		CHECK( e.converged );
		CHECK_NEAR( e.fc[1].current, 0.0, 1e-9 );
		CHECK_NEAR( e.fc[0].current, e.fc[2].current, 3.0 );
		CHECK( (e.fc[0].current > 340.0) && (e.fc[0].current < 380.0) );// 10 kW each: the longest continuous load of a cell (350 A)
		CHECK( e.volt[N_MNB] < v3 );
		CHECK_NEAR( e.volt[N_MNB], e.volt[N_MNA], 0.2 );
		CHECK( !e.MainBusUndervolts() );
		CHECK_NEAR( e.GeneratedPower() - e.LoadPower() - eps_losses( e ), 0.0, 1.0 );
		// and the ties open: the bus of the dead cell has no power, its load drops out
		e.br[BR_TIE_AB].closed = e.br[BR_TIE_BC].closed = false;
		e.Settle( 30 );
		CHECK( e.volt[N_MNB] < 1.0 );
		CHECK( e.load[1].dropped || (e.load[1].current * e.volt[N_MNB] < 1.0) );
		CHECK( e.MainBusUndervolts() );
		CHECK( e.SmAlertVoltage() );
		CHECK( e.volt[N_ESS2CA] > 28.0 );// its essential bus is fed from the other buses
		CHECK( e.volt[N_MNA] > 28.0 );// the others are not affected
	}
	{
		// the cells share the load by their curves: a cell with a better stack carries more
		Eps e;
		e.AddLoad( N_MNA, 7000.0 );
		e.AddLoad( N_MNB, 7000.0 );
		e.AddLoad( N_MNC, 7000.0 );
		e.br[BR_TIE_AB].closed = e.br[BR_TIE_BC].closed = e.br[BR_TIE_CA].closed = true;
		e.StartNominal();
		for (int k = 1; k < 3; k++) CHECK_NEAR( e.fc[k].current, e.fc[0].current, 1.0 );
		e.fc[0].offset = 0.3;
		e.Settle( 30 );
		CHECK( e.converged );
		CHECK( e.fc[0].current > (e.fc[1].current + 25.0) );
		CHECK( e.fc[0].current < (e.fc[1].current + 50.0) );
		CHECK_NEAR( e.fc[1].current, e.fc[2].current, 1.0 );
	}
	{
		// the resistance of a cable grows (a burnt line): the bus falls, the cell and its terminal stay
		Eps e;
		e.AddLoad( N_MNA, 7000.0 );
		e.StartNominal();
		const double v0 = e.volt[N_MNA];
		e.br[BR_FC_MAIN].tol = 12.0;
		e.Settle( 30 );
		CHECK( e.converged );
		CHECK( (e.volt[N_MNA] < 26.4) && (e.volt[N_MNA] > 24.0) );
		CHECK( e.volt[N_FC1] > v0 - 1.0 );
		CHECK( e.MainBusUndervolts() );
		CHECK( e.SmAlertVoltage() );
		CHECK( e.fc[0].current > 255.0 );// more current for the same power
		CHECK_NEAR( e.GeneratedPower() - e.LoadPower() - eps_losses( e ), 0.0, 1.0 );
	}
	{
		// the essential bus: from its own cell, and from the main buses if the cell is lost
		Eps e;
		const int l = e.AddLoad( N_ESS1BC, 500.0 );
		e.AddLoad( N_MNA, 7000.0 );
		e.AddLoad( N_MNB, 7000.0 );
		e.AddLoad( N_MNC, 7000.0 );
		e.StartNominal();
		CHECK( e.br[BR_ESS_FC].current > 15.0 );// from cell 1
		CHECK_NEAR( e.br[BR_ESS_MN].current + e.br[BR_ESS_MN + 1].current, 0.0, 1e-9 );
		e.fc[0].on = false;
		e.Settle( 30 );
		CHECK( e.converged );
		CHECK_NEAR( e.br[BR_ESS_FC].current, 0.0, 1e-6 );
		CHECK( (e.volt[N_ESS1BC] > 28.0) && (e.volt[N_ESS1BC] < 29.5) );
		CHECK_NEAR( e.br[BR_ESS_MN].current + e.br[BR_ESS_MN + 1].current, e.load[l].current, 0.01 );
		CHECK_NEAR( e.br[BR_ESS_MN].current, e.br[BR_ESS_MN + 1].current, 1.0 );// the two sources share
		CHECK( !e.load[l].dropped );
	}
}

static void test_eps_protection( void )
{
	using namespace epsmodel;
	{
		// a short of a load of 10 A (RPC): the device trips at once and the bus comes back
		Eps e;
		e.AddLoad( N_MNA, 7000.0 );
		const int s = e.AddLoad( N_MNA, 100.0, 10.0 );
		e.StartNominal();
		const double v0 = e.volt[N_MNA];
		e.load[s].shortR = 0.05;
		e.Step( 0.1 );
		CHECK( e.load[s].tripped );
		CHECK_NEAR( e.volt[N_MNA], v0, 0.05 );// the device cleared it inside the step: the bus is back at the end of it
		e.Step( 0.1 );
		CHECK_NEAR( e.volt[N_MNA], v0, 0.05 );
		CHECK_NEAR( e.load[s].current, 0.0, 1e-9 );
		e.load[s].shortR = 0.0;
		e.ResetLoad( s );
		e.Step( 0.1 );
		CHECK( !e.load[s].tripped );
		CHECK_NEAR( e.load[s].current * e.volt[N_MNA], 100.0, 1.0 );
	}
	{
		// the RPC gives 150% for 2 to 3 seconds and then trips; below the rating it never trips
		Eps e;
		e.AddLoad( N_MNA, 7000.0 );
		const int r = e.AddLoad( N_MNA, 0.0, 10.0 );
		const int f = e.AddLoad( N_MNA, 0.0, 10.0, BUS_MIN_V, FUSE_TAU );
		e.StartNominal();
		e.load[r].shortR = e.volt[N_MNA] / 15.0;// 150%
		e.load[f].shortR = e.volt[N_MNA] / 20.0;// 200%
		double tr = -1.0, tf = -1.0;
		for (int k = 1; k <= 100; k++)
		{
			e.Step( 0.05 );
			if ((tr < 0.0) && e.load[r].tripped) tr = k * 0.05;
			if ((tf < 0.0) && e.load[f].tripped) tf = k * 0.05;
		}
		CHECK( (tr > 2.2) && (tr < 2.8) );
		CHECK( (tf > 1.7) && (tf < 2.4) );// the fuel of 6 s opens in 2 s at 200%
		Eps g;
		g.AddLoad( N_MNA, 7000.0 );
		const int ok = g.AddLoad( N_MNA, 0.0, 10.0 );
		g.StartNominal();
		g.load[ok].shortR = g.volt[N_MNA] / 9.0;// 90%
		for (int k = 0; k < 600; k++) g.Step( 1.0 );
		CHECK( !g.load[ok].tripped );
		g.load[ok].shortR = g.volt[N_MNA] / 10.5;// 105%: below the pick-up
		for (int k = 0; k < 4000; k++) g.Step( 0.05 );
		CHECK( !g.load[ok].tripped );
		g.load[ok].shortR = g.volt[N_MNA] / 13.0;// 130%: trips, but not at once
		bool tripped = false;
		for (int k = 0; k < 4000; k++)
		{
			g.Step( 0.05 );
			tripped = tripped || g.load[ok].tripped;
		}
		CHECK( tripped );
	}
	{
		// a short of the bus with no protection: the cells give their maximum and the bus collapses, the solver does not break
		Eps e;
		e.AddLoad( N_MNA, 7000.0 );
		e.AddLoad( N_MNB, 7000.0 );
		const int s = e.AddLoad( N_MNC, 0.0 );
		e.br[BR_TIE_AB].closed = e.br[BR_TIE_BC].closed = e.br[BR_TIE_CA].closed = true;
		e.StartNominal();
		e.load[s].shortR = 0.008;
		for (int k = 0; k < 30; k++)
		{
			e.Step( 0.1 );
			CHECK( e.converged );
		}
		for (int k = 0; k < 3; k++) CHECK_NEAR( e.fc[k].current, FC_MAX_CURRENT, 1.0 );
		CHECK( e.volt[N_MNA] < 24.0 );
		CHECK( e.MainBusUndervolts() );
		e.load[s].shortR = 0.0;
		e.Settle( 40 );
		CHECK( e.converged );
		CHECK( e.volt[N_MNA] > 28.0 );// it comes back
	}
	{
		// the brownout: not enough power, the loads fall under 24 V, drop out after the hold time and come back when the voltage is there
		Eps e;
		const int a = e.AddLoad( N_MNA, 14000.0 );
		const int b = e.AddLoad( N_MNA, 14000.0 );
		const int c = e.AddLoad( N_MNA, 14000.0 );
		e.br[BR_TIE_AB].closed = e.br[BR_TIE_BC].closed = e.br[BR_TIE_CA].closed = true;
		e.StartNominal();
		e.fc[1].on = e.fc[2].on = false;
		bool anyDrop = false;
		for (int k = 0; k < 100; k++)
		{
			e.Step( 0.1 );
			CHECK( e.converged );
			anyDrop = anyDrop || e.load[a].dropped || e.load[b].dropped || e.load[c].dropped;
		}
		CHECK( anyDrop );
		e.load[b].on = e.load[c].on = false;
		e.Settle( 60 );
		CHECK( !e.load[a].dropped );
		CHECK_NEAR( e.load[a].current * e.volt[N_MNA], 14000.0 * e.load[a].tolPower, 20.0 );
		CHECK( e.volt[N_MNA] > 26.4 );
	}
}

static void test_eps_inverters( void )
{
	using namespace epsmodel;
	{
		Eps e;
		e.AddLoad( N_MNA, 7000.0 );
		e.AddLoad( N_MNB, 7000.0 );
		e.AddLoad( N_MNC, 7000.0 );
		e.StartNominal();
		const double idle = e.LoadPower();
		for (int p = 0; p < 3; p++)
		{
			e.inv[p].pwrOn = e.inv[p].acOn = true;
			e.SetAcLoad( 0, p, 500.0, 0.9 );
		}
		e.Settle( 20 );
		CHECK( e.converged );
		CHECK( e.LivePhases( 0 ) == 3 );
		for (int p = 0; p < 3; p++)
		{
			CHECK_NEAR( e.inv[p].vOut, 118.0, 1e-9 );// 117 +3 -1 at the inverter terminals
			CHECK( (e.inv[p].vLoad < e.inv[p].vOut) && (e.inv[p].vLoad > 110.0) );// voltage drop on the AC phase harness
			CHECK_NEAR( e.inv[p].iOut, 500.0 / e.inv[p].vLoad, 1e-6 );
			CHECK_NEAR( e.inv[p].pCableLoss, e.inv[p].iOut * e.inv[p].iOut * e.inv[p].rAc, 1e-6 );
			const Load& l = e.load[e.inv[p].load];
			CHECK_NEAR( l.current * e.volt[N_MNA], (((500.0 * 0.9) + e.inv[p].pCableLoss) / INV_EFF) + INV_NO_LOAD, 0.5 );// the efficiency of 76.5% plus the AC cable loss
		}
		CHECK_NEAR( e.AcCableLoss(), e.inv[0].pCableLoss + e.inv[1].pCableLoss + e.inv[2].pCableLoss, 1e-6 );
		CHECK( e.LoadPower() > (idle + 1500.0) );
		CHECK( !e.ac[0].overloadAlarm );
		// the loss of one inverter: two phases are left; of two: none of the three-phase loads works
		e.inv[0].pwrOn = false;
		e.Settle( 5 );
		CHECK( e.LivePhases( 0 ) == 2 );
		e.inv[1].acOn = false;
		e.Settle( 5 );
		CHECK( e.LivePhases( 0 ) == 1 );
		CHECK_NEAR( e.inv[0].iOut, 0.0, 1e-9 );
	}
	{
		// overload: 1750 VA (~16.4 A with the AC cable drop) on a phase is above 14.5 A (10 to 20 s: 15 s nominal) and below 17.3 A of the short limit
		Eps e;
		e.AddLoad( N_MNA, 7000.0 );
		e.StartNominal();
		e.inv[0].pwrOn = e.inv[0].acOn = true;
		e.SetAcLoad( 0, 0, 1750.0, 0.9 );
		double t = -1.0;
		for (int k = 1; k <= 300; k++)
		{
			e.Step( 0.1 );
			if ((t < 0.0) && !e.inv[0].acOn) t = k * 0.1;
		}
		CHECK( (t > 14.5) && (t < 15.5) );
		CHECK( e.inv[0].latched );
		CHECK( e.ac[0].overloadAlarm );
		CHECK_NEAR( e.inv[0].iOut, 0.0, 1e-9 );
		e.ResetAcSensor( 0 );
		CHECK( !e.ac[0].overloadAlarm );
		CHECK( !e.inv[0].latched );
		e.inv[0].acOn = true;
		e.SetAcLoad( 0, 0, 3000.0, 0.9 );// 25 A: above 21.1 A, trips in 4 to 6 s
		t = -1.0;
		for (int k = 1; k <= 100; k++)
		{
			e.Step( 0.1 );
			if ((t < 0.0) && !e.inv[0].acOn) t = k * 0.1;
		}
		CHECK( (t > 4.7) && (t < 5.3) );
		// the nominal load of the inverter (6.41 A) and the 150% (9.62 A) do not trip it
		e.ResetAcSensor( 0 );
		e.inv[0].acOn = true;
		e.SetAcLoad( 0, 0, 1100.0, 0.9 );
		for (int k = 0; k < 600; k++) e.Step( 0.1 );
		CHECK( e.inv[0].acOn );
		// in MONITOR the sensor alarms and does not trip; in OFF it does neither
		e.ac[0].mode = AC_MONITOR;
		e.SetAcLoad( 0, 0, 3000.0, 0.9 );
		for (int k = 0; k < 200; k++) e.Step( 0.1 );
		CHECK( e.inv[0].acOn );
		CHECK( e.ac[0].overloadAlarm );
		e.ResetAcSensor( 0 );
		e.ac[0].mode = AC_OFF;
		for (int k = 0; k < 200; k++) e.Step( 0.1 );
		CHECK( e.inv[0].acOn );
		CHECK( !e.ac[0].overloadAlarm );
	}
	{
		// the DC voltage falls (a bus in trouble): the inverters fall with it, and the sensor alarms the undervoltage after about 7.5 s
		Eps e;
		e.AddLoad( N_MNA, 7000.0 );
		const int s = e.AddLoad( N_MNA, 0.0 );
		e.br[BR_TIE_AB].closed = e.br[BR_TIE_BC].closed = e.br[BR_TIE_CA].closed = true;
		e.StartNominal();
		for (int p = 0; p < 3; p++)
		{
			e.inv[p].pwrOn = e.inv[p].acOn = true;
			e.SetAcLoad( 0, p, 300.0, 0.9 );
		}
		e.Settle( 10 );
		CHECK( !e.ac[0].voltageAlarm );
		e.load[s].shortR = 0.008;
		double t = -1.0;
		for (int k = 1; k <= 200; k++)
		{
			e.Step( 0.1 );
			CHECK( e.converged );
			if ((t < 0.0) && e.ac[0].voltageAlarm) t = k * 0.1;
		}
		CHECK( e.inv[0].vOut < 105.0 );
		CHECK( (t > 7.0) && (t < 8.5) );// 6.5 to 8.5 s
		CHECK( e.inv[0].acOn );// the undervoltage does not trip the inverter
	}
}

static void test_eps_ac_cable_loss( void )
{
	using namespace epsmodel;
	// AC harness behind the inverters: terminal voltage after the cable, I^2 R losses at the load terminals and no double counting
	Eps e;
	e.AddLoad( N_MNA, 6000.0 );
	e.StartNominal();
	e.inv[0].pwrOn = e.inv[0].acOn = true;
	e.SetAcLoad( 0, 0, 500.0, 0.9 );
	e.Settle( 20 );
	Inverter& iv = e.inv[0];
	CHECK( iv.vLoad < iv.vOut );
	const double r = iv.rAc, s = 500.0, pf = 0.9;
	CHECK_NEAR( iv.iOut * iv.vLoad, s, 1e-6 );// S = V_load * I
	// V_out^2 = V_load^2 + 2 * S * R * cos(phi) + (S * R / V_load)^2
	const double lhs = iv.vLoad * iv.vLoad + (2.0 * s * r * pf) + ((s * r) * (s * r) / (iv.vLoad * iv.vLoad));
	CHECK_NEAR( lhs, iv.vOut * iv.vOut, 1e-4 );
	CHECK_NEAR( iv.pCableLoss, iv.iOut * iv.iOut * r, 1e-9 );
	const Load& l = e.load[iv.load];
	CHECK_NEAR( l.power, ((s * pf + iv.pCableLoss) / iv.eff) + iv.noLoad, 1e-6 );
	// the source energy balance: generated = bus power of all loads (feeders included) + branch losses (diode softplus offset small)
	const double gen = e.GeneratedPower(), drawn = e.LoadPower(), brLoss = e.BranchLoss();
	CHECK( std::fabs( gen - (drawn + brLoss) ) < (gen * 0.005) );
	// I^2 R: doubling the apparent power of the phase raises the cable loss about four times (slightly above four: the sag raises I = S/V_load)
	const double loss500 = iv.pCableLoss;
	e.SetAcLoad( 0, 0, 1000.0, 0.9 );
	e.Settle( 20 );
	CHECK( (iv.pCableLoss / loss500) > 4.0 && (iv.pCableLoss / loss500) < 4.6 );
	// extreme overload (impedance-collapse branch): the inverter accounts for the apparent power actually delivered at the terminals, not the requested VA
	e.inv[0].acOn = true;
	e.SetAcLoad( 0, 0, 6000.0, 0.9 );
	e.Settle( 5 );
	CHECK( (iv.iOut * iv.vLoad) < 5000.0 );
	const double sAct = iv.iOut * iv.vLoad;
	CHECK_NEAR( l.power, ((sAct * pf + iv.pCableLoss) / iv.eff) + iv.noLoad, 1e-5 );
	// disconnecting the phase load returns the load terminals to the inverter bus voltage and drops AC cable losses to zero
	e.inv[0].acOn = false;
	e.Settle( 5 );
	CHECK( iv.iOut == 0.0 && iv.pCableLoss == 0.0 && iv.vLoad == 0.0 );
}


static void test_eps_control_buses_and_reset( void )
{
	using namespace epsmodel;
	Eps e;
	e.cntlEnabled = true;
	e.StartNominal();
	e.Settle( 20 );
	for (int j = 0; j < 9; j++) CHECK( e.ControlBusPowered( j ) );
	CHECK( !e.ControlBusSmAlert() );

	// opening the R15 third-feed breaker of group AB leaves CNTL AB1 powered by its two RPC feeds from MNA and MNB
	e.r15ControlCb[0] = false;
	e.Settle( 5 );
	CHECK( e.ControlBusPowered( 0 ) );
	e.r15ControlCb[0] = true;

	// overload of one CNTL bus trips its three 5 A feed RPCs after the I^2t delay
	e.cntlLoadW[0] = 1500.0;
	e.Settle( 60 );
	CHECK( !e.ControlBusPowered( 0 ) );
	CHECK( e.ControlBusSmAlert() );
	CHECK( e.ControlGroupPowered( 0 ) );// AB2 and AB3 still fed: group retains control power
	CHECK( e.CntlFeedTripped( 0, 0 ) );
	CHECK( e.ControlMainDrawW( 0 ) < 100.0 );// MNA feed of AB1 tripped: no longer supplies CNTL AB1

	// trip is latched: removing the overload does not restore the bus until RESET
	e.cntlLoadW[0] = 15.0;
	e.Settle( 20 );
	CHECK( !e.ControlBusPowered( 0 ) );
	e.ResetControlBusFromMain( 0 );
	e.Settle( 10 );
	CHECK( e.ControlBusPowered( 0 ) );
	CHECK( !e.ControlBusSmAlert() );

	// spring-loaded RESET holds MNA RPC feeds open while held and resets their trips on release
	e.cntlLoadW[0] = 1500.0;
	e.Settle( 60 );
	CHECK( !e.ControlBusPowered( 0 ) );
	e.cntlReset[0] = true;
	e.Step( 0.1 );
	CHECK( !e.CntlFeedClosed( 0, 0 ) );
	e.cntlLoadW[0] = 15.0;
	e.cntlReset[0] = false;
	e.Settle( 10 );
	CHECK( e.CntlFeedClosed( 0, 0 ) && !e.CntlFeedTripped( 0, 0 ) );
	CHECK( e.ControlBusPowered( 0 ) );
}

static void test_eps_payload_interfaces( void )
{
	using namespace epsmodel;
	{
		Eps e;
		e.StartNominal();
		e.Settle( 10 );
		CHECK( e.PriPlSource() == -1 );
		CHECK( e.PayloadVoltage( PL_PRI ) < 1.0 );
		CHECK( e.PayloadVoltage( PL_AFT_B ) < 1.0 );
		CHECK( e.PayloadVoltage( PL_CABIN ) < 1.0 );
		const double load0 = e.LoadPower();
		e.plAux = true;
		e.Settle( 10 );
		CHECK( e.PayloadVoltage( PL_AUX ) > 27.0 );
		CHECK( std::fabs( e.LoadPower() - load0 ) < 5.0 );// AUX ON with no consumer draws no invented load
	}

	// AUX PL A/B diode redundancy: with MNB dead and MNA alive an AUX consumer is supplied only by MNA and MNB is never backfed from AUX
	{
		Eps e;
		e.AddLoad( N_MNB, 500.0, 0.0 );// load on the weaker main bus pulls it down once FC 2 main contactor opens
		e.StartNominal();
		e.br[BR_FC_MAIN + 1].closed = false;
		e.plAux = true;
		e.plLoadW[PL_AUX] = 200.0;
		e.Settle( 30 );
		CHECK( e.volt[N_MNB] < 10.0 );// MNB stays down: no current flows back from AUX PL into MNB
		CHECK( e.PayloadVoltage( PL_AUX ) > 27.0 );// AUX bus alive from MNA
	}

	{
		Eps e;
		e.StartNominal();
		auto pressOn = [&]( int k ) { e.plPriOnCmd[k] = true; e.Step( 0.05 ); e.plPriOnCmd[k] = false; e.Settle( 3 ); };
		auto pressOff = [&]( int k ) { e.plPriOffCmd[k] = true; e.Step( 0.05 ); e.plPriOffCmd[k] = false; e.Settle( 3 ); };
		// indices: 0 = FC 3, 1 = MN B, 2 = MN C; momentary commands latch independent contactors after release (USA005437 4.6.1.6)
		CHECK( e.PriPlClosedMask() == 0 );
		pressOn( 0 );
		CHECK( e.PriPlContactorClosed( 0 ) && (e.PriPlClosedMask() == 1) );
		e.Settle( 50 );// switch long released: contactor stays closed
		CHECK( e.PriPlContactorClosed( 0 ) && (e.PayloadVoltage( PL_PRI ) > 27.0) );

		// parallel connection of multiple sources is allowed (no single-source interlock)
		pressOn( 1 ); CHECK( e.PriPlClosedMask() == 3 );// FC 3 + MN B
		pressOn( 2 ); CHECK( e.PriPlClosedMask() == 7 );// all three sources parallel
		pressOff( 2 ); CHECK( e.PriPlClosedMask() == 3 );
		pressOff( 0 ); CHECK( e.PriPlClosedMask() == 2 );
		pressOff( 1 ); CHECK( e.PriPlClosedMask() == 0 );
		e.Settle( 30 ); CHECK( e.PayloadVoltage( PL_PRI ) < 1.0 );

		// FC 3 feeder protection: 7 kW continuous fine, sustained 13 kW trips contactor open; stays tripped until OFF/reset cycle
		pressOn( 0 );
		e.plLoadW[PL_PRI] = 7000.0; e.Settle( 600 );
		CHECK( e.PriPlContactorClosed( 0 ) && (e.PayloadVoltage( PL_PRI ) > 26.0) );
		e.plLoadW[PL_PRI] = 13000.0; e.Settle( 1200 );
		CHECK( !e.PriPlContactorClosed( 0 ) && (e.PriPlClosedMask() == 0) );
		e.plLoadW[PL_PRI] = 6000.0; e.Settle( 20 );
		CHECK( !e.PriPlContactorClosed( 0 ) );// latched open until reset
		pressOff( 0 ); pressOn( 0 );
		CHECK( e.PriPlContactorClosed( 0 ) && (e.PayloadVoltage( PL_PRI ) > 26.0) );
		pressOff( 0 );

		// MN B feeder protection: 5 kW fine, sustained 9 kW trips
		e.plLoadW[PL_PRI] = 5000.0; pressOn( 1 ); e.Settle( 600 );
		CHECK( e.PriPlContactorClosed( 1 ) );
		e.plLoadW[PL_PRI] = 9000.0; e.Settle( 1200 );
		CHECK( !e.PriPlContactorClosed( 1 ) );
		e.plLoadW[PL_PRI] = 0.0; pressOff( 1 );

		// parallel current sharing: 9 kW shared by MNB and MNC is ~4.5 kW per contactor -> below 5 kW rating, neither trips
		pressOn( 1 ); pressOn( 2 );
		e.plLoadW[PL_PRI] = 9000.0; e.Settle( 600 );
		CHECK( e.PriPlContactorClosed( 1 ) && e.PriPlContactorClosed( 2 ) );
		CHECK( e.PayloadVoltage( PL_PRI ) > 26.0 );

		// back-door bus tie: MNB main source open so MNB sags; closing MNC then MNB contactors feeds MNB from MNC through PRI PL
		{
			Eps t;
			const int mnbLoad = t.AddLoad( N_MNB, 10000.0, 0.0 );// consumer drawing 10 kW on MNB once MNB is separated from FC 2
			t.StartNominal();
			t.br[BR_FC_MAIN + 1].closed = false;
			t.Settle( 60 );
			CHECK( t.volt[N_MNB] < 20.0 );// MNB down
			// ohmic consumer on MNB via Load::shortR (draws v/shortR regardless of dropped latch): clean KCL measurement of tie currents
			t.load[mnbLoad].power = 0.0; t.load[mnbLoad].shortR = 0.1; t.load[mnbLoad].rFeed = 0.0;
			t.load[mnbLoad].on = true; t.load[mnbLoad].tripped = false;
			t.plPriOnCmd[2] = true; t.Step( 0.05 ); t.plPriOnCmd[2] = false; t.Step( 0.05 );// MNC contactor closes onto PRI PL
			t.plPriOnCmd[1] = true; t.Step( 0.05 ); t.plPriOnCmd[1] = false; t.Settle( 10 );// MNB contactor closes -> back-door bus tie
			CHECK( t.PriPlContactorClosed( 2 ) && t.PriPlContactorClosed( 1 ) );
			CHECK( t.converged );
			// branch BR_PL_MNB direction is N_MNB -> N_PLPRI: negative current = current from PRI PL back into MNB to feed its load,
			// and MNC branch current flows N_MNC -> N_PLPRI (positive): real power transfer from MNC through PRI PL to MNB
			if ( t.br[BR_PL_MNB].current >= -50.0 ) printf( "bd3: vMNB=%.2f vPL=%.2f vMNC=%.2f iMNBbr=%.2f iMNCbr=%.2f lCur=%.2f lDrop=%d\n", t.volt[N_MNB], t.volt[N_PLPRI], t.volt[N_MNC], t.br[BR_PL_MNB].current, t.br[BR_PL_MNC].current, t.load[mnbLoad].current, t.load[mnbLoad].dropped );
			CHECK( t.br[BR_PL_MNB].current < -50.0 );
			CHECK( t.br[BR_PL_MNC].current > 50.0 );
			CHECK( t.volt[N_MNB] > 26.0 );// MNB bus energized from MNC through the payload bus tie
		}
	}

	{
		Eps e;
		// background load on MNB gives a loaded main bus rather than the open-circuit cell voltage
		e.AddLoad( N_MNB, 9000.0, 0.0 );
		e.StartNominal();
		e.plLoadW[PL_AFT_B] = 1500.0;
		e.plAftMnb = true;
		e.Settle( 600 );// 60 s at 1.5 kW continuous: never trips
		CHECK( e.PayloadVoltage( PL_AFT_B ) >= 24.0 );
		e.plLoadW[PL_AFT_B] = 2000.0;// 2.0 kW peak sustained beyond its peak window trips the interface
		e.Settle( 1500 );// 150 s
		CHECK( e.PayloadVoltage( PL_AFT_B ) < 2.0 );
		e.plLoadW[PL_AFT_B] = 1500.0;
		e.ResetPayloadProtection( 1 );
		e.Settle( 20 );
		CHECK( e.PayloadVoltage( PL_AFT_B ) >= 24.0 );

		e.plCabin = 0;
		e.Settle( 5 );
		CHECK( e.PayloadVoltage( PL_CABIN ) > 27.0 );
		e.plCabin = 1;
		e.Settle( 5 );
		CHECK( e.PayloadVoltage( PL_CABIN ) > 27.0 );
		e.plCabin = -1;
		e.Settle( 5 );
		CHECK( e.PayloadVoltage( PL_CABIN ) < 1.0 );

		// loss of ESS switch control power freezes contactor selection
		e.plCabin = 0;
		e.Settle( 5 );
		e.plControl = false;
		e.plCabin = 1;
		e.Settle( 5 );
		// CABIN PL stays on MNA (plCabin latched at 0): open FC1-MNA with ties open and MNA collapses under the CABIN load instead of switching to healthy MNB
		e.plLoadW[PL_CABIN] = 500.0;
		e.br[BR_FC_MAIN].closed = false;
		e.Settle( 10 );
		CHECK( e.PayloadVoltage( PL_CABIN ) < e.volt[N_MNB] - 5.0 );
		e.plControl = true;
		e.Settle( 60 );
		CHECK( e.PayloadVoltage( PL_CABIN ) > 27.0 );// now MNB command is accepted (plCabin was 1) and healthy MNB feeds CABIN PL

	}
}

static void test_eps_gse_and_stage_buses( void )
{
	using namespace epsmodel;
	Eps e;
	for (int b = 0; b < 3; b++) e.AddLoad( N_MNA + b, 5000.0, 0.0 );
	e.StartNominal();
	e.Settle( 20 );
	CHECK( e.GsePower() == 0.0 );
	CHECK( e.PrfltVoltage( 0 ) < 2.0 && e.PrfltVoltage( 1 ) < 2.0 );

	// on GSE through T-0: main buses held in range, PRFLT powered, ground supplies substantial power and unloads the fuel cells
	e.gseOn = true;
	e.Settle( 30 );
	CHECK( e.GsePower() > 2000.0 );
	for (int b = 0; b < 3; b++) CHECK( e.volt[N_MNA + b] > 27.0 && e.volt[N_MNA + b] < 32.5 );
	CHECK( e.PrfltVoltage( 0 ) > 27.0 && e.PrfltVoltage( 1 ) > 27.0 );
	const double fcIOnGse = e.fc[0].current + e.fc[1].current + e.fc[2].current;

	// ground turns GSE off: fuel cells automatically pick up the load, main buses stay above 28 V
	e.gseOn = false;
	e.Settle( 30 );
	CHECK( e.GsePower() == 0.0 );
	for (int b = 0; b < 3; b++) CHECK( e.volt[N_MNA + b] > 27.0 );
	const double fcIOffGse = e.fc[0].current + e.fc[1].current + e.fc[2].current;
	CHECK( fcIOffGse > (fcIOnGse + 50.0) );
	CHECK( e.PrfltVoltage( 0 ) < 2.0 );

	// SRB buses and ET interface drop to 0 on stage separation
	e.srbBusConnected = true;
	e.etIfConnected = true;
	e.Settle( 10 );
	CHECK( e.SrbBusVoltage( 0 ) > 27.0 && e.SrbBusVoltage( 1 ) > 27.0 && e.EtIfVoltage() > 27.0 );
	e.srbBusConnected = false;
	e.Settle( 10 );
	CHECK( e.SrbBusVoltage( 0 ) < 2.0 && e.SrbBusVoltage( 1 ) < 2.0 );
	CHECK( e.EtIfVoltage() > 27.0 );
	e.etIfConnected = false;
	e.Settle( 10 );
	CHECK( e.EtIfVoltage() < 2.0 );
}

static void test_eps_long_steps( void )
{
	using namespace epsmodel;
	// a short that a device clears in about a millisecond must not drop the loads of the bus, whatever the length of the step
	for (double dt : {0.01, 0.1, 1.0, 16.7, 60.0})
	{
		Eps e;
		const int a = e.AddLoad( N_MNA, 7000.0 );
		const int b = e.AddLoad( N_MNA, 300.0 );
		const int s = e.AddLoad( N_MNA, 0.0, 10.0 );
		e.StartNominal();
		e.load[s].shortR = 0.008;// deep: one cell alone would pull the bus to 6 V
		e.Step( dt );
		CHECK( e.load[s].tripped );
		CHECK( !e.load[a].dropped );
		CHECK( !e.load[b].dropped );
		CHECK( e.converged );
		e.Step( dt );
		CHECK_NEAR( e.load[a].current * e.volt[N_MNA], 7000.0, 1.0 );
	}
	// the timers of the AC sensor and of the devices do not depend on the step: 15 s of the overload, 2.5 s of the RPC at 150%
	for (double dt : {0.1, 1.0, 10.0, 16.7, 60.0, 600.0})
	{
		Eps e;
		e.AddLoad( N_MNA, 7000.0 );
		const int r = e.AddLoad( N_MNA, 0.0, 10.0 );
		e.StartNominal();
		e.inv[0].pwrOn = e.inv[0].acOn = true;
		e.SetAcLoad( 0, 0, 1750.0, 0.9 );
		e.load[r].shortR = e.volt[N_MNA] / 15.0;
		// whole step: the events inside it cut it, so the state after the step is the one of the real time
		e.Step( dt );
		const double d = (dt < 2.5) ? 0.0 : 1.0;// the RPC has tripped inside the steps longer than its time
		CHECK( e.load[r].tripped == (d > 0.0) );
		const bool invTripped = !e.inv[0].acOn;
		CHECK( invTripped == (dt > 15.1) );
	}
	{
		// the same overload seen at two steps: the same instant (the tripped inverter is off after 15 s in both)
		Eps a, b;
		for (Eps* e : {&a, &b})
		{
			e->AddLoad( N_MNA, 7000.0 );
			e->StartNominal();
			e->inv[0].pwrOn = e->inv[0].acOn = true;
			e->SetAcLoad( 0, 0, 1750.0, 0.9 );
		}
		for (int k = 0; k < 14; k++) a.Step( 1.0 );
		a.Step( 0.9 );
		CHECK( a.inv[0].acOn );// 14.9 s
		a.Step( 0.2 );
		CHECK( !a.inv[0].acOn );// 15.1 s
		b.Step( 14.9 );
		CHECK( b.inv[0].acOn );
		b.Step( 0.2 );
		CHECK( !b.inv[0].acOn );
		b.ResetAcSensor( 0 );
		b.inv[0].acOn = true;
		b.Step( 3600.0 );// an hour at once: it trips inside and stays off
		CHECK( !b.inv[0].acOn );
		CHECK( b.converged );
	}
	{
		// a quiet hour in one step, in two, and in 3600: the same energy and reactants
		Eps a, b, c;
		for (Eps* e : {&a, &b, &c})
		{
			e->AddLoad( N_MNA, 7000.0 );
			e->AddLoad( N_MNB, 7000.0 );
			e->AddLoad( N_MNC, 7000.0 );
			e->StartNominal();
		}
		a.Step( 3600.0 );
		b.Step( 1800.0 );
		b.Step( 1800.0 );
		for (int k = 0; k < 3600; k++) c.Step( 1.0 );
		CHECK( a.converged && b.converged && c.converged );
		CHECK_NEAR( a.fc[0].ampHours, c.fc[0].ampHours, 1.5 );// (the cables heat in the hour and their resistance grows: a step of an hour does not follow it, 0.5%)
		CHECK_NEAR( b.fc[0].ampHours, c.fc[0].ampHours, 0.8 );// the wear of the cell (the current grows a little in the hour) is followed less closely by long steps: 0.4%
		CHECK_NEAR( a.fc[0].o2Used, c.fc[0].o2Used, 0.05 );
		CHECK_NEAR( a.volt[N_MNA], c.volt[N_MNA], 0.3 );
	}
}

// a bus that a cell that has just started cannot carry: the loads that dropped out come back only if the cell holds them, so the bus settles (it did drop the loads, recover to the open circuit voltage,
// restart them and drop them again: every lamp and display flashing), and the loads come back one after the other as the cell grows
static void test_eps_overload_settles( void )
{
	using namespace epsmodel;
	constexpr int LOADS = 3;
	constexpr double P_EACH = 5000.0;// [W] 15 kW together: more than a cold cell gives above 24 V (the resistance of the electrolyte at 70 F), less than the cell at its set point
	constexpr double WARM_UP_S = 30.0, WATCH_S = 30.0, STEP_S = 0.1, GROWTH_S = 1500.0;
	Eps e;
	int ld[LOADS];
	for (int i = 0; i < LOADS; i++) ld[i] = e.AddLoad( N_MNA, P_EACH );
	FcStart( e.fc[0] );
	e.br[BR_FC_MAIN].closed = true;
	for (int n = 0; n < NODE_COUNT; n++) e.volt[n] = 30.0;
	for (int k = 0; k < static_cast<int>(WARM_UP_S / STEP_S); k++) e.Step( STEP_S );
	CHECK( FcCurrent( e.fc[0], e.volt[N_FC1] ) <= FcCap( e.fc[0] ) + 1e-6 );
	int running = 0;
	bool wasRunning[LOADS];
	for (int i = 0; i < LOADS; i++)
	{
		wasRunning[i] = !e.load[ld[i]].dropped;
		if (wasRunning[i]) running++;
	}
	CHECK( (running >= 1) && (running < LOADS) );// the cell carries some of the loads, not all
	int flashes = 0;
	double vLow = 1.0e9;
	for (int k = 0; k < static_cast<int>(WATCH_S / STEP_S); k++)
	{
		e.Step( STEP_S );
		for (int i = 0; i < LOADS; i++)
		{
			const bool now = !e.load[ld[i]].dropped;
			if (wasRunning[i] && !now) flashes++;// a load that ran and dropped out again
			wasRunning[i] = now;
		}
		if (e.volt[N_MNA] < vLow) vLow = e.volt[N_MNA];
	}
	CHECK( e.converged );
	CHECK( flashes == 0 );
	CHECK( vLow >= BUS_MIN_V );
	// the stack warms up to the set point: all the loads are back
	for (int k = 0; k < static_cast<int>(GROWTH_S); k++) e.Step( 1.0 );
	for (int i = 0; i < LOADS; i++) CHECK( !e.load[ld[i]].dropped );
}

// the coolant pump of a cell stops (its AC bus is lost): the waste heat stays in the stack and the temperature rises, by about 60 F in 6 minutes at 7 kW per cell (COM 2.8: the cell is lost
// in about that time); with the pump turning the temperature stays at the set point of the loop
static void test_eps_stack_heats_without_the_coolant_pump( void )
{
	using namespace epsmodel;
	constexpr double LOAD_W = 21000.0;// 7 kW for each of the three cells on the tied buses
	constexpr double RISE_MIN_F = 40.0, RISE_MAX_F = 80.0;
	Eps cooled, hot;
	for (Eps* e : {&cooled, &hot})
	{
		e->AddLoad( N_MNA, LOAD_W );
		e->br[BR_TIE_AB].closed = e->br[BR_TIE_BC].closed = e->br[BR_TIE_CA].closed = true;
		e->StartNominal();
	}
	hot.fc[0].coolantFlow = false;
	for (int k = 0; k < static_cast<int>(FC_COOLANT_DEAD_TIME); k++)
	{
		cooled.Step( 1.0 );
		hot.Step( 1.0 );
	}
	const double rise = FcStackTemp( hot.fc[0] ) - FcStackTemp( cooled.fc[0] );
	CHECK( (rise > RISE_MIN_F) && (rise < RISE_MAX_F) );
	CHECK( FcStackTemp( cooled.fc[0] ) < FC_STACK_F + 5.0 );
	// the pump turns again: the heat goes away
	hot.fc[0].coolantFlow = true;
	for (int k = 0; k < static_cast<int>(3.0 * FC_STACK_TAU); k++) hot.Step( 1.0 );
	CHECK( FcStackTemp( hot.fc[0] ) < FC_STACK_F + 5.0 );
}

// the start of a cell: the internal load of 6 kW (the startup heaters) is taken from the cell itself until the stack is heated, then it goes away
static void test_eps_cold_start_loads_the_cell_and_heats_the_stack( void )
{
	using namespace epsmodel;
	constexpr double LOAD_W = 3000.0;
	constexpr double START_CHECK_S = 5.0, HEATED_S = 950.0;
	Eps e;
	e.AddLoad( N_MNA, LOAD_W );
	const int heater = e.AddLoad( N_FC1, FC_START_INTERNAL_W, 0.0, 10.0 );
	CHECK( heater >= 0 );
	e.StartNominal();
	e.fc[0].startT = FC_COLD_F;
	e.fc[0].runTime = 0.0;
	double iStart = 0.0;
	for (int k = 0; k < static_cast<int>(HEATED_S); k++)
	{
		e.load[heater].on = FcStartupHeaterOn( e.fc[0] );
		e.Step( 1.0 );
		if (k == static_cast<int>(START_CHECK_S)) iStart = e.fc[0].current;
	}
	CHECK( FcPower( e.fc[0], iStart ) > FC_START_INTERNAL_W );// the heaters and the load of the bus: more than the 6 kW alone
	CHECK( !FcStartupHeaterOn( e.fc[0] ) );
	CHECK( e.fc[0].current < iStart );// the heaters are off
	CHECK( FcReady( e.fc[0] ) );
}

static void test_eps_faults( void )
{
	using namespace epsmodel;
	// the H2 pump failed: the cell floods, it gives less and less current and nothing after 7 minutes
	Eps e;
	e.AddLoad( N_MNA, 7000.0 );
	e.AddLoad( N_MNB, 7000.0 );
	e.AddLoad( N_MNC, 7000.0 );
	e.br[BR_TIE_AB].closed = e.br[BR_TIE_BC].closed = e.br[BR_TIE_CA].closed = true;
	e.StartNominal();
	const double full = FcCap( e.fc[1] );
	CHECK_NEAR( e.fc[1].current, e.fc[0].current, 1.0 );
	e.fc[1].fault = FC_FAULT_H2PUMP;
	e.fc[1].faultTime = 0.0;
	CHECK_NEAR( FcCap( e.fc[1] ), full, 1e-9 );
	e.fc[1].faultTime = 0.5 * FC_H2PUMP_DEAD_TIME;
	CHECK_NEAR( FcCap( e.fc[1] ), 0.5 * full, 1e-6 );
	e.fc[1].faultTime = FC_H2PUMP_DEAD_TIME + 10.0;
	CHECK_NEAR( FcCap( e.fc[1] ), 0.0, 1e-9 );
	e.fc[1].faultTime = 0.0;
	double minShare = 1.0e9;
	for (int k = 0; k < 40; k++)
	{
		e.Step( 10.0 );
		CHECK( e.converged );
		if (e.fc[1].current < minShare) minShare = e.fc[1].current;
		CHECK( e.fc[1].current <= (full * (1.0 - ((e.fc[1].faultTime - 10.0) / FC_H2PUMP_DEAD_TIME)) + 1e-6) );// the limit of the step that was solved (the time is counted after it)
	}
	CHECK_NEAR( e.fc[1].faultTime, 400.0, 1e-6 );// counted while the cell runs
	CHECK( e.fc[1].current < 60.0 );// almost nothing is left at 400 s
	CHECK( e.fc[0].current > 300.0 );// the others carry the load of the three buses
	CHECK( e.fc[2].current > 300.0 );
	CHECK( !e.MainBusUndervolts() );// with the ties closed the buses hold
	// the fault is counted only while the cell is on
	e.fc[1].on = false;
	const double t0 = e.fc[1].faultTime;
	e.Step( 60.0 );
	CHECK_NEAR( e.fc[1].faultTime, t0, 1e-9 );
	// without the fault nothing changes
	Eps g;
	g.AddLoad( N_MNA, 7000.0 );
	g.StartNominal();
	g.Step( 3600.0 );
	CHECK_NEAR( g.fc[0].faultTime, 0.0, 1e-12 );
	CHECK( g.fc[0].fault == FC_FAULT_NONE );
}

static void test_eps_tolerances( void )
{
	using namespace epsmodel;
	disp::Mode on, off, zero;
	on.tolerances = true;
	zero.tolerances = true;
	zero.scale = 0.0;
	const uint64_t SEED = 4242;
	Eps a, b, c;
	for (Eps* e : {&a, &b, &c})
	{
		e->AddLoad( N_MNA, 7000.0, 10.0 );
		e->AddLoad( N_MNB, 100.0, 5.0 );
	}
	a.ApplyTolerances( SEED, on );
	b.ApplyTolerances( SEED, on );
	c.ApplyTolerances( SEED + 1, on );
	// the same seed, the same vehicle; another seed, other parts
	bool differ = false;
	for (int k = 0; k < 3; k++)
	{
		CHECK( a.fc[k].offset == b.fc[k].offset );
		CHECK( a.fc[k].degRate == b.fc[k].degRate );
		differ = differ || (a.fc[k].offset != c.fc[k].offset);
	}
	for (int k = 0; k < BRANCH_COUNT; k++)
	{
		CHECK( a.br[k].tol == b.br[k].tol );
		differ = differ || (a.br[k].tol != c.br[k].tol);
	}
	for (int k = 0; k < INVERTER_COUNT; k++)
	{
		CHECK( a.inv[k].vSet == b.inv[k].vSet );
		CHECK( a.inv[k].eff == b.inv[k].eff );
		differ = differ || (a.inv[k].vSet != c.inv[k].vSet);
	}
	for (int k = 0; k < 2; k++)
	{
		CHECK( a.load[k].tolPower == b.load[k].tolPower );
		differ = differ || (a.load[k].tolPower != c.load[k].tolPower);
	}
	CHECK( differ );
	CHECK( a.fc[0].offset != a.fc[1].offset );// the parts of a vehicle differ from each other
	// off or with scale 0: nominal
	c.ApplyTolerances( SEED, off );
	for (int k = 0; k < 3; k++)
	{
		CHECK_NEAR( c.fc[k].offset, 0.0, 1e-12 );
		CHECK_NEAR( c.fc[k].degRate, FC_DEG_PER_AH, 1e-12 );
	}
	for (int k = 0; k < BRANCH_COUNT; k++) CHECK_NEAR( c.br[k].tol, 1.0, 1e-12 );
	c.ApplyTolerances( SEED, zero );
	for (int k = 0; k < INVERTER_COUNT; k++)
	{
		CHECK_NEAR( c.inv[k].vSet, INV_VOUT, 1e-12 );
		CHECK_NEAR( c.inv[k].eff, INV_EFF, 1e-12 );
	}
	for (int k = 0; k < AC_BUS_COUNT; k++)
	{
		CHECK_NEAR( c.ac[k].overV, AC_OVER_V, 1e-12 );
		CHECK_NEAR( c.ac[k].ovl2I, AC_OVL2_I, 1e-12 );
	}
	// every threshold of the sensors of the AC buses stays inside the range of the manual, for any seed
	double minOverT = 1e9, maxOverT = -1e9;
	for (uint64_t seed = 1; seed <= 300; seed++)
	{
		Eps e;
		e.ApplyTolerances( seed * 7919ULL, on );
		for (int k = 0; k < AC_BUS_COUNT; k++)
		{
			const AcBus& s = e.ac[k];
			CHECK( (s.overV >= 123.0) && (s.overV <= 127.0) );
			CHECK( (s.overT >= 0.050) && (s.overT <= 0.090) );
			CHECK( (s.underV >= 102.0) && (s.underV <= 108.0) );
			CHECK( (s.underT >= 6.5) && (s.underT <= 8.5) );
			CHECK( (s.ovl1T >= 10.0) && (s.ovl1T <= 20.0) );
			CHECK( (s.ovl2I >= 17.3) && (s.ovl2I <= 21.1) );
			CHECK( (s.ovl2T >= 4.0) && (s.ovl2T <= 6.0) );
			minOverT = (s.overT < minOverT) ? s.overT : minOverT;
			maxOverT = (s.overT > maxOverT) ? s.overT : maxOverT;
		}
		for (int k = 0; k < INVERTER_COUNT; k++) CHECK( (e.inv[k].vSet >= 116.0) && (e.inv[k].vSet <= 120.0) );// 117 +3 -1 of the manual: 116 to 120 around 118
		for (int k = 0; k < 3; k++) CHECK( fabs( e.fc[k].offset ) <= (3.0 * SIGMA_FC_V) + 1e-12 );
		for (int k = 0; k < BRANCH_COUNT; k++) CHECK( fabs( e.br[k].tol - 1.0 ) <= (3.0 * SIGMA_R) + 1e-12 );
	}
	CHECK( (maxOverT - minOverT) > 0.02 );// the values do spread over the range
	// the vehicle with tolerances works: the three cells do not carry the same current, but all give the load
	Eps e;
	e.AddLoad( N_MNA, 21000.0 );
	e.br[BR_TIE_AB].closed = e.br[BR_TIE_BC].closed = e.br[BR_TIE_CA].closed = true;
	e.ApplyTolerances( SEED, on );
	e.StartNominal();
	CHECK( e.converged );
	CHECK( (e.fc[0].current != e.fc[1].current) || (e.fc[1].current != e.fc[2].current) );
	CHECK_NEAR( e.GeneratedPower() - e.LoadPower() - eps_losses( e ), 0.0, 1.0 );
	CHECK( (e.volt[N_MNA] > 28.0) && (e.volt[N_MNA] < 31.0) );
}

static double eps_item_w( const char* id, const epsitems::Context& c )
{
	for (int i = 0; i < epsitems::ITEM_COUNT; i++)
		if (!strcmp( epsitems::ITEMS[i].id, id )) return epsitems::Watts( epsitems::ITEMS[i], c );
	CHECK( false );
	return -1.0;
}

static void test_rms_motors( void )
{
	using namespace rmsmotor;
	const double q0[6] = {0.0, 20.0, -30.0, 10.0, 5.0, 0.0};
	const rmskin::Pose pose = rmskin::Forward( q0 );
	double j0[6], jw[6], rate[6], accel[6];
	JointInertia( pose, 0.0, pose.posEE, 0.0, j0 );
	for (int j = 0; j < 6; j++) CHECK( j0[j] >= 0.0 );
	// the inertia beyond the joints falls toward the tip
	CHECK( j0[rmskin::SHOULDER_YAW] > j0[rmskin::ELBOW_PITCH] );
	CHECK( j0[rmskin::SHOULDER_PITCH] > j0[rmskin::ELBOW_PITCH] );
	CHECK( j0[rmskin::ELBOW_PITCH] > j0[rmskin::WRIST_PITCH] );

	// at rest the motors draw nothing
	for (int j = 0; j < 6; j++) rate[j] = accel[j] = 0.0;
	CHECK_NEAR( Power( j0, rate, accel, jw ), 0.0, 1e-9 );

	// the six joints at the coarse rate of the unloaded arm (no acceleration) draw the baseline
	for (int j = 0; j < 6; j++) rate[j] = COARSE_RATE[j] * RAD;
	CHECK_NEAR( Power( j0, rate, accel, jw ), BASELINE_W, 1.0 );
	for (int j = 0; j < 6; j++) CHECK_NEAR( jw[j], BASELINE_W / 6.0, 0.5 );

	// one joint at half the coarse rate: half the friction work
	for (int j = 0; j < 6; j++) rate[j] = 0.0;
	rate[rmskin::ELBOW_PITCH] = 0.5 * COARSE_RATE[rmskin::ELBOW_PITCH] * RAD;
	CHECK_NEAR( Power( j0, rate, accel, jw ), BASELINE_W / 12.0, 0.5 );

	// the payload (11 t at the end effector) needs torque to speed up: more power, none at a constant rate beyond the friction
	double j1[6];
	JointInertia( pose, 11000.0, pose.posEE, 20.0, j1 );
	for (int j = 0; j < 5; j++) CHECK( j1[j] > j0[j] );
	rate[rmskin::SHOULDER_PITCH] = 0.01;
	accel[rmskin::SHOULDER_PITCH] = 0.0;
	const double steady = Power( j1, rate, accel, jw );
	accel[rmskin::SHOULDER_PITCH] = 0.002;
	const double speeding = Power( j1, rate, accel, jw );
	CHECK( speeding > (2.0 * steady) );
	accel[rmskin::SHOULDER_PITCH] = -0.002;// braking: the motor still works against the rate
	CHECK( Power( j1, rate, accel, jw ) > 0.0 );
	// the unloaded arm needs far less for the same acceleration
	accel[rmskin::SHOULDER_PITCH] = 0.002;
	CHECK( Power( j0, rate, accel, jw ) < speeding );

	// the filter
	CHECK_NEAR( Filter( 0.0, 1.0, 100.0, 0.2 ), 1.0, 1e-6 );
	CHECK_NEAR( Filter( 0.0, 1.0, 0.0, 0.2 ), 0.0, 1e-12 );
	CHECK( Filter( 0.0, 1.0, 0.08, 0.2 ) > 0.0 && Filter( 0.0, 1.0, 0.08, 0.2 ) < 1.0 );
}

static void test_eps_items( void )
{
	using namespace epsitems;
	// the phases of the major modes
	CHECK( PhaseOf( 101 ) == PH_ASCENT && PhaseOf( 103 ) == PH_ASCENT );
	CHECK( PhaseOf( 104 ) == PH_POST && PhaseOf( 106 ) == PH_POST );
	CHECK( PhaseOf( 201 ) == PH_ORBIT && PhaseOf( 202 ) == PH_ORBIT && PhaseOf( 0 ) == PH_ORBIT && PhaseOf( 801 ) == PH_ORBIT );
	CHECK( PhaseOf( 302 ) == PH_DEORBIT );
	CHECK( PhaseOf( 304 ) == PH_ENTRY && PhaseOf( 305 ) == PH_ENTRY && PhaseOf( 602 ) == PH_ENTRY );

	// the table: one position per ID, every item has a power
	for (int i = 0; i < ITEM_COUNT; i++)
	{
		CHECK( strlen( ITEMS[i].id ) == 8 );
		for (int j = i + 1; j < ITEM_COUNT; j++) CHECK( strcmp( ITEMS[i].id, ITEMS[j].id ) != 0 );
		double mx = 0.0;
		for (int p = 0; p < PH_COUNT; p++) mx = (std::max)( mx, ITEMS[i].w[p] );
		CHECK( mx > 0.0 );
	}

	// guidance and navigation by phase
	Context c;
	double sum[PH_COUNT] = {0.0, 0.0, 0.0, 0.0, 0.0};
	const int mms[PH_COUNT] = {102, 105, 201, 302, 304};
	for (int p = 0; p < PH_COUNT; p++)
	{
		c.mm = mms[p];
		for (int i = 0; i < ITEM_COUNT; i++)
			if (ITEMS[i].rule == R_PHASE) sum[p] += Watts( ITEMS[i], c );
	}
	CHECK_NEAR( sum[PH_ASCENT], 1288.0, 1e-9 );
	CHECK_NEAR( sum[PH_ORBIT], 172.0, 1e-9 );// the IMU 1 operates, the IMU 2 is in standby
	CHECK( sum[PH_POST] > sum[PH_ORBIT] && sum[PH_DEORBIT] > sum[PH_ORBIT] && sum[PH_ENTRY] > sum[PH_ORBIT] );
	c.mm = 201;
	CHECK_NEAR( eps_item_w( "01010200", c ), 51.0, 1e-9 );
	CHECK_NEAR( eps_item_w( "01010100", c ), 121.0, 1e-9 );
	CHECK_NEAR( eps_item_w( "01010300", c ), 0.0, 1e-9 );
	c.mm = 102;
	CHECK_NEAR( eps_item_w( "01010100", c ), 121.0, 1e-9 );
	CHECK_NEAR( eps_item_w( "01080100", c ), 50.0, 1e-9 );// ATVC operating on the ascent
	c.mm = 105;
	CHECK_NEAR( eps_item_w( "01080100", c ), 39.0, 1e-9 );// quiescent after MECO

	// the arm: nothing without power, the motors follow the joints, the backup electronics only in BACKUP
	Context a;
	CHECK_NEAR( eps_item_w( "51010200", a ), 0.0, 1e-9 );
	CHECK_NEAR( eps_item_w( "51030200", a ), 0.0, 1e-9 );
	a.rmsOn = true;
	CHECK_NEAR( eps_item_w( "51010200", a ), 211.0, 1e-9 );
	CHECK_NEAR( eps_item_w( "51020000", a ), 150.0, 1e-9 );
	CHECK_NEAR( eps_item_w( "51010100", a ), 0.0, 1e-9 );
	a.rmsMotorsW = 317.0;
	CHECK_NEAR( eps_item_w( "51010100", a ), 317.0, 1e-9 );
	a.rmsMotorsW = -5.0;
	CHECK_NEAR( eps_item_w( "51010100", a ), 0.0, 1e-9 );
	CHECK_NEAR( eps_item_w( "51010310", a ), 0.0, 1e-9 );
	a.rmsBackup = true;
	CHECK_NEAR( eps_item_w( "51010310", a ), 60.0, 1e-9 );
	// the drive of the arm: each motor keeps its own item and its own AC bus (motor 2 alone does not energize motor 1 on AC 1)
	a.mpmMotor[1] = 1.0;
	CHECK_NEAR( eps_item_w( "51040100", a ), 0.0, 1e-9 );
	CHECK_NEAR( eps_item_w( "51040200", a ), 70.0, 1e-9 );
	a.mpmMotor[0] = 1.0;
	CHECK_NEAR( eps_item_w( "51040100", a ), 70.0, 1e-9 );
	CHECK_NEAR( eps_item_w( "51040200", a ), 70.0, 1e-9 );
	a.mrlMotor[1][1] = 1.0;// latch MID, motor 2 only
	CHECK_NEAR( eps_item_w( "51060300", a ), 0.0, 1e-9 );
	CHECK_NEAR( eps_item_w( "51060400", a ), 60.0, 1e-9 );
	a.mrlMotor[1][0] = 1.0;// both motors of MID
	CHECK_NEAR( eps_item_w( "51060300", a ), 60.0, 1e-9 );
	CHECK_NEAR( eps_item_w( "51060400", a ), 60.0, 1e-9 );
	CHECK_NEAR( eps_item_w( "51050100", a ), 0.0, 1e-9 );
	// the latches of a payload (three-phase AC motors driven by the mid motor control assemblies, JSC-12770 Vol. 2 3.3.3.3)
	for (int i = 0; i < ITEM_COUNT; i++)
		if ((ITEMS[i].rule == R_PL_MOTOR) || (ITEMS[i].rule == R_MPM_MOTOR) || (ITEMS[i].rule == R_MRL_MOTOR)) CHECK( ITEMS[i].ac );
	for (int i = 0; i < ITEM_COUNT; i++)
	{
		const Item& it = ITEMS[i];
		if ((it.rule == R_PL_MOTOR) && (it.arg % 2 == 1))
			CHECK( AcBusOf( ITEMS[i - 1], 0 ) != AcBusOf( it, 0 ) );// motor 1 and motor 2 of a drive on different AC buses
		if (it.rule == R_MPM_MOTOR) CHECK( AcBusOf( it, 0 ) == it.arg );// MPM motor 1 on AC 1, motor 2 on AC 2
	}
	a.plMotors[2][1] = 1.0;// payload 3, motor 2
	CHECK_NEAR( eps_item_w( "51070600", a ), 100.0, 1e-9 );
	CHECK_NEAR( eps_item_w( "51070500", a ), 0.0, 1e-9 );
	CHECK_NEAR( eps_item_w( "51070100", a ), 0.0, 1e-9 );

	// the lights of the bay and the arm: the power follows the share of the lines that are on
	Context f;
	CHECK_NEAR( eps_item_w( "03480100", f ), 0.0, 1e-9 );
	f.flood[0] = f.flood[2] = true;
	CHECK_NEAR( eps_item_w( "03480100", f ), 200.0 * 2.0 / 3.0, 1e-9 );
	CHECK_NEAR( eps_item_w( "03480200", f ), 0.0, 1e-9 );
	f.flood[1] = true;
	CHECK_NEAR( eps_item_w( "03480100", f ), 200.0, 1e-9 );
	f.flood[4] = true;
	CHECK_NEAR( eps_item_w( "03480200", f ), 195.0 / 3.0, 1e-9 );
	f.flood[6] = true;
	CHECK_NEAR( eps_item_w( "03540000", f ), 170.0, 1e-9 );
	f.flood[7] = true;
	CHECK_NEAR( eps_item_w( "03510000", f ), 65.0, 1e-9 );
	f.flood[8] = true;
	CHECK_NEAR( eps_item_w( "03510000", f ), 130.0, 1e-9 );
	CHECK_NEAR( eps_item_w( "03500000", f ), 0.0, 1e-9 );
	f.flood[9] = true;
	CHECK_NEAR( eps_item_w( "03500000", f ), 132.0, 1e-9 );
	CHECK_NEAR( eps_item_w( "03501000", f ), 41.0, 1e-9 );

}

static void test_rms_jettison( void )
{
	using namespace rmsdyn;
	const bool none[4] = {false, false, false, false};
	{
		// a jettison without the guillotine does nothing: the wire bundle holds
		Jettison j;
		JettisonReset( j );
		const bool shld[4] = {true, false, false, false};
		CHECK( !JettisonStep( j, false, true, none, shld, false ) );
		CHECK( !j.separated[0] );
	}
	{
		// the arm that is deployed (not on its supports): the guillotine and the jettison of the shoulder free it
		Jettison j;
		JettisonReset( j );
		const bool shld[4] = {true, false, false, false};
		CHECK( !JettisonStep( j, true, false, shld, none, false ) );// guillotine: the bundle is cut
		CHECK( j.cut[0] );
		CHECK( !JettisonStep( j, false, false, none, none, false ) );// switches back to safe
		CHECK( JettisonStep( j, false, true, none, shld, false ) );// jettison
		CHECK( j.separated[0] );
	}
	{
		// the guillotine needs the arm switch in GUILLOTINE and the jettison the arm switch in JETT
		Jettison j;
		JettisonReset( j );
		const bool shld[4] = {true, false, false, false};
		JettisonStep( j, false, true, shld, none, false );
		CHECK( !j.cut[0] );
		JettisonStep( j, true, false, none, shld, false );
		CHECK( !j.cut[0] );
	}
	{
		// the arm that lies on its supports: the shoulder and the three supports have to be separated
		Jettison j;
		JettisonReset( j );
		const bool all[4] = {true, true, true, true};
		JettisonStep( j, true, false, all, none, true );
		CHECK( j.cut[0] && j.cut[1] && j.cut[2] && j.cut[3] );
		const bool shld[4] = {true, false, false, false};
		CHECK( !JettisonStep( j, false, true, none, shld, true ) );
		const bool two[4] = {false, true, true, false};
		CHECK( !JettisonStep( j, false, true, none, two, true ) );
		const bool aft[4] = {false, false, false, true};
		CHECK( JettisonStep( j, false, true, none, aft, true ) );
	}
}

static void test_relnav( void )
{
	using namespace relnav;
	// the orbiter on a circular orbit of 400 km, the target 10 km ahead and 1 km above
	const double r0 = 6778137.0;
	const double v0 = sqrt( MU_EARTH / r0 );
	State orb = {_V( r0, 0.0, 0.0 ), _V( 0.0, v0, 0.0 )};
	State tgt = Propagate( {_V( r0 + 1000.0, 0.0, 0.0 ), _V( 0.0, v0 * sqrt( r0 / (r0 + 1000.0) ), 0.0 )}, 0.0 );
	tgt.r = tgt.r + _V( 0.0, 10000.0, 0.0 );
	{
		// propagation: the energy of a circular orbit holds
		const State a = Propagate( orb, 5400.0 );
		CHECK_NEAR( length( a.r ), r0, 5.0 );
		CHECK_NEAR( length( a.v ), v0, 0.01 );
	}
	{
		// the filter with the vector of the ground (3 km and 3 m/s per axis) and the radar (range, rate and angles with noise) converges, and says how well
		Noise nz( 7u );
		Filter f;
		State start = tgt;
		start.r = start.r + _V( 2000.0, -1500.0, 2500.0 );
		start.v = start.v + _V( 2.0, -1.5, 2.5 );
		f.Init( start, 3000.0, 3.0 );
		const double err0 = length( f.x.r - tgt.r );
		int accepted = 0, rejected = 0;
		double ratioSum2 = 0.0;
		for (int s = 1; s <= 900; s++)
		{
			orb = Propagate( orb, 1.0 );
			tgt = Propagate( tgt, 1.0 );
			f.Predict( 1.0 );
			const VECTOR3 rel = tgt.r - orb.r, vrel = tgt.v - orb.v;
			const double rng = length( rel ), rate = dotp( rel / rng, vrel );
			VECTOR3 los = rel / rng;
			// the line of sight with the error of the radar: two small rotations about axes perpendicular to it
			VECTOR3 e1, e2;
			Filter::AngleAxes( los, e1, e2 );
			los = los + (e1 * nz.Gauss( RADAR_ANGLE_SIGMA )) + (e2 * nz.Gauss( RADAR_ANGLE_SIGMA ));
			los = los / length( los );
			const Residual r[4] = {
				f.Update( orb, M_RANGE, rng + nz.Gauss( RadarRangeSigma( rng ) ), RadarRangeSigma( rng ) ),
				f.Update( orb, M_RATE, rate + nz.Gauss( RADAR_RATE_SIGMA ), RADAR_RATE_SIGMA ),
				f.Update( orb, M_ANGLE_A, 0.0, RADAR_ANGLE_SIGMA, false, &los ),
				f.Update( orb, M_ANGLE_B, 0.0, RADAR_ANGLE_SIGMA, false, &los )};
			for (int k = 0; k < 4; k++)
			{
				CHECK( r[k].processed );
				if (r[k].accepted) accepted++;
				else rejected++;
				if (s > 300) ratioSum2 += r[k].ratio * r[k].ratio;
			}
		}
		const double err = length( f.x.r - tgt.r );
		CHECK( err < 0.1 * err0 );
		CHECK( err < 300.0 );
		CHECK( f.SigmaPos() < 0.2 * 3000.0 * sqrt( 3.0 ) );
		CHECK( rejected < 0.02 * (accepted + rejected) );
		// the residuals are consistent with their expected sigma (the mean of the squares of the ratios is about 1)
		const double ms = ratioSum2 / (600.0 * 4.0);
		CHECK( (ms > 0.3) && (ms < 3.0) );
		CHECK( fabs( length( f.x.r - tgt.r ) ) < 5.0 * f.SigmaPos() );
	}
	{
		// a wild measurement is rejected, unless the crew overrides the editing
		Filter f;
		f.Init( tgt, 100.0, 0.1 );
		const double rng = length( tgt.r - orb.r );
		Residual r = f.Update( orb, M_RANGE, rng + 5000.0, 30.0 );
		CHECK( r.processed && !r.accepted );
		CHECK( fabs( r.ratio ) > EDIT_RATIO );
		const double before = length( f.x.r - tgt.r );
		CHECK_NEAR( before, 0.0, 1e-9 );
		r = f.Update( orb, M_RANGE, rng + 5000.0, 30.0, true );
		CHECK( r.accepted );
		CHECK( length( f.x.r - tgt.r ) > 10.0 );
	}
	{
		// a COAS mark inside the field of view is a line of sight with the error of the crew; the filter without data grows its uncertainty
		Filter f;
		f.Init( tgt, 100.0, 0.1 );
		const double s0 = f.SigmaPos();
		f.Predict( 600.0 );
		CHECK( f.SigmaPos() > s0 );
		CHECK( AngleBetween( _V( 1.0, 0.0, 0.0 ), _V( cos( 0.01 ), sin( 0.01 ), 0.0 ) ) < COAS_HALF_FOV );
	}
	{
		// the angles of the radar and the line of sight in the local frame
		const VECTOR3 u = LosFromRadarAngles( 0.0, 0.0 );
		CHECK_NEAR( u.y, 1.0, 1e-12 );
		const VECTOR3 w = LosFromRadarAngles( 10.0, 5.0 );
		CHECK_NEAR( length( w ), 1.0, 1e-12 );
		CHECK( w.x < 0.0 );// AZ positive: the target at -x
		CHECK( w.z > 0.0 );
		CHECK_NEAR( atan2( -w.x, w.y ) * DEG, 10.0, 1e-9 );
		CHECK_NEAR( RadarRangeSigma( 1000.0 ), RADAR_RANGE_SIGMA_MIN, 1e-9 );
		CHECK_NEAR( RadarRangeSigma( 100000.0 ), 1000.0, 1e-9 );
	}
}

static void test_rms_faults( void )
{
	using namespace rmsdyn;
	// a healthy joint never trips the check, a runaway one does after the time of the check
	double acc = 0.0;
	bool trip = false;
	for (int s = 0; s < 1000; s++) trip = trip || EnvelopeTrip( 1.27, 1.27, 0.08, acc );
	CHECK( !trip );
	acc = 0.0;
	int steps = 0;
	while (!EnvelopeTrip( RunawayRate( 0, 1 ), 0.0, 0.08, acc ) && (steps < 1000)) steps++;
	CHECK( (steps > 2) && (steps < 10) );
	// a short excess decays
	acc = 0.0;
	EnvelopeTrip( 1.0, 0.0, 0.2, acc );
	for (int s = 0; s < 10; s++) EnvelopeTrip( 0.0, 0.0, 0.2, acc );
	CHECK( acc == 0.0 );
	CHECK( RunawayRate( 3, -1 ) == -rmsmotor::COARSE_RATE[3] );
	CHECK( (RUNAWAY_SHARE + TACH_SHARE) < 1.0 );
}

// the loads that the arm transmits to a payload limit the acceleration of the joints: with the LDEF (9.7 t) at the end of the arm the reaction on the orbiter is
// about the 12 lb of shear of the PDRS Overview Workbook (Appendix B), not ten times more
static void test_rms_load_limit( void )
{
	using namespace rmsdyn;
	const double q[6] = { 58.6, 83.8, -102.5, -95.1, 32.3, 256.5 };// pose of the log of the session with the LDEF
	const rmskin::Pose pose = rmskin::Forward( q );
	double inertia[6];
	const double mass = 9724.0;
	rmsmotor::JointInertia( pose, mass, pose.posEE, 8.7, inertia );
	double fOld = 0.0, fNew = 0.0;
	for (int j = 0; j < 6; j++)
	{
		const VECTOR3 r = pose.posEE - pose.jPos[j];
		const VECTOR3 a = pose.jAxis[j] / length( pose.jAxis[j] );
		const double lever = length( crossp( r, a ) );
		const double aOld = AccelLimit( j, inertia[j], false ) * RAD;// [rad/s^2]
		const double aNew = AccelLimit( j, inertia[j], false, lever ) * RAD;
		CHECK( aNew <= aOld );
		CHECK_NEAR( AccelLimit( j, inertia[j], true, lever ), AccelLimit( j, inertia[j], true ), 1e-12 );// the loads limit the motor, not the brake
		// force on the payload that gives this torque at the lever, plus the moment (the payload mass times the acceleration of a point at the lever)
		const double forceOld = mass * aOld * lever, forceNew = mass * aNew * lever;
		if (g_verbose) printf( "joint %d: lever %.1f m, inertia %.3g kg m2, accel %.4f -> %.4f rad/s2, payload force %.0f -> %.0f N, tip accel %.4f -> %.4f m/s2\n", j, lever, inertia[j], aOld, aNew, forceOld, forceNew, aOld * lever, aNew * lever );
		if (forceOld > fOld) fOld = forceOld;
		if (forceNew > fNew) fNew = forceNew;
		if (lever > 2.0) CHECK( aNew * lever < 0.03 );// [m/s^2] a tip acceleration of this size is a payload of 9.7 t pushed with about 300 N
	}
	CHECK( fNew < fOld );
	CHECK( fNew < 0.3 * fOld || fOld < 400.0 );
	CHECK_NEAR( LoadTorqueLimit( 0.0 ), 230.0 * 1.3558179, 1e-9 );
	CHECK_NEAR( LoadTorqueLimit( 10.0 ) - LoadTorqueLimit( 0.0 ), 10.0 * 12.0 * 4.4482216, 1e-9 );
}

static void test_rms_dynamics( void )
{
	using namespace rmsdyn;
	for (int j = 0; j < 6; j++)
	{
		// a light joint follows the command within a step of 80 ms; a loaded one needs seconds
		const double light = AccelLimit( j, 1.0e3, false );
		const double heavy = AccelLimit( j, 1.0e7, false );
		CHECK( heavy < light );
		CHECK_NEAR( light / heavy, 1.0e4, 1e-6 );
		CHECK( Step( 0.0, rmsmotor::COARSE_RATE[j], 0.08, light ) == rmsmotor::COARSE_RATE[j] );// reaches the coarse rate in one step
		double r = 0.0;
		int n = 0;
		while ((r < rmsmotor::COARSE_RATE[j]) && (n < 100000))
		{
			r = Step( r, rmsmotor::COARSE_RATE[j], 0.08, heavy );
			n++;
		}
		CHECK( n > 1 );
		CHECK( r == rmsmotor::COARSE_RATE[j] );
		// the brake stops faster than the motor and the heavier arm needs a longer distance
		CHECK( AccelLimit( j, 1.0e6, true ) > AccelLimit( j, 1.0e6, false ) );
		CHECK( StoppingDistance( rmsmotor::COARSE_RATE[j], AccelLimit( j, 2.0e6, true ) ) > StoppingDistance( rmsmotor::COARSE_RATE[j], AccelLimit( j, 1.0e6, true ) ) );
	}
	CHECK( Step( 1.0, 0.0, 0.1, 1.0 ) == 0.9 );
	CHECK( Step( -1.0, 0.0, 0.1, 1.0 ) == -0.9 );
	CHECK( Step( 0.05, 0.0, 0.1, 1.0 ) == 0.0 );
}

static void test_eps_feeders( void )
{
	using namespace epsmodel;
	{
		// the feeder: the load sees a lower voltage and draws more current than on the bus, the bus carries the same power plus the loss of the cable
		Eps e;
		const int k = e.AddLoad( N_MNA, 3000.0 );
		e.StartNominal();
		e.Settle( 30 );
		const double i0 = e.load[k].current;
		const double v0 = e.volt[N_MNA];
		e.load[k].rFeed = 0.05;
		e.Settle( 30 );
		CHECK( e.converged );
		CHECK( e.load[k].current > i0 );
		const double vt = e.TerminalVoltage( k );
		CHECK( vt < e.volt[N_MNA] - 1.0 );
		CHECK_NEAR( vt * e.load[k].current, 3000.0, 3.0 );// the load still draws its power
		CHECK( e.volt[N_MNA] < v0 );
		CHECK_NEAR( e.FeederLoss(), e.load[k].current * e.load[k].current * 0.05, 1e-6 );
		CHECK( e.BranchLoss() > 0.0 );
	}
	{
		// a feeder that cannot carry the power: the load collapses to the resistive branch and the current stays finite
		Eps e;
		const int k = e.AddLoad( N_MNA, 3000.0, 0.0, 5.0 );
		e.StartNominal();
		e.load[k].rFeed = 0.5;
		e.Settle( 30 );
		CHECK( e.converged );
		CHECK( e.load[k].current < 120.0 );
		CHECK( e.load[k].current > 10.0 );
	}
	{
		// the electronics drop out at the terminals, not at the bus: a bus above the minimum with a long feeder is a brownout for that load
		Eps e;
		const int k = e.AddLoad( N_MNA, 800.0, 0.0, 24.0 );
		e.StartNominal();
		e.load[k].rFeed = 0.3;// 800 W at 30 V: 27 A, 8 V of drop
		e.Settle( 30 );
		bool everDropped = false;
		for (int s = 0; s < 40; s++)
		{
			e.Step( 0.1 );
			if (e.load[k].dropped) everDropped = true;
		}
		CHECK( everDropped );// it drops out although the bus is well above 24 V
		CHECK( e.volt[N_MNA] > 27.0 );
	}
	{
		// the starting current of a motor: a multiple of the steady current that decays, and the protection lets it pass
		Eps e;
		const int k = e.AddLoad( N_MNA, 400.0, 20.0 );
		e.load[k].inrushK = 5.0;
		e.load[k].inrushTau = 0.3;
		e.load[k].on = false;
		e.StartNominal();
		e.Settle( 30 );
		e.load[k].on = true;
		e.Step( 0.02 );
		const double first = e.load[k].current;
		for (int s = 0; s < 40; s++) e.Step( 0.05 );
		const double later = e.load[k].current;
		CHECK( first > 3.0 * later );
		CHECK_NEAR( later * e.volt[N_MNA], 400.0, 8.0 );
		CHECK( !e.load[k].tripped );
		CHECK( e.InrushMultiple( k ) < 1.01 );
	}
}

static void test_eps_stack( void )
{
	using namespace epsmodel;
	FuelCell f{};
	f.on = false; f.runTime = 0.0; f.fault = FC_FAULT_NONE; f.faultTime = 0.0;
	CHECK_NEAR( FcStackTemp( f ), FC_AMBIENT_F, 1e-9 );
	CHECK( !FcReady( f ) );
	f.on = true;
	f.runTime = 10.0;
	CHECK( !FcReady( f ) );
	f.runTime = 1500.0;// the longest start of JSC: 25 minutes
	CHECK( FcReady( f ) );
	CHECK( FcStackTemp( f ) > 190.0 );
	f.runTime = 600.0;// the 187 F come after 15 to 25 minutes
	CHECK( !FcReady( f ) );
	f.runTime = 1300.0;
	CHECK( FcReady( f ) );
	f.fault = FC_FAULT_COOLANT; f.faultTime = FC_COOLANT_DEAD_TIME;
	CHECK( FcStackTemp( f ) > FC_STACK_F + 40.0 );

	{
		// a cell that is stopped cools slowly, and one that is started again soon is ready as soon as the timer of 30 s ends
		FuelCell g{};
		g.on = true; g.runTime = 3000.0; g.startT = FC_AMBIENT_F; g.fault = FC_FAULT_NONE; g.faultTime = 0.0;
		const double hot = FcStackTemp( g );
		CHECK( hot > 200.0 );
		FcStop( g );
		CHECK( !g.on );
		CHECK_NEAR( FcStackTemp( g ), hot, 1e-6 );
		g.offTime = 120.0;// 2 minutes
		CHECK( (FcStackTemp( g ) < hot) && (FcStackTemp( g ) > FC_READY_STACK_F) );
		FcStart( g );
		CHECK( g.on );
		CHECK( !FcReady( g ) );// the timer
		g.runTime = FC_READY_TIMER + 1.0;
		CHECK( FcReady( g ) );// warm: no 20 minutes of warm-up
		FcStop( g );
		g.offTime = 4.0 * FC_COOL_TAU_SLOW;
		CHECK( FcStackTemp( g ) < FC_AMBIENT_F + 10.0 );
		FcStart( g );
		g.runTime = FC_READY_TIMER + 1.0;
		CHECK( !FcReady( g ) );// cold: the warm-up
	}
}

static void test_eps_reactants( void )
{
	using namespace epsmodel;
	// one hour at 7 kW per bus: 5 lb of oxygen, 0.64 lb of hydrogen, and 234 Ah per cell (steps of 10 s, the network is quasi static)
	Eps e;
	e.AddLoad( N_MNA, 7000.0 );
	e.AddLoad( N_MNB, 7000.0 );
	e.AddLoad( N_MNC, 7000.0 );
	e.StartNominal();
	const double t0 = e.fc[0].runTime;
	for (int k = 0; k < 360; k++) e.Step( 10.0 );
	for (int k = 0; k < 3; k++)
	{
		CHECK_NEAR( e.fc[k].o2Used, 5.05, 0.15 );
		CHECK_NEAR( e.fc[k].h2Used, 0.636, 0.02 );
		CHECK_NEAR( e.fc[k].waterMade, e.fc[k].o2Used + e.fc[k].h2Used, 1e-9 );
		CHECK_NEAR( e.fc[k].ampHours, 234.0, 6.0 );
		CHECK_NEAR( e.fc[k].runTime - t0, 3600.0, 1e-6 );
	}
	// the cells degrade with the use: the voltage of the bus falls a little, and a purge brings it back
	const double v = e.volt[N_MNA];
	CHECK( e.fc[0].ampHours > 200.0 );
	e.Purge( 0 );
	e.Step( 1.0 );
	CHECK( e.volt[N_MNA] > v );
}


// the external keyboard of the DPS (Keyboard\KeyboardCore): the keys, the names, the lines of keys, the commands of the text protocol, the state
static void test_keyboard_core( void )
{
	using namespace kbcore;

	// the 32 keys: the table agrees with the numbers of the API and every key has a name that finds it again
	for (int k = 1; k <= ssvapi::KEY_COUNT; k++)
	{
		CHECK( Key( k ).key == k );
		CHECK( KeyFromName( Key( k ).name ) == k );
	}
	CHECK( KeyFromName( "fault summ" ) == ssvapi::KEY_FAULT_SUMM );
	CHECK( KeyFromName( "GPC/CRT" ) == ssvapi::KEY_GPC_CRT );
	CHECK( KeyFromName( "i/o reset" ) == ssvapi::KEY_IO_RESET );
	CHECK( KeyFromName( "+" ) == ssvapi::KEY_PLUS );
	CHECK( KeyFromName( "-" ) == ssvapi::KEY_MINUS );
	CHECK( KeyFromName( "." ) == ssvapi::KEY_DOT );
	CHECK( KeyFromName( "enter" ) == ssvapi::KEY_EXEC );
	CHECK( KeyFromName( "nonsense" ) == 0 );
	CHECK( KeyFromName( "" ) == 0 );
	// the layout: 8 rows of 4 keys, EXEC at the left of the second row of digits
	CHECK( RowOf( ssvapi::KEY_FAULT_SUMM ) == 0 );
	CHECK( ColumnOf( ssvapi::KEY_ACK ) == 3 );
	CHECK( RowOf( ssvapi::KEY_PRO ) == ROWS - 1 );
	CHECK( ColumnOf( ssvapi::KEY_PRO ) == COLUMNS - 1 );
	CHECK( Key( ssvapi::KEY_EXEC ).style == STYLE_FUNCTION );
	CHECK( Key( ssvapi::KEY_5 ).style == STYLE_DATA );

	// the keyboards
	CHECK( KeyboardFromName( "cdr" ) == ssvapi::KEYBOARD_CDR );
	CHECK( KeyboardFromName( "C2R" ) == ssvapi::KEYBOARD_PLT );
	CHECK( KeyboardFromName( "a12a2" ) == ssvapi::KEYBOARD_MS );
	CHECK( KeyboardFromName( "xyz" ) == -1 );
	CHECK( std::string( KeyboardName( ssvapi::KEYBOARD_MS ) ) == "MS" );
	CHECK( std::string( KeyboardName( 7 ) ).empty() );

	// the keys of the PC
	CHECK( KeyFromVirtualKey( 0x70, false ) == ssvapi::KEY_FAULT_SUMM );// F1
	CHECK( KeyFromVirtualKey( 0x75, false ) == ssvapi::KEY_IO_RESET );// F6
	CHECK( KeyFromVirtualKey( 0x0D, false ) == ssvapi::KEY_EXEC );
	CHECK( KeyFromVirtualKey( 0x08, false ) == ssvapi::KEY_CLEAR );
	CHECK( KeyFromVirtualKey( '5', false ) == ssvapi::KEY_5 );
	CHECK( KeyFromVirtualKey( '5', true ) == 0 );// the shift makes a sign of a digit of the row
	CHECK( KeyFromVirtualKey( 0x65, false ) == ssvapi::KEY_5 );// the numeric keypad
	CHECK( KeyFromVirtualKey( 'C', false ) == ssvapi::KEY_C );
	CHECK( KeyFromVirtualKey( 'G', false ) == 0 );
	CHECK( KeyFromVirtualKey( 'O', false ) == ssvapi::KEY_OPS );
	CHECK( KeyFromChar( 'e' ) == ssvapi::KEY_E );
	CHECK( KeyFromChar( '+' ) == ssvapi::KEY_PLUS );
	CHECK( KeyFromChar( 'z' ) == 0 );
	// the names of the keys of the PC and the table that the configuration changes
	CHECK( VirtualKeyFromName( "f7" ) == 0x76 );
	CHECK( VirtualKeyFromName( "F12" ) == 0x7B );
	CHECK( VirtualKeyFromName( "F13" ) == 0 );
	CHECK( VirtualKeyFromName( "num5" ) == 0x65 );
	CHECK( VirtualKeyFromName( "Enter" ) == 0x0D );
	CHECK( VirtualKeyFromName( "q" ) == 'Q' );
	CHECK( VirtualKeyFromName( "" ) == 0 );
	CHECK( VirtualKeyFromName( "xx" ) == 0 );
	CHECK( VirtualKeyName( 0x72 ) == "F3" );
	CHECK( VirtualKeyName( 0x0D ) == "Ent" );
	CHECK( VirtualKeyName( 0x08 ) == "BS" );
	CHECK( PcHint( ssvapi::KEY_ITEM ) == "I" );
	CHECK( PcHint( ssvapi::KEY_ACK ) == "F4" );
	CHECK( PcHint( ssvapi::KEY_5 ).empty() );// the label of the key says it
	CHECK( MapPcKeys( ssvapi::KEY_ITEM, "q, F7" ) );
	CHECK( KeyFromVirtualKey( 'Q', false ) == ssvapi::KEY_ITEM );
	CHECK( KeyFromVirtualKey( 0x76, false ) == ssvapi::KEY_ITEM );
	CHECK( KeyFromVirtualKey( 'I', false ) == 0 );// the old key of ITEM is free now
	CHECK( PcHint( ssvapi::KEY_ITEM ) == "Q" );
	CHECK( MapPcKeys( ssvapi::KEY_OPS, "Q" ) );// the key goes from ITEM to OPS
	CHECK( KeyFromVirtualKey( 'Q', false ) == ssvapi::KEY_OPS );
	CHECK( KeyFromVirtualKey( 0x76, false ) == ssvapi::KEY_ITEM );
	CHECK( !MapPcKeys( ssvapi::KEY_SPEC, "F1, nonsense" ) );// nothing changes
	CHECK( KeyFromVirtualKey( 0x70, false ) == ssvapi::KEY_FAULT_SUMM );
	CHECK( KeyFromVirtualKey( 'S', false ) == ssvapi::KEY_SPEC );
	CHECK( !MapPcKeys( ssvapi::KEY_SPEC, "Tab" ) );// Tab and Escape are not free
	CHECK( !MapPcKeys( ssvapi::KEY_SPEC, "Escape" ) );
	CHECK( MapPcKeys( ssvapi::KEY_SPEC, "" ) );
	CHECK( KeyFromVirtualKey( 'S', false ) == 0 );// off the PC keyboard
	CHECK( MapPcKeys( ssvapi::KEY_5, "T" ) );
	CHECK( KeyFromVirtualKey( '5', false ) == 0 );
	CHECK( KeyFromVirtualKey( 0x65, false ) == 0 );
	CHECK( KeyFromVirtualKey( 'T', false ) == ssvapi::KEY_5 );
	ResetPcKeys();
	CHECK( KeyFromVirtualKey( 'I', false ) == ssvapi::KEY_ITEM );
	CHECK( KeyFromVirtualKey( 'S', false ) == ssvapi::KEY_SPEC );
	CHECK( KeyFromVirtualKey( '5', false ) == ssvapi::KEY_5 );
	CHECK( KeyFromVirtualKey( 'Q', false ) == 0 );

	// the keys that Orbiter gives to the plugins
	CHECK( KeyFromOapiKey( OAPI_KEY_I, false ) == ssvapi::KEY_ITEM );
	CHECK( KeyFromOapiKey( OAPI_KEY_RETURN, false ) == ssvapi::KEY_EXEC );
	CHECK( KeyFromOapiKey( OAPI_KEY_NUMPADENTER, false ) == ssvapi::KEY_EXEC );
	CHECK( KeyFromOapiKey( OAPI_KEY_F3, false ) == ssvapi::KEY_MSG_RESET );
	CHECK( KeyFromOapiKey( OAPI_KEY_NUMPAD5, false ) == ssvapi::KEY_5 );
	CHECK( KeyFromOapiKey( OAPI_KEY_5, false ) == ssvapi::KEY_5 );
	CHECK( KeyFromOapiKey( OAPI_KEY_5, true ) == 0 );// the shift makes a sign of the digit
	CHECK( KeyFromOapiKey( OAPI_KEY_EQUALS, true ) == ssvapi::KEY_PLUS );
	CHECK( KeyFromOapiKey( OAPI_KEY_ADD, false ) == ssvapi::KEY_PLUS );
	CHECK( KeyFromOapiKey( OAPI_KEY_BACK, false ) == ssvapi::KEY_CLEAR );
	CHECK( KeyFromOapiKey( OAPI_KEY_Z, false ) == 0 );// not a key of the keyboard: Orbiter keeps it
	CHECK( KeyFromOapiKey( OAPI_KEY_ESCAPE, false ) == 0 );
	CHECK( KeyFromOapiKey( OAPI_KEY_LEFT, false ) == 0 );
	CHECK( KeyFromOapiKey( 0, false ) == 0 );
	// every key of the keyboard can be pressed from the PC (with the default table)
	for (int k = 1; k <= ssvapi::KEY_COUNT; k++)
	{
		bool reachable = false;
		for (unsigned o = 1; o < 0xE0; o++) reachable = reachable || (KeyFromOapiKey( o, false ) == k);
		CHECK( reachable );
	}
	// the lines of keys: words and characters, the longest name first
	std::vector<int> keys;
	size_t at = 99;
	CHECK( ParseKeys( "ITEM 1 +5 EXEC", keys, at ) );
	const int expectItem[] = {ssvapi::KEY_ITEM, ssvapi::KEY_1, ssvapi::KEY_PLUS, ssvapi::KEY_5, ssvapi::KEY_EXEC};
	CHECK( keys.size() == 5 );
	for (size_t i = 0; (i < keys.size()) && (i < 5); i++) CHECK( keys[i] == expectItem[i] );
	CHECK( ParseKeys( "ops201pro", keys, at ) );
	const int expectOps[] = {ssvapi::KEY_OPS, ssvapi::KEY_2, ssvapi::KEY_0, ssvapi::KEY_1, ssvapi::KEY_PRO};
	CHECK( keys.size() == 5 );
	for (size_t i = 0; (i < keys.size()) && (i < 5); i++) CHECK( keys[i] == expectOps[i] );
	CHECK( ParseKeys( "gpc/crt, I/O RESET fault summ", keys, at ) );
	CHECK( keys.size() == 3 );
	CHECK( (keys.size() == 3) && (keys[0] == ssvapi::KEY_GPC_CRT) && (keys[1] == ssvapi::KEY_IO_RESET) && (keys[2] == ssvapi::KEY_FAULT_SUMM) );
	CHECK( ParseKeys( "ABCDEF", keys, at ) && (keys.size() == 6) );
	CHECK( ParseKeys( "ack", keys, at ) && (keys.size() == 1) && (keys[0] == ssvapi::KEY_ACK) );// ACK, not A C K
	CHECK( ParseKeys( "", keys, at ) && keys.empty() );
	CHECK( !ParseKeys( "ITEM 1 X", keys, at ) );
	CHECK( at == 7 );// the position of X
	CHECK( keys.size() == 2 );// the keys before the error are kept

	// the commands
	Command c = ParseCommand( "KEY CDR ITEM 1 EXEC" );
	CHECK( c.type == Command::CMD_KEY );
	CHECK( c.keyboard == ssvapi::KEYBOARD_CDR );
	CHECK( c.keys.size() == 3 );
	c = ParseCommand( "key ops 201 pro" );
	CHECK( c.type == Command::CMD_KEY );
	CHECK( c.keyboard == -1 );// no keyboard: the one of the window
	CHECK( c.keys.size() == 5 );
	c = ParseCommand( "KEY MS ACK" );
	CHECK( (c.type == Command::CMD_KEY) && (c.keyboard == ssvapi::KEYBOARD_MS) && (c.keys.size() == 1) );
	c = ParseCommand( "SELECT plt" );
	CHECK( (c.type == Command::CMD_SELECT) && (c.keyboard == ssvapi::KEYBOARD_PLT) );
	CHECK( ParseCommand( "SELECT" ).type == Command::CMD_ERROR );
	CHECK( ParseCommand( "SELECT 9" ).type == Command::CMD_ERROR );
	CHECK( ParseCommand( "KEY" ).type == Command::CMD_ERROR );
	CHECK( ParseCommand( "KEY CDR" ).type == Command::CMD_ERROR );
	CHECK( ParseCommand( "KEY CDR Q" ).type == Command::CMD_ERROR );
	CHECK( ParseCommand( "FIRE" ).type == Command::CMD_ERROR );
	CHECK( ParseCommand( "FIRE" ).error.find( "FIRE" ) != std::string::npos );
	CHECK( ParseCommand( "  " ).type == Command::CMD_NONE );
	CHECK( ParseCommand( "ping" ).type == Command::CMD_PING );
	CHECK( ParseCommand( "STATE" ).type == Command::CMD_STATE );

	// the state: the keyboard goes to the IDP that has it selected, the scratch pad is shown only when the IDP is powered
	ssvapi::KeyboardState st;
	memset( &st, 0, sizeof( st ) );
	st.receivingIdp[ssvapi::KEYBOARD_CDR] = 2;
	st.majorMode = 202;
	st.idp[1].powered = 1;
	st.idp[1].majorFunction = ssvapi::MAJOR_FUNCTION_SM;
	st.idp[1].spec = 51;
	st.idp[1].disp = -1;
	strcpy( st.idp[1].scratchPad, "ITEM 1 +5" );
	CHECK( ReceivingIdp( st, ssvapi::KEYBOARD_CDR ) == 2 );
	CHECK( ReceivingIdp( st, ssvapi::KEYBOARD_PLT ) == 0 );
	CHECK( ReceivingIdp( st, 5 ) == 0 );
	const std::string s = FormatState( true, st, ssvapi::KEYBOARD_CDR );
	CHECK( s.find( "KEYBOARD=CDR" ) != std::string::npos );
	CHECK( s.find( "IDP=2" ) != std::string::npos );
	CHECK( s.find( "MM=202" ) != std::string::npos );
	CHECK( s.find( "POWERED=0100" ) != std::string::npos );
	CHECK( s.find( "MF=SM" ) != std::string::npos );
	CHECK( s.find( "SPEC=51" ) != std::string::npos );
	CHECK( s.find( "PAD=\"ITEM 1 +5\"" ) != std::string::npos );
	st.idp[1].powered = 0;// no electricity: the IDP shows nothing
	const std::string dark = FormatState( true, st, ssvapi::KEYBOARD_CDR );
	CHECK( dark.find( "POWERED=0000" ) != std::string::npos );
	CHECK( dark.find( "PAD=\"\"" ) != std::string::npos );
	const std::string none = FormatState( false, st, ssvapi::KEYBOARD_CDR );// no orbiter
	CHECK( none.find( "VESSEL=0" ) != std::string::npos );
	CHECK( none.find( "IDP=0" ) != std::string::npos );
	CHECK( none.find( "MM=0" ) != std::string::npos );
	CHECK( none.find( "PAD" ) == std::string::npos );
}


// the external MDU (ExternalMDU\MduCore): the picture in the window, the keys of the edge menu where the display draws them, the choice of the display
static void test_mdu_core( void )
{
	using namespace mducore;

	// the picture is a square under the bar, in the middle of the window, whatever the shape of the window is
	const int sizes[][2] = {{450, 560}, {800, 400}, {300, 360}, {1000, 1000}};
	for (const auto& wh : sizes)
	{
		const int w = wh[0], h = wh[1];
		const Box p = PictureBox( w, h );
		CHECK( p.w == p.h );
		CHECK( p.w > 0 );
		CHECK( p.x >= 0 );
		CHECK( (p.x + p.w) <= w );
		CHECK( p.y >= BAR_HEIGHT );
		CHECK( (p.y + p.h) <= h );
		CHECK( abs( p.x - (w - (p.x + p.w)) ) <= 1 );// in the middle
		CHECK( (p.w == (w - (2 * MARGIN))) || (p.y + p.h) >= (h - MARGIN - 1) );// it fills the width or the height
	}
	const Box tiny = PictureBox( 10, 10 );
	CHECK( tiny.w == 0 );// no room: nothing is drawn, no negative size

	// the keys of the edge menu: five, side by side at the bottom of the picture, found by the point in the middle of each and not by a point between
	const int w = 512 + (2 * MARGIN), h = 512 + BAR_HEIGHT + MARGIN;// the window of the size of the picture: 1 pixel is 1 pixel
	const Box pic = PictureBox( w, h );
	CHECK( pic.w == 512 );
	for (int k = 0; k < ssvapi::MDU_BUTTON_COUNT; k++)
	{
		const Box b = EdgeKeyBox( w, h, k );
		CHECK( b.w == 72 );
		CHECK( b.x == (pic.x + 66 + (76 * k) - 36) );// the frame that MDU::PaintEdgeMenu draws: centered at 66 + 76 k, 72 wide
		CHECK( b.y == (pic.y + 484) );
		CHECK( HitEdgeKey( w, h, b.x + (b.w / 2), b.y + (b.h / 2) ) == k );
	}
	CHECK( HitEdgeKey( w, h, pic.x + 66 + 38, pic.y + 495 ) == -1 );// the gap between the first and the second key
	CHECK( HitEdgeKey( w, h, pic.x + 66, pic.y + 100 ) == -1 );// the page above the keys
	CHECK( HitEdgeKey( w, h, 2, 2 ) == -1 );// the bar
	// the keys follow the picture when the window is bigger
	const Box big = PictureBox( 2 * w, 2 * h );
	const Box k0 = EdgeKeyBox( 2 * w, 2 * h, 0 );
	CHECK( k0.x >= big.x );
	CHECK( HitEdgeKey( 2 * w, 2 * h, k0.x + (k0.w / 2), k0.y + (k0.h / 2) ) == 0 );
	CHECK( (k0.y + k0.h) <= (big.y + big.h) );

	// the arrows of the bar
	CHECK( HitArrow( w, h, ArrowBox( 0, w ).x + 3, ArrowBox( 0, w ).y + 3 ) == 0 );
	CHECK( HitArrow( w, h, ArrowBox( 1, w ).x + 3, ArrowBox( 1, w ).y + 3 ) == 1 );
	CHECK( HitArrow( w, h, w / 2, h / 2 ) == -1 );
	CHECK( ArrowBox( 0, w ).y + ArrowBox( 0, w ).h <= BAR_HEIGHT );

	// the displays
	CHECK( NextMdu( 0, 1 ) == 1 );
	CHECK( NextMdu( ssvapi::MDU_COUNT - 1, 1 ) == 0 );
	CHECK( NextMdu( 0, -1 ) == (ssvapi::MDU_COUNT - 1) );
	int round = 3;
	for (int i = 0; i < ssvapi::MDU_COUNT; i++) round = NextMdu( round, 1 );
	CHECK( round == 3 );// all the displays are visited and the choice comes back
	for (int i = 0; i < ssvapi::MDU_COUNT; i++) CHECK( MduFromName( ssvapi::MduName( i ) ) == i );
	CHECK( MduFromName( "plt2" ) == ssvapi::MDU_PLT2 );
	CHECK( MduFromName( "nonsense" ) == -1 );
	// the list of displays of the windows: the first one that no window shows
	int bad = -1;
	const std::vector<int> list = ParseDisplays( "CDR1, plt1 ,, MFD2", &bad );
	CHECK( bad == 0 );
	CHECK( list.size() == 3 );
	CHECK( (list.size() == 3) && (list[0] == ssvapi::MDU_CDR1) && (list[1] == ssvapi::MDU_PLT1) && (list[2] == ssvapi::MDU_MFD2) );
	CHECK( ParseDisplays( "CDR1, nonsense, X", &bad ).size() == 1 );
	CHECK( bad == 2 );
	CHECK( ParseDisplays( "", &bad ).empty() );
	bool shown[ssvapi::MDU_COUNT] = {};
	CHECK( PickDisplay( list, shown ) == ssvapi::MDU_CDR1 );
	shown[ssvapi::MDU_CDR1] = true;
	CHECK( PickDisplay( list, shown ) == ssvapi::MDU_PLT1 );
	shown[ssvapi::MDU_PLT1] = true;
	shown[ssvapi::MDU_CDR2] = true;// a window that is not in the list does not count
	CHECK( PickDisplay( list, shown ) == ssvapi::MDU_MFD2 );
	shown[ssvapi::MDU_MFD2] = true;
	CHECK( PickDisplay( list, shown ) == ssvapi::MDU_CDR1 );// all of them are shown: the first one again
	CHECK( PickDisplay( std::vector<int>(), shown ) == -1 );
	CHECK( std::string( PageName( 1 ) ) == "A/E PFD" );
	CHECK( std::string( PageName( 99 ) ) == "?" );
	CHECK( EdgeKeyFromChar( '1' ) == 0 );
	CHECK( EdgeKeyFromChar( '5' ) == 4 );
	CHECK( EdgeKeyFromChar( '6' ) == -1 );
	CHECK( EdgeKeyFromChar( 'a' ) == -1 );
	// offscreen repaint skipping (plugin timer does not repaint unchanged pages; content, size or highlight changes repaint once)
	{
		RepaintTracker rt;
		unsigned char px[64] = {0};
		const unsigned h0 = HashPicture( px, sizeof( px ) );
		CHECK( rt.ShouldRepaint( h0, 400, 500, -1, -1 ) );
		CHECK( !rt.ShouldRepaint( h0, 400, 500, -1, -1 ) );
		px[10] = 1;
		const unsigned h1 = HashPicture( px, sizeof( px ) );
		CHECK( h1 != h0 );
		CHECK( rt.ShouldRepaint( h1, 400, 500, -1, -1 ) );
		CHECK( !rt.ShouldRepaint( h1, 400, 500, -1, -1 ) );
		CHECK( rt.ShouldRepaint( h1, 400, 500, 2, -1 ) );// hover highlight change
		CHECK( !rt.ShouldRepaint( h1, 400, 500, 2, -1 ) );
		CHECK( rt.ShouldRepaint( h1, 400, 500, 2, 2 ) );// pressed highlight change
		CHECK( rt.ShouldRepaint( h1, 410, 500, 2, 2 ) );// size change
		CHECK( rt.ShouldRepaint( h1, 410, 500, 2, 2, 1u ) );// status lamp / IDP / page change with identical pixels
		CHECK( !rt.ShouldRepaint( h1, 410, 500, 2, 2, 1u ) );
	}

}


// INV PWR talkback orientation (USA005437 Fig. 4-16: ON upper half, OFF lower half) and pure MDU auto-port selection.
// BFS pure rules: resident MM set, BFS TIME UPDATES parsing and independent clock fields/formatting.
// Physical FDF documents: independent state, format compatibility and occupancy.
static void test_fdf_book_map_and_click_quads( void )
{
	using namespace fdfbook;
	State fdf;
	fdf.surfaces = {{Format::Small,.46,.39},{Format::Large,.65,.45}};
	for (int i = 0; i < 4; i++) fdf.books.push_back( {std::to_string( i ), Format::Small, 30} );
	fdf.clips.resize( 4 );
	fdf.books[1].format = Format::Large;
	CHECK( !fdf.Place( 1,{0,0,0,0} ) );
	CHECK( fdf.Place( 0,{0,-.12,-.017,0} ) );
	CHECK( fdf.Place( 2,{0,.12,-.017,0} ) );
	CHECK( !fdf.Place( 3,{0,.10,-.01,0} ) );
	CHECK( fdf.Place( 1,{1,0,-.017,0} ) );
	CHECK( !fdf.Place( -1,{0,0,0,0} ) );
	CHECK( !fdf.Place( 0,{9,0,0,0} ) );
	CHECK( !fdf.Place( 0,{0,.4,0,0} ) );
	CHECK( fdf.Page( 0, 12 ) );
	CHECK( fdf.Mark( 0 ) );
	CHECK( fdf.Page( 1, 7 ) );
	CHECK( fdf.books[0].page == 12 && fdf.books[1].page == 7 );
	CHECK( fdf.books[0].bookmark == 12 && fdf.books[1].bookmark == -1 );
	const int detached = fdf.books[1].clip;
	CHECK( fdf.Return( 1,true ) && fdf.clips[detached].book == -1 && fdf.clips[detached].pose.surface == 1 );
	CHECK( !fdf.Place( 0,{1,0,-.017,0} ) );
	CHECK( fdf.ReturnClip( detached ) && fdf.clips[detached].pose.surface == -1 );
	CHECK( fdf.Place( 0,{1,.02,-.025,.18} ) && fdf.books[0].pose.surface == 1 );
	CHECK( fdf.books[0].page == 12 && fdf.books[0].bookmark == 12 );
	CHECK_NEAR( fdf.books[0].pose.angle,.18,1e-12 );
	CHECK( fdf.Return( 0 ) && fdf.books[0].pose.surface == -1 );
	CHECK( fdf.Restore( 1,{1,0,-.017,0},7,3,false ) );
	CHECK( fdf.books[1].page == 7 && fdf.books[1].bookmark == 3 );
	CHECK( !fdf.books[1].open );
	CHECK( !fdf.Restore( 0,{1,0,-.017,0},200,-2,true ) );
	CHECK( fdf.books[0].pose.surface == -1 && fdf.books[0].page == 29 && fdf.books[0].bookmark == -1 );
	CHECK( fdf.Return( 1,true ) );
	const int clip = fdf.FreeClip();
	CHECK( fdf.PlaceClip( clip,{1,-.15,-.06,0},Format::Small ) );
	CHECK( fdf.Place( 3,{1,-.15,-.06,0},clip ) );
	CHECK( fdf.clips[clip].book == 3 && fdf.books[3].clip == clip );
	CHECK( !fdf.PlaceClip( clip,{1,.15,-.15,0},Format::Small ) );
	CHECK( fdf.Return( 3 ) && fdf.clips[clip].book == -1 );
	CHECK( !fdf.CanPlace( 0,{1,0,0,std::numeric_limits<double>::quiet_NaN()} ) );
	CHECK( !fdf.Page( 0, 0 ) && !fdf.Page( 0, 30 ) );
	CHECK( fdf.Find( "3" ) == 3 && fdf.Find( "missing" ) == -1 );
	CHECK_NEAR( Width( Format::Small ), .1524, 1e-12 );
	CHECK_NEAR( Height( Format::Large ), .2794, 1e-12 );
	Transfer transfer;
	CHECK( !transfer.Active() );
	transfer.BeginBook( 0,{} );
	CHECK( transfer.Active() && transfer.selected == 0 && !transfer.preview && !transfer.allowed );
	const Pose edge = ClampToSurface( {0,.45,.45,0},fdf.surfaces[0],Format::Small,true );
	State emptySurface; emptySurface.surfaces.push_back( fdf.surfaces[0] );
	CHECK( emptySurface.Fits( edge,Format::Small,true ) );
	const Footprint footprint = Bounds( edge,Format::Small,true );
	CHECK_NEAR( footprint.x+footprint.halfWidth,fdf.surfaces[0].width*.5,1e-7 );
	CHECK_NEAR( footprint.y+footprint.halfHeight,fdf.surfaces[0].height*.5,1e-7 );
	transfer.Hover( edge,true );
	CHECK( transfer.preview && transfer.allowed && transfer.selected == 0 );
	transfer.Leave();// camera rotation or focus loss: keep the selected document
	CHECK( transfer.Active() && !transfer.preview && !transfer.allowed );
	transfer.Hover( {1,0,0,.2},false );
	CHECK( transfer.Active() && transfer.preview && !transfer.allowed );
	transfer.Cancel();
	CHECK( !transfer.Active() && !transfer.preview );
	transfer.BeginClip( 2,{1,0,0,0} );
	CHECK( transfer.selectedClip == 2 && transfer.selected == -1 );
	transfer.Cancel();
	CHECK( TurningLeafVisible( 0 ) && TurningLeafVisible( .65 ) && !TurningLeafVisible( 2.0/3.0 ) && !TurningLeafVisible( 1 ) );
	CHECK_NEAR(TurningLeafProgress(1,false),0,1e-12);
	CHECK_NEAR(TurningLeafProgress(0,true),0,1e-12);
	CHECK(TurningLeafProgress(.75,false)<TurningLeafProgress(.25,false));
	CHECK(TurningLeafProgress(.75,true)>TurningLeafProgress(.25,true));
	CHECK(!TurningLeafVisible(TurningLeafProgress(1,true)) && TurningLeafVisible(TurningLeafProgress(.5,true)));
	CHECK_NEAR(AttachmentScore(.7,.7*.7),.7,1e-12);
	CHECK(std::isfinite(AttachmentScore(.7,.7*.7+.08*.08)));
	CHECK(!std::isfinite(AttachmentScore(.7,.7*.7+.09*.09)));
	CHECK(!std::isfinite(AttachmentScore(-.7,.7*.7)));
	CHECK( !fdf.ToggleTether( 0 ) );
	CHECK( fdf.Place( 0,{1,-.2,-.017,0} ) && fdf.ToggleTether( 0 ) && fdf.books[0].tether );
	CHECK( fdf.Place( 0,{1,.15,-.017,0} ) && fdf.books[0].tether );
	CHECK( fdf.Return( 0,true ) && !fdf.books[0].tether );
	CHECK( PlacementRotation(Modifiers(false,true,false))==1 );
	CHECK( PlacementRotation(Modifiers(true,true,false))==-1 );
	CHECK( PlacementRotation(Modifiers(true,false,true))==0 );
	CHECK( PlacementRotation(Modifiers(true,true,true))==0 );
	CHECK( Modifiers(true,false,true)==5 && Modifiers(true,true,false)==3 );
	State overhang; overhang.surfaces.push_back({Format::Large,.24,.31,{},.66,.89});
	overhang.books.push_back({"large",Format::Large,20}); overhang.books.push_back({"small",Format::Small,20}); overhang.clips.resize(2);
	const Pose large=ClampToSurface({0,0,0,0},overhang.surfaces[0],Format::Large,true);
	CHECK(overhang.Place(0,large)); CHECK(overhang.ToggleTether(0)); CHECK(overhang.Read(0,0));
	CHECK(!overhang.Place(0,large) && !overhang.ToggleTether(0));
	CHECK(overhang.books[0].tether && overhang.books[0].reading==0 && overhang.clips[overhang.books[0].clip].book==0);
	CHECK(overhang.EndRead(0) && overhang.books[0].tether && overhang.books[0].reading==-1);
	const int kept=overhang.books[0].clip; const Pose grip=Grip(large,Format::Large);
	CHECK(overhang.Return(0,true)); const Pose snap=SnapBook(overhang.clips[kept],Format::Small);
	CHECK(overhang.Place(1,snap,kept) && overhang.books[1].clip==kept);
	CHECK_NEAR(Grip(overhang.clips[kept].pose,overhang.clips[kept].format).x,grip.x,1e-12);
	CHECK_NEAR(Grip(overhang.clips[kept].pose,overhang.clips[kept].format).y,grip.y,1e-12);
	CHECK_NEAR(overhang.books[1].pose.angle,large.angle,1e-12);
	CHECK(overhang.Read(1,2) && overhang.ReadingBook(2)==1 && !overhang.Read(1,1));
	CHECK(overhang.EndRead(1) && overhang.ReadingBook(2)==-1 && overhang.Return(1));
	// An existing empty clip determines the candidate even if the ray first hits an adjacent surface.
	for(double angle : {0.0,PI/6,-PI/3,PI/2})
	{
		const Pose smallPose=AtGrip({0,.03,.035,angle},Format::Small);
		CHECK(overhang.Place(1,smallPose));
		const int reuse=overhang.books[1].clip;
		const Pose fixedGrip=Grip(smallPose,Format::Small);
		const double depth=overhang.clips[reuse].depth;
		CHECK(overhang.Return(1,true));
		CHECK(overhang.CanPlace(0,{},reuse));
		CHECK(overhang.Place(0,{},reuse));
		CHECK(overhang.books[0].clip==reuse && overhang.clips[reuse].depth==depth);
		const Pose newGrip=Grip(overhang.books[0].pose,Format::Large);
		CHECK_NEAR(newGrip.x,fixedGrip.x,1e-12);
		CHECK_NEAR(newGrip.y,fixedGrip.y,1e-12);
		CHECK_NEAR(newGrip.angle,fixedGrip.angle,1e-12);
		CHECK(overhang.Return(0,true) && overhang.Place(1,{},reuse) && overhang.Return(1));
	}
	// A larger replacement must still respect the clearance of the complete book.
	overhang.surfaces[0].blocked.push_back({0,-.17,0,.03,.01});
	CHECK(overhang.Place(1,{0,0,0,0}));
	const int limitedClip=overhang.books[1].clip;
	CHECK(overhang.Return(1,true));
	CHECK(!overhang.CanPlace(0,{},limitedClip) && !overhang.Place(0,{},limitedClip));
	CHECK(overhang.CanPlace(1,{},limitedClip) && overhang.Place(1,{},limitedClip));
	CHECK(overhang.Return(1));
	// Per-station settings retain full precision and accept legacy boundary values.
	const std::map<std::string,ReaderAdjustment> stationSettings={{"CDR",{.02,-.04,.02,20*RAD}},{"PLT",{-.04,.02,-.02,-10*RAD}}};
	std::stringstream readerSave;
	for(const auto& entry:stationSettings) { readerSave<<entry.first<<' ';entry.second.Save(readerSave);readerSave<<'\n'; }
	for(size_t i=0;i<stationSettings.size();i++)
	{
		std::string id; ReaderAdjustment restored;
		CHECK(static_cast<bool>(readerSave>>id) && restored.Parse(readerSave));
		CHECK(restored.Limit(20*RAD));
		const auto& expected=stationSettings.at(id);
		CHECK(restored.x==expected.x && restored.y==expected.y && restored.z==expected.z && restored.tilt==expected.tilt);
	}
	std::stringstream legacyReader("0.08 0 0 0.349065850399");
	ReaderAdjustment restored;
	CHECK(restored.Parse(legacyReader) && restored.Limit(20*RAD));
	CHECK_NEAR(restored.tilt,20*RAD,1e-14);
	CHECK(!LimitReaderValue(restored.x,.04));
	CHECK(BookmarkDepth(12,12,30,true)==.004);
	CHECK(BookmarkDepth(12,15,30,true)<.002 && BookmarkDepth(12,9,30,true)<0);
	CHECK(BookmarkDepth(12,12,30,false)<.002);
}

static void test_acc3_bfs_rules_and_clock( void )
{
	using namespace bfsclk;
	CHECK( IsBfsMajorMode( 0 ) && IsBfsMajorMode( 101 ) && IsBfsMajorMode( 106 ) && IsBfsMajorMode( 301 ) && IsBfsMajorMode( 305 ) && IsBfsMajorMode( 601 ) && IsBfsMajorMode( 603 ) );
	CHECK( !IsBfsMajorMode( 1 ) && !IsBfsMajorMode( 100 ) && !IsBfsMajorMode( 107 ) && !IsBfsMajorMode( 201 ) && !IsBfsMajorMode( 202 ) && !IsBfsMajorMode( 401 ) );

	CHECK( IsBfsGncPage( 0 ) && IsBfsGncPage( 2 ) && IsBfsGncPage( 6 ) && IsBfsGncPage( 18 ) && IsBfsGncPage( 19 ) && IsBfsGncPage( 51 ) && IsBfsGncPage( 55 ) && IsBfsGncPage( 99 ) );
	CHECK( !IsBfsGncPage( 20 ) && !IsBfsGncPage( 78 ) );// SM/pass specialist pages handled by IDP SM routing or base-page fallback, not GNC page filter

	double sec = -1.0;
	CHECK( ParseBfsTimeSeconds( "120/08:30:00", sec ) && sec == (120.0 * 86400.0 + 8.0 * 3600.0 + 30.0 * 60.0) );
	CHECK( ParseBfsTimeSeconds( "01:02:03.5", sec ) && sec > 3723.49 && sec < 3723.51 );
	CHECK( ParseBfsTimeSeconds( "3661", sec ) && sec == 3661.0 );
	CHECK( ParseBfsTimeSeconds( "12.25", sec ) && sec == 12.25 );
	CHECK( !ParseBfsTimeSeconds( "", sec ) && !ParseBfsTimeSeconds( "abc", sec ) && !ParseBfsTimeSeconds( "-5", sec ) );
	CHECK( !ParseBfsTimeSeconds( "12:99:00", sec ) && !ParseBfsTimeSeconds( "12:00:60", sec ) && !ParseBfsTimeSeconds( "120/25:00:00", sec ) );
	CHECK( !ParseBfsTimeSeconds( "12:30", sec ) && !ParseBfsTimeSeconds( "10 extra", sec ) && !ParseBfsTimeSeconds( ".5", sec ) );
	// DEU keyboard typeable forms: mandatory '+' sign from IDP OnExec, plain seconds and 6-digit HHMMSS; negative rejected
	CHECK( ParseBfsTimeSeconds( "+3600", sec ) && sec == 3600.0 );
	CHECK( ParseBfsTimeSeconds( "+1234.5", sec ) && sec == 1234.5 );
	CHECK( ParseBfsTimeSeconds( "083000", sec ) && sec == 30600.0 );
	CHECK( ParseBfsTimeSeconds( "+130000", sec ) && sec == 46800.0 );
	CHECK( !ParseBfsTimeSeconds( "+", sec ) && !ParseBfsTimeSeconds( "-5", sec ) && !ParseBfsTimeSeconds( "+126060", sec ) );
	CHECK( EffectiveBfsPage( 18 ) == 18 && EffectiveBfsPage( 99 ) == 99 && EffectiveBfsPage( BfsPageUndefined ) == BfsPageUndefined );
	CHECK( EffectiveBfsPage( 1 ) == BfsPageUndefined && EffectiveBfsPage( 20 ) == BfsPageUndefined && EffectiveBfsPage( 78 ) == BfsPageUndefined );

	unsigned short d = 9, h = 9, m = 9, s = 9;
	BfsClockFields( 120.0 * 86400.0 + 3661.0, d, h, m, s );
	CHECK( (d == 120) && (h == 1) && (m == 1) && (s == 1) );
	char buf[16];
	FormatBfsClock( 120.0 * 86400.0 + 3661.0, buf, sizeof( buf ) );
	CHECK( strcmp( buf, "120/01:01:01" ) == 0 );
	FormatBfsClock( -1.0, buf, sizeof( buf ) );
	CHECK( strcmp( buf, "000/00:00:00" ) == 0 );
}

static void test_acc3_mdu_auto_port_and_talkback_uv( void )
{
	using namespace displaypower;
	// INV PWR PanelR1 wiring: SetInput(..., TB_ON) -> flags = 5; usCover = 8 (TB_GRAY); SetInactiveSegment(TB_OFF) -> usInactiveFlag = 6 (TB_OFF).
	constexpr unsigned short TB_ON_V = 5, TB_OFF_V = 6, TB_GRAY_V = 8;
	unsigned short u = 0, l = 0;
	// line set = inverters powered (ON) -> upper segment ON, lower segment blank cover
	vc_talkback::TwoSegmentStates( true, TB_ON_V, TB_GRAY_V, TB_OFF_V, false, u, l );
	CHECK( u == TB_ON_V && l == TB_GRAY_V );
	// line clear = inverters unpowered (OFF) -> upper blank cover, lower segment OFF
	vc_talkback::TwoSegmentStates( false, TB_ON_V, TB_GRAY_V, TB_OFF_V, false, u, l );
	CHECK( u == TB_GRAY_V && l == TB_OFF_V );
	// legacy flagInLower=true mode stays intact (other callers)
	vc_talkback::TwoSegmentStates( true, TB_ON_V, TB_GRAY_V, TB_OFF_V, true, u, l );
	CHECK( u == TB_GRAY_V && l == TB_ON_V );
	vc_talkback::TwoSegmentStates( false, TB_ON_V, TB_GRAY_V, TB_OFF_V, true, u, l );
	CHECK( u == TB_GRAY_V && l == TB_OFF_V );

	// Auto-port data selection: AUTO switches only to a powered other port and never flaps when both dead; MAN holds hand choice.
	CHECK( MduAutoPortUseSecondary( false, false, false, true ) == true );// prim off, sec on -> secondary
	CHECK( MduAutoPortUseSecondary( false, true, true, false ) == false );// sec off, prim on -> back to primary
	CHECK( MduAutoPortUseSecondary( false, false, true, true ) == false );// prim healthy -> stays primary
	CHECK( MduAutoPortUseSecondary( false, true, true, true ) == true );// sec healthy -> stays secondary (no ping-pong)
	CHECK( MduAutoPortUseSecondary( false, false, false, false ) == false );// both dead -> holds
	CHECK( MduAutoPortUseSecondary( false, true, false, false ) == true );// both dead -> holds
	CHECK( MduAutoPortUseSecondary( true, true, false, true ) == true );// MAN sec despite sec unpowered
	CHECK( MduAutoPortUseSecondary( true, false, false, true ) == false );// MAN prim despite prim unpowered
}

static void test_eps_flickering_voltage_drops_the_supply( void )
{
	using namespace epsmodel;
	// a voltage that is under the minimum at every other step (a loop of the simulation: the load pulls the bus down, the bus is good without the load) must not keep the supply
	// for ever: the time under the minimum is paid back slower than it is counted (the capacitors charge slower than they discharge)
	SupplyState st;
	bool lost = false;
	double tLost = 0.0;
	for (int k = 0; (k < 1000) && !lost; k++)
	{
		SupplyStep( st, (k % 2 == 0) ? (BUS_MIN_V - 5.0) : (BUS_MIN_V + 8.0), 0.01 );
		lost = st.lost;
		tLost = (k + 1) * 0.01;
	}
	CHECK( lost );
	CHECK( tLost < 1.0 );
	// a short dip that is not repeated is still ridden through
	SupplyState once;
	SupplyStep( once, BUS_MIN_V - 5.0, LOAD_HOLD * 0.5 );
	for (int k = 0; k < 100; k++) SupplyStep( once, BUS_MIN_V + 8.0, 0.01 );
	CHECK( !once.lost );
	CHECK_NEAR( once.underTime, 0.0, 1e-9 );
}

// a load that makes the bus sag every other step (the loop of the simulation that flashed the C/W every 0.01 s): the electronics that see the voltage under the minimum at every other step
// drop out after a short time and stay out until the voltage is good and they are asked back, they do not ride through it for ever
static void test_eps_bus_that_sags_at_every_other_step_drops_the_load( void )
{
	using namespace epsmodel;
	Eps e;
	const int victim = e.AddLoad( N_MNA, 300.0, 0.0, 28.0 );// electronics that need 28 V: the bus with the heavy load is at about 26 V
	const int heavy = e.AddLoad( N_MNA, 19000.0, 0.0, 5.0 );// the disturbance does not drop out itself
	e.br[BR_TIE_AB].closed = e.br[BR_TIE_BC].closed = e.br[BR_TIE_CA].closed = true;
	e.StartNominal();
	e.fc[1].on = e.fc[2].on = false;// one cell: it cannot carry the heavy load above the minimum voltage
	e.load[heavy].on = false;
	e.Settle( 10 );
	CHECK( !e.load[victim].dropped );
	double tDrop = -1.0;
	for (int k = 1; k <= 300; k++)
	{
		e.load[heavy].on = (k % 2 == 0);
		e.ResetLoad( heavy );// its protection device is not the subject
		e.Step( 0.01 );
		if ((tDrop < 0.0) && e.load[victim].dropped) tDrop = k * 0.01;
	}
	CHECK( tDrop > 0.0 );
	CHECK( tDrop < 1.0 );
}

static void test_hyd_circ_pump_and_accum_gpc( void )
{
	using namespace hydmodel;
	// manual ON is demand independent of voltage, rotation needs circPower, APU run disconnects
	{
		State s = InitialState();
		Input in = hyd_input( 0.0, 0.3, 1, true );
		in.circOn = true; in.circPower = false;
		CHECK( CircPumpDemand( s, in ) );// demand true while motor supply off
		CHECK( !CircPumpRuns( s, in ) );// pump does not rotate without electrical power
		StepPump( s, in, 1.0 );
		CHECK( !s.circ );
		in.circPower = true;
		for ( int i = 0; i < 6; i++ ) StepPump( s, in, 1.0 );
		CHECK( s.circ && (s.circP > 35.0) );// pressure builds toward ~64 psi when rotating
		const double pRun = s.circP;
		in.circOn = false;
		for ( int i = 0; i < 10; i++ ) StepPump( s, in, 1.0 );
		CHECK( !s.circ && (s.circP < pRun - 20.0) && (s.circP < 5.0) );// loop pressure decays toward 0 when stopped
		in.circOn = true; in.speed = 0.5;// APU running: pump disconnected even in manual ON per COM
		CHECK( !CircPumpDemand( s, in ) );
	}

	// GPC thermal program: cold start below 0 F, off above 20 F, one-at-a-time thermal priority, max run timer hold, SM GPC alive required
	{
		State s = InitialState();
		Input in = hyd_input( 0.0, 0.3, 1, true );
		in.circGpc = true; in.smGpcAlive = true; in.circAllowed = true; in.circMaxRun = CIRC_MAX_RUN;
		s.hyd = -1.0;// below 0 F
		CHECK( CircGpcDemand( s, in ) );
		in.circAllowed = false;// another thermal pump running
		CHECK( !CircGpcDemand( s, in ) );
		in.circAllowed = true;
		s.hyd = CIRC_GPC_OFF + 1.0;// warm (> 20 F): thermal cycle does not start
		CHECK( !CircGpcDemand( s, in ) );
		s.hyd = -1.0;
		StepPump( s, in, 1.0 );
		CHECK( s.circ );
		s.circTime = CIRC_MAX_RUN + 1.0;// simulate elapsed max run timer
		StepPump( s, in, 1.0 );
		CHECK( !s.circ && s.circHold );// stopped on longest-run timer and latched hold
		in.smGpcAlive = false;// SM GPC software lost: GPC auto program stops
		s.hyd = -1.0; s.circHold = false;
		CHECK( !CircGpcDemand( s, in ) );
	}

	// accumulator repressurization below 1960 psi: highest priority (overrides thermal one-at-a-time), charges accumulator, stops above 1960 psi or at 120 s timer
	{
		State s = InitialState();
		Input in = hyd_input( 0.0, 0.3, 1, true );
		in.circGpc = true; in.smGpcAlive = true; in.circAllowed = false;// thermal channel busy: accumulator repressurization must still run
		in.mainPress = 0.0; in.circFactor = 1.0;
		s.accP = CIRC_ACCUM_ON_PSI - 10.0;// below 1960 psi
		s.hyd = 50.0;// warm (thermal GPC would NOT want to run)
		const double a0 = s.accP;
		StepPump( s, in, 0.05 );
		CHECK( s.accMode && s.circ );// pump running for accumulator despite warm thermal state and busy thermal slot
		for ( int i = 0; i < 40; i++ ) StepPump( s, in, 0.1 );
		CHECK( s.accP > a0 );// accumulator pressure charged up
		for ( int i = 0; i < 200; i++ ) { if ( !s.accMode ) break; StepPump( s, in, 0.1 ); }
		CHECK( !s.accMode && (s.accP >= CIRC_ACCUM_ON_PSI) );// repressurization episode completed above 1960 psi

		// unsuccessful episode with unpowered pump hits 120 s timer and sets hold (no fast re-trigger loop)
		State s2 = InitialState();
		s2.accP = 1940.0;
		Input in2 = in;
		in2.circPower = false;
		for ( int i = 0; i < 1300; i++ ) StepPump( s2, in2, 0.1 );
		CHECK( !s2.accMode && s2.accHold && !CircGpcDemand( s2, in2 ) );
	}
}



static void test_dev6_bfs_mm_and_kneeboard_rules( void )
{
	// OPS 0 never tracks PASS and an explicit restart OPS 0 wins over PASS MM 301
	auto d = bfsclk::DecideBfsMm( 301, 0, true, -1, false, 301, true, 4, true );
	CHECK( d.targetMM == 0u && !d.tracking );
	d = bfsclk::DecideBfsMm( 0, static_cast<unsigned int>(-1), false, -1, false, 301, true, 4, true );
	CHECK( d.targetMM == 0u && !d.tracking );
	// manual OPS 301 PRO on BFS enters OPS 3 and tracks PASS 301 without manual hold
	d = bfsclk::DecideBfsMm( 0, 301, true, 301, false, 301, true, 4, true );
	CHECK( d.targetMM == 301u && d.tracking && d.manualMM == -1 );
	// manual OPS 000 PRO holds BFS in OPS 0 even when PASS is in 301; not released automatically
	d = bfsclk::DecideBfsMm( 301, 0, true, 0, false, 301, true, 4, true );
	CHECK( d.targetMM == 0u && !d.tracking && d.manualMM == 0 );
	d = bfsclk::DecideBfsMm( 0, static_cast<unsigned int>(-1), false, d.manualMM, false, 301, true, 4, true );
	CHECK( d.targetMM == 0u && !d.tracking && d.manualMM == 0 );
	// manual hold in a different OPS group waits standalone until PASS joins that OPS group
	d = bfsclk::DecideBfsMm( 301, 101, true, 101, false, 301, true, 4, true );
	CHECK( d.targetMM == 101u && !d.tracking && d.manualMM == 101 );
	// engaged BFS ignores PASS MM and never tracks; pending BFS MM still applies
	d = bfsclk::DecideBfsMm( 304, static_cast<unsigned int>(-1), false, -1, true, 101, true, 4, true );
	CHECK( d.targetMM == 304u && !d.tracking );
	d = bfsclk::DecideBfsMm( 304, 305, true, -1, true, 101, true, 4, true );
	CHECK( d.targetMM == 305u && !d.tracking );
	// fewer than two healthy strings -> standalone
	d = bfsclk::DecideBfsMm( 304, static_cast<unsigned int>(-1), false, -1, false, 304, true, 1, true );
	CHECK( d.targetMM == 304u && !d.tracking );

	// Kneeboard: Ctrl+Alt+1..8 never produces an adjustment command (nor toggles)
	for (unsigned k = OAPI_KEY_1; k <= OAPI_KEY_8; k++)
	{
		CHECK( fdfbook::MapAdjustKey( k, 5u, 0, false ) == fdfbook::AdjustKeyCmd::None );
		CHECK( fdfbook::MapAdjustKey( k, 5u, 0, true ) == fdfbook::AdjustKeyCmd::None );
	}
	CHECK( fdfbook::MapAdjustKey( OAPI_KEY_K, 3u, 0, false ) == fdfbook::AdjustKeyCmd::Toggle );// Ctrl+Shift+K
	CHECK( fdfbook::MapAdjustKey( OAPI_KEY_K, 3u, 0, true ) == fdfbook::AdjustKeyCmd::Toggle );// repeated press saves
	CHECK( fdfbook::MapAdjustKey( OAPI_KEY_K, 5u, 0, false ) == fdfbook::AdjustKeyCmd::None );// Ctrl+Alt+K not the combo
	CHECK( fdfbook::MapAdjustKey( OAPI_KEY_ESCAPE, 0u, 0, true ) == fdfbook::AdjustKeyCmd::Cancel );
	CHECK( fdfbook::MapAdjustKey( OAPI_KEY_LEFT, 0u, 0, true ) == fdfbook::AdjustKeyCmd::MoveLeft );

	// session preview, save and exact cancel; limits and per-station independence
	fdfbook::ReaderAdjustment savedCdr = {0.02, -0.03, 0.01, 0.1}, savedPlt = {-0.04, 0.0, 0.0, -0.05};
	fdfbook::ReaderAdjustSession sess;
	CHECK( sess.Begin( 0, 4, savedCdr ) );
	fdfbook::AdjustMove mv;
	CHECK( fdfbook::KeyCmdToMove( fdfbook::AdjustKeyCmd::MoveLeft, mv ) && mv == fdfbook::AdjustMove::ADJ_LEFT );
	for (int i = 0; i < 3; i++) CHECK( fdfbook::ApplyAdjustMove( sess.draft, fdfbook::AdjustMove::ADJ_LEFT ) );
	CHECK( fabs( sess.draft.x - (savedCdr.x - 0.06) ) < 1e-12 && savedCdr.x == 0.02 );// saved value untouched by preview
	fdfbook::ReaderAdjustment out = savedCdr;
	CHECK( sess.Finish( out, false ) && out.x == savedCdr.x && out.tilt == savedCdr.tilt && !sess.active );
	// tilt step and limits
	CHECK( sess.Begin( 0, 4, savedCdr ) );
	for (int i = 0; i < 30; i++) fdfbook::ApplyAdjustMove( sess.draft, fdfbook::AdjustMove::ADJ_TILT_UP );
	CHECK( sess.draft.tilt <= fdfbook::ADJUST_TILT_LIMIT_RAD + 1e-12 );
	for (int i = 0; i < 30; i++) fdfbook::ApplyAdjustMove( sess.draft, fdfbook::AdjustMove::ADJ_RIGHT );
	CHECK( sess.draft.x <= 0.08 + 1e-12 );
	sess.Finish( out, true );
	CHECK( fabs( out.x - 0.08 ) < 1e-12 && savedPlt.x == -0.04 );// other station untouched

	// auto-repeat of held user-assigned THC commands: immediate edge, delay, then periodic
	CHECK( sess.Begin( 0, 4, savedCdr ) );
	bool held[fdfbook::ADJUST_MOVE_COUNT] = {};
	held[0] = true;
	unsigned fire = sess.PollHeld( held, 0.016 );
	CHECK( fire == 1u );
	CHECK( sess.PollHeld( held, 0.05 ) == 0u );
	unsigned firedAfterDelay = 0;
	for (int i = 0; i < 10; i++) firedAfterDelay |= sess.PollHeld( held, 0.05 );
	CHECK( firedAfterDelay == 1u );
	bool noneHeld[fdfbook::ADJUST_MOVE_COUNT] = {};
	CHECK( sess.PollHeld( noneHeld, 0.05 ) == 0u );
	sess.Reset();
}

static void test_dev6_ascent_traj_plot_math( void )
{
	const ascentplot::Scale t1 = ascentplot::MakeScale( true, 100.0, 500.0, 50.0, 300.0 );
	CHECK( t1.vMin == 0.0 && t1.vMax == 5000.0 && t1.hMin == 0.0 && t1.hMax == 170000.0 );
	CHECK( fabs( t1.ToX( 0.0 ) - 100.0 ) < 1e-12 && fabs( t1.ToX( 5000.0 ) - 500.0 ) < 1e-12 );
	CHECK( fabs( t1.ToY( 0.0 ) - 300.0 ) < 1e-12 && fabs( t1.ToY( 170000.0 ) - 50.0 ) < 1e-12 );
	CHECK( t1.SymbolX( 6000.0 ) == 500.0 && t1.SymbolY( 180000.0 ) == 50.0 );

	const ascentplot::Scale t2 = ascentplot::MakeScale( false, 100.0, 500.0, 50.0, 300.0 );
	CHECK( t2.vMin == 5000.0 && t2.vMax == 26000.0 && t2.hMin == 140000.0 && t2.hMax == 525000.0 );
	CHECK( fabs( t2.ToX( 5000.0 ) - 100.0 ) < 1e-12 && fabs( t2.ToX( 26000.0 ) - 500.0 ) < 1e-12 );
	CHECK( fabs( t2.ToY( 140000.0 ) - 300.0 ) < 1e-12 && fabs( t2.ToY( 525000.0 ) - 50.0 ) < 1e-12 );
	CHECK( t2.SymbolX( 4000.0 ) == 100.0 && t2.SymbolY( 100000.0 ) == 300.0 );
	CHECK( t2.Contains( 25000.0, 400000.0 ) );
	CHECK( !t2.Contains( 26500.0, 400000.0 ) && !t2.Contains( 25000.0, 530000.0 ) );
	CHECK( !t2.Contains( std::numeric_limits<double>::quiet_NaN(), 400000.0 ) );

	// Liang-Barsky clipping: retain only the in-chart part, reject wholly external and non-finite segments.
	double ax = t1.ToX( -1000.0 ), ay = t1.ToY( 85000.0 ), bx = t1.ToX( 1000.0 ), by = t1.ToY( 85000.0 );
	CHECK( t1.ClipSegment( ax, ay, bx, by ) );
	CHECK( fabs( ax - 100.0 ) < 1e-12 && fabs( bx - t1.ToX( 1000.0 ) ) < 1e-12 );
	CHECK( fabs( ay - t1.ToY( 85000.0 ) ) < 1e-12 && fabs( by - ay ) < 1e-12 );
	ax = t1.ToX( 6000.0 ); ay = t1.ToY( 85000.0 ); bx = t1.ToX( 7000.0 ); by = ay;
	CHECK( !t1.ClipSegment( ax, ay, bx, by ) );
	ax = std::numeric_limits<double>::quiet_NaN(); ay = 100.0; bx = 200.0; by = 200.0;
	CHECK( !t1.ClipSegment( ax, ay, bx, by ) );

	// FSSR B.4.160/B.4.206 golden case: dV/dt=100 ft/s² and dHDOT/dt=10 ft/s².
	ascentplot::PredictorHistory hist;
	CHECK( !hist.IsInitialized() );
	CHECK( hist.Update( 102, 0.0, 1000.0, 20000.0, 100.0 ) );
	CHECK( hist.IsInitialized() );
	CHECK( !hist.HasPrediction() );// do not render duplicate circles during startup
	auto initial = hist.Predict( 20.0 );
	CHECK( initial.velocityFps == 1000.0 && initial.altFt == 20000.0 );
	CHECK( !hist.Update( 102, 0.5, 5000.0, 50000.0, 500.0 ) );// too early: no history shift
	for (int n = 1; n <= 3; n++)
	{
		const double t = 0.96 * n;
		CHECK( hist.Update( 102, t, 1000.0 + 100.0 * t, 20000.0 + 100.0 * t + 5.0 * t * t, 100.0 + 10.0 * t ) );
	}
	for (double seconds : {20.0, 30.0, 60.0})
	{
		const auto p = hist.Predict( seconds );
		CHECK( fabs( p.velocityFps - (1288.0 + 100.0 * seconds) ) < 1e-9 );
		CHECK( fabs( p.altFt - (20329.472 + 114.4 * seconds + 5.0 * seconds * seconds) ) < 1e-9 );
	}
	CHECK( hist.HasPrediction() );

	// Nonuniform accepted observations: a longer simulation frame must not multiply the inferred acceleration.
	ascentplot::PredictorHistory variable;
	for (double t : {0.0, 1.0, 2.4, 5.0})
		CHECK( variable.Update( 103, t, 1000.0 + 100.0 * t, 20000.0 + 125.0 * t, 125.0 ) );
	CHECK( variable.HasPrediction() );
	const auto var60 = variable.Predict( 60.0 );
	CHECK( fabs( var60.velocityFps - 7500.0 ) < 1e-9 );
	CHECK( fabs( var60.altFt - 28125.0 ) < 1e-9 );

	// A single bad middle sample is rejected by the median of the three deltas.
	ascentplot::PredictorHistory spike;
	spike.Update( 103, 0.0, 1000.0, 10000.0, 100.0 );
	spike.Update( 103, 0.96, 1096.0, 10096.0, 100.0 );
	spike.Update( 103, 1.92, 50000.0, 50000.0, 500.0 );
	spike.Update( 103, 2.88, 1192.0, 10192.0, 100.0 );
	const auto clean = spike.Predict( 20.0 );
	CHECK( fabs( clean.velocityFps - 3192.0 ) < 1e-12 && fabs( clean.altFt - 12192.0 ) < 1e-12 );

	// Gate changes, clock rollback and a long sampling gap reinitialize all four stack entries.
	CHECK( spike.Update( 102, 3.84, 2000.0, 20000.0, 200.0 ) );
	CHECK( !spike.HasPrediction() );
	const auto gated = spike.Predict( 60.0 );
	CHECK( gated.velocityFps == 2000.0 && gated.altFt == 20000.0 );
	CHECK( spike.Update( 102, 3.0, 3000.0, 30000.0, 300.0 ) );
	CHECK( !spike.HasPrediction() );
	const auto rolledBack = spike.Predict( 30.0 );
	CHECK( rolledBack.velocityFps == 3000.0 && rolledBack.altFt == 30000.0 );
	CHECK( spike.Update( 102, 10.0, 4000.0, 40000.0, 400.0 ) );
	CHECK( !spike.HasPrediction() );
	const auto gapReset = spike.Predict( 20.0 );
	CHECK( gapReset.velocityFps == 4000.0 && gapReset.altFt == 40000.0 );

	// Vr bar: CO cutoff marker and symbol coincide exactly when inertial velocity equals TgtSpd, and labels never overlap
	for (double tgtSpd = 20000.0; tgtSpd <= 32000.0; tgtSpd += 13.0)
	{
		const ascentplot::BarScale bs = ascentplot::MakeBarScale( tgtSpd, 100.0, 498.0 );
		CHECK( bs.ToX( 26000.0 ) > bs.ToX( 25000.0 ) );
		CHECK( bs.ToX( tgtSpd ) > 100.0 && bs.ToX( tgtSpd ) < 498.0 );
		const ascentplot::BarLabelColumns lc = ascentplot::MakeBarLabelColumns( bs, tgtSpd );
		CHECK( lc.c25 >= 1 && lc.c25 <= 47 && lc.c26 >= 1 && lc.c26 <= 47 && lc.cCO >= 1 && lc.cCO <= 47 );
		CHECK( std::abs( lc.cCO - lc.c25 ) >= 3 && std::abs( lc.cCO - lc.c26 ) >= 3 && std::abs( lc.c26 - lc.c25 ) >= 3 );
	}
	const ascentplot::BarLabelColumns lcNan = ascentplot::MakeBarLabelColumns( ascentplot::MakeBarScale( std::numeric_limits<double>::quiet_NaN(), 100.0, 498.0 ), std::numeric_limits<double>::quiet_NaN() );
	CHECK( lcNan.c25 >= 1 && lcNan.cCO >= 1 && std::abs( lcNan.cCO - lcNan.c25 ) >= 3 && std::abs( lcNan.cCO - lcNan.c26 ) >= 3 );
}

static void test_ssme_shutdown_prediction()
{
	using namespace mps::shutdown;
	CHECK_NEAR( Pressure( 0.0 ), 100.0, 1.0e-12 );
	CHECK_NEAR( Pressure( 0.5 ), 39.0, 1.0e-12 );
	CHECK_NEAR( Pressure( 1.8 ), 7.99, 1.0e-12 );
	CHECK_NEAR( Pressure( 6.1 ), 0.0, 1.0e-12 );
	const double rated = 3.0 * SSME_BLOCK_II_FPL_THRUST * 100.0 / SSME_MAX_POWER_LEVEL;
	for (double pressure : {67.0, 91.0, 104.0})
	{
		for (double step : {0.01, 0.025, 0.05, 0.1, 0.2})
		{
			// Independently sum every actual post-step pressure hold, including pre-cutoff command queue.
			double impulse = rated * pressure * 0.01 * CommandIntervals * step;
			double duration = CommandIntervals * step;
			for (double t = InitialTime( pressure ); t <= 6.0; t += step)
			{
				impulse += rated * 0.01 * Pressure( t ) * step;
				duration += step;
			}
			const Tailoff predicted = Predict( rated, pressure, step );
			CHECK_NEAR( predicted.impulseNs, impulse, rated * 0.001 );
			CHECK_NEAR( predicted.durationSeconds, duration, step + 1.0e-8 );
			CHECK( DeltaV( 145000.0, SSME_ISP0, predicted, -0.24 ) > 0.0 );
			CHECK( DeltaV( 150000.0, SSME_ISP0, predicted, -0.24 ) < DeltaV( 145000.0, SSME_ISP0, predicted, -0.24 ) );
		}
	}
}

static const TestCase TESTS[] = {
		{"plid_xo_is_checked", test_plid_xo_is_checked},
		{"pdrs_scenario_lines", test_pdrs_scenario_lines},
		{"pdrs_logic", test_pdrs_logic},
		{"frames", test_frames},
		{"euler", test_euler},
		{"axis_angle", test_axis_angle},
		{"por_error", test_por_error},
		{"rotate_about_por", test_rotate_about_por},
		{"fly_axes", test_fly_axes},
		{"pointing", test_pointing},
		{"celestial", test_celestial},
		{"controller_axes", test_controller_axes},
		{"controller_pov", test_controller_pov},
        {"checklist_dps_command", test_checklist_dps_command},
        {"controller_analog_rhc", test_controller_analog_rhc},
		{"controller_config", test_controller_config},
		{"load_scale", test_load_scale},
		{"safing_and_brakes", test_safing_and_brakes},
		{"apu_model", test_apu_model},
		{"rms_reaction", test_rms_reaction},
		{"rms_kin", test_rms_kin},
		{"hyd_model", test_hyd_model},
		{"hyd_circ_pump_and_accum_gpc", test_hyd_circ_pump_and_accum_gpc},
		{"settings", []() { test_settings( g_root ); }},
		{"free_move", test_free_move},
		{"lighting", test_lighting},
		{"panel_lighting_table", test_panel_lighting_table},
		{"eps_noise", test_eps_noise},
		{"eps_solver_stress", test_eps_solver_stress},
		{"mass_props", test_mass_props},
		{"controller_parsers", test_controller_parsers},
		{"controller_assign", test_controller_assign},
		{"controller_device_cache", test_controller_device_cache},
		{"hyd_environment", test_hyd_environment},
		{"arm_links", test_arm_links},
		{"emergency_lighting", test_emergency_lighting},
		{"hyd_quantity", test_hyd_quantity},
		{"rcs_valves", test_rcs_valves},
		{"rcs_reduction", test_rcs_reduction},
		{"flight_log", test_flight_log},
		{"adi", test_adi},
		{"dispersion", test_dispersion},
		{"hyd_actuators", test_hyd_actuators},
		{"hyd_tolerances", test_hyd_tolerances},
		{"rcs_jets", test_rcs_jets},
		{"eps_fuel_cell", test_eps_fuel_cell},
		{"eps_network", test_eps_network},
		{"eps_protection", test_eps_protection},
		{"eps_inverters", test_eps_inverters},
		{"eps_ac_cable_loss", test_eps_ac_cable_loss},
		{"eps_control_buses_and_reset", test_eps_control_buses_and_reset},
		{"eps_payload_interfaces", test_eps_payload_interfaces},
		{"eps_gse_and_stage_buses", test_eps_gse_and_stage_buses},
		{"eps_long_steps", test_eps_long_steps},
		{"eps_overload_settles", test_eps_overload_settles},
		{"eps_stack_heats_without_the_coolant_pump", test_eps_stack_heats_without_the_coolant_pump},
		{"eps_cold_start_loads_the_cell_and_heats_the_stack", test_eps_cold_start_loads_the_cell_and_heats_the_stack},
		{"eps_faults", test_eps_faults},
		{"eps_tolerances", test_eps_tolerances},
		{"rms_motors", test_rms_motors},
		{"eps_items", test_eps_items},
		{"rms_jettison", test_rms_jettison},
		{"relnav", test_relnav},
		{"rms_faults", test_rms_faults},
		{"rms_load_limit", test_rms_load_limit},
		{"rms_dynamics", test_rms_dynamics},
		{"eps_feeders", test_eps_feeders},
		{"eps_stack", test_eps_stack},
		{"eps_heat", test_eps_heat},
		{"eps_supply", test_eps_supply},
		{"eps_reactants", test_eps_reactants},
		{"rcs_closed_loop", test_rcs_closed_loop},
		{"rcs_arm_and_dry", test_rcs_arm_and_dry},
		{"rcs_csdl_tables", test_rcs_csdl_tables},
		{"rcs_ignored_commands", test_rcs_ignored_commands},
		{"rcs_entry_jets", test_rcs_entry_jets},
		{"rcs_vernier_joint_prediction", test_rcs_vernier_joint_prediction},
		{"controller_examples", []() { test_controller_examples( g_root ); }},
		{"keyboard_core", test_keyboard_core},
		{"mdu_core", test_mdu_core},
		{"eps_flickering_voltage_drops_the_supply", test_eps_flickering_voltage_drops_the_supply},
		{"acc3_mdu_auto_port_and_talkback_uv", test_acc3_mdu_auto_port_and_talkback_uv},
		{"acc3_bfs_rules_and_clock", test_acc3_bfs_rules_and_clock},
		{"fdf_book_map_and_click_quads", test_fdf_book_map_and_click_quads},
		{"dev6_bfs_mm_and_kneeboard_rules", test_dev6_bfs_mm_and_kneeboard_rules},
		{"dev6_ascent_traj_plot_math", test_dev6_ascent_traj_plot_math},
		{"ssme_shutdown_prediction", test_ssme_shutdown_prediction},
		{"eps_bus_that_sags_at_every_other_step_drops_the_load", test_eps_bus_that_sags_at_every_other_step_drops_the_load},
};

int main( int argc, char** argv )
{
	return RunTests( argc, argv, TESTS, sizeof( TESTS ) / sizeof( TESTS[0] ) );
}
