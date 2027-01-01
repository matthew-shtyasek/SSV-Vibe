// Shared RMS mesh geometry and the fixed pose, mass properties and release state transferred to a detached arm vessel.
#ifndef _RMS_ARM_POSE_H_
#define _RMS_ARM_POSE_H_

#include <Orbitersdk.h>
#include "MassProps.h"

// Joint geometry in the RMS_Port mesh, with the MPMs deployed and joints at zero.
inline const VECTOR3 RMS_SY_JOINT = _V( -2.641549, 0.422581, 6.9797 );
inline const VECTOR3 RMS_SP_JOINT = _V( -2.7432, 0.709931, 6.9797 );
inline const VECTOR3 RMS_EP_JOINT = _V( -2.692375, 0.566243, 0.60303 );
inline const VECTOR3 RMS_WP_JOINT = _V( -2.7432, 0.709931, -6.4569 );
inline const VECTOR3 RMS_WY_JOINT = _V( -2.7432, 0.709931, -6.9141 );
inline const VECTOR3 RMS_EE_POS = _V( -2.7432, 0.709931, -8.3365 );
inline constexpr double RMS_ROLLOUT_ANGLE = 19.48;
inline constexpr double RMS_JOINT_LIMITS[2][6] = {{-180.0, -2.0, -161.0, -121.4, -121.3, -447.0}, {+180.0, +145.0, +2.4, +121.4, +121.3, +447.0}};
inline const VECTOR3 RMS_ELBOW_PTU_POS = _V( -2.554986, 1.311276, 0.032038 );
inline const VECTOR3 RMS_ELBOW_PTU_PAN_AXIS = _V( 0.422618, 0.906308, 0.0 );
inline const VECTOR3 RMS_ELBOW_PTU_TILT_AXIS = _V( 0.906308, -0.422618, 0.0 );

namespace rmsjettison
{
	struct Pose
	{
		double angles[6] = {};
		bool supports[3] = {};// released upper pedestals still held by the MRLs on the arm
		double rollout = 1.0;
		VECTOR3 center = _V( 0.0, 0.0, 0.0 );
		VECTOR3 pmi = _V( 19.3, 19.3, 0.05 );
		VECTOR3 attachmentPos = RMS_EE_POS;
		VECTOR3 attachmentDir = _V( 0.0, 0.0, -1.0 );
		VECTOR3 attachmentRot = _V( 0.0, 1.0, 0.0 );
		double cameraPan = 0.0, cameraTilt = -25.0;
		int elbowCamera = 0, wristCamera = 0;
		bool elbowLED = false, wristLED = false;
	};

	// oapiCreateVesselEx constructs the module and invokes its creation callbacks
	// synchronously. Pass the fixed configuration at construction time, before any visual exists.
	inline thread_local const Pose* spawning = nullptr;

	inline double AnimationState( int joint, double angle )
	{
		return (angle - RMS_JOINT_LIMITS[0][joint]) / (RMS_JOINT_LIMITS[1][joint] - RMS_JOINT_LIMITS[0][joint]);
	}

	// TD0385: no active separation impulse. The arm is released from a rigidly
	// rotating orbiter with the instantaneous velocity at its own center of mass.
	inline void SeparationState( VESSELSTATUS2& state, const VECTOR3& offset, const MATRIX3& rotation, const VECTOR3& omega )
	{
		state.rpos += mul( rotation, offset );
		// Orbiter's angular velocity uses its left-handed convention; the core's
		// DetachFromParent likewise evaluates crossp(attachment offset, angular velocity).
		state.rvel += mul( rotation, crossp( offset, omega ) );
		state.vrot = omega;
	}
}

#endif
