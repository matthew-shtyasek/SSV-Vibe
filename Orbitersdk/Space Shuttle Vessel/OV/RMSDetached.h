// Orbiter vessel class for a separated RMS, preserving its articulated joint and camera pose, mass properties and scenario state.
#ifndef _RMS_DETACHED_H_
#define _RMS_DETACHED_H_

#include "RMSArmPose.h"
#include "MPM.h"
#include "ParameterValues.h"
#include "meshres_RMS_Port.h"
#include <memory>
#include <vector>
#include <MathSSV.h>

/** Fixed articulated configuration of the arm after a pyrotechnic separation. */
class RMSDetached : public VESSEL4
{
	private:
		rmsjettison::Pose pose;
		std::vector<std::unique_ptr<MGROUP_ROTATE>> transforms;
		ATTACHMENTHANDLE attachment = nullptr;
		UINT mesh = 0;

		ANIMATIONCOMPONENT_HANDLE Rotate( UINT* groups, UINT count, const VECTOR3& point, const VECTOR3& axis,
			float angle, double zero, double state, ANIMATIONCOMPONENT_HANDLE parent = nullptr )
		{
			UINT anim = CreateAnimation( zero );
			auto transform = std::make_unique<MGROUP_ROTATE>( mesh, groups, count, point, axis, angle );
			ANIMATIONCOMPONENT_HANDLE component = AddAnimationComponent( anim, 0.0, 1.0, transform.get(), parent );
			transforms.push_back( std::move( transform ) );
			// Store the state here and set it after descendants have been registered.
			animationStates.emplace_back( anim, state );
			return component;
		}
		std::vector<std::pair<UINT, double>> animationStates;

	public:
		RMSDetached( OBJHANDLE vessel, int flightmodel ) : VESSEL4( vessel, flightmodel )
		{
			if (rmsjettison::spawning) pose = *rmsjettison::spawning;
		}

		void clbkSetClassCaps( FILEHANDLE cfg ) override
		{
			SetSize( 16.0 );
			SetEmptyMass( massprops::ARM_MASS );
			SetPMI( pose.pmi );
			attachment = CreateAttachment( false, pose.attachmentPos, pose.attachmentDir, pose.attachmentRot, "SSV_GF" );
		}

		void clbkPostCreation() override
		{
			SetPMI( pose.pmi );
			const VECTOR3 offset = pose.center * -1.0;
			mesh = AddMesh( "SSV\\RMS_Port", &offset );
			SetMeshVisibilityMode( mesh, MESHVIS_EXTERNAL );
			SetAttachmentParams( attachment, pose.attachmentPos, pose.attachmentDir, pose.attachmentRot );

			// Use the same mesh-space pivots, axes, rest states and hierarchy as RMS::DefineAnimations.
			const VECTOR3 pitch = RotateVectorZ( _V( 1.0, 0.0, 0.0 ), RMS_ROLLOUT_ANGLE );
			const VECTOR3 yaw = RotateVectorZ( _V( 0.0, 1.0, 0.0 ), RMS_ROLLOUT_ANGLE );
			static UINT base[] = {GRP_BASE_RMS_Port};
			static UINT sy[] = {GRP_SHOULDER_YAW_RMS_Port, GRP_SHOULDER_CABLE_HARNESS_RMS_Port};
			static UINT sp[] = {GRP_UPPER_ARM_BOOM_RMS_Port, GRP_MPM_RETENTION_MECHANISM_UPPER_ARM_BOOM_RMS_Port};
			static UINT ep[] = {GRP_LOWER_ARM_BOOM_RMS_Port, GRP_MPM_RETENTION_MECHANISM_LOWER_ARM_BOOM_RMS_Port, GRP_ELBOW_CAMERA_PTU_BASE_GOLD_RMS_Port, GRP_ELBOW_CAMERA_PTU_BASE_SILVER_RMS_Port};
			static UINT pan[] = {GRP_ELBOW_CAMERA_PTU_GOLD_RMS_Port, GRP_ELBOW_CAMERA_PTU_SILVER_RMS_Port, GRP_ELBOW_CAMERA_CABLE_RMS_Port, GRP_ELBOW_CAMERA_CONNECTOR_RMS_Port};
			static UINT tilt[] = {GRP_ELBOW_CAMERA_MINUS506MINUS508_RMS_Port, GRP_ELBOW_CAMERA_CTVCITVC_RMS_Port, GRP_ELBOW_CAMERA_LED_CABLE_1_RMS_Port, GRP_ELBOW_CAMERA_LED_CABLE_2_RMS_Port, GRP_ELBOW_CAMERA_LED_ILLUMINATOR_BODY_RMS_Port, GRP_ELBOW_CAMERA_LED_ILLUMINATOR_FRONT_RMS_Port, GRP_ELBOW_CAMERA_LED_POWER_BOX_RMS_Port};
			static UINT wp[] = {GRP_WRIST_PITCH_RMS_Port};
			static UINT wy[] = {GRP_WRIST_YAW_RMS_Port};
			static UINT wr[] = {GRP_WRIST_ROLL_RMS_Port, GRP_CAMERA_LIGHT_BRACKET_RMS_Port, GRP_WRIST_CAMERA_MINUS506MINUS508_RMS_Port, GRP_WRIST_CAMERA_CTVCITVC_RMS_Port, GRP_WRIST_CAMERA_CABLE_RMS_Port, GRP_WRIST_CAMERA_CONNECTORS_RMS_Port, GRP_WRIST_CAMERA_LED_CABLE_1_RMS_Port, GRP_WRIST_CAMERA_LED_CABLE_2_RMS_Port, GRP_WRIST_CAMERA_LED_ILLUMINATOR_BODY_RMS_Port, GRP_WRIST_CAMERA_LED_ILLUMINATOR_FRONT_RMS_Port, GRP_WRIST_CAMERA_LED_POWER_BOX_RMS_Port, GRP_LIGHT_RMS_Port, GRP_LIGHT_HOUSING_RMS_Port, GRP_STANDARD_END_EFFECTOR_RMS_Port, GRP_MPM_RETENTION_MECHANISM_END_EFFECTOR_RMS_Port};

			auto parent = Rotate( base, 1, MPM_DEPLOY_REF_PORT, MPM_DEPLOY_AXIS_PORT, MPM_DEPLOY_ANGLE_PORT, 1.0, pose.rollout );
			struct JointRotation
			{
				UINT* groups;
				UINT count;
				VECTOR3 point, axis;
				double degrees;
			};
			const JointRotation joints[6] = {
				{sy, 2, RMS_SY_JOINT, yaw, -360.0}, {sp, 2, RMS_SP_JOINT, pitch, 147.0}, {ep, 4, RMS_EP_JOINT, pitch, 163.4},
				{wp, 1, RMS_WP_JOINT, pitch, 242.8}, {wy, 1, RMS_WY_JOINT, yaw, 242.6}, {wr, 15, RMS_EE_POS, _V( 0.0, 0.0, 1.0 ), 894.0}};
			for (int i = 0; i < 6; i++)
			{
				const auto& j = joints[i];
				parent = Rotate( j.groups, j.count, j.point, j.axis, static_cast<float>(j.degrees * RAD), rmsjettison::AnimationState( i, 0.0 ), rmsjettison::AnimationState( i, pose.angles[i] ), parent );
				if (i == 2)
				{
					const auto camera = Rotate( pan, 4, RMS_ELBOW_PTU_POS, RMS_ELBOW_PTU_PAN_AXIS, static_cast<float>((PLB_CAM_PAN_MAX - PLB_CAM_PAN_MIN) * RAD), 0.5, (pose.cameraPan - PLB_CAM_PAN_MIN) / (PLB_CAM_PAN_MAX - PLB_CAM_PAN_MIN), parent );
					Rotate( tilt, 7, RMS_ELBOW_PTU_POS, RMS_ELBOW_PTU_TILT_AXIS, static_cast<float>((PLB_CAM_TILT_MAX - PLB_CAM_TILT_MIN) * RAD), PLB_CAM_TILT_MIN / (PLB_CAM_TILT_MIN - PLB_CAM_TILT_MAX), (pose.cameraTilt - PLB_CAM_TILT_MIN) / (PLB_CAM_TILT_MAX - PLB_CAM_TILT_MIN), camera );
				}
			}
			for (const auto& anim : animationStates) SetAnimation( anim.first, anim.second );
			// If jettisoned while still cradled, the upper pedestal meshes travel with
			// the arm, while the lower MPMs stay on the orbiter (TD0385, fig. 5-3).
			const VECTOR3 pedestalOffsets[3] = {PEDESTAL_OFFSET_PORT_FORWARD, PEDESTAL_OFFSET_PORT_MID, PEDESTAL_OFFSET_PORT_AFT};
			for (int i = 0; i < 3; i++)
			{
				if (!pose.supports[i]) continue;
				const VECTOR3 pedestalOffset = offset + pedestalOffsets[i];
				const UINT pedestal = AddMesh( "SSV\\MPMUpperPedestal_Port", &pedestalOffset );
				SetMeshVisibilityMode( pedestal, MESHVIS_EXTERNAL );
				const UINT anim = CreateAnimation( 1.0 );
				auto transform = std::make_unique<MGROUP_ROTATE>( pedestal, nullptr, 0, MPM_DEPLOY_REF_PORT, MPM_DEPLOY_AXIS_PORT, MPM_DEPLOY_ANGLE_PORT );
				AddAnimationComponent( anim, 0.0, 1.0, transform.get() );
				transforms.push_back( std::move( transform ) );
				SetAnimation( anim, pose.rollout );
			}
		}

		void clbkVisualCreated( VISHANDLE vis, int refcount ) override
		{
			const DEVMESHHANDLE dev = GetDevMesh( vis, mesh );
			if (!dev) return;
			GROUPEDITSPEC hide = {};
			hide.flags = GRPEDIT_SETUSERFLAG;
			hide.UsrFlag = 0x00000003;
			const UINT elbowGold[] = {GRP_ELBOW_CAMERA_MINUS506MINUS508_RMS_Port, GRP_ELBOW_CAMERA_PTU_GOLD_RMS_Port, GRP_ELBOW_CAMERA_PTU_BASE_GOLD_RMS_Port};
			const UINT elbowSilver[] = {GRP_ELBOW_CAMERA_CTVCITVC_RMS_Port, GRP_ELBOW_CAMERA_PTU_SILVER_RMS_Port, GRP_ELBOW_CAMERA_PTU_BASE_SILVER_RMS_Port};
			const UINT elbowLED[] = {GRP_ELBOW_CAMERA_LED_CABLE_1_RMS_Port, GRP_ELBOW_CAMERA_LED_CABLE_2_RMS_Port, GRP_ELBOW_CAMERA_LED_ILLUMINATOR_BODY_RMS_Port, GRP_ELBOW_CAMERA_LED_ILLUMINATOR_FRONT_RMS_Port, GRP_ELBOW_CAMERA_LED_POWER_BOX_RMS_Port};
			const UINT wristLED[] = {GRP_WRIST_CAMERA_LED_CABLE_1_RMS_Port, GRP_WRIST_CAMERA_LED_CABLE_2_RMS_Port, GRP_WRIST_CAMERA_LED_ILLUMINATOR_BODY_RMS_Port, GRP_WRIST_CAMERA_LED_ILLUMINATOR_FRONT_RMS_Port, GRP_WRIST_CAMERA_LED_POWER_BOX_RMS_Port};
			for (UINT group : (pose.elbowCamera || pose.elbowLED) ? elbowGold : elbowSilver) oapiEditMeshGroup( dev, group, &hide );
			oapiEditMeshGroup( dev, (pose.wristCamera || pose.wristLED) ? GRP_WRIST_CAMERA_MINUS506MINUS508_RMS_Port : GRP_WRIST_CAMERA_CTVCITVC_RMS_Port, &hide );
			if (!pose.elbowLED) for (UINT group : elbowLED) oapiEditMeshGroup( dev, group, &hide );
			if (!pose.wristLED) for (UINT group : wristLED) oapiEditMeshGroup( dev, group, &hide );
		}

		void clbkSaveState( FILEHANDLE scn ) override
		{
			VESSEL4::clbkSaveState( scn );
			char line[256];
			sprintf_s( line, sizeof( line ), "%.12g %.12g %.12g %.12g %.12g %.12g", pose.angles[0], pose.angles[1], pose.angles[2], pose.angles[3], pose.angles[4], pose.angles[5] );
			oapiWriteScenario_string( scn, "RMS_ANGLES", line );
			oapiWriteScenario_float( scn, "RMS_ROLLOUT", pose.rollout );
			sprintf_s( line, sizeof( line ), "%d %d %d", pose.supports[0] ? 1 : 0, pose.supports[1] ? 1 : 0, pose.supports[2] ? 1 : 0 );
			oapiWriteScenario_string( scn, "RMS_SUPPORTS", line );
			sprintf_s( line, sizeof( line ), "%.12g %.12g %.12g %.12g %.12g %.12g", pose.center.x, pose.center.y, pose.center.z, pose.pmi.x, pose.pmi.y, pose.pmi.z );
			oapiWriteScenario_string( scn, "RMS_MASSPOSE", line );
			sprintf_s( line, sizeof( line ), "%.12g %.12g %.12g %.12g %.12g %.12g %.12g %.12g %.12g", pose.attachmentPos.x, pose.attachmentPos.y, pose.attachmentPos.z, pose.attachmentDir.x, pose.attachmentDir.y, pose.attachmentDir.z, pose.attachmentRot.x, pose.attachmentRot.y, pose.attachmentRot.z );
			oapiWriteScenario_string( scn, "RMS_EE", line );
			sprintf_s( line, sizeof( line ), "%.12g %.12g %d %d %d %d", pose.cameraPan, pose.cameraTilt, pose.elbowCamera, pose.wristCamera, pose.elbowLED ? 1 : 0, pose.wristLED ? 1 : 0 );
			oapiWriteScenario_string( scn, "RMS_CAMERAS", line );
		}

		void clbkLoadStateEx( FILEHANDLE scn, void* status ) override
		{
			char* line;
			while (oapiReadScenario_nextline( scn, line ))
			{
				if (!_strnicmp( line, "RMS_ANGLES ", 11 )) sscanf_s( line + 11, "%lf %lf %lf %lf %lf %lf", &pose.angles[0], &pose.angles[1], &pose.angles[2], &pose.angles[3], &pose.angles[4], &pose.angles[5] );
				else if (!_strnicmp( line, "RMS_ROLLOUT ", 12 )) sscanf_s( line + 12, "%lf", &pose.rollout );
				else if (!_strnicmp( line, "RMS_SUPPORTS ", 13 ))
				{
					int supports[3] = {};
					if (sscanf_s( line + 13, "%d %d %d", &supports[0], &supports[1], &supports[2] ) == 3)
						for (int i = 0; i < 3; i++) pose.supports[i] = supports[i] != 0;
				}
				else if (!_strnicmp( line, "RMS_MASSPOSE ", 13 )) sscanf_s( line + 13, "%lf %lf %lf %lf %lf %lf", &pose.center.x, &pose.center.y, &pose.center.z, &pose.pmi.x, &pose.pmi.y, &pose.pmi.z );
				else if (!_strnicmp( line, "RMS_EE ", 7 )) sscanf_s( line + 7, "%lf %lf %lf %lf %lf %lf %lf %lf %lf", &pose.attachmentPos.x, &pose.attachmentPos.y, &pose.attachmentPos.z, &pose.attachmentDir.x, &pose.attachmentDir.y, &pose.attachmentDir.z, &pose.attachmentRot.x, &pose.attachmentRot.y, &pose.attachmentRot.z );
				else if (!_strnicmp( line, "RMS_CAMERAS ", 12 ))
				{
					int elbowLED = 0, wristLED = 0;
					sscanf_s( line + 12, "%lf %lf %d %d %d %d", &pose.cameraPan, &pose.cameraTilt, &pose.elbowCamera, &pose.wristCamera, &elbowLED, &wristLED );
					pose.elbowLED = elbowLED != 0;
					pose.wristLED = wristLED != 0;
				}
				else ParseScenarioLineEx( line, status );
			}
		}
};

#endif
