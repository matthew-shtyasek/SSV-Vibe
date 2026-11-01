/****************************************************************************
  This file is part of Space Shuttle Vessel

  Electrical power of the joint motors of the RMS from the work that each joint does (no Orbiter calls, so it can be tested alone)

  Each joint of the arm turns the inertia that lies beyond it (the links that follow, the end effector and the payload that the arm holds) about its axis.
  The torque of the joint is the inertia times the angular acceleration plus the friction of the joint (the gearbox); the mechanical power is the torque
  times the angular rate; the motor draws it divided by its efficiency. A motor that brakes or holds still draws the work that the torque does against
  the rate, so it draws nothing when the joint does not move and the friction part grows with the rate.

  Anchor: the baseline JSC-12561 (item 51010100) gives 634 W for the motors of the arm when they are on. It is taken as the power of the six joints
  that all turn at the coarse rate of the unloaded arm (the friction torque of each joint is chosen to give it). [E] = estimates of the project: the
  efficiency of the motors and gears, the shares of the six joints, the inertia of the payload about its own center (isotropic), the filters of the rates.


  Space Shuttle Vessel is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.

  Space Shuttle Vessel is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with Space Shuttle Vessel; if not, write to the Free Software
  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA

  See https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html or
  file SSV-LICENSE.txt for more details.

  **************************************************************************/
#ifndef _RMSMOTORS_H_
#define _RMSMOTORS_H_


#include <OrbiterAPI.h>
#include "RMSKin.h"
#include "MassProps.h"
#include <cmath>


namespace rmsmotor
{
	inline constexpr double BASELINE_W = 634.0;// [W] JSC-12561 item 51010100, the motors of the arm that are on
	inline constexpr double EFFICIENCY = 0.5;// [E] motor and gearbox (the joints have a very high reduction)
	inline constexpr double COARSE_RATE[6] = {1.27, 1.27, 1.78, 2.64, 2.64, 2.64};// [deg/s] coarse rates of the joints (software limits of the unloaded arm)
	inline constexpr double FRICTION_RATE_EPS = 0.0005;// [rad/s] the friction torque reaches its value above this rate
	inline constexpr double RATE_FILTER = 0.2;// [s] [E] the rates come in steps of the software (80 ms)
	inline constexpr double ACCEL_FILTER = 0.6;// [s] [E]
	inline constexpr double PAYLOAD_PMI_SHARE = 1.0;// [E] the payload turns about its own center as an isotropic body with its PMI of Orbiter (m^2) times the mass

	/** Friction torque of a joint [N m], so that the six joints at the coarse rate of the unloaded arm draw the baseline power. */
	inline double FrictionTorque( int joint )
	{
		const double w = COARSE_RATE[joint] * RAD;
		return (BASELINE_W / 6.0) * EFFICIENCY / w;
	}

	/** Moment of inertia of a thin rod of mass m from a to b about the axis (unit) through c [kg m^2]. */
	inline double RodInertiaAbout( double m, const VECTOR3& a, const VECTOR3& b, const VECTOR3& c, const VECTOR3& axis )
	{
		const VECTOR3 mid = (a + b) * 0.5;
		const VECTOR3 r = mid - c;
		const double ra = dotp( r, axis );
		const double d2 = dotp( r, r ) - (ra * ra);
		const VECTOR3 l = b - a;
		const double len2 = dotp( l, l );
		const double la = dotp( l, axis );
		return m * ((d2 > 0.0 ? d2 : 0.0) + ((len2 - (la * la)) / 12.0));
	}

	inline double PointInertiaAbout( double m, const VECTOR3& p, const VECTOR3& c, const VECTOR3& axis )
	{
		const VECTOR3 r = p - c;
		const double ra = dotp( r, axis );
		const double d2 = dotp( r, r ) - (ra * ra);
		return m * (d2 > 0.0 ? d2 : 0.0);
	}

	/**
	 * Moments of inertia of the six joints about their axes: everything that lies beyond the joint.
	 * @param pose forward kinematics of the arm (positions and axes of the joints)
	 * @param payloadMass mass of the payload that the arm holds [kg] (zero if none)
	 * @param payloadPos position of the center of the payload (frame of the mesh)
	 * @param payloadPMI mean PMI of the payload (Orbiter's convention, divided by the mass) [m^2]
	 */
	inline void JointInertia( const rmskin::Pose& pose, double payloadMass, const VECTOR3& payloadPos, double payloadPMI, double inertia[6] )
	{
		const double m0 = massprops::ARM_MASS * massprops::SHARE_SHOULDER;// at the shoulder pitch
		const double m1 = massprops::ARM_MASS * massprops::SHARE_UPPER_BOOM;
		const double m2 = massprops::ARM_MASS * massprops::SHARE_ELBOW;
		const double m3 = massprops::ARM_MASS * massprops::SHARE_LOWER_BOOM;
		const double m4 = massprops::ARM_MASS * massprops::SHARE_WRIST;
		const VECTOR3 sp = pose.posSP, ep = pose.posEP, wp = pose.posWP, ee = pose.posEE;
		for (int j = 0; j < 6; j++)
		{
			const VECTOR3& c = pose.jPos[j];
			const VECTOR3& a = pose.jAxis[j];
			double i_j = 0.0;
			// the pieces beyond the joint: yaw of the shoulder = all, pitch of the shoulder = upper boom, elbow, ...
			if (j == rmskin::SHOULDER_YAW) i_j += PointInertiaAbout( m0, sp, c, a );
			if (j <= rmskin::SHOULDER_PITCH) i_j += RodInertiaAbout( m1, sp, ep, c, a );
			if (j <= rmskin::ELBOW_PITCH)
			{
				i_j += PointInertiaAbout( m2, ep, c, a );
				i_j += RodInertiaAbout( m3, ep, wp, c, a );
			}
			i_j += RodInertiaAbout( m4, wp, ee, c, a );// the wrist piece is beyond every joint up to the wrist roll
			if (payloadMass > 0.0)
			{
				i_j += PointInertiaAbout( payloadMass, payloadPos, c, a );
				i_j += payloadMass * payloadPMI * PAYLOAD_PMI_SHARE;
			}
			inertia[j] = i_j;
		}
	}

	/** Electrical power of the motors [W]: per joint, from the inertia, the rate [rad/s] and the acceleration [rad/s^2]; the sum is the return value. */
	inline double Power( const double inertia[6], const double rate[6], const double accel[6], double jointW[6] )
	{
		double total = 0.0;
		for (int j = 0; j < 6; j++)
		{
			const double w = rate[j];
			const double fric = FrictionTorque( j ) * std::tanh( w / FRICTION_RATE_EPS );// friction opposes the rate: it is positive work for the motor
			const double tau = (inertia[j] * accel[j]) + fric;
			const double p = std::fabs( tau * w ) / EFFICIENCY;
			jointW[j] = p;
			total += p;
		}
		return total;
	}

	/** One step of the low pass filter. */
	inline double Filter( double value, double target, double dt, double tau )
	{
		if (dt <= 0.0) return value;
		const double k = 1.0 - std::exp( -dt / tau );
		return value + ((target - value) * k);
	}
}


#endif// _RMSMOTORS_H_
