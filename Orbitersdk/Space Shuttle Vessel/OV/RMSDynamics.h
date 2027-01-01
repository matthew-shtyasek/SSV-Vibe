/****************************************************************************
  This file is part of Space Shuttle Vessel

  Inertia of the joints of the RMS: the rate of a joint follows the commanded rate only as fast as the torque of its motor allows (no Orbiter calls,
  so it can be tested alone)

  A joint turns the inertia that lies beyond it (RMSMotors.h: the links, the end effector and the payload), so the largest angular acceleration is the
  largest torque of the motor over that inertia. The brakes of the joints (BRAKES switch ON, no power, auto brakes) stop a joint that still turns with
  their own torque, so the arm does not stop at once: the stopping distance of the rate grows with the payload. [E] = estimates of the project: the largest
  torque of the motors (a multiple of the friction torque that gives the baseline power of JSC-12561, see RMSMotors.h) and of the brakes (a multiple of it).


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
#ifndef _RMSDYNAMICS_H_
#define _RMSDYNAMICS_H_


#include "RMSMotors.h"
#include <cmath>


namespace rmsdyn
{
	inline constexpr double TORQUE_FACTOR = 4.0;// [E] largest torque of a motor over its friction torque
	inline constexpr double BRAKE_FACTOR = 2.0;// [E] torque of the brake over the largest torque of the motor
	inline constexpr double MIN_INERTIA = 1.0;// [kg m^2]
	inline constexpr double STOPPED_RATE = 1.0e-6;// [deg/s]

	/** Largest torque of the motor of a joint [N m]. */
	inline double MaxTorque( int joint )
	{
		return TORQUE_FACTOR * rmsmotor::FrictionTorque( joint );
	}

	// loads that the arm transmits to a payload (PDRS Overview Workbook, Appendix B, "The arm, when fully extended and attached to a payload, will transmit a load
	// not exceeding the following"): a combined shear force of 12 lb and a bending moment of 160 ft-lb at the EE, and a torque of 230 ft-lb about the axis of the EE.
	// They limit what the joints can do to the payload (the acceleration of a payload of 9.7 t is then about 0.005 m/s^2, not ten times more).
	inline constexpr double LOAD_SHEAR = 12.0 * 4.4482216;// [N]
	inline constexpr double LOAD_BENDING = 160.0 * 1.3558179;// [N m]
	inline constexpr double LOAD_TORQUE = 230.0 * 1.3558179;// [N m]

	/**
	 * Largest torque of a joint [N m] with the loads at the EE: the shear force at the lever of the joint (distance of the axis of the joint to the EE) plus the
	 * moment (the torque about the EE axis for the wrist roll, the larger of both for the other joints).
	 */
	inline double LoadTorqueLimit( double lever )
	{
		return (LOAD_SHEAR * lever) + ((LOAD_TORQUE > LOAD_BENDING) ? LOAD_TORQUE : LOAD_BENDING);
	}

	/**
	 * Largest angular acceleration of a joint [deg/s^2] for the inertia [kg m^2] beyond it: with the motor, or with the brake.
	 * @param lever distance of the axis of the joint to the EE [m] (the limit of the loads at the EE, for the motor: the brake is not the servo), negative: no limit of the loads
	 */
	inline double AccelLimit( int joint, double inertia, bool brakes, double lever = -1.0 )
	{
		double torque = MaxTorque( joint );
		if ((lever >= 0.0) && !brakes)
		{
			const double load = LoadTorqueLimit( lever );
			if (load < torque) torque = load;
		}
		torque *= (brakes ? BRAKE_FACTOR : 1.0);
		return (torque / ((inertia > MIN_INERTIA) ? inertia : MIN_INERTIA)) * DEG;
	}

	/** One step of the rate of a joint [deg/s] to the commanded rate with the acceleration limit [deg/s^2]. */
	inline double Step( double rate, double cmd, double dt, double accelLimit )
	{
		const double d = cmd - rate;
		const double dmax = accelLimit * dt;
		if (d > dmax) return rate + dmax;
		if (d < -dmax) return rate - dmax;
		return cmd;
	}

	// failures of a joint (PDRS Malfunction Workbook, section 3.2 and 4): the consistency check of the GPC compares the rate of the tachometer with the rate
	// that the healthy servo would have (the tachometer rate envelope check), the BITE of the tachometer electronics sets the auto brakes at once
	enum JointFault {JF_NONE = 0, JF_RUNAWAY, JF_TACH, JF_DEAD};
	inline constexpr double ENVELOPE_RATE = 0.25;// [deg/s] [E] the rate may exceed the expected one by this much
	inline constexpr double ENVELOPE_TIME = 0.4;// [s] [E] for this long
	inline constexpr double RUNAWAY_SHARE = 0.4, TACH_SHARE = 0.3;// [E] kinds of the random failures (the rest: dead motor)

	/** Check of the rate envelope: true when the actual rate has been above the expected one by more than the envelope for the time of the check. */
	inline bool EnvelopeTrip( double actual, double expected, double dt, double& acc )
	{
		if (fabs( actual ) > (fabs( expected ) + ENVELOPE_RATE)) acc += dt;
		else
		{
			acc -= dt;
			if (acc < 0.0) acc = 0.0;
		}
		return acc >= ENVELOPE_TIME;
	}

	/** Rate of a runaway joint [deg/s]: the coarse rate of the joint in the direction of the failure. */
	inline double RunawayRate( int joint, int dir )
	{
		return rmsmotor::COARSE_RATE[joint] * ((dir < 0) ? -1.0 : 1.0);
	}

	/**
	 * Jettison of the arm (panel A14, PDRS Overview Workbook 3): four separation points, the shoulder (0) and the retention supports FWD, MID, AFT (1 to 3).
	 * The wire bundle of a point has to be cut by its guillotine first (the arm switch in GUILLOTINE and the switch of the point in GUILLOTINE); then the arm
	 * switch in JETT and the switch of the point in JETT separate it. The arm is free when the shoulder is separated and, if it lies on its supports, these too.
	 */
	struct Jettison
	{
		bool cut[4];
		bool separated[4];
	};

	inline void JettisonReset( Jettison& j )
	{
		for (int i = 0; i < 4; i++) j.cut[i] = j.separated[i] = false;
	}

	/** One step of the logic; returns true when the arm is free. */
	inline bool JettisonStep( Jettison& j, bool armGuil, bool armJett, const bool guil[4], const bool jett[4], const bool retained[3] )
	{
		for (int i = 0; i < 4; i++)
		{
			if (armGuil && guil[i]) j.cut[i] = true;
			if (armJett && jett[i] && j.cut[i]) j.separated[i] = true;
		}
		for (int i = 0; i < 3; i++) if (retained[i] && !j.separated[i + 1]) return false;
		return j.separated[0];
	}

	inline bool JettisonStep( Jettison& j, bool armGuil, bool armJett, const bool guil[4], const bool jett[4], bool stowedLatched )
	{
		const bool retained[3] = {stowedLatched, stowedLatched, stowedLatched};
		return JettisonStep( j, armGuil, armJett, guil, jett, retained );
	}

	/** Distance that a joint covers while it stops from a rate [deg/s] with the acceleration limit [deg/s^2]. */
	inline double StoppingDistance( double rate, double accelLimit )
	{
		return (rate * rate) / (2.0 * accelLimit);
	}
}


#endif// _RMSDYNAMICS_H_
