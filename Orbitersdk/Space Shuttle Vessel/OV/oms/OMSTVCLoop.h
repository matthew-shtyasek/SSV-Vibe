/****************************************************************************
  This file is part of Space Shuttle Vessel

  Loop of the OMS gimbal with long steps of the simulation (no Orbiter calls, so it can be tested alone)

  The software of the vehicle runs at 25 Hz. With the time acceleration each step of the simulation is as long as the time acceleration times the real time of
  the frame, and the gimbal moves the vessel for the whole step: the loop (the rate loop with its integral, the bias of the gimbal, the delay of the command to the
  actuator of some steps and the dead band of the actuator) would swing and then diverge. Over the reference step the loop is slowed down in proportion to the step
  (the gains of the rate and of the attitude, and the square for the integral), and the dead band of the actuator is reduced in the same proportion (the real
  actuator moves continuously within the step; a dead band of the length of a real step would kick the vessel for the whole long step). The vessel is moved by
  the thrust of the gimbal as always (no rails). A step longer than the one that the loop holds is a case of the rails.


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
#ifndef _OMSTVCLOOP_H_
#define _OMSTVCLOOP_H_


namespace omstvc
{
	/** The step [s] up to which the loop has its gains whole (the loop is stable with them up to a step of about 1 s with the delay of the command in the stand). */
	inline constexpr double REF_STEP = 0.5;
	/** The steps from a change of the attitude to the first movement of the gimbal that the stability of the loop with a long step assumes (the stand measures it: test oms_command_delay_is_within_the_assumed_steps). */
	inline constexpr int MAX_COMMAND_DELAY_STEPS = 3;
	/** The longest step [s] with which the loop holds the attitude in the tests of the stand (command delayed by three steps); a longer step is held on the rails. */
	inline constexpr double MAX_STEP = 10.0;
	/** From this time acceleration the attitude of the burn is held on the rails (no honest physics: the steps are as long as 8 s at 60 frames per second). */
	inline constexpr double RAILS_ABOVE_ACCELERATION = 500.0;

	/** The rate [1/s] of the attitude error to the commanded rate of the vessel, and the gains of the rate error to the gimbal [deg per deg/s] and of its integral [deg per deg]. */
	inline constexpr double ATTITUDE_GAIN = 0.1;
	inline constexpr double RATE_GAIN_PITCH = 5.0, RATE_GAIN_YAW = 4.0, RATE_GAIN_ROLL = 5.0;
	inline constexpr double INTEGRAL_GAIN_PITCH = 0.5, INTEGRAL_GAIN_YAW = 0.75, INTEGRAL_GAIN_ROLL = 0.5;
	/** The limits of the correction of the gimbal [deg]. */
	inline constexpr double LIMIT_PITCH = 6.0, LIMIT_YAW = 7.0, LIMIT_ROLL = 6.0;

	/** The factor (1 up to the reference step) by which the step is longer than the reference one. */
	inline double StepScale( double step )
	{
		return (step > REF_STEP) ? (step / REF_STEP) : 1.0;
	}

	/** True if the attitude is held on the rails: from the time acceleration of the rails, or a step so long that the loop cannot hold the attitude. */
	inline bool OnRails( double acceleration, double step )
	{
		return (acceleration >= RAILS_ABOVE_ACCELERATION) || (step > MAX_STEP);
	}
}

#endif// _OMSTVCLOOP_H_
