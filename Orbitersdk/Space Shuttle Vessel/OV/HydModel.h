/****************************************************************************
  This file is part of Space Shuttle Vessel

  Heating and cooling of the hydraulic fluid and of the APU lube oil, with the water spray boiler (WSB) that cools them, and what happens
  when they overheat (no Orbiter calls, so it can be tested alone)

  Data of the Crew Operations Manual (USA007587, 2.1 and 6.8):
  - the boiler keeps the lube oil near 250 F and the hydraulic fluid between 210 and 220 F; the water feed valve of the hydraulic fluid opens
    around the set point of 208 F, the bypass valve sends the fluid through the boiler at 210 F and around it at 190 F
  - the boiler has 142 lb of water, the spray bars give at most 10 lb/min to the hydraulic fluid and 5 lb/min to the lube oil, and the
    nitrogen tank pushes the water (it has to have pressure to spray)
  - excessive temperatures are more than 230 F in the hydraulic fluid (caution, HYD RSVR T) and more than 290 F in the lube oil (APU TEMP);
    the hydraulic seals degrade above the limits, and with no cooling of the lube oil an APU has only 2 to 3 minutes (4 to 5 in another
    table) after it reached the full operating temperature before the bearings seize
  - if the temperature goes up, the first action is to change the controller of the boiler (A or B)
  The heating rates and the heat capacities are not published: they are chosen so that the times of the manual agree (the lube oil of a
  running APU reaches 250 F in about 15 minutes, a lube oil without cooling at 250 F needs about 3 minutes to reach 290 F).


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
#ifndef _HYDMODEL_H_
#define _HYDMODEL_H_


#include <cmath>
#include "Dispersion.h"


namespace hydmodel
{
	// temperatures [F]
	inline constexpr double AMBIENT = 70.0;
	inline constexpr double OIL_SETPOINT = 250.0;
	inline constexpr double OIL_BAND = 8.0;// the spray of the lube oil goes from 0 to full in this range above the set point
	inline constexpr double OIL_LIMIT = 290.0;// excessive lube oil temperature
	inline constexpr double HYD_SETPOINT = 208.0;
	inline constexpr double HYD_BAND = 6.0;
	inline constexpr double HYD_THROUGH = 210.0;// the fluid is sent through the boiler from here
	inline constexpr double HYD_BYPASS = 190.0;// and around it from here
	inline constexpr double HYD_CAUTION = 230.0;// excessive hydraulic fluid temperature (HYD RSVR T)
	inline constexpr double HYD_SEAL_LIMIT = 250.0;// the seals degrade above this temperature

	// heating
	inline constexpr double OIL_HEAT = 0.30;// [F/s] lube oil of a running APU at full speed
	inline constexpr double OIL_AMBIENT_TAU = 3000.0;// [s] loss to the surroundings of the lube oil
	inline constexpr double OIL_STOPPED_TAU = 1800.0;// [s] cooling of the lube oil of a stopped APU
	inline constexpr double HYD_RISE_MAX = 185.0;// [F] rise of the fluid above the ambient at full load, nominal pressure, with no cooling
	inline constexpr double HYD_HEAT_TAU = 900.0;// [s]
	inline constexpr double HYD_STOPPED_TAU = 2400.0;// [s]
	inline constexpr double LOW_PRESSURE_HEAT = 0.55;// share of the heat with the pump at low pressure

	// cooling of the boiler
	inline constexpr double OIL_COOL_MAX = 1.0;// [F/s] with the spray bars of the lube oil at full flow
	inline constexpr double HYD_COOL_MAX = 0.28;// [F/s] with the spray bars of the hydraulic fluid at full flow
	inline constexpr double WATER_TANK = 142.0;// [lb]
	inline constexpr double OIL_SPRAY = 5.0;// [lb/min] at full flow
	inline constexpr double HYD_SPRAY = 10.0;// [lb/min] at full flow
	inline constexpr double N2_SPRAY_MIN = 0.30;// the spray works with a nitrogen pressure above this share of the nominal (below, less)

	// what the heat does
	inline constexpr double OIL_SEIZE_TIME = 60.0;// [s] above the limit of the lube oil before the bearings seize
	inline constexpr double OIL_SEIZE_TEMP = 340.0;// [F] the bearings seize at once
	inline constexpr double HYD_DAMAGE_TIME = 300.0;// [s] above 260 F (10 F over the limit) that the seals need to be damaged
	inline constexpr double HYD_LEAK_MAX = 1.0 / 600.0;// [1/s] of the reservoir with the seals damaged (the reservoir is empty in 10 minutes)
	inline constexpr double HYD_QTY_MIN_OK = 0.05;// the pump can not hold the pressure with less of the reservoir

	// quantity of the reservoir: the meter HYDRAULIC QUANTITY shows the percent of the reservoir (8 gallons: green from 40 to 80%, red above 95% and below 40%, COM 4.1);
	// the fluid expands with the temperature (the reservoir takes the expansion of the whole system), so the quantity is the volume at the reference temperature plus the expansion
	inline constexpr double QTY_INITIAL = 0.60;// at the ambient temperature: the middle of the green range
	inline constexpr double FLUID_EXPANSION = 0.0004;// [1/F] volumetric expansion of the hydraulic fluid (MIL-H-83282, about 7e-4 per C)
	inline constexpr double SYSTEM_VOLUME_RATIO = 3.0;// fluid of the whole system / the reservoir (about 24 gallons / 8 gallons; approximate)
	inline constexpr double QTY_PER_F = FLUID_EXPANSION * SYSTEM_VOLUME_RATIO;// change of the quantity (share of the reservoir) per degree F

	// environment, boiler heaters and circulation pumps. Crew Operations Manual 2.1 (HYD CIRC PUMP): in GPC the pump starts when a control
	// temperature drops below 0 F (or -10 F, depending on the location) and stops when all of them are above 20 F, or after 15 minutes for
	// system 1 and 10 minutes for systems 2 and 3; the pump circulates the fluid through a Freon/hydraulic fluid heat exchanger; it is
	// disconnected when the APU runs. The temperatures of the environment and the heat exchanger are approximate (no numbers in the documents).
	inline constexpr double SHADE_ENV = -20.0;// [F] temperature that the lines tend to in the shadow of the Earth
	inline constexpr double FREEZE = 32.0;// [F]
	inline constexpr double CIRC_FREON_TEMP = 65.0;// [F] temperature that the fluid tends to with a circulation pump running (Freon loops)
	inline constexpr double CIRC_HEAT_TAU = 600.0;// [s] time constant of the fluid with a circulation pump running
	inline constexpr double CIRC_GPC_ON = 0.0;// [F] the GPC starts a circulation pump below this temperature
	inline constexpr double CIRC_GPC_OFF = 20.0;// [F] and stops it above this one
	inline constexpr double CIRC_MAX_RUN_SYS1 = 900.0;// [s] longest run in GPC (15 minutes for system 1, 10 for systems 2 and 3)
	inline constexpr double CIRC_MAX_RUN = 600.0;// [s]
	inline constexpr double VENT_FREEZE_TIME = 1800.0;// [s] in the cold with no heater before the water lines and the steam vent freeze
	inline constexpr double VENT_THAW_RATE = 6.0;// thaw with the heater on, relative to the freezing
	inline constexpr double N2_PER_LB = 0.45 / WATER_TANK;// share of the nitrogen of the tank used by each pound of water pushed out

	struct State
	{
		double ventFreeze;// [s] progress of the freezing of the vent and the water lines
		bool ventIce;// the vent and the water lines froze: no spray
		bool circ;// a circulation pump is running
		double circTime;// [s] the pump has been running in GPC
		bool circHold;// the pump stopped after the longest run: it waits for the temperature to recover before it starts again
		double hyd;// temperature of the hydraulic fluid [F]
		double oil;// temperature of the lube oil [F]
		double water;// water in the tank of the boiler [lb]
		double n2;// nitrogen of the tank of the boiler [0, 1]
		bool through;// the hydraulic fluid goes through the boiler (not around it)
		double hydDamage;// damage of the seals [0, 1]
		double oilOver;// time of the lube oil above the limit [s]
		double hydQty;// volume of the fluid at the ambient temperature [share of the reservoir]; the leaks take from it (the quantity shown is Quantity())
		bool seized;// the bearings of the APU seized
		// failures
		bool ctrlFail[2];// controller A, B
		bool iceHyd, iceOil;// the spray valve of the hydraulic fluid, or of the lube oil, is frozen
		double n2Leak;// [1/s] of the nitrogen
		double hydLeak;// [1/s] of the reservoir (a leak of the system, apart from the seals)
		// results of the last step
		double hydDuty, oilDuty;// spray of the boiler [0, 1] (share of the flow)
		// dispersions of the parts of this system (1 = nominal, 0 = no offset), see ApplyTolerances
		double tolOilHeat, tolHydHeat;// factors of the heating of the lube oil and of the hydraulic fluid
		double tolOilCool, tolHydCool;// factors of the flow of the spray bars (cooling and water use)
		double tolOilSet, tolHydSet;// [F] offsets of the set points of the controller of the boiler
		double noiseCool;// factor of the flow of the spray at this moment (noise of each spray, changed by the caller)
		double tolFreeze;// [F] offset of the temperature of the thermostats of the heaters of the water lines and of the vent
	};

	struct Input
	{
		double speed;// [0, 1] of the APU (1 = 100%); 0 = stopped
		bool pumpNorm;// the main pump at nominal pressure (not low)
		double load;// [0, 1] load of the hydraulic system
		double ambient;// [F]
		bool powered;// BOILER PWR on
		int controller;// 0 = none, 1 = A, 2 = B
		bool n2Open;// BOILER N2 SUPPLY open
		double env = AMBIENT;// [F] temperature of the surroundings of the lines
		bool heater = false;// the heaters of the lines and of the vent are on
		bool circOn = false;// HYD CIRC PUMP switch in ON
		double circFactor = 1.0;// [0, 1] speed of the pump with the voltage of its bus (the flow, and so the heat that it carries, follow it)
		bool circGpc = false;// HYD CIRC PUMP switch in GPC
		bool circAllowed = true;// no other pump is running in GPC (the software starts only one at a time)
		double circMaxRun = CIRC_MAX_RUN;// [s] longest run in GPC
	};

	inline State InitialState( void )
	{
		State s;
		s.ventFreeze = 0.0;
		s.ventIce = false;
		s.circ = false;
		s.circTime = 0.0;
		s.circHold = false;
		s.hyd = AMBIENT;
		s.oil = AMBIENT;
		s.water = WATER_TANK;
		s.n2 = 1.0;
		s.through = false;
		s.hydDamage = 0.0;
		s.oilOver = 0.0;
		s.hydQty = QTY_INITIAL;
		s.seized = false;
		s.ctrlFail[0] = s.ctrlFail[1] = false;
		s.iceHyd = s.iceOil = false;
		s.n2Leak = 0.0;
		s.hydLeak = 0.0;
		s.hydDuty = s.oilDuty = 0.0;
		s.tolOilHeat = s.tolHydHeat = s.tolOilCool = s.tolHydCool = 1.0;
		s.tolOilSet = s.tolHydSet = 0.0;
		s.noiseCool = 1.0;
		s.tolFreeze = 0.0;
		return s;
	}

	// dispersions (1 sigma) of the parts of a system; the real ones are not published: estimates (the set points are in the manual with no tolerance)
	inline constexpr double SIGMA_HEAT = 0.04;// relative; heating of the oil and of the fluid
	inline constexpr double SIGMA_COOL = 0.06;// relative; flow of the spray bars
	inline constexpr double SIGMA_OIL_SET = 3.0;// [F]
	inline constexpr double SIGMA_HYD_SET = 1.5;// [F]
	inline constexpr double SIGMA_NOISE_COOL = 0.03;// relative; flow of each spray (the pulses of 200 ms)
	/** Parameters of a system in the identifiers of the tolerances (disp::id::HYD_WSB + 16 * system + parameter). */
	enum TolParam {TOL_OIL_HEAT = 0, TOL_HYD_HEAT, TOL_OIL_COOL, TOL_HYD_COOL, TOL_OIL_SET, TOL_HYD_SET, TOL_FREEZE, TOL_WATER, TOL_N2, TOL_QTY};
	inline constexpr double SIGMA_FREEZE = 3.0;// [F] thermostats of the heaters (the manual gives 55-65 F for the lines: +-5 F at 3 sigma would be 1.7); estimate
	inline constexpr double SIGMA_WATER = 0.7;// [lb] water loaded in the tank of 142 lb; estimate
	inline constexpr double SIGMA_N2 = 0.01;// relative; nitrogen of the tank of the boiler (2400 psi at 70 F); estimate
	inline constexpr double SIGMA_QTY = 0.02;// share of the reservoir; fluid loaded in the reservoir (60%); estimate

	/** Sets the tolerances of the parts of a system (0, 1, 2) of this vehicle; without them all the factors are 1 and the offsets 0. */
	inline void ApplyTolerances( State& s, uint64_t seed, int system, const disp::Mode& mode )
	{
		const uint32_t base = disp::id::HYD_WSB + (16u * static_cast<uint32_t>(system));
		const bool on = mode.tolerances;
		s.tolOilHeat = on ? disp::Rel( 1.0, SIGMA_HEAT, disp::Fixed( seed, base + TOL_OIL_HEAT ), mode.scale ) : 1.0;
		s.tolHydHeat = on ? disp::Rel( 1.0, SIGMA_HEAT, disp::Fixed( seed, base + TOL_HYD_HEAT ), mode.scale ) : 1.0;
		s.tolOilCool = on ? disp::Rel( 1.0, SIGMA_COOL, disp::Fixed( seed, base + TOL_OIL_COOL ), mode.scale ) : 1.0;
		s.tolHydCool = on ? disp::Rel( 1.0, SIGMA_COOL, disp::Fixed( seed, base + TOL_HYD_COOL ), mode.scale ) : 1.0;
		s.tolOilSet = on ? disp::Abs( 0.0, SIGMA_OIL_SET, disp::Fixed( seed, base + TOL_OIL_SET ), mode.scale ) : 0.0;
		s.tolHydSet = on ? disp::Abs( 0.0, SIGMA_HYD_SET, disp::Fixed( seed, base + TOL_HYD_SET ), mode.scale ) : 0.0;
		s.tolFreeze = on ? disp::Abs( 0.0, SIGMA_FREEZE, disp::Fixed( seed, base + TOL_FREEZE ), mode.scale ) : 0.0;
	}

	/** Loads the boiler and the reservoir of a vehicle that starts new (not from a scenario) with the tolerances of its loading. */
	inline void ApplyLoading( State& s, uint64_t seed, int system, const disp::Mode& mode )
	{
		if (!mode.tolerances) return;
		const uint32_t base = disp::id::HYD_WSB + (16u * static_cast<uint32_t>(system));
		s.water = disp::Abs( WATER_TANK, SIGMA_WATER, disp::Fixed( seed, base + TOL_WATER ), mode.scale );
		s.water = (s.water > WATER_TANK) ? WATER_TANK : s.water;// the tank is full to the limit
		s.n2 = disp::Rel( 1.0, SIGMA_N2, disp::Fixed( seed, base + TOL_N2 ), mode.scale );
		s.n2 = (s.n2 > 1.0) ? 1.0 : s.n2;
		s.hydQty = disp::Abs( QTY_INITIAL, SIGMA_QTY, disp::Fixed( seed, base + TOL_QTY ), mode.scale );
	}

	inline double Clamp01( double x )
	{
		return (x < 0.0) ? 0.0 : ((x > 1.0) ? 1.0 : x);
	}

	/** The controller that is selected is powered and has not failed. */
	inline bool ControllerWorks( const State& s, const Input& in )
	{
		if (!in.powered) return false;
		if ((in.controller != 1) && (in.controller != 2)) return false;
		return !s.ctrlFail[in.controller - 1];
	}

	/** Position of the bypass valve of the hydraulic fluid, with the hysteresis (through the boiler from 210 F, around it from 190 F). */
	inline bool BypassLogic( bool through, double hyd )
	{
		if (hyd >= HYD_THROUGH) return true;
		if (hyd <= HYD_BYPASS) return false;
		return through;
	}

	/** Spray of the hydraulic fluid [0, 1] that the controller asks for. */
	inline double HydSprayCommand( double hyd )
	{
		return Clamp01( (hyd - HYD_SETPOINT) / HYD_BAND );
	}

	/** Spray of the lube oil [0, 1] that the controller asks for. */
	inline double OilSprayCommand( double oil )
	{
		return Clamp01( (oil - OIL_SETPOINT) / OIL_BAND );
	}

	/** Share of the flow of the spray with the nitrogen of the tank (the water is pushed by the nitrogen). */
	inline double N2Effect( double n2, bool open )
	{
		if (!open) return 0.0;
		return Clamp01( n2 / N2_SPRAY_MIN );
	}

	/** Temperature that the hydraulic fluid would have with no cooling at the load and the speed (steady state). */
	inline double HydSteadyNoCooling( const Input& in, double heatFactor = 1.0 )
	{
		const double load = Clamp01( in.load );
		return in.ambient + (heatFactor * HYD_RISE_MAX * (0.25 + (0.75 * load)) * (in.pumpNorm ? 1.0 : LOW_PRESSURE_HEAT) * Clamp01( in.speed ));
	}

	/** Quantity of the reservoir [share of the reservoir]: the volume at the ambient temperature and the expansion (or contraction) of the fluid with the temperature. */
	inline double Quantity( const State& s )
	{
		const double q = s.hydQty + (QTY_PER_F * (s.hyd - AMBIENT));
		return (q < 0.0) ? 0.0 : q;
	}

	/** True if the hydraulic system can hold the pressure (the reservoir has fluid). */
	inline bool HydraulicsOk( const State& s )
	{
		return s.hydQty > HYD_QTY_MIN_OK;// the fluid that is left (the expansion is the same fluid)
	}

	/**
	 * True if the vessel is in the shadow of the planet.
	 * @param px, py, pz position of the vessel relative to the planet [m]
	 * @param sx, sy, sz unit vector from the planet to the Sun
	 * @param radius radius of the planet [m]
	 */
	inline bool InPlanetShadow( double px, double py, double pz, double sx, double sy, double sz, double radius )
	{
		const double along = (px * sx) + (py * sy) + (pz * sz);
		if (along >= 0.0) return false;// on the side of the Sun
		const double perp2 = (px * px) + (py * py) + (pz * pz) - (along * along);
		return perp2 < (radius * radius);
	}

	/** Temperature that the lines tend to: in the sunlight the ambient one, in the shadow a cold one. */
	inline double EnvironmentTemperature( bool shadow )
	{
		return shadow ? SHADE_ENV : AMBIENT;
	}

	/**
	 * State of a circulation pump: ON runs it; GPC runs it between two temperatures (with hysteresis) for at most the longest run, and only if
	 * no other pump runs in GPC; it is disconnected when the APU runs; otherwise it is off.
	 */
	inline bool CircPumpRuns( const State& s, const Input& in )
	{
		if (in.speed > 0.02) return false;
		if (in.circOn) return true;
		if (!in.circGpc) return false;
		if (s.circ) return (s.hyd < CIRC_GPC_OFF) && (s.circTime < in.circMaxRun);
		if (s.circHold || !in.circAllowed) return false;
		return s.hyd <= CIRC_GPC_ON;
	}

	/** Mean time between the throws of the dice of the random failures [s], and the shortest and longest. */
	inline constexpr double ROLL_MIN = 300.0;
	inline constexpr double ROLL_MAX = 1500.0;

	/** Time to the next throw of the dice, from a random number [0, 1): random in a random range, so the systems do not go together. */
	inline double NextRollInterval( double random01 )
	{
		const double u = (random01 < 0.0) ? 0.0 : ((random01 > 1.0) ? 1.0 : random01);
		return ROLL_MIN + (u * (ROLL_MAX - ROLL_MIN));
	}

	/** Probability that a throw of the dice gives a failure, for a rate of failures [1/hour] (the mean interval of the throws is used). */
	inline double RollChance( double ratePerHour )
	{
		if (ratePerHour <= 0.0) return 0.0;
		const double p = ratePerHour * (0.5 * (ROLL_MIN + ROLL_MAX)) / 3600.0;
		return (p > 1.0) ? 1.0 : p;
	}

	/** Advances the state dt seconds. */
	inline void Step( State& s, const Input& in, double dt )
	{
		if (dt <= 0.0) return;
		const double speed = Clamp01( in.speed );

		// circulation pump
		const bool wasCirc = s.circ;
		s.circ = CircPumpRuns( s, in );
		if (s.circ) s.circTime += dt;
		else
		{
			if (wasCirc && in.circGpc && !in.circOn && (s.circTime >= in.circMaxRun) && (s.hyd < CIRC_GPC_OFF)) s.circHold = true;// the timer stopped it
			s.circTime = 0.0;
		}
		if (s.hyd >= CIRC_GPC_ON + 5.0) s.circHold = false;

		// the water lines and the vent freeze in the cold with no heater (the spray valves are then blocked)
		if ((in.env < (FREEZE + s.tolFreeze)) && !in.heater) s.ventFreeze += dt;
		else s.ventFreeze -= (in.heater ? VENT_THAW_RATE : 1.0) * dt;
		if (s.ventFreeze > VENT_FREEZE_TIME) s.ventFreeze = VENT_FREEZE_TIME;
		if (s.ventFreeze <= 0.0)
		{
			s.ventFreeze = 0.0;
			s.ventIce = false;
		}
		else if (s.ventFreeze >= VENT_FREEZE_TIME) s.ventIce = true;

		// heating, or the cooling of the stopped system by the surroundings
		if (speed > 0.02)
		{
			s.hyd += (HydSteadyNoCooling( in, s.tolHydHeat ) - s.hyd) * (dt / HYD_HEAT_TAU);
			s.oil += ((OIL_HEAT * s.tolOilHeat * speed) - ((s.oil - in.ambient) / OIL_AMBIENT_TAU)) * dt;
		}
		else
		{
			// a pump that runs takes the heat of the Freon loops
			const double target = s.circ ? CIRC_FREON_TEMP : in.env;
			s.hyd += (target - s.hyd) * (dt / (s.circ ? (CIRC_HEAT_TAU / ((in.circFactor > 0.05) ? in.circFactor : 0.05)) : HYD_STOPPED_TAU));
			s.oil += (in.env - s.oil) * (dt / OIL_STOPPED_TAU);
		}

		// the boiler
		const bool ctrl = ControllerWorks( s, in );
		if (ctrl) s.through = BypassLogic( s.through, s.hyd - s.tolHydSet );
		const double n2eff = N2Effect( s.n2, in.n2Open );
		const bool water = (s.water > 0.0);
		s.hydDuty = (ctrl && s.through && !s.iceHyd && !s.ventIce && water) ? (HydSprayCommand( s.hyd - s.tolHydSet ) * n2eff) : 0.0;
		s.oilDuty = (ctrl && !s.iceOil && !s.ventIce && water) ? (OilSprayCommand( s.oil - s.tolOilSet ) * n2eff) : 0.0;
		const double hydFlow = s.tolHydCool * s.noiseCool, oilFlow = s.tolOilCool * s.noiseCool;
		s.hyd -= HYD_COOL_MAX * hydFlow * s.hydDuty * dt;
		s.oil -= OIL_COOL_MAX * oilFlow * s.oilDuty * dt;
		const double coolest = (in.env < in.ambient) ? in.env : in.ambient;// the spray does not cool below the surroundings
		if (s.hyd < coolest) s.hyd = coolest;
		if (s.oil < coolest) s.oil = coolest;
		const double used = ((HYD_SPRAY * hydFlow * s.hydDuty) + (OIL_SPRAY * oilFlow * s.oilDuty)) * dt / 60.0;// [lb] of water
		s.water -= used;
		if (s.water < 0.0) s.water = 0.0;
		s.n2 -= (s.n2Leak * dt) + (used * N2_PER_LB);// the nitrogen expands as the water goes out
		if (s.n2 < 0.0) s.n2 = 0.0;

		// the lube oil: above the limit the bearings seize
		if (s.oil > OIL_LIMIT) s.oilOver += dt;
		else
		{
			s.oilOver -= 0.5 * dt;
			if (s.oilOver < 0.0) s.oilOver = 0.0;
		}
		if ((s.oilOver >= OIL_SEIZE_TIME) || (s.oil >= OIL_SEIZE_TEMP)) s.seized = true;

		// the hydraulic fluid: the seals degrade above their limit, and the system leaks
		if (s.hyd > HYD_SEAL_LIMIT)
		{
			s.hydDamage += ((s.hyd - HYD_SEAL_LIMIT) / 10.0) * (dt / HYD_DAMAGE_TIME);
			if (s.hydDamage > 1.0) s.hydDamage = 1.0;
		}
		const double leak = (HYD_LEAK_MAX * s.hydDamage) + s.hydLeak;
		s.hydQty -= leak * dt;
		if (s.hydQty < 0.0) s.hydQty = 0.0;
	}

	/** Caution of the temperature of the hydraulic fluid (HYD RSVR T). */
	inline bool HydCaution( const State& s )
	{
		return s.hyd > HYD_CAUTION;
	}

	/** Caution of the temperature of the lube oil (APU TEMP). */
	inline bool OilCaution( const State& s )
	{
		return s.oil > OIL_LIMIT;
	}

	/** Volts of a sensor of temperature (0 to 5 V for 0 to 500 F). */
	inline double TemperatureToVolts( double f )
	{
		const double v = f / 100.0;
		return (v < 0.0) ? 0.0 : ((v > 5.0) ? 5.0 : v);
	}

	/** Volts of the sensor of the hydraulic fluid that goes to the C&W: the limit of HYD RSVR T (230 F) is 4.2 V of the table of the C&W. */
	inline double HydTemperatureToCwVolts( double f )
	{
		const double v = f * (4.2 / HYD_CAUTION);
		return (v < 0.0) ? 0.0 : ((v > 5.0) ? 5.0 : v);
	}

	/** Temperature from the volts of the sensor. */
	inline double VoltsToTemperature( double v )
	{
		return v * 100.0;
	}

	/** Load of the hydraulic system from the dynamic pressure [Pa] (the aerosurfaces) and the engines: 0.25 with the vehicle in orbit. */
	inline double LoadFromFlight( double dynPressure, bool mainEnginesRunning )
	{
		double load = 0.25 + (0.75 * Clamp01( dynPressure / 3000.0 ));
		if (mainEnginesRunning && (load < 0.7)) load = 0.7;// the gimbals of the engines
		return load;
	}
}


#endif// _HYDMODEL_H_
