// Shared SSME shutdown pressure curve and discrete residual-impulse prediction.
#ifndef _SSV_SSME_SHUTDOWN_MODEL_H_
#define _SSV_SSME_SHUTDOWN_MODEL_H_

#include <algorithm>
#include <cmath>

namespace mps::shutdown
{
	// SSME chamber pressure in percent RPL, as used by RUN4.
	inline double Pressure( double time )
	{
		if (time <= 0.5) return 100.0 - 122.0 * time;
		if (time <= 1.8) return 50.92 - 23.85 * time;
		if (time <= 6.0) return 11.43 - 1.9 * time;
		return 0.0;
	}

	inline double InitialTime( double pressure )
	{
		if (pressure >= 39.0) return (100.0 - pressure) / 122.0;
		if (pressure >= 8.0) return (50.92 - pressure) * 2.6 / 62.0;
		return (11.43 - pressure) * 4.2 / 8.0;
	}

	// AscentDAP issues the pre-step command after SSME Operations. The following
	// intervals encompass current physics, SDEN and STDN dispatch, controller
	// processing, and valve/engine post-step processing before the shutdown curve.
	inline constexpr unsigned CommandIntervals = 5;

	struct Tailoff { double impulseNs, durationSeconds; };

	// Integrate the same pressure curve and discrete thrust hold as the engine plant.
	// The future integration step is assumed to equal the current one.
	inline Tailoff Predict( double ratedThrustN, double pressure, double dt )
	{
		if (!(ratedThrustN > 0.0) || !(pressure > 0.0) || !(dt > 0.0) || !std::isfinite( dt )) return {};
		const double delay = CommandIntervals * dt;
		double impulse = ratedThrustN * pressure * 0.01 * delay;
		double duration = delay;
		double time = InitialTime( pressure );
		// Sum each linear segment's arithmetic progression without one iteration per physics step.
		const double ends[] = {0.5, 1.8, 6.0};
		const double slopes[] = {-122.0, -23.85, -1.9};
		const double offsets[] = {100.0, 50.92, 11.43};
		for (unsigned segment = 0; segment < 3; ++segment)
		{
			if (time > ends[segment]) continue;
			const double samples = floor( (ends[segment] - time) / dt ) + 1.0;
			const double last = time + (samples - 1.0) * dt;
			const double firstPressure = offsets[segment] + slopes[segment] * time;
			const double lastPressure = offsets[segment] + slopes[segment] * last;
			impulse += ratedThrustN * 0.01 * (firstPressure + lastPressure) * 0.5 * samples * dt;
			duration += samples * dt;
			time += samples * dt;
		}
		return {impulse, duration};
	}
	inline double DeltaV( double massKg, double exhaustVelocityMps, const Tailoff& tail, double gravityAlongVelocity )
	{
		const double propellant = tail.impulseNs / exhaustVelocityMps;
		if (!(massKg > propellant) || !(propellant >= 0.0)) return 0.0;
		return (std::max)( 0.0, exhaustVelocityMps * log( massKg / (massKg - propellant) ) + gravityAlongVelocity * tail.durationSeconds );
	}
}

#endif
