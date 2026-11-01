// Noise of the meters of the electrical power system: slow jitter (an Ornstein-Uhlenbeck process) and fixed offsets of the assembly of each unit (no Orbiter calls, testable).
#ifndef _EPSNOISE_H_
#define _EPSNOISE_H_


#include <cmath>


namespace epsnoise
{
	/**
	 * Jitter with a zero mean, a standard deviation sigma and a correlation time tau: what the needle of a meter shows on a fuel cell, a bus or an inverter, which is never perfectly still
	 * (the water separator and the pumps of the cell, the switching of the loads, the regulation of the inverter). [E] the sizes are not published.
	 */
	struct Jitter
	{
		double x = 0.0;

		/** One step. @param dt time step [s]; @param n normal random number (mean 0, sigma 1) */
		double Step( double dt, double sigma, double tau, double n )
		{
			const double a = std::exp( -dt / tau );
			x = (x * a) + (sigma * std::sqrt( 1.0 - (a * a) ) * n);
			return x;
		}
	};

	/** Fixed offset of the unit number index (the differences of the assembly of the inverters), between -amplitude and +amplitude, the same at every start. */
	inline double AssemblyOffset( int index, double amplitude )
	{
		return amplitude * std::sin( 12.9898 * static_cast<double>(index + 1) );
	}
}

#endif// _EPSNOISE_H_
