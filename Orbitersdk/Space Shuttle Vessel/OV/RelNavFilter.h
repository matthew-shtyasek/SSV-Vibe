/****************************************************************************
  This file is part of Space Shuttle Vessel

  Rendezvous navigation filter (REL NAV, SPEC 33): a Kalman filter of the state vector of the target with the measurements of the rendezvous radar, of the
  star tracker and of the COAS (no Orbiter calls, so it can be tested alone)

  The orbiter state is known to the filter (the on-board navigation: IMU and, in the late years, GPS), the filter estimates the state of the target
  (inertial position and velocity). The measurements are the range and the range rate of the radar and the line of sight to the target (from the
  radar, the star tracker or the COAS), given as a unit vector in the inertial frame; the angles are the two components of the difference of that vector
  from the predicted one. Each scalar measurement has a residual, its ratio to the expected one and an accept or reject decision (the columns RESID, RATIO,
  ACPT, REJ of the display). SI units, any inertial frame.

  Anchors: the roles of the sensors and the displays are those of USA007587 (2.13 GNC, 2.4 Communications). [E] = estimates of the project: the accuracies
  of the sensors, the initial errors of the vector that the ground uploads, the growth of the covariance and the limit of the editing; the real figures
  of the flight software are not in the documents that we have.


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
#ifndef _RELNAVFILTER_H_
#define _RELNAVFILTER_H_


#include <OrbiterAPI.h>
#include <cmath>
#include <cstdint>


namespace relnav
{
	inline constexpr double MU_EARTH = 3.986004418e14;// [m^3/s^2]
	inline constexpr double DEG_TO_RAD = 3.14159265358979323846 / 180.0;

	// sensors [E]
	inline constexpr double RADAR_RANGE_SIGMA_MIN = 24.0;// [m] 80 ft or 1% of the range, the larger
	inline constexpr double RADAR_RANGE_SIGMA_REL = 0.01;
	inline constexpr double RADAR_RATE_SIGMA = 0.15;// [m/s]
	inline constexpr double RADAR_ANGLE_SIGMA = 0.2 * DEG_TO_RAD;// [rad]
	inline constexpr double STAR_TRACKER_ANGLE_SIGMA = 0.03 * DEG_TO_RAD;// [rad]
	inline constexpr double STAR_TRACKER_HALF_FOV = 5.0 * DEG_TO_RAD;// [rad] around its boresight
	inline constexpr double COAS_ANGLE_SIGMA = 0.15 * DEG_TO_RAD;// [rad] the crew keeps the target on the reticle
	inline constexpr double COAS_HALF_FOV = 5.0 * DEG_TO_RAD;// [rad] a mark with the target further from the reticle than this is not taken

	// the vector that the ground uploads for the target [E]: 1 sigma per axis (late years: GPS and the relay satellites; early years: the stations)
	inline constexpr double GROUND_SIGMA_POS[3] = {0.0, 100.0, 3000.0};// [m] none, late, early
	inline constexpr double GROUND_SIGMA_VEL[3] = {0.0, 0.1, 3.0};// [m/s]

	inline constexpr double EDIT_RATIO = 4.0;// [E] a measurement whose residual is more sigmas than this is rejected (unless the crew overrides)
	inline constexpr double PROCESS_ACCEL = 1.0e-6;// [m/s^2] [E] sigma of the accelerations that the model does not have (drag, thrusters, venting)
	inline constexpr double MAX_STEP = 5.0;// [s] integration step

	struct State
	{
		VECTOR3 r, v;
	};

	struct Mat6
	{
		double a[6][6];
	};

	/** Gaussian noise (xorshift generator and Box-Muller): the same seed gives the same series (the software seeds it from the clock). */
	class Noise
	{
	public:
		explicit Noise( std::uint32_t seed = 12345u ) : s( seed ? seed : 1u ) {}
		double Uniform( void )
		{
			s ^= s << 13;
			s ^= s >> 17;
			s ^= s << 5;
			return (s + 0.5) / 4294967296.0;
		}
		double Gauss( double sigma )
		{
			const double u1 = Uniform(), u2 = Uniform();
			return sigma * sqrt( -2.0 * log( u1 ) ) * cos( 6.283185307179586 * u2 );
		}
	private:
		std::uint32_t s;
	};

	inline VECTOR3 Gravity( const VECTOR3& r )
	{
		const double d = length( r );
		return r * (-MU_EARTH / (d * d * d));
	}

	/** Two-body propagation of a state [s], steps of at most MAX_STEP (fourth order Runge-Kutta). */
	inline State Propagate( State x, double dt )
	{
		if (dt == 0.0) return x;
		const int n = static_cast<int>(ceil( fabs( dt ) / MAX_STEP ));
		const double h = dt / n;
		for (int i = 0; i < n; i++)
		{
			const VECTOR3 k1r = x.v, k1v = Gravity( x.r );
			const VECTOR3 k2r = x.v + (k1v * (h * 0.5)), k2v = Gravity( x.r + (k1r * (h * 0.5)) );
			const VECTOR3 k3r = x.v + (k2v * (h * 0.5)), k3v = Gravity( x.r + (k2r * (h * 0.5)) );
			const VECTOR3 k4r = x.v + (k3v * h), k4v = Gravity( x.r + (k3r * h) );
			x.r = x.r + ((k1r + (k2r * 2.0) + (k3r * 2.0) + k4r) * (h / 6.0));
			x.v = x.v + ((k1v + (k2v * 2.0) + (k3v * 2.0) + k4v) * (h / 6.0));
		}
		return x;
	}

	/** Result of one scalar measurement: what the display shows in RESID, RATIO and ACPT/REJ. */
	struct Residual
	{
		double resid;// measurement minus prediction (m, m/s, rad)
		double ratio;// resid over the expected sigma of the residual
		bool accepted;
		bool processed;// false when the measurement could not be made (the target is too close to the orbiter, ...)
	};

	enum Measurement {M_RANGE = 0, M_RATE, M_ANGLE_A, M_ANGLE_B, M_COUNT};

	class Filter
	{
	public:
		State x;// target, inertial
		Mat6 P;
		bool valid;

		Filter() : valid( false ) { Clear(); }

		/** Starts the filter from a vector with its errors (1 sigma per axis). */
		void Init( const State& s, double sigmaPos, double sigmaVel )
		{
			x = s;
			for (int i = 0; i < 6; i++)
				for (int j = 0; j < 6; j++) P.a[i][j] = 0.0;
			for (int i = 0; i < 3; i++)
			{
				P.a[i][i] = sigmaPos * sigmaPos;
				P.a[3 + i][3 + i] = sigmaVel * sigmaVel;
			}
			valid = true;
		}

		/** Covariance reinitialization (item 16 of the display): the vector stays, the uncertainty is the one of the ground. */
		void Reinit( double sigmaPos, double sigmaVel )
		{
			Init( x, sigmaPos, sigmaVel );
		}

		/** Propagates the vector and the covariance over dt [s]; the state transition from the finite differences of the propagator. */
		void Predict( double dt )
		{
			if (!valid || (dt == 0.0)) return;
			const State x1 = Propagate( x, dt );
			double phi[6][6];
			static const double STEP[6] = {10.0, 10.0, 10.0, 0.01, 0.01, 0.01};
			for (int j = 0; j < 6; j++)
			{
				State p = x;
				if (j < 3) p.r = p.r + Unit( j ) * STEP[j];
				else p.v = p.v + Unit( j - 3 ) * STEP[j];
				const State q = Propagate( p, dt );
				const double d[6] = {(q.r.x - x1.r.x) / STEP[j], (q.r.y - x1.r.y) / STEP[j], (q.r.z - x1.r.z) / STEP[j], (q.v.x - x1.v.x) / STEP[j], (q.v.y - x1.v.y) / STEP[j], (q.v.z - x1.v.z) / STEP[j]};
				for (int i = 0; i < 6; i++) phi[i][j] = d[i];
			}
			double tmp[6][6];
			for (int i = 0; i < 6; i++)
				for (int j = 0; j < 6; j++)
				{
					double s = 0.0;
					for (int k = 0; k < 6; k++) s += phi[i][k] * P.a[k][j];
					tmp[i][j] = s;
				}
			for (int i = 0; i < 6; i++)
				for (int j = 0; j < 6; j++)
				{
					double s = 0.0;
					for (int k = 0; k < 6; k++) s += tmp[i][k] * phi[j][k];
					P.a[i][j] = s;
				}
			const double t = fabs( dt );
			for (int i = 0; i < 3; i++)
			{
				P.a[i][i] += pow( PROCESS_ACCEL * t * t * 0.5, 2.0 );
				P.a[3 + i][3 + i] += pow( PROCESS_ACCEL * t, 2.0 );
			}
			x = x1;
		}

		/** Predicted range, range rate and line of sight to the target seen from the orbiter. */
		void Predicted( const State& orb, double& rng, double& rate, VECTOR3& los ) const
		{
			const VECTOR3 r = x.r - orb.r, v = x.v - orb.v;
			rng = length( r );
			los = (rng > 0.0) ? (r / rng) : _V( 1.0, 0.0, 0.0 );
			rate = dotp( los, v );
		}

		/**
		 * One scalar measurement.
		 * @param orb state of the orbiter
		 * @param kind M_RANGE, M_RATE (z in m, m/s) or M_ANGLE_A and M_ANGLE_B (z: the component of the measured line of sight on the two axes that
		 *  AngleAxes gives, in rad)
		 * @param z measurement (the angles: the component of the measured unit vector along the axis)
		 * @param sigma accuracy of the measurement (1 sigma)
		 * @param measured the measured line of sight (unit vector) for M_ANGLE_A and M_ANGLE_B: its components on the angle axes of the prediction of this moment are the measurements (z is not used)
		 * @param forced the crew overrides the editing: the measurement is taken whatever the ratio
		 */
		Residual Update( const State& orb, int kind, double z, double sigma, bool forced = false, const VECTOR3* measured = NULL )
		{
			Residual out = {0.0, 0.0, false, false};
			if (!valid) return out;
			double rng, rate;
			VECTOR3 los;
			Predicted( orb, rng, rate, los );
			if (rng < 1.0) return out;
			const VECTOR3 v = x.v - orb.v;
			double H[6];
			double pred = 0.0;
			if (kind == M_RANGE)
			{
				pred = rng;
				H[0] = los.x; H[1] = los.y; H[2] = los.z; H[3] = H[4] = H[5] = 0.0;
			}
			else if (kind == M_RATE)
			{
				pred = rate;
				const VECTOR3 dr = (v - (los * rate)) / rng;
				H[0] = dr.x; H[1] = dr.y; H[2] = dr.z; H[3] = los.x; H[4] = los.y; H[5] = los.z;
			}
			else
			{
				VECTOR3 e1, e2;
				AngleAxes( los, e1, e2 );
				const VECTOR3 e = (kind == M_ANGLE_A) ? e1 : e2;
				pred = 0.0;
				if (measured == NULL) return out;
				z = dotp( *measured, e );
				H[0] = e.x / rng; H[1] = e.y / rng; H[2] = e.z / rng; H[3] = H[4] = H[5] = 0.0;
			}
			double PH[6];
			for (int i = 0; i < 6; i++)
			{
				double s = 0.0;
				for (int k = 0; k < 6; k++) s += P.a[i][k] * H[k];
				PH[i] = s;
			}
			double S = sigma * sigma;
			for (int i = 0; i < 6; i++) S += H[i] * PH[i];
			out.processed = true;
			out.resid = z - pred;
			out.ratio = out.resid / sqrt( S );
			if (!forced && (fabs( out.ratio ) > EDIT_RATIO)) return out;
			out.accepted = true;
			double K[6];
			for (int i = 0; i < 6; i++) K[i] = PH[i] / S;
			double dx[6];
			for (int i = 0; i < 6; i++) dx[i] = K[i] * out.resid;
			x.r = x.r + _V( dx[0], dx[1], dx[2] );
			x.v = x.v + _V( dx[3], dx[4], dx[5] );
			// Joseph form: P = (I - K H) P (I - K H)^T + K R K^T
			double A[6][6], B[6][6];
			for (int i = 0; i < 6; i++)
				for (int j = 0; j < 6; j++) A[i][j] = ((i == j) ? 1.0 : 0.0) - (K[i] * H[j]);
			for (int i = 0; i < 6; i++)
				for (int j = 0; j < 6; j++)
				{
					double s = 0.0;
					for (int k = 0; k < 6; k++) s += A[i][k] * P.a[k][j];
					B[i][j] = s;
				}
			for (int i = 0; i < 6; i++)
				for (int j = 0; j < 6; j++)
				{
					double s = 0.0;
					for (int k = 0; k < 6; k++) s += B[i][k] * A[j][k];
					P.a[i][j] = s + (K[i] * K[j] * sigma * sigma);
				}
			return out;
		}


		/** The components of a measured line of sight (unit vector) on the two angle axes of the predicted one: the z of M_ANGLE_A and M_ANGLE_B. */
		void AngleMeasurement( const State& orb, const VECTOR3& measured, double& zA, double& zB ) const
		{
			double rng, rate;
			VECTOR3 los, e1, e2;
			Predicted( orb, rng, rate, los );
			AngleAxes( los, e1, e2 );
			zA = dotp( measured, e1 );
			zB = dotp( measured, e2 );
		}

		double SigmaPos( void ) const {return sqrt( P.a[0][0] + P.a[1][1] + P.a[2][2] );}
		double SigmaVel( void ) const {return sqrt( P.a[3][3] + P.a[4][4] + P.a[5][5] );}

		/** The two axes perpendicular to the line of sight on which the angles are measured (the same in the filter and in the caller). */
		static void AngleAxes( const VECTOR3& los, VECTOR3& e1, VECTOR3& e2 )
		{
			// first axis: perpendicular to the line of sight and to the polar axis of the frame (the axis x of the plane of the equator when the line is polar)
			VECTOR3 ref = _V( 0.0, 0.0, 1.0 );
			if (fabs( los.z ) > 0.99) ref = _V( 1.0, 0.0, 0.0 );
			e1 = crossp( ref, los );
			e1 = e1 / length( e1 );
			e2 = crossp( los, e1 );
		}

	private:
		static VECTOR3 Unit( int i )
		{
			return (i == 0) ? _V( 1.0, 0.0, 0.0 ) : ((i == 1) ? _V( 0.0, 1.0, 0.0 ) : _V( 0.0, 0.0, 1.0 ));
		}

		void Clear( void )
		{
			x.r = x.v = _V( 0.0, 0.0, 0.0 );
			for (int i = 0; i < 6; i++)
				for (int j = 0; j < 6; j++) P.a[i][j] = 0.0;
		}
	};

	/** Unit vector of the line of sight in the local frame of the orbiter from the angles of the radar (AZ and EL as the radar assembly gives them). */
	inline VECTOR3 LosFromRadarAngles( double azDeg, double elDeg )
	{
		const VECTOR3 u = _V( -tan( azDeg * DEG_TO_RAD ), 1.0, tan( elDeg * DEG_TO_RAD ) );
		return u / length( u );
	}

	/** Accuracy of the range of the radar [m]. */
	inline double RadarRangeSigma( double range )
	{
		const double rel = RADAR_RANGE_SIGMA_REL * range;
		return (rel > RADAR_RANGE_SIGMA_MIN) ? rel : RADAR_RANGE_SIGMA_MIN;
	}

	/** Angle between two unit vectors [rad]. */
	inline double AngleBetween( const VECTOR3& a, const VECTOR3& b )
	{
		double c = dotp( a, b );
		if (c > 1.0) c = 1.0;
		else if (c < -1.0) c = -1.0;
		return acos( c );
	}
}


#endif// _RELNAVFILTER_H_
