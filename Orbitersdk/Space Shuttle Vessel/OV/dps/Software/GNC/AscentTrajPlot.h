// Pure math for the ASCENT TRAJ 1/2 reference profile plot geometry, scale mapping and predictors (no Orbiter SDK calls).
#ifndef _ASCENTTRAJPLOT_H_
#define _ASCENTTRAJPLOT_H_

#include <algorithm>
#include <cmath>
#include <vector>

namespace ascentplot
{
	/** One point of the mission reference profile. Y is altitude above oapiGetSize (same base as STS()->GetAltitude()). */
	struct RefSample
	{
		double airspeedRelFps;   // TRAJ 1 X: magnitude of velocity relative to the rotating atmosphere [ft/s]
		double vhiRelFps;        // TRAJ 2 main plot X: horizontal component of Earth-relative velocity [ft/s]
		double inertialMagFps;   // TRAJ 2 Vr bar X: magnitude of inertial velocity [ft/s]
		double altFt;            // altitude above mean reference radius [ft]
		double pitchDeg;         // reference thrust direction angle above local horizon [deg]
	};

	struct RefParams
	{
		double earthRadiusM;     // mean radius oapiGetSize [m]
		double targetAltM;       // mission MECOAlt above mean radius [m]
		double targetVelMps;     // mission MECOVel [m/s]
		double targetFpaRad;     // mission MECOFPA [rad]
		double targetIncRad;     // mission MECOInc [rad]
	};

	/** Reference profile computed offline from fixed nominal SSV propulsion models and mission targets (never from actual flight state). */
	/** Implemented in AscentDAP.cpp using AscentGuidance and the RSRM/SSME propulsion constants. */
	std::vector<RefSample> BuildAscentReferenceProfile( const RefParams& p );

	/** Linear axis mapping of a chart rectangle. Both the reference polyline and the state/predictor symbols use ToX/ToY. */
	struct Scale
	{
		double vMin = 0, vMax = 1, hMin = 0, hMax = 1;
		double x0 = 0, x1 = 1, yTop = 0, yBottom = 1;

		double ToX( double v ) const { return x0 + ((v - vMin) / ((vMax > vMin) ? (vMax - vMin) : 1.0)) * (x1 - x0); }
		double ToY( double h ) const { return yBottom - ((h - hMin) / ((hMax > hMin) ? (hMax - hMin) : 1.0)) * (yBottom - yTop); }
		double ClampX( double x ) const { return (std::clamp)( x, x0, x1 ); }
		double ClampY( double y ) const { return (std::clamp)( y, yTop, yBottom ); }
		double SymbolX( double v ) const { return ClampX( ToX( v ) ); }
		double SymbolY( double h ) const { return ClampY( ToY( h ) ); }
	};

	/** Chart domain from the reference profile ONLY (with fixed margins). Actual flight values never widen or shift it. */
	inline Scale MakeScaleFromReference( const std::vector<RefSample>& ref, bool traj1, double x0, double x1, double yTop, double yBottom )
	{
		Scale s;
		s.x0 = x0; s.x1 = x1; s.yTop = yTop; s.yBottom = yBottom;
		double vmin = 0.0, vmax = 0.0, hmax = 0.0;
		for (const auto& r : ref)
		{
			const double v = traj1 ? r.airspeedRelFps : r.vhiRelFps;
			if (v < vmin) vmin = v;
			if (v > vmax) vmax = v;
			if (r.altFt > hmax) hmax = r.altFt;
		}
		const double spanV = (vmax - vmin > 1000.0) ? (vmax - vmin) : 1000.0;
		s.vMin = (vmin < 0.0) ? vmin : 0.0;
		s.vMax = vmax + 0.04 * spanV;
		s.hMin = 0.0;
		s.hMax = (hmax > 100000.0) ? (hmax * 1.05) : 400000.0;
		return s;
	}

	/** TRAJ 2 Vr bar: cutoff target velocity maps to the CO tick on the exact same scale as the bar symbol. */
	struct BarScale
	{
		double vMin = 0, vMax = 1, x0 = 0, x1 = 1;
		double ToX( double v ) const { return x0 + ((v - vMin) / ((vMax > vMin) ? (vMax - vMin) : 1.0)) * (x1 - x0); }
	};
	inline BarScale MakeBarScale( double tgtSpdFps, double x0, double x1 )
	{
		BarScale b;
		b.x0 = x0; b.x1 = x1;
		// show the cutoff target and at least the 25k/26k fps region around it
		if (!std::isfinite( tgtSpdFps )) tgtSpdFps = 26000.0;
		b.vMin = (std::min)( 24500.0, tgtSpdFps - 1800.0 );
		b.vMax = (std::max)( 26500.0, tgtSpdFps + 600.0 );
		if (b.vMax - b.vMin < 1500.0) b.vMax = b.vMin + 1500.0;
		return b;
	}

	/** Left MDU character columns (1..47) of the three 2-character Vr bar labels "25", "26" and "CO".
	 *  Tick positions stay on BarScale; labels are placed near their ticks with at least one blank column between any two labels
	 *  (two 2-char fields never overlap when their start columns differ by >= 3). */
	struct BarLabelColumns
	{
		int c25 = 24, c26 = 35, cCO = 30;
	};
	inline BarLabelColumns MakeBarLabelColumns( const BarScale& bs, double tgtSpdFps )
	{
		if (!std::isfinite( tgtSpdFps )) tgtSpdFps = 26000.0;
		auto colAt = []( double x ) { return (std::clamp)( static_cast<int>( std::floor( (x * 0.1) + 0.5 ) ) - 1, 1, 47 ); };
		BarLabelColumns r;
		r.c25 = colAt( bs.ToX( 25000.0 ) );
		r.c26 = colAt( bs.ToX( 26000.0 ) );
		if (r.c26 < (r.c25 + 3))
		{
			r.c26 = (std::min)( 47, r.c25 + 3 );
			if (r.c26 < (r.c25 + 3)) r.c25 = (std::max)( 1, r.c26 - 3 );
		}
		const int wantCO = colAt( bs.ToX( tgtSpdFps ) );
		const int want = (std::clamp)( wantCO, 1, 47 );
		// Search integer columns in increasing distance from the desired position of CO
		for (int d = 0; d <= 46; d++)
		{
			const int cand[2] = {want - d, want + d};
			for (int k = 0; k < 2; k++)
			{
				const int c = cand[k];
				if ((c < 1) || (c > 47)) continue;
				if (((c - r.c25) >= -2) && ((c - r.c25) <= 2)) continue;
				if (((c - r.c26) >= -2) && ((c - r.c26) <= 2)) continue;
				r.cCO = c;
				return r;
			}
		}
		return r;
	}

	/** Result of a 2D local polar predictor integration. */
	struct PredState
	{
		double altFt, vHorizFps, vUpFps;
	};

	/**
	 * Forward 2D point-mass predictor in local polar coordinates (radial r and horizontal range):
	 * dh/dt = vUp, dr = earthR + h, dvUp/dt = a*sin(theta) - mu/r^2 + vHoriz^2/r, dvHoriz/dt = a*cos(theta) along track.
	 * Uses one consistent altitude/radius definition with the chart (no extra sqrt(r^2+x^2) offset and no bank sign hack).
	 */
	inline PredState Predict( double altFt, double vHorizFps, double vUpFps, double thrustAccFps2, double thrustAngleAboveHorizRad, double seconds, double muFt3S2, double earthRFt )
	{
		PredState s = {altFt, vHorizFps, vUpFps};
		if (!(seconds > 0.0)) return s;
		const int n = (std::max)( 1, static_cast<int>( std::ceil( seconds / 0.5 ) ) );
		const double dt = seconds / n;
		const double sinT = std::sin( thrustAngleAboveHorizRad ), cosT = std::cos( thrustAngleAboveHorizRad );
		for (int k = 0; k < n; k++)
		{
			const double r = (std::max)( 1.0e6, earthRFt + s.altFt );
			const double aUp = thrustAccFps2 * sinT - muFt3S2 / (r * r) + (s.vHorizFps * s.vHorizFps) / r;
			const double aH = thrustAccFps2 * cosT - (s.vUpFps * s.vHorizFps) / r;
			s.altFt += s.vUpFps * dt;
			s.vUpFps += aUp * dt;
			s.vHorizFps = (std::max)( 0.0, s.vHorizFps + aH * dt );
		}
		return s;
	}
}

#endif// _ASCENTTRAJPLOT_H_
