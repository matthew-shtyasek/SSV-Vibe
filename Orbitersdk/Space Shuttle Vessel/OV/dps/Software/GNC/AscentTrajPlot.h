// Pure math for the ASCENT TRAJ 1/2 reference profile plot geometry, scale mapping and predictors (no Orbiter SDK calls).
#ifndef _ASCENTTRAJPLOT_H_
#define _ASCENTTRAJPLOT_H_

#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

namespace ascentplot
{
	/** One point of the mission reference profile. Y is altitude above oapiGetSize (same base as STS()->GetAltitude()). */
	struct RefSample
	{
		double airspeedRelFps;   // TRAJ 1 X: Earth-relative velocity magnitude [ft/s]; nominal no-wind atmosphere
		double vhiRelFps;        // retained by the [E] offline profile; not the TRAJ 2 chart coordinate
		double inertialMagFps;   // TRAJ 2 main plot and Vr bar X: magnitude of inertial velocity [ft/s]
		double altFt;            // altitude above mean reference radius [ft]
		double pitchDeg;         // reference thrust direction angle above local horizon [deg]
		double fpaDeg;           // inertial velocity flight-path angle above local horizon [deg]
		double metSeconds;
		bool inertialHold = false;
		double thrustDirection[3] = {}; // unit vector in the reference inertial frame
	};

	enum class MotorType { SPM, HPM, FWC, RSRM };
	struct AtmosphereSample { double density, pressure, temperature; };
	struct RefParams
	{
		double earthRadiusM;     // mean radius oapiGetSize [m]
		double targetAltM;       // mission MECOAlt above mean radius [m]
		double targetVelMps;     // mission MECOVel [m/s]
		double targetFpaRad;     // mission MECOFPA [rad]
		double targetIncRad;     // mission MECOInc [rad]
		double throttleVelFps[4] = {60.0, 383.0, 617.0, 1397.0};
		unsigned short throttlePercent[4] = {104, 104, 72, 104};
		unsigned short maxThrottle = 104;
		unsigned short minThrottle = 67;
		double accelLimit = 96.2; // second-stage g-limiting acceleration [ft/s²]
		double omsAssistSeconds = 59.0; // 0 when OMSASS I-LOAD is disabled
		MotorType motor = MotorType::RSRM;
		double launchLatitudeDeg = 28.608385;
		double srbBackupCueSeconds = 131.28;
		double srbCommandDelaySeconds = 4.9;
		double launchMassKg = 0.0; // immutable configured stack mass including payload and propellant, before ignition
		double mainPropellantKg = 0.0; // initial ET + manifold inventory
		std::vector<double> stage1VelocityMps, stage1PitchDeg;
		double plannedInsertionPlane[3] = {}; // mission IY in launch-equatorial inertial coordinates, zero = derive from inclination
		std::function<AtmosphereSample(double)> atmosphere; // nominal atmosphere at altitude above the reference radius [m]
	};

	/** Reference profile computed offline from fixed nominal SSV propulsion models and mission targets (never from actual flight state). */
	/** Implemented in AscentDAP.cpp using AscentGuidance and the configured SRM/SSME propulsion constants. */
	struct RefDiagnostics
	{
		unsigned cutoffTrials = 0;
		unsigned fuelExhaustedTrials = 0;
		double maxVelocityAtFuelExhaustionMps = 0.0;
		double selectedEarlyBiasDeg = 0.0, selectedTerminalBiasDeg = 0.0;
		double selectedMeanSteeringDeviation = 0.0;
	};
	std::vector<RefSample> BuildAscentReferenceProfile( const RefParams& p, RefDiagnostics* diagnostics = nullptr );
	double ReferenceSrbSeparationTime( const RefParams& p );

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
		bool Contains( double v, double h ) const
		{
			return v >= vMin && v <= vMax && h >= hMin && h <= hMax;
		}

		/** Liang-Barsky clipping in MDU pixels; off-chart reference segments are not drawn. */
		bool ClipSegment( double& ax, double& ay, double& bx, double& by ) const
		{
			if (!std::isfinite( ax ) || !std::isfinite( ay ) || !std::isfinite( bx ) || !std::isfinite( by )) return false;
			const double dx = bx - ax, dy = by - ay;
			double t0 = 0.0, t1 = 1.0;
			auto clip = [&]( double p, double q ) -> bool
			{
				if (p == 0.0) return q >= 0.0;
				const double r = q / p;
				if (p < 0.0)
				{
					if (r > t1) return false;
					if (r > t0) t0 = r;
				}
				else
				{
					if (r < t0) return false;
					if (r < t1) t1 = r;
				}
				return true;
			};
			if (!(clip( -dx, ax - x0 ) && clip( dx, x1 - ax ) && clip( -dy, ay - yTop ) && clip( dy, yBottom - ay ))) return false;
			if (t1 < 1.0) { bx = ax + t1 * dx; by = ay + t1 * dy; }
			if (t0 > 0.0) { ax += t0 * dx; ay += t0 * dy; }
			return true;
		}
	};

	/** Fixed chart domains from USA007171 Rev A, sections 6.3.1 and 6.3.2. */
	inline Scale MakeScale( bool traj1, double x0, double x1, double yTop, double yBottom )
	{
		Scale s;
		s.x0 = x0; s.x1 = x1; s.yTop = yTop; s.yBottom = yBottom;
		if (traj1)
		{
			s.vMin = 0.0; s.vMax = 5000.0;
			s.hMin = 0.0; s.hMax = 170000.0;
		}
		else
		{
			s.vMin = 5000.0; s.vMax = 26000.0;
			s.hMin = 140000.0; s.hMax = 525000.0;
		}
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

	/** Result in the native X/Y quantities of either ascent trajectory chart. */
	struct PredState
	{
		double velocityFps = 0.0, altFt = 0.0;
	};

	/** The exact native coordinates supplied to the trajectory display, including hidden out-of-range markers. */
	struct PredictionMarker
	{
		double horizonSeconds = 0.0;
		PredState position;
		bool visible = false;
	};

	struct PredictionSnapshot
	{
		unsigned int majorMode = 0, markerCount = 0;
		bool sampleValid = false, historyReady = false;
		double sampleMET = 0.0;
		PredState sample;
		PredictionMarker markers[2];
	};

	/**
	 * FSSR ascent display predictor history (STS 83-0020V3-34, B.4.160.1/.2 and B.4.206.1/.2).
	 * Retain four navigation samples at nominal 0.96 s intervals. Use the actual elapsed time for
	 * each difference because simulator steps need not coincide with a sampling epoch.
	 * The 20/30/60 s prediction is linear in V and quadratic in altitude.
	 */
	class PredictorHistory
	{
		static constexpr double SAMPLE_INTERVAL = 0.96;
		unsigned int activeGate = 0;
		bool initialized = false;
		int sampleCount = 0;
		double lastSampleTime = 0.0;
		double T[4] = {0.0, 0.0, 0.0, 0.0};
		double V[4] = {0.0, 0.0, 0.0, 0.0};
		double H[4] = {0.0, 0.0, 0.0, 0.0};
		double HDOT[4] = {0.0, 0.0, 0.0, 0.0};

		static double Median3( double a, double b, double c )
		{
			return (std::max)( (std::min)( a, b ), (std::min)( (std::max)( a, b ), c ) );
		}
		void Initialize( unsigned int gate, double sampleTime, double velocityFps, double altFt, double hDotFps )
		{
			activeGate = gate; initialized = true; lastSampleTime = sampleTime; sampleCount = 1;
			for (int i = 0; i < 4; i++) { T[i] = sampleTime; V[i] = velocityFps; H[i] = altFt; HDOT[i] = hDotFps; }
		}
		double MedianRate( const double (&samples)[4] ) const
		{
			return Median3( (samples[3] - samples[2]) / (T[3] - T[2]),
				(samples[2] - samples[1]) / (T[2] - T[1]),
				(samples[1] - samples[0]) / (T[1] - T[0]) );
		}
	public:
		/** Returns true only when a new history sample was accepted. A gate/time discontinuity reinitializes all four samples. */
		bool Update( unsigned int gate, double sampleTime, double velocityFps, double altFt, double hDotFps )
		{
			if (!std::isfinite( sampleTime ) || !std::isfinite( velocityFps ) || !std::isfinite( altFt ) || !std::isfinite( hDotFps )) return false;
			const double elapsed = sampleTime - lastSampleTime;
			if (!initialized || activeGate != gate || elapsed < -1.0e-9 || elapsed > (4.0 * SAMPLE_INTERVAL + 1.0e-9))
			{
				Initialize( gate, sampleTime, velocityFps, altFt, hDotFps );
				return true;
			}
			if (elapsed < (SAMPLE_INTERVAL - 1.0e-9)) return false;
			for (int i = 0; i < 3; i++) { T[i] = T[i + 1]; V[i] = V[i + 1]; H[i] = H[i + 1]; HDOT[i] = HDOT[i + 1]; }
			T[3] = sampleTime;
			V[3] = velocityFps; H[3] = altFt; HDOT[3] = hDotFps;
			lastSampleTime = sampleTime;
			if (sampleCount < 4) sampleCount++;
			return true;
		}
		bool IsInitialized() const { return initialized; }
		bool HasPrediction() const { return sampleCount == 4; }
		double LastSampleTime() const { return lastSampleTime; }
		PredState LastSample() const { return {V[3], H[3]}; }
		PredState Predict( double seconds ) const
		{
			PredState s = {V[3], H[3]};
			if (!HasPrediction() || !(seconds > 0.0)) return s;
			s.velocityFps = V[3] + MedianRate( V ) * seconds;
			s.altFt = H[3] + MedianRate( H ) * seconds + 0.5 * MedianRate( HDOT ) * seconds * seconds;
			return s;
		}
	};
}

#endif// _ASCENTTRAJPLOT_H_
