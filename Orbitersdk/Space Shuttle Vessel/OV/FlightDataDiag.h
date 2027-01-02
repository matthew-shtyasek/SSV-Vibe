// Independent FlightDataLog diagnostics for both GNC loops (PASS on GPC 1 and BFS on GPC 5).
// Logs loop states side by side, active control source, navigation and landing targets, guidance parameters,
// surface and RCS commands and actual response, mode/phase transitions and BFS ENGAGE, even after PASS stops.
#ifndef _FLIGHTDATADIAG_H_
#define _FLIGHTDATADIAG_H_

#include "FlightLog.h"
#include "dps/SimpleGPCSystem.h"
#include "dps/GPCHardware.h"
#include "dps/Software/COMPOOL.h"
#include "dps/Software/GNC/AscentDAP.h"
#include "dps/Software/GNC/GNCDisplays.h"
#include <EngConst.h>
#include <cstring>
#include <cmath>
#include <limits>

namespace flightdiag
{
	/** Width of the modeled individual shuttle landing strip, in ft. Zero means no verified width.
	 * KSC SLF and pre-2008 EDW04/22: NASA 1977 ALT press kit; EDW lakebed and successor strips:
	 * EDWARDSAFBI13-100 (2013), tables 4.1/4.4 (300-ft individual lanes of the 900-ft complexes).
	 * NOR17/35 and 05/23: White Sands Space Harbor HAER report, Area 1. */
	inline double KnownRunwayWidthFt( const char* runway )
	{
		const char* strips[] = {"KSC15", "KSC33", "EDW04", "EDW22", "EDW05", "EDW23", "EDW15", "EDW33", "EDW17", "EDW35", "EDW18", "EDW36", "NOR05", "NOR17", "NOR23", "NOR35"};
		for (const char* strip : strips) if (std::strcmp( runway, strip ) == 0) return 300.0;
		return 0.0;
	}

	/** Runway envelope throughout rollout, including the modeled nose-gear contact below -3.5 degrees pitch.
	 * A runway with unverified width cannot establish an on-runway landing. The fallback lateral envelope only identifies gross misses. */
	inline const char* RolloutContactReason( bool mainGear, double bankDeg, double runwayLengthFt, double runwayWidthFt, double xFt, double yFt )
	{
		if (!mainGear) return "no_main_gear";
		if (!std::isfinite( bankDeg ) || std::fabs( bankDeg ) > 5.0) return "bank";
		if (!(runwayLengthFt > 0.0) || !std::isfinite( xFt ) || !std::isfinite( yFt )) return "unverified_runway";
		const bool widthKnown = std::isfinite( runwayWidthFt ) && runwayWidthFt > 0.0;
		if ((xFt < 0.0) || (xFt > runwayLengthFt) || (std::fabs( yFt ) > (widthKnown ? runwayWidthFt * 0.5 : 1000.0))) return "off_selected_runway";
		if (!widthKnown) return "unverified_runway_width";
		return nullptr;
	}

	/** First ground contact: JSC-23266 section 4.7 and App. B landing limits. The lower pitch bound marks nose-gear contact. */
	inline const char* GroundContactReason( bool observed, bool mainGear, double sinkMs, double gsMs, double pitchDeg, double bankDeg,
		double runwayLengthFt, double runwayWidthFt, double xFt, double yFt )
	{
		if (!observed || !std::isfinite( sinkMs ) || !std::isfinite( gsMs ) || !std::isfinite( pitchDeg ) || !std::isfinite( bankDeg )) return "unobserved_contact";
		if (!mainGear) return "no_main_gear";
		if (sinkMs > (9.6 * 0.3048)) return "sink_rate";
		if (gsMs > (225.0 * 1852.0 / 3600.0)) return "ground_speed";
		if ((pitchDeg > 14.6) || (pitchDeg < -3.5)) return "pitch";
		return RolloutContactReason( mainGear, bankDeg, runwayLengthFt, runwayWidthFt, xFt, yFt );
	}

	/** Physical truth and actual actuator/valve/bus observations collected by the caller (independent of GPC software state). */
	struct TruthFrame
	{
		double latDeg = 0, lonDeg = 0, altM = 0, hdgDeg = 0, pitchDeg = 0, bankDeg = 0, aoaDeg = 0, mach = 0, qPa = 0;
		double tasMs = 0, gsMs = 0, hdotMs = 0, load = 0, massKg = 0;
		double ratePitchDps = 0, rateYawDps = 0, rateRollDps = 0;
		double elvLob = 0, elvLib = 0, elvRib = 0, elvRob = 0, rud = 0, sb = 0, bf = 0;// actual surface positions [deg] (physical feedback)
		double busCmd[7] = {};// actual voltages on AEROSURFACE_CMD lines 0..6 (what really reaches the actuators)
		double thrCmd[4] = {};// actual voltages on THRUSTER_CMD rotation lines 0..2 and SERC line 6
		int rcsOpen = 0;
		double rcsPropKg = 0;
		// Sampled physical ascent state, separate from GPC display and guidance estimates.
		bool ascValid = false, ascForced = false, ssmeLevelsValid = false, apsidesValid = false;
		double ascViFps = 0, ascVrelFps = 0, ascRadiusM = 0, ascRadialRateMs = 0, ascFpaDeg = 0;
		double apoM = 0, perM = 0, ssmeThrustN = 0;
		double ssmeLevels[3] = {};
	};

	struct LoopSnapshot
	{
		bool valid = false;
		unsigned mm = 0;
		unsigned short vals[10] = {};// tgend, iphase, pmode, fmode, islect, ovhd, rwid, lsid, egend, fcs_p
		bool alive = false, can = false, trk = false;
		bool mecoCmd = false, mecoConfirmed = false;
	};

	struct DiagState
	{
		LoopSnapshot p, b;
		unsigned navMm = 0xFFFFFFFFu;
		double lastTickSimt = -1.0e9;
		bool authInit = false;
		int prevCanP = 0, prevCanB = 0;
		bool prevEngaged = false, prevTracking = false;
		bool ssmeWasPowered = false;
	};

	inline bool IsAscentMode( unsigned int mm ) { return mm >= 101 && mm <= 104; }

	inline bool PeriodicDue( double simt, double acc, const DiagState& st )
	{
		const double interval = (acc > 10.0) ? (acc * 0.05) : 0.5;
		return st.lastTickSimt < 0.0 || (simt - st.lastTickSimt) >= interval;
	}

	/** Active flight loop for NAV/GUID/MM compatibility lines: commanding BFS if BFS commands; otherwise a running PASS; otherwise running BFS. */
	inline dps::SimpleGPCSystem* ActiveLoop( dps::SimpleGPCSystem* pass, dps::SimpleGPCSystem* bfs )
	{
		if (bfs != NULL && bfs->CanCommandFlight()) return bfs;
		if (pass != NULL && pass->Alive()) return pass;
		if (bfs != NULL && bfs->Alive()) return bfs;
		return pass != NULL ? pass : bfs;
	}

	/** Effective roll command read by AerojetDAP in the current phase (never the stale MM 304 rollcmd in MM 305). */
	inline double RollEff( const dps::SimpleGPCSystem* g )
	{
		if (g == NULL) return 0.0;
		const unsigned mm = g->GetMajorMode();
		if (mm == 304) return static_cast<double>( g->ReadCOMPOOL_SS( SCP_ROLLCMD ) );
		return static_cast<double>( (g->ReadCOMPOOL_IS( SCP_TG_END ) != 0) ? g->ReadCOMPOOL_SS( SCP_PHIC_AL ) : g->ReadCOMPOOL_SS( SCP_PHIC_AT ) );
	}

	inline void SnapshotLoop( const dps::SimpleGPCSystem* g, LoopSnapshot& s )
	{
		s.valid = (g != NULL);
		if (g == NULL) return;
		s.mm = g->GetMajorMode();
		s.vals[0] = g->ReadCOMPOOL_IS( SCP_TG_END );
		s.vals[1] = g->ReadCOMPOOL_IS( SCP_IPHASE );
		s.vals[2] = g->ReadCOMPOOL_IS( SCP_PMODE );
		s.vals[3] = g->ReadCOMPOOL_IS( SCP_FMODE );
		s.vals[4] = g->ReadCOMPOOL_IS( SCP_ISLECT );
		s.vals[5] = g->ReadCOMPOOL_IS( SCP_OVHD );
		s.vals[6] = g->ReadCOMPOOL_IS( SCP_RWID );
		s.vals[7] = g->ReadCOMPOOL_IS( SCP_LSID );
		s.vals[8] = g->ReadCOMPOOL_IS( SCP_EG_END );
		s.vals[9] = g->ReadCOMPOOL_IS( SCP_AEROJET_FCS_PITCH );
		s.alive = g->Alive();
		s.can = g->CanCommandFlight();
		s.trk = g->BfsTracking();
		if (IsAscentMode( s.mm ))
		{
			s.mecoCmd = g->ReadCOMPOOL_IS( SCP_MECO_CMD ) != 0;
			s.mecoConfirmed = g->ReadCOMPOOL_IS( SCP_MECO_CONFIRMED ) != 0;
		}
	}

	template <class SinkT> inline void EmitLoopEvents( SinkT& w, double simt, double met, unsigned gpcNo, const LoopSnapshot& cur, LoopSnapshot& prev )
	{
		if (!cur.valid) return;
		if (!prev.valid)
		{
			w.Line( "LMM simt=%.2f met=%.1f gpc=%u from=0 to=%u init=1", simt, met, gpcNo, cur.mm );
			if (IsAscentMode( cur.mm ) && (cur.mecoCmd || cur.mecoConfirmed))
				w.Line( "ASC_EVENT simt=%.3f met=%.3f gpc=%u kind=MECO_STATE can=%d cmd=%d confirmed=%d init=1", simt, met, gpcNo, cur.can ? 1 : 0, cur.mecoCmd ? 1 : 0, cur.mecoConfirmed ? 1 : 0 );
			prev = cur;
			return;
		}
		if (cur.mm != prev.mm) w.Line( "LMM simt=%.2f met=%.1f gpc=%u from=%u to=%u init=0", simt, met, gpcNo, prev.mm, cur.mm );
		if (std::memcmp( cur.vals, prev.vals, sizeof( cur.vals ) ) != 0)
		{
			w.Line( "BPH simt=%.2f met=%.1f gpc=%u tgend=%u iphase=%u pmode=%u fmode=%u islect=%u ovhd=%u rwid=%u lsid=%u egend=%u fcs_p=%u",
				simt, met, gpcNo, cur.vals[0], cur.vals[1], cur.vals[2], cur.vals[3], cur.vals[4], cur.vals[5], cur.vals[6], cur.vals[7], cur.vals[8], cur.vals[9] );
		}
		if (cur.alive != prev.alive || cur.can != prev.can)
			w.Line( "BEV simt=%.2f met=%.1f kind=LOOP_STATE gpc=%u alive=%d can=%d mm=%u", simt, met, gpcNo, cur.alive ? 1 : 0, cur.can ? 1 : 0, cur.mm );
		if (IsAscentMode( cur.mm ) && (cur.mecoCmd != prev.mecoCmd || cur.mecoConfirmed != prev.mecoConfirmed))
			w.Line( "ASC_EVENT simt=%.3f met=%.3f gpc=%u kind=MECO_STATE can=%d cmd=%d confirmed=%d init=0", simt, met, gpcNo, cur.can ? 1 : 0, cur.mecoCmd ? 1 : 0, cur.mecoConfirmed ? 1 : 0 );
		prev = cur;
	}

	inline void RunwayName( const dps::SimpleGPCSystem* g, char* out, size_t size )
	{
		out[0] = '\0';
		if (g == NULL || size < 7) return;
		char id[8] = {0};
		g->ReadCOMPOOL_C( (g->ReadCOMPOOL_IS( SCP_RWID ) == 2) ? SCP_SEC_ID : SCP_PRI_ID, id, 5 );
		size_t n = 0;
		for (; n < 5 && id[n] != '\0' && id[n] != ' ' && n + 1 < size; n++) out[n] = id[n];
		out[n] = '\0';
	}

	/** Raw trajectory display coordinates and PEG outputs at the recorded GPC clock, with validity flags. */
	template <class SinkT> inline void EmitAscentLine( SinkT& w, const dps::SimpleGPCSystem* g, unsigned gpcNo, double simt, double met )
	{
		if (g == NULL || !g->Alive() || !IsAscentMode( g->GetMajorMode() )) return;
		const auto* displays = dynamic_cast<const dps::GNCDisplays*>(g->FindSoftware( "GNCDisplays" ));
		const auto* dap = dynamic_cast<const dps::AscentDAP*>(g->FindSoftware( "AscentDAP" ));
		if (displays == NULL || dap == NULL) return;
		const auto pred = displays->GetAscentPredictionSnapshot();
		const unsigned mm = g->GetMajorMode();
		const double gpcMet = g->IsBFS() ? g->BfsClockSeconds() : met;
		const bool cmd = g->ReadCOMPOOL_IS( SCP_MECO_CMD ) != 0;
		const bool confirmed = g->ReadCOMPOOL_IS( SCP_MECO_CONFIRMED ) != 0;
		const double tgo = dap->GetTimeRemaining();
		const bool tgoValid = mm == 103 && !cmd && !confirmed && dap->HasTimeRemainingEstimate() && std::isfinite( tgo ) && tgo >= 0.0;
		const double unavailable = std::numeric_limits<double>::quiet_NaN();
		w.Line( "ASC simt=%.3f met=%.3f gpc=%u mm=%u clock_met=%.3f can=%d sample_valid=%d history_ready=%d sample_met=%.3f sample_v_fps=%.2f sample_h_ft=%.2f "
			"pred1_horizon_s=%.0f pred1_v_fps=%.2f pred1_h_ft=%.2f pred1_visible=%d pred2_horizon_s=%.0f pred2_v_fps=%.2f pred2_h_ft=%.2f pred2_visible=%d "
			"tgo_valid=%d tgo_s=%.3f tmeco_met=%.3f k_cmd_pct=%u peg_converged=%d fine_count=%d meco_cmd=%d meco_confirmed=%d peg_vgo_fps=%.2f peg_vmiss_fps=%.2f peg_dvs_fps=%.2f cutoff_vi_cmd_fps=%.2f tailoff_pred_fps=%.2f zero_target_vi_fps=%.2f",
			simt, met, gpcNo, mm, gpcMet, g->CanCommandFlight() ? 1 : 0,
			pred.sampleValid ? 1 : 0, pred.historyReady ? 1 : 0, pred.sampleValid ? pred.sampleMET : unavailable,
			pred.sampleValid ? pred.sample.velocityFps : unavailable, pred.sampleValid ? pred.sample.altFt : unavailable,
			pred.markers[0].horizonSeconds, pred.historyReady ? pred.markers[0].position.velocityFps : unavailable,
			pred.historyReady ? pred.markers[0].position.altFt : unavailable, pred.markers[0].visible ? 1 : 0,
			pred.markerCount > 1 ? pred.markers[1].horizonSeconds : 0.0, pred.historyReady && pred.markerCount > 1 ? pred.markers[1].position.velocityFps : unavailable,
			pred.historyReady && pred.markerCount > 1 ? pred.markers[1].position.altFt : unavailable, pred.markerCount > 1 && pred.markers[1].visible ? 1 : 0,
			tgoValid ? 1 : 0, tgoValid ? tgo : unavailable, tgoValid ? gpcMet + tgo : unavailable,
			static_cast<unsigned int>( g->ReadCOMPOOL_IS( SCP_K_CMD ) ), dap->GetPegConverged() ? 1 : 0, dap->GetFineCount() ? 1 : 0,
			cmd ? 1 : 0, confirmed ? 1 : 0, dap->GetPegVgoMagnitude(), dap->GetPegVmissMagnitude(), dap->GetPegDvsMagnitude(), dap->GetTgtSpd() * MPS2FPS,
			dap->GetPredictedTailoffDV() * MPS2FPS, dap->GetTargetZeroThrustSpeed() * MPS2FPS );
	}

	template <class SinkT> inline void EmitLoopLine( SinkT& w, const dps::SimpleGPCSystem* g, unsigned gpcNo, double simt, double met )
	{
		if (g == NULL) return;
		const unsigned mm = g->GetMajorMode();
		const unsigned tgEnd = g->ReadCOMPOOL_IS( SCP_TG_END );
		// Entry/TAEM/A-L UPP update SCP_VI with inertial velocity; SCP_V_I is equivalent airspeed.
		const double inertialFps = (mm == 304 || mm == 305) ? g->ReadCOMPOOL_SS( SCP_VI ) : std::numeric_limits<double>::quiet_NaN();
		char rwy[8];
		RunwayName( g, rwy, sizeof( rwy ) );
		w.Line( "LP simt=%.2f met=%.1f gpc=%u mm=%u alive=%d can=%d newmm=%d lsid=%u rwid=%u ovhd=%u rwy=%s "
			"h_ft=%.1f hdot=%.1f x_ft=%.1f y_ft=%.1f z_ft=%.1f ve=%.1f vi_fps=%.1f veas_fps=%.1f keas=%.2f alfa=%.2f beta=%.2f phi=%.2f hdg=%.2f qbar_psf=%.2f nz=%.3f "
			"alpcmd=%.2f roll_raw=%.2f roll_eff=%.2f phiat=%.2f phial=%.2f nzc=%.3f nzcmd=%.3f trang=%.2f delaz=%.2f "
			"islect=%u egend=%u tgend=%u iphase=%u pmode=%u fmode=%u eow=%.1f xhac=%.1f herr_t=%.1f herr_al=%.1f "
			"fcs_p=%u fcs_r=%u fcs_sb=%u fcs_bf=%u decc=%.2f dac=%.2f drc=%.2f dsbc=%.2f dbfrc=%.2f eloc=%.2f elic=%.2f eric=%.2f eroc=%.2f uxcmd=%d uycmd=%d uzcmd=%d",
			simt, met, gpcNo, mm, g->Alive() ? 1 : 0, g->CanCommandFlight() ? 1 : 0,
			static_cast<int>( static_cast<short>( g->ReadCOMPOOL_IS( SCP_NEW_MM ) ) ),
			g->ReadCOMPOOL_IS( SCP_LSID ), g->ReadCOMPOOL_IS( SCP_RWID ), g->ReadCOMPOOL_IS( SCP_OVHD ), rwy,
			g->ReadCOMPOOL_SD( SCP_H ), g->ReadCOMPOOL_SS( SCP_HDOT ), g->ReadCOMPOOL_SS( SCP_X ), g->ReadCOMPOOL_SS( SCP_Y ), g->ReadCOMPOOL_SS( SCP_Z ),
			g->ReadCOMPOOL_SS( SCP_VE ), inertialFps, g->ReadCOMPOOL_SS( SCP_V_I ), g->ReadCOMPOOL_SS( SCP_KEAS ), g->ReadCOMPOOL_SS( SCP_ALPHA ),
			g->ReadCOMPOOL_SS( SCP_BETA ), g->ReadCOMPOOL_SS( SCP_PHI ), g->ReadCOMPOOL_SS( SCP_HDG ), g->ReadCOMPOOL_SS( SCP_QBAR ), g->ReadCOMPOOL_SS( SCP_NZ ),
			g->ReadCOMPOOL_SS( SCP_ALPCMD ), g->ReadCOMPOOL_SS( SCP_ROLLCMD ), RollEff( g ), g->ReadCOMPOOL_SS( SCP_PHIC_AT ), g->ReadCOMPOOL_SS( SCP_PHIC_AL ),
			g->ReadCOMPOOL_SS( SCP_NZC ), g->ReadCOMPOOL_SS( SCP_NZ_CMD ), g->ReadCOMPOOL_SS( SCP_TRANG ), g->ReadCOMPOOL_SS( SCP_DELAZ ) * 57.295779513,
			g->ReadCOMPOOL_IS( SCP_ISLECT ), g->ReadCOMPOOL_IS( SCP_EG_END ), tgEnd, g->ReadCOMPOOL_IS( SCP_IPHASE ), g->ReadCOMPOOL_IS( SCP_PMODE ), g->ReadCOMPOOL_IS( SCP_FMODE ),
			g->ReadCOMPOOL_SS( SCP_EOW ), g->ReadCOMPOOL_SS( SCP_XHAC ), g->ReadCOMPOOL_SS( SCP_HERROR ), g->ReadCOMPOOL_SS( SCP_HERR ),
			g->ReadCOMPOOL_IS( SCP_AEROJET_FCS_PITCH ), g->ReadCOMPOOL_IS( SCP_AEROJET_FCS_ROLL ), g->ReadCOMPOOL_IS( SCP_AEROJET_FCS_SB ), g->ReadCOMPOOL_IS( SCP_AEROJET_FCS_BF ),
			g->ReadCOMPOOL_SS( SCP_DECC ), g->ReadCOMPOOL_SS( SCP_DAC ), g->ReadCOMPOOL_SS( SCP_DRC ), g->ReadCOMPOOL_SS( SCP_DSBC ), g->ReadCOMPOOL_SS( SCP_DBFRC ),
			g->ReadCOMPOOL_SS( SCP_ELOC ), g->ReadCOMPOOL_SS( SCP_ELIC ), g->ReadCOMPOOL_SS( SCP_ERIC ), g->ReadCOMPOOL_SS( SCP_EROC ),
			static_cast<int>( static_cast<short>( g->ReadCOMPOOL_IS( SCP_UXCMD ) ) ),
			static_cast<int>( static_cast<short>( g->ReadCOMPOOL_IS( SCP_UYCMD ) ) ),
			static_cast<int>( static_cast<short>( g->ReadCOMPOOL_IS( SCP_UZCMD ) ) ) );
	}

	/** Emits edge events and periodic side-by-side loop telemetry. Call from Atlantis::LogFlightData every PostStep after subsystems stepped. */
	template <class SinkT> inline void Log( SinkT& w, double simt, double met, double acc, dps::SimpleGPCSystem* pass, dps::SimpleGPCSystem* bfs, const dps::GPCHardware* hw, const TruthFrame& tr, DiagState& st )
	{
		dps::SimpleGPCSystem* active = ActiveLoop( pass, bfs );
		LoopSnapshot curP, curB;
		SnapshotLoop( pass, curP );
		SnapshotLoop( bfs, curB );
		EmitLoopEvents( w, simt, met, 1, curP, st.p );
		EmitLoopEvents( w, simt, met, 5, curB, st.b );

		const int canP = (pass != NULL && pass->CanCommandFlight()) ? 1 : 0;
		const int canB = (bfs != NULL && bfs->CanCommandFlight()) ? 1 : 0;
		const bool bfsEng = (hw != NULL) && hw->BFSEngaged();
		const bool tracking = (bfs != NULL) && bfs->BfsTracking();
		if (!st.authInit || canP != st.prevCanP || canB != st.prevCanB || bfsEng != st.prevEngaged || tracking != st.prevTracking)
		{
			w.Line( "BEV simt=%.2f met=%.1f kind=AUTH can_p=%d can_b=%d eng=%d trk=%d active_gpc=%u",
				simt, met, canP, canB, bfsEng ? 1 : 0, tracking ? 1 : 0,
				(active == bfs && bfs != NULL) ? 5u : 1u );
			st.authInit = true; st.prevCanP = canP; st.prevCanB = canB;
			st.prevEngaged = bfsEng;
			st.prevTracking = tracking;
		}

		if (tr.ssmeLevelsValid)
		{
			const bool powered = tr.ssmeLevels[0] > 0.001 || tr.ssmeLevels[1] > 0.001 || tr.ssmeLevels[2] > 0.001;
			if (st.ssmeWasPowered && !powered)
				w.Line( "ASC_EVENT simt=%.3f met=%.3f kind=SSME_ZERO levels_pct=%.4f,%.4f,%.4f", simt, met, tr.ssmeLevels[0], tr.ssmeLevels[1], tr.ssmeLevels[2] );
			st.ssmeWasPowered = powered;
		}
		if (!PeriodicDue( simt, acc, st ) && !tr.ascForced) return;
		st.lastTickSimt = simt;

		w.Line( "SYS simt=%.2f met=%.1f acc=%.1f active_gpc=%u eng=%d trk=%d can_p=%d can_b=%d out1=%d out5=%d run1=%d run5=%d mode1=%d mode5=%d "
			"mm_p=%u mm_b=%u bfs_rd=%llu bfs_wr=%llu pass_wr=%llu",
			simt, met, acc, (active == bfs && bfs != NULL) ? 5u : 1u, bfsEng ? 1 : 0, tracking ? 1 : 0, canP, canB,
			(hw != NULL && hw->OutputEnabled( 1 )) ? 1 : 0, (hw != NULL && hw->OutputEnabled( 5 )) ? 1 : 0,
			(hw != NULL && hw->Running( 1 )) ? 1 : 0, (hw != NULL && hw->Running( 5 )) ? 1 : 0,
			(hw != NULL) ? hw->ModeSwitchPosition( 1 ) : 2, (hw != NULL) ? hw->ModeSwitchPosition( 5 ) : 2,
			(pass != NULL) ? pass->GetMajorMode() : 0, (bfs != NULL) ? bfs->GetMajorMode() : 0,
			static_cast<unsigned long long>( bfs != NULL ? bfs->BfsOwnBusReadCount() : 0ULL ),
			static_cast<unsigned long long>( bfs != NULL ? bfs->BusWriteCommandCount() : 0ULL ),
			static_cast<unsigned long long>( pass != NULL ? pass->BusWriteCommandCount() : 0ULL ) );

		EmitLoopLine( w, pass, 1, simt, met );
		EmitLoopLine( w, bfs, 5, simt, met );
		EmitAscentLine( w, pass, 1, simt, met );
		EmitAscentLine( w, bfs, 5, simt, met );
		if (tr.ascValid)
			w.Line( "ASC_TRUTH simt=%.3f met=%.3f mm=%u vi_fps=%.2f vrel_fps=%.2f alt_ft=%.2f radius_m=%.2f radial_rate_mps=%.3f fpa_deg=%.5f mass_kg=%.2f "
				"apsides_valid=%d apo_m=%.2f per_m=%.2f ssme_valid=%d ssme_thrust_n=%.1f ssme_levels_pct=%.4f,%.4f,%.4f",
				simt, met, active ? active->GetMajorMode() : 0u, tr.ascViFps, tr.ascVrelFps, tr.altM * MPS2FPS, tr.ascRadiusM, tr.ascRadialRateMs, tr.ascFpaDeg, tr.massKg,
				tr.apsidesValid ? 1 : 0, tr.apoM, tr.perM, tr.ssmeLevelsValid ? 1 : 0, tr.ssmeThrustN, tr.ssmeLevels[0], tr.ssmeLevels[1], tr.ssmeLevels[2] );

		w.Line( "TRUTH simt=%.2f met=%.1f lat=%.5f lon=%.5f alt=%.1f hdg=%.2f pitch=%.2f bank=%.2f aoa=%.2f mach=%.3f q_pa=%.1f tas=%.2f gs=%.2f hdot=%.2f load=%.3f mass=%.0f "
			"wp=%.3f wq=%.3f wr=%.3f elv=%.2f,%.2f,%.2f,%.2f rud=%.2f sb=%.2f bf=%.2f bus_cmd=%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f thr_cmd=%.2f,%.2f,%.2f,%.2f rcs_open=%d rcs_kg=%.1f",
			simt, met, tr.latDeg, tr.lonDeg, tr.altM, tr.hdgDeg, tr.pitchDeg, tr.bankDeg, tr.aoaDeg, tr.mach, tr.qPa, tr.tasMs, tr.gsMs, tr.hdotMs, tr.load, tr.massKg,
			tr.ratePitchDps, tr.rateYawDps, tr.rateRollDps, tr.elvLob, tr.elvLib, tr.elvRib, tr.elvRob, tr.rud, tr.sb, tr.bf,
			tr.busCmd[0], tr.busCmd[1], tr.busCmd[2], tr.busCmd[3], tr.busCmd[4], tr.busCmd[5], tr.busCmd[6],
			tr.thrCmd[0], tr.thrCmd[1], tr.thrCmd[2], tr.thrCmd[3], tr.rcsOpen, tr.rcsPropKg );
	}
}

#endif// _FLIGHTDATADIAG_H_
