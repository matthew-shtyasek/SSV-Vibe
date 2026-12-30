// Independent FlightDataLog diagnostics for both GNC loops (PASS on GPC 1 and BFS on GPC 5).
// Logs loop states side by side, active control source, navigation and landing targets, guidance parameters,
// surface and RCS commands and actual response, mode/phase transitions and BFS ENGAGE, even after PASS stops.
#ifndef _FLIGHTDATADIAG_H_
#define _FLIGHTDATADIAG_H_

#include "FlightLog.h"
#include "dps/SimpleGPCSystem.h"
#include "dps/GPCHardware.h"
#include "dps/Software/COMPOOL.h"
#include <cstring>

namespace flightdiag
{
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
	};

	struct LoopSnapshot
	{
		bool valid = false;
		unsigned mm = 0;
		unsigned short vals[10] = {};// tgend, iphase, pmode, fmode, islect, ovhd, rwid, lsid, egend, fcs_p
		bool alive = false, can = false, trk = false;
	};

	struct DiagState
	{
		LoopSnapshot p, b;
		unsigned navMm = 0xFFFFFFFFu;
		double lastTickSimt = -1.0e9;
		bool authInit = false;
		int prevCanP = 0, prevCanB = 0;
	};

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
	}

	template <class SinkT> inline void EmitLoopEvents( SinkT& w, double simt, double met, unsigned gpcNo, const LoopSnapshot& cur, LoopSnapshot& prev )
	{
		if (!cur.valid) return;
		if (!prev.valid)
		{
			w.Line( "LMM simt=%.2f met=%.1f gpc=%u from=0 to=%u init=1", simt, met, gpcNo, cur.mm );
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

	template <class SinkT> inline void EmitLoopLine( SinkT& w, const dps::SimpleGPCSystem* g, unsigned gpcNo, double simt, double met )
	{
		if (g == NULL) return;
		const unsigned mm = g->GetMajorMode();
		const unsigned tgEnd = g->ReadCOMPOOL_IS( SCP_TG_END );
		char rwy[8];
		RunwayName( g, rwy, sizeof( rwy ) );
		w.Line( "LP simt=%.2f met=%.1f gpc=%u mm=%u alive=%d can=%d newmm=%d lsid=%u rwid=%u ovhd=%u rwy=%s "
			"h_ft=%.1f hdot=%.1f x_ft=%.1f y_ft=%.1f z_ft=%.1f ve=%.1f vi=%.1f keas=%.2f alfa=%.2f beta=%.2f phi=%.2f hdg=%.2f qbar_psf=%.2f nz=%.3f "
			"alpcmd=%.2f roll_raw=%.2f roll_eff=%.2f phiat=%.2f phial=%.2f nzc=%.3f nzcmd=%.3f trang=%.2f delaz=%.2f "
			"islect=%u egend=%u tgend=%u iphase=%u pmode=%u fmode=%u eow=%.1f xhac=%.1f herr_t=%.1f herr_al=%.1f "
			"fcs_p=%u fcs_r=%u fcs_sb=%u fcs_bf=%u decc=%.2f dac=%.2f drc=%.2f dsbc=%.2f dbfrc=%.2f eloc=%.2f elic=%.2f eric=%.2f eroc=%.2f uxcmd=%d uycmd=%d uzcmd=%d",
			simt, met, gpcNo, mm, g->Alive() ? 1 : 0, g->CanCommandFlight() ? 1 : 0,
			static_cast<int>( static_cast<short>( g->ReadCOMPOOL_IS( SCP_NEW_MM ) ) ),
			g->ReadCOMPOOL_IS( SCP_LSID ), g->ReadCOMPOOL_IS( SCP_RWID ), g->ReadCOMPOOL_IS( SCP_OVHD ), rwy,
			g->ReadCOMPOOL_SD( SCP_H ), g->ReadCOMPOOL_SS( SCP_HDOT ), g->ReadCOMPOOL_SS( SCP_X ), g->ReadCOMPOOL_SS( SCP_Y ), g->ReadCOMPOOL_SS( SCP_Z ),
			g->ReadCOMPOOL_SS( SCP_VE ), g->ReadCOMPOOL_SS( SCP_V_I ), g->ReadCOMPOOL_SS( SCP_KEAS ), g->ReadCOMPOOL_SS( SCP_ALPHA ),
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
		if (!st.authInit || canP != st.prevCanP || canB != st.prevCanB)
		{
			w.Line( "BEV simt=%.2f met=%.1f kind=AUTH can_p=%d can_b=%d eng=%d trk=%d active_gpc=%u",
				simt, met, canP, canB, (hw != NULL && hw->BFSEngaged()) ? 1 : 0, (bfs != NULL && bfs->BfsTracking()) ? 1 : 0,
				(active == bfs && bfs != NULL) ? 5u : 1u );
			st.authInit = true; st.prevCanP = canP; st.prevCanB = canB;
		}

		const double interval = (acc > 10.0) ? (acc * 0.05) : 0.5;// 0.5 sim-s at x1; bounded real-time write rate at high warp (never 30 s blind spots)
		if ((simt - st.lastTickSimt) < interval && st.lastTickSimt >= 0.0) return;
		st.lastTickSimt = simt;

		const bool bfsEng = (hw != NULL) && hw->BFSEngaged();
		w.Line( "SYS simt=%.2f met=%.1f acc=%.1f active_gpc=%u eng=%d trk=%d can_p=%d can_b=%d out1=%d out5=%d run1=%d run5=%d mode1=%d mode5=%d "
			"mm_p=%u mm_b=%u bfs_rd=%llu bfs_wr=%llu pass_wr=%llu",
			simt, met, acc, (active == bfs && bfs != NULL) ? 5u : 1u, bfsEng ? 1 : 0, (bfs != NULL && bfs->BfsTracking()) ? 1 : 0, canP, canB,
			(hw != NULL && hw->OutputEnabled( 1 )) ? 1 : 0, (hw != NULL && hw->OutputEnabled( 5 )) ? 1 : 0,
			(hw != NULL && hw->Running( 1 )) ? 1 : 0, (hw != NULL && hw->Running( 5 )) ? 1 : 0,
			(hw != NULL) ? hw->ModeSwitchPosition( 1 ) : 2, (hw != NULL) ? hw->ModeSwitchPosition( 5 ) : 2,
			(pass != NULL) ? pass->GetMajorMode() : 0, (bfs != NULL) ? bfs->GetMajorMode() : 0,
			static_cast<unsigned long long>( bfs != NULL ? bfs->BfsOwnBusReadCount() : 0ULL ),
			static_cast<unsigned long long>( bfs != NULL ? bfs->BusWriteCommandCount() : 0ULL ),
			static_cast<unsigned long long>( pass != NULL ? pass->BusWriteCommandCount() : 0ULL ) );

		EmitLoopLine( w, pass, 1, simt, met );
		EmitLoopLine( w, bfs, 5, simt, met );

		w.Line( "TRUTH simt=%.2f met=%.1f lat=%.5f lon=%.5f alt=%.1f hdg=%.2f pitch=%.2f bank=%.2f aoa=%.2f mach=%.3f q_pa=%.1f tas=%.2f gs=%.2f hdot=%.2f load=%.3f mass=%.0f "
			"wp=%.3f wq=%.3f wr=%.3f elv=%.2f,%.2f,%.2f,%.2f rud=%.2f sb=%.2f bf=%.2f bus_cmd=%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f thr_cmd=%.2f,%.2f,%.2f,%.2f rcs_open=%d rcs_kg=%.1f",
			simt, met, tr.latDeg, tr.lonDeg, tr.altM, tr.hdgDeg, tr.pitchDeg, tr.bankDeg, tr.aoaDeg, tr.mach, tr.qPa, tr.tasMs, tr.gsMs, tr.hdotMs, tr.load, tr.massKg,
			tr.ratePitchDps, tr.rateYawDps, tr.rateRollDps, tr.elvLob, tr.elvLib, tr.elvRib, tr.elvRob, tr.rud, tr.sb, tr.bf,
			tr.busCmd[0], tr.busCmd[1], tr.busCmd[2], tr.busCmd[3], tr.busCmd[4], tr.busCmd[5], tr.busCmd[6],
			tr.thrCmd[0], tr.thrCmd[1], tr.thrCmd[2], tr.thrCmd[3], tr.rcsOpen, tr.rcsPropKg );
	}
}

#endif// _FLIGHTDATADIAG_H_
