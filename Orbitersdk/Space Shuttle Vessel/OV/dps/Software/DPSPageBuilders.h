/****************************************************************************
  This file is part of Space Shuttle Vessel

  Pure layout builders for Stage 2.5 DPS system pages: fill a PageGrid from real model
  state (no invented sensor values), painted by the page wrappers and testable offline

  Space Shuttle Vessel is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.
****************************************************************************/
#ifndef _DPS_PAGE_BUILDERS_H_
#define _DPS_PAGE_BUILDERS_H_

#include "PageGrid.h"
#include "../GPCHardware.h"
#include "../SimpleGPCSystem.h"
#include "../SimpleShuttleBus.h"
#include "../IDP.h"
#include "../../EPSModel.h"
#include "../../WSB.h"
#include "../../APU.h"
#include "../../RCSJets.h"
#include "COMPOOL.h"
#include <cstdio>

namespace dps
{
	namespace dpspages
	{
		/** CNTL 1..3 block of SM SYS SUMM 1 (DISP 78): 3 pair-group columns AB/BC/CA and 3 rows CNTL 1..3
		 *  from the real solved EPS control bus voltages; '*' in the left cell when below the 24.5 V SM ALERT threshold. */
		inline void BuildSmSumm1Cntl( PageGrid& g, const epsmodel::Eps& m )
		{
			char buf[16];
			for (int k = 0; k < 3; k++)
			{
				const int x = 34 + (5 * k);
				for (int r = 0; r < 3; r++)
				{
					const double cn = m.ControlBusVoltage( (3 * k) + r );
					sprintf_s( buf, sizeof( buf ), "%4.1f", cn );
					g.Put( x, 8 + r, buf );
					if (cn < epsmodel::CNTL_SM_ALERT) g.Put( x - 1, 8 + r, "*" );
				}
			}
		}

		/** GNC SYS SUMM 1 GPC status row: unit needs a fail indication (not processing software or self-fail CAM diagonal lit). */
		inline bool GpcDownOnSumm( const GPCHardware* hw, int unitNo )
		{
			return (hw != NULL) && ((unitNo < 1) || (unitNo > 5) || !hw->Running( unitNo ) || hw->DiagonalLit( unitNo ));
		}

		/** DISP 6 GPC/BUS STATUS in the 51 x 26 DEU grid: 5 GPC status, FC/PL bus status, port modes, MMU status, BFS and IDP status,
		 *  and the driving GPC's MDM FF/FA commfault words. Sources: GPCHardware, SimpleShuttleBus, IDP, COMPOOL commfault words. */
		inline void BuildDisp6( PageGrid& g, const GPCHardware* hw, const SimpleShuttleBus* bus, const SimpleGPCSystem* bfs,
			const SimpleGPCSystem* gpc, IDP* const idps[4] )
		{
			char buf[16];
			// GPC 1..5 status (COM 2.6: GPC MODE displays only RUN or HALT)
			g.Put( 0, 2, "GPC" );
			g.Put( 0, 3, "PWR" );
			g.Put( 0, 4, "MODE" );
			g.Put( 0, 5, "OUT" );
			g.Put( 0, 6, "VOTES" );
			for (int u = 1; u <= 5; u++)
			{
				const int x = 7 + (5 * (u - 1));
				sprintf_s( buf, sizeof( buf ), "%d", u );
				g.Put( x, 2, buf );
				if (hw == NULL) { g.Put( x, 3, "--" ); g.Put( x, 4, "----" ); continue; }
				g.Put( x, 3, hw->Powered( u ) ? "ON" : "--" );
				g.Put( x, 4, hw->Running( u ) ? "RUN" : "HALT" );
				g.Put( x, 5, hw->OutputEnabled( u ) ? "EN" : "--" );
				if (u <= 4)
				{
					sprintf_s( buf, sizeof( buf ), "%d", hw->VotesAgainst( u ) );
					g.Put( x, 6, buf );
				}
				else g.Put( x, 6, "-" );// BFS has no fail votes enabled (COM 2.6)
			}

			// FC1..FC8 bus status (OK vs FL comm/bus failure)
			g.Put( 0, 8, "FC" );
			g.Put( 0, 9, "FC STS" );
			for (unsigned int b = 1; b <= 8; b++)
			{
				const int x = 7 + (4 * static_cast<int>(b - 1));
				sprintf_s( buf, sizeof( buf ), "%u", b );
				g.Put( x, 8, buf );
				g.Put( x, 9, bus == NULL ? "--" : (bus->IsBusFailed( b ) ? "FL" : "OK") );
			}
			// PL1 and PL2 bus status on the same row as MMU 1/2 status
			g.Put( 0, 10, "PL1" );
			g.Put( 5, 10, bus == NULL ? "--" : (bus->IsBusFailed( 9 ) ? "FL" : "OK") );
			g.Put( 11, 10, "PL2" );
			g.Put( 16, 10, bus == NULL ? "--" : (bus->IsBusFailed( 10 ) ? "FL" : "OK") );
			g.Put( 22, 10, "MMU1" );
			g.Put( 27, 10, (hw != NULL) ? (hw->MMUDataBusFailed( 1 ) ? "FLT" : (hw->MMUReady( 1 ) ? "RDY" : "BSY")) : "--" );
			g.Put( 34, 10, "MMU2" );
			g.Put( 39, 10, (hw != NULL) ? (hw->MMUDataBusFailed( 2 ) ? "FLT" : (hw->MMUReady( 2 ) ? "RDY" : "BSY")) : "--" );

			// String port select: P = primary port, S = secondary (port moded)
			g.Put( 0, 12, "PORT" );
			g.Put( 0, 13, "SEL" );
			for (unsigned int u = 1; u <= 4; u++)
			{
				const int x = 7 + (4 * static_cast<int>(u - 1));
				sprintf_s( buf, sizeof( buf ), "%u", u );
				g.Put( x, 12, buf );
				g.Put( x, 13, bus == NULL ? "-" : (bus->IsPortModed( u ) ? "S" : "P") );
			}

			// BFS state and BFS MM
			g.Put( 0, 15, "BFS" );
			if (hw != NULL && hw->BFSEngaged()) g.Put( 6, 15, "ENG" );
			else if (bfs != NULL && bfs->BfsTracking()) g.Put( 6, 15, "TRK" );
			else if (bfs != NULL && bfs->Alive()) g.Put( 6, 15, "ON" );
			else g.Put( 6, 15, "OFF" );
			if (bfs != NULL)
			{
				sprintf_s( buf, sizeof( buf ), "MM %03d", static_cast<int>(bfs->GetMajorMode()) );
				g.Put( 14, 15, buf );
			}

			// IDP 1..4 power
			g.Put( 0, 17, "IDP" );
			g.Put( 0, 18, "PWR" );
			g.Put( 0, 19, "GPC" );
			for (int i = 0; i < 4; i++)
			{
				const int x = 7 + (4 * i);
				sprintf_s( buf, sizeof( buf ), "%d", i + 1 );
				g.Put( x, 17, buf );
				g.Put( x, 18, (idps != NULL && idps[i] != NULL && idps[i]->IsPowered()) ? "ON" : "--" );
				const auto* driver = (idps != NULL && idps[i] != NULL && idps[i]->IsPowered()) ? idps[i]->GetGPC() : NULL;
				if (driver != NULL)
				{
					sprintf_s( buf, sizeof( buf ), "%d", driver->GetPhysicalID() );
					g.Put( x, 19, buf );
				}
			}

			// MDM FF / FA commfault words of this GPC (same source as DISP 18 down arrows)
			g.Put( 0, 20, "MDM FF" );
			g.Put( 0, 21, "MDM FA" );
			const unsigned int w1 = (gpc != NULL) ? gpc->ReadCOMPOOL_ID( SCP_COMMFAULT_WORD_1 ) : 0u;
			for (int m = 0; m < 4; m++)
			{
				const int x = 9 + (5 * m);
				g.Put( x, 20, gpc == NULL ? "--" : ((w1 & (0x1u << m)) ? "FL" : "OK") );
				g.Put( x, 21, gpc == NULL ? "--" : ((w1 & (0x1000u << m)) ? "FL" : "OK") );
			}
		}

		/** BFS GNC SYS SUMM 2 (DISP 19), OMS/RCS telemetry supported by the model.
		 * The sim stores fuel and oxidizer together in a fixed mixture; both percentages are derived from that resource.
		 * Pressures, temperatures, separate liquid levels and OMS engine valve positions are not available. */
		inline void BuildBfsDisp19Telemetry( PageGrid& g, const double qty[5], uint64_t failedJets, const int valveTalkbacks[3][5] )
		{
			char buf[8];
			for (int pod = 0; pod < 2; pod++)
			{
				if (!(qty[pod] >= 0.0)) continue;
				sprintf_s( buf, sizeof( buf ), "%3.0f", qty[pod] );
				g.Put( 13 + (6 * pod), 3, buf );
				g.Put( 13 + (6 * pod), 4, buf );
			}
			const int qtyX[3] = {10, 10, 34};
			const int qtyY[3] = {10, 18, 18};
			for (int pod = 0; pod < 3; pod++)
			{
				if (qty[pod + 2] >= 0.0)
				{
					sprintf_s( buf, sizeof( buf ), "%3.0f", qty[pod + 2] );
					g.Put( qtyX[pod], qtyY[pod], buf );
					g.Put( qtyX[pod] + 5, qtyY[pod], buf );
				}
				for (int manifold = 0; manifold < 5; manifold++)
				{
					const int row = qtyY[pod] + 1 + manifold;
					for (int j = 0; j < rcsjets::COUNT; j++)
					{
						const auto& jet = rcsjets::Jets()[j];
						if ((jet.tank == pod) && (jet.name[1] == ('1' + manifold)) && (failedJets & rcsjets::Bit( j )))
						{
							g.Put( qtyX[pod] + 10, row, "OFF" );// simulated failed-off jet
							break;
						}
					}
					if (valveTalkbacks[pod][manifold] >= 0)
						g.Put( qtyX[pod] + 14, row, valveTalkbacks[pod][manifold] == 1 ? "OP" : "CL" );
				}
			}
		}

		/** SM SYS SUMM 2 (DISP 79) after COM usa007587_051r1 in body rows 2..16 (never rows 24/25 = fault/scratchpad lines!).
		 *  CRYO and HTR labels on left top: PRSD tank pressure model is NOT implemented (PRSD O2press/H2press are 0 placeholders), so H2/O2 PRESS
		 *  values are deliberately BLANK (unavailable telemetry, not fake 0 psi). Real values only:
		 *  APU INJ (injector temp F), SPEED %, FUEL QTY (% of tank mass); HYD PRESS (main hydraulic pressure psi), ACUM P (accumulator psi),
		 *  RSVR T (hydraulic fluid temp F), QTY (reservoir %), H2O QTY (boiler water %). EGT/EGT backup/lube oil/GG bed values stay blank. */
		inline void BuildSmSumm2( PageGrid& g, const WSB* const wsbs[3], const APU* const apus[3] )
		{
			char buf[24], nbuf[4];
			// CRYO left block (labels and tank numbers; pressures unavailable until PRSD tank pressure model -> blank values)
			g.Put( 0, 2, "CRYO TK" );
			for (int t = 0; t < 5; t++)
			{
				sprintf_s( nbuf, sizeof( nbuf ), "%d", t + 1 );
				g.Put( 12 + (5 * t), 2, nbuf );
			}
			g.Put( 36, 2, "MANF" );
			g.Put( 0, 3, "H2 PRESS" );// values intentionally blank: PRSD tank pressure not modeled yet
			g.Put( 0, 4, "O2 PRESS" );// values intentionally blank
			g.Put( 0, 5, "HTR T1" );
			g.Put( 3, 6, "T2" );

			// APU bottom-left (rows 8..16)
			g.Put( 0, 8, "APU" );
			for (int k = 0; k < 3; k++)
			{
				sprintf_s( nbuf, sizeof( nbuf ), "%d", k + 1 );
				g.Put( 12 + (5 * k), 8, nbuf );// above rightmost digit of %4.0f at 9+5k
			}
			g.Put( 0, 9, "TEMP EGT" );
			g.Put( 0, 10, "B/U EGT" );
			g.Put( 0, 11, "OIL IN" );
			g.Put( 3, 12, "OUT" );
			g.Put( 0, 13, "GG BED" );
			g.Put( 0, 14, "INJ" );
			g.Put( 0, 15, "SPEED %" );
			g.Put( 0, 16, "FUEL QTY" );
			for (int k = 0; k < 3; k++)
			{
				const APU* a = (apus != NULL) ? apus[k] : NULL;
				if (a == NULL) continue;
				sprintf_s( buf, sizeof( buf ), "%4.0f", a->GetInjectorTemperature() );
				g.Put( 9 + (5 * k), 14, buf );
				sprintf_s( buf, sizeof( buf ), "%4.0f", a->GetAPUSpeed() );
				g.Put( 9 + (5 * k), 15, buf );
				const double fuelPct = (a->GetFuelLevel() / APU_FUEL_TANK_MASS) * 100.0;
				sprintf_s( buf, sizeof( buf ), "%4.0f", fuelPct );
				g.Put( 9 + (5 * k), 16, buf );
			}

			// HYD bottom-right (labels at col 25..33, %4.0f values at 36+5k -> cols 36..49, header numbers above rightmost digits at 39+5k)
			g.Put( 25, 8, "HYD" );
			for (int k = 0; k < 3; k++)
			{
				sprintf_s( nbuf, sizeof( nbuf ), "%d", k + 1 );
				g.Put( 39 + (5 * k), 8, nbuf );
			}
			g.Put( 25, 9, "PRESS" );
			g.Put( 25, 10, "ACUM P" );
			g.Put( 25, 11, "RSVR T" );
			g.Put( 25, 12, "QTY" );
			g.Put( 25, 13, "H2O QTY" );
			g.Put( 25, 14, "BYP VLV" );
			for (int k = 0; k < 3; k++)
			{
				const WSB* w = (wsbs != NULL) ? wsbs[k] : NULL;
				const APU* a = (apus != NULL) ? apus[k] : NULL;
				if (w != NULL)
				{
					sprintf_s( buf, sizeof( buf ), "%4.0f", w->GetAccumulatorPressurePsi() );
					g.Put( 36 + (5 * k), 10, buf );
					sprintf_s( buf, sizeof( buf ), "%4.0f", w->GetHydraulicFluidTemperature() );
					g.Put( 36 + (5 * k), 11, buf );
					sprintf_s( buf, sizeof( buf ), "%4.0f", 100.0 * w->GetHydraulicQuantity() );
					g.Put( 36 + (5 * k), 12, buf );
					sprintf_s( buf, sizeof( buf ), "%4.0f", 100.0 * w->GetWater() / hydmodel::WATER_TANK );
					g.Put( 36 + (5 * k), 13, buf );
				}
				if (a != NULL)
				{
					sprintf_s( buf, sizeof( buf ), "%4.0f", a->GetHydraulicPressure() );
					g.Put( 36 + (5 * k), 9, buf );
				}
			}
		}

		/** SM HYD THERMAL (DISP 87) after COM usa007587_068r1: body rows 2..23 ONLY (row 24 is the red fault line, row 25 scratchpad).
		 *  Real modeled values:
		 *  - CIRC PMP P (first row): circulation pump loop pressure [psi] from HydModel state (rises toward ~64 psi when pump runs, decays to 0 stopped);
		 *  - PMP BDY T: APU hydraulic pump body temperature [F] (APU GetPumpTemperature); RSVR T: hydraulic fluid temperature [F] (WSB);
		 *  - ACCUM P: hydraulic accumulator pressure [psi] (HydModel accumulator state, repressurized by GPC program below 1960 psi).
		 *  Second CIRC PMP P sensor row, HX IN/OUT separate taps, LINE TEMPS zone sensors, SW VLV and tire pressures are NOT modeled in the
		 *  current hydraulic model -> labels are drawn and value cells left BLANK (never filled with constant fake operating values). */
		inline void BuildDisp87( PageGrid& g, const APU* const apus[3], const WSB* const wsbs[3] )
		{
			char buf[24], nbuf[4];
			g.Put( 0, 2, "HYD" );
			for (int k = 0; k < 3; k++)
			{
				sprintf_s( nbuf, sizeof( nbuf ), "%d", k + 1 );
				g.Put( 14 + (5 * k), 2, nbuf );// above rightmost of %4.0f at 11+5k and %+ sign fields at 12+5k
			}
			const char* const rowLabels[6] = { "CIRC PMP P", "CIRC PMP P", "PMP BDY T", "RSVR T", "ACCUM P", "HX IN T" };
			for (int r = 0; r < 6; r++) g.Put( 0, 3 + r, rowLabels[r] );
			g.Put( 3, 9, "OUT" );
			// right CIRC PUMP CONTROL / LINE TEMPS labels (values blank: per-zone line temperature sensors not modeled)
			g.Put( 26, 2, "CIRC PUMP CONTROL" );
			g.Put( 26, 3, "LINE TEMPS" );
			for (int k = 0; k < 3; k++)
			{
				sprintf_s( nbuf, sizeof( nbuf ), "%d", k + 1 );
				g.Put( 38 + (5 * k), 3, nbuf );
			}
			const char* const ltLabels[15] = {
				"ELEVON LOB", "ELEVON LIB", "ELEVON RIB", "ELEVON ROB", "RD/SB PDU", "FUS", "BDYFLP PDU", "FUS",
				"L BRK WHL", "R BRK WHL", "NG UPLK", "MFUS 1", "MFUS 2", "MG L UPLK", "MG R UPLK"
			};
			for (int i = 0; i < 15; i++) g.Put( 26, 4 + i, ltLabels[i] );
			// left SW VLV labels (values blank: switch valve position/pressure telemetry not modeled); stays within row 19 < 24
			g.Put( 0, 11, "SW VLV" );
			g.Put( 12, 11, "PR S1 S2" );
			const char* const svLabels[5] = { "ELEV L OB", "IB", "R IB", "OB", "RUD/SPDBK" };
			for (int i = 0; i < 5; i++) g.Put( (i == 1 || i == 3) ? 4 : 0, 12 + i, svLabels[i] );

			for (int k = 0; k < 3; k++)
			{
				const APU* a = (apus != NULL) ? apus[k] : NULL;
				const WSB* w = (wsbs != NULL) ? wsbs[k] : NULL;
				const int xp = 11 + (5 * k);// pressure %4.0f at 11..14+5k
				const int xt = 12 + (5 * k);// %+d style +61 at 12..14+5k
				if (w != NULL)
				{
					sprintf_s( buf, sizeof( buf ), "%4.0f", w->GetCircPumpPressurePsi() );
					g.Put( xp, 3, buf );
					sprintf_s( buf, sizeof( buf ), "%4.0f", w->GetHydraulicFluidTemperature() );
					char tbuf[12];
					sprintf_s( tbuf, sizeof( tbuf ), "+%.0f", w->GetHydraulicFluidTemperature() );
					g.Put( xt, 6, tbuf );
					sprintf_s( buf, sizeof( buf ), "%4.0f", w->GetAccumulatorPressurePsi() );
					g.Put( xp, 7, buf );
				}
				if (a != NULL)
				{
					char tbuf[12];
					sprintf_s( tbuf, sizeof( tbuf ), "+%.0f", a->GetPumpTemperature() );
					g.Put( xt, 5, tbuf );
				}
			}
		}
	}
}

#endif// _DPS_PAGE_BUILDERS_H_
