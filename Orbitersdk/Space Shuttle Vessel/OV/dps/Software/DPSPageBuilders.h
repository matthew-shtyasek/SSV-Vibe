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
#include "../../eps/PRSD.h"
#include "../../APU.h"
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
				const bool fl = (bus != NULL) && bus->IsBusFailed( b );
				g.Put( x, 9, fl ? "FL" : "OK" );
			}
			// PL1 and PL2 bus status on the same row as MMU 1/2 status
			g.Put( 0, 10, "PL1" );
			g.Put( 5, 10, ((bus != NULL) && bus->IsBusFailed( 9 )) ? "FL" : "OK" );
			g.Put( 11, 10, "PL2" );
			g.Put( 16, 10, ((bus != NULL) && bus->IsBusFailed( 10 )) ? "FL" : "OK" );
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
				g.Put( x, 13, ((bus != NULL) && bus->IsPortModed( u )) ? "S" : "P" );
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
			for (int i = 0; i < 4; i++)
			{
				const int x = 7 + (4 * i);
				sprintf_s( buf, sizeof( buf ), "%d", i + 1 );
				g.Put( x, 17, buf );
				g.Put( x, 18, (idps != NULL && idps[i] != NULL && idps[i]->IsPowered()) ? "ON" : "--" );
			}

			// MDM FF / FA commfault words of this GPC (same source as DISP 18 down arrows)
			g.Put( 0, 20, "MDM FF" );
			g.Put( 0, 21, "MDM FA" );
			const unsigned int w1 = (gpc != NULL) ? gpc->ReadCOMPOOL_ID( SCP_COMMFAULT_WORD_1 ) : 0u;
			for (int m = 0; m < 4; m++)
			{
				const int x = 9 + (5 * m);
				g.Put( x, 20, (w1 & (0x1u << m)) ? "FL" : "OK" );
				g.Put( x, 21, (w1 & (0x1000u << m)) ? "FL" : "OK" );
			}
		}

		/** SM SYS SUMM 2 (DISP 79) layout after COM USA007587 figure usa007587_051r1: full labels for the ECLSS/cryo/APU/HYD blocks
		 *  with live values ONLY where the model has real state:
		 *  - PRSD H2/O2 tank pressures [psi] for the modeled tank pairs (PRSD manifold pressures and heater temps are not computed in PRSD -> blank);
		 *  - APU injector temperature [F] (INJ), speed [%] (SPEED %) and fuel quantity [% of tank mass] (FUEL QTY);
		 *  - hydraulic pump pressure [psi] (HYD PRESS).
		 *  Unmodeled cells (EGT, B/U EGT, oil, GG bed, accumulators, reservoir, bypass, ECLSS/thermal/Freon) stay blank rather than invented. */
		inline void BuildSmSumm2( PageGrid& g, const eps::PRSD* prsd, const APU* const apus[3] )
		{
			// left ECLSS labels (sensors deferred to ECLSS modeling, no values invented)
			g.Put( 0, 2, "SMOKE" );
			g.Put( 0, 3, "CABIN" );
			g.Put( 0, 4, "L/R FD" );
			g.Put( 0, 5, "AV BAY 1" );
			g.Put( 6, 6, "2" );
			g.Put( 6, 7, "3" );
			g.Put( 0, 8, "PRESS" );
			g.Put( 0, 9, "dP/dT" );
			g.Put( 0, 10, "PPO2" );
			g.Put( 0, 11, "FAN DP" );
			g.Put( 0, 12, "HX OUT T" );
			g.Put( 0, 13, "O2 FLOW" );
			g.Put( 0, 14, "N2 FLOW" );
			g.Put( 0, 15, "IMU FAN" );

			// CRYO right block (5 tank value columns at pitch 5, 4-char fields at 27..30 .. 47..50)
			g.Put( 18, 2, "CRYO" );
			for (int t = 0; t < 5; t++)
			{
				char n[4];
				sprintf_s( n, sizeof( n ), "%d", t + 1 );
				g.Put( 30 + (5 * t), 2, n );// above the rightmost digit of the %4.0f field at column 27+5t
			}
			g.Put( 18, 3, "H2 PRESS" );
			g.Put( 18, 4, "O2 PRESS" );
			g.Put( 18, 5, "HTR T1" );
			g.Put( 18, 6, "T2" );
			g.Put( 18, 7, "MANF P" );
			const int tankCount = (prsd != NULL) ? prsd->GetTankPairCount() : 0;
			char buf[24];
			for (int t = 0; t < tankCount && t < 5; t++)
			{
				const double hp = prsd->GetH2TankPressurePsi( t );
				const double op = prsd->GetO2TankPressurePsi( t );
				if (hp >= 0.0) { sprintf_s( buf, sizeof( buf ), "%4.0f", hp ); g.Put( 27 + (5 * t), 3, buf ); }
				if (op >= 0.0) { sprintf_s( buf, sizeof( buf ), "%4.0f", op ); g.Put( 27 + (5 * t), 4, buf ); }
			}

			// APU block (left bottom rows 16..24)
			g.Put( 0, 16, "APU" );
			for (int k = 0; k < 3; k++)
			{
				char n[4];
				sprintf_s( n, sizeof( n ), "%d", k + 1 );
				g.Put( 12 + (5 * k), 16, n );// above the rightmost digit of the %4.0f field at column 9+5k
			}
			g.Put( 0, 17, "TEMP EGT" );
			g.Put( 0, 18, "B/U EGT" );
			g.Put( 0, 19, "OIL IN" );
			g.Put( 0, 20, "OUT" );
			g.Put( 0, 21, "GG BED" );
			g.Put( 0, 22, "INJ" );
			g.Put( 0, 23, "SPEED %" );
			g.Put( 0, 24, "FUEL QTY" );
			for (int k = 0; k < 3; k++)
			{
				const APU* a = (apus != NULL) ? apus[k] : NULL;
				if (a == NULL) continue;
				sprintf_s( buf, sizeof( buf ), "%4.0f", a->GetInjectorTemperature() );
				g.Put( 9 + (5 * k), 22, buf );
				sprintf_s( buf, sizeof( buf ), "%4.0f", a->GetAPUSpeed() );
				g.Put( 9 + (5 * k), 23, buf );
				const double fuelPct = (a->GetFuelLevel() / APU_FUEL_TANK_MASS) * 100.0;
				sprintf_s( buf, sizeof( buf ), "%4.0f", fuelPct );
				g.Put( 9 + (5 * k), 24, buf );
			}

			// HYD block (right bottom rows 16..23)
			g.Put( 25, 16, "HYD" );
			for (int k = 0; k < 3; k++)
			{
				char n[4];
				sprintf_s( n, sizeof( n ), "%d", k + 1 );
				g.Put( 36 + (5 * k), 16, n );// above the rightmost digit of the %4.0f field at column 33+5k
			}
			g.Put( 25, 17, "PRESS" );
			g.Put( 25, 18, "ACUM P" );
			g.Put( 25, 19, "RSVR T" );
			g.Put( 25, 20, "QTY" );
			g.Put( 25, 21, "H2O QTY" );
			g.Put( 25, 22, "BYP VLV" );
			g.Put( 25, 23, "OIL OUT P" );
			for (int k = 0; k < 3; k++)
			{
				const APU* a = (apus != NULL) ? apus[k] : NULL;
				if (a == NULL) continue;
				sprintf_s( buf, sizeof( buf ), "%4.0f", a->GetHydraulicPressure() );
				g.Put( 33 + (5 * k), 17, buf );
			}
		}
	}
}

#endif// _DPS_PAGE_BUILDERS_H_
