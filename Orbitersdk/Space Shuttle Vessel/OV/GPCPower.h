/****************************************************************************
  This file is part of Space Shuttle Vessel

  Power path of a general purpose computer (GPC): shared by the electrical power
  system (the load) and the computer hardware (the unit that is alive or not)

  Space Shuttle Vessel is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.

  See https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html or
  file SSV-LICENSE.txt for more details.

  **************************************************************************/
#ifndef _GPCPOWER_H_
#define _GPCPOWER_H_


/**
 * Power of a GPC. The switch GPC POWER (panel O6) passes the essential bus power to the remote power controllers (RPC) of the GPC, and an RPC that is closed lets the power of a main bus
 * through (DPS Workbook USA005350, 2.1.3: three RPCs for the CPU; Systems Handbook Vol 1, sheet "7 DPS PWR": the main buses are or-ed by diodes, the RPCs are controlled from the
 * essential buses). Any one RPC keeps the GPC: it works with two main or two essential buses lost.
 * The pairing of the essential and the main bus of an RPC (RPC n: essential bus n, main bus n) is an estimate [E].
 */
namespace gpcpower
{
	inline constexpr int RPC_COUNT = 3;// the main buses A, B, C with the essential buses 1BC, 2CA, 3AB
	inline constexpr unsigned short ESS_LOST_FIRST_LINE = 3;// bundle EPS_MAIN_LOST: lines 0 to 2 are the main buses A, B, C, lines 3 to 5 the essential buses 1BC, 2CA, 3AB (no line set = supplied)

	/** @return true if the GPC has power: its switch is on and at least one RPC has both its essential bus (control) and its main bus (power) */
	inline bool HasPower( bool switchOn, const bool essLost[RPC_COUNT], const bool mainLost[RPC_COUNT] )
	{
		if (!switchOn) return false;
		for (int k = 0; k < RPC_COUNT; k++)
			if (!essLost[k] && !mainLost[k]) return true;
		return false;
	}
}


#endif// _GPCPOWER_H_
