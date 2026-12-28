/****************************************************************************
  This file is part of Space Shuttle Vessel

  Fixed 51 x 26 DEU character grid for DPS page layouts that can also be built and
  checked by the offline harness without a vc::MDU instance

  Space Shuttle Vessel is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.
****************************************************************************/
#ifndef _DPS_PAGE_GRID_H_
#define _DPS_PAGE_GRID_H_

#include <cstring>

namespace dps
{
	/** 51 columns x 26 rows character buffer (same geometry as the DEU character buffer on MDU). */
	struct PageGrid
	{
		char r[26][52];

		PageGrid( void )
		{
			for (int y = 0; y < 26; y++) { memset( r[y], ' ', 51 ); r[y][51] = '\0'; }
		}

		/** Writes text clipped to columns 0..50 and row bounds (never overflows the row buffer). */
		void Put( int x, int y, const char* text )
		{
			if ((text == NULL) || (y < 0) || (y >= 26) || (x < 0) || (x >= 51)) return;
			for (int k = 0; text[k] != '\0' && (x + k) < 51; k++) r[y][x + k] = text[k];
		}
	};
}

#endif// _DPS_PAGE_GRID_H_
