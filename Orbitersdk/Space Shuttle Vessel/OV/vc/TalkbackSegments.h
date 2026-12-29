/****************************************************************************
  This file is part of Space Shuttle Vessel

  Pure two-half talkback segment selection (shared by vc/Talkback.cpp and unit tests)

  Space Shuttle Vessel is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.

  See https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html or
  file SSV-LICENSE.txt for more details.
  **************************************************************************/
#ifndef _TALKBACKSEGMENTS_H_
#define _TALKBACKSEGMENTS_H_

namespace vc_talkback
{
	/** Maps the discrete input state to the UV flags of the upper and lower half of a two-segment talkback.
	 *  With flagInLower=false and cover=TB_GRAY: input set shows `flag` in the UPPER segment, input clear shows `inactiveFlag` in the LOWER. */
	inline void TwoSegmentStates( bool inputSet, unsigned short flag, unsigned short cover, unsigned short inactiveFlag, bool flagInLower,
								  unsigned short& upper, unsigned short& lower )
	{
		if ( inputSet )
		{
			if ( flagInLower ) { upper = cover; lower = flag; }
			else { upper = flag; lower = cover; }
		}
		else
		{
			upper = cover;
			lower = inactiveFlag;
		}
	}
}

#endif// _TALKBACKSEGMENTS_H_
