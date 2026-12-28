/****************************************************************************
  This file is part of Space Shuttle Vessel

  Priority Rate Limiting definition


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
/******* SSV File Modification Notice *******
Date         Developer
2020/05/08   GLS
2020/06/20   GLS
2021/07/03   GLS
2021/08/23   GLS
2021/08/24   GLS
2022/08/05   GLS
2022/09/16   GLS
2022/12/23   GLS
********************************************/
/****************************************************************************
  This file is part of Space Shuttle Ultra

  Priority Rate Limiting definition



  Space Shuttle Ultra is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.

  Space Shuttle Ultra is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with Space Shuttle Ultra; if not, write to the Free Software
  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA

  See https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html or
  file Doc\Space Shuttle Ultra\GPL.txt for more details.

  **************************************************************************/
#ifndef _dps_PRL_H_
#define _dps_PRL_H_


#include "../SimpleGPCSoftware.h"


namespace dps
{
	/** Rate-limited command for one GPC cycle: clamps target to [max(outMin, fdbk-dDn), min(outMax, fdbk+dUp)] intersected with outer limits.
	 *  If feedback is already outside outer limits (e.g. a rollout position loaded from scenario), lo and hi of the raw window invert;
	 *  the recovery window below is always ordered (lo <= hi) and moves the command back toward the outer limit at the allowed rate. */
	inline double RateLimitWindow( double target, double fdbk, double dUp, double dDn, double outMin, double outMax )
	{
		double lo = ( fdbk - dDn > outMin ) ? ( fdbk - dDn ) : outMin;
		double hi = ( fdbk + dUp < outMax ) ? ( fdbk + dUp ) : outMax;
		if ( lo > hi )
		{
			if ( fdbk > outMax ) { lo = outMax; hi = ( fdbk - dDn > outMax ) ? ( fdbk - dDn ) : outMax; }
			else { lo = ( fdbk + dUp < outMin ) ? ( fdbk + dUp ) : outMin; hi = outMin; }
		}
		return ( target < lo ) ? lo : ( ( target > hi ) ? hi : target );
	}

	/**
	 * @brief	Implementation of the Priority Rate Limiting software that runs in the GPCs.
	 *
	 * This class limits the aerosurface position command rates, based on the number of failed hydraulic systems.
	 */
	class PriorityRateLimiting:public SimpleGPCSoftware
	{
		private:
			bool firstpass;

		public:
			explicit PriorityRateLimiting( SimpleGPCSystem* _gpc );
			virtual ~PriorityRateLimiting( void );

			void OnPostStep( double simt, double simdt, double mjd ) override;

			bool OnMajorModeChange( unsigned int newMajorMode ) override;
	};
}

#endif// _dps_PRL_H_
