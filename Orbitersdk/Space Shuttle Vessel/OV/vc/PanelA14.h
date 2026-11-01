/****************************************************************************
  This file is part of Space Shuttle Vessel
  Panel A14 definition: the jettison of the port RMS (PYRO PORT RMS ARM, SHLDR, RETENTION LATCHES, RMS LATCHES)
  The panel is a part of the aft flight deck; its mesh and its texture are made for this project (the levers are the ones of the panel A6U),
  the place on the wall is estimated [E]: PDRS Overview Workbook, figure 3-8, gives the switches but not the position.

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
#ifndef _VC_PANELA14_H_
#define _VC_PANELA14_H_


#include "AtlantisPanel.h"


namespace vc
{
	class LockableLever3;


	class PanelA14:public AtlantisPanel
	{
		private:
			// PYRO PORT RMS: ARM, SHLDR, RETENTION LATCHES FWD, MID, AFT; RMS LATCHES
			LockableLever3* pLever[6];

		public:
			explicit PanelA14( Atlantis* _sts );
			virtual ~PanelA14();

			void DefineVC() override;
			void RegisterVC() override;
			void Realize() override;
	};
}


#endif// _VC_PANELA14_H_
