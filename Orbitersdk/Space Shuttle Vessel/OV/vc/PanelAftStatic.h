/****************************************************************************
  This file is part of Space Shuttle Vessel
  The panels of the lower aft wall of the flight deck that are only to be seen (A11, A12, A13 and A15): no controls, the switches of the diagram are not operated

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
#ifndef _VC_PANELAFTSTATIC_H_
#define _VC_PANELAFTSTATIC_H_


#include "AtlantisPanel.h"


namespace vc
{
	enum class AftWallPanel
	{
		A11,// starboard strip of the wall: cryo tank 4/5 heaters, MS COMM and DC utility power connectors
		A12,// APU, hydraulic and tank/fuel line heaters, hydraulic circulation pumps
		A13,// GPS, orbiter-to-shuttle audio
		A15// port strip of the wall (OV-104): pallet cryo tank heaters, circuit breakers, PS COMM and utility power connectors
	};


	/**
	 * A panel of the lower aft wall that has its mesh and texture (made from the diagram of the Crew Operations Manual by tools\gen-aft-panels.py) and no controls yet.
	 */
	class PanelAftStatic:public AtlantisPanel
	{
		public:
			PanelAftStatic( Atlantis* _sts, AftWallPanel panel );
			virtual ~PanelAftStatic();

			void DefineVC() override;
	};
}


#endif// _VC_PANELAFTSTATIC_H_
