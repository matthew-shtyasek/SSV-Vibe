/****************************************************************************
  This file is part of Space Shuttle Vessel
  The panels of the lower aft wall that are only to be seen (A12 and A13), see PanelAftStatic.h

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
#include "PanelAftStatic.h"


namespace vc
{
	// The row of the panels under the sloped desk of A6 to A8: A12, A13 and A14 from the starboard side to the port side (JSC-12770 vol. 12, figure 2.2-3), each 0.445 x 0.25 m (the three diagrams of the Crew
	// Operations Manual, appendix A, have the same size). A14 is the port one over the port big panel of the wall texture (see PanelA14.cpp), A13 and A12 follow it to the starboard side with the gaps of
	// the painted panels of the wall (0.055 m). The wall is at z = 12.476, the panels stand 2 mm in front of it. The meshes are made by tools\gen-aft-panels.py.
	struct AftWallPanelData
	{
		const char* name;
		const char* mesh;
		VECTOR3 offset;// the corner with the lowest x [m]
	};

	constexpr AftWallPanelData AFT_WALL_PANELS[] = {
		{"A12", "SSV\\OV\\panelA12", {0.100, 1.80, 12.478}},
		{"A13", "SSV\\OV\\panelA13", {-0.400, 1.80, 12.478}}
	};


	PanelAftStatic::PanelAftStatic( Atlantis* _sts, AftWallPanel panel ):AtlantisPanel( _sts, AFT_WALL_PANELS[static_cast<int>(panel)].name )
	{
		const AftWallPanelData& d = AFT_WALL_PANELS[static_cast<int>(panel)];
		DefineMesh( d.mesh, d.offset );
	}

	PanelAftStatic::~PanelAftStatic()
	{
	}

	void PanelAftStatic::DefineVC()
	{
		// nothing to operate
		return;
	}
}
