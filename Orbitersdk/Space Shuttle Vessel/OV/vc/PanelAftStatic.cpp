/****************************************************************************
  This file is part of Space Shuttle Vessel
  The panels of the lower aft wall that are only to be seen (A11, A12, A13 and A15), see PanelAftStatic.h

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
	// The row of the panels under the sloped desk of A6 to A8: A12, A13 and A14 from the starboard side to the port side (the numbering of the aft surface, left to right facing it, and figure 2.2-3 of
	// JSC-12770 vol. 12, the aft flight deck with the location codes). The wall texture (stsvc02.dds) has painted panels in the block between x = -0.90 and 0.90 (the seams of the lockers), so the three
	// panels fill that block, each 0.595 m wide (the diagram keeps its proportions in the middle of the texture, the margins are the face) and 0.30 m high, the lower edge at y = 1.78 where the lockers
	// (A16, A17) begin: A12 from x = 0.305 to 0.9, A13 from -0.2975 to 0.2975, A14 from -0.9 to -0.305 (see PanelA14.cpp), the gaps 7.5 mm. The wall is at z = 12.476, the panels stand 2 mm in front of it.
	// A11 (starboard) and A15 (port) are the strips of the wall between that block and the slanted edge of the wall (x 1.36 at y 1.584 to 1.046 at y 2.109, and the same on the port side), where the wall
	// texture has painted bits of a panel. In the real cabin they are the flanks of the aft wall (figure 2.2-3 of JSC-12770 vol. 12 draws them foreshortened). The diagram lies in the plane of the wall next
	// to the block with its own proportions (no squeezing, no shear; 0.26 x 0.32 m, the scale of A12), its upper outer corner on the slanted edge, the rest of the strip is a plain face. The vertices are on the wall coordinates.
	// The meshes are made by tools\gen-aft-panels.py.
	struct AftWallPanelData
	{
		const char* name;
		const char* mesh;
		VECTOR3 offset;// the corner with the lowest x [m]
	};

	constexpr AftWallPanelData AFT_WALL_PANELS[] = {
		{"A11", "SSV\\OV\\panelA11", {0.0, 0.0, 12.478}},
		{"A12", "SSV\\OV\\panelA12", {0.305, 1.78, 12.478}},
		{"A13", "SSV\\OV\\panelA13", {-0.2975, 1.78, 12.478}},
		{"A15", "SSV\\OV\\panelA15", {0.0, 0.0, 12.478}}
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
