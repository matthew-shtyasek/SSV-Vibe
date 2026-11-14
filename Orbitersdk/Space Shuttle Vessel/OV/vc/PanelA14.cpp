/****************************************************************************
  This file is part of Space Shuttle Vessel
  Panel A14 definition: the whole panel as on the diagram of the Crew Operations Manual (RCS/OMS heaters, RCS jets, pyro of the Ku antenna and of the RMS); only the jettison of the port RMS
  (PYRO PORT RMS ARM, SHLDR, RETENTION LATCHES, RMS LATCHES) is operated, the other switches of the diagram are to be seen only.
  The panel is a part of the aft flight deck; its mesh and its texture are made for this project by tools\gen-aft-panels.py (the levers are the ones of the panel A6U).
  The place is the port big panel of the lower aft wall (see the comment below).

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
#include "PanelA14.h"
#include "StandardSwitch.h"
#include "../Atlantis.h"
#include "../meshres_vc_a14.h"
#include "vc_defs.h"
#include "../Atlantis_vc_defs.h"


namespace vc
{
	const static char* MESHNAME_PANEL = "SSV\\OV\\panelA14";
	// The place: the lower part of the aft wall of the flight deck, under the sloped desk of the panels A6 to A8. JSC-12770 vol. 12 (Crew Systems), figure 2.2-3 "equipment and location codes on the aft
	// flight deck" shows three panels in a row there, A12, A13 and A14, and the numbering of the aft surface (left to right facing it) puts A14 on the port side. The wall texture (stsvc02.dds, the wall of the
	// group 081_cockpit: u = 0.4430 - 0.1835 x, v = 0.593 + 0.1829 (2.109 - y) for the vertical wall at z = 12.476, from y = 1.584 to 2.109) has painted panels in the block between x = -0.90 and 0.90, so
	// the three panels fill that block (see PanelAftStatic.cpp): A14 is 0.595 m wide from x = -0.9 to -0.305 and 0.30 m high, the lower edge at y = 1.78 where the lockers begin; the diagram of the Crew
	// Operations Manual (appendix A, A-52) keeps its proportions in the middle of the texture. The panel stands 2 mm in front of the wall. On the diagram the PYRO section is in the lower right, the
	// toggles of the heaters and of the RCS jets to the left, facing the panel.
	// The mesh lies in the plane z = 0 (facing forward); its origin is the corner with the lowest x (the texture starts at the highest x, at the left of a crew member who faces aft).
	constexpr VECTOR3 OFFSET_PANEL = {-0.90, 1.78, 12.478};
	constexpr double PANEL_W = 0.595, PANEL_H = 0.30;// [m]
	constexpr double LEVER_Y = 0.0774, LEVER_Z = 0.0035;// [m] the axis of the levers (the row PORT RMS of the diagram): over the plane of the panel
	constexpr double LEVER_X[6] = {0.2922, 0.2591, 0.2266, 0.1920, 0.1584, 0.1153};// the toggles of the row PORT RMS of the diagram


	PanelA14::PanelA14( Atlantis* _sts ):AtlantisPanel( _sts, "A14" )
	{
		DefineMesh( MESHNAME_PANEL, OFFSET_PANEL );

		static const char* NAMES[6] = {"PYRO PORT RMS ARM", "PYRO PORT RMS SHLDR", "PYRO PORT RMS LATCHES FWD", "PYRO PORT RMS LATCHES MID", "PYRO PORT RMS LATCHES AFT", "RMS LATCHES"};
		for (int i = 0; i < 6; i++) Add( pLever[i] = new LockableLever3( _sts, NAMES[i] ) );
		for (int i = 0; i < 5; i++)
		{
			pLever[i]->SetLabel( 0, "GUILLOTINE" );
			pLever[i]->SetLabel( 1, "SAFE" );
			pLever[i]->SetLabel( 2, "JETT" );
		}
		pLever[5]->SetLabel( 0, "DEADFACE" );
		pLever[5]->SetLabel( 1, "SAFE" );
		pLever[5]->SetLabel( 2, "GND RESET" );
	}

	PanelA14::~PanelA14()
	{
	}

	void PanelA14::DefineVC()
	{
		const VECTOR3 switch_rot = _V( -1.0, 0.0, 0.0 );
		const VECTOR3 switch_pull = _V( 0.0, 0.0, 1.0 );

		AddAIDToMouseEventList( AID_A14 );

		static const unsigned int GROUPS[6] = {GRP_L1_A14_VC, GRP_L2_A14_VC, GRP_L3_A14_VC, GRP_L4_A14_VC, GRP_L5_A14_VC, GRP_L6_A14_VC};
		for (int i = 0; i < 6; i++)
		{
			const float u = static_cast<float>((PANEL_W - LEVER_X[i]) / PANEL_W);
			const float v = static_cast<float>((PANEL_H - LEVER_Y) / PANEL_H);
			pLever[i]->DefineGroup( GROUPS[i] );
			pLever[i]->SetInitialAnimState( 0.5f );
			pLever[i]->SetReference( _V( 0.0, LEVER_Y, LEVER_Z ), switch_rot );
			pLever[i]->SetPullDirection( switch_pull );
			pLever[i]->SetMouseRegion( AID_A14, u - 0.03f, v - 0.12f, u + 0.03f, v + 0.12f );
		}
		return;
	}

	void PanelA14::RegisterVC()
	{
		AtlantisPanel::RegisterVC();

		const VECTOR3 ofs = STS()->GetOrbiterCoGOffset() + VC_OFFSET + OFFSET_PANEL;

		oapiVCRegisterArea( AID_A14, PANEL_REDRAW_NEVER, PANEL_MOUSE_ONREPLAY | PANEL_MOUSE_LBDOWN | PANEL_MOUSE_LBUP | PANEL_MOUSE_LBPRESSED );
		oapiVCSetAreaClickmode_Quadrilateral( AID_A14,
			_V( PANEL_W, PANEL_H, 0.0 ) + ofs, _V( 0.0, PANEL_H, 0.0 ) + ofs,
			_V( PANEL_W, 0.0, 0.0 ) + ofs, _V( 0.0, 0.0, 0.0 ) + ofs );
		return;
	}

	void PanelA14::Realize()
	{
		// the levers give their positions to the jettison system of the arm (RMS.cpp): JETT (up) and GUILLOTINE (down) of each of the five
		discsignals::DiscreteBundle* pBundle = STS()->BundleManager()->CreateBundle( "RMS_PYRO", 16 );
		for (int i = 0; i < 5; i++)
		{
			pLever[i]->ConnectPort( 2, pBundle, 2 * i );
			pLever[i]->ConnectPort( 0, pBundle, (2 * i) + 1 );
		}
		pLever[5]->ConnectPort( 2, pBundle, 10 );// GND RESET
		pLever[5]->ConnectPort( 0, pBundle, 11 );// DEADFACE

		AtlantisPanel::Realize();
		return;
	}
}
