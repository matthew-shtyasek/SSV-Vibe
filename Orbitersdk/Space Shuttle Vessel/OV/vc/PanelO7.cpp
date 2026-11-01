/******* SSV File Modification Notice *******
Date         Developer
2020/06/20   GLS
2020/06/23   GLS
2021/08/24   GLS
2022/03/24   GLS
2022/03/26   GLS
2022/04/20   GLS
2022/08/05   GLS
2022/09/29   GLS
2024/12/30   GLS
********************************************/
#include "PanelO7.h"
#include "../Atlantis.h"
#include "../ParameterValues.h"
#include "vc_defs.h"
#include "../meshres_vc_o7.h"
#include "StandardSwitch.h"
#include "Talkback.h"


namespace vc
{
	using namespace rcsvalves;

	namespace
	{
		// switches of the panel: the switch of the model, the name, the group of the mesh and its place (center of the group)
		struct SwitchDef {int sw; const char* name; unsigned int group; double x, y, z;};
		const SwitchDef SWITCHES[] = {
		{AftSwitch( 0, SW_AFT_HEPRESS_A ), "AFT L RCS He PRESS A", GRP_S10_O7_VC, -0.1484, 3.1093, 13.8694},
		{AftSwitch( 0, SW_AFT_HEPRESS_B ), "AFT L RCS He PRESS B", GRP_S11_O7_VC, -0.0837, 3.1093, 13.8698},
		{AftSwitch( 0, SW_AFT_TI_12 ), "AFT L RCS TANK ISOLATION 1/2", GRP_S16_O7_VC, -0.1498, 3.0821, 13.9815},
		{AftSwitch( 0, SW_AFT_TI_345A ), "AFT L RCS TANK ISOLATION 3/4/5 A", GRP_S17_O7_VC, -0.0866, 3.0821, 13.9815},
		{AftSwitch( 0, SW_AFT_TI_345B ), "AFT L RCS TANK ISOLATION 3/4/5 B", GRP_S18_O7_VC, -0.0536, 3.0821, 13.9815},
		{AftSwitch( 0, SW_AFT_MI_1 ), "AFT L RCS MANIFOLD ISOLATION 1", GRP_S22_O7_VC, -0.1642, 3.0612, 14.0673},
		{AftSwitch( 0, SW_AFT_MI_2 ), "AFT L RCS MANIFOLD ISOLATION 2", GRP_S23_O7_VC, -0.1303, 3.0612, 14.0673},
		{AftSwitch( 0, SW_AFT_MI_3 ), "AFT L RCS MANIFOLD ISOLATION 3", GRP_S24_O7_VC, -0.1010, 3.0612, 14.0673},
		{AftSwitch( 0, SW_AFT_MI_4 ), "AFT L RCS MANIFOLD ISOLATION 4", GRP_S25_O7_VC, -0.0680, 3.0612, 14.0673},
		{AftSwitch( 0, SW_AFT_MI_5 ), "AFT L RCS MANIFOLD ISOLATION 5", GRP_S26_O7_VC, -0.0387, 3.0612, 14.0673},
		{AftSwitch( 0, SW_AFT_XF_12 ), "LEFT RCS CROSSFEED 1/2", GRP_S32_O7_VC, -0.1336, 3.0394, 14.1559},
		{AftSwitch( 0, SW_AFT_XF_345 ), "LEFT RCS CROSSFEED 3/4/5", GRP_S33_O7_VC, -0.0703, 3.0394, 14.1559},
		{AftSwitch( 1, SW_AFT_HEPRESS_A ), "AFT R RCS He PRESS A", GRP_S13_O7_VC, 0.0398, 3.1093, 13.8698},
		{AftSwitch( 1, SW_AFT_HEPRESS_B ), "AFT R RCS He PRESS B", GRP_S14_O7_VC, 0.1023, 3.1093, 13.8698},
		{AftSwitch( 1, SW_AFT_TI_12 ), "AFT R RCS TANK ISOLATION 1/2", GRP_S19_O7_VC, 0.0387, 3.0818, 13.9820},
		{AftSwitch( 1, SW_AFT_TI_345A ), "AFT R RCS TANK ISOLATION 3/4/5 A", GRP_S20_O7_VC, 0.1005, 3.0818, 13.9825},
		{AftSwitch( 1, SW_AFT_TI_345B ), "AFT R RCS TANK ISOLATION 3/4/5 B", GRP_S21_O7_VC, 0.1349, 3.0818, 13.9820},
		{AftSwitch( 1, SW_AFT_MI_1 ), "AFT R RCS MANIFOLD ISOLATION 1", GRP_S27_O7_VC, 0.0229, 3.0612, 14.0679},
		{AftSwitch( 1, SW_AFT_MI_2 ), "AFT R RCS MANIFOLD ISOLATION 2", GRP_S28_O7_VC, 0.0568, 3.0612, 14.0679},
		{AftSwitch( 1, SW_AFT_MI_3 ), "AFT R RCS MANIFOLD ISOLATION 3", GRP_S29_O7_VC, 0.0860, 3.0612, 14.0679},
		{AftSwitch( 1, SW_AFT_MI_4 ), "AFT R RCS MANIFOLD ISOLATION 4", GRP_S30_O7_VC, 0.1196, 3.0612, 14.0679},
		{AftSwitch( 1, SW_AFT_MI_5 ), "AFT R RCS MANIFOLD ISOLATION 5", GRP_S31_O7_VC, 0.1491, 3.0612, 14.0673},
		{AftSwitch( 1, SW_AFT_XF_12 ), "RIGHT RCS CROSSFEED 1/2", GRP_S34_O7_VC, 0.0552, 3.0394, 14.1559},
		{AftSwitch( 1, SW_AFT_XF_345 ), "RIGHT RCS CROSSFEED 3/4/5", GRP_S35_O7_VC, 0.1172, 3.0394, 14.1561},
		{SW_MASTER_XFEED, "MASTER RCS CROSSFEED", GRP_S36_O7_VC, -0.0064, 3.0347, 14.1553},
		};
		constexpr int SWITCH_COUNT = sizeof( SWITCHES ) / sizeof( SWITCHES[0] );
		// talkbacks of the valves: the switch of the model and the group of the mesh (found on the texture of the panel, over the windows OP)
		struct TalkbackDef {int sw; unsigned int group;};
		const TalkbackDef TALKBACKS[] = {
		{AftSwitch( 0, SW_AFT_HEPRESS_A ), GRP_TB_AFT_L_RCS_HE_PRESS_A_O7_VC},
		{AftSwitch( 0, SW_AFT_HEPRESS_B ), GRP_TB_AFT_L_RCS_HE_PRESS_B_O7_VC},
		{AftSwitch( 1, SW_AFT_HEPRESS_A ), GRP_TB_AFT_R_RCS_HE_PRESS_A_O7_VC},
		{AftSwitch( 1, SW_AFT_HEPRESS_B ), GRP_TB_AFT_R_RCS_HE_PRESS_B_O7_VC},
		{AftSwitch( 0, SW_AFT_TI_12 ), GRP_TB_AFT_L_RCS_TANK_ISOLATION_1_2_O7_VC},
		{AftSwitch( 0, SW_AFT_TI_345A ), GRP_TB_AFT_L_RCS_TANK_ISOLATION_3_4_5_A_O7_VC},
		{AftSwitch( 0, SW_AFT_TI_345B ), GRP_TB_AFT_L_RCS_TANK_ISOLATION_3_4_5_B_O7_VC},
		{AftSwitch( 1, SW_AFT_TI_12 ), GRP_TB_AFT_R_RCS_TANK_ISOLATION_1_2_O7_VC},
		{AftSwitch( 1, SW_AFT_TI_345A ), GRP_TB_AFT_R_RCS_TANK_ISOLATION_3_4_5_A_O7_VC},
		{AftSwitch( 1, SW_AFT_TI_345B ), GRP_TB_AFT_R_RCS_TANK_ISOLATION_3_4_5_B_O7_VC},
		{AftSwitch( 0, SW_AFT_MI_1 ), GRP_TB_AFT_L_RCS_MANIFOLD_ISOLATION_1_O7_VC},
		{AftSwitch( 0, SW_AFT_MI_2 ), GRP_TB_AFT_L_RCS_MANIFOLD_ISOLATION_2_O7_VC},
		{AftSwitch( 0, SW_AFT_MI_3 ), GRP_TB_AFT_L_RCS_MANIFOLD_ISOLATION_3_O7_VC},
		{AftSwitch( 0, SW_AFT_MI_4 ), GRP_TB_AFT_L_RCS_MANIFOLD_ISOLATION_4_O7_VC},
		{AftSwitch( 0, SW_AFT_MI_5 ), GRP_TB_AFT_L_RCS_MANIFOLD_ISOLATION_5_O7_VC},
		{AftSwitch( 1, SW_AFT_MI_1 ), GRP_TB_AFT_R_RCS_MANIFOLD_ISOLATION_1_O7_VC},
		{AftSwitch( 1, SW_AFT_MI_2 ), GRP_TB_AFT_R_RCS_MANIFOLD_ISOLATION_2_O7_VC},
		{AftSwitch( 1, SW_AFT_MI_3 ), GRP_TB_AFT_R_RCS_MANIFOLD_ISOLATION_3_O7_VC},
		{AftSwitch( 1, SW_AFT_MI_4 ), GRP_TB_AFT_R_RCS_MANIFOLD_ISOLATION_4_O7_VC},
		{AftSwitch( 1, SW_AFT_MI_5 ), GRP_TB_AFT_R_RCS_MANIFOLD_ISOLATION_5_O7_VC},
		{AftSwitch( 0, SW_AFT_XF_12 ), GRP_TB_LEFT_RCS_CROSSFEED_1_2_O7_VC},
		{AftSwitch( 0, SW_AFT_XF_345 ), GRP_TB_LEFT_RCS_CROSSFEED_3_4_5_O7_VC},
		{AftSwitch( 1, SW_AFT_XF_12 ), GRP_TB_RIGHT_RCS_CROSSFEED_1_2_O7_VC},
		{AftSwitch( 1, SW_AFT_XF_345 ), GRP_TB_RIGHT_RCS_CROSSFEED_3_4_5_O7_VC},
		};
		constexpr int TALKBACK_COUNT = sizeof( TALKBACKS ) / sizeof( TALKBACKS[0] );
		// the area of the panel on the click quadrilateral (the same as in RegisterVC)
		constexpr double Q_X0 = -0.217782, Q_X1 = 0.202397, Q_Z0 = 13.6081, Q_Z1 = 14.3132;
	}

	PanelO7::PanelO7( Atlantis* _sts ):AtlantisPanel( _sts, "O7" )
	{
		DefineMesh( MESHNAME_PANELO7 );

		for (int i = 0; i < SW_COUNT; i++) pRCSSwitch[i] = NULL;
		pMasterXfeed = NULL;
		for (int i = 0; i < SWITCH_COUNT; i++)
		{
			if (SWITCHES[i].sw == SW_MASTER_XFEED)
			{
				// a lever that is pulled and moved to the sides: the end that the mouse reaches by moving to the right is position 0 (see LockableLever)
				pMasterXfeed = new LockableLever3( _sts, SWITCHES[i].name );
				Add( pMasterXfeed );
				pMasterXfeed->SetOrientation( true );
				pMasterXfeed->SetLabel( 0, "FEED FROM RIGHT" );
				pMasterXfeed->SetLabel( 1, "OFF" );
				pMasterXfeed->SetLabel( 2, "FEED FROM LEFT" );
				continue;
			}
			StdSwitch3* p = new StdSwitch3( _sts, SWITCHES[i].name );
			Add( p );
			pRCSSwitch[SWITCHES[i].sw] = p;
			p->SetLabel( 0, "CLOSE" );
			p->SetLabel( 1, "GPC" );
			p->SetLabel( 2, "OPEN" );
		}
		for (int i = 0; i < SW_COUNT; i++) pRCSTalkback[i] = NULL;
		for (int i = 0; i < TALKBACK_COUNT; i++)
		{
			StandardTalkback3* t = new StandardTalkback3( _sts, std::string( "RCS VALVE TB " ) + std::to_string( TALKBACKS[i].sw ) );
			Add( t );
			pRCSTalkback[TALKBACKS[i].sw] = t;
		}
	}

	PanelO7::~PanelO7()
	{
	}

	void PanelO7::DefineVC()
	{
		AddAIDToMouseEventList( AID_O7 );

		const VECTOR3 switch_rot = _V( 1, 0, 0 );
		// the axis of the master crossfeed lies in the plane of the panel (along the panel, from the front to the back): the lever tilts to the sides like a toggle,
		// to the right in position 0 (the cross product of this axis with the normal of the panel (0, 0.9718, 0.2357) points to the left)
		const VECTOR3 master_rot = _V( 0.0, -0.2357, 0.9718 );
		const VECTOR3 master_pull = _V( 0.0, -0.9718, -0.2357 );// out of the panel, to the crew
		for (int i = 0; i < SWITCH_COUNT; i++)
		{
			const SwitchDef& d = SWITCHES[i];
			const double u = (d.x - Q_X0) / (Q_X1 - Q_X0);
			const double v = ((d.z - Q_Z0) / (Q_Z1 - Q_Z0)) + 0.003;
			const double du = 0.0125 / (Q_X1 - Q_X0);
			const double dv = 0.0141 / (Q_Z1 - Q_Z0);
			if (d.sw == SW_MASTER_XFEED)
			{
				pMasterXfeed->SetInitialAnimState( 0.5f );
				pMasterXfeed->DefineGroup( d.group );
				pMasterXfeed->SetReference( _V( d.x, d.y + 0.0128, d.z + 0.0031 ), master_rot );
				pMasterXfeed->SetPullDirection( master_pull );
				pMasterXfeed->SetMouseRegion( AID_O7, static_cast<float>(u - du), static_cast<float>(v - dv), static_cast<float>(u + du), static_cast<float>(v + dv) );
				continue;
			}
			StdSwitch3* p = pRCSSwitch[d.sw];
			p->SetInitialAnimState( 0.5f );
			p->DefineGroup( d.group );
			p->SetReference( _V( d.x, d.y + 0.0128, d.z + 0.0031 ), switch_rot );
			p->SetMouseRegion( AID_O7, static_cast<float>(u - du), static_cast<float>(v - dv), static_cast<float>(u + du), static_cast<float>(v + dv) );
		}
		for (int i = 0; i < TALKBACK_COUNT; i++) pRCSTalkback[TALKBACKS[i].sw]->DefineMeshGroup( GetVCMeshIndex(), TALKBACKS[i].group );
		return;
	}

	void PanelO7::RegisterVC()
	{
		AtlantisPanel::RegisterVC();

		VECTOR3 ofs = STS()->GetOrbiterCoGOffset() + VC_OFFSET;

		oapiVCRegisterArea( AID_O7, PANEL_REDRAW_NEVER, PANEL_MOUSE_ONREPLAY | PANEL_MOUSE_LBDOWN | PANEL_MOUSE_LBUP | PANEL_MOUSE_LBPRESSED );
		oapiVCSetAreaClickmode_Quadrilateral( AID_O7,
			_V( -0.217782, 3.1858, 13.6081 ) + ofs, _V( 0.202397, 3.1858, 13.6081 ) + ofs,
			_V( -0.217782, 3.01494, 14.3132 ) + ofs, _V( 0.202397, 3.01485, 14.3131 ) + ofs );
		return;
	}

	void PanelO7::Realize()
	{
		// the lines of the switches, read by the model of the valves (RCSFeed)
		discsignals::DiscreteBundle* bundle[BUNDLE_COUNT];
		for (int b = 0; b < BUNDLE_COUNT; b++)
		{
			char name[32];
			sprintf_s( name, sizeof( name ), "RCSFEED_SW_%d", b );
			bundle[b] = STS()->BundleManager()->CreateBundle( name, BUNDLE_LINES );
		}
		for (int i = 0; i < SWITCH_COUNT; i++)
		{
			const int sw = SWITCHES[i].sw;
			if (sw == SW_MASTER_XFEED)
			{
				// position 2 (the lever to the left) feeds from the left: the line that the model reads as "close"
				pMasterXfeed->ConnectPort( 2, bundle[BundleOf( sw )], LineClose( sw ) );
				pMasterXfeed->ConnectPort( 0, bundle[BundleOf( sw )], LineOpen( sw ) );
				continue;
			}
			pRCSSwitch[sw]->ConnectPort( 0, bundle[BundleOf( sw )], LineClose( sw ) );
			pRCSSwitch[sw]->ConnectPort( 2, bundle[BundleOf( sw )], LineOpen( sw ) );
		}
		for (int b = 0; b < BUNDLE_COUNT; b++)
		{
			char name[32];
			sprintf_s( name, sizeof( name ), "RCSFEED_TB_%d", b );
			bundle[b] = STS()->BundleManager()->CreateBundle( name, BUNDLE_LINES );
		}
		for (int i = 0; i < TALKBACK_COUNT; i++)
		{
			const int sw = TALKBACKS[i].sw;
			pRCSTalkback[sw]->SetInput( 0, bundle[BundleOf( sw )], LineOpen( sw ), TB_OP );
			pRCSTalkback[sw]->SetInput( 1, bundle[BundleOf( sw )], LineClose( sw ), TB_CL );
		}

		AtlantisPanel::Realize();
		return;
	}
}
