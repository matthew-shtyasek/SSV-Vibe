/******* SSV File Modification Notice *******
Date         Developer
2020/05/10   GLS
2020/06/20   GLS
2020/06/23   GLS
2021/06/02   GLS
2021/08/24   GLS
2022/03/24   GLS
2022/03/26   GLS
2022/04/20   GLS
2022/05/29   GLS
2022/08/05   GLS
2022/09/29   GLS
2024/12/30   GLS
********************************************/
#include "PanelO8.h"
#include "Talkback.h"
#include "StandardSwitch.h"
#include "DimmerKnob.h"
#include "../CabinLighting.h"
#include "../Atlantis.h"
#include "../ParameterValues.h"
#include "vc_defs.h"
#include "../meshres_vc_o8.h"


namespace vc
{
	using namespace rcsvalves;

	namespace
	{
		// switches of the panel: the switch of the model, the name, the group of the mesh and its place (center of the group)
		struct SwitchDef {int sw; const char* name; unsigned int group; double x, y, z;};
		const SwitchDef SWITCHES[] = {
		{OmsSwitch( POD_KIT, SW_OMS_HEVAP_A ), "OMS KIT He PRESS/VAPOR ISOL A", GRP_S1_O8_VC, 0.2560, 3.0860, 13.9654},
		{OmsSwitch( POD_KIT, SW_OMS_HEVAP_B ), "OMS KIT He PRESS/VAPOR ISOL B", GRP_S2_O8_VC, 0.2906, 3.0860, 13.9654},
		{OmsSwitch( POD_LEFT, SW_OMS_HEVAP_A ), "LEFT OMS He PRESS/VAPOR ISOL A", GRP_S12_O8_VC, 0.3309, 3.0860, 13.9653},
		{OmsSwitch( POD_LEFT, SW_OMS_HEVAP_B ), "LEFT OMS He PRESS/VAPOR ISOL B", GRP_S13_O8_VC, 0.3657, 3.0860, 13.9654},
		{OmsSwitch( POD_RIGHT, SW_OMS_HEVAP_A ), "RIGHT OMS He PRESS/VAPOR ISOL A", GRP_S14_O8_VC, 0.4069, 3.0860, 13.9654},
		{OmsSwitch( POD_RIGHT, SW_OMS_HEVAP_B ), "RIGHT OMS He PRESS/VAPOR ISOL B", GRP_S15_O8_VC, 0.4414, 3.0860, 13.9654},
		{OmsSwitch( POD_KIT, SW_OMS_TI_A ), "OMS KIT TANK ISOLATION A", GRP_S6_O8_VC, 0.2567, 3.0467, 14.1242},
		{OmsSwitch( POD_KIT, SW_OMS_TI_B ), "OMS KIT TANK ISOLATION B", GRP_S7_O8_VC, 0.2908, 3.0467, 14.1242},
		{OmsSwitch( POD_LEFT, SW_OMS_TI_A ), "LEFT OMS TANK ISOLATION A", GRP_S19_O8_VC, 0.3312, 3.0467, 14.1253},
		{OmsSwitch( POD_LEFT, SW_OMS_TI_B ), "LEFT OMS TANK ISOLATION B", GRP_S20_O8_VC, 0.3653, 3.0467, 14.1246},
		{OmsSwitch( POD_RIGHT, SW_OMS_TI_A ), "RIGHT OMS TANK ISOLATION A", GRP_S21_O8_VC, 0.4057, 3.0467, 14.1253},
		{OmsSwitch( POD_RIGHT, SW_OMS_TI_B ), "RIGHT OMS TANK ISOLATION B", GRP_S22_O8_VC, 0.4378, 3.0467, 14.1247},
		{OmsCrossfeed( POD_LEFT, 0 ), "LEFT OMS CROSSFEED A", GRP_S26_O8_VC, 0.3309, 3.0229, 14.2247},
		{OmsCrossfeed( POD_LEFT, 1 ), "LEFT OMS CROSSFEED B", GRP_S27_O8_VC, 0.3658, 3.0229, 14.2252},
		{OmsCrossfeed( POD_RIGHT, 0 ), "RIGHT OMS CROSSFEED A", GRP_S28_O8_VC, 0.4053, 3.0229, 14.2245},
		{OmsCrossfeed( POD_RIGHT, 1 ), "RIGHT OMS CROSSFEED B", GRP_S29_O8_VC, 0.4407, 3.0229, 14.2259},
		{SW_FWD_HEPRESS_A, "FWD RCS He PRESS A", GRP_S16_O8_VC, 0.4913, 3.0737, 14.0136},
		{SW_FWD_HEPRESS_B, "FWD RCS He PRESS B", GRP_S17_O8_VC, 0.5586, 3.0737, 14.0136},
		{SW_FWD_TI_12, "FWD RCS TANK ISOLATION 1/2", GRP_S23_O8_VC, 0.4909, 3.0467, 14.1266},
		{SW_FWD_TI_345, "FWD RCS TANK ISOLATION 3/4/5", GRP_S24_O8_VC, 0.5577, 3.0467, 14.1266},
		{SW_FWD_MI_1, "FWD RCS MANIFOLD ISOLATION 1", GRP_S30_O8_VC, 0.4901, 3.0223, 14.2268},
		{SW_FWD_MI_2, "FWD RCS MANIFOLD ISOLATION 2", GRP_S31_O8_VC, 0.5260, 3.0223, 14.2268},
		{SW_FWD_MI_3, "FWD RCS MANIFOLD ISOLATION 3", GRP_S32_O8_VC, 0.5577, 3.0223, 14.2272},
		{SW_FWD_MI_4, "FWD RCS MANIFOLD ISOLATION 4", GRP_S33_O8_VC, 0.5930, 3.0223, 14.2268},
		{SW_FWD_MI_5, "FWD RCS MANIFOLD ISOLATION 5", GRP_S34_O8_VC, 0.6262, 3.0223, 14.2272},
		};
		constexpr int SWITCH_COUNT = sizeof( SWITCHES ) / sizeof( SWITCHES[0] );
		// talkbacks of the valves: the switch of the model and the group of the mesh (found on the texture of the panel, over the windows OP)
		struct TalkbackDef {int sw; unsigned int group;};
		const TalkbackDef TALKBACKS[] = {
		{SW_FWD_HEPRESS_A, GRP_TB_FWD_RCS_HE_PRESS_A_O8_VC},
		{SW_FWD_HEPRESS_B, GRP_TB_FWD_RCS_HE_PRESS_B_O8_VC},
		{OmsSwitch( POD_KIT, SW_OMS_TI_A ), GRP_TB_OMS_KIT_TANK_ISOLATION_A_O8_VC},
		{OmsSwitch( POD_KIT, SW_OMS_TI_B ), GRP_TB_OMS_KIT_TANK_ISOLATION_B_O8_VC},
		{OmsSwitch( POD_LEFT, SW_OMS_TI_A ), GRP_TB_LEFT_OMS_TANK_ISOLATION_A_O8_VC},
		{OmsSwitch( POD_LEFT, SW_OMS_TI_B ), GRP_TB_LEFT_OMS_TANK_ISOLATION_B_O8_VC},
		{OmsSwitch( POD_RIGHT, SW_OMS_TI_A ), GRP_TB_RIGHT_OMS_TANK_ISOLATION_A_O8_VC},
		{OmsSwitch( POD_RIGHT, SW_OMS_TI_B ), GRP_TB_RIGHT_OMS_TANK_ISOLATION_B_O8_VC},
		{SW_FWD_TI_12, GRP_TB_FWD_RCS_TANK_ISOLATION_1_2_O8_VC},
		{SW_FWD_TI_345, GRP_TB_FWD_RCS_TANK_ISOLATION_3_4_5_O8_VC},
		{OmsCrossfeed( POD_LEFT, 0 ), GRP_TB_LEFT_OMS_CROSSFEED_A_O8_VC},
		{OmsCrossfeed( POD_LEFT, 1 ), GRP_TB_LEFT_OMS_CROSSFEED_B_O8_VC},
		{OmsCrossfeed( POD_RIGHT, 0 ), GRP_TB_RIGHT_OMS_CROSSFEED_A_O8_VC},
		{OmsCrossfeed( POD_RIGHT, 1 ), GRP_TB_RIGHT_OMS_CROSSFEED_B_O8_VC},
		{SW_FWD_MI_1, GRP_TB_FWD_RCS_MANIFOLD_ISOLATION_1_O8_VC},
		{SW_FWD_MI_2, GRP_TB_FWD_RCS_MANIFOLD_ISOLATION_2_O8_VC},
		{SW_FWD_MI_3, GRP_TB_FWD_RCS_MANIFOLD_ISOLATION_3_O8_VC},
		{SW_FWD_MI_4, GRP_TB_FWD_RCS_MANIFOLD_ISOLATION_4_O8_VC},
		{SW_FWD_MI_5, GRP_TB_FWD_RCS_MANIFOLD_ISOLATION_5_O8_VC},
		};
		constexpr int TALKBACK_COUNT = sizeof( TALKBACKS ) / sizeof( TALKBACKS[0] );
		// the area of the panel on the click quadrilateral (the same as in RegisterVC)
		constexpr double Q_X0 = 0.202423, Q_X1 = 0.710853, Q_Z0 = 13.6083, Q_Z1 = 14.3133;
	}

	PanelO8::PanelO8( Atlantis* psts ):AtlantisPanel( psts, "O8" )
	{
		DefineMesh( MESHNAME_PANELO8 );

		Add( pRadarAltimeter[0] = new StdSwitch2( psts, "RADAR ALTIMETER 1" ) );
		pRadarAltimeter[0]->SetLabel( 0, "OFF" );
		pRadarAltimeter[0]->SetLabel( 1, "ON" );

		Add( pRadarAltimeter[1] = new StdSwitch2( psts, "RADAR ALTIMETER 2" ) );
		pRadarAltimeter[1]->SetLabel( 0, "OFF" );
		pRadarAltimeter[1]->SetLabel( 1, "ON" );

		Add( pAnnunciatorLampTest = new StdSwitch3( psts, "ANNUNCIATOR LAMP TEST" ) );

		// cabin lighting
		Add( pRGlareshieldFlood = new StdSwitch3( psts, "R GLARESHIELD FLOOD" ) );
		pRGlareshieldFlood->SetLabel( 0, "OFF" );
		pRGlareshieldFlood->SetLabel( 1, "VAR" );
		pRGlareshieldFlood->SetLabel( 2, "BRIGHT" );
		pRGlareshieldFlood->SetInitialPosition( 0 );
		Add( pRGlareshieldDim = new DimmerKnob( psts, "R GLARESHIELD FLOOD DIM-BRT", 0.5 ) );
		Add( pRSeatConsoleFlood = new StdSwitch3( psts, "RIGHT SEAT-CTR CNSL FLOOD" ) );
		pRSeatConsoleFlood->SetLabel( 0, "CTR CNSL" );
		pRSeatConsoleFlood->SetLabel( 1, "OFF" );
		pRSeatConsoleFlood->SetLabel( 2, "SEAT" );
		pRSeatConsoleFlood->SetInitialPosition( 1 );
		Add( pRSeatConsoleDim = new DimmerKnob( psts, "RIGHT SEAT-CTR CNSL FLOOD DIM-BRT", 0.5 ) );
		Add( pPanelRightCenter = new DimmerKnob( psts, "PANEL RIGHT-CENTER OFF-BRT", 1.0 ) );
		Add( pPanelRightOverhead = new DimmerKnob( psts, "PANEL RIGHT OVERHEAD OFF-BRT", 1.0 ) );

		for (int i = 0; i < SW_COUNT; i++) pRCSSwitch[i] = NULL;
		for (int i = 0; i < SWITCH_COUNT; i++)
		{
			StdSwitch3* p = new StdSwitch3( psts, SWITCHES[i].name );
			Add( p );
			pRCSSwitch[SWITCHES[i].sw] = p;
			p->SetLabel( 0, "CLOSE" );
			p->SetLabel( 1, "GPC" );
			p->SetLabel( 2, "OPEN" );
		}
		for (int i = 0; i < SW_COUNT; i++) pRCSTalkback[i] = NULL;
		for (int i = 0; i < TALKBACK_COUNT; i++)
		{
			StandardTalkback3* t = new StandardTalkback3( psts, std::string( "RCS VALVE TB " ) + std::to_string( TALKBACKS[i].sw ) );
			Add( t );
			pRCSTalkback[TALKBACKS[i].sw] = t;
		}
	}

	PanelO8::~PanelO8()
	{
	}

	void PanelO8::DefineVC()
	{
		VECTOR3 switch_rot = _V( 1, 0, 0 );

		AddAIDToMouseEventList( AID_O8 );

		pRGlareshieldFlood->SetInitialAnimState( 0.5f );
		pRGlareshieldFlood->DefineGroup( GRP_S3_O8_VC );
		pRGlareshieldFlood->SetReference( _V( 0.5517, 3.1229, 13.8707 ), switch_rot );
		pRGlareshieldFlood->SetMouseRegion( AID_O8, 0.662334f, 0.351931f, 0.711505f, 0.391908f );

		pRGlareshieldDim->DefineGroup( GRP_R1_O8_VC );
		pRGlareshieldDim->SetReference( _V( 0.6251, 3.1229, 13.8669 ), _V( 0.0, 0.9718, 0.2357 ) );
		pRGlareshieldDim->SetAngleRange( 300.0 );
		pRGlareshieldDim->SetPointerOffset( -90.0 );
		pRGlareshieldDim->SetCalibrationGroup( 1 );
		pRGlareshieldDim->SetMouseRegion( AID_O8, 0.792045f, 0.339262f, 0.870719f, 0.394402f );

		pRSeatConsoleFlood->SetInitialAnimState( 0.5f );
		pRSeatConsoleFlood->DefineGroup( GRP_A1_S1_O8_VC );
		pRSeatConsoleFlood->SetReference( _V( 0.4167, 3.1222, 13.8731 ), switch_rot );
		pRSeatConsoleFlood->SetMouseRegion( AID_O8, 0.396791f, 0.355417f, 0.445962f, 0.395393f );

		pRSeatConsoleDim->DefineGroup( GRP_R6_O8_VC );
		pRSeatConsoleDim->SetReference( _V( 0.4719, 3.1217, 13.8731 ), _V( 0.0, 0.9718, 0.2357 ) );
		pRSeatConsoleDim->SetAngleRange( 300.0 );
		pRSeatConsoleDim->SetPointerOffset( -90.0 );
		pRSeatConsoleDim->SetCalibrationGroup( 1 );
		pRSeatConsoleDim->SetMouseRegion( AID_O8, 0.490627f, 0.348051f, 0.569300f, 0.403190f );

		pPanelRightCenter->DefineGroup( GRP_R2_O8_VC );
		pPanelRightCenter->SetReference( _V( 0.5540, 3.1647, 13.6962 ), _V( 0.0, 0.9718, 0.2357 ) );
		pPanelRightCenter->SetAngleRange( 300.0 );
		pPanelRightCenter->SetPointerOffset( -90.0 );
		pPanelRightCenter->SetCalibrationGroup( 1 );
		pPanelRightCenter->SetMouseRegion( AID_O8, 0.652222f, 0.097039f, 0.730896f, 0.152179f );

		pPanelRightOverhead->DefineGroup( GRP_R3_O8_VC );
		pPanelRightOverhead->SetReference( _V( 0.6235, 3.1647, 13.6962 ), _V( 0.0, 0.9718, 0.2357 ) );
		pPanelRightOverhead->SetAngleRange( 300.0 );
		pPanelRightOverhead->SetPointerOffset( -90.0 );
		pPanelRightOverhead->SetCalibrationGroup( 1 );
		pPanelRightOverhead->SetMouseRegion( AID_O8, 0.788918f, 0.097038f, 0.867591f, 0.152178f );


		pRadarAltimeter[0]->SetInitialAnimState( 0.5f );
		pRadarAltimeter[0]->DefineGroup( GRP_S4_O8_VC );
		pRadarAltimeter[0]->SetReference( _V( 0.2651, 3.1652, 13.6946 ), switch_rot );
		pRadarAltimeter[0]->SetMouseRegion( AID_O8, 0.089737f, 0.106703f, 0.135184f, 0.140805f );

		pRadarAltimeter[1]->SetInitialAnimState( 0.5f );
		pRadarAltimeter[1]->DefineGroup( GRP_S5_O8_VC );
		pRadarAltimeter[1]->SetReference( _V( 0.2651, 3.1652, 13.6946 ), switch_rot );
		pRadarAltimeter[1]->SetMouseRegion( AID_O8, 0.157729f, 0.106310f, 0.201778f, 0.140387f );

		pAnnunciatorLampTest->SetInitialAnimState( 0.5f );
		pAnnunciatorLampTest->DefineGroup( GRP_S18_O8_VC );
		pAnnunciatorLampTest->SetReference( _V( 0.6000, 3.0978, 13.9709 ), switch_rot );
		pAnnunciatorLampTest->SetMouseRegion( AID_O8, 0.775565f, 0.498687f, 0.814904f, 0.530986f );
		pAnnunciatorLampTest->SetSpringLoaded( true, 0 );
		pAnnunciatorLampTest->SetSpringLoaded( true, 2 );

		for (int i = 0; i < SWITCH_COUNT; i++)
		{
			const SwitchDef& d = SWITCHES[i];
			StdSwitch3* p = pRCSSwitch[d.sw];
			p->SetInitialAnimState( 0.5f );
			p->DefineGroup( d.group );
			p->SetReference( _V( d.x, d.y + 0.0128, d.z + 0.0031 ), switch_rot );
			const double u = (d.x - Q_X0) / (Q_X1 - Q_X0);
			const double v = ((d.z - Q_Z0) / (Q_Z1 - Q_Z0)) + 0.003;
			const double du = 0.0125 / (Q_X1 - Q_X0);
			const double dv = 0.0141 / (Q_Z1 - Q_Z0);
			p->SetMouseRegion( AID_O8, static_cast<float>(u - du), static_cast<float>(v - dv), static_cast<float>(u + du), static_cast<float>(v + dv) );
		}
		for (int i = 0; i < TALKBACK_COUNT; i++) pRCSTalkback[TALKBACKS[i].sw]->DefineMeshGroup( GetVCMeshIndex(), TALKBACKS[i].group );
	}

	void PanelO8::Realize()
	{
		DiscreteBundle* pLtgSw = STS()->BundleManager()->CreateBundle( "CABIN_LTG_SW", CABIN_LTG_SW_BUNDLE_LINES );
		pRGlareshieldFlood->ConnectPort( 2, pLtgSw, CabinLighting::SW_PLT_GLARE_BRIGHT );
		pRGlareshieldFlood->ConnectPort( 1, pLtgSw, CabinLighting::SW_PLT_GLARE_VAR );
		pRSeatConsoleFlood->ConnectPort( 2, pLtgSw, CabinLighting::SW_PLT_SEAT );
		pRSeatConsoleFlood->ConnectPort( 0, pLtgSw, CabinLighting::SW_PLT_CONSOLE );
		DiscreteBundle* pLtgKnob = STS()->BundleManager()->CreateBundle( "CABIN_LTG_KNOB", CABIN_LTG_KNOB_BUNDLE_LINES );
		pRGlareshieldDim->Connect( pLtgKnob, CabinLighting::KNOB_PLT_GLARE );
		pRSeatConsoleDim->Connect( pLtgKnob, CabinLighting::KNOB_PLT_SEAT );
		DiscreteBundle* pLtgPanel = STS()->BundleManager()->CreateBundle( "CABIN_LTG_PANEL", CABIN_LTG_PANEL_BUNDLE_LINES );
		pPanelRightCenter->Connect( pLtgPanel, cabinlight::PNL_RIGHT_CTR - 1 );
		pPanelRightOverhead->Connect( pLtgPanel, cabinlight::PNL_RIGHT_OVHD - 1 );

		discsignals::DiscreteBundle* pBundle = STS()->BundleManager()->CreateBundle( "RDR_ALT", 16 );
		pRadarAltimeter[0]->ConnectPort( 1, pBundle, 0 );
		pRadarAltimeter[1]->ConnectPort( 1, pBundle, 1 );

		pBundle = STS()->BundleManager()->CreateBundle( "ACA", 16 );
		pAnnunciatorLampTest->ConnectPort( 2, pBundle, 8 );
		pAnnunciatorLampTest->ConnectPort( 0, pBundle, 9 );

		// the lines of the switches of the valves, read by the model (RCSFeed)
		discsignals::DiscreteBundle* rcsBundle[BUNDLE_COUNT];
		for (int b = 0; b < BUNDLE_COUNT; b++)
		{
			char name[32];
			sprintf_s( name, sizeof( name ), "RCSFEED_SW_%d", b );
			rcsBundle[b] = STS()->BundleManager()->CreateBundle( name, BUNDLE_LINES );
		}
		for (int i = 0; i < SWITCH_COUNT; i++)
		{
			const int sw = SWITCHES[i].sw;
			pRCSSwitch[sw]->ConnectPort( 0, rcsBundle[BundleOf( sw )], LineClose( sw ) );
			pRCSSwitch[sw]->ConnectPort( 2, rcsBundle[BundleOf( sw )], LineOpen( sw ) );
		}
		for (int b = 0; b < BUNDLE_COUNT; b++)
		{
			char name[32];
			sprintf_s( name, sizeof( name ), "RCSFEED_TB_%d", b );
			rcsBundle[b] = STS()->BundleManager()->CreateBundle( name, BUNDLE_LINES );
		}
		for (int i = 0; i < TALKBACK_COUNT; i++)
		{
			const int sw = TALKBACKS[i].sw;
			pRCSTalkback[sw]->SetInput( 0, rcsBundle[BundleOf( sw )], LineOpen( sw ), TB_OP );
			pRCSTalkback[sw]->SetInput( 1, rcsBundle[BundleOf( sw )], LineClose( sw ), TB_CL );
		}

		AtlantisPanel::Realize();
	}

	void PanelO8::RegisterVC()
	{
		AtlantisPanel::RegisterVC();

		VECTOR3 ofs = STS()->GetOrbiterCoGOffset() + VC_OFFSET;

		oapiVCRegisterArea( AID_O8, PANEL_REDRAW_NEVER, PANEL_MOUSE_ONREPLAY | PANEL_MOUSE_LBDOWN | PANEL_MOUSE_LBUP | PANEL_MOUSE_LBPRESSED );
		oapiVCSetAreaClickmode_Quadrilateral( AID_O8,
			_V( 0.202423, 3.1858, 13.6083 ) + ofs, _V( 0.710853, 3.1858, 13.6083 ) + ofs,
			_V( 0.202423, 3.01485, 14.3133 ) + ofs, _V( 0.710853, 3.01474, 14.3133 ) + ofs );
	}

}
