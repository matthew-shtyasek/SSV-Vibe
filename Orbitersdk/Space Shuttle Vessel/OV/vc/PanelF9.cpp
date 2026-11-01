/******* SSV File Modification Notice *******
Date         Developer
2020/06/20   GLS
2020/06/23   GLS
2021/06/02   GLS
2021/08/24   GLS
2022/03/24   GLS
2022/03/26   GLS
2022/04/20   GLS
2022/08/05   GLS
2022/09/29   GLS
2024/12/30   GLS
********************************************/
#include "PanelF9.h"
#include "../Atlantis.h"
#include "../ParameterValues.h"
#include "vc_defs.h"
#include "../meshres_vc_f9.h"
#include "StandardCurvedMechMeter.h"
#include "F9Selector.h"


namespace vc
{
	PanelF9::PanelF9( Atlantis* _sts ):AtlantisPanel( _sts, "F9" )
	{
		DefineMesh( MESHNAME_PANELF9 );

		Add( pACVoltsMeter = new StandardCurvedMechMeter( _sts, "AC VOLTS METER" ) );
		Add( pDCVoltsMeter = new StandardCurvedMechMeter( _sts, "DC VOLTS METER" ) );
		Add( pDCAmpsMeter = new StandardCurvedMechMeter( _sts, "DC AMPS METER" ) );
		Add( pACSelect = new F9Selector( _sts, "AC VOLTS SELECT", 9, 4 ) );
		Add( pDCSelect = new F9Selector( _sts, "DC VOLTS AMPS SELECT", 10, 5 ) );
	}

	PanelF9::~PanelF9()
	{
	}

	void PanelF9::DefineVC()
	{
		AddAIDToMouseEventList( AID_F9 );

		// the geometry is taken from the mesh and the texture of the panel (the dials are 90 to 130 V, 20 to 45 V and 0 to 500 A over about 245 degrees, the needles
		// rest at the lower left; the selectors have the pointer at the left at rest, ticks every 30 degrees)
		const VECTOR3 normal = _V( 0.0045, 0.251, -0.968 );// to the user
		pACVoltsMeter->DefineNeedleGroup( GRP_M1_F9_VC );
		pACVoltsMeter->SetInitialAnimState( 0.0 );
		pACVoltsMeter->SetMotionRange( 245.0 );
		pACVoltsMeter->SetReference( _V( 1.11342, 2.10078, 14.7125 ), normal );
		pDCVoltsMeter->DefineNeedleGroup( GRP_M2_F9_VC );
		pDCVoltsMeter->SetInitialAnimState( 0.0 );
		pDCVoltsMeter->SetMotionRange( 245.0 );
		pDCVoltsMeter->SetReference( _V( 1.02053, 2.01597, 14.6905 ), normal );
		pDCAmpsMeter->DefineNeedleGroup( GRP_M3_F9_VC );
		pDCAmpsMeter->SetInitialAnimState( 0.0 );
		pDCAmpsMeter->SetMotionRange( 245.0 );
		pDCAmpsMeter->SetReference( _V( 1.08702, 2.01558, 14.6905 ), normal );

		pACSelect->DefineGroup( GRP_S1_F9_VC );
		pACSelect->SetReference( _V( 1.0282, 2.0923, 14.7111 ), normal );
		pACSelect->SetAngles( 270.0, 240.0, 30.0 );
		pACSelect->SetMouseRegion( AID_F9, 0.1700f, 0.0500f, 0.5500f, 0.3700f );// around the knob (its center is at 0.36, 0.21), larger than the knob: the click on the left half turns it down, on the right half up
		pDCSelect->DefineGroup( GRP_S2_F9_VC );
		pDCSelect->SetReference( _V( 1.0379, 1.9188, 14.6656 ), normal );
		pDCSelect->SetAngles( 270.0, 210.0, 30.0 );
		pDCSelect->SetMouseRegion( AID_F9, 0.2500f, 0.6000f, 0.7000f, 0.9900f );// around the knob (its center is at 0.47, 0.81)
		return;
	}

	void PanelF9::RegisterVC()
	{
		AtlantisPanel::RegisterVC();

		VECTOR3 ofs = STS()->GetOrbiterCoGOffset() + VC_OFFSET;

		oapiVCRegisterArea( AID_F9, PANEL_REDRAW_NEVER, PANEL_MOUSE_ONREPLAY | PANEL_MOUSE_LBDOWN | PANEL_MOUSE_LBUP | PANEL_MOUSE_LBPRESSED );
		oapiVCSetAreaClickmode_Quadrilateral( AID_F9,
			_V( 0.949898, 2.15454, 14.7274 ) + ofs, _V( 1.17864, 2.15454, 14.7274 ) + ofs,
			_V( 0.951728, 1.83612, 14.6439 ) + ofs, _V( 1.12191, 1.88919, 14.6594 ) + ofs );
		return;
	}

	void PanelF9::Realize()
	{
		AtlantisPanel::Realize();

		// the selectors choose what the meters show, the electrical power system reads them and drives the meters (voltage 0 to 5 V = the dial)
		pACSelect->Connect( STS()->BundleManager()->CreateBundle( "F9_SEL1", 16 ), 0 );
		pDCSelect->Connect( STS()->BundleManager()->CreateBundle( "F9_SEL2", 16 ), 0 );
		DiscreteBundle* pMeters = STS()->BundleManager()->CreateBundle( "EPS_METERS", 16 );
		pACVoltsMeter->SetInput( pMeters, 0 );
		pDCVoltsMeter->SetInput( pMeters, 1 );
		pDCAmpsMeter->SetInput( pMeters, 2 );
		return;
	}
}
