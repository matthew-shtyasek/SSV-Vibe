/******* SSV File Modification Notice *******
Date         Developer
2020/03/29   GLS
2020/06/20   GLS
2020/08/24   GLS
2021/08/23   GLS
2021/08/24   GLS
2022/08/05   GLS
2022/09/29   GLS
********************************************/
#include "StandardCurvedMechMeter.h"
#include "../Atlantis.h"
#include <cmath>
#include <MathSSV.h>


namespace vc
{
	StandardCurvedMechMeter::StandardCurvedMechMeter( Atlantis* _sts, const string& _ident ):BasicMechMeter( _sts, _ident )
	{
		needle_rot = NULL;
		needleVel = 0.0;
	}

	StandardCurvedMechMeter::~StandardCurvedMechMeter()
	{
		if (needle_rot) delete needle_rot;
	}

	void StandardCurvedMechMeter::DefineVCAnimations( UINT vc_idx )
	{
#if _DEBUG
		oapiWriteLogV( "Standard Curved Mech Meter[%s]:\tDefine VC Animations()", GetQualifiedIdentifier().c_str() );
#endif

		needle_rot = new MGROUP_ROTATE( vc_idx, &grpIndex, 1, GetReference(), GetDirection(), (float)(motionrange * RAD) );
		anim = STS()->CreateAnimation( InitialAnimState() );
		STS()->AddAnimationComponent( anim, 0.0, 1.0, needle_rot, NULL );
		return;
	}

	void StandardCurvedMechMeter::OnPostStep( double simt, double simdt, double mjd )
	{
		// the needle of an analog meter has inertia and a little elasticity: it accelerates, slows down, passes the value a little and settles; at the ends of
		// the scale it hits the stop and bounces. A spring and a damper (1 Hz, damping 0.7: an overshoot of about 5%, about 1 s to settle), in the real time
		// (the sim time can be accelerated), in small steps so that it does not depend on the frame rate. [E] the values of the meters of the orbiter are not published
		if (simdt <= 0.0) return;
		constexpr double W = 2.0 * 3.14159265358979 * 1.0;// [rad/s]
		constexpr double Z = 0.7;
		constexpr double REST = 0.25;// share of the speed that stays after the hit of the stop
		const double tgt = range( 0.0, input.GetVoltage() / 5.0, 1.0 );
		double x = STS()->GetAnimation( anim );
		double dt = oapiGetSysStep();
		if (dt > 0.1) dt = 0.1;
		if (dt <= 0.0) return;
		const int n = static_cast<int>(ceil( dt / 0.005 ));
		const double h = dt / n;
		for (int i = 0; i < n; i++)
		{
			needleVel += ((W * W * (tgt - x)) - (2.0 * Z * W * needleVel)) * h;
			x += needleVel * h;
			if (x < 0.0)
			{
				x = 0.0;
				needleVel = -needleVel * REST;
			}
			else if (x > 1.0)
			{
				x = 1.0;
				needleVel = -needleVel * REST;
			}
		}
		if ((fabs( tgt - x ) < 1.0e-4) && (fabs( needleVel ) < 1.0e-3))
		{
			x = tgt;
			needleVel = 0.0;
		}
		STS()->SetAnimation( anim, x );
		return;
	}
}
