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
	namespace
	{
		constexpr double MIN_REDRAW = 1.0e-5;// [share of the scale] the needle is written again when it moved by more than this
	}

	StandardCurvedMechMeter::StandardCurvedMechMeter( Atlantis* _sts, const string& _ident ):BasicMechMeter( _sts, _ident )
	{
		needleVel = 0.0;
		state = 0.0;
		meshIdx = (UINT)(-1);
		shownDev = NULL;
		shownState = -1.0;
		logged = false;
	}

	StandardCurvedMechMeter::~StandardCurvedMechMeter()
	{
	}

	void StandardCurvedMechMeter::DefineVCAnimations( UINT vc_idx )
	{
#if _DEBUG
		oapiWriteLogV( "Standard Curved Mech Meter[%s]:\tDefine VC Animations()", GetQualifiedIdentifier().c_str() );
#endif
		// no animation of Orbiter (its pivot was seen far from the one that is given: the needles of the panels F9, O2 and O3 were away from their dials and tapes): the needle is placed by ShowNeedle
		meshIdx = vc_idx;
		state = InitialAnimState();
		nativeVtx.clear();
		shownDev = NULL;
		shownState = -1.0;
		return;
	}

	void StandardCurvedMechMeter::ShowNeedle( void )
	{
		if ((meshIdx == (UINT)(-1)) || (grpIndex == (UINT)(-1))) return;
		VISHANDLE vis = STS()->Get_vis();
		if (vis == 0)
		{
			shownDev = NULL;
			return;
		}
		DEVMESHHANDLE hDev = STS()->GetDevMesh( vis, meshIdx );
		if (hDev == NULL)
		{
			shownDev = NULL;
			return;
		}
		if (nativeVtx.empty())
		{
			MESHHANDLE hTemplate = STS()->GetMeshTemplate( meshIdx );
			MESHGROUP* g = (hTemplate != NULL) ? oapiMeshGroup( hTemplate, grpIndex ) : NULL;
			if ((g == NULL) || (g->nVtx == 0) || (g->Vtx == NULL)) return;
			nativeVtx.assign( g->Vtx, g->Vtx + g->nVtx );
		}
		if ((hDev == shownDev) && (fabs( state - shownState ) < MIN_REDRAW)) return;

		// the mesh file has the needle at the initial state of the animation; the turn is the rest of the scale, about the axis through the reference point
		const double angle = (state - InitialAnimState()) * motionrange * RAD;
		const double c = cos( angle ), s = sin( angle );
		const VECTOR3 axis = Normalize( GetDirection() );
		const VECTOR3 ref = GetReference();
		std::vector<NTVERTEX> out( nativeVtx );
		for (NTVERTEX& v : out)
		{
			const VECTOR3 p = _V( v.x, v.y, v.z ) - ref;
			const VECTOR3 pr = (p * c) + (crossp( axis, p ) * s) + (axis * (dotp( axis, p ) * (1.0 - c)));
			v.x = static_cast<float>(ref.x + pr.x);
			v.y = static_cast<float>(ref.y + pr.y);
			v.z = static_cast<float>(ref.z + pr.z);
			const VECTOR3 n = _V( v.nx, v.ny, v.nz );
			const VECTOR3 nr = (n * c) + (crossp( axis, n ) * s) + (axis * (dotp( axis, n ) * (1.0 - c)));
			v.nx = static_cast<float>(nr.x);
			v.ny = static_cast<float>(nr.y);
			v.nz = static_cast<float>(nr.z);
		}
		GROUPEDITSPEC ges;
		ges.flags = GRPEDIT_VTXCRD | GRPEDIT_VTXNML;
		ges.UsrFlag = 0;
		ges.Vtx = out.data();
		ges.nVtx = static_cast<DWORD>(out.size());
		ges.vIdx = NULL;
		if (oapiEditMeshGroup( hDev, grpIndex, &ges ) == 0)
		{
			shownDev = hDev;
			shownState = state;
			if (!logged)
			{
				logged = true;
				oapiWriteLogV( "(SSV_OV) [INFO] Meter %s: needle of the group %u of the mesh %u is placed by the module (%u vertices)", GetQualifiedIdentifier().c_str(), grpIndex, meshIdx, static_cast<unsigned int>(out.size()) );
			}
		}
		return;
	}

	void StandardCurvedMechMeter::OnPostStep( double simt, double simdt, double mjd )
	{
		// the needle of an analog meter has inertia and a little elasticity: it accelerates, slows down, passes the value a little and settles; at the ends of
		// the scale it hits the stop and bounces. A spring and a damper (1 Hz, damping 0.7: an overshoot of about 5%), in the real time
		// (the sim time can be accelerated), in small steps so that it does not depend on the frame rate. [E] the values of the meters of the orbiter are not published
		if (simdt <= 0.0) return;
		constexpr double W = 2.0 * 3.14159265358979 * 1.0;// [rad/s]
		constexpr double Z = 0.7;
		constexpr double REST = 0.25;// share of the speed that stays after the hit of the stop
		const double tgt = range( 0.0, input.GetVoltage() / 5.0, 1.0 );
		double x = state;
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
		state = x;
		ShowNeedle();
		return;
	}
}
