// Selector VC component: rotary switch with one output line per position (see F9Selector.h).
#include "F9Selector.h"
#include "../Atlantis.h"
#include <cassert>
#include <cmath>


namespace vc
{
	constexpr double TURNS = 720.0;// rotation of the animation [deg]: the pose is periodic, one component with two turns covers every start angle


	F9Selector::F9Selector( Atlantis* _sts, const std::string& _ident, int positions, int defaultPosition ):AtlantisVCComponent( _sts, _ident ),
		count(positions), index(defaultPosition), defaultIndex(defaultPosition), restDeg(0.0), startDeg(0.0), stepDeg(30.0), grpIndex((UINT)-1), rot(NULL), anim((UINT)-1)
	{
		assert( (positions > 1) && (positions <= 10) && "F9Selector.positions" );
	}

	F9Selector::~F9Selector()
	{
		if (rot) delete rot;
	}

	bool F9Selector::OnParseLine( const char* line )
	{
		int tmp = -1;
		sscanf_s( line, "%d", &tmp );
		if ((tmp >= 0) && (tmp < count)) index = tmp;
		return true;
	}

	bool F9Selector::GetStateString( unsigned long ulBufferSize, char* pszBuffer )
	{
		sprintf_s( pszBuffer, ulBufferSize, "%d", index );
		return true;
	}

	void F9Selector::SetAngles( double rest, double start, double step )
	{
		restDeg = rest;
		startDeg = start;
		stepDeg = step;
	}

	void F9Selector::Connect( DiscreteBundle* pBundle, unsigned short firstLine )
	{
		for (int i = 0; i < count; i++) output[i].Connect( pBundle, firstLine + i );
	}

	void F9Selector::DefineVCAnimations( UINT vc_idx )
	{
		assert( bHasReference && "F9Selector.bHasReference" );
		assert( bHasDirection && "F9Selector.bHasDirection" );
		rot = new MGROUP_ROTATE( vc_idx, &grpIndex, 1, GetReference(), GetDirection(), static_cast<float>(TURNS * RAD) );
		anim = STS()->CreateAnimation( 0.0 );
		STS()->AddAnimationComponent( anim, 0.0, 1.0, rot );
		VerifyAnimations();
		OnPositionChange();
	}

	void F9Selector::Realize( void )
	{
		AtlantisVCComponent::Realize();
		OnPositionChange();
	}

	void F9Selector::OnPositionChange( void )
	{
		for (int i = 0; i < count; i++)
		{
			if (i == index) output[i].SetLine();
			else output[i].ResetLine();
		}
		if (anim != (UINT)-1)
		{
			double th = fmod( (startDeg + (stepDeg * index)) - restDeg, 360.0 );
			if (th < 0.0) th += 360.0;
			SetAnimation( anim, th / TURNS );
		}
	}

	bool F9Selector::OnMouseEvent( int _event, float x, float y )
	{
		if (_event & PANEL_MOUSE_LBDOWN)
		{
			const int old = index;
			if (x > 0.5f) index = (index < (count - 1)) ? (index + 1) : index;
			else index = (index > 0) ? (index - 1) : index;
			if (index != old) OnPositionChange();
			return true;
		}
		return false;
	}
}
