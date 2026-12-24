/****************************************************************************
  This file is part of Space Shuttle Vessel

  Checklist connector

  Replaces the Project Apollo - NASSP MFDConnector / PanelConnector pair.
  See ChecklistConnector.h.


  Space Shuttle Vessel is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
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
#include "ChecklistConnector.h"
#include "ChecklistState.h"
#include "ChecklistController.h"
#include "../Atlantis.h"
#include "../vc/BasicSwitch.h"
#include "../vc/BasicRotarySwitch.h"
#include "../vc/CircuitBreaker.h"
#include "../vc/SelectorWheel.h"
#include <PanelGroup.h>
#include <set>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>


namespace
{
	std::string Trim( const std::string &s )
	{
		const char *ws = " \t\r\n";
		size_t b = s.find_first_not_of( ws );
		if (b == std::string::npos) return "";
		size_t e = s.find_last_not_of( ws );
		return s.substr( b, e - b + 1 );
	}

	// log each missing item only once, so a bad name doesn't flood Orbiter.log
	void WarnMissing( const char *n )
	{
		static std::set<std::string> warned;
		if (warned.insert( n ).second)
			oapiWriteLogV( "(SSV_OV) [WARNING] Checklist: panel item \"%s\" not found", n );
	}

	void WarnNoPosition( const char *n )
	{
		static std::set<std::string> warned;
		if (warned.insert( n ).second)
			oapiWriteLogV( "(SSV_OV) [WARNING] Checklist: no VC position for panel item \"%s\", it can't be flashed", n );
	}

	// ---------------------------------------------------------------
	// Flash marker: a see-through glowing box drawn around the item.
	// Change the size/colour here.
	// ---------------------------------------------------------------
	const float MARKER_HALFSIZE = 0.018f;// [m] half the box edge (box is 3.6 cm)
	const double MARKER_BLINK_PERIOD = 0.8;// [s] one on+off cycle
	const double MARKER_BLINK_ON = 0.5;// [s] of each cycle the box is visible
	const double HOLD_TIME = 1.0;// [s] how long auto execute holds a spring-loaded switch

	const MATERIAL MARKER_MATERIAL = {
		{1.0f, 0.85f, 0.1f, 0.45f},// diffuse (alpha = see-through)
		{1.0f, 0.85f, 0.1f, 0.45f},// ambient
		{0.0f, 0.0f, 0.0f, 1.0f},// specular
		{1.0f, 0.75f, 0.0f, 1.0f},// emissive (glow, visible in the dark)
		0.0f };

	MESHHANDLE CreateMarkerMesh( void )
	{
		// cube, 4 vertices per face so each face has its own normal
		NTVERTEX vtx[24];
		WORD idx[72];
		const float h = MARKER_HALFSIZE;
		static const float su[4] = { -1, 1, 1, -1 };
		static const float sv[4] = { -1, -1, 1, 1 };
		for (int f = 0; f < 6; f++)
		{
			const int a = f / 2;// face normal along axis a
			const float sgn = (f % 2) ? -1.0f : 1.0f;
			const int ua = (a + 1) % 3;// axes spanning the face
			const int va = (a + 2) % 3;
			for (int k = 0; k < 4; k++)
			{
				float c[3], nn[3] = { 0, 0, 0 };
				c[a] = sgn * h;
				c[ua] = su[k] * h;
				c[va] = sv[k] * h;
				nn[a] = sgn;
				NTVERTEX &p = vtx[f * 4 + k];
				p.x = c[0]; p.y = c[1]; p.z = c[2];
				p.nx = nn[0]; p.ny = nn[1]; p.nz = nn[2];
				p.tu = 0.0f; p.tv = 0.0f;
			}
			// both windings, so the box shows whichever way the faces are culled
			const WORD b = (WORD)(f * 4);
			WORD *q = idx + f * 12;
			q[0] = b; q[1] = b + 1; q[2] = b + 2;
			q[3] = b; q[4] = b + 2; q[5] = b + 3;
			q[6] = b; q[7] = b + 2; q[8] = b + 1;
			q[9] = b; q[10] = b + 3; q[11] = b + 2;
		}
		MESHGROUP grp;
		memset( &grp, 0, sizeof(grp) );
		grp.Vtx = vtx;
		grp.nVtx = 24;
		grp.Idx = idx;
		grp.nIdx = 72;
		grp.MtrlIdx = (DWORD)-1;// set below, once the material is added
		grp.TexIdx = (DWORD)-1;// no texture (0 would mean texture 1 to the D3D9 client)
		MESHHANDLE hMesh = oapiCreateMesh( 1, &grp );
		if (hMesh)
		{
			MATERIAL mat = MARKER_MATERIAL;
			DWORD m = oapiAddMaterial( hMesh, &mat );
			MESHGROUP *g = oapiMeshGroup( hMesh, (DWORD)0 );
			if (g) g->MtrlIdx = m;
		}
		return hMesh;
	}
}


ChecklistConnector::ChecklistConnector()
	: sts( nullptr ), ctrl( nullptr ), pulseSwitch( nullptr ), pulseRelease( 0 ), pulseEnd( 0.0 ),
	hMarkerTpl( NULL ), markerIdx( (UINT)-1 ),
	markerPos( _V( 0.0, 0.0, 0.0 ) ), markerNextCheck( 0.0 ), markerShown( false )
{
}

ChecklistConnector::~ChecklistConnector()
{
	ReleaseMarker();
	if (hMarkerTpl) oapiDeleteMesh( hMarkerTpl );
	hMarkerTpl = NULL;
}

void ChecklistConnector::Connect( Atlantis *vessel, ChecklistController *controller )
{
	sts = vessel;
	ctrl = controller;
}


// -------------------------------------------------------------------
// Panel side
// -------------------------------------------------------------------

vc::BasicVCComponent<Atlantis> *ChecklistConnector::FindComponent( const char *n, vc::BasicPanel<Atlantis> **owner )
{
	if (!sts || !n || !n[0]) return nullptr;

	std::string s( n );
	std::string panel;
	std::string id;
	size_t c = s.find( ':' );
	if (c == std::string::npos) id = Trim( s );
	else
	{
		panel = Trim( s.substr( 0, c ) );
		id = Trim( s.substr( c + 1 ) );
	}

	vc::PanelGroup<Atlantis> *groups[] = {
		sts->pgForward, sts->pgLeft, sts->pgCenter, sts->pgRight, sts->pgOverhead,
		sts->pgOverheadAft, sts->pgAftPort, sts->pgAft, sts->pgAftStbd };

	for (auto g : groups)
	{
		if (!g) continue;
		if (panel.empty()) continue;
		vc::BasicPanel<Atlantis>* pnl = g->GetPanel( panel );
		if (!pnl) continue;
		vc::BasicVCComponent<Atlantis>* p = pnl->FindComponentByName( id );
		if (p && owner) *owner = pnl;
		if (p) return p;
	}
	return nullptr;
}

bool ChecklistConnector::Exists( const char *n )
{
	return FindComponent( n ) != nullptr;
}

bool ChecklistConnector::SetFlashing( const char *n, bool flash )
{
	if (!n) return false;
	// the marker itself is moved/blinked in UpdateMarker()
	if (flash) flashingItem = n;
	else if (flashingItem == n) flashingItem.clear();
	return true;
}

bool ChecklistConnector::GetFlashing( const char *n )
{
	return n && (flashingItem == n);
}

bool ChecklistConnector::PulseState( const char *n, int value, const char *text )
{
	vc::BasicVCComponent<Atlantis> *p = FindComponent( n );
	if (!p)
	{
		WarnMissing( n );
		return false;
	}
	// only toggle switches have spring-loaded positions
	vc::BasicSwitch *sw = dynamic_cast<vc::BasicSwitch*>(p);
	if (!sw) return false;

	// already holding it: done
	if (pulseSwitch == p) return true;
	// holding another one: let go of it first
	if (pulseSwitch) pulseEnd = 0.0, UpdateHold();

	const unsigned short before = sw->GetPosition();
	char buf[64];
	if (text && text[0]) sprintf_s( buf, sizeof(buf), "%s", text );
	else
	{
		if ((value < 0) || (value >= sw->GetNumPositions())) return false;
		sprintf_s( buf, sizeof(buf), "[%d]", value );
	}
	if (!sw->OnParseLine( buf )) return false;

	pulseSwitch = p;
	pulseRelease = before;
	pulseEnd = oapiGetSimTime() + HOLD_TIME;
	return true;
}

namespace
{
	// identifies one step (same switch in two steps = two keys)
	std::string HoldKey( const ChecklistItem &step )
	{
		char buf[32];
		sprintf_s( buf, sizeof(buf), "%d/%d/", step.group, step.index );
		return std::string( buf ) + step.item;
	}
}

void ChecklistConnector::LatchHold( const ChecklistItem &step )
{
	holdLatch = HoldKey( step );
}

bool ChecklistConnector::IsHoldLatched( const ChecklistItem &step ) const
{
	return step.item[0] && (holdLatch == HoldKey( step ));
}

void ChecklistConnector::UpdateHold()
{
	if (!pulseSwitch) return;
	if (oapiGetSimTime() < pulseEnd) return;

	if (vc::BasicSwitch *sw = dynamic_cast<vc::BasicSwitch*>(pulseSwitch))
	{
		if (sw->GetPosition() != pulseRelease)
		{
			char buf[16];
			sprintf_s( buf, sizeof(buf), "[%d]", pulseRelease );
			sw->OnParseLine( buf );
		}
	}
	pulseSwitch = nullptr;
}

bool ChecklistConnector::GetItemPosition( const char *n, VECTOR3 &pos )
{
	vc::BasicPanel<Atlantis> *owner = nullptr;
	vc::BasicVCComponent<Atlantis> *p = FindComponent( n, &owner );
	if (!p || !owner) return false;

	// the mesh the component's animations act on
	UINT mesh = owner->HasOwnVCMesh() ? owner->GetVCMeshIndex() : sts->mesh_vc;
	if (mesh == (UINT)-1) return false;
	VECTOR3 ofs;
	if (!sts->GetMeshOffset( mesh, ofs )) return false;

	// best: the centre of the component's own mesh group (the switch lever,
	// cover, knob, wheel or breaker), from the mesh template
	UINT grp = (UINT)-1;
	if (vc::BasicSwitch *sw = dynamic_cast<vc::BasicSwitch*>(p)) grp = sw->GetGroupIndex();
	else if (vc::BasicRotarySwitch *rs = dynamic_cast<vc::BasicRotarySwitch*>(p)) grp = rs->GetGroupIndex();
	else if (vc::CircuitBreaker *cb = dynamic_cast<vc::CircuitBreaker*>(p)) grp = cb->GetGroupIndex();
	else if (vc::SelectorWheel *wh = dynamic_cast<vc::SelectorWheel*>(p)) grp = wh->GetGroupIndex();

	MESHHANDLE hMesh = sts->GetMeshTemplate( mesh );
	if (hMesh && (grp != (UINT)-1) && (grp < (UINT)oapiMeshGroupCount( hMesh )))
	{
		MESHGROUP *g = oapiMeshGroup( hMesh, (DWORD)grp );
		if (g && g->nVtx)
		{
			VECTOR3 c = _V( 0.0, 0.0, 0.0 );
			for (DWORD i = 0; i < g->nVtx; i++) c += _V( g->Vtx[i].x, g->Vtx[i].y, g->Vtx[i].z );
			pos = ofs + c / (double)g->nVtx;
			return true;
		}
	}

	// fallback: the animation pivot ("reference"). Only a rough guide, as
	// panels often reuse one point on a row's hinge line for every switch.
	const VECTOR3 &ref = p->GetReference();
	if ((ref.x != 0.0) || (ref.y != 0.0) || (ref.z != 0.0))
	{
		pos = ofs + ref;
		return true;
	}

	return false;
}

void ChecklistConnector::UpdateMarker()
{
	if (!sts) return;

	if (flashingItem.empty())
	{
		// nothing to flash: hide
		if ((markerIdx != (UINT)-1) && markerShown) sts->SetMeshVisibilityMode( markerIdx, MESHVIS_NEVER );
		markerShown = false;
		markerItem.clear();
		return;
	}

	// (re)place the marker when the item changes, and once a second in case
	// the meshes moved (centre of gravity changes)
	const double now = oapiGetSysTime();
	if ((flashingItem != markerItem) || (now >= markerNextCheck))
	{
		markerNextCheck = now + 1.0;
		markerItem = flashingItem;

		VECTOR3 pos;
		if (!GetItemPosition( flashingItem.c_str(), pos ))
		{
			if (Exists( flashingItem.c_str() )) WarnNoPosition( flashingItem.c_str() );
			if ((markerIdx != (UINT)-1) && markerShown) sts->SetMeshVisibilityMode( markerIdx, MESHVIS_NEVER );
			markerShown = false;
			markerPos = _V( 0.0, 0.0, 0.0 );
			return;
		}

		if ((markerIdx == (UINT)-1) || (length( pos - markerPos ) > 1e-4))
		{
			if (!hMarkerTpl) hMarkerTpl = CreateMarkerMesh();
			if (!hMarkerTpl) return;

			// InsertMesh replaces the mesh in our slot, so the index stays the same
			if (markerIdx == (UINT)-1) markerIdx = sts->AddMesh( hMarkerTpl, &pos );
			else sts->InsertMesh( hMarkerTpl, markerIdx, &pos );
			markerPos = pos;
			sts->SetMeshVisibilityMode( markerIdx, MESHVIS_NEVER );
			markerShown = false;
		}
	}
	else if (length( markerPos ) == 0.0) return;// item has no position

	if (markerIdx == (UINT)-1) return;

	// blink in real time, so it also blinks when paused or time accelerated
	const bool on = fmod( now, MARKER_BLINK_PERIOD ) < MARKER_BLINK_ON;
	if (on != markerShown)
	{
		sts->SetMeshVisibilityMode( markerIdx, on ? MESHVIS_VC : MESHVIS_NEVER );
		markerShown = on;
	}
}

void ChecklistConnector::ReleaseMarker()
{
	if (sts && (markerIdx != (UINT)-1)) sts->DelMesh( markerIdx );
	markerIdx = (UINT)-1;
	markerShown = false;
	markerItem.clear();
	markerPos = _V( 0.0, 0.0, 0.0 );
}

int ChecklistConnector::GetState( const char *n )
{
	vc::BasicVCComponent<Atlantis> *p = FindComponent( n );
	if (!p)
	{
		WarnMissing( n );
		return -1;
	}

	if (vc::BasicSwitch *sw = dynamic_cast<vc::BasicSwitch*>(p))
		return sw->GetPosition();
	if (vc::BasicRotarySwitch *rs = dynamic_cast<vc::BasicRotarySwitch*>(p))
		return rs->GetPosition();

	// anything else: derive from the state string
	char buf[64];
	if (!p->GetStateString( sizeof(buf), buf )) return -1;
	if (dynamic_cast<vc::CircuitBreaker*>(p))
		return (_stricmp( buf, "CLOSED" ) == 0) ? 1 : 0;
	if (buf[0] == '[') return atoi( buf + 1 );
	// thumbwheels/pushwheels report the digit itself ("5")
	if ((buf[0] >= '0') && (buf[0] <= '9') && (strspn( buf, "0123456789" ) == strlen( buf ))) return atoi( buf );
	return -1;
}

bool ChecklistConnector::GetStateString( const char *n, char *buffer, unsigned long len )
{
	vc::BasicVCComponent<Atlantis> *p = FindComponent( n );
	if (!p)
	{
		WarnMissing( n );
		return false;
	}
	if (vc::BasicSwitch *sw = dynamic_cast<vc::BasicSwitch*>(p))
	{
		// not GetStateString(): it refuses for fully spring loaded switches
		// (e.g. C3 CAUTION/WARNING MEMORY), which are the held (H) steps
		const unsigned short pos = sw->GetPosition();
		if (sw->GetLabel( pos ).empty()) sprintf_s( buffer, len, "[%d]", pos );
		else sprintf_s( buffer, len, "%s", sw->GetLabel( pos ).c_str() );
		return true;
	}
	return p->GetStateString( len, buffer );
}

bool ChecklistConnector::IsAtTarget( const char *n, int position, const char *positionText )
{
	if (positionText && positionText[0])
	{
		char label[64] = {};
		if (!GetStateString( n, label, sizeof(label) )) return false;
		const int actual = (positionText[0] == '[') ? GetState( n ) : -1;
		return checklist::PositionMatches( actual, label, position, positionText );
	}
	return checklist::PositionMatches( GetState( n ), nullptr, position, nullptr );
}

bool ChecklistConnector::SetState( const char *n, int value, bool guard, bool hold )
{
	if (value < 0) return false;

	// Spring loaded (held) positions would be left latched by setting them
	// here, so those steps have to be done by hand.
	if (hold) return false;
	(void)guard;// SSV switch covers are separate components; list the cover as its own step

	vc::BasicVCComponent<Atlantis> *p = FindComponent( n );
	if (!p)
	{
		WarnMissing( n );
		return false;
	}

	char buf[16];
	sprintf_s( buf, sizeof(buf), "[%d]", value );

	if (vc::BasicSwitch *sw = dynamic_cast<vc::BasicSwitch*>(p))
	{
		if (value >= sw->GetNumPositions()) return false;
		if (sw->GetPosition() == value) return true;
		return sw->OnParseLine( buf );// calls OnPositionChange(): outputs, animation, sound
	}
	if (vc::BasicRotarySwitch *rs = dynamic_cast<vc::BasicRotarySwitch*>(p))
	{
		if (value >= rs->GetNumPositions()) return false;
		if (rs->GetPosition() == value) return true;
		if (!rs->OnParseLine( buf )) return false;
		rs->OnPositionChange( static_cast<unsigned short>(value) );// OnParseLine doesn't do this for rotaries
		return true;
	}

	// TODO: circuit breakers and other components need a public runtime setter
	// (CircuitBreaker::OnParseLine() doesn't move the animation).
	return false;
}

bool ChecklistConnector::SetStateText( const char *n, const char *text )
{
	if (!text || !text[0]) return false;
	vc::BasicVCComponent<Atlantis> *p = FindComponent( n );
	if (!p)
	{
		WarnMissing( n );
		return false;
	}

	if (IsAtTarget( n, -1, text )) return true;

	if (vc::BasicSwitch *sw = dynamic_cast<vc::BasicSwitch*>(p))
		return sw->OnParseLine( text );
	if (vc::BasicRotarySwitch *rs = dynamic_cast<vc::BasicRotarySwitch*>(p))
	{
		if (!rs->OnParseLine( text )) return false;
		rs->OnPositionChange( rs->GetPosition() );
		return true;
	}
	return false;// see SetState()
}


// -------------------------------------------------------------------
// Checklist side
// -------------------------------------------------------------------

bool ChecklistConnector::ChecklistAutocomplete( bool yesno )
{
	if (!ctrl) return false;
	ctrl->autoComplete( yesno );
	return true;
}

bool ChecklistConnector::ChecklistAutocomplete()
{
	return ctrl ? ctrl->autoComplete() : false;
}

ChecklistItem *ChecklistConnector::GetChecklistItem( int group, int index )
{
	return ctrl ? ctrl->getChecklistItem( group, index ) : nullptr;
}

std::vector<ChecklistGroup> *ChecklistConnector::GetChecklistList()
{
	return ctrl ? ctrl->getChecklistList() : nullptr;
}

bool ChecklistConnector::failChecklistItem( ChecklistItem *in )
{
	return ctrl ? ctrl->failChecklistItem( in ) : false;
}

bool ChecklistConnector::completeChecklistItem( ChecklistItem *in )
{
	return ctrl ? ctrl->completeChecklistItem( in ) : false;
}

bool ChecklistConnector::gotoChecklistItem( ChecklistItem *in )
{
	return ctrl ? ctrl->gotoChecklistItem( in ) : false;
}

bool ChecklistConnector::undoChecklistItem()
{
	return ctrl ? ctrl->undoChecklistItem() : false;
}

char *ChecklistConnector::checklistName()
{
	return ctrl ? ctrl->activeName() : nullptr;
}

bool ChecklistConnector::RetrieveChecklist( ChecklistContainer *input )
{
	return ctrl ? ctrl->retrieveChecklistContainer( input ) : false;
}

bool ChecklistConnector::GetChecklistFlashing()
{
	return ctrl ? ctrl->getFlashing() : false;
}

void ChecklistConnector::SetChecklistFlashing( bool f )
{
	if (ctrl) ctrl->setFlashing( f );
}

bool ChecklistConnector::GetAutoExecute()
{
	return ctrl ? ctrl->autoExecute() : false;
}

void ChecklistConnector::SetAutoExecute( bool autoExec )
{
	if (ctrl) ctrl->autoExecute( autoExec );
}

bool ChecklistConnector::GetVariable( int index, char *value )
{
	return ctrl ? ctrl->getVariable( index, value ) : false;
}

double ChecklistConnector::GetMET()
{
	if (ctrl && ctrl->isMissionTimeValid()) return ctrl->getMissionTime();// T-minus before liftoff
	return sts ? sts->GetMET() : 0.0;
}
