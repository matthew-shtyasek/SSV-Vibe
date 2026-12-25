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
#include "../APU.h"
#include "../APUModel.h"
#include "../eps/PowerSystem.h"
#include "../RCSFeed.h"
#include "../RMS.h"
#include "../ParameterValues.h"
#include "../dps/SimpleGPCSystem.h"
#include "../dps/IDP.h"
#include "../Atlantis_vc_defs.h"
#include "../vc/Keyboard.h"
#include "../dps/Software/GNC/OrbitDAP.h"
#include "../dps/Software/GNC/OMSBurnSoftware.h"
#include "../vc/BasicSwitch.h"
#include "../vc/BasicRotarySwitch.h"
#include "../vc/CircuitBreaker.h"
#include "../vc/SelectorWheel.h"
#include "../vc/PushButtonIndicator.h"
#include <PanelGroup.h>
#include <set>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <MathSSV.h>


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
		{1.0f, 0.85f, 0.1f, 0.18f},// diffuse (alpha = see-through)
		{1.0f, 0.85f, 0.1f, 0.18f},// ambient
		{0.0f, 0.0f, 0.0f, 1.0f},// specular
		{1.0f, 0.75f, 0.0f, 0.18f},// emissive (glow, visible in the dark)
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
			oapiSetMeshProperty( hMesh, MESHPROPERTY_MODULATEMATALPHA, 1 );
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
    if (n && !_strnicmp(n, "DPS:", 4))
    {
        dps::checklistcommand::Target target;
        return dps::checklistcommand::Parse(n, target);
    }
	return FindComponent( n ) != nullptr;
}

void ChecklistConnector::BeginDPSCommandCheck(const char* item, bool force)
{
    const std::string name = item ? item : "";
    if (!force && name == dpsCommandItem) return;
    dpsCommandItem = name;
    dpsCommandValid = dps::checklistcommand::Parse(name, dpsCommandTarget);
    dpsCommandBaselines.fill(0);
    if (!dpsCommandValid || !sts) return;
    for (unsigned short i = 1; i <= 4; ++i)
        if (const auto* idp = sts->GetIDP(i)) dpsCommandBaselines[i - 1] = idp->GetChecklistCommands().Serial();
}

bool ChecklistConnector::IsDPSCommandAccepted(const char* item) const
{
    if (!sts || !dpsCommandValid || !item || dpsCommandItem != item) return false;
    for (unsigned short i = 1; i <= 4; ++i)
        if (const auto* idp = sts->GetIDP(i))
            if (idp->GetChecklistCommands().AcceptedSince(dpsCommandTarget, dpsCommandBaselines[i - 1])) return true;
    return false;
}

bool ChecklistConnector::GetDPSCommandKey(const char* item, std::string& component, char& key) const
{
    if (!sts || !item || !dpsCommandValid || dpsCommandItem != item || IsDPSCommandAccepted(item)) return false;
    const auto& target = dpsCommandTarget;
    // Prefer the keyboard near the current crew station. IDP/CRT selects
    // which of the four physical IDPs actually receives each keyboard.
    unsigned short keyboards[] = {1, 2, 3};
    const int view = sts->GetVCMode();
    if (view == VC_PLT || view == VC_PANELR4) std::swap(keyboards[0], keyboards[1]);
    else if (view >= VC_STBDSTATION && view <= VC_DOCKCAM) std::swap(keyboards[0], keyboards[2]);
    const char* names[] = {"C2:LH KEYBOARD", "C2:RH KEYBOARD", "R12L:KEYBOARD"};
    for (const unsigned short keyboard : keyboards)
    {
        for (unsigned short id = 1; id <= 4; ++id)
        {
            const auto* idp = sts->GetIDP(id);
            if (!idp || !idp->IsKeyboardSelected(keyboard) || idp->GetMajfunc() != target.function ||
                idp->GetChecklistMajorMode() != target.majorMode) continue;
            if (!dps::checklistcommand::ContextMatches(target, idp->GetMajfunc(), idp->GetChecklistMajorMode(), idp->GetChecklistDisplay()))
            {
                // RESUME is the real key needed to return to the base page.
                if (target.display != dps::checklistcommand::BaseDisplay) continue;
                key = SSV_KEY_RESUME;
            }
            else key = dps::checklistcommand::NextKey(target, idp->GetScratchPadLineScan(), idp->IsCompleteLine());
            if (!key) continue;
            component = names[keyboard - 1];
            return true;
        }
    }
    return false;
}

bool ChecklistConnector::SetFlashing( const char *n, bool flash )
{
	if (!n) return false;
	if (!_strnicmp( n, "SYS:", 4 ))
	{
		if (flash) flashingItem.clear();
		return true;
	}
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
    std::string keyboardComponent;
    char keyboardKey = 0;
    const bool dps = n && !_strnicmp(n, "DPS:", 4);
    if (dps && !GetDPSCommandKey(n, keyboardComponent, keyboardKey)) return false;
	vc::BasicPanel<Atlantis> *owner = nullptr;
	vc::BasicVCComponent<Atlantis> *p = FindComponent(dps ? keyboardComponent.c_str() : n, &owner);
    if (!p && keyboardComponent == "R12L:KEYBOARD")
    {
        keyboardComponent = "R11L:KEYBOARD";
        p = FindComponent(keyboardComponent.c_str(), &owner);
    }
	if (!p || !owner) return false;

	// the mesh the component's animations act on
	UINT mesh = owner->HasOwnVCMesh() ? owner->GetVCMeshIndex() : sts->mesh_vc;
	if (mesh == (UINT)-1) return false;
	VECTOR3 ofs;
	if (!sts->GetMeshOffset( mesh, ofs )) return false;

	// best: the centre of the component's own mesh group (the switch lever,
	// cover, knob, wheel or breaker), from the mesh template
	UINT grp = (UINT)-1;
    const std::string keyId = dps ? keyboardComponent + keyboardKey : "";
    if (dps)
    {
        const auto cached = dpsKeyCenters.find(keyId);
        if (cached != dpsKeyCenters.end()) { pos = ofs + cached->second; return true; }
        if (auto* keyboard = dynamic_cast<vc::Keyboard*>(p)) grp = keyboard->GetKeyGroupIndex(keyboardKey);
    }
	else if (vc::BasicSwitch *sw = dynamic_cast<vc::BasicSwitch*>(p)) grp = sw->GetGroupIndex();
	else if (vc::BasicRotarySwitch *rs = dynamic_cast<vc::BasicRotarySwitch*>(p)) grp = rs->GetGroupIndex();
	else if (vc::CircuitBreaker *cb = dynamic_cast<vc::CircuitBreaker*>(p)) grp = cb->GetGroupIndex();
	else if (vc::SelectorWheel *wh = dynamic_cast<vc::SelectorWheel*>(p)) grp = wh->GetGroupIndex();
	else if (vc::PushButtonIndicatorSingleLight *button = dynamic_cast<vc::PushButtonIndicatorSingleLight*>(p)) grp = button->GetGroupIndex();

	MESHHANDLE hMesh = sts->GetMeshTemplate( mesh );
	if (hMesh && (grp != (UINT)-1) && (grp < (UINT)oapiMeshGroupCount( hMesh )))
	{
		MESHGROUP *g = oapiMeshGroup( hMesh, (DWORD)grp );
		if (g && g->nVtx)
		{
			VECTOR3 c = _V( 0.0, 0.0, 0.0 );
			for (DWORD i = 0; i < g->nVtx; i++) c += _V( g->Vtx[i].x, g->Vtx[i].y, g->Vtx[i].z );
            c /= (double)g->nVtx;
            if (dps) dpsKeyCenters.emplace(keyId, c);
            pos = ofs + c;
			return true;
		}
	}

    if (dps) return false; // a keyboard pivot is not the selected key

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

void ChecklistConnector::PrepareMarker()
{
	if (!sts || markerIdx != (UINT)-1) return;
	if (!hMarkerTpl) hMarkerTpl = CreateMarkerMesh();
	if (!hMarkerTpl) return;
	markerIdx = sts->AddMesh(hMarkerTpl);
	if (markerIdx != (UINT)-1) sts->SetMeshVisibilityMode(markerIdx, MESHVIS_NEVER);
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
	if ((flashingItem != markerItem) || (now >= markerNextCheck) || !_strnicmp(flashingItem.c_str(), "DPS:", 4))
	{
		markerNextCheck = now + 1.0;
		markerItem = flashingItem;

		VECTOR3 pos;
		if (!GetItemPosition( flashingItem.c_str(), pos ))
		{
			if (_strnicmp(flashingItem.c_str(), "DPS:", 4) && Exists(flashingItem.c_str())) WarnNoPosition(flashingItem.c_str());
			if ((markerIdx != (UINT)-1) && markerShown) sts->SetMeshVisibilityMode( markerIdx, MESHVIS_NEVER );
			markerShown = false;
			markerPos = _V( 0.0, 0.0, 0.0 );
			return;
		}

		if (markerIdx == (UINT)-1) PrepareMarker();
		VECTOR3 actual;
		if (markerIdx == (UINT)-1 || !sts->GetMeshOffset(markerIdx, actual)) return;
		if (length(pos - actual) > 1e-4)
		{
			// Keep the device mesh alive. InsertMesh recreates it in the graphics
			// client on every move, even when the mesh geometry is unchanged.
			if (!sts->ShiftMesh(markerIdx, pos - actual)) return;
		}
		markerPos = pos;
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

// Read-only system indications. A missing subsystem never satisfies a checklist target.
const char* ChecklistConnector::GetSystemState( const char* name ) const
{
	if (!sts) return nullptr;
	if (!_stricmp( name, "SYS:MM" ))
	{
		switch (sts->GetGPCMajorMode())
		{
		case 104: return "MM104";
		case 105: return "MM105";
		case 106: return "MM106";
		case 201: return "MM201";
		case 202: return "MM202";
		case 301: return "MM301";
		case 302: return "MM302";
		case 303: return "MM303";
		case 304: return "MM304";
		case 305: return "MM305";
		default: return "OTHER";
		}
	}
	if (!_stricmp( name, "SYS:SRB" ))
		return sts->Get_status() >= STATE_STAGE2 ? "SEPARATED" : "ATTACHED";
	if (!_stricmp( name, "SYS:ET" ))
		return sts->Get_status() == STATE_ORBITER ? "SEPARATED" : "ATTACHED";
	if (!_stricmp( name, "SYS:EPS_DC" ) || !_stricmp( name, "SYS:EPS_AC" ) || !_stricmp( name, "SYS:FUEL_CELLS" ))
	{
		const auto* eps = sts->GetPowerSystem();
		if (!eps) return nullptr;
		const auto& model = eps->Model();
		if (!_stricmp( name, "SYS:EPS_DC" )) return checklist::DcAboveLowLimit( model ) ? "ABOVE LOW LIMIT" : "LOW";
		if (!_stricmp( name, "SYS:EPS_AC" ))
			return checklist::AllAcPhasesLive( model ) ? "ALL PHASES" : "PHASE LOST";
		return checklist::AllFuelCellsRunning( model ) ? "ALL RUNNING" : "DEGRADED";
	}
	if (!_stricmp( name, "SYS:APU_SPEED" ) || !_stricmp( name, "SYS:HYD_PRESS" ))
	{
		bool running = true, stopped = true, pressure = true, lowPressure = true, depressurized = true;
		for (int i = 1; i <= 3; ++i)
		{
			const auto* apu = sts->GetAPU( i );
			if (!apu) return nullptr;
			const double speed = apu->GetAPUSpeed();
			const double psi = apu->GetHydraulicPressure();
			running &= checklist::ApuSpeedInRange( speed, apu->IsFailed() );
			stopped &= std::isfinite( speed ) && speed <= 1.0 && speed >= 0.0;
			pressure &= std::isfinite( psi ) && psi >= 2800.0;
			lowPressure &= std::isfinite( psi ) && psi >= 500.0 && psi <= 1000.0;
			depressurized &= std::isfinite( psi ) && psi >= 0.0 && psi < 100.0;
		}
		if (!_stricmp( name, "SYS:APU_SPEED" )) return running ? "ALL IN RANGE" : (stopped ? "ALL STOPPED" : "CHECK SPEEDS");
		return pressure ? "ALL >=2800 PSI" : (lowPressure ? "ALL LOW RANGE" : (depressurized ? "ALL <100 PSI" : "CHECK PRESSURES"));
	}
	if (!_stricmp( name, "SYS:RCS_FEED" ))
	{
		const auto* rcs = sts->GetRCSFeed();
		if (!rcs || !sts->bRCSDefined) return nullptr;
		for (int j = 0; j < rcsjets::COUNT; ++j)
		{
			const int source = rcs->GetJetSource( j );
			if (source < rcsvalves::SRC_FWD_TANK || source > rcsvalves::SRC_OMS_RIGHT) return "FEED NOT AVAILABLE";
			const int tank = source >= rcsvalves::SRC_OMS_LEFT ? source - rcsvalves::SRC_OMS_LEFT : source + 2;
			const auto handle = sts->GetPropellantTank( tank );
			const auto bit = rcsjets::Bit( j );
			const double minimum = (sts->rcsDry & bit) ? rcsjets::JET_REFILLED_KG : rcsjets::JET_DRY_KG;
			if (((sts->rcsFailed | sts->rcsUnfed | sts->rcsDry) & bit) || !handle ||
				!(sts->GetPropellantMass( handle ) >= minimum)) return "JET NOT AVAILABLE";
		}
		return "ALL JETS AVAILABLE";
	}
    if (!_stricmp(name, "SYS:MPS_DUMP"))
    {
        if (!sts->pSimpleGPC || sts->Get_status() != STATE_ORBITER) return nullptr;
        if (MpsDumpCompleted() || (ctrl && ctrl->getEvents().eventTime[MPS_DUMP_COMPLETE] != CHECKLIST_NO_TIME)) return "COMPLETE";
        return CanManuallyVerifyMissingDumpData() ? "NO DUMP DATA" : "WAIT";
    }
    if (!_stricmp(name, "SYS:OMS_CUTOFF"))
    {
        if (!sts->pSimpleGPC || sts->Get_status() != STATE_ORBITER) return nullptr;
        return OmsBurnCompleted() && sts->GetOMSThrustLevel(0) == 0.0 && sts->GetOMSThrustLevel(1) == 0.0 ? "COMPLETE" : "WAIT";
    }
    if (!_stricmp(name, "SYS:OMS_EXEC"))
    {
        if (!sts->pSimpleGPC || sts->Get_status() != STATE_ORBITER) return nullptr;
        const auto* oms = dynamic_cast<const dps::OMSBurnSoftware*>(sts->pSimpleGPC->FindSoftware("OMSBurnSoftware"));
        return oms && oms->IsChecklistExecCommanded() ? "COMMANDED" : "WAIT";
    }
    if (!_stricmp(name, "SYS:OMS_ATT"))
    {
        if (!sts->pSimpleGPC || sts->Get_status() != STATE_ORBITER) return nullptr;
        const auto* oms = dynamic_cast<const dps::OMSBurnSoftware*>(sts->pSimpleGPC->FindSoftware("OMSBurnSoftware"));
        if (!oms || !oms->IsChecklistManeuverLoaded()) return "NOT LOADED";
        MATRIX3 rotation;
        sts->GetRotationMatrix(rotation);
        const VECTOR3& burn = oms->GetBurnAttitude();
        const MATRIX3 target = GetRotationMatrixYZX(_V(burn.z, burn.x, burn.y) * RAD);
        VECTOR3 axis;
        const double error = CalcEulerAngle(GetRotationErrorMatrix(ConvertOrbitersimRotationMatrixToM50(rotation), target), axis) * DEG;
        return std::isfinite(error) && error <= 5.0 ? "WITHIN 5 DEG" : "CHECK ATTITUDE";
    }
    if (!_stricmp(name, "SYS:DAP_B_PRI"))
    {
        if (!sts->pSimpleGPC || sts->Get_status() != STATE_ORBITER) return nullptr;
        const auto* dap = dynamic_cast<const dps::OrbitDAP*>(sts->pSimpleGPC->FindSoftware("OrbitDAP"));
        if (!dap) return nullptr;
        const auto* gpc = sts->pSimpleGPC;
        return gpc->ReadCOMPOOL_IS(SCP_FWD_DAP_SELECT_B_LT) &&
            gpc->ReadCOMPOOL_IS(SCP_FWD_RCS_JETS_NORM_LT) &&
            gpc->ReadCOMPOOL_IS(SCP_FWD_ROT_ROLL_DISC_LT) &&
            gpc->ReadCOMPOOL_IS(SCP_FWD_ROT_PITCH_DISC_LT) &&
            gpc->ReadCOMPOOL_IS(SCP_FWD_ROT_YAW_DISC_LT) && dap->GetDAPRate() >= 0.5 ? "READY" : "CHECK DAP";
    }
	if (!_stricmp( name, "SYS:OMS_THRUST" ))
	{
		if (sts->Get_status() != STATE_ORBITER) return nullptr;
		const bool left = sts->GetOMSThrustLevel( 0 ) > 0.0;
		const bool right = sts->GetOMSThrustLevel( 1 ) > 0.0;
		return left ? (right ? "BOTH" : "LEFT") : (right ? "RIGHT" : "NONE");
	}
	if (!_stricmp( name, "SYS:DAP" ))
	{
		if (sts->Get_status() != STATE_ORBITER || !sts->pSimpleGPC) return nullptr;
		const auto mm = sts->pSimpleGPC->GetMajorMode();
		if (mm < 104 || mm > 303) return nullptr;
		const auto* dap = dynamic_cast<const dps::OrbitDAP*>( sts->pSimpleGPC->FindSoftware( "OrbitDAP" ) );
		if (!dap) return nullptr;
		switch (dap->GetDAPMode())
		{
			case dps::OrbitDAP::AUTO: return "AUTO";
			case dps::OrbitDAP::INRTL: return "INRTL";
			case dps::OrbitDAP::LVLH: return "LVLH";
			case dps::OrbitDAP::FREE: return "FREE";
		}
	}
	if (!_stricmp( name, "SYS:RMS_EE" ))
	{
		const auto* rms = sts->GetRMS();
		if (!rms) return nullptr;
		RMS::PDRSStatus status{};
		rms->GetPDRSStatus( status );
		if (status.ee_rigid) return "RIGID";
		if (status.ee_capture) return "CAPTURED";
		if (status.ee_open) return "OPEN";
		if (status.ee_close) return "CLOSED";
		return "CHECK EE";
	}
	return nullptr;
}

bool ChecklistConnector::GetStateString( const char *n, char *buffer, unsigned long len )
{
	// DAP selector buttons are momentary; acknowledge the accepted GPC
	// selection, not the physical press or a lamp test.
	if (n && !_strnicmp(n, "C3:C3_PBI", 9) && sts && sts->pSimpleGPC && sts->Get_status() == STATE_ORBITER)
	{
		const auto* gpc = sts->pSimpleGPC;
		if (gpc->GetMajorMode() >= 104 && gpc->GetMajorMode() <= 303)
		{
			const auto* dap = dynamic_cast<const dps::OrbitDAP*>(gpc->FindSoftware("OrbitDAP"));
			if (dap)
			{
				bool selected;
				if (!_stricmp(n, "C3:C3_PBI2")) selected = gpc->ReadCOMPOOL_IS(SCP_FWD_DAP_SELECT_B_LT) != 0;
				else if (!_stricmp(n, "C3:C3_PBI3")) selected = dap->GetDAPMode() == dps::OrbitDAP::AUTO;
				else if (!_stricmp(n, "C3:C3_PBI10")) selected = gpc->ReadCOMPOOL_IS(SCP_FWD_RCS_JETS_NORM_LT) != 0;
				else if (!_stricmp(n, "C3:C3_PBI16")) selected = gpc->ReadCOMPOOL_IS(SCP_FWD_ROT_ROLL_DISC_LT) != 0;
				else if (!_stricmp(n, "C3:C3_PBI17")) selected = gpc->ReadCOMPOOL_IS(SCP_FWD_ROT_PITCH_DISC_LT) != 0;
				else if (!_stricmp(n, "C3:C3_PBI18")) selected = gpc->ReadCOMPOOL_IS(SCP_FWD_ROT_YAW_DISC_LT) != 0;
				else return false;
				return sprintf_s(buffer, len, selected ? "SELECTED" : "NOT SELECTED") >= 0;
			}
		}
		return false;
	}
    if (n && !_strnicmp(n, "DPS:", 4))
    {
        if (IsDPSCommandAccepted(n)) return sprintf_s(buffer, len, "DONE") >= 0;
        if (!dpsCommandValid || dpsCommandItem != n) return sprintf_s(buffer, len, "WAIT STEP") >= 0;
        std::string component;
        char key = 0;
        return sprintf_s(buffer, len, GetDPSCommandKey(n, component, key) ? "WAIT COMMAND" : "CHECK IDP MODE/PAGE") >= 0;
    }

	if (n && (!_stricmp( n, "SYS:OMS_GUIDANCE" ) || !_stricmp( n, "SYS:OMS_ORIENT" )))
	{
		if (!sts || !sts->pSimpleGPC) return false;
		const auto* oms = dynamic_cast<const dps::OMSBurnSoftware*>( sts->pSimpleGPC->FindSoftware( "OMSBurnSoftware" ) );
		const auto* dap = dynamic_cast<const dps::OrbitDAP*>( sts->pSimpleGPC->FindSoftware( "OrbitDAP" ) );
		if (!oms || !dap) return false;
		const double ttig = oms->GetChecklistTimeToIgnition();
		if (!oms->IsChecklistManeuverLoaded())
			return sprintf_s( buffer, len, "LOAD NOW TTIG %+.0fs RATE %.2fdeg/s", ttig, dap->GetDAPRate() ) >= 0;
		if (!_stricmp( n, "SYS:OMS_GUIDANCE" ))
			return sprintf_s( buffer, len, "TTIG %+.0fs VGO %.1fft/s %s", ttig, oms->GetChecklistVgo(), oms->IsChecklistExecCommanded() ? "EXEC" : "NO EXEC" ) >= 0;
		MATRIX3 localToGlobal;
		sts->GetRotationMatrix( localToGlobal );
		const MATRIX3 currentM50 = ConvertOrbitersimRotationMatrixToM50( localToGlobal );
		const VECTOR3& burn = oms->GetBurnAttitude();
		const MATRIX3 targetM50 = GetRotationMatrixYZX( _V( burn.z, burn.x, burn.y ) * RAD );
		VECTOR3 axis;
		const double error = CalcEulerAngle( GetRotationErrorMatrix( currentM50, targetM50 ), axis ) * DEG;
		const double rate = dap->GetDAPRate();
		if (!(rate > 0.0) || !std::isfinite( error )) return sprintf_s( buffer, len, "CHECK MNVR ATTITUDE" ) >= 0;
		const double turn = error / rate; // lower bound, excludes acceleration and settling
		return sprintf_s( buffer, len, "ERR %.1f RATE %.2f MIN %.0fs TTIG %.0fs %s", error, rate, turn, ttig, checklist::HasTurnMargin(error, rate, ttig) ? "" : "LOW MARGIN" ) >= 0;
	}

	if (n && !_strnicmp( n, "SYS:", 4 ))
	{
		const char* state = GetSystemState( n );
		return state && (sprintf_s( buffer, len, "%s", state ) >= 0);
	}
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

bool ChecklistConnector::OmsBurnCompleted() const
{
	if (!sts || !sts->pSimpleGPC) return false;
	const auto* oms = dynamic_cast<const dps::OMSBurnSoftware*>( sts->pSimpleGPC->FindSoftware( "OMSBurnSoftware" ) );
	return oms && oms->IsChecklistBurnCompleted() && sts->GetOMSThrustLevel(0) == 0.0 && sts->GetOMSThrustLevel(1) == 0.0;
}

bool ChecklistConnector::MpsDumpCompleted() const
{
    return sts && sts->pSimpleGPC && sts->Get_status() == STATE_ORBITER &&
        sts->pSimpleGPC->ReadCOMPOOL_IS(SCP_MPS_LO2_DUMP_STOP) != 0;
}

bool ChecklistConnector::CanManuallyVerifyMissingDumpData() const
{
    // Scenarios initialized in OPS2 or later may have no dump history. The
    // crew can explicitly confirm actual MPS indications, but AUTO cannot.
    return sts && sts->Get_status() == STATE_ORBITER && sts->GetGPCMajorMode() >= 201;
}

bool ChecklistConnector::CloseActive()
{
	return ctrl && ctrl->closeActive();
}

int ChecklistConnector::ActiveGroup() const { return ctrl ? ctrl->activeGroup() : -1; }
const char* ChecklistConnector::IdleScheduleText() const { return ctrl ? ctrl->idleScheduleText() : "NO CHECKLIST DATA"; }

bool ChecklistConnector::StartScheduled( int expectedGroup )
{
	return ctrl && ctrl->startScheduled( expectedGroup );
}

const ChecklistGroup* ChecklistConnector::NextScheduled( double& remaining, double& met ) const
{
	return ctrl ? ctrl->nextScheduled( remaining, met ) : nullptr;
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
