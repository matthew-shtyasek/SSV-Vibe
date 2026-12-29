/****************************************************************************
  This file is part of Space Shuttle Vessel

  Checklist MFD

  Ported from Project Apollo - NASSP (ProjectApolloChecklistMFD.cpp)
  Original: Copyright 2004-2008 Project Apollo - NASSP contributors
  See ChecklistMFD.h for the list of SSV modifications.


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
#include "ChecklistMFD.h"
#include "ChecklistState.h"
#include "../Atlantis.h"
#include "../mission/Mission.h"
#include <cstdio>
#include <cstring>
#include <cmath>

#pragma warning ( push )
#pragma warning ( disable:4996 )

#define PROG_CHKLST			0
#define PROG_CHKLSTNAV		1
#define PROG_CHKLSTREV		2
#define PROG_CHKLSTINFO		3

#define LINE0	.10
#define LINE1	.14
#define NLINES  20
#define HLINE   .04

// characters per line before wrapping (NASSP value)
#define LINE_CHARS 34


int ChecklistMFD::Register( VESSEL4 *vessel )
{
	static char name[] = "Checklist";
	MFDMODESPECEX spec;
	spec.name = name;
	spec.key = OAPI_KEY_K;
	spec.context = NULL;
	spec.msgproc = ChecklistMFD::MsgProc;
	return vessel->RegisterMFDMode( spec );
}

namespace
{
	std::vector<ChecklistMFD*> g_liveChecklistMfds;
}

ChecklistMFD::ChecklistMFD( DWORD w, DWORD h, VESSEL *vessel ) : MFD2( w, h, vessel )
{
	// This mode is only registered by Atlantis, so the cast is safe.
	Atlantis *sts = static_cast<Atlantis*>(vessel);
	conn = sts->GetChecklist() ? sts->GetChecklist()->getConnector() : nullptr;

	width = w;
	height = h;
	screen = PROG_CHKLST;
	NumChkLsts = 0;
	ChkLstAutoOn = false;
	cnt = 0;
	temptime = _V( 0, 0, 0 );
	CurrentStep = 0;
	displayedGroup = -1;
	displayedIndex = -1;
	displayedScheduledGroup = -1;
	TopStep = 0;
	HiLghtdLine = 0;
	HiLghtdLineDown = false;
	bDisplayMET = true;

	ownerSts = sts;
	// background: mission specific first, then the generic one (paths under Textures)
	hBackground = NULL;
	if (sts->GetMissionData())
	{
		std::string f = "SSV\\ChecklistMFD\\" + sts->GetMissionData()->GetMissionFileName() + ".dds";
		hBackground = oapiLoadTexture( f.c_str() );
	}
	if (!hBackground) hBackground = oapiLoadTexture( "SSV\\ChecklistMFD\\Background.dds" );
	g_liveChecklistMfds.push_back( this );
}

ChecklistMFD::~ChecklistMFD()
{
	// NASSP: do not stop flashing here; the MFD is destroyed on every panel change.
	for (std::vector<ChecklistMFD*>::iterator it = g_liveChecklistMfds.begin(); it != g_liveChecklistMfds.end(); ++it)
		if (*it == this) { g_liveChecklistMfds.erase( it ); break; }
	if (hBackground) oapiReleaseTexture( hBackground );
}

void ChecklistMFD::ShowActiveProcedure()
{
	screen = PROG_CHKLST;
	CurrentStep = 0;
	TopStep = 0;
	displayedGroup = -1;
	displayedIndex = -1;
	displayedScheduledGroup = -1;
	InvalidateDisplay();
	InvalidateButtons();
}

int ChecklistMFD::ShowActiveOnLiveInstances( Atlantis* sts )
{
	if (sts == NULL) return 0;
	int n = 0;
	for (size_t i = 0; i < g_liveChecklistMfds.size(); i++)
		if ((g_liveChecklistMfds[i] != NULL) && (g_liveChecklistMfds[i]->ownerSts == sts))
		{
			g_liveChecklistMfds[i]->ShowActiveProcedure();
			n++;
		}
	return n;
}

void ChecklistMFD::DrawBackground( oapi::Sketchpad* skp )
{
	if (!hBackground) return;
	// Drawn through the MFD's own Sketchpad: an oapiBlt onto the same surface
	// (NASSP's way) is refused by D3D9 while the Sketchpad is open
	// ("Sketchpad already exists for this surface").
	RECT src = { 0, 0, 512, 512 };
	RECT dst = { 0, 0, (LONG)width, (LONG)height };
	skp->StretchRect( hBackground, &src, &dst );
}

char *ChecklistMFD::ButtonLabel( int bt )
{
	static char *labelCHKLST[12] = {"NAV","","INFO","AUTO","CLOSE","FLSH","PgUP","UP","BCK","GOTO","DN","PgDN"};
	static char *labelCHKLSTActiveItem[12] = {"NAV","UNDO","INFO","AUTO","CLOSE","FLSH","PgUP","UP","PRO","FAIL","DN","PgDN"};
	static char *labelCHKLSTNAV[12] = {"BCK","","INFO","AUTO","","FLSH","PgUP","UP","SEL","REV","DN","PgDN"};
	static char *labelCHKLSTREV[12] = {"NAV","","INFO","","","","PgUP","UP","","","DN","PgDN"};
	static char *labelCHKLSTINFO[12] = {"BCK","","","","","","","","","","",""};

	if (bt < 0 || bt >= 12) return 0;

	if (screen == PROG_CHKLST)
	{
		if (CurrentStep == 0) return labelCHKLSTActiveItem[bt];
		else return labelCHKLST[bt];
	}
	else if (screen == PROG_CHKLSTNAV) return labelCHKLSTNAV[bt];
	else if (screen == PROG_CHKLSTREV) return labelCHKLSTREV[bt];
	else if (screen == PROG_CHKLSTINFO) return labelCHKLSTINFO[bt];
	return 0;
}

int ChecklistMFD::ButtonMenu( const MFDBUTTONMENU **menu ) const
{
	static const MFDBUTTONMENU mnuCHKLST[12] = {
		{"Go to","Checklist Navigation",'C'},
		{0,0,0},
		{"More Information","About This Step",'N'},
		{"Toggle AutoComplete",0,';'},
		{"Close active", "Return to queued procedure", 'E'},
		{"Toggle Flashing",0,'L'},
		{"Scroll Up","One Page",'['},
		{"Scroll Up","One Line",'U'},
		{"Back To", "Active Item", 'B'},
		{"Go To","Highlighted Step",'R'},
		{"Scroll Down","One Line",'J'},
		{"Scroll Down","One Page",']'}
	};
	static const MFDBUTTONMENU mnuCHKLSTActiveItem[12] = {
		{"Go to","Checklist Navigation",'C'},
		{"Undo","Last step / closed procedure",'B'},
		{"More Information","About This Step",'N'},
		{"Toggle AutoComplete",0,';'},
		{"Close active", "Return to queued procedure", 'E'},
		{"Toggle Flashing",0,'L'},
		{"Scroll Up","One Page",'['},
		{"Scroll Up","One Line",'U'},
		{"Confirm Step / Open", "Next scheduled checklist", 'P'},
		{"Step Fails",0,'F'},
		{"Scroll Down","One Line",'J'},
		{"Scroll Down","One Page",']'}
	};
	static const MFDBUTTONMENU mnuCHKLSTNAV[12] = {
		{"Go back to","the Current Checklist",'C'},
		{0,0,0},
		{"More Information","About This Checklist",'N'},
		{"Toggle AutoComplete",0,';'},
		{"Toggle Automatic", "Checklist execution", 'E'},
		{"Toggle Flashing",0,'L'},
		{"Scroll Up","One Page",'['},
		{"Scroll Up","One Line",'U'},
		{"Select Checklist",0,'P'},
		{"Review Checklist",0,'R'},
		{"Scroll Down","One Line",'J'},
		{"Scroll Down","One Page",']'}
	};
	static const MFDBUTTONMENU mnuCHKLSTREV[12] = {
		{"Return to","Checklist Navigation",'C'},
		{0,0,0},
		{"More Information","About This Step",'N'},
		{0,0,0},
		{0,0,0},
		{0,0,0},
		{"Scroll Up","One Page",'['},
		{"Scroll Up","One Line",'U'},
		{0,0,0},
		{0,0,0},
		{"Scroll Down","One Line",'J'},
		{"Scroll Down","One Page",']'}
	};
	static const MFDBUTTONMENU mnuCHKLSTINFO[12] = {
		{"Back to","Checklist",'B'},
		{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},
		{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0}
	};

	if (screen == PROG_CHKLST)
	{
		if (menu) *menu = (CurrentStep == 0) ? mnuCHKLSTActiveItem : mnuCHKLST;
		return 12;
	}
	else if (screen == PROG_CHKLSTNAV)
	{
		if (menu) *menu = mnuCHKLSTNAV;
		return 12;
	}
	else if (screen == PROG_CHKLSTREV)
	{
		if (menu) *menu = mnuCHKLSTREV;
		return 12;
	}
	else if (screen == PROG_CHKLSTINFO)
	{
		if (menu) *menu = mnuCHKLSTINFO;
		return 12;
	}
	return 0;
}

bool ChecklistMFD::ConsumeButton( int bt, int event )
{
	if (!(event & PANEL_MOUSE_LBDOWN)) return false;
	if (bt < 0 || bt >= 12) return false;

	static const DWORD btkeyCHKLST[12] = { OAPI_KEY_C,0,OAPI_KEY_N,OAPI_KEY_SEMICOLON,OAPI_KEY_E,OAPI_KEY_L,OAPI_KEY_LBRACKET,OAPI_KEY_U,OAPI_KEY_B,OAPI_KEY_R,OAPI_KEY_J,OAPI_KEY_RBRACKET };
	static const DWORD btkeyCHKLSTActiveItem[12] = { OAPI_KEY_C,OAPI_KEY_B,OAPI_KEY_N,OAPI_KEY_SEMICOLON,OAPI_KEY_E,OAPI_KEY_L,OAPI_KEY_LBRACKET,OAPI_KEY_U,OAPI_KEY_P,OAPI_KEY_F,OAPI_KEY_J,OAPI_KEY_RBRACKET };
	static const DWORD btkeyCHKLSTNAV[12] = { OAPI_KEY_C,OAPI_KEY_M,OAPI_KEY_N,OAPI_KEY_SEMICOLON,OAPI_KEY_E,OAPI_KEY_L,OAPI_KEY_LBRACKET,OAPI_KEY_U,OAPI_KEY_P,OAPI_KEY_R,OAPI_KEY_J,OAPI_KEY_RBRACKET };
	static const DWORD btkeyCHKLSTREV[12] = { OAPI_KEY_C,OAPI_KEY_M,OAPI_KEY_N,0,0,0,OAPI_KEY_LBRACKET,OAPI_KEY_U,0,0,OAPI_KEY_J,OAPI_KEY_RBRACKET };
	static const DWORD btkeyCHKLSTINFO[12] = { OAPI_KEY_B,OAPI_KEY_M,0,0,0,0,0,0,0,0,0,0 };

	if (screen == PROG_CHKLST)
	{
		if (CurrentStep == 0) return ConsumeKeyBuffered( btkeyCHKLSTActiveItem[bt] );
		else return ConsumeKeyBuffered( btkeyCHKLST[bt] );
	}
	else if (screen == PROG_CHKLSTNAV) return ConsumeKeyBuffered( btkeyCHKLSTNAV[bt] );
	else if (screen == PROG_CHKLSTREV) return ConsumeKeyBuffered( btkeyCHKLSTREV[bt] );
	else if (screen == PROG_CHKLSTINFO) return ConsumeKeyBuffered( btkeyCHKLSTINFO[bt] );
	return false;
}

bool ChecklistMFD::ConsumeKeyBuffered( DWORD key )
{
	if (!conn) return false;
	ChecklistItem *item;

	// common to all screens
	if (key == OAPI_KEY_M)
	{
		bDisplayMET = !bDisplayMET;
		InvalidateDisplay();
		return true;
	}

	if (screen == PROG_CHKLST)
	{
		// Another MFD or AUTO may have advanced the shared procedure after the last redraw.
		if (key == OAPI_KEY_P || key == OAPI_KEY_F || key == OAPI_KEY_R || key == OAPI_KEY_B || key == OAPI_KEY_E)
		{
			const auto* active = conn->GetChecklistItem( -1, 0 );
			if ((active ? active->group : -1) != displayedGroup || (active ? active->index : -1) != displayedIndex)
			{
				CurrentStep = 0;
				InvalidateDisplay();
				InvalidateButtons();
				return true;
			}
		}
		if (key == OAPI_KEY_C)
		{
			screen = PROG_CHKLSTNAV;
			CurrentStep = 0;
			TopStep = 0;
			HiLghtdLine = 0;
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_N)
		{
			screen = PROG_CHKLSTINFO;
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_E)
		{
			conn->CloseActive();
			CurrentStep = 0;
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_SEMICOLON)
		{
			ChkLstAutoOn = conn->ChecklistAutocomplete();
			if (conn->ChecklistAutocomplete( !(ChkLstAutoOn) ))
				ChkLstAutoOn = !(ChkLstAutoOn);
			InvalidateDisplay();
			return true;
		}
		if (key == OAPI_KEY_LBRACKET)
		{
			for (int i = 0; i < 9; i++)
			{
				CurrentStep--;
				if (!conn->GetChecklistItem( -1, CurrentStep ))
				{
					CurrentStep++;
					break;
				}
			}
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_U)
		{
			CurrentStep--;
			if (!conn->GetChecklistItem( -1, CurrentStep ))
				CurrentStep++;
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_P)
		{
			if (CurrentStep == 0)
			{
				item = conn->GetChecklistItem( -1, CurrentStep );
				if (item)
					conn->completeChecklistItem( item );
				else if (displayedScheduledGroup >= 0)
					conn->StartScheduled( displayedScheduledGroup );
			}
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_F)
		{
			if (CurrentStep == 0)
			{
				item = conn->GetChecklistItem( -1, CurrentStep );
				if (item)
					conn->failChecklistItem( item );
			}
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_R)
		{
			item = conn->GetChecklistItem( -1, CurrentStep );
			if (item)
			{
				conn->gotoChecklistItem( item );
				CurrentStep = 0;
			}
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_B && CurrentStep == 0)
		{
			conn->undoChecklistItem();
			CurrentStep = 0;
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_B && CurrentStep != 0)
		{
			CurrentStep = 0;
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_J)
		{
			CurrentStep++;
			if (!conn->GetChecklistItem( -1, CurrentStep ))
				CurrentStep--;
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_RBRACKET)
		{
			for (int i = 0; i < 9; i++)
			{
				CurrentStep++;
				if (!conn->GetChecklistItem( -1, CurrentStep ))
				{
					CurrentStep--;
					break;
				}
			}
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_L)
		{
			conn->SetChecklistFlashing( !conn->GetChecklistFlashing() );
			InvalidateDisplay();
			return true;
		}
	}
	else if (screen == PROG_CHKLSTNAV)
	{
		if (key == OAPI_KEY_C)
		{
			screen = PROG_CHKLST;
			CurrentStep = 0;
			TopStep = 0;
			HiLghtdLine = 0;
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		else if (key == OAPI_KEY_N)
		{
			return true;
		}
		if (key == OAPI_KEY_E)
		{
			conn->SetAutoExecute( !conn->GetAutoExecute() );
			InvalidateDisplay();
			return true;
		}
		if (key == OAPI_KEY_SEMICOLON)
		{
			ChkLstAutoOn = conn->ChecklistAutocomplete();
			if (conn->ChecklistAutocomplete( !(ChkLstAutoOn) ))
				ChkLstAutoOn = !(ChkLstAutoOn);
			InvalidateDisplay();
			return true;
		}
		if (key == OAPI_KEY_LBRACKET)
		{
			TopStep -= NLINES / 2;
			CurrentStep -= NLINES / 2;
			if (TopStep < 0)
			{
				TopStep = 0;
				CurrentStep = 0;
				HiLghtdLine = 0;
			}
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_U)
		{
			if (HiLghtdLine > 0) HiLghtdLine--;
			else TopStep--;
			CurrentStep--;
			if (TopStep < 0) TopStep = 0;
			if (CurrentStep < 0) CurrentStep = 0;
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_P)
		{
			// This spawns the group, if possible. CurrentStep indexes the
			// manually selectable list, so map it to the real group index.
			if (CurrentStep >= 0 && CurrentStep < static_cast<int>(groups.size()))
				conn->GetChecklistItem( groups[CurrentStep].group, 0 );
			screen = PROG_CHKLST;
			CurrentStep = 0;
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_R)
		{
			screen = PROG_CHKLSTREV;
			CurrentStep = 0;
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_J)
		{
			if (!HiLghtdLineDown) HiLghtdLine++;
			else TopStep++;
			CurrentStep++;
			if (CurrentStep > NumChkLsts - 1)
			{
				CurrentStep--;
				if (!HiLghtdLineDown) HiLghtdLine--;
				else TopStep--;
			}
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_RBRACKET)
		{
			TopStep = TopStep + NLINES / 2;
			CurrentStep = CurrentStep + NLINES / 2;
			if (CurrentStep >= NumChkLsts)
			{
				CurrentStep = NumChkLsts - 1;
				HiLghtdLine = CurrentStep - TopStep;
			}
			if (TopStep >= NumChkLsts)
			{
				TopStep = NumChkLsts - 1;
				HiLghtdLine = 0;
			}
			if (CurrentStep < 0) CurrentStep = 0;
			if (TopStep < 0) TopStep = 0;
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_L)
		{
			conn->SetChecklistFlashing( !conn->GetChecklistFlashing() );
			InvalidateDisplay();
			return true;
		}
	}
	else if (screen == PROG_CHKLSTREV)
	{
		if (key == OAPI_KEY_C)
		{
			screen = PROG_CHKLSTNAV;
			CurrentStep = 0;
			TopStep = 0;
			HiLghtdLine = 0;
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_N)
		{
			screen = PROG_CHKLSTINFO;
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
		if (key == OAPI_KEY_LBRACKET)
		{
			CurrentStep -= 6;
			if (CurrentStep < 0) CurrentStep = 0;
			InvalidateDisplay();
			return true;
		}
		if (key == OAPI_KEY_U)
		{
			CurrentStep--;
			if (CurrentStep < 0) CurrentStep = 0;
			InvalidateDisplay();
			return true;
		}
		if (key == OAPI_KEY_J)
		{
			CurrentStep++;
			InvalidateDisplay();
			return true;
		}
		if (key == OAPI_KEY_RBRACKET)
		{
			CurrentStep += 9;
			InvalidateDisplay();
			return true;
		}
	}
	else if (screen == PROG_CHKLSTINFO)
	{
		if (key == OAPI_KEY_B)
		{
			screen = PROG_CHKLST;
			InvalidateDisplay();
			InvalidateButtons();
			return true;
		}
	}
	return false;
}

// Find variables to replace in the given buffer ($0..$15)
void ChecklistMFD::substituteVariables( char *buffer, int buflen )
{
	if (buflen > 1000) buflen = 1000;
	if (strchr( buffer, '$' ) == NULL) return;

	char out[1000];
	int o = 0;
	for (int i = 0; buffer[i] && o < buflen - 1; )
	{
		if (buffer[i] == '$' && buffer[i + 1] >= '0' && buffer[i + 1] <= '9')
		{
			int j = i + 1;
			int idx = 0;
			while (buffer[j] >= '0' && buffer[j] <= '9' && (j - i) <= 3)
			{
				idx = idx * 10 + (buffer[j] - '0');
				j++;
			}
			if (idx >= CHECKLIST_NUM_VARIABLES) idx = CHECKLIST_NUM_VARIABLES - 1;

			char expansion[CHECKLIST_VARIABLE_LEN];
			expansion[0] = 0;
			if (conn) conn->GetVariable( idx, expansion );
			if (expansion[0] == 0) strcpy( expansion, "..." );

			for (int k = 0; expansion[k] && o < buflen - 1; k++) out[o++] = expansion[k];
			i = j;
		}
		else out[o++] = buffer[i++];
	}
	out[o] = 0;
	strncpy( buffer, out, buflen );
	buffer[buflen - 1] = 0;
}

// Write text wrapped at LINE_CHARS; returns the last line used
static int WrappedText( oapi::Sketchpad* skp, DWORD width, DWORD height, int cnt, char *buffer, int maxlines )
{
	while (strlen( buffer ) > LINE_CHARS)
	{
		int breakpos = 0;
		for (int i = LINE_CHARS - 1; i >= 0; i--)
		{
			if (buffer[i] == ' ')
			{
				breakpos = i;
				break;
			}
		}
		if (breakpos == 0) breakpos = 30;
		skp->Text( (int)(width * .05), (int)(height * (LINE0 + cnt * HLINE)), buffer, breakpos );
		cnt++;
		if (cnt >= maxlines) return cnt;
		char tmp[1000];
		tmp[0] = '\0';
		strcat( tmp, "    " );
		strcat( tmp, buffer + breakpos + 1 );
		strcpy( buffer, tmp );
	}
	skp->Text( (int)(width * .05), (int)(height * (LINE0 + cnt * HLINE)), buffer, (int)strlen( buffer ) );
	return cnt;
}

bool ChecklistMFD::Update( oapi::Sketchpad* skp )
{
	ChecklistItem *item;
	oapi::Brush *hBr;

	if (!conn)
	{
		Title( skp, "Checklist" );
		skp->SetTextColor( RGB( 255, 255, 0 ) );
		skp->SetTextAlign( oapi::Sketchpad::CENTER );
		skp->Text( (int)(width * .5), (int)(height * .4), "(No checklist controller)", 25 );
		return true;
	}

	if (screen == PROG_CHKLST || screen == PROG_CHKLSTINFO)
	{
		const auto* active = conn->GetChecklistItem( -1, 0 );
		const int group = active ? active->group : -1;
		const int index = active ? active->index : -1;
		if (group != displayedGroup || index != displayedIndex) CurrentStep = 0;
		displayedGroup = group;
		displayedIndex = index;
	}

	// Retrieve Checklists
	std::vector<ChecklistGroup> *temp = conn->GetChecklistList();
	if (temp)
	{
		groups = *temp;
		NumChkLsts = static_cast<int>(groups.size());
	}

	if (screen == PROG_CHKLST)
	{
		char *cn = conn->checklistName();
		if (!cn) DrawBackground( skp );// no active checklist: show the background
		skp->SetFont( GetDefaultFont( 0 ) );
		Title( skp, cn ? cn : "Checklist" );

		if (bDisplayMET)
		{
			skp->SetTextColor( RGB( 225, 225, 255 ) );
			skp->SetTextAlign( oapi::Sketchpad::CENTER );
			line = DisplayMissionElapsedTime();
			skp->Text( (int)(width * .5), (int)(height * 0.05), line.c_str(), (int)line.size() );
		}

		skp->SetTextAlign( oapi::Sketchpad::LEFT );
		skp->SetPen( GetDefaultPen( 0 ) );
		skp->MoveTo( (int)(width * 0.02), (int)(height * 0.94) );
		skp->LineTo( (int)(width * 0.98), (int)(height * 0.94) );

		// bottom flag row
		bool autocomplete = conn->ChecklistAutocomplete();
		bool autoexec = conn->GetAutoExecute();
		bool flash = conn->GetChecklistFlashing();
		skp->SetTextColor( RGB( 0, 255, 0 ) );
		skp->SetTextAlign( oapi::Sketchpad::LEFT );
		skp->Text( (int)(width * 0.05), (int)(height * .95), autocomplete ? "AUTO: ON " : "AUTO: OFF", 9 );
		skp->SetTextAlign( oapi::Sketchpad::CENTER );
		skp->Text( width / 2, (int)(height * .95), autoexec ? "MANUAL   " : "MANUAL   ", 9 );
		skp->SetTextAlign( oapi::Sketchpad::RIGHT );
		skp->Text( width - (int)(width * 0.05), (int)(height * .95), flash ? "FLASH: ON " : "FLASH: OFF", 10 );

		bool noChecklist = true;
		int StepCnt = 0;
		bool linebreakpanel = false;
		for (cnt = 0; cnt < NLINES; cnt++)
		{
			item = conn->GetChecklistItem( -1, CurrentStep + StepCnt );
			if (item)
			{
				noChecklist = false;
				// Heading 1
				if (strlen( item->heading1 ) > 0)
				{
					if (StepCnt != 0) cnt++;
					if (cnt >= NLINES) break;
					skp->SetTextColor( RGB( 225, 225, 255 ) );
					skp->SetTextAlign( oapi::Sketchpad::CENTER );
					skp->Text( (int)(width * .5), (int)(height * (LINE0 + cnt * HLINE)), item->heading1, (int)strlen( item->heading1 ) );
					cnt++;
					cnt++;
				}
				if (cnt >= NLINES) break;
				// time dependent step
				if (item->relativeEvent != NO_TIME_DEF && item->relativeEvent != HIDDEN_DELAY)
				{
					if (strlen( item->heading1 ) == 0 && StepCnt != 0 && !linebreakpanel) cnt++;
					if (cnt >= NLINES) break;
					skp->SetTextColor( RGB( 225, 225, 255 ) );
					skp->SetTextAlign( oapi::Sketchpad::LEFT );
					line = DisplayChecklistMissionTime( item );
					skp->Text( (int)(width * .01), (int)(height * (LINE0 + cnt * HLINE)), line.c_str(), (int)line.size() );
					cnt++;
				}
				if (cnt >= NLINES) break;
				// Heading 2
				if (strlen( item->heading2 ) > 0)
				{
					if (strlen( item->heading1 ) == 0 && (item->relativeEvent == NO_TIME_DEF || item->relativeEvent == HIDDEN_DELAY) && StepCnt != 0 && !linebreakpanel) cnt++;
					if (cnt >= NLINES) break;
					skp->SetTextColor( RGB( 225, 225, 255 ) );
					skp->SetTextAlign( oapi::Sketchpad::LEFT );
					skp->Text( (int)(width * .03), (int)(height * (LINE0 + cnt * HLINE)), item->heading2, (int)strlen( item->heading2 ) );
					cnt++;
				}
				if (cnt >= NLINES) break;
				// Line feed
				if (item->lineFeed) cnt++;
				if (cnt >= NLINES) break;

				// Highlighted box
				if (StepCnt == 0 || StepCnt == -CurrentStep)
				{
					hBr = oapiCreateBrush( (StepCnt == -CurrentStep) ? RGB( 35, 38, 48 ) : RGB( 18, 22, 30 ) );
					oapi::Brush *oldBrush = skp->SetBrush( hBr );
					oapi::Pen* oldPen = skp->SetPen( nullptr );
					skp->Rectangle( (int)(width * .01), (int)(height * (LINE0 + cnt * HLINE + .008)), (int)(width * .99), (int)(height * (LINE1 + cnt * HLINE + .01)) );
					skp->SetBrush( oldBrush );
					skp->SetPen( oldPen );
					oapiReleaseBrush( hBr );
				}

				// Step
				switch (item->kind)
				{
				case checklist::StepKind::Action: skp->SetTextColor(RGB(0,255,0)); break;
				case checklist::StepKind::Nested: skp->SetTextColor(RGB(0,255,255)); break;
				default: skp->SetTextColor(RGB(255,255,0)); break;
				}
				skp->SetTextAlign( oapi::Sketchpad::LEFT );

				char buffer[1000];
				strncpy( buffer, item->text, sizeof(buffer) - 1 );
				buffer[sizeof(buffer) - 1] = 0;
				substituteVariables( buffer, 1000 );
				cnt = WrappedText( skp, width, height, cnt, buffer, NLINES );
				if (cnt >= NLINES) break;

				// Panel
				linebreakpanel = false;
				if (strlen( item->panel ) > 0)
				{
					if (strlen( item->panel ) + strlen( buffer ) > LINE_CHARS - 1)
					{
						cnt++;
						if (cnt >= NLINES) break;
						linebreakpanel = true;
					}
					skp->SetTextAlign( oapi::Sketchpad::RIGHT );
					skp->Text( (int)(width * .98), (int)(height * (LINE0 + cnt * HLINE)), item->panel, (int)strlen( item->panel ) );
				}
			}
			else
			{
				if (StepCnt == 0 && CurrentStep != 0)
				{
					CurrentStep = 0;
					StepCnt--;
					cnt--;
				}
			}
			StepCnt++;
		}

		displayedScheduledGroup = -1;
		if (noChecklist)
		{
			skp->SetTextColor( RGB( 0, 255, 0 ) );
			skp->SetTextAlign( oapi::Sketchpad::CENTER );
			double remaining, met;
			const auto* next = conn->NextScheduled( remaining, met );
			if (next)
			{
				displayedScheduledGroup = next->group;
				char line[128];
				skp->Text( (int)(width * .5), (int)(height * .35), "NEXT CHECKLIST", 14 );
				skp->Text( (int)(width * .5), (int)(height * .42), next->name, (int)strlen( next->name ) );
				if (remaining != CHECKLIST_NO_TIME)
				{
					if (met != CHECKLIST_NO_TIME)
					{
						const int seconds = static_cast<int>(fabs( met ));
						sprintf_s( line, "%s %02d:%02d:%02d", met < 0.0 ? "T-" : "MET", seconds / 3600, (seconds / 60) % 60, seconds % 60 );
						skp->Text( (int)(width * .5), (int)(height * .49), line, (int)strlen( line ) );
					}
					const int seconds = static_cast<int>(remaining > 0.0 ? remaining : 0.0);
					sprintf_s( line, "IN %02d:%02d:%02d", seconds / 3600, (seconds / 60) % 60, seconds % 60 );
				}
				else sprintf_s( line, "AWAIT %s", eventName( next->relativeEvent ) );
				skp->Text( (int)(width * .5), (int)(height * .56), line, (int)strlen( line ) );
			}
			else { const char* text = conn->IdleScheduleText(); skp->Text( (int)(width * .5), (int)(height * .4), text, (int)strlen(text) ); }
			const char* hint = next ? "PRO to open / NAV to select" : "NAV to select one";
			skp->Text( (int)(width * .5), (int)(height * .64), hint, (int)strlen( hint ) );
		}
	}
	else if (screen == PROG_CHKLSTNAV)
	{
		DrawBackground( skp );
		skp->SetFont( GetDefaultFont( 0 ) );
		Title( skp, "NAV: * Active / > Next" );

		if (bDisplayMET)
		{
			skp->SetTextColor( RGB( 225, 225, 255 ) );
			skp->SetTextAlign( oapi::Sketchpad::CENTER );
			line = DisplayMissionElapsedTime();
			skp->Text( (int)(width * .5), (int)(height * 0.05), line.c_str(), (int)line.size() );
		}

		skp->SetPen( GetDefaultPen( 0 ) );
		skp->MoveTo( (int)(width * 0.02), (int)(height * 0.94) );
		skp->LineTo( (int)(width * 0.98), (int)(height * 0.94) );

		// AutoToggle selection box
		hBr = oapiCreateBrush( RGB( 0, 150, 0 ) );
		oapi::Brush* oldBrush = skp->SetBrush( hBr );
		oapi::Pen* oldPen = skp->SetPen( nullptr );
		if (!conn->ChecklistAutocomplete())
			skp->Rectangle( (int)(width * 0.34), (int)(height * 0.955), (int)(width * 0.47), (int)(height - 1) );
		else
			skp->Rectangle( (int)(width * 0.24), (int)(height * 0.955), (int)(width * 0.34), (int)(height - 1) );
		skp->SetBrush( oldBrush );
		skp->SetPen( oldPen );
		skp->SetTextColor( RGB( 0, 255, 0 ) );
		skp->SetTextAlign( oapi::Sketchpad::LEFT );
		skp->Text( (int)(width * .05), (int)(height * .95), " AUTO:  ON  OFF", 15 );

		// flashing selection box
		oldBrush = skp->SetBrush( hBr );
		oldPen = skp->SetPen( nullptr );
		if (!conn->GetChecklistFlashing())
			skp->Rectangle( (int)(width * 0.82), (int)(height * 0.955), (int)(width * 0.95), (int)(height - 1) );
		else
			skp->Rectangle( (int)(width * 0.72), (int)(height * 0.955), (int)(width * 0.82), (int)(height - 1) );
		skp->SetBrush( oldBrush );
		skp->SetPen( oldPen );
		oapiReleaseBrush( hBr );
		skp->SetTextColor( RGB( 0, 255, 0 ) );
		skp->SetTextAlign( oapi::Sketchpad::LEFT );
		skp->Text( (int)(width * .5), (int)(height * .95), " FLASH:  ON  OFF", 16 );

		if (NumChkLsts == 0)
		{
			skp->SetTextColor( RGB( 0, 255, 0 ) );
			skp->SetTextAlign( oapi::Sketchpad::CENTER );
			skp->Text( (int)(width * .5), (int)(height * .4), "(No checklists available)", 25 );
			return true;
		}

		skp->SetTextAlign( oapi::Sketchpad::LEFT );
		int c, grpcnt = 0;
		// Make sure that the HiLghtdLine is actually shown
		bool hiLghtdLineShown = false, redo = true;
		int guard = 0;
		while (redo && guard++ < 1000)
		{
			grpcnt = 0;
			for (c = 0; c < NLINES; c++)
			{
				if (grpcnt + TopStep >= NumChkLsts) break;
				ChecklistGroup *grp = &(groups[grpcnt + TopStep]);
				if (strlen( grp->heading ) > 0)
				{
					if (grpcnt != 0) c++;
					if (c >= NLINES) break;
					c++;
					c++;
				}
				if (c >= NLINES) break;
				if (grpcnt == HiLghtdLine) hiLghtdLineShown = true;
				grpcnt++;
			}
			if (!hiLghtdLineShown)
			{
				TopStep++;
				HiLghtdLine--;
			}
			else redo = false;
		}

		// Mark the active and next scheduled groups independently of the selection bar.
		const int activeGroup = conn->ActiveGroup();
		double nextWait, nextMET;
		const auto* nextGroup = conn->NextScheduled(nextWait, nextMET);
		// display loop
		grpcnt = 0;
		for (c = 0; c < NLINES; c++)
		{
			if (grpcnt + TopStep >= NumChkLsts) break;
			ChecklistGroup *grp = &(groups[grpcnt + TopStep]);
			if (strlen( grp->heading ) > 0)
			{
				if (grpcnt != 0) c++;
				if (c >= NLINES) break;
				skp->SetTextColor( RGB( 225, 225, 255 ) );
				skp->SetTextAlign( oapi::Sketchpad::CENTER );
				skp->Text( (int)(width * .5), (int)(height * (LINE0 + c * HLINE)), grp->heading, (int)strlen( grp->heading ) );
				c++;
				c++;
			}
			if (c >= NLINES) break;
			if (grpcnt == HiLghtdLine)
			{
				hBr = oapiCreateBrush( RGB( 0, 100, 0 ) );
				oapi::Brush* ob = skp->SetBrush( hBr );
				oapi::Pen* op = skp->SetPen( nullptr );
				skp->Rectangle( (int)(width * .01), (int)(height * (LINE0 + c * HLINE + .01)), (int)(width * .99), (int)(height * (LINE1 + c * HLINE + .01)) );
				skp->SetBrush( ob );
				skp->SetPen( op );
				oapiReleaseBrush( hBr );
				HiLghtdLineDown = true;
			}
			else HiLghtdLineDown = false;

			const bool current = grp->group == activeGroup;
			const bool next = nextGroup && grp->group == nextGroup->group;
			skp->SetTextColor(current ? RGB(255,230,0) : (next ? RGB(0,220,255) : RGB(0,255,0)));
			skp->SetTextAlign( oapi::Sketchpad::LEFT );
			char name[128];
			sprintf_s(name, "%s%s", current ? "* " : (next ? "> " : "  "), grp->name);
			skp->Text( (int)(width * .05), (int)(height * (LINE0 + (c * HLINE))), name, (int)strlen(name) );
			grpcnt++;
		}
	}
	else if (screen == PROG_CHKLSTREV)
	{
		// NASSP has this screen disabled too
		skp->SetFont( GetDefaultFont( 0 ) );
		Title( skp, "Checklist Review" );
		skp->SetTextColor( RGB( 0, 255, 0 ) );
		skp->SetTextAlign( oapi::Sketchpad::CENTER );
		skp->Text( (int)(width * .5), (int)(height * .4), "(Review not available yet)", 26 );
	}
	else if (screen == PROG_CHKLSTINFO)
	{
		skp->SetFont( GetDefaultFont( 0 ) );
		Title( skp, "Checklist Information" );
		item = conn->GetChecklistItem( -1, CurrentStep );
		if (item)
		{
			if (bDisplayMET)
			{
				skp->SetTextColor( RGB( 225, 225, 255 ) );
				skp->SetTextAlign( oapi::Sketchpad::CENTER );
				line = DisplayMissionElapsedTime();
				skp->Text( (int)(width * .5), (int)(height * 0.05), line.c_str(), (int)line.size() );
			}
			cnt = 1;
			skp->SetTextColor( RGB( 225, 225, 255 ) );
			skp->SetTextAlign( oapi::Sketchpad::LEFT );
			if (item->relativeEvent != NO_TIME_DEF && item->relativeEvent != HIDDEN_DELAY)
			{
				line = DisplayChecklistMissionTime( item );
				skp->Text( (int)(width * .02), (int)(height * (LINE0 + cnt * HLINE)), line.c_str(), (int)line.size() );
				cnt = cnt + 2;
			}

			hBr = oapiCreateBrush( RGB( 0, 100, 0 ) );
			oapi::Brush* oldBrush = skp->SetBrush( hBr );
			oapi::Pen* oldPen = skp->SetPen( nullptr );
			skp->Rectangle( (int)(width * .01), (int)(height * (LINE0 + cnt * HLINE + .01)), (int)(width * .99), (int)(height * (LINE0 + (cnt + 1) * HLINE + .01)) );
			skp->SetBrush( oldBrush );
			skp->SetPen( oldPen );
			oapiReleaseBrush( hBr );

			skp->SetPen( GetDefaultPen( 0 ) );
			skp->MoveTo( (int)(width * 0.02), (int)(height * 0.94) );
			skp->LineTo( (int)(width * 0.98), (int)(height * 0.94) );

			skp->SetTextColor( RGB( 0, 255, 0 ) );
			skp->SetTextAlign( oapi::Sketchpad::LEFT );

			char buffer[1000];
			strncpy( buffer, item->text, sizeof(buffer) - 1 );
			buffer[sizeof(buffer) - 1] = 0;
			substituteVariables( buffer, 1000 );
			cnt = WrappedText( skp, width, height, cnt, buffer, NLINES );
			cnt = cnt + 2;

			// Info (supports \n)
			skp->SetTextColor( RGB( 0, 225, 0 ) );
			strncpy( buffer, item->info, sizeof(buffer) - 1 );
			buffer[sizeof(buffer) - 1] = 0;
			substituteVariables( buffer, 1000 );
			char *start = buffer;
			while (start && *start && cnt < NLINES)
			{
				char *nl = strchr( start, '\n' );
				if (nl) *nl = 0;
				char part[1000];
				strncpy( part, start, sizeof(part) - 1 );
				part[sizeof(part) - 1] = 0;
				cnt = WrappedText( skp, width, height, cnt, part, NLINES );
				cnt++;
				start = nl ? nl + 1 : nullptr;
			}
			cnt++;

			// Separate the target and indication to fit both ordinary and external MFDs.
			if (item->item[0] && cnt < NLINES - 1)
			{
				char now[64];
				if (!conn->GetStateString( item->item, now, sizeof(now) )) strcpy( now, "NOT FOUND" );
				const bool manual = !_strnicmp( item->item, "SYS:", 4 ) && !item->automatic;
				if (manual) strcpy( buffer, "MANUAL - PRO to confirm" );
				else if (item->positionText[0])
					sprintf_s( buffer, sizeof(buffer), "Target: %s%s", item->positionText, item->hold ? " (H)" : "" );
				else
					sprintf_s( buffer, sizeof(buffer), "Target: [%d]%s", item->position, item->hold ? " (H)" : "" );
				const bool ok = !manual && conn->IsAtTarget( item->item, item->position, item->positionText );
				skp->SetTextColor( ok ? RGB( 0, 255, 0 ) : RGB( 255, 255, 0 ) );
				skp->Text( (int)(width * .05), (int)(height * (LINE0 + cnt * HLINE)), buffer, (int)strlen( buffer ) );
				++cnt;
				sprintf_s( buffer, sizeof(buffer), "Now: %s", now );
				skp->Text( (int)(width * .05), (int)(height * (LINE0 + cnt * HLINE)), buffer, (int)strlen( buffer ) );
				++cnt;
				if (cnt < NLINES)
				{
					skp->SetTextColor( RGB( 225, 225, 255 ) );
					sprintf_s( buffer, sizeof(buffer), "Item: %s", item->item );
					cnt = WrappedText( skp, width, height, cnt, buffer, NLINES ) + 1;
				}
			}

			if (!item->item[0] && cnt < NLINES)
			{
				skp->SetTextColor( RGB( 255, 255, 0 ) );
				skp->Text( (int)(width * .05), (int)(height * (LINE0 + cnt * HLINE)), "MANUAL - PRO to confirm", 23 );
				cnt++;
			}

			if (strlen( item->panel ) > 0 && cnt < NLINES)
			{
				sprintf_s( buffer, sizeof(buffer), "Panel: %s", item->panel );
				skp->SetTextColor( RGB( 0, 225, 0 ) );
				skp->SetTextAlign( oapi::Sketchpad::RIGHT );
				skp->Text( (int)(width * .98), (int)(height * (LINE0 + cnt * HLINE)), buffer, (int)strlen( buffer ) );
			}
		}
		else
		{
			skp->SetTextColor( RGB( 0, 255, 0 ) );
			skp->SetTextAlign( oapi::Sketchpad::CENTER );
			skp->Text( (int)(width * .5), (int)(height * .4), "(No item selected)", 18 );
		}
	}
	return true;
}

static void SplitTime( double t, int &h, int &m, int &s )
{
	int secs = (int)fabs( t );
	h = secs / 3600;
	m = (secs - h * 3600) / 60;
	s = secs - h * 3600 - m * 60;
}

std::string ChecklistMFD::DisplayChecklistMissionTime( ChecklistItem *item )
{
	char buffer[100];
	int h, m, s;
	SplitTime( item->time, h, m, s );

	switch (item->relativeEvent)
	{
		case MISSION_TIME:
			if (item->time >= 0.0) sprintf_s( buffer, sizeof(buffer), "MET %d:%02d:%02d", h, m, s );
			else sprintf_s( buffer, sizeof(buffer), "T-%d:%02d:%02d", h, m, s );
			break;
		case LAST_ITEM_RELATIVE:
		case CHECKLIST_RELATIVE:
			if (h > 0) sprintf_s( buffer, sizeof(buffer), "After %d:%02d:%02d", h, m, s );
			else if (m > 0)
			{
				if (s == 0) sprintf_s( buffer, sizeof(buffer), "After %d min", m );
				else sprintf_s( buffer, sizeof(buffer), "After %d min %02d sec", m, s );
			}
			else sprintf_s( buffer, sizeof(buffer), "After %d sec", s );
			break;
		default:
		{
			// shuttle events: "LIFTOFF + 2 min"
			const char *name = eventName( item->relativeEvent );
			if (item->time == 0.0) sprintf_s( buffer, sizeof(buffer), "%s", name );
			else if (h > 0) sprintf_s( buffer, sizeof(buffer), "%s %c %d:%02d:%02d", name, (item->time >= 0.0) ? '+' : '-', h, m, s );
			else if (m > 0) sprintf_s( buffer, sizeof(buffer), "%s %c %d min %02d sec", name, (item->time >= 0.0) ? '+' : '-', m, s );
			else sprintf_s( buffer, sizeof(buffer), "%s %c %d sec", name, (item->time >= 0.0) ? '+' : '-', s );
			break;
		}
	}
	return std::string( buffer );
}

std::string ChecklistMFD::DisplayMissionElapsedTime( void )
{
	char buffer[32];
	double mt = conn ? conn->GetMET() : 0.0;
	if (mt < 0.0)
	{
		// countdown: T-HH:MM:SS
		int h, m, s;
		SplitTime( ceil( -mt ), h, m, s );
		sprintf_s( buffer, sizeof(buffer), "T-%02d:%02d:%02d", h, m, s );
		return std::string( buffer );
	}
	int days = (int)(fabs( mt ) / 86400.0);
	int h, m, s;
	SplitTime( fmod( fabs( mt ), 86400.0 ), h, m, s );
	sprintf_s( buffer, sizeof(buffer), "MET %03d/%02d:%02d:%02d", days, h, m, s );// shuttle style DDD/HH:MM:SS
	return std::string( buffer );
}

int ChecklistMFD::MsgProc( UINT msg, UINT mfd, WPARAM wparam, LPARAM lparam )
{
	switch (msg)
	{
		case OAPI_MSG_MFD_OPENED:
			// same pattern as CRT::MsgProc
			return (int)(new ChecklistMFD( LOWORD( wparam ), HIWORD( wparam ), (VESSEL*)lparam ));
	}
	return 0;
}

#pragma warning ( pop )
