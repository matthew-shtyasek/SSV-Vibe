/****************************************************************************
  This file is part of Space Shuttle Vessel

  Interactive Flight Data File physical books in the virtual cockpit

  Space Shuttle Vessel is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.

  See https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html or
  file SSV-LICENSE.txt for more details.
  **************************************************************************/
#include "FdfBookRack.h"
#include "MDU.h"
#include "FdfBookMap.h"
#include "vc_defs.h"
#include "../Atlantis.h"
#include "../AtlantisSubsystemDirector.h"
#include "../ParameterValues.h"
#include "../dps/GPCHardware.h"
#include "../checklist/ChecklistController.h"
#include "../checklist/ChecklistConnector.h"
#include "../checklist/ChecklistMFD.h"

namespace
{
	const char* const BOOK_LABELS[fdfbook::FDF_BOOK_COUNT] = {
		"Ascent Checklist", "BFS Procedures", "Pocket Checklist", "Orbit Operations Checklist", "Entry Checklist"
	};
}

namespace vc
{
	FdfBookRack::FdfBookRack( Atlantis* _sts ) : sts( _sts ), meshIdx( (UINT)-1 ), lastBookSlot( -1 )
	{
	}

	FdfBookRack::~FdfBookRack()
	{
		if ((meshIdx != (UINT)-1) && (sts != NULL)) sts->DelMesh( meshIdx );
		meshIdx = (UINT)-1;
	}

	void FdfBookRack::EnsureMesh()
	{
		if ((meshIdx != (UINT)-1) || (sts == NULL)) return;
		const MESHHANDLE hMesh = oapiLoadMeshGlobal( "SSV\\OV\\fdfBooks" );
		if (hMesh == NULL)
		{
			oapiWriteLogV( "(SSV_OV) [WARN] FDF books mesh SSV\\OV\\fdfBooks.msh not found" );
			return;
		}
		const VECTOR3 ofs = VC_OFFSET;
		meshIdx = sts->AddMesh( hMesh, &ofs );
		sts->SetMeshVisibilityMode( meshIdx, MESHVIS_VC );
	}

	void FdfBookRack::RegisterVC()
	{
		if (sts == NULL) return;
		EnsureMesh();
		const VECTOR3 ofs = sts->GetOrbiterCoGOffset() + VC_OFFSET;
		for (int b = 0; b < fdfbook::FDF_BOOK_COUNT; b++)
		{
			const unsigned int aid = AID_FDF_BOOK_ASCENT + static_cast<unsigned int>( b );
			oapiVCRegisterArea( aid, PANEL_REDRAW_NEVER, PANEL_MOUSE_ONREPLAY | PANEL_MOUSE_LBDOWN | PANEL_MOUSE_LBUP );
			double c[4][3];
			VECTOR3 v[4];
			for (int k = 0; k < 4; k++)
			{
				fdfbook::ClickCorner( b, k, ofs.x, ofs.y, ofs.z, c[k] );
				v[k] = _V( c[k][0], c[k][1], c[k][2] );
			}
			oapiVCSetAreaClickmode_Quadrilateral( aid, v[0], v[1], v[2], v[3] );
		}
	}

	bool FdfBookRack::OnVCMouseEvent( int id, int event, VECTOR3& p )
	{
		if ((id < static_cast<int>( AID_FDF_BOOK_ASCENT )) || (id >= static_cast<int>( AID_FDF_BOOK_ASCENT ) + fdfbook::FDF_BOOK_COUNT)) return false;
		// consume all events on book click quads so clicks never pass through to panels behind them
		if (event & PANEL_MOUSE_LBDOWN) OpenBook( static_cast<int>( id - AID_FDF_BOOK_ASCENT ) );
		return true;
	}

	void FdfBookRack::OpenBook( int bookIndex )
	{
		if ((sts == NULL) || (bookIndex < 0) || (bookIndex >= fdfbook::FDF_BOOK_COUNT)) return;
		ChecklistController* ctrl = sts->GetChecklist();
		if ((ctrl == NULL) || !ctrl->isInitialised()) return;
		ChecklistConnector* conn = ctrl->getConnector();
		if (conn == NULL) return;

		bool bfsEngaged = false;
		dps::GPCHardware* hw = dynamic_cast<dps::GPCHardware*>( sts->SubsystemDirector()->GetSubsystemByName( "GPCHardware" ) );
		if (hw != NULL) bfsEngaged = hw->BFSEngaged();

		const char* const* cands = NULL;
		const int nCand = fdfbook::CandidatesForBook( bookIndex, static_cast<int>( sts->GetGPCMajorMode() ), sts->Get_status(), bfsEngaged, cands );
		const std::vector<ChecklistGroup> groupsCopy = *conn->GetChecklistList();// local copy (GetChecklistList rebuilds internal vector on each call)
		if (groupsCopy.empty()) return;

		int groupIdx = -1;
		char chosenName[100];
		chosenName[0] = '\0';
		ChecklistItem* opened = NULL;
		// try candidates in phase/mission order until one resolves and opens in the existing controller
		for (int pass = 0; pass < 2 && (opened == NULL); pass++)
		{
			if (pass == 0)
			{
				for (int k = 0; (k < nCand) && (opened == NULL); k++)
				{
					for (size_t j = 0; j < groupsCopy.size(); j++)
						if (_stricmp( groupsCopy[j].name, cands[k] ) == 0)
						{
							opened = conn->GetChecklistItem( groupsCopy[j].group, 0 );
							if (opened != NULL) { groupIdx = groupsCopy[j].group; strncpy_s( chosenName, groupsCopy[j].name, _TRUNCATE ); }
							break;
						}
				}
			}
			else
			{
				// mission workbook fallback: generic Orbit operations, then the first selectable procedure
				const char* fb[2] = {"Orbit operations", "Fork Orbit Operations"};
				for (int k = 0; (k < 2) && (opened == NULL); k++)
					for (size_t j = 0; j < groupsCopy.size(); j++)
						if (_stricmp( groupsCopy[j].name, fb[k] ) == 0)
						{
							opened = conn->GetChecklistItem( groupsCopy[j].group, 0 );
							if (opened != NULL) { groupIdx = groupsCopy[j].group; strncpy_s( chosenName, groupsCopy[j].name, _TRUNCATE ); }
							break;
						}
				if ((opened == NULL) && !groupsCopy.empty())
				{
					opened = conn->GetChecklistItem( groupsCopy.front().group, 0 );
					if (opened != NULL) { groupIdx = groupsCopy.front().group; strncpy_s( chosenName, groupsCopy.front().name, _TRUNCATE ); }
				}
			}
		}

		// Show in existing Checklist MFD instances (switches them to the procedure screen); if none is open, open Checklist MFD on a powered MDU.
		int live = ChecklistMFD::ShowActiveOnLiveInstances( sts );
		if (live == 0)
		{
			static const int pref[] = {9, 8, 4, 5, 6, 1, 3, 0, 2, 7, 10};
			int slot = -1;
			for (int k = 0; k < 11; k++)
			{
				const int s = pref[k];
				vc::MDU* m = sts->GetMDU( static_cast<unsigned short>( s ) );
				if ((m != NULL) && m->IsDisplayPowered()) { slot = s; break; }
			}
			if (slot >= 0)
			{
				lastBookSlot = slot;
				oapiOpenMFD( sts->GetChecklistMfdMode(), slot );
				ChecklistMFD::ShowActiveOnLiveInstances( sts );
			}
		}
		else lastBookSlot = -1;
		(void)lastBookSlot;

		oapiWriteLogV( "(SSV_OV) [INFO] FDF book '%s' opened Checklist MFD procedure '%s' (group %d, BFS engaged %d)", BOOK_LABELS[bookIndex], chosenName, groupIdx, (int)bfsEngaged );
	}
}
