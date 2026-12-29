/****************************************************************************
  This file is part of Space Shuttle Vessel

  Checklist MFD

  Ported from Project Apollo - NASSP (ProjectApolloChecklistMFD.h)
  Original: Copyright 2004-2008 Project Apollo - NASSP contributors

  Modifications for Space Shuttle Vessel: registered as a vessel MFD mode
  by Atlantis (like the CRT mode) instead of a plugin DLL; talks to the
  checklist controller through ChecklistConnector; Saturn/LEM/Crawler/MCC
  code and the logo bitmap removed.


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
#ifndef __SSV_CHECKLISTMFD_H
#define __SSV_CHECKLISTMFD_H

#include <Orbitersdk.h>
#include <string>
#include <vector>
#include "ChecklistController.h"


class ChecklistMFD: public MFD2
{
public:
	ChecklistMFD( DWORD w, DWORD h, VESSEL *vessel );
	~ChecklistMFD();

	char *ButtonLabel( int bt ) override;
	int ButtonMenu( const MFDBUTTONMENU **menu ) const override;
	bool ConsumeButton( int bt, int event ) override;
	bool ConsumeKeyBuffered( DWORD key ) override;
	bool Update( oapi::Sketchpad* skp ) override;
	void substituteVariables( char *buffer, int buflen );

	static int MsgProc( UINT msg, UINT mfd, WPARAM wparam, LPARAM lparam );

	/// Registers the mode for this vessel. Returns the mode id; pass it to
	/// VESSEL4::UnregisterMFDMode() in the destructor.
	static int Register( VESSEL4 *vessel );

	ChecklistConnector *conn;
	std::vector<ChecklistGroup> groups;
	DWORD width;
	DWORD height;

	/** Switches this MFD instance to the active procedure screen and refreshes display and buttons (used by physical FDF books). */
	void ShowActiveProcedure();
	/** Applies ShowActiveProcedure to all live ChecklistMFD instances of the vessel; returns how many were updated. */
	static int ShowActiveOnLiveInstances( Atlantis* sts );

private:
	Atlantis* ownerSts;

protected:
	int screen;

	int NumChkLsts;
	bool ChkLstAutoOn;

	int cnt;
	VECTOR3 temptime; //x is hr, y is min, z is sec
	std::string line;

	int TopStep;
	int CurrentStep;
	int displayedGroup;
	int displayedIndex;
	int displayedScheduledGroup;
	int HiLghtdLine;
	bool HiLghtdLineDown;

	std::string DisplayChecklistMissionTime( ChecklistItem *item );
	bool bDisplayMET;

	/// Optional NAV page background (Textures\SSV\ChecklistMFD\<mission>.dds
	/// or Background.dds), 512 x 512.
	SURFHANDLE hBackground;
	void DrawBackground( oapi::Sketchpad* skp );
	std::string DisplayMissionElapsedTime( void );
};

#endif // __SSV_CHECKLISTMFD_H
