/****************************************************************************
  This file is part of Space Shuttle Vessel

  Checklist connector

  Replaces the Project Apollo - NASSP MFDConnector / PanelConnector pair.
  NASSP's MFD lives in a separate DLL and talks to the vessel through
  connector messages; in SSV the checklist MFD is registered by the OV DLL
  itself, so this class just calls Atlantis and the ChecklistController
  directly. Method names are kept the same as NASSP's MFDConnector so the
  ported controller and MFD code read the same.

  Panel item names are "PANEL:SWITCH ID" (e.g. "F3:HUD POWER CDR"), using
  the panel and component identifiers from the vc::Panel* constructors.
  Without a "PANEL:" prefix, every panel is searched.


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
#ifndef __SSV_CHECKLISTCONNECTOR_H
#define __SSV_CHECKLISTCONNECTOR_H

#include <vector>
#include <string>
#include <array>
#include <map>
#include "../dps/ChecklistCommand.h"
#include <OrbiterAPI.h>

class Atlantis;
class ChecklistController;
struct ChecklistItem;
struct ChecklistGroup;
struct ChecklistContainer;

namespace vc
{
	template <class TVessel> class BasicVCComponent;
	template <class TVessel> class BasicPanel;
}

class ChecklistConnector
{
public:
	ChecklistConnector();
	~ChecklistConnector();

	void Connect(Atlantis *vessel, ChecklistController *controller);
	bool IsConnected() const { return (sts != nullptr) && (ctrl != nullptr); }
	Atlantis *GetVessel() const { return sts; }

	// ---------------------------------------------------------------
	// Panel side (NASSP PanelConnector)
	// ---------------------------------------------------------------

	/// Set a panel item flashing, or stop it flashing.
	/// The flashing item is shown in the VC by a blinking marker box
	/// drawn around it (see UpdateMarker()).
	bool SetFlashing(const char *n, bool flash);
	bool GetFlashing(const char *n);
	/// Name of the item currently flashing, or "".
	const char *GetFlashingItem() const { return flashingItem.c_str(); }

	/// Integer position of a switch (BasicSwitch / BasicRotarySwitch),
	/// 0/1 for circuit breakers (OPEN/CLOSED). -1 if not found or unknown.
	int GetState(const char *n);
	/// Position label of a panel item ("ON", "CLOSED", "[2]"...).
	bool GetStateString(const char *n, char *buffer, unsigned long len);
	/// Is the item at the target? Uses positionText if not empty, else position.
	bool IsAtTarget(const char *n, int position, const char *positionText);
	/// Capture accepted-command serials when the active checklist step changes.
	void BeginDPSCommandCheck(const char* item, bool force = false);

	/// Move a switch to an integer position.
	bool SetState(const char *n, int value, bool guard = false, bool hold = false);
	/// Move a switch to a labelled position ("ON", "CLOSED", "[2]"...).
	bool SetStateText(const char *n, const char *text);

	/// Held (spring-loaded) positions, "H" in the Position column.
	/// Auto execute: push the switch to the position, hold it for
	/// HOLD_TIME seconds, then let it spring back (see UpdateHold()).
	bool PulseState(const char *n, int value, const char *text);
	/// Let go of a pulsed switch when its time is up. Call every time step.
	void UpdateHold();
	/// Auto complete: a spring-loaded switch is only at the held position
	/// while the mouse button is down, so the controller checks it every
	/// time step and latches it here once seen.
	void LatchHold(const ChecklistItem &step);
	void ClearHoldLatch() { holdLatch.clear(); }
	bool IsHoldLatched(const ChecklistItem &step) const;

	/// Is this a known panel item?
	bool Exists(const char *n);

	/// Position of a panel item in the vessel frame (from the component's
	/// animation reference point and its panel's mesh offset).
	bool GetItemPosition(const char *n, VECTOR3 &pos);

	/// Move/blink the VC marker on the flashing item. Call every time step.
	void UpdateMarker();
	void PrepareMarker();
	/// Remove the marker mesh (call before the vessel's meshes go away).
	void ReleaseMarker();

	// ---------------------------------------------------------------
	// Checklist side (NASSP MFDConnector)
	// ---------------------------------------------------------------
	bool ChecklistAutocomplete(bool yesno);
	bool ChecklistAutocomplete();
	ChecklistItem *GetChecklistItem(int group, int index);
	std::vector<ChecklistGroup> *GetChecklistList();
	bool failChecklistItem(ChecklistItem *in);
	bool completeChecklistItem(ChecklistItem *in);
	bool gotoChecklistItem(ChecklistItem *in);
	bool undoChecklistItem();
	char *checklistName();
	bool CloseActive();
	int ActiveGroup() const;
	const char* IdleScheduleText() const;
	bool OmsBurnCompleted() const;
	bool MpsDumpCompleted() const;
	bool CanManuallyVerifyMissingDumpData() const;
	bool StartScheduled( int expectedGroup );
	const ChecklistGroup* NextScheduled(double& remaining, double& met) const;
	bool RetrieveChecklist(ChecklistContainer *);
	bool GetChecklistFlashing();
	void SetChecklistFlashing(bool f);
	bool GetAutoExecute();
	void SetAutoExecute(bool autoExec);
	bool GetVariable(int index, char *value);
	double GetMET();

private:
	const char* GetSystemState( const char* name ) const;
    bool IsDPSCommandAccepted(const char* item) const;
    bool GetDPSCommandKey(const char* item, std::string& component, char& key) const;
    std::string dpsCommandItem;
    dps::checklistcommand::Target dpsCommandTarget;
    bool dpsCommandValid = false;
    std::array<uint64_t, 4> dpsCommandBaselines = {};
    std::map<std::string, VECTOR3> dpsKeyCenters; // local mesh group centres

	vc::BasicVCComponent<Atlantis> *FindComponent(const char *n, vc::BasicPanel<Atlantis> **owner = nullptr);

	Atlantis *sts;
	ChecklistController *ctrl;
	std::string flashingItem;

	// held positions
	std::string holdLatch;      // current held step's item, seen at its target
	vc::BasicVCComponent<Atlantis> *pulseSwitch;// switch being held by auto execute
	unsigned short pulseRelease;// position to go back to
	double pulseEnd;            // sim time to let go

	// VC marker
	MESHHANDLE hMarkerTpl;      // marker mesh template (created on first use)
	UINT markerIdx;             // vessel mesh index, (UINT)-1 if not added
	VECTOR3 markerPos;          // current marker position, vessel frame
	std::string markerItem;     // item the marker was placed on
	double markerNextCheck;     // next position re-check (system time)
	bool markerShown;           // marker currently visible (blink phase)
};

#endif // __SSV_CHECKLISTCONNECTOR_H
