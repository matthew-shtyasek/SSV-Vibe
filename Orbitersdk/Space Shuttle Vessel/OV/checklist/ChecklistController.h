/****************************************************************************
  This file is part of Space Shuttle Vessel

  Checklist controller

  Ported from Project Apollo - NASSP (checklistController.h)
  Original: Copyright 2004-2008 Project Apollo - NASSP contributors

  Modifications for Space Shuttle Vessel:
  - Saturn/LEM specific code removed; vessel access goes through
    ChecklistConnector (replaces NASSP MFDConnector/PanelConnector).
  - SaturnEvents replaced with ChecklistEvents (shuttle events).
  - Controller runs on its own clock (seconds of sim time, saved in the
    scenario) so prelaunch checklists work while MET is held at zero.
  - Target positions may be given as labels ("ON", "CLOSED") as well as
    NASSP-style integer positions.
  - DSKY/DEDA keypress items and checklist sounds removed (TODO: shuttle
    keyboard items).
  - BasicExcel is only included by the .cpp files, so including this
    header does not pull "using namespace std" into other files.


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
#ifndef __SSV_CHECKLISTCONTROLLER_H
#define __SSV_CHECKLISTCONTROLLER_H

#include <vector>
#include <deque>
#include <string>
#include <OrbiterAPI.h>
#include "ChecklistConnector.h"

namespace YExcel
{
	class BasicExcel;
	class BasicExcelCell;
}

class Atlantis;
class StepProfiler;

#define ChecklistControllerStartString "<checklist>"
#define ChecklistControllerEndString "</checklist>"
#define ChecklistEventStartString "<events>"
#define ChecklistEventEndString "</events>"
#define ChecklistItemStartString "<item>"
#define ChecklistItemEndString "</item>"
#define ChecklistGroupStartString "<group>"
#define ChecklistGroupEndString "</group>"
#define ChecklistContainerStartString "<container>"
#define ChecklistHistoryStartString "<history_container>"
#define ChecklistContainerEndString "</container>"

// Paths are relative to the Orbiter root folder.
// Without a FILE line in the scenario's <checklist> block, the controller loads
// ChecklistFolder + <mission name> + ".xls" (the scenario's MISSION line, e.g.
// STS-126.xls) if it exists, otherwise DefaultChecklistFile.
#define ChecklistFolder "Doc\\SSV\\Checklists\\"
#define DefaultChecklistFile "Doc\\SSV\\Checklists\\SSV Default Checklist.xls"

/// Number of $n variables available to checklist text (same as NASSP).
const int CHECKLIST_NUM_VARIABLES = 16;
const int CHECKLIST_VARIABLE_LEN = 32;

/// "Event has not happened yet" marker (NASSP used MINUS_INFINITY).
const double CHECKLIST_NO_TIME = -1.0e10;

/// -------------------------------------------------------------
/// Listing of available events to spawn a checklist off of.
/// Negative values are only valid for items, not groups (as NASSP).
/// To add an event: add it here before NUM_CHECKLIST_EVENTS, add its
/// name to ChecklistEventNames in checklistControllerHelpers.cpp, and
/// either detect it in ChecklistController::vesselStep() or call
/// ChecklistController::fireEvent() from the subsystem that knows.
/// -------------------------------------------------------------
enum RelativeEvent
{
	HIDDEN_DELAY = -4,			///< like LAST_ITEM_RELATIVE, but not visible in the MFD.
	LAST_ITEM_RELATIVE = -3,	///< time is relative to completion of the last item.
	CHECKLIST_RELATIVE = -2,	///< time is relative to the start of the checklist.
	MISSION_TIME = -1,			///< time is MET; negative = T-minus, when the LCC has sent the launch time (pad scenarios).
	NO_TIME_DEF = 0,			///< item happens when it is reached.
	LIFTOFF,					///< detected: configuration PRELAUNCH -> STAGE1
	SRB_SEPARATION,				///< detected: configuration -> STAGE2
	ET_SEPARATION,				///< detected: configuration -> ORBITER
	TOUCHDOWN,					///< detected: ground contact after being airborne in ORBITER configuration
	SCENARIO_START,				///< the first time step of a scenario that has no checklist state saved yet
	OMS1_MODE,
	OMS2_MODE,
	OMS2_COMPLETE,
	OMS1_COMPLETE,
	COAST_MODE,
	ORBIT_OPS_MODE,
	DEORBIT_MODE,
	ENTRY_MODE,
	LANDING_MODE,
	MPS_DUMP_COMPLETE,
	NUM_CHECKLIST_EVENTS
};

RelativeEvent checkEvent(const char*, bool Group = false);
const char* eventName(RelativeEvent ev);

/// Excel stores any text with a character outside Latin-1 (an en dash,
/// smart quotes...) as Unicode, which BasicExcel's GetString() does not
/// return. These convert such cells to plain text (dashes -> '-', quotes ->
/// '\'' / '"', others -> '?') so the rows are not skipped.
bool checklistCellHasText(YExcel::BasicExcelCell *cell);
void checklistNormalizeCell(YExcel::BasicExcelCell &cell);

namespace checklist { enum class StepKind; }

enum Status
{
	FAILED = -1,
	PENDING = 0,
	COMPLETE = 1
};

/// -------------------------------------------------------------
/// Event times, on the checklist controller clock.
/// Replaces NASSP SaturnEvents.
/// -------------------------------------------------------------
struct ChecklistEvents
{
	ChecklistEvents();
	void save(FILEHANDLE scn);
	void load(FILEHANDLE scn);

	/// Event time on the controller clock, or CHECKLIST_NO_TIME.
	double eventTime[NUM_CHECKLIST_EVENTS];
	/// Current MET (used for MISSION_TIME items/groups). Negative before
	/// liftoff (T-minus) when the launch time is known, see metValid.
	double met;
	/// Vehicle has launched.
	bool launched;
	/// met can be used: after liftoff, or before it when the planned
	/// liftoff time (GMTLO) has been received from the LCC.
	bool metValid;

	/// Returns true and the time since the event if it has happened.
	bool since(RelativeEvent ev, double clock, double &t) const;
};

/// -------------------------------------------------------------
/// A "checklist group" which defines an available checklist
/// "program"
/// -------------------------------------------------------------
struct ChecklistGroup
{
	ChecklistGroup()
	{
		group = -1;
		time = 0;
		deadline = 0;
		relativeEvent = NO_TIME_DEF;
		manualSelect = false;
		autoSelect = false;
		essential = false;
		name[0] = 0;
		heading[0] = 0;
		autoSlow = false;
		soundFile[0] = 0;
		called = false;
	}

	/// Load this checklist group up from a file.
	void init(std::vector<YExcel::BasicExcelCell> &);
	/// Scenario handling.
	void load(FILEHANDLE);
	void save(FILEHANDLE);
	/// Check whether this group should be loaded in this timestep
	bool checkExec(double, ChecklistEvents &, double previousClock, double previousMet);
	bool obsolete(const ChecklistEvents&) const;

	/// index defined at runtime.
	int group;
	/// Time at which this group should be executed.
	double time;
	/// Time after which this group should not be executed automatically.
	double deadline;
	/// Event relative to which the time triggers.
	RelativeEvent relativeEvent;
	/// Group can be manually selected from the MFD.
	bool manualSelect;
	/// Checklist can be automatically selected.
	bool autoSelect;
	/// Checklist group must be executed and takes priority over the
	/// existing one, which is stacked and resumed afterwards.
	bool essential;
	/// Name of the group (also the name of its worksheet).
	char name[100];
	/// Heading
	char heading[100];
	/// Auto slow when this group is spawned.
	bool autoSlow;
	/// name of sound file (read but not yet played in SSV).
	char soundFile[100];
	/// Boolean defining if this has been called yet.
	bool called;
	bool oneShot = false; // a completed nested safing procedure need not repeat
};

/// -------------------------------------------------------------
/// An individual element in a checklist program.
/// -------------------------------------------------------------
struct ChecklistItem
{
	ChecklistItem();

	/// Load ChecklistItem from excel row
	void init(std::vector<YExcel::BasicExcelCell> &, const std::vector<ChecklistGroup> &);
	/// Scenario load/save.
	void load(FILEHANDLE);
	void save(FILEHANDLE);

	bool iterate(ChecklistConnector *conn, bool autoexec);
	void setFlashing(ChecklistConnector *conn, bool flashing);
	double getAutoexecuteSlowDelay(ChecklistConnector *conn);
	bool checkIterate(ChecklistConnector *conn);

	/// Check whether this item should be executed in this timestep
	bool checkExec(double, double, double, ChecklistEvents &, bool autoexecuteAllItemsAutomatic);

	/// group id (runtime).
	int group;
	/// index within the group.
	int index;
	/// Time relative to relativeEvent.
	double time;
	RelativeEvent relativeEvent;
	/// group to call on failure / on completion.
	int failGroup;
	int callGroup;
	checklist::StepKind kind;
	bool required = false; // an actual technical condition; FAIL remains an explicit skip
	/// Text to display.
	char text[100];
	/// Panel number or description
	char panel[100];
	/// Heading
	char heading1[100];
	/// Subheading
	char heading2[100];
	/// extra text to display when the info button is pressed.
	char info[300];
	/// Variable set list, evaluated when item activated
	char varlist[256];
	/// define whether this item happens automatically in auto execute mode
	bool automatic;
	/// panel item: "PANEL:SWITCH ID" (e.g. "F3:HUD POWER CDR") or just
	/// "SWITCH ID" to search every panel.
	char item[100];
	/// integer target position (NASSP style). -1 = no switch to check.
	int position;
	/// label target position (e.g. "ON"). Used instead of position if set.
	char positionText[32];
	bool guard;
	bool hold;
	bool lineFeed;
	/// Status, saved and loaded.
	Status status;

	bool operator==(ChecklistItem);
};

class ChecklistController;

/// -------------------------------------------------------------
/// An active checklist "program": group definition, its items and
/// an iterator on the current item.
/// -------------------------------------------------------------
struct ChecklistContainer
{
	ChecklistContainer();
	ChecklistContainer(const ChecklistGroup &, ChecklistController &, double, bool dontspawn = false);
	ChecklistContainer(const ChecklistContainer &);
	void operator=(const ChecklistContainer &);

	void save(FILEHANDLE, bool archived = false);
	void load(FILEHANDLE, ChecklistController &);

	ChecklistGroup program;
	std::vector<ChecklistItem> set;
	std::vector<ChecklistItem>::iterator sequence;
	/// Controller clock when this checklist was started.
	double startTime;
	double itemTime = CHECKLIST_NO_TIME;
	bool started = false; // a queued offer has not yet started relative delays
	bool independentStart = true; // scheduled or explicitly selected; UNDO must not rewind the suspended procedure
private:
	static void initSet(const ChecklistGroup &, std::vector<ChecklistItem> &, ChecklistController &);
	friend class ChecklistController;
};

/// -------------------------------------------------------------
/// The controller. One per Atlantis.
/// -------------------------------------------------------------
class ChecklistController
{
public:
	ChecklistController();
	~ChecklistController();

	/// See NASSP: group != -1 starts that group; otherwise index is relative
	/// to the current item.
	ChecklistItem *getChecklistItem(int group, int index);
	std::vector<ChecklistGroup> *getChecklistList();
	bool failChecklistItem(ChecklistItem*);
	bool completeChecklistItem(ChecklistItem*);
	bool gotoChecklistItem(ChecklistItem*);
	bool undoChecklistItem();
	bool autoComplete(bool);
	bool autoComplete();

	/// Load the mission's checklist file (see ChecklistFolder), or the default.
	bool init();
	/// Load a checklist file (path relative to Orbiter root). Empty or
	/// missing file falls back to the default file. Can only be done once.
	bool init(const char *checkFile);
	bool init(const char *checkFile, bool SetFileName);
	/// True once a checklist file has been loaded.
	bool isInitialised() const { return initCalled; }
	const char* GetLoadedFileName() const { return FileName; }

	void save(FILEHANDLE scn);
	/// Call after reading the "<checklist>" line from the scenario.
	void load(FILEHANDLE scn);

	bool autoExecute(bool set);
	bool autoExecute();
	bool autoExecuteSlow(bool input);
	void autoExecuteAllItemsAutomatic(bool input) { autoexecuteAllItemsAutomatic = input; };

	/// Link to the vessel. Required before anything else works.
	bool linktoVessel(Atlantis *);

	/// Call every Atlantis::clbkPreStep (after MET is updated). Advances the
	/// controller clock, detects events and runs the checklist.
	void vesselStep(double simdt, StepProfiler* profile = nullptr, double simt = 0.0);

	/// Mark an event as having happened now (if not already set).
	void fireEvent(RelativeEvent ev);

	/// Planned liftoff time (MJD), from Atlantis::SetGMTLO() (sent by the LCC
	/// on the pad, and again when the count resumes after a hold). Gives a
	/// negative MET (T-minus) before liftoff for MISSION_TIME.
	void setLaunchMJD(double mjd) { launchMJD = mjd; }
	double getLaunchMJD() const { return launchMJD; }
	/// MET, or T-minus time (negative) before liftoff when known.
	double getMissionTime() const { return events.met; }
	bool isMissionTimeValid() const { return events.metValid; }

	/// NASSP timestep, called by vesselStep().
	void timestep(double missiontime, ChecklistEvents eventController);

	char *activeName();
	bool closeActive();
	int activeGroup() const { return active.program.group; }
	const char* idleScheduleText() const;
	bool startScheduled( int expectedGroup );
	const ChecklistGroup* nextScheduled( double& remaining, double& met ) const;
	bool retrieveChecklistContainer(ChecklistContainer *);
	bool getFlashing() { return flashing; };
	void setFlashing(bool f) { flashing = f; };

	/// Checklist $n variables (replaces Saturn/LEM Checklist_Variable).
	bool setVariable(int index, const char *value);
	bool getVariable(int index, char *value);

	double getClock() const { return clock; }
	const ChecklistEvents &getEvents() const { return events; }
	ChecklistConnector *getConnector() { return &conn; }

private:
	bool complete;
	bool initCalled;
	std::deque<ChecklistContainer> action;
	std::deque<ChecklistContainer> history;
	void rememberActive();
	void activate(const ChecklistContainer&);
	void advanceQueue();
	bool restorePrevious();
	void refreshActive();
	bool completedOneShot(int group) const;
	bool hasOnlyCompletedCalls(int group) const;
	bool unavailableCall(const ChecklistItem& item) const;
	ChecklistContainer active;
	double lastMissionTime;
	double lastScheduleClock;
	double lastScheduleMet;
	bool init(bool);
	bool autoexecute;
	bool autoexecuteSlow;
	double autoexecuteSlowDelay;
	bool autoexecuteAllItemsAutomatic;
	bool spawnCheck(int, bool, bool automagic = false, bool explicitSelection = false);
	bool doSpawnCheck(int, bool, bool automagic = false, bool explicitSelection = false);
	ChecklistConnector conn;
	void iterate();
	char FileName[256];
	std::vector<ChecklistGroup> groups_manual;
	bool flashing;
	double lastItemTime;
	bool waitForCompletion;
	bool iterateChecklistItem(double missiontime, ChecklistEvents eventController, bool autoexec = false);

	/// SSV additions
	Atlantis *sts;
	double clock;
	ChecklistEvents events;
	int prevStatus;
	bool wasAirborne;
	double launchMJD;
	char variables[CHECKLIST_NUM_VARIABLES][CHECKLIST_VARIABLE_LEN];

protected:
	YExcel::BasicExcel *file;
	std::vector<ChecklistGroup> groups;
	std::vector<std::vector<ChecklistItem>> preparedItems;

public:
	friend struct ChecklistContainer;
};

#endif // __SSV_CHECKLISTCONTROLLER_H
