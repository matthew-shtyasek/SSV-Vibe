/****************************************************************************
  This file is part of Space Shuttle Vessel

  Checklist controller

  Ported from Project Apollo - NASSP (checklistController.cpp)
  Original: Copyright 2004-2008 Project Apollo - NASSP contributors
  See ChecklistController.h for the list of SSV modifications.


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
#include "ChecklistController.h"
#include "ChecklistState.h"
#include <StepProfiler.h>
#include "BasicExcelVC6.hpp"
#include "../Atlantis.h"
#include "../ParameterValues.h"
#include "../mission/Mission.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <algorithm>

#pragma warning ( push )
#pragma warning ( disable:4018 )
#pragma warning ( disable:4996 )

using YExcel::BasicExcel;
using YExcel::BasicExcelCell;
using YExcel::BasicExcelWorksheet;


ChecklistController::ChecklistController()
{
	initCalled = false;
	FileName[0] = 0;
	sts = nullptr;
	clock = 0.0;
	prevStatus = -1;
	wasAirborne = false;
	launchMJD = -1.0;
	for (int i = 0; i < CHECKLIST_NUM_VARIABLES; i++) variables[i][0] = 0;
	file = new BasicExcel();
	init( false );
}

ChecklistController::~ChecklistController()
{
	delete file;
}

ChecklistItem *ChecklistController::getChecklistItem( int group, int index )
{
	if (group != -1)
	{
		spawnCheck( group, false, false, true );
	}
	if (active.program.group == -1)
		return NULL;
	if (active.set.size() == 0)
		return NULL;
	if (index + active.sequence->index >= static_cast<int>(active.set.size()))
		return NULL;
	if (index + active.sequence->index < 0)
		return NULL;
	return &(active.set[active.sequence->index + index]);
}

std::vector<ChecklistGroup> *ChecklistController::getChecklistList()
{
	groups_manual.clear();
	for (size_t i = 0; i < groups.size(); i++)
		if (checklist::CanSelectProcedure( groups[i].manualSelect, groups[i].autoSelect, groups[i].relativeEvent != NO_TIME_DEF ))
			groups_manual.push_back( groups[i] );
	return &groups_manual;
}

bool ChecklistController::failChecklistItem( ChecklistItem* input )
{
	int failure = input->callGroup >= 0 ? -1 : input->failGroup;
	if (input->group != active.program.group)
		return false;
	if (input->index >= static_cast<int>(active.set.size()))
		return false;
	active.set[input->index].status = FAILED;
	active.set[input->index].setFlashing( &conn, false );
	lastItemTime = clock;
	iterate();
	if (failure != -1)
		return spawnCheck( failure, true );
	return true;
}

bool ChecklistController::completeChecklistItem( ChecklistItem* input )
{
	int callGroup = input->callGroup;
	if (input->group != active.program.group)
		return false;
	if (input->index >= static_cast<int>(active.set.size()))
		return false;
	active.set[input->index].status = COMPLETE;
	active.set[input->index].setFlashing( &conn, false );
	lastItemTime = clock;
	iterate();
	if (callGroup != -1)
	{
		return spawnCheck( callGroup, false );
	}
	return true;
}

bool ChecklistController::gotoChecklistItem( ChecklistItem* input )
{
	if (input->index >= static_cast<int>(active.set.size()))
		return false;

	ChecklistItem* currentItem = getChecklistItem( -1, 0 );
	if (!currentItem)
		return false;

	if (currentItem->index > input->index)
	{
		for (int i = currentItem->index; i > input->index; i--)
		{
			active.set[i].status = PENDING;
			active.set[i].setFlashing( &conn, false );
			active.sequence--;
		}
		autoexecuteSlowDelay = active.sequence->getAutoexecuteSlowDelay( &conn );
	}
	else
	{
		for (int i = currentItem->index; i < input->index; i++)
		{
			active.set[i].status = COMPLETE;
			active.set[i].setFlashing( &conn, false );
			iterate();
			// We don't want to perform a spawn check; that will perform call groups.
		}
	}
	lastItemTime = clock;
	if (active.program.group != -1) conn.BeginDPSCommandCheck(active.sequence->item, true);
	return true;
}

bool ChecklistController::undoChecklistItem()
{
	ChecklistItem* curItem = getChecklistItem( -1, 0 );
	if (curItem)
	{
		active.set[curItem->index].status = PENDING;
		active.set[curItem->index].setFlashing( &conn, false );
	}

	ChecklistItem* lastItem = getChecklistItem( -1, -1 );
	// No last item, i.e. this checklist has just begun.
	if (!lastItem)
	{
		if (active.program.group == -1) return restorePrevious();
		const int closedGroup = active.program.group;
		const bool independentStart = active.independentStart;
		if (independentStart && restorePrevious()) return true;
		if (!closeActive()) return false;
		// Only a called child can undo the actual calling step. A scheduled or
		// explicitly selected procedure returns to the suspended step as-is.
		if (active.program.group != -1 && active.sequence->index > 0 &&
			checklist::ShouldRewindCaller( independentStart, (active.sequence - 1)->callGroup, (active.sequence - 1)->failGroup, closedGroup ))
		{
			active.sequence--;
			// Unmark the current item (that called the group we were just in) as completed
			ChecklistItem* curItem2 = getChecklistItem( -1, 0 );
			if (curItem2)
			{
				active.set[curItem2->index].status = PENDING;
				active.set[curItem2->index].setFlashing( &conn, false );
			}
		}
	}
	else
	{
		// Unmark the last item as completed and decrement iterator.
		active.set[lastItem->index].status = PENDING;
		active.set[lastItem->index].setFlashing( &conn, true );
		active.sequence--;
	}
	lastItemTime = clock;
	if (active.program.group != -1 && active.set.size())
	{
		conn.BeginDPSCommandCheck(active.sequence->item, true);
		autoexecuteSlowDelay = active.sequence->getAutoexecuteSlowDelay( &conn );
	}
	return true;
}

bool ChecklistController::autoComplete( bool input )
{
	bool temp = complete;
	complete = input;
	return temp;
}

bool ChecklistController::autoComplete()
{
	return complete;
}

bool ChecklistController::init()
{
	// mission specific file, e.g. Doc\Space Shuttle Vessel\Checklists\STS-126.xls
	if (sts && sts->GetMissionData())
	{
		std::string f = std::string( ChecklistFolder ) + sts->GetMissionData()->GetMissionFileName() + ".xls";
		FILE *h = fopen( f.c_str(), "rb" );
		if (h)
		{
			fclose( h );
			return init( f.c_str(), true );
		}
	}
	return init( DefaultChecklistFile, true );
}

bool ChecklistController::init( const char *checkFile )
{
	if (!init( true ))
		return false;

	const char* loadedFile = checkFile;
	bool ok = false;
	if (checkFile && *checkFile)
		ok = file->Load( checkFile );
	if (!ok)
	{
		if (checkFile && *checkFile && _stricmp( checkFile, DefaultChecklistFile ))
			oapiWriteLogV( "(SSV_OV) [WARNING] Checklist: could not load \"%s\", trying default", checkFile );
		loadedFile = DefaultChecklistFile;
		ok = file->Load( loadedFile );
	}
	if (!ok)
	{
		oapiWriteLogV( "(SSV_OV) [ERROR] Checklist: could not load default checklist \"%s\"", DefaultChecklistFile );
		initCalled = false;
		return false;
	}

	strncpy( FileName, loadedFile, sizeof(FileName) - 1 );
	FileName[sizeof(FileName) - 1] = 0;
	BasicExcelWorksheet* sheet;
	std::vector<BasicExcelCell> cells;
	ChecklistGroup temp;

	sheet = file->GetWorksheet( "GROUPS" );
	if (sheet)
	{
		for (int i = 1; i < sheet->GetTotalRows(); i++)// row 0 is the header row
		{
			// Ignore empty texts
			if (checklistCellHasText( sheet->Cell( i, 0 ) ))
			{
				for (int ii = 0; ii < 11 /* Optional one-shot policy in column 10 */; ii++)
				{
					cells.push_back( *sheet->Cell( i, ii ) );
					checklistNormalizeCell( cells.back() );
				}
				temp.init( cells );
				temp.group = static_cast<int>(groups.size());
				groups.push_back( temp );
				temp = ChecklistGroup();
				cells = std::vector<BasicExcelCell>();
			}
		}
		oapiWriteLogV( "(SSV_OV) [INFO] Checklist: loaded %d checklist groups from \"%s\"", static_cast<int>(groups.size()), FileName[0] ? FileName : checkFile );
	}
	if (groups.empty())
	{
		oapiWriteLog( "(SSV_OV) [ERROR] Checklist: no usable GROUPS entries" );
		initCalled = false;
		return false;
	}
	// Parse every worksheet once during scenario initialization. Spawning or
	// previewing a procedure only copies the prepared immutable item definitions.
	preparedItems.resize( groups.size() );
	for (const auto& group : groups)
		ChecklistContainer::initSet( group, preparedItems[group.group], *this );
	return true;
}

bool ChecklistController::init( const char *checkFile, bool SetFileName )
{
	(void)SetFileName;// record the file actually loaded, including fallback
	return init( checkFile );
}

void ChecklistController::save( FILEHANDLE scn )
{
	char buf[64];
	oapiWriteScenario_string( scn, ChecklistControllerStartString, "" );
	if (FileName[0]) oapiWriteScenario_string( scn, "FILE", FileName );
	oapiWriteScenario_int( scn, "COMPLETE", (complete ? 1 : 0) );
	oapiWriteScenario_int( scn, "FLASHING", (flashing ? 1 : 0) );
	oapiWriteScenario_int( scn, "AUTOEXECUTE", (autoexecute ? 1 : 0) );
	sprintf_s( buf, sizeof(buf), "%.3f", clock );
	oapiWriteScenario_string( scn, "CLOCK", buf );
	if (launchMJD > 0.0)
	{
		sprintf_s( buf, sizeof(buf), "%.10f", launchMJD );
		oapiWriteScenario_string( scn, "GMTLO", buf );
	}
	sprintf_s( buf, sizeof(buf), "%.3f", lastItemTime );
	oapiWriteScenario_string( scn, "LASTITEMTIME", buf );
	sprintf_s( buf, sizeof(buf), "%.3f", autoexecuteSlowDelay );
	oapiWriteScenario_string( scn, "AUTOEXECUTESLOWDELAY", buf );
	oapiWriteScenario_int( scn, "WAITFORCOMPLETION", (waitForCompletion ? 1 : 0) );
	for (int i = 0; i < CHECKLIST_NUM_VARIABLES; i++)
	{
		if (variables[i][0] == 0) continue;
		char name[16];
		sprintf_s( name, sizeof(name), "VAR%d", i );
		oapiWriteScenario_string( scn, name, variables[i] );
	}

	events.save( scn );

	if (active.program.group != -1)
	{
		active.itemTime = lastItemTime;
		active.save( scn );
	}

	for (size_t i = 0; i < action.size(); i++)
		action[i].save( scn );
	for (auto& archived : history)
		archived.save( scn, true );

	for (size_t i = 0; i < groups.size(); i++)
		if (groups[i].called)
			groups[i].save( scn );

	oapiWriteScenario_string( scn, ChecklistControllerEndString, "" );
}

void ChecklistController::load( FILEHANDLE scn )
{
	char *line;
	while (oapiReadScenario_nextline( scn, line ))
	{
		if (!_strnicmp( line, ChecklistControllerEndString, strlen( ChecklistControllerEndString ) )) break;

		if (!_strnicmp( line, "FILE", 4 ))
		{
			// FILE must be the first line in the block so the groups exist
			// before containers and groups are loaded
			const char *p = line + 4;
			while (*p == ' ' || *p == '\t') p++;
			const std::string requested( p );
			if (!init( requested.c_str(), true ) || _stricmp( FileName, requested.c_str() ))
			{
				// Group/item indices are specific to the saved workbook. Never restore
				// them onto a fallback workbook; consume the block and start fresh.
				oapiWriteLog( "(SSV_OV) [WARNING] Checklist: progress ignored because workbook differs" );
				while (oapiReadScenario_nextline( scn, line ))
					if (!_strnicmp( line, ChecklistControllerEndString, strlen( ChecklistControllerEndString ) )) break;
				return;
			}
		}
		else if (!_strnicmp( line, "COMPLETE", 8 ))
		{
			int i = 0;
			sscanf( line + 8, "%d", &i );
			complete = (i != 0);
		}
		else if (!_strnicmp( line, "FLASHING", 8 ))
		{
			int i = 0;
			sscanf( line + 8, "%d", &i );
			flashing = (i != 0);
		}
		else if (!_strnicmp( line, "AUTOEXECUTESLOWDELAY", 20 ))
		{
			sscanf( line + 20, "%lf", &autoexecuteSlowDelay );
		}
		else if (!_strnicmp( line, "AUTOEXECUTE", 11 ))
		{
			int i = 0;
			sscanf( line + 11, "%d", &i );
			autoexecute = false;
			(void)i;
		}
		else if (!_strnicmp( line, "CLOCK", 5 ))
		{
			sscanf( line + 5, "%lf", &clock );
		}
		else if (!_strnicmp( line, "GMTLO", 5 ))
		{
			sscanf( line + 5, "%lf", &launchMJD );
		}
		else if (!_strnicmp( line, "LASTITEMTIME", 12 ))
		{
			sscanf( line + 12, "%lf", &lastItemTime );
		}
		else if (!_strnicmp( line, "WAITFORCOMPLETION", 17 ))
		{
			int i = 0;
			sscanf( line + 17, "%d", &i );
			waitForCompletion = (i != 0);
		}
		else if (!_strnicmp( line, "VAR", 3 ))
		{
			int i = -1;
			if ((sscanf( line + 3, "%d", &i ) == 1) && (i >= 0) && (i < CHECKLIST_NUM_VARIABLES))
			{
				const char *p = line + 3;
				while (*p >= '0' && *p <= '9') p++;
				while (*p == ' ' || *p == '\t') p++;
				strncpy( variables[i], p, CHECKLIST_VARIABLE_LEN - 1 );
				variables[i][CHECKLIST_VARIABLE_LEN - 1] = 0;
			}
		}
		else if (!_strnicmp( line, ChecklistEventStartString, strlen( ChecklistEventStartString ) ))
		{
			events.load( scn );
		}
		else if (checklist::IsScenarioMarker( line, ChecklistContainerStartString ) || checklist::IsScenarioMarker( line, ChecklistHistoryStartString ))
		{
			const bool archived = checklist::IsScenarioMarker( line, ChecklistHistoryStartString );
			if (!initCalled) init();// no FILE line: use default so the groups exist
			ChecklistContainer temp;
			temp.load( scn, *this );
			if (temp.program.group != -1 && !temp.set.empty())
			{
				if (archived)
					history.push_back( temp );
				else if (active.program.group == -1)
					active = temp;
				else
					action.push_back( temp );
			}
		}
		else if (!_strnicmp( line, ChecklistGroupStartString, strlen( ChecklistGroupStartString ) ))
		{
			if (!initCalled) init();
			if (!oapiReadScenario_nextline( scn, line )) break;
			if (checklist::IsScenarioMarker( line, ChecklistGroupEndString )) continue;
			int i = -1;
			if (checklist::ParseScenarioIndex( line, "INDEX", 0, static_cast<int>(groups.size()) - 1, i ))
				groups[i].load( scn );
			else
				while (oapiReadScenario_nextline( scn, line ))
					if (checklist::IsScenarioMarker( line, ChecklistGroupEndString )) break;
		}
	}
	// no FILE line in the scenario: load the default
	if (!initCalled) init();
	if (active.program.group != -1 && active.itemTime != CHECKLIST_NO_TIME) lastItemTime = active.itemTime;
	iterate();
	conn.BeginDPSCommandCheck(active.program.group != -1 && !active.set.empty() ? active.sequence->item : "", true);
	refreshActive();
}

bool ChecklistController::autoExecute( bool input )
{
	bool temp = autoexecute;
	autoexecute = false;
	(void)input;
	return temp;
}

bool ChecklistController::autoExecuteSlow( bool input )
{
	bool temp = autoexecuteSlow;
	autoexecuteSlow = input;
	return temp;
}

bool ChecklistController::autoExecute()
{
	return autoexecute;
}

bool ChecklistController::linktoVessel( Atlantis *vessel )
{
	sts = vessel;
	conn.Connect( vessel, this );
	return vessel != nullptr;
}

bool ChecklistController::init( bool input )
{
	if (initCalled)
		return false;

	initCalled = input;
	complete = true;
	flashing = false;
	lastMissionTime = CHECKLIST_NO_TIME;
	lastScheduleClock = CHECKLIST_NO_TIME;
	lastScheduleMet = CHECKLIST_NO_TIME;
	lastItemTime = CHECKLIST_NO_TIME;
	autoexecute = false;
	autoexecuteSlow = false;
	autoexecuteSlowDelay = 4;
	autoexecuteAllItemsAutomatic = false;
	waitForCompletion = false;
	return true;
}

bool ChecklistController::spawnCheck( int group, bool failed, bool automagic, bool explicitSelection )
{
	const int previousActive = active.program.group;
	if (doSpawnCheck( group, failed, automagic, explicitSelection ))
	{
		// Enqueuing another procedure must not change the active step's wait state.
		if (active.program.group == previousActive) return true;
		iterate();
		conn.ClearHoldLatch();
		if (active.program.group != -1 && active.set.size())
		{
			waitForCompletion = !active.sequence->checkIterate( &conn );
			autoexecuteSlowDelay = active.sequence->getAutoexecuteSlowDelay( &conn );
		}
		else
			waitForCompletion = false;
		return true;
	}
	return false;
}

bool ChecklistController::completedOneShot(int group) const
{
	if (group < 0 || !groups[group].oneShot) return false;
	return std::any_of(history.begin(), history.end(), [&](const ChecklistContainer& saved) {
		return saved.program.group == group && !saved.set.empty() &&
			saved.sequence->index == static_cast<int>(saved.set.size()) - 1 && saved.sequence->status == COMPLETE;
	});
}

bool ChecklistController::hasOnlyCompletedCalls(int group) const
{
	const auto& items = preparedItems[group];
	return !items.empty() && std::all_of(items.begin(), items.end(), [&](const ChecklistItem& item) {
		return completedOneShot(item.callGroup);
	});
}

bool ChecklistController::unavailableCall(const ChecklistItem& item) const
{
	if (item.callGroup < 0 || !sts) return false;
	const auto* mission = sts->GetMissionData();
	if (!mission) return false;
	if (!_stricmp(item.item, "CFG:RMS")) return !mission->HasRMS(true);
	if (!_stricmp(item.item, "CFG:ODS")) return !mission->HasODS();
	return false;
}

bool ChecklistController::doSpawnCheck( int group, bool failed, bool automagic, bool explicitSelection )
{
	// verify integrity of input.
	if (group < 0)
		return false;
	if (group >= static_cast<int>(groups.size()))
		return false;
	if (!failed && !automagic && !checklist::CanSelectProcedure( groups[group].manualSelect, groups[group].autoSelect, groups[group].relativeEvent != NO_TIME_DEF ))
		return false;
	if (!failed && automagic && !groups[group].autoSelect) // Not a failure spawn, auto, not permitted to be auto
		return false;
	if (active.program.group == group) // Already active
		return true;
	if (!explicitSelection && !failed && (completedOneShot(group) || hasOnlyCompletedCalls(group)))
	{
		groups[group].called = true;
		return true;
	}

	// Begin checking if it's queued up.
	int location = -1;
	for (int i = 0; i < static_cast<int>(action.size()); i++)
		if (action[i].program.group == group)
			location = i;

    const bool scheduled = groups[group].autoSelect && groups[group].relativeEvent != NO_TIME_DEF;
    const bool nested = !automagic && !explicitSelection && !failed;
    const auto archived = std::find_if(history.begin(), history.end(), [&](const ChecklistContainer& saved) {
        return saved.program.group == group;
    });
    const bool archivedComplete = archived != history.end() && !archived->set.empty() &&
        archived->sequence->index == static_cast<int>(archived->set.size()) - 1 && archived->sequence->status != PENDING;
    if (nested && groups[group].oneShot && archivedComplete && location == -1) return true;
    if (checklist::SkipRepeatedSchedule(scheduled, groups[group].called, explicitSelection, failed, location > -1) &&
        (!nested || archived == history.end() || archivedComplete)) return true;

	// An automatic offer must not move an already queued procedure.
	if (location > -1 && automagic)
		return true;

	ChecklistContainer temp;
	if (location > -1)
	{
		temp = action[location];
		for (int i = location; i < static_cast<int>(action.size()) - 1; i++)
			action[i] = action[i + 1];
		action.pop_back();
	}
	else
	{
		if (explicitSelection || ((nested || automagic) && !archivedComplete))
		{
			for (auto it = history.begin(); it != history.end(); ++it)
			{
				if (it->program.group != group) continue;
				temp = *it;
				history.erase( it );
				if (!temp.set.empty() && temp.sequence->status != PENDING) temp.sequence->status = PENDING;
				break;
			}
		}
		if (temp.program.group == -1) temp = ChecklistContainer( groups[group], *this, clock, true );
	}

	if (temp.set.size() == 0)
	{
		oapiWriteLogV( "(SSV_OV) [WARNING] Checklist: group \"%s\" has no items", groups[group].name );
		return false;
	}

	groups[group].called = true;
	temp.independentStart = automagic || explicitSelection;

	// Case 1: failed
	if (failed)
	{
		if (active.program.group == -1)
		{
			activate( temp );
			return true;
		}
		else
		{
			active.sequence->setFlashing( &conn, false );
			active.itemTime = lastItemTime;
			action.push_front( active );
			activate( temp );
			return true;
		}
	}
	// Scheduled procedures are advisory: never interrupt the current checklist.
	switch (checklist::PlaceProcedure( active.program.group != -1, automagic, explicitSelection || nested, active.program.essential ))
	{
		case checklist::ProcedurePlacement::Active:
			activate( temp );
			break;
		case checklist::ProcedurePlacement::QueueBack:
			action.push_back( temp );
			break;
		case checklist::ProcedurePlacement::QueueFront:
			action.push_front( temp );
			break;
		case checklist::ProcedurePlacement::SuspendActive:
			active.sequence->setFlashing( &conn, false );
			active.itemTime = lastItemTime;
			action.push_front( active );
			activate( temp );
			break;
	}
	return true;
}

void ChecklistController::iterate()
{
	while (active.program.group != -1 && active.set.size())
	{
		if (active.sequence->status == PENDING)
		{
			if (!completedOneShot(active.sequence->callGroup) && !unavailableCall(*active.sequence)) break;
			active.sequence->status = COMPLETE;
		}
		if (active.sequence->index == (static_cast<int>(active.set.size()) - 1))
		{
			rememberActive();
			advanceQueue();
		}
		else
		{
			active.sequence++;
			conn.BeginDPSCommandCheck(active.sequence->item, true);
			autoexecuteSlowDelay = active.sequence->getAutoexecuteSlowDelay( &conn );
		}

		if (active.program.group == -1 || active.set.size() == 0) break;

		// Variables: $n="value", $m="value"
		if (active.sequence->varlist[0] == '$')
		{
			char vars[256];
			strncpy( vars, active.sequence->varlist, sizeof(vars) - 1 );// strtok is destructive
			vars[sizeof(vars) - 1] = 0;
			char *token = strtok( vars, "=" );
			while (token != NULL)
			{
				int index = atoi( token + 1 );
				token = strtok( NULL, "\"" );// find value
				setVariable( index, token ? token : "" );
				token = strtok( NULL, ", \n=" );// next index
			}
		}
		waitForCompletion = (active.program.group != -1 && !active.sequence->checkIterate( &conn ));
	}
}

bool ChecklistController::iterateChecklistItem( double missiontime, ChecklistEvents eventController, bool autoexec )
{
	if (active.program.group != -1 && active.set.size() &&
		active.sequence->checkExec( missiontime, active.startTime, lastItemTime, eventController, (complete && autoexecute && autoexecuteAllItemsAutomatic) ))
	{
		if (active.sequence->iterate( &conn, autoexec ))
		{
			completeChecklistItem( &(*active.sequence) );
			return true;
		}
		else
		{
			autoexecuteSlowDelay = active.sequence->getAutoexecuteSlowDelay( &conn );
		}
	}
	return false;
}

void ChecklistController::timestep( double missiontime, ChecklistEvents eventController )
{
	// Flashing
	if (active.program.group != -1)
	{
		if (active.set.size() == 0)
		{
			oapiWriteLog( "(SSV_OV) [ERROR] Checklist: Invalid/empty checklist group! Something is wrong with your scenario." );
			active = ChecklistContainer();
			return;
		}
		else if (active.sequence->checkExec( missiontime + 1, active.startTime, lastItemTime, eventController, true ))
		{
			conn.BeginDPSCommandCheck(active.sequence->item);
			active.sequence->setFlashing( &conn, flashing );
		}
	}

	// Even on "non executing" timesteps, we want to allow to complete at least one checklist item
	if (complete && ((autoexecute && !autoexecuteSlow) || (!autoexecute && waitForCompletion)))
	{
		iterateChecklistItem( missiontime, eventController );
	}

	// Exit if less than one second
	if (missiontime < (lastMissionTime + 1.0))
		return;
	if (complete && ((autoexecute && autoexecuteSlow) || (!autoexecute && !waitForCompletion)) && missiontime < (lastMissionTime + autoexecuteSlowDelay))
		return;

	lastMissionTime = missiontime;

	// Do checklist items
	if (complete)
	{
		if (autoexecute)
		{
			if (autoexecuteSlow)
			{
				iterateChecklistItem( missiontime, eventController, true );
			}
			else
			{
				while (iterateChecklistItem( missiontime, eventController, true ));
			}
		}
		else
		{
			iterateChecklistItem( missiontime, eventController );
		}
	}

	// Check for groups needing spawn
	for (int i = 0; i < static_cast<int>(groups.size()); i++)
	{
		if (checklist::IsOutstandingSchedule( groups[i].autoSelect, groups[i].called, groups[i].relativeEvent != NO_TIME_DEF ))
		{
			if (groups[i].checkExec( lastMissionTime, eventController, lastScheduleClock, lastScheduleMet ))
			{
				spawnCheck( i, false, true );
			}
		}
	}
	lastScheduleClock = lastMissionTime;
	lastScheduleMet = eventController.metValid ? eventController.met : CHECKLIST_NO_TIME;
}

void ChecklistController::fireEvent( RelativeEvent ev )
{
	if ((ev <= NO_TIME_DEF) || (ev >= NUM_CHECKLIST_EVENTS)) return;
	if (events.eventTime[ev] != CHECKLIST_NO_TIME) return;
	events.eventTime[ev] = clock;
	oapiWriteLogV( "(SSV_OV) [INFO] Checklist: event %s at checklist clock %.1f s", eventName( ev ), clock );
}

void ChecklistController::vesselStep( double simdt, StepProfiler* profile, double simt )
{
	if (!sts) return;

	clock += simdt;
	StepProfiler::Scope eventTiming( profile, "checklist_events", "pre", simt );

	// first step of a scenario with no saved checklist events
	if (events.eventTime[SCENARIO_START] == CHECKLIST_NO_TIME) fireEvent( SCENARIO_START );

	// --- event detection -------------------------------------------------
	int status = sts->Get_status();
	events.launched = (status > STATE_PRELAUNCH);
	if (events.launched)
	{
		events.met = sts->GetMET();
		events.metValid = true;
	}
	else if (launchMJD > 0.0)
	{
		// T-minus: negative time to the planned liftoff
		events.met = (oapiGetSimMJD() - launchMJD) * 86400.0;
		events.metValid = true;
	}
	else
	{
		events.met = 0.0;
		events.metValid = false;
	}

	if (events.launched && (events.eventTime[LIFTOFF] == CHECKLIST_NO_TIME))
	{
		// either we just lifted off, or the scenario started after liftoff:
		// MET tells us when it happened either way
		events.eventTime[LIFTOFF] = clock - events.met;
	}
	if (prevStatus != -1 && status != prevStatus)
	{
		if (status == STATE_STAGE2) fireEvent( SRB_SEPARATION );
		if (status == STATE_ORBITER)
		{
			if (prevStatus == STATE_STAGE1) fireEvent( SRB_SEPARATION );
			fireEvent( ET_SEPARATION );
		}
	}
	prevStatus = status;

	if (status == STATE_ORBITER)
	{
		const unsigned int mm = sts->GetGPCMajorMode();
		if (mm == 104)
		{
			fireEvent( OMS1_MODE );
			if (conn.OmsBurnCompleted()) fireEvent( OMS1_COMPLETE );
		}
		if (mm == 105)
		{
			fireEvent( OMS2_MODE );
			if (conn.OmsBurnCompleted()) fireEvent( OMS2_COMPLETE );
		}
		if (mm == 106) fireEvent( COAST_MODE );
		if (mm == 201 || mm == 202) fireEvent( ORBIT_OPS_MODE );
		if (mm == 301 || mm == 302) fireEvent( DEORBIT_MODE );
		if (mm == 303 || mm == 304) fireEvent( ENTRY_MODE );
		if (mm == 305) fireEvent( LANDING_MODE );
		if (conn.MpsDumpCompleted()) fireEvent(MPS_DUMP_COMPLETE);
		bool onGround = sts->GroundContact();
		if (!onGround) wasAirborne = true;
		else if (wasAirborne) fireEvent( TOUCHDOWN );
	}

	eventTiming.Finish();
	StepProfiler::Scope holdTiming( profile, "checklist_hold", "pre", simt );
	// --- held (spring-loaded) steps ---------------------------------------
	// checked every time step, as the switch is only there while it's held
	conn.UpdateHold();
	if ((active.program.group != -1) && !active.set.empty() && (active.sequence != active.set.end()))
	{
		const ChecklistItem &cur = *active.sequence;
		if (cur.hold && cur.item[0])
		{
			if (!conn.IsHoldLatched( cur ))
			{
				conn.ClearHoldLatch();// a different step than last time
				if (conn.IsAtTarget( cur.item, cur.position, cur.positionText )) conn.LatchHold( cur );
			}
		}
		else conn.ClearHoldLatch();
	}
	else conn.ClearHoldLatch();

	holdTiming.Finish();
	StepProfiler::Scope procedureTiming( profile, "checklist_procedures", "pre", simt );
	// --- run the checklist -----------------------------------------------
	timestep( clock, events );
	procedureTiming.Finish();

	StepProfiler::Scope markerTiming( profile, "checklist_marker", "pre", simt );
	// --- VC marker on the flashing item ----------------------------------
	conn.UpdateMarker();
}

void ChecklistController::activate(const ChecklistContainer& container)
{
	active = container;
	if (active.program.group != -1 && !active.started)
	{
		active.startTime = clock;
		active.itemTime = clock;
		active.started = true;
	}
	lastItemTime = active.itemTime != CHECKLIST_NO_TIME ? active.itemTime : active.startTime;
	conn.BeginDPSCommandCheck(active.program.group != -1 && !active.set.empty() ? active.sequence->item : "", true);
}

void ChecklistController::refreshActive()
{
	conn.ClearHoldLatch();
	waitForCompletion = active.program.group != -1 && !active.set.empty() && !active.sequence->checkIterate( &conn );
	autoexecuteSlowDelay = (active.program.group != -1 && !active.set.empty()) ? active.sequence->getAutoexecuteSlowDelay( &conn ) : 0.0;
}

void ChecklistController::rememberActive()
{
	if (active.program.group < 0 || active.set.empty()) return;
	active.itemTime = lastItemTime;
	for (auto it = history.begin(); it != history.end(); ++it)
	{
		if (it->program.group == active.program.group) { history.erase(it); break; }
	}
	history.push_back(active);
}

void ChecklistController::advanceQueue()
{
	while (!action.empty() && !action.front().started &&
		(action.front().program.obsolete(events) || completedOneShot(action.front().program.group) || hasOnlyCompletedCalls(action.front().program.group))) action.pop_front();
	if (action.empty()) activate(ChecklistContainer());
	else { activate(action.front()); action.pop_front(); }
	refreshActive();
}

bool ChecklistController::restorePrevious()
{
	if (history.empty()) return false;
	ChecklistContainer previous = history.back();
	history.pop_back();
	if (active.program.group != -1 && active.program.group != previous.program.group)
	{
		active.sequence->setFlashing(&conn, false);
		active.itemTime = lastItemTime;
		action.push_front(active);
	}
	activate(previous);
	if (!active.set.empty() && active.sequence->status != PENDING) active.sequence->status = PENDING;
	refreshActive();
	return true;
}

bool ChecklistController::closeActive()
{
	if (active.program.group == -1) return false;
	if (!active.set.empty()) active.sequence->setFlashing(&conn, false);
	// Closing an unfinished nested scheduled procedure defers its remaining
	// steps until the configured actual flight event.
	if (!active.independentStart && active.program.autoSelect && active.program.relativeEvent != NO_TIME_DEF)
		groups[active.program.group].called = false;
	rememberActive();
	advanceQueue();
	iterate();
	return true;
}

const char* ChecklistController::idleScheduleText() const
{
	if (groups.empty()) return "NO CHECKLIST DATA";
	bool scheduled = false;
	bool missed = false;
	for (const auto& group : groups)
	{
		if (!group.autoSelect || group.relativeEvent == NO_TIME_DEF) continue;
		if (group.obsolete(events) || completedOneShot(group.group) || hasOnlyCompletedCalls(group.group)) continue;
		scheduled = true;
		if (!group.called)
		{
			double elapsed;
			if (group.relativeEvent == MISSION_TIME && events.metValid) elapsed = events.met;
			else if (!events.since(group.relativeEvent, clock, elapsed)) return "AWAITING SCHEDULE EVENT";
			if (elapsed > group.time + group.deadline) missed = true;
			else return "AWAITING SCHEDULE";
		}
	}
	if (missed) return "MISSED SCHEDULE - NAV";
	return scheduled ? "SCHEDULE COMPLETE" : "NO TIMED PROCEDURES";
}

bool ChecklistController::startScheduled( int expectedGroup )
{
	if (active.program.group != -1) return false;
	double remaining, met;
	const auto* next = nextScheduled( remaining, met );
	return next && next->group == expectedGroup && spawnCheck( expectedGroup, false, false, true );
}

const ChecklistGroup* ChecklistController::nextScheduled( double& remaining, double& met ) const
{
	const ChecklistGroup* next = nullptr;
	remaining = CHECKLIST_NO_TIME;
	met = CHECKLIST_NO_TIME;
	for (const auto& queued : action)
	{
		if (!queued.started && (queued.program.obsolete(events) || completedOneShot(queued.program.group) || hasOnlyCompletedCalls(queued.program.group))) continue;
		remaining = 0.0;
		met = events.metValid ? events.met : CHECKLIST_NO_TIME;
		return &groups[queued.program.group];
	}
	for (const auto& group : groups)
	{
		if (!checklist::IsOutstandingSchedule( group.autoSelect, group.called, group.relativeEvent != NO_TIME_DEF )) continue;
		if (group.obsolete(events) || completedOneShot(group.group) || hasOnlyCompletedCalls(group.group)) continue;
		double elapsed;
		if (group.relativeEvent == MISSION_TIME && events.metValid) elapsed = events.met;
		else if (!events.since( group.relativeEvent, clock, elapsed ))
		{
			if (!next) next = &group;
			continue;
		}
		const double wait = group.time - elapsed;
		if (wait < -group.deadline && !(group.relativeEvent >= OMS1_MODE && group.deadline == 0.0)) continue;
		if (remaining == CHECKLIST_NO_TIME || wait < remaining)
		{
			next = &group;
			remaining = wait;
			met = events.metValid ? events.met + wait : CHECKLIST_NO_TIME;
		}
	}
	return next;
}

char *ChecklistController::activeName()
{
	if (active.program.group == -1)
		return 0;
	else
		return active.program.name;
}

bool ChecklistController::retrieveChecklistContainer( ChecklistContainer *input )
{
	if (input->program.group < 0 || input->program.group >= static_cast<int>(groups.size()))
		return false;
	const auto& group = groups[input->program.group];
	if (!checklist::CanSelectProcedure( group.manualSelect, group.autoSelect, group.relativeEvent != NO_TIME_DEF ))
		return false;
	if (active.program.group == input->program.group) { *input = active; return true; }
	for (const auto& queued : action)
		if (queued.program.group == input->program.group) { *input = queued; return true; }
	for (const auto& archived : history)
		if (archived.program.group == input->program.group) { *input = archived; return true; }
	*input = ChecklistContainer( groups[input->program.group], *this, clock, true );
	return true;
}

bool ChecklistController::setVariable( int index, const char *value )
{
	if (index < 0 || index >= CHECKLIST_NUM_VARIABLES || !value) return false;
	strncpy( variables[index], value, CHECKLIST_VARIABLE_LEN - 1 );
	variables[index][CHECKLIST_VARIABLE_LEN - 1] = 0;
	return true;
}

bool ChecklistController::getVariable( int index, char *value )
{
	if (index < 0 || index >= CHECKLIST_NUM_VARIABLES || !value) return false;
	strncpy( value, variables[index], CHECKLIST_VARIABLE_LEN );
	return true;
}

#pragma warning ( pop )
