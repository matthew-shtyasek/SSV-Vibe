/****************************************************************************
  This file is part of Space Shuttle Vessel

  Checklist controller helper classes

  Ported from Project Apollo - NASSP (checklistControllerHelpers.cpp)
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
#include "BasicExcelVC6.hpp"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <limits>

#pragma warning ( push )
#pragma warning ( disable:4018 )
#pragma warning ( disable:4996 )

using YExcel::BasicExcelCell;
using YExcel::BasicExcelWorksheet;


// -------------------------------------------------------------
// Event names, as written in the spreadsheet and the scenario.
// Order must match enum RelativeEvent (index = enum value).
// -------------------------------------------------------------
static const char *ChecklistEventNames[NUM_CHECKLIST_EVENTS] = {
	"NO_TIME_DEF",
	"LIFTOFF",
	"SRB_SEPARATION",
	"ET_SEPARATION",
	"TOUCHDOWN",
	"SCENARIO_START",
	"OMS1_MODE",
	"OMS2_MODE",
	"OMS2_COMPLETE",
	"OMS1_COMPLETE",
	"COAST_MODE",
	"ORBIT_OPS_MODE",
	"DEORBIT_MODE",
	"ENTRY_MODE",
	"LANDING_MODE",
	"MPS_DUMP_COMPLETE"
};

const char *eventName( RelativeEvent ev )
{
	switch (ev)
	{
		case HIDDEN_DELAY: return "HIDDEN_DELAY";
		case LAST_ITEM_RELATIVE: return "LAST_ITEM_RELATIVE";
		case CHECKLIST_RELATIVE: return "CHECKLIST_RELATIVE";
		case MISSION_TIME: return "MISSION_TIME";
		default:
			if ((ev >= 0) && (ev < NUM_CHECKLIST_EVENTS)) return ChecklistEventNames[ev];
			return "UNKNOWN";
	}
}

static bool matches( const char *input, const char *name )
{
	size_t n = strlen( name );
	if (_strnicmp( input, name, n )) return false;
	// whole word only, so "ET_SEP" doesn't match "ET_SEPARATION_..." by accident
	char c = input[n];
	return (c == 0) || (c == ' ') || (c == '\t') || (c == '\r') || (c == '\n');
}

RelativeEvent checkEvent( const char* input, bool Group )
{
	if (!input) return NO_TIME_DEF;
	while ((*input == ' ') || (*input == '\t')) input++;

	if (!Group && matches( input, "HIDDEN_DELAY" )) return HIDDEN_DELAY;
	if (!Group && matches( input, "LAST_ITEM_RELATIVE" )) return LAST_ITEM_RELATIVE;
	if (!Group && matches( input, "CHECKLIST_RELATIVE" )) return CHECKLIST_RELATIVE;
	if (matches( input, "MISSION_TIME" )) return MISSION_TIME;

	for (int i = 1; i < NUM_CHECKLIST_EVENTS; i++)
		if (matches( input, ChecklistEventNames[i] )) return static_cast<RelativeEvent>(i);

	// short forms
	if (matches( input, "SRB_SEP" )) return SRB_SEPARATION;
	if (matches( input, "ET_SEP" )) return ET_SEPARATION;

	oapiWriteLogV( "(SSV_OV) [WARNING] Checklist: unknown event \"%s\", treated as NO_TIME_DEF", input );
	return NO_TIME_DEF;
}


// -------------------------------------------------------------
// Unicode cells
// -------------------------------------------------------------
bool checklistCellHasText( BasicExcelCell *cell )
{
	if (!cell) return false;
	if (cell->GetString()) return true;
	const wchar_t *w = cell->GetWString();
	return w && w[0];
}

void checklistNormalizeCell( BasicExcelCell &cell )
{
	if (cell.Type() != BasicExcelCell::WSTRING) return;
	const wchar_t *w = cell.GetWString();
	if (!w) return;

	std::string s;
	for (; *w; w++)
	{
		unsigned int c = static_cast<unsigned int>(*w);
		switch (c)
		{
			case 0x2010: case 0x2011: case 0x2012: case 0x2013: case 0x2014: case 0x2015: case 0x2212:
				s += '-'; break;// dashes, minus
			case 0x2018: case 0x2019: case 0x201A: case 0x2032:
				s += '\''; break;
			case 0x201C: case 0x201D: case 0x201E: case 0x2033:
				s += '"'; break;
			case 0x2026:
				s += "..."; break;
			case 0x2022: case 0x2023: case 0x25CF:
				s += '*'; break;
			case 0x00A0: case 0x2002: case 0x2003: case 0x2009: case 0x202F:
				s += ' '; break;
			default:
				if (c < 0x100) s += static_cast<char>(c);// ASCII and Latin-1 (e.g. degree sign)
				else s += '?';
				break;
		}
	}
	cell.SetString( s.c_str() );
}


// -------------------------------------------------------------
// ChecklistEvents (replaces NASSP SaturnEvents)
// -------------------------------------------------------------
ChecklistEvents::ChecklistEvents()
{
	for (int i = 0; i < NUM_CHECKLIST_EVENTS; i++) eventTime[i] = CHECKLIST_NO_TIME;
	met = 0.0;
	launched = false;
	metValid = false;
}

bool ChecklistEvents::since( RelativeEvent ev, double clock, double &t ) const
{
	if ((ev <= NO_TIME_DEF) || (ev >= NUM_CHECKLIST_EVENTS)) return false;
	if (eventTime[ev] == CHECKLIST_NO_TIME) return false;
	t = clock - eventTime[ev];
	return true;
}

void ChecklistEvents::save( FILEHANDLE scn )
{
	char buf[64];
	oapiWriteScenario_string( scn, ChecklistEventStartString, "" );
	for (int i = 1; i < NUM_CHECKLIST_EVENTS; i++)
	{
		if (eventTime[i] == CHECKLIST_NO_TIME) continue;
		sprintf_s( buf, sizeof(buf), "%.3f", eventTime[i] );
		oapiWriteScenario_string( scn, (char*)ChecklistEventNames[i], buf );
	}
	oapiWriteScenario_string( scn, ChecklistEventEndString, "" );
}

void ChecklistEvents::load( FILEHANDLE scn )
{
	char *line;
	while (oapiReadScenario_nextline( scn, line ))
	{
		if (!_strnicmp( line, ChecklistEventEndString, strlen( ChecklistEventEndString ) )) break;

		for (int i = 1; i < NUM_CHECKLIST_EVENTS; i++)
		{
			size_t n = strlen( ChecklistEventNames[i] );
			if (!_strnicmp( line, ChecklistEventNames[i], n ) && ((line[n] == ' ') || (line[n] == '\t')))
			{
				sscanf( line + n, "%lf", &eventTime[i] );
				break;
			}
		}
	}
}


// -------------------------------------------------------------
// ChecklistItem
// -------------------------------------------------------------
ChecklistItem::ChecklistItem()
{
	group = -1;
	index = -1;
	time = 0;
	relativeEvent = NO_TIME_DEF;
	failGroup = -1;
	callGroup = -1;
	text[0] = 0;
	panel[0] = 0;
	heading1[0] = 0;
	heading2[0] = 0;
	info[0] = 0;
	varlist[0] = 0;
	automatic = false;
	item[0] = 0;
	position = 0;
	positionText[0] = 0;
	guard = false;
	hold = false;
	lineFeed = false;
	status = PENDING;
	kind = checklist::StepKind::Check;
}

bool ChecklistItem::operator==( ChecklistItem input )
{
	return (input.group == this->group) && (input.index == this->index);
}

static void copyCell( char *dst, const char *src, size_t len )
{
	strncpy( dst, src, len - 1 );
	dst[len - 1] = 0;
}

void ChecklistItem::init( std::vector<BasicExcelCell> &cells, const std::vector<ChecklistGroup> &groups )
{
	// Column layout is the same as NASSP:
	// 0 text, 1 time, 2 relative event, 3 panel, 4 heading1, 5 heading2,
	// 6 line feed, 7 info, 8 item, 9 position, 10 automatic,
	// 11 call group, 12 fail group, 13 variable list
	if (cells[0].GetString())
		copyCell( text, cells[0].GetString(), sizeof(text) );
	else
		return;

	time = cells[1].GetDouble();

	if (cells[2].GetString())
		relativeEvent = checkEvent( cells[2].GetString() );
	else
		relativeEvent = NO_TIME_DEF;

	if (cells[3].GetString())
		copyCell( panel, cells[3].GetString(), sizeof(panel) );
	else if (cells[3].GetInteger() != 0)
		sprintf_s( panel, sizeof(panel), "%d", cells[3].GetInteger() );

	if (cells[4].GetString())
		copyCell( heading1, cells[4].GetString(), sizeof(heading1) );
	if (cells[5].GetString())
		copyCell( heading2, cells[5].GetString(), sizeof(heading2) );
	if (cells[6].GetString())
		lineFeed = true;
	if (cells[7].GetString())
		copyCell( info, cells[7].GetString(), sizeof(info) );
	if (cells[8].GetString())
		copyCell( item, cells[8].GetString(), sizeof(item) );

	// Position: NASSP integer ("1", "1G" guarded, "1H" held), or (SSV) a
	// position label such as "ON" / "CLOSED" / "START/RUN".
	const char *c9 = cells[9].GetString();
	if (c9)
	{
		char *end = nullptr;
		long v = strtol( c9, &end, 10 );
		if (end != c9)
		{
			position = static_cast<int>(v);
			while (*end == ' ') end++;
			if ((*end == 'G') || (*end == 'g')) guard = true;
			if ((*end == 'H') || (*end == 'h')) hold = true;
		}
		else
		{
			copyCell( positionText, c9, sizeof(positionText) );
			// optional trailing " H" for held positions, e.g. "START H"
			size_t l = strlen( positionText );
			if ((l > 2) && (positionText[l - 2] == ' ') && ((positionText[l - 1] == 'H') || (positionText[l - 1] == 'h')))
			{
				hold = true;
				positionText[l - 2] = 0;
			}
		}
	}
	else
		position = cells[9].GetInteger();

	automatic = (cells[10].GetInteger() != 0);

	callGroup = -1;
	if (cells[11].GetString())
	{
		for (size_t i = 0; i < groups.size(); i++)
			if (!_stricmp( cells[11].GetString(), groups[i].name ))
				callGroup = groups[i].group;
	}

	failGroup = -1;
	if (cells[12].GetString())
	{
		for (size_t i = 0; i < groups.size(); i++)
			if (!_stricmp( cells[12].GetString(), groups[i].name ))
				failGroup = groups[i].group;
	}

	if (cells[13].GetString())
		copyCell( varlist, cells[13].GetString(), sizeof(varlist) );
	else
		varlist[0] = 0;
	const char* semantic = cells.size() > 14 ? cells[14].GetString() : nullptr;
	kind = checklist::ClassifyStep(text, item, callGroup, semantic);
	required = semantic && (!_stricmp(semantic, "GATE") || !_stricmp(semantic, "ACTION_GATE"));
}

void ChecklistItem::setFlashing( ChecklistConnector *conn, bool flashing )
{
	if (!_strnicmp(item, "CFG:", 4)) return;
	conn->SetFlashing( item, flashing );
}

bool ChecklistItem::iterate( ChecklistConnector *conn, bool autoexec )
{
	if (!autoexec)
	{
		return checkIterate( conn );
	}
	else
	{
		// no switch to throw
		if ((item[0] == 0) || ((position == -1) && (positionText[0] == 0))) return true;

		// held (spring-loaded) positions: push, hold briefly, let go
		if (hold) return conn->PulseState( item, position, positionText );

		if (positionText[0])
		{
			return conn->SetStateText( item, positionText );
		}
		return conn->SetState( item, position, guard, hold );
	}
}

bool ChecklistItem::checkIterate( ChecklistConnector *conn )
{
	// AUTO acknowledges crew actions only. Instrument readings and timing
	// decisions always require the crew's confirmation.
	if (kind != checklist::StepKind::Action) return false;
	// NASSP: position -1 completes immediately when auto complete is on.
	// Items with no item name at all are "read and do" steps that need PRO
	// on the MFD.
	if (item[0] == 0 || ((position == -1) && (positionText[0] == 0))) return false;
	// held positions: the switch springs back when let go, so it counts
	// if it was seen at the target at any time while this was the step
	if (hold && conn->IsHoldLatched( *this )) return true;
	return conn->IsAtTarget( item, position, positionText );
}

double ChecklistItem::getAutoexecuteSlowDelay( ChecklistConnector *conn )
{
	if ((position == -1) && (positionText[0] == 0)) return 2;
	if (item[0] && conn->IsAtTarget( item, position, positionText )) return 1;
	return 2;
}

void ChecklistItem::load( FILEHANDLE scn )
{
	char *line;
	int i;
	while (oapiReadScenario_nextline( scn, line ))
	{
		if (!_strnicmp( line, ChecklistItemEndString, strlen( ChecklistItemEndString ) )) break;

		if (!_strnicmp( line, "STATUS", 6 ))
		{
			if (checklist::ParseScenarioIndex( line, "STATUS", FAILED, COMPLETE, i ))
				status = static_cast<Status>(i);
		}
	}
}

void ChecklistItem::save( FILEHANDLE scn )
{
	oapiWriteScenario_string( scn, ChecklistItemStartString, "" );
	oapiWriteScenario_int( scn, "INDEX", index );
	if (status)
		oapiWriteScenario_int( scn, "STATUS", status );
	oapiWriteScenario_string( scn, ChecklistItemEndString, "" );
}

bool ChecklistItem::checkExec( double lastMissionTime, double checklistStart, double lastItemTime, ChecklistEvents &eventController, bool autoexecuteAllItemsAutomatic )
{
	if (!automatic && !autoexecuteAllItemsAutomatic)
		return false;

	double t = 0;
	switch (relativeEvent)
	{
		case NO_TIME_DEF:
			break;
		case LAST_ITEM_RELATIVE:
		case HIDDEN_DELAY:
			t = lastMissionTime - lastItemTime;
			if (time > t)
				return false;
			break;
		case CHECKLIST_RELATIVE:
			t = lastMissionTime - checklistStart;
			if (time > t)
				return false;
			break;
		case MISSION_TIME:
			if (!eventController.metValid)
				return false;
			if (time > eventController.met)
				return false;
			break;
		default:
			if (!eventController.since( relativeEvent, lastMissionTime, t ))
				return false;
			if (time > t)
				return false;
			break;
	}
	return true;
}


// -------------------------------------------------------------
// ChecklistGroup
// -------------------------------------------------------------
void ChecklistGroup::init( std::vector<BasicExcelCell> &cells )
{
	// Column layout is the same as NASSP:
	// 0 name, 1 time, 2 deadline, 3 relative event, 4 heading,
	// 5 auto select, 6 manual select, 7 essential, 8 sound file, 9 auto slow
	if (cells[0].GetString())
		copyCell( name, cells[0].GetString(), sizeof(name) );
	time = cells[1].GetDouble();
	deadline = cells[2].GetDouble();
	if (cells[3].GetString())
		relativeEvent = checkEvent( cells[3].GetString(), true );
	if (cells[4].GetString())
		copyCell( heading, cells[4].GetString(), sizeof(heading) );
	autoSelect = (cells[5].GetInteger() != 0);
	manualSelect = (cells[6].GetInteger() != 0);
	essential = (cells[7].GetInteger() != 0);
	if (cells[8].GetString())
		copyCell( soundFile, cells[8].GetString(), sizeof(soundFile) );
	autoSlow = (cells[9].GetInteger() != 0);
	oneShot = cells.size() > 10 && cells[10].GetString() && !_stricmp(cells[10].GetString(), "ONCE");
}

void ChecklistGroup::load( FILEHANDLE scn )
{
	char *line;
	while (oapiReadScenario_nextline( scn, line ))
	{
		if (!_strnicmp( line, ChecklistGroupEndString, strlen( ChecklistGroupEndString ) )) break;

		if (!_strnicmp( line, "CALLED", 6 ))
		{
			int i;
			if (checklist::ParseScenarioIndex( line, "CALLED", 0, 1, i )) called = (i != 0);
		}
	}
}

void ChecklistGroup::save( FILEHANDLE scn )
{
	oapiWriteScenario_string( scn, ChecklistGroupStartString, "" );
	oapiWriteScenario_int( scn, "INDEX", group );
	oapiWriteScenario_int( scn, "CALLED", called );
	oapiWriteScenario_string( scn, ChecklistGroupEndString, "" );
}

bool ChecklistGroup::checkExec( double lastMissionTime, ChecklistEvents &eventController, double previousClock, double previousMet )
{
	if (obsolete(eventController)) return false;
	double t = 0.0;
	switch (relativeEvent)
	{
		case NO_TIME_DEF:
			// NASSP: groups without a time definition are never automatic
			return false;
		case MISSION_TIME:
			if (!eventController.metValid) return false;
			t = eventController.met;
			break;
		default:
			if (!eventController.since( relativeEvent, lastMissionTime, t )) return false;
			break;
	}
	double previous = std::numeric_limits<double>::quiet_NaN();
	if (relativeEvent == MISSION_TIME && previousMet != CHECKLIST_NO_TIME) previous = previousMet;
	else if (relativeEvent > NO_TIME_DEF && previousClock != CHECKLIST_NO_TIME)
		eventController.since( relativeEvent, previousClock, previous );
	return checklist::ScheduledWindowReached( t, previous, time, deadline, relativeEvent >= OMS1_MODE && deadline == 0.0 );
}

bool ChecklistGroup::obsolete(const ChecklistEvents& events) const
{
	const auto happened = [&](RelativeEvent event) { return events.eventTime[event] != CHECKLIST_NO_TIME; };
	const bool landing = happened(LANDING_MODE) || happened(TOUCHDOWN);
	const bool entry = landing || happened(ENTRY_MODE);
	const bool deorbit = entry || happened(DEORBIT_MODE);
	const bool orbit = deorbit || happened(ORBIT_OPS_MODE);
	const bool coast = orbit || happened(COAST_MODE) || happened(OMS2_COMPLETE);
	const bool insertion = coast || happened(OMS1_MODE) || happened(OMS2_MODE);
	switch (relativeEvent)
	{
		case MISSION_TIME:
			if (time < 0) return events.launched || insertion;
			// Expire ascent MET windows at coast without rejecting later
			// mission-specific MET appointments during orbital operations.
			if (happened(LIFTOFF))
			{
				for (auto phase : { OMS2_COMPLETE, COAST_MODE, ORBIT_OPS_MODE, DEORBIT_MODE, ENTRY_MODE, LANDING_MODE })
					if (happened(phase)) return time + deadline < events.eventTime[phase] - events.eventTime[LIFTOFF];
			}
			return false;
		case LIFTOFF: return insertion || happened(ET_SEPARATION);
		case SRB_SEPARATION: return insertion || happened(ET_SEPARATION);
		case ET_SEPARATION: return coast;
		case OMS1_MODE:
			return coast || (happened(OMS2_MODE) && (!_stricmp(name,"OMS-1 Burn") || !_stricmp(name,"Insertion Burn Setup")));
		case OMS1_COMPLETE: case OMS2_MODE: return coast;
		case OMS2_COMPLETE: case COAST_MODE: case ORBIT_OPS_MODE: return deorbit;
		case DEORBIT_MODE: return entry;
		case ENTRY_MODE: return landing;
		case LANDING_MODE: return happened(TOUCHDOWN);
		default: return false;
	}
}


// -------------------------------------------------------------
// ChecklistContainer
// -------------------------------------------------------------
ChecklistContainer::ChecklistContainer()
{
	sequence = set.begin();
	startTime = 0;
}

ChecklistContainer::ChecklistContainer( const ChecklistGroup &inprogram, ChecklistController &controller, double start, bool dontspawn )
{
	program = inprogram;
	startTime = start;
	itemTime = start;
	if (inprogram.group >= 0 && static_cast<size_t>(inprogram.group) < controller.preparedItems.size())
		set = controller.preparedItems[inprogram.group];
	sequence = set.begin();
	// TODO: play program.soundFile (NASSP SoundLib); SSV sound would go here
	if (!dontspawn)
		controller.groups[program.group].called = true;
}

ChecklistContainer::ChecklistContainer( const ChecklistContainer &input )
{
	program = input.program;
	set = input.set;
	sequence = set.begin();
	if (input.set.size())
		sequence += input.sequence->index;
	startTime = input.startTime;
	itemTime = input.itemTime;
	started = input.started;
	independentStart = input.independentStart;
}

void ChecklistContainer::operator=( const ChecklistContainer &input )
{
	program = input.program;
	set = input.set;
	sequence = set.begin();
	if (input.set.size())
		sequence += input.sequence->index;
	startTime = input.startTime;
	itemTime = input.itemTime;
	started = input.started;
	independentStart = input.independentStart;
}

void ChecklistContainer::initSet( const ChecklistGroup &program, std::vector<ChecklistItem> &set, ChecklistController &controller )
{
	if (!controller.file) return;

	BasicExcelWorksheet* sheet = controller.file->GetWorksheet( program.name );
	if (!sheet)
	{
		oapiWriteLogV( "(SSV_OV) [ERROR] Checklist: no worksheet named \"%s\" for group \"%s\"", program.name, program.name );
		return;
	}

	std::vector<BasicExcelCell> vec_temp;
	int rows = sheet->GetTotalRows();
	ChecklistItem temp;
	for (int i = 1; i < rows; i++)// row 0 is the header row
	{
		// Ignore empty texts
		if (checklistCellHasText( sheet->Cell( i, 0 ) ))
		{
			for (int ii = 0; ii < 15; ii++)
			{
				vec_temp.push_back( *(sheet->Cell( i, ii )) );
				checklistNormalizeCell( vec_temp.back() );
			}
			temp.init( vec_temp, controller.groups );
			temp.group = program.group;
			temp.index = static_cast<int>(set.size());
			set.push_back( temp );
			vec_temp = std::vector<BasicExcelCell>();
			temp = ChecklistItem();
		}
	}
}

void ChecklistContainer::save( FILEHANDLE scn, bool archived )
{
	char buf[64];
	oapiWriteScenario_string( scn, archived ? ChecklistHistoryStartString : ChecklistContainerStartString, "" );
	oapiWriteScenario_int( scn, "INDEX", program.group );
	for (size_t i = 0; i < set.size(); i++)
	{
		set[i].save( scn );
	}
	if (set.size()) oapiWriteScenario_int( scn, "SEQUENCE", sequence->index );
	oapiWriteScenario_int( scn, "INDEPENDENT", independentStart ? 1 : 0 );
	oapiWriteScenario_int( scn, "STARTED", started ? 1 : 0 );
	sprintf_s( buf, sizeof(buf), "%.3f", startTime );
	oapiWriteScenario_string( scn, "TIME", buf );
	sprintf_s( buf, sizeof(buf), "%.3f", itemTime );
	oapiWriteScenario_string( scn, "ITEMTIME", buf );
	oapiWriteScenario_string( scn, ChecklistContainerEndString, "" );
}

void ChecklistContainer::load( FILEHANDLE scn, ChecklistController &controller )
{
	char *line;
	int integer = -1;
	if (!oapiReadScenario_nextline( scn, line )) return;
	if (checklist::IsScenarioMarker( line, ChecklistContainerEndString )) return;
	if (checklist::ParseScenarioIndex( line, "INDEX", 0, static_cast<int>(controller.groups.size()) - 1, integer ))
	{
		*this = ChecklistContainer( controller.groups[integer], controller, 0 );
		itemTime = CHECKLIST_NO_TIME; // legacy containers omit ITEMTIME
		started = true; // legacy saves used the offer time for relative delays
	}
	else
	{
		// Consume the rejected container so its contents cannot be interpreted as controller records.
		while (oapiReadScenario_nextline( scn, line ))
			if (checklist::IsScenarioMarker( line, ChecklistContainerEndString )) break;
		return;
	}

	while (oapiReadScenario_nextline( scn, line ))
	{
		if (checklist::IsScenarioMarker( line, ChecklistContainerEndString )) break;
		if (checklist::ParseScenarioIndex( line, "SEQUENCE", 0, static_cast<int>(set.size()) - 1, integer ))
		{
			sequence = set.begin() + integer;
		}
		else if (checklist::ParseScenarioIndex( line, "STARTED", 0, 1, integer ))
		{
			started = integer != 0;
		}
		else if (checklist::ParseScenarioIndex( line, "INDEPENDENT", 0, 1, integer ))
		{
			independentStart = integer != 0;
		}
		else if (!_strnicmp( line, "ITEMTIME", 8 ))
		{
			sscanf( line + 8, "%lf", &itemTime );
		}
		else if (!_strnicmp( line, "TIME", 4 ))
		{
			sscanf( line + 4, "%lf", &startTime );
		}
		else if (checklist::IsScenarioMarker( line, ChecklistItemStartString ))
		{
			if (!oapiReadScenario_nextline( scn, line )) break;
			if (checklist::IsScenarioMarker( line, ChecklistItemEndString )) continue;
			if (checklist::ParseScenarioIndex( line, "INDEX", 0, static_cast<int>(set.size()) - 1, integer ))
				set[integer].load( scn );
			else
				while (oapiReadScenario_nextline( scn, line ))
					if (checklist::IsScenarioMarker( line, ChecklistItemEndString )) break;
		}
	}
}

#pragma warning ( pop )
