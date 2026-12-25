// Read-only comparison used by checklist automatic completion.
#ifndef SSV_CHECKLIST_STATE_H
#define SSV_CHECKLIST_STATE_H

#include <charconv>
#include <cstring>
#include <cmath>
#include "../EPSModel.h"
#include "../APUModel.h"

namespace checklist
{
	inline bool IsScenarioMarker( const char* line, const char* marker )
	{
		const size_t length = strlen( marker );
		if (_strnicmp( line, marker, length ) != 0) return false;
		const char* tail = line + length;
		while (*tail == ' ' || *tail == '\t') ++tail;
		return *tail == 0;
	}

	// Scenario indices must be complete, in-range integers. Reject overflow and junk.
	inline bool ParseScenarioIndex( const char* line, const char* key, int minimum, int maximum, int& value )
	{
		const size_t length = strlen( key );
		if (_strnicmp( line, key, length ) != 0 || (line[length] != ' ' && line[length] != '\t')) return false;
		const char* start = line + length;
		while (*start == ' ' || *start == '\t') ++start;
		int parsed = 0;
		const char* end = start + strlen( start );
		const auto result = std::from_chars( start, end, parsed );
		if (result.ec != std::errc{} || parsed < minimum || parsed > maximum) return false;
		const char* tail = result.ptr;
		while (*tail == ' ' || *tail == '\t') ++tail;
		if (*tail) return false;
		value = parsed;
		return true;
	}

	inline bool DcAboveLowLimit( const epsmodel::Eps& model )
	{
		for (int n = epsmodel::N_MNA; n <= epsmodel::N_ESS3AB; ++n)
			if (!std::isfinite( model.volt[n] )) return false;
		return !model.SmAlertVoltage();
	}

	inline bool AllAcPhasesLive( const epsmodel::Eps& model )
	{
		return model.LivePhases( 0 ) == 3 && model.LivePhases( 1 ) == 3 && model.LivePhases( 2 ) == 3;
	}

	inline bool AllFuelCellsRunning( const epsmodel::Eps& model )
	{
		for (const auto& cell : model.fc)
			if (!cell.on || cell.fault || !cell.coolantFlow) return false;
		return true;
	}

	inline bool ApuSpeedInRange( double speed, bool failed )
	{
		return std::isfinite( speed ) && speed >= apumodel::UNDERSPEED_PCT && speed <= apumodel::OVERSPEED_PCT && !failed;
	}

	inline bool CanSelectProcedure( bool manual, bool automatic, bool hasSchedule )
	{
		return manual || (automatic && hasSchedule);
	}

	inline bool IsOutstandingSchedule( bool automatic, bool called, bool hasSchedule )
	{
		return automatic && !called && hasSchedule;
	}

	// A mission call to a schedule already completed or dismissed must not
	// create a second instance. Resume a queued instance or honor an explicit
	// NAV selection, and leave failure procedures and auxiliary calls alone.
	inline bool SkipRepeatedSchedule( bool scheduled, bool called, bool explicitSelection, bool failure, bool queued )
	{
		return scheduled && called && !explicitSelection && !failure && !queued;
	}

	inline bool ShouldRewindCaller( bool independentStart, int callGroup, int failGroup, int closedGroup )
	{
		return !independentStart && closedGroup >= 0 && (callGroup == closedGroup || failGroup == closedGroup);
	}

	// An automatic offer waits behind the active procedure. Explicit NAV selection
	// may suspend it, even when it is marked essential. Internal call groups keep
	// the original essential-procedure priority.
	enum class ProcedurePlacement { Active, QueueBack, QueueFront, SuspendActive };
	inline ProcedurePlacement PlaceProcedure( bool hasActive, bool automatic, bool explicitSelection, bool activeEssential )
	{
		if (!hasActive) return ProcedurePlacement::Active;
		if (automatic) return ProcedurePlacement::QueueBack;
		if (!explicitSelection && activeEssential) return ProcedurePlacement::QueueFront;
		return ProcedurePlacement::SuspendActive;
	}

	inline bool ScheduledWindowReached( double elapsed, double previousElapsed, double start, double deadline, bool persistent )
	{
		return elapsed >= start && (persistent || elapsed - start <= deadline ||
			(std::isfinite( previousElapsed ) && previousElapsed < start));
	}

	inline bool PositionMatches( int actual, const char* label, int target, const char* targetLabel )
	{
		if (targetLabel && targetLabel[0])
		{
			if (label && label[0] && _stricmp( label, targetLabel ) == 0) return true;
			if (targetLabel[0] != '[' || actual < 0) return false;
			int position = -1;
			const char* end = targetLabel + strlen( targetLabel );
			const auto result = std::from_chars( targetLabel + 1, end, position );
			return result.ec == std::errc{} && result.ptr == end - 1 && *result.ptr == ']' && position >= 0 && actual == position;
		}
		return actual >= 0 && target >= 0 && actual == target;
	}
}

#endif
