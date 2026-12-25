// Read-only comparison used by checklist automatic completion.
#ifndef SSV_CHECKLIST_STATE_H
#define SSV_CHECKLIST_STATE_H

#include <charconv>
#include <cstring>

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
