// Read-only comparison used by checklist automatic completion.
#ifndef SSV_CHECKLIST_STATE_H
#define SSV_CHECKLIST_STATE_H

#include <charconv>
#include <cstring>

namespace checklist
{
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
