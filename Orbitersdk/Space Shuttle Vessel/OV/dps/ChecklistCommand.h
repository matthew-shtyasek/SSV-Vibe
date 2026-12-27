// Checklist observation of accepted DPS keyboard commands; never sends input.
#ifndef SSV_DPS_CHECKLIST_COMMAND_H
#define SSV_DPS_CHECKLIST_COMMAND_H
#include "dps_defs.h"
#include <charconv>
#include <cstdint>
#include <deque>
#include <string>
#include <string_view>
#include <vector>
#include <cctype>
#include <utility>

namespace dps::checklistcommand
{
    constexpr int AnyDisplay = -1;
    constexpr int BaseDisplay = 65535;

    struct Target
    {
        MAJORFUNCTION function = GNC;
        int majorMode = 0;
        int display = AnyDisplay;
        std::string keys;
    };

    inline bool ParseNumber(std::string_view text, int& value)
    {
        if (text.empty()) return false;
        const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
        return result.ec == std::errc{} && result.ptr == text.data() + text.size() && value >= 0;
    }

    inline char CharacterKey(char c)
    {
        constexpr char digits[] = {SSV_KEY_0, SSV_KEY_1, SSV_KEY_2, SSV_KEY_3, SSV_KEY_4,
            SSV_KEY_5, SSV_KEY_6, SSV_KEY_7, SSV_KEY_8, SSV_KEY_9};
        constexpr char hex[] = {SSV_KEY_A, SSV_KEY_B, SSV_KEY_C, SSV_KEY_D, SSV_KEY_E, SSV_KEY_F};
        if (c >= '0' && c <= '9') return digits[c - '0'];
        if (c >= 'A' && c <= 'F') return hex[c - 'A'];
        if (c == '+') return SSV_KEY_PLUS;
        if (c == '-') return SSV_KEY_MINUS;
        if (c == '.') return SSV_KEY_DOT;
        return 0;
    }

    // DPS:<function>:<mode>[:<display>]:<command>. ITEM and bare EXEC default
    // to the base display; OPS/SPEC/RESUME and immediate keys accept any page.
    inline bool Parse(std::string_view text, Target& result)
    {
        if (text.substr(0, 4) != "DPS:") return false;
        std::vector<std::string_view> fields;
        while (true)
        {
            const size_t colon = text.find(':');
            fields.push_back(text.substr(0, colon));
            if (colon == std::string_view::npos) break;
            text.remove_prefix(colon + 1);
        }
        if ((fields.size() != 4 && fields.size() != 5) || fields[0] != "DPS") return false;
        Target parsed;
        if (fields[1] == "GNC") parsed.function = GNC;
        else if (fields[1] == "SM") parsed.function = SM;
        else if (fields[1] == "PL") parsed.function = PL;
        else return false;
        if (!ParseNumber(fields[2], parsed.majorMode) || parsed.majorMode > 999) return false;
        if (fields.size() == 5)
        {
            if (fields[3] == "BASE") parsed.display = BaseDisplay;
            else if (!ParseNumber(fields[3], parsed.display) || parsed.display > 999) return false;
        }
        std::string command;
        for (const unsigned char c : fields.back())
            if (!std::isspace(c)) command += static_cast<char>(std::toupper(c));
        if (command == "EXEC")
        {
            parsed.keys += SSV_KEY_EXEC;
            if (fields.size() == 4) parsed.display = BaseDisplay;
        }
        else if (command == "RESUME") parsed.keys += SSV_KEY_RESUME;
        else if (command == "FAULTSUMM") parsed.keys += SSV_KEY_FAULTSUMM;
        else if (command == "SYSSUMM") parsed.keys += SSV_KEY_SYSSUMM;
        else if (command == "MSGRESET") parsed.keys += SSV_KEY_MSGRESET;
        else if (command == "ACK") parsed.keys += SSV_KEY_ACK;
        else if (command == "I/ORESETEXEC") { parsed.keys += SSV_KEY_IORESET; parsed.keys += SSV_KEY_EXEC; }
        else
        {
            const bool item = command.compare(0, 4, "ITEM") == 0;
            const bool ops = command.compare(0, 3, "OPS") == 0;
            const bool spec = command.compare(0, 4, "SPEC") == 0;
            if (!item && !ops && !spec) return false;
            const std::string terminator = item ? "EXEC" : "PRO";
            const size_t prefix = ops ? 3 : 4;
            if (command.size() <= prefix + terminator.size() ||
                command.compare(command.size() - terminator.size(), terminator.size(), terminator) != 0) return false;
            const std::string data = command.substr(prefix, command.size() - prefix - terminator.size());
            int number = 0;
            if (!item && (!ParseNumber(data, number) || (ops && data.size() != 3) || (spec && data.size() > 3))) return false;
            if (item && !(data[0] >= '0' && data[0] <= '9')) return false;
            parsed.keys += item ? SSV_KEY_ITEM : (ops ? SSV_KEY_OPS : SSV_KEY_SPEC);
            for (char c : data)
            {
                const char key = CharacterKey(c);
                if (!key) return false;
                parsed.keys += key;
            }
            parsed.keys += item ? SSV_KEY_EXEC : SSV_KEY_PRO;
            if (item && fields.size() == 4) parsed.display = BaseDisplay;
        }
        result = std::move(parsed);
        return true;
    }

    inline bool ContextMatches(const Target& target, MAJORFUNCTION function, int mode, int display)
    {
        return target.function == function && target.majorMode == mode &&
            (target.display == AnyDisplay || target.display == display);
    }

    // A partial scratchpad different from the requested sequence must be cleared
    // by the player. A completed entry is replaced by the next prefix key.
    inline char NextKey(const Target& target, std::string_view scratchpad, bool completeLine)
    {
        if (target.keys.empty()) return 0;
        if (target.keys.size() == 1 && target.keys[0] != SSV_KEY_EXEC) return target.keys[0];
        if (completeLine) scratchpad = {};
        if (scratchpad.size() >= target.keys.size() ||
            target.keys.compare(0, scratchpad.size(), scratchpad) != 0) return SSV_KEY_CLEAR;
        return target.keys[scratchpad.size()];
    }

	/** Panel-qualified component name of a DPS keyboard (1 = LH on C2, 2 = RH on C2, 3 = aft on R11L). */
	inline const char* KeyboardComponentName(unsigned short keyboard)
	{
		switch (keyboard)
		{
			case 1: return "C2:LH KEYBOARD";
			case 2: return "C2:RH KEYBOARD";
			case 3: return "R11L:KEYBOARD";
			default: return "";
		}
	}

	/** Decision for one (keyboard, IDP) candidate of a DPS command hint. An unpowered IDP or an unselected keyboard
        gives no hint, so the checklist never tells the crew to press keys of a CRT that is off or on another page. */
	inline bool DpsCommandKeyForCandidate(const Target& target, bool idpPowered, bool keyboardSelected, MAJORFUNCTION majFunc, int mode, int display, std::string_view scratchpad, bool completeLine, char& outKey)
	{
		outKey = 0;
		if (!idpPowered || !keyboardSelected || target.function != majFunc || target.majorMode != mode) return false;
		if (!ContextMatches(target, majFunc, mode, display))
		{
			if (target.display != BaseDisplay) return false;
			outKey = SSV_KEY_RESUME;
			return outKey != 0;
		}
		outKey = NextKey(target, scratchpad, completeLine);
		return outKey != 0;
	}

    struct Receipt
    {
        uint64_t serial;
        MAJORFUNCTION function;
        int majorMode;
        int display;
        std::string keys;
    };

    class Journal
    {
        uint64_t serial = 0;
        std::deque<Receipt> receipts;
    public:
        uint64_t Serial() const { return serial; }
        void Record(MAJORFUNCTION function, int mode, int display, std::string keys)
        {
            receipts.push_back({++serial, function, mode, display, std::move(keys)});
            if (receipts.size() > 32) receipts.pop_front();
        }
        bool AcceptedSince(const Target& target, uint64_t baseline) const
        {
            for (const auto& entry : receipts)
                if (entry.serial > baseline && ContextMatches(target, entry.function, entry.majorMode, entry.display) &&
                    entry.keys == target.keys) return true;
            return false;
        }
    };
}
#endif
