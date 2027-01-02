/****************************************************************************
  This file is part of Space Shuttle Vessel

  Files of the flight data log (data of the DAP and of the vehicle for the study of the attitude hold)


  Space Shuttle Vessel is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License,
  or (at your option) any later version.

  Space Shuttle Vessel is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with Space Shuttle Vessel; if not, write to the Free Software
  Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301  USA,
  or see http://www.gnu.org/licenses/gpl.html

  See http://spacenews.com/ for more details.

  **************************************************************************/
#ifndef _FLIGHTLOG_H_
#define _FLIGHTLOG_H_


#include <cstdint>
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include <ctime>
#include <direct.h>
#include <share.h>
#include <sys/stat.h>
#include <random>
#include <string>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <chrono>


namespace flightlog
{
	/** Folder (in the Orbiter directory) of the files of the log. */
	inline constexpr const char* FOLDER = "SSV_FlightLogs";

	/**
	 * Identifier of a playthrough (a run of a mission): made when a mission is started from the menu (a scenario without it), saved in every scenario that the
	 * player saves, so a quicksave continues the same logs. 48 bits, written as 12 hexadecimal digits. 0 is "none".
	 */
	inline constexpr uint64_t RUN_ID_MASK = 0xFFFFFFFFFFFFULL;
	inline constexpr size_t RUN_ID_DIGITS = 12;

	/** A new identifier from a source of entropy (never 0). */
	inline uint64_t MakeRunId( uint64_t entropy )
	{
		uint64_t z = entropy + 0x9E3779B97F4A7C15ULL;// SplitMix64: all the bits of the entropy count
		z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
		z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
		z ^= (z >> 31);
		z &= RUN_ID_MASK;
		return (z != 0) ? z : 1;
	}

	/** A new identifier from the random device and the clock. */
	inline uint64_t NewRunId( void )
	{
		std::random_device rd;
		const uint64_t r = (static_cast<uint64_t>(rd()) << 32) ^ static_cast<uint64_t>(rd());
		return MakeRunId( r ^ static_cast<uint64_t>(std::chrono::system_clock::now().time_since_epoch().count()) );
	}

	/** The identifier as 12 hexadecimal digits (upper case). */
	inline void FormatRunId( char* buf, size_t size, uint64_t id )
	{
		sprintf_s( buf, size, "%012llX", static_cast<unsigned long long>(id & RUN_ID_MASK) );
	}

	/** Reads an identifier written by FormatRunId (blanks around are allowed); @return false if the text is not 1-12 hexadecimal digits or is 0. */
	inline bool ParseRunId( const char* text, uint64_t& id )
	{
		while ((text != NULL) && ((*text == ' ') || (*text == '\t'))) text++;
		if (text == NULL) return false;
		uint64_t v = 0;
		size_t n = 0;
		for (; n <= RUN_ID_DIGITS; n++)
		{
			const char c = text[n];
			int d;
			if ((c >= '0') && (c <= '9')) d = c - '0';
			else if ((c >= 'A') && (c <= 'F')) d = c - 'A' + 10;
			else if ((c >= 'a') && (c <= 'f')) d = c - 'a' + 10;
			else break;
			v = (v << 4) | static_cast<uint64_t>(d);
		}
		if ((n == 0) || (n > RUN_ID_DIGITS)) return false;
		const char end = text[n];
		if ((end != '\0') && (end != ' ') && (end != '\t') && (end != '\r') && (end != '\n')) return false;
		if (v == 0) return false;
		id = v;
		return true;
	}

	/** The seed of the tolerances of a vehicle of a new run: the same run gives the same tolerances (it is saved with the scenario), another run gives other ones. */
	inline uint64_t SeedFromRunId( uint64_t id )
	{
		return MakeRunId( id ^ 0x5353562D544F4C21ULL );// never 0 (0 means "from the name" for the vehicle)
	}

	/**
	 * Folder of the logs of a run: FOLDER\<run id>, and the file in it: <tag>.log (the characters of the tag that a file name can not have are replaced by '_').
	 * A file of a run is written to at its end each time that the run is loaded, so it holds the whole run, with a line BEGIN at the beginning of each part and END at its end.
	 * @return the length of the name
	 */
	inline int RunFolder( char* buf, size_t size, uint64_t id )
	{
		char digits[RUN_ID_DIGITS + 4];
		FormatRunId( digits, sizeof( digits ), id );
		return sprintf_s( buf, size, "%s\\%s", FOLDER, digits );
	}

	inline int RunFileName( char* buf, size_t size, uint64_t id, const char* tag )
	{
		char clean[48];
		size_t n = 0;
		for (; (tag != NULL) && (tag[n] != '\0') && (n < (sizeof( clean ) - 1)); n++)
		{
			const char c = tag[n];
			const bool ok = ((c >= '0') && (c <= '9')) || ((c >= 'A') && (c <= 'Z')) || ((c >= 'a') && (c <= 'z')) || (c == '-') || (c == '_');
			clean[n] = ok ? c : '_';
		}
		clean[n] = '\0';
		char folder[96];
		RunFolder( folder, sizeof( folder ), id );
		return sprintf_s( buf, size, "%s\\%s.log", folder, clean );
	}

	/** The stage of the flight that a major mode belongs to (for the line ENTRY: where the record of a run that does not begin at the start began). */
	inline const char* StageName( unsigned int majorMode )
	{
		switch (majorMode / 100)
		{
			case 1: return "ascent";
			case 2: return "on-orbit";
			case 3: return "deorbit-entry";
			case 6: return "return-to-launch-site";
			case 8: return "post-landing";
			case 9: return "pre-launch";
			default: return "unknown";
		}
	}

	/** The program that makes the report when the game leaves the scenario (relative to the folder of Orbiter; made by tools\build-report-exe.ps1). */
	inline constexpr const char* REPORT_EXE = "Utils\\SSV_FlightReport\\flight-report.exe";

	/**
	 * The line NAV of the log of the flight: every second in the air (the ascent, the entry, the landing), every 30 s in orbit (a mission of days stays small).
	 * @param altitude	[m]
	 * @param dynPressure	[Pa]
	 */
	inline constexpr double NAV_INTERVAL_FAST_S = 1.0;
	inline constexpr double NAV_INTERVAL_SLOW_S = 30.0;
	inline constexpr double NAV_FAST_BELOW_M = 140000.0;
	inline constexpr double NAV_FAST_ABOVE_PA = 0.5;
	inline double NavInterval( double altitude, double dynPressure )
	{
		return ((altitude < NAV_FAST_BELOW_M) || (dynPressure > NAV_FAST_ABOVE_PA)) ? NAV_INTERVAL_FAST_S : NAV_INTERVAL_SLOW_S;
	}

	/** Load factor [g] that an accelerometer feels: the force on the vehicle without the gravity [N] over its weight on the ground. */
	inline double LoadFactor( double force, double mass )
	{
		return (mass > 0.0) ? (force / (mass * 9.80665)) : 0.0;
	}

	/** The arm moves when a joint turns faster than this; a line ARM is written every ARM_INTERVAL_S while it moves. */
	inline constexpr double ARM_MIN_RATE_DEG_S = 0.01;
	inline constexpr double ARM_INTERVAL_S = 10.0;

	/** The states of a docking port that the log of the flight tells apart: free, captured (the soft dock), mated (the latches and the hooks closed). */
	enum DockState { DOCK_FREE = 0, DOCK_CAPTURED = 1, DOCK_MATED = 2 };
	/** The ring of the docking mechanism counts as extended above this (0 = retracted, 1 = extended) and as retracted below DOCK_RING_RETRACTED. */
	inline constexpr double DOCK_RING_EXTENDED = 0.95;
	inline constexpr double DOCK_RING_RETRACTED = 0.05;

	/** The name of the event of a docking port that changes from the state before to the state now (NULL when nothing happened). */
	inline const char* DockEvent( DockState before, DockState now )
	{
		if (before == now) return NULL;
		if (now == DOCK_FREE) return "undock";
		if (now == DOCK_MATED) return "hard-mate";
		return (before == DOCK_FREE) ? "capture" : "unlatch";
	}

	/** A name for a log: the blanks and the '=' of a name of a vessel are replaced (a value of a field key=value has none). */
	inline std::string Word( const char* text )
	{
		std::string w = (text != NULL) ? text : "none";
		for (char& c : w) if ((c == ' ') || (c == '=') || (c == '"')) c = '_';
		return w.empty() ? std::string( "none" ) : w;
	}

	/** Seconds between the lines RCS of the log of the propellant (the tanks, the use of the jets). */
	inline constexpr double RCS_INTERVAL_S = 60.0;

	/**
	 * Text file of the log: opened at the first use. The lines wait in memory and a thread writes them once a second, so the simulation never waits
	 * for the disk (a crash loses at most the last second).
	 */
	class Writer
	{
		FILE* fp = NULL;
		bool failed = false;
		std::chrono::steady_clock::time_point lastFailTime{};
		std::mutex mtx;
		std::condition_variable cv;
		std::string pending;
		bool stopping = false;
		std::thread worker;

		void Run( void )
		{
			std::string local;
			for (;;)
			{
				{
					std::unique_lock<std::mutex> lock( mtx );
					cv.wait_for( lock, std::chrono::seconds( 1 ), [this] { return stopping; } );
					local.swap( pending );
					if (local.empty() && stopping) return;
				}
				if (!local.empty())
				{
					fwrite( local.data(), 1, local.size(), fp );
					fflush( fp );
					local.clear();
				}
			}
		}
	public:
		Writer( void ) = default;
		Writer( const Writer& ) = delete;
		Writer& operator=( const Writer& ) = delete;
		~Writer( void ) { Close(); }

		bool IsOpen( void ) const { return fp != NULL; }

		/**
		 * Opens the file <tag>.log of the run (the folders are made); a file that is there is written to at the end (the run is loaded again).
		 * @param resumed	set to true if the file had lines already
		 * @return false if that is not possible (it is not tried again until Close)
		 */
		bool Open( uint64_t runId, const char* tag, bool* resumed = NULL )
		{
			if (fp != NULL) return true;
			if (failed)
			{
				// retry a transient open failure at most once every 5 real seconds instead of disabling the log for the whole run
				const auto now = std::chrono::steady_clock::now();
				if (std::chrono::duration<double>( now - lastFailTime ).count() < 5.0) return false;
			}
			char folder[96];
			RunFolder( folder, sizeof( folder ), runId );
			_mkdir( FOLDER );// they exist already, most of the time
			_mkdir( folder );
			char name[192];
			RunFileName( name, sizeof( name ), runId, tag );
			struct _stat64i32 info;
			if (resumed != NULL) *resumed = (_stat64i32( name, &info ) == 0) && (info.st_size > 0);
			// Permit live acceptance/report readers while excluding another writer of the same stream.
			fp = _fsopen( name, "a", _SH_DENYWR );
			if (fp == NULL)
			{
				fp = NULL;
				failed = true;
				lastFailTime = std::chrono::steady_clock::now();
				return false;
			}
			stopping = false;
			worker = std::thread( [this] { Run(); } );
			return true;
		}

		void Close( void )
		{
			if (fp != NULL)
			{
				{
					std::lock_guard<std::mutex> lock( mtx );
					stopping = true;
				}
				cv.notify_all();
				if (worker.joinable()) worker.join();
				fclose( fp );
			}
			fp = NULL;
			failed = false;
		}

		void Line( const char* format, ... )
		{
			if (fp == NULL) return;
			char buf[3072];
			va_list args;
			va_start( args, format );
			_vsnprintf_s( buf, sizeof( buf ), _TRUNCATE, format, args );
			va_end( args );
			std::lock_guard<std::mutex> lock( mtx );
			pending += buf;
			pending += '\n';
		}
	};
}


#endif// _FLIGHTLOG_H_
