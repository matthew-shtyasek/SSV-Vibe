/****************************************************************************
  This file is part of Space Shuttle Vessel

  The record of the liftoff for other add-ons (no Orbiter calls, so it can be tested alone)

  At the ignition of the boosters (T-0) the vessel writes the real time of liftoff:
  - Config\SSV\LaunchTime.txt, the line LAUNCH_MJD (the Shuttle FDO MFD takes it with its LCC key);
  - the file of the Shuttle FDO MFD (Config\MFD\ShuttleFDOMFD\<mission>.txt): the lines LAUNCHDATE0 to LAUNCHDATE4 (year, day of the year, hours, minutes and seconds of
    the liftoff) and SHUTTLE (the name of the vessel). The other lines of the file (the target and the table of the maneuvers) stay as they are.


  Space Shuttle Vessel is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License as published by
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
#ifndef _LAUNCHRECORD_H_
#define _LAUNCHRECORD_H_


#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>


namespace launchrecord
{
	/** The Modified Julian Date of 1970-01-01 (the dates of the missions are later). */
	inline constexpr long MJD_OF_1970 = 40587;
	inline constexpr int FIRST_YEAR = 1970;
	inline constexpr double SECONDS_PER_DAY = 86400.0;
	/** The time of liftoff is rounded to this part of a second. */
	inline constexpr double SECOND_RESOLUTION = 100.0;
	inline constexpr int SECONDS_PER_MINUTE = 60;
	inline constexpr int MINUTES_PER_HOUR = 60;
	inline constexpr int DAYS_IN_COMMON_YEAR = 365;
	inline constexpr int DAYS_IN_LEAP_YEAR = 366;

	/** The folder of the files of the Shuttle FDO MFD and the name of the file without a mission. */
	inline constexpr const char* FDO_FOLDER = "./Config/MFD/ShuttleFDOMFD/";
	inline constexpr const char* FDO_FILE_WITHOUT_MISSION = "LastLaunch";
	inline constexpr const char* LAUNCH_TIME_FILE = "./Config/SSV/LaunchTime.txt";

	/** The time of liftoff as the Shuttle FDO MFD has it (GMT). */
	struct LaunchDate
	{
		int year;
		int dayOfYear;// 1 on the first of January
		int hour;
		int minute;
		double second;
	};

	inline bool IsLeapYear( int year )
	{
		return ((year % 4 == 0) && (year % 100 != 0)) || (year % 400 == 0);
	}

	/** The date and the time of the Modified Julian Date (from 1970-01-01 on). */
	inline LaunchDate FromMjd( double mjd )
	{
		double days = floor( mjd );
		double ticks = floor( (mjd - days) * SECONDS_PER_DAY * SECOND_RESOLUTION + 0.5 );// the time of the day in the parts of a second
		if (ticks >= SECONDS_PER_DAY * SECOND_RESOLUTION)// rounded up to the midnight
		{
			days += 1.0;
			ticks -= SECONDS_PER_DAY * SECOND_RESOLUTION;
		}

		long day = (long)days - MJD_OF_1970;// days from 1970-01-01
		if (day < 0) day = 0;
		LaunchDate t;
		t.year = FIRST_YEAR;
		for (;;)
		{
			const int length = IsLeapYear( t.year ) ? DAYS_IN_LEAP_YEAR : DAYS_IN_COMMON_YEAR;
			if (day < length) break;
			day -= length;
			t.year++;
		}
		t.dayOfYear = (int)day + 1;

		const long seconds = (long)(ticks / SECOND_RESOLUTION);
		t.second = (ticks - (double)seconds * SECOND_RESOLUTION) / SECOND_RESOLUTION + (double)(seconds % SECONDS_PER_MINUTE);
		const long minutes = seconds / SECONDS_PER_MINUTE;
		t.minute = (int)(minutes % MINUTES_PER_HOUR);
		t.hour = (int)(minutes / MINUTES_PER_HOUR);
		return t;
	}

	/** The first word of a line of the file of the FDO. */
	inline std::string FirstWord( const std::string& line )
	{
		const size_t begin = line.find_first_not_of( " \t" );
		if (begin == std::string::npos) return std::string();
		return line.substr( begin, line.find_first_of( " \t", begin ) - begin );
	}

	/**
	 * The text of the file of the FDO with the time of liftoff and the name of the vessel: the lines LAUNCHDATE0 to LAUNCHDATE4 and SHUTTLE are set at the top (the old ones are
	 * replaced), all other lines stay and keep their line ends (a file without lines has the line ends of Windows, like the files of the FDO).
	 * @param text the text of the file now (empty: a new file)
	 * @param shuttle the name of the vessel (empty: no line SHUTTLE, an old one stays)
	 */
	inline std::string ApplyLaunch( const std::string& text, const LaunchDate& t, const std::string& shuttle )
	{
		const std::string eol = (text.empty() || (text.find( "\r\n" ) != std::string::npos)) ? "\r\n" : "\n";
		static const char* const DATE_ITEMS[] = {"LAUNCHDATE0", "LAUNCHDATE1", "LAUNCHDATE2", "LAUNCHDATE3", "LAUNCHDATE4"};
		constexpr int DATE_ITEM_COUNT = sizeof( DATE_ITEMS ) / sizeof( DATE_ITEMS[0] );

		char value[DATE_ITEM_COUNT][32];
		sprintf_s( value[0], "%d", t.year );
		sprintf_s( value[1], "%d", t.dayOfYear );
		sprintf_s( value[2], "%d", t.hour );
		sprintf_s( value[3], "%d", t.minute );
		sprintf_s( value[4], "%.2f", t.second );

		std::string out;
		for (int i = 0; i < DATE_ITEM_COUNT; i++) out += std::string( DATE_ITEMS[i] ) + " " + value[i] + eol;
		if (!shuttle.empty()) out += "SHUTTLE " + shuttle + eol;

		size_t pos = 0;
		while (pos < text.size())
		{
			size_t end = text.find( '\n', pos );
			const size_t next = (end == std::string::npos) ? text.size() : end + 1;
			if (end == std::string::npos) end = text.size();
			std::string line = text.substr( pos, end - pos );
			if (!line.empty() && (line.back() == '\r')) line.pop_back();
			pos = next;

			const std::string word = FirstWord( line );
			bool replaced = ((word == "SHUTTLE") && !shuttle.empty());
			for (int i = 0; i < DATE_ITEM_COUNT; i++) replaced = replaced || (word == DATE_ITEMS[i]);
			if (!replaced) out += line + eol;
		}
		return out;
	}

	/** The name of the file of the FDO for the mission (the name of the file of the mission, without the characters that a file name does not have). */
	inline std::string FdoFileName( const std::string& mission )
	{
		std::string name = mission.empty() ? std::string( FDO_FILE_WITHOUT_MISSION ) : mission;
		for (char& c : name)
		{
			if ((c == '\\') || (c == '/') || (c == ':') || (c == '*') || (c == '?') || (c == '"') || (c == '<') || (c == '>') || (c == '|')) c = '_';
		}
		return std::string( FDO_FOLDER ) + name + ".txt";
	}

	/** Writes the time of liftoff and the name of the vessel into the file of the FDO at the path (the file of the add-on is not made when its folder is not there). */
	inline bool WriteFdoFile( const std::string& path, double mjd, const std::string& shuttle )
	{
		std::string text;
		{
			std::ifstream in( path, std::ios::binary );
			if (in.is_open()) text.assign( std::istreambuf_iterator<char>( in ), std::istreambuf_iterator<char>() );
		}
		std::ofstream out( path, std::ios::binary );
		if (!out.is_open()) return false;
		out << ApplyLaunch( text, FromMjd( mjd ), shuttle );
		return out.good();
	}

	/** Writes the line LAUNCH_MJD of the file for the other add-ons. */
	inline bool WriteLaunchTimeFile( const std::string& path, double mjd )
	{
		if (mjd <= 0.0) return false;
		std::ofstream file( path );
		if (!file.is_open()) return false;
		char cbuf[64];
		sprintf_s( cbuf, sizeof( cbuf ), "LAUNCH_MJD %.10f", mjd );
		file << cbuf << std::endl;
		return file.good();
	}
}


#endif// _LAUNCHRECORD_H_
