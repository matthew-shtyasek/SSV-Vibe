/****************************************************************************
  This file is part of Space Shuttle Vessel

  Pure BFS rules: resident BFS major modes, BFS TIME UPDATE parsing and clock format
  (COM USA007587 Rev. A, section 2.6 BFS GNC OPS 0 / BFS MEMORY; no Orbiter SDK calls)

  Space Shuttle Vessel is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.

  See https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html or
  file SSV-LICENSE.txt for more details.
  **************************************************************************/
#ifndef _BFSRULES_H_
#define _BFSRULES_H_

namespace bfsclk
{
	/** BFS GNC resident major modes (all in main memory, no MMU overlay loads): OPS 0 (0), OPS 1 (101..106), OPS 3 (301..305), OPS 6 (601..603). */
	inline bool IsBfsMajorMode( unsigned int mm )
	{
		return (mm == 0) || ((mm >= 101) && (mm <= 106)) || ((mm >= 301) && (mm <= 305)) || ((mm >= 601) && (mm <= 603));
	}

	/** Page IDs that BFS can draw in GNC (others fall back to the current MM base display instead of a blank screen). */
	inline bool IsBfsGncPage( int page )
	{
		return (page == 0) || (page == 2) || (page == 6) || (page == 18) || (page == 19) || (page == 50) || (page == 51) || (page == 55) || (page == 99);
	}

	/** OPS groups (1, 3, 6) in which BFS can track the PASS (DPS Workbook USA005350, 4.1.1.2 and 4.2.1; OPS 0 never tracks PASS). */
	inline bool IsBfsTrackGroup( unsigned int group )
	{
		return (group == 1u) || (group == 3u) || (group == 6u);
	}

	struct BfsMmDecision
	{
		unsigned int targetMM;
		bool tracking;
		int manualMM;// updated manual hold (-1: follow PASS transitions while tracking; 0: hold OPS 0 until manual OPS xxx PRO)
	};

	/**
	 * Pure pre/post-ENGAGE BFS MM and PASS-tracking decision (DPS Workbook 4.1.7, 4.2.1, BFS UG 3.1.1 and Fig. 3.1-1, SCOM 2.6):
	 * - an explicit OPS xxx PRO / restart OPS 0 request is never overwritten by PASS tracking on the same step;
	 * - after IPL/restart BFS lands in OPS 0 (MM 0, BFS MEMORY) and stays there without tracking until a manual OPS 1xx/3xx PRO;
	 * - tracking requires BFS itself in OPS 1/3/6, PASS in OPS 1/3/6, at least two healthy strings and no conflicting manual hold;
	 * - once ENGAGED, PASS MM and tracking are never consulted and manual hold is cleared.
	 */
	inline BfsMmDecision DecideBfsMm( unsigned int curMM, unsigned int pendingMM, bool validPending, int manualMM,
		bool engaged, unsigned int passMM, bool passTrackable, int healthyStrings, bool bfsAlive )
	{
		BfsMmDecision out = {curMM, false, manualMM};
		if (!bfsAlive) return out;
		if (engaged)
		{
			out.targetMM = validPending ? pendingMM : curMM;
			out.manualMM = -1;
			return out;
		}

		unsigned int targetMM = validPending ? pendingMM : curMM;
		if ((out.manualMM >= 0) && passTrackable)
		{
			const unsigned int holdGroup = static_cast<unsigned int>( out.manualMM / 100 );
			// manual hold in a trackable OPS ends when PASS reaches that OPS; OPS 0 hold ends only on another manual OPS request
			if ((holdGroup != 0u) && (passMM / 100u == holdGroup)) out.manualMM = -1;
		}
		if (out.manualMM >= 0) targetMM = static_cast<unsigned int>( out.manualMM );

		const bool bfsTrackable = IsBfsTrackGroup( targetMM / 100u );
		out.tracking = bfsTrackable && passTrackable && (healthyStrings >= 2) && (out.manualMM < 0);
		if (out.tracking) targetMM = passMM;
		out.targetMM = targetMM;
		return out;
	}

	inline constexpr int BfsPageUndefined = 65535;// (unsigned short)-1 (IDP MODE_UNDEFINED) — base MM page / BFS MEMORY in MM 0

	/** Page actually drawn/addressed by BFS: unsupported carried-over page numbers resolve to the base MM display (65535).
	 *  Shared by OnPaint and ITEM routing so crew can never type ITEMs into an invisible PASS SPEC (e.g. SPEC 1 port moding). */
	inline int EffectiveBfsPage( int page )
	{
		if ((page == BfsPageUndefined) || IsBfsGncPage( page )) return page;
		return BfsPageUndefined;
	}

	namespace detail
	{
		inline bool Digit( char c ) { return (c >= '0') && (c <= '9'); }
		inline const char* SkipSp( const char* p ) { while ((*p == ' ') || (*p == '\t')) p++; return p; }
		inline bool ReadInt( const char*& p, long& v )
		{
			p = SkipSp( p );
			if ( !Digit( *p ) ) return false;
			v = 0;
			while ( Digit( *p ) ) { v = (v * 10) + (*p - '0'); if (v > 100000000L) return false; p++; }
			return true;
		}
		inline bool ReadSecWithFrac( const char*& p, double& sec )
		{
			long v = 0;
			if ( !ReadInt( p, v ) ) return false;
			p = SkipSp( p );
			double frac = 0.0;
			if ( *p == '.' )
			{
				p++;
				if ( !Digit( *p ) ) return false;
				double scale = 0.1;
				while ( Digit( *p ) ) { frac += (*p - '0') * scale; scale *= 0.1; p++; }
			}
			sec = (double)v + frac;
			return true;
		}
	}

	/** Parses a BFS TIME UPDATES value from a real DEU keyboard: IDP ITEM data always starts with '+' (or '-' for negatives, rejected here).
	 *  SSV keyboard has digits, '+' and '.' (NO '/' and NO ':'), so primary formats are:
	 *    plain seconds "1234(.5)" (entered as ITEM 39+1234 EXEC) or 6-digit HHMMSS "HHMMSS" (e.g. 083000 = 8h30m00s).
	 *  API callers may also pass unprefixed DDD/HH:MM:SS or HH:MM:SS strings. */
	inline bool ParseBfsTimeSeconds( const char* s, double& outSec )
	{
		if ( s == 0 ) return false;
		const char* p = detail::SkipSp( s );
		if ( *p == '+' ) p = detail::SkipSp( p + 1 );// IDP OnExec keeps the mandatory '+' sign at the start of item Data
		if ( *p == '\0' || *p == '-' ) return false;
		int firstDigits = 0;
		for ( const char* q = p; detail::Digit( *q ); q++ ) firstDigits++;
		long a = 0, b = 0;
		if ( !detail::ReadInt( p, a ) ) return false;
		p = detail::SkipSp( p );
		double total = 0.0;
		if ( *p == '/' )
		{
			p++;
			if ( !detail::ReadInt( p, b ) || (b >= 24) ) return false;// hours of the day
			p = detail::SkipSp( p );
			if ( *p != ':' ) return false;
			p++;
			long m = 0;
			if ( !detail::ReadInt( p, m ) || (m >= 60) ) return false;
			p = detail::SkipSp( p );
			if ( *p != ':' ) return false;
			p++;
			double sec = 0.0;
			if ( !detail::ReadSecWithFrac( p, sec ) || (sec >= 60.0) ) return false;
			total = ((double)a * 86400.0) + ((double)b * 3600.0) + ((double)m * 60.0) + sec;
		}
		else if ( *p == ':' )
		{
			p++;
			if ( !detail::ReadInt( p, b ) || (b >= 60) ) return false;
			p = detail::SkipSp( p );
			if ( *p != ':' ) return false;
			p++;
			double sec = 0.0;
			if ( !detail::ReadSecWithFrac( p, sec ) || (sec >= 60.0) ) return false;
			total = ((double)a * 3600.0) + ((double)b * 60.0) + sec;
		}
		else
		{
			// plain seconds value (with optional '.fraction'), or exactly 6 integer digits as HHMMSS clock time on the DEU keyboard
			if ((firstDigits == 6) && (*p != '.'))
			{
				const long h = a / 10000L;
				const long m = (a / 100L) % 100L;
				const long s2 = a % 100L;
				if ((m >= 60) || (s2 >= 60) || (h >= 100)) return false;
				total = ((double)h * 3600.0) + ((double)m * 60.0) + (double)s2;
			}
			else
			{
			double sec = (double)a;
			if ( *p == '.' )
			{
				p++;
				if ( !detail::Digit( *p ) ) return false;
				double frac = 0.0, scale = 0.1;
				while ( detail::Digit( *p ) ) { frac += (*p - '0') * scale; scale *= 0.1; p++; }
				sec += frac;
			}
			total = sec;
			}
		}
		p = detail::SkipSp( p );
		if ( *p != '\0' ) return false;
		outSec = total;
		return true;
	}

	/** Splits BFS clock total seconds (GMT with day count or MET seconds) into DDD/HH:MM:SS fields. */
	inline void BfsClockFields( double totalSec, unsigned short& day, unsigned short& hour, unsigned short& min, unsigned short& sec )
	{
		if ( !(totalSec >= 0.0) ) totalSec = 0.0;// also catches NaN
		if ( totalSec > 1.0e8 ) totalSec = 1.0e8;
		const long d = static_cast<long>( totalSec / 86400.0 );
		double rem = totalSec - (static_cast<double>( d ) * 86400.0);
		const long h = static_cast<long>( rem / 3600.0 );
		rem -= static_cast<double>( h ) * 3600.0;
		const long m = static_cast<long>( rem / 60.0 );
		rem -= static_cast<double>( m ) * 60.0;
		day = static_cast<unsigned short>( d );
		hour = static_cast<unsigned short>( h );
		min = static_cast<unsigned short>( m );
		sec = static_cast<unsigned short>( rem + 1.0e-6 );
	}

	namespace detail
	{
		inline void Put2( char*& o, unsigned short v ) { *o++ = static_cast<char>('0' + ((v / 10) % 10)); *o++ = static_cast<char>('0' + (v % 10)); }
	}

	/** Formats BFS clock total seconds as "DDD/HH:MM:SS" (14 chars + NUL) without any runtime library dependency. */
	inline void FormatBfsClock( double totalSec, char* buf, unsigned int cap )
	{
		if ( (buf == 0) || (cap < 15) ) return;
		unsigned short d = 0, h = 0, m = 0, s = 0;
		BfsClockFields( totalSec, d, h, m, s );
		char* o = buf;
		*o++ = static_cast<char>('0' + ((d / 100) % 10));
		*o++ = static_cast<char>('0' + ((d / 10) % 10));
		*o++ = static_cast<char>('0' + (d % 10));
		*o++ = '/';
		detail::Put2( o, h );
		*o++ = ':';
		detail::Put2( o, m );
		*o++ = ':';
		detail::Put2( o, s );
		*o = '\0';
	}
}

#endif// _BFSRULES_H_
