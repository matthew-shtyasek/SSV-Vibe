/******* SSV File Modification Notice *******
Date         Developer
2020/06/20   GLS
2020/08/24   GLS
2021/08/23   GLS
2021/08/24   GLS
2022/03/24   GLS
2022/03/29   GLS
2022/04/01   GLS
2022/04/02   GLS
2022/04/26   GLS
2022/09/16   GLS
2022/12/01   indy91
********************************************/
#include "PriorityRateLimiting.h"
#include <MathSSV.h>


namespace dps
{
	const double ELEVON_RATE_0 = 20.0;// elevon rate for NHSF = 0 [deg/s]
	const double RUDDER_RATE_0 = 14.0;// rudder rate for NHSF = 0 [deg/s]
	const double SPEEDBRAKE_OPEN_RATE_0 = 6.1;// speedbrake open rate for NHSF = 0 [deg/s]
	const double SPEEDBRAKE_CLOSE_RATE_0 = 10.86;// speedbrake close rate for NHSF = 0 [deg/s]


	PriorityRateLimiting::PriorityRateLimiting( SimpleGPCSystem *_gpc ):SimpleGPCSoftware( _gpc, "PriorityRateLimiting" ),
		firstpass(true)
	{
		return;
	}

	PriorityRateLimiting::~PriorityRateLimiting( void )
	{
		return;
	}

	void PriorityRateLimiting::OnPostStep( double simt, double simdt, double mjd )
	{
		// Never propagate non-finite guidance/DAP demands through RateLimitWindow (NaN comparisons pass NaN straight through).
		auto finOr = []( double v, double fb ) { return std::isfinite( v ) ? v : fb; };
		const double dt = (std::isfinite( simdt ) && (simdt > 0.0)) ? simdt : 0.0;
		double DECC = finOr( ReadCOMPOOL_SS( SCP_DECC ), 0.0 );
		double DAC = finOr( ReadCOMPOOL_SS( SCP_DAC ), 0.0 );
		double DRC = finOr( ReadCOMPOOL_SS( SCP_DRC ), 0.0 );
		double DSBC = finOr( ReadCOMPOOL_SS( SCP_DSBC ), 0.0 );

		const double prevELOC = finOr( ReadCOMPOOL_SS( SCP_ELOC ), 0.0 );
		const double prevELIC = finOr( ReadCOMPOOL_SS( SCP_ELIC ), 0.0 );
		const double prevERIC = finOr( ReadCOMPOOL_SS( SCP_ERIC ), 0.0 );
		const double prevEROC = finOr( ReadCOMPOOL_SS( SCP_EROC ), 0.0 );
		const double prevRUD  = finOr( ReadCOMPOOL_SS( SCP_RUDDER_CMD ), 0.0 );
		const double prevSB   = finOr( ReadCOMPOOL_SS( SCP_SPEED_BRAKE_CMD ), -9.9 );

		double LOB_ELVN_POS_FDBK = finOr( ReadCOMPOOL_SS( SCP_LOB_ELVN_POS_FDBK ), prevELOC );
		double LIB_ELVN_POS_FDBK = finOr( ReadCOMPOOL_SS( SCP_LIB_ELVN_POS_FDBK ), prevELIC );
		double RIB_ELVN_POS_FDBK = finOr( ReadCOMPOOL_SS( SCP_RIB_ELVN_POS_FDBK ), prevERIC );
		double ROB_ELVN_POS_FDBK = finOr( ReadCOMPOOL_SS( SCP_ROB_ELVN_POS_FDBK ), prevEROC );
		double DRFB = finOr( ReadCOMPOOL_SS( SCP_DRFB ), prevRUD );
		double DSBFB = finOr( ReadCOMPOOL_SS( SCP_DSBFB_DEG ), prevSB );

		double LH = DECC + (DAC * 0.5);
		double RH = DECC - (DAC * 0.5);
		double LOB = finOr( RateLimitWindow( LH, LOB_ELVN_POS_FDBK, dt * ELEVON_RATE_0, dt * ELEVON_RATE_0, -36.5, 21.3 ), prevELOC );
		double LIB = finOr( RateLimitWindow( LH, LIB_ELVN_POS_FDBK, dt * ELEVON_RATE_0, dt * ELEVON_RATE_0, -36.5, 21.3 ), prevELIC );
		double RIB = finOr( RateLimitWindow( RH, RIB_ELVN_POS_FDBK, dt * ELEVON_RATE_0, dt * ELEVON_RATE_0, -36.5, 21.3 ), prevERIC );
		double ROB = finOr( RateLimitWindow( RH, ROB_ELVN_POS_FDBK, dt * ELEVON_RATE_0, dt * ELEVON_RATE_0, -36.5, 21.3 ), prevEROC );
		WriteCOMPOOL_SS( SCP_ELOC, static_cast<float>(LOB) );
		WriteCOMPOOL_SS( SCP_ELIC, static_cast<float>(LIB) );
		WriteCOMPOOL_SS( SCP_ERIC, static_cast<float>(RIB) );
		WriteCOMPOOL_SS( SCP_EROC, static_cast<float>(ROB) );

		DRC = finOr( RateLimitWindow( DRC, DRFB, dt * RUDDER_RATE_0, dt * RUDDER_RATE_0, -27.6, 27.6 ), prevRUD );
		WriteCOMPOOL_SS( SCP_RUDDER_CMD, static_cast<float>(DRC) );

		DSBC = finOr( RateLimitWindow( DSBC, DSBFB, dt * SPEEDBRAKE_OPEN_RATE_0, dt * SPEEDBRAKE_CLOSE_RATE_0, -9.9, 98.6 ), prevSB );
		double SPEED_BRAKE_CMD0 = ReadCOMPOOL_SS( SCP_SPEED_BRAKE_CMD );
		WriteCOMPOOL_SS( SCP_SPEED_BRAKE_CMD, static_cast<float>(DSBC) );

		// calc speedbrake increment
		if (!firstpass && std::isfinite( DSBC ) && std::isfinite( SPEED_BRAKE_CMD0 ))// HACK don't calculate in first run as it will give a big value (previous command not being saved)
			WriteCOMPOOL_SS( SCP_DSBPC, static_cast<float>(DSBC - SPEED_BRAKE_CMD0) );

		firstpass = false;
		return;
	}

	bool PriorityRateLimiting::OnMajorModeChange( unsigned int newMajorMode )
	{
		switch (newMajorMode)
		{
			case 101:
			case 102:
			case 304:
			case 305:
			case 602:
			case 603:
				return true;
			default:
				return false;
		}
	}
}