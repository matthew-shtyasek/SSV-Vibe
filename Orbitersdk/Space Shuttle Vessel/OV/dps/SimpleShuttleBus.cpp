/******* SSV File Modification Notice *******
Date         Developer
2020/05/10   GLS
2020/06/20   GLS
2021/01/19   GLS
2021/01/20   GLS
2021/08/24   GLS
2022/09/29   GLS
********************************************/
#include "SimpleShuttleBus.h"
#include "SimpleBTU.h"
#include "Software/SimpleFCOS_IO.h"
#include <cassert>


namespace dps
{
	SimpleShuttleBus::SimpleShuttleBus()
	{
		for (bool& failed : busFailed) failed = false;
		for (bool& moded : portModed) moded = false;
	}

	SimpleShuttleBus::~SimpleShuttleBus()
	{
	}

	void SimpleShuttleBus::ConnectTo( SimpleBTU* pBTU, unsigned short TermID )
	{
		assert( (pBTU != NULL) && "SimpleShuttleBus::ConnectTo.pBTU" );

		vBTU.push_back( pBTU );
		pBTU->ConnectTo( this );
		pBTU->SetTerminalID( TermID );
		return;
	}

	void SimpleShuttleBus::SetBusFailed( unsigned int fcBus, bool failed )
	{
		if ((fcBus >= 1) && (fcBus <= FC_BUS_COUNT)) busFailed[fcBus - 1] = failed;
	}

	bool SimpleShuttleBus::IsBusFailed( unsigned int fcBus ) const
	{
		return (fcBus >= 1) && (fcBus <= FC_BUS_COUNT) && busFailed[fcBus - 1];
	}

	void SimpleShuttleBus::SetPortMode( unsigned int stringNo, bool secondary )
	{
		if ((stringNo >= 1) && (stringNo <= STRING_COUNT)) portModed[stringNo - 1] = secondary;
	}

	bool SimpleShuttleBus::IsPortModed( unsigned int stringNo ) const
	{
		return (stringNo >= 1) && (stringNo <= STRING_COUNT) && portModed[stringNo - 1];
	}

	bool SimpleShuttleBus::IsReachable( unsigned short TermID ) const
	{
		struct Terminal { unsigned short addr; unsigned int stringNo; bool ff; };
		static const Terminal FC_MDMS[2 * STRING_COUNT] = {
			{MDM_FF1_Address, 1, true}, {MDM_FF2_Address, 2, true}, {MDM_FF3_Address, 3, true}, {MDM_FF4_Address, 4, true},
			{MDM_FA1_Address, 1, false}, {MDM_FA2_Address, 2, false}, {MDM_FA3_Address, 3, false}, {MDM_FA4_Address, 4, false}};
		for (const Terminal& t : FC_MDMS)
		{
			if (t.addr != TermID) continue;
			// the primary bus of FF n is FC n, of FA n is FC n + 4; the port mode takes the other one
			const bool onFirstBus = (t.ff != IsPortModed( t.stringNo ));
			return !IsBusFailed( onFirstBus ? t.stringNo : t.stringNo + STRING_COUNT );
		}
		return true;
	}

	void SimpleShuttleBus::SendCommand( const SIMPLEBUS_COMMAND_WORD& cw, SIMPLEBUS_COMMANDDATA_WORD* cdw )
	{
		for (auto &i : vBTU) i->busRead( cw, cdw );
		return;
	}
}
