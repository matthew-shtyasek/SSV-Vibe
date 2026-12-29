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
	SimpleShuttleBus::SimpleShuttleBus():failedMask(0),portModeMask(0),echoMask(0),ioWindowOwner(NULL)
	{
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

	static unsigned int BitOf( unsigned int n, unsigned int count )
	{
		return ((n >= 1) && (n <= count)) ? (1u << (n - 1)) : 0u;
	}

	static void SetBit( unsigned int& mask, unsigned int bit, bool on )
	{
		if (on) mask |= bit;
		else mask &= ~bit;
	}

	void SimpleShuttleBus::SetBusFailed( unsigned int bus, bool failed )
	{
		SetBit( failedMask, BitOf( bus, BUS_COUNT ), failed );
	}

	bool SimpleShuttleBus::IsBusFailed( unsigned int bus ) const
	{
		return (failedMask & BitOf( bus, BUS_COUNT )) != 0;
	}

	void SimpleShuttleBus::SetPortMode( unsigned int unit, bool secondary )
	{
		SetBit( portModeMask, BitOf( unit, PL_PORT_UNIT ), secondary );
	}

	bool SimpleShuttleBus::IsPortModed( unsigned int unit ) const
	{
		return (portModeMask & BitOf( unit, PL_PORT_UNIT )) != 0;
	}

	void SimpleShuttleBus::SetEchoCorrupted( unsigned short TermID, bool corrupted )
	{
		if (TermID < 32) SetBit( echoMask, 1u << TermID, corrupted );
	}

	bool SimpleShuttleBus::IsEchoCorrupted( unsigned short TermID ) const
	{
		return (TermID < 32) && ((echoMask & (1u << TermID)) != 0);
	}

	void SimpleShuttleBus::SetMasks( unsigned int failed, unsigned int portModed, unsigned int echo )
	{
		failedMask = failed & ((1u << BUS_COUNT) - 1);
		portModeMask = portModed & ((1u << PL_PORT_UNIT) - 1);
		echoMask = echo;
	}

	bool SimpleShuttleBus::IsReachable( unsigned short TermID ) const
	{
		struct Terminal { unsigned short addr; unsigned int unit; unsigned int firstBus; unsigned int otherBus; };
		// the primary bus of FF n is FC n, of FA n is FC n + 4, of PF n is PL n; the port mode takes the other one
		static const Terminal MDMS[] = {
			{MDM_FF1_Address, 1, 1, 5}, {MDM_FF2_Address, 2, 2, 6}, {MDM_FF3_Address, 3, 3, 7}, {MDM_FF4_Address, 4, 4, 8},
			{MDM_FA1_Address, 1, 5, 1}, {MDM_FA2_Address, 2, 6, 2}, {MDM_FA3_Address, 3, 7, 3}, {MDM_FA4_Address, 4, 8, 4},
			{MDM_PF1_Address, PL_PORT_UNIT, FC_BUS_COUNT + 1, FC_BUS_COUNT + 2}, {MDM_PF2_Address, PL_PORT_UNIT, FC_BUS_COUNT + 2, FC_BUS_COUNT + 1}};
		for (const Terminal& t : MDMS)
		{
			if (t.addr != TermID) continue;
			return !IsBusFailed( IsPortModed( t.unit ) ? t.otherBus : t.firstBus );
		}
		return true;
	}

	void SimpleShuttleBus::SendCommand( const SIMPLEBUS_COMMAND_WORD& cw, SIMPLEBUS_COMMANDDATA_WORD* cdw )
	{
		for (auto &i : vBTU) i->busRead( cw, cdw );
		return;
	}
}
