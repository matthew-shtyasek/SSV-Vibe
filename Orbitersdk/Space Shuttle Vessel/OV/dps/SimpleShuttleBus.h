/****************************************************************************
  This file is part of Space Shuttle Vessel

  Simple Shuttle Bus definition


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
/******* SSV File Modification Notice *******
Date         Developer
2020/05/10   GLS
2020/06/20   GLS
2021/07/03   GLS
2021/08/24   GLS
2022/08/05   GLS
2022/09/29   GLS
********************************************/
/****************************************************************************
  This file is part of Space Shuttle Ultra

  Simple Shuttle Bus class definition



  Space Shuttle Ultra is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.

  Space Shuttle Ultra is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with Space Shuttle Ultra; if not, write to the Free Software
  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA

  See https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html or
  file Doc\Space Shuttle Ultra\GPL.txt for more details.

  **************************************************************************/
#ifndef SIMPLEBUS_H
#define SIMPLEBUS_H


#include <vector>
#include "dps_defs.h"


namespace dps
{
	class SimpleBTU;

	using namespace std;

	/**
	 * The data buses of the DPS (DPS Overview Workbook, 5.2; DPS Dictionary, SPEC 1): the flight-critical buses FC1 to FC8 and the payload buses PL1 and PL2. Each of the four strings has two
	 * flight-critical buses, FC n and FC n + 4. In the primary mode of a string FC n goes to the primary port of the MDM FF n and FC n + 4 to the primary port of the MDM FA n; port moding swaps
	 * them (FC n goes to FA n, FC n + 4 to FF n). PL1 goes to the MDM PF 1 and PL2 to PF 2, port moded the other way round. A failed data bus does not carry the commands to the MDM on it, nor
	 * its data. An MDM can also answer the return word wrong while its data are good (the GPC annunciates MDM OUTPUT).
	 */
	class SimpleShuttleBus
	{
		public:
			static constexpr unsigned int STRING_COUNT = 4;
			static constexpr unsigned int FC_BUS_COUNT = 2 * STRING_COUNT;
			static constexpr unsigned int PL_BUS_COUNT = 2;
			static constexpr unsigned int BUS_COUNT = FC_BUS_COUNT + PL_BUS_COUNT;// FC1 to FC8 are the buses 1 to 8, PL1 and PL2 the buses 9 and 10
			static constexpr unsigned int PL_PORT_UNIT = STRING_COUNT + 1;// the units of the port moding: the strings 1 to 4 and the PL MDMs (5)

		private:
			vector<SimpleBTU*> vBTU;
			unsigned int failedMask;// bit n - 1: the data bus n has failed
			unsigned int portModeMask;// bit n - 1: the unit n is port moded (secondary ports)
			unsigned int echoMask;// bit a: the MDM of the terminal a answers the return word wrong
			SimpleBTU* ioWindowOwner;// GPC currently inside its synchronous pFCOS_IO->input() window on this vessel bus (NULL outside windows)

		public:
			SimpleShuttleBus();
			virtual ~SimpleShuttleBus();

			void ConnectTo( SimpleBTU* pBTU, unsigned short TermID );

			/** Fails or restores the data bus n (1 to 8: FC1 to FC8, 9 and 10: PL1 and PL2). */
			void SetBusFailed( unsigned int bus, bool failed );
			bool IsBusFailed( unsigned int bus ) const;
			/** Port moding of the unit n (1 to 4: the strings, 5: the PL MDMs): the buses link the other MDM of the pair (secondary ports). */
			void SetPortMode( unsigned int unit, bool secondary );
			bool IsPortModed( unsigned int unit ) const;
			/** The MDM of the terminal answers the return word wrong (its data are good). */
			void SetEchoCorrupted( unsigned short TermID, bool corrupted );
			bool IsEchoCorrupted( unsigned short TermID ) const;
			/** The states as masks, for the scenarios (the bits as above). */
			unsigned int GetFailedMask( void ) const { return failedMask; }
			unsigned int GetPortModeMask( void ) const { return portModeMask; }
			unsigned int GetEchoMask( void ) const { return echoMask; }
			void SetMasks( unsigned int failed, unsigned int portModed, unsigned int echo );
			/** @return false if the terminal is an MDM FF, FA or PF whose data bus (by its unit and its port mode) has failed; true for any other terminal */
			bool IsReachable( unsigned short TermID ) const;

			void SendCommand( const SIMPLEBUS_COMMAND_WORD& cw, SIMPLEBUS_COMMANDDATA_WORD* cdw );

			/** Per-vessel GPC input() window tracking (no process-global statics): prevents GPCs from consuming another computer's poll replies. */
			void BeginIoWindow( SimpleBTU* owner ) {ioWindowOwner = owner;}
			void EndIoWindow( SimpleBTU* owner ) {if (ioWindowOwner == owner) ioWindowOwner = NULL;}
			SimpleBTU* IoWindowOwner( void ) const {return ioWindowOwner;}
	};
}

#endif// SIMPLEBUS_H
