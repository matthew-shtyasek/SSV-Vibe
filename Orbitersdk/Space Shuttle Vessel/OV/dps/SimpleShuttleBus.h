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
	 * The flight-critical data buses FC1 to FC8 (DPS Overview Workbook, 5.2): each of the four strings has two, FC n and FC n + 4. In the primary mode of a string FC n goes to the primary port of
	 * the MDM FF n and FC n + 4 to the primary port of the MDM FA n; port moding swaps them (FC n goes to FA n, FC n + 4 to FF n). A failed data bus does not carry the commands to the MDM on it,
	 * nor its data.
	 */
	class SimpleShuttleBus
	{
		public:
			static constexpr unsigned int STRING_COUNT = 4;
			static constexpr unsigned int FC_BUS_COUNT = 2 * STRING_COUNT;

		private:
			vector<SimpleBTU*> vBTU;
			bool busFailed[FC_BUS_COUNT];// FC1 to FC8
			bool portModed[STRING_COUNT];

		public:
			SimpleShuttleBus();
			virtual ~SimpleShuttleBus();

			void ConnectTo( SimpleBTU* pBTU, unsigned short TermID );

			/** Fails or restores the flight-critical data bus FC n (1 to 8). */
			void SetBusFailed( unsigned int fcBus, bool failed );
			bool IsBusFailed( unsigned int fcBus ) const;
			/** Port moding of the string n (1 to 4): the buses of the string link the other MDM of the pair (secondary ports). */
			void SetPortMode( unsigned int stringNo, bool secondary );
			bool IsPortModed( unsigned int stringNo ) const;
			/** @return false if the terminal is an MDM FF or FA whose data bus (by the string and its port mode) has failed; true for any other terminal */
			bool IsReachable( unsigned short TermID ) const;

			void SendCommand( const SIMPLEBUS_COMMAND_WORD& cw, SIMPLEBUS_COMMANDDATA_WORD* cdw );
	};
}

#endif// SIMPLEBUS_H
