/****************************************************************************
  This file is part of Space Shuttle Vessel

  Simple Multiplexer/Demultiplexer definition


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
2020/04/01   GLS
2020/05/10   GLS
2020/06/20   GLS
2020/07/11   GLS
2021/07/03   GLS
2021/08/24   GLS
2022/08/05   GLS
2022/09/29   GLS
2022/10/09   GLS
2022/11/15   GLS
********************************************/
/****************************************************************************
  This file is part of Space Shuttle Ultra

  Simple Multiplexer/Demultiplexer definition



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
#ifndef _SIMPLEMDM_H_
#define _SIMPLEMDM_H_


#include "../AtlantisSubsystem.h"
#include "SimpleBTU.h"
#include <discsignals.h>


namespace gnc
{
	class RadarAltimeter;
}

using namespace discsignals;


namespace dps
{


	class SimpleMDM:public AtlantisSubsystem, public SimpleBTU
	{
		protected:
			DiscInPort Power1;
			DiscInPort Power2;
			DiscInPort lostA, lostB, lostC;// the supply of the main bus of each power input is lost (EPS_MAIN_LOST; not set = supplied)
			bool hasBusC = false;// the second power input has a second main bus (the instrumentation MDMs OA1 and OA3)
			unsigned pathBuses[2] = {0, 0};// the main buses (bit 0 = A, 1 = B, 2 = C) that feed each power input
			double watts = 0.0;// [W] the power of the MDM when it runs (JSC-12561)

			/** Connects the two power inputs to the main buses (0 = A, 1 = B, 2 = C) that feed them; busC (-1 = none) is a second bus that feeds the second power input; w is the power of the MDM [W] */
			void ConnectSupply( int busA, int busB, int busC, double w );
			/** @return true if an MDM has power: a power input that is on (the switch or the breaker of the panel) and fed by a main bus that has its voltage (COM 2.6: two main buses, either one keeps it) */
			bool Powered( void ) const;
			/** @return true if the GPC can talk to the MDM: it is powered and its data bus has not failed (the MDMs FF and FA, by the string and its port mode) */
			bool Reachable( void ) const;

		public:
			SimpleMDM( AtlantisSubsystemDirector* _director, const string& _ident );
			virtual ~SimpleMDM();

			void Realize( void ) override;
			bool IsPowered( void ) const { return Powered(); }
			/** @return the power of the MDM when it runs [W]; it takes it from its two power inputs that are on and fed, half from each (the whole from one when the other is lost) */
			double PowerWatts( void ) const { return watts; }
			/** @return true if the power input (0, 1) is on: the switch or the breaker of the panel */
			bool InputOn( int input ) const { return (input == 0) ? Power1.IsSet() : Power2.IsSet(); }
			/** @return the main buses that feed the power input (0, 1): bit 0 = A, bit 1 = B, bit 2 = C */
			unsigned InputBuses( int input ) const { return pathBuses[input]; }

			void busCommand( const SIMPLEBUS_COMMAND_WORD& cw, SIMPLEBUS_COMMANDDATA_WORD* cdw ) override;
			void busRead( const SIMPLEBUS_COMMAND_WORD& cw, SIMPLEBUS_COMMANDDATA_WORD* cdw ) override;
			/** The answer of the MDM to the mode control "return the command word" (the GPC checks that the MDM answers: SimpleFCOS_IO::MDMReturnWord); an MDM without power does not answer. */
			void ReturnCommandWord( const SIMPLEBUS_COMMAND_WORD& cw );

			virtual void IOM_TAC( unsigned short task, unsigned int ch, unsigned short& data, gnc::RadarAltimeter* pRA );
			virtual void IOM_DIL( unsigned short task, unsigned int ch, unsigned short& data, DiscInPort dip[3][16] );
			virtual void IOM_DIH( unsigned short task, unsigned int ch, unsigned short& data, DiscInPort dip[3][16] );
			virtual void IOM_AIS( unsigned short task, unsigned int ch, unsigned short& data, DiscInPort dip[16] );
			virtual void IOM_DOL( unsigned short task, unsigned int ch, unsigned short& data, DiscOutPort dop[3][16] );
			virtual void IOM_DOH( unsigned short task, unsigned int ch, unsigned short& data, DiscOutPort dop[3][16] );
			virtual void IOM_AOD( unsigned short task, unsigned int ch, unsigned short& data, DiscOutPort dopHI[16], DiscOutPort dopLO[16] );
	};
}

#endif// _SIMPLEMDM_H_
