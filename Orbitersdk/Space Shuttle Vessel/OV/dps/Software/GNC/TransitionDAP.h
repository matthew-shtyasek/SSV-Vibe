/****************************************************************************
  This file is part of Space Shuttle Vessel

  Transition Digital Auto Pilot definition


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
2020/05/08   GLS
2020/06/20   GLS
2021/07/03   GLS
2021/08/23   GLS
2021/08/24   GLS
2021/12/30   GLS
2022/12/23   GLS
********************************************/
/****************************************************************************
  This file is part of Space Shuttle Ultra

  Transition Digital Auto Pilot definition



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
#ifndef _dps_TRANS_DAP_H_
#define _dps_TRANS_DAP_H_


#include "../SimpleGPCSoftware.h"
#include <discsignals.h>


using namespace discsignals;


namespace dps
{
	class SSME_Operations;

	class TransitionDAP:public SimpleGPCSoftware
	{
		private:
			SSME_Operations* pSSME_Operations;

			DiscOutPort ZTransCommand;
			DiscOutPort RotThrusterCommands[3];

			bool MinusZTranslation;
			double driftTime = -1.0;// mission I-load DRIFT_TIME [s]; negative means unknown
			double etSepDriftUntil = -1.0;// absolute simulation time, independent of physical ET release
			double etSepNextRotation = -1.0;// next ET separation DAP cycle
			bool etSepReleaseSeen = false;
			bool etSepDVComplete = false;// translation has stopped; MM104 still requires physical release

			double ETSepMinusZDV;
			double ETSepMinusZDT;

			// impulse of the shortest firing that is still being delivered (the same prediction as the orbit DAP)
			double rotPendingAccel[3] = {0.0, 0.0, 0.0};// [deg/s^2]
			double rotPendingTime[3] = {0.0, 0.0, 0.0};// [s]
			double rotOnTime[3] = {0.0, 0.0, 0.0};// [s]
			double lastLoggedCommand[3] = {0.0, 0.0, 0.0};// diagnostic only: last level emitted as an event
			void ClearRotationPrediction();
			void ResetETSepRotation( const char* reason );
		public:
			explicit TransitionDAP( SimpleGPCSystem* _gpc );
			~TransitionDAP( void );

			void OnPostStep( double simt, double simdt, double mjd ) override;

			void Realize( void ) override;

			bool OnMajorModeChange( unsigned int newMajorMode ) override;
			void ReadILOADs( const std::map<std::string,std::string>& ILOADs ) override;

			void MinusZTranslationCommand( double simt );
			void CancelETSepTranslation();

			void NullRates( double simdt );
	};
}


#endif// _dps_TRANS_DAP_H_
