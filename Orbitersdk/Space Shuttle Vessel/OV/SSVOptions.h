/****************************************************************************
  This file is part of Space Shuttle Vessel

  SSV Options definition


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
2020/05/01   GLS
2020/06/20   GLS
2020/06/21   GLS
2021/07/03   GLS
2021/08/24   GLS
2022/08/05   GLS
2022/10/06   GLS
2022/10/07   GLS
2023/02/08   GLS
2026/02/22   GLS
********************************************/
#ifndef SSV_OPTIONS
#define SSV_OPTIONS


#include <OrbiterAPI.h>
#include <string>
#include "ParameterValues.h"
#include "SettingsModel.h"


/**
 * Options of the vessel. The values come from Config\Vessels\SSV_OV.cfg, and then from the file of the user settings (Config\SSV\Settings.cfg, that
 * the settings MFD writes), which has the same format and only needs the options that differ. The table of the options is in SettingsModel.h.
 */
class SSVOptions
{
	private:
		double values[settings::COUNT];
		bool stepProfile = false;

		static constexpr const char* USER_FILE = "SSV\\Settings.cfg";// in the folder Config
		// the file that the versions up to 1.17-dev.4 wrote by mistake (the backslash was not escaped): read if there is no file yet
		static constexpr const char* OLD_USER_FILE = "SSVSettings.cfg";

		void ReadItems( FILEHANDLE cfg )
		{
			bool profile = stepProfile;
			if (oapiReadItem_bool( cfg, const_cast<char*>("StepProfile"), profile )) stepProfile = profile;
			for (int i = 0; i < settings::COUNT; i++)
			{
				const settings::Item& it = settings::ITEMS[i];
				if (it.kind == settings::KIND_BOOL)
				{
					bool b = (values[i] != 0.0);
					if (oapiReadItem_bool( cfg, const_cast<char*>(it.key), b )) values[i] = b ? 1.0 : 0.0;
				}
				else if ((it.kind == settings::KIND_INT) || (it.kind == settings::KIND_CHOICE))
				{
					int n = (int)values[i];
					if (oapiReadItem_int( cfg, const_cast<char*>(it.key), n )) values[i] = settings::Clamp( i, n );
				}
				else
				{
					double d = values[i];
					if (oapiReadItem_float( cfg, const_cast<char*>(it.key), d )) values[i] = settings::Clamp( i, d );
				}
			}
		}

	public:
		SSVOptions(void)
		{
			for (int i = 0; i < settings::COUNT; i++) values[i] = settings::ITEMS[i].def;
		}

		virtual ~SSVOptions( void )
		{
		}

		/** Reads the options of the configuration file of the vessel class. */
		void Parse( FILEHANDLE cfg )
		{
			ReadItems( cfg );
			return;
		}

		/** Reads the settings of the user (the options that are there replace the ones of the class). */
		void LoadUser( void )
		{
			FILEHANDLE f = oapiOpenFile( USER_FILE, FILE_IN_ZEROONFAIL, CONFIG );
			if (f == 0)
			{
				f = oapiOpenFile( OLD_USER_FILE, FILE_IN_ZEROONFAIL, CONFIG );
				if (f == 0) return;
				oapiWriteLogV( "(SSV_OV) [INFO] Settings: read from Config\\%s (the file of the older versions); the settings MFD saves them to Config\\%s", OLD_USER_FILE, USER_FILE );
			}
			ReadItems( f );
			oapiCloseFile( f, FILE_IN_ZEROONFAIL );
			return;
		}

		/**
		 * Writes the settings of the user.
		 * @return false if the file could not be written
		 */
		bool SaveUser( void ) const
		{
			FILEHANDLE f = oapiOpenFile( USER_FILE, FILE_OUT, CONFIG );
			if (f == 0) return false;
			oapiWriteLine( f, "; User settings of the vessel SSV_OV (written by the settings MFD). The options of Config\\Vessels\\SSV_OV.cfg are replaced by these." );
			for (int i = 0; i < settings::COUNT; i++)
			{
				const settings::Item& it = settings::ITEMS[i];
				if (it.kind == settings::KIND_BOOL) oapiWriteItem_bool( f, const_cast<char*>(it.key), values[i] != 0.0 );
				else if ((it.kind == settings::KIND_INT) || (it.kind == settings::KIND_CHOICE)) oapiWriteItem_int( f, const_cast<char*>(it.key), (int)values[i] );
				else oapiWriteItem_float( f, const_cast<char*>(it.key), values[i] );
			}
			oapiWriteItem_bool( f, const_cast<char*>("StepProfile"), stepProfile );
			oapiCloseFile( f, FILE_OUT );
			return true;
		}

		/** @return the value of an option (a boolean is 0 or 1) */
		double Get( int i ) const
		{
			return values[i];
		}

		/** Sets the value of an option (limited to its range). */
		void Set( int i, double v )
		{
			values[i] = settings::Clamp( i, v );
		}

		/** @return true if the data of the DAP are saved to the folder of the flight logs (see FlightLog.h) */
		bool FlightDataLog( void ) const
		{
			return values[settings::FLIGHT_DATA_LOG] != 0.0;
		}

		bool StepProfile( void ) const { return stepProfile; }

		/** @return true if the report of the run is made when the scenario is left (needs the flight data log) */
		bool FlightReportOnExit( void ) const
		{
			return values[settings::FLIGHT_REPORT_ON_EXIT] != 0.0;
		}

		/** @return true if the report of the run is also made as a pdf (Edge prints it, it loads the PC for tens of seconds) */
		bool FlightReportPdf( void ) const
		{
			return values[settings::FLIGHT_REPORT_PDF] != 0.0;
		}

		bool EIUDataRecorder( void ) const
		{
			return values[settings::EIU_DATA_RECORDER] != 0.0;
		}

		unsigned short PositionLabelTime( void ) const
		{
			return static_cast<unsigned short>(values[settings::POSITION_LABEL_TIME]);
		}

		bool AutoActionLandingGear( void ) const
		{
			return values[settings::AUTO_ACTION_LANDING_GEAR] != 0.0;
		}

		bool AutoActionDragChute( void ) const
		{
			return values[settings::AUTO_ACTION_DRAG_CHUTE] != 0.0;
		}

		double RHCRate( void ) const
		{
			return values[settings::ITEM_RHC_RATE];
		}

		double RPTARate( void ) const
		{
			return values[settings::ITEM_RPTA_RATE];
		}

		double BrakeRate( void ) const
		{
			return values[settings::ITEM_BRAKE_RATE];
		}

		bool Alarm1x( void ) const
		{
			return values[settings::ALARM_1X] != 0.0;
		}

		bool RMSPayloadMassEffect( void ) const
		{
			return values[settings::RMS_PAYLOAD_MASS_EFFECT] != 0.0;
		}

		bool RMSJointInertia( void ) const
		{
			return values[settings::RMS_JOINT_INERTIA] != 0.0;
		}

		bool RMSReaction( void ) const
		{
			return values[settings::RMS_REACTION] != 0.0;
		}

		bool RMSCenterOfMass( void ) const
		{
			return values[settings::RMS_CENTER_OF_MASS] != 0.0;
		}

		bool RMSInertia( void ) const
		{
			return values[settings::RMS_INERTIA] != 0.0;
		}

		bool RMSViaGPC( void ) const
		{
			return values[settings::RMS_VIA_GPC] != 0.0;
		}

		bool CabinLighting( void ) const
		{
			return values[settings::CABIN_LIGHTING] != 0.0;
		}

		bool VCFreeMove( void ) const
		{
			return values[settings::VC_FREE_MOVE] != 0.0;
		}

		/** @return the index of the key of the free movement of the head (settings::FREE_MOVE_KEYS) */
		int VCFreeMoveKey( void ) const
		{
			return (int)values[settings::VC_FREE_MOVE_KEY];
		}

		/** @return the index of the toggle combination of the kneeboard position adjustment (settings::FDF_ADJUST_KEYS) */
		int FdfAdjustKey( void ) const
		{
			return (int)values[settings::FDF_ADJUST_KEY];
		}

		bool HydraulicThermal( void ) const
		{
			return values[settings::HYDRAULIC_THERMAL] != 0.0;
		}

		/** @return time acceleration from which the orbit DAP holds the attitude on rails (0: never) */
		double RCSRailsAbove( void ) const
		{
			const int i = static_cast<int>(values[settings::RCS_RAILS_ABOVE] + 0.5);
			return ((i >= 0) && (i < settings::RCS_RAILS_COUNT)) ? settings::RCS_RAILS_ACC[i] : 0.0;
		}

		/** @return self illumination of the panels when the lamps of the cabin are off [0, 1] (1 = as in the meshes) */
		double PanelGlow( void ) const
		{
			const double v = values[settings::PANEL_GLOW];
			return (v < 0.0) ? 0.0 : ((v > 1.0) ? 1.0 : v);
		}

		/** @return option of the middeck floodlights: 0 = off, 1 = half, 2 = all */
		int MiddeckLights( void ) const
		{
			return static_cast<int>(values[settings::MIDDECK_LIGHTS] + 0.5);
		}

		/** @return rate of the random failures of each boiler [1/hour], 0 if off */
		double HydraulicFailureRate( void ) const
		{
			const int i = static_cast<int>(values[settings::HYDRAULIC_RANDOM_FAILURES] + 0.5);
			return ((i >= 0) && (i < settings::HYD_FAILURE_RATE_COUNT)) ? settings::HYD_FAILURE_RATES[i] : 0.0;
		}

		/** @return kind of the error of the target vector that the ground uploads: 0 none, 1 late years, 2 early years (RelNavFilter.h) */
		int RelNavTargetError( void ) const
		{
			const int i = static_cast<int>(values[settings::REL_NAV_TARGET_ERROR] + 0.5);
			return ((i >= 0) && (i < settings::REL_ERROR_COUNT)) ? i : 0;
		}

		/** @return rate of the random failures of each joint of the arm [1/hour of motion], 0 if off */
		double RMSRandomFailureRate( void ) const
		{
			const int i = static_cast<int>(values[settings::RMS_RANDOM_FAILURES] + 0.5);
			return ((i >= 0) && (i < settings::HYD_FAILURE_RATE_COUNT)) ? settings::HYD_FAILURE_RATES[i] : 0.0;
		}

		/** @return rate of the random fire of each APU [1/hour of running in the air], 0 if off */
		double APURandomFireRate( void ) const
		{
			const int i = static_cast<int>(values[settings::APU_RANDOM_FIRE] + 0.5);
			return ((i >= 0) && (i < settings::HYD_FAILURE_RATE_COUNT)) ? settings::HYD_FAILURE_RATES[i] : 0.0;
		}

		/** @return true if the hydraulic parts of the vehicle have tolerances (fixed for the vehicle) */
		bool HydraulicTolerances( void ) const
		{
			return values[settings::HYDRAULIC_TOLERANCES] != 0.0;
		}

		/** @return true if the hydraulic parts have noise of each use */
		bool HydraulicNoise( void ) const
		{
			return values[settings::HYDRAULIC_NOISE] != 0.0;
		}

		/** @return true if the jets of the RCS have tolerances (fixed for the vehicle) */
		bool RCSTolerances( void ) const
		{
			return values[settings::RCS_TOLERANCES] != 0.0;
		}

		/** @return true if the jets of the RCS have noise of each firing */
		bool RCSNoise( void ) const
		{
			return values[settings::RCS_NOISE] != 0.0;
		}

		/** @return true if the parts of the electrical power system have tolerances (fixed for the vehicle) */
		bool EPSTolerances( void ) const
		{
			return values[settings::EPS_TOLERANCES] != 0.0;
		}

		/** @return rate of the random failures of each running fuel cell [1/hour], 0 if off */
		double EPSRandomFailureRate( void ) const
		{
			const int i = static_cast<int>(values[settings::EPS_RANDOM_FAILURES] + 0.5);
			return ((i >= 0) && (i < settings::HYD_FAILURE_RATE_COUNT)) ? settings::HYD_FAILURE_RATES[i] : 0.0;
		}

		/** @return scale of all the dispersions (tolerances and noise), 1 = the estimated real values */
		double ToleranceScale( void ) const
		{
			const double v = values[settings::TOLERANCE_SCALE];
			return (v < 0.0) ? 0.0 : v;
		}
};

#endif// SSV_OPTIONS
