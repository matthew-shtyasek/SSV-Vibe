/****************************************************************************
  This file is part of Space Shuttle Vessel

  IDP subsystem definition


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
2020/03/20   GLS
2020/04/01   GLS
2020/05/08   GLS
2020/05/10   GLS
2020/06/12   GLS
2020/06/20   GLS
2021/01/19   GLS
2021/07/03   GLS
2021/07/31   GLS
2021/08/24   GLS
2021/10/23   GLS
2021/12/30   GLS
2022/07/24   GLS
2022/08/05   GLS
2022/09/15   GLS
2022/09/29   GLS
2022/10/02   GLS
2022/10/09   GLS
2022/10/11   GLS
2022/10/12   GLS
2022/10/21   GLS
2022/11/09   GLS
2025/12/27   indy91
********************************************/
/****************************************************************************
  This file is part of Space Shuttle Ultra

  IDP subsystem definition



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
#ifndef _IDP_H_
#define _IDP_H_


#include <vector>
#include "dps_defs.h"
#include "ChecklistCommand.h"
#include "../AtlantisSubsystem.h"
#include <DiscInPort.h>
#include <map>


namespace vc
{
	class MDU;
}


namespace dps
{
	class GPCHardware;
	class ADC;
	using discsignals::DiscInPort;

	using namespace std;

	class SimpleGPCSystem;
	class IO_Control;
	class SSME_Operations;
	class AscentDAP;
	class AerojetDAP;
	class Landing_SOP;
	class OMSBurnSoftware;
	class UniversalPointing;
	class Elevon_PFB_SOP;
	class Rudder_PFB_SOP;
	class Speedbrake_PFB_SOP;
	class BodyFlap_PFB_SOP;
	class DedicatedDisplay_SOP;

	inline constexpr char DEUATT_NORMAL = 0;
	inline constexpr char DEUATT_OVERBRIGHT = 1;
	inline constexpr char DEUATT_FLASHING = 2;
	inline constexpr char DEUATT_UNDERLINED = 4;
	inline constexpr char DEUATT_DASHED = 8;

	/**
	 * Used to set IDP SPEC/DISP to undefined (not set)
	 */
	inline constexpr unsigned short MODE_UNDEFINED = (unsigned short)-1;


	/**
	 * Implementation of the Integrated display processor. Each can deal with a infinite number of
	 * MDUs.
 	 */
	class IDP : public AtlantisSubsystem
	{
	private:
		unsigned short usIDPID;

		unsigned short usSPEC;
		unsigned short usDISP;
		char cScratchPadLine[64];
		short sScratchPadLength;
		bool syntaxerr;
		bool checklistCommandAccepted = false;
		checklistcommand::Journal checklistCommands;
		unsigned short usGPCDriver;
		unsigned short usSelectedFC;
		DiscInPort Power;// the switch IDP/CRT POWER (panels C2 and A12A2)
		DiscInPort mainLost;// the supply of the main bus of the IDP is lost (EPS_MAIN_LOST; not set = supplied)
		bool wasPowered = true;
		bool displayBusFailed = false;// CRT display bus failure on the link from this IDP to its displays
		DiscInPort KeybSelectA;// Left IDP/CRT Sel
		DiscInPort KeybSelectB;// Right IDP/CRT Sel
		DiscInPort MajorFuncGNC;
		DiscInPort MajorFuncPL;

		SimpleGPCSystem* pGPC1 = nullptr;
		SimpleGPCSystem* pGPC2 = nullptr;
		SimpleGPCSystem* pGPC5 = nullptr;// BFS GPC 5 software instance (found in Realize when present)
		GPCHardware* pGPHW = nullptr;
		DiscInPort bfcCrtOn, bfcSel31, bfcSel12;// panel C3 BFC CRT DISPLAY (ON), SELECT 3+1 and SELECT 1+2 (BFCCRT lines 0..2)
		IO_Control* pIO_Control;
		SSME_Operations* pSSME_Operations;
		AscentDAP* pAscentDAP;
		AerojetDAP* pAerojetDAP;
		Landing_SOP* pLanding_SOP;
		OMSBurnSoftware* pOMSBurnSoftware;
		UniversalPointing* pUniversalPointing;
		DedicatedDisplay_SOP* pDedicatedDisplay_SOP;
		void* DrivSwRaw( const char* name, void* fallback ) const;// software of the GPC that drives this IDP (GPC 5 for BFS-owned IDP), never hardcoded GPC 1 when BFS drives
		IO_Control* SwIOControl() const {return static_cast<IO_Control*>( DrivSwRaw( "IO_Control", pIO_Control ) );}
		SSME_Operations* SwSSMESop() const {return static_cast<SSME_Operations*>( DrivSwRaw( "SSME_Operations", pSSME_Operations ) );}
		AscentDAP* SwAscentDAP() const {return static_cast<AscentDAP*>( DrivSwRaw( "AscentDAP", pAscentDAP ) );}
		AerojetDAP* SwAerojetDAP() const {return static_cast<AerojetDAP*>( DrivSwRaw( "AerojetDAP", pAerojetDAP ) );}
		Landing_SOP* SwLandingSop() const {return static_cast<Landing_SOP*>( DrivSwRaw( "Landing_SOP", pLanding_SOP ) );}
		OMSBurnSoftware* SwOMSBurn() const {return static_cast<OMSBurnSoftware*>( DrivSwRaw( "OMSBurnSoftware", pOMSBurnSoftware ) );}
		UniversalPointing* SwUnivPointing() const {return static_cast<UniversalPointing*>( DrivSwRaw( "UniversalPointing", pUniversalPointing ) );}

		ADC* pADC1;
		ADC* pADC2;


		void AppendScratchPadLine(char cKey);
		void ClearScratchPadLine();
		void DelFromScratchPadLine();

	protected:
		virtual void OnMMChange(unsigned short usNewMM);
		virtual void OnSysSummary();
		virtual void OnFaultSummary( void );
		virtual void OnMsgReset();
		virtual void OnAck();
		virtual void OnClear();
		virtual void OnExec();
		virtual void OnPro();
		virtual void OnResume();

	public:
		IDP( AtlantisSubsystemDirector* _director, const string& _ident, unsigned short _usIDPID );
		virtual ~IDP();
		void Realize() override;
		void RefreshGncSoftwareBindings();
		void OnPreStep( double simt, double simdt, double mjd ) override;
		void ConnectToMDU(vc::MDU* pMDU, bool bPrimary = true);
		/** @return true if the IDP has power: its switch IDP/CRT POWER is on and its main bus has its voltage (IDP 1: main A, 2: B, 3 and 4: C; DPS Workbook USA005350, 2.5.2). Without power it
		 * takes no keyboard entries and its CRT is dark; the software of the IDP is in its memory that keeps it (3.7.1), the displays and the scratch pad start again when the power returns. */
		bool IsPowered( void ) const;
		/** CRT display bus failure injection (link IDP -> displays): OnPaint shows the X cross; power and keyboard selection unchanged. */
		void SetDisplayBusFailed( bool failed ) {displayBusFailed = failed;}
		bool DisplayBusFailed( void ) const {return displayBusFailed;}
		unsigned short GetIDPID() const;
		unsigned short GetSpec() const;
		unsigned short GetDisp() const;
		/** The GPC software currently driving this IDP (PASS GNC/SM, or BFS GPC 5 for BFC-assigned IDPs). */
		SimpleGPCSystem* GetGPC( void ) const;
		bool IsKeyboardSelected( unsigned short usKeyboardID ) const;
		virtual MAJORFUNCTION GetMajfunc() const;
		virtual const char* GetScratchPadLineString() const;
		virtual const char* GetScratchPadLineString_B( void ) const;
		virtual const char* GetScratchPadLineScan() const;
		virtual int GetFlashingEntry( void ) const;
		void PrintScratchPadLine( vc::MDU* pMDU ) const;
		void PrintFaultMessageLine( vc::MDU* pMDU ) const;

		virtual bool PutKey(unsigned short usKeyboardID, char cKey);
		const checklistcommand::Journal& GetChecklistCommands() const { return checklistCommands; }
		int GetChecklistMajorMode() const;
		int GetChecklistDisplay() const { return GetDisp() == MODE_UNDEFINED ? GetSpec() : GetDisp(); }
		void SetSpec(unsigned short spec);
		void SetDisp(unsigned short disp);
		void OnSaveState(FILEHANDLE scn) const override;
		bool OnParseLine(const char* line) override;
		bool SingleParamParseLine() const override {return true;};

		bool IsCompleteLine() const;

		/**
		 * Returns active keyboards:
		 * 0 none
		 * 1 CDR
		 * 2 PLT
		 * 3 CDR & PLT
		 */
		int GetActiveKeyboard( void ) const;

		virtual bool OnPaint(vc::MDU* pMDU);

		int GetADIAttitude( void );
		/** Attitude angles of the ADI in the inertial reference (the same as the UNIV PTG display), degrees; false if they are not available */
		bool GetADIAttitudeAngles( int reference, double& roll, double& pitch, double& yaw );
		/** ATT REF pushbutton: the current attitude is the reference of the position REF of the ADI */
		void SetADIReference( void );
		int GetADIError( void );
		int GetADIRate( void );
		bool GetMECOConfirmedFlag( void ) const;
		bool GetAutoThrottleState( void ) const;
		VECTOR3 GetAttitudeErrors_AscentDAP( void ) const;
		VECTOR3 GetAttitudeErrors_AerojetDAP( void ) const;
		VECTOR3 GetRates( void ) const;
		VECTOR3 GetAttitudeCommandErrors( void ) const;
		bool GetAutoPitchState( void ) const;
		bool GetAutoRollYawState( void ) const;
		bool GetAutoSpeedbrakeState( void ) const;
		bool GetAerosurfacePositions( double& LOB, double& LIB, double& RIB, double& ROB, double& Aileron, double& Rudder, double& BodyFlap, double& SpeedBrake_Pos, double& SpeedBrake_Cmd ) const;
		bool GetOMSdata( unsigned short& PC_L, unsigned short& PC_R, unsigned short& He_L, unsigned short& He_R, unsigned short& N2_L, unsigned short& N2_R ) const;
		bool GetMPSdata( unsigned short& PC_C, unsigned short& PC_L, unsigned short& PC_R, unsigned short& HeTk_C, unsigned short& HeTk_L, unsigned short& HeTk_R, unsigned short& HeTk_Pneu, unsigned short& HeReg_C, unsigned short& HeReg_L, unsigned short& HeReg_R, unsigned short& HeReg_Pneu, unsigned short& LH2_Manif, unsigned short& LO2_Manif ) const;
		bool GetAPUdata( unsigned short& FuQty_1, unsigned short& FuQty_2, unsigned short& FuQty_3, unsigned short& Fu_Press_1, unsigned short& Fu_Press_2, unsigned short& Fu_Press_3, unsigned short& H2OQty_1, unsigned short& H2OQty_2, unsigned short& H2OQty_3, unsigned short& OilIn_1, unsigned short& OilIn_2, unsigned short& OilIn_3 ) const;
		bool GetHYDdata( unsigned short& Qty_1, unsigned short& Qty_2, unsigned short& Qty_3, unsigned short& Press_1, unsigned short& Press_2, unsigned short& Press_3 ) const;
		bool GetWOW( void ) const;
		double GetNZError( void ) const;
		bool GetPrefinalState( void ) const;
		double GetYRunwayPositionError( void ) const;
		bool GetOnHACState( void ) const;
		double GetHACRadialError( void ) const;
		double GetTimeToHAC( void ) const;
		double GetdeltaAZ( void ) const;
		void GetSelectedRunway( char* rw ) const;
		bool GetApproachAndLandState( void ) const;
		double GetVacc( void ) const;
		double GetHTA( void ) const;
		double GetGlideSlopeDistance( void ) const;
		double GetNZ( void ) const;
		double GetdeltaAZLimit( void ) const;
		double GetSelectedRunwayHeading( void ) const;
		double GetTargetHeading( void ) const;
		bool GetFCSmode( void ) const;
		double GetAltitude( void ) const;
		double GetAltitudeRate( void ) const;
		double GetVrel( void ) const;
		double GetSelectedRunwayRange( void ) const;
		double GetHACCRange( void ) const;
		double GetPrimaryBearing( void ) const;
		char GetPrimaryBearingType( void ) const;
		double GetSecondaryBearing( void ) const;
		char GetSecondaryBearingType( void ) const;
		double GetCourseDeviation( void ) const;
		double GetCourseDeviationScale( void ) const;
		double GetGlideSlopeDeviation( void ) const;
		double GetGlideSlopeDeviationScale( void ) const;
		bool GetGSFlag( void ) const;
		double GetCrossTrack( void ) const;
		double GetDeltaInclination( void ) const;
	};
}

#endif// _IDP_H_
