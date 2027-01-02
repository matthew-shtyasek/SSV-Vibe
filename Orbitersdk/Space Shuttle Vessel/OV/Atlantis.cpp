/******* SSV File Modification Notice *******
Date         Developer
2020/03/20   GLS
2020/03/21   GLS
2020/03/24   GLS
2020/03/25   GLS
2020/03/26   GLS
2020/03/28   GLS
2020/03/29   GLS
2020/04/01   GLS
2020/04/02   GLS
2020/04/03   GLS
2020/04/06   GLS
2020/04/07   GLS
2020/04/08   GLS
2020/04/10   GLS
2020/04/14   GLS
2020/04/15   GLS
2020/04/16   GLS
2020/04/20   GLS
2020/04/21   GLS
2020/04/22   GLS
2020/04/23   GLS
2020/04/28   GLS
2020/05/01   GLS
2020/05/05   GLS
2020/05/06   GLS
2020/05/07   GLS
2020/05/08   GLS
2020/05/09   GLS
2020/05/10   GLS
2020/05/14   GLS
2020/05/17   GLS
2020/05/23   GLS
2020/05/24   GLS
2020/05/25   GLS
2020/05/28   GLS
2020/05/29   GLS
2020/05/31   GLS
2020/06/01   GLS
2020/06/12   GLS
2020/06/14   GLS
2020/06/20   GLS
2020/06/21   GLS
2020/06/23   GLS
2020/06/28   GLS
2020/07/03   GLS
2020/07/08   GLS
2020/07/10   GLS
2020/07/11   GLS
2020/07/26   GLS
2020/07/30   GLS
2020/08/10   GLS
2020/08/11   GLS
2020/08/16   GLS
2020/08/19   GLS
2020/08/22   GLS
2020/08/24   GLS
2020/08/25   GLS
2020/08/30   GLS
2020/08/31   GLS
2020/09/02   GLS
2020/09/04   GLS
2020/09/07   GLS
2020/09/12   GLS
2020/09/15   GLS
2020/09/29   GLS
2020/10/03   GLS
2020/10/05   GLS
2020/10/06   GLS
2020/10/07   GLS
2020/10/10   GLS
2020/10/11   GLS
2020/11/10   GLS
2021/01/11   GLS
2021/02/15   GLS
2021/02/16   GLS
2021/02/28   GLS
2021/03/18   GLS
2021/03/19   GLS
2021/03/20   GLS
2021/03/21   GLS
2021/04/06   GLS
2021/04/07   GLS
2021/04/17   GLS
2021/05/21   GLS
2021/05/30   GLS
2021/05/31   GLS
2021/06/01   GLS
2021/06/03   GLS
2021/06/06   GLS
2021/06/07   GLS
2021/06/09   GLS
2021/06/11   GLS
2021/06/13   GLS
2021/06/15   GLS
2021/06/16   GLS
2021/06/18   GLS
2021/06/19   GLS
2021/06/20   GLS
2021/06/23   GLS
2021/06/28   GLS
2021/06/29   GLS
2021/07/01   GLS
2021/07/02   GLS
2021/07/31   GLS
2021/08/03   GLS
2021/08/07   GLS
2021/08/08   GLS
2021/08/13   GLS
2021/08/24   GLS
2021/09/13   GLS
2021/09/20   GLS
2021/10/09   GLS
2021/10/23   GLS
2021/11/13   GLS
2021/11/27   GLS
2021/12/05   GLS
2021/12/23   GLS
2021/12/27   GLS
2021/12/29   GLS
2021/12/30   GLS
2022/01/01   GLS
2022/01/10   GLS
2022/01/15   GLS
2022/01/19   GLS
2022/01/23   GLS
2022/02/05   GLS
2022/02/07   GLS
2022/02/16   GLS
2022/02/17   GLS
2022/02/19   GLS
2022/03/21   GLS
2022/03/24   GLS
2022/03/25   GLS
2022/03/26   GLS
2022/03/29   GLS
2022/03/31   GLS
2022/04/05   GLS
2022/04/17   GLS
2022/04/21   GLS
2022/04/26   GLS
2022/04/27   GLS
2022/05/13   GLS
2022/05/21   GLS
2022/05/29   GLS
2022/06/16   GLS
2022/06/19   GLS
2022/06/24   GLS
2022/07/17   GLS
2022/07/18   GLS
2022/08/05   GLS
2022/08/08   GLS
2022/08/10   GLS
2022/08/20   GLS
2022/08/27   GLS
2022/09/06   GLS
2022/09/18   GLS
2022/09/29   GLS
2022/10/05   GLS
2022/10/06   GLS
2022/10/07   GLS
2022/10/09   GLS
2022/10/21   GLS
2022/10/29   GLS
2022/11/07   GLS
2022/11/09   GLS
2022/11/14   GLS
2022/11/17   GLS
2022/12/23   GLS
2023/02/02   GLS
2023/02/05   GLS
2023/02/08   GLS
2023/02/12   GLS
2023/02/13   GLS
2023/02/15   GLS
2023/02/19   GLS
2023/03/26   GLS
2023/05/14   GLS
2023/07/09   GLS
2024/02/02   GLS
2024/02/18   GLS
2024/02/19   GLS
2024/12/30   GLS
2025/01/23   GLS
2025/05/19   GLS
********************************************/
// ==============================================================
//                 ORBITER MODULE: Atlantis
//                  Part of the ORBITER SDK
//          Copyright (C) 2001-2003 Martin Schweiger
//                   All rights reserved
//
// Atlantis.cpp
// Reference implementation of Atlantis (Space Shuttle) vessel
// class module
//
// RMS, grappling and MMU capabilities by Robert Conley
// ==============================================================

#define STRICT 1
#define ORBITER_MODULE
#include "Atlantis.h"
#include "vc/FdfBookRack.h"
#include "vc/FdfBookMap.h"
#include "FlightDataDiag.h"
#include "FlightAcceptance.h"
#include "../SRB/SRB.h"
#include "../ET/ET.h"
#include "CRT.h"
#include "ParameterValues.h"
#include "AerodynamicData.h"
#include "../CommonDefs.h"
#include "SSVOptions.h"
#include "LaunchRecord.h"
#include "RCSMath.h"
#include "ETSepTelemetry.h"
#include "Atlantis_vc_defs.h"
#include "../SSVSound.h"
#include "meshres.h"
#include "meshres_vc.h"
#include "meshres_vcext.h"
#include "resource.h"
#include "AtlantisSubsystemDirector.h"
#include "dps/IDP.h"
#include <SSV_ExternalAPI.h>
#include "dps/ADC.h"
#include "dps/MasterTimingUnit.h"
#include "dps/SimpleGPCSystem.h"
#include "dps/GPCHardware.h"
#include "dps/SimpleShuttleBus.h"
#include "dps/SimpleMDM_FF1.h"
#include "dps/SimpleMDM_FF2.h"
#include "dps/SimpleMDM_FF3.h"
#include "dps/SimpleMDM_FF4.h"
#include "dps/SimpleMDM_FA1.h"
#include "dps/SimpleMDM_FA2.h"
#include "dps/SimpleMDM_FA3.h"
#include "dps/SimpleMDM_FA4.h"
#include "dps/SimpleMDM_PF1.h"
#include "dps/SimpleMDM_PF2.h"
#include "dps/SimpleMDM_OF1.h"
#include "dps/SimpleMDM_OF2.h"
#include "dps/SimpleMDM_OF3.h"
#include "dps/SimpleMDM_OF4.h"
#include "dps/SimpleMDM_OA1.h"
#include "dps/SimpleMDM_OA2.h"
#include "dps/SimpleMDM_OA3.h"
#include "dps/Software/GNC/SSME_SOP.h"
#include "dps/Software/GNC/MPS_ATVC_CMD_SOP.h"
#include "dps/Software/GNC/RSLS.h"
#include "dps/Software/COMPOOL.h"
#include "eva_docking/ODS.h"
#include "eva_docking/TunnelAdapterAssembly.h"
#include "eva_docking/IntAirlock.h"
#include "AirDataProbes.h"
#include "ETUmbilicalDoors.h"
#include "WSB.h"
#include "MPC1.h"
#include "MPC2.h"
#include "MPC3.h"
#include "FMC1.h"
#include "FMC2.h"
#include "FMC3.h"
#include "MMC1.h"
#include "MMC2.h"
#include "MMC3.h"
#include "MMC4.h"
#include "AMC1.h"
#include "AMC2.h"
#include "AMC3.h"
#include "ActiveLatchGroup.h"
#include "RMS.h"
#include "RMSDetached.h"
#include <limits>
#include "HandControllers.h"
#include "ControllerMath.h"
#include "vc/BasicSwitch.h"
#include "vc/BasicRotarySwitch.h"
#include "vc/StandardSwitch.h"
#include "Payload_MPM.h"
#include "ASE_IUS.h"
#include "CISS.h"
#include "PayloadBay.h"
#include "LandingGear.h"
#include "AeroSurfaces.h"
#include "mps/SSME.h"
#include "mps/SSME_BLOCK_II.h"
#include "mps/EIU.h"
#include "mps/HeliumSystem.h"
#include "mps/MPS.h"
#include "oms/OMS.h"
#include "oms/OMS_TVC.h"
#include "vc/PanelA7A3_ISS.h"
#include "vc/PanelA7A3_SPDS.h"
#include "vc/PanelA8A3.h"
#include "vc/PanelF2.h"
#include "vc/PanelF3.h"
#include "vc/PanelF4.h"
#include "vc/PanelF6.h"
#include "vc/PanelF7.h"
#include "vc/PanelF8.h"
#include "vc/PanelF9.h"
#include "vc/PanelO1.h"
#include "vc/PanelO2.h"
#include "vc/PanelO3.h"
#include "vc/PanelO5.h"
#include "vc/PanelO6.h"
#include "vc/PanelO7.h"
#include "vc/PanelO8.h"
#include "vc/PanelO9.h"
#include "vc/PanelO13.h"
#include "vc/PanelO14.h"
#include "vc/PanelO15.h"
#include "vc/PanelO16.h"
#include "vc/PanelO17.h"
#include "vc/PanelA1U.h"
#include "vc/PanelA1L.h"
#include "vc/PanelA1R.h"
#include "vc/PanelA2.h"
#include "vc/PanelA3.h"
#include "vc/PanelA4.h"
#include "vc/PanelA6U.h"
#include "vc/PanelA8A1.h"
#include "vc/PanelA14.h"
#include "vc/PanelA11_102.h"
#include "vc/PanelA11_099_103_104.h"
#include "vc/PanelA11_104_EDO.h"
#include "vc/PanelA11_105.h"
#include "vc/PanelA12.h"
#include "vc/PanelA13.h"
#include "vc/PanelA13_102.h"
#include "vc/PanelA15.h"
#include "vc/PanelA15_EDO.h"
#include "vc/PanelA8A2.h"
#include "vc/PanelA7U.h"
#include "vc/PanelR1.h"
#include "vc/PanelR2.h"
#include "vc/PanelR4.h"
#include "vc/PanelR10.h"
#include "vc/PanelA12A1.h"
#include "vc/PanelA12A2.h"
#include "vc/PanelR13U.h"
#include "vc/PanelR13L.h"
#include "vc/PanelR14.h"
#include "vc/AftMDU.h"
#include "vc/PanelC2.h"
#include "vc/PanelC3.h"
#include "vc/PanelL1.h"
#include "vc/PanelL2.h"
#include "vc/PanelL4.h"
#include "vc/PanelL9.h"
#include "vc/PanelL10_IUS.h"
#include "vc/PanelL12U_IUS.h"
#include "vc/PanelL12U_Centaur.h"
#include "vc/MDU.h"
#include "vc/vc_defs.h"
#include "comm/GCIL.h"
#include "comm/DeployedAssembly.h"
#include "comm/ElectronicsAssembly1.h"
#include "comm/ElectronicsAssembly2.h"
#include "MasterEventsController.h"
#include "gnc/RA.h"
#include "gnc/ATVC.h"
#include "MPS_TVC.h"
#include "DragChute.h"
#include "eps/PRSD.h"
#include "eps/PowerSystem.h"
#include "AnnunciatorControlAssembly.h"
#include "VideoControlUnit.h"
#include "DDU.h"
#include "HUD.h"
#include "APU.h"
#include "RCSFeed.h"
#include "CabinLighting.h"
#include "SettingsMFD.h"
#include "FreeMoveMath.h"
#include "RMSMath.h"
#include "MassProps.h"
#include "vc/AtlantisPanel.h"
#include "RHC.h"
#include "THC.h"
#include "RPTA.h"
#include "SBTC.h"
#include "PrimaryCautionWarning.h"
#include "StarTrackerDoors.h"
#include "VentDoors.h"
#include "SPDS.h"
#include "../T0UmbilicalReference.h"
#include "mission/Mission.h"
#include "MissionFileManagement.h"
#include "VCAI.h"
#include "checklist/ChecklistController.h"
#include "checklist/ChecklistMFD.h"
#include <MathSSV.h>
#include <cmath>
#include <UtilsSSV.h>
#include <cassert>
#include <gcCoreAPI.h>
#include <EngConst.h>
#include <stdio.h>
#include <fstream>

//#include <Stopwatch.h>


#define LOADBMP(id) (LoadBitmap (g_Param.hDLL, MAKEINTRESOURCE (id)))

// ==============================================================
// Global (class-wide) parameters

GDIParams g_Param;

#if _DEBUG
std::ofstream animlog;
#endif// _DEBUG

inline void BeginLoggingAnims(void)
{
#if _DEBUG
	animlog.open("SSVAnimation.log");
	animlog << "ANIMATION LOG" << std::endl;
#endif// _DEBUG
}

inline void LogAnim(const std::string& name, UINT anim)
{
#if _DEBUG
	animlog << name << "\t" << std::dec << anim << " ( 0x" << std::hex << anim << ")" << std::endl;
#endif// _DEBUG
}

inline void EndLoggingAnims(void)
{
#if _DEBUG
	animlog.close();
#endif// _DEBUG
}


inline void ssuAssert(bool expression, const char* context)
{
	static char buf[200];
	if (!expression)
	{
		sprintf_s(buf, 200, "(SSV_OV) [ERROR] assertion failed : %s", context);
		oapiWriteLog(buf);
	}

}


static bool HeadlessAcceptance()
{
	char headless[2] = {};
	return GetEnvironmentVariableA( "SSV_ACCEPTANCE_HEADLESS", headless, sizeof( headless ) ) == 1 && headless[0] == '1' &&
		GetEnvironmentVariableA( "SSV_ACCEPTANCE_PLAN", NULL, 0 ) > 0 && !GetModuleHandleA( "D3D9Client.dll" ) && !GetModuleHandleA( "D3D7Client.dll" );
}

DLLCLBK void InitModule( HINSTANCE hModule )
{
	try
	{
		g_Param.hDLL = hModule;

		// initialize aerodynamic lookup tables
		oapiWriteLog( "(SSV_OV) [INFO] Loading aerodynamic lookup tables..." );
		LoadAerodynamicData();

		oapiWriteLog( "(SSV_OV) [INFO] Loading bitmaps..." );
		g_Param.deu_characters = LOADBMP(IDB_DEUCHARACTERS);
		HDC Temp1DC = CreateDC( "DISPLAY", NULL, NULL, NULL );
		g_Param.DeuCharBitmapDC = CreateCompatibleDC( Temp1DC );
		SelectObject( g_Param.DeuCharBitmapDC, g_Param.deu_characters );
		SetStretchBltMode( g_Param.DeuCharBitmapDC, HALFTONE );
		StretchBlt( g_Param.DeuCharBitmapDC, 0, 0, 284, 256, g_Param.DeuCharBitmapDC, 0, 0, 512, 512, SRCCOPY );
		//DeleteDC( Temp1DC );

		g_Param.deu_characters_overbright = LOADBMP(IDB_DEUCHARACTERSOVERBRIGHT);
		//Temp1DC = CreateDC( "DISPLAY", NULL, NULL, NULL );
		g_Param.DeuCharOvrBrgtBitmapDC = CreateCompatibleDC( Temp1DC );
		SelectObject( g_Param.DeuCharOvrBrgtBitmapDC, g_Param.deu_characters_overbright );
		SetStretchBltMode( g_Param.DeuCharOvrBrgtBitmapDC, HALFTONE );
		StretchBlt( g_Param.DeuCharOvrBrgtBitmapDC, 0, 0, 284, 256, g_Param.DeuCharOvrBrgtBitmapDC, 0, 0, 512, 512, SRCCOPY );
		//DeleteDC( Temp1DC );

		g_Param.deu_characters_fault = LOADBMP(IDB_DEUCHARACTERSFAULT);
		//Temp1DC = CreateDC( "DISPLAY", NULL, NULL, NULL );
		g_Param.DeuCharFaultBitmapDC = CreateCompatibleDC( Temp1DC );
		SelectObject( g_Param.DeuCharFaultBitmapDC, g_Param.deu_characters_fault );
		SetStretchBltMode( g_Param.DeuCharOvrBrgtBitmapDC, HALFTONE );
		StretchBlt( g_Param.DeuCharFaultBitmapDC, 0, 0, 284, 256, g_Param.DeuCharFaultBitmapDC, 0, 0, 512, 512, SRCCOPY );
		DeleteDC( Temp1DC );

		if (HeadlessAcceptance())
		{
			// The real Orbiter server has no rendering surface. Keep the GDI glyphs for MDU captures,
			// and leave all physical vessel and panel/subsystem initialization unchanged.
			oapiWriteLog( "(SSV_OV) [INFO] Headless flight acceptance: GDI bitmap resources only" );
		}
		else
		{
			g_Param.deu_charactersSH = oapiCreateSurface( LOADBMP(IDB_DEUCHARACTERS) );
			if (g_Param.deu_charactersSH == NULL) throw std::exception( "Loading bitmap \"DEU_Raw.bmp\" failed." );
			g_Param.deu_characters_overbrightSH = oapiCreateSurface( LOADBMP(IDB_DEUCHARACTERSOVERBRIGHT) );
			if (g_Param.deu_characters_overbrightSH == NULL) throw std::exception( "Loading bitmap \"DEU_Raw_overbright.bmp\" failed." );
			g_Param.deu_characters_faultSH = oapiCreateSurface( LOADBMP(IDB_DEUCHARACTERSFAULT) );
			if (g_Param.deu_characters_faultSH == NULL) throw std::exception( "Loading bitmap \"DEU_Raw_fault.bmp\" failed." );
		}
		return;
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in InitModule: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in InitModule" );
		abort();
	}
}

DLLCLBK void ExitModule( HINSTANCE hModule )
{
	try
	{
		DeleteDC( g_Param.DeuCharBitmapDC );
		if (g_Param.deu_characters)
		{
			DeleteObject( g_Param.deu_characters );
		}

		DeleteDC( g_Param.DeuCharOvrBrgtBitmapDC );
		if (g_Param.deu_characters_overbright)
		{
			DeleteObject( g_Param.deu_characters_overbright );
		}

		DeleteDC( g_Param.DeuCharFaultBitmapDC );
		if (g_Param.deu_characters_fault)
		{
			DeleteObject( g_Param.deu_characters_fault );
		}

		if (g_Param.deu_charactersSH)
		{
			oapiDestroySurface( g_Param.deu_charactersSH );
		}

		if (g_Param.deu_characters_overbrightSH)
		{
			oapiDestroySurface( g_Param.deu_characters_overbrightSH );
		}

		if (g_Param.deu_characters_faultSH)
		{
			oapiDestroySurface( g_Param.deu_characters_faultSH );
		}
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in ExitModule: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in ExitModule" );
		abort();
	}
}

DLLCLBK VESSEL* ovcInit( OBJHANDLE hvessel, int flightmodel )
{
	try
	{
		const VESSEL vessel( hvessel, flightmodel );
		if (!_stricmp( vessel.GetClassName(), "SSV_RMS_Jettisoned" )) return new RMSDetached( hvessel, flightmodel );
		return new Atlantis(hvessel, flightmodel);
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in ovcInit: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in ovcInit" );
		abort();
	}
}

DLLCLBK void ovcExit( VESSEL* vessel )
{
	try
	{
		if (vessel)
		{
			if (!_stricmp( vessel->GetClassName(), "SSV_RMS_Jettisoned" )) delete static_cast<RMSDetached*>(vessel);
			else delete static_cast<Atlantis*>(vessel);
		}
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in ovcExit: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in ovcExit" );
		abort();
	}
}


Atlantis::Atlantis( OBJHANDLE hVessel, int fmodel ):VESSEL4( hVessel, fmodel ),
pActiveLatches( 5, NULL ), pXRSound(NULL)
{
	int i;

	// init D3D9
	if ((pD3D9 = gcGetCoreInterface())) oapiWriteLogV( "(SSV_OV) [INFO] Using D3D9" );
	else oapiWriteLogV( "(SSV_OV) [INFO] Using MOGE" );


	//----------------------------------------------------
	// Make these first, for avoiding CTDs
	//----------------------------------------------------
	InitMissionManagementMemory();
	pMission = ssvGetDefaultMission();			//No mission selected
	options = new SSVOptions();
	bundleManager = new DiscreteBundleManager();

	for (i = 0; i < 11; i++) mdus[i] = NULL;

	pExtAirlock = NULL;

	psubsystems = new AtlantisSubsystemDirector( this );

	pgForward = new vc::PanelGroup<Atlantis>();
	pgLeft = new vc::PanelGroup<Atlantis>();
	pgCenter = new vc::PanelGroup<Atlantis>();
	pgRight = new vc::PanelGroup<Atlantis>();
	pgOverhead = new vc::PanelGroup<Atlantis>();
	pgOverheadAft = new vc::PanelGroup<Atlantis>();
	pgAftPort = new vc::PanelGroup<Atlantis>();
	pgAft = new vc::PanelGroup<Atlantis>();
	pgAftStbd = new vc::PanelGroup<Atlantis>();

	pSimpleBus = new dps::SimpleShuttleBus();

	pASE_IUS = NULL;
	pCISS = NULL;

	pRMS = NULL;
	pPLMPM = NULL;
	pSPDS = NULL;

	pDragChute = NULL;

	ahLeftSRB = NULL;
	ahRightSRB = NULL;

	pT0UmbRef = new T0UmbilicalReference( this );

	simTtwang = -1.0;
	met = 0.0;

	status = STATE_ORBITER;
	mesh_orbiter = MESH_UNDEFINED;
	mesh_vcexternal = MESH_UNDEFINED;
	mesh_vc = MESH_UNDEFINED;
	mesh_middeck = MESH_UNDEFINED;
	mesh_verticaltail = MESH_UNDEFINED;
	mesh_ssme[0] = MESH_UNDEFINED;
	mesh_ssme[1] = MESH_UNDEFINED;
	mesh_ssme[2] = MESH_UNDEFINED;

	vis = NULL;

	hOVTexture = NULL;
	hLOMSTexture = NULL;
	hROMSTexture = NULL;
	hAftBulkheadTexture = NULL;

	//SRB slag effects
	slag1 = 0.0;
	slag2 = 0.0;
	slag3 = 0.0;

	pshSlag1[0] = pshSlag1[1] = NULL;
	pshSlag2[0] = pshSlag2[1] = NULL;
	pshSlag3[0] = pshSlag3[1] = NULL;

	pshSRBFlame[0] = NULL;
	pshSRBFlame[1] = NULL;
	pshSRBSmoke[0] = NULL;
	pshSRBSmoke[1] = NULL;

	huds.ngroup = GRP_VIRTUALHUD_VC;
	huds.size = 0.13372;

	VCMode = 0;

	// propellant resources
	ph_loms = NULL;
	ph_roms = NULL;
	ph_koms = NULL;
	ph_frcs = NULL;
	ph_lrcs = NULL;
	ph_rrcs = NULL;
	ph_mps = NULL;
	ph_srb = NULL;

	SRBpc = 0.0;

	LOXmass = 0;
	LH2mass = 0;

	th_oms[0] = th_oms[1] = NULL;

	for (i = 0; i < 3; i++)
	{
		th_ssme[i] = NULL;
		th_ssme_gox[i] = NULL;
	}
	thMPSDump[0] = NULL;
	thMPSDump[1] = NULL;
	thMPSDump[2] = NULL;
	thMPSDump[3] = NULL;
	thMPSDump[4] = NULL;
	thMPSDump[5] = NULL;
	thMPSDump[6] = NULL;
	thMPSDump[7] = NULL;
	th_srb[0] = th_srb[1] = NULL;

	for (int j = 0; j < rcsjets::COUNT; j++)
	{
		th_rcs[j] = NULL;
		rcsTolThrust[j] = rcsTolIsp[j] = rcsTolDelay[j] = 1.0;
		rcsFireThrust[j] = rcsFireIsp[j] = rcsFireDelay[j] = 1.0;
	}
	rcsFailed = 0;
	for (int j = 0; j < rcsjets::COUNT; j++) rcsFeed[j] = -2;// not known yet: the valves tell
	for (int ax = 0; ax < 3; ax++) rcsNoseOn[ax] = rcsAftOn[ax] = true;
	rcsEntry = false;
	rcsDiagLogTime = -100.0;
	rcsTolApplied = false;
	rcsTolOn = false;
	rcsTolScale = 1.0;
	rcsTolSeed = 0;

	bSSMEsDefined = false;
	bOMSDefined = false;
	bRCSDefined = false;

	phLOXdump = NULL;
	phLH2dump = NULL;

	for (i = 0; i < 3; i++) {
		ex_main[i] = NULL;
	}

	hStackAirfoil = NULL;
	hOVAirfoilV = NULL;
	hOVAirfoilH = NULL;

	orbiter_ofs = _V(0, 0, 0);
	vcFreeMove = false;
	vcMoveOfs = vcBaseOfs = vcAppliedOfs = _V( 0.0, 0.0, 0.0 );
	for (int i = 0; i < 6; i++) vcMoveKey[i] = false;
	currentCoG = _V(0.0, 0.0, 0.0);
	basePMI = _V( 0.0, 0.0, 0.0 );
	appliedPMI = _V( 0.0, 0.0, 0.0 );

	// preload meshes
	hOrbiterMesh = oapiLoadMeshGlobal( MESHNAME_ORBITER );
	hVerticalTailMesh = NULL;
	hOrbiterVCExternalMesh = oapiLoadMeshGlobal( MESHNAME_VC_EXTERNAL );
	hOrbiterVCMesh = oapiLoadMeshGlobal( MESHNAME_VC );
	hMidDeckMesh = oapiLoadMeshGlobal( MESHNAME_MIDDECK );
	hDevOrbiterMesh = NULL;
	hDevOrbiterVCExternalMesh = NULL;
	hDevVerticalTailMesh = NULL;
	hSSMEMesh[0] = NULL;
	hSSMEMesh[1] = NULL;
	hSSMEMesh[2] = NULL;

	ahHDP = NULL;
	ahTow = NULL;

	pl_mass = 0.0;

	bSRMsmoke = false;

	// gpc
	firstStep = true;

	// controller inputs
	THC_AltInput = _V( 0.0, 0.0, 0.0 );
	RHC_TrimUp = false;
	RHC_TrimDown = false;
	RHC_TrimLeft = false;
	RHC_TrimRight = false;

	RPTA_Input = 0.0;

	SBTCTO_Input = false;
	SBTC_Input = 0.0;

	LeftBrake_Input = 0.0;
	RightBrake_Input = 0.0;

	// controller positions
	LeftRHC[0] = 0.0;
	LeftRHC[1] = 0.0;
	LeftRHC[2] = 0.0;
	RightRHC[0] = 0.0;
	RightRHC[1] = 0.0;
	RightRHC[2] = 0.0;
	AftRHC[0] = 0.0;
	AftRHC[1] = 0.0;
	AftRHC[2] = 0.0;
	LeftRHCTrim[0] = 0;
	LeftRHCTrim[1] = 0;
	RightRHCTrim[0] = 0;
	RightRHCTrim[1] = 0;

	LeftTHC[0] = 0;
	LeftTHC[1] = 0;
	LeftTHC[2] = 0;
	AftTHC[0] = 0;
	AftTHC[1] = 0;
	AftTHC[2] = 0;

	RPTAs = 0.0;

	LeftSBTC = 1.0;// default is full forward
	RightSBTC = 1.0;// default is full forward
	LeftSBTCTO = false;
	RightSBTCTO = false;

	BrakeCDR[0] = 0.0;
	BrakeCDR[1] = 0.0;
	BrakePLT[0] = 0.0;
	BrakePLT[1] = 0.0;


	for (i = 0; i < 3; i++) {
		lastRotCommand[i] = 0;
		lastTransCommand[i] = 0;
		RotationCommand.data[i] = 0.0;
		TranslationCommand.data[i] = 0.0;
	}

	aerosurfaces.Elevator = 0.0;
	aerosurfaces.Aileron = 0.0;
	aerosurfaces.BodyFlap = 0.0;
	aerosurfaces.Speedbrake = 0.0;
	aerosurfaces.Rudder = 0.0;
	aerosurfaces.LandingGear = 0.0;
	aerosurfaces.SILTSPOD = false;

	ControlRMS = false;
	RMSControlOverride = false;
	RMSControlStation = -1;
	RMSControlShown = -1;
	cabinBrightness = 1.0;
	cabinBrightnessMiddeck = 1.0;
	cabinBrightnessDirty = false;
	lastRMSSJCommand = 0;

	SERCstop = true;

	LO2LowLevelSensor[0] = Sensor( 80.0, 65.0, 0.0, 0.0, 28.0 );
	LO2LowLevelSensor[1] = Sensor( 80.0, 65.0, 0.0, 0.0, 28.0 );
	LO2LowLevelSensor[2] = Sensor( 80.0, 65.0, 0.0, 0.0, 28.0 );
	LO2LowLevelSensor[3] = Sensor( 80.0, 65.0, 0.0, 0.0, 28.0 );

	fTimeCameraLabel = 0.0;
	nhCameraLabel = oapiCreateAnnotation(true, 1.0, _V(1.0, 1.0, 1.0));
	oapiAnnotationSetPos(nhCameraLabel, 0.4, 0.05, 0.6, 0.15);

	bPLBCamPanLeft_Man = false;
	bPLBCamPanRight_Man = false;
	bPLBCamTiltUp_Man = false;
	bPLBCamTiltDown_Man = false;

	for (i = 0; i < 3; i++)
	{
		ssme_dir[i] = _V( 0.0, 0.0, 1.0 );
		ssme_gox_pos[i] = SSME_GOX_REF;
		ssme_vent_pos[i] = SSME_VENT_REF;
	}

	for (i = 0; i < 2; i++) SRBNullDirection[i] = _V(0.0, 0.0, 1.0);

	// RCS exhaust
	RCS_Exhaust_tex = oapiRegisterExhaustTexture("SSV\\Exhaust_atrcs");
	SURFHANDLE RCS_tex = oapiRegisterParticleTexture("SSV\\ps-rcs2");
	RCS_PSSpec.srcsize = 0.2;
	RCS_PSSpec.srcrate = 1000.0;
	RCS_PSSpec.v0 = 100.0;
	RCS_PSSpec.srcspread = 0.0;
	RCS_PSSpec.lifetime = 0.05;
	RCS_PSSpec.growthrate = 60.0;
	RCS_PSSpec.atmslowdown = 30.0;
	RCS_PSSpec.ltype = PARTICLESTREAMSPEC::EMISSIVE;
	RCS_PSSpec.levelmap = PARTICLESTREAMSPEC::LVL_PLIN;
	RCS_PSSpec.lmin = 0.5;// the plume has the same intensity at any level: the DAP commands small levels (pulses, roll control during OMS burns, time acceleration) that were nearly invisible
	RCS_PSSpec.lmax = 0.5;
	RCS_PSSpec.atmsmap = PARTICLESTREAMSPEC::ATM_FLAT;
	RCS_PSSpec.amin = 1.0;
	RCS_PSSpec.tex = RCS_tex;
	// the vernier jets have 1/36 of the thrust of the primary ones: a small and short plume
	RCS_VPSSpec = RCS_PSSpec;
	RCS_VPSSpec.srcsize = 0.05;
	RCS_VPSSpec.srcrate = 400.0;
	RCS_VPSSpec.lifetime = 0.03;
	RCS_VPSSpec.growthrate = 12.0;
	RCS_VPSSpec.lmin = 0.35;
	RCS_VPSSpec.lmax = 0.35;


	SSMEGH2burn[0] = NULL;
	SSMEGH2burn[1] = NULL;
	SSMEGH2burn[2] = NULL;

	hasCISS = false;

	static char *name = "CRT";
	MFDMODESPECEX spec;
	spec.name = name;
	spec.key = OAPI_KEY_T;
	spec.context = NULL;
	spec.msgproc = CRT::MsgProc;
	mfdID = RegisterMFDMode( spec );
	vcai = new VCAI( this );
	pChecklist = new ChecklistController();
	pChecklist->linktoVessel( this );
	checklistMfdID = ChecklistMFD::Register( this );

	static char *nameSettings = "SSV Settings";
	MFDMODESPECEX specSettings;
	specSettings.name = nameSettings;
	specSettings.key = OAPI_KEY_V;
	specSettings.context = NULL;
	specSettings.msgproc = SettingsMFD::MsgProc;
	mfdSettingsID = RegisterMFDMode( specSettings );
}

// --------------------------------------------------------------
// Destructor
// --------------------------------------------------------------
Atlantis::~Atlantis()
{
	const bool profileExit = options && options->StepProfile();
	auto exitMark = std::chrono::steady_clock::now();
	auto exitPhase = [&]( const char* phase )
	{
		if (!profileExit) return;
		const auto now = std::chrono::steady_clock::now();
		oapiWriteLogV( "(SSV_OV) [PERF_EXIT] %s ms=%.3f", phase, std::chrono::duration<double, std::milli>( now - exitMark ).count() );
		exitMark = now;
	};
	delete vcai;
	delete flightDiag;
	delete acceptance;
	flightDiag = NULL;
	// the part of the logs that this load wrote ends here (the DAP closes its own log)
	LogEnd( hydLogFile );
	LogEnd( rotLogFile );
	LogEnd( epsLogFile );
	LogEnd( navLogFile );
	LogEnd( rcsLogFile );
	if (hcNote) oapiDelAnnotation( hcNote );
	if (nhCameraLabel) oapiDelAnnotation( nhCameraLabel );
	delete pHC;
	exitPhase( "logs_end_and_controls" );

	delete psubsystems;
	exitPhase( "subsystems" );

	// all the logs are written: the report of the run is made by another program
	hydLogFile.Close();
	rotLogFile.Close();
	epsLogFile.Close();
	navLogFile.Close();
	rcsLogFile.Close();
	exitPhase( "logs_close" );
	RunReportOnExit();
	exitPhase( "report_spawn" );

	if (checklistMfdID >= 0) UnregisterMFDMode( checklistMfdID );
	if (pFdfBooks != NULL) { delete pFdfBooks; pFdfBooks = NULL; }
	delete pChecklist;
	pChecklist = nullptr;
	delete pgForward;
	delete pgLeft;
	delete pgCenter;
	delete pgRight;
	delete pgOverhead;
	delete pgOverheadAft;
	delete pgAftPort;
	delete pgAft;
	delete pgAftStbd;
	exitPhase( "checklist_and_panels" );

	for (auto& x : vpAnimations) delete x;

	delete bundleManager;
	delete options;

	delete pT0UmbRef;

	delete pSimpleBus;

	ClearMissionManagementMemory();

	UnregisterMFDMode( mfdID );
	UnregisterMFDMode( mfdSettingsID );

	if (hOVTexture) oapiReleaseTexture( hOVTexture );
	if (hLOMSTexture) oapiReleaseTexture( hLOMSTexture );
	if (hROMSTexture) oapiReleaseTexture( hROMSTexture );
	if (hAftBulkheadTexture) oapiReleaseTexture( hAftBulkheadTexture );
	exitPhase( "remaining_resources" );
}

void Atlantis::clbkSetClassCaps( FILEHANDLE cfg )
{
	try
	{
		oapiWriteLogV( "(SSV_OV) [INFO] Reading cfg file" );
		options->Parse( cfg );
		options->LoadUser();// the settings of the user replace the ones of the class
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkSetClassCaps: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkSetClassCaps" );
		abort();
	}
}

uint64_t Atlantis::GetRunId( void ) const
{
	if (runId == 0)
	{
		// a scenario without the identifier is the beginning of a run: a mission started from the menu, or an old or a hand made scenario
		runId = flightlog::NewRunId();
		runIsNew = true;
		char digits[flightlog::RUN_ID_DIGITS + 4];
		flightlog::FormatRunId( digits, sizeof( digits ), runId );
		oapiWriteLogV( "(SSV_OV) [INFO] New run %s of %s (the scenario had no RUN_ID)", digits, GetName() );
	}
	return runId;
}

void Atlantis::LogSegment( flightlog::Writer& log, bool resumed ) const
{
	// the part of the log of this load: where it begins in the time of the simulation, of the date and of the mission (the time of the simulation begins again at every load)
	char digits[flightlog::RUN_ID_DIGITS + 4];
	flightlog::FormatRunId( digits, sizeof( digits ), GetRunId() );
	char mission[96] = "none";
	if (pMission && !pMission->GetMissionFileName().empty())
	{
		strncpy_s( mission, sizeof( mission ), pMission->GetMissionFileName().c_str(), _TRUNCATE );
		for (char* c = mission; *c != '\0'; c++) if ((*c == ' ') || (*c == '=')) *c = '_';
	}
	dps::SimpleGPCSystem* actGpc = flightdiag::ActiveLoop( pSimpleGPC, pSimpleGPC5 );
	const unsigned int mm = actGpc ? actGpc->GetMajorMode() : 0;
	const time_t now = time( NULL );
	tm t;
	localtime_s( &t, &now );
	log.Line( "BEGIN run=%s vessel=%s mission=%s new=%d simt=%.2f mjd=%.7f met=%.1f mm=%u stage=%s mass=%.0f alt_m=%.0f acc=%.1f resumed=%d real=%04d-%02d-%02dT%02d:%02d:%02d build=%s_%s",
		digits, GetName(), mission, runIsNew ? 1 : 0, oapiGetSimTime(), oapiGetSimMJD(), GetMET(), mm, flightlog::StageName( mm ), GetMass(), GetAltitude(), oapiGetTimeAcceleration(), resumed ? 1 : 0,
		t.tm_year + 1900, t.tm_mon + 1, t.tm_mday, t.tm_hour, t.tm_min, t.tm_sec, __DATE__, __TIME__ );
}

void Atlantis::RunReportOnExit( void )
{
	// the debrief of the run, made by the program of the report in its own process (the game does not wait for it): html in the folder of the run, the pdf too if the option says so (Edge needs tens of seconds of the whole PC for it)
	if ((options == NULL) || !options->FlightDataLog() || !options->FlightReportOnExit() || (runId == 0)) return;
	char digits[flightlog::RUN_ID_DIGITS + 4];
	flightlog::FormatRunId( digits, sizeof( digits ), runId );
	char folder[96];
	flightlog::RunFolder( folder, sizeof( folder ), runId );
	if (GetFileAttributesA( folder ) == INVALID_FILE_ATTRIBUTES) return;// nothing was written
	char exe[MAX_PATH], logs[MAX_PATH];
	if ((GetFullPathNameA( flightlog::REPORT_EXE, MAX_PATH, exe, NULL ) == 0) || (GetFullPathNameA( flightlog::FOLDER, MAX_PATH, logs, NULL ) == 0)) return;
	if (GetFileAttributesA( exe ) == INVALID_FILE_ATTRIBUTES)
	{
		oapiWriteLogV( "(SSV_OV) [INFO] The program of the report of the flight (%s) is not installed: no report of the run %s", flightlog::REPORT_EXE, digits );
		return;
	}
	char cmd[1024];
	_snprintf_s( cmd, sizeof( cmd ), _TRUNCATE, "\"%s\" --logs \"%s\" --session %s --vessel \"%s\"%s --quiet", exe, logs, digits, GetName(), options->FlightReportPdf() ? " --pdf" : "" );
	STARTUPINFOA si = {};
	si.cb = sizeof( si );
	si.dwFlags = STARTF_USESHOWWINDOW;
	si.wShowWindow = SW_HIDE;
	PROCESS_INFORMATION pi = {};
	if (CreateProcessA( NULL, cmd, NULL, NULL, FALSE, CREATE_NO_WINDOW | DETACHED_PROCESS | BELOW_NORMAL_PRIORITY_CLASS, NULL, NULL, &si, &pi ))
	{
		CloseHandle( pi.hThread );
		CloseHandle( pi.hProcess );
		oapiWriteLogV( "(SSV_OV) [INFO] The report of the run %s of %s is being made", digits, GetName() );
	}
	else oapiWriteLogV( "(SSV_OV) [WARNING] The program of the report could not be started (error %lu)", GetLastError() );
}

void Atlantis::LogFaultMessage( unsigned int cwclass, const char* text )
{
	if (flightlog::Writer* w = NavLog()) w->Line( "MSG simt=%.2f met=%.1f class=%u text=\"%s\"", oapiGetSimTime(), GetMET(), cwclass, text );
}

void Atlantis::LogPayload( const char* latch, const char* payload, double mass, bool attached )
{
	if (flightlog::Writer* w = NavLog()) w->Line( "PAYLOAD simt=%.2f met=%.1f op=%s latch=%s name=%s mass=%.0f", oapiGetSimTime(), GetMET(), attached ? "attach" : "release", flightlog::Word( latch ).c_str(), flightlog::Word( payload ).c_str(), mass );
}

void Atlantis::LogDocking( const char* event, const char* target )
{
	if (flightlog::Writer* w = NavLog()) w->Line( "DOCK simt=%.2f met=%.1f event=%s target=%s", oapiGetSimTime(), GetMET(), event, flightlog::Word( target ).c_str() );
}

void Atlantis::LogArm( const double joints[6], const char* payload )
{
	if (flightlog::Writer* w = NavLog()) w->Line( "ARM simt=%.2f met=%.1f sy=%.1f sp=%.1f ep=%.1f wp=%.1f wy=%.1f wr=%.1f payload=%s", oapiGetSimTime(), GetMET(), joints[0], joints[1], joints[2], joints[3], joints[4], joints[5], flightlog::Word( payload ).c_str() );
}

void Atlantis::LogAlarm( const char* kind )
{
	if (flightlog::Writer* w = NavLog()) w->Line( "CW simt=%.2f met=%.1f kind=%s", oapiGetSimTime(), GetMET(), kind );
}

void Atlantis::LogLanding( bool nlg, bool lmg, bool rmg )
{
	const bool wow = nlg || lmg || rmg;
	dps::SimpleGPCSystem* src = flightdiag::ActiveLoop( pSimpleGPC, pSimpleGPC5 );
	const unsigned int mm = src ? src->GetMajorMode() : 0;
	const bool entry = (mm == 304) || (mm == 305) || (mm == 602) || (mm == 603);
	const bool contact = wow || (entry && GroundContact());// include hull/terrain collisions with gear still stowed
	const double simt = oapiGetSimTime();
	if (!contact)
	{
		// in the air again for a time (a go-around; a bounce of the touchdown is not): a new touchdown is a new landing
		if ((simt - lastWheelsOnTime) > GO_AROUND_AIR_TIME)
		{
			touchedDown = false;
			rolloutEnded = false;
		}
		return;
	}
	lastWheelsOnTime = simt;
	flightlog::Writer* w = NavLog();
	if (w == NULL) return;
	double lng = 0.0, lat = 0.0, rad = 0.0;
	const OBJHANDLE contactRef = GetEquPos( lng, lat, rad );
	double heading = 0.0;
	oapiGetHeading( GetHandle(), &heading );
	auto contactRunway = [&]( char* rwy, size_t size, double& rx, double& ry, const char*& footprintReason ) -> double
	{
		double rz;
		footprintReason = NULL;
		RunwayPosition( rwy, size, rx, ry, rz, src );
		if (!src || !rwy[0] || !contactRef || (contactRef != GetSurfaceRef())) return 0.0;
		// Use simulator position at contact rather than possibly stale GPC navigation after loss of control.
		const bool sec = src->ReadCOMPOOL_IS( SCP_RWID ) == 2;
		const VECTOR3 runwayPos = src->ReadCOMPOOL_VS( sec ? SCP_SEC_POS : SCP_PRI_POS );
		const MATRIX3 g2r = src->ReadCOMPOOL_MS( sec ? SCP_SEC_G2R : SCP_PRI_G2R );
		if (!(length( runwayPos ) > 1.0e6)) return 0.0;
		VECTOR3 pos;
		oapiEquToLocal( contactRef, lng, lat, rad, &pos );
		const VECTOR3 actual = mul( g2r, (_V( pos.x, pos.z, pos.y ) * MPS2FPS) - runwayPos );
		rx = actual.x; ry = actual.y;
		const double runwayLength = src->ReadCOMPOOL_IS( sec ? SCP_SEC_LEN : SCP_PRI_LEN );
		const double runwayWidth = flightdiag::KnownRunwayWidthFt( rwy );
		if (runwayLength > 0.0 && runwayWidth > 0.0 && aerosurfaces.LandingGear == 98.0)
		{
			// Use the very wheel vertices installed in the Orbiter physics model, including real attitude and CoG offset.
			for (DWORD idx = 0; idx < 3; idx++)
			{
				if (idx == 0 && !nlg) continue;
				TOUCHDOWNVTX wheel;
				if (!GetTouchdownPoint( wheel, idx ))
				{
					footprintReason = "unverified_contact_geometry";
					break;
				}
				VECTOR3 global, local;
				Local2Global( wheel.pos, global );
				oapiGlobalToLocal( contactRef, &global, &local );
				const VECTOR3 wheelRwy = mul( g2r, (_V( local.x, local.z, local.y ) * MPS2FPS) - runwayPos );
				if (!std::isfinite( wheelRwy.x ) || !std::isfinite( wheelRwy.y )) footprintReason = "unverified_contact_geometry";
				else if (wheelRwy.x < 0.0 || wheelRwy.x > runwayLength || std::fabs( wheelRwy.y ) > runwayWidth * 0.5) footprintReason = "off_selected_runway";
				if (footprintReason != NULL) break;
			}
		}
		return runwayLength;
	};
	const bool mainGear = (lmg || rmg) && aerosurfaces.LandingGear == 98.0;
	if (!touchedDown)
	{
		touchedDown = true;
		// the speeds are those of the step before the contact: the contact takes them away
		char rwy[8];
		double rx, ry;
		const char* footprintReason;
		const double runwayLength = contactRunway( rwy, sizeof( rwy ), rx, ry, footprintReason );
		const double runwayWidth = flightdiag::KnownRunwayWidthFt( rwy );
		const char* reason = flightdiag::GroundContactReason( navLogMM != 0xFFFFFFFFu, mainGear, lastSinkRate, lastGroundSpeed, GetPitch() * DEG, GetBank() * DEG, runwayLength, runwayWidth, rx, ry );
		if (reason == NULL) reason = footprintReason;
		if (reason) rolloutEnded = true;// an unverified/out-of-envelope contact must never produce a successful rollout event
		w->Line( "%s simt=%.2f met=%.1f lat=%.5f lon=%.5f heading=%.2f pitch=%.2f bank=%.2f gs=%.2f tas=%.2f sink=%.2f mass=%.0f wow=%d%d%d rwy=%s x_ft=%.0f y_ft=%.0f rwy_len_ft=%.0f rwy_width_ft=%.0f reason=%s",
			reason ? "GROUND_CONTACT" : "TOUCHDOWN",
			oapiGetSimTime(), GetMET(), lat * DEG, lng * DEG, heading * DEG, GetPitch() * DEG, GetBank() * DEG, lastGroundSpeed, lastAirspeed, lastSinkRate, GetMass(), nlg ? 1 : 0, lmg ? 1 : 0, rmg ? 1 : 0,
			rwy[0] ? rwy : "UNKNOWN", rx, ry, runwayLength, runwayWidth, reason ? reason : "nominal_contact" );
	}
	else if (!rolloutEnded)
	{
		char rwy[8];
		double rx, ry;
		const char* footprintReason;
		const double runwayLength = contactRunway( rwy, sizeof( rwy ), rx, ry, footprintReason );
		const double runwayWidth = flightdiag::KnownRunwayWidthFt( rwy );
		const char* reason = flightdiag::RolloutContactReason( mainGear, GetBank() * DEG, runwayLength, runwayWidth, rx, ry );
		if (reason == NULL) reason = footprintReason;
		if (reason)
		{
			rolloutEnded = true;
			w->Line( "ROLLOUT_INCOMPLETE simt=%.2f met=%.1f lat=%.5f lon=%.5f heading=%.2f mass=%.0f rwy=%s x_ft=%.0f y_ft=%.0f reason=%s", oapiGetSimTime(), GetMET(), lat * DEG, lng * DEG, heading * DEG, GetMass(), rwy[0] ? rwy : "UNKNOWN", rx, ry, reason );
		}
		else if (GetGroundspeed() < 0.5)
		{
			rolloutEnded = true;
			w->Line( "STOP simt=%.2f met=%.1f lat=%.5f lon=%.5f heading=%.2f mass=%.0f rwy=%s x_ft=%.0f y_ft=%.0f", oapiGetSimTime(), GetMET(), lat * DEG, lng * DEG, heading * DEG, GetMass(), rwy, rx, ry );
		}
	}
}

void Atlantis::RunwayPosition( char* name, size_t size, double& x, double& y, double& z, dps::SimpleGPCSystem* src ) const
{
	name[0] = '\0';
	x = y = z = 0.0;
	dps::SimpleGPCSystem* g = (src != NULL) ? src : flightdiag::ActiveLoop( pSimpleGPC, pSimpleGPC5 );
	if (g == NULL) return;
	char id[6] = {0};
	g->ReadCOMPOOL_C( (g->ReadCOMPOOL_IS( SCP_RWID ) == 2) ? SCP_SEC_ID : SCP_PRI_ID, id, 5 );
	size_t n = 0;
	for (; (n < 5) && (id[n] != '\0') && (n + 1 < size); n++) name[n] = (id[n] == ' ') ? '_' : id[n];
	name[n] = '\0';
	x = g->ReadCOMPOOL_SS( SCP_X );
	y = g->ReadCOMPOOL_SS( SCP_Y );
	z = g->ReadCOMPOOL_SS( SCP_Z );
}

void Atlantis::LogFlightData( double simt )
{
	flightlog::Writer* nav = NavLog();
	const double acc = oapiGetTimeAcceleration();
	dps::SimpleGPCSystem* activeGpc = flightdiag::ActiveLoop( pSimpleGPC, pSimpleGPC5 );
	const unsigned int mm = activeGpc ? activeGpc->GetMajorMode() : 0;
	VECTOR3 hv;
	GetHorizonAirspeedVector( hv );// x east, y up, z north
	VECTOR3 groundVelocity = _V( 0.0, 0.0, 0.0 );
	lastSinkRate = GetGroundspeedVector( FRAME_HORIZON, groundVelocity ) ? -groundVelocity.y : std::numeric_limits<double>::quiet_NaN();
	lastGroundSpeed = GetGroundspeed();
	lastAirspeed = GetAirspeed();
	const double alt = GetAltitude();
	const double q = GetDynPressure();
	if (nav != NULL)
	{
		if (flightDiag == NULL) flightDiag = new flightdiag::DiagState();
		if (mm != navLogMM)
		{
			nav->Line( "MM simt=%.2f met=%.1f acc=%.1f from=%u to=%u stage=%s active_gpc=%u", simt, GetMET(), acc, (navLogMM == 0xFFFFFFFFu) ? 0u : navLogMM, mm, flightlog::StageName( mm ),
				(activeGpc == pSimpleGPC5 && pSimpleGPC5 != NULL) ? 5u : 1u );
			navLogMM = mm;
		}
		if ((simt - navLogTime) >= flightlog::NavInterval( alt, q ))
		{
			navLogTime = simt;
			double lng, lat, rad;
			GetEquPos( lng, lat, rad );
			double heading = 0.0;
			oapiGetHeading( GetHandle(), &heading );
			VECTOR3 force;
			GetForceVector( force );
			VECTOR3 weight;
			GetWeightVector( weight );
			force = force - weight;// the force of Orbiter has the gravity in it (0.83 g in orbit): an accelerometer does not feel it
			const double mass = GetMass();
			const double gamma = atan2( hv.y, sqrt( (hv.x * hv.x) + (hv.z * hv.z) ) );
			double apo = 0.0, per = 0.0;
			ELEMENTS el;
			ORBITPARAM prm;
			OBJHANDLE ref = GetSurfaceRef();
			if ((alt > 80000.0) && (ref != NULL) && GetElements( ref, el, &prm, 0, FRAME_ECL ) && (el.e < 1.0))
			{
				const double r = oapiGetSize( ref );
				apo = prm.ApD - r;
				per = prm.PeD - r;
			}
			nav->Line( "NAV simt=%.2f met=%.1f acc=%.1f mm=%u lat=%.5f lon=%.5f alt=%.1f vrel=%.2f vgnd=%.2f mach=%.3f q=%.1f alpha=%.2f slip=%.2f bank=%.2f pitch=%.2f heading=%.2f gamma=%.3f vz=%.2f load=%.3f mass=%.0f apo=%.0f per=%.0f src_gpc=%u",
				simt, GetMET(), acc, mm, lat * DEG, lng * DEG, alt, GetAirspeed(), GetGroundspeed(), GetMachNumber(), q, GetAOA() * DEG, GetSlipAngle() * DEG, GetBank() * DEG, GetPitch() * DEG,
				heading * DEG, gamma * DEG, hv.y, flightlog::LoadFactor( length( force ), mass ), mass, apo, per, (activeGpc == pSimpleGPC5 && pSimpleGPC5 != NULL) ? 5u : 1u );
			if (activeGpc && (((mm / 100) == 3) || ((mm / 100) == 6)))
			{
				char rwy[8];
				double rx, ry, rz;
				RunwayPosition( rwy, sizeof( rwy ), rx, ry, rz, activeGpc );
				nav->Line( "GUID simt=%.2f met=%.1f alpcmd=%.2f rollcmd=%.2f nz=%.3f nzcmd=%.3f eow=%.0f trang=%.2f delaz=%.2f hdot=%.1f rwy=%s x_ft=%.0f y_ft=%.0f z_ft=%.0f keas=%.1f gpc=%u roll_eff=%.2f phiat=%.2f phial=%.2f nz_eff=%.3f",
					simt, GetMET(), activeGpc->ReadCOMPOOL_SS( SCP_ALPCMD ), activeGpc->ReadCOMPOOL_SS( SCP_ROLLCMD ), activeGpc->ReadCOMPOOL_SS( SCP_NZ ), activeGpc->ReadCOMPOOL_SS( SCP_NZ_CMD ),
					activeGpc->ReadCOMPOOL_SS( SCP_EOW ), activeGpc->ReadCOMPOOL_SS( SCP_TRANG ), activeGpc->ReadCOMPOOL_SS( SCP_DELAZ ) * DEG, activeGpc->ReadCOMPOOL_SS( SCP_HDOT ),
					rwy, rx, ry, rz, activeGpc->ReadCOMPOOL_SS( SCP_KEAS ), (activeGpc == pSimpleGPC5) ? 5u : 1u,
					flightdiag::RollEff( activeGpc ), activeGpc->ReadCOMPOOL_SS( SCP_PHIC_AT ), activeGpc->ReadCOMPOOL_SS( SCP_PHIC_AL ),
					(mm == 305 && activeGpc->ReadCOMPOOL_IS( SCP_TG_END ) != 0) ? activeGpc->ReadCOMPOOL_SS( SCP_NZ_CMD ) : activeGpc->ReadCOMPOOL_SS( SCP_NZC ) );
			}
		}
		// side-by-side PASS/BFS loop telemetry and edge events (keeps updating when PASS is HALTed and BFS is flying)
		flightdiag::TruthFrame tr;
		double lngT = 0.0, latT = 0.0, radT = 0.0;
		GetEquPos( lngT, latT, radT );
		double hdgT = 0.0;
		oapiGetHeading( GetHandle(), &hdgT );
		VECTOR3 forceT, weightT;
		GetForceVector( forceT ); GetWeightVector( weightT );
		const VECTOR3 specForce = forceT - weightT;
		tr.latDeg = latT * DEG; tr.lonDeg = lngT * DEG; tr.altM = alt; tr.hdgDeg = hdgT * DEG;
		tr.pitchDeg = GetPitch() * DEG; tr.bankDeg = GetBank() * DEG; tr.aoaDeg = GetAOA() * DEG;
		tr.mach = GetMachNumber(); tr.qPa = q; tr.tasMs = GetAirspeed(); tr.gsMs = GetGroundspeed(); tr.hdotMs = hv.y;
		tr.load = flightlog::LoadFactor( length( specForce ), GetMass() ); tr.massKg = GetMass();
		if (flightdiag::IsAscentMode( mm ))
		{
			// Engine level is cheap to obtain every step so zero thrust is an edge event, not an interpolation of NAV samples.
			tr.ssmeLevelsValid = (status <= STATE_STAGE2) && th_ssme[0] && th_ssme[1] && th_ssme[2];
			if (tr.ssmeLevelsValid)
				for (unsigned short i = 0; i < 3; i++) tr.ssmeLevels[i] = GetSSMEThrustLevel( i + 1 );
			const bool mecoCommand = activeGpc->ReadCOMPOOL_IS( SCP_MECO_CMD ) != 0;
			const bool previousCommand = (activeGpc == pSimpleGPC5) ? flightDiag->b.mecoCmd : flightDiag->p.mecoCmd;
			const bool zeroThrust = tr.ssmeLevelsValid && flightDiag->ssmeWasPowered && tr.ssmeLevels[0] <= 0.001 && tr.ssmeLevels[1] <= 0.001 && tr.ssmeLevels[2] <= 0.001;
			tr.ascForced = (mecoCommand && !previousCommand) || zeroThrust;
			if (flightdiag::PeriodicDue( simt, acc, *flightDiag ) || tr.ascForced)
			{
				const OBJHANDLE ref = GetSurfaceRef();
				if (ref != NULL)
				{
					VECTOR3 position, velocity;
					GetRelativePos( ref, position );
					GetRelativeVel( ref, velocity );
					const double radius = length( position );
					const double vi = length( velocity );
					const double vrel = length( GetVelocity_ECEF( this, ref ) );
					if (std::isfinite( radius ) && radius > 0.0 && std::isfinite( vi ) && std::isfinite( vrel ))
					{
						tr.ascValid = true;
						tr.ascViFps = vi * MPS2FPS;
						tr.ascVrelFps = vrel * MPS2FPS;
						tr.ascRadiusM = radius;
						tr.ascRadialRateMs = dotp( position, velocity ) / radius;
						tr.ascFpaDeg = (vi > 0.0) ? asin( (std::clamp)( tr.ascRadialRateMs / vi, -1.0, 1.0 ) ) * DEG : std::numeric_limits<double>::quiet_NaN();
						ELEMENTS el;
						ORBITPARAM prm;
						if (GetElements( ref, el, &prm, 0, FRAME_ECL ) && el.e < 1.0)
						{
							const double referenceRadius = oapiGetSize( ref );
							tr.apsidesValid = std::isfinite( prm.ApD ) && std::isfinite( prm.PeD );
							tr.apoM = prm.ApD - referenceRadius;
							tr.perM = prm.PeD - referenceRadius;
						}
					}
				}
				if (tr.ssmeLevelsValid) tr.ssmeThrustN = CalcNetSSMEThrust();
			}
		}
		VECTOR3 av;
		GetAngularVel( av );
		tr.ratePitchDps = av.x * DEG; tr.rateYawDps = av.y * DEG; tr.rateRollDps = av.z * DEG;
		if (DiscreteBundle* pb = BundleManager()->FindBundle( "AEROSURFACE_POS" ))
		{
			tr.elvLob = (pb->GetVoltage( 0 ) * 57.6f / 5.0f) - 36.5f;
			tr.elvLib = (pb->GetVoltage( 1 ) * 57.8f / 5.0f) - 36.5f;
			tr.elvRib = (pb->GetVoltage( 2 ) * 57.8f / 5.0f) - 36.5f;
			tr.elvRob = (pb->GetVoltage( 3 ) * 57.6f / 5.0f) - 36.5f;
			tr.rud = (pb->GetVoltage( 4 ) * 55.2f / 5.0f) - 27.6f;
			tr.sb = (pb->GetVoltage( 5 ) * 108.5f / 5.0f) - 9.9f;
			tr.bf = (pb->GetVoltage( 6 ) * 44.1f / 5.0f) - 16.6f;
		}
		if (DiscreteBundle* cb = BundleManager()->FindBundle( "AEROSURFACE_CMD" ))
			for (int i = 0; i < 7; i++) tr.busCmd[i] = cb->GetVoltage( static_cast<unsigned short>( i ) );
		tr.thrCmd[0] = RotThrusterCommands[0].GetVoltage(); tr.thrCmd[1] = RotThrusterCommands[1].GetVoltage();
		tr.thrCmd[2] = RotThrusterCommands[2].GetVoltage(); tr.thrCmd[3] = RotThrusterCommands[3].GetVoltage();
		for (int j = 0; j < rcsjets::COUNT; j++) if (rcsValve[j].open) tr.rcsOpen++;
		tr.rcsPropKg = GetPropellantMass( ph_frcs ) + GetPropellantMass( ph_lrcs ) + GetPropellantMass( ph_rrcs );
		dps::GPCHardware* hwPtr = (pSimpleGPC != NULL) ? pSimpleGPC->GetHardware() : (pSimpleGPC5 != NULL ? pSimpleGPC5->GetHardware() : NULL);
		flightdiag::Log( *nav, simt, GetMET(), acc, pSimpleGPC, pSimpleGPC5, hwPtr, tr, *flightDiag );
	}
	if (flightlog::Writer* rcs = RcsLog())
	{
		if ((simt - rcsLogTime) >= flightlog::RCS_INTERVAL_S)
		{
			rcsLogTime = simt;
			rcs->Line( "RCS simt=%.1f met=%.1f acc=%.1f frcs=%.2f lrcs=%.2f rrcs=%.2f loms=%.1f roms=%.1f n_p=%u n_v=%u on_p=%.2f on_v=%.2f omsrcs_l=%.2f omsrcs_r=%.2f",
				simt, GetMET(), acc, GetPropellantMass( ph_frcs ), GetPropellantMass( ph_lrcs ), GetPropellantMass( ph_rrcs ), GetPropellantMass( ph_loms ), GetPropellantMass( ph_roms ),
				rcsUse.pulsesPrimary, rcsUse.pulsesVernier, rcsUse.onTimePrimary, rcsUse.onTimeVernier, omsRcsUsed[0], omsRcsUsed[1] );
		}
	}
}

void Atlantis::RunFlightAcceptance( double simt, double simdt )
{
	if (!acceptanceChecked)
	{
		if (oapiGetFocusObject() != GetHandle()) return;
		acceptanceChecked = true;
		char plan[MAX_PATH];
		const DWORD length = GetEnvironmentVariableA( "SSV_ACCEPTANCE_PLAN", plan, MAX_PATH );
		if (!length || length >= MAX_PATH) return;
		acceptance = new FlightAcceptance( plan );
		char run[flightlog::RUN_ID_DIGITS + 4];
		flightlog::FormatRunId( run, sizeof( run ), GetRunId() );
		acceptance->events << "START run=" << run << " vessel=" << flightlog::Word( GetName() ) << " orbiter=" << oapiGetOrbiterVersion() << std::endl;
	}
	if (!acceptance || acceptance->failed) return;
	FlightAcceptance& driver = *acceptance;
	const unsigned mm = GetGPCMajorMode();
	const double agl = GetAltitude( ALTMODE_GROUND );
	const ULONGLONG now = GetTickCount64();
	if (simdt > 0.0)
	{
		if (simdt < driver.minStep) driver.minStep = simdt;
		if (simdt > driver.maxStep) driver.maxStep = simdt;
	}
	if (now - driver.lastHeartbeat >= 1000)
	{
		driver.lastHeartbeat = now;
		driver.events << "HEARTBEAT simt=" << simt << " met=" << GetMET() << " mm=" << mm << " agl=" << agl << " dt=" << simdt << " min_dt=" << (driver.maxStep > 0.0 ? driver.minStep : 0.0) << " max_dt=" << driver.maxStep << " acc=" << oapiGetTimeAcceleration() << " next=" << driver.next << " total=" << driver.actions.size() << std::endl;
		driver.minStep = 1.0e9;
		driver.maxStep = 0.0;
	}
	if (driver.next >= driver.actions.size()) return;
	const auto& a = driver.actions[driver.next];
	if (!driver.Due( a, simt, GetMET(), agl, mm, touchedDown && !rolloutEnded )) return;
	bool ok = false;
	try
	{
		if (a.command == "WARP" && a.args.size() == 1)
		{
			const double warp = std::stod( a.args[0] );
			if (warp == 1.0 || warp == 2.0 || warp == 4.0 || warp == 10.0) { oapiSetTimeAcceleration( warp ); ok = true; }
		}
		else if (a.command == "PANEL" && a.args.size() == 4)
		{
			const int action = std::stoi( a.args[2] );
			if (action >= HandControllers::PA_UP && action <= HandControllers::PA_PRESS)
				ok = PerformPanelAction( a.args[0], a.args[1], action, a.args[3] == "1" );
		}
		else if (a.command == "BFS" && a.args.empty())
		{
			VECTOR3 point = _V( 0, 0, 0 );
			ok = clbkVCMouseEvent( AID_RHC_BFS_L, PANEL_MOUSE_LBDOWN, point );
		}
		else if (a.command == "ROTARY" && a.args.size() == 3)
			ok = PerformPanelAction( a.args[0], a.args[1], HandControllers::PA_PRESS, true, std::stoi( a.args[2] ) );
		else if (a.command == "BRAKE" && a.args.size() == 1)
		{
			driver.brake = a.args[0] == "1";
			if (!driver.brake) { char keys[256] = {}; clbkConsumeDirectKey( keys ); }
			ok = true;
		}
		else if (a.command == "KEY" && a.args.size() == 1)
			ok = clbkPlaybackEvent( simt, simt, "KEY", a.args[0].c_str() );
		else if (a.command == "MDU" && a.args.size() == 2)
			ok = driver.Capture( this, std::stoi( a.args[0] ), driver.next, a.args[1] == "BASE" );
		else if (a.command == "SAVE" && a.args.size() == 1)
			ok = oapiSaveScenario( a.args[0].c_str(), "SSV automated flight acceptance checkpoint" );
	}
	catch (const std::exception&) { ok = false; }
	driver.events << "ACTION index=" << driver.next << " simt=" << simt << " met=" << GetMET() << " command=" << a.command << " ok=" << ok << std::endl;
	driver.next++;
	if (!ok) { driver.failed = true; driver.events << "ERROR action_failed" << std::endl; }
}

void Atlantis::LogEnd( flightlog::Writer& log ) const
{
	if (log.IsOpen()) log.Line( "END simt=%.2f mjd=%.7f met=%.1f", oapiGetSimTime(), oapiGetSimMJD(), GetMET() );
}

bool Atlantis::HasGlassCockpit( void ) const
{
	return (pMission != NULL) && pMission->HasGlassCockpit();
}

uint64_t Atlantis::GetToleranceSeed( void ) const
{
	// the tolerances are the ones of the vehicle that came out of the factory: made again for every run, kept in the quicksaves of the run
	return (toleranceSeed != 0) ? toleranceSeed : flightlog::SeedFromRunId( GetRunId() );
}

disp::Mode Atlantis::GetHydraulicDispersion( void ) const
{
	disp::Mode m;
	m.tolerances = GetOptions()->HydraulicTolerances();
	m.noise = GetOptions()->HydraulicNoise();
	m.scale = GetOptions()->ToleranceScale();
	return m;
}

disp::Mode Atlantis::GetEPSDispersion( void ) const
{
	disp::Mode m;
	m.tolerances = GetOptions()->EPSTolerances();
	m.scale = GetOptions()->ToleranceScale();
	return m;
}

disp::Mode Atlantis::GetRCSDispersion( void ) const
{
	disp::Mode m;
	m.tolerances = GetOptions()->RCSTolerances();
	m.noise = GetOptions()->RCSNoise();
	m.scale = GetOptions()->ToleranceScale();
	return m;
}

void Atlantis::clbkSaveState( FILEHANDLE scn )
{
	try
	{
		const bool profileSave = options && options->StepProfile();
		auto saveMark = std::chrono::steady_clock::now();
		auto savePhase = [&]( const char* phase )
		{
			if (!profileSave) return;
			const auto now = std::chrono::steady_clock::now();
			oapiWriteLogV( "(SSV_OV) [PERF_SAVE] %s ms=%.3f", phase, std::chrono::duration<double, std::milli>( now - saveMark ).count() );
			saveMark = now;
		};
		char cbuf[256];

		// save default vessel parameters
		// set CoG to center of mesh before saving scenario; otherwise, shuttle position will change slightly when saved scenario is loaded
		ShiftCG(-currentCoG);
		VESSEL4::clbkSaveState(scn);
		ShiftCG(currentCoG); // reset CoG to correct position

		if (!pMission->GetMissionFileName().empty())
		{
			strcpy(cbuf, pMission->GetMissionFileName().c_str());
			oapiWriteScenario_string(scn, "MISSION", cbuf);
		}

		// custom parameters
		oapiWriteScenario_int(scn, "CONFIGURATION", status);
		if (nominalLaunchMass > 0.0) oapiWriteScenario_float( scn, "NOMINAL_LAUNCH_MASS", nominalLaunchMass );
		if (nominalLaunchMainPropellant > 0.0) oapiWriteScenario_float( scn, "NOMINAL_LAUNCH_MPS", nominalLaunchMainPropellant );
		{
			char seed[32];
			sprintf_s( seed, sizeof( seed ), "%llu", static_cast<unsigned long long>(GetToleranceSeed()) );
			oapiWriteScenario_string( scn, "TOLERANCE_SEED", seed );
			char run[flightlog::RUN_ID_DIGITS + 4];
			flightlog::FormatRunId( run, sizeof( run ), GetRunId() );
			oapiWriteScenario_string( scn, "RUN_ID", run );
		}
		if (rcsFailed != 0)
		{
			// jets of the RCS that do not work
			std::string names;
			for (int j = 0; j < rcsjets::COUNT; j++)
			{
				if (rcsFailed & rcsjets::Bit( j )) names += std::string( rcsjets::Jets()[j].name ) + " ";
			}
			oapiWriteScenario_string( scn, "RCS_FAILED", const_cast<char*>(names.c_str()) );
		}
		if ((omsRcsUsed[0] > 0.0) || (omsRcsUsed[1] > 0.0))
		{
			char omsrcs[96];
			sprintf_s( omsrcs, sizeof( omsrcs ), "0 %.3f %.3f", omsRcsUsed[0], omsRcsUsed[1] );
			oapiWriteScenario_string( scn, "OMS_RCS_INTERCONNECT", omsrcs );
		}
		oapiWriteScenario_int( scn, "VC_POS", VCMode );

		sprintf( cbuf, "%0.2f %0.2f", LeftSBTC, RightSBTC );
		oapiWriteScenario_string( scn, "SBTC", cbuf );

		if (pl_mass != 0.0) oapiWriteScenario_float(scn, "PAYLOAD_MASS", pl_mass);

		oapiWriteLog("(SSV_OV) [INFO] Save subsystem states...");
		savePhase( "vessel_state" );
		psubsystems->SaveState(scn);
		if (pChecklist && pChecklist->isInitialised()) pChecklist->save( scn );
		if (pFdfBooks) pFdfBooks->Save( scn );
		savePhase( "subsystems_and_checklist" );

		oapiWriteLog("(SSV_OV) [INFO] Save panel states...");
		pgForward->OnSaveState(scn);
		pgLeft->OnSaveState(scn);
		pgCenter->OnSaveState(scn);
		pgRight->OnSaveState(scn);
		pgOverhead->OnSaveState(scn);
		pgOverheadAft->OnSaveState(scn);
		pgAftPort->OnSaveState(scn);
		pgAft->OnSaveState(scn);
		pgAftStbd->OnSaveState(scn);
		savePhase( "panels" );
		oapiWriteLog("(SSV_OV) [INFO] Saving state done.");
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkSaveState: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkSaveState" );
		abort();
	}
	return;
}

void Atlantis::clbkLoadStateEx( FILEHANDLE scn, void* status )
{
	try
	{
		ClearMeshes();// TODO should be deleted?

		char *line;

		while (oapiReadScenario_nextline(scn, line))
		{
			if (!_strnicmp(line, "CONFIGURATION", 13))
			{
				sscanf(line + 13, "%d", &this->status);
			}
			else if (!_strnicmp(line, "OMS_RCS_INTERCONNECT", 20))
			{
				int m = 0;
				double ul = 0.0, ur = 0.0;
				sscanf_s( line + 20, "%d %lf %lf", &m, &ul, &ur );
				(void)m;// the mode of the first version: the valves tell now
				omsRcsUsed[0] = (ul > 0.0) ? ul : 0.0;
				omsRcsUsed[1] = (ur > 0.0) ? ur : 0.0;
				omsRcsAlarm[0] = ((omsRcsUsed[0] * KG2LBM) >= rcsjets::OMSRCS_ALARM_LB);
				omsRcsAlarm[1] = ((omsRcsUsed[1] * KG2LBM) >= rcsjets::OMSRCS_ALARM_LB);
			}
			else if (!_strnicmp(line, "RCS_FAILED", 10))
			{
				char names[256];
				strncpy_s( names, sizeof( names ), line + 10, _TRUNCATE );
				char* context = NULL;
				for (char* tok = strtok_s( names, " \t\r\n", &context ); tok != NULL; tok = strtok_s( NULL, " \t\r\n", &context ))
				{
					const int jet = rcsjets::Find( tok );
					if (jet >= 0) rcsFailed |= rcsjets::Bit( jet );
				}
			}
			else if (!_strnicmp(line, "NOMINAL_LAUNCH_MASS ", 20))
			{
				double mass = 0.0;
				if (sscanf_s( line + 20, "%lf", &mass ) == 1 && std::isfinite( mass ) && mass > 0.0) nominalLaunchMass = mass;
			}
			else if (!_strnicmp(line, "NOMINAL_LAUNCH_MPS ", 19))
			{
				double mass = 0.0;
				if (sscanf_s( line + 19, "%lf", &mass ) == 1 && std::isfinite( mass ) && mass > 0.0) nominalLaunchMainPropellant = mass;
			}
			else if (!_strnicmp(line, "RUN_ID", 6))
			{
				uint64_t id = 0;
				if (flightlog::ParseRunId( line + 6, id )) runId = id;
			}
			else if (!_strnicmp(line, "TOLERANCE_SEED", 14))
			{
				unsigned long long seed = 0;
				if (sscanf( line + 14, "%llu", &seed ) == 1) toleranceSeed = static_cast<uint64_t>(seed);
			}
			else if (!_strnicmp(line, "VC_POS", 6))
			{
				sscanf( line + 6, "%d", &VCMode );
			}
			else if (!_strnicmp( line, ChecklistControllerStartString, strlen( ChecklistControllerStartString ) ))
			{
				pChecklist->load( scn );
			}
			else if (!_strnicmp( line, "FDF_BOOK ", 9 ))
			{
				if (!pFdfBooks) pFdfBooks = new vc::FdfBookRack( this );
				pFdfBooks->Parse( line + 9 );
			}
			else if (!_strnicmp(line, "MISSION", 7))
			{
				char pszBuffer[256];
				strncpy(pszBuffer, line + 8, 255);

				oapiWriteLogV( "(SSV_OV) [INFO] Loading mission %s", pszBuffer );

				// load vehicle config
				pMission = ssvGetMission(pszBuffer);

				hasCISS = pMission->UseCISS();

				// create subsystems and panels for loaded vehicle config
				CreateSubsystems();
				CreatePanels();

				// connect MDUs to IDPs
				mdus[vc::MDUID_CDR1]->SetPrimaryIDP( pIDP[2] );
				mdus[vc::MDUID_CDR1]->SetSecondaryIDP( pIDP[0] );
				mdus[vc::MDUID_CDR2]->SetPrimaryIDP( pIDP[0] );
				mdus[vc::MDUID_CDR2]->SetSecondaryIDP( pIDP[1] );
				mdus[vc::MDUID_CRT1]->SetPrimaryIDP( pIDP[0] );
				mdus[vc::MDUID_CRT1]->SetSecondaryIDP( pIDP[1] );
				mdus[vc::MDUID_CRT2]->SetPrimaryIDP( pIDP[1] );
				mdus[vc::MDUID_CRT2]->SetSecondaryIDP( pIDP[0] );
				mdus[vc::MDUID_CRT3]->SetPrimaryIDP( pIDP[2] );
				mdus[vc::MDUID_CRT3]->SetSecondaryIDP( pIDP[1] );
				mdus[vc::MDUID_CRT4]->SetPrimaryIDP( pIDP[3] );
				mdus[vc::MDUID_CRT4]->SetSecondaryIDP( pIDP[1] );
				mdus[vc::MDUID_MFD1]->SetPrimaryIDP( pIDP[1] );
				mdus[vc::MDUID_MFD1]->SetSecondaryIDP( pIDP[2] );
				mdus[vc::MDUID_MFD2]->SetPrimaryIDP( pIDP[0] );
				mdus[vc::MDUID_MFD2]->SetSecondaryIDP( pIDP[2] );
				mdus[vc::MDUID_PLT1]->SetPrimaryIDP( pIDP[1] );
				mdus[vc::MDUID_PLT1]->SetSecondaryIDP( pIDP[0] );
				mdus[vc::MDUID_PLT2]->SetPrimaryIDP( pIDP[2] );
				mdus[vc::MDUID_PLT2]->SetSecondaryIDP( pIDP[1] );
				mdus[vc::MDUID_AFD1]->SetPrimaryIDP( pIDP[3] );
				mdus[vc::MDUID_AFD1]->SetSecondaryIDP( pIDP[1] );

				pSimpleGPC->LoadILOADs( pMission->GetILOADs() );
				pSimpleGPC5->LoadILOADs( pMission->GetILOADs() );
				pMission->ClearILOADs();

				aerosurfaces.SILTSPOD = pMission->UseSILTS();
			}
			else if (!_strnicmp( line, "SBTC", 4 ))
			{
				double left = 0.0;
				double right = 0.0;
				sscanf( line + 4, "%lf %lf", &left, &right );
				if ((left >= 0.0) && (left <= 1.0)) LeftSBTC = left;
				if ((right >= 0.0) && (right <= 1.0)) RightSBTC = right;
			}
			else if (!_strnicmp(line, "PAYLOAD_MASS", 12))
			{
				sscanf(line + 12, "%lf", &pl_mass);
			}
			else if (!_strnicmp(line, "@PANEL", 6))
			{
				char pszPanelName[30];
				sscanf_s(line + 6, "%s", pszPanelName, sizeof(pszPanelName));
				oapiWriteLogV( "Look up panel \"%s\"... \t\t(%s)", pszPanelName, line );

				if (!pgForward->ParsePanelBlock( pszPanelName, scn ))
				if (!pgLeft->ParsePanelBlock( pszPanelName, scn ))
				if (!pgCenter->ParsePanelBlock( pszPanelName, scn ))
				if (!pgRight->ParsePanelBlock( pszPanelName, scn ))
				if (!pgOverhead->ParsePanelBlock( pszPanelName, scn ))
				if (!pgOverheadAft->ParsePanelBlock( pszPanelName, scn ))
				if (!pgAftPort->ParsePanelBlock( pszPanelName, scn ))
				if (!pgAft->ParsePanelBlock( pszPanelName, scn ))
				if (!pgAftStbd->ParsePanelBlock( pszPanelName, scn ))
					oapiWriteLogV( "(SSV_OV) [ERROR] Panel %s does not exist", pszPanelName );

				oapiWriteLog("\tLeave @PANEL block.");
			}
			else
			{
				if (psubsystems->ParseScenarioLine(scn, line)) continue; // offer line to subsystem simulation
				ParseScenarioLineEx(line, status);// unrecognised option - pass to Orbiter's generic parser
			}
		}

		switch (this->status)
		{
		case 0:
			SetLaunchConfiguration();
			break;
		case 1:
			SetPostLaunchConfiguration();
			break;
		case 2:
			SetOrbiterTankConfiguration();
			break;
		case 3:
			SetOrbiterConfiguration();
			break;
		}
		if (this->status >= STATE_STAGE1) pMTU->StartMET(); // make sure timer is running
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkLoadStateEx: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkLoadStateEx" );
		abort();
	}
	return;
}

void Atlantis::clbkSetStateEx( const void* status )
{
	try
	{
		// default parameter initialisation
		DefSetStateEx(status);

		oapiWriteLog("(SSV_OV) [INFO] Set Orbiter configuration.");
		// reset vessel-specific parameters to defaults
		SetOrbiterConfiguration();
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkSetStateEx: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkSetStateEx" );
		abort();
	}
}

void Atlantis::clbkPostCreation( void )
{
	try
	{
		oapiWriteLog( "(SSV_OV) [INFO] In clbkPostCreation" );

		// correct SRB parameters
		if (status <= STATE_STAGE1)
		{
			SRB* pSRB = GetSRBInterface( LEFT );
			if (pSRB)
			{
				// use correct values
				if (ph_srb) SetPropellantMaxMass( ph_srb, pSRB->SRB_MAX_PROPELLANT_MASS * 2.0 );
				SetThrusterMax0( th_srb[0], pSRB->SRB_THRUST );
				SetThrusterIsp( th_srb[0], pSRB->SRB_ISP0, pSRB->SRB_ISP1 );
				SetThrusterMax0( th_srb[1], pSRB->SRB_THRUST );
				SetThrusterIsp( th_srb[1], pSRB->SRB_ISP0, pSRB->SRB_ISP1 );
			}

			// update masses based on actual prop
			LOXmass = MPS_MANIFOLD_MASS_LOX * GetPropellantLevel( ph_mps ) * 0.01;
			LH2mass = MPS_MANIFOLD_MASS_LH2 * GetPropellantLevel( ph_mps ) * 0.01;
		}

		pT0UmbRef->Connect();

		SetupSound();

		CreateLights();

		psubsystems->RealizeAll();
		pgForward->Realize();
		pgLeft->Realize();
		pgCenter->Realize();
		pgRight->Realize();
		pgOverhead->Realize();
		pgOverheadAft->Realize();
		pgAftPort->Realize();
		pgAft->Realize();
		pgAftStbd->Realize();
		if (!pChecklist->isInitialised()) pChecklist->init();
		if (!HeadlessAcceptance())
		{
			pChecklist->getConnector()->PrepareMarker();
			if (!pFdfBooks) pFdfBooks = new vc::FdfBookRack( this );
			pFdfBooks->Initialize();
			if (vis) pFdfBooks->VisualCreated( vis );
		}

		RealizeSubsystemConnections();

#if _DEBUG
		pgForward->LogPanels("Forward");
		pgLeft->LogPanels("Left");
		pgCenter->LogPanels("Center");
		pgRight->LogPanels("Right");
		pgOverhead->LogPanels("Overhead");
		pgOverheadAft->LogPanels("Aft Overhead");
		pgAftPort->LogPanels("Aft Port");
		pgAft->LogPanels("Aft");
		pgAftStbd->LogPanels("Aft Starboard");
#endif// _DEBUG
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkPostCreation: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkPostCreation" );
		abort();
	}
}

void Atlantis::clbkFocusChanged( bool getfocus, OBJHANDLE hNewVessel, OBJHANDLE hOldVessel )
{
	try
	{
		if (getfocus) {
			oapiDisableMFDMode(MFD_LANDING);
			// no VTOL MFD mode for Atlantis
			//Enable communication overlays
		}
		else
		{
			//Disable all Communication overlays
		}
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkFocusChanged: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkFocusChanged" );
		abort();
	}
}

void Atlantis::clbkPreStep( double simt, double simdt, double mjd )
{
	if (acceptance && acceptance->brake && !acceptance->failed)
	{
		char keys[256] = {};
		keys[OAPI_KEY_COMMA] = keys[OAPI_KEY_PERIOD] = static_cast<char>( 0x80 );
		clbkConsumeDirectKey( keys );
	}
	static bool ___PreStep_flag = false;

	try
	{
		StepProfiler* profile = (options->StepProfile() && options->FlightDataLog()) ? &stepProfiler : nullptr;
		StepProfiler::Scope frameTiming( profile, "Atlantis", "pre", simt );
		if (profile)
		{
			const double wallMs = profile->BeginFrame();
			const double sysdt = oapiGetSysStep();
			const double acc = oapiGetTimeAcceleration();
			if (wallMs >= 100.0 || simdt >= 1.0)
			{
				if (flightlog::Writer* log = RotLog())
					log->Line( "PERF_FRAME pre_simt=%.6f wall_ms=%.3f sysdt_s=%.6f simdt_s=%.6f acc=%.3f", simt, wallMs, sysdt, simdt, acc );
			}
		}
		else stepProfiler.ResetFrame();
		if (pFdfBooks)
		{
			StepProfiler::Scope fdfTiming( profile, "FDF", "pre", simt );
			pFdfBooks->Step( oapiGetSysStep() );
		}
		if (firstStep) {
			// Reconcile once on startup after Orbiter applied scenario BEGIN_MFD (some scenarios only set MODE CRT on 1-2 slots).
			// Never force MFD modes continuously: afterwards the crew/plugins may freely open Checklist MFD, FDO, Settings or built-in MFDs.
			if (mfdID > 0)
			{
				for (int i = 0; i < 11; i++)
					if ((mdus[i] != NULL) && (oapiGetMFDMode( i ) != mfdID)) oapiOpenMFD( mfdID, i );
			}
			UpdateMassAndCoG();// update visual before simulation starts
			if (status == STATE_PRELAUNCH && (nominalLaunchMass <= 0.0 || nominalLaunchMainPropellant <= 0.0))
			{
				nominalLaunchMass = GetMass();
				// Ignition uses the selected motor's complete initial inventory (the SRB thrust table starts at full propellant).
				if (ph_srb) nominalLaunchMass += GetPropellantMaxMass( ph_srb ) - GetPropellantMass( ph_srb );
				nominalLaunchMainPropellant = (std::max)( 0.0, GetETPropellant_B() ) * TANK_MAX_PROPELLANT_MASS / 100.0;
				if (ph_mps) nominalLaunchMainPropellant += GetPropellantMass( ph_mps );
			}

			if (status == STATE_PRELAUNCH)
			{
				// update touchdown points to match height of attachment to pad
				// otherwise, stack will either fall through pad or bounce upwards at T-0
				OBJHANDLE hPad = GetAttachmentStatus(ahHDP);
				if (hPad) {
					VESSEL* v = oapiGetVesselInterface(hPad);
					DWORD count = v->AttachmentCount(false);
					//ATTACHMENTHANDLE ahParent = NULL;
					VECTOR3 parentAttachPos, dir, rot;
					for (DWORD i = 0; i < count; i++) {
						ATTACHMENTHANDLE ah = v->GetAttachmentHandle(false, i);
						if (v->GetAttachmentStatus(ah) == GetHandle()) {
							v->GetAttachmentParams(ah, parentAttachPos, dir, rot);
							break;
						}
					}
					VECTOR3 pt1, pt2, pt3;
					v->GetTouchdownPoints(pt1, pt2, pt3);
					// assume y-axis of pad is in vertical direction and pt1.y==pt2.y==pt3.y
					VECTOR3 pos = POS_HDP - currentCoG;
					double touchdownZ = pt1.y - parentAttachPos.y + pos.z;
					DWORD ntdvtx = 4;
					static TOUCHDOWNVTX tdvtx[4] = {
						{_V( 0, -10, touchdownZ ), 1e5, 1e2, 0.5, 0.005},
						{_V( -7, 7, touchdownZ ), 1e5, 1e2, 0.5, 0.005},
						{_V( 7, 7, touchdownZ ), 1e5, 1e2, 0.5, 0.005},
						{_V( 0, 0, 20 ), 1e5, 1e2, 0.5}
					};
					SetTouchdownPoints( tdvtx, ntdvtx );
				}
			}
		}

		if (!___PreStep_flag)
		{
			oapiWriteLog("(SSV_OV) [INFO] In clbkPreStep");
			___PreStep_flag = true;
		}

		// update MET; needs to be done as early as possible, before subsytem PreStep functions are called
		if (status == STATE_PRELAUNCH) {
			met = 0.0;
		}
		else {
			// calculate MET (in seconds) from MTU
			met = pMTU->GetMETDay(0)*86400.0 + pMTU->GetMETHour(0)*3600.0 + pMTU->GetMETMin(0)*60.0 + pMTU->GetMETSec(0) + pMTU->GetMETMilli(0) / 1000.0;
		}

		// scenarios after liftoff have no ignition of the boosters (RecordLaunch of the RSLS): the time of liftoff for other add-ons (Shuttle FDO MFD) is the current time minus the MET
		if (!launchTimeFileWritten && (status != STATE_PRELAUNCH)) RecordLaunch( oapiGetSimMJD() - (met / 86400.0) );

		StepProfiler::Scope controllerTiming( profile, "controllers", "pre", simt );
		vcai->Run( simdt );
		UpdateControllers( simdt );

		UpdateRCSFlames();// the visible level of the flames of the RCS (with time acceleration)
		controllerTiming.Finish();

		//Stopwatch st, stSub;
		//st.Start();

		//stSub.Start();
		StepProfiler::Scope subsystemTiming( profile, "subsystems", "pre", simt );
		psubsystems->PreStep( simt, simdt, mjd, profile );
		subsystemTiming.Finish();
		// A dark (unpowered) MDU must never sit on Orbiter's blue default MFD screen or another MFD app: an unpowered MDU slot runs CRT
		// so PaintDisplay paints it black (and its emissive is zero). Powered MDUs freely keep any MFD mode chosen by the crew.
		if ( mfdID > 0 )
		{
			for (int i = 0; i < 11; i++)
				if ((mdus[i] != NULL) && !mdus[i]->IsDisplayPowered() && (oapiGetMFDMode( i ) != mfdID)) oapiOpenMFD( mfdID, i );
		}
		StepProfiler::Scope panelTiming( profile, "panels", "pre", simt );
		pgForward->OnPreStep( simt, simdt, mjd );
		pgLeft->OnPreStep( simt, simdt, mjd );
		pgCenter->OnPreStep( simt, simdt, mjd );
		pgRight->OnPreStep( simt, simdt, mjd );
		pgOverhead->OnPreStep( simt, simdt, mjd );
		pgOverheadAft->OnPreStep( simt, simdt, mjd );
		pgAftPort->OnPreStep( simt, simdt, mjd );
		pgAft->OnPreStep( simt, simdt, mjd );
		pgAftStbd->OnPreStep( simt, simdt, mjd );
		panelTiming.Finish();
		StepProfiler::Scope checklistTiming( profile, "checklist", "pre", simt );
		if (pChecklist && pChecklist->isInitialised()) pChecklist->vesselStep( simdt, profile, simt );
		checklistTiming.Finish();
		//double subTime = stSub.Stop();

		// disable all Orbitersim autopilots
		for (int i = NAVMODE_KILLROT; i <= NAVMODE_HOLDALT; i++) DeactivateNavmode(i);


		// RCS: the commands of the DAP select the jets (real jets, valves with delays, tolerances and noise)
		StepProfiler::Scope rcsTiming( profile, "RCS", "pre", simt );
		UpdateRCSJets( simt, simdt );
		rcsTiming.Finish();

		// during launch, turn engine light source on
		if (status <= STATE_STAGE2 && GetSSMEThrustLevel(0) > 1.0) {
			SSMELight->Activate(true);
			SSMELight->SetIntensity(GetSSMEThrustLevel(0) / SSME_MAX_POWER_LEVEL);
		}
		else {
			SSMELight->Activate(false);
		}
		if (status == STATE_STAGE1) {
			SRBLight[0]->Activate(true);
			SRBLight[1]->Activate(true);
		}
		else {
			SRBLight[0]->Activate(false);
			SRBLight[1]->Activate(false);
		}

		//double time=st.Stop();
		//sprintf_s(oapiDebugString(), 256, "PreStep time: %f Subsystem time: %f", time, subTime);
		//oapiWriteLog(oapiDebugString());

		StepProfiler::Scope massTiming( profile, "mass_CG_PMI", "pre", simt );
		if (status > STATE_PRELAUNCH) UpdateMassAndCoG(); // TODO: refine
		massTiming.Finish();

		StepProfiler::Scope logTiming( profile, "rotation_log", "pre", simt );
		// log of the rotation: once a second of simulated time while the rate changes, or every 10 s
		if (flightlog::Writer* rl = RotLog())
		{
			VECTOR3 w;
			GetAngularVel( w );
			const double t = oapiGetSimTime();
			const double dw = length( w - rotLogRates ) * DEG;
			if (((t - rotLogTime) >= 1.0 && (dw > 0.005)) || ((t - rotLogTime) >= 10.0))
			{
				rl->Line( "ROT simt=%.2f acc=%.1f w=%.5f,%.5f,%.5f dw=%.5f mass=%.0f pmi=%.2f,%.2f,%.2f cog=%.3f,%.3f,%.3f", t, oapiGetTimeAcceleration(), w.x * DEG, w.y * DEG, w.z * DEG, dw,
					GetMass(), appliedPMI.x, appliedPMI.y, appliedPMI.z, currentCoG.x, currentCoG.y, currentCoG.z );
				rotLogTime = t;
				rotLogRates = w;
			}
		}

		UpdateVCMove( simdt );

	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkPreStep: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkPreStep" );
		abort();
	}
}

void Atlantis::clbkPostStep( double simt, double simdt, double mjd )
{
	static bool ___PostStep_flag = false;

	try
	{
		StepProfiler* profile = (options->StepProfile() && options->FlightDataLog()) ? &stepProfiler : nullptr;
		StepProfiler::Scope frameTiming( profile, "Atlantis", "post", simt );
		//Stopwatch st, stSub;
		//st.Start();

		StepProfiler::Scope etTiming( profile, "ET_telemetry", "post", simt );
		if (etSepTelemetryTank) LogETSepRelativeState( simt, nullptr );
		etTiming.Finish();
		if (!___PostStep_flag)
		{
			oapiWriteLog("(SSV_OV) [INFO] (Atlantis::clbkPostStep) Entering.");
		}

		if (firstStep) {
			firstStep = false;
			UpdateMassAndCoG(true);
		}

		if (!___PostStep_flag)
		{
			oapiWriteLog("(SSV_OV) [INFO] (Atlantis::clbkPostStep) Processing subsystems.");
		}
		//stSub.Start();
		StepProfiler::Scope subsystemTiming( profile, "subsystems", "post", simt );
		psubsystems->PostStep( simt, simdt, mjd, profile );
		subsystemTiming.Finish();
		StepProfiler::Scope logTiming( profile, "flight_log", "post", simt );
		LogFlightData( simt );
		RunFlightAcceptance( simt, simdt );
		logTiming.Finish();
		//double subTime = stSub.Stop();

		if (!___PostStep_flag)
		{
			oapiWriteLog("(SSV_OV) [INFO] (Atlantis::clbkPostStep) Processing panels.");
		}

		//Panel groups
		StepProfiler::Scope panelTiming( profile, "panels", "post", simt );
		pgForward->OnPostStep(simt, simdt, mjd);
		pgLeft->OnPostStep(simt, simdt, mjd);
		pgCenter->OnPostStep(simt, simdt, mjd);
		pgRight->OnPostStep(simt, simdt, mjd);
		pgOverhead->OnPostStep(simt, simdt, mjd);
		pgOverheadAft->OnPostStep(simt, simdt, mjd);
		pgAftPort->OnPostStep(simt, simdt, mjd);
		pgAft->OnPostStep(simt, simdt, mjd);
		pgAftStbd->OnPostStep(simt, simdt, mjd);
		panelTiming.Finish();
		//stSub.Stop();


		if (!___PostStep_flag)
		{
			oapiWriteLog("(SSV_OV) [INFO] (Atlantis::clbkPostStep) Executing state depending behavior.");
		}

		switch (status) {
		case STATE_PRELAUNCH: // launch configuration
			// check SSME state and trigger liftoff when required
			if (Eq(GetSSMEThrustLevel(0), 0.0, 0.0001))
			{
				if (GetPropellantLevel(ph_mps) > 0.5)
				{
					for (unsigned short i = 0; i < 3; i++)
					{
						if (th_ssme_gox[i] != NULL) {
							SetThrusterLevel(th_ssme_gox[i], 1.0);
						}
					}
				}
				else
				{
					for (unsigned short i = 0; i < 3; i++)
					{
						if (th_ssme_gox[i] != NULL) {
							SetThrusterLevel(th_ssme_gox[i], 0.0);
						}
					}
				}
			}
			else
			{
				if (simTtwang == -1.0)
				{
					simTtwang = simt;
					SoundPlay( pXRSound, SSME_START );
				}

				// play sounds
				if (pRSLS->GetLaunchSequenceAbortFlag())
				{
					// handle pad abort
					if (SoundIsPlaying( pXRSound, SSME_RUNNING )) SoundPlay( pXRSound, SSME_SHUTDOWN );
					SoundStop( pXRSound, SSME_RUNNING );
				}
				else if (!SoundIsPlaying( pXRSound, SSME_START )) SoundPlay( pXRSound, SSME_RUNNING, true );

				for (unsigned short i = 0; i < 3; i++)
				{
					if (th_ssme_gox[i] != NULL) {
						SetThrusterLevel(th_ssme_gox[i], 0.0);
					}
				}

				Twang( simt - simTtwang );
			}
			break;
		case STATE_STAGE1: // SRB's ignited
			// extract current thrust level and propellant level as a function of time
			double thrust_level, prop_level;
			GetSRBInterface( LEFT )->GetSRB_State( met, thrust_level, prop_level, SRBpc );
			for (unsigned short i = 0; i < 2; i++) {
				SetThrusterLevel(th_srb[i], thrust_level);
				SetPropellantMass(ph_srb, prop_level*GetPropellantMaxMass(ph_srb));
			}

			if ((!bSRMsmoke) && (met > 3.5))// add SRM smoke after rising a bit above ground to avoid "particle stream explosion"
			{
				AddSRBExhaust( true );
				bSRMsmoke = true;
			}

			if (met > 15.0)
			{
				slag1 = pow(1.0 - thrust_level, 3);
				slag2 = pow(1.0 - thrust_level, 2);
				slag3 = 1.0 - thrust_level;
			}
			break;
		case STATE_STAGE2: // post SRB separation
			break;
		case STATE_ORBITER: // post tank separation
			if (options->AutoActionLandingGear())
			{
				// deploy gear
				if (GetAltitude( ALTMODE_GROUND ) < 92.44) ManLandingGearDown();
				else if (GetAltitude( ALTMODE_GROUND ) < 609.6) ManLandingGearArm();
			}

			break;
		}

		// ----------------------------------------------------------
		// Animate payload bay cameras.
		// ----------------------------------------------------------
		if (VCMode >= VC_PLBCAMA && VCMode <= VC_RMSCAM) {
			if (bPLBCamPanLeft_Man) {
				PLBCamPanLeft_Man.SetLine();
				PLBCamPanRight_Man.ResetLine();
			}
			else if (bPLBCamPanRight_Man) {
				PLBCamPanLeft_Man.ResetLine();
				PLBCamPanRight_Man.SetLine();
			}
			else {
				PLBCamPanLeft_Man.ResetLine();
				PLBCamPanRight_Man.ResetLine();
			}

			if (bPLBCamTiltUp_Man) {
				PLBCamTiltUp_Man.SetLine();
				PLBCamTiltDown_Man.ResetLine();
			}
			else if (bPLBCamTiltDown_Man) {
				PLBCamTiltUp_Man.ResetLine();
				PLBCamTiltDown_Man.SetLine();
			}
			else {
				PLBCamTiltUp_Man.ResetLine();
				PLBCamTiltDown_Man.ResetLine();
			}
		}

		// ----------------------------------------------------------
		// VC position label display
		// ----------------------------------------------------------
		if (fTimeCameraLabel > 0.0)
		{
			fTimeCameraLabel -= simdt;
			if (fTimeCameraLabel <= 0.0)
			{
				oapiAnnotationSetText( nhCameraLabel, NULL );
			}
		}

		//double time=st.Stop();
		//sprintf_s(oapiDebugString(), 256, "PostStep time: %f", time);
		//oapiWriteLog(oapiDebugString());


		// Calculations used to modulate the alpha level (AKA visibility) of the entry plasma mesh
		/*{
			double dens = GetAtmDensity();
			double speed = GetAirspeed();
			double flux = (dens * pow( speed, 4 )) / 1e11;
			double heating_factor = flux - 0.5;
			double heating_scalar = range( 0, heating_factor, 1 );
			//sprintf( oapiDebugString(), "%f %f", flux, heating_scalar );
		}*/

		//double time = st.Stop();
		//sprintf_s(oapiDebugString(), 256, "PostStep time: %f Subsystem time: %f", time, subTime);

		if (!___PostStep_flag)
		{
			oapiWriteLog("(SSV_OV) [INFO] (Atlantis::clbkPostStep) Leaving.");
			___PostStep_flag = true;
		}
		frameTiming.Finish();
		if (profile)
		{
			StepProfiler::Scope outputTiming( profile, "profile_output", "post", simt );
			const auto records = profile->TakeRecords();
			if (flightlog::Writer* log = RotLog())
			{
				for (const auto& record : records)
				{
					if (record.peak) log->Line( "PERF_PEAK simt=%.6f acc=%.1f subsystem=%s phase=%s ms=%.3f", record.simt, oapiGetTimeAcceleration(), record.name.c_str(), record.phase.c_str(), record.maximum );
					else log->Line( "PERF_WINDOW simt=%.6f acc=%.1f subsystem=%s phase=%s n=%zu p50_ms=%.3f p95_ms=%.3f p99_ms=%.3f max_ms=%.3f", record.simt, oapiGetTimeAcceleration(), record.name.c_str(), record.phase.c_str(), record.count, record.p50, record.p95, record.p99, record.maximum );
				}
			}
		}

	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkPostStep: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkPostStep" );
		abort();
	}
}

bool Atlantis::clbkPlaybackEvent( double simt, double event_t, const char* event_type, const char* event )
{
	try
	{
		if (!_stricmp( event_type, "VCM" ))
		{
			int id, ev;
			double x, y, z;
			if (sscanf_s( event, "%d %d %lf %lf %lf", &id, &ev, &x, &y, &z ) == 5)
			{
				VECTOR3 p = _V( x, y, z );
				clbkVCMouseEvent( id, ev, p );
				return true;
			}
		}
		else if (!_stricmp( event_type, "KEY" ))
		{
			unsigned int key;
			int down, mods;
			if (sscanf_s( event, "%u %d %d", &key, &down, &mods ) == 3)
			{
				char kstate[256] = {0};
				if (mods & 1) kstate[OAPI_KEY_LCONTROL] = (char)0x80;
				if (mods & 2) kstate[OAPI_KEY_LSHIFT] = (char)0x80;
				if (mods & 4) kstate[OAPI_KEY_LALT] = (char)0x80;
				clbkConsumeBufferedKey( key, down != 0, kstate );
				return true;
			}
		}
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [ERROR] Exception in clbkPlaybackEvent" );
	}

	return false;
}

void Atlantis::clbkVisualCreated( VISHANDLE vis, int refcount )
{
	try
	{
		StepProfiler::Scope visualTiming( (options->StepProfile() && options->FlightDataLog()) ? &stepProfiler : nullptr,
			"visual_create", "graphics", oapiGetSimTime() );
		oapiWriteLog("(SSV_OV) [INFO] (Atlantis::clbkVisualCreated) Entered.");
		if (refcount > 1) return; // we don't support more than one visual per object
		this->vis = vis;
		if (pFdfBooks) pFdfBooks->VisualCreated( vis );
		cabinBrightnessDirty = true;

		// get device-specific mesh handles
		hDevOrbiterMesh = GetDevMesh( vis, mesh_orbiter );
		hDevOrbiterVCExternalMesh = GetDevMesh( vis, mesh_vcexternal );
		hDevVerticalTailMesh = GetDevMesh( vis, mesh_verticaltail );
		oapiWriteLog("(SSV_OV) [INFO] GETTING DEVMESH");

		// update attachments to position them correctly in first time step
		if (pRMS) pRMS->UpdateAttachment();
		if (pPLMPM) pPLMPM->UpdateAttachment();
		if (pASE_IUS) pASE_IUS->UpdateAttachment();
		if (pCISS) pCISS->UpdateAttachment();
		for (unsigned int i = 0; i < 5; i++) if (pActiveLatches[i]) pActiveLatches[i]->CreateAttachment();
		pPayloadBay->CreateAttachments();

		// update default textures
		if (!pMission->GetOrbiterTextureName().empty()) UpdateOrbiterTexture( pMission->GetOrbiterTextureName() );
		if (!pMission->GetLOMSPodTextureName().empty()) UpdateLOMSPodTexture( pMission->GetLOMSPodTextureName() );
		if (!pMission->GetROMSPodTextureName().empty()) UpdateROMSPodTexture( pMission->GetROMSPodTextureName() );
		UpdateAftBulkheadTexture( pMission->GetOrbiter() );

		// hide unused PLBD hinge fairings
		GROUPEDITSPEC grpSpec;
		grpSpec.flags = GRPEDIT_SETUSERFLAG;
		grpSpec.UsrFlag = 0x00000003; // hide group and shadow
		if (pMission->GetPLBDHingeFairings() == 0)
		{
			oapiEditMeshGroup( hDevOrbiterMesh, GRP_PLBD_HINGE_DOUBLE_FAIRING_AFT, &grpSpec );
			oapiEditMeshGroup( hDevOrbiterMesh, GRP_PLBD_HINGE_SINGLE_FAIRING_FWD, &grpSpec );
			oapiEditMeshGroup( hDevOrbiterMesh, GRP_PLBD_HINGE_SINGLE_FAIRING_AFT, &grpSpec );
		}
		else if (pMission->GetPLBDHingeFairings() == 1) oapiEditMeshGroup( hDevOrbiterMesh, GRP_PLBD_HINGE_SINGLE_FAIRING_FWD, &grpSpec );
		else /*if (pMission->GetPLBDHingeFairings() == 2)*/ oapiEditMeshGroup( hDevOrbiterMesh, GRP_PLBD_HINGE_DOUBLE_FAIRING_AFT, &grpSpec );

		// hide unused chin panel
		if (pMission->GetChinPanel()) oapiEditMeshGroup( hDevOrbiterMesh, GRP_CHIN_PANEL_HRSI, &grpSpec );
		else oapiEditMeshGroup( hDevOrbiterMesh, GRP_CHIN_PANEL_RCC, &grpSpec );

		// handle window seals of "The Penguin"
		if (pMission->GetOrbiter() == "Columbia")
		{
			oapiWriteLog( "(SSV_OV) [INFO] Set OV-102 window seals" );
			DEVMESHHANDLE hMesh = GetDevMesh( vis, mesh_vcexternal );
			MATERIAL mat;
			oapiMeshMaterial( hMesh, MAT_PURGESEAL_VCEXT, &mat );
			mat.diffuse.r = 0.666667f;
			mat.diffuse.g = 0.160784f;
			mat.diffuse.b = 0.090196f;
			mat.ambient.r = 0.666667f;
			mat.ambient.g = 0.160784f;
			mat.ambient.b = 0.090196f;
			mat.emissive.r = 0.666667f;
			mat.emissive.g = 0.160784f;
			mat.emissive.b = 0.090196f;
			oapiSetMaterial( hMesh, MAT_PURGESEAL_VCEXT, &mat );
		}

		oapiWriteLog( "(SSV_OV) [INFO] Calling subsystems VisualCreated" );
		psubsystems->VisualCreated( vis );

		// update UVs for talkbacks and lights
		oapiWriteLog( "(SSV_OV) [INFO] Started Panels VisualCreated" );
		pgForward->VisualCreated();
		pgLeft->VisualCreated();
		pgCenter->VisualCreated();
		pgRight->VisualCreated();
		pgOverhead->VisualCreated();
		pgOverheadAft->VisualCreated();
		pgAftPort->VisualCreated();
		pgAft->VisualCreated();
		pgAftStbd->VisualCreated();
		oapiWriteLog( "(SSV_OV) [INFO] Ended Panels VisualCreated" );

		psubsystems->Animate();// for first timestep (clbkAnimate doesn't run in the first timestep: https://www.orbiter-forum.com/project.php?issueid=1353)

		oapiWriteLog("(SSV_OV) [INFO] (Atlantis::clbkVisualCreated) Leaving.");
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkVisualCreated: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkVisualCreated" );
		abort();
	}
}

void Atlantis::clbkVisualDestroyed( VISHANDLE vis, int refcount )
{
	try
	{
		if (pFdfBooks) pFdfBooks->VisualDestroyed( vis );
		if (this->vis == vis) this->vis = NULL;
		hDevOrbiterMesh = NULL;
		hDevOrbiterVCExternalMesh = NULL;
		hDevVerticalTailMesh = NULL;
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkVisualDestroyed: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkVisualDestroyed" );
		abort();
	}
}

void Atlantis::clbkAnimate( double simt )
{
	try
	{
		StepProfiler::Scope animationTiming( (options->StepProfile() && options->FlightDataLog()) ? &stepProfiler : nullptr,
			"animation", "graphics", simt );
		// this will only be called if at least one subsystem calls RegisterAnimation()
		psubsystems->Animate();
		return;
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkAnimate: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkAnimate" );
		abort();
	}
}

int Atlantis::clbkConsumeDirectKey( char* kstate )
{
	try
	{
		if (pFdfBooks && pFdfBooks->IsAdjusting())
		{
			// kneeboard position adjustment mode: direct wheel-brake keys and RMS Shift fine flag do not reach the vehicle
			RESETKEY( kstate, OAPI_KEY_COMMA );
			RESETKEY( kstate, OAPI_KEY_PERIOD );
			RESETKEY( kstate, OAPI_KEY_LSHIFT );
			RESETKEY( kstate, OAPI_KEY_RSHIFT );
			LeftBrake_Input = 0.0;
			RightBrake_Input = 0.0;
			rmsFineKey = false;
			return 0;
		}
		if (KEYDOWN(kstate, OAPI_KEY_COMMA))
		{
			RESETKEY(kstate, OAPI_KEY_COMMA);// prevent default processing of the key
			LeftBrake_Input = 1.0;
		}
		else LeftBrake_Input = 0.0;

		if (KEYDOWN(kstate, OAPI_KEY_PERIOD))
		{
			RESETKEY(kstate, OAPI_KEY_PERIOD);// prevent default processing of the key
			RightBrake_Input = 1.0;
		}
		else RightBrake_Input = 0.0;

		// Shift = fine adjustment of the arm: it is a flag only, the default processing of Orbiter (numpad) does not see the key
		rmsFineKey = ControlRMS && KEYMOD_SHIFT( kstate ) && !KEYMOD_CONTROL( kstate ) && !KEYMOD_ALT( kstate );
		if (rmsFineKey)
		{
			RESETKEY( kstate, OAPI_KEY_LSHIFT );
			RESETKEY( kstate, OAPI_KEY_RSHIFT );
		}
		return 0;
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkConsumeDirectKey: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkConsumeDirectKey" );
		abort();
	}
}

int Atlantis::clbkConsumeBufferedKey( DWORD key, bool down, char* kstate )
{
	try
	{
		if (pFdfBooks && pFdfBooks->OnKey( key,down,kstate )) return 1;
		// record the keys that operate the vehicle (RMS controls), so they are shown in playback
		if (Recording() && !Playback() && (!down || KEYMOD_CONTROL( kstate )) && ((key == OAPI_KEY_RETURN) || (key == OAPI_KEY_BACK) || (key == OAPI_KEY_O) || (key == OAPI_KEY_Y) || (key == OAPI_KEY_A) || (key == OAPI_KEY_G)))
		{
			char cbuf[64];
			sprintf_s( cbuf, 64, "%u %d %d", (unsigned int)key, down ? 1 : 0, 1 | (KEYMOD_SHIFT( kstate ) ? 2 : 0) | (KEYMOD_ALT( kstate ) ? 4 : 0) );
			RecordEvent( "KEY", cbuf );
		}

		if (!down)
		{
			// the keys that move the head
			switch (key)
			{
				case OAPI_KEY_UP: vcMoveKey[0] = false; break;
				case OAPI_KEY_DOWN: vcMoveKey[1] = false; break;
				case OAPI_KEY_LEFT: vcMoveKey[2] = false; break;
				case OAPI_KEY_RIGHT: vcMoveKey[3] = false; break;
				case OAPI_KEY_INSERT: vcMoveKey[4] = false; break;
				case OAPI_KEY_DELETE: vcMoveKey[5] = false; break;
			}
		}

		// with the arm controlled Shift only means the fine adjustment (the trim of the RHC is of the RCS)
		const bool shiftFine = ControlRMS && KEYMOD_SHIFT( kstate ) && !KEYMOD_CONTROL( kstate ) && !KEYMOD_ALT( kstate );

		if (!down) {
			if (KEYMOD_ALT(kstate)) {
				if (VCMode >= VC_PLBCAMA && VCMode <= VC_RMSCAM) {
					switch (key) {
					case OAPI_KEY_LEFT:
						bPLBCamPanLeft_Man = false;
						return 1;
					case OAPI_KEY_RIGHT:
						bPLBCamPanRight_Man = false;
						return 1;
					case OAPI_KEY_UP:
						bPLBCamTiltUp_Man = false;
						return 1;
					case OAPI_KEY_DOWN:
						bPLBCamTiltDown_Man = false;
						return 1;
					default:
						return 0;
					}
				}
			}
			else if (KEYMOD_SHIFT(kstate) && !shiftFine)
			{
				switch (key)
				{
					case OAPI_KEY_UP:
						RHC_TrimDown = false;
						return 1;
					case OAPI_KEY_LEFT:
						RHC_TrimLeft = false;
						return 1;
					case OAPI_KEY_RIGHT:
						RHC_TrimRight = false;
						return 1;
					case OAPI_KEY_DOWN:
						RHC_TrimUp = false;
						return 1;
				}
			}
			else if (!KEYMOD_ALT(kstate) && (!KEYMOD_SHIFT(kstate) || shiftFine)) { // Ctrl or unmodified (Shift: fine adjustment of the arm)
				switch (key) {
				case OAPI_KEY_LEFT:
				case OAPI_KEY_RIGHT:
					THC_AltInput.y = 0.0;
					return 1;
				case OAPI_KEY_INSERT:
				case OAPI_KEY_DELETE:
					THC_AltInput.x = 0.0;
					return 1;
				case OAPI_KEY_UP:
				case OAPI_KEY_DOWN:
					THC_AltInput.z = 0.0;
					return 1;
				case OAPI_KEY_RETURN:
				case OAPI_KEY_BACK:
					RMSGrapple.ResetLine();
					RMSRelease.ResetLine();
					return 1;
				case OAPI_KEY_Y:
					RMSRateHold.ResetLine();
					return 1;
				case OAPI_KEY_K:
				case OAPI_KEY_L:
					RPTA_Input = 0.0;
					return 1;
				case OAPI_KEY_MINUS:
					SBTCTO_Input = false;
					return 1;
				default:
					return 0;
				}
			}
		}

		if (KEYMOD_CONTROL(kstate)) {
			// Ctrl+Up, Left, Right move the head to the positions of SetCameraMovement; stations without them (cameras, middeck, airlock) would take the old ones
			if (!vcFreeMove && !KEYMOD_ALT( kstate ) && !KEYMOD_SHIFT( kstate ) && ((key == OAPI_KEY_UP) || (key == OAPI_KEY_LEFT) || (key == OAPI_KEY_RIGHT)) &&
				((VCMode == VC_MIDDECK) || (VCMode == VC_EXT_AL) || ((VCMode >= VC_DOCKCAM) && (VCMode <= VC_LEECAM)))) return 1;
			// free movement of the head in the cockpit (the key is a setting, because the arrows are used by the THC)
			if (down && options->VCFreeMove() && (key == freemove::ToggleKey( options->VCFreeMoveKey() )))
			{
				if (oapiCameraInternal() && freemove::StationAllowsMove( VCMode, VC_DOCKCAM, VC_LEECAM, VC_EXT_AL ))
				{
					vcFreeMove = !vcFreeMove;
					if (!vcFreeMove) ResetVCMove();
					char label[96];
					sprintf_s( label, sizeof( label ), vcFreeMove ? "Free movement: arrows, Ins/Del (%s to end)" : "Free movement off", settings::FREE_MOVE_KEYS[options->VCFreeMoveKey()] );
					DisplayCameraLabel( label );
					return 1;
				}
				return 0;
			}
			switch (key)
			{
			case OAPI_KEY_D:// declutter in the flight deck; still prevent "manual" undocking elsewhere
				if (!KEYMOD_ALT( kstate ) && !KEYMOD_SHIFT( kstate ) && oapiCameraInternal())
				{
					if (VCMode == VC_CDR) vcai->Command( 1 );
					else if (VCMode == VC_PLT) vcai->Command( 2 );
				}
				return 1;
			case OAPI_KEY_G:
				ManLandingGearArm();
				return 1;
			case OAPI_KEY_A:
				if (pRMS && KEYMOD_SHIFT(kstate))
				{
					// Ctrl+Shift+A: the computer supported modes of the arm run in the software of the GPC (PDRS) or in the arm (old control)
					options->Set( settings::RMS_VIA_GPC, options->RMSViaGPC() ? 0.0 : 1.0 );
					options->SaveUser();
					DisplayCameraLabel( options->RMSViaGPC() ? "RMS modes: GPC software (PDRS, SM OPS 2)" : "RMS modes: direct control (no GPC)" );
					return 1;
				}
				if (pRMS)
				{
					RMSControlOverride = !RMSControlOverride;
					UpdateRMSControl();
					DisplayCameraLabel( ControlRMS ? TEXT_RMSCONTROL : TEXT_RCSCONTROL );
					return 1;
				}
				else return 0;
			case OAPI_KEY_O:
				if (RMSCoarseRateIn) RMSCoarseRateOut.ResetLine();
				else RMSCoarseRateOut.SetLine();
				return 1;
			case OAPI_KEY_RETURN:
				RMSGrapple.SetLine();
				RMSRelease.ResetLine();
				return 1;
			case OAPI_KEY_BACK:
				RMSGrapple.ResetLine();
				RMSRelease.SetLine();
				return 1;
			case OAPI_KEY_Y:// RATE HOLD pushbutton of the RMS RHC
				RMSRateHold.SetLine();
				return 1;
				case OAPI_KEY_R:// ATT REF pushbutton: the current attitude is the reference of the position REF of the ADI
					if (pIDP[0] != NULL) pIDP[0]->SetADIReference();
					return 1;
			case OAPI_KEY_J:// live view of the game controllers; with Shift: take the current position of the axes as center
				if (KEYMOD_SHIFT( kstate ))
				{
					if (pHC) pHC->CalibrateCenters();
				}
				else hcView = !hcView;
				return 1;
			case OAPI_KEY_W:// write the current RMS POR position and attitude to the log (auto sequence point)
				if (pRMS) pRMS->LogPOR();
				return 1;
#if _DEBUG
			case OAPI_KEY_2:
				oapiSetShowGrapplePoints( !oapiGetShowGrapplePoints() );
				return 1;
			case OAPI_KEY_3:
				pgForward->ToggleCoordinateDisplayMode();
				pgLeft->ToggleCoordinateDisplayMode();
				pgCenter->ToggleCoordinateDisplayMode();
				pgRight->ToggleCoordinateDisplayMode();
				pgOverhead->ToggleCoordinateDisplayMode();
				pgOverheadAft->ToggleCoordinateDisplayMode();
				pgAftPort->ToggleCoordinateDisplayMode();
				pgAft->ToggleCoordinateDisplayMode();
				pgAftStbd->ToggleCoordinateDisplayMode();
				sprintf_s(oapiDebugString(), 256, "COORDINATE DISPLAY MODE");
				return 1;
#endif// _DEBUG
			}
		}
		else if (KEYMOD_ALT(kstate)) {
			if (VCMode >= VC_PLBCAMA && VCMode <= VC_RMSCAM) {
				switch (key) {
				case OAPI_KEY_LEFT:
					bPLBCamPanLeft_Man = true;
					return 1;
				case OAPI_KEY_RIGHT:
					bPLBCamPanRight_Man = true;
					return 1;
				case OAPI_KEY_UP:
					bPLBCamTiltUp_Man = true;
					return 1;
				case OAPI_KEY_DOWN:
					bPLBCamTiltDown_Man = true;
					return 1;
				default:
					return 0;
				}
			}
		}
		else if (KEYMOD_SHIFT(kstate) && !shiftFine)
		{
			switch (key)
			{
				case OAPI_KEY_UP:
					RHC_TrimDown = true;
					return 1;
				case OAPI_KEY_LEFT:
					RHC_TrimLeft = true;
					return 1;
				case OAPI_KEY_RIGHT:
					RHC_TrimRight = true;
					return 1;
				case OAPI_KEY_DOWN:
					RHC_TrimUp = true;
					return 1;
			}
		}
		else /*if (!KEYMOD_SHIFT(kstate) && !KEYMOD_ALT(kstate))*/ { // unmodified keys (and Shift: fine adjustment of the arm)
			if (vcFreeMove)
			{
				switch (key)
				{
					case OAPI_KEY_UP: vcMoveKey[0] = true; return 1;
					case OAPI_KEY_DOWN: vcMoveKey[1] = true; return 1;
					case OAPI_KEY_LEFT: vcMoveKey[2] = true; return 1;
					case OAPI_KEY_RIGHT: vcMoveKey[3] = true; return 1;
					case OAPI_KEY_INSERT: vcMoveKey[4] = true; return 1;
					case OAPI_KEY_DELETE: vcMoveKey[5] = true; return 1;
				}
			}
			switch (key) {
				/*case OAPI_KEY_TAB:
					pCommModeHandler->EnterCommMode();
					break;*/
			case OAPI_KEY_K:
				RPTA_Input = -1.0;
				return 1;
			case OAPI_KEY_L:
				RPTA_Input = 1.0;
				return 1;
			case OAPI_KEY_G:
				ManLandingGearDown();
				return 1;
			case OAPI_KEY_LEFT:
				THC_AltInput.y = -1.0;
				return 1;
			case OAPI_KEY_RIGHT:
				THC_AltInput.y = 1.0;
				return 1;
			case OAPI_KEY_INSERT:
				THC_AltInput.x = 1.0;
				return 1;
			case OAPI_KEY_DELETE:
				THC_AltInput.x = -1.0;
				return 1;
			case OAPI_KEY_UP:
				THC_AltInput.z = -1.0;
				return 1;
			case OAPI_KEY_DOWN:
				THC_AltInput.z = 1.0;
				return 1;
			case OAPI_KEY_MULTIPLY: // NUMPAD *
				for (int i = 0; i < 3; i++) SSMEPBAnalog[i].SetLine();
				return 0; // this key is used by Orbitersim, so make sure Orbitersim processes it as well
			case OAPI_KEY_ADD:
				SBTC_Input = -0.05;// back
				return 0;
			case OAPI_KEY_SUBTRACT:
				SBTC_Input = 0.05;// forward
				return 1;
			case OAPI_KEY_MINUS:
				SBTCTO_Input = true;
				return 1;
			case OAPI_KEY_D:
				if (VCMode == VC_CDR) vcai->Command( 1 );
				else if (VCMode == VC_PLT) vcai->Command( 2 );
				return 1;
			}
		}
		return 0;
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkConsumeBufferedKey: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkConsumeBufferedKey" );
		abort();
	}
}

bool Atlantis::clbkLoadGenericCockpit( void )
{
	try
	{
		SetCameraOffset(_V(orbiter_ofs.x - 0.67, orbiter_ofs.y + 2.55, orbiter_ofs.z + 14.4));
		SetCameraDefaultDirection(_V(0, 0, 1));
		return true;
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkLoadGenericCockpit: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkLoadGenericCockpit" );
		abort();
	}
}

static bool RhcBfsView( int mode )
{
	return (mode == VC_CDR) || (mode == VC_PLT) || (mode == VC_PANELL4) || (mode == VC_PANELR4) || (mode == VC_MS1) || (mode == VC_MS2);
}

void Atlantis::UpdateRhcBfsHitboxes( void )
{
	// The actual BFS_MODE cap is horizontal in the neutral RHC, not on its forward face.
	// Follow the pitch, yaw and roll hierarchy used by DefineAnimations; the sphere also covers the cap rim.
	for (unsigned int side = 0; side < 2; side++)
	{
		const double shift = 1.202 * side;
		const VECTOR3 pitchPivot = _V( side ? 0.602365 : -0.599696, 1.93197, 14.348 );
		const VECTOR3 yawPivot = _V( -0.599696 + shift, 0.0, 14.348 );
		const VECTOR3 rollPivot = _V( -0.599696 + shift, 1.81767, 14.348 );
		const double* ctrl = side ? RightRHC : LeftRHC;
		VECTOR3 center = _V( -0.593906 + shift, 2.039, 14.3709 );
		center = pitchPivot + RotateVector( _V( -0.965926, 0.0, -0.258819 ), ctrl[0] * 24.3 * RAD, center - pitchPivot );
		center = yawPivot + RotateVector( _V( 0.0, 1.0, 0.0 ), ctrl[2] * 14.3 * RAD, center - yawPivot );
		center = rollPivot + RotateVector( _V( 0.258819, 0.0, -0.965926 ), ctrl[1] * 24.3 * RAD, center - rollPivot );
		oapiVCSetAreaClickmode_Spherical( side ? AID_RHC_BFS_R : AID_RHC_BFS_L, center + GetOrbiterCoGOffset() + VC_OFFSET, 0.012 );
	}
}

bool Atlantis::clbkLoadVC( int id )
{
	try
	{
		bool ok = false;
		bool bUpdateVC = false;

		// initially use cockpit position loaded from scenario instead of default position
		if (!firstStep) VCMode = id;

		//Reset Clip Radius settings
		SetClipRadius(0.0);

		switch (VCMode)
		{
			case VC_CDR: // commander position
				DisplayCameraLabel( VC_LBL_CDR );
				SetCameraOffset( orbiter_ofs + VC_OFFSET + VC_POS_CDR );
				SetCameraDefaultDirection( VC_DIR_CDR );
				SetVCRotationRange( 144 * RAD, 144 * RAD, 100 * RAD, 75 * RAD );
				SetCameraMovement( VC_OFS_CDR_F, VC_AZ_CDR_F, VC_EL_CDR_F, VC_OFS_CDR_L, VC_AZ_CDR_L, VC_EL_CDR_L, VC_OFS_CDR_R, VC_AZ_CDR_R, VC_EL_CDR_R );

				if (bHasODS) oapiVCSetNeighbours(VC_PANELL4, VC_PLT, VC_DOCKCAM, VC_MS2);
				else oapiVCSetNeighbours(VC_PANELL4, VC_PLT, VC_PLBCAMA, VC_MS2);

				huds.hudcnt = orbiter_ofs + VC_OFFSET + VC_HUDPOS_CDR;

				pgForward->RegisterVC();
				pgLeft->RegisterVC();
				pgCenter->RegisterVC();
				pgOverhead->RegisterVC();

				ok = true;
				bUpdateVC = true;
				break;
			case VC_PLT: // pilot position
				DisplayCameraLabel( VC_LBL_PLT );
				SetCameraOffset( orbiter_ofs + VC_OFFSET + VC_POS_PLT );
				SetCameraDefaultDirection( VC_DIR_PLT );
				SetVCRotationRange( 144 * RAD, 144 * RAD, 100 * RAD, 75 * RAD );
				SetCameraMovement( VC_OFS_PLT_F, VC_AZ_PLT_F, VC_EL_PLT_F, VC_OFS_PLT_L, VC_AZ_PLT_L, VC_EL_PLT_L, VC_OFS_PLT_R, VC_AZ_PLT_R, VC_EL_PLT_R );

				if (bHasODS) oapiVCSetNeighbours( VC_CDR, VC_PANELR4, VC_DOCKCAM, VC_MS1 );
				else oapiVCSetNeighbours( VC_CDR, VC_PANELR4, VC_PLBCAMD, VC_MS1 );

				huds.hudcnt = orbiter_ofs + VC_OFFSET + VC_HUDPOS_PLT;

				pgForward->RegisterVC();
				pgCenter->RegisterVC();
				pgRight->RegisterVC();
				pgOverhead->RegisterVC();

				ok = true;
				bUpdateVC = true;
				break;
			case VC_PANELR4:
				DisplayCameraLabel( VC_LBL_PANELR4 );
				SetCameraOffset( orbiter_ofs + VC_OFFSET + VC_POS_PANELR4 );
				SetCameraDefaultDirection( VC_DIR_PANELR4, VC_TILT_PANELR4 );
				SetVCRotationRange( 30 * RAD, 30 * RAD, 20 * RAD, 40 * RAD );
				SetCameraMovement( VC_OFS_PANELR4_F, VC_AZ_PANELR4_F, VC_EL_PANELR4_F, VC_OFS_PANELR4_L, VC_AZ_PANELR4_L, VC_EL_PANELR4_L, VC_OFS_PANELR4_R, VC_AZ_PANELR4_R, VC_EL_PANELR4_R );

				if (bHasODS) oapiVCSetNeighbours( VC_PLT, VC_STBDSTATION, VC_DOCKCAM, VC_MS1 );
				else oapiVCSetNeighbours( VC_PLT, VC_STBDSTATION, VC_PLBCAMD, VC_MS1 );

				pgForward->RegisterVC();
				pgCenter->RegisterVC();
				pgRight->RegisterVC();
				pgOverhead->RegisterVC();

				ok = true;
				bUpdateVC = true;
				break;
			case VC_PANELL4:
				DisplayCameraLabel( VC_LBL_PANELL4 );
				SetCameraOffset( orbiter_ofs + VC_OFFSET + VC_POS_PANELL4 );
				SetCameraDefaultDirection( VC_DIR_PANELL4, VC_TILT_PANELL4 );
				SetVCRotationRange( 30 * RAD, 30 * RAD, 20 * RAD, 40 * RAD );
				SetCameraMovement( VC_OFS_PANELL4_F, VC_AZ_PANELL4_F, VC_EL_PANELL4_F, VC_OFS_PANELL4_L, VC_AZ_PANELL4_L, VC_EL_PANELL4_L, VC_OFS_PANELL4_R, VC_AZ_PANELL4_R, VC_EL_PANELL4_R );

				if (bHasODS) oapiVCSetNeighbours( VC_PORTSTATION, VC_CDR, VC_DOCKCAM, VC_MS2 );
				else oapiVCSetNeighbours( VC_PORTSTATION, VC_CDR, VC_PLBCAMD, VC_MS2 );

				pgForward->RegisterVC();
				pgLeft->RegisterVC();
				pgCenter->RegisterVC();
				pgOverhead->RegisterVC();

				ok = true;
				bUpdateVC = true;
				break;
			case VC_STBDSTATION:
				DisplayCameraLabel( VC_LBL_STBDSTATION );
				SetCameraOffset( VC_OFFSET + VC_POS_STBDSTATION + orbiter_ofs );
				SetCameraDefaultDirection( VC_DIR_STBDSTATION );
				SetVCRotationRange( 144 * RAD, 144 * RAD, 72 * RAD, 72 * RAD );
				SetCameraMovement( VC_OFS_STBDSTATION_F, VC_AZ_STBDSTATION_F, VC_EL_STBDSTATION_F, VC_OFS_STBDSTATION_L, VC_AZ_STBDSTATION_L, VC_EL_STBDSTATION_L, VC_OFS_STBDSTATION_R, VC_AZ_STBDSTATION_R, VC_EL_STBDSTATION_R );

				if (bHasODS) oapiVCSetNeighbours( VC_PLT, VC_AFTPILOT, VC_DOCKCAM, VC_AFTWORKSTATION );
				else oapiVCSetNeighbours( VC_PLT, VC_AFTPILOT, VC_PLBCAMD, VC_AFTWORKSTATION );

				pgOverheadAft->RegisterVC();
				pgAft->RegisterVC();
				pgAftStbd->RegisterVC();

				ok = true;
				bUpdateVC = true;
				break;
			case VC_LEECAM: //RMS End Effector Camera
				if (pRMS)
				{
					DisplayCameraLabel( VC_LBL_LEECAM );
					oapiVCSetNeighbours( VC_RMSCAM, -1, -1, VC_RMSSTATION );

					ok = true;
				}
				else ok = false;
				break;
			case VC_RMSCAM:
				if (pRMS)
				{
					DisplayCameraLabel( VC_LBL_ELBOWCAM );
					oapiVCSetNeighbours( -1, VC_LEECAM, -1, VC_RMSSTATION );
					ok = true;
				}
				else ok = false;
				break;
			case VC_PLBCAMA:
				DisplayCameraLabel( VC_LBL_PLBCAMA );
				if (bHasODS)
				{
					if (pRMS) oapiVCSetNeighbours( VC_PLBCAMD, VC_PLBCAMB, VC_LEECAM, VC_DOCKCAM );
					else oapiVCSetNeighbours( VC_PLBCAMD, VC_PLBCAMB, -1, VC_DOCKCAM );
				}
				else if (pRMS) oapiVCSetNeighbours( VC_PLBCAMD, VC_PLBCAMB, VC_LEECAM, VC_RMSSTATION );
				else oapiVCSetNeighbours( VC_PLBCAMD, VC_PLBCAMB, -1, VC_RMSSTATION );

				ok = true;
				break;
			case VC_PLBCAMB:
				DisplayCameraLabel( VC_LBL_PLBCAMB );
				if (bHasODS)
				{
					if (pRMS) oapiVCSetNeighbours( VC_PLBCAMA, VC_PLBCAMC, VC_LEECAM, VC_DOCKCAM );
					else oapiVCSetNeighbours( VC_PLBCAMA, VC_PLBCAMC, -1, VC_DOCKCAM );
				}
				else if (pRMS) oapiVCSetNeighbours( VC_PLBCAMA, VC_PLBCAMC, VC_LEECAM, VC_RMSSTATION );
				else oapiVCSetNeighbours( VC_PLBCAMA, VC_PLBCAMC, -1, VC_RMSSTATION );

				ok = true;
				break;
			case VC_PLBCAMC:
				DisplayCameraLabel( VC_LBL_PLBCAMC );
				if (bHasODS)
				{
					if (pRMS) oapiVCSetNeighbours( VC_PLBCAMB, VC_PLBCAMD, VC_LEECAM, VC_DOCKCAM );
					else oapiVCSetNeighbours( VC_PLBCAMB, VC_PLBCAMD, -1, VC_DOCKCAM );
				}
				else if (pRMS) oapiVCSetNeighbours( VC_PLBCAMB, VC_PLBCAMD, VC_LEECAM, VC_AFTPILOT );
				else oapiVCSetNeighbours( VC_PLBCAMB, VC_PLBCAMD, -1, VC_AFTPILOT );

				ok = true;
				break;
			case VC_PLBCAMD:
				DisplayCameraLabel( VC_LBL_PLBCAMD );
				if (bHasODS)
				{
					if (pRMS) oapiVCSetNeighbours( VC_PLBCAMC, VC_PLBCAMA, VC_LEECAM, VC_DOCKCAM );
					else oapiVCSetNeighbours( VC_PLBCAMC, VC_PLBCAMA, -1, VC_DOCKCAM );
				}
				else if (pRMS) oapiVCSetNeighbours( VC_PLBCAMC, VC_PLBCAMA, VC_LEECAM, VC_AFTPILOT );
				else oapiVCSetNeighbours( VC_PLBCAMC, VC_PLBCAMA, -1, VC_AFTPILOT );

				ok = true;
				break;
			case VC_DOCKCAM: //Docking camera
				if (pExtAirlock)
				{
					DisplayCameraLabel( VC_LBL_DOCKCAM );
					SetCameraOffset( _V( orbiter_ofs.x, orbiter_ofs.y + 0.05, orbiter_ofs.z + pExtAirlock->GetZPos() ) );
					SetCameraDefaultDirection( _V( 0.0, 1.0, 0.0 ), PI );
					//oapiCameraSetAperture( 15 * RAD );
					SetVCRotationRange( 0, 0, 0, 0 );
					oapiVCSetNeighbours( -1, -1, VC_PLBCAMA, VC_AFTPILOT );

					ok = true;
				}
				break;
			case VC_AFTPILOT: //Aft Flight Deck
				DisplayCameraLabel( VC_LBL_AFTPILOT );
				SetCameraOffset( VC_OFFSET + VC_POS_AFTPILOT + orbiter_ofs );
				SetCameraDefaultDirection( VC_DIR_AFTPILOT );
				//oapiCameraSetAperture( 20 * RAD );
				SetVCRotationRange( 144 * RAD, 144 * RAD, 95 * RAD, 72 * RAD );
				SetCameraMovement( VC_OFS_AFTPILOT_F, VC_AZ_AFTPILOT_F, VC_EL_AFTPILOT_F, VC_OFS_AFTPILOT_L, VC_AZ_AFTPILOT_L, VC_EL_AFTPILOT_L, VC_OFS_AFTPILOT_R, VC_AZ_AFTPILOT_R, VC_EL_AFTPILOT_R );

				if (bHasODS) oapiVCSetNeighbours( VC_STBDSTATION, VC_RMSSTATION, VC_DOCKCAM, VC_AFTWORKSTATION );
				oapiVCSetNeighbours( VC_STBDSTATION, VC_RMSSTATION, VC_PLBCAMD, VC_AFTWORKSTATION );

				pgAftPort->RegisterVC();
				pgAft->RegisterVC();
				pgAftStbd->RegisterVC();

				ok = true;
				bUpdateVC = true;
				break;
			case VC_RMSSTATION:
				DisplayCameraLabel( VC_LBL_RMSSTATION );
				SetCameraOffset( orbiter_ofs + VC_OFFSET + VC_POS_RMSSTATION );
				SetCameraDefaultDirection( VC_DIR_RMSSTATION );
				//oapiCameraSetAperture( 20 * RAD );
				SetVCRotationRange( 144 * RAD, 144 * RAD, 95 * RAD, 72 * RAD );
				SetCameraMovement( VC_OFS_RMSSTATION_F, VC_AZ_RMSSTATION_F, VC_EL_RMSSTATION_F, VC_OFS_RMSSTATION_L, VC_AZ_RMSSTATION_L, VC_EL_RMSSTATION_L, VC_OFS_RMSSTATION_R, VC_AZ_RMSSTATION_R, VC_EL_RMSSTATION_R );

				if (bHasODS) oapiVCSetNeighbours( VC_AFTPILOT, VC_PORTSTATION, VC_DOCKCAM, VC_AFTWORKSTATION );
				else oapiVCSetNeighbours( VC_AFTPILOT, VC_PORTSTATION, VC_PLBCAMA, VC_AFTWORKSTATION );

				pgAftPort->RegisterVC();
				pgAft->RegisterVC();
				pgAftStbd->RegisterVC();

				ok = true;
				bUpdateVC = true;
				break;
			case VC_PORTSTATION:
				DisplayCameraLabel( VC_LBL_PORTSTATION );
				SetCameraOffset( orbiter_ofs + VC_OFFSET + VC_POS_PORTSTATION );
				SetCameraDefaultDirection( VC_DIR_PORTSTATION );
				SetVCRotationRange( 144 * RAD, 144 * RAD, 72 * RAD, 72 * RAD );
				SetCameraMovement( VC_OFS_PORTSTATION_F, VC_AZ_PORTSTATION_F, VC_EL_PORTSTATION_F, VC_OFS_PORTSTATION_L, VC_AZ_PORTSTATION_L, VC_EL_PORTSTATION_L, VC_OFS_PORTSTATION_R, VC_AZ_PORTSTATION_R, VC_EL_PORTSTATION_R );

				if (bHasODS) oapiVCSetNeighbours( VC_RMSSTATION, VC_CDR, VC_DOCKCAM, VC_MIDDECK );
				else oapiVCSetNeighbours( VC_RMSSTATION, VC_CDR, VC_PLBCAMA, VC_MIDDECK );

				pgOverheadAft->RegisterVC();
				pgAftPort->RegisterVC();
				pgAft->RegisterVC();

				ok = true;
				bUpdateVC = true;
				break;
			case VC_AFTWORKSTATION:
				DisplayCameraLabel( VC_LBL_AFTWORKSTATION );
				SetCameraOffset( orbiter_ofs + VC_OFFSET + VC_POS_AFTWORKSTATION );
				SetCameraDefaultDirection( VC_DIR_AFTWORKSTATION );
				SetVCRotationRange( 144 * RAD, 144 * RAD, 72 * RAD, 72 * RAD );
				SetCameraMovement( VC_OFS_AFTWORKSTATION_F, VC_AZ_AFTWORKSTATION_F, VC_EL_AFTWORKSTATION_F, VC_OFS_AFTWORKSTATION_L, VC_AZ_AFTWORKSTATION_L, VC_EL_AFTWORKSTATION_L, VC_OFS_AFTWORKSTATION_R, VC_AZ_AFTWORKSTATION_R, VC_EL_AFTWORKSTATION_R );
				oapiVCSetNeighbours( VC_STBDSTATION, VC_PORTSTATION, VC_RMSSTATION, VC_MS1 );

				pgOverheadAft->RegisterVC();
				pgAftPort->RegisterVC();
				pgAft->RegisterVC();
				pgAftStbd->RegisterVC();

				ok = true;
				bUpdateVC = true;
				break;
			case VC_MS2:
				DisplayCameraLabel( VC_LBL_MS2 );
				SetCameraOffset( orbiter_ofs + VC_OFFSET + VC_POS_MS2 );
				SetCameraDefaultDirection( VC_DIR_MS2 );
				SetVCRotationRange( 144 * RAD, 144 * RAD, 72 * RAD, 72 * RAD );
				SetCameraMovement( VC_OFS_MS2_F, VC_AZ_MS2_F, VC_EL_MS2_F, VC_OFS_MS2_L, VC_AZ_MS2_L, VC_EL_MS2_L, VC_OFS_MS2_R, VC_AZ_MS2_R, VC_EL_MS2_R );

				if (bHasODS) oapiVCSetNeighbours( VC_PORTSTATION, VC_MS1, VC_CDR, VC_DOCKCAM );
				else oapiVCSetNeighbours( VC_PORTSTATION, VC_MS1, VC_CDR, VC_PLBCAMA );

				pgForward->RegisterVC();
				pgCenter->RegisterVC();
				pgOverhead->RegisterVC();
				pgOverheadAft->RegisterVC();

				ok = true;
				bUpdateVC = true;
				break;
			case VC_MS1:
				DisplayCameraLabel( VC_LBL_MS1 );
				SetCameraOffset( orbiter_ofs + VC_OFFSET + VC_POS_MS1 );
				SetCameraDefaultDirection( VC_DIR_MS1 );
				SetVCRotationRange( 144 * RAD, 144 * RAD, 72 * RAD, 72 * RAD );
				SetCameraMovement( VC_OFS_MS1_F, VC_AZ_MS1_F, VC_EL_MS1_F, VC_OFS_MS1_L, VC_AZ_MS1_L, VC_EL_MS1_L, VC_OFS_MS1_R, VC_AZ_MS1_R, VC_EL_MS1_R );

				if (bHasODS) oapiVCSetNeighbours( VC_MS2, VC_STBDSTATION, VC_PLT, VC_DOCKCAM );
				else oapiVCSetNeighbours( VC_MS2, VC_STBDSTATION, VC_PLT, VC_PLBCAMA );

				pgCenter->RegisterVC();
				pgOverhead->RegisterVC();
				pgOverheadAft->RegisterVC();
				pgAftStbd->RegisterVC();

				ok = true;
				bUpdateVC = true;
				break;
			case VC_MIDDECK:
				DisplayCameraLabel( VC_LBL_MIDDECK );
				SetCameraOffset( orbiter_ofs + VC_OFFSET + VC_POS_MIDDECK );
				SetCameraDefaultDirection( VC_DIR_MIDDECK );
				SetVCRotationRange( 144 * RAD, 144 * RAD, 72 * RAD, 72 * RAD );

				if (pMission->HasExtAL() || pMission->HasODS()) oapiVCSetNeighbours( -1, -1, VC_PORTSTATION, VC_EXT_AL );
				else oapiVCSetNeighbours( -1, -1, VC_PORTSTATION, -1 );

				ok = true;
				break;
			case VC_EXT_AL:
				if (pExtAirlock)
				{
					DisplayCameraLabel( VC_LBL_EXT_AL );
					SetCameraOffset( orbiter_ofs + VC_OFFSET + VC_POS_EXT_AL + _V( 0, 0, pExtAirlock->GetZPos() ) );
					SetCameraDefaultDirection( VC_DIR_EXT_AL );

					SetVCRotationRange( 144 * RAD, 144 * RAD, 72 * RAD, 72 * RAD );

					if (bHasODS) oapiVCSetNeighbours( -1, -1, VC_MIDDECK, VC_DOCKCAM );
					else oapiVCSetNeighbours( -1, -1, VC_MIDDECK, -1 );

					ok = true;
				}
				break;
		}

		// VC Cockpit not visible from Payload cameras or RMS camera.
		if (VCMode >= VC_DOCKCAM && VCMode <= VC_LEECAM)
		{
			// hide internal VC mesh (and individual panels) and middeck, and show cockpit mesh meant to be seen in external views
			SetMeshVisibilityMode(mesh_vc, MESHVIS_NEVER);
			HideMidDeck();
			pgForward->HidePanels();
			pgLeft->HidePanels();
			pgCenter->HidePanels();
			pgRight->HidePanels();
			pgOverhead->HidePanels();
			pgOverheadAft->HidePanels();
			pgAftPort->HidePanels();
			pgAft->HidePanels();
			pgAftStbd->HidePanels();

			SetMeshVisibilityMode( mesh_vcexternal, MESHVIS_EXTERNAL | MESHVIS_VC | MESHVIS_EXTPASS );
		}
		else
		{
			SetMeshVisibilityMode( mesh_vc, MESHVIS_VC );
			ShowMidDeck();
			pgForward->ShowPanels();
			pgLeft->ShowPanels();
			pgCenter->ShowPanels();
			pgRight->ShowPanels();
			pgOverhead->ShowPanels();
			pgOverheadAft->ShowPanels();
			pgAftPort->ShowPanels();
			pgAft->ShowPanels();
			pgAftStbd->ShowPanels();

			SetMeshVisibilityMode( mesh_vcexternal, MESHVIS_EXTERNAL );
		}

		if (bUpdateVC) {
			// register the HUDs (synced)
			oapiVCRegisterHUD(&huds);
			// register all MFD displays
			for (int i = 0; i < 11; i++)
			{
				mdus[i]->RealizeMFD(i);
				// oapiRegisterMFD binds only the slot and mesh group; without opening mfdID Orbiter leaves most slots in default MFD modes
				// (MFD_NONE / Orbit), which do not run CRT::Update (black/blue screens that ignore MDU power). Open the SSV MDU mode on every slot.
				if (mdus[i] != NULL) oapiOpenMFD( mfdID, i );
			}
		}
		if (RhcBfsView( VCMode ))
		{
			oapiVCRegisterArea( AID_RHC_BFS_L, PANEL_REDRAW_NEVER, PANEL_MOUSE_ONREPLAY | PANEL_MOUSE_LBDOWN | PANEL_MOUSE_LBUP );
			oapiVCRegisterArea( AID_RHC_BFS_R, PANEL_REDRAW_NEVER, PANEL_MOUSE_ONREPLAY | PANEL_MOUSE_LBDOWN | PANEL_MOUSE_LBUP );
			UpdateRhcBfsHitboxes();
		}
		if (pFdfBooks) pFdfBooks->RegisterVC();
		oapiCameraSetCockpitDir(0, 0);

		// the position of the station is the base of the free movement of the head
		vcMoveOfs = vcAppliedOfs = _V( 0.0, 0.0, 0.0 );
		for (int i = 0; i < 6; i++) vcMoveKey[i] = false;
		GetCameraOffset( vcBaseOfs );
		vcBaseOfs -= orbiter_ofs;
		return ok;
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkLoadVC: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkLoadVC" );
		abort();
	}
}

bool Atlantis::clbkVCMouseEvent( int id, int event, VECTOR3& p )
{
	try
	{
		// FDF input depends on the instantaneous cursor ray; do not record it as a panel switch event.
		if (pFdfBooks && pFdfBooks->OnVCMouseEvent( id,event,p )) return true;
		// record the panel inputs, so the switch and button operations are shown in playback
		if (Recording() && !Playback())
		{
			bool record = true;
			if (event & PANEL_MOUSE_LBPRESSED)
			{
				double t = oapiGetSimTime();
				if ((id == lastVCPressedID) && ((t - lastVCPressedT) < 0.1)) record = false;
				else
				{
					lastVCPressedID = id;
					lastVCPressedT = t;
				}
			}
			if (record)
			{
				char cbuf[128];
				sprintf_s( cbuf, 128, "%d %d %.6f %.6f %.6f", id, event, p.x, p.y, p.z );
				RecordEvent( "VCM", cbuf );
			}
		}

		if ((id == AID_RHC_BFS_L) || (id == AID_RHC_BFS_R))
		{
			if (event & PANEL_MOUSE_LBDOWN)
			{
				const unsigned int side = (id == AID_RHC_BFS_R) ? 1 : 0;
				SetAnimation( anim_rhcbfs[side], 1.0 );
				rhcBfsReleaseAt[side] = oapiGetSysTime() + 0.15;
				SoundPlay( pXRSound, KEY_PRESS_SOUND );
				if (auto* hw = dynamic_cast<dps::GPCHardware*>(psubsystems->GetSubsystemByName( "GPCHardware" ))) hw->RequestBfsEngage( side );
			}
			return true;
		}
		if (pgForward->OnVCMouseEvent( id, event, p ))
			return true;
		if (pgLeft->OnVCMouseEvent( id, event, p ))
			return true;
		if (pgCenter->OnVCMouseEvent( id, event, p ))
			return true;
		if (pgRight->OnVCMouseEvent( id, event, p ))
			return true;
		if (pgOverhead->OnVCMouseEvent( id, event, p ))
			return true;
		if (pgOverheadAft->OnVCMouseEvent( id, event, p ))
			return true;
		if (pgAftPort->OnVCMouseEvent( id, event, p ))
			return true;
		if (pgAft->OnVCMouseEvent( id, event, p ))
			return true;
		if (pgAftStbd->OnVCMouseEvent( id, event, p ))
			return true;
		return false;
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkVCMouseEvent: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkVCMouseEvent" );
		abort();
	}
}

bool Atlantis::clbkVCRedrawEvent( int id, int event, SURFHANDLE surf )
{
	try
	{
		StepProfiler* profile = (options->StepProfile() && options->FlightDataLog()) ? &stepProfiler : nullptr;
		StepProfiler::Scope redrawTiming( profile, "VC_redraw", "graphics", profile ? oapiGetSimTime() : 0.0 );
		if (pgForward->OnVCRedrawEvent(id, event, surf))
			return true;
		if (pgLeft->OnVCRedrawEvent(id, event, surf))
			return true;
		if (pgCenter->OnVCRedrawEvent(id, event, surf))
			return true;
		if (pgRight->OnVCRedrawEvent(id, event, surf))
			return true;
		if (pgOverhead->OnVCRedrawEvent(id, event, surf))
			return true;
		if (pgOverheadAft->OnVCRedrawEvent(id, event, surf))
			return true;
		if (pgAftPort->OnVCRedrawEvent(id, event, surf))
			return true;
		if (pgAft->OnVCRedrawEvent(id, event, surf))
			return true;
		if (pgAftStbd->OnVCRedrawEvent(id, event, surf))
			return true;
		return false;
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkVCRedrawEvent: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkVCRedrawEvent" );
		abort();
	}
}

bool Atlantis::clbkDrawHUD( int mode, const HUDPAINTSPEC* hps, oapi::Sketchpad* skp )
{
	try
	{
		if (!pHUD[0]->Draw( hps, skp ))
			pHUD[1]->Draw( hps, skp );
	}
	catch (std::exception &e)
	{
		oapiWriteLogV( "(SSV_OV) [FATAL ERROR] Exception in clbkDrawHUD: %s", e.what() );
		abort();
	}
	catch (...)
	{
		oapiWriteLog( "(SSV_OV) [FATAL ERROR] Exception in clbkDrawHUD" );
		abort();
	}
	return true;
}


DiscreteBundleManager* Atlantis::BundleManager() const
{
	return bundleManager;
}

mission::Mission* Atlantis::GetMissionData() const
{
	return pMission;
}

SSVOptions* Atlantis::GetOptions( void ) const
{
	return options;
}

const VECTOR3& Atlantis::GetOrbiterCoGOffset( void ) const
{
	return orbiter_ofs;
}

// --------------------------------------------------------------
// launch configuration setup (orbiter + tank + SRB)
// --------------------------------------------------------------
void Atlantis::SetLaunchConfiguration(void)
{
	// default RSRM
	double SRB_MAX_PROPELLANT_MASS = RSRM_MAX_PROPELLANT_MASS;
	double SRB_THRUST = RSRM_THRUST;
	double SRB_ISP0 = RSRM_ISP0;
	double SRB_ISP1 = RSRM_ISP1;

	SRB* pSRB = GetSRBInterface( LEFT );
	if (pSRB)
	{
		// use correct values if available
		SRB_MAX_PROPELLANT_MASS = pSRB->SRB_MAX_PROPELLANT_MASS;
		SRB_THRUST = pSRB->SRB_THRUST;
		SRB_ISP0 = pSRB->SRB_ISP0;
		SRB_ISP1 = pSRB->SRB_ISP1;
	}

	// *********************** physical parameters *********************************

	SetSize(30.0);
	SetCrossSections(_V(668.94, 676.94, 258.97));
	SetRotDrag(_V(0.7, 0.1, 0.3));
	SetConfigurationPMI( _V( 249.62, 239.97, 67.43 ) );

	DefineTouchdownPoints();

	SetGravityGradientDamping(0.05);

	// ************************* propellant specs **********************************
	CreateOrbiterTanks();

	if (!ph_mps) ph_mps = CreatePropellantResource(MPS_MANIFOLD_MASS_TOTAL);    // mps manifold
	LOXmass = MPS_MANIFOLD_MASS_LOX;
	LH2mass = MPS_MANIFOLD_MASS_LH2;
	if (!ph_srb)  ph_srb = CreatePropellantResource(SRB_MAX_PROPELLANT_MASS*2.0); // SRB's

	// *********************** thruster definitions ********************************
	ClearThrusterDefinitions();

	phLOXdump = ph_mps;
	phLH2dump = ph_mps;

	CreateSSMEs( orbiter_ofs );

	CreateOMSEngines( orbiter_ofs );

	CreateAttControls_RCS( orbiter_ofs );

	// SRBs
	th_srb[0] = CreateThruster(LSRB_OFFSET + _V( 0.0, 0.0, -22.94033 ), SRB_THRUST_DIR, SRB_THRUST, ph_srb, SRB_ISP0, SRB_ISP1);
	th_srb[1] = CreateThruster(RSRB_OFFSET + _V( 0.0, 0.0, -22.94033 ), SRB_THRUST_DIR, SRB_THRUST, ph_srb, SRB_ISP0, SRB_ISP1);
	AddSRBExhaust( false );

	// ************************* aerodynamics **************************************

	hStackAirfoil = CreateAirfoil2(LIFT_VERTICAL, _V(0, 0, 0), AscentLiftCoeff, ORBITER_CHORD_LENGTH, ORBITER_WING_AREA, ORBITER_WING_ASPECT_RATIO);
	ClearVariableDragElements();
	// ************************ visual parameters **********************************

	AddOrbiterVisual();

	status = STATE_PRELAUNCH;

}

// --------------------------------------------------------------
// Configuration after launch, before SRB separation
// --------------------------------------------------------------
void Atlantis::SetPostLaunchConfiguration( void )
{
	SetLaunchConfiguration();
	status = STATE_STAGE1;
	return;
}

// --------------------------------------------------------------
// Configuration after booster separation (orbiter + tank)
// --------------------------------------------------------------
void Atlantis::SetOrbiterTankConfiguration(void)
{
	// *********************** physical parameters *********************************

	SetSize(28.8);
	//SetEmptyMass (ORBITER_EMPTY_MASS + TANK_EMPTY_MASS + pl_mass);
	SetCrossSections(_V(303.91, 422.33, 153.51));
	SetRotDrag(_V(0.7, 0.1, 0.3));
	SetConfigurationPMI( _V( 131.82, 131.49, 59.28 ) );
	SetTouchdownPoints(_V(0, -5, 30), _V(-10, -10, -30), _V(10, 0, -30));

	// ************************* propellant specs **********************************
	CreateOrbiterTanks();

	if (!ph_mps) ph_mps = CreatePropellantResource(MPS_MANIFOLD_MASS_TOTAL);    // mps manifold
	LOXmass = MPS_MANIFOLD_MASS_LOX;
	LH2mass = MPS_MANIFOLD_MASS_LH2;

	// *********************** thruster definitions ********************************

	// Orbiter main engines
	phLOXdump = ph_mps;
	phLH2dump = ph_mps;

	CreateSSMEs( orbiter_ofs );

	CreateOMSEngines( orbiter_ofs );

	CreateAttControls_RCS( orbiter_ofs );

	// ************************* aerodynamics **************************************

	ClearAirfoilDefinitions();
	hStackAirfoil = NULL;
	ClearVariableDragElements();
	// ************************ visual parameters **********************************

	// status has to be updated before AddTankVisual is called to update ET texture
	status = STATE_STAGE2;

	AddOrbiterVisual();
}

// --------------------------------------------------------------
// Configuration after tank separation (orbiter only)
// --------------------------------------------------------------
void Atlantis::SetOrbiterConfiguration(void)
{
	// *********************** physical parameters *********************************

	SetSize(19.6);
	SetConfigurationPMI( _V( 120.2, 108.8, 13.497 ) );
	SetGravityGradientDamping(20.0);
	SetCrossSections(ORBITER_CS);
	DefineTouchdownPoints();

	// ************************* aerodynamics **************************************

	ClearAirfoilDefinitions();
	hStackAirfoil = NULL;
	SetRotDrag(_V(0.43, 0.43, 0.29)); // angular drag
	hOVAirfoilV = CreateAirfoil3( LIFT_VERTICAL, _V( 0.0, 0.0/*-2.9671*/, 0.7/*-4.638006*/ ), VLiftCoeff, &aerosurfaces, ORBITER_CHORD_LENGTH, ORBITER_WING_AREA, ORBITER_WING_ASPECT_RATIO );
	hOVAirfoilH = CreateAirfoil3( LIFT_HORIZONTAL, _V( 0.0, 0.0/*5.555108*/, 0.0/*-12.93009*/ ), HLiftCoeff, &aerosurfaces, /*5.075174*/ORBITER_CHORD_LENGTH, /*38.39218*/ORBITER_WING_AREA, /*1.675*/ORBITER_WING_ASPECT_RATIO );

	ClearVariableDragElements();
	if (pDragChute) pDragChute->AddAero();

	SetADCtrlMode(7);

	// ************************* particle streams **********************************

	PARTICLESTREAMSPEC rps = {
		0, 20, 20, 0, 0.03, 0.5, 100, 3, PARTICLESTREAMSPEC::DIFFUSE,
		PARTICLESTREAMSPEC::LVL_FLAT, 1, 1, PARTICLESTREAMSPEC::ATM_PLIN, 6e7, 12e7
	};
	AddReentryStream(&rps);

	// ************************* propellant specs **********************************
	CreateOrbiterTanks();

	// *********************** thruster definitions ********************************
	CreateSSMEs( orbiter_ofs );

	CreateOMSEngines( orbiter_ofs );

	CreateAttControls_RCS( orbiter_ofs );

	// ************************ visual parameters **********************************
	AddOrbiterVisual();

	status = 3;
}


void assertValidHandles(const char* context, THRUSTER_HANDLE *thx, int count)
{
	static char buf[200];
	for (int i = 0; i < count; i++) {
		if (thx[i] == NULL) {
			sprintf_s(buf, 200, "(SSV_OV) [ERROR] %s : Thruster handle is NULL (at index %d)", context, i);
			oapiWriteLog(buf);
		}
	}
}

// --------------------------------------------------------------
// Attitude controls (RCS) during orbital phase
// --------------------------------------------------------------
constexpr double RCS_THRUST_ROOM = 1.06;// the maximum thrust of a jet over the nominal one, for the tolerances

void Atlantis::CreateAttControls_RCS(VECTOR3 center)
{
	// Exhausts follow their thruster handles. ShiftCG moves the references without rebuilding graphics.

	// the 44 jets with the position, direction and thrust of the Orbiter Data Book, with the tolerances of their installation (option)
	const rcsjets::Def* jets = rcsjets::Jets();
	const disp::Mode dm = GetRCSDispersion();
	const uint64_t seed = GetToleranceSeed();
	for (int j = 0; j < rcsjets::COUNT; j++)
	{
		const VECTOR3 pos = center + rcsjets::InstalledPosition( j, seed, dm );
		const VECTOR3 dir = rcsjets::InstalledDirection( j, seed, dm );
		if (!bRCSDefined)
		{
			PROPELLANT_HANDLE ph = (jets[j].tank == rcsjets::TANK_FWD) ? ph_frcs : ((jets[j].tank == rcsjets::TANK_LEFT) ? ph_lrcs : ph_rrcs);
			const double isp0 = (jets[j].vernier ? rcsjets::VERNIER_ISP : rcsjets::PRIMARY_ISP) * 9.80665;
			// the maximum thrust has room for the tolerances over the nominal one (the level is scaled)
			th_rcs[j] = CreateThruster( pos, dir, jets[j].thrust * RCS_THRUST_ROOM, ph, isp0, isp0 * 0.75 );
			if (jets[j].vernier) AddVRCSExhaust( th_rcs[j] );
			else AddRCSExhaust( th_rcs[j] );
		}
		else
		{
			SetThrusterRef( th_rcs[j], pos );
			SetThrusterDir( th_rcs[j], dir );
		}
	}
	bRCSDefined = true;
	for (int j = 0; j < rcsjets::COUNT; j++) ApplyRCSFeed( j );
	rcsTolApplied = false;
	ApplyRCSTolerances();
}

void Atlantis::AddRCSExhaust(THRUSTER_HANDLE thX)
{
	// the primary jets have only the particles; the flame is drawn with time acceleration, when the particles are not
	const double eh = 1.2;             // exhaust length scale
	const double ew1 = 0.18; // exhaust width scales
	AddRCSFlame( thX, eh, ew1, false );
	vExStreamRCS.push_back(AddExhaustStream(thX, &RCS_PSSpec));
}

void Atlantis::AddVRCSExhaust(THRUSTER_HANDLE thX)
{
	const double eh = 0.5754;             // exhaust length scale
	const double ew1 = 0.1; // exhaust width scales
	AddRCSFlame( thX, eh, ew1, true );
	vExStreamRCS.push_back(AddExhaustStream(thX, &RCS_VPSSpec));
}

void Atlantis::AddRCSFlame( THRUSTER_HANDLE thX, double length, double width, bool followsLevel )
{
	rcsFlameLevel.push_back( 0.0 );
	RCSFlame f = {thX, followsLevel};
	rcsFlames.push_back( f );

	EXHAUSTSPEC es;
	ZeroMemory( &es, sizeof( es ) );
	es.th = thX;
	es.level = &rcsFlameLevel.back();
	es.lsize = length;
	es.wsize = width;
	es.lofs = 0.0;
	es.modulate = 0.0;
	es.tex = RCS_Exhaust_tex;
	vExRCS.push_back( AddExhaust( &es ) );
}

double Atlantis::RCSThrustReduction( void ) const
{
	return rcsmath::ThrustReduction( oapiGetTimeAcceleration() );
}

double Atlantis::RCSPropellantTotal( void ) const
{
	return GetPropellantMass( ph_frcs ) + GetPropellantMass( ph_lrcs ) + GetPropellantMass( ph_rrcs );
}

flightlog::Writer* Atlantis::HydLog( void )
{
	if (!GetOptions()->FlightDataLog())
	{
		hydLogFile.Close();
		return NULL;
	}
	if (!hydLogFile.IsOpen())
	{
		char tag[64];
		sprintf_s( tag, sizeof( tag ), "%s_hyd", GetName() );
		bool resumed = false;
		if (!hydLogFile.Open( GetRunId(), tag, &resumed )) return NULL;
		LogSegment( hydLogFile, resumed );
		if (resumed) return &hydLogFile;// the description is at the beginning of the file
		hydLogFile.Line( "# SSV flight data log of the hydraulics, built %s %s", __DATE__, __TIME__ );
		hydLogFile.Line( "# APU: state of an APU (when the switches or the state change, and every 10 s of simulated time while it works or is hot); temperatures in F, pressures in psi, speed in %%" );
		hydLogFile.Line( "# SURF: aerosurfaces once a second in the air: q [Pa], pressures of the 3 systems, system and number of elevons that feed each elevon (LOB,LIB,RIB,ROB), commands and positions [deg]," );
		hydLogFile.Line( "#       limited = share of the steps in which the rate limit of the actuator held the elevons back, motor = output of the rudder/speedbrake and body flap drive (1 = 3 motors)" );
		hydLogFile.Line( "# RESP: response of the elevons, 10 times a second while one of them is not at its command: commands and positions [deg], elv_rate = speed that it really has [deg/s], elv_limit = limit of its actuator now [deg/s] (pressure, systems and elevons per system as in SURF)" );
		hydLogFile.Line( "# BRAKE: once a second while a pedal is pressed: seat of the view (0 = CDR, 1 = PLT), the pedals, MNA/MNB/MNC, anti-skid, protection of the touchdown, pressures, power of the hydraulics, brake level applied, WOW (NLG,LMG,RMG), roll/yaw AUTO" );
	}
	return &hydLogFile;
}

flightlog::Writer* Atlantis::RotLog( void )
{
	if (!GetOptions()->FlightDataLog())
	{
		rotLogFile.Close();
		return NULL;
	}
	if (!rotLogFile.IsOpen())
	{
		char tag[64];
		sprintf_s( tag, sizeof( tag ), "%s_rot", GetName() );
		bool resumed = false;
		if (!rotLogFile.Open( GetRunId(), tag, &resumed )) return NULL;
		LogSegment( rotLogFile, resumed );
		if (resumed) return &rotLogFile;// the description is at the beginning of the file
		rotLogFile.Line( "# SSV flight data log of the rotation, built %s %s", __DATE__, __TIME__ );
		rotLogFile.Line( "# ROT: angular rate w (deg/s, axes of Orbiter: x pitch, y yaw, z roll) once a second of simulated time while it changes or every 10 s; acc = time acceleration, mass in kg, pmi in m^2, cog in m" );
		rotLogFile.Line( "# PMI, COG: a change of the moments of inertia or of the c.g. (the arm and its payload move): angular rate (w0 before, w1 after the call), velocity of the vessel (v0, v1, m/s), old and new values" );
	}
	return &rotLogFile;
}

flightlog::Writer* Atlantis::NavLog( void )
{
	if (!GetOptions()->FlightDataLog())
	{
		navLogFile.Close();
		return NULL;
	}
	if (!navLogFile.IsOpen())
	{
		char tag[64];
		sprintf_s( tag, sizeof( tag ), "%s_nav", GetName() );
		bool resumed = false;
		if (!navLogFile.Open( GetRunId(), tag, &resumed )) return NULL;
		LogSegment( navLogFile, resumed );
		if (resumed) return &navLogFile;// the description is at the beginning of the file
		navLogFile.Line( "# SSV flight data log of the flight, built %s %s", __DATE__, __TIME__ );
		navLogFile.Line( "# NAV: once a second in the air (altitude under 140 km or a dynamic pressure), every 30 s in orbit: position [deg], altitude [m], speed relative to the ground (vrel: airspeed, vgnd) [m/s], Mach," );
		navLogFile.Line( "#      q [Pa], angle of attack, sideslip, bank, pitch, heading, flight path angle [deg], vz = vertical speed [m/s, up is positive], load = the load factor of the force without the gravity [g]," );
		navLogFile.Line( "#      mass [kg], apo/per = the altitudes of the apoapsis and the periapsis [m] (orbit only)" );
		navLogFile.Line( "# GUID: entry guidance (major modes 3xx and 6xx): commanded angle of attack and bank [deg], normal load factor and its command [g], energy over weight [ft], range to go [nmi], azimuth error [deg], altitude rate [ft/s]," );
		navLogFile.Line( "#       rwy = the runway of the guidance, x_ft/y_ft/z_ft = the position in the runway coordinates [ft] (x along the runway, y to the right of the axis, z down), keas = the equivalent airspeed [kt]" );
		navLogFile.Line( "# MM: change of the major mode; MSG: fault message of the software (class 2: C/W alarm, class 3: SM ALERT); CW: rising edge of the master alarm (PRI), of the back up (BU) or of the SM tone (SM)" );
		navLogFile.Line( "# LP: per-GPC entry/TAEM/A-L state; vi_fps inertial velocity, veas_fps equivalent airspeed (the legacy vi field was equivalent airspeed)." );
		navLogFile.Line( "# ASC: per-GPC raw predictor and guidance sample, native chart coordinates in ft/s and ft; sample/clock_met in that GPC's seconds. ASC_TRUTH: simulator state, actual levels in percent/RPL, thrust in N. ASC_EVENT: MECO state and zero SSME thrust edges." );
		navLogFile.Line( "# PAYLOAD: a latch system takes a payload in (op=attach) or lets it go (op=release): latch = the arm (RMS), the latches of the bay, mass of the payload [kg]; ARM: the joints of the arm [deg] every 10 s while it moves" );
		navLogFile.Line( "# DOCK: an event of the docking port: ring-out / ring-in (the ring of the mechanism), capture (soft dock), hard-mate (latches and hooks closed), unlatch, undock; target = the name of the other vessel" );
		navLogFile.Line( "# TOUCHDOWN: first in-envelope main gear contact; GROUND_CONTACT: other contact (reason); gs, tas, sink: speeds of the step before contact; STOP: end of rollout on runway (ground speed under 0.5 m/s); ROLLOUT_INCOMPLETE: stopping outside the valid envelope" );
	}
	return &navLogFile;
}

flightlog::Writer* Atlantis::RcsLog( void )
{
	if (!GetOptions()->FlightDataLog())
	{
		rcsLogFile.Close();
		return NULL;
	}
	if (!rcsLogFile.IsOpen())
	{
		char tag[64];
		sprintf_s( tag, sizeof( tag ), "%s_rcs", GetName() );
		bool resumed = false;
		if (!rcsLogFile.Open( GetRunId(), tag, &resumed )) return NULL;
		LogSegment( rcsLogFile, resumed );
		if (resumed) return &rcsLogFile;// the description is at the beginning of the file
		rcsLogFile.Line( "# SSV flight data log of the propellant of the RCS, built %s %s", __DATE__, __TIME__ );
		rcsLogFile.Line( "# RCS: every minute of simulated time: propellant in the tanks of the forward, left and right RCS and of the left and right OMS [kg]; n_p/n_v: firings of the primary/vernier jets and on_p/on_v: time" );
		rcsLogFile.Line( "#      that their valves were open [s], both counted from the load of the scenario; omsrcs_l/r: propellant taken from the OMS pods by the jets [kg]" );
		rcsLogFile.Line( "# RCS_CMD/TRANS_CMD: source/axis/level changes; TRANS includes raw/predicted rate, limit and pending impulse. RCS_SELECT: selected jets on change." );
		rcsLogFile.Line( "# RCS_VALVE: actual OPEN/CLOSE after the valve delay; requested/commanded/open are distinct; effective_thrust_n is the effective thrust of this step (nonzero CLOSE is possible)." );
	}
	return &rcsLogFile;
}

flightlog::Writer* Atlantis::EpsLog( void )
{
	if (!GetOptions()->FlightDataLog())
	{
		epsLogFile.Close();
		return NULL;
	}
	if (!epsLogFile.IsOpen())
	{
		char tag[64];
		sprintf_s( tag, sizeof( tag ), "%s_eps", GetName() );
		bool resumed = false;
		if (!epsLogFile.Open( GetRunId(), tag, &resumed )) return NULL;
		LogSegment( epsLogFile, resumed );
		if (resumed) return &epsLogFile;// the description is at the beginning of the file
		epsLogFile.Line( "# SSV flight data log of the electrical power system, built %s %s", __DATE__, __TIME__ );
		epsLogFile.Line( "# EVT: events (switches of the panel R1, devices that trip, loads that drop out or come back, inverters tripped by the sensors, cells started, stopped or lost, alarms)" );
		epsLogFile.Line( "# BUS: every 10 s of simulated time: voltages [V] of the main buses MNA, MNB, MNC and of the essential buses, power of the cells (gen) and of the loads [kW], losses in the cables [W], conv = the iteration converged" );
		epsLogFile.Line( "# FC: every 10 s: cell, on, time since the start [s], terminal voltage [V], current [A], power [kW], ampere hours since the last purge, wear [V], O2 and H2 used [lb]" );
		epsLogFile.Line( "# AC: every 10 s: AC bus, voltage and current of the three phases (output of the inverters), C/W of the sensor (voltage, overload), mode of the sensor (0 auto trip, 1 monitor, 2 off)" );
		epsLogFile.Line( "# LOAD: every 60 s: loads that draw current (name, bus voltage [V], current [A], power [W]) and their state: ON, DROPPED (electronics out for low voltage), TRIPPED (protection device open)" );
		epsLogFile.Line( "# The powers of the loads are estimates (EPS_PARAMS.md); the cables, the loads, the cells and the sensors of the AC buses have tolerances when the option EPSTolerances is on" );
	}
	return &epsLogFile;
}

PROPELLANT_HANDLE Atlantis::GetPropellantTank( int tank ) const
{
	switch (tank)
	{
		case 0: return ph_loms;
		case 1: return ph_roms;
		case 2: return ph_frcs;
		case 3: return ph_lrcs;
		default: return ph_rrcs;
	}
}

void Atlantis::SetRCSJetFeed( int jet, int source )
{
	if ((jet < 0) || (jet >= rcsjets::COUNT)) return;
	if (rcsFeed[jet] == source) return;
	rcsFeed[jet] = source;
	ApplyRCSFeed( jet );
}

void Atlantis::ApplyRCSFeed( int jet )
{
	if (!bRCSDefined) return;
	const int source = rcsFeed[jet];
	PROPELLANT_HANDLE ph = NULL;
	switch (source)
	{
		case rcsvalves::SRC_FWD_TANK: ph = ph_frcs; break;
		case rcsvalves::SRC_RCS_LEFT: ph = ph_lrcs; break;
		case rcsvalves::SRC_RCS_RIGHT: ph = ph_rrcs; break;
		case rcsvalves::SRC_OMS_LEFT: ph = ph_loms; break;
		case rcsvalves::SRC_OMS_RIGHT: ph = ph_roms; break;
		default: break;
	}
	if (ph != NULL)
	{
		SetThrusterResource( th_rcs[jet], ph );
		rcsUnfed &= ~rcsjets::Bit( jet );
	}
	else if (source == rcsvalves::SRC_NONE)
	{
		// closed valves: no propellant reaches the jet (the thruster keeps its resource, the jet is not commanded)
		rcsUnfed |= rcsjets::Bit( jet );
	}
}

bool Atlantis::RCSRailsConsume( double dt, double kgPerHour )
{
	const double use = kgPerHour * dt / 3600.0;
	// three sinks (forward, aft left, aft right) with the shares of the capacities; each one draws from the tank that its valves connect to it
	PROPELLANT_HANDLE sinkTank[3] = {ph_frcs, ph_lrcs, ph_rrcs};
	double sinkWeight[3] = {GetPropellantMaxMass( ph_frcs ), GetPropellantMaxMass( ph_lrcs ), GetPropellantMaxMass( ph_rrcs )};
	// the first jet of the manifold 1 of each module tells the source (F1F, L1A, R1A)
	const char* probe[3] = {"F1F", "L1A", "R1A"};
	bool viaValves = false;
	for (int i = 0; i < 3; i++)
	{
		const int jet = rcsjets::Find( probe[i] );
		if ((jet < 0) || (rcsFeed[jet] == -2)) continue;
		viaValves = true;
		switch (rcsFeed[jet])
		{
			case rcsvalves::SRC_FWD_TANK: sinkTank[i] = ph_frcs; break;
			case rcsvalves::SRC_RCS_LEFT: sinkTank[i] = ph_lrcs; break;
			case rcsvalves::SRC_RCS_RIGHT: sinkTank[i] = ph_rrcs; break;
			case rcsvalves::SRC_OMS_LEFT: sinkTank[i] = ph_loms; break;
			case rcsvalves::SRC_OMS_RIGHT: sinkTank[i] = ph_roms; break;
			default: sinkTank[i] = NULL; break;// closed valves: nothing is used there
		}
	}
	if (viaValves)
	{
		double totalWeight = 0.0;
		for (int i = 0; i < 3; i++) totalWeight += sinkWeight[i];
		if (totalWeight <= 0.0) return false;
		double demand[3];
		for (int i = 0; i < 3; i++) demand[i] = use * sinkWeight[i] / totalWeight;
		// every tank must have what its sinks draw
		for (int i = 0; i < 3; i++)
		{
			if (sinkTank[i] == NULL) continue;
			double need = 0.0;
			for (int k = 0; k < 3; k++) if (sinkTank[k] == sinkTank[i]) need += demand[k];
			if (GetPropellantMass( sinkTank[i] ) < need) return false;
		}
		for (int i = 0; i < 3; i++)
		{
			if (sinkTank[i] == NULL) continue;
			SetPropellantMass( sinkTank[i], GetPropellantMass( sinkTank[i] ) - demand[i] );
			if (sinkTank[i] == ph_loms) omsRcsUsed[0] += demand[i];
			else if (sinkTank[i] == ph_roms) omsRcsUsed[1] += demand[i];
		}
		return true;
	}
	PROPELLANT_HANDLE tanks[3] = {ph_frcs, ph_lrcs, ph_rrcs};
	double total = 0.0;
	for (int i = 0; i < 3; i++) total += GetPropellantMass( tanks[i] );
	if (total <= use) return false;// the propellant is gone: the attitude is not held for nothing
	for (int i = 0; i < 3; i++)
	{
		const double m = GetPropellantMass( tanks[i] );
		SetPropellantMass( tanks[i], m - (use * m / total) );// from every tank in proportion
	}
	return true;
}

void Atlantis::UpdateRCSFlames( void )
{
	const double acc = oapiGetTimeAcceleration();
	for (size_t i = 0; i < rcsFlames.size(); i++)
	{
		const double level = GetThrusterLevel( rcsFlames[i].th );
		double v;
		if (acc > 1.0) v = level * RCSThrustReduction();
		else v = rcsFlames[i].followsLevel ? level : 0.0;
		rcsFlameLevel[i] = (v > 1.0) ? 1.0 : v;
	}
}

// --------------------------------------------------------------
// Define animation sequences for moving parts
// --------------------------------------------------------------
void Atlantis::DefineAnimations(void)
{
	UINT midx = mesh_orbiter; // mesh index for all external animations

	ANIMATIONCOMPONENT_HANDLE parent;
	BeginLoggingAnims();

	// ======================================================
	// SSME Animations
	// ======================================================
	static VECTOR3 dummy1p = _V( 0.0, 0.0, 1.0 );
	MGROUP_ROTATE* SSME1_PITCH = new MGROUP_ROTATE( LOCALVERTEXLIST, MAKEGROUPARRAY(&dummy1p), 1, _V( 0.0, 0.0, 0.0 ), _V( 1.0, 0.0, 0.0 ), static_cast<float>((SSME_PITCH_MAX - SSME_INSTALL_PITCH[0]) * RAD) );
	anim_ssme_pitch[0] = CreateAnimation( 0.0 );
	LogAnim( "anim_ssme_pitch[0]", anim_ssme_pitch[0] );
	parent = AddManagedAnimationComponent( anim_ssme_pitch[0], 0.0, 1.0, SSME1_PITCH );

	MGROUP_ROTATE* SSME1_YAW = new MGROUP_ROTATE( mesh_ssme[0], NULL, 0, _V( 0.0, 0.0, 0.0 ), _V( 0.0, 1.0, 0.0 ), static_cast<float>((SSME_YAW_MAX - SSME_YAW_MIN) * RAD) );
	anim_ssme_yaw[0] = CreateAnimation( (SSME_INSTALL_YAW[0] - SSME_YAW_MIN) / (SSME_YAW_MAX - SSME_YAW_MIN) );
	LogAnim( "anim_ssme_yaw[0]", anim_ssme_yaw[0] );
	parent = AddManagedAnimationComponent( anim_ssme_yaw[0], 0.0, 1.0, SSME1_YAW, parent );

	MGROUP_TRANSFORM* SSME1_GOX_POS = new MGROUP_TRANSFORM( LOCALVERTEXLIST, MAKEGROUPARRAY(&ssme_gox_pos[0]), 1 );
	anim_ssme_gox_pos[0] = CreateAnimation( 0.0 );
	LogAnim( "anim_ssme_gox_pos[0]", anim_ssme_gox_pos[0] );
	AddManagedAnimationComponent( anim_ssme_gox_pos[0], 0.0, 1.0, SSME1_GOX_POS, parent );

	MGROUP_TRANSFORM* SSME1_VENT_POS = new MGROUP_TRANSFORM( LOCALVERTEXLIST, MAKEGROUPARRAY(&ssme_vent_pos[0]), 1 );
	anim_ssme_vent_pos[0] = CreateAnimation( 0.0 );
	LogAnim( "anim_ssme_vent_pos[0]", anim_ssme_vent_pos[0] );
	AddManagedAnimationComponent( anim_ssme_vent_pos[0], 0.0, 1.0, SSME1_VENT_POS, parent );


	static VECTOR3 dummy2p = _V( 0.0, 0.0, 1.0 );
	static VECTOR3 dummy2y = _V( 0.0, 0.0, 1.0 );
	MGROUP_ROTATE* SSME2_PITCH = new MGROUP_ROTATE( LOCALVERTEXLIST, MAKEGROUPARRAY(&dummy2p), 1, _V( 0.0, 0.0, 0.0 ), _V( 1.0, 0.0, 0.0 ), static_cast<float>((SSME_PITCH_MAX - SSME_PITCH_MIN) * RAD) );
	anim_ssme_pitch[1] = CreateAnimation( (SSME_INSTALL_PITCH[1] - SSME_PITCH_MIN) / (SSME_PITCH_MAX - SSME_PITCH_MIN) );
	LogAnim( "anim_ssme_pitch[1]", anim_ssme_pitch[1] );
	parent = AddManagedAnimationComponent( anim_ssme_pitch[1], 0.0, 1.0, SSME2_PITCH );

	MGROUP_ROTATE* SSME2_YAW = new MGROUP_ROTATE( LOCALVERTEXLIST, MAKEGROUPARRAY(&dummy2y), 1, _V( 0.0, 0.0, 0.0 ), _V( 0.0, 1.0, 0.0 ), static_cast<float>((SSME_YAW_MAX - SSME_YAW_MIN) * RAD) );
	anim_ssme_yaw[1] = CreateAnimation( (SSME_INSTALL_YAW[1] - SSME_YAW_MIN) / (SSME_YAW_MAX - SSME_YAW_MIN) );
	LogAnim( "anim_ssme_yaw[1]", anim_ssme_yaw[1] );
	parent = AddManagedAnimationComponent( anim_ssme_yaw[1], 0.0, 1.0, SSME2_YAW, parent );

	MGROUP_ROTATE* SSME2_ROLL = new MGROUP_ROTATE( mesh_ssme[1], NULL, 0, _V( 0.0, 0.0, 0.0 ), _V( 0.0, 0.0, 1.0 ), static_cast<float>(90.0 * RAD) );
	anim_ssme2_roll = CreateAnimation( 0.0 );
	LogAnim( "anim_ssme2_roll", anim_ssme2_roll );
	parent = AddManagedAnimationComponent( anim_ssme2_roll, 0.0, 1.0, SSME2_ROLL, parent );
	SetAnimation( anim_ssme2_roll, 1.0 );

	MGROUP_TRANSFORM* SSME2_GOX_POS = new MGROUP_TRANSFORM( LOCALVERTEXLIST, MAKEGROUPARRAY(&ssme_gox_pos[1]), 1 );
	anim_ssme_gox_pos[1] = CreateAnimation( 0.0 );
	LogAnim( "anim_ssme_gox_pos[1]", anim_ssme_gox_pos[1] );
	AddManagedAnimationComponent( anim_ssme_gox_pos[1], 0.0, 1.0, SSME2_GOX_POS, parent );

	MGROUP_TRANSFORM* SSME2_VENT_POS = new MGROUP_TRANSFORM( LOCALVERTEXLIST, MAKEGROUPARRAY(&ssme_vent_pos[1]), 1 );
	anim_ssme_vent_pos[1] = CreateAnimation( 0.0 );
	LogAnim( "anim_ssme_vent_pos[1]", anim_ssme_vent_pos[1] );
	AddManagedAnimationComponent( anim_ssme_vent_pos[1], 0.0, 1.0, SSME2_VENT_POS, parent );


	static VECTOR3 dummy3p = _V( 0.0, 0.0, 1.0 );
	MGROUP_ROTATE* SSME3_PITCH = new MGROUP_ROTATE( LOCALVERTEXLIST, MAKEGROUPARRAY(&dummy3p), 1, _V( 0.0, 0.0, 0.0 ), _V( 1.0, 0.0, 0.0 ), static_cast<float>((SSME_PITCH_MAX - SSME_PITCH_MIN) * RAD) );
	anim_ssme_pitch[2] = CreateAnimation( (SSME_INSTALL_PITCH[2] - SSME_PITCH_MIN) / (SSME_PITCH_MAX - SSME_PITCH_MIN) );
	LogAnim( "anim_ssme_pitch[2]", anim_ssme_pitch[2] );
	parent = AddManagedAnimationComponent( anim_ssme_pitch[2], 0.0, 1.0, SSME3_PITCH );

	MGROUP_ROTATE* SSME3_YAW = new MGROUP_ROTATE( mesh_ssme[2], NULL, 0, _V( 0.0, 0.0, 0.0 ), _V( 0.0, 1.0, 0.0 ), static_cast<float>((SSME_YAW_MAX - SSME_YAW_MIN) * RAD) );
	anim_ssme_yaw[2] = CreateAnimation( (SSME_INSTALL_YAW[2] - SSME_YAW_MIN) / (SSME_YAW_MAX - SSME_YAW_MIN) );
	LogAnim( "anim_ssme_yaw[2]", anim_ssme_yaw[2] );
	parent = AddManagedAnimationComponent( anim_ssme_yaw[2], 0.0, 1.0, SSME3_YAW, parent );

	MGROUP_TRANSFORM* SSME3_GOX_POS = new MGROUP_TRANSFORM( LOCALVERTEXLIST, MAKEGROUPARRAY(&ssme_gox_pos[2]), 1 );
	anim_ssme_gox_pos[2] = CreateAnimation( 0.0 );
	LogAnim( "anim_ssme_gox_pos[2]", anim_ssme_gox_pos[2] );
	AddManagedAnimationComponent( anim_ssme_gox_pos[2], 0.0, 1.0, SSME3_GOX_POS, parent );

	MGROUP_TRANSFORM* SSME3_VENT_POS = new MGROUP_TRANSFORM( LOCALVERTEXLIST, MAKEGROUPARRAY(&ssme_vent_pos[2]), 1 );
	anim_ssme_vent_pos[2] = CreateAnimation( 0.0 );
	LogAnim( "anim_ssme_vent_pos[2]", anim_ssme_vent_pos[2] );
	AddManagedAnimationComponent( anim_ssme_vent_pos[2], 0.0, 1.0, SSME3_VENT_POS, parent );


	// SBTCs
	static UINT LeftSBTC_GRP[1] = {GRP_LEFT_SBTC_VC};
	anim_leftsbtc = CreateAnimation( 0.6 );
	MGROUP_ROTATE* LeftSBTC = new MGROUP_ROTATE( mesh_vc, LeftSBTC_GRP, 1, _V( 0, 1.6685, 14.2797 ), _V( 1.0, 0.0, 0.0 ), static_cast<float>(60.0 * RAD) );
	parent = AddManagedAnimationComponent( anim_leftsbtc, 0.0, 1.0, LeftSBTC );

	static UINT LeftSBTCTO_GRP[1] = {GRP_LEFT_SBTC_TAKEOVER_VC};
	anim_leftsbtcto = CreateAnimation( 0.0 );
	MGROUP_TRANSLATE* LeftSBTCTO = new MGROUP_TRANSLATE( mesh_vc, LeftSBTCTO_GRP, 1, _V( -0.006, 0.0, 0.0 ) );
	AddManagedAnimationComponent( anim_leftsbtcto, 0.0, 1.0, LeftSBTCTO, parent );


	static UINT RightSBTC_GRP[1] = {GRP_RIGHT_SBTC_VC};
	anim_rightsbtc = CreateAnimation( 0.6 );
	MGROUP_ROTATE* RightSBTC = new MGROUP_ROTATE( mesh_vc, RightSBTC_GRP, 1, _V( 0, 1.621335, 14.255357 ), _V( 1.0, 0.0, 0.0 ), static_cast<float>(60.0 * RAD) );
	parent = AddManagedAnimationComponent( anim_rightsbtc, 0.0, 1.0, RightSBTC );

	static UINT RightSBTCTO_GRP[1] = {GRP_RIGHT_SBTC_TAKEOVER_VC};
	anim_rightsbtcto = CreateAnimation( 0.0 );
	MGROUP_TRANSLATE* RightSBTCTO = new MGROUP_TRANSLATE( mesh_vc, RightSBTCTO_GRP, 1, _V( -0.006, 0.0, 0.0 ) );
	AddManagedAnimationComponent( anim_rightsbtcto, 0.0, 1.0, RightSBTCTO, parent );


	// THCs
	anim_leftthcx = CreateAnimation( 0.5 );
	MGROUP_TRANSLATE* LeftTHCX = new MGROUP_TRANSLATE( LOCALVERTEXLIST, NULL, 0, _V( 0.0, -0.263031, 0.964787 ) * 0.0254 );
	parent = AddManagedAnimationComponent( anim_leftthcx, 0.0, 1.0, LeftTHCX );

	anim_leftthcy = CreateAnimation( 0.5 );
	MGROUP_TRANSLATE* LeftTHCY = new MGROUP_TRANSLATE( LOCALVERTEXLIST, NULL, 0, _V( 1.0, 0.0, 0.0 ) * 0.0254 );
	parent = AddManagedAnimationComponent( anim_leftthcy, 0.0, 1.0, LeftTHCY, parent );

	static UINT LeftTHC_GRP[2] = {GRP_THC_LEFT_VC, GRP_THC_LEFT_BOOT_TOP_VC};
	anim_leftthcz = CreateAnimation( 0.5 );
	MGROUP_TRANSLATE* LeftTHCZ = new MGROUP_TRANSLATE( mesh_vc, LeftTHC_GRP, 2, _V( 0.0, -0.964787, -0.263031 ) * 0.0254 );
	AddManagedAnimationComponent( anim_leftthcz, 0.0, 1.0, LeftTHCZ, parent );

	MGROUP_TRANSLATE* LeftTHCBootX = new MGROUP_TRANSLATE( LOCALVERTEXLIST, NULL, 0, _V( 0.0, -0.263031, 0.964787 ) * 0.0127 );
	parent = AddManagedAnimationComponent( anim_leftthcx, 0.0, 1.0, LeftTHCBootX );

	MGROUP_TRANSLATE* LeftTHCBootY = new MGROUP_TRANSLATE( LOCALVERTEXLIST, NULL, 0, _V( 1.0, 0.0, 0.0 ) * 0.0127 );
	parent = AddManagedAnimationComponent( anim_leftthcy, 0.0, 1.0, LeftTHCBootY, parent );

	static UINT LeftTHCBoot_GRP[1] = {GRP_THC_LEFT_BOOT_MID_VC};
	MGROUP_TRANSLATE* LeftTHCBootZ = new MGROUP_TRANSLATE( mesh_vc, LeftTHCBoot_GRP, 1, _V( 0.0, -0.964787, -0.263031 ) * 0.0127 );
	AddManagedAnimationComponent( anim_leftthcz, 0.0, 1.0, LeftTHCBootZ, parent );


	anim_aftthcx = CreateAnimation( 0.5 );
	MGROUP_TRANSLATE* AftTHCX = new MGROUP_TRANSLATE( LOCALVERTEXLIST, NULL, 0, _V( 0.0, 0.422618, -0.906308 ) * 0.0254 );
	parent = AddManagedAnimationComponent( anim_aftthcx, 0.0, 1.0, AftTHCX );

	anim_aftthcy = CreateAnimation( 0.5 );
	MGROUP_TRANSLATE* AftTHCY = new MGROUP_TRANSLATE( LOCALVERTEXLIST, NULL, 0, _V( 1.0, 0.0, 0.0 ) * 0.0254 );
	parent = AddManagedAnimationComponent( anim_aftthcy, 0.0, 1.0, AftTHCY, parent );

	static UINT AftTHC_GRP[2] = {GRP_THC_AFT_VC, GRP_THC_AFT_BOOT_TOP_VC};
	anim_aftthcz = CreateAnimation( 0.5 );
	MGROUP_TRANSLATE* AftTHCZ = new MGROUP_TRANSLATE( mesh_vc, AftTHC_GRP, 2, _V( 0.0, -0.906308, -0.422618 ) * 0.0254 );
	AddManagedAnimationComponent( anim_aftthcz, 0.0, 1.0, AftTHCZ, parent );

	MGROUP_TRANSLATE* AftTHCBootX = new MGROUP_TRANSLATE( LOCALVERTEXLIST, NULL, 0, _V( 0.0, 0.422618, -0.906308 ) * 0.0127 );
	parent = AddManagedAnimationComponent( anim_aftthcx, 0.0, 1.0, AftTHCBootX );

	MGROUP_TRANSLATE* AftTHCBootY = new MGROUP_TRANSLATE( LOCALVERTEXLIST, NULL, 0, _V( 1.0, 0.0, 0.0 ) * 0.0127 );
	parent = AddManagedAnimationComponent( anim_aftthcy, 0.0, 1.0, AftTHCBootY, parent );

	static UINT AftTHCBoot_GRP[1] = {GRP_THC_AFT_BOOT_MID_VC};
	MGROUP_TRANSLATE* AftTHCBootZ = new MGROUP_TRANSLATE( mesh_vc, AftTHCBoot_GRP, 1, _V( 0.0, -0.906308, -0.422618 ) * 0.0127 );
	AddManagedAnimationComponent( anim_aftthcz, 0.0, 1.0, AftTHCBootZ, parent );


	// RHCs
	anim_leftrhcr = CreateAnimation( 0.5 );
	MGROUP_ROTATE* LeftRHCR = new MGROUP_ROTATE( LOCALVERTEXLIST, NULL, 0, _V( -0.599696, 1.81767, 14.348 ), _V( 0.258819, 0.0, -0.965926 ), static_cast<float>(48.6 * RAD) );
	parent = AddManagedAnimationComponent( anim_leftrhcr, 0.0, 1.0, LeftRHCR );

	anim_leftrhcy = CreateAnimation( 0.5 );
	MGROUP_ROTATE* LeftRHCY = new MGROUP_ROTATE( LOCALVERTEXLIST, NULL, 0, _V( -0.599696, 0.0, 14.348 ), _V( 0.0, 1.0, 0.0 ), static_cast<float>(28.6 * RAD) );
	parent = AddManagedAnimationComponent( anim_leftrhcy, 0.0, 1.0, LeftRHCY, parent );

	static UINT LeftRHC_GRP[3] = {GRP_RHC_LEFT_VC, GRP_RHC_LEFT_BOOT_TOP_VC, GRP_RHC_LEFT_COMM_VC};
	anim_leftrhcp = CreateAnimation( 0.5 );
	MGROUP_ROTATE* LeftRHCP = new MGROUP_ROTATE( mesh_vc, LeftRHC_GRP, 3, _V( -0.599696, 1.93197, 14.348 ), _V( -0.965926, 0.0, -0.258819 ), static_cast<float>(48.6 * RAD) );
	parent = AddManagedAnimationComponent( anim_leftrhcp, 0.0, 1.0, LeftRHCP, parent );
	static UINT LeftRHCBfs_GRP[1] = {GRP_RHC_LEFT_BFS_MODE_VC};
	anim_rhcbfs[0] = CreateAnimation( 0.0 );
	AddManagedAnimationComponent( anim_rhcbfs[0], 0.0, 1.0, new MGROUP_TRANSLATE( mesh_vc, LeftRHCBfs_GRP, 1, _V( 0.0, -0.005, 0.0 ) ), parent );

	anim_leftrhctrimr = CreateAnimation( 0.5 );
	MGROUP_ROTATE* LeftRHCTrimR = new MGROUP_ROTATE( LOCALVERTEXLIST, NULL, 0, _V( -0.624313, 2.01477, 14.3656 ), _V( 0.224147, -0.5, -0.836517 ), static_cast<float>(10.0 * RAD) );
	parent = AddManagedAnimationComponent( anim_leftrhctrimr, 0.0, 1.0, LeftRHCTrimR, parent );

	static UINT LeftRHCTrim_GRP[1] = {GRP_RHC_LEFT_TRIM_VC};
	anim_leftrhctrimp = CreateAnimation( 0.5 );
	MGROUP_ROTATE* LeftRHCTrimP = new MGROUP_ROTATE( mesh_vc, LeftRHCTrim_GRP, 1, _V( -0.624313, 2.01477, 14.3656 ), _V( -0.965926, 0.0, -0.258819 ), static_cast<float>(10.0 * RAD) );
	AddManagedAnimationComponent( anim_leftrhctrimp, 0.0, 1.0, LeftRHCTrimP, parent );

	MGROUP_ROTATE* LeftRHCBootR = new MGROUP_ROTATE( LOCALVERTEXLIST, NULL, 0, _V( -0.599696, 1.81767, 14.348 ), _V( 0.258819, 0.0, -0.965926 ), static_cast<float>(24.3 * RAD) );
	parent = AddManagedAnimationComponent( anim_leftrhcr, 0.0, 1.0, LeftRHCBootR );

	MGROUP_ROTATE* LeftRHCBootY = new MGROUP_ROTATE( LOCALVERTEXLIST, NULL, 0, _V( -0.599696, 0.0, 14.348 ), _V( 0.0, 1.0, 0.0 ), static_cast<float>(14.3 * RAD) );
	parent = AddManagedAnimationComponent( anim_leftrhcy, 0.0, 1.0, LeftRHCBootY, parent );

	static UINT LeftRHCBoot_GRP[1] = {GRP_RHC_LEFT_BOOT_MID_VC};
	MGROUP_ROTATE* LeftRHCBootP = new MGROUP_ROTATE( mesh_vc, LeftRHCBoot_GRP, 1, _V( -0.599696, 1.93197, 14.348 ), _V( -0.965926, 0.0, -0.258819 ), static_cast<float>(24.3 * RAD) );
	AddManagedAnimationComponent( anim_leftrhcp, 0.0, 1.0, LeftRHCBootP, parent );


	anim_rightrhcr = CreateAnimation( 0.5 );
	MGROUP_ROTATE* RightRHCR = new MGROUP_ROTATE( LOCALVERTEXLIST, NULL, 0, _V( 0.602304, 1.81767, 14.348 ), _V( 0.258819, 0.0, -0.965926 ), static_cast<float>(48.6 * RAD) );
	parent = AddManagedAnimationComponent( anim_rightrhcr, 0.0, 1.0, RightRHCR );

	anim_rightrhcy = CreateAnimation( 0.5 );
	MGROUP_ROTATE* RightRHCY = new MGROUP_ROTATE( LOCALVERTEXLIST, NULL, 0, _V( 0.602304, 0.0, 14.348 ), _V( 0.0, 1.0, 0.0 ), static_cast<float>(28.6 * RAD) );
	parent = AddManagedAnimationComponent( anim_rightrhcy, 0.0, 1.0, RightRHCY, parent );

	static UINT RightRHC_GRP[3] = {GRP_RHC_RIGHT_VC, GRP_RHC_RIGHT_BOOT_TOP_VC, GRP_RHC_RIGHT_COMM_VC};
	anim_rightrhcp = CreateAnimation( 0.5 );
	MGROUP_ROTATE* RightRHCP = new MGROUP_ROTATE( mesh_vc, RightRHC_GRP, 3, _V( 0.602365, 1.93197, 14.348 ), _V( -0.965926, 0.0, -0.258819 ), static_cast<float>(48.6 * RAD) );
	parent = AddManagedAnimationComponent( anim_rightrhcp, 0.0, 1.0, RightRHCP, parent );
	static UINT RightRHCBfs_GRP[1] = {GRP_RHC_RIGHT_BFS_MODE_VC};
	anim_rhcbfs[1] = CreateAnimation( 0.0 );
	AddManagedAnimationComponent( anim_rhcbfs[1], 0.0, 1.0, new MGROUP_TRANSLATE( mesh_vc, RightRHCBfs_GRP, 1, _V( 0.0, -0.005, 0.0 ) ), parent );

	anim_rightrhctrimr = CreateAnimation( 0.5 );
	MGROUP_ROTATE* RightRHCTrimR = new MGROUP_ROTATE( LOCALVERTEXLIST, NULL, 0, _V( 0.577687, 2.01477, 14.3656 ), _V( 0.224147, -0.5, -0.836517 ), static_cast<float>(10.0 * RAD) );
	parent = AddManagedAnimationComponent( anim_rightrhctrimr, 0.0, 1.0,RightRHCTrimR, parent );

	static UINT RightRHCTrim_GRP[1] = {GRP_RHC_RIGHT_TRIM_VC};
	anim_rightrhctrimp = CreateAnimation( 0.5 );
	MGROUP_ROTATE* RightRHCTrimP = new MGROUP_ROTATE( mesh_vc,RightRHCTrim_GRP, 1, _V( 0.577687, 2.01477, 14.3656 ), _V( -0.965926, 0.0, -0.258819 ), static_cast<float>(10.0 * RAD) );
	AddManagedAnimationComponent( anim_rightrhctrimp, 0.0, 1.0, RightRHCTrimP, parent );

	MGROUP_ROTATE* RightRHCBootR = new MGROUP_ROTATE( LOCALVERTEXLIST, NULL, 0, _V( 0.602304, 1.81767, 14.348 ), _V( 0.258819, 0.0, -0.965926 ), static_cast<float>(24.3 * RAD) );
	parent = AddManagedAnimationComponent( anim_rightrhcr, 0.0, 1.0, RightRHCBootR );

	MGROUP_ROTATE* RightRHCBootY = new MGROUP_ROTATE( LOCALVERTEXLIST, NULL, 0, _V( 0.602304, 0.0, 14.348 ), _V( 0.0, 1.0, 0.0 ), static_cast<float>(14.3 * RAD) );
	parent = AddManagedAnimationComponent( anim_rightrhcy, 0.0, 1.0, RightRHCBootY, parent );

	static UINT RightRHCBoot_GRP[1] = {GRP_RHC_RIGHT_BOOT_MID_VC};
	MGROUP_ROTATE* RightRHCBootP = new MGROUP_ROTATE( mesh_vc, RightRHCBoot_GRP, 1, _V( 0.602365, 1.93197, 14.348 ), _V( -0.965926, 0.0, -0.258819 ), static_cast<float>(24.3 * RAD) );
	AddManagedAnimationComponent( anim_rightrhcp, 0.0, 1.0, RightRHCBootP, parent );


	anim_aftrhcr = CreateAnimation( 0.5 );
	MGROUP_ROTATE* AftRHCR = new MGROUP_ROTATE( LOCALVERTEXLIST, NULL, 0, _V( 0.078001, 2.764712, 12.373084 ), _V( 0.0, -0.642788, 0.766044 ), static_cast<float>(48.6 * RAD) );
	parent = AddManagedAnimationComponent( anim_aftrhcr, 0.0, 1.0, AftRHCR );

	anim_aftrhcy = CreateAnimation( 0.5 );
	MGROUP_ROTATE* AftRHCY = new MGROUP_ROTATE( LOCALVERTEXLIST, NULL, 0, _V( 0.078001, 2.764712, 12.373084 ), _V( 0.0, 0.766044, 0.642788 ), static_cast<float>(28.6 * RAD) );
	parent = AddManagedAnimationComponent( anim_aftrhcy, 0.0, 1.0, AftRHCY, parent );

	static UINT AftRHC_GRP[4] = {GRP_RHC_AFT_VC, GRP_RHC_AFT_BOOT_TOP_VC, GRP_RHC_AFT_BFS_MODE_VC, GRP_RHC_AFT_COMM_VC};
	anim_aftrhcp = CreateAnimation( 0.5 );
	MGROUP_ROTATE* AftRHCP = new MGROUP_ROTATE( mesh_vc, AftRHC_GRP, 4, _V( 0.0, 2.852271, 12.446555 ), _V( 1.0, 0.0, 0.0 ), static_cast<float>(48.6 * RAD) );
	parent = AddManagedAnimationComponent( anim_aftrhcp, 0.0, 1.0, AftRHCP, parent );

	anim_aftrhctrimr = CreateAnimation( 0.5 );
	MGROUP_ROTATE* AftRHCTrimR = new MGROUP_ROTATE( LOCALVERTEXLIST, NULL, 0, _V( 0.097226, 2.93072, 12.4819 ), _V( 0.0, -0.939693, 0.34202 ), static_cast<float>(10.0 * RAD) );
	parent = AddManagedAnimationComponent( anim_aftrhctrimr, 0.0, 1.0, AftRHCTrimR, parent );

	static UINT AftRHCTrim_GRP[1] = {GRP_RHC_AFT_TRIM_VC};
	anim_aftrhctrimp = CreateAnimation( 0.5 );
	MGROUP_ROTATE* AftRHCTrimP = new MGROUP_ROTATE( mesh_vc, AftRHCTrim_GRP, 1, _V( 0.0, 2.93072, 12.4819 ), _V( 1.0, 0.0, 0.0 ), static_cast<float>(10.0 * RAD) );
	AddManagedAnimationComponent( anim_aftrhctrimp, 0.0, 1.0, AftRHCTrimP, parent );

	MGROUP_ROTATE* AftRHCBootR = new MGROUP_ROTATE( LOCALVERTEXLIST, NULL, 0, _V( 0.078001, 2.764712, 12.373084 ), _V( 0.0, -0.642788, 0.766044 ), static_cast<float>(24.3 * RAD) );
	parent = AddManagedAnimationComponent( anim_aftrhcr, 0.0, 1.0, AftRHCBootR );

	MGROUP_ROTATE* AftRHCBootY = new MGROUP_ROTATE( LOCALVERTEXLIST, NULL, 0, _V( 0.078001, 2.764712, 12.373084 ), _V( 0.0, 0.766044, 0.642788 ), static_cast<float>(14.3 * RAD) );
	parent = AddManagedAnimationComponent( anim_aftrhcy, 0.0, 1.0, AftRHCBootY, parent );

	static UINT AftRHCBoot_GRP[1] = {GRP_RHC_AFT_BOOT_MID_VC};
	MGROUP_ROTATE* AftRHCBootP = new MGROUP_ROTATE( mesh_vc, AftRHCBoot_GRP, 1, _V( 0.0, 2.852271, 12.446555 ), _V( 1.0, 0.0, 0.0 ), static_cast<float>(24.3 * RAD) );
	AddManagedAnimationComponent( anim_aftrhcp, 0.0, 1.0, AftRHCBootP, parent );


	// RPTAs / brakes
	anim_rpta = CreateAnimation( 0.5 );
	static UINT LeftRPTALeft_GRP[2] = {GRP_RPTA_LEFT_LEFT_VC};
	MGROUP_ROTATE* LeftRPTALeft = new MGROUP_ROTATE( mesh_vc, LeftRPTALeft_GRP, 1, _V( 0.0, 1.72174, 14.8842 ), _V( 1.0, 0.0, 0.0 ), static_cast<float>(45.8 * RAD) );
	parent = AddManagedAnimationComponent( anim_rpta, 0.0, 1.0, LeftRPTALeft );

	static UINT LeftBrakeLeft_GRP[2] = {GRP_BRAKE_LEFT_LEFT_VC};
	anim_leftbrakel = CreateAnimation( 0.5 );
	MGROUP_ROTATE* LeftBrakeLeft = new MGROUP_ROTATE( mesh_vc, LeftBrakeLeft_GRP, 1, _V( 0.0, 1.54011, 14.8637 ), _V( 1.0, 0.0, 0.0 ), static_cast<float>(20.0 * RAD) );
	AddManagedAnimationComponent( anim_leftbrakel, 0.0, 1.0, LeftBrakeLeft, parent );

	static UINT LeftRPTARight_GRP[2] = {GRP_RPTA_LEFT_RIGHT_VC};
	MGROUP_ROTATE* LeftRPTARight = new MGROUP_ROTATE( mesh_vc, LeftRPTARight_GRP, 1, _V( 0.0, 1.72174, 14.8842 ), _V( -1.0, 0.0, 0.0 ), static_cast<float>(45.8 * RAD) );
	parent = AddManagedAnimationComponent( anim_rpta, 0.0, 1.0, LeftRPTARight );

	static UINT LeftBrakeRight_GRP[2] = {GRP_BRAKE_LEFT_RIGHT_VC};
	anim_leftbraker = CreateAnimation( 0.5 );
	MGROUP_ROTATE* LeftBrakeRight = new MGROUP_ROTATE( mesh_vc, LeftBrakeRight_GRP, 1, _V( 0.0, 1.54011, 14.8637 ), _V( 1.0, 0.0, 0.0 ), static_cast<float>(20.0 * RAD) );
	AddManagedAnimationComponent( anim_leftbraker, 0.0, 1.0, LeftBrakeRight, parent );


	static UINT RightRPTALeft_GRP[2] = {GRP_RPTA_RIGHT_LEFT_VC};
	MGROUP_ROTATE* RightRPTALeft = new MGROUP_ROTATE( mesh_vc, RightRPTALeft_GRP, 1, _V( 0.0, 1.72174, 14.8842 ), _V( 1.0, 0.0, 0.0 ), static_cast<float>(45.8 * RAD) );
	parent = AddManagedAnimationComponent( anim_rpta, 0.0, 1.0, RightRPTALeft );

	static UINT RightBrakeLeft_GRP[2] = {GRP_BRAKE_RIGHT_LEFT_VC};
	anim_rightbrakel = CreateAnimation( 0.5 );
	MGROUP_ROTATE* RightBrakeLeft = new MGROUP_ROTATE( mesh_vc, RightBrakeLeft_GRP, 1, _V( 0.0, 1.54011, 14.8637 ), _V( 1.0, 0.0, 0.0 ), static_cast<float>(20.0 * RAD) );
	AddManagedAnimationComponent( anim_rightbrakel, 0.0, 1.0, RightBrakeLeft, parent );

	static UINT RightRPTARight_GRP[2] = {GRP_RPTA_RIGHT_RIGHT_VC};
	MGROUP_ROTATE* RightRPTARight = new MGROUP_ROTATE( mesh_vc, RightRPTARight_GRP, 1, _V( 0.0, 1.72174, 14.8842 ), _V( -1.0, 0.0, 0.0 ), static_cast<float>(45.8 * RAD) );
	parent = AddManagedAnimationComponent( anim_rpta, 0.0, 1.0, RightRPTARight );

	static UINT RightBrakeRight_GRP[2] = {GRP_BRAKE_RIGHT_RIGHT_VC};
	anim_rightbraker = CreateAnimation( 0.5 );
	MGROUP_ROTATE* RightBrakeRight = new MGROUP_ROTATE( mesh_vc, RightBrakeRight_GRP, 1, _V( 0.0, 1.54011, 14.8637 ), _V( 1.0, 0.0, 0.0 ), static_cast<float>(20.0 * RAD) );
	AddManagedAnimationComponent( anim_rightbraker, 0.0, 1.0, RightBrakeRight, parent );


	// OMS
	MGROUP_ROTATE* LeftOMSPitch = new MGROUP_ROTATE( LOCALVERTEXLIST, NULL, 0, L_OMS_REF, L_OMS_AXIS_PITCH, static_cast<float>(OMS_PITCH_RANGE * 2.0 * RAD) );
	anim_leftOMSpitch = CreateAnimation( 0.5 );
	LogAnim( "anim_leftOMSpitch", anim_leftOMSpitch );
	parent = AddManagedAnimationComponent( anim_leftOMSpitch, 0.0, 1.0, LeftOMSPitch );

	static UINT LeftOMS_Grp[2] = {GRP_OME_LEFT, GRP_OME_EYELID_LEFT};
	MGROUP_ROTATE* LeftOMSYaw = new MGROUP_ROTATE( midx, LeftOMS_Grp, 2, L_OMS_REF, L_OMS_AXIS_YAW, static_cast<float>(OMS_YAW_RANGE * 2.0 * RAD) );
	anim_leftOMSyaw = CreateAnimation( 0.5 );
	LogAnim( "anim_leftOMSyaw", anim_leftOMSyaw );
	AddManagedAnimationComponent( anim_leftOMSyaw, 0.0, 1.0, LeftOMSYaw, parent );


	MGROUP_ROTATE* RightOMSPitch = new MGROUP_ROTATE( LOCALVERTEXLIST, NULL, 0, R_OMS_REF, R_OMS_AXIS_PITCH, static_cast<float>(OMS_PITCH_RANGE * 2.0 * RAD) );
	anim_rightOMSpitch = CreateAnimation( 0.5 );
	LogAnim( "anim_rightOMSpitch", anim_rightOMSpitch );
	parent = AddManagedAnimationComponent( anim_rightOMSpitch, 0.0, 1.0, RightOMSPitch );

	static UINT RightOMS_Grp[2] = {GRP_OME_RIGHT, GRP_OME_EYELID_RIGHT};
	MGROUP_ROTATE* RightOMSYaw = new MGROUP_ROTATE( midx, RightOMS_Grp, 2, R_OMS_REF, R_OMS_AXIS_YAW, static_cast<float>(OMS_YAW_RANGE * 2.0 * RAD) );
	anim_rightOMSyaw = CreateAnimation( 0.5 );
	LogAnim( "anim_rightOMSyaw", anim_rightOMSyaw );
	AddManagedAnimationComponent( anim_rightOMSyaw, 0.0, 1.0, RightOMSYaw, parent );

	EndLoggingAnims();
	return;
}

void Atlantis::DefineAttachments(const VECTOR3& ofs0)
{
	//// to parent ////
	// 0
	if (ahHDP) SetAttachmentParams( ahHDP, POS_HDP, _V( 0.0, 0.0, -1.0 ), _V( 0.0, 1.0, 0.0 ) );
	else ahHDP = CreateAttachment( true, POS_HDP, _V( 0.0, 0.0, -1.0 ), _V( 0.0, 1.0, 0.0 ), "XHDP" );

	// 1
	if (ahTow) SetAttachmentParams( ahTow, POS_TOW, _V( 0.0, 0.0749788, 0.997185 ), _V( 0.0, 0.997185, -0.0749787 ) );
	else ahTow = CreateAttachment( true, POS_TOW, _V( 0.0, 0.0749788, 0.997185 ), _V( 0.0, 0.997185, -0.0749787 ), "T" );


	//// to child ////
	// 0. port RMS / Payload MPM / SPDS
	if (pRMS) pRMS->CreateAttachment();
	else if (pSPDS) pSPDS->CreateAttachment();
	else CreateAttachment( false, _V( 0.0, 0.0, 0.0 ), _V( 1.0, 0.0, 0.0 ), _V( 0.0, 1.0, 0.0 ), "INVALID" );

	// 1. stbd RMS / Payload MPM / SPDS
	if (pPLMPM) pPLMPM->CreateAttachment();
	else CreateAttachment( false, _V( 0.0, 0.0, 0.0 ), _V( 1.0, 0.0, 0.0 ), _V( 0.0, 1.0, 0.0 ), "INVALID" );

	/*
	MMU / airlock payload
	2. port
	3. stbd
	*/
	CreateAttachment( false, ofs0 + OFS_PORTMMU, _V( 1.0, 0.0, 0.0 ), _V( 0.0, 0.0, 1.0 ), "XS" );
	CreateAttachment( false, ofs0 + OFS_STBDMMU, _V( -1.0, 0.0, 0.0 ), _V( 0.0, 0.0, 1.0 ), "XS" );

	// 4 (unassigned)
	CreateAttachment( false, _V( 0.0, 0.0, 0.0 ), _V( 1.0, 0.0, 0.0 ), _V( 0.0, 1.0, 0.0 ), "INVALID" );

	/*
	Active (centerline) payloads
	5. Active payload 1
	6. Active payload 2
	7. Active payload 3
	8. Active payload 4
	9. Active payload 5
	*/
	for (unsigned int i = 0; i < 5; i++)
	{
		if (pActiveLatches[i]) pActiveLatches[i]->CreateAttachment();
		else CreateAttachment( false, _V( 0.0, 0.0, 0.0 ), _V( 1.0, 0.0, 0.0 ), _V( 0.0, 1.0, 0.0 ), "INVALID" );// dummy
	}

	/*
	Passive payloads:
	10. Passive payload 1
	11. Passive payload 2
	12. Passive payload 3
	13. Passive payload 4
	14. Passive payload 5

	Passive bay bridge payloads
	15. Passive bay bridge 1
	16. Passive bay bridge 2
	17. Passive bay bridge 3
	18. Passive bay bridge 4
	19. Passive bay bridge 5
	20. Passive bay bridge 6
	21. Passive bay bridge 7
	22. Passive bay bridge 8
	*/
	pPayloadBay->CreateAttachments();

	/*
	Large upper stage
	23. CISS / ASE IUS
	*/
	if (pASE_IUS) pASE_IUS->CreateAttachment();
	else if (pCISS) pCISS->CreateAttachment();
	else CreateAttachment( false, _V( 0.0, 0.0, 0.0 ), _V( 1.0, 0.0, 0.0 ), _V( 0.0, 1.0, 0.0 ), "INVALID" );

	/*
	Small upper stages
	24. Small upper stage 1
	25. Small upper stage 2
	26. Small upper stage 3
	*/
	// TODO
	CreateAttachment( false, _V( 0.0, 0.0, 0.0 ), _V( 1.0, 0.0, 0.0 ), _V( 0.0, 1.0, 0.0 ), "INVALID" );
	CreateAttachment( false, _V( 0.0, 0.0, 0.0 ), _V( 1.0, 0.0, 0.0 ), _V( 0.0, 1.0, 0.0 ), "INVALID" );
	CreateAttachment( false, _V( 0.0, 0.0, 0.0 ), _V( 1.0, 0.0, 0.0 ), _V( 0.0, 1.0, 0.0 ), "INVALID" );

	/*
	27. ET
	28. LSRB
	29. RSRB
	*/
	ahET = CreateAttachment( false, ET_OFFSET + ofs0, _V( 0.0, 1.0, 0.0 ), _V( 0.0, 0.0, 1.0 ), "SSV_ET" );
	ahLeftSRB = CreateAttachment( false, LSRB_OFFSET + ofs0, _V( -1.0, 0.0, 0.0 ), _V( 0.0, 0.0, 1.0 ), "SSV_SRB" );
	ahRightSRB = CreateAttachment( false, RSRB_OFFSET + ofs0, _V( -1.0, 0.0, 0.0 ), _V( 0.0, 0.0, 1.0 ), "SSV_SRB" );


#ifdef _DEBUG
	oapiWriteLogV( "(SSV_OV) [INFO] Attachment count: %d to parent, %d to child", AttachmentCount( true ), AttachmentCount( false ) );
#endif// _DEBUG
	return;
}


void Atlantis::AddOrbiterVisual()
{
	huds.hudcnt = VC_HUDPOS_CDR;

	bHasODS = pMission->HasODS();
	bHasExtAL = pMission->HasExtAL();

	if (mesh_orbiter == MESH_UNDEFINED) {

		// ***** Load meshes
		mesh_vcexternal = AddMesh( hOrbiterVCExternalMesh, &VC_EXTERNAL_OFFSET );
		SetMeshVisibilityMode( mesh_vcexternal, MESHVIS_EXTERNAL );

		mesh_orbiter = AddMesh( hOrbiterMesh, &OFS_ZERO);
		SetMeshVisibilityMode( mesh_orbiter, MESHVIS_EXTERNAL | MESHVIS_VC | MESHVIS_EXTPASS );

		for (int i = 0; i < 3; i++)
		{
			mesh_ssme[i] = AddMesh( hSSMEMesh[i], &SSME_REF[i] );
			SetMeshVisibilityMode( mesh_ssme[i], MESHVIS_EXTERNAL | MESHVIS_VC | MESHVIS_EXTPASS );
		}

		// load correct vertical tail
		if (pMission->GetOrbiter() == "Columbia")
		{
			if (pMission->HasDragChute())
			{
				hVerticalTailMesh = oapiLoadMeshGlobal( MESHNAME_OV_VERTICALTAIL_OV102_DC );
				oapiWriteLog( "(SSV_OV) [INFO] OV-102 DC vertical tail mesh loaded" );
			}
			else
			{
				if (pMission->UseSILTS())
				{
					hVerticalTailMesh = oapiLoadMeshGlobal( MESHNAME_OV_VERTICALTAIL_OV102_SILTS );
					oapiWriteLog( "(SSV_OV) [INFO] OV-102 SILTS vertical tail mesh loaded" );
				}
				else
				{
					hVerticalTailMesh = oapiLoadMeshGlobal( MESHNAME_OV_VERTICALTAIL_OV102 );
					oapiWriteLog( "(SSV_OV) [INFO] OV-102 vertical tail mesh loaded" );
				}
			}
		}
		else if (pMission->GetOrbiter() == "Challenger")
		{
			hVerticalTailMesh = oapiLoadMeshGlobal( MESHNAME_OV_VERTICALTAIL_OV099 );
			oapiWriteLog( "(SSV_OV) [INFO] OV-099 vertical tail mesh loaded" );
		}
		else if ((pMission->GetOrbiter() == "Discovery") || (pMission->GetOrbiter() == "Atlantis"))
		{
			if (pMission->HasDragChute())
			{
				hVerticalTailMesh = oapiLoadMeshGlobal( MESHNAME_OV_VERTICALTAIL_OV105 );
				oapiWriteLog( "(SSV_OV) [INFO] OV-105 vertical tail mesh loaded" );
			}
			else
			{
				hVerticalTailMesh = oapiLoadMeshGlobal( MESHNAME_OV_VERTICALTAIL_OV099 );
				oapiWriteLog( "(SSV_OV) [INFO] OV-099 vertical tail mesh loaded" );
			}
		}
		else if (pMission->GetOrbiter() == "Endeavour")
		{
			hVerticalTailMesh = oapiLoadMeshGlobal( MESHNAME_OV_VERTICALTAIL_OV105 );
			oapiWriteLog( "(SSV_OV) [INFO] OV-105 vertical tail mesh loaded" );
		}
		else
		{
			// default to Challenger tail
			hVerticalTailMesh = oapiLoadMeshGlobal( MESHNAME_OV_VERTICALTAIL_OV099 );
			oapiWriteLog( "(SSV_OV) [INFO] default (OV-099) vertical tail mesh loaded" );
		}

		mesh_verticaltail = AddMesh( hVerticalTailMesh );
		SetMeshVisibilityMode( mesh_verticaltail, MESHVIS_EXTERNAL | MESHVIS_VC | MESHVIS_EXTPASS );
		oapiWriteLog( "(SSV_OV) [INFO] vertical tail mesh added" );

		/*if (pMission->HasOMSKit() == true)
		{
			hOMSKitMesh = oapiLoadMeshGlobal( MESHNAME_OMSKIT );
			mesh_OMSKit = AddMesh( hOMSKitMesh, &OMSKIT_OFFSET );
			SetMeshVisibilityMode( mesh_OMSKit, MESHVIS_EXTERNAL | MESHVIS_VC | MESHVIS_EXTPASS );
			oapiWriteLog( "(SSV_OV) [INFO] OMS pallet mesh added" );
		}*/

		mesh_vc = AddMesh(hOrbiterVCMesh, &VC_OFFSET);
		SetMeshVisibilityMode(mesh_vc, MESHVIS_VC);

		mesh_middeck = AddMesh(hMidDeckMesh, &VC_OFFSET);
		//Only make visible when actually inside the mid deck
		bMidDeckVisible = false;
		SetMeshVisibilityMode(mesh_middeck, MESHVIS_NEVER);

		pgForward->AddMeshes( VC_OFFSET );
		pgForward->DefineVC();
		pgForward->DefineVCAnimations(mesh_vc);

		pgLeft->AddMeshes( VC_OFFSET );
		pgLeft->DefineVC();
		pgLeft->DefineVCAnimations(mesh_vc);

		pgCenter->AddMeshes( VC_OFFSET );
		pgCenter->DefineVC();
		pgCenter->DefineVCAnimations(mesh_vc);

		pgRight->AddMeshes( VC_OFFSET );
		pgRight->DefineVC();
		pgRight->DefineVCAnimations(mesh_vc);

		pgOverhead->AddMeshes( VC_OFFSET );
		pgOverhead->DefineVC();
		pgOverhead->DefineVCAnimations(mesh_vc);

		pgOverheadAft->AddMeshes( VC_OFFSET );
		pgOverheadAft->DefineVC();
		pgOverheadAft->DefineVCAnimations(mesh_vc);

		pgAftPort->AddMeshes( VC_OFFSET );
		pgAftPort->DefineVC();
		pgAftPort->DefineVCAnimations(mesh_vc);

		pgAft->AddMeshes( VC_OFFSET );
		pgAft->DefineVC();
		pgAft->DefineVCAnimations(mesh_vc);

		pgAftStbd->AddMeshes( VC_OFFSET );
		pgAftStbd->DefineVC();
		pgAftStbd->DefineVCAnimations(mesh_vc);

		huds.nmesh = mesh_vc;

		// ***** Attachment definitions
		DefineAttachments(OFS_ZERO);

		// ***** Cockpit camera definition

		SetCameraOffset(_V(-0.67, 2.55, 14.4));
		oapiVCRegisterHUD(&huds); // register changes in HUD parameters

		DefineAnimations();
	}
}

void Atlantis::SeparateBoosters(double met)
{
	//char buffer[120];

	double thrust_level, prop_level;
	GetSRBInterface( LEFT )->GetSRB_State( met, thrust_level, prop_level, SRBpc );
	prop_level = GetPropellantMass( ph_srb ) / GetPropellantMaxMass( ph_srb );

	DetachSRB( LEFT, thrust_level, prop_level );
	DetachSRB( RIGHT, thrust_level, prop_level );

	/*sprintf(buffer, "MG_Atlantis: Residual SRB propellant mass is %f kg\n", GetPropellantMass(ph_srb));
	oapiWriteLog(buffer);*/

	// Remove SRB's from Shuttle instance
	for (int i = 0; i < 2; i++)
	{
		if (pshSlag1[i]) DelExhaustStream( pshSlag1[i] );
		if (pshSlag2[i]) DelExhaustStream( pshSlag2[i] );
		if (pshSlag3[i]) DelExhaustStream( pshSlag3[i] );
		pshSlag1[i] = NULL;
		pshSlag2[i] = NULL;
		pshSlag3[i] = NULL;

		if (pshSRBFlame[i]) DelExhaustStream( pshSRBFlame[i] );
		if (pshSRBSmoke[i]) DelExhaustStream( pshSRBSmoke[i] );
		pshSRBFlame[i] = NULL;
		pshSRBSmoke[i] = NULL;
	}
	DelPropellantResource( ph_srb );
	DelThruster( th_srb[0] );
	DelThruster( th_srb[1] );

	// reconfigure
	SetOrbiterTankConfiguration();
	oapiWriteLog( "(SSV_OV) [INFO] SRBs separated" );

	//stop playing sound
	SoundStop( pXRSound, SSME_RUNNING );

	// change ET texture
	OBJHANDLE hTank = GetAttachmentStatus( ahET );
	if (hTank)
	{
		VESSEL* vET = oapiGetVesselInterface( hTank );
		if (vET->Version() >= 2)
			((VESSEL3*)vET)->clbkGeneric( VMSG_USER + 0x0001, 0, NULL );
	}
	return;
}

void Atlantis::DetachSRB(SIDE side, double thrust, double prop)
{
	SRB* pSRB = GetSRBInterface(side);
	if (side == LEFT) DetachChild( ahLeftSRB );
	else DetachChild( ahRightSRB );
	pSRB->SetPostSeparationState(oapiGetSimTime() - met, thrust, prop);
}

constexpr double ETSEP_TELEMETRY_DURATION = 600.0;
constexpr double ETSEP_TELEMETRY_DENSE_DURATION = 12.0;

void Atlantis::SeparateTank(void)
{
	if (etSepReleased || !GetAttachmentStatus( ahET )) return;
	etSepTelemetryTank = GetAttachmentStatus( ahET );
	etSepTelemetryEnd = oapiGetSimTime() + ETSEP_TELEMETRY_DURATION;
	etSepTelemetryNext = oapiGetSimTime();
	etSepMinCenterDistance = etSepMinInterfaceGap = -1.0;
	etSepMinReferenceDistance = -1.0;
	LogETSepRelativeState( oapiGetSimTime(), "BEFORE_RELEASE" );
	DetachChild( ahET );
	if (GetAttachmentStatus( ahET ))
	{
		etSepTelemetryTank = nullptr;
		return;
	}
	etSepReleased = true;

	// create separate tanks for MPS dumps
	// using remaining mass in manifold to estimate LO2 & LH2 masses
	phLOXdump = CreatePropellantResource(LOXmass);
	phLH2dump = CreatePropellantResource(LH2mass);

	// re-map vents prop sources
	for (int i = 0; i < 3; i++)
	{
		if (thMPSDump[i] != NULL) SetThrusterResource( thMPSDump[i], phLOXdump );
	}
	if (thMPSDump[3] != NULL) SetThrusterResource( thMPSDump[3], phLH2dump );
	if (thMPSDump[4] != NULL) SetThrusterResource( thMPSDump[4], phLH2dump );
	if (thMPSDump[5] != NULL) SetThrusterResource( thMPSDump[5], phLOXdump );
	if (thMPSDump[6] != NULL) SetThrusterResource( thMPSDump[6], phLH2dump );
	if (thMPSDump[7] != NULL) SetThrusterResource( thMPSDump[7], phLOXdump );

	// delete joint mps manifold
	DelPropellantResource(ph_mps);

	// reconfigure
	SetOrbiterConfiguration();
	LogETSepRelativeState( oapiGetSimTime(), "RELEASE" );
}

void Atlantis::LogETSepRelativeState( double simt, const char* phase )
{
	const double denseEnd = etSepTelemetryEnd - ETSEP_TELEMETRY_DURATION + ETSEP_TELEMETRY_DENSE_DURATION;
	if (!phase && (simt > denseEnd) && (simt < etSepTelemetryNext) && (simt < etSepTelemetryEnd)) return;
	if (!oapiIsVessel( etSepTelemetryTank ))
	{
		if (flightlog::Writer* rcs = RcsLog()) rcs->Line( "ETSEP_REL_END simt=%.6f met=%.6f reason=tank_unavailable", simt, GetMET() );
		etSepTelemetryTank = nullptr;
		return;
	}
	VESSEL* tank = oapiGetVesselInterface( etSepTelemetryTank );
	VECTOR3 ovPos, etPos, ovVel, etVel, ovOmega, etOmega;
	MATRIX3 ovRot, etRot;
	GetGlobalPos( ovPos );
	tank->GetGlobalPos( etPos );
	GetGlobalVel( ovVel );
	tank->GetGlobalVel( etVel );
	GetRotationMatrix( ovRot );
	tank->GetRotationMatrix( etRot );
	GetAngularVel( ovOmega );
	tank->GetAngularVel( etOmega );
	// The matching structural attachment points are geometric references, not mesh-surface clearance.
	VECTOR3 ovAttach, etAttach, direction, rotation, ovJoint, etJoint;
	GetAttachmentParams( ahET, ovAttach, direction, rotation );
	tank->GetAttachmentParams( tank->GetAttachmentHandle( true, 0 ), etAttach, direction, rotation );
	Local2Global( ovAttach, ovJoint );
	tank->Local2Global( etAttach, etJoint );
	const auto state = etseptelemetry::Measure( ovPos, etPos, ovVel, etVel, ovRot, etRot, ovJoint, etJoint, orbiter_ofs );
	if (etSepReleased)
	{
		etseptelemetry::ObserveMinimum( state.centerDistance, etSepMinCenterDistance );
		etseptelemetry::ObserveMinimum( state.interfaceGap, etSepMinInterfaceGap );
		etseptelemetry::ObserveMinimum( state.referenceDistance, etSepMinReferenceDistance );
	}
	const bool end = simt >= etSepTelemetryEnd;
	if (phase || end || (simt >= etSepTelemetryNext))
	{
		if (flightlog::Writer* rcs = RcsLog())
			rcs->Line( "ETSEP_REL simt=%.6f met=%.6f phase=%s rel_pos_ov_m=%.6f,%.6f,%.6f rel_vel_ov_mps=%.6f,%.6f,%.6f et_axes_ov=%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f ov_omega_body_radps=%.9f,%.9f,%.9f et_omega_body_radps=%.9f,%.9f,%.9f center_distance_m=%.6f interface_gap_m=%.6f min_center_distance_m=%.6f min_interface_gap_m=%.6f rel_ref_pos_ov_m=%.6f,%.6f,%.6f ref_distance_m=%.6f min_ref_distance_m=%.6f ov_cg_ref_m=%.6f,%.6f,%.6f",
				simt, GetMET(), phase ? phase : (end ? "END" : "COAST"), state.position.x, state.position.y, state.position.z, state.velocity.x, state.velocity.y, state.velocity.z,
				state.x.x, state.x.y, state.x.z, state.y.x, state.y.y, state.y.z, state.z.x, state.z.y, state.z.z, ovOmega.x, ovOmega.y, ovOmega.z, etOmega.x, etOmega.y, etOmega.z,
				state.centerDistance, state.interfaceGap, etSepMinCenterDistance, etSepMinInterfaceGap,
				state.referencePosition.x, state.referencePosition.y, state.referencePosition.z, state.referenceDistance, etSepMinReferenceDistance, currentCoG.x, currentCoG.y, currentCoG.z );
		if (flightlog::Writer* rcs = RcsLog())
		{
			double mass[4], pressure[2], level[3];
			const double tankStateSimt = static_cast<ET*>( tank )->GetVentTelemetry( mass, pressure, level );
			VECTOR3 tankPMI;
			tank->GetPMI( tankPMI );
			rcs->Line( "ETSEP_TANK simt=%.6f met=%.6f tank_state_simt=%.6f mass_kg=%.6f pmi_m2=%.6f,%.6f,%.6f lox_kg=%.6f lh2_kg=%.6f gox_kg=%.6f gh2_kg=%.6f lox_pa=%.3f lh2_pa=%.3f vent_level=%.6f,%.6f,%.6f",
				simt, GetMET(), tankStateSimt, tank->GetMass(), tankPMI.x, tankPMI.y, tankPMI.z, mass[0], mass[1], mass[2], mass[3], pressure[0], pressure[1], level[0], level[1], level[2] );
		}
		etSepTelemetryNext = simt + ((simt < denseEnd) ? 0.1 : 5.0);
	}
	if (end) etSepTelemetryTank = nullptr;
}

ET* Atlantis::GetTankInterface() const
{
	OBJHANDLE hTank = GetAttachmentStatus(ahET);
	if (hTank)
		return static_cast<ET*>(oapiGetVesselInterface(hTank));
	return NULL;
}

SRB* Atlantis::GetSRBInterface(SIDE side) const
{
	OBJHANDLE hSRB = NULL;
	if (side == LEFT)
	{
		if (!ahLeftSRB) return NULL;
		hSRB = GetAttachmentStatus(ahLeftSRB);
	}
	else
	{
		if (!ahRightSRB) return NULL;
		hSRB = GetAttachmentStatus(ahRightSRB);
	}

	if (hSRB)
		return static_cast<SRB*>(oapiGetVesselInterface(hSRB));
	return NULL;
}

bool Atlantis::HydraulicsOK( void ) const
{
	return ((pAPU[0]->GetHydraulicPressure() >= 2800) || (pAPU[1]->GetHydraulicPressure() >= 2800) || (pAPU[2]->GetHydraulicPressure() >= 2800));
}

void Atlantis::GimbalOMS( unsigned int engine, double pitch, double yaw )
{
	assert( (engine <= 1) && "Atlantis::GimbalOMS.engine" );

	VECTOR3 dir = CalcOMSThrustDir( engine, pitch, yaw );

	SetThrusterDir( th_oms[engine], dir );

	if (engine == 0)
	{
		SetAnimation( anim_leftOMSpitch, (pitch + OMS_PITCH_RANGE) / (OMS_PITCH_RANGE * 2.0) );
		SetAnimation( anim_leftOMSyaw, (yaw + OMS_YAW_RANGE) / (OMS_YAW_RANGE * 2.0) );
	}
	else
	{
		SetAnimation( anim_rightOMSpitch, (pitch + OMS_PITCH_RANGE) / (OMS_PITCH_RANGE * 2.0) );
		SetAnimation( anim_rightOMSyaw, (yaw + OMS_YAW_RANGE) / (OMS_YAW_RANGE * 2.0) );
	}

	/*char cbuf[255];
	sprintf_s(cbuf, 255, "OMS DIR: %d %f %f %f", engine, dir.x, dir.y, dir.z);
	oapiWriteLog(cbuf);*/
	return;
}

double Atlantis::CalcNetSSMEThrust() const
{
	VECTOR3 N = _V(0, 0, 0), F, M;
	for (int i = 0; i < 3; i++) {
		GetThrusterMoment(th_ssme[i], F, M);
		N += F;
	}
	return length(N);
}

double Atlantis::GetSSMEISP() const
{
	return GetThrusterIsp(th_ssme[0]);
}

void Atlantis::CalcSSMEThrustAngles( unsigned int eng, double& degAngleP, double& degAngleY ) const
{
	assert( (eng <= 3) && "Atlantis::CalcSSMEThrustAngles.eng" );

	VECTOR3 N = _V(0, 0, 0);
	VECTOR3 dir = _V(0, 0, 0);
	if (eng == 0)
	{
		for (int i = 0; i < 3; i++) {
			GetThrusterRef(th_ssme[i], dir);
			dir = Normalize(-dir);
			N += dir*GetThrusterLevel(th_ssme[i]);
		}
	}
	else
	{
		GetThrusterRef(th_ssme[eng - 1], dir);
		N = -dir;
	}
	degAngleP = DEG*atan2(N.y, N.z);
	degAngleY = -DEG*atan2(cos(RAD*degAngleP) * N.x, N.z);
}

void Atlantis::ShowMidDeck()
{
	if (!bMidDeckVisible)
	{
		SetMeshVisibilityMode(mesh_middeck, MESHVIS_VC);
		bMidDeckVisible = true;
	}
}
void Atlantis::HideMidDeck()
{
	if (bMidDeckVisible)
	{
		SetMeshVisibilityMode(mesh_middeck, MESHVIS_NEVER);
		bMidDeckVisible = false;
	}
}

void Atlantis::ManLandingGearArm( void )
{
	LandingGearArm.SetLine();
	return;
}

void Atlantis::ManLandingGearDown( void )
{
	LandingGearDown.SetLine();
	return;
}

void Atlantis::DefineTouchdownPoints()
{
	switch (status)
	{
		//case STATE_PRELAUNCH:// set in first call to clbkPreStep() with exact pad/MLP elevation
		case STATE_STAGE1:
		case STATE_STAGE2:
			 {
				DWORD ntdvtx = 4;
				static TOUCHDOWNVTX tdvtx[4] = {
					{_V( 0, -10, -55.8 ), 1e5, 1e2, 0.5, 0.005},
					{_V( -7, 7, -55.8 ), 1e5, 1e2, 0.5, 0.005},
					{_V( 7, 7, -55.8 ), 1e5, 1e2, 0.5, 0.005},
					{_V( 0, 0, 20 ), 1e5, 1e2, 0.5}
				};
				SetTouchdownPoints( tdvtx, ntdvtx );
			 }
			break;
		case STATE_ORBITER:
			{
				DWORD ntdvtx = 11;
				static TOUCHDOWNVTX tdvtx[11];
				const double stiffness_MLG = 1e7;
				const double damping_MLG = 7e5;
				const double stiffness_NLG = 1e7;
				const double damping_NLG = 7e5;
				const double stiffness_other = 1e7;
				const double damping_other = 1e6;
				// points do not necessarily represent EXACT locations in order to decrease total point count
				// nose tip
				tdvtx[3].pos = _V( 0, -2.0295, 18.6573 ) + orbiter_ofs;
				tdvtx[3].stiffness = stiffness_other;
				tdvtx[3].damping = damping_other;
				tdvtx[3].mu = 1;
				//tdvtx[3].mu_lng = 0;
				// top of forward fuselage
				tdvtx[4].pos = _V( 0, 2.044398, 11.882727 ) + orbiter_ofs;
				tdvtx[4].stiffness = stiffness_other;
				tdvtx[4].damping = damping_other;
				tdvtx[4].mu = 1;
				//tdvtx[4].mu_lng = 0;
				// fwd top of tail
				tdvtx[5].pos = _V( 0, 10.158712, -16.740328 ) + orbiter_ofs;
				tdvtx[5].stiffness = stiffness_other;
				tdvtx[5].damping = damping_other;
				tdvtx[5].mu = 1;
				//tdvtx[5].mu_lng = 0;
				// aft top of tail
				tdvtx[6].pos = _V( 0, 10.158712, -18.880327 ) + orbiter_ofs;
				tdvtx[6].stiffness = stiffness_other;
				tdvtx[6].damping = damping_other;
				tdvtx[6].mu = 1;
				//tdvtx[6].mu_lng = 0;
				{
					const VECTOR3 BODYFLAP_REF = _V( 0.0, -3.2973, -14.6738 );
					MATRIX3 rm = rotm( _V( -1.0, 0.0, 0.0 ), aerosurfaces.BodyFlap * RAD );
					VECTOR3 tippos = _V( -2.80298, -3.3481, -16.731199 );
					tippos = mul( rm, tippos - BODYFLAP_REF ) + BODYFLAP_REF;

					// BF LH tip
					tdvtx[7].pos = tippos + orbiter_ofs;
					tdvtx[7].stiffness = stiffness_other;
					tdvtx[7].damping = damping_other;
					tdvtx[7].mu = 1;
					//tdvtx[7].mu_lng = 0;
					// BF RH tip
					tippos.x = -tippos.x;
					tdvtx[8].pos = tippos + orbiter_ofs;
					tdvtx[8].stiffness = stiffness_other;
					tdvtx[8].damping = damping_other;
					tdvtx[8].mu = 1;
					//tdvtx[8].mu_lng = 0;
				}
				// LH wing tip
				tdvtx[9].pos = _V( -12.3260, -2.7311, -10.5948 ) + orbiter_ofs;
				tdvtx[9].stiffness = stiffness_other;
				tdvtx[9].damping = damping_other;
				tdvtx[9].mu = 1;
				//tdvtx[9].mu_lng = 0;
				// RH wing tip
				tdvtx[10].pos = _V( 12.3260, -2.7311, -10.5948 ) + orbiter_ofs;
				tdvtx[10].stiffness = stiffness_other;
				tdvtx[10].damping = damping_other;
				tdvtx[10].mu = 1;
				//tdvtx[10].mu_lng = 0;

				// TODO improve to allow points to move with individual gear motion
				if (aerosurfaces.LandingGear == 98.0)// HACK using gear aero position
				{// gear fully deployed
					// NLG (open)
					tdvtx[0].pos = _V( 0.0, -5.350457, 14.73767 ) + orbiter_ofs;
					tdvtx[0].stiffness = stiffness_NLG;
					tdvtx[0].damping = damping_NLG;
					tdvtx[0].mu = 2;
					tdvtx[0].mu_lng = 0.0175;
					// LH MLG (open)
					tdvtx[1].pos = _V( -3.454402, -6.681706, -5.542565 ) + orbiter_ofs;
					tdvtx[1].stiffness = stiffness_MLG;
					tdvtx[1].damping = damping_MLG;
					tdvtx[1].mu = 2;
					tdvtx[1].mu_lng = 0.0175;
					// RH MLG (open)
					tdvtx[2].pos = _V( 3.454402, -6.681706, -5.542565 ) + orbiter_ofs;
					tdvtx[2].stiffness = stiffness_MLG;
					tdvtx[2].damping = damping_MLG;
					tdvtx[2].mu = 2;
					tdvtx[2].mu_lng = 0.0175;
				}
				else
				{// belly landing
					// NLG area (closed)
					tdvtx[0].pos = _V( 0.0, -3.388465, 14.523001 ) + orbiter_ofs;
					tdvtx[0].stiffness = stiffness_other;
					tdvtx[0].damping = damping_other;
					tdvtx[0].mu = 1;
					tdvtx[0].mu_lng = 1;
					// LH MLG area (closed)
					tdvtx[1].pos = _V( -3.39985, -3.728588, -6.137314 ) + orbiter_ofs;
					tdvtx[1].stiffness = stiffness_other;
					tdvtx[1].damping = damping_other;
					tdvtx[1].mu = 1;
					tdvtx[1].mu_lng = 1;
					// RH MLG area (closed)
					tdvtx[2].pos = _V( 3.39985, -3.728588, -6.137314 ) + orbiter_ofs;
					tdvtx[2].stiffness = stiffness_other;
					tdvtx[2].damping = damping_other;
					tdvtx[2].mu = 1;
					tdvtx[2].mu_lng = 1;
				}

				SetTouchdownPoints( tdvtx, ntdvtx );
			}
			break;
	}

	return;
}

void Atlantis::ClearMeshes()
{
	if (pFdfBooks) { delete pFdfBooks; pFdfBooks = NULL; }
	VESSEL::ClearMeshes( true );
	mesh_orbiter = MESH_UNDEFINED;
	mesh_vcexternal = MESH_UNDEFINED;
	mesh_vc = MESH_UNDEFINED;
}

void Atlantis::SetRotationJets( int axis, bool nose, bool aft )
{
	if ((axis < 0) || (axis > 2)) return;
	rcsNoseOn[axis] = nose;
	rcsAftOn[axis] = aft;
}

void Atlantis::SetEntryJets( bool on )
{
	if (on == rcsEntry) return;
	rcsEntry = on;
	oapiWriteLogV( "(SSV_OV) [INFO] RCS: %s", on ? "the entry DAP commands the jets: only the Y and Z jets of the aft pods" : "the jets are selected by the orbit DAP" );
}

void Atlantis::SetJetFailed( int jet, bool failed )
{
	if ((jet < 0) || (jet >= rcsjets::COUNT)) return;
	if (failed) rcsFailed |= rcsjets::Bit( jet );
	else rcsFailed &= ~rcsjets::Bit( jet );
	oapiWriteLogV( "(SSV_OV) [INFO] RCS jet %s %s", rcsjets::Jets()[jet].name, failed ? "failed" : "repaired" );
}

/** Applies the tolerances of the parts of every jet (thrust, Isp, valve delays) when the options or the seed change. */
void Atlantis::ApplyRCSTolerances( void )
{
	const disp::Mode dm = GetRCSDispersion();
	const uint64_t seed = GetToleranceSeed();
	if (rcsTolApplied && (rcsTolOn == dm.tolerances) && (rcsTolScale == dm.scale) && (rcsTolSeed == seed)) return;
	rcsTolApplied = true;
	rcsTolOn = dm.tolerances;
	rcsTolScale = dm.scale;
	rcsTolSeed = seed;
	for (int j = 0; j < rcsjets::COUNT; j++)
	{
		const uint32_t base = disp::id::RCS_JET + (16u * static_cast<uint32_t>(j));
		rcsTolThrust[j] = dm.tolerances ? disp::Rel( 1.0, rcsjets::SIGMA_THRUST, disp::Fixed( seed, base + rcsjets::TOL_THRUST ), dm.scale ) : 1.0;
		rcsTolIsp[j] = dm.tolerances ? disp::Rel( 1.0, rcsjets::SIGMA_ISP, disp::Fixed( seed, base + rcsjets::TOL_ISP ), dm.scale ) : 1.0;
		rcsTolDelay[j] = dm.tolerances ? disp::Rel( 1.0, rcsjets::SIGMA_DELAY, disp::Fixed( seed, base + rcsjets::TOL_DELAY ), dm.scale ) : 1.0;
	}
	// the installation (direction) is applied to the existing thrusters
	if (bRCSDefined)
	{
		for (int j = 0; j < rcsjets::COUNT; j++)
		{
			SetThrusterDir( th_rcs[j], rcsjets::InstalledDirection( j, seed, dm ) );
		}
	}
}

uint64_t Atlantis::RCSRotationSet( int axis, int sign, int k, bool vernier )
{
	uint64_t excluded = rcsFailed | rcsUnfed | rcsDry;
	if (rcsEntry)
	{
		// the entry DAP: the primary Y and Z jets of the aft pods only (the choice of the orbit DAP of the nose or tail jets does not apply)
		excluded |= rcsjets::EntryExcludedMask();
		vernier = false;
	}
	else
	{
		if (!rcsNoseOn[axis]) excluded |= rcsjets::RegionMask( true );
		if (!rcsAftOn[axis]) excluded |= rcsjets::RegionMask( false );
	}
	// The dynamic separation allocation belongs to the coordinated -Z manoeuvre.
	// Ordinary rate nulling uses the existing rotation groups and pulse calibration.
	const bool transition = (GetGPCMajorMode() == 103) && (TransThrusterCommands[2].GetVoltage() < -0.5);
	const std::tuple<int, int, int, int, uint64_t> key( transition ? axis + 20 : axis, sign, k, vernier ? 1 : 0, excluded );
	const auto it = rcsSelections.find( key );
	if (it != rcsSelections.end()) return it->second;
	VECTOR3 pmi;
	GetPMI( pmi );
	const uint64_t set = transition ? rcsjets::SelectRotation( axis, sign, k, vernier, excluded, currentCoG, pmi ) :
		rcsjets::SelectRotation( axis, sign, k, vernier, excluded, _V( 0.0, 0.0, 0.0 ) );
	rcsSelections[key] = set;
	// no set of the jets that are left turns the vehicle this way: the command is ignored (as in the real software, which warns); once for each set of jets that are left
	if (set == 0) oapiWriteLogV( "(SSV_OV) [WARNING] RCS: the %s %s%s command is ignored, the jets that are left cannot do it", (axis == 0) ? "pitch" : ((axis == 1) ? "yaw" : "roll"), (sign > 0) ? "+" : "-", vernier ? " vernier" : "" );
	return set;
}

double Atlantis::GetETSepThrustStart( void ) const
{
	return etSepThrustStart;
}

bool Atlantis::HasETSepReleased( void ) const
{
	return etSepReleased;
}

bool Atlantis::HasETSepAutoJets( void ) const
{
	return rcsjets::HasETSepAutoJets( rcsFailed | rcsUnfed | rcsDry );
}

double Atlantis::GetTransitionRCSTorque( int axis, int sign, double level )
{
	bool vernier;
	const int k = rcsjets::RotationJetCount( axis, level, vernier );
	VECTOR3 force, moment;
	rcsjets::SetWrench( RCSRotationSet( axis, sign, k, vernier ), currentCoG, force, moment );
	const VECTOR3 direction = rcsjets::RotationAxis( axis, sign );
	if ((GetGPCMajorMode() == 103) && (TransThrusterCommands[2].GetVoltage() < -0.5))
	{
		VECTOR3 pmi;
		GetPMI( pmi );
		const VECTOR3 inertia = pmi * GetMass();
		const double requested = (std::max)( 1.0, rcsjets::Dot3( moment, direction ) ) / inertia.data[axis];
		const uint64_t set = rcsjets::SelectETSep( rcsFailed | rcsUnfed | rcsDry, currentCoG, inertia, direction * requested );
		rcsjets::SetWrench( set, currentCoG, force, moment );
	}
	return (std::max)( 0.0, rcsjets::Dot3( moment, direction ) );
}

VECTOR3 Atlantis::ChooseOrbitVernierCommands( const VECTOR3& error, const VECTOR3& limits, double simdt )
{
	uint64_t sets[3][2];
	for (int a = 0; a < 3; ++a)
	{
		sets[a][0] = RCSRotationSet(a, -1, 2, true);
		sets[a][1] = RCSRotationSet(a, 1, 2, true);
	}
	VECTOR3 pmi;
	GetPMI(pmi);
	double delay[rcsjets::COUNT], thrust[rcsjets::COUNT];
	for (int j = 0; j < rcsjets::COUNT; ++j)
	{
		delay[j] = rcsTolDelay[j] * rcsFireDelay[j];
		thrust[j] = rcsTolThrust[j] * rcsFireThrust[j];
	}
	return rcsjets::ChooseVernierCommands(sets, rcsValve, rcsFailed | rcsUnfed | rcsDry, currentCoG,
		pmi * GetMass(), simdt, RCSThrustReduction(), error, limits, delay, thrust);
}

VECTOR3 Atlantis::GetETSepPendingRates( double simdt )
{
	VECTOR3 pmi;
	GetPMI( pmi );
	double delay[rcsjets::COUNT], thrust[rcsjets::COUNT];
	for (int j = 0; j < rcsjets::COUNT; j++)
	{
		delay[j] = rcsTolDelay[j] * rcsFireDelay[j];
		thrust[j] = rcsTolThrust[j] * rcsFireThrust[j];
	}
	return rcsjets::PredictETSepRateChange( rcsValve, rcsFailed | rcsUnfed | rcsDry, currentCoG, pmi * GetMass(), simdt, RCSThrustReduction(), delay, thrust );
}

uint64_t Atlantis::RCSTranslationSet( int axis, int sign )
{
	const std::tuple<int, int, int, int, uint64_t> key( axis + 10, sign, 0, 0, rcsFailed | rcsUnfed | rcsDry );
	const auto it = rcsSelections.find( key );
	if (it != rcsSelections.end()) return it->second;
	const uint64_t set = rcsjets::SelectTranslation( axis, sign, rcsFailed | rcsUnfed | rcsDry, _V( 0.0, 0.0, 0.0 ) );
	rcsSelections[key] = set;
	if (set == 0) oapiWriteLogV( "(SSV_OV) [WARNING] RCS: the %s %s translation command is ignored, the jets that are left cannot do it", (axis == 0) ? "X" : ((axis == 1) ? "Y" : "Z"), (sign > 0) ? "+" : "-" );
	return set;
}

/**
 * Commands of the DAP to the jets. Rotation: sign and level (1/3, 2/3 and 1 of the primary jets for 1, 2 and 3 couples; 0.1 for the vernier
 * jets, all divided by the reduction of the thrust with time acceleration); translation: sign. The jets are selected from their geometry
 * (the ones that work), and every jet has its valve: delays, minimum on-time, tolerances and noise of each firing.
 */
void Atlantis::LogRCSCommand( const char* source, int axis, double level )
{
	if (flightlog::Writer* rcs = RcsLog())
	{
		VECTOR3 pmi;
		GetPMI( pmi );
		const VECTOR3& cog = GetOrbiterCoGOffset();
		rcs->Line( "RCS_CMD simt=%.6f met=%.6f mm=%u source=%s axis=%d level=%.6f mass_kg=%.6f pmi=%.6f,%.6f,%.6f cog_m=%.6f,%.6f,%.6f",
			oapiGetSimTime(), GetMET(), GetGPCMajorMode(), source, axis, level, GetMass(), pmi.x, pmi.y, pmi.z, cog.x, cog.y, cog.z );
	}
}

void Atlantis::LogTransitionCommand( int axis, double level, double rate, double predicted, double limit, double pendingTime, double pendingAccel )
{
	if (flightlog::Writer* rcs = RcsLog())
	{
		rcs->Line( "TRANS_CMD simt=%.6f met=%.6f mm=%u source=TRANS_NULL axis=%d level=%.6f rate_dps=%.9f predicted_dps=%.9f limit_dps=%.9f pending_s=%.9f pending_accel_dps2=%.9f mass_kg=%.6f",
			oapiGetSimTime(), GetMET(), GetGPCMajorMode(), axis, level, rate, predicted, limit, pendingTime, pendingAccel, GetMass() );
	}
}

void Atlantis::UpdateRCSJets( double simt, double simdt )
{
	using namespace rcsjets;
	// On entry the aerojet DAP does not divide its jet torque demands by the time acceleration; dividing physical thrust by `acc` there
	// starved RCS damping by a factor of 100 in model time at x100 and caused loss of control. Orbit DAP keeps its accepted warp scaling.
	const double red = rcsEntry ? 1.0 : RCSThrustReduction();// >= 1
	// Watchdog on the shared THRUSTER_CMD bus: a halted or otherwise non-commanding computer leaves stale voltages on the bus.
	// Without a computer holding flight authority, rotation/translation/SERC commands are zero (valves close via their normal off-delay).
	const bool rcsCommanderActive = ((pSimpleGPC != NULL) && pSimpleGPC->CanCommandFlight()) || ((pSimpleGPC5 != NULL) && pSimpleGPC5->CanCommandFlight());
	uint64_t on = 0;

	// diagnostics of the RCS with time acceleration: the hand controller is deflected and no jet is commanded
	{
		const double acc = oapiGetTimeAcceleration();
		const double defl = fabs( LeftRHC[0] ) + fabs( LeftRHC[1] ) + fabs( LeftRHC[2] ) + fabs( RightRHC[0] ) + fabs( RightRHC[1] ) + fabs( RightRHC[2] ) + fabs( AftRHC[0] ) + fabs( AftRHC[1] ) + fabs( AftRHC[2] );
		const double cmd = fabs( RotThrusterCommands[PITCH].GetVoltage() ) + fabs( RotThrusterCommands[YAW].GetVoltage() ) + fabs( RotThrusterCommands[ROLL].GetVoltage() );
		if ((acc > 1.0) && (defl > 0.3) && (cmd < 0.0001) && ((simt - rcsDiagLogTime) > 10.0))
		{
			rcsDiagLogTime = simt;
			oapiWriteLogV( "(SSV_OV) [INFO] RCS: time acceleration x%.1f, hand controller deflected (L %.2f %.2f %.2f, R %.2f %.2f %.2f, A %.2f %.2f %.2f) and no rotation jet commanded (ControlRMS %d)", acc,
				LeftRHC[0], LeftRHC[1], LeftRHC[2], RightRHC[0], RightRHC[1], RightRHC[2], AftRHC[0], AftRHC[1], AftRHC[2], ControlRMS ? 1 : 0 );
		}
	}

	ApplyRCSTolerances();

	// the jets whose tank is empty do not work: they are deselected (as the failed ones), so that the DAP selects the jets that still have propellant
	if (bRCSDefined)
	{
		uint64_t dry = 0;
		for (int j = 0; j < COUNT; j++)
		{
			PROPELLANT_HANDLE ph = GetThrusterResource( th_rcs[j] );
			if ((ph == NULL) || (GetPropellantMass( ph ) < ((rcsDry & Bit( j )) ? JET_REFILLED_KG : JET_DRY_KG))) dry |= Bit( j );
		}
		if (dry != rcsDry)
		{
			oapiWriteLogV( "(SSV_OV) [WARNING] RCS: the jets without propellant are deselected (%d of %d)", Count( dry ), COUNT );
			rcsDry = dry;
		}
	}

	// Guard against non-finite bus voltages: a NaN voltage never fires rotation/translation/SERC jets or enters ET-sep selection
	auto finV = []( float v ) { return std::isfinite( v ) ? static_cast<double>( v ) : 0.0; };

	// rotation
	const int rotAxis[3] = {PITCH, YAW, ROLL};
	for (int i = 0; i < 3; i++)
	{
		const double cmd = rcsCommanderActive ? finV( RotThrusterCommands[rotAxis[i]].GetVoltage() ) : 0.0;
		if (fabs( cmd ) > 0.0001)
		{
			const int sign = (cmd > 0.0) ? 1 : -1;
			rcsCmdTime[i] += simdt;
			const double mag = fabs( cmd ) * red;// level of the DAP without the reduction with time acceleration
			bool vernier;
			const int k = RotationJetCount( i, mag, vernier );
			const uint64_t set = RCSRotationSet( i, sign, k, vernier );
			on |= set;
			if (lastRotCommand[rotAxis[i]] != sign)
			{
				lastRotCommand[rotAxis[i]] = sign;
				if (set != 0) SoundPlay( pXRSound, vernier ? VRCS_SOUND : PRCS_SOUND );
			}
		}
		else lastRotCommand[rotAxis[i]] = 0;
	}

	// SERC: the jets of the roll of the SERC logic
	{
		static const char* const rollLeft[] = {"L1U", "L2U", "L4U", "R2D", "R3D", "R4D", "F2R", "F4R", "R1R", "R2R", "R3R", "R4R"};
		static const char* const rollRight[] = {"R1U", "R2U", "R4U", "L2D", "L3D", "L4D", "F1L", "F3L", "L1L", "L2L", "L3L", "L4L"};
		const double serc = rcsCommanderActive ? finV( RotThrusterCommands[3].GetVoltage() ) : 0.0;
		if (fabs( serc ) > 0.0001)
		{
			const char* const* names = (serc > 0.0) ? rollLeft : rollRight;
			for (int n = 0; n < 12; n++) on |= Bit( Find( names[n] ) );
		}
	}

	// translation: 0 = forward (+), 1 = right (+), 2 = down (+)
	for (int i = 0; i < 3; i++)
	{
		const double cmd = rcsCommanderActive ? finV( TransThrusterCommands[i].GetVoltage() ) : 0.0;
		if (fabs( cmd ) > 0.0001)
		{
			const int sign = (cmd > 0.0) ? 1 : -1;
			rcsCmdTime[3 + i] += simdt;
			const uint64_t set = RCSTranslationSet( i, (i == 2) ? -sign : sign );
			on |= set;
			if (lastTransCommand[i] != sign)
			{
				lastTransCommand[i] = sign;
				if (set != 0) SoundPlay( pXRSound, PRCS_SOUND );
			}
		}
		else lastTransCommand[i] = 0;
	}

	// The ascent ET separation table gives -Z priority. Allocate rotation and translation together.
	const bool etSep = rcsCommanderActive && (GetGPCMajorMode() == 103) && (finV( TransThrusterCommands[2].GetVoltage() ) < -0.5);
	if (etSep)
	{
		VECTOR3 pmi, desired = _V( 0.0, 0.0, 0.0 );
		GetPMI( pmi );
		const VECTOR3 inertia = pmi * GetMass();
		for (int i = 0; i < 3; i++)
		{
			const double cmd = finV( RotThrusterCommands[rotAxis[i]].GetVoltage() );
			if (fabs( cmd ) <= 0.0001) continue;
			const int sign = cmd > 0.0 ? 1 : -1;
			desired = desired + RotationAxis( i, sign ) * (GetTransitionRCSTorque( i, sign, fabs( cmd ) * red ) / inertia.data[i]);
		}
		on = SelectETSep( rcsFailed | rcsUnfed | rcsDry, currentCoG, inertia, desired );
	}
	else etSepThrustStart = -1.0;

	// the selected set is an event, not a frame dump: it ties the shared command lines to concrete jets
	if (on != rcsLoggedSelection)
	{
		rcsLoggedSelection = on;
		if (flightlog::Writer* rcs = RcsLog())
		{
			std::string names;
			const rcsjets::Def* defs = rcsjets::Jets();
			for (int j = 0; j < COUNT; j++) if (on & Bit( j ))
			{
				if (!names.empty()) names += ',';
				names += defs[j].name;
			}
			rcs->Line( "RCS_SELECT simt=%.6f met=%.6f mm=%u rot=%.6f,%.6f,%.6f trans=%.6f,%.6f,%.6f serc=%.6f jets=%s",
				simt, GetMET(), GetGPCMajorMode(), RotThrusterCommands[0].GetVoltage(), RotThrusterCommands[1].GetVoltage(), RotThrusterCommands[2].GetVoltage(),
				TransThrusterCommands[0].GetVoltage(), TransThrusterCommands[1].GetVoltage(), TransThrusterCommands[2].GetVoltage(), RotThrusterCommands[3].GetVoltage(), names.c_str() );
			if (etSep)
			{
				VECTOR3 force, moment, pmi;
				GetPMI( pmi );
				SetWrench( on, currentCoG, force, moment );
				rcs->Line( "ETSEP_WRENCH simt=%.6f met=%.6f force_n=%.3f,%.3f,%.3f moment_nm=%.3f,%.3f,%.3f cg_m=%.6f,%.6f,%.6f pmi=%.6f,%.6f,%.6f",
					simt, GetMET(), force.x, force.y, force.z, moment.x, moment.y, moment.z, currentCoG.x, currentCoG.y, currentCoG.z, pmi.x, pmi.y, pmi.z );
			}
		}
	}

	// the valves of the jets
	const rcsjets::Def* jets = Jets();
	const disp::Mode dm = GetRCSDispersion();
	for (int j = 0; j < COUNT; j++)
	{
		const bool command = ((on & Bit( j )) != 0) && (((rcsFailed | rcsUnfed | rcsDry) & Bit( j )) == 0);
		if (command && !rcsValve[j].requested)
		{
			// a new firing: the noise of this firing
			if (jets[j].vernier) rcsUse.pulsesVernier++;
			else rcsUse.pulsesPrimary++;
			rcsFireThrust[j] = dm.noise ? disp::Rel( 1.0, NOISE_THRUST, rcsNoise.Normal(), dm.scale ) : 1.0;
			rcsFireIsp[j] = dm.noise ? disp::Rel( 1.0, NOISE_ISP, rcsNoise.Normal(), dm.scale ) : 1.0;
			rcsFireDelay[j] = dm.noise ? disp::Rel( 1.0, NOISE_DELAY, rcsNoise.Normal(), dm.scale ) : 1.0;
			const double isp0 = (jets[j].vernier ? VERNIER_ISP : PRIMARY_ISP) * 9.80665 * rcsTolIsp[j] * rcsFireIsp[j];
			SetThrusterIsp( th_rcs[j], isp0, isp0 * 0.75 );
		}
		const double delayFactor = rcsTolDelay[j] * rcsFireDelay[j];
		const double onDelay = (jets[j].vernier ? VERNIER_DELAY_ON : PRIMARY_DELAY_ON) * delayFactor;
		const double offDelay = (jets[j].vernier ? VERNIER_DELAY_OFF : PRIMARY_DELAY_OFF) * delayFactor;
		const bool wasOpen = rcsValve[j].open;
		double share = 0.0;
		if (simdt > 0.05)
		{
			// Substep the valve dynamics over long steps so on/off delays and min-on are not skipped; share is the mean open fraction of the step.
			int nv = static_cast<int>( ceil( simdt / 0.05 ) );
			if (nv > 400) nv = 400;
			const double hv = simdt / nv;
			for (int k = 0; k < nv; k++) share += StepValve( rcsValve[j], command, hv, onDelay, offDelay ) / nv;
		}
		else share = StepValve( rcsValve[j], command, simdt, onDelay, offDelay );
		if (etSep && command && (share > 0.0))
		{
			const double onset = simt + simdt * (1.0 - share);
			if ((etSepThrustStart < 0.0) || (onset < etSepThrustStart)) etSepThrustStart = onset;
		}
		if (jets[j].vernier) rcsUse.onTimeVernier += share * simdt;
		else rcsUse.onTimePrimary += share * simdt;
		const double level = share * rcsTolThrust[j] * rcsFireThrust[j] / (RCS_THRUST_ROOM * red);
		SetThrusterLevel( th_rcs[j], (level > 1.0) ? 1.0 : level );
		if (wasOpen != rcsValve[j].open)
		{
			if (flightlog::Writer* rcs = RcsLog())
			{
				rcs->Line( "RCS_VALVE simt=%.6f met=%.6f mm=%u jet=%s event=%s requested=%d commanded=%d open=%d share=%.9f effective_thrust_n=%.6f mass_kg=%.6f frcs_kg=%.6f lrcs_kg=%.6f rrcs_kg=%.6f",
					simt, GetMET(), GetGPCMajorMode(), jets[j].name, rcsValve[j].open ? "OPEN" : "CLOSE", rcsValve[j].requested ? 1 : 0, rcsValve[j].commanded ? 1 : 0, rcsValve[j].open ? 1 : 0,
					share, GetThrusterLevel( th_rcs[j] ) * GetThrusterMax( th_rcs[j] ), GetMass(), GetPropellantMass( ph_frcs ), GetPropellantMass( ph_lrcs ), GetPropellantMass( ph_rrcs ) );
			}
		}
	}

	// what the jets take from an OMS pod (interconnect): the software gauges it, with a class 3 alarm above 1000 lb of a pod
	for (int pod = 0; pod < 2; pod++)
	{
		double flow = 0.0;
		const int src = (pod == 0) ? rcsvalves::SRC_OMS_LEFT : rcsvalves::SRC_OMS_RIGHT;
		for (int j = 0; j < COUNT; j++)
		{
			// propellant flow of the jet [kg/s]: thrust over the exhaust velocity
			if (rcsFeed[j] == src) flow += (GetThrusterLevel( th_rcs[j] ) * GetThrusterMax( th_rcs[j] )) / GetThrusterIsp( th_rcs[j] );
		}
		if (flow <= 0.0) continue;
		omsRcsUsed[pod] += flow * simdt;
		if (!omsRcsAlarm[pod] && ((omsRcsUsed[pod] * KG2LBM) >= OMSRCS_ALARM_LB))
		{
			omsRcsAlarm[pod] = true;
			oapiWriteLogV( "(SSV_OV) [WARNING] Class 3 alarm: more than %.0f lb used from the %s OMS pod through the interconnect", OMSRCS_ALARM_LB, pod ? "right" : "left" );
			// in the cabin: SM ALERT, the tone and the message on the CRT (until ACK)
			pSimpleGPC->PostFault( OMSRCS_ALARM_MSG, 3 );
			if (pSimpleGPC5 && pSimpleGPC5->Alive()) pSimpleGPC5->PostFault( OMSRCS_ALARM_MSG, 3 );
		}
	}
}

double Atlantis::GetPropellantLevel(PROPELLANT_HANDLE ph) const
{
	return 100.0*(GetPropellantMass(ph) / GetPropellantMaxMass(ph));
}

bool Atlantis::HCStick( int input, double& value ) const
{
	// the dead zone of each connection (DEADZONE in the file of the controller) already gives 0 at the center
	if (!pHC || !pHC->HasInput( input )) return false;
	value = pHC->GetAxis( input );
	return (value != 0.0);
}

double Atlantis::HCAxis( int input, double fallback ) const
{
	// the keys keep working with a game controller: a stick that is out of its center is the command, a stick at its center leaves the keys
	double v;
	return HCStick( input, v ) ? v : fallback;
}

void Atlantis::ApplyHCTranslation( short& x, short& y, short& z ) const
{
	// the THC of the orbiter is out of detent or not (the axis values are not used); a THC in detent leaves the keys
	double v;
	if (HCStick( HandControllers::THC_X, v ) && (fabs( v ) > HC_THC_DIGITAL)) x = (v > 0) ? 1 : -1;
	if (HCStick( HandControllers::THC_Y, v ) && (fabs( v ) > HC_THC_DIGITAL)) y = (v > 0) ? 1 : -1;
	if (HCStick( HandControllers::THC_Z, v ) && (fabs( v ) > HC_THC_DIGITAL)) z = (v > 0) ? 1 : -1;
	return;
}

void Atlantis::UpdateHCButtons( void )
{
	// the buttons act like the RMS keys (Ctrl+Enter, Ctrl+Backspace, Ctrl+Y, Ctrl+O, Ctrl+A); a state change is needed to act, so the keys still work
	const bool capture = pHC->GetButton( HandControllers::RMS_CAPTURE );
	const bool release = pHC->GetButton( HandControllers::RMS_RELEASE );
	const bool ratehold = pHC->GetButton( HandControllers::RMS_RATE_HOLD );
	const bool ratetoggle = pHC->GetButton( HandControllers::RMS_RATE_TOGGLE );
	const bool controltoggle = pHC->GetButton( HandControllers::RMS_CONTROL_TOGGLE );

	if (capture != hcButtonPrev[0])
	{
		if (capture)
		{
			RMSGrapple.SetLine();
			RMSRelease.ResetLine();
		}
		else RMSGrapple.ResetLine();
		hcButtonPrev[0] = capture;
	}
	if (release != hcButtonPrev[1])
	{
		if (release)
		{
			RMSGrapple.ResetLine();
			RMSRelease.SetLine();
		}
		else RMSRelease.ResetLine();
		hcButtonPrev[1] = release;
	}
	if (ratehold != hcButtonPrev[2])
	{
		if (ratehold) RMSRateHold.SetLine();
		else RMSRateHold.ResetLine();
		hcButtonPrev[2] = ratehold;
	}
	if (ratetoggle != hcButtonPrev[3])
	{
		if (ratetoggle)
		{
			if (RMSCoarseRateIn) RMSCoarseRateOut.ResetLine();
			else RMSCoarseRateOut.SetLine();
		}
		hcButtonPrev[3] = ratetoggle;
	}
	if (controltoggle != hcButtonPrev[4])
	{
		if (controltoggle && pRMS)
		{
			RMSControlOverride = !RMSControlOverride;
			UpdateRMSControl();
			DisplayCameraLabel( ControlRMS ? TEXT_RMSCONTROL : TEXT_RCSCONTROL );
		}
		hcButtonPrev[4] = controltoggle;
	}
	return;
}

bool Atlantis::PerformPanelAction( const std::string& panel, const std::string& component, int action, bool press, int rotaryPosition )
{
	vc::PanelGroup<Atlantis>* groups[9] = {pgForward, pgLeft, pgCenter, pgRight, pgOverhead, pgOverheadAft, pgAftPort, pgAft, pgAftStbd};
	vc::BasicPanel<Atlantis>* pnl = NULL;
	for (int i = 0; (i < 9) && (pnl == NULL); i++) pnl = groups[i]->GetPanel( panel );
	if (pnl == NULL) return false;
	vc::BasicVCComponent<Atlantis>* comp = pnl->FindComponentByName( component );
	if (comp == NULL) return false;
	if (rotaryPosition >= 0)
	{
		vc::BasicRotarySwitch* rotary = dynamic_cast<vc::BasicRotarySwitch*>( comp );
		if (rotary == NULL || rotaryPosition >= rotary->GetNumPositions()) return false;
		for (unsigned short i = 0; i < rotary->GetNumPositions() && rotary->GetPosition() != rotaryPosition; i++)
		{
			if (rotary->GetPosition() < rotaryPosition) rotary->OnRotateRight();
			else rotary->OnRotateLeft();
		}
		return rotary->GetPosition() == rotaryPosition;
	}

	UINT aid;
	float xmin, ymin, xmax, ymax;
	if (!comp->GetMouseRegion( aid, xmin, ymin, xmax, ymax )) return false;

	// the point of the mouse region to click: the upper (or left) part, the lower (or right) part or the center
	vc::BasicSwitch* sw = dynamic_cast<vc::BasicSwitch*>(comp);
	const bool horizontal = (sw != NULL) && sw->IsHorizontal();
	auto point = [&]( double fraction ) -> VECTOR3
	{
		if (horizontal) return _V( xmin + ((xmax - xmin) * fraction), (ymin + ymax) * 0.5, 0.0 );
		return _V( (xmin + xmax) * 0.5, ymin + ((ymax - ymin) * fraction), 0.0 );
	};

	if ((sw != NULL) && ((action == HandControllers::PA_UP) || (action == HandControllers::PA_DOWN) || (action == HandControllers::PA_MID) || (action == HandControllers::PA_TOGGLE)))
	{
		if (!press) return true;
		const int n = sw->GetNumPositions();
		int target;
		if (action == HandControllers::PA_UP) target = n - 1;
		else if (action == HandControllers::PA_DOWN) target = 0;
		else if (action == HandControllers::PA_MID) target = (n - 1) / 2;
		else target = (sw->GetPosition() == (n - 1)) ? 0 : (n - 1);

		// one click moves the switch one position
		for (int i = 0; (i < n) && (sw->GetPosition() != target); i++)
		{
			const bool up = (sw->GetPosition() < target);
			if (dynamic_cast<vc::LockableLever*>( sw ) != NULL)
			{
				// Pull the lock, drag the lever one detent, then release it, just as in the VC.
				VECTOR3 center = point( 0.5 );
				VECTOR3 end = point( up ? 0.1 : 0.9 );
				clbkVCMouseEvent( aid, PANEL_MOUSE_LBDOWN, center );
				clbkVCMouseEvent( aid, PANEL_MOUSE_LBPRESSED, end );
				clbkVCMouseEvent( aid, PANEL_MOUSE_LBUP, end );
			}
			else
			{
				VECTOR3 p = point( up ? 0.2 : 0.8 );
				clbkVCMouseEvent( aid, PANEL_MOUSE_LBDOWN, p );
				if (sw->IsFullySpringLoaded()) clbkVCMouseEvent( aid, PANEL_MOUSE_LBUP, p );
			}
		}
		return sw->GetPosition() == target;
	}

	// spring loaded switches and pushbuttons: pressed and released with the button
	VECTOR3 p = point( (action == HandControllers::PA_HOLD_UP) ? 0.2 : ((action == HandControllers::PA_HOLD_DOWN) ? 0.8 : 0.5) );
	return clbkVCMouseEvent( aid, press ? PANEL_MOUSE_LBDOWN : PANEL_MOUSE_LBUP, p );
}

void Atlantis::UpdateHCView( void )
{
	if (!hcView || (pHC == NULL))
	{
		if (hcNote)
		{
			oapiDelAnnotation( hcNote );
			hcNote = NULL;
		}
		return;
	}
	const double t = oapiGetSysTime();
	if (hcNote == NULL)
	{
		hcNote = oapiCreateAnnotation( false, 0.7, _V( 0.2, 1.0, 0.2 ) );
		oapiAnnotationSetPos( hcNote, 0.02, 0.1, 0.62, 0.9 );
		hcNoteT = 0.0;
	}
	if ((t - hcNoteT) > 0.15)
	{
		hcNoteT = t;
		std::string text = pHC->GetStatusText();
		oapiAnnotationSetText( hcNote, const_cast<char*>(text.c_str()) );
	}
	return;
}

void Atlantis::UpdateControllers( double dt )
{
	// game controllers (RHC and THC axes, RMS buttons)
	if (oapiGetFocusInterface() == this)
	{
		if (pHC == NULL)
		{
			pHC = new HandControllers();
			pHC->Init();
		}
		pHC->Poll();
		const bool fdfBtnNow = (pFdfBooks != NULL) && pHC->GetButton( HandControllers::FDF_ADJUST );
		if (pFdfBooks && fdfBtnNow && !fdfAdjustBtnPrev) pFdfBooks->ToggleAdjust();
		fdfAdjustBtnPrev = fdfBtnNow;
		const bool fdfAdjusting = (pFdfBooks != NULL) && pFdfBooks->IsAdjusting();

		if (!fdfAdjusting)
		{
			UpdateHCButtons();
			// buttons connected to panel components
			HandControllers::PanelEvent pe;
			while (pHC->PopPanelEvent( pe )) PerformPanelAction( pe.panel, pe.component, pe.action, pe.pressed );
		}
		else
		{
			// FDF adjustment mode: discard queued panel commands (never execute now or later) and route user-assigned THC adjustment commands to the book
			HandControllers::PanelEvent pe;
			while (pHC->PopPanelEvent( pe )) {}
			bool held[8] = {};
			held[static_cast<int>(fdfbook::AdjustMove::ADJ_LEFT)] = pHC->GetButton( HandControllers::FDF_LEFT );
			held[static_cast<int>(fdfbook::AdjustMove::ADJ_RIGHT)] = pHC->GetButton( HandControllers::FDF_RIGHT );
			held[static_cast<int>(fdfbook::AdjustMove::ADJ_UP)] = pHC->GetButton( HandControllers::FDF_UP );
			held[static_cast<int>(fdfbook::AdjustMove::ADJ_DOWN)] = pHC->GetButton( HandControllers::FDF_DOWN );
			held[static_cast<int>(fdfbook::AdjustMove::ADJ_NEAR)] = pHC->GetButton( HandControllers::FDF_NEAR );
			held[static_cast<int>(fdfbook::AdjustMove::ADJ_FAR)] = pHC->GetButton( HandControllers::FDF_FAR );
			held[static_cast<int>(fdfbook::AdjustMove::ADJ_TILT_UP)] = pHC->GetButton( HandControllers::FDF_TILT_UP );
			held[static_cast<int>(fdfbook::AdjustMove::ADJ_TILT_DOWN)] = pHC->GetButton( HandControllers::FDF_TILT_DOWN );
			unsigned int mask = 0;
			for (int i = 0; i < 8; i++) if (held[i]) mask |= (1u << i);
			pFdfBooks->ControllerAdjust( mask, dt );
		}
	}
	UpdateHCView();

    // Orbiter exposes a single legacy joystick, without its physical axis
    // identity. Once explicit flight bindings exist, use those as the sole
    // analog source and retain keyboard fallback on every channel.
    bool explicitFlightAxes = false;
    if (pHC)
        for (int input = HandControllers::RHC_PITCH; input <= HandControllers::THC_Z; ++input)
            explicitFlightAxes |= pHC->HasInput(input);
    const DWORD legacyDevice = explicitFlightAxes ? MANCTRL_KEYBOARD : MANCTRL_ANYDEVICE;

	// While adjusting the kneeboard position, RHC, THC, trims, pedals and RMS controller inputs are neutralized for the vessel (nothing is sent to FCS/RCS/RMS).
	if (pFdfBooks && pFdfBooks->IsAdjusting())
	{
		for (int i = 0; i < 3; i++)
		{
			LeftRHC[i] = 0.0; RightRHC[i] = 0.0; AftRHC[i] = 0.0;
			LeftTHC[i] = 0; AftTHC[i] = 0;
		}
		for (int i = 0; i < 2; i++) { LeftRHCTrim[i] = 0; RightRHCTrim[i] = 0; }
		THC_AltInput = _V( 0.0, 0.0, 0.0 );
		RPTA_Input = 0.0;
		RPTAs = 0.0;
		rmsFineKey = false;
		AnimateControllers();
		return;
	}

	// RHC and THC input (RMS included)
	UpdateRMSControl();
	if (ControlRMS)
	{
		// use RHC/THC input to control RMS

		// kill FCS input
		for (int i = 0; i < 3; i++)
		{
			LeftRHC[i] = 0.0;
			RightRHC[i] = 0.0;
			AftRHC[i] = 0.0;

			LeftTHC[i] = 0;
			AftTHC[i] = 0;
		}
		for (int i = 0; i < 2; i++)
		{
			LeftRHCTrim[i] = 0;
			RightRHCTrim[i] = 0;
		}

		// Shift: fine adjustment, the deflection of the keys is a fifth (not of the game controllers)
		constexpr float RMS_FINE_DEFLECTION = 0.2f;
		const float fine = rmsFineKey ? RMS_FINE_DEFLECTION : 1.0f;
		const auto keyLevel = [&]( THGROUP_TYPE plus, THGROUP_TYPE minus ) -> double
		{
			return (fine * (GetManualControlLevel( plus, MANCTRL_ATTMODE, MANCTRL_KEYBOARD ) - GetManualControlLevel( minus, MANCTRL_ATTMODE, MANCTRL_KEYBOARD ))) + (explicitFlightAxes ? 0.0 : (GetManualControlLevel( plus, MANCTRL_ATTMODE, MANCTRL_JOYSTICK ) - GetManualControlLevel( minus, MANCTRL_ATTMODE, MANCTRL_JOYSTICK )));
		};
		const double keyPitch = GetManualControlLevel( THGROUP_ATT_PITCHUP, MANCTRL_ATTMODE, MANCTRL_KEYBOARD ) - GetManualControlLevel( THGROUP_ATT_PITCHDOWN, MANCTRL_ATTMODE, MANCTRL_KEYBOARD );
		const double rhcpitch = HCAxis( HandControllers::RHC_PITCH, keyLevel( THGROUP_ATT_PITCHUP, THGROUP_ATT_PITCHDOWN ) );
		RMS_RHCInput[PITCH].SetLine( 5.0f * static_cast<float>(rhcpitch) );
		RMS_RHCInput[YAW].SetLine( 5.0f * static_cast<float>(HCAxis( HandControllers::RHC_YAW, keyLevel( THGROUP_ATT_YAWRIGHT, THGROUP_ATT_YAWLEFT ) )) );
		RMS_RHCInput[ROLL].SetLine( 5.0f * static_cast<float>(HCAxis( HandControllers::RHC_ROLL, keyLevel( THGROUP_ATT_BANKRIGHT, THGROUP_ATT_BANKLEFT ) )) );
		if (GetAttitudeMode() == RCS_ROT) { // use arrow, Ins/Del keys for translation input
			RMS_THCInput[0].SetLine( 5.0f * fine * static_cast<float>(THC_AltInput.x) );
			RMS_THCInput[1].SetLine( 5.0f * fine * static_cast<float>(THC_AltInput.y) );
			RMS_THCInput[2].SetLine( 5.0f * fine * static_cast<float>(THC_AltInput.z)) ;
		}
		else {
			// the RMS software takes +X forward (to the tail in the orbiter modes), +Y right (to port) and +Z down, like the arrow keys above:
			// the THC pulled back or up gives a negative X or Z (PDRS Overview Workbook, figures 2-22 and 2-23)
			RMS_THCInput[0].SetLine( 5.0f * fine * static_cast<float>(keyLevel( THGROUP_ATT_FORWARD, THGROUP_ATT_BACK )) );
			RMS_THCInput[1].SetLine( 5.0f * fine * static_cast<float>(keyLevel( THGROUP_ATT_RIGHT, THGROUP_ATT_LEFT )) );
			RMS_THCInput[2].SetLine( 5.0f * fine * static_cast<float>(keyLevel( THGROUP_ATT_DOWN, THGROUP_ATT_UP )) );
		}

		// THC axes of the game controllers
		// (a stick in its center leaves the keys; X and Z are inverted: the sign of the RMS software)
		{
			double v;
			if (HCStick( HandControllers::THC_X, v )) RMS_THCInput[0].SetLine( -5.0f * static_cast<float>(v) );
			if (HCStick( HandControllers::THC_Y, v )) RMS_THCInput[1].SetLine( 5.0f * static_cast<float>(v) );
			if (HCStick( HandControllers::THC_Z, v )) RMS_THCInput[2].SetLine( -5.0f * static_cast<float>(v) );
		}

		// the keys drive the single joint (SINGLE, DIRECT), the game controllers do not: a stick that does not center would move the joint
		if (keyPitch > 0.5) {
			RMSDrivePlus.SetLine();
			RMSDriveMinus.ResetLine();
			lastRMSSJCommand = 1;
		}
		else if (keyPitch < -0.5) {
			RMSDrivePlus.ResetLine();
			RMSDriveMinus.SetLine();
			lastRMSSJCommand = -1;
		}
		else {
			if (lastRMSSJCommand != 0) { // only reset lines once, so Panel A8 joint drive switch works
				RMSDrivePlus.ResetLine();
				RMSDriveMinus.ResetLine();
				lastRMSSJCommand = 0;
			}
		}
	}
	else
	{
		// use RHC/THC input to control FCS
		// TODO add option for MANCTRL_ANYMODE to allow simo RHC and THC inputs
		DWORD attrot = MANCTRL_ATTMODE;
		DWORD attlin = MANCTRL_ATTMODE;

		// kill RMS input
		for (int i = 0; i < 3; i++)
		{
			RMS_RHCInput[i].ResetLine();
			RMS_THCInput[i].ResetLine();
		}

        auto updateRhc = [&](double* position, bool* fromAnalog, bool occupied)
        {
            const int inputs[] = {HandControllers::RHC_PITCH, HandControllers::RHC_ROLL, HandControllers::RHC_YAW};
            const THGROUP_TYPE positive[] = {THGROUP_ATT_PITCHUP, THGROUP_ATT_BANKRIGHT, THGROUP_ATT_YAWRIGHT};
            const THGROUP_TYPE negative[] = {THGROUP_ATT_PITCHDOWN, THGROUP_ATT_BANKLEFT, THGROUP_ATT_YAWLEFT};
            for (int axis = 0; axis < 3; ++axis)
            {
                double analog = 0.0, keyboard = 0.0;
                if (occupied)
                {
                    keyboard = GetManualControlLevel(positive[axis], attrot, MANCTRL_KEYBOARD) - GetManualControlLevel(negative[axis], attrot, MANCTRL_KEYBOARD);
                    if (explicitFlightAxes)
                    {
                        if (pHC->HasInput(inputs[axis])) analog = pHC->GetAxis(inputs[axis]);
                    }
                    else analog = GetManualControlLevel(positive[axis], attrot, MANCTRL_JOYSTICK) - GetManualControlLevel(negative[axis], attrot, MANCTRL_JOYSTICK);
                }
                position[axis] = ctrlmath::AdvanceRhcPosition(position[axis], analog, keyboard, options->RHCRate() * dt, fromAnalog[axis]);
            }
        };
		bool inOV = oapiGetFocusInterface() == this;
		// in an external view nobody sits in a seat: the keys and the controllers work like the ones of the commander, whatever station was the last
		const bool externalView = !oapiCameraInternal();

		// left RHC & THC
		if (inOV && ((VCMode == VC_CDR) || externalView))
		{
			// user is "here", use input

			if (GetAttitudeMode() == RCS_ROT)
			{
				// use arrows and Ins and Del keys
				if (THC_AltInput.x == 1.0) LeftTHC[0] = 1;
				else if (THC_AltInput.x == -1.0) LeftTHC[0] = -1;
				else LeftTHC[0] = 0;

				if (THC_AltInput.y == 1.0) LeftTHC[1] = 1;
				else if (THC_AltInput.y == -1.0) LeftTHC[1] = -1;
				else LeftTHC[1] = 0;

				if (THC_AltInput.z == 1.0) LeftTHC[2] = 1;
				else if (THC_AltInput.z == -1.0) LeftTHC[2] = -1;
				else LeftTHC[2] = 0;
			}
			else
			{
				// use numpad keys
				if (GetManualControlLevel( THGROUP_ATT_BACK, attlin, legacyDevice ) != 0.0) LeftTHC[0] = 1;
				else if (GetManualControlLevel( THGROUP_ATT_FORWARD, attlin, legacyDevice ) != 0.0) LeftTHC[0] = -1;
				else LeftTHC[0] = 0;

				if (GetManualControlLevel( THGROUP_ATT_RIGHT, attlin, legacyDevice ) != 0.0) LeftTHC[1] = 1;
				else if (GetManualControlLevel( THGROUP_ATT_LEFT, attlin, legacyDevice ) != 0.0) LeftTHC[1] = -1;
				else LeftTHC[1] = 0;

				if (GetManualControlLevel( THGROUP_ATT_UP, attlin, legacyDevice ) != 0.0) LeftTHC[2] = 1;
				else if (GetManualControlLevel( THGROUP_ATT_DOWN, attlin, legacyDevice ) != 0.0) LeftTHC[2] = -1;
				else LeftTHC[2] = 0;
			}

			ApplyHCTranslation( LeftTHC[0], LeftTHC[1], LeftTHC[2] );

			if (RHC_TrimUp) LeftRHCTrim[0] = 1;
			else if (RHC_TrimDown) LeftRHCTrim[0] = -1;
			else LeftRHCTrim[0] = 0;

			if (RHC_TrimRight) LeftRHCTrim[1] = 1;
			else if (RHC_TrimLeft) LeftRHCTrim[1] = -1;
			else LeftRHCTrim[1] = 0;
		}
		else
		{
			// empty seat, no input

			LeftRHCTrim[0] = 0;
			LeftRHCTrim[1] = 0;

			LeftTHC[0] = 0;
			LeftTHC[1] = 0;
			LeftTHC[2] = 0;
		}
		updateRhc(LeftRHC, rhcAnalog[0], inOV && ((VCMode == VC_CDR) || externalView));

		// right RHC
		if (inOV && (VCMode == VC_PLT) && !externalView)
		{
			// user is "here", use input

			if (RHC_TrimUp) RightRHCTrim[0] = 1;
			else if (RHC_TrimDown) RightRHCTrim[0] = -1;
			else RightRHCTrim[0] = 0;

			if (RHC_TrimRight) RightRHCTrim[1] = 1;
			else if (RHC_TrimLeft) RightRHCTrim[1] = -1;
			else RightRHCTrim[1] = 0;
		}
		else
		{
			// empty seat, no input

			RightRHCTrim[0] = 0;
			RightRHCTrim[1] = 0;
		}
		updateRhc(RightRHC, rhcAnalog[1], inOV && (VCMode == VC_PLT) && !externalView);

		// aft RHC & THC
		if (inOV && ((VCMode == VC_AFTPILOT) || (VCMode == VC_DOCKCAM)) && !externalView)
		{
			// user is "here", use input

			// connections below are due to physical orientation of aft THC
			if (GetAttitudeMode() == RCS_ROT)
			{
				// use arrows and Ins and Del keys
				if (THC_AltInput.x == 1.0) AftTHC[0] = 1;
				else if (THC_AltInput.x == -1.0) AftTHC[0] = -1;
				else AftTHC[0] = 0;

				if (THC_AltInput.z == 1.0) AftTHC[1] = 1;
				else if (THC_AltInput.z == -1.0) AftTHC[1] = -1;
				else AftTHC[1] = 0;

				if (THC_AltInput.y == 1.0) AftTHC[2] = 1;
				else if (THC_AltInput.y == -1.0) AftTHC[2] = -1;
				else AftTHC[2] = 0;
			}
			else
			{
				// use numpad keys
				if (GetManualControlLevel( THGROUP_ATT_BACK, attlin, legacyDevice ) != 0.0) AftTHC[0] = 1;
				else if (GetManualControlLevel( THGROUP_ATT_FORWARD, attlin, legacyDevice ) != 0.0) AftTHC[0] = -1;
				else AftTHC[0] = 0;

				if (GetManualControlLevel( THGROUP_ATT_UP, attlin, legacyDevice ) != 0.0) AftTHC[1] = 1;
				else if (GetManualControlLevel( THGROUP_ATT_DOWN, attlin, legacyDevice ) != 0.0) AftTHC[1] = -1;
				else AftTHC[1] = 0;

				if (GetManualControlLevel( THGROUP_ATT_LEFT, attlin, legacyDevice ) != 0.0) AftTHC[2] = 1;
				else if (GetManualControlLevel( THGROUP_ATT_RIGHT, attlin, legacyDevice ) != 0.0) AftTHC[2] = -1;
				else AftTHC[2] = 0;
			}

			// aft THC axes: [0] = X, [1] = Z, [2] = Y, and the aft Y is positive to the left (the keys above), the THC_Y input is positive to the right
			short aftY = -AftTHC[2];
			ApplyHCTranslation( AftTHC[0], aftY, AftTHC[1] );
			AftTHC[2] = -aftY;
		}
		else
		{
			// empty seat, no input

			AftTHC[0] = 0;
			AftTHC[1] = 0;
			AftTHC[2] = 0;
		}
		updateRhc(AftRHC, rhcAnalog[2], inOV && ((VCMode == VC_AFTPILOT) || (VCMode == VC_DOCKCAM)) && !externalView);
	}

	// RPTA input
	double RPTAtmp = 0.0;
	if ((VCMode == VC_CDR) || (VCMode == VC_PLT)) RPTAtmp = RPTA_Input;
	const bool rptaAnalog = (pHC != NULL) && ((VCMode == VC_CDR) || (VCMode == VC_PLT)) && pHC->HasInput( HandControllers::RPTA );
	if (rptaAnalog)
	{
		// the pedals of the game controller are analog: the pedal position is the command
		RPTAs = range( -1.0, pHC->GetAxis( HandControllers::RPTA ), 1.0 );
	}
	else if (RPTAtmp > RPTAs)
	{
		RPTAs += options->RPTARate() * dt;
		if (RPTAs > RPTAtmp) RPTAs = RPTAtmp;
	}
	else if (RPTAtmp < RPTAs)
	{
		RPTAs -= options->RPTARate() * dt;
		if (RPTAs < RPTAtmp) RPTAs = RPTAtmp;
	}

	// SBTC input
	LeftSBTCTO = false;
	RightSBTCTO = false;
	const bool sbtcAnalog = (pHC != NULL) && pHC->HasInput( HandControllers::SBTC );
	const double sbtcPos = sbtcAnalog ? ctrlmath::UnipolarFromAxis( pHC->GetAxis( HandControllers::SBTC ) ) : 0.0;// 0 = aft, 1 = forward
	if (VCMode == VC_CDR)
	{
		LeftSBTC = sbtcAnalog ? sbtcPos : range( 0.0, LeftSBTC + SBTC_Input, 1.0 );
		LeftSBTCTO = SBTCTO_Input;
	}
	else if (VCMode == VC_PLT)
	{
		RightSBTC = sbtcAnalog ? sbtcPos : range( 0.0, RightSBTC + SBTC_Input, 1.0 );
		RightSBTCTO = SBTCTO_Input;
	}
	SBTC_Input = 0.0;



	// brake input (the toe brakes of the game controllers are analog: the pedal position is the command)
	const bool brakeLAnalog = (pHC != NULL) && pHC->HasInput( HandControllers::BRAKE_LEFT );
	const bool brakeRAnalog = (pHC != NULL) && pHC->HasInput( HandControllers::BRAKE_RIGHT );
	const double brakeL = brakeLAnalog ? ctrlmath::UnipolarFromAxis( pHC->GetAxis( HandControllers::BRAKE_LEFT ) ) : 0.0;
	const double brakeR = brakeRAnalog ? ctrlmath::UnipolarFromAxis( pHC->GetAxis( HandControllers::BRAKE_RIGHT ) ) : 0.0;
	if (VCMode == VC_CDR)
	{
		BrakeCDR[0] = brakeLAnalog ? brakeL : range( 0.0, BrakeCDR[0] + ((LeftBrake_Input * 2.0) - 1.0) * options->BrakeRate() * dt, 1.0 );
		BrakeCDR[1] = brakeRAnalog ? brakeR : range( 0.0, BrakeCDR[1] + ((RightBrake_Input * 2.0) - 1.0) * options->BrakeRate() * dt, 1.0 );
		BrakePLT[0] = 0.0;
		BrakePLT[1] = 0.0;
	}
	else if (VCMode == VC_PLT)
	{
		BrakeCDR[0] = 0.0;
		BrakeCDR[1] = 0.0;
		BrakePLT[0] = brakeLAnalog ? brakeL : range( 0.0, BrakePLT[0] + ((LeftBrake_Input * 2.0) - 1.0) * options->BrakeRate() * dt, 1.0 );
		BrakePLT[1] = brakeRAnalog ? brakeR : range( 0.0, BrakePLT[1] + ((RightBrake_Input * 2.0) - 1.0) * options->BrakeRate() * dt, 1.0 );
	}
	else
	{
		BrakeCDR[0] = 0.0;
		BrakeCDR[1] = 0.0;
		BrakePLT[0] = 0.0;
		BrakePLT[1] = 0.0;
	}

	AnimateControllers();
	return;
}

void Atlantis::AnimateControllers( void )
{
	SetAnimation( anim_leftthcx, (LeftTHC[0] + 1) * 0.5 );
	SetAnimation( anim_leftthcy, (LeftTHC[1] + 1) * 0.5 );
	SetAnimation( anim_leftthcz, (LeftTHC[2] + 1) * 0.5 );

	SetAnimation( anim_aftthcx, (AftTHC[0] + 1) * 0.5 );
	SetAnimation( anim_aftthcy, (AftTHC[2] + 1) * 0.5 );
	SetAnimation( anim_aftthcz, (AftTHC[1] + 1) * 0.5 );

	SetAnimation( anim_leftrhcp, (LeftRHC[0] + 1) * 0.5 );
	SetAnimation( anim_leftrhcr, (LeftRHC[1] + 1) * 0.5 );
	SetAnimation( anim_leftrhcy, (LeftRHC[2] + 1) * 0.5 );

	SetAnimation( anim_rightrhcp, (RightRHC[0] + 1) * 0.5 );
	SetAnimation( anim_rightrhcr, (RightRHC[1] + 1) * 0.5 );
	SetAnimation( anim_rightrhcy, (RightRHC[2] + 1) * 0.5 );
	for (unsigned int side = 0; side < 2; side++)
	{
		if (rhcBfsReleaseAt[side] > 0.0 && oapiGetSysTime() >= rhcBfsReleaseAt[side])
		{
			SetAnimation( anim_rhcbfs[side], 0.0 );
			rhcBfsReleaseAt[side] = 0.0;
		}
	}
	if (oapiGetFocusInterface() == this && oapiCockpitMode() == COCKPIT_VIRTUAL && RhcBfsView( VCMode )) UpdateRhcBfsHitboxes();

	SetAnimation( anim_aftrhcp, (AftRHC[0] + 1) * 0.5 );
	SetAnimation( anim_aftrhcr, (AftRHC[1] + 1) * 0.5 );
	SetAnimation( anim_aftrhcy, (AftRHC[2] + 1) * 0.5 );

	SetAnimation( anim_leftrhctrimp, (LeftRHCTrim[0] + 1) * 0.5 );
	SetAnimation( anim_leftrhctrimr, (LeftRHCTrim[1] + 1) * 0.5 );

	SetAnimation( anim_rightrhctrimp, (RightRHCTrim[0] + 1) * 0.5 );
	SetAnimation( anim_rightrhctrimr, (RightRHCTrim[1] + 1) * 0.5 );

	//SetAnimation( anim_aftrhctrimp, (AftRHCTrim[0] + 1) * 0.5 );
	//SetAnimation( anim_aftrhctrimr, (AftRHCTrim[1] + 1) * 0.5 );

	SetAnimation( anim_leftsbtc, LeftSBTC );
	SetAnimation( anim_leftsbtcto, LeftSBTCTO ? 1.0 : 0.0 );
	SetAnimation( anim_rightsbtc, RightSBTC );
	SetAnimation( anim_rightsbtcto, RightSBTCTO ? 1.0 : 0.0 );

	SetAnimation( anim_leftbrakel, BrakeCDR[0] );
	SetAnimation( anim_leftbraker, BrakeCDR[1] );

	SetAnimation( anim_rightbrakel, BrakePLT[0] );
	SetAnimation( anim_rightbraker, BrakePLT[1] );

	SetAnimation( anim_rpta, (RPTAs + 1) * 0.5 );
	return;
}

bool Atlantis::RegisterMDU(unsigned short usMDUID, vc::MDU* pMDU)
{
	assert( (usMDUID < 11) && "Atlantis::RegisterMDU.usMDUID" );

	if (mdus[usMDUID] != NULL)
	{
		return false;
	}
	else {
		mdus[usMDUID] = pMDU;
		return true;
	}
}

void Atlantis::GetRHCPosition( unsigned short ID, double& Pitch, double& Roll, double& Yaw, short& TrimPitch, short& TrimRoll ) const
{
	if (ID == 1)// left
	{
		Pitch = LeftRHC[0];
		Roll = LeftRHC[1];
		Yaw = LeftRHC[2];
		TrimPitch = LeftRHCTrim[0];
		TrimRoll = LeftRHCTrim[1];
	}
	else if (ID == 2)// right
	{
		Pitch = RightRHC[0];
		Roll = RightRHC[1];
		Yaw = RightRHC[2];
		TrimPitch = RightRHCTrim[0];
		TrimRoll = RightRHCTrim[1];
	}
	else if (ID == 3)// aft
	{
		Pitch = AftRHC[0];
		Roll = AftRHC[1];
		Yaw = AftRHC[2];
	}
	return;
}

void Atlantis::GetTHCPosition( unsigned short ID, short& X, short& Y, short& Z ) const
{
	if (ID == 1)// left
	{
		X = LeftTHC[0];
		Y = LeftTHC[1];
		Z = LeftTHC[2];
	}
	else if (ID == 3)// aft
	{
		X = AftTHC[0];
		Y = AftTHC[1];
		Z = AftTHC[2];
	}
	return;
}

void Atlantis::GetRPTAPosition( double& pos ) const
{
	pos = RPTAs;
	return;
}

void Atlantis::GetSBTCPosition( unsigned short ID, double& pos, bool& TO ) const
{
	if (ID == 1)// left
	{
		pos = LeftSBTC;
		TO = LeftSBTCTO;
	}
	else if (ID == 2)// right
	{
		pos = RightSBTC;
		TO = RightSBTCTO;
	}
	return;
}

void Atlantis::GetBrakePosition( double& CDRLeft, double& CDRRight, double& PLTLeft, double& PLTRight ) const
{
	CDRLeft = BrakeCDR[0];
	CDRRight = BrakeCDR[1];
	PLTLeft = BrakePLT[0];
	PLTRight = BrakePLT[1];
	return;
}

bool Atlantis::SetSSMEParams(unsigned short usMPSNo, double fThrust0, double fISP0, double fISP1)
{
	assert( (usMPSNo > 0) && (usMPSNo <= 3) && "Atlantis::SetSSMEParams.usMPSNo" );

	SetThrusterMax0(th_ssme[usMPSNo - 1], fThrust0);
	SetThrusterIsp(th_ssme[usMPSNo - 1], fISP0, fISP1);
	return true;
}

bool Atlantis::SetSSMEGimbalAngles( unsigned usMPSNo, double degPitch, double degYaw )
{
	assert( (usMPSNo < 3) && "Atlantis::SetSSMEGimbalAngles.usMPSNo" );

	double anim_yaw = linterp( SSME_YAW_MIN, 0.0, SSME_YAW_MAX, 1.0, degYaw );
	double anim_pitch;

	switch (usMPSNo)
	{
		case 0:
			anim_pitch = linterp( SSME_INSTALL_PITCH[0], 0.0, SSME_PITCH_MAX, 1.0, degPitch );
			break;
		case 1:
			anim_pitch = linterp( SSME_PITCH_MIN, 0.0, SSME_PITCH_MAX, 1.0, degPitch );
			break;
		case 2:
			anim_pitch = linterp( SSME_PITCH_MIN, 0.0, SSME_PITCH_MAX, 1.0, degPitch );
			break;
		default:
			return false;
	}

	// set animation
	SetAnimation( anim_ssme_yaw[usMPSNo], anim_yaw );
	SetAnimation( anim_ssme_pitch[usMPSNo], anim_pitch );

	// set thruster and vents direction
	VECTOR3 dir = RotateVectorX( _V( 0.0, 0.0, 1.0 ), -(degPitch - SSME_INSTALL_PITCH[usMPSNo]) );
	ssme_dir[usMPSNo] = RotateVectorY( dir, -(degYaw - SSME_INSTALL_YAW[usMPSNo]) );
	SetThrusterDir( th_ssme[usMPSNo], ssme_dir[usMPSNo] );
	SetThrusterDir( th_ssme_gox[usMPSNo], ssme_dir[usMPSNo] );
	SetThrusterDir( thMPSDump[usMPSNo], ssme_dir[usMPSNo] );

	// set vents position
	// TODO calc positions here instead of relying on LOCALVERTEXLIST, which only runs when vessel is in view
	SetThrusterRef( th_ssme_gox[usMPSNo], orbiter_ofs + SSME_REF[usMPSNo] + ssme_gox_pos[usMPSNo] );
	SetThrusterRef( thMPSDump[usMPSNo], orbiter_ofs + SSME_REF[usMPSNo] + ssme_vent_pos[usMPSNo] );
	return true;
}

bool Atlantis::SetSSMEThrustLevel(unsigned short usMPSNo, double fThrustLevel)
{
	assert( (usMPSNo > 0) && (usMPSNo <= 3) && "Atlantis::SetSSMEThrustLevel.usMPSNo" );

	SetThrusterLevel(th_ssme[usMPSNo - 1], fThrustLevel / SSME_MAX_POWER_LEVEL);
	return true;
}

double Atlantis::GetSSMEThrustLevel(unsigned short usMPSNo)
{
	assert( (usMPSNo <= 3) && "Atlantis::GetSSMEThrustLevel.usMPSNo" );

	if (usMPSNo == 0) return (GetSSMEThrustLevel(1) + GetSSMEThrustLevel(2) + GetSSMEThrustLevel(3)) / 3.0; // return average thrust
	return GetThrusterLevel(th_ssme[usMPSNo - 1])*SSME_MAX_POWER_LEVEL;
}

void Atlantis::SetSRBGimbalAngles(SIDE SRB, double degPitch, double degYaw)
{
	VECTOR3 dir = RotateVectorX(SRBNullDirection[SRB], range(-5.0, degPitch, 5.0));
	dir = RotateVectorY(dir, range(-5.0, degYaw, 5.0));
	SetThrusterDir(th_srb[SRB], dir);
}

void Atlantis::IgniteSRBs()
{
	double thrust_level, prop_level;
	GetSRBInterface( LEFT )->GetSRB_State( 0.0, thrust_level, prop_level, SRBpc );
	for (int i = 0; i < 2; i++)
		SetThrusterLevel(th_srb[i], thrust_level);

	status = STATE_STAGE1;
	return;
}

void Atlantis::SetMPSDumpLevel( unsigned int vent, double level )
{
	assert((vent <= 7) && " Atlantis::SetMPSDumpLevel.vent");
	assert((level >= 0) && (level <= 1) && " Atlantis::SetMPSDumpLevel.level");
	if (thMPSDump[vent] != NULL) SetThrusterLevel(thMPSDump[vent], level);
	return;
}

void Atlantis::SetSSMEGH2burn(int eng, bool burn)
{
	assert((eng >= 1) && (eng <= 3) && " Atlantis::SetSSMEGH2burn.eng");
	if (SSMEGH2burn[eng - 1] != NULL) DelExhaustStream(SSMEGH2burn[eng - 1]);

	if (burn == false)
	{
		SSMEGH2burn[eng - 1] = NULL;
		return;
	}

	static PARTICLESTREAMSPEC psSSMEGH2burn = {
		0,
		1,
		40,
		35,
		0.4,
		0.2,
		5,
		5,
		PARTICLESTREAMSPEC::EMISSIVE,
		PARTICLESTREAMSPEC::LVL_FLAT,
		1, 1,
		PARTICLESTREAMSPEC::ATM_FLAT,
		1, 1,
		0
	};
	if (GetAtmPressure() > 25000)
	{
		//psSSMEGH2burn.srcrate = 40;
		//psSSMEGH2burn.growthrate = 5;
		//psSSMEGH2burn.levelmap = PARTICLESTREAMSPEC::LVL_FLAT;
		psSSMEGH2burn.tex = oapiRegisterParticleTexture("SSV\\OV\\SSMEstream");
	}
	else
	{
		psSSMEGH2burn.srcrate = 80;
		psSSMEGH2burn.growthrate = 15;
		psSSMEGH2burn.levelmap = PARTICLESTREAMSPEC::LVL_LIN;
		psSSMEGH2burn.tex = 0;
	}

	SSMEGH2burn[eng - 1] = AddExhaustStream( th_ssme[eng - 1], orbiter_ofs + SSME_REF[eng - 1] + ssme_vent_pos[eng - 1], &psSSMEGH2burn );
	return;
}

double Atlantis::GetSRBChamberPressure( void )
{
	if (status > STATE_STAGE1) return 0.0;

	return SRBpc;
}

unsigned short Atlantis::GetGPCMET(unsigned short usGPCID, unsigned short &usDay, unsigned short &usHour, unsigned short &usMin, unsigned short &usSec)
{
	usDay = pMTU->GetMETDay(0);
	usHour = pMTU->GetMETHour(0);
	usMin = pMTU->GetMETMin(0);
	usSec = pMTU->GetMETSec(0);
	return 0;
}

void Atlantis::RecordLaunch( double launchMjd )
{
	launchTimeFileWritten = true;
	launchrecord::WriteLaunchTimeFile( launchrecord::LAUNCH_TIME_FILE, launchMjd );
	const std::string mission = pMission ? pMission->GetMissionFileName() : std::string();
	const std::string path = launchrecord::FdoFileName( mission );
	if (launchrecord::WriteFdoFile( path, launchMjd, GetName() ))
		oapiWriteLogV( "(SSV_OV) [INFO] Time of liftoff (MJD %.7f) written for the Shuttle FDO MFD: %s", launchMjd, path.c_str() );
	else
		oapiWriteLogV( "(SSV_OV) [INFO] Time of liftoff not written for the Shuttle FDO MFD (%s not writable: the add-on is not installed)", path.c_str() );
}

unsigned short Atlantis::GetGPCClock(unsigned short usGPCID, unsigned short &usDay, unsigned short &usHour, unsigned short &usMin, unsigned short &usSec)
{
	if (pMTU->IsMETCounting()) return GetGPCMET( usGPCID, usDay, usHour, usMin, usSec );
	usDay = pMTU->GetGMTDay(0);
	usHour = pMTU->GetGMTHour(0);
	usMin = pMTU->GetGMTMin(0);
	usSec = pMTU->GetGMTSec(0);
	return 0;
}

short Atlantis::GetETPropellant() const
{
	ET* et = GetTankInterface();

	if (et != NULL) return min((short)et->GetPropellantLevel(), 99);
	else return -1;
}

double Atlantis::GetETPropellant_B(void) const
{
	ET* et = GetTankInterface();

	if (et != NULL) return et->GetPropellantLevel();
	else return -1;
}

double Atlantis::GetETLOXUllagePressure(void) const
{
	ET* et = GetTankInterface();

	if (et != NULL) return et->GetLOXUllagePressure();
	else return 0;
}

double Atlantis::GetETLH2UllagePressure(void) const
{
	ET* et = GetTankInterface();

	if (et != NULL) return et->GetLH2UllagePressure();
	else return 0;
}

dps::IDP* Atlantis::GetIDP(unsigned short usIDPNumber) const
{
	assert( (usIDPNumber >= 1) && (usIDPNumber <= 4) && "Atlantis::GetIDP.usIDPNumber" );
	return pIDP[usIDPNumber - 1];
}

void Atlantis::RefreshGncSoftwareBindings()
{
	pRSLS = dynamic_cast<dps::RSLS*>(pSimpleGPC->FindSoftware( "RSLS" ));
	assert( (pRSLS != NULL) && "Atlantis::RefreshGncSoftwareBindings.pRSLS" );
	pMPS_ATVC_CMD_SOP = dynamic_cast<dps::MPS_ATVC_CMD_SOP*>(pSimpleGPC->FindSoftware( "MPS_ATVC_CMD_SOP" ));
	assert( (pMPS_ATVC_CMD_SOP != NULL) && "Atlantis::RefreshGncSoftwareBindings.pMPS_ATVC_CMD_SOP" );
	pSSME_SOP = dynamic_cast<dps::SSME_SOP*>(pSimpleGPC->FindSoftware( "SSME_SOP" ));
	assert( (pSSME_SOP != NULL) && "Atlantis::RefreshGncSoftwareBindings.pSSME_SOP" );
}

int Atlantis::clbkGeneric( int msgid, int prm, void* context )
{
	if (msgid == ssvapi::MSG_KEYBOARD_STATE)
	{
		ssvapi::KeyboardState* state = static_cast<ssvapi::KeyboardState*>(context);
		if ((state == NULL) || (state->size < static_cast<int>(sizeof( ssvapi::KeyboardState ))) || (state->version > ssvapi::API_VERSION)) return 0;
		state->version = ssvapi::API_VERSION;
		for (int k = 0; k < ssvapi::KEYBOARD_COUNT; k++) state->receivingIdp[k] = 0;
		state->majorMode = static_cast<int>(GetGPCMajorMode());
		for (int i = 0; i < ssvapi::IDP_COUNT; i++)
		{
			const dps::IDP* idp = pIDP[i];
			ssvapi::IdpState& s = state->idp[i];
			s.powered = idp->IsPowered() ? 1 : 0;
			s.majorFunction = static_cast<int>(idp->GetMajfunc());
			s.spec = (idp->GetSpec() == dps::MODE_UNDEFINED) ? -1 : idp->GetSpec();
			s.disp = (idp->GetDisp() == dps::MODE_UNDEFINED) ? -1 : idp->GetDisp();
			s.keyboards = 0;
			for (int k = 0; k < ssvapi::KEYBOARD_COUNT; k++)
			{
				if (idp->IsKeyboardSelected( static_cast<unsigned short>(k + 1) ))
				{
					s.keyboards |= 1 << k;
					state->receivingIdp[k] = i + 1;
				}
			}
			s.completeLine = idp->IsCompleteLine() ? 1 : 0;
			strncpy_s( s.scratchPad, sizeof( s.scratchPad ), idp->GetScratchPadLineString(), _TRUNCATE );
		}
		return 1;
	}
	if (msgid == ssvapi::MSG_KEYBOARD_KEY)
	{
		ssvapi::KeyRequest* request = static_cast<ssvapi::KeyRequest*>(context);
		if ((request == NULL) || (request->keyboard < 0) || (request->keyboard >= ssvapi::KEYBOARD_COUNT) || (request->key < 1) || (request->key > ssvapi::KEY_COUNT)) return 0;
		// as the keyboard of the cockpit: every IDP gets the key and takes it when it is powered and has the keyboard selected
		request->accepted = 0;
		// External SSV Keyboard keys sound exactly like the VC keyboard keys (same vessel key_press.wav; cockpit keys play it directly and do not use MSG_KEYBOARD_KEY).
		SoundPlay( pXRSound, KEY_PRESS_SOUND );
		for (int i = 0; i < ssvapi::IDP_COUNT; i++)
		{
			if (pIDP[i]->PutKey( static_cast<unsigned short>(request->keyboard + 1), static_cast<char>(request->key) )) request->accepted = 1;
		}
		return 1;
	}
	if (msgid == ssvapi::MSG_MDU_PAINT)
	{
		ssvapi::MduPaint* paint = static_cast<ssvapi::MduPaint*>(context);
		if ((paint == NULL) || (paint->size < static_cast<int>(sizeof( ssvapi::MduPaint ))) || (paint->version > ssvapi::API_VERSION) || (paint->hdc == NULL)) return 0;
		paint->version = ssvapi::API_VERSION;
		paint->available = 0;
		paint->powered = 0;
		paint->idp = 0;
		paint->page = 0;
		paint->menu = 0;
		vc::MDU* mdu = ((paint->mdu >= 0) && (paint->mdu < ssvapi::MDU_COUNT)) ? GetMDU( static_cast<unsigned short>(paint->mdu) ) : NULL;
		if (mdu == NULL) return 1;
		try
		{
			mdu->PaintToHdc( paint->hdc, (paint->flags & ssvapi::MDU_PAINT_GDI) != 0 );
		}
		catch (const std::exception& e)
		{
			oapiWriteLogV( "(SSV_OV) [ERROR] the picture of the MDU %s: %s", ssvapi::MduName( paint->mdu ), e.what() );
			return 1;
		}
		paint->available = 1;
		paint->powered = mdu->IsDisplayPowered() ? 1 : 0;
		paint->idp = (mdu->GetIDP() != NULL) ? mdu->GetIDP()->GetIDPID() : 0;
		paint->page = mdu->GetPage();
		paint->menu = mdu->GetMenu();
		return 1;
	}
	if (msgid == ssvapi::MSG_MDU_BUTTON)
	{
		static_assert( vc::MDU::EDGE_KEY_COUNT == ssvapi::MDU_BUTTON_COUNT, "the API has to count the keys of the edge menu as the display does" );
		ssvapi::MduButton* button = static_cast<ssvapi::MduButton*>(context);
		if ((button == NULL) || (button->mdu < 0) || (button->mdu >= ssvapi::MDU_COUNT)) return 0;
		vc::MDU* mdu = GetMDU( static_cast<unsigned short>(button->mdu) );
		button->accepted = ((mdu != NULL) && mdu->PressEdgeKey( button->button )) ? 1 : 0;
		return 1;
	}
	return VESSEL4::clbkGeneric( msgid, prm, context );
}

vc::MDU* Atlantis::GetMDU(unsigned short usMDUID) const
{
	if (usMDUID >= 11) return NULL;
	return mdus[usMDUID];
}

void Atlantis::CreateSSMEs(const VECTOR3 &ofs)
{
	if (!bSSMEsDefined) {
		th_ssme[0] = CreateThruster(ofs + SSME_REF[0], ssme_dir[0], SSME_THRUST, ph_mps, SSME_ISP0, SSME_ISP1);
		th_ssme[1] = CreateThruster(ofs + SSME_REF[1], ssme_dir[1], SSME_THRUST, ph_mps, SSME_ISP0, SSME_ISP1);
		th_ssme[2] = CreateThruster(ofs + SSME_REF[2], ssme_dir[2], SSME_THRUST, ph_mps, SSME_ISP0, SSME_ISP1);

		CreateMPSGOXVents( ofs );
		CreateMPSDumpVents( ofs );
		DefineSSMEExhaust();

		bSSMEsDefined = true;
	}

	// calculate null direction for each engine
	UpdateNullDirections();
}

void Atlantis::DefineSSMEExhaust()
{
	int i;

	SURFHANDLE tex_main = oapiRegisterExhaustTexture("SSV\\OV\\SSME_exhaust");
	for (i = 0; i < 3; i++)
	{
		ex_main[i] = AddExhaust(th_ssme[i], 55.0, 3.0, 3.5, tex_main);
	}
}

void Atlantis::UpdateNullDirections()
{
	// calculate null direction for each engine
	if (status <= STATE_STAGE1) {
		for (unsigned short i = 0; i < 2; i++) {
			if (th_srb[i]) {
				GetThrusterRef(th_srb[i], SRBNullDirection[i]);
				SRBNullDirection[i].x = 0.0; // keep both SRBs pointing up without any gimballing left/right (otherwise, we get some losses fomr both SRBs thrusting in opposing directions)
				SRBNullDirection[i] = Normalize(-SRBNullDirection[i]);
				SetThrusterDir(th_srb[i], SRBNullDirection[i]);
			}
		}
	}
}

unsigned int Atlantis::GetGPCMajorMode() const
{
	if (pSimpleGPC5 && pSimpleGPC5->CanCommandFlight()) return pSimpleGPC5->GetMajorMode();
	return pSimpleGPC->GetMajorMode();
}

double Atlantis::GetMET() const
{
	return met;
}

void Atlantis::CreateOrbiterTanks()
{
	if (ph_loms) return;// create tanks only once

	ph_loms = CreatePropellantResource( ORBITER_MAX_OMS_PROPELLANT_MASS );
	ph_roms = CreatePropellantResource( ORBITER_MAX_OMS_PROPELLANT_MASS );
	ph_koms = CreatePropellantResource( 1.0 );// dummy tank for OMS kit (TODO max mass updated when OMS kit installed)
	ph_frcs = CreatePropellantResource( ORBITER_FRCS_PROPELLANT_MASS );
	ph_lrcs = CreatePropellantResource( ORBITER_LEFT_ARCS_PROPELLANT_MASS );
	ph_rrcs = CreatePropellantResource( ORBITER_RIGHT_ARCS_PROPELLANT_MASS );
}

void Atlantis::AddPrimaryRCSExhaust(THRUSTER_HANDLE thX)
{
	AddRCSExhaust( thX );
}

void Atlantis::AddVernierRCSExhaust(THRUSTER_HANDLE thX)
{
	AddVRCSExhaust( thX );
}

void Atlantis::DisplayCameraLabel(const char* pszLabel)
{
	if (!oapiCameraInternal()) return;// don't show in external view
	if ((fTimeCameraLabel = options->PositionLabelTime()) == 0) return;// don't show if time is 0
	strcpy(pszCameraLabelBuffer, pszLabel);
	oapiAnnotationSetText(nhCameraLabel, pszCameraLabelBuffer);
}

void Atlantis::CreateMPSGOXVents(const VECTOR3& ref_pos)
{
	int i;

	static PARTICLESTREAMSPEC gox_stream = {
		0, 0.03, 100, 10, 0, 0.8, 1.2, 1.35, PARTICLESTREAMSPEC::DIFFUSE,
		PARTICLESTREAMSPEC::LVL_FLAT, 1, 1,
		PARTICLESTREAMSPEC::ATM_PLOG, 1e-50, 1
	};

	gox_stream.tex = oapiRegisterParticleTexture("contrail1");

	for (i = 0; i < 3; i++)
	{
		th_ssme_gox[i] = CreateThruster( ref_pos + SSME_REF[i] + ssme_gox_pos[i], ssme_dir[i], 0.0, ph_mps, 250.0, 100.0 );
		AddExhaustStream(th_ssme_gox[i], &gox_stream);
	}
	return;
}

void Atlantis::CreateMPSDumpVents( const VECTOR3& ofs )
{
	static PARTICLESTREAMSPEC psLOXdump_SSME = {
		0,
		1,
		80,
		20,
		0.4,
		0.4,
		10,
		5,
		PARTICLESTREAMSPEC::DIFFUSE,
		PARTICLESTREAMSPEC::LVL_PLIN,
		0, 1,
		PARTICLESTREAMSPEC::ATM_FLAT,
		1, 1,
		0
	};

	static PARTICLESTREAMSPEC psLOXdump_FD = {
		0,
		0.2,
		80,
		20,
		0.4,
		0.4,
		5,
		5,
		PARTICLESTREAMSPEC::DIFFUSE,
		PARTICLESTREAMSPEC::LVL_PLIN,
		0, 1,
		PARTICLESTREAMSPEC::ATM_FLAT,
		1, 1,
		0
	};

	static PARTICLESTREAMSPEC psLH2dump_BU = {
		0,
		0.0381,///<     particle size at creation [m]
		200,///<     average particle creation rate [Hz]
		15,///<     emission velocity [m/s]
		0.2,///<     velocity spread during creation
		0.3,///<     average particle lifetime [s]
		6,///<     particle growth rate [m/s]
		7,///<     slowdown rate in atmosphere
		PARTICLESTREAMSPEC::DIFFUSE,
		PARTICLESTREAMSPEC::LVL_PLIN,
		0, 1,
		PARTICLESTREAMSPEC::ATM_FLAT,
		1, 1,
		0
	};

	static PARTICLESTREAMSPEC psLH2dump_FD = {
		0,
		0.2,///<     particle size at creation [m]
		200,///<     average particle creation rate [Hz]
		15,///<     emission velocity [m/s]
		0.2,///<     velocity spread during creation
		0.35,///<     average particle lifetime [s]
		7,///<     particle growth rate [m/s]
		7,///<     slowdown rate in atmosphere
		PARTICLESTREAMSPEC::DIFFUSE,
		PARTICLESTREAMSPEC::LVL_PLIN,
		0, 1,
		PARTICLESTREAMSPEC::ATM_FLAT,
		1, 1,
		0
	};

	static PARTICLESTREAMSPEC psLH2dump_FDLN = {
		0,
		0.0254,///<     particle size at creation [m]
		200,///<     average particle creation rate [Hz]
		15,///<     emission velocity [m/s]
		0.1,///<     velocity spread during creation
		0.3,///<     average particle lifetime [s]
		2,///<     particle growth rate [m/s]
		7,///<     slowdown rate in atmosphere
		PARTICLESTREAMSPEC::DIFFUSE,
		PARTICLESTREAMSPEC::LVL_PLIN,
		0, 1,
		PARTICLESTREAMSPEC::ATM_FLAT,
		1, 1,
		0
	};

	static PARTICLESTREAMSPEC psLOXdump_FDLN = {
		0,
		0.0254,///<     particle size at creation [m]
		200,///<     average particle creation rate [Hz]
		20,///<     emission velocity [m/s]
		0.1,///<     velocity spread during creation
		0.4,///<     average particle lifetime [s]
		2,///<     particle growth rate [m/s]
		5,///<     slowdown rate in atmosphere
		PARTICLESTREAMSPEC::DIFFUSE,
		PARTICLESTREAMSPEC::LVL_PLIN,
		0, 1,
		PARTICLESTREAMSPEC::ATM_FLAT,
		1, 1,
		0
	};

	// LOX dump -> dv = 9-11 fps
	// LOX dump SSME
	for (int i = 0; i < 3; i++)
	{
		thMPSDump[i] = CreateThruster( ofs + SSME_REF[i] + ssme_vent_pos[i], ssme_dir[i], 4000, phLOXdump, 80, 80 );
		AddExhaustStream( thMPSDump[i], &psLOXdump_SSME );
	}

	// LH2 dump B/U
	thMPSDump[3] = CreateThruster( ofs + MPS_LH2_BU_DUMP_POS, MPS_LH2_BU_DUMP_DIR, 60, phLH2dump, 60, 60);
	AddExhaustStream(thMPSDump[3], &psLH2dump_BU);

	// LH2 dump F/D
	thMPSDump[4] = CreateThruster( ofs + MPS_LH2_FD_POS, MPS_LH2_FD_DIR, 90, phLH2dump, 30, 30);
	AddExhaustStream(thMPSDump[4], &psLH2dump_FD);

	// LOX dump F/D
	thMPSDump[5] = CreateThruster( ofs + MPS_LOX_FD_POS, MPS_LOX_FD_DIR, 600, phLOXdump, 60, 60);
	AddExhaustStream(thMPSDump[5], &psLOXdump_FD);

	// LH2 FDLN Relief vent
	thMPSDump[6] = CreateThruster( ofs + MPS_LH2_FDLN_RV_POS, MPS_LH2_FDLN_RV_DIR, 34, phLH2dump, 60, 60);
	AddExhaustStream(thMPSDump[6], &psLH2dump_FDLN);

	// LOX FDLN Relief vent
	thMPSDump[7] = CreateThruster( ofs + MPS_LOX_FDLN_RV_POS, MPS_LOX_FDLN_RV_DIR, 331, phLOXdump, 60, 60);
	AddExhaustStream(thMPSDump[7], &psLOXdump_FDLN);
	return;
}

void Atlantis::RealizeSubsystemConnections( void )
{
	discsignals::DiscreteBundle* pBundle = bundleManager->CreateBundle("THRUSTER_CMD", 16);
	for (unsigned int i = 0; i < 3; i++) {
		RotThrusterCommands[i].Connect(pBundle, i);
		TransThrusterCommands[i].Connect(pBundle, i + 3);

		// at start, make sure lines are set to 0;
		DiscOutPort temp;
		temp.Connect(pBundle, i);
		temp.ResetLine();
		temp.Connect(pBundle, i + 3);
		temp.ResetLine();
	}
	RotThrusterCommands[3].Connect(pBundle, 6);// SERC RCS thrusters

	pBundle = bundleManager->CreateBundle("RMS_EE", 16);
	RMSGrapple.Connect(pBundle, 0);
	RMSRelease.Connect(pBundle, 1);
	RMSRateHold.Connect(pBundle, 12);

	pBundle = bundleManager->CreateBundle("RMS_HC_INPUT", 16);
	for (int i = 0; i < 3; i++) {
		RMS_RHCInput[i].Connect(pBundle, i);
		RMS_THCInput[i].Connect(pBundle, i + 3);
	}



	pBundle = bundleManager->CreateBundle("RMS_MODE", 16);
	RMSCoarseRateIn.Connect(pBundle, 12);
	RMSCoarseRateOut.Connect(pBundle, 12);

	pBundle = bundleManager->CreateBundle("RMS_SINGLE_JOINT", 16);
	RMSDrivePlus.Connect(pBundle, 8);
	RMSDriveMinus.Connect(pBundle, 9);

	pBundle = bundleManager->CreateBundle( "C3_LIMITS_SSMEPB", 6 );
	for (int i = 0; i < 3; i++) SSMEPBAnalog[i].Connect( pBundle, i + 3 );

	pBundle = bundleManager->CreateBundle("ET_LOX_SENSORS", 16);
	LO2LowLevelSensor[0].Connect(pBundle, 0);
	LO2LowLevelSensor[1].Connect(pBundle, 1);
	LO2LowLevelSensor[2].Connect(pBundle, 2);
	LO2LowLevelSensor[3].Connect(pBundle, 3);

	// ports for manual camera pan/tilt (inside camera vc position)
	pBundle = bundleManager->CreateBundle( "CameraManControl", 16 );
	PLBCamPanLeft_Man.Connect( pBundle, 0 );
	PLBCamPanRight_Man.Connect( pBundle, 1 );
	PLBCamTiltUp_Man.Connect( pBundle, 2 );
	PLBCamTiltDown_Man.Connect( pBundle, 3 );

	pBundle = bundleManager->CreateBundle( "LANDING_GEAR", 16 );
	LandingGearArm.Connect( pBundle, 1 );
	LandingGearDown.Connect( pBundle, 3 );


	// simple shuttle bus connections
	pSimpleBus->ConnectTo( pSimpleGPC, 1 );
	pSimpleBus->ConnectTo( pSimpleGPC2, 2 );
	if (pSimpleGPC5 != NULL) pSimpleBus->ConnectTo( pSimpleGPC5, 5 );
	pSimpleBus->ConnectTo( pEIU[0], 17 );
	pSimpleBus->ConnectTo( pEIU[1], 23 );
	pSimpleBus->ConnectTo( pEIU[2], 24 );
	pSimpleBus->ConnectTo( pHUD[0], 6 );
	pSimpleBus->ConnectTo( pHUD[1], 9 );
	pSimpleBus->ConnectTo( pSimpleMDM_FF1, 25 );
	pSimpleBus->ConnectTo( pSimpleMDM_FF2, 26 );
	pSimpleBus->ConnectTo( pSimpleMDM_FF3, 27 );
	pSimpleBus->ConnectTo( pSimpleMDM_FF4, 28 );
	pSimpleBus->ConnectTo( pSimpleMDM_FA1, 19 );
	pSimpleBus->ConnectTo( pSimpleMDM_FA2, 20 );
	pSimpleBus->ConnectTo( pSimpleMDM_FA3, 21 );
	pSimpleBus->ConnectTo( pSimpleMDM_FA4, 22 );
	pSimpleBus->ConnectTo( pSimpleMDM_PF1, 29 );
	pSimpleBus->ConnectTo( pSimpleMDM_PF2, 30 );
	pSimpleBus->ConnectTo( pSimpleMDM_OF1, 10 );
	pSimpleBus->ConnectTo( pSimpleMDM_OF2, 11 );
	pSimpleBus->ConnectTo( pSimpleMDM_OF3, 12 );
	pSimpleBus->ConnectTo( pSimpleMDM_OF4, 13 );
	pSimpleBus->ConnectTo( pSimpleMDM_OA1, 14 );
	pSimpleBus->ConnectTo( pSimpleMDM_OA2, 15 );
	pSimpleBus->ConnectTo( pSimpleMDM_OA3, 16 );
	return;
}

void Atlantis::SetGMTLO( double GMTLO )
{
	pRSLS->SetGMTLO( GMTLO );
	if (pChecklist) pChecklist->setLaunchMJD( GMTLO );
	return;
}

void Atlantis::SetGMTLOSetCommandFlag( bool val )
{
	pRSLS->SetGMTLOSetCommandFlag( val );
	return;
}

void Atlantis::SetLPSCountdownHoldFlag( bool val )
{
	pRSLS->SetLPSCountdownHoldFlag( val );
	return;
}

void Atlantis::SetLPSGoForAutoSequenceStartFlag( bool val )
{
	pRSLS->SetLPSGoForAutoSequenceStartFlag( val );
	return;
}

void Atlantis::SetLPSGoForEngineStartFlag( bool val )
{
	pRSLS->SetLPSGoForEngineStartFlag( val );
	return;
}

void Atlantis::SetResumeCountCommandFlag( bool val )
{
	pRSLS->SetResumeCountCommandFlag( val );
	return;
}

bool Atlantis::GetRSCountdownHoldFlag( void ) const
{
	return pRSLS->GetRSCountdownHoldFlag();
}

bool Atlantis::GetLaunchSequenceAbortFlag( void ) const
{
	return pRSLS->GetLaunchSequenceAbortFlag();
}

void Atlantis::PSN4( void )
{
	pEIU[0]->command(0xBC00);
	pEIU[1]->command(0xBC00);
	pEIU[2]->command(0xBC00);
}

void Atlantis::SetSSMEActPos( int num, double Ppos, double Ypos )
{
	if (pSimpleGPC5 && pSimpleGPC5->CanCommandFlight())
		static_cast<dps::MPS_ATVC_CMD_SOP*>(pSimpleGPC5->FindSoftware("MPS_ATVC_CMD_SOP"))->SetSSMEActPos( num, Ppos, Ypos );
	else pMPS_ATVC_CMD_SOP->SetSSMEActPos( num, Ppos, Ypos );
	return;
}

unsigned int Atlantis::GetHoldFlags( void ) const
{
	return pRSLS->GetHoldFlags();
}

double Atlantis::GetHydSysPress( int sys ) const
{
	assert( (sys >= 1) && (sys <= 3) && "Atlantis::GetHydSysPress" );
	return pAPU[sys - 1]->GetHydraulicPressure();
}

int Atlantis::GetHeTankPress(int sys) const
{
	assert((sys >= 0) && (sys <= 3) && "Atlantis::GetHeTankPress");
	if (sys == 0) return pHePneu->GetTankPress();
	return pHeEng[sys - 1]->GetTankPress();
}

int Atlantis::GetHeRegPress(int sys) const
{
	assert((sys >= 0) && (sys <= 3) && "Atlantis::GetHeRegPress");
	if (sys == 0) return pHePneu->GetRegPress();
	return pHeEng[sys - 1]->GetRegPress();
}

void Atlantis::HeFillTank(int sys, double mass)
{
	assert((sys >= 0) && (sys <= 3) && "Atlantis::HeFillTank");
	if (sys == 0) pHePneu->FillTank(mass);
	else pHeEng[sys - 1]->FillTank(mass);
}

PROPELLANT_HANDLE Atlantis::GetLH2Tank(void) const
{
	return phLH2dump;
}

PROPELLANT_HANDLE Atlantis::GetLOXTank(void) const
{
	return phLOXdump;
}

double Atlantis::GetLOXManifPress(void) const
{
	return pMPS->GetLOXManifPress();
}

double Atlantis::GetLH2ManifPress(void) const
{
	return pMPS->GetLH2ManifPress();
}

void Atlantis::UpdateOrbiterTexture( const std::string& strTextureName )
{
	if ((!hDevOrbiterMesh) || (!hDevOrbiterVCExternalMesh) || (!hDevVerticalTailMesh)) return;// no mesh handle
	if (hOVTexture == NULL) hOVTexture = oapiLoadTexture( strTextureName.c_str() );
	if (hOVTexture == NULL) throw std::exception( "Could not load Orbiter texture" );
	else
	{
		oapiSetTexture( hDevOrbiterMesh, TEX_SSV_OV_OV104_5THMOD, hOVTexture );
		oapiSetTexture( hDevVerticalTailMesh, 1, hOVTexture );
		oapiSetTexture( hDevOrbiterVCExternalMesh, TEX_SSV_OV_OV104_5THMOD_VCEXT, hOVTexture );
	}
	return;
}

void Atlantis::UpdateLOMSPodTexture( const std::string& strTextureName )
{
	if (!hDevOrbiterMesh) return;// no mesh handle
	if (hLOMSTexture == NULL) hLOMSTexture = oapiLoadTexture( strTextureName.c_str() );
	if (hLOMSTexture == NULL) throw std::exception( "Could not load LOMSPod texture" );
	else oapiSetTexture( hDevOrbiterMesh, TEX_SSV_OV_OMSPOD_7THMOD, hLOMSTexture );
	return;
}

void Atlantis::UpdateROMSPodTexture( const std::string& strTextureName )
{
	if (!hDevOrbiterMesh) return;// no mesh handle
	if (hROMSTexture == NULL) hROMSTexture = oapiLoadTexture( strTextureName.c_str() );
	if (hROMSTexture == NULL) throw std::exception( "Could not load ROMSPod texture" );
	else oapiSetTexture( hDevOrbiterMesh, TEX_SSV_OV_OMSPOD_7THMODA, hROMSTexture );
	return;
}

void Atlantis::UpdateAftBulkheadTexture( const std::string& ov )
{
	if (!hDevOrbiterMesh) return;// no mesh handle
	if (ov == "Columbia")
	{
		// starboard flag
		if (hAftBulkheadTexture == NULL) hAftBulkheadTexture = oapiLoadTexture( TEXTURENAME_AFTBULKHEAD_FLAGSTARBOARD );
		if (hAftBulkheadTexture == NULL) throw std::exception( "Could not load TEXTURENAME_AFTBULKHEAD_FLAGSTARBOARD texture" );
		else oapiSetTexture( hDevOrbiterMesh, TEX_SSV_OV_PLB_AFTBULKHEAD_FLAGPORT, hAftBulkheadTexture );
	}
	else if (ov == "Challenger")
	{
		// no flag
		if (hAftBulkheadTexture == NULL) hAftBulkheadTexture = oapiLoadTexture( TEXTURENAME_AFTBULKHEAD_FLAGNONE );
		if (hAftBulkheadTexture == NULL) throw std::exception( "Could not load TEXTURENAME_AFTBULKHEAD_FLAGNONE texture" );
		else oapiSetTexture( hDevOrbiterMesh, TEX_SSV_OV_PLB_AFTBULKHEAD_FLAGPORT, hAftBulkheadTexture );
	}
	return;
}

XRSound* Atlantis::GetSound( void ) const
{
	return pXRSound;
}

void Atlantis::SetupSound( void )
{
	// load XRSound
	pXRSound = XRSound::CreateInstance( this );

	// disable default sounds
	pXRSound->SetDefaultSoundEnabled( XRSound::AudioGreeting, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::MainEngines, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::RetroEngines, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::HoverEngines, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::SwitchOn, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::SwitchOff, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::CustomEngines, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::AFPitch, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::AFOn, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::AFOff, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::Touchdown, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::OneHundredKnots, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::Liftoff, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::WarningGearIsUp, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::YouAreClearedToLand, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::Docking, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::DockingCallout, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::Undocking, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::UndockingCallout, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::Wheekbrakes, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::DockingRadarBeep, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::AutopilotOn, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::AutopilotOff, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::SubsonicCallout, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::RCSAttackPlusX, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::RCSAttackPlusY, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::RCSAttackPlusZ, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::RCSAttackMinusX, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::RCSAttackMinusY, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::RCSAttackMinusZ, false );

	pXRSound->SetDefaultSoundEnabled( XRSound::RadioATCGroup, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::CabinAmbienceGroup, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::MachCalloutsGroup, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::AltitudeCalloutsGroup, false );
	pXRSound->SetDefaultSoundEnabled( XRSound::DockingDistanceCalloutsGroup, false );

	// replace default sounds
	pXRSound->LoadWav( XRSound::AirConditioning, AIR_CONDITIONING_SOUND_FILE, XRSound::PlaybackType::InternalOnly );

	// define custom sounds
	// RCS
	pXRSound->LoadWav( PRCS_SOUND, PRCS_SOUND_FILE, XRSound::PlaybackType::BothViewMedium );
	pXRSound->LoadWav( VRCS_SOUND, VRCS_SOUND_FILE, XRSound::PlaybackType::BothViewMedium );

	// SSME
	pXRSound->LoadWav( SSME_START, SSME_START_FILE, XRSound::PlaybackType::BothViewFar );
	pXRSound->LoadWav( SSME_RUNNING, SSME_RUNNING_FILE, XRSound::PlaybackType::BothViewFar );
	pXRSound->LoadWav( SSME_SHUTDOWN, SSME_SHUTDOWN_FILE, XRSound::PlaybackType::BothViewFar );

	// APU
	pXRSound->LoadWav( APU_1_START, APU_START_FILE, XRSound::PlaybackType::BothViewMedium );
	pXRSound->LoadWav( APU_2_START, APU_START_FILE, XRSound::PlaybackType::BothViewMedium );
	pXRSound->LoadWav( APU_3_START, APU_START_FILE, XRSound::PlaybackType::BothViewMedium );
	pXRSound->LoadWav( APU_1_RUNNING, APU_RUNNING_FILE, XRSound::PlaybackType::BothViewMedium );
	pXRSound->LoadWav( APU_2_RUNNING, APU_RUNNING_FILE, XRSound::PlaybackType::BothViewMedium );
	pXRSound->LoadWav( APU_3_RUNNING, APU_RUNNING_FILE, XRSound::PlaybackType::BothViewMedium );
	pXRSound->LoadWav( APU_1_SHUTDOWN, APU_SHUTDOWN_FILE, XRSound::PlaybackType::BothViewMedium );
	pXRSound->LoadWav( APU_2_SHUTDOWN, APU_SHUTDOWN_FILE, XRSound::PlaybackType::BothViewMedium );
	pXRSound->LoadWav( APU_3_SHUTDOWN, APU_SHUTDOWN_FILE, XRSound::PlaybackType::BothViewMedium );
	pXRSound->LoadWav( APU_1_BANG, APU_BANG_FILE, XRSound::PlaybackType::Wind );// outside only
	pXRSound->LoadWav( APU_2_BANG, APU_BANG_FILE, XRSound::PlaybackType::Wind );
	pXRSound->LoadWav( APU_3_BANG, APU_BANG_FILE, XRSound::PlaybackType::Wind );

	// VC
	pXRSound->LoadWav( SWITCH_GUARD_SOUND, SWITCH_GUARD_FILE, XRSound::PlaybackType::InternalOnly );
	pXRSound->LoadWav( SWITCH_THROW_SOUND, SWITCH_THROW_FILE, XRSound::PlaybackType::InternalOnly );
	pXRSound->LoadWav( KEY_PRESS_SOUND, KEY_PRESS_FILE, XRSound::PlaybackType::InternalOnly );

	pXRSound->LoadWav( TB_OFF_SOUND, TB_OFF_FILE, XRSound::PlaybackType::InternalOnly );
	pXRSound->LoadWav( TB_ON_SOUND, TB_ON_FILE, XRSound::PlaybackType::InternalOnly );

	pXRSound->LoadWav( CW_TONE_SOUND, CW_TONE_FILE, XRSound::PlaybackType::Radio );// play outside as it is "critical"
	pXRSound->LoadWav( CW_TONE_RMS_SOUND, CW_TONE_FILE, XRSound::PlaybackType::Radio );// play outside as it is "critical"
	pXRSound->LoadWav( SM_TONE_SOUND, SM_TONE_FILE, XRSound::PlaybackType::Radio );// play outside as it is "critical"

	pXRSound->LoadWav( CB_SOUND, CB_FILE, XRSound::PlaybackType::InternalOnly );
	pXRSound->LoadWav( ROTATION_SWITCH_SOUND, ROTATION_SWITCH_FILE, XRSound::PlaybackType::InternalOnly );
	return;
}

ANIMATIONCOMPONENT_HANDLE Atlantis::AddManagedAnimationComponent(UINT anim, double state0, double state1,
	MGROUP_TRANSFORM *trans, ANIMATIONCOMPONENT_HANDLE parent)
{
	vpAnimations.push_back(trans);
	return AddAnimationComponent(anim, state0, state1, trans, parent);
}

void Atlantis::SetOMSThrustLevel( unsigned short usEng, double level )
{
	assert( (usEng < 2) && "Atlantis::OMSEngControl.usEng" );
	assert( (level >= 0.0) && (level <= 1.0) && "Atlantis::OMSEngControl.level" );

	SetThrusterLevel( th_oms[usEng], level );
	return;
}

double Atlantis::GetOMSThrustLevel( unsigned short usEng ) const
{
	assert( (usEng < 2) && "Atlantis::GetOMSThrustLevel.usEng" );
	return (th_oms[usEng] != NULL) ? GetThrusterLevel( th_oms[usEng] ) : 0.0;
}

void Atlantis::ETPressurization(double GOXmass, double GH2mass)
{
	ET* et = GetTankInterface();

	if (et != NULL) et->PressurantFlow(GOXmass, GH2mass);
	return;
}

void Atlantis::UpdateMPSManifold(void)
{
	ET* et = GetTankInterface();

	if (et == NULL) return;

	double LH2deltamass = (LOXmass + LH2mass - GetPropellantMass(ph_mps)) / 7.032;
	double LOXdeltamass = LH2deltamass * 6.032;

	LOXmass -= LOXdeltamass;
	LH2mass -= LH2deltamass;

	et->PropellantFlow(LOXdeltamass, LH2deltamass);

	LOXmass += LOXdeltamass;
	if (LOXmass < 1) LOXmass = 0;// so it doesn't last forever
	LH2mass += LH2deltamass;
	if (LH2mass < 1) LH2mass = 0;// so it doesn't last forever

	SetPropellantMass(ph_mps, LOXmass + LH2mass);

	// HACK no clue... using 65-80% LOX mass
	double lvl = 100 * LOXmass / MPS_MANIFOLD_MASS_LOX;
	LO2LowLevelSensor[0].SetValue(lvl);
	LO2LowLevelSensor[1].SetValue(lvl);
	LO2LowLevelSensor[2].SetValue(lvl);
	LO2LowLevelSensor[3].SetValue(lvl);
	return;
}

void Atlantis::UpdateRMSControl( void )
{
	// the RMS is operated from the aft station of the RMS: the hand controllers and the keys are for the RMS when the view is there, and
	// for the RCS everywhere else (Ctrl+A inverts it, until the station is changed)
	const bool focused = oapiCameraInternal() && (oapiGetFocusObject() == GetHandle());
	const bool inStation = (pRMS != NULL) && focused && (VCMode == VC_RMSSTATION);
	// in an external view nobody sits in a station: the last one counts (VCMode stays as it was), so the hand controllers go to the arm if the last place was the
	// aft station of the RMS and to the RCS otherwise; Ctrl+A gives the other one, in the external view too
	const bool external = (pRMS != NULL) && !oapiCameraInternal() && (oapiGetFocusObject() == GetHandle()) && (VCMode == VC_RMSSTATION);
	if (VCMode != RMSControlStation)
	{
		const bool changed = (RMSControlStation != -1);
		RMSControlStation = VCMode;
		RMSControlOverride = false;
		if (changed && focused && pRMS) DisplayCameraLabel( inStation ? TEXT_RMSCONTROL : TEXT_RCSCONTROL );
	}
	ControlRMS = RMSMath::ControlsRMS( pRMS != NULL, inStation || external, RMSControlOverride );
	// the user is told whenever the hand controllers change between the arm and the RCS (also from an external view)
	const int shown = ControlRMS ? 1 : 0;
	if (pRMS && (oapiGetFocusObject() == GetHandle()))
	{
		if (RMSControlShown != shown) DisplayCameraLabel( ControlRMS ? TEXT_RMSCONTROL : TEXT_RCSCONTROL );
		RMSControlShown = shown;
	}
}

void Atlantis::ResetVCMove( void )
{
	vcMoveOfs = _V( 0.0, 0.0, 0.0 );
	for (int i = 0; i < 6; i++) vcMoveKey[i] = false;
	if (vcAppliedOfs.x != 0.0 || vcAppliedOfs.y != 0.0 || vcAppliedOfs.z != 0.0)
	{
		vcAppliedOfs = _V( 0.0, 0.0, 0.0 );
		if (oapiCameraInternal()) SetCameraOffset( orbiter_ofs + vcBaseOfs );
	}
}

void Atlantis::UpdateVCMove( double dt )
{
	if (!vcFreeMove) return;
	if (!oapiCameraInternal() || (oapiGetFocusObject() != GetHandle()) || !freemove::StationAllowsMove( VCMode, VC_DOCKCAM, VC_LEECAM, VC_EXT_AL ))
	{
		// the view is not the one of a station (or another vessel has the focus): the mode ends
		vcFreeMove = false;
		ResetVCMove();
		return;
	}

	const double fwd = (vcMoveKey[0] ? 1.0 : 0.0) - (vcMoveKey[1] ? 1.0 : 0.0);
	const double right = (vcMoveKey[3] ? 1.0 : 0.0) - (vcMoveKey[2] ? 1.0 : 0.0);
	const double up = (vcMoveKey[4] ? 1.0 : 0.0) - (vcMoveKey[5] ? 1.0 : 0.0);
	bool changed = false;
	if ((fwd != 0.0) || (right != 0.0) || (up != 0.0))
	{
		// the direction of the view, in the frame of the vessel
		VECTOR3 gdir;
		oapiCameraGlobalDir( &gdir );
		MATRIX3 R;
		GetRotationMatrix( R );
		const VECTOR3 ldir = tmul( R, gdir );
		const VECTOR3 forward = freemove::HorizontalForward( ldir, _V( 0.0, 0.0, 1.0 ) );
		vcMoveOfs = freemove::Move( vcMoveOfs, fwd, right, up, forward, oapiGetSysStep(), (VCMode == VC_MIDDECK) || (VCMode == VC_STBDSTATION) );// real time: the head also moves with a high time acceleration
		changed = true;
	}
	if (changed || (vcAppliedOfs.x != vcMoveOfs.x) || (vcAppliedOfs.y != vcMoveOfs.y) || (vcAppliedOfs.z != vcMoveOfs.z))
	{
		vcAppliedOfs = vcMoveOfs;
		SetCameraOffset( orbiter_ofs + vcBaseOfs + vcMoveOfs );
	}
}

void Atlantis::SetPanelLighting( int channel, double scale )
{
	vc::PanelGroup<Atlantis>* groups[] = {pgForward, pgLeft, pgCenter, pgRight, pgOverhead, pgOverheadAft, pgAftPort, pgAft, pgAftStbd};
	for (vc::PanelGroup<Atlantis>* pg : groups)
	{
		if (pg == NULL) continue;
		pg->ForEachPanel( [channel, scale]( vc::BasicPanel<Atlantis>* panel )
		{
			vc::AtlantisPanel* ap = dynamic_cast<vc::AtlantisPanel*>(panel);
			if ((ap != NULL) && (ap->GetLightingChannel() == channel)) ap->SetGlow( scale );
		} );
	}
}

void Atlantis::SetVCRotationRange( double left, double right, double up, double down )
{
	SetCameraRotationRange( (std::max)( left, 2.0 * PI ), (std::max)( right, 2.0 * PI ), (std::max)( up, 100.0 * RAD ), (std::max)( down, 90.0 * RAD ) );
}

void Atlantis::SetCabinBrightness( double scale, double middeckScale )
{
	if ((fabs( scale - cabinBrightness ) < 0.005) && (fabs( middeckScale - cabinBrightnessMiddeck ) < 0.005) && !cabinBrightnessDirty) return;
	cabinBrightness = scale;
	cabinBrightnessMiddeck = middeckScale;
	if (Get_vis() == 0) return;
	cabinBrightnessDirty = false;

	const UINT meshes[2] = {mesh_vc, mesh_middeck};
	std::vector<std::array<float, 6>>* bases[2] = {&cabinBaseVC, &cabinBaseMiddeck};
	for (int m = 0; m < 2; m++)
	{
		DEVMESHHANDLE hDev = GetDevMesh( Get_vis(), meshes[m] );
		if (hDev == NULL) continue;
		for (DWORD i = 0; i < 512; i++)
		{
			MATERIAL mat;
			if (oapiMeshMaterial( hDev, i, &mat ) != 0) break;
			if (bases[m]->size() <= i)
			{
				bases[m]->resize( i + 1 );
				(*bases[m])[i] = {mat.ambient.r, mat.ambient.g, mat.ambient.b, mat.emissive.r, mat.emissive.g, mat.emissive.b};
			}
			const std::array<float, 6>& b = (*bases[m])[i];
			const float s = static_cast<float>((m == 0) ? scale : middeckScale);
			mat.ambient.r = b[0] * s;
			mat.ambient.g = b[1] * s;
			mat.ambient.b = b[2] * s;
			mat.emissive.r = b[3] * s;
			mat.emissive.g = b[4] * s;
			mat.emissive.b = b[5] * s;
			oapiSetMaterial( hDev, i, &mat );
		}
	}
}

void Atlantis::SetConfigurationPMI( const VECTOR3& pmi )
{
	rcsSelections.clear();
	basePMI = pmi;
	appliedPMI = pmi;
	SetPMI( pmi );
}

void Atlantis::UpdateMassAndCoG( bool bUpdateAttachedVessels )
{
	std::vector<double> masses;
	std::vector<VECTOR3> positions;
	double stackMass = 0.0;// mass of ET & SRBs (if attached)
	double payloadMass = 0.0;// mass of attached payloads
	VECTOR3 payloadCoG = _V( 0.0, 0.0, 0.0 );

	double subsysMass = 0.0;// mass of subsystems
	VECTOR3 subsysCoG = _V( 0.0, 0.0, 0.0 );

	// the arm and the payload that it holds (options RMSCenterOfMass and RMSInertia)
	const bool rmsCoG = (pRMS != NULL) && options->RMSCenterOfMass();
	const bool rmsInertia = (pRMS != NULL) && options->RMSInertia();
	ATTACHMENTHANDLE ahRMS = rmsCoG ? pRMS->GetEEAttachment() : NULL;// the payload of the arm is handled with the arm
	massprops::Point rmsArm = {0.0, _V( 0.0, 0.0, 0.0 ), _V( 0.0, 0.0, 0.0 )};
	massprops::Point rmsArmStowed = rmsArm;
	massprops::Point rmsPayload = rmsArm;
	if (rmsCoG || rmsInertia) pRMS->GetMassPoints( rmsArm, rmsArmStowed, rmsPayload );
	const double rmsPayloadMass = rmsCoG ? rmsPayload.m : 0.0;// counted here, at the place that the arm gives it

	// get mass and c.g. of attached payloads
	//if (bUpdateAttachedVessels)
	//{
		DWORD attachmentCount = AttachmentCount( false );
		for (DWORD i = 0; i < attachmentCount; i++)
		{
			ATTACHMENTHANDLE ah = GetAttachmentHandle( false, i );
			if ((ah != ahET) && (ah != ahLeftSRB) && (ah != ahRightSRB) && (ah != ahRMS))
			{
				if (GetAttachmentStatus( ah ))
				{
					double mass;
					VECTOR3 CoG;
					mass = GetMassAndCoGOfAttachedObject( this, ah, CoG );
					CoG += currentCoG * 2.0;// corrected for current c.g. offset (still haven't figured out why it must by twice...)
					payloadMass += mass;
					payloadCoG += CoG * mass;

					if (bUpdateAttachedVessels)
					{
						oapiWriteLogV( "(SSV_OV) [INFO] Payload: %s Mass: %flbs CoG: Xo%+f Yo%+f Zo%+f", oapiGetVesselInterface( GetAttachmentStatus( ah ) )->GetName(), mass * KG2LBM, (24.239 - CoG.z) / IN2M, CoG.x / IN2M, (CoG.y + 10.5871) / IN2M );
					}
				}
			}
		}
		if ((payloadMass > 0.1) && (bUpdateAttachedVessels)) payloadCoG = payloadCoG / payloadMass;
		else payloadCoG = _V( 0.0, 0.0, 0.0 );
	//}

	// get mass and c.g. of subsystems
	subsysMass = psubsystems->GetTotalSubsystemMassCoG( subsysCoG, ORBITER_CG );

	// ET/SRB masses
	if (status <= STATE_STAGE2)
	{
		if (status <= STATE_STAGE1)
		{
			OBJHANDLE hLeftSRB = GetAttachmentStatus( ahLeftSRB );
			if (hLeftSRB) stackMass += oapiGetMass( hLeftSRB );
			OBJHANDLE hRightSRB = GetAttachmentStatus( ahRightSRB );
			if (hRightSRB) stackMass += oapiGetMass( hRightSRB );
		}
		OBJHANDLE hET = GetAttachmentStatus( ahET );
		if (hET) stackMass += oapiGetMass( hET );
	}

	// set empty mass
	SetEmptyMass( pMission->GetOrbiterMass() + subsysMass + pl_mass + payloadMass + rmsPayloadMass + stackMass );


	// calc overall c.g.
	double shuttleMass = GetMass();// as we add masses, subtract them from this parameter

	// attached payloads c.g.
	shuttleMass -= payloadMass;
	masses.push_back( payloadMass );
	positions.push_back( payloadCoG );

	// payload of the arm and the arm: the arm is part of the default c.g., so it is added as a displacement (its mass where it is, and minus its mass where it was)
	if (rmsCoG)
	{
		shuttleMass -= rmsPayloadMass;
		// The nominal stowed RMS correction has negative net mass after separation;
		// the current subsystem mass already excludes it.
		shuttleMass -= rmsArm.m + rmsArmStowed.m;
		masses.push_back( rmsPayloadMass );
		positions.push_back( rmsPayload.r );

		masses.push_back( rmsArm.m );
		positions.push_back( rmsArm.r );
		masses.push_back( rmsArmStowed.m );
		positions.push_back( rmsArmStowed.r );
	}

	// subsystems c.g.
	shuttleMass -= subsysMass;
	masses.push_back( subsysMass );
	positions.push_back( subsysCoG );

	// ET c.g.
	if (status <= STATE_STAGE2)
	{
		// density in kg/m^3 (calculated from ET tank mass/volume values in SCOM)
		const double LOX_DENSITY = 1138.43342579;
		const double LH2_DENSITY = 70.8014107928;
		const double TANK_RADIUS = 4.2;

		VESSEL* pTank = GetTankInterface();
		if (pTank)
		{
			double ETMass = pTank->GetEmptyMass();
			shuttleMass -= ETMass;
			masses.push_back( ETMass );
			positions.push_back( ET_EMPTY_CG );

			// approximate propellant tanks as cylinders where position of bottom of cylinder is known
			double prop = GetETPropellant_B();
			double LOXMass = LOX_MAX_PROPELLANT_MASS * (prop * 0.01);
			double LH2Mass = LH2_MAX_PROPELLANT_MASS * (prop * 0.01);
			double LOXHeight = LOXMass / (LOX_DENSITY * PI * TANK_RADIUS * TANK_RADIUS); // height of LOX in cylindrical tank
			double LH2Height = LH2Mass / (LH2_DENSITY * PI * TANK_RADIUS * TANK_RADIUS); // height of LH2 in cylindrical tank
			shuttleMass -= LOXMass;
			shuttleMass -= LH2Mass;
			masses.push_back( LOXMass );
			positions.push_back( ET_LOX_BASE + _V( 0.0, 0.0, LOXHeight * 0.5 ) );
			masses.push_back( LH2Mass );
			positions.push_back( ET_LH2_BASE + _V( 0.0, 0.0, LH2Height * 0.5 ) );
		}

		// SRBs c.g. (assume SRB CG doesn't change and SRBs are symmetric)
		if (status <= STATE_STAGE1)
		{
			VESSEL* pLSRB = GetSRBInterface( LEFT );
			if (pLSRB)
			{
				double SRBMass = pLSRB->GetEmptyMass() + (GetPropellantMass( ph_srb ) * 0.5);
				shuttleMass -= SRBMass;
				masses.push_back( SRBMass );
				positions.push_back( LSRB_CG );
			}

			VESSEL* pRSRB = GetSRBInterface( RIGHT );
			if (pRSRB)
			{
				double SRBMass = pRSRB->GetEmptyMass() + (GetPropellantMass( ph_srb ) * 0.5);
				shuttleMass -= SRBMass;
				masses.push_back( SRBMass );
				positions.push_back( RSRB_CG );
			}
		}
	}

	// OMS c.g.
	{
		double OMSmass = GetPropellantMass( ph_loms );
		shuttleMass -= OMSmass;
		masses.push_back( OMSmass );
		positions.push_back( LOMS_PROP_CG );

		OMSmass = GetPropellantMass( ph_roms );
		shuttleMass -= OMSmass;
		masses.push_back( OMSmass );
		positions.push_back( ROMS_PROP_CG );

		// TODO OMS Kit
	}

	// RCS c.g.
	{
		double RCSmass = GetPropellantMass( ph_frcs );
		shuttleMass -= RCSmass;
		masses.push_back( RCSmass );
		positions.push_back( FRCS_PROP_CG );

		RCSmass = GetPropellantMass( ph_lrcs );
		shuttleMass -= RCSmass;
		masses.push_back( RCSmass );
		positions.push_back( LRCS_PROP_CG );

		RCSmass = GetPropellantMass( ph_rrcs );
		shuttleMass -= RCSmass;
		masses.push_back( RCSmass );
		positions.push_back( RRCS_PROP_CG );
	}

	// remaining mass in "default" c.g.
	masses.push_back( shuttleMass );
	positions.push_back( ORBITER_CG );

	// calculate center of gravity (relative to center of Orbiter mesh)
	double totalMass = 0.0;
	VECTOR3 newCoG = _V( 0.0, 0.0, 0.0 );
	for (unsigned int i = 0; i < masses.size(); i++)
	{
		totalMass += masses[i];
		newCoG += positions[i] * masses[i];
	}
	newCoG = newCoG / totalMass;

	// moments of inertia with the arm and the payload that it holds
	if (length( basePMI ) > 0.0)
	{
		VECTOR3 newPMI = basePMI;
		if (rmsInertia)
		{
			const massprops::Point rmsPoints[3] = {rmsArm, rmsArmStowed, rmsPayload};
			if (rmsCoG)
			{
				// the vessel without the arm displaced and without its payload, and these added
				const double baseMass = totalMass - rmsPayload.m - rmsArm.m - rmsArmStowed.m;
				const VECTOR3 baseCoG = ((newCoG * totalMass) - (rmsPayload.r * rmsPayload.m) - (rmsArm.r * rmsArm.m) - (rmsArmStowed.r * rmsArmStowed.m)) / baseMass;
				VECTOR3 cog;
				double mass;
				newPMI = massprops::ComposePMI( basePMI, baseMass, baseCoG, rmsPoints, 3, cog, mass );
			}
			else
			{
				// the c.g. is not changed by the arm: the payload (already in the mass) and the arm displaced add inertia about it
				const double nominalMass = totalMass - rmsArm.m - rmsArmStowed.m;
				newPMI = (basePMI * (nominalMass / totalMass)) + massprops::AddedPMI( rmsPoints, 3, currentCoG, totalMass );
			}
		}
		if ((fabs( newPMI.x - appliedPMI.x ) > (0.002 * appliedPMI.x)) || (fabs( newPMI.y - appliedPMI.y ) > (0.002 * appliedPMI.y)) || (fabs( newPMI.z - appliedPMI.z ) > (0.002 * appliedPMI.z)))
		{
			VECTOR3 w0, w1, v0, v1;
			GetAngularVel( w0 );
			GetGlobalVel( v0 );
			SetPMI( newPMI );
			rcsSelections.clear();
			GetAngularVel( w1 );
			GetGlobalVel( v1 );
			if (flightlog::Writer* rl = RotLog())
				rl->Line( "PMI simt=%.2f acc=%.1f w0=%.5f,%.5f,%.5f w1=%.5f,%.5f,%.5f dv=%.6f old=%.2f,%.2f,%.2f new=%.2f,%.2f,%.2f", oapiGetSimTime(), oapiGetTimeAcceleration(),
					w0.x * DEG, w0.y * DEG, w0.z * DEG, w1.x * DEG, w1.y * DEG, w1.z * DEG, length( v1 - v0 ), appliedPMI.x, appliedPMI.y, appliedPMI.z, newPMI.x, newPMI.y, newPMI.z );
			appliedPMI = newPMI;
		}
	}

	if (length( newCoG - currentCoG ) > 0.1)// to avoid rounding errors during launch, only shift CG when magnitude of change is large enough
	{
		VECTOR3 CoGShift = newCoG - currentCoG;
		VECTOR3 w0, w1, v0, v1;
		const auto tStart = std::chrono::steady_clock::now();
		GetAngularVel( w0 );
		GetGlobalVel( v0 );
		const auto tShiftStart = std::chrono::steady_clock::now();
		ShiftCG( CoGShift );
		const auto tShiftEnd = std::chrono::steady_clock::now();
		GetAngularVel( w1 );
		GetGlobalVel( v1 );
		flightlog::Writer* rl = RotLog();
		if (rl)
			rl->Line( "COG simt=%.2f acc=%.1f mass_kg=%.3f w0=%.5f,%.5f,%.5f w1=%.5f,%.5f,%.5f dv=%.6f shift=%.3f,%.3f,%.3f old=%.3f,%.3f,%.3f new=%.3f,%.3f,%.3f", oapiGetSimTime(), oapiGetTimeAcceleration(), totalMass,
				w0.x * DEG, w0.y * DEG, w0.z * DEG, w1.x * DEG, w1.y * DEG, w1.z * DEG, length( v1 - v0 ), CoGShift.x, CoGShift.y, CoGShift.z, currentCoG.x, currentCoG.y, currentCoG.z, newCoG.x, newCoG.y, newCoG.z );
		currentCoG = newCoG;
		rcsSelections.clear();
		orbiter_ofs = -currentCoG;
		if (!rl) oapiWriteLogV( "(SSV_OV) [INFO] OV Mass: %flbs CoG: Xo%+f Yo%+f Zo%+f", totalMass * KG2LBM, (24.239 - newCoG.z) / IN2M, newCoG.x / IN2M, (newCoG.y + 10.5871) / IN2M );

		const auto tReport = std::chrono::steady_clock::now();
		DefineTouchdownPoints();
		const auto tTouch = std::chrono::steady_clock::now();

		// ShiftCG has already moved all thruster references, including their linked exhausts.
		const auto tRCS = tTouch;

		psubsystems->ShiftCG( -CoGShift );
		const auto tSub = std::chrono::steady_clock::now();

		if (hStackAirfoil) EditAirfoil( hStackAirfoil, 1, CoGShift, NULL, 0.0, 0.0, 0.0 );
		if (rl)
		{
			// wall time of the parts of the change of the c.g. (a freeze of the simulation when the arm moves would show here)
			const auto ms = []( std::chrono::steady_clock::time_point a, std::chrono::steady_clock::time_point b ) { return std::chrono::duration<double, std::milli>( b - a ).count(); };
			rl->Line( "COGTIME simt=%.2f ms: ShiftCG=%.2f bookkeeping=%.2f touchdown=%.2f rcs=%.2f subsystems=%.2f total=%.2f", oapiGetSimTime(), ms( tShiftStart, tShiftEnd ), ms( tStart, tShiftStart ) + ms( tShiftEnd, tReport ), ms( tReport, tTouch ), ms( tTouch, tRCS ), ms( tRCS, tSub ), ms( tStart, std::chrono::steady_clock::now() ) );
		}
		//if (hOVAirfoilV) EditAirfoil( hOVAirfoilV, 1, orbiter_ofs, NULL, 0.0, 0.0, 0.0 );
		//if (hOVAirfoilH) EditAirfoil( hOVAirfoilH, 1, orbiter_ofs, NULL, 0.0, 0.0, 0.0 );

		if (status <= STATE_STAGE2)
		{
			UpdateNullDirections();

			// update SSME light position
			SSMELight->SetPosition( _V( 0.0, SSME_REF[0].y, SSME_REF[1].z - 6.5 ) + orbiter_ofs );

			if (status <= STATE_STAGE1)
			{
				// update SRB lights positions
				SRBLight[0]->SetPosition( _V( LSRB_OFFSET.x, LSRB_OFFSET.y, LSRB_OFFSET.z - 41.22833 ) + orbiter_ofs );
				SRBLight[1]->SetPosition( _V( RSRB_OFFSET.x, RSRB_OFFSET.y, RSRB_OFFSET.z - 41.22833 ) + orbiter_ofs );
			}
		}
	}
	return;
}

void Atlantis::Twang(double timeFromEngineStart) const
{
	double twangParam = (6.5 - timeFromEngineStart) / 4.5;
	if (twangParam < 0 || twangParam > 1) return;
	double twangAngle = (1 - cos(twangParam * PI2))*2.0 / 184.0; //Approximately 2 feet of twang on top of a 184 foot stack
	double c = cos(twangAngle);
	double s = sin(twangAngle);
	SetAttachmentParams(ahHDP, POS_HDP - currentCoG, _V(0, -s, -c), _V(0.0, c, -s));
}

void Atlantis::CreateOMSEngines( const VECTOR3 &ofs )
{
	if (!bOMSDefined)
	{
		th_oms[0] = CreateThruster( ofs + L_OMS_REF, L_OMS_DIR, OMS_THRUST, ph_loms, OMS_ISP0, OMS_ISP1 );
		th_oms[1] = CreateThruster( ofs + R_OMS_REF, R_OMS_DIR, OMS_THRUST, ph_roms, OMS_ISP0, OMS_ISP1 );

		SURFHANDLE tex_oms = oapiRegisterExhaustTexture( "SSV\\OMSExhaust" );
		AddExhaust( th_oms[0], 0, 1.5, 1.55, tex_oms );
		AddExhaust( th_oms[1], 0, 1.5, 1.55, tex_oms );

		bOMSDefined = true;
	}
	return;
}

void Atlantis::CreateLights( void )
{
	// light for engines during launch
	//SSME light
	COLOUR4 col_diff_SSME = { 1.0, 1.0, 1.0, 0 };
	COLOUR4 col_zero_SSME = { 0, 0, 0, 0 };
	COLOUR4 col_ambient_SSME = { 0.5, 0.5, 0.5, 0 };
	//SRB light
	COLOUR4 col_diff_SRB = { 1.0, 0.733f, 0.196f, 0 };
	COLOUR4 col_zero_SRB = { 0, 0, 0, 0 };
	COLOUR4 col_ambient_SRB = { 0.5, 0.5, 0.5, 0 };
	SRBLight[0] = AddPointLight( _V( LSRB_OFFSET.x, LSRB_OFFSET.y, LSRB_OFFSET.z - 41.22833 ) + orbiter_ofs, 300.0, 0.8, 0.01, 0.0001, col_diff_SRB, col_zero_SRB, col_ambient_SRB);
	SRBLight[1] = AddPointLight( _V( RSRB_OFFSET.x, RSRB_OFFSET.y, RSRB_OFFSET.z - 41.22833 ) + orbiter_ofs, 300.0, 0.8, 0.01, 0.0001, col_diff_SRB, col_zero_SRB, col_ambient_SRB);
	SSMELight = AddPointLight( _V( 0.0, SSME_REF[0].y, SSME_REF[1].z - 6.5 ) + orbiter_ofs, 100.0, 1.0, 0.05, 0.0005, col_diff_SSME, col_zero_SSME, col_ambient_SSME);
	return;
}

void Atlantis::AddSRBExhaust( bool smoke )
{
	static PARTICLESTREAMSPEC srb_contrail = {
		0, 1.0, 20.0, 50.0, 0.1, 10.0, 10.0, 0.5, PARTICLESTREAMSPEC::DIFFUSE,
		PARTICLESTREAMSPEC::LVL_PSQRT, 0, 1,
		PARTICLESTREAMSPEC::ATM_PLOG, 1e-6, 1,
	};
	static PARTICLESTREAMSPEC srb_exhaust = {
		0, 1.2, 20.0, 50.0, 0.05, 1.0, 12.0, 0.5, PARTICLESTREAMSPEC::EMISSIVE,
		PARTICLESTREAMSPEC::LVL_PSQRT, 0, 1,
		PARTICLESTREAMSPEC::ATM_PLOG, 1e-6, 1,
	};
	static PARTICLESTREAMSPEC srb_slag1 = {
		0, 0.1, SLAG1_RATE, 50.0, SLAG_SPREAD, 4, 0, 0.1, PARTICLESTREAMSPEC::EMISSIVE,
		PARTICLESTREAMSPEC::LVL_FLAT, 1, 1,
		PARTICLESTREAMSPEC::ATM_FLAT, 1, 1
	};
	static PARTICLESTREAMSPEC srb_slag2 = {
		0, 0.05, SLAG2_RATE, 50.0, SLAG_SPREAD, 3, 0, 0.1, PARTICLESTREAMSPEC::EMISSIVE,
		PARTICLESTREAMSPEC::LVL_FLAT, 1, 1,
		PARTICLESTREAMSPEC::ATM_FLAT, 1, 1
	};
	static PARTICLESTREAMSPEC srb_slag3 = {
		0, 0.01, SLAG3_RATE, 50.0, SLAG_SPREAD, 3, 0, 0.1, PARTICLESTREAMSPEC::EMISSIVE,
		PARTICLESTREAMSPEC::LVL_FLAT, 1, 1,
		PARTICLESTREAMSPEC::ATM_FLAT, 1, 1
	};

	// delete existing
	if (pshSRBSmoke[0]) DelExhaustStream( pshSRBSmoke[0] );
	if (pshSRBSmoke[1]) DelExhaustStream( pshSRBSmoke[1] );

	if (pshSRBFlame[0]) DelExhaustStream( pshSRBFlame[0] );
	if (pshSRBFlame[1]) DelExhaustStream( pshSRBFlame[1] );

	for (int i = 0; i < 2; i++)
	{
		if (pshSlag1[i]) DelExhaustStream( pshSlag1[i] );
		if (pshSlag2[i]) DelExhaustStream( pshSlag2[i] );
		if (pshSlag3[i]) DelExhaustStream( pshSlag3[i] );
	}

	// add new
	SURFHANDLE tex = oapiRegisterExhaustTexture( "Exhaust2" );
	AddExhaust( th_srb[0], 16.0, 3.0, 3.0, tex );
	AddExhaust( th_srb[1], 16.0, 3.0, 3.0, tex );

	if (smoke)
	{
		srb_contrail.tex = oapiRegisterParticleTexture( "SSV\\SRB\\SRB_contrail" );
		pshSRBSmoke[0] = AddExhaustStream( th_srb[0], &srb_contrail );
		pshSRBSmoke[1] = AddExhaustStream( th_srb[1], &srb_contrail );
	}

	srb_exhaust.tex = oapiRegisterParticleTexture( "SSV\\SRB\\SRB_exhaust" );
	pshSRBFlame[0] = AddExhaustStream( th_srb[0], &srb_exhaust );
	pshSRBFlame[1] = AddExhaustStream( th_srb[1], &srb_exhaust );

	// Add slag effect streams
	for (int i = 0; i < 2; i++)
	{
		pshSlag1[i] = AddExhaustStream(th_srb[i], &srb_slag1);
		pshSlag2[i] = AddExhaustStream(th_srb[i], &srb_slag2);
		pshSlag3[i] = AddExhaustStream(th_srb[i], &srb_slag3);
	}
	return;
}

void Atlantis::SetSSMEMesh( unsigned short ID, MESHHANDLE hMesh )
{
	assert( (ID < 3) && "Atlantis::SetSSMEMesh.ID" );
	hSSMEMesh[ID] = hMesh;
	return;
}

gcCore* Atlantis::D3D9( void ) const
{
	return pD3D9;
}

UINT Atlantis::OVmesh( void ) const
{
	return mesh_orbiter;
}

bool Atlantis::DcPowerAvailable( void ) const
{
	return (pPowerSystem == NULL) || pPowerSystem->AnyDcBusPowered();
}

bool Atlantis::MtuPowered( void ) const
{
	return (pPowerSystem == NULL) || pPowerSystem->MtuPowered();
}

dps::MasterTimingUnit* Atlantis::MTU( void ) const
{
	return pMTU;
}

T0UmbilicalReference* Atlantis::T0UmbRef( void ) const
{
	return pT0UmbRef;
}

APU* Atlantis::GetAPU( int apu ) const
{
	assert( (apu >= 1) && (apu <= 3) && "Atlantis::GetAPU.apu" );
	return pAPU[apu - 1];
}

WSB* Atlantis::GetWSB( int system ) const
{
	if ((system < 1) || (system > 3)) return NULL;
	char name[8];
	sprintf_s( name, sizeof( name ), "WSB%d", system );
	return dynamic_cast<WSB*>(psubsystems->GetSubsystemByName( name ));
}

MPM_Base* Atlantis::GetPortMPM( void ) const
{
	return pRMS;
}

MPM_Base* Atlantis::GetStarboardMPM( void ) const
{
	return pPLMPM;
}

VideoControlUnit* Atlantis::GetVCU( void ) const
{
	return pVCU;
}

ATTACHMENTHANDLE Atlantis::GetHDP( void ) const
{
	return ahHDP;
}

VISHANDLE Atlantis::Get_vis( void ) const
{
	return vis;
}

DEVMESHHANDLE Atlantis::GetOVDevMesh( void ) const
{
	return hDevOrbiterMesh;
}

int Atlantis::Get_status( void ) const
{
	return status;
}

int Atlantis::GetVCMode( void ) const
{
	return VCMode;
}

AtlantisSubsystemDirector* Atlantis::SubsystemDirector( void ) const
{
	return psubsystems;
}

void Atlantis::CreateSubsystems( void )
{
	psubsystems->AddSubsystem( pHeEng[0] = new mps::HeSysEng( psubsystems, "HeEng_C", 1 ) );
	psubsystems->AddSubsystem( pHeEng[1] = new mps::HeSysEng( psubsystems, "HeEng_L", 2 ) );
	psubsystems->AddSubsystem( pHeEng[2] = new mps::HeSysEng( psubsystems, "HeEng_R", 3 ) );
	psubsystems->AddSubsystem( pHePneu = new mps::HeSysPneu( psubsystems, "HePneu" ) );

	psubsystems->AddSubsystem( pMPS = new mps::MPS( psubsystems, pHePneu ) );

	mps::SSME* pSSME[3];
	psubsystems->AddSubsystem( pSSME[0] = new mps::SSME_BLOCK_II( psubsystems, "SSME1", 1, 2, "AD08", pHeEng[0] ) );
	psubsystems->AddSubsystem( pSSME[1] = new mps::SSME_BLOCK_II( psubsystems, "SSME2", 2, 2, "AD08", pHeEng[1] ) );
	psubsystems->AddSubsystem( pSSME[2] = new mps::SSME_BLOCK_II( psubsystems, "SSME3", 3, 2, "AD08", pHeEng[2] ) );

	psubsystems->AddSubsystem( new MPC1( psubsystems, pMission->HasExtALODSKit() ) );
	psubsystems->AddSubsystem( new MPC2( psubsystems, pMission->HasExtALODSKit() ) );
	psubsystems->AddSubsystem( new MPC3( psubsystems, pMission->HasExtALODSKit() ) );

	psubsystems->AddSubsystem( new FMC1( psubsystems ) );
	psubsystems->AddSubsystem( new FMC2( psubsystems ) );
	psubsystems->AddSubsystem( new FMC3( psubsystems ) );
	psubsystems->AddSubsystem( new MMC1( psubsystems ) );
	psubsystems->AddSubsystem( new MMC2( psubsystems ) );
	psubsystems->AddSubsystem( new MMC3( psubsystems ) );
	psubsystems->AddSubsystem( new MMC4( psubsystems ) );
	psubsystems->AddSubsystem( new AMC1( psubsystems ) );
	psubsystems->AddSubsystem( new AMC2( psubsystems ) );
	psubsystems->AddSubsystem( new AMC3( psubsystems ) );

	psubsystems->AddSubsystem( pEIU[0] = new mps::EIU( psubsystems, "EIU1", 1, pSSME[0] ) );
	psubsystems->AddSubsystem( pEIU[1] = new mps::EIU( psubsystems, "EIU2", 2, pSSME[1] ) );
	psubsystems->AddSubsystem( pEIU[2] = new mps::EIU( psubsystems, "EIU3", 3, pSSME[2] ) );

	psubsystems->AddSubsystem( pMTU = new dps::MasterTimingUnit( psubsystems ));

	psubsystems->AddSubsystem( pIDP[0] = new dps::IDP( psubsystems, "IDP1", 1 ) );
	psubsystems->AddSubsystem( pIDP[1] = new dps::IDP( psubsystems, "IDP2", 2 ) );
	psubsystems->AddSubsystem( pIDP[2] = new dps::IDP( psubsystems, "IDP3", 3 ) );
	psubsystems->AddSubsystem( pIDP[3] = new dps::IDP( psubsystems, "IDP4", 4 ) );

	psubsystems->AddSubsystem( new dps::ADC( psubsystems, "ADC1A" ) );
	psubsystems->AddSubsystem( new dps::ADC( psubsystems, "ADC1B" ) );
	psubsystems->AddSubsystem( new dps::ADC( psubsystems, "ADC2A" ) );
	psubsystems->AddSubsystem( new dps::ADC( psubsystems, "ADC2B" ) );

	psubsystems->AddSubsystem( new dps::GPCHardware( psubsystems ) );// before the computers: their units are stepped first
	psubsystems->AddSubsystem( pSimpleGPC = new dps::SimpleGPCSystem( psubsystems, "SimpleGPC1", true ) );
	RefreshGncSoftwareBindings();
	psubsystems->AddSubsystem( pSimpleGPC2 = new dps::SimpleGPCSystem( psubsystems, "SimpleGPC2", false ) );
	psubsystems->AddSubsystem( pSimpleGPC5 = new dps::SimpleGPCSystem( psubsystems, "SimpleGPC5", true, 5 ) );

	psubsystems->AddSubsystem( pSimpleMDM_FF1 = new dps::SimpleMDM_FF1( psubsystems ) );
	psubsystems->AddSubsystem( pSimpleMDM_FF2 = new dps::SimpleMDM_FF2( psubsystems ) );
	psubsystems->AddSubsystem( pSimpleMDM_FF3 = new dps::SimpleMDM_FF3( psubsystems ) );
	psubsystems->AddSubsystem( pSimpleMDM_FF4 = new dps::SimpleMDM_FF4( psubsystems ) );

	psubsystems->AddSubsystem( pSimpleMDM_FA1 = new dps::SimpleMDM_FA1( psubsystems ) );
	psubsystems->AddSubsystem( pSimpleMDM_FA2 = new dps::SimpleMDM_FA2( psubsystems ) );
	psubsystems->AddSubsystem( pSimpleMDM_FA3 = new dps::SimpleMDM_FA3( psubsystems ) );
	psubsystems->AddSubsystem( pSimpleMDM_FA4 = new dps::SimpleMDM_FA4( psubsystems ) );

	psubsystems->AddSubsystem( pSimpleMDM_PF1 = new dps::SimpleMDM_PF1( psubsystems ) );
	psubsystems->AddSubsystem( pSimpleMDM_PF2 = new dps::SimpleMDM_PF2( psubsystems ) );

	psubsystems->AddSubsystem( pSimpleMDM_OF1 = new dps::SimpleMDM_OF1( psubsystems ) );
	psubsystems->AddSubsystem( pSimpleMDM_OF2 = new dps::SimpleMDM_OF2( psubsystems ) );
	psubsystems->AddSubsystem( pSimpleMDM_OF3 = new dps::SimpleMDM_OF3( psubsystems ) );
	psubsystems->AddSubsystem( pSimpleMDM_OF4 = new dps::SimpleMDM_OF4( psubsystems ) );

	psubsystems->AddSubsystem( pSimpleMDM_OA1 = new dps::SimpleMDM_OA1( psubsystems ) );
	psubsystems->AddSubsystem( pSimpleMDM_OA2 = new dps::SimpleMDM_OA2( psubsystems ) );
	psubsystems->AddSubsystem( pSimpleMDM_OA3 = new dps::SimpleMDM_OA3( psubsystems ) );

	psubsystems->AddSubsystem( new AirDataProbes( psubsystems ) );

	psubsystems->AddSubsystem( new ETUmbilicalDoors( psubsystems ) );

	psubsystems->AddSubsystem( new comm::GCIL( psubsystems ) );

	psubsystems->AddSubsystem( new gnc::ATVC( psubsystems, "ATVC", 1 ) );// HACK should be 4 of this

	psubsystems->AddSubsystem( new MPS_TVC( psubsystems ) );

	psubsystems->AddSubsystem( new MasterEventsController( psubsystems, "MEC1", 1 ) );
	psubsystems->AddSubsystem( new MasterEventsController( psubsystems, "MEC2", 2 ) );

	psubsystems->AddSubsystem( new gnc::RadarAltimeter( psubsystems, "RA1", 1 ) );
	psubsystems->AddSubsystem( new gnc::RadarAltimeter( psubsystems, "RA2", 2 ) );

	psubsystems->AddSubsystem( pPayloadBay = new PayloadBay( psubsystems, pMission->GetPayloads(), pMission->GetPLB_Cameras(), pMission->GetOrbiter(), pMission->HasKUBand(), pMission->HasBulkheadFloodlights(), pMission->HasPLBLiner(), pMission->HasDFIWireTray(), pMission->HasVentDoors4and7(), pMission->HasEDOKit(), pMission->HasExtALODSKit() ) );
	psubsystems->AddSubsystem( new LandingGear( psubsystems ) );
	psubsystems->AddSubsystem( new AeroSurfaces( psubsystems ) );

	psubsystems->AddSubsystem( new oms::OMS( psubsystems, "OMS_LEFT", 0 ) );
	psubsystems->AddSubsystem( new oms::OMS( psubsystems, "OMS_RIGHT", 1 ) );

	psubsystems->AddSubsystem( new oms::OMS_TVC( psubsystems, "OMS_TVC_LEFT", 0 ) );
	psubsystems->AddSubsystem( new oms::OMS_TVC( psubsystems, "OMS_TVC_RIGHT", 1 ) );

	psubsystems->AddSubsystem( new DDU( psubsystems, "DDU1", 1 ) );
	psubsystems->AddSubsystem( new DDU( psubsystems, "DDU2", 2 ) );
	psubsystems->AddSubsystem( new DDU( psubsystems, "DDU3", 3 ) );

	psubsystems->AddSubsystem( pHUD[0] = new HUD( psubsystems, "HUD1", 1 ) );
	psubsystems->AddSubsystem( pHUD[1] = new HUD( psubsystems, "HUD2", 2 ) );

	psubsystems->AddSubsystem( new RHC( psubsystems, "LeftRHC", 1 ) );
	psubsystems->AddSubsystem( new RHC( psubsystems, "RightRHC", 2 ) );
	psubsystems->AddSubsystem( new RHC( psubsystems, "AftRHC", 3 ) );

	psubsystems->AddSubsystem( new THC( psubsystems, "LeftTHC", 1 ) );
	psubsystems->AddSubsystem( new THC( psubsystems, "AftTHC", 3 ) );

	psubsystems->AddSubsystem( new RPTA( psubsystems, "LeftRPTA", 1 ) );
	psubsystems->AddSubsystem( new RPTA( psubsystems, "RightRPTA", 2 ) );

	psubsystems->AddSubsystem( new SBTC( psubsystems, "LeftSBTC", 1 ) );
	psubsystems->AddSubsystem( new SBTC( psubsystems, "RightSBTC", 2 ) );

	psubsystems->AddSubsystem( new APUInjectorWater( psubsystems, "APUWATER" ) );
	psubsystems->AddSubsystem( pCabinLighting = new CabinLighting( psubsystems, "CABINLIGHTING" ) );
	psubsystems->AddSubsystem(pAPU[0] = new APU(psubsystems, "APU1", 1));
	psubsystems->AddSubsystem(pAPU[1] = new APU(psubsystems, "APU2", 2));
	psubsystems->AddSubsystem(pAPU[2] = new APU(psubsystems, "APU3", 3));

	psubsystems->AddSubsystem(pRCSFeed = new RCSFeed( psubsystems ));
	psubsystems->AddSubsystem(pPowerSystem = new eps::PowerSystem( psubsystems ));
	psubsystems->AddSubsystem(new WSB(psubsystems, "WSB1", 1));
	psubsystems->AddSubsystem(new WSB(psubsystems, "WSB2", 2));
	psubsystems->AddSubsystem(new WSB(psubsystems, "WSB3", 3));

	struct mission::MissionPayloads missionpl = pMission->GetPayloads();
	for (unsigned short i = 0; i < 5; i++)
	{
		if (missionpl.active[i].IsUsed)
		{
			string name = "Payload_Latch_" + std::to_string( i + 1 );
			psubsystems->AddSubsystem( pActiveLatches[i] = new ActiveLatchGroup( psubsystems, name, i, pMission->GetPayloads() ) );
		}
	}

	psubsystems->AddSubsystem( pPRSD = new eps::PRSD( pMission->GetInternalPRSDTankSets(), pMission->HasEDOKit(), pMission->GetEDOPallet(), psubsystems ) );

	psubsystems->AddSubsystem( pVCU = new VideoControlUnit( psubsystems ) );

	psubsystems->AddSubsystem( new AnnunciatorControlAssembly( psubsystems, "ACA1", 1 ) );
	psubsystems->AddSubsystem( new AnnunciatorControlAssembly( psubsystems, "ACA2", 2 ) );
	psubsystems->AddSubsystem( new AnnunciatorControlAssembly( psubsystems, "ACA3", 3 ) );
	psubsystems->AddSubsystem( new AnnunciatorControlAssembly( psubsystems, "ACA4", 4 ) );
	psubsystems->AddSubsystem( new AnnunciatorControlAssembly( psubsystems, "ACA5", 5 ) );

	psubsystems->AddSubsystem( new StarTrackerDoors( psubsystems ) );

	psubsystems->AddSubsystem( new VentDoors( psubsystems, pMission->HasVentDoors4and7() ) );

	psubsystems->AddSubsystem( new PrimaryCautionWarning( psubsystems ) );

	if (pMission->HasRMS( true )) psubsystems->AddSubsystem( pRMS = new RMS( psubsystems, "PORT_RMS", true, pMission->GetRMS( true ) ) );
	if (pMission->HasPayloadMPM( false )) psubsystems->AddSubsystem( pPLMPM = new Payload_MPM( psubsystems, pMission->GetPayloadMPM( false ), false ) );
	if (pMission->HasSPDS( true )) psubsystems->AddSubsystem( pSPDS = new SPDS( psubsystems, pMission->GetSPDS( true ), true ) );

	if (!pMission->HasExtAL())
	{
		psubsystems->AddSubsystem( new eva_docking::IntAirlock( psubsystems ) );
		if (pMission->HasODS()) psubsystems->AddSubsystem( pExtAirlock = new eva_docking::ODS( psubsystems, pMission->IsExternalAirlockAftPos() ) );
	}
	else
	{
		if (pMission->HasODS()) psubsystems->AddSubsystem( pExtAirlock = new eva_docking::ODS( psubsystems, pMission->IsExternalAirlockAftPos() ) );
		else psubsystems->AddSubsystem( pExtAirlock = new eva_docking::ExtAirlock( psubsystems, "ExternalAirlock", pMission->IsExternalAirlockAftPos() ) );
	}

	if (pMission->HasTAA()) psubsystems->AddSubsystem( new eva_docking::TunnelAdapterAssembly( psubsystems, pMission->AftTAA(), pMission->HasExtAL() || pMission->HasODS() ) );

	if (pMission->HasKUBand())
	{
		psubsystems->AddSubsystem( new comm::DeployedAssembly( psubsystems ) );
		psubsystems->AddSubsystem( new comm::ElectronicsAssembly1( psubsystems ) );
		psubsystems->AddSubsystem( new comm::ElectronicsAssembly2( psubsystems ) );
	}

	if (pMission->HasDragChute()) psubsystems->AddSubsystem( pDragChute = new DragChute( psubsystems ) );

	if (pMission->UseASE_IUS()) psubsystems->AddSubsystem( pASE_IUS = new ASE_IUS( psubsystems, pMission->IsASELocationAft(), pMission->GetLargeUpperStageLatches() ) );
	else if (pMission->UseCISS()) psubsystems->AddSubsystem( pCISS = new CISS( psubsystems, pMission->IsCISSGPrime(), pMission->GetLargeUpperStageLatches() ) );
	return;
}

void Atlantis::CreatePanels( void )
{
	//// Forward
	// F2
	pgForward->AddPanel( new vc::PanelF2( this, pMission->HasDragChute() ) );
	// F3
	pgForward->AddPanel( new vc::PanelF3( this, pMission->HasDragChute() ) );
	// F4
	pgForward->AddPanel( new vc::PanelF4( this, pMission->HasDragChute() ) );
	// F6
	pgForward->AddPanel( new vc::PanelF6( this ) );
	// F7
	pgForward->AddPanel( new vc::PanelF7( this ) );
	// F8
	pgForward->AddPanel( new vc::PanelF8( this ) );
	// F9
	pgForward->AddPanel( new vc::PanelF9( this ) );
	
	//// Left
	// L1
	pgLeft->AddPanel( new vc::PanelL1( this ) );
	// L2
	pgLeft->AddPanel( new vc::PanelL2( this ) );
	// L4
	pgLeft->AddPanel( new vc::PanelL4( this ) );

	//// Center
	// C2
	pgCenter->AddPanel( new vc::PanelC2( this, pMission->GetOrbiter() ) );
	// C3
	pgCenter->AddPanel( new vc::PanelC3( this, pMission->GetOrbiter() ) );

	//// Right
	// HACK switched R1 and R2, as click area on R2 is too big
	// R2
	pgRight->AddPanel( new vc::PanelR2( this ) );
	// R1
	pgRight->AddPanel( new vc::PanelR1( this ) );
	// R4
	pgRight->AddPanel( new vc::PanelR4( this ) );

	//// Overhead
	// O1
	pgOverhead->AddPanel( new vc::PanelO1( this ) );
	// O2
	pgOverhead->AddPanel( new vc::PanelO2( this ) );
	// O3
	pgOverhead->AddPanel( new vc::PanelO3( this ) );
	// O5
	pgOverhead->AddPanel( new vc::PanelO5( this ) );
	// O6
	pgOverhead->AddPanel( new vc::PanelO6( this ) );
	// O7
	pgOverhead->AddPanel( new vc::PanelO7( this ) );
	// O8
	pgOverhead->AddPanel( new vc::PanelO8( this ) );
	// O9
	pgOverhead->AddPanel( new vc::PanelO9( this ) );

	//// Overhead aft
	// O13
	pgOverheadAft->AddPanel( new vc::PanelO13( this ) );
	// O14
	pgOverheadAft->AddPanel( new vc::PanelO14( this ) );
	// O15
	pgOverheadAft->AddPanel( new vc::PanelO15( this ) );
	// O16
	pgOverheadAft->AddPanel( new vc::PanelO16( this ) );
	// O17
	pgOverheadAft->AddPanel( new vc::PanelO17( this ) );

	//// Overhead aft
	// L9
	pgAftPort->AddPanel( new vc::PanelL9( this ) );
	// L10
	if (pMission->UseASE_IUS())
	{
		pgAftPort->AddPanel( new vc::PanelL10_IUS( this ) );
	}
	// L12
	if (pMission->UseASE_IUS())
	{
		pgAftPort->AddPanel( new vc::PanelL12U_IUS( this ) );
	}
	else if (pMission->UseCISS())
	{
		pgAftPort->AddPanel( new vc::PanelL12U_Centaur( this ) );
	}

	//// Aft
	// A1U
	pgAft->AddPanel( new vc::PanelA1U( this ) );
	// A1L
	pgAft->AddPanel( new vc::PanelA1L( this ) );
	// A1R
	pgAft->AddPanel( new vc::PanelA1R( this ) );
	// AFD
	pgAft->AddPanel( new vc::AftMDU( this ) );
	// A2
	pgAft->AddPanel( new vc::PanelA2( this ) );
	// A3
	pgAft->AddPanel( new vc::PanelA3( this ) );
	// A4
	pgAft->AddPanel( new vc::PanelA4( this ) );
	// A6U
	pgAft->AddPanel( new vc::PanelA6U( this, pMission->GetOrbiter() ) );
	// A6L
	if (pMission->HasODS())
	{
		pgAft->AddPanel( new vc::PanelA7A3_ISS( this ) );
	}
	// A7U
	pgAft->AddPanel( new vc::PanelA7U( this ) );
	// A7L
	if (pMission->HasODS())
	{
		pgAft->AddPanel( new vc::PanelA8A3( this, false ) );
	}
	else if (pMission->HasSPDS( true ))
	{
		pgAft->AddPanel( new vc::PanelA7A3_SPDS( this ) );
	}
	// A8U
	if (pMission->HasRMS( true ) || pMission->HasRMS( false ))
	{
		pgAft->AddPanel( new vc::PanelA8A1( this ) );
	}
	// A8L
	if (pMission->HasRMS( true ) || pMission->HasRMS( false ) || pMission->HasPayloadMPM( true ) || pMission->HasPayloadMPM( false ) || pMission->HasSPDS( true ) || pMission->HasSPDS( false ))
	{
		pgAft->AddPanel( new vc::PanelA8A2( this ) );
	}

	// A11
	if (pMission->GetOrbiter() == "Columbia") pgAft->AddPanel( new vc::PanelA11_102( this ) );
	else if (pMission->GetOrbiter() == "Endeavour") pgAft->AddPanel( new vc::PanelA11_105( this ) );
	else if ((pMission->GetOrbiter() == "Atlantis") && pMission->HasEDOKit()) pgAft->AddPanel( new vc::PanelA11_104_EDO( this ) );
	else pgAft->AddPanel( new vc::PanelA11_099_103_104( this ) );
	// A12
	pgAft->AddPanel( new vc::PanelA12( this, pMission->GetOrbiter() ) );
	// A13
	if (pMission->GetOrbiter() == "Columbia") pgAft->AddPanel( new vc::PanelA13_102( this ) );
	else pgAft->AddPanel( new vc::PanelA13( this, pMission->GetOrbiter() ) );
	// A14
	pgAft->AddPanel( new vc::PanelA14( this, pMission->GetOrbiter() ) );
	// A15
	if (((pMission->GetOrbiter() == "Discovery") && (pMission->GetInternalPRSDTankSets() == 5)) ||
		pMission->HasEDOKit() ||
		((pMission->GetOrbiter() == "Atlantis") && (pMission->GetInternalPRSDTankSets() == 5))/*104 never flew TK5 without EDO*/) pgAft->AddPanel( new vc::PanelA15_EDO( this, pMission->GetOrbiter() ) );
	else pgAft->AddPanel( new vc::PanelA15( this ) );

	//// Right
	// R10
	pgAftStbd->AddPanel( new vc::PanelR10( this ) );
	// R11U
	pgAftStbd->AddPanel( new vc::PanelA12A1( this, false ) );
	// R11L
	pgAftStbd->AddPanel( new vc::PanelA12A2( this, false ) );
	// R13U
	pgAftStbd->AddPanel( new vc::PanelR13U( this, pMission->GetOrbiter() ) );
	// R13L
	pgAftStbd->AddPanel( new vc::PanelR13L( this ) );
	// R14
	pgAftStbd->AddPanel( new vc::PanelR14( this ) );
	return;
}

void Atlantis::GetPayloadLatchMotors( double motors[3][2] ) const
{
	for (int i = 0; i < 3; i++) motors[i][0] = motors[i][1] = 0.0;
	for (const ActiveLatchGroup* g : pActiveLatches)
	{
		if (g != NULL) g->AddMotorsRunning( motors );
	}
}

int Atlantis::GetPayloadsInBay( void ) const
{
	int count = 0;
	for (DWORD i = 0; i < AttachmentCount( false ); i++)
	{
		const ATTACHMENTHANDLE h = GetAttachmentHandle( false, i );
		const OBJHANDLE child = GetAttachmentStatus( h );
		if (child == NULL) continue;
		const char* id = GetAttachmentId( h );
		if ((id != NULL) && !strcmp( id, "SSV_GF" )) continue;// held by the arm
		const VESSEL* v = oapiGetVesselInterface( child );
		const char* cls = (v != NULL) ? v->GetClassName() : NULL;
		if ((cls == NULL) || !_stricmp( cls, "SSV_ET" ) || !_stricmp( cls, "SSV_SRB" )) continue;
		count++;
	}
	return count;
}
