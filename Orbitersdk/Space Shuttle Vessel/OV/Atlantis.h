/****************************************************************************
  This file is part of Space Shuttle Vessel

  Orbiter Vehicle vessel definition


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
2020/03/25   GLS
2020/03/26   GLS
2020/03/29   GLS
2020/04/01   GLS
2020/04/02   GLS
2020/04/07   GLS
2020/04/15   GLS
2020/04/28   GLS
2020/05/06   GLS
2020/05/08   GLS
2020/05/10   GLS
2020/05/14   GLS
2020/05/23   GLS
2020/05/25   GLS
2020/05/29   GLS
2020/05/31   GLS
2020/06/12   GLS
2020/06/14   GLS
2020/06/20   GLS
2020/06/21   GLS
2020/06/23   GLS
2020/06/28   GLS
2020/07/08   GLS
2020/07/10   GLS
2020/07/11   GLS
2020/08/25   GLS
2020/08/30   GLS
2020/08/31   GLS
2020/09/04   GLS
2020/09/07   GLS
2020/09/15   GLS
2020/10/07   GLS
2020/10/11   GLS
2021/01/11   GLS
2021/02/15   GLS
2021/02/16   GLS
2021/03/18   GLS
2021/05/21   GLS
2021/05/30   GLS
2021/05/31   GLS
2021/06/01   GLS
2021/06/03   GLS
2021/06/06   GLS
2021/06/13   GLS
2021/06/18   GLS
2021/06/19   GLS
2021/06/20   GLS
2021/06/23   GLS
2021/06/28   GLS
2021/07/01   GLS
2021/07/02   GLS
2021/07/03   GLS
2021/08/07   GLS
2021/08/13   GLS
2021/08/24   GLS
2021/09/20   GLS
2021/12/27   GLS
2021/12/30   GLS
2022/01/10   GLS
2022/01/19   GLS
2022/02/07   GLS
2022/02/16   GLS
2022/02/17   GLS
2022/03/21   GLS
2022/03/24   GLS
2022/03/26   GLS
2022/04/05   GLS
2022/04/27   GLS
2022/05/13   GLS
2022/05/21   GLS
2022/06/24   GLS
2022/08/05   GLS
2022/09/18   GLS
2022/10/06   GLS
2022/10/09   GLS
2022/10/21   GLS
2022/11/07   GLS
2022/11/09   GLS
2023/02/05   GLS
2023/02/08   GLS
2023/02/19   GLS
2023/07/09   GLS
2024/12/30   GLS
2026/12/01   GLS
********************************************/
/****************************************************************************
  This file is part of Space Shuttle Ultra

  STS Orbiter vessel class definition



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

//Original copyright notice of Atlantis example
// ==============================================================
//                 ORBITER MODULE: Atlantis
//                  Part of the ORBITER SDK
//          Copyright (C) 2001-2003 Martin Schweiger
//                   All rights reserved
//
// Atlantis.h
// Class interface of Atlantis (Space Shuttle) vessel class
// module and associated subclasses (SRB, tank)
// ==============================================================

#ifndef __ATLANTIS_H
#define __ATLANTIS_H

#include <Orbitersdk.h>
#include <deque>
#include <vector>
#include <array>
#include <PanelGroup.h>
#include <discsignals.h>
#include <Sensor.h>
#include <EngConst.h>
#include <cstdint>
#include "Dispersion.h"
#include "RCSJets.h"
#include "FlightLog.h"
#include <StepProfiler.h>
#include <map>
#include <tuple>


typedef struct {
	HINSTANCE hDLL;
	HBITMAP deu_characters;
	HBITMAP deu_characters_overbright;
	HBITMAP deu_characters_fault;
	HDC DeuCharBitmapDC;
	HDC DeuCharOvrBrgtBitmapDC;
	HDC DeuCharFaultBitmapDC;
	SURFHANDLE deu_charactersSH;
	SURFHANDLE deu_characters_overbrightSH;
	SURFHANDLE deu_characters_faultSH;
} GDIParams;


typedef struct
{
	double Elevator;// [-33.0º, +18.0º]
	double Aileron;// [-33.0º, +18.0º]
	double BodyFlap;// [-11.7º, +22.55º]
	double Speedbrake;// [0º, 87.2º]
	double Rudder;// [-27.1º, +27.1º]
	double LandingGear;// [0º, 98.0º]
	bool SILTSPOD;
} AerosurfacePositions;


class AtlantisSubsystemDirector;
class FlightAcceptance;
class VCAI;
class ChecklistController;
class ChecklistConnector;
namespace eps
{
	class PowerSystem;
	class PRSD;
}
class CabinLighting;
class MPM_Base;
class RMS;
class HandControllers;
class Payload_MPM;
class SPDS;
class ASE_IUS;
class CISS;
class DragChute;
class ActiveLatchGroup;
class PayloadBay;
class HUD;
class APU;
class T0UmbilicalReference;
class VideoControlUnit;

namespace dps
{
	class SimpleShuttleBus;
	class SimpleMDM;
	class SSME_SOP;
	class MPS_ATVC_CMD_SOP;
	class RSLS;
	class MasterTimingUnit;
	class IDP;
	class SimpleGPCSystem;
}

namespace eva_docking
{
	class ExtAirlock;
}

namespace mps
{
	class EIU;
	class MPS;
	class HeSysEng;
	class HeSysPneu;
}

namespace mission
{
	class Mission;
}

namespace vc
{
	class MDU;
	class _7SegDisp_RCSOMS_PRPLT_QTY;
}

namespace oms
{
	class OMS;
}

class ET;
class SRB;

class gcCore;

class XRSound;


typedef enum {
	LEFT = 0,
	RIGHT
} SIDE;

class SSVOptions;

using namespace discsignals;
using discsignals::DiscreteBundleManager;

//======================================
// RCS table indices for each RCS module
// ordered as in ODB
//======================================
//Forward RCS
const int RCS_F2F = 0;
const int RCS_F3F = 1;
const int RCS_F1F = 2;
const int RCS_F1L = 3;
const int RCS_F3L = 4;
const int RCS_F2R = 5;
const int RCS_F4R = 6;
const int RCS_F2U = 7;
const int RCS_F3U = 8;
const int RCS_F1U = 9;
const int RCS_F2D = 10;
const int RCS_F1D = 11;
const int RCS_F4D = 12;
const int RCS_F3D = 13;
const int RCS_F5R = 14;
const int RCS_F5L = 15;

//Left RCS
const int RCS_L3A = 0;
const int RCS_L1A = 1;
const int RCS_L4L = 2;
const int RCS_L2L = 3;
const int RCS_L3L = 4;
const int RCS_L1L = 5;
const int RCS_L4U = 6;
const int RCS_L2U = 7;
const int RCS_L1U = 8;
const int RCS_L4D = 9;
const int RCS_L2D = 10;
const int RCS_L3D = 11;
const int RCS_L5D = 12;
const int RCS_L5L = 13;
//Right RCS
const int RCS_R3A = 0;
const int RCS_R1A = 1;
const int RCS_R4R = 2;
const int RCS_R2R = 3;
const int RCS_R3R = 4;
const int RCS_R1R= 5;
const int RCS_R4U = 6;
const int RCS_R2U = 7;
const int RCS_R1U = 8;
const int RCS_R4D = 9;
const int RCS_R2D = 10;
const int RCS_R3D = 11;
const int RCS_R5D = 12;
const int RCS_R5R = 13;

// ==========================================================
// Interface for derived vessel class: Atlantis
// ==========================================================

namespace vc { class FdfBookRack; }
namespace flightdiag { struct DiagState; }
class Atlantis: public VESSEL4
{
	friend class ChecklistConnector;
	ChecklistController* pChecklist = nullptr;
	int checklistMfdID = -1;
		VCAI* vcai = nullptr;
	friend class vc::_7SegDisp_RCSOMS_PRPLT_QTY;
	friend class Keyboard;
	friend class CRT;
	friend class vc::MDU;
	friend class oms::OMS;
	friend class dps::IDP;

	private:
		SSVOptions* options;
		mission::Mission* pMission;
		T0UmbilicalReference* pT0UmbRef;
		gcCore* pD3D9;
		AtlantisSubsystemDirector* psubsystems;
		vc::PanelGroup<Atlantis>* pgForward;
		vc::PanelGroup<Atlantis>* pgLeft;
		vc::PanelGroup<Atlantis>* pgCenter;
		vc::PanelGroup<Atlantis>* pgRight;
		vc::PanelGroup<Atlantis>* pgOverhead;
		vc::PanelGroup<Atlantis>* pgOverheadAft;
		vc::PanelGroup<Atlantis>* pgAftPort;
		vc::PanelGroup<Atlantis>* pgAft;
		vc::PanelGroup<Atlantis>* pgAftStbd;


		/* **************************************************
		 * Subsystem short cuts
		 * **************************************************/
		dps::MasterTimingUnit* pMTU;
		dps::IDP* pIDP[4];
		mps::EIU* pEIU[3];
		dps::SSME_SOP* pSSME_SOP;
		dps::RSLS* pRSLS;
		dps::MPS_ATVC_CMD_SOP* pMPS_ATVC_CMD_SOP;
		mps::HeSysEng* pHeEng[3];
		mps::HeSysPneu* pHePneu;
		mps::MPS* pMPS;
		APU* pAPU[3];
		eva_docking::ExtAirlock* pExtAirlock;
		RMS* pRMS;
		Payload_MPM* pPLMPM;
		SPDS* pSPDS;
		ASE_IUS* pASE_IUS;
		CISS* pCISS;
		PayloadBay* pPayloadBay;
		DragChute* pDragChute;
		HUD* pHUD[2];
		std::vector<ActiveLatchGroup*> pActiveLatches;
		VideoControlUnit* pVCU;

		dps::SimpleGPCSystem *pSimpleGPC;
		dps::SimpleGPCSystem *pSimpleGPC2;
		dps::SimpleGPCSystem *pSimpleGPC5 = nullptr;// BFS software instance on physical GPC 5
		dps::SimpleShuttleBus *pSimpleBus;
		dps::SimpleMDM* pSimpleMDM_FF1;
		dps::SimpleMDM* pSimpleMDM_FF2;
		dps::SimpleMDM* pSimpleMDM_FF3;
		dps::SimpleMDM* pSimpleMDM_FF4;
		dps::SimpleMDM* pSimpleMDM_FA1;
		dps::SimpleMDM* pSimpleMDM_FA2;
		dps::SimpleMDM* pSimpleMDM_FA3;
		dps::SimpleMDM* pSimpleMDM_FA4;
		dps::SimpleMDM* pSimpleMDM_PF1;
		dps::SimpleMDM* pSimpleMDM_PF2;
		dps::SimpleMDM* pSimpleMDM_OF1;
		dps::SimpleMDM* pSimpleMDM_OF2;
		dps::SimpleMDM* pSimpleMDM_OF3;
		dps::SimpleMDM* pSimpleMDM_OF4;
		dps::SimpleMDM* pSimpleMDM_OA1;
		dps::SimpleMDM* pSimpleMDM_OA2;
		dps::SimpleMDM* pSimpleMDM_OA3;

		VECTOR3 orbiter_ofs;
		VISHANDLE vis;      // handle for visual - note: we assume that only one visual per object is created!
		MESHHANDLE hOrbiterMesh;
		MESHHANDLE hOrbiterVCExternalMesh;
		MESHHANDLE hOrbiterVCMesh;
		MESHHANDLE hMidDeckMesh;
		MESHHANDLE hVerticalTailMesh;
		MESHHANDLE hOMSKitMesh;
		MESHHANDLE hSSMEMesh[3];
		DEVMESHHANDLE hDevOrbiterMesh;
		DEVMESHHANDLE hDevOrbiterVCExternalMesh;
		DEVMESHHANDLE hDevVerticalTailMesh;

		SURFHANDLE hOVTexture;
		SURFHANDLE hLOMSTexture;
		SURFHANDLE hROMSTexture;
		SURFHANDLE hAftBulkheadTexture;

		//C-P attachments
		ATTACHMENTHANDLE ahHDP;
		ATTACHMENTHANDLE ahTow;
		//P-C attachments
		ATTACHMENTHANDLE ahET, ahLeftSRB, ahRightSRB;

		int mfdID;
		int mfdSettingsID;

		double slag1, slag2, slag3;
		PSTREAM_HANDLE pshSlag1[2], pshSlag2[2], pshSlag3[2];
		PSTREAM_HANDLE pshSRBFlame[2];
		PSTREAM_HANDLE pshSRBSmoke[2];

		bool bHasODS;
		bool bHasExtAL;
		bool bMidDeckVisible;

		/**
		 * all animations that need to be deleted in destructor
		 */
		std::vector<MGROUP_TRANSFORM*> vpAnimations;

		// *******************************************************************************
		// Animations
		// *******************************************************************************
		// SBTCs animations
		UINT anim_leftsbtc;
		UINT anim_leftsbtcto;
		UINT anim_rightsbtc;
		UINT anim_rightsbtcto;

		// THCs animations
		UINT anim_leftthcx;
		UINT anim_leftthcy;
		UINT anim_leftthcz;
		UINT anim_aftthcx;
		UINT anim_aftthcy;
		UINT anim_aftthcz;

		// RHCs animations
		UINT anim_leftrhcp;
		UINT anim_leftrhcr;
		UINT anim_leftrhcy;
		UINT anim_leftrhctrimp;
		UINT anim_leftrhctrimr;
		UINT anim_rightrhcp;
		UINT anim_rightrhcr;
		UINT anim_rightrhcy;
		UINT anim_rightrhctrimp;
		UINT anim_rightrhctrimr;
		UINT anim_rhcbfs[2];
		double rhcBfsReleaseAt[2] = {};
		UINT anim_aftrhcp;
		UINT anim_aftrhcr;
		UINT anim_aftrhcy;
		UINT anim_aftrhctrimp;
		UINT anim_aftrhctrimr;

		// RPTAs animation
		UINT anim_rpta;

		// brakes animations
		UINT anim_leftbrakel;
		UINT anim_leftbraker;
		UINT anim_rightbrakel;
		UINT anim_rightbraker;

		// OMS engine animations
		UINT anim_leftOMSyaw;
		UINT anim_leftOMSpitch;
		UINT anim_rightOMSyaw;
		UINT anim_rightOMSpitch;

		// SSME ANIMATIONS
		UINT anim_ssme_yaw[3];
		UINT anim_ssme_pitch[3];
		UINT anim_ssme_gox_pos[3];
		UINT anim_ssme_vent_pos[3];
		UINT anim_ssme2_roll;

		//-----------------------------------------------
		// engine lights
		//-----------------------------------------------
		LightEmitter* SRBLight[2];
		LightEmitter* SSMELight;

		PROPELLANT_HANDLE ph_mps, ph_srb; // handles for propellant resources
		PROPELLANT_HANDLE ph_loms;
		PROPELLANT_HANDLE ph_roms;
		PROPELLANT_HANDLE ph_koms;
		PROPELLANT_HANDLE ph_frcs;
		PROPELLANT_HANDLE ph_lrcs;
		PROPELLANT_HANDLE ph_rrcs;
		THRUSTER_HANDLE th_ssme[3];                // handles for SSME
		THRUSTER_HANDLE th_oms[2];               // handles for OMS engines
		THRUSTER_HANDLE th_srb[2];                 // handles for SRB engines
		// the 44 jets of the RCS (38 primary and 6 vernier), in the order of rcsjets::Jets()
		THRUSTER_HANDLE th_rcs[rcsjets::COUNT];
		rcsjets::Valve rcsValve[rcsjets::COUNT];
		double rcsTolThrust[rcsjets::COUNT], rcsTolIsp[rcsjets::COUNT], rcsTolDelay[rcsjets::COUNT];// tolerances of each jet (fixed for the vehicle)
		double rcsFireThrust[rcsjets::COUNT], rcsFireIsp[rcsjets::COUNT], rcsFireDelay[rcsjets::COUNT];// noise of the last firing of each jet
		disp::Noise rcsNoise;
		uint64_t rcsFailed;// jets that do not work (bits)
		bool rcsNoseOn[3], rcsAftOn[3];// jets of the forward module and of the pods that the DAP may use for each rotation axis
		bool rcsEntry;// the entry DAP (MM 304 and 305) commands the jets: only the Y and Z jets of the aft pods (rcsjets::EntryExcludedMask)
		double rcsDiagLogTime;// last line of the diagnostics of the RCS with time acceleration [s of the simulation]
		bool rcsTolApplied;
		bool rcsTolOn;
		double rcsTolScale;
		uint64_t rcsTolSeed;
		std::map<std::tuple<int, int, int, int, uint64_t>, uint64_t> rcsSelections;// cache of the selection of the jets
		void UpdateRCSJets( double simt, double simdt );
		void ApplyRCSTolerances( void );
		uint64_t RCSRotationSet( int axis, int sign, int k, bool vernier );
		uint64_t RCSTranslationSet( int axis, int sign );
		double etSepThrustStart = -1.0;// first actual delivery of an ET separation down jet
		bool etSepReleased = false;
		OBJHANDLE etSepTelemetryTank = nullptr;
		double etSepTelemetryEnd = -1.0, etSepTelemetryNext = -1.0;
		double etSepMinCenterDistance = -1.0, etSepMinInterfaceGap = -1.0;
		double etSepMinReferenceDistance = -1.0;
		void LogETSepRelativeState( double simt, const char* phase );

		bool bSSMEsDefined, bOMSDefined, bRCSDefined;

		/**
		 * Particle stream handle for SSME GH2 burn effect at ignition and shutdown.
		 */
		PSTREAM_HANDLE SSMEGH2burn[3];

		/**
		 * Propellant handle for MPS LOX manifold. Used for MPS dump.
		 */
		PROPELLANT_HANDLE phLOXdump;

		/**
		 * Propellant handle for MPS LH2 manifold. Used for MPS dump.
		 */
		PROPELLANT_HANDLE phLH2dump;
		/**
		 * Used for the preflight GOX venting of the SSMEs.
		 */
		THRUSTER_HANDLE th_ssme_gox[3];
		/**
		 * Thruster handles for the various MPS dumps/vents. List follows:
		 * 0 = SSME-1
		 * 1 = SSME-2
		 * 2 = SSME-3
		 * 3 = LH2 B/U
		 * 4 = LH2 F/D
		 * 5 = LOX F/D
		 * 6 = LH2 FDLN Relief
		 * 7 = LOX FDLN Relief
		 */
		THRUSTER_HANDLE thMPSDump[8];

		UINT ex_main[3];						   // main engine exhaust
		std::vector<UINT> vExRCS;				   // RCS exhaust
		std::vector<PSTREAM_HANDLE> vExStreamRCS;  // RCS exhaust stream
		// visible level of the flames of the RCS: with time acceleration the DAP commands 1/acceleration of the level, so the flames (and the
		// particles, that Orbiter does not draw then) would not be seen; the flames are drawn with the level times the acceleration
		struct RCSFlame
		{
			THRUSTER_HANDLE th;
			bool followsLevel;// at no time acceleration the flame follows the level of the thruster (the vernier jets); the others have no flame then
		};
		std::deque<double> rcsFlameLevel;// stable addresses: Orbiter reads them every frame
		std::vector<RCSFlame> rcsFlames;
		void UpdateRCSFlames( void );
		double RCSThrustReduction( void ) const;// factor by which the DAPs reduce the thrust of the RCS with the time acceleration (see RCSMath.h)
		PARTICLESTREAMSPEC RCS_PSSpec;
		PARTICLESTREAMSPEC RCS_VPSSpec;// vernier jets (24 lbf against 870 lbf of the primary ones)
		SURFHANDLE RCS_Exhaust_tex;
		AIRFOILHANDLE hStackAirfoil;
		AIRFOILHANDLE hOVAirfoilV;
		AIRFOILHANDLE hOVAirfoilH;

		// SSME directions
		VECTOR3 ssme_dir[3];

		// SSME GOX vent and LOX vent positions (referenced to the SSME mesh)
		VECTOR3 ssme_gox_pos[3];
		VECTOR3 ssme_vent_pos[3];

		/**
		 * Mass of LOX in MPS manifold.
		 */
		double LOXmass;

		/**
		 * Mass of LH2 in MPS manifold.
		 */
		double LH2mass;

		bool ControlRMS;// the hand controllers and keys operate the RMS (effective state)
		bool RMSControlOverride;// Ctrl+A: the opposite of what the station gives (the RMS is controlled in the RMS station, the RCS elsewhere)
		int RMSControlShown;// last state of the control shown to the user (-1 none, 0 RCS, 1 RMS)
		int RMSControlStation;// station in which the control was last updated
		void UpdateRMSControl( void );
		// controller inputs
		VECTOR3 THC_AltInput; // uses arrows, Ins and Del keys to provide translation inputs; axis correspond to RCS FWD SENSE
		bool RHC_TrimUp;
		bool RHC_TrimDown;
		bool RHC_TrimLeft;
		bool RHC_TrimRight;
		double RPTA_Input;

		bool SBTCTO_Input;
		double SBTC_Input;

		bool launchTimeFileWritten = false;
		bool rmsFineKey = false;
	mutable uint64_t runId = 0;// identifier of the run of the mission (0: the scenario had none and a new one is not made yet)
	mutable bool runIsNew = false;// the identifier was made by this load (the scenario had none): the record of the logs begins here
	uint64_t toleranceSeed = 0;// seed of the tolerances of this vehicle (0: from the identifier of the run)// Ctrl held: the deflection of the hand controllers is reduced for the RMS (fine adjustment)
		double LeftBrake_Input;
		double RightBrake_Input;

		// controller positions (+-1 = full deflection)
		double LeftRHC[3];// pitch, roll, yaw
		bool rhcAnalog[3][3] = {}; // last source per seat and axis
		double RightRHC[3];// pitch, roll, yaw
		double AftRHC[3];// pitch, roll, yaw
		short LeftRHCTrim[2];// pitch, roll
		short RightRHCTrim[2];// pitch, roll

		short LeftTHC[3];// X, Y, Z
		short AftTHC[3];// X, Y, Z

		double RPTAs;// <0 = left, >0 = right (CDR and PLT are connected)

		double LeftSBTC;
		double RightSBTC;
		bool LeftSBTCTO;
		bool RightSBTCTO;

		double BrakeCDR[2];// left, right
		double BrakePLT[2];// left, right


		bool bSRMsmoke;

		//Thruster commands
		VECTOR3 TranslationCommand, RotationCommand;

		VCHUDSPEC huds;
		double pl_mass;

		VECTOR3 currentCoG; // 0,0,0 corresponds to CoG at center of Orbiter mesh
		VECTOR3 basePMI;// PMI of the current configuration without the effect of the arm and the payload that it holds (options RMSCenterOfMass and RMSInertia)
		VECTOR3 appliedPMI;// PMI set in the last update

		/** Sets the PMI of the configuration (the effect of the arm is added by UpdateMassAndCoG). */
		void SetConfigurationPMI( const VECTOR3& pmi );

		bool hasCISS;


		VECTOR3 SRBNullDirection[3];


		bool firstStep; //call functions in first timestep

		DiscreteBundleManager* bundleManager;

		vc::MDU* mdus[11];
		vc::FdfBookRack* pFdfBooks = NULL;// independent physical FDF documents in the VC
		bool fdfAdjustBtnPrev = false;// previous step state of the FDF_ADJUST controller button

		bool SERCstop;

		double fTimeCameraLabel;
		NOTEHANDLE nhCameraLabel;
		char pszCameraLabelBuffer[80];

		// sound
		XRSound* pXRSound;

		bool bPLBCamPanLeft_Man, bPLBCamPanRight_Man, bPLBCamTiltUp_Man, bPLBCamTiltDown_Man;

		// used to trigger RCS sounds
		int lastRotCommand[3], lastTransCommand[3]; // -1, 0 or 1
		int lastRMSSJCommand; // -1, 0 or 1

		//DiscPorts
		DiscInPort RotThrusterCommands[4], TransThrusterCommands[3];

		// Pan/Tilt PLB cameras (RMS elbow cam in RMS class)
		// 0=A, 1=B, 2=C, 3=D
		DiscInPort PLBCamPanLeft[4], PLBCamPanRight[4], PLBCamTiltUp[4], PLBCamTiltDown[4];

		// "manual" tilt/pan commands from camera vc
		DiscOutPort PLBCamPanLeft_Man, PLBCamPanRight_Man, PLBCamTiltUp_Man, PLBCamTiltDown_Man;

		DiscOutPort RMSGrapple, RMSRelease, RMSRateHold; // used by RMS dialog (RMSRateHold: RATE HOLD pushbutton of the RHC grip)
		DiscOutPort RMS_RHCInput[3], RMS_THCInput[3], RMSDrivePlus, RMSDriveMinus;
		DiscInPort RMSCoarseRateIn;
		DiscOutPort RMSCoarseRateOut;

		DiscOutPort SSMEPBAnalog[3]; // to allow MECO to be commanded from keyboard

		DiscOutPort LandingGearArm;// to allow landing gear to be armed (wired to PLT PBIs)
		DiscOutPort LandingGearDown;// to allow landing gear to be deployed (wired to PLT PBIs)

		/**
		 * LOX low level sensors.
		 */
		Sensor LO2LowLevelSensor[4];

		/* **************************************************************
		 * Mesh indices for use in objects
		 ****************************************************************/
		UINT mesh_orbiter;                         // index for orbiter mesh
		UINT mesh_vcexternal;                         // index for cockpit mesh for external view
		double cabinBrightness, cabinBrightnessMiddeck;
		bool cabinBrightnessDirty;
		std::vector<std::array<float, 6>> cabinBaseVC, cabinBaseMiddeck;// ambient and emissive (rgb) of the materials in the meshes
		UINT mesh_vc;                              // index for virtual cockpit mesh
		UINT mesh_middeck;                         // index for mid deck mesh
		UINT mesh_verticaltail;
		UINT mesh_OMSKit;
		UINT mesh_ssme[3];

		// Actual Virtual Cockpit Mode
		int VCMode;

		// free movement of the head in the virtual cockpit (option VCFreeMove, key Ctrl+M)
		bool vcFreeMove;
		VECTOR3 vcMoveOfs;// offset of the head from the position of the station [m]
		VECTOR3 vcBaseOfs;// position of the station in the frame of the mesh
		VECTOR3 vcAppliedOfs;// offset that is applied to the camera
		bool vcMoveKey[6];// forward, back, left, right, up, down
		void UpdateVCMove( double dt );
		void ResetVCMove( void );
		/**
		 * Structural configuration
		 * - 0 launch configuration
		 * - 1 SRB's engaged
		 * - 2 SRB's separated
		 * - 3 Tank separated/orbiter only
		 */
		int status;
		double nominalLaunchMass = 0.0;
		double nominalLaunchMainPropellant = 0.0;

		double simTtwang;// SSME ignition simT time for twang
		double met;

		// hand controllers read with DirectInput (RHC and THC axes, RMS buttons)
		HandControllers* pHC = NULL;
		bool hcButtonPrev[5] = {false, false, false, false, false};
		double HCAxis( int input, double fallback ) const;
		/** Value of a stick axis of the game controllers. @return false if the axis is not connected or the stick is in its center (the DEADZONE of the connection in the configuration file decides), so the keys stay in use */
		bool HCStick( int input, double& value ) const;
		static constexpr double HC_THC_DIGITAL = 0.25;// deflection of the THC of the orbiter (digital) that counts as out of detent
		void UpdateHCButtons( void );
		bool PerformPanelAction( const std::string& panel, const std::string& component, int action, bool press, int rotaryPosition = -1 );
		void UpdateHCView( void );
		NOTEHANDLE hcNote = NULL;
		double hcNoteT = 0.0;
		bool hcView = false;
		void ApplyHCTranslation( short& x, short& y, short& z ) const;

		// recording of VC mouse events (continuous events are recorded every 0.1 s)
		int lastVCPressedID = -1;
		double lastVCPressedT = -1.0;

		double SRBpc;



		void DetachSRB(SIDE side, double thrust, double prop);


		//Helper functions for RCS creation
		//
		void AddPrimaryRCSExhaust(THRUSTER_HANDLE thX);
		void AddVernierRCSExhaust(THRUSTER_HANDLE thX);
		void AddRCSExhaust(THRUSTER_HANDLE thX);
		void AddVRCSExhaust(THRUSTER_HANDLE thX);
		void AddRCSFlame( THRUSTER_HANDLE thX, double length, double width, bool followsLevel );


		//-------------------------------------------------
		void CreateSSMEs(const VECTOR3& ofs);
		void CreateMPSGOXVents(const VECTOR3& ref_pos);
		void CreateMPSDumpVents( const VECTOR3& ofs );
		void CreateOrbiterTanks();
		void DefineSSMEExhaust();
		//-----------------------------------
		void ShowMidDeck();
		void HideMidDeck();
		//-----------------------------------
		void CreateAttControls_RCS(VECTOR3 center);

		/**
		 * Updates the positions of controllers (RHC, THC, RPTA, SBTC and brakes), based on user input.
		 */
		void UpdateControllers( double dt );
		/**
		 * Updates the animation of controllers (RHC, THC, RPTA, SBTC and brakes)
		 */
		void AnimateControllers( void );

		/**
		 * Calculates direction in which SSMEs/SRBs must thrust to point through CoG
		 */
		void UpdateNullDirections();

		// handle landing gear deployment from keyboard and automatically based on altitude
		void ManLandingGearArm( void );
		void ManLandingGearDown( void );

		void RealizeSubsystemConnections();

		ET* GetTankInterface() const;
		SRB* GetSRBInterface(SIDE side) const;

		/**
		 * Updates shuttle CoG.
		 * Estimates center of gravity relative to center of Orbiter mesh, then calls ShiftCG to update CG.
		 */
		void UpdateMassAndCoG( bool bUpdateAttachedVessels = false );

		void Twang(double timeFromEngineStart) const;

		void CreateOMSEngines( const VECTOR3 &ofs );

		void UpdateOrbiterTexture( const std::string& strTextureName );
		void UpdateLOMSPodTexture( const std::string& strTextureName );
		void UpdateROMSPodTexture( const std::string& strTextureName );
		void UpdateAftBulkheadTexture( const std::string& ov );

		void CreateLights( void );
		void CreateSubsystems( void );
		void CreatePanels( void );

		void DisplayCameraLabel(const char* pszLabel);

		void AddSRBExhaust( bool smoke );

		void SetLaunchConfiguration (void);
		void SetOrbiterConfiguration (void);
		void SetOrbiterTankConfiguration (void);
		void SetPostLaunchConfiguration( void );

		void ClearMeshes ();
		void DefineAnimations (void);
		void UpdateRhcBfsHitboxes( void );
		void DefineAttachments (const VECTOR3& ofs0);

		void SetupSound( void );


	public:
		AerosurfacePositions aerosurfaces;


		Atlantis( OBJHANDLE hVessel, int fmodel );

		/**
		 * True if the vehicle is on the ground or still in the launch configuration (1 g).
		 * The payload bay doors, the radiators and the MPMs (RMS) are designed for zero g and can not be operated.
		 */
		bool GravityLoaded( void ) const { return (status < 3/*STATE_ORBITER*/) || GroundContact(); }

		RMS* GetRMS( void ) const { return pRMS; }

		/**
		 * Sets the brightness of the panel lighting of a channel (cabinlight::PanelChannel): the panels of the channel scale their self illumination.
		 * @param channel channel of the lighting
		 * @param scale [0, 1], 1 = the panel as it is in the mesh
		 */
		void SetPanelLighting( int channel, double scale );
		/** Brightness of the cabin shell and the middeck (ambient and self illumination of the materials): 1 = as in the meshes. */
		void SetCabinBrightness( double scale, double middeckScale );
		/** Range of rotation of the head in the virtual cockpit (the ranges of the stations are widened). */
		void SetVCRotationRange( double left, double right, double up, double down );

		~Atlantis();

		// Overloaded callback functions
		void clbkSetClassCaps( FILEHANDLE cfg ) override;
		void clbkSaveState( FILEHANDLE scn ) override;
		void clbkLoadStateEx( FILEHANDLE scn, void* status ) override;
		void clbkSetStateEx( const void* status ) override;
		void clbkPostCreation( void ) override;
		void clbkFocusChanged( bool getfocus, OBJHANDLE hNewVessel, OBJHANDLE hOldVessel ) override;
		void clbkPreStep( double simt, double simdt, double mjd ) override;
		void clbkPostStep( double simt, double simdt, double mjd ) override;
		bool clbkPlaybackEvent( double simt, double event_t, const char* event_type, const char* event ) override;
		void clbkVisualCreated( VISHANDLE vis, int refcount ) override;
		void clbkVisualDestroyed( VISHANDLE vis, int refcount ) override;
		void clbkAnimate( double simt ) override;
		int clbkConsumeDirectKey( char* kstate ) override;
		int clbkConsumeBufferedKey( DWORD key, bool down, char* kstate ) override;
		bool clbkLoadGenericCockpit( void ) override;
		bool clbkLoadVC( int id ) override;
		bool clbkVCMouseEvent( int id, int event, VECTOR3& p ) override;
		bool clbkVCRedrawEvent( int id, int event, SURFHANDLE surf ) override;
		bool clbkDrawHUD( int mode, const HUDPAINTSPEC* hps, oapi::Sketchpad* skp ) override;

		void AddOrbiterVisual();
		virtual DiscreteBundleManager* BundleManager() const;
		mission::Mission* GetMissionData() const;
		ChecklistController* GetChecklist( void ) const { return pChecklist; }
		int GetChecklistMfdMode( void ) const { return checklistMfdID; }
		SSVOptions* GetOptions( void ) const;

		/** @return identifier of the run of the mission (FlightLog.h): the one of the scenario, or, for a scenario that has none (a mission started from the menu, an old or a hand made one), a new one */
		uint64_t GetRunId( void ) const;
		/** Writes the line BEGIN (the run, the MET, the major mode and the stage of this load of the scenario) that begins the part of a log that this load of the scenario writes */
		void LogSegment( flightlog::Writer& log, bool resumed ) const;
		/** Writes the line END that closes the part of a log (the time where this load of the scenario ended: a later load of an earlier state is a rollback of the run) */
		void LogEnd( flightlog::Writer& log ) const;
		/** @return seed of the tolerances of this vehicle: the saved one, or one from the name of the vehicle (the same vehicle has the same parts) */
		uint64_t GetToleranceSeed( void ) const;
		/** @return true if the flight has the glass cockpit (MEDS: the IDPs and the MDUs); false: the old display electronics units and CRTs (the loads of the EPS differ) */
		bool HasGlassCockpit( void ) const;
		/** @return the dispersions (tolerances, noise, scale) of the hydraulics */
		disp::Mode GetHydraulicDispersion( void ) const;
		/** @return the dispersions (tolerances, noise, scale) of the RCS */
		disp::Mode GetRCSDispersion( void ) const;
		/** Tolerances of the parts of the electrical power system (option EPSTolerances, scale of the dispersions). */
		disp::Mode GetEPSDispersion( void ) const;
		HandControllers* GetHandControllers( void ) const { return pHC; }


		virtual short GetETPropellant() const;
		virtual double GetETPropellant_B( void ) const;
		virtual double GetETLOXUllagePressure( void ) const;
		virtual double GetETLH2UllagePressure( void ) const;
		virtual unsigned short GetGPCMET(unsigned short usGPCID, unsigned short &usDay, unsigned short &usHour, unsigned short& usMin, unsigned short &usSec);
		/** The clock of the displays and of the messages of the GPC: the GMT until the boosters are ignited, the MET after (the MTU counts the MET from the ignition). */
		virtual unsigned short GetGPCClock(unsigned short usGPCID, unsigned short &usDay, unsigned short &usHour, unsigned short& usMin, unsigned short &usSec);
		/** Records the time of liftoff for the other add-ons (Config\SSV\LaunchTime.txt and the file of the Shuttle FDO MFD of the mission, with the name of the vessel); called at the ignition of the boosters (T-0). */
		virtual void RecordLaunch( double launchMjd );
		virtual double GetMET() const;
		double GetNominalLaunchMass() const { return nominalLaunchMass; }
		double GetNominalLaunchMainPropellant() const { return nominalLaunchMainPropellant; }
		virtual dps::IDP* GetIDP(unsigned short usIDPNumber) const;
		void RefreshGncSoftwareBindings();
		/** The messages of the plugins that work with the orbiter from outside (the external keyboard): see SSV_ExternalAPI.h. */
		int clbkGeneric( int msgid = 0, int prm = 0, void* context = 0 ) override;
		virtual vc::MDU* GetMDU(unsigned short usMDUID) const;
		virtual const VECTOR3& GetOrbiterCoGOffset( void ) const;
		virtual double GetSRBChamberPressure( void );
		virtual unsigned int GetGPCMajorMode() const;
		XRSound* GetSound( void ) const;
		double GetPropellantLevel(PROPELLANT_HANDLE ph) const;
		virtual bool RegisterMDU(unsigned short usMDUID, vc::MDU* pMDU);
		virtual void GetRHCPosition( unsigned short ID, double& Pitch, double& Roll, double& Yaw, short& TrimPitch, short& TrimRoll ) const;
		virtual void GetTHCPosition( unsigned short ID, short& X, short& Y, short& Z ) const;
		virtual void GetRPTAPosition( double& pos ) const;
		virtual void GetSBTCPosition( unsigned short ID, double& pos, bool& TO ) const;
		virtual void GetBrakePosition( double& CDRLeft, double& CDRRight, double& PLTLeft, double& PLTRight ) const;

		/**
		 * @param usMPSNo numerical ID of the SSME
		 * @param fThrust0 Vacuum thrust
		 * @param fISP0 Vacuum ISP
		 * @param fISP1 Sealevel ISP
		 * @return false for failure, true for success
		 */
		bool SetSSMEParams(unsigned short usMPSNo, double fThrust0, double fISP0, double fISP1);

		/**
		 * Sets SSME thrust direction, vent position and direction, and animation.
		 * @param usMPSNo numerical ID of the SSME - 1
		 * @param degPitch pitch gimbal angle (degrees)
		 * @param degYaw yaw gimbal angle (degrees)
		 * @return false for failure, true for success
		 */
		bool SetSSMEGimbalAngles(unsigned usMPSNo, double degPitch, double degYaw);

		/**
		 *	@param fThrustLevel Thrust level (in %) from 0.0 to 109.0 (max power level)
		 */
		bool SetSSMEThrustLevel(unsigned short usMPSNo, double fThrustLevel);

		/**
		 * @param usMPSNo numerical ID of the SSME
		 * @return 0 < SSME PC < 109.0
		 */
		double GetSSMEThrustLevel( unsigned short usMPSNo );

		/**
		 * Sets SRB gimbal direction based on specified gimbal angles.
		 * Function limits angles to +/- 5 degrees
		 */
		void SetSRBGimbalAngles(SIDE SRB, double degPitch, double degYaw);

		/**
		 * Allows control of the following MPS vents:
		 * 0 = SSME-1
		 * 1 = SSME-2
		 * 2 = SSME-3
		 * 3 = LH2 B/U
		 * 4 = LH2 F/D
		 * 5 = LOX F/D
		 * 6 = LH2 FDLN Relief
		 * 7 = LOX FDLN Relief
		 * @param[in]	vent	identification of vent to control
		 * @param[in]	level	level of vent (between 0 and 1)
		 */
		void SetMPSDumpLevel( unsigned int vent, double level );

		/**
		 * Allows control of the SSME GH2 burning effect at ignition and shutdown.
		 * @param[in]	eng	number of SSME
		 * @param[in]	burn	controls if burn effect is on or off
		 */
		void SetSSMEGH2burn( int eng, bool burn );

		void SetSSMEMesh( unsigned short ID, MESHHANDLE hMesh );

		double CalcNetSSMEThrust() const;
		double GetSSMEISP() const;
		void CalcSSMEThrustAngles( unsigned int eng, double& degAngleP, double& degAngleY ) const;

		//Thruster Control; called from OrbitDAP class
		/** Selects the jets that the DAP may use for a rotation axis (0 = pitch, 1 = yaw, 2 = roll): the ones of the forward module and the ones of the pods. */
		void SetRotationJets( int axis, bool nose, bool aft );
		/** The entry DAP (MM 304 and 305) commands the jets: only the Y and Z primary jets of the aft pods are used (see rcsjets::EntryExcludedMask). */
		void SetEntryJets( bool on );
		/** Use of the RCS jets since the start (for the data log of the DAP): time with the valves open [s of the simulation] and firings, of the primary and the vernier jets. */
		struct RCSUse
		{
			double onTimePrimary = 0.0, onTimeVernier = 0.0;
			unsigned pulsesPrimary = 0, pulsesVernier = 0;
		} rcsUse;
		double RCSPropellantTotal( void ) const;// kg in the three tanks of the RCS
		/** @return file of the log of the hydraulics (APUs, aerosurfaces, brakes; see FlightLog.h), NULL if the option FlightDataLog is off */
		flightlog::Writer* HydLog( void );
		/** @return file of the log of the rotation (angular rate at the changes of the c.g. and of the inertia, see FlightLog.h), NULL if the option FlightDataLog is off */
		flightlog::Writer* RotLog( void );
		/** @return file of the log of the electrical power system (buses, fuel cells, AC, loads, events), NULL if the option FlightDataLog is off */
		flightlog::Writer* EpsLog( void );
		/** @return file of the log of the flight (NAV: position, speed, attitude, loads; MM: major modes; MSG, CW: the fault messages and the alarms; TOUCHDOWN, STOP), NULL if the option FlightDataLog is off */
		flightlog::Writer* NavLog( void );
		/** @return file of the log of the propellant of the RCS and of the OMS (a line every minute of simulated time), NULL if the option FlightDataLog is off */
		flightlog::Writer* RcsLog( void );
		/** Event diagnostics in the RCS log: source of a command and the full TransitionDAP decision state. */
		void LogRCSCommand( const char* source, int axis, double level );
		double GetETSepThrustStart( void ) const;
		bool HasETSepReleased( void ) const;
		bool HasETSepAutoJets( void ) const;
		double GetTransitionRCSTorque( int axis, int sign, double level );
		VECTOR3 ChooseOrbitVernierCommands( const VECTOR3& error, const VECTOR3& limits, double simdt );
		VECTOR3 GetETSepPendingRates( double simdt );
		void LogTransitionCommand( int axis, double level, double rate, double predicted, double limit, double pendingTime, double pendingAccel );
		/** Writes a fault message of the software (class 2 or 3) and a caution and warning alarm (kind: "PRI", "BU", "SM") in the log of the flight */
		void LogFaultMessage( unsigned int cwclass, const char* text );
		void LogAlarm( const char* kind );
		/** Writes a payload operation (a latch system takes a payload in or lets it go: the arm, the latches of the bay, a docking mechanism) in the log of the flight */
		void LogPayload( const char* latch, const char* payload, double mass, bool attached );
		/** Writes an event of a docking port (ring-out, ring-in, capture, hard-mate, unlatch, undock) and the name of the target in the log of the flight */
		void LogDocking( const char* event, const char* target );
		/** Writes the angles of the joints of the arm [deg] (shoulder yaw and pitch, elbow pitch, wrist pitch, yaw, roll) and the payload that it holds, in the log of the flight */
		void LogArm( const double joints[6], const char* payload );
		/** Called by the landing gear at every step with the weight on the wheels of the three gears: writes the touchdown and the end of the rollout in the log of the flight */
		void LogLanding( bool nlg, bool lmg, bool rmg );
	private:
		flightlog::Writer hydLogFile;
		flightlog::Writer rotLogFile;
		StepProfiler stepProfiler;
		flightlog::Writer epsLogFile;
		flightlog::Writer navLogFile;
		flightlog::Writer rcsLogFile;
		double navLogTime = -1.0e9;// [s] simulated time of the last NAV line
		double rcsLogTime = -1.0e9;
		unsigned int navLogMM = 0xFFFFFFFFu;// major mode of the last line MM
		flightdiag::DiagState* flightDiag = NULL;// side-by-side PASS/BFS diagnostics state (allocated lazily when FlightDataLog is on)
		FlightAcceptance* acceptance = NULL;
		bool acceptanceChecked = false;
		void RunFlightAcceptance( double simt, double simdt );
		double lastSinkRate = 0.0, lastGroundSpeed = 0.0, lastAirspeed = 0.0;// of the step before (the contact of the wheels takes them away)
		bool touchedDown = false, rolloutEnded = false;
		double lastWheelsOnTime = -1.0e9;// [s] simulation time of the last step with a wheel on the ground
		static constexpr double GO_AROUND_AIR_TIME = 10.0;// [s] in the air after a touchdown: a go-around, not a bounce
		void LogFlightData( double simt );
		/** The runway that the entry software flies to: its name (blanks replaced by '_') and the position of the vehicle in the runway coordinates [ft] (x along the runway, y to the right, z down); only the entry, the approach and the landing set them */
		void RunwayPosition( char* name, size_t size, double& x, double& y, double& z, dps::SimpleGPCSystem* src = NULL ) const;
		void RunReportOnExit( void );
		double rotLogTime = -1.0e9;// [s] simulated time of the last ROT line
		VECTOR3 rotLogRates = {0.0, 0.0, 0.0};// [rad/s] angular rate of the last ROT line
		int rcsFeed[rcsjets::COUNT];// source of the propellant of every jet (rcsvalves::Source), set by the valves of the panels O7 and O8
		uint64_t rcsUnfed = 0;// jets without propellant (their valves are closed): they do not work
		uint64_t rcsDry = 0;// jets whose tank is empty: they do not work, and the jets are selected again without them (the deselection of the jets)
		uint64_t rcsLoggedSelection = 0;// last selected set written as an RCS_SELECT event
		double rcsCmdTime[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};// [s] time that the DAP commanded the rotation (pitch, yaw, roll) and the translation (x, y, z), total
		double omsRcsUsed[2] = {0.0, 0.0};// [kg] taken from the left and right OMS pods by the jets
		bool omsRcsAlarm[2] = {false, false};
		void ApplyRCSFeed( int jet );// the thruster draws from its source
		class RCSFeed* pRCSFeed = NULL;
		eps::PowerSystem* pPowerSystem = NULL;
		eps::PRSD* pPRSD = NULL;
		CabinLighting* pCabinLighting = NULL;
	public:
		/** The valves say where the propellant of a jet comes from (rcsvalves::Source). No source: the jet does not work. */
		void SetRCSJetFeed( int jet, int source );
		int GetRCSJetFeed( int jet ) const {return ((jet >= 0) && (jet < rcsjets::COUNT)) ? rcsFeed[jet] : -1;}
		class RCSFeed* GetRCSFeed( void ) const {return pRCSFeed;}

		/** Motors of the payload retention latches that run now, by payload (PL SEL 1 to 3) and motor, for the electrical power system. */
		void GetPayloadLatchMotors( double motors[3][2] ) const;
		/** Payloads that are in the bay (attached to the orbiter and not held by the arm), for the electrical power system. */
		int GetPayloadsInBay( void ) const;
		/** The electrical power system (voltages of the buses, power of the loads). */
		eps::PowerSystem* GetPowerSystem( void ) const {return pPowerSystem;}
		/** The vessel has power on a DC bus (or the power is not modelled): the lamps, the displays, the cameras and the cabin equipment are dark and dead without it. */
		bool DcPowerAvailable( void ) const;
		/** The master timing unit has power (ESS 1BC or ESS 2CA); true if the power is not modelled. */
		bool MtuPowered( void ) const;
		eps::PRSD* GetPRSD( void ) const {return pPRSD;}
		CabinLighting* GetCabinLighting( void ) const {return pCabinLighting;}
		/** @return propellant that the aft RCS took from an OMS pod (0 = left, 1 = right) through the interconnect [kg] */
		double GetOMSRCSUsed( int pod ) const {return ((pod >= 0) && (pod < 2)) ? omsRcsUsed[pod] : 0.0;}
		/** @return propellant resource: 0 = left OMS, 1 = right OMS, 2 = forward RCS, 3 = aft left RCS, 4 = aft right RCS (for the displays) */
		PROPELLANT_HANDLE GetPropellantTank( int tank ) const;
		bool RCSRailsConsume( double dt, double kgPerHour );// the DAP on rails subtracts the mean propellant use of the hold from the RCS tanks; false if there is not enough
		/** Jet that does not work (it is not selected) or that works again. */
		void SetJetFailed( int jet, bool failed );
		bool IsJetFailed( int jet ) const { return (rcsFailed & rcsjets::Bit( jet )) != 0; }
		/** Time [s] that the rotation (pitch, yaw, roll) and the translation (x, y, z) were commanded (total, for the log of the DAP). */
		void RCSCommandTimes( double t[6] ) const { for (int i = 0; i < 6; i++) t[i] = rcsCmdTime[i]; }

		/**
		 * Wrapper for AddAnimationComponent
		 * MGROUP_TRANSFORM passed MUST be allocated with new and will be deleted by Atlantis destructor
		 */
		ANIMATIONCOMPONENT_HANDLE AddManagedAnimationComponent(UINT anim, double state0, double state1,
			MGROUP_TRANSFORM *trans, ANIMATIONCOMPONENT_HANDLE parent = NULL);

		void IgniteSRBs();

		void SeparateBoosters (double met);
		void SeparateTank (void);

		// Communication thru T0 umbilical
		virtual void SetGMTLO( double GMTLO );
		virtual void SetGMTLOSetCommandFlag( bool val );
		virtual void SetLPSCountdownHoldFlag( bool val );
		virtual void SetLPSGoForAutoSequenceStartFlag( bool val );
		virtual void SetLPSGoForEngineStartFlag( bool val );
		virtual void SetResumeCountCommandFlag( bool val );
		virtual bool GetRSCountdownHoldFlag( void ) const;
		virtual bool GetLaunchSequenceAbortFlag( void ) const;
		virtual void PSN4( void );
		virtual void SetSSMEActPos( int num, double Ppos, double Ypos );
		virtual unsigned int GetHoldFlags( void ) const;
		virtual double GetHydSysPress( int sys ) const;

		virtual bool HydraulicsOK( void ) const;

		virtual int GetHeTankPress( int sys ) const;
		virtual int GetHeRegPress( int sys ) const;
		virtual void HeFillTank( int sys, double mass );
		virtual PROPELLANT_HANDLE GetLH2Tank( void ) const;
		virtual PROPELLANT_HANDLE GetLOXTank( void ) const;
		virtual double GetLOXManifPress( void ) const;
		virtual double GetLH2ManifPress( void ) const;

		gcCore* D3D9( void ) const;
		UINT OVmesh( void ) const;
		dps::MasterTimingUnit* MTU( void ) const;
		virtual T0UmbilicalReference* T0UmbRef( void ) const;
		APU* GetAPU( int apu ) const;
		/** @return the water spray boiler of the hydraulic system (1 to 3), or NULL */
		class WSB* GetWSB( int system ) const;
		MPM_Base* GetPortMPM( void ) const;
		MPM_Base* GetStarboardMPM( void ) const;
		VideoControlUnit* GetVCU( void ) const;
		ATTACHMENTHANDLE GetHDP( void ) const;
		VISHANDLE Get_vis( void ) const;
		DEVMESHHANDLE GetOVDevMesh( void ) const;
		int Get_status( void ) const;
		int GetVCMode( void ) const;
		AtlantisSubsystemDirector* SubsystemDirector( void ) const;

		/**
		 * Bridge function between MPS and ET to "deliver" GO2 and GH2 for
		 * tank pressurization. Note that no actual mass is sent from the
		 * MPS to the ET, but the mass is directly decreased from the
		 * propellant in the ET.
		 * @param[in]	GOXmass	mass of gaseous oxygen (in kg)
		 * @param[in]	GH2mass mass of gaseous hydrogen (in kg)
		 */
		void ETPressurization( double GOXmass, double GH2mass );

		/**
		 * Function called by MPS to "flow" mass from the ET to the MPS manifold.
		 */
		void UpdateMPSManifold( void );

		/**
		 * @param engine 0 for Left, 1 for Right
		 * @param pitch angle in degrees (relative to null position)
		 * @param yaw angle in degrees (relative to null position)
		 */
		void GimbalOMS( unsigned int engine, double pitch, double yaw );

		/**
		 * @param engine 0 for Left, 1 for Right
		 * @param level OMS engine thrust level (0, 1)
		 */
		void SetOMSThrustLevel( unsigned short usEng, double level );
		double GetOMSThrustLevel( unsigned short usEng ) const;

		void DefineTouchdownPoints();
};

VECTOR3 CalcOMSThrustDir(unsigned int side, double pitch, double yaw);

#endif // !__ATLANTIS_H
