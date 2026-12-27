/******* SSV File Modification Notice *******
Date         Developer
2020/03/29   GLS
2020/04/01   GLS
2020/06/20   GLS
2021/01/20   GLS
2021/06/18   GLS
2021/08/23   GLS
2021/08/24   GLS
2022/09/29   GLS
********************************************/
#include "MasterEventsController.h"
#include <Orbitersdk.h>
#include "Atlantis.h"
#include "../T0UmbilicalReference.h"
#include "eps/PowerSystem.h"
#include "ParameterValues.h"
#include <cassert>
#include <map>
#include <cstdio>


namespace
{
	// PIC latches shared by the redundant MECs of ONE vessel (not process-wide across vessels, and saved in the scenario)
	struct MecPicLatches {bool srm = false, t0 = false, srb = false; int refs = 0;};
	std::map<const Atlantis*, MecPicLatches> g_mecPicLatches;
}


MasterEventsController::MasterEventsController( AtlantisSubsystemDirector* _director, const string& _ident, short nID ):AtlantisSubsystem( _director, _ident )
{
	assert( (nID >= 1) && (nID <= 2) && "MasterEventsController::MasterEventsController.nID" );
	ID = nID;
	PIC_ET_SEP = false;
	g_mecPicLatches[STS()].refs++;

	for (int i = 0; i < CRsize; i++) CR[i] = false;
	return;
}

MasterEventsController::~MasterEventsController( void )
{
	auto it = g_mecPicLatches.find( STS() );
	if (it != g_mecPicLatches.end())
	{
		it->second.refs--;
		if (it->second.refs <= 0) g_mecPicLatches.erase( it );
	}
}

bool MasterEventsController::IsMecPowered( void ) const
{
	if (!power.IsSet()) return false;
	const eps::PowerSystem* ps = STS()->GetPowerSystem();
	return (ps == NULL) || ps->MecPowerOk( ID - 1 );
}

bool MasterEventsController::OnParseLine( const char* line )
{
	if (_strnicmp( line, "MEC_PIC ", 8 )) return false;
	int srm = 0, t0 = 0, srb = 0, et = 0;
	if (sscanf_s( line + 8, "%d %d %d %d", &srm, &t0, &srb, &et ) == 4)
	{
		MecPicLatches& l = g_mecPicLatches[STS()];
		l.srm = (srm != 0);
		l.t0 = (t0 != 0);
		l.srb = (srb != 0);
		PIC_ET_SEP = (et != 0);
	}
	return true;
}

void MasterEventsController::OnSaveState( FILEHANDLE scn ) const
{
	const MecPicLatches& l = g_mecPicLatches[STS()];
	char buf[64];
	sprintf_s( buf, sizeof( buf ), "%d %d %d %d", l.srm ? 1 : 0, l.t0 ? 1 : 0, l.srb ? 1 : 0, PIC_ET_SEP ? 1 : 0 );
	oapiWriteScenario_string( scn, "MEC_PIC", buf );
}

void MasterEventsController::Realize( void )
{
	DiscreteBundle* pBundle = BundleManager()->CreateBundle( "O17_MEC", 2 );
	power.Connect( pBundle, ID - 1 );
	return;
}

void MasterEventsController::OnPreStep( double simt, double simdt, double mjd )
{
	if (!IsMecPowered()) return;

	MecPicLatches& pic = g_mecPicLatches[STS()];
	// issue sep commands from PreStep so vessel states are set correctly

	if (CR[SRB_IGNITION_ARM] && CR[SRB_IGNITION_FIRE_1] && CR[SRB_IGNITION_FIRE_2])
	{
		if (!pic.srm)
		{
			pic.srm = true;
			STS()->IgniteSRBs();
			if (STS()->T0UmbRef() != NULL) STS()->T0UmbRef()->FireHDPPICs();
			oapiWriteLog( "MEC: SRM IGNITION, HDP, ETVAS, ETVAS lanyard PICs fired" );
		}
	}

	if (CR[T0_UMB_RELEASE_ARM] && CR[T0_UMB_RELEASE_FIRE_1] && CR[T0_UMB_RELEASE_FIRE_2])
	{
		if (!pic.t0)
		{
			pic.t0 = true;
			if (STS()->T0UmbRef() != NULL) STS()->T0UmbRef()->FireT0UmbilicalPICs();
			oapiWriteLog( "MEC: T0 UMB PICs fired" );
		}
	}

	if (CR[SRB_SEP_ARM] && CR[SRB_SEP_FIRE_1] && CR[SRB_SEP_FIRE_2])
	{
		if (!pic.srb && (STS()->Get_status() < STATE_STAGE2))
		{
			pic.srb = true;
			STS()->SeparateBoosters( STS()->GetMET() );
			oapiWriteLog( "MEC: SRB SEP PICs fired" );
		}
	}

	if (CR[ETORB_STRUCT_SEP_ARM] && CR[ETORB_STRUCT_SEP_FIRE_1] && CR[ETORB_STRUCT_SEP_FIRE_2])
	{
		if (!PIC_ET_SEP)
		{
			PIC_ET_SEP = true;
			// The redundant MECs belong to one vessel, while another vessel may perform its own separation.
			if (!STS()->HasETSepReleased())
			{
				STS()->SeparateTank();
				oapiWriteLog( "MEC: ET SEP PICs fired" );
			}
		}
	}
	return;
}

/*void MasterEventsController::SetNonCriticalCmd( unsigned int cmd )
{
	return;
}

void MasterEventsController::ResetNonCriticalCmd( unsigned int cmd )
{
	return;
}*/

void MasterEventsController::SetCriticalCmd( unsigned short cmd )
{
	if (!IsMecPowered()) return;

	switch (cmd)
	{
		case MEC_CR_SRB_IGNITION_ARM:
			CR[SRB_IGNITION_ARM] = true;
			break;
		case MEC_CR_SRB_IGNITION_FIRE_1:
			CR[SRB_IGNITION_FIRE_1] = true;
			break;
		case MEC_CR_SRB_IGNITION_FIRE_2:
			CR[SRB_IGNITION_FIRE_2] = true;
			break;
		case MEC_CR_SRB_SEP_ARM:
			CR[SRB_SEP_ARM] = true;
			break;
		case MEC_CR_SRB_SEP_FIRE_1:
			CR[SRB_SEP_FIRE_1] = true;
			break;
		case MEC_CR_SRB_SEP_FIRE_2:
			CR[SRB_SEP_FIRE_2] = true;
			break;
		case MEC_CR_ETORB_STRUCT_SEP_ARM:
			CR[ETORB_STRUCT_SEP_ARM] = true;
			break;
		case MEC_CR_ETORB_STRUCT_SEP_FIRE_1:
			CR[ETORB_STRUCT_SEP_FIRE_1] = true;
			break;
		case MEC_CR_ETORB_STRUCT_SEP_FIRE_2:
			CR[ETORB_STRUCT_SEP_FIRE_2] = true;
			break;
		case MEC_CR_T0_UMB_RELEASE_ARM:
			CR[T0_UMB_RELEASE_ARM] = true;
			break;
		case MEC_CR_T0_UMB_RELEASE_FIRE_1:
			CR[T0_UMB_RELEASE_FIRE_1] = true;
			break;
		case MEC_CR_T0_UMB_RELEASE_FIRE_2:
			CR[T0_UMB_RELEASE_FIRE_2] = true;
			break;
	}
	return;
}

void MasterEventsController::MasterResetCmd( void )
{
	if (!IsMecPowered()) return;

	for (int i = 0; i < CRsize; i++) CR[i] = false;
	//oapiWriteLog( "MEC: MASTER RESET" );
	return;
}
