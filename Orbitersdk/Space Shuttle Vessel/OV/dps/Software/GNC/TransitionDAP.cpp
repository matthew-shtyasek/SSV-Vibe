/******* SSV File Modification Notice *******
Date         Developer
2020/03/29   GLS
2020/04/07   GLS
2020/06/20   GLS
2020/08/24   GLS
2021/01/20   GLS
2021/08/23   GLS
2021/08/24   GLS
2021/10/23   GLS
2021/12/30   GLS
2022/03/24   GLS
2022/03/26   GLS
2022/08/05   GLS
2022/08/15   GLS
2022/09/29   GLS
2022/12/23   GLS
********************************************/
#include "TransitionDAP.h"
#include "../../../Atlantis.h"
#include "SSME_Operations.h"
#include "../../../RCSMath.h"
#include "../../../SSVOptions.h"
#include <MathSSV.h>
#include "../../../ParameterValues.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <stdexcept>


namespace dps
{

	constexpr double MINUSZ_TARGET_DV_NOM = 1.2192;// m/s (4 fps)
	constexpr double MINUSZ_TARGET_DV_TAL = 3.3528;// m/s (11 fps)
	constexpr double MINUSZ_TARGET_DT_RTLS = 10;// sec


	TransitionDAP::TransitionDAP( SimpleGPCSystem *_gpc ):SimpleGPCSoftware( _gpc, "TransitionDAP" )
	{
		MinusZTranslation = false;

		ETSepMinusZDV = 0;
		ETSepMinusZDT = -1;
		return;
	}

	TransitionDAP::~TransitionDAP( void )
	{
		return;
	}

	void TransitionDAP::OnPostStep( double simt, double simdt, double mjd )
	{
		if (ReadCOMPOOL_IS( SCP_MECO_CONFIRMED ) == 1)
		{
			WriteCOMPOOL_IS( SCP_FWD_DAP_AUTO_LT, 1 );
			WriteCOMPOOL_IS( SCP_FWD_ROT_ROLL_DISC_LT, 1 );
			WriteCOMPOOL_IS( SCP_FWD_ROT_PITCH_DISC_LT, 1 );
			WriteCOMPOOL_IS( SCP_FWD_ROT_YAW_DISC_LT, 1 );
		}
		// TRNS_RECON suppresses ROT_JET_CMD for DRIFT_TIME from SEP_MINUSZ_CMD.
		if ((etSepDriftUntil >= 0.0) && (simt >= etSepDriftUntil))
		{
			etSepDriftUntil = -1.0;
			ClearRotationPrediction();
			oapiWriteLogV( "ETSEP_DRIFT_END simt=%.6f", simt );
		}
		if (MinusZTranslation && !etSepReleaseSeen && STS()->HasETSepReleased())
		{
			etSepReleaseSeen = true;
			// The mated vehicle's remaining angular impulse estimate no longer applies.
			ClearRotationPrediction();
		}
		// HACK conflicting info about which flag does what
		if (pSSME_Operations->GetZeroThrustFlag() == true)
		{
			// hold attitude
			if (etSepDriftUntil < 0.0)
			{
				if (!(MinusZTranslation && (GetMajorMode() == 103))) NullRates( simdt );
				else if (simt >= etSepNextRotation)
				{
					NullRates( simdt );
					etSepNextRotation = simt + rcsjets::ETSEP_DAP_PERIOD;
				}
			}
			else for (auto& command : RotThrusterCommands) command.ResetLine();

			if (MinusZTranslation == true)
			{
				// fire cmd
				ZTransCommand.SetLine( -1.0f );

				if (GetMajorMode() == 601)
				{
					// RTLS
					if (ETSepMinusZDT == -1) ETSepMinusZDT = simt + MINUSZ_TARGET_DT_RTLS;

					if (ETSepMinusZDT <= simt)
					{
						ZTransCommand.ResetLine();
						MinusZTranslation = false;
						SetMajorMode( 602 );

						oapiWriteLog( "-Z Translation terminated" );
					}
				}
				else if (0)// TODO add TAL abort flag
				{
					// TAL
					VECTOR3 ThrustVector;
					STS()->GetThrustVector( ThrustVector );
					ETSepMinusZDV += (ThrustVector.y / STS()->GetMass()) * simdt;

					if (ETSepMinusZDV >= MINUSZ_TARGET_DV_TAL)
					{
						ZTransCommand.ResetLine();
						MinusZTranslation = false;
						SetMajorMode( 104 );

						oapiWriteLog( "-Z Translation terminated" );
					}
				}
				else
				{
					// NOM
					VECTOR3 ThrustVector;
					STS()->GetThrustVector( ThrustVector );
					ETSepMinusZDV += (ThrustVector.y / STS()->GetMass()) * simdt;

					if (ETSepMinusZDV >= MINUSZ_TARGET_DV_NOM)
					{
						ZTransCommand.ResetLine();
						MinusZTranslation = false;
						etSepDVComplete = true;
						STS()->LogRCSCommand( "ET_SEP_MINUSZ", 5, 0.0 );
						oapiWriteLog( "-Z Translation terminated" );
						oapiWriteLogV( "ETSEP_DV_COMPLETE dv_mps=%.6f mass_kg=%.3f released=%d", ETSepMinusZDV, STS()->GetMass(), STS()->HasETSepReleased() ? 1 : 0 );
						if (!STS()->HasETSepReleased())
						{
							WriteCOMPOOL_IS( SCP_ET_AUTO_SEP_INHIBIT_CREW_ALERT, 1 );
							oapiWriteLog( "(SSV_OV) [WARNING] ETSEP_DV_COMPLETE_WITHOUT_RELEASE: -Z stopped, MM103 retained" );
						}
					}
				}
			}
			else
			{
				// TODO man control?
			}
			if (etSepDVComplete && STS()->HasETSepReleased())
			{
				etSepDVComplete = false;
				ResetETSepRotation( "translation complete" );
				WriteCOMPOOL_IS( SCP_ET_AUTO_SEP_INHIBIT_CREW_ALERT, 0 );
				SetMajorMode( 104 );
			}
		}
		return;
	}

	void TransitionDAP::Realize( void )
	{
		DiscreteBundle* pBundle = BundleManager()->CreateBundle( "THRUSTER_CMD", 16 );
		RotThrusterCommands[0].Connect( pBundle, 0 );
		RotThrusterCommands[1].Connect( pBundle, 1 );
		RotThrusterCommands[2].Connect( pBundle, 2 );
		ZTransCommand.Connect( pBundle, 5 );

		pSSME_Operations = dynamic_cast<SSME_Operations*> (FindSoftware( "SSME_Operations" ));
		assert( (pSSME_Operations != NULL) && "TransitionDAP::Realize.pSSME_Operations" );
		return;
	}

	bool TransitionDAP::OnMajorModeChange( unsigned int newMajorMode )
	{
		switch (newMajorMode)
		{
			//case 102:
			case 103:
			//case 104:// TAL only?
				return true;
			default:
				if (MinusZTranslation || etSepDVComplete || (etSepDriftUntil >= 0.0)) CancelETSepTranslation();
				return false;
		}
	}

	void TransitionDAP::ReadILOADs( const std::map<std::string,std::string>& ILOADs )
	{
		driftTime = -1.0;
		const auto it = ILOADs.find( "DRIFT_TIME" );
		if (it != ILOADs.end())
		{
			try
			{
				size_t end = 0;
				const double value = std::stod( it->second, &end );
				if (std::isfinite( value ) && (value >= 0.0) && (it->second.find_first_not_of( " \t\r\n", end ) == std::string::npos)) driftTime = value;
			}
			catch (const std::invalid_argument&) {}
			catch (const std::out_of_range&) {}
		}
		if (driftTime < 0.0) oapiWriteLog( "(SSV_OV) [WARNING] ETSEP DRIFT_TIME I-LOAD missing or invalid; rotation control remains enabled; separation timing is unverified" );
	}

	void TransitionDAP::MinusZTranslationCommand( double simt )
	{
		if (MinusZTranslation || etSepDVComplete) return;
		MinusZTranslation = true;
		ETSepMinusZDV = 0.0;
		ETSepMinusZDT = -1.0;
		etSepReleaseSeen = false;
		etSepDVComplete = false;
		etSepDriftUntil = -1.0;
		// DRIFT_TIME starts at SEP_MINUSZ_CMD receipt, before the valve or separation delays.
		if (GetMajorMode() == 103)
		{
			ClearRotationPrediction();
			if (driftTime > 0.0)
			{
				etSepDriftUntil = simt + driftTime;
				for (unsigned int i = 0; i < 3; i++)
				{
					RotThrusterCommands[i].ResetLine();
					lastLoggedCommand[i] = 0.0;
				}
				oapiWriteLogV( "ETSEP_DRIFT_BEGIN simt=%.6f duration_s=%.6f end_simt=%.6f", simt, driftTime, etSepDriftUntil );
			}
			else if (driftTime < 0.0) oapiWriteLog( "(SSV_OV) [WARNING] ETSEP_DRIFT_UNKNOWN: DRIFT_TIME unavailable; rotation control remains enabled" );
			else oapiWriteLogV( "ETSEP_DRIFT_ZERO simt=%.6f", simt );
			if (pSSME_Operations->GetZeroThrustFlag()) ZTransCommand.SetLine( -1.0f );
		}
		STS()->LogRCSCommand( "ET_SEP_MINUSZ", 5, -1.0 );

		oapiWriteLog( "-Z Translation comanded" );
		return;
	}

	void TransitionDAP::ClearRotationPrediction()
	{
		etSepNextRotation = -1.0;
		for (unsigned int i = 0; i < 3; i++)
		{
			rotPendingAccel[i] = 0.0;
			rotPendingTime[i] = 0.0;
			rotOnTime[i] = 0.0;
		}
	}

	void TransitionDAP::ResetETSepRotation( const char* reason )
	{
		if (etSepDriftUntil >= 0.0) oapiWriteLogV( "ETSEP_DRIFT_INTERRUPTED reason=%s planned_end_simt=%.6f", reason, etSepDriftUntil );
		etSepDriftUntil = -1.0;
		for (unsigned int i = 0; i < 3; i++)
		{
			RotThrusterCommands[i].ResetLine();
			lastLoggedCommand[i] = 0.0;
		}
		ClearRotationPrediction();
		etSepReleaseSeen = false;
	}

	void TransitionDAP::CancelETSepTranslation()
	{
		ZTransCommand.ResetLine();
		MinusZTranslation = false;
		etSepDVComplete = false;
		ETSepMinusZDV = 0.0;
		ETSepMinusZDT = -1.0;
		ResetETSepRotation( "cancel or mode change" );
		STS()->LogRCSCommand( "ET_SEP_MINUSZ", 5, 0.0 );
	}

	void TransitionDAP::NullRates( double simdt )
	{
		const VECTOR3 PRI_LIMITS = _V(0.005, 0.005, 0.005);

		VECTOR3 rates;
		STS()->GetAngularVel( rates );
		rates = _V( rates.x, -rates.y, rates.z ) * DEG; // convert from Orbitersim to body axis frame

		const double timeAcc = rcsmath::ThrustReduction( oapiGetTimeAcceleration() );// the time acceleration (1 in real time)
		const double MaxThrusterLevel = 1.0/timeAcc;
		const double mass = STS()->GetMass();
		const bool coordinated = MinusZTranslation && (GetMajorMode() == 103);
		VECTOR3 PMI;
		STS()->GetPMI(PMI);
		const VECTOR3 coordinatedPrediction = coordinated ? rates + STS()->GetETSepPendingRates( simdt ) : rates;

		for(unsigned int i=0;i<3;i++)
		{
			// Use the moment of the jets that the vessel actually selects, not the old approximate constants.
			const VECTOR3 predicted = coordinated ? coordinatedPrediction : rates + _V( rotPendingAccel[0]*rotPendingTime[0], rotPendingAccel[1]*rotPendingTime[1], rotPendingAccel[2]*rotPendingTime[2] );
			const int correctionSign = predicted.data[i] > 0.0 ? -1 : 1;
			const double fullTorque = coordinated ? STS()->GetTransitionRCSTorque( i, correctionSign, 1.0 ) : rcsjets::RotationTorque( i, 1.0 );
			double limit = max(PRI_LIMITS.data[i], 0.5*RotationRateChange(mass, PMI.data[i], fullTorque/timeAcc, simdt));
			if (oapiGetTimeAcceleration() <= 1.0)
			{
				// A limit finer than the shortest firing produces a limit cycle, not finer control. This is a rate limit
				// imposed by the impulse of the hardware; the attitude deadband is not changed.
				const double minimumTorque = coordinated ? STS()->GetTransitionRCSTorque( i, correctionSign, 1.0/3.0 ) : fullTorque*rcsjets::SmallestFiringRatio( i );
				const double minPulse = RotationRateChange(mass, PMI.data[i], minimumTorque, rcsmath::MIN_PULSE);
				if (limit < minPulse) limit = minPulse;
			}

			// With frames shorter than 0.08 s the vessel still feels the firing that has already started. Count its
			// remaining impulse before asking for another one (the approach of OrbitDAP::SetRates/UpdateFiringPrediction).
			const double error = -predicted.data[i];
			double command = 0.0;
			if(abs(error)>limit)
			{
				double thrusterLevel = MaxThrusterLevel;
				const double scale = abs(error)/limit;
				if(scale < 2) thrusterLevel = MaxThrusterLevel/3.0;
				else if(scale < 5) thrusterLevel = MaxThrusterLevel*(0.667);
				RotThrusterCommands[i].SetLine(static_cast<float>(thrusterLevel*sign(error)));
				command = thrusterLevel*sign(error);

				const double level = thrusterLevel*sign(error);
				const double dapLevel = fabs( thrusterLevel )*timeAcc;// torque before the thrust reduction at time acceleration
				const double torque = coordinated ? 0.0 : rcsjets::RotationTorque( i, dapLevel );
				const double accel = sign(level)*RotationRateChange(mass, PMI.data[i], torque, 1.0)/timeAcc;
				if (sign(accel) != sign(rotPendingAccel[i])) rotOnTime[i] = 0.0;
				rotOnTime[i] += simdt;
				rotPendingAccel[i] = accel;
				rotPendingTime[i] = (std::max)(0.0, rcsmath::MIN_PULSE-rotOnTime[i]);
			}
			else
			{
				RotThrusterCommands[i].ResetLine();
				rotOnTime[i] = 0.0;
				rotPendingTime[i] = (std::max)(0.0, rotPendingTime[i]-simdt);
			}
			if (command != lastLoggedCommand[i])
			{
				lastLoggedCommand[i] = command;
				STS()->LogTransitionCommand( i, command, rates.data[i], predicted.data[i], limit, rotPendingTime[i], rotPendingAccel[i] );
			}
		}
	}
}
