/****************************************************************************
  This file is part of Space Shuttle Vessel

  Orbit DAP definition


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
2020/05/10   GLS
2020/06/20   GLS
2021/07/03   GLS
2021/08/23   GLS
2021/08/24   GLS
2022/06/10   GLS
2022/06/23   GLS
2022/08/05   GLS
2022/09/29   GLS
2022/12/23   GLS
2022/12/28   GLS
2026/04/05   indy91
2026/10/14   google0101-ryan
********************************************/
#ifndef _dps_ORBITDAP_H_
#define _dps_ORBITDAP_H_


#include "../SimpleGPCSoftware.h"
#include "../../../FlightLog.h"
#include <PIDControl.h>
#include <discsignals.h>


namespace dps
{
const unsigned int convert[69] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2};

struct AttManeuver
{
	typedef enum {MNVR, LVLH_TRK, UP} TYPE; // Inertial or preburn maneuver, LVLH, universal pointing
	bool IsValid = false;
	MATRIX3 tgtMatrix; // target attitude (rotation matrix) in right-handed frame (LVLH or M50, as appropriate)
	TYPE Type = MNVR;// never undefined: the log of the flight reads it (an index of a table) before any maneuver is set
};

struct DAPConfig
{
	double PRI_ROT_RATE, PRI_ATT_DB, PRI_RATE_DB, PRI_ROT_PLS, PRI_COMP, PRI_TRAN_PLS;
	int PRI_P_OPTION, PRI_Y_OPTION; //0=ALL, 1=NOSE, 2=TAIL
	double ALT_RATE_DB, ALT_ON_TIME, ALT_DELAY;
	int ALT_JET_OPT, ALT_JETS;
	double VERN_ROT_RATE, VERN_ATT_DB, VERN_RATE_DB, VERN_ROT_PLS, VERN_COMP;
	int VERN_CNTL_ACC;

	DAPConfig& operator = (const DAPConfig& rhs) {
		// copy all values from other config into this one
		PRI_ROT_RATE=rhs.PRI_ROT_RATE;
		PRI_ATT_DB=rhs.PRI_ATT_DB;
		PRI_RATE_DB=rhs.PRI_RATE_DB;
		PRI_ROT_PLS=rhs.PRI_ROT_PLS;
		PRI_COMP=rhs.PRI_COMP;
		PRI_TRAN_PLS=rhs.PRI_TRAN_PLS;
		PRI_P_OPTION=rhs.PRI_P_OPTION;
		PRI_Y_OPTION=rhs.PRI_Y_OPTION;
		ALT_RATE_DB=rhs.ALT_RATE_DB;
		ALT_ON_TIME=rhs.ALT_ON_TIME;
		ALT_DELAY=rhs.ALT_DELAY;
		ALT_JET_OPT=rhs.ALT_JET_OPT;
		ALT_JETS=rhs.ALT_JETS;
		VERN_ROT_RATE=rhs.VERN_ROT_RATE;
		VERN_ATT_DB=rhs.VERN_ATT_DB;
		VERN_RATE_DB=rhs.VERN_RATE_DB;
		VERN_ROT_PLS=rhs.VERN_ROT_PLS;
		VERN_COMP=rhs.VERN_COMP;
		VERN_CNTL_ACC=rhs.VERN_CNTL_ACC;

		return *this;
	}
};

class RHC_SOP;
class THC_SOP;
class StateVectorSoftware;
class UniversalPointing;

/**
 * Controls shuttle's attitude during orbital flight.
 * Also performs OMS TVC.
 * All calculations are done using right-handed matrices in M50 frame.
 */
class OrbitDAP : public SimpleGPCSoftware
{
public:
	typedef enum {RCS, LEFT_OMS, RIGHT_OMS, BOTH_OMS} CONTROL_MODE;
	typedef enum {PRI, ALT, VERN} DAP_MODE;
	typedef enum {A, B} DAP_SELECT;
	typedef enum {AUTO, INRTL, LVLH, FREE} DAP_CONTROL_MODE;
	typedef enum {DISC_RATE, ROT_PULSE} ROT_MODE;
	typedef enum {NORM, TRANS_PULSE} TRANS_MODE;
private:
	class ContactSwitch
	{
			bool q;
			bool s;
		public:
			ContactSwitch(){ q = false; s = false; }
			~ContactSwitch(){};

			void Set( bool i ){ s = i & !q; q = i; }
			bool Get( void ){ return s; }
	};

	PIDControl OMSTVCControlP, OMSTVCControlY, OMSTVCControlR;
	VECTOR3 OMSTrim;
	VECTOR3 OMSAttBias;// attitude correction for OMS TVC c.g. pointing
	CONTROL_MODE ControlMode;

	DAP_MODE DAPMode;
	DAP_SELECT DAPSelect;
	DAP_CONTROL_MODE DAPControlMode;
	ROT_MODE RotMode[3];
	TRANS_MODE TransMode[3]; // 0=X, 1=Y, 2=Z

	int editDAP; // -1=None, 0=A, 1=B
	int editDAPProfile;
	int activeAProfile, activeBProfile; // 0-14, specifies profile within either A or B
	DAPConfig DAPConfiguration[3][15]; //0=A, 1=B, 2=Edit

	// values change depending on DAP mode selected
	// initialized in Realize() function
	double degRotPulse, TransPulse;
	double degRotRate, degAttDeadband, degRateDeadband;

	bool RotatingAxis[3];
	bool NullingRates[3];
	bool RotPulseInProg[3];
	bool TransPulseInProg[3];
	VECTOR3 TransPulseDV; //negative DV for pulses along negative axes

	VECTOR3 degReqdRates;
	VECTOR3 degNullRates; // rates (in body axis frame) required to null rotation
	MATRIX3 attErrorMatrix;
	enum {MNVR_OFF, MNVR_IN_PROGRESS, MNVR_COMPLETE} ManeuverStatus;
	bool onRails = false;// the attitude is held by the program, without the jets (high time acceleration)

	// flight data log (see LogFlight): state of the last line written
	flightlog::Writer flightLog;
	int flightLogKey[13] = {};
	char flightLogProfile[400] = "";
	double flightLogTime = 0.0, flightLogFuel = 0.0, flightLogOnP = 0.0, flightLogOnV = 0.0;
	double flightLogCmd[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};// command times (rotation p, y, r and translation x, y, z) at the last DATA line
	unsigned flightLogPulsesP = 0, flightLogPulsesV = 0;
	// ActiveManeuver is whatever attitude is currently being held (in AUTO, INRTL or LVLH)
	// Cur/FutManeuver are maneuvers loaded using UNIV PTG; in AUTO mode, Active and Cur maneuvers are always (check this) the same
	AttManeuver ActiveManeuver, CurManeuver;
	double mnvrCompletionMET; // MET when current maneuver will be complete
	double lastUpdateTime; // time when null rates and final inertial attitude was last estimated for TRK maneuver

	//VECTOR3 radCurrentOrbiterAtt;
	MATRIX3 curM50Matrix;
	VECTOR3 radAngularVelocity, degAngularVelocity; // in Orbiter body axis frame
	//VECTOR3 GlobalPos;
	double OrbiterMass;
	VECTOR3 PMI;
	VECTOR3 Torque;

	bool bFirstStep;
	double lastStepdt;
	bool rhcWasOut = false;// the hand controller was out of the detent in the last step (log of the release)
	double rhcLogTime = -1000.0;// [s] time of the last line of the log of the release
	double rhcReleaseTime = -1000.0;// [s] time of the last release of the hand controller
	// trace of the jets in the flight log (see LogTrace): what the last step of SetRates saw and commanded
	VECTOR3 lastRateLimits = _V( 0.0, 0.0, 0.0 );// [deg/s] limits of the rate error in the last step
	VECTOR3 lastRotLevels = _V( 0.0, 0.0, 0.0 );// level of the rotation jets that the last step commanded (of the DAP, without the reduction with time acceleration; 0: none)
	double traceLastCommand = -1000.0;// [s] time of the last step with a jet commanded
	// the firing that a command starts goes on for the minimum on-time of the valve (0.08 s) even if the next step does not command it: the rate that it still gives is in the rate of the DAP
	double rotOnTime[3] = {0.0, 0.0, 0.0};// [s] time that the rotation command of the axis has been on without a break
	double rotPendingTime[3] = {0.0, 0.0, 0.0};// [s] time of the firing that is still to come
	double rotPendingAccel[3] = {0.0, 0.0, 0.0};// [deg/s^2] angular acceleration of that firing
	double traceLastLine = -1000.0;// [s] time of the last line of the trace
	unsigned int traceLines = 0;// lines written (the trace has a limit)

	VECTOR3 ATT_ERR; // attitudes in degrees in M50 frame

	VECTOR3 RATE_EST; // Body angular rate estimate [deg/s]

	//PCT
	bool PCTArmed;
	bool PCTActive;
	double PCTStartTime;

	DiscOutPort RotThrusterCommands[3];
	DiscOutPort TransThrusterCommands[3]; // 0=X, 1=Y, 2=Z

	ContactSwitch cdrspdbkthrot;
	ContactSwitch pltspdbkthrot;
	ContactSwitch cdrbodyflap;
	ContactSwitch sparepbi;

	StateVectorSoftware* pStateVector;
	UniversalPointing* pUniversalPointing;
	RHC_SOP *pRHC_SOP;
	THC_SOP *pTHC_SOP;
public:
	explicit OrbitDAP(SimpleGPCSystem* pGPC);
	virtual ~OrbitDAP();

	void InitOMSTVC( const VECTOR3& Trim, CONTROL_MODE Mode );
	void UseOMSTVC( CONTROL_MODE Mode );
	void UseRCS();

	DAP_CONTROL_MODE GetDAPMode() const;
	double GetDAPRate() const;
	double GetDAPDeadband() const;
	VECTOR3 Get_RATE_EST() const;
	bool Get_Preburn_Mnvr_In_Progress() const;
	bool IsManeuverComplete() const {return ManeuverStatus == MNVR_COMPLETE;}

	/**
	 * Starts maneuver to INRTL attitude.
	 * Maneuver will start as soon as AUTO is selected.
	 * Currently only needed for OMSBurnSoftware class (to manuver to burn att).
	 * \param degINRTLAtt Attitude (in degrees) in M50 frame in standard PRY order
	 */
	void ManeuverToINRTLAttitude(const VECTOR3& degINRTLAtt);

	// Start Universal Pointing maneuver
	void ManeuverToUPAttitude();

	// Stop Universal Pointing maneuver
	void CancelManeuver();

	void Realize() override;

	void OnPreStep(double simt, double simdt, double mjd) override;

	bool OnMajorModeChange(unsigned int newMajorMode) override;

	bool OnParseLine(const char* keyword, const char* value) override;
	void OnSaveState(FILEHANDLE scn) const override;

	VECTOR3 GetAttitudeErrors( void ) const;
	/** The total angle [deg] still to turn to the attitude of the command (the Euler errors above are not one-valued near 180 deg). */
	double GetAttitudeErrorAngle( void ) const {double angle; VECTOR3 axis; AttitudeErrorAngle( angle, axis ); return angle;}
	bool GetTimeToAttitude( double& time ) const;

	bool ItemInput( int item, const char* Data );
	void OnPaint( vc::MDU* pMDU ) const;

private:
	/**
	 * Updates variables with current attitude data.
	 * Data from Orbitersim is converted to appropriate right-handed frame.
	 */
	void GetAttitudeData();

	void LoadCurINRTLManeuver(const MATRIX3& tgtMatrixM50);
	void StartCurManeuver();
	void StartManeuver(const MATRIX3& tgtAtt, AttManeuver::TYPE type);
	void StartLVLHHold();
	bool acquiringLVLHRate = false;

	/**
	 * Determines rates due to RHC input.
	 * Returns true if RHC is out of detent.
	 */
	bool GetRHCRequiredRates();
	/**
	 * Fires translation thrusters based on THC input
	 */
	void HandleTHCInput(double simdt);

	/**
	 * Calculates required rotation rates based on rotation around Euler axis.
	 * Does not compensate for rotation of reference frame.
	 */
	void CalcEulerAxisRates();
	/**
	 * Calculates rotation rates based on errors in each individual axis.
	 * Adjusts rates to compenstate for rotation of reference frame.
	 * \param degNullRatesLocal Rotation rate (in Orbiter body frame) required to maintain constant attitude.
	 */
	void CalcMultiAxisRates(const VECTOR3& degNullRatesLocal, double simdt);
	/**
	 * Rate limits [deg/s] of the three axes: the rate error under which the jets of an axis are not fired.
	 * @param assumeRotating true: the limits of an axis that rotates (the least rate error that corrects an attitude error), whatever the state of the axis
	 */
	VECTOR3 RateLimits( double simdt, bool assumeRotating ) const;

	void SetRates(const VECTOR3 &degRates, double simdt);
	double FiringAcceleration( int axis, double level ) const;// [deg/s^2] angular acceleration of the jets that a rotation command of the level (of the DAP, 1/3, 2/3, 1; vernier 0.1) fires
	void UpdateFiringPrediction( double simdt );// after the commands of the step: the part of the firings that is still to come
	void LogRHC( double simt );// flight data log: the pushes and the releases of the hand controller, and the rates in the seconds after a release
	bool RHCOutOfDetent( int axis ) const;// the stick of the hand controller is out of the detent in the axis
	bool ManeuverArrived( void ) const;// the attitude is near the target and the rates are near the rates of the target: the maneuver is over, the hold takes the rest
	void LogTrace( double simt, double simdt );// flight data log: the steps with a jet commanded (the rate error, its limits and the command), to find the chatter of the jets
	/** The total angle [deg] still to turn and the axis of that turn (pitch, yaw, roll). */
	void AttitudeErrorAngle( double& angle, VECTOR3& axis ) const;
	void LogFlight( void );// flight data log: DAP configuration and state when they change, data of the hold every 30 s
	/** @return true if the DAP holds the attitude of this axis (AUTO, or the DISC RATE mode of rotation); in the PULSE mode it holds only the rate (open loop, as the real DAP) */
	bool HoldsAttitude( int axis ) const;
	static double RailsGain( double simdt );// [1/s] of the attitude error to the rate of the vessel on the rails
	void SetBodyRates( const VECTOR3& degRates );// the angular rate of the vessel from the rates of the axes of the DAP
	bool HoldOnRails( double simdt );// attitude hold by the program without the jets at a high time acceleration; false if the jets hold

	void OMSTVC(const VECTOR3 &AttErr, double SimDT);

	void ArmPCT( void );
	void DisarmPCT( void );
	void StartPCT();
	void StopPCT();
	void PCTControl(double simt);

	/**
	 * Updates DAP parameters with values from currently selected DAP configuration
	 */
	void UpdateDAPParameters();

	/**
	* Sets DAP light commands in COMPOOL.
	*/
	void CommandDAPLights( void );
	/**
	 * Handles DAP PBI being pressed.
	 */
	void DAP_PBI_Press( void );

	double CalcManeuverCompletionTime(const MATRIX3& curM50Matrix, const MATRIX3& tgtLVLHMatrix, const MATRIX3& curLVLHMatrix, double degOrbitalRate) const;

	/*** Vector/Matrix manipulation functions ***/
	/**
	 * Returns rotation matrix to convert from LVLH to M50 frame
	 */
	MATRIX3 GetCurrentLVLHRefMatrix() const;
	/**
	 * Returns rotation matrix representing current attitude in LVLH frame
	 */
	MATRIX3 GetCurrentLVLHAttMatrix() const;

	int GetCurrentProfile(int item);
};

}

#endif// _dps_ORBITDAP_H_
