/****************************************************************************
  This file is part of Space Shuttle Vessel

  APU subsystem definition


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
2021/06/06   GLS
2021/07/03   GLS
2021/08/23   GLS
2021/08/24   GLS
2021/10/23   GLS
2021/12/30   GLS
2022/01/10   GLS
2022/02/16   GLS
2022/07/24   GLS
2022/09/29   GLS
2022/10/09   GLS
2022/10/21   GLS
********************************************/
/****************************************************************************
  This file is part of Space Shuttle Ultra

  APU simulation definition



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
#ifndef __APU_H
#define __APU_H


#include "AtlantisSubsystem.h"
#include "Dispersion.h"
#include "APUModel.h"
#include <DiscInPort.h>
#include <DiscOutPort.h>
#include <Sensor.h>


inline constexpr double APU_FUEL_TANK_MASS = 350.0;
// Max APU Fuel tank mass [lbm]
inline constexpr double APU_FUEL_TANK_FLOWRATE[2] = {3.25/60.0, 1.5/60.0};
// APU fuel consumption rate(lbm/sec)

using namespace discsignals;


/**
 * Water tank of the injector cooling of the three APUs (one tank, 21 minutes of flow of one valve).
 * The APUs ask for the water with the lines 0 to 2 of the bundle APU_INJ_WATER and read the lines 3 to 5 (there is water).
 */
class APUInjectorWater: public AtlantisSubsystem
{
public:
	APUInjectorWater(AtlantisSubsystemDirector* _director, const string& _ident);
	~APUInjectorWater();

	bool SingleParamParseLine() const override {return true;};
	void Realize() override;
	void OnPreStep(double simt, double simdt, double mjd) override;
	void OnSaveState(FILEHANDLE scn) const override;
	bool OnParseLine(const char* line) override;

	/** Water left [s of flow of one valve]. */
	double GetWater( void ) const {return water;}

private:
	double water;
	DiscInPort cmd[3];
	DiscOutPort ok[3];
};


class APU: public AtlantisSubsystem
{
public:
	APU(AtlantisSubsystemDirector* _director, const string& _ident, int _ID);
	~APU();

	//functions for CRT MFD APU/HYD display
	virtual double GetHydraulicPressure() const;
	virtual double GetFuelLevel() const;
	virtual double GetAPUSpeed() const;
	/** Temperatures [F]: injector branch, fuel pump and gas generator valve module. */
	double GetInjectorTemperature() const {return th.injector;}
	double GetPumpTemperature() const {return th.pump;}
	double GetValveTemperature() const {return th.valve;}
	/** True if the APU was destroyed (detonation of the hydrazine, uncontained overspeed). */
	bool IsFailed() const {return failed;}
	/** True if the destroyed APU leaks hydrazine (while the FUEL TK VLV switch is in OPEN and there is fuel). */
	bool IsLeaking() const {return leaking && (FuelMass[0] > 0.0);}
	/** True if the hydrazine, the oil and the hydraulic fluid of the destroyed APU burn in the aft compartment. */
	bool IsBurning() const {return burning;}
	bool IsCooling() const {return coolingTime > 0.0;}
	bool SingleParamParseLine() const override {return true;};
	double GetSubsystemMass() const override;
	void Realize() override;

	void OnPreStep(double simt, double simdt, double mjd) override;
	void OnPostStep(double simt, double simdt, double mjd) override;
	void OnPropagate(double simt, double simdt, double mjd) override;

	void OnSaveState(FILEHANDLE scn) const override;
	bool OnParseLine(const char* line) override;

	typedef enum {OFF, START, ON, SHUTDOWN} APU_STATE;
private:
	bool ReadyToStart() const;
	enum FailMode {FAIL_SEIZED, FAIL_EXPLOSION, FAIL_FIRE};
	/** Destroys the APU. An explosion has a bang and a leak of the fuel; a fire (damage of another APU) has a leak only; the seized bearings none. */
	void Fail( const char* reason, FailMode mode = FAIL_SEIZED, bool collateral = true );
	void SpreadDamage( bool explosion );// destroys another APU that works
	void StartFire( const char* reason );// the hydrazine that leaks burns (in the air)
	void UpdateFire( double simt, double simdt, bool leakNow, double leakedLb );// ignition, the fuel of the fire, its end, random fire of the option
	void UpdateEffects( double simdt, bool leakNow );// flash, fire, smoke and vapour seen from outside
	void CreateEffects( void );// streams and light (when they are needed the first time)

	int ID;

	double FuelMass[2];
	double HydraulicPressure[2];
	disp::Noise pumpNoise;// noise of the pressure of the pump
	double pumpWander = 0.0;// [psi] slow variation of the pressure of the pump (noise)
	double pumpWanderTime = -100.0;
	double FuelPress[2];
	double APUSpeed[2];

	APU_STATE State;

	double timeSinceStart;// since the start command [s]
	bool autoShutdownLatch;// the controller closed the fuel tank isolation valves (auto shutdown), until the APU OPERATE switch is in OFF
	bool overspeedShutdown;// the last auto shutdown was an overspeed: the APU must not be restarted
	bool failed;// destroyed
	bool leaking = false;// the lines are broken: the hydrazine leaks while the fuel tank isolation valves are open
	double leakFactor = 1.0, leakTime = 0.0;// relative rate of the leak of this failure, time of leak [s]
	double leakJitter = 0.0, leakJitterTime = -10.0;
	bool leakFireChecked = false;// the check of the fire that spreads to another APU was done
	bool burning = false;// the hydrazine that leaks burns (needs air)
	apumodel::BayFire bay;// what burns in the compartment of this APU
	double explodeIn = -1.0;// training scenario ("Explode <s>"): [s] until the APU explodes (in the air or not); negative: none
	double boomTime = 0.0, debrisTime = 0.0;// [s] left of the flash and of the smoke of an explosion
	PSTREAM_HANDLE psFlash = NULL, psFire = NULL, psSmoke = NULL, psVapor = NULL;
	double lvFlash = 0.0, lvFire = 0.0, lvSmoke = 0.0, lvVapor = 0.0;// levels of the streams
	LightEmitter* fxLight = NULL;
	int failure;// failure for tests (scenario): 0 = none, 1 = the speed falls (underspeed), 2 = the speed rises (overspeed)
	apumodel::Thermal th;
	bool thermalLoaded;
	double coolingTime;// continuous time of injector cooling [s]
	int hydLogKey[10] = {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1};// flight data log: switches and state of the last line
	double hydLogTime = -1000.0;

	DiscInPort APU_Run, APU_HydPumpPress;
	DiscInPort APU_CntlrPwr, APU_FuelTankValves;
	DiscInPort APU_InjectorCool, APU_SpeedHigh, APU_AutoShutdownEnable;
	DiscInPort WSB_Ready;
	DiscOutPort WSB_Speed, WSB_PumpNorm;// speed of the APU and pressure of the main pump, for the heat of the hydraulic fluid and of the lube oil
	DiscInPort WSB_HydOk, WSB_Seize, WSB_OilTemp;// the hydraulic system holds the pressure, the bearings seized, temperature of the lube oil (100 F per volt)
	DiscInPort InjectorWaterOk;
	DiscOutPort InjectorWaterCmd;
	DiscOutPort APU_HydraulicPress;
	DiscOutPort APU_ReadyToStart;
	DiscOutPort APU_UnderspeedLight, APU_OverspeedLight;

	Sensor FuTkPress;
	Sensor InjTemp, PumpTemp, ValveTemp;
	Sensor OilTemp;// lube oil (OIL IN TEMP)
	Sensor HYD_MN_PMP_P[3];// A, B, C
};

#endif //__APU_H
