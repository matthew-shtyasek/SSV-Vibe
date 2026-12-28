#include "SMDisplays.h"
#include "../../IDP.h"
#include "../../../vc/MDU.h"
#include "../../../Atlantis.h"
#include "../../../RMS.h"
#include "../../../APU.h"
#include "../../../eps/PowerSystem.h"
#include "../../../WSB.h"
#include "../../../AtlantisSubsystemDirector.h"
#include "../PageGrid.h"
#include "../DPSPageBuilders.h"
#include <cstdio>


namespace dps
{
	SMDisplays::SMDisplays( SimpleGPCSystem* _gpc ):GeneralDisplays( _gpc, "SMDisplays" )
	{
		RMS_SEL = 1;
		ptgInh = ptgOvrd = rngMin = false;
		return;
	}

	SMDisplays::~SMDisplays()
	{
	}

	void SMDisplays::Realize( void )
	{
		DiscreteBundle* pBundle = BundleManager()->CreateBundle( "BFCCRT", 3 );
		dipBFCCRTDisplay.Connect( pBundle, 0 );// ON
		dipBFCCRTSelect[0].Connect( pBundle, 1 );// 3+1
		dipBFCCRTSelect[1].Connect( pBundle, 2 );// 1+2
		pBundle = BundleManager()->CreateBundle( "KU_GNC", 8 );
		dipKuCmdEl.Connect( pBundle, 5 );
		dipKuCmdAz.Connect( pBundle, 6 );
		dipKuDesValid.Connect( pBundle, 7 );
		pBundle = BundleManager()->CreateBundle( "KU_GNC2", 8 );
		dipKuActEl.Connect( pBundle, 0 );
		dipKuActAz.Connect( pBundle, 1 );
		dopRngMin.Connect( pBundle, 2 );
		dopPtgInh.Connect( pBundle, 3 );
		dopPtgOvrd.Connect( pBundle, 4 );
	}

	bool SMDisplays::OnMajorModeChange( unsigned int newMajorMode )
	{
		// always running
		return true;
	}

	bool SMDisplays::ItemInput( int spec, int item, const char* Data )
	{
		switch (spec)
		{
			case 94:
				return ItemInput_SM_SPEC94_PASS( item, Data );
			case 95:
				return ItemInput_SM_DISP95_PASS( item, Data );
			case dps::MODE_UNDEFINED:
				switch (GetMajorMode())
				{
					case 201:
						return ItemInput_SM_ANTENNA_PASS( item, Data );
					case 202:
						return ItemInput_SM_PLBAYDOORS_PASS( item, Data );
				}
		}
		return false;
	}

	bool SMDisplays::ItemInput_SM_SPEC94_PASS( int item, const char* Data )
	{
		if (item == 1)
		{
			RMS_SEL = 1;
		}
		else if (item == 2)
		{
			RMS_SEL = 2;
		}
		else
		{
			// only the port RMS is simulated
			if (RMS_SEL != 1) return false;
			RMS* pRMS = STS()->GetRMS();
			if (pRMS == NULL) return false;
			return pRMS->PDRSItemInput( item, Data );
		}
		return true;
	}

	bool SMDisplays::ItemInput_SM_DISP95_PASS( int item, const char* Data )
	{
		RMS* pRMS = STS()->GetRMS();
		if (pRMS == NULL) return false;
		return pRMS->PDRSOverrideItem( item, Data );
	}

	bool SMDisplays::ItemInput_SM_ANTENNA_PASS( int item, const char* Data )
	{
		// the items without data that act on the simulation; the self test, the O/I reset, the TDRS and S-band items are not simulated (illegal entry)
		if (strlen( Data ) != 0) return false;
		switch (item)
		{
			case 11:// GPC PTG ENA
			case 12:// INH
			case 13:// OVRD
				ptgInh = (item == 12);
				ptgOvrd = (item == 13);
				if (ptgInh) dopPtgInh.SetLine(); else dopPtgInh.ResetLine();
				if (ptgOvrd) dopPtgOvrd.SetLine(); else dopPtgOvrd.ResetLine();
				return true;
			case 16:// RDR RNG AUTO
			case 17:// MIN: the range search of the GPC mode is limited to 2400 ft
				rngMin = (item == 17);
				if (rngMin) dopRngMin.SetLine(); else dopRngMin.ResetLine();
				return true;
		}
		return false;
	}

	bool SMDisplays::ItemInput_SM_PLBAYDOORS_PASS( int item, const char* Data )
	{
		if (item > 17) return false;
		if (item < 3)
		{
			if (item == 1)
			{
				WriteCOMPOOL_IS( SCP_CSBB_POWER_ON_OFF_ITEM, 0x0001 );
			}
			else
			{
				WriteCOMPOOL_IS( SCP_CSBB_POWER_ON_OFF_ITEM, 0x0002 );
			}
			WriteCOMPOOL_IS( SCP_CSBB_POWER_ON_OFF_FLAG, 1 );
		}
		else
		{
			if (item < 14)
			{
				if (item == 3)
				{
					if (ReadCOMPOOL_IS( SCP_CSBB_CONTROL_SWITCH_POS_INDIC ) == 0)
					{
						WriteCOMPOOL_IS( SCP_CSBB_AUTO_MODE_ITEM, ReadCOMPOOL_IS( SCP_CSBB_AUTO_MODE_ITEM ) ^ 1 );
						WriteCOMPOOL_IS( SCP_CSBB_MANUAL_MODE_ITEM, 0 );
					}
					else
					{
						return false;
					}
				}
				else
				{
					unsigned short itembit = 1 << (item - 1);
					if (ReadCOMPOOL_IS( SCP_CSBB_CONTROL_SWITCH_POS_INDIC ) == 0)
					{
						WriteCOMPOOL_IS( SCP_CSBB_MANUAL_MODE_ITEM, ReadCOMPOOL_IS( SCP_CSBB_MANUAL_MODE_ITEM ) ^ itembit );
						WriteCOMPOOL_IS( SCP_CSBB_AUTO_MODE_ITEM, 0 );
					}
					else
					{
						if (((ReadCOMPOOL_IS( SCP_CSBB_MANUAL_MODE_ITEM ) & ~itembit) != 0) && ((ReadCOMPOOL_IS( SCP_CSBB_MANUAL_MODE_ITEM ) & itembit) == 0))
						{
							WriteCOMPOOL_IS( SCP_CSBB_MANUAL_MODE_ITEM, ReadCOMPOOL_IS( SCP_CSBB_MANUAL_MODE_ITEM ) | itembit );
							WriteCOMPOOL_IS( SCP_CSBB_AUTO_MODE_ITEM, 0 );
						}
						else
						{
							return false;
						}
					}
				}
			}
			else
			{
				if (item == 14)
				{
					if (ReadCOMPOOL_IS( SCP_CSBB_SWITCH_BYPASS_ITEM ) == 1)
					{
						WriteCOMPOOL_IS( SCP_CSBB_SWITCH_BYPASS_ITEM, 0 );
						WriteCOMPOOL_IS( SCP_CSBB_PBD_OPEN_ITEM, 0 );
						WriteCOMPOOL_IS( SCP_CSBB_PBD_STOP_ITEM, 0 );
						WriteCOMPOOL_IS( SCP_CSBB_PBD_CLOSE_ITEM, 0 );
					}
					else
					{
						WriteCOMPOOL_IS( SCP_CSBB_SWITCH_BYPASS_ITEM, 1 );
						WriteCOMPOOL_IS( SCP_CSBB_PBD_STOP_ITEM, 1 );
					}
				}
				else
				{
					if (ReadCOMPOOL_IS( SCP_CSBB_SWITCH_BYPASS_ITEM ) == 1)
					{
						if (item == 15)
						{
							WriteCOMPOOL_IS( SCP_CSBB_PBD_OPEN_ITEM, 1 );
							WriteCOMPOOL_IS( SCP_CSBB_PBD_STOP_ITEM, 0 );
							WriteCOMPOOL_IS( SCP_CSBB_PBD_CLOSE_ITEM, 0 );
						}
						else
						{
							if (item == 16)
							{
								WriteCOMPOOL_IS( SCP_CSBB_PBD_STOP_ITEM, 1 );
								WriteCOMPOOL_IS( SCP_CSBB_PBD_OPEN_ITEM, 0 );
								WriteCOMPOOL_IS( SCP_CSBB_PBD_CLOSE_ITEM, 0 );
							}
							else
							{
								WriteCOMPOOL_IS( SCP_CSBB_PBD_CLOSE_ITEM, 1 );
								WriteCOMPOOL_IS( SCP_CSBB_PBD_OPEN_ITEM, 0 );
								WriteCOMPOOL_IS( SCP_CSBB_PBD_STOP_ITEM, 0 );
							}
						}
					}
					else
					{
						return false;
					}
				}
			}
		}
		return true;
	}

	bool SMDisplays::OnPaint( int spec, vc::MDU* pMDU ) const
	{
		// BFS-driven IDPs are routed to GPC 5 by IDP::GetGPC(); PASS SM GPC does not blank by CRT name

		// APU/HYD: the temperatures that decide a restart of an APU, also after the landing
		if (spec == 86)
		{
			OnPaint_SM_SPEC86( pMDU );
			return true;
		}

		// the electrical power displays: FUEL CELLS and the first systems summary
		if ((spec == 69) || (spec == 78))
		{
			if (STS()->GetPowerSystem() == NULL) return false;
			if (spec == 69) OnPaint_SM_SPEC69( pMDU );
			else OnPaint_SM_DISP78( pMDU );
			return true;
		}
		if (spec == 79)
		{
			OnPaint_SM_DISP79( pMDU );
			return true;
		}
		if (spec == 87)
		{
			OnPaint_SM_DISP87( pMDU );
			return true;
		}

		switch (GetMajorMode() / 100)
		{
			case 2:
				switch (spec)
				{
					case 94:
						OnPaint_SM_SPEC94_PASS( pMDU );// PDRS CONTROL
						return true;
					case 95:
						OnPaint_SM_DISP95_PASS( pMDU );// PDRS OVERRIDE
						return true;
					case 96:
						OnPaint_SM_DISP96_PASS( pMDU );// PDRS FAULTS
						return true;
					case 97:
						OnPaint_SM_DISP97_PASS( pMDU );// PL RETENTION
						return true;
					case 169:
						OnPaint_SM_DISP169_PASS( pMDU );// PDRS STATUS
						return true;
					case dps::MODE_UNDEFINED:
						switch (GetMajorMode())
						{
							case 201:
								OnPaint_SM_ANTENNA_PASS( pMDU );// ANTENNA
								return true;
							case 202:
								OnPaint_SM_PLBAYDOORS_PASS( pMDU );// PL BAY DOORS
								return true;
							default:
								return false;
						}
					default:
						return false;
				}
			default:
				return false;
		}
		return false;
	}

	void SMDisplays::OnPaint_SM_SPEC86( vc::MDU* pMDU ) const
	{
		PrintCommonHeader( "   APU/HYD", pMDU );

		// static parts (labels)
		pMDU->mvprint( 1, 3, "APU" );
		pMDU->mvprint( 21, 3, "1" );
		pMDU->mvprint( 29, 3, "2" );
		pMDU->mvprint( 37, 3, "3" );
		pMDU->mvprint( 1, 5, "SPEED          %" );
		pMDU->mvprint( 1, 6, "FUEL QTY       %" );
		pMDU->mvprint( 1, 7, "HYD PRESS    PSI" );
		pMDU->mvprint( 1, 9, "GG INJ T       F" );
		pMDU->mvprint( 1, 10, "FU PMP T       F" );
		pMDU->mvprint( 1, 11, "GGVM T         F" );
		pMDU->mvprint( 44, 9, "LIM 400" );
		pMDU->mvprint( 44, 10, "LIM 210" );
		pMDU->mvprint( 44, 11, "LIM 200" );
		pMDU->mvprint( 1, 13, "STATUS" );
		pMDU->mvprint( 1, 16, "RESTART: THE TEMPERATURES MUST BE UNDER THE" );
		pMDU->mvprint( 1, 17, "LIMITS; GG INJ T ABOVE 400 F: INJ COOL" );
		pMDU->mvprint( 1, 18, "3.5 MIN, THEN START" );

		// dynamic parts
		char cbuf[64];
		for (int i = 0; i < 3; i++)
		{
			const APU* apu = STS()->GetAPU( i + 1 );
			if (apu == NULL) continue;
			const unsigned short x = static_cast<unsigned short>(19 + (i * 8));
			sprintf_s( cbuf, sizeof( cbuf ), "%4.0f", apu->GetAPUSpeed() );
			pMDU->mvprint( x, 5, cbuf );
			sprintf_s( cbuf, sizeof( cbuf ), "%4.0f", 100.0 * apu->GetFuelLevel() / APU_FUEL_TANK_MASS );
			pMDU->mvprint( x, 6, cbuf );
			sprintf_s( cbuf, sizeof( cbuf ), "%4.0f", apu->GetHydraulicPressure() );
			pMDU->mvprint( x, 7, cbuf );
			sprintf_s( cbuf, sizeof( cbuf ), "%4.0f", apu->GetInjectorTemperature() );
			pMDU->mvprint( x, 9, cbuf, (apu->GetInjectorTemperature() > apumodel::LIMIT_INJECTOR_F) ? dps::DEUATT_OVERBRIGHT : 0 );
			sprintf_s( cbuf, sizeof( cbuf ), "%4.0f", apu->GetPumpTemperature() );
			pMDU->mvprint( x, 10, cbuf, (apu->GetPumpTemperature() > apumodel::LIMIT_PUMP_F) ? dps::DEUATT_OVERBRIGHT : 0 );
			sprintf_s( cbuf, sizeof( cbuf ), "%4.0f", apu->GetValveTemperature() );
			pMDU->mvprint( x, 11, cbuf, (apu->GetValveTemperature() > apumodel::LIMIT_VALVE_F) ? dps::DEUATT_OVERBRIGHT : 0 );

			const char* status = "OFF";
			if (apu->IsFailed()) status = apu->IsLeaking() ? "LEAK" : "FAIL";
			else if (apu->IsCooling()) status = "COOL";
			else if (apu->GetAPUSpeed() > 5.0) status = "RUN";
			else if (!apumodel::SafeToStart( apumodel::Thermal{apu->GetInjectorTemperature(), apu->GetPumpTemperature(), apu->GetValveTemperature(), 0.0, false} )) status = "HOT";
			pMDU->mvprint( x, 13, status, (apu->IsFailed()) ? dps::DEUATT_OVERBRIGHT : 0 );
		}
		return;
	}

	void SMDisplays::OnPaint_SM_SPEC69( vc::MDU* pMDU ) const
	{
		// layout of the SM SPEC 69 of USA007587 (figure of the fuel cells display), left part; the water lines, the purge lines and the substack voltages are not simulated
		PrintCommonHeader( "   FUEL CELLS", pMDU );

		const eps::PowerSystem* pEps = STS()->GetPowerSystem();
		const epsmodel::Eps& m = pEps->Model();
		pMDU->mvprint( 1, 3, "FC" );
		pMDU->mvprint( 1, 4, "VOLTS" );
		pMDU->mvprint( 1, 5, "AMPS" );
		pMDU->mvprint( 1, 7, "FLOW O2" );
		pMDU->mvprint( 6, 8, "H2" );
		pMDU->mvprint( 1, 9, "REAC O2" );
		pMDU->mvprint( 6, 10, "H2" );
		pMDU->mvprint( 1, 12, "STACK T" );
		pMDU->mvprint( 1, 13, "EXIT T" );
		pMDU->mvprint( 1, 14, "COOL T" );
		pMDU->mvprint( 6, 15, "P" );
		pMDU->mvprint( 3, 16, "PUMP" );
		pMDU->mvprint( 1, 17, "H2 PUMP" );
		pMDU->mvprint( 3, 18, "READY" );

		char cbuf[32];
		for (int k = 0; k < 3; k++)
		{
			const epsmodel::FuelCell& f = m.fc[k];
			const unsigned short x = static_cast<unsigned short>(14 + (k * 7));
			const bool run = f.on;
			sprintf_s( cbuf, sizeof( cbuf ), "%d", k + 1 );
			pMDU->mvprint( x + 4, 3, cbuf );
			sprintf_s( cbuf, sizeof( cbuf ), "%5.1f", run ? f.voltage : 0.0 );
			pMDU->mvprint( x, 4, cbuf );
			sprintf_s( cbuf, sizeof( cbuf ), "%5.0f", run ? f.current : 0.0 );
			pMDU->mvprint( x, 5, cbuf );
			sprintf_s( cbuf, sizeof( cbuf ), "%5.1f", run ? f.current * epsmodel::FC_O2_PER_AMP : 0.0 );
			pMDU->mvprint( x, 7, cbuf );
			sprintf_s( cbuf, sizeof( cbuf ), "%5.1f", run ? f.current * epsmodel::FC_H2_PER_AMP : 0.0 );
			pMDU->mvprint( x, 8, cbuf );
			const char* reac = pEps->ReacOpen( k ) ? "   OP" : "   CL";
			pMDU->mvprint( x, 9, reac );
			pMDU->mvprint( x, 10, reac );
			const double stack = epsmodel::FcStackTemp( f );
			sprintf_s( cbuf, sizeof( cbuf ), "%+5.0f", stack );
			pMDU->mvprint( x, 12, cbuf );
			// the exit and inlet of the coolant follow the warm-up of the stack between the ambient and the values of the displays of JSC
			const double warm = (stack - epsmodel::FC_AMBIENT_F) / (epsmodel::FC_STACK_F - epsmodel::FC_AMBIENT_F);
			sprintf_s( cbuf, sizeof( cbuf ), "%5.0f", epsmodel::FC_AMBIENT_F + ((epsmodel::FC_EXIT_F - epsmodel::FC_AMBIENT_F) * warm) );
			pMDU->mvprint( x, 13, cbuf );
			sprintf_s( cbuf, sizeof( cbuf ), "%5.0f", epsmodel::FC_AMBIENT_F + ((epsmodel::FC_COOLANT_IN_F - epsmodel::FC_AMBIENT_F) * warm) );
			pMDU->mvprint( x, 14, cbuf );
			const bool pump = run && pEps->CoolantPumpOk( k );
			sprintf_s( cbuf, sizeof( cbuf ), "%5.0f", pump ? epsmodel::FC_COOLANT_P : 0.0 );
			pMDU->mvprint( x, 15, cbuf, (run && !pump) ? dps::DEUATT_OVERBRIGHT : 0 );
			sprintf_s( cbuf, sizeof( cbuf ), "%5.1f", pump ? 0.4 : 0.0 );// [E] the status voltage of the pump (0.4 in the displays of JSC)
			pMDU->mvprint( x, 17, cbuf );
			pMDU->mvprint( x, 18, epsmodel::FcReady( f ) ? "  RDY" : "     " );
		}
		return;
	}

	void SMDisplays::OnPaint_SM_DISP78( vc::MDU* pMDU ) const
	{
		// layout of the SM SYS SUMM 1 of USA007587; the left part (smoke detectors, cabin, avionics) is not simulated yet
		PrintCommonHeader( " SM SYS SUMM 1", pMDU );

		const eps::PowerSystem* pEps = STS()->GetPowerSystem();
		const epsmodel::Eps& m = pEps->Model();
		pMDU->mvprint( 21, 3, "DC VOLTS" );
		pMDU->mvprint( 33, 3, "1/A  2/B  3/C" );
		pMDU->mvprint( 21, 4, "FC" );
		pMDU->mvprint( 21, 5, "MAIN" );
		pMDU->mvprint( 21, 6, "ESS" );
		pMDU->mvprint( 33, 7, " AB   BC   CA" );// pair groups AB, BC, CA; row j/3 = pair index of ControlBusVoltage(3*k+r)
		pMDU->mvprint( 21, 8, "CNTL 1" );
		pMDU->mvprint( 27, 9, "2" );
		pMDU->mvprint( 27, 10, "3" );
		pMDU->mvprint( 21, 11, "AC" );
		pMDU->mvprint( 25, 12, "VOLT A" );
		pMDU->mvprint( 31, 13, "B" );
		pMDU->mvprint( 31, 14, "C" );
		pMDU->mvprint( 21, 15, "AMPS A" );
		pMDU->mvprint( 31, 16, "B" );
		pMDU->mvprint( 31, 17, "C" );
		pMDU->mvprint( 21, 18, "FUEL CELL" );// body rows 2..23 only: row 24 is the red fault message line
		pMDU->mvprint( 21, 19, "AMPS" );
		pMDU->mvprint( 21, 20, "REAC VLV" );
		pMDU->mvprint( 21, 21, "STACK T" );
		pMDU->mvprint( 21, 22, "EXIT T" );
		pMDU->mvprint( 21, 23, "COOL P" );
		pMDU->mvprint( 1, 22, "TOTAL AMPS" );
		pMDU->mvprint( 1, 23, "KW" );
		// left ECLSS labels (COM SM SYS SUMM 1 layout): smoke/cabin/av bay sensors not modeled yet, labels shown without invented values
		pMDU->mvprint( 0, 3, "SMOKE" );
		pMDU->mvprint( 0, 4, "CABIN" );
		pMDU->mvprint( 0, 5, "L/R FD" );
		pMDU->mvprint( 0, 6, "AV BAY" );
		pMDU->mvprint( 4, 7, "2" );
		pMDU->mvprint( 4, 8, "3" );
		pMDU->mvprint( 0, 10, "PRESS" );
		pMDU->mvprint( 0, 11, "dP/dT" );
		pMDU->mvprint( 0, 12, "PPO2" );
		pMDU->mvprint( 0, 13, "FAN DP" );
		pMDU->mvprint( 0, 14, "HX OUT" );
		pMDU->mvprint( 0, 15, "O2 FLOW" );
		pMDU->mvprint( 0, 16, "N2 FLOW" );
		pMDU->mvprint( 0, 17, "IMU FAN" );
		pMDU->mvprint( 0, 18, "SS1" );
		pMDU->mvprint( 0, 19, "SS2" );
		pMDU->mvprint( 0, 20, "SS3" );

		char cbuf[32];
		// a star before a value: the bus is below the minimum voltage of the equipment
		auto volts = [&]( unsigned short x, unsigned short y, double v )
		{
			sprintf_s( cbuf, sizeof( cbuf ), "%4.1f", v );
			pMDU->mvprint( x, y, cbuf );
			if (v < epsmodel::BUS_MIN_V) pMDU->mvprint( x - 1, y, "*" );
		};
		double totalAmps = 0.0;
		for (int k = 0; k < 3; k++)
		{
			const epsmodel::FuelCell& f = m.fc[k];
			const unsigned short x = static_cast<unsigned short>(34 + (k * 5));
			volts( x, 4, f.on ? f.voltage : 0.0 );
			volts( x, 5, m.volt[epsmodel::N_MNA + k] );
			volts( x, 6, m.volt[epsmodel::N_ESS1BC + k] );
			// CNTL block cells (values and stars) are filled by BuildSmSumm1Cntl after the loop
			for (int p = 0; p < 3; p++)
			{
				const epsmodel::Inverter& iv = m.inv[(3 * k) + p];
				sprintf_s( cbuf, sizeof( cbuf ), "%4.0f", iv.acOn ? iv.vOut : 0.0 );
				pMDU->mvprint( x, static_cast<unsigned short>(12 + p), cbuf );
				sprintf_s( cbuf, sizeof( cbuf ), "%4.1f", iv.acOn ? iv.iOut : 0.0 );
				pMDU->mvprint( x, static_cast<unsigned short>(15 + p), cbuf );
			}
			const double amps = f.on ? f.current : 0.0;
			totalAmps += amps;
			sprintf_s( cbuf, sizeof( cbuf ), "%4.0f", amps );
			pMDU->mvprint( x, 19, cbuf );
			pMDU->mvprint( x, 20, pEps->ReacOpen( k ) ? "  OP" : "  CL" );
			const double stack = epsmodel::FcStackTemp( f );
			sprintf_s( cbuf, sizeof( cbuf ), "%+4.0f", stack );
			pMDU->mvprint( x - 1, 21, cbuf );
			const double warm = (stack - epsmodel::FC_AMBIENT_F) / (epsmodel::FC_STACK_F - epsmodel::FC_AMBIENT_F);
			sprintf_s( cbuf, sizeof( cbuf ), "%4.0f", epsmodel::FC_AMBIENT_F + ((epsmodel::FC_EXIT_F - epsmodel::FC_AMBIENT_F) * warm) );
			pMDU->mvprint( x, 22, cbuf );
			// nominal coolant loop pressure parameter of the EPS model [E] while pump works (normal body row 23, not the red fault line 24)
			sprintf_s( cbuf, sizeof( cbuf ), "%4.0f", (f.on && pEps->CoolantPumpOk( k )) ? epsmodel::FC_COOLANT_P : 0.0 );
			pMDU->mvprint( x, 23, cbuf );
		}
		sprintf_s( cbuf, sizeof( cbuf ), "%4.0f", totalAmps );
		pMDU->mvprint( 12, 22, cbuf );
		sprintf_s( cbuf, sizeof( cbuf ), "%4.0f", m.GeneratedPower() * 1.0e-3 );
		pMDU->mvprint( 12, 23, cbuf );
		// control buses from the shared pure builder (columns AB/BC/CA, rows CNTL 1..3, '*' left of a bus below 24.5 V)
		dps::PageGrid cg;
		dps::dpspages::BuildSmSumm1Cntl( cg, m );
		for (int r = 0; r < 3; r++)
		{
			char seg[20];
			memcpy( seg, &cg.r[8 + r][32], 19 );
			seg[19] = '\0';
			pMDU->mvprint( 32, static_cast<unsigned short>(8 + r), seg );
		}
		return;
	}

	void SMDisplays::OnPaint_SM_DISP79( vc::MDU* pMDU ) const
	{
		// layout per COM USA007587 figure usa007587_051r1 in body rows 2..16 (never touch fault row 24 or scratchpad row 25)
		PrintCommonHeader( " SM SYS SUMM 2", pMDU );
		const WSB* wsbs[3] = { STS()->GetWSB( 1 ), STS()->GetWSB( 2 ), STS()->GetWSB( 3 ) };
		const APU* apus[3] = { STS()->GetAPU( 1 ), STS()->GetAPU( 2 ), STS()->GetAPU( 3 ) };
		dps::PageGrid g;
		dps::dpspages::BuildSmSumm2( g, wsbs, apus );
		for (int y = 2; y < 24; y++)
		{
			char line[52];
			memcpy( line, g.r[y], 51 );
			line[51] = '\0';
			int last = 50;
			while ((last >= 0) && (line[last] == ' ')) last--;
			if (last < 0) continue;
			line[last + 1] = '\0';
			pMDU->mvprint( 0, static_cast<unsigned short>(y), line, dps::DEUATT_NORMAL );
		}
	}

	void SMDisplays::OnPaint_SM_DISP87( vc::MDU* pMDU ) const
	{
		// SM HYD THERMAL (DISP 87) layout after COM usa007587_068r1 in body rows 2..23 only (row 24 is red fault line)
		PrintCommonHeader( "  HYD THERMAL", pMDU );
		const APU* apus[3] = { STS()->GetAPU( 1 ), STS()->GetAPU( 2 ), STS()->GetAPU( 3 ) };
		const WSB* wsbs[3] = { STS()->GetWSB( 1 ), STS()->GetWSB( 2 ), STS()->GetWSB( 3 ) };
		dps::PageGrid g;
		dps::dpspages::BuildDisp87( g, apus, wsbs );
		for (int y = 2; y < 24; y++)
		{
			char line[52];
			memcpy( line, g.r[y], 51 );
			line[51] = '\0';
			int last = 50;
			while ((last >= 0) && (line[last] == ' ')) last--;
			if (last < 0) continue;
			line[last + 1] = '\0';
			pMDU->mvprint( 0, static_cast<unsigned short>(y), line, dps::DEUATT_NORMAL );
		}
	}

	void SMDisplays::OnPaint_SM_SPEC94_PASS( vc::MDU* pMDU ) const
	{
		PrintCommonHeader( "   PDRS CONTROL", pMDU );

		// static parts (labels)
		pMDU->mvprint( 0, 2, "RMS SEL:" );
		pMDU->mvprint( 5, 3, "PORT  1" );
		pMDU->mvprint( 5, 4, "STBD  2" );
		pMDU->mvprint( 2, 5, "3 PL ID" );
		pMDU->mvprint( 2, 6, "4 END EFF" );

		pMDU->mvprint( 20, 2, "RMS PWR" );
		pMDU->mvprint( 20, 3, "I/O ON 5" );
		pMDU->mvprint( 23, 4, "OFF 6" );
		pMDU->mvprint( 20, 6, "34 RMS S/N" );
		
		pMDU->mvprint( 43, 2, "ENA INH" );
		pMDU->mvprint( 32, 3, "SOFT STOP   7   8" );
		pMDU->mvprint( 32, 4, "AUTO BRAKE  9  10" );
		pMDU->mvprint( 32, 5, "POS ENC CK 11  12" );
		pMDU->mvprint( 32, 6, "POHS CNTL  28  29" );

		pMDU->mvprint( 21, 7, "AUTO MODES" );
		pMDU->mvprint( 5, 8, "1" );
		pMDU->mvprint( 13, 8, "2" );
		pMDU->mvprint( 21, 8, "3" );
		pMDU->mvprint( 29, 8, "4" );
		pMDU->mvprint( 3, 9, "13" );
		pMDU->mvprint( 11, 9, "14" );
		pMDU->mvprint( 19, 9, "15" );
		pMDU->mvprint( 27, 9, "16" );
		pMDU->mvprint( 36, 8, "17 START PT" );
		pMDU->mvprint( 39, 9, "LAST  PT" );

		pMDU->mvprint( 14, 11, "OPR CMD MODES / POR REF" );
		pMDU->mvprint( 2, 12, "END POS" );
		pMDU->mvprint( 15, 12, "END ATT" );
		pMDU->mvprint( 0, 13, "18 X" );
		pMDU->mvprint( 0, 14, "19 Y" );
		pMDU->mvprint( 0, 15, "20 Z" );
		pMDU->mvprint( 14, 13, "21 P" );
		pMDU->mvprint( 14, 14, "22 Y" );
		pMDU->mvprint( 14, 15, "23 R" );
		pMDU->mvprint( 27, 12, "24 PL INIT ID" );
		pMDU->mvprint( 27, 14, "CMD CK 25" );
		pMDU->mvprint( 27, 16, "POR DISPLAY 30" );

		pMDU->mvprint( 6, 17, "STO/DPY" );
		pMDU->mvprint( 1, 18, "MPM" );
		
		pMDU->mvprint( 5, 20, "LAT/REL/RDY" );
		pMDU->mvprint( 1, 21, "AFT" );
		pMDU->mvprint( 1, 22, "MID" );
		pMDU->mvprint( 1, 23, "FWD" );
		
		pMDU->mvprint( 31, 18, "ORB LD CMD REF" );
		pMDU->mvprint( 27, 19, "NORM  FLY-CAMR  FLY-PL" );
		pMDU->mvprint( 28, 20, "31" );
		pMDU->mvprint( 36, 20, "32" );
		pMDU->mvprint( 45, 20, "33" );
		
		pMDU->mvprint( 27, 22, "26 WR RANGE" );
		pMDU->mvprint( 27, 23, "AUTO BRAKE CK 27" );

		// dynamic parts
		pMDU->mvprint( 12, (RMS_SEL == 1) ? 3 : 4, "*" );

		if (RMS_SEL == 1)
		{
			// PORT RMS
			unsigned short msw_oa2_5_0 = ReadCOMPOOL_IS( SCP_OA2_IOM5_CH0_DATA );
			unsigned short msw_oa2_7_2 = ReadCOMPOOL_IS( SCP_OA2_IOM7_CH2_DATA );
			unsigned short msw_oa2_12_1 = ReadCOMPOOL_IS( SCP_OA2_IOM12_CH1_DATA );
			unsigned short msw_oa2_1_2 = ReadCOMPOOL_IS( SCP_OA2_IOM1_CH2_DATA );
			unsigned short msw_oa3_5_0 = ReadCOMPOOL_IS( SCP_OA3_IOM5_CH0_DATA );
			unsigned short msw_of1_6_2 = ReadCOMPOOL_IS( SCP_OF1_IOM6_CH2_DATA );
			unsigned short msw_oa3_10_2 = ReadCOMPOOL_IS( SCP_OA3_IOM10_CH2_DATA );
			unsigned short msw_of1_12_0 = ReadCOMPOOL_IS( SCP_OF1_IOM12_CH0_DATA );
			unsigned short msw_oa3_1_2 = ReadCOMPOOL_IS( SCP_OA3_IOM1_CH2_DATA );
			unsigned short msw_of1_4_2 = ReadCOMPOOL_IS( SCP_OF1_IOM4_CH2_DATA );
			unsigned short msw_of4_4_1 = ReadCOMPOOL_IS( SCP_OF4_IOM4_CH1_DATA );
			unsigned short msw_oa1_10_1 = ReadCOMPOOL_IS( SCP_OA1_IOM10_CH1_DATA );
			unsigned short msw_of4_5_2 = ReadCOMPOOL_IS( SCP_OF4_IOM5_CH2_DATA );
			unsigned short msw_oa1_12_0 = ReadCOMPOOL_IS( SCP_OA1_IOM12_CH0_DATA );
			unsigned short msw_of4_2_1 = ReadCOMPOOL_IS( SCP_OF4_IOM2_CH1_DATA );
			unsigned short msw_oa1_7_1 = ReadCOMPOOL_IS( SCP_OA1_IOM7_CH1_DATA );
			unsigned short msw_oa2_5_2 = ReadCOMPOOL_IS( SCP_OA2_IOM5_CH2_DATA );
			unsigned short msw_oa2_12_2 = ReadCOMPOOL_IS( SCP_OA2_IOM12_CH2_DATA );
			unsigned short msw_oa2_10_2 = ReadCOMPOOL_IS( SCP_OA2_IOM10_CH2_DATA );
			unsigned short msw_oa2_12_0 = ReadCOMPOOL_IS( SCP_OA2_IOM12_CH0_DATA );

			// STO/DPLY
			pMDU->mvprint( 0, 17, "PORT" );
			// MPM
			pMDU->mvprint( 6, 18, (msw_oa2_5_0 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 8, 18, (msw_oa2_7_2 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 10, 18, (msw_oa2_12_1 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 12, 18, (msw_oa2_1_2 & 0x0002) ? "1" : "0" );
			// LAT/REL/RDY
			// AFT
			pMDU->mvprint( 5, 21, (msw_oa3_5_0 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 7, 21, (msw_of1_6_2 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 9, 21, (msw_oa3_10_2 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 11, 21, (msw_of1_12_0 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 13, 21, (msw_oa3_1_2 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 15, 21, (msw_of1_4_2 & 0x0002) ? "1" : "0" );
			// MID
			pMDU->mvprint( 5, 22, (msw_of4_4_1 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 7, 22, (msw_oa1_10_1 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 9, 22, (msw_of4_5_2 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 11, 22, (msw_oa1_12_0 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 13, 22, (msw_of4_2_1 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 15, 22, (msw_oa1_7_1 & 0x0001) ? "1" : "0" );
			// FWD
			pMDU->mvprint( 5, 23, (msw_oa2_5_2 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 7, 23, (msw_oa2_12_2 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 9, 23, (msw_oa2_1_2 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 11, 23, (msw_oa2_7_2 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 13, 23, (msw_oa2_10_2 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 15, 23, (msw_oa2_12_0 & 0x0001) ? "1" : "0" );
		}
		else
		{
			// STBD RMS
			unsigned short msw_oa2_5_0 = ReadCOMPOOL_IS( SCP_OA2_IOM5_CH0_DATA );
			unsigned short msw_oa2_7_2 = ReadCOMPOOL_IS( SCP_OA2_IOM7_CH2_DATA );
			unsigned short msw_oa2_12_1 = ReadCOMPOOL_IS( SCP_OA2_IOM12_CH1_DATA );
			unsigned short msw_oa2_1_2 = ReadCOMPOOL_IS( SCP_OA2_IOM1_CH2_DATA );
			unsigned short msw_oa3_5_0 = ReadCOMPOOL_IS( SCP_OA3_IOM5_CH0_DATA );
			unsigned short msw_of1_6_2 = ReadCOMPOOL_IS( SCP_OF1_IOM6_CH2_DATA );
			unsigned short msw_oa3_10_2 = ReadCOMPOOL_IS( SCP_OA3_IOM10_CH2_DATA );
			unsigned short msw_of1_12_0 = ReadCOMPOOL_IS( SCP_OF1_IOM12_CH0_DATA );
			unsigned short msw_oa3_1_2 = ReadCOMPOOL_IS( SCP_OA3_IOM1_CH2_DATA );
			unsigned short msw_of1_4_2 = ReadCOMPOOL_IS( SCP_OF1_IOM4_CH2_DATA );
			unsigned short msw_of4_4_1 = ReadCOMPOOL_IS( SCP_OF4_IOM4_CH1_DATA );
			unsigned short msw_oa1_10_1 = ReadCOMPOOL_IS( SCP_OA1_IOM10_CH1_DATA );
			unsigned short msw_of4_5_2 = ReadCOMPOOL_IS( SCP_OF4_IOM5_CH2_DATA );
			unsigned short msw_oa1_12_0 = ReadCOMPOOL_IS( SCP_OA1_IOM12_CH0_DATA );
			unsigned short msw_of4_2_1 = ReadCOMPOOL_IS( SCP_OF4_IOM2_CH1_DATA );
			unsigned short msw_oa1_7_1 = ReadCOMPOOL_IS( SCP_OA1_IOM7_CH1_DATA );
			unsigned short msw_oa2_5_2 = ReadCOMPOOL_IS( SCP_OA2_IOM5_CH2_DATA );
			unsigned short msw_oa2_12_2 = ReadCOMPOOL_IS( SCP_OA2_IOM12_CH2_DATA );
			unsigned short msw_oa2_10_2 = ReadCOMPOOL_IS( SCP_OA2_IOM10_CH2_DATA );
			unsigned short msw_oa2_12_0 = ReadCOMPOOL_IS( SCP_OA2_IOM12_CH0_DATA );

			// STO/DPLY
			pMDU->mvprint( 0, 17, "STBD" );
			// MPM
			pMDU->mvprint( 6, 18, (msw_oa2_5_0 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 8, 18, (msw_oa2_7_2 & 0x0008) ? "1" : "0" );
			pMDU->mvprint( 10, 18, (msw_oa2_12_1 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 12, 18, (msw_oa2_1_2 & 0x0008) ? "1" : "0" );
			// LAT/REL/RDY
			// AFT
			pMDU->mvprint( 5, 21, (msw_oa3_5_0 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 7, 21, (msw_of1_6_2 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 9, 21, (msw_oa3_10_2 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 11, 21, (msw_of1_12_0 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 13, 21, (msw_oa3_1_2 & 0x0004) ? "1" : "0" );
			pMDU->mvprint( 15, 21, (msw_of1_4_2 & 0x0004) ? "1" : "0" );
			// MID
			pMDU->mvprint( 5, 22, (msw_of4_4_1 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 7, 22, (msw_oa1_10_1 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 9, 22, (msw_of4_5_2 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 11, 22, (msw_oa1_12_0 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 13, 22, (msw_of4_2_1 & 0x0004) ? "1" : "0" );
			pMDU->mvprint( 15, 22, (msw_oa1_7_1 & 0x0002) ? "1" : "0" );
			// FWD
			pMDU->mvprint( 5, 23, (msw_oa2_5_2 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 7, 23, (msw_oa2_12_2 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 9, 23, (msw_oa2_1_2 & 0x0004) ? "1" : "0" );
			pMDU->mvprint( 11, 23, (msw_oa2_7_2 & 0x0004) ? "1" : "0" );
			pMDU->mvprint( 13, 23, (msw_oa2_10_2 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 15, 23, (msw_oa2_12_0 & 0x0002) ? "1" : "0" );
		}

		// PDRS CONTROL data
		if (RMS_SEL == 1)
		{
			RMS* pRMS = STS()->GetRMS();
			if (pRMS != NULL)
			{
				const RMS::PDRSControl& d = pRMS->GetPDRSControl();
				char cbuf[32];

				RMS::PDRSStatus st;
				pRMS->GetPDRSStatus( st );
				pMDU->mvprint( 28, 2, (st.power == 0) ? "OFF" : ((st.power == 1) ? "PRI" : "BKUP") );

				sprintf_s( cbuf, 32, "%d", d.plid );
				pMDU->mvprint( 10, 5, cbuf );
				sprintf_s( cbuf, 32, "%d", d.eeid );
				pMDU->mvprint( 12, 6, cbuf );

				pMDU->mvprint( 28, d.io ? 3 : 4, "*" );
				pMDU->mvprint( d.softstop_ena ? 45 : 50, 3, "*" );
				pMDU->mvprint( d.autobrake_ena ? 45 : 50, 4, "*" );
				if (d.autobrakeck) pMDU->mvprint( 43, 23, "*" );
				pMDU->mvprint( d.posenc_ena ? 45 : 50, 5, "*" );
				pMDU->mvprint( d.pohs_ena ? 45 : 50, 6, "*" );

				for (int i = 0; i < 4; i++)
				{
					sprintf_s( cbuf, 32, "%2d", d.autoseq[i] );
					pMDU->mvprint( 6 + (i * 8), 9, cbuf );
				}
				if (d.startpt > 0)
				{
					sprintf_s( cbuf, 32, "%3d", d.startpt );
					pMDU->mvprint( 48, 8, cbuf );
				}
				if (d.lastpt > 0)
				{
					sprintf_s( cbuf, 32, "%3d", d.lastpt );
					pMDU->mvprint( 48, 9, cbuf );
				}

				for (int i = 0; i < 3; i++)
				{
					if (d.endpos_valid[i])
					{
						sprintf_s( cbuf, 32, "%+8.1f", d.endpos[i] );
						pMDU->mvprint( 5, 13 + i, cbuf );
					}
					if (d.endatt_valid[i])
					{
						sprintf_s( cbuf, 32, "%6.1f", d.endatt[i] );
						pMDU->mvprint( 19, 13 + i, cbuf );
					}
				}
				sprintf_s( cbuf, 32, "%d", d.plinitid );
				pMDU->mvprint( 41, 12, cbuf );
				if (d.cmdck == 1) pMDU->mvprint( 37, 14, "GOOD" );
				else if (d.cmdck == 2) pMDU->mvprint( 37, 14, "FAIL" );
				sprintf_s( cbuf, 32, "%d", d.wrrange );
				pMDU->mvprint( 39, 22, cbuf );
				pMDU->mvprint( (d.orbldref == 0) ? 30 : ((d.orbldref == 1) ? 38 : 47), 20, "*" );
			}
		}

		return;
	}

	void SMDisplays::OnPaint_SM_DISP95_PASS( vc::MDU* pMDU ) const
	{
		PrintCommonHeader( " PDRS OVERRIDE", pMDU );

		// static parts (labels)
		pMDU->mvprint( 0, 2, "MODE SW OVRD 1" );
		pMDU->mvprint( 3, 3, "MODE   SEL IND" );
		pMDU->mvprint( 2, 4, "ORB UNL  2" );
		pMDU->mvprint( 2, 5, "SINGLE   3" );
		pMDU->mvprint( 2, 6, "END EFF  4" );
		pMDU->mvprint( 2, 7, "ORB LD   5" );
		pMDU->mvprint( 2, 8, "PL       6" );
		pMDU->mvprint( 2, 9, "OPR CMD  7" );
		pMDU->mvprint( 2, 10, "AUTO 1   8" );
		pMDU->mvprint( 2, 11, "AUTO 2   9" );
		pMDU->mvprint( 2, 12, "AUTO 3  10" );
		pMDU->mvprint( 2, 13, "AUTO 4  11" );
		pMDU->mvprint( 2, 14, "TEST    12" );
		pMDU->mvprint( 2, 15, "ENTER   13" );
		
		pMDU->mvprint( 0, 17, "LOADED RATE  14" );
		pMDU->mvprint( 0, 18, "STOWED OPS   15" );
		pMDU->mvprint( 0, 19, "SIN/DIR SW" );
		pMDU->mvprint( 3, 20, "REASSIGN  16" );
		
		pMDU->mvprint( 18, 3, "JNT SW OVRD 17" );
		pMDU->mvprint( 19, 4, "JOINT      SEL" );
		pMDU->mvprint( 19, 5, "SH YAW     18" );
		pMDU->mvprint( 19, 6, "SH PITCH   19" );
		pMDU->mvprint( 19, 7, "EL PITCH   20" );
		pMDU->mvprint( 19, 8, "WR PITCH   21" );
		pMDU->mvprint( 19, 9, "WR YAW     22" );
		pMDU->mvprint( 19, 10, "WR ROLL    23" );
		pMDU->mvprint( 19, 11, "EE TEMP    24" );
		pMDU->mvprint( 19, 12, "CRIT TEMP  25" );
		
		pMDU->mvprint( 18, 14, "MCIU OVERRIDE" );
		pMDU->mvprint( 19, 15, "SAFING CAN 35" );
		pMDU->mvprint( 19, 16, "ABE OVRD A 36" );
		pMDU->mvprint( 19, 17, "ABE OVRD B 37" );
		pMDU->mvprint( 19, 18, "ABE OVRD C 38" );
		
		pMDU->mvprint( 35, 3, "RATE SW OVRD 26" );
		pMDU->mvprint( 36, 4, "VERNIER     27" );
		pMDU->mvprint( 36, 5, "COARSE      28" );

		pMDU->mvprint( 35, 7, "AUTO SW OVRD 29" );
		pMDU->mvprint( 36, 8, "PROCEED     30" );
		pMDU->mvprint( 36, 9, "STOP        31" );
		
		pMDU->mvprint( 35, 11, "HC AXIS CHG  32" );
		pMDU->mvprint( 36, 12, "THC         33" );
		pMDU->mvprint( 36, 13, "RHC         34" );

		// static parts (lines)
		pMDU->Line( 170, 28, 170, 294 );
		pMDU->Line( 340, 42, 340, 266 );
		
		pMDU->Line( 170, 196, 340, 196 );

		// dynamic parts
		RMS* pRMS = STS()->GetRMS();
		if (pRMS != NULL)
		{
			const RMS::PDRSOverride& o = pRMS->GetPDRSOverride();
			if (o.mode_ena) pMDU->mvprint( 15, 2, "*" );
			static const int modeitemrow[12] = {9, 10, 11, 12, 13, 4, 6, 7, 8, 5, 0, 14};// row of each RMS_MODE (OPR CMD to TEST), 0 = not in the list
			if ((o.mode >= 0) && (o.mode < 12) && (modeitemrow[o.mode] != 0)) pMDU->mvprint( 14, modeitemrow[o.mode], "*" );
			if (o.loaded_rate) pMDU->mvprint( 16, 17, "*" );
			if (o.stowed_ops) pMDU->mvprint( 16, 18, "*" );
			if (o.joint_ena) pMDU->mvprint( 33, 3, "*" );
			if ((o.joint >= 0) && (o.joint < 6)) pMDU->mvprint( 33, 5 + o.joint, "*" );
			if (o.rate_ena) pMDU->mvprint( 51, 3, "*" );
			if (o.rate_ena) pMDU->mvprint( 49, o.rate_coarse ? 5 : 4, "*" );
			if (o.auto_ena) pMDU->mvprint( 51, 7, "*" );
			if (o.auto_ena) pMDU->mvprint( 49, o.auto_proceed ? 8 : 9, "*" );
			if (o.hc_ena) pMDU->mvprint( 51, 11, "*" );
		}
		return;
	}

	void SMDisplays::OnPaint_SM_DISP96_PASS( vc::MDU* pMDU ) const
	{
		PrintCommonHeader( "   PDRS FAULTS", pMDU );

		// static parts (labels)
		pMDU->mvprint( 0, 2, "ABE BITE:" );
		pMDU->mvprint( 22, 2, "SY SP EP WP WY WR" );
		pMDU->mvprint( 1, 3, "MDA OVERCURRENT/" );
		pMDU->mvprint( 3, 4, "MOTOR DRV FAULT" );
		pMDU->mvprint( 1, 5, "COMMUTATOR" );
		pMDU->mvprint( 1, 6, "TACHOMETER" );
		pMDU->mvprint( 1, 7, "TOTAL COMPENSATOR" );
		pMDU->mvprint( 1, 8, "MICROCOMPUTER" );
		pMDU->mvprint( 1, 9, "MDA DEMAND VOLTAGE" );
		pMDU->mvprint( 1, 10, "A/D CONVERTER" );
		pMDU->mvprint( 1, 11, "BRAKE" );
		pMDU->mvprint( 1, 12, "POS ENCONDER" );
		pMDU->mvprint( 1, 13, "BACKUP RELAY" );
		pMDU->mvprint( 1, 14, "CHECK CRT:" );
		pMDU->mvprint( 1, 15, "DIRECT DRIVE BITE" );
		pMDU->mvprint( 1, 16, "POS ENCODER" );
		pMDU->mvprint( 0, 17, "CONTR ERROR" );
		pMDU->mvprint( 0, 18, "REACH LIMIT" );
		
		pMDU->mvprint( 40, 3, "MCIU:" );
		pMDU->mvprint( 41, 4, "MADC" );
		pMDU->mvprint( 41, 5, "MCPC" );
		pMDU->mvprint( 41, 6, "ICP" );
		
		pMDU->mvprint( 40, 8, "ABE:" );
		pMDU->mvprint( 41, 9, "COMM" );
		
		pMDU->mvprint( 40, 11, "CHECK CRT:" );
		pMDU->mvprint( 41, 12, "DC/MCIU" );
		pMDU->mvprint( 41, 13, "EXT FS" );
		pMDU->mvprint( 41, 14, "EE FLAG" );
		pMDU->mvprint( 41, 15, "EEEU" );
		pMDU->mvprint( 41, 16, "EE CMDS" );
		pMDU->mvprint( 41, 17, "HC" );
		pMDU->mvprint( 41, 18, "MCIU HC" );
		pMDU->mvprint( 41, 19, "TMP CKT" );
		
		pMDU->mvprint( 0, 21, "CHECK CRT:" );
		pMDU->mvprint( 22, 21, "SY SP EP WP WY WR" );
		pMDU->mvprint( 1, 22, "SPA BITE TEST" );

		// static parts (lines)
		pMDU->Line( 0, 42, 90, 42 );
		pMDU->Line( 220, 42, 390, 42 );
		pMDU->Line( 10, 210, 100, 210 );
		pMDU->Line( 0, 252, 90, 252 );
		pMDU->Line( 0, 266, 90, 266 );
		pMDU->Line( 400, 56, 450, 56 );
		pMDU->Line( 400, 126, 440, 126 );
		pMDU->Line( 400, 168, 500, 168 );
		pMDU->Line( 0, 308, 100, 308 );
		pMDU->Line( 220, 308, 390, 308 );

		// dynamic parts
		RMS* pRMS = STS()->GetRMS();
		if (pRMS != NULL)
		{
			RMS::PDRSStatus st;
			pRMS->GetPDRSStatus( st );
			for (int i = 0; i < 6; i++)
			{
				if (st.reachlimit[i] > 0) pMDU->mvprint( 22 + (i * 3), 18, "+" );
				else if (st.reachlimit[i] < 0) pMDU->mvprint( 22 + (i * 3), 18, "-" );
			}
		}
		return;
	}

	void SMDisplays::OnPaint_SM_DISP97_PASS( vc::MDU* pMDU ) const
	{
		PrintCommonHeader( "  PL RETENTION", pMDU );

		// static parts (labels)
		pMDU->mvprint( 17, 4, "LATCH LATCH LATCH LATCH LATCH" );
		pMDU->mvprint( 19, 5, "1" );
		pMDU->mvprint( 25, 5, "2" );
		pMDU->mvprint( 31, 5, "3" );
		pMDU->mvprint( 37, 5, "4" );
		pMDU->mvprint( 43, 5, "5" );
		pMDU->mvprint( 17, 6, "AB/AB AB/AB AB/AB AB/AB AB/AB" );
		
		pMDU->mvprint( 4, 7, "PL SEL 1" );
		pMDU->mvprint( 5, 8, "RDY-FOR-LAT" );
		pMDU->mvprint( 9, 9, "LAT/REL" );
		pMDU->mvprint( 19, 9, "/" );
		pMDU->mvprint( 25, 9, "/" );
		pMDU->mvprint( 31, 9, "/" );
		pMDU->mvprint( 37, 9, "/" );
		pMDU->mvprint( 43, 9, "/" );

		pMDU->mvprint( 4, 11, "PL SEL 2" );
		pMDU->mvprint( 5, 12, "RDY-FOR-LAT" );
		pMDU->mvprint( 9, 13, "LAT/REL" );
		pMDU->mvprint( 19, 13, "/" );
		pMDU->mvprint( 25, 13, "/" );
		pMDU->mvprint( 31, 13, "/" );
		pMDU->mvprint( 37, 13, "/" );
		pMDU->mvprint( 43, 13, "/" );

		pMDU->mvprint( 4, 15, "PL SEL 3" );
		pMDU->mvprint( 5, 16, "RDY-FOR-LAT" );
		pMDU->mvprint( 9, 17, "LAT/REL" );
		pMDU->mvprint( 19, 17, "/" );
		pMDU->mvprint( 25, 17, "/" );
		pMDU->mvprint( 31, 17, "/" );
		pMDU->mvprint( 37, 17, "/" );
		pMDU->mvprint( 43, 17, "/" );

		// static parts (lines)
		pMDU->Line( 30, 98, 465, 98 );
		pMDU->Line( 30, 154, 465, 154 );
		pMDU->Line( 30, 210, 465, 210 );
		pMDU->Line( 30, 266, 465, 266 );
		
		pMDU->Line( 165, 42, 165, 266 );
		pMDU->Line( 225, 42, 225, 266 );
		pMDU->Line( 285, 42, 285, 266 );
		pMDU->Line( 345, 42, 345, 266 );
		pMDU->Line( 405, 42, 405, 266 );
		pMDU->Line( 465, 42, 465, 266 );

		// dynamic parts
		unsigned short msw_of1_4_1 = ReadCOMPOOL_IS( SCP_OF1_IOM4_CH1_DATA );
		unsigned short msw_of1_4_2 = ReadCOMPOOL_IS( SCP_OF1_IOM4_CH2_DATA );
		unsigned short msw_of1_6_1 = ReadCOMPOOL_IS( SCP_OF1_IOM6_CH1_DATA );
		unsigned short msw_of1_14_0 = ReadCOMPOOL_IS( SCP_OF1_IOM14_CH0_DATA );
		unsigned short msw_of1_14_1 = ReadCOMPOOL_IS( SCP_OF1_IOM14_CH1_DATA );
		unsigned short msw_of2_4_1 = ReadCOMPOOL_IS( SCP_OF2_IOM4_CH1_DATA );
		unsigned short msw_of2_4_2 = ReadCOMPOOL_IS( SCP_OF2_IOM4_CH2_DATA );
		unsigned short msw_of2_6_2 = ReadCOMPOOL_IS( SCP_OF2_IOM6_CH2_DATA );
		unsigned short msw_of2_12_1 = ReadCOMPOOL_IS( SCP_OF2_IOM12_CH1_DATA );
		unsigned short msw_of2_12_2 = ReadCOMPOOL_IS( SCP_OF2_IOM12_CH2_DATA );
		unsigned short msw_of2_14_0 = ReadCOMPOOL_IS( SCP_OF2_IOM14_CH0_DATA );
		unsigned short msw_of2_14_1 = ReadCOMPOOL_IS( SCP_OF2_IOM14_CH1_DATA );
		unsigned short msw_of2_14_2 = ReadCOMPOOL_IS( SCP_OF2_IOM14_CH2_DATA );
		unsigned short msw_of4_7_2 = ReadCOMPOOL_IS( SCP_OF4_IOM7_CH2_DATA );
		unsigned short msw_of4_10_0 = ReadCOMPOOL_IS( SCP_OF4_IOM10_CH0_DATA );
		unsigned short msw_of4_13_0 = ReadCOMPOOL_IS( SCP_OF4_IOM13_CH0_DATA );
		unsigned short msw_of4_13_1 = ReadCOMPOOL_IS( SCP_OF4_IOM13_CH1_DATA );
		unsigned short msw_of4_15_0 = ReadCOMPOOL_IS( SCP_OF4_IOM15_CH0_DATA );
		unsigned short msw_oa3_1_2 = ReadCOMPOOL_IS( SCP_OA3_IOM1_CH2_DATA );
		unsigned short msw_oa3_12_0 = ReadCOMPOOL_IS( SCP_OA3_IOM12_CH0_DATA );
		unsigned short msw_oa3_12_1 = ReadCOMPOOL_IS( SCP_OA3_IOM12_CH1_DATA );
		// RDY, LAT, REL
		// PL 1
		if ((msw_of4_15_0 & 0x0200) || (msw_of4_10_0 & 0x0001))// PL1 or MON
		{
			// 1A
			pMDU->mvprint( 17, 8, (msw_oa3_12_0 & 0x0004) ? "1" : "0" );
			pMDU->mvprint( 17, 9, (msw_oa3_12_0 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 20, 9, (msw_oa3_12_0 & 0x0001) ? "1" : "0" );
			// 1B
			pMDU->mvprint( 18, 8, (msw_of2_14_0 & 0x0020) ? "1" : "0" );
			pMDU->mvprint( 18, 9, (msw_of2_14_0 & 0x0010) ? "1" : "0" );
			pMDU->mvprint( 21, 9, (msw_of2_14_0 & 0x0008) ? "1" : "0" );
			// 2A
			pMDU->mvprint( 23, 8, (msw_oa3_12_0 & 0x0100) ? "1" : "0" );
			pMDU->mvprint( 23, 9, (msw_oa3_12_0 & 0x0080) ? "1" : "0" );
			pMDU->mvprint( 26, 9, (msw_oa3_12_0 & 0x0040) ? "1" : "0" );
			// 2B
			pMDU->mvprint( 24, 8, (msw_of2_14_0 & 0x4000) ? "1" : "0" );
			pMDU->mvprint( 24, 9, (msw_of2_14_0 & 0x2000) ? "1" : "0" );
			pMDU->mvprint( 27, 9, (msw_of2_14_0 & 0x1000) ? "1" : "0" );
			// 3A
			pMDU->mvprint( 29, 8, (msw_oa3_12_1 & 0x0004) ? "1" : "0" );
			pMDU->mvprint( 29, 9, (msw_oa3_12_1 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 32, 9, (msw_oa3_12_1 & 0x0001) ? "1" : "0" );
			// 3B
			pMDU->mvprint( 30, 8, (msw_of2_14_1 & 0x0020) ? "1" : "0" );
			pMDU->mvprint( 30, 9, (msw_of2_14_1 & 0x0010) ? "1" : "0" );
			pMDU->mvprint( 33, 9, (msw_of2_14_1 & 0x0008) ? "1" : "0" );
			// 4A
			pMDU->mvprint( 35, 8, (msw_oa3_12_1 & 0x0020) ? "1" : "0" );
			pMDU->mvprint( 35, 9, (msw_oa3_12_1 & 0x0010) ? "1" : "0" );
			pMDU->mvprint( 38, 9, (msw_oa3_12_1 & 0x0008) ? "1" : "0" );
			// 4B
			pMDU->mvprint( 36, 8, (msw_of2_14_1 & 0x0800) ? "1" : "0" );
			pMDU->mvprint( 36, 9, (msw_of2_14_1 & 0x0400) ? "1" : "0" );
			pMDU->mvprint( 39, 9, (msw_of2_14_1 & 0x0200) ? "1" : "0" );
			// 5A
			pMDU->mvprint( 41, 8, (msw_oa3_12_1 & 0x0100) ? "1" : "0" );
			pMDU->mvprint( 41, 9, (msw_oa3_12_1 & 0x0080) ? "1" : "0" );
			pMDU->mvprint( 44, 9, (msw_oa3_12_1 & 0x0040) ? "1" : "0" );
			// 5B
			pMDU->mvprint( 42, 8, (msw_of2_14_2 & 0x0020) ? "1" : "0" );
			pMDU->mvprint( 42, 9, (msw_of2_14_2 & 0x0010) ? "1" : "0" );
			pMDU->mvprint( 45, 9, (msw_of2_14_2 & 0x0008) ? "1" : "0" );
		}

		// PL 2
		if ((msw_of4_13_1 & 0x0001) || (msw_of4_10_0 & 0x0001))// PL2 or MON
		{
			// 1A
			pMDU->mvprint( 17, 12, (msw_oa3_12_0 & 0x0020) ? "1" : "0" );
			pMDU->mvprint( 17, 13, (msw_oa3_1_2 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 20, 13, (msw_oa3_12_0 & 0x0008) ? "1" : "0" );
			// 1B
			pMDU->mvprint( 18, 12, (msw_of2_14_0 & 0x0100) ? "1" : "0" );
			pMDU->mvprint( 18, 13, (msw_of2_12_2 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 21, 13, (msw_of2_14_0 & 0x0040) ? "1" : "0" );
			// 2A
			pMDU->mvprint( 23, 12, (msw_of4_15_0 & 0x0004) ? "1" : "0" );
			pMDU->mvprint( 23, 13, (msw_of4_7_2 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 26, 13, (msw_of4_15_0 & 0x0001) ? "1" : "0" );
			// 2B
			pMDU->mvprint( 24, 12, (msw_of1_14_0 & 0x0020) ? "1" : "0" );
			pMDU->mvprint( 24, 13, (msw_of1_4_1 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 27, 13, (msw_of1_14_0 & 0x0008) ? "1" : "0" );
			// 3A
			pMDU->mvprint( 29, 12, (msw_of4_15_0 & 0x0020) ? "1" : "0" );
			pMDU->mvprint( 29, 13, (msw_of4_15_0 & 0x0010) ? "1" : "0" );
			pMDU->mvprint( 32, 13, (msw_of4_15_0 & 0x0008) ? "1" : "0" );
			// 3B
			pMDU->mvprint( 30, 12, (msw_of1_14_0 & 0x0800) ? "1" : "0" );
			pMDU->mvprint( 30, 13, (msw_of1_14_0 & 0x0400) ? "1" : "0" );
			pMDU->mvprint( 33, 13, (msw_of1_14_0 & 0x0200) ? "1" : "0" );
			// 4A
			pMDU->mvprint( 35, 12, (msw_of4_15_0 & 0x0100) ? "1" : "0" );
			pMDU->mvprint( 35, 13, (msw_of4_15_0 & 0x0080) ? "1" : "0" );
			pMDU->mvprint( 38, 13, (msw_of4_15_0 & 0x0040) ? "1" : "0" );
			// 4B
			pMDU->mvprint( 36, 12, (msw_of1_14_1 & 0x0004) ? "1" : "0" );
			pMDU->mvprint( 36, 13, (msw_of1_14_1 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 39, 13, (msw_of1_14_1 & 0x0001) ? "1" : "0" );
			// 5A
			pMDU->mvprint( 41, 12, (msw_of2_14_1 & 0x4000) ? "1" : "0" );
			pMDU->mvprint( 41, 13, (msw_of2_14_1 & 0x2000) ? "1" : "0" );
			pMDU->mvprint( 44, 13, (msw_of2_14_1 & 0x1000) ? "1" : "0" );
			// 5B
			pMDU->mvprint( 42, 12, (msw_of1_14_1 & 0x0100) ? "1" : "0" );
			pMDU->mvprint( 42, 13, (msw_of1_14_1 & 0x0080) ? "1" : "0" );
			pMDU->mvprint( 45, 13, (msw_of1_14_1 & 0x0040) ? "1" : "0" );
		}

		// PL 3
		if ((msw_of4_13_0 & 0x0001) || (msw_of4_10_0 & 0x0001))// PL3 or MON
		{
			// 1A
			pMDU->mvprint( 17, 16, (msw_of2_14_0 & 0x0004) ? "1" : "0" );
			pMDU->mvprint( 17, 17, (msw_of2_14_0 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 20, 17, (msw_of2_14_0 & 0x0001) ? "1" : "0" );
			// 1B
			pMDU->mvprint( 18, 16, (msw_of1_14_0 & 0x0004) ? "1" : "0" );
			pMDU->mvprint( 18, 17, (msw_of1_14_0 & 0x0002) ? "1" : "0" );
			pMDU->mvprint( 21, 17, (msw_of1_14_0 & 0x0001) ? "1" : "0" );
			// 2A
			pMDU->mvprint( 23, 16, (msw_of2_14_0 & 0x0800) ? "1" : "0" );
			pMDU->mvprint( 23, 17, (msw_of2_14_0 & 0x0400) ? "1" : "0" );
			pMDU->mvprint( 26, 17, (msw_of2_14_0 & 0x0200) ? "1" : "0" );
			// 2B
			pMDU->mvprint( 24, 16, (msw_of1_14_0 & 0x0100) ? "1" : "0" );
			pMDU->mvprint( 24, 17, (msw_of1_14_0 & 0x0080) ? "1" : "0" );
			pMDU->mvprint( 27, 17, (msw_of1_14_0 & 0x0040) ? "1" : "0" );
			// 3A
			pMDU->mvprint( 29, 16, (msw_of2_14_1 & 0x0004) ? "1" : "0" );
			pMDU->mvprint( 29, 17, (msw_of2_12_1 & 0x0004) ? "1" : "0" );
			pMDU->mvprint( 32, 17, (msw_of2_14_1 & 0x0001) ? "1" : "0" );
			// 3B
			pMDU->mvprint( 30, 16, (msw_of1_14_0 & 0x4000) ? "1" : "0" );
			pMDU->mvprint( 30, 17, (msw_of1_14_0 & 0x2000) ? "1" : "0" );
			pMDU->mvprint( 33, 17, (msw_of1_14_0 & 0x1000) ? "1" : "0" );
			// 4A
			pMDU->mvprint( 35, 16, (msw_of2_14_1 & 0x0100) ? "1" : "0" );
			pMDU->mvprint( 35, 17, (msw_of2_6_2 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 38, 17, (msw_of2_4_1 & 0x0002) ? "1" : "0" );
			// 4B
			pMDU->mvprint( 36, 16, (msw_of1_14_1 & 0x0020) ? "1" : "0" );
			pMDU->mvprint( 36, 17, (msw_of1_6_1 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 39, 17, (msw_of1_4_2 & 0x0001) ? "1" : "0" );
			// 5A
			pMDU->mvprint( 41, 16, (msw_of2_14_2 & 0x0004) ? "1" : "0" );
			pMDU->mvprint( 41, 17, (msw_of2_4_2 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 44, 17, (msw_of2_14_1 & 0x0002) ? "1" : "0" );
			// 5B
			pMDU->mvprint( 42, 16, (msw_of1_14_1 & 0x0800) ? "1" : "0" );
			pMDU->mvprint( 42, 17, (msw_of1_4_1 & 0x0001) ? "1" : "0" );
			pMDU->mvprint( 45, 17, (msw_of1_14_1 & 0x0200) ? "1" : "0" );
		}
		return;
	}

	void SMDisplays::OnPaint_SM_DISP169_PASS( vc::MDU* pMDU ) const
	{
		PrintCommonHeader( "   PDRS STATUS", pMDU );

		// static parts (labels)
		pMDU->mvprint( 0, 2, "RMS SEL:" );
		pMDU->mvprint( 0, 3, "POR REF SEL:" );

		pMDU->mvprint( 37, 3, "LAST  PT" );
		pMDU->mvprint( 22, 4, "POHS ERR" );
		pMDU->mvprint( 36, 4, "ATT ERR" );
		
		pMDU->mvprint( 20, 5, "X/P" );
		pMDU->mvprint( 32, 5, "Y/Y" );
		pMDU->mvprint( 44, 5, "Z/R" );
		pMDU->mvprint( 0, 6, "POHS POS REF" );
		pMDU->mvprint( 0, 7, "POHS ATT REF" );
		pMDU->mvprint( 0, 9, "POSITION" );
		pMDU->mvprint( 0, 10, "ATTITUDE" );
		pMDU->mvprint( 0, 12, "TRANS RATES ACT" );
		pMDU->mvprint( 12, 13, "CMD" );
		pMDU->mvprint( 0, 15, "ROT RATES   ACT" );
		pMDU->mvprint( 12, 16, "CMD" );

		pMDU->mvprint( 8, 18, "JOINT ANGLES" );
		pMDU->mvprint( 3, 19, "SY" );
		pMDU->mvprint( 13, 19, "SP" );
		pMDU->mvprint( 23, 19, "EP" );
		pMDU->mvprint( 3, 21, "WP" );
		pMDU->mvprint( 13, 21, "WY" );
		pMDU->mvprint( 23, 21, "WR" );

		pMDU->mvprint( 34, 18, "END EFFECTOR" );
		pMDU->mvprint( 31, 19, "RIGID CLOSE CAPTURE" );
		pMDU->mvprint( 31, 21, "DERIG  OPEN  EXTEND" );

		// static parts (lines)
		pMDU->Line( 180, 84, 490, 84 );
		pMDU->Line( 0, 266, 280, 266 );
		pMDU->Line( 310, 266, 500, 266 );

		// dynamic parts
		RMS* pRMS = STS()->GetRMS();
		if (pRMS != NULL)
		{
			RMS::PDRSStatus st;
			pRMS->GetPDRSStatus( st );
			const RMS::PDRSControl& d = pRMS->GetPDRSControl();
			char cbuf[48];

			pMDU->mvprint( 9, 2, st.selected ? ((st.power == 0) ? "OFF" : "PORT") : "OFF" );
			sprintf_s( cbuf, 48, "%d", d.plid );
			pMDU->mvprint( 13, 3, cbuf );
			if (d.lastpt > 0)
			{
				sprintf_s( cbuf, 48, "%3d", d.lastpt );
				pMDU->mvprint( 46, 3, cbuf );
			}

			static const int cols[3] = {16, 28, 40};
			for (int i = 0; i < 3; i++)
			{
				sprintf_s( cbuf, 48, "%8.1f", st.pos[i] );
				pMDU->mvprint( cols[i], 9, cbuf );
				sprintf_s( cbuf, 48, "%8.1f", st.att[i] );
				pMDU->mvprint( cols[i], 10, cbuf );
				sprintf_s( cbuf, 48, "%8.2f", st.trans_act[i] );
				pMDU->mvprint( cols[i], 12, cbuf );
				sprintf_s( cbuf, 48, "%8.2f", st.trans_cmd[i] );
				pMDU->mvprint( cols[i], 13, cbuf );
				sprintf_s( cbuf, 48, "%8.2f", st.rot_act[i] );
				pMDU->mvprint( cols[i], 15, cbuf );
				sprintf_s( cbuf, 48, "%8.2f", st.rot_cmd[i] );
				pMDU->mvprint( cols[i], 16, cbuf );
			}

			static const int jcol[6] = {6, 16, 26, 6, 16, 26};
			static const int jrow[6] = {19, 19, 19, 21, 21, 21};
			for (int i = 0; i < 6; i++)
			{
				sprintf_s( cbuf, 48, "%8.1f", st.jointangle[i] );
				pMDU->mvprint( jcol[i], jrow[i], cbuf );
			}

			if (st.ee_rigid) pMDU->mvprint( 31, 20, "*" );
			if (st.ee_close) pMDU->mvprint( 37, 20, "*" );
			if (st.ee_capture) pMDU->mvprint( 43, 20, "*" );
			if (st.ee_derigid) pMDU->mvprint( 31, 22, "*" );
			if (st.ee_open) pMDU->mvprint( 38, 22, "*" );
			if (st.ee_extend) pMDU->mvprint( 44, 22, "*" );
		}
		return;
	}

	void SMDisplays::OnPaint_SM_ANTENNA_PASS( vc::MDU* pMDU ) const
	{
		PrintCommonHeader( "  ANTENNA", pMDU );

		// static parts (labels)
		pMDU->mvprint( 0, 2, "KU BAND" );
		pMDU->mvprint( 0, 3, "SS" );
		
		pMDU->mvprint( 43, 2, "S BAND" );
		pMDU->mvprint( 43, 3, "SS" );

		pMDU->mvprint( 0, 5, "RDR RNG" );
		pMDU->mvprint( 4, 6, "AUTO  16" );
		pMDU->mvprint( 4, 7, "MIN   17" );
		
		pMDU->mvprint( 43, 5, "ANT ELEC" );
		
		pMDU->mvprint( 43, 8, "ANT" );
		pMDU->mvprint( 43, 9, "PM" );
		pMDU->mvprint( 43, 10, "FM" );
		
		pMDU->mvprint( 43, 12, "GPC PTG" );
		pMDU->mvprint( 43, 13, "ENA  11" );
		pMDU->mvprint( 43, 14, "INH  12" );
		pMDU->mvprint( 43, 15, "OVRD 13" );
		
		pMDU->mvprint( 0, 15, "KU" );
		pMDU->mvprint( 1, 16, "SELF TEST  7" );
		pMDU->mvprint( 1, 17, "O/I RESET  8" );
		
		pMDU->mvprint( 41, 17, "MODE" );
		
		pMDU->mvprint( 0, 19, "TDRS KU" );
		pMDU->mvprint( 1, 20, "A PRI  9" );
		pMDU->mvprint( 1, 21, "B PRI 10" );

		pMDU->mvprint( 41, 19, "TDRS S" );
		pMDU->mvprint( 42, 20, "A PRI 14" );
		pMDU->mvprint( 42, 21, "B PRI 15" );
		
		pMDU->mvprint( 42, 23, "STDN" );
		
		pMDU->mvprint( 26, 1, "+X" );
		pMDU->UpArrow( 27, 2 );
		pMDU->mvprint( 15, 3, "LL  90  UL  0  UR  -90  LR" );
		pMDU->mvprint( 11, 4, "90" );
		pMDU->mvprint( 12, 9, "0" );
		pMDU->mvprint( 10, 14, "-90" );
		pMDU->mvprint( 0, 10, "EL CMD" );
		pMDU->mvprint( 3, 11, "ACT" );
		pMDU->mvprint( 0, 12, "AZ CMD" );
		pMDU->mvprint( 3, 13, "ACT" );
		pMDU->mvprint( 18, 15, "TDRS STATE VECTORS" );
		pMDU->mvprint( 20, 16, "TGT SAT  IN  GPC" );
		pMDU->mvprint( 20, 17, "A B LON VIEW K S" );
		pMDU->mvprint( 18, 18, "1" );
		pMDU->mvprint( 18, 19, "2" );
		pMDU->mvprint( 18, 20, "3" );
		pMDU->mvprint( 18, 21, "4" );
		pMDU->mvprint( 18, 22, "5" );
		pMDU->mvprint( 18, 23, "6" );

		// static parts (lines)
		pMDU->Line( 0, 140, 130, 140 );
		pMDU->Line( 0, 168, 130, 168 );
		pMDU->Line( 0, 196, 130, 196 );
		
		pMDU->Line( 60, 140, 60, 196 );
		
		pMDU->Line( 130, 56, 420, 56 );
		pMDU->Line( 130, 210, 420, 210 );
		
		pMDU->Line( 130, 56, 130, 210 );
		pMDU->Line( 420, 56, 420, 210 );

		// dynamic parts: the Ku antenna (the S band and the TDRS data are not simulated yet)
		char cbuf[32];
		pMDU->mvprint( 3, rngMin ? 7 : 6, "*" );
		pMDU->mvprint( 42, ptgOvrd ? 15 : (ptgInh ? 14 : 13), "*" );
		if (dipKuDesValid.IsSet())
		{
			sprintf_s( cbuf, sizeof( cbuf ), "%7.1f", dipKuCmdEl.GetVoltage() );
			pMDU->mvprint( 7, 10, cbuf );
			sprintf_s( cbuf, sizeof( cbuf ), "%7.1f", dipKuCmdAz.GetVoltage() );
			pMDU->mvprint( 7, 12, cbuf );
		}
		sprintf_s( cbuf, sizeof( cbuf ), "%7.1f", dipKuActEl.GetVoltage() );
		pMDU->mvprint( 7, 11, cbuf );
		sprintf_s( cbuf, sizeof( cbuf ), "%7.1f", dipKuActAz.GetVoltage() );
		pMDU->mvprint( 7, 13, cbuf );
		return;
	}

	void SMDisplays::OnPaint_SM_PLBAYDOORS_PASS( vc::MDU* pMDU ) const
	{
		PrintCommonHeader( "  PL BAY DOORS", pMDU );

		// static parts (labels)
		pMDU->mvprint( 2, 2, "AC POWER   ON  1" );
		pMDU->mvprint( 12, 3, "OFF  2" );
		pMDU->mvprint( 2, 4, "AUTO MODE SEL  3" );
		pMDU->mvprint( 21, 3, "PBD SW-" );

		pMDU->mvprint( 31, 4, "MICRO-SW STAT" );
		pMDU->mvprint( 32, 5, "LATS  DOORS" );
		pMDU->mvprint( 16, 6, "MAN OP/CL AUTO  CCOO  CRRRO" );
		pMDU->mvprint( 1, 7, "CENTER LATCHES SEL" );
		pMDU->mvprint( 27, 7, "SEQ  ABAB   ABC" );
		pMDU->mvprint( 10, 8, "5- 8   4" );
		pMDU->mvprint( 10, 9, "9-12   5" );
		pMDU->mvprint( 10, 10, "1- 4   6" );
		pMDU->mvprint( 9, 11, "13-16   7" );
		pMDU->mvprint( 1, 12, "STBD" );
		pMDU->mvprint( 4, 13, "FWD LATCHES  8" );
		pMDU->mvprint( 4, 14, "AFT LATCHES  9" );
		pMDU->mvprint( 4, 15, "DOOR        10" );
		pMDU->mvprint( 1, 16, "PORT" );
		pMDU->mvprint( 4, 17, "FWD LATCHES 11" );
		pMDU->mvprint( 4, 18, "AFT LATCHES 12" );
		pMDU->mvprint( 4, 19, "DOOR        13" );
		
		pMDU->mvprint( 21, 21, "OPEN 15" );
		pMDU->mvprint( 2, 22, "PBD SW BYPASS 14   STOP 16" );
		pMDU->mvprint( 20, 23, "CLOSE 17" );

		// static parts (lines)
		pMDU->Line( 160, 70, 160, 280 );
		pMDU->Line( 190, 70, 190, 280 );
		pMDU->Line( 250, 70, 250, 280 );
		pMDU->Line( 300, 56, 300, 280 );

		// dynamic parts
		if (ReadCOMPOOL_IS( SCP_CSBB_POWER_ON_OFF_ITEM ) & 0x0001) pMDU->mvprint( 18, 2, "*" );
		if (ReadCOMPOOL_IS( SCP_CSBB_POWER_ON_OFF_ITEM ) & 0x0002) pMDU->mvprint( 18, 3, "*" );

		if (ReadCOMPOOL_IS( SCP_CSBB_AUTO_MODE_ITEM ) == 1) pMDU->mvprint( 18, 4, "*" );
		if (ReadCOMPOOL_IS( SCP_CSBB_MANUAL_MODE_ITEM ) & 0x0008) pMDU->mvprint( 18, 8, "*" );
		if (ReadCOMPOOL_IS( SCP_CSBB_MANUAL_MODE_ITEM ) & 0x0010) pMDU->mvprint( 18, 9, "*" );
		if (ReadCOMPOOL_IS( SCP_CSBB_MANUAL_MODE_ITEM ) & 0x0020) pMDU->mvprint( 18, 10, "*" );
		if (ReadCOMPOOL_IS( SCP_CSBB_MANUAL_MODE_ITEM ) & 0x0040) pMDU->mvprint( 18, 11, "*" );
		if (ReadCOMPOOL_IS( SCP_CSBB_MANUAL_MODE_ITEM ) & 0x0080) pMDU->mvprint( 18, 13, "*" );
		if (ReadCOMPOOL_IS( SCP_CSBB_MANUAL_MODE_ITEM ) & 0x0100) pMDU->mvprint( 18, 14, "*" );
		if (ReadCOMPOOL_IS( SCP_CSBB_MANUAL_MODE_ITEM ) & 0x0200) pMDU->mvprint( 18, 15, "*" );
		if (ReadCOMPOOL_IS( SCP_CSBB_MANUAL_MODE_ITEM ) & 0x0400) pMDU->mvprint( 18, 17, "*" );
		if (ReadCOMPOOL_IS( SCP_CSBB_MANUAL_MODE_ITEM ) & 0x0800) pMDU->mvprint( 18, 18, "*" );
		if (ReadCOMPOOL_IS( SCP_CSBB_MANUAL_MODE_ITEM ) & 0x1000) pMDU->mvprint( 18, 19, "*" );

		if (ReadCOMPOOL_IS( SCP_CSBB_SWITCH_BYPASS_ITEM ) == 1) pMDU->mvprint( 18, 22, "*" );
		if (ReadCOMPOOL_IS( SCP_CSBB_PBD_OPEN_ITEM ) == 1) pMDU->mvprint( 28, 21, "*" );
		if (ReadCOMPOOL_IS( SCP_CSBB_PBD_STOP_ITEM ) == 1) pMDU->mvprint( 28, 22, "*" );
		if (ReadCOMPOOL_IS( SCP_CSBB_PBD_CLOSE_ITEM ) == 1) pMDU->mvprint( 28, 23, "*" );

		char swtxt[8];
		memset( swtxt, 0, 8 );
		ReadCOMPOOL_C( SCP_CSBB_PBD_SWITCH_IND_TEXT, swtxt, 4 );
		pMDU->mvprint( 28, 3, swtxt );

		memset( swtxt, 0, 8 );
		ReadCOMPOOL_C( SCP_CSBB_C_LCH_5_8_TEXT, swtxt, 2 );
		pMDU->mvprint( 21, 8, swtxt );
		memset( swtxt, 0, 8 );
		ReadCOMPOOL_C( SCP_CSBB_C_LCH_9_12_TEXT, swtxt, 2 );
		pMDU->mvprint( 21, 9, swtxt );
		memset( swtxt, 0, 8 );
		ReadCOMPOOL_C( SCP_CSBB_C_LCH_1_4_TEXT, swtxt, 2 );
		pMDU->mvprint( 21, 10, swtxt );
		memset( swtxt, 0, 8 );
		ReadCOMPOOL_C( SCP_CSBB_C_LCH_13_16_TEXT, swtxt, 2 );
		pMDU->mvprint( 21, 11, swtxt );

		memset( swtxt, 0, 8 );
		ReadCOMPOOL_C( SCP_CSBB_R_FWD_BHD_TEXT, swtxt, 2 );
		pMDU->mvprint( 21, 13, swtxt );
		memset( swtxt, 0, 8 );
		ReadCOMPOOL_C( SCP_CSBB_R_AFT_BHD_TEXT, swtxt, 2 );
		pMDU->mvprint( 21, 14, swtxt );
		memset( swtxt, 0, 8 );
		ReadCOMPOOL_C( SCP_CSBB_R_DOOR_TEXT, swtxt, 3 );
		pMDU->mvprint( 20, 15, swtxt );

		memset( swtxt, 0, 8 );
		ReadCOMPOOL_C( SCP_CSBB_L_FWD_BHD_TEXT, swtxt, 2 );
		pMDU->mvprint( 21, 17, swtxt );
		memset( swtxt, 0, 8 );
		ReadCOMPOOL_C( SCP_CSBB_L_AFT_BHD_TEXT, swtxt, 2 );
		pMDU->mvprint( 21, 18, swtxt );
		memset( swtxt, 0, 8 );
		ReadCOMPOOL_C( SCP_CSBB_L_DOOR_TEXT, swtxt, 3 );
		pMDU->mvprint( 20, 19, swtxt );


		unsigned short CSBB_OPEN_FAIL_INDICATOR = ReadCOMPOOL_IS( SCP_CSBB_OPEN_FAIL_INDICATOR );
		unsigned short CSBB_CLOSE_FAIL_INDICATOR = ReadCOMPOOL_IS( SCP_CSBB_CLOSE_FAIL_INDICATOR );
		if (((CSBB_OPEN_FAIL_INDICATOR | CSBB_CLOSE_FAIL_INDICATOR) & 0x0001) != 0) pMDU->DownArrow( 28, 8, DEUATT_OVERBRIGHT );
		if (((CSBB_OPEN_FAIL_INDICATOR | CSBB_CLOSE_FAIL_INDICATOR) & 0x0002) != 0) pMDU->DownArrow( 28, 9, DEUATT_OVERBRIGHT );
		if (((CSBB_OPEN_FAIL_INDICATOR | CSBB_CLOSE_FAIL_INDICATOR) & 0x0004) != 0) pMDU->DownArrow( 28, 10, DEUATT_OVERBRIGHT );
		if (((CSBB_OPEN_FAIL_INDICATOR | CSBB_CLOSE_FAIL_INDICATOR) & 0x0008) != 0) pMDU->DownArrow( 28, 11, DEUATT_OVERBRIGHT );

		if (((CSBB_OPEN_FAIL_INDICATOR | CSBB_CLOSE_FAIL_INDICATOR) & 0x0010) != 0) pMDU->DownArrow( 28, 13, DEUATT_OVERBRIGHT );
		if (((CSBB_OPEN_FAIL_INDICATOR | CSBB_CLOSE_FAIL_INDICATOR) & 0x0020) != 0) pMDU->DownArrow( 28, 14, DEUATT_OVERBRIGHT );
		if (((CSBB_OPEN_FAIL_INDICATOR | CSBB_CLOSE_FAIL_INDICATOR) & 0x0040) != 0) pMDU->DownArrow( 28, 15, DEUATT_OVERBRIGHT );

		if (((CSBB_OPEN_FAIL_INDICATOR | CSBB_CLOSE_FAIL_INDICATOR) & 0x0080) != 0) pMDU->DownArrow( 28, 17, DEUATT_OVERBRIGHT );
		if (((CSBB_OPEN_FAIL_INDICATOR | CSBB_CLOSE_FAIL_INDICATOR) & 0x0100) != 0) pMDU->DownArrow( 28, 18, DEUATT_OVERBRIGHT );
		if (((CSBB_OPEN_FAIL_INDICATOR | CSBB_CLOSE_FAIL_INDICATOR) & 0x0200) != 0) pMDU->DownArrow( 28, 19, DEUATT_OVERBRIGHT );


		unsigned short PF1_IOM3_CH0 = ReadCOMPOOL_IS( SCP_PF1_IOM3_CH0_DATA );
		unsigned short PF1_IOM6_CH0 = ReadCOMPOOL_IS( SCP_PF1_IOM6_CH0_DATA );
		unsigned short PF1_IOM9_CH0 = ReadCOMPOOL_IS( SCP_PF1_IOM9_CH0_DATA );
		unsigned short PF2_IOM3_CH0 = ReadCOMPOOL_IS( SCP_PF2_IOM3_CH0_DATA );
		unsigned short PF2_IOM6_CH0 = ReadCOMPOOL_IS( SCP_PF2_IOM6_CH0_DATA );
		unsigned short PF2_IOM9_CH0 = ReadCOMPOOL_IS( SCP_PF2_IOM9_CH0_DATA );

		bool PLB_RIGHT_FWD_BHD_READY_FOR_LCH_1 = ((PF1_IOM3_CH0 & 0x0001) != 0);
		bool PLB_RIGHT_AFT_BHD_READY_FOR_LCH_1 = ((PF1_IOM3_CH0 & 0x0002) != 0);
		bool PLB_RIGHT_FWD_BHD_LATCH_REL_1 = ((PF1_IOM3_CH0 & 0x0004) != 0);
		bool PLB_RIGHT_FWD_BHD_LATCH_LCH_1 = ((PF1_IOM3_CH0 & 0x0008) != 0);
		bool PLB_RIGHT_AFT_BHD_LATCH_REL_2 = ((PF1_IOM3_CH0 & 0x0010) != 0);
		bool PLB_RIGHT_AFT_BHD_LATCH_LCH_2 = ((PF1_IOM3_CH0 & 0x0020) != 0);
		bool PLB_RIGHT_OPEN_1 = ((PF1_IOM3_CH0 & 0x0040) != 0);
		bool PLB_RIGHT_CLOSE_1 = ((PF1_IOM3_CH0 & 0x0400) != 0);

		bool PLB_LEFT_FWD_BHD_READY_FOR_LCH_1 = ((PF1_IOM6_CH0 & 0x0001) != 0);
		bool PLB_LEFT_AFT_BHD_READY_FOR_LCH_1 = ((PF1_IOM6_CH0 & 0x0002) != 0);
		bool PLB_LEFT_FWD_BHD_LATCH_REL_1 = ((PF1_IOM6_CH0 & 0x0004) != 0);
		bool PLB_LEFT_FWD_BHD_LATCH_LCH_1 = ((PF1_IOM6_CH0 & 0x0008) != 0);
		bool PLB_LEFT_AFT_BHD_LATCH_REL_1 = ((PF1_IOM6_CH0 & 0x0010) != 0);
		bool PLB_LEFT_AFT_BHD_LATCH_LCH_1 = ((PF1_IOM6_CH0 & 0x0020) != 0);
		bool PLB_LEFT_OPEN_2 = ((PF1_IOM6_CH0 & 0x0040) != 0);
		bool PLB_LEFT_CLOSE_2 = ((PF1_IOM6_CH0 & 0x0800) != 0);

		bool PLB_LEFT_FWD_BHD_READY_FOR_LCH_2 = ((PF1_IOM9_CH0 & 0x0001) != 0);
		bool PLB_LEFT_AFT_BHD_READY_FOR_LCH_2 = ((PF1_IOM9_CH0 & 0x0002) != 0);
		bool PLB_CENTERLINE_LCH_1_4_REL_1 = ((PF1_IOM9_CH0 & 0x0004) != 0);
		bool PLB_CENTERLINE_LCH_1_4_LCH_1 = ((PF1_IOM9_CH0 & 0x0008) != 0);
		bool PLB_CENTERLINE_LCH_5_8_REL_1 = ((PF1_IOM9_CH0 & 0x0010) != 0);
		bool PLB_CENTERLINE_LCH_5_8_LCH_1 = ((PF1_IOM9_CH0 & 0x0020) != 0);
		bool PLB_CENTERLINE_LCH_9_12_LCH_1 = ((PF1_IOM9_CH0 & 0x0040) != 0);
		bool PLB_CENTERLINE_LCH_9_12_REL_1 = ((PF1_IOM9_CH0 & 0x0080) != 0);
		bool PLB_CENTERLINE_LCH_13_16_LCH_2 = ((PF1_IOM9_CH0 & 0x0100) != 0);
		bool PLB_CENTERLINE_LCH_13_16_REL_2 = ((PF1_IOM9_CH0 & 0x0200) != 0);

		bool PLB_RIGHT_FWD_BHD_READY_FOR_LCH_2 = ((PF2_IOM3_CH0 & 0x0001) != 0);
		bool PLB_RIGHT_AFT_BHD_READY_FOR_LCH_2 = ((PF2_IOM3_CH0 & 0x0002) != 0);
		bool PLB_RIGHT_FWD_BHD_LATCH_REL_2 = ((PF2_IOM3_CH0 & 0x0004) != 0);
		bool PLB_RIGHT_FWD_BHD_LATCH_LCH_2 = ((PF2_IOM3_CH0 & 0x0008) != 0);
		bool PLB_RIGHT_AFT_BHD_LATCH_REL_1 = ((PF2_IOM3_CH0 & 0x0010) != 0);
		bool PLB_RIGHT_AFT_BHD_LATCH_LCH_1 = ((PF2_IOM3_CH0 & 0x0020) != 0);
		bool PLB_RIGHT_OPEN_2 = ((PF2_IOM3_CH0 & 0x0040) != 0);
		bool PLB_RIGHT_CLOSE_2 = ((PF2_IOM3_CH0 & 0x0400) != 0);

		bool PLB_LEFT_FWD_BHD_READY_FOR_LCH_3 = ((PF2_IOM6_CH0 & 0x0001) != 0);
		bool PLB_LEFT_AFT_BHD_READY_FOR_LCH_3 = ((PF2_IOM6_CH0 & 0x0002) != 0);
		bool PLB_LEFT_FWD_BHD_LATCH_REL_2 = ((PF2_IOM6_CH0 & 0x0004) != 0);
		bool PLB_LEFT_FWD_BHD_LATCH_LCH_2 = ((PF2_IOM6_CH0 & 0x0008) != 0);
		bool PLB_LEFT_AFT_BHD_LATCH_REL_2 = ((PF2_IOM6_CH0 & 0x0010) != 0);
		bool PLB_LEFT_AFT_BHD_LATCH_LCH_2 = ((PF2_IOM6_CH0 & 0x0020) != 0);
		bool PLB_LEFT_OPEN_1 = ((PF2_IOM6_CH0 & 0x0040) != 0);
		bool PLB_LEFT_CLOSE_1 = ((PF2_IOM6_CH0 & 0x0800) != 0);

		bool PLB_RIGHT_FWD_BHD_READY_FOR_LCH_3 = ((PF2_IOM9_CH0 & 0x0001) != 0);
		bool PLB_RIGHT_AFT_BHD_READY_FOR_LCH_3 = ((PF2_IOM9_CH0 & 0x0002) != 0);
		bool PLB_CENTERLINE_LCH_1_4_REL_2 = ((PF2_IOM9_CH0 & 0x0004) != 0);
		bool PLB_CENTERLINE_LCH_1_4_LCH_2 = ((PF2_IOM9_CH0 & 0x0008) != 0);
		bool PLB_CENTERLINE_LCH_5_8_REL_2 = ((PF2_IOM9_CH0 & 0x0010) != 0);
		bool PLB_CENTERLINE_LCH_5_8_LCH_2 = ((PF2_IOM9_CH0 & 0x0020) != 0);
		bool PLB_CENTERLINE_LCH_9_12_LCH_2 = ((PF2_IOM9_CH0 & 0x0040) != 0);
		bool PLB_CENTERLINE_LCH_9_12_REL_2 = ((PF2_IOM9_CH0 & 0x0080) != 0);
		bool PLB_CENTERLINE_LCH_13_16_LCH_1 = ((PF2_IOM9_CH0 & 0x0100) != 0);
		bool PLB_CENTERLINE_LCH_13_16_REL_1 = ((PF2_IOM9_CH0 & 0x0200) != 0);


		pMDU->mvprint( 32, 8, PLB_CENTERLINE_LCH_5_8_LCH_1 ? "1" : "0" );
		pMDU->mvprint( 33, 8, PLB_CENTERLINE_LCH_5_8_LCH_2 ? "1" : "0" );
		pMDU->mvprint( 34, 8, PLB_CENTERLINE_LCH_5_8_REL_1 ? "1" : "0" );
		pMDU->mvprint( 35, 8, PLB_CENTERLINE_LCH_5_8_REL_2 ? "1" : "0" );
		pMDU->mvprint( 32, 9, PLB_CENTERLINE_LCH_9_12_LCH_1 ? "1" : "0" );
		pMDU->mvprint( 33, 9, PLB_CENTERLINE_LCH_9_12_LCH_2 ? "1" : "0" );
		pMDU->mvprint( 34, 9, PLB_CENTERLINE_LCH_9_12_REL_1 ? "1" : "0" );
		pMDU->mvprint( 35, 9, PLB_CENTERLINE_LCH_9_12_REL_2 ? "1" : "0" );
		pMDU->mvprint( 32, 10, PLB_CENTERLINE_LCH_1_4_LCH_1 ? "1" : "0" );
		pMDU->mvprint( 33, 10, PLB_CENTERLINE_LCH_1_4_LCH_2 ? "1" : "0" );
		pMDU->mvprint( 34, 10, PLB_CENTERLINE_LCH_1_4_REL_1 ? "1" : "0" );
		pMDU->mvprint( 35, 10, PLB_CENTERLINE_LCH_1_4_REL_2 ? "1" : "0" );
		pMDU->mvprint( 32, 11, PLB_CENTERLINE_LCH_13_16_LCH_1 ? "1" : "0" );
		pMDU->mvprint( 33, 11, PLB_CENTERLINE_LCH_13_16_LCH_2 ? "1" : "0" );
		pMDU->mvprint( 34, 11, PLB_CENTERLINE_LCH_13_16_REL_1 ? "1" : "0" );
		pMDU->mvprint( 35, 11, PLB_CENTERLINE_LCH_13_16_REL_2 ? "1" : "0" );

		pMDU->mvprint( 32, 13, PLB_RIGHT_FWD_BHD_LATCH_LCH_1 ? "1" : "0" );
		pMDU->mvprint( 33, 13, PLB_RIGHT_FWD_BHD_LATCH_LCH_2 ? "1" : "0" );
		pMDU->mvprint( 34, 13, PLB_RIGHT_FWD_BHD_LATCH_REL_1 ? "1" : "0" );
		pMDU->mvprint( 35, 13, PLB_RIGHT_FWD_BHD_LATCH_REL_2 ? "1" : "0" );
		pMDU->mvprint( 38, 13, PLB_RIGHT_CLOSE_1 ? "1" : "0" );
		pMDU->mvprint( 39, 13, PLB_RIGHT_FWD_BHD_READY_FOR_LCH_1 ? "1" : "0" );
		pMDU->mvprint( 40, 13, PLB_RIGHT_FWD_BHD_READY_FOR_LCH_2 ? "1" : "0" );
		pMDU->mvprint( 41, 13, PLB_RIGHT_FWD_BHD_READY_FOR_LCH_3 ? "1" : "0" );
		pMDU->mvprint( 42, 13, PLB_RIGHT_OPEN_1 ? "1" : "0" );

		pMDU->mvprint( 32, 14, PLB_RIGHT_AFT_BHD_LATCH_LCH_1 ? "1" : "0" );
		pMDU->mvprint( 33, 14, PLB_RIGHT_AFT_BHD_LATCH_LCH_2 ? "1" : "0" );
		pMDU->mvprint( 34, 14, PLB_RIGHT_AFT_BHD_LATCH_REL_1 ? "1" : "0" );
		pMDU->mvprint( 35, 14, PLB_RIGHT_AFT_BHD_LATCH_REL_2 ? "1" : "0" );
		pMDU->mvprint( 38, 14, PLB_RIGHT_CLOSE_2 ? "1" : "0" );
		pMDU->mvprint( 39, 14, PLB_RIGHT_AFT_BHD_READY_FOR_LCH_1 ? "1" : "0" );
		pMDU->mvprint( 40, 14, PLB_RIGHT_AFT_BHD_READY_FOR_LCH_2 ? "1" : "0" );
		pMDU->mvprint( 41, 14, PLB_RIGHT_AFT_BHD_READY_FOR_LCH_3 ? "1" : "0" );
		pMDU->mvprint( 42, 14, PLB_RIGHT_OPEN_2 ? "1" : "0" );

		pMDU->mvprint( 32, 17, PLB_LEFT_FWD_BHD_LATCH_LCH_1 ? "1" : "0" );
		pMDU->mvprint( 33, 17, PLB_LEFT_FWD_BHD_LATCH_LCH_2 ? "1" : "0" );
		pMDU->mvprint( 34, 17, PLB_LEFT_FWD_BHD_LATCH_REL_1 ? "1" : "0" );
		pMDU->mvprint( 35, 17, PLB_LEFT_FWD_BHD_LATCH_REL_2 ? "1" : "0" );
		pMDU->mvprint( 38, 17, PLB_LEFT_CLOSE_1 ? "1" : "0" );
		pMDU->mvprint( 39, 17, PLB_LEFT_FWD_BHD_READY_FOR_LCH_1 ? "1" : "0" );
		pMDU->mvprint( 40, 17, PLB_LEFT_FWD_BHD_READY_FOR_LCH_2 ? "1" : "0" );
		pMDU->mvprint( 41, 17, PLB_LEFT_FWD_BHD_READY_FOR_LCH_3 ? "1" : "0" );
		pMDU->mvprint( 42, 17, PLB_LEFT_OPEN_1 ? "1" : "0" );

		pMDU->mvprint( 32, 18, PLB_LEFT_AFT_BHD_LATCH_LCH_1 ? "1" : "0" );
		pMDU->mvprint( 33, 18, PLB_LEFT_AFT_BHD_LATCH_LCH_2 ? "1" : "0" );
		pMDU->mvprint( 34, 18, PLB_LEFT_AFT_BHD_LATCH_REL_1 ? "1" : "0" );
		pMDU->mvprint( 35, 18, PLB_LEFT_AFT_BHD_LATCH_REL_2 ? "1" : "0" );
		pMDU->mvprint( 38, 18, PLB_LEFT_CLOSE_2 ? "1" : "0" );
		pMDU->mvprint( 39, 18, PLB_LEFT_AFT_BHD_READY_FOR_LCH_1 ? "1" : "0" );
		pMDU->mvprint( 40, 18, PLB_LEFT_AFT_BHD_READY_FOR_LCH_2 ? "1" : "0" );
		pMDU->mvprint( 41, 18, PLB_LEFT_AFT_BHD_READY_FOR_LCH_3 ? "1" : "0" );
		pMDU->mvprint( 42, 18, PLB_LEFT_OPEN_2 ? "1" : "0" );
		return;
	}
}
