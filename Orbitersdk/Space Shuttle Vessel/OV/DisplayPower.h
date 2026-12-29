/****************************************************************************
  This file is part of Space Shuttle Vessel

  Power of the display system: the buses of the IDPs and of the MDUs, and their loads
  (shared by the electrical power system and by the displays)

  Space Shuttle Vessel is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.

  See https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html or
  file SSV-LICENSE.txt for more details.

  **************************************************************************/
#ifndef _DISPLAYPOWER_H_
#define _DISPLAYPOWER_H_


/**
 * The displays of the cockpit have two forms (the flight says which): the old one, four display electronics units with their CRTs (the three of the front and the aft one), and the glass
 * cockpit (MEDS: the four IDPs and eleven MDUs, DPS Workbook USA005350, 2.5).
 */
namespace displaypower
{
	inline constexpr int IDP_COUNT = 4;
	inline constexpr int MDU_COUNT = 11;
	inline constexpr int FIRST_CRT_MDU = 4;// the MDUs 4 to 7 are the CRTs of the IDPs 1 to 4 (they have no breaker: their IDP powers them)
	inline constexpr int LAST_CRT_MDU = 7;
	inline constexpr bool IsCrtMdu( int mdu ) { return (mdu >= FIRST_CRT_MDU) && (mdu <= LAST_CRT_MDU); }

	/** The main bus (0 = A, 1 = B, 2 = C) of each IDP (DPS Workbook, 2.5.2: IDP 1 by main A, IDP 2 by B, IDP 3 and 4 by C). */
	inline constexpr int IDP_MAIN_BUS[IDP_COUNT] = {0, 1, 2, 2};
	/** The main bus of each MDU by its number (CDR 1, CDR 2, PLT 1, PLT 2, CRT 1 to 4, MFD 1, MFD 2, AFD 1): the breakers of the row A of the panel R14 (the MDUs of the cockpit; DPS Workbook, 2.5.3:
	 * main A MFD 2 and PLT 1, main B CDR 2 and MFD 1, main C CDR 1, PLT 2 and AFD 1) and the CRT units of the IDPs (Systems Handbook Rev F, sheet 7 DPS PWR 1). */
	inline constexpr int MDU_MAIN_BUS[MDU_COUNT] = {2, 1, 0, 2, 0, 1, 2, 2, 1, 0, 2};

	inline constexpr double IDP_W = 42.6;// [W] glass cockpit (DPS Workbook, 2.5.2)
	inline constexpr double MDU_W = 72.2;// [W] glass cockpit (DPS Workbook, 2.5.3)
	/** Pair group of ADCs on one main bus (1A and 2A on MN A, 1B and 2B on MN B, COM 2.6): 30 W [E] per group (JSC-12561 has no separate ADC row). */
	inline constexpr double ADC_GROUP_W = 30.0;// [W] [E]
	/** Discrete bundles shared by the panels and the EPS/ADC models. MDU_KNOB_BUNDLE: lines 0..10 (MDU index), set = bezel knob OFF (clear by default = on).
	 * ADC_BREAKER_BUNDLE: line 0 = R14 breaker ADC 1A/2A (MN A), line 1 = ADC 1B/2B (MN B), set = closed. */
	inline constexpr char MDU_KNOB_BUNDLE[] = "MDU_KNOB_OFF";
	inline constexpr char ADC_BREAKER_BUNDLE[] = "R14_ADC_CB";
	/** Distinct reasons a MEDS MDU screen is dark (MEDS: a powered-off MDU is black, not blue; power loss, breaker, bus and driving IDP are distinct causes). */
	enum MduSupplyReason
	{
		MDU_SUPPLY_OK = 0,
		MDU_SUPPLY_KNOB_OFF,
		MDU_SUPPLY_BREAKER_OPEN,
		MDU_SUPPLY_BUS_LOST,
		MDU_SUPPLY_IDP_OFF
	};

	/** Pure evaluation of the MDU supply chain. isCrtUnit: CRT units of IDPs have no separate R14 breaker (their IDP switch powers them);
	 *  breakerVolts: R14 MDU breaker bundle line voltage; busElectronicsPowered: main bus electronics supply of the MDU; driverIdpPowered: driving IDP has power. */
	inline int MduSupplyState( bool knobOn, bool isCrtUnit, double breakerVolts, bool busElectronicsPowered, bool driverIdpPowered )
	{
		if (!knobOn) return MDU_SUPPLY_KNOB_OFF;
		if (!isCrtUnit && (breakerVolts <= 2.5)) return MDU_SUPPLY_BREAKER_OPEN;
		if (!busElectronicsPowered) return MDU_SUPPLY_BUS_LOST;
		if (!driverIdpPowered) return MDU_SUPPLY_IDP_OFF;
		return MDU_SUPPLY_OK;
	}

	/** Pure auto-port rule (DPS Workbook 2.5.4): in AUTO port configuration a MDU whose driving IDP lost power switches to the other IDP only if that one is powered. */
	inline bool MduShouldAutoSwitchPort( bool portConfigMan, bool currentIdpPowered, bool otherIdpPowered )
	{
		return !portConfigMan && !currentIdpPowered && otherIdpPowered;
	}

	/** Pure data-port selection after auto-port evaluation: returns whether the MDU uses its secondary IDP for data routing.
	 *  In MAN mode (or when current port is powered, or neither port is powered) keeps useSecondaryNow (never flaps between two dead ports).
	 *  Data routing only: this rule never changes C2 IDP/CRT SEL keyboard assignment, which is separate (IDP::IsKeyboardSelected). */
	inline bool MduAutoPortUseSecondary( bool portConfigMan, bool useSecondaryNow, bool primIdpPowered, bool secIdpPowered )
	{
		if ( portConfigMan ) return useSecondaryNow;
		const bool curOk = useSecondaryNow ? secIdpPowered : primIdpPowered;
		const bool otherOk = useSecondaryNow ? primIdpPowered : secIdpPowered;
		if ( !curOk && otherOk ) return !useSecondaryNow;
		return useSecondaryNow;
	}

	/** The old cockpit: the display electronics unit, the CRT and the keyboard of each of the four IDPs: 610 W together (Spacelab 1, NTRS 19760025144, table 4.1-II) [E] shared equally. */
	inline constexpr double CRT_UNIT_W = 610.0 / IDP_COUNT;
}


#endif// _DISPLAYPOWER_H_
