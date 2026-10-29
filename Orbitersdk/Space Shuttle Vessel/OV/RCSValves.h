/****************************************************************************
  This file is part of Space Shuttle Vessel

  Propellant valves of the OMS and RCS (panels O7 and O8) and the paths of the propellant to the jets

  The valves are driven by the switches of the panels O7 (aft RCS) and O8 (forward RCS and OMS). A switch has three positions: OPEN, GPC and CLOSE. In OPEN or CLOSE the
  valve goes to that position, in GPC the software commands it (aborts, the automatic crossfeed: not in the simulation yet) and without a command the valve stays where
  it is (the switch in GPC only unpowers the motor of the valve). A valve needs about 1.5 s to travel (RCS Workbook USA006163 Rev A, section 3).

  Paths (RCS Workbook, section 2): the aft RCS has two legs in each pod (the manifolds 1/2 and the manifolds 3/4/5), each fed by a tank isolation valve (1/2 and 3/4/5 A
  and B, the two valves of the leg 3/4/5 are in parallel). A crossfeed valve connects every leg to the crossfeed line that the left and right RCS and both OMS share. An
  OMS pod reaches the crossfeed line through its OMS crossfeed valves (A and B in parallel) and is fed by its OMS tank isolation valves (A and B in parallel). A manifold
  isolation valve closes every manifold. The forward RCS has no crossfeed.

  No Orbiter calls, so it can be tested alone.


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
#ifndef _RCSVALVES_H_
#define _RCSVALVES_H_


#include <cstring>
#include <cmath>


namespace rcsvalves
{
	// ---- the switches (each one drives one valve, except the master crossfeed): the same order for the panels and the model ----
	enum Switch
	{
		// aft RCS, per side (left 0..11, right 12..23)
		SW_AFT_BASE = 0,
		SW_AFT_HEPRESS_A = 0, SW_AFT_HEPRESS_B, SW_AFT_TI_12, SW_AFT_TI_345A, SW_AFT_TI_345B,
		SW_AFT_MI_1, SW_AFT_MI_2, SW_AFT_MI_3, SW_AFT_MI_4, SW_AFT_MI_5,
		SW_AFT_XF_12, SW_AFT_XF_345,
		SW_AFT_PER_SIDE,// 12
		SW_MASTER_XFEED = 2 * SW_AFT_PER_SIDE,// 24: FEED FROM LEFT (position 0), OFF (1), FEED FROM RIGHT (2)
		// forward RCS
		SW_FWD_BASE,// 25
		SW_FWD_HEPRESS_A = SW_FWD_BASE, SW_FWD_HEPRESS_B, SW_FWD_TI_12, SW_FWD_TI_345,
		SW_FWD_MI_1, SW_FWD_MI_2, SW_FWD_MI_3, SW_FWD_MI_4, SW_FWD_MI_5,
		// OMS: kit, left and right pod (4 switches each)
		SW_OMS_BASE,// 34
		SW_OMS_HEVAP_A = SW_OMS_BASE, SW_OMS_HEVAP_B, SW_OMS_TI_A, SW_OMS_TI_B,
		SW_OMS_XF_BASE = SW_OMS_BASE + 12,// 46: left A, left B, right A, right B
		SW_COUNT = SW_OMS_XF_BASE + 4// 50
	};
	inline constexpr int OMS_PER_POD = 4;

	// the lines of the switches in the discrete bundles RCSFEED_SW_<n>: CLOSE (the lever down) and OPEN (up) for each switch; GPC is none of them
	inline constexpr int BUNDLE_LINES = 16, SWITCHES_PER_BUNDLE = 8, BUNDLE_COUNT = (SW_COUNT + SWITCHES_PER_BUNDLE - 1) / SWITCHES_PER_BUNDLE;
	inline int BundleOf( int sw ) { return sw / SWITCHES_PER_BUNDLE; }
	inline int LineClose( int sw ) { return 2 * (sw % SWITCHES_PER_BUNDLE); }
	inline int LineOpen( int sw ) { return LineClose( sw ) + 1; }

	enum Pod {POD_KIT = 0, POD_LEFT = 1, POD_RIGHT = 2};
	enum Source {SRC_NONE = -1, SRC_FWD_TANK = 0, SRC_RCS_LEFT, SRC_RCS_RIGHT, SRC_OMS_LEFT, SRC_OMS_RIGHT};

	/** Positions of a switch (the lever: up = OPEN). */
	inline constexpr int POS_CLOSE = 0, POS_GPC = 1, POS_OPEN = 2;

	inline constexpr double TRAVEL_TIME = 1.5;// [s] of a valve (two valves of a switch move together)
	inline constexpr double OPEN_LIMIT = 0.5;// the valve passes the propellant above this position

	/** Index of the switch of the aft RCS: side 0 = left, 1 = right; item is one of the SW_AFT_ values (0..11). */
	inline int AftSwitch( int side, int item ) { return (side * SW_AFT_PER_SIDE) + item; }
	/** Index of the switch of an OMS pod: item is SW_OMS_HEVAP_A, ... (0..3 of SW_OMS_BASE). */
	inline int OmsSwitch( int pod, int item ) { return SW_OMS_BASE + (pod * OMS_PER_POD) + (item - SW_OMS_BASE); }
	/** Index of the OMS crossfeed switch: pod 1 = left, 2 = right; which 0 = A, 1 = B. */
	inline int OmsCrossfeed( int pod, int which ) { return SW_OMS_XF_BASE + ((pod - 1) * 2) + which; }

	/** True if the switch has a valve (the master crossfeed does not). */
	inline bool HasValve( int sw ) { return (sw >= 0) && (sw < SW_COUNT) && (sw != SW_MASTER_XFEED); }

	/** Position of the valve of the switch when the software gives no command (the nominal configuration): 1 = open, 0 = closed. */
	inline double NominalValve( int sw )
	{
		if (!HasValve( sw )) return 0.0;
		if (sw < SW_MASTER_XFEED)
		{
			const int item = sw % SW_AFT_PER_SIDE;
			return ((item == SW_AFT_XF_12) || (item == SW_AFT_XF_345)) ? 0.0 : 1.0;// the crossfeed valves are closed, the others open
		}
		if (sw < SW_OMS_BASE) return 1.0;// forward RCS
		if (sw < SW_OMS_XF_BASE)
		{
			const int item = (sw - SW_OMS_BASE) % OMS_PER_POD;
			return (item <= 1) ? 0.0 : 1.0;// OMS: the helium pressure and vapour isolation valves closed (blowdown, on orbit), the tank isolation valves open
		}
		return 0.0;// OMS crossfeed closed
	}

	/** Position that a valve goes to: OPEN and CLOSE command it, GPC follows the command of the software (negative: none) or leaves the valve where it is. */
	inline double ValveTarget( int switchPos, double gpcCommand, double current )
	{
		if (switchPos == POS_OPEN) return 1.0;
		if (switchPos == POS_CLOSE) return 0.0;
		return (gpcCommand >= 0.0) ? ((gpcCommand > 0.5) ? 1.0 : 0.0) : current;
	}

	/** Moves a valve toward the target at the speed of the motor. */
	inline double StepValve( double pos, double target, double dt )
	{
		const double d = dt / TRAVEL_TIME;
		if (pos < target) return (pos + d > target) ? target : (pos + d);
		return (pos - d < target) ? target : (pos - d);
	}

	/** State of the talkback: 1 = OP, 0 = CL, -1 = in transit (barber pole). */
	inline int Talkback( double pos )
	{
		if (pos >= 0.999) return 1;
		if (pos <= 0.001) return 0;
		return -1;
	}

	inline bool IsOpen( const double* valve, int sw ) { return valve[sw] > OPEN_LIMIT; }

	// ---- the paths ----
	enum Node
	{
		N_RCS_L = 0, N_RCS_R, N_OMS_L, N_OMS_R,// the tanks
		N_LEG_L12, N_LEG_L345, N_LEG_R12, N_LEG_R345,// the legs of the aft RCS
		N_X,// the crossfeed line
		N_OMSLINE_L, N_OMSLINE_R,// the lines downstream of the OMS tank isolation valves
		N_COUNT
	};

	struct Paths
	{
		int group[N_COUNT];// group (connected set of lines) of every node

		int Find( int a ) const { return group[a]; }
	};

	inline int FindRoot( int* parent, int a )
	{
		while (parent[a] != a)
		{
			parent[a] = parent[parent[a]];
			a = parent[a];
		}
		return a;
	}

	inline void Join( int* parent, int a, int b )
	{
		const int ra = FindRoot( parent, a );
		const int rb = FindRoot( parent, b );
		if (ra != rb) parent[rb] = ra;
	}

	/** Connections through the valves that are open (position of every valve of the switches). */
	inline Paths ResolvePaths( const double* valve )
	{
		int parent[N_COUNT];
		for (int i = 0; i < N_COUNT; i++) parent[i] = i;
		for (int side = 0; side < 2; side++)
		{
			const int tank = (side == 0) ? N_RCS_L : N_RCS_R;
			const int leg12 = (side == 0) ? N_LEG_L12 : N_LEG_R12;
			const int leg345 = (side == 0) ? N_LEG_L345 : N_LEG_R345;
			if (IsOpen( valve, AftSwitch( side, SW_AFT_TI_12 ) )) Join( parent, tank, leg12 );
			if (IsOpen( valve, AftSwitch( side, SW_AFT_TI_345A ) ) || IsOpen( valve, AftSwitch( side, SW_AFT_TI_345B ) )) Join( parent, tank, leg345 );
			if (IsOpen( valve, AftSwitch( side, SW_AFT_XF_12 ) )) Join( parent, leg12, N_X );
			if (IsOpen( valve, AftSwitch( side, SW_AFT_XF_345 ) )) Join( parent, leg345, N_X );
		}
		for (int pod = POD_LEFT; pod <= POD_RIGHT; pod++)
		{
			const int tank = (pod == POD_LEFT) ? N_OMS_L : N_OMS_R;
			const int line = (pod == POD_LEFT) ? N_OMSLINE_L : N_OMSLINE_R;
			if (IsOpen( valve, OmsSwitch( pod, SW_OMS_TI_A ) ) || IsOpen( valve, OmsSwitch( pod, SW_OMS_TI_B ) )) Join( parent, tank, line );
			if (IsOpen( valve, OmsCrossfeed( pod, 0 ) ) || IsOpen( valve, OmsCrossfeed( pod, 1 ) )) Join( parent, line, N_X );
		}
		Paths p;
		for (int i = 0; i < N_COUNT; i++) p.group[i] = FindRoot( parent, i );
		return p;
	}

	/** Source that feeds a leg: its own tank when the tank isolation valve is open, otherwise another tank on the crossfeed line (OMS left, OMS right, RCS left, RCS right). */
	inline int LegSource( const Paths& p, int side, int leg )
	{
		const int node = (side == 0) ? ((leg == 0) ? N_LEG_L12 : N_LEG_L345) : ((leg == 0) ? N_LEG_R12 : N_LEG_R345);
		const int own = (side == 0) ? N_RCS_L : N_RCS_R;
		const int g = p.Find( node );
		if (p.Find( own ) == g) return (side == 0) ? SRC_RCS_LEFT : SRC_RCS_RIGHT;
		if (p.Find( N_OMS_L ) == g) return SRC_OMS_LEFT;
		if (p.Find( N_OMS_R ) == g) return SRC_OMS_RIGHT;
		const int other = (side == 0) ? N_RCS_R : N_RCS_L;
		if (p.Find( other ) == g) return (side == 0) ? SRC_RCS_RIGHT : SRC_RCS_LEFT;
		return SRC_NONE;
	}

	/** Leg of a manifold: 0 for the manifolds 1 and 2, 1 for the manifolds 3, 4 and 5. */
	inline int LegOfManifold( int manifold ) { return (manifold <= 2) ? 0 : 1; }

	/**
	 * Source of the propellant of the jets of a manifold. side: 0 = left aft, 1 = right aft, 2 = forward. manifold: 1 to 5.
	 * @return SRC_NONE if the jets have no propellant (the manifold or the leg is closed, or the leg has no source)
	 */
	inline int ManifoldSource( const double* valve, const Paths& p, int side, int manifold )
	{
		if ((manifold < 1) || (manifold > 5)) return SRC_NONE;
		if (side == 2)
		{
			if (!IsOpen( valve, SW_FWD_MI_1 + (manifold - 1) )) return SRC_NONE;
			return IsOpen( valve, (manifold <= 2) ? SW_FWD_TI_12 : SW_FWD_TI_345 ) ? SRC_FWD_TANK : SRC_NONE;
		}
		if (!IsOpen( valve, AftSwitch( side, SW_AFT_MI_1 + (manifold - 1) ) )) return SRC_NONE;
		return LegSource( p, side, LegOfManifold( manifold ) );
	}

	/** True if an OMS tank and an RCS tank are connected by open valves (the tanks are tied: the pressures must be equal, RCS Workbook 4.3.4). */
	inline bool OmsTiedToRcs( const Paths& p )
	{
		const int l = p.Find( N_OMS_L );
		const int r = p.Find( N_OMS_R );
		return (l == p.Find( N_RCS_L )) || (l == p.Find( N_RCS_R )) || (r == p.Find( N_RCS_L )) || (r == p.Find( N_RCS_R ));
	}

	/** True if the two RCS tanks are connected by open valves. */
	inline bool RcsTiedToRcs( const Paths& p )
	{
		return p.Find( N_RCS_L ) == p.Find( N_RCS_R );
	}
}


#endif// _RCSVALVES_H_
