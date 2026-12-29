/****************************************************************************
  This file is part of Space Shuttle Vessel

  Flight Data File physical books in the VC: pure placement table, click-quad
  geometry and phase/mission/BFS-state aware candidate procedure names
  (Checklist MFD group names; no Orbiter SDK dependencies)

  Space Shuttle Vessel is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.

  See https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html or
  file SSV-LICENSE.txt for more details.
  **************************************************************************/
#ifndef _FDFBOOKMAP_H_
#define _FDFBOOKMAP_H_

namespace fdfbook
{
	inline constexpr int FDF_BOOK_ASCENT = 0;
	inline constexpr int FDF_BOOK_BFS = 1;
	inline constexpr int FDF_BOOK_PCL = 2;
	inline constexpr int FDF_BOOK_ORBIT = 3;
	inline constexpr int FDF_BOOK_ENTRY = 4;
	inline constexpr int FDF_BOOK_COUNT = 5;

	struct Layout
	{
		double cx, cy, planeZ, w, h;// model coordinates on the wall plane, book width and height [m]
	};

	// Pure z-constant flat closeout faces verified in VC.msh / panelA2.msh, outside switch and MDU rectangles (see tools/gen-fdf-books.py).
	// Parse-friendly single-line rows: tools/gen-fdf-books.py reads these exact rows to place cover quads on the same millimetres.
	inline constexpr Layout BOOK_LAYOUT[FDF_BOOK_COUNT] = {
		{ -1.0820, 2.7155, 13.8049, 0.1000, 0.1350 },// FDF_BOOK_ASCENT: CDR left closeout Velcro rack (outside L4 panel)
		{ 1.2050, 2.4275, 13.8049, 0.1000, 0.1350 },// FDF_BOOK_BFS: right closeout FDF rack (ray-clear 35/35, 13 cm clear of switch bboxes)
		{ 1.3150, 2.3125, 13.8049, 0.1000, 0.1350 },// FDF_BOOK_PCL: right closeout FDF rack beside/below BFS (non-overlapping, 1.8 cm clear of switch bboxes)
		{ -0.1170, 2.9970, 12.2668, 0.1000, 0.1350 },// FDF_BOOK_ORBIT: aft wall A2 left wing on actual wall plane z=12.2668 (outside AID_A2, 8.4 cm clear)
		{ 0.1030, 2.9970, 12.2668, 0.1000, 0.1350 },// FDF_BOOK_ENTRY: aft wall A2 right wing on actual wall plane z=12.2668 (outside AID_A2, 2.5 cm clear)
	};

	inline constexpr double BACK_OFFSET = 0.002;// Velcro pad thickness [m]
	inline constexpr double FRONT_OFFSET = 0.030;// binder front face above wall plane [m]
	inline constexpr double COVER_OFFSET = 0.031;// textured cover quad above wall plane [m]
	inline constexpr double CLICK_OFFSET = 0.034;// mouse click quad above wall plane [m]

	/** Corner of book click quad: 0 = top-left, 1 = top-right, 2 = bottom-left, 3 = bottom-right (viewer looking along -n at wall). */
	inline void ClickCorner( int book, int corner, double dx, double dy, double dz, double out[3] )
	{
		if ((book < 0) || (book >= FDF_BOOK_COUNT)) { out[0] = out[1] = out[2] = 0.0; return; }
		const Layout& L = BOOK_LAYOUT[book];
		const double sx = (corner == 0 || corner == 2) ? -0.5 : 0.5;
		const double sy = (corner == 0 || corner == 1) ? 0.5 : -0.5;
		out[0] = L.cx + (sx * L.w) + dx;
		out[1] = L.cy + (sy * L.h) + dy;
		out[2] = L.planeZ + CLICK_OFFSET + dz;
	}

	/** Ordered candidate Checklist MFD procedure group names for a physical book given current MM, vessel status and BFS engage state.
	 *  status: 0 prelaunch, 1/2 ascent stages, 3 orbiter in space (ParameterValues.h). All names looked up dynamically in the mission workbook. */
	inline int CandidatesForBook( int book, int mm, int status, bool bfsEngaged, const char* const*& out )
	{
		static const char* const ascentPrelaunch[] = {"Prelaunch readiness", "Final launch readiness", "Fork Prelaunch"};
		static const char* const ascentMonitor[] = {"Ascent and separation", "Fork Ascent MECO ET", "Prelaunch readiness"};
		static const char* const insertion[] = {"Insertion Burn Setup", "Post insertion and coast", "Fork Post Insertion"};
		static const char* const bfsEngagedList[] = {"BFS Disengage and PASS Recovery", "BFS Engage OPS Transition", "BFS Prep and Tracking Check"};
		static const char* const bfsIdleList[] = {"BFS Engage OPS Transition", "BFS Prep and Tracking Check", "BFS Disengage and PASS Recovery"};
		static const char* const pclAscent[] = {"Final launch readiness", "Ascent and separation", "Fork Ascent MECO ET"};
		static const char* const pclOrbit[] = {"Orbit operations", "Fork Orbit Operations", "Fork Nominal System Checks"};
		static const char* const pclEntry[] = {"Landing and rollout", "Entry preparation", "Fork Approach Landing", "Fork Deorbit Entry"};
		static const char* const orbitCoast[] = {"Post insertion and coast", "Fork Post Insertion", "Orbit operations"};
		static const char* const orbitOps[] = {"Orbit operations", "Fork Orbit Operations", "Fork Nominal System Checks"};
		static const char* const deorbitPrep[] = {"Deorbit preparation", "Fork Deorbit Entry", "Entry preparation"};
		static const char* const entryTraj[] = {"Entry preparation", "Fork Deorbit Entry", "Deorbit preparation"};
		static const char* const landingRollout[] = {"Landing and rollout", "Fork Approach Landing", "Fork Deorbit Entry"};
		static const char* const fallback[] = {"Fork Nominal System Checks", "Orbit operations"};

		const int grp = mm / 100;
		switch (book)
		{
			case FDF_BOOK_ASCENT:
				if ((mm == 104) || (mm == 105)) { out = insertion; return 3; }
				if ((status == 0) || (mm == 101)) { out = ascentPrelaunch; return 3; }
				if ((grp == 1) || (grp == 6)) { out = ascentMonitor; return 3; }
				{ out = insertion; return 3; }
			case FDF_BOOK_BFS:
				if (bfsEngaged) { out = bfsEngagedList; return 3; }
				{ out = bfsIdleList; return 3; }
			case FDF_BOOK_PCL:
				if ((grp == 1) || (grp == 6)) { out = pclAscent; return 3; }
				if (grp == 3) { out = pclEntry; return 3; }
				if ((grp == 0) || (status == 0)) { out = pclAscent; return 3; }
				{ out = pclOrbit; return 3; }
			case FDF_BOOK_ORBIT:
				if ((mm == 104) || (mm == 105) || (mm == 106)) { out = orbitCoast; return 3; }
				if (grp == 3) { out = deorbitPrep; return 3; }
				{ out = orbitOps; return 3; }
			case FDF_BOOK_ENTRY:
				if ((mm == 301) || (mm == 302)) { out = deorbitPrep; return 3; }
				if ((mm == 303) || (mm == 304)) { out = entryTraj; return 3; }
				if (mm == 305) { out = landingRollout; return 3; }
				{ out = deorbitPrep; return 3; }
			default:
				out = fallback;
				return 2;
		}
	}
}

#endif// _FDFBOOKMAP_H_
