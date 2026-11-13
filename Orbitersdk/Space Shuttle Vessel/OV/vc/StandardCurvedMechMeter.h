/****************************************************************************
  This file is part of Space Shuttle Vessel

  Standard Curved Mechanical Meter VC Component definition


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
2021/07/03   GLS
2021/08/23   GLS
2021/08/24   GLS
2022/08/05   GLS
********************************************/
/****************************************************************************
  This file is part of Space Shuttle Ultra

  Standard Curved Mechanical Meter VC Component definition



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
#ifndef __VC_STDCURVEDMECHMETER_H
#define __VC_STDCURVEDMECHMETER_H


#include "AtlantisVCComponent.h"
#include "BasicMechMeter.h"
#include <vector>


namespace vc
{
	/**
	 * A needle (or a tape marker) that turns about an axis. The needle is not an animation of Orbiter: the position of its vertices is computed here from the vertices of the mesh file (the pose at
	 * the initial state of the animation) and written to the device mesh, so the place of the needle does not depend on how the graphics client moves the pivot of an animation.
	 */
	class StandardCurvedMechMeter:public BasicMechMeter
	{
		protected:
			double needleVel;// speed of the needle [1/s of the whole scale] (the needle has inertia, see OnPostStep)
			double state;// position of the needle: 0 to 1 of the scale
			UINT meshIdx;// mesh of the panel that has the needle
			std::vector<NTVERTEX> nativeVtx;// the vertices of the group in the mesh file
			DEVMESHHANDLE shownDev;// the device mesh that has the needle drawn at shownState (a new visual has a new mesh)
			double shownState;
			bool logged;

			void ShowNeedle( void );
		public:
			StandardCurvedMechMeter( Atlantis* _sts, const string& _ident );
			virtual ~StandardCurvedMechMeter();

			void DefineVCAnimations( UINT vc_idx ) override;

			void OnPostStep( double simt, double simdt, double mjd ) override;
	};
}

#endif// __VC_STDCURVEDMECHMETER_H
