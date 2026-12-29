/****************************************************************************
  This file is part of Space Shuttle Vessel

  Interactive Flight Data File physical books in the virtual cockpit: own 3D models
  and cover textures, mouse click areas opening procedures in the existing Checklist MFD

  Space Shuttle Vessel is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.

  See https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html or
  file SSV-LICENSE.txt for more details.
  **************************************************************************/
#ifndef _FDFBOOKRACK_H_
#define _FDFBOOKRACK_H_

#include <OrbiterAPI.h>

class Atlantis;

namespace vc
{
	/** Manages the 5 physical FDF books on verified flat VC closeout faces (MDU positions untouched) and opens Checklist MFD groups on click. */
	class FdfBookRack
	{
		public:
			explicit FdfBookRack( Atlantis* _sts );
			~FdfBookRack();

			void RegisterVC();// lazy-mesh add (MESHVIS_VC) + 5 quadrilateral click areas (unconditionally per VC view)
			bool OnVCMouseEvent( int id, int event, VECTOR3& p );

		private:
			void EnsureMesh();
			void OpenBook( int bookIndex );

			Atlantis* sts;
			UINT meshIdx;
			int lastBookSlot;
	};
}

#endif// _FDFBOOKRACK_H_
