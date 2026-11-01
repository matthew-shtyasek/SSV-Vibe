/****************************************************************************
  This file is part of Space Shuttle Vessel

  Selector VC Component: rotary switch with a few positions and one output line per position (the selectors of the meters of the panel F9)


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
#ifndef __F9SELECTOR_H
#define __F9SELECTOR_H


#include "AtlantisVCComponent.h"
#include <DiscOutPort.h>


namespace vc
{
	using namespace discsignals;

	/**
	 * Rotary selector with a few positions (the selectors of the meters of the panel F9): a click on the right half of the knob goes to the next
	 * position (clockwise), on the left half to the previous one. One output line per position is set (one-hot).
	 * The pointer of the mesh at rest points to restDeg (clockwise from the top of the panel); position i points to startDeg + stepDeg * i.
	 * The axis (SetReference) points to the user: a positive angle turns the knob clockwise.
	 */
	class F9Selector:public AtlantisVCComponent
	{
		private:
			int count, index, defaultIndex;
			double restDeg, startDeg, stepDeg;
			DiscOutPort output[10];
			UINT grpIndex;
			MGROUP_ROTATE* rot;
			UINT anim;

			void OnPositionChange( void );

		public:
			F9Selector( Atlantis* _sts, const std::string& _ident, int positions, int defaultPosition );
			virtual ~F9Selector();

			bool OnParseLine( const char* line ) override;
			bool GetStateString( unsigned long ulBufferSize, char* pszBuffer ) override;
			void DefineGroup( UINT _grpIndex ) {grpIndex = _grpIndex;}
			void SetAngles( double rest, double start, double step );
			/** Connects the output of the position i to the line firstLine + i. */
			void Connect( DiscreteBundle* pBundle, unsigned short firstLine );
			void DefineVCAnimations( UINT vc_idx ) override;
			void Realize( void ) override;
			bool OnMouseEvent( int _event, float x, float y ) override;
			int GetIndex( void ) const {return index;}
	};
}


#endif// __F9SELECTOR_H
