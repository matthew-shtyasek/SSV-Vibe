/****************************************************************************
  This file is part of Space Shuttle Vessel

  Propellant valves of the OMS and RCS (panels O7 and O8): the switches, the valves and the source of the propellant of every jet (see RCSValves.h)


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
#ifndef _RCSFEED_H_
#define _RCSFEED_H_


#include "AtlantisSubsystem.h"
#include "RCSValves.h"
#include "RCSJets.h"
#include <DiscInPort.h>
#include <DiscOutPort.h>


class RCSFeed: public AtlantisSubsystem
{
public:
	explicit RCSFeed( AtlantisSubsystemDirector* _director );

	bool SingleParamParseLine() const override {return true;};
	void Realize() override;
	void OnPreStep( double simt, double simdt, double mjd ) override;
	void OnSaveState( FILEHANDLE scn ) const override;
	bool OnParseLine( const char* line ) override;

	/** Position of the valve of a switch [0 closed, 1 open]. */
	double GetValve( int sw ) const {return ((sw >= 0) && (sw < rcsvalves::SW_COUNT)) ? valve[sw] : 0.0;}
	/** Talkback of the switch: 1 = OP, 0 = CL, -1 = in transit. */
	int GetTalkback( int sw ) const {return rcsvalves::Talkback( GetValve( sw ) );}
	/** Valves actually moving now (their three-phase motors draw power) of AC bus 0-2 [E: mapping of switches to buses is sw % 3, same as MovingValves]. */
	int MovingValves( int bus ) const;
	/** Sum of moving-time fractions (0..1 each) on AC bus 0-2 over the last step: scales valve motor VA for partial-step travel. */
	double MovingValveShare( int bus ) const;
	/** Position of the switch of the panel (rcsvalves::POS_CLOSE, POS_GPC or POS_OPEN). */
	int GetSwitchPosition( int sw ) const;
	/** Source of the propellant of a jet (rcsvalves::Source). */
	int GetJetSource( int jet ) const {return ((jet >= 0) && (jet < rcsjets::COUNT)) ? source[jet] : rcsvalves::SRC_NONE;}
	/** Tied tanks by the valves that are open. */
	bool OmsTiedToRcs( void ) const {return tiedOms;}
	bool RcsTiedToRcs( void ) const {return tiedRcs;}

private:
	double valve[rcsvalves::SW_COUNT];
	double moveFrac[rcsvalves::SW_COUNT];// fraction of the last step in which the motor actually drove the valve (0 when off AC or already at target)
	double gpcCommand[rcsvalves::SW_COUNT];// negative: no command of the software
	discsignals::DiscInPort swClose[rcsvalves::SW_COUNT], swOpen[rcsvalves::SW_COUNT];
	discsignals::DiscOutPort tbClose[rcsvalves::SW_COUNT], tbOpen[rcsvalves::SW_COUNT];// talkbacks: CL, OP (both off: in transit)
	int source[rcsjets::COUNT];
	int jetSide[rcsjets::COUNT], jetManifold[rcsjets::COUNT];
	bool tiedOms, tiedRcs;
};


#endif// _RCSFEED_H_
