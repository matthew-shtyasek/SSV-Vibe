/****************************************************************************
  This file is part of Space Shuttle Vessel
  Physical Flight Data File interaction and resource lifetime.
  Space Shuttle Vessel is free software under GPL version 2 or later.
  **************************************************************************/
#ifndef _FDFBOOKRACK_H_
#define _FDFBOOKRACK_H_
#include <OrbiterAPI.h>
#include <memory>

class Atlantis;
namespace vc
{
	class FdfBookRack
	{
		public:
			explicit FdfBookRack( Atlantis* sts );
			~FdfBookRack();
			void Initialize();
			void VisualCreated( VISHANDLE vis );
			void VisualDestroyed( VISHANDLE vis );
			void RegisterVC();
			void Step( double dt );
			void Save( FILEHANDLE scn ) const;
			void Parse( const char* line );
			bool OnVCMouseEvent( int id, int event, VECTOR3& p );
			bool OnKey( DWORD key, bool down, char* state );
		private:
			struct Impl;
			std::unique_ptr<Impl> impl;
	};
}
#endif
