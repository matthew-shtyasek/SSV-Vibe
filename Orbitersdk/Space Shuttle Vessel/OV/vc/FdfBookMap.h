/****************************************************************************
  This file is part of Space Shuttle Vessel
  Independent physical Flight Data File instance and place state.
  Space Shuttle Vessel is free software under GPL version 2 or later.
  **************************************************************************/
#ifndef _FDFBOOKMAP_H_
#define _FDFBOOKMAP_H_
#include <algorithm>
#include <string>
#include <vector>

namespace fdfbook
{
	enum class Format { Small, Large };
	struct Instance
	{
		std::string id;
		Format format;
		int pageCount;
		int page = 1;
		int bookmark = -1;
		int mount = -1;
	};
	inline bool Compatible( Format book, Format maximum )
	{
		return book == Format::Small || maximum == Format::Large;
	}
	// Placement is the sole source of mount occupancy: a document has exactly
	// one location and a mount never silently evicts another document.
	class State
	{
		public:
			std::vector<Instance> books;
			std::vector<Format> mounts;

			int Occupant( int mount ) const
			{
				if (mount < 0 || mount >= static_cast<int>(mounts.size())) return -1;
				for (size_t i = 0; i < books.size(); i++) if (books[i].mount == mount) return static_cast<int>(i);
				return -1;
			}
			int Find( const std::string& id ) const
			{
				for (size_t i = 0; i < books.size(); i++) if (books[i].id == id) return static_cast<int>(i);
				return -1;
			}
			bool ValidBook( int book ) const { return book >= 0 && book < static_cast<int>(books.size()); }
			bool CanPlace( int book, int mount ) const
			{
				if (!ValidBook( book ) || mount < 0 || mount >= static_cast<int>(mounts.size())) return false;
				const int occupant = Occupant( mount );
				return (occupant < 0 || occupant == book) && Compatible( books[book].format, mounts[mount] );
			}
			bool Place( int book, int mount )
			{
				if (!CanPlace( book, mount )) return false;
				books[book].mount = mount;
				return true;
			}
			bool Close( int book )
			{
				if (!ValidBook( book ) || books[book].mount < 0) return false;
				books[book].mount = -1;
				return true;
			}
			bool Page( int book, int page )
			{
				if (!ValidBook( book ) || page < 1 || page >= books[book].pageCount) return false;
				books[book].page = page;
				return true;
			}
			bool Mark( int book )
			{
				if (!ValidBook( book )) return false;
				books[book].bookmark = books[book].page;
				return true;
			}
			bool Restore( int book, int mount, int page, int bookmark )
			{
				if (!ValidBook( book )) return false;
				Instance& instance = books[book];
				instance.page = std::clamp( page, 1, instance.pageCount - 1 );
				instance.bookmark = (bookmark >= 1 && bookmark < instance.pageCount) ? bookmark : -1;
				instance.mount = -1;
				return mount < 0 || Place( book, mount );
			}
	};
	inline double Width( Format format ) { return format == Format::Small ? .1524 : .2159; }
	inline double Height( Format format ) { return format == Format::Small ? .2032 : .2794; }
	inline int FooterAction( double x, double y )
	{
		if (x < 0 || x >= 1 || y < .965 || y > 1) return -1;
		return static_cast<int>(x * 6);
	}
}
#endif
