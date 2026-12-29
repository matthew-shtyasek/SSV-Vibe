/****************************************************************************
  This file is part of Space Shuttle Vessel
  Physical FDF instance, portable clamp and continuous surface placement state.
  Space Shuttle Vessel is free software under GPL version 2 or later.
  **************************************************************************/
#ifndef _FDFBOOKMAP_H_
#define _FDFBOOKMAP_H_
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace fdfbook
{
	enum class Format { Small, Large };
	inline double Width( Format format ) { return format == Format::Small ? .1524 : .2159; }
	inline double Height( Format format ) { return format == Format::Small ? .2032 : .2794; }
	struct Pose
	{
		int surface = -1;
		double x = 0, y = 0, angle = 0;
	};
	struct Instance
	{
		std::string id;
		Format format;
		int pageCount;
		int page = 1, bookmark = -1, clip = -1;
		Pose pose;
		bool open = false;
		bool tether = false;
	};
	struct Clip { Pose pose; Format format = Format::Small; int book = -1; };
	struct Footprint
	{
		double x, y, angle, halfWidth, halfHeight;
	};
	struct Surface { Format maximum; double width, height; std::vector<Footprint> blocked; };
	inline Footprint Bounds( const Pose& pose, Format format, bool book )
	{
		const double shift = book ? .017 : Height( format ) * .5 + .012;
		return {pose.x - shift * std::sin( pose.angle ), pose.y + shift * std::cos( pose.angle ), pose.angle,
			book ? Width( format ) * .5 + .015 : .031, book ? Height( format ) * .5 + .026 : .028};
	}
	inline double Projection( const Footprint& box, double axis )
	{
		return box.halfWidth * std::abs( std::cos( axis - box.angle ) ) + box.halfHeight * std::abs( std::sin( axis - box.angle ) );
	}
	inline bool Intersects( const Footprint& a, const Footprint& b )
	{
		constexpr double halfPi = 1.5707963267948966;
		for (double axis : {a.angle, a.angle + halfPi, b.angle, b.angle + halfPi})
		{
			const double distance = std::abs( (a.x - b.x) * std::cos( axis ) + (a.y - b.y) * std::sin( axis ) );
			if (distance >= Projection( a, axis ) + Projection( b, axis )) return false;
		}
		return true;
	}
	// Cursor picking extends beyond the placement envelope. Keep the entire
	// physical footprint on the actual surface when the cursor approaches an edge.
	inline Pose ClampToSurface( Pose pose, const Surface& surface, Format format, bool book )
	{
		const Footprint bounds = Bounds( pose, format, book );
		const double dx = bounds.x - pose.x, dy = bounds.y - pose.y;
		const double mx = surface.width*.5 - Projection( bounds, 0 );
		const double my = surface.height*.5 - Projection( bounds, 1.5707963267948966 );
		if (mx >= 0) { const double limit = (std::max)(0.0,mx-1e-8); pose.x = std::clamp( bounds.x,-limit,limit )-dx; }
		if (my >= 0) { const double limit = (std::max)(0.0,my-1e-8); pose.y = std::clamp( bounds.y,-limit,limit )-dy; }
		return pose;
	}
	struct Transfer
	{
		int selected = -1, selectedClip = -1;
		Pose draft;
		bool preview = false, allowed = false;
		bool Active() const { return selected >= 0 || selectedClip >= 0; }
		void BeginBook( int book, Pose pose ) { *this = {}; selected = book; draft = pose; }
		void BeginClip( int clip, Pose pose ) { *this = {}; selectedClip = clip; draft = pose; }
		void Hover( Pose pose, bool valid ) { draft = pose; preview = true; allowed = valid; }
		void Leave() { preview = allowed = false; }
		void Cancel() { *this = {}; }
	};
	inline bool TurningLeafVisible( double progress ) { return progress >= 0 && progress < 2.0/3.0; }
	class State
	{
		public:
			std::vector<Instance> books;
			std::vector<Surface> surfaces;
			std::vector<Clip> clips;
			bool ValidBook( int book ) const { return book >= 0 && book < static_cast<int>(books.size()); }
			bool ValidClip( int clip ) const { return clip >= 0 && clip < static_cast<int>(clips.size()); }
			int Find( const std::string& id ) const
			{
				for (size_t i = 0; i < books.size(); i++) if (books[i].id == id) return static_cast<int>(i);
				return -1;
			}
			int FreeClip() const
			{
				for (size_t i = 0; i < clips.size(); i++) if (clips[i].pose.surface < 0 && clips[i].book < 0) return static_cast<int>(i);
				return -1;
			}
			bool Fits( const Pose& pose, Format format, bool book, int ignoreClip = -1, int secondIgnore = -1 ) const
			{
				if (pose.surface < 0 || pose.surface >= static_cast<int>(surfaces.size()) || !std::isfinite( pose.x ) || !std::isfinite( pose.y ) || !std::isfinite( pose.angle )) return false;
				const Surface& surface = surfaces[pose.surface];
				if (book && format == Format::Large && surface.maximum == Format::Small) return false;
				const Footprint bounds = Bounds( pose, format, book );
				if (std::abs( bounds.x ) + Projection( bounds, 0 ) > surface.width * .5 || std::abs( bounds.y ) + Projection( bounds, 1.5707963267948966 ) > surface.height * .5) return false;
				for (const auto& obstacle : surface.blocked) if (Intersects( bounds,obstacle )) return false;
				for (size_t i = 0; i < clips.size(); i++)
				{
					const auto& clip = clips[i];
					if (static_cast<int>(i) != ignoreClip && static_cast<int>(i) != secondIgnore && clip.pose.surface == pose.surface && Intersects( bounds, Bounds( clip.pose, clip.format, clip.book >= 0 ) )) return false;
				}
				return true;
			}
			bool CanPlace( int book, const Pose& pose, int clip = -1 ) const
			{
				if (!ValidBook( book )) return false;
				const int own = books[book].clip;
				if (clip < 0) clip = own >= 0 ? own : FreeClip();
				if (!ValidClip( clip ) || (clips[clip].book >= 0 && clips[clip].book != book)) return false;
				return Fits( pose, books[book].format, true, clip, own );
			}
			bool Place( int book, Pose pose, int clip = -1 )
			{
				if (!CanPlace( book, pose, clip )) return false;
				Instance& instance = books[book];
				if (clip < 0) clip = instance.clip >= 0 ? instance.clip : FreeClip();
				if (instance.clip >= 0 && instance.clip != clip) clips[instance.clip] = {};
				pose.angle = std::remainder( pose.angle, 6.283185307179586 );
				const bool first = instance.pose.surface < 0;
				instance.pose = pose;
				instance.clip = clip;
				if (first) instance.open = true;
				clips[clip] = {pose, instance.format, book};
				return true;
			}
			bool Return( int book, bool leaveClip = false )
			{
				if (!ValidBook( book ) || books[book].clip < 0) return false;
				Instance& instance = books[book];
				if (leaveClip) clips[instance.clip].book = -1;
				else clips[instance.clip] = {};
				instance.clip = -1;
				instance.pose = {};
				instance.open = false;
				instance.tether = false;
				return true;
			}
			bool PlaceClip( int clip, Pose pose, Format format )
			{
				if (!ValidClip( clip ) || clips[clip].book >= 0 || !Fits( pose, format, false, clip )) return false;
				pose.angle = std::remainder( pose.angle, 6.283185307179586 );
				clips[clip] = {pose, format, -1};
				return true;
			}
			bool ReturnClip( int clip )
			{
				if (!ValidClip( clip ) || clips[clip].book >= 0 || clips[clip].pose.surface < 0) return false;
				clips[clip] = {};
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
			bool ToggleTether( int book )
			{
				if (!ValidBook( book ) || books[book].pose.surface < 0) return false;
				books[book].tether = !books[book].tether;
				return true;
			}
			bool Restore( int book, Pose pose, int page, int bookmark, bool open, int clip = -1 )
			{
				if (!ValidBook( book )) return false;
				Instance& instance = books[book];
				Return( book );
				instance.page = std::clamp( page, 1, instance.pageCount - 1 );
				instance.bookmark = (bookmark >= 1 && bookmark < instance.pageCount) ? bookmark : -1;
				if (pose.surface < 0) return true;
				if (!Place( book, pose, clip )) return false;
				instance.open = open;
				return true;
			}
	};
}
#endif
