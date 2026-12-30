/****************************************************************************
  This file is part of Space Shuttle Vessel
  Physical FDF instance, portable clamp and continuous surface placement state.
  Space Shuttle Vessel is free software under GPL version 2 or later.
  **************************************************************************/
#ifndef _FDFBOOKMAP_H_
#define _FDFBOOKMAP_H_
#include <OrbiterAPI.h>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <istream>
#include <limits>
#include <ostream>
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
		int reading = -1;
	};
	struct Clip { Pose pose; Format format = Format::Small; int book = -1; double depth = 1; };
	inline double BookDepth(int pages) { return std::clamp(.75+pages*.025,.85,2.4); }
	struct Footprint
	{
		double x, y, angle, halfWidth, halfHeight;
	};
	struct Surface { Format maximum; double width, height; std::vector<Footprint> blocked; double bodyWidth = 0, bodyHeight = 0; };
	inline Pose Grip( Pose pose, Format format )
	{
		const double shift = Height( format )*.5-.004;
		pose.x -= shift*std::sin( pose.angle ); pose.y += shift*std::cos( pose.angle );
		return pose;
	}
	inline Pose AtGrip( Pose grip, Format format )
	{
		const double shift = Height( format )*.5-.004;
		grip.x += shift*std::sin( grip.angle ); grip.y -= shift*std::cos( grip.angle );
		return grip;
	}
	inline Pose SnapBook( const Clip& clip, Format format ) { return AtGrip( Grip( clip.pose,clip.format ),format ); }
	inline double BookmarkDepth( int page, int marked, int count, bool open )
	{
		if (open && page == marked) return .004;
		const double delta = static_cast<double>(marked-page)/(std::max)(1,count-1);
		return !open ? -.0005 : delta > 0 ? .0012-.0015*std::clamp(delta,0.0,1.0) : -.0011+.0005*std::clamp(delta,-1.0,0.0);
	}
	inline unsigned Modifiers( bool ctrl, bool shift, bool alt ) { return (ctrl?1u:0u)|(shift?2u:0u)|(alt?4u:0u); }
	inline int PlacementRotation( unsigned modifiers ) { return modifiers == 2 ? 1 : modifiers == 3 ? -1 : 0; }
	// Round-off tolerance also covers reader angles saved with the previous 12-digit precision.
	inline bool LimitReaderValue( double& value, double limit )
	{
		if (!std::isfinite(value) || std::abs(value)>limit+1e-12) return false;
		value=std::clamp(value,-limit,limit);
		return true;
	}
	struct ReaderAdjustment
	{
		double x=0, y=0, z=0, tilt=0;
		bool Limit( double tiltLimit )
		{
			return LimitReaderValue(x,.08) && LimitReaderValue(y,.08) && LimitReaderValue(z,.08) && LimitReaderValue(tilt,tiltLimit);
		}
		void Save( std::ostream& output ) const
		{
			output << std::setprecision(std::numeric_limits<double>::max_digits10) << x << ' ' << y << ' ' << z << ' ' << tilt;
		}
		bool Parse( std::istream& input ) { return static_cast<bool>(input >> x >> y >> z >> tilt); }
	};

	/** Directions of the kneeboard reading-position adjustment (station-local x/y/z and tilt). */
	enum class AdjustMove { ADJ_LEFT = 0, ADJ_RIGHT, ADJ_DOWN, ADJ_UP, ADJ_NEAR, ADJ_FAR, ADJ_TILT_UP, ADJ_TILT_DOWN };

	/** Pure keyboard decision for the adjustment mode (modifiers use Modifiers(ctrl, shift, alt): Ctrl=1, Shift=2, Alt=4). */
	enum class AdjustKeyCmd { None, Toggle, Save, Cancel, MoveLeft, MoveRight, MoveDown, MoveUp, MoveNear, MoveFar, MoveTiltUp, MoveTiltDown };

	inline unsigned int AdjustToggleKey( int choice )
	{
		switch (choice)
		{
			case 0: return OAPI_KEY_K;
			case 1: return OAPI_KEY_B;
			case 2: return OAPI_KEY_V;
			case 3: return OAPI_KEY_N;
			case 4: return OAPI_KEY_F10;
			case 5: return OAPI_KEY_F10;
		}
		return OAPI_KEY_K;
	}
	inline unsigned int AdjustToggleMods( int choice )
	{
		switch (choice)
		{
			case 0: case 1: case 2: case 3: return 3u;// Ctrl+Shift
			case 4: return 2u;// Shift
			case 5: return 1u;// Ctrl
		}
		return 3u;
	}
	inline AdjustKeyCmd MapAdjustKey( unsigned int key, unsigned int mods, int toggleChoice, bool sessionActive )
	{
		if (key == AdjustToggleKey( toggleChoice ) && mods == AdjustToggleMods( toggleChoice )) return AdjustKeyCmd::Toggle;
		if (!sessionActive || mods != 0u) return AdjustKeyCmd::None;
		switch (key)
		{
			case OAPI_KEY_ESCAPE: return AdjustKeyCmd::Cancel;
			case OAPI_KEY_RETURN: return AdjustKeyCmd::Save;
			case OAPI_KEY_LEFT: return AdjustKeyCmd::MoveLeft;
			case OAPI_KEY_RIGHT: return AdjustKeyCmd::MoveRight;
			case OAPI_KEY_DOWN: return AdjustKeyCmd::MoveDown;
			case OAPI_KEY_UP: return AdjustKeyCmd::MoveUp;
			case OAPI_KEY_PRIOR: return AdjustKeyCmd::MoveNear;
			case OAPI_KEY_NEXT: return AdjustKeyCmd::MoveFar;
			case OAPI_KEY_9: return AdjustKeyCmd::MoveTiltUp;
			case OAPI_KEY_0: return AdjustKeyCmd::MoveTiltDown;
		}
		return AdjustKeyCmd::None;
	}
	inline bool KeyCmdToMove( AdjustKeyCmd cmd, AdjustMove& move )
	{
		switch (cmd)
		{
			case AdjustKeyCmd::MoveLeft: move = AdjustMove::ADJ_LEFT; return true;
			case AdjustKeyCmd::MoveRight: move = AdjustMove::ADJ_RIGHT; return true;
			case AdjustKeyCmd::MoveDown: move = AdjustMove::ADJ_DOWN; return true;
			case AdjustKeyCmd::MoveUp: move = AdjustMove::ADJ_UP; return true;
			case AdjustKeyCmd::MoveNear: move = AdjustMove::ADJ_NEAR; return true;
			case AdjustKeyCmd::MoveFar: move = AdjustMove::ADJ_FAR; return true;
			case AdjustKeyCmd::MoveTiltUp: move = AdjustMove::ADJ_TILT_UP; return true;
			case AdjustKeyCmd::MoveTiltDown: move = AdjustMove::ADJ_TILT_DOWN; return true;
			default: return false;
		}
	}
	inline constexpr int ADJUST_MOVE_COUNT = 8;
	inline constexpr double ADJUST_POS_STEP_M = .02;
	inline constexpr double ADJUST_TILT_STEP_DEG = 5.0;
	inline constexpr double ADJUST_TILT_LIMIT_RAD = 20.0 * 0.017453292519943295;
	inline constexpr double ADJUST_REPEAT_DELAY_S = .35;
	inline constexpr double ADJUST_REPEAT_RATE_S = .12;

	/** Applies one position/tilt step to a candidate and keeps it only if it stays inside the adjustment limits. */
	inline bool ApplyAdjustMove( ReaderAdjustment& draft, AdjustMove move, double tiltLimitRad = ADJUST_TILT_LIMIT_RAD )
	{
		const double degRad = 0.017453292519943295;
		ReaderAdjustment next = draft;
		switch (move)
		{
			case AdjustMove::ADJ_LEFT: next.x -= ADJUST_POS_STEP_M; break;
			case AdjustMove::ADJ_RIGHT: next.x += ADJUST_POS_STEP_M; break;
			case AdjustMove::ADJ_DOWN: next.y -= ADJUST_POS_STEP_M; break;
			case AdjustMove::ADJ_UP: next.y += ADJUST_POS_STEP_M; break;
			case AdjustMove::ADJ_NEAR: next.z += ADJUST_POS_STEP_M; break;
			case AdjustMove::ADJ_FAR: next.z -= ADJUST_POS_STEP_M; break;
			case AdjustMove::ADJ_TILT_UP: next.tilt += ADJUST_TILT_STEP_DEG * degRad; break;
			case AdjustMove::ADJ_TILT_DOWN: next.tilt -= ADJUST_TILT_STEP_DEG * degRad; break;
			default: return false;
		}
		if (!next.Limit( tiltLimitRad )) return false;
		draft = next;
		return true;
	}

	/**
	 * Modal session for adjusting a station's reading position: draft preview without touching the saved setting until Save;
	 * Cancel restores the exact original setting. Handles discrete/auto-repeat timing of held THC-assigned commands.
	 */
	struct ReaderAdjustSession
	{
		bool active = false;
		int station = -1, book = -1;
		ReaderAdjustment before{}, draft{};
		bool held[ADJUST_MOVE_COUNT] = {};
		double heldTime[ADJUST_MOVE_COUNT] = {};

		bool Begin( int st, int bk, const ReaderAdjustment& current )
		{
			if (active || st < 0 || bk < 0) return false;
			active = true; station = st; book = bk; before = draft = current;
			ResetRepeat();
			return true;
		}
		/** Commits (save=true) or discards (save=false) the draft into target. */
		bool Finish( ReaderAdjustment& target, bool save )
		{
			if (!active) return false;
			target = save ? draft : before;
			active = false; station = -1; book = -1;
			ResetRepeat();
			return true;
		}
		void Reset()
		{
			active = false; station = -1; book = -1; before = draft = ReaderAdjustment{};
			ResetRepeat();
		}
		void ResetRepeat()
		{
			for (int i = 0; i < ADJUST_MOVE_COUNT; i++) { held[i] = false; heldTime[i] = 0.0; }
		}
		/**
		 * Computes which commands fire on this frame for the held-button mask (8 booleans, indexed by AdjustMove 0..7):
		 * a rising edge fires immediately, then repeats after ADJUST_REPEAT_DELAY_S every ADJUST_REPEAT_RATE_S while held.
		 */
		unsigned int PollHeld( const bool nowHeld[ADJUST_MOVE_COUNT], double dt )
		{
			unsigned int fire = 0;
			if (!active) return 0;
			for (int i = 0; i < ADJUST_MOVE_COUNT; i++)
			{
				if (!nowHeld[i]) { held[i] = false; heldTime[i] = 0.0; continue; }
				if (!held[i]) { held[i] = true; heldTime[i] = 0.0; fire |= (1u << i); continue; }
				heldTime[i] += dt;
				if (heldTime[i] >= ADJUST_REPEAT_DELAY_S)
				{
					// one step per poll; carry excess up to the next interval without burst storms on a long frame
					heldTime[i] = ADJUST_REPEAT_DELAY_S - ADJUST_REPEAT_RATE_S;
					if (heldTime[i] < 0.0) heldTime[i] = 0.0;
					fire |= (1u << i);
				}
			}
			return fire;
		}
	};
	// Perpendicular distance to the picking ray, evaluated at the visible clamp
	// body (not the glass plane), so oblique views retain the same snap target.
	inline double AttachmentScore( double along, double distanceSquared )
	{
		if (along<=0) return std::numeric_limits<double>::infinity();
		const double radius=std::sqrt((std::max)(0.0,distanceSquared-along*along));
		return radius<=.085 ? along+2*radius : std::numeric_limits<double>::infinity();
	}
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
		const Footprint bounds = Bounds( pose, format, book && surface.bodyWidth <= 0 );
		const double dx = bounds.x - pose.x, dy = bounds.y - pose.y;
		const double mx = surface.width*.5 - Projection( bounds, 0 );
		const double my = surface.height*.5 - Projection( bounds, 1.5707963267948966 );
		if (mx >= 0) { const double limit = (std::max)(0.0,mx-1e-8); pose.x = std::clamp( bounds.x,-limit,limit )-dx; }
		if (my >= 0) { const double limit = (std::max)(0.0,my-1e-8); pose.y = std::clamp( bounds.y,-limit,limit )-dy; }
		return pose;
	}
	struct Transfer
	{
		int selected = -1, selectedClip = -1, attachment = -1;
		Pose draft;
		bool preview = false, allowed = false;
		bool Active() const { return selected >= 0 || selectedClip >= 0; }
		void BeginBook( int book, Pose pose ) { *this = {}; selected = book; draft = pose; }
		void BeginClip( int clip, Pose pose ) { *this = {}; selectedClip = clip; draft = pose; }
		void Hover( Pose pose, bool valid, int snapped = -1 ) { draft = pose; preview = true; allowed = valid; attachment = snapped; }
		void Leave() { preview = allowed = false; attachment = -1; }
		void Cancel() { *this = {}; }
	};
	inline bool TurningLeafVisible( double progress ) { return progress >= 0 && progress < 2.0/3.0; }
	inline double TurningLeafProgress( double remainingFraction, bool reverse ) { return reverse ? remainingFraction : 1-remainingFraction; }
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
				const Footprint anchor = Bounds( pose, format, book && surface.bodyWidth <= 0 );
				if (std::abs( anchor.x ) + Projection( anchor, 0 ) > surface.width * .5 || std::abs( anchor.y ) + Projection( anchor, 1.5707963267948966 ) > surface.height * .5) return false;
				if (surface.bodyWidth > 0 && (std::abs(bounds.x)+Projection(bounds,0)>surface.bodyWidth*.5 || std::abs(bounds.y)+Projection(bounds,1.5707963267948966)>surface.bodyHeight*.5)) return false;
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
				if (!ValidBook( book ) || books[book].reading >= 0) return false;
				const int own = books[book].clip;
				if (clip < 0) clip = own >= 0 ? own : FreeClip();
				if (!ValidClip( clip ) || (clips[clip].book >= 0 && clips[clip].book != book)) return false;
				const Pose candidate=clips[clip].book<0 && clips[clip].pose.surface>=0 ? SnapBook(clips[clip],books[book].format) : pose;
				return Fits( candidate, books[book].format, true, clip, own );
			}
			bool Place( int book, Pose pose, int clip = -1 )
			{
				if (ValidBook(book) && ValidClip(clip) && clips[clip].book<0 && clips[clip].pose.surface>=0) pose=SnapBook(clips[clip],books[book].format);
				if (!CanPlace( book, pose, clip )) return false;
				Instance& instance = books[book];
				if (clip < 0) clip = instance.clip >= 0 ? instance.clip : FreeClip();
				if (instance.clip >= 0 && instance.clip != clip) clips[instance.clip] = {};
				pose.angle = std::remainder( pose.angle, 6.283185307179586 );
				const bool first = instance.pose.surface < 0;
				instance.pose = pose;
				instance.clip = clip;
				if (first) instance.open = true;
				const double depth=clips[clip].pose.surface>=0?clips[clip].depth:BookDepth(instance.pageCount);
				clips[clip] = {pose, instance.format, book,depth};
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
				instance.reading = -1;
				return true;
			}
			bool PlaceClip( int clip, Pose pose, Format format )
			{
				if (!ValidClip( clip ) || clips[clip].book >= 0 || !Fits( pose, format, false, clip )) return false;
				pose.angle = std::remainder( pose.angle, 6.283185307179586 );
				const double depth=clips[clip].depth;
				clips[clip] = {pose, format, -1,depth};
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
				if (!ValidBook( book ) || books[book].pose.surface < 0 || books[book].reading >= 0) return false;
				books[book].tether = !books[book].tether;
				return true;
			}
			int ReadingBook( int station ) const
			{
				if (station < 0) return -1;
				for (size_t i=0;i<books.size();i++) if (books[i].reading == station) return static_cast<int>(i);
				return -1;
			}
			bool Read( int book, int station )
			{
				if (!ValidBook(book) || books[book].pose.surface < 0 || books[book].reading >= 0 || station < 0 || ReadingBook(station)>=0) return false;
				books[book].reading=station; return true;
			}
			bool EndRead( int book )
			{
				if (!ValidBook(book) || books[book].reading<0) return false;
				books[book].reading=-1; return true;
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
