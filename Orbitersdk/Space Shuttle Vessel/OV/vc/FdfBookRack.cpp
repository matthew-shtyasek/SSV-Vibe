/****************************************************************************
  This file is part of Space Shuttle Vessel
  Physical FDF interaction, portable clamps and device mesh lifetime.
  Space Shuttle Vessel is free software under GPL version 2 or later.
  **************************************************************************/
#include "FdfBookRack.h"
#include "FdfBookMap.h"
#include "../Atlantis.h"
#include "../Atlantis_vc_defs.h"
#include "../ParameterValues.h"
#include "../checklist/ChecklistController.h"
#include "../../SSVSound.h"
#include <cJSON.h>
#include <array>
#include <fstream>
#include <sstream>
#include <filesystem>
#include <stdexcept>
#include <iomanip>

namespace
{
	using fdfbook::Format;
	using fdfbook::Pose;
	constexpr UINT Undefined = static_cast<UINT>(-1);
	constexpr int BookArea = 6200, ClipArea = 6300, SurfaceArea = 6400, TabArea = 6500, MarkArea = 6600;
	constexpr int AreaLimit = 25, PageSound = 28, ClipSound = 29;
	constexpr double TurnDuration = .32, MoveDuration = .20;
	using Json = std::unique_ptr<cJSON, decltype(&cJSON_Delete)>;
	Json ReadJson( const std::string& path )
	{
		std::ifstream input( path, std::ios::binary );
		std::ostringstream buffer;
		buffer << input.rdbuf();
		return Json( cJSON_Parse( buffer.str().c_str() ), cJSON_Delete );
	}
	const cJSON* Field( const cJSON* object, const char* name ) { return cJSON_GetObjectItemCaseSensitive( object, name ); }
	std::string String( const cJSON* object, const char* name )
	{
		const auto* field = Field( object, name );
		return cJSON_IsString( field ) ? field->valuestring : "";
	}
	int Integer( const cJSON* object, const char* name )
	{
		const auto* field = Field( object, name );
		return cJSON_IsNumber( field ) ? field->valueint : -1;
	}
	double Number( const cJSON* array, int i )
	{
		const auto* value = cJSON_GetArrayItem( array, i );
		if (!cJSON_IsNumber( value ) || !std::isfinite( value->valuedouble )) throw std::runtime_error( "FDF invalid coordinate" );
		return value->valuedouble;
	}
	double Dimension( const cJSON* object, const char* key )
	{
		const auto* value = Field( object, key );
		if (!cJSON_IsNumber( value ) || value->valuedouble <= 0 || !std::isfinite( value->valuedouble )) throw std::runtime_error( "FDF invalid dimension" );
		return value->valuedouble;
	}
	VECTOR3 Vector( const cJSON* object, const char* name )
	{
		const auto* a = Field( object, name );
		return _V( Number( a, 0 ), Number( a, 1 ), Number( a, 2 ) );
	}
	Format ParseFormat( const std::string& value )
	{
		if (value == "small") return Format::Small;
		if (value == "large") return Format::Large;
		throw std::runtime_error( "FDF invalid format" );
	}
	bool SafeId( const std::string& id )
	{
		return !id.empty() && id.find_first_not_of( "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_-" ) == std::string::npos;
	}
	struct Frame
	{
		VECTOR3 center, normal, up, right;
		Frame( const VECTOR3& center_ = _V( 0, 0, 0 ), const VECTOR3& normal_ = _V( 0, 0, 1 ), const VECTOR3& up_ = _V( 0, 1, 0 ) ) : center( center_ ), normal( unit( normal_ ) )
		{
			up = unit( up_ - normal * dotp( normal, up_ ) );
			right = unit( crossp( normal, up ) );
		}
		Frame At( double x, double y, double angle ) const
		{
			return Frame( center + right*x + up*y, normal, up*std::cos( angle ) - right*std::sin( angle ) );
		}
	};
	struct Link { double left, top, right, bottom; std::string book; int page; };
	struct Page { std::string asset; std::vector<Link> links; };
	struct Edition { std::string labels; std::vector<Page> pages; std::vector<int> legacy; std::array<int,4> tabs = {1,1,1,1}; };
	struct Saved { std::string id, surface; int page = 1, bookmark = -1, clip = -1; double x = 0, y = 0, angle = 0; bool open = true, legacy = false; };
	struct SavedClip { int clip; std::string surface; double x,y,angle; Format format; };
	struct TextureSlot { SURFHANDLE original = nullptr, handle = nullptr; std::string key; };
	struct Mesh
	{
		UINT index = Undefined;
		MESHHANDLE source = nullptr;
		DEVMESHHANDLE device = nullptr;
		std::array<TextureSlot,2> textures;
		bool visible = false, rotated = false, failed = false;
		Frame frame;
		double depth = 1;
	};
	struct WorkSurface { std::string id; Frame frame; };
	struct Locker { std::string id; Frame frame; Format format; int count; };
	struct Cell { Frame frame; int locker; };
	struct View
	{
		Mesh closed, open, leaf, bookmark;
		Frame displayed, start;
		bool positioned = false, ready = false, reverse = false, closing = false;
		double motion = 0, turn = 0, depth = 1;
		std::string turningPage;
	};
}

namespace vc
{
	struct FdfBookRack::Impl
	{
		Atlantis* sts;
		fdfbook::State state;
		std::vector<Edition> editions;
		std::vector<WorkSurface> surfaces;
		std::vector<Locker> lockers;
		std::vector<Cell> cells;
		std::vector<View> views;
		std::vector<Mesh> clipMeshes, lockerMeshes;
		struct ClipMotion { Frame start, target; double time = 0; };
		std::vector<ClipMotion> clipMotions;
		std::vector<Saved> saved;
		std::vector<SavedClip> savedClips;
		std::vector<NTVERTEX> scratch;
		std::string assetRoot;
		VISHANDLE visual = nullptr;
		bool initialized = false, inCabin = false, pendingVisual = false;
		int selected = -1, selectedClip = -1;
		Pose draft;
		bool preview = false, rotating = false, dragging = false;
		double retry = 0, previousAperture = 0;
		int zoomed = -1;
		explicit Impl( Atlantis* sts_ ) : sts( sts_ ) {}
		~Impl() { ResetZoom(); ReleaseAll(); }
		void ResetZoom()
		{
			if (zoomed >= 0 && oapiCameraInternal()) oapiCameraSetAperture( previousAperture );
			zoomed = -1;
		}
		void Zoom( int book )
		{
			if (zoomed >= 0) { ResetZoom(); return; }
			previousAperture = oapiCameraAperture();
			oapiCameraSetAperture( (std::min)( previousAperture, .20 ) );
			zoomed = book;
		}
		void Sound( int id ) const { if (sts->GetSound()) sts->GetSound()->PlayWav( id, false, .45f ); }
		VECTOR3 Offset() const { return VC_OFFSET + sts->GetOrbiterCoGOffset(); }
		void Add( Mesh& mesh, const std::string& name )
		{
			mesh.source = oapiLoadMeshGlobal( ("SSV\\FDF\\" + name).c_str() );
			if (!mesh.source) throw std::runtime_error( "Missing FDF mesh " + name );
			const VECTOR3 offset = Offset();
			mesh.index = sts->AddMesh( mesh.source, &offset );
			for (unsigned i = 0; i < mesh.textures.size(); i++) mesh.textures[i].original = oapiGetTextureHandle( mesh.source, i+1 );
			sts->SetMeshVisibilityMode( mesh.index, MESHVIS_NEVER );
		}
		bool Device( Mesh& mesh )
		{
			if (!visual || mesh.index == Undefined) return false;
			if (!mesh.device) mesh.device = sts->GetDevMesh( visual, mesh.index );
			if (!mesh.device) pendingVisual = true;
			return mesh.device != nullptr;
		}
		void Release( Mesh& mesh )
		{
			for (unsigned i = 0; i < mesh.textures.size(); i++)
			{
				auto& slot = mesh.textures[i];
				if (!slot.handle) continue;
				if (mesh.device) oapiSetTexture( mesh.device, i+1, slot.original );
				oapiReleaseTexture( slot.handle );
				slot.handle = nullptr;
				slot.key.clear();
			}
		}
		void ReleaseAll()
		{
			for (auto& view : views) for (auto* mesh : {&view.closed,&view.open,&view.leaf,&view.bookmark}) { Release( *mesh ); mesh->device = nullptr; mesh->rotated = false; mesh->failed = false; }
			for (auto& mesh : clipMeshes) { Release( mesh ); mesh.device = nullptr; mesh.rotated = false; mesh.failed = false; }
		}
		void Hide( Mesh& mesh )
		{
			if (mesh.visible) { sts->SetMeshVisibilityMode( mesh.index, MESHVIS_NEVER ); mesh.visible = false; }
			Release( mesh );
		}
		bool Texture( Mesh& mesh, unsigned index, const std::string& key )
		{
			auto& slot = mesh.textures[index-1];
			if (slot.handle && slot.key == key) return true;
			if (!Device( mesh )) return false;
			std::string path = assetRoot + key;
			std::replace( path.begin(), path.end(), '/', '\\' );
			const SURFHANDLE next = oapiLoadTexture( path.c_str() );
			if (!next) { oapiWriteLogV( "(SSV_OV) [WARN] FDF texture %s missing", key.c_str() ); return false; }
			if (!oapiSetTexture( mesh.device, index, next )) { oapiReleaseTexture( next ); return false; }
			if (slot.handle) oapiReleaseTexture( slot.handle );
			slot.handle = next;
			slot.key = key;
			return true;
		}
		bool Display( Mesh& mesh, const Frame& frame, double depth = 1, double turn = -1, Format format = Format::Small )
		{
			if (mesh.index == Undefined || mesh.failed) return false;
			if (!mesh.visible) { sts->SetMeshVisibilityMode( mesh.index, MESHVIS_VC ); mesh.visible = true; }
			VECTOR3 position;
			if (sts->GetMeshOffset( mesh.index, position ))
			{
				const VECTOR3 delta = Offset()+frame.center-position;
				if (length( delta ) > 1e-8) sts->ShiftMesh( mesh.index,delta );
			}
			if (!Device( mesh )) return false;
			if (turn < 0 && mesh.rotated && length( frame.normal-mesh.frame.normal ) < 1e-8 && length( frame.up-mesh.frame.up ) < 1e-8 && depth == mesh.depth) return true;
			const double hinge = -fdfbook::Width( format )*.5 + .002;
			for (DWORD g = 0; g < oapiMeshGroupCount( mesh.source ); g++)
			{
				const MESHGROUP* group = oapiMeshGroup( mesh.source, g );
				if (!group || !group->nVtx) continue;
				scratch.resize( group->nVtx );
				for (DWORD i = 0; i < group->nVtx; i++)
				{
					const NTVERTEX& v = group->Vtx[i];
					double x = v.x, y = v.y*depth, nx = v.nx, ny = v.ny/depth;
					if (turn >= 0)
					{
						const double dx = x-hinge, dy = y-.0017*depth;
						const double theta = PI*turn + .30*std::sin( PI*turn )*(std::max)( 0.0, dx/fdfbook::Width( format ) );
						const double c = std::cos( theta ), s = std::sin( theta );
						x = hinge + dx*c-dy*s; y = .0017*depth + dx*s+dy*c;
						const double a = nx*c-ny*s; ny = nx*s+ny*c; nx = a;
					}
					const VECTOR3 p = frame.right*x+frame.normal*y+frame.up*v.z;
					const VECTOR3 n = unit( frame.right*nx+frame.normal*ny+frame.up*v.nz );
					scratch[i] = v;
					scratch[i].x = static_cast<float>(p.x); scratch[i].y = static_cast<float>(p.y); scratch[i].z = static_cast<float>(p.z);
					scratch[i].nx = static_cast<float>(n.x); scratch[i].ny = static_cast<float>(n.y); scratch[i].nz = static_cast<float>(n.z);
				}
				GROUPEDITSPEC spec = {};
				spec.flags = GRPEDIT_VTXCRD | GRPEDIT_VTXNML;
				spec.Vtx = scratch.data(); spec.nVtx = group->nVtx;
				if (oapiEditMeshGroup( mesh.device, g, &spec ) != 0)
				{
					oapiWriteLogV( "(SSV_OV) [WARN] FDF device mesh %u group %u transform failed",mesh.index,g );
					mesh.failed = true;
					Hide( mesh );
					return false;
				}
			}
			mesh.frame = frame; mesh.depth = depth; mesh.rotated = turn < 0;
			return true;
		}
		void LoadLayout()
		{
			const Json layout = ReadJson( "Config\\SSV\\FDF\\layout.json" );
			if (!layout || Integer( layout.get(), "schema" ) != 2) throw std::runtime_error( "FDF layout version" );
			const cJSON* array = Field( layout.get(), "mounts" );
			for (int i = 0; i < cJSON_GetArraySize( array ); i++)
			{
				const auto* item = cJSON_GetArrayItem( array, i );
				const auto id = String( item, "id" );
				if (!SafeId( id ) || i >= 100) throw std::runtime_error( "FDF surface ID" );
				surfaces.push_back( {id,Frame( Vector( item,"center" ),Vector( item,"normal" ) )} );
				state.surfaces.push_back( {ParseFormat( String( item,"format" ) ),Dimension( item,"width" ),Dimension( item,"height" )} );
			}
			const Json clearance = ReadJson( "Config\\SSV\\FDF\\clearance.json" );
			if (!clearance) throw std::runtime_error( "FDF clearance missing" );
			for (size_t i = 0; i < surfaces.size(); i++)
			{
				const auto* blocks = Field( clearance.get(),surfaces[i].id.c_str() );
				if (!cJSON_IsArray( blocks )) throw std::runtime_error( "FDF clearance surface missing" );
				for (int j = 0; j < cJSON_GetArraySize( blocks ); j++)
				{
					const auto* rect = cJSON_GetArrayItem( blocks,j );
					state.surfaces[i].blocked.push_back( {Number( rect,0 ),Number( rect,1 ),0,Number( rect,2 ),Number( rect,3 )} );
				}
			}
			array = Field( layout.get(), "containers" );
			for (int i = 0; i < cJSON_GetArraySize( array ); i++)
			{
				const auto* item = cJSON_GetArrayItem( array, i );
				const std::string id = String( item,"id" );
				const int count = Integer( item,"count" );
				if (!SafeId( id ) || count < 1 || count > 12) throw std::runtime_error( "FDF locker" );
				lockers.push_back( {id,Frame( Vector( item,"center" ),Vector( item,"normal" ) ),ParseFormat( String( item,"format" ) ),count} );
			}
		}
		bool LoadEditions( const std::string& mission )
		{
			assetRoot = "SSV\\FDF\\" + mission + "\\";
			const Json data = ReadJson( "Textures\\" + assetRoot + "runtime.json" );
			if (!data || Integer( data.get(),"schema" ) != 1) return false;
			const auto* books = Field( data.get(),"books" );
			for (int i = 0; i < cJSON_GetArraySize( books ); i++)
			{
				const auto* b = cJSON_GetArrayItem( books,i );
				const std::string id = String( b,"id" );
				if (!SafeId( id ) || state.Find( id ) >= 0 || i >= AreaLimit) throw std::runtime_error( "FDF edition" );
				const Format format = ParseFormat( String( b,"format" ) );
				Edition edition; edition.labels = String( b,"spine" );
				const auto* pages = Field( b,"pages" );
				for (int j = 0; j < cJSON_GetArraySize( pages ); j++)
				{
					const auto* item = cJSON_GetArrayItem( pages,j ); Page page; page.asset = String( item,"asset" );
					if (page.asset.empty()) throw std::runtime_error( "FDF page asset" );
					const auto* links = Field( item,"links" );
					const double width = format == Format::Small ? 768.0 : 791.0;
					for (int l = 0; l < cJSON_GetArraySize( links ); l++)
					{
						const auto* link = cJSON_GetArrayItem( links,l ); const auto* r = Field( link,"rect" ); const auto* d = Field( link,"destination" );
						page.links.push_back( {Number( r,0 )/width,Number( r,1 )/1024,Number( r,2 )/width,Number( r,3 )/1024,String( d,"book" ),Integer( d,"page" )} );
					}
					edition.pages.push_back( std::move( page ) );
				}
				if (edition.pages.size() < 2) throw std::runtime_error( "FDF edition pages" );
				const auto* tabs = Field( b,"tabs" );
				for (int t = 0; t < 4; t++) { const int page = Integer( cJSON_GetArrayItem( tabs,t ),"page" ); if (page > 0 && page < static_cast<int>(edition.pages.size())) edition.tabs[t] = page; }
				const auto* legacy = Field( b,"legacy" );
				for (int j = 0; j < cJSON_GetArraySize( legacy ); j++) edition.legacy.push_back( static_cast<int>(Number( legacy,j )) );
				state.books.push_back( {id,format,static_cast<int>(edition.pages.size())} );
				editions.push_back( std::move( edition ) );
			}
			return !editions.empty();
		}
		int SurfaceIndex( const std::string& id ) const
		{
			for (size_t i = 0; i < surfaces.size(); i++) if (surfaces[i].id == id) return static_cast<int>(i);
			return -1;
		}
		Frame SurfaceFrame( const Pose& pose ) const { return surfaces[pose.surface].frame.At( pose.x,pose.y,pose.angle ); }
		Frame ClipFrame( const Pose& pose, Format format, double depth = 1 ) const
		{
			Frame frame = SurfaceFrame( pose );
			frame.center += frame.up*(fdfbook::Height( format )*.5-.004)+frame.normal*(.001+.0025*(depth-1));
			return frame;
		}
		void AssignStorage()
		{
			std::vector<int> used( lockers.size(),0 );
			for (const auto& book : state.books)
			{
				int index = -1;
				for (size_t i = 0; i < lockers.size(); i++) if (used[i] < lockers[i].count && lockers[i].format == book.format) { index = static_cast<int>(i); break; }
				if (index < 0 && book.format == Format::Small) for (size_t i = 0; i < lockers.size(); i++) if (used[i] < lockers[i].count) { index = static_cast<int>(i); break; }
				if (index < 0) throw std::runtime_error( "FDF storage capacity" );
				const int slot = used[index]++;
				const Locker& locker = lockers[index];
				const double height = locker.format == Format::Small ? .2921 : .2413;
				Frame frame = locker.frame.At( 0,height*.5-fdfbook::Width( book.format )*.5+.030+(locker.count-1-slot)*.014,-PI*.5 );
				frame.center += locker.frame.normal*(.018+slot*.018);
				cells.push_back( {frame,index} );
			}
		}
		void Initialize()
		{
			if (initialized) return;
			try
			{
				LoadLayout(); std::string mission = "SSV Default Checklist";
				if (const auto* checklist = sts->GetChecklist()) { const std::filesystem::path path( checklist->GetLoadedFileName() ); if (!path.stem().empty()) mission = path.stem().string(); }
				if (!LoadEditions( mission ) && !LoadEditions( "SSV Default Checklist" )) throw std::runtime_error( "FDF mission resources missing" );
				AssignStorage(); state.clips.resize( state.books.size() ); views.resize( state.books.size() ); clipMeshes.resize( state.clips.size() ); clipMotions.resize( state.clips.size() ); lockerMeshes.resize( lockers.size() );
				for (size_t i = 0; i < lockers.size(); i++) Add( lockerMeshes[i],lockers[i].id );
				for (size_t i = 0; i < views.size(); i++)
				{
					View& view = views[i]; const std::string suffix = state.books[i].format == Format::Small ? "_small" : "_large";
					Add( view.closed,"closed"+suffix ); Add( view.open,"open"+suffix ); Add( view.leaf,"leaf"+suffix ); Add( view.bookmark,"bookmark"+suffix );
					view.depth = std::clamp( .75 + state.books[i].pageCount*.025,.85,2.4 );
					Add( clipMeshes[i],"clamp" );
				}
				for (const auto& entry : saved)
				{
					const int book = state.Find( entry.id );
					if (book < 0) continue;
					const auto& legacy = editions[book].legacy;
					const auto map = [&](int page) { return entry.legacy && page > 0 && page < static_cast<int>(legacy.size()) ? legacy[page] : page; };
					state.Restore( book,{SurfaceIndex( entry.surface ),entry.x,entry.y,entry.angle},map( entry.page ),map( entry.bookmark ),entry.open,entry.clip );
				}
				for (const auto& entry : savedClips) state.PlaceClip( entry.clip,{SurfaceIndex( entry.surface ),entry.x,entry.y,entry.angle},entry.format );
				if (sts->GetSound())
				{
					sts->GetSound()->LoadWav( PageSound,"Sound\\_CustomVesselsSounds\\SSV\\FDF_page.wav",XRSound::PlaybackType::InternalOnly );
					sts->GetSound()->LoadWav( ClipSound,"Sound\\_CustomVesselsSounds\\SSV\\FDF_clip.wav",XRSound::PlaybackType::InternalOnly );
				}
				initialized = true;
				oapiWriteLogV( "(SSV_OV) [INFO] FDF2 %s: %d books, %d surfaces",mission.c_str(),static_cast<int>(state.books.size()),static_cast<int>(surfaces.size()) );
			}
			catch (const std::exception& e) { oapiWriteLogV( "(SSV_OV) [WARN] FDF unavailable: %s",e.what() ); }
		}
		Frame Target( int book ) const
		{
			if (selected == book && preview) return SurfaceFrame( draft );
			return state.books[book].pose.surface >= 0 ? SurfaceFrame( state.books[book].pose ) : cells[book].frame;
		}
		void RefreshBook( int book, double dt = 0 )
		{
			View& view = views[book]; const auto& instance = state.books[book];
			if (!inCabin) { view.ready = false; Hide( view.closed ); Hide( view.open ); Hide( view.leaf ); Hide( view.bookmark ); return; }
			Frame frame = Target( book );
			if (view.motion > 0)
			{
				view.motion = (std::max)( 0.0,view.motion-dt ); const double t = 1-view.motion/MoveDuration;
				const VECTOR3 normal = view.start.normal*(1-t)+frame.normal*t;
				const VECTOR3 up = view.start.up*(1-t)+frame.up*t;
				const VECTOR3 center = view.start.center*(1-t)+frame.center*t;
				if (length( normal ) > .1 && length( crossp( normal,up ) ) > .1) frame = Frame( center,normal,up );
				else frame.center = center;
			}
			view.displayed = frame; view.positioned = true;
			const bool mounted = instance.pose.surface >= 0 || (selected == book && preview);
			if (!mounted) { view.turn = 0; view.closing = false; }
			else if (view.turn > 0) view.turn = (std::max)( 0.0,view.turn-dt );
			const bool open = mounted && (instance.open || (view.closing && view.turn > 0) || (selected == book && preview && instance.pose.surface < 0));
			Mesh& visible = open ? view.open : view.closed; Mesh& hidden = open ? view.closed : view.open;
			Hide( hidden );
			const bool displayed = Display( visible,frame,view.depth );
			view.ready = displayed && Texture( visible,1,editions[book].pages[open ? instance.page : 0].asset ) && Texture( visible,2,editions[book].labels );
			if (!view.ready)
			{
				// A new D3D9 device mesh can be created on the next visual frame.
				// Retain visibility for that retry, but disable its click areas.
				if (displayed || visible.failed) Hide( visible );
				Hide( view.leaf ); Hide( view.bookmark ); view.turn = 0;
				return;
			}
			if (view.turn > 0 && mounted)
			{
				const double progress = view.turn/TurnDuration;
				if (Display( view.leaf,frame,view.depth,view.reverse ? progress : 1-progress,instance.format )) Texture( view.leaf,1,view.turningPage );
				else Hide( view.leaf );
			}
			else Hide( view.leaf );
			if (mounted && instance.bookmark >= 1) Display( view.bookmark,frame,view.depth ); else Hide( view.bookmark );
		}
		int DraftClip() const { return selectedClip >= 0 ? selectedClip : selected >= 0 ? (state.books[selected].clip >= 0 ? state.books[selected].clip : state.FreeClip()) : -1; }
		void RefreshClips( double dt = 0 )
		{
			const int moving = preview ? DraftClip() : -1;
			for (size_t i = 0; i < state.clips.size(); i++)
			{
				const auto& clip = state.clips[i]; auto& mesh = clipMeshes[i]; auto& motion = clipMotions[i];
				if (!inCabin) { Hide( mesh ); continue; }
				if (static_cast<int>(i) == moving) { motion.time = 0; Display( mesh,ClipFrame( draft,selected >= 0 ? state.books[selected].format : clip.format,selected >= 0 ? views[selected].depth : 1 ) ); }
				else if (clip.pose.surface >= 0) { motion.time = 0; Display( mesh,ClipFrame( clip.pose,clip.format,clip.book >= 0 ? views[clip.book].depth : 1 ) ); }
				else if (motion.time > 0)
				{
					motion.time = (std::max)( 0.0,motion.time-dt );
					Frame f = motion.start; f.center = motion.start.center*(motion.time/MoveDuration)+motion.target.center*(1-motion.time/MoveDuration);
					if (motion.time > 0) Display( mesh,f ); else Hide( mesh );
				}
				else Hide( mesh );
			}
		}
		void Refresh()
		{
			if (!initialized) return;
			pendingVisual = false;
			for (size_t i = 0; i < lockers.size(); i++) if (inCabin) Display( lockerMeshes[i],lockers[i].frame ); else Hide( lockerMeshes[i] );
			for (size_t i = 0; i < views.size(); i++) RefreshBook( static_cast<int>(i) );
			RefreshClips();
		}
		void Quad( int id, const Frame& frame, const VECTOR3& center, double width, double height ) const
		{
			const VECTOR3 c = center + Offset(); const VECTOR3 r = frame.right*(width*.5), u = frame.up*(height*.5);
			oapiVCSetAreaClickmode_Quadrilateral( id,c-r+u,c+r+u,c-r-u,c+r-u );
		}
		void SyncAreas()
		{
			if (!inCabin) return;
			const VECTOR3 inactive = _V( 0,-100,-100 );
			for (size_t i = 0; i < state.books.size(); i++)
			{
				const auto& book = state.books[i]; const double w = fdfbook::Width( book.format ), h = fdfbook::Height( book.format );
				const Frame f = Target( static_cast<int>(i) );
				const bool placed = book.pose.surface >= 0;
				const bool moving = selected == static_cast<int>(i) && preview;
				const bool failed = !views[i].ready || (placed && book.open ? views[i].open.failed : views[i].closed.failed);
				if (failed) Quad( BookArea+static_cast<int>(i),f,inactive,w,h );
				else if (placed && !moving) Quad( BookArea+static_cast<int>(i),f,f.center+f.normal*.009,w,h );
				else if (!moving)
				{
					const Frame& locker = lockers[cells[i].locker].frame;
					Quad( BookArea+static_cast<int>(i),locker,f.center+locker.up*(w*.5-.010)+locker.normal*.005,h,.025 );
				}
				else Quad( BookArea+static_cast<int>(i),f,inactive,w,h );
				for (int tab = 0; tab < 4; tab++)
				{
					const VECTOR3 center = f.center+f.right*(w*.5+.006)+f.up*(h*.5-.022-tab*.038)+f.normal*.004;
					Quad( TabArea+4*static_cast<int>(i)+tab,f,placed && book.open && !moving && !failed ? center : inactive,.013,.0254 );
				}
				Quad( MarkArea+static_cast<int>(i),f,placed && book.bookmark >= 1 && !moving && !failed && !views[i].bookmark.failed ? f.center+f.right*(w*.5-.022)+f.up*(h*.5+.007)+f.normal*.006 : inactive,.012,.014 );
			}
			for (size_t i = 0; i < state.clips.size(); i++)
			{
				const auto& clip = state.clips[i];
				const Frame frame = clip.pose.surface >= 0 ? ClipFrame( clip.pose,clip.format,clip.book >= 0 ? views[clip.book].depth : 1 ) : Frame();
				Quad( ClipArea+static_cast<int>(i),frame,clip.pose.surface >= 0 && !clipMeshes[i].failed && !(preview && DraftClip() == static_cast<int>(i)) ? frame.center+frame.up*.020+frame.normal*.020 : inactive,.054,.038 );
			}
			for (size_t i = 0; i < surfaces.size(); i++)
			{
				const Frame& frame = surfaces[i].frame;
				Quad( SurfaceArea+static_cast<int>(i),frame,selected >= 0 || selectedClip >= 0 ? frame.center : inactive,state.surfaces[i].width,state.surfaces[i].height );
			}
		}
		void RegisterVC()
		{
			if (!initialized) return;
			ResetZoom(); const int mode = sts->GetVCMode();
			inCabin = (mode >= VC_CDR && mode <= VC_AFTWORKSTATION) || mode == VC_PANELR4 || mode == VC_PANELL4;
			if (inCabin)
			{
				const int click = PANEL_MOUSE_LBDOWN | PANEL_MOUSE_RBDOWN | PANEL_MOUSE_ONREPLAY;
				for (size_t i = 0; i < state.books.size(); i++)
				{
					oapiVCRegisterArea( BookArea+static_cast<int>(i),PANEL_REDRAW_NEVER,click );
					oapiVCRegisterArea( MarkArea+static_cast<int>(i),PANEL_REDRAW_NEVER,click );
					for (int t = 0; t < 4; t++) oapiVCRegisterArea( TabArea+4*static_cast<int>(i)+t,PANEL_REDRAW_NEVER,click );
				}
				for (size_t i = 0; i < state.clips.size(); i++) oapiVCRegisterArea( ClipArea+static_cast<int>(i),PANEL_REDRAW_NEVER,click );
				for (size_t i = 0; i < surfaces.size(); i++) oapiVCRegisterArea( SurfaceArea+static_cast<int>(i),PANEL_REDRAW_NEVER,click|PANEL_MOUSE_LBUP|PANEL_MOUSE_LBPRESSED );
			}
			Refresh();
			SyncAreas();
		}
		void Cancel()
		{
			selected = selectedClip = -1; preview = rotating = dragging = false; draft = {}; Refresh(); SyncAreas();
		}
		void BeginBook( int book )
		{
			Cancel(); selected = book; draft = state.books[book].pose; ResetZoom(); Sound( ClipSound ); SyncAreas();
		}
		void BeginClip( int clip )
		{
			Cancel(); selectedClip = clip; draft = state.clips[clip].pose; Sound( ClipSound ); SyncAreas();
		}
		void StartMotion( int book )
		{
			View& view = views[book]; if (view.positioned) { view.start = view.displayed; view.motion = MoveDuration; }
		}
		void Return( int book, bool leaveClip )
		{
			const int clip = state.books[book].clip;
			if (clip >= 0 && !leaveClip) clipMotions[clip] = {ClipFrame( state.clips[clip].pose,state.clips[clip].format,views[book].depth ),cells[book].frame,MoveDuration};
			if (!state.Return( book,leaveClip )) return;
			StartMotion( book ); ResetZoom(); Sound( ClipSound ); Cancel();
		}
		void Turn( int book, int page )
		{
			const int previous = state.books[book].page;
			if (previous == page || !state.Page( book,page )) return;
			View& view = views[book];
			if (state.books[book].open && visual && inCabin && !Texture( view.open,1,editions[book].pages[page].asset )) { state.Page( book,previous ); return; }
			view.turningPage = editions[book].pages[previous].asset; view.turn = state.books[book].open ? TurnDuration : 0; view.reverse = page < previous; view.closing = false; Sound( PageSound ); RefreshBook( book );
		}
		void ToggleOpen( int book )
		{
			auto& instance = state.books[book]; instance.open = !instance.open;
			View& view = views[book]; view.turningPage = editions[book].pages[0].asset; view.turn = TurnDuration; view.reverse = !instance.open; view.closing = !instance.open;
			Sound( PageSound ); RefreshBook( book ); SyncAreas();
		}
		bool DraftValid( const Pose& pose, int attachment = -1 ) const
		{
			if (!(selected >= 0 ? state.CanPlace( selected,pose,attachment ) : selectedClip >= 0 && state.Fits( pose,state.clips[selectedClip].format,false,selectedClip ))) return false;
			const int own = DraftClip();
			const Format format = selected >= 0 ? state.books[selected].format : state.clips[selectedClip].format;
			const auto bounds = fdfbook::Bounds( pose,format,selected >= 0 );
			const Frame f = surfaces[pose.surface].frame.At( bounds.x,bounds.y,bounds.angle );
			// Neighboring non-coplanar surfaces have no shared (u,v) coordinates.
			// Compare conservative 3D envelopes, including the clamp thickness.
			const auto extent = [](const Frame& a, const fdfbook::Footprint& b)
			{
				return _V( std::abs(a.right.x)*b.halfWidth+std::abs(a.up.x)*b.halfHeight+std::abs(a.normal.x)*.04,
					std::abs(a.right.y)*b.halfWidth+std::abs(a.up.y)*b.halfHeight+std::abs(a.normal.y)*.04,
					std::abs(a.right.z)*b.halfWidth+std::abs(a.up.z)*b.halfHeight+std::abs(a.normal.z)*.04 );
			};
			const VECTOR3 e = extent( f,bounds );
			for (size_t i = 0; i < state.clips.size(); i++)
			{
				const auto& clip = state.clips[i];
				if (static_cast<int>(i) == own || static_cast<int>(i) == attachment || clip.pose.surface < 0 || clip.pose.surface == pose.surface) continue;
				const auto other = fdfbook::Bounds( clip.pose,clip.format,clip.book >= 0 );
				const Frame g = surfaces[clip.pose.surface].frame.At( other.x,other.y,other.angle );
				const VECTOR3 size = e+extent( g,other ), d = f.center-g.center;
				if (std::abs(d.x)<size.x && std::abs(d.y)<size.y && std::abs(d.z)<size.z) return false;
			}
			return true;
		}
		bool SurfaceMouse( int surface, int event, const VECTOR3& point )
		{
			if (selected < 0 && selectedClip < 0) return false;
			if (event & PANEL_MOUSE_RBDOWN) { Cancel(); return true; }
			if (event & PANEL_MOUSE_LBDOWN)
			{
				rotating = (GetKeyState( VK_SHIFT ) & 0x8000) != 0;
				if (rotating) draft.angle += ((GetKeyState( VK_CONTROL ) & 0x8000) ? -1 : 1)*PI/12;
				dragging = true;
			}
			if (!dragging) return true;
			const auto& s = state.surfaces[surface];
			Pose candidate = {surface,(point.x-.5)*s.width,(.5-point.y)*s.height,draft.angle};
			if (selectedClip >= 0)
			{
				const double shift = fdfbook::Height( state.clips[selectedClip].format )*.5+.012;
				candidate.x += shift*std::sin( candidate.angle ); candidate.y -= shift*std::cos( candidate.angle );
			}
			if (DraftValid( candidate )) { draft = candidate; preview = true; Refresh(); }
			else { preview = false; Refresh(); }
			if (event & PANEL_MOUSE_LBUP)
			{
				dragging = false;
				if (!rotating && preview && (selected < 0 || views[selected].ready) && DraftClip() >= 0 && clipMeshes[DraftClip()].visible && clipMeshes[DraftClip()].rotated && !clipMeshes[DraftClip()].failed)
				{
					const bool result = selected >= 0 ? state.Place( selected,draft ) : state.PlaceClip( selectedClip,draft,state.clips[selectedClip].format );
					if (result) { Sound( ClipSound ); Cancel(); }
				}
				rotating = false;
			}
			return true;
		}
		bool Mouse( int id, int event, const VECTOR3& point )
		{
			if (!initialized || !inCabin) return false;
			const bool left = (event & PANEL_MOUSE_LBDOWN) != 0, right = (event & PANEL_MOUSE_RBDOWN) != 0;
			const bool ctrl = (GetKeyState( VK_CONTROL ) & 0x8000) != 0, shift = (GetKeyState( VK_SHIFT ) & 0x8000) != 0;
			if (id >= SurfaceArea && id < SurfaceArea+static_cast<int>(surfaces.size())) return SurfaceMouse( id-SurfaceArea,event,point );
			const bool bookArea = id >= BookArea && id < BookArea+static_cast<int>(state.books.size());
			const bool clipArea = id >= ClipArea && id < ClipArea+static_cast<int>(state.clips.size());
			const bool tabArea = id >= TabArea && id < TabArea+4*static_cast<int>(state.books.size());
			const bool markArea = id >= MarkArea && id < MarkArea+static_cast<int>(state.books.size());
			if (selected >= 0 || selectedClip >= 0)
			{
				if (right && (bookArea || clipArea || tabArea || markArea)) { Cancel(); return true; }
				if (left && selected >= 0 && clipArea)
				{
					const int clip = id-ClipArea; const auto& c = state.clips[clip];
					if (c.book < 0 && c.pose.surface >= 0)
					{
						Pose target = c.pose; const double difference = (fdfbook::Height( c.format )-fdfbook::Height( state.books[selected].format ))*.5;
						target.x -= difference*std::sin( target.angle ); target.y += difference*std::cos( target.angle );
					if (DraftValid( target,clip ) && state.Place( selected,target,clip )) { StartMotion( selected ); Sound( ClipSound ); Cancel(); }
					}
					return true;
				}
				if (bookArea && left) { BeginBook( id-BookArea ); return true; }
				return bookArea || clipArea || tabArea || markArea;
			}
			if (clipArea)
			{
				const int clip = id-ClipArea; const int book = state.clips[clip].book;
				if (right && book >= 0) Return( book,true );
				else if (right && state.clips[clip].pose.surface >= 0)
				{
					clipMotions[clip] = {ClipFrame( state.clips[clip].pose,state.clips[clip].format ),lockers.front().frame,MoveDuration};
					if (state.ReturnClip( clip )) { Sound( ClipSound ); Refresh(); SyncAreas(); }
				}
				else if (left && book >= 0) BeginBook( book );
				else if (left && state.clips[clip].pose.surface >= 0) BeginClip( clip );
				return true;
			}
			if (tabArea) { if (left) Turn( (id-TabArea)/4,editions[(id-TabArea)/4].tabs[(id-TabArea)%4] ); return true; }
			if (markArea)
			{
				const int book = id-MarkArea;
				if (right) { state.books[book].bookmark = -1; RefreshBook( book ); SyncAreas(); }
				else if (left) Turn( book,state.books[book].bookmark );
				return true;
			}
			if (!bookArea) return false;
			const int book = id-BookArea; const auto& instance = state.books[book];
			if (instance.pose.surface < 0) { if (left) BeginBook( book ); return true; }
			if (right) { Return( book,ctrl ); return true; }
			if (!left) return true;
			if (shift) { state.Mark( book ); Sound( ClipSound ); RefreshBook( book ); SyncAreas(); return true; }
			if (ctrl) { Zoom( book ); return true; }
			if (point.x < .10) { BeginBook( book ); return true; }
			if (!instance.open || point.y < .095) { ToggleOpen( book ); return true; }
			if (point.y > .89) { Turn( book,instance.page+(point.x < .5 ? -1 : 1) ); return true; }
			for (const auto& link : editions[book].pages[instance.page].links)
			{
				if (point.x < link.left || point.x > link.right || point.y < link.top || point.y > link.bottom) continue;
				const int target = state.Find( link.book );
				if (target >= 0) { Turn( target,link.page ); if (state.books[target].pose.surface < 0) BeginBook( target ); }
				return true;
			}
			return true;
		}
		void Step( double dt )
		{
			if (!initialized || !inCabin) return;
			if (pendingVisual && visual) { retry += dt; if (retry >= .25) { retry = 0; Refresh(); SyncAreas(); } }
			for (size_t i = 0; i < views.size(); i++) if (views[i].turn > 0 || views[i].motion > 0) RefreshBook( static_cast<int>(i),dt );
			if (std::any_of( clipMotions.begin(),clipMotions.end(),[]( const ClipMotion& m ) { return m.time > 0; } )) RefreshClips( dt );
		}
		void VisualCreated( VISHANDLE vis ) { visual = vis; Refresh(); SyncAreas(); }
		void VisualDestroyed( VISHANDLE vis )
		{
			if (visual != vis) return;
			ReleaseAll(); for (auto& mesh : lockerMeshes) { mesh.device = nullptr; mesh.rotated = false; mesh.failed = false; }
			visual = nullptr;
		}
	};

	FdfBookRack::FdfBookRack( Atlantis* sts ) : impl( std::make_unique<Impl>( sts ) ) {}
	FdfBookRack::~FdfBookRack() = default;
	void FdfBookRack::Initialize() { impl->Initialize(); }
	void FdfBookRack::VisualCreated( VISHANDLE vis ) { impl->VisualCreated( vis ); }
	void FdfBookRack::VisualDestroyed( VISHANDLE vis ) { impl->VisualDestroyed( vis ); }
	void FdfBookRack::RegisterVC() { impl->RegisterVC(); }
	void FdfBookRack::Step( double dt ) { impl->Step( dt ); }
	bool FdfBookRack::OnVCMouseEvent( int id, int event, VECTOR3& point ) { return impl->Mouse( id,event,point ); }
	void FdfBookRack::Save( FILEHANDLE scn ) const
	{
		for (const auto& book : impl->state.books)
		{
			std::ostringstream data; data << std::setprecision( 12 ) << book.id << ' ' << (book.pose.surface >= 0 ? impl->surfaces[book.pose.surface].id : "-") << ' ' << book.page << ' ' << book.bookmark << ' ' << book.pose.x << ' ' << book.pose.y << ' ' << book.pose.angle << ' ' << book.open << ' ' << book.clip;
			const std::string line = data.str(); oapiWriteScenario_string( scn,"FDF_BOOK",const_cast<char*>(line.c_str()) );
		}
		for (size_t i = 0; i < impl->state.clips.size(); i++)
		{
			const auto& clip = impl->state.clips[i]; if (clip.book >= 0 || clip.pose.surface < 0) continue;
			std::ostringstream data; data << std::setprecision( 12 ) << "@clip " << i << ' ' << impl->surfaces[clip.pose.surface].id << ' ' << clip.pose.x << ' ' << clip.pose.y << ' ' << clip.pose.angle << ' ' << (clip.format == Format::Small ? 0 : 1);
			const std::string line = data.str(); oapiWriteScenario_string( scn,"FDF_BOOK",const_cast<char*>(line.c_str()) );
		}
	}
	void FdfBookRack::Parse( const char* line )
	{
		std::istringstream input( line ); Saved entry;
		if (!(input >> entry.id)) return;
		if (entry.id == "@clip")
		{
			SavedClip clip; int format;
			if (input >> clip.clip >> clip.surface >> clip.x >> clip.y >> clip.angle >> format) { clip.format = format == 0 ? Format::Small : Format::Large; impl->savedClips.push_back( clip ); }
			return;
		}
		if (!(input >> entry.surface >> entry.page >> entry.bookmark) || !SafeId( entry.id )) return;
		// Previous FDF saves end at the bookmark and use the recommended center.
		if (!(input >> entry.x >> entry.y >> entry.angle >> entry.open >> entry.clip)) { entry.x = 0; entry.y = -.017; entry.angle = 0; entry.open = true; entry.clip = -1; entry.legacy = true; }
		impl->saved.push_back( entry );
	}
}
