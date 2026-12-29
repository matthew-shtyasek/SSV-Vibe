/****************************************************************************
  This file is part of Space Shuttle Vessel
  Physical Flight Data File interaction and resource lifetime.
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
#include <limits>
#include <stdexcept>

namespace
{
	using fdfbook::Format;
	constexpr UINT Undefined = static_cast<UINT>(-1);
	constexpr int StorageArea = 6200;
	constexpr int MountArea = 6300;
	constexpr int AreaLimit = 100;
	constexpr int PageSound = 28;
	constexpr int ClipSound = 29;
	constexpr double TurnDuration = .28;
	UINT LeafGroup = 3;
	using Json = std::unique_ptr<cJSON, decltype(&cJSON_Delete)>;

	Json ReadJson( const std::string& path )
	{
		std::ifstream input( path, std::ios::binary );
		std::ostringstream buffer;
		buffer << input.rdbuf();
		return Json( cJSON_Parse( buffer.str().c_str() ), cJSON_Delete );
	}
	const cJSON* Field( const cJSON* object, const char* name )
	{
		return cJSON_GetObjectItemCaseSensitive( object, name );
	}
	std::string String( const cJSON* object, const char* name )
	{
		const cJSON* field = Field( object, name );
		return cJSON_IsString( field ) ? field->valuestring : "";
	}
	int Integer( const cJSON* object, const char* name )
	{
		const cJSON* field = Field( object, name );
		return cJSON_IsNumber( field ) ? field->valueint : -1;
	}
	double Number( const cJSON* array, int index )
	{
		const cJSON* item = cJSON_GetArrayItem( array, index );
		if (!cJSON_IsNumber( item )) throw std::runtime_error( "FDF invalid coordinate" );
		return item->valuedouble;
	}
	VECTOR3 Vector( const cJSON* object, const char* name )
	{
		const cJSON* array = Field( object, name );
		return _V( Number( array, 0 ), Number( array, 1 ), Number( array, 2 ) );
	}
	Format ParseFormat( const std::string& value )
	{
		if (value == "small") return Format::Small;
		if (value == "large") return Format::Large;
		throw std::runtime_error( "FDF invalid book format" );
	}
	bool SafeId( const std::string& id )
	{
		return !id.empty() && id.find_first_not_of( "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_-" ) == std::string::npos;
	}
	struct Frame
	{
		VECTOR3 center, normal, up, right;
		Frame( const VECTOR3& center_, const VECTOR3& normal_, const VECTOR3& up_ = _V( 0, 1, 0 ) ) : center( center_ ), normal( unit( normal_ ) )
		{
			up = unit( up_ - normal * dotp( normal, up_ ) );
			right = unit( crossp( normal, up ) );
		}
	};
	struct Link
	{
		double left, top, right, bottom;
		std::string book;
		int page;
	};
	struct Page { std::string asset; std::vector<Link> links; };
	struct Edition { std::string spine; std::vector<Page> pages; };
	struct Saved { std::string id, mount; int page, bookmark; };
	struct Mesh
	{
		UINT index = Undefined;
		DEVMESHHANDLE device = nullptr;
		SURFHANDLE originalBase = nullptr, originalLeaf = nullptr;
		SURFHANDLE texture = nullptr;
		SURFHANDLE oldTexture = nullptr;
		std::string key;
		UINT animation = Undefined;
		std::unique_ptr<MGROUP_ROTATE> turn;
		double elapsed = 0;
		bool visible = false;
		bool leaf = false;
	};
	struct Mount
	{
		std::string id, zone;
		Format maximum;
		Frame frame;
		UINT clip = Undefined;
		std::array<Mesh, 2> shapes;
		Mount( std::string id_, std::string zone_, Format maximum_, Frame frame_ ) : id( std::move( id_ ) ), zone( std::move( zone_ ) ), maximum( maximum_ ), frame( frame_ ) {}
		Mesh& Shape( Format size ) { return shapes[size == Format::Small ? 0 : 1]; }
		VECTOR3 Center( Format size ) const { return frame.center + frame.up * ((fdfbook::Height( maximum ) - fdfbook::Height( size )) * .5); }
	};
	struct Cell
	{
		std::string id;
		Frame frame;
		Mesh mesh;
		Cell( std::string id_, Frame frame_ ) : id( std::move( id_ ) ), frame( frame_ ) {}
	};
}

namespace vc
{
	struct FdfBookRack::Impl
	{
		Atlantis* sts;
		fdfbook::State state;
		std::vector<Edition> editions;
		std::vector<Mount> mounts;
		std::vector<Cell> cells;
		std::vector<Saved> saved;
		std::string assetRoot;
		VISHANDLE visual = nullptr;
		UINT containers = Undefined;
		bool initialized = false, inCabin = false, areas = false, pendingVisual = false;
		int selected = -1;
		double spineWidth = .20, spineHeight = .035, retry = 0;
		double previousAperture = 0;
		int zoomedBook = -1;

		explicit Impl( Atlantis* sts_ ) : sts( sts_ ) {}
		~Impl()
		{
			ResetZoom();
			for (auto& mount : mounts) for (auto& mesh : mount.shapes) ResetMesh( mesh );
			for (auto& cell : cells) ResetMesh( cell.mesh );
		}
		void ResetZoom()
		{
			if (zoomedBook >= 0 && oapiCameraInternal()) oapiCameraSetAperture( previousAperture );
			zoomedBook = -1;
		}
		void ToggleZoom( int book )
		{
			if (zoomedBook >= 0) { ResetZoom(); return; }
			previousAperture = oapiCameraAperture();
			oapiCameraSetAperture( (std::min)( previousAperture, .20 ) );
			zoomedBook = book;
		}
		void Sound( int id ) const { if (sts->GetSound()) sts->GetSound()->PlayWav( id, false, .45f ); }
		UINT Add( const std::string& name, Mesh* view = nullptr )
		{
			const MESHHANDLE mesh = oapiLoadMeshGlobal( ("SSV\\FDF\\" + name).c_str() );
			if (!mesh) { oapiWriteLogV( "(SSV_OV) [WARN] FDF missing mesh %s", name.c_str() ); return Undefined; }
			const VECTOR3 offset = VC_OFFSET + sts->GetOrbiterCoGOffset();
			const UINT index = sts->AddMesh( mesh, &offset );
			if (view)
			{
				view->originalBase = oapiGetTextureHandle( mesh, 1 );
				if (view->leaf) view->originalLeaf = oapiGetTextureHandle( mesh, 2 );
			}
			sts->SetMeshVisibilityMode( index, MESHVIS_NEVER );
			return index;
		}
		void Visibility( UINT mesh, bool show )
		{
			if (mesh != Undefined) sts->SetMeshVisibilityMode( mesh, show ? MESHVIS_VC : MESHVIS_NEVER );
		}
		void FinishTurn( Mesh& mesh )
		{
			if (!mesh.oldTexture) return;
			if (mesh.device && mesh.texture) oapiSetTexture( mesh.device, 2, mesh.texture );
			if (mesh.animation != Undefined) sts->SetAnimation( mesh.animation, 0 );
			oapiReleaseTexture( mesh.oldTexture );
			mesh.oldTexture = nullptr;
			mesh.elapsed = 0;
		}
		void Release( Mesh& mesh )
		{
			FinishTurn( mesh );
			if (mesh.texture)
			{
				if (mesh.device)
				{
					oapiSetTexture( mesh.device, 1, mesh.originalBase );
					if (mesh.leaf) oapiSetTexture( mesh.device, 2, mesh.originalLeaf );
				}
				oapiReleaseTexture( mesh.texture );
				mesh.texture = nullptr;
			}
			mesh.key.clear();
		}
		void ResetMesh( Mesh& mesh )
		{
			Release( mesh );
			if (mesh.animation != Undefined) sts->DelAnimation( mesh.animation );
			mesh.animation = Undefined;
			mesh.turn.reset();
		}
		bool Device( Mesh& mesh )
		{
			if (!visual || mesh.index == Undefined) return false;
			if (!mesh.device) mesh.device = sts->GetDevMesh( visual, mesh.index );
			if (!mesh.device) pendingVisual = true;
			return mesh.device != nullptr;
		}
		void Show( Mesh& mesh, bool show )
		{
			if (mesh.visible != show)
			{
				Visibility( mesh.index, show );
				mesh.visible = show;
			}
			if (!show) Release( mesh );
		}
		bool Texture( Mesh& mesh, const std::string& key, bool animate = false )
		{
			if (mesh.key == key && mesh.texture) return true;
			if (!Device( mesh )) return false;
			FinishTurn( mesh );
			std::string texturePath = assetRoot + key;
			std::replace( texturePath.begin(), texturePath.end(), '/', '\\' );
			const SURFHANDLE next = oapiLoadTexture( texturePath.c_str() );
			if (!next) { oapiWriteLogV( "(SSV_OV) [WARN] FDF failed to load %s", key.c_str() ); return false; }
			if (!oapiSetTexture( mesh.device, 1, next )) { oapiReleaseTexture( next ); return false; }
			if (mesh.leaf && animate && mesh.texture && mesh.animation != Undefined)
			{
				mesh.oldTexture = mesh.texture;
				sts->SetAnimation( mesh.animation, .02 );
			}
			else
			{
				if (mesh.leaf) oapiSetTexture( mesh.device, 2, next );
				if (mesh.texture) oapiReleaseTexture( mesh.texture );
			}
			mesh.texture = next;
			mesh.key = key;
			return true;
		}
		void Opening( Mesh& mesh, const std::string& cover )
		{
			if (!mesh.texture || !Device( mesh ) || mesh.animation == Undefined) return;
			FinishTurn( mesh );
			std::string texturePath = assetRoot + cover;
			std::replace( texturePath.begin(), texturePath.end(), '/', '\\' );
			const SURFHANDLE handle = oapiLoadTexture( texturePath.c_str() );
			if (handle && oapiSetTexture( mesh.device, 2, handle ))
			{
				mesh.oldTexture = handle;
				sts->SetAnimation( mesh.animation, .02 );
			}
			else if (handle) oapiReleaseTexture( handle );
		}
		void CreateShape( Mount& mount, Format size )
		{
			Mesh& mesh = mount.Shape( size );
			mesh.leaf = true;
			mesh.index = Add( "book_" + mount.id + (size == Format::Small ? "_small" : "_large"), &mesh );
			if (mesh.index == Undefined) return;
			const VECTOR3 pivot = mount.Center( size ) + mount.frame.up * (fdfbook::Height( size ) * .5 - .006) + mount.frame.normal * .008;
			mesh.turn = std::make_unique<MGROUP_ROTATE>( mesh.index, &LeafGroup, 1, pivot, mount.frame.right, static_cast<float>(PI * .86) );
			mesh.animation = sts->CreateAnimation( 0 );
			sts->AddAnimationComponent( mesh.animation, 0, 1, mesh.turn.get() );
		}
		void LoadLayout()
		{
			const Json layout = ReadJson( "Config\\SSV\\FDF\\layout.json" );
			if (!layout || Integer( layout.get(), "schema" ) != 1) throw std::runtime_error( "FDF layout missing or invalid" );
			const cJSON* array = Field( layout.get(), "mounts" );
			for (int i = 0; i < cJSON_GetArraySize( array ); i++)
			{
				const cJSON* item = cJSON_GetArrayItem( array, i );
				const std::string id = String( item, "id" );
				if (!SafeId( id ) || i >= AreaLimit) throw std::runtime_error( "FDF invalid mount ID" );
				const Format maximum = ParseFormat( String( item, "format" ) );
				mounts.emplace_back( id, String( item, "zone" ), maximum, Frame( Vector( item, "center" ), Vector( item, "normal" ) ) );
				state.mounts.push_back( maximum );
			}
			const cJSON* spine = Field( layout.get(), "spine" );
			const auto dimension = [spine]( const char* key ) { const cJSON* value = Field( spine, key ); if (!cJSON_IsNumber( value ) || value->valuedouble <= 0) throw std::runtime_error( "FDF invalid spine dimension" ); return value->valuedouble; };
			spineWidth = dimension( "width" );
			spineHeight = dimension( "height" );
			const double spacing = dimension( "spacing" );
			array = Field( layout.get(), "containers" );
			for (int i = 0; i < cJSON_GetArraySize( array ); i++)
			{
				const cJSON* item = cJSON_GetArrayItem( array, i );
				const std::string id = String( item, "id" );
				const int count = Integer( item, "count" );
				if (!SafeId( id ) || count < 1 || cells.size() + count > AreaLimit) throw std::runtime_error( "FDF invalid container" );
				const VECTOR3 center = Vector( item, "center" );
				for (int j = 0; j < count; j++)
				{
					const VECTOR3 position = center + _V( (j - (count - 1) / 2.0) * spacing, .025, 0 );
					cells.emplace_back( id + "_" + std::to_string( j ), Frame( position, _V( 0, 1, 0 ), _V( 1, 0, 0 ) ) );
				}
			}
		}
		bool LoadEditions( const std::string& mission )
		{
			assetRoot = "SSV\\FDF\\" + mission + "\\";
			const Json data = ReadJson( "Textures\\" + assetRoot + "runtime.json" );
			if (!data || Integer( data.get(), "schema" ) != 1) return false;
			const cJSON* books = Field( data.get(), "books" );
			for (int i = 0; i < cJSON_GetArraySize( books ); i++)
			{
				const cJSON* b = cJSON_GetArrayItem( books, i );
				const std::string id = String( b, "id" );
				if (!SafeId( id ) || state.Find( id ) >= 0) throw std::runtime_error( "FDF invalid edition" );
				const Format format = ParseFormat( String( b, "format" ) );
				Edition edition;
				edition.spine = String( b, "spine" );
				const cJSON* pages = Field( b, "pages" );
				for (int p = 0; p < cJSON_GetArraySize( pages ); p++)
				{
					const cJSON* item = cJSON_GetArrayItem( pages, p );
					Page page;
					page.asset = String( item, "asset" );
					if (page.asset.empty()) throw std::runtime_error( "FDF page without asset" );
					const cJSON* links = Field( item, "links" );
					const double width = format == Format::Small ? 768.0 : 791.0;
					for (int l = 0; l < cJSON_GetArraySize( links ); l++)
					{
						const cJSON* link = cJSON_GetArrayItem( links, l );
						const cJSON* rect = Field( link, "rect" );
						const cJSON* dest = Field( link, "destination" );
						page.links.push_back( {Number( rect, 0 ) / width, Number( rect, 1 ) / 1024, Number( rect, 2 ) / width, Number( rect, 3 ) / 1024, String( dest, "book" ), Integer( dest, "page" )} );
					}
					edition.pages.push_back( std::move( page ) );
				}
				if (edition.pages.size() < 2) throw std::runtime_error( "FDF edition without pages" );
				state.books.push_back( {id, format, static_cast<int>(edition.pages.size())} );
				editions.push_back( std::move( edition ) );
			}
			return !editions.empty();
		}
		int FindMount( const std::string& id ) const
		{
			for (size_t i = 0; i < mounts.size(); i++) if (mounts[i].id == id) return static_cast<int>(i);
			return -1;
		}
		void Initialize()
		{
			if (initialized) return;
			try
			{
				LoadLayout();
				std::string mission = "SSV Default Checklist";
				if (const auto* checklist = sts->GetChecklist())
				{
					const std::filesystem::path path( checklist->GetLoadedFileName() );
					if (!path.stem().empty()) mission = path.stem().string();
				}
				if (!LoadEditions( mission ) && !LoadEditions( "SSV Default Checklist" )) throw std::runtime_error( "FDF mission resources missing" );
				if (state.books.size() > cells.size()) throw std::runtime_error( "FDF mission exceeds configured storage" );
				containers = Add( "containers" );
				for (auto& mount : mounts)
				{
					mount.clip = Add( "clip_" + mount.id );
					CreateShape( mount, Format::Small );
					if (mount.maximum == Format::Large) CreateShape( mount, Format::Large );
				}
				for (size_t i = 0; i < state.books.size(); i++) cells[i].mesh.index = Add( "store_" + cells[i].id, &cells[i].mesh );
				for (const auto& entry : saved)
				{
					const int book = state.Find( entry.id );
					const int mount = FindMount( entry.mount );
					state.Restore( book, mount, entry.page, entry.bookmark );
				}
				if (sts->GetSound())
				{
					sts->GetSound()->LoadWav( PageSound, "Sound\\_CustomVesselsSounds\\SSV\\FDF_page.wav", XRSound::PlaybackType::InternalOnly );
					sts->GetSound()->LoadWav( ClipSound, "Sound\\_CustomVesselsSounds\\SSV\\FDF_clip.wav", XRSound::PlaybackType::InternalOnly );
				}
				initialized = true;
				oapiWriteLogV( "(SSV_OV) [INFO] FDF %s: %d editions, %d independent mounts", mission.c_str(), static_cast<int>(state.books.size()), static_cast<int>(mounts.size()) );
			}
			catch (const std::exception& e) { oapiWriteLogV( "(SSV_OV) [WARN] FDF unavailable: %s", e.what() ); }
		}
		void Refresh()
		{
			if (!initialized) return;
			pendingVisual = false;
			Visibility( containers, inCabin );
			for (size_t i = 0; i < state.books.size(); i++)
			{
				Mesh& mesh = cells[i].mesh;
				const bool show = inCabin && state.books[i].mount < 0;
				Show( mesh, show );
				if (show && visual) Texture( mesh, editions[i].spine );
			}
			for (size_t i = 0; i < mounts.size(); i++)
			{
				Mount& mount = mounts[i];
				Visibility( mount.clip, inCabin );
				const int book = state.Occupant( static_cast<int>(i) );
				for (Format size : {Format::Small, Format::Large})
				{
					Mesh& mesh = mount.Shape( size );
					const bool show = inCabin && book >= 0 && state.books[book].format == size;
					Show( mesh, show );
					if (show && visual) Texture( mesh, editions[book].pages[state.books[book].page].asset );
				}
			}
		}
		void Quad( int id, const Frame& frame, const VECTOR3& center, double width, double height ) const
		{
			const VECTOR3 offset = VC_OFFSET + sts->GetOrbiterCoGOffset();
			const VECTOR3 c = center + offset;
			const VECTOR3 r = frame.right * (width * .5), u = frame.up * (height * .5);
			oapiVCSetAreaClickmode_Quadrilateral( id, c-r+u, c+r+u, c-r-u, c+r-u );
		}
		void SyncAreas()
		{
			if (!areas || !inCabin) return;
			for (size_t i = 0; i < state.books.size(); i++)
			{
				const Cell& cell = cells[i];
				const VECTOR3 c = state.books[i].mount < 0 ? cell.frame.center + cell.frame.normal * .003 : _V( 0, -100, -100 );
				Quad( StorageArea + static_cast<int>(i), cell.frame, c, spineWidth, spineHeight );
			}
			for (size_t i = 0; i < mounts.size(); i++)
			{
				Mount& mount = mounts[i];
				const int book = state.Occupant( static_cast<int>(i) );
				if (book >= 0)
				{
					const Format size = state.books[book].format;
					Quad( MountArea + static_cast<int>(i), mount.frame, mount.Center( size ) + mount.frame.normal * .010, fdfbook::Width( size ), fdfbook::Height( size ) );
				}
				else
				{
					const VECTOR3 center = mount.frame.center + mount.frame.up * (fdfbook::Height( mount.maximum ) * .5 - .008) + mount.frame.normal * .012;
					Quad( MountArea + static_cast<int>(i), mount.frame, center, .062, .038 );
				}
			}
		}
		void RegisterVC()
		{
			if (!initialized) return;
			ResetZoom();
			const int mode = sts->GetVCMode();
			inCabin = (mode >= VC_CDR && mode <= VC_AFTWORKSTATION) || mode == VC_PANELR4 || mode == VC_PANELL4;
			areas = inCabin;
			if (inCabin)
			{
				for (size_t i = 0; i < state.books.size(); i++) oapiVCRegisterArea( StorageArea + static_cast<int>(i), PANEL_REDRAW_NEVER, PANEL_MOUSE_LBDOWN | PANEL_MOUSE_RBDOWN | PANEL_MOUSE_ONREPLAY );
				for (size_t i = 0; i < mounts.size(); i++) oapiVCRegisterArea( MountArea + static_cast<int>(i), PANEL_REDRAW_NEVER, PANEL_MOUSE_LBDOWN | PANEL_MOUSE_RBDOWN | PANEL_MOUSE_ONREPLAY );
				SyncAreas();
			}
			Refresh();
		}
		int Nearest( int book ) const
		{
			const int mode = sts->GetVCMode();
			const std::string zone = mode == VC_STBDSTATION ? "starboard" : (mode >= VC_AFTPILOT && mode <= VC_AFTWORKSTATION ? "aft" : "front");
			VECTOR3 camera;
			sts->GetCameraOffset( camera );
			camera -= VC_OFFSET + sts->GetOrbiterCoGOffset();
			double distance = (std::numeric_limits<double>::max)();
			int best = -1;
			for (size_t i = 0; i < mounts.size(); i++) if (mounts[i].zone == zone && state.CanPlace( book, static_cast<int>(i) ))
			{
				const VECTOR3 delta = mounts[i].frame.center - camera;
				const double range = dotp( delta, delta );
				if (range < distance) { best = static_cast<int>(i); distance = range; }
			}
			return best;
		}
		bool Place( int book, int mount )
		{
			const bool opening = state.ValidBook( book ) && state.books[book].mount < 0;
			if (!state.Place( book, mount )) return false;
			selected = -1;
			ResetZoom();
			Refresh();
			SyncAreas();
			if (opening) Opening( mounts[mount].Shape( state.books[book].format ), editions[book].pages[0].asset );
			Sound( ClipSound );
			return true;
		}
		void Close( int book )
		{
			if (!state.Close( book )) return;
			if (selected == book) selected = -1;
			ResetZoom();
			Refresh();
			SyncAreas();
			Sound( ClipSound );
		}
		void Turn( int book, int page )
		{
			if (!state.ValidBook( book ) || state.books[book].page == page) return;
			const int previous = state.books[book].page;
			if (!state.Page( book, page )) return;
			const auto& instance = state.books[book];
			if (instance.mount >= 0 && visual && inCabin && !Texture( mounts[instance.mount].Shape( instance.format ), editions[book].pages[page].asset, true ))
			{
				state.Page( book, previous );
				return;
			}
			Sound( PageSound );
		}
		void Follow( const Link& link )
		{
			const int book = state.Find( link.book );
			if (book < 0) return;
			Turn( book, link.page );
			if (state.books[book].mount < 0)
			{
				selected = book;
				const int target = Nearest( book );
				if (target >= 0) Place( book, target );
			}
		}
		bool Mouse( int id, int event, const VECTOR3& point )
		{
			if (!initialized || !inCabin) return false;
			const bool left = (event & PANEL_MOUSE_LBDOWN) != 0, right = (event & PANEL_MOUSE_RBDOWN) != 0;
			if (id >= StorageArea && id < StorageArea + static_cast<int>(state.books.size()))
			{
				const int book = id - StorageArea;
				if (state.books[book].mount >= 0) return false;
				if (left || right) selected = book;
				if (left) { const int target = Nearest( book ); if (target >= 0) Place( book, target ); }
				if (right) Sound( ClipSound );
				return true;
			}
			if (id < MountArea || id >= MountArea + static_cast<int>(mounts.size())) return false;
			const int mount = id - MountArea;
			const int book = state.Occupant( mount );
			if (book < 0)
			{
				if (left && selected >= 0) Place( selected, mount );
				return true;
			}
			if (right) { Close( book ); return true; }
			if (!left) return true;
			const int action = fdfbook::FooterAction( point.x, point.y );
			const auto& instance = state.books[book];
			switch (action)
			{
				case 0: Turn( book, instance.page - 1 ); return true;
				case 1: Turn( book, 1 ); return true;
				case 2: state.Mark( book ); Sound( ClipSound ); return true;
				case 3: Turn( book, instance.bookmark ); return true;
				case 4: selected = book; Sound( ClipSound ); return true;
				case 5: Turn( book, instance.page + 1 ); return true;
			}
			for (const auto& link : editions[book].pages[instance.page].links)
				if (point.x >= link.left && point.x <= link.right && point.y >= link.top && point.y <= link.bottom) { Follow( link ); return true; }
			if (point.y < .11) ToggleZoom( book );
			return true;
		}
		void Step( double dt )
		{
			if (!initialized || !inCabin) return;
			if (pendingVisual && visual)
			{
				retry += dt;
				if (retry >= .25) { retry = 0; Refresh(); }
			}
			for (auto& mount : mounts) for (auto& mesh : mount.shapes) if (mesh.oldTexture)
			{
				mesh.elapsed += dt;
				if (mesh.elapsed >= TurnDuration) FinishTurn( mesh );
				else sts->SetAnimation( mesh.animation, mesh.elapsed / TurnDuration );
			}
		}
		void VisualCreated( VISHANDLE vis )
		{
			visual = vis;
			Refresh();
		}
		void VisualDestroyed( VISHANDLE vis )
		{
			if (visual != vis) return;
			for (auto& mount : mounts) for (auto& mesh : mount.shapes) { Release( mesh ); mesh.device = nullptr; }
			for (auto& cell : cells) { Release( cell.mesh ); cell.mesh.device = nullptr; }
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
	bool FdfBookRack::OnVCMouseEvent( int id, int event, VECTOR3& point ) { return impl->Mouse( id, event, point ); }
	void FdfBookRack::Save( FILEHANDLE scn ) const
	{
		for (const auto& book : impl->state.books)
		{
			const std::string mount = book.mount >= 0 ? impl->mounts[book.mount].id : "-";
			const std::string data = book.id + " " + mount + " " + std::to_string( book.page ) + " " + std::to_string( book.bookmark );
			oapiWriteScenario_string( scn, "FDF_BOOK", const_cast<char*>(data.c_str()) );
		}
	}
	void FdfBookRack::Parse( const char* line )
	{
		std::istringstream input( line );
		Saved item;
		if ((input >> item.id >> item.mount >> item.page >> item.bookmark) && SafeId( item.id )) impl->saved.push_back( std::move( item ) );
	}
}
