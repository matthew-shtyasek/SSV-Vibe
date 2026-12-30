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
#include "../SSVOptions.h"
#include "../SettingsModel.h"
#include "../checklist/ChecklistController.h"
#include "../../SSVSound.h"
#include <cJSON.h>
#include <array>
#include <fstream>
#include <sstream>
#include <filesystem>
#include <stdexcept>
#include <iomanip>
#include <gcCoreAPI.h>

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
	struct Edition { std::string labels; std::vector<Page> pages; std::vector<int> legacy; std::array<int,4> tabs = {0,0,0,0}; };
	struct Saved { std::string id, surface, reader; int page = 1, bookmark = -1, clip = -1; double x = 0, y = 0, angle = 0, clipDepth = 0; bool open = true, legacy = false, tether = false; };
	struct SavedClip { int clip; std::string surface; double x,y,angle,depth=1; Format format; };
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
		double scaleX = 1, scaleY = 1;
		int tint = -1, tabs = -1;
	};
	struct WorkSurface { std::string id; Frame frame; double pickWidth, pickHeight; };
	struct Reader
	{
		std::string id; Frame frame; std::vector<int> modes; std::vector<VECTOR3> blocked;
		fdfbook::ReaderAdjustment adjustment;
		double largeOffset = 0;
	};
	struct SavedReader { std::string id; fdfbook::ReaderAdjustment adjustment; };
	struct Locker { std::string id; Frame frame; Format format; int count; };
	struct Cell { Frame frame; int locker; };
	struct View
	{
		Mesh closed, open, leaf, bookmark, tether;
		Frame displayed, start;
		bool positioned = false, ready = false, closing = false, turningBack = false;
		double motion = 0, turn = 0, depth = 1, lift = 0;
		std::string turningPage, underlyingPage;
	};
}

namespace vc
{
	struct FdfBookRack::Impl : private fdfbook::Transfer
	{
		Atlantis* sts;
		fdfbook::State state;
		std::vector<Edition> editions;
		std::vector<WorkSurface> surfaces;
		std::vector<Reader> readers;
		std::vector<SavedReader> savedReaders;
		std::vector<Locker> lockers;
		std::vector<Cell> cells;
		std::vector<View> views;
		std::vector<Mesh> clipMeshes, lockerMeshes, surfaceOutlines, bookOutlines, detailOutlines;
		struct ClipMotion { Frame start, target; double time = 0; };
		std::vector<ClipMotion> clipMotions;
		std::vector<Saved> saved;
		std::vector<SavedClip> savedClips;
		std::vector<NTVERTEX> scratch;
		std::string assetRoot;
		VISHANDLE visual = nullptr;
		bool initialized = false, inCabin = false, pendingVisual = false;
		int hovered = -1;
		bool debugAreas = false;
		double retry = 0;
		std::array<bool,256> readingKeys{};
		explicit Impl( Atlantis* sts_ ) : sts( sts_ ) {}
		~Impl() { ReleaseAll(); }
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
			for (auto& view : views) for (auto* mesh : {&view.closed,&view.open,&view.leaf,&view.bookmark,&view.tether}) { Release( *mesh ); mesh->device = nullptr; mesh->rotated = false; mesh->failed = false; mesh->tint = mesh->tabs = -1; }
			for (auto* meshes : {&clipMeshes,&surfaceOutlines,&bookOutlines,&detailOutlines}) for (auto& mesh : *meshes) { Release( mesh ); mesh.device = nullptr; mesh.rotated = false; mesh.failed = false; mesh.tint = -1; }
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
		bool Display( Mesh& mesh, const Frame& frame, double depth = 1, double turn = -1, Format format = Format::Small, double scaleX = 1, double scaleY = 1 )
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
			if (turn < 0 && mesh.rotated && length( frame.normal-mesh.frame.normal ) < 1e-8 && length( frame.up-mesh.frame.up ) < 1e-8 && depth == mesh.depth && scaleX == mesh.scaleX && scaleY == mesh.scaleY) return true;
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
					const VECTOR3 p = frame.right*(x*scaleX)+frame.normal*y+frame.up*(v.z*scaleY);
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
			mesh.frame = frame; mesh.depth = depth; mesh.scaleX = scaleX; mesh.scaleY = scaleY; mesh.rotated = turn < 0;
			return true;
		}
		void Tint( Mesh& mesh, int mode )
		{
			if (!Device( mesh ) || mesh.tint == mode) return;
			for (DWORD i = 0; i < oapiMeshMaterialCount( mesh.source ); i++)
			{
				const MATERIAL* source = oapiMeshMaterial( mesh.source,i );
				if (!source) continue;
				MATERIAL mat = *source;
				if (mode != 0)
				{
					const bool invalid = mode == 2;
					mat.diffuse.a = mode <= 2 ? .48f : .85f;
					mat.ambient.a = mat.diffuse.a;
					mat.emissive.r = invalid ? .55f : .035f;
					mat.emissive.g = invalid ? .03f : .40f;
					mat.emissive.b = invalid ? .025f : .20f;
				}
				oapiSetMaterial( mesh.device,i,&mat );
			}
			mesh.tint = mode;
		}
		void ShowTabs( Mesh& mesh, const Edition& edition )
		{
			if (!Device( mesh )) return;
			const int count = static_cast<int>(std::count_if( edition.tabs.begin(),edition.tabs.end(),[](int p){return p > 0;} ));
			if (mesh.tabs == count) return;
			for (int tab = 0; tab < 4; tab++)
			{
				GROUPEDITSPEC spec = {};
				spec.flags = tab < count ? GRPEDIT_DELUSERFLAG : GRPEDIT_ADDUSERFLAG;
				spec.UsrFlag = 2;
				oapiEditMeshGroup( mesh.device,14+tab,&spec );
			}
			mesh.tabs = count;
		}
		void LoadLayout()
		{
			const Json layout = ReadJson( "Config\\SSV\\FDF\\layout.json" );
			if (!layout || Integer( layout.get(), "schema" ) != 2) throw std::runtime_error( "FDF layout version" );
			debugAreas = cJSON_IsTrue( Field( layout.get(),"debugAreas" ) );
			const cJSON* array = Field( layout.get(), "mounts" );
			for (int i = 0; i < cJSON_GetArraySize( array ); i++)
			{
				const auto* item = cJSON_GetArrayItem( array, i );
				const auto id = String( item, "id" );
				if (!SafeId( id ) || i >= 100) throw std::runtime_error( "FDF surface ID" );
				const double width = Dimension( item,"width" ), height = Dimension( item,"height" );
				const bool window = cJSON_IsTrue( Field( item,"window" ) );
				surfaces.push_back( {id,Frame( Vector( item,"center" ),Vector( item,"normal" ) ),width+(window ? .20 : .16),height+(window ? .18 : .16)} );
				state.surfaces.push_back( {ParseFormat( String( item,"format" ) ),width,height,{},Dimension(item,"bodyWidth"),Dimension(item,"bodyHeight")} );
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
			array = Field(layout.get(),"readers");
			for (int i=0;i<cJSON_GetArraySize(array);i++)
			{
				const auto* item=cJSON_GetArrayItem(array,i); Reader reader;
				reader.id=String(item,"id"); reader.frame=Frame(Vector(item,"center"),Vector(item,"normal"));
				const auto* offset=Field(item,"largeNormalOffset");if(cJSON_IsNumber(offset))reader.largeOffset=offset->valuedouble;
				if (!SafeId(reader.id)) throw std::runtime_error("FDF reader id");
				const auto* modes=Field(item,"modes");
				for(int m=0;m<cJSON_GetArraySize(modes);m++) reader.modes.push_back(static_cast<int>(Number(modes,m)));
				const auto* blocks=Field(Field(clearance.get(),"readers"),reader.id.c_str());
				if (!cJSON_IsArray(blocks)) throw std::runtime_error("FDF reader clearance missing");
				for(int j=0;j<cJSON_GetArraySize(blocks);j++) { const auto* v=cJSON_GetArrayItem(blocks,j); reader.blocked.push_back(_V(Number(v,0),Number(v,1),Number(v,2))); }
				readers.push_back(std::move(reader));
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
		int ReaderIndex(const std::string& id) const { for(size_t i=0;i<readers.size();i++) if(readers[i].id==id) return static_cast<int>(i); return -1; }
		int CurrentReader() const
		{
			const int mode=sts->GetVCMode();
			for(size_t i=0;i<readers.size();i++) if(std::find(readers[i].modes.begin(),readers[i].modes.end(),mode)!=readers[i].modes.end()) return static_cast<int>(i);
			return -1;
		}
		Frame ReadingFrame(int station, Format format) const
		{
			const auto& r=readers[station]; const auto& f=r.frame;
			const auto& a=(adjust.active && adjust.station==station) ? adjust.draft : r.adjustment;
			return Frame(f.center+f.right*a.x+f.up*a.y+f.normal*(a.z+(format==Format::Small?.045:r.largeOffset)), f.normal*std::cos(a.tilt)+f.up*std::sin(a.tilt), f.up*std::cos(a.tilt)-f.normal*std::sin(a.tilt));
		}
		bool ReaderClear(int station, Format format) const
		{
			const auto& r=readers[station]; const auto a=r.adjustment;
			const double z=a.z+(format==Format::Small?.045:r.largeOffset);
			const fdfbook::Footprint book={a.y,z,-a.tilt,fdfbook::Height(format)*.5+.018,.022};
			for(const auto& v:r.blocked) if(std::abs(v.x-a.x)<fdfbook::Width(format)*.5+.015+.0125 && fdfbook::Intersects(book,{v.y,v.z,0,.0125,.0125})) return false;
			return true;
		}
		VECTOR3 BookExtent(const Frame& f,Format format) const
		{
			const double w=fdfbook::Width(format)*.5+.015,h=fdfbook::Height(format)*.5+.017,d=.023;
			return _V(std::abs(f.right.x)*w+std::abs(f.up.x)*h+std::abs(f.normal.x)*d,std::abs(f.right.y)*w+std::abs(f.up.y)*h+std::abs(f.normal.y)*d,std::abs(f.right.z)*w+std::abs(f.up.z)*h+std::abs(f.normal.z)*d);
		}
		bool ReaderAvailable(int book,int station) const
		{
			const Format format=state.books[book].format;
			if(!ReaderClear(station,format)) return false;
			const Frame f=ReadingFrame(station,format); const VECTOR3 extent=BookExtent(f,format);
			const auto overlaps=[&](const Frame& g,const VECTOR3& otherExtent)
			{
				const VECTOR3 size=extent+otherExtent,d=f.center-g.center;
				return std::abs(d.x)<size.x && std::abs(d.y)<size.y && std::abs(d.z)<size.z;
			};
			for(size_t i=0;i<state.books.size();i++)
			{
				const auto& other=state.books[i]; if(static_cast<int>(i)==book || other.pose.surface<0) continue;
				const Frame mount=SurfaceFrame(other.pose);
				if(overlaps(mount,BookExtent(mount,other.format))) return false;
				if(other.reading>=0) { const Frame g=ReadingFrame(other.reading,other.format);if(overlaps(g,BookExtent(g,other.format))) return false; }
			}
			for(const auto& clip:state.clips) if(clip.pose.surface>=0 && clip.book!=book)
			{
				Frame g=ClipFrame(clip.pose,clip.format,clip.depth);g.center+=g.up*.015;
				if(overlaps(g,_V(.043,.043,.043))) return false;
			}
			return true;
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
				surfaceOutlines.resize( surfaces.size() ); bookOutlines.resize( views.size() );
				for (auto& outline : surfaceOutlines) Add( outline,"area_outline" );
				for (auto& outline : bookOutlines) Add( outline,"area_outline" );
				if (debugAreas)
				{
					detailOutlines.resize(6*views.size());
					for (auto& outline : detailOutlines) Add( outline,"area_outline" );
				}
				for (size_t i = 0; i < lockers.size(); i++) Add( lockerMeshes[i],lockers[i].id );
				for (size_t i = 0; i < views.size(); i++)
				{
					View& view = views[i]; const std::string suffix = state.books[i].format == Format::Small ? "_small" : "_large";
					Add( view.closed,"closed"+suffix ); Add( view.open,"open"+suffix ); Add( view.leaf,"leaf"+suffix ); Add( view.bookmark,"bookmark"+suffix );
					Add( view.tether,"tether"+suffix );
					view.depth = fdfbook::BookDepth(state.books[i].pageCount);
					Add( clipMeshes[i],"clamp" );
				}
				for (const auto& entry : saved)
				{
					const int book = state.Find( entry.id );
					if (book < 0) continue;
					const auto& legacy = editions[book].legacy;
					const auto map = [&](int page) { return entry.legacy && page > 0 && page < static_cast<int>(legacy.size()) ? legacy[page] : page; };
					if (state.Restore( book,{SurfaceIndex( entry.surface ),entry.x,entry.y,entry.angle},map( entry.page ),map( entry.bookmark ),entry.open,entry.clip ))
					{
						if(entry.tether) state.ToggleTether(book);
						if(state.books[book].clip>=0 && entry.clipDepth>=.85 && entry.clipDepth<=2.4) state.clips[state.books[book].clip].depth=entry.clipDepth;
					}
				}
				for (const auto& entry : savedClips) if(state.PlaceClip( entry.clip,{SurfaceIndex( entry.surface ),entry.x,entry.y,entry.angle},entry.format ) && entry.depth>=.85 && entry.depth<=2.4) state.clips[entry.clip].depth=entry.depth;
				for(const auto& s:savedReaders)
				{
					const int index=ReaderIndex(s.id); if(index<0) continue;
					auto& r=readers[index]; r.adjustment=s.adjustment;
					if(!r.adjustment.Limit(20*RAD) || !ReaderClear(index,Format::Small) || !ReaderClear(index,Format::Large)) r.adjustment={};
				}
				for(const auto& s:saved)
				{
					const int book=state.Find(s.id), reader=ReaderIndex(s.reader);
					if(book>=0 && reader>=0 && ReaderAvailable(book,reader)) state.Read(book,reader);
				}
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
			if (state.books[book].reading >= 0) return ReadingFrame(state.books[book].reading,state.books[book].format);
			if (state.books[book].pose.surface >= 0) return SurfaceFrame( state.books[book].pose );
			Frame frame = cells[book].frame;
			frame.center += lockers[cells[book].locker].frame.up*views[book].lift;
			return frame;
		}
		void RefreshBook( int book, double dt = 0 )
		{
			View& view = views[book]; const auto& instance = state.books[book];
			if (!inCabin) { view.ready = false; Hide( view.closed ); Hide( view.open ); Hide( view.leaf ); Hide( view.bookmark ); Hide( view.tether ); return; }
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
			if (!mounted) { view.turn = 0; view.closing = view.turningBack = false; }
			else if (view.turn > 0) view.turn = (std::max)( 0.0,view.turn-dt );
			const bool open = mounted && (instance.open || (view.closing && view.turn > 0) || (selected == book && preview && instance.pose.surface < 0));
			Mesh& visible = open ? view.open : view.closed; Mesh& hidden = open ? view.closed : view.open;
			Hide( hidden );
			const bool displayed = Display( visible,frame,view.depth );
			const std::string& basePage = open && view.turningBack && view.turn > 0 ? view.underlyingPage : editions[book].pages[open ? instance.page : 0].asset;
			view.ready = displayed && Texture( visible,1,basePage ) && Texture( visible,2,editions[book].labels );
			if (displayed)
			{
				Tint( visible,selected == book && preview ? (allowed ? 1 : 2) : selected == book ? 3 : 0 );
				ShowTabs( visible,editions[book] );
			}
			if (!view.ready)
			{
				// A new D3D9 device mesh can be created on the next visual frame.
				// Retain visibility for that retry, but disable its click areas.
				if (displayed || visible.failed) Hide( visible );
				Hide( view.leaf ); Hide( view.bookmark ); Hide( view.tether ); view.turn = 0;
				return;
			}
			if (view.turn > 0 && mounted)
			{
				const double progress = fdfbook::TurningLeafProgress(view.turn/TurnDuration,view.closing || view.turningBack);
				if (fdfbook::TurningLeafVisible( progress ) && Display( view.leaf,frame,view.depth,progress,instance.format )) Texture( view.leaf,1,view.turningPage );
				else Hide( view.leaf );
			}
			else Hide( view.leaf );
			if (mounted && instance.bookmark >= 1)
			{
				Frame marker=frame; marker.center+=marker.normal*((fdfbook::BookmarkDepth(instance.page,instance.bookmark,instance.pageCount,open)-.004)*view.depth);
				Display(view.bookmark,marker,view.depth);
			}
			else Hide(view.bookmark);
			if (mounted && instance.tether && instance.reading < 0) { if(Display(view.tether,frame)) Tint(view.tether,selected==book && preview?(allowed?1:2):0); } else Hide( view.tether );
		}
		int DraftClip() const { return attachment>=0 ? attachment : selectedClip >= 0 ? selectedClip : selected >= 0 ? (state.books[selected].clip >= 0 ? state.books[selected].clip : state.FreeClip()) : -1; }
		void RefreshClips( double dt = 0 )
		{
			const int moving = preview ? DraftClip() : -1;
			for (size_t i = 0; i < state.clips.size(); i++)
			{
				const auto& clip = state.clips[i]; auto& mesh = clipMeshes[i]; auto& motion = clipMotions[i];
				if (!inCabin) { Hide( mesh ); continue; }
				if(preview && selected>=0 && attachment>=0 && static_cast<int>(i)==state.books[selected].clip && attachment!=static_cast<int>(i)) { Hide(mesh); continue; }
				if (static_cast<int>(i) == moving) { motion.time = 0; if (Display( mesh,ClipFrame( draft,selected >= 0 ? state.books[selected].format : clip.format,clip.pose.surface>=0?clip.depth:selected>=0?views[selected].depth:clip.depth ) )) Tint( mesh,allowed ? (attachment>=0 ? 3 : 1) : 2 ); }
				else if (clip.pose.surface >= 0) { motion.time = 0; if (Display( mesh,ClipFrame( clip.pose,clip.format,clip.depth ) )) Tint( mesh,0 ); }
				else if (motion.time > 0)
				{
					motion.time = (std::max)( 0.0,motion.time-dt );
					Frame f = motion.start; f.center = motion.start.center*(motion.time/MoveDuration)+motion.target.center*(1-motion.time/MoveDuration);
					if (motion.time > 0) Display( mesh,f ); else Hide( mesh );
				}
				else Hide( mesh );
			}
		}
		void RefreshOutlines()
		{
			if (!inCabin) for (auto& outline : detailOutlines) Hide( outline );
			for (size_t i = 0; i < surfaces.size(); i++)
			{
				if (!inCabin || !(Active() || debugAreas)) { Hide( surfaceOutlines[i] ); continue; }
				const auto& s = surfaces[i];
				const bool pointed = preview && draft.surface == static_cast<int>(i);
				const double w = debugAreas ? s.pickWidth : state.surfaces[i].width, h = debugAreas ? s.pickHeight : state.surfaces[i].height;
				if (Display( surfaceOutlines[i],s.frame,1,-1,Format::Small,w,h )) Tint( surfaceOutlines[i],pointed && !allowed ? 2 : 3 );
			}
			for (size_t i = 0; i < views.size(); i++)
			{
				if (!inCabin || !(debugAreas || (selected == static_cast<int>(i) && !preview) || hovered == static_cast<int>(i))) { Hide( bookOutlines[i] ); continue; }
				const auto& b = state.books[i]; Frame f = Target( static_cast<int>(i) );
				double w = fdfbook::Width( b.format ), h = fdfbook::Height( b.format );
				if (b.pose.surface < 0 && !(selected == static_cast<int>(i) && preview))
				{
					f = lockers[cells[i].locker].frame;
					f.center = Target( static_cast<int>(i) ).center + f.up*(w*.5-.018-views[i].lift*.5)+f.normal*.009;
					w = h; h = .040+views[i].lift;
				}
				else f.center += f.normal*.010;
				if (Display( bookOutlines[i],f,1,-1,Format::Small,w,h )) Tint( bookOutlines[i],3 );
			}
		}
		void Refresh()
		{
			if (!initialized) return;
			pendingVisual = false;
			for (size_t i = 0; i < lockers.size(); i++) if (inCabin) Display( lockerMeshes[i],lockers[i].frame ); else Hide( lockerMeshes[i] );
			for (size_t i = 0; i < views.size(); i++) RefreshBook( static_cast<int>(i) );
			RefreshClips();
			RefreshOutlines();
		}
		void Quad( int id, const Frame& frame, const VECTOR3& center, double width, double height )
		{
			const VECTOR3 c = center + Offset(); const VECTOR3 r = frame.right*(width*.5), u = frame.up*(height*.5);
			oapiVCSetAreaClickmode_Quadrilateral( id,c-r+u,c+r+u,c-r-u,c+r-u );
			if (debugAreas)
			{
				const int n = static_cast<int>(views.size());
				int index = -1;
				if (id >= ClipArea && id < ClipArea+n) index = id-ClipArea;
				else if (id >= TabArea && id < TabArea+4*n) index = n+id-TabArea;
				else if (id >= MarkArea && id < MarkArea+n) index = 5*n+id-MarkArea;
				if (index >= 0)
				{
					auto& outline = detailOutlines[index];
					if (center.y < -50) Hide( outline );
					else { Frame f = frame; f.center = center; if (Display( outline,f,1,-1,Format::Small,width,height )) Tint( outline,3 ); }
				}
			}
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
				const bool failed = !views[i].ready || views[i].motion > 0 || (placed && book.open ? views[i].open.failed : views[i].closed.failed);
				if (failed) Quad( BookArea+static_cast<int>(i),f,inactive,w,h );
				else if (placed && !moving) Quad( BookArea+static_cast<int>(i),f,f.center+f.normal*.009,w,h );
				else if (!moving)
				{
					const Frame& locker = lockers[cells[i].locker].frame;
					Quad( BookArea+static_cast<int>(i),locker,f.center+locker.up*(w*.5-.018-views[i].lift*.5)+locker.normal*.009,h,.040+views[i].lift );
				}
				else Quad( BookArea+static_cast<int>(i),f,inactive,w,h );
				for (int tab = 0; tab < 4; tab++)
				{
					const VECTOR3 center = f.center+f.right*(w*.5+.006)+f.up*(h*.5-.022-tab*.038)+f.normal*.004;
					Quad( TabArea+4*static_cast<int>(i)+tab,f,placed && book.open && !moving && !failed && editions[i].tabs[tab] > 0 ? center : inactive,.013,.0254 );
				}
				const double markerDepth=fdfbook::BookmarkDepth(book.page,book.bookmark,book.pageCount,book.open)*views[i].depth;
				Quad( MarkArea+static_cast<int>(i),f,placed && book.bookmark >= 1 && !moving && !failed && !views[i].bookmark.failed ? f.center+f.right*(w*.5-.022)+f.up*(h*.5+.007)+f.normal*(markerDepth+.002) : inactive,.012,.014 );
			}
			for (size_t i = 0; i < state.clips.size(); i++)
			{
				const auto& clip = state.clips[i];
				const Frame frame = clip.pose.surface >= 0 ? ClipFrame( clip.pose,clip.format,clip.depth ) : Frame();
				Quad( ClipArea+static_cast<int>(i),frame,clip.pose.surface >= 0 && !clipMeshes[i].failed && !(preview && DraftClip() == static_cast<int>(i)) ? frame.center+frame.up*.020+frame.normal*.020 : inactive,.054,.038 );
			}
			for (size_t i = 0; i < surfaces.size(); i++)
			{
				const Frame& frame = surfaces[i].frame;
				Quad( SurfaceArea+static_cast<int>(i),frame,Active() ? frame.center : inactive,surfaces[i].pickWidth,surfaces[i].pickHeight );
			}
		}
		void RegisterVC()
		{
			if (!initialized) return;
			const int mode = sts->GetVCMode();
			inCabin = (mode >= VC_CDR && mode <= VC_AFTWORKSTATION) || mode == VC_PANELR4 || mode == VC_PANELL4;
			if (inCabin)
			{
				const int click = PANEL_MOUSE_LBDOWN;
				for (size_t i = 0; i < state.books.size(); i++)
				{
					oapiVCRegisterArea( BookArea+static_cast<int>(i),PANEL_REDRAW_NEVER,click );
					oapiVCRegisterArea( MarkArea+static_cast<int>(i),PANEL_REDRAW_NEVER,click );
					for (int t = 0; t < 4; t++) oapiVCRegisterArea( TabArea+4*static_cast<int>(i)+t,PANEL_REDRAW_NEVER,click );
				}
				for (size_t i = 0; i < state.clips.size(); i++) oapiVCRegisterArea( ClipArea+static_cast<int>(i),PANEL_REDRAW_NEVER,click );
				for (size_t i = 0; i < surfaces.size(); i++) oapiVCRegisterArea( SurfaceArea+static_cast<int>(i),PANEL_REDRAW_NEVER,click );
			}
			Refresh();
			SyncAreas();
		}
		void Cancel()
		{
			fdfbook::Transfer::Cancel(); Refresh(); SyncAreas();
		}
		void BeginBook( int book )
		{
			if(state.books[book].reading>=0) { ToggleReading(book); return; }
			Cancel(); fdfbook::Transfer::BeginBook( book,state.books[book].pose ); Sound( ClipSound ); Refresh(); SyncAreas();
		}
		void BeginClip( int clip )
		{
			Cancel(); fdfbook::Transfer::BeginClip( clip,state.clips[clip].pose ); Sound( ClipSound ); Refresh(); SyncAreas();
		}
		void StartMotion( int book )
		{
			View& view = views[book]; if (view.positioned) { view.start = view.displayed; view.motion = MoveDuration; }
		}
		void ToggleReading(int book)
		{
			if(!state.ValidBook(book)) return;
			if(state.books[book].reading>=0)
			{
				StartMotion(book); state.EndRead(book); Sound(ClipSound); Refresh(); SyncAreas(); return;
			}
			const int station=CurrentReader();
			if(station<0 || state.ReadingBook(station)>=0 || !ReaderAvailable(book,station)) return;
			if(state.Read(book,station)) { StartMotion(book); Sound(ClipSound); Refresh(); SyncAreas(); }
		}
		void Return( int book, bool leaveClip )
		{
			const int clip = state.books[book].clip;
			if (clip >= 0 && !leaveClip) clipMotions[clip] = {ClipFrame( state.clips[clip].pose,state.clips[clip].format,state.clips[clip].depth ),cells[book].frame,MoveDuration};
			if (!state.Return( book,leaveClip )) return;
			StartMotion( book ); Sound( ClipSound ); Cancel();
		}
		void Turn( int book, int page )
		{
			const int previous = state.books[book].page;
			if (previous == page || !state.Page( book,page )) return;
			View& view = views[book];
			if (state.books[book].open && visual && inCabin && !Texture( view.open,1,editions[book].pages[page].asset )) { state.Page( book,previous ); return; }
			view.turningBack = page < previous;
			view.turningPage = editions[book].pages[view.turningBack ? page : previous].asset;
			view.underlyingPage = editions[book].pages[previous].asset;
			view.turn = state.books[book].open ? TurnDuration : 0; view.closing = false; Sound( PageSound ); RefreshBook( book );
		}
		void ToggleOpen( int book )
		{
			auto& instance = state.books[book]; instance.open = !instance.open;
			View& view = views[book]; view.turningPage = editions[book].pages[0].asset; view.turn = TurnDuration; view.closing = !instance.open; view.turningBack = false;
			Sound( PageSound ); RefreshBook( book ); SyncAreas();
		}
		bool DraftValid( const Pose& pose, int attach = -1 ) const
		{
			if (!(selected >= 0 ? state.CanPlace( selected,pose,attach ) : selectedClip >= 0 && state.Fits( pose,state.clips[selectedClip].format,false,selectedClip ))) return false;
			const int own = selected>=0?state.books[selected].clip:selectedClip;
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
			for(const auto& book:state.books) if(book.reading>=0)
			{
				const Frame g=ReadingFrame(book.reading,book.format); const VECTOR3 size=e+BookExtent(g,book.format),d=f.center-g.center;
				if(std::abs(d.x)<size.x && std::abs(d.y)<size.y && std::abs(d.z)<size.z) return false;
			}
			for (size_t i = 0; i < state.clips.size(); i++)
			{
				const auto& clip = state.clips[i];
				if (static_cast<int>(i) == own || static_cast<int>(i) == attach || clip.pose.surface < 0 || clip.pose.surface == pose.surface) continue;
				const auto other = fdfbook::Bounds( clip.pose,clip.format,clip.book >= 0 );
				const Frame g = surfaces[clip.pose.surface].frame.At( other.x,other.y,other.angle );
				const VECTOR3 size = e+extent( g,other ), d = f.center-g.center;
				if (std::abs(d.x)<size.x && std::abs(d.y)<size.y && std::abs(d.z)<size.z) return false;
			}
			return true;
		}
		bool CursorRay( VECTOR3& origin, VECTOR3& direction ) const
		{
			if (sts->Playback() || !oapiCameraInternal() || oapiCockpitMode() != COCKPIT_VIRTUAL || oapiCameraTarget() != sts->GetHandle() || !sts->D3D9()) return false;
			const HWND window = sts->D3D9()->GetRenderWindow();
			if (!window || GetAncestor( window,GA_ROOT ) != GetForegroundWindow()) return false;
			POINT cursor; RECT client;
			if (!GetCursorPos( &cursor ) || !ScreenToClient( window,&cursor ) || !GetClientRect( window,&client )) return false;
			const double width = client.right-client.left, height = client.bottom-client.top;
			if (width <= 0 || height <= 0 || cursor.x < 0 || cursor.y < 0 || cursor.x >= width || cursor.y >= height) return false;
			const double aperture = std::tan( oapiCameraAperture() );
			MATRIX3 camera, vessel;
			oapiCameraRotationMatrix( &camera ); sts->GetRotationMatrix( vessel );
			VECTOR3 global;
			oapiCameraGlobalPos( &global ); sts->Global2Local( global,origin ); origin -= Offset();
			direction = unit( tmul( vessel,mul( camera,_V( (2*cursor.x-width)/height*aperture,(1-2*cursor.y/height)*aperture,1 ) ) ) );
			return true;
		}
		bool Hit( const Frame& frame, const VECTOR3& origin, const VECTOR3& direction, double& x, double& y, double& distance ) const
		{
			const double denominator = dotp( direction,frame.normal );
			if (denominator >= -1e-6) return false;
			distance = dotp( frame.center-origin,frame.normal )/denominator;
			if (distance <= 0) return false;
			const VECTOR3 delta = origin+direction*distance-frame.center;
			x = dotp( delta,frame.right ); y = dotp( delta,frame.up );
			return true;
		}
		int PickSurface( const VECTOR3& origin, const VECTOR3& direction, double& x, double& y ) const
		{
			int best = -1; double score = 1e9;
			for (size_t i = 0; i < surfaces.size(); i++)
			{
				const auto& s = surfaces[i]; double sx,sy,d;
				if (!Hit( s.frame,origin,direction,sx,sy,d ) || std::abs( sx ) > s.pickWidth*.5 || std::abs( sy ) > s.pickHeight*.5) continue;
				const double outside = (std::max)(0.0,std::abs( sx )-state.surfaces[i].width*.5)+(std::max)(0.0,std::abs( sy )-state.surfaces[i].height*.5);
				const double candidate = d+20*outside;
				if (candidate < score) { best = static_cast<int>(i); score = candidate; x = sx; y = sy; }
			}
			return best;
		}
		int PickAttachment(const VECTOR3& origin,const VECTOR3& direction) const
		{
			if(selected<0) return -1;
			int best=-1; double score=std::numeric_limits<double>::infinity();
			for(size_t i=0;i<state.clips.size();i++)
			{
				const auto& clip=state.clips[i]; if(clip.pose.surface<0 || clip.book>=0) continue;
				const Frame f=ClipFrame(clip.pose,clip.format,clip.depth);
				if(dotp(direction,f.normal)>=-1e-6) continue;
				const VECTOR3 delta=f.center+f.up*.020+f.normal*.020-origin;
				const double candidate=fdfbook::AttachmentScore(dotp(direction,delta),dotp(delta,delta));
				if(candidate>=score) continue;
				best=static_cast<int>(i); score=candidate;
			}
			return best;
		}
		int PickBook(const VECTOR3& origin,const VECTOR3& direction,VECTOR3& point,bool fromPanel) const
		{
			int best=-1; double distance=1e9;
			for(size_t i=0;i<state.books.size();i++)
			{
				const auto& book=state.books[i]; if(book.pose.surface<0 || !views[i].ready || (fromPanel && (book.reading<0 || book.reading!=CurrentReader()))) continue;
				Frame f=views[i].displayed; f.center+=f.normal*.009;
				double x,y,d; const double w=fdfbook::Width(book.format),h=fdfbook::Height(book.format);
				if(Hit(f,origin,direction,x,y,d) && std::abs(x)<=w*.5 && std::abs(y)<=h*.5 && d<distance && (!fromPanel || d<.55))
				{best=static_cast<int>(i);distance=d;point=_V(x/w+.5,.5-y/h,0);}
			}
			return best;
		}
		int PickStorage( const VECTOR3& origin, const VECTOR3& direction ) const
		{
			int best = -1; double nearest = 1e9;
			for (size_t i = 0; i < views.size(); i++)
			{
				const auto& b = state.books[i]; if (b.pose.surface >= 0 || !views[i].ready || views[i].motion > 0) continue;
				Frame f = lockers[cells[i].locker].frame;
				f.center = Target( static_cast<int>(i) ).center + f.up*(fdfbook::Width( b.format )*.5-.018)+f.normal*.009;
				double x,y,d;
				if (Hit( f,origin,direction,x,y,d ) && std::abs( x ) <= fdfbook::Height( b.format )*.5 && std::abs( y ) <= .020 && d < nearest) { best = static_cast<int>(i); nearest = d; }
				if (hovered == static_cast<int>(i) && views[i].lift > 0)
				{
					f.center -= f.up*(views[i].lift*.5);
					if (Hit( f,origin,direction,x,y,d ) && std::abs( x ) <= fdfbook::Height( b.format )*.5 && std::abs( y ) <= .020+views[i].lift*.5) return static_cast<int>(i);
				}
			}
			return best;
		}
		void UpdateDraft( int surface, double x, double y, int snapped = -1 )
		{
			const Format format = selected >= 0 ? state.books[selected].format : state.clips[selectedClip].format;
			Pose candidate = {surface,x,y,draft.angle};
			if (selectedClip >= 0)
			{
				const double shift = fdfbook::Height( format )*.5+.012;
				candidate.x += shift*std::sin( candidate.angle ); candidate.y -= shift*std::cos( candidate.angle );
			}
			if(snapped>=0) candidate=fdfbook::SnapBook(state.clips[snapped],format);
			else candidate = fdfbook::ClampToSurface( candidate,state.surfaces[surface],format,selected >= 0 );
			const bool ok = DraftValid( candidate,snapped );
			if (preview && allowed == ok && attachment==snapped && draft.surface == candidate.surface && std::abs( draft.x-candidate.x ) < .0005 && std::abs( draft.y-candidate.y ) < .0005 && draft.angle == candidate.angle) return;
			Hover( candidate,ok,snapped );
			if (selected >= 0) RefreshBook( selected );
			RefreshClips(); RefreshOutlines();
		}
		void LeavePreview()
		{
			if (!preview) return;
			Leave(); Refresh();
		}
		unsigned MouseModifiers() const { return fdfbook::Modifiers((GetAsyncKeyState(VK_CONTROL)&0x8000)!=0,(GetAsyncKeyState(VK_SHIFT)&0x8000)!=0,(GetAsyncKeyState(VK_MENU)&0x8000)!=0); }
		bool SurfaceMouse( int surface, int event, const VECTOR3& point )
		{
			if (!Active() || !(event & PANEL_MOUSE_LBDOWN)) return false;
			const auto& s = surfaces[surface];
			double x = (point.x-.5)*s.pickWidth, y = (.5-point.y)*s.pickHeight;
			VECTOR3 origin,direction;
			int snapped=preview && attachment>=0 && state.clips[attachment].pose.surface==surface ? attachment : -1;
			if (CursorRay( origin,direction )) { double px,py; const int picked = PickSurface( origin,direction,px,py ); if (picked >= 0) { surface = picked; x = px; y = py; } snapped=PickAttachment(origin,direction); if(snapped>=0) surface=state.clips[snapped].pose.surface; }
			const unsigned mods=MouseModifiers(); const int rotate=fdfbook::PlacementRotation(mods);
			if(mods!=0 && rotate==0) return true;
			if (rotate) { draft.angle += rotate*PI/12; preview = false; snapped=-1; }
			UpdateDraft( surface,x,y,snapped );
			if (rotate || !allowed) return true;
			const bool result = selected >= 0 ? state.Place( selected,draft,attachment ) : state.PlaceClip( selectedClip,draft,state.clips[selectedClip].format );
			if (result) { Sound( ClipSound ); Cancel(); }
			return true;
		}
		bool Mouse( int id, int event, const VECTOR3& inputPoint )
		{
			if (!initialized || !inCabin || sts->Playback() || !(event & PANEL_MOUSE_LBDOWN)) return false;
			const unsigned mods=MouseModifiers(); VECTOR3 point=inputPoint;
			if(!Active() && !(id>=TabArea && id<MarkArea+static_cast<int>(state.books.size())))
			{
				VECTOR3 origin,direction,hit;
				const bool fromPanel=id<BookArea || id>=MarkArea+static_cast<int>(state.books.size());
				if((!fromPanel || state.ReadingBook(CurrentReader())>=0) && CursorRay(origin,direction)) { const int book=PickBook(origin,direction,hit,fromPanel); if(book>=0 && (mods!=0 || state.books[book].reading>=0 || fromPanel)) { id=BookArea+book; point=hit; } }
			}
			if (id >= SurfaceArea && id < SurfaceArea+static_cast<int>(surfaces.size())) return SurfaceMouse( id-SurfaceArea,event,point );
			const bool bookArea = id >= BookArea && id < BookArea+static_cast<int>(state.books.size());
			const bool clipArea = id >= ClipArea && id < ClipArea+static_cast<int>(state.clips.size());
			const bool tabArea = id >= TabArea && id < TabArea+4*static_cast<int>(state.books.size());
			const bool markArea = id >= MarkArea && id < MarkArea+static_cast<int>(state.books.size());
			if (Active())
			{
				if (selected >= 0 && clipArea)
				{
					const int clip = id-ClipArea; const auto& c = state.clips[clip];
					if (mods==0 && c.book < 0 && c.pose.surface >= 0)
					{
						const Pose target=fdfbook::SnapBook(c,state.books[selected].format);
					if (DraftValid( target,clip ) && state.Place( selected,target,clip )) { StartMotion( selected ); Sound( ClipSound ); Cancel(); }
					}
					return true;
				}
				// A registered panel behind the preview may win the SDK area test.
				// Resolve the ray again so the placement click never reaches it.
				VECTOR3 origin,direction;
				if (CursorRay( origin,direction ))
				{
					double x,y; const int surface = PickSurface( origin,direction,x,y );
					if (surface >= 0) return SurfaceMouse( surface,event,_V( x/surfaces[surface].pickWidth+.5,.5-y/surfaces[surface].pickHeight,0 ) );
					const int snap=PickAttachment(origin,direction); if(snap>=0) return SurfaceMouse(state.clips[snap].pose.surface,event,_V(.5,.5,0));
				}
				if (bookArea && mods==0) { BeginBook( id-BookArea ); return true; }
				return bookArea || clipArea || tabArea || markArea;
			}
			if (clipArea)
			{
				const int clip = id-ClipArea; const int book = state.clips[clip].book;
				if (mods==5 && book>=0) { if(state.ToggleTether(book)) {Sound(ClipSound);RefreshBook(book);} }
				else if (mods==4 && book >= 0) Return( book,true );
				else if (mods==4 && state.clips[clip].pose.surface >= 0)
				{
					clipMotions[clip] = {ClipFrame( state.clips[clip].pose,state.clips[clip].format,state.clips[clip].depth ),lockers.front().frame,MoveDuration};
					if (state.ReturnClip( clip )) { Sound( ClipSound ); Refresh(); SyncAreas(); }
				}
				else if (mods==1 && book>=0) ToggleReading(book);
				else if (mods==0 && book >= 0) BeginBook( book );
				else if (mods==0 && state.clips[clip].pose.surface >= 0) BeginClip( clip );
				return true;
			}
			if (tabArea) { if(mods==0) Turn( (id-TabArea)/4,editions[(id-TabArea)/4].tabs[(id-TabArea)%4] ); return true; }
			if (markArea)
			{
				const int book = id-MarkArea;
				if (mods==4) { state.books[book].bookmark = -1; RefreshBook( book ); SyncAreas(); }
				else if(mods==0) Turn( book,state.books[book].bookmark );
				return true;
			}
			if (!bookArea) return false;
			int book = id-BookArea;
			if (state.books[book].pose.surface < 0)
			{
				if(mods!=0) return true;
				VECTOR3 origin,direction;
				if (CursorRay( origin,direction )) { const int picked = PickStorage( origin,direction ); if (picked >= 0) book = picked; }
				BeginBook( book ); return true;
			}
			const auto& instance = state.books[book];
			if (mods==4 || mods==6) { Return( book,mods==6 ); return true; }
			if (mods==5) { if (state.ToggleTether( book )) { Sound( ClipSound ); RefreshBook( book ); } return true; }
			if (mods==2) { state.Mark( book ); Sound( ClipSound ); RefreshBook( book ); SyncAreas(); return true; }
			if (mods==1) { ToggleReading( book ); return true; }
			if(mods!=0) return true;
			if (point.x < .10 && instance.reading < 0) { BeginBook( book ); return true; }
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
			if (!initialized || !inCabin) { if (adjust.active) FinishAdjust( false ); return; }
			if (adjust.active && (oapiCockpitMode() != COCKPIT_VIRTUAL || oapiCameraTarget() != sts->GetHandle() || CurrentReader() != adjust.station || state.ReadingBook( adjust.station ) != adjust.book))
			{
				FinishAdjust( false );
				return;
			}
			if (pendingVisual && visual) { retry += dt; if (retry >= .25) { retry = 0; Refresh(); SyncAreas(); } }
			VECTOR3 origin,direction;
			if (CursorRay( origin,direction ) && !(GetAsyncKeyState( VK_RBUTTON ) & 0x8000))
			{
				if (Active())
				{
					double x=0,y=0; const int surface = PickSurface( origin,direction,x,y ); const int snap=PickAttachment(origin,direction);
					if(snap>=0) UpdateDraft(state.clips[snap].pose.surface,x,y,snap);
					else if (surface >= 0) UpdateDraft( surface,x,y ); else LeavePreview();
					hovered = -1;
				}
				else hovered = PickStorage( origin,direction );
			}
			else { hovered = -1; LeavePreview(); }
			bool lifted = false, movementFinished = false;
			for (size_t i = 0; i < views.size(); i++)
			{
				auto& view = views[i];
				const double target = state.books[i].pose.surface < 0 && (hovered == static_cast<int>(i) || selected == static_cast<int>(i)) ? .055 : 0;
				const double old = view.lift;
				view.lift = old+std::clamp( target-old,-.26*dt,.26*dt );
				if (view.lift != old) lifted = true;
				const bool moving = view.motion > 0;
				if (view.turn > 0 || moving || view.lift != old) RefreshBook( static_cast<int>(i),dt );
				if (moving && view.motion <= 0) movementFinished = true;
			}
			if (lifted || movementFinished) { SyncAreas(); RefreshOutlines(); }
			if (std::any_of( clipMotions.begin(),clipMotions.end(),[]( const ClipMotion& m ) { return m.time > 0; } )) RefreshClips( dt );
		}
		fdfbook::ReaderAdjustSession adjust;

		/** Checks draft validity against limits, clearance and neighbours while previewing draft in ReadingFrame. */
		bool DraftAllowed( const fdfbook::ReaderAdjustment& next )
		{
			const int st = adjust.station, bk = adjust.book;
			if (st < 0 || bk < 0) return false;
			const auto prevDraft = adjust.draft, prevSaved = readers[st].adjustment;
			adjust.draft = next; readers[st].adjustment = next;
			auto limCheck = next;
			const bool ok = limCheck.Limit( fdfbook::ADJUST_TILT_LIMIT_RAD ) && ReaderClear( st, Format::Small ) && ReaderClear( st, Format::Large ) && ReaderAvailable( bk, st );
			readers[st].adjustment = prevSaved; adjust.draft = prevDraft;
			return ok;
		}
		bool ApplyDraftMove( fdfbook::AdjustMove move )
		{
			if (!adjust.active || adjust.book < 0) return false;
			auto next = adjust.draft;
			if (!fdfbook::ApplyAdjustMove( next, move ) || !DraftAllowed( next )) return false;
			adjust.draft = next;
			StartMotion( adjust.book ); Refresh(); SyncAreas();
			return true;
		}
		void StartAdjust()
		{
			if (!initialized || !inCabin || Active() || oapiCockpitMode() != COCKPIT_VIRTUAL || oapiCameraTarget() != sts->GetHandle()) return;
			const int station = CurrentReader(), book = state.ReadingBook( station );
			if (station < 0 || book < 0 || !adjust.Begin( station, book, readers[station].adjustment )) return;
			Sound( ClipSound );
			char label[128];
			sprintf_s( label, sizeof( label ), "Book adjust: THC commands move/tilt (%s saves, Esc cancels)", settings::FDF_ADJUST_KEYS[sts->GetOptions()->FdfAdjustKey()] );
			oapiWriteLogV( "(SSV_OV) [INFO] %s", label );
			Refresh(); SyncAreas();
		}
		void FinishAdjust( bool save )
		{
			if (!adjust.active) return;
			const int st = adjust.station, bk = adjust.book;
			auto& r = readers[st];
			auto target = r.adjustment;
			adjust.Finish( target, save );
			if (save) { r.adjustment = target; StartMotion( bk ); }
			Sound( save ? ClipSound : PageSound );
			char label[64];
			sprintf_s( label, sizeof( label ), save ? "Book position saved (%s)" : "Book position unchanged", r.id.c_str() );
			oapiWriteLogV( "(SSV_OV) [INFO] %s", label );
			Refresh(); SyncAreas();
		}
		bool IsAdjusting() const { return adjust.active; }
		void ToggleAdjust() { if (adjust.active) FinishAdjust( true ); else StartAdjust(); }
		void ControllerAdjust( unsigned int heldMask, double dt )
		{
			if (!adjust.active) return;
			bool nowHeld[fdfbook::ADJUST_MOVE_COUNT] = {};
			for (int i = 0; i < fdfbook::ADJUST_MOVE_COUNT; i++) nowHeld[i] = (heldMask & (1u << i)) != 0;
			const unsigned int fire = adjust.PollHeld( nowHeld, (std::max)( 0.0, (std::min)( dt, 0.25 ) ) );
			for (int i = 0; i < fdfbook::ADJUST_MOVE_COUNT; i++)
				if (fire & (1u << i)) ApplyDraftMove( static_cast<fdfbook::AdjustMove>( i ) );
		}

		bool Key( DWORD key, bool down, char* stateKeys )
		{
			const bool latched=key<readingKeys.size() && readingKeys[key];
			// while the adjustment mode is active swallow every buffered key (down and up) so nothing reaches MFDs, RCS, brakes or panel shortcuts
			if (adjust.active)
			{
				if (latched && !down) { readingKeys[key]=false; return true; }
				// keep draft live when station/camera is still valid; otherwise cancel safely
				if (CurrentReader() != adjust.station || state.ReadingBook( adjust.station ) != adjust.book || oapiCockpitMode() != COCKPIT_VIRTUAL || oapiCameraTarget() != sts->GetHandle())
				{
					FinishAdjust( false );
					if (key < readingKeys.size()) { if (down) readingKeys[key] = true; }
					return true;
				}
				const unsigned modsNow=fdfbook::Modifiers(KEYMOD_CONTROL(stateKeys),KEYMOD_SHIFT(stateKeys),KEYMOD_ALT(stateKeys));
				const auto cmd = fdfbook::MapAdjustKey( key, modsNow, sts->GetOptions()->FdfAdjustKey(), true );
				if (key < readingKeys.size() && down) readingKeys[key] = true;
				if (!down) return true;
				if (cmd == fdfbook::AdjustKeyCmd::Toggle || cmd == fdfbook::AdjustKeyCmd::Save) FinishAdjust( true );
				else if (cmd == fdfbook::AdjustKeyCmd::Cancel) FinishAdjust( false );
				else { fdfbook::AdjustMove mv; if (fdfbook::KeyCmdToMove( cmd, mv )) ApplyDraftMove( mv ); }
				return true;
			}
			if(latched && !down) { readingKeys[key]=false;return true; }
			if(!initialized || !inCabin || oapiCockpitMode()!=COCKPIT_VIRTUAL || oapiCameraTarget()!=sts->GetHandle()) return false;
			const unsigned mods=fdfbook::Modifiers(KEYMOD_CONTROL(stateKeys),KEYMOD_SHIFT(stateKeys),KEYMOD_ALT(stateKeys));
			// the configured single combination toggles the mode on; Ctrl+Alt+digits are not used anymore
			if (key == fdfbook::AdjustToggleKey( sts->GetOptions()->FdfAdjustKey() ) && mods == fdfbook::AdjustToggleMods( sts->GetOptions()->FdfAdjustKey() ))
			{
				if (down) { readingKeys[key]=true; ToggleAdjust(); }
				else if (key < readingKeys.size()) readingKeys[key]=false;
				return true;
			}
			if(!down) return latched;
			if(Active() && ((key==OAPI_KEY_ESCAPE && mods==0) || (key==OAPI_KEY_F && mods==3))) { readingKeys[key]=true;Sound(ClipSound);Cancel();return true; }
			return false;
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
	bool FdfBookRack::OnKey( DWORD key, bool down, char* state ) { return impl->Key( key,down,state ); }
	bool FdfBookRack::IsAdjusting( void ) const { return impl->IsAdjusting(); }
	void FdfBookRack::ToggleAdjust( void ) { impl->ToggleAdjust(); }
	void FdfBookRack::ControllerAdjust( unsigned int heldMask, double dt ) { impl->ControllerAdjust( heldMask, dt ); }
	void FdfBookRack::Save( FILEHANDLE scn ) const
	{
		for (const auto& book : impl->state.books)
		{
			std::ostringstream data; data << std::setprecision( 12 ) << book.id << ' ' << (book.pose.surface >= 0 ? impl->surfaces[book.pose.surface].id : "-") << ' ' << book.page << ' ' << book.bookmark << ' ' << book.pose.x << ' ' << book.pose.y << ' ' << book.pose.angle << ' ' << book.open << ' ' << book.clip << ' ' << book.tether << ' ' << (book.reading>=0?impl->readers[book.reading].id:"-") << ' ' << (book.clip>=0?impl->state.clips[book.clip].depth:1);
			const std::string line = data.str(); oapiWriteScenario_string( scn,"FDF_BOOK",const_cast<char*>(line.c_str()) );
		}
		for (size_t i = 0; i < impl->state.clips.size(); i++)
		{
			const auto& clip = impl->state.clips[i]; if (clip.book >= 0 || clip.pose.surface < 0) continue;
			std::ostringstream data; data << std::setprecision( 12 ) << "@clip " << i << ' ' << impl->surfaces[clip.pose.surface].id << ' ' << clip.pose.x << ' ' << clip.pose.y << ' ' << clip.pose.angle << ' ' << (clip.format == Format::Small ? 0 : 1) << ' ' << clip.depth;
			const std::string line = data.str(); oapiWriteScenario_string( scn,"FDF_BOOK",const_cast<char*>(line.c_str()) );
		}
		for(const auto& r:impl->readers)
		{
			std::ostringstream data; data<<"@reader "<<r.id<<' '; r.adjustment.Save(data);
			const std::string line=data.str();oapiWriteScenario_string(scn,"FDF_BOOK",const_cast<char*>(line.c_str()));
		}
	}
	void FdfBookRack::Parse( const char* line )
	{
		std::istringstream input( line ); Saved entry;
		if (!(input >> entry.id)) return;
		if(entry.id=="@reader")
		{
			SavedReader r; if(input>>r.id && r.adjustment.Parse(input) && SafeId(r.id)) impl->savedReaders.push_back(r);
			return;
		}
		if (entry.id == "@clip")
		{
			SavedClip clip; int format;
			if (input >> clip.clip >> clip.surface >> clip.x >> clip.y >> clip.angle >> format) { clip.format = format == 0 ? Format::Small : Format::Large; input>>clip.depth;impl->savedClips.push_back( clip ); }
			return;
		}
		if (!(input >> entry.surface >> entry.page >> entry.bookmark) || !SafeId( entry.id )) return;
		// Previous FDF saves end at the bookmark and use the recommended center.
		if (!(input >> entry.x >> entry.y >> entry.angle >> entry.open >> entry.clip)) { entry.x = 0; entry.y = -.017; entry.angle = 0; entry.open = true; entry.clip = -1; entry.legacy = true; }
		else if(input >> entry.tether >> entry.reader) input >> entry.clipDepth;
		impl->saved.push_back( entry );
	}
}
