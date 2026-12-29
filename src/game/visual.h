#pragma once

#include "tt/bike_detail.h"
#include "tt/bike_wheel.h"
#include "tt/bike_view.h"
#include "tt/bike_sparks.h"
#include "tt/progress.h"
#include "tt/rider_skin.h"
#include "tt/rider_state.h"
#include "tt/rider_editor.h"
#include "gt4r/race/driver_figure.h"
#include "gt4r/race/drive_camera.h"
#include "gt4r/race/course_scene.h"
#include "gt4r/race/car_light.h"
#include "vfs/vfs.h"
#include "tt/bike_lamps.h"

namespace tt::race { class Session; }
namespace tt::game {
namespace render = gt3r::render;
using gt4r::race::ViewPose;
using gt4r::race::CourseScene;
using Items=std::vector<render::DrawItem>;

using Outfit=tour::Gear;

struct Projection {
    render::Mat4 matrix;
    float alpha=0;
    void draw(Items&,const render::GpuModel*,const render::Mat4&)const;
    static Projection onto(render::Vec3 at,render::Vec3 normal,render::Vec3 shear,float alpha);
};
struct BikeShadow {
    std::array<std::unique_ptr<render::GpuModel>,3> shapes;
    void load(render::GpuContext&,gt3r::ByteSpan car,const Motorcycle&,gt3r::u32 rgb);
    void draw(Items&,const Projection&,const render::Mat4& body,
              const std::array<render::Mat4,Motorcycle::Count>&)const;
};
void silhouette(gt3r::scene::Model&,gt3r::u32 color);
gt3r::u32 shadow_color(const CourseScene*);
render::Vec3 shadow_shear(const CourseScene&);
Projection cast_shadow(const CourseScene&,const gt4r::race::CarLight&,render::Vec3 at);

class Human {
    struct Part {
        int node=-1;
        bool shadow=false;
        // update_geometry writes 32-bit indices. Share textures with the
        // static model and keep the moving geometry in its own buffers.
        std::unique_ptr<render::GpuModel> textures,gpu;
        std::optional<RiderSkin> skin;
        std::vector<gt3r::scene::Mesh> meshes;
        std::vector<gt4r::mdls::Bone> bones;
        std::vector<int> nodes;
        gt4r::mdls::Palette palette;
    };
    std::vector<Part> parts;
    posture::Skeleton rest{},actual{};
    std::array<render::Mat4,posture::kNodes> stage{};
    bool on_stage=false;
    render::Mat4 bone(int node) const;
    render::Vec3 origin{};
    // A new skeleton leaves the mesh stale. blend() skins it, on any thread.
    // pose() then uploads it from the drawing thread.
    enum class Mesh {Stale,Blended,Uploaded} mesh=Mesh::Stale;
    void pose();
public:
    Human(render::GpuContext&,gt3r::Vfs&,const Outfit&,int lod,bool menu=false,gt3r::u32 color=0);
    void update(const std::map<std::string,render::Mat4>& nodes);
    void update(const RidingRecord& record);
    void update(const posture::Skeleton& world);
    const posture::Skeleton& dimensions()const{return rest;}
    render::Vec3 position()const{return origin;}
    void cast(Items&,const Projection&);
    void draw(Items& items,bool hide_head);
    // The processor half of posing. It touches this figure alone, so several
    // figures can blend at once before the first cast() or draw().
    void blend();
};

struct BikeVisual {
    Motorcycle model;
    std::vector<motion::SparkPoint> spark_points;
    bool separated=false,rider_visible=true;
    Human human;
    std::unique_ptr<Human> passenger;
    bool passenger_visible=false,passenger_separated=false;
    BikeShadow shadow;
    const CourseScene* track=nullptr;
    gt4r::race::CarLight lighting;
    BikeDetail detail;
    struct Wheel {
        std::unique_ptr<render::GpuModel> tread,face,turning;
        std::array<gt3r::u32,3> width{};
        struct Sample {
            render::Vec3 hub{};
            motion::F falloff{};
            int picture=-1;
        } sample;
    };
    std::array<Wheel,2> wheels;
    float wheel_time=0;
    std::array<std::unique_ptr<render::GpuModel>,BikeDetail::Count> pieces;
    gt3r::Bytes mounts;
    std::vector<gt4r::race::CameraMount> cameras;
    render::Vec3 box_min{},box_max{};
    static render::Mat4 body_of(const motion::Machine&);
    BikeLamps lamps;
    gt3r::race::Occluder occluder;
    render::Mat4 body_matrix{},fork_matrix{};
    float brake_strength=0;
    bool braking=false,lit=false;
    BikeVisual(render::GpuContext&,gt3r::Vfs&,const Outfit&,gt3r::ByteSpan car,gt3r::ByteSpan colors,
               int paint,bool frame_alpha,const CourseScene* scene=nullptr,bool menu=false,int number=-1,
               bool tandem=false);
    struct Snapshot {
        gt4r::mdls::ScriptState script;
        std::array<Motorcycle::Gauge,2> gauges;
        float brake_strength;
        bool braking,lit;
        size_t size_bytes()const;
    };
    Snapshot capture() const;
    void restore(const Snapshot&,const tt::race::Session&,size_t slot);
    void show_riders(const tt::race::Session&,size_t slot);
    void update_machine(const motion::Machine&,bool reset);
    void update(const tt::race::Session&,size_t slot,bool reset);
    void studio(Items&,const riding::EditorMotion&,const Form&,const RiderFrame&,posture::F steer,const Projection&);
    struct Shading {
        bool project_shadow;
        const render::Mat4* previous;
        WheelTurn::Mode wheels;
        const render::Mat4* clip;
    };
    // Skin the figures add() shows. Separate bikes can do this together.
    void blend();
    BikeDetail::Selection add(Items&,const motion::Machine&,int camera,bool hidden=false,int picture=0,
                              const BikeDetail::View& view={},bool ghost=false,
                              Shading shading={true,nullptr,WheelTurn::Mode::Still,nullptr});
    struct View {ViewPose pose; float look=0; int sound_mode=0;};
    View camera(const motion::Machine& bike,const motion::RoadGround&,int id,bool rear,const view::Filters&,float free_look=0,bool shake=true) const;
};
render::DrawOptions track_lighting(const CourseScene&);
} // namespace tt::game
