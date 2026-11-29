#pragma once
/**
 * VehicleBody - The sheet metal: the live, dented copy of a VehicleModel, and the parts that
 * swing on hinges or come off.
 *
 * A crash is a point, a direction and a "crash speed" (how many m/s the hit took out of the
 * car). Every vertex near the point is pushed along the direction by a smooth falloff, less
 * where the structure is stiff (the passenger cell), never further than the spec allows. The
 * same field moves the collision hull, so a car that is crushed is also shorter for the physics.
 * Because the push depends only on where a vertex is, vertices that share a position stay
 * together: panels never tear open at their seams.
 *
 * Doors, bonnet and boot lid are one-degree-of-freedom bodies on their hinge: they latch, are
 * driven by a hand, swing with the car's acceleration and the wind once the latch has failed,
 * and are handed to the physics as loose bodies when the hinge gives up.
 *
 * No rendering here: the app uploads `positions`/`normals` of the meshes flagged dirty.
 */

#include <vector>

#include "vehicle/VehicleModel.h"
#include "vehicle/VehicleSpec.h"

namespace loco {

enum class LatchState : uint8_t { Latched, Free, Detached };

struct LiveMesh {
    std::vector<glm::vec3> positions, normals;  // same count and order as the model's vertices
    std::vector<uint32_t>  indices;             // shrinks when glass breaks
    std::vector<int>       pane;                // per triangle: which pane of glass (-1: not glass)
    std::vector<uint32_t>  weld;                // per vertex: id shared by vertices at the same place
    bool                   verticesDirty = false, indicesDirty = false;
    bool                   glass = false;
};

struct LivePart {
    std::vector<LiveMesh>  meshes;
    std::vector<glm::vec3> restNormal;   // per weld id: the surface normal as built
    uint32_t               weldCount = 0;
    float                  damage  = 0.0f;  // metres of dent this part has taken, summed over hits
    float                  maxDent = 0.0f;  // the furthest any of its vertices is from where it was built
    // Hinged parts
    LatchState latch    = LatchState::Latched;
    float      angle    = 0.0f, velocity = 0.0f;  // radians, rad/s (0 = closed)
    bool       driven   = false;                  // a hand or a strut is holding it at `target`
    float      target   = 0.0f, driveSpeed = 3.0f;
    bool       jammed   = false;                  // bent shut: cannot be opened by hand
    int        looseBody = -1;                    // physics body once detached
    Xform      looseFrame;                        // car space -> the loose body's frame, when it left
    int        brokenPanes = 0, paneCount = 0;
};

struct DentReport {
    float depth    = 0.0f;  // metres the hardest-hit vertex moved in this hit
    int   vertices = 0;     // how many moved at all
    int   panesBroken = 0;
    int   partsLoosened = 0, partsDetached = 0;
};

class VehicleBody {
   public:
    void Init(const VehicleModel* model, const CrushSpec& crush);
    bool Valid() const { return model_ != nullptr; }

    // point and dir in car space; dir points into the car. `radiusScale` < 1 for a bullet.
    // `already` is how much of crashSpeed earlier calls for the same crash have dented in: a
    // crash between two cars reaches the physics as several small shoves, and the dent has to
    // be that of their sum.
    DentReport Impact(const glm::vec3& point, const glm::vec3& dir, float crashSpeed, float radiusScale = 1.0f, float already = 0.0f);
    void       BreakGlassNear(const glm::vec3& point, float radius, DentReport* report = nullptr);
    void       Repair();

    // Hinges. `accel` is the car's acceleration at its centre of mass and `omega` its angular
    // velocity, both in car space; `wind` the air's velocity relative to the car, car space.
    void UpdateHinges(float dt, const glm::vec3& accel, const glm::vec3& wind, float gravity);
    void Drive(int part, float target, float speed);  // a hand moves it; unlatches
    void Release(int part);                           // the hand lets go (it latches if it is shut)
    void Unlatch(int part);
    Xform PartLocal(int part) const;                  // closed pose -> current pose, car space

    const VehicleModel&          Model() const { return *model_; }
    std::vector<LivePart>&       Parts() { return parts_; }
    const std::vector<LivePart>& Parts() const { return parts_; }
    const std::vector<glm::vec3>& Hull() const { return hull_; }
    bool                          TakeHullDirty() {
        bool d     = hullDirty_;
        hullDirty_ = false;
        return d;
    }
    float TotalDamage() const { return totalDamage_; }
    float MaxDent() const;
    // How much shorter / narrower / lower the car is than when it was built (metres).
    glm::vec3 Shrink() const;
    // Parts that have just failed their hinge and must become loose bodies (cleared by the call).
    std::vector<int> TakeDetached();

   private:
    void  RecomputeNormals(LivePart& part);
    float Stiffness(const glm::vec3& p, const glm::vec3& dir) const;

    const VehicleModel*    model_ = nullptr;
    CrushSpec              crush_;
    std::vector<LivePart>  parts_;
    std::vector<glm::vec3> hull_, hullRest_;
    std::vector<int>       pendingDetach_;
    bool                   hullDirty_   = false;
    float                  totalDamage_ = 0.0f;
    float                  cabinMin_ = -0.8f, cabinMax_ = 0.8f;
};

}  // namespace loco
