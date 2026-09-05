#ifndef RADION_FRACTURE_COMPONENT_H
#define RADION_FRACTURE_COMPONENT_H

// FractureComponent.h - Radion::Fracture, the scene-side wrapper around
// Radion::Geometry::VoronoiShatter (VoronoiShatter.h, runtime/geometry) and
// Physics::ConvexHullShape (collision/CollisionShape.h, runtime/physics).
// Named apart from those headers for the same reason RagdollComponent.h/
// SoftBodyComponent.h are: a plain "Shatter.h" or "Fracture.h" living in
// runtime/scene/include would shadow nothing today, but keeps the same
// naming convention as its two siblings.

#include "Component.h"
#include "Mesh.h" // MeshHandle, MeshData
#include "VoronoiShatter.h" // Radion::Geometry::Shard

#include <glm/glm.hpp>
#include <vector>

namespace Radion::Physics
{
class ConvexHullShape;
}

namespace Radion
{

class GameObject;

// Pre-shatters the mesh on the owner's MeshRenderer into convex Voronoi
// cells (bake()), then swaps the intact object for one physical GameObject
// per cell on break()/breakAt() - each with its own dynamic mesh, a
// ConvexHullShape RigidBody, and the original's material. bake() is the
// only expensive step (one ConvexHullComputer pass per cell) and never runs
// on its own from onUpdate(); break() only spawns what bake() already
// computed, rebuilding the shard meshes/bodies only the first time it runs
// after a bake.
class Fracture final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::Fracture;

    // Reads the owner's MeshRenderer mesh back into local-space vertices and
    // runs VoronoiShatter once with the current cellCount()/seed(). False
    // (no-op on mShards) with no file-backed mesh on the owner, or if the
    // import fails - see ensureSourceMesh()'s comment for why a file-backed
    // mesh is the one geometry source this can always read back on the CPU.
    // Called again after doBreak()/breakAt() already spawned shards: those
    // shards are destroyed outright (not left orphaned) and the original
    // object is restored, so the next doBreak()/breakAt() spawns a fresh set
    // from the new bake.
    bool bake();
    bool baked() const
    {
        return !mShards.empty();
    }
    u32 shardCount() const
    {
        return static_cast<u32>(mShards.size());
    }

    // Hides the original object and spawns one sibling GameObject per baked
    // shard, radiating outward from the mesh's own local centroid. Calls
    // bake() first when bakeOnFirstBreak() is set and no bake has run yet -
    // that first call pays the ConvexHullComputer cost right here, which is
    // the "pico" the inspector warns about. False if nothing is baked and
    // auto-bake is off, or bake() itself fails.
    bool doBreak();
    // Same, but every shard's outward direction and speed are biased by
    // `worldImpactPoint`/`impulse` instead of the mesh centroid alone - the
    // shard closest to the impact goes fastest, matching
    // spawnGlassShards()'s own impact bias.
    bool breakAt(const glm::vec3& worldImpactPoint, f32 impulse);
    bool broken() const
    {
        return mBroken;
    }

    void setCellCount(u32 count);
    u32 cellCount() const
    {
        return mCellCount;
    }
    void setSeed(u32 seed);
    u32 seed() const
    {
        return mSeed;
    }
    void setTotalMass(f32 mass);
    f32 totalMass() const
    {
        return mTotalMass;
    }
    void setImpactImpulse(f32 impulse);
    f32 impactImpulse() const
    {
        return mImpactImpulse;
    }
    // 0 keeps every shard forever; otherwise each spawned shard gets a
    // SelfDestroy set to this many seconds.
    void setShardLifetime(f32 seconds);
    f32 shardLifetime() const
    {
        return mShardLifetime;
    }
    void setShardsCollideEachOther(bool collide);
    bool shardsCollideEachOther() const
    {
        return mShardsCollideEachOther;
    }
    void setBakeOnFirstBreak(bool bakeOnFirstBreak);
    bool bakeOnFirstBreak() const
    {
        return mBakeOnFirstBreak;
    }


private:
    friend class GameObject;

    Fracture();
    ~Fracture() override;

    bool ensureSourceMesh();
    void clearShards();
    void spawnShards(const glm::vec3* worldImpactPoint, f32 impulse);

    MeshData mSourceMesh;
    std::vector<Geometry::Shard> mShards;
    std::vector<Physics::ConvexHullShape*> mShardShapes; // owned, paired with mShards
    std::vector<GameObject*> mShardObjects; // paired with mShards

    u32 mCellCount = 12;
    u32 mSeed = 1;
    f32 mTotalMass = 10.0f;
    f32 mImpactImpulse = 4.0f;
    f32 mShardLifetime = 0.0f;
    bool mShardsCollideEachOther = false;
    bool mBakeOnFirstBreak = true;
    bool mBroken = false;
    bool mSourceMeshAttempted = false;
};

} // namespace Radion

#endif // RADION_FRACTURE_COMPONENT_H
