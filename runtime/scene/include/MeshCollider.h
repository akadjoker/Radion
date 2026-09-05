#ifndef RADION_MESH_COLLIDER_H
#define RADION_MESH_COLLIDER_H

#include "Component.h"
#include "Types.h"

#include <glm/glm.hpp>

namespace Radion::Physics
{
class CollisionShape;
}

namespace Radion
{

// One mesh in the CompoundShape a RigidBody assembles from every collider on
// its own GameObject and its descendants (Unity's MeshCollider). Reads the
// sibling MeshRenderer's mesh asset in the mesh's own local space - never
// baked to world, unlike Collider::rebuildMeshFromRenderer(), because a
// compound child is placed by the body's transform every step and has no
// need of one of its own frozen in.
//
// `convex` off builds a concave TrimeshShape, valid only on a static body.
// `convex` on builds a ConvexHullShape through ConvexHullComputer, which
// works on a dynamic body exactly as Unity's checkbox promises - there is no
// hidden restriction left once the hull is convex.
class MeshCollider final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::MeshCollider;

    ~MeshCollider() override;

    void setConvex(bool convex);
    bool convex() const
    {
        return mConvex;
    }

    // Re-reads the sibling MeshRenderer's current mesh asset and rebuilds the
    // shape. False, with the shape left null, when there is no sibling
    // MeshRenderer or its mesh has no geometry yet.
    bool rebuild();

    const Physics::CollisionShape* shape() const
    {
        return mShape;
    }
    u32 triangleCount() const
    {
        return mTriangleCount;
    }

private:
    friend class GameObject;

    MeshCollider();

    void notifyBodyShapeChanged();
    void releaseShape();

    bool mConvex = false;
    Physics::CollisionShape* mShape = nullptr;
    u32 mTriangleCount = 0;
};

} // namespace Radion

#endif // RADION_MESH_COLLIDER_H
