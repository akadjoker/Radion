#ifndef RADION_PLANE_COLLIDER_H
#define RADION_PLANE_COLLIDER_H

#include "Component.h"
#include "Types.h"

#include <glm/glm.hpp>

namespace Radion::Physics
{
class PlaneShape;
}

namespace Radion
{

// One infinite plane in the CompoundShape a RigidBody assembles from every
// collider on its own GameObject and its descendants. Only meaningful on a
// static body - a plane has no volume and no inertia, and
// Narrowphase::convexPlane() only ever collides it against a Sphere, Box,
// Capsule or ConvexHull, never against another Plane or a Trimesh.
class PlaneCollider final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::PlaneCollider;

    ~PlaneCollider() override;

    void setCenter(const glm::vec3& center);
    const glm::vec3& center() const
    {
        return mCenter;
    }
    void setNormal(const glm::vec3& normal);
    const glm::vec3& normal() const
    {
        return mNormal;
    }

    const Physics::PlaneShape* shape() const
    {
        return mShape;
    }
    glm::mat4 localTransform() const;

private:
    friend class GameObject;

    PlaneCollider();

    void rebuildShape();
    void notifyBodyShapeChanged();

    glm::vec3 mCenter{0.0f};
    glm::vec3 mNormal{0.0f, 1.0f, 0.0f};
    Physics::PlaneShape* mShape = nullptr;
};

} // namespace Radion

#endif // RADION_PLANE_COLLIDER_H
