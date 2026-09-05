#ifndef RADION_SPHERE_COLLIDER_H
#define RADION_SPHERE_COLLIDER_H

#include "Component.h"
#include "Types.h"

#include <glm/glm.hpp>

namespace Radion::Physics
{
class SphereShape;
}

namespace Radion
{

// One sphere in the CompoundShape a RigidBody assembles from every collider
// on its own GameObject and its descendants (Unity's SphereCollider).
class SphereCollider final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::SphereCollider;

    ~SphereCollider() override;

    void setCenter(const glm::vec3& center);
    const glm::vec3& center() const
    {
        return mCenter;
    }
    void setRadius(f32 radius);
    f32 radius() const
    {
        return mRadius;
    }

    const Physics::SphereShape* shape() const
    {
        return mShape;
    }
    glm::mat4 localTransform() const;

private:
    friend class GameObject;

    SphereCollider();

    void rebuildShape();
    void notifyBodyShapeChanged();

    glm::vec3 mCenter{0.0f};
    f32 mRadius = 0.5f;
    Physics::SphereShape* mShape = nullptr;
};

} // namespace Radion

#endif // RADION_SPHERE_COLLIDER_H
