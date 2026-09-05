#ifndef RADION_CAPSULE_COLLIDER_H
#define RADION_CAPSULE_COLLIDER_H

#include "Component.h"
#include "Types.h"

#include <glm/glm.hpp>

namespace Radion::Physics
{
class CapsuleShape;
}

namespace Radion
{

enum class CapsuleColliderDirection : u8
{
    X,
    Y,
    Z
};

// One capsule in the CompoundShape a RigidBody assembles from every collider
// on its own GameObject and its descendants (Unity's CapsuleCollider). The
// underlying CapsuleShape always stands along its own local Y, so `direction`
// other than Y is folded into localTransform() as a fixed 90 degree rotation
// rather than a free axis - the same restriction Unity's own component has.
class CapsuleCollider final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::CapsuleCollider;

    ~CapsuleCollider() override;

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
    void setHeight(f32 height); // total, cap to cap
    f32 height() const
    {
        return mHeight;
    }
    void setDirection(CapsuleColliderDirection direction);
    CapsuleColliderDirection direction() const
    {
        return mDirection;
    }

    const Physics::CapsuleShape* shape() const
    {
        return mShape;
    }
    glm::mat4 localTransform() const;

private:
    friend class GameObject;

    CapsuleCollider();

    void rebuildShape();
    void notifyBodyShapeChanged();

    glm::vec3 mCenter{0.0f};
    f32 mRadius = 0.5f;
    f32 mHeight = 1.0f;
    CapsuleColliderDirection mDirection = CapsuleColliderDirection::Y;
    Physics::CapsuleShape* mShape = nullptr;
};

} // namespace Radion

#endif // RADION_CAPSULE_COLLIDER_H
