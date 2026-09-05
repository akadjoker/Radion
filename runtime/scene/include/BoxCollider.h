#ifndef RADION_BOX_COLLIDER_H
#define RADION_BOX_COLLIDER_H

#include "Component.h"
#include "Types.h"

#include <glm/glm.hpp>

namespace Radion::Physics
{
class BoxShape;
}

namespace Radion
{

// One box in the CompoundShape a RigidBody assembles from every collider on
// its own GameObject and its descendants (Unity's BoxCollider). `size` is
// the whole edge, not the half-extent BoxShape itself is built with.
class BoxCollider final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::BoxCollider;

    ~BoxCollider() override;

    void setCenter(const glm::vec3& center);
    const glm::vec3& center() const
    {
        return mCenter;
    }
    void setSize(const glm::vec3& size);
    const glm::vec3& size() const
    {
        return mSize;
    }

    const Physics::BoxShape* shape() const
    {
        return mShape;
    }
    glm::mat4 localTransform() const;

private:
    friend class GameObject;

    BoxCollider();

    void rebuildShape();
    void notifyBodyShapeChanged();

    glm::vec3 mCenter{0.0f};
    glm::vec3 mSize{1.0f};
    Physics::BoxShape* mShape = nullptr;
};

} // namespace Radion

#endif // RADION_BOX_COLLIDER_H
