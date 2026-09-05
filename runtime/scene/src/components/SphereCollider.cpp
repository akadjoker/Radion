#include "PCH.h"

#include "SphereCollider.h"

#include "GameObject.h"
#include "Scene.h"
#include "collision/CollisionShape.h"

#include <glm/gtc/matrix_transform.hpp>

namespace Radion
{

SphereCollider::SphereCollider() : Component(Type)
{
    rebuildShape();
}

SphereCollider::~SphereCollider()
{
    delete mShape;
}

void SphereCollider::setCenter(const glm::vec3& center)
{
    mCenter = center;
    notifyBodyShapeChanged();
}

void SphereCollider::setRadius(f32 radius)
{
    mRadius = radius;
    rebuildShape();
    notifyBodyShapeChanged();
}

void SphereCollider::rebuildShape()
{
    delete mShape;
    mShape = new Physics::SphereShape(mRadius);
}

glm::mat4 SphereCollider::localTransform() const
{
    return glm::translate(glm::mat4(1.0f), mCenter);
}

void SphereCollider::notifyBodyShapeChanged()
{
    if (GameObject* object = owner())
        if (Scene* scene = object->scene())
            scene->notifyColliderShapeChanged(*object);
}

} // namespace Radion
