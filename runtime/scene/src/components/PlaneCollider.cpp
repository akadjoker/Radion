#include "PCH.h"

#include "PlaneCollider.h"

#include "GameObject.h"
#include "Scene.h"
#include "collision/CollisionShape.h"

#include <glm/gtc/matrix_transform.hpp>

namespace Radion
{

PlaneCollider::PlaneCollider() : Component(Type)
{
    rebuildShape();
}

PlaneCollider::~PlaneCollider()
{
    delete mShape;
}

void PlaneCollider::setCenter(const glm::vec3& center)
{
    mCenter = center;
    notifyBodyShapeChanged();
}

void PlaneCollider::setNormal(const glm::vec3& normal)
{
    mNormal = normal;
    rebuildShape();
    notifyBodyShapeChanged();
}

void PlaneCollider::rebuildShape()
{
    delete mShape;
    mShape = new Physics::PlaneShape(mNormal, 0.0f);
}

glm::mat4 PlaneCollider::localTransform() const
{
    return glm::translate(glm::mat4(1.0f), mCenter);
}

void PlaneCollider::notifyBodyShapeChanged()
{
    if (GameObject* object = owner())
        if (Scene* scene = object->scene())
            scene->notifyColliderShapeChanged(*object);
}

} // namespace Radion
