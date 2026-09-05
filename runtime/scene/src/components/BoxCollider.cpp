#include "PCH.h"

#include "BoxCollider.h"

#include "GameObject.h"
#include "Scene.h"
#include "collision/CollisionShape.h"

#include <glm/gtc/matrix_transform.hpp>

namespace Radion
{

BoxCollider::BoxCollider() : Component(Type)
{
    rebuildShape();
}

BoxCollider::~BoxCollider()
{
    delete mShape;
}

void BoxCollider::setCenter(const glm::vec3& center)
{
    mCenter = center;
    notifyBodyShapeChanged();
}

void BoxCollider::setSize(const glm::vec3& size)
{
    mSize = size;
    rebuildShape();
    notifyBodyShapeChanged();
}

void BoxCollider::rebuildShape()
{
    delete mShape;
    mShape = new Physics::BoxShape(mSize * 0.5f);
}

glm::mat4 BoxCollider::localTransform() const
{
    return glm::translate(glm::mat4(1.0f), mCenter);
}

void BoxCollider::notifyBodyShapeChanged()
{
    if (GameObject* object = owner())
        if (Scene* scene = object->scene())
            scene->notifyColliderShapeChanged(*object);
}

} // namespace Radion
