#include "PCH.h"

#include "CapsuleCollider.h"

#include "GameObject.h"
#include "Scene.h"
#include "collision/CollisionShape.h"

#include <glm/gtc/matrix_transform.hpp>

namespace Radion
{

CapsuleCollider::CapsuleCollider() : Component(Type)
{
    rebuildShape();
}

CapsuleCollider::~CapsuleCollider()
{
    delete mShape;
}

void CapsuleCollider::setCenter(const glm::vec3& center)
{
    mCenter = center;
    notifyBodyShapeChanged();
}

void CapsuleCollider::setRadius(f32 radius)
{
    mRadius = radius;
    rebuildShape();
    notifyBodyShapeChanged();
}

void CapsuleCollider::setHeight(f32 height)
{
    mHeight = height;
    rebuildShape();
    notifyBodyShapeChanged();
}

void CapsuleCollider::setDirection(CapsuleColliderDirection direction)
{
    mDirection = direction;
    notifyBodyShapeChanged();
}

void CapsuleCollider::rebuildShape()
{
    delete mShape;
    const f32 segmentHalfHeight = glm::max(mHeight * 0.5f - mRadius, 0.0f);
    mShape = new Physics::CapsuleShape(mRadius, segmentHalfHeight);
}

glm::mat4 CapsuleCollider::localTransform() const
{
    glm::mat4 transform = glm::translate(glm::mat4(1.0f), mCenter);
    switch (mDirection)
    {
    case CapsuleColliderDirection::X:
        transform = glm::rotate(transform, glm::radians(90.0f), glm::vec3(0.0f, 0.0f, 1.0f));
        break;
    case CapsuleColliderDirection::Y:
        break;
    case CapsuleColliderDirection::Z:
        transform = glm::rotate(transform, glm::radians(90.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        break;
    }
    return transform;
}

void CapsuleCollider::notifyBodyShapeChanged()
{
    if (GameObject* object = owner())
        if (Scene* scene = object->scene())
            scene->notifyColliderShapeChanged(*object);
}

} // namespace Radion
