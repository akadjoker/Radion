#include "PCH.h"

#include "ObstacleComponent.h"

#include "GameObject.h"
#include "Scene.h"

namespace Radion
{

Obstacle::Obstacle() : Component(Type)
{
    // A fresh component is one unit sphere, the same thing it used to be
    // before the list existed - an empty one would draw nothing and steer
    // nobody, which reads as a broken component in the inspector.
    addSphere(1.0f);
}

Obstacle::~Obstacle()
{
    // Same reasoning as Agent/RigidBody: a loose obstacle outliving nothing
    // but itself would leave the Scene's group holding dangling pointers.
    if (mScene)
        mScene->removeObstacle(*this);
    destroyInstances();
}

void Obstacle::destroyInstances()
{
    for (AI::Obstacle* instance : mInstances)
        delete instance;
    mInstances.clear();
}

u32 Obstacle::addShape(const ObstacleShapeDesc& desc)
{
    const u32 index = static_cast<u32>(mShapes.size());
    mShapes.push_back(desc);
    mInstances.push_back(nullptr);
    rebuildOwnedShape(index);
    return index;
}

u32 Obstacle::addSphere(f32 radius)
{
    ObstacleShapeDesc desc;
    desc.shape = ObstacleShape::Sphere;
    desc.radius = radius;
    return addShape(desc);
}

u32 Obstacle::addPlane()
{
    ObstacleShapeDesc desc;
    desc.shape = ObstacleShape::Plane;
    return addShape(desc);
}

u32 Obstacle::addRectangle(f32 width, f32 height)
{
    ObstacleShapeDesc desc;
    desc.shape = ObstacleShape::Rectangle;
    desc.width = width;
    desc.height = height;
    return addShape(desc);
}

u32 Obstacle::addBox(f32 width, f32 height, f32 depth)
{
    ObstacleShapeDesc desc;
    desc.shape = ObstacleShape::Box;
    desc.width = width;
    desc.height = height;
    desc.depth = depth;
    return addShape(desc);
}

void Obstacle::removeShape(u32 index)
{
    if (index >= mShapes.size())
        return;
    delete mInstances[index];
    mShapes.erase(mShapes.begin() + index);
    mInstances.erase(mInstances.begin() + index);
    if (mScene)
        mScene->rebuildObstacleGroup();
}

void Obstacle::clearShapes()
{
    destroyInstances();
    mShapes.clear();
    if (mScene)
        mScene->rebuildObstacleGroup();
}

void Obstacle::setShapeDesc(u32 index, const ObstacleShapeDesc& desc)
{
    if (index >= mShapes.size())
        return;
    mShapes[index] = desc;
    rebuildOwnedShape(index);
}

void Obstacle::setSphere(f32 radius)
{
    clearShapes();
    addSphere(radius);
}

void Obstacle::setPlane()
{
    clearShapes();
    addPlane();
}

void Obstacle::setRectangle(f32 width, f32 height)
{
    clearShapes();
    addRectangle(width, height);
}

void Obstacle::setBox(f32 width, f32 height, f32 depth)
{
    clearShapes();
    addBox(width, height, depth);
}

void Obstacle::setSeenFrom(AI::ObstacleSeenFrom seenFrom)
{
    if (mShapes.empty())
        return;
    mShapes[0].seenFrom = seenFrom;
    if (mInstances[0])
        mInstances[0]->setSeenFrom(seenFrom);
}

void Obstacle::rebuildOwnedShape(u32 index)
{
    const ObstacleShapeDesc& desc = mShapes[index];
    delete mInstances[index];
    AI::Obstacle* instance = nullptr;
    switch (desc.shape)
    {
    case ObstacleShape::Sphere:
        instance = new AI::SphereObstacle(desc.radius, glm::vec3(0.0f));
        break;
    case ObstacleShape::Plane:
        instance = new AI::PlaneObstacle();
        break;
    case ObstacleShape::Rectangle:
        instance = new AI::RectangleObstacle(desc.width, desc.height);
        break;
    case ObstacleShape::Box:
        instance = new AI::BoxObstacle(desc.width, desc.height, desc.depth,
                                       glm::vec3(1.0f, 0.0f, 0.0f), glm::vec3(0.0f, 1.0f, 0.0f),
                                       glm::vec3(0.0f, 0.0f, 1.0f), glm::vec3(0.0f));
        break;
    }
    instance->setSeenFrom(desc.seenFrom);
    mInstances[index] = instance;

    // The Scene's ObstacleGroup holds this component's old AI::Obstacle* -
    // deleted above - by address, so it has to be refilled here and not at
    // the next frame, or an ObstacleAvoidanceBehavior stepped in between
    // reads freed memory.
    if (mScene)
        mScene->rebuildObstacleGroup();
    pushOwnerTransform();
}

void Obstacle::pushOwnerTransform()
{
    const GameObject* object = owner();
    if (!object)
        return;

    const glm::vec3 ownerPosition = object->globalPosition();
    const glm::quat ownerRotation = object->globalRotation();

    for (usize i = 0; i < mShapes.size(); ++i)
    {
        const ObstacleShapeDesc& desc = mShapes[i];
        // The offset is a direction in the owner's local frame, so it is
        // rotated by the owner and then added - never scaled: the AI shapes
        // carry absolute extents, so honoring the owner's scale here would
        // move the shapes without resizing them.
        const glm::vec3 position = ownerPosition + ownerRotation * desc.offset;

        if (desc.shape == ObstacleShape::Sphere)
        {
            static_cast<AI::SphereObstacle*>(mInstances[i])->center = position;
            continue;
        }

        // Same three axes GameObject::right()/up()/forward() return, only
        // taken from the composed rotation - forward is -Z, as it is there.
        const glm::quat rotation = ownerRotation * desc.rotation;
        AI::PlaneObstacle* plane = static_cast<AI::PlaneObstacle*>(mInstances[i]);
        plane->setSide(rotation * glm::vec3(1.0f, 0.0f, 0.0f));
        plane->setUp(rotation * glm::vec3(0.0f, 1.0f, 0.0f));
        plane->setForward(rotation * glm::vec3(0.0f, 0.0f, -1.0f));
        plane->setPosition(position);
    }
}

} // namespace Radion
