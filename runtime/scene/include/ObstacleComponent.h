#ifndef RADION_OBSTACLE_COMPONENT_H
#define RADION_OBSTACLE_COMPONENT_H

// ObstacleComponent.h - Radion::Obstacle, the scene-side wrapper around a
// list of AI::Obstacle shapes (Obstacle.h, runtime/ai). Named apart from that
// header on purpose: radion_scene's include path lists runtime/scene/include
// before runtime/ai/include, so a second file also called "Obstacle.h" living
// there would shadow the AI one for every #include "Obstacle.h" in the whole
// target - including AI's own Obstacle.cpp. Every existing #include
// "Obstacle.h" keeps reaching AI::Obstacle unchanged.
//
// One component, not one class per shape: Collider and RigidBody already
// hold their shape kind in an enum rather than a class hierarchy, and the
// four ObstacleShape cases differ in exactly the same way - a handful of
// floats, not behavior.
//
// The list exists so one GameObject covers a whole ruin - several boulders,
// a fallen trunk, two walls - instead of one object per rock. seenFrom is
// per shape and not per component for the same reason: a solid boulder and a
// hollow room can sit in the same list.

#include "Component.h"
#include "Obstacle.h" // AI::Obstacle, AI::ObstacleSeenFrom

#include <glm/gtc/quaternion.hpp>
#include <vector>

namespace Radion
{

class Scene;

enum class ObstacleShape : u8
{
    Sphere,
    Plane,
    Rectangle,
    Box
};

// One entry of the list. offset/rotation are in the owner's local space, so
// the whole set moves with the owner's gizmo as a rigid group.
struct ObstacleShapeDesc
{
    ObstacleShape shape = ObstacleShape::Sphere;
    f32 radius = 1.0f;
    f32 width = 1.0f;
    f32 height = 1.0f;
    f32 depth = 1.0f;
    glm::vec3 offset = glm::vec3(0.0f);
    glm::quat rotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
    AI::ObstacleSeenFrom seenFrom = AI::ObstacleSeenFrom::Outside;
};

class Obstacle final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::Obstacle;

    // Append; returns the index of the new shape.
    u32 addShape(const ObstacleShapeDesc& desc);
    u32 addSphere(f32 radius);
    u32 addPlane();
    u32 addRectangle(f32 width, f32 height);
    u32 addBox(f32 width, f32 height, f32 depth);

    void removeShape(u32 index);
    void clearShapes();

    // Shorthand for the common "this object is one rock": drops whatever was
    // there and leaves a single shape at the owner's own pose. Kept because
    // most call sites want exactly that and would otherwise repeat
    // clearShapes() + addX() every time.
    void setSphere(f32 radius);
    void setPlane();
    void setRectangle(f32 width, f32 height);
    void setBox(f32 width, f32 height, f32 depth);

    u32 shapeCount() const
    {
        return static_cast<u32>(mShapes.size());
    }
    // Read-only view of an entry; index must be < shapeCount().
    const ObstacleShapeDesc& shapeDesc(u32 index) const
    {
        return mShapes[index];
    }
    // Writes a whole entry and rebuilds just that one AI shape.
    void setShapeDesc(u32 index, const ObstacleShapeDesc& desc);

    // The AI shape built from entry `index`. Owned; rebuilt whenever that
    // entry changes, so a pointer taken before such a call must not be kept
    // across it.
    AI::Obstacle* obstacle(u32 index) const
    {
        return mInstances[index];
    }

    // Single-shape shorthands, reading entry 0 - the shape setSphere() and
    // friends leave behind. Undefined with an empty list.
    ObstacleShape shape() const
    {
        return mShapes[0].shape;
    }
    f32 radius() const
    {
        return mShapes[0].radius;
    }
    f32 width() const
    {
        return mShapes[0].width;
    }
    f32 height() const
    {
        return mShapes[0].height;
    }
    f32 depth() const
    {
        return mShapes[0].depth;
    }
    AI::ObstacleSeenFrom seenFrom() const
    {
        return mShapes[0].seenFrom;
    }
    AI::Obstacle* obstacle() const
    {
        return mInstances[0];
    }
    void setSeenFrom(AI::ObstacleSeenFrom seenFrom);

private:
    friend class GameObject;
    friend class Scene;

    Obstacle();
    ~Obstacle() override;

    // Replaces the AI shape of one entry, keeping mShapes/mInstances paired.
    void rebuildOwnedShape(u32 index);
    void destroyInstances();
    // Pushes the owner's world transform, composed with each entry's local
    // offset/rotation, into the owned AI::Obstacles - runs every
    // Scene::update(), in and out of Play, so the shapes follow the gizmo
    // with the game paused too (Scene::debugDrawObstacles() is what makes
    // that visible).
    void pushOwnerTransform();

    Scene* mScene = nullptr;
    std::vector<ObstacleShapeDesc> mShapes;
    std::vector<AI::Obstacle*> mInstances; // owned, paired with mShapes
};

} // namespace Radion

#endif // RADION_OBSTACLE_COMPONENT_H
