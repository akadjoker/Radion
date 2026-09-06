#ifndef RADION_EDITOR_RIG_BUILDER_H
#define RADION_EDITOR_RIG_BUILDER_H

#include "Types.h"

#include <glm/vec3.hpp>

namespace Radion
{
class EditorApplication;
class GameObject;

// Every setup struct below describes one machine from the outside in - what
// it looks like and how it moves - never a joint limit or an anchor offset
// directly: those are derived from the shape fields so the rig always comes
// out mechanically consistent (a platform's servo force from its own mass,
// a door's anchor from its own width). See RigBuilder.cpp for the derivation
// each build method actually does.
struct RoboticArmSetup
{
    u32 axisCount = 4;
    f32 baseRadius = 0.4f;
    f32 baseHeight = 0.3f;
    f32 segmentLength = 0.8f;
    f32 segmentRadius = 0.12f;
    f32 motorMaxTorque = 400.0f;
    bool useServo = true;
};

struct VerticalLiftSetup
{
    f32 travel = 3.0f;
    f32 platformWidth = 2.0f;
    f32 platformDepth = 2.0f;
    f32 platformThickness = 0.15f;
    f32 motorMaxForce = 0.0f; // 0 = derive from the platform's own mass and gravity
    f32 speed = 1.0f;
};

struct SlidingDoorSetup
{
    f32 width = 1.0f;
    f32 height = 2.2f;
    f32 thickness = 0.05f;
    f32 travel = 1.0f;
    glm::vec3 slideAxis{1.0f, 0.0f, 0.0f};
    f32 motorMaxForce = 300.0f;
    f32 speed = 1.5f;
    bool doubleDoor = false;
};

struct SwingDoorSetup
{
    f32 width = 1.0f;
    f32 height = 2.2f;
    f32 thickness = 0.05f;
    f32 openAngle = 100.0f;
    bool hingeOnLeft = true;
    f32 motorMaxTorque = 60.0f;
};

// Assembles a fully wired physics rig - primitive meshes, RigidBody/Collider
// pairs and the joints between them - in one shot, bypassing the Hierarchy's
// one-at-a-time pending-primitive popup (see RigBuilder.cpp's own note on
// why). Every build method returns the rig's root GameObject, already parented
// under `parent` (nullptr for the scene root) and positioned at the parent's
// origin, or nullptr if mesh upload failed. The caller still owns undo,
// selection and markDirty() around the call - HierarchyPanel's Create menu
// does all three the same way it does for any other Create item.
class RigBuilder
{
public:
    RigBuilder() = delete;

    static GameObject* buildRoboticArm(EditorApplication& app, GameObject* parent,
                                       const RoboticArmSetup& setup);
    static GameObject* buildVerticalLift(EditorApplication& app, GameObject* parent,
                                         const VerticalLiftSetup& setup);
    static GameObject* buildSlidingDoor(EditorApplication& app, GameObject* parent,
                                       const SlidingDoorSetup& setup);
    static GameObject* buildSwingDoor(EditorApplication& app, GameObject* parent,
                                     const SwingDoorSetup& setup);
};

} // namespace Radion

#endif // RADION_EDITOR_RIG_BUILDER_H
