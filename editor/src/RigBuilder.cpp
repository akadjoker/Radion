#include "PCH.h"

#include "RigBuilder.h"

#include "AssetManager.h"
#include "BoxCollider.h"
#include "EditorApplication.h"
#include "GameObject.h"
#include "MeshRenderer.h"
#include "Scene.h"
#include "dynamics/HingeJoint.h"
#include "dynamics/RigidBody.h"
#include "dynamics/SliderJoint.h"

namespace Radion
{

namespace
{

// Reference density for every rig part, matching the one Ragdoll.cpp already
// derives its own part masses from (Jolt's own ConvexShape default, 1000
// kg/m^3) - a rig part is not a ragdoll limb, but the same "uniform, unremarkable
// solid" assumption applies just as well to a robot link or a door leaf.
constexpr f32 kPartDensity = 1000.0f;

Material defaultRigMaterial()
{
    Material material;
    material.flags |= MaterialLit;
    material.params.baseColor = glm::vec4(0.7f, 0.7f, 0.7f, 1.0f);
    material.params.surface.x = 0.6f; // roughness
    material.params.surface.y = 0.2f; // metal
    material.paramsDirty = true;
    return material;
}

GameObject* createPart(EditorApplication& app, const char* name, GameObject* parent,
                       const glm::vec3& localPosition)
{
    GameObject* object = app.scene().createGameObject(name, parent);
    if (object)
        object->setPosition(localPosition);
    return object;
}

void addBoxVisual(GameObject* object, const glm::vec3& size)
{
    MeshHandle mesh = Assets().createBox(size);
    if (!mesh.valid())
        return;
    MeshRenderer* renderer = object->addComponent<MeshRenderer>();
    renderer->setMesh(mesh);
    renderer->setMaterialOverride(0, defaultRigMaterial());
}

void addCylinderVisual(GameObject* object, f32 radius, f32 height)
{
    MeshHandle mesh = Assets().createCylinder(radius, height);
    if (!mesh.valid())
        return;
    MeshRenderer* renderer = object->addComponent<MeshRenderer>();
    renderer->setMesh(mesh);
    renderer->setMaterialOverride(0, defaultRigMaterial());
}

Physics::RigidBody* addBoxBody(GameObject* object, Physics::BodyType type, const glm::vec3& size,
                               const glm::vec3& colliderCenter = glm::vec3(0.0f))
{
    Physics::RigidBody* body = object->addComponent<Physics::RigidBody>();
    body->setBodyType(type);
    if (type == Physics::BodyType::Dynamic)
        body->setMass(glm::max(size.x * size.y * size.z * kPartDensity, 0.01f));
    BoxCollider* collider = object->addComponent<BoxCollider>();
    collider->setSize(size);
    collider->setCenter(colliderCenter);
    return body;
}

// A cylinder mesh has flat ends, but there is no cylinder collider - the
// closest available shape without CapsuleCollider's own rounded caps padding
// the total height past what the mesh actually spans is a box bounding the
// cylinder, so that is what every cylindrical rig part collides with.
Physics::RigidBody* addCylinderBoundsBody(GameObject* object, Physics::BodyType type, f32 radius,
                                          f32 height,
                                          const glm::vec3& colliderCenter = glm::vec3(0.0f))
{
    Physics::RigidBody* body = object->addComponent<Physics::RigidBody>();
    body->setBodyType(type);
    if (type == Physics::BodyType::Dynamic)
    {
        const f32 volume = glm::pi<f32>() * radius * radius * height;
        body->setMass(glm::max(volume * kPartDensity, 0.01f));
    }
    BoxCollider* collider = object->addComponent<BoxCollider>();
    collider->setSize(glm::vec3(radius * 2.0f, height, radius * 2.0f));
    collider->setCenter(colliderCenter);
    return body;
}

Physics::HingeJoint* addHinge(GameObject* owner, GameObject* connectedBody, const glm::vec3& axis,
                              f32 minAngle, f32 maxAngle)
{
    Physics::HingeJoint* hinge = owner->addComponent<Physics::HingeJoint>();
    hinge->setAuthoredAxis(axis);
    hinge->setConnectedBody(connectedBody);
    hinge->setLimits(minAngle, maxAngle);
    return hinge;
}

Physics::SliderJoint* addSlider(GameObject* owner, GameObject* connectedBody,
                                const glm::vec3& axis, f32 minDistance, f32 maxDistance)
{
    Physics::SliderJoint* slider = owner->addComponent<Physics::SliderJoint>();
    slider->setAuthoredAxis(axis);
    slider->setConnectedBody(connectedBody);
    slider->setLimits(minDistance, maxDistance);
    return slider;
}

void buildSlidingDoorLeaf(EditorApplication& app, GameObject* root, GameObject* frame,
                          const SlidingDoorSetup& setup, const glm::vec3& axis, const char* name,
                          f32 restOffset, f32 minTravel, f32 maxTravel, f32 servoTarget)
{
    const glm::vec3 restPosition = glm::vec3(0.0f, setup.height * 0.5f, 0.0f) + axis * restOffset;
    GameObject* leaf = createPart(app, name, root, restPosition);
    if (!leaf)
        return;
    const glm::vec3 leafSize(setup.width, setup.height, setup.thickness);
    addBoxVisual(leaf, leafSize);
    addBoxBody(leaf, Physics::BodyType::Dynamic, leafSize);
    Physics::SliderJoint* slider = addSlider(leaf, frame, axis, minTravel, maxTravel);
    slider->setServo(servoTarget, setup.motorMaxForce, setup.speed);
}

} // namespace

GameObject* RigBuilder::buildRoboticArm(EditorApplication& app, GameObject* parent,
                                        const RoboticArmSetup& setup)
{
    app.recordUndo();

    GameObject* root = createPart(app, "Robotic Arm", parent, app.cursor3D());
    if (!root)
        return nullptr;

    GameObject* base = createPart(app, "Base", root, glm::vec3(0.0f));
    if (base)
    {
        addCylinderVisual(base, setup.baseRadius, setup.baseHeight);
        addCylinderBoundsBody(base, Physics::BodyType::Static, setup.baseRadius, setup.baseHeight,
                              glm::vec3(0.0f, setup.baseHeight * 0.5f, 0.0f));
    }

    const u32 axisCount = glm::max(setup.axisCount, 1u);
    GameObject* previous = base;
    for (u32 i = 0; i < axisCount; ++i)
    {
        const std::string name = "Segment " + std::to_string(i + 1);
        const glm::vec3 localPosition =
            (i == 0) ? glm::vec3(0.0f, setup.baseHeight, 0.0f)
                     : glm::vec3(0.0f, setup.segmentLength, 0.0f);
        GameObject* segment = createPart(app, name.c_str(), previous, localPosition);
        if (!segment)
            break;

        addCylinderVisual(segment, setup.segmentRadius, setup.segmentLength);
        addCylinderBoundsBody(segment, Physics::BodyType::Dynamic, setup.segmentRadius,
                              setup.segmentLength,
                              glm::vec3(0.0f, setup.segmentLength * 0.5f, 0.0f));

        // Axis 0 is the base's own yaw, spinning everything above it around
        // world up; every axis after that is a horizontal pitch perpendicular
        // to the segment it sits on, which is what turns a stack of vertical
        // links into an arm that actually reaches somewhere instead of a
        // corkscrew that only ever spins in place.
        const glm::vec3 axis = (i == 0) ? glm::vec3(0.0f, 1.0f, 0.0f) : glm::vec3(1.0f, 0.0f, 0.0f);
        const f32 minAngle = (i == 0) ? glm::radians(-170.0f) : glm::radians(-100.0f);
        const f32 maxAngle = (i == 0) ? glm::radians(170.0f) : glm::radians(100.0f);
        Physics::HingeJoint* hinge = addHinge(segment, previous, axis, minAngle, maxAngle);
        if (setup.useServo)
            hinge->setServo(0.0f, setup.motorMaxTorque, glm::radians(90.0f));
        else
            hinge->setMotor(0.0f, setup.motorMaxTorque);

        previous = segment;
    }

    app.scene().update(0.0f);
    app.selection().select(root->id());
    app.markDirty();
    return root;
}

GameObject* RigBuilder::buildVerticalLift(EditorApplication& app, GameObject* parent,
                                          const VerticalLiftSetup& setup)
{
    app.recordUndo();

    GameObject* root = createPart(app, "Vertical Lift", parent, app.cursor3D());
    if (!root)
        return nullptr;

    const f32 frameThickness = 0.1f;
    GameObject* frame = createPart(app, "Frame", root,
                                   glm::vec3(0.0f, frameThickness * 0.5f, 0.0f));
    if (frame)
    {
        const glm::vec3 frameSize(setup.platformWidth, frameThickness, setup.platformDepth);
        addBoxVisual(frame, frameSize);
        addBoxBody(frame, Physics::BodyType::Static, frameSize);
    }

    GameObject* platform = createPart(
        app, "Lift Platform", frame,
        glm::vec3(0.0f, frameThickness * 0.5f + setup.platformThickness * 0.5f, 0.0f));
    if (platform)
    {
        const glm::vec3 platformSize(setup.platformWidth, setup.platformThickness,
                                     setup.platformDepth);
        addBoxVisual(platform, platformSize);
        Physics::RigidBody* body = addBoxBody(platform, Physics::BodyType::Dynamic, platformSize);

        // A servo that cannot out-push its own platform's weight never
        // leaves the ground - the default has to clear mass * gravity with
        // room to spare, not just match it, or the lift stalls the instant
        // friction or a rider's weight adds any load at all.
        f32 maxForce = setup.motorMaxForce;
        if (maxForce <= 0.0f)
            maxForce = body->mass() * glm::abs(app.scene().gravity().y) * 3.0f;

        Physics::SliderJoint* slider =
            addSlider(platform, frame, glm::vec3(0.0f, 1.0f, 0.0f), 0.0f, setup.travel);
        slider->setServo(0.0f, maxForce, setup.speed);
    }

    app.scene().update(0.0f);
    app.selection().select(root->id());
    app.markDirty();
    return root;
}

GameObject* RigBuilder::buildSlidingDoor(EditorApplication& app, GameObject* parent,
                                        const SlidingDoorSetup& setup)
{
    app.recordUndo();

    GameObject* root = createPart(app, "Sliding Door", parent, app.cursor3D());
    if (!root)
        return nullptr;

    const glm::vec3 axis = glm::length(setup.slideAxis) > 1.0e-6f
                               ? glm::normalize(setup.slideAxis)
                               : glm::vec3(1.0f, 0.0f, 0.0f);

    const f32 frameThickness = setup.thickness * 2.0f;
    const f32 trackWidth = setup.width + setup.travel + setup.thickness;
    GameObject* frame = createPart(app, "Frame", root,
                                   glm::vec3(0.0f, setup.height + frameThickness * 0.5f, 0.0f));
    if (frame)
    {
        const glm::vec3 frameSize = axis.x != 0.0f
                                        ? glm::vec3(trackWidth, frameThickness, frameThickness)
                                        : glm::vec3(frameThickness, frameThickness, trackWidth);
        addBoxVisual(frame, frameSize);
        addBoxBody(frame, Physics::BodyType::Static, frameSize);
    }

    if (setup.doubleDoor)
    {
        buildSlidingDoorLeaf(app, root, frame, setup, axis, "Door Left", -setup.width * 0.5f,
                            -setup.travel, 0.0f, -setup.travel * 0.5f);
        buildSlidingDoorLeaf(app, root, frame, setup, axis, "Door Right", setup.width * 0.5f, 0.0f,
                            setup.travel, setup.travel * 0.5f);
    }
    else
    {
        buildSlidingDoorLeaf(app, root, frame, setup, axis, "Door", 0.0f, 0.0f, setup.travel,
                            setup.travel);
    }

    app.scene().update(0.0f);
    app.selection().select(root->id());
    app.markDirty();
    return root;
}

GameObject* RigBuilder::buildSwingDoor(EditorApplication& app, GameObject* parent,
                                      const SwingDoorSetup& setup)
{
    app.recordUndo();

    GameObject* root = createPart(app, "Swing Door", parent, app.cursor3D());
    if (!root)
        return nullptr;

    const f32 hingeSign = setup.hingeOnLeft ? 1.0f : -1.0f;
    const f32 hingeEdgeX = -hingeSign * setup.width * 0.5f;

    const f32 frameThickness = setup.thickness * 3.0f;
    GameObject* frame = createPart(app, "Frame", root,
                                   glm::vec3(hingeEdgeX, setup.height * 0.5f, 0.0f));
    if (frame)
    {
        const glm::vec3 frameSize(frameThickness, setup.height, frameThickness);
        addBoxVisual(frame, frameSize);
        addBoxBody(frame, Physics::BodyType::Static, frameSize);
    }

    // The leaf's own origin has to sit on the hinge edge, not the door's
    // centre: HingeJoint::rebuild() always anchors at owner()->globalPosition(),
    // and a door hinged at its middle is a turnstile, not a door. The visual
    // box (its mesh centred the way every primitive box is) is offset into a
    // child object instead, so the swappable mesh sits where the door
    // actually looks right while the physics body stays pinned to the edge.
    GameObject* leaf = createPart(app, "Door", root,
                                  glm::vec3(hingeEdgeX, setup.height * 0.5f, 0.0f));
    if (leaf)
    {
        const glm::vec3 leafSize(setup.width, setup.height, setup.thickness);
        const glm::vec3 colliderCenter(-hingeEdgeX, 0.0f, 0.0f);
        addBoxBody(leaf, Physics::BodyType::Dynamic, leafSize, colliderCenter);

        GameObject* mesh = createPart(app, "Door Mesh", leaf, colliderCenter);
        if (mesh)
            addBoxVisual(mesh, leafSize);

        const f32 minAngle = setup.hingeOnLeft ? 0.0f : -glm::radians(setup.openAngle);
        const f32 maxAngle = setup.hingeOnLeft ? glm::radians(setup.openAngle) : 0.0f;
        Physics::HingeJoint* hinge =
            addHinge(leaf, frame, glm::vec3(0.0f, 1.0f, 0.0f), minAngle, maxAngle);
        hinge->setMotor(0.0f, setup.motorMaxTorque);
    }

    app.scene().update(0.0f);
    app.selection().select(root->id());
    app.markDirty();
    return root;
}

} // namespace Radion
