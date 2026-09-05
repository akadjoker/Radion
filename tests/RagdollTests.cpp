// RagdollTests.cpp - Radion::Physics::Ragdoll against a synthetic humanoid
// Skeleton and a bare Scene: build(), activate(), a couple hundred steps
// against a static ground plane, and writePose() every step, the way a real
// death animation drives it. No GameObject/RagdollComponent wrapper - the
// Physics::Ragdoll this exercises takes only a Skeleton and a Scene.

#include "PCH.h"

#include "Scene.h"
#include "Skeleton.h"
#include "character/Ragdoll.h"
#include "collision/CollisionShape.h"
#include "collision/Narrowphase.h"
#include "dynamics/HingeJoint.h"
#include "dynamics/PointJoint.h"
#include "dynamics/RigidBody.h"

#include <cstdio>
#include <cstring>
#include <limits>

using namespace Radion;
using namespace Radion::Physics;

namespace
{

int gFailures = 0;

void check(bool condition, const char* expression, int line)
{
    if (condition)
        return;
    std::fprintf(stderr, "RagdollTests:%d: failed: %s\n", line, expression);
    ++gFailures;
}

#define CHECK(expression) check((expression), #expression, __LINE__)

bool finiteVec(const glm::vec3& v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

// A standing T-pose biped, one bone per Ragdoll::build() suffix it searches
// for (findBoneBySuffix()/findBoneAnyOf() in Ragdoll.cpp) - Hips at the
// root, Spine2/Neck/Head up the spine, LeftArm/LeftForeArm/LeftHand and its
// mirror out each shoulder, LeftUpLeg/LeftLeg/LeftFoot and its mirror down
// each hip. Every offset is expressed in the parent's own local frame, same
// as Skeleton::addBone()'s bindLocal everywhere else in tests/.
void buildHumanoidSkeleton(Skeleton& skeleton)
{
    const auto local = [](const glm::vec3& offset)
    {
        return glm::translate(glm::mat4(1.0f), offset);
    };
    const auto add = [&](const char* name, s32 parent, const glm::vec3& offset)
    {
        const glm::mat4 bindLocal = local(offset);
        CHECK(skeleton.addBone(name, parent, bindLocal, glm::inverse(bindLocal)));
    };

    add("Hips", -1, glm::vec3(0.0f, 1.0f, 0.0f));
    add("Spine2", 0, glm::vec3(0.0f, 0.3f, 0.0f));
    add("Neck", 1, glm::vec3(0.0f, 0.2f, 0.0f));
    add("Head", 2, glm::vec3(0.0f, 0.1f, 0.0f));

    add("LeftArm", 1, glm::vec3(0.2f, 0.15f, 0.0f));
    add("LeftForeArm", 4, glm::vec3(0.25f, 0.0f, 0.0f));
    add("LeftHand", 5, glm::vec3(0.25f, 0.0f, 0.0f));

    add("RightArm", 1, glm::vec3(-0.2f, 0.15f, 0.0f));
    add("RightForeArm", 7, glm::vec3(-0.25f, 0.0f, 0.0f));
    add("RightHand", 8, glm::vec3(-0.25f, 0.0f, 0.0f));

    add("LeftUpLeg", 0, glm::vec3(0.1f, -0.05f, 0.0f));
    add("LeftLeg", 10, glm::vec3(0.0f, -0.45f, 0.0f));
    add("LeftFoot", 11, glm::vec3(0.0f, -0.45f, 0.0f));

    add("RightUpLeg", 0, glm::vec3(-0.1f, -0.05f, 0.0f));
    add("RightLeg", 13, glm::vec3(0.0f, -0.45f, 0.0f));
    add("RightFoot", 14, glm::vec3(0.0f, -0.45f, 0.0f));

    CHECK(skeleton.finalize());
}

// The magnitude of the fastest-spinning resolved part right now - what a
// ragdoll settling looks like from the outside: this number has to trend
// down, never up, across the simulation.
f32 maxAngularSpeed(Ragdoll& ragdoll)
{
    f32 worst = 0.0f;
    for (u32 i = 0; i < static_cast<u32>(RagdollPart::Count); ++i)
    {
        const RagdollPart part = static_cast<RagdollPart>(i);
        if (!ragdoll.resolved(part))
            continue;
        worst = glm::max(worst, glm::length(ragdoll.body(part)->angularVelocity()));
    }
    return worst;
}

// 1. A ragdoll built from a synthetic humanoid skeleton, activated and
// dropped onto a static ground plane for ~200 steps, must settle rather than
// explode: every part stays finite and within a sane bounding volume around
// the drop point, and the worst angular speed in the back half of the run is
// no worse than in the front half - a solver-instability regression (a
// mis-tuned joint, an uninitialized inertia tensor, a bad limit) shows up
// here as growing rotation instead of decaying rotation, with no editor
// needed to see it.
void testRagdollFallsAndSettlesWithoutExploding()
{
    Skeleton skeleton;
    buildHumanoidSkeleton(skeleton);

    Ragdoll ragdoll;
    CHECK(ragdoll.build(skeleton));
    CHECK(ragdoll.valid());
    CHECK(ragdoll.resolvedCount() == static_cast<u32>(RagdollPart::Count));

    std::vector<LocalPose> localPose;
    std::vector<glm::mat4> globalPose;
    std::vector<glm::mat4> palette;
    skeleton.bindPose(localPose);
    skeleton.evaluate(localPose, globalPose, palette);

    Scene scene;
    BoxShape groundShape(glm::vec3(20.0f, 0.5f, 20.0f));
    RigidBody ground;
    ground.setBodyType(BodyType::Static);
    ground.setPosition(glm::vec3(0.0f, -0.5f, 0.0f));
    ground.setShape(&groundShape);
    scene.addBody(ground);

    const glm::mat4 ownerWorld(1.0f);
    ragdoll.activate(scene, globalPose, localPose, ownerWorld);
    CHECK(ragdoll.active());

    constexpr u32 kSteps = 200;
    f32 peakFirstHalf = 0.0f;
    f32 peakSecondHalf = 0.0f;
    bool everyPartFinite = true;
    bool everyPartBounded = true;

    for (u32 step = 0; step < kSteps; ++step)
    {
        scene.stepPhysics(1.0f / 60.0f);

        std::vector<LocalPose> writtenPose = localPose;
        ragdoll.writePose(writtenPose);
        for (const LocalPose& pose : writtenPose)
        {
            everyPartFinite = everyPartFinite && finiteVec(pose.position) &&
                              std::isfinite(pose.rotation.w) && std::isfinite(pose.rotation.x) &&
                              std::isfinite(pose.rotation.y) && std::isfinite(pose.rotation.z);
        }

        for (u32 i = 0; i < static_cast<u32>(RagdollPart::Count); ++i)
        {
            const RagdollPart part = static_cast<RagdollPart>(i);
            if (!ragdoll.resolved(part))
                continue;
            const RigidBody* body = ragdoll.body(part);
            everyPartFinite = everyPartFinite && finiteVec(body->position()) &&
                              finiteVec(body->angularVelocity()) && finiteVec(body->velocity());
            // A biped roughly two metres tall, dropped from its own bind
            // pose: nothing legitimate ever ends up ten metres from where it
            // started, ragdoll or not.
            everyPartBounded = everyPartBounded && glm::length(body->position()) < 10.0f;
        }

        const f32 speed = maxAngularSpeed(ragdoll);
        if (step < kSteps / 2)
            peakFirstHalf = glm::max(peakFirstHalf, speed);
        else
            peakSecondHalf = glm::max(peakSecondHalf, speed);
    }

    CHECK(everyPartFinite);
    CHECK(everyPartBounded);
    // Decays, not grows: the back half of the run never spins faster than
    // the front half did.
    CHECK(peakSecondHalf <= peakFirstHalf + 0.01f);

    ragdoll.deactivate();
    CHECK(!ragdoll.active());
}

// 2. assignBone() reassigning a part's bone so its parentPart ends up with a
// HIGHER RagdollPart enum index than the part itself - Head (index 1)
// parented under LeftUpperArm (index 2) - is exactly the topology
// AUDITORIA_FISICA.md's bug #2 describes: writePose() walking mParts in enum
// order would read LeftUpperArm's model matrix before writing it. Regression
// for the mWriteOrder fix in resolveHierarchy(): every written pose stays
// finite across the run, never the uninitialized glm::mat4 the bug used to
// produce.
void testWritePoseSurvivesNonAnatomicalParentOrdering()
{
    Skeleton skeleton;
    buildHumanoidSkeleton(skeleton);

    Ragdoll ragdoll;
    CHECK(ragdoll.build(skeleton));
    CHECK(ragdoll.valid());

    const s32 headBone = skeleton.findBone("Head");
    const s32 leftUpperArmBone = skeleton.findBone("LeftArm");
    CHECK(headBone >= 0 && leftUpperArmBone >= 0);

    // Head's own bone has no real ancestry under LeftArm in this skeleton, so
    // setParentOverride() (which insists on genuine ancestry) cannot be used
    // to build this topology - assignBone() has no such restriction, and the
    // bone picker in the inspector is exactly this call. Reassigning Head's
    // bone to LeftForeArm's (a descendant of LeftArm) gives Head a real
    // ancestor at LeftUpperArm (index 2), a higher enum index than Head's
    // own (index 1) - the non-anatomical ordering the bug needed.
    const s32 leftForeArmBone = skeleton.findBone("LeftForeArm");
    CHECK(leftForeArmBone >= 0);
    ragdoll.assignBone(skeleton, RagdollPart::Head, leftForeArmBone);
    CHECK(ragdoll.resolved(RagdollPart::Head));
    CHECK(ragdoll.parentOf(RagdollPart::Head) == RagdollPart::LeftUpperArm);

    std::vector<LocalPose> localPose;
    std::vector<glm::mat4> globalPose;
    std::vector<glm::mat4> palette;
    skeleton.bindPose(localPose);
    skeleton.evaluate(localPose, globalPose, palette);

    Scene scene;
    ragdoll.activate(scene, globalPose, localPose, glm::mat4(1.0f));
    CHECK(ragdoll.active());

    for (u32 step = 0; step < 30; ++step)
    {
        scene.stepPhysics(1.0f / 60.0f);
        std::vector<LocalPose> writtenPose = localPose;
        ragdoll.writePose(writtenPose);
        for (const LocalPose& pose : writtenPose)
        {
            CHECK(finiteVec(pose.position));
            CHECK(std::isfinite(pose.rotation.w) && std::isfinite(pose.rotation.x) &&
                 std::isfinite(pose.rotation.y) && std::isfinite(pose.rotation.z));
        }
    }

    ragdoll.deactivate();
}

// 3. A ragdoll's ten parts are joined only by joints, never by touching one
// another, so propagateSleep() has to union them through mJoints the same
// way it unions bodies through mContacts - otherwise every part is its own
// island, each sleeps alone the moment its own motion dips, and is woken
// again next step by a still-moving neighbour pulling on the joint it never
// joined into an island. That is the tremor this regresses: dropped on a
// static ground plane and run long enough to settle, every resolved part
// must end up asleep, and once asleep must stay asleep the rest of the run.
void testRagdollFallsAsleepAsOneIsland()
{
    Skeleton skeleton;
    buildHumanoidSkeleton(skeleton);

    Ragdoll ragdoll;
    CHECK(ragdoll.build(skeleton));
    CHECK(ragdoll.valid());

    std::vector<LocalPose> localPose;
    std::vector<glm::mat4> globalPose;
    std::vector<glm::mat4> palette;
    skeleton.bindPose(localPose);
    skeleton.evaluate(localPose, globalPose, palette);

    Scene scene;
    BoxShape groundShape(glm::vec3(20.0f, 0.5f, 20.0f));
    RigidBody ground;
    ground.setBodyType(BodyType::Static);
    ground.setPosition(glm::vec3(0.0f, -0.5f, 0.0f));
    ground.setShape(&groundShape);
    scene.addBody(ground);

    const glm::mat4 ownerWorld(1.0f);
    ragdoll.activate(scene, globalPose, localPose, ownerWorld);
    CHECK(ragdoll.active());

    const auto allPartsAsleep = [&]()
    {
        for (u32 i = 0; i < static_cast<u32>(RagdollPart::Count); ++i)
        {
            const RagdollPart part = static_cast<RagdollPart>(i);
            if (!ragdoll.resolved(part))
                continue;
            if (ragdoll.body(part)->awake())
                return false;
        }
        return true;
    };

    // The fully extended T-pose takes longer to settle than a natural pose:
    // give the whole joint island enough time to cross the sleep threshold.
    constexpr u32 kSteps = 1200;
    bool everAsleep = false;
    bool staysAsleepOnceReached = true;
    for (u32 step = 0; step < kSteps; ++step)
    {
        scene.stepPhysics(1.0f / 60.0f);
        const bool asleep = allPartsAsleep();
        if (asleep)
            everAsleep = true;
        else if (everAsleep)
            // Woken back up after every part had gone quiet: exactly the
            // per-body sleep/joint-tug tremor this test exists to catch.
            staysAsleepOnceReached = false;
    }

    CHECK(everAsleep);
    CHECK(staysAsleepOnceReached);

    ragdoll.deactivate();
    CHECK(!ragdoll.active());
}

// Port of ragdoll_character/main.cpp:80-90 (rotationBetween) - aligns a
// capsule's local +Y with a world segment direction, exactly as the demo's
// configureLimb/configureTorso build each part's orientation.
glm::quat rotationBetween(const glm::vec3& from, const glm::vec3& to)
{
    const f32 cosine = glm::clamp(glm::dot(from, to), -1.0f, 1.0f);
    if (cosine > 0.9999f)
        return glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
    if (cosine < -0.9999f)
        return glm::angleAxis(glm::pi<f32>(), glm::vec3(1.0f, 0.0f, 0.0f));
    const glm::vec3 axis = glm::cross(from, to);
    const f32 scale = std::sqrt((1.0f + cosine) * 2.0f);
    return glm::normalize(glm::quat(scale * 0.5f, axis / scale));
}

// Port of ragdoll_character/main.cpp:110-118 (hingeAxisFromSegments).
glm::vec3 hingeAxisFromSegments(const glm::vec3& upperDirection, const glm::vec3& lowerDirection,
                                const glm::vec3& fallback)
{
    const glm::vec3 axis = glm::cross(upperDirection, lowerDirection);
    const f32 length = glm::length(axis);
    if (length < 1.0e-4f)
        return glm::normalize(fallback);
    return axis / length;
}

// 4. DIAGNOSTIC, not a regression test yet: reproduces ragdoll_character/
// main.cpp:568-825 as closely as possible OUTSIDE the Ragdoll class - same
// masses (main.cpp:734-763, constants, not anatomical), same shapes
// (main.cpp:247-259's RagdollShapes defaults, resized by configureLimb/
// configureTorso exactly as there), same joint topology (PointJoint at
// neck/shoulders/hips with no limits at all, main.cpp:768-782; HingeJoint
// only at elbows/knees with [0,2.4]/[-2.4,0], main.cpp:790-825), same
// world.setFixedStep(1/120) (main.cpp:534) and solver 16/6 (main.cpp:536-537).
// If this settles where today's Ragdoll-built topology does not, something
// besides the joint kind regressed; if it does NOT settle either, the
// regression is deeper than the joints (contacts, integration) and every
// difference from here has to be added back one at a time.
void diagnosticReproduceOldRagdollDemo(u32 kSteps, u32 stride)
{
    Scene scene;
    scene.setFixedStep(1.0f / 120.0f);
    ContactSolverSettings settings = scene.solverSettings();
    settings.velocityIterations = 16;
    settings.positionIterations = 6;
    scene.setSolverSettings(settings);

    BoxShape groundShape(glm::vec3(25.0f, 0.5f, 25.0f));
    RigidBody ground;
    ground.setBodyType(BodyType::Static);
    ground.setPosition(glm::vec3(0.0f, -0.5f, 0.0f));
    ground.setShape(&groundShape);
    scene.addBody(ground);

    // Bind-pose bone world positions, matching buildHumanoidSkeleton()'s
    // offsets exactly (Hips at y=1, standing T-pose).
    const glm::vec3 hips(0.0f, 1.0f, 0.0f);
    const glm::vec3 spine2 = hips + glm::vec3(0.0f, 0.3f, 0.0f);
    const glm::vec3 neck = spine2 + glm::vec3(0.0f, 0.2f, 0.0f);
    const glm::vec3 head = neck + glm::vec3(0.0f, 0.1f, 0.0f);
    const glm::vec3 leftArm = spine2 + glm::vec3(0.2f, 0.15f, 0.0f);
    const glm::vec3 leftForeArm = leftArm + glm::vec3(0.25f, 0.0f, 0.0f);
    const glm::vec3 leftHand = leftForeArm + glm::vec3(0.25f, 0.0f, 0.0f);
    const glm::vec3 rightArm = spine2 + glm::vec3(-0.2f, 0.15f, 0.0f);
    const glm::vec3 rightForeArm = rightArm + glm::vec3(-0.25f, 0.0f, 0.0f);
    const glm::vec3 rightHand = rightForeArm + glm::vec3(-0.25f, 0.0f, 0.0f);
    const glm::vec3 leftUpLeg = hips + glm::vec3(0.1f, -0.05f, 0.0f);
    const glm::vec3 leftLeg = leftUpLeg + glm::vec3(0.0f, -0.45f, 0.0f);
    const glm::vec3 leftFoot = leftLeg + glm::vec3(0.0f, -0.45f, 0.0f);
    const glm::vec3 rightUpLeg = hips + glm::vec3(-0.1f, -0.05f, 0.0f);
    const glm::vec3 rightLeg = rightUpLeg + glm::vec3(0.0f, -0.45f, 0.0f);
    const glm::vec3 rightFoot = rightLeg + glm::vec3(0.0f, -0.45f, 0.0f);

    RigidBody torso, headBody, leftArmUpper, leftArmLower, rightArmUpper, rightArmLower;
    RigidBody leftLegUpper, leftLegLower, rightLegUpper, rightLegLower;

    BoxShape torsoShape(glm::vec3(0.0f));
    SphereShape headShape(0.12f);
    CapsuleShape leftArmUpperShape(0.0f, 0.0f), leftArmLowerShape(0.0f, 0.0f);
    CapsuleShape rightArmUpperShape(0.0f, 0.0f), rightArmLowerShape(0.0f, 0.0f);
    CapsuleShape leftLegUpperShape(0.0f, 0.0f), leftLegLowerShape(0.0f, 0.0f);
    CapsuleShape rightLegUpperShape(0.0f, 0.0f), rightLegLowerShape(0.0f, 0.0f);

    // Port of configureTorso (main.cpp:663-694): halfExtents(0.18, max(len*0.5,0.10), 0.12).
    {
        const glm::vec3 segment = neck - hips;
        const f32 length = glm::length(segment);
        const glm::vec3 axis = length > 1.0e-5f ? segment / length : glm::vec3(0.0f, 1.0f, 0.0f);
        const glm::vec3 halfExtents(0.18f, glm::max(length * 0.5f, 0.10f), 0.12f);
        torsoShape = BoxShape(halfExtents);
        torso.setBodyType(BodyType::Dynamic);
        torso.setMass(20.0f);
        torso.setInertiaTensor(torsoShape.inertia(20.0f));
        torso.setPosition((hips + neck) * 0.5f);
        torso.setOrientation(rotationBetween(glm::vec3(0.0f, 1.0f, 0.0f), axis));
        torso.setDamping(0.999f, 0.995f);
        torso.calculateDerivedData();
        torso.setAwake(true);
        torso.setShape(&torsoShape);
        torso.setFriction(0.7f);
        torso.setRestitution(0.05f);
        scene.addBody(torso);
    }
    // Port of configureHead (main.cpp:696-711): sphere radius fixed at the
    // RagdollShapes default (main.cpp:250), never resized.
    {
        headBody.setBodyType(BodyType::Dynamic);
        headBody.setMass(4.0f);
        headBody.setInertiaTensor(headShape.inertia(4.0f));
        headBody.setPosition(head);
        headBody.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        headBody.setDamping(0.999f, 0.995f);
        headBody.calculateDerivedData();
        headBody.setAwake(true);
        headBody.setShape(&headShape);
        headBody.setFriction(0.7f);
        headBody.setRestitution(0.05f);
        scene.addBody(headBody);
    }

    // Port of configureLimb (main.cpp:630-661): halfHeight = max(len*0.5-radius, 0.03).
    const auto configureLimb = [&](RigidBody& body, CapsuleShape& shape, f32 radius, f32 mass,
                                   const glm::vec3& from, const glm::vec3& to)
    {
        const glm::vec3 segment = to - from;
        const f32 length = glm::length(segment);
        const glm::vec3 axis =
            length > 1.0e-5f ? segment / length : glm::vec3(0.0f, -1.0f, 0.0f);
        const f32 halfHeight = glm::max(length * 0.5f - radius, 0.03f);
        shape = CapsuleShape(radius, halfHeight);
        body.setBodyType(BodyType::Dynamic);
        body.setMass(mass);
        body.setInertiaTensor(shape.inertia(mass));
        body.setPosition((from + to) * 0.5f);
        body.setOrientation(rotationBetween(glm::vec3(0.0f, 1.0f, 0.0f), axis));
        body.setDamping(0.999f, 0.995f);
        body.calculateDerivedData();
        body.setAwake(true);
        body.setShape(&shape);
        body.setFriction(0.7f);
        body.setRestitution(0.05f);
        scene.addBody(body);
    };

    configureLimb(leftArmUpper, leftArmUpperShape, 0.06f, 2.5f, leftArm, leftForeArm);
    configureLimb(leftArmLower, leftArmLowerShape, 0.05f, 1.5f, leftForeArm, leftHand);
    configureLimb(rightArmUpper, rightArmUpperShape, 0.06f, 2.5f, rightArm, rightForeArm);
    configureLimb(rightArmLower, rightArmLowerShape, 0.05f, 1.5f, rightForeArm, rightHand);
    configureLimb(leftLegUpper, leftLegUpperShape, 0.07f, 6.0f, leftUpLeg, leftLeg);
    configureLimb(leftLegLower, leftLegLowerShape, 0.06f, 3.0f, leftLeg, leftFoot);
    configureLimb(rightLegUpper, rightLegUpperShape, 0.07f, 6.0f, rightUpLeg, rightLeg);
    configureLimb(rightLegLower, rightLegLowerShape, 0.06f, 3.0f, rightLeg, rightFoot);

    // Port of main.cpp:768-782: PointJoint, no limits at all, at neck/both
    // shoulders/both hips.
    std::deque<PointJoint> pointJoints;
    pointJoints.emplace_back(torso, headBody, neck);
    scene.addJoint(&pointJoints.back());
    pointJoints.emplace_back(torso, leftArmUpper, leftArm);
    scene.addJoint(&pointJoints.back());
    pointJoints.emplace_back(torso, rightArmUpper, rightArm);
    scene.addJoint(&pointJoints.back());
    pointJoints.emplace_back(torso, leftLegUpper, leftUpLeg);
    scene.addJoint(&pointJoints.back());
    pointJoints.emplace_back(torso, rightLegUpper, rightUpLeg);
    scene.addJoint(&pointJoints.back());

    // Port of main.cpp:784-825: HingeJoint only at elbows/knees.
    const glm::vec3 lateral = torso.directionToWorld(glm::vec3(1.0f, 0.0f, 0.0f));
    std::deque<HingeJoint> hingeJoints;

    const glm::vec3 leftUpperArmDir = glm::normalize(leftForeArm - leftArm);
    const glm::vec3 leftLowerArmDir = glm::normalize(leftHand - leftForeArm);
    hingeJoints.emplace_back(leftArmUpper, leftArmLower, leftForeArm,
                             hingeAxisFromSegments(leftUpperArmDir, leftLowerArmDir, lateral));
    hingeJoints.back().setLimits(0.0f, 2.4f);
    scene.addJoint(&hingeJoints.back());

    const glm::vec3 rightUpperArmDir = glm::normalize(rightForeArm - rightArm);
    const glm::vec3 rightLowerArmDir = glm::normalize(rightHand - rightForeArm);
    hingeJoints.emplace_back(rightArmUpper, rightArmLower, rightForeArm,
                             hingeAxisFromSegments(rightUpperArmDir, rightLowerArmDir, lateral));
    hingeJoints.back().setLimits(0.0f, 2.4f);
    scene.addJoint(&hingeJoints.back());

    const glm::vec3 leftThighDir = glm::normalize(leftLeg - leftUpLeg);
    const glm::vec3 leftShinDir = glm::normalize(leftFoot - leftLeg);
    hingeJoints.emplace_back(leftLegUpper, leftLegLower, leftLeg,
                             hingeAxisFromSegments(leftThighDir, leftShinDir, lateral));
    hingeJoints.back().setLimits(-2.4f, 0.0f);
    scene.addJoint(&hingeJoints.back());

    const glm::vec3 rightThighDir = glm::normalize(rightLeg - rightUpLeg);
    const glm::vec3 rightShinDir = glm::normalize(rightFoot - rightLeg);
    hingeJoints.emplace_back(rightLegUpper, rightLegLower, rightLeg,
                             hingeAxisFromSegments(rightThighDir, rightShinDir, lateral));
    hingeJoints.back().setLimits(-2.4f, 0.0f);
    scene.addJoint(&hingeJoints.back());

    RigidBody* allParts[] = {&torso,        &headBody,      &leftArmUpper,  &leftArmLower,
                            &rightArmUpper, &rightArmLower, &leftLegUpper,  &leftLegLower,
                            &rightLegUpper, &rightLegLower};

    const auto totalKE = [&]()
    {
        f32 total = 0.0f;
        for (RigidBody* body : allParts)
        {
            const f32 linear = 0.5f * body->mass() * glm::dot(body->velocity(), body->velocity());
            const glm::mat3 rotation = glm::mat3_cast(body->orientation());
            const glm::mat3 worldInertia =
                rotation * body->inertiaTensor() * glm::transpose(rotation);
            const glm::vec3 w = body->angularVelocity();
            total += linear + 0.5f * glm::dot(w, worldInertia * w);
        }
        return total;
    };
    const auto allAsleep = [&]()
    {
        for (RigidBody* body : allParts)
            if (body->awake())
                return false;
        return true;
    };

    std::fprintf(stderr, "-- old-demo-faithful reproduction (16/6, 1/120, PointJoint, old masses/shapes) --\n");
    bool everAsleep = false;
    bool staysAsleepOnceReached = true;
    for (u32 step = 0; step < kSteps; ++step)
    {
        scene.stepPhysics(1.0f / 120.0f);
        const bool asleep = allAsleep();
        if (asleep)
            everAsleep = true;
        else if (everAsleep)
            staysAsleepOnceReached = false;
        if (step % stride == 0 || step == kSteps - 1)
            std::fprintf(stderr, "  step=%5u KE=%12.6f asleep=%d\n", step, totalKE(), asleep ? 1 : 0);
        if (step >= 1080 && step <= 1260)
        {
            const char* names[] = {"torso",   "head",       "lArmU", "lArmL", "rArmU",
                                   "rArmL",   "lLegU",      "lLegL", "rLegU", "rLegL"};
            for (u32 i = 0; i < 10; ++i)
            {
                RigidBody* body = allParts[i];
                if (!body->awake() && glm::length(body->angularVelocity()) < 1.0e-6f &&
                    glm::length(body->velocity()) < 1.0e-6f)
                    continue;
                std::fprintf(stderr,
                             "    step=%5u part=%-6s awake=%d v=(%.4f %.4f %.4f) w=(%.4f %.4f %.4f)\n",
                             step, names[i], body->awake() ? 1 : 0, body->velocity().x,
                             body->velocity().y, body->velocity().z, body->angularVelocity().x,
                             body->angularVelocity().y, body->angularVelocity().z);
            }
        }
    }
    std::fprintf(stderr, "  everAsleep=%d staysAsleepOnceReached=%d\n", everAsleep ? 1 : 0,
                 staysAsleepOnceReached ? 1 : 0);

    for (PointJoint& joint : pointJoints)
        scene.removeJoint(&joint);
    for (HingeJoint& joint : hingeJoints)
        scene.removeJoint(&joint);
}

// Rotates the shoulder/hip bones' LOCAL pose so the arms swing down against
// the torso and the legs pull together - a plausible mid-animation Idle
// pose, as opposed to the T-pose bind pose where limbs stick straight out.
// Reference: this is exactly the shape becomeRagdoll() catches a real demo
// character in (ragdoll_character/main.cpp:732, "kills the animation on the
// spot ... in the exact pose it was caught in").
void forgeAnimatedStandingPose(Skeleton& skeleton, std::vector<LocalPose>& pose)
{
    const auto rotateLocal = [&](const char* boneName, const glm::quat& extra)
    {
        const s32 index = skeleton.findBone(boneName);
        if (index < 0)
            return;
        pose[static_cast<usize>(index)].rotation =
            glm::normalize(pose[static_cast<usize>(index)].rotation * extra);
    };

    // Arms: swing down from the T-pose's straight-out +-X so they end up
    // roughly alongside the torso, elbows slightly bent (not collinear).
    rotateLocal("LeftArm", glm::angleAxis(glm::radians(80.0f), glm::vec3(0.0f, 0.0f, 1.0f)));
    rotateLocal("LeftForeArm", glm::angleAxis(glm::radians(20.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
    rotateLocal("RightArm", glm::angleAxis(glm::radians(-80.0f), glm::vec3(0.0f, 0.0f, 1.0f)));
    rotateLocal("RightForeArm", glm::angleAxis(glm::radians(-20.0f), glm::vec3(0.0f, 1.0f, 0.0f)));

    // Legs: pull both thighs toward the midline, knees slightly bent.
    rotateLocal("LeftUpLeg", glm::angleAxis(glm::radians(-8.0f), glm::vec3(0.0f, 0.0f, 1.0f)));
    rotateLocal("LeftLeg", glm::angleAxis(glm::radians(10.0f), glm::vec3(1.0f, 0.0f, 0.0f)));
    rotateLocal("RightUpLeg", glm::angleAxis(glm::radians(8.0f), glm::vec3(0.0f, 0.0f, 1.0f)));
    rotateLocal("RightLeg", glm::angleAxis(glm::radians(10.0f), glm::vec3(1.0f, 0.0f, 0.0f)));
}

void testAnimatedActivationDoesNotSelfCollideOrExplode()
{
    Skeleton skeleton;
    buildHumanoidSkeleton(skeleton);

    Ragdoll ragdoll;
    CHECK(ragdoll.build(skeleton));

    std::vector<LocalPose> localPose;
    std::vector<glm::mat4> globalPose;
    std::vector<glm::mat4> palette;
    skeleton.bindPose(localPose);
    forgeAnimatedStandingPose(skeleton, localPose);
    skeleton.evaluate(localPose, globalPose, palette);

    Scene scene;
    BoxShape groundShape(glm::vec3(20.0f, 0.5f, 20.0f));
    RigidBody ground;
    ground.setBodyType(BodyType::Static);
    ground.setPosition(glm::vec3(0.0f, -0.5f, 0.0f));
    ground.setShape(&groundShape);
    scene.addBody(ground);

    ragdoll.activate(scene, globalPose, localPose, glm::mat4(1.0f));
    CHECK(ragdoll.active());

    // Natural animation poses can put thighs, shins and arms into contact at
    // the activation instant. Internal contacts must never fight the joints.
    for (u32 i = 0; i < static_cast<u32>(RagdollPart::Count); ++i)
        for (u32 j = i + 1; j < static_cast<u32>(RagdollPart::Count); ++j)
        {
            const auto a = static_cast<RagdollPart>(i);
            const auto b = static_cast<RagdollPart>(j);
            if (ragdoll.resolved(a) && ragdoll.resolved(b))
                CHECK(!shouldCollide(ragdoll.body(a)->filter(), ragdoll.body(b)->filter()));
        }

    bool finiteAndBounded = true;
    f32 worstAngularSpeed = 0.0f;
    for (u32 step = 0; step < 1200; ++step)
    {
        scene.stepPhysics(1.0f / 60.0f);
        for (u32 i = 0; i < static_cast<u32>(RagdollPart::Count); ++i)
        {
            const auto part = static_cast<RagdollPart>(i);
            if (!ragdoll.resolved(part))
                continue;
            const RigidBody* body = ragdoll.body(part);
            finiteAndBounded = finiteAndBounded && finiteVec(body->position()) &&
                               finiteVec(body->velocity()) && finiteVec(body->angularVelocity()) &&
                               glm::length(body->position()) < 10.0f;
            worstAngularSpeed =
                glm::max(worstAngularSpeed, glm::length(body->angularVelocity()));
        }
    }
    CHECK(finiteAndBounded);
    CHECK(worstAngularSpeed < 100.0f);

    ragdoll.deactivate();
}

// DIAGNOSTIC: right after activate(), before a single stepPhysics(), checks
// every one of the 45 resolved-part pairs with Narrowphase::collide() for
// real shape overlap (not just AABB, which is what Ragdoll's own excludeBit
// exclusion computes) and reports every pair still penetrating - a jointed
// pair excluded by excludeBit is expected to show 0 here (its filter already
// stops the two from ever colliding), so any nonzero count is a pair NOT
// covered by that exclusion.
// `poseUp` mutates the bound pose before activate() - nullptr keeps bind
// pose (T-pose), or a function that rotates specific bones (arms down
// against the torso, legs together) to approximate a natural standing/idle
// animated pose instead, the case the user's editor actually hits.
void diagnosticCheckSpawnOverlap(const char* label, void (*poseUp)(Skeleton&, std::vector<LocalPose>&))
{
    Skeleton skeleton;
    buildHumanoidSkeleton(skeleton);

    Ragdoll ragdoll;
    CHECK(ragdoll.build(skeleton));
    CHECK(ragdoll.valid());

    std::vector<LocalPose> localPose;
    std::vector<glm::mat4> globalPose;
    std::vector<glm::mat4> palette;
    skeleton.bindPose(localPose);
    if (poseUp)
        poseUp(skeleton, localPose);
    skeleton.evaluate(localPose, globalPose, palette);

    Scene scene;
    BoxShape groundShape(glm::vec3(20.0f, 0.5f, 20.0f));
    RigidBody ground;
    ground.setBodyType(BodyType::Static);
    ground.setPosition(glm::vec3(0.0f, -0.5f, 0.0f));
    ground.setShape(&groundShape);
    scene.addBody(ground);

    ragdoll.activate(scene, globalPose, localPose, glm::mat4(1.0f));
    CHECK(ragdoll.active());

    const char* names[] = {"Hips",     "Head",       "LArmU", "LArmL", "RArmU",
                           "RArmL",   "LLegU",      "LLegL", "RLegU", "RLegL"};

    std::fprintf(stderr, "-- spawn overlap check: %s --\n", label);
    u32 overlappingPairs = 0;
    f32 worstPenetration = 0.0f;
    for (u32 i = 0; i < static_cast<u32>(RagdollPart::Count); ++i)
    {
        const RagdollPart partI = static_cast<RagdollPart>(i);
        if (!ragdoll.resolved(partI))
            continue;
        const RigidBody* bodyI = ragdoll.body(partI);
        for (u32 j = i + 1; j < static_cast<u32>(RagdollPart::Count); ++j)
        {
            const RagdollPart partJ = static_cast<RagdollPart>(j);
            if (!ragdoll.resolved(partJ))
                continue;
            const RigidBody* bodyJ = ragdoll.body(partJ);
            ContactManifold manifold;
            const bool touching = Narrowphase::collide(*bodyI->shape(), bodyI->transform(),
                                                       *bodyJ->shape(), bodyJ->transform(),
                                                       manifold, 0.0f);
            if (!touching || manifold.count == 0)
                continue;
            f32 pairWorst = 0.0f;
            for (u32 p = 0; p < manifold.count; ++p)
                pairWorst = glm::max(pairWorst, manifold.points[p].penetration);
            if (pairWorst <= 0.0f)
                continue;
            ++overlappingPairs;
            worstPenetration = glm::max(worstPenetration, pairWorst);
            const bool wouldCollide = shouldCollide(bodyI->filter(), bodyJ->filter());
            std::fprintf(stderr, "  OVERLAP %-6s vs %-6s penetration=%.5f (filter would allow: %s)\n",
                         names[i], names[j], pairWorst,
                         wouldCollide ? "YES - solver WILL fight this" : "no - excluded by filter");
        }
    }
    std::fprintf(stderr, "  overlappingPairs=%u worstPenetration=%.5f\n", overlappingPairs,
                 worstPenetration);

    ragdoll.deactivate();
}

// 5. DIAGNOSTIC: today's Ragdoll (ConeTwistJoint + anatomical masses),
// default 16/6 (Ragdoll::activate()'s own request, unchanged), long enough
// a run to see whether the sleep-gate fix in ContactSolver alone - with NO
// iteration change - is enough to make it settle and stay settled.
void diagnosticCurrentRagdollLongRun(u32 kSteps, u32 stride, bool disableSelfCollision = false,
                                     void (*poseUp)(Skeleton&, std::vector<LocalPose>&) = nullptr,
                                     u32 positionIterationsOverride = ~0u)
{
    Skeleton skeleton;
    buildHumanoidSkeleton(skeleton);

    Ragdoll ragdoll;
    CHECK(ragdoll.build(skeleton));
    CHECK(ragdoll.valid());

    std::vector<LocalPose> localPose;
    std::vector<glm::mat4> globalPose;
    std::vector<glm::mat4> palette;
    skeleton.bindPose(localPose);
    if (poseUp)
        poseUp(skeleton, localPose);
    skeleton.evaluate(localPose, globalPose, palette);

    Scene scene;
    BoxShape groundShape(glm::vec3(20.0f, 0.5f, 20.0f));
    RigidBody ground;
    ground.setBodyType(BodyType::Static);
    ground.setPosition(glm::vec3(0.0f, -0.5f, 0.0f));
    ground.setShape(&groundShape);
    scene.addBody(ground);

    ragdoll.activate(scene, globalPose, localPose, glm::mat4(1.0f));
    CHECK(ragdoll.active());

    // Control experiment: every ragdoll part put in the SAME group with a
    // mask that excludes that group - no part collides with any other part,
    // ever, but every part still collides with everything else (the
    // ground). If the explosion below disappears with this on, the cause is
    // self-collision (uncontrolled penetration between parts), not a joint
    // or solver-iteration problem.
    if (disableSelfCollision)
        for (u32 i = 0; i < static_cast<u32>(RagdollPart::Count); ++i)
        {
            const RagdollPart part = static_cast<RagdollPart>(i);
            if (!ragdoll.resolved(part))
                continue;
            ragdoll.body(part)->setFilter({1u << 20, ~(1u << 20)});
        }

    if (positionIterationsOverride != ~0u)
    {
        ContactSolverSettings settings = scene.solverSettings();
        settings.positionIterations = positionIterationsOverride;
        scene.setSolverSettings(settings);
    }

    const auto totalKE = [&]()
    {
        f32 total = 0.0f;
        for (u32 i = 0; i < static_cast<u32>(RagdollPart::Count); ++i)
        {
            const RagdollPart part = static_cast<RagdollPart>(i);
            if (!ragdoll.resolved(part))
                continue;
            const RigidBody* body = ragdoll.body(part);
            const f32 linear = 0.5f * body->mass() * glm::dot(body->velocity(), body->velocity());
            const glm::mat3 rotation = glm::mat3_cast(body->orientation());
            const glm::mat3 worldInertia =
                rotation * body->inertiaTensor() * glm::transpose(rotation);
            const glm::vec3 w = body->angularVelocity();
            total += linear + 0.5f * glm::dot(w, worldInertia * w);
        }
        return total;
    };
    const auto allAsleep = [&]()
    {
        for (u32 i = 0; i < static_cast<u32>(RagdollPart::Count); ++i)
        {
            const RagdollPart part = static_cast<RagdollPart>(i);
            if (!ragdoll.resolved(part))
                continue;
            if (ragdoll.body(part)->awake())
                return false;
        }
        return true;
    };

    std::fprintf(stderr,
                 "-- current Ragdoll (ConeTwist+anatomical, 16/6), long run, "
                 "selfCollisionDisabled=%d, pose=%s --\n",
                 disableSelfCollision ? 1 : 0, poseUp ? "animated" : "T-pose");
    bool everAsleep = false;
    bool staysAsleepOnceReached = true;
    for (u32 step = 0; step < kSteps; ++step)
    {
        scene.stepPhysics(1.0f / 60.0f);
        const bool asleep = allAsleep();
        if (asleep)
            everAsleep = true;
        else if (everAsleep)
            staysAsleepOnceReached = false;
        if (step % stride == 0 || step == kSteps - 1)
            std::fprintf(stderr, "  step=%5u KE=%12.6f asleep=%d\n", step, totalKE(), asleep ? 1 : 0);
        if (step >= 590 && step <= 710 && step % 5 == 0)
        {
            const char* names[] = {"Hips",   "Head",    "LArmU", "LArmL", "RArmU",
                                   "RArmL", "LLegU",   "LLegL", "RLegU", "RLegL"};
            u32 overlappingPairs = 0;
            f32 worstPenetration = 0.0f;
            const char* worstNames = "";
            char worstBuffer[32] = "";
            for (u32 i = 0; i < static_cast<u32>(RagdollPart::Count); ++i)
            {
                const RagdollPart partI = static_cast<RagdollPart>(i);
                if (!ragdoll.resolved(partI))
                    continue;
                const RigidBody* bodyI = ragdoll.body(partI);
                for (u32 j = i + 1; j < static_cast<u32>(RagdollPart::Count); ++j)
                {
                    const RagdollPart partJ = static_cast<RagdollPart>(j);
                    if (!ragdoll.resolved(partJ))
                        continue;
                    const RigidBody* bodyJ = ragdoll.body(partJ);
                    if (!shouldCollide(bodyI->filter(), bodyJ->filter()))
                        continue;
                    ContactManifold manifold;
                    if (!Narrowphase::collide(*bodyI->shape(), bodyI->transform(), *bodyJ->shape(),
                                              bodyJ->transform(), manifold, 0.0f) ||
                        manifold.count == 0)
                        continue;
                    f32 pairWorst = 0.0f;
                    for (u32 p = 0; p < manifold.count; ++p)
                        pairWorst = glm::max(pairWorst, manifold.points[p].penetration);
                    if (pairWorst <= 0.0f)
                        continue;
                    ++overlappingPairs;
                    if (pairWorst > worstPenetration)
                    {
                        worstPenetration = pairWorst;
                        std::snprintf(worstBuffer, sizeof(worstBuffer), "%s/%s", names[i], names[j]);
                        worstNames = worstBuffer;
                    }
                }
            }
            std::fprintf(stderr,
                         "    step=%5u overlappingPairs=%u worstPenetration=%.5f worstPair=%s\n",
                         step, overlappingPairs, worstPenetration, worstNames);
        }
        if (step >= 850 && step <= 1199)
        {
            const char* names[] = {"Hips",   "Head",    "LArmU", "LArmL", "RArmU",
                                   "RArmL", "LLegU",   "LLegL", "RLegU", "RLegL"};
            f32 worstW = 0.0f;
            u32 worstPart = 0;
            for (u32 i = 0; i < static_cast<u32>(RagdollPart::Count); ++i)
            {
                const RagdollPart part = static_cast<RagdollPart>(i);
                if (!ragdoll.resolved(part))
                    continue;
                const f32 w = glm::length(ragdoll.body(part)->angularVelocity());
                if (w >= worstW)
                {
                    worstW = w;
                    worstPart = i;
                }
            }
            const RigidBody* wb = ragdoll.body(static_cast<RagdollPart>(worstPart));
            u32 groundContacts = 0;
            f32 worstGroundPen = 0.0f;
            for (const Contact& contact : scene.contacts())
            {
                if (contact.a != wb && contact.b != wb)
                    continue;
                ++groundContacts;
                for (u32 p = 0; p < contact.manifold.count; ++p)
                    worstGroundPen = glm::max(worstGroundPen, contact.manifold.points[p].penetration);
            }
            std::fprintf(stderr,
                         "  TAIL step=%4u part=%-6s awake=%d contacts=%u pen=%.5f v=(%.4f %.4f "
                         "%.4f) w=(%.4f %.4f %.4f) |w|=%.5f\n",
                         step, names[worstPart], wb->awake() ? 1 : 0, groundContacts, worstGroundPen,
                         wb->velocity().x, wb->velocity().y, wb->velocity().z,
                         wb->angularVelocity().x, wb->angularVelocity().y, wb->angularVelocity().z,
                         worstW);
        }
    }
    std::fprintf(stderr, "  everAsleep=%d staysAsleepOnceReached=%d\n", everAsleep ? 1 : 0,
                 staysAsleepOnceReached ? 1 : 0);

    ragdoll.deactivate();
}

// DIAGNOSTIC: T-pose bone world positions (matching buildHumanoidSkeleton()
// exactly), checking whether `lateral` (Hips' own local +X) is parallel or
// perpendicular to each hinge-jointed limb's own segment direction. A hinge
// axis parallel to the bone it hinges is a pivot around the bone's own
// length, not a hinge - the limits apply to a rotation that has nothing to
// do with bending the joint.
void diagnosticCheckHingeAxisAlignment()
{
    const glm::vec3 hips(0.0f, 1.0f, 0.0f);
    const glm::vec3 leftArm = hips + glm::vec3(0.0f, 0.3f, 0.0f) + glm::vec3(0.2f, 0.15f, 0.0f);
    const glm::vec3 leftForeArm = leftArm + glm::vec3(0.25f, 0.0f, 0.0f);
    const glm::vec3 leftUpLeg = hips + glm::vec3(0.1f, -0.05f, 0.0f);
    const glm::vec3 leftLeg = leftUpLeg + glm::vec3(0.0f, -0.45f, 0.0f);

    const glm::vec3 lateral(1.0f, 0.0f, 0.0f); // Hips' local +X, identity rotation, world = local
    const glm::vec3 armSegment = glm::normalize(leftForeArm - leftArm);
    const glm::vec3 legSegment = glm::normalize(leftLeg - leftUpLeg);

    std::fprintf(stderr, "-- hinge axis alignment (T-pose) --\n");
    std::fprintf(stderr, "  lateral=(%.3f %.3f %.3f)\n", lateral.x, lateral.y, lateral.z);
    std::fprintf(stderr, "  arm segment (LeftArm->LeftForeArm)=(%.3f %.3f %.3f) dot(lateral)=%.4f\n",
                 armSegment.x, armSegment.y, armSegment.z, glm::dot(lateral, armSegment));
    std::fprintf(stderr, "  leg segment (LeftUpLeg->LeftLeg)=(%.3f %.3f %.3f) dot(lateral)=%.4f\n",
                 legSegment.x, legSegment.y, legSegment.z, glm::dot(lateral, legSegment));
    std::fprintf(stderr,
                 "  (dot magnitude ~1 = axis PARALLEL to bone, a pivot not a hinge; ~0 = "
                 "perpendicular, a real hinge)\n");
}

// DIAGNOSTIC: builds one standalone HingeJoint per limb type (elbow, knee)
// with exactly the axis Ragdoll::activate() now computes
// (cross(segmentAxis[parent], forward), normalized) at the same T-pose
// geometry, then rotates the child body to the anatomically CORRECT bent
// position for that joint - elbow forward (this engine's own -Z, matching
// Scene.cpp's forwardAxis), knee backward (+Z) - and reads
// HingeJoint::currentAngle()'s sign. Decides whether hingeMinAngle/
// hingeMaxAngle's signs (Ragdoll.cpp's seedDefaultProfile: leg [-2.4,0],
// arm [0,2.4]) still match the axis this now uses.
void diagnosticCheckHingeAngleSign()
{
    const glm::vec3 forward(0.0f, 0.0f, -1.0f);
    const auto segmentOrientation = [](const glm::vec3& segment)
    {
        const glm::vec3 from(0.0f, 1.0f, 0.0f);
        const glm::vec3 to = glm::normalize(segment);
        const f32 cosine = glm::clamp(glm::dot(from, to), -1.0f, 1.0f);
        if (cosine > 0.9999f)
            return glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        if (cosine < -0.9999f)
            return glm::angleAxis(glm::pi<f32>(), glm::vec3(1.0f, 0.0f, 0.0f));
        const glm::vec3 cross = glm::cross(from, to);
        const f32 scale = std::sqrt((1.0f + cosine) * 2.0f);
        return glm::normalize(glm::quat(scale * 0.5f, cross / scale));
    };

    // Elbow: upper arm along +X (T-pose), forearm starts collinear then
    // bends toward -Z (forward) - the anatomically correct elbow bend.
    {
        const glm::vec3 upperArmSegment(1.0f, 0.0f, 0.0f);
        glm::vec3 axis = glm::cross(upperArmSegment, forward);
        axis = glm::length(axis) > 1.0e-4f ? glm::normalize(axis) : glm::vec3(1.0f, 0.0f, 0.0f);

        RigidBody upperArm, foreArm;
        upperArm.setBodyType(BodyType::Dynamic);
        upperArm.setMass(1.0f);
        upperArm.setInertiaTensor(glm::mat3(0.01f));
        upperArm.setPosition(glm::vec3(0.0f, 1.45f, 0.0f));
        upperArm.setOrientation(segmentOrientation(upperArmSegment));
        foreArm.setBodyType(BodyType::Dynamic);
        foreArm.setMass(1.0f);
        foreArm.setInertiaTensor(glm::mat3(0.01f));
        foreArm.setPosition(glm::vec3(0.45f, 1.45f, 0.0f));
        foreArm.setOrientation(segmentOrientation(upperArmSegment));

        HingeJoint elbow(upperArm, foreArm, glm::vec3(0.45f, 1.45f, 0.0f), axis);
        // Bend the forearm 60 degrees toward -Z (forward) around the elbow
        // anchor - the correct anatomical direction - and read the angle.
        const glm::vec3 bentSegment =
            glm::normalize(glm::cos(glm::radians(60.0f)) * upperArmSegment +
                           glm::sin(glm::radians(60.0f)) * forward);
        const glm::vec3 elbowAnchor(0.45f, 1.45f, 0.0f);
        foreArm.setPosition(elbowAnchor + 0.25f * bentSegment);
        foreArm.setOrientation(segmentOrientation(bentSegment));
        CHECK(elbow.currentAngle() > 0.0f);
        std::fprintf(stderr,
                     "-- elbow: axis=(%.3f %.3f %.3f) bent 60deg toward forward(-Z), "
                     "currentAngle()=%.4f rad (%.2f deg) --\n",
                     axis.x, axis.y, axis.z, elbow.currentAngle(), glm::degrees(elbow.currentAngle()));
    }

    // Knee: thigh along -Y (T-pose), shin bends toward +Z (backward) - the
    // anatomically correct knee bend.
    {
        const glm::vec3 thighSegment(0.0f, -1.0f, 0.0f);
        glm::vec3 axis = glm::cross(thighSegment, forward);
        axis = glm::length(axis) > 1.0e-4f ? glm::normalize(axis) : glm::vec3(1.0f, 0.0f, 0.0f);

        RigidBody thigh, shin;
        thigh.setBodyType(BodyType::Dynamic);
        thigh.setMass(1.0f);
        thigh.setInertiaTensor(glm::mat3(0.01f));
        thigh.setPosition(glm::vec3(0.1f, 0.725f, 0.0f));
        thigh.setOrientation(segmentOrientation(thighSegment));
        shin.setBodyType(BodyType::Dynamic);
        shin.setMass(1.0f);
        shin.setInertiaTensor(glm::mat3(0.01f));
        shin.setPosition(glm::vec3(0.1f, 0.275f, 0.0f));
        shin.setOrientation(segmentOrientation(thighSegment));

        HingeJoint knee(thigh, shin, glm::vec3(0.1f, 0.5f, 0.0f), axis);
        const glm::vec3 backward = -forward;
        const glm::vec3 bentSegment =
            glm::normalize(glm::cos(glm::radians(60.0f)) * thighSegment +
                           glm::sin(glm::radians(60.0f)) * backward);
        shin.setPosition(glm::vec3(0.1f, 0.5f, 0.0f) + 0.25f * bentSegment);
        shin.setOrientation(segmentOrientation(bentSegment));
        CHECK(knee.currentAngle() < 0.0f);
        std::fprintf(stderr,
                     "-- knee: axis=(%.3f %.3f %.3f) bent 60deg toward backward(+Z), "
                     "currentAngle()=%.4f rad (%.2f deg) --\n",
                     axis.x, axis.y, axis.z, knee.currentAngle(), glm::degrees(knee.currentAngle()));
    }

    Skeleton skeleton;
    buildHumanoidSkeleton(skeleton);
    Ragdoll ragdoll;
    CHECK(ragdoll.build(skeleton));
    CHECK(ragdoll.profile(RagdollPart::LeftLowerArm).hingeMinAngle == 0.0f);
    CHECK(ragdoll.profile(RagdollPart::LeftLowerArm).hingeMaxAngle > 0.0f);
    CHECK(ragdoll.profile(RagdollPart::LeftLowerLeg).hingeMinAngle < 0.0f);
    CHECK(ragdoll.profile(RagdollPart::LeftLowerLeg).hingeMaxAngle == 0.0f);
}

// A pre-activation GameObject rotation must be a rigid transform of the
// entire physical doll, including every body's orientation. The old
// shortest-arc segment placement preserved positions but discarded roll
// around vertical segments, leaving the torso and joint reference axes in
// the unrotated world frame.
void testOwnerRotationRotatesWholeRagdoll()
{
    Skeleton skeleton;
    buildHumanoidSkeleton(skeleton);

    Ragdoll identityRagdoll;
    Ragdoll rotatedRagdoll;
    CHECK(identityRagdoll.build(skeleton));
    CHECK(rotatedRagdoll.build(skeleton));

    std::vector<LocalPose> bindPose;
    std::vector<glm::mat4> globalPose;
    std::vector<glm::mat4> palette;
    skeleton.bindPose(bindPose);
    skeleton.evaluate(bindPose, globalPose, palette);

    Scene identityScene;
    Scene rotatedScene;
    identityScene.setGravity(glm::vec3(0.0f));
    rotatedScene.setGravity(glm::vec3(0.0f));

    const glm::quat ownerRotation = glm::normalize(
        glm::angleAxis(glm::radians(73.0f), glm::normalize(glm::vec3(0.2f, 1.0f, -0.3f))));
    const glm::vec3 ownerTranslation(3.0f, -0.4f, 1.5f);
    const glm::mat4 ownerWorld = glm::translate(glm::mat4(1.0f), ownerTranslation) *
                                 glm::mat4_cast(ownerRotation);
    identityRagdoll.activate(identityScene, globalPose, bindPose, glm::mat4(1.0f));
    rotatedRagdoll.activate(rotatedScene, globalPose, bindPose, ownerWorld);

    for (u32 i = 0; i < static_cast<u32>(RagdollPart::Count); ++i)
    {
        const RagdollPart part = static_cast<RagdollPart>(i);
        if (!identityRagdoll.resolved(part))
            continue;
        const RigidBody* original = identityRagdoll.body(part);
        const RigidBody* rotated = rotatedRagdoll.body(part);
        CHECK(glm::length(rotated->position() -
                          (ownerTranslation + ownerRotation * original->position())) < 1.0e-4f);
        const glm::quat expectedOrientation =
            glm::normalize(ownerRotation * original->orientation());
        CHECK(std::abs(glm::dot(rotated->orientation(), expectedOrientation)) > 0.99999f);
    }

    identityRagdoll.deactivate();
    rotatedRagdoll.deactivate();
}

void testOwnerCanMoveWhileRagdollIsActive()
{
    Skeleton skeleton;
    buildHumanoidSkeleton(skeleton);

    Ragdoll ragdoll;
    CHECK(ragdoll.build(skeleton));

    std::vector<LocalPose> bindPose;
    std::vector<glm::mat4> globalPose;
    std::vector<glm::mat4> palette;
    skeleton.bindPose(bindPose);
    skeleton.evaluate(bindPose, globalPose, palette);

    Scene scene;
    scene.setGravity(glm::vec3(0.0f));
    ragdoll.activate(scene, globalPose, bindPose, glm::mat4(1.0f));

    std::array<glm::vec3, static_cast<usize>(RagdollPart::Count)> oldPositions{};
    std::array<glm::quat, static_cast<usize>(RagdollPart::Count)> oldOrientations{};
    const glm::vec3 oldVelocity(0.7f, -1.1f, 0.3f);
    const glm::vec3 oldAngularVelocity(-0.4f, 0.2f, 0.9f);
    for (u32 i = 0; i < static_cast<u32>(RagdollPart::Count); ++i)
    {
        const auto part = static_cast<RagdollPart>(i);
        if (!ragdoll.resolved(part))
            continue;
        RigidBody* body = ragdoll.body(part);
        oldPositions[i] = body->position();
        oldOrientations[i] = body->orientation();
        body->setVelocity(oldVelocity);
        body->setAngularVelocity(oldAngularVelocity);
    }

    const glm::quat movedRotation =
        glm::angleAxis(glm::radians(91.0f), glm::normalize(glm::vec3(0.2f, 1.0f, 0.1f)));
    const glm::vec3 movedPosition(4.0f, 2.0f, -3.0f);
    const glm::mat4 movedOwner = glm::translate(glm::mat4(1.0f), movedPosition) *
                                 glm::mat4_cast(movedRotation);
    ragdoll.moveWithOwner(movedOwner);

    for (u32 i = 0; i < static_cast<u32>(RagdollPart::Count); ++i)
    {
        const auto part = static_cast<RagdollPart>(i);
        if (!ragdoll.resolved(part))
            continue;
        const RigidBody* body = ragdoll.body(part);
        CHECK(glm::length(body->position() -
                          (movedPosition + movedRotation * oldPositions[i])) < 1.0e-4f);
        CHECK(std::abs(glm::dot(body->orientation(),
                                glm::normalize(movedRotation * oldOrientations[i]))) > 0.99999f);
        CHECK(glm::length(body->velocity() - movedRotation * oldVelocity) < 1.0e-5f);
        CHECK(glm::length(body->angularVelocity() - movedRotation * oldAngularVelocity) < 1.0e-5f);
        CHECK(body->awake());
    }

    std::vector<LocalPose> written = bindPose;
    ragdoll.writePose(written);

    std::vector<glm::mat4> movedGlobalPose;
    skeleton.evaluate(written, movedGlobalPose, palette);
    for (u32 i = 0; i < static_cast<u32>(RagdollPart::Count); ++i)
    {
        const auto part = static_cast<RagdollPart>(i);
        if (!ragdoll.resolved(part))
            continue;
        const usize bone = static_cast<usize>(ragdoll.boneIndex(part));
        const glm::mat4 restoredWorld = movedOwner * movedGlobalPose[bone];
        CHECK(glm::length(glm::vec3(restoredWorld[3]) -
                          (movedPosition + movedRotation * glm::vec3(globalPose[bone][3]))) < 1.0e-4f);
        CHECK(std::abs(glm::dot(glm::normalize(glm::quat_cast(restoredWorld)),
                                glm::normalize(movedRotation * glm::quat_cast(globalPose[bone])))) >
              0.99999f);
    }

    ragdoll.deactivate();
}

} // namespace

int main()
{
    testRagdollFallsAndSettlesWithoutExploding();
    testWritePoseSurvivesNonAnatomicalParentOrdering();
    testRagdollFallsAsleepAsOneIsland();
    testAnimatedActivationDoesNotSelfCollideOrExplode();
    testOwnerRotationRotatesWholeRagdoll();
    testOwnerCanMoveWhileRagdollIsActive();

    diagnosticCheckHingeAxisAlignment();
    diagnosticCheckHingeAngleSign();
    diagnosticCheckSpawnOverlap("T-pose (bind pose)", nullptr);
    diagnosticCheckSpawnOverlap("animated standing pose (arms down, legs together)",
                                forgeAnimatedStandingPose);
    diagnosticReproduceOldRagdollDemo(2400, 100);
    diagnosticCurrentRagdollLongRun(1200, 100);
    diagnosticCurrentRagdollLongRun(1200, 100, false, nullptr, 0u);
    diagnosticCurrentRagdollLongRun(1200, 100, true);
    diagnosticCurrentRagdollLongRun(1200, 100, false, forgeAnimatedStandingPose);

    if (gFailures)
        std::fprintf(stderr, "%d ragdoll test(s) failed\n", gFailures);
    return gFailures == 0 ? 0 : 1;
}
