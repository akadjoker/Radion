#include "character/Ragdoll.h"

#include "Log.h"
#include "Scene.h"
#include "Skeleton.h"

#include <cctype>
#include <cmath>
#include <cstring>
#include <glm/gtc/matrix_transform.hpp>

#ifndef GLM_ENABLE_EXPERIMENTAL
#define GLM_ENABLE_EXPERIMENTAL
#endif
#include <glm/gtx/matrix_decompose.hpp>
#include <glm/gtx/quaternion.hpp>

namespace Radion::Physics
{

namespace
{

// Tail match on a bone name, case-insensitive, only across a name-part
// boundary (":"/"_" or the start of the string) - what makes an armature
// prefix like "mixamorig:" (or none at all) not matter, without also
// letting "LeftArm" match inside some other bone's "...LeftArmTwist".
bool boneNameEndsWith(const std::string& name, const char* suffix)
{
    const usize suffixLength = std::strlen(suffix);
    if (name.size() < suffixLength)
        return false;
    const usize offset = name.size() - suffixLength;
    for (usize i = 0; i < suffixLength; ++i)
        if (std::tolower(static_cast<unsigned char>(name[offset + i])) !=
            std::tolower(static_cast<unsigned char>(suffix[i])))
            return false;
    return offset == 0 || name[offset - 1] == ':' || name[offset - 1] == '_';
}

s32 findBoneBySuffix(const Skeleton& skeleton, const char* suffix)
{
    for (u32 i = 0; i < skeleton.boneCount(); ++i)
        if (boneNameEndsWith(skeleton.bone(i).name, suffix))
            return static_cast<s32>(i);
    return -1;
}

s32 findBoneAnyOf(const Skeleton& skeleton, std::initializer_list<const char*> suffixes)
{
    for (const char* suffix : suffixes)
    {
        const s32 bone = findBoneBySuffix(skeleton, suffix);
        if (bone >= 0)
            return bone;
    }
    return -1;
}

// Same composition Skeleton::evaluate() uses to turn a LocalPose into a
// matrix - duplicated here rather than shared because it is three lines and
// Skeleton keeps it private (IKSolver does the same thing for the same
// reason).
glm::mat4 composeLocal(const Radion::LocalPose& pose)
{
    return glm::translate(glm::mat4(1.0f), pose.position) * glm::mat4_cast(pose.rotation) *
          glm::scale(glm::mat4(1.0f), pose.scale);
}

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

glm::quat transformOrientation(const glm::mat4& transform)
{
    glm::vec3 scale;
    glm::quat orientation;
    glm::vec3 translation;
    glm::vec3 skew;
    glm::vec4 perspective;
    if (!glm::decompose(transform, scale, orientation, translation, skew, perspective))
        return glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
    return glm::normalize(orientation);
}

// Self-collision, the way every one of this engine's own ragdoll demos
// (ragdoll_character/main.cpp:556-558, and ragdoll_demo/ragdoll_zombie/
// zombie_encounter/zombie_night alongside it) has always done it: every
// part in the SAME group, and that group excluded from its own mask - no
// part collides with any other part of the same ragdoll, full stop, no
// selective per-pair exclusion. A per-pair scheme (a bit per part, only
// jointed pairs and whatever overlapped at the exact spawn pose excluded)
// was tried and measured to fail: two legs starting apart in a T-pose are
// not excluded, cross each other mid-fall, penetrate 0.15 or deeper, and
// the position solver's correction impulse for that is what blew the whole
// ragdoll's kinetic energy up several orders of magnitude
// (RagdollTests.cpp's diagnosticCurrentRagdollLongRun: 188000 within 20
// simulated seconds, from under 2 at rest). Turning off self-collision
// entirely removed the explosion completely with nothing else changed.
//
// One group per ACTIVE ragdoll, not one shared by every ragdoll in the
// scene, unlike the single-ragdoll demos above (which could just hardcode
// group 2): two different zombies still have to collide with each other,
// only with themselves excluded. 31 usable bits (bit 0 is the engine's own
// "everything else" default, CollisionFilter{1, ...}), reused round-robin
// once every bit is taken - a 32nd-plus simultaneously active ragdoll
// shares its group with an earlier one and is told so once, rather than
// silently going back to fighting itself.
u32 gRagdollGroupPool = 0; // bit set = bit currently owned by some active ragdoll
u32 gRagdollGroupCursor = 1; // next bit to try, round-robins across 1..31

u32 allocateSelfCollisionGroupBit()
{
    for (u32 tries = 0; tries < 31; ++tries)
    {
        const u32 bitIndex = 1u + ((gRagdollGroupCursor - 1u + tries) % 31u);
        const u32 bit = 1u << bitIndex;
        if (!(gRagdollGroupPool & bit))
        {
            gRagdollGroupPool |= bit;
            gRagdollGroupCursor = bitIndex + 1u;
            return bit;
        }
    }
    // Every one of the 31 bits is already owned by some other active
    // ragdoll - reuse the next one round-robin anyway (self-collision on
    // this ragdoll only, not a crash) rather than refuse to activate.
    const u32 bitIndex = 1u + ((gRagdollGroupCursor - 1u) % 31u);
    gRagdollGroupCursor = bitIndex + 1u;
    Log::error("Ragdoll: all 31 self-collision groups are in use - sharing bit %u with another "
              "active ragdoll, which will not collide with THIS one either",
              bitIndex);
    return 1u << bitIndex;
}

void releaseSelfCollisionGroupBit(u32 bit)
{
    gRagdollGroupPool &= ~bit;
}

bool isLowerLimb(RagdollPart part)
{
    return part == RagdollPart::LeftLowerArm || part == RagdollPart::RightLowerArm ||
          part == RagdollPart::LeftLowerLeg || part == RagdollPart::RightLowerLeg;
}

bool isLowerLeg(RagdollPart part)
{
    return part == RagdollPart::LeftLowerLeg || part == RagdollPart::RightLowerLeg;
}

// Volume of the shape computePlacement() just sized, cubic metres - only
// ever divided back into a mass already decided by anatomicalMass(), to
// report the implied density (PartProfile::density) a shape/mass pairing
// works out to. A first version of this ragdoll multiplied these by a
// density to GET the mass instead, the more direct mirror of Jolt's own
// ConvexShape::mDensity default (1000 kg/m^3, ConvexShape.h:31/147) - dropped
// because a stylised rig's own proportions (funnyGuy.glb's head mesh alone
// spans ~0.6-0.8m per Boy01_Head_Geo's own accessor bounds) then produced a
// joint mass ratio - one part's mass over its neighbour's, across a single
// joint - no iterative solver converges on, however many iterations it is
// given. Human anatomy does not have that failure mode, which is exactly
// why kSegmentMassFraction below measures a real one instead.
f32 boxVolume(const glm::vec3& halfExtents)
{
    return 8.0f * halfExtents.x * halfExtents.y * halfExtents.z;
}

f32 sphereVolume(f32 radius)
{
    return (4.0f / 3.0f) * glm::pi<f32>() * radius * radius * radius;
}

f32 capsuleVolume(f32 radius, f32 halfHeight)
{
    return glm::pi<f32>() * radius * radius * (2.0f * halfHeight) + sphereVolume(radius);
}

// Fraction of total body mass Winter's segment-mass table (Winter, D.A.,
// "Biomechanics and Motor Control of Human Movement", 4th ed., 2009, Table
// 4.1 - itself built on Dempster's 1955 cadaver study) assigns to each
// segment, folded onto our ten simulated parts. Jolt's own bundled ragdoll
// sample (fisica/JoltPhysics-5.5.0/Samples/Utils/RagdollLoader.cpp) has no
// mass table of its own to port - it never sets a mass at all - so this is
// biomechanics literature, not a Jolt port, and is named that way rather
// than being credited to a reference it did not come from.
//
// Winter's own numbers (fraction of total body mass, one side): head+neck
// 0.081, trunk 0.497, upper arm 0.028, forearm 0.016, hand 0.006, thigh
// 0.100, shank 0.0465, foot 0.0145 - forearm+hand fold into our LowerArm
// (we have no separate hand body) and shank+foot fold into our LowerLeg (no
// separate foot body), and the whole trunk fraction goes to Hips, our only
// torso body (Ragdoll.h's own doc comment: "one rigid body for the whole
// Hips-to-chest span, no independent spine"). The ten fractions below sum to
// 1.0, so anatomicalMass() distributes the whole of mTotalMass and none of
// it is lost or invented.
constexpr f32 kSegmentMassFraction[static_cast<usize>(RagdollPart::Count)] = {
    0.497f, // Hips (whole trunk)
    0.081f, // Head (head+neck)
    0.028f, // LeftUpperArm
    0.022f, // LeftLowerArm (forearm+hand)
    0.028f, // RightUpperArm
    0.022f, // RightLowerArm (forearm+hand)
    0.100f, // LeftUpperLeg (thigh)
    0.061f, // LeftLowerLeg (shank+foot)
    0.100f, // RightUpperLeg (thigh)
    0.061f, // RightLowerLeg (shank+foot)
};

} // namespace

namespace
{

void setPartBone(Radion::Physics::Ragdoll::PartProfile& profile, const Skeleton& skeleton,
                 s32& boneIndex, s32 resolvedBone)
{
    boneIndex = resolvedBone;
    profile.boneName = resolvedBone >= 0 ? skeleton.bone(static_cast<u32>(resolvedBone)).name
                                        : std::string();
}

void setPartFarBone(Radion::Physics::Ragdoll::PartProfile& profile, const Skeleton& skeleton,
                    s32& farBoneIndex, s32 resolvedBone)
{
    farBoneIndex = resolvedBone;
    profile.farBoneName = resolvedBone >= 0 ? skeleton.bone(static_cast<u32>(resolvedBone)).name
                                           : std::string();
}

} // namespace

void Ragdoll::seedDefaultProfile(RagdollPart p, ShapeKind kind)
{
    PartProfile& profile = part(p).profile;
    profile.shapeKind = kind;
    // mass/density are both derived - see PartProfile's own comment - left
    // at their struct defaults here; the first computePlacement() call
    // (previewPart() or activate()) overwrites both with this part's real
    // numbers.
    profile.sizeScale = 1.0f;
    profile.localOffset = glm::vec3(0.0f);
    profile.localRotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
    if (isLowerLimb(p))
    {
        // Bodies use local +Y along their segment. With the preferred hinge
        // axis below (parent segment x owner-forward), an elbow bending
        // forward has a positive angle, while a knee whose +Y points down
        // bending backward has a negative one. A previous diagnostic left
        // both test bodies at identity instead of aligning +Y to the leg;
        // that incorrectly reported a positive knee angle and allowed the
        // real knees to fold through the front of the character on impact.
        profile.hingeMinAngle = isLowerLeg(p) ? -2.4f : 0.0f;
        profile.hingeMaxAngle = isLowerLeg(p) ? 0.0f : 2.4f;
    }
    else
    {
        // Cone/twist half-angles per part, from Jolt's own bundled ragdoll
        // sample (fisica/JoltPhysics-5.5.0/Samples/Utils/RagdollLoader.cpp:
        // 225-268 - twist_angle/normal_angle/plane_angle arrays), mapped onto
        // our part names: Head, UpperArmL/R, UpperLegL/R. Our Hips has no
        // spine body to carry Jolt's MidBody/UpperBody twist onto and is the
        // unjointed root regardless, so these values are simply unused there.
        switch (p)
        {
        case RagdollPart::Head:
            profile.twistMinAngle = -glm::radians(90.0f);
            profile.twistMaxAngle = glm::radians(90.0f);
            profile.swingLimitY = glm::radians(45.0f);
            profile.swingLimitZ = glm::radians(45.0f);
            break;
        case RagdollPart::LeftUpperArm:
        case RagdollPart::RightUpperArm:
            profile.twistMinAngle = -glm::radians(45.0f);
            profile.twistMaxAngle = glm::radians(45.0f);
            profile.swingLimitY = glm::radians(90.0f);
            profile.swingLimitZ = glm::radians(45.0f);
            break;
        case RagdollPart::LeftUpperLeg:
        case RagdollPart::RightUpperLeg:
            profile.twistMinAngle = -glm::radians(45.0f);
            profile.twistMaxAngle = glm::radians(45.0f);
            profile.swingLimitY = glm::radians(45.0f);
            profile.swingLimitZ = glm::radians(45.0f);
            break;
        default:
            break;
        }
    }
}

bool Ragdoll::build(const Skeleton& skeleton)
{
    mValid = false;
    if (skeleton.empty())
        return false;

    const s32 hips = findBoneBySuffix(skeleton, "Hips");
    const s32 spine = findBoneAnyOf(skeleton, {"Spine2", "Spine1", "Spine", "Chest"});
    const s32 neck = findBoneBySuffix(skeleton, "Neck");
    const s32 head = findBoneBySuffix(skeleton, "Head");
    const s32 leftArm = findBoneBySuffix(skeleton, "LeftArm");
    const s32 leftForeArm = findBoneBySuffix(skeleton, "LeftForeArm");
    const s32 leftHand = findBoneBySuffix(skeleton, "LeftHand");
    const s32 rightArm = findBoneBySuffix(skeleton, "RightArm");
    const s32 rightForeArm = findBoneBySuffix(skeleton, "RightForeArm");
    const s32 rightHand = findBoneBySuffix(skeleton, "RightHand");
    const s32 leftUpLeg = findBoneBySuffix(skeleton, "LeftUpLeg");
    const s32 leftLeg = findBoneBySuffix(skeleton, "LeftLeg");
    const s32 leftFoot = findBoneBySuffix(skeleton, "LeftFoot");
    const s32 rightUpLeg = findBoneBySuffix(skeleton, "RightUpLeg");
    const s32 rightLeg = findBoneBySuffix(skeleton, "RightLeg");
    const s32 rightFoot = findBoneBySuffix(skeleton, "RightFoot");

    seedDefaultProfile(RagdollPart::Hips, ShapeKind::Box);
    setPartBone(part(RagdollPart::Hips).profile, skeleton, part(RagdollPart::Hips).boneIndex, hips);
    setPartFarBone(part(RagdollPart::Hips).profile, skeleton, part(RagdollPart::Hips).farBoneIndex,
                  spine);

    seedDefaultProfile(RagdollPart::Head, ShapeKind::Sphere);
    setPartBone(part(RagdollPart::Head).profile, skeleton, part(RagdollPart::Head).boneIndex, head);
    setPartFarBone(part(RagdollPart::Head).profile, skeleton, part(RagdollPart::Head).farBoneIndex,
                  neck);

    seedDefaultProfile(RagdollPart::LeftUpperArm, ShapeKind::Capsule);
    setPartBone(part(RagdollPart::LeftUpperArm).profile, skeleton,
               part(RagdollPart::LeftUpperArm).boneIndex, leftArm);
    setPartFarBone(part(RagdollPart::LeftUpperArm).profile, skeleton,
                  part(RagdollPart::LeftUpperArm).farBoneIndex, leftForeArm);

    seedDefaultProfile(RagdollPart::LeftLowerArm, ShapeKind::Capsule);
    setPartBone(part(RagdollPart::LeftLowerArm).profile, skeleton,
               part(RagdollPart::LeftLowerArm).boneIndex, leftForeArm);
    setPartFarBone(part(RagdollPart::LeftLowerArm).profile, skeleton,
                  part(RagdollPart::LeftLowerArm).farBoneIndex, leftHand);

    seedDefaultProfile(RagdollPart::RightUpperArm, ShapeKind::Capsule);
    setPartBone(part(RagdollPart::RightUpperArm).profile, skeleton,
               part(RagdollPart::RightUpperArm).boneIndex, rightArm);
    setPartFarBone(part(RagdollPart::RightUpperArm).profile, skeleton,
                  part(RagdollPart::RightUpperArm).farBoneIndex, rightForeArm);

    seedDefaultProfile(RagdollPart::RightLowerArm, ShapeKind::Capsule);
    setPartBone(part(RagdollPart::RightLowerArm).profile, skeleton,
               part(RagdollPart::RightLowerArm).boneIndex, rightForeArm);
    setPartFarBone(part(RagdollPart::RightLowerArm).profile, skeleton,
                  part(RagdollPart::RightLowerArm).farBoneIndex, rightHand);

    seedDefaultProfile(RagdollPart::LeftUpperLeg, ShapeKind::Capsule);
    setPartBone(part(RagdollPart::LeftUpperLeg).profile, skeleton,
               part(RagdollPart::LeftUpperLeg).boneIndex, leftUpLeg);
    setPartFarBone(part(RagdollPart::LeftUpperLeg).profile, skeleton,
                  part(RagdollPart::LeftUpperLeg).farBoneIndex, leftLeg);

    seedDefaultProfile(RagdollPart::LeftLowerLeg, ShapeKind::Capsule);
    setPartBone(part(RagdollPart::LeftLowerLeg).profile, skeleton,
               part(RagdollPart::LeftLowerLeg).boneIndex, leftLeg);
    setPartFarBone(part(RagdollPart::LeftLowerLeg).profile, skeleton,
                  part(RagdollPart::LeftLowerLeg).farBoneIndex, leftFoot);

    seedDefaultProfile(RagdollPart::RightUpperLeg, ShapeKind::Capsule);
    setPartBone(part(RagdollPart::RightUpperLeg).profile, skeleton,
               part(RagdollPart::RightUpperLeg).boneIndex, rightUpLeg);
    setPartFarBone(part(RagdollPart::RightUpperLeg).profile, skeleton,
                  part(RagdollPart::RightUpperLeg).farBoneIndex, rightLeg);

    seedDefaultProfile(RagdollPart::RightLowerLeg, ShapeKind::Capsule);
    setPartBone(part(RagdollPart::RightLowerLeg).profile, skeleton,
               part(RagdollPart::RightLowerLeg).boneIndex, rightLeg);
    setPartFarBone(part(RagdollPart::RightLowerLeg).profile, skeleton,
                  part(RagdollPart::RightLowerLeg).farBoneIndex, rightFoot);

    resolveHeadSpanBone(skeleton);
    resolveHierarchy(skeleton);

    mValid = resolvedCount() > 0;
    return mValid;
}

f32 Ragdoll::anatomicalMass(RagdollPart part) const
{
    return kSegmentMassFraction[static_cast<usize>(part)] * mTotalMass;
}

u32 Ragdoll::resolvedCount() const
{
    u32 count = 0;
    for (const Part& p : mParts)
        if (p.resolved())
            ++count;
    return count;
}

void Ragdoll::assignBone(const Skeleton& skeleton, RagdollPart p, s32 boneIndex)
{
    Part& target = part(p);
    const bool wasUnresolved = !target.resolved();
    setPartBone(target.profile, skeleton, target.boneIndex, boneIndex);
    if (wasUnresolved && target.resolved())
        seedDefaultProfile(p, target.profile.shapeKind);
    if (p == RagdollPart::Head)
        resolveHeadSpanBone(skeleton);
    resolveHierarchy(skeleton);
    mValid = resolvedCount() > 0;
}

void Ragdoll::resolveHeadSpanBone(const Skeleton& skeleton)
{
    Part& head = part(RagdollPart::Head);
    head.headSpanBoneIndex = -1;
    if (!head.resolved())
        return;

    // First child of Head in the skeleton's own hierarchy - Mixamo's
    // HeadTop_End, or whatever end/crown bone another rig hangs there. Not a
    // name-suffix search like every other bone here: a rig's own name for
    // this bone varies far more than "Head" or "Neck" do, so the only
    // portable test is the parent link itself. Left at -1 (no override) for
    // a skeleton that truncates at Head with no child at all - computePlacement()
    // then falls back to sizing off the Neck-based farPosition, exactly what
    // build() already did before this existed.
    for (u32 i = 0; i < skeleton.boneCount(); ++i)
        if (skeleton.bone(i).parent == head.boneIndex)
        {
            head.headSpanBoneIndex = static_cast<s32>(i);
            break;
        }
}

void Ragdoll::resolveHierarchy(const Skeleton& skeleton)
{
    for (usize i = 0; i < mParts.size(); ++i)
    {
        Part& p = mParts[i];
        p.parentPart = RagdollPart::Count;
        p.parentChain.clear();
        if (!p.resolved())
            continue;

        // With an override, keep walking past a resolved ancestor that is
        // not the one asked for - it becomes just another non-simulated
        // bone in parentChain, exactly like a spine bone none of the ten
        // parts claim. Reaching the override's own bone stops the walk
        // there; running out of ancestors first means the override no
        // longer applies to this skeleton (the part was reassigned to a
        // bone outside that lineage) - it is dropped and the walk restarts
        // under the ordinary "first resolved ancestor" rule below.
        const usize overrideIndex = p.parentOverride != RagdollPart::Count
            ? static_cast<usize>(p.parentOverride)
            : mParts.size();
        bool overrideReached = false;
        if (overrideIndex != mParts.size() && mParts[overrideIndex].resolved())
        {
            s32 walk = skeleton.bone(static_cast<u32>(p.boneIndex)).parent;
            std::vector<s32> chain;
            while (walk >= 0)
            {
                if (walk == mParts[overrideIndex].boneIndex)
                {
                    overrideReached = true;
                    break;
                }
                chain.push_back(walk);
                walk = skeleton.bone(static_cast<u32>(walk)).parent;
            }
            if (overrideReached)
            {
                p.parentPart = p.parentOverride;
                p.parentChain = std::move(chain);
                continue;
            }
            p.parentOverride = RagdollPart::Count;
        }

        s32 walk = skeleton.bone(static_cast<u32>(p.boneIndex)).parent;
        while (walk >= 0)
        {
            usize matched = mParts.size();
            for (usize j = 0; j < mParts.size(); ++j)
                if (j != i && mParts[j].resolved() && mParts[j].boneIndex == walk)
                {
                    matched = j;
                    break;
                }
            if (matched != mParts.size())
            {
                p.parentPart = static_cast<RagdollPart>(matched);
                break;
            }
            p.parentChain.push_back(walk);
            walk = skeleton.bone(static_cast<u32>(walk)).parent;
        }
    }

    // Same fixed-point topological sort Skeleton::finalize() builds into
    // mOrder, over parentPart instead of Bone::parent - a resolved part goes
    // in once its parentPart is Count (the owner root) or already placed, so
    // every parent lands before any child that names it, whatever order the
    // enum happens to declare them in. mParts.size() passes are always
    // enough (there are at most that many parts left to place) and a part
    // that can never be placed - a parentPart cycle, which resolveHierarchy()
    // above should never produce since parentPart only ever comes from a
    // walk up real skeleton ancestry - is simply left out rather than
    // looping forever; writePose() reads mWriteOrder, so a part missing from
    // it is a part writePose() skips, not a part it reads uninitialized.
    mWriteOrder.clear();
    mWriteOrder.reserve(mParts.size());
    std::array<bool, static_cast<usize>(RagdollPart::Count)> placed{};
    for (usize pass = 0; pass < mParts.size(); ++pass)
    {
        bool progress = false;
        for (usize i = 0; i < mParts.size(); ++i)
        {
            if (placed[i] || !mParts[i].resolved())
                continue;
            const RagdollPart parentPart = mParts[i].parentPart;
            if (parentPart == RagdollPart::Count || placed[static_cast<usize>(parentPart)])
            {
                placed[i] = true;
                mWriteOrder.push_back(static_cast<RagdollPart>(i));
                progress = true;
            }
        }
        if (!progress)
            break;
    }
}

bool Ragdoll::setParentOverride(const Skeleton& skeleton, RagdollPart p, RagdollPart newParent)
{
    Part& target = part(p);
    if (newParent == RagdollPart::Count)
    {
        target.parentOverride = RagdollPart::Count;
        resolveHierarchy(skeleton);
        return true;
    }
    if (newParent == p || !target.resolved() || !part(newParent).resolved())
        return false;

    // Ancestry check: walk boneIndex's real parents and refuse anything that
    // is not actually upstream - see setParentOverride()'s own doc comment
    // on the header for why parentChain's composition requires this.
    const s32 targetBone = part(newParent).boneIndex;
    s32 walk = skeleton.bone(static_cast<u32>(target.boneIndex)).parent;
    bool isAncestor = false;
    while (walk >= 0)
    {
        if (walk == targetBone)
        {
            isAncestor = true;
            break;
        }
        walk = skeleton.bone(static_cast<u32>(walk)).parent;
    }
    if (!isAncestor)
        return false;

    target.parentOverride = newParent;
    resolveHierarchy(skeleton);
    return true;
}

CollisionShape* Ragdoll::computePlacement(Part& p, const glm::vec3& nearPosition,
                                          const glm::vec3& farPosition,
                                          const glm::vec3& headSpanPosition,
                                          const glm::quat& ownerOrientation, f32 partMass,
                                          glm::mat4& outTransform, glm::mat4& outSegmentTransform,
                                          f32& outDensity)
{
    const PartProfile& profile = p.profile;
    const glm::vec3 segment = farPosition - nearPosition;
    const f32 length = glm::max(glm::length(segment), 0.02f);
    const glm::vec3 axis =
        glm::length(segment) > 1.0e-5f ? segment / glm::length(segment) : glm::vec3(0.0f, 1.0f, 0.0f);
    // The segment's own orientation, with the profile's extra rotation (a
    // viewport rotate gizmo on the part, see InspectorPanel/ViewportPanel)
    // applied on top - identity leaves it unchanged.
    // Preserve the owner's roll around the segment. rotationBetween(+Y,
    // axis) alone picks the shortest world-space arc, so a vertical torso
    // always came out with identity orientation even when its GameObject was
    // yawed. Besides rotating an asymmetric torso box incorrectly, that made
    // the anatomical plane axes built from it depend on world orientation.
    // Resolve the segment direction in owner space, align there, then carry
    // that frame into world. This also keeps the 180-degree (+Y to -Y) case
    // equivariant: rotationBetween() may consistently choose local X as its
    // fallback without accidentally choosing world X after the owner turns.
    const glm::vec3 ownerLocalAxis = glm::conjugate(ownerOrientation) * axis;
    const glm::quat segmentOrientation = glm::normalize(
        ownerOrientation * rotationBetween(glm::vec3(0.0f, 1.0f, 0.0f), ownerLocalAxis));
    const glm::quat orientation = glm::normalize(segmentOrientation * profile.localRotation);
    const glm::vec3 segmentMidpoint = (nearPosition + farPosition) * 0.5f;
    outSegmentTransform =
        glm::translate(glm::mat4(1.0f), segmentMidpoint) * glm::mat4_cast(segmentOrientation);

    // localOffset is authored in the body's own local frame (Y along the
    // segment) - rotate it into world space by the segment orientation alone,
    // before profile.localRotation tilts the shape, so dragging the gizmo's
    // local Y handle always moves the part along its bone.
    const glm::vec3 segmentOrientedOffset = segmentOrientation * profile.localOffset;

    CollisionShape* shape = nullptr;
    glm::vec3 centre = segmentMidpoint + segmentOrientedOffset;
    f32 volume = 0.0f;
    switch (profile.shapeKind)
    {
    case ShapeKind::Box:
    {
        const glm::vec3 halfExtents(glm::max(length * 0.32f * profile.sizeScale, 0.01f),
                                    glm::max(length * 0.5f * profile.sizeScale, 0.01f),
                                    glm::max(length * 0.22f * profile.sizeScale, 0.01f));
        p.box = BoxShape(halfExtents);
        shape = &p.box;
        volume = boxVolume(halfExtents);
        break;
    }
    case ShapeKind::Sphere:
    {
        // headSpanPosition is the first child bone build()/resolveHeadSpanBone()
        // found under this part in the skeleton (Head's own crown/end bone),
        // not the farBoneIndex used everywhere else (Neck, for Head - the
        // ConeTwist joint anchor, see activate()'s own special case). A short
        // Head-to-Neck stub is not a measure of how big a skull is - some
        // rigs even put Neck almost on top of Head - so a sphere sized off it
        // came out implausibly small. Falls back to the segment itself
        // (farPosition) when the skeleton has no such child bone at all,
        // which keeps a truncated rig's sphere as big as build() always made
        // it. Centred at the span's own midpoint, like Box/Capsule, rather
        // than pinned to nearPosition - a sphere spans past Head exactly the
        // way a capsule spans past its own near bone.
        const glm::vec3 headSpan = headSpanPosition - nearPosition;
        const bool hasHeadSpan = glm::length(headSpan) > 1.0e-4f;
        const glm::vec3 sphereFar = hasHeadSpan ? headSpanPosition : farPosition;
        const f32 sphereLength = glm::max(glm::length(sphereFar - nearPosition), 0.02f);
        const f32 radius = glm::max(sphereLength * 0.5f * profile.sizeScale, 0.01f);
        p.sphere = SphereShape(radius);
        shape = &p.sphere;
        centre = (nearPosition + sphereFar) * 0.5f + segmentOrientedOffset;
        volume = sphereVolume(radius);
        break;
    }
    case ShapeKind::Capsule:
    default:
    {
        const f32 radius = glm::max(length * 0.18f * profile.sizeScale, 0.01f);
        const f32 halfHeight = glm::max(length * 0.5f * profile.sizeScale - radius, 0.01f);
        p.capsule = CapsuleShape(radius, halfHeight);
        shape = &p.capsule;
        volume = capsuleVolume(radius, halfHeight);
        break;
    }
    }

    outTransform = glm::translate(glm::mat4(1.0f), centre) * glm::mat4_cast(orientation);
    outDensity = volume > 1.0e-9f ? partMass / volume : 0.0f;
    return shape;
}

bool Ragdoll::previewPart(RagdollPart part, const std::vector<glm::mat4>& globalPose,
                          const glm::mat4& ownerWorld, PartPlacement& out) const
{
    const Part& p = mParts[static_cast<usize>(part)];
    if (!p.resolved())
        return false;

    // Active: the live RigidBody is the more honest answer - it is where the
    // part actually is right now, physics-driven, which can already have
    // drifted from (or simply never matched) a fresh pose evaluation. Not
    // active: nothing has been placed yet, so fall back to the same
    // placement activate() would compute from this frame's pose - the only
    // way to preview an offset/shape edit before ever pressing Play.
    if (mActive)
    {
        out.transform = p.rigidBody.transform();
        out.segmentTransform = out.transform;
        switch (p.profile.shapeKind)
        {
        case ShapeKind::Box: out.shape = &p.box; break;
        case ShapeKind::Sphere: out.shape = &p.sphere; break;
        case ShapeKind::Capsule:
        default: out.shape = &p.capsule; break;
        }
        return true;
    }

    Part& mutablePart = const_cast<Part&>(p);
    const glm::vec3 nearPosition =
        glm::vec3((ownerWorld * globalPose[static_cast<usize>(p.boneIndex)])[3]);
    const glm::vec3 farPosition = p.farBoneIndex >= 0
        ? glm::vec3((ownerWorld * globalPose[static_cast<usize>(p.farBoneIndex)])[3])
        : nearPosition + glm::vec3(0.0f, 0.2f, 0.0f);
    const glm::vec3 headSpanPosition = p.headSpanBoneIndex >= 0
        ? glm::vec3((ownerWorld * globalPose[static_cast<usize>(p.headSpanBoneIndex)])[3])
        : farPosition;
    const glm::quat ownerOrientation = transformOrientation(ownerWorld);
    const f32 mass = anatomicalMass(part);
    f32 density = mutablePart.profile.density;
    out.shape = computePlacement(mutablePart, nearPosition, farPosition, headSpanPosition,
                                 ownerOrientation, mass, out.transform, out.segmentTransform, density);
    // Kept up to date even before Play so an inspector reading profile.mass/
    // density (both report-only, see PartProfile's own comment) shows this
    // part's real numbers the moment its shape/sizeScale or mTotalMass
    // changes, not only once the ragdoll has actually activated.
    mutablePart.profile.mass = mass;
    mutablePart.profile.density = density;
    return true;
}

void Ragdoll::activate(Radion::Scene& scene, const std::vector<glm::mat4>& globalPose,
                       const std::vector<Radion::LocalPose>& localPose, const glm::mat4& ownerWorld)
{
    if (!mValid || mActive)
        return;

    mScene = &scene;
    mOwnerWorld = ownerWorld;
    mConeTwistJoints.clear();
    mHingeJoints.clear();

    const glm::quat ownerOrientation = transformOrientation(ownerWorld);

    auto worldMatrix = [&](s32 bone) -> glm::mat4
    {
        return ownerWorld * globalPose[static_cast<usize>(bone)];
    };
    auto worldPosition = [&](s32 bone) -> glm::vec3
    {
        return glm::vec3(worldMatrix(bone)[3]);
    };

    std::array<glm::vec3, static_cast<usize>(RagdollPart::Count)> jointPosition{};
    std::array<glm::vec3, static_cast<usize>(RagdollPart::Count)> segmentAxis{};

    for (usize i = 0; i < mParts.size(); ++i)
    {
        Part& p = mParts[i];
        if (!p.resolved())
            continue;

        const glm::vec3 nearPosition = worldPosition(p.boneIndex);
        const glm::vec3 farPosition = p.farBoneIndex >= 0 ? worldPosition(p.farBoneIndex)
                                                          : nearPosition + glm::vec3(0.0f, 0.2f, 0.0f);
        const glm::vec3 headSpanPosition =
            p.headSpanBoneIndex >= 0 ? worldPosition(p.headSpanBoneIndex) : farPosition;

        // The joint that ties this part to its parent always anchors at the
        // real skeletal joint position, whatever localOffset shifts the
        // VISUAL/collision shape to - a hinge or point joint moving with the
        // shape would pull the whole limb off the bone it is meant to track.
        jointPosition[i] = nearPosition;
        segmentAxis[i] = glm::length(farPosition - nearPosition) > 1.0e-5f
            ? glm::normalize(farPosition - nearPosition)
            : glm::vec3(0.0f, 1.0f, 0.0f);

        glm::mat4 placementTransform;
        glm::mat4 segmentTransform;
        const f32 mass = anatomicalMass(static_cast<RagdollPart>(i));
        f32 density = p.profile.density;
        CollisionShape* shape = computePlacement(p, nearPosition, farPosition, headSpanPosition,
                                                 ownerOrientation, mass, placementTransform,
                                                 segmentTransform, density);
        // Both derived, not authored - see PartProfile's own comment. Cached
        // back into the profile so the inspector can report them.
        p.profile.mass = mass;
        p.profile.density = density;

        RigidBody& body = p.rigidBody;
        body.setBodyType(BodyType::Dynamic);
        body.setMass(mass);
        body.setInertiaTensor(shape->inertia(mass));
        body.setPosition(glm::vec3(placementTransform[3]));
        body.setOrientation(glm::quat_cast(placementTransform));
        body.setVelocity(glm::vec3(0.0f));
        body.setAngularVelocity(glm::vec3(0.0f));
        body.setDamping(0.999f, 0.995f);
        body.calculateDerivedData();
        body.setAwake(true);

        body.setShape(shape);
        body.setFriction(0.7f);
        body.setRestitution(0.05f);
        body.setFilter(mFilter); // fixed up below, once every part's shape/pose is known
        scene.addBody(body);

        // Fixed for the body's whole simulated life: where the animated
        // bone sat relative to the body frame we just chose for it.
        p.attachmentLocal = glm::inverse(body.transform()) * worldMatrix(p.boneIndex);

        glm::mat4 chain(1.0f);
        for (auto it = p.parentChain.rbegin(); it != p.parentChain.rend(); ++it)
            chain = chain * composeLocal(localPose[static_cast<usize>(*it)]);
        p.parentChainLocal = chain;
    }

    // See allocateSelfCollisionGroupBit()'s own comment: every part shares
    // this one bit as its group, and that same bit is subtracted out of
    // mFilter.mask (the caller's own setCollisionMask() included, so a
    // ragdoll told to ignore some category still ignores it) - no part of
    // this ragdoll ever collides with any other part of it, and every part
    // still collides with everything else exactly as mFilter.mask says to.
    mSelfCollisionGroupBit = allocateSelfCollisionGroupBit();
    const CollisionFilter partFilter{mSelfCollisionGroupBit,
                                     mFilter.mask & ~mSelfCollisionGroupBit};
    for (usize i = 0; i < mParts.size(); ++i)
        if (mParts[i].resolved())
            mParts[i].rigidBody.setFilter(partFilter);

    const glm::vec3 lateral = ownerOrientation * glm::vec3(1.0f, 0.0f, 0.0f);
    // Cross a limb's OWN segment direction with a stable body reference that
    // is never parallel to it - forward, this engine's own convention (-Z,
    // Scene.cpp's own forwardAxis) - rather than lateral itself: lateral is
    // parallel to a T-pose arm (both run along the body's own left-right
    // axis, measured in diagnosticCheckHingeAxisAlignment() at dot()==1.0),
    // which makes `lateral` alone a pivot around the limb's own length for
    // an arm, not a hinge across it - the [0,2.4]/[-2.4,0] limit then
    // applies to a rotation with no anatomical meaning, which is the arms-
    // only "rolling" the ragdoll shows. For a leg (segment roughly vertical,
    // perpendicular to both lateral and forward) this reduces to exactly
    // `lateral` again, unchanged from what already worked for knees.
    const glm::vec3 forward = ownerOrientation * glm::vec3(0.0f, 0.0f, -1.0f);

    for (usize i = 0; i < mParts.size(); ++i)
    {
        Part& p = mParts[i];
        if (!p.resolved() || p.parentPart == RagdollPart::Count)
            continue;
        Part& parentP = part(p.parentPart);
        const RagdollPart thisPart = static_cast<RagdollPart>(i);

        if (isLowerLimb(thisPart))
        {
            // Cross of the parent and child segments, with a perpendicular of
            // the parent as the fallback: the elbow's own bend plane, exactly
            // what ragdoll_character/main.cpp:110-118 computes. A straight
            // limb makes that cross degenerate, and the fallback has to stay
            // perpendicular to the bone - `lateral` runs ALONG a T-pose arm,
            // which turns the hinge into a pivot about the bone's own length
            // and leaves the [0, 2.4] limit with nothing anatomical to hold.
            const glm::vec3 parentSegment = segmentAxis[static_cast<usize>(p.parentPart)];
            const glm::vec3 preferredAxis = glm::cross(parentSegment, forward);
            glm::vec3 axis = glm::cross(parentSegment, segmentAxis[i]);
            if (glm::length(axis) <= 1.0e-4f)
                axis = preferredAxis;
            // A slightly pre-bent animation gives parent x child the same
            // plane normal but with either sign depending on the pose. Make
            // that sign deterministic against the character's forward
            // frame, otherwise the same authored one-sided knee range can
            // point backward in one pose and forward in another.
            if (glm::length(axis) > 1.0e-4f && glm::length(preferredAxis) > 1.0e-4f &&
                glm::dot(axis, preferredAxis) < 0.0f)
                axis = -axis;
            if (glm::length(axis) <= 1.0e-4f)
                axis = glm::cross(parentSegment, lateral);
            axis = glm::normalize(axis);
            mHingeJoints.emplace_back(parentP.rigidBody, p.rigidBody, jointPosition[i], axis);
            mHingeJoints.back().setLimits(p.profile.hingeMinAngle, p.profile.hingeMaxAngle);
            mScene->addJoint(&mHingeJoints.back());
        }
        else
        {
            const glm::vec3 anchor = thisPart == RagdollPart::Head && p.farBoneIndex >= 0
                ? worldPosition(p.farBoneIndex)
                : jointPosition[i];
            const glm::vec3 twistAxis = segmentAxis[i];
            mConeTwistJoints.emplace_back(parentP.rigidBody, p.rigidBody, anchor, twistAxis, lateral);
            mConeTwistJoints.back().setSwingLimits(p.profile.swingLimitY, p.profile.swingLimitZ);
            mConeTwistJoints.back().setTwistLimits(p.profile.twistMinAngle, p.profile.twistMaxAngle);
            mScene->addJoint(&mConeTwistJoints.back());
        }
    }

    // A ten-body chain of ConeTwist/Hinge joints needs more solver iterations
    // than the box stacks Scene's own defaults (ContactSolver.h) are tuned
    // for - the same 16 velocity / 6 position both proven-stable ragdoll
    // demos (ragdoll_character, zombie_encounter) had to set by hand on their
    // own standalone PhysicsWorld. Requested here rather than raised as a new
    // global default: most scenes have no ragdoll in them and should not pay
    // for one (see Scene::requestSolverIterations()'s own comment). Released
    // in deactivate(), symmetric with mScene.
    mSolverToken = mScene->requestSolverIterations(16u, 6u);

    mActive = true;
}

void Ragdoll::deactivate()
{
    if (mActive && mScene)
    {
        for (Part& p : mParts)
            if (p.rigidBody.scene())
                mScene->removeBody(p.rigidBody);
        for (ConeTwistJoint& joint : mConeTwistJoints)
            mScene->removeJoint(&joint);
        for (HingeJoint& joint : mHingeJoints)
            mScene->removeJoint(&joint);
        mScene->releaseSolverIterations(mSolverToken);
    }
    if (mSelfCollisionGroupBit != 0)
        releaseSelfCollisionGroupBit(mSelfCollisionGroupBit);
    mConeTwistJoints.clear();
    mHingeJoints.clear();
    mScene = nullptr;
    mSolverToken = 0;
    mSelfCollisionGroupBit = 0;
    mActive = false;
}

void Ragdoll::moveWithOwner(const glm::mat4& ownerWorld)
{
    if (!mActive)
    {
        mOwnerWorld = ownerWorld;
        return;
    }

    const glm::vec3 oldPosition(mOwnerWorld[3]);
    const glm::vec3 newPosition(ownerWorld[3]);
    const glm::quat oldOrientation = transformOrientation(mOwnerWorld);
    glm::quat newOrientation = transformOrientation(ownerWorld);
    // q and -q are the same rotation. Keeping them in the same hemisphere
    // avoids manufacturing a sign-only delta when an upstream transform
    // decomposition happens to choose the other representation.
    if (glm::dot(oldOrientation, newOrientation) < 0.0f)
        newOrientation = -newOrientation;

    const glm::quat deltaOrientation =
        glm::normalize(newOrientation * glm::conjugate(oldOrientation));
    const glm::vec3 translationDelta = newPosition - oldPosition;
    const f32 orientationAlignment = glm::abs(glm::dot(oldOrientation, newOrientation));
    if (glm::dot(translationDelta, translationDelta) <= 1.0e-12f &&
        orientationAlignment >= 1.0f - 1.0e-6f)
    {
        mOwnerWorld = ownerWorld;
        return;
    }

    // This mirrors Jolt Ragdoll::SetPose / BodyInterface::
    // SetPositionAndRotation and Bullet's setCenterOfMassTransform: bodies
    // are teleported as bodies, never driven toward the new pose with a
    // constraint-breaking velocity. Rotating every world-space velocity by
    // the same frame delta preserves the motion the doll already had.
    for (Part& p : mParts)
    {
        if (!p.resolved())
            continue;
        RigidBody& body = p.rigidBody;
        body.setPosition(newPosition + deltaOrientation * (body.position() - oldPosition));
        body.setOrientation(glm::normalize(deltaOrientation * body.orientation()));
        body.setVelocity(deltaOrientation * body.velocity());
        body.setAngularVelocity(deltaOrientation * body.angularVelocity());
        body.setAwake(true);
    }
    // Jolt's Ragdoll::ResetWarmStart() does the same after a SetPose-style
    // teleport. In particular, each joint's cached linear impulse is in
    // world space; applying it unchanged after rotating the whole doll would
    // create the kick this operation exists to avoid.
    for (HingeJoint& joint : mHingeJoints)
        joint.resetWarmStart();
    for (ConeTwistJoint& joint : mConeTwistJoints)
        joint.resetWarmStart();
    mOwnerWorld = ownerWorld;
}

void Ragdoll::writePose(std::vector<Radion::LocalPose>& localPose) const
{
    writePose(localPose, mOwnerWorld);
}

void Ragdoll::writePose(std::vector<Radion::LocalPose>& localPose,
                        const glm::mat4& ownerWorld) const
{
    if (!mActive)
        return;

    // Identity for every slot, not left default-constructed: a part
    // mWriteOrder skips (unresolved, or - in principle unreachable, see
    // resolveHierarchy()'s own comment - left out of a broken topological
    // sort) must still read as a harmless identity if some other part's
    // parentPart ever names it, never as whatever glm::mat4's own
    // default constructor happens to leave on the stack.
    std::array<glm::mat4, static_cast<usize>(RagdollPart::Count)> modelOf;
    modelOf.fill(glm::mat4(1.0f));
    const glm::mat4 invOwner = glm::inverse(ownerWorld);

    // mWriteOrder guarantees a part's parentPart was already placed into
    // modelOf by the time this part is reached - see its own comment on
    // resolveHierarchy() for why walking 0..Count in enum order cannot
    // promise that once a part's parent has been reassigned away from the
    // anatomical Hips-rooted default.
    for (RagdollPart part : mWriteOrder)
    {
        const usize i = static_cast<usize>(part);
        const Part& p = mParts[i];
        if (p.boneIndex < 0 || static_cast<usize>(p.boneIndex) >= localPose.size())
            continue;

        const glm::mat4 boneWorld = p.rigidBody.transform() * p.attachmentLocal;
        const glm::mat4 boneModel = invOwner * boneWorld;
        modelOf[i] = boneModel;

        const glm::mat4 parentModel =
            p.parentPart == RagdollPart::Count ? glm::mat4(1.0f) : modelOf[static_cast<usize>(p.parentPart)];
        const glm::mat4 local = glm::inverse(p.parentChainLocal) * glm::inverse(parentModel) * boneModel;

        Radion::LocalPose pose;
        glm::vec3 skew;
        glm::vec4 perspective;
        if (!glm::decompose(local, pose.scale, pose.rotation, pose.position, skew, perspective))
            continue;
        pose.rotation = glm::normalize(pose.rotation);
        localPose[static_cast<usize>(p.boneIndex)] = pose;
    }
}

} // namespace Radion::Physics
