#include "PCH.h"

#include "Skeleton.h"

#include "ByteArray.h"
#include "FileSystem.h"
#include "RadionFormat.h"

#include <cctype>
#include <cstring>
#include <initializer_list>
#include <limits>

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtx/matrix_decompose.hpp>

namespace Radion
{

namespace
{

glm::quat nlerp(const glm::quat& from, glm::quat to, f32 amount)
{
    if (glm::dot(from, to) < 0.0f)
        to = -to;
    return glm::normalize(from * (1.0f - amount) + to * amount);
}

// Tail match on a bone name, case-insensitive, only across a name-part
// boundary (":"/"_" or the start of the string) - what makes an armature
// prefix like "mixamorig:" (or none at all) not matter, without also letting
// "LeftArm" match inside some other bone's "...LeftArmTwist". The suffix is
// always a whole part name including the side, never half of one:
// "LeftUpLeg" matches "mixamorig:LeftUpLeg", while "UpLeg" does not, because
// the character before it is then the "t" of "Left" rather than a boundary.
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

// A locomotion/action clip's Hips track should sit at roughly the same
// height as every other clip sharing this skeleton - that is what the
// FbxImporter in-place conversion pins it to (FbxImporter.cpp, the
// "!keepRootMotion" block). A clip whose Hips baseline drifts far from the
// rest of the set is either missing that conversion (imported with root
// motion kept by mistake) or ends on a pose far off the character's own
// standing height - either way the character visibly steps up or down when
// switching into that clip, so this is caught here once, for every set,
// instead of an artist spotting a floating/sunken character per demo.
constexpr f32 kHipsHeightMismatchThreshold = 8.0f; // asset-space units (cm for a Mixamo rig)

f32 lowestTrackHeight(const AnimationClip& clip, s32 boneIndex)
{
    for (const BoneTrack& track : clip.tracks())
    {
        if (track.bone != boneIndex || track.positions.empty())
            continue;
        f32 lowest = track.positions.front().y;
        for (const glm::vec3& position : track.positions)
            lowest = glm::min(lowest, position.y);
        return lowest;
    }
    return std::numeric_limits<f32>::quiet_NaN();
}

void warnOnHipsHeightMismatch(const std::string& skeletonFile, const Skeleton& skeleton,
                              const std::vector<std::string>& animationFiles,
                              const std::vector<AnimationClip>& clips)
{
    const s32 hips = findBoneBySuffix(skeleton, "Hips");
    if (hips < 0)
        return;

    f32 referenceHeight = std::numeric_limits<f32>::quiet_NaN();
    std::string referenceFile;
    for (usize i = 0; i < clips.size(); ++i)
    {
        const f32 height = lowestTrackHeight(clips[i], hips);
        if (std::isnan(height))
            continue;
        if (std::isnan(referenceHeight))
        {
            referenceHeight = height;
            referenceFile = animationFiles[i];
            continue;
        }
        if (glm::abs(height - referenceHeight) > kHipsHeightMismatchThreshold)
            Log::warning(
                "AnimationManager: '%s' Hips baseline (%.2f) differs from '%s' (%.2f) by "
                "more than %.1f in skeleton '%s' - one of these clips likely was not "
                "generated \"in place\", the character will visibly step up/down "
                "switching into it",
                animationFiles[i].c_str(), height, referenceFile.c_str(), referenceHeight,
                kHipsHeightMismatchThreshold, skeletonFile.c_str());
    }
}

} // namespace

bool Skeleton::empty() const
{
    return mBones.empty();
}
u32 Skeleton::boneCount() const
{
    return static_cast<u32>(mBones.size());
}
const Bone& Skeleton::bone(u32 index) const
{
    return mBones[index];
}

s32 Skeleton::findBone(const char* name) const
{
    if (!name)
        return -1;
    for (usize i = 0; i < mBones.size(); ++i)
        if (mBones[i].name == name)
            return static_cast<s32>(i);
    return -1;
}

s32 Skeleton::humanoidBone(HumanoidBone role) const
{
    if (role >= HumanoidBone::Count)
        return -1;
    return mHumanoidBones[static_cast<usize>(role)];
}

HumanoidBone Skeleton::humanoidRole(s32 bone) const
{
    if (bone < 0)
        return HumanoidBone::Count;
    for (usize i = 0; i < static_cast<usize>(HumanoidBone::Count); ++i)
        if (mHumanoidBones[i] == bone)
            return static_cast<HumanoidBone>(i);
    return HumanoidBone::Count;
}

bool Skeleton::isHumanoid() const
{
    return mHumanoidBones[static_cast<usize>(HumanoidBone::Hips)] >= 0 &&
           mHumanoidBones[static_cast<usize>(HumanoidBone::Head)] >= 0 &&
           mHumanoidBones[static_cast<usize>(HumanoidBone::LeftUpperLeg)] >= 0 &&
           mHumanoidBones[static_cast<usize>(HumanoidBone::RightUpperLeg)] >= 0;
}

void Skeleton::resolveHumanoidBones()
{
    for (usize i = 0; i < static_cast<usize>(HumanoidBone::Count); ++i)
        mHumanoidBones[i] = -1;

    struct RoleSuffixes
    {
        HumanoidBone role;
        std::initializer_list<const char*> suffixes;
    };

    // Every suffix is a whole part name: the side is part of what is matched,
    // which is what keeps a left bone out of a right role on rigs that name
    // the side as a prefix ("LeftUpLeg") as well as those that suffix it
    // ("Leg_L").
    static const RoleSuffixes kRoles[] = {
        {HumanoidBone::Hips, {"Hips", "Pelvis"}},
        {HumanoidBone::Spine, {"Spine2", "Spine1", "Spine", "Chest"}},
        {HumanoidBone::Neck, {"Neck"}},
        {HumanoidBone::Head, {"Head"}},
        {HumanoidBone::LeftUpperArm, {"LeftArm", "LeftUpperArm", "UpperArm_L", "Arm_L"}},
        {HumanoidBone::LeftLowerArm, {"LeftForeArm", "LeftLowerArm", "LowerArm_L", "ForeArm_L"}},
        {HumanoidBone::LeftHand, {"LeftHand", "Hand_L"}},
        {HumanoidBone::RightUpperArm, {"RightArm", "RightUpperArm", "UpperArm_R", "Arm_R"}},
        {HumanoidBone::RightLowerArm, {"RightForeArm", "RightLowerArm", "LowerArm_R", "ForeArm_R"}},
        {HumanoidBone::RightHand, {"RightHand", "Hand_R"}},
        {HumanoidBone::LeftUpperLeg,
         {"LeftUpLeg", "LeftUpperLeg", "LeftThigh", "UpLeg_L", "UpperLeg_L", "Thigh_L"}},
        {HumanoidBone::LeftLowerLeg,
         {"LeftLeg", "LeftLowerLeg", "LeftCalf", "LeftShin", "Leg_L", "LowerLeg_L", "Calf_L"}},
        {HumanoidBone::LeftFoot, {"LeftFoot", "Foot_L"}},
        {HumanoidBone::RightUpperLeg,
         {"RightUpLeg", "RightUpperLeg", "RightThigh", "UpLeg_R", "UpperLeg_R", "Thigh_R"}},
        {HumanoidBone::RightLowerLeg,
         {"RightLeg", "RightLowerLeg", "RightCalf", "RightShin", "Leg_R", "LowerLeg_R", "Calf_R"}},
        {HumanoidBone::RightFoot, {"RightFoot", "Foot_R"}},
    };

    for (const RoleSuffixes& entry : kRoles)
        mHumanoidBones[static_cast<usize>(entry.role)] = findBoneAnyOf(*this, entry.suffixes);

    // A rig whose upper and lower leg resolved to the same bone has matched
    // one of them by half a name; neither is trustworthy, so drop the pair
    // rather than constrain the wrong joint.
    struct LegPair
    {
        HumanoidBone upper;
        HumanoidBone lower;
    };
    static const LegPair kLegs[] = {
        {HumanoidBone::LeftUpperLeg, HumanoidBone::LeftLowerLeg},
        {HumanoidBone::RightUpperLeg, HumanoidBone::RightLowerLeg},
    };
    for (const LegPair& leg : kLegs)
    {
        s32& upper = mHumanoidBones[static_cast<usize>(leg.upper)];
        s32& lower = mHumanoidBones[static_cast<usize>(leg.lower)];
        if (upper >= 0 && upper == lower)
        {
            upper = -1;
            lower = -1;
        }
    }
}

bool Skeleton::addBone(const std::string& name, s32 parent, const glm::mat4& bindLocal,
                       const glm::mat4& inverseBind)
{
    if (name.empty() || parent < -1 || parent >= 65535 || findBone(name.c_str()) >= 0)
        return false;
    mBones.push_back({name, parent, bindLocal, inverseBind});
    return true;
}

bool Skeleton::finalize()
{
    mOrder.clear();
    mOrder.reserve(mBones.size());
    std::vector<bool> placed(mBones.size(), false);
    bool progress = true;
    while (mOrder.size() < mBones.size() && progress)
    {
        progress = false;
        for (usize i = 0; i < mBones.size(); ++i)
        {
            if (placed[i])
                continue;
            const s32 parent = mBones[i].parent;
            if (parent >= static_cast<s32>(mBones.size()) || parent == static_cast<s32>(i))
                return false;
            if (parent < 0 || placed[static_cast<usize>(parent)])
            {
                placed[i] = true;
                mOrder.push_back(static_cast<u16>(i));
                progress = true;
            }
        }
    }
    if (mOrder.size() != mBones.size())
        return false;
    resolveHumanoidBones();
    return true;
}

void Skeleton::bindPose(std::vector<LocalPose>& pose) const
{
    pose.resize(mBones.size());
    for (usize i = 0; i < mBones.size(); ++i)
    {
        glm::vec3 skew;
        glm::vec4 perspective;
        if (!glm::decompose(mBones[i].bindLocal, pose[i].scale, pose[i].rotation, pose[i].position,
                            skew, perspective))
        {
            pose[i] = LocalPose();
            continue;
        }
        pose[i].rotation = glm::normalize(pose[i].rotation);
    }
}

void Skeleton::evaluate(const std::vector<LocalPose>& localPose, std::vector<glm::mat4>& globalPose,
                        std::vector<glm::mat4>& palette) const
{
    if (localPose.size() != mBones.size() || mOrder.size() != mBones.size())
        return;
    globalPose.resize(mBones.size());
    palette.resize(mBones.size());
    for (u16 index : mOrder)
    {
        const LocalPose& pose = localPose[index];
        const glm::mat4 local = glm::translate(glm::mat4(1.0f), pose.position) *
                                glm::mat4_cast(pose.rotation) *
                                glm::scale(glm::mat4(1.0f), pose.scale);
        const s32 parent = mBones[index].parent;
        globalPose[index] = parent >= 0 ? globalPose[static_cast<usize>(parent)] * local : local;
        palette[index] = globalPose[index] * mBones[index].inverseBind;
    }
}

// ------------------------------------------------------------ inverse kinematics

namespace
{

glm::mat4 composeLocal(const LocalPose& pose)
{
    // The same composition Skeleton::evaluate() uses - the solver writes back
    // into localPose, so it has to rebuild world matrices exactly the way the
    // evaluate step would, or the pose it hands back would not match itself.
    return glm::translate(glm::mat4(1.0f), pose.position) * glm::mat4_cast(pose.rotation) *
           glm::scale(glm::mat4(1.0f), pose.scale);
}

bool decomposeLocal(const glm::mat4& matrix, LocalPose& out)
{
    glm::vec3 skew;
    glm::vec4 perspective;
    if (!glm::decompose(matrix, out.scale, out.rotation, out.position, skew, perspective))
        return false;
    out.rotation = glm::normalize(out.rotation);
    return true;
}

glm::vec3 translationOf(const glm::mat4& matrix)
{
    return glm::vec3(matrix[3]);
}

// acos of the dot product, clamped - the reference's XMScalarACos does the
// clamp itself, and without it a dot product a hair past 1.0 from rounding
// returns NaN and poisons the whole chain.
f32 angleBetweenNormals(const glm::vec3& a, const glm::vec3& b)
{
    return std::acos(glm::clamp(glm::dot(a, b), -1.0f, 1.0f));
}

glm::quat shortestArc(const glm::vec3& from, const glm::vec3& to)
{
    const glm::vec3 axis = glm::cross(from, to);
    if (glm::dot(axis, axis) > 1e-12f)
        return glm::normalize(
            glm::angleAxis(angleBetweenNormals(from, to), glm::normalize(axis)));

    if (glm::dot(from, to) >= 0.0f)
        return glm::quat(1.0f, 0.0f, 0.0f, 0.0f);

    // Anti-parallel vectors need a stable 180-degree axis. Choosing the
    // least parallel basis keeps the cross product away from zero.
    const glm::vec3 absolute = glm::abs(from);
    const glm::vec3 basis =
        absolute.x <= absolute.y && absolute.x <= absolute.z
            ? glm::vec3(1.0f, 0.0f, 0.0f)
            : (absolute.y <= absolute.z ? glm::vec3(0.0f, 1.0f, 0.0f)
                                       : glm::vec3(0.0f, 0.0f, 1.0f));
    return glm::normalize(
        glm::angleAxis(glm::pi<f32>(), glm::normalize(glm::cross(from, basis))));
}

bool rotateBoneWorld(const Skeleton& skeleton, s32 bone, const glm::quat& delta,
                     std::vector<LocalPose>& localPose, std::vector<glm::mat4>& globalPose)
{
    const glm::mat4& currentWorld = globalPose[static_cast<usize>(bone)];
    glm::vec3 scale;
    glm::quat rotation;
    glm::vec3 translation;
    glm::vec3 skew;
    glm::vec4 perspective;
    if (!glm::decompose(currentWorld, scale, rotation, translation, skew, perspective))
        return false;

    rotation = glm::normalize(delta * glm::normalize(rotation));
    const glm::mat4 rotatedWorld = glm::translate(glm::mat4(1.0f), translation) *
                                   glm::mat4_cast(rotation) *
                                   glm::scale(glm::mat4(1.0f), scale);
    const s32 parent = skeleton.bone(static_cast<u32>(bone)).parent;
    const glm::mat4 local =
        parent >= 0 ? glm::inverse(globalPose[static_cast<usize>(parent)]) * rotatedWorld
                    : rotatedWorld;
    LocalPose updated;
    if (!decomposeLocal(local, updated))
        return false;
    localPose[static_cast<usize>(bone)] = updated;
    globalPose[static_cast<usize>(bone)] = rotatedWorld;
    return true;
}

// Analytic two-bone solve for limbs. Wicked's generic constrained CCD relies
// on DirectXMath row-vector/quaternion conventions and only limits how much a
// joint rotates per pass; it does not define a knee/elbow plane. Ported to a
// persistent editor pose, that lets the joint choose either side and twist.
// A two-bone limb has a closed-form answer: preserve the bend plane from the
// source pose, place the middle joint with the cosine rule, then rotate the
// root and middle joints exactly once.
bool solveTwoBone(const Skeleton& skeleton, const IKChain& chain, const glm::vec3& target,
                  std::vector<LocalPose>& localPose, std::vector<glm::mat4>& globalPose)
{
    if (chain.length != 2)
        return false;

    const s32 tip = chain.tipBone;
    const s32 joint = skeleton.bone(static_cast<u32>(tip)).parent;
    if (joint < 0)
        return false;
    const s32 root = skeleton.bone(static_cast<u32>(joint)).parent;
    if (root < 0)
        return false;

    const glm::vec3 rootPosition = translationOf(globalPose[static_cast<usize>(root)]);
    const glm::vec3 jointPosition = translationOf(globalPose[static_cast<usize>(joint)]);
    const glm::vec3 tipPosition = translationOf(globalPose[static_cast<usize>(tip)]);
    const glm::vec3 upper = jointPosition - rootPosition;
    const glm::vec3 lower = tipPosition - jointPosition;
    const f32 upperLength = glm::length(upper);
    const f32 lowerLength = glm::length(lower);
    if (upperLength <= 1e-6f || lowerLength <= 1e-6f)
        return false;

    glm::vec3 toTarget = target - rootPosition;
    f32 targetDistance = glm::length(toTarget);
    glm::vec3 targetDirection;
    if (targetDistance > 1e-6f)
        targetDirection = toTarget / targetDistance;
    else
    {
        const glm::vec3 currentDirection = tipPosition - rootPosition;
        if (glm::dot(currentDirection, currentDirection) <= 1e-12f)
            return false;
        targetDirection = glm::normalize(currentDirection);
        targetDistance = 0.0f;
    }

    f32 minimumReach = glm::abs(upperLength - lowerLength) + 1e-5f;
    const IKConstraint& knee = chain.constraints[0];
    if (knee.enabled)
    {
        // Link zero is the knee/elbow. Its largest signed allowance is the
        // maximum flexion away from a straight limb.
        const glm::vec3 allowance =
            glm::max(glm::abs(knee.minimum), glm::abs(knee.maximum));
        const f32 maximumBend = glm::clamp(
            glm::max(allowance.x, glm::max(allowance.y, allowance.z)), 0.0f,
            glm::pi<f32>() - 1e-4f);
        const f32 limitedReachSquared = upperLength * upperLength + lowerLength * lowerLength +
                                        2.0f * upperLength * lowerLength * std::cos(maximumBend);
        minimumReach = glm::max(minimumReach, std::sqrt(glm::max(0.0f, limitedReachSquared)));
    }
    const f32 maximumReach = upperLength + lowerLength - 1e-5f;
    minimumReach = glm::min(minimumReach, maximumReach);
    const f32 reach = glm::clamp(targetDistance, minimumReach, maximumReach);
    const glm::vec3 effectiveTarget = rootPosition + targetDirection * reach;

    // Preserve which side the knee/elbow occupied in the source pose. This
    // is the missing pole direction in the old port and is what prevents a
    // small foot drag from snapping the knee behind the character.
    const glm::vec3 currentSpan = tipPosition - rootPosition;
    const glm::vec3 currentDirection = glm::dot(currentSpan, currentSpan) > 1e-12f
                                           ? glm::normalize(currentSpan)
                                           : targetDirection;
    const glm::vec3 currentBend = upper - currentDirection * glm::dot(upper, currentDirection);
    glm::vec3 planeNormal = glm::cross(upper, lower);
    planeNormal -= targetDirection * glm::dot(planeNormal, targetDirection);
    if (glm::dot(planeNormal, planeNormal) <= 1e-10f)
    {
        // Perfectly straight limbs have no geometric plane. Prefer the axis
        // enabled by the knee constraint, transformed from joint-local to
        // pose space; otherwise choose a deterministic perpendicular.
        glm::vec3 localAxis(1.0f, 0.0f, 0.0f);
        u32 hingeAxis = 0;
        if (knee.enabled)
        {
            const glm::vec3 allowance =
                glm::max(glm::abs(knee.minimum), glm::abs(knee.maximum));
            if (allowance.y > allowance.x && allowance.y >= allowance.z)
            {
                localAxis = glm::vec3(0.0f, 1.0f, 0.0f);
                hingeAxis = 1;
            }
            else if (allowance.z > allowance.x && allowance.z > allowance.y)
            {
                localAxis = glm::vec3(0.0f, 0.0f, 1.0f);
                hingeAxis = 2;
            }
        }
        planeNormal = glm::mat3(globalPose[static_cast<usize>(joint)]) * localAxis;
        if (knee.enabled && glm::abs(knee.minimum[static_cast<int>(hingeAxis)]) >
                                glm::abs(knee.maximum[static_cast<int>(hingeAxis)]))
            planeNormal = -planeNormal;
        planeNormal -= targetDirection * glm::dot(planeNormal, targetDirection);
        if (glm::dot(planeNormal, planeNormal) <= 1e-10f)
            planeNormal = glm::cross(targetDirection,
                                     glm::abs(targetDirection.x) < 0.8f
                                         ? glm::vec3(1.0f, 0.0f, 0.0f)
                                         : glm::vec3(0.0f, 1.0f, 0.0f));
    }
    planeNormal = glm::normalize(planeNormal);
    glm::vec3 bendDirection = glm::normalize(glm::cross(targetDirection, planeNormal));
    if (glm::dot(currentBend, currentBend) > 1e-10f &&
        glm::dot(bendDirection, currentBend) < 0.0f)
        bendDirection = -bendDirection;

    const f32 distanceAlong =
        (reach * reach + upperLength * upperLength - lowerLength * lowerLength) /
        (2.0f * reach);
    const f32 bendHeight =
        std::sqrt(glm::max(0.0f, upperLength * upperLength - distanceAlong * distanceAlong));
    const glm::vec3 desiredJoint =
        rootPosition + targetDirection * distanceAlong + bendDirection * bendHeight;

    const glm::quat rootDelta =
        shortestArc(glm::normalize(upper), glm::normalize(desiredJoint - rootPosition));
    if (!rotateBoneWorld(skeleton, root, rootDelta, localPose, globalPose))
        return false;
    globalPose[static_cast<usize>(joint)] =
        globalPose[static_cast<usize>(root)] * composeLocal(localPose[static_cast<usize>(joint)]);
    globalPose[static_cast<usize>(tip)] =
        globalPose[static_cast<usize>(joint)] * composeLocal(localPose[static_cast<usize>(tip)]);

    const glm::vec3 movedJoint = translationOf(globalPose[static_cast<usize>(joint)]);
    const glm::vec3 movedTip = translationOf(globalPose[static_cast<usize>(tip)]);
    const glm::vec3 movedLower = movedTip - movedJoint;
    const glm::vec3 desiredLower = effectiveTarget - movedJoint;
    if (glm::dot(movedLower, movedLower) <= 1e-12f ||
        glm::dot(desiredLower, desiredLower) <= 1e-12f)
        return true;
    const glm::quat jointDelta =
        shortestArc(glm::normalize(movedLower), glm::normalize(desiredLower));
    if (!rotateBoneWorld(skeleton, joint, jointDelta, localPose, globalPose))
        return true; // root was already solved; do not run CCD over it again
    globalPose[static_cast<usize>(tip)] =
        globalPose[static_cast<usize>(joint)] * composeLocal(localPose[static_cast<usize>(tip)]);
    return true;
}

} // namespace

IKConstraint IKConstraint::thigh()
{
    IKConstraint constraint;
    constraint.enabled = true;
    constraint.minimum = glm::vec3(glm::pi<f32>() * 0.6f, glm::pi<f32>() * 0.1f,
                                   glm::pi<f32>() * 0.1f);
    constraint.maximum = glm::vec3(glm::pi<f32>() * 0.1f, glm::pi<f32>() * 0.1f,
                                   glm::pi<f32>() * 0.1f);
    return constraint;
}

IKConstraint IKConstraint::knee()
{
    // Zero on two axes is what makes a knee a hinge instead of a ball joint.
    IKConstraint constraint;
    constraint.enabled = true;
    constraint.minimum = glm::vec3(0.0f);
    constraint.maximum = glm::vec3(glm::pi<f32>() * 0.8f, 0.0f, 0.0f);
    return constraint;
}

IKConstraint IKConstraint::elbow()
{
    // Mixamo-style humanoids use local X as the forearm hinge. The two arms'
    // local X axes are mirrored in bind pose, so the same positive allowance
    // bends both elbows symmetrically instead of choosing an arbitrary plane.
    IKConstraint constraint;
    constraint.enabled = true;
    constraint.minimum = glm::vec3(0.0f);
    constraint.maximum = glm::vec3(glm::pi<f32>() * 0.85f, 0.0f, 0.0f);
    return constraint;
}

IKConstraint IKConstraint::inverted() const
{
    IKConstraint flipped = *this;
    flipped.minimum = maximum;
    flipped.maximum = minimum;
    return flipped;
}

u32 IKChain::applyHumanoidConstraints(const Skeleton& skeleton, bool kneeBendsBackwards)
{
    if (tipBone < 0 || static_cast<u32>(tipBone) >= skeleton.boneCount())
        return 0;

    u32 constrained = 0;
    // The solver's own walk: link 0 rotates the tip's parent, link 1 its
    // grandparent. The bone a link constrains is therefore the one being
    // rotated, which is the bone whose role decides the limits.
    s32 bone = skeleton.bone(static_cast<u32>(tipBone)).parent;
    const u32 linkCount = glm::min(length, MaxLinks);
    for (u32 link = 0; link < linkCount && bone >= 0; ++link)
    {
        switch (skeleton.humanoidRole(bone))
        {
        case HumanoidBone::LeftUpperLeg:
        case HumanoidBone::RightUpperLeg:
            constraints[link] = kneeBendsBackwards ? IKConstraint::thigh().inverted()
                                                   : IKConstraint::thigh();
            ++constrained;
            break;
        case HumanoidBone::LeftLowerLeg:
        case HumanoidBone::RightLowerLeg:
            constraints[link] = kneeBendsBackwards ? IKConstraint::knee().inverted()
                                                   : IKConstraint::knee();
            ++constrained;
            break;
        case HumanoidBone::LeftLowerArm:
        case HumanoidBone::RightLowerArm:
            constraints[link] = IKConstraint::elbow();
            ++constrained;
            break;
        default:
            break;
        }
        bone = skeleton.bone(static_cast<u32>(bone)).parent;
    }
    return constrained;
}

void IKSolver::solve(const Skeleton& skeleton, const IKChain& chain,
                     const glm::mat4& ownerTransform, std::vector<LocalPose>& localPose,
                     std::vector<glm::mat4>& globalPose)
{
    const u32 boneCount = skeleton.boneCount();
    if (!chain.enabled || chain.tipBone < 0 || static_cast<u32>(chain.tipBone) >= boneCount)
        return;
    if (localPose.size() != boneCount || globalPose.size() != boneCount)
        return;
    if (chain.length == 0 || chain.iterations == 0)
        return;

    // The pose lives in the owner's space, the target arrives in world space -
    // one conversion here rather than at every call site.
    const glm::mat4 toPoseSpace = glm::inverse(ownerTransform);
    const glm::vec3 target = glm::vec3(toPoseSpace * glm::vec4(chain.target, 1.0f));

    if (solveTwoBone(skeleton, chain, target, localPose, globalPose))
        return;

    const u32 linkCount = glm::min(chain.length, IKChain::MaxLinks);
    s32 stack[IKChain::MaxLinks] = {};

    for (u32 iteration = 0; iteration < chain.iterations; ++iteration)
    {
        s32 childBone = chain.tipBone;
        s32 parentBone = skeleton.bone(static_cast<u32>(chain.tipBone)).parent;

        for (u32 link = 0; link < linkCount; ++link)
        {
            stack[link] = childBone;

            // No parent left to rotate: the chain root, the reference's own
            // "chain root reached, exit".
            if (parentBone < 0 || static_cast<u32>(parentBone) >= boneCount)
                break;

            const glm::mat4& parentWorld = globalPose[static_cast<usize>(parentBone)];
            const glm::vec3 parentPosition = translationOf(parentWorld);
            const s32 grandParent = skeleton.bone(static_cast<u32>(parentBone)).parent;

            // The TIP, not the current child - CCD always aims the end
            // effector at the target, whichever link is being rotated.
            const glm::vec3 tipPosition =
                translationOf(globalPose[static_cast<usize>(chain.tipBone)]);

            const glm::vec3 toTip = tipPosition - parentPosition;
            const glm::vec3 toTarget = target - parentPosition;
            if (glm::dot(toTip, toTip) <= 1e-12f || glm::dot(toTarget, toTarget) <= 1e-12f)
            {
                // This joint cannot help, but an ancestor still can. Breaking
                // here used to abandon the whole CCD walk, so one singular
                // link prevented the hip/shoulder above it from moving.
                if (grandParent < 0)
                    break;
                childBone = parentBone;
                parentBone = grandParent;
                continue;
            }
            const glm::vec3 directionToTip = glm::normalize(toTip);
            const glm::vec3 directionToTarget = glm::normalize(toTarget);

            const IKConstraint& constraint = chain.constraints[link];
            glm::quat rotation;
            if (constraint.enabled)
            {
                // Constrained: one rotation PER AXIS rather than a single
                // shortest one, each limited and each divided by the
                // iteration count so the limit is a total spread over all
                // the passes, not a per-pass allowance.
                rotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                glm::mat4 axisFrame = parentWorld;
                const f32 iterationReciprocal = 1.0f / static_cast<f32>(chain.iterations);
                for (u32 axisIndex = 0; axisIndex < 3; ++axisIndex)
                {
                    glm::vec3 localAxis(0.0f);
                    localAxis[static_cast<int>(axisIndex)] = 1.0f;
                    const f32 axisMinimum = constraint.minimum[static_cast<int>(axisIndex)] *
                                            iterationReciprocal;
                    const f32 axisMaximum = constraint.maximum[static_cast<int>(axisIndex)] *
                                            iterationReciprocal;

                    const glm::vec3 axisWorld = glm::mat3(axisFrame) * localAxis;
                    if (glm::dot(axisWorld, axisWorld) <= 1e-12f)
                        continue;
                    const glm::vec3 axis = glm::normalize(axisWorld);

                    // Both directions flattened onto the plane the axis is
                    // normal to: what is left is the part of the rotation
                    // this axis is allowed to answer for.
                    const glm::vec3 flatTip =
                        directionToTip - axis * glm::dot(axis, directionToTip);
                    const glm::vec3 flatTarget =
                        directionToTarget - axis * glm::dot(axis, directionToTarget);
                    if (glm::dot(flatTip, flatTip) <= 1e-12f ||
                        glm::dot(flatTarget, flatTarget) <= 1e-12f)
                        continue;
                    const glm::vec3 projectedTip = glm::normalize(flatTip);
                    const glm::vec3 projectedTarget = glm::normalize(flatTarget);

                    f32 angle = angleBetweenNormals(projectedTip, projectedTarget);
                    if (glm::dot(glm::cross(projectedTip, projectedTarget), axis) < 0.0f)
                        angle = glm::two_pi<f32>() - glm::min(angle, axisMinimum);
                    else
                        angle = glm::min(angle, axisMaximum);

                    const glm::quat axisRotation = glm::normalize(glm::angleAxis(angle, axis));
                    // The reference's own order (`W = R(Q1) * W`, row-vector,
                    // so R applies before W) written for glm's column-vector
                    // convention, where that same order is `W * R`. Left as
                    // the reference has it on purpose: it reads like a
                    // local-space rotation where a world one would be
                    // expected, and changing it would change the result.
                    axisFrame = axisFrame * glm::mat4_cast(axisRotation);
                    rotation = rotation * axisRotation;
                }
                rotation = glm::normalize(rotation);
            }
            else
            {
                // Unconstrained: the shortest rotation that takes the tip
                // direction onto the target direction.
                const glm::vec3 axis = glm::cross(directionToTip, directionToTarget);
                if (glm::dot(axis, axis) <= 1e-12f)
                {
                    const f32 alignment = glm::dot(directionToTip, directionToTarget);
                    if (alignment >= 0.0f)
                    {
                        // This link is already aimed correctly. CCD still has
                        // to visit its ancestors: they may need to change the
                        // distance to the target even when this direction is
                        // exact.
                        if (grandParent < 0)
                            break;
                        childBone = parentBone;
                        parentBone = grandParent;
                        continue;
                    }

                    rotation = shortestArc(directionToTip, directionToTarget);
                }
                else
                {
                    rotation = glm::normalize(
                        glm::angleAxis(angleBetweenNormals(directionToTip, directionToTarget),
                                       glm::normalize(axis)));
                }
            }

            // Rotate the parent about its OWN position, keeping its
            // translation and scale: what the reference gets out of
            // ApplyTransform() + Rotate() + UpdateTransform(). glm's product
            // order is reversed from the reference's XMQuaternionMultiply
            // (which reads "local first, then Q"), so the world rotation
            // goes on the left here.
            glm::vec3 parentScale;
            glm::quat parentRotation;
            glm::vec3 parentTranslation;
            glm::vec3 skew;
            glm::vec4 perspective;
            if (!glm::decompose(parentWorld, parentScale, parentRotation, parentTranslation, skew,
                                perspective))
                break;
            parentRotation = glm::normalize(rotation * glm::normalize(parentRotation));

            const glm::mat4 rotatedWorld = glm::translate(glm::mat4(1.0f), parentTranslation) *
                                           glm::mat4_cast(parentRotation) *
                                           glm::scale(glm::mat4(1.0f), parentScale);

            // Back to local, against the grandparent - the reference's
            // MatrixTransform(inverse(parent_of_parent.world)) step, which it
            // skips when the parent is a root.
            const glm::mat4 newLocal =
                grandParent >= 0
                    ? glm::inverse(globalPose[static_cast<usize>(grandParent)]) * rotatedWorld
                    : rotatedWorld;

            LocalPose updated;
            if (!decomposeLocal(newLocal, updated))
                break;
            localPose[static_cast<usize>(parentBone)] = updated;
            globalPose[static_cast<usize>(parentBone)] = rotatedWorld;

            // Push the change back down every link already traversed, from
            // the rotated parent to the tip, so the next link up measures
            // against a pose that is consistent again.
            s32 propagationParent = parentBone;
            for (s32 index = static_cast<s32>(link); index >= 0; --index)
            {
                const s32 bone = stack[index];
                globalPose[static_cast<usize>(bone)] =
                    globalPose[static_cast<usize>(propagationParent)] *
                    composeLocal(localPose[static_cast<usize>(bone)]);
                propagationParent = bone;
            }

            if (grandParent < 0)
                break; // chain root reached

            childBone = parentBone;
            parentBone = grandParent;
        }
    }
}

const std::string& AnimationClip::name() const
{
    return mName;
}
void AnimationClip::setName(const std::string& name)
{
    mName = name;
}
f32 AnimationClip::duration() const
{
    return mDuration;
}
void AnimationClip::setDuration(f32 duration)
{
    mDuration = glm::max(duration, 0.0f);
}
std::vector<BoneTrack>& AnimationClip::tracks()
{
    return mTracks;
}
const std::vector<BoneTrack>& AnimationClip::tracks() const
{
    return mTracks;
}

void AnimationClip::sample(f32 time, std::vector<LocalPose>& pose) const
{
    for (const BoneTrack& track : mTracks)
    {
        if (track.bone < 0 || static_cast<usize>(track.bone) >= pose.size() || track.times.empty())
            continue;
        const usize count = glm::min(
            track.times.size(), glm::min(track.positions.size(),
                                         glm::min(track.rotations.size(), track.scales.size())));
        if (count == 0)
            continue;
        LocalPose& result = pose[static_cast<usize>(track.bone)];
        if (count == 1)
        {
            result.position = track.positions[0];
            result.rotation = glm::normalize(track.rotations[0]);
            result.scale = track.scales[0];
            continue;
        }
        usize next = static_cast<usize>(
            std::upper_bound(track.times.begin(), track.times.begin() + count, time) -
            track.times.begin());
        if (next == 0)
            next = 1;
        if (next >= count)
            next = count - 1;
        const usize previous = next > 0 ? next - 1 : 0;
        const f32 span = track.times[next] - track.times[previous];
        const f32 amount =
            span > 0.000001f ? glm::clamp((time - track.times[previous]) / span, 0.0f, 1.0f) : 0.0f;
        result.position = glm::mix(track.positions[previous], track.positions[next], amount);
        result.rotation = nlerp(track.rotations[previous], track.rotations[next], amount);
        result.scale = glm::mix(track.scales[previous], track.scales[next], amount);
    }
}

void AnimationClip::setKeyframe(s32 bone, f32 time, const LocalPose& pose)
{
    if (bone < 0)
        return;

    BoneTrack* track = nullptr;
    for (BoneTrack& candidate : mTracks)
        if (candidate.bone == bone)
        {
            track = &candidate;
            break;
        }
    if (!track)
    {
        mTracks.push_back(BoneTrack());
        track = &mTracks.back();
        track->bone = bone;
    }

    const usize index = static_cast<usize>(
        std::lower_bound(track->times.begin(), track->times.end(), time) - track->times.begin());
    if (index < track->times.size() && glm::abs(track->times[index] - time) < 0.0001f)
    {
        track->positions[index] = pose.position;
        track->rotations[index] = pose.rotation;
        track->scales[index] = pose.scale;
    }
    else
    {
        track->times.insert(track->times.begin() + static_cast<ptrdiff_t>(index), time);
        track->positions.insert(track->positions.begin() + static_cast<ptrdiff_t>(index),
                                pose.position);
        track->rotations.insert(track->rotations.begin() + static_cast<ptrdiff_t>(index),
                                pose.rotation);
        track->scales.insert(track->scales.begin() + static_cast<ptrdiff_t>(index), pose.scale);
    }
    mDuration = glm::max(mDuration, time);
}

void AnimationClip::removeKeyframe(s32 bone, f32 time)
{
    for (BoneTrack& track : mTracks)
    {
        if (track.bone != bone)
            continue;
        const usize index = static_cast<usize>(
            std::lower_bound(track.times.begin(), track.times.end(), time) - track.times.begin());
        if (index >= track.times.size() || glm::abs(track.times[index] - time) >= 0.0001f)
            return;
        track.times.erase(track.times.begin() + static_cast<ptrdiff_t>(index));
        track.positions.erase(track.positions.begin() + static_cast<ptrdiff_t>(index));
        track.rotations.erase(track.rotations.begin() + static_cast<ptrdiff_t>(index));
        track.scales.erase(track.scales.begin() + static_cast<ptrdiff_t>(index));
        return;
    }
}

void AnimationClip::addEvent(f32 time, const std::string& name)
{
    if (name.empty() || !std::isfinite(time))
        return;
    AnimationEvent event;
    event.time = glm::clamp(time, 0.0f, mDuration > 0.0f ? mDuration : time);
    event.name = name;
    // Sorted by time, which is what lets a layer fire a whole frame's worth
    // with one walk instead of searching per event.
    const auto position =
        std::upper_bound(mEvents.begin(), mEvents.end(), event,
                         [](const AnimationEvent& a, const AnimationEvent& b)
                         { return a.time < b.time; });
    mEvents.insert(position, event);
}

void AnimationClip::removeEvent(const std::string& name)
{
    for (usize i = mEvents.size(); i > 0; --i)
        if (mEvents[i - 1].name == name)
            mEvents.erase(mEvents.begin() + static_cast<ptrdiff_t>(i - 1));
}

void AnimationClip::clearEvents()
{
    mEvents.clear();
}

const std::vector<AnimationEvent>& AnimationClip::events() const
{
    return mEvents;
}

const std::vector<const AnimationEvent*>& AnimationLayer::firedEvents() const
{
    return mFiredEvents;
}

void AnimationLayer::play(const std::string& clip, PlayMode mode, f32 blendTime)
{
    if (mCurrentName == clip && mMode == mode)
        return;
    mPrevious = mCurrent;
    mPreviousTime = mTime;
    mPreviousMode = mMode;
    mCurrent = nullptr;
    mCurrentName = clip;
    mReturnTo.clear();
    mTime = 0.0f;
    mMode = mode;
    mBlendDuration = glm::max(blendTime, 0.0f);
    mBlend = mBlendDuration > 0.0f ? 0.0f : 1.0f;
}

void AnimationLayer::crossFade(const std::string& clip, f32 duration)
{
    play(clip, mMode, duration);
}
void AnimationLayer::playOneShot(const std::string& clip, const std::string& returnTo,
                                 f32 blendTime)
{
    play(clip, PlayMode::Once, blendTime);
    mReturnTo = returnTo;
}
void AnimationLayer::stop()
{
    mCurrent = mPrevious = nullptr;
    mCurrentName.clear();
    mReturnTo.clear();
    mPaused = false;
}
void AnimationLayer::setPaused(bool paused)
{
    mPaused = paused;
}
bool AnimationLayer::paused() const
{
    return mPaused;
}
void AnimationLayer::setSpeed(f32 speed)
{
    mSpeed = std::isfinite(speed) ? speed : 1.0f;
}
void AnimationLayer::setMask(const std::vector<f32>& weights)
{
    mMask = weights;
}
void AnimationLayer::maskAll(const Skeleton& skeleton, f32 weight)
{
    mMask.assign(skeleton.boneCount(), glm::clamp(weight, 0.0f, 1.0f));
}

void AnimationLayer::maskFromBone(const Skeleton& skeleton, const char* rootBone, f32 weight)
{
    const s32 root = skeleton.findBone(rootBone);
    if (root < 0)
        return;
    if (mMask.size() != skeleton.boneCount())
        mMask.assign(skeleton.boneCount(), 0.0f);
    for (u32 i = 0; i < skeleton.boneCount(); ++i)
        for (s32 boneIndex = static_cast<s32>(i); boneIndex >= 0;
             boneIndex = skeleton.bone(static_cast<u32>(boneIndex)).parent)
            if (boneIndex == root)
            {
                mMask[i] = glm::clamp(weight, 0.0f, 1.0f);
                break;
            }
}

bool AnimationLayer::isPlaying(const std::string& clip) const
{
    return mCurrentName == clip;
}
const std::string& AnimationLayer::current() const
{
    return mCurrentName;
}
f32 AnimationLayer::time() const
{
    return mTime;
}
f32 AnimationLayer::duration() const
{
    return mCurrent ? mCurrent->duration() : 0.0f;
}
f32 AnimationLayer::normalizedTime() const
{
    return duration() > 0.0f ? mTime / duration() : 0.0f;
}
f32 AnimationLayer::wrappedTime() const
{
    const f32 length = duration();
    if (!(length > 0.0f))
        return 0.0f;
    if (mMode == PlayMode::Once)
        return glm::clamp(mTime, 0.0f, length);
    const f32 cycle = mMode == PlayMode::PingPong ? length * 2.0f : length;
    f32 wrapped = std::fmod(mTime, cycle);
    if (wrapped < 0.0f)
        wrapped += cycle;
    return mMode == PlayMode::PingPong && wrapped > length ? cycle - wrapped : wrapped;
}
bool AnimationLayer::finished() const
{
    return mCurrent && mMode == PlayMode::Once && mTime >= duration();
}
void AnimationLayer::seek(f32 time)
{
    mTime = glm::max(time, 0.0f);
    mPrevious = nullptr;
    mBlend = 1.0f;
}

AnimationManager& AnimationManager::getSingleton()
{
    static AnimationManager manager;
    return manager;
}

AnimationSetHandle AnimationManager::create(const Skeleton& skeleton,
                                            const std::vector<AnimationClip>& clips)
{
    AnimationSet set;
    set.skeleton = skeleton;
    set.clips = clips;
    return mSets.add(set);
}

namespace
{
std::string animationSetCacheKey(const std::string& skeletonFile,
                                 const std::vector<std::string>& animationFiles)
{
    std::string key = skeletonFile;
    for (const std::string& file : animationFiles)
    {
        key += '|';
        key += file;
    }
    return key;
}
} // namespace

bool AnimationManager::destroy(AnimationSetHandle handle)
{
    AnimationSet removed;
    if (!mSets.remove(handle, removed))
        return false;
    // The pool recycles the slot, so a stale entry left behind would end up
    // naming whatever set lands there next.
    const auto entry = mSourceByHandle.find(packHandle(handle));
    if (entry != mSourceByHandle.end())
    {
        mLoadedByKey.erase(animationSetCacheKey(entry->second.skeletonFile,
                                               entry->second.animationFiles));
        mSourceByHandle.erase(entry);
    }
    return true;
}

const AnimationSet* AnimationManager::get(AnimationSetHandle handle) const
{
    return mSets.get(handle);
}

void AnimationManager::clear()
{
    mSets.clear();
    mLoadedByKey.clear();
    mSourceByHandle.clear();
}

AnimationSetHandle AnimationManager::loadFromFiles(const std::string& skeletonFile,
                                                   const std::vector<std::string>& animationFiles)
{
    const std::string key = animationSetCacheKey(skeletonFile, animationFiles);
    const auto cached = mLoadedByKey.find(key);
    if (cached != mLoadedByKey.end() && mSets.get(cached->second))
        return cached->second;

    Skeleton skeleton;
    if (!RadionSkeletonIO::loadSkeleton(skeletonFile, skeleton))
        return AnimationSetHandle();

    std::vector<AnimationClip> clips;
    clips.reserve(animationFiles.size());
    for (const std::string& file : animationFiles)
    {
        AnimationClip clip;
        if (!RadionSkeletonIO::loadAnimation(file, skeleton, clip))
            return AnimationSetHandle();
        clips.push_back(std::move(clip));
    }

    warnOnHipsHeightMismatch(skeletonFile, skeleton, animationFiles, clips);

    const AnimationSetHandle handle = create(skeleton, clips);
    if (!handle.valid())
        return handle;
    mLoadedByKey[key] = handle;
    mSourceByHandle[packHandle(handle)] = FileSource{skeletonFile, animationFiles};
    return handle;
}

const std::string& AnimationManager::skeletonSourceFile(AnimationSetHandle handle) const
{
    static const std::string empty;
    const auto entry = mSourceByHandle.find(packHandle(handle));
    return entry != mSourceByHandle.end() ? entry->second.skeletonFile : empty;
}

const std::vector<std::string>& AnimationManager::animationSourceFiles(AnimationSetHandle handle) const
{
    static const std::vector<std::string> empty;
    const auto entry = mSourceByHandle.find(packHandle(handle));
    return entry != mSourceByHandle.end() ? entry->second.animationFiles : empty;
}

AnimationManager& Animations()
{
    return AnimationManager::getSingleton();
}

namespace
{

bool readMatrix(AssetFormat::Reader& reader, glm::mat4& matrix)
{
    for (u32 column = 0; column < 4; ++column)
        for (u32 row = 0; row < 4; ++row)
            if (!reader.readF32(matrix[column][row]))
                return false;
    return true;
}

void writeMatrix(AssetFormat::Writer& writer, const glm::mat4& matrix)
{
    for (u32 column = 0; column < 4; ++column)
        for (u32 row = 0; row < 4; ++row)
            writer.writeF32(matrix[column][row]);
}

} // namespace

bool RadionSkeletonIO::loadSkeleton(const std::string& filename, Skeleton& skeleton)
{
    ByteArray data = FileSystem::getSingleton().readBinary(filename);
    if (data.empty())
        return false;
    AssetFormat::Reader reader(data);
    if (!reader.header(AssetFormat::SkeletonMagic))
        return false;
    Skeleton loaded;
    AssetFormat::ChunkHeader chunk;
    bool found = false;
    while (reader.remaining() >= 12 && reader.next(chunk))
    {
        if (!reader.enter(chunk))
            return false;
        if (chunk.id == AssetFormat::Bones)
        {
            u32 count = 0;
            if (!reader.readU32(count) || count == 0 || count > 65535)
                return false;
            for (u32 i = 0; i < count; ++i)
            {
                std::string name;
                s32 parent = -1;
                glm::mat4 local(1.0f), inverse(1.0f);
                if (!reader.string(name) || !reader.readS32(parent) || !readMatrix(reader, local) ||
                    !readMatrix(reader, inverse) || !loaded.addBone(name, parent, local, inverse))
                    return false;
            }
            found = true;
        }
        reader.leave();
    }
    if (!found || !loaded.finalize())
        return false;
    skeleton = std::move(loaded);
    return true;
}

bool RadionSkeletonIO::saveSkeleton(const std::string& filename, const Skeleton& skeleton)
{
    if (skeleton.empty())
        return false;
    ByteArray data;
    AssetFormat::Writer writer(data);
    writer.header(AssetFormat::SkeletonMagic);
    const u64 chunk = writer.beginChunk(AssetFormat::Bones);
    writer.writeU32(skeleton.boneCount());
    for (u32 i = 0; i < skeleton.boneCount(); ++i)
    {
        const Bone& bone = skeleton.bone(i);
        writer.string(bone.name);
        writer.writeS32(bone.parent);
        writeMatrix(writer, bone.bindLocal);
        writeMatrix(writer, bone.inverseBind);
    }
    writer.endChunk(chunk);
    return FileSystem::getSingleton().writeBinary(filename, data);
}

bool RadionSkeletonIO::loadAnimation(const std::string& filename, const Skeleton& skeleton,
                                     AnimationClip& clip)
{
    ByteArray data = FileSystem::getSingleton().readBinary(filename);
    if (data.empty())
        return false;
    AssetFormat::Reader reader(data);
    if (!reader.header(AssetFormat::AnimationMagic))
        return false;
    AnimationClip loaded;
    AssetFormat::ChunkHeader chunk;
    bool found = false;
    while (reader.remaining() >= 12 && reader.next(chunk))
    {
        if (!reader.enter(chunk))
            return false;
        if (chunk.id == AssetFormat::Clip)
        {
            std::string clipName;
            f32 duration = 0.0f;
            u32 trackCount = 0;
            if (!reader.string(clipName) || !reader.readF32(duration) ||
                !reader.readU32(trackCount) || trackCount > skeleton.boneCount())
                return false;
            loaded.setName(clipName);
            loaded.setDuration(duration);
            loaded.tracks().reserve(trackCount);
            for (u32 trackIndex = 0; trackIndex < trackCount; ++trackIndex)
            {
                std::string boneName;
                u32 keyCount = 0;
                if (!reader.string(boneName) || !reader.readU32(keyCount) || keyCount == 0 ||
                    keyCount > 1000000)
                    return false;
                BoneTrack track;
                track.bone = skeleton.findBone(boneName.c_str());
                if (track.bone < 0)
                    return false;
                track.times.resize(keyCount);
                track.positions.resize(keyCount);
                track.rotations.resize(keyCount);
                track.scales.resize(keyCount);
                for (u32 key = 0; key < keyCount; ++key)
                {
                    glm::vec3& p = track.positions[key];
                    glm::quat& q = track.rotations[key];
                    glm::vec3& s = track.scales[key];
                    if (!reader.readF32(track.times[key]) || !reader.readF32(p.x) ||
                        !reader.readF32(p.y) || !reader.readF32(p.z) || !reader.readF32(q.x) ||
                        !reader.readF32(q.y) || !reader.readF32(q.z) || !reader.readF32(q.w) ||
                        !reader.readF32(s.x) || !reader.readF32(s.y) || !reader.readF32(s.z))
                        return false;
                    q = glm::normalize(q);
                }
                loaded.tracks().push_back(std::move(track));
            }
            found = true;
        }
        reader.leave();
    }
    if (!found)
        return false;
    clip = std::move(loaded);
    return true;
}

bool RadionSkeletonIO::saveAnimation(const std::string& filename, const Skeleton& skeleton,
                                     const AnimationClip& clip)
{
    ByteArray data;
    AssetFormat::Writer writer(data);
    writer.header(AssetFormat::AnimationMagic);
    const u64 chunk = writer.beginChunk(AssetFormat::Clip);
    writer.string(clip.name());
    writer.writeF32(clip.duration());
    writer.writeU32(static_cast<u32>(clip.tracks().size()));
    for (const BoneTrack& track : clip.tracks())
    {
        if (track.bone < 0 || static_cast<u32>(track.bone) >= skeleton.boneCount())
            return false;
        writer.string(skeleton.bone(static_cast<u32>(track.bone)).name);
        const u32 count = static_cast<u32>(track.times.size());
        writer.writeU32(count);
        for (u32 key = 0; key < count; ++key)
        {
            writer.writeF32(track.times[key]);
            const glm::vec3& p = track.positions[key];
            const glm::quat& q = track.rotations[key];
            const glm::vec3& s = track.scales[key];
            writer.writeF32(p.x);
            writer.writeF32(p.y);
            writer.writeF32(p.z);
            writer.writeF32(q.x);
            writer.writeF32(q.y);
            writer.writeF32(q.z);
            writer.writeF32(q.w);
            writer.writeF32(s.x);
            writer.writeF32(s.y);
            writer.writeF32(s.z);
        }
    }
    writer.endChunk(chunk);
    return FileSystem::getSingleton().writeBinary(filename, data);
}

} // namespace Radion
