#ifndef RADION_PHYSICS_CHARACTER_RAGDOLL_H
#define RADION_PHYSICS_CHARACTER_RAGDOLL_H

#include "Types.h"
#include "collision/CollisionFilter.h"
#include "collision/CollisionShape.h"
#include "dynamics/ConeTwistJoint.h"
#include "dynamics/HingeJoint.h"
#include "dynamics/RigidBody.h"

#include <array>
#include <deque>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <string>
#include <vector>

namespace Radion
{
class Scene;
class Skeleton;
struct LocalPose;
} // namespace Radion

namespace Radion::Physics
{

// The ten bones a ragdoll actually simulates. Torso is one rigid body for
// the whole Hips-to-chest span (no independent spine), and every limb stops
// at the wrist/ankle - hands, feet, fingers and toes are never their own
// body, they just hang wherever the animation left them relative to the arm
// or leg that IS simulated.
enum class RagdollPart : u8
{
    Hips,
    Head,
    LeftUpperArm,
    LeftLowerArm,
    RightUpperArm,
    RightLowerArm,
    LeftUpperLeg,
    LeftLowerLeg,
    RightUpperLeg,
    RightLowerLeg,
    Count
};

// Auto-builds a physical ragdoll from a humanoid skeleton and, once active,
// feeds the resulting RigidBody transforms back into that same skeleton's
// pose - the skinned mesh itself goes limp. No separate proxy meshes, no
// hardcoded bone names: build() resolves the standard humanoid joints by
// name suffix (findBone() ignores whatever armature prefix the rig uses,
// "mixamorig:" or otherwise), so the same Ragdoll works for any similarly
// named biped skeleton. A part whose bone is missing from the skeleton is
// left unresolved rather than failing the whole build - see resolvedCount()
// and PartProfile::boneName below.
//
// Every part's shape, offset, mass and (for a hinge) joint limits live in
// PartProfile, one per RagdollPart, editable independently of build(): the
// name-suffix match still supplies the defaults, but profile(part) can be
// read and overwritten (by an inspector, or loaded from a file) any time
// before activate(), which is the only place that ever reads it.
//
// Typical use, once per character:
//   Ragdoll ragdoll;
//   ragdoll.build(*animator->skeleton());
//   if (ragdoll.valid())
//   {
//       // on death:
//       ragdoll.activate(scene, animator->globalPose(), animator->localPose(),
//                        doll->globalTransform());
//       animator->setSkinOnly(true);
//       // every frame while active, after scene.stepPhysics():
//       std::vector<LocalPose> pose = animator->localPose();
//       ragdoll.writePose(pose);
//       for (u32 i = 0; i < pose.size(); ++i)
//           animator->setBoneLocalPose(i, pose[i]);
//       animator->update(0.0f); // rebuilds the palette from the pose just written
//       // to stand back up:
//       ragdoll.deactivate();
//       animator->setSkinOnly(false);
//   }
class Ragdoll
{
public:
    enum class ShapeKind : u8
    {
        Capsule,
        Box,
        Sphere
    };

    // Everything about one part an author can tune, independent of the live
    // RigidBody activate() eventually builds from it. Filled in by build()
    // with the same defaults activate() used to hardcode, then free to
    // overwrite - through the inspector, or by loading a file shared between
    // characters that use the same rig.
    struct PartProfile
    {
        std::string boneName; // resolved (or manually assigned) bone, empty if unresolved
        std::string farBoneName; // reference bone the segment length is measured against

        ShapeKind shapeKind = ShapeKind::Capsule;
        f32 capsuleRadius = 0.08f;
        f32 capsuleHalfHeight = 0.10f;
        glm::vec3 boxHalfExtents{0.15f};
        f32 sphereRadius = 0.10f;
        // Fraction of the bone segment's length the capsule/box/sphere is
        // sized to - what "size"/"width"/"depth" scale in the reference
        // config. 1.0 keeps build()'s own proportions.
        f32 sizeScale = 1.0f;
        // Shift of the shape's centre away from the segment midpoint,
        // expressed in the body's own local frame (Y along the segment,
        // same frame the gizmo manipulates) - the reference config's
        // boxOffset/boneOffsetAxis, generalised to all three axes rather
        // than only the one it names.
        glm::vec3 localOffset{0.0f};
        // Extra rotation applied on top of the orientation activate() derives
        // from the segment direction - what a viewport rotate gizmo on the
        // part turns. Identity keeps the segment-aligned default.
        glm::quat localRotation{1.0f, 0.0f, 0.0f, 0.0f};

        // Both derived, not authored - neither is ever written outside
        // activate()/previewPart(), right after computePlacement() sizes the
        // shape. mass is Ragdoll::mTotalMass times this part's fixed
        // anatomical fraction (see kSegmentMassFraction in the .cpp) - a
        // volume-derived mass was tried first and rejected: tying mass to
        // shape volume at a plausible flesh density (1000 kg/m^3) still lets
        // a stylised rig's own proportions (a cartoon head many times a
        // real one's volume) produce a joint mass ratio no iterative solver
        // converges on, since nothing then keeps a part's mass anywhere near
        // what the SAME part on a real body actually weighs. Anatomical
        // fractions of one authored total mass do: whatever the model's
        // proportions, a head stays roughly a head's share of the body.
        // density is mass / (this shape's own current volume) - report-only,
        // there to flag a shape/mass mismatch (an implausible implied
        // density) rather than to drive anything; nothing reads it back.
        // Both seeded to a sane placeholder so a profile that has never been
        // through computePlacement() (freshly loaded, Play not yet pressed)
        // still shows something plausible rather than 0.
        f32 mass = 1.0f;
        f32 density = 1000.0f;

        // Only read for a part resolveHierarchy() gave a Hinge (elbows,
        // knees) - see isLowerLimb() in the .cpp. Radians.
        f32 hingeMinAngle = 0.0f;
        f32 hingeMaxAngle = 0.0f;

        // Only read for a part that is neither a hinge nor the unjointed
        // root (shoulders, hips, neck) - see isLowerLimb() in the .cpp.
        // Half-angles of the swing cone (ConeTwistJoint::setSwingLimits) and
        // the twist range about the bone's own long axis
        // (ConeTwistJoint::setTwistLimits). Radians.
        f32 swingLimitY = glm::pi<f32>();
        f32 swingLimitZ = glm::pi<f32>();
        f32 twistMinAngle = -glm::pi<f32>();
        f32 twistMaxAngle = glm::pi<f32>();
    };

    // Resolves the tracked bones against `skeleton` by name suffix, seeds
    // every PartProfile from what it found (or from build()'s own defaults
    // for a part whose bone is still missing), and works out which resolved
    // parts are each other's simulated parent. A part with no matching bone
    // is left unresolved (profile(part).boneName stays empty, resolvedCount()
    // does not count it) rather than failing the whole ragdoll - an inspector
    // can assign it a bone by hand afterwards (see assignBone()). Shapes are
    // not sized here: that happens in activate(), from whatever pose the
    // ragdoll actually starts from, the same way the reference demo sizes
    // its capsules at the moment a doll dies rather than from the bind pose.
    bool build(const Skeleton& skeleton);

    bool valid() const
    {
        return mValid;
    }
    bool active() const
    {
        return mActive;
    }

    // Bones this ragdoll could actually resolve out of the ten it tracks -
    // Count when every part matched, less otherwise. A ragdoll with at least
    // one resolved part is buildable (valid()); one with zero is not.
    u32 resolvedCount() const;

    PartProfile& profile(RagdollPart part)
    {
        return mParts[static_cast<usize>(part)].profile;
    }
    const PartProfile& profile(RagdollPart part) const
    {
        return mParts[static_cast<usize>(part)].profile;
    }

    // Hand-assigns `boneIndex` (or -1 to clear) as the bone for `part`,
    // re-running resolveHierarchy() so parent/child relationships pick the
    // change up. Only meaningful between build() and activate() - has no
    // effect on an already-active ragdoll. `skeleton` must be the same one
    // build() was called with.
    void assignBone(const Skeleton& skeleton, RagdollPart part, s32 boneIndex);

    // The part `part` is currently jointed to - Count for the owner root
    // (Hips, ordinarily). Auto-derived by resolveHierarchy() from the actual
    // skeleton, unless a manual override (below) redirected it.
    RagdollPart parentOf(RagdollPart part) const
    {
        return mParts[static_cast<usize>(part)].parentPart;
    }

    // Count when parentOf() is the auto-derived result; otherwise the
    // override setParentOverride() last accepted for this part (which may,
    // after a bone reassignment left it invalid, silently equal parentOf()
    // again - see resolveHierarchy()'s own note).
    RagdollPart parentOverride(RagdollPart part) const
    {
        return mParts[static_cast<usize>(part)].parentOverride;
    }

    // Redirects `part`'s joint onto `newParent` (RagdollPart::Count clears
    // the override, back to whatever the skeleton itself says). Only
    // accepted when `newParent` is a genuine ancestor of `part`'s bone in
    // `skeleton` - parentChain is a composed chain of REAL non-simulated
    // bones between the two, and that composition has no meaning for a part
    // that is not actually upstream of this one. Returns false (no-op) for
    // any other target, including `part` itself or one of its own
    // descendants. Re-runs resolveHierarchy() on success.
    bool setParentOverride(const Skeleton& skeleton, RagdollPart part, RagdollPart newParent);

    // Spawns the physics bodies and the joints between them, positioned and
    // oriented from `globalPose` (model space, e.g. Animator::globalPose())
    // as seen through `ownerWorld` - the doll's own GameObject transform at
    // the activation instant. `localPose` is
    // the same frame's local pose (e.g. Animator::localPose()); it is only
    // read, to freeze the non-simulated bones (spine, shoulders, neck,
    // wrists, ankles) exactly where the animation left them relative to
    // whichever simulated bone they hang off. Adds every body/joint to
    // `scene`, which must outlive the ragdoll until deactivate().
    void activate(Radion::Scene& scene, const std::vector<glm::mat4>& globalPose,
                 const std::vector<LocalPose>& localPose, const glm::mat4& ownerWorld);

    // Removes every body and joint this ragdoll added to its world. Safe to
    // call when not active.
    void deactivate();

    // Teleports the active physical doll with its owning GameObject. The
    // same rigid delta (translation + rotation) is applied to every body,
    // so all joint anchors remain coincident and no constraint impulse is
    // needed to pull the doll back together. Linear/angular velocities are
    // rotated with the frame but no velocity is generated from the distance
    // moved. Scale is deliberately not applied while active: changing it
    // requires rebuilding collision shapes, masses and joint anchors.
    void moveWithOwner(const glm::mat4& ownerWorld);

    // Writes this frame's physics-driven local pose into the ten tracked
    // bones of `localPose` (already sized to the skeleton's bone count,
    // e.g. a copy of Animator::localPose()) - every other bone is left
    // untouched. No-op when not active. Call after Scene::stepPhysics(),
    // before handing the result to Animator::setBoneLocalPose().
    void writePose(std::vector<LocalPose>& localPose) const;

    // Same write, converted through an explicitly supplied owner transform.
    // Usually moveWithOwner() is called before physics and the one-argument
    // overload is then enough; this overload remains useful to callers that
    // manage the owner reference frame themselves.
    void writePose(std::vector<LocalPose>& localPose, const glm::mat4& ownerWorld) const;

    RigidBody* body(RagdollPart part)
    {
        return &mParts[static_cast<usize>(part)].rigidBody;
    }

    // Where a resolved part's shape sits and what it is, right now - the
    // live RigidBody transform while active(), or the same placement
    // activate() would give it, derived fresh from `globalPose`/`ownerWorld`,
    // while not. What the viewport's ragdoll-part picking and the part
    // highlight in debug draw both need before a doll has ever been
    // activated - shared with activate() itself (computePlacement() in the
    // .cpp) so the preview can never drift from what activation actually
    // builds. False for an unresolved part.
    struct PartPlacement
    {
        glm::mat4 transform{1.0f}; // world, PartProfile's localOffset/localRotation applied
        // The segment frame alone (midpoint, segment-aligned orientation),
        // neither applied - what a viewport gizmo needs as the fixed
        // reference to turn a dragged `transform` back into a new
        // localOffset/localRotation. Not meaningful while active(): the live
        // RigidBody has no segment to report, so this is left as transform's
        // own value (a zero delta) and a gizmo must not manipulate an active
        // ragdoll's part this way.
        glm::mat4 segmentTransform{1.0f};
        const CollisionShape* shape = nullptr;
    };
    bool previewPart(RagdollPart part, const std::vector<glm::mat4>& globalPose,
                     const glm::mat4& ownerWorld, PartPlacement& out) const;

    // False for a part build() (or assignBone()) could not put a bone under -
    // it has no RigidBody in the scene, no joint, and writePose() skips it.
    bool resolved(RagdollPart part) const
    {
        return mParts[static_cast<usize>(part)].resolved();
    }
    s32 boneIndex(RagdollPart part) const
    {
        return mParts[static_cast<usize>(part)].boneIndex;
    }

    // Base mask every part's filter starts from before activate() subtracts
    // out the ragdoll's own self-collision bit (group is ignored - every
    // part shares one bit allocated fresh each activate(), see
    // allocateSelfCollisionGroupBit()). Defaults to "collide with
    // everything"; a caller that wants the whole ragdoll kept off some
    // external category (e.g. a "corpse" layer other queries skip) clears
    // that bit here before activate().
    void setCollisionMask(u32 mask)
    {
        mFilter.mask = mask;
    }

    // Kilograms for the WHOLE ragdoll, shared out over the ten parts by
    // kSegmentMassFraction (Ragdoll.cpp) - an average adult human, 75 kg, by
    // default. Every part's PartProfile::mass is this times its own fixed
    // anatomical share; changing it rescales every part's mass together,
    // proportions untouched. Clamped to a positive minimum so a caller
    // cannot zero it into every part having no mass at all.
    void setTotalMass(f32 mass)
    {
        mTotalMass = glm::max(mass, 1.0f);
    }
    f32 totalMass() const
    {
        return mTotalMass;
    }

private:
    struct Part
    {
        s32 boneIndex = -1;
        s32 farBoneIndex = -1; // reference bone the segment/size is measured against
        // Head only: the first child bone build()/assignBone() found under
        // Head in the skeleton's own hierarchy (Mixamo's HeadTop_End, or
        // whatever the rig's own crown/end bone is named) - -1 when Head has
        // none. Deliberately separate from farBoneIndex, which for Head stays
        // Neck: the ConeTwist neck joint anchors there (activate()'s own
        // special case), and Neck is a real vertebra, not a measure of how
        // big the skull is. This is only ever read to size the Sphere in
        // computePlacement() - see resolveHeadSpanBone() in the .cpp.
        s32 headSpanBoneIndex = -1;
        RagdollPart parentPart = RagdollPart::Count; // Count: parented to the owner root
        // Count: no override, resolveHierarchy() stops at the first resolved
        // ancestor it walks past. Anything else must be a genuine ancestor of
        // boneIndex in the skeleton - see setParentOverride().
        RagdollPart parentOverride = RagdollPart::Count;
        std::vector<s32> parentChain; // non-simulated bones between parentPart and this one,
                                      // nearest-to-this-bone first (build() order, see .cpp)
        glm::mat4 parentChainLocal{1.0f}; // parentChain composed against the live pose, set by activate()

        PartProfile profile;
        CapsuleShape capsule{0.08f, 0.10f};
        BoxShape box{glm::vec3(0.15f)};
        SphereShape sphere{0.10f};

        RigidBody rigidBody;
        glm::mat4 attachmentLocal{1.0f}; // bone, expressed in the body's own local frame

        bool resolved() const
        {
            return boneIndex >= 0;
        }
    };

    // Recomputes parentPart/parentChain for every part AND mWriteOrder - see
    // mWriteOrder's own comment for why the two are computed together.
    void resolveHierarchy(const Skeleton& skeleton);
    void seedDefaultProfile(RagdollPart p, ShapeKind kind);
    void resolveHeadSpanBone(const Skeleton& skeleton);

    // The centre/orientation/sized-shape a resolved part's PartProfile
    // places it at, given the near/far bone world positions - what
    // activate() builds every RigidBody from, and what previewPart() reuses
    // so the two can never disagree on where a part sits. `headSpanPosition`
    // is only read for the Head part's Sphere (see headSpanBoneIndex above);
    // every other part ignores it and callers with no such bone pass
    // farPosition itself, which keeps the old Neck-based size as a fallback.
    // Mutates the part's own capsule/box/sphere (resizing whichever one
    // profile.shapeKind names) and returns a pointer to that one, together
    // with `partMass` divided by that shape's own volume - a report-only
    // implied density, see PartProfile::density's own comment on why mass no
    // longer comes from this the other way around. Does not touch rigidBody
    // or profile.mass/density, callers do that once they have decided
    // whether this call's answer is the one to keep. Static: touches only the
    // Part it is given, which is what lets previewPart() call it on a part
    // reached through a const Ragdoll*.
    static CollisionShape* computePlacement(Part& p, const glm::vec3& nearPosition,
                                            const glm::vec3& farPosition,
                                            const glm::vec3& headSpanPosition,
                                            const glm::quat& ownerOrientation, f32 partMass,
                                            glm::mat4& outTransform, glm::mat4& outSegmentTransform,
                                            f32& outDensity);

    // kSegmentMassFraction[part] * mTotalMass - see setTotalMass()'s own
    // comment. Pure function of the table and mTotalMass, nothing per-part
    // to look up beyond the enum itself.
    f32 anatomicalMass(RagdollPart part) const;
    Part& part(RagdollPart p)
    {
        return mParts[static_cast<usize>(p)];
    }
    const Part& part(RagdollPart p) const
    {
        return mParts[static_cast<usize>(p)];
    }

    std::array<Part, static_cast<usize>(RagdollPart::Count)> mParts;
    // Resolved parts, parent before every child - the same fixed-point
    // topological sort Skeleton::finalize() builds into mOrder, run here over
    // parentPart instead of Bone::parent. writePose() walks this instead of
    // 0..Count so a part whose parentPart has a HIGHER enum index than its
    // own (only possible through assignBone()/setParentOverride() picking a
    // non-anatomical parent - the default Hips-rooted topology never needs
    // this) still has its parent's model matrix written before it is read.
    // Rebuilt by resolveHierarchy() every time parentPart can change, so it
    // never goes stale relative to the topology writePose() walks.
    std::vector<RagdollPart> mWriteOrder;
    std::deque<ConeTwistJoint> mConeTwistJoints;
    std::deque<HingeJoint> mHingeJoints;
    Radion::Scene* mScene = nullptr;
    glm::mat4 mOwnerWorld{1.0f};
    CollisionFilter mFilter{1u, 0xFFFFFFFFu};
    f32 mTotalMass = 75.0f;
    // Scene::requestSolverIterations() token for the chain activate() just
    // built - 0 while not active. Released in deactivate(), symmetric with
    // mScene itself: a ten-body jointed chain needs more solver iterations
    // than the stacks Scene's own defaults are tuned for, and this is what
    // asks for them without raising every OTHER scene's cost for it (see
    // Scene.h's own comment on why this is a request, not a global default).
    u32 mSolverToken = 0;
    // The bit every part's CollisionFilter::group shares while active - 0
    // while not (0 is never a valid allocated bit, see
    // allocateSelfCollisionGroupBit()). Released in deactivate(), same
    // lifetime as mSolverToken.
    u32 mSelfCollisionGroupBit = 0;
    bool mValid = false;
    bool mActive = false;
};

} // namespace Radion::Physics

#endif // RADION_PHYSICS_CHARACTER_RAGDOLL_H
