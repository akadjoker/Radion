#ifndef RADION_ANIMATION_H
#define RADION_ANIMATION_H

#include "Component.h"
#include "Skeleton.h"

#include <glm/glm.hpp>
#include <string>
#include <vector>

namespace Radion
{

class Animator final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::Animator;
    void bind(AnimationSetHandle animations);
    bool bound() const;
    // What bind() was last called with - null/invalid if never bound. What a
    // saved scene resolves back to a filename through
    // AnimationManager::sourceFile(), the same way MeshRenderer resolves its
    // MeshHandle through AssetManager::meshDesc().
    AnimationSetHandle animationSet() const;
    AnimationLayer& layer(u32 index);
    u32 layerCount() const;
    void play(const std::string& clip, PlayMode mode = PlayMode::Loop, f32 blendTime = 0.2f);
    void update(f32 deltaTime);

    const Skeleton* skeleton() const;
    const std::vector<LocalPose>& localPose() const;
    // Pose authored by animation/FK before IK is applied. In pose-edit mode
    // this stays stable while localPose() contains the solved result, so an
    // unreachable target cannot accumulate another constrained rotation on
    // every frame. Scene serialization stores this pose and lets IK rebuild
    // the final one after loading.
    const std::vector<LocalPose>& authoredPose() const;
    const std::vector<glm::mat4>& globalPose() const;
    const std::vector<glm::mat4>& palette() const;
    const std::vector<glm::mat4>& prevPalette() const;

    // IK chains, solved every update() right after the pose is evaluated and
    // before the skinning palette is built - see IKSolver. Held by value and
    // handed back by pointer so a caller can move a target every frame (foot
    // placement) without re-adding the chain.
    u32 addIKChain(const IKChain& chain);
    IKChain* ikChain(u32 index);
    u32 ikChainCount() const;
    // Drops one chain; every chain after it shifts down by one, so an index
    // held across this call refers to a different chain afterwards. False
    // (no-op) for an index that does not exist.
    bool removeIKChain(u32 index);
    void clearIKChains();

    // Model-space position of a bone in the pose as it stands, for a caller
    // that needs to know where a foot IS before deciding where to put it.
    // Returns false for an out-of-range bone rather than an identity matrix
    // that would read as a real position at the origin.
    bool boneGlobalPosition(s32 bone, glm::vec3& out) const;

    // Editor hand-posing: while on, update() leaves mLocalPose exactly as
    // last written instead of resampling bind pose + clip layers into it, so
    // a bone set through setBoneLocalPose() (or an IK chain's target, moved
    // by the caller through ikChain()) is not overwritten by playback next
    // frame. IK chains and the skinning palette are still rebuilt every
    // frame either way (see suppressIK() for the one caller that needs
    // otherwise), so a dragged IK target keeps solving live.
    void setPoseEditMode(bool enabled);
    bool poseEditMode() const;

    // Independent of pose edit mode: a ragdoll writes mLocalPose from
    // physics every frame through setBoneLocalPose(), the same path
    // AnimationPanel's hand-posing uses, but has no IK chains of its own and
    // wants none running over its result - a foot IK chain left on the
    // skeleton would pull a fallen leg straight again on top of what the
    // RigidBody actually did. Suppressing IK only, not the whole pose
    // resample poseEditMode() also skips, is what lets the two callers of
    // pose edit mode disagree about IK without disagreeing about anything
    // else. mLocalPose/the skinning palette are unaffected either way.
    void setSuppressIK(bool suppress);
    bool suppressIK() const;

    // What a Ragdoll uses instead of pose edit mode: update() skips clip
    // sampling AND IK the same way pose edit mode does, but keeps calling
    // Skeleton::evaluate() every frame to rebuild the skinning palette from
    // whatever setBoneLocalPose() last wrote - the "update the skin, not the
    // frame" split Animation.cpp's own clip-sampling block already draws
    // between resampling mLocalPose and the unconditional evaluate() right
    // after it. Distinct from pose edit mode so the two never fight over the
    // same bool: AnimationPanel's hand-posing and a live ragdoll are
    // different callers that could in principle both want the object at
    // once, and this keeps them independent. A clip mid-play when this turns
    // on is left exactly where it was (mTime untouched, nothing stopped) and
    // resumes there the moment this turns back off - the layer never knew
    // the pose stopped moving.
    void setSkinOnly(bool skinOnly);
    bool skinOnly() const;

    // Writes one bone's local pose directly. Only meaningful in pose edit
    // mode - a bound clip's next update() would recompute over it otherwise.
    // Out-of-range bone is a no-op.
    void setBoneLocalPose(u32 bone, const LocalPose& pose);

    // Binds every layer whose play() has not been followed by an update() yet.
    // Call before reading a layer's duration or progress from outside update().
    void resolvePendingClips();

private:
    friend class GameObject;

    Animator();

    const AnimationClip* findClip(const std::string& name) const;

    AnimationSetHandle mAnimations;
    std::vector<AnimationLayer> mLayers;
    std::vector<LocalPose> mLocalPose;
    std::vector<LocalPose> mAuthoredPose;
    std::vector<LocalPose> mScratch;
    std::vector<glm::mat4> mGlobalPose;
    std::vector<glm::mat4> mPalette;
    std::vector<glm::mat4> mPrevPalette;
    std::vector<IKChain> mIKChains;
    bool mPoseEditMode = false;
    bool mSuppressIK = false;
    bool mSkinOnly = false;
};

} // namespace Radion

#endif // RADION_ANIMATION_H
