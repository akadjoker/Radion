#ifndef RADION_RAGDOLL_COMPONENT_H
#define RADION_RAGDOLL_COMPONENT_H

// RagdollComponent.h - Radion::Ragdoll, the scene-side wrapper around
// Physics::Ragdoll (character/Ragdoll.h, runtime/physics). Named apart from
// that header on purpose, the same reason ObstacleComponent.h exists apart
// from AI::Obstacle: radion_scene's include path lists runtime/scene/include
// before runtime/physics/include, so a second file called "Ragdoll.h" living
// there would shadow the Physics one for every #include "Ragdoll.h" in the
// whole target.

#include "Component.h"
#include "character/Ragdoll.h" // Physics::Ragdoll

#include <vector>

namespace Radion
{
class Skeleton;

class Ragdoll final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::Ragdoll;

    // False (no-op) with no Animator on the owner, no skeleton bound to it,
    // or a skeleton build() cannot resolve into the ten tracked bones - see
    // Physics::Ragdoll::build(). Tried once, lazily, from the first onUpdate();
    // does not retry every frame once it has failed, so an inspector reading
    // valid() as false is not itself proof the skeleton is still being loaded.
    bool valid() const;

    // Ragdoll::activate() assumes the owner's world transform is fixed for as
    // long as the ragdoll stays active (Ragdoll.h) - it bakes mOwnerWorld in
    // at this call and every writePose() converts model-space physics results
    // back through that same frozen matrix. An owner moved while active (a
    // parent object animating, say) throws the written pose off by exactly
    // that movement; nothing here corrects for it, matching the wrapped API.
    // False (no-op) if valid() is false, there is no Animator, or already
    // active.
    bool activate();
    // Safe even when not active.
    void deactivate();
    bool active() const;

    void setCollisionMask(u32 mask);
    u32 collisionMask() const
    {
        return mCollisionMask;
    }

    // Direct access to the wrapped Physics::Ragdoll - its per-part
    // PartProfile (shape, offset, mass, hinge limits), resolved()/boneIndex()
    // and assignBone() are all the inspector needs, and duplicating them
    // here would just be a second copy of the same interface.
    Physics::Ragdoll& physics()
    {
        return mRagdoll;
    }
    const Physics::Ragdoll& physics() const
    {
        return mRagdoll;
    }

    // The owner's Animator's skeleton, or null with no Animator bound - what
    // assignBone() needs to resolve a bone name into an index, and what an
    // inspector's bone picker lists. ensureBuilt() has to have run at least
    // once (valid() or not) for this to be anything but null the first time
    // the object is selected.
    const Skeleton* skeleton() const;

    // Re-resolves `part`'s bone against skeleton() (or clears it, for -1) and
    // rebuilds the parent/child topology around the change. No effect while
    // active() - see Physics::Ragdoll::assignBone().
    void assignBone(Physics::RagdollPart part, s32 boneIndex);

    // Forwards to Physics::Ragdoll::setParentOverride() - see its own doc
    // comment for why a non-ancestor target is refused.
    bool setParentOverride(Physics::RagdollPart part, Physics::RagdollPart newParent);

    // Calls activate() from the first onUpdate() the scene actually
    // simulates - what lets a death state be authored and tested from the
    // editor's Play button alone, with no script driving activate().
    void setActivateOnStart(bool activateOnStart)
    {
        mActivateOnStart = activateOnStart;
    }
    bool activateOnStart() const
    {
        return mActivateOnStart;
    }

    // Runs build() against the owner's skeleton if it has not already been
    // tried (see valid()'s own note on mBuildAttempted). An inspector calls
    // this so a part's profile shows up the moment the component is
    // selected, without waiting for Play to reach the first onUpdate().
    bool ensureBuilt();

private:
    friend class GameObject;

    Ragdoll();
    ~Ragdoll() override;

    void onUpdate(f32 deltaTime) override;
    void onLateUpdate(f32 deltaTime) override;
    void onDisable() override;
    void onDestroy() override;

    Physics::Ragdoll mRagdoll;
    // Reused every onLateUpdate() instead of copying animator->localPose()
    // into a fresh vector each frame - assignment (operator=) reuses this
    // vector's existing capacity once it has grown to the skeleton's bone
    // count once, so a ragdoll active for many frames allocates nothing.
    std::vector<LocalPose> mPoseScratch;
    u32 mCollisionMask = 0xFFFFFFFFu;
    bool mBuildAttempted = false;
    bool mActivateOnStart = false;
};

} // namespace Radion

#endif // RADION_RAGDOLL_COMPONENT_H
