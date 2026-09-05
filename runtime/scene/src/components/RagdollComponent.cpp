#include "PCH.h"

#include "RagdollComponent.h"

#include "Animation.h"
#include "GameObject.h"
#include "Scene.h"

namespace Radion
{

Ragdoll::Ragdoll() : Component(Type, ComponentEventUpdate | ComponentEventLateUpdate)
{
}

Ragdoll::~Ragdoll()
{
    // Only the physics side, and only through Physics::Ragdoll's own
    // deactivate() (idempotent - see Ragdoll::deactivate() below and
    // Ragdoll.cpp's removeBody()/removeJoint() guards). The full deactivate()
    // also reaches for owner()->getComponent<Animator>(), and during
    // GameObject teardown the component list is being torn down component by
    // component - the Animator may already be destroyed by the time this
    // destructor runs, which would hand back a dangling pointer. onDisable()/
    // onDestroy() still call the full deactivate(), since the owner and its
    // other components are intact whenever those run.
    mRagdoll.deactivate();
}

bool Ragdoll::valid() const
{
    return mRagdoll.valid();
}

bool Ragdoll::active() const
{
    return mRagdoll.active();
}

void Ragdoll::setCollisionMask(u32 mask)
{
    mCollisionMask = mask;
    mRagdoll.setCollisionMask(mask);
}

const Skeleton* Ragdoll::skeleton() const
{
    Animator* animator = owner() ? owner()->getComponent<Animator>() : nullptr;
    return animator ? animator->skeleton() : nullptr;
}

void Ragdoll::assignBone(Physics::RagdollPart part, s32 boneIndex)
{
    const Skeleton* skel = skeleton();
    if (!skel)
        return;
    mRagdoll.assignBone(*skel, part, boneIndex);
}

bool Ragdoll::setParentOverride(Physics::RagdollPart part, Physics::RagdollPart newParent)
{
    const Skeleton* skel = skeleton();
    if (!skel)
        return false;
    return mRagdoll.setParentOverride(*skel, part, newParent);
}

bool Ragdoll::ensureBuilt()
{
    if (mBuildAttempted)
        return mRagdoll.valid();
    mBuildAttempted = true;

    Animator* animator = owner() ? owner()->getComponent<Animator>() : nullptr;
    const Skeleton* skeleton = animator ? animator->skeleton() : nullptr;
    if (!skeleton)
        return false;

    mRagdoll.setCollisionMask(mCollisionMask);
    return mRagdoll.build(*skeleton);
}

bool Ragdoll::activate()
{
    if (!ensureBuilt() || mRagdoll.active())
        return false;

    GameObject* object = owner();
    Animator* animator = object ? object->getComponent<Animator>() : nullptr;
    if (!object || !object->scene() || !animator)
        return false;

    mRagdoll.activate(*object->scene(), animator->globalPose(), animator->localPose(),
                      object->globalTransform());
    // The ten parts are built by Physics::Ragdoll and belong to no
    // GameObject, so a contact on a leg would otherwise be reported against
    // nothing. Every part answers with the object the doll is.
    for (u8 i = 0; i < static_cast<u8>(Physics::RagdollPart::Count); ++i)
        if (Physics::RigidBody* body = mRagdoll.body(static_cast<Physics::RagdollPart>(i)))
            body->setContactObject(object);
    // Clip sampling and IK both stop; Skeleton::evaluate() keeps running
    // every frame off whatever setBoneLocalPose() last wrote, which is what
    // rebuilds the skinning palette - see Animator::setSkinOnly()'s own
    // comment. Whatever layer was mid-play is left exactly where it was:
    // nothing here stops it, since sampling is what is switched off, not the
    // layer's own clock - it resumes from that same point the moment
    // deactivate() turns skin-only back off, with no stale play() to leak.
    animator->setSkinOnly(true);
    return true;
}

void Ragdoll::deactivate()
{
    if (!mRagdoll.active())
        return;
    mRagdoll.deactivate();
    Animator* animator = owner() ? owner()->getComponent<Animator>() : nullptr;
    if (animator)
        animator->setSkinOnly(false);
}

void Ragdoll::onUpdate(f32 deltaTime)
{
    (void)deltaTime;
    if (mActivateOnStart && !mRagdoll.active())
    {
        activate();
        mActivateOnStart = false;
    }
}

void Ragdoll::pushOwnerTransform()
{
    if (mRagdoll.active() && owner())
        mRagdoll.moveWithOwner(owner()->globalTransform());
}

// Animation update (Animator::update(), which rebuilds the skinning palette
// via Skeleton::evaluate()) runs before Physics step in Scene::update() -
// this frame's ragdoll write has to reach the SAME Animator::update() call
// that renders this frame, not next frame's, or it lags the physics result
// by one frame. Physics step (and therefore this frame's fresh RigidBody
// transforms) only exists by onLateUpdate, so the write happens here, and
// Animator::update() is called a second time right after to force the
// palette to reflect it before the frame is drawn - under skin-only that
// second call only re-runs Skeleton::evaluate() (clip sampling and IK both
// stay off, see setSkinOnly() in activate() above), never resamples a clip
// (Animation.cpp), so calling it twice this frame is free of the cost a
// real second timestep would have and changes nothing else.
void Ragdoll::onLateUpdate(f32 deltaTime)
{
    (void)deltaTime;
    if (!mRagdoll.active())
        return;

    Animator* animator = owner() ? owner()->getComponent<Animator>() : nullptr;
    // The Animator this ragdoll was built against is gone - removed from the
    // inspector mid-Play, most likely. Nothing would ever write mPoseScratch
    // anywhere visible again, and nothing but this call was ever going to
    // notice and call deactivate() - simulating on with no way to stand back
    // up (no Animator left to hand a pose to) is exactly the stuck state to
    // avoid, so this is the one case activate()'s own bodies/joints get torn
    // down from inside onLateUpdate() rather than by an explicit caller.
    if (!animator)
    {
        deactivate();
        return;
    }
    // A disabled Animator is fully inert everywhere else in the scene -
    // Scene::update()'s own animation pass skips it, and every renderer that
    // reads its palette (Scene.cpp's submitDynamicRenderer() and the shadow/
    // reflection passes, Hair.cpp) passes null instead whenever
    // animator->active() is false. Writing a pose into it here regardless
    // would compute physics-driven skinning nobody ends up seeing - the mesh
    // renders in bind pose either way, since a null palette carries none of
    // this frame's ragdoll result.
    if (!animator->active())
        return;

    mPoseScratch = animator->localPose();
    mRagdoll.writePose(mPoseScratch);
    for (u32 i = 0; i < mPoseScratch.size(); ++i)
        animator->setBoneLocalPose(i, mPoseScratch[i]);
    animator->update(0.0f);
}

void Ragdoll::onDisable()
{
    deactivate();
}

void Ragdoll::onDestroy()
{
    deactivate();
}

} // namespace Radion
