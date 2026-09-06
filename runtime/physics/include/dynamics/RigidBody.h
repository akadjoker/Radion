#ifndef RADION_PHYSICS_DYNAMICS_RIGIDBODY_H
#define RADION_PHYSICS_DYNAMICS_RIGIDBODY_H

#include "Component.h"
#include "ConvexHullComputer.h"
#include "Math.h"
#include "Types.h"
#include "collision/CollisionFilter.h"

#include <vector>

namespace Radion
{
class GameObject;
class Scene;
}

namespace Radion::Physics
{

class CollisionShape;
class CompoundShape;

// What the simulation is allowed to do with a body.
enum class BodyType : u8
{
    // Never moves and never responds to a force. Infinite mass and infinite
    // inertia, which is what makes a contact against it push only the other
    // side. The floor, a wall, the world.
    Static,

    // Integrated from forces and torques. The only kind that falls.
    Dynamic,

    // Moved by whoever owns it - an animation, a lift, a moving platform -
    // and unmoved by any contact. It still carries a velocity, so a dynamic
    // body resting on one is pushed along by it rather than sliding off a
    // surface that teleports underneath.
    Kinematic
};

// Moments of inertia about the centre of mass, for a body of uniform density.
// They belong here and not with the collision shapes: a body needs one to
// rotate correctly whether or not anything ever collides with it, and these
// are the standard closed forms rather than anything measured off geometry.
struct Inertia
{
    // `halfExtents` are half the box's size on each axis, matching how every
    // AABB in the engine is described.
    static glm::mat3 box(f32 mass, const glm::vec3& halfExtents);
    static glm::mat3 solidSphere(f32 mass, f32 radius);
    static glm::mat3 hollowSphere(f32 mass, f32 radius);
    // Along +Y, which is the engine's up and the axis a capsule stands on.
    static glm::mat3 cylinderY(f32 mass, f32 radius, f32 height);
    static glm::mat3 capsuleY(f32 mass, f32 radius, f32 cylinderHeight);
    // Any convex polyhedron, from its own half-edge mesh - the ONLY one of
    // these that measures the tensor off actual geometry instead of a
    // closed form. `faces` holds one edge index per face, walked with
    // getNextEdgeOfFace() the way ConvexHullComputer itself expects.
    static glm::mat3 convexHull(f32 mass, const glm::vec3* vertices, u32 vertexCount,
                                const Radion::Geometry::ConvexHullComputer::Edge* edges,
                                u32 edgeCount, const int* faces, u32 faceCount);
};

// Only tracks which of setSphere()/setBox()/setCapsule() was last called -
// never updated by rebuildColliderShape(), so it goes stale (frozen on
// whatever it was before) the moment a body's shape starts coming from
// collider components instead. usingColliderShape() is the one to read to
// know which of the two ways of describing a body is actually in effect;
// this enum has no Compound/Mesh case to add for that path, because there
// is no setCompound()/setMesh() this could ever name - both only ever come
// from rebuildColliderShape() collecting collider components, never from a
// direct call a caller makes.
enum class RigidBodyShape : u8
{
    None,
    Sphere,
    Box,
    Capsule
};

// One rigid body: position and orientation, their first derivatives, and the
// accumulators a step's forces and torques land in. It knows nothing about
// collision, about the scene, or about who owns it - contacts and constraints
// reach it through the impulse and force calls like anything else does.
//
// As a Component it also carries what a Scene needs to simulate it - shape,
// filter, friction, restitution, enabled - and the pose sync with its owner
// GameObject. A loose body (a Ragdoll part, a CharacterRigidBody, a test)
// never attaches to a GameObject and simply has no owner to sync with.
//
// The inertia tensor is kept in body space and rotated into world space once
// per step. Deviations from the reference port are marked where they occur:
// the three body types above and a per-body sleep epsilon.
class RigidBody : public Radion::Component
{
public:
    static constexpr ComponentType Type = ComponentType::RigidBody;

    RigidBody();
    ~RigidBody() override;
    // Component deletes copy; move is what lets a loose body (never attached
    // to a GameObject) live in a std::vector or come back from a factory
    // function by value - the tests and Ragdoll::build() both want that.
    // Shape ownership moves with it; the source is left with no shape so its
    // own destructor does not free what the destination now owns.
    RigidBody(RigidBody&& other) noexcept;
    RigidBody& operator=(RigidBody&& other) noexcept;

    void setBodyType(BodyType type);
    BodyType bodyType() const
    {
        return mBodyType;
    }
    // False for Static and Kinematic - both are infinite mass, and dividing
    // by their mass is the mistake this exists to make impossible.
    bool isDynamic() const
    {
        return mBodyType == BodyType::Dynamic;
    }

    // Mass of zero is refused rather than silently producing infinities: a
    // body with no mass is not a body, and "immovable" is setBodyType(Static).
    // mass() answers from the value the caller last set, not from the
    // currently active inverse mass - a Static or Kinematic body still has
    // an authored mass waiting for it if it is ever switched back to
    // Dynamic, and that is what the inspector and the serializer both want,
    // not the infinity inverseMass() reports while it is not Dynamic.
    void setMass(f32 mass);
    f32 mass() const;
    void setInverseMass(f32 inverseMass);
    f32 inverseMass() const
    {
        return mInverseMass;
    }
    bool hasFiniteMass() const
    {
        return mInverseMass > 0.0f;
    }

    // In BODY space. calculateDerivedData() rotates it into world space; the
    // world-space one is what the solver divides a torque by.
    //
    // Setting either of these by hand pins the tensor: it stops being derived
    // from the shape and the mass, and stays exactly as given until
    // clearInertiaOverride(). Left alone, a dynamic body recomputes it from
    // shape()->inertia(mass()) whenever its shape or its mass changes, which
    // is what keeps a 1200 kg chassis from spinning like a 1 kg one.
    void setInertiaTensor(const glm::mat3& inertiaTensor);
    glm::mat3 inertiaTensor() const;
    void setInverseInertiaTensor(const glm::mat3& inverseInertiaTensor);
    const glm::mat3& inverseInertiaTensor() const
    {
        return mInverseInertiaTensor;
    }
    const glm::mat3& inverseInertiaTensorWorld() const
    {
        return mInverseInertiaTensorWorld;
    }
    // Hands the tensor back to the shape, undoing a manual set.
    void clearInertiaOverride();
    bool hasInertiaOverride() const
    {
        return mInertiaOverridden;
    }

    // Per-second retention, applied as pow(damping, dt) so the result does
    // not change with the step size. 1 is no damping at all, which the
    // reference warns against: an integrator adds energy on its own, and
    // nothing to take it back out is how a stack slowly explodes.
    void setDamping(f32 linear, f32 angular);
    f32 linearDamping() const
    {
        return mLinearDamping;
    }
    f32 angularDamping() const
    {
        return mAngularDamping;
    }

    void setPosition(const glm::vec3& position);
    const glm::vec3& position() const
    {
        return mPosition;
    }
    void setOrientation(const glm::quat& orientation);
    const glm::quat& orientation() const
    {
        return mOrientation;
    }

    void setVelocity(const glm::vec3& velocity);
    const glm::vec3& velocity() const
    {
        return mVelocity;
    }
    void setAngularVelocity(const glm::vec3& angularVelocity);
    const glm::vec3& angularVelocity() const
    {
        return mAngularVelocity;
    }

    // Constant acceleration that ignores mass - gravity, and only gravity.
    // Kept apart from the force accumulator because a force has to be scaled
    // by inverse mass, and gravity accelerates everything equally.
    void setAcceleration(const glm::vec3& acceleration);
    const glm::vec3& acceleration() const
    {
        return mAcceleration;
    }
    // Acceleration the last step actually ran with, gravity included. Contact
    // resolution needs it to tell a resting body from a colliding one.
    const glm::vec3& lastFrameAcceleration() const
    {
        return mLastFrameAcceleration;
    }

    const glm::mat4& transform() const
    {
        return mTransform;
    }
    glm::vec3 pointToWorld(const glm::vec3& local) const;
    glm::vec3 pointToLocal(const glm::vec3& world) const;
    glm::vec3 directionToWorld(const glm::vec3& local) const;
    glm::vec3 directionToLocal(const glm::vec3& world) const;

    // The pose pullBodyPose() would write to the owner GameObject at this
    // alpha, without an owner or a write - for anything else that draws or
    // positions itself off this body (a Vehicle's wheels, a Ragdoll part)
    // and needs to agree with wherever the body actually ended up on
    // screen. Same alpha convention as pullBodyPose(): 0 is the previous
    // step's pose, 1 (or above) is exactly position()/orientation()/
    // transform(), byte for byte - the simulation itself always reads the
    // real pose through those three and never this one.
    glm::vec3 interpolatedPosition(f32 alpha) const;
    glm::quat interpolatedRotation(f32 alpha) const;
    glm::mat4 interpolatedTransform(f32 alpha) const;
    // World-space velocity of a point attached to the body - v + w x r. What
    // a contact point is actually moving at, and the reason a spinning body
    // scrapes rather than slides.
    glm::vec3 velocityAtPoint(const glm::vec3& worldPoint) const;

    // Forces accumulate over a step and are cleared by integrate().
    void addForce(const glm::vec3& force);
    void addForceAtPoint(const glm::vec3& force, const glm::vec3& worldPoint);
    void addForceAtBodyPoint(const glm::vec3& force, const glm::vec3& localPoint);
    void addTorque(const glm::vec3& torque);
    void clearAccumulators();

    // Impulses change velocity immediately instead of over a step. Contacts
    // and constraints are resolved this way; a force cannot be, because the
    // correction has to hold at the end of the step it was computed for.
    void applyLinearImpulse(const glm::vec3& impulse);
    void applyAngularImpulse(const glm::vec3& impulse);
    void applyImpulseAtPoint(const glm::vec3& impulse, const glm::vec3& worldPoint);
    // Split-impulse position correction: changes pose without adding kinetic
    // energy. Contacts and joints use this to remove drift.
    void applyPositionImpulseAtPoint(const glm::vec3& impulse, const glm::vec3& worldPoint);

    // A sleeping body is skipped by integrate() entirely. Waking is what any
    // force or impulse arriving does; falling asleep is decided by integrate()
    // from a running average of motion.
    void setAwake(bool awake);
    bool awake() const
    {
        return mAwake;
    }
    void setCanSleep(bool canSleep);
    bool canSleep() const
    {
        return mCanSleep;
    }
    void setSleepEpsilon(f32 epsilon);
    f32 sleepEpsilon() const
    {
        return mSleepEpsilon;
    }
    f32 motion() const
    {
        return mMotion;
    }

    // With this set, integrate() still keeps the motion average up to date
    // but never falls asleep on its own - the caller decides. Scene sets it,
    // because sleep belongs to a whole contact island and not to one body: a
    // box that stops moving before the stack under it has finished settling
    // must not drop out on its own, or it hangs in the air.
    void setSleepDeferred(bool deferred);
    bool sleepDeferred() const
    {
        return mSleepDeferred;
    }

    // Fast, small dynamic bodies (bullets, thrown projectiles) tunnel through
    // thin static geometry when the discrete step moves them further than
    // their own size in one go. Scene sweeps a marked body's centre from its
    // pre-step to post-step position each step and clamps it back to just
    // short of the first static hit - see Scene::solveBulletSweeps().
    // Costs a raycast per bullet body per step, so leave it off for anything
    // that does not need it.
    void setBullet(bool bullet)
    {
        mBullet = bullet;
    }
    bool isBullet() const
    {
        return mBullet;
    }

    // Rebuilds the transform and the world-space inverse inertia tensor from
    // position and orientation. integrate() ends with this; call it by hand
    // after setting state directly, or everything derived stays a step stale.
    void calculateDerivedData();

    // Split integration lets the world apply forces before solving contacts
    // and joints, then advance poses with the corrected velocities.
    void integrateForces(f32 duration);
    void integrateVelocity(f32 duration);

    // Convenience path for standalone users and the focused body tests.
    void integrate(f32 duration);

    void setShape(CollisionShape* shape); // non-owning; frees a previously owned one
    CollisionShape* shape() const
    {
        return mShape;
    }
    void setSphere(f32 radius);
    void setBox(const glm::vec3& halfExtents);
    void setCapsule(f32 radius, f32 height); // height is total, cap to cap
    RigidBodyShape shapeKind() const
    {
        return mShapeKind;
    }
    f32 radius() const
    {
        return mRadius;
    }
    const glm::vec3& halfExtents() const
    {
        return mHalfExtents;
    }
    f32 height() const
    {
        return mHeight;
    }
    f32 capsuleSegmentHalfHeight() const;

    // Collects every BoxCollider/SphereCollider/CapsuleCollider/PlaneCollider/
    // MeshCollider on the owner GameObject and, with `includeDescendants`,
    // every descendant too - stopping at one that carries its own RigidBody,
    // which is a different body - and assembles them into a CompoundShape
    // this body owns (the children themselves stay owned by their collider
    // components). A single collider with no local offset is used directly
    // instead, skipping the compound. `includeDescendants` is false for the
    // implicit static body Scene creates under a lone collider: Unity never
    // folds a child object's own collider into a parent's unless that parent
    // carries a real Rigidbody, so a hierarchy of bare colliders is that many
    // independent static bodies, not one compound. Called by Scene on every
    // collider add/remove/parameter/local-transform change; never per frame.
    // With none found, restores whatever setSphere()/setBox()/setCapsule()/
    // setShape() last set. `excluded` is a collider Scene is in the middle of
    // removing - still linked in its owner's component list at this point,
    // and left out of the collection.
    void rebuildColliderShape(bool includeDescendants = true, Radion::Component* excluded = nullptr);
    // Whether rebuildColliderShape() is currently supplying the shape - what
    // the inspector shows to say which of the two ways of describing a body
    // is the one actually in effect.
    bool usingColliderShape() const
    {
        return mUsingColliderShape;
    }
    // Called once per body per frame, before the physics step - a moved
    // collider's shape has to be right before contacts are generated off it.
    // Compares each collected collider's GameObject-to-body transform against
    // the one rebuildColliderShape() baked and only rebuilds (the expensive
    // part - it walks the subtree and touches CompoundShape) when one of them
    // actually differs; a body with every collider on its own GameObject, the
    // ordinary case, compares nothing (there is nothing to compare: the
    // relative transform is always identity) and a body with N of them pays N
    // cheap glm::mat4 compares against Scene's own already-cached
    // globalTransform(), never N rebuilds. A pure setSphere()/setBox()/
    // setCapsule() body has nothing tracked and returns immediately.
    void refreshColliderShapeIfMoved();

    // The GameObject a contact on this body should be reported against. A
    // body added to an object through the component system answers with that
    // object on its own; one built by hand - a Ragdoll part, a
    // CharacterRigidBody - has no owner at all, and whoever builds it says
    // here which object it stands for. Null means "nothing to report".
    void setContactObject(Radion::GameObject* object);
    Radion::GameObject* contactObject() const;

    void setFilter(const CollisionFilter& filter);
    const CollisionFilter& filter() const
    {
        return mFilter;
    }
    void setCollisionGroup(u32 group);
    u32 collisionGroup() const
    {
        return mFilter.group;
    }
    void setCollisionMask(u32 mask);
    u32 collisionMask() const
    {
        return mFilter.mask;
    }
    void setFriction(f32 friction);
    f32 friction() const
    {
        return mFriction;
    }
    void setRestitution(f32 restitution);
    f32 restitution() const
    {
        return mRestitution;
    }
    void setEnabled(bool enabled);
    bool enabled() const
    {
        return mEnabled;
    }

    Radion::Scene* scene() const
    {
        return mScene;
    }

    // True for the body Scene::notifyColliderShapeChanged() creates under a
    // lone collider with no RigidBody of its own - Unity's implicit static
    // collider. The inspector shows it in place of a normal RigidBody
    // section rather than letting it be authored or removed directly;
    // adding a real RigidBody through the usual menu instead clears this
    // flag on the one already there (componentTypeAllowsMultiple(RigidBody)
    // is false, so there is never a second slot to add into).
    bool isImplicit() const
    {
        return mImplicit;
    }
    void setImplicit(bool implicit)
    {
        mImplicit = implicit;
    }

private:
    friend class Radion::Scene;

    void applyBodyTypeMass();

    bool simulating() const;
    void pushOwnerPose();
    bool ownerMoved() const;
    // Snapshots position/orientation into mPreviousPosition/mPreviousRotation
    // before this step's integrateVelocity() moves them - what pullBodyPose()
    // interpolates from. Called by Scene for every simulated body, every
    // step, so the previous pose is always this same step's start and never
    // more than one step stale.
    void capturePreviousPose();
    // alpha is mPhysicsAccumulator / mFixedStep, in [0, 1): 0 is the previous
    // step's pose, approaching 1 is the upcoming step's. Position lerps;
    // orientation slerps, since a lerp between quaternions cuts the arc
    // short and reads as the wrong angular speed. alpha == 1.0f collapses to
    // exactly position()/orientation(), so this is also the path with
    // interpolation switched off.
    void pullBodyPose(f32 alpha);
    void rebuildOwnedShape();
    void notifyShapeChanged();
    void refreshInertiaFromShape();
    // Same policy as Scene::addBody(): a Dynamic body cannot carry a concave
    // shape (Trimesh/Plane, at any depth inside a Compound), so rather than
    // reject the whole body it drops just the shape and logs where and why -
    // called wherever rebuildColliderShape() installs a new mShape, since a
    // collider can turn concave after the body already exists.
    void rejectShapeIfUnsafeForDynamic();
    void moveFrom(RigidBody& other) noexcept;

    BodyType mBodyType = BodyType::Dynamic;

    f32 mInverseMass = 1.0f;
    glm::mat3 mInverseInertiaTensor{1.0f};
    glm::mat3 mInverseInertiaTensorWorld{1.0f};

    f32 mLinearDamping = 0.99f;
    f32 mAngularDamping = 0.99f;

    glm::vec3 mPosition{0.0f};
    glm::quat mOrientation{1.0f, 0.0f, 0.0f, 0.0f};
    glm::vec3 mVelocity{0.0f};
    glm::vec3 mAngularVelocity{0.0f};

    // This step's starting pose, captured by capturePreviousPose() before
    // integrateVelocity() advances position()/orientation() - what
    // pullBodyPose() interpolates from. Seeded to the current pose wherever
    // the body's pose changes outside the integrator (pushOwnerPose(), and
    // Scene::addBody() through it), so a body just placed or just dragged in
    // the editor never interpolates from a pose it was never actually at.
    glm::vec3 mPreviousPosition{0.0f};
    glm::quat mPreviousRotation{1.0f, 0.0f, 0.0f, 0.0f};

    glm::vec3 mAcceleration{0.0f};
    glm::vec3 mLastFrameAcceleration{0.0f};

    glm::vec3 mForceAccumulator{0.0f};
    glm::vec3 mTorqueAccumulator{0.0f};

    glm::mat4 mTransform{1.0f};

    // Mass and inertia as the caller set them, kept through a change to
    // Static or Kinematic so switching back to Dynamic restores the body
    // instead of leaving it with the infinite mass those two forced on it.
    f32 mDynamicInverseMass = 1.0f;
    glm::mat3 mDynamicInverseInertiaTensor{1.0f};

    bool mAwake = true;
    bool mCanSleep = true;
    bool mSleepDeferred = false;
    bool mBullet = false;
    f32 mMotion = 0.0f;
    f32 mSleepEpsilon = 0.3f;

    CollisionShape* mShape = nullptr;
    bool mOwnsShape = false;
    bool mInertiaOverridden = false;
    RigidBodyShape mShapeKind = RigidBodyShape::None;
    f32 mRadius = 0.5f;
    glm::vec3 mHalfExtents{0.5f};
    f32 mHeight = 1.0f;
    CollisionFilter mFilter;
    Radion::GameObject* mContactObject = nullptr;
    f32 mFriction = 0.5f;
    f32 mRestitution = 0.0f;
    bool mEnabled = true;

    // Owned by this body regardless of whether it ends up in use: rebuilding
    // just clears and refills it rather than freeing and reallocating on
    // every collider edit. Its children are never owned - they belong to the
    // collider components rebuildColliderShape() collected them from.
    CompoundShape* mColliderCompound = nullptr;
    bool mUsingColliderShape = false;
    bool mImplicit = false;
    bool mColliderShapeIncludeDescendants = true;

    // One entry per collider rebuildColliderShape() last found, purely for
    // refreshColliderShapeIfMoved() to compare against next frame - not the
    // shapes themselves, which CompoundShape already holds.
    struct TrackedCollider
    {
        Radion::GameObject* object = nullptr;
        glm::mat4 relativeTransform{1.0f};
    };
    std::vector<TrackedCollider> mTrackedColliders;
    // True when every TrackedCollider::object above is this body's own
    // GameObject - the ordinary case, where the relative transform is always
    // identity by construction and refreshColliderShapeIfMoved() has nothing
    // to compare. Set at the end of rebuildColliderShape() so the per-frame
    // check is one bool test instead of an inverse() paid whether or not any
    // collider actually lives on a child object.
    bool mTrackedCollidersAreLocal = true;

    Radion::Scene* mScene = nullptr;
    u32 mBodyKey = 0;
    u32 mStepSlot = 0;
    glm::vec3 mSyncedPosition{0.0f};
    glm::quat mSyncedRotation{1.0f, 0.0f, 0.0f, 0.0f};
};

} // namespace Radion::Physics

#endif // RADION_PHYSICS_DYNAMICS_RIGIDBODY_H
