#include "PCH.h"

#include "dynamics/RigidBody.h"

#include "BoxCollider.h"
#include "CapsuleCollider.h"
#include "GameObject.h"
#include "Log.h"
#include "MeshCollider.h"
#include "PlaneCollider.h"
#include "Scene.h"
#include "SphereCollider.h"
#include "collision/CollisionShape.h"

namespace Radion::Physics
{

namespace
{
// Sleep decides on a running average of v^2 + w^2, so a body that is briefly
// slow at the top of an arc is not mistaken for one that has stopped. The
// weight is raised to the step so the average decays at the same rate in
// seconds however often it is updated.
f32 motionBias(f32 duration)
{
    return std::pow(0.5f, duration);
}

bool finiteVec(const glm::vec3& v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

constexpr f32 kPoseSyncEpsilon = 1e-5f;
} // namespace

glm::mat3 Inertia::box(f32 mass, const glm::vec3& halfExtents)
{
    const glm::vec3 size = glm::abs(halfExtents) * 2.0f;
    const f32 factor = mass / 12.0f;
    const f32 x = size.x * size.x;
    const f32 y = size.y * size.y;
    const f32 z = size.z * size.z;
    return glm::mat3(glm::vec3(factor * (y + z), 0.0f, 0.0f),
                     glm::vec3(0.0f, factor * (x + z), 0.0f),
                     glm::vec3(0.0f, 0.0f, factor * (x + y)));
}

glm::mat3 Inertia::solidSphere(f32 mass, f32 radius)
{
    const f32 value = 0.4f * mass * radius * radius;
    return glm::mat3(glm::vec3(value, 0.0f, 0.0f), glm::vec3(0.0f, value, 0.0f),
                     glm::vec3(0.0f, 0.0f, value));
}

glm::mat3 Inertia::hollowSphere(f32 mass, f32 radius)
{
    const f32 value = (2.0f / 3.0f) * mass * radius * radius;
    return glm::mat3(glm::vec3(value, 0.0f, 0.0f), glm::vec3(0.0f, value, 0.0f),
                     glm::vec3(0.0f, 0.0f, value));
}

glm::mat3 Inertia::cylinderY(f32 mass, f32 radius, f32 height)
{
    const f32 radial = 0.5f * mass * radius * radius;
    const f32 lateral = (1.0f / 12.0f) * mass * (3.0f * radius * radius + height * height);
    return glm::mat3(glm::vec3(lateral, 0.0f, 0.0f), glm::vec3(0.0f, radial, 0.0f),
                     glm::vec3(0.0f, 0.0f, lateral));
}

glm::mat3 Inertia::convexHull(f32 mass, const glm::vec3* vertices, u32 vertexCount,
                              const Radion::Geometry::ConvexHullComputer::Edge* edges,
                              u32 edgeCount, const int* faces, u32 faceCount)
{
    using Edge = Radion::Geometry::ConvexHullComputer::Edge;
    (void)edgeCount;

    // Signed tetrahedron decomposition: every face triangle plus the hull's
    // own centroid forms a tetrahedron, and both the volume and the
    // second-moment matrix are sums of those tetrahedra's own closed-form
    // contributions - the same triangle-fan walk VoronoiShatter::shatter
    // already uses to accumulate volume and centroid, extended here to also
    // accumulate the inertia terms.
    if (vertexCount < 4 || faceCount == 0 || mass <= 0.0f)
        return glm::mat3(0.0f);

    f32 volume6 = 0.0f;
    glm::vec3 centroid(0.0f);
    for (u32 faceIndex = 0; faceIndex < faceCount; ++faceIndex)
    {
        const Edge* edge = &edges[static_cast<usize>(faces[faceIndex])];
        int v0 = edge->getSourceVertex();
        int v1 = edge->getTargetVertex();
        edge = edge->getNextEdgeOfFace();
        int v2 = edge->getTargetVertex();
        while (v2 != v0)
        {
            const f32 signedVolume = glm::dot(vertices[v0], glm::cross(vertices[v1], vertices[v2]));
            volume6 += signedVolume;
            centroid += signedVolume * (vertices[v0] + vertices[v1] + vertices[v2]);
            edge = edge->getNextEdgeOfFace();
            v1 = v2;
            v2 = edge->getTargetVertex();
        }
    }
    if (std::abs(volume6) < 1.0e-12f)
        return glm::mat3(0.0f);
    centroid /= volume6 * 4.0f;
    const f32 volume = volume6 / 6.0f;

    // Second moment of the reference tetrahedron (apex at the origin, the
    // other three vertices at the unit axis points) - a fixed matrix, derived
    // once by integrating u_i*u_j over the standard simplex {u,v,w >= 0,
    // u+v+w <= 1}: a!b!c!/(a+b+c+3)! gives 1/60 on the diagonal (a=2) and
    // 1/120 off it (a=b=1). Every actual tetrahedron below maps to this one
    // through its own Jacobian, so it is only computed once.
    const glm::mat3 referenceMoment(glm::vec3(1.0f / 60.0f, 1.0f / 120.0f, 1.0f / 120.0f),
                                    glm::vec3(1.0f / 120.0f, 1.0f / 60.0f, 1.0f / 120.0f),
                                    glm::vec3(1.0f / 120.0f, 1.0f / 120.0f, 1.0f / 60.0f));

    glm::mat3 secondMoment(0.0f);
    for (u32 faceIndex = 0; faceIndex < faceCount; ++faceIndex)
    {
        const Edge* edge = &edges[static_cast<usize>(faces[faceIndex])];
        int v0 = edge->getSourceVertex();
        int v1 = edge->getTargetVertex();
        edge = edge->getNextEdgeOfFace();
        int v2 = edge->getTargetVertex();
        while (v2 != v0)
        {
            // Tetrahedron (centroid, v0, v1, v2), apex at the centroid - so
            // measuring from the centroid puts the apex at the local origin,
            // and the integral below is already the contribution to the
            // inertia about the centroid, with no parallel-axis shift needed.
            const glm::vec3 a = vertices[v0] - centroid;
            const glm::vec3 b = vertices[v1] - centroid;
            const glm::vec3 c = vertices[v2] - centroid;
            const glm::mat3 jacobian(a, b, c);
            const f32 signedDeterminant = glm::dot(a, glm::cross(b, c));
            secondMoment += signedDeterminant * (jacobian * referenceMoment *
                                                 glm::transpose(jacobian));
            edge = edge->getNextEdgeOfFace();
            v1 = v2;
            v2 = edge->getTargetVertex();
        }
    }

    const f32 density = mass / volume;
    const glm::mat3 s = secondMoment * density;
    const f32 sxx = s[0][0];
    const f32 syy = s[1][1];
    const f32 szz = s[2][2];
    const f32 sxy = 0.5f * (s[0][1] + s[1][0]);
    const f32 sxz = 0.5f * (s[0][2] + s[2][0]);
    const f32 syz = 0.5f * (s[1][2] + s[2][1]);

    return glm::mat3(glm::vec3(syy + szz, -sxy, -sxz), glm::vec3(-sxy, sxx + szz, -syz),
                     glm::vec3(-sxz, -syz, sxx + syy));
}

glm::mat3 Inertia::capsuleY(f32 mass, f32 radius, f32 cylinderHeight)
{
    // Split the mass between the cylinder and the two hemispheres by volume,
    // then move each hemisphere's own tensor out to where it actually sits
    // with the parallel axis theorem - a capsule treated as one cylinder
    // spins visibly wrong once the caps are a real share of its length.
    const f32 radiusSquared = radius * radius;
    const f32 cylinderVolume = glm::pi<f32>() * radiusSquared * cylinderHeight;
    const f32 sphereVolume = (4.0f / 3.0f) * glm::pi<f32>() * radiusSquared * radius;
    const f32 total = cylinderVolume + sphereVolume;
    if (total <= 0.0f)
        return solidSphere(mass, radius);

    const f32 cylinderMass = mass * (cylinderVolume / total);
    const f32 sphereMass = mass * (sphereVolume / total);

    const f32 radial = 0.5f * cylinderMass * radiusSquared + 0.4f * sphereMass * radiusSquared;

    f32 lateral = (1.0f / 12.0f) * cylinderMass *
                  (3.0f * radiusSquared + cylinderHeight * cylinderHeight);
    const f32 offset = cylinderHeight * 0.5f + 0.375f * radius;
    lateral += 0.4f * sphereMass * radiusSquared + sphereMass * offset * offset;

    return glm::mat3(glm::vec3(lateral, 0.0f, 0.0f), glm::vec3(0.0f, radial, 0.0f),
                     glm::vec3(0.0f, 0.0f, lateral));
}

RigidBody::RigidBody() : Component(Type)
{
    // Awake AND seeded above the threshold, which is what setAwake(true)
    // means. Setting only the flag left the motion average at zero, and
    // since sleep is decided on that average, a body that starts at rest and
    // is then let go fell asleep on its first step - before it had moved far
    // enough for the average to catch up with it. It then hung in the air.
    setAwake(true);
    calculateDerivedData();
}

RigidBody::~RigidBody()
{
    // A loose body outliving nothing but itself - a test local, a ragdoll
    // part, a character's own body - would otherwise leave the scene holding
    // a pointer to freed memory until its next step walked over it.
    if (mScene)
        mScene->removeBody(*this);
    if (mOwnsShape)
        delete mShape;
    delete mColliderCompound; // never the children it merely points at
}

RigidBody::RigidBody(RigidBody&& other) noexcept : Component(Type)
{
    moveFrom(other);
}

RigidBody& RigidBody::operator=(RigidBody&& other) noexcept
{
    if (this == &other)
        return *this;
    if (mOwnsShape)
        delete mShape;
    delete mColliderCompound;
    moveFrom(other);
    return *this;
}

void RigidBody::moveFrom(RigidBody& other) noexcept
{
    // The scene stores bodies by address, so a registered one cannot follow a
    // move: its entry would still name the old object. The source leaves the
    // scene and the destination arrives unregistered, to be added by whoever
    // now owns it.
    if (other.mScene)
        other.mScene->removeBody(other);

    mBodyType = other.mBodyType;
    mInverseMass = other.mInverseMass;
    mInverseInertiaTensor = other.mInverseInertiaTensor;
    mInverseInertiaTensorWorld = other.mInverseInertiaTensorWorld;
    mLinearDamping = other.mLinearDamping;
    mAngularDamping = other.mAngularDamping;
    mPosition = other.mPosition;
    mOrientation = other.mOrientation;
    mPreviousPosition = other.mPreviousPosition;
    mPreviousRotation = other.mPreviousRotation;
    mVelocity = other.mVelocity;
    mAngularVelocity = other.mAngularVelocity;
    mAcceleration = other.mAcceleration;
    mLastFrameAcceleration = other.mLastFrameAcceleration;
    mForceAccumulator = other.mForceAccumulator;
    mTorqueAccumulator = other.mTorqueAccumulator;
    mTransform = other.mTransform;
    mDynamicInverseMass = other.mDynamicInverseMass;
    mDynamicInverseInertiaTensor = other.mDynamicInverseInertiaTensor;
    mAwake = other.mAwake;
    mCanSleep = other.mCanSleep;
    mSleepDeferred = other.mSleepDeferred;
    mBullet = other.mBullet;
    mMotion = other.mMotion;
    mSleepEpsilon = other.mSleepEpsilon;
    mShape = other.mShape;
    mOwnsShape = other.mOwnsShape;
    mShapeKind = other.mShapeKind;
    mRadius = other.mRadius;
    mHalfExtents = other.mHalfExtents;
    mHeight = other.mHeight;
    mFilter = other.mFilter;
    mFriction = other.mFriction;
    mRestitution = other.mRestitution;
    mEnabled = other.mEnabled;
    mScene = nullptr;
    mBodyKey = 0;
    mStepSlot = 0;
    mSyncedPosition = other.mSyncedPosition;
    mSyncedRotation = other.mSyncedRotation;
    mColliderCompound = other.mColliderCompound;
    mUsingColliderShape = other.mUsingColliderShape;
    mImplicit = other.mImplicit;
    mColliderShapeIncludeDescendants = other.mColliderShapeIncludeDescendants;
    mTrackedColliders = std::move(other.mTrackedColliders);
    mTrackedCollidersAreLocal = other.mTrackedCollidersAreLocal;

    other.mShape = nullptr;
    other.mOwnsShape = false;
    other.mColliderCompound = nullptr;
    other.mUsingColliderShape = false;
    other.mImplicit = false;
}

void RigidBody::setBodyType(BodyType type)
{
    if (mBodyType == type)
        return;
    mBodyType = type;
    applyBodyTypeMass();
    if (type != BodyType::Dynamic)
    {
        clearAccumulators();
        mLastFrameAcceleration = glm::vec3(0.0f);
    }
    setAwake(true);
    notifyShapeChanged();
}

void RigidBody::applyBodyTypeMass()
{
    if (mBodyType == BodyType::Dynamic)
    {
        mInverseMass = mDynamicInverseMass;
        mInverseInertiaTensor = mDynamicInverseInertiaTensor;
    }
    else
    {
        // Infinite mass and infinite inertia. An impulse divided by these
        // changes nothing, which is exactly what "a contact does not move
        // this" means to the solver - no special case anywhere else.
        mInverseMass = 0.0f;
        mInverseInertiaTensor = glm::mat3(0.0f);
    }
    calculateDerivedData();
}

void RigidBody::setMass(f32 mass)
{
    if (!(mass > 0.0f) || !std::isfinite(mass))
    {
        Log::error("RigidBody: mass must be finite and above zero - use BodyType::Static for an "
                   "immovable body");
        return;
    }
    setInverseMass(1.0f / mass);
}

f32 RigidBody::mass() const
{
    if (mDynamicInverseMass <= 0.0f)
        return std::numeric_limits<f32>::infinity();
    return 1.0f / mDynamicInverseMass;
}

void RigidBody::setInverseMass(f32 inverseMass)
{
    if (!std::isfinite(inverseMass) || inverseMass < 0.0f)
    {
        Log::error("RigidBody: inverse mass must be finite and not negative");
        return;
    }
    mDynamicInverseMass = inverseMass;
    if (mBodyType == BodyType::Dynamic)
        mInverseMass = inverseMass;
    refreshInertiaFromShape();
}

void RigidBody::setInertiaTensor(const glm::mat3& inertiaTensor)
{
    const f32 determinant = glm::determinant(inertiaTensor);
    if (!std::isfinite(determinant) || std::abs(determinant) < 1e-12f)
    {
        Log::error("RigidBody: inertia tensor is not invertible - a body with zero inertia about "
                   "an axis spins without limit around it");
        return;
    }
    setInverseInertiaTensor(glm::inverse(inertiaTensor));
}

glm::mat3 RigidBody::inertiaTensor() const
{
    const f32 determinant = glm::determinant(mInverseInertiaTensor);
    if (std::abs(determinant) < 1e-12f)
        return glm::mat3(0.0f);
    return glm::inverse(mInverseInertiaTensor);
}

void RigidBody::setInverseInertiaTensor(const glm::mat3& inverseInertiaTensor)
{
    mInertiaOverridden = true;
    mDynamicInverseInertiaTensor = inverseInertiaTensor;
    if (mBodyType == BodyType::Dynamic)
    {
        mInverseInertiaTensor = inverseInertiaTensor;
        calculateDerivedData();
    }
}

void RigidBody::setDamping(f32 linear, f32 angular)
{
    mLinearDamping = glm::clamp(linear, 0.0f, 1.0f);
    mAngularDamping = glm::clamp(angular, 0.0f, 1.0f);
}

void RigidBody::setPosition(const glm::vec3& position)
{
    if (!finiteVec(position))
        return;
    mPosition = position;
    calculateDerivedData();
}

void RigidBody::setOrientation(const glm::quat& orientation)
{
    if (!std::isfinite(orientation.w) || !finiteVec(glm::vec3(orientation.x, orientation.y,
                                                              orientation.z)))
        return;
    mOrientation = orientation;
    calculateDerivedData();
}

void RigidBody::setVelocity(const glm::vec3& velocity)
{
    if (!finiteVec(velocity))
        return;
    mVelocity = velocity;
}

void RigidBody::setAngularVelocity(const glm::vec3& angularVelocity)
{
    if (!finiteVec(angularVelocity))
        return;
    mAngularVelocity = angularVelocity;
}

void RigidBody::setAcceleration(const glm::vec3& acceleration)
{
    if (!finiteVec(acceleration))
        return;
    mAcceleration = acceleration;
}

glm::vec3 RigidBody::pointToWorld(const glm::vec3& local) const
{
    return glm::vec3(mTransform * glm::vec4(local, 1.0f));
}

glm::vec3 RigidBody::pointToLocal(const glm::vec3& world) const
{
    return glm::conjugate(mOrientation) * (world - mPosition);
}

glm::vec3 RigidBody::directionToWorld(const glm::vec3& local) const
{
    return mOrientation * local;
}

glm::vec3 RigidBody::directionToLocal(const glm::vec3& world) const
{
    return glm::conjugate(mOrientation) * world;
}

glm::vec3 RigidBody::velocityAtPoint(const glm::vec3& worldPoint) const
{
    return mVelocity + glm::cross(mAngularVelocity, worldPoint - mPosition);
}

void RigidBody::addForce(const glm::vec3& force)
{
    if (!isDynamic() || !finiteVec(force))
        return;
    mForceAccumulator += force;
    setAwake(true);
}

void RigidBody::addForceAtPoint(const glm::vec3& force, const glm::vec3& worldPoint)
{
    if (!isDynamic() || !finiteVec(force) || !finiteVec(worldPoint))
        return;
    // The torque is the offset from the centre of mass crossed with the
    // force. This is the whole reason a body rotates from a hit that is not
    // aimed at its middle.
    mForceAccumulator += force;
    mTorqueAccumulator += glm::cross(worldPoint - mPosition, force);
    setAwake(true);
}

void RigidBody::addForceAtBodyPoint(const glm::vec3& force, const glm::vec3& localPoint)
{
    addForceAtPoint(force, pointToWorld(localPoint));
}

void RigidBody::addTorque(const glm::vec3& torque)
{
    if (!isDynamic() || !finiteVec(torque))
        return;
    mTorqueAccumulator += torque;
    setAwake(true);
}

void RigidBody::clearAccumulators()
{
    mForceAccumulator = glm::vec3(0.0f);
    mTorqueAccumulator = glm::vec3(0.0f);
}

void RigidBody::applyLinearImpulse(const glm::vec3& impulse)
{
    if (!isDynamic() || !finiteVec(impulse))
        return;
    mVelocity += impulse * mInverseMass;
    setAwake(true);
}

void RigidBody::applyAngularImpulse(const glm::vec3& impulse)
{
    if (!isDynamic() || !finiteVec(impulse))
        return;
    mAngularVelocity += mInverseInertiaTensorWorld * impulse;
    setAwake(true);
}

void RigidBody::applyImpulseAtPoint(const glm::vec3& impulse, const glm::vec3& worldPoint)
{
    if (!isDynamic() || !finiteVec(impulse) || !finiteVec(worldPoint))
        return;
    mVelocity += impulse * mInverseMass;
    mAngularVelocity += mInverseInertiaTensorWorld * glm::cross(worldPoint - mPosition, impulse);
    setAwake(true);
}

void RigidBody::applyPositionImpulseAtPoint(const glm::vec3& impulse,
                                            const glm::vec3& worldPoint)
{
    if (!isDynamic() || !finiteVec(impulse) || !finiteVec(worldPoint))
        return;
    const glm::vec3 arm = worldPoint - mPosition;
    mPosition += impulse * mInverseMass;
    const glm::vec3 angularStep =
        mInverseInertiaTensorWorld * glm::cross(arm, impulse);
    const glm::quat spin(0.0f, angularStep);
    mOrientation += 0.5f * spin * mOrientation;
    calculateDerivedData();
}

void RigidBody::setAwake(bool awake)
{
    if (awake)
    {
        mAwake = true;
        // Seeded above the threshold so the very next step does not put it
        // straight back to sleep before anything has had time to happen.
        mMotion = mSleepEpsilon * 2.0f;
        return;
    }
    mAwake = false;
    mVelocity = glm::vec3(0.0f);
    mAngularVelocity = glm::vec3(0.0f);
}

void RigidBody::setCanSleep(bool canSleep)
{
    mCanSleep = canSleep;
    if (!canSleep && !mAwake)
        setAwake(true);
}

void RigidBody::setSleepEpsilon(f32 epsilon)
{
    mSleepEpsilon = glm::max(epsilon, 0.0f);
}

void RigidBody::setSleepDeferred(bool deferred)
{
    mSleepDeferred = deferred;
}

void RigidBody::calculateDerivedData()
{
    mOrientation = glm::normalize(mOrientation);

    const glm::mat3 rotation = glm::mat3_cast(mOrientation);
    mTransform = glm::mat4(rotation);
    mTransform[3] = glm::vec4(mPosition, 1.0f);

    // The tensor is stored in body space because that is where it is
    // constant. Rotating it into world space is R * I * R^T, and it has to
    // happen every step the orientation changes - a torque is applied in
    // world space and there is nothing to divide it by otherwise.
    mInverseInertiaTensorWorld = rotation * mInverseInertiaTensor * glm::transpose(rotation);
}

void RigidBody::integrateForces(f32 duration)
{
    if (duration <= 0.0f || !std::isfinite(duration))
        return;
    if (!isDynamic() || !mAwake)
        return;

    mLastFrameAcceleration = mAcceleration + mForceAccumulator * mInverseMass;
    const glm::vec3 angularAcceleration = mInverseInertiaTensorWorld * mTorqueAccumulator;
    mVelocity += mLastFrameAcceleration * duration;
    mAngularVelocity += angularAcceleration * duration;
    mVelocity *= std::pow(mLinearDamping, duration);
    mAngularVelocity *= std::pow(mAngularDamping, duration);

    clearAccumulators();
}

void RigidBody::integrateVelocity(f32 duration)
{
    if (duration <= 0.0f || !std::isfinite(duration) || mBodyType == BodyType::Static)
        return;
    if (mBodyType == BodyType::Dynamic && !mAwake)
        return;

    mPosition += mVelocity * duration;
    const glm::quat spin(0.0f, mAngularVelocity * duration);
    mOrientation += 0.5f * spin * mOrientation;
    calculateDerivedData();

    if (mBodyType == BodyType::Kinematic)
    {
        clearAccumulators();
        return;
    }

    if (!mCanSleep)
        return;

    const f32 currentMotion =
        glm::dot(mVelocity, mVelocity) + glm::dot(mAngularVelocity, mAngularVelocity);
    const f32 bias = motionBias(duration);
    mMotion = bias * mMotion + (1.0f - bias) * currentMotion;
    if (mMotion < mSleepEpsilon && !mSleepDeferred)
        setAwake(false);
    else if (mMotion > 10.0f * mSleepEpsilon)
        // Capped so a body that has been thrown hard does not need as long to
        // settle as it spent moving.
        mMotion = 10.0f * mSleepEpsilon;
}

void RigidBody::integrate(f32 duration)
{
    integrateForces(duration);
    integrateVelocity(duration);
}

void RigidBody::setShape(CollisionShape* shape)
{
    if (mOwnsShape)
        delete mShape;
    mShape = shape;
    mOwnsShape = false;
    mShapeKind = RigidBodyShape::None;
    notifyShapeChanged();
}

void RigidBody::setSphere(f32 radius)
{
    mShapeKind = RigidBodyShape::Sphere;
    mRadius = radius;
    rebuildOwnedShape();
}

void RigidBody::setBox(const glm::vec3& halfExtents)
{
    mShapeKind = RigidBodyShape::Box;
    mHalfExtents = halfExtents;
    rebuildOwnedShape();
}

void RigidBody::setCapsule(f32 radius, f32 height)
{
    mShapeKind = RigidBodyShape::Capsule;
    mRadius = radius;
    mHeight = height;
    rebuildOwnedShape();
}

f32 RigidBody::capsuleSegmentHalfHeight() const
{
    return glm::max(mHeight * 0.5f - mRadius, 0.0f);
}

void RigidBody::setContactObject(Radion::GameObject* object)
{
    mContactObject = object;
}

Radion::GameObject* RigidBody::contactObject() const
{
    return mContactObject ? mContactObject : owner();
}

void RigidBody::setFilter(const CollisionFilter& filter)
{
    mFilter = filter;
    notifyShapeChanged();
}

void RigidBody::setCollisionGroup(u32 group)
{
    mFilter.group = group;
    notifyShapeChanged();
}

void RigidBody::setCollisionMask(u32 mask)
{
    mFilter.mask = mask;
    notifyShapeChanged();
}

void RigidBody::setFriction(f32 friction)
{
    mFriction = friction;
}

void RigidBody::setRestitution(f32 restitution)
{
    mRestitution = restitution;
}

void RigidBody::setEnabled(bool enabled)
{
    mEnabled = enabled;
    notifyShapeChanged();
}

bool RigidBody::simulating() const
{
    const GameObject* object = owner();
    return active() && (!object || (object->isActiveInHierarchy() && !object->disposed()));
}

void RigidBody::pushOwnerPose()
{
    const GameObject* object = owner();
    if (!object)
        return;
    mSyncedPosition = object->globalPosition();
    mSyncedRotation = object->globalRotation();
    setPosition(mSyncedPosition);
    setOrientation(mSyncedRotation);
    // The body just jumped to wherever the object/editor put it - a real
    // teleport, not a step's worth of motion. Previous has to jump with it,
    // or the next pullBodyPose() interpolates from a pose the body was
    // never actually at and the object visibly slides in from the old spot.
    mPreviousPosition = mPosition;
    mPreviousRotation = mOrientation;
    if (mBodyType == BodyType::Static && mScene)
        mScene->markStaticBroadphaseDirty();
}

bool RigidBody::ownerMoved() const
{
    const GameObject* object = owner();
    if (!object)
        return false;
    const glm::vec3 delta = object->globalPosition() - mSyncedPosition;
    if (glm::dot(delta, delta) > kPoseSyncEpsilon * kPoseSyncEpsilon)
        return true;
    const f32 alignment = glm::abs(glm::dot(object->globalRotation(), mSyncedRotation));
    return alignment < 1.0f - kPoseSyncEpsilon;
}

void RigidBody::capturePreviousPose()
{
    mPreviousPosition = mPosition;
    mPreviousRotation = mOrientation;
}

// alpha == 1.0f has to fall through to exactly position()/orientation()/
// transform(), byte for byte, so interpolation switched off (or a step that
// consumed the whole accumulator) is identical to the pre-interpolation
// behaviour. glm::mix and glm::slerp both already reduce to their second
// operand at alpha 1, but the branch also skips the interpolation work
// entirely on what is by far the common case (every step but the last
// fractional one runs at alpha == 1 the frame nothing else advances).
glm::vec3 RigidBody::interpolatedPosition(f32 alpha) const
{
    return alpha >= 1.0f ? mPosition : glm::mix(mPreviousPosition, mPosition, alpha);
}

glm::quat RigidBody::interpolatedRotation(f32 alpha) const
{
    return alpha >= 1.0f ? mOrientation : glm::slerp(mPreviousRotation, mOrientation, alpha);
}

glm::mat4 RigidBody::interpolatedTransform(f32 alpha) const
{
    if (alpha >= 1.0f)
        return mTransform;
    glm::mat4 transform(glm::mat3_cast(interpolatedRotation(alpha)));
    transform[3] = glm::vec4(interpolatedPosition(alpha), 1.0f);
    return transform;
}

void RigidBody::pullBodyPose(f32 alpha)
{
    GameObject* object = owner();
    if (!object)
        return;
    object->setGlobalPosition(interpolatedPosition(alpha));
    object->setGlobalRotation(interpolatedRotation(alpha));
    // Synced against what was just WRITTEN to the object, not the body's own
    // mPosition/mOrientation: ownerMoved() only ever asks "does the object's
    // pose still match what physics itself put there", and with alpha < 1
    // what physics put there is the interpolated pose, not mPosition. Syncing
    // to mPosition instead would make every interpolated frame read back as
    // "the user moved it" - the object is always at the interpolated pose,
    // never at mPosition, while alpha stays below 1 - and pushOwnerPose()
    // would teleport the simulation onto the visual pose every single frame.
    mSyncedPosition = object->globalPosition();
    mSyncedRotation = object->globalRotation();
}

void RigidBody::rebuildOwnedShape()
{
    if (mOwnsShape)
        delete mShape;
    switch (mShapeKind)
    {
    case RigidBodyShape::Sphere:
        mShape = new SphereShape(mRadius);
        break;
    case RigidBodyShape::Box:
        mShape = new BoxShape(mHalfExtents);
        break;
    case RigidBodyShape::Capsule:
        mShape = new CapsuleShape(mRadius, capsuleSegmentHalfHeight());
        break;
    default:
        mShape = nullptr;
        break;
    }
    mOwnsShape = mShape != nullptr;

    glm::mat3 inertia(1.0f);
    switch (mShapeKind)
    {
    case RigidBodyShape::Sphere:
        inertia = Inertia::solidSphere(mass(), mRadius);
        break;
    case RigidBodyShape::Box:
        inertia = Inertia::box(mass(), mHalfExtents);
        break;
    case RigidBodyShape::Capsule:
        inertia = Inertia::capsuleY(mass(), mRadius, capsuleSegmentHalfHeight() * 2.0f);
        break;
    default:
        break;
    }
    if (mShapeKind != RigidBodyShape::None)
        setInertiaTensor(inertia);

    notifyShapeChanged();
}

void RigidBody::notifyShapeChanged()
{
    refreshInertiaFromShape();
    if (mScene && mBodyType == BodyType::Static)
        mScene->markStaticBroadphaseDirty();
}

// The inverse tensor starts out as the identity, which is a 1 kg.m^2 body
// about every axis. A chassis left at that spins under the wheels' lateral
// impulses no matter what mass it was given, so a dynamic body with a shape
// derives the real one here - the same Inertia::box(mass, extents) call a
// hand-built body makes right after setMass().
void RigidBody::refreshInertiaFromShape()
{
    if (mInertiaOverridden || mBodyType != BodyType::Dynamic || !mShape)
        return;

    const f32 bodyMass = mass();
    if (!std::isfinite(bodyMass) || bodyMass <= 0.0f)
        return;

    const glm::mat3 tensor = mShape->inertia(bodyMass);
    const f32 determinant = glm::determinant(tensor);
    if (!std::isfinite(determinant) || std::abs(determinant) < 1e-12f)
        return;

    mDynamicInverseInertiaTensor = glm::inverse(tensor);
    mInverseInertiaTensor = mDynamicInverseInertiaTensor;
    calculateDerivedData();
}

void RigidBody::clearInertiaOverride()
{
    mInertiaOverridden = false;
    refreshInertiaFromShape();
}

namespace
{
// One entry per collider found. `relativeTransform` is the GameObject chain
// alone, body to collider's owner - what refreshColliderShapeIfMoved()
// compares next frame, since a collider's own center/size/etc. changing
// already rebuilds through its setter and needs no polling. `shapeTransform`
// is `relativeTransform` composed with the collider's own localTransform()
// (center/orientation) - what addChild() actually wants.
struct FoundCollider
{
    Physics::CollisionShape* shape = nullptr;
    Radion::GameObject* object = nullptr;
    glm::mat4 relativeTransform{1.0f};
    glm::mat4 shapeTransform{1.0f};
};

template <class T>
void collectOne(Radion::GameObject& object, const glm::mat4& relativeTransform,
                Radion::Component* excluded, std::vector<FoundCollider>& out)
{
    const usize count = object.componentCount<T>();
    for (usize i = 0; i < count; ++i)
    {
        T* collider = object.getComponentAt<T>(i);
        if (collider == excluded || !collider->active() || !collider->shape())
            continue;
        FoundCollider found;
        found.shape = const_cast<Physics::CollisionShape*>(
            static_cast<const Physics::CollisionShape*>(collider->shape()));
        found.object = &object;
        found.relativeTransform = relativeTransform;
        found.shapeTransform = relativeTransform * collider->localTransform();
        out.push_back(found);
    }
}

void collectMeshColliders(Radion::GameObject& object, const glm::mat4& relativeTransform,
                          Radion::Component* excluded, std::vector<FoundCollider>& out)
{
    const usize count = object.componentCount<Radion::MeshCollider>();
    for (usize i = 0; i < count; ++i)
    {
        Radion::MeshCollider* collider = object.getComponentAt<Radion::MeshCollider>(i);
        if (collider == excluded || !collider->active() || !collider->shape())
            continue;
        FoundCollider found;
        found.shape = const_cast<Physics::CollisionShape*>(collider->shape());
        found.object = &object;
        found.relativeTransform = relativeTransform;
        found.shapeTransform = relativeTransform;
        out.push_back(found);
    }
}

// Walks `object` and, with `includeDescendants`, every descendant, stopping
// at one that carries its own RigidBody - that descendant is a different
// body, and its colliders are its own to collect the next time it rebuilds.
// `relativeTransform` is the object's transform relative to the body's own
// GameObject, composed fresh at every level rather than read from
// globalTransform() so a body under a moving parent still collects correct
// local offsets.
void collectColliders(Radion::GameObject& object, const glm::mat4& relativeTransform,
                      bool isRoot, bool includeDescendants, Radion::Component* excluded,
                      std::vector<FoundCollider>& out)
{
    if (!isRoot && object.getComponent<RigidBody>())
        return;

    collectOne<Radion::BoxCollider>(object, relativeTransform, excluded, out);
    collectOne<Radion::SphereCollider>(object, relativeTransform, excluded, out);
    collectOne<Radion::CapsuleCollider>(object, relativeTransform, excluded, out);
    collectOne<Radion::PlaneCollider>(object, relativeTransform, excluded, out);
    collectMeshColliders(object, relativeTransform, excluded, out);

    if (!includeDescendants)
        return;

    const usize childCount = object.childCount();
    for (usize i = 0; i < childCount; ++i)
    {
        Radion::GameObject* child = object.child(i);
        collectColliders(*child, relativeTransform * child->localTransform(), false, true,
                         excluded, out);
    }
}

// Fixed tolerance alone is wrong at both ends: a level object offset or
// scaled by 100 has translation/basis magnitudes where a float's own ULP
// already exceeds a small absolute epsilon (spurious rebuilds from nothing
// but re-derivation noise), while a tiny prop at scale 0.01 would need real
// movement far smaller than a fixed epsilon to ever be seen. Relative to
// each column's own magnitude, with a small absolute floor for the near-zero
// case, is correct at every scale a level actually uses.
constexpr f32 kRelativeEpsilon = 1e-4f;
constexpr f32 kAbsoluteFloor = 1e-6f;

bool columnChanged(const glm::vec3& baked, const glm::vec3& current)
{
    const f32 tolerance = kAbsoluteFloor + kRelativeEpsilon * glm::length(baked);
    return glm::length(current - baked) > tolerance;
}

bool relativeTransformChanged(const glm::mat4& baked, const glm::mat4& current)
{
    return columnChanged(glm::vec3(baked[0]), glm::vec3(current[0])) ||
           columnChanged(glm::vec3(baked[1]), glm::vec3(current[1])) ||
           columnChanged(glm::vec3(baked[2]), glm::vec3(current[2])) ||
           columnChanged(glm::vec3(baked[3]), glm::vec3(current[3]));
}
} // namespace

void RigidBody::rebuildColliderShape(bool includeDescendants, Radion::Component* excluded)
{
    mColliderShapeIncludeDescendants = includeDescendants;

    GameObject* object = owner();
    if (!object)
    {
        mUsingColliderShape = false;
        mTrackedColliders.clear();
        mTrackedCollidersAreLocal = true;
        return;
    }

    std::vector<FoundCollider> found;
    collectColliders(*object, glm::mat4(1.0f), true, includeDescendants, excluded, found);

    mTrackedColliders.clear();
    mTrackedColliders.reserve(found.size());
    mTrackedCollidersAreLocal = true;
    for (const FoundCollider& collider : found)
    {
        mTrackedColliders.push_back({collider.object, collider.relativeTransform});
        if (collider.object != object)
            mTrackedCollidersAreLocal = false;
    }

    if (found.empty())
    {
        mUsingColliderShape = false;
        if (mShape == mColliderCompound)
        {
            mShape = nullptr;
            mShapeKind = RigidBodyShape::None;
        }
        rebuildOwnedShape();
        return;
    }

    mUsingColliderShape = true;

    // shapeTransform, not relativeTransform: the latter is only the
    // GameObject chain and is identity for the ordinary "one collider on the
    // body's own object" case regardless of that collider's own center/
    // direction, which live in shapeTransform. Using relativeTransform here
    // used the raw shape untransformed and silently dropped center/direction
    // whenever this fast path applied - which was every time.
    if (found.size() == 1 && !relativeTransformChanged(glm::mat4(1.0f), found.front().shapeTransform))
    {
        if (mOwnsShape)
            delete mShape;
        mOwnsShape = false;
        mShape = found.front().shape;
        rejectShapeIfUnsafeForDynamic();
        notifyShapeChanged();
        return;
    }

    if (mOwnsShape)
        delete mShape;
    mOwnsShape = false;

    if (!mColliderCompound)
        mColliderCompound = new CompoundShape();
    mColliderCompound->clear();
    for (const FoundCollider& collider : found)
        mColliderCompound->addChild(collider.shape, collider.shapeTransform);

    mShape = mColliderCompound;
    rejectShapeIfUnsafeForDynamic();
    notifyShapeChanged();
}

void RigidBody::rejectShapeIfUnsafeForDynamic()
{
    if (!isDynamic() || CollisionShape::isDynamicSafe(mShape))
        return;
    GameObject* object = owner();
    Log::error("RigidBody: '%s' is Dynamic but its collider is concave (Trimesh/Plane) - the "
              "shape is dropped, so the object falls with no collision; turn Convex on in its "
              "MeshCollider or set the body back to Static/Kinematic",
              object ? object->name().c_str() : "?");
    mShape = nullptr;
}

void RigidBody::refreshColliderShapeIfMoved()
{
    // The overwhelming common case - every collider on the body's own
    // GameObject, relative transform always identity by construction - never
    // even reaches the inverse() below, which is a real 4x4 inversion and
    // not worth paying once per body per frame just to prove nothing moved.
    if (mTrackedColliders.empty() || mTrackedCollidersAreLocal)
        return;

    GameObject* object = owner();
    if (!object)
        return;
    const glm::mat4 inverseBodyTransform = glm::inverse(object->globalTransform());

    for (const TrackedCollider& tracked : mTrackedColliders)
    {
        if (!tracked.object)
            continue;
        const glm::mat4 current = inverseBodyTransform * tracked.object->globalTransform();
        if (relativeTransformChanged(tracked.relativeTransform, current))
        {
            rebuildColliderShape(mColliderShapeIncludeDescendants);
            return;
        }
    }
}

} // namespace Radion::Physics
