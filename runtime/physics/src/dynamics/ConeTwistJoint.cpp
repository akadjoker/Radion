#include "PCH.h"

#include "dynamics/ConeTwistJoint.h"

#include "GameObject.h"
#include "JointAxis.h"
#include "Scene.h"
#include "dynamics/RigidBody.h"

namespace Radion::Physics
{

namespace
{

// Port of Quat::GetSwingTwist (fisica/JoltPhysics-5.5.0/Jolt/Math/Quat.inl:269-283).
// Both Jolt::Quat and glm::quat store components as (x, y, z, w); glm's
// constructor only takes them in (w, x, y, z) order, so that argument
// reordering is the only change against the reference.
void swingTwistDecompose(const glm::quat& q, glm::quat& outSwing, glm::quat& outTwist)
{
    const f32 x = q.x, y = q.y, z = q.z, w = q.w;
    const f32 s = std::sqrt(w * w + x * x);
    if (s != 0.0f)
    {
        outTwist = glm::quat(w / s, x / s, 0.0f, 0.0f);
        outSwing = glm::quat(s, 0.0f, (w * y - x * z) / s, (w * z + x * y) / s);
    }
    else
    {
        outTwist = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        outSwing = q;
    }
}

// Port of Ellipse::IsInside/GetClosestPoint (fisica/JoltPhysics-5.5.0/Jolt/
// Geometry/Ellipse.h:22-63) plus the wraparound test SwingTwistConstraintPart
// ::sDistanceToMinShorter (SwingTwistConstraintPart.h:160-172), specialised
// to the always-symmetric cone case (SwingTwistConstraintPart.h:286-297: the
// cone ellipse only ever uses the max half angle, its min mirrors it).
glm::vec2 ellipseClosestPoint(const glm::vec2& point, f32 a, f32 b)
{
    const f32 aSq = a * a;
    const f32 bSq = b * b;
    f32 t = 0.0f;
    for (u32 iteration = 0; iteration < 32; ++iteration)
    {
        const f32 tPlusASq = t + aSq;
        const f32 tPlusBSq = t + bSq;
        const f32 gt = ((a * point.x) / tPlusASq) * ((a * point.x) / tPlusASq) +
                      ((b * point.y) / tPlusBSq) * ((b * point.y) / tPlusBSq) - 1.0f;
        if (std::abs(gt) < 1.0e-6f)
            return glm::vec2(aSq * point.x / tPlusASq, bSq * point.y / tPlusBSq);
        const f32 gtAccent = -2.0f * (aSq * point.x * point.x / (tPlusASq * tPlusASq * tPlusASq) +
                                     bSq * point.y * point.y / (tPlusBSq * tPlusBSq * tPlusBSq));
        t = t - gt / gtAccent;
    }
    return glm::vec2(aSq * point.x / (t + aSq), bSq * point.y / (t + bSq));
}

// Port of SwingTwistConstraintPart::ClampSwingTwist's cone branch
// (SwingTwistConstraintPart.h:283-297), specialised to the two-degrees-of-
// freedom case (both swing half angles nonzero) - the only shape the
// ragdoll uses. ioSwing.w is assumed already made non-negative by the
// caller, as Jolt's ClampSwingTwist does at :186-188.
bool clampSwingCone(glm::quat& ioSwing, f32 halfAngleY, f32 halfAngleZ)
{
    const f32 sinHalfY = std::sin(0.5f * halfAngleY);
    const f32 sinHalfZ = std::sin(0.5f * halfAngleZ);
    const glm::vec2 point(ioSwing.y, ioSwing.z);
    if ((point.x / sinHalfY) * (point.x / sinHalfY) + (point.y / sinHalfZ) * (point.y / sinHalfZ) <=
        1.0f)
        return false;
    const glm::vec2 closest = ellipseClosestPoint(point, sinHalfY, sinHalfZ);
    const f32 w = std::sqrt(glm::max(0.0f, 1.0f - closest.x * closest.x - closest.y * closest.y));
    ioSwing = glm::quat(w, 0.0f, closest.x, closest.y);
    return true;
}

// Port of SwingTwistConstraintPart::ClampSwingTwist's twist branch
// (SwingTwistConstraintPart.h:199-218) plus sDistanceToMinShorter
// (:160-172). ioTwist.w is assumed already made non-negative by the caller.
bool clampTwist(glm::quat& ioTwist, f32 sinHalfMin, f32 sinHalfMax, f32 cosHalfMin, f32 cosHalfMax,
                bool& outMinClosest)
{
    f32 deltaMin = sinHalfMin - ioTwist.x;
    f32 deltaMax = ioTwist.x - sinHalfMax;
    if (deltaMin <= 0.0f && deltaMax <= 0.0f)
        return false;
    deltaMin = std::abs(deltaMin);
    if (deltaMin > 1.0f)
        deltaMin = 2.0f - deltaMin;
    deltaMax = std::abs(deltaMax);
    if (deltaMax > 1.0f)
        deltaMax = 2.0f - deltaMax;
    outMinClosest = deltaMin < deltaMax;
    ioTwist = outMinClosest ? glm::quat(cosHalfMin, sinHalfMin, 0.0f, 0.0f)
                           : glm::quat(cosHalfMax, sinHalfMax, 0.0f, 0.0f);
    return true;
}

glm::vec3 normalizedPerpendicular(const glm::vec3& v)
{
    if (std::abs(v.x) > std::abs(v.y))
    {
        const f32 length = std::sqrt(v.x * v.x + v.z * v.z);
        return glm::vec3(v.z, 0.0f, -v.x) / length;
    }
    const f32 length = std::sqrt(v.y * v.y + v.z * v.z);
    return glm::vec3(0.0f, v.z, -v.y) / length;
}

glm::quat invInitialOrientationXZ(const glm::vec3& xAxisA, const glm::vec3& zAxisA,
                                  const glm::vec3& xAxisB, const glm::vec3& zAxisB)
{
    if (xAxisA == xAxisB && zAxisA == zAxisB)
        return glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
    const glm::mat3 basisA(xAxisA, glm::cross(zAxisA, xAxisA), zAxisA);
    const glm::mat3 basisB(xAxisB, glm::cross(zAxisB, xAxisB), zAxisB);
    return glm::quat_cast(basisB) * glm::conjugate(glm::quat_cast(basisA));
}

}

ConeTwistJoint::ConeTwistJoint() : Joint(JointKind::ConeTwist)
{
}

ConeTwistJoint::ConeTwistJoint(RigidBody& a, RigidBody& b, const glm::vec3& worldAnchor,
                               const glm::vec3& worldTwistAxis, const glm::vec3& worldPlaneAxis)
    : Joint(JointKind::ConeTwist)
{
    configure(a, b, worldAnchor, worldTwistAxis, worldPlaneAxis);
}

ConeTwistJoint::ConeTwistJoint(RigidBody& a, const glm::vec3& localAnchorA,
                               const glm::vec3& localTwistAxisA, const glm::vec3& localPlaneAxisA,
                               RigidBody& b, const glm::vec3& localAnchorB,
                               const glm::vec3& localTwistAxisB, const glm::vec3& localPlaneAxisB)
    : Joint(JointKind::ConeTwist), mBodyA(&a), mBodyB(&b), mLocalAnchorA(localAnchorA),
      mLocalAnchorB(localAnchorB),
      mLocalTwistAxisA(detail::normalizedAxisOr(localTwistAxisA, glm::vec3(1.0f, 0.0f, 0.0f))),
      mLocalPlaneAxisA(detail::normalizedAxisOr(localPlaneAxisA, glm::vec3(0.0f, 0.0f, 1.0f))),
      mLocalTwistAxisB(detail::normalizedAxisOr(localTwistAxisB, glm::vec3(1.0f, 0.0f, 0.0f))),
      mLocalPlaneAxisB(detail::normalizedAxisOr(localPlaneAxisB, glm::vec3(0.0f, 0.0f, 1.0f))),
      mInverseInitialOrientation(invInitialOrientationXZ(mLocalTwistAxisA, mLocalPlaneAxisA,
                                                          mLocalTwistAxisB, mLocalPlaneAxisB))
{
}

void ConeTwistJoint::configure(RigidBody& a, RigidBody& b, const glm::vec3& worldAnchor,
                               const glm::vec3& worldTwistAxis, const glm::vec3& worldPlaneAxis)
{
    mBodyA = &a;
    mBodyB = &b;
    mLocalAnchorA = a.pointToLocal(worldAnchor);
    mLocalAnchorB = b.pointToLocal(worldAnchor);
    const glm::vec3 twistAxis = detail::normalizedAxisOr(worldTwistAxis, glm::vec3(1.0f, 0.0f, 0.0f));
    glm::vec3 planeAxis = detail::normalizedAxisOr(worldPlaneAxis, glm::vec3(0.0f, 0.0f, 1.0f));
    const f32 dot = glm::dot(twistAxis, planeAxis);
    if (std::abs(dot) > 0.999f)
        planeAxis = normalizedPerpendicular(twistAxis);
    else
        planeAxis = glm::normalize(planeAxis - dot * twistAxis);
    mLocalTwistAxisA = glm::normalize(a.directionToLocal(twistAxis));
    mLocalPlaneAxisA = glm::normalize(a.directionToLocal(planeAxis));
    mLocalTwistAxisB = glm::normalize(b.directionToLocal(twistAxis));
    mLocalPlaneAxisB = glm::normalize(b.directionToLocal(planeAxis));
    mInverseInitialOrientation = invInitialOrientationXZ(mLocalTwistAxisA, mLocalPlaneAxisA,
                                                         mLocalTwistAxisB, mLocalPlaneAxisB);
}

void ConeTwistJoint::rebuild()
{
    GameObject* self = owner();
    GameObject* other = connectedBody();
    if (!self || !other)
        return;
    RigidBody* a = self->getComponent<RigidBody>();
    RigidBody* b = other->getComponent<RigidBody>();
    if (!a || !b)
        return;
    const glm::vec3 worldTwistAxis = self->globalRotation() * glm::normalize(mAuthoredTwistAxis);
    const glm::vec3 worldPlaneAxis = self->globalRotation() * glm::normalize(mAuthoredPlaneAxis);
    configure(*a, *b, self->globalPosition(), worldTwistAxis, worldPlaneAxis);
    self->scene()->addJoint(this);
    mBuilt = true;
}

void ConeTwistJoint::setAuthoredTwistAxis(const glm::vec3& axis)
{
    if (glm::length(axis) > 1.0e-6f)
        mAuthoredTwistAxis = glm::normalize(axis);
}

const glm::vec3& ConeTwistJoint::authoredTwistAxis() const
{
    return mAuthoredTwistAxis;
}

void ConeTwistJoint::setAuthoredPlaneAxis(const glm::vec3& axis)
{
    if (glm::length(axis) > 1.0e-6f)
        mAuthoredPlaneAxis = glm::normalize(axis);
}

const glm::vec3& ConeTwistJoint::authoredPlaneAxis() const
{
    return mAuthoredPlaneAxis;
}

RigidBody* ConeTwistJoint::bodyA() const
{
    return mBodyA;
}

RigidBody* ConeTwistJoint::bodyB() const
{
    return mBodyB;
}

glm::vec3 ConeTwistJoint::anchorWorldA() const
{
    return mBodyA->pointToWorld(mLocalAnchorA);
}

glm::vec3 ConeTwistJoint::anchorWorldB() const
{
    return mBodyB->pointToWorld(mLocalAnchorB);
}

glm::vec3 ConeTwistJoint::axisWorld() const
{
    return glm::normalize(mBodyA->directionToWorld(mLocalTwistAxisA));
}

void ConeTwistJoint::setSwingLimits(f32 halfAngleY, f32 halfAngleZ)
{
    mSwingHalfAngleY = glm::clamp(halfAngleY, 0.0f, glm::pi<f32>());
    mSwingHalfAngleZ = glm::clamp(halfAngleZ, 0.0f, glm::pi<f32>());
}

f32 ConeTwistJoint::swingHalfAngleY() const
{
    return mSwingHalfAngleY;
}

f32 ConeTwistJoint::swingHalfAngleZ() const
{
    return mSwingHalfAngleZ;
}

void ConeTwistJoint::setTwistLimits(f32 minAngle, f32 maxAngle)
{
    mTwistMinAngle = glm::clamp(minAngle, -glm::pi<f32>(), 0.0f);
    mTwistMaxAngle = glm::clamp(maxAngle, 0.0f, glm::pi<f32>());
}

f32 ConeTwistJoint::twistMinAngle() const
{
    return mTwistMinAngle;
}

f32 ConeTwistJoint::twistMaxAngle() const
{
    return mTwistMaxAngle;
}

void ConeTwistJoint::calculatePositionProperties()
{
    mArmA = mBodyA->directionToWorld(mLocalAnchorA);
    mArmB = mBodyB->directionToWorld(mLocalAnchorB);
    glm::mat3 inverseEffectiveMass(0.0f);
    const glm::vec3 axes[] = {glm::vec3(1.0f, 0.0f, 0.0f), glm::vec3(0.0f, 1.0f, 0.0f),
                              glm::vec3(0.0f, 0.0f, 1.0f)};
    for (u32 axis = 0; axis < 3; ++axis)
    {
        glm::vec3 response = axes[axis] * (mBodyA->inverseMass() + mBodyB->inverseMass());
        response += glm::cross(
            mBodyA->inverseInertiaTensorWorld() * glm::cross(mArmA, axes[axis]), mArmA);
        response += glm::cross(
            mBodyB->inverseInertiaTensorWorld() * glm::cross(mArmB, axes[axis]), mArmB);
        inverseEffectiveMass[axis] = response;
    }
    const f32 determinant = glm::determinant(inverseEffectiveMass);
    if (std::abs(determinant) > 1.0e-9f && std::isfinite(determinant))
        mPositionEffectiveMass = glm::inverse(inverseEffectiveMass);
    else
    {
        mPositionEffectiveMass = glm::mat3(0.0f);
        mTotalPositionImpulse = glm::vec3(0.0f);
    }
}

void ConeTwistJoint::calculateConstraintFrame()
{
    // constraint_body1_to_world = mBody1->GetRotation() * mConstraintToBody1
    // (SwingTwistConstraint.cpp:208) - built here from the stored axis pair
    // instead of a stored quaternion, matching HingeJoint/UniversalJoint's
    // own frame storage.
    mWorldTwistAxis = glm::normalize(mBodyA->directionToWorld(mLocalTwistAxisA));
    mWorldPlaneAxis = glm::normalize(mBodyA->directionToWorld(mLocalPlaneAxisA));
    mWorldNormalAxis = glm::cross(mWorldPlaneAxis, mWorldTwistAxis);
}

void ConeTwistJoint::calculateLimitEffectiveMass(const glm::vec3& axis, f32& effectiveMass) const
{
    // Port of AngleConstraintPart::CalculateInverseEffectiveMass
    // (AngleConstraintPart.h:62-72), reused the same way HingeJoint's own
    // hinge-limit effective mass is computed (HingeJoint.cpp:347-349).
    const f32 inverseEffectiveMass = glm::dot(
        axis, mBodyA->inverseInertiaTensorWorld() * axis + mBodyB->inverseInertiaTensorWorld() * axis);
    effectiveMass = inverseEffectiveMass > 1.0e-9f ? 1.0f / inverseEffectiveMass : 0.0f;
}

void ConeTwistJoint::calculateSwingTwistProperties()
{
    calculateConstraintFrame();

    // q = constraint_body1_to_world.Conjugated() * constraint_body2_to_world
    // (SwingTwistConstraint.cpp:210), expressed through the inverse-initial-
    // orientation convention HingeJoint/UniversalJoint already use instead of
    // Jolt's separate mConstraintToBody1/2 quaternions - see the porting
    // report's coordinate-convention section.
    const glm::quat q = mBodyB->orientation() * mInverseInitialOrientation *
                       glm::conjugate(mBodyA->orientation());

    glm::quat swing, twist;
    swingTwistDecompose(q, swing, twist);

    // Ensure quaternions have w > 0 (SwingTwistConstraintPart.h:186-191).
    bool negateSwing = swing.w < 0.0f;
    if (negateSwing)
        swing = glm::quat(-swing.w, -swing.x, -swing.y, -swing.z);
    bool negateTwist = twist.w < 0.0f;
    if (negateTwist)
        twist = glm::quat(-twist.w, -twist.x, -twist.y, -twist.z);

    mSwing = swing;
    mTwist = twist;

    const glm::quat originalSwing = swing;
    const bool swingClamped =
        mSwingHalfAngleY < glm::pi<f32>() * 0.999f || mSwingHalfAngleZ < glm::pi<f32>() * 0.999f
            ? clampSwingCone(swing, mSwingHalfAngleY, mSwingHalfAngleZ)
            : false;

    mSwingActive = swingClamped;
    if (swingClamped)
    {
        // Axis of rotation from clamped swing to swing (SwingTwistConstraint
        // Part.h:396-407).
        const glm::quat twistToWorldCurrent = mBodyA->orientation() * originalSwing;
        const glm::quat twistToWorldDesired = mBodyA->orientation() * swing;
        const glm::vec3 currentAxis = twistToWorldCurrent * glm::vec3(1.0f, 0.0f, 0.0f);
        const glm::vec3 desiredAxis = twistToWorldDesired * glm::vec3(1.0f, 0.0f, 0.0f);
        glm::vec3 limitAxis = glm::cross(desiredAxis, currentAxis);
        const f32 len = glm::length(limitAxis);
        if (len > 1.0e-9f)
        {
            mWorldSwingLimitAxis = limitAxis / len;
            calculateLimitEffectiveMass(mWorldSwingLimitAxis, mSwingLimitEffectiveMass);
            if (mSwingLimitEffectiveMass == 0.0f)
                mSwingActive = false;
        }
        else
            mSwingActive = false;
    }
    if (!mSwingActive)
    {
        mSwingLimitEffectiveMass = 0.0f;
        mTotalSwingLimitImpulse = 0.0f;
    }

    const bool twistLocked = mTwistMaxAngle - mTwistMinAngle < glm::radians(1.0f);
    const bool twistFree = mTwistMinAngle <= -glm::radians(179.5f) && mTwistMaxAngle >= glm::radians(179.5f);
    bool twistClamped = false;
    bool minClosest = true;
    if (twistLocked)
    {
        twistClamped = twist.x != 0.0f;
        if (twistClamped)
            twist = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
    }
    else if (!twistFree)
    {
        const f32 sinHalfMin = std::sin(0.5f * mTwistMinAngle);
        const f32 sinHalfMax = std::sin(0.5f * mTwistMaxAngle);
        const f32 cosHalfMin = std::cos(0.5f * mTwistMinAngle);
        const f32 cosHalfMax = std::cos(0.5f * mTwistMaxAngle);
        twistClamped = clampTwist(twist, sinHalfMin, sinHalfMax, cosHalfMin, cosHalfMax, minClosest);
    }

    mTwistActive = twistClamped;
    mTwistMinClosest = minClosest;
    if (twistClamped)
    {
        // (constraint_body1_to_world * q_swing).RotateAxisX(), flipped on min
        // (SwingTwistConstraintPart.h:423-433).
        const glm::quat twistToWorld = mBodyA->orientation() * originalSwing;
        glm::vec3 limitAxis = twistToWorld * glm::vec3(1.0f, 0.0f, 0.0f);
        if (minClosest)
            limitAxis = -limitAxis;
        mWorldTwistLimitAxis = limitAxis;
        calculateLimitEffectiveMass(mWorldTwistLimitAxis, mTwistLimitEffectiveMass);
        if (mTwistLimitEffectiveMass == 0.0f)
            mTwistActive = false;
    }
    if (!mTwistActive)
    {
        mTwistLimitEffectiveMass = 0.0f;
        mTotalTwistLimitImpulse = 0.0f;
    }
}

void ConeTwistJoint::setup(f32 duration)
{
    calculatePositionProperties();
    calculateSwingTwistProperties();
    if (mPreviousDuration > 0.0f)
    {
        const f32 ratio = duration / mPreviousDuration;
        mTotalPositionImpulse *= ratio;
        mTotalSwingLimitImpulse *= ratio;
        mTotalTwistLimitImpulse *= ratio;
    }
    else
    {
        mTotalPositionImpulse = glm::vec3(0.0f);
        mTotalSwingLimitImpulse = 0.0f;
        mTotalTwistLimitImpulse = 0.0f;
    }
    mPreviousDuration = duration;
}

void ConeTwistJoint::applyLinearImpulse(const glm::vec3& impulse)
{
    if (mBodyA->isDynamic())
    {
        mBodyA->setVelocity(mBodyA->velocity() - impulse * mBodyA->inverseMass());
        mBodyA->setAngularVelocity(
            mBodyA->angularVelocity() -
            mBodyA->inverseInertiaTensorWorld() * glm::cross(mArmA, impulse));
    }
    if (mBodyB->isDynamic())
    {
        mBodyB->setVelocity(mBodyB->velocity() + impulse * mBodyB->inverseMass());
        mBodyB->setAngularVelocity(
            mBodyB->angularVelocity() +
            mBodyB->inverseInertiaTensorWorld() * glm::cross(mArmB, impulse));
    }
}

void ConeTwistJoint::applyAngularImpulse(const glm::vec3& impulse)
{
    if (mBodyA->isDynamic())
        mBodyA->setAngularVelocity(mBodyA->angularVelocity() -
                                   mBodyA->inverseInertiaTensorWorld() * impulse);
    if (mBodyB->isDynamic())
        mBodyB->setAngularVelocity(mBodyB->angularVelocity() +
                                   mBodyB->inverseInertiaTensorWorld() * impulse);
}

void ConeTwistJoint::warmStart()
{
    applyLinearImpulse(mTotalPositionImpulse);
    if (mSwingActive)
        applyAngularImpulse(mWorldSwingLimitAxis * mTotalSwingLimitImpulse);
    if (mTwistActive)
        applyAngularImpulse(mWorldTwistLimitAxis * mTotalTwistLimitImpulse);
}

void ConeTwistJoint::solveVelocity()
{
    const glm::vec3 relativeVelocity =
        mBodyB->velocity() + glm::cross(mBodyB->angularVelocity(), mArmB) -
        mBodyA->velocity() - glm::cross(mBodyA->angularVelocity(), mArmA);
    const glm::vec3 positionImpulse = -(mPositionEffectiveMass * relativeVelocity);
    mTotalPositionImpulse += positionImpulse;
    applyLinearImpulse(positionImpulse);

    // Port of SwingTwistConstraintPart::SolveVelocityConstraint
    // (SwingTwistConstraintPart.h:469-485): each active limit is a one-sided
    // AngleConstraintPart clamped to [-inf, 0] or [0, inf] depending on which
    // side of the range it hit.
    if (mSwingActive)
    {
        const f32 relative =
            glm::dot(mWorldSwingLimitAxis, mBodyA->angularVelocity() - mBodyB->angularVelocity());
        const f32 impulse = mSwingLimitEffectiveMass * relative;
        const f32 previous = mTotalSwingLimitImpulse;
        mTotalSwingLimitImpulse = glm::min(previous + impulse, 0.0f);
        applyAngularImpulse(mWorldSwingLimitAxis * (mTotalSwingLimitImpulse - previous));
    }

    if (mTwistActive)
    {
        const f32 relative =
            glm::dot(mWorldTwistLimitAxis, mBodyA->angularVelocity() - mBodyB->angularVelocity());
        const f32 impulse = mTwistLimitEffectiveMass * relative;
        const f32 previous = mTotalTwistLimitImpulse;
        mTotalTwistLimitImpulse = glm::min(previous + impulse, 0.0f);
        applyAngularImpulse(mWorldTwistLimitAxis * (mTotalTwistLimitImpulse - previous));
    }
}

void ConeTwistJoint::solvePosition(f32 baumgarte)
{
    calculatePositionProperties();
    const glm::vec3 pointA = mBodyA->position() + mArmA;
    const glm::vec3 pointB = mBodyB->position() + mArmB;
    const glm::vec3 positionImpulse = -(mPositionEffectiveMass * (pointB - pointA)) * baumgarte;
    mBodyA->applyPositionImpulseAtPoint(-positionImpulse, pointA);
    mBodyB->applyPositionImpulseAtPoint(positionImpulse, pointB);

    // Jolt corrects all three rotational DOF in one RotationEulerConstraintPart
    // shot here (SwingTwistConstraintPart.h:501-508); our solver has no such
    // 3-DOF position part, so - matching HingeJoint's own limit position
    // solve (HingeJoint.cpp:531-554) - each active limit axis is corrected
    // on its own. See the porting report's deviation #1.
    calculateSwingTwistProperties();

    if (mSwingActive)
    {
        const glm::quat originalSwing = mSwing;
        glm::quat clampedSwing = originalSwing;
        clampSwingCone(clampedSwing, mSwingHalfAngleY, mSwingHalfAngleZ);
        const glm::vec3 currentAxis = (mBodyA->orientation() * originalSwing) * glm::vec3(1.0f, 0.0f, 0.0f);
        const glm::vec3 desiredAxis = (mBodyA->orientation() * clampedSwing) * glm::vec3(1.0f, 0.0f, 0.0f);
        const f32 error = std::acos(glm::clamp(glm::dot(currentAxis, desiredAxis), -1.0f, 1.0f));
        if (error > 1.0e-6f && mSwingLimitEffectiveMass > 0.0f)
        {
            const f32 lambda = -mSwingLimitEffectiveMass * baumgarte * error;
            if (mBodyA->isDynamic())
            {
                const glm::vec3 step = mBodyA->inverseInertiaTensorWorld() * mWorldSwingLimitAxis * -lambda;
                const glm::quat spin(0.0f, step.x, step.y, step.z);
                mBodyA->setOrientation(mBodyA->orientation() + 0.5f * spin * mBodyA->orientation());
            }
            if (mBodyB->isDynamic())
            {
                const glm::vec3 step = mBodyB->inverseInertiaTensorWorld() * mWorldSwingLimitAxis * lambda;
                const glm::quat spin(0.0f, step.x, step.y, step.z);
                mBodyB->setOrientation(mBodyB->orientation() + 0.5f * spin * mBodyB->orientation());
            }
        }
    }

    if (mTwistActive)
    {
        f32 error = 2.0f * std::atan(mTwist.x / glm::max(mTwist.w, 1.0e-6f));
        error -= mTwistMinClosest ? mTwistMinAngle : mTwistMaxAngle;
        const f32 lambda = -mTwistLimitEffectiveMass * baumgarte * error;
        if (mBodyA->isDynamic())
        {
            const glm::vec3 step = mBodyA->inverseInertiaTensorWorld() * mWorldTwistLimitAxis * -lambda;
            const glm::quat spin(0.0f, step.x, step.y, step.z);
            mBodyA->setOrientation(mBodyA->orientation() + 0.5f * spin * mBodyA->orientation());
        }
        if (mBodyB->isDynamic())
        {
            const glm::vec3 step = mBodyB->inverseInertiaTensorWorld() * mWorldTwistLimitAxis * lambda;
            const glm::quat spin(0.0f, step.x, step.y, step.z);
            mBodyB->setOrientation(mBodyB->orientation() + 0.5f * spin * mBodyB->orientation());
        }
    }
}

}
