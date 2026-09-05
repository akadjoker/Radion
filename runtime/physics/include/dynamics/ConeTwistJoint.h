#ifndef RADION_PHYSICS_DYNAMICS_CONETWISTJOINT_H
#define RADION_PHYSICS_DYNAMICS_CONETWISTJOINT_H

#include "Math.h"
#include "dynamics/Joint.h"

namespace Radion::Physics
{

// Port of Jolt's SwingTwistConstraint (fisica/JoltPhysics-5.5.0/Jolt/Physics/
// Constraints/SwingTwistConstraint.h/.cpp), narrowed to the cone swing shape
// (SwingTwistConstraintPart.h's ESwingType::Cone branch only - Pyramid, the
// asymmetric-per-axis shape, is not ported). Decomposes the relative
// rotation in constraint space into swing*twist (constraint-space X is the
// twist axis, Y/Z the swing plane, exactly as Quat::GetSwingTwist does),
// clamps swing to an elliptic cone (half-angles swingLimitY/swingLimitZ) and
// twist to [twistMin, twistMax], and drives both limits plus the ball-socket
// anchor through this engine's own per-axis AngleConstraintPart-style
// solve (the same one-DOF effective-mass/impulse-clamp pattern HingeJoint
// already uses for its own limit) rather than Jolt's solver. The position
// solve corrects swing and twist axes one at a time (HingeJoint's own
// pattern) instead of Jolt's single 3-DOF RotationEulerConstraintPart -
// deliberate, reported deviation; see the porting report.
class ConeTwistJoint final : public Joint
{
public:
    ConeTwistJoint();
    ConeTwistJoint(RigidBody& a, RigidBody& b, const glm::vec3& worldAnchor,
                   const glm::vec3& worldTwistAxis, const glm::vec3& worldPlaneAxis);
    ConeTwistJoint(RigidBody& a, const glm::vec3& localAnchorA, const glm::vec3& localTwistAxisA,
                   const glm::vec3& localPlaneAxisA, RigidBody& b, const glm::vec3& localAnchorB,
                   const glm::vec3& localTwistAxisB, const glm::vec3& localPlaneAxisB);
    void configure(RigidBody& a, RigidBody& b, const glm::vec3& worldAnchor,
                  const glm::vec3& worldTwistAxis, const glm::vec3& worldPlaneAxis);
    void rebuild() override;

    RigidBody* bodyA() const override;
    RigidBody* bodyB() const override;
    void setup(f32 duration) override;
    void warmStart() override;
    void solveVelocity() override;
    void solvePosition(f32 baumgarte) override;

    glm::vec3 anchorWorldA() const override;
    glm::vec3 anchorWorldB() const override;
    bool hasAxis() const override
    {
        return true;
    }
    glm::vec3 axisWorld() const override;

    // Half-angles of the elliptic swing cone, radians, each clamped to
    // (0, pi) - Jolt's SwingTwistConstraintPart::SetLimits (cone branch is
    // always symmetric around 0, see SwingTwistConstraint.h:26-28).
    void setSwingLimits(f32 halfAngleY, f32 halfAngleZ);
    f32 swingHalfAngleY() const;
    f32 swingHalfAngleZ() const;

    // Twist limit around the constraint-space X axis, radians.
    void setTwistLimits(f32 minAngle, f32 maxAngle);
    f32 twistMinAngle() const;
    f32 twistMaxAngle() const;

    void setAuthoredTwistAxis(const glm::vec3& axis);
    const glm::vec3& authoredTwistAxis() const;
    void setAuthoredPlaneAxis(const glm::vec3& axis);
    const glm::vec3& authoredPlaneAxis() const;

private:
    void calculatePositionProperties();
    void calculateConstraintFrame();
    void calculateSwingTwistProperties();
    void calculateLimitEffectiveMass(const glm::vec3& axis, f32& effectiveMass) const;
    void applyLinearImpulse(const glm::vec3& impulse);
    void applyAngularImpulse(const glm::vec3& impulse);

    // Null until rebuild() resolves them - see HingeJoint.
    RigidBody* mBodyA = nullptr;
    RigidBody* mBodyB = nullptr;
    glm::vec3 mLocalAnchorA{0.0f};
    glm::vec3 mLocalAnchorB{0.0f};
    // Constraint-space basis in each body's local frame: X = twist, Z = plane,
    // Y = plane x twist - mirrors Jolt's mConstraintToBody1/2 (SwingTwist
    // Constraint.h:166-167), stored as the two basis axes rather than a quat
    // to match how HingeJoint/UniversalJoint already store their frames.
    glm::vec3 mLocalTwistAxisA{1.0f, 0.0f, 0.0f};
    glm::vec3 mLocalPlaneAxisA{0.0f, 0.0f, 1.0f};
    glm::vec3 mLocalTwistAxisB{1.0f, 0.0f, 0.0f};
    glm::vec3 mLocalPlaneAxisB{0.0f, 0.0f, 1.0f};
    glm::quat mInverseInitialOrientation{1.0f, 0.0f, 0.0f, 0.0f};
    glm::vec3 mAuthoredTwistAxis{1.0f, 0.0f, 0.0f};
    glm::vec3 mAuthoredPlaneAxis{0.0f, 0.0f, 1.0f};

    glm::vec3 mArmA{0.0f};
    glm::vec3 mArmB{0.0f};
    glm::mat3 mPositionEffectiveMass{0.0f};
    glm::vec3 mTotalPositionImpulse{0.0f};

    // World-space constraint basis of body A this step - constraint_body1_to_world
    // in Jolt (SwingTwistConstraint.cpp:208).
    glm::vec3 mWorldTwistAxis{1.0f, 0.0f, 0.0f};
    glm::vec3 mWorldPlaneAxis{0.0f, 0.0f, 1.0f};
    glm::vec3 mWorldNormalAxis{0.0f, 1.0f, 0.0f};

    // Current swing/twist decomposition of the relative rotation, constraint
    // space (q = q_swing * q_twist, q_swing.x = 0, q_twist.y = q_twist.z = 0).
    glm::quat mSwing{1.0f, 0.0f, 0.0f, 0.0f};
    glm::quat mTwist{1.0f, 0.0f, 0.0f, 0.0f};

    f32 mSwingHalfAngleY = glm::pi<f32>();
    f32 mSwingHalfAngleZ = glm::pi<f32>();
    f32 mTwistMinAngle = -glm::pi<f32>();
    f32 mTwistMaxAngle = glm::pi<f32>();

    bool mSwingActive = false;
    glm::vec3 mWorldSwingLimitAxis{0.0f, 1.0f, 0.0f};
    f32 mSwingLimitEffectiveMass = 0.0f;
    f32 mTotalSwingLimitImpulse = 0.0f;

    bool mTwistActive = false;
    bool mTwistMinClosest = true;
    glm::vec3 mWorldTwistLimitAxis{1.0f, 0.0f, 0.0f};
    f32 mTwistLimitEffectiveMass = 0.0f;
    f32 mTotalTwistLimitImpulse = 0.0f;

    f32 mPreviousDuration = 0.0f;
};

}

#endif
