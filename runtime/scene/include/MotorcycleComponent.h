#ifndef RADION_MOTORCYCLE_COMPONENT_H
#define RADION_MOTORCYCLE_COMPONENT_H

// MotorcycleComponent.h - Radion::Motorcycle, the scene-side wrapper around
// Physics::RaycastVehicle and Physics::MotorcycleController (dynamics/
// RaycastVehicle.h and dynamics/MotorcycleController.h, runtime/physics).
// Named apart from those headers for the same reason VehicleComponent.h is:
// radion_scene's include path lists runtime/scene/include before
// runtime/physics/include, so a file with the same name here would shadow
// the Physics one for every #include in the whole target.
//
// Independent of Radion::Vehicle on purpose - a bike is not a car with two
// wheels removed, it needs the MotorcycleController's lean spring and its
// steering goes through the controller instead of straight to the wheel, so
// sharing Vehicle's list-of-wheels shape would only leave dead fields (steers/
// powered/brakes flags a bike does not need one per wheel for) on both sides.

#include "Component.h"
#include "dynamics/RaycastVehicle.h" // Physics::RaycastVehicle

#include <glm/glm.hpp>

namespace Radion::Physics
{
class MotorcycleController;
}

namespace Radion
{

class Motorcycle final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::Motorcycle;

    struct WheelSetup
    {
        glm::vec3 connectionLocal{0.0f};
        glm::vec3 directionLocal{0.0f, -1.0f, 0.0f};
        glm::vec3 axleLocal{-1.0f, 0.0f, 0.0f};
        f32 restLength = 0.3f;
        f32 radius = 0.3f;
        u64 visualObjectId = 0;

        f32 stiffness = 20.0f;
        f32 dampingCompression = 2.0f;
        f32 dampingRelaxation = 2.3f;
        f32 frictionSlip = 10.5f;
        // A car keeps this low to fight rollover; a bike IS the rollover -
        // the lateral forces' roll moment is the dynamics the lean spring
        // balances against, so it must act at the real contact height. See
        // BikeFixture in tests/VehicleTests.cpp.
        f32 rollInfluence = 1.0f;
        f32 maxSuspensionTravelCm = 500.0f;
        f32 maxSuspensionForce = 6000.0f;
    };

    // False (no-op) with no Physics::RigidBody on the owner. Tried once,
    // lazily, from the first onLateUpdate() or the first control call -
    // see ensureBuilt().
    bool valid() const;

    WheelSetup& frontWheel()
    {
        return mFrontWheel;
    }
    const WheelSetup& frontWheel() const
    {
        return mFrontWheel;
    }
    WheelSetup& rearWheel()
    {
        return mRearWheel;
    }
    const WheelSetup& rearWheel() const
    {
        return mRearWheel;
    }

    // Marks the authored wheel setups changed so ensureBuilt() rebuilds the
    // wrapped RaycastVehicle from scratch on its next call - every WheelSetup
    // field above only takes effect once this has run, the same "authoring
    // vs live" split RaycastVehicle::Wheel itself does not need but the
    // chassis-level tuning does.
    void markDirty()
    {
        mDirty = true;
    }

    void setThrottle(f32 value);
    f32 throttle() const
    {
        return mThrottle;
    }
    void setBrake(f32 value);
    f32 brake() const
    {
        return mBrake;
    }
    // -1..1, positive steers left. Forwarded to the MotorcycleController
    // rather than to RaycastVehicle::setSteering directly - the controller
    // owns the front wheel's steering so it can clamp it by the countersteer
    // limit its lean spring imposes. See MotorcycleController::preUpdate.
    void setSteer(f32 value);
    f32 steer() const
    {
        return mSteer;
    }

    f32 speedKmh() const;

    void setMaxEngineForce(f32 force)
    {
        mMaxEngineForce = force;
    }
    f32 maxEngineForce() const
    {
        return mMaxEngineForce;
    }
    void setMaxBrakeForce(f32 force)
    {
        mMaxBrakeForce = force;
    }
    f32 maxBrakeForce() const
    {
        return mMaxBrakeForce;
    }

    // Lives on the controller, not the wheel - a bike's steering lock is a
    // single chassis-level limit, clamped further per-step by lean physics.
    void setMaxSteerAngle(f32 radians);
    f32 maxSteerAngle() const
    {
        return mMaxSteerAngle;
    }

    // 0 (default) means no limit, the behaviour before this field existed.
    // Above 0, applyControls() zeroes engine force once currentSpeedKmHour()
    // reaches it in whichever direction is already that fast - braking and
    // throttle back the other way still work, only further acceleration in
    // the already-fast direction is cut.
    void setMaxSpeedKmh(f32 value)
    {
        mMaxSpeedKmh = glm::max(0.0f, value);
    }
    f32 maxSpeedKmh() const
    {
        return mMaxSpeedKmh;
    }

    // 0 (default, off) means only setThrottle() drives the bike. Non-zero is
    // applied as the resting throttle every physics step while the scene is
    // playing - see reapplyControls() - so a script's setThrottle() call
    // still wins for the step it runs in, and the bike settles back to this
    // value once the script stops calling it.
    void setAutoThrottle(f32 value)
    {
        mAutoThrottle = glm::clamp(value, -1.0f, 1.0f);
    }
    f32 autoThrottle() const
    {
        return mAutoThrottle;
    }

    // Angle between the steering axis and straight up. A real bike's fork is
    // raked back; it feeds the countersteer geometry the controller solves
    // every step.
    void setCasterAngle(f32 radians);
    f32 casterAngle() const
    {
        return mCasterAngle;
    }

    void setMaxLeanAngle(f32 radians);
    f32 maxLeanAngle() const
    {
        return mMaxLeanAngle;
    }
    void setLeanSpringConstant(f32 value);
    f32 leanSpringConstant() const
    {
        return mLeanSpringConstant;
    }
    void setLeanSpringDamping(f32 value);
    f32 leanSpringDamping() const
    {
        return mLeanSpringDamping;
    }
    void setLeanSpringIntegrationCoefficient(f32 value);
    f32 leanSpringIntegrationCoefficient() const
    {
        return mLeanSpringIntegrationCoefficient;
    }
    void setLeanSpringIntegrationCoefficientDecay(f32 value);
    f32 leanSpringIntegrationCoefficientDecay() const
    {
        return mLeanSpringIntegrationCoefficientDecay;
    }
    void setLeanSmoothingFactor(f32 value);
    f32 leanSmoothingFactor() const
    {
        return mLeanSmoothingFactor;
    }
    // Off lets the bike fall over - a crash, a kickstand moment.
    void setLeanControllerEnabled(bool enabled);
    bool leanControllerEnabled() const
    {
        return mLeanControllerEnabled;
    }

    f32 currentLeanAngle() const;

    // Direct access to the wrapped RaycastVehicle/MotorcycleController - null
    // until ensureBuilt() has succeeded at least once. What the inspector's
    // live readouts (speed, lean angle, per-wheel inContact/suspensionLength/
    // skidInfo/suspensionForce) and the viewport gizmos both read.
    Physics::RaycastVehicle* physics()
    {
        return mVehicle;
    }
    const Physics::RaycastVehicle* physics() const
    {
        return mVehicle;
    }
    Physics::MotorcycleController* controller()
    {
        return mController;
    }
    const Physics::MotorcycleController* controller() const
    {
        return mController;
    }

    void resetSuspension();

    // Builds (or rebuilds, if markDirty() ran since) the wrapped
    // RaycastVehicle and MotorcycleController against the owner's
    // Physics::RigidBody. Called lazily from onLateUpdate()/the control
    // setters and directly by the inspector so a wheel edit shows up without
    // waiting for Play.
    bool ensureBuilt();

private:
    friend class GameObject;
    friend class Scene;

    Motorcycle();
    ~Motorcycle() override;

    void onLateUpdate(f32 deltaTime) override;
    void onDestroy() override;

    void applyControls();
    // Called by Scene once per physics step, before physics()->update() -
    // the only place both Max Speed and Auto Throttle can be reassessed
    // against a speed that keeps changing under momentum and gravity alone,
    // with no setter ever called again. Falls back mThrottle to
    // mAutoThrottle when no setThrottle() call reached this step, then
    // re-applies controls so the Max Speed cut uses the latest speed.
    void reapplyControls();
    void destroyVehicle();
    // Fills worldTransform on both wheels with visualObjectId != 0.
    void pushWheelVisuals();

    // Owning: RaycastVehicle takes its chassis RigidBody by reference and has
    // no default constructor, so it cannot exist before the owner's RigidBody
    // does and cannot be held by value ahead of that. MotorcycleController
    // has the same shape, taking both the vehicle and the chassis by
    // reference. new in ensureBuilt(), delete in destroyVehicle() - the two
    // raw owning pointers this component needs, since neither a value member
    // nor a smart pointer can express "constructed lazily, from references
    // that might not exist yet".
    Physics::RaycastVehicle* mVehicle = nullptr;
    Physics::MotorcycleController* mController = nullptr;

    WheelSetup mFrontWheel{glm::vec3(0.0f, -0.25f, 0.75f)};
    WheelSetup mRearWheel{glm::vec3(0.0f, -0.25f, -0.75f)};

    f32 mThrottle = 0.0f;
    f32 mBrake = 0.0f;
    f32 mSteer = 0.0f;

    f32 mMaxEngineForce = 2000.0f;
    f32 mMaxBrakeForce = 100.0f;
    f32 mMaxSteerAngle = 0.7f;
    f32 mCasterAngle = 0.5236f;
    f32 mMaxSpeedKmh = 0.0f;
    f32 mAutoThrottle = 0.0f;

    // Cleared at the end of every reapplyControls() call - true only while
    // the step just finished had at least one setThrottle() call reach it,
    // so that step's script command is not stomped by mAutoThrottle before
    // it ever gets applied.
    bool mThrottleCommandedThisStep = false;

    f32 mMaxLeanAngle = 0.7853982f;
    f32 mLeanSpringConstant = 5000.0f;
    f32 mLeanSpringDamping = 1000.0f;
    f32 mLeanSpringIntegrationCoefficient = 0.0f;
    f32 mLeanSpringIntegrationCoefficientDecay = 4.0f;
    f32 mLeanSmoothingFactor = 0.8f;
    bool mLeanControllerEnabled = true;

    bool mDirty = true;
};

} // namespace Radion

#endif // RADION_MOTORCYCLE_COMPONENT_H
