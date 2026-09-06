#ifndef RADION_VEHICLE_COMPONENT_H
#define RADION_VEHICLE_COMPONENT_H

// VehicleComponent.h - Radion::Vehicle, the scene-side wrapper around
// Physics::RaycastVehicle (dynamics/RaycastVehicle.h, runtime/physics). Named
// apart from that header on purpose, the same reason RagdollComponent.h/
// SoftBodyComponent.h exist apart from their own Physics:: counterparts:
// radion_scene's include path lists runtime/scene/include before
// runtime/physics/include, so a second file called "RaycastVehicle.h" living
// there would shadow the Physics one for every #include in the whole target.

#include "Component.h"
#include "dynamics/RaycastVehicle.h" // Physics::RaycastVehicle

#include <glm/glm.hpp>
#include <vector>

namespace Radion
{

class Vehicle final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::Vehicle;

    struct WheelSetup
    {
        glm::vec3 connectionLocal{0.0f};
        glm::vec3 directionLocal{0.0f, -1.0f, 0.0f};
        glm::vec3 axleLocal{-1.0f, 0.0f, 0.0f};
        f32 restLength = 0.3f;
        f32 radius = 0.4f;
        bool isFrontWheel = false;
        bool steers = false;
        bool powered = false;
        bool brakes = true;
        u64 visualObjectId = 0;

        f32 stiffness = 5.88f;
        f32 dampingCompression = 0.83f;
        f32 dampingRelaxation = 0.88f;
        f32 frictionSlip = 10.5f;
        f32 rollInfluence = 0.1f;
        f32 maxSuspensionTravelCm = 500.0f;
        f32 maxSuspensionForce = 6000.0f;
    };

    // False (no-op) with no Physics::RigidBody on the owner. Tried once,
    // lazily, from the first onLateUpdate() or the first control call -
    // see ensureBuilt().
    bool valid() const;

    u32 addWheel(const WheelSetup& setup);
    void removeWheel(u32 index);
    u32 wheelCount() const
    {
        return static_cast<u32>(mWheelSetups.size());
    }
    WheelSetup& wheelSetup(u32 index)
    {
        return mWheelSetups[index];
    }
    const WheelSetup& wheelSetup(u32 index) const
    {
        return mWheelSetups[index];
    }
    // Marks the authored list changed so ensureBuilt() rebuilds the wrapped
    // RaycastVehicle from scratch on its next call - every WheelSetup field
    // above only takes effect once this has run, the same "authoring vs
    // live" split RaycastVehicle::Wheel itself does not need but the wheel
    // LIST does, since adding or removing a wheel changes ray count, not
    // just one ray's tuning.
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
    void setMaxSteerAngle(f32 radians)
    {
        mMaxSteerAngle = radians;
    }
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

    // 0 (default, off) means only setThrottle() drives the car. Non-zero is
    // applied as the resting throttle every physics step while the scene is
    // playing - see reapplyControls() - so a script's setThrottle() call
    // still wins for the step it runs in, and the car settles back to this
    // value once the script stops calling it.
    void setAutoThrottle(f32 value)
    {
        mAutoThrottle = glm::clamp(value, -1.0f, 1.0f);
    }
    f32 autoThrottle() const
    {
        return mAutoThrottle;
    }

    // Direct access to the wrapped RaycastVehicle - null until ensureBuilt()
    // has succeeded at least once. What the inspector's per-wheel live
    // readouts (inContact, suspensionLength, skidInfo, suspensionForce) and
    // the viewport gizmos both read.
    Physics::RaycastVehicle* physics()
    {
        return mVehicle;
    }
    const Physics::RaycastVehicle* physics() const
    {
        return mVehicle;
    }

    void resetSuspension();

    // Builds (or rebuilds, if markDirty() ran since) the wrapped
    // RaycastVehicle against the owner's Physics::RigidBody. Called lazily
    // from onLateUpdate()/the control setters and directly by the inspector
    // so a wheel edit shows up without waiting for Play.
    bool ensureBuilt();

private:
    friend class GameObject;
    friend class Scene;

    Vehicle();
    ~Vehicle() override;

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
    // Fills worldTransform on every wheel with visualObjectId != 0.
    void pushWheelVisuals();

    // Owning: RaycastVehicle takes its chassis RigidBody by reference and has
    // no default constructor, so it cannot exist before the owner's RigidBody
    // does and cannot be held by value ahead of that. new in ensureBuilt(),
    // delete in destroyVehicle() - the one raw owning pointer this component
    // needs, since neither a value member nor a smart pointer can express
    // "constructed lazily, from a reference that might not exist yet".
    Physics::RaycastVehicle* mVehicle = nullptr;

    std::vector<WheelSetup> mWheelSetups;

    f32 mThrottle = 0.0f;
    f32 mBrake = 0.0f;
    f32 mSteer = 0.0f;

    f32 mMaxEngineForce = 2000.0f;
    f32 mMaxBrakeForce = 100.0f;
    f32 mMaxSteerAngle = 0.6f;
    f32 mMaxSpeedKmh = 0.0f;
    f32 mAutoThrottle = 0.0f;

    // Cleared at the end of every reapplyControls() call - true only while
    // the step just finished had at least one setThrottle() call reach it,
    // so that step's script command is not stomped by mAutoThrottle before
    // it ever gets applied.
    bool mThrottleCommandedThisStep = false;

    bool mDirty = true;
};

} // namespace Radion

#endif // RADION_VEHICLE_COMPONENT_H
