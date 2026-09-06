#include "PCH.h"

#include "VehicleComponent.h"

#include "GameObject.h"
#include "Scene.h"
#include "dynamics/RigidBody.h"

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/matrix_decompose.hpp>

namespace Radion
{

Vehicle::Vehicle() : Component(Type, ComponentEventLateUpdate)
{
}

Vehicle::~Vehicle()
{
    destroyVehicle();
}

void Vehicle::destroyVehicle()
{
    delete mVehicle;
    mVehicle = nullptr;
}

bool Vehicle::valid() const
{
    return mVehicle != nullptr;
}

u32 Vehicle::addWheel(const WheelSetup& setup)
{
    mWheelSetups.push_back(setup);
    markDirty();
    return static_cast<u32>(mWheelSetups.size() - 1);
}

void Vehicle::removeWheel(u32 index)
{
    if (index >= mWheelSetups.size())
        return;
    mWheelSetups.erase(mWheelSetups.begin() + index);
    markDirty();
}

bool Vehicle::ensureBuilt()
{
    if (!mDirty && mVehicle)
        return true;

    GameObject* object = owner();
    Physics::RigidBody* chassis = object ? object->getComponent<Physics::RigidBody>() : nullptr;
    if (!object || !object->scene() || !chassis)
    {
        destroyVehicle();
        return false;
    }

    destroyVehicle();
    mVehicle = new Physics::RaycastVehicle(*chassis, object->scene());

    for (const WheelSetup& setup : mWheelSetups)
    {
        Physics::RaycastVehicle::Tuning tuning;
        tuning.suspensionStiffness = setup.stiffness;
        tuning.suspensionCompression = setup.dampingCompression;
        tuning.suspensionDamping = setup.dampingRelaxation;
        tuning.maxSuspensionTravelCm = setup.maxSuspensionTravelCm;
        tuning.frictionSlip = setup.frictionSlip;
        tuning.maxSuspensionForce = setup.maxSuspensionForce;

        const u32 wheelIndex = mVehicle->addWheel(setup.connectionLocal, setup.directionLocal,
                                                  setup.axleLocal, setup.restLength, setup.radius,
                                                  tuning, setup.isFrontWheel);
        mVehicle->wheel(wheelIndex).rollInfluence = setup.rollInfluence;
    }

    mDirty = false;
    applyControls();
    return true;
}

void Vehicle::setThrottle(f32 value)
{
    mThrottle = glm::clamp(value, -1.0f, 1.0f);
    mThrottleCommandedThisStep = true;
    if (ensureBuilt())
        applyControls();
}

void Vehicle::setBrake(f32 value)
{
    mBrake = glm::clamp(value, 0.0f, 1.0f);
    if (ensureBuilt())
        applyControls();
}

void Vehicle::setSteer(f32 value)
{
    mSteer = glm::clamp(value, -1.0f, 1.0f);
    if (ensureBuilt())
        applyControls();
}

void Vehicle::applyControls()
{
    if (!mVehicle)
        return;

    f32 engineForce = mThrottle * mMaxEngineForce;
    const f32 brakeForce = mBrake * mMaxBrakeForce;
    const f32 steerAngle = mSteer * mMaxSteerAngle;

    if (mMaxSpeedKmh > 0.0f)
    {
        const f32 speed = mVehicle->currentSpeedKmHour();
        const bool sameDirection = (engineForce >= 0.0f) == (speed >= 0.0f);
        if (sameDirection && glm::abs(speed) >= mMaxSpeedKmh)
            engineForce = 0.0f;
    }

    for (u32 i = 0; i < mVehicle->wheelCount() && i < mWheelSetups.size(); ++i)
    {
        const WheelSetup& setup = mWheelSetups[i];
        mVehicle->setEngineForce(setup.powered ? engineForce : 0.0f, i);
        mVehicle->setBrake(setup.brakes ? brakeForce : 0.0f, i);
        mVehicle->setSteering(setup.steers ? steerAngle : 0.0f, i);
    }
}

void Vehicle::reapplyControls()
{
    if (!mVehicle)
        return;

    if (!mThrottleCommandedThisStep && mAutoThrottle != 0.0f)
        mThrottle = mAutoThrottle;
    mThrottleCommandedThisStep = false;

    applyControls();
}

f32 Vehicle::speedKmh() const
{
    return mVehicle ? mVehicle->currentSpeedKmHour() : 0.0f;
}

void Vehicle::resetSuspension()
{
    if (mVehicle)
        mVehicle->resetSuspension();
}

void Vehicle::pushWheelVisuals()
{
    if (!mVehicle || !owner() || !owner()->scene())
        return;

    Scene* scene = owner()->scene();
    // wheel.worldTransform was built from the chassis body's REAL pose this
    // step (RaycastVehicle::updateWheelTransformWS() reads chassis().
    // pointToWorld()/directionToWorld(), and that has to stay the real pose -
    // the simulation itself cannot steer off a visual lag). Interpolation
    // moves what pullBodyPose() writes to the chassis GameObject away from
    // that real pose, so a wheel drawn straight from worldTransform would
    // visibly detach from the chassis mesh. deltaTransform is the same
    // rotation+translation the chassis mesh itself just moved by - built
    // once here, not once per wheel - and reapplying it to each
    // worldTransform carries every wheel along with the chassis exactly the
    // way it carries the chassis mesh, leaving the wheel's pose relative to
    // the chassis untouched.
    const Physics::RigidBody& chassis = mVehicle->chassis();
    const glm::mat4 deltaTransform =
        chassis.interpolatedTransform(scene->physicsAlpha()) * glm::inverse(chassis.transform());
    for (u32 i = 0; i < mVehicle->wheelCount() && i < mWheelSetups.size(); ++i)
    {
        const WheelSetup& setup = mWheelSetups[i];
        if (setup.visualObjectId == 0)
            continue;

        GameObject* visual = scene->findGameObject(setup.visualObjectId);
        if (!visual)
            continue;

        const glm::mat4 visualWorldTransform = deltaTransform * mVehicle->wheel(i).worldTransform;

        glm::vec3 scale;
        glm::quat rotation;
        glm::vec3 position;
        glm::vec3 skew;
        glm::vec4 perspective;
        if (!glm::decompose(visualWorldTransform, scale, rotation, position, skew, perspective))
            continue;

        visual->setGlobalPosition(position);
        visual->setGlobalRotation(glm::normalize(rotation));
    }
}

void Vehicle::onLateUpdate(f32 deltaTime)
{
    (void)deltaTime;
    if (!ensureBuilt())
        return;
    pushWheelVisuals();
}

void Vehicle::onDestroy()
{
    destroyVehicle();
}

} // namespace Radion
