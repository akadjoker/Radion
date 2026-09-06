#include "PCH.h"

#include "MotorcycleComponent.h"

#include "GameObject.h"
#include "Scene.h"
#include "dynamics/MotorcycleController.h"
#include "dynamics/RigidBody.h"

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/matrix_decompose.hpp>

namespace Radion
{

Motorcycle::Motorcycle() : Component(Type, ComponentEventLateUpdate)
{
}

Motorcycle::~Motorcycle()
{
    destroyVehicle();
}

void Motorcycle::destroyVehicle()
{
    delete mController;
    mController = nullptr;
    delete mVehicle;
    mVehicle = nullptr;
}

bool Motorcycle::valid() const
{
    return mVehicle != nullptr && mController != nullptr;
}

bool Motorcycle::ensureBuilt()
{
    if (!mDirty && mVehicle && mController)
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

    const WheelSetup* setups[2] = {&mFrontWheel, &mRearWheel};
    const bool isFront[2] = {true, false};
    for (u32 i = 0; i < 2; ++i)
    {
        const WheelSetup& setup = *setups[i];
        Physics::RaycastVehicle::Tuning tuning;
        tuning.suspensionStiffness = setup.stiffness;
        tuning.suspensionCompression = setup.dampingCompression;
        tuning.suspensionDamping = setup.dampingRelaxation;
        tuning.maxSuspensionTravelCm = setup.maxSuspensionTravelCm;
        tuning.frictionSlip = setup.frictionSlip;
        tuning.maxSuspensionForce = setup.maxSuspensionForce;

        const u32 wheelIndex = mVehicle->addWheel(setup.connectionLocal, setup.directionLocal,
                                                  setup.axleLocal, setup.restLength, setup.radius,
                                                  tuning, isFront[i]);
        mVehicle->wheel(wheelIndex).rollInfluence = setup.rollInfluence;
    }

    mController = new Physics::MotorcycleController(*mVehicle, *chassis);
    mController->setMaxSteerAngle(mMaxSteerAngle);
    mController->setCasterAngle(mCasterAngle);
    mController->setMaxLeanAngle(mMaxLeanAngle);
    mController->setLeanSpring(mLeanSpringConstant, mLeanSpringDamping);
    mController->setLeanSpringIntegration(mLeanSpringIntegrationCoefficient,
                                         mLeanSpringIntegrationCoefficientDecay);
    mController->setLeanSmoothingFactor(mLeanSmoothingFactor);
    mController->setLeanControllerEnabled(mLeanControllerEnabled);

    mDirty = false;
    applyControls();
    return true;
}

void Motorcycle::setThrottle(f32 value)
{
    mThrottle = glm::clamp(value, -1.0f, 1.0f);
    mThrottleCommandedThisStep = true;
    if (ensureBuilt())
        applyControls();
}

void Motorcycle::setBrake(f32 value)
{
    mBrake = glm::clamp(value, 0.0f, 1.0f);
    if (ensureBuilt())
        applyControls();
}

void Motorcycle::setSteer(f32 value)
{
    mSteer = glm::clamp(value, -1.0f, 1.0f);
    if (ensureBuilt())
        applyControls();
}

void Motorcycle::applyControls()
{
    if (!mVehicle || !mController)
        return;

    f32 engineForce = mThrottle * mMaxEngineForce;
    const f32 brakeForce = mBrake * mMaxBrakeForce;

    if (mMaxSpeedKmh > 0.0f)
    {
        const f32 speed = mVehicle->currentSpeedKmHour();
        const bool sameDirection = (engineForce >= 0.0f) == (speed >= 0.0f);
        if (sameDirection && glm::abs(speed) >= mMaxSpeedKmh)
            engineForce = 0.0f;
    }

    for (u32 i = 0; i < mVehicle->wheelCount(); ++i)
    {
        mVehicle->setEngineForce(mVehicle->wheel(i).isFrontWheel ? 0.0f : engineForce, i);
        mVehicle->setBrake(brakeForce, i);
    }
    mController->setSteerInput(mSteer);
}

void Motorcycle::reapplyControls()
{
    if (!mVehicle || !mController)
        return;

    if (!mThrottleCommandedThisStep && mAutoThrottle != 0.0f)
        mThrottle = mAutoThrottle;
    mThrottleCommandedThisStep = false;

    applyControls();
}

f32 Motorcycle::speedKmh() const
{
    return mVehicle ? mVehicle->currentSpeedKmHour() : 0.0f;
}

f32 Motorcycle::currentLeanAngle() const
{
    return mController ? mController->currentLeanAngle() : 0.0f;
}

void Motorcycle::setMaxSteerAngle(f32 radians)
{
    mMaxSteerAngle = radians;
    if (mController)
        mController->setMaxSteerAngle(mMaxSteerAngle);
}

void Motorcycle::setCasterAngle(f32 radians)
{
    mCasterAngle = radians;
    if (mController)
        mController->setCasterAngle(mCasterAngle);
}

void Motorcycle::setMaxLeanAngle(f32 radians)
{
    mMaxLeanAngle = radians;
    if (mController)
        mController->setMaxLeanAngle(mMaxLeanAngle);
}

void Motorcycle::setLeanSpringConstant(f32 value)
{
    mLeanSpringConstant = value;
    if (mController)
        mController->setLeanSpring(mLeanSpringConstant, mLeanSpringDamping);
}

void Motorcycle::setLeanSpringDamping(f32 value)
{
    mLeanSpringDamping = value;
    if (mController)
        mController->setLeanSpring(mLeanSpringConstant, mLeanSpringDamping);
}

void Motorcycle::setLeanSpringIntegrationCoefficient(f32 value)
{
    mLeanSpringIntegrationCoefficient = value;
    if (mController)
        mController->setLeanSpringIntegration(mLeanSpringIntegrationCoefficient,
                                             mLeanSpringIntegrationCoefficientDecay);
}

void Motorcycle::setLeanSpringIntegrationCoefficientDecay(f32 value)
{
    mLeanSpringIntegrationCoefficientDecay = value;
    if (mController)
        mController->setLeanSpringIntegration(mLeanSpringIntegrationCoefficient,
                                             mLeanSpringIntegrationCoefficientDecay);
}

void Motorcycle::setLeanSmoothingFactor(f32 value)
{
    mLeanSmoothingFactor = glm::clamp(value, 0.0f, 1.0f);
    if (mController)
        mController->setLeanSmoothingFactor(mLeanSmoothingFactor);
}

void Motorcycle::setLeanControllerEnabled(bool enabled)
{
    mLeanControllerEnabled = enabled;
    if (mController)
        mController->setLeanControllerEnabled(mLeanControllerEnabled);
}

void Motorcycle::resetSuspension()
{
    if (mVehicle)
        mVehicle->resetSuspension();
}

void Motorcycle::pushWheelVisuals()
{
    if (!mVehicle || !owner() || !owner()->scene())
        return;

    Scene* scene = owner()->scene();
    // Same reasoning as Vehicle::pushWheelVisuals(): wheel.worldTransform is
    // built from the chassis body's REAL pose (the simulation itself cannot
    // steer off a visual lag), while interpolation moves what pullBodyPose()
    // writes to the chassis GameObject away from that real pose. Reapplying
    // the chassis's own visual displacement to each wheel keeps it attached
    // to the chassis mesh wherever that mesh is actually drawn.
    const Physics::RigidBody& chassis = mVehicle->chassis();
    const glm::mat4 deltaTransform =
        chassis.interpolatedTransform(scene->physicsAlpha()) * glm::inverse(chassis.transform());
    const WheelSetup* setups[2] = {&mFrontWheel, &mRearWheel};
    for (u32 i = 0; i < mVehicle->wheelCount() && i < 2; ++i)
    {
        const WheelSetup& setup = *setups[i];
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

void Motorcycle::onLateUpdate(f32 deltaTime)
{
    (void)deltaTime;
    if (!ensureBuilt())
        return;
    pushWheelVisuals();
}

void Motorcycle::onDestroy()
{
    destroyVehicle();
}

} // namespace Radion
