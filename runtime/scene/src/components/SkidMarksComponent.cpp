#include "PCH.h"

#include "SkidMarksComponent.h"

#include "GameObject.h"
#include "MotorcycleComponent.h"
#include "VehicleComponent.h"
#include "dynamics/RaycastVehicle.h"

namespace Radion
{

SkidMarks::SkidMarks() : Component(Type, ComponentEventLateUpdate)
{
    for (WheelTrail& trail : mWheels)
        trail.enabled = true;
}

void SkidMarks::setWidth(f32 meters)
{
    mWidth = glm::max(0.001f, meters);
}
void SkidMarks::setSlipThreshold(f32 value)
{
    mSlipThreshold = glm::clamp(value, 0.0f, 1.0f);
}
void SkidMarks::setLifetime(f32 seconds)
{
    mLifetime = glm::max(0.0f, seconds);
}
void SkidMarks::setMaxPointsPerWheel(u32 count)
{
    mMaxPointsPerWheel = glm::clamp(count, 2u, static_cast<u32>(MaxPointsPerWheel));
}
void SkidMarks::setGroundOffset(f32 meters)
{
    mGroundOffset = glm::max(0.0f, meters);
}
void SkidMarks::setColor(Color color)
{
    mColor = color;
}
void SkidMarks::setOpacity(f32 value)
{
    mOpacity = glm::clamp(value, 0.0f, 1.0f);
}
void SkidMarks::setMinDistance(f32 meters)
{
    mMinDistance = glm::max(0.001f, meters);
}

void SkidMarks::setWheelEnabled(u32 wheelIndex, bool enabled)
{
    if (wheelIndex >= MaxWheels)
        return;
    mWheels[wheelIndex].enabled = enabled;
    if (!enabled)
        mWheels[wheelIndex].count = 0;
}

bool SkidMarks::wheelEnabled(u32 wheelIndex) const
{
    return wheelIndex < MaxWheels && mWheels[wheelIndex].enabled;
}

void SkidMarks::clear()
{
    for (WheelTrail& trail : mWheels)
    {
        trail.first = 0;
        trail.count = 0;
        trail.wasSliding = false;
    }
    mVertices.clear();
}

SkidMarks::Point& SkidMarks::pointAt(WheelTrail& trail, usize index)
{
    return trail.points[(trail.first + index) % MaxPointsPerWheel];
}
const SkidMarks::Point& SkidMarks::pointAt(const WheelTrail& trail, usize index) const
{
    return trail.points[(trail.first + index) % MaxPointsPerWheel];
}

void SkidMarks::expireWheel(WheelTrail& trail, f32 deltaTime)
{
    for (usize i = 0; i < trail.count; ++i)
        pointAt(trail, i).age += deltaTime;

    if (mLifetime > 0.0f)
    {
        while (trail.count && pointAt(trail, 0).age >= mLifetime)
        {
            trail.first = (trail.first + 1) % MaxPointsPerWheel;
            --trail.count;
        }
    }
    while (trail.count > mMaxPointsPerWheel)
    {
        trail.first = (trail.first + 1) % MaxPointsPerWheel;
        --trail.count;
    }
}

void SkidMarks::updateWheel(u32 wheelIndex, const glm::vec3& contactPoint,
                            const glm::vec3& axleWorld, const glm::vec3& contactNormal,
                            f32 skidInfo, f32 deltaTime)
{
    WheelTrail& trail = mWheels[wheelIndex];
    expireWheel(trail, deltaTime);
    if (!trail.enabled)
        return;

    // skidInfo is 1.0 while the wheel's combined forward+side friction stays
    // under what the contact can supply, and is scaled below 1.0 only once
    // that budget is exceeded (RaycastVehicle::updateFriction(), the
    // wheel.skidInfo *= factor branch) - so LOWER means MORE slip, and
    // slipThreshold is a ceiling the live value has to fall under to mark.
    const bool sliding = skidInfo < mSlipThreshold;
    if (!sliding)
    {
        // A fresh derrapagem starts its own mark - joining it to whatever
        // came before would draw a straight line across the grip that
        // happened in between.
        trail.wasSliding = false;
        return;
    }

    const glm::vec3 side = glm::normalize(axleWorld) * (mWidth * 0.5f);
    const glm::vec3 lifted = contactPoint + contactNormal * mGroundOffset;

    if (trail.wasSliding && trail.count > 0)
    {
        const Point& last = pointAt(trail, trail.count - 1);
        const glm::vec3 lastCenter = (last.left + last.right) * 0.5f;
        if (glm::length(lifted - lastCenter) < mMinDistance)
            return;
    }

    if (trail.count == MaxPointsPerWheel)
    {
        trail.first = (trail.first + 1) % MaxPointsPerWheel;
        --trail.count;
    }
    Point& point = trail.points[(trail.first + trail.count) % MaxPointsPerWheel];
    point.left = lifted - side;
    point.right = lifted + side;
    point.age = 0.0f;
    ++trail.count;
    trail.wasSliding = true;
}

void SkidMarks::appendVertices(const WheelTrail& trail)
{
    if (trail.count < 2)
        return;
    for (usize i = 0; i + 1 < trail.count; ++i)
    {
        const Point& a = pointAt(trail, i);
        const Point& b = pointAt(trail, i + 1);
        // Contiguous segments only - wasSliding resets between separate
        // derrapagens, but the ring buffer still stores them back to back,
        // so a jump greater than a few strides of minDistance is treated as
        // a gap rather than bridged with a stretched quad.
        const glm::vec3 centerA = (a.left + a.right) * 0.5f;
        const glm::vec3 centerB = (b.left + b.right) * 0.5f;
        if (glm::length(centerB - centerA) > mMinDistance * 8.0f + 0.001f)
            continue;

        const f32 fadeA = mLifetime > 0.0f ? glm::clamp(1.0f - a.age / mLifetime, 0.0f, 1.0f) : 1.0f;
        const f32 fadeB = mLifetime > 0.0f ? glm::clamp(1.0f - b.age / mLifetime, 0.0f, 1.0f) : 1.0f;
        const Color colorA = mColor.withAlpha(mColor.alpha() * mOpacity * fadeA);
        const Color colorB = mColor.withAlpha(mColor.alpha() * mOpacity * fadeB);

        mVertices.push_back({a.left, glm::vec2(0.0f, 0.0f), colorA});
        mVertices.push_back({a.right, glm::vec2(1.0f, 0.0f), colorA});
        mVertices.push_back({b.left, glm::vec2(0.0f, 1.0f), colorB});
        mVertices.push_back({b.right, glm::vec2(1.0f, 1.0f), colorB});
        mVertices.push_back({b.left, glm::vec2(0.0f, 1.0f), colorB});
        mVertices.push_back({a.right, glm::vec2(1.0f, 0.0f), colorA});
    }
}

void SkidMarks::onLateUpdate(f32 deltaTime)
{
    GameObject* object = owner();
    Vehicle* vehicle = object ? object->getComponent<Vehicle>() : nullptr;
    Motorcycle* motorcycle = (!vehicle && object) ? object->getComponent<Motorcycle>() : nullptr;
    const Physics::RaycastVehicle* physics =
        vehicle ? vehicle->physics() : (motorcycle ? motorcycle->physics() : nullptr);

    if (!physics)
    {
        for (WheelTrail& trail : mWheels)
            expireWheel(trail, deltaTime);
    }
    else
    {
        const u32 wheelCount = glm::min(physics->wheelCount(), MaxWheels);
        for (u32 i = 0; i < wheelCount; ++i)
        {
            const Physics::RaycastVehicle::Wheel& wheel = physics->wheel(i);
            if (!wheel.inContact)
            {
                expireWheel(mWheels[i], deltaTime);
                mWheels[i].wasSliding = false;
                continue;
            }
            updateWheel(i, wheel.contactPoint, wheel.axleWorld, wheel.contactNormal,
                       wheel.skidInfo, deltaTime);
        }
        for (u32 i = wheelCount; i < MaxWheels; ++i)
            expireWheel(mWheels[i], deltaTime);
    }

    mVertices.clear();
    for (const WheelTrail& trail : mWheels)
        appendVertices(trail);
    if (!mVertices.empty())
        TrailDraws().submit({mVertices.data(), static_cast<u32>(mVertices.size()), TextureHandle(),
                             BatchRenderer::BlendMode::Alpha, true});
}

} // namespace Radion
