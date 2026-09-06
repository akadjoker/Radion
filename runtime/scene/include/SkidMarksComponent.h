#ifndef RADION_SKID_MARKS_COMPONENT_H
#define RADION_SKID_MARKS_COMPONENT_H

// SkidMarksComponent.h - Radion::SkidMarks, tire marks left on the ground by
// a sliding Vehicle or Motorcycle wheel. Named apart from those two headers
// for no particular reason of its own, just consistency with VehicleComponent.h/
// MotorcycleComponent.h living beside their Physics:: counterparts.
//
// Not a DecalSystem user: decals share RenderList::MaxLights (256, see
// Lighting::submitDecals()) with the scene's lights, and a car sliding for a
// few seconds would starve the lights out of that budget long before the
// marks themselves ran out of room. Renders through TrailDraws() instead -
// the same world-space immediate queue RibbonTrail/Beam/Billboard/Text3D
// submit to - so it costs a render pass no vertex/index buffer of its own,
// and pays nothing towards the decal budget.

#include "Color.h"
#include "Component.h"
#include "GPU.h"
#include "TrailRender.h" // TrailVertex

#include <vector>

namespace Radion
{

class Vehicle;
class Motorcycle;

class SkidMarks final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::SkidMarks;

    // Hard cap on wheels tracked at once - a car has 4, a motorcycle 2;
    // nothing authored today needs more, and it bounds the per-wheel arrays
    // below to a fixed size with no allocation once the component exists.
    static constexpr u32 MaxWheels = 8;
    // Ring buffer capacity behind maxPointsPerWheel(), the same fixed-size/
    // authored-cap split RibbonTrail's MaxSamples/setSmoothness() uses -
    // setMaxPointsPerWheel() clamps into this, it never resizes anything.
    static constexpr usize MaxPointsPerWheel = 256;

    void setWidth(f32 meters);
    f32 width() const
    {
        return mWidth;
    }
    void setSlipThreshold(f32 value);
    f32 slipThreshold() const
    {
        return mSlipThreshold;
    }
    void setLifetime(f32 seconds);
    f32 lifetime() const
    {
        return mLifetime;
    }
    void setMaxPointsPerWheel(u32 count);
    u32 maxPointsPerWheel() const
    {
        return mMaxPointsPerWheel;
    }
    void setGroundOffset(f32 meters);
    f32 groundOffset() const
    {
        return mGroundOffset;
    }
    void setColor(Color color);
    Color color() const
    {
        return mColor;
    }
    void setOpacity(f32 value);
    f32 opacity() const
    {
        return mOpacity;
    }
    void setMinDistance(f32 meters);
    f32 minDistance() const
    {
        return mMinDistance;
    }
    // Per-wheel on/off, indexed the same way Vehicle::wheelSetup()/
    // Motorcycle::frontWheel()-rearWheel() are - a car's spare fifth wheel or
    // a bike's front wheel (which almost never breaks traction the way the
    // rear does under power) is one most demos want silent, not removed.
    void setWheelEnabled(u32 wheelIndex, bool enabled);
    bool wheelEnabled(u32 wheelIndex) const;

    void clear();

private:
    friend class GameObject;

    struct Point
    {
        glm::vec3 left{0.0f};
        glm::vec3 right{0.0f};
        f32 age = 0.0f;
    };

    struct WheelTrail
    {
        Point points[MaxPointsPerWheel];
        usize first = 0;
        usize count = 0;
        bool wasSliding = false;
        bool enabled = true;
    };

    SkidMarks();

    void onLateUpdate(f32 deltaTime) override;
    void updateWheel(u32 wheelIndex, const glm::vec3& contactPoint, const glm::vec3& axleWorld,
                     const glm::vec3& contactNormal, f32 skidInfo, f32 deltaTime);
    void expireWheel(WheelTrail& trail, f32 deltaTime);
    void appendVertices(const WheelTrail& trail);
    Point& pointAt(WheelTrail& trail, usize index);
    const Point& pointAt(const WheelTrail& trail, usize index) const;

    WheelTrail mWheels[MaxWheels];
    std::vector<TrailVertex> mVertices;

    f32 mWidth = 0.2f;
    f32 mSlipThreshold = 0.8f;
    f32 mLifetime = 8.0f;
    u32 mMaxPointsPerWheel = 64;
    f32 mGroundOffset = 0.02f;
    Color mColor = Color::Black;
    f32 mOpacity = 0.6f;
    f32 mMinDistance = 0.1f;
};

} // namespace Radion

#endif // RADION_SKID_MARKS_COMPONENT_H
