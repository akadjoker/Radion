#ifndef RADION_MIRROR_H
#define RADION_MIRROR_H

#include "Component.h"

namespace Radion
{

// The authoring layer over MaterialMirror (Renderer::executeReflection(),
// lit.frag's HAS_MIRROR path) - it draws nothing itself. Every setter here
// packs one named property into the owner's MeshRenderer material override
// at slot 0 and marks it paramsDirty, the same pattern Water uses and a
// script's Material.set_emissive() uses through SceneScriptBindings. The
// render path is untouched: it still only ever reads flags and params off
// the Material.
class Mirror final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::Mirror;

    // custom0.x - how much of the shaded colour the reflection replaces,
    // weighted by the surface's own Fresnel curve.
    void setStrength(f32 strength);
    f32 strength() const;

    // custom0.y - resolution of the reflection texture, a fraction of the
    // screen. 0 falls back to 0.5, the value a mirror saved before this
    // field existed always rendered at.
    void setResolutionScale(f32 scale);
    f32 resolutionScale() const;

    // custom0.z - distorts the reflection using this material's own Normal
    // map; needs one assigned to do anything.
    void setBumpStrength(f32 strength);
    f32 bumpStrength() const;

    // custom0.w - widens (>1) or narrows (<1) the reflected camera's own
    // frustum, already fitted to this Mirror's own rectangle. 0 or 1 leaves
    // the fitted frustum alone.
    void setFovZoom(f32 zoom);
    f32 fovZoom() const;

    // custom1.x - how far the reflected camera can see. 0 is automatic:
    // twice the distance to the mirror, floored at 5000.
    void setFarPlane(f32 distance);
    f32 farPlane() const;

private:
    friend class GameObject;
    friend class Scene;

    Mirror();

    void onAwake() override;
    void applyToMaterial();

    f32 mStrength = 1.0f;
    f32 mResolutionScale = 0.5f;
    f32 mBumpStrength = 0.0f;
    f32 mFovZoom = 1.0f;
    f32 mFarPlane = 0.0f;
};

} // namespace Radion

#endif // RADION_MIRROR_H
