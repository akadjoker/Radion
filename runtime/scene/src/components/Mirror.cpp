#include "PCH.h"

#include "Mirror.h"

#include "GameObject.h"
#include "Log.h"
#include "Material.h"
#include "MeshRenderer.h"

namespace Radion
{

Mirror::Mirror() : Component(Type)
{
}

void Mirror::onAwake()
{
    applyToMaterial();
}

void Mirror::setStrength(f32 strength)
{
    mStrength = glm::clamp(strength, 0.0f, 1.0f);
    applyToMaterial();
}

f32 Mirror::strength() const { return mStrength; }

void Mirror::setResolutionScale(f32 scale)
{
    mResolutionScale = glm::max(0.0f, scale);
    applyToMaterial();
}

f32 Mirror::resolutionScale() const { return mResolutionScale; }

void Mirror::setBumpStrength(f32 strength)
{
    mBumpStrength = glm::max(0.0f, strength);
    applyToMaterial();
}

f32 Mirror::bumpStrength() const { return mBumpStrength; }

void Mirror::setFovZoom(f32 zoom)
{
    mFovZoom = glm::max(0.0f, zoom);
    applyToMaterial();
}

f32 Mirror::fovZoom() const { return mFovZoom; }

void Mirror::setFarPlane(f32 distance)
{
    mFarPlane = glm::max(0.0f, distance);
    applyToMaterial();
}

f32 Mirror::farPlane() const { return mFarPlane; }

void Mirror::applyToMaterial()
{
    GameObject* object = owner();
    if (!object)
        return;

    MeshRenderer* renderer = object->getComponent<MeshRenderer>();
    if (!renderer)
    {
        Log::warning("Mirror: '%s' has no MeshRenderer to carry the mirror material",
                     object->name().c_str());
        return;
    }

    renderer->ensureMaterialOverride(0);
    Material material = renderer->materialOverrides()[0];

    material.flags |= MaterialMirror;
    material.params.custom0 =
        glm::vec4(mStrength, mResolutionScale, mBumpStrength, mFovZoom);
    material.params.custom1.x = mFarPlane;
    material.paramsDirty = true;

    renderer->setMaterialOverride(0, material);
}

} // namespace Radion
