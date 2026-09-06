#include "PCH.h"

#include "Water.h"

#include "AssetManager.h"
#include "GameObject.h"
#include "Log.h"
#include "Material.h"
#include "MeshRenderer.h"

namespace Radion
{

Water::Water() : Component(Type)
{
}

void Water::onAwake()
{
    rebuildMesh();
    applyToMaterial();
}

void Water::onDestroy()
{
    if (mGeneratedMesh.valid())
        Assets().destroyMesh(mGeneratedMesh);
    mGeneratedMesh = MeshHandle();
}

void Water::setShape(Shape shape)
{
    if (mShape == shape)
        return;
    mShape = shape;
    rebuildMesh();
    applyToMaterial();
}

Water::Shape Water::shape() const
{
    return mShape;
}

void Water::setWidth(f32 width)
{
    mWidth = glm::max(0.01f, width);
    if (mShape == Shape::Plane)
        rebuildMesh();
}

f32 Water::width() const { return mWidth; }

void Water::setDepth(f32 depth)
{
    mDepth = glm::max(0.01f, depth);
    if (mShape == Shape::Plane)
        rebuildMesh();
}

f32 Water::depth() const { return mDepth; }

void Water::setRadiusX(f32 radius)
{
    mRadiusX = glm::max(0.01f, radius);
    if (mShape == Shape::Disc || mShape == Shape::Ellipse)
        rebuildMesh();
}

f32 Water::radiusX() const { return mRadiusX; }

void Water::setRadiusZ(f32 radius)
{
    mRadiusZ = glm::max(0.01f, radius);
    if (mShape == Shape::Ellipse)
        rebuildMesh();
}

f32 Water::radiusZ() const { return mRadiusZ; }

void Water::setSegments(u32 segments)
{
    segments = glm::clamp(segments, 3u, 256u);
    if (mSegments == segments)
        return;
    mSegments = segments;
    if (mShape != Shape::Custom)
        rebuildMesh();
}

u32 Water::segments() const { return mSegments; }

void Water::setBaseColor(const glm::vec3& color)
{
    mBaseColor = color;
    applyToMaterial();
}

const glm::vec3& Water::baseColor() const { return mBaseColor; }

void Water::setEmissive(const glm::vec3& color)
{
    mEmissive = color;
    applyToMaterial();
}

const glm::vec3& Water::emissive() const { return mEmissive; }

void Water::setAbsorption(f32 distance)
{
    mAbsorption = glm::max(0.001f, distance);
    applyToMaterial();
}

f32 Water::absorption() const { return mAbsorption; }

void Water::setGlintStrength(f32 strength)
{
    mGlintStrength = glm::max(0.0f, strength);
    applyToMaterial();
}

f32 Water::glintStrength() const { return mGlintStrength; }

void Water::setGlintPower(f32 power)
{
    mGlintPower = glm::max(1.0f, power);
    applyToMaterial();
}

f32 Water::glintPower() const { return mGlintPower; }

void Water::setFresnelBias(f32 bias)
{
    mFresnelBias = glm::clamp(bias, 0.0f, 1.0f);
    applyToMaterial();
}

f32 Water::fresnelBias() const { return mFresnelBias; }

void Water::setFresnelScale(f32 scale)
{
    mFresnelScale = glm::max(0.0f, scale);
    applyToMaterial();
}

f32 Water::fresnelScale() const { return mFresnelScale; }

void Water::setFresnelPower(f32 power)
{
    mFresnelPower = glm::max(0.1f, power);
    applyToMaterial();
}

f32 Water::fresnelPower() const { return mFresnelPower; }

void Water::setNoiseScale(f32 scale)
{
    mNoiseScale = glm::max(0.0f, scale);
    applyToMaterial();
}

f32 Water::noiseScale() const { return mNoiseScale; }

void Water::setShoreFade(f32 fade)
{
    mShoreFade = glm::max(0.001f, fade);
    applyToMaterial();
}

f32 Water::shoreFade() const { return mShoreFade; }

void Water::setScrollTimeScale(f32 scale)
{
    mScrollTimeScale = scale;
    applyToMaterial();
}

f32 Water::scrollTimeScale() const { return mScrollTimeScale; }

void Water::setScrollSpeed(f32 speed)
{
    mScrollSpeed = speed;
    applyToMaterial();
}

f32 Water::scrollSpeed() const { return mScrollSpeed; }

void Water::setNoiseTiling(f32 tiling)
{
    mNoiseTiling = tiling;
    applyToMaterial();
}

f32 Water::noiseTiling() const { return mNoiseTiling; }

void Water::setDistortionEnabled(bool enabled)
{
    mDistortionEnabled = enabled;
    applyToMaterial();
}

bool Water::distortionEnabled() const { return mDistortionEnabled; }

void Water::setAbsorptionEnabled(bool enabled)
{
    mAbsorptionEnabled = enabled;
    applyToMaterial();
}

bool Water::absorptionEnabled() const { return mAbsorptionEnabled; }

void Water::setDepthRejectEnabled(bool enabled)
{
    mDepthRejectEnabled = enabled;
    applyToMaterial();
}

bool Water::depthRejectEnabled() const { return mDepthRejectEnabled; }

void Water::setGlintEnabled(bool enabled)
{
    mGlintEnabled = enabled;
    applyToMaterial();
}

bool Water::glintEnabled() const { return mGlintEnabled; }

void Water::setShoreFadeEnabled(bool enabled)
{
    mShoreFadeEnabled = enabled;
    applyToMaterial();
}

bool Water::shoreFadeEnabled() const { return mShoreFadeEnabled; }

void Water::setNoiseMapFile(const std::string& file)
{
    mNoiseMapFile = file;
    applyToMaterial();
}

const std::string& Water::noiseMapFile() const { return mNoiseMapFile; }

void Water::rebuildMesh()
{
    if (mShape == Shape::Custom)
        return;

    GameObject* object = owner();
    if (!object)
        return;

    MeshHandle mesh;
    if (mShape == Shape::Plane)
        mesh = Assets().createPlane(mWidth, mDepth, mSegments, mSegments, 4.0f);
    else
    {
        // Disc is an ellipse with both radii equal - one generator covers
        // both, so radiusZ only diverges from radiusX under Shape::Ellipse.
        const f32 radiusZ = mShape == Shape::Ellipse ? mRadiusZ : mRadiusX;
        mesh = Assets().createEllipse(mRadiusX, radiusZ, mSegments, 4.0f);
    }
    if (!mesh.valid())
    {
        Log::error("Water: '%s' failed to generate its surface mesh", object->name().c_str());
        return;
    }

    MeshRenderer* renderer = object->getComponent<MeshRenderer>();
    if (!renderer)
        renderer = object->addComponent<MeshRenderer>(mesh);
    else
        renderer->setMesh(mesh);
    renderer->setGeneratedBy(this);

    if (mGeneratedMesh.valid() && mGeneratedMesh != mesh)
        Assets().destroyMesh(mGeneratedMesh);
    mGeneratedMesh = mesh;

    // setMesh() above clears any override the previous mesh carried, so the
    // shading properties have to be written back onto the new one right away
    // - left for the next property setter to do it, the surface would render
    // with the mesh's own default material for however many frames pass
    // before one is touched.
    applyToMaterial();
}

void Water::applyToMaterial()
{
    GameObject* object = owner();
    if (!object)
        return;

    MeshRenderer* renderer = object->getComponent<MeshRenderer>();
    if (!renderer)
    {
        Log::warning("Water: '%s' has no MeshRenderer to carry the surface material",
                     object->name().c_str());
        return;
    }

    renderer->ensureMaterialOverride(0);
    Material material = renderer->materialOverrides()[0];

    material.flags |= MaterialRefraction;
    material.blend = BlendMode::Alpha;
    if (material.textures[SlotAlbedo].file != mNoiseMapFile)
        material.textures[SlotAlbedo].texture =
            Assets().loadTexture(mNoiseMapFile, ColorSpace::Linear);
    material.textures[SlotAlbedo].file = mNoiseMapFile;

    material.params.baseColor = glm::vec4(mBaseColor, 1.0f);
    material.params.emissive = glm::vec4(mEmissive, 1.0f);
    material.params.surface = glm::vec4(mAbsorption, mGlintStrength, mGlintPower, 0.0f);
    material.params.custom0 = glm::vec4(mFresnelBias, mFresnelScale, mFresnelPower, mNoiseScale);
    material.params.custom1 =
        glm::vec4(mScrollTimeScale, mScrollSpeed, mNoiseTiling, mShoreFade);
    material.params.sequence = glm::vec4(mDistortionEnabled ? 1.0f : 0.0f,
                                         mAbsorptionEnabled ? 1.0f : 0.0f,
                                         mDepthRejectEnabled ? 1.0f : 0.0f,
                                         mGlintEnabled ? 1.0f : 0.0f);
    material.params.uvAnim.x = mShoreFadeEnabled ? 1.0f : 0.0f;
    material.paramsDirty = true;

    renderer->setMaterialOverride(0, material);
}

} // namespace Radion
