#ifndef RADION_WATER_H
#define RADION_WATER_H

#include "Component.h"
#include "Mesh.h"

#include <glm/glm.hpp>

#include <string>

namespace Radion
{

// The authoring layer over water.frag/water.vert's MaterialRefraction path
// (Renderer::executeReflection(), WaterPass) - it does not draw anything
// itself. Every setter here packs one named property into the owner's
// MeshRenderer material override at slot 0, in the vec4 layout water.frag's
// own #defines document (surface/custom0/custom1/sequence) and marks it
// paramsDirty, exactly like a script's Material.set_emissive() does through
// SceneScriptBindings. The render path is untouched: it still only ever
// reads flags and params off the Material.
class Water final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::Water;

    enum class Shape : u8
    {
        Plane,
        Disc,
        Ellipse,
        Custom
    };

    // Plane/Disc/Ellipse (re)generate the owner's mesh through
    // AssetManager::createPlane()/createEllipse() whenever the shape or its
    // dimensions change; Custom leaves whatever mesh is already on the
    // MeshRenderer alone. Segments is shared by all three generated shapes -
    // Plane reads it as a per-side subdivision count, Disc/Ellipse as the
    // rim's triangle count.
    void setShape(Shape shape);
    Shape shape() const;
    void setWidth(f32 width);
    f32 width() const;
    void setDepth(f32 depth);
    f32 depth() const;
    void setRadiusX(f32 radius);
    f32 radiusX() const;
    void setRadiusZ(f32 radius);
    f32 radiusZ() const;
    void setSegments(u32 segments);
    u32 segments() const;

    void setBaseColor(const glm::vec3& color);
    const glm::vec3& baseColor() const;
    void setEmissive(const glm::vec3& color);
    const glm::vec3& emissive() const;

    void setAbsorption(f32 distance);
    f32 absorption() const;
    void setGlintStrength(f32 strength);
    f32 glintStrength() const;
    void setGlintPower(f32 power);
    f32 glintPower() const;

    void setFresnelBias(f32 bias);
    f32 fresnelBias() const;
    void setFresnelScale(f32 scale);
    f32 fresnelScale() const;
    void setFresnelPower(f32 power);
    f32 fresnelPower() const;
    void setNoiseScale(f32 scale);
    f32 noiseScale() const;
    void setShoreFade(f32 fade);
    f32 shoreFade() const;

    // custom1.x/y/z - water.vert's own uTimeScale/uScroll/uTexScale, the UV
    // scroll the noise coordinate rides on. Named apart from the fragment
    // shader properties above since a different stage reads them.
    void setScrollTimeScale(f32 scale);
    f32 scrollTimeScale() const;
    void setScrollSpeed(f32 speed);
    f32 scrollSpeed() const;
    void setNoiseTiling(f32 tiling);
    f32 noiseTiling() const;

    void setDistortionEnabled(bool enabled);
    bool distortionEnabled() const;
    void setAbsorptionEnabled(bool enabled);
    bool absorptionEnabled() const;
    void setDepthRejectEnabled(bool enabled);
    bool depthRejectEnabled() const;
    void setGlintEnabled(bool enabled);
    bool glintEnabled() const;
    // uvAnim.x - fades the surface's own alpha out at the shoreline instead
    // of ending in a hard edge. Separate from ShoreFade above, which only
    // damps the distortion; wrong for a pool with built sides, right for
    // water that runs out onto a shore (see water.frag's own comment).
    void setShoreFadeEnabled(bool enabled);
    bool shoreFadeEnabled() const;

    void setNoiseMapFile(const std::string& file);
    const std::string& noiseMapFile() const;

private:
    friend class GameObject;
    friend class Scene;

    Water();

    void onAwake() override;
    void onDestroy() override;

    // Shared by both the shape rebuild and the shading properties: every
    // setter above calls this so the override always reflects every field,
    // not just the one just changed.
    void applyToMaterial();
    void rebuildMesh();

    Shape mShape = Shape::Plane;
    f32 mWidth = 700.0f;
    f32 mDepth = 1300.0f;
    f32 mRadiusX = 350.0f;
    f32 mRadiusZ = 350.0f;
    u32 mSegments = 10;

    glm::vec3 mBaseColor = glm::vec3(0.30f, 0.52f, 0.55f);
    glm::vec3 mEmissive = glm::vec3(0.02f, 0.12f, 0.16f);

    f32 mAbsorption = 140.0f;
    f32 mGlintStrength = 1.2f;
    f32 mGlintPower = 120.0f;

    f32 mFresnelBias = 0.10f;
    f32 mFresnelScale = 0.90f;
    f32 mFresnelPower = 4.0f;
    f32 mNoiseScale = 0.06f;
    f32 mShoreFade = 60.0f;

    f32 mScrollTimeScale = 0.05f;
    f32 mScrollSpeed = 1.0f;
    f32 mNoiseTiling = 4.0f;

    bool mDistortionEnabled = true;
    bool mAbsorptionEnabled = true;
    bool mDepthRejectEnabled = true;
    bool mGlintEnabled = true;
    bool mShoreFadeEnabled = false;

    std::string mNoiseMapFile = "waves2.png";

    MeshHandle mGeneratedMesh;
};

} // namespace Radion

#endif // RADION_WATER_H
