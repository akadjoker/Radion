#ifndef RADION_RENDERER_H
#define RADION_RENDERER_H

#include "Decals.h"
#include "EnvironmentProbe.h"
#include "LensFlarePass.h"
#include "Lighting.h"
#include "OffscreenTarget.h"
#include "RenderTechnique.h"
#include "Shadows.h"
#include "VolumetricPass.h"

#include <string>
#include <vector>

namespace Radion
{

class DepthPass;
class ShadowPass;
class PostProcessStack;
class ShadowDebugView;

// What the frame's reflection pass actually did, for the DebugPanel: how many
// surfaces asked, how many the apparent-size test turned away, how many
// passes ran and the total time they cost. Requested/culled are only
// meaningful for MaterialMirror - Water/Ocean carry no size test (see
// Renderer::executeReflection()) and are counted only in `rendered`. A free
// struct, not nested in Renderer, so Engine.h can forward-declare it the same
// way it already does RenderListStats.
struct ReflectionStats
{
    u32 requested = 0;
    u32 culledBySize = 0;
    u32 rendered = 0;
    f32 milliseconds = 0.0f;
};

// The frame as data: an ordered list of techniques, executed in the order they
// were added. Adding a stage is adding an entry.
class Renderer
{
public:
    // The engine's standard frame. A demo calls this and gets the pipeline
    // without assembling it; new stages land here, not in every demo. These
    // techniques are created and owned by the Renderer.
    bool addDefaultPasses();

    // A technique the caller owns and must keep alive. Rejected (and not
    // kept) if setup() fails, so a broken one never reaches execute().
    bool add(RenderTechnique* technique);

    void execute(const FrameContext& frame);
    void executeShadows(ShadowCasterSource& casters, FrameContext& frame);
    void executeDepth(const FrameContext& frame);

    // Entity list + shadow atlas: independent of the scene's own depth, so it
    // can run alongside executeShadows(). Cull needs that depth, so it runs
    // separately once executeDepth() has produced it.
    void executeLightingPrepare(ShadowCasterSource& casters, FrameContext& frame,
                                bool renderShadows = true);
    void executeLightingCull(FrameContext& frame, TextureHandle sceneDepth, u32 screenWidth,
                             u32 screenHeight);

    // Feeds the decal list into Lighting's entity buffer and points the
    // frame at the decal texture arrays. Call after executeLightingPrepare()
    // and before executeLightingCull(), or the decals miss this frame's tile
    // cull.
    void submitDecals(FrameContext& frame);

    // God rays. Runs after the forward draw and composites straight into the
    // scene's HDR colour - see VolumetricPass.h for why it is not folded into
    // the post-process chain.
    void executeVolumetric(FrameContext& frame, PostProcessStack& post);

    // Sun lens flare. Same slot as Volumetric - after Forward, straight into
    // the HDR scene colour.
    void executeLensFlare(const FrameContext& frame, PostProcessStack& post);

    // The planar reflection every water/mirror surface reads. One plane used
    // to mean one pass and one texture, published under kReflectionTargetName;
    // now every MaterialMirror/Water/Ocean surface that asks for a reflection
    // this frame gets its own pass into its own target, addressed by index -
    // see FrameContext::reflectionViewProjections - a scene with N reflective
    // surfaces still gets a reflection each, without asking, the same way a
    // single Ocean always has.
    //
    // Runs before the scene's own draw, and fills in
    // frame.reflectionViewProjections/reflectionPlaneCount for the surfaces
    // that project through them (index 0 also lands in the legacy
    // frame.reflectionViewProj, so a frame with exactly one plane is
    // bit-for-bit what this used to produce). Does nothing, cheaply, when no
    // surface this frame wants a reflection.
    bool executeReflection(ShadowCasterSource& casters, FrameContext& frame);
    const char* reflectionSource() const;

    // See ReflectionStats above - a pointer, not a reference, the same idiom
    // shadowListStats() already uses, so Engine can hand a null one through
    // when it has no Renderer.
    const ReflectionStats* reflectionStats() const;

    // The refraction half of the same idea, published under
    // kRefractionTargetName: the scene from the ordinary camera but clipped to
    // the water's far side, so only what is actually submerged ends up in it.
    // A pass rather than a copy of the finished frame on purpose - a copy
    // carries every surface above the water too, and no amount of sampling
    // care removes something that is already in the texture.
    bool executeRefraction(ShadowCasterSource& casters, FrameContext& frame);

    // Fills the probe's cubemap by rendering the scene six times, once per
    // cube face - the reference's RefreshEnvProbes. Reuses the Forward and Sky
    // techniques rather than owning shaders of its own: a reflection that was
    // drawn by different code than the scene would not match it.
    //
    // `frame` is the main camera's frame, borrowed for the state that is the
    // same whichever way the camera points - the entity buffer, the shadow
    // atlas, the sky. Only the matrices and the target change per face.
    void captureEnvironment(EnvironmentProbe& probe, ShadowCasterSource& casters,
                            const FrameContext& frame);

    // Calls shutdown() on every technique, in reverse order of addition.
    void shutdown();

    RenderTechnique* find(const char* name) const;
    bool setEnabled(const char* name, bool enabled);

    usize count() const
    {
        return mTechniques.size();
    }
    RenderTechnique* at(usize index) const
    {
        return index < mTechniques.size() ? mTechniques[index] : nullptr;
    }

public:
    CascadeShadowSettings* cascadeSettings();
    f32 cascadeHalfExtent(u32 cascade) const;
    f32 cascadeSplit(u32 cascade) const;
    const RenderListStats* shadowListStats() const;

    // Why the last frame carried no directional shadow, as text for a panel.
    // "rendering" when it did.
    const char* sunShadowStatus() const;

    // Blits the cascade array and/or the atlas straight into the backbuffer,
    // in the corners - see ShadowDebugView. Call after the frame's own colour
    // has been resolved there, or this draws under it instead of over it.
    void debugDrawShadows(bool showCascades, bool showAtlas, u32 windowWidth, u32 windowHeight);
    void debugDrawTexture(TextureHandle texture, bool isArray, u32 layer, TargetHandle target,
                          u32 width, u32 height,
                          const glm::vec4& sourceRect = glm::vec4(1.0f, 1.0f, 0.0f, 0.0f));
    void debugDrawCubemap(TextureHandle texture, u32 face, u32 mip, TargetHandle target,
                          u32 width, u32 height);
    TextureHandle directionalShadowTexture() const;
    Lighting* lighting()
    {
        return &mLighting;
    }
    VolumetricPass* volumetric()
    {
        return &mVolumetric;
    }
    LensFlarePass* lensFlare()
    {
        return &mLensFlare;
    }
    DecalSystem* decals()
    {
        return &mDecals;
    }

private:
    std::vector<RenderTechnique*> mTechniques;
    std::vector<RenderTechnique*> mOwned;
    DepthPass* mDepth = nullptr;
    ShadowPass* mShadows = nullptr;
    ShadowDebugView* mShadowDebugView = nullptr;
    Lighting mLighting;
    VolumetricPass mVolumetric;
    LensFlarePass mLensFlare;
    DecalSystem mDecals;

    // The capture's own list: built six times per capture from a cube-face
    // camera, and nothing else may be pointing at it while that happens.
    RenderList* mCaptureList = nullptr;

    // One plane's worth of executeReflection()'s own gathering pass, run
    // once per candidate it collected - see Renderer.cpp. Broken out of
    // executeReflection() itself only so the gather/render split is a
    // function boundary, not a comment; every parameter here is exactly the
    // per-plane state the single-plane version used to hold in locals.
    bool renderReflectionPlane(ShadowCasterSource& casters, FrameContext& frame,
                              const glm::vec3& planePoint, const glm::vec3& planeNormal,
                              f32 resolutionScale, f32 fovZoom, f32 farPlaneOverride,
                              bool haveMirrorRect, const glm::vec3& mirrorCornerBL,
                              const glm::vec3& mirrorCornerBR, const glm::vec3& mirrorCornerTL,
                              u32 index);

    // The reflection's own culled list, rebuilt every frame against the
    // mirrored view-projection - see executeReflection(). Kept across frames
    // only for its storage, the same way mCaptureList is. One list is enough
    // for every plane: they render one at a time, never overlapping in time,
    // so nothing needs its own.
    RenderList* mReflectionList = nullptr;
    const char* mReflectionSource = "none";
    const char* mLoggedReflectionSource = nullptr;
    std::string mReflectionMaterialName;
    u32 mReflectionMaterialFlags = 0;
    RenderList* mRefractionList = nullptr;

    // One target per plane collected this frame, indexed the same way
    // FrameContext::reflectionViewProjections is - see executeReflection().
    // Grown, never shrunk, and never destroyed/recreated as a set: a plane
    // that stops asking leaves its target idle rather than freed, and each is
    // resized on its own only when its own resolutionScale/frame size
    // actually changes - the same trade the single mReflection this replaces
    // already made against doing that every frame. Index 0 is published under
    // kReflectionTargetName exactly as the single-plane target always was, so
    // the one-plane case reads from the same name it always has.
    std::vector<OffscreenTarget> mReflectionTargets;
    std::vector<glm::mat4> mReflectionViewProjections;
    ReflectionStats mReflectionStats;

    // Full resolution, unlike the reflection: the surface samples this at its
    // own screen position, so anything less shows as a soft patch exactly
    // where the water is meant to be clearest.
    OffscreenTarget mRefraction;
};

} // namespace Radion

#endif // RADION_RENDERER_H
