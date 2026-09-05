#ifndef RADION_MORPH_RENDERER_H
#define RADION_MORPH_RENDERER_H

#include "Component.h"
#include "Mesh.h" // MeshHandle, MeshData
#include "MorphAnimation.h"

#include <glm/glm.hpp>
#include <vector>

namespace Radion
{

// Drives a sibling MeshRenderer's mesh from Quake-style per-vertex ("morph")
// animation - MD2/MD3's own technique, one full position+normal set per
// frame instead of a skeleton. Same relationship to MeshRenderer that
// SoftBody has (SoftBodyComponent.h): the renderer keeps pointing at the
// ORIGINAL file mesh in the saved scene, and only while this component has
// live keyframes does it substitute a private dynamic mesh; originalMesh()
// is what SceneSerializer::writeMeshRenderer() asks for instead of the
// renderer's live handle, so a save taken mid-animation still writes the
// file reference.
//
// setKeyframes() takes the block MorphAnimationIO reads off disk (or, until
// the MD2/MD3 loaders exist, whatever a caller fills in by hand) and keeps
// it verbatim - never reshaped into something that only serves the CPU
// blend below, so a later vertex-shader path can bind the same frames
// without a second copy or a second file format.
class MorphRenderer final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::MorphRenderer;

    // Non-owning references into keyframes/tags would dangle the moment a
    // caller's own copy goes away, so both are taken by value and moved in -
    // same convention as MeshInstance::set_anim_data() in the reference.
    void setKeyframes(MorphKeyframes keyframes, MorphTags tags = MorphTags());
    const MorphKeyframes& keyframes() const
    {
        return mKeyframes;
    }
    const MorphTags& tags() const
    {
        return mTags;
    }

    MorphAnimator& animator()
    {
        return mAnimator;
    }
    const MorphAnimator& animator() const
    {
        return mAnimator;
    }

    bool play(const std::string& clip, f32 blendTime = 0.15f)
    {
        return mAnimator.play(clip, blendTime);
    }
    void seek(f32 time);
    void setAnimationEnabled(bool enabled)
    {
        mAnimationEnabled = enabled;
    }
    bool animationEnabled() const
    {
        return mAnimationEnabled;
    }

    // Local transform (this object's model space) of tag `name` at the
    // currently blended pose. Identity and false if the tag does not exist
    // or this renderer has no tags.
    bool tagTransform(const std::string& name, glm::mat4& out) const;

    // What SceneSerializer::writeMeshRenderer() writes instead of the
    // sibling renderer's own mesh() while this is driving it - invalid
    // before the first keyframe set is applied, at which point mesh() is
    // still whatever the renderer was authored with (the file mesh), so
    // falling back to that is still correct.
    MeshHandle originalMesh() const
    {
        return mOriginalMesh;
    }

private:
    friend class GameObject;

    MorphRenderer();
    ~MorphRenderer() override;

    void onUpdate(f32 deltaTime) override;
    void onDisable() override;
    void onDestroy() override;

    void rebuildWorkMesh();
    void blendAndUpload();
    void restoreOriginalMesh();
    void releaseDynamicMesh();

    MorphKeyframes mKeyframes;
    MorphTags mTags;
    MorphAnimator mAnimator;

    MeshHandle mOriginalMesh;
    MeshHandle mDynamicMesh;
    // Rest topology (uvs/tangents/colors/indices/submeshes/materials) read
    // once off the sibling MeshRenderer's file mesh at the first keyframe
    // set - positions/normals are overwritten every frame from mAnimator,
    // everything else is copied through unchanged.
    MeshData mWorkMesh;
    bool mAnimationEnabled = true;
    bool mWorkMeshBuilt = false;
};

} // namespace Radion

#endif // RADION_MORPH_RENDERER_H
