#include "PCH.h"

#include "MorphRenderer.h"

#include "AssetManager.h"
#include "GameObject.h"
#include "MeshRenderer.h"

namespace Radion
{

MorphRenderer::MorphRenderer() : Component(Type, ComponentEventUpdate)
{
}

MorphRenderer::~MorphRenderer()
{
    // Only what this component itself owns - no owner()->getComponent<...>()
    // here, matching SoftBody::~SoftBody(): the component list is being torn
    // down component by component during GameObject destruction, and the
    // MeshRenderer this would otherwise restore mesh() on may already be
    // gone. onDisable()/onDestroy() still restore it, since the owner and
    // its other components are intact whenever those run.
    releaseDynamicMesh();
}

void MorphRenderer::releaseDynamicMesh()
{
    if (mDynamicMesh.valid())
        Assets().destroyMesh(mDynamicMesh);
    mDynamicMesh = MeshHandle();
}

void MorphRenderer::restoreOriginalMesh()
{
    if (MeshRenderer* renderer = owner() ? owner()->getComponent<MeshRenderer>() : nullptr)
        if (mOriginalMesh.valid() && renderer->mesh() != mOriginalMesh)
            renderer->setMesh(mOriginalMesh);
}

void MorphRenderer::setKeyframes(MorphKeyframes keyframes, MorphTags tags)
{
    mKeyframes = std::move(keyframes);
    mTags = std::move(tags);
    mWorkMeshBuilt = false; // next onUpdate() re-derives mWorkMesh's rest topology
    releaseDynamicMesh();
}

// Reads the sibling MeshRenderer's file mesh once for the topology the
// vertex animation never touches (uvs/tangents/colors/indices/submeshes/
// materials) - same reasoning as SoftBody::ensureBuilt(): meshData() only
// holds something for a mesh retained at load time, so re-importing the file
// the renderer's own desc already names is the one path that always works.
// positions/normals are then resized to the keyframe set's own vertex count
// and overwritten every frame; a mismatch against the file mesh's vertex
// count is not an error here - the keyframes are the authority once set,
// same as the reference's MorphMeshInstance never validates against a base
// mesh either.
void MorphRenderer::rebuildWorkMesh()
{
    mWorkMeshBuilt = true;

    GameObject* object = owner();
    MeshRenderer* renderer = object ? object->getComponent<MeshRenderer>() : nullptr;
    if (!renderer)
        return;

    mOriginalMesh = renderer->mesh();
    const MeshDesc& desc = Assets().meshDesc(mOriginalMesh);
    if (desc.source == MeshSource::File)
        Assets().importMeshFileData(desc.file, mWorkMesh);

    const usize vertexCount = mKeyframes.vertexCount();
    mWorkMesh.resizeVertices(vertexCount);
    if (mWorkMesh.normals.size() != vertexCount)
        mWorkMesh.normals.resize(vertexCount);
}

void MorphRenderer::blendAndUpload()
{
    GameObject* object = owner();
    MeshRenderer* renderer = object ? object->getComponent<MeshRenderer>() : nullptr;
    if (!renderer || mKeyframes.vertexCount() == 0)
        return;

    mAnimator.writeVertices(mKeyframes, mWorkMesh.positions, mWorkMesh.normals);

    if (!mDynamicMesh.valid())
    {
        mDynamicMesh = Assets().createDynamicMesh(mWorkMesh);
        if (!mDynamicMesh.valid())
            return;
    }
    if (renderer->mesh() != mDynamicMesh)
        renderer->setMesh(mDynamicMesh);

    Assets().updateMeshVertices(mDynamicMesh, mWorkMesh);
    Assets().computeBounds(mWorkMesh);
    Assets().computeSubMeshBounds(mWorkMesh);
    for (u32 i = 0; i < mWorkMesh.submeshes.size(); ++i)
        Assets().updateSubMeshBounds(mDynamicMesh, i, mWorkMesh.submeshes[i].bounds);
}

void MorphRenderer::onUpdate(f32 deltaTime)
{
    if (!mWorkMeshBuilt)
        rebuildWorkMesh();
    if (mKeyframes.vertexCount() == 0)
        return;

    if (mAnimationEnabled)
        mAnimator.update(deltaTime);
    blendAndUpload();
}

void MorphRenderer::seek(f32 time)
{
    if (!mWorkMeshBuilt)
        rebuildWorkMesh();
    if (mKeyframes.vertexCount() == 0)
        return;

    mAnimator.seek(time);
    blendAndUpload();
}

bool MorphRenderer::tagTransform(const std::string& name, glm::mat4& out) const
{
    const s32 index = mTags.find(name);
    if (index < 0)
    {
        out = glm::mat4(1.0f);
        return false;
    }
    out = mAnimator.tagTransform(mTags, index);
    return true;
}

void MorphRenderer::onDisable()
{
    restoreOriginalMesh();
}

void MorphRenderer::onDestroy()
{
    restoreOriginalMesh();
    releaseDynamicMesh();
}

} // namespace Radion
