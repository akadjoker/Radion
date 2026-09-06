#include "PCH.h"

#include "MaterialEditSession.h"

#include "AssetManager.h"
#include "EditorApplication.h"
#include "GameObject.h"
#include "Log.h"
#include "MaterialManager.h"
#include "MeshRenderer.h"
#include "Scene.h"

#include <cstring>

namespace Radion
{

namespace
{

bool textureDataDiffers(const MaterialTexture& a, const MaterialTexture& b)
{
    return a.texture != b.texture || a.sampler != b.sampler || a.file != b.file ||
          a.source != b.source || a.layers != b.layers || a.targetName != b.targetName;
}

bool animDataDiffers(const MaterialAnim& a, const MaterialAnim& b)
{
    return a.field != b.field || a.mask != b.mask || a.curve != b.curve || a.speed != b.speed ||
          a.phase != b.phase || a.min != b.min || a.max != b.max;
}

// What the Inspector's fields can actually change. paramsBuffer, paramsDirty
// and pipeline are GPU/runtime state rebuilt from this data, never authored
// data themselves, so they play no part in "did this material change".
bool materialDataDiffers(const Material& a, const Material& b)
{
    if (a.flags != b.flags || a.blend != b.blend || a.cull != b.cull ||
        a.animCount != b.animCount)
        return true;
    if (std::memcmp(&a.params, &b.params, sizeof(MaterialParams)) != 0)
        return true;
    for (u32 i = 0; i < MaterialSlotCount; ++i)
        if (textureDataDiffers(a.textures[i], b.textures[i]))
            return true;
    for (u32 i = 0; i < a.animCount; ++i)
        if (animDataDiffers(a.anims[i], b.anims[i]))
            return true;
    return false;
}

// Same tudo-ou-nada rule MeshToolsPanel's "Save Materials..." button uses
// (MeshToolsPanel.cpp): overrides, when there are any, already cover every
// slot the mesh has (MeshRenderer::growMaterialOverrides backfills the rest
// from the mesh's own materials the moment any slot is touched), so there is
// no per-slot merge to do here.
std::vector<Material> materialsForSidecar(const MeshRenderer& renderer, const Mesh* mesh)
{
    std::vector<Material> materials;
    if (renderer.materialOverrideCount() > 0)
        materials.assign(renderer.materialOverrides(),
                         renderer.materialOverrides() + renderer.materialOverrideCount());
    else if (mesh)
        materials = mesh->materials;
    return materials;
}

} // namespace

void MaterialEditSession::track(u64 objectId, u32 slot, const Material& material)
{
    if (mTracking && mObjectId == objectId && mSlot == slot)
        return;
    mTracking = true;
    mObjectId = objectId;
    mSlot = slot;
    mSnapshot = material;
}

void MaterialEditSession::retarget(u64 objectId, u32 newSlot)
{
    if (mTracking && mObjectId == objectId)
        mSlot = newSlot;
}

void MaterialEditSession::flush(EditorApplication& app)
{
    if (!mTracking)
        return;
    mTracking = false;

    GameObject* object = app.scene().findGameObject(mObjectId);
    MeshRenderer* renderer = object ? object->getComponent<MeshRenderer>() : nullptr;
    if (!renderer || mSlot >= renderer->materialOverrideCount())
        return;
    if (!materialDataDiffers(mSnapshot, renderer->materialOverrides()[mSlot]))
        return;

    const AssetManager& assets = AssetManager::getSingleton();
    const MeshDesc& desc = assets.meshDesc(renderer->mesh());
    if (desc.source != MeshSource::File || desc.file.empty())
    {
        app.toasts().warning("Material changed, but this mesh has no file to save it next to");
        return;
    }

    const std::string sidecar = desc.file + ".material";
    const Mesh* mesh = assets.getMesh(renderer->mesh());
    const std::vector<Material> materials = materialsForSidecar(*renderer, mesh);
    if (MaterialManager::getSingleton().save(sidecar, materials))
        Log::info("MaterialEditSession: saved '%s'", sidecar.c_str());
    else
        app.toasts().error("Failed to save '" + sidecar + "'");
}

} // namespace Radion
