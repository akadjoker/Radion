#ifndef RADION_EDITOR_MATERIAL_EDITOR_H
#define RADION_EDITOR_MATERIAL_EDITOR_H

#include "Types.h"

namespace Radion
{

class EditorApplication;
struct Material;
enum MaterialSlot : u8;
enum MaterialFlags : u32;

// Shared material property widgets - InspectorPanel's per-submesh section and
// MaterialPanel's own editor both edit the same Material struct and want the
// same fields, so the drawing lives here once instead of twice.
class MaterialEditor
{
public:
    MaterialEditor() = delete;

    // Blend/cull/depth-write, base color/roughness/metallic/normal strength,
    // emissive, every MaterialFlags toggle the Inspector exposed, Mirror's
    // own sub-fields, UV tiling/offset, and every texture slot. Returns true
    // if anything changed.
    static bool drawFields(EditorApplication& app, Material& material);

    // One texture slot: current file (or "drop asset here"), a drag-drop
    // target for kAssetFileDragPayload, a reveal-in-Assets button and a
    // clear button. Returns true if the slot changed.
    static bool drawTextureSlot(EditorApplication& app, const char* label, MaterialSlot slot,
                               Material& material);

    // One MaterialFlags bit as a checkbox. Shared with Terrain/Landscape's
    // own material section (InspectorPanel), which draws Cast/Receive Shadow
    // by hand outside drawFields() above. Returns true if the flag changed.
    static bool drawFlagCheckbox(const char* label, MaterialFlags flag, Material& material);
};

} // namespace Radion

#endif // RADION_EDITOR_MATERIAL_EDITOR_H
