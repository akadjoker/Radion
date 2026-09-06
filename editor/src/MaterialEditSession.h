#ifndef RADION_MATERIAL_EDIT_SESSION_H
#define RADION_MATERIAL_EDIT_SESSION_H

#include "Material.h"
#include "Types.h"

namespace Radion
{

class EditorApplication;
class MeshRenderer;

// Watches whichever material slot the Inspector currently has open and
// writes the mesh's .material sidecar back to disk the moment that slot
// stops being watched with unsaved changes - selecting a different object,
// a different submesh, or clearing the selection all count as "stopped
// watching". The Inspector never has to remember to save; it only has to
// call track() every frame for whatever it is drawing right now.
//
// One slot at a time: the snapshot taken by track() is compared against the
// override's live value the next time track() is called for a different
// slot (or not at all), never against anything the Inspector itself edited
// in between - MaterialEditor::drawFields() already writes straight into
// the override, this class only notices whether that left a mark.
class MaterialEditSession
{
public:
    // Called once per frame by the Inspector for the material slot on
    // screen. Arms a fresh snapshot the first time a given (object, slot)
    // pair is seen; every later call for the same pair is a no-op.
    void track(u64 objectId, u32 slot, const Material& material);

    // Keeps the snapshot armed by track() this frame, but files it under a
    // different slot - for the moment a shared slot gets split into a new
    // one mid-edit (InspectorPanel's makeSubmeshMaterialUnique): the edit in
    // progress still needs comparing against what the slot looked like
    // before this frame touched it, just now living at its new address.
    // A no-op unless a slot is currently tracked for objectId.
    void retarget(u64 objectId, u32 newSlot);

    // Ends whatever slot is currently tracked, saving its mesh's sidecar if
    // the material changed since track() last snapshotted it. Safe to call
    // with nothing tracked. The Inspector calls this both when the tracked
    // object stops being selected and when the editor is shutting down.
    void flush(EditorApplication& app);

private:
    bool mTracking = false;
    u64 mObjectId = 0;
    u32 mSlot = 0;
    Material mSnapshot;
};

} // namespace Radion

#endif // RADION_MATERIAL_EDIT_SESSION_H
