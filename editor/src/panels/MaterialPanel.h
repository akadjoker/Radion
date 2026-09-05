#ifndef RADION_MATERIAL_PANEL_H
#define RADION_MATERIAL_PANEL_H

#include "EditorPanel.h"
#include "Material.h"

#include <string>
#include <vector>

namespace Radion
{

// Every .material file that exists on disk under the project's asset root
// (or the engine's own assets/ when no project is open), browseable and
// editable in one place instead of one object at a time through the
// Inspector - see MaterialEditor (editor/src/MaterialEditor.h) for the field
// widgets, shared with InspectorPanel's own per-submesh section.
class MaterialPanel final : public EditorPanel
{
public:
    explicit MaterialPanel(EditorApplication& app);
    ~MaterialPanel() override;

    void onImGui() override;

private:
    struct FileEntry
    {
        std::string file;
        std::vector<Material> materials;
        bool dirty = false;
        bool loaded = false;
    };

    // A directory walk belongs on open, on an explicit Refresh, and when the
    // project root changes - never once per frame. onImGui() only ever
    // compares the root string against mLastAssetRoot to decide whether one
    // of those three happened, same as AssetsPanel's own mLastBrowserRoot.
    void refreshFileList();
    void collectMaterialFiles(const std::string& root, std::vector<std::string>& out) const;
    void ensureLoaded(FileEntry& entry);
    void drawFile(FileEntry& entry);
    void drawMaterial(FileEntry& entry, Material& material, usize index);

    std::vector<FileEntry> mFiles;
    std::string mLastAssetRoot;
    std::string mExpandedFile;
    s32 mSelectedMaterial = -1;
};

} // namespace Radion

#endif // RADION_MATERIAL_PANEL_H
