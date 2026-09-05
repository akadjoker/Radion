#include "PCH.h"

#include "panels/MaterialPanel.h"

#include "AssetManager.h"
#include "EditorApplication.h"
#include "FileSystem.h"
#include "Log.h"
#include "MaterialEditor.h"
#include "MaterialManager.h"

#include <IconsMaterialDesignIcons.h>
#include <algorithm>
#include <imgui.h>

namespace Radion
{

namespace
{

bool hasMaterialExtension(const std::string& name)
{
    const usize dot = name.find_last_of('.');
    return dot != std::string::npos && name.compare(dot + 1, std::string::npos, "material") == 0;
}

} // namespace

MaterialPanel::MaterialPanel(EditorApplication& app) : EditorPanel("Materials", app)
{
}

MaterialPanel::~MaterialPanel()
{
}

void MaterialPanel::collectMaterialFiles(const std::string& root,
                                         std::vector<std::string>& out) const
{
    FileSystem& files = FileSystem::getSingleton();
    for (const FileSystem::DirEntry& entry : files.listDirectory(root))
    {
        const std::string path = FileSystem::join(root, entry.name);
        if (entry.isDirectory)
        {
            collectMaterialFiles(path, out);
            continue;
        }
        if (hasMaterialExtension(entry.name))
            out.push_back(path);
    }
}

void MaterialPanel::refreshFileList()
{
    std::vector<std::string> found;
    // The project's own Assets/ (or the engine's assets/ when no project is
    // open - EditorApplication::assetBrowserRoot() already draws this exact
    // line for AssetsPanel) plus every extra search path a project added for
    // meshes that reference textures/materials living outside it.
    collectMaterialFiles(app().assetBrowserRoot(), found);
    for (const std::string& path : app().projectSearchPaths())
        collectMaterialFiles(path, found);

    std::sort(found.begin(), found.end());
    found.erase(std::unique(found.begin(), found.end()), found.end());

    // Materials already loaded this session (a mesh imported, a scene
    // opened) keep their in-memory edits instead of being silently reread -
    // only a file newly appearing or disappearing on disk changes the list
    // itself.
    std::vector<FileEntry> previous = std::move(mFiles);
    mFiles.clear();
    mFiles.reserve(found.size());
    for (std::string& path : found)
    {
        auto existing = std::find_if(previous.begin(), previous.end(),
                                     [&path](const FileEntry& entry)
                                     {
                                         return entry.file == path;
                                     });
        if (existing != previous.end())
            mFiles.push_back(std::move(*existing));
        else
        {
            FileEntry entry;
            entry.file = std::move(path);
            mFiles.push_back(std::move(entry));
        }
    }

    mLastAssetRoot = app().assetBrowserRoot();
}

void MaterialPanel::ensureLoaded(FileEntry& entry)
{
    if (entry.loaded)
        return;
    // MaterialManager::load() re-parses the file and re-resolves its
    // textures, but every texture path is cache-keyed in AssetManager
    // (AssetTexture.cpp) - a file already loaded through a mesh import or a
    // scene open costs one hash lookup per texture here, not a re-decode.
    MaterialManager::getSingleton().load(entry.file, entry.materials);
    entry.loaded = true;
}

void MaterialPanel::onImGui()
{
    // A directory walk is not something onImGui() pays for every frame:
    // mLastAssetRoot only changes when a project opens/closes, same test
    // AssetsPanel::onImGui() runs to notice the same event.
    if (mLastAssetRoot != app().assetBrowserRoot())
        refreshFileList();

    if (ImGui::Button(ICON_MDI_REFRESH " Refresh"))
        refreshFileList();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Re-scans the project's asset folders for .material files and reloads "
                          "each one from disk - use after adding or editing a sidecar outside "
                          "the editor.");
    ImGui::SameLine();
    ImGui::TextDisabled("%s", app().assetBrowserRoot().c_str());

    ImGui::Separator();

    if (mFiles.empty())
    {
        ImGui::TextDisabled("No .material file found under %s",
                            app().assetBrowserRoot().c_str());
        return;
    }

    for (FileEntry& entry : mFiles)
    {
        ImGui::PushID(entry.file.c_str());
        drawFile(entry);
        ImGui::PopID();
    }
}

void MaterialPanel::drawFile(FileEntry& entry)
{
    const bool defaultOpen = mExpandedFile == entry.file;
    if (defaultOpen)
        ImGui::SetNextItemOpen(true);
    const bool open = ImGui::CollapsingHeader(entry.file.c_str());
    if (ImGui::IsItemClicked())
        mExpandedFile = open ? std::string() : entry.file;
    if (!open)
        return;

    ensureLoaded(entry);

    ImGui::Indent(10.0f);
    ImGui::TextDisabled("%zu material(s)", entry.materials.size());
    ImGui::SameLine();
    ImGui::BeginDisabled(!entry.dirty);
    if (ImGui::Button(ICON_MDI_CONTENT_SAVE " Save"))
    {
        // entry.materials always holds every material load() found in this
        // file, not just the one being edited - save() writes exactly this
        // vector back, so the other N-1 materials are carried through
        // untouched rather than dropped.
        if (MaterialManager::getSingleton().save(entry.file, entry.materials))
        {
            entry.dirty = false;
            Log::info("MaterialPanel: saved '%s'", entry.file.c_str());
        }
        else
            Log::error("MaterialPanel: failed to save '%s'", entry.file.c_str());
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip(entry.dirty ? "Writes every material in this file back to disk (all "
                                        "of them, not only the one edited), omitting whatever "
                                        "still matches its default."
                                     : "Nothing changed since this file was loaded or last saved.");

    for (usize i = 0; i < entry.materials.size(); ++i)
    {
        ImGui::PushID(static_cast<int>(i));
        drawMaterial(entry, entry.materials[i], i);
        ImGui::PopID();
    }
    ImGui::Unindent(10.0f);
}

void MaterialPanel::drawMaterial(FileEntry& entry, Material& material, usize index)
{
    ImGui::Separator();

    // A thumbnail earns its place cheaply here: the Albedo slot's texture is
    // already GPU-resident from ensureLoaded() above (loadTexture() caches
    // by path), so this is a plain Image() of what is already there - not a
    // rendered preview. See the report for why a rendered sphere preview
    // (this panel's K3D counterpart renders one per material) is not wired
    // up: Engine::renderToTexture() writes into one of only two shared
    // PostProcess output textures, so a second material's preview a frame
    // later overwrites the first one's handle - there is no per-material
    // texture it could render into, and no GPU::copyTexture() to snapshot
    // it out before that happens.
    const MaterialTexture& albedo = material.textures[SlotAlbedo];
    if (albedo.texture.valid())
    {
        const u32 nativeId = app().engine().getGPU().nativeTextureId(albedo.texture);
        ImGui::Image(static_cast<ImTextureID>(static_cast<uintptr_t>(nativeId)),
                    ImVec2(48.0f, 48.0f));
        ImGui::SameLine();
    }

    const std::string label =
        material.name.empty() ? ("Material " + std::to_string(index)) : material.name;
    const bool selected = mSelectedMaterial == static_cast<s32>(index) && mExpandedFile == entry.file;
    if (ImGui::Selectable(label.c_str(), selected, ImGuiSelectableFlags_None, ImVec2(0.0f, 48.0f)))
        mSelectedMaterial = selected ? -1 : static_cast<s32>(index);

    if (mSelectedMaterial != static_cast<s32>(index) || mExpandedFile != entry.file)
        return;

    ImGui::Indent(10.0f);
    if (MaterialEditor::drawFields(app(), material))
        entry.dirty = true;
    ImGui::Unindent(10.0f);
}

} // namespace Radion
