#include "PCH.h"

#include "MaterialEditor.h"

#include "AssetManager.h"
#include "EditorApplication.h"
#include "Material.h"
#include "panels/AssetsPanel.h" // kAssetFileDragPayload

#include <IconsMaterialDesignIcons.h>
#include <imgui.h>

namespace Radion
{

bool MaterialEditor::drawFlagCheckbox(const char* label, MaterialFlags flag, Material& material)
{
    bool value = (material.flags & flag) != 0;
    if (!ImGui::Checkbox(label, &value))
        return false;
    material.flags =
        value ? (material.flags | flag) : (material.flags & ~static_cast<u32>(flag));
    return true;
}

bool MaterialEditor::drawTextureSlot(EditorApplication& app, const char* label, MaterialSlot slot,
                                     Material& material)
{
    ImGui::PushID(label);
    MaterialTexture& texture = material.textures[slot];

    const bool open = ImGui::TreeNodeEx(
        label, ImGuiTreeNodeFlags_SpanAvailWidth | ImGuiTreeNodeFlags_AllowOverlap);

    ImGui::SameLine();

    const ImVec2 iconButtonSize(ImGui::GetFrameHeight(), ImGui::GetFrameHeight());
    const f32 iconsWidth = iconButtonSize.x * 2.0f + ImGui::GetStyle().ItemSpacing.x * 3.0f;
    const std::string buttonLabel = texture.file.empty() ? "(drop asset here)" : texture.file;
    ImGui::Button(buttonLabel.c_str(), ImVec2(-iconsWidth, 0.0f));

    bool changed = false;
    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
        {
            const std::string path(static_cast<const char*>(payload->Data), payload->DataSize);
            texture.texture =
                Assets().loadTexture(path, Material::colorSpaceFor(slot, material.flags));
            // Match MaterialParserInternal's defaults exactly. Otherwise a
            // newly dropped map uses sampler 0 (or the previous slot's
            // sampler) until save/reload, then suddenly becomes anisotropic
            // repeat filtering when the sidecar is parsed.
            SamplerDesc sampler;
            sampler.filter = Filter::Anisotropic;
            sampler.wrapU = Wrap::Repeat;
            sampler.wrapV = Wrap::Repeat;
            sampler.wrapW = Wrap::Repeat;
            sampler.anisotropy = 8.0f;
            texture.sampler = Assets().getSampler(sampler);
            texture.source = TextureSource::Static;
            texture.file = path;
            changed = true;
        }
        ImGui::EndDragDropTarget();
    }

    // A regular Button, not SmallButton - SmallButton zeroes FramePadding
    // for a tight inline-with-text look, which leaves no vertical room for
    // an icon glyph taller than a text line and clips its top edge.
    ImGui::SameLine();
    ImGui::BeginDisabled(texture.file.empty());
    if (ImGui::Button(ICON_MDI_CROSSHAIRS_GPS, iconButtonSize))
        app.requestRevealAsset(texture.file);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Reveal in Assets");
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(texture.file.empty());
    if (ImGui::Button(ICON_MDI_DELETE, iconButtonSize))
    {
        texture = MaterialTexture();
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Clear");
    ImGui::EndDisabled();

    if (open)
    {
        ImGui::Spacing();

        if (texture.texture.valid())
        {
            const u32 nativeId = app.engine().getGPU().nativeTextureId(texture.texture);
            ImGui::Image(static_cast<ImTextureID>(static_cast<uintptr_t>(nativeId)),
                        ImVec2(64.0f, 64.0f));
        }
        else
            ImGui::TextDisabled("No texture assigned");
        ImGui::TreePop();
    }

    ImGui::PopID();
    return changed;
}

bool MaterialEditor::drawFields(EditorApplication& app, Material& material)
{
    bool changed = false;
    static const char* kBlendNames[] = {"Opaque", "Alpha", "Additive", "Multiply",
                                        "Premultiplied Alpha", "Add Colors", "Subtract Colors"};
    int blend = static_cast<int>(material.blend);
    if (ImGui::Combo("Blend Mode", &blend, kBlendNames, IM_ARRAYSIZE(kBlendNames)))
    {
        material.blend = static_cast<BlendMode>(blend);
        changed = true;
    }

    static const char* kCullNames[] = {"None", "Back", "Front"};
    int cull = static_cast<int>(material.cull);
    ImGui::BeginDisabled((material.flags & MaterialTwoSided) != 0);
    if (ImGui::Combo("Cull Mode", &cull, kCullNames, IM_ARRAYSIZE(kCullNames)))
    {
        material.cull = static_cast<CullMode>(cull);
        changed = true;
    }
    ImGui::EndDisabled();

    bool depthWrite = (material.flags & MaterialNoDepthWrite) == 0;
    if (ImGui::Checkbox("Depth Write", &depthWrite))
    {
        material.flags = depthWrite ? (material.flags & ~MaterialNoDepthWrite)
                                    : (material.flags | MaterialNoDepthWrite);
        changed = true;
    }

    if (material.textures[SlotLightmap].texture.valid())
    {
        ImGui::TextColored(ImVec4(0.45f, 0.85f, 0.55f, 1.0f), ICON_MDI_LIGHTBULB_ON " Lightmapped");
        ImGui::TextDisabled("Sun and ambient come from the baked texture, through UV2. Point and "
                           "spot lights still light this surface in real time.");
        ImGui::Separator();
    }

    changed |= ImGui::ColorEdit3("Base Color", &material.params.baseColor.x);
    changed |= ImGui::DragFloat("Roughness", &material.params.surface.x, 0.01f, 0.0f, 1.0f);
    changed |= ImGui::DragFloat("Metallic", &material.params.surface.y, 0.01f, 0.0f, 1.0f);
    float normalStrength = material.params.surface.w > 0.0f ? material.params.surface.w : 1.0f;
    if (ImGui::DragFloat("Normal Strength", &normalStrength, 0.01f, 0.0f, 4.0f))
    {
        material.params.surface.w = normalStrength;
        changed = true;
    }
    float parallaxScale = material.params.custom1.y > 0.0f ? material.params.custom1.y : 0.05f;
    ImGui::BeginDisabled(!(material.flags & MaterialParallax));
    if (ImGui::DragFloat("Parallax Scale", &parallaxScale, 0.001f, 0.0f, 0.2f, "%.3f"))
    {
        material.params.custom1.y = parallaxScale;
        changed = true;
    }
    ImGui::EndDisabled();

    // emissive.w, not the flags above, is what makes this glow rather than
    // just tint: lit.frag adds emissive.rgb * emissive.w straight into the
    // HDR colour (lit.frag:927), so a value past 1 is what clears bloom's
    // threshold and actually blooms - a colour alone never will, same as
    // the sponza demo's own Glow panel drives it.
    changed |= ImGui::ColorEdit3("Emissive", &material.params.emissive.x);
    changed |= ImGui::SliderFloat("Glow Strength", &material.params.emissive.w, 0.0f, 12.0f, "%.1f");
    if (material.params.emissive.w > 0.0f)
        ImGui::TextDisabled("Needs Post Process (bloom) on in the Viewport toolbar to bloom");

    changed |= drawFlagCheckbox("Lit", MaterialLit, material);
    ImGui::SameLine();
    changed |= drawFlagCheckbox("Two Sided", MaterialTwoSided, material);
    ImGui::SameLine();
    changed |= drawFlagCheckbox("Alpha Test", MaterialAlphaTest, material);
    if (material.flags & MaterialAlphaTest)
        changed |= ImGui::SliderFloat("Alpha Cutoff", &material.params.surface.z, 0.0f, 1.0f);

    const bool lightmapped = material.textures[SlotLightmap].texture.valid();

    changed |= drawFlagCheckbox("Cast Shadow", MaterialCastShadow, material);
    ImGui::SameLine();
    ImGui::BeginDisabled(lightmapped);
    changed |= drawFlagCheckbox("Receive Shadow", MaterialReceiveShadow, material);
    ImGui::EndDisabled();
    if (lightmapped && ImGui::IsItemHovered())
        ImGui::SetTooltip("Baked into the lightmap. Sampling the cascades as well would light the "
                         "same sun twice, so the shader skips them entirely.");

    // Opt-in, not implied by Metallic: EnvironmentReflection() is only added
    // to the shaded colour #ifdef HAS_REFLECTION (lit.frag) - a probe is
    // captured from one point, so away from it a box projection only
    // approximates, and every surface paying for that unasked is how a flat
    // floor ends up with the sky pasted on it in a hard-edged patch.
    changed |= drawFlagCheckbox("Reflection", MaterialReflection, material);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Metallic alone reflects nothing - Reflection is what samples the "
                          "environment probe");
    ImGui::SameLine();

    // A different technique from Reflection above: this samples the frame's
    // one planar capture (Renderer::executeReflection(), lit.frag's
    // HAS_MIRROR) instead of the environment cube - exact instead of
    // approximate, but only for a flat surface and only one per frame.
    // Hierarchy > Create > Special Nodes > Mirror sets this up already;
    // exposed here too for turning it on/off or tuning strength by hand.
    changed |= drawFlagCheckbox("Mirror", MaterialMirror, material);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("A flat mirror - exact planar reflection instead of Reflection's "
                          "cubemap approximation, but only one MaterialMirror surface reflects "
                          "per frame (the first one found).");
    if (material.flags & MaterialMirror)
    {
        if (ImGui::SliderFloat("Mirror Strength", &material.params.custom0.x, 0.0f, 1.0f))
            changed = true;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("How much of the shaded colour the reflection replaces, weighted "
                              "by a Fresnel curve so a grazing angle reflects more than a "
                              "face-on one.");

        // custom0.y: Renderer::executeReflection() reads this straight off
        // the winning MaterialMirror instance - only one mirror's reflection
        // texture exists per frame (the "first one found" rule), so its
        // Quality is the only one that matters that frame regardless of how
        // many other Mirror surfaces sit unused in the scene.
        static const f32 kQualityScales[] = {0.25f, 0.5f, 1.0f};
        static const char* kQualityNames[] = {"Low", "Medium", "High"};
        int qualityIndex = 1;
        for (int i = 0; i < IM_ARRAYSIZE(kQualityScales); ++i)
            if (glm::abs(material.params.custom0.y - kQualityScales[i]) < 0.001f)
                qualityIndex = i;
        if (ImGui::Combo("Quality", &qualityIndex, kQualityNames, IM_ARRAYSIZE(kQualityNames)))
        {
            material.params.custom0.y = kQualityScales[qualityIndex];
            changed = true;
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Resolution of the reflection texture, as a fraction of the "
                              "screen. Only matters when this is the one Mirror the scene "
                              "actually reflects through this frame - give High to whichever "
                              "one the camera is pointed at, Low to a background one.");

        if (ImGui::SliderFloat("Bump Strength", &material.params.custom0.z, 0.0f, 0.05f, "%.3f"))
            changed = true;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Distorts the reflection using this material's own Normal map - "
                              "0 is a perfectly flat mirror, higher looks like slightly uneven "
                              "or rippled glass. Needs a Normal texture assigned below to do "
                              "anything.");

        if (material.params.custom0.w <= 0.0f)
            material.params.custom0.w = 1.0f;
        if (ImGui::SliderFloat("Zoom", &material.params.custom0.w, 0.3f, 3.0f, "%.2f"))
            changed = true;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Widens (>1) or narrows (<1) the reflected camera's own frustum, "
                              "which is already fitted to this Mirror's own rectangle - 1 is "
                              "that exact fit. Above 1 buys a little extra room past the edges "
                              "(useful with Bump); below 1 crops in, more distortion at the "
                              "rim either way.");

        if (ImGui::DragFloat("Far Plane", &material.params.custom1.x, 10.0f, 0.0f, 100000.0f,
                             material.params.custom1.x <= 0.0f ? "Auto" : "%.0f"))
            changed = true;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("How far the reflected camera can see. 0 is automatic - twice the "
                              "distance to the mirror, floored at 5000 - which Renderer:: "
                              "executeReflection() has no better guess than since a scene's "
                              "real far plane is not tracked anywhere past the main camera's "
                              "own projection matrix. Set this by hand if the reflection is "
                              "missing anything that should be far behind the mirror.");
    }

    // No auto-attached probe here any more: a probe is its own placeable
    // object (Hierarchy > Create > Special Nodes > Reflection Probe), the
    // way a Camera or a Light is - drop one where a room needs its own
    // capture, parent it under this object or leave it standalone,
    // Scene::resolveNearestProbe() picks whichever wins that comparison.
    if (material.flags & MaterialReflection)
        ImGui::TextDisabled("Reflects the nearest Reflection Probe object, or the scene's "
                            "global one when none is in range.");

    changed |= drawFlagCheckbox("Parallax", MaterialParallax, material);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Offsets the UV by view angle using the Height slot below, before "
                          "Albedo/Normal/Surface sample it - needs a Height texture assigned to "
                          "do anything. Parallax Scale is up with Roughness/Metallic.");
    ImGui::SameLine();
    changed |= drawFlagCheckbox("Metallic-Roughness Map", MaterialMetallicRoughnessMap, material);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Reads the Surface slot below as a glTF-style metallic-roughness "
                          "texture (G = roughness, B = metalness) instead of the legacy "
                          "specular map (R channel, roughness = 1 - specular) - a glTF import's "
                          "own metallicRoughnessTexture wants this on.");

    ImGui::Spacing();
    ImGui::TextUnformatted("UV Transform");
    changed |= ImGui::DragFloat2("Tiling", &material.params.uvTransform.x, 0.01f, -1000.0f,
                                 1000.0f, "%.3f");
    changed |= ImGui::DragFloat2("Offset", &material.params.uvTransform.z, 0.01f, -1000.0f,
                                 1000.0f, "%.3f");

    ImGui::Spacing();
    ImGui::TextDisabled("Drag a file from Assets onto a slot");
    changed |= drawTextureSlot(app, "Albedo", SlotAlbedo, material);
    ImGui::Spacing();
    changed |= drawTextureSlot(app, "Normal", SlotNormal, material);
    ImGui::Spacing();
    changed |= drawTextureSlot(app, "Surface", SlotSurface, material);
    ImGui::Spacing();
    changed |= drawTextureSlot(app, "Emissive", SlotEmissive, material);
    ImGui::Spacing();
    changed |= drawTextureSlot(app, "Height", SlotHeight, material);
    ImGui::Spacing();
    changed |= drawTextureSlot(app, "Lightmap", SlotLightmap, material);

    if (ImGui::Button("Clear Textures", ImVec2(-FLT_MIN, 0.0f)))
    {
        for (u32 slot = 0; slot < MaterialSlotCount; ++slot)
            material.textures[slot] = MaterialTexture();
        changed = true;
    }
    // Worth saying plainly, because it is the one thing that makes a metal
    // read as painted stone rather than as metal: F0 is mix(0.04, albedo,
    // metallic) per pixel (lit.frag), so at metallic 1 the albedo texture
    // tints the mirror itself. A flat Base Color is what gives a clean one -
    // the sponza mirror ball carries no albedo map for exactly this reason.
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Empties every texture slot. At high Metallic the albedo texture "
                          "tints the reflection itself, so a flat Base Color is what makes a "
                          "clean mirror.");

    if (changed)
        material.paramsDirty = true;
    return changed;
}

} // namespace Radion
