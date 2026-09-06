#include "PCH.h"

#include "panels/AnimationPanel.h"

#include "Animation.h"
#include "EditorApplication.h"
#include "GameObject.h"
#include "Log.h"

#include <IconsMaterialDesignIcons.h>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <imgui.h>

namespace Radion
{

AnimationPanel::AnimationPanel(EditorApplication& app) : EditorPanel("Animation", app)
{
}

void AnimationPanel::onImGui()
{
    GameObject* object = app().selection().resolve(app().scene());
    Animator* animator = object ? object->getComponent<Animator>() : nullptr;

    // Selection moved off whatever this panel had in pose-edit mode - drop
    // it back to normal playback rather than leaving it frozen off-screen
    // with no UI left pointed at it.
    if (mEditingAnimator && mEditingAnimator != animator)
    {
        mEditingAnimator->setPoseEditMode(false);
        mEditingAnimator = nullptr;
        app().animationPoseTarget() = EditorApplication::AnimationPoseTarget();
    }

    if (!animator)
    {
        ImGui::TextDisabled("Select an object with an Animator component to scrub or pose its "
                            "animation.");
        return;
    }
    if (!animator->bound())
    {
        ImGui::TextDisabled("Animator has no animation set bound.");
        return;
    }

    drawPlayback(*animator);
    ImGui::Separator();
    drawPoseEditor(*animator);
}

void AnimationPanel::drawPlayback(Animator& animator)
{
    const AnimationSet* set = Animations().get(animator.animationSet());
    if (!set)
        return;

    // Pick-a-clip first, transport controls (Pause/Loop/Scrub) for whatever
    // ends up playing second, right below each other rather than Loop
    // sitting above the list it has no effect on until something is
    // actually playing.
    AnimationLayer* layer = animator.layerCount() > 0 ? &animator.layer(0) : nullptr;

    // Animator::update() re-samples bind pose every frame before layering
    // clips on top, so stopping every layer (and dropping pose-edit if it
    // was on) IS the bind pose - no separate "reset" path needed.
    bool anyPlaying = animator.poseEditMode();
    for (u32 i = 0; i < animator.layerCount() && !anyPlaying; ++i)
        anyPlaying = !animator.layer(i).current().empty();
    ImGui::BeginDisabled(!anyPlaying);
    if (ImGui::Button(ICON_MDI_HUMAN " Bind Pose"))
    {
        for (u32 i = 0; i < animator.layerCount(); ++i)
            animator.layer(i).stop();
        if (animator.poseEditMode())
        {
            animator.setPoseEditMode(false);
            mEditingAnimator = nullptr;
            app().animationPoseTarget() = EditorApplication::AnimationPoseTarget();
        }
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Stops every layer (and pose editing) - the model returns to its "
                          "skeleton's bind pose.");

    ImGui::TextUnformatted("Clips");
    ImGui::BeginChild("AnimationPanelClips", ImVec2(0.0f, 100.0f), true);
    for (const AnimationClip& clip : set->clips)
    {
        ImGui::PushID(&clip);
        // Play/Stop, one button - the same toggle any media player uses,
        // rather than a separate always-there Play per row plus one lone
        // Stop below that only ever talks about layer 0's clip.
        const bool isThisClip = layer && layer->current() == clip.name();
        if (ImGui::Button(isThisClip ? ICON_MDI_STOP : ICON_MDI_PLAY))
        {
            if (isThisClip)
                layer->stop();
            else
                animator.play(clip.name(), mLoop ? PlayMode::Loop : PlayMode::Once);
        }
        ImGui::SameLine();
        ImGui::TextUnformatted(clip.name().c_str());
        ImGui::PopID();
    }
    ImGui::EndChild();

    if (!layer || layer->current().empty())
        return;
    bool paused = layer->paused();
    if (ImGui::Checkbox(ICON_MDI_PAUSE " Pause", &paused))
        layer->setPaused(paused);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Freezes this clip exactly where it is (unlike Stop, it stays "
                          "selected) - Scrub below only holds still while this is on, "
                          "otherwise the next frame just keeps playing past wherever you "
                          "dragged it.");
    ImGui::SameLine();
    ImGui::Checkbox("Loop", &mLoop);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Off plays the clip once and holds its last frame instead of "
                          "restarting - applies next time you click Play, not to what is "
                          "already playing.");

    // wrappedTime(), not time() - time() is the raw elapsed seconds
    // Animator::update() blends against, and keeps climbing for as long as a
    // Loop clip keeps looping (16s into a clip that lasts 2s, e.g.) instead
    // of resetting each pass, which reads as broken here and puts the scrub
    // slider below permanently pinned past its own max.
    float time = layer->wrappedTime();
    ImGui::Text("%s  %.2f / %.2fs", layer->current().c_str(), static_cast<double>(time),
               static_cast<double>(layer->duration()));
    if (ImGui::SliderFloat("Scrub", &time, 0.0f, glm::max(layer->duration(), 0.001f)))
    {
        layer->seek(time);
        // Dragging without Pause on would just have the next frame march
        // straight past the dragged position - scrubbing implies "hold this
        // frame still while I look at it", so turn Pause on for them rather
        // than make them find the checkbox first.
        layer->setPaused(true);
    }

    ImGui::SetNextItemWidth(70.0f);
    ImGui::DragFloat("FPS", &mFps, 0.5f, 1.0f, 240.0f, "%.0f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Only converts the Frame field to/from seconds for display - clips "
                          "are always sampled by seconds regardless, this changes nothing about "
                          "playback itself.");
    ImGui::SameLine();
    const int frameCount = static_cast<int>(std::lround(layer->duration() * mFps));
    int frame = static_cast<int>(std::lround(time * mFps));
    ImGui::SetNextItemWidth(120.0f);
    if (ImGui::DragInt("Frame", &frame, 1.0f, 0, glm::max(frameCount, 0)))
    {
        layer->seek(static_cast<f32>(frame) / glm::max(mFps, 0.0001f));
        layer->setPaused(true);
    }
}

// The one always-visible control here: the primary action up front, and
// everything it unlocks tucked behind CollapsingHeaders below rather than
// flowing loose in one long column.
void AnimationPanel::drawPoseEditor(Animator& animator)
{
    const Skeleton* skeleton = animator.skeleton();
    if (!skeleton)
        return;

    bool editing = animator.poseEditMode();
    if (ImGui::Checkbox("Edit Pose", &editing))
    {
        animator.setPoseEditMode(editing);
        mEditingAnimator = editing ? &animator : nullptr;
        EditorApplication::AnimationPoseTarget& target = app().animationPoseTarget();
        target = EditorApplication::AnimationPoseTarget();
        target.active = editing;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Freezes clip playback on this Animator so a bone rotated (or an IK "
                          "chain's target dragged) in the Viewport sticks instead of being "
                          "overwritten by the next frame of playback.");
    if (!editing)
        return;

    EditorApplication::AnimationPoseTarget& target = app().animationPoseTarget();

    if (ImGui::CollapsingHeader("Bones", ImGuiTreeNodeFlags_DefaultOpen))
        drawBones(*skeleton, target);
}

void AnimationPanel::drawBones(const Skeleton& skeleton,
                               EditorApplication::AnimationPoseTarget& target)
{
    ImGui::TextUnformatted("Bones");
    ImGui::BeginChild("AnimationPanelBones", ImVec2(0.0f, 150.0f), true);
    for (u32 i = 0; i < skeleton.boneCount(); ++i)
    {
        ImGui::PushID(static_cast<int>(i));
        const bool selected = target.bone == static_cast<s32>(i);
        if (ImGui::Selectable(skeleton.bone(i).name.c_str(), selected))
        {
            target.bone = static_cast<s32>(i);
            target.ikChain = -1;
        }
        ImGui::PopID();
    }
    ImGui::EndChild();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Selecting a bone points the viewport gizmo at it. IK chains live in "
                          "the Dope Sheet, which is where posing and keyframing happen.");
}

} // namespace Radion
