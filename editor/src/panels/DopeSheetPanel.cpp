#include "PCH.h"

#include "panels/DopeSheetPanel.h"

#include "Animation.h"
#include "EditorApplication.h"
#include "GameObject.h"
#include "Log.h"

#include <IconsMaterialDesignIcons.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <imgui.h>

namespace Radion
{

namespace
{

constexpr f32 kKeyEpsilon = 1e-4f;

// The part of a bone name worth showing: everything after the exporter's own
// armature prefix, so a column of "mixamorig:" does not eat the tree's width.
std::string displayName(const std::string& name)
{
    const usize colon = name.rfind(':');
    return colon == std::string::npos ? name : name.substr(colon + 1);
}

bool containsNoCase(const std::string& haystack, const char* needle)
{
    if (!needle || !*needle)
        return true;
    const usize needleLength = std::strlen(needle);
    if (haystack.size() < needleLength)
        return false;
    for (usize start = 0; start + needleLength <= haystack.size(); ++start)
    {
        usize i = 0;
        for (; i < needleLength; ++i)
            if (std::tolower(static_cast<unsigned char>(haystack[start + i])) !=
                std::tolower(static_cast<unsigned char>(needle[i])))
                break;
        if (i == needleLength)
            return true;
    }
    return false;
}

// Bridges the clip to the widget: one row per bone, keys read straight out of
// the bone's track. Built per frame around references that outlive the draw
// call, so nothing is copied.
class ClipSheet final : public ImDopeSheet::SheetInterface
{
public:
    ClipSheet(const std::vector<std::string>& labels, const std::vector<s32>& bones,
              const std::vector<u32>& depths, const std::vector<bool>& hasChildren,
              const std::vector<bool>& visible, const AnimationClip& clip)
        : mLabels(labels), mBones(bones), mDepths(depths), mHasChildren(hasChildren),
          mVisible(visible), mClip(clip)
    {
    }

    int GetRowCount() const override
    {
        return static_cast<int>(mBones.size());
    }
    const char* GetRowLabel(int row) const override
    {
        return mLabels[static_cast<usize>(row)].c_str();
    }
    int GetRowDepth(int row) const override
    {
        return static_cast<int>(mDepths[static_cast<usize>(row)]);
    }
    bool RowHasChildren(int row) const override
    {
        return mHasChildren[static_cast<usize>(row)];
    }
    bool IsRowVisible(int row) const override
    {
        return mVisible[static_cast<usize>(row)];
    }

    void GetRowKeys(int row, const float** times, int* count) const override
    {
        *times = nullptr;
        *count = 0;
        const s32 bone = mBones[static_cast<usize>(row)];
        for (const BoneTrack& track : mClip.tracks())
        {
            if (track.bone != bone || track.times.empty())
                continue;
            *times = track.times.data();
            *count = static_cast<int>(track.times.size());
            return;
        }
    }

    float GetFrameMin() const override
    {
        return 0.0f;
    }
    float GetFrameMax() const override
    {
        return mClip.duration();
    }

private:
    const std::vector<std::string>& mLabels;
    const std::vector<s32>& mBones;
    const std::vector<u32>& mDepths;
    const std::vector<bool>& mHasChildren;
    const std::vector<bool>& mVisible;
    const AnimationClip& mClip;
};

bool boneHasTrack(const AnimationClip& clip, s32 bone)
{
    for (const BoneTrack& track : clip.tracks())
        if (track.bone == bone && !track.times.empty())
            return true;
    return false;
}

} // namespace

DopeSheetPanel::DopeSheetPanel(EditorApplication& app) : EditorPanel("Dope Sheet", app)
{
}

AnimationClip& DopeSheetPanel::clip()
{
    return app().authoringClip();
}

void DopeSheetPanel::setSkeleton(const Skeleton* skeleton)
{
    mRowSkeleton = skeleton;
    if (skeleton)
        rebuildRows(*skeleton);
    else
        mRows.clear();
}

void DopeSheetPanel::rebuildRows(const Skeleton& skeleton)
{
    mRows.clear();
    mRows.reserve(skeleton.boneCount());

    // Depth-first from the roots, so a bone always follows its parent and the
    // widget's depth-based collapse folds a whole limb.
    std::vector<s32> pending;
    for (s32 i = static_cast<s32>(skeleton.boneCount()) - 1; i >= 0; --i)
        if (skeleton.bone(static_cast<u32>(i)).parent < 0)
            pending.push_back(i);

    std::vector<u32> depths(skeleton.boneCount(), 0);
    while (!pending.empty())
    {
        const s32 bone = pending.back();
        pending.pop_back();

        Row row;
        row.bone = bone;
        row.depth = depths[static_cast<usize>(bone)];
        row.label = displayName(skeleton.bone(static_cast<u32>(bone)).name);
        mRows.push_back(row);

        const usize firstChild = pending.size();
        for (s32 i = static_cast<s32>(skeleton.boneCount()) - 1; i >= 0; --i)
        {
            if (skeleton.bone(static_cast<u32>(i)).parent != bone)
                continue;
            depths[static_cast<usize>(i)] = row.depth + 1;
            pending.push_back(i);
        }
        mRows.back().hasChildren = pending.size() > firstChild;
    }
}

void DopeSheetPanel::onImGui()
{
    GameObject* object = app().selection().resolve(app().scene());
    Animator* animator = object ? object->getComponent<Animator>() : nullptr;
    if (!animator || !animator->bound())
    {
        ImGui::TextDisabled("Select an object with a bound Animator to edit its keyframes.");
        return;
    }

    const Skeleton* skeleton = animator->skeleton();
    if (!skeleton || skeleton->empty())
    {
        ImGui::TextDisabled("The bound animation set has no skeleton.");
        return;
    }

    if (skeleton != mRowSkeleton)
        setSkeleton(skeleton);

    // The viewport hands the whole gizmo over to bone posing while this is
    // active, so it stays on only as long as this panel is actually posing
    // something. Left set, every object in the scene loses its move/rotate
    // gizmo.
    if (mPosing && (!animator->poseEditMode() || animator != mPosingAnimator))
    {
        app().animationPoseTarget() = EditorApplication::AnimationPoseTarget();
        mPosing = false;
        mPosingAnimator = nullptr;
    }

    drawToolbar(*animator, *skeleton);

    // Collapsed by default: keys are what this panel is open for most of the
    // time, and a chain is set up once and then dragged in the viewport.
    if (ImGui::CollapsingHeader(ICON_MDI_VECTOR_POLYLINE " IK Chains"))
        drawIKChains(*animator, *skeleton);

    ImGui::Separator();

    AnimationClip& authoring = clip();

    // The widget's interface wants parallel arrays it can index by row; they
    // are rebuilt per frame because the filter and the animated-only toggle
    // both change which rows survive.
    std::vector<std::string> labels;
    std::vector<s32> bones;
    std::vector<u32> depths;
    std::vector<bool> hasChildren;
    std::vector<bool> visible;
    labels.reserve(mRows.size());
    bones.reserve(mRows.size());
    depths.reserve(mRows.size());
    hasChildren.reserve(mRows.size());
    visible.reserve(mRows.size());
    for (const Row& row : mRows)
    {
        labels.push_back(row.label);
        bones.push_back(row.bone);
        depths.push_back(row.depth);
        hasChildren.push_back(row.hasChildren);
        const bool matchesFilter = containsNoCase(row.label, mFilter);
        const bool animated = !mShowOnlyAnimated || boneHasTrack(authoring, row.bone);
        visible.push_back(matchesFilter && animated);
    }

    ClipSheet sheet(labels, bones, depths, hasChildren, visible, authoring);

    // The Animation panel and the viewport point at bones too; the highlighted
    // row follows whatever they picked, so both views agree on what is
    // selected.
    const EditorApplication::AnimationPoseTarget& target = app().animationPoseTarget();
    mState.activeRow = -1;
    if (target.bone >= 0)
        for (usize i = 0; i < mRows.size(); ++i)
            if (mRows[i].bone == target.bone)
            {
                mState.activeRow = static_cast<int>(i);
                break;
            }

    ImDopeSheet::Actions actions;
    if (ImDopeSheet::DopeSheet(&sheet, &mState, mTime, mFps, ImDopeSheet::OptionEditAll, &actions))
        applyActions(*animator, actions);
}

void DopeSheetPanel::drawToolbar(Animator& animator, const Skeleton& skeleton)
{
    AnimationClip& authoring = clip();

    // The other panel names the same clip, so the field follows whatever the
    // clip is called unless this one is being typed into right now.
    if (!ImGui::IsAnyItemActive() && authoring.name() != mClipName)
        std::snprintf(mClipName, sizeof(mClipName), "%s", authoring.name().c_str());

    // The clip carries the name as it is typed, rather than only picking it up
    // on New or Save As - the name is the clip's, and both panels show it.
    ImGui::SetNextItemWidth(140.0f);
    if (ImGui::InputText("##clipname", mClipName, sizeof(mClipName)))
        authoring.setName(mClipName);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Name this clip is saved and played under.");

    ImGui::SameLine();
    if (ImGui::Button(ICON_MDI_FILE_PLUS " New"))
    {
        app().recordUndo();
        authoring = AnimationClip();
        authoring.setName(mClipName);
        mState.clearSelection();
        mTime = 0.0f;
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Discards every key and starts an empty clip.");

    ImGui::SameLine();
    ImGui::SetNextItemWidth(90.0f);
    ImGui::DragFloat("Time", &mTime, 0.02f, 0.0f, 3600.0f, "%.2fs");

    ImGui::SameLine();
    ImGui::SetNextItemWidth(70.0f);
    ImGui::DragFloat("FPS", &mFps, 1.0f, 1.0f, 240.0f, "%.0f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Only converts the ruler's frame numbers - clips are sampled in "
                          "seconds either way.");

    ImGui::SameLine();
    if (ImGui::Button(ICON_MDI_KEY_PLUS " Key All"))
    {
        app().recordUndo();
        const std::vector<LocalPose>& pose = animator.localPose();
        for (u32 bone = 0; bone < skeleton.boneCount() && bone < pose.size(); ++bone)
            authoring.setKeyframe(static_cast<s32>(bone), mTime, pose[bone]);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Bakes every bone's current pose into a key at Time - a full pose "
                          "snapshot, the way an animator blocks out a frame.");

    ImGui::SameLine();
    if (ImGui::Button(ICON_MDI_CONTENT_SAVE " Save As..."))
    {
        mSaveDialog.Open(ImGuiFileDialog::Mode::SaveFile, RADION_ASSET_DIR,
                         std::string(mClipName) + ".ranim");
        mSavePending = true;
    }
    if (mSavePending && mSaveDialog.Render(RADION_ASSET_DIR, RADION_ASSET_DIR, RADION_ASSET_DIR))
    {
        const ImGuiFileDialog::Result result = mSaveDialog.ConsumeResult();
        mSavePending = false;
        if (result.accepted)
        {
            authoring.setName(mClipName);
            if (RadionSkeletonIO::saveAnimation(result.path.string(), skeleton, authoring))
                Log::info("DopeSheetPanel: saved '%s'", result.path.string().c_str());
            else
                Log::error("DopeSheetPanel: could not save '%s'", result.path.string().c_str());
        }
    }

    // While posing, the viewport gizmo belongs to the bone rather than to any
    // object in the scene - said plainly here, with the way out next to it,
    // because the alternative is a scene whose objects appear to have lost
    // their gizmos for no visible reason.
    if (mPosing)
    {
        ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.35f, 1.0f),
                           ICON_MDI_CURSOR_MOVE " Posing: the viewport gizmo moves the selected "
                                                "bone, not objects.");
        ImGui::SameLine();
        if (ImGui::Button(ICON_MDI_CLOSE " Stop Posing"))
        {
            animator.setPoseEditMode(false);
            app().animationPoseTarget() = EditorApplication::AnimationPoseTarget();
            mPosing = false;
            mPosingAnimator = nullptr;
            mState.activeRow = -1;
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Gives the gizmo back to the scene and lets clip playback drive "
                              "the pose again. The pose itself stays as it is.");
    }

    ImGui::SetNextItemWidth(160.0f);
    ImGui::InputTextWithHint("##filter", ICON_MDI_MAGNIFY " Filter bones", mFilter,
                             sizeof(mFilter));

    ImGui::SameLine();
    ImGui::Checkbox("Animated only", &mShowOnlyAnimated);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Hides every bone with no keys - what makes a three-hundred-bone rig "
                          "readable once only a handful are animated.");

    ImGui::SameLine();
    ImGui::TextDisabled("%d track(s), %.2fs  |  %d selected",
                        static_cast<int>(authoring.tracks().size()),
                        static_cast<double>(authoring.duration()),
                        static_cast<int>(mState.selection.size()));
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Click a key to select, drag to move it, Del to delete, I to key the "
                          "hovered bone. Wheel zooms, middle-drag pans.");
}

void DopeSheetPanel::drawIKChains(Animator& animator, const Skeleton& skeleton)
{
    EditorApplication::AnimationPoseTarget& target = app().animationPoseTarget();

    ImGui::BeginDisabled(target.bone < 0);
    if (ImGui::Button(ICON_MDI_VECTOR_POLYLINE " Add IK Chain"))
    {
        app().recordUndo();
        IKChain chain;
        chain.tipBone = target.bone;
        glm::vec3 modelPosition;
        if (animator.boneGlobalPosition(target.bone, modelPosition) && animator.owner())
            chain.target =
                glm::vec3(animator.owner()->globalTransform() * glm::vec4(modelPosition, 1.0f));
        chain.applyHumanoidConstraints(skeleton);
        target.ikChain = static_cast<s32>(animator.addIKChain(chain));
        // Cleared so the viewport gives this chain a translate gizmo on its
        // target: with a bone still selected the gizmo stays on that bone and
        // rotates it, which is the one thing an IK chain exists to avoid.
        target.bone = -1;
        target.active = true;
        mPosing = true;
        mPosingAnimator = &animator;
        app().markDirty();
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Makes the selected bone the tip of a chain: dragging its target in "
                          "the viewport pulls the bones above it along, so a foot is placed "
                          "rather than a thigh and a knee rotated one at a time.");

    for (u32 i = 0; i < animator.ikChainCount(); ++i)
    {
        IKChain* chain = animator.ikChain(i);
        if (!chain)
            continue;

        // Recomputed here rather than only when a button is pressed: a chain
        // restored from a saved scene carries whatever limits it was built
        // with, and a chain built before its skeleton resolved carries none
        // at all - which lets a straight knee or elbow choose a bad plane.
        const u32 constrained = chain->applyHumanoidConstraints(skeleton);

        const char* tipName =
            chain->tipBone >= 0 && static_cast<u32>(chain->tipBone) < skeleton.boneCount()
                ? skeleton.bone(static_cast<u32>(chain->tipBone)).name.c_str()
                : "?";

        ImGui::PushID(static_cast<int>(i));
        const bool selected = target.ikChain == static_cast<s32>(i);
        char label[128];
        std::snprintf(label, sizeof(label), "%s  (%u bones, %u limited)", tipName, chain->length,
                      constrained);
        if (ImGui::Selectable(label, selected))
        {
            target.ikChain = static_cast<s32>(i);
            target.bone = -1;
            if (!animator.poseEditMode())
                animator.setPoseEditMode(true);
            target.active = true;
            mPosing = true;
            mPosingAnimator = &animator;
        }

        if (selected)
        {
            ImGui::Indent();
            int length = static_cast<int>(chain->length);
            ImGui::SetNextItemWidth(120.0f);
            if (ImGui::DragInt("Bones", &length, 0.1f, 1, static_cast<int>(IKChain::MaxLinks)))
            {
                app().recordUndo();
                chain->length = static_cast<u32>(length);
                app().markDirty();
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("How many bones up from the tip the solver may rotate. Two "
                                  "reaches the knee and the hip from a foot; more lets the "
                                  "spine bend along with it.");

            ImGui::SameLine();
            int iterations = static_cast<int>(chain->iterations);
            ImGui::SetNextItemWidth(120.0f);
            if (ImGui::DragInt("Passes", &iterations, 0.2f, 1, 64))
            {
                app().recordUndo();
                chain->iterations = static_cast<u32>(iterations);
                app().markDirty();
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Solver passes per frame. More follows the target closely and "
                                  "costs more; the limits are spread across all of them.");

            ImGui::SameLine();
            if (ImGui::Button(ICON_MDI_KEY_PLUS " Key Chain"))
            {
                // Every bone the chain rotates, not just the tip: the pose
                // the solver produced lives in those, so keying the tip
                // alone would save none of it.
                app().recordUndo();
                const std::vector<LocalPose>& pose = animator.localPose();
                s32 bone = chain->tipBone >= 0
                               ? skeleton.bone(static_cast<u32>(chain->tipBone)).parent
                               : -1;
                for (u32 link = 0; link < chain->length && bone >= 0; ++link)
                {
                    if (static_cast<usize>(bone) < pose.size())
                        clip().setKeyframe(bone, mTime, pose[static_cast<usize>(bone)]);
                    bone = skeleton.bone(static_cast<u32>(bone)).parent;
                }
                app().markDirty();
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Keys every bone this chain rotates at the current Time - the "
                                  "whole limb the solver posed, not only its tip.");

            ImGui::SameLine();
            if (ImGui::Button(ICON_MDI_DELETE " Remove"))
            {
                app().recordUndo();
                if (animator.removeIKChain(i))
                {
                    target.ikChain = -1;
                    app().markDirty();
                }
                ImGui::Unindent();
                ImGui::PopID();
                break;
            }

            // Says outright when a leg chain has no limits, which is the one
            // state that silently produces a backwards knee.
            if (constrained == 0)
            {
                if (!skeleton.isHumanoid())
                    ImGui::TextColored(ImVec4(0.95f, 0.65f, 0.25f, 1.0f),
                                       ICON_MDI_ALERT " Not a humanoid rig: no knee or elbow "
                                                      "found, so nothing limits this chain.");
                else
                    ImGui::TextColored(ImVec4(0.95f, 0.65f, 0.25f, 1.0f),
                                       ICON_MDI_ALERT " No humanoid joint within %u bones of the "
                                                      "tip - raise Bones to reach one.",
                                       chain->length);
            }
            ImGui::Unindent();
        }
        ImGui::PopID();
    }
}

void DopeSheetPanel::insertKey(Animator& animator, s32 bone, f32 time)
{
    const std::vector<LocalPose>& pose = animator.localPose();
    if (bone < 0 || static_cast<usize>(bone) >= pose.size())
        return;
    clip().setKeyframe(bone, time, pose[static_cast<usize>(bone)]);
}

void DopeSheetPanel::applyActions(Animator& animator, const ImDopeSheet::Actions& actions)
{
    AnimationClip& authoring = clip();

    if (actions.frameChanged)
        mTime = std::max(0.0f, actions.frame);

    // Clicking a bone's name points the viewport gizmo at it, which is what
    // makes the sheet somewhere to pose from rather than only to read. Pose
    // edit mode has to be on for a rotation to survive the next frame of
    // playback, so the click turns it on rather than silently doing nothing.
    if (actions.activatedRow >= 0 && static_cast<usize>(actions.activatedRow) < mRows.size())
    {
        mState.activeRow = actions.activatedRow;
        if (!animator.poseEditMode())
            animator.setPoseEditMode(true);
        EditorApplication::AnimationPoseTarget& target = app().animationPoseTarget();
        target.active = true;
        target.bone = mRows[static_cast<usize>(actions.activatedRow)].bone;
        target.ikChain = -1;
        mPosing = true;
        mPosingAnimator = &animator;
    }

    if (actions.insertAtPlayhead)
    {
        app().recordUndo();
        if (actions.insertRow >= 0 && static_cast<usize>(actions.insertRow) < mRows.size())
            insertKey(animator, mRows[static_cast<usize>(actions.insertRow)].bone, mTime);
        else
            for (const ImDopeSheet::Key& key : mState.selection)
                if (static_cast<usize>(key.row) < mRows.size())
                    insertKey(animator, mRows[static_cast<usize>(key.row)].bone, mTime);
        app().markDirty();
    }

    if (actions.deleteSelected && !mState.selection.empty())
    {
        app().recordUndo();
        for (const ImDopeSheet::Key& key : mState.selection)
        {
            if (static_cast<usize>(key.row) >= mRows.size())
                continue;
            authoring.removeKeyframe(mRows[static_cast<usize>(key.row)].bone, key.time);
        }
        mState.clearSelection();
        app().markDirty();
    }

    if (actions.keysMoved && !mState.selection.empty())
    {
        app().recordUndo();

        // Read every moving key's pose out before writing any of them: a key
        // that lands where another one sat would otherwise be sampled from a
        // clip already half-rewritten.
        struct MovedKey
        {
            s32 bone = -1;
            f32 from = 0.0f;
            f32 to = 0.0f;
            LocalPose pose;
        };
        std::vector<MovedKey> moved;
        moved.reserve(mState.selection.size());
        for (const ImDopeSheet::Key& key : mState.selection)
        {
            if (static_cast<usize>(key.row) >= mRows.size())
                continue;
            MovedKey entry;
            entry.bone = mRows[static_cast<usize>(key.row)].bone;
            entry.from = key.time;
            entry.to = std::max(0.0f, key.time + actions.frameDelta);
            for (const BoneTrack& track : authoring.tracks())
            {
                if (track.bone != entry.bone)
                    continue;
                for (usize i = 0; i < track.times.size(); ++i)
                {
                    if (std::fabs(track.times[i] - entry.from) >= kKeyEpsilon)
                        continue;
                    if (i < track.positions.size())
                        entry.pose.position = track.positions[i];
                    if (i < track.rotations.size())
                        entry.pose.rotation = track.rotations[i];
                    if (i < track.scales.size())
                        entry.pose.scale = track.scales[i];
                    break;
                }
                break;
            }
            moved.push_back(entry);
        }

        for (const MovedKey& entry : moved)
            authoring.removeKeyframe(entry.bone, entry.from);
        for (const MovedKey& entry : moved)
            authoring.setKeyframe(entry.bone, entry.to, entry.pose);

        // The selection follows the keys it was pointed at, so a second drag
        // moves the same ones rather than losing them at their old times.
        for (usize i = 0; i < mState.selection.size() && i < moved.size(); ++i)
            mState.selection[i].time = moved[i].to;

        app().markDirty();
    }
}

} // namespace Radion
