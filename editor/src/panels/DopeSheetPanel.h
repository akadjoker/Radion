#ifndef RADION_DOPE_SHEET_PANEL_H
#define RADION_DOPE_SHEET_PANEL_H

#include "EditorPanel.h"
#include "ImDopeSheet.h"
#include "ImGuiFileDialog.h"
#include "Skeleton.h"

#include <string>
#include <vector>

namespace Radion
{
class Animator;

// Keyframe editing for the clip being authored: the skeleton's bones down the
// left, their keys on a time axis to the right. Edits the same clip the
// Animation panel records poses into, so the two are two views of one thing.
class DopeSheetPanel final : public EditorPanel
{
public:
    explicit DopeSheetPanel(EditorApplication& app);
    void onImGui() override;

    // The clip both this and the Animation panel author. Held here because
    // this is the panel that edits its keys; the Animation panel writes poses
    // into it through app().authoringClip().
    AnimationClip& clip();
    void setSkeleton(const Skeleton* skeleton);

private:
    // Bone rows in hierarchy order, which is the order the tree draws and the
    // order a depth-based collapse needs.
    struct Row
    {
        s32 bone = -1;
        u32 depth = 0;
        bool hasChildren = false;
        std::string label;
    };

    void rebuildRows(const Skeleton& skeleton);
    void drawToolbar(Animator& animator, const Skeleton& skeleton);
    void drawIKChains(Animator& animator, const Skeleton& skeleton);
    void applyActions(Animator& animator, const ImDopeSheet::Actions& actions);
    void insertKey(Animator& animator, s32 bone, f32 time);

    std::vector<Row> mRows;
    ImDopeSheet::State mState;

    // Which skeleton mRows was built from, so a selection change rebuilds it
    // rather than drawing another rig's bone names.
    const Skeleton* mRowSkeleton = nullptr;

    // Set while this panel has handed the viewport gizmo over to a bone or an
    // IK target. The viewport draws no object transform gizmo at all while
    // that is on, so it has to be given back the moment posing stops.
    bool mPosing = false;
    Animator* mPosingAnimator = nullptr;

    f32 mTime = 0.0f;
    f32 mFps = 30.0f;
    bool mShowOnlyAnimated = false;
    char mFilter[64] = {};

    ImGuiFileDialog mSaveDialog;
    bool mSavePending = false;
    char mClipName[64] = "NewClip";
};
} // namespace Radion

#endif // RADION_DOPE_SHEET_PANEL_H
