#pragma once

// ImDopeSheet - a keyframe dope sheet: a collapsible row tree on the left, a
// keyframe timeline on the right, sharing one vertical scroll.
//
// The widget knows nothing about what a row is. It asks the interface for a
// row count, each row's name, depth and key times, and reports back what the
// user did to them. Anything with a hierarchy and keys on a time axis can
// implement it - a skeleton's bones, a material's animated properties.
//
// Nothing behind the interface is ever written to: an edit comes back in
// Actions for the caller to apply, so it can record undo around it.

#include <vector>

namespace ImDopeSheet
{

enum Options
{
    OptionNone = 0,
    OptionChangeFrame = 1 << 0, // dragging the ruler or the playhead scrubs
    OptionMoveKeys = 1 << 1,    // keys can be dragged along the time axis
    OptionSelect = 1 << 2,      // keys can be clicked and box-selected
    OptionEditAll = OptionChangeFrame | OptionMoveKeys | OptionSelect
};

// One key, identified by what it is rather than by an index into a track the
// caller may re-sort between frames.
struct Key
{
    int row = -1;
    float time = 0.0f;
};

// What the user did this frame. Every field describes an edit still to be
// applied by the caller.
struct Actions
{
    bool frameChanged = false;
    float frame = 0.0f;

    // A key drag that ended this frame: every selected key moves by this.
    bool keysMoved = false;
    float frameDelta = 0.0f;

    bool deleteSelected = false;
    bool insertAtPlayhead = false;
    int insertRow = -1; // the row aimed at, -1 for every selected key's row

    bool selectionChanged = false;

    // The row whose name was clicked in the tree this frame, -1 for none.
    // What lets a caller point a gizmo at whatever the row stands for.
    int activatedRow = -1;
};

struct SheetInterface
{
    virtual ~SheetInterface() {}

    virtual int GetRowCount() const = 0;
    virtual const char* GetRowLabel(int row) const = 0;

    // Indent level, so the tree draws a hierarchy. 0 is a root.
    virtual int GetRowDepth(int /*row*/) const { return 0; }
    // A row with children can be collapsed: the widget then hides the rows
    // after it that are deeper than it is.
    virtual bool RowHasChildren(int /*row*/) const { return false; }

    // The keys on one row. Called every frame, so this should hand back a
    // view into the caller's own storage rather than build a copy.
    virtual void GetRowKeys(int row, const float** times, int* count) const = 0;

    // Rows the caller has filtered out are skipped entirely.
    virtual bool IsRowVisible(int /*row*/) const { return true; }

    // Tint for a row's keys as an ImGui packed colour; 0 takes the default.
    virtual unsigned int GetRowColor(int /*row*/) const { return 0; }

    virtual float GetFrameMin() const = 0;
    virtual float GetFrameMax() const = 0;
};

// Persistent view state: the caller keeps one of these per sheet across
// frames, and the widget writes zoom, scroll, collapse and selection into it.
struct State
{
    float viewStart = 0.0f;
    float viewEnd = 2.0f;
    float treeWidth = 260.0f;

    // How far the rows are scrolled down, in pixels. Shared by the tree and
    // the tracks, which is what keeps a bone's name beside its own keys.
    float scrollY = 0.0f;

    std::vector<Key> selection;
    std::vector<int> collapsed; // row indices the user has folded shut

    // The row the caller has pointed its own selection at, highlighted so the
    // sheet agrees with whatever the gizmo is on. -1 for none.
    int activeRow = -1;

    // True while a drag is in flight, with how far it has moved so far, so
    // the keys can be drawn where they are being dragged to before the move
    // is committed.
    bool dragging = false;
    float dragDelta = 0.0f;

    bool isSelected(int row, float time) const;
    bool isCollapsed(int row) const;
    void setCollapsed(int row, bool value);
    void clearSelection();
};

// Draws the sheet into the space left in the current window. `frame` is the
// playhead, in the same units as the interface's frame range. Returns true
// when `actions` carries something for the caller to apply.
bool DopeSheet(SheetInterface* sheet, State* state, float frame, float fps, int options,
               Actions* actions);

} // namespace ImDopeSheet
