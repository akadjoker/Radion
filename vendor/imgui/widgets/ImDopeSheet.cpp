#include "ImDopeSheet.h"

#ifndef IMGUI_DEFINE_MATH_OPERATORS
#define IMGUI_DEFINE_MATH_OPERATORS
#endif
#include "imgui.h"
#include "imgui_internal.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ImDopeSheet
{

namespace
{

constexpr float kRowHeight = 20.0f;
constexpr float kRulerHeight = 24.0f;
constexpr float kKeyRadius = 5.0f;
// Deliberately tight: a finger chain is six levels deep on a Mixamo rig, and
// a wider step would push its name off the tree before the name is even read.
constexpr float kIndentWidth = 9.0f;
constexpr float kMinTreeWidth = 120.0f;
constexpr float kSplitterWidth = 4.0f;
constexpr float kScrollbarWidth = 10.0f;
// The time axis starts a key's width inside the tracks, so a key on the first
// frame is drawn whole instead of being halved by the splitter.
constexpr float kTimeMargin = 8.0f;
constexpr float kPickSlop = 6.0f;      // pixels around a key that still hit it
constexpr float kMinVisibleSpan = 0.05f;

const ImU32 kColorRuler = IM_COL32(28, 30, 34, 255);
const ImU32 kColorTree = IM_COL32(34, 36, 41, 255);
const ImU32 kColorTrack = IM_COL32(40, 42, 48, 255);
const ImU32 kColorTrackAlt = IM_COL32(44, 46, 53, 255);
const ImU32 kColorGrid = IM_COL32(58, 61, 68, 255);
const ImU32 kColorGridStrong = IM_COL32(78, 82, 92, 255);
const ImU32 kColorKey = IM_COL32(226, 192, 108, 255);
const ImU32 kColorKeySelected = IM_COL32(255, 244, 214, 255);
const ImU32 kColorKeyOutline = IM_COL32(20, 20, 24, 255);
const ImU32 kColorPlayhead = IM_COL32(232, 96, 88, 255);
const ImU32 kColorText = IM_COL32(206, 210, 218, 255);
const ImU32 kColorTextDim = IM_COL32(138, 143, 152, 255);
const ImU32 kColorSplitter = IM_COL32(60, 63, 70, 255);
const ImU32 kColorBox = IM_COL32(120, 170, 240, 60);
const ImU32 kColorBoxOutline = IM_COL32(140, 190, 255, 180);
const ImU32 kColorActiveRow = IM_COL32(92, 130, 190, 90);
const ImU32 kColorScrollTrack = IM_COL32(26, 28, 32, 255);
const ImU32 kColorScrollThumb = IM_COL32(78, 82, 92, 255);
const ImU32 kColorScrollThumbHot = IM_COL32(112, 118, 130, 255);
const ImU32 kColorTreeFadeOut = IM_COL32(34, 36, 41, 0); // kColorTree, transparent

float timeToX(float time, float viewStart, float viewEnd, float x0, float width)
{
    const float span = viewEnd - viewStart;
    if (span <= 0.0f)
        return x0;
    return x0 + (time - viewStart) / span * width;
}

float xToTime(float x, float viewStart, float viewEnd, float x0, float width)
{
    if (width <= 0.0f)
        return viewStart;
    return viewStart + (x - x0) / width * (viewEnd - viewStart);
}

// The step between ruler labels: the smallest 1/2/5 x 10^n that keeps them
// from colliding at the current zoom.
float niceStep(float span, float width, float minPixels)
{
    if (width <= 0.0f || span <= 0.0f)
        return 1.0f;
    const float rough = span * minPixels / width;
    const float magnitude = std::pow(10.0f, std::floor(std::log10(rough)));
    const float normalized = rough / magnitude;
    float step = 10.0f;
    if (normalized <= 1.0f)
        step = 1.0f;
    else if (normalized <= 2.0f)
        step = 2.0f;
    else if (normalized <= 5.0f)
        step = 5.0f;
    return step * magnitude;
}

// Rows the tree actually shows: everything not filtered out by the caller and
// not hidden underneath a collapsed parent. A collapsed row hides the rows
// after it until one appears at its own depth or shallower.
void gatherVisible(SheetInterface* sheet, const State* state, ImVector<int>& out)
{
    out.clear();
    const int count = sheet->GetRowCount();
    int hideBelowDepth = -1;
    for (int row = 0; row < count; ++row)
    {
        const int depth = sheet->GetRowDepth(row);
        if (hideBelowDepth >= 0)
        {
            if (depth > hideBelowDepth)
                continue;
            hideBelowDepth = -1;
        }
        if (sheet->RowHasChildren(row) && state->isCollapsed(row))
            hideBelowDepth = depth;
        if (!sheet->IsRowVisible(row))
            continue;
        out.push_back(row);
    }
}

void drawKeyDiamond(ImDrawList* draw, ImVec2 center, float radius, ImU32 fill)
{
    const ImVec2 points[4] = {
        ImVec2(center.x, center.y - radius),
        ImVec2(center.x + radius, center.y),
        ImVec2(center.x, center.y + radius),
        ImVec2(center.x - radius, center.y),
    };
    draw->AddConvexPolyFilled(points, 4, fill);
    draw->AddPolyline(points, 4, kColorKeyOutline, ImDrawFlags_Closed, 1.0f);
}

} // namespace

bool State::isSelected(int row, float time) const
{
    for (const Key& key : selection)
        if (key.row == row && std::fabs(key.time - time) < 1e-4f)
            return true;
    return false;
}

bool State::isCollapsed(int row) const
{
    for (int folded : collapsed)
        if (folded == row)
            return true;
    return false;
}

void State::setCollapsed(int row, bool value)
{
    for (size_t i = 0; i < collapsed.size(); ++i)
    {
        if (collapsed[i] != row)
            continue;
        if (!value)
            collapsed.erase(collapsed.begin() + static_cast<ptrdiff_t>(i));
        return;
    }
    if (value)
        collapsed.push_back(row);
}

void State::clearSelection()
{
    selection.clear();
}

bool DopeSheet(SheetInterface* sheet, State* state, float frame, float fps, int options,
               Actions* actions)
{
    if (!sheet || !state || !actions)
        return false;

    *actions = Actions();

    ImDrawList* draw = ImGui::GetWindowDrawList();
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const ImVec2 size = ImGui::GetContentRegionAvail();
    if (size.x <= kMinTreeWidth + 40.0f || size.y <= kRulerHeight + kRowHeight)
        return false;

    ImVector<int> visible;
    gatherVisible(sheet, state, visible);

    state->treeWidth = ImClamp(state->treeWidth, kMinTreeWidth, size.x - 80.0f);
    const float treeX = origin.x;
    const float splitterX = origin.x + state->treeWidth;
    const float tracksX = origin.x + state->treeWidth + kSplitterWidth;
    const float rowsY = origin.y + kRulerHeight;
    const float rowsHeight = size.y - kRulerHeight;
    // The scrollbar's lane is reserved whether or not it is drawn, so rows do
    // not reflow by ten pixels the moment one bone is filtered in or out.
    const float tracksWidth = origin.x + size.x - tracksX - kScrollbarWidth;
    const float timeX = tracksX + kTimeMargin;
    const float timeWidth = ImMax(tracksWidth - kTimeMargin * 2.0f, 1.0f);

    if (state->viewEnd - state->viewStart < kMinVisibleSpan)
        state->viewEnd = state->viewStart + kMinVisibleSpan;

    // One invisible button over the whole widget claims the interactions the
    // child scroll region would otherwise eat.
    ImGui::InvisibleButton("##dopesheet", size, ImGuiButtonFlags_MouseButtonLeft |
                                                    ImGuiButtonFlags_MouseButtonRight |
                                                    ImGuiButtonFlags_MouseButtonMiddle);
    const bool hovered = ImGui::IsItemHovered();
    const ImVec2 mouse = ImGui::GetIO().MousePos;
    const bool overTracks = hovered && mouse.x >= tracksX;
    const bool overRuler = hovered && mouse.y < rowsY;

    draw->AddRectFilled(ImVec2(treeX, origin.y), ImVec2(treeX + state->treeWidth, origin.y + size.y),
                        kColorTree);
    draw->AddRectFilled(ImVec2(tracksX, origin.y),
                        ImVec2(origin.x + size.x - kScrollbarWidth, rowsY), kColorRuler);
    // A line under the ruler and one down the splitter: without them the
    // header and the tree read as one unseparated block.
    draw->AddLine(ImVec2(tracksX, rowsY - 0.5f),
                  ImVec2(origin.x + size.x - kScrollbarWidth, rowsY - 0.5f), kColorGridStrong);

    // ── zoom and pan ──────────────────────────────────────────────────────
    if (overTracks)
    {
        const float wheel = ImGui::GetIO().MouseWheel;
        if (wheel != 0.0f)
        {
            // Zoom about the cursor, so the frame under it stays put.
            const float anchor = xToTime(mouse.x, state->viewStart, state->viewEnd, timeX,
                                         timeWidth);
            const float scale = wheel > 0.0f ? 0.85f : 1.0f / 0.85f;
            state->viewStart = anchor + (state->viewStart - anchor) * scale;
            state->viewEnd = anchor + (state->viewEnd - anchor) * scale;
            if (state->viewEnd - state->viewStart < kMinVisibleSpan)
                state->viewEnd = state->viewStart + kMinVisibleSpan;
        }
        if (ImGui::IsMouseDragging(ImGuiMouseButton_Middle))
        {
            const float delta = ImGui::GetIO().MouseDelta.x / timeWidth *
                                (state->viewEnd - state->viewStart);
            state->viewStart -= delta;
            state->viewEnd -= delta;
        }
    }

    // There is no frame before the first one: pan and zoom slide the window
    // back rather than showing time the clip cannot have.
    if (state->viewStart < 0.0f)
    {
        state->viewEnd -= state->viewStart;
        state->viewStart = 0.0f;
    }

    const float viewStart = state->viewStart;
    const float viewEnd = state->viewEnd;

    // ── ruler ─────────────────────────────────────────────────────────────
    draw->PushClipRect(ImVec2(tracksX, origin.y), ImVec2(tracksX + tracksWidth, origin.y + size.y),
                       true);
    const float step = niceStep(viewEnd - viewStart, timeWidth, 64.0f);
    const float firstTick = std::floor(viewStart / step) * step;
    for (float t = firstTick; t <= viewEnd; t += step)
    {
        const float x = timeToX(t, viewStart, viewEnd, timeX, timeWidth);
        draw->AddLine(ImVec2(x, origin.y + kRulerHeight * 0.5f), ImVec2(x, origin.y + size.y),
                      kColorGrid);
        char label[32];
        // Frames read better than seconds on a dope sheet, which is what an
        // animator scrubs in.
        std::snprintf(label, sizeof(label), "%d", static_cast<int>(std::lround(t * fps)));
        draw->AddText(ImVec2(x + 3.0f, origin.y + 4.0f), kColorTextDim, label);
    }
    // Half-steps, unlabelled, to read spacing between the numbers.
    for (float t = firstTick; t <= viewEnd; t += step * 0.5f)
    {
        const float x = timeToX(t, viewStart, viewEnd, timeX, timeWidth);
        draw->AddLine(ImVec2(x, origin.y + kRulerHeight - 5.0f),
                      ImVec2(x, origin.y + kRulerHeight), kColorGridStrong);
    }
    draw->PopClipRect();

    // ── rows ──────────────────────────────────────────────────────────────
    // Stops short of the scrollbar's lane, so a row's banding does not run
    // underneath it.
    draw->PushClipRect(ImVec2(origin.x, rowsY),
                       ImVec2(origin.x + size.x - kScrollbarWidth, origin.y + size.y), true);

    // Scroll: the wheel over the tree side moves the rows, the wheel over the
    // tracks zooms the time axis instead (handled above), which is what an
    // animator expects from either half.
    const float contentHeight = static_cast<float>(visible.Size) * kRowHeight;
    const float maxScroll = ImMax(0.0f, contentHeight - rowsHeight);
    if (hovered && !overTracks && !overRuler)
        state->scrollY -= ImGui::GetIO().MouseWheel * kRowHeight * 3.0f;
    // Shift+wheel scrolls the rows from over the tracks too, since that is
    // where the cursor spends most of its time.
    if (overTracks && ImGui::GetIO().KeyShift)
        state->scrollY -= ImGui::GetIO().MouseWheel * kRowHeight * 3.0f;
    state->scrollY = ImClamp(state->scrollY, 0.0f, maxScroll);

    const int firstRow = static_cast<int>(state->scrollY / kRowHeight);
    const int rowsFitting = static_cast<int>(rowsHeight / kRowHeight) + 2;
    const int lastRow = ImMin(visible.Size, firstRow + rowsFitting);
    // What the first drawn row is offset by, so scrolling moves smoothly
    // rather than jumping a whole row at a time.
    const float rowOffset = state->scrollY - static_cast<float>(firstRow) * kRowHeight;

    int hoveredRow = -1;
    if (hovered && mouse.y >= rowsY)
    {
        const int index = static_cast<int>((mouse.y - rowsY + state->scrollY) / kRowHeight);
        if (index >= 0 && index < visible.Size)
            hoveredRow = index;
    }

    for (int i = firstRow; i < lastRow; ++i)
    {
        const int row = visible[i];
        const float y = rowsY + static_cast<float>(i - firstRow) * kRowHeight - rowOffset;
        const ImU32 band = (i & 1) ? kColorTrackAlt : kColorTrack;
        draw->AddRectFilled(ImVec2(tracksX, y), ImVec2(tracksX + tracksWidth, y + kRowHeight),
                            band);
        if (row == state->activeRow)
            draw->AddRectFilled(ImVec2(treeX, y), ImVec2(origin.x + size.x, y + kRowHeight),
                                kColorActiveRow);
        else if (i == hoveredRow)
            draw->AddRectFilled(ImVec2(treeX, y), ImVec2(origin.x + size.x, y + kRowHeight),
                                IM_COL32(255, 255, 255, 10));

        // Tree side: fold arrow, indent, label.
        const float indent = 6.0f + static_cast<float>(sheet->GetRowDepth(row)) * kIndentWidth;
        if (sheet->RowHasChildren(row))
        {
            const bool folded = state->isCollapsed(row);
            const ImVec2 arrowCenter(treeX + indent + 4.0f, y + kRowHeight * 0.5f);
            const float r = 3.5f;
            ImVec2 a, b, c;
            if (folded)
            {
                a = ImVec2(arrowCenter.x - r * 0.6f, arrowCenter.y - r);
                b = ImVec2(arrowCenter.x - r * 0.6f, arrowCenter.y + r);
                c = ImVec2(arrowCenter.x + r * 0.8f, arrowCenter.y);
            }
            else
            {
                a = ImVec2(arrowCenter.x - r, arrowCenter.y - r * 0.6f);
                b = ImVec2(arrowCenter.x + r, arrowCenter.y - r * 0.6f);
                c = ImVec2(arrowCenter.x, arrowCenter.y + r * 0.8f);
            }
            draw->AddTriangleFilled(a, b, c, kColorTextDim);

            if (hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left) &&
                mouse.x >= treeX + indent - 2.0f && mouse.x <= treeX + indent + 14.0f &&
                mouse.y >= y && mouse.y < y + kRowHeight)
                state->setCollapsed(row, !folded);
        }
        // Clipped to the tree's own half: a deep bone's name is cut off at
        // the splitter instead of running across the keys.
        const float labelX = treeX + indent + 14.0f;
        draw->PushClipRect(ImVec2(treeX, y), ImVec2(splitterX, y + kRowHeight), true);
        draw->AddText(ImVec2(labelX, y + 3.0f), kColorText, sheet->GetRowLabel(row));
        draw->PopClipRect();

        // A name that did not fit gets a fade over its last few pixels, so a
        // cut-off word reads as cut off rather than as the name itself.
        const float labelWidth = ImGui::CalcTextSize(sheet->GetRowLabel(row)).x;
        if (labelX + labelWidth > splitterX - 2.0f)
        {
            const float fadeStart = ImMax(labelX, splitterX - 18.0f);
            draw->AddRectFilledMultiColor(ImVec2(fadeStart, y), ImVec2(splitterX, y + kRowHeight),
                                          kColorTreeFadeOut, kColorTree, kColorTree,
                                          kColorTreeFadeOut);
        }
    }

    // ── keys ──────────────────────────────────────────────────────────────
    const float dragOffset = state->dragging ? state->dragDelta : 0.0f;
    for (int i = firstRow; i < lastRow; ++i)
    {
        const int row = visible[i];
        const float y = rowsY + static_cast<float>(i - firstRow) * kRowHeight - rowOffset +
                        kRowHeight * 0.5f;

        const float* times = nullptr;
        int keyCount = 0;
        sheet->GetRowKeys(row, &times, &keyCount);
        if (!times)
            continue;

        const unsigned int rowColor = sheet->GetRowColor(row);
        for (int k = 0; k < keyCount; ++k)
        {
            const bool selected = state->isSelected(row, times[k]);
            const float drawTime = selected ? times[k] + dragOffset : times[k];
            if (drawTime < viewStart - 0.05f || drawTime > viewEnd + 0.05f)
                continue;
            const float x = timeToX(drawTime, viewStart, viewEnd, timeX, timeWidth);
            const ImU32 fill = selected ? kColorKeySelected : (rowColor ? rowColor : kColorKey);
            drawKeyDiamond(draw, ImVec2(x, y), kKeyRadius, fill);
        }
    }

    // ── playhead ──────────────────────────────────────────────────────────
    if (frame >= viewStart && frame <= viewEnd)
    {
        const float x = timeToX(frame, viewStart, viewEnd, timeX, timeWidth);
        draw->AddLine(ImVec2(x, origin.y + 2.0f), ImVec2(x, origin.y + size.y), kColorPlayhead,
                      1.5f);
        draw->AddTriangleFilled(ImVec2(x - 5.0f, origin.y + 2.0f), ImVec2(x + 5.0f, origin.y + 2.0f),
                                ImVec2(x, origin.y + 10.0f), kColorPlayhead);
    }
    draw->PopClipRect();

    // ── scrollbar ─────────────────────────────────────────────────────────
    // Drawn only when there is something to scroll to, so a rig whose bones
    // all fit shows no furniture it does not need.
    if (maxScroll > 0.0f)
    {
        const float barX = origin.x + size.x - kScrollbarWidth;
        draw->AddRectFilled(ImVec2(barX, rowsY), ImVec2(barX + kScrollbarWidth, origin.y + size.y),
                            kColorScrollTrack);
        const float thumbHeight = ImMax(24.0f, rowsHeight * (rowsHeight / contentHeight));
        const float thumbY = rowsY + (rowsHeight - thumbHeight) * (state->scrollY / maxScroll);
        const bool overThumb = hovered && mouse.x >= barX;
        draw->AddRectFilled(ImVec2(barX + 1.0f, thumbY),
                            ImVec2(barX + kScrollbarWidth - 1.0f, thumbY + thumbHeight),
                            overThumb ? kColorScrollThumbHot : kColorScrollThumb, 3.0f);

        static bool draggingScroll = false;
        if (overThumb && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
            draggingScroll = true;
        if (draggingScroll)
        {
            const float travel = rowsHeight - thumbHeight;
            if (travel > 0.0f)
                state->scrollY += ImGui::GetIO().MouseDelta.y / travel * maxScroll;
            state->scrollY = ImClamp(state->scrollY, 0.0f, maxScroll);
            if (!ImGui::IsMouseDown(ImGuiMouseButton_Left))
                draggingScroll = false;
        }
    }

    // ── splitter ──────────────────────────────────────────────────────────
    draw->AddRectFilled(ImVec2(splitterX, origin.y),
                        ImVec2(splitterX + kSplitterWidth, origin.y + size.y), kColorSplitter);
    const bool overSplitter = hovered && mouse.x >= splitterX - 2.0f &&
                              mouse.x <= splitterX + kSplitterWidth + 2.0f;
    if (overSplitter)
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
    static bool draggingSplitter = false;
    if (overSplitter && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
        draggingSplitter = true;
    if (draggingSplitter)
    {
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
        state->treeWidth = ImClamp(mouse.x - origin.x, kMinTreeWidth, size.x - 80.0f);
        if (!ImGui::IsMouseDown(ImGuiMouseButton_Left))
            draggingSplitter = false;
    }

    // ── interaction ───────────────────────────────────────────────────────
    // Picking a key: the nearest one within slop of the cursor on the row
    // under it, which is what lets a click land on a diamond rather than
    // needing a pixel-exact hit.
    int pickedRow = -1;
    float pickedTime = 0.0f;
    if (overTracks && hoveredRow >= 0 && !draggingSplitter)
    {
        const int row = visible[hoveredRow];
        const float* times = nullptr;
        int keyCount = 0;
        sheet->GetRowKeys(row, &times, &keyCount);
        float best = kPickSlop;
        for (int k = 0; times && k < keyCount; ++k)
        {
            const float x = timeToX(times[k], viewStart, viewEnd, timeX, timeWidth);
            const float distance = std::fabs(x - mouse.x);
            if (distance < best)
            {
                best = distance;
                pickedRow = row;
                pickedTime = times[k];
            }
        }
    }
    if (pickedRow >= 0)
        ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);

    static bool boxSelecting = false;
    static ImVec2 boxStart;

    if ((options & OptionChangeFrame) && overRuler && mouse.x >= tracksX &&
        (ImGui::IsMouseClicked(ImGuiMouseButton_Left) ||
         ImGui::IsMouseDragging(ImGuiMouseButton_Left)))
    {
        actions->frameChanged = true;
        actions->frame = ImMax(0.0f, xToTime(mouse.x, viewStart, viewEnd, timeX, timeWidth));
    }

    if ((options & OptionSelect) && overTracks && !overRuler && !draggingSplitter &&
        ImGui::IsMouseClicked(ImGuiMouseButton_Left))
    {
        const bool additive = ImGui::GetIO().KeyCtrl || ImGui::GetIO().KeyShift;
        if (pickedRow >= 0)
        {
            const bool already = state->isSelected(pickedRow, pickedTime);
            if (!additive && !already)
                state->clearSelection();
            if (additive && already)
            {
                for (size_t s = 0; s < state->selection.size(); ++s)
                {
                    if (state->selection[s].row != pickedRow ||
                        std::fabs(state->selection[s].time - pickedTime) >= 1e-4f)
                        continue;
                    state->selection.erase(state->selection.begin() + static_cast<ptrdiff_t>(s));
                    break;
                }
            }
            else if (!already)
            {
                Key key;
                key.row = pickedRow;
                key.time = pickedTime;
                state->selection.push_back(key);
            }
            actions->selectionChanged = true;
        }
        else
        {
            if (!additive)
            {
                state->clearSelection();
                actions->selectionChanged = true;
            }
            boxSelecting = true;
            boxStart = mouse;
        }
    }

    // Dragging selected keys along the time axis.
    if ((options & OptionMoveKeys) && !boxSelecting && !draggingSplitter && !state->dragging &&
        pickedRow >= 0 && !state->selection.empty() &&
        ImGui::IsMouseDragging(ImGuiMouseButton_Left, 2.0f))
    {
        state->dragging = true;
        state->dragDelta = 0.0f;
    }
    if (state->dragging)
    {
        const float delta = ImGui::GetIO().MouseDelta.x / timeWidth * (viewEnd - viewStart);
        state->dragDelta += delta;
        // Clamped against the earliest key in the selection, so a group drag
        // keeps its spacing instead of piling every key up on zero.
        float earliest = 0.0f;
        bool haveEarliest = false;
        for (const Key& key : state->selection)
            if (!haveEarliest || key.time < earliest)
                earliest = key.time, haveEarliest = true;
        if (haveEarliest && earliest + state->dragDelta < 0.0f)
            state->dragDelta = -earliest;
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
        if (!ImGui::IsMouseDown(ImGuiMouseButton_Left))
        {
            if (std::fabs(state->dragDelta) > 1e-5f)
            {
                actions->keysMoved = true;
                actions->frameDelta = state->dragDelta;
            }
            state->dragging = false;
            state->dragDelta = 0.0f;
        }
    }

    // Box select: everything inside the rectangle joins the selection.
    if (boxSelecting)
    {
        draw->AddRectFilled(boxStart, mouse, kColorBox);
        draw->AddRect(boxStart, mouse, kColorBoxOutline);
        if (!ImGui::IsMouseDown(ImGuiMouseButton_Left))
        {
            const float minX = ImMin(boxStart.x, mouse.x);
            const float maxX = ImMax(boxStart.x, mouse.x);
            const float minY = ImMin(boxStart.y, mouse.y);
            const float maxY = ImMax(boxStart.y, mouse.y);
            for (int i = 0; i < visible.Size; ++i)
            {
                const float y = rowsY + static_cast<float>(i - firstRow) * kRowHeight - rowOffset +
                                kRowHeight * 0.5f;
                if (y < minY || y > maxY)
                    continue;
                const int row = visible[i];
                const float* times = nullptr;
                int keyCount = 0;
                sheet->GetRowKeys(row, &times, &keyCount);
                for (int k = 0; times && k < keyCount; ++k)
                {
                    const float x = timeToX(times[k], viewStart, viewEnd, timeX, timeWidth);
                    if (x < minX || x > maxX || state->isSelected(row, times[k]))
                        continue;
                    Key key;
                    key.row = row;
                    key.time = times[k];
                    state->selection.push_back(key);
                    actions->selectionChanged = true;
                }
            }
            boxSelecting = false;
        }
    }

    // A click on the tree side names the row: the caller points its own
    // selection at it, which is what puts a gizmo on the bone a row stands
    // for. The fold arrow is excluded, having already been handled above.
    if (hovered && hoveredRow >= 0 && mouse.x < splitterX && mouse.y >= rowsY &&
        ImGui::IsMouseClicked(ImGuiMouseButton_Left))
    {
        const int row = visible[hoveredRow];
        const float indent = 6.0f + static_cast<float>(sheet->GetRowDepth(row)) * kIndentWidth;
        if (!sheet->RowHasChildren(row) || mouse.x > treeX + indent + 14.0f)
            actions->activatedRow = row;
    }

    if (hovered && !state->selection.empty() && ImGui::IsKeyPressed(ImGuiKey_Delete))
        actions->deleteSelected = true;
    if (hovered && ImGui::IsKeyPressed(ImGuiKey_I))
    {
        actions->insertAtPlayhead = true;
        actions->insertRow = hoveredRow >= 0 ? visible[hoveredRow] : -1;
    }

    return actions->frameChanged || actions->keysMoved || actions->deleteSelected ||
           actions->insertAtPlayhead || actions->selectionChanged || actions->activatedRow >= 0;
}

} // namespace ImDopeSheet
