#ifndef RADION_EDITOR_SELECTION_H
#define RADION_EDITOR_SELECTION_H

#include "Types.h"

#include <string>
#include <vector>

namespace Radion
{
class Scene;
class GameObject;

// An inspector reference field waiting for the next Hierarchy click to fill
// it in. Dragging a row onto the field only works when the object is already
// visible in the tree and the whole gesture happens in one go; picking is
// what covers the rest, since selecting the row to browse for would drop the
// inspected object out of the selection and take the field off screen with
// it.
//
// The field arms the request with an id of its own making and reads the
// result back on a later frame, so requester and result travel together and
// two fields on screen at once cannot swallow each other's pick.
class ObjectPickRequest
{
public:
    // `owner` is the object whose inspector holds the field: the request is
    // dropped as soon as that object stops being the selected one, so a pick
    // can never outlive the panel that asked for it.
    void arm(u64 requesterId, u64 ownerId, const std::string& label);
    void cancel();
    bool armed() const;
    bool armedFor(u64 requesterId) const;
    u64 requesterId() const;
    const std::string& label() const;

    // Hierarchy side: true when a click should fill a field instead of
    // changing the selection.
    void deliver(u64 objectId);

    // Field side: the object clicked since the request was armed, or 0.
    // Reading it clears the result, so the value is consumed exactly once.
    u64 takeResult(u64 requesterId);

    // Called every frame with the object the inspector is showing. Drops a
    // request whose field is no longer on screen (selection moved on, or the
    // owner was destroyed).
    void validate(u64 selectedId);

private:
    u64 mRequesterId = 0;
    u64 mOwnerId = 0;
    u64 mResult = 0;
    std::string mLabel;
};

class EditorSelection
{
public:
    void select(u64 objectId);
    void clear();
    bool hasSelection() const;
    u64 selectedId() const;

    // Multi-selection, for operations that act on a set rather than on one
    // object - deleting a batch of markers, say. The primary selection
    // (selectedId()) is always the last one added and stays what the
    // inspector and the gizmo drive, so nothing single-object had to learn
    // about sets.
    void toggle(u64 objectId);
    bool isSelected(u64 objectId) const;
    const std::vector<u64>& selectedIds() const;
    usize count() const;

    GameObject* resolve(Scene& scene) const;

private:
    u64 mSelectedId = 0;
    std::vector<u64> mSelectedIds;
};

} // namespace Radion

#endif // RADION_EDITOR_SELECTION_H
