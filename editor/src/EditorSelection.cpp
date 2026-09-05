#include "PCH.h"

#include "EditorSelection.h"

#include "Scene.h"

#include <algorithm>

namespace Radion
{

void ObjectPickRequest::arm(u64 requesterId, u64 ownerId, const std::string& label)
{
    mRequesterId = requesterId;
    mOwnerId = ownerId;
    mResult = 0;
    mLabel = label;
}

void ObjectPickRequest::cancel()
{
    mRequesterId = 0;
    mOwnerId = 0;
    mResult = 0;
    mLabel.clear();
}

bool ObjectPickRequest::armed() const
{
    return mRequesterId != 0;
}

bool ObjectPickRequest::armedFor(u64 requesterId) const
{
    return mRequesterId != 0 && mRequesterId == requesterId;
}

u64 ObjectPickRequest::requesterId() const
{
    return mRequesterId;
}

const std::string& ObjectPickRequest::label() const
{
    return mLabel;
}

void ObjectPickRequest::deliver(u64 objectId)
{
    if (mRequesterId == 0 || objectId == 0)
        return;
    mResult = objectId;
}

u64 ObjectPickRequest::takeResult(u64 requesterId)
{
    if (mResult == 0 || mRequesterId != requesterId)
        return 0;
    const u64 picked = mResult;
    cancel();
    return picked;
}

void ObjectPickRequest::validate(u64 selectedId)
{
    if (mRequesterId != 0 && mOwnerId != selectedId)
        cancel();
}

void EditorSelection::select(u64 objectId)
{
    mSelectedId = objectId;
    mSelectedIds.clear();
    if (objectId != 0)
        mSelectedIds.push_back(objectId);
}

void EditorSelection::toggle(u64 objectId)
{
    if (objectId == 0)
        return;
    const auto found = std::find(mSelectedIds.begin(), mSelectedIds.end(), objectId);
    if (found != mSelectedIds.end())
    {
        mSelectedIds.erase(found);
        // Dropping the primary hands that role to whatever is still selected,
        // so the inspector never ends up pointed at nothing while a set is
        // still highlighted.
        if (mSelectedId == objectId)
            mSelectedId = mSelectedIds.empty() ? 0 : mSelectedIds.back();
        return;
    }
    mSelectedIds.push_back(objectId);
    mSelectedId = objectId;
}

bool EditorSelection::isSelected(u64 objectId) const
{
    return objectId != 0 &&
           std::find(mSelectedIds.begin(), mSelectedIds.end(), objectId) != mSelectedIds.end();
}

const std::vector<u64>& EditorSelection::selectedIds() const
{
    return mSelectedIds;
}

usize EditorSelection::count() const
{
    return mSelectedIds.size();
}

void EditorSelection::clear()
{
    mSelectedId = 0;
    mSelectedIds.clear();
}

bool EditorSelection::hasSelection() const
{
    return mSelectedId != 0;
}

u64 EditorSelection::selectedId() const
{
    return mSelectedId;
}

GameObject* EditorSelection::resolve(Scene& scene) const
{
    return mSelectedId != 0 ? scene.findGameObject(mSelectedId) : nullptr;
}

} // namespace Radion
