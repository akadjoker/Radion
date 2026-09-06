#include "PCH.h"

#include "PathPool.h"

#include "Log.h"

namespace Radion::AI
{

PathPool::PathPool()
{
    mSlots.resize(InitialSlotCount);
    mFreeList.reserve(InitialSlotCount);
    for (u32 i = InitialSlotCount; i-- > 0;)
        mFreeList.push_back(i);
}

PathPool& PathPool::getSingleton()
{
    static PathPool instance;
    return instance;
}

u32 PathPool::makeHandle(u32 slotIndex, u16 generation)
{
    return (static_cast<u32>(generation) << 16) | (slotIndex & 0xFFFFu);
}

u32 PathPool::slotIndexOf(u32 handle)
{
    return handle & 0xFFFFu;
}

u16 PathPool::generationOf(u32 handle)
{
    return static_cast<u16>(handle >> 16);
}

u32 PathPool::acquire()
{
    u32 slotIndex;
    if (!mFreeList.empty())
    {
        slotIndex = mFreeList.back();
        mFreeList.pop_back();
    }
    else
    {
        slotIndex = static_cast<u32>(mSlots.size());
        mSlots.emplace_back();
        if (mSlots.size() > LeakWarningThreshold && !mLeakWarned)
        {
            mLeakWarned = true;
            Log::warning("PathPool: %u slots in use - a script is likely leaking "
                         "path handles (missing path_release())",
                         static_cast<u32>(mSlots.size()));
        }
    }

    Slot& slot = mSlots[slotIndex];
    slot.free = false;
    slot.path.clear();
    return makeHandle(slotIndex, slot.generation);
}

void PathPool::release(u32 handle)
{
    const u32 slotIndex = slotIndexOf(handle);
    if (slotIndex >= mSlots.size())
        return;
    Slot& slot = mSlots[slotIndex];
    if (slot.free || slot.generation != generationOf(handle))
        return;

    slot.free = true;
    slot.path.clear();
    ++slot.generation;
    mFreeList.push_back(slotIndex);
}

std::vector<glm::vec3>& PathPool::points(u32 handle)
{
    static std::vector<glm::vec3> empty;
    const u32 slotIndex = slotIndexOf(handle);
    if (slotIndex >= mSlots.size())
        return empty;
    Slot& slot = mSlots[slotIndex];
    if (slot.free || slot.generation != generationOf(handle))
        return empty;
    return slot.path;
}

u32 PathPool::pointCount(u32 handle) const
{
    const u32 slotIndex = slotIndexOf(handle);
    if (slotIndex >= mSlots.size())
        return 0;
    const Slot& slot = mSlots[slotIndex];
    if (slot.free || slot.generation != generationOf(handle))
        return 0;
    return static_cast<u32>(slot.path.size());
}

bool PathPool::valid(u32 handle) const
{
    const u32 slotIndex = slotIndexOf(handle);
    if (slotIndex >= mSlots.size())
        return false;
    const Slot& slot = mSlots[slotIndex];
    return !slot.free && slot.generation == generationOf(handle);
}

void PathPool::clear()
{
    // Slots keep counting their generations up rather than starting over, and
    // none is ever dropped: wiping a generation back to zero - or discarding a
    // slot the pool would later grow back into with a fresh one - would let a
    // handle from before the clear validate against a reissued slot and read a
    // route that is not its own, the one thing the generation exists to stop.
    // So this frees the point buffers and hands every slot back, and the slot
    // count stays at the peak the scene actually reached.
    for (Slot& slot : mSlots)
    {
        if (!slot.free)
            ++slot.generation;
        slot.free = true;
        slot.path.clear();
        slot.path.shrink_to_fit();
    }

    mFreeList.clear();
    mFreeList.reserve(mSlots.size());
    for (usize i = mSlots.size(); i-- > 0;)
        mFreeList.push_back(static_cast<u32>(i));
    mLeakWarned = false;
}

} // namespace Radion::AI
