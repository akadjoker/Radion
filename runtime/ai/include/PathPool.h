#ifndef RADION_AI_PATH_POOL_H
#define RADION_AI_PATH_POOL_H

#include "Types.h"

#include <deque>
#include <glm/glm.hpp>
#include <vector>

namespace Radion::AI
{

// Reusable storage for NavMesh::findPath() results, so a script that asks
// for a path gets back an integer handle instead of a list of Vec3
// instances - a 40-point route would otherwise cost an ObjArray plus 40
// ObjInstance allocations per query, and a crowd of NPCs replanning every
// few hundred milliseconds turns that into steady GC pressure for no reason:
// the points only need to be read back in order, never mutated by the
// script, so C++-owned storage the caller indexes into is enough.
//
// A handle packs a slot index in its low 16 bits and that slot's generation
// in its high 16 bits. The generation is what makes a stale handle fail
// safely once its slot is handed to someone else: acquire() bumps the
// generation it returns, release() bumps it again, so a script that calls
// path_point() after path_release() (or twice on the same handle) reads
// pointCount() == 0 rather than another agent's route.
//
// Slots live in a std::deque rather than a std::vector: growth only ever
// appends, and a deque never relocates the elements it already holds when it
// grows, so a slot's address stays stable even while acquire() is adding
// more of them - unlike a vector, where a later push_back could reallocate
// and invalidate anything still pointing at an existing slot. The pool never
// shrinks either way: a slot released back to the free list keeps its
// std::vector<glm::vec3>'s capacity for the next path that lands in it.
class PathPool
{
public:
    static PathPool& getSingleton();

    static constexpr u32 InvalidHandle = 0xFFFFFFFFu;

    // Reserves this many slots up front so the common case - a handful of
    // agents replanning - never grows the deque at all. Beyond it, acquire()
    // keeps adding slots rather than recycling one still in use: a scene can
    // legitimately have far more live paths than this at once (one per
    // agent), and stealing a slot out from under its owner would hand some
    // other NPC's route to a script that never released anything.
    static constexpr u32 InitialSlotCount = 16;

    // Past this many slots acquired at once, growth almost certainly means a
    // script is leaking handles rather than a scene legitimately running
    // that many concurrent paths - logged once so the leak is visible
    // without spamming every subsequent acquire().
    static constexpr u32 LeakWarningThreshold = 4096;

    // A free handle if one exists (from the free list or a freshly grown
    // slot), never InvalidHandle - the pool grows rather than fails.
    u32 acquire();
    // No-op on a handle that is already stale (wrong generation) or out of
    // range, so a script calling this twice on the same handle is safe.
    void release(u32 handle);

    // Empty when the handle is stale or out of range - never null, since the
    // slot's own vector is what path_point() reads points out of.
    std::vector<glm::vec3>& points(u32 handle);
    u32 pointCount(u32 handle) const;
    bool valid(u32 handle) const;

    // Releases every slot and resets the pool to its initial capacity. Not
    // needed for correctness - every slot bumps its generation, so handles
    // left over from whatever asked for them already read back empty - only
    // to hand the memory back after a peak that will not repeat.
    void clear();

private:
    PathPool();

    struct Slot
    {
        std::vector<glm::vec3> path;
        u16 generation = 0;
        bool free = true;
    };

    static u32 makeHandle(u32 slotIndex, u16 generation);
    static u32 slotIndexOf(u32 handle);
    static u16 generationOf(u32 handle);

    std::deque<Slot> mSlots;
    std::vector<u32> mFreeList;
    bool mLeakWarned = false;
};

} // namespace Radion::AI

#endif // RADION_AI_PATH_POOL_H
