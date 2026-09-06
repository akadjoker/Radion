#ifndef RADION_NAVMESHSURFACE_H
#define RADION_NAVMESHSURFACE_H

#include "Component.h"
#include "NavMesh.h"

#include <string>
#include <vector>

namespace Radion
{

class GameObject;

// Marks its owner's mesh as the ground AI walks on. Attach it to the level
// object in the editor, bake, and everything that navigates queries the
// surface it produced - the walkable floor comes from the geometry itself,
// so nothing has to be placed by hand and no route can leave the mesh.
//
// The build is explicit, never automatic: baking a large level is slow, and
// doing it silently on load (or on every transform tweak) would be paid for
// at the worst possible moment.
class NavMeshSurface final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::NavMeshSurface;

    AI::NavMeshConfig& config();
    const AI::NavMeshConfig& config() const;

    // Extra objects whose MeshRenderer geometry is folded into the same
    // bake, each through its OWN global transform - a level's floor, ramps
    // and platforms usually live in separate objects. An empty list (the
    // default) means build() bakes only the owner's own mesh, unchanged
    // from before this list existed.
    void addSource(GameObject* object);
    // Same as addSource(), but keyed by id and kept even when it resolves to
    // nothing - the scene serializer's way of restoring a reference to an
    // object that may since have been deleted, so a broken source stays
    // visible in the inspector instead of quietly vanishing from the list.
    void addSourceId(u64 id);
    void removeSource(u32 index);
    u32 sourceCount() const;
    u64 sourceId(u32 index) const;
    void clearSources();

    // World-space point build() treats as "definitely ground" - only the
    // surface reachable from here by ordinary walking (polygon adjacency,
    // not height or slope) survives the bake. A roof passes the same
    // walkable-slope test the ground does; without a seed it stays in the
    // surface, an island with no stairs down to it. Defaults to the owner's
    // own position, which is ground level for most levels as authored.
    void setGroundSeed(const glm::vec3& worldPosition);
    const glm::vec3& groundSeed() const;

    // Rebuilds from the source list's MeshRenderers, each baked through its
    // OWN world transform so the surface lands where the level is actually
    // drawn; an empty list falls back to just the owner's MeshRenderer and
    // its own transform. False (and the previous surface released) when no
    // source contributed readable geometry or Recast rejects the result.
    bool build();
    bool built() const;

    const AI::NavMesh& navMesh() const;

    // Seconds the last build() took - what the editor shows to justify
    // keeping the bake explicit.
    f32 lastBuildMilliseconds() const;

    // The built surface's own bytes, not the Recast recipe - skips the
    // whole voxelise/rasterise/contour/poly-mesh pipeline on load. Loading
    // replaces whatever was built; the path is remembered so the scene
    // serializer can ask for it again without the caller repeating it.
    bool saveNavData(const std::string& filename);
    bool loadNavData(const std::string& filename);
    const std::string& navDataFile() const;

private:
    friend class GameObject;

    NavMeshSurface();

    AI::NavMeshConfig mConfig;
    AI::NavMesh mNavMesh;
    f32 mLastBuildMilliseconds = 0.0f;
    std::string mNavDataFile;
    glm::vec3 mGroundSeed = glm::vec3(0.0f);
    bool mGroundSeedSet = false;
    std::vector<u64> mSourceIds;
};

} // namespace Radion

#endif // RADION_NAVMESHSURFACE_H
