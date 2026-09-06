#include "PCH.h"

#include "NavMeshSurface.h"

#include "AssetManager.h"
#include "GameObject.h"
#include "MeshRenderer.h"
#include "Scene.h"

#include <chrono>

namespace Radion
{

NavMeshSurface::NavMeshSurface() : Component(Type)
{
}

AI::NavMeshConfig& NavMeshSurface::config()
{
    return mConfig;
}

const AI::NavMeshConfig& NavMeshSurface::config() const
{
    return mConfig;
}

bool NavMeshSurface::built() const
{
    return mNavMesh.valid();
}

const AI::NavMesh& NavMeshSurface::navMesh() const
{
    return mNavMesh;
}

f32 NavMeshSurface::lastBuildMilliseconds() const
{
    return mLastBuildMilliseconds;
}

void NavMeshSurface::addSource(GameObject* object)
{
    if (!object)
        return;
    addSourceId(object->id());
}

void NavMeshSurface::addSourceId(u64 id)
{
    if (id == 0)
        return;
    for (const u64 existing : mSourceIds)
        if (existing == id)
            return;
    mSourceIds.push_back(id);
}

void NavMeshSurface::removeSource(u32 index)
{
    if (index >= mSourceIds.size())
        return;
    mSourceIds.erase(mSourceIds.begin() + index);
}

u32 NavMeshSurface::sourceCount() const
{
    return static_cast<u32>(mSourceIds.size());
}

u64 NavMeshSurface::sourceId(u32 index) const
{
    return index < mSourceIds.size() ? mSourceIds[index] : 0;
}

void NavMeshSurface::clearSources()
{
    mSourceIds.clear();
}

void NavMeshSurface::setGroundSeed(const glm::vec3& worldPosition)
{
    mGroundSeed = worldPosition;
    mGroundSeedSet = true;
}

const glm::vec3& NavMeshSurface::groundSeed() const
{
    return mGroundSeed;
}

bool NavMeshSurface::saveNavData(const std::string& filename)
{
    if (!mNavMesh.save(filename))
        return false;
    mNavDataFile = filename;
    return true;
}

bool NavMeshSurface::loadNavData(const std::string& filename)
{
    if (!mNavMesh.load(filename))
        return false;
    mNavDataFile = filename;
    return true;
}

const std::string& NavMeshSurface::navDataFile() const
{
    return mNavDataFile;
}

// Reads one object's MeshRenderer, bakes its vertices through its OWN
// global transform (Recast works in one space, and each source is drawn
// through its own transform, not the surface owner's), and appends the
// result into `out` - indices offset by the vertex count `out` already
// holds, so a second source's triangles keep pointing at its own vertices
// instead of the first source's.
static bool appendSourceGeometry(GameObject& object, MeshData& out)
{
    MeshRenderer* renderer = object.getComponent<MeshRenderer>();
    if (!renderer)
    {
        Log::warning("NavMeshSurface: source '%s' has no MeshRenderer, skipped",
                     object.name().c_str());
        return false;
    }

    MeshData source;
    if (!Assets().buildMeshData(Assets().meshDesc(renderer->mesh()), source) ||
        source.indices.size() < 3)
    {
        Log::warning("NavMeshSurface: could not read mesh data on source '%s', skipped",
                     object.name().c_str());
        return false;
    }

    const glm::mat4 transform = object.globalTransform();
    const u32 vertexOffset = static_cast<u32>(out.positions.size());
    out.positions.reserve(out.positions.size() + source.positions.size());
    for (const glm::vec3& position : source.positions)
        out.positions.push_back(glm::vec3(transform * glm::vec4(position, 1.0f)));

    out.indices.reserve(out.indices.size() + source.indices.size());
    for (const u32 index : source.indices)
        out.indices.push_back(index + vertexOffset);

    return true;
}

bool NavMeshSurface::build()
{
    const auto started = std::chrono::steady_clock::now();

    GameObject* object = owner();
    if (!object)
    {
        Log::error("NavMeshSurface: has no owner to bake from");
        return false;
    }

    MeshData meshData;
    u32 sourcesContributed = 0;
    if (mSourceIds.empty())
    {
        if (appendSourceGeometry(*object, meshData))
            ++sourcesContributed;
    }
    else
    {
        Scene* scene = object->scene();
        for (const u64 sourceId : mSourceIds)
        {
            GameObject* source = scene ? scene->findGameObject(sourceId) : nullptr;
            if (!source)
            {
                Log::warning("NavMeshSurface: source id %llu on '%s' no longer resolves, skipped",
                            static_cast<unsigned long long>(sourceId), object->name().c_str());
                continue;
            }
            if (appendSourceGeometry(*source, meshData))
                ++sourcesContributed;
        }
    }

    if (sourcesContributed == 0)
    {
        Log::error("NavMeshSurface: no source gave readable geometry to bake on '%s'",
                   object->name().c_str());
        return false;
    }

    // Recast indexes with signed ints; meshes store unsigned.
    std::vector<s32> indices(meshData.indices.begin(), meshData.indices.end());

    const glm::vec3 seed = mGroundSeedSet ? mGroundSeed : object->globalPosition();
    const bool ok =
        mNavMesh.build(&meshData.positions[0].x, static_cast<s32>(meshData.positions.size()),
                       indices.data(), static_cast<s32>(indices.size() / 3), mConfig, &seed);

    const auto finished = std::chrono::steady_clock::now();
    mLastBuildMilliseconds =
        std::chrono::duration<f32, std::milli>(finished - started).count();

    if (ok)
        Log::info("NavMeshSurface: baked '%s' from %u source(s) in %.1f ms (%zu surface triangles)",
                  object->name().c_str(), sourcesContributed,
                  static_cast<f64>(mLastBuildMilliseconds),
                  mNavMesh.debugTriangles().size() / 3);
    else
        Log::error("NavMeshSurface: bake failed on '%s'", object->name().c_str());
    return ok;
}

} // namespace Radion
