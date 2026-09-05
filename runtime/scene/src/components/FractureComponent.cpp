#include "PCH.h"

#include "FractureComponent.h"

#include "AssetManager.h"
#include "GameObject.h"
#include "Mesh.h"
#include "MeshRenderer.h"
#include "Scene.h"
#include "SelfDestroy.h"
#include "collision/CollisionShape.h"
#include "dynamics/RigidBody.h"

#include <cstdio>
#include <random>

namespace Radion
{

namespace
{
// shouldCollide() (CollisionFilter.h) is a category/mask test: two bodies
// collide only when each one's mask includes the other's group. Giving every
// shard from one break this bit as its ONLY group - not added to the
// default bit 0 - and clearing the same bit from its mask is what makes
// shard-vs-shard fail that test (neither mask contains the other's group)
// while shard-vs-anything-else still passes (the floor's default group bit
// 0 is still in every shard's mask, and the floor's default mask still
// contains this bit). No central layer registry exists to draw a permanent
// bit from (see CollisionFilter.h), so this one is scoped to Fracture alone.
constexpr u32 kShardGroupBit = 1u << 31;
} // namespace

Fracture::Fracture() : Component(Type, ComponentEventNone)
{
}

Fracture::~Fracture()
{
    clearShards();
}

void Fracture::setCellCount(u32 count)
{
    mCellCount = glm::max(count, 2u);
}

void Fracture::setSeed(u32 seed)
{
    mSeed = seed;
}

void Fracture::setTotalMass(f32 mass)
{
    mTotalMass = glm::max(mass, 0.001f);
}

void Fracture::setImpactImpulse(f32 impulse)
{
    mImpactImpulse = glm::max(impulse, 0.0f);
}

void Fracture::setShardLifetime(f32 seconds)
{
    mShardLifetime = glm::max(seconds, 0.0f);
}

void Fracture::setShardsCollideEachOther(bool collide)
{
    mShardsCollideEachOther = collide;
}

void Fracture::setBakeOnFirstBreak(bool bakeOnFirstBreak)
{
    mBakeOnFirstBreak = bakeOnFirstBreak;
}


// Only a mesh with a recipe has geometry this can read back on the CPU:
// meshData() only ever holds something for a mesh retained at load time (an
// opt-in, process-wide toggle, off by default) and never for a mesh uploaded
// straight from MeshData - so the paths that always work, regardless of
// that toggle, are re-reading the file the desc names or rebuilding the
// procedural primitive the desc describes. Same reasoning as
// SoftBody::ensureBuilt().
bool Fracture::ensureSourceMesh()
{
    if (mSourceMeshAttempted)
        return !mSourceMesh.positions.empty();
    mSourceMeshAttempted = true;

    GameObject* object = owner();
    MeshRenderer* renderer = object ? object->getComponent<MeshRenderer>() : nullptr;
    if (!renderer)
        return false;

    const MeshDesc& desc = Assets().meshDesc(renderer->mesh());
    if (desc.source == MeshSource::None)
        return false;

    if (!Assets().buildMeshData(desc, mSourceMesh) || mSourceMesh.positions.empty())
        return false;

    return true;
}

// Every shard GameObject this component ever spawned is only ever
// referenced from mShardObjects/mShardShapes - Fracture is the one owner,
// so it is the one that has to destroy them. A live shard's RigidBody
// points at the matching entry in mShardShapes with mOwnsShape false (see
// spawnShards()), so the shape can only be freed once that body is no
// longer using it: removeBody() pulls it out of the Scene's simulation
// synchronously (matching Ragdoll::deactivate()'s own order), after which
// nothing reads body->shape() again and the delete below is safe even
// though the GameObject itself is destroyed only at the next
// Scene::flushChanges().
void Fracture::clearShards()
{
    for (GameObject* shardObject : mShardObjects)
    {
        if (!shardObject)
            continue;
        if (Physics::RigidBody* body = shardObject->getComponent<Physics::RigidBody>())
        {
            if (Scene* bodyScene = body->scene())
                bodyScene->removeBody(*body);
            body->setShape(nullptr);
        }
        if (Scene* shardScene = shardObject->scene())
            shardScene->destroy(shardObject);
    }
    for (Physics::ConvexHullShape* shape : mShardShapes)
        delete shape;
    mShardShapes.clear();
    mShards.clear();
    mShardObjects.clear();
}

bool Fracture::bake()
{
    if (!ensureSourceMesh())
        return false;

    AABB localBounds;
    for (const glm::vec3& position : mSourceMesh.positions)
        localBounds.expand(position);
    if (localBounds.empty())
        return false;

    const glm::vec3 center = localBounds.center();
    const glm::vec3 halfExtents = localBounds.extents();

    std::mt19937 rng(mSeed);
    std::uniform_real_distribution<f32> distX(-halfExtents.x, halfExtents.x);
    std::uniform_real_distribution<f32> distY(-halfExtents.y, halfExtents.y);
    std::uniform_real_distribution<f32> distZ(-halfExtents.z, halfExtents.z);

    std::vector<glm::vec3> voronoiPoints;
    voronoiPoints.reserve(mCellCount);
    for (u32 i = 0; i < mCellCount; ++i)
        voronoiPoints.push_back(center + glm::vec3(distX(rng), distY(rng), distZ(rng)));

    clearShards();
    // Re-baking after a break destroys the previously spawned shards
    // outright (see clearShards()) rather than leaving them orphaned -
    // restoring the original object is the explicit counterpart to that,
    // so a second bake()/doBreak() pair looks identical to the first.
    if (mBroken)
    {
        if (GameObject* object = owner())
        {
            if (Physics::RigidBody* body = object->getComponent<Physics::RigidBody>())
                body->setEnabled(true);
            object->setActive(true);
        }
        mBroken = false;
    }
    Geometry::VoronoiShatter::shatter(mSourceMesh.positions, voronoiPoints, mShards);
    mShardObjects.resize(mShards.size(), nullptr);
    return !mShards.empty();
}

// Triangulates one shard's convex faces into a MeshData the asset manager
// can upload - a half-edge fan walk over ConvexHullComputer's own topology,
// ported from examples/zombie_night/main.cpp's buildShardMeshData(). Flat
// per-face normals: a fracture facet is exactly that, flat, and sharing a
// smoothed normal across two facets meeting at a hard edge would light the
// break like it was never there.
static void buildShardMeshData(const Geometry::Shard& shard, const glm::vec3& scale,
                               MeshData& outData)
{
    outData.clear();
    const int faceCount = static_cast<int>(shard.faces.size());
    for (int f = 0; f < faceCount; ++f)
    {
        const Geometry::ConvexHullComputer::Edge* edge = &shard.edges[static_cast<usize>(shard.faces[f])];
        int v0 = edge->getSourceVertex();
        int v1 = edge->getTargetVertex();
        edge = edge->getNextEdgeOfFace();
        int v2 = edge->getTargetVertex();
        while (v2 != v0)
        {
            const glm::vec3 a = shard.vertices[static_cast<usize>(v0)] * scale;
            const glm::vec3 b = shard.vertices[static_cast<usize>(v1)] * scale;
            const glm::vec3 c = shard.vertices[static_cast<usize>(v2)] * scale;
            const glm::vec3 crossProduct = glm::cross(b - a, c - a);
            const f32 crossLength = glm::length(crossProduct);
            const glm::vec3 normal =
                crossLength > 1.0e-9f ? crossProduct / crossLength : glm::vec3(0.0f, 0.0f, 1.0f);
            const u32 base = static_cast<u32>(outData.positions.size());
            outData.positions.push_back(a);
            outData.positions.push_back(b);
            outData.positions.push_back(c);
            outData.normals.push_back(normal);
            outData.normals.push_back(normal);
            outData.normals.push_back(normal);
            outData.uvs.push_back(glm::vec2(0.0f, 0.0f));
            outData.uvs.push_back(glm::vec2(1.0f, 0.0f));
            outData.uvs.push_back(glm::vec2(0.0f, 1.0f));
            outData.indices.push_back(base);
            outData.indices.push_back(base + 1);
            outData.indices.push_back(base + 2);
            edge = edge->getNextEdgeOfFace();
            v1 = v2;
            v2 = edge->getTargetVertex();
        }
    }
    if (outData.indices.empty())
        return;
    SubMesh submesh;
    submesh.indexCount = static_cast<u32>(outData.indices.size());
    outData.submeshes.push_back(submesh);
}

// The material a shard should render with: the renderer's own slot-0
// override when it has one, else the original mesh's own submesh-0
// material, else a plain default so a shard is never invisible.
static Material resolveOriginalMaterial(MeshRenderer& renderer)
{
    if (renderer.materialOverrideCount() > 0)
        return renderer.materialOverrides()[0];

    if (Mesh* mesh = Assets().getMesh(renderer.mesh()))
        if (!mesh->materials.empty())
            return mesh->materials[0];

    Material fallback;
    fallback.flags |= MaterialLit | MaterialCastShadow | MaterialReceiveShadow;
    return fallback;
}

void Fracture::spawnShards(const glm::vec3* worldImpactPoint, f32 impulse)
{
    GameObject* object = owner();
    Scene* scene = object ? object->scene() : nullptr;
    MeshRenderer* renderer = object ? object->getComponent<MeshRenderer>() : nullptr;
    if (!object || !scene || !renderer)
        return;

    const Material material = resolveOriginalMaterial(*renderer);
    const glm::mat4 ownerTransform = object->globalTransform();
    GameObject* parent = object->parent();

    f32 totalVolume = 0.0f;
    for (const Geometry::Shard& shard : mShards)
        totalVolume += glm::max(shard.volume, 0.0f);
    if (totalVolume <= 0.0f)
        totalVolume = 1.0f;

    // Scale is deliberately NOT put on the shard objects: a RigidBody's
    // transform carries position and rotation only, so a scaled object would
    // render one size and collide at another. It is baked into the geometry
    // instead, which the mesh and the collision hull then share.
    const glm::vec3 ownerScale(glm::length(glm::vec3(ownerTransform[0])),
                               glm::length(glm::vec3(ownerTransform[1])),
                               glm::length(glm::vec3(ownerTransform[2])));

    MeshData shardData;
    char nameBuffer[64];
    for (usize i = 0; i < mShards.size(); ++i)
    {
        const Geometry::Shard& shard = mShards[i];
        buildShardMeshData(shard, ownerScale, shardData);
        if (shardData.indices.empty())
            continue;
        Assets().computeBounds(shardData);
        const MeshHandle shardMesh = Assets().createMesh(shardData);
        if (!shardMesh.valid())
            continue;

        std::snprintf(nameBuffer, sizeof(nameBuffer), "%s_Shard%zu", object->name().c_str(), i);
        GameObject* shardObject = scene->createGameObject(nameBuffer, parent);
        if (!shardObject)
        {
            Assets().destroyMesh(shardMesh);
            continue;
        }
        const glm::vec3 worldCentroid = glm::vec3(ownerTransform * glm::vec4(shard.centroid, 1.0f));
        shardObject->setGlobalPosition(worldCentroid);
        // The shard geometry is in the original mesh's own local axes, so it
        // has to keep the original's orientation and scale - a rotated or
        // scaled object would otherwise break into pieces that snap back to
        // world axes and unit size.
        shardObject->setGlobalRotation(glm::quat_cast(glm::mat3(
            glm::normalize(glm::vec3(ownerTransform[0])), glm::normalize(glm::vec3(ownerTransform[1])),
            glm::normalize(glm::vec3(ownerTransform[2])))));

        if (MeshRenderer* shardRenderer = shardObject->addComponent<MeshRenderer>(shardMesh))
            shardRenderer->setMaterialOverride(0, material);

        // The same scaled geometry the mesh above was built from, so the hull
        // the solver uses is exactly the shape that is drawn.
        Geometry::Shard scaledShard = shard;
        for (glm::vec3& vertex : scaledShard.vertices)
            vertex *= ownerScale;
        Physics::ConvexHullShape* shape = new Physics::ConvexHullShape(scaledShard);
        mShardShapes.push_back(shape);

        const f32 mass = glm::max(shard.volume, 0.0f) / totalVolume * mTotalMass;
        if (Physics::RigidBody* body = shardObject->addComponent<Physics::RigidBody>())
        {
            body->setMass(glm::max(mass, 0.001f));
            body->setShape(shape);
            // A body is born at the origin with no rotation and only syncs
            // from its object once that object is seen to move - a shard that
            // lands exactly where it was spawned would simulate its first
            // steps somewhere else entirely. Placed here so the very first
            // broadphase reads the pose the shard actually has.
            body->setPosition(shardObject->globalPosition());
            body->setOrientation(shardObject->globalRotation());
            body->setInertiaTensor(shape->inertia(body->mass()));
            body->setBodyType(Physics::BodyType::Dynamic);
            if (!mShardsCollideEachOther)
            {
                body->setCollisionGroup(kShardGroupBit);
                body->setCollisionMask(body->collisionMask() & ~kShardGroupBit);
            }

            glm::vec3 blastDirection = worldImpactPoint
                                            ? worldCentroid - *worldImpactPoint
                                            : worldCentroid - glm::vec3(ownerTransform[3]);
            const f32 blastDistance = glm::length(blastDirection);
            blastDirection = blastDistance > 1.0e-4f ? blastDirection / blastDistance
                                                      : glm::vec3(0.0f, 1.0f, 0.0f);
            body->setVelocity(blastDirection * impulse);
        }

        if (mShardLifetime > 0.0f)
            if (SelfDestroy* selfDestroy = shardObject->addComponent<SelfDestroy>())
                selfDestroy->setLifetime(mShardLifetime);

        mShardObjects[i] = shardObject;
    }

    // setActive() is a flag on the object; the body is registered with the
    // Scene's simulation independently of it and would go on colliding with
    // everything as an invisible wall standing where the shards now lie.
    if (Physics::RigidBody* body = object->getComponent<Physics::RigidBody>())
        body->setEnabled(false);
    object->setActive(false);
    mBroken = true;
}

bool Fracture::doBreak()
{
    if (mBroken)
        return false;
    if (!baked())
    {
        if (!mBakeOnFirstBreak || !bake())
            return false;
    }
    spawnShards(nullptr, mImpactImpulse);
    return mBroken;
}

bool Fracture::breakAt(const glm::vec3& worldImpactPoint, f32 impulse)
{
    if (mBroken)
        return false;
    if (!baked())
    {
        if (!mBakeOnFirstBreak || !bake())
            return false;
    }
    spawnShards(&worldImpactPoint, impulse);
    return mBroken;
}

} // namespace Radion
