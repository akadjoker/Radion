// FractureTests.cpp - Radion::Fracture's own shard lifetime: bake(), break,
// and bake() a second time (or destroy the original object after a break),
// the two triggers AUDITORIA_FISICA.md's bug #1 named for the ConvexHullShape
// use-after-free clearShards() used to leave every spawned shard's RigidBody
// pointing at.
//
// bake() only ever reads a file-backed mesh (ensureSourceMesh()), so every
// test here writes a tiny unit-cube .obj to a scratch directory and points
// FileSystem at it - no dependency on any fixture living outside tests/.
//
// doBreak()/spawnShards() go one step further than bake(): each shard's own
// renderable mesh is a real Assets().createMesh(MeshData) call, which uploads
// through GPU::getSingleton() - a real device, which only a window/GL context
// can create (GPU::createOpenGL(Platform::Window&), the one factory GPU.h
// has). No test binary in this repo stands one up headlessly, so - exactly
// like testCreatesShardsBodyPropertiesSurviveMeshReplacement() in SceneTests.cpp
// guards its own MaterialManager::release() call with GPU::tryGet() rather
// than assume a device exists - the two tests that actually break the cube
// are guarded the same way and skip with a clear message where no device is
// running, instead of calling the strict getSingleton() and aborting.
#include "PCH.h"

#include "AssetManager.h"
#include "FileSystem.h"
#include "FractureComponent.h"
#include "GPU.h"
#include "GameObject.h"
#include "MeshRenderer.h"
#include "Scene.h"
#include "collision/CollisionShape.h"
#include "dynamics/RigidBody.h"

#include <cstdio>
#include <filesystem>
#include <fstream>

using namespace Radion;
using namespace Radion::Physics;

namespace
{

int gFailures = 0;

void check(bool condition, const char* expression, int line)
{
    if (condition)
        return;
    std::fprintf(stderr, "FractureTests:%d: failed: %s\n", line, expression);
    ++gFailures;
}

#define CHECK(expression) check((expression), #expression, __LINE__)

// A closed unit cube, plain v/f (no uv/normal indices - ObjImporter computes
// normals itself when none are given), centred at the origin - Voronoi-
// shatterable and small enough to write inline rather than ship as a fixture
// file.
const char* kUnitCubeObj =
    "v -0.5 -0.5 -0.5\n"
    "v  0.5 -0.5 -0.5\n"
    "v  0.5  0.5 -0.5\n"
    "v -0.5  0.5 -0.5\n"
    "v -0.5 -0.5  0.5\n"
    "v  0.5 -0.5  0.5\n"
    "v  0.5  0.5  0.5\n"
    "v -0.5  0.5  0.5\n"
    "f 1 2 3 4\n"
    "f 5 8 7 6\n"
    "f 1 5 6 2\n"
    "f 3 7 8 4\n"
    "f 1 4 8 5\n"
    "f 2 6 7 3\n";

// Writes kUnitCubeObj under a scratch directory this test process owns,
// registers that directory with FileSystem, and hands back a MeshHandle
// good enough for Fracture::ensureSourceMesh() - which only ever reads
// Assets().meshDesc(handle) and then re-imports the file straight off disk
// on the CPU (see its own comment on why), never the GPU-side Mesh a real
// createMesh() would upload. A synthetic handle registered through
// registerMeshDesc() satisfies exactly that without a GPU device, which no
// test binary in this repo creates (there is no headless/null GPU backend
// to stand one up with) - Assets().createMesh() would call GPU::getSingleton()
// and abort outright in a binary with no window/device at all.
MeshHandle createCubeMeshFixture()
{
    const std::filesystem::path dir =
        std::filesystem::temp_directory_path() / "radion_fracture_tests_fixture";
    std::error_code error;
    std::filesystem::create_directories(dir, error);
    const std::filesystem::path file = dir / "cube.obj";
    std::ofstream out(file, std::ios::trunc);
    out << kUnitCubeObj;
    out.close();

    FileSystem::getSingleton().addSearchPath(dir.string());

    static u32 nextIndex = 1;
    MeshHandle handle;
    handle.index = nextIndex++;
    handle.generation = 1;
    Assets().registerMeshDesc(handle, MeshDesc::fromFile("cube.obj"));
    return handle;
}

GameObject* makeFractureCube(Scene& scene, const char* name, MeshHandle cubeMesh)
{
    GameObject* object = scene.createGameObject(name);
    // createGameObject() only queues registration (Scene::add()) - flush it
    // now so object->scene() is non-null by the time spawnShards() needs it.
    scene.update(0.0f);
    MeshRenderer* renderer = object->addComponent<MeshRenderer>(cubeMesh);
    if (!renderer)
        return nullptr;
    Fracture* fracture = object->addComponent<Fracture>();
    if (!fracture)
        return nullptr;
    fracture->setCellCount(4);
    fracture->setSeed(7);
    return object;
}

// 1. bake() called a second time after doBreak() already spawned shards must
// not leave any of those shards' RigidBody pointing at a freed
// ConvexHullShape* - the exact use-after-free AUDITORIA_FISICA.md's bug #1
// describes ("partir uma vez, carregar Bake outra vez"). Regression: with the
// bug, this crashes or corrupts memory the moment stepPhysics() reads a
// freed shard's shape; fixed, the old shards are gone from the Scene and the
// next physics step over the (empty) new bake is a plain no-op.
void testBakeAfterBreakDoesNotLeaveDanglingShardShapes()
{
    if (!GPU::tryGet())
    {
        std::fprintf(stderr,
                     "FractureTests: skipping testBakeAfterBreakDoesNotLeaveDanglingShardShapes "
                     "- doBreak() uploads each shard's own mesh, which needs a real GPU device\n");
        return;
    }

    Scene scene;
    const MeshHandle cubeMesh = createCubeMeshFixture();
    CHECK(cubeMesh.valid());
    if (!cubeMesh.valid())
        return;

    GameObject* object = makeFractureCube(scene, "cube", cubeMesh);
    CHECK(object != nullptr);
    if (!object)
        return;
    Fracture* fracture = object->getComponent<Fracture>();
    CHECK(fracture != nullptr);

    CHECK(fracture->bake());
    CHECK(fracture->shardCount() > 0);
    CHECK(fracture->doBreak());
    CHECK(fracture->broken());

    const u32 firstShardCount = fracture->shardCount();
    CHECK(firstShardCount > 0);
    // Every shard is a live GameObject with a RigidBody registered in the
    // Scene - the population clearShards() (run again by the second bake()
    // below) used to leave pointing at a freed ConvexHullShape* without
    // telling the Scene or the RigidBody anything about it.
    CHECK(scene.bodyCount() == firstShardCount);

    // Second bake: the fix removes every one of those bodies from the Scene
    // (Scene::removeBody(), synchronous - see clearShards()) and destroys
    // their GameObjects, rather than leaving them registered with a shape
    // clearShards() just freed. No dangling pointer is dereferenced here on
    // purpose: bodyCount() only ever reflects what is still registered, so
    // this cannot pass by accident the way reading through a stale RigidBody*
    // could on a build without a sanitizer to catch it.
    CHECK(fracture->bake());
    CHECK(!fracture->broken());
    CHECK(scene.bodyCount() == 0);

    // The scene.destroy() calls clearShards() issued for the old shard
    // GameObjects are deferred to the next flushChanges() - drive a few
    // steps so they are actually deleted, and confirm the second (empty)
    // bake leaves nothing behind for the physics step to trip over.
    for (int i = 0; i < 10; ++i)
        scene.update(1.0f / 60.0f);
    CHECK(scene.bodyCount() == 0);
}

// 2. Destroying the original (now-hidden) Fracture object after doBreak()
// has already spawned shards is the bug's second trigger - a level-cleanup
// script destroying already-broken props. ~Fracture() has to reach the same
// clearShards() the rebake path does, tearing the shards down instead of
// leaving them with a freed shape.
void testDestroyingBrokenFractureObjectCleansUpItsShards()
{
    if (!GPU::tryGet())
    {
        std::fprintf(stderr,
                     "FractureTests: skipping testDestroyingBrokenFractureObjectCleansUpItsShards "
                     "- doBreak() uploads each shard's own mesh, which needs a real GPU device\n");
        return;
    }

    Scene scene;
    const MeshHandle cubeMesh = createCubeMeshFixture();
    CHECK(cubeMesh.valid());
    if (!cubeMesh.valid())
        return;

    GameObject* object = makeFractureCube(scene, "cube2", cubeMesh);
    CHECK(object != nullptr);
    if (!object)
        return;
    Fracture* fracture = object->getComponent<Fracture>();
    CHECK(fracture != nullptr);
    CHECK(fracture->bake());
    CHECK(fracture->doBreak());

    const u32 shardCount = fracture->shardCount();
    CHECK(shardCount > 0);
    CHECK(scene.bodyCount() == shardCount);

    // The original object (hidden by spawnShards(), never destroyed on its
    // own) destroyed explicitly - the level-cleanup scenario. ~Fracture()
    // runs once deleteComponents() reaches it during this destroy, and has
    // to clear the shards the same way a rebake does rather than just
    // freeing their shapes out from under still-registered RigidBody bodies.
    scene.destroy(object);
    for (int i = 0; i < 10; ++i)
        scene.update(1.0f / 60.0f);

    CHECK(scene.bodyCount() == 0);
}

// 3. bake() alone - no doBreak(), so no shard mesh ever needs a GPU upload -
// always runs, regardless of whether a device is available. Covers the
// geometry half of the bug's own trigger (bake() called again re-shatters
// cleanly) independently of the shard-spawning half the two tests above
// need a device for.
void testBakeTwiceWithoutBreakingJustReshatters()
{
    Scene scene;
    const MeshHandle cubeMesh = createCubeMeshFixture();
    CHECK(cubeMesh.valid());
    if (!cubeMesh.valid())
        return;

    GameObject* object = makeFractureCube(scene, "cube3", cubeMesh);
    CHECK(object != nullptr);
    if (!object)
        return;
    Fracture* fracture = object->getComponent<Fracture>();
    CHECK(fracture != nullptr);

    CHECK(fracture->bake());
    CHECK(fracture->shardCount() > 0);
    CHECK(!fracture->broken());

    CHECK(fracture->bake());
    CHECK(fracture->shardCount() > 0);
    CHECK(!fracture->broken());
}

} // namespace

int main()
{
    testBakeAfterBreakDoesNotLeaveDanglingShardShapes();
    testDestroyingBrokenFractureObjectCleansUpItsShards();
    testBakeTwiceWithoutBreakingJustReshatters();
    if (gFailures)
        std::fprintf(stderr, "%d fracture test(s) failed\n", gFailures);
    return gFailures == 0 ? 0 : 1;
}
