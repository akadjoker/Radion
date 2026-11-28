// import_demo - loads one glTF and one FBX asset side by side through
// AssetManager::importMesh(), the same call every other importer (.b3d,
// .3ds, .obj, .ms3d, native .rmesh) goes through. The FBX character is also
// skinned: its Skeleton and a walk AnimationClip come from the same FBX file
// pair through AssetManager::importSkeleton()/importAnimation(), bound to an
// Animator component and played on loop.
//
// F1 toggles the panels, Space pauses the animation.

#include "AssetManager.h"
#include "AssetPaths.h"
#include "Animation.h"
#include "Camera.h"
#include "CameraControllers.h"
#include "Engine.h"
#include "FileSystem.h"
#include "GameObject.h"
#include "Input.h"
#include "Light.h"
#include "Log.h"
#include "Mesh.h"
#include "MeshRenderer.h"
#include "Scene.h"
#include "Skeleton.h"

#include <algorithm>
#include <filesystem>

using namespace Radion;

namespace
{
// Sample assets, not built-in engine content, so they live under the
// project's own assets/projects/ rather than RADION_ASSET_DIR - each
// argv override below still lets any of the three point elsewhere.
std::string defaultGltfMesh()
{
    return std::string(RADION_IMPORT_DEMO_PROJECTS_DIR) + "/fisica/Assets/funnyGuy.glb";
}
std::string defaultFbxMesh()
{
    return std::string(RADION_IMPORT_DEMO_PROJECTS_DIR) + "/zombies/Assets/zombie/model.fbx";
}
std::string defaultFbxWalkClip()
{
    return std::string(RADION_IMPORT_DEMO_PROJECTS_DIR) + "/zombies/Assets/zombie/Walking.fbx";
}

void addSearchPathIfPresent(FileSystem& files, const std::filesystem::path& path)
{
    std::error_code error;
    if (std::filesystem::is_directory(path, error))
        files.addSearchPath(path.string());
}

// Loads one mesh file, uploads it and places it on a new GameObject centred
// at `origin`, scaled so its tallest extent is 2 units - the two source
// assets are not authored at the same scale, and the demo compares them
// side by side rather than at their file scale.
GameObject* spawnMesh(Scene& scene, const std::string& file, const char* name,
                      const glm::vec3& origin, MeshData* outData = nullptr)
{
    MeshData data;
    if (!Assets().importMesh(file, data))
    {
        Log::error("import_demo: could not load '%s'", file.c_str());
        return nullptr;
    }

    const MeshHandle mesh = Assets().createMesh(data);
    if (!mesh.valid())
    {
        Log::error("import_demo: could not upload '%s'", file.c_str());
        return nullptr;
    }

    const glm::vec3 extents = data.bounds.extents();
    const f32 tallest = std::max(extents.x, std::max(extents.y, extents.z));
    const f32 scale = tallest > 0.0f ? 1.0f / tallest : 1.0f;

    GameObject* object = scene.createGameObject(name);
    object->setPosition(origin);
    object->setScale(glm::vec3(scale));
    MeshRenderer* renderer = object->addComponent<MeshRenderer>();
    renderer->setMesh(mesh);

    Log::info("import_demo: '%s' - %zu vertices, %zu triangles, %zu submeshes, %zu materials", name,
              data.positions.size(), data.indices.size() / 3, data.submeshes.size(),
              data.materials.size());

    if (outData)
        *outData = std::move(data);
    return object;
}

} // namespace

int main(int argc, char** argv)
{
    Log::setMode(LogMode::Verbose);

    // radion_import_demo [gltf-file] [fbx-file] [fbx-anim-file] - so the
    // three defaults under assets/projects/ can be swapped for any other
    // glTF/FBX pair without a rebuild.
    const std::string gltfMesh = argc > 1 ? argv[1] : defaultGltfMesh();
    const std::string fbxMesh = argc > 2 ? argv[2] : defaultFbxMesh();
    const std::string fbxWalkClip = argc > 3 ? argv[3] : defaultFbxWalkClip();

    FileSystem& files = FileSystem::getSingleton();
    const std::filesystem::path builtInAssets = resolveAssetDirectory(RADION_ASSET_DIR);
    addSearchPathIfPresent(files, builtInAssets);
    addSearchPathIfPresent(files, builtInAssets / "shaders");
    addSearchPathIfPresent(files, builtInAssets / "textures");
    addSearchPathIfPresent(files, std::filesystem::path(gltfMesh).parent_path());
    addSearchPathIfPresent(files, std::filesystem::path(fbxMesh).parent_path());

    Engine engine;
    EngineConfig config;
    config.title = "Radion glTF/FBX Import Demo";
    config.width = 1280;
    config.height = 720;
    if (!engine.initialize(config))
        return 1;
    engine.setBuiltinPanelsVisible(true);
    engine.setImGuiVisible(true);

    Scene* scene = engine.createScene();
    if (!scene || !engine.setActiveScene(scene))
    {
        engine.shutdown();
        return 1;
    }
    scene->setRunningInEditor(false);

    GameObject* gltfObject = spawnMesh(*scene, gltfMesh, "FunnyGuy (glTF)", glm::vec3(-1.5f, 0.0f, 0.0f));

    MeshData fbxData;
    GameObject* fbxObject = spawnMesh(*scene, fbxMesh, "Zombie (FBX)", glm::vec3(1.5f, 0.0f, 0.0f), &fbxData);

    Animator* animator = nullptr;
    if (fbxObject && !fbxData.skin.empty())
    {
        Skeleton skeleton;
        if (Assets().importSkeleton(fbxMesh, skeleton))
        {
            std::vector<AnimationClip> clips;
            AnimationClip walk;
            if (Assets().importAnimation(fbxWalkClip, skeleton, walk))
                clips.push_back(std::move(walk));

            if (!clips.empty())
            {
                // The clip's own name comes from the FBX's animation stack,
                // not the filename - a Mixamo export like Walking.fbx names
                // its stack "mixamo.com", not "Walking".
                const std::string clipName = clips.front().name();
                const f32 clipDuration = clips.front().duration();
                const AnimationSetHandle animationSet = Animations().create(skeleton, clips);
                animator = fbxObject->addComponent<Animator>();
                animator->bind(animationSet);
                animator->play(clipName);
                Log::info("import_demo: zombie skeleton %u bones, clip '%s' %.2fs",
                          skeleton.boneCount(), clipName.c_str(), clipDuration);
            }
            else
                Log::warning("import_demo: could not load '%s'", fbxWalkClip.c_str());
        }
        else
            Log::warning("import_demo: could not load the zombie skeleton");
    }

    GameObject* cameraObject = scene->createGameObject("Camera");
    Camera* camera = cameraObject->addComponent<Camera>();
    camera->setPerspective(60.0f, 16.0f / 9.0f, 0.1f, 100.0f);
    cameraObject->setPosition(glm::vec3(0.0f, 1.2f, 4.0f));
    cameraObject->lookAt(glm::vec3(0.0f, 0.8f, 0.0f));
    FreeFly* fly = cameraObject->addComponent<FreeFly>();
    fly->setMoveSpeed(2.0f);
    scene->setActiveCamera(camera);

    GameObject* sunObject = scene->createGameObject("Sun");
    DirectionalLight* sun = sunObject->addComponent<DirectionalLight>();
    sun->setColor(glm::vec3(1.0f, 0.95f, 0.85f));
    sun->setIntensity(1.0f);
    sunObject->setPosition(glm::vec3(-3.0f, 4.0f, -2.0f));
    sunObject->lookAt(glm::vec3(0.0f, 0.0f, 0.0f));

    (void)gltfObject;

    Log::info("import_demo: hold right to look, F1 hides the panels, Space pauses the animation");

    bool paused = false;

    while (engine.update())
    {
        const f32 deltaTime = std::min(engine.getWindow().getDeltaTime(), 0.1f);

        if (Input::isKeyPressed(KEY_F1))
            engine.setImGuiVisible(!engine.imGuiVisible());
        if (Input::isKeyPressed(KEY_SPACE))
            paused = !paused;

        scene->update(paused ? 0.0f : deltaTime);
        engine.render(*scene);
        engine.flip();
    }

    engine.shutdown();
    return 0;
}
