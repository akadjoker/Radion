#include "Prefab.h"

#include "ByteArray.h"
#include "FileSystem.h"
#include "GameObject.h"
#include "Log.h"
#include "Scene.h"
#include "SceneSerializer.h"

namespace Radion
{

namespace
{

const char* const kFormatName = "radion.scene";
constexpr u32 kFormatVersion = 1;

void collectInstanceRoots(GameObject& node, const std::string& path,
                          std::vector<GameObject*>& out)
{
    for (usize i = 0; i < node.childCount(); ++i)
    {
        GameObject* child = node.child(i);
        if (!child)
            continue;
        if (child->prefabSource() == path)
        {
            // Not descended into: an instance root's subtree belongs to that
            // instance, and a nested mark inside it is rebuilt along with the
            // rest rather than treated as an instance of its own.
            out.push_back(child);
            continue;
        }
        collectInstanceRoots(*child, path, out);
    }
}

bool subtreeMentions(GameObject& node, const std::string& path)
{
    for (usize i = 0; i < node.childCount(); ++i)
    {
        GameObject* child = node.child(i);
        if (!child)
            continue;
        if (child->prefabSource() == path || subtreeMentions(*child, path))
            return true;
    }
    return false;
}

} // namespace

Prefab::Prefab()
{
}

bool Prefab::load(const std::string& path)
{
    mLoaded = false;
    mPath.clear();

    const ByteArray file = FileSystem::getSingleton().readBinary(path);
    if (file.size() == 0)
    {
        Log::warning("Prefab: '%s' is missing or empty", path.c_str());
        return false;
    }

    const nlohmann::json parsed = nlohmann::json::parse(
        file.data(), file.data() + file.size(), nullptr, false);
    if (parsed.is_discarded())
    {
        Log::error("Prefab: '%s' is not valid json", path.c_str());
        return false;
    }

    mData = parsed;
    mPath = path;
    mLoaded = true;
    return true;
}

void Prefab::loadFromJson(const nlohmann::json& data)
{
    mData = data;
    mPath.clear();
    mLoaded = true;
}

void Prefab::saveFromObject(GameObject& object)
{
    SceneSerializer serializer;
    mData = serializer.subtreeToJson(object);
    mLoaded = !mData.is_null();
    if (!mLoaded)
        return;

    // The document describes contents, not a link. Whatever the captured
    // object was an instance of is this file's business now.
    const auto sceneField = mData.find("scene");
    if (sceneField == mData.end() || !sceneField->is_object())
        return;
    const auto objectsField = sceneField->find("objects");
    if (objectsField == sceneField->end() || !objectsField->is_array() || objectsField->empty())
        return;
    (*objectsField)[0].erase("prefab");
}

bool Prefab::saveToFile(const std::string& path, GameObject& object)
{
    saveFromObject(object);
    if (!mLoaded)
        return false;
    if (!FileSystem::getSingleton().writeText(path, mData.dump(2)))
        return false;
    mPath = path;
    return true;
}

GameObject* Prefab::instantiate(Scene& scene, GameObject* parent, SceneLoadResult& result) const
{
    if (!mLoaded)
        return nullptr;
    SceneSerializer serializer;
    GameObject* root = serializer.subtreeFromJson(mData, scene, parent, result);
    if (root && !mPath.empty())
        root->setPrefabSource(mPath);
    return root;
}

void Prefab::findInstances(Scene& scene, const std::string& path, std::vector<GameObject*>& out)
{
    if (path.empty())
        return;
    collectInstanceRoots(scene.root(), path, out);
}

bool Prefab::wouldContainItself(GameObject& object, const std::string& path)
{
    // The object's own mark does not count - saveFromObject() drops it, and
    // it is exactly what an Apply from an instance of `path` always has.
    return !path.empty() && subtreeMentions(object, path);
}

bool Prefab::rebuildInstance(Scene& scene, GameObject& instance, SceneLoadResult& result,
                             GameObject*& outRoot) const
{
    outRoot = nullptr;

    const auto sceneField = mData.find("scene");
    if (sceneField == mData.end() || !sceneField->is_object())
    {
        result.addError("/", "document has no scene object");
        return false;
    }
    const auto objectsField = sceneField->find("objects");
    if (objectsField == sceneField->end() || !objectsField->is_array() || objectsField->empty())
    {
        result.addError("/scene/objects", "prefab has no objects");
        return false;
    }

    // Everything that must outlive the teardown, read before anything is
    // destroyed. The root transform in particular: it is the one thing the
    // document is not allowed to dictate.
    const u64 rootId = instance.id();
    const std::string rootName = instance.name();
    const glm::vec3 position = instance.position();
    const glm::quat rotation = instance.rotation();
    const glm::vec3 scale = instance.scale();
    const bool wasActive = instance.active();
    const bool wasVisible = instance.visible();
    GameObject* parent = instance.parent();
    const usize siblingIndex = parent ? parent->childIndex(&instance) : 0;

    if (!scene.destroy(&instance))
    {
        result.addError("/", "the instance could not be destroyed");
        return false;
    }
    // The id is only free once the queued destruction has actually run, and
    // it has to be free before createGameObject() is asked to reuse it.
    scene.update(0.0f);

    nlohmann::json objectsJson = *objectsField;

    // Same remap subtreeFromJson() does, except the root keeps the id the
    // instance already had: every reference stored elsewhere in the scene -
    // a saved parent link, a component's target object, the active camera -
    // is written against that number and would otherwise dangle.
    HashMap<u64, u64> remap;
    for (usize i = 0; i < objectsJson.size(); ++i)
    {
        const u64 oldId = objectsJson[i].value("id", u64(0));
        const u64 newId = i == 0 ? rootId : scene.reserveId();
        remap[oldId] = newId;
        objectsJson[i]["id"] = newId;
    }
    for (nlohmann::json& entry : objectsJson)
        if (entry.contains("parent") && !entry["parent"].is_null())
        {
            const auto found = remap.find(entry["parent"].get<u64>());
            entry["parent"] =
                found != remap.end() ? nlohmann::json(found->second) : nlohmann::json(nullptr);
        }
    objectsJson[0]["parent"] = nullptr;

    nlohmann::json rebuiltScene;
    rebuiltScene["objects"] = objectsJson;
    rebuiltScene["activeCamera"] = nullptr;

    nlohmann::json document;
    document["format"] = kFormatName;
    document["version"] = kFormatVersion;
    document["scene"] = rebuiltScene;

    SceneSerializer serializer;
    if (!serializer.fromJson(document, scene, result))
        return false;

    GameObject* root = scene.findGameObject(rootId);
    if (!root)
    {
        result.addError("/scene/objects", "the rebuilt root did not come back");
        return false;
    }

    // Created detached, so it has to be flushed in before reparent() will
    // accept it - reparent() refuses an object with no parent yet.
    scene.update(0.0f);
    if (parent)
    {
        scene.reparent(root, parent);
        parent->moveChild(root, siblingIndex);
    }

    root->setName(rootName);
    root->setPosition(position);
    root->setRotation(rotation);
    root->setScale(scale);
    root->setActive(wasActive);
    root->setVisible(wasVisible);
    root->setPrefabSource(mPath);

    outRoot = root;
    return true;
}

usize Prefab::propagate(Scene& scene, GameObject* skip, SceneLoadResult& result) const
{
    if (!mLoaded || mPath.empty())
        return 0;

    std::vector<GameObject*> instances;
    findInstances(scene, mPath, instances);

    // Ids, not pointers: rebuilding one instance flushes the Scene, and a
    // flush can destroy and recreate objects the rest of this list points at.
    std::vector<u64> pending;
    pending.reserve(instances.size());
    for (GameObject* instance : instances)
        if (instance != skip)
            pending.push_back(instance->id());

    usize rebuilt = 0;
    for (u64 id : pending)
    {
        GameObject* instance = scene.findGameObject(id);
        if (!instance)
            continue;
        GameObject* root = nullptr;
        if (rebuildInstance(scene, *instance, result, root))
            ++rebuilt;
    }
    return rebuilt;
}

GameObject* Prefab::revert(Scene& scene, GameObject& instance, SceneLoadResult& result) const
{
    if (!mLoaded)
        return nullptr;
    GameObject* root = nullptr;
    rebuildInstance(scene, instance, result, root);
    return root;
}

bool Prefab::valid() const
{
    return mLoaded;
}

const nlohmann::json& Prefab::data() const
{
    return mData;
}

const std::string& Prefab::path() const
{
    return mPath;
}

void Prefab::setPath(const std::string& path)
{
    mPath = path;
}

} // namespace Radion
