#ifndef RADION_PREFAB_H
#define RADION_PREFAB_H

#include "Types.h"

#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace Radion
{

class GameObject;
class Scene;
struct SceneLoadResult;

// One saved GameObject subtree, ready to be dropped into a scene as many
// times as wanted. The document is exactly what SceneSerializer writes for
// a subtree, so a component the serializer can read and write is one a
// prefab carries for free.
//
// Instances stay linked to the file they came from: instantiate() stamps the
// prefab's own search-path-relative name onto the root of what it created
// (GameObject::prefabSource()), the scene file carries that name, and
// propagate() below rebuilds every instance in a scene from the document.
//
// -------------------------------------------------------------- overrides
// What survives a propagate() on an instance, and what is thrown away:
//
//   kept     the instance root's own position/rotation/scale, its id, its
//            name, and its place in the hierarchy (same parent, same index
//            among its siblings)
//   replaced every component on the root and everything below it - each
//            descendant is destroyed and rebuilt from the document
//
// The root transform is never taken from the prefab. It is the one field
// that is per-instance by definition: pulling it from the file would drag
// every instance in the scene onto the same spot the moment anyone pressed
// Apply, which is not a trade-off, it is a broken feature. Everything else
// is deliberately whole-subtree: a per-field override ledger would have to
// be produced and merged by every component reader and writer in
// SceneSerializer, and a half-built one that silently loses some edits and
// keeps others is worse than a rule that can be stated in one line.
//
// So propagating is destructive to local component edits on the OTHER
// instances, and the editor says so on the button that does it.
class Prefab
{
public:
    Prefab();

    bool load(const std::string& path);
    void loadFromJson(const nlohmann::json& data);

    // Captures `object` and its descendants. saveToFile() writes what
    // saveFromObject() captured, so the prefab is usable without a reload.
    //
    // The captured root is never left marked as an instance: a document that
    // claimed to be an instance of something would make every instantiation
    // of it a link to a different file. Nested instance marks further down
    // are kept - they are the contents, not this document's own identity.
    void saveFromObject(GameObject& object);
    bool saveToFile(const std::string& path, GameObject& object);

    // Null on failure; check result for why. Stamps path() onto the root of
    // what it created, so the instance knows where it came from. As with
    // SceneSerializer::subtreeFromJson(), the new objects are only QUEUED
    // with the Scene: they are not walkable until the next Scene::update()
    // flush.
    GameObject* instantiate(Scene& scene, GameObject* parent, SceneLoadResult& result) const;

    // Every root in `scene` whose prefabSource() is `path`. Roots only: a
    // descendant of an instance is never itself marked.
    static void findInstances(Scene& scene, const std::string& path,
                              std::vector<GameObject*>& out);

    // Whether `object`'s subtree contains an instance of `path` below its own
    // root. Writing that as the prefab `path` would make the file contain a
    // copy of itself, and every later Apply would nest one more - what an
    // Apply must refuse before it writes anything.
    static bool wouldContainItself(GameObject& object, const std::string& path);

    // Rebuilds every instance of path() in `scene` from this document, under
    // the override rule above. `skip` (may be null) is left exactly as it is
    // - what Apply-to-Prefab passes so the instance the user just authored
    // from is not torn down and rebuilt underneath the editor.
    //
    // Returns how many instances were rebuilt. Objects are destroyed and
    // recreated with the SAME ids, but they are different GameObject
    // pointers: any raw pointer held into a rebuilt subtree is dangling
    // afterwards, so callers hold ids across this, never pointers.
    usize propagate(Scene& scene, GameObject* skip, SceneLoadResult& result) const;

    // Throws away one instance's local edits and rebuilds it alone, keeping
    // its root transform, id, name and place in the hierarchy. Null on
    // failure; the returned root is a NEW pointer - `instance` is gone.
    GameObject* revert(Scene& scene, GameObject& instance, SceneLoadResult& result) const;

    bool valid() const;
    const nlohmann::json& data() const;
    const std::string& path() const;
    void setPath(const std::string& path);

private:
    // The shared half of propagate()/revert(): tears `instance` down and
    // builds this document in its place. `outRoot` receives the rebuilt
    // root.
    bool rebuildInstance(Scene& scene, GameObject& instance, SceneLoadResult& result,
                         GameObject*& outRoot) const;

    nlohmann::json mData;
    std::string mPath;
    bool mLoaded = false;
};

} // namespace Radion

#endif // RADION_PREFAB_H
