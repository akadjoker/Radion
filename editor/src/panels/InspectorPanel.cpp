#include "PCH.h"

#include "panels/InspectorPanel.h"

#include "Agent.h"
#include "Animation.h"
#include "AssetManager.h"
#include "AudioPlayer.h"
#include "Behavior.h"
#include "BehaviorFactory.h"
#include "Billboard.h"
#include "BoneAttachment.h"
#include "BoxCollider.h"
#include "Camera.h"
#include "CameraControllers.h"
#include "CapsuleCollider.h"
#include "Collider.h"
#include "CollisionWorld.h"
#include "DebugDraw3D.h"
#include "EditorApplication.h"
#include "FileSystem.h"
#include "FractureComponent.h"
#include "GameObject.h"
#include "Light.h"
#include "Landscape.h"
#include "Log.h"
#include "MaterialEditor.h"
#include "MeshCollider.h"
#include "MeshRenderer.h"
#include "MorphRenderer.h"
#include "NavMeshBehavior.h"
#include "Mirror.h"
#include "Ocean.h"
#include "Water.h"
#include "PathfindBehavior.h"
#include "ParticleEffect.h"
#include "ParticleEmitter.h"
#include "PlaneCollider.h"
#include "ReflectionProbe.h"
#include "Road.h"
#include "Scene.h"
#include "SphereCollider.h"
#include "Skeleton.h"
#include "NavMeshSurface.h"
#include "ObstacleComponent.h"
#include "Octree.h"
#include "dynamics/JointMatch.h"
#include "dynamics/RigidBody.h"
#include "RagdollComponent.h"
#include "SelfDestroy.h"
#include "SoftBodyComponent.h"
#include "TagAttachment.h"
#include "VehicleComponent.h"
#include "MotorcycleComponent.h"
#include "SkidMarksComponent.h"
#include "dynamics/MotorcycleController.h"
#include "Waypoints.h"
#include "ZenBehaviour.h"
#include "Text3D.h"
#include "Terrain.h"
#include "TiledTerrain.h"
#include "Pixmap.h"
#include "VoxelWorldComponent.h"
#include "Forest.h"
#include "Grass.h"
#include "Hair.h"
#include "collision/CollisionShape.h"
#include "panels/AssetsPanel.h"
#include "panels/HierarchyPanel.h"

#include <IconsMaterialDesignIcons.h>
#include <algorithm>
#include <cstring>
#include <filesystem>
#include <glm/gtc/quaternion.hpp>
#include <imgui.h>

namespace Radion
{

namespace
{

// A freshly built primitive has no material of its own - without one its
// submesh has nothing to draw with and RenderList::emitSubmesh() silently
// drops it, so the shape never actually appears in the scene despite the
// mesh upload having succeeded.
Material defaultPrimitiveMaterial()
{
    Material material;
    material.flags |= MaterialLit;
    material.params.baseColor = glm::vec4(0.7f, 0.7f, 0.7f, 1.0f);
    material.params.surface.x = 0.7f; // roughness
    material.params.surface.y = 0.0f; // metal
    material.paramsDirty = true;
    return material;
}

// See HierarchyPanel.cpp's own copy of this overload: a flat sheet is seen
// from both sides as soon as it leaves the ground plane.
Material defaultPrimitiveMaterial(bool twoSided)
{
    Material material = defaultPrimitiveMaterial();
    if (twoSided)
        material.flags |= MaterialTwoSided;
    return material;
}

// What a routing behavior is missing, or null when it has a source to route
// over. Both behaviors take an explicit source if given one and otherwise
// read the scene's, and both return silently when neither exists - which
// from the outside is indistinguishable from a behavior that simply does
// nothing, so the reason is spelled out here rather than in a log line.
const char* routingBehaviorWarning(const AI::Behavior& behavior, const Scene& scene)
{
    if (behavior.type() == AI::BehaviorType::NavMesh)
    {
        const AI::NavMeshBehavior& navMeshBehavior =
            static_cast<const AI::NavMeshBehavior&>(behavior);
        if (navMeshBehavior.navMesh() || scene.navMesh())
            return nullptr;
        return "No baked NavMeshSurface in the scene - this behavior does nothing. Add a "
               "NavMeshSurface (its own object is fine - point its Sources at the level "
               "meshes) and bake it.";
    }
    if (behavior.type() == AI::BehaviorType::Pathfind)
    {
        const AI::PathfindBehavior& pathfindBehavior =
            static_cast<const AI::PathfindBehavior&>(behavior);
        if (pathfindBehavior.settings().waypointNetwork || scene.waypointNetwork())
            return nullptr;
        return "No Waypoints component with any points in the scene - this behavior does "
               "nothing. Add one and drop a few linked points.";
    }
    return nullptr;
}

// The extension after the last '.', lower-cased - empty for an extension-less
// path.
std::string lowerExtension(const std::string& file)
{
    const usize dot = file.find_last_of('.');
    if (dot == std::string::npos)
        return std::string();
    std::string extension = file.substr(dot + 1);
    for (char& c : extension)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return extension;
}

// Already .rskel: loads it as-is (still needed in-memory, to decode any .fbx
// clip against it below). Anything else (.fbx today): decodes through
// AssetManager::importSkeleton() and writes a .rskel beside it - the format
// Animator::bind()/SceneSerializer actually understand. Empty on failure.
// The .rskel/.ranim this writes always lands next to the SOURCE file on
// disk - `file` itself is often a bare logical path (a MeshDesc's own .file,
// pre-filled by drawAddComponentSection() straight from an already-imported
// mesh, e.g. "models/ninja/ninja.b3d" with no RADION_ASSET_DIR prefix at
// all). FileSystem::writeBinary() (which RadionSkeletonIO::save*() goes
// through) does no search-path resolution the way reading does - it needs a
// real path, so one has to be resolved here before deriving the sibling
// output name, or the write fails against whatever the process's own
// working directory happens to be instead of the asset.
std::string ensureSkeletonFile(const std::string& file, Skeleton& skeleton)
{
    if (lowerExtension(file) == "rskel")
        return RadionSkeletonIO::loadSkeleton(file, skeleton) ? file : std::string();
    if (!Assets().importSkeleton(file, skeleton))
        return std::string();
    const std::string resolved = FileSystem::getSingleton().resolve(file);
    const std::string base = resolved.empty() ? file : resolved;
    const usize dot = base.find_last_of('.');
    const std::string out = (dot == std::string::npos ? base : base.substr(0, dot)) + ".rskel";
    if (RadionSkeletonIO::saveSkeleton(out, skeleton))
        return out;
    Log::error("InspectorPanel: skeleton read from '%s' fine, but could not cache it to '%s'",
              file.c_str(), out.c_str());
    return std::string();
}

// Same idea for a source file's clips, against the skeleton
// ensureSkeletonFile() already resolved - a .fbx clip's bone tracks are
// indices into that skeleton, so it has to exist first. One source file can
// hold several clips (a .glb commonly does), so this appends a .ranim path
// per clip and returns false only if none of them made it to disk.
bool ensureAnimationFiles(const std::string& file, const Skeleton& skeleton,
                          std::vector<std::string>& out)
{
    if (lowerExtension(file) == "ranim")
    {
        out.push_back(file);
        return true;
    }
    std::vector<AnimationClip> clips;
    if (!Assets().importAnimations(file, skeleton, clips))
        return false;
    const std::string resolved = FileSystem::getSingleton().resolve(file);
    const std::string base = resolved.empty() ? file : resolved;
    const usize dot = base.find_last_of('.');
    const std::string stem = dot == std::string::npos ? base : base.substr(0, dot);
    bool wroteAny = false;
    for (const AnimationClip& clip : clips)
    {
        // One clip keeps the plain sibling name every other format writes;
        // several would collide under it, so each takes its own clip's name.
        const std::string path =
            clips.size() == 1 ? stem + ".ranim"
                              : stem + "_" + FileSystem::sanitizeName(clip.name()) + ".ranim";
        if (!RadionSkeletonIO::saveAnimation(path, skeleton, clip))
        {
            Log::error("InspectorPanel: clip '%s' read from '%s' fine, but could not cache it "
                       "to '%s'",
                       clip.name().c_str(), file.c_str(), path.c_str());
            continue;
        }
        out.push_back(path);
        wroteAny = true;
    }
    return wroteAny;
}

// The "Create" button's whole job: get every file to the format loadFromFiles()
// understands, bind an Animator to the result, and leave the object untouched
// on any failure along the way (a half-bound Animator would be worse than
// none - Inspector would show it as "not bound" with no obvious next step).
// `error` is always left with a human-readable reason on false - a caller
// that only logs (the old behaviour here) is indistinguishable from Create
// having silently done nothing at all.
bool createAnimator(GameObject& object, const std::string& skeletonFile,
                    const std::vector<std::string>& clipFiles, std::string& error)
{
    Skeleton skeleton;
    const std::string skeletonPath = ensureSkeletonFile(skeletonFile, skeleton);
    if (skeletonPath.empty())
    {
        error = "Could not prepare a skeleton from '" + skeletonFile +
               "' - either it has no bones (LIMB_NODE/skin), or it read fine but the .rskel "
               "cache next to it failed to write. See the log for the exact reason.";
        Log::error("InspectorPanel: %s", error.c_str());
        return false;
    }
    std::vector<std::string> animationPaths;
    animationPaths.reserve(clipFiles.size());
    for (const std::string& clipFile : clipFiles)
    {
        if (!ensureAnimationFiles(clipFile, skeleton, animationPaths))
        {
            error = "Could not prepare an animation from '" + clipFile +
                   "' - either it has no animation stack matching the skeleton above, or it "
                   "read fine but the .ranim cache next to it failed to write. See the log for "
                   "the exact reason.";
            Log::error("InspectorPanel: %s", error.c_str());
            return false;
        }
    }
    const AnimationSetHandle handle = Animations().loadFromFiles(skeletonPath, animationPaths);
    if (!handle.valid())
    {
        error = "Skeleton and clips converted to '" + skeletonPath +
               "' and its .ranim files, but AnimationManager::loadFromFiles() still could not "
               "bind them - see the log.";
        Log::error("InspectorPanel: %s", error.c_str());
        return false;
    }
    Animator* animator = object.addComponent<Animator>();
    if (!animator)
    {
        error = "'" + object.name() + "' already has an Animator component.";
        return false;
    }
    animator->bind(handle);
    return true;
}

// One component's row: bullet + name, with a small remove button
// right-aligned - the editor had no way at all to detach a component once
// added, and a direct button reads faster than a context menu for the one
// action offered here. Returns true the frame the button is clicked - the
// caller must stop touching that component's pointer immediately (it may
// already be gone by the time drawComponentList() processes the removal,
// once every component this frame has had its turn) and must not call this
// twice for the same slot in one frame.
bool drawComponentHeader(EditorApplication& app, const char* label, Component& component)
{
    ImGui::PushID(label);
    // A rule and a gap above every component: an object carrying a material,
    // a Fracture, a collider and a body runs their fields into one another
    // otherwise, with nothing to say where one ends and the next starts.
    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();
    ImGui::TextColored(ImVec4(0.55f, 0.78f, 1.0f, 1.0f), "%s", label);
    ImGui::SameLine();
    bool active = component.active();
    if (ImGui::Checkbox("Enabled", &active))
    {
        component.setActive(active);
        app.markDirty();
    }
    ImGui::SameLine(ImGui::GetWindowContentRegionMax().x - 22.0f);
    const bool clicked = ImGui::SmallButton(ICON_MDI_DELETE);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Remove this component");
    ImGui::PopID();
    return clicked;
}

template <class T, class Draw>
void drawComponentInstances(GameObject& object, EditorApplication& app, Component*& toRemove,
                            const char* label, Draw&& draw)
{
    object.forEachComponent<T>([&](T& component)
    {
        ImGui::PushID(static_cast<int>(component.id()));
        if (drawComponentHeader(app, label, component))
            toRemove = &component;
        else
            draw(component);
        ImGui::Spacing();
        ImGui::PopID();
    });
}

// A curated subset, not every KeyCode - the realistic choices for a camera
// movement binding (letters near WASD, arrows, the usual modifiers), not a
// combo a user has to hunt through 100+ entries of function/numpad/media
// keys to find "E" in.
constexpr KeyCode kBindableKeys[] = {
    KEY_W,       KEY_A,          KEY_S,        KEY_D,          KEY_Q,
    KEY_E,       KEY_R,          KEY_F,        KEY_C,          KEY_SPACE,
    KEY_LEFT_SHIFT, KEY_LEFT_CONTROL, KEY_LEFT_ALT, KEY_UP,     KEY_DOWN,
    KEY_LEFT,    KEY_RIGHT};

const char* keyLabel(KeyCode key)
{
    switch (key)
    {
    case KEY_W:
        return "W";
    case KEY_A:
        return "A";
    case KEY_S:
        return "S";
    case KEY_D:
        return "D";
    case KEY_Q:
        return "Q";
    case KEY_E:
        return "E";
    case KEY_R:
        return "R";
    case KEY_F:
        return "F";
    case KEY_C:
        return "C";
    case KEY_SPACE:
        return "Space";
    case KEY_LEFT_SHIFT:
        return "Left Shift";
    case KEY_LEFT_CONTROL:
        return "Left Ctrl";
    case KEY_LEFT_ALT:
        return "Left Alt";
    case KEY_UP:
        return "Up Arrow";
    case KEY_DOWN:
        return "Down Arrow";
    case KEY_LEFT:
        return "Left Arrow";
    case KEY_RIGHT:
        return "Right Arrow";
    default:
        return "(other)";
    }
}

// True if changed. `current` falls back to the bound key even when it is
// not one of kBindableKeys (an old scene, or one hand-edited outside this
// combo) - the combo just shows it as "(other)" rather than silently
// snapping to something else the moment the Inspector draws it.
bool drawKeyCombo(const char* label, KeyCode& current)
{
    bool changed = false;
    if (ImGui::BeginCombo(label, keyLabel(current)))
    {
        for (KeyCode key : kBindableKeys)
        {
            const bool selected = key == current;
            if (ImGui::Selectable(keyLabel(key), selected))
            {
                current = key;
                changed = true;
            }
            if (selected)
                ImGui::SetItemDefaultFocus();
        }
        ImGui::EndCombo();
    }
    return changed;
}

const char* mouseButtonLabel(MouseButton button)
{
    switch (button)
    {
    case LEFT:
        return "Left";
    case RIGHT:
        return "Right";
    case MIDDLE:
        return "Middle";
    }
    return "Right";
}

bool drawMouseButtonCombo(const char* label, MouseButton& current)
{
    bool changed = false;
    if (ImGui::BeginCombo(label, mouseButtonLabel(current)))
    {
        for (MouseButton button : {LEFT, RIGHT, MIDDLE})
        {
            const bool selected = button == current;
            if (ImGui::Selectable(mouseButtonLabel(button), selected))
            {
                current = button;
                changed = true;
            }
            if (selected)
                ImGui::SetItemDefaultFocus();
        }
        ImGui::EndCombo();
    }
    return changed;
}

// Common to FreeFly and FPS - same Action enum shape (Forward/Back/Left/
// Right/Up/Down/Sprint), same speed/look/pitch fields. Returns true if
// anything changed, so the caller knows whether to markDirty().
template <class ControllerType>
bool drawFreeLookController(ControllerType& controller)
{
    bool changed = false;
    ImGui::Indent(14.0f);

    f32 moveSpeed = controller.moveSpeed();
    if (ImGui::DragFloat("Move Speed", &moveSpeed, 0.1f, 0.01f, 10000.0f))
    {
        controller.setMoveSpeed(moveSpeed);
        changed = true;
    }
    f32 sprintMultiplier = controller.sprintMultiplier();
    if (ImGui::DragFloat("Sprint Multiplier", &sprintMultiplier, 0.05f, 1.0f, 100.0f, "%.2fx"))
    {
        controller.setSprintMultiplier(sprintMultiplier);
        changed = true;
    }
    f32 lookSpeed = controller.lookSpeed();
    if (ImGui::DragFloat("Look Speed", &lookSpeed, 0.005f, 0.001f, 5.0f))
    {
        controller.setLookSpeed(lookSpeed);
        changed = true;
    }
    f32 pitchLimit = controller.pitchLimit();
    if (ImGui::DragFloat("Pitch Limit", &pitchLimit, 0.5f, 1.0f, 89.9f, "%.1f°"))
    {
        controller.setPitchLimit(pitchLimit);
        changed = true;
    }
    bool invertY = controller.invertY();
    if (ImGui::Checkbox("Invert Y", &invertY))
    {
        controller.setInvertY(invertY);
        changed = true;
    }
    bool requireLookButton = controller.requiresLookButton();
    if (ImGui::Checkbox("Require Look Button Held", &requireLookButton))
    {
        controller.setRequireLookButton(requireLookButton);
        changed = true;
    }

    ImGui::SeparatorText("Keys");
    static const char* kActionLabels[] = {"Forward", "Back", "Left", "Right",
                                          "Up",      "Down", "Sprint"};
    for (u8 i = 0; i < static_cast<u8>(ControllerType::Action::Count); ++i)
    {
        const auto action = static_cast<typename ControllerType::Action>(i);
        KeyCode key = controller.key(action);
        ImGui::PushID(i);
        if (drawKeyCombo(kActionLabels[i], key))
        {
            controller.setKey(action, key);
            changed = true;
        }
        ImGui::PopID();
    }

    ImGui::Unindent(14.0f);
    return changed;
}

// Both moved to MaterialEditor (editor/src/MaterialEditor.h) so
// MaterialPanel can draw the same fields without duplicating them - every
// call site below now reads MaterialEditor::drawTextureSlot(...).

} // namespace

InspectorPanel::InspectorPanel(EditorApplication& app) : EditorPanel("Inspector", app)
{
}

InspectorPanel::~InspectorPanel()
{
    mTreePreview.destroy();
}

GameObject* InspectorPanel::drawObjectReferenceSlot(const char* label, const void* requesterKey,
                                                    GameObject* current, const char* emptyHint,
                                                    bool& cleared)
{
    cleared = false;
    GameObject* offered = nullptr;

    // The component's own address: unique among the fields on screen and the
    // same value every frame, unlike the ImGui id stack, which shifts with
    // the tree nodes and indents wrapped around the field.
    const u64 requesterId = static_cast<u64>(reinterpret_cast<uintptr_t>(requesterKey));
    ObjectPickRequest& pick = app().objectPick();
    const bool picking = pick.armedFor(requesterId);

    if (const u64 pickedId = pick.takeResult(requesterId))
        offered = app().scene().findGameObject(pickedId);

    ImGui::PushID(requesterKey);
    ImGui::TextUnformatted(label);
    ImGui::SameLine();

    const f32 buttonHeight = ImGui::GetFrameHeight();
    const f32 spacing = ImGui::GetStyle().ItemSpacing.x;
    const f32 nameWidth = ImGui::GetContentRegionAvail().x - buttonHeight - spacing;
    ImGui::Button(picking ? "Click an object in Hierarchy..."
                          : (current ? current->name().c_str() : emptyHint),
                 ImVec2(nameWidth > 0.0f ? nameWidth : -FLT_MIN, 0.0f));
    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kGameObjectDragPayload))
        {
            const u64 id = *static_cast<const u64*>(payload->Data);
            if (GameObject* dragged = app().scene().findGameObject(id))
                offered = dragged;
        }
        ImGui::EndDragDropTarget();
    }
    if (ImGui::IsItemHovered() && !picking)
        ImGui::SetTooltip("Drag an object from the Hierarchy, or use the eyedropper to click "
                         "one there.");

    ImGui::SameLine();
    if (picking)
        ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
    if (ImGui::Button(ICON_MDI_EYEDROPPER, ImVec2(buttonHeight, buttonHeight)))
    {
        if (picking)
            pick.cancel();
        else if (GameObject* owner = app().selection().resolve(app().scene()))
            pick.arm(requesterId, owner->id(), label);
    }
    if (picking)
        ImGui::PopStyleColor();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip(picking ? "Cancel picking (Escape also cancels)."
                                  : "Pick: the next object clicked in the Hierarchy fills this "
                                    "field, without changing the selection.");

    if (current && ImGui::Button("Clear"))
        cleared = true;

    ImGui::PopID();
    return offered;
}

bool InspectorPanel::drawOrbitTargetSlot(const void* requesterKey, GameObject*& target,
                                         glm::vec3& targetPoint)
{
    bool changed = false;
    bool cleared = false;
    GameObject* offered = drawObjectReferenceSlot("Target", requesterKey, target,
                                                  "(drag or pick an object, or set a point below)",
                                                  cleared);
    // Undo covers the discrete set/clear only: the point drag below fires
    // every frame the mouse moves and would bury the stack in one gesture.
    if (offered)
    {
        app().recordUndo();
        target = offered;
        changed = true;
    }
    if (cleared)
    {
        app().recordUndo();
        target = nullptr;
        changed = true;
    }
    if (!target && ImGui::DragFloat3("Target Point", &targetPoint.x, 0.05f))
        changed = true;
    return changed;
}

void InspectorPanel::onImGui()
{
    runPendingPrefabAction();
    GameObject* object = app().selection().resolve(app().scene());
    // A pick belongs to a field that is on screen: the moment the inspector
    // shows something else the field is gone, and a request nobody can see
    // would silently eat the next Hierarchy click.
    app().objectPick().validate(object ? object->id() : 0);
    if (app().objectPick().armed() && ImGui::IsKeyPressed(ImGuiKey_Escape))
        app().objectPick().cancel();
    if (!object)
    {
        ImGui::TextDisabled("No object selected");
        return;
    }
    drawHeader(*object);
    ImGui::SeparatorText("Transform");
    drawTransform(*object);
    ImGui::SeparatorText("Components");
    drawComponentList(*object);
}

void InspectorPanel::runPendingPrefabAction()
{
    const PrefabAction action = mPendingPrefabAction;
    const u64 id = mPendingPrefabObject;
    mPendingPrefabAction = PrefabAction::None;
    mPendingPrefabObject = 0;
    if (action == PrefabAction::None || id == 0)
        return;

    GameObject* object = app().scene().findGameObject(id);
    if (!object)
    {
        app().toasts().error("The object no longer exists");
        return;
    }

    switch (action)
    {
    case PrefabAction::Apply:
        app().applyToPrefab(*object);
        break;
    case PrefabAction::Revert:
        app().revertToPrefab(*object);
        break;
    case PrefabAction::Break:
        app().breakPrefabLink(*object);
        break;
    case PrefabAction::None:
        break;
    }
}

void InspectorPanel::drawPrefabLink(GameObject& object)
{
    if (!object.isPrefabInstance())
        return;

    const std::string& source = object.prefabSource();
    ImGui::TextDisabled(ICON_MDI_PACKAGE_VARIANT_CLOSED " Prefab");
    ImGui::SameLine();
    ImGui::TextUnformatted(FileSystem::fileName(source).c_str());
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("This object is an instance of %s.\n\nIts components and children come "
                          "from that file; its position, rotation and scale are its own.",
                          source.c_str());

    if (ImGui::Button(ICON_MDI_PACKAGE_UP " Apply to Prefab"))
    {
        mPendingPrefabAction = PrefabAction::Apply;
        mPendingPrefabObject = object.id();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", EditorApplication::applyToPrefabTooltip());

    ImGui::SameLine();
    if (ImGui::Button(ICON_MDI_PACKAGE_DOWN " Revert"))
    {
        mPendingPrefabAction = PrefabAction::Revert;
        mPendingPrefabObject = object.id();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", EditorApplication::revertToPrefabTooltip());

    ImGui::SameLine();
    if (ImGui::Button(ICON_MDI_LINK_OFF " Break Link"))
    {
        mPendingPrefabAction = PrefabAction::Break;
        mPendingPrefabObject = object.id();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", EditorApplication::breakPrefabLinkTooltip());

    ImGui::Separator();
}

void InspectorPanel::drawHeader(GameObject& object)
{
    drawPrefabLink(object);
    ImGui::TextDisabled("ID: %llu", static_cast<unsigned long long>(object.id()));

    bool active = object.active();
    if (ImGui::Checkbox("Active", &active))
    {
        object.setActive(active);
        app().markDirty();
    }
    ImGui::SameLine();
    bool visible = object.visible();
    if (ImGui::Checkbox("Visible", &visible))
    {
        object.setVisible(visible);
        app().markDirty();
    }
    ImGui::SameLine();
    bool isStatic = object.isStatic();
    if (ImGui::Checkbox("Static", &isStatic))
    {
        object.setStatic(isStatic);
        app().scene().rebuildStaticIndex();
        app().scene().rebuildDynamicIndex();
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Static geometry is indexed in the scene BVH, which culls it per camera "
                          "and per shadow cascade. Promise the transform will not move again.");

    char nameBuffer[256];
    std::strncpy(nameBuffer, object.name().c_str(), sizeof(nameBuffer) - 1);
    nameBuffer[sizeof(nameBuffer) - 1] = '\0';
    if (ImGui::InputText("Name", nameBuffer, sizeof(nameBuffer)))
    {
        object.setName(nameBuffer);
        app().markDirty();
    }

    char tagBuffer[256];
    std::strncpy(tagBuffer, object.tag().c_str(), sizeof(tagBuffer) - 1);
    tagBuffer[sizeof(tagBuffer) - 1] = '\0';
    if (ImGui::InputText("Tag", tagBuffer, sizeof(tagBuffer)))
    {
        object.setTag(tagBuffer);
        app().markDirty();
    }
}

namespace
{
// A SmallButton is shorter than the DragFloat3 it shares a line with, and
// being first it is what SameLine() lines the row up on - which left the
// field hanging below it. Square, exactly one frame high, matches.
bool resetButton(const char* id, const char* tooltip)
{
    const f32 size = ImGui::GetFrameHeight();
    const bool pressed = ImGui::Button(id, ImVec2(size, size));
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", tooltip);
    ImGui::SameLine();
    return pressed;
}
} // namespace

void InspectorPanel::drawTransform(GameObject& object)
{
    if (!ImGui::CollapsingHeader("Transform", ImGuiTreeNodeFlags_DefaultOpen))
        return;

    if (resetButton(ICON_MDI_RESTORE "##resetPosition", "Reset position to 0, 0, 0"))
    {
        app().recordUndo();
        object.setPosition(glm::vec3(0.0f));
        app().markDirty();
    }
    glm::vec3 position = object.position();
    if (ImGui::DragFloat3("Position", &position.x, 0.05f))
    {
        object.setPosition(position);
        app().markDirty();
    }

    // Displayed as Euler degrees, converted from the live quaternion every
    // frame - simplest editing surface for v1, at the usual cost of that
    // conversion: no guarantee of the same Euler triple across a gimbal-lock
    // pose. Revisit if that turns out to matter in practice.
    if (resetButton(ICON_MDI_RESTORE "##resetRotation", "Reset rotation to 0, 0, 0"))
    {
        app().recordUndo();
        object.setRotationDegrees(glm::vec3(0.0f));
        app().markDirty();
    }
    const glm::vec3 eulerRadians = glm::eulerAngles(object.rotation());
    glm::vec3 eulerDegrees = glm::degrees(eulerRadians);
    if (ImGui::DragFloat3("Rotation", &eulerDegrees.x, 0.5f))
    {
        object.setRotationDegrees(eulerDegrees);
        app().markDirty();
    }

    if (resetButton(ICON_MDI_RESTORE "##resetScale", "Reset scale to 1, 1, 1"))
    {
        app().recordUndo();
        object.setScale(glm::vec3(1.0f));
        app().markDirty();
    }
    glm::vec3 scale = object.scale();
    if (ImGui::DragFloat3("Scale", &scale.x, 0.02f))
    {
        object.setScale(scale);
        app().markDirty();
    }
}

void InspectorPanel::drawComponentList(GameObject& object)
{
    if (!ImGui::CollapsingHeader("Components", ImGuiTreeNodeFlags_DefaultOpen))
        return;

    // Removal happens once, after every component below has had its turn -
    // removing mid-loop would leave whichever component's `if` runs next
    // (drawAnimatorComponent, e.g.) holding a pointer into a slot that no
    // longer exists.
    Component* toRemove = nullptr;

    // Every block below is wrapped in PushID(label)/PopID() at the call site,
    // not just inside drawComponentHeader() (which pops its own before this
    // even starts): two components on the same object whose own fields share
    // a bare label - Orbit and Maya both have "Distance"/"Pitch"/"Yaw", say -
    // land in the same window-level ID scope otherwise. CollapsingHeader
    // (drawComponentHeader's own) does not push a scope for what follows it
    // the way TreeNode does, so nothing upstream was covering this.
    drawComponentInstances<Camera>(object, app(), toRemove, "Camera",
                                   [this](Camera& component) { drawCameraComponent(component); });
    drawComponentInstances<FreeFly>(object, app(), toRemove, "FreeFly", [this](FreeFly& component)
                                    {
                                        if (drawFreeLookController(component))
                                            app().markDirty();
                                    });
    drawComponentInstances<FPS>(object, app(), toRemove, "FPS", [this](FPS& component)
                                {
                                    if (drawFreeLookController(component))
                                        app().markDirty();
                                });
    object.forEachComponent<Light>([&](Light& light)
    {
        const char* label = "Light";
        switch (light.lightType())
        {
        case LightType::Directional: label = "DirectionalLight"; break;
        case LightType::Point: label = "PointLight"; break;
        case LightType::Spot: label = "SpotLight"; break;
        case LightType::Rectangle: label = "RectangleLight"; break;
        }
        ImGui::PushID(static_cast<int>(light.id()));
        if (drawComponentHeader(app(), label, light))
            toRemove = &light;
        else
            drawLightComponent(light);
        ImGui::PopID();
    });
    drawComponentInstances<MeshRenderer>(object, app(), toRemove, "MeshRenderer",
                                         [this, &object](MeshRenderer& component)
                                         { drawMeshRenderer(object, component); });
    drawComponentInstances<ReflectionProbe>(object, app(), toRemove, "ReflectionProbe",
                                             [this](ReflectionProbe& component)
                                             { drawReflectionProbe(component); });
    drawComponentInstances<Text3D>(object, app(), toRemove, "Text3D",
                                   [this](Text3D& component) { drawText3DComponent(component); });
    drawComponentInstances<Billboard>(object, app(), toRemove, "Billboard",
                                      [this](Billboard& component) { drawBillboardComponent(component); });
    drawComponentInstances<Waypoints>(object, app(), toRemove, "Waypoints",
                                      [this, &object](Waypoints& component)
                                      { drawWaypointsComponent(object, component); });
    drawComponentInstances<NavMeshSurface>(object, app(), toRemove, "NavMeshSurface",
                                           [this, &object](NavMeshSurface& component)
                                           { drawNavMeshSurfaceComponent(object, component); });
    drawComponentInstances<Agent>(object, app(), toRemove, "Agent",
                                  [this](Agent& component) { drawAgentComponent(component); });
    drawComponentInstances<Obstacle>(object, app(), toRemove, "Obstacle",
                                     [this](Obstacle& component)
                                     { drawObstacleComponent(component); });
    drawComponentInstances<Ragdoll>(object, app(), toRemove, "Ragdoll",
                                    [this, &object](Ragdoll& component)
                                    { drawRagdollComponent(object, component); });
    drawComponentInstances<SoftBody>(object, app(), toRemove, "SoftBody",
                                     [this](SoftBody& component)
                                     { drawSoftBodyComponent(component); });
    drawComponentInstances<Vehicle>(object, app(), toRemove, "Vehicle",
                                    [this, &object](Vehicle& component)
                                    { drawVehicleComponent(object, component); });
    drawComponentInstances<Motorcycle>(object, app(), toRemove, "Motorcycle",
                                       [this, &object](Motorcycle& component)
                                       { drawMotorcycleComponent(object, component); });
    drawComponentInstances<SkidMarks>(object, app(), toRemove, "SkidMarks",
                                      [this, &object](SkidMarks& component)
                                      { drawSkidMarksComponent(object, component); });
    drawComponentInstances<Fracture>(object, app(), toRemove, "Fracture",
                                     [this](Fracture& component)
                                     { drawFractureComponent(component); });
    drawComponentInstances<SelfDestroy>(object, app(), toRemove, "SelfDestroy",
                                        [this, &object](SelfDestroy& component)
                                        { drawSelfDestroyComponent(object, component); });
    drawComponentInstances<Collider>(object, app(), toRemove, "Collider",
                                     [this, &object](Collider& component)
                                     { drawColliderComponent(object, component); });
    drawComponentInstances<BoxCollider>(object, app(), toRemove, "BoxCollider",
                                        [this](BoxCollider& component)
                                        { drawBoxColliderComponent(component); });
    drawComponentInstances<SphereCollider>(object, app(), toRemove, "SphereCollider",
                                           [this](SphereCollider& component)
                                           { drawSphereColliderComponent(component); });
    drawComponentInstances<CapsuleCollider>(object, app(), toRemove, "CapsuleCollider",
                                            [this](CapsuleCollider& component)
                                            { drawCapsuleColliderComponent(component); });
    drawComponentInstances<PlaneCollider>(object, app(), toRemove, "PlaneCollider",
                                          [this, &object](PlaneCollider& component)
                                          { drawPlaneColliderComponent(object, component); });
    drawComponentInstances<MeshCollider>(object, app(), toRemove, "MeshCollider",
                                         [this, &object](MeshCollider& component)
                                         { drawMeshColliderComponent(object, component); });
    // The RigidBody Scene creates under a lone collider (no RigidBody
    // authored) is not shown through the normal removable header - the user
    // never added it and removing it here would just make Scene recreate it
    // on the next collider edit. It shows as plain text instead, and adding a
    // real RigidBody through "Add Component" promotes this same instance.
    if (Physics::RigidBody* implicitBody = object.getComponent<Physics::RigidBody>();
        implicitBody && implicitBody->isImplicit())
    {
        ImGui::TextDisabled(ICON_MDI_CUBE_OUTLINE " Static collision body (implicit, from the "
                                                  "colliders below)");
    }
    else
    {
        drawComponentInstances<Physics::RigidBody>(object, app(), toRemove, "RigidBody",
                                                    [this, &object](Physics::RigidBody& component)
                                                    { drawRigidBodyComponent(object, component); });
    }
    // Joint subclasses share the Joint component slot internally, but they
    // are authored as distinct components. Drawing each concrete class also
    // keeps the editor from offering an in-place class change: removing the
    // current joint from inside forEachComponent() used to leave that loop
    // advancing through a freed pointer.
    drawComponentInstances<Physics::DistanceJoint>(
        object, app(), toRemove, "DistanceJoint",
        [this, &object](Physics::DistanceJoint& component)
        { drawJointComponent(object, component); });
    drawComponentInstances<Physics::FixedJoint>(
        object, app(), toRemove, "FixedJoint", [this, &object](Physics::FixedJoint& component)
        { drawJointComponent(object, component); });
    drawComponentInstances<Physics::HingeJoint>(
        object, app(), toRemove, "HingeJoint", [this, &object](Physics::HingeJoint& component)
        { drawJointComponent(object, component); });
    drawComponentInstances<Physics::SliderJoint>(
        object, app(), toRemove, "SliderJoint", [this, &object](Physics::SliderJoint& component)
        { drawJointComponent(object, component); });
    drawComponentInstances<Physics::PistonJoint>(
        object, app(), toRemove, "PistonJoint", [this, &object](Physics::PistonJoint& component)
        { drawJointComponent(object, component); });
    drawComponentInstances<Physics::UniversalJoint>(
        object, app(), toRemove, "UniversalJoint",
        [this, &object](Physics::UniversalJoint& component)
        { drawJointComponent(object, component); });
    drawComponentInstances<Physics::PointJoint>(
        object, app(), toRemove, "PointJoint", [this, &object](Physics::PointJoint& component)
        { drawJointComponent(object, component); });
    drawComponentInstances<Physics::WheelJoint>(
        object, app(), toRemove, "WheelJoint", [this, &object](Physics::WheelJoint& component)
        { drawJointComponent(object, component); });
    drawComponentInstances<AudioPlayer>(object, app(), toRemove, "AudioPlayer",
                                        [this](AudioPlayer& component) { drawAudioPlayerComponent(component); });
    drawComponentInstances<ZenBehaviour>(object, app(), toRemove, "Zen Behaviour",
                                         [this, &object](ZenBehaviour& component)
                                         { drawZenBehaviourComponent(object, component); });
    drawComponentInstances<BoneAttachment>(object, app(), toRemove, "BoneAttachment",
                                            [this](BoneAttachment& component)
                                            { drawBoneAttachmentComponent(component); });
    drawComponentInstances<MorphRenderer>(object, app(), toRemove, "MorphRenderer",
                                          [this](MorphRenderer& component)
                                          { drawMorphRendererComponent(component); });
    drawComponentInstances<TagAttachment>(object, app(), toRemove, "TagAttachment",
                                          [this](TagAttachment& component)
                                          { drawTagAttachmentComponent(component); });
    if (Orbit* orbit = object.getComponent<Orbit>())
    {
        ImGui::PushID("Orbit");
        if (drawComponentHeader(app(), "Orbit", *orbit))
            toRemove = orbit;
        else
            drawOrbitComponent(object, *orbit);
        ImGui::PopID();
    }
    if (Maya* maya = object.getComponent<Maya>())
    {
        ImGui::PushID("Maya");
        if (drawComponentHeader(app(), "Maya", *maya))
            toRemove = maya;
        else
            drawMayaComponent(object, *maya);
        ImGui::PopID();
    }
    if (ThirdPerson* thirdPerson = object.getComponent<ThirdPerson>())
    {
        ImGui::PushID("ThirdPerson");
        if (drawComponentHeader(app(), "ThirdPerson", *thirdPerson))
            toRemove = thirdPerson;
        else
            drawThirdPersonComponent(object, *thirdPerson);
        ImGui::PopID();
    }
    if (Animator* animator = object.getComponent<Animator>())
    {
        ImGui::PushID("Animator");
        if (drawComponentHeader(app(), "Animator", *animator))
            toRemove = animator;
        else
            drawAnimatorComponent(*animator);
        ImGui::PopID();
    }
    if (ParticleEffect* effect = object.getComponent<ParticleEffect>())
    {
        ImGui::PushID("ParticleEffect");
        if (drawComponentHeader(app(), "ParticleEffect", *effect))
            toRemove = effect;
        else
            drawParticleEffectComponent(*effect);
        ImGui::PopID();
    }
    if (ParticleEmitter* emitter = object.getComponent<ParticleEmitter>())
    {
        ImGui::PushID("ParticleEmitter");
        if (drawComponentHeader(app(), "ParticleEmitter", *emitter))
            toRemove = emitter;
        else
            drawParticleEmitterComponent(*emitter);
        ImGui::PopID();
    }
    const auto markerWarning = []()
    {
        ImGui::TextDisabled("Properties are not editor-serializable yet; only Enabled is saved.");
    };
    if (Terrain* component = object.getComponent<Terrain>())
    {
        ImGui::PushID("Terrain");
        if (drawComponentHeader(app(), "Terrain", *component))
            toRemove = component;
        else
            drawTerrainComponent(*component);
        ImGui::PopID();
    }
    if (Landscape* component = object.getComponent<Landscape>())
    {
        ImGui::PushID("Landscape");
        if (drawComponentHeader(app(), "Landscape", *component))
            toRemove = component;
        else
            markerWarning();
        ImGui::PopID();
    }
    if (Road* component = object.getComponent<Road>())
    {
        ImGui::PushID("Road");
        if (drawComponentHeader(app(), "Road", *component))
            toRemove = component;
        else
            drawRoadComponent(object, *component);
        ImGui::PopID();
    }
    if (Grass* component = object.getComponent<Grass>())
    {
        ImGui::PushID("Grass");
        if (drawComponentHeader(app(), "Grass", *component))
            toRemove = component;
        else
            drawGrassComponent(*component);
        ImGui::PopID();
    }
    if (TiledTerrain* component = object.getComponent<TiledTerrain>())
    {
        ImGui::PushID("TiledTerrain");
        if (drawComponentHeader(app(), "TiledTerrain", *component))
            toRemove = component;
        else
            drawTiledTerrainComponent(*component);
        ImGui::PopID();
    }
    if (Hair* component = object.getComponent<Hair>())
    {
        ImGui::PushID("Hair");
        if (drawComponentHeader(app(), "Hair", *component))
            toRemove = component;
        else
            drawHairComponent(*component);
        ImGui::PopID();
    }
    if (Forest* component = object.getComponent<Forest>())
    {
        ImGui::PushID("Forest");
        if (drawComponentHeader(app(), "Forest", *component))
            toRemove = component;
        else
            drawForestComponent(*component);
        ImGui::PopID();
    }
    if (Ocean* component = object.getComponent<Ocean>())
    {
        ImGui::PushID("Ocean");
        if (drawComponentHeader(app(), "Ocean", *component))
            toRemove = component;
        else
            drawOceanComponent(*component);
        ImGui::PopID();
    }
    if (Water* component = object.getComponent<Water>())
    {
        ImGui::PushID("Water");
        if (drawComponentHeader(app(), "Water", *component))
            toRemove = component;
        else
            drawWaterComponent(object, *component);
        ImGui::PopID();
    }
    if (Mirror* component = object.getComponent<Mirror>())
    {
        ImGui::PushID("Mirror");
        if (drawComponentHeader(app(), "Mirror", *component))
            toRemove = component;
        else
            drawMirrorComponent(object, *component);
        ImGui::PopID();
    }
    if (VoxelWorldComponent* component = object.getComponent<VoxelWorldComponent>())
    {
        ImGui::PushID("VoxelWorld");
        if (drawComponentHeader(app(), "Voxel World", *component))
            toRemove = component;
        else
            drawVoxelWorldComponent(*component);
        ImGui::PopID();
    }

    if (toRemove)
    {
        object.removeComponent(toRemove);
        app().markDirty();
    }

    ImGui::Separator();
    drawAddComponentSection(object);
}

void InspectorPanel::drawTerrainComponent(Terrain& terrain)
{
    bool changed = false;
    ImGui::Indent(14.0f);
    ImGui::TextUnformatted("Heightmap");
    ImGui::Button(terrain.heightmapFile().empty() ? "Drop image asset here" : terrain.heightmapFile().c_str(),
                  ImVec2(-FLT_MIN, 0.0f));
    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
        {
            const std::string path(static_cast<const char*>(payload->Data), payload->DataSize);
            if (terrain.loadFile(path.c_str(), terrain.cellSize(), terrain.heightScale(),
                                  glm::max(1u, terrain.maxLod()), terrain.uvTiles()))
                changed = true;
        }
        ImGui::EndDragDropTarget();
    }
    ImGui::Text("Heightmap: %s", terrain.heightmapFile().empty() ? "(memory)" : terrain.heightmapFile().c_str());
    ImGui::Text("Size: %u x %u", terrain.width(), terrain.height());
    ImGui::Text("Patches: %u", terrain.patchCount());
    ImGui::Text("Triangles: %u", terrain.triangleCount());
    ImGui::Text("Cell size: %.3f", terrain.cellSize());
    ImGui::Text("Height scale: %.3f", terrain.heightScale());
    f32 uvTiles = terrain.uvTiles();
    if (ImGui::DragFloat("UV tiles", &uvTiles, 0.1f, 0.01f, 10000.0f))
    {
        terrain.setUvTiles(uvTiles);
        changed = true;
    }
    ImGui::Text("Max LOD: %u", terrain.maxLod());
    bool receiveShadows = terrain.receivesShadows();
    if (ImGui::Checkbox("Receive shadows", &receiveShadows))
    {
        terrain.setReceiveShadows(receiveShadows);
        changed = true;
    }
    Material& material = terrain.material();
    if (ImGui::CollapsingHeader("Terrain surface", ImGuiTreeNodeFlags_DefaultOpen))
    {
        changed |= ImGui::ColorEdit3("Tint", &material.params.baseColor.x);
        changed |= ImGui::SliderFloat("Roughness", &material.params.surface.x, 0.04f, 1.0f);
        changed |= ImGui::SliderFloat("Low layer end", &material.params.custom0.x, 0.01f, 0.5f);
        changed |= ImGui::SliderFloat("High layer start", &material.params.custom0.y, 0.5f, 0.99f);
        changed |= ImGui::SliderFloat("Rock slope start", &material.params.custom0.z, 0.0f, 0.8f);
        changed |= ImGui::SliderFloat("Rock slope end", &material.params.custom0.w,
                                      material.params.custom0.z + 0.001f, 1.0f);
        changed |= ImGui::DragFloat("Macro tiles", &material.params.custom1.x, 0.05f,
                                    0.01f, 1000.0f);
        changed |= ImGui::SliderFloat("Macro strength", &material.params.custom1.y, 0.0f, 1.0f);
        changed |= ImGui::SliderFloat("Splat strength", &material.params.custom1.z, 0.0f, 1.0f);
        changed |= ImGui::DragFloat("Rock world scale", &material.params.custom1.w, 0.005f,
                                    0.001f, 100.0f);
        changed |= MaterialEditor::drawFlagCheckbox("Cast shadow", MaterialCastShadow, material);
        ImGui::SameLine();
        changed |=
            MaterialEditor::drawFlagCheckbox("Receive shadow", MaterialReceiveShadow, material);

        ImGui::TextDisabled("Automatic weights: low / base / cliff / high altitude");
        changed |= MaterialEditor::drawTextureSlot(app(), "Base / grass", SlotAlbedo, material);
        changed |= MaterialEditor::drawTextureSlot(app(), "Cliff / rock", SlotNormal, material);
        changed |= MaterialEditor::drawTextureSlot(app(), "Low / sand", SlotSurface, material);
        changed |= MaterialEditor::drawTextureSlot(app(), "High / snow", SlotDetail, material);
        changed |= MaterialEditor::drawTextureSlot(app(), "RGBA splat map", SlotColorMap, material);
        changed |= MaterialEditor::drawTextureSlot(app(), "Macro colour", SlotHeight, material);
    }

    if (ImGui::CollapsingHeader("Vegetation generation"))
    {
        if (ImGui::CollapsingHeader("Terrain asset maps", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::TextDisabled("Height, surface splat e vegetacao sao guardados como PNG/RGBA");
            ImGui::Text("Heightmap: %s", terrain.heightmapFile().empty()
                                           ? "(memoria)"
                                           : terrain.heightmapFile().c_str());
            ImGui::Text("Splat: %s", terrain.surfaceSplatFile().empty()
                                        ? (terrain.hasSurfaceSplat() ? "(editada)" : "(none)")
                                        : terrain.surfaceSplatFile().c_str());
            ImGui::Text("Vegetacao: %s", terrain.vegetationMaskFile().empty()
                                            ? (terrain.hasVegetationMask() ? "(editada)" : "(none)")
                                            : terrain.vegetationMaskFile().c_str());

            ImGui::Button("Drop surface splat RGBA", ImVec2(-FLT_MIN, 0.0f));
            if (ImGui::BeginDragDropTarget())
            {
                if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
                {
                    const std::string path(static_cast<const char*>(payload->Data), payload->DataSize);
                    app().recordUndo();
                    changed |= terrain.loadSurfaceSplat(path.c_str());
                }
                ImGui::EndDragDropTarget();
            }
            ImGui::Button("Drop vegetation mask RGBA", ImVec2(-FLT_MIN, 0.0f));
            if (ImGui::BeginDragDropTarget())
            {
                if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
                {
                    const std::string path(static_cast<const char*>(payload->Data), payload->DataSize);
                    app().recordUndo();
                    changed |= terrain.loadVegetationMask(path.c_str());
                }
                ImGui::EndDragDropTarget();
            }
            if (ImGui::Button("Create automatic splat"))
            {
                app().recordUndo();
                changed |= terrain.createSurfaceSplat();
            }
            ImGui::SameLine();
            if (ImGui::Button("Create blank vegetation mask"))
            {
                app().recordUndo();
                changed |= terrain.createVegetationMask();
            }
            if (terrain.owner() && ImGui::Button("Save Terrain Assets", ImVec2(-FLT_MIN, 0.0f)))
            {
                const std::filesystem::path directory =
                    std::filesystem::path(RADION_ASSET_DIR) / "terrain";
                std::error_code error;
                std::filesystem::create_directories(directory, error);
                const std::string stem = "terrain_" + std::to_string(terrain.owner()->id());
                const std::filesystem::path height = directory / (stem + "_height.png");
                const std::filesystem::path splat = directory / (stem + "_splat.png");
                const std::filesystem::path vegetation = directory / (stem + "_vegetation.png");
                bool saved = terrain.saveHeightmap(height.string().c_str());
                if (terrain.hasSurfaceSplat())
                    saved = terrain.saveSurfaceSplat(splat.string().c_str()) && saved;
                if (terrain.hasVegetationMask())
                    saved = terrain.saveVegetationMask(vegetation.string().c_str()) && saved;
                if (saved)
                {
                    app().markDirty();
                    Log::info("Terrain assets saved for object %llu", terrain.owner()->id());
                }
                else
                    Log::error("Could not save Terrain assets for object %llu", terrain.owner()->id());
            }
        }

        ImGui::SeparatorText("RGBA Vegetation Mask");
        ImGui::TextDisabled("R grass, G flowers, B bushes, A trees");
        ImGui::Button(terrain.vegetationMaskFile().empty()
                          ? (terrain.hasVegetationMask() ? "Unsaved painted mask" : "Drop mask image here")
                          : terrain.vegetationMaskFile().c_str(),
                      ImVec2(-FLT_MIN, 0.0f));
        if (ImGui::BeginDragDropTarget())
        {
            if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
            {
                const std::string path(static_cast<const char*>(payload->Data), payload->DataSize);
                if (terrain.loadVegetationMask(path.c_str()))
                    changed = true;
            }
            ImGui::EndDragDropTarget();
        }
        if (ImGui::Button("New blank mask"))
        {
            app().recordUndo();
            changed |= terrain.createVegetationMask();
        }
        ImGui::BeginDisabled(!terrain.hasVegetationMask());
        ImGui::SameLine();
        if (ImGui::Button("Grass full"))
        {
            app().recordUndo();
            terrain.fillVegetation(Terrain::VegetationChannel::Grass, 1.0f);
            changed = true;
        }
        ImGui::SameLine();
        if (ImGui::Button("Grass clear"))
        {
            app().recordUndo();
            terrain.fillVegetation(Terrain::VegetationChannel::Grass, 0.0f);
            changed = true;
        }
        if (ImGui::Button("Trees full"))
        {
            app().recordUndo();
            terrain.fillVegetation(Terrain::VegetationChannel::Trees, 1.0f);
            changed = true;
        }
        ImGui::SameLine();
        if (ImGui::Button("Trees clear"))
        {
            app().recordUndo();
            terrain.fillVegetation(Terrain::VegetationChannel::Trees, 0.0f);
            changed = true;
        }
        ImGui::EndDisabled();

        auto drawSettings = [&](const char* label, Terrain::VegetationSettings& settings) {
            bool settingsChanged = false;
            ImGui::PushID(label);
            ImGui::SeparatorText(label);
            settingsChanged |= ImGui::DragFloat("Spacing", &settings.spacing, 0.1f, 0.05f, 10000.0f);
            settingsChanged |= ImGui::SliderFloat("Density", &settings.density, 0.0f, 1.0f);
            settingsChanged |= ImGui::SliderFloat("Jitter", &settings.jitter, 0.0f, 1.0f);
            settingsChanged |= ImGui::DragFloatRange2("Height range", &settings.minimumHeight,
                                                      &settings.maximumHeight, 0.25f,
                                                      -1000000.0f, 1000000.0f);
            settingsChanged |= ImGui::SliderFloat("Maximum slope", &settings.maximumSlopeDegrees,
                                                  0.0f, 89.0f, "%.1f deg");
            settingsChanged |= ImGui::DragFloatRange2("Scale range", &settings.minimumScale,
                                                      &settings.maximumScale, 0.01f,
                                                      0.01f, 100.0f);
            settingsChanged |= ImGui::InputScalar("Seed", ImGuiDataType_U32, &settings.seed);
            settingsChanged |= ImGui::InputScalar("Maximum instances", ImGuiDataType_U32,
                                                  &settings.maximumInstances);
            ImGui::PopID();
            return settingsChanged;
        };

        changed |= drawSettings("Grass", terrain.grassGenerationSettings());
        Grass* grass = terrain.owner() ? terrain.owner()->getComponent<Grass>() : nullptr;
        if (!grass)
            ImGui::TextDisabled("Add a Grass component to this object and configure its atlas.");
        else if (grass->regionCount() == 0)
            ImGui::TextDisabled("Grass needs at least one atlas region before generation.");
        ImGui::BeginDisabled(!grass || grass->regionCount() == 0);
        if (ImGui::Button("Generate grass", ImVec2(-FLT_MIN, 0.0f)))
        {
            app().recordUndo();
            terrain.generateGrass(*grass, true);
            changed = true;
        }
        ImGui::EndDisabled();

        changed |= drawSettings("Trees", terrain.treeGenerationSettings());
        Forest* forest = terrain.owner() ? terrain.owner()->getComponent<Forest>() : nullptr;
        if (!forest)
            ImGui::TextDisabled("Add a Forest component to this object and add tree species.");
        else if (forest->speciesCount() == 0)
            ImGui::TextDisabled("Forest needs at least one species before generation.");
        ImGui::BeginDisabled(!forest || forest->speciesCount() == 0);
        if (ImGui::Button("Generate trees", ImVec2(-FLT_MIN, 0.0f)))
        {
            app().recordUndo();
            terrain.generateTrees(*forest, true);
            changed = true;
        }
        ImGui::EndDisabled();
    }
    if (changed)
    {
        material.flags |= MaterialLit | MaterialTerrain;
        material.paramsDirty = true;
        app().markDirty();
    }
    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawVoxelWorldComponent(VoxelWorldComponent& voxelWorld)
{
    ImGui::Indent(14.0f);
    bool changed = false;

    ImGui::SeparatorText("World");
    int seed = static_cast<int>(voxelWorld.seed());
    if (ImGui::InputInt("Seed", &seed))
    {
        voxelWorld.setSeed(static_cast<u32>(std::max(0, seed)));
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Terrain generator seed. The same seed and settings reproduce the "
                          "same world.");
    int radius = voxelWorld.chunkRadius();
    if (ImGui::DragInt("Chunk radius", &radius, 1.0f, 0, 32))
    {
        voxelWorld.setChunkRadius(radius);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Chunks kept meshed around the origin (VoxelStreamer view radius). "
                          "Generation itself runs one ring wider than this.");
    int originId = static_cast<int>(voxelWorld.originObjectId());
    if (ImGui::InputInt("Origin GameObject ID", &originId))
    {
        voxelWorld.setOriginObjectId(static_cast<u64>(std::max(0, originId)));
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("GameObject the streaming origin follows every frame. Zero falls back "
                          "to this object.");
    char atlas[256];
    std::snprintf(atlas, sizeof(atlas), "%s", voxelWorld.atlasFile().c_str());
    if (ImGui::InputText("Atlas file", atlas, sizeof(atlas)))
    {
        voxelWorld.setAtlasFile(atlas);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Texture atlas the block faces sample from. Changing it rebuilds the "
                          "three voxel materials.");
    char editsFile[256];
    std::snprintf(editsFile, sizeof(editsFile), "%s", voxelWorld.editsFile().c_str());
    if (ImGui::InputText("Edits file", editsFile, sizeof(editsFile)))
    {
        voxelWorld.setEditsFile(editsFile);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Where the edited blocks are written, beside the scene. The terrain "
                          "itself comes back from the seed, so only what somebody changed by "
                          "hand needs a file.");
    if (ImGui::Button("Save edits"))
    {
        if (voxelWorld.saveEdits(voxelWorld.editsFile().c_str()))
            changed = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("Load edits"))
    {
        if (voxelWorld.loadEdits(voxelWorld.editsFile().c_str()))
            changed = true;
    }
    ImGui::SameLine();
    ImGui::Text("%zu blocks", voxelWorld.editedBlocks());

    ImGui::SeparatorText("Block palette");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("What the world is made of. Each block names its tile in the atlas per "
                          "face, so a texture pack is a change of coordinates and not of code. "
                          "Ids are positional: editing a block keeps everything already placed.");
    for (Voxel::BlockId id = 1; id < voxelWorld.blockCount(); ++id)
    {
        const Voxel::BlockDefinition* current = voxelWorld.blockDefinition(id);
        if (!current)
            continue;
        ImGui::PushID(static_cast<int>(id));
        if (ImGui::TreeNode(current->name.c_str()))
        {
            Voxel::BlockDefinition edited = *current;
            bool blockChanged = false;

            char name[64];
            std::snprintf(name, sizeof(name), "%s", edited.name.c_str());
            if (ImGui::InputText("Name", name, sizeof(name)))
            {
                edited.name = name;
                blockChanged = true;
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("The terrain generator asks for its blocks by name: grass, "
                                  "dirt, stone, sand, gravel, bedrock, water, snow, log, leaves "
                                  "and the four ores. A name it cannot find is simply left out "
                                  "of the world.");

            const char* renderTypes[] = {"Opaque", "Cutout", "Transparent"};
            int renderType = static_cast<int>(edited.renderType);
            if (ImGui::Combo("Render", &renderType, renderTypes, 3))
            {
                edited.renderType = static_cast<Voxel::BlockRenderType>(renderType);
                edited.transparent = edited.renderType != Voxel::BlockRenderType::Opaque;
                blockChanged = true;
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Opaque hides what is behind it and hides its neighbours' "
                                  "faces. Cutout keeps depth and drops the atlas's empty texels, "
                                  "for leaves. Transparent blends and writes no depth, for "
                                  "water.");
            if (ImGui::Checkbox("Solid", &edited.solid))
                blockChanged = true;
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Whether a ray stops on it and whether it will hold a player "
                                  "up. Water is not solid.");

            int tile[2] = {static_cast<int>(edited.faces[0].atlasX),
                           static_cast<int>(edited.faces[0].atlasY)};
            if (ImGui::DragInt2("All faces", tile, 0.1f, 0, 31))
            {
                for (Voxel::BlockFaceMaterial& face : edited.faces)
                {
                    face.atlasX = static_cast<u16>(tile[0]);
                    face.atlasY = static_cast<u16>(tile[1]);
                }
                blockChanged = true;
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Atlas column and row for every face at once. terrain.png is "
                                  "16x16 tiles: grass top is 0,0, its side 3,0, dirt 2,0, stone "
                                  "1,0, sand 2,1, log side 4,1, leaves 4,3, water 13,12.");

            const char* faceNames[] = {"-X", "+X", "Bottom", "Top", "-Z", "+Z"};
            for (usize face = 0; face < edited.faces.size(); ++face)
            {
                int faceTile[2] = {static_cast<int>(edited.faces[face].atlasX),
                                   static_cast<int>(edited.faces[face].atlasY)};
                ImGui::PushID(static_cast<int>(face));
                if (ImGui::DragInt2(faceNames[face], faceTile, 0.1f, 0, 31))
                {
                    edited.faces[face].atlasX = static_cast<u16>(faceTile[0]);
                    edited.faces[face].atlasY = static_cast<u16>(faceTile[1]);
                    blockChanged = true;
                }
                ImGui::PopID();
            }

            if (blockChanged)
            {
                voxelWorld.setBlockDefinition(id, edited);
                changed = true;
            }
            ImGui::TreePop();
        }
        ImGui::PopID();
    }
    if (ImGui::Button("Add block"))
    {
        Voxel::BlockDefinition definition;
        definition.name = "block " + std::to_string(voxelWorld.blockCount());
        voxelWorld.addBlock(definition);
        changed = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("Reset palette"))
    {
        voxelWorld.resetBlocksToDefault();
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Back to the fourteen blocks the engine ships, on terrain.png's own "
                          "tiles.");
    if (ImGui::Button("Regenerate world"))
    {
        app().recordUndo();
        voxelWorld.regenerate();
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Reapplies terrain and streaming settings, which drops every loaded "
                          "chunk and streams it back in around the origin.");

    ImGui::SeparatorText("Terrain");
    bool flat = voxelWorld.flat();
    if (ImGui::Checkbox("Flat world", &flat))
    {
        voxelWorld.setFlat(flat);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("A table at the base surface height, with the noise ignored - somewhere "
                          "to build on. Caves, ores and trees keep their own switches, so a clean "
                          "slab means turning those off too.");
    int minY = voxelWorld.minWorldY();
    if (ImGui::InputInt("Min world Y", &minY))
    {
        voxelWorld.setMinWorldY(minY);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Lowest world Y the vertical chunk band covers. Clamped below max "
                          "world Y.");
    int maxY = voxelWorld.maxWorldY();
    if (ImGui::InputInt("Max world Y", &maxY))
    {
        voxelWorld.setMaxWorldY(maxY);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Highest world Y the vertical chunk band covers. Clamped above min "
                          "world Y.");
    int waterLevel = voxelWorld.waterLevel();
    if (ImGui::InputInt("Water level", &waterLevel))
    {
        voxelWorld.setWaterLevel(waterLevel);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("World Y at and below which air becomes water.");
    f32 baseSurfaceHeight = voxelWorld.baseSurfaceHeight();
    if (ImGui::DragFloat("Base surface height", &baseSurfaceHeight, 0.5f, -1000.0f, 1000.0f))
    {
        voxelWorld.setBaseSurfaceHeight(baseSurfaceHeight);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Surface height with zero contribution from the continental and "
                          "detail noise layers.");
    f32 continentalAmplitude = voxelWorld.continentalAmplitude();
    if (ImGui::DragFloat("Continental amplitude", &continentalAmplitude, 0.5f, 0.0f, 500.0f))
    {
        voxelWorld.setContinentalAmplitude(continentalAmplitude);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Low frequency height variation added on top of the base surface "
                          "height.");
    f32 detailAmplitude = voxelWorld.detailAmplitude();
    if (ImGui::DragFloat("Detail amplitude", &detailAmplitude, 0.1f, 0.0f, 200.0f))
    {
        voxelWorld.setDetailAmplitude(detailAmplitude);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("High frequency height variation layered over the continental shape.");
    int minSurfaceHeight = voxelWorld.minSurfaceHeight();
    if (ImGui::DragInt("Min surface height", &minSurfaceHeight, 1.0f, -1000, 1000))
    {
        voxelWorld.setMinSurfaceHeight(minSurfaceHeight);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Clamp floor for the generated surface height. Clamped below max "
                          "surface height.");
    int maxSurfaceHeight = voxelWorld.maxSurfaceHeight();
    if (ImGui::DragInt("Max surface height", &maxSurfaceHeight, 1.0f, -1000, 1000))
    {
        voxelWorld.setMaxSurfaceHeight(maxSurfaceHeight);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Clamp ceiling for the generated surface height. Clamped above min "
                          "surface height.");
    f32 reliefFrequency = voxelWorld.reliefFrequency();
    if (ImGui::DragFloat("Relief frequency", &reliefFrequency, 0.0001f, 0.0001f, 0.05f, "%.4f"))
    {
        voxelWorld.setReliefFrequency(reliefFrequency);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How fast flat country turns into mountain range. Lower means larger "
                          "regions of the same character; it scales the continental amplitude "
                          "rather than adding height, so no biome border shows a step.");

    ImGui::SeparatorText("Biomes");
    bool biomes = voxelWorld.biomes();
    if (ImGui::Checkbox("Biomes", &biomes))
    {
        voxelWorld.setBiomes(biomes);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Off makes the whole world plains: grass surface, dirt filler. Use it "
                          "to isolate a terrain problem from a biome one.");
    ImGui::BeginDisabled(!biomes);
    f32 biomeFrequency = voxelWorld.biomeFrequency();
    if (ImGui::DragFloat("Biome frequency", &biomeFrequency, 0.0002f, 0.0005f, 0.05f, "%.4f"))
    {
        voxelWorld.setBiomeFrequency(biomeFrequency);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Voronoi cell size for the biome map, in blocks per cell = 1 / this. "
                          "0.0045 gives cells about 220 blocks across.");
    ImGui::EndDisabled();

    ImGui::SeparatorText("Caves");
    bool caves = voxelWorld.caves();
    if (ImGui::Checkbox("Caves", &caves))
    {
        voxelWorld.setCaves(caves);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Carves tunnels out of the generated ground. Off leaves it solid.");
    ImGui::BeginDisabled(!caves);
    f32 caveFrequency = voxelWorld.caveFrequency();
    if (ImGui::DragFloat("Cave frequency", &caveFrequency, 0.001f, 0.005f, 0.2f, "%.3f"))
    {
        voxelWorld.setCaveFrequency(caveFrequency);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Tunnel scale. Higher means tighter, more tangled tunnels.");
    f32 caveThreshold = voxelWorld.caveThreshold();
    if (ImGui::DragFloat("Cave threshold", &caveThreshold, 0.005f, 0.5f, 0.99f, "%.3f"))
    {
        voxelWorld.setCaveThreshold(caveThreshold);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Where the two ridged noise fields have to meet before a tunnel opens. "
                          "Lower carves more; 0.86 removes about 6%% of the underground.");
    int caveCeiling = voxelWorld.caveCeiling();
    if (ImGui::DragInt("Cave ceiling", &caveCeiling, 1.0f, 0, 32))
    {
        voxelWorld.setCaveCeiling(caveCeiling);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Blocks of ground kept under the surface. Zero lets tunnels break "
                          "through and open cave mouths.");
    ImGui::EndDisabled();

    ImGui::SeparatorText("Vegetation and ores");
    bool trees = voxelWorld.trees();
    if (ImGui::Checkbox("Trees", &trees))
    {
        voxelWorld.setTrees(trees);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Needs the log and leaves blocks in the registry; without them no tree "
                          "is placed whatever this says.");
    ImGui::BeginDisabled(!trees);
    f32 treeDensity = voxelWorld.treeDensity();
    if (ImGui::DragFloat("Tree density", &treeDensity, 0.05f, 0.0f, 8.0f, "%.2f"))
    {
        voxelWorld.setTreeDensity(treeDensity);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Multiplies each biome's own density: forest 0.045 per column, plains "
                          "0.006, snow 0.018, mountains 0.004, desert none.");
    ImGui::EndDisabled();
    bool ores = voxelWorld.ores();
    if (ImGui::Checkbox("Ores", &ores))
    {
        voxelWorld.setOres(ores);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Replaces stone with coal, iron, gold and diamond in 2x2x2 pockets, "
                          "each with its own depth band.");
    bool ambientOcclusion = voxelWorld.ambientOcclusion();
    if (ImGui::Checkbox("Ambient occlusion", &ambientOcclusion))
    {
        voxelWorld.setAmbientOcclusion(ambientOcclusion);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Per-vertex corner shading baked by the mesher. It also enters the "
                          "greedy merge key, so it costs geometry: measured at +75%% vertices "
                          "over a chunk radius of six. Turn it off to see what that buys.");

    ImGui::SeparatorText("Bounds");
    bool bounded = voxelWorld.bounded();
    if (ImGui::Checkbox("Bounded", &bounded))
    {
        voxelWorld.setBounded(bounded);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Restricts streaming to a fixed X/Z chunk box instead of an endless "
                          "world.");
    ImGui::BeginDisabled(!bounded);
    int boundsMinX = voxelWorld.boundsMinX();
    if (ImGui::DragInt("Bounds min X", &boundsMinX, 1.0f, -10000, 10000))
    {
        voxelWorld.setBoundsMinX(boundsMinX);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Lowest chunk X inside the box. Clamped below bounds max X.");
    int boundsMaxX = voxelWorld.boundsMaxX();
    if (ImGui::DragInt("Bounds max X", &boundsMaxX, 1.0f, -10000, 10000))
    {
        voxelWorld.setBoundsMaxX(boundsMaxX);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Highest chunk X inside the box. Clamped above bounds min X.");
    int boundsMinZ = voxelWorld.boundsMinZ();
    if (ImGui::DragInt("Bounds min Z", &boundsMinZ, 1.0f, -10000, 10000))
    {
        voxelWorld.setBoundsMinZ(boundsMinZ);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Lowest chunk Z inside the box. Clamped below bounds max Z.");
    int boundsMaxZ = voxelWorld.boundsMaxZ();
    if (ImGui::DragInt("Bounds max Z", &boundsMaxZ, 1.0f, -10000, 10000))
    {
        voxelWorld.setBoundsMaxZ(boundsMaxZ);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Highest chunk Z inside the box. Clamped above bounds min Z.");
    ImGui::EndDisabled();

    ImGui::SeparatorText("Streaming");
    int maxUploadsPerFrame = static_cast<int>(voxelWorld.maxUploadsPerFrame());
    if (ImGui::SliderInt("Max uploads per frame", &maxUploadsPerFrame, 1, 64))
    {
        voxelWorld.setMaxUploadsPerFrame(static_cast<u32>(maxUploadsPerFrame));
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("GPU mesh uploads accepted per update; caps the per frame streaming "
                          "cost.");
    int maxGenerationJobs = static_cast<int>(voxelWorld.maxGenerationJobs());
    if (ImGui::SliderInt("Max generation jobs", &maxGenerationJobs, 1, 64))
    {
        voxelWorld.setMaxGenerationJobs(static_cast<u32>(maxGenerationJobs));
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Chunk generation jobs allowed in flight at the same time.");
    int maxMeshJobs = static_cast<int>(voxelWorld.maxMeshJobs());
    if (ImGui::SliderInt("Max mesh jobs", &maxMeshJobs, 1, 64))
    {
        voxelWorld.setMaxMeshJobs(static_cast<u32>(maxMeshJobs));
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Chunk meshing jobs allowed in flight at the same time.");

    ImGui::Text("Loaded chunks: %zu", voxelWorld.loadedChunks());
    ImGui::Text("Pending generation: %zu", voxelWorld.pendingGeneration());
    ImGui::Text("Pending meshing: %zu", voxelWorld.pendingMeshing());
    ImGui::Text("Queued meshes: %zu", voxelWorld.queuedMeshes());
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Pending counts that keep climbing instead of settling, or a loaded "
                          "count that drifts while the camera is still, mean streaming is not "
                          "keeping up.");

    if (changed)
        app().markDirty();
    ImGui::Unindent(14.0f);
}

bool drawOceanTextureSlot(EditorApplication& app, const char* label, Ocean& ocean, bool normal)
{
    ImGui::PushID(label);
    const std::string& current = normal ? ocean.normalMapFile() : ocean.foamTextureFile();
    ImGui::Button(current.empty() ? "(drop asset here)" : current.c_str(), ImVec2(-FLT_MIN, 0.0f));
    bool changed = false;
    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
        {
            const std::string path(static_cast<const char*>(payload->Data), payload->DataSize);
            if (normal)
                ocean.setNormalMapFile(path);
            else
                ocean.setFoamTextureFile(path);
            changed = true;
        }
        ImGui::EndDragDropTarget();
    }
    ImGui::PopID();
    if (changed)
        app.markDirty();
    return changed;
}

void InspectorPanel::drawTiledTerrainComponent(TiledTerrain& terrain)
{
    bool changed = false;
    ImGui::Indent(14.0f);

    int tilesInSide = terrain.tilesInSide();
    if (ImGui::DragInt("Tiles in side", &tilesInSide, 1.0f, 1, 8))
    {
        terrain.setTilesInSide(tilesInSide);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Atlas grid size. The Apocalyx tile byte encodes 64 atlas cells, so "
                          "the atlas may be at most 8 by 8.");

    int tilesPerPatch = terrain.tilesPerPatch();
    if (ImGui::DragInt("Tiles per patch", &tilesPerPatch, 1.0f, 1, 256))
    {
        terrain.setTilesPerPatch(tilesPerPatch);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Tiles per submesh. The scene culls one patch at a time, so a smaller "
                          "patch culls more precisely at the cost of more submeshes.");

    f32 patchLength = terrain.patchLength();
    if (ImGui::DragFloat("Patch length", &patchLength, 0.01f, 0.001f, 10000.0f))
    {
        terrain.setPatchLength(patchLength);
        changed = true;
    }

    int defaultTile = terrain.defaultTile();
    if (ImGui::DragInt("Default tile", &defaultTile, 1.0f, 0, 255))
    {
        terrain.setDefaultTile(static_cast<u8>(defaultTile));
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Tile ID a patch overhanging the map edge samples, and what a freshly "
                          "built tilemap starts filled with.");

    ImGui::TextUnformatted("Atlas image");
    ImGui::Button(terrain.atlasTexture().empty() ? "Drop atlas image here"
                                                 : terrain.atlasTexture().c_str(),
                  ImVec2(-FLT_MIN, 0.0f));
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("The tile sheet itself - the terrain builds its own material from it "
                          "(lit, point-sampled and clamped so tiles do not bleed into each "
                          "other). Use this unless you have an authored .material.");
    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
        {
            const std::string path(static_cast<const char*>(payload->Data), payload->DataSize);
            app().recordUndo();
            terrain.setAtlasTexture(path);
            changed = true;
        }
        ImGui::EndDragDropTarget();
    }
    if (!terrain.atlasTexture().empty() && ImGui::SmallButton("Clear atlas image"))
    {
        app().recordUndo();
        terrain.setAtlasTexture(std::string());
        changed = true;
    }

    ImGui::TextUnformatted("Atlas material (optional)");
    ImGui::Button(terrain.atlasMaterial().empty() ? "Drop material asset here"
                                                  : terrain.atlasMaterial().c_str(),
                  ImVec2(-FLT_MIN, 0.0f));
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("An authored .material, for a terrain that needs more than an albedo "
                          "sheet. An atlas image, if one is set above, still supplies the "
                          "albedo.");
    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
        {
            const std::string path(static_cast<const char*>(payload->Data), payload->DataSize);
            app().recordUndo();
            terrain.setAtlasMaterial(path);
            changed = true;
        }
        ImGui::EndDragDropTarget();
    }

    ImGui::SeparatorText("Map Size");
    static int newWidth = 8;
    static int newHeight = 8;
    ImGui::DragInt("Width##TiledTerrainMapWidth", &newWidth, 1.0f, 1, 4096);
    ImGui::DragInt("Height##TiledTerrainMapHeight", &newHeight, 1.0f, 1, 4096);
    if (ImGui::Button("Create empty tilemap", ImVec2(-FLT_MIN, 0.0f)))
    {
        app().recordUndo();
        const u32 width = static_cast<u32>(newWidth);
        const u32 height = static_cast<u32>(newHeight);
        std::vector<u8> tiles(static_cast<usize>(width) * height, terrain.defaultTile());
        terrain.loadTilemap(width, height, tiles.data());
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Creates a map filled entirely with Default tile. To reproduce an "
                          "Apocalyx map, drop its grayscale tiles.png below instead.");
    ImGui::Text("Current: %u x %u", terrain.mapWidth(), terrain.mapHeight());

    ImGui::SeparatorText("Import From Image");
    ImGui::Button("Drop grayscale tilemap here", ImVec2(-FLT_MIN, 0.0f));
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("One grayscale pixel is one encoded tile byte. Bits 0-5 select one "
                          "of the 64 atlas tiles; bits 6-7 select its 0, 90, 180 or 270 degree "
                          "rotation. Up to 1024x1024 pixels. Replaces the current map.");
    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
        {
            const std::string path(static_cast<const char*>(payload->Data), payload->DataSize);
            Pixmap image;
            std::vector<u8> tiles;
            if (image.load(path.c_str()) &&
                TiledTerrain::tilesFromImageColors(image, tiles))
            {
                app().recordUndo();
                terrain.loadTilemap(static_cast<u32>(image.width), static_cast<u32>(image.height),
                                    tiles.data());
                changed = true;
            }
            else
                Log::error("TiledTerrain: could not read tiles from image '%s'", path.c_str());
        }
        ImGui::EndDragDropTarget();
    }

    static char tilemapExportPath[512] = "assets/tilemap_export.png";
    ImGui::InputText("Export path##TiledTerrain", tilemapExportPath, sizeof(tilemapExportPath));
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("PNG path relative to the project. The grayscale image stores the tile "
                          "index and rotation together, so importing it recreates this map.");
    if (ImGui::Button("Export grayscale tilemap", ImVec2(-FLT_MIN, 0.0f)))
    {
        if (terrain.saveTilemapImage(tilemapExportPath))
            Log::info("TiledTerrain: exported tilemap to '%s'", tilemapExportPath);
        else
            Log::error("TiledTerrain: could not export tilemap to '%s'", tilemapExportPath);
    }

    if (changed)
        app().markDirty();
    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawRoadComponent(GameObject& object, Road& road)
{
    ImGui::Indent(14.0f);
    bool changed = false;
    int subdivisions = static_cast<int>(road.subdivisions());
    if (ImGui::DragInt("Subdivisions", &subdivisions, 1.0f, 1, 64)) { road.setSubdivisions(static_cast<u32>(subdivisions)); changed = true; }
    f32 value = road.textureRepeat();
    if (ImGui::DragFloat("Texture repeat", &value, 0.01f, 0.1f, 10000.0f)) { road.setTextureRepeat(value); changed = true; }
    value = road.surfaceOffset();
    if (ImGui::DragFloat("Surface offset", &value, 0.001f, -100.0f, 100.0f)) { road.setSurfaceOffset(value); changed = true; }
    bool conform = road.conformTerrain();
    if (ImGui::Checkbox("Conform terrain", &conform)) { road.setConformTerrain(conform); changed = true; }
    bool clearedTerrain = false;
    GameObject* terrainOwner = road.terrain() ? road.terrain()->owner() : nullptr;
    GameObject* offeredTerrain = drawObjectReferenceSlot("Terrain", &road, terrainOwner,
                                                         "(drag or pick a Terrain object)",
                                                         clearedTerrain);
    if (offeredTerrain)
    {
        if (Terrain* terrain = offeredTerrain->getComponent<Terrain>())
        {
            app().recordUndo();
            road.setTerrain(terrain);
            changed = true;
        }
        else
            Log::warning("InspectorPanel: '%s' has no Terrain component",
                        offeredTerrain->name().c_str());
    }
    if (clearedTerrain)
    {
        app().recordUndo();
        road.setTerrain(nullptr);
        changed = true;
    }
    if (ImGui::TreeNode("Material"))
    {
        changed |= MaterialEditor::drawFields(app(), road.material());
        changed |= MaterialEditor::drawTextureSlot(app(), "Albedo", SlotAlbedo, road.material());
        changed |= MaterialEditor::drawTextureSlot(app(), "Normal", SlotNormal, road.material());
        changed |= MaterialEditor::drawTextureSlot(app(), "Surface", SlotSurface, road.material());
        ImGui::TreePop();
    }
    ImGui::Text("Points: %u", static_cast<u32>(road.pointCount()));
    // Appends rather than replaces, so it shows no current value and has
    // nothing to clear - the list below is what the user edits. The key is
    // offset off the component so it cannot collide with the terrain slot's.
    bool clearedPoint = false;
    GameObject* offeredPoint =
        drawObjectReferenceSlot("Add point", reinterpret_cast<const u8*>(&road) + 1, nullptr,
                               "(drag or pick an object to append)", clearedPoint);
    if (offeredPoint && offeredPoint != &object)
    {
        app().recordUndo();
        if (road.addPoint(offeredPoint))
            changed = true;
    }
    s32 moveFrom = -1;
    s32 moveTo = -1;
    s32 removeIndex = -1;
    for (usize i = 0; i < road.pointCount(); ++i)
    {
        ImGui::PushID(static_cast<int>(i));
        GameObject* point = road.point(i);
        ImGui::Text("%u: %s", static_cast<u32>(i + 1), point ? point->name().c_str() : "(missing)");
        ImGui::SameLine();
        f32 width = road.pointWidth(i);
        if (ImGui::DragFloat("Width", &width, 0.01f, 0.1f, 1000.0f)) { road.setPointWidth(i, width); changed = true; }
        ImGui::SameLine();
        ImGui::BeginDisabled(i == 0);
        if (ImGui::SmallButton("Up")) { moveFrom = static_cast<s32>(i); moveTo = moveFrom - 1; }
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(i + 1 >= road.pointCount());
        if (ImGui::SmallButton("Down")) { moveFrom = static_cast<s32>(i); moveTo = moveFrom + 1; }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::SmallButton("Remove")) removeIndex = static_cast<s32>(i);
        ImGui::PopID();
    }
    if (moveFrom >= 0 && moveTo >= 0)
    {
        app().recordUndo();
        GameObject* point = road.point(static_cast<usize>(moveFrom));
        const f32 width = road.pointWidth(static_cast<usize>(moveFrom));
        road.removePoint(point);
        road.insertPoint(static_cast<usize>(moveTo), point, width);
        changed = true;
    }
    if (removeIndex >= 0)
    {
        app().recordUndo();
        road.removePoint(road.point(static_cast<usize>(removeIndex)));
        changed = true;
    }
    if (road.pointCount() > 0 && ImGui::Button("Clear points", ImVec2(-FLT_MIN, 0.0f)))
    {
        app().recordUndo();
        road.clearPoints();
        changed = true;
    }
    if (changed)
    {
        road.rebuild();
        app().markDirty();
    }
    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawGrassComponent(Grass& grass)
{
    ImGui::Indent(14.0f);
    ImGui::Button(grass.atlasFile().empty() ? "Drop atlas image here" : grass.atlasFile().c_str(),
                  ImVec2(-FLT_MIN, 0.0f));
    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
        {
            if (grass.loadAtlas(std::string(static_cast<const char*>(payload->Data), payload->DataSize)))
            {
                if (grass.regionCount() == 0)
                    grass.addRegion(GrassAtlasRect());
                app().markDirty();
            }
        }
        ImGui::EndDragDropTarget();
    }
    f32 value = grass.height();
    if (ImGui::DragFloat("Height", &value, 0.01f, 0.001f, 1000.0f)) { grass.setHeight(value); app().markDirty(); }
    value = grass.width();
    if (ImGui::DragFloat("Width", &value, 0.01f, 0.0f, 100.0f)) { grass.setWidth(value); app().markDirty(); }
    value = grass.wind();
    if (ImGui::DragFloat("Wind", &value, 0.01f, 0.0f, 100.0f)) { grass.setWind(value); app().markDirty(); }
    value = grass.alphaCut();
    if (ImGui::SliderFloat("Alpha cut", &value, 0.0f, 1.0f)) { grass.setAlphaCut(value); app().markDirty(); }
    value = grass.cameraBend();
    if (ImGui::SliderFloat("Camera bend", &value, 0.0f, 1.0f)) { grass.setCameraBend(value); app().markDirty(); }
    value = grass.drawDistance();
    if (ImGui::DragFloat("Draw distance", &value, 1.0f, 0.0f, 100000.0f)) { grass.setDrawDistance(value); app().markDirty(); }
    value = grass.stiffness();
    if (ImGui::DragFloat("Stiffness", &value, 0.1f, 0.0f, 1000.0f)) { grass.setStiffness(value); app().markDirty(); }
    value = grass.drag();
    if (ImGui::DragFloat("Drag", &value, 0.01f, 0.0f, 1.0f)) { grass.setDrag(value); app().markDirty(); }
    bool enabled = grass.softFringe();
    if (ImGui::Checkbox("Soft fringe", &enabled)) { grass.setSoftFringe(enabled); app().markDirty(); }
    u32 seed = grass.seed();
    if (ImGui::InputScalar("Seed", ImGuiDataType_U32, &seed)) { grass.setSeed(seed); app().markDirty(); }
    ImGui::Text("Regions: %u", grass.regionCount());
    ImGui::Text("Clumps: %u", grass.count());
    if (ImGui::TreeNode("Atlas regions"))
    {
        if (grass.atlasFile().empty())
            ImGui::TextDisabled("Drop an atlas image above first.");
        for (u32 i = 0; i < grass.regionCount(); ++i)
        {
            u32 x = 0, y = 0, width = 0, height = 0;
            f32 size = 1.0f, weight = 1.0f;
            if (!grass.regionPixels(i, x, y, width, height, size, weight))
                continue;
            ImGui::PushID(static_cast<int>(i));
            ImGui::Text("Region %u", i + 1);
            bool regionChanged = ImGui::InputScalar("X", ImGuiDataType_U32, &x);
            regionChanged |= ImGui::InputScalar("Y", ImGuiDataType_U32, &y);
            regionChanged |= ImGui::InputScalar("Width", ImGuiDataType_U32, &width);
            regionChanged |= ImGui::InputScalar("Height", ImGuiDataType_U32, &height);
            regionChanged |= ImGui::DragFloat("Size", &size, 0.01f, 0.001f, 1000.0f);
            regionChanged |= ImGui::DragFloat("Weight", &weight, 0.01f, 0.0f, 1000.0f);
            if (regionChanged && grass.setRegion(i, x, y, width, height, size, weight))
                app().markDirty();
            ImGui::Separator();
            ImGui::PopID();
        }
        if (ImGui::Button("Add region"))
        {
            u32 x = 0, y = 0, width = 0, height = 0;
            f32 size = 1.0f, weight = 1.0f;
            if (grass.regionCount() > 0 && grass.regionPixels(grass.regionCount() - 1,
                                                               x, y, width, height, size, weight))
                grass.addRegion(x, y, width, height, size, weight);
            else
                grass.addRegion(GrassAtlasRect());
            app().markDirty();
        }
        if (grass.regionCount() > 0 && ImGui::Button("Clear regions"))
        {
            app().recordUndo();
            grass.clearRegions();
            app().markDirty();
        }
        ImGui::TreePop();
    }
    static f32 paintRadius = 20.0f;
    static int paintCount = 100;
    ImGui::DragFloat("Paint radius", &paintRadius, 0.5f, 0.1f, 10000.0f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Radius used by Plant grass, Erase grass and the click-in-viewport "
                          "modes below.");
    ImGui::DragInt("Paint count", &paintCount, 1.0f, 1, 1000000);
    app().vegetationPlacementRadius() = paintRadius;
    if (ImGui::Button("Plant grass", ImVec2(-FLT_MIN, 0.0f)))
    {
        glm::vec3 centre = app().cursor3D();
        if (grass.owner())
            centre = glm::vec3(glm::inverse(grass.owner()->globalTransform()) * glm::vec4(centre, 1.0f));
        app().recordUndo();
        if (grass.paint(centre, paintRadius, static_cast<u32>(paintCount)) > 0)
            app().markDirty();
    }
    if (ImGui::Button("Erase grass", ImVec2(-FLT_MIN, 0.0f)))
    {
        glm::vec3 centre = app().cursor3D();
        if (grass.owner())
            centre = glm::vec3(glm::inverse(grass.owner()->globalTransform()) * glm::vec4(centre, 1.0f));
        app().recordUndo();
        if (grass.erase(centre, paintRadius) > 0)
            app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Removes every tuft within Paint radius of the 3D cursor. Unlike "
                          "Clear grass, everything outside the radius is left alone.");
    if (ImGui::Button("Plant one here", ImVec2(-FLT_MIN, 0.0f)))
    {
        glm::vec3 centre = app().cursor3D();
        glm::vec3 normal(0.0f, 1.0f, 0.0f);
        if (grass.owner())
        {
            const glm::mat4 inverseTransform = glm::inverse(grass.owner()->globalTransform());
            centre = glm::vec3(inverseTransform * glm::vec4(centre, 1.0f));
            normal = glm::normalize(glm::vec3(inverseTransform * glm::vec4(normal, 0.0f)));
        }
        app().recordUndo();
        if (grass.plant(centre, normal))
            app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Plants exactly one tuft at the 3D cursor, no scatter radius.");
    {
        bool placeOnClick =
            app().vegetationPlacementMode() == EditorApplication::VegetationPlacementMode::Grass;
        if (ImGui::Checkbox("Place grass on click", &placeOnClick))
            app().vegetationPlacementMode() = placeOnClick
                ? EditorApplication::VegetationPlacementMode::Grass
                : EditorApplication::VegetationPlacementMode::None;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("While on, clicking a surface in the viewport plants a tuft there "
                              "instead of selecting it.");
        ImGui::SameLine();
        bool eraseOnClick =
            app().vegetationPlacementMode() == EditorApplication::VegetationPlacementMode::GrassErase;
        if (ImGui::Checkbox("Erase on click", &eraseOnClick))
            app().vegetationPlacementMode() = eraseOnClick
                ? EditorApplication::VegetationPlacementMode::GrassErase
                : EditorApplication::VegetationPlacementMode::None;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("While on, clicking a surface in the viewport removes every tuft "
                              "within Paint radius of the click instead of selecting it. Turning "
                              "this on turns Place grass on click off, and vice versa.");
    }
    if (ImGui::Button("Clear grass", ImVec2(-FLT_MIN, 0.0f)) && grass.count() > 0)
    {
        app().recordUndo();
        grass.clear();
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Removes every tuft on this component, regardless of position. Use "
                          "Erase grass instead to remove only what is near the cursor.");
    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawHairComponent(Hair& hair)
{
    ImGui::Indent(14.0f);
    if (!hair.owner() || !hair.owner()->getComponent<MeshRenderer>())
        ImGui::TextColored(ImVec4(1.0f, 0.65f, 0.2f, 1.0f),
                           "Requires a MeshRenderer on this object.");
    ImGui::Text("Generated roots: %u", hair.rootCount());
    ImGui::TextDisabled("Vertex alpha controls density and relative length.");

    ImGui::Button(hair.textureFile().empty() ? "Drop strand texture here"
                                             : hair.textureFile().c_str(),
                  ImVec2(-FLT_MIN, 0.0f));
    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
            if (hair.loadTexture(std::string(static_cast<const char*>(payload->Data),
                                             payload->DataSize)))
                app().markDirty();
        ImGui::EndDragDropTarget();
    }

    u32 integer = hair.strandCount();
    if (ImGui::InputScalar("Strands", ImGuiDataType_U32, &integer))
    { hair.setStrandCount(integer); app().markDirty(); }
    integer = hair.submesh();
    if (ImGui::InputScalar("Scalp submesh", ImGuiDataType_U32, &integer))
    { hair.setSubmesh(integer); app().markDirty(); }
    integer = hair.seed();
    if (ImGui::InputScalar("Seed", ImGuiDataType_U32, &integer))
    { hair.setSeed(integer); app().markDirty(); }
    f32 growthNormal = hair.minimumGrowthNormalY();
    if (ImGui::SliderFloat("Minimum growth normal Y", &growthNormal, -1.0f, 1.0f))
    { hair.setMinimumGrowthNormalY(growthNormal); app().markDirty(); }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("-1: selected submesh/alpha mask only. 0: upper-facing half only.");
    integer = hair.segments();
    const u32 minimumSlider = 1;
    const u32 maximumSegments = kHairMaxSegments;
    if (ImGui::SliderScalar("Segments", ImGuiDataType_U32, &integer,
                            &minimumSlider, &maximumSegments))
    { hair.setSegments(integer); app().markDirty(); }
    integer = hair.followers();
    const u32 maximumFollowers = kHairMaxFollowers;
    if (ImGui::SliderScalar("Ribbon layers", ImGuiDataType_U32, &integer,
                            &minimumSlider, &maximumFollowers))
    { hair.setFollowers(integer); app().markDirty(); }

    f32 minimum = hair.minimumLength(), maximum = hair.maximumLength();
    if (ImGui::DragFloatRange2("Length", &minimum, &maximum, 0.005f, 0.001f, 100.0f))
    { hair.setLengthRange(minimum, maximum); app().markDirty(); }
    f32 value = hair.width();
    if (ImGui::DragFloat("Width", &value, 0.0002f, 0.0001f, 1.0f, "%.4f"))
    { hair.setWidth(value); app().markDirty(); }
    value = hair.stiffness();
    if (ImGui::DragFloat("Stiffness", &value, 0.1f, 0.0f, 1000.0f))
    { hair.setStiffness(value); app().markDirty(); }
    value = hair.drag();
    if (ImGui::SliderFloat("Drag", &value, 0.0f, 0.999f))
    { hair.setDrag(value); app().markDirty(); }
    value = hair.gravity();
    if (ImGui::DragFloat("Gravity", &value, 0.1f, -100.0f, 100.0f))
    { hair.setGravity(value); app().markDirty(); }
    value = hair.wind();
    if (ImGui::DragFloat("Wind", &value, 0.05f, 0.0f, 100.0f))
    { hair.setWind(value); app().markDirty(); }
    value = hair.drawDistance();
    if (ImGui::DragFloat("Draw distance", &value, 1.0f, 0.0f, 100000.0f))
    { hair.setDrawDistance(value); app().markDirty(); }
    value = hair.alphaCut();
    if (ImGui::SliderFloat("Alpha cut", &value, 0.0f, 1.0f))
    { hair.setAlphaCut(value); app().markDirty(); }
    value = hair.roughness();
    if (ImGui::SliderFloat("Roughness", &value, 0.04f, 1.0f))
    { hair.setRoughness(value); app().markDirty(); }
    value = hair.specularStrength();
    if (ImGui::SliderFloat("Specular strength", &value, 0.0f, 1.0f))
    { hair.setSpecularStrength(value); app().markDirty(); }
    value = hair.specularTint();
    if (ImGui::SliderFloat("Specular tint", &value, 0.0f, 1.0f))
    { hair.setSpecularTint(value); app().markDirty(); }
    value = hair.transmission();
    if (ImGui::SliderFloat("Transmission", &value, 0.0f, 1.0f))
    { hair.setTransmission(value); app().markDirty(); }
    glm::vec3 color = hair.color();
    if (ImGui::ColorEdit3("Colour", &color.x))
    { hair.setColor(color); app().markDirty(); }
    bool fringe = hair.softFringe();
    if (ImGui::Checkbox("Soft fringe", &fringe))
    { hair.setSoftFringe(fringe); app().markDirty(); }

    if (ImGui::Button("Generate / Regenerate", ImVec2(-FLT_MIN, 0.0f)))
    {
        app().recordUndo();
        if (hair.generate())
            app().markDirty();
    }
    if (hair.rootCount() > 0 && ImGui::Button("Clear hair", ImVec2(-FLT_MIN, 0.0f)))
    {
        app().recordUndo();
        hair.clear();
        app().markDirty();
    }
    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawForestComponent(Forest& forest)
{
    ImGui::Indent(14.0f);
    const u64 objectId = forest.owner() ? forest.owner()->id() : 0;
    if (mForestObjectId != objectId)
    {
        mForestObjectId = objectId;
        mForestSpeciesIndex = 0;
    }
    if (forest.speciesCount() == 0)
        mForestSpeciesIndex = 0;
    else
        mForestSpeciesIndex = glm::clamp(mForestSpeciesIndex, 0, static_cast<int>(forest.speciesCount()) - 1);
    if (ImGui::TreeNode("Add species"))
    {
        for (u32 i = 0; i < Assets().treePresetCount(); ++i)
        {
            const TreePreset& preset = Assets().treePreset(i);
            if (ImGui::Button(preset.name))
            {
                const s32 index = forest.addSpecies(preset.params);
                if (index >= 0)
                    mForestSpeciesIndex = index;
                app().markDirty();
            }
        }
        ImGui::TreePop();
    }
    if (forest.speciesCount() == 0)
    {
        ImGui::TextUnformatted("No species");
    }
    else
    {
        if (forest.speciesCount() > 1)
        {
            const std::string selectedName = "Species " + std::to_string(mForestSpeciesIndex + 1);
            if (ImGui::BeginCombo("Species", selectedName.c_str()))
            {
                for (u32 i = 0; i < forest.speciesCount(); ++i)
                {
                    const std::string name = "Species " + std::to_string(i + 1);
                    if (ImGui::Selectable(name.c_str(), mForestSpeciesIndex == static_cast<int>(i)))
                        mForestSpeciesIndex = static_cast<int>(i);
                }
                ImGui::EndCombo();
            }
        }
        const u32 speciesIndex = static_cast<u32>(mForestSpeciesIndex);
        if (!mTreePreview.valid())
            mTreePreview.create(300, 400);
        if (mTreePreview.valid())
        {
            const Material materials[2] = {forest.material(speciesIndex, 0),
                                           forest.material(speciesIndex, 1)};
            mTreePreview.render(forest.speciesMesh(speciesIndex), materials, 2, mTreePreviewYaw);
            const u32 texture = mTreePreview.textureId();
            if (texture != 0)
                ImGui::Image(static_cast<ImTextureID>(static_cast<uintptr_t>(texture)),
                             ImVec2(210.0f, 280.0f), ImVec2(0.0f, 1.0f), ImVec2(1.0f, 0.0f));
            ImGui::SliderFloat("Preview rotation", &mTreePreviewYaw, 0.0f, glm::two_pi<f32>());
        }
        TreeParams params = forest.speciesParams(speciesIndex);
        bool rebuilt = false;
        rebuilt |= ImGui::DragFloat("Clump max", &params.clumpMax, 0.01f);
        rebuilt |= ImGui::DragFloat("Clump min", &params.clumpMin, 0.01f);
        rebuilt |= ImGui::DragFloat("Branch factor", &params.branchFactor, 0.01f);
        rebuilt |= ImGui::DragFloat("Max radius", &params.maxRadius, 0.01f, 0.001f, 100.0f);
        rebuilt |= ImGui::DragFloat("Trunk length", &params.trunkLength, 0.01f, 0.01f, 1000.0f);
        rebuilt |= ImGui::DragFloat("Initial branch length", &params.initialBranchLength, 0.01f);
        rebuilt |= ImGui::DragFloat("Length falloff", &params.lengthFalloffFactor, 0.01f);
        rebuilt |= ImGui::DragFloat("Length power", &params.lengthFalloffPower, 0.01f);
        rebuilt |= ImGui::DragFloat("Radius falloff", &params.radiusFalloffRate, 0.01f);
        rebuilt |= ImGui::DragFloat("Taper", &params.taperRate, 0.01f);
        rebuilt |= ImGui::DragFloat("Climb rate", &params.climbRate, 0.01f);
        rebuilt |= ImGui::DragFloat("Trunk kink", &params.trunkKink, 0.01f);
        rebuilt |= ImGui::DragFloat("Twist rate", &params.twistRate, 0.1f);
        rebuilt |= ImGui::DragFloat("Drop amount", &params.dropAmount, 0.01f);
        rebuilt |= ImGui::DragFloat("Grow amount", &params.growAmount, 0.01f);
        rebuilt |= ImGui::DragFloat("Sweep amount", &params.sweepAmount, 0.01f);
        rebuilt |= ImGui::DragFloat("V multiplier", &params.vMultiplier, 0.01f);
        rebuilt |= ImGui::DragFloat("Twig scale", &params.twigScale, 0.01f);
        int levels = static_cast<int>(params.levels);
        int segments = static_cast<int>(params.segments);
        int trunkSteps = static_cast<int>(params.trunkSteps);
        int treeSeed = params.seed;
        if (ImGui::DragInt("Levels", &levels, 1.0f, 1, 12)) { params.levels = static_cast<u32>(levels); rebuilt = true; }
        if (ImGui::DragInt("Segments", &segments, 1.0f, 4, 64)) { params.segments = static_cast<u32>(segments); rebuilt = true; }
        if (ImGui::DragInt("Trunk steps", &trunkSteps, 1.0f, 0, 12)) { params.trunkSteps = static_cast<u32>(trunkSteps); rebuilt = true; }
        if (ImGui::DragInt("Tree seed", &treeSeed, 1.0f)) { params.seed = treeSeed; rebuilt = true; }
        if (rebuilt)
        {
            forest.rebuildSpecies(speciesIndex, params, forest.speciesHeight(speciesIndex));
            app().markDirty();
        }
        f32 height = forest.speciesHeight(speciesIndex);
        if (ImGui::DragFloat("Height", &height, 0.1f, 0.1f, 1000.0f))
        {
            forest.rebuildSpecies(speciesIndex, params, height);
            app().markDirty();
        }
        f32 weight = forest.speciesWeight(speciesIndex);
        if (ImGui::DragFloat("Species weight", &weight, 0.01f, 0.0f, 1000.0f))
        {
            forest.setSpeciesWeight(speciesIndex, weight);
            app().markDirty();
        }
        const std::vector<std::string>& twigPaths = forest.twigTexturePaths();
        if (!twigPaths.empty())
        {
            int twig = static_cast<int>(forest.speciesTwigTexture(speciesIndex));
            twig = glm::clamp(twig, 0, static_cast<int>(twigPaths.size()) - 1);
            if (ImGui::BeginCombo("Twig texture", twigPaths[twig].c_str()))
            {
                for (u32 i = 0; i < twigPaths.size(); ++i)
                    if (ImGui::Selectable(twigPaths[i].c_str(), twig == static_cast<int>(i)))
                    {
                        forest.setSpeciesTwigTexture(speciesIndex, i);
                        app().markDirty();
                    }
                ImGui::EndCombo();
            }
        }
        if (ImGui::TreeNode("Bark material"))
        {
            bool materialChanged = MaterialEditor::drawFields(app(), forest.material(speciesIndex, 0));
            materialChanged |= MaterialEditor::drawTextureSlot(app(), "Albedo", SlotAlbedo, forest.material(speciesIndex, 0));
            materialChanged |= MaterialEditor::drawTextureSlot(app(), "Normal", SlotNormal, forest.material(speciesIndex, 0));
            materialChanged |= MaterialEditor::drawTextureSlot(app(), "Surface", SlotSurface, forest.material(speciesIndex, 0));
            if (materialChanged) app().markDirty();
            ImGui::TreePop();
        }
        if (ImGui::TreeNode("Twig material"))
        {
            bool materialChanged = MaterialEditor::drawFields(app(), forest.material(speciesIndex, 1));
            materialChanged |= MaterialEditor::drawTextureSlot(app(), "Albedo", SlotAlbedo, forest.material(speciesIndex, 1));
            materialChanged |= MaterialEditor::drawTextureSlot(app(), "Normal", SlotNormal, forest.material(speciesIndex, 1));
            materialChanged |= MaterialEditor::drawTextureSlot(app(), "Surface", SlotSurface, forest.material(speciesIndex, 1));
            if (materialChanged) app().markDirty();
            ImGui::TreePop();
        }
    }
    ImGui::Button(forest.barkAlbedoPath().empty() ? "Drop bark albedo" : forest.barkAlbedoPath().c_str(), ImVec2(-FLT_MIN, 0.0f));
    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
        {
            forest.setBarkTexture(std::string(static_cast<const char*>(payload->Data), payload->DataSize), forest.barkNormalPath());
            app().markDirty();
        }
        ImGui::EndDragDropTarget();
    }
    ImGui::Button(forest.barkNormalPath().empty() ? "Drop bark normal" : forest.barkNormalPath().c_str(), ImVec2(-FLT_MIN, 0.0f));
    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
        {
            forest.setBarkTexture(forest.barkAlbedoPath(), std::string(static_cast<const char*>(payload->Data), payload->DataSize));
            app().markDirty();
        }
        ImGui::EndDragDropTarget();
    }
    if (ImGui::TreeNode("Twig textures"))
    {
        s32 removeTwig = -1;
        const std::vector<std::string>& paths = forest.twigTexturePaths();
        for (u32 i = 0; i < paths.size(); ++i)
        {
            ImGui::PushID(static_cast<int>(i));
            ImGui::TextUnformatted(paths[i].c_str());
            ImGui::SameLine();
            if (ImGui::SmallButton("Remove")) removeTwig = static_cast<s32>(i);
            ImGui::PopID();
        }
        ImGui::Button("Drop twig texture to add", ImVec2(-FLT_MIN, 0.0f));
        if (ImGui::BeginDragDropTarget())
        {
            if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
            {
                forest.addTwigTexture(std::string(static_cast<const char*>(payload->Data), payload->DataSize));
                app().markDirty();
            }
            ImGui::EndDragDropTarget();
        }
        if (removeTwig >= 0 && forest.removeTwigTexture(static_cast<u32>(removeTwig)))
            app().markDirty();
        ImGui::TreePop();
    }
    bool shadows = forest.castsShadows();
    if (ImGui::Checkbox("Cast shadows", &shadows)) { forest.setCastShadows(shadows); app().markDirty(); }
    f32 value = forest.wind();
    if (ImGui::DragFloat("Wind", &value, 0.01f, 0.0f, 100.0f)) { forest.setWind(value); app().markDirty(); }
    value = forest.barkBumpForce();
    if (ImGui::DragFloat("Bark bump", &value, 0.01f, 0.0f, 100.0f)) { forest.setBarkBumpForce(value); app().markDirty(); }
    value = forest.alphaCut();
    if (ImGui::SliderFloat("Alpha cut", &value, 0.05f, 0.95f)) { forest.setAlphaCut(value); app().markDirty(); }
    value = forest.drawDistance();
    if (ImGui::DragFloat("Draw distance", &value, 1.0f, 0.0f, 100000.0f)) { forest.setDrawDistance(value); app().markDirty(); }
    f32 scaleMinimum = forest.scaleMinimum();
    f32 scaleMaximum = forest.scaleMaximum();
    if (ImGui::DragFloatRange2("Scale range", &scaleMinimum, &scaleMaximum, 0.01f, 0.01f, 100.0f)) { forest.setScaleRange(scaleMinimum, scaleMaximum); app().markDirty(); }
    u32 seed = forest.seed();
    if (ImGui::InputScalar("Seed", ImGuiDataType_U32, &seed)) { forest.setSeed(seed); app().markDirty(); }
    bool impostors = forest.impostorsEnabled();
    if (ImGui::Checkbox("Impostors", &impostors)) { forest.setImpostorsEnabled(impostors); app().markDirty(); }
    value = forest.swapDistance();
    if (ImGui::DragFloat("Swap distance", &value, 1.0f, 0.0f, 100000.0f)) { forest.setSwapDistance(value); app().markDirty(); }
    value = forest.swapBand();
    if (ImGui::DragFloat("Swap band", &value, 0.1f, 0.0f, 100000.0f)) { forest.setSwapBand(value); app().markDirty(); }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Overlap around the swap distance where both the mesh and the\n"
                          "impostor draw at once, mesh fading out as the impostor fades in.\n"
                          "Zero makes the handover a pop instead of a cross-fade.");
    value = forest.impostorWidth();
    if (ImGui::DragFloat("Impostor width", &value, 0.01f, 0.05f, 5.0f)) { forest.setImpostorWidth(value); app().markDirty(); }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Impostor quad width over height. A tree is taller than it is\n"
                          "wide - too narrow clips the crown at the handover, too wide\n"
                          "leaves it floating in empty space.");
    static f32 paintRadius = 20.0f;
    static int paintCount = 100;
    ImGui::DragFloat("Paint radius", &paintRadius, 0.5f, 0.1f, 10000.0f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Radius used by Plant trees, Erase trees and the click-in-viewport "
                          "modes below.");
    ImGui::DragInt("Paint count", &paintCount, 1.0f, 1, 1000000);
    app().vegetationPlacementRadius() = paintRadius;
    if (ImGui::Button("Plant trees", ImVec2(-FLT_MIN, 0.0f)) && forest.speciesCount() > 0)
    {
        glm::vec3 centre = app().cursor3D();
        if (forest.owner())
            centre = glm::vec3(glm::inverse(forest.owner()->globalTransform()) * glm::vec4(centre, 1.0f));
        app().recordUndo();
        if (forest.paint(centre, paintRadius, static_cast<u32>(paintCount)) > 0)
            app().markDirty();
    }
    if (ImGui::Button("Erase trees", ImVec2(-FLT_MIN, 0.0f)))
    {
        glm::vec3 centre = app().cursor3D();
        if (forest.owner())
            centre = glm::vec3(glm::inverse(forest.owner()->globalTransform()) * glm::vec4(centre, 1.0f));
        app().recordUndo();
        if (forest.erase(centre, paintRadius) > 0)
            app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Removes every tree within Paint radius of the 3D cursor. Unlike "
                          "Clear trees, everything outside the radius is left alone.");
    if (ImGui::Button("Plant one here", ImVec2(-FLT_MIN, 0.0f)) && forest.speciesCount() > 0)
    {
        // paint() only ever scatters (it rejects radius <= 0 outright) -
        // plant() is the same per-tree call it makes internally, exposed so
        // a single exact placement does not need a fake scatter radius.
        glm::vec3 centre = app().cursor3D();
        if (forest.owner())
            centre = glm::vec3(glm::inverse(forest.owner()->globalTransform()) * glm::vec4(centre, 1.0f));
        const u32 speciesIndex =
            glm::clamp(static_cast<u32>(mForestSpeciesIndex), 0u, forest.speciesCount() - 1);
        app().recordUndo();
        if (forest.plant(centre, speciesIndex))
            app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Plants exactly one tree of the selected species at the 3D cursor, no "
                          "scatter radius.");
    if (forest.speciesCount() > 0)
    {
        app().vegetationPlacementSpecies() = static_cast<u32>(mForestSpeciesIndex);
        bool placeOnClick =
            app().vegetationPlacementMode() == EditorApplication::VegetationPlacementMode::Tree;
        if (ImGui::Checkbox("Place tree on click", &placeOnClick))
            app().vegetationPlacementMode() = placeOnClick
                ? EditorApplication::VegetationPlacementMode::Tree
                : EditorApplication::VegetationPlacementMode::None;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("While on, clicking a surface in the viewport plants the selected "
                              "species there instead of selecting it.");
        ImGui::SameLine();
    }
    {
        bool eraseOnClick =
            app().vegetationPlacementMode() == EditorApplication::VegetationPlacementMode::TreeErase;
        if (ImGui::Checkbox("Erase on click", &eraseOnClick))
            app().vegetationPlacementMode() = eraseOnClick
                ? EditorApplication::VegetationPlacementMode::TreeErase
                : EditorApplication::VegetationPlacementMode::None;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("While on, clicking a surface in the viewport removes every tree "
                              "within Paint radius of the click instead of selecting it. Turning "
                              "this on turns Place tree on click off, and vice versa.");
    }
    if (forest.count() > 0 && ImGui::Button("Clear trees", ImVec2(-FLT_MIN, 0.0f)))
    {
        app().recordUndo();
        forest.clear();
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Removes every tree on this component, regardless of position. Use "
                          "Erase trees instead to remove only what is near the cursor.");
    ImGui::Text("Trees: %u", forest.count());
    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawOceanComponent(Ocean& ocean)
{
    bool changed = false;
    ImGui::Indent(14.0f);

    const char* qualityNames[] = {"Sky only", "Reflection", "Reflection + refraction"};
    int quality = static_cast<int>(ocean.quality());
    if (ImGui::Combo("Quality", &quality, qualityNames, IM_ARRAYSIZE(qualityNames)))
    {
        ocean.setQuality(static_cast<OceanQuality>(glm::clamp(quality, 0, 2)));
        changed = true;
    }
    u32 waveCount = ocean.waveCount();
    int waveCountInt = static_cast<int>(waveCount);
    if (ImGui::SliderInt("Wave count", &waveCountInt, 0, static_cast<int>(kOceanMaxWaves)))
    {
        ocean.setWaveCount(static_cast<u32>(waveCountInt));
        changed = true;
    }
    f32 value = ocean.waveScale();
    if (ImGui::DragFloat("Wave scale", &value, 0.01f, 0.0f, 1000.0f))
    {
        ocean.setWaveScale(value);
        changed = true;
    }
    value = ocean.steepness();
    if (ImGui::SliderFloat("Steepness", &value, 0.0f, 1.0f))
    {
        ocean.setSteepness(value);
        changed = true;
    }
    value = ocean.timeScale();
    if (ImGui::DragFloat("Time scale", &value, 0.01f, -100.0f, 100.0f))
    {
        ocean.setTimeScale(value);
        changed = true;
    }
    value = ocean.level();
    if (ImGui::DragFloat("Level", &value, 0.01f))
    {
        ocean.setLevel(value);
        changed = true;
    }

    if (ImGui::TreeNode("Waves"))
    {
        for (u32 i = 0; i < kOceanMaxWaves; ++i)
        {
            const OceanWave& wave = ocean.wave(i);
            glm::vec2 direction = wave.direction;
            f32 wavelength = wave.wavelength;
            f32 amplitude = wave.amplitude;
            ImGui::PushID(static_cast<int>(i));
            ImGui::Text("Wave %u", i + 1);
            changed |= ImGui::DragFloat2("Direction", &direction.x, 0.01f, -1.0f, 1.0f);
            changed |= ImGui::DragFloat("Wavelength", &wavelength, 0.05f, 0.001f, 100000.0f);
            changed |= ImGui::DragFloat("Amplitude", &amplitude, 0.01f, 0.0f, 100000.0f);
            if (direction != wave.direction || wavelength != wave.wavelength ||
                amplitude != wave.amplitude)
            {
                ocean.setWave(i, direction, wavelength, amplitude);
                changed = true;
            }
            ImGui::PopID();
        }
        ImGui::TreePop();
    }

    ImGui::SeparatorText("Water shading");
    glm::vec3 color = ocean.shallowColor();
    if (ImGui::ColorEdit3("Shallow color", &color.x))
    {
        ocean.setShallowColor(color);
        changed = true;
    }
    color = ocean.deepColor();
    if (ImGui::ColorEdit3("Deep color", &color.x))
    {
        ocean.setDeepColor(color);
        changed = true;
    }
    value = ocean.absorptionDistance();
    if (ImGui::DragFloat("Absorption distance", &value, 0.1f, 0.001f, 100000.0f))
    {
        ocean.setAbsorptionDistance(value);
        changed = true;
    }
    value = ocean.roughness();
    if (ImGui::SliderFloat("Roughness", &value, 0.001f, 1.0f))
    {
        ocean.setRoughness(value);
        changed = true;
    }
    value = ocean.specularStrength();
    if (ImGui::DragFloat("Specular strength", &value, 0.01f, 0.0f, 100.0f))
    {
        ocean.setSpecularStrength(value);
        changed = true;
    }

    ImGui::SeparatorText("Normals and foam");
    changed |= drawOceanTextureSlot(app(), "Ocean normal texture", ocean, true);
    bool enabled = ocean.normalMapEnabled();
    if (ImGui::Checkbox("Normal map", &enabled))
    {
        ocean.setNormalMapEnabled(enabled);
        changed = true;
    }
    int octaves = static_cast<int>(ocean.normalOctaves());
    if (ImGui::SliderInt("Normal octaves", &octaves, 1, 6))
    {
        ocean.setNormalOctaves(static_cast<u32>(octaves));
        changed = true;
    }
    glm::vec2 normalScale(ocean.normalScale1(), ocean.normalScale2());
    if (ImGui::DragFloat2("Normal scale", &normalScale.x, 0.001f, 0.0f, 100.0f))
    {
        ocean.setNormalScale(normalScale.x, normalScale.y);
        changed = true;
    }
    value = ocean.normalStrength();
    if (ImGui::DragFloat("Normal strength", &value, 0.01f, 0.0f, 100.0f))
    {
        ocean.setNormalStrength(value);
        changed = true;
    }
    glm::vec2 normalSpeed(ocean.normalSpeed1(), ocean.normalSpeed2());
    if (ImGui::DragFloat2("Normal speed", &normalSpeed.x, 0.01f, -100.0f, 100.0f))
    {
        ocean.setNormalSpeed(normalSpeed.x, normalSpeed.y);
        changed = true;
    }
    enabled = ocean.foamEnabled();
    changed |= drawOceanTextureSlot(app(), "Ocean foam texture", ocean, false);
    if (ImGui::Checkbox("Foam", &enabled))
    {
        ocean.setFoamEnabled(enabled);
        changed = true;
    }
    value = ocean.foamScale();
    if (ImGui::DragFloat("Foam scale", &value, 0.001f, 0.0f, 100.0f))
    {
        ocean.setFoamScale(value);
        changed = true;
    }
    value = ocean.foamStrength();
    if (ImGui::DragFloat("Foam strength", &value, 0.01f, 0.0f, 100.0f))
    {
        ocean.setFoamStrength(value);
        changed = true;
    }
    value = ocean.foamDepth();
    if (ImGui::DragFloat("Foam depth", &value, 0.01f, 0.001f, 100000.0f))
    {
        ocean.setFoamDepth(value);
        changed = true;
    }
    value = ocean.foamCrest();
    if (ImGui::DragFloat("Foam crest", &value, 0.01f, -100.0f, 100.0f))
    {
        ocean.setFoamCrest(value);
        changed = true;
    }

    ImGui::SeparatorText("Fresnel and screen effects");
    value = ocean.fresnelDetail();
    if (ImGui::SliderFloat("Fresnel detail", &value, 0.0f, 1.0f)) { ocean.setFresnelDetail(value); changed = true; }
    value = ocean.fresnelMax();
    if (ImGui::SliderFloat("Fresnel max", &value, 0.0f, 1.0f)) { ocean.setFresnelMax(value); changed = true; }
    value = ocean.fresnelBias();
    if (ImGui::SliderFloat("Fresnel bias", &value, 0.0f, 1.0f)) { ocean.setFresnelBias(value); changed = true; }
    value = ocean.fresnelScale();
    if (ImGui::DragFloat("Fresnel scale", &value, 0.01f, 0.0f, 100.0f)) { ocean.setFresnelScale(value); changed = true; }
    value = ocean.fresnelPower();
    if (ImGui::DragFloat("Fresnel power", &value, 0.05f, 0.1f, 100.0f)) { ocean.setFresnelPower(value); changed = true; }
    value = ocean.minOpacity();
    if (ImGui::SliderFloat("Minimum opacity", &value, 0.0f, 1.0f)) { ocean.setMinOpacity(value); changed = true; }
    value = ocean.reflectionDistortion();
    if (ImGui::DragFloat("Reflection distortion", &value, 0.001f, -100.0f, 100.0f)) { ocean.setReflectionDistortion(value); changed = true; }
    value = ocean.reflectionStrength();
    if (ImGui::DragFloat("Reflection strength", &value, 0.01f, 0.0f, 100.0f)) { ocean.setReflectionStrength(value); changed = true; }
    value = ocean.refractionStrength();
    if (ImGui::SliderFloat("Refraction strength", &value, 0.0f, 1.0f)) { ocean.setRefractionStrength(value); changed = true; }
    value = ocean.colorStrength();
    if (ImGui::DragFloat("Color strength", &value, 0.01f, 0.0f, 100.0f)) { ocean.setColorStrength(value); changed = true; }
    color = ocean.underwaterColor();
    if (ImGui::ColorEdit3("Underwater color", &color.x)) { ocean.setUnderwaterColor(color); changed = true; }
    int debugMode = ocean.debugMode();
    if (ImGui::DragInt("Debug mode", &debugMode, 1.0f, 0, 16)) { ocean.setDebugMode(debugMode); changed = true; }

    if (changed)
        app().markDirty();
    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawWaterComponent(GameObject& object, Water& water)
{
    (void)object;
    bool changed = false;
    ImGui::Indent(14.0f);

    ImGui::SeparatorText("Shape");
    const char* shapeNames[] = {"Plane", "Disc", "Ellipse", "Custom"};
    int shapeIndex = static_cast<int>(water.shape());
    if (ImGui::Combo("Shape", &shapeIndex, shapeNames, IM_ARRAYSIZE(shapeNames)))
    {
        water.setShape(static_cast<Water::Shape>(glm::clamp(shapeIndex, 0, 3)));
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Plane/Disc/Ellipse (re)generate the surface mesh on this object's "
                          "MeshRenderer whenever the shape or its dimensions change below. "
                          "Custom leaves an already-assigned mesh alone - use it for a shoreline "
                          "shaped by hand elsewhere.");

    if (water.shape() == Water::Shape::Plane)
    {
        f32 width = water.width();
        if (ImGui::DragFloat("Width", &width, 1.0f, 0.01f, 100000.0f))
        {
            water.setWidth(width);
            changed = true;
        }
        f32 depth = water.depth();
        if (ImGui::DragFloat("Depth", &depth, 1.0f, 0.01f, 100000.0f))
        {
            water.setDepth(depth);
            changed = true;
        }
    }
    else if (water.shape() == Water::Shape::Disc)
    {
        f32 radius = water.radiusX();
        if (ImGui::DragFloat("Radius", &radius, 1.0f, 0.01f, 100000.0f))
        {
            water.setRadiusX(radius);
            changed = true;
        }
    }
    else if (water.shape() == Water::Shape::Ellipse)
    {
        f32 radiusX = water.radiusX();
        if (ImGui::DragFloat("Radius X", &radiusX, 1.0f, 0.01f, 100000.0f))
        {
            water.setRadiusX(radiusX);
            changed = true;
        }
        f32 radiusZ = water.radiusZ();
        if (ImGui::DragFloat("Radius Z", &radiusZ, 1.0f, 0.01f, 100000.0f))
        {
            water.setRadiusZ(radiusZ);
            changed = true;
        }
    }
    if (water.shape() != Water::Shape::Custom)
    {
        int segments = static_cast<int>(water.segments());
        if (ImGui::SliderInt("Segments", &segments, 3, 256))
        {
            water.setSegments(static_cast<u32>(segments));
            changed = true;
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Plane: subdivisions per side. Disc/Ellipse: triangles around the "
                              "rim. Every one of them is a vertex the water shader displaces and "
                              "shades, so this is a direct cost multiplier - raise it only where "
                              "the camera gets close enough to see the facets.");
    }

    ImGui::SeparatorText("Surface color");
    glm::vec3 color = water.baseColor();
    if (ImGui::ColorEdit3("Shallow color", &color.x))
    {
        water.setBaseColor(color);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("The water's own colour at the surface - water.frag's baseColor, "
                          "blended toward Deep color with depth.");
    color = water.emissive();
    if (ImGui::ColorEdit3("Deep color", &color.x))
    {
        water.setEmissive(color);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("The colour absorption pulls toward as the column gets deeper - "
                          "water.frag's emissive field, not an actual light emitter.");

    ImGui::SeparatorText("Absorption and glint");
    bool boolValue = water.absorptionEnabled();
    if (ImGui::Checkbox("Absorption", &boolValue))
    {
        water.setAbsorptionEnabled(boolValue);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Blends the refracted scene toward Shallow/Deep color with depth. Off "
                          "leaves the refraction untinted.");
    f32 value = water.absorption();
    if (ImGui::DragFloat("Absorption distance", &value, 0.5f, 0.001f, 100000.0f))
    {
        water.setAbsorption(value);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("World-space depth at which the bottom is fully replaced by Deep "
                          "color - shallower water reads clearer, this is how far down that "
                          "clarity reaches.");
    boolValue = water.glintEnabled();
    if (ImGui::Checkbox("Glint", &boolValue))
    {
        water.setGlintEnabled(boolValue);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("A direct specular term that puts the sun on the water even where the "
                          "mirrored reflection cannot show it - an enclosed courtyard whose "
                          "near-horizontal reflected ray only ever hits a wall, for one.");
    value = water.glintStrength();
    if (ImGui::DragFloat("Glint strength", &value, 0.01f, 0.0f, 100.0f))
    {
        water.setGlintStrength(value);
        changed = true;
    }
    value = water.glintPower();
    if (ImGui::DragFloat("Glint power", &value, 1.0f, 1.0f, 4096.0f))
    {
        water.setGlintPower(value);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Narrows the glint's highlight - higher is a smaller, sharper sun "
                          "spot, lower is a broader glitter across the surface.");

    ImGui::SeparatorText("Fresnel and noise");
    value = water.fresnelBias();
    if (ImGui::SliderFloat("Fresnel bias", &value, 0.0f, 1.0f))
    {
        water.setFresnelBias(value);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Reflection mixed in even straight down the surface's own normal - 0 "
                          "is pure refraction looking straight down, higher shows some "
                          "reflection at every angle.");
    value = water.fresnelScale();
    if (ImGui::DragFloat("Fresnel scale", &value, 0.01f, 0.0f, 100.0f))
    {
        water.setFresnelScale(value);
        changed = true;
    }
    value = water.fresnelPower();
    if (ImGui::DragFloat("Fresnel power", &value, 0.1f, 0.1f, 4096.0f))
    {
        water.setFresnelPower(value);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How fast reflection takes over as the angle goes grazing - higher "
                          "keeps refraction dominant until closer to the horizon.");
    value = water.noiseScale();
    if (ImGui::DragFloat("Noise scale", &value, 0.001f, 0.0f, 10.0f, "%.3f"))
    {
        water.setNoiseScale(value);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How far the noise map distorts the reflection/refraction lookup UVs "
                          "- the ripple's own amplitude.");
    boolValue = water.distortionEnabled();
    if (ImGui::Checkbox("Distortion", &boolValue))
    {
        water.setDistortionEnabled(boolValue);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Off draws a perfectly flat, undistorted reflection/refraction - "
                          "useful to isolate whether a visual issue comes from the ripple or "
                          "from underneath it.");
    boolValue = water.depthRejectEnabled();
    if (ImGui::Checkbox("Depth reject", &boolValue))
    {
        water.setDepthRejectEnabled(boolValue);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Rejects a distorted refraction sample that lands nearer than the "
                          "undistorted one - without it, geometry standing at the surface (a "
                          "dock post, a boat hull) smears across the water around it.");

    ImGui::SeparatorText("Shore and scroll");
    value = water.shoreFade();
    if (ImGui::DragFloat("Shore fade", &value, 0.5f, 0.001f, 100000.0f))
    {
        water.setShoreFade(value);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("World-space distance from the shoreline over which distortion calms "
                          "down, so a distorted lookup cannot drag submerged pixels up over dry "
                          "geometry at the water's own edge.");
    boolValue = water.shoreFadeEnabled();
    if (ImGui::Checkbox("Shore fade opacity", &boolValue))
    {
        water.setShoreFadeEnabled(boolValue);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Fades the surface's own alpha out at the shoreline instead of ending "
                          "in a hard edge - right for water that runs out onto a shore, wrong "
                          "for a pool whose built sides already end it (reads as a pale scum "
                          "ramp against the stone there). Separate from Shore fade above, which "
                          "only damps the distortion.");
    value = water.scrollTimeScale();
    if (ImGui::DragFloat("Scroll time scale", &value, 0.01f, -100.0f, 100.0f))
    {
        water.setScrollTimeScale(value);
        changed = true;
    }
    value = water.scrollSpeed();
    if (ImGui::DragFloat("Scroll speed", &value, 0.01f, -100.0f, 100.0f))
    {
        water.setScrollSpeed(value);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Scroll time scale and Scroll speed together drive how fast the noise "
                          "UV crawls across the surface (water.vert's uTimeScale/uScroll) - "
                          "either alone at 0 leaves the noise stationary.");
    value = water.noiseTiling();
    if (ImGui::DragFloat("Noise tiling", &value, 0.01f, 0.0f, 1000.0f))
    {
        water.setNoiseTiling(value);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How many times the noise map repeats across the mesh's own UV - "
                          "water.vert's uTexScale.");

    if (changed)
        app().markDirty();
    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawMirrorComponent(GameObject& object, Mirror& mirror)
{
    bool changed = false;
    ImGui::Indent(14.0f);

    Scene* scene = object.scene();
    const usize mirrorCount = scene ? scene->mirrorCount() : 0;
    const usize oceanCount = scene ? scene->oceanCount() : 0;
    const usize waterCount = scene ? scene->waterCount() : 0;
    if (mirrorCount > 1)
        ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.3f, 1.0f),
                           "%zu Mirror components in this scene - Renderer::executeReflection() "
                           "only ever reflects the first MaterialMirror surface it finds each "
                           "frame, so only one of them actually shows a reflection.",
                           mirrorCount);
    if (oceanCount > 0 || waterCount > 0)
        ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.3f, 1.0f),
                           "This scene also has %zu Ocean and %zu Water component(s) - they "
                           "compete for the same one reflection plane, and a Mirror always wins "
                           "over either when one is found.",
                           oceanCount, waterCount);

    f32 value = mirror.strength();
    if (ImGui::SliderFloat("Strength", &value, 0.0f, 1.0f))
    {
        mirror.setStrength(value);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How much of the shaded colour the reflection replaces, weighted by a "
                          "Fresnel curve so a grazing angle reflects more than a face-on one.");

    static const f32 kQualityScales[] = {0.25f, 0.5f, 1.0f};
    static const char* kQualityNames[] = {"Low", "Medium", "High"};
    int qualityIndex = 1;
    for (int i = 0; i < IM_ARRAYSIZE(kQualityScales); ++i)
        if (glm::abs(mirror.resolutionScale() - kQualityScales[i]) < 0.001f)
            qualityIndex = i;
    if (ImGui::Combo("Quality", &qualityIndex, kQualityNames, IM_ARRAYSIZE(kQualityNames)))
    {
        mirror.setResolutionScale(kQualityScales[qualityIndex]);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Resolution of the reflection texture, as a fraction of the screen. "
                          "Only matters when this is the one Mirror the scene actually reflects "
                          "through this frame - give High to whichever one the camera is pointed "
                          "at, Low to a background one.");

    value = mirror.bumpStrength();
    if (ImGui::SliderFloat("Bump strength", &value, 0.0f, 0.05f, "%.3f"))
    {
        mirror.setBumpStrength(value);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Distorts the reflection using this material's own Normal map - 0 is "
                          "a perfectly flat mirror, higher looks like slightly uneven or rippled "
                          "glass. Needs a Normal texture assigned on the mesh's material to do "
                          "anything.");

    value = mirror.fovZoom();
    if (value <= 0.0f)
        mirror.setFovZoom(1.0f);
    if (ImGui::SliderFloat("Zoom", &value, 0.3f, 3.0f, "%.2f"))
    {
        mirror.setFovZoom(value);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Widens (>1) or narrows (<1) the reflected camera's own frustum, "
                          "already fitted to this Mirror's own rectangle - 1 is that exact fit. "
                          "Above 1 buys a little extra room past the edges (useful with Bump); "
                          "below 1 crops in, more distortion at the rim either way.");

    value = mirror.farPlane();
    if (ImGui::DragFloat("Far plane", &value, 10.0f, 0.0f, 100000.0f,
                         value <= 0.0f ? "Auto" : "%.0f"))
    {
        mirror.setFarPlane(value);
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How far the reflected camera can see. 0 is automatic - twice the "
                          "distance to the mirror, floored at 5000 - which Renderer:: "
                          "executeReflection() has no better guess than since a scene's real "
                          "far plane is not tracked anywhere past the main camera's own "
                          "projection matrix. Set this by hand if the reflection is missing "
                          "anything that should be far behind the mirror.");

    if (!object.getComponent<MeshRenderer>())
        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f),
                           "No MeshRenderer on this object - the mirror has no surface to draw "
                           "or reflect through.");

    if (changed)
        app().markDirty();
    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawAnimatorComponent(Animator& animator)
{
    ImGui::Indent(14.0f);
    if (!animator.bound())
    {
        ImGui::TextDisabled("Not bound - see Add Component below, or the Animation panel.");
        ImGui::Unindent(14.0f);
        return;
    }
    const Skeleton* skeleton = animator.skeleton();
    if (skeleton)
        ImGui::Text("%u bones, %u layer(s), %u IK chain(s)", skeleton->boneCount(),
                   animator.layerCount(), animator.ikChainCount());

    if (const AnimationSet* set = Animations().get(animator.animationSet()))
    {
        ImGui::TextUnformatted("Clips");
        // Non-const so events can be added: they belong to the clip, and the
        // set is what everyone playing it shares - which is the point, since
        // "attack hits at 0.4s" is a property of the animation and not of
        // whoever happens to be playing it.
        AnimationSet* editable = const_cast<AnimationSet*>(set);
        for (AnimationClip& clip : editable->clips)
        {
            ImGui::PushID(clip.name().c_str());
            const bool open = ImGui::TreeNode(
                clip.name().c_str(), "%s (%.2fs, %zu event%s)", clip.name().c_str(),
                static_cast<double>(clip.duration()), clip.events().size(),
                clip.events().size() == 1 ? "" : "s");
            if (open)
            {
                std::string toRemove;
                for (const AnimationEvent& event : clip.events())
                {
                    ImGui::PushID(event.name.c_str());
                    ImGui::BulletText("%.3fs  %s", static_cast<double>(event.time),
                                     event.name.c_str());
                    ImGui::SameLine();
                    if (ImGui::SmallButton("x"))
                        toRemove = event.name;
                    ImGui::PopID();
                }
                if (!toRemove.empty())
                {
                    app().recordUndo();
                    clip.removeEvent(toRemove);
                    app().markDirty();
                }

                // Adding one: a time and a name. The name is what the script
                // compares against, so it is free text rather than a list.
                ImGui::SetNextItemWidth(80.0f);
                ImGui::DragFloat("##eventTime", &mAnimationEventTime, 0.01f, 0.0f,
                                glm::max(clip.duration(), 0.01f), "%.3fs");
                ImGui::SameLine();
                ImGui::SetNextItemWidth(140.0f);
                ImGui::InputText("##eventName", mAnimationEventName,
                                sizeof(mAnimationEventName));
                ImGui::SameLine();
                if (ImGui::Button("Add Event") && mAnimationEventName[0] != '\0')
                {
                    app().recordUndo();
                    clip.addEvent(mAnimationEventTime, mAnimationEventName);
                    app().markDirty();
                }
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("A named moment in this clip. A script reads what fired "
                                      "this frame with layer.event_count() and layer.event(i) - "
                                      "no polling the clip time against a number.");
                ImGui::TreePop();
            }
            ImGui::PopID();
        }
        if (set->clips.empty())
            ImGui::TextDisabled("No clips bound yet.");
    }

    // Adding a clip to a live Animator: sets are cached by their exact
    // (skeleton, clips) file list, so "add" is really "load the same
    // skeleton with one more clip and rebind" - the old set stays cached
    // for whoever else still holds it. The dropped file goes through the
    // same ensureAnimationFile() the Add Animator popup uses, so a .fbx
    // clip converts to .ranim beside its source on the way in.
    ImGui::Button("(drop a .ranim/.fbx clip here to add it)", ImVec2(-FLT_MIN, 0.0f));
    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
        {
            const std::string dropped(static_cast<const char*>(payload->Data),
                                      static_cast<usize>(payload->DataSize));
            const std::string extension = lowerExtension(dropped);
            if (extension != "ranim" && extension != "fbx" && extension != "b3d" &&
                extension != "ms3d" && extension != "gltf" && extension != "glb")
            {
                Log::warning("InspectorPanel: '%s' is not an animation clip", dropped.c_str());
                app().toasts().warning(FileSystem::fileName(dropped) +
                                       " is not an animation clip");
            }
            else if (skeleton)
            {
                const std::string skeletonPath =
                    Animations().skeletonSourceFile(animator.animationSet());
                std::vector<std::string> clips =
                    Animations().animationSourceFiles(animator.animationSet());
                // One dropped file can hold several clips - a .glb usually
                // does - so each of them joins the set, minus the ones this
                // Animator already carries.
                std::vector<std::string> droppedPaths;
                if (!ensureAnimationFiles(dropped, *skeleton, droppedPaths))
                {
                    Log::error("InspectorPanel: could not read a clip from '%s' against this "
                               "skeleton",
                               dropped.c_str());
                    app().toasts().error("Could not read a clip from " +
                                         FileSystem::fileName(dropped));
                }
                else if (skeletonPath.empty())
                {
                    Log::error("InspectorPanel: this Animator's set has no source files - it was "
                               "bound in memory, clips cannot be added by file");
                    app().toasts().error("This Animator was not bound from files - cannot add "
                                         "clips to it");
                }
                else
                {
                    usize added = 0;
                    std::string lastAdded;
                    for (const std::string& clipPath : droppedPaths)
                    {
                        if (std::find(clips.begin(), clips.end(), clipPath) != clips.end())
                            continue;
                        clips.push_back(clipPath);
                        lastAdded = clipPath;
                        ++added;
                    }
                    if (added == 0)
                        app().toasts().info(FileSystem::fileName(dropped) +
                                            " is already bound");
                    else
                    {
                        const AnimationSetHandle handle =
                            Animations().loadFromFiles(skeletonPath, clips);
                        if (handle.valid())
                        {
                            animator.bind(handle);
                            app().markDirty();
                            app().toasts().success(
                                added == 1 ? "Added clip " + FileSystem::fileName(lastAdded)
                                           : "Added " + std::to_string(added) + " clips from " +
                                                 FileSystem::fileName(dropped));
                        }
                        else
                        {
                            Log::error("InspectorPanel: loadFromFiles() failed adding '%s'",
                                       dropped.c_str());
                            app().toasts().error("Could not rebind with " +
                                                 FileSystem::fileName(dropped));
                        }
                    }
                }
            }
        }
        ImGui::EndDragDropTarget();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Drag an animation file from the Assets panel. Test playback in the "
                          "Animation panel.");
    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawParticleEmitterComponent(ParticleEmitter& emitter)
{
    ImGui::Indent(14.0f);
    bool changed = false;
    if (ImGui::Button("Bullet preset")) { ParticleEmitter::presetBulletImpact(emitter); changed = true; }
    ImGui::SameLine();
    if (ImGui::Button("Debris preset")) { ParticleEmitter::presetDebris(emitter); changed = true; }
    if (ImGui::Button("Dust preset")) { ParticleEmitter::presetDust(emitter); changed = true; }
    ImGui::SameLine();
    if (ImGui::Button("Smoke preset")) { ParticleEmitter::presetSmoke(emitter); changed = true; }
    int mode = static_cast<int>(emitter.emissionMode());
    const char* modes[] = {"Continuous", "Burst", "One Shot", "Pulse"};
    if (ImGui::Combo("Emission mode", &mode, modes, IM_ARRAYSIZE(modes)))
    {
        emitter.setEmissionMode(static_cast<ParticleEmissionMode>(glm::clamp(mode, 0, 3)));
        changed = true;
    }
    int maxParticles = static_cast<int>(emitter.maxParticles());
    if (ImGui::DragInt("Max particles", &maxParticles, 1.0f, 1, 1000000)) { emitter.setMaxParticles(static_cast<u32>(maxParticles)); changed = true; }
    f32 value = 0.0f;
    if (mode == static_cast<int>(ParticleEmissionMode::Continuous))
    {
        value = emitter.emissionRate();
        if (ImGui::DragFloat("Emission rate", &value, 0.1f, 0.0f, 100000.0f)) { emitter.setContinuous(value); changed = true; }
    }
    else if (mode == static_cast<int>(ParticleEmissionMode::Burst))
    {
        int count = static_cast<int>(emitter.burstCount());
        f32 interval = emitter.burstInterval();
        bool emissionChanged = ImGui::DragInt("Burst count", &count, 1.0f, 1, 1000000);
        emissionChanged |= ImGui::DragFloat("Burst interval", &interval, 0.01f, 0.001f, 100000.0f);
        if (emissionChanged)
        { emitter.setBurst(static_cast<u32>(count), interval); changed = true; }
    }
    else if (mode == static_cast<int>(ParticleEmissionMode::OneShot))
    {
        int count = static_cast<int>(emitter.oneShotCount());
        if (ImGui::DragInt("One shot count", &count, 1.0f, 1, 1000000)) { emitter.setOneShot(static_cast<u32>(count)); changed = true; }
    }
    else
    {
        f32 rate = emitter.pulseRate();
        int count = static_cast<int>(emitter.particlesPerPulse());
        bool emissionChanged = ImGui::DragFloat("Pulse rate", &rate, 0.1f, 0.0f, 100000.0f);
        emissionChanged |= ImGui::DragInt("Particles per pulse", &count, 1.0f, 1, 1000000);
        if (emissionChanged)
        { emitter.setPulse(rate, static_cast<u32>(count)); changed = true; }
    }

    int shape = static_cast<int>(emitter.shape());
    const char* shapes[] = {"Point", "Sphere", "Box", "Cone", "Circle", "Ring"};
    if (ImGui::Combo("Shape", &shape, shapes, IM_ARRAYSIZE(shapes)))
    {
        if (shape == 0) emitter.setShapePoint();
        else if (shape == 1) emitter.setShapeSphere(emitter.shapeRadius());
        else if (shape == 2) emitter.setShapeBox(emitter.shapeBoxSize());
        else if (shape == 3) emitter.setShapeCone(emitter.shapeConeAngle(), emitter.shapeRadius());
        else if (shape == 4) emitter.setShapeCircle(emitter.shapeRadius());
        else emitter.setShapeRing(emitter.shapeRadius(), emitter.shapeInnerRadius());
        changed = true;
    }
    if (shape == 1 || shape == 4)
    {
        value = emitter.shapeRadius();
        if (ImGui::DragFloat("Shape radius", &value, 0.01f, 0.0f, 100000.0f)) { if (shape == 1) emitter.setShapeSphere(value); else emitter.setShapeCircle(value); changed = true; }
    }
    else if (shape == 2)
    {
        glm::vec3 box = emitter.shapeBoxSize();
        if (ImGui::DragFloat3("Box size", &box.x, 0.01f, 0.0f, 100000.0f)) { emitter.setShapeBox(box); changed = true; }
    }
    else if (shape == 3)
    {
        f32 angle = emitter.shapeConeAngle();
        f32 radius = emitter.shapeRadius();
        bool shapeChanged = ImGui::DragFloat("Cone angle", &angle, 0.1f, 0.0f, 180.0f);
        shapeChanged |= ImGui::DragFloat("Cone radius", &radius, 0.01f, 0.0f, 100000.0f);
        if (shapeChanged)
        { emitter.setShapeCone(angle, radius); changed = true; }
    }
    else if (shape == 5)
    {
        f32 outer = emitter.shapeRadius();
        f32 inner = emitter.shapeInnerRadius();
        bool shapeChanged = ImGui::DragFloat("Outer radius", &outer, 0.01f, 0.0f, 100000.0f);
        shapeChanged |= ImGui::DragFloat("Inner radius", &inner, 0.01f, 0.0f, 100000.0f);
        if (shapeChanged)
        { emitter.setShapeRing(outer, inner); changed = true; }
    }

    glm::vec3 offset = emitter.emissionOffset();
    if (ImGui::DragFloat3("Offset", &offset.x, 0.01f)) { emitter.setEmissionOffset(offset); changed = true; }
    value = emitter.lifetimeMin();
    f32 value2 = emitter.lifetimeMax();
    if (ImGui::DragFloatRange2("Lifetime", &value, &value2, 0.01f, 0.001f, 100000.0f)) { emitter.setLifetime(value, value2); changed = true; }
    value = emitter.speedMin(); value2 = emitter.speedMax();
    if (ImGui::DragFloatRange2("Speed", &value, &value2, 0.01f, 0.0f, 100000.0f)) { emitter.setSpeed(value, value2); changed = true; }
    glm::vec2 size = emitter.sizeStart(); glm::vec2 end = emitter.sizeEnd();
    if (ImGui::DragFloat2("Start size", &size.x, 0.01f, 0.0f, 10000.0f)) { emitter.setSize(size, end); changed = true; }
    if (ImGui::DragFloat2("End size", &end.x, 0.01f, 0.0f, 10000.0f)) { emitter.setSize(size, end); changed = true; }
    float startColor[4] = {emitter.colorStart().red(), emitter.colorStart().green(), emitter.colorStart().blue(), emitter.colorStart().alpha()};
    float endColor[4] = {emitter.colorEnd().red(), emitter.colorEnd().green(), emitter.colorEnd().blue(), emitter.colorEnd().alpha()};
    bool colorChanged = ImGui::ColorEdit4("Start color", startColor);
    colorChanged |= ImGui::ColorEdit4("End color", endColor);
    if (colorChanged)
    {
        emitter.setColor(Color::fromRGBFloat(startColor[0], startColor[1], startColor[2], startColor[3]),
                         Color::fromRGBFloat(endColor[0], endColor[1], endColor[2], endColor[3]));
        changed = true;
    }
    glm::vec3 direction = emitter.emissionDirection();
    if (ImGui::DragFloat3("Direction", &direction.x, 0.01f, -1.0f, 1.0f)) { emitter.setEmissionDirection(direction); changed = true; }
    value = emitter.spreadAngle();
    if (ImGui::SliderFloat("Spread angle", &value, 0.0f, 180.0f)) { emitter.setSpreadAngle(value); changed = true; }
    value = emitter.rotationSpeedMin(); value2 = emitter.rotationSpeedMax();
    if (ImGui::DragFloatRange2("Rotation speed", &value, &value2, 0.01f, -1000.0f, 1000.0f)) { emitter.setRotationSpeed(value, value2); changed = true; }
    glm::vec3 gravity = emitter.gravity();
    if (ImGui::DragFloat3("Gravity", &gravity.x, 0.01f, -1000.0f, 1000.0f)) { emitter.setGravity(gravity); changed = true; }
    value = emitter.drag();
    if (ImGui::DragFloat("Drag", &value, 0.01f, 0.0f, 100.0f)) { emitter.setDrag(value); changed = true; }
    value = emitter.duration();
    if (ImGui::DragFloat("Duration", &value, 0.01f, -1.0f, 100000.0f)) { emitter.setDuration(value); changed = true; }
    bool enabled = emitter.loop();
    if (ImGui::Checkbox("Loop", &enabled)) { emitter.setLoop(enabled); changed = true; }

    bool atlas = emitter.usesAtlas();
    if (ImGui::Checkbox("Atlas", &atlas))
    {
        if (atlas) emitter.setAtlasGrid(emitter.atlasCols(), emitter.atlasRows()); else emitter.clearAtlas();
        changed = true;
    }
    if (atlas)
    {
        int cols = static_cast<int>(emitter.atlasCols());
        int rows = static_cast<int>(emitter.atlasRows());
        bool atlasChanged = ImGui::DragInt("Atlas columns", &cols, 1.0f, 1, 64);
        atlasChanged |= ImGui::DragInt("Atlas rows", &rows, 1.0f, 1, 64);
        if (atlasChanged)
        { emitter.setAtlasGrid(static_cast<u32>(cols), static_cast<u32>(rows)); changed = true; }
    }

    ImGui::Button(emitter.textureFile().empty() ? "Drop texture here" : emitter.textureFile().c_str(), ImVec2(-FLT_MIN, 0.0f));
    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
        {
            emitter.setTextureFile(std::string(static_cast<const char*>(payload->Data), payload->DataSize));
            changed = true;
        }
        ImGui::EndDragDropTarget();
    }
    if (!emitter.textureFile().empty() && ImGui::Button("Clear texture"))
    {
        emitter.setTextureFile(std::string());
        changed = true;
    }
    enabled = emitter.additive();
    if (ImGui::Checkbox("Additive", &enabled)) { emitter.setAdditive(enabled); changed = true; }
    enabled = emitter.depthTest();
    if (ImGui::Checkbox("Depth test", &enabled)) { emitter.setDepthTest(enabled); changed = true; }
    int billboard = static_cast<int>(emitter.billboardMode());
    const char* billboards[] = {"Free", "Upright", "Fixed"};
    if (ImGui::Combo("Billboard", &billboard, billboards, IM_ARRAYSIZE(billboards))) { emitter.setBillboardMode(static_cast<BillboardMode>(glm::clamp(billboard, 0, 2))); changed = true; }

    if (ImGui::TreeNode("Affectors"))
    {
        s32 removeAffector = -1;
        for (usize i = 0; i < emitter.affectors().size(); ++i)
        {
            ParticleAffector* affector = emitter.affectors()[i];
            ImGui::PushID(static_cast<int>(i));
            changed |= ImGui::Checkbox("Enabled", &affector->enabled);
            if (auto* gravityAffector = dynamic_cast<GravityAffector*>(affector)) changed |= ImGui::DragFloat3("Gravity", &gravityAffector->gravity.x, 0.01f);
            else if (auto* dragAffector = dynamic_cast<DragAffector*>(affector)) changed |= ImGui::DragFloat("Drag", &dragAffector->drag, 0.01f, 0.0f, 100.0f);
            else if (auto* vortex = dynamic_cast<VortexAffector*>(affector)) { changed |= ImGui::DragFloat3("Center", &vortex->center.x, 0.01f); changed |= ImGui::DragFloat("Strength", &vortex->strength, 0.01f); changed |= ImGui::DragFloat("Radius", &vortex->radius, 0.01f, 0.0f, 100000.0f); }
            else if (auto* attractor = dynamic_cast<AttractorAffector*>(affector)) { changed |= ImGui::DragFloat3("Position", &attractor->position.x, 0.01f); changed |= ImGui::DragFloat("Strength", &attractor->strength, 0.01f); changed |= ImGui::DragFloat("Radius", &attractor->radius, 0.01f, 0.0f, 100000.0f); changed |= ImGui::Checkbox("Repulse", &attractor->repulse); }
            else if (auto* turbulence = dynamic_cast<TurbulenceAffector*>(affector)) { changed |= ImGui::DragFloat("Strength", &turbulence->strength, 0.01f); changed |= ImGui::DragFloat("Frequency", &turbulence->frequency, 0.01f); }
            else if (auto* color = dynamic_cast<ColorOverLifetimeAffector*>(affector))
            {
                float start[4] = {color->startColor.red(), color->startColor.green(), color->startColor.blue(), color->startColor.alpha()};
                float end[4] = {color->endColor.red(), color->endColor.green(), color->endColor.blue(), color->endColor.alpha()};
                bool affectorChanged = ImGui::ColorEdit4("Start", start);
                affectorChanged |= ImGui::ColorEdit4("End", end);
                if (affectorChanged)
                {
                    color->startColor = Color::fromRGBFloat(start[0], start[1], start[2], start[3]);
                    color->endColor = Color::fromRGBFloat(end[0], end[1], end[2], end[3]);
                    changed = true;
                }
            }
            else if (auto* sizeAffector = dynamic_cast<SizeOverLifetimeAffector*>(affector))
            {
                changed |= ImGui::DragFloat2("Start", &sizeAffector->startSize.x, 0.01f, 0.0f, 10000.0f);
                changed |= ImGui::DragFloat2("End", &sizeAffector->endSize.x, 0.01f, 0.0f, 10000.0f);
            }
            if (ImGui::SmallButton("Remove")) removeAffector = static_cast<s32>(i);
            ImGui::Separator();
            ImGui::PopID();
        }
        if (removeAffector >= 0 && emitter.removeAffector(static_cast<usize>(removeAffector)))
            changed = true;
        if (ImGui::Button("Add gravity")) { emitter.addAffector(new GravityAffector(glm::vec3(0.0f, -9.8f, 0.0f))); changed = true; }
        ImGui::SameLine();
        if (ImGui::Button("Add drag")) { emitter.addAffector(new DragAffector(0.1f)); changed = true; }
        if (ImGui::Button("Add vortex")) { emitter.addAffector(new VortexAffector(glm::vec3(0.0f), 1.0f, 1.0f)); changed = true; }
        ImGui::SameLine();
        if (ImGui::Button("Add attractor")) { emitter.addAffector(new AttractorAffector(glm::vec3(0.0f), 1.0f, 1.0f)); changed = true; }
        if (ImGui::Button("Add turbulence")) { emitter.addAffector(new TurbulenceAffector(1.0f, 1.0f)); changed = true; }
        ImGui::SameLine();
        if (ImGui::Button("Add color")) { emitter.addAffector(new ColorOverLifetimeAffector(emitter.colorStart(), emitter.colorEnd())); changed = true; }
        if (ImGui::Button("Add size")) { emitter.addAffector(new SizeOverLifetimeAffector(emitter.sizeStart(), emitter.sizeEnd())); changed = true; }
        if (ImGui::Button("Clear affectors")) { emitter.clearAffectors(); changed = true; }
        ImGui::TreePop();
    }

    if (ImGui::Button(emitter.isPlaying() ? "Stop" : "Play"))
    {
        if (emitter.isPlaying()) emitter.stop(); else emitter.play();
        changed = true;
    }
    if (changed)
        app().markDirty();
    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawParticleEffectComponent(ParticleEffect& effect)
{
    bool changed = false;
    int mode = effect.mode() == ParticleEffectMode::OneShot ? 0 : 1;
    const char* modes[] = {"One Shot", "Continuous"};
    if (ImGui::Combo("Mode", &mode, modes, IM_ARRAYSIZE(modes)))
    {
        effect.setMode(mode == 0 ? ParticleEffectMode::OneShot
                                 : ParticleEffectMode::Continuous);
        changed = true;
    }

    int burstCount = static_cast<int>(effect.burstCount());
    if (mode == 0 && ImGui::DragInt("Burst Count", &burstCount, 1.0f, 1, 100000))
    {
        effect.setBurstCount(static_cast<u32>(burstCount));
        changed = true;
    }
    bool autoDestroy = effect.autoDestroy();
    if (ImGui::Checkbox("Auto Destroy", &autoDestroy))
    {
        effect.setAutoDestroy(autoDestroy);
        changed = true;
    }
    bool ownerDirection = effect.useOwnerDirection();
    if (ImGui::Checkbox("Use Owner Direction", &ownerDirection))
    {
        effect.setUseOwnerDirection(ownerDirection);
        changed = true;
    }

    if (effect.isPlaying())
    {
        if (ImGui::Button("Stop", ImVec2(-FLT_MIN, 0.0f)))
        {
            effect.stop();
            changed = true;
        }
    }
    else if (ImGui::Button("Play", ImVec2(-FLT_MIN, 0.0f)))
    {
        effect.play();
        changed = true;
    }

    ParticleSystem::Emitter emitter = effect.emitter();
    ImGui::SeparatorText("Emitter");
    changed |= ImGui::DragFloat("Rate", &emitter.rate, 0.5f, 0.0f, 100000.0f);
    changed |= ImGui::DragFloat3("Direction", &emitter.direction.x, 0.01f, -1.0f, 1.0f);
    f32 spreadDegrees = glm::degrees(emitter.spread);
    if (ImGui::SliderFloat("Spread", &spreadDegrees, 0.0f, 180.0f, "%.1f deg"))
    {
        emitter.spread = glm::radians(spreadDegrees);
        changed = true;
    }
    changed |= ImGui::DragFloatRange2("Speed", &emitter.speedMin, &emitter.speedMax, 0.1f,
                                      0.0f, 100000.0f);
    changed |= ImGui::DragFloatRange2("Lifetime", &emitter.lifeMin, &emitter.lifeMax, 0.05f,
                                      0.01f, 10000.0f);
    changed |= ImGui::DragFloat("Start Size", &emitter.sizeBegin, 0.01f, 0.0f, 10000.0f);
    changed |= ImGui::DragFloat("End Size", &emitter.sizeEnd, 0.01f, 0.0f, 10000.0f);
    changed |= ImGui::ColorEdit4("Start Color", &emitter.colorBegin.x);
    changed |= ImGui::ColorEdit4("End Color", &emitter.colorEnd.x);
    changed |= ImGui::DragFloat("Mass", &emitter.mass, 0.01f, 0.0f, 10000.0f);
    changed |= ImGui::DragFloat("Rotation Velocity", &emitter.rotationVelocity, 0.01f,
                                -1000.0f, 1000.0f);
    changed |= ImGui::DragFloat("Start Radius", &emitter.startRadius, 0.01f, 0.0f, 10000.0f);
    if (changed)
    {
        effect.setEmitter(emitter);
        app().markDirty();
    }
}

void InspectorPanel::drawAddComponentSection(GameObject& object)
{
    // A menu, not a single button, on purpose - HierarchyPanel's own Create
    // menu (drawCreateMenu()) is the model, categories included: this list
    // only grows as more component kinds pick up an "attach to an object
    // that already exists" path. Only a component simple enough to need
    // nothing beyond addComponent<T>() (or a fixed one-time setup call,
    // ReflectionProbe's create()) belongs here directly; anything that needs
    // geometry/data building at creation time (Terrain, Road,
    // ParticleEffect, ...) stays Hierarchy-only until it grows its own "add
    // to existing object" setup to mirror here.
    //
    // A component whose prerequisites are missing is disabled rather than
    // hidden - a greyed entry says what to add first, an absent one reads as
    // a component the engine does not have.
    if (ImGui::Button(ICON_MDI_PLUS " Add Component"))
        ImGui::OpenPopup("AddComponentMenu");

    if (ImGui::BeginPopup("AddComponentMenu"))
    {
        if (ImGui::BeginMenu("Camera"))
        {
            if (ImGui::MenuItem("Camera"))
            {
                object.addComponent<Camera>();
                app().markDirty();
            }
            // The controllers drive a Camera on the same object, so they are
            // only offered once there is one to drive.
            ImGui::BeginDisabled(!object.getComponent<Camera>());
            ImGui::SeparatorText("Controller");
            if (ImGui::MenuItem("FreeFly"))
            {
                object.addComponent<FreeFly>();
                app().markDirty();
            }
            if (ImGui::MenuItem("FPS"))
            {
                object.addComponent<FPS>();
                app().markDirty();
            }
            if (ImGui::MenuItem("Orbit"))
            {
                object.addComponent<Orbit>();
                app().markDirty();
            }
            if (ImGui::MenuItem("Maya"))
            {
                object.addComponent<Maya>();
                app().markDirty();
            }
            if (ImGui::MenuItem("ThirdPerson"))
            {
                object.addComponent<ThirdPerson>();
                app().markDirty();
            }
            ImGui::EndDisabled();
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("Light"))
        {
            bool added = false;
            if (ImGui::MenuItem("Directional"))
            {
                object.addComponent<DirectionalLight>();
                added = true;
            }
            if (ImGui::MenuItem("Point"))
            {
                object.addComponent<PointLight>();
                added = true;
            }
            if (ImGui::MenuItem("Spot"))
            {
                object.addComponent<SpotLight>();
                added = true;
            }
            if (ImGui::MenuItem("Rectangle"))
            {
                object.addComponent<RectangleLight>();
                added = true;
            }
            if (added)
                app().markDirty();
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("Rendering"))
        {
            if (ImGui::MenuItem("Text3D"))
            {
                object.addComponent<Text3D>();
                app().markDirty();
            }
            if (ImGui::MenuItem("Billboard"))
            {
                object.addComponent<Billboard>();
                app().markDirty();
            }
            if (ImGui::MenuItem("Reflection Probe"))
            {
                // Same one-time setup HierarchyPanel's createReflectionProbeObject()
                // gives a freshly created one - addComponent<T>() alone leaves this
                // one inert (no cubemap yet), unlike everything else in this menu.
                ReflectionProbe* probeComponent = object.addComponent<ReflectionProbe>();
                probeComponent->create(128);
                EnvironmentProbe& env = probeComponent->probe();
                env.extents = glm::vec3(0.0f);
                env.influenceRadius = 5.0f;
                env.content = EnvironmentProbe::Content::SkyAndWorld;
                env.refresh = EnvironmentProbe::Refresh::Automatic;
                env.invalidate();
                app().markDirty();
            }
            // Hair grows from an existing mesh's surface, and one head of it
            // is all an object can carry.
            ImGui::BeginDisabled(object.getComponent<Hair>() || !object.getComponent<MeshRenderer>());
            if (ImGui::MenuItem("Hair"))
            {
                Hair* hair = object.addComponent<Hair>();
                hair->generate();
                app().markDirty();
            }
            ImGui::EndDisabled();
            // Water's default Plane shape generates its own mesh, so it needs
            // no MeshRenderer already on the object - Mirror has no shape of
            // its own to generate and stays disabled without one.
            if (ImGui::MenuItem("Water"))
            {
                object.addComponent<Water>();
                app().markDirty();
            }
            ImGui::BeginDisabled(!object.getComponent<MeshRenderer>());
            if (ImGui::MenuItem("Mirror"))
            {
                object.addComponent<Mirror>();
                app().markDirty();
            }
            ImGui::EndDisabled();
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("Physics"))
        {
            if (ImGui::MenuItem("Collider"))
            {
                object.addComponent<Collider>();
                app().markDirty();
            }
            if (ImGui::MenuItem("Box Collider"))
            {
                object.addComponent<BoxCollider>();
                app().markDirty();
            }
            if (ImGui::MenuItem("Sphere Collider"))
            {
                object.addComponent<SphereCollider>();
                app().markDirty();
            }
            if (ImGui::MenuItem("Capsule Collider"))
            {
                object.addComponent<CapsuleCollider>();
                app().markDirty();
            }
            if (ImGui::MenuItem("Plane Collider"))
            {
                object.addComponent<PlaneCollider>();
                app().markDirty();
            }
            if (ImGui::MenuItem("Mesh Collider"))
            {
                MeshCollider* collider = object.addComponent<MeshCollider>();
                if (collider)
                    collider->rebuild();
                app().markDirty();
            }
            if (ImGui::MenuItem("RigidBody"))
            {
                // A lone collider on this object may already have asked Scene
                // for an implicit static body - promote that one in place
                // rather than fail to add a second into the single slot.
                if (Physics::RigidBody* implicitBody = object.getComponent<Physics::RigidBody>();
                    implicitBody && implicitBody->isImplicit())
                {
                    implicitBody->setImplicit(false);
                    implicitBody->rebuildColliderShape();
                }
                else
                    object.addComponent<Physics::RigidBody>();
                app().markDirty();
            }
            if (ImGui::BeginMenu("Joint"))
            {
                bool added = false;
                if (ImGui::MenuItem("DistanceJoint"))
                {
                    object.addComponent<Physics::DistanceJoint>();
                    added = true;
                }
                if (ImGui::MenuItem("FixedJoint"))
                {
                    object.addComponent<Physics::FixedJoint>();
                    added = true;
                }
                if (ImGui::MenuItem("HingeJoint"))
                {
                    object.addComponent<Physics::HingeJoint>();
                    added = true;
                }
                if (ImGui::MenuItem("SliderJoint"))
                {
                    object.addComponent<Physics::SliderJoint>();
                    added = true;
                }
                if (ImGui::MenuItem("PistonJoint"))
                {
                    object.addComponent<Physics::PistonJoint>();
                    added = true;
                }
                if (ImGui::MenuItem("UniversalJoint"))
                {
                    object.addComponent<Physics::UniversalJoint>();
                    added = true;
                }
                if (ImGui::MenuItem("PointJoint"))
                {
                    object.addComponent<Physics::PointJoint>();
                    added = true;
                }
                if (ImGui::MenuItem("WheelJoint"))
                {
                    object.addComponent<Physics::WheelJoint>();
                    added = true;
                }
                if (added)
                    app().markDirty();
                ImGui::EndMenu();
            }
            if (ImGui::MenuItem("Ragdoll"))
            {
                app().recordUndo();
                object.addComponent<Ragdoll>();
                app().markDirty();
            }
            if (ImGui::MenuItem("SoftBody"))
            {
                app().recordUndo();
                object.addComponent<SoftBody>();
                app().markDirty();
            }
            if (ImGui::MenuItem("Fracture"))
            {
                app().recordUndo();
                object.addComponent<Fracture>();
                app().markDirty();
            }
            if (ImGui::MenuItem("Vehicle"))
            {
                app().recordUndo();
                object.addComponent<Vehicle>();
                app().markDirty();
            }
            if (ImGui::MenuItem("Motorcycle"))
            {
                app().recordUndo();
                object.addComponent<Motorcycle>();
                app().markDirty();
            }
            // Needs a Vehicle or Motorcycle sibling to read wheels from -
            // disabled rather than hidden so it stays discoverable before one
            // is added.
            ImGui::BeginDisabled(!object.getComponent<Vehicle>() && !object.getComponent<Motorcycle>());
            if (ImGui::MenuItem("SkidMarks"))
            {
                app().recordUndo();
                object.addComponent<SkidMarks>();
                app().markDirty();
            }
            ImGui::EndDisabled();
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("AI"))
        {
            if (ImGui::MenuItem("Agent"))
            {
                app().recordUndo();
                object.addComponent<Agent>();
                app().markDirty();
            }
            if (ImGui::MenuItem("Obstacle"))
            {
                app().recordUndo();
                object.addComponent<Obstacle>();
                app().markDirty();
            }
            if (ImGui::MenuItem("Waypoints"))
            {
                app().recordUndo();
                object.addComponent<Waypoints>();
                app().markDirty();
            }
            if (ImGui::MenuItem("NavMeshSurface"))
            {
                app().recordUndo();
                object.addComponent<NavMeshSurface>();
                app().markDirty();
            }
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("World"))
        {
            if (ImGui::MenuItem("Voxel World"))
            {
                app().recordUndo();
                object.addComponent<VoxelWorldComponent>();
                app().markDirty();
            }
            if (ImGui::MenuItem("TiledTerrain"))
            {
                app().recordUndo();
                object.addComponent<TiledTerrain>();
                app().markDirty();
            }
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("Scripting"))
        {
            if (ImGui::MenuItem("Zen Behaviour"))
            {
                object.addComponent<ZenBehaviour>();
                app().markDirty();
            }
            if (ImGui::MenuItem("SelfDestroy"))
            {
                object.addComponent<SelfDestroy>();
                app().markDirty();
            }
            ImGui::EndMenu();
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Audio Player"))
        {
            object.addComponent<AudioPlayer>();
            app().markDirty();
        }
        if (ImGui::MenuItem("Bone Attachment"))
        {
            object.addComponent<BoneAttachment>();
            app().markDirty();
        }
        if (ImGui::MenuItem("Morph Renderer"))
        {
            app().recordUndo();
            object.addComponent<MorphRenderer>();
            app().markDirty();
        }
        if (ImGui::MenuItem("Tag Attachment"))
        {
            object.addComponent<TagAttachment>();
            app().markDirty();
        }
        if (ImGui::MenuItem("Animator..."))
        {
            mNewAnimatorClipFiles.clear();
            mNewAnimatorError.clear();
            // A skinned MeshRenderer's bone indices come from THIS file's own
            // buildBoneMap() call, made once at mesh-import time - loading the
            // skeleton from any other export (an animation-only Idle.fbx, say)
            // would very likely enumerate FBX objects in a different order and
            // silently mismatch every bone index, even though nothing here
            // would fail loudly. Pre-filling the mesh's own source file is
            // what steers away from that trap; the field is still editable
            // for an object with no mesh of its own (an empty rig setup
            // elsewhere).
            MeshRenderer* renderer = object.getComponent<MeshRenderer>();
            const MeshDesc& desc = renderer ? Assets().meshDesc(renderer->mesh()) : MeshDesc();
            mNewAnimatorSkeletonFile = desc.source == MeshSource::File ? desc.file : std::string();
            // Not OpenPopup() here directly - "AddComponentMenu" is still
            // open around this MenuItem and closes on this same click
            // (MenuItem's default behaviour), and opening a second popup
            // while the first is mid-close on the very same frame is exactly
            // the ordering ImGui's own popup stack does not guarantee. The
            // flag defers the actual OpenPopup() to below, once
            // AddComponentMenu is fully done with for this frame.
            mOpenAddAnimatorPopup = true;
        }
        ImGui::EndPopup();
    }

    if (mOpenAddAnimatorPopup)
    {
        ImGui::OpenPopup("Add Animator");
        mOpenAddAnimatorPopup = false;
    }

    ImGui::SetNextWindowSize(ImVec2(420.0f, 0.0f), ImGuiCond_Appearing);
    if (!ImGui::BeginPopupModal("Add Animator", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
        return;

    ImGui::TextWrapped("Skeleton (.fbx/.b3d/.ms3d/.gltf/.glb or .rskel) - must be the SAME file "
                       "this object's mesh was imported from, not a separate animation-only "
                       "export (its bone order would not match the mesh's own skin indices).");
    ImGui::TextUnformatted(mNewAnimatorSkeletonFile.empty() ? "(none)"
                                                            : mNewAnimatorSkeletonFile.c_str());
    if (ImGui::Button("Browse...##skeleton"))
    {
        const std::string& last = app().settings().lastOpenDirectory;
        mAnimatorSkeletonDialog.Open(ImGuiFileDialog::Mode::OpenFile,
                                     last.empty() ? RADION_ASSET_DIR : last);
        mAnimatorSkeletonDialogPending = true;
    }
    if (mAnimatorSkeletonDialogPending &&
        mAnimatorSkeletonDialog.Render(RADION_ASSET_DIR, RADION_ASSET_DIR, RADION_ASSET_DIR))
    {
        const ImGuiFileDialog::Result result = mAnimatorSkeletonDialog.ConsumeResult();
        mAnimatorSkeletonDialogPending = false;
        if (result.accepted)
        {
            mNewAnimatorSkeletonFile = result.path.string();
            app().settings().lastOpenDirectory = result.path.parent_path().string();
        }
    }

    if (!mNewAnimatorSkeletonFile.empty())
    {
        const std::filesystem::path skeletonPath(mNewAnimatorSkeletonFile);
        const std::string directory = skeletonPath.parent_path().string();
        const std::string skeletonExtension = lowerExtension(mNewAnimatorSkeletonFile);
        const bool alreadyHasClip =
            std::find(mNewAnimatorClipFiles.begin(), mNewAnimatorClipFiles.end(),
                     mNewAnimatorSkeletonFile) != mNewAnimatorClipFiles.end();

        // b3d/ms3d/gltf carry the skeleton AND every animation in the one
        // file (importAnimation() reads clips from it same as
        // importSkeleton() reads bones) - unlike Mixamo's fbx convention
        // below, the clip to add here IS the skeleton file itself, not a
        // sibling.
        if ((skeletonExtension == "b3d" || skeletonExtension == "ms3d" ||
            skeletonExtension == "gltf" || skeletonExtension == "glb") &&
            !alreadyHasClip)
        {
            ImGui::TextDisabled("This format carries its animation in the same file:");
            ImGui::PushID("SkeletonAsClip");
            if (ImGui::SmallButton(ICON_MDI_PLUS))
                mNewAnimatorClipFiles.push_back(mNewAnimatorSkeletonFile);
            ImGui::SameLine();
            ImGui::TextUnformatted(skeletonPath.filename().string().c_str());
            ImGui::PopID();
        }

        // Mixamo-style exports are the other shape: one skeleton+mesh file,
        // one extra .fbx per clip, all sitting next to each other - listing
        // them here beats a "Browse..." round trip per clip for that case.
        std::vector<std::string> suggestions;
        for (const FileSystem::DirEntry& entry :
             FileSystem::getSingleton().listDirectory(directory))
        {
            if (entry.isDirectory)
                continue;
            const std::string extension = lowerExtension(entry.name);
            if (extension != "fbx" && extension != "ranim" && extension != "b3d" &&
                extension != "ms3d" && extension != "gltf" && extension != "glb")
                continue;
            const std::string full = directory + "/" + entry.name;
            if (full == mNewAnimatorSkeletonFile)
                continue;
            bool alreadyAdded = false;
            for (const std::string& clip : mNewAnimatorClipFiles)
                if (clip == full)
                {
                    alreadyAdded = true;
                    break;
                }
            if (!alreadyAdded)
                suggestions.push_back(entry.name);
        }
        if (!suggestions.empty())
        {
            ImGui::TextDisabled("Other files next to the skeleton:");
            for (const std::string& name : suggestions)
            {
                ImGui::PushID(name.c_str());
                if (ImGui::SmallButton(ICON_MDI_PLUS))
                    mNewAnimatorClipFiles.push_back(directory + "/" + name);
                ImGui::SameLine();
                ImGui::TextUnformatted(name.c_str());
                ImGui::PopID();
            }
        }
    }

    ImGui::SeparatorText("Animation Clips");
    ImGui::TextWrapped("Animation clips (.fbx or .ranim) - one file per clip, Mixamo-style "
                       "exports work as-is.");
    int removeIndex = -1;
    for (int i = 0; i < static_cast<int>(mNewAnimatorClipFiles.size()); ++i)
    {
        ImGui::PushID(i);
        if (ImGui::Button(ICON_MDI_CLOSE))
            removeIndex = i;
        ImGui::SameLine();
        ImGui::TextUnformatted(mNewAnimatorClipFiles[static_cast<usize>(i)].c_str());
        ImGui::PopID();
    }
    if (removeIndex >= 0)
        mNewAnimatorClipFiles.erase(mNewAnimatorClipFiles.begin() + removeIndex);
    if (ImGui::Button(ICON_MDI_PLUS " Add Clip..."))
    {
        const std::string& last = app().settings().lastOpenDirectory;
        mAnimatorClipDialog.Open(ImGuiFileDialog::Mode::OpenFile,
                                 last.empty() ? RADION_ASSET_DIR : last);
        mAnimatorClipDialogPending = true;
    }
    if (mAnimatorClipDialogPending &&
        mAnimatorClipDialog.Render(RADION_ASSET_DIR, RADION_ASSET_DIR, RADION_ASSET_DIR))
    {
        const ImGuiFileDialog::Result result = mAnimatorClipDialog.ConsumeResult();
        mAnimatorClipDialogPending = false;
        if (result.accepted)
        {
            mNewAnimatorClipFiles.push_back(result.path.string());
            app().settings().lastOpenDirectory = result.path.parent_path().string();
        }
    }

    ImGui::Separator();
    ImGui::BeginDisabled(mNewAnimatorSkeletonFile.empty());
    if (ImGui::Button("Create"))
    {
        if (createAnimator(object, mNewAnimatorSkeletonFile, mNewAnimatorClipFiles,
                           mNewAnimatorError))
        {
            app().markDirty();
            ImGui::CloseCurrentPopup();
        }
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button("Cancel"))
        ImGui::CloseCurrentPopup();
    if (!mNewAnimatorError.empty())
    {
        ImGui::Spacing();
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.4f, 0.4f, 1.0f));
        ImGui::TextWrapped("%s", mNewAnimatorError.c_str());
        ImGui::PopStyleColor();
    }
    ImGui::EndPopup();
}

void InspectorPanel::drawCameraComponent(Camera& camera)
{
    ImGui::Indent(14.0f);

    bool orthographic = camera.projectionMode() == CameraProjection::Orthographic;
    if (ImGui::Checkbox("Orthographic", &orthographic))
    {
        if (orthographic)
            camera.setOrthographic(camera.orthographicSize(), camera.aspect(), camera.nearPlane(),
                                   camera.farPlane());
        else
            camera.setPerspective(camera.fieldOfView(), camera.aspect(), camera.nearPlane(),
                                  camera.farPlane());
        app().markDirty();
    }

    if (orthographic)
    {
        f32 size = camera.orthographicSize();
        if (ImGui::DragFloat("Size", &size, 0.1f, 0.01f, 10000.0f))
        {
            camera.setOrthographic(size, camera.aspect(), camera.nearPlane(), camera.farPlane());
            app().markDirty();
        }
    }
    else
    {
        f32 fov = camera.fieldOfView();
        if (ImGui::DragFloat("Field of View", &fov, 0.5f, 1.0f, 179.0f, "%.1f°"))
        {
            camera.setPerspective(fov, camera.aspect(), camera.nearPlane(), camera.farPlane());
            app().markDirty();
        }
    }

    f32 nearPlane = camera.nearPlane();
    f32 farPlane = camera.farPlane();
    bool clipChanged = false;
    clipChanged |= ImGui::DragFloat("Near Plane", &nearPlane, 0.01f, 0.001f, farPlane - 0.01f);
    clipChanged |= ImGui::DragFloat("Far Plane", &farPlane, 1.0f, nearPlane + 0.01f, 1000000.0f);
    if (clipChanged)
    {
        if (orthographic)
            camera.setOrthographic(camera.orthographicSize(), camera.aspect(), nearPlane, farPlane);
        else
            camera.setPerspective(camera.fieldOfView(), camera.aspect(), nearPlane, farPlane);
        app().markDirty();
    }

    // Read-only: the viewport/game render target's own dimensions drive this
    // every frame (Camera::setAspect(), ViewportPanel/GamePanel) - a value
    // typed in here would just be overwritten on the next resize.
    ImGui::BeginDisabled();
    f32 aspect = camera.aspect();
    ImGui::DragFloat("Aspect", &aspect);
    ImGui::EndDisabled();

    ImGui::SeparatorText("Recording");
    bool recording = camera.recording();
    if (ImGui::Checkbox("Record To Texture", &recording))
    {
        camera.setRecording(recording);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Render this camera's view into its own texture every frame, at the "
                          "resolution below - a sensor feed, a monitor in the scene, a mirror. "
                          "Costs one full render of the scene per recording camera.");
    if (recording)
    {
        int size[2] = {static_cast<int>(camera.recordWidth()),
                       static_cast<int>(camera.recordHeight())};
        if (ImGui::DragInt2("Record Size", size, 1.0f, 1, 4096))
        {
            camera.setRecordSize(static_cast<u32>(glm::max(size[0], 1)),
                                 static_cast<u32>(glm::max(size[1], 1)));
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Nothing to do with the window: a sensor usually wants 320x240 or "
                              "640x480, and a small target is a small render. The camera's "
                              "aspect follows this, not the game view's.");
        if (camera.recordTexture().valid())
        {
            const u32 nativeId = app().engine().getGPU().nativeTextureId(camera.recordTexture());
            const f32 previewHeight = 160.0f * static_cast<f32>(camera.recordHeight()) /
                                      static_cast<f32>(camera.recordWidth());
            ImGui::Image(static_cast<ImTextureID>(static_cast<uintptr_t>(nativeId)),
                         ImVec2(160.0f, previewHeight), ImVec2(0.0f, 1.0f), ImVec2(1.0f, 0.0f));
        }
        else
            ImGui::TextDisabled("  no frame yet - press Play");
    }

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawLightComponent(Light& light)
{
    ImGui::Indent(14.0f);

    glm::vec3 color = light.color();
    if (ImGui::ColorEdit3("Color", &color.x))
    {
        light.setColor(color);
        app().markDirty();
    }
    f32 intensity = light.intensity();
    if (ImGui::DragFloat("Intensity", &intensity, 0.05f, 0.0f, 10000.0f))
    {
        light.setIntensity(intensity);
        app().markDirty();
    }
    const LightType kind = light.lightType();
    bool systemEnabled = true;
    if (kind == LightType::Directional)
        systemEnabled = app().engine().sunShadows();
    else if (kind == LightType::Point)
        systemEnabled = app().engine().pointShadows();
    else
        systemEnabled = app().engine().spotShadows();

    ImGui::BeginDisabled(!systemEnabled);
    bool castShadows = light.castsShadows();
    if (ImGui::Checkbox("Cast Shadows", &castShadows))
    {
        light.setCastShadows(castShadows);
        app().markDirty();
    }
    ImGui::EndDisabled();
    if (!systemEnabled && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("Shadows for this light type are switched off in Settings > Shadows. "
                          "This light keeps its own setting.");
    ImGui::SameLine();
    bool volumetric = light.volumetric();
    if (ImGui::Checkbox("Volumetric", &volumetric))
    {
        light.setVolumetric(volumetric);
        app().markDirty();
    }

    switch (light.lightType())
    {
    case LightType::Point:
    {
        PointLight& point = static_cast<PointLight&>(light);
        f32 range = point.range();
        if (ImGui::DragFloat("Range", &range, 0.1f, 0.01f, 100000.0f))
        {
            point.setRange(range);
            app().markDirty();
        }
        break;
    }
    case LightType::Spot:
    {
        SpotLight& spot = static_cast<SpotLight&>(light);
        f32 range = spot.range();
        if (ImGui::DragFloat("Range", &range, 0.1f, 0.01f, 100000.0f))
        {
            spot.setRange(range);
            app().markDirty();
        }
        f32 inner = spot.innerAngle();
        f32 outer = spot.outerAngle();
        bool anglesChanged = false;
        anglesChanged |= ImGui::DragFloat("Inner Angle", &inner, 0.5f, 0.0f, outer, "%.1f°");
        anglesChanged |= ImGui::DragFloat("Outer Angle", &outer, 0.5f, inner, 89.0f, "%.1f°");
        if (anglesChanged)
        {
            spot.setAngles(inner, outer);
            app().markDirty();
        }
        break;
    }
    case LightType::Rectangle:
    {
        RectangleLight& rectangle = static_cast<RectangleLight&>(light);
        f32 range = rectangle.range();
        if (ImGui::DragFloat("Range", &range, 0.1f, 0.01f, 100000.0f))
        {
            rectangle.setRange(range);
            app().markDirty();
        }
        f32 width = rectangle.width();
        f32 height = rectangle.height();
        bool sizeChanged = false;
        sizeChanged |= ImGui::DragFloat("Width", &width, 0.05f, 0.01f, 10000.0f);
        sizeChanged |= ImGui::DragFloat("Height", &height, 0.05f, 0.01f, 10000.0f);
        if (sizeChanged)
        {
            rectangle.setSize(width, height);
            app().markDirty();
        }
        break;
    }
    case LightType::Directional:
        break; // color/intensity/shadows above are all a directional light has
    }

    ImGui::Unindent(14.0f);
}

namespace
{
const char* billboardModeName(BillboardMode mode)
{
    switch (mode)
    {
    case BillboardMode::Free:
        return "Free";
    case BillboardMode::Upright:
        return "Upright";
    case BillboardMode::Fixed:
        return "Fixed";
    }
    return "Free";
}

// True if changed.
bool drawBillboardModeCombo(BillboardMode& mode)
{
    bool changed = false;
    if (ImGui::BeginCombo("Mode", billboardModeName(mode)))
    {
        for (BillboardMode candidate :
            {BillboardMode::Free, BillboardMode::Upright, BillboardMode::Fixed})
        {
            const bool selected = candidate == mode;
            if (ImGui::Selectable(billboardModeName(candidate), selected))
            {
                mode = candidate;
                changed = true;
            }
            if (selected)
                ImGui::SetItemDefaultFocus();
        }
        ImGui::EndCombo();
    }
    return changed;
}

const char* billboardBlendName(BatchRenderer::BlendMode mode)
{
    switch (mode)
    {
    case BatchRenderer::BlendMode::Alpha:
        return "Alpha";
    case BatchRenderer::BlendMode::Additive:
        return "Additive";
    case BatchRenderer::BlendMode::Multiplied:
        return "Multiplied";
    case BatchRenderer::BlendMode::AddColors:
        return "Add Colors";
    case BatchRenderer::BlendMode::SubtractColors:
        return "Subtract Colors";
    }
    return "Alpha";
}

// True if changed.
bool drawBillboardBlendCombo(BatchRenderer::BlendMode& mode)
{
    bool changed = false;
    if (ImGui::BeginCombo("Blend", billboardBlendName(mode)))
    {
        for (BatchRenderer::BlendMode candidate :
            {BatchRenderer::BlendMode::Alpha, BatchRenderer::BlendMode::Additive,
             BatchRenderer::BlendMode::Multiplied, BatchRenderer::BlendMode::AddColors,
             BatchRenderer::BlendMode::SubtractColors})
        {
            const bool selected = candidate == mode;
            if (ImGui::Selectable(billboardBlendName(candidate), selected))
            {
                mode = candidate;
                changed = true;
            }
            if (selected)
                ImGui::SetItemDefaultFocus();
        }
        ImGui::EndCombo();
    }
    return changed;
}
} // namespace

void InspectorPanel::drawText3DComponent(Text3D& text)
{
    ImGui::Indent(14.0f);

    char buffer[512];
    std::strncpy(buffer, text.text().c_str(), sizeof(buffer) - 1);
    buffer[sizeof(buffer) - 1] = '\0';
    if (ImGui::InputTextMultiline("Text", buffer, sizeof(buffer), ImVec2(-FLT_MIN, 60.0f)))
    {
        text.setText(buffer);
        app().markDirty();
    }

    f32 characterSize = text.characterSize();
    if (ImGui::DragFloat("Character Size", &characterSize, 0.01f, 0.001f, 1000.0f))
    {
        text.setCharacterSize(characterSize);
        app().markDirty();
    }
    f32 spacing = text.spacing();
    if (ImGui::DragFloat("Spacing", &spacing, 0.01f, 0.0f, 10.0f))
    {
        text.setSpacing(spacing);
        app().markDirty();
    }

    float colorValues[4] = {text.color().red(), text.color().green(), text.color().blue(),
                            text.color().alpha()};
    if (ImGui::ColorEdit4("Color", colorValues))
    {
        text.setColor(
            Color::fromRGBFloat(colorValues[0], colorValues[1], colorValues[2], colorValues[3]));
        app().markDirty();
    }

    BillboardMode mode = text.mode();
    if (drawBillboardModeCombo(mode))
    {
        text.setMode(mode);
        app().markDirty();
    }

    static const char* kAlignNames[] = {"Left", "Center", "Right"};
    int alignIndex = static_cast<int>(text.alignment());
    if (ImGui::Combo("Alignment", &alignIndex, kAlignNames, IM_ARRAYSIZE(kAlignNames)))
    {
        text.setAlignment(static_cast<TextAlign>(alignIndex));
        app().markDirty();
    }

    bool additive = text.additive();
    if (ImGui::Checkbox("Additive", &additive))
    {
        text.setAdditive(additive);
        app().markDirty();
    }
    ImGui::SameLine();
    bool depthTest = text.depthTest();
    if (ImGui::Checkbox("Depth Test", &depthTest))
    {
        text.setDepthTest(depthTest);
        app().markDirty();
    }

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawBillboardComponent(Billboard& billboard)
{
    ImGui::Indent(14.0f);

    glm::vec2 size = billboard.size();
    if (ImGui::DragFloat2("Size", &size.x, 0.01f, 0.001f, 10000.0f))
    {
        billboard.setSize(size);
        app().markDirty();
    }

    float colorValues[4] = {billboard.color().red(), billboard.color().green(),
                            billboard.color().blue(), billboard.color().alpha()};
    if (ImGui::ColorEdit4("Color", colorValues))
    {
        billboard.setColor(Color::fromRGBFloat(colorValues[0], colorValues[1], colorValues[2],
                                               colorValues[3]));
        app().markDirty();
    }

    BillboardMode mode = billboard.mode();
    if (drawBillboardModeCombo(mode))
    {
        billboard.setMode(mode);
        app().markDirty();
    }

    ImGui::TextUnformatted("Texture");
    ImGui::SameLine();
    ImGui::Button(billboard.texture().valid() ? "(assigned)" : "(drop image asset here)",
                 ImVec2(-FLT_MIN, 0.0f));
    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
        {
            const std::string path(static_cast<const char*>(payload->Data), payload->DataSize);
            billboard.setTextureFile(path);
            app().markDirty();
        }
        ImGui::EndDragDropTarget();
    }

    BatchRenderer::BlendMode blend = billboard.blendMode();
    if (drawBillboardBlendCombo(blend))
    {
        billboard.setBlendMode(blend);
        app().markDirty();
    }
    bool depthTest = billboard.depthTest();
    if (ImGui::Checkbox("Depth Test", &depthTest))
    {
        billboard.setDepthTest(depthTest);
        app().markDirty();
    }

    bool animated = billboard.animated();
    ImGui::SeparatorText(animated ? "Animated Atlas" : "Atlas Cell");
    int cols = static_cast<int>(billboard.atlasCols());
    int rows = static_cast<int>(billboard.atlasRows());
    bool atlasChanged = false;
    atlasChanged |= ImGui::DragInt("Columns", &cols, 0.1f, 1, 64);
    atlasChanged |= ImGui::DragInt("Rows", &rows, 0.1f, 1, 64);
    if (animated)
    {
        f32 fps = billboard.atlasFps();
        if (ImGui::DragFloat("FPS", &fps, 0.1f, 0.1f, 240.0f))
        {
            billboard.setAnimatedAtlas(static_cast<u32>(cols), static_cast<u32>(rows), fps);
            app().markDirty();
        }
        else if (atlasChanged)
        {
            billboard.setAnimatedAtlas(static_cast<u32>(cols), static_cast<u32>(rows),
                                       billboard.atlasFps());
            app().markDirty();
        }
        if (ImGui::Button("Use Fixed Cell Instead"))
        {
            billboard.setAtlasCell(static_cast<u32>(cols), static_cast<u32>(rows), 0, 0);
            app().markDirty();
        }
    }
    else
    {
        static int cellCol = 0;
        static int cellRow = 0;
        atlasChanged |= ImGui::DragInt("Cell Column", &cellCol, 0.1f, 0, 63);
        atlasChanged |= ImGui::DragInt("Cell Row", &cellRow, 0.1f, 0, 63);
        if (atlasChanged)
        {
            billboard.setAtlasCell(static_cast<u32>(cols), static_cast<u32>(rows),
                                   static_cast<u32>(cellCol), static_cast<u32>(cellRow));
            app().markDirty();
        }
        if (ImGui::Button("Animate This Atlas"))
        {
            billboard.setAnimatedAtlas(static_cast<u32>(cols), static_cast<u32>(rows), 12.0f);
            app().markDirty();
        }
    }

    ImGui::Unindent(14.0f);
}

namespace
{
bool containsCaseInsensitive(const std::string& haystack, const char* needle)
{
    if (needle[0] == '\0')
        return true;
    std::string lowered = haystack;
    for (char& c : lowered)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    std::string loweredNeedle(needle);
    for (char& c : loweredNeedle)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return lowered.find(loweredNeedle) != std::string::npos;
}

// The Select Bone popup's body. Filter empty: the skeleton's real hierarchy,
// every branch open (a rig is picked from by reading it top to bottom, so
// collapsed-by-default just adds clicks). Filter set: a flat list of the
// matches - grafting matched nodes onto partial trees reads worse than a
// plain list once the tree is mostly filtered away.
void drawBoneTree(const Skeleton& skeleton, s32 parent, s32 currentBone, const char* filter,
                  bool& picked, s32& pickedBone)
{
    if (filter[0] != '\0')
    {
        if (parent != -1)
            return;
        for (u32 i = 0; i < skeleton.boneCount(); ++i)
        {
            if (!containsCaseInsensitive(skeleton.bone(i).name, filter))
                continue;
            ImGui::PushID(static_cast<int>(i));
            if (ImGui::Selectable(skeleton.bone(i).name.c_str(),
                                  currentBone == static_cast<s32>(i)))
            {
                picked = true;
                pickedBone = static_cast<s32>(i);
            }
            ImGui::PopID();
        }
        return;
    }

    for (u32 i = 0; i < skeleton.boneCount(); ++i)
    {
        if (skeleton.bone(i).parent != parent)
            continue;

        bool hasChildren = false;
        for (u32 j = 0; j < skeleton.boneCount() && !hasChildren; ++j)
            hasChildren = skeleton.bone(j).parent == static_cast<s32>(i);

        ImGuiTreeNodeFlags flags = ImGuiTreeNodeFlags_OpenOnArrow |
                                   ImGuiTreeNodeFlags_SpanAvailWidth |
                                   ImGuiTreeNodeFlags_DefaultOpen;
        if (!hasChildren)
            flags |= ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_NoTreePushOnOpen;
        if (currentBone == static_cast<s32>(i))
            flags |= ImGuiTreeNodeFlags_Selected;

        ImGui::PushID(static_cast<int>(i));
        const bool open = ImGui::TreeNodeEx(skeleton.bone(i).name.c_str(), flags);
        if (ImGui::IsItemClicked(ImGuiMouseButton_Left) && !ImGui::IsItemToggledOpen())
        {
            picked = true;
            pickedBone = static_cast<s32>(i);
        }
        if (open && hasChildren)
        {
            drawBoneTree(skeleton, static_cast<s32>(i), currentBone, filter, picked, pickedBone);
            ImGui::TreePop();
        }
        ImGui::PopID();
    }
}
} // namespace

void InspectorPanel::drawBoneAttachmentComponent(BoneAttachment& attachment)
{
    ImGui::Indent(14.0f);

    Animator* animator = attachment.animator();
    GameObject* animatorOwner = animator ? animator->owner() : nullptr;
    ImGui::TextUnformatted("Skeleton");
    ImGui::SameLine();
    bool clearedSkeleton = false;
    GameObject* offered = drawObjectReferenceSlot("Skeleton", &attachment, animatorOwner,
                                                  "(drag or pick an Animator object)",
                                                  clearedSkeleton);
    if (offered)
    {
        if (Animator* offeredAnimator = offered->getComponent<Animator>())
        {
            app().recordUndo();
            attachment.bind(offeredAnimator,
                           attachment.boneIndex() >= 0 ? attachment.boneIndex() : 0);
            app().markDirty();
        }
        else
            Log::warning("InspectorPanel: '%s' has no Animator component",
                        offered->name().c_str());
    }
    if (clearedSkeleton)
    {
        app().recordUndo();
        attachment.unbind();
        app().markDirty();
        ImGui::Unindent(14.0f);
        return;
    }

    if (!animator || !animator->skeleton())
    {
        ImGui::Unindent(14.0f);
        return;
    }

    const Skeleton* skeleton = animator->skeleton();
    const s32 currentBone = attachment.boneIndex();
    const std::string currentName =
        currentBone >= 0 && static_cast<u32>(currentBone) < skeleton->boneCount()
            ? skeleton->bone(static_cast<u32>(currentBone)).name
            : std::string("(none)");
    ImGui::TextUnformatted("Bone");
    ImGui::SameLine();
    if (ImGui::Button((currentName + "##select_bone").c_str(), ImVec2(-FLT_MIN, 0.0f)))
    {
        mBoneFilter[0] = '\0';
        ImGui::OpenPopup("Select Bone");
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Opens the skeleton's joint tree to pick the bone this object rides.");

    ImGui::SetNextWindowSize(ImVec2(340.0f, 420.0f), ImGuiCond_Appearing);
    if (ImGui::BeginPopup("Select Bone"))
    {
        ImGui::SetNextItemWidth(-FLT_MIN);
        if (ImGui::IsWindowAppearing())
            ImGui::SetKeyboardFocusHere();
        ImGui::InputTextWithHint("##bone_filter", ICON_MDI_MAGNIFY " Filter", mBoneFilter,
                                 sizeof(mBoneFilter));
        ImGui::Separator();
        ImGui::BeginChild("##bone_tree", ImVec2(0.0f, 0.0f), false,
                          ImGuiWindowFlags_HorizontalScrollbar);
        bool picked = false;
        s32 pickedBone = -1;
        drawBoneTree(*skeleton, -1, currentBone, mBoneFilter, picked, pickedBone);
        ImGui::EndChild();
        if (picked)
        {
            attachment.bind(animator, pickedBone);
            app().markDirty();
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawThirdPersonComponent(GameObject&, ThirdPerson& camera)
{
    ImGui::Indent(14.0f);

    bool clearedTarget = false;
    GameObject* offered = drawObjectReferenceSlot("Target", &camera, camera.target(),
                                                  "(drag or pick the player)", clearedTarget);
    if (offered)
    {
        app().recordUndo();
        camera.setTarget(offered);
        camera.snap();
        app().markDirty();
    }
    if (clearedTarget)
    {
        app().recordUndo();
        camera.setTarget(nullptr);
        app().markDirty();
    }

    f32 distance = camera.distance();
    if (ImGui::DragFloat("Distance", &distance, 0.05f, 0.01f, 1000.0f))
    {
        camera.setDistance(distance);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How far behind the target the camera sits.");

    f32 heightOffset = camera.heightOffset();
    if (ImGui::DragFloat("Height Offset", &heightOffset, 0.05f, -100.0f, 100.0f))
    {
        camera.setHeightOffset(heightOffset);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Raises the point the camera aims at above the target's origin - aim at "
                         "the chest, not the feet.");

    f32 shoulderOffset = camera.shoulderOffset();
    if (ImGui::DragFloat("Shoulder Offset", &shoulderOffset, 0.02f, -10.0f, 10.0f))
    {
        camera.setShoulderOffset(shoulderOffset);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Sideways offset along the camera's right axis. 0 is centred; positive "
                         "moves the camera to the character's right.");

    f32 smoothTime = camera.smoothTime();
    if (ImGui::DragFloat("Smooth Time", &smoothTime, 0.01f, 0.01f, 2.0f, "%.2f s"))
    {
        camera.setSmoothTime(smoothTime);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Spring time constant. Small values weld the camera to the character; "
                         "large values let it trail and settle. Position only - the aim never "
                         "lags.");

    f32 yaw = camera.yaw();
    f32 pitch = camera.pitch();
    bool yawPitchChanged = false;
    yawPitchChanged |= ImGui::DragFloat("Yaw", &yaw, 0.5f, -100000.0f, 100000.0f, "%.1f°");
    yawPitchChanged |= ImGui::DragFloat("Pitch", &pitch, 0.5f, -89.0f, 89.0f, "%.1f°");
    if (yawPitchChanged)
    {
        camera.setYawPitch(yaw, pitch);
        app().markDirty();
    }

    f32 minPitch = camera.minPitch();
    f32 maxPitch = camera.maxPitch();
    bool limitsChanged = false;
    limitsChanged |= ImGui::DragFloat("Min Pitch", &minPitch, 0.5f, -89.0f, 89.0f, "%.1f°");
    limitsChanged |= ImGui::DragFloat("Max Pitch", &maxPitch, 0.5f, -89.0f, 89.0f, "%.1f°");
    if (limitsChanged)
    {
        camera.setPitchLimits(minPitch, maxPitch);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How far the mouse can push the camera down and up. A third-person "
                         "camera wants an asymmetric range, unlike FreeFly's single limit.");

    f32 lookSpeed = camera.lookSpeed();
    if (ImGui::DragFloat("Look Speed", &lookSpeed, 0.01f, 0.001f, 5.0f, "%.3f °/px"))
    {
        camera.setLookSpeed(lookSpeed);
        app().markDirty();
    }

    bool invertY = camera.invertY();
    if (ImGui::Checkbox("Invert Y", &invertY))
    {
        camera.setInvertY(invertY);
        app().markDirty();
    }

    if (ImGui::Button("Snap To Target"))
        camera.snap();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Jump to the orbit point and clear the spring velocity. What a teleport "
                         "or a respawn has to call so the camera does not fly across the level.");

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawSelfDestroyComponent(GameObject&, SelfDestroy& selfDestroy)
{
    ImGui::Indent(14.0f);

    f32 lifetime = selfDestroy.lifetime();
    if (ImGui::DragFloat("Lifetime", &lifetime, 0.05f, 0.0f, 1000.0f, "%.2f s"))
    {
        selfDestroy.setLifetime(lifetime);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Seconds before this object disposes itself. 0 or below disposes on "
                         "the next update.");

    const f32 total = glm::max(selfDestroy.lifetime(), 0.0001f);
    const f32 fraction = glm::clamp(selfDestroy.elapsed() / total, 0.0f, 1.0f);
    char overlay[64];
    std::snprintf(overlay, sizeof(overlay), "%.2f / %.2f s", selfDestroy.elapsed(),
                 selfDestroy.lifetime());
    ImGui::ProgressBar(fraction, ImVec2(-FLT_MIN, 0.0f), overlay);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Time elapsed against the lifetime, live while the editor runs.");

    if (ImGui::Button("Restart"))
        selfDestroy.restart();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Zero the countdown and re-arm the dispose.");

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawAudioPlayerComponent(AudioPlayer& player)
{
    ImGui::Indent(14.0f);

    char sourceBuffer[256];
    std::strncpy(sourceBuffer, player.source().c_str(), sizeof(sourceBuffer) - 1);
    sourceBuffer[sizeof(sourceBuffer) - 1] = '\0';
    if (ImGui::InputText("Source", sourceBuffer, sizeof(sourceBuffer)))
    {
        player.setSource(sourceBuffer);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Path to the sound file, resolved through the project's search paths - "
                          "drop an audio asset here instead of typing it.");
    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
        {
            const std::string path(static_cast<const char*>(payload->Data), payload->DataSize);
            player.setSource(path);
            app().markDirty();
        }
        ImGui::EndDragDropTarget();
    }

    bool music = player.music();
    if (ImGui::Checkbox("Music", &music))
    {
        player.setMusic(music);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Music streams from one voice at a time and ignores Pan; off, this "
                          "decodes up front as a sound effect and overlaps freely with others.");

    bool autoplay = player.autoplay();
    if (ImGui::Checkbox("Autoplay", &autoplay))
    {
        player.setAutoplay(autoplay);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Start playing as soon as this object's Start runs.");

    bool loop = player.loop();
    if (ImGui::Checkbox("Loop", &loop))
    {
        player.setLoop(loop);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Restart from the beginning every time playback reaches the end.");

    f32 volume = player.volume();
    if (ImGui::DragFloat("Volume", &volume, 0.01f, 0.0f, 4.0f, "%.2f"))
    {
        player.setVolume(volume);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Playback gain - 1 is unity, up to 4x boost. Applies live to a voice "
                          "already playing.");

    f32 pitch = player.pitch();
    if (ImGui::DragFloat("Pitch", &pitch, 0.01f, 0.01f, 4.0f, "%.2f"))
    {
        player.setPitch(pitch);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Playback speed and pitch multiplier - 1 is unmodified.");

    f32 pan = player.pan();
    if (ImGui::DragFloat("Pan", &pan, 0.01f, -1.0f, 1.0f, "%.2f"))
    {
        player.setPan(pan);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Left/right balance for a non-spatial sound effect - ignored by Music "
                          "and overridden by Spatial.");

    bool spatial = player.spatial();
    if (ImGui::Checkbox("Spatial", &spatial))
    {
        player.setSpatial(spatial);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Follow this object's world position every frame and attenuate against "
                          "the listener the Scene sets from the active camera.");

    ImGui::BeginDisabled(!spatial);
    f32 minDistance = player.minDistance();
    if (ImGui::DragFloat("Min Distance", &minDistance, 0.1f, 0.0f, 1000000.0f, "%.2f"))
    {
        player.setMinDistance(minDistance);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Below this distance from the listener, a spatial voice is at full "
                          "volume.");

    f32 maxDistance = player.maxDistance();
    if (ImGui::DragFloat("Max Distance", &maxDistance, 0.1f, 0.0f, 1000000.0f, "%.2f"))
    {
        player.setMaxDistance(maxDistance);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Past this distance from the listener, a spatial voice is silent.");

    f32 rolloff = player.rolloff();
    if (ImGui::DragFloat("Rolloff", &rolloff, 0.1f, 0.0f, 100.0f, "%.2f"))
    {
        player.setRolloff(rolloff);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Shapes the attenuation curve between Min and Max Distance - higher "
                          "falls off faster.");
    ImGui::EndDisabled();

    ImGui::SeparatorText("Playback");
    if (ImGui::Button("Play"))
        player.play();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Load the source if needed and start (or restart) playback.");
    ImGui::SameLine();
    if (ImGui::Button("Stop"))
        player.stop();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Stop playback and release the voice.");
    ImGui::SameLine();
    if (ImGui::Button("Pause"))
        player.pause();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Pause the voice in place, if one is playing.");
    ImGui::SameLine();
    if (ImGui::Button("Resume"))
        player.resume();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Resume a paused voice.");
    ImGui::SameLine();
    ImGui::TextDisabled("%s", player.playing() ? "Playing" : "Stopped");

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawColliderComponent(GameObject& object, Collider& collider)
{
    ImGui::Indent(14.0f);

    static const char* kShapeNames[] = {"Sphere", "Box", "Capsule", "Mesh"};
    int shapeIndex = static_cast<int>(collider.shape());
    if (ImGui::Combo("Shape", &shapeIndex, kShapeNames, IM_ARRAYSIZE(kShapeNames)))
    {
        switch (static_cast<ColliderShape>(shapeIndex))
        {
        case ColliderShape::Sphere: collider.setSphere(collider.radius()); break;
        case ColliderShape::Box: collider.setBox(collider.halfExtents()); break;
        case ColliderShape::Capsule: collider.setCapsule(collider.radius(), collider.height()); break;
        case ColliderShape::Mesh: collider.rebuildMeshFromRenderer(); break;
        }
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("The volume this collider tests with. Mesh bakes the sibling "
                         "MeshRenderer's geometry, at its current transform, into an octree "
                         "the Collider owns - the object must be Static, since nothing re-bakes "
                         "it if the object moves afterwards.");

    switch (collider.shape())
    {
    case ColliderShape::Sphere:
    {
        f32 radius = collider.radius();
        if (ImGui::DragFloat("Radius", &radius, 0.02f, 0.001f, 1000.0f, "%.3f"))
        {
            collider.setSphere(glm::max(radius, 0.001f));
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Sphere radius, in local units before the object's own scale.");
        break;
    }
    case ColliderShape::Box:
    {
        glm::vec3 halfExtents = collider.halfExtents();
        if (ImGui::DragFloat3("Half Extents", &halfExtents.x, 0.02f, 0.001f, 1000.0f, "%.3f"))
        {
            collider.setBox(glm::max(halfExtents, glm::vec3(0.001f)));
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Half the box's size on each axis, before the object's own scale.");
        break;
    }
    case ColliderShape::Capsule:
    {
        f32 radius = collider.radius();
        f32 height = collider.height();
        bool changed = ImGui::DragFloat("Radius", &radius, 0.02f, 0.001f, 1000.0f, "%.3f");
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Radius of the round cross-section and its two end caps.");
        changed |= ImGui::DragFloat("Height", &height, 0.02f, 0.001f, 1000.0f, "%.3f");
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Total height cap to cap. The straight segment between the caps "
                             "is height - 2*radius, clamped to zero.");
        if (changed)
        {
            collider.setCapsule(glm::max(radius, 0.001f), glm::max(height, 0.001f));
            app().markDirty();
        }
        break;
    }
    case ColliderShape::Mesh:
        if (!object.isStatic())
        {
            ImGui::TextDisabled("Mesh collider needs this object to be Static - it bakes once "
                               "and never re-bakes as the object moves.");
            if (ImGui::Button("Mark Static"))
            {
                object.setStatic(true);
                app().scene().rebuildStaticIndex();
                app().scene().rebuildDynamicIndex();
                collider.rebuildMeshFromRenderer();
                app().markDirty();
            }
        }
        else
        {
            if (collider.mesh())
                ImGui::TextDisabled("Mesh collider - %zu triangles baked from the MeshRenderer.",
                                   collider.mesh()->triangleCount());
            else
                ImGui::TextDisabled("Mesh collider - no MeshRenderer with geometry on this object.");
            if (ImGui::Button("Rebuild From MeshRenderer"))
            {
                collider.rebuildMeshFromRenderer();
                app().markDirty();
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Re-bakes the octree from the sibling MeshRenderer's current "
                                 "mesh and the object's current transform.");
        }
        break;
    }

    u32 type = collider.type();
    if (ImGui::InputScalar("Type", ImGuiDataType_U32, &type))
    {
        collider.setType(type);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Collision type id. Two types only interact once "
                         "Scene::collisions().enable(typeA, typeB, response) pairs them.");

    static const char* kResponseNames[] = {"None", "Stop", "Slide", "SlideXZ"};
    int responseIndex = static_cast<int>(collider.response());
    if (ImGui::Combo("Response", &responseIndex, kResponseNames, IM_ARRAYSIZE(kResponseNames)))
    {
        collider.setResponse(static_cast<CollisionResponse>(responseIndex));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How CollisionWorld::moveSphere() resolves a paired mover against this "
                         "collider - Stop rejects the whole step, Slide/SlideXZ deflect along "
                         "the surface, None reports the contact without moving anything.");

    const glm::mat4& transform = object.globalTransform();
    const Color outlineColor = Color::Cyan;
    switch (collider.shape())
    {
    case ColliderShape::Sphere:
        Physics::SphereShape(collider.radius()).debugDraw(transform, outlineColor);
        break;
    case ColliderShape::Box:
        Physics::BoxShape(collider.halfExtents()).debugDraw(transform, outlineColor);
        break;
    case ColliderShape::Capsule:
        Physics::CapsuleShape(collider.radius(), collider.capsuleSegmentHalfHeight())
            .debugDraw(transform, outlineColor);
        break;
    case ColliderShape::Mesh:
        if (collider.mesh())
            DebugDraw().box(collider.worldBounds(), outlineColor);
        break;
    }

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawBoxColliderComponent(BoxCollider& collider)
{
    ImGui::Indent(14.0f);

    glm::vec3 center = collider.center();
    if (ImGui::DragFloat3("Center", &center.x, 0.02f, -1000.0f, 1000.0f, "%.3f"))
    {
        collider.setCenter(center);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Offset of the box from this object's origin, before its own scale.");

    glm::vec3 size = collider.size();
    if (ImGui::DragFloat3("Size", &size.x, 0.02f, 0.001f, 1000.0f, "%.3f"))
    {
        collider.setSize(glm::max(size, glm::vec3(0.001f)));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Whole edge length on each axis - Unity's convention, not the half "
                         "extent the BoxShape underneath is actually built with.");

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawSphereColliderComponent(SphereCollider& collider)
{
    ImGui::Indent(14.0f);

    glm::vec3 center = collider.center();
    if (ImGui::DragFloat3("Center", &center.x, 0.02f, -1000.0f, 1000.0f, "%.3f"))
    {
        collider.setCenter(center);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Offset of the sphere from this object's origin, before its own scale.");

    f32 radius = collider.radius();
    if (ImGui::DragFloat("Radius", &radius, 0.02f, 0.001f, 1000.0f, "%.3f"))
    {
        collider.setRadius(glm::max(radius, 0.001f));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Sphere radius, in local units before this object's own scale.");

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawCapsuleColliderComponent(CapsuleCollider& collider)
{
    ImGui::Indent(14.0f);

    glm::vec3 center = collider.center();
    if (ImGui::DragFloat3("Center", &center.x, 0.02f, -1000.0f, 1000.0f, "%.3f"))
    {
        collider.setCenter(center);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Offset of the capsule from this object's origin, before its own scale.");

    f32 radius = collider.radius();
    f32 height = collider.height();
    bool changed = ImGui::DragFloat("Radius", &radius, 0.02f, 0.001f, 1000.0f, "%.3f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Radius of the round cross-section and its two end caps.");
    changed |= ImGui::DragFloat("Height", &height, 0.02f, 0.001f, 1000.0f, "%.3f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Total height cap to cap. The straight segment between the caps is "
                         "height - 2*radius, clamped to zero.");
    if (changed)
    {
        collider.setRadius(glm::max(radius, 0.001f));
        collider.setHeight(glm::max(height, 0.001f));
        app().markDirty();
    }

    static const char* kDirectionNames[] = {"X", "Y", "Z"};
    int directionIndex = static_cast<int>(collider.direction());
    if (ImGui::Combo("Direction", &directionIndex, kDirectionNames, IM_ARRAYSIZE(kDirectionNames)))
    {
        collider.setDirection(static_cast<CapsuleColliderDirection>(directionIndex));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Local axis the capsule stands along - a fixed axis, not a free "
                         "orientation, the same restriction Unity's own component has.");

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawPlaneColliderComponent(GameObject& object, PlaneCollider& collider)
{
    ImGui::Indent(14.0f);

    glm::vec3 center = collider.center();
    if (ImGui::DragFloat3("Center", &center.x, 0.02f, -1000.0f, 1000.0f, "%.3f"))
    {
        collider.setCenter(center);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Point the infinite plane passes through, before this object's own "
                         "scale.");

    glm::vec3 normal = collider.normal();
    if (ImGui::DragFloat3("Normal", &normal.x, 0.01f, -1.0f, 1.0f, "%.3f"))
    {
        collider.setNormal(normal);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Plane normal, before this object's own rotation. Normalized when the "
                         "shape is built.");

    Physics::RigidBody* body = object.getComponent<Physics::RigidBody>();
    if (body && body->isDynamic())
    {
        ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f),
                           "A plane has no volume or inertia - it cannot be a Dynamic body's "
                           "shape. This shape is dropped: the object still falls, but has no "
                           "collision, until the body is Static or Kinematic.");
        if (ImGui::Button("Make Body Static"))
        {
            body->setBodyType(Physics::BodyType::Static);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("A plane can only ever be static geometry - there is no convex "
                              "equivalent the way MeshCollider has.");
    }

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawMeshColliderComponent(GameObject& object, MeshCollider& collider)
{
    ImGui::Indent(14.0f);

    bool convex = collider.convex();
    if (ImGui::Checkbox("Convex", &convex))
    {
        collider.setConvex(convex);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Off builds a concave TrimeshShape, valid only on a static body. On "
                         "builds a ConvexHullShape through ConvexHullComputer, which works on a "
                         "dynamic body exactly as this checkbox promises.");

    Physics::RigidBody* body = object.getComponent<Physics::RigidBody>();
    if (!convex && body && body->isDynamic())
    {
        ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f),
                           "A concave mesh has no single inertia tensor - this shape is dropped: "
                           "the object still falls, but has no collision, until it is convex or "
                           "the body is Static/Kinematic.");
        if (ImGui::Button("Turn Convex On"))
        {
            collider.setConvex(true);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Rebuilds this collider as a ConvexHullShape - the mesh's outer "
                              "hull, concave bites filled in.");
        ImGui::SameLine();
        if (ImGui::Button("Make Body Static"))
        {
            body->setBodyType(Physics::BodyType::Static);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Keeps the exact concave mesh, at the cost of the object never "
                              "moving under simulation.");
    }

    if (collider.shape())
        ImGui::TextDisabled("%u triangles baked from the sibling MeshRenderer.",
                            collider.triangleCount());
    else
        ImGui::TextDisabled("No sibling MeshRenderer with geometry to build from.");

    if (ImGui::Button("Rebuild From MeshRenderer"))
    {
        collider.rebuild();
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Re-reads the sibling MeshRenderer's current mesh asset and rebuilds "
                         "the shape - never baked to world space, unlike Collider's own Mesh "
                         "shape, since a compound child is placed by the body's transform every "
                         "step.");

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawRigidBodyComponent(GameObject& object, Physics::RigidBody& body)
{
    ImGui::Indent(14.0f);

    static const char* kBodyTypeNames[] = {"Static", "Dynamic", "Kinematic"};
    int bodyTypeIndex = static_cast<int>(body.bodyType());
    if (ImGui::Combo("Body Type", &bodyTypeIndex, kBodyTypeNames, IM_ARRAYSIZE(kBodyTypeNames)))
    {
        body.setBodyType(static_cast<Physics::BodyType>(bodyTypeIndex));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Static never moves. Dynamic is integrated from forces and falls under "
                         "gravity. Kinematic is driven by this object's own transform and pushes "
                         "anything resting on it without ever being pushed back.");

    // The shape is authored with collider components, never here: setSphere()/
    // setBox()/setCapsule() stay on RigidBody for code that builds a body
    // outright (tests, physics_lab, script bindings), but an editable field
    // for them would be a second way to say the same thing, and the two
    // disagree the moment a collider is added.
    const usize colliderCount = object.componentCount<BoxCollider>() +
                                object.componentCount<SphereCollider>() +
                                object.componentCount<CapsuleCollider>() +
                                object.componentCount<PlaneCollider>() +
                                object.componentCount<MeshCollider>();
    if (colliderCount > 0)
    {
        ImGui::TextDisabled(ICON_MDI_CUBE_OUTLINE " Shape from %zu collider component%s",
                            colliderCount, colliderCount == 1 ? "" : "s");
        if (!body.shape() && body.isDynamic())
            ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f),
                               "No shape installed: a concave collider was rejected for a Dynamic "
                               "body. This object falls with no collision - see the Plane/Mesh "
                               "Collider section below to fix it.");
    }
    else
    {
        ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f),
                           "No shape: add a Box/Sphere/Capsule/Plane/Mesh Collider component.");
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("A body with no shape is simulated but collides with nothing - a "
                              "Dynamic one falls straight through the world.");
    }
    f32 mass = body.mass();
    if (ImGui::DragFloat("Mass", &mass, 0.05f, 0.001f, 100000.0f, "%.3f"))
    {
        body.setMass(glm::max(mass, 0.001f));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Only used while Dynamic - Static and Kinematic are infinite mass "
                         "regardless of this value.");

    f32 friction = body.friction();
    if (ImGui::DragFloat("Friction", &friction, 0.01f, 0.0f, 10.0f, "%.3f"))
    {
        body.setFriction(glm::max(friction, 0.0f));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Coulomb friction coefficient against whatever this body contacts.");

    f32 restitution = body.restitution();
    if (ImGui::DragFloat("Restitution", &restitution, 0.01f, 0.0f, 1.0f, "%.3f"))
    {
        body.setRestitution(glm::clamp(restitution, 0.0f, 1.0f));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Bounciness of a contact - 0 absorbs all of the closing velocity, 1 "
                         "reflects it back unchanged.");

    f32 linearDamping = body.linearDamping();
    f32 angularDamping = body.angularDamping();
    bool dampingChanged = ImGui::DragFloat("Linear Damping", &linearDamping, 0.001f, 0.0f, 1.0f,
                                          "%.4f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Fraction of linear velocity kept per second, applied as "
                         "pow(damping, dt) - 1 is no damping at all, and low values brake the "
                         "body hard. A vehicle chassis wants this near 1.");
    dampingChanged |= ImGui::DragFloat("Angular Damping", &angularDamping, 0.001f, 0.0f, 1.0f,
                                      "%.4f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("The same retention for angular velocity. Too low and a chassis fights "
                         "every turn; too high and it never stops wobbling.");
    if (dampingChanged)
    {
        app().recordUndo();
        body.setDamping(glm::clamp(linearDamping, 0.0f, 1.0f),
                        glm::clamp(angularDamping, 0.0f, 1.0f));
        app().markDirty();
    }

    bool canSleep = body.canSleep();
    if (ImGui::Checkbox("Can Sleep", &canSleep))
    {
        app().recordUndo();
        body.setCanSleep(canSleep);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("A settled body stops being stepped by the solver until something wakes "
                         "it. Turn this off for anything driven from outside the solver - a "
                         "vehicle chassis, a motorcycle's lean controller - or it falls asleep "
                         "under its own wheels and jitters awake again.");

    u32 collisionGroup = body.collisionGroup();
    if (ImGui::InputScalar("Collision Group", ImGuiDataType_U32, &collisionGroup, nullptr,
                           nullptr, "%08X", ImGuiInputTextFlags_CharsHexadecimal))
    {
        body.setCollisionGroup(collisionGroup);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Bitmask identifying which group(s) this body belongs to.");

    u32 collisionMask = body.collisionMask();
    if (ImGui::InputScalar("Collision Mask", ImGuiDataType_U32, &collisionMask, nullptr,
                           nullptr, "%08X", ImGuiInputTextFlags_CharsHexadecimal))
    {
        body.setCollisionMask(collisionMask);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Bitmask of the group(s) this body is allowed to collide with.");

    bool enabled = body.enabled();
    if (ImGui::Checkbox("Enabled", &enabled))
    {
        body.setEnabled(enabled);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("A disabled body stays registered but is skipped by broadphase, "
                         "contacts, and integration.");

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawJointComponent(GameObject& object, Physics::Joint& joint)
{
    ImGui::Indent(14.0f);

    bool clearedBody = false;
    GameObject* offeredBody = drawObjectReferenceSlot("Connected Body", &joint,
                                                      joint.connectedBody(),
                                                      "(drag or pick the other body)",
                                                      clearedBody);
    if (offeredBody && offeredBody != &object)
    {
        app().recordUndo();
        joint.setConnectedBody(offeredBody);
        app().markDirty();
    }
    if (clearedBody)
    {
        app().recordUndo();
        joint.setConnectedBody(nullptr);
        app().markDirty();
    }

    bool enabled = joint.enabled();
    if (ImGui::Checkbox("Enabled", &enabled))
    {
        joint.setEnabled(enabled);
        app().markDirty();
    }

    switch (joint.kind())
    {
    case Physics::JointKind::Hinge:
    {
        Physics::HingeJoint& hinge = static_cast<Physics::HingeJoint&>(joint);
        glm::vec3 axis = hinge.authoredAxis();
        if (ImGui::DragFloat3("Axis", &axis.x, 0.01f))
        {
            hinge.setAuthoredAxis(axis);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Hinge rotation axis, in this object's own local space.");

        f32 minAngle = glm::degrees(hinge.minAngle());
        f32 maxAngle = glm::degrees(hinge.maxAngle());
        bool limitsChanged = ImGui::DragFloat("Min Angle", &minAngle, 1.0f, -180.0f, 0.0f);
        limitsChanged |= ImGui::DragFloat("Max Angle", &maxAngle, 1.0f, 0.0f, 180.0f);
        if (limitsChanged)
        {
            hinge.setLimits(glm::radians(minAngle), glm::radians(maxAngle));
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("How far the hinge may open to either side of its rest angle. "
                              "-180/180 leaves it unconstrained.");

        f32 motorVelocity = hinge.motorTargetVelocity();
        f32 motorTorque = hinge.motorMaxTorque();
        bool motorChanged = ImGui::DragFloat("Motor Velocity", &motorVelocity, 0.01f);
        motorChanged |= ImGui::DragFloat("Motor Max Torque", &motorTorque, 0.1f, 0.0f, 100000.0f);
        if (motorChanged)
        {
            hinge.setMotor(motorVelocity, motorTorque);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Angular velocity the motor drives the hinge towards, and the "
                              "torque it may spend doing it. Max Torque 0 disables the motor.");
        break;
    }
    case Physics::JointKind::Slider:
    {
        Physics::SliderJoint& slider = static_cast<Physics::SliderJoint&>(joint);
        glm::vec3 axis = slider.authoredAxis();
        if (ImGui::DragFloat3("Axis", &axis.x, 0.01f))
        {
            slider.setAuthoredAxis(axis);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Slider travel axis, in this object's own local space.");

        f32 minDistance = slider.minDistance();
        f32 maxDistance = slider.maxDistance();
        bool limitsChanged = ImGui::DragFloat("Min Distance", &minDistance, 0.01f, -1000.0f, 0.0f);
        limitsChanged |= ImGui::DragFloat("Max Distance", &maxDistance, 0.01f, 0.0f, 1000.0f);
        if (limitsChanged)
        {
            slider.setLimits(minDistance, maxDistance);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("How far the slider may travel along its axis from the anchor.");

        f32 motorVelocity = slider.motorTargetVelocity();
        f32 motorForce = slider.motorMaxForce();
        bool motorChanged = ImGui::DragFloat("Motor Velocity", &motorVelocity, 0.01f);
        motorChanged |= ImGui::DragFloat("Motor Max Force", &motorForce, 0.1f, 0.0f, 100000.0f);
        if (motorChanged)
        {
            slider.setMotor(motorVelocity, motorForce);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Velocity the motor drives the slider towards, and the force it "
                              "may spend doing it - an elevator platform's own lift motor. Max "
                              "Force 0 disables the motor.");
        break;
    }
    case Physics::JointKind::Piston:
    {
        Physics::PistonJoint& piston = static_cast<Physics::PistonJoint&>(joint);
        glm::vec3 axis = piston.authoredAxis();
        if (ImGui::DragFloat3("Axis", &axis.x, 0.01f))
        {
            piston.setAuthoredAxis(axis);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Piston travel and spin axis, in this object's own local space.");

        f32 minDistance = piston.minLinearDistance();
        f32 maxDistance = piston.maxLinearDistance();
        bool linearLimitsChanged =
            ImGui::DragFloat("Min Distance", &minDistance, 0.01f, -1000.0f, 0.0f);
        linearLimitsChanged |= ImGui::DragFloat("Max Distance", &maxDistance, 0.01f, 0.0f, 1000.0f);
        if (linearLimitsChanged)
        {
            piston.setLinearLimits(minDistance, maxDistance);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("How far the piston may travel along its axis from the anchor.");

        f32 minAngle = glm::degrees(piston.minAngularAngle());
        f32 maxAngle = glm::degrees(piston.maxAngularAngle());
        bool angularLimitsChanged = ImGui::DragFloat("Min Angle", &minAngle, 1.0f, -180.0f, 0.0f);
        angularLimitsChanged |= ImGui::DragFloat("Max Angle", &maxAngle, 1.0f, 0.0f, 180.0f);
        if (angularLimitsChanged)
        {
            piston.setAngularLimits(glm::radians(minAngle), glm::radians(maxAngle));
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("How far the piston may spin around its axis from the rest angle.");

        f32 linearMotorVelocity = piston.linearMotorTargetVelocity();
        f32 linearMotorForce = piston.linearMotorMaxForce();
        bool linearMotorChanged = ImGui::DragFloat("Linear Motor Velocity", &linearMotorVelocity, 0.01f);
        linearMotorChanged |=
            ImGui::DragFloat("Linear Motor Max Force", &linearMotorForce, 0.1f, 0.0f, 100000.0f);
        if (linearMotorChanged)
        {
            piston.setLinearMotor(linearMotorVelocity, linearMotorForce);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Velocity the motor drives the piston's travel towards - an "
                              "elevator's lift motor. Max Force 0 disables it.");

        f32 angularMotorVelocity = piston.angularMotorTargetVelocity();
        f32 angularMotorTorque = piston.angularMotorMaxTorque();
        bool angularMotorChanged =
            ImGui::DragFloat("Angular Motor Velocity", &angularMotorVelocity, 0.01f);
        angularMotorChanged |=
            ImGui::DragFloat("Angular Motor Max Torque", &angularMotorTorque, 0.1f, 0.0f, 100000.0f);
        if (angularMotorChanged)
        {
            piston.setAngularMotor(angularMotorVelocity, angularMotorTorque);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Angular velocity the motor drives the piston's spin towards. Max "
                              "Torque 0 disables it.");
        break;
    }
    case Physics::JointKind::Universal:
    {
        Physics::UniversalJoint& universal = static_cast<Physics::UniversalJoint&>(joint);
        glm::vec3 axis = universal.authoredAxis();
        if (ImGui::DragFloat3("Axis", &axis.x, 0.01f))
        {
            universal.setAuthoredAxis(axis);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("First hinge axis, in this object's own local space. The second "
                             "axis is derived perpendicular to it automatically.");
        break;
    }
    case Physics::JointKind::Distance:
    {
        Physics::DistanceJoint& distance = static_cast<Physics::DistanceJoint&>(joint);
        f32 minDistance = distance.authoredMinDistance();
        f32 maxDistance = distance.authoredMaxDistance();
        bool changed = ImGui::DragFloat("Min Distance", &minDistance, 0.01f, 0.0f, 1000.0f);
        changed |= ImGui::DragFloat("Max Distance", &maxDistance, 0.01f, 0.0f, 1000.0f);
        if (changed)
        {
            distance.setAuthoredDistance(minDistance, maxDistance);
            app().markDirty();
        }
        break;
    }
    case Physics::JointKind::Wheel:
    {
        Physics::WheelJoint& wheel = static_cast<Physics::WheelJoint&>(joint);
        ImGui::TextDisabled("Put this on the wheel; connect it to the chassis.");

        glm::vec3 suspensionAxis = wheel.authoredSuspensionAxis();
        if (ImGui::DragFloat3("Suspension Axis", &suspensionAxis.x, 0.01f))
        {
            wheel.setAuthoredSuspensionAxis(suspensionAxis);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Direction the strut travels, in the wheel's own local space - "
                              "down, towards the ground.");

        glm::vec3 spinAxis = wheel.authoredSpinAxis();
        if (ImGui::DragFloat3("Spin Axis", &spinAxis.x, 0.01f))
        {
            wheel.setAuthoredSpinAxis(spinAxis);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("The axle the wheel turns on, in the wheel's own local space - "
                              "sideways, across the car.");

        f32 restLength = wheel.suspensionRestLength();
        f32 stiffness = wheel.suspensionStiffness();
        f32 damping = wheel.suspensionDamping();
        bool suspensionChanged = ImGui::DragFloat("Rest Length", &restLength, 0.005f, 0.0f, 5.0f);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Where the strut sits with no weight on it. The wheel hangs this "
                              "far below its mount.");
        suspensionChanged |= ImGui::DragFloat("Stiffness", &stiffness, 100.0f, 0.0f, 2.0e6f,
                                              "%.0f N/m");
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Spring rate. A car corner carrying 375 kg and settling 20 cm "
                              "needs about 18000 N/m; stiffer rides harder and rolls less. "
                              "Solved inside the constraint, so any value here is stable.");
        suspensionChanged |= ImGui::DragFloat("Damping", &damping, 10.0f, 0.0f, 2.0e5f,
                                              "%.0f N/(m/s)");
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("The shock absorber. Around a tenth of the stiffness settles "
                              "without wallowing; too little bounces, too much rides like a "
                              "brick.");
        if (suspensionChanged)
        {
            wheel.setSuspension(restLength, stiffness, damping);
            app().markDirty();
        }

        f32 minSteer = glm::degrees(wheel.minSteeringAngle());
        f32 maxSteer = glm::degrees(wheel.maxSteeringAngle());
        bool steerLimitsChanged = ImGui::DragFloat("Min Steer", &minSteer, 1.0f, -90.0f, 0.0f);
        steerLimitsChanged |= ImGui::DragFloat("Max Steer", &maxSteer, 1.0f, 0.0f, 90.0f);
        if (steerLimitsChanged)
        {
            wheel.setSteeringLimits(glm::radians(minSteer), glm::radians(maxSteer));
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("How far this wheel may turn. Around 35 degrees on the front "
                              "pair; 0/0 locks the rear pair straight.");

        bool steerServo = wheel.steeringServoEnabled();
        if (ImGui::Checkbox("Steer To Angle", &steerServo))
        {
            if (steerServo)
                wheel.setSteeringServo(wheel.steeringServoTargetAngle(),
                                       wheel.steeringMotorMaxTorque(),
                                       wheel.steeringServoMaxAngularVelocity());
            else
                wheel.disableSteeringServo();
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("On: the rack is commanded to an angle, the way a steering wheel "
                              "is. Off: it is commanded to a turning speed instead.");

        f32 steerTorque = wheel.steeringMotorMaxTorque();
        if (steerServo)
        {
            f32 targetAngle = glm::degrees(wheel.steeringServoTargetAngle());
            f32 rackSpeed = wheel.steeringServoMaxAngularVelocity();
            bool servoChanged = ImGui::DragFloat("Steer Target", &targetAngle, 0.5f, -90.0f, 90.0f,
                                                 "%.1f deg");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Where the wheel is being told to point. Clamped into the "
                                  "steering limits above.");
            servoChanged |= ImGui::DragFloat("Rack Speed", &rackSpeed, 0.1f, 0.0f, 30.0f,
                                             "%.2f rad/s");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("How fast the rack may turn. A road car is around 4 rad/s; 0 "
                                  "means unlimited, which lets a strong rack overshoot and "
                                  "oscillate.");
            servoChanged |= ImGui::DragFloat("Steer Max Torque", &steerTorque, 1.0f, 0.0f, 1.0e5f);
            if (servoChanged)
            {
                wheel.setSteeringServo(glm::radians(targetAngle), steerTorque, rackSpeed);
                app().markDirty();
            }
        }
        else
        {
            f32 steerVelocity = wheel.steeringMotorTargetVelocity();
            bool steerMotorChanged = ImGui::DragFloat("Steer Velocity", &steerVelocity, 0.01f);
            steerMotorChanged |= ImGui::DragFloat("Steer Max Torque", &steerTorque, 1.0f, 0.0f,
                                                  1.0e5f);
            if (steerMotorChanged)
            {
                wheel.setSteeringMotor(steerVelocity, steerTorque);
                app().markDirty();
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("The steering rack. Max Torque 0 disables it.");
        }

        f32 spinVelocity = wheel.spinMotorTargetVelocity();
        f32 spinTorque = wheel.spinMotorMaxTorque();
        bool spinMotorChanged = ImGui::DragFloat("Drive Velocity", &spinVelocity, 0.1f);
        spinMotorChanged |= ImGui::DragFloat("Drive Max Torque", &spinTorque, 1.0f, 0.0f, 1.0e5f);
        if (spinMotorChanged)
        {
            wheel.setSpinMotor(spinVelocity, spinTorque);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Engine torque at this wheel: target wheel speed and the torque "
                              "available to reach it. Set the speed to 0 with torque left on "
                              "and it becomes the brake.");

        ImGui::Separator();
        ImGui::Text("Travel %.3f m   Steer %.1f deg   Wheel %.1f rad/s", wheel.suspensionTravel(),
                    static_cast<double>(glm::degrees(wheel.steeringAngle())),
                    static_cast<double>(wheel.spinAngularVelocity()));
        break;
    }
    case Physics::JointKind::Fixed:
    case Physics::JointKind::Point:
    default:
        break;
    }

    ImGui::Unindent(14.0f);
}

// The literal the script itself wrote, formatted the way it reads in the
// source - what the tooltip shows a value is being overridden away from.
static std::string zenPropertyDefaultText(const ScriptProperty& property)
{
    char buffer[128];
    switch (property.kind)
    {
    case ScriptProperty::Kind::Number:
        if (property.integer)
            std::snprintf(buffer, sizeof(buffer), "%lld", (long long)property.number);
        else
            std::snprintf(buffer, sizeof(buffer), "%g", property.number);
        break;
    case ScriptProperty::Kind::String:
        std::snprintf(buffer, sizeof(buffer), "\"%s\"", property.text.c_str());
        break;
    case ScriptProperty::Kind::Bool:
        std::snprintf(buffer, sizeof(buffer), "%s", property.flag ? "True" : "False");
        break;
    default:
        buffer[0] = '\0';
        break;
    }
    return std::string(buffer);
}

void InspectorPanel::drawZenBehaviourComponent(GameObject& object, ZenBehaviour& behaviour)
{
    ImGui::Indent(14.0f);

    // One edit buffer per ZenBehaviour on the selected object: an object can
    // carry several scripts, and a single shared buffer showed the last one
    // drawn in every path field. Dropped when the selection moves on.
    if (mZenBehaviourObjectId != object.id())
    {
        mZenBehaviourObjectId = object.id();
        mZenScriptPathEdits.clear();
    }
    ZenScriptPathEdit* edit = nullptr;
    for (ZenScriptPathEdit& candidate : mZenScriptPathEdits)
        if (candidate.componentId == behaviour.id())
            edit = &candidate;
    if (!edit)
    {
        mZenScriptPathEdits.push_back({behaviour.id(), behaviour.scriptPath()});
        edit = &mZenScriptPathEdits.back();
    }

    char pathBuffer[256];
    std::snprintf(pathBuffer, sizeof(pathBuffer), "%s", edit->path.c_str());
    if (ImGui::InputText("Script", pathBuffer, sizeof(pathBuffer)))
        edit->path = pathBuffer;
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Path to a .py script, relative to the working directory or absolute. "
                         "Load compiles it and exposes this object as self.node.");
    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(kAssetFileDragPayload))
        {
            const std::string path(static_cast<const char*>(payload->Data), payload->DataSize);
            if (lowerExtension(path) == "py")
            {
                edit->path = path;
                behaviour.loadFile(path);
                app().markDirty();
            }
            else
            {
                app().toasts().error("Drop a .py script here");
            }
        }
        ImGui::EndDragDropTarget();
    }

    if (ImGui::Button("Browse..."))
    {
        mZenScriptDialogTarget = object.id();
        mZenScriptDialogComponent = behaviour.id();
        const std::string& last = app().settings().lastOpenDirectory;
        mZenScriptDialog.Open(ImGuiFileDialog::Mode::OpenFile,
                              last.empty() ? app().assetBrowserRoot() : last);
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Pick the .py script from disk instead of typing its path.");

    if (mZenScriptDialogTarget == object.id() && mZenScriptDialogComponent == behaviour.id() &&
        mZenScriptDialog.Render(app().assetBrowserRoot(), app().assetBrowserRoot(),
                                app().assetBrowserRoot()))
    {
        const ImGuiFileDialog::Result result = mZenScriptDialog.ConsumeResult();
        mZenScriptDialogTarget = 0;
        mZenScriptDialogComponent = 0;
        if (result.accepted)
        {
            const std::string path = result.path.string();
            app().settings().lastOpenDirectory = result.path.parent_path().string();
            edit->path = path;
            // Picking a file is a load: a "Browse..." that left the object
            // still running the old script would be a trap.
            behaviour.loadFile(path);
            app().markDirty();
        }
    }

    ImGui::SameLine();
    if (ImGui::Button("Load"))
    {
        behaviour.loadFile(edit->path);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Compile the path above and bind it to this object.");

    ImGui::SameLine();
    ImGui::BeginDisabled(behaviour.scriptPath().empty());
    if (ImGui::Button("Reload"))
        behaviour.reload();
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Re-read the loaded file from disk and rebind it.");

    if (behaviour.hasError())
    {
        ImGui::Spacing();
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.4f, 0.4f, 1.0f));
        ImGui::TextWrapped("%s", behaviour.lastError().c_str());
        ImGui::PopStyleColor();
    }

    drawZenBehaviourProperties(behaviour);

    ImGui::Unindent(14.0f);
}

// The values the script declares in its class body (or optionally in
// __init__), each one editable per object. An edited value becomes an
// override stored on this component and is written into the script instance
// after its optional constructor; the rest simply show the script default.
void InspectorPanel::drawZenBehaviourProperties(ZenBehaviour& behaviour)
{
    const usize count = behaviour.declaredPropertyCount();
    if (count == 0)
    {
        if (!behaviour.scriptPath().empty() && !behaviour.hasError())
        {
            ImGui::Spacing();
            ImGui::TextDisabled("No properties: the script declares none.");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("A literal assigned in the class body shows up here, one "
                                 "row each:\n\n    class Rotate(ScriptComponent):\n"
                                 "        speed = 90.0\n"
                                 "        label = \"spin\"\n\nAssignments to self.<name> "
                                 "inside def __init__(self) count too. A name starting with "
                                 "_ is private and left out, and so is a field only ever "
                                 "written inside a method.");
        }
        return;
    }

    ImGui::Spacing();
    ImGui::SeparatorText("Properties");

    for (usize i = 0; i < count; ++i)
    {
        const ScriptProperty* declared = behaviour.declaredPropertyAt(i);
        if (!declared)
            continue;

        const ScriptProperty* overridden = behaviour.findOverride(declared->name);
        const ScriptProperty& shown = overridden ? *overridden : *declared;

        ImGui::PushID((int)i);

        // An overridden row is tinted, so "this object differs from the
        // script" is visible without opening anything.
        if (overridden)
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.98f, 0.83f, 0.38f, 1.0f));

        bool edited = false;
        switch (shown.kind)
        {
        case ScriptProperty::Kind::Number:
            if (shown.integer)
            {
                int value = (int)shown.number;
                if (ImGui::DragInt(declared->name.c_str(), &value))
                {
                    behaviour.setNumberOverride(declared->name, (f64)value, true);
                    edited = true;
                }
            }
            else
            {
                f32 value = (f32)shown.number;
                if (ImGui::DragFloat(declared->name.c_str(), &value, 0.01f))
                {
                    behaviour.setNumberOverride(declared->name, (f64)value, false);
                    edited = true;
                }
            }
            break;
        case ScriptProperty::Kind::String:
        {
            char buffer[256];
            std::snprintf(buffer, sizeof(buffer), "%s", shown.text.c_str());
            if (ImGui::InputText(declared->name.c_str(), buffer, sizeof(buffer)))
            {
                behaviour.setStringOverride(declared->name, buffer);
                edited = true;
            }
            break;
        }
        case ScriptProperty::Kind::Bool:
        {
            bool value = shown.flag;
            if (ImGui::Checkbox(declared->name.c_str(), &value))
            {
                behaviour.setBoolOverride(declared->name, value);
                edited = true;
            }
            break;
        }
        }

        if (overridden)
            ImGui::PopStyleColor();

        if (ImGui::IsItemHovered())
            ImGui::SetTooltip(overridden
                                  ? "self.%s - overridden on this object.\nThe script's own "
                                    "default is %s.\nRight-click to go back to it."
                                  : "self.%s - the script's own default (%s).\nEditing it here "
                                    "overrides it on this object only; every other object on "
                                    "the same script is untouched.",
                              declared->name.c_str(), zenPropertyDefaultText(*declared).c_str());

        if (overridden && ImGui::IsItemClicked(ImGuiMouseButton_Right))
        {
            behaviour.clearOverride(declared->name);
            edited = true;
        }

        if (edited)
            app().markDirty();

        ImGui::PopID();
    }

    if (behaviour.overrideCount() > 0)
    {
        if (ImGui::Button("Reset All Overrides"))
        {
            behaviour.clearOverrides();
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Drops every override on this object and puts the script's own "
                             "defaults back. Other objects on the same script are untouched.");
    }
}

void InspectorPanel::drawOrbitComponent(GameObject&, Orbit& orbit)
{
    ImGui::Indent(14.0f);

    GameObject* target = orbit.target();
    glm::vec3 targetPoint = orbit.targetPoint();
    if (drawOrbitTargetSlot(&orbit, target, targetPoint))
    {
        if (target)
            orbit.setTarget(target);
        else
            orbit.setTargetPoint(targetPoint);
        app().markDirty();
    }

    f32 distance = orbit.distance();
    if (ImGui::DragFloat("Distance", &distance, 0.05f, 0.01f, 100000.0f))
    {
        orbit.setDistance(distance);
        app().markDirty();
    }

    f32 yaw = orbit.yaw();
    f32 pitch = orbit.pitch();
    bool yawPitchChanged = false;
    yawPitchChanged |= ImGui::DragFloat("Yaw", &yaw, 0.5f, -100000.0f, 100000.0f, "%.1f°");
    yawPitchChanged |= ImGui::DragFloat("Pitch", &pitch, 0.5f, -89.0f, 89.0f, "%.1f°");
    if (yawPitchChanged)
    {
        orbit.setYawPitch(yaw, pitch);
        app().markDirty();
    }

    f32 pitchLimit = orbit.pitchLimit();
    if (ImGui::DragFloat("Pitch Limit", &pitchLimit, 0.5f, 1.0f, 89.9f, "%.1f°"))
    {
        orbit.setPitchLimit(pitchLimit);
        app().markDirty();
    }
    f32 orbitSpeed = orbit.orbitSpeed();
    if (ImGui::DragFloat("Orbit Speed", &orbitSpeed, 0.01f, 0.001f, 10.0f))
    {
        orbit.setOrbitSpeed(orbitSpeed);
        app().markDirty();
    }
    f32 zoomSpeed = orbit.zoomSpeed();
    if (ImGui::DragFloat("Zoom Speed", &zoomSpeed, 0.05f, 0.001f, 100.0f))
    {
        orbit.setZoomSpeed(zoomSpeed);
        app().markDirty();
    }

    MouseButton orbitButton = orbit.orbitButton();
    if (drawMouseButtonCombo("Orbit Button", orbitButton))
    {
        orbit.setOrbitButton(orbitButton);
        app().markDirty();
    }

    bool requireOrbitButton = orbit.requiresOrbitButton();
    if (ImGui::Checkbox("Require Orbit Button Held", &requireOrbitButton))
    {
        orbit.setRequireOrbitButton(requireOrbitButton);
        app().markDirty();
    }
    ImGui::SameLine();
    bool invertY = orbit.invertY();
    if (ImGui::Checkbox("Invert Y", &invertY))
    {
        orbit.setInvertY(invertY);
        app().markDirty();
    }

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawMayaComponent(GameObject&, Maya& maya)
{
    ImGui::Indent(14.0f);

    GameObject* target = maya.target();
    glm::vec3 targetPoint = maya.targetPoint();
    if (drawOrbitTargetSlot(&maya, target, targetPoint))
    {
        if (target)
            maya.setTarget(target);
        else
            maya.setTargetPoint(targetPoint);
        app().markDirty();
    }

    f32 distance = maya.distance();
    if (ImGui::DragFloat("Distance", &distance, 0.05f, 0.01f, 100000.0f))
    {
        maya.setDistance(distance);
        app().markDirty();
    }

    f32 yaw = maya.yaw();
    f32 pitch = maya.pitch();
    bool yawPitchChanged = false;
    yawPitchChanged |= ImGui::DragFloat("Yaw", &yaw, 0.5f, -100000.0f, 100000.0f, "%.1f°");
    yawPitchChanged |= ImGui::DragFloat("Pitch", &pitch, 0.5f, -89.0f, 89.0f, "%.1f°");
    if (yawPitchChanged)
    {
        maya.setYawPitch(yaw, pitch);
        app().markDirty();
    }

    f32 pitchLimit = maya.pitchLimit();
    if (ImGui::DragFloat("Pitch Limit", &pitchLimit, 0.5f, 1.0f, 89.9f, "%.1f°"))
    {
        maya.setPitchLimit(pitchLimit);
        app().markDirty();
    }
    f32 orbitSpeed = maya.orbitSpeed();
    if (ImGui::DragFloat("Orbit Speed", &orbitSpeed, 0.01f, 0.001f, 10.0f))
    {
        maya.setOrbitSpeed(orbitSpeed);
        app().markDirty();
    }
    f32 panSpeed = maya.panSpeed();
    if (ImGui::DragFloat("Pan Speed", &panSpeed, 0.001f, 0.0001f, 10.0f))
    {
        maya.setPanSpeed(panSpeed);
        app().markDirty();
    }
    f32 zoomSpeed = maya.zoomSpeed();
    if (ImGui::DragFloat("Zoom Speed", &zoomSpeed, 0.05f, 0.001f, 100.0f))
    {
        maya.setZoomSpeed(zoomSpeed);
        app().markDirty();
    }

    KeyCode modifierKey = maya.modifierKey();
    if (drawKeyCombo("Modifier Key", modifierKey))
    {
        maya.setModifierKey(modifierKey);
        app().markDirty();
    }
    MouseButton orbitButton = maya.orbitButton();
    if (drawMouseButtonCombo("Orbit Button", orbitButton))
    {
        maya.setOrbitButton(orbitButton);
        app().markDirty();
    }
    MouseButton panButton = maya.panButton();
    if (drawMouseButtonCombo("Pan Button", panButton))
    {
        maya.setPanButton(panButton);
        app().markDirty();
    }
    MouseButton dollyButton = maya.dollyButton();
    if (drawMouseButtonCombo("Dolly Button", dollyButton))
    {
        maya.setDollyButton(dollyButton);
        app().markDirty();
    }
    bool invertY = maya.invertY();
    if (ImGui::Checkbox("Invert Y", &invertY))
    {
        maya.setInvertY(invertY);
        app().markDirty();
    }

    ImGui::Unindent(14.0f);
}

void InspectorPanel::resetPrimitiveSettings(PrimitiveKind kind)
{
    mPrimitiveKind = kind;
    mPrimitiveSettings = PrimitiveSettings();

    switch (kind)
    {
    case PrimitiveKind::Cube:
        break;
    case PrimitiveKind::SubdividedCube:
        mPrimitiveSettings.segmentsA = 4;
        mPrimitiveSettings.segmentsB = 4;
        mPrimitiveSettings.segmentsC = 4;
        break;
    case PrimitiveKind::Sphere:
        mPrimitiveSettings.dimensions.x = 0.5f;
        mPrimitiveSettings.segmentsA = 16;
        mPrimitiveSettings.segmentsB = 24;
        break;
    case PrimitiveKind::WallPlane:
        mPrimitiveSettings.dimensions.x = 2.0f;
        mPrimitiveSettings.dimensions.y = 2.0f;
        mPrimitiveSettings.segmentsA = 16;
        mPrimitiveSettings.segmentsB = 16;
        break;
    case PrimitiveKind::Plane:
        mPrimitiveSettings.dimensions.x = 2.0f;
        mPrimitiveSettings.dimensions.y = 2.0f;
        mPrimitiveSettings.segmentsA = 1;
        mPrimitiveSettings.segmentsB = 1;
        break;
    case PrimitiveKind::Cylinder:
    case PrimitiveKind::Cone:
        mPrimitiveSettings.dimensions.x = 0.5f;
        mPrimitiveSettings.dimensions.y = 1.0f;
        mPrimitiveSettings.segmentsB = 24;
        break;
    case PrimitiveKind::Capsule:
        mPrimitiveSettings.dimensions.x = 0.5f;
        mPrimitiveSettings.dimensions.y = 1.0f;
        mPrimitiveSettings.segmentsA = 8;
        mPrimitiveSettings.segmentsB = 24;
        break;
    case PrimitiveKind::Torus:
        mPrimitiveSettings.dimensions.x = 1.0f;
        mPrimitiveSettings.dimensions.y = 0.25f;
        mPrimitiveSettings.segmentsA = 24;
        mPrimitiveSettings.segmentsB = 12;
        break;
    }
}

void InspectorPanel::drawMeshRenderer(GameObject& object, MeshRenderer& renderer)
{
    static const char* kPrimitiveNames[] = {"Cube",     "Sphere", "Plane",  "Wall Plane", "Cylinder",
                                            "Cone",     "Capsule", "Torus", "Subdivided Cube"};

    AssetManager& assets = AssetManager::getSingleton();
    const MeshDesc& mesh = assets.meshDesc(renderer.mesh());
    const bool isPrimitive = (mesh.source >= MeshSource::Box && mesh.source <= MeshSource::Torus) ||
                             mesh.source == MeshSource::WallPlane;

    // Once a mesh is assigned - primitive or file - there is no
    // re-parametrize-in-place: delete and recreate the node to change
    // shape/dimensions. The picker below only ever runs for a MeshRenderer
    // still waiting for a mesh (e.g. Hierarchy > Create > Special Nodes >
    // Mesh Instance).
    if (renderer.mesh().valid())
    {
        if (isPrimitive)
            ImGui::TextDisabled("%s", meshSourceName(mesh.source));
        else if (!mesh.file.empty())
            ImGui::TextDisabled("%s", mesh.file.c_str());
        drawMeshMaterial(renderer);
        return;
    }

    if (mPrimitiveObjectId != object.id())
    {
        mPrimitiveObjectId = object.id();

        PrimitiveKind kind = PrimitiveKind::Cube;
        for (int i = 0; i < IM_ARRAYSIZE(kPrimitiveNames); ++i)
            if (object.name() == kPrimitiveNames[i])
            {
                kind = static_cast<PrimitiveKind>(i);
                break;
            }
        resetPrimitiveSettings(kind);
    }

    ImGui::SeparatorText("Create Primitive");

    int kindIndex = static_cast<int>(mPrimitiveKind);
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::Combo("##PrimitiveShape", &kindIndex, kPrimitiveNames,
                     IM_ARRAYSIZE(kPrimitiveNames)))
        resetPrimitiveSettings(static_cast<PrimitiveKind>(kindIndex));

    switch (mPrimitiveKind)
    {
    case PrimitiveKind::Cube:
        ImGui::DragFloat("Width", &mPrimitiveSettings.dimensions.x, 0.05f, 0.01f, 10000.0f);
        ImGui::DragFloat("Height", &mPrimitiveSettings.dimensions.y, 0.05f, 0.01f, 10000.0f);
        ImGui::DragFloat("Depth", &mPrimitiveSettings.dimensions.z, 0.05f, 0.01f, 10000.0f);
        break;
    case PrimitiveKind::SubdividedCube:
        ImGui::DragFloat("Width", &mPrimitiveSettings.dimensions.x, 0.05f, 0.01f, 10000.0f);
        ImGui::DragFloat("Height", &mPrimitiveSettings.dimensions.y, 0.05f, 0.01f, 10000.0f);
        ImGui::DragFloat("Depth", &mPrimitiveSettings.dimensions.z, 0.05f, 0.01f, 10000.0f);
        ImGui::DragInt("Segments X", &mPrimitiveSettings.segmentsA, 0.2f, 1, 256);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Quads along the width on every face spanning X. 1 is a plain quad.");
        ImGui::DragInt("Segments Y", &mPrimitiveSettings.segmentsB, 0.2f, 1, 256);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Quads along the height on every face that spans Y.");
        ImGui::DragInt("Segments Z", &mPrimitiveSettings.segmentsC, 0.2f, 1, 256);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Quads along the depth on every face that spans Z.");
        break;
    case PrimitiveKind::Sphere:
        ImGui::DragFloat("Radius", &mPrimitiveSettings.dimensions.x, 0.05f, 0.01f, 10000.0f);
        ImGui::DragInt("Rings", &mPrimitiveSettings.segmentsA, 0.2f, 3, 128);
        ImGui::DragInt("Slices", &mPrimitiveSettings.segmentsB, 0.2f, 3, 128);
        break;
    case PrimitiveKind::Plane:
        ImGui::DragFloat("Width", &mPrimitiveSettings.dimensions.x, 0.05f, 0.01f, 10000.0f);
        ImGui::DragFloat("Depth", &mPrimitiveSettings.dimensions.y, 0.05f, 0.01f, 10000.0f);
        ImGui::DragFloat("UV Tiles", &mPrimitiveSettings.uvTiles, 0.1f, 0.01f, 10000.0f);
        ImGui::DragInt("Segments X", &mPrimitiveSettings.segmentsA, 0.2f, 1, 256);
        ImGui::DragInt("Segments Z", &mPrimitiveSettings.segmentsB, 0.2f, 1, 256);
        break;
    case PrimitiveKind::WallPlane:
        ImGui::DragFloat("Width", &mPrimitiveSettings.dimensions.x, 0.05f, 0.01f, 10000.0f);
        ImGui::DragFloat("Height", &mPrimitiveSettings.dimensions.y, 0.05f, 0.01f, 10000.0f);
        ImGui::DragFloat("UV Tiles", &mPrimitiveSettings.uvTiles, 0.1f, 0.01f, 10000.0f);
        ImGui::DragInt("Segments X", &mPrimitiveSettings.segmentsA, 0.2f, 1, 256);
        ImGui::DragInt("Segments Y", &mPrimitiveSettings.segmentsB, 0.2f, 1, 256);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Standing upright in the XY plane instead of flat in XZ - the top "
                             "row sits at a real world height, so a SoftBody's TopRow/Anchors "
                             "pin modes have something to grab without rotating the object.");
        break;
    case PrimitiveKind::Cylinder:
    case PrimitiveKind::Cone:
        ImGui::DragFloat("Radius", &mPrimitiveSettings.dimensions.x, 0.05f, 0.01f, 10000.0f);
        ImGui::DragFloat("Height", &mPrimitiveSettings.dimensions.y, 0.05f, 0.01f, 10000.0f);
        ImGui::DragInt("Slices", &mPrimitiveSettings.segmentsB, 0.2f, 3, 128);
        break;
    case PrimitiveKind::Capsule:
        ImGui::DragFloat("Radius", &mPrimitiveSettings.dimensions.x, 0.05f, 0.01f, 10000.0f);
        ImGui::DragFloat("Height", &mPrimitiveSettings.dimensions.y, 0.05f, 0.01f, 10000.0f);
        ImGui::DragInt("Rings", &mPrimitiveSettings.segmentsA, 0.2f, 2, 128);
        ImGui::DragInt("Slices", &mPrimitiveSettings.segmentsB, 0.2f, 3, 128);
        break;
    case PrimitiveKind::Torus:
        ImGui::DragFloat("Major Radius", &mPrimitiveSettings.dimensions.x, 0.05f, 0.01f, 10000.0f);
        ImGui::DragFloat("Minor Radius", &mPrimitiveSettings.dimensions.y, 0.05f, 0.01f, 10000.0f);
        ImGui::DragInt("Major Segments", &mPrimitiveSettings.segmentsA, 0.2f, 3, 128);
        ImGui::DragInt("Minor Segments", &mPrimitiveSettings.segmentsB, 0.2f, 3, 128);
        break;
    }

    if (ImGui::Button("OK", ImVec2(-FLT_MIN, 0.0f)))
    {
        app().recordUndo();
        MeshHandle handle;
        switch (mPrimitiveKind)
        {
        case PrimitiveKind::Cube:
            handle = assets.createBox(mPrimitiveSettings.dimensions);
            break;
        case PrimitiveKind::SubdividedCube:
            handle = assets.createBox(mPrimitiveSettings.dimensions,
                                      static_cast<u32>(mPrimitiveSettings.segmentsA),
                                      static_cast<u32>(mPrimitiveSettings.segmentsB),
                                      static_cast<u32>(mPrimitiveSettings.segmentsC));
            break;
        case PrimitiveKind::Sphere:
            handle = assets.createSphere(mPrimitiveSettings.dimensions.x,
                                         static_cast<u32>(mPrimitiveSettings.segmentsA),
                                         static_cast<u32>(mPrimitiveSettings.segmentsB));
            break;
        case PrimitiveKind::Plane:
            handle = assets.createPlane(
                mPrimitiveSettings.dimensions.x, mPrimitiveSettings.dimensions.y,
                static_cast<u32>(mPrimitiveSettings.segmentsA),
                static_cast<u32>(mPrimitiveSettings.segmentsB), mPrimitiveSettings.uvTiles);
            break;
        case PrimitiveKind::WallPlane:
            handle = assets.createWallPlane(
                mPrimitiveSettings.dimensions.x, mPrimitiveSettings.dimensions.y,
                static_cast<u32>(mPrimitiveSettings.segmentsA),
                static_cast<u32>(mPrimitiveSettings.segmentsB), mPrimitiveSettings.uvTiles);
            break;
        case PrimitiveKind::Cylinder:
            handle = assets.createCylinder(mPrimitiveSettings.dimensions.x,
                                           mPrimitiveSettings.dimensions.y,
                                           static_cast<u32>(mPrimitiveSettings.segmentsB));
            break;
        case PrimitiveKind::Cone:
            handle =
                assets.createCone(mPrimitiveSettings.dimensions.x, mPrimitiveSettings.dimensions.y,
                                  static_cast<u32>(mPrimitiveSettings.segmentsB));
            break;
        case PrimitiveKind::Capsule:
            handle = assets.createCapsule(mPrimitiveSettings.dimensions.x,
                                          mPrimitiveSettings.dimensions.y,
                                          static_cast<u32>(mPrimitiveSettings.segmentsA),
                                          static_cast<u32>(mPrimitiveSettings.segmentsB));
            break;
        case PrimitiveKind::Torus:
            handle =
                assets.createTorus(mPrimitiveSettings.dimensions.x, mPrimitiveSettings.dimensions.y,
                                   static_cast<u32>(mPrimitiveSettings.segmentsA),
                                   static_cast<u32>(mPrimitiveSettings.segmentsB));
            break;
        }

        if (handle.valid())
        {
            renderer.setMesh(handle);
            if (!renderer.materialOverrides())
            {
                const bool twoSided = mPrimitiveKind == PrimitiveKind::Plane ||
                                     mPrimitiveKind == PrimitiveKind::WallPlane;
                renderer.setMaterialOverride(0, defaultPrimitiveMaterial(twoSided));
            }
            app().scene().update(0.0f);
            app().scene().rebuildStaticIndex();
            app().scene().rebuildDynamicIndex();
            app().markDirty();
        }
    }
}

// Moved to MaterialEditor::drawFields() (editor/src/MaterialEditor.h) so
// MaterialPanel can draw the same fields without duplicating them.

// One CollapsingHeader per material slot - a mesh with several submeshes
// (Sponza's ~25 materials, say) used to only ever expose slot 0 here, the
// rest silently unreachable from the Inspector no matter how many the mesh
// actually had. mesh->materials.size() is the slot count MeshRenderer::
// setMaterialOverride() itself indexes by; a primitive with no materials
// array of its own (built straight from HierarchyPanel, never named any)
// still gets exactly the one slot it always had.
bool InspectorPanel::makeSubmeshMaterialUnique(MeshHandle handle, u32 slot, s32 submeshIndex)
{
    MeshData* data = app().importedMeshData(handle);
    if (!data || submeshIndex < 0 || static_cast<usize>(submeshIndex) >= data->submeshes.size())
        return false;
    if (data->submeshes[static_cast<usize>(submeshIndex)].materialSlot != slot)
        return false; // stale pick - the mesh changed since it was recorded
    if (slot >= data->materials.size())
        return false;

    const u32 newSlot = static_cast<u32>(data->materials.size());
    data->materials.push_back(data->materials[slot]);
    // Every per-material file array grows by one in lockstep, whatever its
    // own length already was - AssetMesh.cpp only ever reads these guarded
    // by "index < array.size()", so a short array already means "no texture
    // past here" for every slot beyond it, old or new alike. Copying the
    // source slot's own entry (or empty, past its length) keeps the new slot
    // textured exactly the way the one it split from was.
    const auto duplicateAux = [slot](std::vector<std::string>& files)
    {
        files.push_back(slot < files.size() ? files[slot] : std::string());
    };
    duplicateAux(data->materialTextureFiles);
    duplicateAux(data->materialNormalFiles);
    duplicateAux(data->materialSurfaceFiles);
    duplicateAux(data->materialEmissiveFiles);
    duplicateAux(data->materialHeightFiles);

    data->submeshes[static_cast<usize>(submeshIndex)].materialSlot = newSlot;
    return app().applyMeshEdit(handle);
}

void InspectorPanel::drawMeshMaterial(MeshRenderer& renderer)
{
    const Mesh* mesh = AssetManager::getSingleton().getMesh(renderer.mesh());
    const usize submeshCount = renderer.submeshCount();

    // The one thing that ties the Viewport and this list together, both
    // ways - see EditorApplication::pickedSubmesh(). Read up here, before
    // the outer header below, so a pick landing on this renderer can force
    // that header open instead of leaving the picked entry folded away.
    EditorApplication::PickedSubmesh& picked = app().pickedSubmesh();
    const u64 ownerId = renderer.owner() ? renderer.owner()->id() : 0;
    const bool pickedHere = picked.object == ownerId && picked.justPicked;

    ImGui::Separator();
    // A mesh with many submeshes (Bistro-scale imports run into the
    // hundreds) used to spell out every one of them right here, pushing
    // whatever came after MeshRenderer in the component list far enough
    // down that reaching it meant scrolling past all of them first. Folded
    // shut by default now - one line to open, not a wall to scroll through.
    bool showSubmeshes = submeshCount <= 1;
    if (submeshCount > 1)
    {
        if (pickedHere)
            ImGui::SetNextItemOpen(true);
        showSubmeshes =
            ImGui::CollapsingHeader(("Submeshes (" + std::to_string(submeshCount) + ")").c_str());
    }
    else
        ImGui::TextUnformatted("Material");

    // The Viewport's Shift-click batch (Pick Surface tool) picks a SET of
    // submeshes on this object - shown here regardless of whether
    // "Submeshes (N)" above is folded, since that set is otherwise invisible
    // until this row tells the user it exists at all.
    EditorApplication::SubmeshSelection& submeshSelection = app().submeshSelection();
    const bool haveSubmeshSelection =
        submeshSelection.object == ownerId && !submeshSelection.indices.empty();
    if (haveSubmeshSelection)
    {
        std::string indexList;
        for (u32 index : submeshSelection.indices)
            indexList += (indexList.empty() ? "" : ", ") + std::to_string(index);
        ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.35f, 1.0f), "%zu submesh(es) selected: %s",
                           submeshSelection.indices.size(), indexList.c_str());
        ImGui::SameLine();
        ImGui::BeginDisabled(app().importedMeshData(renderer.mesh()) == nullptr);
        if (ImGui::Button("Delete Selected Submeshes"))
            app().deleteSubmeshSelection();
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered() && app().importedMeshData(renderer.mesh()) == nullptr)
            ImGui::SetTooltip("This mesh was not imported this session, so there is no CPU-side "
                              "copy to edit.");
        ImGui::SameLine();
        if (ImGui::Button("Clear Selection"))
            submeshSelection.indices.clear();
    }

    // Once for the whole renderer, not per submesh - keeping something out
    // of a reflection is a property of the object, not of any one material
    // on it.
    bool visibleInReflections = renderer.visibleInReflections();
    if (ImGui::Checkbox("Visible in Reflections", &visibleInReflections))
    {
        renderer.setVisibleInReflections(visibleInReflections);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Off keeps this object out of every reflection capture - a Reflection "
                          "Probe's cubemap AND a Mirror's planar one, both. The one way to stop "
                          "an object seeing itself in its own reflection, or to keep something "
                          "out of a mirror on purpose. Its shadow is unaffected.");

    // Mesh Tools' "Save Materials..." (next to Save As... for the mesh
    // itself) is still the only way to save to an arbitrary path or force a
    // save with nothing changed. Leaving a material slot here - a different
    // slot, a different object, or the selection clearing - saves its mesh's
    // own sidecar automatically when track()/flush() (see
    // EditorApplication::materialEditSession()) finds the slot's data
    // actually changed, so day to day editing a material never needs its own
    // export button.
    if (renderer.materialOverrideCount() > 0)
    {
        if (ImGui::Button("Reset Materials to File"))
        {
            // The only way back from a per-slot override once made - there is
            // no per-slot clear, and there needs to be no other way: an
            // override saved into an object's own scene file (see
            // SceneSerializer) never updates itself when the .material
            // sidecar it was copied from is edited afterward. A mesh whose
            // sidecar changed after this object's last save is exactly what
            // leaves overrides stale like this.
            renderer.clearMaterialOverrides();
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Drops every per-slot override on this object and goes back to reading "
                "straight from the mesh's own materials (its .material sidecar, if it "
                "has one) - the fix for an override that was saved before that file was "
                "last edited and never picked up the change.");
    }

    if (submeshCount == 0)
    {
        // No mesh, or an importer that never split into submeshes - one
        // plain material, same as it always was.
        Material material =
            renderer.materialOverrideCount() > 0 ? renderer.materialOverrides()[0]
                                                 : defaultPrimitiveMaterial();
        app().materialEditSession().track(ownerId, 0, material);
        if (MaterialEditor::drawFields(app(), material))
        {
            renderer.setMaterialOverride(0, material);
            app().markDirty();
        }
        return;
    }

    const bool haveImportedData = app().importedMeshData(renderer.mesh()) != nullptr;
    // Acted on after the loop: removing a submesh rebuilds the GPU mesh and
    // shifts every index after it, which a loop walking those indices cannot
    // survive.
    s32 submeshToDelete = -1;

    for (usize i = 0; showSubmeshes && i < submeshCount; ++i)
    {
        // mesh may be a dangling pointer past this point on an iteration
        // that ends up splitting a shared slot below (applyMeshEdit()
        // rebuilds the GPU Mesh) - slot is a plain u32, copied out before
        // that can happen, and everything after only reads the mesh pointer
        // again once it has been re-fetched.
        const u32 slot = mesh->submeshes[i].materialSlot;

        Material material;
        if (slot < renderer.materialOverrideCount())
            material = renderer.materialOverrides()[slot];
        else if (slot < mesh->materials.size())
            material = mesh->materials[slot];
        else
            material = defaultPrimitiveMaterial();

        const bool multiSelected = submeshSelection.object == ownerId &&
                             std::find(submeshSelection.indices.begin(),
                                       submeshSelection.indices.end(),
                                       static_cast<u32>(i)) != submeshSelection.indices.end();
        std::string label = (multiSelected ? "> Submesh " : "Submesh ") + std::to_string(i);
        if (slot < mesh->materials.size() && !mesh->materials[slot].name.empty())
            label += " (" + mesh->materials[slot].name + ")";

        // How many submeshes on THIS mesh still read this slot - a slot used
        // only once is already this submesh's own, nothing to split.
        u32 sharedBy = 0;
        for (const SubMesh& submesh : mesh->submeshes)
            if (submesh.materialSlot == slot)
                ++sharedBy;

        const bool isPicked = picked.object == ownerId && picked.index == static_cast<s32>(i);
        if (isPicked && picked.justPicked)
            ImGui::SetNextItemOpen(true);

        ImGui::PushID(static_cast<int>(i));
        // A single-submesh mesh (the overwhelming majority - most
        // primitives, most single-material imports) skips the header
        // entirely: the fields just sit right under "Material" like they
        // always did, nothing new to click through for the common case.
        // AllowOverlap: without it a CollapsingHeader claims its entire row
        // for its own click, and the focus icon placed on the same line via
        // SameLine() below never receives one of its own - every click just
        // toggled the header open/closed instead of doing anything else.
        const bool open = submeshCount == 1 ||
                          ImGui::CollapsingHeader(label.c_str(), ImGuiTreeNodeFlags_AllowOverlap);
        if (ImGui::IsItemClicked())
        {
            // Selecting an entry here highlights it back in the Viewport
            // (the cyan box) - the other half of the Viewport-click-opens-
            // this-entry direction below.
            picked.index = static_cast<s32>(i);
            picked.object = ownerId;
        }
        if (submeshCount > 1)
        {
            // A regular Button, not SmallButton - SmallButton zeroes
            // FramePadding for a tight inline-with-text look, which clips
            // the top of a glyph this tall (see drawTextureSlot's own note
            // on the same thing) - the crosshair rendered, just invisibly.
            const f32 iconSize = ImGui::GetFrameHeight();
            const f32 spacing = ImGui::GetStyle().ItemSpacing.x;
            ImGui::SameLine(ImGui::GetWindowContentRegionMax().x - iconSize * 3.0f - spacing * 2.0f);
            bool submeshVisible = renderer.submeshVisible(static_cast<u32>(i));
            if (ImGui::Checkbox("##submeshVisible", &submeshVisible))
            {
                renderer.setSubmeshVisible(static_cast<u32>(i), submeshVisible);
                app().markDirty();
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Visible - off removes this submesh from rendering and "
                                  "shadows");
            ImGui::SameLine(ImGui::GetWindowContentRegionMax().x - iconSize * 2.0f - spacing);
            if (ImGui::Button(ICON_MDI_CROSSHAIRS_GPS, ImVec2(iconSize, iconSize)))
            {
                picked.index = static_cast<s32>(i);
                picked.object = ownerId;
                app().requestFocusObject(ownerId);
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Move the Viewport camera to frame this submesh");

            ImGui::SameLine(ImGui::GetWindowContentRegionMax().x - iconSize);
            ImGui::BeginDisabled(!haveImportedData);
            if (ImGui::Button(ICON_MDI_DELETE, ImVec2(iconSize, iconSize)))
                submeshToDelete = static_cast<s32>(i);
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(haveImportedData
                                      ? "Delete this submesh from the mesh in memory. The file on "
                                        "disk is untouched until Mesh Tools saves it. To hide it "
                                        "reversibly, use the checkbox instead."
                                      : "This mesh was not imported this session, so there is no "
                                        "CPU-side copy to edit. Hide it with the checkbox "
                                        "instead.");
        }
        if (isPicked && picked.justPicked)
        {
            ImGui::SetScrollHereY(0.1f);
            // Consumed - a second click on the very same submesh (a common
            // "wait, which one was that again" re-check) still re-opens and
            // re-scrolls to it instead of silently doing nothing the second
            // time.
            picked.justPicked = false;
        }

        if (open && sharedBy > 1)
            ImGui::TextDisabled(haveImportedData
                                    ? "  shares its material with %u other submeshes - editing "
                                      "it here splits this one off, the rest are untouched"
                                    : "  shares its material with %u other submeshes - this mesh "
                                      "was not imported this session, so editing here changes "
                                      "all of them (reimport via Assets to split instead)",
                                sharedBy - 1);

        if (open)
            app().materialEditSession().track(ownerId, slot, material);

        if (open && MaterialEditor::drawFields(app(), material))
        {
            u32 targetSlot = slot;
            if (sharedBy > 1 && haveImportedData &&
                makeSubmeshMaterialUnique(renderer.mesh(), slot, static_cast<s32>(i)))
            {
                mesh = AssetManager::getSingleton().getMesh(renderer.mesh());
                targetSlot = mesh && i < mesh->submeshes.size() ? mesh->submeshes[i].materialSlot
                                                                : slot;
                // The split moved this edit onto a brand new slot - the
                // snapshot track() armed above still holds what the shared
                // slot looked like before this frame, only its address
                // changes.
                app().materialEditSession().retarget(ownerId, targetSlot);
            }
            renderer.setMaterialOverride(targetSlot, material);
            app().markDirty();
        }
        ImGui::PopID();
    }

    if (submeshToDelete >= 0)
    {
        if (MeshData* data = app().importedMeshData(renderer.mesh()))
        {
            app().recordMeshUndo(renderer.mesh());
            if (AssetManager::getSingleton().removeSubmesh(*data,
                                                           static_cast<u32>(submeshToDelete)))
            {
                // Hidden submeshes are stored as indices into the submesh
                // table, so every one past the deleted entry now names the
                // wrong piece. Cleared rather than remapped: the list is
                // small and getting this subtly wrong hides the wrong
                // geometry with no way to tell.
                renderer.setHiddenSubmeshes({});
                app().applyMeshEdit(renderer.mesh());
                app().markDirty();
                Log::info("InspectorPanel: deleted submesh #%d, %zu left", submeshToDelete,
                          data->submeshes.size());
            }
        }
    }
}

// A Reflection Probe object (Hierarchy > Create > Special Nodes): its own
// capture point, placed wherever it was dropped rather than tied to one
// mesh - a room-sized probe two mirrors in it can both use, each closer to
// it than to the scene's single global one (Scene::resolveNearestProbe()
// picks whichever wins that comparison).
void InspectorPanel::drawReflectionProbe(ReflectionProbe& probeComponent)
{
    EnvironmentProbe& env = probeComponent.probe();

    ImGui::Separator();

    static const int kResolutions[] = {32, 64, 128, 256, 512};
    static const char* kResolutionNames[] = {"32", "64", "128", "256", "512"};
    int resolutionIndex = 2;
    for (int i = 0; i < IM_ARRAYSIZE(kResolutions); ++i)
        if (kResolutions[i] == static_cast<int>(env.resolution()))
            resolutionIndex = i;
    if (ImGui::Combo("Resolution", &resolutionIndex, kResolutionNames,
                     IM_ARRAYSIZE(kResolutionNames)))
    {
        probeComponent.create(static_cast<u32>(kResolutions[resolutionIndex]));
        env.invalidate();
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Per-face size of the captured cubemap. Something small and far away "
                          "does not need the same resolution as the mirror the camera is "
                          "pointed at - 32 for a background prop, 512 for a hero surface.");

    // The box the reflection is treated as living inside - lit.frag re-aims
    // every reflection ray onto its wall, so this is the single control that
    // decides whether a neighbour comes back at its real size or magnified.
    if (ImGui::DragFloat("Influence Radius", &env.influenceRadius, 0.1f, 0.01f, 10000.0f))
        app().markDirty();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How near an object has to be for this probe to be the one it uses.");

    if (ImGui::DragFloat3("Box Extents", &env.extents.x, 0.1f, 0.0f, 10000.0f))
    {
        env.invalidate();
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Zero is a plain mirror of the surroundings. Non-zero projects every "
                          "reflection onto a box that size - only right when a room really is "
                          "there, or nearby things land on the wrong faces.");

    if (ImGui::DragFloat("Probe Intensity", &env.intensity, 0.01f, 0.0f, 4.0f))
        app().markDirty();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Multiplier on the reflection. Drop it to zero to check whether a "
                          "colour is coming from this probe or from somewhere else.");

    int content = static_cast<int>(env.content);
    const char* kContentNames[] = {"Face Colors (debug)", "Sky only", "Sky and World"};
    if (ImGui::Combo("Content", &content, kContentNames, IM_ARRAYSIZE(kContentNames)))
    {
        env.content = static_cast<EnvironmentProbe::Content>(content);
        env.invalidate();
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Face Colors fills each face with a flat colour keyed to its axis - "
                          "the way to tell a broken cubemap orientation from a broken capture.");

    int refresh = static_cast<int>(env.refresh);
    const char* kRefreshNames[] = {"Manual", "Automatic", "Timed"};
    if (ImGui::Combo("Refresh", &refresh, kRefreshNames, IM_ARRAYSIZE(kRefreshNames)))
    {
        env.refresh = static_cast<EnvironmentProbe::Refresh>(refresh);
        env.invalidate();
        app().markDirty();
    }
    if (env.refresh == EnvironmentProbe::Refresh::Timed)
    {
        if (ImGui::DragFloat("Interval", &env.interval, 0.05f, 0.05f, 10.0f, "%.2f s"))
            app().markDirty();
    }

    if (ImGui::Button("Recapture", ImVec2(-FLT_MIN, 0.0f)))
    {
        env.requestCapture();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Six scene renders - not per frame. Anything that moved since the "
                          "last capture is only in the reflection after this.");
    if (env.captureCount() == 0)
        ImGui::TextDisabled("Not captured yet");
    else
        ImGui::TextDisabled("Last capture: %.2f ms (capture #%llu)",
                            static_cast<double>(env.lastCaptureCostMilliseconds()),
                            static_cast<unsigned long long>(env.captureCount()));
}

} // namespace Radion

namespace Radion
{

void InspectorPanel::drawWaypointsComponent(GameObject& object, Waypoints& waypoints)
{
    ImGui::Indent(14.0f);

    ImGui::TextWrapped("Navigation points authored by hand. Positions are local to this object, "
                      "so moving it carries the whole graph.");
    ImGui::Text("Points: %zu", waypoints.pointCount());

    // Dropped at the object's own origin - the gizmo in the viewport is what
    // places it, not a typed coordinate.
    if (ImGui::Button("Add point"))
    {
        app().recordUndo();
        // Dropped at the 3D cursor, in the object's own space - the same
        // place every other "create here" in the editor uses.
        const glm::vec3 local = glm::vec3(glm::inverse(object.globalTransform()) *
                                         glm::vec4(app().cursor3D(), 1.0f));
        app().setSelectedWaypoint(static_cast<s32>(waypoints.addPoint(local)));
        app().markDirty();
    }
    ImGui::SameLine();
    if (ImGui::Button("Clear all"))
    {
        app().recordUndo();
        waypoints.clear();
        app().markDirty();
    }

    static f32 autoLinkRadius = 20.0f;
    ImGui::DragFloat("Auto-link radius", &autoLinkRadius, 0.1f, 0.1f, 500.0f, "%.1f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Links every pair of points closer than this, replacing the current "
                         "links. Hand-editing after it is expected.");
    ImGui::SameLine();
    if (ImGui::Button("Auto-link"))
    {
        app().recordUndo();
        waypoints.autoLink(autoLinkRadius);
        app().markDirty();
    }
    if (ImGui::Button("Clear links"))
    {
        app().recordUndo();
        waypoints.clearLinks();
        app().markDirty();
    }

    s32 removeIndex = -1;
    for (u32 i = 0; i < static_cast<u32>(waypoints.pointCount()); ++i)
    {
        ImGui::PushID(static_cast<int>(i));
        WaypointNode& node = waypoints.point(i);
        char label[64];
        const bool picked = app().selectedWaypoint() == static_cast<s32>(i);
        std::snprintf(label, sizeof(label), "%sPoint %u (%zu links)", picked ? "> " : "  ", i,
                     node.links.size());
        if (ImGui::TreeNode(label))
        {
            // Picking a point is what hands it the viewport's move gizmo.
            if (ImGui::RadioButton("Move with the gizmo", picked))
                app().setSelectedWaypoint(picked ? -1 : static_cast<s32>(i));
            glm::vec3 position = node.position;
            if (ImGui::DragFloat3("Position", &position.x, 0.05f))
            {
                waypoints.setPointPosition(i, position);
                app().markDirty();
            }
            f32 radius = node.radius;
            if (ImGui::DragFloat("Radius", &radius, 0.05f, 0.0f, 100.0f, "%.2f"))
            {
                waypoints.setPointRadius(i, radius);
                app().markDirty();
            }
            if (ImGui::Button("Remove"))
                removeIndex = static_cast<s32>(i);
            ImGui::TreePop();
        }
        ImGui::PopID();
    }
    if (removeIndex >= 0)
    {
        app().recordUndo();
        waypoints.removePoint(static_cast<u32>(removeIndex));
        app().markDirty();
    }

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawNavMeshSurfaceComponent(GameObject& object, NavMeshSurface& surface)
{
    ImGui::Indent(14.0f);

    if (surface.sourceCount() == 0)
        ImGui::TextWrapped("Bakes this object's own mesh into the walkable surface AI navigates. "
                          "The settings describe the agent the surface is built FOR.");
    else
        ImGui::TextWrapped("Bakes the %u Source object(s) below into one walkable surface AI "
                          "navigates - this object's own mesh is not included unless it is "
                          "listed there too. The settings describe the agent the surface is "
                          "built FOR.",
                          surface.sourceCount());

    if (surface.built())
        ImGui::Text("Baked: %zu surface triangles, %.1f ms",
                   surface.navMesh().debugTriangles().size() / 3,
                   static_cast<f64>(surface.lastBuildMilliseconds()));
    else
        ImGui::TextColored(ImVec4(1.0f, 0.55f, 0.4f, 1.0f), "Not baked yet.");

    AI::NavMeshConfig& config = surface.config();
    bool dirty = false;
    dirty |= ImGui::DragFloat("Cell size", &config.cellSize, 0.01f, 0.05f, 2.0f, "%.2f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Voxel width. Smaller hugs the geometry closer and costs more to bake.");
    dirty |= ImGui::DragFloat("Cell height", &config.cellHeight, 0.01f, 0.05f, 2.0f, "%.2f");
    dirty |= ImGui::DragFloat("Agent height", &config.agentHeight, 0.05f, 0.1f, 10.0f, "%.2f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Headroom the agent needs. Anything lower is not walkable.");
    dirty |= ImGui::DragFloat("Agent radius", &config.agentRadius, 0.05f, 0.0f, 5.0f, "%.2f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("The surface is eroded by this, so the agent never clips a wall it "
                         "walks beside.");
    dirty |= ImGui::DragFloat("Max climb", &config.agentMaxClimb, 0.05f, 0.01f, 5.0f, "%.2f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Step height. Two floors only connect when the steps between them are "
                         "under this - otherwise the upper one is an unreachable island.");
    dirty |= ImGui::DragFloat("Max slope", &config.agentMaxSlope, 0.5f, 1.0f, 89.0f, "%.1f deg");
    if (dirty)
        app().markDirty();

    ImGui::SeparatorText("Sources");
    ImGui::TextWrapped("Empty means bake this object's own MeshRenderer, same as before this "
                      "list existed. One or more entries here are baked instead, each through "
                      "its OWN transform, and joined into a single surface - the usual way to "
                      "combine a level's floor, ramps and platforms from separate objects.");

    s32 removeSourceIndex = -1;
    for (u32 i = 0; i < surface.sourceCount(); ++i)
    {
        ImGui::PushID(static_cast<int>(i));
        const u64 sourceId = surface.sourceId(i);
        GameObject* sourceObject = app().scene().findGameObject(sourceId);

        bool clearedSource = false;
        GameObject* offeredSource = drawObjectReferenceSlot(
            "Source", reinterpret_cast<const u8*>(&surface) + i, sourceObject,
            "(unresolved - object was deleted)", clearedSource);
        if (!sourceObject)
            ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f),
                               "id %llu no longer resolves to an object",
                               static_cast<unsigned long long>(sourceId));
        ImGui::SameLine();
        if (ImGui::SmallButton(ICON_MDI_DELETE))
            removeSourceIndex = static_cast<s32>(i);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Remove this source from the list.");

        if (offeredSource)
        {
            // Replaces by removing then re-adding - the edited entry moves
            // to the end of the list, which doesn't matter since build()
            // only unions the geometry, never orders by it.
            app().recordUndo();
            surface.removeSource(i);
            surface.addSource(offeredSource);
            app().markDirty();
        }
        if (clearedSource)
            removeSourceIndex = static_cast<s32>(i);
        ImGui::PopID();
    }
    if (removeSourceIndex >= 0)
    {
        app().recordUndo();
        surface.removeSource(static_cast<u32>(removeSourceIndex));
        app().markDirty();
    }

    bool clearedNewSource = false;
    GameObject* newSource = drawObjectReferenceSlot(
        "Add Source", reinterpret_cast<const u8*>(&surface) + surface.sourceCount(), nullptr,
        "(drag or pick an object to add)", clearedNewSource);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Adds an object with a MeshRenderer as another source for this bake. "
                         "Duplicates and objects already listed are ignored.");
    if (newSource)
    {
        app().recordUndo();
        surface.addSource(newSource);
        app().markDirty();
    }

    ImGui::SeparatorText("Bake");
    glm::vec3 groundSeed = surface.groundSeed();
    ImGui::TextWrapped("Ground seed: only what a walker can actually reach from here survives - "
                      "a flat roof with no stairs down to it passes the same slope test the "
                      "ground does, so without this it stays in the surface as an island.");
    if (ImGui::DragFloat3("##GroundSeed", &groundSeed.x, 0.1f))
    {
        surface.setGroundSeed(groundSeed);
        app().markDirty();
    }
    ImGui::SameLine();
    if (ImGui::Button("Use cursor"))
    {
        surface.setGroundSeed(app().cursor3D());
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Sets the seed to the 3D cursor's current position.");

    if (ImGui::Button("Bake navmesh"))
        surface.build();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Explicit on purpose: baking a large level is slow, and doing it "
                         "silently on load would be paid for at the worst moment.");

    // The baked surface can be written out and read back instead of rebuilt:
    // the scene only ever stores the recipe, so without a file beside it
    // every load pays the whole Recast pipeline again.
    ImGui::SameLine();
    ImGui::BeginDisabled(!surface.built());
    if (ImGui::Button("Save Baked..."))
    {
        mNavMeshSaveTarget = object.id();
        mNavMeshDialog.Open(ImGuiFileDialog::Mode::SaveFile,
                            app().settings().lastSaveDirectory.empty()
                                ? app().assetBrowserRoot()
                                : app().settings().lastSaveDirectory,
                            object.name() + ".rnav");
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Writes the built surface itself - the Detour tile's own bytes - so "
                         "loading it back skips the whole voxelise/contour/poly-mesh pipeline. "
                         "Goes stale if the level mesh changes; bake and save again then.");
    ImGui::SameLine();
    if (ImGui::Button("Load Baked..."))
    {
        mNavMeshSaveTarget = 0;
        mNavMeshLoadTarget = object.id();
        mNavMeshDialog.Open(ImGuiFileDialog::Mode::OpenFile,
                            app().settings().lastOpenDirectory.empty()
                                ? app().assetBrowserRoot()
                                : app().settings().lastOpenDirectory,
                            std::string());
    }
    if (!surface.navDataFile().empty())
        ImGui::TextDisabled("baked file: %s",
                            FileSystem::fileName(surface.navDataFile()).c_str());

    if ((mNavMeshSaveTarget == object.id() || mNavMeshLoadTarget == object.id()) &&
        mNavMeshDialog.Render(app().assetBrowserRoot(), app().assetBrowserRoot(),
                              app().assetBrowserRoot()))
    {
        const ImGuiFileDialog::Result result = mNavMeshDialog.ConsumeResult();
        const bool saving = mNavMeshSaveTarget == object.id();
        mNavMeshSaveTarget = 0;
        mNavMeshLoadTarget = 0;
        if (result.accepted)
        {
            const std::string path = result.path.string();
            if (saving)
            {
                app().settings().lastSaveDirectory = result.path.parent_path().string();
                if (surface.saveNavData(path))
                {
                    Log::info("InspectorPanel: saved navmesh '%s'", path.c_str());
                    app().toasts().success("Saved " + FileSystem::fileName(path));
                    app().markDirty();
                }
                else
                    app().toasts().error("Could not write " + FileSystem::fileName(path));
            }
            else
            {
                app().settings().lastOpenDirectory = result.path.parent_path().string();
                if (surface.loadNavData(path))
                {
                    Log::info("InspectorPanel: loaded navmesh '%s' (%zu surface triangles)",
                              path.c_str(), surface.navMesh().debugTriangles().size() / 3);
                    app().toasts().success("Loaded " + FileSystem::fileName(path));
                    app().markDirty();
                }
                else
                    app().toasts().error("Could not read " + FileSystem::fileName(path));
            }
        }
    }

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawAgentComponent(Agent& agent)
{
    ImGui::Indent(14.0f);

    ImGui::TextWrapped("Steering agent. The settings below tune the vehicle itself; the "
                      "behaviors underneath are what actually decide where it wants to go.");

    AgentType type = agent.type();
    if (ImGui::InputScalar("Type", ImGuiDataType_U32, &type, nullptr, nullptr, "%u"))
    {
        agent.setType(type);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Bit mask other agents sense this one AS: it is tested against their "
                         "enemy mask with a bitwise AND, so give each faction its own bit "
                         "(1, 2, 4, ...) rather than a running count.");

    int groupId = static_cast<int>(agent.groupId());
    if (ImGui::InputInt("Group id", &groupId))
    {
        agent.setGroupId(static_cast<u32>(glm::max(groupId, 0)));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Agents sharing a non-zero id sense each other as flockmates. "
                         "Separation, Alignment and Cohesion only ever act between members of "
                         "the same group, so at 0 - the default - all three do nothing and a "
                         "flock will happily pile into the same spot.");
    if (agent.groupId() == 0 && (agent.behavior(AI::BehaviorType::Separation) ||
                                agent.behavior(AI::BehaviorType::Alignment) ||
                                agent.behavior(AI::BehaviorType::Cohesion)))
        ImGui::TextColored(ImVec4(0.95f, 0.7f, 0.3f, 1.0f),
                          "Group id is 0 - the flocking behaviors below are inert.");

    f32 senseRange = agent.senseRange();
    if (ImGui::SliderFloat("Sense range", &senseRange, 0.0f, 100.0f, "%.2f"))
    {
        agent.setSenseRange(senseRange);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Radius in which other agents are sensed. Everything the flocking "
                         "behaviors react to has to fall inside this first.");

    f32 maxForce = agent.maxForce();
    if (ImGui::SliderFloat("Max velocity change", &maxForce, 0.0f, 50.0f, "%.2f"))
    {
        agent.setMaxForce(maxForce);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Acceleration limit per update, in units/s. Low turns the agent "
                         "sluggish and wide; high lets it snap direction instantly.");

    f32 maxSpeed = agent.maxSpeed();
    if (ImGui::SliderFloat("Max speed", &maxSpeed, 0.0f, 50.0f, "%.2f"))
    {
        agent.setMaxSpeed(maxSpeed);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Hard ceiling on speed, in units/s. The velocity is clamped to this "
                         "after every behavior has had its say.");

    f32 desiredSpeed = agent.desiredSpeed();
    if (ImGui::SliderFloat("Desired speed", &desiredSpeed, 0.0f, 50.0f, "%.2f"))
    {
        agent.setDesiredSpeed(desiredSpeed);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Cruising speed the agent settles at when nothing is pushing it "
                         "faster or slower. Keep it under Max speed.");

    f32 radius = agent.radius();
    if (ImGui::SliderFloat("Radius", &radius, 0.01f, 20.0f, "%.2f"))
    {
        agent.setRadius(radius);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Bounding-sphere radius used for obstacle avoidance and separation. "
                         "Should roughly cover the visible mesh.");

    f32 moveX = agent.moveXScalar();
    f32 moveY = agent.moveYScalar();
    f32 moveZ = agent.moveZScalar();
    bool scalarsChanged = false;
    scalarsChanged |= ImGui::SliderFloat("Move X scalar", &moveX, 0.0f, 1.0f, "%.2f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Per-axis velocity scalar: 0 locks the X axis, 1 leaves it free. "
                         "Above 1 destabilises the integration.");
    scalarsChanged |= ImGui::SliderFloat("Move Y scalar", &moveY, 0.0f, 1.0f, "%.2f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Per-axis velocity scalar: 0 locks the Y axis, 1 leaves it free. "
                         "Locked (0) by default - that is what keeps agents on the ground "
                         "plane instead of drifting up. Above 1 destabilises the integration.");
    scalarsChanged |= ImGui::SliderFloat("Move Z scalar", &moveZ, 0.0f, 1.0f, "%.2f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Per-axis velocity scalar: 0 locks the Z axis, 1 leaves it free. "
                         "Above 1 destabilises the integration.");
    if (scalarsChanged)
    {
        agent.setMoveScalars(moveX, moveY, moveZ);
        app().markDirty();
    }

    f32 yawOffset = agent.modelYawOffset();
    if (ImGui::SliderFloat("Model yaw offset", &yawOffset, -180.0f, 180.0f, "%.0f deg"))
    {
        agent.setModelYawOffset(yawOffset);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Turns the mesh relative to the direction of travel, for a model whose "
                         "own front is not where the engine expects it. A model that flies "
                         "backwards wants 180; one that flies sideways, 90 or -90. Leave at 0 "
                         "for a mesh authored facing forward.");

    ImGui::SeparatorText("Behaviors");
    drawAgentBehaviors(agent);

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawAgentBehaviors(Agent& agent)
{
    ImGui::Text("Behaviors: %zu", agent.behaviorCount());
    ImGui::SameLine();
    if (ImGui::SmallButton(ICON_MDI_PLUS "##AddBehavior"))
        ImGui::OpenPopup("AddBehaviorMenu");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Attach another steering behavior. Several can run at once - each "
                         "one adds its own contribution, weighted by its Gain.");

    if (ImGui::BeginPopup("AddBehaviorMenu"))
    {
        for (u8 i = 0; i < static_cast<u8>(AI::BehaviorType::Count); ++i)
        {
            const AI::BehaviorType type = static_cast<AI::BehaviorType>(i);
            if (!ImGui::MenuItem(AI::BehaviorFactory::name(type)))
                continue;
            app().recordUndo();
            agent.addBehavior(type);
            app().markDirty();
        }
        ImGui::EndPopup();
    }

    ImGui::SameLine();
    if (ImGui::SmallButton(ICON_MDI_DELETE "##ClearBehaviors"))
    {
        app().recordUndo();
        agent.clearBehaviors();
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Removes every behavior, leaving the agent inert.");

    const bool showForces = app().engine().debugShowAIBehaviorForces;
    if (agent.behaviorCount() > 0 && !showForces)
        ImGui::TextDisabled("Turn on Debug > AI Debug > Draw behavior forces to see each "
                            "behavior's share of the steering here.");

    // Removal is deferred to after the loop: dropping one mid-iteration would
    // shift every index still to be drawn.
    AI::Behavior* toRemove = nullptr;
    for (usize i = 0; i < agent.behaviorCount(); ++i)
    {
        AI::Behavior* behavior = agent.behaviorAt(i);
        if (!behavior)
            continue;
        // By index, not by name: two behaviors of the same type would
        // otherwise share every widget id below.
        ImGui::PushID(static_cast<int>(i));
        const bool open = ImGui::TreeNode(behavior->name());
        // How much this behavior alone moved the agent last pass, so the one
        // that dominates is readable here instead of only in the viewport.
        // Only captured while Debug's "Draw behavior forces" is on, hence the
        // dash rather than a stale 0.000 when it is not.
        if (showForces)
        {
            ImGui::SameLine();
            ImGui::TextDisabled("%.3f", glm::length(behavior->lastContribution()));
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Length of this behavior's own contribution to the desired "
                                 "move on the last update - its share of the steering, after "
                                 "Gain. Compare against the other behaviors to see which one "
                                 "is driving the motion.");
        }
        ImGui::SameLine(ImGui::GetWindowContentRegionMax().x - 22.0f);
        if (ImGui::SmallButton(ICON_MDI_DELETE))
            toRemove = behavior;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Remove this behavior");
        if (open)
        {
            if (const char* warning = routingBehaviorWarning(*behavior, app().scene()))
            {
                // TextWrapped, not TextColored: the inspector is narrow and
                // a warning clipped at the panel edge stops being one.
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.65f, 0.2f, 1.0f));
                ImGui::TextWrapped("%s", warning);
                ImGui::PopStyleColor();
            }

            f32 gain = behavior->gain();
            if (ImGui::SliderFloat("Gain", &gain, 0.0f, 10.0f, "%.2f"))
            {
                behavior->setGain(gain);
                app().markDirty();
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Weight of this behavior's contribution against the others. "
                                 "0 mutes it without detaching it - the way to isolate which "
                                 "behavior is producing a motion.");

            for (u32 p = 0; p < behavior->paramCount(); ++p)
            {
                const AI::BehaviorParam& info = behavior->paramInfo(p);
                ImGui::PushID(static_cast<int>(p));
                switch (info.kind)
                {
                case AI::BehaviorParam::Kind::Float:
                {
                    f32 value = behavior->paramFloat(p);
                    if (ImGui::SliderFloat(info.name, &value, info.minValue, info.maxValue,
                                          "%.3f"))
                    {
                        behavior->setParamFloat(p, value);
                        app().markDirty();
                    }
                    break;
                }
                case AI::BehaviorParam::Kind::Int:
                {
                    int value = static_cast<int>(behavior->paramFloat(p));
                    if (ImGui::SliderInt(info.name, &value, static_cast<int>(info.minValue),
                                        static_cast<int>(info.maxValue)))
                    {
                        behavior->setParamFloat(p, static_cast<f32>(value));
                        app().markDirty();
                    }
                    break;
                }
                case AI::BehaviorParam::Kind::Bool:
                {
                    bool value = behavior->paramBool(p);
                    if (ImGui::Checkbox(info.name, &value))
                    {
                        behavior->setParamBool(p, value);
                        app().markDirty();
                    }
                    break;
                }
                case AI::BehaviorParam::Kind::Vec3:
                {
                    glm::vec3 value = behavior->paramVec3(p);
                    if (ImGui::DragFloat3(info.name, &value.x, 0.05f))
                    {
                        behavior->setParamVec3(p, value);
                        app().markDirty();
                    }
                    break;
                }
                }
                if (ImGui::IsItemHovered() && info.tooltip && info.tooltip[0])
                    ImGui::SetTooltip("%s", info.tooltip);
                ImGui::PopID();
            }
            ImGui::TreePop();
        }
        ImGui::PopID();
    }

    if (toRemove)
    {
        app().recordUndo();
        agent.removeBehavior(*toRemove);
        app().markDirty();
    }
}

void InspectorPanel::drawObstacleComponent(Obstacle& obstacle)
{
    static const char* const kShapeNames[] = {"Sphere", "Plane", "Rectangle", "Box"};
    static const char* const kSeenFromNames[] = {"Outside", "Inside", "Both"};

    ImGui::Indent(14.0f);

    ImGui::TextWrapped("Shapes steering agents avoid. The whole list follows this object's "
                      "transform, so the gizmo places the group and each shape's own offset "
                      "and rotation place it inside the group - one object covers a whole "
                      "ruin, several boulders and a trunk, instead of one object per rock.");

    if (ImGui::Button("Add sphere"))
    {
        app().recordUndo();
        obstacle.addSphere(1.0f);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Append a sphere: the cheapest test, and the right fit for a boulder.");
    ImGui::SameLine();
    if (ImGui::Button("Add box"))
    {
        app().recordUndo();
        obstacle.addBox(1.0f, 1.0f, 1.0f);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Append a box: a closed volume, for a wall segment or a crate.");
    ImGui::SameLine();
    if (ImGui::Button("Add rectangle"))
    {
        app().recordUndo();
        obstacle.addRectangle(1.0f, 1.0f);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Append a rectangle: a flat quad, one face with no thickness.");
    ImGui::SameLine();
    if (ImGui::Button("Add plane"))
    {
        app().recordUndo();
        obstacle.addPlane();
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Append a plane: an infinite half-space, for a ground or a boundary.");

    const u32 shapeCount = obstacle.shapeCount();
    if (shapeCount == 0)
        ImGui::TextDisabled("No shapes: this obstacle steers nobody.");

    // Cached before the loop: removing inside it would shift every later
    // index, so at most one removal is applied after the list is drawn.
    u32 shapeToRemove = shapeCount;

    for (u32 i = 0; i < shapeCount; ++i)
    {
        ImGui::PushID(static_cast<int>(i));

        ObstacleShapeDesc desc = obstacle.shapeDesc(i);
        bool changed = false;

        char label[64];
        std::snprintf(label, sizeof(label), "%u: %s", i, kShapeNames[static_cast<int>(desc.shape)]);
        const bool open = ImGui::TreeNodeEx(label, ImGuiTreeNodeFlags_DefaultOpen);

        ImGui::SameLine(ImGui::GetContentRegionAvail().x - 40.0f);
        if (ImGui::SmallButton(ICON_MDI_DELETE "##removeShape"))
            shapeToRemove = i;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Remove this shape from the list.");

        if (open)
        {
            int shape = static_cast<int>(desc.shape);
            if (ImGui::Combo("Shape", &shape, kShapeNames, IM_ARRAYSIZE(kShapeNames)))
            {
                desc.shape = static_cast<ObstacleShape>(shape);
                changed = true;
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Sphere is the cheapest test; Plane is an infinite half-space; "
                                 "Rectangle is a flat quad; Box is a closed volume. The other "
                                 "shapes' sizes are kept, so switching back restores them.");

            switch (desc.shape)
            {
            case ObstacleShape::Sphere:
                changed |= ImGui::SliderFloat("Radius", &desc.radius, 0.01f, 100.0f, "%.2f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Sphere radius, in world units, around this shape's offset.");
                break;
            case ObstacleShape::Plane:
                ImGui::TextDisabled("The plane is infinite: only its offset and rotation "
                                   "matter, not a size.");
                break;
            case ObstacleShape::Rectangle:
                changed |= ImGui::SliderFloat("Width", &desc.width, 0.01f, 100.0f, "%.2f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Extent along this shape's local X axis.");
                changed |= ImGui::SliderFloat("Height", &desc.height, 0.01f, 100.0f, "%.2f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Extent along this shape's local Y axis.");
                break;
            case ObstacleShape::Box:
                changed |= ImGui::SliderFloat("Width", &desc.width, 0.01f, 100.0f, "%.2f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Extent along this shape's local X axis.");
                changed |= ImGui::SliderFloat("Height", &desc.height, 0.01f, 100.0f, "%.2f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Extent along this shape's local Y axis.");
                changed |= ImGui::SliderFloat("Depth", &desc.depth, 0.01f, 100.0f, "%.2f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Extent along this shape's local Z axis.");
                break;
            }

            changed |= ImGui::DragFloat3("Offset", &desc.offset.x, 0.05f);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Where this shape sits inside the object, in the object's own "
                                 "local axes. Zero puts it on the object's origin.");

            // Euler degrees is what gets typed by hand; the desc keeps the
            // quaternion, so the angles are rebuilt from it every frame and
            // an equivalent set of angles may come back after a drag.
            glm::vec3 eulerDegrees = glm::degrees(glm::eulerAngles(desc.rotation));
            if (ImGui::DragFloat3("Rotation", &eulerDegrees.x, 0.5f))
            {
                desc.rotation = glm::quat(glm::radians(eulerDegrees));
                changed = true;
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("How this shape is turned inside the object, in degrees, "
                                 "around the object's own local axes.");

            int seenFrom = static_cast<int>(desc.seenFrom);
            if (ImGui::Combo("Seen from", &seenFrom, kSeenFromNames, IM_ARRAYSIZE(kSeenFromNames)))
            {
                desc.seenFrom = static_cast<AI::ObstacleSeenFrom>(seenFrom);
                changed = true;
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Which side of this shape is solid. Outside: a solid chunk in "
                                 "clear space. Inside: clear space enclosed by solid, so agents "
                                 "are kept in. Both: a hollow shell. It is per shape, so a solid "
                                 "boulder and a hollow room can share one object.");

            ImGui::TreePop();
        }

        if (changed)
        {
            obstacle.setShapeDesc(i, desc);
            app().markDirty();
        }

        ImGui::PopID();
    }

    if (shapeToRemove < shapeCount)
    {
        app().recordUndo();
        obstacle.removeShape(shapeToRemove);
        app().markDirty();
    }

    ImGui::Unindent(14.0f);
}

namespace
{
const char* ragdollPartLabel(Physics::RagdollPart part)
{
    switch (part)
    {
    case Physics::RagdollPart::Hips: return "Hips";
    case Physics::RagdollPart::Head: return "Head";
    case Physics::RagdollPart::LeftUpperArm: return "Left Upper Arm";
    case Physics::RagdollPart::LeftLowerArm: return "Left Lower Arm";
    case Physics::RagdollPart::RightUpperArm: return "Right Upper Arm";
    case Physics::RagdollPart::RightLowerArm: return "Right Lower Arm";
    case Physics::RagdollPart::LeftUpperLeg: return "Left Upper Leg";
    case Physics::RagdollPart::LeftLowerLeg: return "Left Lower Leg";
    case Physics::RagdollPart::RightUpperLeg: return "Right Upper Leg";
    case Physics::RagdollPart::RightLowerLeg: return "Right Lower Leg";
    default: return "(none)";
    }
}

// The four parts build() joints to their parent with a HingeJoint (elbows,
// knees) rather than a free PointJoint - see isLowerLimb() in Ragdoll.cpp.
// Duplicated here as a plain enum comparison, not a reimplementation of any
// solving logic: it only decides which fields this inspector shows.
bool ragdollPartIsHinge(Physics::RagdollPart part)
{
    return part == Physics::RagdollPart::LeftLowerArm || part == Physics::RagdollPart::RightLowerArm ||
          part == Physics::RagdollPart::LeftLowerLeg || part == Physics::RagdollPart::RightLowerLeg;
}

// Every other resolved part except Hips - the unjointed root - is jointed to
// its parent with a ConeTwistJoint; see the same isLowerLimb() split in
// Ragdoll.cpp.
bool ragdollPartIsConeTwist(Physics::RagdollPart part)
{
    return !ragdollPartIsHinge(part) && part != Physics::RagdollPart::Hips;
}
} // namespace

void InspectorPanel::drawRagdollComponent(GameObject& object, Ragdoll& ragdoll)
{
    ImGui::Indent(14.0f);

    ragdoll.ensureBuilt();

    // A different object (or the same one losing its Ragdoll) took over the
    // Inspector since last frame - the viewport gizmo's own idea of which
    // part is being edited has to drop with it, the same reason
    // AnimationPanel clears animationPoseTarget() on a selection change.
    if (mRagdollObjectId != object.id())
    {
        mRagdollObjectId = object.id();
        app().ragdollPartTarget() = EditorApplication::RagdollPartTarget();
    }

    // One line answering the question the viewport gizmo cannot: it draws
    // every resolved part's placement from the live animated pose whether or
    // not physics is actually running (Ragdoll::previewPart(), Ragdoll.cpp) -
    // so the parts sitting in the right place proves nothing about whether
    // this ragdoll ever entered the simulation. This is the one place that
    // does.
    if (!ragdoll.active())
    {
        ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.3f, 1.0f),
                           "Not simulating - the viewport preview above tracks the animated pose, "
                           "not physics.");
        if (!object.active() || !ragdoll.Component::active())
            ImGui::TextColored(
                ImVec4(1.0f, 0.75f, 0.3f, 1.0f),
                "This component is Disabled (see the checkbox above) - Activate On Start and "
                "script calls to activate() are both skipped while it stays off.");
        else if (!ragdoll.physics().valid())
            ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f),
                               "Not built: no Animator/skeleton resolved a single tracked bone.");
        else if (!ragdoll.activateOnStart())
            ImGui::TextDisabled(
                "Activate On Start is off - nothing will activate this ragdoll at Play unless a "
                "script calls Ragdoll.activate().");
    }
    else
        ImGui::TextColored(ImVec4(0.4f, 0.9f, 0.4f, 1.0f), "Simulating.");

    if (Physics::RigidBody* siblingBody = object.getComponent<Physics::RigidBody>();
        siblingBody && !siblingBody->isImplicit())
    {
        ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.3f, 1.0f),
                           "This object also has its own RigidBody component - the ragdoll builds "
                           "and drives its own ten bodies and never reads this one. Left Dynamic "
                           "with no shape, it falls under gravity with no collision every Play and "
                           "drags this object down with it; remove it unless something else needs "
                           "it.");
    }

    bool activateOnStart = ragdoll.activateOnStart();
    if (ImGui::Checkbox("Activate On Start", &activateOnStart))
    {
        ragdoll.setActivateOnStart(activateOnStart);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Activate the ragdoll from this object's first simulated update, with "
                         "no script needed - what lets a death pose be tested from Play alone.");

    u32 collisionMask = ragdoll.collisionMask();
    if (ImGui::InputScalar("Collision Mask", ImGuiDataType_U32, &collisionMask, nullptr, nullptr,
                           "%08X", ImGuiInputTextFlags_CharsHexadecimal))
    {
        ragdoll.setCollisionMask(collisionMask);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Bitmask of the group(s) every part of this ragdoll is allowed to "
                         "collide with.");

    f32 totalMass = ragdoll.physics().totalMass();
    if (ImGui::DragFloat("Total Mass", &totalMass, 0.5f, 10.0f, 300.0f, "%.1f kg"))
    {
        ragdoll.physics().setTotalMass(totalMass);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Kilograms for the WHOLE ragdoll - an average adult human (75) by "
                         "default. Shared out over the ten parts by a fixed anatomical table "
                         "(Winter, 2009), not by shape volume: a cartoon model with an oversized "
                         "head still gets a realistic head mass, which is what keeps the joint "
                         "mass ratios a solver can actually converge on regardless of the model's "
                         "own proportions. Each part's Mass below is this times its own fixed "
                         "share; only this one number needs changing to make the whole ragdoll "
                         "heavier or lighter.");

    if (ragdoll.active())
    {
        if (ImGui::Button("Deactivate", ImVec2(-FLT_MIN, 0.0f)))
            ragdoll.deactivate();
    }
    else if (ImGui::Button("Activate", ImVec2(-FLT_MIN, 0.0f)))
        ragdoll.activate();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Only takes effect while the scene is simulating (Play): the editor's "
                         "own frame does not step physics, so an activated ragdoll just sits "
                         "wherever the animation last left it until Play runs.");

    const u32 resolvedCount = ragdoll.physics().resolvedCount();
    constexpr u32 partCount = static_cast<u32>(Physics::RagdollPart::Count);
    ImGui::TextDisabled("%u/%u parts resolved against the Animator's skeleton.", resolvedCount,
                       partCount);
    if (resolvedCount < partCount)
        ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.3f, 1.0f),
                           "Unresolved parts below have no bone yet - pick one by hand or leave "
                           "them out of the ragdoll.");

    ImGui::Separator();
    for (u32 i = 0; i < partCount; ++i)
        drawRagdollPart(object, ragdoll, static_cast<Physics::RagdollPart>(i));

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawRagdollPart(GameObject&, Ragdoll& ragdoll, Physics::RagdollPart part)
{
    static const char* const kShapeKindNames[] = {"Capsule", "Box", "Sphere"};

    const Skeleton* skeleton = ragdoll.skeleton();
    Physics::Ragdoll& physics = ragdoll.physics();
    Physics::Ragdoll::PartProfile& profile = physics.profile(part);
    const bool resolved = physics.resolved(part);
    const u32 partIndex = static_cast<u32>(part);

    ImGui::PushID(static_cast<int>(partIndex));
    const bool isTarget = app().ragdollPartTarget().part == static_cast<s32>(partIndex);
    ImGuiTreeNodeFlags headerFlags = ImGuiTreeNodeFlags_None;
    if (isTarget)
        headerFlags |= ImGuiTreeNodeFlags_Selected;
    if (!resolved)
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.75f, 0.3f, 1.0f));
    const std::string headerLabel =
        std::string(ragdollPartLabel(part)) + (resolved ? "" : " (unresolved)");
    const bool open = ImGui::CollapsingHeader(headerLabel.c_str(), headerFlags);
    if (!resolved)
        ImGui::PopStyleColor();
    // A plain click on the header - open or not - is what a viewport pick
    // does too: it arms this part as the gizmo/selection target without
    // requiring the section to also be expanded.
    if (ImGui::IsItemClicked(ImGuiMouseButton_Left) && !ImGui::IsItemToggledOpen())
        app().ragdollPartTarget().part = static_cast<s32>(partIndex);
    if (!open)
    {
        ImGui::PopID();
        return;
    }

    ImGui::Indent(10.0f);

    ImGui::TextUnformatted("Bone");
    ImGui::SameLine();
    const std::string boneName = profile.boneName.empty() ? std::string("(none)") : profile.boneName;
    if (ImGui::Button((boneName + "##select_ragdoll_bone").c_str(), ImVec2(-FLT_MIN, 0.0f)))
    {
        mBoneFilter[0] = '\0';
        mRagdollBonePickTarget = static_cast<s32>(partIndex);
        ImGui::OpenPopup("Select Ragdoll Bone");
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("The bone build() resolved (or the one picked here by hand) that this "
                         "part's RigidBody tracks.");

    ImGui::SetNextWindowSize(ImVec2(340.0f, 420.0f), ImGuiCond_Appearing);
    if (mRagdollBonePickTarget == static_cast<s32>(partIndex) &&
        ImGui::BeginPopup("Select Ragdoll Bone"))
    {
        ImGui::SetNextItemWidth(-FLT_MIN);
        if (ImGui::IsWindowAppearing())
            ImGui::SetKeyboardFocusHere();
        ImGui::InputTextWithHint("##ragdoll_bone_filter", ICON_MDI_MAGNIFY " Filter", mBoneFilter,
                                 sizeof(mBoneFilter));
        ImGui::Separator();
        if (skeleton)
        {
            ImGui::BeginChild("##ragdoll_bone_tree", ImVec2(0.0f, 0.0f), false,
                              ImGuiWindowFlags_HorizontalScrollbar);
            bool picked = false;
            s32 pickedBone = -1;
            drawBoneTree(*skeleton, -1, physics.boneIndex(part), mBoneFilter, picked, pickedBone);
            ImGui::EndChild();
            if (picked)
            {
                app().recordUndo();
                ragdoll.assignBone(part, pickedBone);
                app().markDirty();
                ImGui::CloseCurrentPopup();
            }
        }
        else
            ImGui::TextDisabled("No Animator/skeleton bound to this object.");
        ImGui::EndPopup();
    }

    if (!resolved)
    {
        ImGui::Unindent(10.0f);
        ImGui::PopID();
        return;
    }

    ImGui::TextUnformatted("Parent");
    ImGui::SameLine();
    const Physics::RagdollPart currentParent = physics.parentOf(part);
    const bool hasOverride = physics.parentOverride(part) != Physics::RagdollPart::Count;
    std::string parentLabel = currentParent == Physics::RagdollPart::Count
        ? std::string("(root)")
        : std::string(ragdollPartLabel(currentParent));
    if (hasOverride)
        parentLabel += " (manual)";
    if (ImGui::Button((parentLabel + "##select_ragdoll_parent").c_str(), ImVec2(-FLT_MIN, 0.0f)))
    {
        mRagdollParentPickTarget = static_cast<s32>(partIndex);
        ImGui::OpenPopup("Select Ragdoll Parent");
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Which part's RigidBody this one is jointed to. Auto-derived from the "
                         "skeleton's own bone hierarchy; only a genuine ancestor bone's part can "
                         "be picked here by hand.");
    if (mRagdollParentPickTarget == static_cast<s32>(partIndex) &&
        ImGui::BeginPopup("Select Ragdoll Parent"))
    {
        if (ImGui::Selectable("(auto)", !hasOverride))
        {
            app().recordUndo();
            ragdoll.setParentOverride(part, Physics::RagdollPart::Count);
            app().markDirty();
            ImGui::CloseCurrentPopup();
        }
        for (u32 j = 0; j < static_cast<u32>(Physics::RagdollPart::Count); ++j)
        {
            const auto candidate = static_cast<Physics::RagdollPart>(j);
            if (candidate == part || !physics.resolved(candidate))
                continue;
            const bool isCurrent = hasOverride && physics.parentOverride(part) == candidate;
            if (ImGui::Selectable(ragdollPartLabel(candidate), isCurrent))
            {
                app().recordUndo();
                if (!ragdoll.setParentOverride(part, candidate))
                    Log::warning("InspectorPanel: '%s' is not an ancestor of '%s' in this "
                                "skeleton", ragdollPartLabel(candidate), ragdollPartLabel(part));
                else
                    app().markDirty();
                ImGui::CloseCurrentPopup();
            }
        }
        ImGui::EndPopup();
    }

    int shapeKindIndex = static_cast<int>(profile.shapeKind);
    if (ImGui::Combo("Shape", &shapeKindIndex, kShapeKindNames, IM_ARRAYSIZE(kShapeKindNames)))
    {
        app().recordUndo();
        profile.shapeKind = static_cast<Physics::Ragdoll::ShapeKind>(shapeKindIndex);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Collision/visual shape activate() builds this part's RigidBody with. "
                         "Takes effect next Activate.");

    if (ImGui::DragFloat("Size Scale", &profile.sizeScale, 0.01f, 0.1f, 3.0f, "%.2f"))
        app().markDirty();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Scales the shape's own dimensions, derived from the bone segment's "
                         "length - 1.0 keeps build()'s proportions.");

    switch (profile.shapeKind)
    {
    case Physics::Ragdoll::ShapeKind::Box:
        if (ImGui::DragFloat3("Box Half Extents", glm::value_ptr(profile.boxHalfExtents), 0.005f,
                              0.01f, 2.0f, "%.3f"))
            app().markDirty();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Reserved for a future fixed-size box override - today activate() "
                             "still derives the box from Size Scale and the bone length.");
        break;
    case Physics::Ragdoll::ShapeKind::Sphere:
        if (ImGui::DragFloat("Sphere Radius", &profile.sphereRadius, 0.002f, 0.005f, 1.0f, "%.3f"))
            app().markDirty();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Reserved for a future fixed-size sphere override - today "
                             "activate() still derives the radius from Size Scale and the bone "
                             "length.");
        break;
    case Physics::Ragdoll::ShapeKind::Capsule:
    default:
        if (ImGui::DragFloat("Capsule Radius", &profile.capsuleRadius, 0.002f, 0.005f, 0.5f, "%.3f"))
            app().markDirty();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Reserved for a future fixed-size capsule override - today "
                             "activate() still derives the radius from Size Scale and the bone "
                             "length.");
        break;
    }

    if (ImGui::DragFloat3("Local Offset", glm::value_ptr(profile.localOffset), 0.002f, -1.0f, 1.0f,
                         "%.3f"))
        app().markDirty();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Shifts the shape away from the bone segment's midpoint, in the body's "
                         "own frame (Y runs along the bone) - the viewport gizmo's Translate "
                         "handle on this part edits the same value.");

    glm::vec3 localEuler = glm::degrees(glm::eulerAngles(profile.localRotation));
    if (ImGui::DragFloat3("Local Rotation", glm::value_ptr(localEuler), 0.5f, -180.0f, 180.0f,
                         "%.1f deg"))
    {
        profile.localRotation = glm::normalize(glm::quat(glm::radians(localEuler)));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Extra rotation on top of the bone segment's own orientation - the "
                         "viewport gizmo's Rotate handle on this part edits the same value.");

    ImGui::BeginDisabled();
    f32 mass = profile.mass;
    ImGui::DragFloat("Mass", &mass, 0.0f, 0.0f, 0.0f, "%.3f kg");
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Read-only: this part's fixed anatomical share (Winter, 2009) of the "
                         "Ragdoll's own Total Mass, above - not this shape's volume, which is why "
                         "a stylised model's own proportions never push a joint's two masses into "
                         "a ratio the solver cannot converge on. Change Total Mass to scale every "
                         "part together; the ten shares themselves are fixed.");

    ImGui::BeginDisabled();
    f32 density = profile.density;
    ImGui::DragFloat("Implied Density", &density, 0.0f, 0.0f, 0.0f, "%.0f kg/m^3");
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Read-only: Mass divided by this part's current shape volume - not used "
                         "for anything, only reported. Flesh-and-bone is roughly 1000 kg/m^3; a "
                         "part reading far outside 200-3000 here means its Shape/Size Scale above "
                         "disagrees with what its anatomical Mass expects (too small/large a "
                         "collider for how heavy this part actually is), worth a second look even "
                         "though the simulated mass itself stays correct either way.");

    if (ragdollPartIsHinge(part))
    {
        ImGui::Separator();
        ImGui::TextUnformatted("Hinge Limits");
        f32 minAngleDeg = glm::degrees(profile.hingeMinAngle);
        f32 maxAngleDeg = glm::degrees(profile.hingeMaxAngle);
        bool changed = false;
        if (ImGui::DragFloat("Min Angle", &minAngleDeg, 0.5f, -180.0f, 180.0f, "%.1f deg"))
            changed = true;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("How far this joint (an elbow or knee) can bend past straight "
                             "before the HingeJoint stops it.");
        if (ImGui::DragFloat("Max Angle", &maxAngleDeg, 0.5f, -180.0f, 180.0f, "%.1f deg"))
            changed = true;
        if (changed)
        {
            profile.hingeMinAngle = glm::radians(glm::min(minAngleDeg, maxAngleDeg));
            profile.hingeMaxAngle = glm::radians(glm::max(minAngleDeg, maxAngleDeg));
            app().markDirty();
        }
    }
    else if (ragdollPartIsConeTwist(part))
    {
        ImGui::Separator();
        ImGui::TextUnformatted("Cone/Twist Limits");
        f32 swingYDeg = glm::degrees(profile.swingLimitY);
        f32 swingZDeg = glm::degrees(profile.swingLimitZ);
        bool changed = false;
        if (ImGui::DragFloat("Swing Half-Angle Y", &swingYDeg, 0.5f, 0.0f, 180.0f, "%.1f deg"))
            changed = true;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Half-angle of the swing cone around the joint's Y axis - how far "
                             "this limb can swing that way before the ConeTwistJoint stops it. "
                             "180 is unlimited.");
        if (ImGui::DragFloat("Swing Half-Angle Z", &swingZDeg, 0.5f, 0.0f, 180.0f, "%.1f deg"))
            changed = true;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Half-angle of the swing cone around the joint's Z axis. Different "
                             "from the Y half-angle, the cone is an ellipse rather than a circle - "
                             "a shoulder swings further forward/back than side to side, for "
                             "instance. 180 is unlimited.");
        if (changed)
        {
            profile.swingLimitY = glm::radians(glm::clamp(swingYDeg, 0.0f, 180.0f));
            profile.swingLimitZ = glm::radians(glm::clamp(swingZDeg, 0.0f, 180.0f));
            app().markDirty();
        }

        f32 twistMinDeg = glm::degrees(profile.twistMinAngle);
        f32 twistMaxDeg = glm::degrees(profile.twistMaxAngle);
        bool twistChanged = false;
        if (ImGui::DragFloat("Twist Min Angle", &twistMinDeg, 0.5f, -180.0f, 180.0f, "%.1f deg"))
            twistChanged = true;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("How far this limb can rotate about its own long axis, negative "
                             "direction, before the ConeTwistJoint stops it.");
        if (ImGui::DragFloat("Twist Max Angle", &twistMaxDeg, 0.5f, -180.0f, 180.0f, "%.1f deg"))
            twistChanged = true;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Same, positive direction.");
        if (twistChanged)
        {
            profile.twistMinAngle = glm::radians(glm::min(twistMinDeg, twistMaxDeg));
            profile.twistMaxAngle = glm::radians(glm::max(twistMinDeg, twistMaxDeg));
            app().markDirty();
        }
    }

    if (physics.active())
    {
        ImGui::Separator();
        ImGui::TextUnformatted("Live (while simulating)");
        const Physics::RigidBody* body = physics.body(part);
        const f32 angularSpeed = body ? glm::length(body->angularVelocity()) : 0.0f;
        // Not a hard cutoff, just where a settling ragdoll's own parts tend
        // to sit once they've stopped fighting their joints - see the report
        // this went in with (densities/iterations investigation) for what a
        // climbing, never-decaying number here looks like instead.
        constexpr f32 kSettledAngularSpeed = 2.0f;
        ImVec4 speedColor = angularSpeed > kSettledAngularSpeed
            ? ImVec4(1.0f, 0.45f, 0.3f, 1.0f)
            : ImVec4(0.6f, 0.85f, 0.6f, 1.0f);
        ImGui::TextColored(speedColor, "Angular Speed: %.2f rad/s", angularSpeed);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("|angularVelocity()| of this part's live RigidBody. Should decay "
                             "toward zero as the ragdoll settles - a value that keeps climbing "
                             "frame over frame, instead, is the solver diverging: check this "
                             "part's Mass/Implied Density above and this joint's limits before "
                             "raising iterations further.");
    }

    ImGui::Unindent(10.0f);
    ImGui::PopID();
}

void InspectorPanel::drawSoftBodyComponent(SoftBody& softBody)
{
    static const char* const kPinModeNames[] = {"None", "TopRow", "Corners", "HeightThreshold",
                                                "Anchors"};
    static const char* const kBendTypeNames[] = {"None", "Distance", "Dihedral"};

    ImGui::Indent(14.0f);

    ImGui::TextWrapped("Drapes the owner's own MeshRenderer mesh with Position-Based-Dynamics "
                      "cloth - a curtain, cape or tablecloth from a file (Mesh Tools' Extract "
                      "to GameObject) or a primitive such as a Plane. Give a primitive enough "
                      "segments: every vertex is a particle, and a 1x1 plane is two triangles. "
                      "Rebuild reads the object's CURRENT position and rotation as the rest "
                      "pose - move the object first, then Rebuild. Once built the cloth "
                      "simulates in world space and does not follow the object any further, "
                      "same as any physics body.");

    f32 totalMass = softBody.totalMass();
    if (ImGui::DragFloat("Total Mass", &totalMass, 0.05f, 0.001f, 1000.0f, "%.3f kg"))
    {
        softBody.setTotalMass(totalMass);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("TOTAL kilograms for the whole cloth, not per particle - a dense grid "
                         "shares this out thin unless it is raised to match. Live: only "
                         "redistributes mass, no Rebuild needed.");

    f32 structuralCompliance = softBody.structuralCompliance();
    if (ImGui::DragFloat("Structural Compliance", &structuralCompliance, 1.0e-7f, 0.0f, 1.0e-3f,
                        "%.8f"))
    {
        softBody.setStructuralCompliance(structuralCompliance);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How much the edges of the cloth stretch under load - lower is "
                         "stiffer, 0 is inextensible. Needs Rebuild: compliance bakes into rest "
                         "lengths measured from the cloth's CURRENT shape, so changing it live "
                         "would re-baseline a drape already in progress instead of stiffening "
                         "it.");

    f32 bendCompliance = softBody.bendCompliance();
    if (ImGui::DragFloat("Bend Compliance", &bendCompliance, 1.0e-6f, 0.0f, 1.0e-2f, "%.8f"))
    {
        softBody.setBendCompliance(bendCompliance);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How much the cloth resists folding - lower is stiffer paper, higher "
                         "is limp silk. Heavy fabric needs BOTH a higher Total Mass and a "
                         "stiffer compliance: raising mass alone against a soft constraint only "
                         "sags further. Needs Rebuild, same reason as Structural Compliance.");

    int bendTypeIndex = static_cast<int>(softBody.bendType());
    if (ImGui::Combo("Bend Type", &bendTypeIndex, kBendTypeNames, IM_ARRAYSIZE(kBendTypeNames)))
    {
        softBody.setBendType(static_cast<Physics::SoftBody::BendType>(bendTypeIndex));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("None: no bend resistance, folds completely limp. Distance: a "
                         "constraint across each shared edge's diagonal - approximate but stable "
                         "in a crumpled pile. Dihedral: the true angle between triangles, folds "
                         "more naturally but can trap in degenerate poses without self "
                         "collision. Needs Rebuild.");

    f32 damping = softBody.damping();
    if (ImGui::DragFloat("Damping", &damping, 0.001f, 0.0f, 1.0f, "%.4f"))
    {
        softBody.setDamping(damping);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Fraction of velocity RETAINED per second (not per-frame, and not a "
                         "0-1 dial on \"how much damping\") - 1 keeps all of it and never "
                         "settles, lower settles faster. 0.9 still oscillates for seconds; the "
                         "curtain default of 0.05 is what actually stops swinging instead of "
                         "reading as permanent wind.");

    f32 maxLinearVelocity = softBody.maxLinearVelocity();
    if (ImGui::DragFloat("Max Linear Velocity", &maxLinearVelocity, 0.5f, 0.0f, 1000.0f, "%.1f"))
    {
        softBody.setMaxLinearVelocity(maxLinearVelocity);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Speed cap per particle, matching Jolt's soft-body safety limit - "
                         "keeps a badly-configured cloth from launching itself into orbit.");

    f32 collisionMargin = softBody.collisionMargin();
    if (ImGui::DragFloat("Collision Margin", &collisionMargin, 0.001f, 0.0f, 1.0f, "%.4f"))
    {
        softBody.setCollisionMargin(collisionMargin);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Kept off a collider's surface by this much, so the cloth does not "
                         "shimmer with its own thickness against whatever it rests on.");

    glm::vec3 gravity = softBody.gravity();
    if (ImGui::DragFloat3("Gravity", &gravity.x, 0.05f))
    {
        softBody.setGravity(gravity);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Acceleration applied to every free particle every substep.");

    int substeps = static_cast<int>(softBody.substeps());
    if (ImGui::DragInt("Substeps", &substeps, 1.0f, 1, 32))
    {
        softBody.setSubsteps(static_cast<u32>(substeps));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How many slices the fixed physics step is split into - each predicted, "
                         "projected once and read back. More is stiffer and costlier, not more "
                         "accurate the way iterating the same step would be.");

    bool useLongRangeAttachments = softBody.useLongRangeAttachments();
    if (ImGui::Checkbox("Long Range Attachments", &useLongRangeAttachments))
    {
        softBody.setUseLongRangeAttachments(useLongRangeAttachments);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("One extra constraint per free particle to the pinned particle "
                         "nearest it, capping how far it can stretch from its anchor even under "
                         "extreme stress - keeps a hanging cloth from rubber-banding. Needs "
                         "Rebuild.");
    if (useLongRangeAttachments)
    {
        f32 lraMultiplier = softBody.lraMultiplier();
        if (ImGui::DragFloat("LRA Multiplier", &lraMultiplier, 0.005f, 1.0f, 2.0f, "%.3f"))
        {
            softBody.setLraMultiplier(lraMultiplier);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("How much slack the long-range attachment allows over the "
                             "measured distance - 1 is none, higher lets it stretch further "
                             "before the cap engages. Needs Rebuild.");
    }

    glm::vec3 wind = softBody.wind();
    if (ImGui::DragFloat3("Wind", &wind.x, 0.05f))
    {
        softBody.setWind(wind);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("A constant force added on top of gravity every substep - live, no "
                         "Rebuild needed, so a script can gust it during Play.");

    bool collideWithWorld = softBody.collideWithWorld();
    if (ImGui::Checkbox("Collide With World", &collideWithWorld))
    {
        softBody.setCollideWithWorld(collideWithWorld);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Whether particles test against the scene's rigid bodies - off drapes "
                         "under gravity/wind alone and costs less.");

    bool twoWayCoupling = softBody.twoWayCoupling();
    if (ImGui::Checkbox("Two Way Coupling", &twoWayCoupling))
    {
        softBody.setTwoWayCoupling(twoWayCoupling);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Pushes back on any DYNAMIC body this cloth lands on, instead of only "
                         "reading its velocity for friction - a heavy cloth dropped on a light "
                         "crate moves it. Static and kinematic colliders are unaffected either "
                         "way. Costs one effective-mass solve per particle-vs-dynamic-body "
                         "contact per substep, plus one deferred velocity write per touched body "
                         "per step - leave off for a decorative cloth over static geometry.");

    bool useVolumeConstraint = softBody.useVolumeConstraint();
    if (ImGui::Checkbox("Volume Constraint", &useVolumeConstraint))
    {
        softBody.setUseVolumeConstraint(useVolumeConstraint);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Holds the mesh's enclosed volume near a target instead of only its "
                         "edges/bends - what turns a shell into a balloon or a rubber ball. Only "
                         "takes effect on a CLOSED mesh (every edge shared by exactly two "
                         "triangles); an open cloth refuses with a warning instead of gaining "
                         "volume by accident. Needs Rebuild.");
    if (useVolumeConstraint)
    {
        f32 volumeCompliance = softBody.volumeCompliance();
        if (ImGui::DragFloat("Volume Compliance", &volumeCompliance, 1.0e-7f, 0.0f, 1.0e-3f,
                            "%.8f"))
        {
            softBody.setVolumeCompliance(volumeCompliance);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("How much the enclosed volume is allowed to deviate under load - "
                             "lower is stiffer, 0 holds it exactly. Needs Rebuild, same reason as "
                             "Structural Compliance: baked against the CURRENT volume.");

        f32 pressure = softBody.pressure();
        if (ImGui::DragFloat("Pressure", &pressure, 0.01f, 0.0f, 5.0f, "%.3f"))
        {
            softBody.setPressure(pressure);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Multiplies the rest volume the constraint targets - 1 holds "
                             "today's volume, above inflates like a balloon being filled, below "
                             "collapses it inward. Live: no Rebuild needed.");

        if (softBody.hasVolumeConstraint())
            ImGui::Text("Volume: %.4f / %.4f", softBody.currentVolume(), softBody.restVolume());
        else
            ImGui::TextDisabled("Volume: inactive - mesh was not closed at the last Rebuild.");
    }

    int pinModeIndex = static_cast<int>(softBody.pinMode());
    if (ImGui::Combo("Pin Mode", &pinModeIndex, kPinModeNames, IM_ARRAYSIZE(kPinModeNames)))
    {
        softBody.setPinMode(static_cast<SoftBody::PinMode>(pinModeIndex));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("None: nothing held, the cloth falls freely. TopRow: every particle "
                         "within Pin Epsilon of the highest point - a curtain rod. Corners: the "
                         "four extreme XZ corners - a tablecloth. HeightThreshold: everything "
                         "above Height Threshold. Anchors: the top row hung between the Left "
                         "and Right objects below, laid out along the line joining them every "
                         "frame - a cape between two shoulders, a curtain between two rail "
                         "ends that move. Needs Rebuild.");
    if (softBody.pinMode() == SoftBody::PinMode::TopRow ||
        softBody.pinMode() == SoftBody::PinMode::Anchors)
    {
        f32 pinEpsilon = softBody.pinEpsilon();
        if (ImGui::DragFloat("Pin Epsilon", &pinEpsilon, 0.0001f, 0.0f, 1.0f, "%.5f"))
        {
            softBody.setPinEpsilon(pinEpsilon);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("How close to the highest particle's Y counts as \"the top row\". "
                             "Needs Rebuild.");
    }
    if (softBody.pinMode() == SoftBody::PinMode::HeightThreshold)
    {
        f32 heightThreshold = softBody.heightThreshold();
        if (ImGui::DragFloat("Height Threshold", &heightThreshold, 0.05f))
        {
            softBody.setHeightThreshold(heightThreshold);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("World Y above which a particle is pinned. Needs Rebuild.");
    }
    if (softBody.pinMode() == SoftBody::PinMode::Anchors)
    {
        ImGui::TextWrapped("The two objects the top row hangs between. Any object works, still "
                          "or moving; for a cape, two markers on the character's shoulders.");
        bool clearedLeft = false;
        GameObject* offeredLeft =
            drawObjectReferenceSlot("Left Anchor", &softBody, softBody.leftAnchor(),
                                    "(drag or pick the left object)", clearedLeft);
        if (offeredLeft || clearedLeft)
        {
            app().recordUndo();
            softBody.setLeftAnchor(offeredLeft);
            app().markDirty();
        }
        bool clearedRight = false;
        GameObject* offeredRight = drawObjectReferenceSlot(
            "Right Anchor", reinterpret_cast<const u8*>(&softBody) + 1, softBody.rightAnchor(),
            "(drag or pick the right object)", clearedRight);
        if (offeredRight || clearedRight)
        {
            app().recordUndo();
            softBody.setRightAnchor(offeredRight);
            app().markDirty();
        }
        if (!softBody.leftAnchor() || !softBody.rightAnchor())
            ImGui::TextColored(ImVec4(1.0f, 0.55f, 0.3f, 1.0f),
                               "Both anchors are needed, then Rebuild.");
    }

    bool simulateInEditor = softBody.simulateInEditor();
    if (ImGui::Checkbox("Simulate In Editor", &simulateInEditor))
    {
        softBody.setSimulateInEditor(simulateInEditor);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Drapes while the level is being placed too, not only in Play. Off by "
                         "default: the editor's own frame does not step rigid-body physics "
                         "either, and a cloth left simulating would drape once and then sit "
                         "stale until Play.");

    if (ImGui::Button("Rebuild", ImVec2(-FLT_MIN, 0.0f)))
        softBody.rebuild();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Applies every compliance/pin/mass change above by re-baking rest "
                         "lengths and pins from the cloth's CURRENT shape - the drape in "
                         "progress keeps its pose, only the constraints change.");
    if (ImGui::Button("Reset", ImVec2(-FLT_MIN, 0.0f)))
        softBody.reset();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Puts the cloth back at its imported rest pose and rebuilds from "
                         "there - use this to start the drape over, Rebuild to keep it going "
                         "with new settings.");

    ImGui::TextDisabled(softBody.valid() ? "Valid"
                                         : "Invalid: this object's MeshRenderer has no mesh "
                                           "that can be rebuilt on the CPU (file or primitive).");
    ImGui::Text("Particles: %u  Constraints: %u  Pinned: %u", softBody.particleCount(),
               softBody.constraintCount(), softBody.pinnedCount());

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawMorphRendererComponent(MorphRenderer& renderer)
{
    ImGui::Indent(14.0f);

    ImGui::TextWrapped("Drives the owner's own MeshRenderer mesh from per-vertex (MD2/MD3-style) "
                      "keyframes - one full position+normal set per frame instead of a skeleton. "
                      "Keyframes are set by code (setKeyframes()) until the MD2/MD3 loaders "
                      "exist; an empty set here means nothing has been loaded yet.");

    const u32 frameCount = renderer.keyframes().frameCount();
    const usize vertexCount = renderer.keyframes().vertexCount();
    ImGui::Text("Frames: %u  Vertices: %zu  Tags: %zu", frameCount, vertexCount,
               renderer.tags().names.size());
    if (frameCount == 0)
    {
        ImGui::TextDisabled("No keyframes set - nothing to play or preview.");
        ImGui::Unindent(14.0f);
        return;
    }

    bool animationEnabled = renderer.animationEnabled();
    if (ImGui::Checkbox("Animate", &animationEnabled))
    {
        renderer.setAnimationEnabled(animationEnabled);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Off freezes the current pose - the next Seek still moves it, but "
                         "onUpdate() stops advancing the clip automatically. Same idea as "
                         "SkinnedMeshInstance's own animation-enabled flag, for scrubbing without "
                         "the next frame overwriting the drag.");

    ImGui::TextUnformatted("Clips");
    for (const auto& [name, clip] : renderer.animator().clips())
    {
        ImGui::PushID(name.c_str());
        const bool isCurrent = renderer.animator().currentClip() == name;
        if (ImGui::Selectable((name + (isCurrent ? " (playing)" : "")).c_str(), isCurrent))
            renderer.play(name);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Frames %d-%d at %.1f fps, %s. Click to crossfade into this clip "
                             "over 0.15s.",
                             clip.first, clip.last, clip.fps, clip.loop ? "looping" : "one-shot");
        ImGui::PopID();
    }
    if (renderer.animator().clips().empty())
        ImGui::TextDisabled("No clips registered - add_clip() from script, or the MD3 "
                            "animation.cfg once the loader exists.");

    f32 time = renderer.animator().time();
    if (ImGui::DragFloat("Scrub", &time, 0.01f, 0.0f, static_cast<f32>(frameCount), "%.2f s"))
    {
        renderer.seek(time);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Forces the current clip to this exact time, dropping any crossfade in "
                         "progress - what a scrub bar wants, unlike letting playback keep "
                         "advancing underneath the drag.");

    if (ImGui::Button("Stop", ImVec2(-FLT_MIN, 0.0f)))
        renderer.setAnimationEnabled(false);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Freezes playback at the current pose - same as unchecking Animate.");

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawTagAttachmentComponent(TagAttachment& attachment)
{
    ImGui::Indent(14.0f);

    MorphRenderer* renderer = attachment.renderer();
    GameObject* rendererOwner = renderer ? renderer->owner() : nullptr;
    ImGui::TextUnformatted("Morph Renderer");
    ImGui::SameLine();
    bool clearedRenderer = false;
    GameObject* offered = drawObjectReferenceSlot("MorphRenderer", &attachment, rendererOwner,
                                                  "(drag or pick a MorphRenderer object)",
                                                  clearedRenderer);
    if (offered)
    {
        if (MorphRenderer* offeredRenderer = offered->getComponent<MorphRenderer>())
        {
            app().recordUndo();
            const std::string tag = attachment.tagName().empty() && !offeredRenderer->tags().names.empty()
                                        ? offeredRenderer->tags().names[0]
                                        : attachment.tagName();
            attachment.bind(offeredRenderer, tag);
            app().markDirty();
        }
        else
            Log::warning("InspectorPanel: '%s' has no MorphRenderer component",
                        offered->name().c_str());
    }
    if (clearedRenderer)
    {
        app().recordUndo();
        attachment.unbind();
        app().markDirty();
        ImGui::Unindent(14.0f);
        return;
    }

    if (!renderer || renderer->tags().names.empty())
    {
        ImGui::TextDisabled("Target has no tags yet.");
        ImGui::Unindent(14.0f);
        return;
    }

    const std::string& currentTag = attachment.tagName();
    ImGui::TextUnformatted("Tag");
    ImGui::SameLine();
    if (ImGui::BeginCombo("##select_tag", currentTag.empty() ? "(none)" : currentTag.c_str()))
    {
        for (const std::string& name : renderer->tags().names)
        {
            const bool selected = name == currentTag;
            if (ImGui::Selectable(name.c_str(), selected))
            {
                app().recordUndo();
                attachment.bind(renderer, name);
                app().markDirty();
            }
        }
        ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Which named attachment point of the target's per-frame tag set this "
                         "object rides - re-evaluated every frame from the target's currently "
                         "blended pose.");

    ImGui::Unindent(14.0f);
}

// Front left, front right, rear left, rear right, then repeating - the order
// a car is wired in. A plain default-constructed WheelSetup would put every
// wheel on the origin as a non-steering rear one, so four clicks produced
// four wheels in the same spot and a car that could not turn.
static Vehicle::WheelSetup defaultWheelSetup(u32 index)
{
    Vehicle::WheelSetup setup;
    const bool front = (index % 4u) < 2u;
    const bool left = (index % 2u) == 0u;
    setup.connectionLocal = glm::vec3(left ? 0.8f : -0.8f, -0.2f, front ? 1.3f : -1.3f);
    setup.isFrontWheel = front;
    setup.steers = front;
    setup.powered = !front;
    setup.brakes = true;
    return setup;
}

void InspectorPanel::drawVehicleComponent(GameObject& object, Vehicle& vehicle)
{
    ImGui::Indent(14.0f);

    vehicle.ensureBuilt();

    if (Physics::RigidBody* body = object.getComponent<Physics::RigidBody>())
    {
        if (body->bodyType() != Physics::BodyType::Dynamic)
            ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.3f, 1.0f),
                               "The chassis RigidBody is not Dynamic - a vehicle needs a body free "
                               "to fall and accelerate.");
    }
    else
        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f),
                           "No RigidBody on this object - add one to give the vehicle a chassis to "
                           "drive.");

    ImGui::Text("Speed: %.1f km/h", vehicle.speedKmh());

    f32 maxEngineForce = vehicle.maxEngineForce();
    if (ImGui::DragFloat("Max Engine Force", &maxEngineForce, 10.0f, 0.0f, 20000.0f, "%.0f N"))
    {
        app().recordUndo();
        vehicle.setMaxEngineForce(maxEngineForce);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Force at full Throttle, split across every wheel with Powered on. "
                         "setThrottle(1) drives every powered wheel at this force.");

    f32 maxBrakeForce = vehicle.maxBrakeForce();
    if (ImGui::DragFloat("Max Brake Force", &maxBrakeForce, 10.0f, 0.0f, 20000.0f, "%.0f N"))
    {
        app().recordUndo();
        vehicle.setMaxBrakeForce(maxBrakeForce);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Braking force at full Brake, applied to every wheel with Brakes on.");

    f32 maxSteerAngleDegrees = glm::degrees(vehicle.maxSteerAngle());
    if (ImGui::DragFloat("Max Steer Angle", &maxSteerAngleDegrees, 0.5f, 0.0f, 60.0f, "%.1f deg"))
    {
        app().recordUndo();
        vehicle.setMaxSteerAngle(glm::radians(maxSteerAngleDegrees));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Steering lock at full Steer, applied to every wheel with Steers on.");

    f32 maxSpeedKmh = vehicle.maxSpeedKmh();
    if (ImGui::DragFloat("Max Speed", &maxSpeedKmh, 1.0f, 0.0f, 500.0f, "%.0f km/h"))
    {
        app().recordUndo();
        vehicle.setMaxSpeedKmh(maxSpeedKmh);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("0 = no limit. Above this speed, in whichever direction is already that "
                         "fast, the engine stops pushing harder - it does not brake, so the car "
                         "still coasts down naturally and can still throttle the other way.");

    f32 autoThrottle = vehicle.autoThrottle();
    if (ImGui::DragFloat("Auto Throttle", &autoThrottle, 0.01f, -1.0f, 1.0f))
    {
        app().recordUndo();
        vehicle.setAutoThrottle(autoThrottle);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Applied by itself every step while Playing, with no script needed - 0 "
                         "turns it off, negative reverses. A setThrottle() call still wins for the "
                         "step it runs in.");

    ImGui::Separator();
    ImGui::Text("Wheels: %u", vehicle.wheelCount());

    s32 removeIndex = -1;
    s32 duplicateIndex = -1;
    for (u32 i = 0; i < vehicle.wheelCount(); ++i)
        drawVehicleWheel(vehicle, i, removeIndex, duplicateIndex);
    if (removeIndex >= 0)
    {
        app().recordUndo();
        vehicle.removeWheel(static_cast<u32>(removeIndex));
        app().markDirty();
    }
    else if (duplicateIndex >= 0)
    {
        app().recordUndo();
        // Mirrored on X: a wheel is authored one side at a time, and an exact
        // copy would sit inside the one it came from.
        Vehicle::WheelSetup copy = vehicle.wheelSetup(static_cast<u32>(duplicateIndex));
        copy.connectionLocal.x = -copy.connectionLocal.x;
        copy.visualObjectId = 0;
        vehicle.addWheel(copy);
        app().markDirty();
    }

    if (ImGui::Button(ICON_MDI_PLUS " Add Wheel", ImVec2(-FLT_MIN, 0.0f)))
    {
        app().recordUndo();
        vehicle.addWheel(defaultWheelSetup(vehicle.wheelCount()));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Appends a wheel laid out in the usual car order - front left, front "
                         "right, rear left, rear right - so four clicks give a drivable set "
                         "instead of four wheels stacked on the origin. Adjust Connection Local "
                         "and the Visual Object below to match the actual chassis.");

    if (ImGui::Button("Reset Suspension", ImVec2(-FLT_MIN, 0.0f)))
        vehicle.resetSuspension();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Snaps every wheel's suspension back to rest length - clears whatever "
                         "compression a hard landing or a stuck raycast left behind.");

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawVehicleWheel(Vehicle& vehicle, u32 index, s32& removeIndex,
                                     s32& duplicateIndex)
{
    Vehicle::WheelSetup& setup = vehicle.wheelSetup(index);

    ImGui::PushID(static_cast<int>(index));
    const std::string headerLabel = "Wheel " + std::to_string(index) +
        (setup.isFrontWheel ? " (front)" : " (rear)");
    // TreeNode, not CollapsingHeader: a header spans the whole line and eats
    // the click meant for the delete button drawn on top of its right edge.
    const bool open = ImGui::TreeNode(headerLabel.c_str());
    ImGui::SameLine(ImGui::GetWindowContentRegionMax().x - 46.0f);
    if (ImGui::SmallButton(ICON_MDI_CONTENT_COPY))
        duplicateIndex = static_cast<s32>(index);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Append a copy of this wheel, mirrored to the other side of the "
                         "chassis - the usual way to build a pair.");
    ImGui::SameLine(ImGui::GetWindowContentRegionMax().x - 22.0f);
    if (ImGui::SmallButton(ICON_MDI_DELETE))
        removeIndex = static_cast<s32>(index);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Remove this wheel");
    if (!open)
    {
        ImGui::PopID();
        return;
    }

    ImGui::Indent(10.0f);
    bool dirty = false;

    dirty |= ImGui::DragFloat3("Connection Local", &setup.connectionLocal.x, 0.01f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Where the suspension attaches to the chassis, in the object's own "
                         "space - the corner of the chassis box this wheel hangs from.");
    dirty |= ImGui::DragFloat3("Direction Local", &setup.directionLocal.x, 0.01f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Suspension travel axis, in chassis space - (0,-1,0) for a wheel that "
                         "compresses straight down.");
    dirty |= ImGui::DragFloat3("Axle Local", &setup.axleLocal.x, 0.01f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("The wheel's spin axis, in chassis space - (-1,0,0) for a wheel that "
                         "spins around the chassis X axis.");
    dirty |= ImGui::DragFloat("Rest Length", &setup.restLength, 0.005f, 0.0f, 5.0f, "%.3f m");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Suspension length with no load - the raycast's own length before any "
                         "compression.");
    dirty |= ImGui::DragFloat("Radius", &setup.radius, 0.005f, 0.01f, 2.0f, "%.3f m");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Wheel radius - added to Rest Length for the full suspension raycast, "
                         "and what the viewport gizmo's circle is sized from.");

    if (ImGui::Checkbox("Front Wheel", &setup.isFrontWheel))
        dirty = true;
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Cosmetic/authoring flag only - RaycastVehicle treats every wheel the "
                         "same regardless; steers/powered/brakes below are what actually matter.");
    ImGui::SameLine();
    if (ImGui::Checkbox("Steers", &setup.steers))
        dirty = true;
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("This wheel turns with the Steer input, scaled by Max Steer Angle.");
    ImGui::SameLine();
    if (ImGui::Checkbox("Powered", &setup.powered))
        dirty = true;
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Engine force reaches this wheel, scaled by Max Engine Force.");
    ImGui::SameLine();
    if (ImGui::Checkbox("Brakes", &setup.brakes))
        dirty = true;
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Brake force reaches this wheel, scaled by Max Brake Force.");

    bool clearedVisual = false;
    Scene* scene = vehicle.owner() ? vehicle.owner()->scene() : nullptr;
    GameObject* visualObject =
        (scene && setup.visualObjectId != 0) ? scene->findGameObject(setup.visualObjectId) : nullptr;
    GameObject* offeredVisual = drawObjectReferenceSlot(
        "Visual Object", reinterpret_cast<const u8*>(&vehicle) + 2 + index, visualObject,
        "(none - physics-only wheel)", clearedVisual);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("The child mesh this wheel drives every frame (position and rotation, "
                         "from the raycast result) - leave empty for a merged mesh with no "
                         "separate wheel objects.");
    if (offeredVisual)
    {
        app().recordUndo();
        setup.visualObjectId = offeredVisual->id();
        app().markDirty();
    }
    if (clearedVisual)
    {
        app().recordUndo();
        setup.visualObjectId = 0;
        app().markDirty();
    }

    ImGui::Separator();
    ImGui::TextDisabled("Suspension tuning");

    dirty |= ImGui::DragFloat("Stiffness", &setup.stiffness, 0.05f, 0.0f, 100.0f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Spring constant - higher resists compression harder and rides stiffer.");
    dirty |= ImGui::DragFloat("Damping Compression", &setup.dampingCompression, 0.01f, 0.0f, 10.0f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Damping while the spring is being compressed (hitting a bump).");
    dirty |= ImGui::DragFloat("Damping Relaxation", &setup.dampingRelaxation, 0.01f, 0.0f, 10.0f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Damping while the spring is extending back out (leaving a bump) - "
                         "usually a bit higher than Damping Compression so the car does not "
                         "bounce back up as hard as it went down.");
    dirty |= ImGui::DragFloat("Friction Slip", &setup.frictionSlip, 0.05f, 0.0f, 50.0f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Tire grip - higher resists sliding harder, both forward (traction) and "
                         "sideways (cornering).");
    dirty |= ImGui::DragFloat("Roll Influence", &setup.rollInfluence, 0.01f, 0.0f, 2.0f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How much this wheel's lateral force rolls the chassis. Low keeps a car "
                         "planted through a fast corner; a motorcycle wants this near 1 so the "
                         "roll moment is real at the contact height.");
    dirty |= ImGui::DragFloat("Max Suspension Travel", &setup.maxSuspensionTravelCm, 1.0f, 0.0f,
                              2000.0f, "%.0f cm");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Hard limit on how far the suspension can compress, in centimeters.");
    dirty |= ImGui::DragFloat("Max Suspension Force", &setup.maxSuspensionForce, 50.0f, 0.0f,
                              50000.0f, "%.0f N");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Hard cap on the spring force this wheel can push back with, regardless "
                         "of how far it is compressed.");

    if (dirty)
    {
        app().recordUndo();
        vehicle.markDirty();
        app().markDirty();
    }

    if (const Physics::RaycastVehicle* physics = vehicle.physics(); physics && index < physics->wheelCount())
    {
        const Physics::RaycastVehicle::Wheel& live = physics->wheel(index);
        ImGui::Separator();
        ImGui::TextDisabled("Live (while simulating)");
        ImGui::Text("In Contact: %s", live.inContact ? "yes" : "no");
        ImGui::Text("Suspension Length: %.3f m", live.suspensionLength);
        ImGui::Text("Skid Info: %.3f", live.skidInfo);
        ImGui::Text("Suspension Force: %.1f N", live.suspensionForce);
    }

    ImGui::Unindent(10.0f);
    ImGui::TreePop();
    ImGui::PopID();
}

void InspectorPanel::drawMotorcycleComponent(GameObject& object, Motorcycle& motorcycle)
{
    ImGui::Indent(14.0f);

    motorcycle.ensureBuilt();

    if (Physics::RigidBody* body = object.getComponent<Physics::RigidBody>())
    {
        if (body->bodyType() != Physics::BodyType::Dynamic)
            ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.3f, 1.0f),
                               "The chassis RigidBody is not Dynamic - a motorcycle needs a body "
                               "free to fall and accelerate.");

        if (body->canSleep())
        {
            ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.3f, 1.0f),
                               "The chassis will fall asleep once it settles - a sleeping body is "
                               "skipped by the solver entirely, so the lean controller stops "
                               "righting it and the bike falls over.");
            ImGui::SameLine();
            if (ImGui::SmallButton(ICON_MDI_WRENCH " Disable Sleeping"))
            {
                app().recordUndo();
                body->setCanSleep(false);
                app().markDirty();
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Calls RigidBody::setCanSleep(false) on the chassis, same as "
                                 "the reference bike fixture - the lean controller must run every "
                                 "step the bike is upright, whether it is moving or not.");
        }

        if (body->angularDamping() < 0.9f)
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.5f, 1.0f),
                               "Angular Damping is low (%.2f) - a motorcycle wants it near 1.0, "
                               "like the reference bike fixture, or the chassis oscillates "
                               "instead of settling into its lean.",
                               static_cast<double>(body->angularDamping()));
    }
    else
        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f),
                           "No RigidBody on this object - add one to give the motorcycle a "
                           "chassis to drive.");

    ImGui::Text("Speed: %.1f km/h", motorcycle.speedKmh());
    ImGui::Text("Lean Angle: %.1f deg", glm::degrees(motorcycle.currentLeanAngle()));

    f32 maxEngineForce = motorcycle.maxEngineForce();
    if (ImGui::DragFloat("Max Engine Force", &maxEngineForce, 10.0f, 0.0f, 20000.0f, "%.0f N"))
    {
        app().recordUndo();
        motorcycle.setMaxEngineForce(maxEngineForce);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Force at full Throttle, applied to the rear wheel. setThrottle(1) "
                         "drives the rear wheel at this force.");

    f32 maxBrakeForce = motorcycle.maxBrakeForce();
    if (ImGui::DragFloat("Max Brake Force", &maxBrakeForce, 10.0f, 0.0f, 20000.0f, "%.0f N"))
    {
        app().recordUndo();
        motorcycle.setMaxBrakeForce(maxBrakeForce);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Braking force at full Brake, applied to both wheels.");

    f32 maxSteerAngleDegrees = glm::degrees(motorcycle.maxSteerAngle());
    if (ImGui::DragFloat("Max Steer Angle", &maxSteerAngleDegrees, 0.5f, 0.0f, 60.0f, "%.1f deg"))
    {
        app().recordUndo();
        motorcycle.setMaxSteerAngle(glm::radians(maxSteerAngleDegrees));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Steering lock at full Steer, before the lean controller's "
                         "countersteer limit clamps it further at speed.");

    f32 casterAngleDegrees = glm::degrees(motorcycle.casterAngle());
    if (ImGui::DragFloat("Caster Angle", &casterAngleDegrees, 0.5f, 0.0f, 89.0f, "%.1f deg"))
    {
        app().recordUndo();
        motorcycle.setCasterAngle(glm::radians(casterAngleDegrees));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Angle between the steering axis and straight up, like a real bike's "
                         "raked fork - feeds the countersteer geometry the lean controller "
                         "solves every step.");

    f32 maxSpeedKmh = motorcycle.maxSpeedKmh();
    if (ImGui::DragFloat("Max Speed", &maxSpeedKmh, 1.0f, 0.0f, 500.0f, "%.0f km/h"))
    {
        app().recordUndo();
        motorcycle.setMaxSpeedKmh(maxSpeedKmh);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("0 = no limit. Above this speed, in whichever direction is already that "
                         "fast, the engine stops pushing harder - it does not brake, so the bike "
                         "still coasts down naturally and can still throttle the other way.");

    f32 autoThrottle = motorcycle.autoThrottle();
    if (ImGui::DragFloat("Auto Throttle", &autoThrottle, 0.01f, -1.0f, 1.0f))
    {
        app().recordUndo();
        motorcycle.setAutoThrottle(autoThrottle);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Applied by itself every step while Playing, with no script needed - 0 "
                         "turns it off, negative reverses. A setThrottle() call still wins for the "
                         "step it runs in.");

    ImGui::Separator();
    ImGui::TextDisabled("Lean controller");

    bool leanEnabled = motorcycle.leanControllerEnabled();
    if (ImGui::Checkbox("Lean Controller Enabled", &leanEnabled))
    {
        app().recordUndo();
        motorcycle.setLeanControllerEnabled(leanEnabled);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Off lets the bike fall over like an inverted pendulum with nothing "
                         "balancing it - a crash, a kickstand moment. Toggle off to see the raw "
                         "RaycastVehicle underneath with no lean assist.");

    f32 maxLeanAngleDegrees = glm::degrees(motorcycle.maxLeanAngle());
    if (ImGui::DragFloat("Max Lean Angle", &maxLeanAngleDegrees, 0.5f, 0.0f, 89.0f, "%.1f deg"))
    {
        app().recordUndo();
        motorcycle.setMaxLeanAngle(glm::radians(maxLeanAngleDegrees));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Hard cap on lean either side of upright, and what the countersteer "
                         "limit on Max Steer Angle is derived from at speed.");

    f32 leanSpringConstant = motorcycle.leanSpringConstant();
    if (ImGui::DragFloat("Lean Spring Constant", &leanSpringConstant, 10.0f, 0.0f, 50000.0f))
    {
        app().recordUndo();
        motorcycle.setLeanSpringConstant(leanSpringConstant);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How hard the angular impulse pulls the chassis toward its target "
                         "lean each step - higher snaps upright faster but can overshoot.");

    f32 leanSpringDamping = motorcycle.leanSpringDamping();
    if (ImGui::DragFloat("Lean Spring Damping", &leanSpringDamping, 5.0f, 0.0f, 20000.0f))
    {
        app().recordUndo();
        motorcycle.setLeanSpringDamping(leanSpringDamping);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Resists the chassis's own roll rate - higher settles the lean spring "
                         "without oscillating.");

    f32 leanSpringIntegrationCoefficient = motorcycle.leanSpringIntegrationCoefficient();
    if (ImGui::DragFloat("Lean Spring Integration", &leanSpringIntegrationCoefficient, 1.0f, 0.0f,
                        10000.0f))
    {
        app().recordUndo();
        motorcycle.setLeanSpringIntegrationCoefficient(leanSpringIntegrationCoefficient);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Accumulates the lean error over time like the I term of a PID - "
                         "corrects a steady-state lean the spring and damping alone settle "
                         "short of.");

    f32 leanSpringIntegrationDecay = motorcycle.leanSpringIntegrationCoefficientDecay();
    if (ImGui::DragFloat("Lean Integration Decay", &leanSpringIntegrationDecay, 0.1f, 0.0f, 50.0f))
    {
        app().recordUndo();
        motorcycle.setLeanSpringIntegrationCoefficientDecay(leanSpringIntegrationDecay);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How fast the accumulated lean error bleeds off while a wheel is off "
                         "the ground - keeps a jump from leaving a stale integral behind on "
                         "landing.");

    f32 leanSmoothingFactor = motorcycle.leanSmoothingFactor();
    if (ImGui::SliderFloat("Lean Smoothing Factor", &leanSmoothingFactor, 0.0f, 1.0f))
    {
        app().recordUndo();
        motorcycle.setLeanSmoothingFactor(leanSmoothingFactor);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Low-pass filter on the target lean direction read from the wheels' "
                         "ground impulses - higher is smoother but slower to react.");

    ImGui::Separator();
    ImGui::Text("Wheels");

    drawMotorcycleWheel(motorcycle, true);
    drawMotorcycleWheel(motorcycle, false);

    if (ImGui::Button("Reset Suspension", ImVec2(-FLT_MIN, 0.0f)))
        motorcycle.resetSuspension();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Snaps both wheels' suspension back to rest length - clears whatever "
                         "compression a hard landing or a stuck raycast left behind.");

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawMotorcycleWheel(Motorcycle& motorcycle, bool front)
{
    Motorcycle::WheelSetup& setup = front ? motorcycle.frontWheel() : motorcycle.rearWheel();
    const u32 index = front ? 0 : 1;

    ImGui::PushID(front ? "front_wheel" : "rear_wheel");
    const std::string headerLabel = front ? "Front Wheel (steers)" : "Rear Wheel (drives)";
    const bool open = ImGui::CollapsingHeader(headerLabel.c_str());
    if (!open)
    {
        ImGui::PopID();
        return;
    }

    ImGui::Indent(10.0f);
    bool dirty = false;

    dirty |= ImGui::DragFloat3("Connection Local", &setup.connectionLocal.x, 0.01f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Where the suspension attaches to the chassis, in the object's own "
                         "space - the corner of the chassis box this wheel hangs from.");
    dirty |= ImGui::DragFloat3("Direction Local", &setup.directionLocal.x, 0.01f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Suspension travel axis, in chassis space - (0,-1,0) for a wheel that "
                         "compresses straight down.");
    dirty |= ImGui::DragFloat3("Axle Local", &setup.axleLocal.x, 0.01f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("The wheel's spin axis, in chassis space - (-1,0,0) for a wheel that "
                         "spins around the chassis X axis.");
    dirty |= ImGui::DragFloat("Rest Length", &setup.restLength, 0.005f, 0.0f, 5.0f, "%.3f m");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Suspension length with no load - the raycast's own length before any "
                         "compression.");
    dirty |= ImGui::DragFloat("Radius", &setup.radius, 0.005f, 0.01f, 2.0f, "%.3f m");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Wheel radius - added to Rest Length for the full suspension raycast, "
                         "and what the viewport gizmo's circle is sized from.");

    bool clearedVisual = false;
    Scene* scene = motorcycle.owner() ? motorcycle.owner()->scene() : nullptr;
    GameObject* visualObject =
        (scene && setup.visualObjectId != 0) ? scene->findGameObject(setup.visualObjectId) : nullptr;
    GameObject* offeredVisual = drawObjectReferenceSlot(
        "Visual Object", reinterpret_cast<const u8*>(&motorcycle) + 2 + index, visualObject,
        "(none - physics-only wheel)", clearedVisual);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("The child mesh this wheel drives every frame (position and rotation, "
                         "from the raycast result) - leave empty for a merged mesh with no "
                         "separate wheel objects.");
    if (offeredVisual)
    {
        app().recordUndo();
        setup.visualObjectId = offeredVisual->id();
        app().markDirty();
    }
    if (clearedVisual)
    {
        app().recordUndo();
        setup.visualObjectId = 0;
        app().markDirty();
    }

    ImGui::Separator();
    ImGui::TextDisabled("Suspension tuning");

    dirty |= ImGui::DragFloat("Stiffness", &setup.stiffness, 0.05f, 0.0f, 100.0f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Spring constant - higher resists compression harder and rides stiffer.");
    dirty |= ImGui::DragFloat("Damping Compression", &setup.dampingCompression, 0.01f, 0.0f, 10.0f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Damping while the spring is being compressed (hitting a bump).");
    dirty |= ImGui::DragFloat("Damping Relaxation", &setup.dampingRelaxation, 0.01f, 0.0f, 10.0f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Damping while the spring is extending back out (leaving a bump) - "
                         "usually a bit higher than Damping Compression so the bike does not "
                         "bounce back up as hard as it went down.");
    dirty |= ImGui::DragFloat("Friction Slip", &setup.frictionSlip, 0.05f, 0.0f, 50.0f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Tire grip - higher resists sliding harder, both forward (traction) and "
                         "sideways (cornering).");
    dirty |= ImGui::DragFloat("Roll Influence", &setup.rollInfluence, 0.01f, 0.0f, 2.0f);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How much this wheel's lateral force rolls the chassis. A motorcycle "
                         "wants this near 1 so the roll moment is real at the contact height - "
                         "the lean controller balances against exactly that torque.");
    dirty |= ImGui::DragFloat("Max Suspension Travel", &setup.maxSuspensionTravelCm, 1.0f, 0.0f,
                              2000.0f, "%.0f cm");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Hard limit on how far the suspension can compress, in centimeters.");
    dirty |= ImGui::DragFloat("Max Suspension Force", &setup.maxSuspensionForce, 50.0f, 0.0f,
                              50000.0f, "%.0f N");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Hard cap on the spring force this wheel can push back with, regardless "
                         "of how far it is compressed.");

    if (dirty)
    {
        app().recordUndo();
        motorcycle.markDirty();
        app().markDirty();
    }

    if (const Physics::RaycastVehicle* physics = motorcycle.physics();
        physics && index < physics->wheelCount())
    {
        const Physics::RaycastVehicle::Wheel& live = physics->wheel(index);
        ImGui::Separator();
        ImGui::TextDisabled("Live (while simulating)");
        ImGui::Text("In Contact: %s", live.inContact ? "yes" : "no");
        ImGui::Text("Suspension Length: %.3f m", live.suspensionLength);
        ImGui::Text("Skid Info: %.3f", live.skidInfo);
        ImGui::Text("Suspension Force: %.1f N", live.suspensionForce);
    }

    ImGui::Unindent(10.0f);
    ImGui::PopID();
}

void InspectorPanel::drawSkidMarksComponent(GameObject& object, SkidMarks& skidMarks)
{
    ImGui::Indent(14.0f);

    Vehicle* vehicle = object.getComponent<Vehicle>();
    Motorcycle* motorcycle = vehicle ? nullptr : object.getComponent<Motorcycle>();
    const Physics::RaycastVehicle* physics =
        vehicle ? vehicle->physics() : (motorcycle ? motorcycle->physics() : nullptr);

    if (!vehicle && !motorcycle)
        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f),
                           "No Vehicle or Motorcycle on this object - SkidMarks reads wheel "
                           "contacts from one of those, and does nothing without it.");
    else
        ImGui::Text("Reading wheels from: %s", vehicle ? "Vehicle" : "Motorcycle");

    f32 width = skidMarks.width();
    if (ImGui::DragFloat("Width", &width, 0.005f, 0.01f, 1.0f, "%.3f m"))
    {
        app().recordUndo();
        skidMarks.setWidth(width);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Mark width across the tire's contact patch, in meters - about a "
                         "tire's own width is the usual starting point.");

    f32 slipThreshold = skidMarks.slipThreshold();
    if (ImGui::DragFloat("Slip Threshold", &slipThreshold, 0.01f, 0.0f, 1.0f))
    {
        app().recordUndo();
        skidMarks.setSlipThreshold(slipThreshold);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Wheel::skidInfo has to fall under this to mark - 1.0 is full grip, "
                         "lower means more slip, so a LOWER threshold needs a harder slide before "
                         "it marks. 1.0 marks on any load at all; a typical drift needs somewhere "
                         "around 0.6-0.9.");

    f32 lifetime = skidMarks.lifetime();
    if (ImGui::DragFloat("Lifetime", &lifetime, 0.1f, 0.0f, 120.0f, "%.1f s"))
    {
        app().recordUndo();
        skidMarks.setLifetime(lifetime);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Seconds until a mark fades out and is dropped. 0 = never expires - "
                         "marks then only leave through Max Points Per Wheel or Clear Marks.");

    s32 maxPoints = static_cast<s32>(skidMarks.maxPointsPerWheel());
    if (ImGui::DragInt("Max Points Per Wheel", &maxPoints, 1.0f, 2,
                       static_cast<s32>(SkidMarks::MaxPointsPerWheel)))
    {
        app().recordUndo();
        skidMarks.setMaxPointsPerWheel(static_cast<u32>(maxPoints));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Caps how many mark segments one wheel keeps at once, oldest dropped "
                         "first - bounds the trail's length in a long drift or a session that "
                         "never stops sliding, whatever Lifetime is set to.");

    f32 groundOffset = skidMarks.groundOffset();
    if (ImGui::DragFloat("Ground Offset", &groundOffset, 0.001f, 0.0f, 0.2f, "%.3f m"))
    {
        app().recordUndo();
        skidMarks.setGroundOffset(groundOffset);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Lift above the contact point, along the ground normal - too small "
                         "z-fights with the ground mesh, too large floats the mark visibly "
                         "above it.");

    f32 minDistance = skidMarks.minDistance();
    if (ImGui::DragFloat("Min Distance", &minDistance, 0.01f, 0.01f, 2.0f, "%.2f m"))
    {
        app().recordUndo();
        skidMarks.setMinDistance(minDistance);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("A new segment needs the wheel to have moved at least this far since "
                         "the last one - keeps a car sliding in place from piling up overlapping "
                         "geometry every frame.");

    Color color = skidMarks.color();
    f32 rgb[3] = {color.red(), color.green(), color.blue()};
    if (ImGui::ColorEdit3("Color", rgb))
    {
        app().recordUndo();
        skidMarks.setColor(Color::fromRGBFloat(rgb[0], rgb[1], rgb[2]));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Mark color - dark gray or black for asphalt rubber.");

    f32 opacity = skidMarks.opacity();
    if (ImGui::DragFloat("Opacity", &opacity, 0.01f, 0.0f, 1.0f))
    {
        app().recordUndo();
        skidMarks.setOpacity(opacity);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Overall mark strength, multiplied by the per-segment age fade - a "
                         "fresh mark is this opaque, an old one fades toward transparent as it "
                         "approaches Lifetime.");

    ImGui::Separator();
    ImGui::TextDisabled("Wheels");

    const u32 wheelCount =
        physics ? glm::min(physics->wheelCount(), SkidMarks::MaxWheels) : SkidMarks::MaxWheels;
    for (u32 i = 0; i < wheelCount; ++i)
    {
        ImGui::PushID(static_cast<int>(i));
        bool enabled = skidMarks.wheelEnabled(i);
        const std::string label = "Wheel " + std::to_string(i);
        if (ImGui::Checkbox(label.c_str(), &enabled))
        {
            app().recordUndo();
            skidMarks.setWheelEnabled(i, enabled);
            app().markDirty();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Marks from this wheel - off drops its trail immediately and stops "
                             "adding to it, without touching the other wheels.");
        if (physics && i < physics->wheelCount())
        {
            ImGui::SameLine();
            ImGui::TextDisabled("skid %.2f", physics->wheel(i).skidInfo);
        }
        ImGui::PopID();
    }

    if (ImGui::Button(ICON_MDI_DELETE " Clear Marks", ImVec2(-FLT_MIN, 0.0f)))
        skidMarks.clear();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Drops every mark on every wheel right away.");

    ImGui::Unindent(14.0f);
}

void InspectorPanel::drawFractureComponent(Fracture& fracture)
{
    ImGui::Indent(14.0f);

    ImGui::TextWrapped("Pre-shatters the owner's own MeshRenderer mesh into convex Voronoi "
                      "cells, then swaps the intact object for one physical piece per cell on "
                      "Break. Needs a file-backed mesh or a primitive; a mesh uploaded straight "
                      "from memory has no CPU geometry to shatter.");

    int cellCount = static_cast<int>(fracture.cellCount());
    if (ImGui::DragInt("Cell Count", &cellCount, 1.0f, 2, 200))
    {
        fracture.setCellCount(static_cast<u32>(cellCount));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How many Voronoi cells the mesh is cut into - more pieces cost more "
                         "at Bake (one ConvexHullComputer pass per cell) and more RigidBody/"
                         "MeshRenderer objects on Break. Needs Bake.");

    int seed = static_cast<int>(fracture.seed());
    if (ImGui::DragInt("Seed", &seed, 1.0f, 0, 1000000))
    {
        fracture.setSeed(static_cast<u32>(seed));
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Random seed for the cell sites - the same seed always bakes the same "
                         "cells, so a level can rely on a specific fracture pattern. Needs Bake.");

    f32 totalMass = fracture.totalMass();
    if (ImGui::DragFloat("Total Mass", &totalMass, 0.1f, 0.001f, 10000.0f, "%.3f kg"))
    {
        fracture.setTotalMass(totalMass);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("TOTAL kilograms for every shard together, shared out by each shard's "
                         "own volume - a large chunk masses more than a splinter from the same "
                         "break. Applied when shards spawn; changing it after Break does not "
                         "reach shards already flying.");

    f32 impactImpulse = fracture.impactImpulse();
    if (ImGui::DragFloat("Impact Impulse", &impactImpulse, 0.1f, 0.0f, 100.0f, "%.2f"))
    {
        fracture.setImpactImpulse(impactImpulse);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Speed (metres/second) every shard leaves at when Break() is called "
                         "with no impact point of its own - radiating outward from the mesh's "
                         "own centroid. Break At (script/gameplay) overrides this with its own "
                         "impulse instead.");

    f32 shardLifetime = fracture.shardLifetime();
    if (ImGui::DragFloat("Shard Lifetime", &shardLifetime, 0.1f, 0.0f, 120.0f, "%.1f s"))
    {
        fracture.setShardLifetime(shardLifetime);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Seconds a shard survives before disposing itself (adds a SelfDestroy "
                         "to every shard spawned by Break). 0 keeps every shard forever - only "
                         "safe for a handful of pieces that will not pile up.");

    bool shardsCollideEachOther = fracture.shardsCollideEachOther();
    if (ImGui::Checkbox("Shards Collide With Each Other", &shardsCollideEachOther))
    {
        fracture.setShardsCollideEachOther(shardsCollideEachOther);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Off by default: every shard from the same Break shares a private "
                         "collision group excluded from every other shard's mask, so a burst of "
                         "debris does not spend the frame's narrowphase budget on pieces bouncing "
                         "off each other. Still collides with the floor, walls and everything "
                         "else. Applied when shards spawn.");

    bool bakeOnFirstBreak = fracture.bakeOnFirstBreak();
    if (ImGui::Checkbox("Bake On First Break", &bakeOnFirstBreak))
    {
        fracture.setBakeOnFirstBreak(bakeOnFirstBreak);
        app().markDirty();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Runs Bake automatically the first time Break/Break At is called with "
                         "nothing baked yet - convenient, but that first break pays the full "
                         "ConvexHullComputer cost right there instead of at a chosen moment. "
                         "Bake ahead of time (this button, or in a loading step) to avoid the "
                         "spike during gameplay.");

    if (ImGui::Button("Bake", ImVec2(-FLT_MIN, 0.0f)))
        fracture.bake();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Runs VoronoiShatter once against Cell Count/Seed and stores the "
                         "resulting shards - the expensive step. Safe to call again: replaces "
                         "whatever was baked before. Has no effect once this object has already "
                         "broken.");

    ImGui::BeginDisabled(fracture.broken());
    if (ImGui::Button("Break", ImVec2(-FLT_MIN, 0.0f)))
        fracture.doBreak();
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Hides this object and spawns one physical GameObject per baked shard, "
                         "radiating outward from the mesh's own centroid at Impact Impulse. Bakes "
                         "first if Bake On First Break is set and nothing is baked yet.");

    ImGui::TextDisabled(fracture.baked() ? "Baked" : "Not baked");
    ImGui::SameLine();
    ImGui::TextDisabled(fracture.broken() ? "- Broken" : "- Intact");
    ImGui::Text("Shards: %u", fracture.shardCount());

    ImGui::Unindent(14.0f);
}

} // namespace Radion
