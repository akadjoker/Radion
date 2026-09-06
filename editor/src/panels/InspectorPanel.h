#ifndef RADION_INSPECTOR_PANEL_H
#define RADION_INSPECTOR_PANEL_H

#include "EditorPanel.h"
#include "ImGuiFileDialog.h"
#include "Mesh.h" // MeshHandle
#include "MeshPreview.h"
#include "Types.h"

#include <glm/vec3.hpp>
#include <string>
#include <vector>

namespace Radion::Physics
{
class RigidBody;
class Joint;
enum class RagdollPart : u8;
}

namespace Radion
{
class GameObject;
class Animator;

 
class InspectorPanel final : public EditorPanel
{
public:
    explicit InspectorPanel(EditorApplication& app);
    ~InspectorPanel() override;

    void onImGui() override;

private:
    enum class PrimitiveKind : u8
    {
        Cube,
        Sphere,
        Plane,
        WallPlane,
        Cylinder,
        Cone,
        Capsule,
        Torus,
        SubdividedCube
    };

    struct PrimitiveSettings
    {
        glm::vec3 dimensions = glm::vec3(1.0f);
        f32 uvTiles = 1.0f;
        int segmentsA = 0;
        int segmentsB = 0;
        int segmentsC = 0;
    };

    // One GameObject reference field: the current target's name, a drop
    // surface, an eyedropper that routes the next Hierarchy click here, and
    // a clear button. `requesterKey` separates two fields drawn in the same
    // frame - the address of the field's own component, so it stays the same
    // across redraws while the ImGui id stack around it does not.
    //
    // Returns the object the user offered (dropped or picked) without
    // touching anything: the caller checks it carries the component it needs
    // and does the recordUndo()/assign/markDirty() itself. `cleared` is set
    // when the clear button was pressed instead.
    GameObject* drawObjectReferenceSlot(const char* label, const void* requesterKey,
                                        GameObject* current, const char* emptyHint,
                                        bool& cleared);

    // Target slot shared by Orbit and Maya - both orbit a GameObject, falling
    // back to a fixed world-space point when none is set. Returns true if the
    // target changed.
    bool drawOrbitTargetSlot(const void* requesterKey, GameObject*& target,
                             glm::vec3& targetPoint);

    void drawHeader(GameObject& object);

    // The prefab row at the top of the header, when the inspected object is
    // an instance. Apply and Revert destroy and recreate the object being
    // inspected, so the button only records what was pressed: acting on it
    // here would leave drawTransform()/drawComponentList() below reading
    // freed memory. Run at the top of the next onImGui() instead.
    enum class PrefabAction : u8
    {
        None,
        Apply,
        Revert,
        Break
    };
    void drawPrefabLink(GameObject& object);
    void runPendingPrefabAction();
    PrefabAction mPendingPrefabAction = PrefabAction::None;
    u64 mPendingPrefabObject = 0;
    void drawTransform(GameObject& object);
    void drawComponentList(GameObject& object);
    void drawMeshRenderer(GameObject& object, class MeshRenderer& renderer);
    void drawMeshMaterial(class MeshRenderer& renderer);
    // Gives one submesh its own material slot, copied from whatever it
    // shares today, so editing it stops reaching every other submesh still
    // on the old slot - see the slot-sharing note on drawMeshMaterial().
    bool makeSubmeshMaterialUnique(MeshHandle handle, u32 slot, s32 submeshIndex);
    void drawReflectionProbe(class ReflectionProbe& probeComponent);
    void drawCameraComponent(class Camera& camera);
    void drawLightComponent(class Light& light);
    void drawText3DComponent(class Text3D& text);
    void drawBillboardComponent(class Billboard& billboard);
    void drawAudioPlayerComponent(class AudioPlayer& player);
    void drawBoneAttachmentComponent(class BoneAttachment& attachment);
    void drawOrbitComponent(GameObject& object, class Orbit& orbit);
    void drawMayaComponent(GameObject& object, class Maya& maya);
    void drawThirdPersonComponent(GameObject& object, class ThirdPerson& camera);
    void drawSelfDestroyComponent(GameObject& object, class SelfDestroy& selfDestroy);
    void drawColliderComponent(GameObject& object, class Collider& collider);
    void drawBoxColliderComponent(class BoxCollider& collider);
    void drawSphereColliderComponent(class SphereCollider& collider);
    void drawCapsuleColliderComponent(class CapsuleCollider& collider);
    void drawPlaneColliderComponent(GameObject& object, class PlaneCollider& collider);
    void drawMeshColliderComponent(GameObject& object, class MeshCollider& collider);
    void drawRigidBodyComponent(GameObject& object, Physics::RigidBody& body);
    void drawJointComponent(GameObject& object, Physics::Joint& joint);
    void drawWaypointsComponent(GameObject& object, class Waypoints& waypoints);
    void drawNavMeshSurfaceComponent(GameObject& object, class NavMeshSurface& surface);
    void drawAgentComponent(class Agent& agent);
    void drawAgentBehaviors(class Agent& agent);
    void drawObstacleComponent(class Obstacle& obstacle);
    void drawRagdollComponent(GameObject& object, class Ragdoll& ragdoll);
    void drawRagdollPart(GameObject& object, class Ragdoll& ragdoll, Physics::RagdollPart part);
    void drawSoftBodyComponent(class SoftBody& softBody);
    void drawVehicleComponent(GameObject& object, class Vehicle& vehicle);
    void drawVehicleWheel(class Vehicle& vehicle, u32 index, s32& removeIndex,
                          s32& duplicateIndex);
    void drawMotorcycleComponent(GameObject& object, class Motorcycle& motorcycle);
    void drawMotorcycleWheel(class Motorcycle& motorcycle, bool front);
    void drawSkidMarksComponent(GameObject& object, class SkidMarks& skidMarks);
    void drawFractureComponent(class Fracture& fracture);
    void drawMorphRendererComponent(class MorphRenderer& renderer);
    void drawTagAttachmentComponent(class TagAttachment& attachment);
    void drawZenBehaviourComponent(GameObject& object, class ZenBehaviour& behaviour);
    void drawZenBehaviourProperties(class ZenBehaviour& behaviour);
    void resetPrimitiveSettings(PrimitiveKind kind);

    void drawAnimatorComponent(Animator& animator);
    void drawParticleEffectComponent(class ParticleEffect& effect);
    void drawParticleEmitterComponent(class ParticleEmitter& emitter);
    void drawOceanComponent(class Ocean& ocean);
    void drawWaterComponent(GameObject& object, class Water& water);
    void drawMirrorComponent(GameObject& object, class Mirror& mirror);
    void drawVoxelWorldComponent(class VoxelWorldComponent& voxelWorld);
    void drawGrassComponent(class Grass& grass);
    void drawHairComponent(class Hair& hair);
    void drawForestComponent(class Forest& forest);
    void drawTerrainComponent(class Terrain& terrain);
    void drawTiledTerrainComponent(class TiledTerrain& terrain);
    void drawRoadComponent(GameObject& object, class Road& road);
    // "Add Component" - today just Animator, the one this editor otherwise
    // has no way at all to attach to an already-existing object (import only
    // ever adds MeshRenderer). Converts any .fbx picked here to .rskel/
    // .ranim next to itself through AssetManager::importSkeleton()/
    // importAnimation() - Animator::bind()/SceneSerializer both require the
    // Radion format, never a raw FBX.
    void drawAddComponentSection(GameObject& object);

    PrimitiveSettings mPrimitiveSettings;
    PrimitiveKind mPrimitiveKind = PrimitiveKind::Cube;
    u64 mPrimitiveObjectId = 0;
    u64 mForestObjectId = 0;
    int mForestSpeciesIndex = 0;
    MeshPreview mTreePreview;
    f32 mTreePreviewYaw = 0.0f;

    bool mOpenAddAnimatorPopup = false;
    std::string mNewAnimatorSkeletonFile;
    std::vector<std::string> mNewAnimatorClipFiles;
    ImGuiFileDialog mAnimatorSkeletonDialog;
    ImGuiFileDialog mAnimatorClipDialog;
    // One dialog for both directions - only one of the two target ids is
    // ever set, which is what says whether the result is a save or a load.
    ImGuiFileDialog mNavMeshDialog;
    u64 mNavMeshSaveTarget = 0;
    u64 mNavMeshLoadTarget = 0;
    bool mAnimatorSkeletonDialogPending = false;
    bool mAnimatorClipDialogPending = false;
    char mBoneFilter[64] = ""; // the Select Bone popup's search box
    // The Animator panel's "add event" row - one time and name shared by
    // every clip, since only one is being edited at a time.
    char mAnimationEventName[64] = "";
    f32 mAnimationEventTime = 0.0f;
    // One path edit buffer per ZenBehaviour of the selected object, seeded
    // from scriptPath() the first time each is drawn - otherwise every
    // keystroke fights the field back to whatever loadFile() last reported.
    struct ZenScriptPathEdit
    {
        u32 componentId = 0;
        std::string path;
    };
    u64 mZenBehaviourObjectId = 0;
    std::vector<ZenScriptPathEdit> mZenScriptPathEdits;
    ImGuiFileDialog mZenScriptDialog;
    u64 mZenScriptDialogTarget = 0;
    u32 mZenScriptDialogComponent = 0;
    // Set by "Create" on failure and shown inline - createAnimator() only
    // ever logged before, so a failure looked exactly like nothing having
    // happened at all.
    std::string mNewAnimatorError;

    // Which RagdollPart the open "Select Ragdoll Bone" (bone) or "Select
    // Ragdoll Parent" (parent reassignment) popup is for - a second target
    // field rather than reusing mBoneFilter's popup, since a ragdoll's own
    // bone picker and BoneAttachment's need to stay open to two different
    // named popups at once without one stealing the other's result.
    s32 mRagdollBonePickTarget = -1;
    s32 mRagdollParentPickTarget = -1;
    // The object drawRagdollComponent() last drew for - a selection change
    // has to drop EditorApplication::ragdollPartTarget(), same reason
    // AnimationPanel clears animationPoseTarget() when mEditingAnimator
    // stops matching the selection.
    u64 mRagdollObjectId = 0;
};

} // namespace Radion

#endif // RADION_INSPECTOR_PANEL_H
