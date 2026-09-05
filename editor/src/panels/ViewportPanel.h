#ifndef RADION_VIEWPORT_PANEL_H
#define RADION_VIEWPORT_PANEL_H

#include "EditorPanel.h"
#include "Engine.h"

namespace Radion
{
class GameObject;

class ViewportPanel final : public EditorPanel
{
public:
    explicit ViewportPanel(EditorApplication& app);

    void onImGui() override;
 
    // submeshIndex >= 0 frames just that submesh's world box instead of the
    // whole mesh's - the Inspector's per-submesh focus icon.
    void focusOnObject(const GameObject& object, s32 submeshIndex = -1);

private:
    void updateNavigation();
    void drawSceneGizmos(GameObject& object);
    // The band across the top of the viewport while a prefab is open for
    // editing on its own. Draws nothing otherwise.
    void drawPrefabEditorBar();
    RenderTextureOutput mOutput;
    int mTool = 0;
    bool mSnap = false;
    bool mFastRender = false;
    bool mGrid = true;
    bool mPerspective = true;
    glm::vec3 mOrbitTarget = glm::vec3(0.0f);
    glm::vec3 mCameraPosition = glm::vec3(0.0f, 2.5f, 9.5f);
    glm::mat4 mEditorView = glm::mat4(1.0f);
    glm::mat4 mEditorProjection = glm::mat4(1.0f);
    float mOrbitDistance = 10.0f;
    float mOrbitYaw = 0.0f;
    float mOrbitPitch = -0.25f;
    bool mOrbiting = false;
    bool mPanning = false;
    bool mLooking = false;
    int mPointerNavigation = 0;
    bool mPointerNavigationActive = false;
    // Rubber-band selection: dragging on empty space with the Select tool.
    bool mRectSelecting = false;
    // The same drag with Ctrl held as it starts: gathers the selected
    // object's own submeshes instead. Never both at once.
    bool mSubmeshRectSelecting = false;
    glm::vec2 mRectStart = glm::vec2(0.0f);
    glm::vec2 mImageMin = glm::vec2(0.0f);
    glm::vec2 mImageMax = glm::vec2(0.0f);
    bool mNavigationGizmoActive = false;
    glm::vec2 mNavigationGizmoStartMouse = glm::vec2(0.0f);
    f32 mNavigationGizmoStartYaw = 0.0f;
    f32 mNavigationGizmoStartPitch = 0.0f;

    bool mTerrainPaintActive = false;
    bool mTerrainDeformActive = false;
    int mTerrainDeformMode = 0; // raise, lower, smooth, flatten
    int mTerrainPaintLayer = 0; // surface splat layer
    int mTerrainPaintChannel = 0; // vegetation channel
    bool mTerrainPaintVegetation = false;
    f32 mTerrainBrushRadius = 8.0f;
    f32 mTerrainBrushStrength = 2.0f;
    bool mTerrainStrokeUndo = false;

    // Returns whether ImGuizmo::Manipulate() actually ran this frame - ImGuizmo
    // has no "not drawn this frame" state of its own, so IsOver()/IsUsing()
    // keep reporting whatever the gizmo's screen position was the last frame
    // Manipulate() ran (a different tool, a different object, or nowhere on
    // screen at all) on every frame it does not. Callers must treat
    // IsOver()/IsUsing() as meaningless unless this came back true.
    bool drawTransformGizmo(const glm::vec2& imageMin, const glm::vec2& imageSize);
    // Selects every object whose origin projects inside the screen-space
    // rectangle. Additive when `add` (Shift held), otherwise replaces.
    void selectInRect(const glm::vec2& min, const glm::vec2& max, bool add);
    // Same rectangle, but over one object's own submeshes: the drag is
    // unprojected into a frustum and every submesh whose box meets it is
    // gathered. `subtract` removes those from the selection instead of
    // adding them - the way back from a rectangle that caught too much,
    // without starting the whole selection again.
    void selectSubmeshesInRect(GameObject& object, const glm::vec2& min, const glm::vec2& max,
                               bool subtract);
    // Undo has to be recorded once, on the press that starts a drag - not
    // every frame Manipulate() reports a change, or every frame of a single
    // drag becomes its own undo step.
    bool mGizmoDragging = false;

    // AnimationPanel's pose-editing counterpart to drawTransformGizmo() -
    // retargets the same ImGuizmo onto a bone (rotate, FK) or an IK chain's
    // target (translate) instead of the selected object's own transform,
    // driven by EditorApplication::animationPoseTarget().
    // Same "did Manipulate() run" contract as drawTransformGizmo().
    bool drawBonePoseGizmo(const glm::vec2& imageMin, const glm::vec2& imageSize);

    // The Inspector's ragdoll part list and raycastRagdollPart()'s own
    // counterpart to drawTransformGizmo() - retargets the gizmo onto one
    // Radion::Ragdoll part's PartProfile (localOffset/localRotation) instead
    // of the selected object's own transform, driven by
    // EditorApplication::ragdollPartTarget(). Translate/Rotate only (mTool
    // 2/3) - Scale has no single field on PartProfile to drive, see Size
    // Scale's own inspector control instead. No-op (and no manipulation)
    // once the ragdoll is active(): the live RigidBody is physics-driven at
    // that point, not something a profile edit repositions.
    // Same "did Manipulate() run" contract as drawTransformGizmo().
    bool drawRagdollPartGizmo(const glm::vec2& imageMin, const glm::vec2& imageSize);
};

} // namespace Radion

#endif // RADION_VIEWPORT_PANEL_H
