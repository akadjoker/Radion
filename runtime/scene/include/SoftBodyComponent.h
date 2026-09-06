#ifndef RADION_SOFT_BODY_COMPONENT_H
#define RADION_SOFT_BODY_COMPONENT_H

// SoftBodyComponent.h - Radion::SoftBody, the scene-side wrapper around
// Physics::SoftBody (softbody/SoftBody.h, runtime/physics). Named apart from
// that header on purpose, the same reason ObstacleComponent.h/RagdollComponent.h
// exist apart from their own AI::/Physics:: counterparts: radion_scene's
// include path lists runtime/scene/include before runtime/physics/include, so
// a second file called "SoftBody.h" living there would shadow the Physics one
// for every #include "SoftBody.h" in the whole target.

#include "Component.h"
#include "Mesh.h" // MeshHandle
#include "softbody/SoftBody.h" // Physics::SoftBody

#include <glm/glm.hpp>
#include <vector>

namespace Radion
{

class GameObject;
class MeshRenderer;

// Drives a MeshRenderer's dynamic mesh from a Physics::SoftBody simulation -
// a curtain, a cape, a tablecloth, whatever a level artist extracted to its
// own file mesh (Mesh Tools' "Extract to GameObject"). The renderer keeps
// pointing at the ORIGINAL file mesh in the saved scene; only while actually
// simulating does this component substitute a private dynamic mesh it owns,
// and originalMesh() is what SceneSerializer::writeMeshRenderer() asks for
// instead of the renderer's live handle, so a save taken mid-Play still
// writes the file reference, never the dynamic one.
class SoftBody final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::SoftBody;

    enum class PinMode : u8
    {
        None,
        // Every particle within pinEpsilon() of the highest world Y at build
        // time - the curtain/sheet-top rule both reference demos use.
        TopRow,
        // The four particles closest to the mesh's own XZ bounding corners at
        // build time - a tablecloth's four corners.
        Corners,
        // Every particle above heightThreshold() in world Y at build time.
        HeightThreshold,
        // The top row (same rule as TopRow) hung between two objects, left
        // and right: at build time each pinned particle is measured along
        // the line joining them, and every frame before step() it is put
        // back at that spot on the line as it stands now - a cape between
        // two shoulders, a curtain between two rail ends that move.
        Anchors
    };

    // False without a MeshRenderer mesh that can be rebuilt on the CPU (a
    // file or a primitive - anything with a MeshDesc recipe), or if the
    // build/upload fails. Tried once, lazily, from the first onUpdate() -
    // does not retry every frame once it has failed.
    bool valid() const
    {
        return mValid;
    }
    // Throws away the current drape and rebuilds from the rest mesh with
    // today's properties - what compliance/pin-mode/mass changes need, since
    // buildFromMesh() bakes compliance into rest lengths measured from
    // whatever the particles' positions are at that moment.
    bool rebuild();
    // Captures the rest mesh (rebuild() reads it and does nothing without it)
    // and builds. Runs once from the first onUpdate(), so anything reaching in
    // before that - a script in on_start(), the inspector - calls this first.
    bool ensureBuilt();
    // Alias for rebuild() under the name the inspector's "Reset" button uses -
    // same operation, read as "put the cloth back at rest" rather than "apply
    // my new settings".
    bool reset();

    u32 particleCount() const;
    u32 constraintCount() const;
    u32 pinnedCount() const;
    glm::vec3 particlePosition(u32 index) const;
    void setPinned(u32 index, bool pinned);

    // Total kilograms for the whole cloth, not per particle - live, since
    // Physics::SoftBody::setTotalMass() only redistributes invMass and never
    // touches rest lengths.
    void setTotalMass(f32 totalMass);
    f32 totalMass() const
    {
        return mTotalMass;
    }
    // Needs rebuild() to take effect - baked into rest lengths.
    void setStructuralCompliance(f32 compliance);
    f32 structuralCompliance() const
    {
        return mStructuralCompliance;
    }
    void setBendCompliance(f32 compliance);
    f32 bendCompliance() const
    {
        return mBendCompliance;
    }
    void setBendType(Physics::SoftBody::BendType type);
    Physics::SoftBody::BendType bendType() const
    {
        return mBendType;
    }
    void setDamping(f32 damping);
    f32 damping() const
    {
        return mDamping;
    }
    void setMaxLinearVelocity(f32 velocity);
    f32 maxLinearVelocity() const
    {
        return mMaxLinearVelocity;
    }
    void setCollisionMargin(f32 margin);
    f32 collisionMargin() const
    {
        return mCollisionMargin;
    }
    void setGravity(const glm::vec3& gravity);
    const glm::vec3& gravity() const
    {
        return mGravity;
    }
    void setSubsteps(u32 substeps);
    u32 substeps() const
    {
        return mSubsteps;
    }
    void setUseLongRangeAttachments(bool use);
    bool useLongRangeAttachments() const
    {
        return mUseLongRangeAttachments;
    }
    void setLraMultiplier(f32 multiplier);
    f32 lraMultiplier() const
    {
        return mLraMultiplier;
    }
    void setWind(const glm::vec3& wind);
    const glm::vec3& wind() const
    {
        return mWind;
    }
    void setCollideWithWorld(bool collide);
    bool collideWithWorld() const
    {
        return mCollideWithWorld;
    }
    // Off by default. Feeds the particle push-out and friction/restitution
    // back into any DYNAMIC body it touches, so a heavy cloth landing on a
    // light crate moves it instead of only reading its velocity for friction
    // - static and kinematic colliders are unaffected either way. Costs one
    // effective-mass solve per particle-vs-dynamic-body contact per substep,
    // plus one deferred velocity write per touched body per step; a
    // decorative curtain over static geometry should leave it off.
    void setTwoWayCoupling(bool enabled);
    bool twoWayCoupling() const
    {
        return mTwoWayCoupling;
    }
    // Off by default, and only takes effect on the mesh being CLOSED - see
    // Physics::SoftBody::buildVolumeConstraint()'s own comment. Rebuild()
    // both builds and validates it; if the mesh has a boundary edge (an open
    // cloth) rebuild() logs a warning and leaves the constraint off, exactly
    // like leaving useVolumeConstraint false.
    void setUseVolumeConstraint(bool use);
    bool useVolumeConstraint() const
    {
        return mUseVolumeConstraint;
    }
    bool hasVolumeConstraint() const;
    void setVolumeCompliance(f32 compliance);
    f32 volumeCompliance() const
    {
        return mVolumeCompliance;
    }
    // Live: multiplies the rest volume the constraint targets, no rebuild
    // needed - 1 holds today's volume, above inflates, below collapses.
    void setPressure(f32 pressure);
    f32 pressure() const
    {
        return mPressure;
    }
    // Six-term sum from the particles' CURRENT positions, divided down - the
    // live number the inspector shows next to the rest volume.
    f32 currentVolume() const;
    f32 restVolume() const;
    void setPinMode(PinMode mode);
    PinMode pinMode() const
    {
        return mPinMode;
    }
    void setPinEpsilon(f32 epsilon);
    f32 pinEpsilon() const
    {
        return mPinEpsilon;
    }
    void setHeightThreshold(f32 height);
    f32 heightThreshold() const
    {
        return mHeightThreshold;
    }
    // Only meaningful under PinMode::Anchors: the two objects the top row
    // hangs between. Any object, still or moving - a child of an animated
    // character carrying a BoneAttachment makes it a shoulder. Held by id
    // (same convention as Vehicle's wheel visualObjectId) and resolved
    // through the scene when used, so an anchor destroyed later simply
    // stops pulling instead of dangling. The id setters are for a reader
    // that has the id before the object is reachable through a scene.
    void setLeftAnchor(GameObject* object);
    void setRightAnchor(GameObject* object);
    void setLeftAnchorId(u64 id);
    void setRightAnchorId(u64 id);
    GameObject* leftAnchor() const;
    GameObject* rightAnchor() const;
    u64 leftAnchorId() const
    {
        return mLeftAnchorId;
    }
    u64 rightAnchorId() const
    {
        return mRightAnchorId;
    }
    // Off by default: the editor's own frame does not step physics for
    // anything else either (Scene::update() skips Physics step in
    // runningInEditor()), and a cloth left simulating while the level is
    // being placed would drape once and then sit there stale until Play.
    void setSimulateInEditor(bool simulate)
    {
        mSimulateInEditor = simulate;
    }
    bool simulateInEditor() const
    {
        return mSimulateInEditor;
    }

    // What SceneSerializer::writeMeshRenderer() writes instead of the
    // renderer's own mesh() while this is simulating - invalid before the
    // first successful build, at which point mesh() is still whatever the
    // renderer was authored with (the file mesh), so falling back to that is
    // still correct.
    MeshHandle originalMesh() const
    {
        return mOriginalMesh;
    }

private:
    friend class GameObject;

    SoftBody();
    ~SoftBody() override;

    void onUpdate(f32 deltaTime) override;
    void onLateUpdate(f32 deltaTime) override;
    void onDisable() override;
    void onDestroy() override;

    void applyProperties();
    void applyPins(const std::vector<glm::vec3>& worldPositions);
    void moveAnchors();
    // setMesh() drops a MeshRenderer's material overrides whenever the
    // handle changes - correct for an ordinary swap, but this component
    // swaps between the same two handles every Play/Stop and Rebuild, and
    // an override painted in the Inspector must survive that. Copies the
    // overrides off before the swap and paints them back on after.
    void setRendererMesh(MeshRenderer& renderer, MeshHandle mesh);
    void restoreOriginalMesh();
    void releaseDynamicMesh();

    Physics::SoftBody mSoftBody;
    MeshHandle mOriginalMesh;
    MeshHandle mDynamicMesh;
    // The imported file mesh, local-space positions and all, kept for
    // rebuild()/reset() (so neither has to re-import the file every time -
    // only the first build does) and to carry uvs/materials/submeshes into
    // every dynamic-mesh upload. World-space particle positions are derived
    // from mRestMesh.positions and the owner's transform at build time.
    MeshData mRestMesh;
    // Reused every frame the body is active, so writing the simulated pose
    // back into the mesh allocates nothing once warmed up.
    MeshData mUploadMesh;
    // Parallel across all three: which particle, where it sits along the
    // left-to-right line at build time (0 at the left anchor, 1 at the
    // right, outside that range past either end) and its offset from that
    // spot in the line's own frame (x along, y up, z across). moveAnchors()
    // rebuilds the frame from the anchors' current positions every frame,
    // so the whole top row stretches, turns and tilts with the two points.
    std::vector<u32> mAnchorParticle;
    std::vector<f32> mAnchorT;
    std::vector<glm::vec3> mAnchorOffset;
    u64 mLeftAnchorId = 0;
    u64 mRightAnchorId = 0;

    // Every default below ported from the two reference demos' curtain
    // (radion-examples/examples/zombie_night/main.cpp:954-1018), not from
    // Physics::SoftBody's own header defaults, which are tuned for its
    // generic constructor-less state rather than for a cloth that has to
    // actually settle - see setDamping()'s comment for why that distinction
    // matters here in particular.
    glm::vec3 mGravity{0.0f, -9.81f, 0.0f};
    glm::vec3 mWind{0.0f};
    f32 mTotalMass = 25.0f;
    f32 mStructuralCompliance = 1.0e-7f;
    f32 mBendCompliance = 1.0e-5f;
    Physics::SoftBody::BendType mBendType = Physics::SoftBody::BendType::Distance;
    // A per-second retention factor raised to dt (SoftBody::predict()), not a
    // 0-1 "amount of damping": Physics::SoftBody's own header default of
    // ~0.9048 retains ~99.83% of velocity per 1/60s substep - essentially no
    // damping at all - which is exactly the "oscillates forever" case
    // zombie_night's own comment warns about. 0.05 retains ~95% per second
    // and actually settles, which is what makes it the curtain's own value
    // rather than the physics header's.
    f32 mDamping = 0.05f;
    f32 mMaxLinearVelocity = 20.0f;
    f32 mCollisionMargin = 0.02f;
    u32 mSubsteps = 8;
    bool mUseLongRangeAttachments = false;
    f32 mLraMultiplier = 1.02f;
    bool mCollideWithWorld = true;
    bool mTwoWayCoupling = false;
    bool mUseVolumeConstraint = false;
    f32 mVolumeCompliance = 1.0e-7f;
    f32 mPressure = 1.0f;
    PinMode mPinMode = PinMode::TopRow;
    f32 mPinEpsilon = 1.0e-3f;
    f32 mHeightThreshold = 0.0f;
    bool mSimulateInEditor = false;

    f32 mStepAccumulator = 0.0f;
    bool mBuildAttempted = false;
    bool mValid = false;
};

} // namespace Radion

#endif // RADION_SOFT_BODY_COMPONENT_H
