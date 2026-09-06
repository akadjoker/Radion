#ifndef RADION_SCENE_H
#define RADION_SCENE_H

#include "Animation.h"
#include "BoneAttachment.h"
#include "BoundsTree.h"
#include "Camera.h"
#include "Collider.h"
#include "CollisionWorld.h"
#include "Containers.h"
#include "Thread.h"
#include "Forest.h"
#include "GPU.h"
#include "GameObject.h"
#include "Grass.h"
#include "Hair.h"
#include "Landscape.h"
#include "Light.h"
#include "MeshRenderer.h"
#include "Ocean.h"
#include "ParticleEffect.h"
#include "ReflectionProbe.h"
#include "RenderList.h"
#include "Road.h"
#include "SceneBVH.h"
#include "TagAttachment.h"
#include "Terrain.h"
#include "collision/Broadphase.h"
#include "dynamics/ContactSolver.h"
#include "dynamics/JointMatch.h"
#include "dynamics/PhysicsEvents.h"
#include "dynamics/RigidBody.h"

#include <vector>

namespace Radion::Physics
{
class Joint;
}

namespace Radion::AI
{
class NavMesh;
class Obstacle;
class WaypointNetwork;
}

namespace Radion
{

class Agent;
class BoxCollider;
class CapsuleCollider;
class Color;
class Engine;
class MeshCollider;
class NavMeshSurface;
class Obstacle;
class PlaneCollider;
class SphereCollider;
class Waypoints;

// Implements ShadowCasterSource (RenderList.h) so a render/ technique -
// ShadowPass, Lighting - can ask for a shadow view's caster list without
// render/ ever depending on scene/. See docs/ENGINE.md's layering.
class Scene : public ShadowCasterSource
{
public:
    Scene();
    ~Scene();

    Scene(const Scene&) = delete;
    Scene& operator=(const Scene&) = delete;

    GameObject& root();
    const GameObject& root() const;
    GameObject* createGameObject(const std::string& name = std::string(),
                                 GameObject* parent = nullptr);

    // Same, but with the id an earlier session (or a snapshot) recorded,
    // instead of the next one out of the counter. For loading a saved scene
    // and for undoing a delete, where the references pointing at this object
    // - a parent link, a component's target, the active camera - were all
    // written against that exact number and would otherwise dangle. Fails if
    // `id` is 0 or already taken in this Scene, rather than silently handing
    // out a different one: to whoever is restoring, a collision is a broken
    // file, not something to paper over. The counter is pushed past `id` so
    // later objects never land on it.
    GameObject* createGameObject(u64 id, const std::string& name, GameObject* parent = nullptr);

    // Hands out an id from the same counter createGameObject() itself draws
    // from, without creating anything - what a caller building several
    // ParsedObject-shaped entries up front (SceneSerializer::cloneObject())
    // uses to mint ids that are guaranteed free before any of them exist yet.
    u64 reserveId()
    {
        return mNextId++;
    }

    // The object carrying `id` in this Scene, or null - including for 0,
    // which no object ever has (the root answers to root(), not to an id).
    // What resolves a reference stored as an id back into a pointer.
    GameObject* findGameObject(u64 id) const;

    // The first object called `name`, or null. Names are not unique and not
    // indexed - this walks the scene's object list - so it is meant for a
    // handful of known objects looked up once at load ("player", "spawn"),
    // never per frame. Keep the pointer it returns.
    GameObject* findGameObject(const std::string& name) const;

    usize countByTag(const std::string& tag) const;
    // Same walk as findGameObject(name), keyed on the tag instead - a
    // script asking for "the grass" without depending on what the object
    // was called in the hierarchy.
    GameObject* findGameObjectByTag(const std::string& tag) const;
    // The first object carrying a component of `type`, or null - for the
    // things a scene has exactly one of (a Grass field, a NavMeshSurface).
    GameObject* findGameObjectWithComponent(ComponentType type) const;

    bool add(GameObject* object, GameObject* parent = nullptr);
    bool remove(GameObject* object);
    bool destroy(GameObject* object);
    bool reparent(GameObject* object, GameObject* parent = nullptr);

    void setActiveCamera(Camera* camera);
    Camera* activeCamera() const;

    // Position + rotation of the active camera's GameObject, as their own
    // small JSON file - the first piece of what will grow into a full scene
    // serializer, kept to just this for now so a demo can drop the camera
    // back at a known spot (comparing FPS before/after a change, e.g.)
    // without hand-typing coordinates. Missing file/no active camera is not
    // an error, same convention as EngineSettings::load().
    bool saveCamera(const std::string& filename) const;
    bool loadCamera(const std::string& filename);
    void update(f32 deltaTime);
    f32 deltaTime() const;
    usize gameObjectCount() const;
    usize renderableCount() const;
    usize animatedCount() const;
    usize cameraCount() const;
    usize lightCount() const;

    // Cameras currently attached to scene objects. Editor Game view uses
    // this to choose which one setActiveCamera() designates as the real game
    // output; ownership remains entirely in the Scene/GameObjects.
    const std::vector<Camera*>& cameras() const
    {
        return mCameras;
    }

    // The DirectionalLight whose own orientation should drive the active
    // Sky's sun direction every frame (Engine::render() does the sync),
    // instead of the sky's own azimuth/elevation - one light stays the
    // single source of truth for both shading and the skybox. Same
    // explicit-registration shape as setActiveCamera(): a stored pointer,
    // not a per-frame search over mLights.
    void setSunLight(DirectionalLight* light);
    DirectionalLight* sunLight() const;
    DirectionalLight* electedSunLight() const;

    // Every Light currently attached in the scene (all four kinds mixed
    // together - lightType() tells them apart) - a mass "turn off every
    // point/spot light's shadow" toggle has no other way to reach them all,
    // sunLight() being the one kind with its own dedicated single-pointer
    // slot.
    const std::vector<Light*>& lights() const
    {
        return mLights;
    }

    // Every ReflectionProbe currently attached in the scene, for Engine::
    // render() to drive each one's own capture - not just Engine's single
    // built-in probe. buildRenderList() below already resolves the nearest
    // one per object on its own; this is only for capturing them.
    const std::vector<ReflectionProbe*>& reflectionProbes() const
    {
        return mReflectionProbes;
    }

    const std::vector<Collider*>& colliders() const
    {
        return mColliders;
    }

    CollisionWorld& collisions()
    {
        return mCollisionWorld;
    }
    const CollisionWorld& collisions() const
    {
        return mCollisionWorld;
    }

    void addBody(Physics::RigidBody& body);
    void removeBody(Physics::RigidBody& body);
    const std::vector<Physics::RigidBody*>& rigidBodies() const
    {
        return mRigidBodies;
    }
    usize bodyCount() const
    {
        return mRigidBodies.size();
    }
    void clearPhysics();

    // Called by a BoxCollider/SphereCollider/CapsuleCollider/PlaneCollider/
    // MeshCollider whenever it is added, removed, or one of its own
    // parameters changes. Walks up from `colliderOwner` for the nearest
    // GameObject that already carries a RigidBody and rebuilds its compound
    // shape; with none found, `colliderOwner` becomes a static collision
    // body of its own - created the moment it needs one and destroyed the
    // moment its last collider goes, exactly like Unity's implicit static
    // collider. Never creates one where a real RigidBody already exists.
    // `removing` is still linked in `colliderOwner`'s own component list
    // when this fires from GameObject::removeComponent() (unlinking happens
    // after Scene hears about it) and must be left out of the rebuild.
    void notifyColliderShapeChanged(GameObject& colliderOwner, Component* removing = nullptr);

    void addJoint(Physics::Joint* joint);
    void removeJoint(Physics::Joint* joint);
    usize jointCount() const
    {
        return mJoints.size();
    }

    // Vehicle plus Motorcycle, for the debug panel's "nothing to show" warning
    // - same reason jointCount() exists, one number rather than exposing both
    // lists themselves.
    usize vehicleCount() const
    {
        return mVehicles.size() + mMotorcycles.size();
    }

    // For the Mirror inspector's "more than one plane wants the frame's one
    // reflection" warning - Renderer::executeReflection() only ever picks the
    // first MaterialMirror packet it finds, then falls back to the first
    // Ocean, then the first Water packet, never more than one of any kind.
    usize mirrorCount() const
    {
        return mMirrors.size();
    }
    usize oceanCount() const
    {
        return mOceans.size();
    }
    usize waterCount() const
    {
        return mWaters.size();
    }

    void addAgent(Agent& agent);
    void removeAgent(Agent& agent);
    // Every agent in the scene. While updateAgents() is running this can
    // contain null entries - an agent destroyed by a behavior or a state
    // machine callback leaves a hole until the pass finishes - so anything
    // walking this from inside an agent's own update has to skip them.
    const std::vector<Agent*>& agents() const
    {
        return mAgents;
    }
    usize agentCount() const
    {
        return mAgents.size();
    }
    void updateAgents(f32 deltaTime);
    void clearAI();

    // The AI::ObstacleGroup every ObstacleAvoidanceBehavior reads by default
    // (Agent::scene()->obstacleGroup()).
    void addObstacle(Obstacle& obstacle);
    void removeObstacle(Obstacle& obstacle);
    // Refills mObstacleGroup from the components that are actually live -
    // an inactive Obstacle, or one on a disabled object, blocks nobody, the
    // same rule colliders and lights follow. Called once per frame from
    // update() (`active` can change without telling anyone) and again on
    // add/remove and after Obstacle::rebuildOwnedShape() replaces the
    // AI::Obstacle* the group was holding.
    void rebuildObstacleGroup();
    const std::vector<Obstacle*>& obstacles() const
    {
        return mObstacleComponents;
    }
    const std::vector<AI::Obstacle*>& obstacleGroup() const
    {
        return mObstacleGroup;
    }
    usize obstacleCount() const
    {
        return mObstacleComponents.size();
    }
    void debugDrawObstacles() const;
    // Every live agent's own extent: radius, senseRange and a velocity
    // arrow.
    void debugDrawAgents() const;
    // The StayWithinSphereBehavior bounds of every live agent that has one,
    // as a wireframe sphere at the behavior's own centre - the containment
    // is a pair of numbers on a behavior and invisible without this.
    void debugDrawAgentContainment() const;
    // One arrow per behavior, from the agent, for the share that behavior
    // alone added to the desired move. Arms
    // Agent::setRecordBehaviorContributions() for the next update; the
    // first frame after switching it on therefore draws nothing.
    void debugDrawAgentBehaviorForces() const;
    // How many live agents carry a StayWithinSphereBehavior, for the panel
    // that has to say when a switched-on view has nothing to show.
    usize agentContainmentCount() const;
    // Shared by debugDrawObstacles() (every Obstacle, behind a flag) and the
    // editor's selected-object view (Collider's own ViewportPanel.cpp block
    // is this method's model) - static because it only reads `obstacle`.
    static void debugDrawObstacleShape(const Obstacle& obstacle, Color color);

    // The AI::NavMesh every NavMeshBehavior reads by default
    // (Agent::scene()->navMesh()).
    void addNavMeshSurface(NavMeshSurface& surface);
    void removeNavMeshSurface(NavMeshSurface& surface);
    const std::vector<NavMeshSurface*>& navMeshSurfaces() const
    {
        return mNavMeshSurfaces;
    }
    // The first live, already baked surface, or null. Not cached: a bake, a
    // load and an `active` toggle all change the answer without announcing
    // it, so the list - one or two entries in any scene - is walked instead
    // of being mirrored into a field three separate hooks would have to keep
    // honest.
    const AI::NavMesh* navMesh() const;

    // The AI::WaypointNetwork every PathfindBehavior reads by default
    // (Agent::scene()->waypointNetwork()).
    void addWaypoints(Waypoints& waypoints);
    void removeWaypoints(Waypoints& waypoints);
    const std::vector<Waypoints*>& waypointComponents() const
    {
        return mWaypointComponents;
    }
    // The searchable graph built from the first live Waypoints component,
    // or null while there is none. Unlike the obstacle group this one is
    // cached: building it allocates a Waypoint per node and fills a hash
    // map, so it is rebuilt only when the authored graph or its owner's
    // transform actually changed (Waypoints::revision()).
    const AI::WaypointNetwork* waypointNetwork() const;

    void setGravity(const glm::vec3& gravity);
    const glm::vec3& gravity() const
    {
        return mGravity;
    }
    void setFixedStep(f32 seconds);
    f32 fixedStep() const
    {
        return mFixedStep;
    }
    // Off, a dynamic body's GameObject always shows the last fixed step it
    // ran - one or two steps depending on how the frame's deltaTime happened
    // to land, which is what reads as juddering motion. On (the default),
    // the leftover in mPhysicsAccumulator interpolates the visual pose
    // between the last two steps, so it advances smoothly every frame
    // whether or not that frame ran a step at all.
    void setPhysicsInterpolation(bool enabled)
    {
        mPhysicsInterpolation = enabled;
    }
    bool physicsInterpolationEnabled() const
    {
        return mPhysicsInterpolation;
    }
    // What updatePhysics() last computed for RigidBody::interpolatedPosition/
    // interpolatedRotation/interpolatedTransform - 1.0f with interpolation
    // off. Anything that positions itself off a body's visual pose instead
    // of pullBodyPose() (a Vehicle's wheels, a Ragdoll part) reads this
    // rather than keeping its own copy, so it always agrees with wherever
    // pullBodyPose() actually put that body's owner this frame.
    f32 physicsAlpha() const
    {
        return mPhysicsAlpha;
    }
    // Authors the scene's own solver settings - what a scene file, the
    // editor, or any other caller means by "how this scene solves". Kept
    // separate from whatever a raised iteration request below adds on top,
    // so this always reads back the value this scene was actually asked for.
    void setSolverSettings(const Physics::ContactSolverSettings& settings);
    const Physics::ContactSolverSettings& solverSettings() const
    {
        return mBaseSolverSettings;
    }

    // A jointed chain (a ragdoll, say) can need more velocity/position
    // iterations than this scene's own solver settings ask for, without that
    // becoming every other scene's cost: this raises the solver's EFFECTIVE
    // iteration counts to at least `velocityIterations`/`positionIterations`
    // - never below what setSolverSettings() itself already asked for, and
    // never lower than another live request already raised it to - and
    // returns a token identifying this one raise. Release it (below) once
    // whatever asked for it is gone; the effective counts drop back to
    // whatever the next-highest live request needs, or to the scene's own
    // setSolverSettings() value with none left. Iterations only: baumgarte/
    // slop/restitutionThreshold stay whatever setSolverSettings() last set,
    // no requester touches those. Token 0 is never issued, so a caller can
    // use it as "no request pending" without a separate bool.
    u32 requestSolverIterations(u32 velocityIterations, u32 positionIterations);
    // No-op for token 0 or one already released. Safe to call from a
    // destructor - it touches no GameObject, only mContactSolver.
    void releaseSolverIterations(u32 token);

    void setContactEventCallback(Physics::ContactEventCallback callback, void* userData);
    void setPhysicsStepCallback(Physics::PhysicsStepCallback callback, void* userData);
    void setContactPersistence(u32 steps);
    u32 contactPersistence() const
    {
        return mContactPersistence;
    }
    void setContactMargin(f32 margin);
    f32 contactMargin() const
    {
        return mContactMargin;
    }
    void markStaticBroadphaseDirty();

    // Consumes `deltaTime` in fixed steps, keeping the remainder for next
    // time.
    void updatePhysics(f32 deltaTime);
    // One step, exactly. What the tests drive.
    void stepPhysics(f32 duration);
    // Split so a debug panel can isolate one technique at a time - a shape
    // hides a contact sitting inside it, and a stack of contact normals
    // clutters the read on which shape is which.
    void debugDrawPhysicsShapes() const;
    void debugDrawPhysicsContacts() const;
    void debugDrawPhysicsJoints() const;
    // Every Vehicle and Motorcycle's wheels, not only the selected one -
    // suspension travel, its clamp limits, the wheel disc at its actual
    // (not rest) length, steered. `showContacts` adds the contact point and
    // normal, split out the same reason debugDrawPhysicsContacts() is its
    // own flag: a contact readout is a second thing to read, not everyone
    // wants both at once.
    void debugDrawVehicles(bool showWheels, bool showContacts) const;

    bool raycast(const Ray& ray, f32 maxDistance, const Physics::QueryFilter& filter,
                Physics::WorldRayHit& hit) const;
    void overlapSphere(const glm::vec3& centre, f32 radius, const Physics::QueryFilter& filter,
                       std::vector<Physics::RigidBody*>& out) const;
    void queryAABB(const AABB& bounds, const Physics::QueryFilter& filter,
                  std::vector<Physics::RigidBody*>& out) const;

    // Lightweight area effects. Radial strength is signed: positive pushes
    // away (explosion), negative pulls inward (attraction). Effects decay
    // linearly to zero at radius and only affect dynamic bodies accepted by
    // the query filter. An impulse is instantaneous; forces must be added
    // before stepPhysics() and are integrated during that step.
    u32 applyRadialImpulse(const glm::vec3& centre, f32 radius, f32 strength,
                           const Physics::QueryFilter& filter = Physics::QueryFilter());
    // Same falloff and direction, but `speed` is a velocity change in m/s
    // given to every body regardless of its mass - an articulated body keeps
    // its parts moving together instead of the light ones outrunning the
    // heavy ones.
    u32 applyRadialVelocity(const glm::vec3& centre, f32 radius, f32 speed,
                            const Physics::QueryFilter& filter = Physics::QueryFilter());
    u32 addRadialForce(const glm::vec3& centre, f32 radius, f32 strength,
                       const Physics::QueryFilter& filter = Physics::QueryFilter());
    u32 addDirectionalForce(const glm::vec3& centre, f32 radius, const glm::vec3& force,
                            const Physics::QueryFilter& filter = Physics::QueryFilter());

    usize contactCount() const
    {
        return mContacts.size();
    }
    const std::vector<Physics::Contact>& contacts() const
    {
        return mContacts;
    }

    // Collects every visible object into `list` from the active camera, the
    // same call Engine::render() makes internally. Public so a demo driving
    // its own multi-pass frame (a planar reflection sub-pass, e.g.) can still
    // use Scene for object management without Engine's own render() owning
    // the whole frame. `filter` is applied the same way RenderList::submit()
    // always has: only objects whose material carries every one of these
    // flags are kept, so a reflection sub-pass can ask for MaterialReflection
    // and skip the rest of the scene without a second, hand-submitted list.
    bool buildRenderList(RenderList& list, u32 filter = 0);

    // Same, but from an explicit view instead of the active Camera - an
    // editor's own free-look observer wants to cull/submit against wherever
    // it currently is without that view ever becoming the scene's one
    // Camera (owning an entity just to hold a view/projection pair is the
    // patch; this is what removes the need for one). cameraPosition alone,
    // not a full transform, because nothing downstream (terrain LOD,
    // landscape/forest distance culling, the frustum built from
    // viewProjection) reads anything else about the viewer.
    // occlusionView false = a bystander (the editor's observer): frustum
    // culling only, no occlusion verdicts or bookkeeping touched.
    // previewOcclusion lets a bystander apply the game camera's verdicts
    // read-only.
    bool buildRenderList(RenderList& list, const glm::mat4& viewProjection,
                         const glm::vec3& cameraPosition, u32 filter = 0,
                         bool occlusionView = true, bool previewOcclusion = false);

    // Rebuilds the static spatial index (SceneBVH) from every current
    // MeshRenderer whose owner GameObject::isStatic(). Membership changes
    // (add/remove renderer, setStatic(), setMesh()) also mark it dirty and
    // rebuild lazily before the next camera/shadow query. Static transforms
    // are still a caller promise: moving one requires an explicit rebuild.
    void rebuildStaticIndex();
    const SceneBVH& staticIndex() const
    {
        return mStaticIndex;
    }
    // Straight from the last buildRenderList()/updateOcclusionQueries() call
    // - for a debug panel to show directly, since stdout from a background
    // run does not reliably reach whoever is reading it.
    usize lastStaticHitCount() const
    {
        return mStaticHits.size();
    }
    usize lastOcclusionCandidateCount() const
    {
        return mOcclusionCandidates.size();
    }
    usize lastOcclusionHiddenCount() const
    {
        usize hidden = 0;
        for (const SceneBVH::Hit& hit : mStaticHits)
            if (!mStaticIndex.lastVisible(hit.entryIndex))
                ++hidden;
        return hidden;
    }

    // A/B switch for comparison, not something a shipped scene toggles:
    // false makes buildRenderList() fall the static set back through the
    // same per-renderer loop the dynamic objects already use, as if the BVH
    // did not exist. The tree itself is left alone, just unused.
    void setStaticCullingEnabled(bool enabled)
    {
        mStaticCullingEnabled = enabled;
    }
    bool staticCullingEnabled() const
    {
        return mStaticCullingEnabled;
    }

    // The dynamic counterpart to the static BVH: a BVH over every
    // MeshRenderer whose owner is not static, so moving objects are spatially
    // culled instead of the per-renderer scan. Unlike the static index it is
    // refreshed automatically - buildRenderList() rebuilds it when the
    // renderer set changes, refits it every frame, and rebuilds it in the
    // background, so there is no manual rebuild to keep in sync. Off by
    // default: turning it on is the opt-in
    // that trades the linear dynamic loop for the octree query; turning it
    // back off restores the old loop exactly.
    void rebuildDynamicIndex();
    // Applies the dirty queue to mDynamicBounds, then refits and fires the
    // background rebuild. Called once per buildRenderList().
    void refreshDynamicBounds();
    void updateDynamicTree();
    static void buildDynamicTreeJob(void* userData);
    void setDynamicLeafCapacity(u32 capacity);
    void setDynamicCullingEnabled(bool enabled);
    bool dynamicCullingEnabled() const
    {
        return mDynamicCullingEnabled;
    }
    const BoundsTree& dynamicIndex() const
    {
        return mDynamicTree;
    }

    // What a debug panel wants to show, gathered in one place so the panels
    // do not have to know which structure is behind it - the last time that
    // leaked out, swapping the octree for a BVH broke four of them.
    struct DynamicIndexStats
    {
        u32 entryCount = 0;
        u32 nodeCount = 0;
        u32 depth = 0;
        u32 nodesVisited = 0;    // last query
        u32 entriesAccepted = 0; // last query, after the exact test
        // Total node surface area over the root's. Climbs as refits let node
        // boxes overlap and drops when the background rebuild is swapped in.
        f32 quality = 0.0f;
        bool rebuildPending = false;
    };
    DynamicIndexStats dynamicIndexStats() const;
    // Straight from the last buildRenderList() call - for a debug panel.
    usize lastDynamicHitCount() const
    {
        return mDynamicHits.size();
    }
    // Debug: box() for every dynamic octree node + entry, like
    // debugDrawOcclusion() is for the static BVH. Must run before
    // Engine::render() like any other DebugDraw call.
    void debugDrawDynamicIndex(bool leavesOnly = false, bool drawEntries = true) const;

    // Off by default until verified on a scene big enough to matter (the
    // static BVH already handles Sponza/Bistro-sized frustum culling;
    // occlusion is the next win only once something is actually hidden
    // behind something else). Toggling never rebuilds the BVH - the queries
    // are created once in rebuildStaticIndex() and just go unread while this
    // is off, exactly like setStaticCullingEnabled() leaves the tree built
    // but unused.
    void setOcclusionQueryEnabled(bool enabled)
    {
        mOcclusionQueryEnabled = enabled;
    }
    bool occlusionQueryEnabled() const
    {
        return mOcclusionQueryEnabled;
    }

    // Reads last frame's occlusion result for every entry buildRenderList()
    // saw this frame (mStaticHits, still holding this frame's static hits -
    // nothing else repopulates it in between) and launches this frame's
    // query for each, testing depth-only against `depthTarget`. Call once,
    // right after the depth prepass has written real geometry into that
    // target and before the Forward pass reads buildRenderList()'s result -
    // next frame's buildRenderList() is what actually acts on what gets
    // measured here. A no-op when setOcclusionQueryEnabled() is off.
    void updateOcclusionQueries(TargetHandle depthTarget, const glm::mat4& viewProjection,
                                const glm::vec3& cameraPosition);

    // One box per entry buildRenderList() saw this frame (mStaticHits, same
    // scratch updateOcclusionQueries() reads) - green if visible (including
    // one never tested at all, too small/close to be worth it - see
    // updateOcclusionQueries() - since it defaults to visible and is drawn
    // unconditionally either way), red if measured occluded last frame.
    // Emits into DebugDraw3D, so it must run before Engine::render() the
    // same way any other DebugDraw call does - that pass clears the list at
    // the start of the frame.
    void debugDrawOcclusion() const;

    // Picks a world position + normal under a screen point by reading the
    // depth buffer the frame already wrote - no CPU raycast, so it hits
    // whatever actually drew (grass built in the vertex shader, dynamic
    // meshes, ...). Lives here rather than on DecalSystem: picking is not a
    // decal concern. mouseX/mouseY are window pixels (origin top-left);
    // depth is the frame's depth texture at its own size. Returns false when
    // the pixel has no geometry (sky or background).
    static bool pickSurface(TextureHandle depth, u32 depthWidth, u32 depthHeight, f32 mouseX,
                            f32 mouseY, u32 windowWidth, u32 windowHeight,
                            const glm::mat4& inverseProjection, const glm::mat4& inverseView,
                            glm::vec3& outPosition, glm::vec3& outNormal);

    // Nearest GameObject whose MeshRenderer's world AABB the ray crosses, or
    // nullptr - inactive objects and hidden ones (isVisibleInHierarchy()
    // false) are skipped, same as what actually draws. A plain recursive
    // walk with a per-object AABB test, not a tree descent: editor click
    // picking is once per click, not the per-frame cost mStaticIndex/
    // mDynamicIndex's own frustum queries exist to spare.
    GameObject* pickObject(const Ray& ray, f32* outDistance = nullptr) const;

    GameObject* pickDynamicObject(const Ray& ray, f32* outDistance = nullptr);

    // GameObject whose world AABB contains a world point - meant to follow up
    // a pickSurface() hit with the object that actually owns that surface
    // point, which is exact even for concave meshes a ray-vs-AABB pickObject()
    // would get wrong (the box is hit, but from an angle no triangle there
    // actually faces). Ties (nested/overlapping boxes) go to the smallest
    // volume, the tighter fit around the point.
    GameObject* pickObjectAtPoint(const glm::vec3& point) const;

    // Same idea as pickObjectAtPoint(), one level down - which of `object`'s
    // own MeshRenderer submeshes (by SubMesh::bounds, its own coarse AABB,
    // never actual triangles - same precision level pickObjectAtPoint()
    // itself works at) contains a world point already known to be on this
    // object. -1 if `object` has no MeshRenderer, no mesh, or the point
    // falls outside every submesh's box. materialSlot IS the index
    // InspectorPanel's per-slot material list already uses, so a caller
    // wanting "which material did the user just click" needs nothing more
    // than this. `outSubmesh`, when given, additionally receives the index of
    // the winning submesh within Mesh::submeshes (-1 on a miss): several
    // submeshes can share one materialSlot, so the slot alone cannot say
    // which box was actually hit - what a caller wanting to outline exactly
    // the piece under the cursor needs.
    static s32 pickSubmeshAtPoint(const GameObject& object, const glm::vec3& point,
                                  s32* outSubmesh = nullptr);

    // Set by the editor host once, right after it creates this Scene - never
    // by runtime/ itself. Gameplay code checks this to skip logic that only
    // makes sense standalone (input capture, cursor locking, ...) while the
    // editor's own camera and gizmos are what the user is actually driving.
    bool runningInEditor() const
    {
        return mRunningInEditor;
    }
    void setRunningInEditor(bool value)
    {
        mRunningInEditor = value;
    }

    // Load file-backed meshes on a worker instead of blocking the load call.
    // The editor gets this from runningInEditor() so its window keeps
    // answering; a standalone caller that wants to draw a loading screen
    // rather than freeze needs to ask for it, and must then pump frames
    // until Assets().pendingAsyncMeshLoads() reaches zero - until it does,
    // the meshes exist as valid but empty handles that draw nothing.
    bool asyncMeshLoad() const
    {
        return mAsyncMeshLoad;
    }
    void setAsyncMeshLoad(bool value)
    {
        mAsyncMeshLoad = value;
    }

private:
    friend class Engine;
    friend class GameObject;

    struct PendingAdd
    {
        GameObject* object = nullptr;
        GameObject* parent = nullptr;
    };

    // ShadowCasterSource override. Private on purpose, unlike
    // buildRenderList above: callers reach it through the ShadowCasterSource&
    // interface, where it is public, never through a concrete Scene&. No
    // position is taken for setCamera(): the sort key it would feed only
    // orders a depth-only pass for early-Z, which does not affect
    // correctness, and a directional light has no position to give it.
    bool buildShadowList(RenderList& list, const glm::mat4& viewProjection, u32 filter,
                         const Sphere* cullSphere = nullptr, MeshHandle exclude = MeshHandle(),
                         u64 excludeObjectId = 0, bool reflectionCapture = false,
                         const std::vector<Plane>* casterPlanes = nullptr,
                         f32 minCasterExtent = 0.0f) override;
    void registerBranch(GameObject* object);
    void unregisterBranch(GameObject* object);
    void componentAdded(Component* component);
    void componentRemoved(Component* component);
    void compactComponentLists();
    // Discards mWaypointNetwork and rebuilds it from `source`, whose nodes
    // are baked through the owner's world transform - A* searches in world
    // space while the component authors in local space.
    void rebuildWaypointNetwork(const Waypoints& source) const;
    void debugFlagsChanged(GameObject* object, u32 previousFlags);
    void flushChanges();
    void queueDynamicBoundsUpdate(GameObject* object);
    void invalidateSpatialIndexes();
    void reapplyHiddenSubmeshes();
    void clearDynamicBoundsQueue();

    // Lazily created on the first updateOcclusionQueries() call - a scene
    // that never turns the toggle on never pays for these.
    bool setupOcclusionQueryResources();
    // Grows mOcclusionBlock to fit at least `count` entries, each at its own
    // mOcclusionBlockStride offset. Never shrinks - a scene's worst-case
    // frame stays the buffer's size for the rest of the run, the same
    // trade-off DepthPass's own instance buffer already makes.
public:
    // Frames to spread the occlusion queries over. 1 measures every entry
    // every frame, which is what the reference does; higher divides the
    // per-frame cost and multiplies how stale a verdict can get. A debug
    // panel wants this as a slider - the trade only shows up under a real
    // scene, and the number that suits one does not suit another.
    void setOcclusionStagger(u32 frames)
    {
        mOcclusionStagger = glm::max(frames, 1u);
    }
    u32 occlusionStagger() const
    {
        return mOcclusionStagger;
    }
    // Queries actually issued last frame - what the stagger divides.
    u32 lastOcclusionQueryCount() const
    {
        return mLastOcclusionQueryCount;
    }
    u32 lastOcclusionResultCount() const
    {
        return mLastOcclusionResultCount;
    }
    u32 lastOcclusionPendingCount() const
    {
        return mLastOcclusionPendingCount;
    }

private:
    u32 mOcclusionStagger = 2;
    u32 mLastOcclusionQueryCount = 0;
    u32 mLastOcclusionResultCount = 0;
    u32 mLastOcclusionPendingCount = 0;

    bool ensureOcclusionBlockCapacity(u32 count);
    bool ensureOcclusionResultCapacity(u32 count);
    // Applies the verdicts sitting in one result buffer's mapping.
    void readOcclusionResults(u32 bufferIndex);

    // What survives the per-hit poll+filter pass in updateOcclusionQueries(),
    // waiting for its turn in the batched upload - the query is launched
    // against a model matrix that by then lives at a stable offset instead
    // of being overwritten out from under a draw still in flight.
    struct OcclusionCandidate
    {
        QueryHandle query;
        u32 entryIndex = 0;
        AABB worldBounds;
    };

    // Stamps ids and hands out pointers for them. Both cover every object
    // this Scene owns, registered or merely detached by remove(), because a
    // detached object keeps its id and can be put back - a delete/undo pair
    // is exactly that. An entry only goes when the object is deleted.
    void stampId(GameObject* object);
    void forgetIdBranch(GameObject* object);

    GameObject mRoot;
    Camera* mActiveCamera = nullptr;
    DirectionalLight* mSunLight = nullptr;
    u64 mNextId = 1;
    HashMap<u64, GameObject*> mObjectsById;
    std::vector<GameObject*> mObjects;
    std::vector<MeshRenderer*> mRenderers;
    SceneBVH mStaticIndex;

    // Dynamic geometry, double buffered the way the reference does it
    // (wiScene.cpp: collider_bvh / collider_bvh_next). Every frame the live
    // tree is REFITTED - shape kept, boxes recomputed, one linear pass - and
    // a full rebuild is fired on the pool to be swapped in next frame. The
    // tree is therefore never more than one frame from a fresh build, the
    // rebuild never touches the frame's critical path, and there is no
    // threshold to tune.
    //
    // Measured before replacing the octree that used to be here: at 26000
    // objects with everything moving, refit 0.401 ms against the octree's
    // 3.253 ms update, and the frustum query 0.402 ms against 0.660 ms. The
    // refit does not care how much moved - the octree pays per dirty object,
    // this pays the same either way.
    BoundsTree mDynamicTree;
    BoundsTree mDynamicTreeNext;
    // Payload, parallel to mDynamicBounds: the tree hands back indices.
    std::vector<MeshRenderer*> mDynamicRenderers;
    HashMap<const MeshRenderer*, u32> mDynamicRendererIndex;
    // Live boxes, kept current by the dirty queue and handed to refit().
    std::vector<AABB> mDynamicBounds;
    // The background build reads its OWN copy. Handing it the live array
    // would be a data race for the sake of saving a memcpy - and the copy is
    // one, over a few hundred kilobytes.
    std::vector<AABB> mDynamicBuildBounds;
    std::vector<u32> mDynamicCandidates;
    JobGroup mDynamicBuildJob;
    bool mDynamicBuildPending = false;
    // Ticks once per buildRenderList() call - SceneBVH::justEnteredView()'s
    // "how long since this entry was last in the camera's frustum" clock.
    u32 mFrameNumber = 0;
    std::vector<SceneBVH::Hit> mStaticHits;       // scratch, reused every buildRenderList() call
    std::vector<SceneBVH::Hit> mBystanderHits;
    std::vector<SceneBVH::Hit> mShadowStaticHits; // scratch, reused every buildShadowList() call
    std::vector<MeshRenderer*> mDynamicHits;   // scratch, reused every buildRenderList() call
    std::vector<MeshRenderer*> mBystanderDynamicHits;
    // Dynamic renderers deliberately excluded from the tree (currently
    // skinned meshes). Rebuilt with the index, never rediscovered per frame.
    std::vector<MeshRenderer*> mDynamicLinearFallback;
    // Object ids rather than pointers: remove/destroy can happen before the
    // next render and stale ids can then be ignored safely.
    std::vector<u64> mDynamicBoundsDirty;
    bool mRunningInEditor = false;
    bool mAsyncMeshLoad = false;
    bool mStaticCullingEnabled = true;
    bool mOcclusionQueryEnabled = false;
    bool mDynamicCullingEnabled = false;
    // A static renderer was added, removed, or changed membership/mesh.
    // Rebuild before either the camera or a shadow pass can query the BVH;
    // otherwise its entries may still contain a freed MeshRenderer pointer.
    bool mStaticIndexDirty = true;
    // Renderer set changed (or the toggle was turned on) - buildRenderList()
    // rebuilds the octree when this is set.
    bool mDynamicIndexDirty = true;

    // A single shared unit cube (positions only, [-1, 1]^3) stands in for
    // every entry's real geometry in the occlusion query itself - the query
    // only needs to know whether *something* at that box would be visible,
    // and testing the box instead of however many thousand vertices the
    // real submesh has is strictly cheaper and never less correct (a box
    // conservatively bounds the mesh it replaces).
    PipelineHandle mOcclusionPipeline;
    // One buffer, all of this frame's entries written into it once before
    // the draw loop (each at its own aligned offset) instead of rewriting
    // the same bytes before every draw - the GPU may still be reading last
    // entry's data when the next write lands, and a driver has to stall the
    // CPU to keep that safe. A distinct offset per entry never overlaps a
    // read in flight, so nothing has to wait.
    BufferHandle mOcclusionBlock;
    u32 mOcclusionBlockCapacity = 0; // entries, not bytes
    u32 mOcclusionBlockStride = 0;   // bytes between entries, alignment-padded
    BufferHandle mOcclusionCubeVertices;
    BufferHandle mOcclusionCubeIndices;
    // Scratch, reused every updateOcclusionQueries() call - cleared, not
    // freed, so a scene's worst-case frame is the only frame that ever pays
    // for growing them.
    std::vector<OcclusionCandidate> mOcclusionCandidates;

    // Query results, resolved into a buffer on the GPU and read from its
    // mapping a frame later. Two of them: one is being written by this
    // frame's resolve while the other holds last frame's, which is what
    // makes the read a plain memory access with nothing to wait for.
    //
    // This replaces asking the driver per query whether a result was ready.
    // That question is not free even in its non-blocking form - it has to
    // flush the command buffer the query's own end packet is still sitting
    // in, dragging the frame's submission forward into a wait. The reference
    // sidesteps it the same way (wiRenderer's OcclusionCulling_Resolve into
    // queryResultBuffer[], read from mapped_data next frame).
    static constexpr u32 kOcclusionResultBuffers = 2;
    BufferHandle mOcclusionResults[kOcclusionResultBuffers];
    // Which entry each slot in the result buffer belongs to, recorded when
    // the query is launched - the buffer is a flat array and has no idea.
    std::vector<u32> mOcclusionResultOwners[kOcclusionResultBuffers];
    u32 mOcclusionResultCapacity = 0;
    u32 mOcclusionResultIndex = 0;
    std::vector<u8> mOcclusionBlockScratch;
    std::vector<Terrain*> mTerrains;
    std::vector<Landscape*> mLandscapes;
    std::vector<Road*> mRoads;
    std::vector<Forest*> mForests;
    std::vector<Grass*> mGrass;
    std::vector<Hair*> mHair;
    std::vector<Ocean*> mOceans;
    std::vector<ParticleEffect*> mParticleEffects;
    // Flat event lists avoid scanning ComponentType::Count slots for every
    // object. In script-heavy scenes most objects only carry one component,
    // so this keeps the frame cost proportional to live components instead
    // of objects times possible component types.
    std::vector<Component*> mUpdateComponents;
    std::vector<Component*> mLateUpdateComponents;
    bool mComponentListsDirty = false;
    std::vector<Animator*> mAnimators;
    std::vector<BoneAttachment*> mBoneAttachments;
    std::vector<TagAttachment*> mTagAttachments;
    std::vector<Camera*> mCameras;
    std::vector<Light*> mLights;
    std::vector<ReflectionProbe*> mReflectionProbes;
    std::vector<Collider*> mColliders;
    // Scene-side ragdolls need a dedicated pre-physics pass: a script can
    // move their owner in the generic component pass regardless of component
    // registration order, and all internal bodies must see that transform
    // before this frame's broadphase is built.
    std::vector<Component*> mRagdolls;
    // Stepped from inside the fixed physics substep (see mPhysicsStepCallback's
    // own call site) rather than through that single user-facing slot - two
    // vehicles would otherwise clobber each other there, and a demo still
    // needs that slot free for its own per-step logic.
    std::vector<Component*> mVehicles;
    // Same reasoning as mVehicles: MotorcycleController::preUpdate/postUpdate
    // must wrap the vehicle's own update() within one fixed step, which only
    // this dedicated list guarantees.
    std::vector<Component*> mMotorcycles;
    // Untyped, like mVehicles - nothing here is ever iterated for its own
    // sake, only counted (mirrorCount()/waterCount()) so the Inspector can
    // warn when more than one surface competes for Renderer::
    // executeReflection()'s single plane per frame.
    std::vector<Component*> mMirrors;
    std::vector<Component*> mWaters;
    CollisionWorld mCollisionWorld;

    // ----------------------------------------------------------- physics
    struct CachedContactPoint
    {
        glm::vec3 position{0.0f};
        f32 normalImpulse = 0.0f;
        f32 tangentImpulse[2] = {0.0f, 0.0f};
    };
    struct CachedContactPair
    {
        static constexpr u32 MaxPoints = Physics::ContactManifold::MaxPoints * 4;
        CachedContactPoint points[MaxPoints];
        u32 count = 0;
        u32 lastStep = 0;
        bool reported = false;
        Physics::RigidBody* bodyA = nullptr;
        Physics::RigidBody* bodyB = nullptr;
    };
    struct BulletSweep
    {
        Physics::RigidBody* body = nullptr;
        glm::vec3 previousPosition{0.0f};
    };
    static u64 pairKey(const Physics::RigidBody& a, const Physics::RigidBody& b);
    void rebuildStaticBroadphase();
    void warmStartFromCache(const CachedContactPair* cached, Physics::ContactManifold& manifold);
    void storeInCache(const Physics::RigidBody& a, const Physics::RigidBody& b,
                      const Physics::ContactManifold& manifold);
    void emitContactExits();
    u32 islandRoot(u32 index);
    void propagateSleep();
    void solveBulletSweeps();
    void dispatchContactEvents();
    // Re-runs notifyColliderShapeChanged() for every GameObject a collider
    // change touched while mPhysicsStepping was true - rebuilding a body's
    // shape mid-step would mutate what broadphase/narrowphase are reading
    // this same step, the same hazard addBody()/removeBody() already refuse
    // on. Drained right after the flag drops, alongside dispatchContactEvents().
    void drainColliderShapeQueue();
    // Recomputes mContactSolver's settings as mBaseSolverSettings with
    // velocity/positionIterations maxed against every live entry in
    // mSolverIterationRequests - called after every change to either.
    void applySolverIterations();

    std::vector<Physics::RigidBody*> mRigidBodies;
    // Object ids, not pointers or Components: the object (or the collider
    // that triggered this) can be destroyed before the queue drains, and a
    // stale id is then dropped rather than dereferenced. See
    // mDynamicBoundsDirty for the same reasoning.
    std::vector<u64> mColliderShapeDirty;
    bool mPhysicsStepping = false;
    bool mDispatchingContactEvents = false;
    u32 mNextBodyKey = 1;
    Physics::Broadphase mDynamicBroadphase;
    BoundsTree mStaticBroadphase;
    std::vector<AABB> mStaticBounds;
    std::vector<Physics::RigidBody*> mStaticBodies;
    std::vector<Physics::BroadphaseProxy> mDynamicProxies;
    std::vector<Physics::BroadphasePair> mDynamicPairs, mPairs;
    std::vector<u32> mStaticCandidates;
    bool mStaticBroadphaseDirty = true;
    std::vector<Physics::ContactManifold> mManifolds;
    std::vector<Physics::Contact> mContacts;
    std::vector<Physics::Joint*> mJoints;
    std::vector<Physics::Joint*> mJointComponents;
    std::vector<Physics::ContactEventInfo> mContactEventQueue, mContactEventsDispatching;
    HashMap<u64, CachedContactPair> mContactCache;
    std::vector<u32> mIslandParent;
    std::vector<u8> mIslandAwake;
    std::vector<BulletSweep> mBulletSweeps;
    Physics::ContactSolver mContactSolver;
    // What setSolverSettings() itself last authored - the scene's own
    // baseline, unaffected by any requestSolverIterations() raise. mContactSolver
    // is always given this with velocity/positionIterations maxed against
    // mSolverIterationRequests (applySolverIterations() in the .cpp), never
    // this struct directly.
    Physics::ContactSolverSettings mBaseSolverSettings;
    struct SolverIterationRequest
    {
        u32 token = 0;
        u32 velocityIterations = 0;
        u32 positionIterations = 0;
    };
    std::vector<SolverIterationRequest> mSolverIterationRequests;
    u32 mNextSolverIterationToken = 1;
    glm::vec3 mGravity{0.0f, -9.81f, 0.0f};
    f32 mFixedStep = 1.0f / 120.0f;
    f32 mPhysicsAccumulator = 0.0f;
    u32 mMaxPhysicsStepsPerUpdate = 8;
    bool mPhysicsInterpolation = true;
    // mPhysicsAccumulator / mFixedStep right after updatePhysics()'s while
    // loop stops - how far into the step that has not run yet the current
    // frame falls. 1.0f with interpolation off, so pullBodyPose() always
    // takes its alpha == 1.0f path and reads exactly like before this existed.
    f32 mPhysicsAlpha = 1.0f;
    u32 mPhysicsStepIndex = 0;
    u32 mContactPersistence = 2;
    f32 mContactMargin = 0.04f;
    Physics::ContactEventCallback mContactEventCallback = nullptr;
    void* mContactEventUserData = nullptr;
    Physics::PhysicsStepCallback mPhysicsStepCallback = nullptr;
    void* mPhysicsStepUserData = nullptr;

    // ----------------------------------------------------------------- AI
    // Holds appear in mAgents while updateAgents() is running - an agent
    // destroyed by its own callback - and are swept up when it finishes.
    std::vector<Agent*> mAgents;
    bool mAgentsUpdating = false;
    bool mAgentsDirty = false;

    // Every Obstacle component attached, and the shapes of the live subset
    // of them - the second is derived from the first by rebuildObstacleGroup()
    // and is what the avoidance behaviors read.
    std::vector<Obstacle*> mObstacleComponents;
    std::vector<AI::Obstacle*> mObstacleGroup;

    std::vector<NavMeshSurface*> mNavMeshSurfaces;

    // Every Waypoints component attached, and the graph A* actually searches,
    // built from the first live one. Owned; the source and revision it was
    // built from are kept so waypointNetwork() can tell a stale cache from a
    // current one without rebuilding to find out.
    std::vector<Waypoints*> mWaypointComponents;
    mutable AI::WaypointNetwork* mWaypointNetwork = nullptr;
    mutable const Waypoints* mWaypointNetworkSource = nullptr;
    mutable u32 mWaypointNetworkRevision = 0;
    mutable glm::mat4 mWaypointNetworkTransform = glm::mat4(1.0f);

    std::vector<GameObject*> mDebugObjects;
    std::vector<PendingAdd> mPendingAdd;
    std::vector<GameObject*> mPendingRemove;
    std::vector<GameObject*> mPendingDestroy;
    std::vector<GameObject*> mDetached;
    f32 mDeltaTime = 0.0f;
};

} // namespace Radion

#endif // RADION_SCENE_H
