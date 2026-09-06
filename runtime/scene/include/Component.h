#ifndef RADION_COMPONENT_H
#define RADION_COMPONENT_H

#include "Types.h"

namespace Radion
{

class GameObject;

enum class ComponentType : u8
{
    Camera,
    MeshRenderer,
    ManualMesh,
    Animator,
    BoneAttachment,
    FreeFly,
    FPS,
    Orbit,
    Maya,
    ActionRunner,
    PathAnimator,
    RibbonTrail,
    Terrain,
    Landscape,
    Road,
    Forest,
    Grass,
    Hair,
    Ocean,
    ParticleEffect,
    Light,
    Script,
    CharacterController,
    Billboard,
    Text3D,
    ParticleEmitter,
    Beam,
    ReflectionProbe,
    ThirdPerson,
    SelfDestroy,
    Waypoints,
    NavMeshSurface,
    VoxelWorld,
    Collider,
    AudioPlayer,
    TiledTerrain,
    UiCanvas,
    UiPanel,
    UiLabel,
    UiButton,
    UiCheckBox,
    UiSlider,
    RigidBody,
    Joint,
    Agent,
    Obstacle,
    Ragdoll,
    SoftBody,
    BoxCollider,
    SphereCollider,
    CapsuleCollider,
    PlaneCollider,
    MeshCollider,
    Fracture,
    MorphRenderer,
    TagAttachment,
    Vehicle,
    Motorcycle,
    SkidMarks,
    Water,
    Mirror,
    Count
};

enum ComponentEventFlags : u8
{
    ComponentEventNone = 0,
    ComponentEventUpdate = 1 << 0,
    ComponentEventLateUpdate = 1 << 1
};

// Most components are composable. Types that model one authoritative state
// for an object (a physics body, terrain generator, or skeleton) remain
// explicitly exclusive even though the storage supports sibling instances.
bool componentTypeAllowsMultiple(ComponentType type);

class Component;

// A component's ComponentType normally identifies its class outright, so
// finding the slot occupied is proof enough and this default says so. Where
// several classes share one type - the four light classes all register as
// ComponentType::Light - it is specialised next to them to consult whatever
// runtime discriminator they carry. All typed GameObject queries go through
// this predicate so a shared type slot can still hold several concrete
// component classes.
template <class T> struct ComponentMatch
{
    static bool test(const Component*)
    {
        return true;
    }
};

class Component
{
public:
    static constexpr usize InvalidSceneListIndex = static_cast<usize>(-1);

    virtual ~Component() = default;

    Component(const Component&) = delete;
    Component& operator=(const Component&) = delete;

    GameObject* owner() const;
    ComponentType type() const;
    u32 id() const;
    bool active() const;
    void setActive(bool active);

protected:
    explicit Component(ComponentType type, u8 events = ComponentEventNone);
    virtual void onAwake();
    virtual void onStart();
    virtual void onEnable();
    virtual void onDisable();
    virtual void onUpdate(f32 deltaTime);
    virtual void onLateUpdate(f32 deltaTime);
    virtual void onDestroy();

private:
    friend class GameObject;
    friend class Scene;

    void attached();
    void detached();

    GameObject* mOwner = nullptr;
    Component* mPreviousSibling = nullptr;
    Component* mNextSibling = nullptr;
    ComponentType mType;
    u32 mLocalId = 0;
    u8 mEvents;
    bool mActive = true;
    bool mStarted = false;
    // Scene owns flat event lists so its frame loop only touches components
    // that actually exist. These are tombstone positions while a callback is
    // in flight; Scene compacts the lists once the frame is complete.
    usize mSceneUpdateIndex = InvalidSceneListIndex;
    usize mSceneLateUpdateIndex = InvalidSceneListIndex;
};

} // namespace Radion

#endif // RADION_COMPONENT_H
