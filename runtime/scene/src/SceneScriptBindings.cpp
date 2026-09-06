#include "PCH.h"

#include "SceneScriptBindings.h"

#include "Agent.h"
#include "Animation.h"
#include "AssetManager.h"
#include "AudioPlayer.h"
#include "Beam.h"
#include "Billboard.h"
#include "BoxCollider.h"
#include "Camera.h"
#include "CapsuleCollider.h"
#include "CharacterController.h"
#include "Component.h"
#include "DebugDraw3D.h"
#include "FractureComponent.h"
#include "GameObject.h"
#include "GPU.h"
#include "Grass.h"
#include "Light.h"
#include "MeshCollider.h"
#include "MeshRenderer.h"
#include "MorphRenderer.h"
#include "NavMeshSurface.h"
#include "ParticleEffect.h"
#include "PlaneCollider.h"
#include "Prefab.h"
#include "RagdollComponent.h"
#include "Road.h"
#include "Scene.h"
#include "SceneSerializer.h"
#include "ScriptCache.h"
#include "SoftBodyComponent.h"
#include "SphereCollider.h"
#include "Terrain.h"
#include "VehicleComponent.h"
#include "MotorcycleComponent.h"
#include "NavMesh.h"
#include "PathPool.h"
#include "ZenBehaviour.h"

#include "zen/memory.h"
#include "zen/module.h"
#include "zen/object.h"
#include "zen/value.h"
#include "zen/vm.h"

#include <cstdlib>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

namespace Radion
{

static zen::ObjClass* findClass(zen::VM* vm, const char* name)
{
    const zen::Value value = vm->get_global(name);
    return zen::is_class(value) ? zen::as_class(value) : nullptr;
}

// Set once, when sceneScriptBindingsInit() defines "Vec3" - VM::get_global()
// is a linear scan over every global (vm.cpp), and makeVec3() is called from
// every get_position()/get_velocity()/... across every scripted object,
// every frame; findClass(vm, "Vec3") on each of those calls would rescan the
// whole global table each time for a class that never moves once defined.
static zen::ObjClass* gVec3Class = nullptr;

static zen::Value makeVec3(zen::VM* vm, const glm::vec3& v)
{
    if (!gVec3Class)
        return zen::val_nil();
    const zen::Value instance = vm->make_instance(gVec3Class);
    zen::ObjInstance* inst = zen::as_instance(instance);
    inst->fields[0] = zen::val_float(v.x);
    inst->fields[1] = zen::val_float(v.y);
    inst->fields[2] = zen::val_float(v.z);
    return instance;
}

// Every component handle and wrapper class registered here declares zero
// fields, and new_instance() leaves the field array null for those, so an
// is_instance() check alone is not enough to read x/y/z off a value: a script
// passing self.node where a Vec3 belongs would dereference null.
static bool isVec3Instance(zen::Value value)
{
    return zen::is_instance(value) && zen::as_instance(value)->num_fields >= 3;
}

static glm::vec3 readVec3(zen::Value instance)
{
    if (!isVec3Instance(instance))
        return glm::vec3(0.0f);
    zen::ObjInstance* inst = zen::as_instance(instance);
    return glm::vec3(static_cast<f32>(zen::to_number(inst->fields[0])),
                     static_cast<f32>(zen::to_number(inst->fields[1])),
                     static_cast<f32>(zen::to_number(inst->fields[2])));
}

// Cached the same way gVec3Class is - set once when "Color" is defined.
static zen::ObjClass* gColorClass = nullptr;

// baseColor/emissive are glm::vec4 (RGBA); Vec3 only carries xyz, so a
// getter that returned one would silently drop alpha. Built only from C++
// (get_base_color/get_emissive below), never constructed by a script.
static zen::Value makeColor(zen::VM* vm, const glm::vec4& c)
{
    if (!gColorClass)
        return zen::val_nil();
    const zen::Value instance = vm->make_instance(gColorClass);
    zen::ObjInstance* inst = zen::as_instance(instance);
    inst->fields[0] = zen::val_float(c.r);
    inst->fields[1] = zen::val_float(c.g);
    inst->fields[2] = zen::val_float(c.b);
    inst->fields[3] = zen::val_float(c.a);
    return instance;
}

// Cached the same way gVec3Class is - set once when "MoveResult" is defined.
static zen::ObjClass* gMoveResultClass = nullptr;

// CharacterController::move() returns its four fields by value rather than
// through the component's own getters (those only change in onUpdate()), so
// the whole result has to cross into script as one instance.
static zen::Value makeMoveResult(zen::VM* vm, const CharacterController::MoveResult& result)
{
    if (!gMoveResultClass)
        return zen::val_nil();
    const zen::Value instance = vm->make_instance(gMoveResultClass);
    zen::ObjInstance* inst = zen::as_instance(instance);
    inst->fields[0] = zen::val_bool(result.collided);
    inst->fields[1] = zen::val_bool(result.grounded);
    inst->fields[2] = makeVec3(vm, result.normal);
    inst->fields[3] = makeVec3(vm, result.displacement);
    return instance;
}

// A GameObject id, resolved against a Scene fresh on every call rather than
// cached as a pointer - id 0 is the reserved sentinel for the scene root
// (GameObject::id() never returns 0 for a real object; Scene.h:73), and any
// other id that Scene::findGameObject() no longer knows is an object that has
// been destroyed. Shared by every GameObject handle's self-resolution below
// and by readGameObject(), so a destroyed object simply stops resolving
// everywhere at once, the instant Scene::forgetIdBranch() drops its id -
// before the delete that follows it (Scene.cpp:1884-1885) - with no separate
// invalidation step required.
static GameObject* resolveGameObjectById(Scene* scene, u64 id)
{
    if (!scene)
        return nullptr;
    return id == 0 ? &scene->root() : scene->findGameObject(id);
}

// A GameObject handle carries the Scene it belongs to (as native_data) and
// the object's own id (its one field) rather than a raw GameObject* - see
// resolveGameObjectById() above for why. `scene` is passed in explicitly
// (not read off `object`) so a handle can still be built for the scene root,
// whose own GameObject::scene() is set but which callers may not always have
// resolved through an existing object first.
static zen::Value makeGameObjectValue(zen::VM* vm, Scene* scene, GameObject* object)
{
    zen::ObjClass* klass = findClass(vm, "GameObject");
    if (!klass || !scene || !object)
        return zen::val_nil();
    const zen::Value instance = vm->make_instance(klass);
    zen::ObjInstance* inst = zen::as_instance(instance);
    inst->native_data = scene;
    inst->fields[0] = zen::val_int((s64)object->id());
    return instance;
}

// Recorded once, when sceneScriptBindingsInit() defines "GameObject" - what
// readGameObject() below compares an argument's class against. Every
// component handle (Camera, ...) also carries a native_data pointer, so
// is_instance() alone cannot tell a GameObject handle from one of those; the
// class identity check is what makes readGameObject() safe to call on any
// argument a script hands in.
static zen::ObjClass* gGameObjectClass = nullptr;

// The inverse of makeGameObjectValue(): nullptr unless `value` is an
// instance of exactly the GameObject class (see gGameObjectClass above), or
// its id no longer resolves in its own Scene - a handle to an object that
// has since been destroyed reads as absent here, not as whatever now
// occupies its old address.
static GameObject* readGameObject(zen::Value value)
{
    if (!zen::is_instance(value) || zen::as_instance(value)->klass != gGameObjectClass)
        return nullptr;
    zen::ObjInstance* inst = zen::as_instance(value);
    Scene* scene = static_cast<Scene*>(inst->native_data);
    return resolveGameObjectById(scene, (u64)zen::to_integer(inst->fields[0]));
}

// AnimationLayer handles never keep an AnimationLayer* directly: Animator::layer()
// resizes mLayers on demand (Animation.cpp:90-95), so a pointer taken before a
// later get_layer() call could dangle once the vector reallocates. Nor do they
// keep the owning Animator* - the Animator itself can be removed out from
// under the handle - so the handle instead carries the Scene (as native_data),
// the owning GameObject's id and the layer index, the same by-id resolution as
// a GameObject handle, built fresh here instead of through
// ScriptCache::instanceFor().
static zen::Value makeAnimationLayerHandle(zen::VM* vm, GameObject* object, u32 index)
{
    zen::ObjClass* klass = findClass(vm, "AnimationLayer");
    if (!klass || !object || !object->scene())
        return zen::val_nil();
    const zen::Value instance = vm->make_instance(klass);
    zen::ObjInstance* inst = zen::as_instance(instance);
    inst->native_data = object->scene();
    inst->fields[0] = zen::val_int((s64)object->id());
    inst->fields[1] = zen::val_int((s64)index);
    return instance;
}

// Native methods called through a script dot-call ("self.set_position(...)")
// follow the ClassBuilder convention: self sits one slot before the args
// array the VM hands the native function, i.e. args[-1]. Resolves by id every
// call (see resolveGameObjectById) and returns nullptr once the object no
// longer exists - every go*() native below has to treat that as the normal
// "empty" case, never a reason to crash.
static GameObject* selfGameObject(zen::Value* args)
{
    zen::ObjInstance* inst = zen::as_instance(args[-1]);
    Scene* scene = static_cast<Scene*>(inst->native_data);
    return resolveGameObjectById(scene, (u64)zen::to_integer(inst->fields[0]));
}

static Scene* selfScene(zen::Value* args)
{
    return static_cast<Scene*>(zen::as_instance(args[-1])->native_data);
}

// Component classes (Camera, Light, ...) are handed to instances through
// ScriptCache::instanceFor() rather than makeGameObjectValue()'s bare "new
// wrapper every call" - see registerComponentClasses() - so their self is a
// zen_instance_data<T> cast, matching componentFromSelf in the reference.
static Component* selfComponent(zen::Value* args)
{
    return zen::zen_instance_data<Component>(args[-1]);
}

static Camera* selfCamera(zen::Value* args)
{
    return zen::zen_instance_data<Camera>(args[-1]);
}

static Light* selfLight(zen::Value* args)
{
    return zen::zen_instance_data<Light>(args[-1]);
}

static MeshRenderer* selfMeshRenderer(zen::Value* args)
{
    return zen::zen_instance_data<MeshRenderer>(args[-1]);
}

static CharacterController* selfCharacterController(zen::Value* args)
{
    return zen::zen_instance_data<CharacterController>(args[-1]);
}

static Physics::RigidBody* selfRigidBody(zen::Value* args)
{
    return zen::zen_instance_data<Physics::RigidBody>(args[-1]);
}

static BoxCollider* selfBoxCollider(zen::Value* args)
{
    return zen::zen_instance_data<BoxCollider>(args[-1]);
}

static SphereCollider* selfSphereCollider(zen::Value* args)
{
    return zen::zen_instance_data<SphereCollider>(args[-1]);
}

static CapsuleCollider* selfCapsuleCollider(zen::Value* args)
{
    return zen::zen_instance_data<CapsuleCollider>(args[-1]);
}

static PlaneCollider* selfPlaneCollider(zen::Value* args)
{
    return zen::zen_instance_data<PlaneCollider>(args[-1]);
}

static MeshCollider* selfMeshCollider(zen::Value* args)
{
    return zen::zen_instance_data<MeshCollider>(args[-1]);
}

static Agent* selfAgent(zen::Value* args)
{
    return zen::zen_instance_data<Agent>(args[-1]);
}

static AudioPlayer* selfAudioPlayer(zen::Value* args)
{
    return zen::zen_instance_data<AudioPlayer>(args[-1]);
}

static ParticleEffect* selfParticleEffect(zen::Value* args)
{
    return zen::zen_instance_data<ParticleEffect>(args[-1]);
}

static Beam* selfBeam(zen::Value* args)
{
    return zen::zen_instance_data<Beam>(args[-1]);
}

static Billboard* selfBillboard(zen::Value* args)
{
    return zen::zen_instance_data<Billboard>(args[-1]);
}

static Ragdoll* selfRagdoll(zen::Value* args)
{
    return zen::zen_instance_data<Ragdoll>(args[-1]);
}

static SoftBody* selfSoftBody(zen::Value* args)
{
    return zen::zen_instance_data<SoftBody>(args[-1]);
}

static Grass* selfGrass(zen::Value* args)
{
    return zen::zen_instance_data<Grass>(args[-1]);
}

static Vehicle* selfVehicle(zen::Value* args)
{
    return zen::zen_instance_data<Vehicle>(args[-1]);
}

static Motorcycle* selfMotorcycle(zen::Value* args)
{
    return zen::zen_instance_data<Motorcycle>(args[-1]);
}

static MorphRenderer* selfMorphRenderer(zen::Value* args)
{
    return zen::zen_instance_data<MorphRenderer>(args[-1]);
}

static Fracture* selfFracture(zen::Value* args)
{
    return zen::zen_instance_data<Fracture>(args[-1]);
}

static Road* selfRoad(zen::Value* args)
{
    return zen::zen_instance_data<Road>(args[-1]);
}

static NavMeshSurface* selfNavMeshSurface(zen::Value* args)
{
    return zen::zen_instance_data<NavMeshSurface>(args[-1]);
}

// What a script sees when it asks a joint what it is.
static const char* jointKindScriptName(Physics::JointKind kind)
{
    switch (kind)
    {
    case Physics::JointKind::Distance: return "Distance";
    case Physics::JointKind::Fixed: return "Fixed";
    case Physics::JointKind::Hinge: return "Hinge";
    case Physics::JointKind::Slider: return "Slider";
    case Physics::JointKind::Piston: return "Piston";
    case Physics::JointKind::Universal: return "Universal";
    case Physics::JointKind::Point: return "Point";
    case Physics::JointKind::Wheel: return "Wheel";
    case Physics::JointKind::Mouse: return "Mouse";
    case Physics::JointKind::ConeTwist: return "ConeTwist";
    }
    return "";
}

static Animator* selfAnimator(zen::Value* args)
{
    return zen::zen_instance_data<Animator>(args[-1]);
}

// Resolves an AnimationLayer handle's owning GameObject by id, then asks it
// for its current Animator - not the Animator the handle was originally built
// from, since that one may since have been removed. Used both by
// selfAnimationLayer() below and by the two mask natives, which need the
// Animator itself (for its skeleton) rather than a specific layer - the same
// selfAnimator(args) trick the reference this is ported from used no longer
// applies once an AnimationLayer's native_data is a Scene*, not an Animator*.
static Animator* animatorForLayerHandle(zen::Value* args)
{
    zen::ObjInstance* inst = zen::as_instance(args[-1]);
    Scene* scene = static_cast<Scene*>(inst->native_data);
    GameObject* object = resolveGameObjectById(scene, (u64)zen::to_integer(inst->fields[0]));
    return object ? object->getComponent<Animator>() : nullptr;
}

// Resolves an AnimationLayer handle's index (its second field) against
// whatever Animator its owning GameObject currently has, at the moment of the
// call - see makeAnimationLayerHandle for why neither the Animator nor the
// AnimationLayer itself is ever cached on the handle.
static AnimationLayer* selfAnimationLayer(zen::Value* args)
{
    Animator* animator = animatorForLayerHandle(args);
    if (!animator)
        return nullptr;
    // Scripts run before the frame's Animator::update(), so a layer played in
    // this same callback still holds only the clip's name - see
    // Animator::resolvePendingClips().
    animator->resolvePendingClips();
    zen::ObjInstance* inst = zen::as_instance(args[-1]);
    const u32 index = (u32)zen::to_integer(inst->fields[1]);
    return &animator->layer(index);
}

// Cached the same way gVec3Class is - set once when "Material" is defined.
static zen::ObjClass* gMaterialClass = nullptr;

// A Material handle never keeps a Material* directly: it lives inside
// MeshRenderer::mMaterialOverrides, a std::vector that reallocates whenever
// another slot gains its first override (setMaterialOverride/
// ensureMaterialOverride), which would leave any pointer taken before that
// dangling. The handle carries the owning GameObject's Scene+id (the same
// by-id resolution a GameObject handle uses) and the slot index instead,
// resolving the MeshRenderer and re-indexing the vector fresh on every call.
static zen::Value makeMaterialHandle(zen::VM* vm, GameObject* object, u32 slot)
{
    if (!gMaterialClass || !object || !object->scene())
        return zen::val_nil();
    const zen::Value instance = vm->make_instance(gMaterialClass);
    zen::ObjInstance* inst = zen::as_instance(instance);
    inst->native_data = object->scene();
    inst->fields[0] = zen::val_int((s64)object->id());
    inst->fields[1] = zen::val_int((s64)slot);
    return instance;
}

// Resolves a Material handle's owning MeshRenderer by id, at the moment of
// the call - see makeMaterialHandle for why neither the MeshRenderer nor the
// Material itself is ever cached on the handle.
static MeshRenderer* meshRendererForMaterialHandle(zen::Value* args)
{
    zen::ObjInstance* inst = zen::as_instance(args[-1]);
    Scene* scene = static_cast<Scene*>(inst->native_data);
    GameObject* object = resolveGameObjectById(scene, (u64)zen::to_integer(inst->fields[0]));
    return object ? object->getComponent<MeshRenderer>() : nullptr;
}

static u32 materialHandleSlot(zen::Value* args)
{
    zen::ObjInstance* inst = zen::as_instance(args[-1]);
    return (u32)zen::to_integer(inst->fields[1]);
}

// Read-only resolution: nullptr once the owning object, its MeshRenderer or
// the override slot itself no longer exists (clear_material_overrides() on
// the renderer shrinks the vector out from under a handle taken before it).
static const Material* selfMaterial(zen::Value* args)
{
    MeshRenderer* renderer = meshRendererForMaterialHandle(args);
    if (!renderer)
        return nullptr;
    const u32 slot = materialHandleSlot(args);
    return slot < renderer->materialOverrideCount() ? &renderer->materialOverrides()[slot]
                                                     : nullptr;
}

// Every material setter follows the same three steps: make sure this slot has
// its own override (ensureMaterialOverride() copies the mesh's shared
// material into it the first time, so editing never touches other objects
// sharing that mesh), take a value copy of it, mutate the field the caller
// asked for, and write it back through setMaterialOverride() - which is what
// actually raises paramsDirty and re-syncs the GPU buffer (MeshRenderer.cpp,
// materialForOverride()). Returns false if the owning MeshRenderer no longer
// resolves, the only failure a setter needs to report.
static bool copyMaterialForEdit(zen::Value* args, Material& out, MeshRenderer*& renderer,
                                u32& slot)
{
    renderer = meshRendererForMaterialHandle(args);
    if (!renderer)
        return false;
    slot = materialHandleSlot(args);
    renderer->ensureMaterialOverride(slot);
    if (slot >= renderer->materialOverrideCount())
        return false;
    out = renderer->materialOverrides()[slot];
    return true;
}

// Defined further down, next to the meshRendererSet*() primitive natives that
// were its first callers.
f32 argFloat(zen::Value* args, int nargs, int index, f32 fallback);

static int materialGetBaseColor(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    const Material* material = selfMaterial(args);
    args[0] = makeColor(vm, material ? material->params.baseColor : glm::vec4(1.0f));
    return 1;
}

static int materialSetBaseColor(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    MeshRenderer* renderer;
    u32 slot;
    Material material;
    if (copyMaterialForEdit(args, material, renderer, slot) && nargs >= 4)
    {
        material.params.baseColor =
            glm::vec4(argFloat(args, nargs, 0, 1.0f), argFloat(args, nargs, 1, 1.0f),
                     argFloat(args, nargs, 2, 1.0f), argFloat(args, nargs, 3, 1.0f));
        renderer->setMaterialOverride(slot, material);
    }
    return 0;
}

static int materialGetEmissive(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    const Material* material = selfMaterial(args);
    args[0] = makeColor(vm, material ? material->params.emissive : glm::vec4(0.0f));
    return 1;
}

static int materialSetEmissive(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    MeshRenderer* renderer;
    u32 slot;
    Material material;
    if (copyMaterialForEdit(args, material, renderer, slot) && nargs >= 4)
    {
        material.params.emissive =
            glm::vec4(argFloat(args, nargs, 0, 0.0f), argFloat(args, nargs, 1, 0.0f),
                     argFloat(args, nargs, 2, 0.0f), argFloat(args, nargs, 3, 0.0f));
        renderer->setMaterialOverride(slot, material);
    }
    return 0;
}

// surface packs (roughness, metalness, alphaCut, normalScale) - Material.h,
// MaterialParams::surface. There is no separate metallic/roughness struct.
static int materialGetMetallic(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    const Material* material = selfMaterial(args);
    args[0] = zen::val_float(material ? (f64)material->params.surface.y : 0.0);
    return 1;
}

static int materialSetMetallic(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    MeshRenderer* renderer;
    u32 slot;
    Material material;
    if (copyMaterialForEdit(args, material, renderer, slot) && nargs >= 1)
    {
        material.params.surface.y = (f32)zen::to_number(args[0]);
        renderer->setMaterialOverride(slot, material);
    }
    return 0;
}

static int materialGetRoughness(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    const Material* material = selfMaterial(args);
    args[0] = zen::val_float(material ? (f64)material->params.surface.x : 0.0);
    return 1;
}

static int materialSetRoughness(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    MeshRenderer* renderer;
    u32 slot;
    Material material;
    if (copyMaterialForEdit(args, material, renderer, slot) && nargs >= 1)
    {
        material.params.surface.x = (f32)zen::to_number(args[0]);
        renderer->setMaterialOverride(slot, material);
    }
    return 0;
}

static int materialGetName(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    const Material* material = selfMaterial(args);
    const std::string& name = material ? material->name : std::string();
    args[0] = zen::val_obj((zen::Obj*)vm->make_string(name.c_str(), (int)name.size()));
    return 1;
}

static int vec3Init(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    const f32 x = nargs > 0 ? static_cast<f32>(zen::to_number(args[0])) : 0.0f;
    const f32 y = nargs > 1 ? static_cast<f32>(zen::to_number(args[1])) : 0.0f;
    const f32 z = nargs > 2 ? static_cast<f32>(zen::to_number(args[2])) : 0.0f;
    zen::ObjInstance* inst = zen::as_instance(args[-1]);
    inst->fields[0] = zen::val_float(x);
    inst->fields[1] = zen::val_float(y);
    inst->fields[2] = zen::val_float(z);
    return 0;
}

static int vec3Length(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    const glm::vec3 v = readVec3(args[-1]);
    args[0] = zen::val_float(static_cast<f64>(glm::length(v)));
    return 1;
}

// Operator overloads (__add__/__sub__/__mul__) are dispatched through
// VM::invoke_operator(), not OP_INVOKE - there self sits at args[0] and the
// other operand at args[1], not the args[-1] convention above.
static int vec3Add(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    const glm::vec3 a = readVec3(args[0]);
    const glm::vec3 b = readVec3(args[1]);
    args[0] = makeVec3(vm, a + b);
    return 1;
}

static int vec3Sub(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    const glm::vec3 a = readVec3(args[0]);
    const glm::vec3 b = readVec3(args[1]);
    args[0] = makeVec3(vm, a - b);
    return 1;
}

static int vec3Mul(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    const glm::vec3 a = readVec3(args[0]);
    const f32 scalar = static_cast<f32>(zen::to_number(args[1]));
    args[0] = makeVec3(vm, a * scalar);
    return 1;
}

static int componentGetActive(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Component* component = selfComponent(args);
    args[0] = zen::val_bool(component && component->active());
    return 1;
}

static int componentSetActive(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Component* component = selfComponent(args))
        if (nargs >= 1)
            component->setActive(zen::is_truthy(args[0]));
    return 0;
}

static int goGetName(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    GameObject* object = selfGameObject(args);
    const std::string empty;
    const std::string& name = object ? object->name() : empty;
    args[0] = zen::val_obj((zen::Obj*)vm->make_string(name.c_str(), (int)name.size()));
    return 1;
}

static int goSetName(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 1 && zen::is_string(args[0]))
            object->setName(
                std::string(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0])));
    return 0;
}

static int goGetTag(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    GameObject* object = selfGameObject(args);
    const std::string empty;
    const std::string& tag = object ? object->tag() : empty;
    args[0] = zen::val_obj((zen::Obj*)vm->make_string(tag.c_str(), (int)tag.size()));
    return 1;
}

static int goSetTag(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 1 && zen::is_string(args[0]))
            object->setTag(
                std::string(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0])));
    return 0;
}

static int goGetActive(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    GameObject* object = selfGameObject(args);
    args[0] = zen::val_bool(object && object->active());
    return 1;
}

static int goSetActive(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 1 && zen::is_bool(args[0]))
            object->setActive(args[0].as.boolean);
    return 0;
}

static int goGetPosition(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    GameObject* object = selfGameObject(args);
    args[0] = makeVec3(vm, object ? object->position() : glm::vec3(0.0f));
    return 1;
}

static int goSetPosition(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 1 && isVec3Instance(args[0]))
            object->setPosition(readVec3(args[0]));
    return 0;
}

// Scalar twin of get_position()/set_position(): three plain numbers in and
// out, so an AI script reading or writing its own position every frame never
// allocates a Vec3 instance - the same reasoning as PathPool's path_point().
static int goGetPositionXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    GameObject* object = selfGameObject(args);
    const glm::vec3 position = object ? object->position() : glm::vec3(0.0f);
    args[0] = zen::val_float(position.x);
    args[1] = zen::val_float(position.y);
    args[2] = zen::val_float(position.z);
    return 3;
}

static int goSetPositionXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 3)
            object->setPosition(glm::vec3(argFloat(args, nargs, 0, 0.0f),
                                          argFloat(args, nargs, 1, 0.0f),
                                          argFloat(args, nargs, 2, 0.0f)));
    return 0;
}

static int goGetScale(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    GameObject* object = selfGameObject(args);
    args[0] = makeVec3(vm, object ? object->scale() : glm::vec3(0.0f));
    return 1;
}

static int goSetScale(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 1 && isVec3Instance(args[0]))
            object->setScale(readVec3(args[0]));
    return 0;
}

static int goGetRotation(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    GameObject* object = selfGameObject(args);
    const glm::vec3 degrees =
        object ? glm::degrees(glm::eulerAngles(object->rotation())) : glm::vec3(0.0f);
    args[0] = makeVec3(vm, degrees);
    return 1;
}

static int goSetRotation(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 1 && isVec3Instance(args[0]))
            object->setRotationDegrees(readVec3(args[0]));
    return 0;
}

// Scalar twin of get_rotation()/set_rotation() - local rotation as Euler
// degrees (three components), matching what the Vec3 version above actually
// carries; there is no quaternion here to widen this to four.
static int goGetRotationXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    GameObject* object = selfGameObject(args);
    const glm::vec3 degrees =
        object ? glm::degrees(glm::eulerAngles(object->rotation())) : glm::vec3(0.0f);
    args[0] = zen::val_float(degrees.x);
    args[1] = zen::val_float(degrees.y);
    args[2] = zen::val_float(degrees.z);
    return 3;
}

static int goSetRotationXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 3)
            object->setRotationDegrees(glm::vec3(argFloat(args, nargs, 0, 0.0f),
                                                 argFloat(args, nargs, 1, 0.0f),
                                                 argFloat(args, nargs, 2, 0.0f)));
    return 0;
}

static int goYaw(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 1)
            object->yaw(static_cast<f32>(zen::to_number(args[0])));
    return 0;
}

static int goPitch(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 1)
            object->pitch(static_cast<f32>(zen::to_number(args[0])));
    return 0;
}

static int goRoll(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 1)
            object->roll(static_cast<f32>(zen::to_number(args[0])));
    return 0;
}

static int goGetParent(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    GameObject* object = selfGameObject(args);
    args[0] = object ? makeGameObjectValue(vm, object->scene(), object->parent()) : zen::val_nil();
    return 1;
}

static int goGetRoot(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    GameObject* object = selfGameObject(args);
    args[0] = object ? makeGameObjectValue(vm, object->scene(), object->root()) : zen::val_nil();
    return 1;
}

static int goGetChildCount(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    GameObject* object = selfGameObject(args);
    args[0] = zen::val_int(object ? (s64)object->childCount() : 0);
    return 1;
}

// childCount() is checked here, before child() ever runs, rather than
// relying on GameObject::child()'s own bounds check - keeps the C++ side
// from ever being asked to index past mChildren from a script-picked value.
static int goGetChild(zen::VM* vm, zen::Value* args, int nargs)
{
    GameObject* object = selfGameObject(args);
    if (!object)
    {
        args[0] = zen::val_nil();
        return 1;
    }
    const s64 index = nargs >= 1 ? zen::to_integer(args[0]) : -1;
    GameObject* child = (index >= 0 && (usize)index < object->childCount())
        ? object->child((usize)index)
        : nullptr;
    args[0] = makeGameObjectValue(vm, object->scene(), child);
    return 1;
}

static int goFindChild(zen::VM* vm, zen::Value* args, int nargs)
{
    GameObject* object = selfGameObject(args);
    if (!object || nargs < 1 || !zen::is_string(args[0]))
    {
        args[0] = zen::val_nil();
        return 1;
    }
    const std::string name(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0]));
    const bool recursive = nargs >= 2 ? zen::is_truthy(args[1]) : true;
    args[0] = makeGameObjectValue(vm, object->scene(), object->findChild(name, recursive));
    return 1;
}

// dispose() only raises a flag (GameObject::dispose()) - the object is still
// fully alive right after this call returns. Scene::update() sweeps every
// disposed object into its destroy queue at the end of the frame
// (Scene.cpp:522-529), and only the flushChanges() that follows actually
// deletes it - which is why disposed() can come back true on an object a
// script can still otherwise reach.
static int goDispose(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    if (GameObject* object = selfGameObject(args))
        object->dispose();
    return 0;
}

static int goIsDisposed(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    GameObject* object = selfGameObject(args);
    args[0] = zen::val_bool(object && object->disposed());
    return 1;
}

static int goGetGlobalPosition(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    GameObject* object = selfGameObject(args);
    args[0] = makeVec3(vm, object ? object->globalPosition() : glm::vec3(0.0f));
    return 1;
}

static int goSetGlobalPosition(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 1 && isVec3Instance(args[0]))
            object->setGlobalPosition(readVec3(args[0]));
    return 0;
}

// Scalar twin of get_global_position()/set_global_position() - the one an
// NPC following a nav-mesh path calls every frame, so it is the one that
// matters most for staying off the GC.
static int goGetGlobalPositionXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    GameObject* object = selfGameObject(args);
    const glm::vec3 position = object ? object->globalPosition() : glm::vec3(0.0f);
    args[0] = zen::val_float(position.x);
    args[1] = zen::val_float(position.y);
    args[2] = zen::val_float(position.z);
    return 3;
}

static int goSetGlobalPositionXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 3)
            object->setGlobalPosition(glm::vec3(argFloat(args, nargs, 0, 0.0f),
                                                argFloat(args, nargs, 1, 0.0f),
                                                argFloat(args, nargs, 2, 0.0f)));
    return 0;
}

static int goGetGlobalRotation(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    GameObject* object = selfGameObject(args);
    const glm::vec3 degrees =
        object ? glm::degrees(glm::eulerAngles(object->globalRotation())) : glm::vec3(0.0f);
    args[0] = makeVec3(vm, degrees);
    return 1;
}

// Same Euler-degrees-to-quaternion conversion as GameObject::setRotationDegrees()
// (GameObject.cpp:457-465), applied to the global rotation instead of the
// local one.
static int goSetGlobalRotation(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 1 && isVec3Instance(args[0]))
            object->setGlobalRotation(glm::quat(glm::radians(readVec3(args[0]))));
    return 0;
}

// Always TransformSpace::Local, GameObject::translate()'s own default -
// scripts have no way to ask for Parent or World space here.
static int goTranslate(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 1 && isVec3Instance(args[0]))
            object->translate(readVec3(args[0]));
    return 0;
}

// Scalar twin of translate() - same TransformSpace::Local default.
static int goTranslateXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 3)
            object->translate(glm::vec3(argFloat(args, nargs, 0, 0.0f),
                                        argFloat(args, nargs, 1, 0.0f),
                                        argFloat(args, nargs, 2, 0.0f)));
    return 0;
}

// The object's own axes in world space. What a script needs to point a cone
// of vision, decide which side something is on, or steer towards a target
// without reimplementing the quaternion maths itself.
static int goGetForward(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    GameObject* object = selfGameObject(args);
    args[0] = object ? makeVec3(vm, object->forward()) : zen::val_nil();
    return 1;
}

// Scalar twin of get_forward() - a dead handle reads as the zero vector
// rather than nil, since a scalar triple has nothing else to fall back to;
// the same convention as every other _xyz getter below.
static int goGetForwardXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    GameObject* object = selfGameObject(args);
    const glm::vec3 forward = object ? object->forward() : glm::vec3(0.0f);
    args[0] = zen::val_float(forward.x);
    args[1] = zen::val_float(forward.y);
    args[2] = zen::val_float(forward.z);
    return 3;
}

static int goGetRight(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    GameObject* object = selfGameObject(args);
    args[0] = object ? makeVec3(vm, object->right()) : zen::val_nil();
    return 1;
}

static int goGetRightXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    GameObject* object = selfGameObject(args);
    const glm::vec3 right = object ? object->right() : glm::vec3(0.0f);
    args[0] = zen::val_float(right.x);
    args[1] = zen::val_float(right.y);
    args[2] = zen::val_float(right.z);
    return 3;
}

static int goGetUp(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    GameObject* object = selfGameObject(args);
    args[0] = object ? makeVec3(vm, object->up()) : zen::val_nil();
    return 1;
}

static int goGetUpXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    GameObject* object = selfGameObject(args);
    const glm::vec3 up = object ? object->up() : glm::vec3(0.0f);
    args[0] = zen::val_float(up.x);
    args[1] = zen::val_float(up.y);
    args[2] = zen::val_float(up.z);
    return 3;
}

static int goMoveForward(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 1)
            object->moveForward(static_cast<f32>(zen::to_number(args[0])));
    return 0;
}

static int goMoveRight(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 1)
            object->moveRight(static_cast<f32>(zen::to_number(args[0])));
    return 0;
}

static int goMoveUp(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 1)
            object->moveUp(static_cast<f32>(zen::to_number(args[0])));
    return 0;
}

static int goLookAt(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    GameObject* object = selfGameObject(args);
    if (!object || nargs < 1 || !isVec3Instance(args[0]))
        return 0;
    const glm::vec3 up =
        (nargs >= 2 && isVec3Instance(args[1])) ? readVec3(args[1]) : glm::vec3(0, 1, 0);
    object->lookAt(readVec3(args[0]), up);
    return 0;
}

// Scalar twin of look_at() - up is not optional here (unlike the Vec3
// version), since there is no Vec3 instance whose absence could signal
// "use the default"; a hot caller that wants the default just passes
// (0, 1, 0) itself.
static int goLookAtXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    GameObject* object = selfGameObject(args);
    if (!object || nargs < 6)
        return 0;
    const glm::vec3 target(argFloat(args, nargs, 0, 0.0f), argFloat(args, nargs, 1, 0.0f),
                           argFloat(args, nargs, 2, 0.0f));
    const glm::vec3 up(argFloat(args, nargs, 3, 0.0f), argFloat(args, nargs, 4, 1.0f),
                       argFloat(args, nargs, 5, 0.0f));
    object->lookAt(target, up);
    return 0;
}

static int goGetStatic(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    GameObject* object = selfGameObject(args);
    args[0] = zen::val_bool(object && object->isStatic());
    return 1;
}

static int goSetStatic(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (GameObject* object = selfGameObject(args))
        if (nargs >= 1)
            object->setStatic(zen::is_truthy(args[0]));
    return 0;
}

static int goIsActiveInHierarchy(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    GameObject* object = selfGameObject(args);
    args[0] = zen::val_bool(object && object->isActiveInHierarchy());
    return 1;
}

// The Zen compiler lowers node.get_component<Camera>() to node.get_component(Camera),
// One row per component a script can reach, shared by get/add/remove/has -
// which were four hand-written chains of strcmp that had to be kept in step
// by hand. Adding a component is now one row, and forgetting one of the four
// is no longer possible.
//
// `add` is null where a script cannot construct one: Light is only the
// script-facing base of four concrete C++ types, none of which has a class
// of its own to build, so add_component(Light) would have nothing to make.
struct ScriptComponentBinding
{
    const char* name;
    ComponentType type;
    void* (*get)(GameObject&);
    void* (*add)(GameObject&);
    bool (*remove)(GameObject&);
};

template <class T> void* scriptGetComponent(GameObject& object)
{
    return object.getComponent<T>();
}
template <class T> void* scriptAddComponent(GameObject& object)
{
    return object.addComponent<T>();
}
template <class T> bool scriptRemoveComponent(GameObject& object)
{
    return object.removeComponent<T>();
}

const ScriptComponentBinding kScriptComponents[] = {
    {"Camera", ComponentType::Camera, &scriptGetComponent<Camera>, &scriptAddComponent<Camera>,
     &scriptRemoveComponent<Camera>},
    {"Light", ComponentType::Light, &scriptGetComponent<Light>, nullptr,
     &scriptRemoveComponent<Light>},
    // The concrete light a scene actually holds, under the base class's name
    // - get_component(DirectionalLight) and get_component(Light) both answer.
    {"DirectionalLight", ComponentType::Light, &scriptGetComponent<Light>, nullptr,
     &scriptRemoveComponent<Light>},
    {"MeshRenderer", ComponentType::MeshRenderer, &scriptGetComponent<MeshRenderer>,
     &scriptAddComponent<MeshRenderer>, &scriptRemoveComponent<MeshRenderer>},
    {"CharacterController", ComponentType::CharacterController,
     &scriptGetComponent<CharacterController>, &scriptAddComponent<CharacterController>,
     &scriptRemoveComponent<CharacterController>},
    {"Animator", ComponentType::Animator, &scriptGetComponent<Animator>,
     &scriptAddComponent<Animator>, &scriptRemoveComponent<Animator>},
    {"RigidBody", ComponentType::RigidBody, &scriptGetComponent<Physics::RigidBody>,
     &scriptAddComponent<Physics::RigidBody>, &scriptRemoveComponent<Physics::RigidBody>},
    {"BoxCollider", ComponentType::BoxCollider, &scriptGetComponent<BoxCollider>,
     &scriptAddComponent<BoxCollider>, &scriptRemoveComponent<BoxCollider>},
    {"SphereCollider", ComponentType::SphereCollider, &scriptGetComponent<SphereCollider>,
     &scriptAddComponent<SphereCollider>, &scriptRemoveComponent<SphereCollider>},
    {"CapsuleCollider", ComponentType::CapsuleCollider, &scriptGetComponent<CapsuleCollider>,
     &scriptAddComponent<CapsuleCollider>, &scriptRemoveComponent<CapsuleCollider>},
    {"PlaneCollider", ComponentType::PlaneCollider, &scriptGetComponent<PlaneCollider>,
     &scriptAddComponent<PlaneCollider>, &scriptRemoveComponent<PlaneCollider>},
    {"MeshCollider", ComponentType::MeshCollider, &scriptGetComponent<MeshCollider>,
     &scriptAddComponent<MeshCollider>, &scriptRemoveComponent<MeshCollider>},
    // Get-only: a joint needs an axis and a connected body to mean anything,
    // and the concrete kind decides which. A script drives one that the
    // editor or the scene file set up.
    {"Joint", ComponentType::Joint, &scriptGetComponent<Physics::Joint>, nullptr,
     &scriptRemoveComponent<Physics::Joint>},
    {"Agent", ComponentType::Agent, &scriptGetComponent<Agent>, &scriptAddComponent<Agent>,
     &scriptRemoveComponent<Agent>},
    {"AudioPlayer", ComponentType::AudioPlayer, &scriptGetComponent<AudioPlayer>,
     &scriptAddComponent<AudioPlayer>, &scriptRemoveComponent<AudioPlayer>},
    {"ParticleEffect", ComponentType::ParticleEffect, &scriptGetComponent<ParticleEffect>,
     &scriptAddComponent<ParticleEffect>, &scriptRemoveComponent<ParticleEffect>},
    {"Beam", ComponentType::Beam, &scriptGetComponent<Beam>, &scriptAddComponent<Beam>,
     &scriptRemoveComponent<Beam>},
    {"Billboard", ComponentType::Billboard, &scriptGetComponent<Billboard>,
     &scriptAddComponent<Billboard>, &scriptRemoveComponent<Billboard>},
    {"Ragdoll", ComponentType::Ragdoll, &scriptGetComponent<Ragdoll>,
     &scriptAddComponent<Ragdoll>, &scriptRemoveComponent<Ragdoll>},
    {"SoftBody", ComponentType::SoftBody, &scriptGetComponent<SoftBody>,
     &scriptAddComponent<SoftBody>, &scriptRemoveComponent<SoftBody>},
    {"Grass", ComponentType::Grass, &scriptGetComponent<Grass>, &scriptAddComponent<Grass>,
     &scriptRemoveComponent<Grass>},
    {"Vehicle", ComponentType::Vehicle, &scriptGetComponent<Vehicle>,
     &scriptAddComponent<Vehicle>, &scriptRemoveComponent<Vehicle>},
    {"Motorcycle", ComponentType::Motorcycle, &scriptGetComponent<Motorcycle>,
     &scriptAddComponent<Motorcycle>, &scriptRemoveComponent<Motorcycle>},
    {"Fracture", ComponentType::Fracture, &scriptGetComponent<Fracture>,
     &scriptAddComponent<Fracture>, &scriptRemoveComponent<Fracture>},
    {"MorphRenderer", ComponentType::MorphRenderer, &scriptGetComponent<MorphRenderer>,
     &scriptAddComponent<MorphRenderer>, &scriptRemoveComponent<MorphRenderer>},
    {"Road", ComponentType::Road, &scriptGetComponent<Road>, &scriptAddComponent<Road>,
     &scriptRemoveComponent<Road>},
    {"NavMeshSurface", ComponentType::NavMeshSurface, &scriptGetComponent<NavMeshSurface>,
     &scriptAddComponent<NavMeshSurface>, &scriptRemoveComponent<NavMeshSurface>},
};

const ScriptComponentBinding* findScriptComponent(const char* name)
{
    if (!name)
        return nullptr;
    for (const ScriptComponentBinding& binding : kScriptComponents)
        if (!std::strcmp(name, binding.name))
            return &binding;
    return nullptr;
}

// The class name a script passed as the argument to get_component and
// friends, or "" - the compiler lowers node.get_component<Camera>() to
// node.get_component(Camera), so the argument is the host class itself.
const char* requestedClassName(zen::Value* args, int nargs)
{
    if (nargs < 1 || !zen::is_class(args[0]))
        return "";
    zen::ObjClass* requested = zen::as_class(args[0]);
    return requested->name ? requested->name->chars : "";
}

// so the first native argument is the requested host class, not a string -
// matching natNodeGetComponent in the reference exactly.
static int goGetComponent(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    GameObject* object = selfGameObject(args);
    if (!object || !ScriptCache::alive() || nargs < 1 || !zen::is_class(args[0]))
    {
        args[0] = zen::val_nil();
        return 1;
    }

    ScriptCache& cache = ScriptCache::getSingleton();
    const ScriptComponentBinding* binding = findScriptComponent(requestedClassName(args, nargs));
    if (!binding)
    {
        args[0] = zen::val_nil();
        return 1;
    }
    args[0] = cache.instanceFor(cache.componentClass(binding->type), binding->get(*object));
    return 1;
}

// Same class dispatch as goGetComponent(), over the four component classes
// that can actually be constructed from script. Light is left out on
// purpose: Light is only the script-facing base class for four concrete C++
// types (DirectionalLight/PointLight/SpotLight/RectangleLight), none of
// which has a script class of its own to instantiate - add_component(Light)
// would have nothing to build.
static int goAddComponent(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    GameObject* object = selfGameObject(args);
    if (!object || !ScriptCache::alive() || nargs < 1 || !zen::is_class(args[0]))
    {
        args[0] = zen::val_nil();
        return 1;
    }

    ScriptCache& cache = ScriptCache::getSingleton();
    const ScriptComponentBinding* binding = findScriptComponent(requestedClassName(args, nargs));
    if (!binding || !binding->add)
    {
        args[0] = zen::val_nil();
        return 1;
    }
    args[0] = cache.instanceFor(cache.componentClass(binding->type), binding->add(*object));
    return 1;
}

static int goRemoveComponent(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    GameObject* object = selfGameObject(args);
    if (!object || nargs < 1 || !zen::is_class(args[0]))
    {
        args[0] = zen::val_bool(false);
        return 1;
    }

    const ScriptComponentBinding* binding = findScriptComponent(requestedClassName(args, nargs));
    args[0] = zen::val_bool(binding && binding->remove && binding->remove(*object));
    return 1;
}

static int goHasComponent(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    GameObject* object = selfGameObject(args);
    if (!object || nargs < 1 || !zen::is_class(args[0]))
    {
        args[0] = zen::val_bool(false);
        return 1;
    }

    const ScriptComponentBinding* binding = findScriptComponent(requestedClassName(args, nargs));
    args[0] = zen::val_bool(binding && binding->get(*object) != nullptr);
    return 1;
}

static int goHasScript(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    GameObject* object = selfGameObject(args);
    args[0] = zen::val_bool(object && object->getComponent<ZenBehaviour>() != nullptr);
    return 1;
}

// A functor rather than a lambda, so forEachComponent()'s callback stays a
// named, explicit-parameter callable instead of a closure - the project's
// "no lambdas in hot code" rule, even though a script event is rare enough
// not to be hot itself.
struct SendEventVisitor
{
    const std::string& event;
    f64 value;
    int handled = 0;

    void operator()(ZenBehaviour& behaviour)
    {
        if (behaviour.callEvent(event, value))
            ++handled;
    }
};

// send_event(name, value) - value optional (0.0). Walks every ZenBehaviour on
// this object (there can be more than one) and calls on_event(self, name,
// value) on each; returns how many actually defined an on_event to answer
// it. What lets a bullet's script tell a zombie's script "damage" without
// either one knowing the other's class - the two scripts agree only on the
// event name and the value's meaning.
static int goSendEvent(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    GameObject* object = selfGameObject(args);
    if (!object || nargs < 1 || !zen::is_string(args[0]))
    {
        args[0] = zen::val_int(0);
        return 1;
    }
    const std::string event(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0]));
    const f64 value = nargs >= 2 ? zen::to_number(args[1]) : 0.0;
    SendEventVisitor visitor{event, value};
    object->forEachComponent<ZenBehaviour>(visitor);
    args[0] = zen::val_int(visitor.handled);
    return 1;
}

static int sceneFind(zen::VM* vm, zen::Value* args, int nargs)
{
    Scene* scene = selfScene(args);
    if (!scene || nargs < 1 || !zen::is_string(args[0]))
    {
        args[0] = zen::val_nil();
        return 1;
    }
    const std::string name(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0]));
    args[0] = makeGameObjectValue(vm, scene, scene->findGameObject(name));
    return 1;
}

static int sceneFindByTag(zen::VM* vm, zen::Value* args, int nargs)
{
    Scene* scene = selfScene(args);
    if (!scene || nargs < 1 || !zen::is_string(args[0]))
    {
        args[0] = zen::val_nil();
        return 1;
    }
    const std::string tag(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0]));
    args[0] = makeGameObjectValue(vm, scene, scene->findGameObjectByTag(tag));
    return 1;
}

// find_component(Grass): the first component of that class anywhere in the
// scene, for the things a level has one of. Same class-argument lowering as
// node.get_component(Class).
static int sceneFindComponent(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    Scene* scene = selfScene(args);
    const ScriptComponentBinding* binding =
        scene && ScriptCache::alive() ? findScriptComponent(requestedClassName(args, nargs)) : nullptr;
    GameObject* object = binding ? scene->findGameObjectWithComponent(binding->type) : nullptr;
    if (!object)
    {
        args[0] = zen::val_nil();
        return 1;
    }
    ScriptCache& cache = ScriptCache::getSingleton();
    args[0] = cache.instanceFor(cache.componentClass(binding->type), binding->get(*object));
    return 1;
}

// create(name, parent) - parent is optional; without it (or with anything
// that is not a real GameObject handle) createGameObject() gets nullptr,
// which puts the new object under the scene root exactly as it already did
// before this second argument existed.
static int sceneCreate(zen::VM* vm, zen::Value* args, int nargs)
{
    Scene* scene = selfScene(args);
    if (!scene)
    {
        args[0] = zen::val_nil();
        return 1;
    }
    const std::string name = (nargs >= 1 && zen::is_string(args[0]))
        ? std::string(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0]))
        : std::string();
    GameObject* parent = nargs >= 2 ? readGameObject(args[1]) : nullptr;
    args[0] = makeGameObjectValue(vm, scene, scene->createGameObject(name, parent));
    return 1;
}

// destroy() is queued exactly like GameObject.dispose() - see goDispose()
// above and Scene::update()/flushChanges() (Scene.cpp:522-534) - the object
// only actually goes away at the end of the frame this is called in.
static int sceneDestroy(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    Scene* scene = selfScene(args);
    GameObject* object = nargs >= 1 ? readGameObject(args[0]) : nullptr;
    args[0] = zen::val_bool(scene && object && scene->destroy(object));
    return 1;
}

// Unlike destroy(), reparent() is immediate: Scene::reparent() (Scene.cpp:375-388)
// moves the object into its new parent's children right here, not through the
// pending queues flushChanges() drains at the end of the frame.
static int sceneReparent(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    Scene* scene = selfScene(args);
    GameObject* object = nargs >= 1 ? readGameObject(args[0]) : nullptr;
    GameObject* parent = nargs >= 2 ? readGameObject(args[1]) : nullptr;
    args[0] = zen::val_bool(scene && object && scene->reparent(object, parent));
    return 1;
}

static int sceneGetRoot(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    Scene* scene = selfScene(args);
    args[0] = scene ? makeGameObjectValue(vm, scene, &scene->root()) : zen::val_nil();
    return 1;
}

// Cached the same way gVec3Class is - set once when "RaycastHit" is defined.
static zen::ObjClass* gRaycastHitClass = nullptr;

// Ported the same way MoveResult is (see makeMoveResult): a value type the
// C++ call hands back by copy, not a live handle - a WorldRayHit does not
// keep existing anywhere a script could resolve back to later.
static zen::Value makeRaycastHit(zen::VM* vm, Scene* scene, const Physics::WorldRayHit& hit)
{
    if (!gRaycastHitClass)
        return zen::val_nil();
    // gameObject is filled for both a rigid-body hit and a mesh Collider hit
    // (Scene::raycast) - preferred over hit.body->owner() so a wall (no
    // RigidBody at all) still resolves to the wall's GameObject instead of
    // nil.
    GameObject* object = hit.gameObject;
    const zen::Value instance = vm->make_instance(gRaycastHitClass);
    zen::ObjInstance* inst = zen::as_instance(instance);
    inst->fields[0] = makeVec3(vm, hit.point);
    inst->fields[1] = makeVec3(vm, hit.normal);
    inst->fields[2] = zen::val_float(hit.distance);
    inst->fields[3] = makeGameObjectValue(vm, scene, object);
    return instance;
}

// raycast(origin, direction, max_distance, ignore) - nil on a miss. `ignore`
// is optional, the same tail convention as Scene.create()'s parent argument:
// a GameObject handle whose RigidBody is excluded from the query, what a
// zombie's own line-of-sight ray needs so it does not hit its own capsule.
static int sceneRaycast(zen::VM* vm, zen::Value* args, int nargs)
{
    Scene* scene = selfScene(args);
    if (!scene || nargs < 3 || !isVec3Instance(args[0]) || !isVec3Instance(args[1]))
    {
        args[0] = zen::val_nil();
        return 1;
    }
    Ray ray;
    ray.origin = readVec3(args[0]);
    ray.direction = readVec3(args[1]);
    const f32 maxDistance = (f32)zen::to_number(args[2]);

    Physics::QueryFilter filter;
    GameObject* ignore = nargs >= 4 ? readGameObject(args[3]) : nullptr;
    if (ignore)
        filter.ignoredBody = ignore->getComponent<Physics::RigidBody>();

    Physics::WorldRayHit hit;
    if (!scene->raycast(ray, maxDistance, filter, hit))
    {
        args[0] = zen::val_nil();
        return 1;
    }
    args[0] = makeRaycastHit(vm, scene, hit);
    return 1;
}

// apply_radial_impulse(center, radius, strength) - the script-facing form
// of Scene's instantaneous area effect. The return value is the number of
// dynamic bodies reached, which is useful both for gameplay feedback and to
// distinguish an explosion that fired from one that simply found no target.
static int sceneApplyRadialImpulse(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    Scene* scene = selfScene(args);
    if (!scene || nargs < 3 || !isVec3Instance(args[0]))
    {
        args[0] = zen::val_int(0);
        return 1;
    }

    const glm::vec3 centre = readVec3(args[0]);
    const f32 radius = static_cast<f32>(zen::to_number(args[1]));
    const f32 strength = static_cast<f32>(zen::to_number(args[2]));
    args[0] = zen::val_int(static_cast<s64>(scene->applyRadialImpulse(centre, radius, strength)));
    return 1;
}

static int sceneApplyRadialVelocity(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    Scene* scene = selfScene(args);
    if (!scene || nargs < 3 || !isVec3Instance(args[0]))
    {
        args[0] = zen::val_int(0);
        return 1;
    }

    const glm::vec3 centre = readVec3(args[0]);
    const f32 radius = static_cast<f32>(zen::to_number(args[1]));
    const f32 speed = static_cast<f32>(zen::to_number(args[2]));
    args[0] = zen::val_int(static_cast<s64>(scene->applyRadialVelocity(centre, radius, speed)));
    return 1;
}

// instantiate(path, parent) - parent is optional, same convention as
// Scene.create(). The returned GameObject resolves correctly even though
// Prefab::instantiate() only QUEUES the new subtree with the Scene (Prefab.h):
// Scene::createGameObject() stamps every new object's id into
// Scene::findGameObject()'s map immediately, before add() returns, so
// resolveGameObjectById() finds it well before the next Scene::update() flush
// walks the hierarchy.
static int sceneInstantiate(zen::VM* vm, zen::Value* args, int nargs)
{
    Scene* scene = selfScene(args);
    if (!scene || nargs < 1 || !zen::is_string(args[0]))
    {
        args[0] = zen::val_nil();
        return 1;
    }
    const std::string path(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0]));
    GameObject* parent = nargs >= 2 ? readGameObject(args[1]) : nullptr;

    Prefab prefab;
    if (!prefab.load(path))
    {
        args[0] = zen::val_nil();
        return 1;
    }
    SceneLoadResult result;
    args[0] = makeGameObjectValue(vm, scene, prefab.instantiate(*scene, parent, result));
    return 1;
}

// -------------------------------------------------------- NavMeshSurface

static int navMeshSurfaceIsBuilt(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    NavMeshSurface* surface = selfNavMeshSurface(args);
    args[0] = zen::val_bool(surface && surface->built());
    return 1;
}

static int navMeshSurfaceBuild(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    NavMeshSurface* surface = selfNavMeshSurface(args);
    args[0] = zen::val_bool(surface && surface->build());
    return 1;
}

static int navMeshSurfaceNearestPoint(zen::VM* vm, zen::Value* args, int nargs)
{
    NavMeshSurface* surface = selfNavMeshSurface(args);
    if (!surface || !surface->built() || nargs < 1 || !isVec3Instance(args[0]))
    {
        args[0] = zen::val_nil();
        return 1;
    }
    glm::vec3 nearest;
    if (!surface->navMesh().nearestPoint(readVec3(args[0]), nearest))
    {
        args[0] = zen::val_nil();
        return 1;
    }
    args[0] = makeVec3(vm, nearest);
    return 1;
}

// Scalar twin of nearest_point() - a Vec3 return can signal "no such point"
// with nil, a scalar triple cannot, so every _xyz query on this surface that
// can fail returns a leading success bool ahead of the three coordinates:
// (false, 0, 0, 0) on a miss, (true, x, y, z) otherwise. Checking that bool
// first is the whole cost of staying off the GC; find_path_xyz below keeps
// its own -1 handle convention instead, since a handle was never nilable.
static int navMeshSurfaceNearestPointXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    NavMeshSurface* surface = selfNavMeshSurface(args);
    glm::vec3 nearest(0.0f);
    bool found = false;
    if (surface && surface->built() && nargs >= 3)
    {
        const glm::vec3 query(argFloat(args, nargs, 0, 0.0f), argFloat(args, nargs, 1, 0.0f),
                              argFloat(args, nargs, 2, 0.0f));
        found = surface->navMesh().nearestPoint(query, nearest);
    }
    args[0] = zen::val_bool(found);
    args[1] = zen::val_float(nearest.x);
    args[2] = zen::val_float(nearest.y);
    args[3] = zen::val_float(nearest.z);
    return 4;
}

// findPath() snaps both ends onto the mesh itself (findNearestPoly with its
// own searchExtents) so nearestPoint() does not need to run first here - but
// findPath() still returns true for a partial route whose last point falls
// short of `to` (NavMesh.h: "the goal unreachable but progress possible").
// Reachability therefore checks where the path actually ends, not merely
// whether findPath() succeeded.
static bool navPathReachesGoal(const AI::NavMesh& navMesh, const glm::vec3& start,
                               const glm::vec3& end, std::vector<glm::vec3>& outPath)
{
    if (!navMesh.findPath(start, end, outPath) || outPath.empty())
        return false;
    glm::vec3 goalOnMesh = end;
    navMesh.nearestPoint(end, goalOnMesh);
    return glm::distance(outPath.back(), goalOnMesh) <= 0.5f;
}

static int navMeshSurfaceIsReachable(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    NavMeshSurface* surface = selfNavMeshSurface(args);
    if (!surface || !surface->built() || nargs < 2 || !isVec3Instance(args[0]) ||
        !isVec3Instance(args[1]))
    {
        args[0] = zen::val_bool(false);
        return 1;
    }
    std::vector<glm::vec3> path;
    args[0] = zen::val_bool(
        navPathReachesGoal(surface->navMesh(), readVec3(args[0]), readVec3(args[1]), path));
    return 1;
}

// Scalar twin of is_reachable() - already boolean in, boolean out, so there
// is no nil-vs-value ambiguity to resolve here; the only change is six loose
// numbers instead of two Vec3 instances.
static int navMeshSurfaceIsReachableXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    NavMeshSurface* surface = selfNavMeshSurface(args);
    bool reachable = false;
    if (surface && surface->built() && nargs >= 6)
    {
        const glm::vec3 from(argFloat(args, nargs, 0, 0.0f), argFloat(args, nargs, 1, 0.0f),
                             argFloat(args, nargs, 2, 0.0f));
        const glm::vec3 to(argFloat(args, nargs, 3, 0.0f), argFloat(args, nargs, 4, 0.0f),
                           argFloat(args, nargs, 5, 0.0f));
        std::vector<glm::vec3> path;
        reachable = navPathReachesGoal(surface->navMesh(), from, to, path);
    }
    args[0] = zen::val_bool(reachable);
    return 1;
}

// Sum of consecutive corner distances, not the straight-line distance - what
// lets a wandering NPC pick the closest goal by actual walking distance
// instead of a line that might cut through a wall.
static int navMeshSurfacePathLength(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    NavMeshSurface* surface = selfNavMeshSurface(args);
    if (!surface || !surface->built() || nargs < 2 || !isVec3Instance(args[0]) ||
        !isVec3Instance(args[1]))
    {
        args[0] = zen::val_float(-1.0);
        return 1;
    }
    std::vector<glm::vec3> path;
    if (!navPathReachesGoal(surface->navMesh(), readVec3(args[0]), readVec3(args[1]), path))
    {
        args[0] = zen::val_float(-1.0);
        return 1;
    }
    f32 length = 0.0f;
    for (usize i = 1; i < path.size(); ++i)
        length += glm::distance(path[i - 1], path[i]);
    args[0] = zen::val_float((f64)length);
    return 1;
}

// Handle-based route query: the points are computed straight into the
// PathPool slot behind the handle, never through a script-visible list, so
// a crowd replanning every few hundred milliseconds costs zero GC objects
// per query - see PathPool.h. path_point() below reads a point back as
// three numbers rather than a Vec3 instance for the same reason.
static int navMeshSurfaceFindPath(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    NavMeshSurface* surface = selfNavMeshSurface(args);
    const bool validArgs = nargs >= 2 && isVec3Instance(args[0]) && isVec3Instance(args[1]);
    if (!surface || !surface->built() || !validArgs)
    {
        args[0] = zen::val_int(-1);
        return 1;
    }

    const glm::vec3 start = readVec3(args[0]);
    const glm::vec3 end = readVec3(args[1]);

    AI::PathPool& pool = AI::PathPool::getSingleton();
    const u32 handle = pool.acquire();
    if (!surface->navMesh().findPath(start, end, pool.points(handle)))
    {
        pool.release(handle);
        args[0] = zen::val_int(-1);
        return 1;
    }

    args[0] = zen::val_int(static_cast<s64>(handle));
    return 1;
}

// Scalar twin of find_path() - the handle itself was never a Vec3, so the
// only change from the Vec3 version is the two endpoints arriving as six
// loose numbers instead of two instances; -1 on failure, same as find_path().
static int navMeshSurfaceFindPathXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    NavMeshSurface* surface = selfNavMeshSurface(args);
    if (!surface || !surface->built() || nargs < 6)
    {
        args[0] = zen::val_int(-1);
        return 1;
    }

    const glm::vec3 start(argFloat(args, nargs, 0, 0.0f), argFloat(args, nargs, 1, 0.0f),
                          argFloat(args, nargs, 2, 0.0f));
    const glm::vec3 end(argFloat(args, nargs, 3, 0.0f), argFloat(args, nargs, 4, 0.0f),
                        argFloat(args, nargs, 5, 0.0f));

    AI::PathPool& pool = AI::PathPool::getSingleton();
    const u32 handle = pool.acquire();
    if (!surface->navMesh().findPath(start, end, pool.points(handle)))
    {
        pool.release(handle);
        args[0] = zen::val_int(-1);
        return 1;
    }

    args[0] = zen::val_int(static_cast<s64>(handle));
    return 1;
}

static int navMeshSurfacePathPointCount(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    const u32 handle = nargs >= 1 ? static_cast<u32>(zen::to_integer(args[0])) : AI::PathPool::InvalidHandle;
    args[0] = zen::val_int(static_cast<s64>(AI::PathPool::getSingleton().pointCount(handle)));
    return 1;
}

static int navMeshSurfacePathPoint(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    const u32 handle = nargs >= 1 ? static_cast<u32>(zen::to_integer(args[0])) : AI::PathPool::InvalidHandle;
    const u32 index = nargs >= 2 ? static_cast<u32>(zen::to_integer(args[1])) : 0xFFFFFFFFu;

    AI::PathPool& pool = AI::PathPool::getSingleton();
    const std::vector<glm::vec3>& path = pool.points(handle);
    const glm::vec3 point = index < path.size() ? path[index] : glm::vec3(0.0f);

    args[0] = zen::val_float(point.x);
    args[1] = zen::val_float(point.y);
    args[2] = zen::val_float(point.z);
    return 3;
}

static int navMeshSurfacePathRelease(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (nargs >= 1)
        AI::PathPool::getSingleton().release(static_cast<u32>(zen::to_integer(args[0])));
    return 0;
}

// Detour has no point-in-disc query of its own (DetourNavMeshQuery.h has
// findNearestPoly, not a random-point-in-radius one) - this is the sampling
// Recast's own demo (RecastDemo/Source/Sample_TileMesh.cpp,
// getRandomPointInCircle) uses too: pick a uniform point in the disc, snap
// it with nearestPoint(), and give up after a handful of misses rather than
// spinning forever over a mostly-solid area. std::rand() matches how the
// rest of runtime/ai already rolls its randomness (AIInternal.h, Behavior.cpp).
static constexpr int kNavRandomPointAttempts = 8;

// Shared by random_point() and random_point_xyz() below - the sampling loop
// itself does not touch script values either way.
static bool navMeshSampleRandomPoint(const AI::NavMesh& navMesh, const glm::vec3& centre,
                                     f32 radius, glm::vec3& outPoint)
{
    for (int attempt = 0; attempt < kNavRandomPointAttempts; ++attempt)
    {
        const f32 angle = (static_cast<f32>(std::rand()) / static_cast<f32>(RAND_MAX)) *
            6.2831853f;
        const f32 distance = std::sqrt(static_cast<f32>(std::rand()) / static_cast<f32>(RAND_MAX)) *
            radius;
        const glm::vec3 candidate =
            centre + glm::vec3(std::cos(angle) * distance, 0.0f, std::sin(angle) * distance);

        if (navMesh.nearestPoint(candidate, outPoint))
            return true;
    }
    return false;
}

static int navMeshSurfaceRandomPoint(zen::VM* vm, zen::Value* args, int nargs)
{
    NavMeshSurface* surface = selfNavMeshSurface(args);
    if (!surface || !surface->built() || nargs < 2 || !isVec3Instance(args[0]))
    {
        args[0] = zen::val_nil();
        return 1;
    }
    const glm::vec3 centre = readVec3(args[0]);
    const f32 radius = (f32)zen::to_number(args[1]);

    glm::vec3 onMesh;
    if (!navMeshSampleRandomPoint(surface->navMesh(), centre, radius, onMesh))
    {
        args[0] = zen::val_nil();
        return 1;
    }
    args[0] = makeVec3(vm, onMesh);
    return 1;
}

// Scalar twin of random_point() - same (success, x, y, z) convention as
// nearest_point_xyz above.
static int navMeshSurfaceRandomPointXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    NavMeshSurface* surface = selfNavMeshSurface(args);
    glm::vec3 onMesh(0.0f);
    bool found = false;
    if (surface && surface->built() && nargs >= 4)
    {
        const glm::vec3 centre(argFloat(args, nargs, 0, 0.0f), argFloat(args, nargs, 1, 0.0f),
                               argFloat(args, nargs, 2, 0.0f));
        const f32 radius = argFloat(args, nargs, 3, 0.0f);
        found = navMeshSampleRandomPoint(surface->navMesh(), centre, radius, onMesh);
    }
    args[0] = zen::val_bool(found);
    args[1] = zen::val_float(onMesh.x);
    args[2] = zen::val_float(onMesh.y);
    args[3] = zen::val_float(onMesh.z);
    return 4;
}

// AnimationLayer.play(clip, mode, blend_time) - mode and blend_time are
// optional, defaulting the same way Animator::play()/AnimationLayer::play()
// do in C++ (PlayMode::Loop, 0.2s), the same optional-tail pattern vec3Init
// uses above for Vec3(x, y, z).
static int animationLayerPlay(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    AnimationLayer* layer = selfAnimationLayer(args);
    if (!layer || nargs < 1 || !zen::is_string(args[0]))
        return 0;
    const std::string clip(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0]));
    const PlayMode mode =
        nargs >= 2 ? static_cast<PlayMode>(zen::to_integer(args[1])) : PlayMode::Loop;
    const f32 blendTime = nargs >= 3 ? (f32)zen::to_number(args[2]) : 0.2f;
    layer->play(clip, mode, blendTime);
    return 0;
}

static int animationLayerCrossFade(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    AnimationLayer* layer = selfAnimationLayer(args);
    if (!layer || nargs < 1 || !zen::is_string(args[0]))
        return 0;
    const std::string clip(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0]));
    const f32 duration = nargs >= 2 ? (f32)zen::to_number(args[1]) : 0.2f;
    layer->crossFade(clip, duration);
    return 0;
}

static int animationLayerPlayOneShot(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    AnimationLayer* layer = selfAnimationLayer(args);
    if (!layer || nargs < 2 || !zen::is_string(args[0]) || !zen::is_string(args[1]))
        return 0;
    const std::string clip(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0]));
    const std::string returnTo(zen::safe_string_chars(args[1]),
                               (usize)zen::safe_string_len(args[1]));
    const f32 blendTime = nargs >= 3 ? (f32)zen::to_number(args[2]) : 0.2f;
    layer->playOneShot(clip, returnTo, blendTime);
    return 0;
}

static int animationLayerStop(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    if (AnimationLayer* layer = selfAnimationLayer(args))
        layer->stop();
    return 0;
}

static int animationLayerIsPaused(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    AnimationLayer* layer = selfAnimationLayer(args);
    args[0] = zen::val_bool(layer && layer->paused());
    return 1;
}

static int animationLayerSetPaused(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (AnimationLayer* layer = selfAnimationLayer(args))
        if (nargs >= 1)
            layer->setPaused(zen::is_truthy(args[0]));
    return 0;
}

static int animationLayerSetSpeed(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (AnimationLayer* layer = selfAnimationLayer(args))
        if (nargs >= 1)
            layer->setSpeed((f32)zen::to_number(args[0]));
    return 0;
}

static int animationLayerIsPlaying(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    AnimationLayer* layer = selfAnimationLayer(args);
    if (!layer || nargs < 1 || !zen::is_string(args[0]))
    {
        args[0] = zen::val_bool(false);
        return 1;
    }
    const std::string clip(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0]));
    args[0] = zen::val_bool(layer->isPlaying(clip));
    return 1;
}

static int animationLayerGetCurrent(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    AnimationLayer* layer = selfAnimationLayer(args);
    if (!layer)
    {
        args[0] = zen::val_obj((zen::Obj*)vm->make_string("", 0));
        return 1;
    }
    const std::string& current = layer->current();
    args[0] = zen::val_obj((zen::Obj*)vm->make_string(current.c_str(), (int)current.size()));
    return 1;
}

static int animationLayerGetTime(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    AnimationLayer* layer = selfAnimationLayer(args);
    args[0] = zen::val_float(layer ? (f64)layer->time() : 0.0);
    return 1;
}

static int animationLayerGetDuration(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    AnimationLayer* layer = selfAnimationLayer(args);
    args[0] = zen::val_float(layer ? (f64)layer->duration() : 0.0);
    return 1;
}

static int animationLayerGetNormalizedTime(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    AnimationLayer* layer = selfAnimationLayer(args);
    args[0] = zen::val_float(layer ? (f64)layer->normalizedTime() : 0.0);
    return 1;
}

static int animationLayerGetWrappedTime(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    AnimationLayer* layer = selfAnimationLayer(args);
    args[0] = zen::val_float(layer ? (f64)layer->wrappedTime() : 0.0);
    return 1;
}

static int animationLayerIsFinished(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    AnimationLayer* layer = selfAnimationLayer(args);
    args[0] = zen::val_bool(layer && layer->finished());
    return 1;
}

// Events the last update() crossed. Two calls rather than a list, so a
// script that fires nothing this frame - which is nearly every frame - pays
// one integer compare and allocates nothing:
//
//     for i in range(layer.event_count()):
//         if layer.event(i) == "footstep":
//             play_step_sound()
// ---------------------------------------------------------------- RigidBody
//
// What a script needs to push a body around and to ask what it is doing:
// forces and impulses in, velocities and mass out. A script had none of this
// before, so anything physical had to be written in C++.

static int rigidBodyGetVelocity(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    Physics::RigidBody* body = selfRigidBody(args);
    args[0] = makeVec3(vm, body ? body->velocity() : glm::vec3(0.0f));
    return 1;
}

static int rigidBodySetVelocity(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Physics::RigidBody* body = selfRigidBody(args))
        if (nargs >= 1)
            body->setVelocity(readVec3(args[0]));
    return 0;
}

static int rigidBodyGetAngularVelocity(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    Physics::RigidBody* body = selfRigidBody(args);
    args[0] = makeVec3(vm, body ? body->angularVelocity() : glm::vec3(0.0f));
    return 1;
}

static int rigidBodySetAngularVelocity(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Physics::RigidBody* body = selfRigidBody(args))
        if (nargs >= 1)
            body->setAngularVelocity(readVec3(args[0]));
    return 0;
}

static int rigidBodyGetMass(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Physics::RigidBody* body = selfRigidBody(args);
    args[0] = zen::val_float(body ? (f64)body->mass() : 0.0);
    return 1;
}

static int rigidBodySetMass(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    // Rejected inside setMass() when it is not positive and finite, with a
    // message - the script does not get to silently break the body.
    if (Physics::RigidBody* body = selfRigidBody(args))
        if (nargs >= 1)
            body->setMass((f32)zen::to_number(args[0]));
    return 0;
}

static int rigidBodyAddForce(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Physics::RigidBody* body = selfRigidBody(args))
        if (nargs >= 1)
            body->addForce(readVec3(args[0]));
    return 0;
}

static int rigidBodyAddForceAtPoint(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Physics::RigidBody* body = selfRigidBody(args))
        if (nargs >= 2)
            body->addForceAtPoint(readVec3(args[0]), readVec3(args[1]));
    return 0;
}

static int rigidBodyAddTorque(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Physics::RigidBody* body = selfRigidBody(args))
        if (nargs >= 1)
            body->addTorque(readVec3(args[0]));
    return 0;
}

static int rigidBodyApplyImpulseAtPoint(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Physics::RigidBody* body = selfRigidBody(args))
        if (nargs >= 2)
            body->applyImpulseAtPoint(readVec3(args[0]), readVec3(args[1]));
    return 0;
}

static int rigidBodyIsAwake(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Physics::RigidBody* body = selfRigidBody(args);
    args[0] = zen::val_bool(body && body->awake());
    return 1;
}

static int rigidBodyWake(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    if (Physics::RigidBody* body = selfRigidBody(args))
        body->setAwake(true);
    return 0;
}

static int rigidBodyIsDynamic(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Physics::RigidBody* body = selfRigidBody(args);
    args[0] = zen::val_bool(body && body->isDynamic());
    return 1;
}

static int rigidBodySetBox(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Physics::RigidBody* body = selfRigidBody(args))
        if (nargs >= 1)
            body->setBox(readVec3(args[0]));
    return 0;
}

static int rigidBodySetSphere(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Physics::RigidBody* body = selfRigidBody(args))
        if (nargs >= 1)
            body->setSphere((f32)zen::to_number(args[0]));
    return 0;
}

// -------------------------------------------------------------------- Joint
//
// One script class for every joint kind, dispatching on kind() inside. A
// class per kind would mean nine, and a script commanding a robot wants the
// same two calls whichever joint is under it: a target and a motor.

static Physics::Joint* selfJoint(zen::Value* args)
{
    return zen::zen_instance_data<Physics::Joint>(args[-1]);
}

static int jointGetKind(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    Physics::Joint* joint = selfJoint(args);
    const char* name = joint ? jointKindScriptName(joint->kind()) : "";
    args[0] = zen::val_obj((zen::Obj*)vm->make_string(name, (int)std::strlen(name)));
    return 1;
}

// The joint's own coordinate: an angle in radians for the rotating kinds, a
// distance along the axis for the sliding ones.
static int jointGetPosition(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Physics::Joint* joint = selfJoint(args);
    f32 value = 0.0f;
    if (joint)
    {
        switch (joint->kind())
        {
        case Physics::JointKind::Hinge:
            value = static_cast<Physics::HingeJoint*>(joint)->currentAngle();
            break;
        case Physics::JointKind::Slider:
            value = static_cast<Physics::SliderJoint*>(joint)->currentPosition();
            break;
        case Physics::JointKind::Wheel:
            value = static_cast<Physics::WheelJoint*>(joint)->steeringAngle();
            break;
        default:
            break;
        }
    }
    args[0] = zen::val_float((f64)value);
    return 1;
}

// Hold a target: an angle for a hinge, a position for a slider, a steering
// angle for a wheel. maxSpeed of 0 leaves the actuator uncapped, which is
// only stable when the torque budget is tight - see HingeJoint::setServo().
static int jointSetServo(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    Physics::Joint* joint = selfJoint(args);
    if (!joint || nargs < 2)
        return 0;
    const f32 target = (f32)zen::to_number(args[0]);
    const f32 effort = (f32)zen::to_number(args[1]);
    const f32 maxSpeed = nargs >= 3 ? (f32)zen::to_number(args[2]) : 0.0f;
    switch (joint->kind())
    {
    case Physics::JointKind::Hinge:
        static_cast<Physics::HingeJoint*>(joint)->setServo(target, effort, maxSpeed);
        break;
    case Physics::JointKind::Slider:
        static_cast<Physics::SliderJoint*>(joint)->setServo(target, effort, maxSpeed);
        break;
    case Physics::JointKind::Wheel:
        static_cast<Physics::WheelJoint*>(joint)->setSteeringServo(target, effort, maxSpeed);
        break;
    default:
        break;
    }
    return 0;
}

// Drive at a speed rather than to a target - a wheel, a conveyor, a turret
// that spins.
static int jointSetMotor(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    Physics::Joint* joint = selfJoint(args);
    if (!joint || nargs < 2)
        return 0;
    const f32 speed = (f32)zen::to_number(args[0]);
    const f32 effort = (f32)zen::to_number(args[1]);
    switch (joint->kind())
    {
    case Physics::JointKind::Hinge:
        static_cast<Physics::HingeJoint*>(joint)->setMotor(speed, effort);
        break;
    case Physics::JointKind::Slider:
        static_cast<Physics::SliderJoint*>(joint)->setMotor(speed, effort);
        break;
    case Physics::JointKind::Wheel:
        // The drive motor, not the steering one: a script telling a wheel a
        // speed means the throttle.
        static_cast<Physics::WheelJoint*>(joint)->setSpinMotor(speed, effort);
        break;
    default:
        break;
    }
    return 0;
}

static int jointSetLimits(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    Physics::Joint* joint = selfJoint(args);
    if (!joint || nargs < 2)
        return 0;
    const f32 low = (f32)zen::to_number(args[0]);
    const f32 high = (f32)zen::to_number(args[1]);
    switch (joint->kind())
    {
    case Physics::JointKind::Hinge:
        static_cast<Physics::HingeJoint*>(joint)->setLimits(low, high);
        break;
    case Physics::JointKind::Slider:
        static_cast<Physics::SliderJoint*>(joint)->setLimits(low, high);
        break;
    case Physics::JointKind::Wheel:
        static_cast<Physics::WheelJoint*>(joint)->setSteeringLimits(low, high);
        break;
    default:
        break;
    }
    return 0;
}

static int jointIsEnabled(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Physics::Joint* joint = selfJoint(args);
    args[0] = zen::val_bool(joint && joint->enabled());
    return 1;
}

static int jointSetEnabled(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Physics::Joint* joint = selfJoint(args))
        if (nargs >= 1)
            joint->setEnabled(zen::is_truthy(args[0]));
    return 0;
}

static int animationLayerEventCount(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    AnimationLayer* layer = selfAnimationLayer(args);
    args[0] = zen::val_int(layer ? static_cast<int64_t>(layer->firedEvents().size()) : 0);
    return 1;
}

static int animationLayerEvent(zen::VM* vm, zen::Value* args, int nargs)
{
    AnimationLayer* layer = selfAnimationLayer(args);
    const int index = nargs >= 1 ? static_cast<int>(zen::to_number(args[0])) : -1;
    if (!layer || index < 0 || static_cast<usize>(index) >= layer->firedEvents().size())
    {
        args[0] = zen::val_nil();
        return 1;
    }
    const AnimationEvent* event = layer->firedEvents()[static_cast<usize>(index)];
    args[0] = zen::val_obj(
        (zen::Obj*)vm->make_string(event->name.c_str(), (int)event->name.size()));
    return 1;
}

static int animationLayerSeek(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (AnimationLayer* layer = selfAnimationLayer(args))
        if (nargs >= 1)
            layer->seek((f32)zen::to_number(args[0]));
    return 0;
}

// The skeleton a mask needs comes from the handle's own Animator, not from
// an argument - a no-op (rather than a crash) when the Animator has none.
static int animationLayerMaskAll(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    AnimationLayer* layer = selfAnimationLayer(args);
    const Animator* animator = animatorForLayerHandle(args);
    const Skeleton* skeleton = animator ? animator->skeleton() : nullptr;
    if (layer && skeleton && nargs >= 1)
        layer->maskAll(*skeleton, (f32)zen::to_number(args[0]));
    return 0;
}

static int animationLayerMaskFromBone(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    AnimationLayer* layer = selfAnimationLayer(args);
    const Animator* animator = animatorForLayerHandle(args);
    const Skeleton* skeleton = animator ? animator->skeleton() : nullptr;
    if (!layer || !skeleton || nargs < 2 || !zen::is_string(args[0]))
        return 0;
    const std::string rootBone(zen::safe_string_chars(args[0]),
                               (usize)zen::safe_string_len(args[0]));
    layer->maskFromBone(*skeleton, rootBone.c_str(), (f32)zen::to_number(args[1]));
    return 0;
}

// -------------------------------------------------------------------- Agent
//
// A script gives an agent its destination and reads whether it got there;
// the behaviors that decide how to move are authored in the inspector, not
// assembled from script (Agent::addBehavior<T>() stays C++-only).

static int agentSetGoal(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Agent* agent = selfAgent(args))
        if (nargs >= 1 && isVec3Instance(args[0]))
            agent->setGoal(readVec3(args[0]));
    return 0;
}

static int agentGetGoal(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    Agent* agent = selfAgent(args);
    args[0] = agent ? makeVec3(vm, agent->goal()) : zen::val_nil();
    return 1;
}

// Scalar twin of set_goal()/get_goal() - a wanderer or path-follower driving
// its own agent every frame never has to build a Vec3 just to hand it back
// out again on the next call.
static int agentSetGoalXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Agent* agent = selfAgent(args))
        if (nargs >= 3)
            agent->setGoal(glm::vec3(argFloat(args, nargs, 0, 0.0f), argFloat(args, nargs, 1, 0.0f),
                                     argFloat(args, nargs, 2, 0.0f)));
    return 0;
}

static int agentGetGoalXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Agent* agent = selfAgent(args);
    const glm::vec3 goal = agent ? agent->goal() : glm::vec3(0.0f);
    args[0] = zen::val_float(goal.x);
    args[1] = zen::val_float(goal.y);
    args[2] = zen::val_float(goal.z);
    return 3;
}

static int agentGoalReached(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Agent* agent = selfAgent(args);
    args[0] = zen::val_bool(agent && agent->goalReached());
    return 1;
}

static int agentGetGoalRadius(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Agent* agent = selfAgent(args);
    args[0] = zen::val_float(agent ? (f64)agent->goalRadius() : 0.0);
    return 1;
}

static int agentSetGoalRadius(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Agent* agent = selfAgent(args))
        if (nargs >= 1)
            agent->setGoalRadius((f32)zen::to_number(args[0]));
    return 0;
}

static int agentGetMaxSpeed(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Agent* agent = selfAgent(args);
    args[0] = zen::val_float(agent ? (f64)agent->maxSpeed() : 0.0);
    return 1;
}

static int agentSetMaxSpeed(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Agent* agent = selfAgent(args))
        if (nargs >= 1)
            agent->setMaxSpeed((f32)zen::to_number(args[0]));
    return 0;
}

static int agentGetDesiredSpeed(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Agent* agent = selfAgent(args);
    args[0] = zen::val_float(agent ? (f64)agent->desiredSpeed() : 0.0);
    return 1;
}

static int agentSetDesiredSpeed(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Agent* agent = selfAgent(args))
        if (nargs >= 1)
            agent->setDesiredSpeed((f32)zen::to_number(args[0]));
    return 0;
}

static int agentGetRadius(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Agent* agent = selfAgent(args);
    args[0] = zen::val_float(agent ? (f64)agent->radius() : 0.0);
    return 1;
}

static int agentSetRadius(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Agent* agent = selfAgent(args))
        if (nargs >= 1)
            agent->setRadius((f32)zen::to_number(args[0]));
    return 0;
}

static int agentGetSenseRange(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Agent* agent = selfAgent(args);
    args[0] = zen::val_float(agent ? (f64)agent->senseRange() : 0.0);
    return 1;
}

static int agentSetSenseRange(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Agent* agent = selfAgent(args))
        if (nargs >= 1)
            agent->setSenseRange((f32)zen::to_number(args[0]));
    return 0;
}

static int agentGetFriendMask(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Agent* agent = selfAgent(args);
    args[0] = zen::val_int(agent ? (s64)agent->friendMask() : 0);
    return 1;
}

static int agentSetFriendMask(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Agent* agent = selfAgent(args))
        if (nargs >= 1)
            agent->setFriendMask((AgentType)zen::to_integer(args[0]));
    return 0;
}

static int agentGetEnemyMask(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Agent* agent = selfAgent(args);
    args[0] = zen::val_int(agent ? (s64)agent->enemyMask() : 0);
    return 1;
}

static int agentGetType(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Agent* agent = selfAgent(args);
    args[0] = zen::val_int(agent ? (s64)agent->type() : 0);
    return 1;
}

static int agentSetType(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Agent* agent = selfAgent(args))
        if (nargs >= 1)
            agent->setType((AgentType)zen::to_integer(args[0]));
    return 0;
}

// ------------------------------------------------------------- AudioPlayer

static int audioPlayerPlay(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    if (AudioPlayer* player = selfAudioPlayer(args))
        player->play();
    return 0;
}

static int audioPlayerStop(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    AudioPlayer* player = selfAudioPlayer(args);
    args[0] = zen::val_bool(player && player->stop());
    return 1;
}

static int audioPlayerPause(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    AudioPlayer* player = selfAudioPlayer(args);
    args[0] = zen::val_bool(player && player->pause());
    return 1;
}

static int audioPlayerResume(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    AudioPlayer* player = selfAudioPlayer(args);
    args[0] = zen::val_bool(player && player->resume());
    return 1;
}

static int audioPlayerIsPlaying(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    AudioPlayer* player = selfAudioPlayer(args);
    args[0] = zen::val_bool(player && player->playing());
    return 1;
}

static int audioPlayerGetVolume(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    AudioPlayer* player = selfAudioPlayer(args);
    args[0] = zen::val_float(player ? (f64)player->volume() : 0.0);
    return 1;
}

static int audioPlayerSetVolume(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (AudioPlayer* player = selfAudioPlayer(args))
        if (nargs >= 1)
            player->setVolume((f32)zen::to_number(args[0]));
    return 0;
}

static int audioPlayerGetPitch(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    AudioPlayer* player = selfAudioPlayer(args);
    args[0] = zen::val_float(player ? (f64)player->pitch() : 0.0);
    return 1;
}

static int audioPlayerSetPitch(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (AudioPlayer* player = selfAudioPlayer(args))
        if (nargs >= 1)
            player->setPitch((f32)zen::to_number(args[0]));
    return 0;
}

static int audioPlayerGetPan(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    AudioPlayer* player = selfAudioPlayer(args);
    args[0] = zen::val_float(player ? (f64)player->pan() : 0.0);
    return 1;
}

static int audioPlayerSetPan(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (AudioPlayer* player = selfAudioPlayer(args))
        if (nargs >= 1)
            player->setPan((f32)zen::to_number(args[0]));
    return 0;
}

static int audioPlayerGetLoop(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    AudioPlayer* player = selfAudioPlayer(args);
    args[0] = zen::val_bool(player && player->loop());
    return 1;
}

static int audioPlayerSetLoop(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (AudioPlayer* player = selfAudioPlayer(args))
        if (nargs >= 1)
            player->setLoop(zen::is_truthy(args[0]));
    return 0;
}

// ------------------------------------------------------------ ParticleEffect

static int particleEffectPlay(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    if (ParticleEffect* effect = selfParticleEffect(args))
        effect->play();
    return 0;
}

static int particleEffectStop(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    if (ParticleEffect* effect = selfParticleEffect(args))
        effect->stop();
    return 0;
}

static int particleEffectIsPlaying(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    ParticleEffect* effect = selfParticleEffect(args);
    args[0] = zen::val_bool(effect && effect->isPlaying());
    return 1;
}

static int particleEffectIsFinished(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    ParticleEffect* effect = selfParticleEffect(args);
    args[0] = zen::val_bool(effect && effect->isFinished());
    return 1;
}

static int particleEffectGetUseOwnerDirection(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    ParticleEffect* effect = selfParticleEffect(args);
    args[0] = zen::val_bool(effect && effect->useOwnerDirection());
    return 1;
}

static int particleEffectSetUseOwnerDirection(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (ParticleEffect* effect = selfParticleEffect(args))
        if (nargs >= 1)
            effect->setUseOwnerDirection(zen::is_truthy(args[0]));
    return 0;
}

// -------------------------------------------------------------------- Beam

static int beamSetPoints(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Beam* beam = selfBeam(args))
        if (nargs >= 2 && isVec3Instance(args[0]) && isVec3Instance(args[1]))
            beam->setPoints(readVec3(args[0]), readVec3(args[1]));
    return 0;
}

static int beamGetStart(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    Beam* beam = selfBeam(args);
    args[0] = beam ? makeVec3(vm, beam->start()) : zen::val_nil();
    return 1;
}

static int beamGetEnd(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    Beam* beam = selfBeam(args);
    args[0] = beam ? makeVec3(vm, beam->end()) : zen::val_nil();
    return 1;
}

static int beamGetWidth(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Beam* beam = selfBeam(args);
    args[0] = zen::val_float(beam ? (f64)beam->width() : 0.0);
    return 1;
}

static int beamSetWidth(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Beam* beam = selfBeam(args))
        if (nargs >= 1)
            beam->setWidth((f32)zen::to_number(args[0]));
    return 0;
}

static int beamGetSegmentLength(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Beam* beam = selfBeam(args);
    args[0] = zen::val_float(beam ? (f64)beam->segmentLength() : 0.0);
    return 1;
}

static int beamSetSegmentLength(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Beam* beam = selfBeam(args))
        if (nargs >= 1)
            beam->setSegmentLength((f32)zen::to_number(args[0]));
    return 0;
}

static int beamGetTravelTime(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Beam* beam = selfBeam(args);
    args[0] = zen::val_float(beam ? (f64)beam->travelTime() : 0.0);
    return 1;
}

static int beamSetTravelTime(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Beam* beam = selfBeam(args))
        if (nargs >= 1)
            beam->setTravelTime((f32)zen::to_number(args[0]));
    return 0;
}

// colorHead/colorTail cross into script as packed 0xAARRGGBB ints, the same
// representation Color already converts to/from (Color::operator u32(),
// Color(u32)) - no new wrapper class for four bytes.
static int beamSetColor(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Beam* beam = selfBeam(args))
        if (nargs >= 1)
        {
            const Color head(static_cast<u32>(zen::to_integer(args[0])));
            const Color tail = nargs >= 2 ? Color(static_cast<u32>(zen::to_integer(args[1])))
                                           : Color(Color::Transparent);
            beam->setColor(head, tail);
        }
    return 0;
}

static int beamGetColorHead(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Beam* beam = selfBeam(args);
    args[0] = zen::val_int(beam ? (s64)beam->colorHead().value() : 0);
    return 1;
}

static int beamGetColorTail(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Beam* beam = selfBeam(args);
    args[0] = zen::val_int(beam ? (s64)beam->colorTail().value() : 0);
    return 1;
}

static int beamFire(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    if (Beam* beam = selfBeam(args))
        beam->fire();
    return 0;
}

static int beamIsFiring(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Beam* beam = selfBeam(args);
    args[0] = zen::val_bool(beam && beam->isFiring());
    return 1;
}

// ---------------------------------------------------------------- Billboard

static int billboardSetSize(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Billboard* billboard = selfBillboard(args))
        if (nargs >= 2)
            billboard->setSize((f32)zen::to_number(args[0]), (f32)zen::to_number(args[1]));
    return 0;
}

static int billboardGetSize(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Billboard* billboard = selfBillboard(args);
    const glm::vec2 size = billboard ? billboard->size() : glm::vec2(0.0f);
    args[0] = zen::val_float(size.x);
    args[1] = zen::val_float(size.y);
    return 2;
}

static int billboardSetColor(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Billboard* billboard = selfBillboard(args))
        if (nargs >= 1)
            billboard->setColor(Color(static_cast<u32>(zen::to_integer(args[0]))));
    return 0;
}

static int billboardGetColor(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Billboard* billboard = selfBillboard(args);
    args[0] = zen::val_int(billboard ? (s64)billboard->color().value() : 0);
    return 1;
}

// ----------------------------------------------------------------- Ragdoll

static int ragdollActivate(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Ragdoll* ragdoll = selfRagdoll(args);
    args[0] = zen::val_bool(ragdoll && ragdoll->activate());
    return 1;
}

static int ragdollDeactivate(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    if (Ragdoll* ragdoll = selfRagdoll(args))
        ragdoll->deactivate();
    return 0;
}

static int ragdollIsActive(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Ragdoll* ragdoll = selfRagdoll(args);
    args[0] = zen::val_bool(ragdoll && ragdoll->active());
    return 1;
}

static int ragdollIsValid(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    // ensureBuilt(), not valid(): the skeleton is only turned into bodies on
    // the first activate(), which on_start runs before. valid() there answered
    // "no" on a ragdoll that was configured correctly.
    Ragdoll* ragdoll = selfRagdoll(args);
    args[0] = zen::val_bool(ragdoll && ragdoll->ensureBuilt());
    return 1;
}

static int ragdollGetCollisionMask(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Ragdoll* ragdoll = selfRagdoll(args);
    args[0] = zen::val_int(ragdoll ? (s64)ragdoll->collisionMask() : 0);
    return 1;
}

static int ragdollSetCollisionMask(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Ragdoll* ragdoll = selfRagdoll(args))
        if (nargs >= 1)
            ragdoll->setCollisionMask((u32)zen::to_integer(args[0]));
    return 0;
}

// ---------------------------------------------------------------- SoftBody

// SceneSerializer.cpp keeps the same table, but inside its own anonymous
// namespace - not reachable from here, so a script's set_pin_mode() gets its
// own copy of the same five names rather than a shared declaration.
static bool softBodyPinModeFromScriptName(const std::string& name, SoftBody::PinMode& out)
{
    if (name == "None") { out = SoftBody::PinMode::None; return true; }
    if (name == "TopRow") { out = SoftBody::PinMode::TopRow; return true; }
    if (name == "Corners") { out = SoftBody::PinMode::Corners; return true; }
    if (name == "HeightThreshold") { out = SoftBody::PinMode::HeightThreshold; return true; }
    if (name == "Anchors") { out = SoftBody::PinMode::Anchors; return true; }
    return false;
}

static int softBodySetWind(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (SoftBody* softBody = selfSoftBody(args))
        if (nargs >= 1 && isVec3Instance(args[0]))
            softBody->setWind(readVec3(args[0]));
    return 0;
}

static int softBodyGetWind(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    SoftBody* softBody = selfSoftBody(args);
    args[0] = softBody ? makeVec3(vm, softBody->wind()) : zen::val_nil();
    return 1;
}

static int softBodySetTotalMass(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (SoftBody* softBody = selfSoftBody(args))
        if (nargs >= 1)
            softBody->setTotalMass((f32)zen::to_number(args[0]));
    return 0;
}

static int softBodyRebuild(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    // rebuild() reads the rest mesh, which only ensureBuilt() ever captures -
    // called straight from a script before the component's own first update it
    // found no mesh and failed silently. ensureBuilt() ends in a rebuild() of
    // its own, so this only rebuilds again once the mesh is already there.
    SoftBody* softBody = selfSoftBody(args);
    bool rebuilt = false;
    if (softBody)
        rebuilt = softBody->valid() ? softBody->rebuild() : softBody->ensureBuilt();
    args[0] = zen::val_bool(rebuilt);
    return 1;
}

static int softBodyReset(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    SoftBody* softBody = selfSoftBody(args);
    args[0] = zen::val_bool(softBody && softBody->reset());
    return 1;
}

static int softBodyGetParticleCount(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    SoftBody* softBody = selfSoftBody(args);
    if (softBody)
        softBody->ensureBuilt();
    args[0] = zen::val_int(softBody ? (s64)softBody->particleCount() : 0);
    return 1;
}

static int softBodySetPinned(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (SoftBody* softBody = selfSoftBody(args))
        if (nargs >= 2)
            softBody->setPinned((u32)zen::to_integer(args[0]), zen::is_truthy(args[1]));
    return 0;
}

static int softBodyGetParticlePosition(zen::VM* vm, zen::Value* args, int nargs)
{
    SoftBody* softBody = selfSoftBody(args);
    if (!softBody || nargs < 1)
    {
        args[0] = zen::val_nil();
        return 1;
    }
    args[0] = makeVec3(vm, softBody->particlePosition((u32)zen::to_integer(args[0])));
    return 1;
}

static int softBodySetTwoWayCoupling(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (SoftBody* softBody = selfSoftBody(args))
        if (nargs >= 1)
            softBody->setTwoWayCoupling(zen::is_truthy(args[0]));
    return 0;
}

static int softBodyGetTwoWayCoupling(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    SoftBody* softBody = selfSoftBody(args);
    args[0] = zen::val_bool(softBody && softBody->twoWayCoupling());
    return 1;
}

static int softBodySetPressure(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (SoftBody* softBody = selfSoftBody(args))
        if (nargs >= 1)
            softBody->setPressure((f32)zen::to_number(args[0]));
    return 0;
}

static int softBodyGetPressure(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    SoftBody* softBody = selfSoftBody(args);
    args[0] = zen::val_float(softBody ? static_cast<f64>(softBody->pressure()) : 0.0);
    return 1;
}

static int softBodyGetHasVolumeConstraint(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    SoftBody* softBody = selfSoftBody(args);
    args[0] = zen::val_bool(softBody && softBody->hasVolumeConstraint());
    return 1;
}

static int softBodyGetCurrentVolume(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    SoftBody* softBody = selfSoftBody(args);
    args[0] = zen::val_float(softBody ? static_cast<f64>(softBody->currentVolume()) : 0.0);
    return 1;
}

static int softBodySetPinMode(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    SoftBody* softBody = selfSoftBody(args);
    if (softBody && nargs >= 1 && zen::is_string(args[0]))
    {
        const std::string name(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0]));
        SoftBody::PinMode mode = softBody->pinMode();
        if (softBodyPinModeFromScriptName(name, mode))
            softBody->setPinMode(mode);
    }
    return 0;
}

static int softBodySetLeftAnchor(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (SoftBody* softBody = selfSoftBody(args))
        if (nargs >= 1)
            softBody->setLeftAnchor(readGameObject(args[0]));
    return 0;
}

static int softBodySetRightAnchor(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (SoftBody* softBody = selfSoftBody(args))
        if (nargs >= 1)
            softBody->setRightAnchor(readGameObject(args[0]));
    return 0;
}

static int softBodyGetLeftAnchor(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    SoftBody* softBody = selfSoftBody(args);
    Scene* scene = softBody && softBody->owner() ? softBody->owner()->scene() : nullptr;
    args[0] = scene ? makeGameObjectValue(vm, scene, softBody->leftAnchor()) : zen::val_nil();
    return 1;
}

static int softBodyGetRightAnchor(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    SoftBody* softBody = selfSoftBody(args);
    Scene* scene = softBody && softBody->owner() ? softBody->owner()->scene() : nullptr;
    args[0] = scene ? makeGameObjectValue(vm, scene, softBody->rightAnchor()) : zen::val_nil();
    return 1;
}

// ------------------------------------------------------------------- Grass

static int grassAddInfluencer(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    Grass* grass = selfGrass(args);
    bool added = false;
    if (grass && nargs >= 3 && isVec3Instance(args[0]))
        added = grass->addInfluencer(readVec3(args[0]), (f32)zen::to_number(args[1]),
                                     (f32)zen::to_number(args[2]));
    args[0] = zen::val_bool(added);
    return 1;
}

static int grassAddInfluencerXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    Grass* grass = selfGrass(args);
    bool added = false;
    if (grass && nargs >= 5)
    {
        const glm::vec3 centre((f32)zen::to_number(args[0]), (f32)zen::to_number(args[1]),
                               (f32)zen::to_number(args[2]));
        added = grass->addInfluencer(centre, (f32)zen::to_number(args[3]),
                                     (f32)zen::to_number(args[4]));
    }
    args[0] = zen::val_bool(added);
    return 1;
}

static int grassClearInfluencers(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    if (Grass* grass = selfGrass(args))
        grass->clearInfluencers();
    return 0;
}

static int grassGetInfluencerCount(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Grass* grass = selfGrass(args);
    args[0] = zen::val_int(grass ? (s64)grass->influencerCount() : 0);
    return 1;
}

static int grassSetWind(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Grass* grass = selfGrass(args))
        if (nargs >= 1)
            grass->setWind((f32)zen::to_number(args[0]));
    return 0;
}

static int grassGetWind(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Grass* grass = selfGrass(args);
    args[0] = zen::val_float(grass ? static_cast<f64>(grass->wind()) : 0.0);
    return 1;
}

static int grassSetHeight(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Grass* grass = selfGrass(args))
        if (nargs >= 1)
            grass->setHeight((f32)zen::to_number(args[0]));
    return 0;
}

static int grassGetHeight(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Grass* grass = selfGrass(args);
    args[0] = zen::val_float(grass ? static_cast<f64>(grass->height()) : 0.0);
    return 1;
}

static int grassSetStiffness(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Grass* grass = selfGrass(args))
        if (nargs >= 1)
            grass->setStiffness((f32)zen::to_number(args[0]));
    return 0;
}

static int grassGetStiffness(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Grass* grass = selfGrass(args);
    args[0] = zen::val_float(grass ? static_cast<f64>(grass->stiffness()) : 0.0);
    return 1;
}

static int grassSetDrag(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Grass* grass = selfGrass(args))
        if (nargs >= 1)
            grass->setDrag((f32)zen::to_number(args[0]));
    return 0;
}

static int grassGetDrag(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Grass* grass = selfGrass(args);
    args[0] = zen::val_float(grass ? static_cast<f64>(grass->drag()) : 0.0);
    return 1;
}

static int grassGetCount(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Grass* grass = selfGrass(args);
    args[0] = zen::val_int(grass ? (s64)grass->count() : 0);
    return 1;
}

// ----------------------------------------------------------------- Vehicle

static int vehicleSetThrottle(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Vehicle* vehicle = selfVehicle(args))
        if (nargs >= 1)
            vehicle->setThrottle((f32)zen::to_number(args[0]));
    return 0;
}

static int vehicleSetBrake(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Vehicle* vehicle = selfVehicle(args))
        if (nargs >= 1)
            vehicle->setBrake((f32)zen::to_number(args[0]));
    return 0;
}

static int vehicleSetSteer(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Vehicle* vehicle = selfVehicle(args))
        if (nargs >= 1)
            vehicle->setSteer((f32)zen::to_number(args[0]));
    return 0;
}

static int vehicleGetSpeedKmh(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Vehicle* vehicle = selfVehicle(args);
    args[0] = zen::val_float(vehicle ? static_cast<f64>(vehicle->speedKmh()) : 0.0);
    return 1;
}

static int vehicleIsValid(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    // ensureBuilt(), not valid(): the wrapped RaycastVehicle is built lazily
    // on the first physics step, and on_start runs before that one. Asking
    // valid() there answered "no" on a perfectly good car and sent every
    // script down its own error path.
    Vehicle* vehicle = selfVehicle(args);
    args[0] = zen::val_bool(vehicle && vehicle->ensureBuilt());
    return 1;
}

static int vehicleResetSuspension(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    if (Vehicle* vehicle = selfVehicle(args))
        vehicle->resetSuspension();
    return 0;
}

// ------------------------------------------------------------- Motorcycle

static int motorcycleSetThrottle(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Motorcycle* motorcycle = selfMotorcycle(args))
        if (nargs >= 1)
            motorcycle->setThrottle((f32)zen::to_number(args[0]));
    return 0;
}

static int motorcycleSetBrake(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Motorcycle* motorcycle = selfMotorcycle(args))
        if (nargs >= 1)
            motorcycle->setBrake((f32)zen::to_number(args[0]));
    return 0;
}

static int motorcycleSetSteer(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Motorcycle* motorcycle = selfMotorcycle(args))
        if (nargs >= 1)
            motorcycle->setSteer((f32)zen::to_number(args[0]));
    return 0;
}

static int motorcycleGetSpeedKmh(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Motorcycle* motorcycle = selfMotorcycle(args);
    args[0] = zen::val_float(motorcycle ? static_cast<f64>(motorcycle->speedKmh()) : 0.0);
    return 1;
}

static int motorcycleGetCurrentLeanAngle(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Motorcycle* motorcycle = selfMotorcycle(args);
    args[0] = zen::val_float(motorcycle ? static_cast<f64>(motorcycle->currentLeanAngle()) : 0.0);
    return 1;
}

static int motorcycleIsValid(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Motorcycle* motorcycle = selfMotorcycle(args);
    args[0] = zen::val_bool(motorcycle && motorcycle->ensureBuilt());
    return 1;
}

static int motorcycleResetSuspension(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    if (Motorcycle* motorcycle = selfMotorcycle(args))
        motorcycle->resetSuspension();
    return 0;
}

// ------------------------------------------------------------ MorphRenderer

static int morphRendererPlay(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    MorphRenderer* renderer = selfMorphRenderer(args);
    if (!renderer || nargs < 1 || !zen::is_string(args[0]))
    {
        args[0] = zen::val_bool(false);
        return 1;
    }
    const std::string clip(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0]));
    const f32 blendTime = nargs >= 2 ? static_cast<f32>(zen::to_number(args[1])) : 0.15f;
    args[0] = zen::val_bool(renderer->play(clip, blendTime));
    return 1;
}

static int morphRendererSeek(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (MorphRenderer* renderer = selfMorphRenderer(args))
        if (nargs >= 1)
            renderer->seek(static_cast<f32>(zen::to_number(args[0])));
    return 0;
}

static int morphRendererGetCurrentClip(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    MorphRenderer* renderer = selfMorphRenderer(args);
    if (!renderer)
    {
        args[0] = zen::val_obj((zen::Obj*)vm->make_string("", 0));
        return 1;
    }
    const std::string& current = renderer->animator().currentClip();
    args[0] = zen::val_obj((zen::Obj*)vm->make_string(current.c_str(), (int)current.size()));
    return 1;
}

static int morphRendererGetTime(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    MorphRenderer* renderer = selfMorphRenderer(args);
    args[0] = zen::val_float(renderer ? static_cast<f64>(renderer->animator().time()) : 0.0);
    return 1;
}

static int morphRendererSetAnimationEnabled(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (MorphRenderer* renderer = selfMorphRenderer(args))
        if (nargs >= 1)
            renderer->setAnimationEnabled(zen::is_truthy(args[0]));
    return 0;
}

static int morphRendererGetAnimationEnabled(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    MorphRenderer* renderer = selfMorphRenderer(args);
    args[0] = zen::val_bool(renderer && renderer->animationEnabled());
    return 1;
}

static int morphRendererHasClip(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    MorphRenderer* renderer = selfMorphRenderer(args);
    if (!renderer || nargs < 1 || !zen::is_string(args[0]))
    {
        args[0] = zen::val_bool(false);
        return 1;
    }
    const std::string clip(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0]));
    args[0] = zen::val_bool(renderer->animator().hasClip(clip));
    return 1;
}

// ---------------------------------------------------------------- Fracture

static int fractureBake(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Fracture* fracture = selfFracture(args);
    args[0] = zen::val_bool(fracture && fracture->bake());
    return 1;
}

static int fractureBreak(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Fracture* fracture = selfFracture(args);
    args[0] = zen::val_bool(fracture && fracture->doBreak());
    return 1;
}

static int fractureBreakAt(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    Fracture* fracture = selfFracture(args);
    if (!fracture || nargs < 2 || !isVec3Instance(args[0]))
    {
        args[0] = zen::val_bool(false);
        return 1;
    }
    args[0] = zen::val_bool(fracture->breakAt(readVec3(args[0]), (f32)zen::to_number(args[1])));
    return 1;
}

static int fractureIsBaked(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Fracture* fracture = selfFracture(args);
    args[0] = zen::val_bool(fracture && fracture->baked());
    return 1;
}

static int fractureIsBroken(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Fracture* fracture = selfFracture(args);
    args[0] = zen::val_bool(fracture && fracture->broken());
    return 1;
}

static int fractureGetShardCount(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Fracture* fracture = selfFracture(args);
    args[0] = zen::val_int(fracture ? (s64)fracture->shardCount() : 0);
    return 1;
}

// -------------------------------------------------------------------- Road

static int roadAddPoint(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    Road* road = selfRoad(args);
    if (!road || nargs < 1)
    {
        args[0] = zen::val_bool(false);
        return 1;
    }
    GameObject* point = readGameObject(args[0]);
    const f32 width = nargs >= 2 ? (f32)zen::to_number(args[1]) : 6.0f;
    args[0] = zen::val_bool(road->addPoint(point, width));
    return 1;
}

static int roadInsertPoint(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    Road* road = selfRoad(args);
    if (!road || nargs < 2)
    {
        args[0] = zen::val_bool(false);
        return 1;
    }
    const usize index = (usize)zen::to_integer(args[0]);
    GameObject* point = readGameObject(args[1]);
    const f32 width = nargs >= 3 ? (f32)zen::to_number(args[2]) : 6.0f;
    args[0] = zen::val_bool(road->insertPoint(index, point, width));
    return 1;
}

static int roadRemovePoint(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    Road* road = selfRoad(args);
    if (!road || nargs < 1)
    {
        args[0] = zen::val_bool(false);
        return 1;
    }
    args[0] = zen::val_bool(road->removePoint(readGameObject(args[0])));
    return 1;
}

static int roadClearPoints(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    if (Road* road = selfRoad(args))
        road->clearPoints();
    return 0;
}

static int roadGetPointCount(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Road* road = selfRoad(args);
    args[0] = zen::val_int(road ? (s64)road->pointCount() : 0);
    return 1;
}

static int roadSetPointWidth(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Road* road = selfRoad(args))
        if (nargs >= 2)
            road->setPointWidth((usize)zen::to_integer(args[0]), (f32)zen::to_number(args[1]));
    return 0;
}

static int roadGetPointWidth(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    Road* road = selfRoad(args);
    const usize index = nargs >= 1 ? (usize)zen::to_integer(args[0]) : 0;
    args[0] = zen::val_float(road ? (f64)road->pointWidth(index) : 0.0);
    return 1;
}

// terrain is a GameObject handle rather than a Terrain component handle: the
// engine has no script-facing Terrain class of its own (Terrain is not in
// kScriptComponents), so this is the only shape script code could pass in.
static int roadSetTerrain(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Road* road = selfRoad(args))
        if (nargs >= 1)
        {
            GameObject* object = readGameObject(args[0]);
            road->setTerrain(object ? object->getComponent<Terrain>() : nullptr);
        }
    return 0;
}

static int roadSetSubdivisions(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Road* road = selfRoad(args))
        if (nargs >= 1)
            road->setSubdivisions((u32)zen::to_integer(args[0]));
    return 0;
}

static int roadGetSubdivisions(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Road* road = selfRoad(args);
    args[0] = zen::val_int(road ? (s64)road->subdivisions() : 0);
    return 1;
}

static int roadSetTextureRepeat(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Road* road = selfRoad(args))
        if (nargs >= 1)
            road->setTextureRepeat((f32)zen::to_number(args[0]));
    return 0;
}

static int roadGetTextureRepeat(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Road* road = selfRoad(args);
    args[0] = zen::val_float(road ? (f64)road->textureRepeat() : 0.0);
    return 1;
}

static int roadSetSurfaceOffset(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Road* road = selfRoad(args))
        if (nargs >= 1)
            road->setSurfaceOffset((f32)zen::to_number(args[0]));
    return 0;
}

static int roadGetSurfaceOffset(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Road* road = selfRoad(args);
    args[0] = zen::val_float(road ? (f64)road->surfaceOffset() : 0.0);
    return 1;
}

static int roadSetConformTerrain(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Road* road = selfRoad(args))
        if (nargs >= 1)
            road->setConformTerrain(zen::is_truthy(args[0]));
    return 0;
}

static int roadGetConformTerrain(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Road* road = selfRoad(args);
    args[0] = zen::val_bool(road && road->conformTerrain());
    return 1;
}

static int roadRebuild(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    if (Road* road = selfRoad(args))
        road->rebuild();
    return 0;
}

static int roadIsValid(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Road* road = selfRoad(args);
    args[0] = zen::val_bool(road && road->valid());
    return 1;
}

// Reads three 0-255 channels starting at `index` - the r, g, b tail every
// draw_*() native below takes instead of a colour object: a script picking a
// debug colour is choosing three numbers, not building a Color instance first.
static Color argColor(zen::Value* args, int nargs, int index)
{
    const u8 r = static_cast<u8>(glm::clamp(argFloat(args, nargs, index, 255.0f), 0.0f, 255.0f));
    const u8 g =
        static_cast<u8>(glm::clamp(argFloat(args, nargs, index + 1, 255.0f), 0.0f, 255.0f));
    const u8 b =
        static_cast<u8>(glm::clamp(argFloat(args, nargs, index + 2, 255.0f), 0.0f, 255.0f));
    return Color(r, g, b);
}

// draw_line(from, to, r, g, b) - a bare segment, the building block every
// other draw_*() below composes out of DebugDraw3D::line().
static int drawLine(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (nargs >= 5 && isVec3Instance(args[0]) && isVec3Instance(args[1]))
        DebugDraw().line(readVec3(args[0]), readVec3(args[1]), argColor(args, nargs, 2));
    return 0;
}

// draw_arrow(from, to, r, g, b) - a single head at `to`, sized off the
// segment's own length so it reads at any scale a script draws at.
static int drawArrow(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (nargs >= 5 && isVec3Instance(args[0]) && isVec3Instance(args[1]))
    {
        const glm::vec3 from = readVec3(args[0]);
        const glm::vec3 to = readVec3(args[1]);
        const f32 headSize = glm::distance(from, to) * 0.15f;
        DebugDraw().arrow(from, to, 0.0f, headSize, argColor(args, nargs, 2));
    }
    return 0;
}

// draw_cross(position, size, r, g, b) - marks a point without implying a
// facing, unlike draw_arrow().
static int drawCross(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (nargs >= 5 && isVec3Instance(args[0]))
        DebugDraw().cross(readVec3(args[0]), argFloat(args, nargs, 1, 0.1f),
                          argColor(args, nargs, 2));
    return 0;
}

// draw_box(min, max, r, g, b) - the two corners build the AABB DebugDraw3D::box()
// wants; a script has no reason to see the AABB type itself.
static int drawBox(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (nargs >= 5 && isVec3Instance(args[0]) && isVec3Instance(args[1]))
    {
        AABB bounds;
        bounds.expand(readVec3(args[0]));
        bounds.expand(readVec3(args[1]));
        DebugDraw().box(bounds, argColor(args, nargs, 2));
    }
    return 0;
}

// draw_circle(center, normal, radius, r, g, b) - DebugDraw3D::circle() takes
// the two vectors (u, v) that span the circle's own plane, not a normal, so
// a perpendicular basis is built here from `normal` the same way
// perpendicularBasis() does in DebugDraw3D.cpp (not reachable from here, it
// sits in that file's own anonymous namespace): pick whichever world axis is
// least parallel to the normal as a reference, then two cross products give
// an orthonormal (right, up) pair to hand to circle().
static int drawCircle(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (nargs >= 6 && isVec3Instance(args[0]) && isVec3Instance(args[1]))
    {
        const glm::vec3 center = readVec3(args[0]);
        const glm::vec3 normal = readVec3(args[1]);
        const f32 normalLength = glm::length(normal);
        if (normalLength > 1e-6f)
        {
            const glm::vec3 axis = normal / normalLength;
            const glm::vec3 reference =
                glm::abs(axis.y) > 0.99f ? glm::vec3(0.0f, 0.0f, 1.0f) : glm::vec3(0.0f, 1.0f, 0.0f);
            const glm::vec3 right = glm::normalize(glm::cross(axis, reference));
            const glm::vec3 up = glm::cross(right, axis);
            DebugDraw().circle(center, right, up, argFloat(args, nargs, 2, 1.0f), 24,
                               argColor(args, nargs, 3));
        }
    }
    return 0;
}

// draw_sphere(center, radius, r, g, b) - DebugDraw3D has no sphere() of its
// own; pointLightGizmo() already draws exactly this, three circles around
// the world axes, for a point light's range, so it is reused here rather
// than duplicated.
static int drawSphere(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (nargs >= 4 && isVec3Instance(args[0]))
        DebugDraw().pointLightGizmo(readVec3(args[0]), argFloat(args, nargs, 1, 1.0f),
                                    argColor(args, nargs, 2), 24);
    return 0;
}

// draw_axis(position, size) - builds the translation matrix axis() expects;
// a script only ever wants this at a point, never with its own rotation, so
// the identity basis is filled in here rather than exposed as a parameter.
static int drawAxis(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (nargs >= 2 && isVec3Instance(args[0]))
        DebugDraw().axis(glm::translate(glm::mat4(1.0f), readVec3(args[0])),
                         argFloat(args, nargs, 1, 1.0f));
    return 0;
}

// self.normalized() - nil for a zero-length vector rather than the NaN
// glm::normalize() would otherwise hand back, since that NaN would silently
// contaminate every reading further down a script (an AI steering direction
// computed from it, say).
static int vec3Normalized(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    const glm::vec3 v = readVec3(args[-1]);
    args[0] = glm::length(v) > 1e-6f ? makeVec3(vm, glm::normalize(v)) : zen::val_nil();
    return 1;
}

static int vec3Dot(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (nargs >= 1 && isVec3Instance(args[0]))
        args[0] = zen::val_float(static_cast<f64>(glm::dot(readVec3(args[-1]), readVec3(args[0]))));
    else
        args[0] = zen::val_float(0.0);
    return 1;
}

static int vec3Cross(zen::VM* vm, zen::Value* args, int nargs)
{
    const glm::vec3 other = nargs >= 1 && isVec3Instance(args[0]) ? readVec3(args[0])
                                                                   : glm::vec3(0.0f);
    args[0] = makeVec3(vm, glm::cross(readVec3(args[-1]), other));
    return 1;
}

static int vec3Distance(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (nargs >= 1 && isVec3Instance(args[0]))
        args[0] =
            zen::val_float(static_cast<f64>(glm::distance(readVec3(args[-1]), readVec3(args[0]))));
    else
        args[0] = zen::val_float(0.0);
    return 1;
}

static int vec3Lerp(zen::VM* vm, zen::Value* args, int nargs)
{
    const glm::vec3 other = nargs >= 1 && isVec3Instance(args[0]) ? readVec3(args[0])
                                                                   : glm::vec3(0.0f);
    const f32 t = argFloat(args, nargs, 1, 0.0f);
    args[0] = makeVec3(vm, glm::mix(readVec3(args[-1]), other, t));
    return 1;
}

static int vec3Scale(zen::VM* vm, zen::Value* args, int nargs)
{
    args[0] = makeVec3(vm, readVec3(args[-1]) * argFloat(args, nargs, 0, 1.0f));
    return 1;
}

// Shared by angle_between()/angle_between_xyz() - degrees, not radians: a
// script comparing against a field-of-view constant (90, say) reads far more
// naturally in degrees than in a fraction of pi. A zero-length side reads as
// parallel (0 degrees) rather than producing the NaN glm::angle() would give
// an unnormalized zero vector.
static f32 mathAngleBetweenValue(const glm::vec3& a, const glm::vec3& b)
{
    const f32 lengths = glm::length(a) * glm::length(b);
    if (lengths < 1e-6f)
        return 0.0f;
    const f32 cosine = glm::clamp(glm::dot(a, b) / lengths, -1.0f, 1.0f);
    return glm::degrees(std::acos(cosine));
}

static int mathAngleBetween(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (nargs < 2 || !isVec3Instance(args[0]) || !isVec3Instance(args[1]))
    {
        args[0] = zen::val_float(0.0);
        return 1;
    }
    args[0] = zen::val_float(
        static_cast<f64>(mathAngleBetweenValue(readVec3(args[0]), readVec3(args[1]))));
    return 1;
}

// Scalar twin of angle_between() - six loose numbers instead of two Vec3
// instances; nil operands never applied here since there is no instance to
// be absent, so a script simply cannot construct the "0 degrees" nil case
// by omission the way the Vec3 version can.
static int mathAngleBetweenXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (nargs < 6)
    {
        args[0] = zen::val_float(0.0);
        return 1;
    }
    const glm::vec3 a(argFloat(args, nargs, 0, 0.0f), argFloat(args, nargs, 1, 0.0f),
                      argFloat(args, nargs, 2, 0.0f));
    const glm::vec3 b(argFloat(args, nargs, 3, 0.0f), argFloat(args, nargs, 4, 0.0f),
                      argFloat(args, nargs, 5, 0.0f));
    args[0] = zen::val_float(static_cast<f64>(mathAngleBetweenValue(a, b)));
    return 1;
}

// Shared by move_towards()/move_towards_xyz() - the point on the segment
// from current to target that is maxDelta closer, clamped at target itself
// so it never overshoots - the same "arrive, don't oscillate" behaviour
// Unity's Vector3.MoveTowards gives a script driving an AI's own position
// each frame.
static glm::vec3 mathMoveTowardsValue(const glm::vec3& current, const glm::vec3& target,
                                     f32 maxDelta)
{
    const glm::vec3 delta = target - current;
    const f32 distance = glm::length(delta);
    return distance <= maxDelta || distance < 1e-6f ? target
                                                    : current + (delta / distance) * maxDelta;
}

static int mathMoveTowards(zen::VM* vm, zen::Value* args, int nargs)
{
    if (nargs < 3 || !isVec3Instance(args[0]) || !isVec3Instance(args[1]))
    {
        args[0] = zen::val_nil();
        return 1;
    }
    const glm::vec3 current = readVec3(args[0]);
    const glm::vec3 target = readVec3(args[1]);
    const f32 maxDelta = argFloat(args, nargs, 2, 0.0f);
    args[0] = makeVec3(vm, mathMoveTowardsValue(current, target, maxDelta));
    return 1;
}

// Scalar twin of move_towards() - current/target arrive as six loose
// numbers, maxDelta as the seventh; the result comes back as three numbers
// rather than nil-or-instance, since current == target is not a failure
// here, just current itself, unlike direction_to() below.
static int mathMoveTowardsXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    glm::vec3 result(0.0f);
    if (nargs >= 7)
    {
        const glm::vec3 current(argFloat(args, nargs, 0, 0.0f), argFloat(args, nargs, 1, 0.0f),
                                argFloat(args, nargs, 2, 0.0f));
        const glm::vec3 target(argFloat(args, nargs, 3, 0.0f), argFloat(args, nargs, 4, 0.0f),
                               argFloat(args, nargs, 5, 0.0f));
        const f32 maxDelta = argFloat(args, nargs, 6, 0.0f);
        result = mathMoveTowardsValue(current, target, maxDelta);
    }
    args[0] = zen::val_float(result.x);
    args[1] = zen::val_float(result.y);
    args[2] = zen::val_float(result.z);
    return 3;
}

// Shared by rotate_towards()/rotate_towards_xyz() - currentDir turned at
// most maxDegrees towards targetDir, both read as directions (not required
// to already be unit length) and the result always normalized - what steers
// an AI's own heading a limited number of degrees per frame without ever
// snapping straight onto the target. Returns false when either direction is
// too short to normalize, the only case that has no answer to give.
static bool mathRotateTowardsValue(const glm::vec3& rawCurrent, const glm::vec3& rawTarget,
                                   f32 maxDegrees, glm::vec3& outResult)
{
    const f32 currentLength = glm::length(rawCurrent);
    const f32 targetLength = glm::length(rawTarget);
    if (currentLength < 1e-6f || targetLength < 1e-6f)
        return false;
    const glm::vec3 current = rawCurrent / currentLength;
    const glm::vec3 target = rawTarget / targetLength;

    const f32 cosine = glm::clamp(glm::dot(current, target), -1.0f, 1.0f);
    const f32 angleDegrees = glm::degrees(std::acos(cosine));
    if (angleDegrees <= maxDegrees || angleDegrees < 1e-4f)
    {
        outResult = target;
        return true;
    }

    glm::vec3 axis = glm::cross(current, target);
    const f32 axisLength = glm::length(axis);
    // current and target are opposite (180 degrees apart): cross() is zero
    // and gives no turning axis, so one is built perpendicular to current
    // instead, the same fallback arrowHead() uses for a straight-up segment.
    if (axisLength < 1e-6f)
    {
        axis = glm::cross(glm::abs(current.y) > 0.99f ? glm::vec3(1.0f, 0.0f, 0.0f)
                                                       : glm::vec3(0.0f, 1.0f, 0.0f),
                          current);
    }
    axis = glm::normalize(axis);
    const glm::quat rotation = glm::angleAxis(glm::radians(maxDegrees), axis);
    outResult = glm::normalize(rotation * current);
    return true;
}

static int mathRotateTowards(zen::VM* vm, zen::Value* args, int nargs)
{
    if (nargs < 3 || !isVec3Instance(args[0]) || !isVec3Instance(args[1]))
    {
        args[0] = zen::val_nil();
        return 1;
    }
    glm::vec3 result;
    if (!mathRotateTowardsValue(readVec3(args[0]), readVec3(args[1]), argFloat(args, nargs, 2, 0.0f),
                               result))
    {
        args[0] = zen::val_nil();
        return 1;
    }
    args[0] = makeVec3(vm, result);
    return 1;
}

// Scalar twin of rotate_towards() - same (success, x, y, z) convention as
// the NavMeshSurface point queries: a zero-length direction has no rotation
// to give, so (false, 0, 0, 0) comes back instead of nil.
static int mathRotateTowardsXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    glm::vec3 result(0.0f);
    bool ok = false;
    if (nargs >= 7)
    {
        const glm::vec3 current(argFloat(args, nargs, 0, 0.0f), argFloat(args, nargs, 1, 0.0f),
                                argFloat(args, nargs, 2, 0.0f));
        const glm::vec3 target(argFloat(args, nargs, 3, 0.0f), argFloat(args, nargs, 4, 0.0f),
                               argFloat(args, nargs, 5, 0.0f));
        const f32 maxDegrees = argFloat(args, nargs, 6, 0.0f);
        ok = mathRotateTowardsValue(current, target, maxDegrees, result);
    }
    args[0] = zen::val_bool(ok);
    args[1] = zen::val_float(result.x);
    args[2] = zen::val_float(result.y);
    args[3] = zen::val_float(result.z);
    return 4;
}

// direction_to(from, to) -> the unit vector from one point to the other, nil
// when the two points coincide (there is no direction to give).
static int mathDirectionTo(zen::VM* vm, zen::Value* args, int nargs)
{
    if (nargs < 2 || !isVec3Instance(args[0]) || !isVec3Instance(args[1]))
    {
        args[0] = zen::val_nil();
        return 1;
    }
    const glm::vec3 delta = readVec3(args[1]) - readVec3(args[0]);
    const f32 length = glm::length(delta);
    args[0] = length > 1e-6f ? makeVec3(vm, delta / length) : zen::val_nil();
    return 1;
}

// Scalar twin of direction_to() - same (success, x, y, z) convention as
// every other _xyz query that can fail: (false, 0, 0, 0) when the two points
// coincide, (true, x, y, z) otherwise.
static int mathDirectionToXyz(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    glm::vec3 direction(0.0f);
    bool ok = false;
    if (nargs >= 6)
    {
        const glm::vec3 from(argFloat(args, nargs, 0, 0.0f), argFloat(args, nargs, 1, 0.0f),
                             argFloat(args, nargs, 2, 0.0f));
        const glm::vec3 to(argFloat(args, nargs, 3, 0.0f), argFloat(args, nargs, 4, 0.0f),
                           argFloat(args, nargs, 5, 0.0f));
        const glm::vec3 delta = to - from;
        const f32 length = glm::length(delta);
        if (length > 1e-6f)
        {
            direction = delta / length;
            ok = true;
        }
    }
    args[0] = zen::val_bool(ok);
    args[1] = zen::val_float(direction.x);
    args[2] = zen::val_float(direction.y);
    args[3] = zen::val_float(direction.z);
    return 4;
}

static void sceneScriptBindingsInit(zen::VM* vm)
{
    // Global rather than methods on any class - DebugDraw3D is a singleton
    // (DebugDraw3D::getSingleton(), reached through DebugDraw() everywhere
    // else), not a Scene facility, so a script has no owning instance to hang
    // these off of, the same reasoning as the input natives in
    // ScriptModule.cpp. Cleared at the start of every frame and consumed by
    // the render pass right after Component update - see Scene::update() -
    // so a call from on_start()/on_update() shows up the same frame; nothing
    // else in the frame reads them.
    vm->def_native("draw_line", drawLine, 5);
    vm->def_native("draw_arrow", drawArrow, 5);
    vm->def_native("draw_cross", drawCross, 5);
    vm->def_native("draw_box", drawBox, 5);
    vm->def_native("draw_circle", drawCircle, 6);
    vm->def_native("draw_sphere", drawSphere, 4);
    vm->def_native("draw_axis", drawAxis, 2);

    vm->def_native("angle_between", mathAngleBetween, 2);
    vm->def_native("angle_between_xyz", mathAngleBetweenXyz, 6);
    vm->def_native("move_towards", mathMoveTowards, 3);
    vm->def_native("move_towards_xyz", mathMoveTowardsXyz, 7);
    vm->def_native("rotate_towards", mathRotateTowards, 3);
    vm->def_native("rotate_towards_xyz", mathRotateTowardsXyz, 7);
    vm->def_native("direction_to", mathDirectionTo, 2);
    vm->def_native("direction_to_xyz", mathDirectionToXyz, 6);

    // Match the script-side shape used by Kinetix2D without importing its
    // 2D API: Radion scripts derive from ScriptComponent and receive their
    // 3D GameObject through self.node. Concrete Radion component handles
    // (Camera, Light, ...) derive from Component in
    // registerComponentClasses(), each with its native_data pointing at the
    // owning C++ component - the is_active/set_active pair below is theirs
    // for free.
    // PlayMode crosses into script as a plain int global, the same style as
    // a KEY_* constant - there is no PlayMode handle class, only the numbers
    // Animator::play()/AnimationLayer::play() already accept.
    const struct
    {
        const char* name;
        PlayMode mode;
    } playModeConstants[] = {
        {"PLAY_LOOP", PlayMode::Loop},
        {"PLAY_ONCE", PlayMode::Once},
        {"PLAY_PINGPONG", PlayMode::PingPong},
    };
    for (const auto& entry : playModeConstants)
        vm->def_global(entry.name, zen::val_int(static_cast<int>(entry.mode)));

    auto component = vm->def_class("Component");
    component.method("is_active", componentGetActive, 0);
    component.method("set_active", componentSetActive, 1);
    component.persistent(true).constructable(false).end();

    auto scriptComponent = vm->def_class("ScriptComponent");
    scriptComponent.parent("Component");
    scriptComponent.field("node");
    scriptComponent.constructable(false).persistent(false).end();

    gVec3Class = vm->def_class("Vec3")
        .field("x")
        .field("y")
        .field("z")
        .method("__init__", vec3Init, 3)
        .method("length", vec3Length, 0)
        .method("__add__", vec3Add, 1)
        .method("__sub__", vec3Sub, 1)
        .method("__mul__", vec3Mul, 1)
        .method("normalized", vec3Normalized, 0)
        .method("dot", vec3Dot, 1)
        .method("cross", vec3Cross, 1)
        .method("distance", vec3Distance, 1)
        .method("lerp", vec3Lerp, 2)
        .method("scale", vec3Scale, 1)
        .constructable(true)
        .persistent(false)
        .end();

    // Built only from C++ (makeMoveResult) as the return value of
    // CharacterController.move() - a script never constructs one directly.
    gMoveResultClass = vm->def_class("MoveResult")
        .field("collided")
        .field("grounded")
        .field("normal")
        .field("displacement")
        .constructable(false)
        .persistent(false)
        .end();

    // Built only from C++ (makeColor) as the return value of
    // Material.get_base_color()/get_emissive() - a script never constructs
    // one directly.
    gColorClass = vm->def_class("Color")
        .field("r")
        .field("g")
        .field("b")
        .field("a")
        .constructable(false)
        .persistent(false)
        .end();

    // Not a Component - an override slot on a MeshRenderer, addressed by the
    // owning GameObject's id and the slot index rather than by its own
    // identity (see makeMaterialHandle/selfMaterial). native_data is set to
    // the Scene, exactly like a GameObject handle, not to a MeshRenderer* or
    // a Material* - the override vector it lives in reallocates whenever
    // another slot gains its first override, which would leave a stored
    // pointer dangling.
    gMaterialClass = vm->def_class("Material")
        .field("object_id")
        .field("slot")
        .method("get_base_color", materialGetBaseColor, 0)
        .method("set_base_color", materialSetBaseColor, 4)
        .method("get_emissive", materialGetEmissive, 0)
        .method("set_emissive", materialSetEmissive, 4)
        .method("get_metallic", materialGetMetallic, 0)
        .method("set_metallic", materialSetMetallic, 1)
        .method("get_roughness", materialGetRoughness, 0)
        .method("set_roughness", materialSetRoughness, 1)
        .method("get_name", materialGetName, 0)
        .constructable(false)
        .persistent(false)
        .end();

    // Not a Component - an Animator layer slot, addressed by the owning
    // GameObject's id and an index rather than by its own identity (see
    // makeAnimationLayerHandle/selfAnimationLayer). native_data is set to the
    // Scene, exactly like a GameObject handle, not to an Animator*.
    vm->def_class("AnimationLayer")
        .field("object_id")
        .field("index")
        .method("play", animationLayerPlay, 3)
        .method("cross_fade", animationLayerCrossFade, 2)
        .method("play_one_shot", animationLayerPlayOneShot, 3)
        .method("stop", animationLayerStop, 0)
        .method("is_paused", animationLayerIsPaused, 0)
        .method("set_paused", animationLayerSetPaused, 1)
        .method("set_speed", animationLayerSetSpeed, 1)
        .method("is_playing", animationLayerIsPlaying, 1)
        .method("get_current", animationLayerGetCurrent, 0)
        .method("get_time", animationLayerGetTime, 0)
        .method("get_duration", animationLayerGetDuration, 0)
        .method("event_count", animationLayerEventCount, 0)
        .method("event", animationLayerEvent, 1)
        .method("get_normalized_time", animationLayerGetNormalizedTime, 0)
        .method("get_wrapped_time", animationLayerGetWrappedTime, 0)
        .method("is_finished", animationLayerIsFinished, 0)
        .method("seek", animationLayerSeek, 1)
        .method("mask_all", animationLayerMaskAll, 1)
        .method("mask_from_bone", animationLayerMaskFromBone, 2)
        .constructable(false)
        .persistent(false)
        .end();

    // The GameObject/Scene wrappers carry nothing but a raw pointer and
    // define no native destructor, so they stay ordinary GC objects: a script
    // calling scene.find() on every frame drops one wrapper per frame and the
    // collector takes them. A persistent class would arena-allocate each one,
    // keep it out of the GC list and never free it.
    //
    // "id" is the one field: a GameObject handle resolves the object fresh
    // from its Scene (native_data) on every call (selfGameObject/
    // resolveGameObjectById above) rather than keeping a raw GameObject*, so
    // an object destroyed after the handle was made simply stops resolving -
    // it never leaves the handle pointing at freed memory or, worse, at
    // whatever a later allocation reuses that address for.
    gGameObjectClass = vm->def_class("GameObject")
        .field("id")
        .method("get_name", goGetName, 0)
        .method("set_name", goSetName, 1)
        .method("get_tag", goGetTag, 0)
        .method("set_tag", goSetTag, 1)
        .method("get_active", goGetActive, 0)
        .method("set_active", goSetActive, 1)
        .method("get_position", goGetPosition, 0)
        .method("set_position", goSetPosition, 1)
        .method("get_position_xyz", goGetPositionXyz, 0)
        .method("set_position_xyz", goSetPositionXyz, 3)
        .method("get_scale", goGetScale, 0)
        .method("set_scale", goSetScale, 1)
        .method("get_rotation", goGetRotation, 0)
        .method("set_rotation", goSetRotation, 1)
        .method("get_rotation_xyz", goGetRotationXyz, 0)
        .method("set_rotation_xyz", goSetRotationXyz, 3)
        .method("yaw", goYaw, 1)
        .method("pitch", goPitch, 1)
        .method("roll", goRoll, 1)
        .method("get_parent", goGetParent, 0)
        .method("get_root", goGetRoot, 0)
        .method("get_child_count", goGetChildCount, 0)
        .method("get_child", goGetChild, 1)
        .method("find_child", goFindChild, 2)
        .method("dispose", goDispose, 0)
        .method("is_disposed", goIsDisposed, 0)
        .method("get_global_position", goGetGlobalPosition, 0)
        .method("set_global_position", goSetGlobalPosition, 1)
        .method("get_global_position_xyz", goGetGlobalPositionXyz, 0)
        .method("set_global_position_xyz", goSetGlobalPositionXyz, 3)
        .method("get_global_rotation", goGetGlobalRotation, 0)
        .method("set_global_rotation", goSetGlobalRotation, 1)
        .method("translate", goTranslate, 1)
        .method("translate_xyz", goTranslateXyz, 3)
        .method("get_forward", goGetForward, 0)
        .method("get_forward_xyz", goGetForwardXyz, 0)
        .method("get_right", goGetRight, 0)
        .method("get_right_xyz", goGetRightXyz, 0)
        .method("get_up", goGetUp, 0)
        .method("get_up_xyz", goGetUpXyz, 0)
        .method("move_forward", goMoveForward, 1)
        .method("move_right", goMoveRight, 1)
        .method("move_up", goMoveUp, 1)
        .method("look_at", goLookAt, 2)
        .method("look_at_xyz", goLookAtXyz, 6)
        .method("get_static", goGetStatic, 0)
        .method("set_static", goSetStatic, 1)
        .method("is_active_in_hierarchy", goIsActiveInHierarchy, 0)
        .method("get_component", goGetComponent, 1)
        .method("add_component", goAddComponent, 1)
        .method("remove_component", goRemoveComponent, 1)
        .method("has_component", goHasComponent, 1)
        .method("has_script", goHasScript, 0)
        .method("send_event", goSendEvent, 2)
        .constructable(false)
        .persistent(false)
        .end();

    vm->def_class("Scene")
        .method("find", sceneFind, 1)
        .method("find_by_tag", sceneFindByTag, 1)
        .method("find_component", sceneFindComponent, 1)
        .method("create", sceneCreate, 2)
        .method("destroy", sceneDestroy, 1)
        .method("reparent", sceneReparent, 2)
        .method("get_root", sceneGetRoot, 0)
        .method("raycast", sceneRaycast, 4)
        .method("apply_radial_impulse", sceneApplyRadialImpulse, 3)
        .method("apply_radial_velocity", sceneApplyRadialVelocity, 3)
        .method("instantiate", sceneInstantiate, 2)
        .constructable(false)
        .persistent(false)
        .end();

    // Built only from C++ (makeRaycastHit) as the return value of
    // Scene.raycast() - a script never constructs one directly.
    gRaycastHitClass = vm->def_class("RaycastHit")
        .field("point")
        .field("normal")
        .field("distance")
        .field("game_object")
        .constructable(false)
        .persistent(false)
        .end();
}

static int cameraGetFieldOfView(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Camera* camera = selfCamera(args);
    args[0] = zen::val_float(camera ? (f64)camera->fieldOfView() : 0.0);
    return 1;
}

static int cameraSetPerspective(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Camera* camera = selfCamera(args))
        if (nargs >= 4)
            camera->setPerspective((f32)zen::to_number(args[0]), (f32)zen::to_number(args[1]),
                                   (f32)zen::to_number(args[2]), (f32)zen::to_number(args[3]));
    return 0;
}

static int cameraGetOrthographicSize(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Camera* camera = selfCamera(args);
    args[0] = zen::val_float(camera ? (f64)camera->orthographicSize() : 0.0);
    return 1;
}

static int cameraSetOrthographic(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Camera* camera = selfCamera(args))
        if (nargs >= 4)
            camera->setOrthographic((f32)zen::to_number(args[0]), (f32)zen::to_number(args[1]),
                                    (f32)zen::to_number(args[2]), (f32)zen::to_number(args[3]));
    return 0;
}

static int cameraGetAspect(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Camera* camera = selfCamera(args);
    args[0] = zen::val_float(camera ? (f64)camera->aspect() : 0.0);
    return 1;
}

static int cameraSetAspect(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Camera* camera = selfCamera(args))
        if (nargs >= 1)
            camera->setAspect((f32)zen::to_number(args[0]));
    return 0;
}

static int cameraGetNearPlane(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Camera* camera = selfCamera(args);
    args[0] = zen::val_float(camera ? (f64)camera->nearPlane() : 0.0);
    return 1;
}

static int cameraGetFarPlane(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Camera* camera = selfCamera(args);
    args[0] = zen::val_float(camera ? (f64)camera->farPlane() : 0.0);
    return 1;
}

static int lightGetColor(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    Light* light = selfLight(args);
    args[0] = light ? makeVec3(vm, light->color()) : zen::val_nil();
    return 1;
}

static int lightSetColor(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Light* light = selfLight(args))
        if (nargs >= 1 && isVec3Instance(args[0]))
            light->setColor(readVec3(args[0]));
    return 0;
}

static int lightGetIntensity(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Light* light = selfLight(args);
    args[0] = zen::val_float(light ? (f64)light->intensity() : 0.0);
    return 1;
}

static int lightSetIntensity(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Light* light = selfLight(args))
        if (nargs >= 1)
            light->setIntensity((f32)zen::to_number(args[0]));
    return 0;
}

static int lightGetCastsShadows(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Light* light = selfLight(args);
    args[0] = zen::val_bool(light && light->castsShadows());
    return 1;
}

static int lightSetCastShadows(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Light* light = selfLight(args))
        if (nargs >= 1)
            light->setCastShadows(zen::is_truthy(args[0]));
    return 0;
}

static int lightGetVolumetric(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Light* light = selfLight(args);
    args[0] = zen::val_bool(light && light->volumetric());
    return 1;
}

static int lightSetVolumetric(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Light* light = selfLight(args))
        if (nargs >= 1)
            light->setVolumetric(zen::is_truthy(args[0]));
    return 0;
}

static int meshRendererGetVisibleInReflections(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    MeshRenderer* renderer = selfMeshRenderer(args);
    args[0] = zen::val_bool(renderer && renderer->visibleInReflections());
    return 1;
}

static int meshRendererSetVisibleInReflections(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (MeshRenderer* renderer = selfMeshRenderer(args))
        if (nargs >= 1)
            renderer->setVisibleInReflections(zen::is_truthy(args[0]));
    return 0;
}

static int meshRendererIsSubmeshVisible(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    MeshRenderer* renderer = selfMeshRenderer(args);
    args[0] = zen::val_bool(renderer && nargs >= 1 &&
                            renderer->submeshVisible((u32)zen::to_integer(args[0])));
    return 1;
}

static int meshRendererSetSubmeshVisible(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (MeshRenderer* renderer = selfMeshRenderer(args))
        if (nargs >= 2)
            renderer->setSubmeshVisible((u32)zen::to_integer(args[0]), zen::is_truthy(args[1]));
    return 0;
}

static int meshRendererGetSubmeshCount(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    MeshRenderer* renderer = selfMeshRenderer(args);
    args[0] = zen::val_int(renderer ? (s64)renderer->submeshCount() : 0);
    return 1;
}

static int meshRendererGetHiddenSubmeshCount(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    MeshRenderer* renderer = selfMeshRenderer(args);
    args[0] = zen::val_int(renderer ? (s64)renderer->hiddenSubmeshes().size() : 0);
    return 1;
}

static int meshRendererGetMaterialOverrideCount(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    MeshRenderer* renderer = selfMeshRenderer(args);
    args[0] = zen::val_int(renderer ? (s64)renderer->materialOverrideCount() : 0);
    return 1;
}

static int meshRendererClearMaterialOverrides(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    if (MeshRenderer* renderer = selfMeshRenderer(args))
        renderer->clearMaterialOverrides();
    return 0;
}

// Hands the script a handle to this slot's OVERRIDE, never the mesh's own
// shared material - ensureMaterialOverride() copies the mesh material into
// the slot the first time, so the handle always names something private to
// this object. Without that, a script writing through get_material() would
// change every other object still reading the mesh's material directly.
static int meshRendererGetMaterial(zen::VM* vm, zen::Value* args, int nargs)
{
    MeshRenderer* renderer = selfMeshRenderer(args);
    if (!renderer || nargs < 1)
    {
        args[0] = zen::val_nil();
        return 1;
    }
    const u32 slot = (u32)zen::to_integer(args[0]);
    renderer->ensureMaterialOverride(slot);
    args[0] = makeMaterialHandle(vm, renderer->owner(), slot);
    return 1;
}

static int meshRendererFindMaterial(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    MeshRenderer* renderer = selfMeshRenderer(args);
    if (!renderer || nargs < 1 || !zen::is_string(args[0]))
    {
        args[0] = zen::val_int(-1);
        return 1;
    }
    const std::string name(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0]));
    args[0] = zen::val_int((s64)renderer->findMaterialSlot(name));
    return 1;
}

static int meshRendererHasMesh(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    MeshRenderer* renderer = selfMeshRenderer(args);
    args[0] = zen::val_bool(renderer && renderer->mesh().valid());
    return 1;
}

// Shared tail of every set_* below. A desc with the same recipe resolves to
// the mesh already uploaded for it, so a script handing the same box to a
// hundred objects uploads one. The material comes from upload(), which fills
// a lit default in when the recipe carries none - without one the submesh
// would reach emitSubmesh() with no pipeline and be dropped in silence.
bool assignMesh(MeshRenderer* renderer, const MeshDesc& desc)
{
    // createMesh() uploads, so it needs a device. A script can reach here
    // without one - a headless test, a scene torn down after the GPU is gone -
    // and getSingleton() treats that as a caller bug rather than answering.
    if (!renderer || !GPU::tryGet())
        return false;
    const MeshHandle mesh = Assets().createMesh(desc);
    if (!mesh.valid())
        return false;
    renderer->setMesh(mesh);
    return true;
}

f32 argFloat(zen::Value* args, int nargs, int index, f32 fallback)
{
    return index < nargs ? static_cast<f32>(zen::to_number(args[index])) : fallback;
}

static int meshRendererSetBox(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    const glm::vec3 size(argFloat(args, nargs, 0, 1.0f), argFloat(args, nargs, 1, 1.0f),
                         argFloat(args, nargs, 2, 1.0f));
    const bool assigned = assignMesh(selfMeshRenderer(args), MeshDesc::box(size));
    args[0] = zen::val_bool(assigned);
    return 1;
}

static int meshRendererSetSphere(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    const bool assigned =
        assignMesh(selfMeshRenderer(args), MeshDesc::sphere(argFloat(args, nargs, 0, 0.5f), 16, 24));
    args[0] = zen::val_bool(assigned);
    return 1;
}

static int meshRendererSetPlane(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    const bool assigned =
        assignMesh(selfMeshRenderer(args), MeshDesc::plane(argFloat(args, nargs, 0, 1.0f),
                                                           argFloat(args, nargs, 1, 1.0f), 1, 1,
                                                           1.0f));
    args[0] = zen::val_bool(assigned);
    return 1;
}

static int meshRendererSetCylinder(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    const bool assigned =
        assignMesh(selfMeshRenderer(args), MeshDesc::cylinder(argFloat(args, nargs, 0, 0.5f),
                                                              argFloat(args, nargs, 1, 1.0f), 24));
    args[0] = zen::val_bool(assigned);
    return 1;
}

static int meshRendererSetCone(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    const bool assigned =
        assignMesh(selfMeshRenderer(args), MeshDesc::cone(argFloat(args, nargs, 0, 0.5f),
                                                          argFloat(args, nargs, 1, 1.0f), 24));
    args[0] = zen::val_bool(assigned);
    return 1;
}

static int meshRendererSetCapsule(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    const bool assigned =
        assignMesh(selfMeshRenderer(args), MeshDesc::capsule(argFloat(args, nargs, 0, 0.4f),
                                                             argFloat(args, nargs, 1, 1.0f), 8, 24));
    args[0] = zen::val_bool(assigned);
    return 1;
}

static int meshRendererSetTorus(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    const bool assigned =
        assignMesh(selfMeshRenderer(args), MeshDesc::torus(argFloat(args, nargs, 0, 1.0f),
                                                           argFloat(args, nargs, 1, 0.25f), 32, 16));
    args[0] = zen::val_bool(assigned);
    return 1;
}

static int meshRendererSetMeshFile(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    MeshRenderer* renderer = selfMeshRenderer(args);
    if (!renderer || nargs < 1 || !zen::is_string(args[0]))
    {
        args[0] = zen::val_bool(false);
        return 1;
    }
    const std::string file(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0]));
    args[0] = zen::val_bool(assignMesh(renderer, MeshDesc::fromFile(file)));
    return 1;
}

static int characterControllerGetRadius(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    CharacterController* controller = selfCharacterController(args);
    args[0] = zen::val_float(controller ? (f64)controller->radius() : 0.0);
    return 1;
}

static int characterControllerSetRadius(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (CharacterController* controller = selfCharacterController(args))
        if (nargs >= 1)
            controller->setRadius((f32)zen::to_number(args[0]));
    return 0;
}

static int characterControllerGetHeight(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    CharacterController* controller = selfCharacterController(args);
    args[0] = zen::val_float(controller ? (f64)controller->height() : 0.0);
    return 1;
}

static int characterControllerSetHeight(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (CharacterController* controller = selfCharacterController(args))
        if (nargs >= 1)
            controller->setHeight((f32)zen::to_number(args[0]));
    return 0;
}

static int characterControllerGetStepOffset(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    CharacterController* controller = selfCharacterController(args);
    args[0] = zen::val_float(controller ? (f64)controller->stepOffset() : 0.0);
    return 1;
}

static int characterControllerSetStepOffset(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (CharacterController* controller = selfCharacterController(args))
        if (nargs >= 1)
            controller->setStepOffset((f32)zen::to_number(args[0]));
    return 0;
}

static int characterControllerGetSlopeLimit(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    CharacterController* controller = selfCharacterController(args);
    args[0] = zen::val_float(controller ? (f64)controller->slopeLimit() : 0.0);
    return 1;
}

static int characterControllerSetSlopeLimit(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (CharacterController* controller = selfCharacterController(args))
        if (nargs >= 1)
            controller->setSlopeLimit((f32)zen::to_number(args[0]));
    return 0;
}

static int characterControllerGetSkinWidth(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    CharacterController* controller = selfCharacterController(args);
    args[0] = zen::val_float(controller ? (f64)controller->skinWidth() : 0.0);
    return 1;
}

static int characterControllerSetSkinWidth(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (CharacterController* controller = selfCharacterController(args))
        if (nargs >= 1)
            controller->setSkinWidth((f32)zen::to_number(args[0]));
    return 0;
}

static int characterControllerGetGravity(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    CharacterController* controller = selfCharacterController(args);
    args[0] = zen::val_float(controller ? (f64)controller->gravity() : 0.0);
    return 1;
}

static int characterControllerSetGravity(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (CharacterController* controller = selfCharacterController(args))
        if (nargs >= 1)
            controller->setGravity((f32)zen::to_number(args[0]));
    return 0;
}

static int characterControllerGetMaxFallSpeed(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    CharacterController* controller = selfCharacterController(args);
    args[0] = zen::val_float(controller ? (f64)controller->maxFallSpeed() : 0.0);
    return 1;
}

static int characterControllerSetMaxFallSpeed(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (CharacterController* controller = selfCharacterController(args))
        if (nargs >= 1)
            controller->setMaxFallSpeed((f32)zen::to_number(args[0]));
    return 0;
}

static int characterControllerGetMaxIterations(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    CharacterController* controller = selfCharacterController(args);
    args[0] = zen::val_int(controller ? (s64)controller->maxIterations() : 0);
    return 1;
}

static int characterControllerSetMaxIterations(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (CharacterController* controller = selfCharacterController(args))
        if (nargs >= 1)
            controller->setMaxIterations((u32)zen::to_integer(args[0]));
    return 0;
}

static int characterControllerGetMoveInput(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    CharacterController* controller = selfCharacterController(args);
    args[0] = controller ? makeVec3(vm, controller->moveInput()) : zen::val_nil();
    return 1;
}

static int characterControllerSetMoveInput(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (CharacterController* controller = selfCharacterController(args))
        if (nargs >= 1 && isVec3Instance(args[0]))
            controller->setMoveInput(readVec3(args[0]));
    return 0;
}

static int characterControllerJump(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (CharacterController* controller = selfCharacterController(args))
        if (nargs >= 1)
            controller->jump((f32)zen::to_number(args[0]));
    return 0;
}

static int characterControllerTeleport(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (CharacterController* controller = selfCharacterController(args))
        if (nargs >= 1 && isVec3Instance(args[0]))
            controller->teleport(readVec3(args[0]));
    return 0;
}

static int characterControllerIsGrounded(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    CharacterController* controller = selfCharacterController(args);
    args[0] = zen::val_bool(controller && controller->isGrounded());
    return 1;
}

static int characterControllerGetGroundNormal(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    CharacterController* controller = selfCharacterController(args);
    args[0] = controller ? makeVec3(vm, controller->groundNormal()) : zen::val_nil();
    return 1;
}

static int characterControllerGetSlopeAngle(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    CharacterController* controller = selfCharacterController(args);
    args[0] = zen::val_float(controller ? (f64)controller->slopeAngle() : 0.0);
    return 1;
}

static int characterControllerGetVelocity(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    CharacterController* controller = selfCharacterController(args);
    args[0] = controller ? makeVec3(vm, controller->velocity()) : zen::val_nil();
    return 1;
}

// move()'s result is not readable back through is_grounded()/get_velocity()/
// get_ground_normal() - those only update in onUpdate() - so the whole
// MoveResult has to be handed back here instead.
static int characterControllerMove(zen::VM* vm, zen::Value* args, int nargs)
{
    CharacterController* controller = selfCharacterController(args);
    if (!controller || nargs < 1 || !isVec3Instance(args[0]))
    {
        args[0] = zen::val_nil();
        return 1;
    }
    const CharacterController::MoveResult result = controller->move(readVec3(args[0]));
    args[0] = makeMoveResult(vm, result);
    return 1;
}

static int animatorIsBound(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Animator* animator = selfAnimator(args);
    args[0] = zen::val_bool(animator && animator->bound());
    return 1;
}

// mode and blend_time are optional, the same defaults Animator::play() gives
// them in C++ (PlayMode::Loop, 0.2s).
static int animatorPlay(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    Animator* animator = selfAnimator(args);
    if (!animator || nargs < 1 || !zen::is_string(args[0]))
        return 0;
    const std::string clip(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0]));
    const PlayMode mode =
        nargs >= 2 ? static_cast<PlayMode>(zen::to_integer(args[1])) : PlayMode::Loop;
    const f32 blendTime = nargs >= 3 ? (f32)zen::to_number(args[2]) : 0.2f;
    animator->play(clip, mode, blendTime);
    return 0;
}

static int animatorGetLayerCount(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Animator* animator = selfAnimator(args);
    args[0] = zen::val_int(animator ? (s64)animator->layerCount() : 0);
    return 1;
}

// Calling animator->layer(index) here is what grows mLayers when index is
// past the current count - the handle handed back only ever stores the
// index, never the resulting reference (see selfAnimationLayer).
static int animatorGetLayer(zen::VM* vm, zen::Value* args, int nargs)
{
    Animator* animator = selfAnimator(args);
    if (!animator || nargs < 1)
    {
        args[0] = zen::val_nil();
        return 1;
    }
    const u32 index = (u32)zen::to_integer(args[0]);
    animator->layer(index);
    args[0] = makeAnimationLayerHandle(vm, animator->owner(), index);
    return 1;
}

static int animatorGetBoneCount(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Animator* animator = selfAnimator(args);
    const Skeleton* skeleton = animator ? animator->skeleton() : nullptr;
    args[0] = zen::val_int(skeleton ? (s64)skeleton->boneCount() : 0);
    return 1;
}

static int animatorFindBone(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    Animator* animator = selfAnimator(args);
    const Skeleton* skeleton = animator ? animator->skeleton() : nullptr;
    if (!skeleton || nargs < 1 || !zen::is_string(args[0]))
    {
        args[0] = zen::val_int(-1);
        return 1;
    }
    const std::string name(zen::safe_string_chars(args[0]), (usize)zen::safe_string_len(args[0]));
    args[0] = zen::val_int((s64)skeleton->findBone(name.c_str()));
    return 1;
}

static int animatorGetBonePosition(zen::VM* vm, zen::Value* args, int nargs)
{
    Animator* animator = selfAnimator(args);
    glm::vec3 position;
    if (!animator || nargs < 1 ||
        !animator->boneGlobalPosition((s32)zen::to_integer(args[0]), position))
    {
        args[0] = zen::val_nil();
        return 1;
    }
    args[0] = makeVec3(vm, position);
    return 1;
}

static int animatorGetPoseEditMode(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Animator* animator = selfAnimator(args);
    args[0] = zen::val_bool(animator && animator->poseEditMode());
    return 1;
}

static int animatorSetPoseEditMode(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (Animator* animator = selfAnimator(args))
        if (nargs >= 1)
            animator->setPoseEditMode(zen::is_truthy(args[0]));
    return 0;
}

static int animatorGetIKChainCount(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    Animator* animator = selfAnimator(args);
    args[0] = zen::val_int(animator ? (s64)animator->ikChainCount() : 0);
    return 1;
}

static int animatorClearIKChains(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    if (Animator* animator = selfAnimator(args))
        animator->clearIKChains();
    return 0;
}

// ------------------------------------------------------------- BoxCollider

static int boxColliderGetCenter(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    BoxCollider* collider = selfBoxCollider(args);
    args[0] = makeVec3(vm, collider ? collider->center() : glm::vec3(0.0f));
    return 1;
}

static int boxColliderSetCenter(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (BoxCollider* collider = selfBoxCollider(args))
        if (nargs >= 1)
            collider->setCenter(readVec3(args[0]));
    return 0;
}

static int boxColliderGetSize(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    BoxCollider* collider = selfBoxCollider(args);
    args[0] = makeVec3(vm, collider ? collider->size() : glm::vec3(0.0f));
    return 1;
}

static int boxColliderSetSize(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (BoxCollider* collider = selfBoxCollider(args))
        if (nargs >= 1)
            collider->setSize(readVec3(args[0]));
    return 0;
}

// ---------------------------------------------------------- SphereCollider

static int sphereColliderGetCenter(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    SphereCollider* collider = selfSphereCollider(args);
    args[0] = makeVec3(vm, collider ? collider->center() : glm::vec3(0.0f));
    return 1;
}

static int sphereColliderSetCenter(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (SphereCollider* collider = selfSphereCollider(args))
        if (nargs >= 1)
            collider->setCenter(readVec3(args[0]));
    return 0;
}

static int sphereColliderGetRadius(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    SphereCollider* collider = selfSphereCollider(args);
    args[0] = zen::val_float(collider ? (f64)collider->radius() : 0.0);
    return 1;
}

static int sphereColliderSetRadius(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (SphereCollider* collider = selfSphereCollider(args))
        if (nargs >= 1)
            collider->setRadius((f32)zen::to_number(args[0]));
    return 0;
}

// --------------------------------------------------------- CapsuleCollider

static int capsuleColliderGetCenter(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    CapsuleCollider* collider = selfCapsuleCollider(args);
    args[0] = makeVec3(vm, collider ? collider->center() : glm::vec3(0.0f));
    return 1;
}

static int capsuleColliderSetCenter(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (CapsuleCollider* collider = selfCapsuleCollider(args))
        if (nargs >= 1)
            collider->setCenter(readVec3(args[0]));
    return 0;
}

static int capsuleColliderGetRadius(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    CapsuleCollider* collider = selfCapsuleCollider(args);
    args[0] = zen::val_float(collider ? (f64)collider->radius() : 0.0);
    return 1;
}

static int capsuleColliderSetRadius(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (CapsuleCollider* collider = selfCapsuleCollider(args))
        if (nargs >= 1)
            collider->setRadius((f32)zen::to_number(args[0]));
    return 0;
}

static int capsuleColliderGetHeight(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    CapsuleCollider* collider = selfCapsuleCollider(args);
    args[0] = zen::val_float(collider ? (f64)collider->height() : 0.0);
    return 1;
}

static int capsuleColliderSetHeight(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (CapsuleCollider* collider = selfCapsuleCollider(args))
        if (nargs >= 1)
            collider->setHeight((f32)zen::to_number(args[0]));
    return 0;
}

static int capsuleColliderGetDirection(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    CapsuleCollider* collider = selfCapsuleCollider(args);
    args[0] = zen::val_int(collider ? (s64)static_cast<u8>(collider->direction()) : 0);
    return 1;
}

static int capsuleColliderSetDirection(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (CapsuleCollider* collider = selfCapsuleCollider(args))
        if (nargs >= 1)
            collider->setDirection(
                static_cast<CapsuleColliderDirection>(zen::to_integer(args[0])));
    return 0;
}

// ----------------------------------------------------------- PlaneCollider

static int planeColliderGetCenter(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    PlaneCollider* collider = selfPlaneCollider(args);
    args[0] = makeVec3(vm, collider ? collider->center() : glm::vec3(0.0f));
    return 1;
}

static int planeColliderSetCenter(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (PlaneCollider* collider = selfPlaneCollider(args))
        if (nargs >= 1)
            collider->setCenter(readVec3(args[0]));
    return 0;
}

static int planeColliderGetNormal(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    PlaneCollider* collider = selfPlaneCollider(args);
    args[0] = makeVec3(vm, collider ? collider->normal() : glm::vec3(0.0f, 1.0f, 0.0f));
    return 1;
}

static int planeColliderSetNormal(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (PlaneCollider* collider = selfPlaneCollider(args))
        if (nargs >= 1)
            collider->setNormal(readVec3(args[0]));
    return 0;
}

// ------------------------------------------------------------ MeshCollider

static int meshColliderGetConvex(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    MeshCollider* collider = selfMeshCollider(args);
    args[0] = zen::val_bool(collider && collider->convex());
    return 1;
}

static int meshColliderSetConvex(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    if (MeshCollider* collider = selfMeshCollider(args))
        if (nargs >= 1)
            collider->setConvex(zen::is_truthy(args[0]));
    return 0;
}

static int meshColliderRebuild(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    MeshCollider* collider = selfMeshCollider(args);
    args[0] = zen::val_bool(collider && collider->rebuild());
    return 1;
}

void SceneScriptBindings::registerComponentClasses(ScriptCache& cache)
{
    zen::VM& vm = cache.vm();

    auto camera = vm.def_class("Camera");
    camera.parent("Component");
    camera.method("get_field_of_view", cameraGetFieldOfView, 0);
    camera.method("set_perspective", cameraSetPerspective, 4);
    camera.method("get_orthographic_size", cameraGetOrthographicSize, 0);
    camera.method("set_orthographic", cameraSetOrthographic, 4);
    camera.method("get_aspect", cameraGetAspect, 0);
    camera.method("set_aspect", cameraSetAspect, 1);
    camera.method("get_near_plane", cameraGetNearPlane, 0);
    camera.method("get_far_plane", cameraGetFarPlane, 0);
    camera.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::Camera, camera.end());

    auto light = vm.def_class("Light");
    light.parent("Component");
    light.method("get_color", lightGetColor, 0);
    light.method("set_color", lightSetColor, 1);
    light.method("get_intensity", lightGetIntensity, 0);
    light.method("set_intensity", lightSetIntensity, 1);
    light.method("get_casts_shadows", lightGetCastsShadows, 0);
    light.method("set_cast_shadows", lightSetCastShadows, 1);
    light.method("get_volumetric", lightGetVolumetric, 0);
    light.method("set_volumetric", lightSetVolumetric, 1);
    light.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::Light, light.end());

    auto meshRenderer = vm.def_class("MeshRenderer");
    meshRenderer.parent("Component");
    meshRenderer.method("get_visible_in_reflections", meshRendererGetVisibleInReflections, 0);
    meshRenderer.method("set_visible_in_reflections", meshRendererSetVisibleInReflections, 1);
    meshRenderer.method("is_submesh_visible", meshRendererIsSubmeshVisible, 1);
    meshRenderer.method("set_submesh_visible", meshRendererSetSubmeshVisible, 2);
    meshRenderer.method("get_submesh_count", meshRendererGetSubmeshCount, 0);
    meshRenderer.method("get_hidden_submesh_count", meshRendererGetHiddenSubmeshCount, 0);
    meshRenderer.method("get_material_override_count", meshRendererGetMaterialOverrideCount, 0);
    meshRenderer.method("clear_material_overrides", meshRendererClearMaterialOverrides, 0);
    meshRenderer.method("get_material", meshRendererGetMaterial, 1);
    meshRenderer.method("find_material", meshRendererFindMaterial, 1);
    meshRenderer.method("has_mesh", meshRendererHasMesh, 0);
    meshRenderer.method("set_box", meshRendererSetBox, 3);
    meshRenderer.method("set_sphere", meshRendererSetSphere, 1);
    meshRenderer.method("set_plane", meshRendererSetPlane, 2);
    meshRenderer.method("set_cylinder", meshRendererSetCylinder, 2);
    meshRenderer.method("set_cone", meshRendererSetCone, 2);
    meshRenderer.method("set_capsule", meshRendererSetCapsule, 2);
    meshRenderer.method("set_torus", meshRendererSetTorus, 2);
    meshRenderer.method("set_mesh_file", meshRendererSetMeshFile, 1);
    meshRenderer.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::MeshRenderer, meshRenderer.end());

    auto characterController = vm.def_class("CharacterController");
    characterController.parent("Component");
    characterController.method("get_radius", characterControllerGetRadius, 0);
    characterController.method("set_radius", characterControllerSetRadius, 1);
    characterController.method("get_height", characterControllerGetHeight, 0);
    characterController.method("set_height", characterControllerSetHeight, 1);
    characterController.method("get_step_offset", characterControllerGetStepOffset, 0);
    characterController.method("set_step_offset", characterControllerSetStepOffset, 1);
    characterController.method("get_slope_limit", characterControllerGetSlopeLimit, 0);
    characterController.method("set_slope_limit", characterControllerSetSlopeLimit, 1);
    characterController.method("get_skin_width", characterControllerGetSkinWidth, 0);
    characterController.method("set_skin_width", characterControllerSetSkinWidth, 1);
    characterController.method("get_gravity", characterControllerGetGravity, 0);
    characterController.method("set_gravity", characterControllerSetGravity, 1);
    characterController.method("get_max_fall_speed", characterControllerGetMaxFallSpeed, 0);
    characterController.method("set_max_fall_speed", characterControllerSetMaxFallSpeed, 1);
    characterController.method("get_max_iterations", characterControllerGetMaxIterations, 0);
    characterController.method("set_max_iterations", characterControllerSetMaxIterations, 1);
    characterController.method("get_move_input", characterControllerGetMoveInput, 0);
    characterController.method("set_move_input", characterControllerSetMoveInput, 1);
    characterController.method("jump", characterControllerJump, 1);
    characterController.method("teleport", characterControllerTeleport, 1);
    characterController.method("is_grounded", characterControllerIsGrounded, 0);
    characterController.method("get_ground_normal", characterControllerGetGroundNormal, 0);
    characterController.method("get_slope_angle", characterControllerGetSlopeAngle, 0);
    characterController.method("get_velocity", characterControllerGetVelocity, 0);
    characterController.method("move", characterControllerMove, 1);
    characterController.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::CharacterController, characterController.end());

    // IK only exposes counting/clearing here: addIKChain()/ikChain() hand
    // back an IKChain& a caller mutates in place (moving a foot target every
    // frame), which needs its own script-facing class - not yet ported.
    auto animator = vm.def_class("Animator");
    animator.parent("Component");
    animator.method("is_bound", animatorIsBound, 0);
    animator.method("play", animatorPlay, 3);
    animator.method("get_layer_count", animatorGetLayerCount, 0);
    animator.method("get_layer", animatorGetLayer, 1);
    animator.method("get_bone_count", animatorGetBoneCount, 0);
    animator.method("find_bone", animatorFindBone, 1);
    animator.method("get_bone_position", animatorGetBonePosition, 1);
    animator.method("get_pose_edit_mode", animatorGetPoseEditMode, 0);
    animator.method("set_pose_edit_mode", animatorSetPoseEditMode, 1);
    animator.method("get_ik_chain_count", animatorGetIKChainCount, 0);
    animator.method("clear_ik_chains", animatorClearIKChains, 0);
    animator.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::Animator, animator.end());

    auto rigidBody = vm.def_class("RigidBody");
    rigidBody.parent("Component");
    rigidBody.method("get_velocity", rigidBodyGetVelocity, 0);
    rigidBody.method("set_velocity", rigidBodySetVelocity, 1);
    rigidBody.method("get_angular_velocity", rigidBodyGetAngularVelocity, 0);
    rigidBody.method("set_angular_velocity", rigidBodySetAngularVelocity, 1);
    rigidBody.method("get_mass", rigidBodyGetMass, 0);
    rigidBody.method("set_mass", rigidBodySetMass, 1);
    rigidBody.method("add_force", rigidBodyAddForce, 1);
    rigidBody.method("add_force_at_point", rigidBodyAddForceAtPoint, 2);
    rigidBody.method("add_torque", rigidBodyAddTorque, 1);
    rigidBody.method("apply_impulse_at_point", rigidBodyApplyImpulseAtPoint, 2);
    rigidBody.method("is_awake", rigidBodyIsAwake, 0);
    rigidBody.method("wake", rigidBodyWake, 0);
    rigidBody.method("is_dynamic", rigidBodyIsDynamic, 0);
    rigidBody.method("set_box", rigidBodySetBox, 1);
    rigidBody.method("set_sphere", rigidBodySetSphere, 1);
    rigidBody.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::RigidBody, rigidBody.end());

    auto boxCollider = vm.def_class("BoxCollider");
    boxCollider.parent("Component");
    boxCollider.method("get_center", boxColliderGetCenter, 0);
    boxCollider.method("set_center", boxColliderSetCenter, 1);
    boxCollider.method("get_size", boxColliderGetSize, 0);
    boxCollider.method("set_size", boxColliderSetSize, 1);
    boxCollider.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::BoxCollider, boxCollider.end());

    auto sphereCollider = vm.def_class("SphereCollider");
    sphereCollider.parent("Component");
    sphereCollider.method("get_center", sphereColliderGetCenter, 0);
    sphereCollider.method("set_center", sphereColliderSetCenter, 1);
    sphereCollider.method("get_radius", sphereColliderGetRadius, 0);
    sphereCollider.method("set_radius", sphereColliderSetRadius, 1);
    sphereCollider.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::SphereCollider, sphereCollider.end());

    auto capsuleCollider = vm.def_class("CapsuleCollider");
    capsuleCollider.parent("Component");
    capsuleCollider.method("get_center", capsuleColliderGetCenter, 0);
    capsuleCollider.method("set_center", capsuleColliderSetCenter, 1);
    capsuleCollider.method("get_radius", capsuleColliderGetRadius, 0);
    capsuleCollider.method("set_radius", capsuleColliderSetRadius, 1);
    capsuleCollider.method("get_height", capsuleColliderGetHeight, 0);
    capsuleCollider.method("set_height", capsuleColliderSetHeight, 1);
    capsuleCollider.method("get_direction", capsuleColliderGetDirection, 0);
    capsuleCollider.method("set_direction", capsuleColliderSetDirection, 1);
    capsuleCollider.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::CapsuleCollider, capsuleCollider.end());

    auto planeCollider = vm.def_class("PlaneCollider");
    planeCollider.parent("Component");
    planeCollider.method("get_center", planeColliderGetCenter, 0);
    planeCollider.method("set_center", planeColliderSetCenter, 1);
    planeCollider.method("get_normal", planeColliderGetNormal, 0);
    planeCollider.method("set_normal", planeColliderSetNormal, 1);
    planeCollider.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::PlaneCollider, planeCollider.end());

    auto meshCollider = vm.def_class("MeshCollider");
    meshCollider.parent("Component");
    meshCollider.method("get_convex", meshColliderGetConvex, 0);
    meshCollider.method("set_convex", meshColliderSetConvex, 1);
    meshCollider.method("rebuild", meshColliderRebuild, 0);
    meshCollider.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::MeshCollider, meshCollider.end());

    auto joint = vm.def_class("Joint");
    joint.parent("Component");
    joint.method("get_kind", jointGetKind, 0);
    joint.method("get_position", jointGetPosition, 0);
    joint.method("set_servo", jointSetServo, 3);
    joint.method("set_motor", jointSetMotor, 2);
    joint.method("set_limits", jointSetLimits, 2);
    joint.method("is_enabled", jointIsEnabled, 0);
    joint.method("set_enabled", jointSetEnabled, 1);
    joint.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::Joint, joint.end());

    auto agent = vm.def_class("Agent");
    agent.parent("Component");
    agent.method("set_goal", agentSetGoal, 1);
    agent.method("get_goal", agentGetGoal, 0);
    agent.method("set_goal_xyz", agentSetGoalXyz, 3);
    agent.method("get_goal_xyz", agentGetGoalXyz, 0);
    agent.method("goal_reached", agentGoalReached, 0);
    agent.method("get_goal_radius", agentGetGoalRadius, 0);
    agent.method("set_goal_radius", agentSetGoalRadius, 1);
    agent.method("get_max_speed", agentGetMaxSpeed, 0);
    agent.method("set_max_speed", agentSetMaxSpeed, 1);
    agent.method("get_desired_speed", agentGetDesiredSpeed, 0);
    agent.method("set_desired_speed", agentSetDesiredSpeed, 1);
    agent.method("get_radius", agentGetRadius, 0);
    agent.method("set_radius", agentSetRadius, 1);
    agent.method("get_sense_range", agentGetSenseRange, 0);
    agent.method("set_sense_range", agentSetSenseRange, 1);
    agent.method("get_friend_mask", agentGetFriendMask, 0);
    agent.method("set_friend_mask", agentSetFriendMask, 1);
    agent.method("get_enemy_mask", agentGetEnemyMask, 0);
    agent.method("get_type", agentGetType, 0);
    agent.method("set_type", agentSetType, 1);
    agent.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::Agent, agent.end());

    auto audioPlayer = vm.def_class("AudioPlayer");
    audioPlayer.parent("Component");
    audioPlayer.method("play", audioPlayerPlay, 0);
    audioPlayer.method("stop", audioPlayerStop, 0);
    audioPlayer.method("pause", audioPlayerPause, 0);
    audioPlayer.method("resume", audioPlayerResume, 0);
    audioPlayer.method("is_playing", audioPlayerIsPlaying, 0);
    audioPlayer.method("get_volume", audioPlayerGetVolume, 0);
    audioPlayer.method("set_volume", audioPlayerSetVolume, 1);
    audioPlayer.method("get_pitch", audioPlayerGetPitch, 0);
    audioPlayer.method("set_pitch", audioPlayerSetPitch, 1);
    audioPlayer.method("get_pan", audioPlayerGetPan, 0);
    audioPlayer.method("set_pan", audioPlayerSetPan, 1);
    audioPlayer.method("get_loop", audioPlayerGetLoop, 0);
    audioPlayer.method("set_loop", audioPlayerSetLoop, 1);
    audioPlayer.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::AudioPlayer, audioPlayer.end());

    auto particleEffect = vm.def_class("ParticleEffect");
    particleEffect.parent("Component");
    particleEffect.method("play", particleEffectPlay, 0);
    particleEffect.method("stop", particleEffectStop, 0);
    particleEffect.method("is_playing", particleEffectIsPlaying, 0);
    particleEffect.method("is_finished", particleEffectIsFinished, 0);
    particleEffect.method("get_use_owner_direction", particleEffectGetUseOwnerDirection, 0);
    particleEffect.method("set_use_owner_direction", particleEffectSetUseOwnerDirection, 1);
    particleEffect.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::ParticleEffect, particleEffect.end());

    auto beam = vm.def_class("Beam");
    beam.parent("Component");
    beam.method("set_points", beamSetPoints, 2);
    beam.method("get_start", beamGetStart, 0);
    beam.method("get_end", beamGetEnd, 0);
    beam.method("get_width", beamGetWidth, 0);
    beam.method("set_width", beamSetWidth, 1);
    beam.method("get_segment_length", beamGetSegmentLength, 0);
    beam.method("set_segment_length", beamSetSegmentLength, 1);
    beam.method("get_travel_time", beamGetTravelTime, 0);
    beam.method("set_travel_time", beamSetTravelTime, 1);
    beam.method("set_color", beamSetColor, 2);
    beam.method("get_color_head", beamGetColorHead, 0);
    beam.method("get_color_tail", beamGetColorTail, 0);
    beam.method("fire", beamFire, 0);
    beam.method("is_firing", beamIsFiring, 0);
    beam.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::Beam, beam.end());

    auto billboard = vm.def_class("Billboard");
    billboard.parent("Component");
    billboard.method("set_size", billboardSetSize, 2);
    billboard.method("get_size", billboardGetSize, 0);
    billboard.method("set_color", billboardSetColor, 1);
    billboard.method("get_color", billboardGetColor, 0);
    billboard.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::Billboard, billboard.end());

    auto ragdoll = vm.def_class("Ragdoll");
    ragdoll.parent("Component");
    ragdoll.method("activate", ragdollActivate, 0);
    ragdoll.method("deactivate", ragdollDeactivate, 0);
    ragdoll.method("is_active", ragdollIsActive, 0);
    ragdoll.method("is_valid", ragdollIsValid, 0);
    ragdoll.method("get_collision_mask", ragdollGetCollisionMask, 0);
    ragdoll.method("set_collision_mask", ragdollSetCollisionMask, 1);
    ragdoll.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::Ragdoll, ragdoll.end());

    auto softBody = vm.def_class("SoftBody");
    softBody.parent("Component");
    softBody.method("set_wind", softBodySetWind, 1);
    softBody.method("get_wind", softBodyGetWind, 0);
    softBody.method("set_total_mass", softBodySetTotalMass, 1);
    softBody.method("rebuild", softBodyRebuild, 0);
    softBody.method("reset", softBodyReset, 0);
    softBody.method("get_particle_count", softBodyGetParticleCount, 0);
    softBody.method("set_pinned", softBodySetPinned, 2);
    softBody.method("get_particle_position", softBodyGetParticlePosition, 1);
    softBody.method("set_two_way_coupling", softBodySetTwoWayCoupling, 1);
    softBody.method("get_two_way_coupling", softBodyGetTwoWayCoupling, 0);
    softBody.method("set_pressure", softBodySetPressure, 1);
    softBody.method("get_pressure", softBodyGetPressure, 0);
    softBody.method("has_volume_constraint", softBodyGetHasVolumeConstraint, 0);
    softBody.method("get_current_volume", softBodyGetCurrentVolume, 0);
    softBody.method("set_pin_mode", softBodySetPinMode, 1);
    softBody.method("set_left_anchor", softBodySetLeftAnchor, 1);
    softBody.method("set_right_anchor", softBodySetRightAnchor, 1);
    softBody.method("get_left_anchor", softBodyGetLeftAnchor, 0);
    softBody.method("get_right_anchor", softBodyGetRightAnchor, 0);
    softBody.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::SoftBody, softBody.end());

    auto grass = vm.def_class("Grass");
    grass.parent("Component");
    grass.method("add_influencer", grassAddInfluencer, 3);
    grass.method("add_influencer_xyz", grassAddInfluencerXyz, 5);
    grass.method("clear_influencers", grassClearInfluencers, 0);
    grass.method("get_influencer_count", grassGetInfluencerCount, 0);
    grass.method("set_wind", grassSetWind, 1);
    grass.method("get_wind", grassGetWind, 0);
    grass.method("set_height", grassSetHeight, 1);
    grass.method("get_height", grassGetHeight, 0);
    grass.method("set_stiffness", grassSetStiffness, 1);
    grass.method("get_stiffness", grassGetStiffness, 0);
    grass.method("set_drag", grassSetDrag, 1);
    grass.method("get_drag", grassGetDrag, 0);
    grass.method("get_count", grassGetCount, 0);
    grass.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::Grass, grass.end());

    auto vehicle = vm.def_class("Vehicle");
    vehicle.parent("Component");
    vehicle.method("set_throttle", vehicleSetThrottle, 1);
    vehicle.method("set_brake", vehicleSetBrake, 1);
    vehicle.method("set_steer", vehicleSetSteer, 1);
    vehicle.method("get_speed_kmh", vehicleGetSpeedKmh, 0);
    vehicle.method("is_valid", vehicleIsValid, 0);
    vehicle.method("reset_suspension", vehicleResetSuspension, 0);
    vehicle.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::Vehicle, vehicle.end());

    auto motorcycle = vm.def_class("Motorcycle");
    motorcycle.parent("Component");
    motorcycle.method("set_throttle", motorcycleSetThrottle, 1);
    motorcycle.method("set_brake", motorcycleSetBrake, 1);
    motorcycle.method("set_steer", motorcycleSetSteer, 1);
    motorcycle.method("get_speed_kmh", motorcycleGetSpeedKmh, 0);
    motorcycle.method("get_current_lean_angle", motorcycleGetCurrentLeanAngle, 0);
    motorcycle.method("is_valid", motorcycleIsValid, 0);
    motorcycle.method("reset_suspension", motorcycleResetSuspension, 0);
    motorcycle.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::Motorcycle, motorcycle.end());

    auto fracture = vm.def_class("Fracture");
    fracture.parent("Component");
    fracture.method("bake", fractureBake, 0);
    fracture.method("break", fractureBreak, 0);
    fracture.method("break_at", fractureBreakAt, 2);
    fracture.method("is_baked", fractureIsBaked, 0);
    fracture.method("is_broken", fractureIsBroken, 0);
    fracture.method("get_shard_count", fractureGetShardCount, 0);
    fracture.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::Fracture, fracture.end());

    auto morphRenderer = vm.def_class("MorphRenderer");
    morphRenderer.parent("Component");
    morphRenderer.method("play", morphRendererPlay, 2);
    morphRenderer.method("seek", morphRendererSeek, 1);
    morphRenderer.method("get_current_clip", morphRendererGetCurrentClip, 0);
    morphRenderer.method("get_time", morphRendererGetTime, 0);
    morphRenderer.method("set_animation_enabled", morphRendererSetAnimationEnabled, 1);
    morphRenderer.method("get_animation_enabled", morphRendererGetAnimationEnabled, 0);
    morphRenderer.method("has_clip", morphRendererHasClip, 1);
    morphRenderer.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::MorphRenderer, morphRenderer.end());

    auto road = vm.def_class("Road");
    road.parent("Component");
    road.method("add_point", roadAddPoint, 2);
    road.method("insert_point", roadInsertPoint, 3);
    road.method("remove_point", roadRemovePoint, 1);
    road.method("clear_points", roadClearPoints, 0);
    road.method("get_point_count", roadGetPointCount, 0);
    road.method("set_point_width", roadSetPointWidth, 2);
    road.method("get_point_width", roadGetPointWidth, 1);
    road.method("set_terrain", roadSetTerrain, 1);
    road.method("set_subdivisions", roadSetSubdivisions, 1);
    road.method("get_subdivisions", roadGetSubdivisions, 0);
    road.method("set_texture_repeat", roadSetTextureRepeat, 1);
    road.method("get_texture_repeat", roadGetTextureRepeat, 0);
    road.method("set_surface_offset", roadSetSurfaceOffset, 1);
    road.method("get_surface_offset", roadGetSurfaceOffset, 0);
    road.method("set_conform_terrain", roadSetConformTerrain, 1);
    road.method("get_conform_terrain", roadGetConformTerrain, 0);
    road.method("rebuild", roadRebuild, 0);
    road.method("is_valid", roadIsValid, 0);
    road.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::Road, road.end());

    auto navMeshSurface = vm.def_class("NavMeshSurface");
    navMeshSurface.parent("Component");
    navMeshSurface.method("is_built", navMeshSurfaceIsBuilt, 0);
    navMeshSurface.method("build", navMeshSurfaceBuild, 0);
    navMeshSurface.method("nearest_point", navMeshSurfaceNearestPoint, 1);
    navMeshSurface.method("nearest_point_xyz", navMeshSurfaceNearestPointXyz, 3);
    navMeshSurface.method("is_reachable", navMeshSurfaceIsReachable, 2);
    navMeshSurface.method("is_reachable_xyz", navMeshSurfaceIsReachableXyz, 6);
    navMeshSurface.method("path_length", navMeshSurfacePathLength, 2);
    navMeshSurface.method("find_path", navMeshSurfaceFindPath, 2);
    navMeshSurface.method("find_path_xyz", navMeshSurfaceFindPathXyz, 6);
    navMeshSurface.method("path_point_count", navMeshSurfacePathPointCount, 1);
    navMeshSurface.method("path_point", navMeshSurfacePathPoint, 2);
    navMeshSurface.method("path_release", navMeshSurfacePathRelease, 1);
    navMeshSurface.method("random_point", navMeshSurfaceRandomPoint, 2);
    navMeshSurface.method("random_point_xyz", navMeshSurfaceRandomPointXyz, 4);
    navMeshSurface.persistent(true).constructable(false);
    cache.setComponentClass(ComponentType::NavMeshSurface, navMeshSurface.end());
}

static const zen::NativeLib kSceneScriptLib = {
    "radion_scene",
    nullptr,
    0,
    nullptr,
    0,
    sceneScriptBindingsInit,
};

const zen::NativeLib& SceneScriptBindings::library()
{
    return kSceneScriptLib;
}

// Mirrors OP_SETFIELD's instance branch in vm_dispatch.cpp: search this
// instance's own fields first, then the class's known field names, and
// grow both the class's field_names and this instance's fields array by one
// the first time a name is seen. There is no public "set a script instance
// field from C++" call in the VM, so this is the smallest faithful copy of
// what the bytecode itself does for "self.owner = ...".
static void setInstanceFieldUnpaused(zen::VM* vm, zen::Value instance, const char* name,
                                     zen::Value value)
{
    zen::ObjInstance* inst = zen::as_instance(instance);
    zen::ObjClass* klass = inst->klass;
    zen::ObjString* key = vm->make_string(name);

    for (int32_t i = 0; i < inst->num_fields; ++i)
    {
        if (klass->field_names[i] == key)
        {
            inst->fields[i] = value;
            return;
        }
    }

    int32_t classIndex = -1;
    for (int32_t i = 0; i < klass->num_fields; ++i)
    {
        if (klass->field_names[i] == key)
        {
            classIndex = i;
            break;
        }
    }
    if (classIndex < 0)
    {
        // num_fields is bumped only once field_names has actually been grown
        // to match and the new slot holds a real pointer: the GC's own class
        // marking walks field_names[0, num_fields) (memory.cpp's OBJ_CLASS
        // case), and zen_realloc() may call gc_collect() before it resizes
        // anything (memory.cpp's threshold check runs first) - bumping the
        // count first left a window where that walk read one slot past the
        // still-old, smaller array.
        classIndex = klass->num_fields;
        klass->field_names = (zen::ObjString**)zen::zen_realloc(
            &vm->get_gc(), klass->field_names, sizeof(zen::ObjString*) * classIndex,
            sizeof(zen::ObjString*) * (classIndex + 1));
        klass->field_names[classIndex] = key;
        klass->num_fields = classIndex + 1;
    }

    const int32_t oldCount = inst->num_fields;
    const int32_t newCount = classIndex + 1;
    inst->fields = (zen::Value*)zen::zen_realloc(&vm->get_gc(), inst->fields,
                                                 sizeof(zen::Value) * oldCount,
                                                 sizeof(zen::Value) * newCount);
    for (int32_t i = oldCount; i < newCount; ++i)
        inst->fields[i] = zen::val_nil();
    inst->fields[classIndex] = value;
    inst->num_fields = newCount;
}

// The GC stays off for the whole of the above. Two things in there are
// unreachable from any root while it runs: the interned key returned by
// make_string(), until it is stored into field_names, and `value` itself,
// until it is stored into the instance. Both zen_realloc() calls can collect
// before they resize (memory.cpp checks the threshold first), and a
// collection there frees the unmarked key - gc_rebuild_intern_table() keeps
// only marked strings - leaving the class holding a dangling field name that
// no later lookup matches, which surfaces as "self.node is nil" long
// afterwards, on whichever script happens to be compiled next.
// new_instance() pauses across its own field allocation for the same reason.
static void setInstanceField(zen::VM* vm, zen::Value instance, const char* name, zen::Value value)
{
    zen::gc_pause(&vm->get_gc());
    setInstanceFieldUnpaused(vm, instance, name, value);
    zen::gc_resume(&vm->get_gc());
}

void SceneScriptBindings::bindOwner(zen::VM& vm, zen::Value instance, GameObject* owner)
{
    if (!owner || !zen::is_instance(instance))
        return;

    zen::ObjClass* sceneClass = findClass(&vm, "Scene");
    if (!sceneClass)
        return;

    // `node` is the public behaviour API, matching Kinetix2D. `owner` is
    // retained as an alias for existing Radion scripts, and both fields point
    // at the same lightweight wrapper rather than allocating two every
    // script instance.
    const zen::Value nodeValue = makeGameObjectValue(&vm, owner->scene(), owner);
    setInstanceField(&vm, instance, "node", nodeValue);
    setInstanceField(&vm, instance, "owner", nodeValue);

    const zen::Value sceneValue = vm.make_instance(sceneClass);
    zen::as_instance(sceneValue)->native_data = owner->scene();
    setInstanceField(&vm, instance, "scene", sceneValue);
}

zen::Value SceneScriptBindings::wrapGameObject(zen::VM& vm, GameObject* object)
{
    return makeGameObjectValue(&vm, object ? object->scene() : nullptr, object);
}

} // namespace Radion
