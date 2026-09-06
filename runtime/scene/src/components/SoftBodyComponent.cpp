#include "PCH.h"

#include "SoftBodyComponent.h"

#include "AssetManager.h"
#include "GameObject.h"
#include "MeshRenderer.h"
#include "Scene.h"

#include <cmath>
#include <limits>

namespace Radion
{

SoftBody::SoftBody() : Component(Type, ComponentEventUpdate | ComponentEventLateUpdate)
{
}

SoftBody::~SoftBody()
{
    // Only what this component itself owns - no owner()->getComponent<...>()
    // here, matching Ragdoll::~Ragdoll(): the component list is being torn
    // down component by component during GameObject destruction, and the
    // MeshRenderer this would otherwise restore mesh() on may already be
    // gone. onDisable()/onDestroy() still restore it, since the owner and
    // its other components are intact whenever those run.
    releaseDynamicMesh();
}

void SoftBody::releaseDynamicMesh()
{
    if (mDynamicMesh.valid())
        Assets().destroyMesh(mDynamicMesh);
    mDynamicMesh = MeshHandle();
}

void SoftBody::restoreOriginalMesh()
{
    if (MeshRenderer* renderer = owner() ? owner()->getComponent<MeshRenderer>() : nullptr)
        if (mOriginalMesh.valid() && renderer->mesh() != mOriginalMesh)
            setRendererMesh(*renderer, mOriginalMesh);
}

void SoftBody::setRendererMesh(MeshRenderer& renderer, MeshHandle mesh)
{
    const u32 overrideCount = renderer.materialOverrideCount();
    std::vector<Material> overrides;
    overrides.reserve(overrideCount);
    for (u32 slot = 0; slot < overrideCount; ++slot)
        overrides.push_back(renderer.materialOverrides()[slot]);

    renderer.setMesh(mesh);
    for (u32 slot = 0; slot < overrides.size(); ++slot)
        renderer.setMaterialOverride(slot, overrides[slot]);
}

u32 SoftBody::particleCount() const
{
    return mSoftBody.particleCount();
}

u32 SoftBody::constraintCount() const
{
    return mSoftBody.constraintCount();
}

u32 SoftBody::pinnedCount() const
{
    u32 count = 0;
    for (u32 i = 0; i < mSoftBody.particleCount(); ++i)
        if (mSoftBody.pinned(i))
            ++count;
    return count;
}

glm::vec3 SoftBody::particlePosition(u32 index) const
{
    return index < mSoftBody.particleCount() ? mSoftBody.particle(index).position : glm::vec3(0.0f);
}

void SoftBody::setPinned(u32 index, bool pinned)
{
    mSoftBody.setPinned(index, pinned);
}

void SoftBody::setTotalMass(f32 totalMass)
{
    mTotalMass = glm::max(totalMass, 0.001f);
    mSoftBody.setTotalMass(mTotalMass);
}

void SoftBody::setStructuralCompliance(f32 compliance)
{
    mStructuralCompliance = glm::max(compliance, 0.0f);
}

void SoftBody::setBendCompliance(f32 compliance)
{
    mBendCompliance = compliance;
}

void SoftBody::setBendType(Physics::SoftBody::BendType type)
{
    mBendType = type;
}

void SoftBody::setDamping(f32 damping)
{
    mDamping = damping;
    mSoftBody.setDamping(damping);
}

void SoftBody::setMaxLinearVelocity(f32 velocity)
{
    mMaxLinearVelocity = glm::max(velocity, 0.0f);
    mSoftBody.setMaxLinearVelocity(mMaxLinearVelocity);
}

void SoftBody::setCollisionMargin(f32 margin)
{
    mCollisionMargin = glm::max(margin, 0.0f);
    mSoftBody.setCollisionMargin(mCollisionMargin);
}

void SoftBody::setGravity(const glm::vec3& gravity)
{
    mGravity = gravity;
    mSoftBody.setGravity(gravity);
}

void SoftBody::setSubsteps(u32 substeps)
{
    mSubsteps = glm::max(substeps, 1u);
}

void SoftBody::setUseLongRangeAttachments(bool use)
{
    mUseLongRangeAttachments = use;
}

void SoftBody::setLraMultiplier(f32 multiplier)
{
    mLraMultiplier = glm::max(multiplier, 1.0f);
}

void SoftBody::setWind(const glm::vec3& wind)
{
    mWind = wind;
    mSoftBody.setWind(wind);
}

void SoftBody::setCollideWithWorld(bool collide)
{
    mCollideWithWorld = collide;
}

void SoftBody::setTwoWayCoupling(bool enabled)
{
    mTwoWayCoupling = enabled;
    mSoftBody.setTwoWayCoupling(enabled);
}

void SoftBody::setUseVolumeConstraint(bool use)
{
    mUseVolumeConstraint = use;
}

bool SoftBody::hasVolumeConstraint() const
{
    return mSoftBody.hasVolumeConstraint();
}

void SoftBody::setVolumeCompliance(f32 compliance)
{
    mVolumeCompliance = glm::max(compliance, 0.0f);
}

void SoftBody::setPressure(f32 pressure)
{
    mPressure = glm::max(pressure, 0.0f);
    mSoftBody.setPressure(mPressure);
}

f32 SoftBody::currentVolume() const
{
    return mSoftBody.currentVolume();
}

f32 SoftBody::restVolume() const
{
    return mSoftBody.restVolume();
}

void SoftBody::setPinMode(PinMode mode)
{
    mPinMode = mode;
}

void SoftBody::setPinEpsilon(f32 epsilon)
{
    mPinEpsilon = glm::max(epsilon, 0.0f);
}

void SoftBody::setHeightThreshold(f32 height)
{
    mHeightThreshold = height;
}

void SoftBody::setLeftAnchor(GameObject* object)
{
    mLeftAnchorId = object ? object->id() : 0;
}

void SoftBody::setRightAnchor(GameObject* object)
{
    mRightAnchorId = object ? object->id() : 0;
}

void SoftBody::setLeftAnchorId(u64 id)
{
    mLeftAnchorId = id;
}

void SoftBody::setRightAnchorId(u64 id)
{
    mRightAnchorId = id;
}

static GameObject* resolveAnchor(const SoftBody& softBody, u64 id)
{
    GameObject* owner = softBody.owner();
    Scene* scene = owner ? owner->scene() : nullptr;
    return scene && id != 0 ? scene->findGameObject(id) : nullptr;
}

GameObject* SoftBody::leftAnchor() const
{
    return resolveAnchor(*this, mLeftAnchorId);
}

GameObject* SoftBody::rightAnchor() const
{
    return resolveAnchor(*this, mRightAnchorId);
}

// The frame the top row is measured in: along the line from left to right,
// up (world up straightened against the line), and across. Degenerate
// pairs - the two anchors on top of each other, or the line vertical -
// fall back to fixed axes rather than to NaNs.
static void anchorFrame(const glm::vec3& left, const glm::vec3& right, glm::vec3& along,
                        glm::vec3& up, glm::vec3& across)
{
    const glm::vec3 line = right - left;
    along = glm::dot(line, line) > 1.0e-8f ? glm::normalize(line) : glm::vec3(1.0f, 0.0f, 0.0f);
    const glm::vec3 worldUp(0.0f, 1.0f, 0.0f);
    glm::vec3 straightened = worldUp - along * glm::dot(worldUp, along);
    up = glm::dot(straightened, straightened) > 1.0e-6f ? glm::normalize(straightened)
                                                        : glm::vec3(0.0f, 0.0f, 1.0f);
    across = glm::cross(along, up);
}

// Applies every live-tunable property (mass excepted - it is applied where
// it is set, since it never needs a rebuild) onto mSoftBody. Called right
// after (re)build, so a rebuild triggered by the inspector keeps whatever
// the user already dialled in.
void SoftBody::applyProperties()
{
    mSoftBody.setGravity(mGravity);
    mSoftBody.setWind(mWind);
    mSoftBody.setDamping(mDamping);
    mSoftBody.setMaxLinearVelocity(mMaxLinearVelocity);
    mSoftBody.setCollisionMargin(mCollisionMargin);
    mSoftBody.setTwoWayCoupling(mTwoWayCoupling);
    mSoftBody.setPressure(mPressure);
    if (GameObject* object = owner())
        if (Scene* scene = object->scene())
            mSoftBody.setCollisionScene(mCollideWithWorld ? scene : nullptr);
}

// Pins by the rule PinMode selects, over the WORLD-space positions rebuild()
// just set the particles to - TopRow/Corners/HeightThreshold all read off
// where the mesh actually sits once transformed, not its local-space rest
// shape, so a sheet authored lying flat and then rotated upright still pins
// whichever edge ends up highest.
void SoftBody::applyPins(const std::vector<glm::vec3>& worldPositions)
{
    mAnchorParticle.clear();
    mAnchorT.clear();
    mAnchorOffset.clear();

    if (mPinMode == PinMode::None || worldPositions.empty())
        return;

    if (mPinMode == PinMode::TopRow)
    {
        f32 highest = -std::numeric_limits<f32>::max();
        for (const glm::vec3& p : worldPositions)
            highest = glm::max(highest, p.y);
        for (u32 i = 0; i < worldPositions.size(); ++i)
            if (worldPositions[i].y > highest - mPinEpsilon)
                mSoftBody.setPinned(i, true);
    }
    else if (mPinMode == PinMode::HeightThreshold)
    {
        for (u32 i = 0; i < worldPositions.size(); ++i)
            if (worldPositions[i].y > mHeightThreshold)
                mSoftBody.setPinned(i, true);
    }
    else if (mPinMode == PinMode::Corners)
    {
        glm::vec2 minXZ(std::numeric_limits<f32>::max());
        glm::vec2 maxXZ(-std::numeric_limits<f32>::max());
        for (const glm::vec3& p : worldPositions)
        {
            minXZ = glm::min(minXZ, glm::vec2(p.x, p.z));
            maxXZ = glm::max(maxXZ, glm::vec2(p.x, p.z));
        }
        const glm::vec2 corners[4] = {{minXZ.x, minXZ.y},
                                      {maxXZ.x, minXZ.y},
                                      {minXZ.x, maxXZ.y},
                                      {maxXZ.x, maxXZ.y}};
        for (const glm::vec2& corner : corners)
        {
            u32 nearest = 0;
            f32 bestDistance = std::numeric_limits<f32>::max();
            for (u32 i = 0; i < worldPositions.size(); ++i)
            {
                const f32 distance =
                    glm::distance(glm::vec2(worldPositions[i].x, worldPositions[i].z), corner);
                if (distance < bestDistance)
                {
                    bestDistance = distance;
                    nearest = i;
                }
            }
            mSoftBody.setPinned(nearest, true);
        }
    }
    else if (mPinMode == PinMode::Anchors)
    {
        // The top row has to come from the mesh's OWN rest shape, not from
        // world Y: the object hanging a cape or curtain is very often
        // rotated (a WallPlane authored upright, a character's shoulders),
        // and "highest world Y within Pin Epsilon" then finds one corner
        // instead of a row, leaving one anchor with nothing to claim.
        f32 highest = -std::numeric_limits<f32>::max();
        for (const glm::vec3& p : mRestMesh.positions)
            highest = glm::max(highest, p.y);
        for (u32 i = 0; i < mRestMesh.positions.size(); ++i)
            if (mRestMesh.positions[i].y > highest - mPinEpsilon)
                mSoftBody.setPinned(i, true);

        GameObject* left = leftAnchor();
        GameObject* right = rightAnchor();
        if (!left || !right)
        {
            Log::warning("SoftBody: pin mode Anchors needs both a left and a right anchor - "
                         "the top row is held where it is until both are set and Rebuild is "
                         "pressed");
            return;
        }

        const glm::vec3 a = left->globalPosition();
        const glm::vec3 b = right->globalPosition();
        glm::vec3 along;
        glm::vec3 up;
        glm::vec3 across;
        anchorFrame(a, b, along, up, across);
        const f32 length = glm::max(glm::distance(a, b), 1.0e-4f);
        for (u32 i = 0; i < worldPositions.size(); ++i)
        {
            if (!mSoftBody.pinned(i))
                continue;
            const f32 t = glm::dot(worldPositions[i] - a, along) / length;
            const glm::vec3 rest = worldPositions[i] - glm::mix(a, b, t);
            mAnchorParticle.push_back(i);
            mAnchorT.push_back(t);
            mAnchorOffset.push_back(
                glm::vec3(glm::dot(rest, along), glm::dot(rest, up), glm::dot(rest, across)));
        }
    }
}

// Every frame before step(): the top row is laid back out along the line
// between the two anchors as it stands now, each particle at the same
// fraction of the way across and the same offset in the line's frame it had
// at build time. The one pin mode that is not a one-time build-time choice.
void SoftBody::moveAnchors()
{
    if (mAnchorParticle.empty())
        return;
    GameObject* left = leftAnchor();
    GameObject* right = rightAnchor();
    if (!left || !right)
        return;

    const glm::vec3 a = left->globalPosition();
    const glm::vec3 b = right->globalPosition();
    glm::vec3 along;
    glm::vec3 up;
    glm::vec3 across;
    anchorFrame(a, b, along, up, across);
    for (usize i = 0; i < mAnchorParticle.size(); ++i)
    {
        const glm::vec3& offset = mAnchorOffset[i];
        mSoftBody.particle(mAnchorParticle[i]).position =
            glm::mix(a, b, mAnchorT[i]) + along * offset.x + up * offset.y + across * offset.z;
    }
}

bool SoftBody::ensureBuilt()
{
    if (mBuildAttempted)
        return mValid;
    mBuildAttempted = true;

    GameObject* object = owner();
    MeshRenderer* renderer = object ? object->getComponent<MeshRenderer>() : nullptr;
    if (!renderer)
        return false;

    mOriginalMesh = renderer->mesh();
    const MeshDesc& desc = Assets().meshDesc(mOriginalMesh);
    // The geometry has to be rebuilt on the CPU from the mesh's own recipe:
    // meshData() only ever holds something for a mesh retained at load time
    // (an opt-in, process-wide toggle, off by default) and never for a mesh
    // uploaded straight from MeshData (createMesh(MeshData), which is what
    // Mesh Tools' "Extract to GameObject" itself calls). A file re-imports,
    // a primitive regenerates; only a mesh with no recipe at all is out.
    if (desc.source == MeshSource::None)
        return false;

    if (!Assets().buildMeshData(desc, mRestMesh) || mRestMesh.positions.empty() ||
        mRestMesh.indices.empty())
        return false;

    return rebuild();
}

bool SoftBody::rebuild()
{
    if (mRestMesh.positions.empty() || mRestMesh.indices.empty())
        return false;

    GameObject* object = owner();
    if (!object)
        return false;

    const glm::mat4 worldTransform = object->globalTransform();
    std::vector<glm::vec3> worldPositions(mRestMesh.positions.size());
    for (usize i = 0; i < mRestMesh.positions.size(); ++i)
        worldPositions[i] = glm::vec3(worldTransform * glm::vec4(mRestMesh.positions[i], 1.0f));

    mSoftBody.clear();
    mSoftBody.setParticles(worldPositions.data(), static_cast<u32>(worldPositions.size()),
                           mTotalMass);
    mSoftBody.buildFromMesh(mRestMesh.indices.data(), static_cast<u32>(mRestMesh.indices.size()),
                            mStructuralCompliance, mBendCompliance, mBendType);

    applyPins(worldPositions);
    if (mUseLongRangeAttachments)
        mSoftBody.buildAttachments(mLraMultiplier);
    if (mUseVolumeConstraint)
        mSoftBody.buildVolumeConstraint(mRestMesh.indices.data(),
                                        static_cast<u32>(mRestMesh.indices.size()),
                                        mVolumeCompliance);
    applyProperties();

    mUploadMesh = mRestMesh;
    mStepAccumulator = 0.0f;
    mValid = true;
    return true;
}

bool SoftBody::reset()
{
    return rebuild();
}

void SoftBody::onUpdate(f32 deltaTime)
{
    (void)deltaTime;
    if (!mBuildAttempted)
        ensureBuilt();
}

// Stepped in onLateUpdate(), after Physics step, the same reasoning as
// Ragdoll: the rigid bodies this collides against have this frame's fresh
// transforms only from onLateUpdate() onward, not from Animation/AI update
// where onUpdate() runs. Skipped entirely in the editor (Scene::update()
// itself never steps rigid-body physics there either) unless
// simulateInEditor opts a specific cloth into draping while the level is
// being placed.
void SoftBody::onLateUpdate(f32 deltaTime)
{
    if (!mValid)
        return;

    GameObject* object = owner();
    Scene* scene = object ? object->scene() : nullptr;
    if (!object || !scene)
        return;
    if (scene->runningInEditor() && !mSimulateInEditor)
        return;

    MeshRenderer* renderer = object->getComponent<MeshRenderer>();
    if (!renderer)
        return;

    if (!mDynamicMesh.valid())
    {
        mDynamicMesh = Assets().createDynamicMesh(mUploadMesh);
        if (!mDynamicMesh.valid())
            return;
    }
    if (renderer->mesh() != mDynamicMesh)
        setRendererMesh(*renderer, mDynamicMesh);

    moveAnchors();

    const f32 fixedStep = scene->fixedStep();
    mStepAccumulator += std::isfinite(deltaTime) ? glm::max(deltaTime, 0.0f) : 0.0f;
    u32 steps = 0;
    constexpr u32 kMaxStepsPerFrame = 8;
    while (mStepAccumulator >= fixedStep && steps < kMaxStepsPerFrame)
    {
        mSoftBody.step(fixedStep, mSubsteps);
        mStepAccumulator -= fixedStep;
        ++steps;
    }

    const glm::mat4 worldTransform = object->globalTransform();
    const glm::mat4 inverseTransform = glm::inverse(worldTransform);
    for (u32 i = 0; i < mSoftBody.particleCount(); ++i)
        mUploadMesh.positions[i] =
            glm::vec3(inverseTransform * glm::vec4(mSoftBody.particle(i).position, 1.0f));

    Assets().computeNormals(mUploadMesh);
    Assets().updateMeshVertices(mDynamicMesh, mUploadMesh);
    Assets().computeBounds(mUploadMesh);
    Assets().computeSubMeshBounds(mUploadMesh);
    for (u32 i = 0; i < mUploadMesh.submeshes.size(); ++i)
        Assets().updateSubMeshBounds(mDynamicMesh, i, mUploadMesh.submeshes[i].bounds);
}

void SoftBody::onDisable()
{
    restoreOriginalMesh();
}

void SoftBody::onDestroy()
{
    restoreOriginalMesh();
    releaseDynamicMesh();
}

} // namespace Radion
