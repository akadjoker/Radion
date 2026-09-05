#include "PCH.h"

#include "Crowd.h"

#include "NavMesh.h"

#include <DetourCrowd.h>
#include <DetourNavMesh.h>
#include <DetourNavMeshQuery.h>

namespace Radion::AI
{

namespace
{

// Steering the agents run every frame. Anticipating turns and optimising the
// corridor against visibility are what keep a route from being walked corner
// by corner; avoidance and separation are what keep the agents apart.
constexpr u8 kUpdateFlags = DT_CROWD_ANTICIPATE_TURNS | DT_CROWD_OBSTACLE_AVOIDANCE |
                            DT_CROWD_SEPARATION | DT_CROWD_OPTIMIZE_VIS |
                            DT_CROWD_OPTIMIZE_TOPO;

void fillAgentParams(const CrowdAgentParams& params, dtCrowdAgentParams& out)
{
    memset(&out, 0, sizeof(out));
    out.radius = params.radius;
    out.height = params.height;
    out.maxAcceleration = params.maxAcceleration;
    out.maxSpeed = params.maxSpeed;
    out.collisionQueryRange = params.collisionQueryRange;
    out.pathOptimizationRange = params.pathOptimizationRange;
    out.separationWeight = params.separationWeight;
    out.updateFlags = kUpdateFlags;
    out.obstacleAvoidanceType = 0;
    out.queryFilterType = 0;
    out.userData = nullptr;
}

} // namespace

Crowd::~Crowd()
{
    release();
}

void Crowd::release()
{
    if (mCrowd)
    {
        dtFreeCrowd(static_cast<dtCrowd*>(mCrowd));
        mCrowd = nullptr;
    }
}

bool Crowd::valid() const
{
    return mCrowd != nullptr;
}

bool Crowd::init(s32 maxAgents, f32 maxAgentRadius, const NavMesh& navMesh)
{
    release();

    if (maxAgents < 1 || maxAgentRadius <= 0.0f || !navMesh.valid())
        return false;

    dtCrowd* crowd = dtAllocCrowd();
    if (!crowd)
        return false;

    // dtCrowd builds its own query on this mesh; it never touches the one
    // NavMesh keeps for findPath, so the two can be used from the same frame.
    dtNavMesh* mesh = static_cast<dtNavMesh*>(navMesh.mNavMesh);
    if (!crowd->init(maxAgents, maxAgentRadius, mesh))
    {
        dtFreeCrowd(crowd);
        return false;
    }

    mCrowd = crowd;
    return true;
}

s32 Crowd::addAgent(const glm::vec3& position, const CrowdAgentParams& params)
{
    if (!mCrowd)
        return -1;

    dtCrowdAgentParams agentParams;
    fillAgentParams(params, agentParams);

    const f32 pos[3] = {position.x, position.y, position.z};
    return static_cast<dtCrowd*>(mCrowd)->addAgent(pos, &agentParams);
}

void Crowd::removeAgent(s32 idx)
{
    if (!mCrowd || idx < 0)
        return;

    dtCrowd* crowd = static_cast<dtCrowd*>(mCrowd);
    if (idx >= crowd->getAgentCount())
        return;

    crowd->removeAgent(idx);
}

void Crowd::updateAgentParams(s32 idx, const CrowdAgentParams& params)
{
    if (!mCrowd || idx < 0)
        return;

    dtCrowd* crowd = static_cast<dtCrowd*>(mCrowd);
    if (idx >= crowd->getAgentCount())
        return;

    dtCrowdAgentParams agentParams;
    fillAgentParams(params, agentParams);
    crowd->updateAgentParameters(idx, &agentParams);
}

void Crowd::update(f32 deltaTime)
{
    if (!mCrowd || deltaTime <= 0.0f)
        return;

    static_cast<dtCrowd*>(mCrowd)->update(deltaTime, nullptr);
}

bool Crowd::requestMoveTarget(s32 idx, const glm::vec3& worldPosition)
{
    if (!mCrowd || idx < 0)
        return false;

    dtCrowd* crowd = static_cast<dtCrowd*>(mCrowd);
    if (idx >= crowd->getAgentCount())
        return false;

    const dtCrowdAgent* agent = crowd->getAgent(idx);
    if (!agent || !agent->active)
        return false;

    // dtCrowd wants the polygon the target sits on, not just the point, and
    // does not look it up itself.
    const dtNavMeshQuery* query = crowd->getNavMeshQuery();
    const dtQueryFilter* filter = crowd->getFilter(0);
    const f32* halfExtents = crowd->getQueryHalfExtents();
    if (!query || !filter || !halfExtents)
        return false;

    const f32 position[3] = {worldPosition.x, worldPosition.y, worldPosition.z};
    dtPolyRef reference = 0;
    f32 nearest[3] = {0.0f, 0.0f, 0.0f};
    if (dtStatusFailed(query->findNearestPoly(position, halfExtents, filter, &reference, nearest)) ||
        reference == 0)
        return false;

    return crowd->requestMoveTarget(idx, reference, nearest);
}

glm::vec3 Crowd::agentPosition(s32 idx) const
{
    if (!mCrowd || idx < 0)
        return glm::vec3(0.0f);

    dtCrowd* crowd = static_cast<dtCrowd*>(mCrowd);
    if (idx >= crowd->getAgentCount())
        return glm::vec3(0.0f);

    const dtCrowdAgent* agent = crowd->getAgent(idx);
    if (!agent || !agent->active)
        return glm::vec3(0.0f);

    return glm::vec3(agent->npos[0], agent->npos[1], agent->npos[2]);
}

glm::vec3 Crowd::agentVelocity(s32 idx) const
{
    if (!mCrowd || idx < 0)
        return glm::vec3(0.0f);

    dtCrowd* crowd = static_cast<dtCrowd*>(mCrowd);
    if (idx >= crowd->getAgentCount())
        return glm::vec3(0.0f);

    const dtCrowdAgent* agent = crowd->getAgent(idx);
    if (!agent || !agent->active)
        return glm::vec3(0.0f);

    return glm::vec3(agent->vel[0], agent->vel[1], agent->vel[2]);
}

s32 Crowd::agentCount() const
{
    if (!mCrowd)
        return 0;

    dtCrowd* crowd = static_cast<dtCrowd*>(mCrowd);
    const s32 poolSize = crowd->getAgentCount();
    s32 active = 0;
    for (s32 i = 0; i < poolSize; ++i)
    {
        const dtCrowdAgent* agent = crowd->getAgent(i);
        if (agent && agent->active)
            ++active;
    }
    return active;
}

s32 Crowd::maxAgents() const
{
    if (!mCrowd)
        return 0;

    return static_cast<dtCrowd*>(mCrowd)->getAgentCount();
}

} // namespace Radion::AI
