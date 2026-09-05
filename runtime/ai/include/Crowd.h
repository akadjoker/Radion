#ifndef RADION_AI_CROWD_H
#define RADION_AI_CROWD_H

// Crowd.h - many agents walking a NavMesh at once, each following its own
// path corridor and steering around the others.
//
// Where NavMesh::findPath answers "which way" once, this keeps every agent's
// route alive across frames: the corridor is re-planned when the surface
// moves under it, and the per-frame velocity is the path direction after
// local avoidance against the neighbours, so two agents heading for the same
// door do not walk through each other.

#include "Types.h"

#include <glm/glm.hpp>

namespace Radion::AI
{

class NavMesh;

// Per-agent steering metrics. radius/height describe the agent's body, and
// should not exceed the ones the NavMesh was built for - the surface only
// guarantees clearance for those.
struct CrowdAgentParams
{
    f32 radius = 0.60f;
    f32 height = 2.00f;
    f32 maxAcceleration = 8.0f;
    f32 maxSpeed = 3.5f;
    // How hard this agent pushes away from its neighbours, on top of the
    // avoidance sampling.
    f32 separationWeight = 2.0f;
    // How close a neighbour or wall must be before it steers at all.
    f32 collisionQueryRange = 7.2f;
    // How far ahead the corridor is straightened against the surface, which
    // is what stops an agent hugging every corner of the polygon route.
    f32 pathOptimizationRange = 18.0f;
};

class Crowd
{
public:
    Crowd() = default;
    ~Crowd();

    Crowd(const Crowd&) = delete;
    Crowd& operator=(const Crowd&) = delete;

    // `navMesh` must stay built and alive for as long as this crowd is: the
    // agents plan on it every frame, they do not own a copy. Replaces
    // whatever was initialised before.
    bool init(s32 maxAgents, f32 maxAgentRadius, const NavMesh& navMesh);
    void release();
    bool valid() const;

    // -1 when the crowd is full, not initialised, or `position` is off the
    // walkable surface.
    s32 addAgent(const glm::vec3& position, const CrowdAgentParams& params);
    void removeAgent(s32 idx);
    void updateAgentParams(s32 idx, const CrowdAgentParams& params);

    // Steers and moves every active agent. Positions only change here.
    void update(f32 deltaTime);

    // Snaps `worldPosition` onto the surface and asks the agent to walk
    // there. False when it is off the mesh or `idx` is not an active agent.
    // The route itself is planned over the following frames, so a true here
    // means the request was accepted, not that a path exists.
    bool requestMoveTarget(s32 idx, const glm::vec3& worldPosition);

    glm::vec3 agentPosition(s32 idx) const;
    glm::vec3 agentVelocity(s32 idx) const;

    // Active agents, and the size of the pool they live in. Indices are pool
    // slots, so they are not contiguous once an agent is removed: agentCount
    // is not the highest valid index, maxAgents is.
    s32 agentCount() const;
    s32 maxAgents() const;

private:
    // dtCrowd, kept out of this header so Recast's own includes stay inside
    // Crowd.cpp - the same idiom NavMesh uses.
    void* mCrowd = nullptr;
};

} // namespace Radion::AI

#endif // RADION_AI_CROWD_H
