#ifndef RADION_AI_NAVMESHBEHAVIOR_H
#define RADION_AI_NAVMESHBEHAVIOR_H

// NavMeshBehavior.h - steering behavior that walks an Agent across a
// NavMesh.
//
// The counterpart to PathfindBehavior, which routes over a hand-authored
// WaypointNetwork: this one routes over the walkable surface generated from
// the level's own geometry, so a route can never leave the floor. Same
// division of labour as its sibling - it only steers, and the avoidance that
// keeps several agents out of each other is applied here too.

#include "Behavior.h"

#include <glm/glm.hpp>
#include <vector>

namespace Radion
{
class Agent;
}

namespace Radion::AI
{

class NavMesh;

class NavMeshBehavior final : public Behavior
{
public:
    struct Settings
    {
        float turnRate = 0.35f;    // desired-move strength toward the next corner
        float goalRadius = 1.0f;   // distance at which the goal counts as reached
        float cornerRadius = 0.6f; // how near a corner has to be to pop it
        float avoidDistance = 0.0f; // <= 0 disables agent avoidance
        // Seconds between route queries. A moving goal needs re-pathing, but
        // not every frame: findPath() is a real A* over the surface.
        float repathInterval = 0.35f;
        // And not even every interval: a route is only recomputed once the
        // goal has actually travelled this far from where it was when the
        // current one was found (or the agent ran out of corners). A player
        // standing still costs no searches at all after the first.
        float goalMoveThreshold = 1.0f;
        // How far off the mesh a point may sit and still snap onto it - the
        // goal is usually a player standing on the floor, not a point already
        // known to be on the navmesh.
        glm::vec3 searchExtents = glm::vec3(2.0f, 6.0f, 2.0f);
    };

    // The Settings-less overload default-constructs one in the .cpp rather
    // than taking `= Settings()` here: a default argument that value-
    // initializes a nested class through its own default member
    // initializers cannot be evaluated mid-definition of the enclosing one.
    explicit NavMeshBehavior(const NavMesh* navMesh = nullptr);
    NavMeshBehavior(const NavMesh* navMesh, const Settings& settings);

    // Optional override. Left null - which is what create() produces - the
    // behavior takes the scene's own surface (Scene::navMesh(), the first
    // live baked NavMeshSurface) at every iterate(), so a behavior added in
    // the inspector navigates without anything being wired by hand.
    void setNavMesh(const NavMesh* navMesh)
    {
        mNavMesh = navMesh;
    }
    const NavMesh* navMesh() const
    {
        return mNavMesh;
    }

    void iterate(float timeDelta, Radion::Agent& entity) override;
    const char* name() const override
    {
        return "NavMesh Behavior";
    }
    BehaviorType type() const override
    {
        return BehaviorType::NavMesh;
    }
    u32 paramCount() const override;
    const BehaviorParam& paramInfo(u32 index) const override;
    f32 paramFloat(u32 index) const override;
    void setParamFloat(u32 index, f32 value) override;
    glm::vec3 paramVec3(u32 index) const override;
    void setParamVec3(u32 index, const glm::vec3& value) override;

    Settings& settings()
    {
        return mSettings;
    }
    const Settings& settings() const
    {
        return mSettings;
    }

private:
    // Route state for the one agent this behavior is attached to. Used to
    // live in an std::unordered_map<const Entity*, Route> because a single
    // shared Behavior instance served every agent using it (DESVIO 2); now
    // that Agent::addBehavior() owns one instance per agent, the map
    // collapses to this single field - no hash lookup per agent per frame.
    struct Route
    {
        std::vector<glm::vec3> corners;
        usize next = 0;
        float sinceRepath = 0.0f;
        glm::vec3 goalWhenFound = glm::vec3(0.0f);
        bool hasRoute = false;
        // Last position known to be on the walkable surface, which every
        // following move is slid from.
        glm::vec3 surfacePosition = glm::vec3(0.0f);
        bool onSurface = false;
    };

    void constrainToSurface(Radion::Agent& entity, Route& route, const NavMesh& navMesh);
    void applyAvoidance(Radion::Agent& entity);

    const NavMesh* mNavMesh;
    Settings mSettings;
    Route mRoute;
};

} // namespace Radion::AI

#endif // RADION_AI_NAVMESHBEHAVIOR_H
