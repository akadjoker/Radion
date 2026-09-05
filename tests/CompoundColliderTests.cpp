// CompoundColliderTests.cpp - two or more of the five collider components
// (BoxCollider/SphereCollider/CapsuleCollider/PlaneCollider/MeshCollider) on
// one GameObject folding into a single RigidBody::CompoundShape
// (RigidBody::rebuildColliderShape()), the implicit static body Scene
// creates under a bare collider with no RigidBody above it
// (Scene::notifyColliderShapeChanged()), and overlapSphere()/raycast()
// actually seeing a Compound the way collideAll() already does.

#include "PCH.h"

#include "BoxCollider.h"
#include "GameObject.h"
#include "Scene.h"
#include "SphereCollider.h"
#include "collision/CollisionShape.h"
#include "dynamics/RigidBody.h"

#include <cstdio>

using namespace Radion;
using namespace Radion::Physics;

namespace
{

int gFailures = 0;

void check(bool condition, const char* expression, int line)
{
    if (condition)
        return;
    std::fprintf(stderr, "CompoundColliderTests:%d: failed: %s\n", line, expression);
    ++gFailures;
}

#define CHECK(expression) check((expression), #expression, __LINE__)

bool near(const glm::vec3& a, const glm::vec3& b, f32 epsilon = 1e-3f)
{
    return glm::length(a - b) <= epsilon;
}

// 1. A body with two BoxCollider children offset to either side folds into
// one CompoundShape, and overlapSphere() actually finds it at a point that
// only one of the two boxes covers - AUDITORIA_FISICA.md's bug #4: before
// the fix, ShapeType::Compound fell through overlapSphere()'s switch to
// `default: return false`, so a multi-collider body was invisible to this
// query no matter how deep the overlap.
void testTwoOffsetBoxCollidersOverlapWhereEachOneIs()
{
    Scene scene;
    GameObject* object = scene.createGameObject("compound");
    scene.update(0.0f); // register the object before any component add can reach Scene::componentAdded()
    object->setPosition(glm::vec3(0.0f, 0.0f, 0.0f));

    RigidBody* body = object->addComponent<RigidBody>();
    CHECK(body != nullptr);
    body->setBodyType(BodyType::Static);

    BoxCollider* left = object->addComponent<BoxCollider>();
    CHECK(left != nullptr);
    left->setCenter(glm::vec3(-2.0f, 0.0f, 0.0f));
    left->setSize(glm::vec3(1.0f, 1.0f, 1.0f));

    BoxCollider* right = object->addComponent<BoxCollider>();
    CHECK(right != nullptr);
    right->setCenter(glm::vec3(2.0f, 0.0f, 0.0f));
    right->setSize(glm::vec3(1.0f, 1.0f, 1.0f));

    CHECK(body->shape() != nullptr);
    CHECK(body->shape()->type() == ShapeType::Compound);

    std::vector<RigidBody*> hits;
    scene.overlapSphere(glm::vec3(-2.0f, 0.0f, 0.0f), 0.2f, QueryFilter(), hits);
    CHECK(hits.size() == 1 && hits[0] == body);

    scene.overlapSphere(glm::vec3(2.0f, 0.0f, 0.0f), 0.2f, QueryFilter(), hits);
    CHECK(hits.size() == 1 && hits[0] == body);

    // Between the two boxes, further from each than either one's own half
    // extent plus the query radius - genuinely not overlapping either child.
    scene.overlapSphere(glm::vec3(0.0f, 0.0f, 0.0f), 0.2f, QueryFilter(), hits);
    CHECK(hits.empty());

    // Same body, seen through a raycast aimed at the right-hand box only -
    // raycast()'s own Compound case (raycastCompound(), pre-existing) still
    // has to agree with overlapSphere()'s freshly fixed one.
    Ray ray;
    ray.origin = glm::vec3(2.0f, 0.0f, -5.0f);
    ray.direction = glm::vec3(0.0f, 0.0f, 1.0f);
    WorldRayHit hit;
    CHECK(scene.raycast(ray, 100.0f, QueryFilter(), hit));
    CHECK(hit.body == body);
}

// 2. Adding the same two colliders in the opposite order has to fold into
// the same CompoundShape - same child count, same two shapes reachable at
// the same world positions - regardless of which one Scene registered
// first. rebuildColliderShape() walks the owner's component list, not an
// order the caller controls, so this is really a test that nothing about
// the fold depends on registration order.
void testColliderAddOrderDoesNotChangeFinalShape()
{
    Scene sceneA;
    GameObject* objectA = sceneA.createGameObject("order_a");
    sceneA.update(0.0f);
    RigidBody* bodyA = objectA->addComponent<RigidBody>();
    bodyA->setBodyType(BodyType::Static);
    BoxCollider* boxA = objectA->addComponent<BoxCollider>();
    boxA->setCenter(glm::vec3(-1.0f, 0.0f, 0.0f));
    boxA->setSize(glm::vec3(0.6f));
    SphereCollider* sphereA = objectA->addComponent<SphereCollider>();
    sphereA->setCenter(glm::vec3(1.0f, 0.0f, 0.0f));
    sphereA->setRadius(0.4f);

    Scene sceneB;
    GameObject* objectB = sceneB.createGameObject("order_b");
    sceneB.update(0.0f);
    RigidBody* bodyB = objectB->addComponent<RigidBody>();
    bodyB->setBodyType(BodyType::Static);
    // Reversed: sphere attached before box.
    SphereCollider* sphereB = objectB->addComponent<SphereCollider>();
    sphereB->setCenter(glm::vec3(1.0f, 0.0f, 0.0f));
    sphereB->setRadius(0.4f);
    BoxCollider* boxB = objectB->addComponent<BoxCollider>();
    boxB->setCenter(glm::vec3(-1.0f, 0.0f, 0.0f));
    boxB->setSize(glm::vec3(0.6f));

    CHECK(bodyA->shape() && bodyA->shape()->type() == ShapeType::Compound);
    CHECK(bodyB->shape() && bodyB->shape()->type() == ShapeType::Compound);

    const CompoundShape& compoundA = static_cast<const CompoundShape&>(*bodyA->shape());
    const CompoundShape& compoundB = static_cast<const CompoundShape&>(*bodyB->shape());
    CHECK(compoundA.childCount() == 2);
    CHECK(compoundA.childCount() == compoundB.childCount());

    // Every child of A must have a matching child of B at the same local
    // offset and of the same shape type - order within the compound is not
    // promised, so this matches by content rather than by index.
    for (u32 i = 0; i < compoundA.childCount(); ++i)
    {
        const CompoundShape::Child& childA = compoundA.childAt(i);
        bool matched = false;
        for (u32 j = 0; j < compoundB.childCount(); ++j)
        {
            const CompoundShape::Child& childB = compoundB.childAt(j);
            if (childA.shape->type() != childB.shape->type())
                continue;
            if (!near(glm::vec3(childA.localTransform[3]), glm::vec3(childB.localTransform[3])))
                continue;
            matched = true;
            break;
        }
        CHECK(matched);
    }
}

// 3. A GameObject with only collider components and no RigidBody above it
// gets an implicit static RigidBody the moment the first collider is
// attached, and loses it again the moment the last one is removed - the
// promotion/demotion Scene::notifyColliderShapeChanged() owns.
void testImplicitBodyBornAndDiesWithItsColliders()
{
    Scene scene;
    GameObject* object = scene.createGameObject("implicit");
    scene.update(0.0f);

    CHECK(object->getComponent<RigidBody>() == nullptr);

    BoxCollider* box = object->addComponent<BoxCollider>();
    CHECK(box != nullptr);

    RigidBody* implicitBody = object->getComponent<RigidBody>();
    CHECK(implicitBody != nullptr);
    CHECK(implicitBody->isImplicit());
    CHECK(implicitBody->bodyType() == BodyType::Static);
    CHECK(implicitBody->shape() != nullptr);

    object->removeComponent<BoxCollider>();

    CHECK(object->getComponent<RigidBody>() == nullptr);
}

} // namespace

int main()
{
    testTwoOffsetBoxCollidersOverlapWhereEachOneIs();
    testColliderAddOrderDoesNotChangeFinalShape();
    testImplicitBodyBornAndDiesWithItsColliders();
    if (gFailures)
        std::fprintf(stderr, "%d compound collider test(s) failed\n", gFailures);
    return gFailures == 0 ? 0 : 1;
}
