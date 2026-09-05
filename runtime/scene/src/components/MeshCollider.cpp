#include "PCH.h"

#include "MeshCollider.h"

#include "AssetManager.h"
#include "ConvexHullComputer.h"
#include "GameObject.h"
#include "Log.h"
#include "MeshRenderer.h"
#include "Scene.h"
#include "collision/CollisionShape.h"

namespace Radion
{

MeshCollider::MeshCollider() : Component(Type)
{
}

MeshCollider::~MeshCollider()
{
    releaseShape();
}

void MeshCollider::releaseShape()
{
    delete mShape;
    mShape = nullptr;
    mTriangleCount = 0;
}

void MeshCollider::setConvex(bool convex)
{
    if (mConvex == convex)
        return;
    mConvex = convex;
    rebuild();
}

bool MeshCollider::rebuild()
{
    releaseShape();

    bool built = false;
    GameObject* object = owner();
    MeshRenderer* renderer = object ? object->getComponent<MeshRenderer>() : nullptr;
    MeshData meshData;
    if (renderer && Assets().buildMeshData(Assets().meshDesc(renderer->mesh()), meshData) &&
        meshData.indices.size() >= 3 && !meshData.positions.empty())
    {
        if (mConvex)
        {
            Geometry::ConvexHullComputer hull;
            hull.compute(&meshData.positions[0].x, sizeof(glm::vec3),
                        static_cast<int>(meshData.positions.size()), 0.0f, 0.0f);
            if (!hull.faces.empty())
            {
                mShape = new Physics::ConvexHullShape(
                    hull.vertices.data(), static_cast<u32>(hull.vertices.size()),
                    hull.edges.data(), static_cast<u32>(hull.edges.size()), hull.faces.data(),
                    static_cast<u32>(hull.faces.size()));
            }
        }
        else
        {
            mShape = new Physics::TrimeshShape(
                meshData.positions.data(), static_cast<u32>(meshData.positions.size()),
                meshData.indices.data(), static_cast<u32>(meshData.indices.size()));
        }
        if (mShape)
        {
            mTriangleCount = static_cast<u32>(meshData.indices.size() / 3);
            built = true;
        }
    }

    notifyBodyShapeChanged();
    return built;
}

void MeshCollider::notifyBodyShapeChanged()
{
    if (GameObject* object = owner())
        if (Scene* scene = object->scene())
            scene->notifyColliderShapeChanged(*object);
}

} // namespace Radion
