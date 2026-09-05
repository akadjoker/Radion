#include "PCH.h"

#include "TagAttachment.h"

#include "GameObject.h"
#include "MorphRenderer.h"

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/matrix_decompose.hpp>

namespace Radion
{

TagAttachment::TagAttachment() : Component(Type)
{
}

bool TagAttachment::bind(MorphRenderer* renderer, const std::string& tagName)
{
    if (!renderer || renderer->tags().find(tagName) < 0)
    {
        mRenderer = nullptr;
        mTagName.clear();
        return false;
    }
    mRenderer = renderer;
    mTagName = tagName;
    return true;
}

void TagAttachment::unbind()
{
    mRenderer = nullptr;
    mTagName.clear();
}

MorphRenderer* TagAttachment::renderer() const
{
    return mRenderer;
}

const std::string& TagAttachment::tagName() const
{
    return mTagName;
}

void TagAttachment::update()
{
    if (!active() || !mRenderer || mTagName.empty() || !owner())
        return;

    glm::mat4 tagLocal;
    if (!mRenderer->tagTransform(mTagName, tagLocal))
        return;

    glm::vec3 scale;
    glm::quat rotation;
    glm::vec3 position;
    glm::vec3 skew;
    glm::vec4 perspective;
    if (!glm::decompose(tagLocal, scale, rotation, position, skew, perspective))
        return;
    owner()->setPosition(position);
    owner()->setRotation(glm::normalize(rotation));
    owner()->setScale(scale);
}

} // namespace Radion
