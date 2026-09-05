#ifndef RADION_TAG_ATTACHMENT_H
#define RADION_TAG_ATTACHMENT_H

#include "Component.h"

#include <string>

namespace Radion
{

class MorphRenderer;

// Follows one named per-frame attachment point ("tag") of a MorphRenderer -
// same shape as BoneAttachment, just reading a morph tag's blended local
// transform instead of a skeleton bone's. What glues separate MD3-style
// parts together (lower -> tag_torso -> upper -> tag_head -> head) or hangs
// a prop off a Quake-style rig (tag_weapon -> a weapon model).
//
// Deliberately its own component rather than an imported bone on a fake
// one-bone skeleton (MORPH_ANIMATION_PLAN.md 3 raises and rejects that): an
// MD3 model is several separate MorphRenderers, each with its own tag set,
// and BoneAttachment binds to one Animator - a per-mesh fake skeleton would
// duplicate the tag data without removing anything this needs instead.
class TagAttachment final : public Component
{
public:
    static constexpr ComponentType Type = ComponentType::TagAttachment;

    bool bind(MorphRenderer* renderer, const std::string& tagName);
    void unbind();
    MorphRenderer* renderer() const;
    const std::string& tagName() const;

private:
    friend class GameObject;
    friend class Scene;

    TagAttachment();
    void update();

    MorphRenderer* mRenderer = nullptr;
    std::string mTagName;
};

} // namespace Radion

#endif // RADION_TAG_ATTACHMENT_H
