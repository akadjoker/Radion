#ifndef RADION_MORPH_ANIMATION_IO_H
#define RADION_MORPH_ANIMATION_IO_H

#include "Types.h"

#include <string>
#include <vector>

namespace Radion
{

struct MorphKeyframes;
struct MorphTags;
struct MorphClip;

// Radion's own vertex-animation file format - the RVAN counterpart to
// RadionSkeletonIO's RSKL/RANM, kept in its own file rather than as chunks
// inside RMSH: two hundred frames of a few thousand vertices run into
// megabytes where the mesh itself is a rounding error, and a mesh with no
// vertex animation must not pay to open a file it never reads. RMSH links to
// its RVAN by name (AssetFormat::MorphLink), the same way it already links
// to an RSKL.
//
// VFRM's whole point is that loading is one bytes() call per frame, not a
// value parsed at a time - see the chunk layout comment on saveMorphAnimation().
class RadionMorphAnimationIO
{
public:
    static bool loadMorphAnimation(const std::string& filename, MorphKeyframes& keyframes,
                                   MorphTags& tags, std::vector<MorphClip>& clips);
    static bool saveMorphAnimation(const std::string& filename, const MorphKeyframes& keyframes,
                                   const MorphTags& tags, const std::vector<MorphClip>& clips);
};

} // namespace Radion

#endif // RADION_MORPH_ANIMATION_IO_H
