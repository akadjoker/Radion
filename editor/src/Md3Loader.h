#ifndef RADION_MD3_LOADER_H
#define RADION_MD3_LOADER_H

#include <string>

namespace Radion
{

struct MeshData;
struct MorphKeyframes;
struct MorphTags;

// Quake 3 .md3 - editor-only, ported from razor3d's MD3Loader.cpp
// (load_md3_mesh). A character is three of these (lower/upper/head) linked
// by tags at runtime through TagAttachment; this loader only ever decodes
// one file at a time; joining a set is the editor author's job, done by
// hand with TagAttachment once every part has been imported.
class Md3Loader
{
public:
    static bool load(const std::string& filename, MeshData& outMesh, MorphKeyframes& outKeyframes,
                     MorphTags& outTags);
};

} // namespace Radion

#endif // RADION_MD3_LOADER_H
