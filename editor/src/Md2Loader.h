#ifndef RADION_MD2_LOADER_H
#define RADION_MD2_LOADER_H

#include <string>

namespace Radion
{

struct MeshData;
struct MorphKeyframes;

// Quake 2 .md2 - editor-only, ported from razor3d's MD2Loader.cpp
// (load_md2_mesh). Decodes straight into MeshData + MorphKeyframes; the
// caller converts and saves as .rmesh/.rvan, same as every other foreign
// mesh format the Import flow already handles. There is no runtime-side
// MD2 support and none is planned - a shipped game loads only the native
// format.
class Md2Loader
{
public:
    static bool load(const std::string& filename, MeshData& outMesh, MorphKeyframes& outKeyframes);
};

} // namespace Radion

#endif // RADION_MD2_LOADER_H
