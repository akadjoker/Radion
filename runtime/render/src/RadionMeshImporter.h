#ifndef RADION_MESH_IMPORTER_H
#define RADION_MESH_IMPORTER_H

#include "MeshLoader.h"

namespace Radion
{

class RadionMeshImporter final : public MeshImporter
{
public:
    bool supports(const char* extension) const override;
    bool import(const std::string& filename, ByteArray& data, FileSystem& files,
                MeshData& mesh) override;
};

bool saveRadionMesh(const std::string& filename, const MeshData& mesh,
                    const std::string& skeletonFile = std::string(),
                    const std::string& morphFile = std::string());

// Cheap alternative to a full import() when only the sibling .rvan file this
// .rmesh points at is needed - the same MorphLink chunk saveRadionMesh() below
// writes, read back without decoding the rest of the mesh. Empty and true
// when the mesh has no morph link at all (nothing was wrong, there is simply
// no vertex animation); false only on an actual read failure.
bool readRadionMeshMorphLink(const std::string& filename, std::string& outMorphFile);

} // namespace Radion

#endif // RADION_MESH_IMPORTER_H
