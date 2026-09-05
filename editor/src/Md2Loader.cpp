#include "PCH.h"

#include "Md2Loader.h"

#include "ByteArray.h"
#include "FileSystem.h"
#include "Hash.h"
#include "Mesh.h"
#include "MorphAnimation.h"

namespace Radion
{

namespace
{

constexpr s32 kMd2Ident = 844121161; // "IDP2"
constexpr s32 kMd2Version = 8;

struct Md2Triangle
{
    u16 vertexIndex[3];
    u16 uvIndex[3];
};

struct VertexKey
{
    u16 vertexIndex;
    u16 uvIndex;
    bool operator==(const VertexKey& other) const
    {
        return vertexIndex == other.vertexIndex && uvIndex == other.uvIndex;
    }
};

struct VertexKeyHash
{
    usize operator()(const VertexKey& key) const
    {
        return (static_cast<usize>(key.vertexIndex) << 16) ^ key.uvIndex;
    }
};

// Face-normal accumulation, run once per frame against the render-vertex
// topology - MD2Loader.cpp:31-48's computeNormals(), ported as-is rather
// than routed through AssetManager::recalculateNormals(): that call takes a
// whole MeshData and one normal pass, this needs the same unweighted
// accumulate for every one of a few hundred frames sharing one index buffer.
void computeFrameNormals(const std::vector<glm::vec3>& positions, const std::vector<u32>& indices,
                        std::vector<glm::vec3>& outNormals)
{
    outNormals.assign(positions.size(), glm::vec3(0.0f));
    for (usize i = 0; i + 2 < indices.size(); i += 3)
    {
        const u32 a = indices[i];
        const u32 b = indices[i + 1];
        const u32 c = indices[i + 2];
        const glm::vec3 faceNormal = glm::cross(positions[b] - positions[a], positions[c] - positions[a]);
        outNormals[a] += faceNormal;
        outNormals[b] += faceNormal;
        outNormals[c] += faceNormal;
    }
    for (glm::vec3& normal : outNormals)
    {
        const f32 lengthSquared = glm::dot(normal, normal);
        normal = lengthSquared > 1e-12f ? normal * (1.0f / std::sqrt(lengthSquared)) : glm::vec3(0.0f, 1.0f, 0.0f);
    }
}

// MD2's embedded skin name is a path baked in at export time on whatever
// machine built the model - often absolute, occasionally truncated, and
// carrying an extension nothing here can trust (MD2Loader.cpp:62-76's
// tryLoadSkin). Only the basename survives; the real directory is always
// this file's own, and the extension is found by probing disk rather than
// believed - a converted asset with no texture found this way still
// converts, just with an empty albedo slot for the author to fill in.
std::string resolveSkinFile(const std::string& meshDirectory, const std::string& skinReference)
{
    const std::string base = FileSystem::withoutExtension(FileSystem::fileName(skinReference));
    if (base.empty())
        return std::string();

    static const char* const extensions[] = {".png", ".tga", ".jpg", ".jpeg", ".bmp"};
    FileSystem& files = FileSystem::getSingleton();
    for (const char* extension : extensions)
    {
        const std::string candidate = meshDirectory + base + extension;
        if (files.exists(candidate))
            return candidate;
    }
    return std::string();
}

} // namespace

bool Md2Loader::load(const std::string& filename, MeshData& outMesh, MorphKeyframes& outKeyframes)
{
    outMesh.clear();
    outKeyframes = MorphKeyframes();

    ByteArray file = FileSystem::getSingleton().readBinary(filename);
    if (file.empty())
    {
        Log::error("Md2Loader: could not open '%s'", filename.c_str());
        return false;
    }

    if (!file.canRead(17 * sizeof(s32)))
    {
        Log::error("Md2Loader: '%s' is smaller than the MD2 header", filename.c_str());
        return false;
    }
    const s32 ident = file.readS32();
    const s32 version = file.readS32();
    const s32 skinWidth = file.readS32();
    const s32 skinHeight = file.readS32();
    file.readS32(); // frame size in bytes - derivable from vertex count, not needed here
    const s32 numSkins = file.readS32();
    const s32 numVerts = file.readS32();
    const s32 numUV = file.readS32();
    const s32 numTris = file.readS32();
    file.readS32(); // numGlCmds - the OpenGL triangle-strip command list, unused
    const s32 numFrames = file.readS32();
    const s32 offsetSkins = file.readS32();
    const s32 offsetUV = file.readS32();
    const s32 offsetTris = file.readS32();
    const s32 offsetFrames = file.readS32();

    if (ident != kMd2Ident || version != kMd2Version || numFrames <= 0 || numVerts <= 0 ||
        numTris <= 0 || numUV <= 0 || skinWidth <= 0 || skinHeight <= 0)
    {
        Log::error("Md2Loader: '%s' failed MD2 header validation", filename.c_str());
        return false;
    }

    std::string firstSkin;
    if (numSkins > 0)
    {
        file.seek(offsetSkins);
        firstSkin = file.readString(64);
        const usize nul = firstSkin.find('\0');
        if (nul != std::string::npos)
            firstSkin.resize(nul);
    }

    std::vector<std::pair<s16, s16>> uvs(static_cast<usize>(numUV));
    file.seek(offsetUV);
    for (s32 i = 0; i < numUV; ++i)
    {
        const s16 u = file.readS16();
        const s16 v = file.readS16();
        uvs[static_cast<usize>(i)] = {u, v};
    }

    std::vector<Md2Triangle> triangles(static_cast<usize>(numTris));
    file.seek(offsetTris);
    for (Md2Triangle& tri : triangles)
    {
        for (u16& vi : tri.vertexIndex)
            vi = file.readU16();
        for (u16& ti : tri.uvIndex)
            ti = file.readU16();
    }

    // Dedup (vertexIndex, uvIndex) into one render vertex, remembering the
    // source MD2 vertex each came from for the per-frame position pass below
    // - MD2Loader.cpp:170-200. k runs 2,1,0 rather than 0,1,2: swizzling
    // (x,y,z)->(x,z,y) below to go from MD2's Z-up to this engine's Y-up
    // swaps two axes of a right-handed space, which flips handedness, so the
    // source winding has to flip too or every triangle ends up facing inward.
    std::unordered_map<VertexKey, u32, VertexKeyHash> vertexMap;
    std::vector<u16> sourceVertex;
    std::vector<u32> indices;
    for (const Md2Triangle& tri : triangles)
        for (s32 k = 2; k >= 0; --k)
        {
            const VertexKey key{tri.vertexIndex[static_cast<usize>(k)], tri.uvIndex[static_cast<usize>(k)]};
            auto it = vertexMap.find(key);
            u32 renderIndex;
            if (it == vertexMap.end())
            {
                renderIndex = static_cast<u32>(sourceVertex.size());
                vertexMap.emplace(key, renderIndex);
                sourceVertex.push_back(key.vertexIndex);
                outMesh.uvs.push_back(glm::vec2(static_cast<f32>(uvs[key.uvIndex].first) / static_cast<f32>(skinWidth),
                                                1.0f - static_cast<f32>(uvs[key.uvIndex].second) / static_cast<f32>(skinHeight)));
            }
            else
                renderIndex = it->second;
            indices.push_back(renderIndex);
        }

    const usize renderVertexCount = outMesh.uvs.size();

    // Frames: each vertex is a byte triple decompressed against a per-frame
    // scale/translate, then swizzled Z-up->Y-up - MD2Loader.cpp:202-229. The
    // MD2 normal-table index that follows each vertex is read and discarded;
    // normals are recomputed below from the render topology instead, exactly
    // as the reference does (it never trusts the 162-entry table either).
    outKeyframes.framePositions.assign(static_cast<usize>(numFrames), std::vector<glm::vec3>(renderVertexCount));
    std::vector<glm::vec3> rawFrame(static_cast<usize>(numVerts));
    file.seek(offsetFrames);
    for (s32 frame = 0; frame < numFrames; ++frame)
    {
        glm::vec3 scale, translate;
        scale.x = file.readF32();
        scale.y = file.readF32();
        scale.z = file.readF32();
        translate.x = file.readF32();
        translate.y = file.readF32();
        translate.z = file.readF32();
        file.readString(16); // frame name, e.g. "stand01" - unused, clips are convention not data

        for (s32 v = 0; v < numVerts; ++v)
        {
            const u8 x = file.readU8();
            const u8 y = file.readU8();
            const u8 z = file.readU8();
            file.readU8(); // precomputed normal-table index, unused
            const glm::vec3 position(static_cast<f32>(x) * scale.x + translate.x,
                                     static_cast<f32>(y) * scale.y + translate.y,
                                     static_cast<f32>(z) * scale.z + translate.z);
            rawFrame[static_cast<usize>(v)] = glm::vec3(position.x, position.z, position.y);
        }
        std::vector<glm::vec3>& framePositions = outKeyframes.framePositions[static_cast<usize>(frame)];
        for (usize i = 0; i < renderVertexCount; ++i)
            framePositions[i] = rawFrame[sourceVertex[i]];
    }

    outKeyframes.frameNormals.resize(static_cast<usize>(numFrames));
    for (s32 frame = 0; frame < numFrames; ++frame)
        computeFrameNormals(outKeyframes.framePositions[static_cast<usize>(frame)], indices,
                            outKeyframes.frameNormals[static_cast<usize>(frame)]);

    outMesh.positions = outKeyframes.framePositions[0];
    outMesh.normals = outKeyframes.frameNormals[0];
    outMesh.indices = std::move(indices);
    outMesh.tangents.assign(renderVertexCount, glm::vec4(1.0f, 0.0f, 0.0f, 1.0f));

    SubMesh submesh;
    submesh.indexOffset = 0;
    submesh.indexCount = static_cast<u32>(outMesh.indices.size());
    submesh.materialSlot = 0;
    // Bounds = union across every frame, not just frame 0 - MorphRenderer
    // deforms this mesh every frame via a dynamic vertex upload, so a
    // frame-0-only box either clips the animation or, up close, has the near
    // plane sweep past that one frame's box before the real geometry ever
    // draws (MD2Loader.cpp:248-259 and MD3Loader.cpp's identical comment).
    for (const std::vector<glm::vec3>& frame : outKeyframes.framePositions)
        for (const glm::vec3& position : frame)
            submesh.bounds.expand(position);
    outMesh.bounds = submesh.bounds;
    outMesh.submeshes.push_back(submesh);

    outMesh.materials.resize(1);
    outMesh.materialTextureFiles.resize(1);
    outMesh.materials[0].name = "default";
    outMesh.materials[0].nameHash = hashName(outMesh.materials[0].name.c_str());
    if (!firstSkin.empty())
        outMesh.materialTextureFiles[0] = resolveSkinFile(FileSystem::directoryOf(filename), firstSkin);

    Log::info("Md2Loader: '%s': %zu vertices, %zu triangles, %d frames", filename.c_str(),
              renderVertexCount, outMesh.indices.size() / 3, numFrames);
    return true;
}

} // namespace Radion
