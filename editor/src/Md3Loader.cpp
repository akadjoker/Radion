#include "PCH.h"

#include "Md3Loader.h"

#include "ByteArray.h"
#include "FileSystem.h"
#include "Hash.h"
#include "Mesh.h"
#include "MorphAnimation.h"

namespace Radion
{

namespace
{

constexpr s32 kMd3Ident = 860898377; // "IDP3"
constexpr s32 kMd3Version = 15;
constexpr f32 kTwoPi = 6.28318530717958647692f;

// MD3 is Z-up like MD2; the engine is Y-up. Same (x,z,y) swap MD2Loader
// uses, applied here to positions, tag origins, and each column of a tag's
// axis matrix - MD3Loader.cpp:16-19.
glm::vec3 zupToYup(const glm::vec3& v)
{
    return glm::vec3(v.x, v.z, v.y);
}

std::string readFixedString(ByteArray& in, usize length)
{
    std::string text = in.readString(length);
    const usize nul = text.find('\0');
    if (nul != std::string::npos)
        text.resize(nul);
    return text;
}

struct SurfaceInfo
{
    u32 base = 0;
    s32 numFrames = 0, numShaders = 0, numVerts = 0, numTris = 0;
    s32 offsetTris = 0, offsetShaders = 0, offsetST = 0, offsetXYZ = 0, offsetEnd = 0;
    std::string name;
};

// A surface's shader reference is a Quake III shader script name, not a file
// on disk - the closest thing to a texture reference an MD3 carries
// (MD3Loader.cpp:40-55's tryLoadSkin). Only the basename survives; the real
// directory is always this file's own, and the extension is found by
// probing disk rather than believed - an empty result leaves the slot for
// the author to fill in rather than converting with a guessed wrong path.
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

bool Md3Loader::load(const std::string& filename, MeshData& outMesh, MorphKeyframes& outKeyframes,
                     MorphTags& outTags)
{
    outMesh.clear();
    outKeyframes = MorphKeyframes();
    outTags = MorphTags();

    ByteArray file = FileSystem::getSingleton().readBinary(filename);
    if (file.empty())
    {
        Log::error("Md3Loader: could not open '%s'", filename.c_str());
        return false;
    }

    if (!file.canRead(11 * sizeof(s32) + 64))
    {
        Log::error("Md3Loader: '%s' is smaller than the MD3 header", filename.c_str());
        return false;
    }
    const s32 ident = file.readS32();
    const s32 version = file.readS32();
    readFixedString(file, 64); // model name, unused
    file.readS32();            // flags
    const s32 numFrames = file.readS32();
    const s32 numTags = file.readS32();
    const s32 numSurfaces = file.readS32();
    file.readS32(); // numSkins - obsolete field, MD3 skins live per-surface instead
    file.readS32(); // offsetFrames - frame bounds/origin/radius, unused (bounds recomputed below)
    const s32 offsetTags = file.readS32();
    const s32 offsetSurfaces = file.readS32();
    file.readS32(); // offsetEndHeader

    if (ident != kMd3Ident || version != kMd3Version || numFrames <= 0 || numSurfaces <= 0 ||
        offsetSurfaces <= 0)
    {
        Log::error("Md3Loader: '%s' failed MD3 header validation", filename.c_str());
        return false;
    }

    // Tags: numTags per frame, each {name[64], origin[3]f32, axis[3][3]f32}
    // - MD3Loader.cpp:116-176.
    if (numTags > 0)
    {
        file.seek(offsetTags);
        outTags.names.resize(static_cast<usize>(numTags));
        outTags.perFrame.assign(static_cast<usize>(numFrames), std::vector<MorphTagFrame>(static_cast<usize>(numTags)));
        for (s32 frame = 0; frame < numFrames; ++frame)
            for (s32 tag = 0; tag < numTags; ++tag)
            {
                const std::string name = readFixedString(file, 64);
                if (frame == 0)
                    outTags.names[static_cast<usize>(tag)] = name;

                glm::vec3 origin;
                origin.x = file.readF32();
                origin.y = file.readF32();
                origin.z = file.readF32();

                glm::vec3 raw[3];
                for (glm::vec3& row : raw)
                {
                    row.x = file.readF32();
                    row.y = file.readF32();
                    row.z = file.readF32();
                }
                // axis[3] are the tag's local basis vectors expressed in
                // parent space as columns, not rows (MD3Loader.cpp:142-166) -
                // reproduced here as the same column swap plus swizzle: c1
                // takes raw[2], c2 takes raw[1].
                const glm::vec3 c0 = zupToYup(raw[0]);
                const glm::vec3 c1 = zupToYup(raw[2]);
                const glm::vec3 c2 = zupToYup(raw[1]);

                MorphTagFrame& tagFrame = outTags.perFrame[static_cast<usize>(frame)][static_cast<usize>(tag)];
                tagFrame.origin = zupToYup(origin);
                tagFrame.rotation = glm::quat_cast(glm::mat3(c0, c1, c2));
            }
    }

    // Surfaces, chained by each one's own offsetEnd - MD3Loader.cpp:178-216.
    std::vector<SurfaceInfo> surfaces;
    usize totalVerts = 0, totalIndices = 0;
    u32 offset = static_cast<u32>(offsetSurfaces);
    for (s32 i = 0; i < numSurfaces; ++i)
    {
        file.seek(offset);
        if (!file.canRead(11 * sizeof(s32) + 64))
        {
            Log::error("Md3Loader: '%s' truncated surface header", filename.c_str());
            return false;
        }
        SurfaceInfo info;
        info.base = offset;
        const s32 surfaceIdent = file.readS32();
        info.name = readFixedString(file, 64);
        file.readS32(); // surface flags
        info.numFrames = file.readS32();
        info.numShaders = file.readS32();
        info.numVerts = file.readS32();
        info.numTris = file.readS32();
        info.offsetTris = file.readS32();
        info.offsetShaders = file.readS32();
        info.offsetST = file.readS32();
        info.offsetXYZ = file.readS32();
        info.offsetEnd = file.readS32();
        if (surfaceIdent != kMd3Ident || info.numFrames != numFrames || info.numVerts <= 0 ||
            info.numTris <= 0 || info.offsetEnd <= 0)
        {
            Log::error("Md3Loader: '%s' has a malformed surface", filename.c_str());
            return false;
        }
        surfaces.push_back(info);
        totalVerts += static_cast<usize>(info.numVerts);
        totalIndices += static_cast<usize>(info.numTris) * 3u;
        offset += static_cast<u32>(info.offsetEnd);
    }
    if (totalVerts == 0 || totalIndices == 0)
    {
        Log::error("Md3Loader: '%s' has no geometry", filename.c_str());
        return false;
    }

    outMesh.uvs.resize(totalVerts);
    outMesh.tangents.assign(totalVerts, glm::vec4(1.0f, 0.0f, 0.0f, 1.0f));
    outMesh.indices.reserve(totalIndices);
    outKeyframes.framePositions.assign(static_cast<usize>(numFrames), std::vector<glm::vec3>(totalVerts));
    outKeyframes.frameNormals.assign(static_cast<usize>(numFrames), std::vector<glm::vec3>(totalVerts));

    const std::string directory = FileSystem::directoryOf(filename);
    outMesh.materials.resize(surfaces.size());
    outMesh.materialTextureFiles.resize(surfaces.size());

    usize vertexBase = 0;
    for (usize s = 0; s < surfaces.size(); ++s)
    {
        const SurfaceInfo& info = surfaces[s];

        std::string shader;
        if (info.numShaders > 0)
        {
            file.seek(info.base + static_cast<u32>(info.offsetShaders));
            shader = readFixedString(file, 64);
        }

        file.seek(info.base + static_cast<u32>(info.offsetST));
        for (s32 v = 0; v < info.numVerts; ++v)
        {
            glm::vec2 uv;
            uv.x = file.readF32();
            uv.y = file.readF32();
            outMesh.uvs[vertexBase + static_cast<usize>(v)] = uv;
        }

        file.seek(info.base + static_cast<u32>(info.offsetTris));
        for (s32 t = 0; t < info.numTris; ++t)
        {
            const s32 a = file.readS32();
            const s32 b = file.readS32();
            const s32 c = file.readS32();
            outMesh.indices.push_back(static_cast<u32>(vertexBase + static_cast<usize>(a)));
            outMesh.indices.push_back(static_cast<u32>(vertexBase + static_cast<usize>(b)));
            outMesh.indices.push_back(static_cast<u32>(vertexBase + static_cast<usize>(c)));
        }

        file.seek(info.base + static_cast<u32>(info.offsetXYZ));
        for (s32 frame = 0; frame < numFrames; ++frame)
            for (s32 v = 0; v < info.numVerts; ++v)
            {
                const s16 sx = file.readS16();
                const s16 sy = file.readS16();
                const s16 sz = file.readS16();
                const glm::vec3 position(static_cast<f32>(sx) / 64.0f, static_cast<f32>(sy) / 64.0f,
                                         static_cast<f32>(sz) / 64.0f);
                const u8 lat = file.readU8();
                const u8 lng = file.readU8();
                const f32 la = static_cast<f32>(lat) * (kTwoPi / 255.0f);
                const f32 ln = static_cast<f32>(lng) * (kTwoPi / 255.0f);
                const glm::vec3 normal(std::cos(la) * std::sin(ln), std::sin(la) * std::sin(ln), std::cos(ln));
                outKeyframes.framePositions[static_cast<usize>(frame)][vertexBase + static_cast<usize>(v)] =
                    zupToYup(position);
                outKeyframes.frameNormals[static_cast<usize>(frame)][vertexBase + static_cast<usize>(v)] =
                    zupToYup(normal);
            }

        const std::string& skinReference = shader.empty() ? info.name : shader;
        Material& material = outMesh.materials[s];
        material.name = skinReference.empty() ? "default" : skinReference;
        material.nameHash = hashName(material.name.c_str());
        if (!skinReference.empty())
            outMesh.materialTextureFiles[s] = resolveSkinFile(directory, skinReference);

        vertexBase += static_cast<usize>(info.numVerts);
    }

    outMesh.positions = outKeyframes.framePositions[0];
    outMesh.normals = outKeyframes.frameNormals[0];

    // Bounds = union across every frame, not just frame 0 - same reasoning
    // as Md2Loader, MD3Loader.cpp:297-310.
    AABB allFramesBounds;
    for (const std::vector<glm::vec3>& frame : outKeyframes.framePositions)
        for (const glm::vec3& position : frame)
            allFramesBounds.expand(position);
    outMesh.bounds = allFramesBounds;

    u32 indexStart = 0;
    for (usize s = 0; s < surfaces.size(); ++s)
    {
        SubMesh submesh;
        submesh.indexOffset = indexStart;
        submesh.indexCount = static_cast<u32>(surfaces[s].numTris) * 3u;
        submesh.materialSlot = static_cast<u32>(s);
        submesh.bounds = allFramesBounds;
        outMesh.submeshes.push_back(submesh);
        indexStart += submesh.indexCount;
    }

    Log::info("Md3Loader: '%s': %zu vertices, %zu triangles, %d frames, %zu surfaces, %d tags",
              filename.c_str(), totalVerts, totalIndices / 3, numFrames, surfaces.size(), numTags);
    return true;
}

} // namespace Radion
