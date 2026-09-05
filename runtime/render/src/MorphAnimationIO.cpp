#include "PCH.h"

#include "MorphAnimationIO.h"

#include "ByteArray.h"
#include "FileSystem.h"
#include "MorphAnimation.h"
#include "RadionFormat.h"

namespace Radion
{

namespace
{

// VertexFrameFormat mirrors MORPH_ANIMATION_PLAN.md 6.1's `format` byte -
// 0 stores each position/normal as three native f32; 1 (not implemented
// yet) is the int16-quantized form the plan reserves the field for, so
// adding it later only means a new case here, not a version bump.
enum class VertexFrameFormat : u8
{
    Float32 = 0,
    Int16Quantized = 1
};

bool readVec3(AssetFormat::Reader& reader, glm::vec3& value)
{
    return reader.readF32(value.x) && reader.readF32(value.y) && reader.readF32(value.z);
}

void writeVec3(AssetFormat::Writer& writer, const glm::vec3& value)
{
    writer.writeF32(value.x);
    writer.writeF32(value.y);
    writer.writeF32(value.z);
}

// The exact 24-byte record VFRM packs per vertex per frame (position then
// normal, no padding: both members are three tightly-packed f32) - what
// makes a whole frame one bytes() call instead of six floats parsed per
// vertex, the "load is a memcpy" goal MORPH_ANIMATION_PLAN.md 6.1 asks for.
struct VertexFrameRecord
{
    glm::vec3 position;
    glm::vec3 normal;
};
static_assert(sizeof(VertexFrameRecord) == sizeof(f32) * 6, "VertexFrameRecord must be tightly packed");

bool readQuat(AssetFormat::Reader& reader, glm::quat& value)
{
    return reader.readF32(value.x) && reader.readF32(value.y) && reader.readF32(value.z) &&
           reader.readF32(value.w);
}

void writeQuat(AssetFormat::Writer& writer, const glm::quat& value)
{
    writer.writeF32(value.x);
    writer.writeF32(value.y);
    writer.writeF32(value.z);
    writer.writeF32(value.w);
}

// Guards against a corrupt/hostile frameCount * vertexCount overflowing
// before it ever reaches a resize() - the same reasoning RadionMeshImporter's
// own recordsFit() comment gives for not trusting count * size directly.
bool frameBlockFits(u64 frameCount, u64 vertexCount, u64 bytesPerVertex, u64 remaining)
{
    if (frameCount == 0 || vertexCount == 0)
        return false;
    if (frameCount > remaining || vertexCount > remaining)
        return false;
    const u64 verticesTotal = frameCount * vertexCount;
    if (verticesTotal / frameCount != vertexCount)
        return false; // overflowed
    const u64 bytesTotal = verticesTotal * bytesPerVertex;
    if (bytesTotal / bytesPerVertex != verticesTotal)
        return false; // overflowed
    return bytesTotal <= remaining;
}

bool readVertexFrames(AssetFormat::Reader& reader, MorphKeyframes& keyframes)
{
    u32 frameCount = 0;
    u32 vertexCount = 0;
    u8 format = 0;
    u8 pad[3] = {0, 0, 0};
    if (!reader.readU32(frameCount) || !reader.readU32(vertexCount) || !reader.readU8(format) ||
        !reader.bytes(pad, sizeof(pad)))
        return false;
    if (format != static_cast<u8>(VertexFrameFormat::Float32))
        return false; // Int16Quantized has no reader yet - see the plan's own note

    if (!frameBlockFits(frameCount, vertexCount, sizeof(VertexFrameRecord), reader.remaining()))
        return false;

    keyframes.framePositions.assign(frameCount, std::vector<glm::vec3>(vertexCount));
    keyframes.frameNormals.assign(frameCount, std::vector<glm::vec3>(vertexCount));
    std::vector<VertexFrameRecord> record(vertexCount);
    for (u32 frame = 0; frame < frameCount; ++frame)
    {
        if (!reader.bytes(record.data(), record.size() * sizeof(VertexFrameRecord)))
            return false;
        std::vector<glm::vec3>& positions = keyframes.framePositions[frame];
        std::vector<glm::vec3>& normals = keyframes.frameNormals[frame];
        for (u32 vertex = 0; vertex < vertexCount; ++vertex)
        {
            positions[vertex] = record[vertex].position;
            normals[vertex] = record[vertex].normal;
        }
    }
    return true;
}

void writeVertexFrames(AssetFormat::Writer& writer, const MorphKeyframes& keyframes)
{
    const u32 frameCount = keyframes.frameCount();
    const u32 vertexCount = static_cast<u32>(keyframes.vertexCount());
    writer.writeU32(frameCount);
    writer.writeU32(vertexCount);
    writer.writeU8(static_cast<u8>(VertexFrameFormat::Float32));
    const u8 pad[3] = {0, 0, 0};
    writer.bytes(pad, sizeof(pad));

    std::vector<VertexFrameRecord> record(vertexCount);
    for (u32 frame = 0; frame < frameCount; ++frame)
    {
        const std::vector<glm::vec3>& positions = keyframes.framePositions[frame];
        const bool hasNormals = frame < keyframes.frameNormals.size();
        for (u32 vertex = 0; vertex < vertexCount; ++vertex)
        {
            record[vertex].position = positions[vertex];
            record[vertex].normal = hasNormals ? keyframes.frameNormals[frame][vertex]
                                               : glm::vec3(0.0f, 1.0f, 0.0f);
        }
        writer.bytes(record.data(), record.size() * sizeof(VertexFrameRecord));
    }
}

bool readTags(AssetFormat::Reader& reader, MorphTags& tags)
{
    u32 tagCount = 0;
    u32 frameCount = 0;
    if (!reader.readU32(tagCount) || !reader.readU32(frameCount))
        return false;
    if (tagCount > 65535 || frameCount > 1000000)
        return false;

    tags.names.resize(tagCount);
    for (u32 tag = 0; tag < tagCount; ++tag)
        if (!reader.string(tags.names[tag]))
            return false;

    const u64 tagStride = tagCount > 0 ? tagCount : 1;
    if (!frameBlockFits(frameCount, tagStride, sizeof(glm::vec3) + sizeof(glm::quat), reader.remaining()))
        return false;

    tags.perFrame.assign(frameCount, std::vector<MorphTagFrame>(tagCount));
    for (u32 frame = 0; frame < frameCount; ++frame)
    {
        std::vector<MorphTagFrame>& frameTags = tags.perFrame[frame];
        for (u32 tag = 0; tag < tagCount; ++tag)
            if (!readVec3(reader, frameTags[tag].origin) || !readQuat(reader, frameTags[tag].rotation))
                return false;
    }
    return true;
}

void writeTags(AssetFormat::Writer& writer, const MorphTags& tags)
{
    const u32 tagCount = static_cast<u32>(tags.names.size());
    const u32 frameCount = static_cast<u32>(tags.perFrame.size());
    writer.writeU32(tagCount);
    writer.writeU32(frameCount);
    for (const std::string& name : tags.names)
        writer.string(name);

    for (u32 frame = 0; frame < frameCount; ++frame)
    {
        const std::vector<MorphTagFrame>& frameTags = tags.perFrame[frame];
        for (u32 tag = 0; tag < tagCount; ++tag)
        {
            writeVec3(writer, frameTags[tag].origin);
            writeQuat(writer, frameTags[tag].rotation);
        }
    }
}

bool readClips(AssetFormat::Reader& reader, std::vector<MorphClip>& clips)
{
    u32 clipCount = 0;
    if (!reader.readU32(clipCount) || clipCount > 65535)
        return false;

    clips.resize(clipCount);
    for (u32 i = 0; i < clipCount; ++i)
    {
        MorphClip& clip = clips[i];
        u8 loop = 0;
        if (!reader.string(clip.name) || !reader.readS32(clip.first) || !reader.readS32(clip.last) ||
            !reader.readF32(clip.fps) || !reader.readU8(loop))
            return false;
        clip.loop = loop != 0;
    }
    return true;
}

void writeClips(AssetFormat::Writer& writer, const std::vector<MorphClip>& clips)
{
    writer.writeU32(static_cast<u32>(clips.size()));
    for (const MorphClip& clip : clips)
    {
        writer.string(clip.name);
        writer.writeS32(clip.first);
        writer.writeS32(clip.last);
        writer.writeF32(clip.fps);
        writer.writeU8(clip.loop ? 1 : 0);
    }
}

} // namespace

bool RadionMorphAnimationIO::loadMorphAnimation(const std::string& filename, MorphKeyframes& keyframes,
                                                MorphTags& tags, std::vector<MorphClip>& clips)
{
    ByteArray data = FileSystem::getSingleton().readBinary(filename);
    if (data.empty())
        return false;

    AssetFormat::Reader reader(data);
    if (!reader.header(AssetFormat::MorphAnimationMagic))
        return false;

    MorphKeyframes loadedKeyframes;
    MorphTags loadedTags;
    std::vector<MorphClip> loadedClips;
    bool foundFrames = false;

    AssetFormat::ChunkHeader chunk;
    while (reader.remaining() >= 12 && reader.next(chunk))
    {
        if (!reader.enter(chunk))
            return false;
        if (chunk.id == AssetFormat::VertexFrames)
        {
            if (!readVertexFrames(reader, loadedKeyframes))
                return false;
            foundFrames = true;
        }
        else if (chunk.id == AssetFormat::Tags)
        {
            if (!readTags(reader, loadedTags))
                return false;
        }
        else if (chunk.id == AssetFormat::Clip)
        {
            if (!readClips(reader, loadedClips))
                return false;
        }
        reader.leave();
    }
    if (!foundFrames)
        return false;

    keyframes = std::move(loadedKeyframes);
    tags = std::move(loadedTags);
    clips = std::move(loadedClips);
    return true;
}

bool RadionMorphAnimationIO::saveMorphAnimation(const std::string& filename,
                                                const MorphKeyframes& keyframes, const MorphTags& tags,
                                                const std::vector<MorphClip>& clips)
{
    if (keyframes.frameCount() == 0 || keyframes.vertexCount() == 0)
        return false;

    ByteArray data;
    AssetFormat::Writer writer(data);
    writer.header(AssetFormat::MorphAnimationMagic);

    u64 chunk = writer.beginChunk(AssetFormat::VertexFrames);
    writeVertexFrames(writer, keyframes);
    writer.endChunk(chunk);

    if (!tags.empty())
    {
        chunk = writer.beginChunk(AssetFormat::Tags);
        writeTags(writer, tags);
        writer.endChunk(chunk);
    }

    if (!clips.empty())
    {
        chunk = writer.beginChunk(AssetFormat::Clip);
        writeClips(writer, clips);
        writer.endChunk(chunk);
    }

    return FileSystem::getSingleton().writeBinary(filename, data);
}

} // namespace Radion
