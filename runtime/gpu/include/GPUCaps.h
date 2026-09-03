#ifndef RADION_GPU_CAPS_H
#define RADION_GPU_CAPS_H

#include "Types.h"

namespace Radion
{

// What the driver on this machine actually offers. Filled once after the
// context is current; everything else in gpu/ reads it instead of asking GL.
struct GPUCaps
{
    char vendor[128] = {};
    char renderer[192] = {};
    char version[128] = {};
    char glsl[96] = {};

    s32 versionMajor = 0;
    s32 versionMinor = 0;

    // Beyond the 4.5 core floor: present or not, the engine keeps working.
    bool indirectParameters = false; // glMultiDrawElementsIndirectCount
    bool anisotropicFilter = false;
    bool bindlessTexture = false;
    bool shaderDrawParameters = false;

    u32 maxTextureSize = 0;
    u32 maxTextureLayers = 0;
    u32 maxTexture3DSize = 0;
    u32 maxCubeMapSize = 0;
    u32 maxTextureUnits = 0;
    u32 maxColorAttachments = 0;
    u32 maxDrawBuffers = 0;
    u32 maxSamples = 0;
    f32 maxAnisotropy = 1.0f;

    u32 maxUniformBindings = 0;
    u32 maxUniformBlockSize = 0;
    u32 uniformOffsetAlignment = 0;
    u32 maxStorageBindings = 0;
    u32 maxStorageBlockSize = 0;
    u32 storageOffsetAlignment = 0;

    u32 maxComputeGroupCount[3] = {};
    u32 maxComputeGroupSize[3] = {};
    u32 maxComputeInvocations = 0;
    u32 maxComputeSharedMemory = 0;

    u32 maxVertexAttribs = 0;
    u32 maxVaryings = 0;
};

// Fills caps and returns false when the context is below the 4.5 core floor.
// Needs a current context.
bool queryGPUCaps(GPUCaps& caps);

void logGPUCaps(const GPUCaps& caps);

} // namespace Radion

#endif // RADION_GPU_CAPS_H
