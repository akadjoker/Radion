#include "PCH.h"
#include "MiniRenderer.h"
#include "Engine.h"
#include "Log.h"
#include "Mesh.h"

#include <glad.h>
#include <glm/gtc/type_ptr.hpp>
#include <cmath>

using namespace Radion;

namespace
{

enum MiniUniform : GLint
{
    UniformModel = 0,
    UniformView = 1,
    UniformProjection = 2,
    UniformNormalMatrix = 3,
    UniformDebugView = 4,
    UniformFacetedShading = 5,
    UniformUnlit = 6,
    UniformLightDirection = 7,
    UniformLightIntensity = 8,
    UniformAmbientColor = 9,
    UniformAmbientIntensity = 10,
    UniformCameraPos = 11,
    UniformShadingMode = 12,
    UniformAlpha = 13,
    UniformTint = 14,
    UniformPointPass = 15,
    UniformPointColor = 16,
    UniformSelectedPointColor = 17,
    UniformBonePalette = 32
};

const char* kMiniVertexShader = R"glsl(
#version 450 core

layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aTexCoord;
layout(location = 3) in vec4 aTangent;
layout(location = 4) in vec4 aJoints;
layout(location = 5) in vec4 aWeights;
layout(location = 6) in float aSelected;

layout(location = 0) uniform mat4 uModel;
layout(location = 1) uniform mat4 uView;
layout(location = 2) uniform mat4 uProjection;
layout(location = 3) uniform mat3 uNormalMatrix;
layout(location = 32) uniform mat4 uBonePalette[128]; // kMiniRendererMaxBones, matched in MiniRenderer.h

out VS_OUT {
    vec3 positionWS;
    vec3 normalWS;
    flat vec3 flatNormalWS; // provoking vertex's normal - per-face, no extra data
    vec2 texCoord;
    mat3 TBN;
    flat float selected;
} vs_out;

void main()
{
    mat4 skin = uBonePalette[int(aJoints.x)] * aWeights.x
              + uBonePalette[int(aJoints.y)] * aWeights.y
              + uBonePalette[int(aJoints.z)] * aWeights.z
              + uBonePalette[int(aJoints.w)] * aWeights.w;
    mat3 skinNormal = mat3(skin);

    vec3 skinnedPos = vec3(skin * vec4(aPosition, 1.0));
    vec3 skinnedNormal = normalize(skinNormal * aNormal);
    vec3 skinnedTangent = normalize(skinNormal * aTangent.xyz);

    vs_out.positionWS = vec3(uModel * vec4(skinnedPos, 1.0));
    vs_out.normalWS = normalize(uNormalMatrix * skinnedNormal);
    vs_out.flatNormalWS = vs_out.normalWS;
    vs_out.texCoord = aTexCoord;

    vec3 N = vs_out.normalWS;
    vec3 T = normalize(uNormalMatrix * skinnedTangent);
    T = normalize(T - dot(T, N) * N);
    vec3 B = cross(N, T) * aTangent.w;
    vs_out.TBN = mat3(T, B, N);
    vs_out.selected = aSelected;

    gl_Position = uProjection * uView * vec4(vs_out.positionWS, 1.0);
}
)glsl";

const char* kMiniFragmentShader = R"glsl(
#version 450 core

in VS_OUT {
    vec3 positionWS;
    vec3 normalWS;
    flat vec3 flatNormalWS;
    vec2 texCoord;
    mat3 TBN;
    flat float selected;
} fs_in;

out vec4 outColor;

layout(location = 4) uniform int uDebugView; // 0 = off, 1 = normals, 2 = tangents, 3 = uvs
layout(location = 5) uniform bool uFacetedShading;
layout(location = 6) uniform bool uUnlit;

layout(binding = 0) uniform sampler2D uAlbedoMap;
layout(binding = 1) uniform sampler2D uNormalMap;
layout(binding = 2) uniform sampler2D uRoughnessMap;
layout(binding = 3) uniform sampler2D uMetallicMap;

layout(location = 7) uniform vec3 uLightDirection;
layout(location = 8) uniform float uLightIntensity;
layout(location = 9) uniform vec3 uAmbientColor;
layout(location = 10) uniform float uAmbientIntensity;
layout(location = 11) uniform vec3 uCameraPos;

layout(location = 12) uniform int uShadingMode; // 0 = solid (N.L only), 1 = textured (full PBR)
layout(location = 13) uniform float uAlpha;
layout(location = 14) uniform vec3 uTint;

layout(location = 15) uniform bool uPointPass; // the GL_POINTS overlay: flat colour, selection aware
layout(location = 16) uniform vec3 uPointColor;
layout(location = 17) uniform vec3 uSelectedPointColor;

const float PI = 3.14159265359;

vec3 fresnelSchlick(float cosTheta, vec3 F0)
{
    return F0 + (1.0 - F0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

float distributionGGX(vec3 N, vec3 H, float roughness)
{
    float a = roughness * roughness;
    float a2 = a * a;
    float NdotH = max(dot(N, H), 0.0);
    float NdotH2 = NdotH * NdotH;
    float denom = (NdotH2 * (a2 - 1.0) + 1.0);
    return a2 / (PI * denom * denom);
}

float geometrySchlickGGX(float NdotV, float roughness)
{
    float r = (roughness + 1.0);
    float k = (r * r) / 8.0;
    return NdotV / (NdotV * (1.0 - k) + k);
}

float geometrySmith(vec3 N, vec3 V, vec3 L, float roughness)
{
    float NdotV = max(dot(N, V), 0.0);
    float NdotL = max(dot(N, L), 0.0);
    return geometrySchlickGGX(NdotV, roughness) * geometrySchlickGGX(NdotL, roughness);
}

void main()
{
    if (uPointPass)
    {
        outColor = vec4(fs_in.selected > 0.5 ? uSelectedPointColor : uPointColor, 1.0);
        return;
    }

    vec3 shadingNormal = normalize(uFacetedShading ? fs_in.flatNormalWS : fs_in.normalWS);

    if (uDebugView == 1)
    {
        outColor = vec4(shadingNormal * 0.5 + 0.5, 1.0);
        return;
    }
    if (uDebugView == 2)
    {
        outColor = vec4(normalize(fs_in.TBN[0]) * 0.5 + 0.5, 1.0);
        return;
    }
    if (uDebugView == 3)
    {
        outColor = vec4(fract(fs_in.texCoord), 0.0, 1.0);
        return;
    }

    vec3 color;

    if (uUnlit)
    {
        color = uTint;
    }
    else if (uShadingMode == 0)
    {
        // Solid preview: face/vertex normal lit with N.L only, no texture
        // fetches and no BRDF - the cheap path multi-viewport playback wants.
        float NdotL = max(dot(shadingNormal, normalize(-uLightDirection)), 0.0);
        color = uTint * (uAmbientColor * uAmbientIntensity + NdotL * uLightIntensity);
    }
    else
    {
        vec3 albedo = pow(texture(uAlbedoMap, fs_in.texCoord).rgb, vec3(2.2)) * uTint;
        float roughness = clamp(texture(uRoughnessMap, fs_in.texCoord).r, 0.05, 1.0);
        float metallic = texture(uMetallicMap, fs_in.texCoord).r;

        vec3 normalSample = texture(uNormalMap, fs_in.texCoord).rgb * 2.0 - 1.0;
        vec3 N = normalize(fs_in.TBN * normalSample);

        vec3 V = normalize(uCameraPos - fs_in.positionWS);
        vec3 L = normalize(-uLightDirection);
        vec3 H = normalize(V + L);

        vec3 F0 = mix(vec3(0.04), albedo, metallic);
        vec3 F = fresnelSchlick(max(dot(H, V), 0.0), F0);

        float NDF = distributionGGX(N, H, roughness);
        float G = geometrySmith(N, V, L, roughness);
        vec3 kD = (vec3(1.0) - F) * (1.0 - metallic);

        float denom = 4.0 * max(dot(N, V), 0.0) * max(dot(N, L), 0.0) + 0.0001;
        vec3 specular = (NDF * G * F) / denom;

        float NdotL = max(dot(N, L), 0.0);
        vec3 Lo = (kD * albedo / PI + specular) * uLightIntensity * NdotL;
        vec3 ambient = uAmbientColor * albedo * uAmbientIntensity;

        color = ambient + Lo;
    }

    color = color / (color + vec3(1.0));
    color = pow(color, vec3(1.0 / 2.2));

    outColor = vec4(color, uAlpha);
}
)glsl";

struct MiniVertex
{
    glm::vec3 position;
    glm::vec3 normal;
    glm::vec2 uv;
    glm::vec4 tangent;
    glm::vec4 joints;
    glm::vec4 weights;
};

glm::vec3 colorForSubmesh(u32 index)
{
    const f32 hue = std::fmod(static_cast<f32>(index) * 0.6180339887f, 1.0f);
    const f32 h6 = hue * 6.0f;
    const f32 x = 1.0f - std::fabs(std::fmod(h6, 2.0f) - 1.0f);
    if (h6 < 1.0f)
        return glm::vec3(1.0f, x, 0.0f);
    if (h6 < 2.0f)
        return glm::vec3(x, 1.0f, 0.0f);
    if (h6 < 3.0f)
        return glm::vec3(0.0f, 1.0f, x);
    if (h6 < 4.0f)
        return glm::vec3(0.0f, x, 1.0f);
    if (h6 < 5.0f)
        return glm::vec3(x, 0.0f, 1.0f);
    return glm::vec3(1.0f, 0.0f, x);
}

// The GL id to bind for one material slot, or `fallback` when there is no
// material (mesh has no submeshes/materials at all) or the slot itself was
// never assigned a texture.
GLuint resolveSlotTexture(const Material* material, MaterialSlot slot, GLuint fallback)
{
    if (!material || !material->textures[slot].texture.valid())
        return fallback;
    return GPU::getSingleton().nativeTextureId(material->textures[slot].texture);
}

void bindMaterialTextures(const Material* material, GLuint whiteTexture, GLuint flatNormalTexture)
{
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, resolveSlotTexture(material, SlotAlbedo, whiteTexture));
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, resolveSlotTexture(material, SlotNormal, flatNormalTexture));
    glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_2D, resolveSlotTexture(material, SlotSurface, whiteTexture));
    glActiveTexture(GL_TEXTURE3);
    glBindTexture(GL_TEXTURE_2D, resolveSlotTexture(material, SlotEmissive, whiteTexture));
}

const Material* materialForSubmesh(const MeshData& mesh, u32 submeshIndex)
{
    if (submeshIndex >= mesh.submeshes.size())
        return nullptr;
    const u32 slot = mesh.submeshes[submeshIndex].materialSlot;
    return slot < mesh.materials.size() ? &mesh.materials[slot] : nullptr;
}

} // namespace

MiniRenderer::MiniRenderer(Engine& engine)
    : mEngine(engine)
{
}

MiniRenderer::~MiniRenderer()
{
    shutdown();
}

bool MiniRenderer::initialize()
{
    if (!compileShaders())
        return false;
    if (!createDefaultTextures())
        return false;

    glGenVertexArrays(1, &mVAO);
    glGenBuffers(1, &mVBO);
    glGenBuffers(1, &mSelectionVBO);
    glGenBuffers(1, &mEBO);

    return true;
}

void MiniRenderer::shutdown()
{
    destroyBuffers();

    if (mWhiteTexture)
    {
        glDeleteTextures(1, &mWhiteTexture);
        mWhiteTexture = 0;
    }
    if (mFlatNormalTexture)
    {
        glDeleteTextures(1, &mFlatNormalTexture);
        mFlatNormalTexture = 0;
    }
    if (mShaderProgram)
    {
        glDeleteProgram(mShaderProgram);
        mShaderProgram = 0;
    }
}

void MiniRenderer::invalidate()
{
    mUploadedMesh = nullptr;
}

void MiniRenderer::destroyBuffers()
{
    if (mVAO)
    {
        glDeleteVertexArrays(1, &mVAO);
        mVAO = 0;
    }
    if (mSelectionVBO)
    {
        glDeleteBuffers(1, &mSelectionVBO);
        mSelectionVBO = 0;
        mSelectionCapacity = 0;
    }
    if (mVBO)
    {
        glDeleteBuffers(1, &mVBO);
        mVBO = 0;
    }
    if (mEBO)
    {
        glDeleteBuffers(1, &mEBO);
        mEBO = 0;
    }
    mUploadedMesh = nullptr;
    mIndexCount = 0;
}

bool MiniRenderer::createDefaultTextures()
{
    const u8 white[4] = {255, 255, 255, 255};
    glGenTextures(1, &mWhiteTexture);
    glBindTexture(GL_TEXTURE_2D, mWhiteTexture);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, white);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);

    const u8 flatNormal[4] = {128, 128, 255, 255};
    glGenTextures(1, &mFlatNormalTexture);
    glBindTexture(GL_TEXTURE_2D, mFlatNormalTexture);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, flatNormal);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);

    glBindTexture(GL_TEXTURE_2D, 0);
    return mWhiteTexture != 0 && mFlatNormalTexture != 0;
}

bool MiniRenderer::compileShaders()
{
    GLuint vertexShader = glCreateShader(GL_VERTEX_SHADER);
    glShaderSource(vertexShader, 1, &kMiniVertexShader, nullptr);
    glCompileShader(vertexShader);

    int success;
    char infoLog[512];
    glGetShaderiv(vertexShader, GL_COMPILE_STATUS, &success);
    if (!success)
    {
        glGetShaderInfoLog(vertexShader, 512, nullptr, infoLog);
        Log::error("MiniRenderer: vertex shader compilation failed: %s", infoLog);
        glDeleteShader(vertexShader);
        return false;
    }

    GLuint fragmentShader = glCreateShader(GL_FRAGMENT_SHADER);
    glShaderSource(fragmentShader, 1, &kMiniFragmentShader, nullptr);
    glCompileShader(fragmentShader);

    glGetShaderiv(fragmentShader, GL_COMPILE_STATUS, &success);
    if (!success)
    {
        glGetShaderInfoLog(fragmentShader, 512, nullptr, infoLog);
        Log::error("MiniRenderer: fragment shader compilation failed: %s", infoLog);
        glDeleteShader(vertexShader);
        glDeleteShader(fragmentShader);
        return false;
    }

    mShaderProgram = glCreateProgram();
    glAttachShader(mShaderProgram, vertexShader);
    glAttachShader(mShaderProgram, fragmentShader);
    glLinkProgram(mShaderProgram);

    glGetProgramiv(mShaderProgram, GL_LINK_STATUS, &success);
    if (!success)
    {
        glGetProgramInfoLog(mShaderProgram, 512, nullptr, infoLog);
        Log::error("MiniRenderer: shader program linking failed: %s", infoLog);
        glDeleteShader(vertexShader);
        glDeleteShader(fragmentShader);
        glDeleteProgram(mShaderProgram);
        mShaderProgram = 0;
        return false;
    }

    glDeleteShader(vertexShader);
    glDeleteShader(fragmentShader);

    return true;
}

void MiniRenderer::uploadMesh(const MeshData& mesh)
{
    const usize vertexCount = mesh.vertexCount();

    std::vector<MiniVertex> vertices(vertexCount);
    for (usize v = 0; v < vertexCount; ++v)
    {
        vertices[v].position = mesh.positions[v];
        vertices[v].normal = v < mesh.normals.size() ? mesh.normals[v] : glm::vec3(0.0f, 1.0f, 0.0f);
        vertices[v].uv = v < mesh.uvs.size() ? mesh.uvs[v] : glm::vec2(0.0f);
        vertices[v].tangent = v < mesh.tangents.size() ? mesh.tangents[v] : glm::vec4(1.0f, 0.0f, 0.0f, 1.0f);

        if (v < mesh.skin.size())
        {
            const MeshSkinVertex& skin = mesh.skin[v];
            vertices[v].joints = glm::vec4(skin.joints[0], skin.joints[1], skin.joints[2], skin.joints[3]);
            vertices[v].weights = skin.weights;
        }
        else
        {
            vertices[v].joints = glm::vec4(0.0f);
            vertices[v].weights = glm::vec4(1.0f, 0.0f, 0.0f, 0.0f);
        }
    }

    glBindVertexArray(mVAO);

    glBindBuffer(GL_ARRAY_BUFFER, mVBO);
    glBufferData(GL_ARRAY_BUFFER, vertices.size() * sizeof(MiniVertex), vertices.data(), GL_STATIC_DRAW);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, mEBO);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, mesh.indices.size() * sizeof(u32), mesh.indices.data(), GL_STATIC_DRAW);

    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(MiniVertex), (void*)offsetof(MiniVertex, position));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(MiniVertex), (void*)offsetof(MiniVertex, normal));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(MiniVertex), (void*)offsetof(MiniVertex, uv));
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, sizeof(MiniVertex), (void*)offsetof(MiniVertex, tangent));
    glEnableVertexAttribArray(4);
    glVertexAttribPointer(4, 4, GL_FLOAT, GL_FALSE, sizeof(MiniVertex), (void*)offsetof(MiniVertex, joints));
    glEnableVertexAttribArray(5);
    glVertexAttribPointer(5, 4, GL_FLOAT, GL_FALSE, sizeof(MiniVertex), (void*)offsetof(MiniVertex, weights));

    // A stream of its own, so selecting a vertex re-uploads one byte per
    // vertex instead of the whole interleaved geometry. Sized and zeroed with
    // the mesh: a fresh mesh starts with nothing selected.
    glBindBuffer(GL_ARRAY_BUFFER, mSelectionVBO);
    const std::vector<u8> cleared(vertexCount, 0);
    glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(vertexCount), cleared.data(),
                 GL_DYNAMIC_DRAW);
    mSelectionCapacity = static_cast<u32>(vertexCount);
    glEnableVertexAttribArray(6);
    glVertexAttribPointer(6, 1, GL_UNSIGNED_BYTE, GL_FALSE, sizeof(u8), (void*)0);

    glBindVertexArray(0);

    mIndexCount = static_cast<u32>(mesh.indices.size());
    mVertexCount = static_cast<u32>(vertexCount);
    mUploadedMesh = &mesh;
    ++mUploadRevision;
}

void MiniRenderer::setVertexSelection(const u8* selected, u32 count)
{
    if (!mSelectionVBO || !selected || count == 0)
        return;

    glBindVertexArray(mVAO);
    glBindBuffer(GL_ARRAY_BUFFER, mSelectionVBO);

    if (count > mSelectionCapacity)
    {
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(count), selected, GL_DYNAMIC_DRAW);
        mSelectionCapacity = count;
        glEnableVertexAttribArray(6);
        glVertexAttribPointer(6, 1, GL_UNSIGNED_BYTE, GL_FALSE, sizeof(u8), (void*)0);
    }
    else
    {
        glBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(count), selected);
    }

    glBindVertexArray(0);
}

void MiniRenderer::renderViewport(const MeshData* mesh,
                                   const glm::mat4& viewMatrix,
                                   const glm::mat4& projectionMatrix,
                                   const glm::vec3& cameraPos,
                                   const MiniDrawParams& params)
{
    if (!mShaderProgram || !mesh || mesh->positions.empty() || mesh->indices.empty())
        return;

    if (mesh != mUploadedMesh)
        uploadMesh(*mesh);

    if (mIndexCount == 0)
        return;

    glUseProgram(mShaderProgram);

    const glm::mat4 model(1.0f);
    glUniformMatrix4fv(UniformModel, 1, GL_FALSE, glm::value_ptr(model));
    glUniformMatrix4fv(UniformView, 1, GL_FALSE, glm::value_ptr(viewMatrix));
    glUniformMatrix4fv(UniformProjection, 1, GL_FALSE, glm::value_ptr(projectionMatrix));

    const glm::mat3 normalMatrix = glm::transpose(glm::inverse(glm::mat3(model)));
    glUniformMatrix3fv(UniformNormalMatrix, 1, GL_FALSE, glm::value_ptr(normalMatrix));

    if (params.bonePalette && params.boneCount > 0)
    {
        const u32 count = params.boneCount < kMiniRendererMaxBones ? params.boneCount : kMiniRendererMaxBones;
        glUniformMatrix4fv(UniformBonePalette, static_cast<GLsizei>(count), GL_FALSE,
                            glm::value_ptr(params.bonePalette[0]));
    }
    else
    {
        const glm::mat4 identity(1.0f);
        glUniformMatrix4fv(UniformBonePalette, 1, GL_FALSE, glm::value_ptr(identity));
    }

    glUniform3fv(UniformLightDirection, 1, glm::value_ptr(mConfig.lightDirection));
    glUniform1f(UniformLightIntensity, mConfig.lightIntensity);
    glUniform3fv(UniformAmbientColor, 1, glm::value_ptr(mConfig.ambientColor));
    glUniform1f(UniformAmbientIntensity, mConfig.ambientIntensity);
    glUniform3fv(UniformCameraPos, 1, glm::value_ptr(cameraPos));

    const f32 effectiveAlpha = (params.xray && params.alpha >= 1.0f) ? 0.35f : params.alpha;

    const int shadingMode = params.mode == MiniRenderMode::Textured ? 1 : 0;
    glUniform1i(UniformShadingMode, shadingMode);
    glUniform1f(UniformAlpha, effectiveAlpha);
    glUniform3fv(UniformTint, 1, glm::value_ptr(params.tint));
    glUniform1i(UniformDebugView, static_cast<int>(params.debugView));
    glUniform1i(UniformFacetedShading, params.facetedShading ? 1 : 0);
    glUniform1i(UniformUnlit, params.unlit ? 1 : 0);

    if (shadingMode == 1)
        bindMaterialTextures(materialForSubmesh(*mesh, 0), mWhiteTexture, mFlatNormalTexture);

    // X-ray: depth test off entirely, front and back geometry both reach the
    // blend stage - the "see through the mesh" look, not just a translucent
    // front face over an occluded back one.
    if (params.xray)
        glDisable(GL_DEPTH_TEST);
    else
        glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);

    // A blended draw (onion-skin ghost, or X-ray) never writes depth: it must
    // never occlude what is behind it, only tint over it.
    const bool blended = effectiveAlpha < 1.0f;
    glDepthMask(blended ? GL_FALSE : GL_TRUE);
    if (blended)
    {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    }
    else
    {
        glDisable(GL_BLEND);
    }

    glPolygonMode(GL_FRONT_AND_BACK, params.mode == MiniRenderMode::Wireframe ? GL_LINE : GL_FILL);

    glBindVertexArray(mVAO);
    const bool colorPerSubmesh = params.colorBySubmesh && mesh->submeshes.size() > 1;
    // Textured needs its own per-submesh pass too: two submeshes with
    // different materials cannot share one glDrawElements when each wants a
    // different Albedo/Normal/Surface/Emissive bound.
    const bool texturedPerSubmesh = shadingMode == 1 && mesh->submeshes.size() > 1;
    const bool perSubmesh =
        (colorPerSubmesh || texturedPerSubmesh || params.submeshVisible) && !mesh->submeshes.empty();
    if (perSubmesh)
    {
        for (u32 i = 0; i < static_cast<u32>(mesh->submeshes.size()); ++i)
        {
            if (params.submeshVisible && i < params.submeshVisibleCount && !params.submeshVisible[i])
                continue;
            const SubMesh& submesh = mesh->submeshes[i];
            if (texturedPerSubmesh)
                bindMaterialTextures(materialForSubmesh(*mesh, i), mWhiteTexture, mFlatNormalTexture);
            const glm::vec3 tint = colorPerSubmesh ? params.tint * colorForSubmesh(i) : params.tint;
            glUniform3fv(UniformTint, 1, glm::value_ptr(tint));
            glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(submesh.indexCount), GL_UNSIGNED_INT,
                          reinterpret_cast<const void*>(static_cast<uintptr_t>(submesh.indexOffset) *
                                                        sizeof(u32)));
        }
    }
    else
    {
        glDrawElements(GL_TRIANGLES, mIndexCount, GL_UNSIGNED_INT, nullptr);
    }

    // Overlay passes: same shader/program, drawn as flat-tinted debug marks
    // over the shaded result rather than a second pipeline - Blender's own
    // "Wireframe"/vertex overlays are exactly this, geometry drawn twice.
    if (params.showWireframeOverlay && params.mode != MiniRenderMode::Wireframe)
    {
        glUniform1i(UniformDebugView, 0);
        glUniform1i(UniformUnlit, 0);
        glUniform1i(UniformShadingMode, 0);
        glUniform1f(UniformAmbientIntensity, 1.0f);
        glUniform3f(UniformAmbientColor, 1.0f, 1.0f, 1.0f);
        glUniform1f(UniformLightIntensity, 0.0f);
        glUniform3f(UniformTint, 0.05f, 0.05f, 0.05f);
        glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
        glEnable(GL_POLYGON_OFFSET_LINE);
        glPolygonOffset(-1.0f, -1.0f);
        glDrawElements(GL_TRIANGLES, mIndexCount, GL_UNSIGNED_INT, nullptr);
        glDisable(GL_POLYGON_OFFSET_LINE);
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    }

    if (params.showVertexPoints)
    {
        glUniform1i(UniformDebugView, 0);
        glUniform1i(UniformPointPass, 1);
        glUniform3fv(UniformPointColor, 1, glm::value_ptr(params.vertexColor));
        glUniform3fv(UniformSelectedPointColor, 1, glm::value_ptr(params.selectedVertexColor));
        // A vertex sits exactly on the surface it belongs to: under the main
        // pass's GL_LESS it would fail its own mesh's depth and never appear.
        // Depth writes stay off so the points do not occlude the overlays
        // drawn after this - the same pair of rules the batch used when it
        // still drew them.
        glDepthFunc(GL_LEQUAL);
        glDepthMask(GL_FALSE);
        glPointSize(params.vertexPointSize); // fixed-function size - GL_PROGRAM_POINT_SIZE stays off, the shader sets no gl_PointSize
        glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(mVertexCount));
        glDepthFunc(GL_LESS);
        glUniform1i(UniformPointPass, 0);
    }

    glBindVertexArray(0);

    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);
}
