#include "PCH.h"

#include "SceneSerializer.h"

#include "Agent.h"
#include "Animation.h"
#include "AssetManager.h"
#include "AudioPlayer.h"
#include "Behavior.h"
#include "Billboard.h"
#include "BoneAttachment.h"
#include "BoxCollider.h"
#include "Camera.h"
#include "CameraControllers.h"
#include "CapsuleCollider.h"
#include "CharacterController.h"
#include "Collider.h"
#include "Containers.h"
#include "FileSystem.h"
#include "Forest.h"
#include "FractureComponent.h"
#include "GameObject.h"
#include "Grass.h"
#include "Hair.h"
#include "Landscape.h"
#include "LensFlarePass.h"
#include "Light.h"
#include "Lighting.h"
#include "MaterialManager.h"
#include "MaterialSlotNames.h"
#include "MeshCollider.h"
#include "MeshRenderer.h"
#include "Mirror.h"
#include "MorphRenderer.h"
#include "NavMeshSurface.h"
#include "ObstacleComponent.h"
#include "Ocean.h"
#include "ParticleEffect.h"
#include "ParticleEmitter.h"
#include "ParticlePass.h"
#include "PlaneCollider.h"
#include "PostProcess.h"
#include "RagdollComponent.h"
#include "ReflectionProbe.h"
#include "RibbonTrail.h"
#include "Road.h"
#include "Scene.h"
#include "SphereCollider.h"
#include "dynamics/JointMatch.h"
#include "dynamics/RigidBody.h"
#include "SelfDestroy.h"
#include "Shadows.h"
#include "Sky.h"
#include "SoftBodyComponent.h"
#include "TagAttachment.h"
#include "Terrain.h"
#include "Text3D.h"
#include "ManualMesh.h"
#include "TiledTerrain.h"
#include "UiControls.h"
#include "VehicleComponent.h"
#include "MotorcycleComponent.h"
#include "SkidMarksComponent.h"
#include "dynamics/MotorcycleController.h"
#include "VolumetricPass.h"
#include "Water.h"
#include "VoxelWorldComponent.h"
#include "Waypoints.h"
#include "ZenBehaviour.h"

#include <cmath>
#include <limits>
#include <type_traits>

namespace Radion
{

namespace
{

constexpr const char* kFormatName = "radion-scene";
constexpr u32 kFormatVersion = 1;
// GameObject::setScale() itself rejects a component this close to zero (see
// GameObject.cpp) - kept in step so a scale the runtime would silently
// reject is instead a load-time diagnostic with a json path.
constexpr f32 kMinScaleComponent = 0.000001f;

std::string indexPath(usize index)
{
    return "scene.objects[" + std::to_string(index) + "]";
}

// A json value coming from parse() of "5" is number_unsigned; the identical
// value built in C++ as a plain `int` (json field = 5) is number_integer -
// nlohmann tells the two apart by how the value was produced, not by
// whether it's actually negative. An id/version has no business caring
// about that distinction, only about "is this a whole number >= 0".
bool readNonNegativeInteger(const nlohmann::json& field, u64& out)
{
    if (field.is_number_unsigned())
    {
        out = field.get<u64>();
        return true;
    }
    if (field.is_number_integer())
    {
        const s64 value = field.get<s64>();
        if (value < 0)
            return false;
        out = static_cast<u64>(value);
        return true;
    }
    return false;
}

bool readVec3(const nlohmann::json& array, glm::vec3& out)
{
    if (!array.is_array() || array.size() != 3)
        return false;
    for (const nlohmann::json& component : array)
        if (!component.is_number())
            return false;
    out = glm::vec3(array[0].get<f32>(), array[1].get<f32>(), array[2].get<f32>());
    return std::isfinite(out.x) && std::isfinite(out.y) && std::isfinite(out.z);
}

// File order is [x, y, z, w]; glm::quat's own constructor takes (w, x, y, z)
// - swapped from the file order, never confuse the two here or on write.
bool readQuat(const nlohmann::json& array, glm::quat& out)
{
    if (!array.is_array() || array.size() != 4)
        return false;
    for (const nlohmann::json& component : array)
        if (!component.is_number())
            return false;
    const f32 x = array[0].get<f32>();
    const f32 y = array[1].get<f32>();
    const f32 z = array[2].get<f32>();
    const f32 w = array[3].get<f32>();
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(w))
        return false;
    out = glm::quat(w, x, y, z);
    // Matches GameObject's own valid() tolerance (GameObject.cpp): not
    // degenerate, not necessarily already unit-length - setRotation()
    // normalizes it regardless.
    return glm::dot(out, out) > 0.000001f;
}

bool readVec4(const nlohmann::json& array, glm::vec4& out)
{
    if (!array.is_array() || array.size() != 4)
        return false;
    for (const nlohmann::json& component : array)
        if (!component.is_number())
            return false;
    out = glm::vec4(array[0].get<f32>(), array[1].get<f32>(), array[2].get<f32>(),
                    array[3].get<f32>());
    return std::isfinite(out.x) && std::isfinite(out.y) && std::isfinite(out.z) &&
           std::isfinite(out.w);
}

nlohmann::json writeVec4(const glm::vec4& v)
{
    return nlohmann::json{v.x, v.y, v.z, v.w};
}

nlohmann::json writeVec3(const glm::vec3& v)
{
    return nlohmann::json{v.x, v.y, v.z};
}

// Column-major, nine numbers. An inertia tensor from a shape is diagonal, but
// one set by hand need not be, so the whole matrix goes out.
nlohmann::json writeMat3(const glm::mat3& m)
{
    return nlohmann::json{m[0][0], m[0][1], m[0][2], m[1][0], m[1][1],
                          m[1][2], m[2][0], m[2][1], m[2][2]};
}

bool readMat3(const nlohmann::json& json, const char* key, glm::mat3& out)
{
    const auto field = json.find(key);
    if (field == json.end() || !field->is_array() || field->size() != 9)
        return false;
    glm::mat3 value(1.0f);
    for (u32 i = 0; i < 9; ++i)
    {
        const nlohmann::json& entry = (*field)[i];
        if (!entry.is_number())
            return false;
        const f32 number = entry.get<f32>();
        if (!std::isfinite(number))
            return false;
        value[i / 3][i % 3] = number;
    }
    out = value;
    return true;
}

bool readFloatField(const nlohmann::json& json, const char* key, f32& out, const std::string& path,
                    SceneLoadResult& result)
{
    const auto field = json.find(key);
    if (field == json.end() || !field->is_number())
    {
        result.addError(path + "." + key, "missing or not a number");
        return false;
    }
    const f32 value = field->get<f32>();
    if (!std::isfinite(value))
    {
        result.addError(path + "." + key, "must be finite");
        return false;
    }
    out = value;
    return true;
}

// A number field that always has a sensible fallback, for optional values a
// caller is about to pass straight into a setter anyway - not worth a
// SceneLoadResult entry when it is missing, unlike readFloatField()'s
// always-written fields.
f32 readNumberOr(const nlohmann::json& json, const char* key, f32 fallback)
{
    const auto field = json.find(key);
    if (field != json.end() && field->is_number())
    {
        const f32 value = field->get<f32>();
        if (std::isfinite(value))
            return value;
    }
    return fallback;
}

bool readBoolOr(const nlohmann::json& json, const char* key, bool fallback)
{
    const auto field = json.find(key);
    return field != json.end() && field->is_boolean() ? field->get<bool>() : fallback;
}

bool readVec4Field(const nlohmann::json& json, const char* key, glm::vec4& out,
                   const std::string& path, SceneLoadResult& result)
{
    const auto field = json.find(key);
    if (field == json.end() || !readVec4(*field, out))
    {
        result.addError(path + "." + key, "expected [x, y, z, w] of finite numbers");
        return false;
    }
    return true;
}

bool readVec3Field(const nlohmann::json& json, const char* key, glm::vec3& out,
                   const std::string& path, SceneLoadResult& result)
{
    const auto field = json.find(key);
    if (field == json.end() || !readVec3(*field, out))
    {
        result.addError(path + "." + key, "expected [x, y, z] of finite numbers");
        return false;
    }
    return true;
}

// ------------------------------------------------------------------- Camera

const char* cameraProjectionName(CameraProjection mode)
{
    return mode == CameraProjection::Perspective ? "Perspective" : "Orthographic";
}

bool cameraProjectionFromName(const std::string& name, CameraProjection& out)
{
    if (name == "Perspective")
    {
        out = CameraProjection::Perspective;
        return true;
    }
    if (name == "Orthographic")
    {
        out = CameraProjection::Orthographic;
        return true;
    }
    return false;
}

const char* environmentProbeContentName(EnvironmentProbe::Content content)
{
    switch (content)
    {
    case EnvironmentProbe::Content::FaceColors:
        return "FaceColors";
    case EnvironmentProbe::Content::Sky:
        return "Sky";
    case EnvironmentProbe::Content::SkyAndWorld:
        return "SkyAndWorld";
    }
    return "SkyAndWorld";
}

bool environmentProbeContentFromName(const std::string& name, EnvironmentProbe::Content& out)
{
    if (name == "FaceColors")
        out = EnvironmentProbe::Content::FaceColors;
    else if (name == "Sky")
        out = EnvironmentProbe::Content::Sky;
    else if (name == "SkyAndWorld")
        out = EnvironmentProbe::Content::SkyAndWorld;
    else
        return false;
    return true;
}

const char* environmentProbeRefreshName(EnvironmentProbe::Refresh refresh)
{
    switch (refresh)
    {
    case EnvironmentProbe::Refresh::Manual:
        return "Manual";
    case EnvironmentProbe::Refresh::Automatic:
        return "Automatic";
    case EnvironmentProbe::Refresh::Timed:
        return "Timed";
    }
    return "Automatic";
}

bool environmentProbeRefreshFromName(const std::string& name, EnvironmentProbe::Refresh& out)
{
    if (name == "Manual")
        out = EnvironmentProbe::Refresh::Manual;
    else if (name == "Automatic" || name == "Once")
        out = EnvironmentProbe::Refresh::Automatic;
    else if (name == "Timed")
        out = EnvironmentProbe::Refresh::Timed;
    else
        return false;
    return true;
}

nlohmann::json writeReflectionProbe(ReflectionProbe& probeComponent)
{
    const EnvironmentProbe& env = probeComponent.probe();
    nlohmann::json json;
    json["type"] = "ReflectionProbe";
    json["version"] = 1;
    json["active"] = probeComponent.active();
    json["resolution"] = env.resolution();
    json["extents"] = writeVec3(env.extents);
    json["influenceRadius"] = env.influenceRadius;
    json["intensity"] = env.intensity;
    json["content"] = environmentProbeContentName(env.content);
    json["refresh"] = environmentProbeRefreshName(env.refresh);
    json["interval"] = env.interval;
    json["nearPlane"] = env.nearPlane;
    json["farPlane"] = env.farPlane;
    return json;
}

void readReflectionProbe(GameObject& object, const nlohmann::json& json, const std::string& path,
                         SceneLoadResult& result)
{
    f32 resolution = 128.0f, influenceRadius = 0.0f, intensity = 1.0f, interval = 0.5f,
        nearPlane = 0.1f, farPlane = 1000.0f;
    glm::vec3 extents(0.0f);
    bool ok = true;
    ok &= readFloatField(json, "resolution", resolution, path, result);
    ok &= readVec3Field(json, "extents", extents, path, result);
    ok &= readFloatField(json, "influenceRadius", influenceRadius, path, result);
    ok &= readFloatField(json, "intensity", intensity, path, result);
    ok &= readFloatField(json, "interval", interval, path, result);
    ok &= readFloatField(json, "nearPlane", nearPlane, path, result);
    ok &= readFloatField(json, "farPlane", farPlane, path, result);
    if (!ok)
        return;

    EnvironmentProbe::Content content = EnvironmentProbe::Content::SkyAndWorld;
    const auto contentField = json.find("content");
    if (contentField == json.end() || !contentField->is_string() ||
        !environmentProbeContentFromName(contentField->get<std::string>(), content))
    {
        result.addError(path + ".content", "missing or not one of FaceColors/Sky/SkyAndWorld");
        return;
    }
    EnvironmentProbe::Refresh refresh = EnvironmentProbe::Refresh::Automatic;
    const auto refreshField = json.find("refresh");
    if (refreshField == json.end() || !refreshField->is_string() ||
        !environmentProbeRefreshFromName(refreshField->get<std::string>(), refresh))
    {
        result.addError(path + ".refresh", "missing or not one of Manual/Automatic/Timed");
        return;
    }

    ReflectionProbe* probeComponent = object.addComponent<ReflectionProbe>();
    if (!probeComponent)
    {
        result.addError(path, "object already has a ReflectionProbe component");
        return;
    }
    probeComponent->create(static_cast<u32>(resolution));
    EnvironmentProbe& env = probeComponent->probe();
    env.extents = extents;
    env.influenceRadius = influenceRadius;
    env.intensity = intensity;
    env.content = content;
    env.refresh = refresh;
    env.interval = interval;
    env.nearPlane = nearPlane;
    env.farPlane = farPlane;
    env.invalidate();

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean())
        probeComponent->setActive(activeField->get<bool>());
}

const char* oceanQualityName(OceanQuality quality)
{
    switch (quality)
    {
    case OceanQuality::SkyOnly: return "SkyOnly";
    case OceanQuality::Reflection: return "Reflection";
    case OceanQuality::ReflectionRefraction: return "ReflectionRefraction";
    }
    return "Reflection";
}

bool oceanQualityFromName(const std::string& name, OceanQuality& out)
{
    if (name == "SkyOnly") out = OceanQuality::SkyOnly;
    else if (name == "Reflection") out = OceanQuality::Reflection;
    else if (name == "ReflectionRefraction") out = OceanQuality::ReflectionRefraction;
    else return false;
    return true;
}

nlohmann::json writeOcean(Ocean& ocean)
{
    nlohmann::json json{{"type", "Ocean"}, {"version", 2}, {"active", ocean.active()}};
    json["size"] = ocean.size();
    json["segments"] = ocean.segments();
    json["quality"] = oceanQualityName(ocean.quality());
    json["waveCount"] = ocean.waveCount();
    json["waveScale"] = ocean.waveScale();
    json["steepness"] = ocean.steepness();
    json["timeScale"] = ocean.timeScale();
    json["level"] = ocean.level();
    json["shallowColor"] = writeVec3(ocean.shallowColor());
    json["deepColor"] = writeVec3(ocean.deepColor());
    json["absorptionDistance"] = ocean.absorptionDistance();
    json["roughness"] = ocean.roughness();
    json["specularStrength"] = ocean.specularStrength();
    json["normalMapEnabled"] = ocean.normalMapEnabled();
    json["normalMap"] = ocean.normalMapFile();
    json["normalOctaves"] = ocean.normalOctaves();
    json["normalScale"] = {ocean.normalScale1(), ocean.normalScale2()};
    json["normalStrength"] = ocean.normalStrength();
    json["normalSpeed"] = {ocean.normalSpeed1(), ocean.normalSpeed2()};
    json["foamEnabled"] = ocean.foamEnabled();
    json["foamTexture"] = ocean.foamTextureFile();
    json["foamScale"] = ocean.foamScale();
    json["foamStrength"] = ocean.foamStrength();
    json["foamDepth"] = ocean.foamDepth();
    json["foamCrest"] = ocean.foamCrest();
    json["fresnelDetail"] = ocean.fresnelDetail();
    json["fresnelMax"] = ocean.fresnelMax();
    json["fresnelBias"] = ocean.fresnelBias();
    json["fresnelScale"] = ocean.fresnelScale();
    json["fresnelPower"] = ocean.fresnelPower();
    json["minOpacity"] = ocean.minOpacity();
    json["reflectionDistortion"] = ocean.reflectionDistortion();
    json["reflectionStrength"] = ocean.reflectionStrength();
    json["refractionStrength"] = ocean.refractionStrength();
    json["colorStrength"] = ocean.colorStrength();
    json["underwaterColor"] = writeVec3(ocean.underwaterColor());
    json["debugMode"] = ocean.debugMode();
    json["waves"] = nlohmann::json::array();
    for (u32 i = 0; i < kOceanMaxWaves; ++i)
    {
        const OceanWave& wave = ocean.wave(i);
        json["waves"].push_back({{"direction", {wave.direction.x, wave.direction.y}},
                                  {"wavelength", wave.wavelength},
                                  {"amplitude", wave.amplitude}});
    }
    return json;
}

void readOcean(GameObject& object, const nlohmann::json& json, const std::string& path,
               SceneLoadResult& result)
{
    Ocean* ocean = object.addComponent<Ocean>();
    if (!ocean)
    {
        result.addError(path, "object already has an Ocean component");
        return;
    }
    const f32 size = readNumberOr(json, "size", 0.0f);
    const u32 segments = static_cast<u32>(glm::max(0.0f, readNumberOr(json, "segments", 0.0f)));
    if (size > 0.0f && segments > 0)
        ocean->build(size, segments);
    OceanQuality quality = OceanQuality::Reflection;
    const auto qualityField = json.find("quality");
    if (qualityField != json.end() && qualityField->is_string() &&
        oceanQualityFromName(qualityField->get<std::string>(), quality))
        ocean->setQuality(quality);
    ocean->setWaveCount(static_cast<u32>(glm::clamp(readNumberOr(json, "waveCount", 4.0f), 0.0f,
                                                    static_cast<f32>(kOceanMaxWaves))));
    ocean->setWaveScale(readNumberOr(json, "waveScale", ocean->waveScale()));
    ocean->setSteepness(readNumberOr(json, "steepness", ocean->steepness()));
    ocean->setTimeScale(readNumberOr(json, "timeScale", ocean->timeScale()));
    ocean->setLevel(readNumberOr(json, "level", ocean->level()));
    glm::vec3 color;
    if (json.find("shallowColor") != json.end() && readVec3(*json.find("shallowColor"), color)) ocean->setShallowColor(color);
    if (json.find("deepColor") != json.end() && readVec3(*json.find("deepColor"), color)) ocean->setDeepColor(color);
    ocean->setAbsorptionDistance(readNumberOr(json, "absorptionDistance", ocean->absorptionDistance()));
    ocean->setRoughness(readNumberOr(json, "roughness", ocean->roughness()));
    ocean->setSpecularStrength(readNumberOr(json, "specularStrength", ocean->specularStrength()));
    const auto boolOr = [&](const char* key, bool fallback) { const auto it = json.find(key); return it != json.end() && it->is_boolean() ? it->get<bool>() : fallback; };
    ocean->setNormalMapEnabled(boolOr("normalMapEnabled", ocean->normalMapEnabled()));
    const auto normalMap = json.find("normalMap");
    if (normalMap != json.end() && normalMap->is_string())
        ocean->setNormalMapFile(normalMap->get<std::string>());
    ocean->setNormalOctaves(static_cast<u32>(readNumberOr(json, "normalOctaves", ocean->normalOctaves())));
    const auto normalScale = json.find("normalScale");
    if (normalScale != json.end() && normalScale->is_array() && normalScale->size() == 2 &&
        (*normalScale)[0].is_number() && (*normalScale)[1].is_number())
        ocean->setNormalScale((*normalScale)[0].get<f32>(), (*normalScale)[1].get<f32>());
    ocean->setNormalStrength(readNumberOr(json, "normalStrength", ocean->normalStrength()));
    const auto normalSpeed = json.find("normalSpeed");
    if (normalSpeed != json.end() && normalSpeed->is_array() && normalSpeed->size() == 2 &&
        (*normalSpeed)[0].is_number() && (*normalSpeed)[1].is_number())
        ocean->setNormalSpeed((*normalSpeed)[0].get<f32>(), (*normalSpeed)[1].get<f32>());
    ocean->setFoamEnabled(boolOr("foamEnabled", ocean->foamEnabled()));
    const auto foamTexture = json.find("foamTexture");
    if (foamTexture != json.end() && foamTexture->is_string())
        ocean->setFoamTextureFile(foamTexture->get<std::string>());
    ocean->setFoamScale(readNumberOr(json, "foamScale", ocean->foamScale()));
    ocean->setFoamStrength(readNumberOr(json, "foamStrength", ocean->foamStrength()));
    ocean->setFoamDepth(readNumberOr(json, "foamDepth", ocean->foamDepth()));
    ocean->setFoamCrest(readNumberOr(json, "foamCrest", ocean->foamCrest()));
    ocean->setFresnelDetail(readNumberOr(json, "fresnelDetail", ocean->fresnelDetail()));
    ocean->setFresnelMax(readNumberOr(json, "fresnelMax", ocean->fresnelMax()));
    ocean->setFresnelBias(readNumberOr(json, "fresnelBias", ocean->fresnelBias()));
    ocean->setFresnelScale(readNumberOr(json, "fresnelScale", ocean->fresnelScale()));
    ocean->setFresnelPower(readNumberOr(json, "fresnelPower", ocean->fresnelPower()));
    ocean->setMinOpacity(readNumberOr(json, "minOpacity", ocean->minOpacity()));
    ocean->setReflectionDistortion(readNumberOr(json, "reflectionDistortion", ocean->reflectionDistortion()));
    ocean->setReflectionStrength(readNumberOr(json, "reflectionStrength", ocean->reflectionStrength()));
    ocean->setRefractionStrength(readNumberOr(json, "refractionStrength", ocean->refractionStrength()));
    ocean->setColorStrength(readNumberOr(json, "colorStrength", ocean->colorStrength()));
    if (json.find("underwaterColor") != json.end() && readVec3(*json.find("underwaterColor"), color)) ocean->setUnderwaterColor(color);
    ocean->setDebugMode(static_cast<s32>(readNumberOr(json, "debugMode", ocean->debugMode())));
    const auto waves = json.find("waves");
    if (waves != json.end() && waves->is_array())
        for (u32 i = 0; i < waves->size() && i < kOceanMaxWaves; ++i)
        {
            const auto& entry = (*waves)[i];
            if (!entry.is_object())
                continue;
            const auto direction = entry.find("direction");
            if (direction == entry.end() || !direction->is_array() || direction->size() != 2 ||
                !(*direction)[0].is_number() || !(*direction)[1].is_number())
                continue;
            const glm::vec2 dir(direction->at(0).get<f32>(), direction->at(1).get<f32>());
            ocean->setWave(i, dir, readNumberOr(entry, "wavelength", ocean->wave(i).wavelength),
                           readNumberOr(entry, "amplitude", ocean->wave(i).amplitude));
        }
    const auto active = json.find("active");
    if (active != json.end() && active->is_boolean()) ocean->setActive(active->get<bool>());
}

const char* waterShapeName(Water::Shape shape)
{
    switch (shape)
    {
    case Water::Shape::Plane: return "Plane";
    case Water::Shape::Disc: return "Disc";
    case Water::Shape::Ellipse: return "Ellipse";
    case Water::Shape::Custom: return "Custom";
    }
    return "Plane";
}

bool waterShapeFromName(const std::string& name, Water::Shape& out)
{
    if (name == "Plane") out = Water::Shape::Plane;
    else if (name == "Disc") out = Water::Shape::Disc;
    else if (name == "Ellipse") out = Water::Shape::Ellipse;
    else if (name == "Custom") out = Water::Shape::Custom;
    else return false;
    return true;
}

nlohmann::json writeWater(Water& water)
{
    nlohmann::json json{{"type", "Water"}, {"version", 1}, {"active", water.active()}};
    json["shape"] = waterShapeName(water.shape());
    json["width"] = water.width();
    json["depth"] = water.depth();
    json["radiusX"] = water.radiusX();
    json["radiusZ"] = water.radiusZ();
    json["segments"] = water.segments();
    json["baseColor"] = writeVec3(water.baseColor());
    json["emissive"] = writeVec3(water.emissive());
    json["absorption"] = water.absorption();
    json["glintStrength"] = water.glintStrength();
    json["glintPower"] = water.glintPower();
    json["fresnelBias"] = water.fresnelBias();
    json["fresnelScale"] = water.fresnelScale();
    json["fresnelPower"] = water.fresnelPower();
    json["noiseScale"] = water.noiseScale();
    json["shoreFade"] = water.shoreFade();
    json["scrollTimeScale"] = water.scrollTimeScale();
    json["scrollSpeed"] = water.scrollSpeed();
    json["noiseTiling"] = water.noiseTiling();
    json["distortion"] = water.distortionEnabled();
    json["absorptionOn"] = water.absorptionEnabled();
    json["depthReject"] = water.depthRejectEnabled();
    json["glint"] = water.glintEnabled();
    json["shoreFadeOn"] = water.shoreFadeEnabled();
    json["noiseMap"] = water.noiseMapFile();
    return json;
}

void readWater(GameObject& object, const nlohmann::json& json, const std::string& path,
              SceneLoadResult& result)
{
    Water* water = object.addComponent<Water>();
    if (!water)
    {
        result.addError(path, "object already has a Water component");
        return;
    }
    Water::Shape shape = Water::Shape::Plane;
    const auto shapeField = json.find("shape");
    if (shapeField != json.end() && shapeField->is_string() &&
        waterShapeFromName(shapeField->get<std::string>(), shape))
        water->setShape(shape);
    water->setWidth(readNumberOr(json, "width", water->width()));
    water->setDepth(readNumberOr(json, "depth", water->depth()));
    water->setRadiusX(readNumberOr(json, "radiusX", water->radiusX()));
    water->setRadiusZ(readNumberOr(json, "radiusZ", water->radiusZ()));
    water->setSegments(static_cast<u32>(readNumberOr(json, "segments", static_cast<f32>(water->segments()))));
    glm::vec3 color;
    if (json.find("baseColor") != json.end() && readVec3(*json.find("baseColor"), color))
        water->setBaseColor(color);
    if (json.find("emissive") != json.end() && readVec3(*json.find("emissive"), color))
        water->setEmissive(color);
    water->setAbsorption(readNumberOr(json, "absorption", water->absorption()));
    water->setGlintStrength(readNumberOr(json, "glintStrength", water->glintStrength()));
    water->setGlintPower(readNumberOr(json, "glintPower", water->glintPower()));
    water->setFresnelBias(readNumberOr(json, "fresnelBias", water->fresnelBias()));
    water->setFresnelScale(readNumberOr(json, "fresnelScale", water->fresnelScale()));
    water->setFresnelPower(readNumberOr(json, "fresnelPower", water->fresnelPower()));
    water->setNoiseScale(readNumberOr(json, "noiseScale", water->noiseScale()));
    water->setShoreFade(readNumberOr(json, "shoreFade", water->shoreFade()));
    water->setScrollTimeScale(readNumberOr(json, "scrollTimeScale", water->scrollTimeScale()));
    water->setScrollSpeed(readNumberOr(json, "scrollSpeed", water->scrollSpeed()));
    water->setNoiseTiling(readNumberOr(json, "noiseTiling", water->noiseTiling()));
    water->setDistortionEnabled(readBoolOr(json, "distortion", water->distortionEnabled()));
    water->setAbsorptionEnabled(readBoolOr(json, "absorptionOn", water->absorptionEnabled()));
    water->setDepthRejectEnabled(readBoolOr(json, "depthReject", water->depthRejectEnabled()));
    water->setGlintEnabled(readBoolOr(json, "glint", water->glintEnabled()));
    water->setShoreFadeEnabled(readBoolOr(json, "shoreFadeOn", water->shoreFadeEnabled()));
    const auto noiseMap = json.find("noiseMap");
    if (noiseMap != json.end() && noiseMap->is_string())
        water->setNoiseMapFile(noiseMap->get<std::string>());
    water->setActive(readBoolOr(json, "active", true));
}

nlohmann::json writeMirror(Mirror& mirror)
{
    nlohmann::json json{{"type", "Mirror"}, {"version", 1}, {"active", mirror.active()}};
    json["strength"] = mirror.strength();
    json["resolutionScale"] = mirror.resolutionScale();
    json["bumpStrength"] = mirror.bumpStrength();
    json["fovZoom"] = mirror.fovZoom();
    json["farPlane"] = mirror.farPlane();
    return json;
}

void readMirror(GameObject& object, const nlohmann::json& json, const std::string& path,
               SceneLoadResult& result)
{
    Mirror* mirror = object.addComponent<Mirror>();
    if (!mirror)
    {
        result.addError(path, "object already has a Mirror component");
        return;
    }
    mirror->setStrength(readNumberOr(json, "strength", mirror->strength()));
    mirror->setResolutionScale(readNumberOr(json, "resolutionScale", mirror->resolutionScale()));
    mirror->setBumpStrength(readNumberOr(json, "bumpStrength", mirror->bumpStrength()));
    mirror->setFovZoom(readNumberOr(json, "fovZoom", mirror->fovZoom()));
    mirror->setFarPlane(readNumberOr(json, "farPlane", mirror->farPlane()));
    mirror->setActive(readBoolOr(json, "active", true));
}

nlohmann::json writeMaterial(const Material& material);
bool readMaterial(const nlohmann::json& json, Material& out, const std::string& path,
                  SceneLoadResult& result);

nlohmann::json writeTerrainVegetation(const Terrain::VegetationSettings& settings)
{
    return {{"spacing", settings.spacing},
            {"density", settings.density},
            {"jitter", settings.jitter},
            {"minimumHeight", settings.minimumHeight},
            {"maximumHeight", settings.maximumHeight},
            {"maximumSlopeDegrees", settings.maximumSlopeDegrees},
            {"minimumScale", settings.minimumScale},
            {"maximumScale", settings.maximumScale},
            {"seed", settings.seed},
            {"maximumInstances", settings.maximumInstances}};
}

void readTerrainVegetation(const nlohmann::json& json, Terrain::VegetationSettings& settings)
{
    if (!json.is_object())
        return;
    settings.spacing = readNumberOr(json, "spacing", settings.spacing);
    settings.density = readNumberOr(json, "density", settings.density);
    settings.jitter = readNumberOr(json, "jitter", settings.jitter);
    settings.minimumHeight = readNumberOr(json, "minimumHeight", settings.minimumHeight);
    settings.maximumHeight = readNumberOr(json, "maximumHeight", settings.maximumHeight);
    settings.maximumSlopeDegrees =
        readNumberOr(json, "maximumSlopeDegrees", settings.maximumSlopeDegrees);
    settings.minimumScale = readNumberOr(json, "minimumScale", settings.minimumScale);
    settings.maximumScale = readNumberOr(json, "maximumScale", settings.maximumScale);
    u64 value = 0;
    const auto seed = json.find("seed");
    if (seed != json.end() && readNonNegativeInteger(*seed, value) &&
        value <= std::numeric_limits<u32>::max())
        settings.seed = static_cast<u32>(value);
    const auto maximum = json.find("maximumInstances");
    if (maximum != json.end() && readNonNegativeInteger(*maximum, value) &&
        value <= std::numeric_limits<u32>::max())
        settings.maximumInstances = static_cast<u32>(value);
}

nlohmann::json writeTerrain(Terrain& terrain)
{
    nlohmann::json json{{"type", "Terrain"}, {"version", 6}, {"active", terrain.active()}};
    json["heightmap"] = terrain.heightmapFile();
    json["vegetationMask"] = terrain.vegetationMaskFile();
    json["surfaceSplat"] = terrain.surfaceSplatFile();
    json["cellSize"] = terrain.cellSize();
    json["heightScale"] = terrain.heightScale();
    json["uvTiles"] = terrain.uvTiles();
    json["maxLod"] = terrain.maxLod();
    json["receiveShadows"] = terrain.receivesShadows();
    json["grassGeneration"] = writeTerrainVegetation(terrain.grassGenerationSettings());
    json["treeGeneration"] = writeTerrainVegetation(terrain.treeGenerationSettings());
    json["material"] = writeMaterial(terrain.material());
    return json;
}

nlohmann::json writeTiledTerrain(TiledTerrain& terrain)
{
    nlohmann::json json{{"type", "TiledTerrain"}, {"version", 1}, {"active", terrain.active()},
                        {"tilesInSide", terrain.tilesInSide()},
                        {"patchLength", terrain.patchLength()},
                        {"tilesPerPatch", terrain.tilesPerPatch()},
                        {"defaultTile", terrain.defaultTile()},
                        {"atlasMaterial", terrain.atlasMaterial()},
                        {"atlasTexture", terrain.atlasTexture()},
                        {"mapWidth", terrain.mapWidth()},
                        {"mapHeight", terrain.mapHeight()}};
    nlohmann::json tiles = nlohmann::json::array();
    for (u32 z = 0; z < terrain.mapHeight(); ++z)
        for (u32 x = 0; x < terrain.mapWidth(); ++x)
            tiles.push_back(terrain.tile(x, z));
    json["tiles"] = tiles;
    return json;
}

nlohmann::json writeVoxelBlocks(VoxelWorldComponent& voxelWorld)
{
    nlohmann::json blocks = nlohmann::json::array();
    // Air is the registry's own and never authored, so the palette starts at
    // the first real block.
    for (Voxel::BlockId id = 1; id < voxelWorld.blockCount(); ++id)
    {
        const Voxel::BlockDefinition* definition = voxelWorld.blockDefinition(id);
        if (!definition)
            continue;
        nlohmann::json faces = nlohmann::json::array();
        for (const Voxel::BlockFaceMaterial& face : definition->faces)
        {
            faces.push_back(nlohmann::json{{"atlasX", face.atlasX},
                                           {"atlasY", face.atlasY},
                                           {"rotation", static_cast<u32>(face.rotation)},
                                           {"flipVertical", face.flipVertical}});
        }
        blocks.push_back(nlohmann::json{{"name", definition->name},
                                        {"solid", definition->solid},
                                        {"transparent", definition->transparent},
                                        {"blocksLight", definition->blocksLight},
                                        {"emittedLight", definition->emittedLight},
                                        {"renderType", static_cast<u32>(definition->renderType)},
                                        {"faces", faces}});
    }
    return blocks;
}

nlohmann::json writeVoxelWorld(VoxelWorldComponent& voxelWorld)
{
    return nlohmann::json{{"type", "VoxelWorld"},
                          {"version", 4},
                          {"flat", voxelWorld.flat()},
                          {"ambientOcclusion", voxelWorld.ambientOcclusion()},
                          {"blocks", writeVoxelBlocks(voxelWorld)},
                          {"active", voxelWorld.active()},
                          {"seed", voxelWorld.seed()},
                          {"chunkRadius", voxelWorld.chunkRadius()},
                          {"minWorldY", voxelWorld.minWorldY()},
                          {"maxWorldY", voxelWorld.maxWorldY()},
                          {"waterLevel", voxelWorld.waterLevel()},
                          {"baseSurfaceHeight", voxelWorld.baseSurfaceHeight()},
                          {"continentalAmplitude", voxelWorld.continentalAmplitude()},
                          {"detailAmplitude", voxelWorld.detailAmplitude()},
                          {"minSurfaceHeight", voxelWorld.minSurfaceHeight()},
                          {"maxSurfaceHeight", voxelWorld.maxSurfaceHeight()},
                          {"reliefFrequency", voxelWorld.reliefFrequency()},
                          {"biomes", voxelWorld.biomes()},
                          {"biomeFrequency", voxelWorld.biomeFrequency()},
                          {"caves", voxelWorld.caves()},
                          {"caveFrequency", voxelWorld.caveFrequency()},
                          {"caveThreshold", voxelWorld.caveThreshold()},
                          {"caveCeiling", voxelWorld.caveCeiling()},
                          {"trees", voxelWorld.trees()},
                          {"treeDensity", voxelWorld.treeDensity()},
                          {"ores", voxelWorld.ores()},
                          {"bounded", voxelWorld.bounded()},
                          {"boundsMinX", voxelWorld.boundsMinX()},
                          {"boundsMaxX", voxelWorld.boundsMaxX()},
                          {"boundsMinZ", voxelWorld.boundsMinZ()},
                          {"boundsMaxZ", voxelWorld.boundsMaxZ()},
                          {"maxUploadsPerFrame", voxelWorld.maxUploadsPerFrame()},
                          {"maxGenerationJobs", voxelWorld.maxGenerationJobs()},
                          {"maxMeshJobs", voxelWorld.maxMeshJobs()},
                          {"atlasFile", voxelWorld.atlasFile()},
                          {"editsFile", voxelWorld.editsFile()},
                          {"originObjectId", voxelWorld.originObjectId()}};
}

nlohmann::json writeRoad(Road& road)
{
    nlohmann::json json{{"type", "Road"}, {"version", 2}, {"active", road.active()},
                        {"subdivisions", road.subdivisions()},
                        {"textureRepeat", road.textureRepeat()},
                        {"surfaceOffset", road.surfaceOffset()},
                        {"conformTerrain", road.conformTerrain()},
                        {"material", writeMaterial(road.material())}, {"points", nlohmann::json::array()}};
    if (road.terrain() && road.terrain()->owner())
        json["terrain"] = road.terrain()->owner()->id();
    for (usize i = 0; i < road.pointCount(); ++i)
    {
        GameObject* point = road.point(i);
        json["points"].push_back({{"id", point ? point->id() : 0}, {"width", road.pointWidth(i)}});
    }
    return json;
}

void readRoad(GameObject& object, const nlohmann::json& json, const std::string& path,
              Scene& scene, SceneLoadResult& result)
{
    Road* road = object.addComponent<Road>();
    if (!road)
    {
        result.addError(path, "object already has a Road component");
        return;
    }
    road->setSubdivisions(static_cast<u32>(glm::max(1.0f, readNumberOr(json, "subdivisions", 12.0f))));
    road->setTextureRepeat(readNumberOr(json, "textureRepeat", 4.0f));
    road->setSurfaceOffset(readNumberOr(json, "surfaceOffset", 0.06f));
    road->setConformTerrain(readBoolOr(json, "conformTerrain", true));
    const auto terrain = json.find("terrain");
    u64 terrainId = 0;
    if (terrain != json.end() && readNonNegativeInteger(*terrain, terrainId))
        if (GameObject* terrainObject = scene.findGameObject(terrainId))
            road->setTerrain(terrainObject->getComponent<Terrain>());
    const auto points = json.find("points");
    if (points != json.end() && points->is_array())
        for (const auto& entry : *points)
        {
            if (!entry.is_object()) continue;
            const auto id = entry.find("id");
            u64 pointId = 0;
            if (id == entry.end() || !readNonNegativeInteger(*id, pointId)) continue;
            if (GameObject* point = scene.findGameObject(pointId))
                road->addPoint(point, readNumberOr(entry, "width", 6.0f));
        }
    const auto material = json.find("material");
    if (material != json.end() && material->is_object())
        readMaterial(*material, road->material(), path + ".material", result);
    road->rebuild();
    road->setActive(readBoolOr(json, "active", true));
}

nlohmann::json writeTreeParams(const TreeParams& params)
{
    return nlohmann::json{{"clumpMax", params.clumpMax}, {"clumpMin", params.clumpMin},
                          {"lengthFalloffFactor", params.lengthFalloffFactor},
                          {"lengthFalloffPower", params.lengthFalloffPower},
                          {"branchFactor", params.branchFactor},
                          {"radiusFalloffRate", params.radiusFalloffRate},
                          {"taperRate", params.taperRate}, {"maxRadius", params.maxRadius},
                          {"climbRate", params.climbRate}, {"trunkKink", params.trunkKink},
                          {"twistRate", params.twistRate}, {"trunkLength", params.trunkLength},
                          {"initialBranchLength", params.initialBranchLength},
                          {"dropAmount", params.dropAmount}, {"growAmount", params.growAmount},
                          {"sweepAmount", params.sweepAmount}, {"vMultiplier", params.vMultiplier},
                          {"twigScale", params.twigScale}, {"segments", params.segments},
                          {"levels", params.levels}, {"trunkSteps", params.trunkSteps},
                          {"seed", params.seed}};
}

TreeParams readTreeParams(const nlohmann::json& json)
{
    TreeParams params;
    params.clumpMax = readNumberOr(json, "clumpMax", params.clumpMax);
    params.clumpMin = readNumberOr(json, "clumpMin", params.clumpMin);
    params.lengthFalloffFactor = readNumberOr(json, "lengthFalloffFactor", params.lengthFalloffFactor);
    params.lengthFalloffPower = readNumberOr(json, "lengthFalloffPower", params.lengthFalloffPower);
    params.branchFactor = readNumberOr(json, "branchFactor", params.branchFactor);
    params.radiusFalloffRate = readNumberOr(json, "radiusFalloffRate", params.radiusFalloffRate);
    params.taperRate = readNumberOr(json, "taperRate", params.taperRate);
    params.maxRadius = readNumberOr(json, "maxRadius", params.maxRadius);
    params.climbRate = readNumberOr(json, "climbRate", params.climbRate);
    params.trunkKink = readNumberOr(json, "trunkKink", params.trunkKink);
    params.twistRate = readNumberOr(json, "twistRate", params.twistRate);
    params.trunkLength = readNumberOr(json, "trunkLength", params.trunkLength);
    params.initialBranchLength = readNumberOr(json, "initialBranchLength", params.initialBranchLength);
    params.dropAmount = readNumberOr(json, "dropAmount", params.dropAmount);
    params.growAmount = readNumberOr(json, "growAmount", params.growAmount);
    params.sweepAmount = readNumberOr(json, "sweepAmount", params.sweepAmount);
    params.vMultiplier = readNumberOr(json, "vMultiplier", params.vMultiplier);
    params.twigScale = readNumberOr(json, "twigScale", params.twigScale);
    params.segments = static_cast<u32>(glm::max(4.0f, readNumberOr(json, "segments", params.segments)));
    params.levels = static_cast<u32>(glm::max(1.0f, readNumberOr(json, "levels", params.levels)));
    params.trunkSteps = static_cast<u32>(glm::max(1.0f, readNumberOr(json, "trunkSteps", params.trunkSteps)));
    params.seed = static_cast<s32>(readNumberOr(json, "seed", params.seed));
    return params;
}

nlohmann::json writeForest(Forest& forest)
{
    nlohmann::json json{{"type", "Forest"}, {"version", 2}, {"active", forest.active()}};
    json["barkAlbedo"] = forest.barkAlbedoPath();
    json["barkNormal"] = forest.barkNormalPath();
    json["twigTextures"] = forest.twigTexturePaths();
    json["castShadows"] = forest.castsShadows();
    json["wind"] = forest.wind();
    json["barkBumpForce"] = forest.barkBumpForce();
    json["alphaCut"] = forest.alphaCut();
    json["impostors"] = forest.impostorsEnabled();
    json["swapDistance"] = forest.swapDistance();
    json["swapBand"] = forest.swapBand();
    json["impostorWidth"] = forest.impostorWidth();
    json["drawDistance"] = forest.drawDistance();
    json["scaleMinimum"] = forest.scaleMinimum();
    json["scaleMaximum"] = forest.scaleMaximum();
    json["seed"] = forest.seed();
    json["species"] = nlohmann::json::array();
    for (u32 i = 0; i < forest.speciesCount(); ++i)
        json["species"].push_back({{"params", writeTreeParams(forest.speciesParams(i))},
                                    {"height", forest.speciesHeight(i)},
                                    {"weight", forest.speciesWeight(i)},
                                    {"twigTexture", forest.speciesTwigTexture(i)},
                                    {"barkMaterial", writeMaterial(forest.material(i, 0))},
                                    {"twigMaterial", writeMaterial(forest.material(i, 1))}});
    json["instances"] = nlohmann::json::array();
    for (u32 i = 0; i < forest.instanceCount(); ++i)
        json["instances"].push_back({{"position", writeVec3(forest.instancePosition(i))},
                                      {"scale", forest.instanceScale(i)},
                                      {"yaw", glm::degrees(forest.instanceYaw(i))},
                                      {"species", forest.instanceSpecies(i)}});
    return json;
}

void readForest(GameObject& object, const nlohmann::json& json, const std::string& path,
                SceneLoadResult& result)
{
    Forest* forest = object.addComponent<Forest>();
    if (!forest)
    {
        result.addError(path, "object already has a Forest component");
        return;
    }
    const auto barkAlbedo = json.find("barkAlbedo");
    const auto barkNormal = json.find("barkNormal");
    if (barkAlbedo != json.end() && barkAlbedo->is_string())
        forest->setBarkTexture(barkAlbedo->get<std::string>(),
                               barkNormal != json.end() && barkNormal->is_string() ? barkNormal->get<std::string>() : std::string());
    const auto twigs = json.find("twigTextures");
    if (twigs != json.end() && twigs->is_array())
    {
        std::vector<std::string> paths;
        for (const auto& twig : *twigs)
            if (twig.is_string())
                paths.push_back(twig.get<std::string>());
        forest->setTwigTextures(paths);
    }
    const auto species = json.find("species");
    if (species != json.end() && species->is_array())
        for (const auto& entry : *species)
        {
            if (!entry.is_object()) continue;
            const auto params = entry.find("params");
            const s32 index = forest->addSpecies(params != entry.end() && params->is_object() ? readTreeParams(*params) : TreeParams(),
                                                 readNumberOr(entry, "height", 14.0f),
                                                 readNumberOr(entry, "weight", 1.0f),
                                                 static_cast<u32>(readNumberOr(entry, "twigTexture", 0.0f)));
            if (index >= 0)
            {
                const auto bark = entry.find("barkMaterial");
                const auto twig = entry.find("twigMaterial");
                if (bark != entry.end() && bark->is_object()) readMaterial(*bark, forest->material(index, 0), path + ".barkMaterial", result);
                if (twig != entry.end() && twig->is_object()) readMaterial(*twig, forest->material(index, 1), path + ".twigMaterial", result);
            }
        }
    const auto instances = json.find("instances");
    if (instances != json.end() && instances->is_array())
        for (const auto& entry : *instances)
        {
            glm::vec3 position;
            const auto p = entry.find("position");
            if (p == entry.end() || !readVec3(*p, position)) continue;
            forest->plant(position, static_cast<u32>(readNumberOr(entry, "species", 0.0f)),
                          readNumberOr(entry, "scale", 1.0f), readNumberOr(entry, "yaw", 0.0f));
        }
    forest->setCastShadows(readBoolOr(json, "castShadows", true));
    forest->setWind(readNumberOr(json, "wind", forest->wind()));
    forest->setBarkBumpForce(readNumberOr(json, "barkBumpForce", forest->barkBumpForce()));
    forest->setAlphaCut(readNumberOr(json, "alphaCut", forest->alphaCut()));
    forest->setImpostorsEnabled(readBoolOr(json, "impostors", forest->impostorsEnabled()));
    forest->setSwapDistance(readNumberOr(json, "swapDistance", forest->swapDistance()));
    forest->setSwapBand(readNumberOr(json, "swapBand", forest->swapBand()));
    forest->setImpostorWidth(readNumberOr(json, "impostorWidth", forest->impostorWidth()));
    forest->setDrawDistance(readNumberOr(json, "drawDistance", forest->drawDistance()));
    forest->setScaleRange(readNumberOr(json, "scaleMinimum", forest->scaleMinimum()),
                          readNumberOr(json, "scaleMaximum", forest->scaleMaximum()));
    const auto seed = json.find("seed");
    u64 seedValue = 0;
    if (seed != json.end() && readNonNegativeInteger(*seed, seedValue) &&
        seedValue <= std::numeric_limits<u32>::max())
        forest->setSeed(static_cast<u32>(seedValue));
    forest->setActive(readBoolOr(json, "active", true));
}

nlohmann::json writeGrass(Grass& grass)
{
    nlohmann::json json{{"type", "Grass"}, {"version", 3}, {"active", grass.active()},
                        {"atlas", grass.atlasFile()}, {"height", grass.height()},
                        {"width", grass.width()}, {"wind", grass.wind()},
                        {"alphaCut", grass.alphaCut()}, {"cameraBend", grass.cameraBend()},
                        {"drawDistance", grass.drawDistance()}, {"stiffness", grass.stiffness()},
                        {"drag", grass.drag()}, {"softFringe", grass.softFringe()},
                        {"seed", grass.seed()}, {"regions", nlohmann::json::array()},
                        {"clumps", nlohmann::json::array()}};
    for (u32 i = 0; i < grass.regionCount(); ++i)
    {
        GrassAtlasRect region;
        f32 weight = 0.0f;
        if (grass.region(i, region, weight))
            json["regions"].push_back({{"texMulAdd", writeVec4(region.texMulAdd)},
                                       {"sizeAspect", writeVec4(region.sizeAspect)},
                                       {"weight", weight}});
    }
    for (u32 i = 0; i < grass.count(); ++i)
    {
        GrassClump clump;
        if (grass.clump(i, clump))
            json["clumps"].push_back({{"positionScale", writeVec4(clump.positionScale)},
                                      {"normalRotation", writeVec4(clump.normalRotation)},
                                      {"rect", writeVec4(clump.rect)}});
    }
    return json;
}

void readGrass(GameObject& object, const nlohmann::json& json, const std::string& path,
               SceneLoadResult& result)
{
    Grass* grass = object.addComponent<Grass>();
    if (!grass)
    {
        result.addError(path, "object already has a Grass component");
        return;
    }
    const auto atlas = json.find("atlas");
    if (atlas != json.end() && atlas->is_string() && !atlas->get<std::string>().empty())
        grass->loadAtlas(atlas->get<std::string>());
    const auto regions = json.find("regions");
    if (regions != json.end() && regions->is_array())
        for (const auto& value : *regions)
        {
            if (!value.is_object()) continue;
            GrassAtlasRect region;
            const auto texMulAdd = value.find("texMulAdd");
            const auto sizeAspect = value.find("sizeAspect");
            if (texMulAdd == value.end() || sizeAspect == value.end() ||
                !readVec4(*texMulAdd, region.texMulAdd) || !readVec4(*sizeAspect, region.sizeAspect))
                continue;
            grass->addRegion(region, readNumberOr(value, "weight", 1.0f));
        }
    const auto clumps = json.find("clumps");
    if (clumps != json.end() && clumps->is_array())
        for (const auto& value : *clumps)
        {
            if (!value.is_object()) continue;
            GrassClump clump;
            const auto positionScale = value.find("positionScale");
            const auto normalRotation = value.find("normalRotation");
            const auto rect = value.find("rect");
            if (positionScale == value.end() || normalRotation == value.end() || rect == value.end() ||
                !readVec4(*positionScale, clump.positionScale) ||
                !readVec4(*normalRotation, clump.normalRotation) || !readVec4(*rect, clump.rect))
                continue;
            grass->plant(clump);
        }
    grass->setHeight(readNumberOr(json, "height", grass->height()));
    grass->setWidth(readNumberOr(json, "width", grass->width()));
    grass->setWind(readNumberOr(json, "wind", grass->wind()));
    grass->setAlphaCut(readNumberOr(json, "alphaCut", grass->alphaCut()));
    grass->setCameraBend(readNumberOr(json, "cameraBend", grass->cameraBend()));
    grass->setDrawDistance(readNumberOr(json, "drawDistance", grass->drawDistance()));
    grass->setStiffness(readNumberOr(json, "stiffness", grass->stiffness()));
    grass->setDrag(readNumberOr(json, "drag", grass->drag()));
    const auto seed = json.find("seed");
    u64 seedValue = 0;
    if (seed != json.end() && readNonNegativeInteger(*seed, seedValue) && seedValue <= std::numeric_limits<u32>::max())
        grass->setSeed(static_cast<u32>(seedValue));
    const auto soft = json.find("softFringe");
    if (soft != json.end() && soft->is_boolean())
        grass->setSoftFringe(soft->get<bool>());
    const auto active = json.find("active");
    if (active != json.end() && active->is_boolean())
        grass->setActive(active->get<bool>());
}

nlohmann::json writeHair(Hair& hair)
{
    return nlohmann::json{{"type", "Hair"}, {"version", 1}, {"active", hair.active()},
                          {"texture", hair.textureFile()}, {"strandCount", hair.strandCount()},
                          {"submesh", hair.submesh()}, {"seed", hair.seed()},
                          {"minimumGrowthNormalY", hair.minimumGrowthNormalY()},
                          {"segments", hair.segments()}, {"followers", hair.followers()},
                          {"minimumLength", hair.minimumLength()},
                          {"maximumLength", hair.maximumLength()}, {"width", hair.width()},
                          {"stiffness", hair.stiffness()}, {"drag", hair.drag()},
                          {"gravity", hair.gravity()}, {"wind", hair.wind()},
                          {"drawDistance", hair.drawDistance()}, {"alphaCut", hair.alphaCut()},
                          {"roughness", hair.roughness()},
                          {"specularStrength", hair.specularStrength()},
                          {"specularTint", hair.specularTint()},
                          {"transmission", hair.transmission()},
                          {"color", writeVec3(hair.color())},
                          {"softFringe", hair.softFringe()}};
}

void readHair(GameObject& object, const nlohmann::json& json, const std::string& path,
              SceneLoadResult& result)
{
    Hair* hair = object.addComponent<Hair>();
    if (!hair)
    {
        result.addError(path, "object already has a Hair component");
        return;
    }
    const auto readU32 = [&](const char* name, u32 fallback)
    {
        const auto field = json.find(name);
        u64 value = fallback;
        if (field != json.end() && readNonNegativeInteger(*field, value) &&
            value <= std::numeric_limits<u32>::max())
            return static_cast<u32>(value);
        return fallback;
    };
    hair->setStrandCount(readU32("strandCount", hair->strandCount()));
    hair->setSubmesh(readU32("submesh", hair->submesh()));
    hair->setSeed(readU32("seed", hair->seed()));
    hair->setMinimumGrowthNormalY(
        readNumberOr(json, "minimumGrowthNormalY", hair->minimumGrowthNormalY()));
    hair->setSegments(readU32("segments", hair->segments()));
    hair->setFollowers(readU32("followers", hair->followers()));
    hair->setLengthRange(readNumberOr(json, "minimumLength", hair->minimumLength()),
                         readNumberOr(json, "maximumLength", hair->maximumLength()));
    hair->setWidth(readNumberOr(json, "width", hair->width()));
    hair->setStiffness(readNumberOr(json, "stiffness", hair->stiffness()));
    hair->setDrag(readNumberOr(json, "drag", hair->drag()));
    hair->setGravity(readNumberOr(json, "gravity", hair->gravity()));
    hair->setWind(readNumberOr(json, "wind", hair->wind()));
    hair->setDrawDistance(readNumberOr(json, "drawDistance", hair->drawDistance()));
    hair->setAlphaCut(readNumberOr(json, "alphaCut", hair->alphaCut()));
    hair->setRoughness(readNumberOr(json, "roughness", hair->roughness()));
    hair->setSpecularStrength(
        readNumberOr(json, "specularStrength", hair->specularStrength()));
    hair->setSpecularTint(readNumberOr(json, "specularTint", hair->specularTint()));
    hair->setTransmission(readNumberOr(json, "transmission", hair->transmission()));
    glm::vec3 color;
    const auto colorField = json.find("color");
    if (colorField != json.end() && readVec3(*colorField, color))
        hair->setColor(color);
    hair->setSoftFringe(readBoolOr(json, "softFringe", hair->softFringe()));
    const auto texture = json.find("texture");
    if (texture != json.end() && texture->is_string() && !texture->get<std::string>().empty())
        hair->loadTexture(texture->get<std::string>());
    hair->setActive(readBoolOr(json, "active", true));
    // Roots are deterministic derived data, so scene files stay compact.
    // MeshRenderer precedes Hair in writeComponents(), making regeneration
    // immediately possible for files produced by this serializer.
    if (!hair->generate())
        result.addWarning(path, "hair roots could not be regenerated; assign a rebuildable scalp mesh");
}

void readTerrain(GameObject& object, const nlohmann::json& json, const std::string& path,
                 SceneLoadResult& result)
{
    Terrain* terrain = object.addComponent<Terrain>();
    if (!terrain)
    {
        result.addError(path, "object already has a Terrain component");
        return;
    }
    const auto heightmap = json.find("heightmap");
    const f32 uvTiles = readNumberOr(json, "uvTiles", 1.0f);
    if (heightmap != json.end() && heightmap->is_string() && !heightmap->get<std::string>().empty())
    {
        terrain->loadFile(heightmap->get<std::string>().c_str(), readNumberOr(json, "cellSize", 1.0f),
                          readNumberOr(json, "heightScale", 32.0f),
                          static_cast<u32>(glm::max(1.0f, readNumberOr(json, "maxLod", 6.0f))),
                          uvTiles);
    }
    const auto vegetationMask = json.find("vegetationMask");
    if (vegetationMask != json.end() && vegetationMask->is_string() &&
        !vegetationMask->get<std::string>().empty() &&
        !terrain->loadVegetationMask(vegetationMask->get<std::string>().c_str()))
        result.addWarning(path, "terrain vegetation mask could not be loaded");
    terrain->setUvTiles(uvTiles);
    const auto receive = json.find("receiveShadows");
    if (receive != json.end() && receive->is_boolean())
        terrain->setReceiveShadows(receive->get<bool>());
    const auto material = json.find("material");
    if (material != json.end() && material->is_object())
        readMaterial(*material, terrain->material(), path + ".material", result);
    terrain->material().flags |= MaterialLit | MaterialTerrain;
    const auto surfaceSplat = json.find("surfaceSplat");
    if (surfaceSplat != json.end() && surfaceSplat->is_string() &&
        !surfaceSplat->get<std::string>().empty() &&
        !terrain->loadSurfaceSplat(surfaceSplat->get<std::string>().c_str()))
        result.addWarning(path, "terrain surface splat map could not be loaded");
    const auto grassGeneration = json.find("grassGeneration");
    if (grassGeneration != json.end())
        readTerrainVegetation(*grassGeneration, terrain->grassGenerationSettings());
    const auto treeGeneration = json.find("treeGeneration");
    if (treeGeneration != json.end())
        readTerrainVegetation(*treeGeneration, terrain->treeGenerationSettings());
    const auto active = json.find("active");
    if (active != json.end() && active->is_boolean())
        terrain->setActive(active->get<bool>());
}

void readTiledTerrain(GameObject& object, const nlohmann::json& json, const std::string& path,
                      SceneLoadResult& result)
{
    TiledTerrain* terrain = object.addComponent<TiledTerrain>();
    if (!terrain)
    {
        result.addError(path, "object already has a TiledTerrain component");
        return;
    }

    // Applied before loadTilemap() below so its own rebuild is the only one -
    // each of these setters rebuilds immediately once the tile map is no
    // longer empty, and the map is still empty at this point.
    terrain->setTilesInSide(static_cast<int>(readNumberOr(json, "tilesInSide", 8.0f)));
    terrain->setPatchLength(readNumberOr(json, "patchLength", 1.0f));
    terrain->setTilesPerPatch(static_cast<int>(readNumberOr(json, "tilesPerPatch", 8.0f)));
    terrain->setDefaultTile(static_cast<u8>(readNumberOr(json, "defaultTile", 0.0f)));
    const auto atlasMaterial = json.find("atlasMaterial");
    if (atlasMaterial != json.end() && atlasMaterial->is_string())
        terrain->setAtlasMaterial(atlasMaterial->get<std::string>());
    const auto atlasTexture = json.find("atlasTexture");
    if (atlasTexture != json.end() && atlasTexture->is_string())
        terrain->setAtlasTexture(atlasTexture->get<std::string>());

    const u32 mapWidth = static_cast<u32>(glm::max(0.0f, readNumberOr(json, "mapWidth", 0.0f)));
    const u32 mapHeight = static_cast<u32>(glm::max(0.0f, readNumberOr(json, "mapHeight", 0.0f)));
    const auto tiles = json.find("tiles");
    if (mapWidth > 0 && mapHeight > 0 && tiles != json.end() && tiles->is_array() &&
        tiles->size() == static_cast<usize>(mapWidth) * mapHeight)
    {
        std::vector<u8> buffer;
        buffer.reserve(tiles->size());
        for (const nlohmann::json& value : *tiles)
            buffer.push_back(static_cast<u8>(value.is_number() ? value.get<int>() : 0));
        terrain->loadTilemap(mapWidth, mapHeight, buffer.data());
    }
    else if (mapWidth > 0 && mapHeight > 0)
        result.addWarning(path, "TiledTerrain tile grid missing or size mismatch");

    const auto active = json.find("active");
    if (active != json.end() && active->is_boolean())
        terrain->setActive(active->get<bool>());
}

void readVoxelBlocks(VoxelWorldComponent& voxelWorld, const nlohmann::json& json,
                     const std::string& path, SceneLoadResult& result)
{
    const auto blocks = json.find("blocks");
    if (blocks == json.end() || !blocks->is_array() || blocks->empty())
        return;

    // The palette is authoritative when the scene carries one: ids are
    // positional, and a world's blocks refer to them by index.
    voxelWorld.resetBlocksToDefault();
    Voxel::BlockId id = 1;
    for (const nlohmann::json& entry : *blocks)
    {
        if (!entry.is_object())
            continue;
        Voxel::BlockDefinition definition;
        const auto name = entry.find("name");
        if (name == entry.end() || !name->is_string() || name->get<std::string>().empty())
        {
            result.addError(path, "voxel block without a name");
            continue;
        }
        definition.name = name->get<std::string>();
        definition.solid = readBoolOr(entry, "solid", true);
        definition.transparent = readBoolOr(entry, "transparent", false);
        definition.blocksLight = readBoolOr(entry, "blocksLight", true);
        definition.emittedLight = static_cast<u8>(readNumberOr(entry, "emittedLight", 0.0f));
        definition.renderType =
            static_cast<Voxel::BlockRenderType>(readNumberOr(entry, "renderType", 0.0f));

        const auto faces = entry.find("faces");
        if (faces != entry.end() && faces->is_array())
        {
            for (usize face = 0; face < definition.faces.size() && face < faces->size(); ++face)
            {
                const nlohmann::json& source = (*faces)[face];
                if (!source.is_object())
                    continue;
                Voxel::BlockFaceMaterial& target = definition.faces[face];
                target.atlasX = static_cast<u16>(readNumberOr(source, "atlasX", 0.0f));
                target.atlasY = static_cast<u16>(readNumberOr(source, "atlasY", 0.0f));
                target.rotation =
                    static_cast<Voxel::BlockFaceRotation>(readNumberOr(source, "rotation", 0.0f));
                target.flipVertical = readBoolOr(source, "flipVertical", false);
            }
        }

        if (id < voxelWorld.blockCount())
            voxelWorld.setBlockDefinition(id, definition);
        else
            voxelWorld.addBlock(definition);
        ++id;
    }
}

void readVoxelWorld(GameObject& object, const nlohmann::json& json, const std::string& path,
                    SceneLoadResult& result)
{
    VoxelWorldComponent* voxelWorld = object.addComponent<VoxelWorldComponent>();
    if (!voxelWorld)
    {
        result.addError(path, "object already has a VoxelWorld component");
        return;
    }
    u64 seed = 0;
    const auto seedField = json.find("seed");
    if (seedField != json.end() && readNonNegativeInteger(*seedField, seed) &&
        seed <= std::numeric_limits<u32>::max())
        voxelWorld->setSeed(static_cast<u32>(seed));
    voxelWorld->setChunkRadius(static_cast<s32>(readNumberOr(json, "chunkRadius", 2.0f)));
    // Both ends of each range go in together: setting them one at a time
    // clamps the first against the value that has not been read yet.
    voxelWorld->setWorldHeightRange(
        static_cast<s32>(readNumberOr(json, "minWorldY", 0.0f)),
        static_cast<s32>(readNumberOr(json, "maxWorldY", 127.0f)));
    voxelWorld->setWaterLevel(static_cast<s32>(readNumberOr(json, "waterLevel", 40.0f)));
    voxelWorld->setBaseSurfaceHeight(readNumberOr(json, "baseSurfaceHeight", 48.0f));
    voxelWorld->setContinentalAmplitude(readNumberOr(json, "continentalAmplitude", 26.0f));
    voxelWorld->setDetailAmplitude(readNumberOr(json, "detailAmplitude", 7.0f));
    voxelWorld->setSurfaceHeightRange(
        static_cast<s32>(readNumberOr(json, "minSurfaceHeight", 8.0f)),
        static_cast<s32>(readNumberOr(json, "maxSurfaceHeight", 110.0f)));
    voxelWorld->setReliefFrequency(readNumberOr(json, "reliefFrequency", 0.0035f));
    voxelWorld->setBiomes(readBoolOr(json, "biomes", true));
    voxelWorld->setBiomeFrequency(readNumberOr(json, "biomeFrequency", 0.0045f));
    voxelWorld->setCaves(readBoolOr(json, "caves", true));
    voxelWorld->setCaveFrequency(readNumberOr(json, "caveFrequency", 0.045f));
    voxelWorld->setCaveThreshold(readNumberOr(json, "caveThreshold", 0.86f));
    voxelWorld->setCaveCeiling(static_cast<s32>(readNumberOr(json, "caveCeiling", 2.0f)));
    voxelWorld->setTrees(readBoolOr(json, "trees", true));
    voxelWorld->setTreeDensity(readNumberOr(json, "treeDensity", 1.0f));
    voxelWorld->setOres(readBoolOr(json, "ores", true));
    voxelWorld->setFlat(readBoolOr(json, "flat", false));
    voxelWorld->setAmbientOcclusion(readBoolOr(json, "ambientOcclusion", true));
    readVoxelBlocks(*voxelWorld, json, path, result);
    voxelWorld->setMaxUploadsPerFrame(
        static_cast<u32>(readNumberOr(json, "maxUploadsPerFrame", 4.0f)));
    voxelWorld->setMaxGenerationJobs(
        static_cast<u32>(readNumberOr(json, "maxGenerationJobs", 8.0f)));
    voxelWorld->setMaxMeshJobs(static_cast<u32>(readNumberOr(json, "maxMeshJobs", 8.0f)));
    voxelWorld->setBounded(readBoolOr(json, "bounded", false));
    voxelWorld->setBoundsMinX(static_cast<s32>(readNumberOr(json, "boundsMinX", -8.0f)));
    voxelWorld->setBoundsMaxX(static_cast<s32>(readNumberOr(json, "boundsMaxX", 8.0f)));
    voxelWorld->setBoundsMinZ(static_cast<s32>(readNumberOr(json, "boundsMinZ", -8.0f)));
    voxelWorld->setBoundsMaxZ(static_cast<s32>(readNumberOr(json, "boundsMaxZ", 8.0f)));
    const auto atlas = json.find("atlasFile");
    if (atlas != json.end() && atlas->is_string())
        voxelWorld->setAtlasFile(atlas->get<std::string>());
    const auto edits = json.find("editsFile");
    if (edits != json.end() && edits->is_string() && !edits->get<std::string>().empty())
    {
        const std::string file = edits->get<std::string>();
        // A world whose edit file went missing still loads: the terrain is
        // reproduced from the seed, and only what somebody changed is lost.
        if (!voxelWorld->loadEdits(file.c_str()))
            result.addError(path, "voxel edits '" + file + "' could not be read");
    }
    u64 originObjectId = 0;
    const auto origin = json.find("originObjectId");
    if (origin != json.end() && readNonNegativeInteger(*origin, originObjectId))
        voxelWorld->setOriginObjectId(originObjectId);
    const auto active = json.find("active");
    if (active != json.end() && active->is_boolean())
        voxelWorld->setActive(active->get<bool>());
}

nlohmann::json writeCamera(Camera& camera)
{
    nlohmann::json json;
    json["type"] = "Camera";
    json["version"] = 1;
    json["active"] = camera.active();
    json["projection"] = cameraProjectionName(camera.projectionMode());
    // Both written unconditionally rather than only the one the current mode
    // uses - a flat, always-present schema is simpler to read back than a
    // shape that changes with "projection".
    json["fieldOfView"] = camera.fieldOfView();
    json["orthographicSize"] = camera.orthographicSize();
    json["aspect"] = camera.aspect();
    json["near"] = camera.nearPlane();
    json["far"] = camera.farPlane();
    json["recording"] = camera.recording();
    json["recordWidth"] = camera.recordWidth();
    json["recordHeight"] = camera.recordHeight();
    return json;
}

void readCamera(GameObject& object, const nlohmann::json& json, const std::string& path,
                SceneLoadResult& result)
{
    CameraProjection projection = CameraProjection::Perspective;
    const auto projectionField = json.find("projection");
    if (projectionField == json.end() || !projectionField->is_string() ||
        !cameraProjectionFromName(projectionField->get<std::string>(), projection))
    {
        result.addError(path + ".projection", "missing or not one of Perspective/Orthographic");
        return;
    }

    f32 fieldOfView = 0.0f, orthographicSize = 0.0f, aspect = 0.0f, nearPlane = 0.0f,
        farPlane = 0.0f;
    bool ok = true;
    ok &= readFloatField(json, "fieldOfView", fieldOfView, path, result);
    ok &= readFloatField(json, "orthographicSize", orthographicSize, path, result);
    ok &= readFloatField(json, "aspect", aspect, path, result);
    ok &= readFloatField(json, "near", nearPlane, path, result);
    ok &= readFloatField(json, "far", farPlane, path, result);
    if (!ok)
        return;

    Camera* camera = object.addComponent<Camera>();
    if (!camera)
    {
        result.addError(path, "object already has a Camera component");
        return;
    }
    if (projection == CameraProjection::Perspective)
        camera->setPerspective(fieldOfView, aspect, nearPlane, farPlane);
    else
        camera->setOrthographic(orthographicSize, aspect, nearPlane, farPlane);

    // Size before recording: turning it on with the wrong size would render
    // one frame at the default resolution before the real one arrives.
    camera->setRecordSize(static_cast<u32>(readNumberOr(json, "recordWidth", 640.0f)),
                          static_cast<u32>(readNumberOr(json, "recordHeight", 480.0f)));
    camera->setRecording(readBoolOr(json, "recording", false));

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        camera->setActive(false);
}

// -------------------------------------------------------------------- Light

const char* lightTypeName(LightType type)
{
    switch (type)
    {
    case LightType::Directional:
        return "Directional";
    case LightType::Point:
        return "Point";
    case LightType::Spot:
        return "Spot";
    case LightType::Rectangle:
        return "Rectangle";
    }
    return "Point";
}

bool lightTypeFromName(const std::string& name, LightType& out)
{
    if (name == "Directional")
    {
        out = LightType::Directional;
        return true;
    }
    if (name == "Point")
    {
        out = LightType::Point;
        return true;
    }
    if (name == "Spot")
    {
        out = LightType::Spot;
        return true;
    }
    if (name == "Rectangle")
    {
        out = LightType::Rectangle;
        return true;
    }
    return false;
}

const char* billboardModeName(BillboardMode mode)
{
    switch (mode)
    {
    case BillboardMode::Free:
        return "Free";
    case BillboardMode::Upright:
        return "Upright";
    case BillboardMode::Fixed:
        return "Fixed";
    }
    return "Free";
}

bool billboardModeFromName(const std::string& name, BillboardMode& out)
{
    if (name == "Free")
    {
        out = BillboardMode::Free;
        return true;
    }
    if (name == "Upright")
    {
        out = BillboardMode::Upright;
        return true;
    }
    if (name == "Fixed")
    {
        out = BillboardMode::Fixed;
        return true;
    }
    return false;
}

const char* billboardBlendName(BatchRenderer::BlendMode mode)
{
    switch (mode)
    {
    case BatchRenderer::BlendMode::Alpha:
        return "Alpha";
    case BatchRenderer::BlendMode::Additive:
        return "Additive";
    case BatchRenderer::BlendMode::Multiplied:
        return "Multiplied";
    case BatchRenderer::BlendMode::AddColors:
        return "AddColors";
    case BatchRenderer::BlendMode::SubtractColors:
        return "SubtractColors";
    }
    return "Alpha";
}

bool billboardBlendFromName(const std::string& name, BatchRenderer::BlendMode& out)
{
    if (name == "Alpha")
    {
        out = BatchRenderer::BlendMode::Alpha;
        return true;
    }
    if (name == "Additive")
    {
        out = BatchRenderer::BlendMode::Additive;
        return true;
    }
    if (name == "Multiplied")
    {
        out = BatchRenderer::BlendMode::Multiplied;
        return true;
    }
    if (name == "AddColors")
    {
        out = BatchRenderer::BlendMode::AddColors;
        return true;
    }
    if (name == "SubtractColors")
    {
        out = BatchRenderer::BlendMode::SubtractColors;
        return true;
    }
    return false;
}

const char* textAlignName(TextAlign align)
{
    switch (align)
    {
    case TextAlign::Left:
        return "Left";
    case TextAlign::Center:
        return "Center";
    case TextAlign::Right:
        return "Right";
    }
    return "Left";
}

bool textAlignFromName(const std::string& name, TextAlign& out)
{
    if (name == "Left")
    {
        out = TextAlign::Left;
        return true;
    }
    if (name == "Center")
    {
        out = TextAlign::Center;
        return true;
    }
    if (name == "Right")
    {
        out = TextAlign::Right;
        return true;
    }
    return false;
}

const char* particleEffectModeName(ParticleEffectMode mode)
{
    switch (mode)
    {
    case ParticleEffectMode::OneShot:
        return "OneShot";
    case ParticleEffectMode::Continuous:
        return "Continuous";
    }
    return "OneShot";
}

bool particleEffectModeFromName(const std::string& name, ParticleEffectMode& out)
{
    if (name == "OneShot")
    {
        out = ParticleEffectMode::OneShot;
        return true;
    }
    if (name == "Continuous")
    {
        out = ParticleEffectMode::Continuous;
        return true;
    }
    return false;
}

nlohmann::json writeLight(Light& light)
{
    nlohmann::json json;
    json["type"] = "Light";
    json["version"] = 1;
    json["active"] = light.active();
    json["lightType"] = lightTypeName(light.lightType());
    json["color"] = {light.color().x, light.color().y, light.color().z};
    json["intensity"] = light.intensity();
    json["castShadows"] = light.castsShadows();
    json["volumetric"] = light.volumetric();

    // Every subtype field is written unconditionally, same convention as
    // Camera's two projections above - unused ones for the current
    // lightType just carry their subtype's default.
    f32 range = 0.0f, innerAngle = 0.0f, outerAngle = 0.0f, width = 0.0f, height = 0.0f;
    switch (light.lightType())
    {
    case LightType::Point:
        range = static_cast<PointLight&>(light).range();
        break;
    case LightType::Spot:
    {
        SpotLight& spot = static_cast<SpotLight&>(light);
        range = spot.range();
        innerAngle = spot.innerAngle();
        outerAngle = spot.outerAngle();
        break;
    }
    case LightType::Rectangle:
    {
        RectangleLight& rectangle = static_cast<RectangleLight&>(light);
        range = rectangle.range();
        width = rectangle.width();
        height = rectangle.height();
        break;
    }
    case LightType::Directional:
        break;
    }
    json["range"] = range;
    json["innerAngle"] = innerAngle;
    json["outerAngle"] = outerAngle;
    json["width"] = width;
    json["height"] = height;
    return json;
}

void readLight(GameObject& object, const nlohmann::json& json, const std::string& path,
               SceneLoadResult& result)
{
    LightType lightType = LightType::Point;
    const auto lightTypeField = json.find("lightType");
    if (lightTypeField == json.end() || !lightTypeField->is_string() ||
        !lightTypeFromName(lightTypeField->get<std::string>(), lightType))
    {
        result.addError(path + ".lightType",
                        "missing or not one of Directional/Point/Spot/Rectangle");
        return;
    }

    glm::vec3 color(1.0f);
    const auto colorField = json.find("color");
    if (colorField == json.end() || !readVec3(*colorField, color))
    {
        result.addError(path + ".color", "expected [r, g, b] of finite numbers");
        return;
    }
    f32 intensity = 0.0f;
    if (!readFloatField(json, "intensity", intensity, path, result))
        return;

    bool castShadows = false;
    const auto castField = json.find("castShadows");
    if (castField != json.end() && castField->is_boolean())
        castShadows = castField->get<bool>();
    bool volumetric = false;
    const auto volumetricField = json.find("volumetric");
    if (volumetricField != json.end() && volumetricField->is_boolean())
        volumetric = volumetricField->get<bool>();

    // Only the fields the resolved subtype actually consumes are required.
    f32 range = 0.0f, innerAngle = 0.0f, outerAngle = 0.0f, width = 0.0f, height = 0.0f;
    const bool needsRange = lightType == LightType::Point || lightType == LightType::Spot ||
                            lightType == LightType::Rectangle;
    if (needsRange && !readFloatField(json, "range", range, path, result))
        return;
    if (lightType == LightType::Spot &&
        (!readFloatField(json, "innerAngle", innerAngle, path, result) ||
         !readFloatField(json, "outerAngle", outerAngle, path, result)))
        return;
    if (lightType == LightType::Rectangle &&
        (!readFloatField(json, "width", width, path, result) ||
         !readFloatField(json, "height", height, path, result)))
        return;

    Light* light = nullptr;
    switch (lightType)
    {
    case LightType::Directional:
        light = object.addComponent<DirectionalLight>();
        break;
    case LightType::Point:
        if (PointLight* point = object.addComponent<PointLight>())
        {
            point->setRange(range);
            light = point;
        }
        break;
    case LightType::Spot:
        if (SpotLight* spot = object.addComponent<SpotLight>())
        {
            spot->setRange(range);
            spot->setAngles(innerAngle, outerAngle);
            light = spot;
        }
        break;
    case LightType::Rectangle:
        if (RectangleLight* rectangle = object.addComponent<RectangleLight>())
        {
            rectangle->setRange(range);
            rectangle->setSize(width, height);
            light = rectangle;
        }
        break;
    }
    if (!light)
    {
        result.addError(path, "object already has a Light component");
        return;
    }
    light->setColor(color);
    light->setIntensity(intensity);
    light->setCastShadows(castShadows);
    light->setVolumetric(volumetric);

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        light->setActive(false);
}

// ------------------------------------------------------------------ Material

// A material's flags are a bitmask, not one enum value - written as a list of
// stable names so a bit's numeric position can move without breaking a saved
// file, the same reasoning MaterialSlotNames.h already applies to slots.
nlohmann::json writeMaterialFlags(u32 flags)
{
    nlohmann::json array = nlohmann::json::array();
    u32 count = 0;
    const MaterialFlagName* entries = MaterialManager::flagNames(count);
    for (u32 i = 0; i < count; ++i)
        if (flags & entries[i].bit)
            array.push_back(entries[i].name);
    return array;
}

u32 readMaterialFlags(const nlohmann::json& array, const std::string& path, SceneLoadResult& result)
{
    u32 flags = 0;
    if (!array.is_array())
    {
        result.addError(path, "expected an array of flag names");
        return flags;
    }
    for (const nlohmann::json& entry : array)
    {
        if (!entry.is_string())
        {
            result.addError(path, "flag entries must be strings");
            continue;
        }
        const std::string name = entry.get<std::string>();
        const u32 bit = MaterialManager::flagBit(name.c_str());
        if (bit != 0)
            flags |= bit;
        else
            result.addWarning(path, "unknown material flag '" + name + "', ignored");
    }
    return flags;
}

const char* blendModeName(BlendMode mode)
{
    switch (mode)
    {
    case BlendMode::Opaque:
        return "Opaque";
    case BlendMode::Alpha:
        return "Alpha";
    case BlendMode::Additive:
        return "Additive";
    case BlendMode::Multiply:
        return "Multiply";
    case BlendMode::PremultipliedAlpha:
        return "PremultipliedAlpha";
    case BlendMode::AddColors:
        return "AddColors";
    case BlendMode::SubtractColors:
        return "SubtractColors";
    }
    return "Opaque";
}

bool blendModeFromName(const std::string& name, BlendMode& out)
{
    static const std::pair<const char*, BlendMode> kModes[] = {
        {"Opaque", BlendMode::Opaque},
        {"Alpha", BlendMode::Alpha},
        {"Additive", BlendMode::Additive},
        {"Multiply", BlendMode::Multiply},
        {"PremultipliedAlpha", BlendMode::PremultipliedAlpha},
        {"AddColors", BlendMode::AddColors},
        {"SubtractColors", BlendMode::SubtractColors},
    };
    for (const auto& entry : kModes)
        if (name == entry.first)
        {
            out = entry.second;
            return true;
        }
    return false;
}

const char* cullModeName(CullMode mode)
{
    switch (mode)
    {
    case CullMode::None:
        return "None";
    case CullMode::Back:
        return "Back";
    case CullMode::Front:
        return "Front";
    }
    return "Back";
}

bool cullModeFromName(const std::string& name, CullMode& out)
{
    if (name == "None")
    {
        out = CullMode::None;
        return true;
    }
    if (name == "Back")
    {
        out = CullMode::Back;
        return true;
    }
    if (name == "Front")
    {
        out = CullMode::Front;
        return true;
    }
    return false;
}

nlohmann::json writeMaterialParams(const MaterialParams& params)
{
    nlohmann::json json;
    json["baseColor"] = writeVec4(params.baseColor);
    json["emissive"] = writeVec4(params.emissive);
    json["surface"] = writeVec4(params.surface);
    json["uvTransform"] = writeVec4(params.uvTransform);
    json["uvAnim"] = writeVec4(params.uvAnim);
    json["sequence"] = writeVec4(params.sequence);
    json["custom0"] = writeVec4(params.custom0);
    json["custom1"] = writeVec4(params.custom1);
    return json;
}

bool readMaterialParams(const nlohmann::json& json, MaterialParams& out, const std::string& path,
                        SceneLoadResult& result)
{
    bool ok = true;
    ok &= readVec4Field(json, "baseColor", out.baseColor, path, result);
    ok &= readVec4Field(json, "emissive", out.emissive, path, result);
    ok &= readVec4Field(json, "surface", out.surface, path, result);
    ok &= readVec4Field(json, "uvTransform", out.uvTransform, path, result);
    ok &= readVec4Field(json, "uvAnim", out.uvAnim, path, result);
    ok &= readVec4Field(json, "sequence", out.sequence, path, result);
    ok &= readVec4Field(json, "custom0", out.custom0, path, result);
    ok &= readVec4Field(json, "custom1", out.custom1, path, result);
    return ok;
}

// Persist every plain-file slot. Sequence and RenderTarget textures are
// skipped with a warning because they need a richer schema than one path;
// the static Detail/ColorMap slots are important for Terrain's fourth layer
// and optional RGBA splat map.
constexpr MaterialSlot kSerializedSlots[] = {
    SlotAlbedo, SlotNormal, SlotSurface, SlotEmissive,
    SlotDetail, SlotColorMap, SlotLightmap, SlotHeight};

nlohmann::json writeMaterial(const Material& material)
{
    nlohmann::json json;
    json["name"] = material.name;
    json["flags"] = writeMaterialFlags(material.flags);
    json["blend"] = blendModeName(material.blend);
    json["cull"] = cullModeName(material.cull);
    json["params"] = writeMaterialParams(material.params);

    nlohmann::json textures = nlohmann::json::array();
    for (MaterialSlot slot : kSerializedSlots)
    {
        const MaterialTexture& texture = material.textures[slot];
        if (texture.source == TextureSource::None)
            continue;
        if (texture.source != TextureSource::Static)
        {
            Log::warning("SceneSerializer: material '%s' slot %s is not a plain file texture, "
                         "not saved",
                         material.name.c_str(), kMaterialSlotNames[slot]);
            continue;
        }
        nlohmann::json entry;
        entry["slot"] = kMaterialSlotNames[slot];
        entry["file"] = texture.file;
        textures.push_back(entry);
    }
    json["textures"] = textures;
    return json;
}

bool readMaterial(const nlohmann::json& json, Material& out, const std::string& path,
                  SceneLoadResult& result)
{
    const auto nameField = json.find("name");
    out.name = (nameField != json.end() && nameField->is_string()) ? nameField->get<std::string>()
                                                                   : std::string();

    // Absent in scenes written before this field existed - the material keeps
    // its default flags rather than failing the whole load.
    const auto flagsField = json.find("flags");
    if (flagsField != json.end())
        out.flags = readMaterialFlags(*flagsField, path + ".flags", result);

    const auto blendField = json.find("blend");
    if (blendField == json.end() || !blendField->is_string() ||
        !blendModeFromName(blendField->get<std::string>(), out.blend))
    {
        result.addError(path + ".blend", "missing or unrecognized blend mode");
        return false;
    }
    const auto cullField = json.find("cull");
    if (cullField == json.end() || !cullField->is_string() ||
        !cullModeFromName(cullField->get<std::string>(), out.cull))
    {
        result.addError(path + ".cull", "missing or unrecognized cull mode");
        return false;
    }
    const auto paramsField = json.find("params");
    if (paramsField == json.end() || !paramsField->is_object() ||
        !readMaterialParams(*paramsField, out.params, path + ".params", result))
    {
        result.addError(path + ".params", "missing or invalid");
        return false;
    }

    const auto texturesField = json.find("textures");
    if (texturesField != json.end() && texturesField->is_array())
    {
        for (usize i = 0; i < texturesField->size(); ++i)
        {
            const nlohmann::json& entry = (*texturesField)[i];
            const std::string entryPath = path + ".textures[" + std::to_string(i) + "]";
            const auto slotField = entry.is_object() ? entry.find("slot") : entry.end();
            const auto fileField = entry.is_object() ? entry.find("file") : entry.end();
            if (!entry.is_object() || slotField == entry.end() || !slotField->is_string() ||
                fileField == entry.end() || !fileField->is_string())
            {
                result.addError(entryPath, "expected {slot, file} strings");
                continue;
            }
            const std::string slotName = slotField->get<std::string>();
            u32 slot = kMaterialSlotCount;
            for (u32 candidate = 0; candidate < kMaterialSlotCount; ++candidate)
                if (slotName == kMaterialSlotNames[candidate])
                    slot = candidate;
            bool supported = false;
            for (MaterialSlot serialized : kSerializedSlots)
                supported |= (slot == static_cast<u32>(serialized));
            if (!supported)
            {
                result.addWarning(entryPath, "slot '" + slotName + "' not supported yet, ignored");
                continue;
            }
            const std::string file = fileField->get<std::string>();
            // Async: a scene the size of Sponza has enough of these that
            // loading them one at a time, synchronously, is what used to
            // freeze the editor window for the whole file. This hands back a
            // usable placeholder immediately - AsyncTextureLoader fills in
            // the real image in place over the next several frames.
            const TextureHandle handle = Assets().loadTextureAsync(
                file, Material::colorSpaceFor(static_cast<MaterialSlot>(slot), out.flags), true);
            if (!handle.valid())
            {
                result.addWarning(entryPath, "could not load texture '" + file + "'");
                continue;
            }
            out.textures[slot].texture = handle;
            out.textures[slot].file = file;
            out.textures[slot].source = TextureSource::Static;
        }
    }
    return true;
}

// -------------------------------------------------------------- MeshRenderer

nlohmann::json writeMeshDesc(const MeshDesc& desc)
{
    nlohmann::json json;
    json["source"] = meshSourceName(desc.source);
    json["file"] = desc.file;
    nlohmann::json params = nlohmann::json::array();
    for (f32 value : desc.params)
        params.push_back(value);
    json["params"] = params;
    return json;
}

bool readMeshDesc(const nlohmann::json& json, MeshDesc& out, const std::string& path,
                  SceneLoadResult& result)
{
    const auto sourceField = json.find("source");
    if (sourceField == json.end() || !sourceField->is_string() ||
        !meshSourceFromName(sourceField->get<std::string>(), out.source))
    {
        result.addError(path + ".source", "missing or unrecognized mesh source");
        return false;
    }
    const auto fileField = json.find("file");
    out.file = (fileField != json.end() && fileField->is_string()) ? fileField->get<std::string>()
                                                                   : std::string();
    const auto paramsField = json.find("params");
    if (paramsField == json.end() || !paramsField->is_array() || paramsField->size() != 8)
    {
        result.addError(path + ".params", "expected an array of 8 numbers");
        return false;
    }
    for (usize i = 0; i < 8; ++i)
    {
        if (!(*paramsField)[i].is_number())
        {
            result.addError(path + ".params", "all 8 entries must be numbers");
            return false;
        }
        out.params[i] = (*paramsField)[i].get<f32>();
    }
    return true;
}

nlohmann::json writeMeshRenderer(MeshRenderer& renderer)
{
    nlohmann::json json;
    json["type"] = "MeshRenderer";
    json["version"] = 1;
    json["active"] = renderer.active();
    // Written unconditionally rather than only when false: a reader that
    // defaults it to true either way costs nothing, and a field that appears
    // only sometimes is the kind a later reader forgets exists.
    json["visibleInReflections"] = renderer.visibleInReflections();

    // A SoftBody or a MorphRenderer on the same object substitutes its own
    // dynamic mesh onto this renderer while active (SoftBodyComponent.h,
    // MorphRenderer.h) - the file mesh either was authored with is what a
    // save has to see instead, never the dynamic handle, however this save
    // happened to land relative to Play/Stop.
    GameObject* owner = renderer.owner();
    SoftBody* softBody = owner ? owner->getComponent<SoftBody>() : nullptr;
    MorphRenderer* morphRenderer = owner ? owner->getComponent<MorphRenderer>() : nullptr;
    MeshHandle savedMesh = renderer.mesh();
    if (softBody && softBody->originalMesh().valid())
        savedMesh = softBody->originalMesh();
    else if (morphRenderer && morphRenderer->originalMesh().valid())
        savedMesh = morphRenderer->originalMesh();

    const MeshDesc& desc = Assets().meshDesc(savedMesh);
    if (desc.source == MeshSource::None)
    {
        // An invalid handle is the editor's intentional blank Mesh Instance:
        // it remains empty until the primitive creator or asset picker fills
        // it. A valid handle with no recipe is genuinely anonymous and still
        // cannot survive a save.
        if (savedMesh.valid())
            Log::error("SceneSerializer: MeshRenderer on '%s' has an anonymous mesh, not saved",
                       owner ? owner->name().c_str() : "?");
        json["mesh"] = nullptr;
    }
    else
    {
        json["mesh"] = writeMeshDesc(desc);
    }

    // Material overrides are asset data, not scene data. The mesh loader
    // restores the material from its .mat/.material sidecar; serializing
    // copied materials here makes Save Scene embed stale/incomplete copies
    // and can hide submeshes when the scene is reopened. The exception is a
    // mesh with no file to own a sidecar (editor primitives): the scene is
    // the only place its material can live.
    json["materialOverrides"] = nlohmann::json::array();
    if (desc.source != MeshSource::File && renderer.materialOverrideCount() > 0)
        for (u32 i = 0; i < renderer.materialOverrideCount(); ++i)
            json["materialOverrides"].push_back(writeMaterial(renderer.materialOverrides()[i]));

    if (!renderer.hiddenSubmeshes().empty())
        json["hiddenSubmeshes"] = renderer.hiddenSubmeshes();

    return json;
}

void readMeshRenderer(GameObject& object, const nlohmann::json& json, const std::string& path,
                      SceneLoadResult& result, bool asyncFileLoad)
{
    const auto meshField = json.find("mesh");
    if (meshField == json.end())
    {
        result.addError(path + ".mesh", "missing mesh reference");
        return;
    }

    MeshHandle mesh;
    MeshDesc desc;
    if (!meshField->is_null())
    {
        if (!readMeshDesc(*meshField, desc, path + ".mesh", result))
            return;
        mesh = asyncFileLoad ? Assets().createMeshAsync(desc) : Assets().createMesh(desc);
    }
    // Attached even when the mesh failed to resolve, same "keep the object,
    // warn" policy as a missing texture below - a missing mesh should not
    // take the whole load down.
    //
    // Known gap: MeshRenderer has no field of its own to remember `desc`
    // when `mesh` comes back invalid, so a Save right after a failed
    // resolve writes an anonymous mesh instead of preserving this
    // reference - the plan's "preserve the logical name" policy needs an
    // API addition on MeshRenderer to hold fully, not yet done.
    MeshRenderer* renderer = object.addComponent<MeshRenderer>(mesh);
    if (!renderer)
    {
        result.addError(path, "object already has a MeshRenderer component");
        return;
    }
    if (!meshField->is_null() && !mesh.valid())
        result.addWarning(path + ".mesh",
                          "could not resolve mesh '" + desc.key() + "', renderer left without one");

    // Absent in scenes written before this field existed, and true is what
    // they all meant - every object was in every capture back then.
    const auto reflectionsField = json.find("visibleInReflections");
    if (reflectionsField != json.end() && reflectionsField->is_boolean())
        renderer->setVisibleInReflections(reflectionsField->get<bool>());

    // Legacy materialOverrides on file meshes are intentionally ignored.
    // Materials belong to the mesh sidecar and must be loaded by AssetManager
    // from its .mat or .material file, otherwise an old scene can restore
    // stale partial overrides and make submeshes disappear. File-less meshes
    // (editor primitives) have no sidecar, so the scene copy is authoritative
    // for them.
    const auto overridesField = json.find("materialOverrides");
    if (overridesField != json.end() && overridesField->is_array() &&
        !overridesField->empty() && desc.source != MeshSource::File)
    {
        u32 slot = 0;
        for (const auto& entry : *overridesField)
        {
            // Older scenes wrapped each override as {"material": {...}}.
            const auto wrapped = entry.is_object() ? entry.find("material") : entry.end();
            const nlohmann::json& materialJson =
                wrapped != entry.end() && wrapped->is_object() ? *wrapped : entry;
            Material material;
            if (materialJson.is_object() &&
                readMaterial(materialJson, material, path + ".materialOverrides", result))
                renderer->setMaterialOverride(slot, material);
            ++slot;
        }
    }

    const auto hiddenField = json.find("hiddenSubmeshes");
    if (hiddenField != json.end() && hiddenField->is_array())
    {
        std::vector<u32> hidden;
        for (const auto& entry : *hiddenField)
            if (entry.is_number_unsigned())
                hidden.push_back(entry.get<u32>());
        renderer->setHiddenSubmeshes(std::move(hidden));
    }

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        renderer->setActive(false);
}

// ----------------------------------------------------------- CharacterController

nlohmann::json writeCharacterController(CharacterController& controller)
{
    nlohmann::json json;
    json["type"] = "CharacterController";
    json["version"] = 1;
    json["active"] = controller.active();
    json["radius"] = controller.radius();
    json["height"] = controller.height();
    json["stepOffset"] = controller.stepOffset();
    json["slopeLimit"] = controller.slopeLimit();
    json["skinWidth"] = controller.skinWidth();
    json["gravity"] = controller.gravity();
    json["maxFallSpeed"] = controller.maxFallSpeed();
    json["maxIterations"] = controller.maxIterations();
    // Not written: octree() (RuntimeOnly - built from a level's static
    // geometry, not authored per-object; the caller re-links it after load,
    // same as it already does today) and every simulation field
    // (moveInput/isGrounded/velocity/...).
    return json;
}

void readCharacterController(GameObject& object, const nlohmann::json& json,
                             const std::string& path, SceneLoadResult& result)
{
    f32 radius = 0.0f, height = 0.0f, stepOffset = 0.0f, slopeLimit = 0.0f, skinWidth = 0.0f,
        gravity = 0.0f, maxFallSpeed = 0.0f;
    f32 maxIterationsField = 0.0f;
    bool ok = true;
    ok &= readFloatField(json, "radius", radius, path, result);
    ok &= readFloatField(json, "height", height, path, result);
    ok &= readFloatField(json, "stepOffset", stepOffset, path, result);
    ok &= readFloatField(json, "slopeLimit", slopeLimit, path, result);
    ok &= readFloatField(json, "skinWidth", skinWidth, path, result);
    ok &= readFloatField(json, "gravity", gravity, path, result);
    ok &= readFloatField(json, "maxFallSpeed", maxFallSpeed, path, result);
    ok &= readFloatField(json, "maxIterations", maxIterationsField, path, result);
    if (!ok)
        return;

    CharacterController* controller = object.addComponent<CharacterController>();
    if (!controller)
    {
        result.addError(path, "object already has a CharacterController component");
        return;
    }
    controller->setRadius(radius);
    controller->setHeight(height);
    controller->setStepOffset(stepOffset);
    controller->setSlopeLimit(slopeLimit);
    controller->setSkinWidth(skinWidth);
    controller->setGravity(gravity);
    controller->setMaxFallSpeed(maxFallSpeed);
    controller->setMaxIterations(static_cast<u32>(glm::max(0.0f, maxIterationsField)));

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        controller->setActive(false);
}

// ---------------------------------------------------------- camera controllers

const char* mouseButtonName(MouseButton button)
{
    switch (button)
    {
    case LEFT:
        return "Left";
    case RIGHT:
        return "Right";
    case MIDDLE:
        return "Middle";
    }
    return "Right";
}

bool mouseButtonFromName(const std::string& name, MouseButton& out)
{
    if (name == "Left")
    {
        out = LEFT;
        return true;
    }
    if (name == "Right")
    {
        out = RIGHT;
        return true;
    }
    if (name == "Middle")
    {
        out = MIDDLE;
        return true;
    }
    return false;
}

// KeyCode's values are not Radion's own enum ordinals - each one is pinned by
// the header to an explicit external convention (KEY_A = 65, KEY_ESCAPE =
// 256, matching GLFW's key codes), the same kind of stable external number an
// asset path or a hash already is elsewhere in this file. Writing the raw
// integer here does not carry the "reordering the enum breaks the file" risk
// the plan's "stable strings, never ordinals" rule is about.
template <class ControllerType>
void writeFreeLookKeys(nlohmann::json& json, ControllerType& controller)
{
    nlohmann::json keys;
    for (u8 i = 0; i < static_cast<u8>(ControllerType::Action::Count); ++i)
    {
        const auto action = static_cast<typename ControllerType::Action>(i);
        keys[std::to_string(i)] = static_cast<int>(controller.key(action));
    }
    json["keys"] = keys;
}

template <class ControllerType>
bool readFreeLookKeys(const nlohmann::json& json, ControllerType& controller,
                      const std::string& path, SceneLoadResult& result)
{
    const auto keysField = json.find("keys");
    if (keysField == json.end() || !keysField->is_object())
    {
        result.addError(path + ".keys", "missing keybinding object");
        return false;
    }
    for (u8 i = 0; i < static_cast<u8>(ControllerType::Action::Count); ++i)
    {
        const auto entry = keysField->find(std::to_string(i));
        if (entry == keysField->end() || !entry->is_number_integer())
        {
            // A warning, not addError()+return false: a scene saved before
            // this action existed (Sprint, added after Forward..Down) simply
            // never wrote one, and the constructor's own default for it is a
            // perfectly good fallback - failing the whole controller over
            // one missing binding would be a worse outcome than that.
            result.addWarning(path + ".keys", "missing entry for action " + std::to_string(i) +
                                                  ", keeping its default binding");
            continue;
        }
        controller.setKey(static_cast<typename ControllerType::Action>(i),
                          static_cast<KeyCode>(entry->get<int>()));
    }
    return true;
}

template <class ControllerType>
nlohmann::json writeFreeLookController(const char* typeName, ControllerType& controller)
{
    nlohmann::json json;
    json["type"] = typeName;
    json["version"] = 1;
    json["active"] = controller.active();
    json["moveSpeed"] = controller.moveSpeed();
    json["sprintMultiplier"] = controller.sprintMultiplier();
    json["lookSpeed"] = controller.lookSpeed();
    json["pitchLimit"] = controller.pitchLimit();
    json["lookButton"] = mouseButtonName(controller.lookButton());
    json["requireLookButton"] = controller.requiresLookButton();
    json["invertY"] = controller.invertY();
    writeFreeLookKeys(json, controller);
    return json;
}

template <class ControllerType>
void readFreeLookController(GameObject& object, const nlohmann::json& json, const std::string& path,
                            SceneLoadResult& result)
{
    f32 moveSpeed = 0.0f, lookSpeed = 0.0f, pitchLimit = 0.0f;
    bool ok = true;
    ok &= readFloatField(json, "moveSpeed", moveSpeed, path, result);
    ok &= readFloatField(json, "lookSpeed", lookSpeed, path, result);
    ok &= readFloatField(json, "pitchLimit", pitchLimit, path, result);

    MouseButton lookButton = RIGHT;
    const auto lookButtonField = json.find("lookButton");
    if (lookButtonField == json.end() || !lookButtonField->is_string() ||
        !mouseButtonFromName(lookButtonField->get<std::string>(), lookButton))
    {
        result.addError(path + ".lookButton", "missing or unrecognized mouse button");
        ok = false;
    }
    if (!ok)
        return;

    ControllerType* controller = object.addComponent<ControllerType>();
    if (!controller)
    {
        result.addError(path, "object already has this component");
        return;
    }
    if (!readFreeLookKeys(json, *controller, path, result))
        return;
    controller->setMoveSpeed(moveSpeed);
    // Optional, not required like moveSpeed/lookSpeed/pitchLimit above - a
    // scene saved before Sprint existed has no field for it at all, and
    // should still load instead of failing this whole component.
    controller->setSprintMultiplier(json.value("sprintMultiplier", controller->sprintMultiplier()));
    controller->setLookSpeed(lookSpeed);
    controller->setPitchLimit(pitchLimit);
    controller->setLookButton(lookButton);

    const auto requireField = json.find("requireLookButton");
    if (requireField != json.end() && requireField->is_boolean())
        controller->setRequireLookButton(requireField->get<bool>());
    const auto invertField = json.find("invertY");
    if (invertField != json.end() && invertField->is_boolean())
        controller->setInvertY(invertField->get<bool>());

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        controller->setActive(false);
}

// ---------------------------------------------------------------- Orbit/Maya

nlohmann::json writeOrbitLike(const char* typeName, f32 yaw, f32 pitch, f32 pitchLimit,
                              f32 distance, GameObject* target, const glm::vec3& targetPoint)
{
    nlohmann::json json;
    json["type"] = typeName;
    json["version"] = 1;
    json["yaw"] = yaw;
    json["pitch"] = pitch;
    json["pitchLimit"] = pitchLimit;
    json["distance"] = distance;
    // targetPoint only matters when target is null, but is written
    // unconditionally - same flat-schema convention as Camera/Light above.
    json["targetPoint"] = {targetPoint.x, targetPoint.y, targetPoint.z};
    json["target"] = target ? nlohmann::json(target->id()) : nlohmann::json(nullptr);
    return json;
}

// Resolved immediately, not deferred like BoneAttachment: a target is a
// GameObject, which createObjects() already guarantees exists for every id
// in the file by the time any component is read - no component of the
// target's has to exist yet, unlike BoneAttachment's Animator.
GameObject* readTargetField(const nlohmann::json& json, Scene& out, const std::string& path,
                            SceneLoadResult& result)
{
    const auto targetField = json.find("target");
    if (targetField == json.end() || targetField->is_null())
        return nullptr;
    u64 id = 0;
    if (!readNonNegativeInteger(*targetField, id) || id == 0)
    {
        result.addWarning(path + ".target", "not a valid id, ignored");
        return nullptr;
    }
    GameObject* target = out.findGameObject(id);
    if (!target)
        result.addWarning(path + ".target", "object " + std::to_string(id) + " does not exist");
    return target;
}

nlohmann::json writeOrbit(Orbit& orbit)
{
    nlohmann::json json = writeOrbitLike("Orbit", orbit.yaw(), orbit.pitch(), 0.0f,
                                         orbit.distance(), orbit.target(), orbit.targetPoint());
    // Orbit has no pitchLimit()/orbitSpeed()/zoomSpeed()/orbitButton()/
    // requireOrbitButton() getter - only setters. Written as the class's own
    // defaults until an accessor exists; setYawPitch()'s pitch clamps against
    // whatever limit is live in memory regardless, so this is a real
    // round-trip gap, not a cosmetic one. Flagged rather than guessed at.
    json["active"] = orbit.active();
    return json;
}

void readOrbit(GameObject& object, const nlohmann::json& json, const std::string& path, Scene& out,
               SceneLoadResult& result)
{
    f32 yaw = 0.0f, pitch = 0.0f, distance = 0.0f;
    glm::vec3 targetPoint(0.0f);
    bool ok = true;
    ok &= readFloatField(json, "yaw", yaw, path, result);
    ok &= readFloatField(json, "pitch", pitch, path, result);
    ok &= readFloatField(json, "distance", distance, path, result);
    const auto targetPointField = json.find("targetPoint");
    if (targetPointField == json.end() || !readVec3(*targetPointField, targetPoint))
    {
        result.addError(path + ".targetPoint", "expected [x, y, z] of finite numbers");
        ok = false;
    }
    if (!ok)
        return;

    GameObject* target = readTargetField(json, out, path, result);

    Orbit* orbit = object.addComponent<Orbit>();
    if (!orbit)
    {
        result.addError(path, "object already has an Orbit component");
        return;
    }
    orbit->setTargetPoint(targetPoint);
    if (target)
        orbit->setTarget(target);
    orbit->setDistance(distance);
    orbit->setYawPitch(yaw, pitch);

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        orbit->setActive(false);
}

nlohmann::json writeThirdPerson(ThirdPerson& camera)
{
    nlohmann::json json;
    json["type"] = "ThirdPerson";
    json["version"] = 1;
    json["active"] = camera.active();
    json["yaw"] = camera.yaw();
    json["pitch"] = camera.pitch();
    json["minPitch"] = camera.minPitch();
    json["maxPitch"] = camera.maxPitch();
    json["distance"] = camera.distance();
    json["heightOffset"] = camera.heightOffset();
    json["shoulderOffset"] = camera.shoulderOffset();
    json["smoothTime"] = camera.smoothTime();
    json["lookSpeed"] = camera.lookSpeed();
    json["invertY"] = camera.invertY();
    GameObject* target = camera.target();
    json["target"] = target ? nlohmann::json(target->id()) : nlohmann::json(nullptr);
    return json;
}

void readThirdPerson(GameObject& object, const nlohmann::json& json, const std::string& path,
                     Scene& out, SceneLoadResult& result)
{
    f32 yaw = 0.0f, pitch = 0.0f, minPitch = 0.0f, maxPitch = 0.0f, distance = 0.0f;
    f32 heightOffset = 0.0f, shoulderOffset = 0.0f, smoothTime = 0.0f, lookSpeed = 0.0f;
    bool ok = true;
    ok &= readFloatField(json, "yaw", yaw, path, result);
    ok &= readFloatField(json, "pitch", pitch, path, result);
    ok &= readFloatField(json, "minPitch", minPitch, path, result);
    ok &= readFloatField(json, "maxPitch", maxPitch, path, result);
    ok &= readFloatField(json, "distance", distance, path, result);
    ok &= readFloatField(json, "heightOffset", heightOffset, path, result);
    ok &= readFloatField(json, "shoulderOffset", shoulderOffset, path, result);
    ok &= readFloatField(json, "smoothTime", smoothTime, path, result);
    ok &= readFloatField(json, "lookSpeed", lookSpeed, path, result);
    if (!ok)
        return;

    GameObject* target = readTargetField(json, out, path, result);

    ThirdPerson* camera = object.addComponent<ThirdPerson>();
    if (!camera)
    {
        result.addError(path, "object already has a ThirdPerson component");
        return;
    }
    // Limits before the angles: setYawPitch() clamps the pitch against
    // whatever limits are live, so reading them in the other order would
    // clamp the saved pitch against the class defaults.
    camera->setPitchLimits(minPitch, maxPitch);
    camera->setYawPitch(yaw, pitch);
    camera->setDistance(distance);
    camera->setHeightOffset(heightOffset);
    camera->setShoulderOffset(shoulderOffset);
    camera->setSmoothTime(smoothTime);
    camera->setLookSpeed(lookSpeed);
    if (target)
        camera->setTarget(target);

    const auto invertField = json.find("invertY");
    if (invertField != json.end() && invertField->is_boolean())
        camera->setInvertY(invertField->get<bool>());
    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        camera->setActive(false);
}

nlohmann::json writeMaya(Maya& maya)
{
    nlohmann::json json;
    json["type"] = "Maya";
    json["version"] = 1;
    json["active"] = maya.active();
    json["distance"] = maya.distance();
    const glm::vec3& targetPoint = maya.targetPoint();
    json["targetPoint"] = {targetPoint.x, targetPoint.y, targetPoint.z};
    json["target"] = maya.target() ? nlohmann::json(maya.target()->id()) : nlohmann::json(nullptr);
    json["yaw"] = maya.yaw();
    json["pitch"] = maya.pitch();
    return json;
}

void readMaya(GameObject& object, const nlohmann::json& json, const std::string& path, Scene& out,
              SceneLoadResult& result)
{
    f32 distance = 0.0f;
    glm::vec3 targetPoint(0.0f);
    bool ok = true;
    ok &= readFloatField(json, "distance", distance, path, result);
    const auto targetPointField = json.find("targetPoint");
    if (targetPointField == json.end() || !readVec3(*targetPointField, targetPoint))
    {
        result.addError(path + ".targetPoint", "expected [x, y, z] of finite numbers");
        ok = false;
    }
    if (!ok)
        return;

    GameObject* target = readTargetField(json, out, path, result);

    Maya* maya = object.addComponent<Maya>();
    if (!maya)
    {
        result.addError(path, "object already has a Maya component");
        return;
    }
    maya->setTargetPoint(targetPoint);
    if (target)
        maya->setTarget(target);
    maya->setDistance(distance);
    // Optional, not required like distance/targetPoint above - a scene saved
    // before yaw()/pitch() existed on Maya has neither field, and should
    // still load with the construction default (yaw 0, pitch 17) rather than
    // failing the whole component.
    maya->setYawPitch(json.value("yaw", maya->yaw()), json.value("pitch", maya->pitch()));

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        maya->setActive(false);
}

// -------------------------------------------------------------- RibbonTrail

nlohmann::json writeRibbonTrail(RibbonTrail& trail)
{
    nlohmann::json json;
    json["type"] = "RibbonTrail";
    json["version"] = 1;
    json["active"] = trail.active();
    json["emitting"] = trail.emitting();
    // The blade's base under "target", matching readTargetField on the way in.
    json["target"] = trail.base() ? nlohmann::json(trail.base()->id()) : nlohmann::json(nullptr);
    json["tip"] = trail.tip() ? nlohmann::json(trail.tip()->id()) : nlohmann::json(nullptr);
    json["lifetime"] = trail.lifetime();
    json["minDistance"] = trail.minDistance();
    json["smoothness"] = trail.smoothness();
    json["startColor"] = trail.startColor().value();
    json["endColor"] = trail.endColor().value();
    json["additive"] = trail.additive();
    json["depthTest"] = trail.depthTest();
    // The texture is a live handle with no source path on the component, so
    // it still cannot be saved - reattach it from code after load.
    return json;
}

void readRibbonTrail(GameObject& object, const nlohmann::json& json, const std::string& path,
                     Scene& out, SceneLoadResult& result)
{
    RibbonTrail* trail = object.addComponent<RibbonTrail>();
    if (!trail)
    {
        result.addError(path, "object already has a RibbonTrail component");
        return;
    }

    GameObject* base = readTargetField(json, out, path, result);
    const auto tipField = json.find("tip");
    GameObject* tip = nullptr;
    if (tipField != json.end() && !tipField->is_null())
    {
        u64 id = 0;
        if (readNonNegativeInteger(*tipField, id) && id != 0)
            tip = out.findGameObject(id);
    }
    if (base && tip)
        trail->setBlade(base, tip);

    // All optional with the component's construction defaults - scenes saved
    // before these fields were written still load.
    trail->setLifetime(readNumberOr(json, "lifetime", trail->lifetime()));
    trail->setMinDistance(readNumberOr(json, "minDistance", trail->minDistance()));
    const auto smoothnessField = json.find("smoothness");
    if (smoothnessField != json.end() && smoothnessField->is_number_unsigned())
        trail->setSmoothness(smoothnessField->get<u32>());
    const auto startColorField = json.find("startColor");
    const auto endColorField = json.find("endColor");
    if (startColorField != json.end() && startColorField->is_number_unsigned())
        trail->setColor(Color(startColorField->get<u32>()),
                        endColorField != json.end() && endColorField->is_number_unsigned()
                            ? Color(endColorField->get<u32>())
                            : trail->endColor());
    const auto additiveField = json.find("additive");
    if (additiveField != json.end() && additiveField->is_boolean())
        trail->setAdditive(additiveField->get<bool>());
    const auto depthTestField = json.find("depthTest");
    if (depthTestField != json.end() && depthTestField->is_boolean())
        trail->setDepthTest(depthTestField->get<bool>());

    const auto emittingField = json.find("emitting");
    if (emittingField != json.end() && emittingField->is_boolean())
        trail->setEmitting(emittingField->get<bool>());

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        trail->setActive(false);
}

// -------------------------------------------------------------- Billboard

nlohmann::json writeBillboard(Billboard& billboard)
{
    nlohmann::json json;
    json["type"] = "Billboard";
    json["version"] = 1;
    json["active"] = billboard.active();
    json["size"] = {billboard.size().x, billboard.size().y};
    json["color"] = billboard.color().value();
    json["mode"] = billboardModeName(billboard.mode());
    json["texture"] = billboard.textureFile();
    // "additive" stays alongside "blend" - an older editor build reading this
    // same file back still gets a sensible Additive/Alpha choice out of the
    // bool, even though it cannot see Multiplied/AddColors/SubtractColors.
    json["additive"] = billboard.additive();
    json["blend"] = billboardBlendName(billboard.blendMode());
    json["depthTest"] = billboard.depthTest();
    if (billboard.animated())
    {
        json["animated"] = true;
        json["atlasCols"] = billboard.atlasCols();
        json["atlasRows"] = billboard.atlasRows();
        json["atlasFps"] = billboard.atlasFps();
    }
    else
    {
        json["animated"] = false;
        json["uvRect"] = writeVec4(billboard.uvRect());
    }
    return json;
}

void readBillboard(GameObject& object, const nlohmann::json& json, const std::string& path,
                   SceneLoadResult& result)
{
    Billboard* billboard = object.addComponent<Billboard>();
    if (!billboard)
    {
        result.addError(path, "object already has a Billboard component");
        return;
    }

    const auto sizeField = json.find("size");
    if (sizeField != json.end() && sizeField->is_array() && sizeField->size() == 2 &&
        (*sizeField)[0].is_number() && (*sizeField)[1].is_number())
        billboard->setSize((*sizeField)[0].get<f32>(), (*sizeField)[1].get<f32>());

    const auto colorField = json.find("color");
    if (colorField != json.end() && colorField->is_number_unsigned())
        billboard->setColor(Color(colorField->get<u32>()));

    const auto modeField = json.find("mode");
    BillboardMode mode = BillboardMode::Free;
    if (modeField != json.end() && modeField->is_string() &&
        billboardModeFromName(modeField->get<std::string>(), mode))
        billboard->setMode(mode);

    const auto textureField = json.find("texture");
    if (textureField != json.end() && textureField->is_string())
        billboard->setTextureFile(textureField->get<std::string>());

    // "blend" first - a scene saved before it existed only has "additive",
    // which still resolves to a valid (if narrower) choice on its own.
    const auto blendField = json.find("blend");
    BatchRenderer::BlendMode blend = BatchRenderer::BlendMode::Additive;
    if (blendField != json.end() && blendField->is_string() &&
        billboardBlendFromName(blendField->get<std::string>(), blend))
        billboard->setBlendMode(blend);
    else
    {
        const auto additiveField = json.find("additive");
        if (additiveField != json.end() && additiveField->is_boolean())
            billboard->setAdditive(additiveField->get<bool>());
    }

    const auto depthTestField = json.find("depthTest");
    if (depthTestField != json.end() && depthTestField->is_boolean())
        billboard->setDepthTest(depthTestField->get<bool>());

    const auto animatedField = json.find("animated");
    if (animatedField != json.end() && animatedField->is_boolean() && animatedField->get<bool>())
    {
        const auto colsField = json.find("atlasCols");
        const auto rowsField = json.find("atlasRows");
        const auto fpsField = json.find("atlasFps");
        if (colsField != json.end() && colsField->is_number_unsigned() && rowsField != json.end() &&
            rowsField->is_number_unsigned() && fpsField != json.end() && fpsField->is_number())
            billboard->setAnimatedAtlas(colsField->get<u32>(), rowsField->get<u32>(),
                                        fpsField->get<f32>());
    }
    else
    {
        glm::vec4 uvRect(0.0f, 0.0f, 1.0f, 1.0f);
        const auto uvField = json.find("uvRect");
        if (uvField != json.end() && readVec4(*uvField, uvRect))
            billboard->setUVRect(uvRect.x, uvRect.y, uvRect.z, uvRect.w);
    }

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        billboard->setActive(false);
}

// ---------------------------------------------------------------- Text3D

nlohmann::json writeText3D(Text3D& text)
{
    nlohmann::json json;
    json["type"] = "Text3D";
    json["version"] = 1;
    json["active"] = text.active();
    json["text"] = text.text();
    json["characterSize"] = text.characterSize();
    json["spacing"] = text.spacing();
    json["color"] = text.color().value();
    json["mode"] = billboardModeName(text.mode());
    json["align"] = textAlignName(text.alignment());
    json["additive"] = text.additive();
    json["depthTest"] = text.depthTest();
    return json;
}

void readText3D(GameObject& object, const nlohmann::json& json, const std::string& path,
                SceneLoadResult& result)
{
    Text3D* text = object.addComponent<Text3D>();
    if (!text)
    {
        result.addError(path, "object already has a Text3D component");
        return;
    }

    const auto textField = json.find("text");
    if (textField != json.end() && textField->is_string())
        text->setText(textField->get<std::string>());

    f32 characterSize = 0.0f;
    if (readFloatField(json, "characterSize", characterSize, path, result))
        text->setCharacterSize(characterSize);

    const auto spacingField = json.find("spacing");
    if (spacingField != json.end() && spacingField->is_number())
        text->setSpacing(spacingField->get<f32>());

    const auto colorField = json.find("color");
    if (colorField != json.end() && colorField->is_number_unsigned())
        text->setColor(Color(colorField->get<u32>()));

    const auto modeField = json.find("mode");
    BillboardMode mode = BillboardMode::Free;
    if (modeField != json.end() && modeField->is_string() &&
        billboardModeFromName(modeField->get<std::string>(), mode))
        text->setMode(mode);

    const auto alignField = json.find("align");
    TextAlign align = TextAlign::Left;
    if (alignField != json.end() && alignField->is_string() &&
        textAlignFromName(alignField->get<std::string>(), align))
        text->setAlignment(align);

    const auto additiveField = json.find("additive");
    if (additiveField != json.end() && additiveField->is_boolean())
        text->setAdditive(additiveField->get<bool>());

    const auto depthTestField = json.find("depthTest");
    if (depthTestField != json.end() && depthTestField->is_boolean())
        text->setDepthTest(depthTestField->get<bool>());

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        text->setActive(false);
}

// ------------------------------------------------------ Waypoints

nlohmann::json writeWaypoints(Waypoints& waypoints)
{
    nlohmann::json json;
    json["type"] = "Waypoints";
    json["version"] = 1;
    json["active"] = waypoints.active();

    nlohmann::json points = nlohmann::json::array();
    for (u32 i = 0; i < static_cast<u32>(waypoints.pointCount()); ++i)
    {
        const WaypointNode& node = waypoints.point(i);
        nlohmann::json entry;
        entry["position"] = {node.position.x, node.position.y, node.position.z};
        entry["radius"] = node.radius;
        // Written as stored: once per pair, on the lower index.
        entry["links"] = node.links;
        points.push_back(entry);
    }
    json["points"] = points;
    return json;
}

void readWaypoints(GameObject& object, const nlohmann::json& json, const std::string& path,
                   SceneLoadResult& result)
{
    Waypoints* waypoints = object.addComponent<Waypoints>();
    if (!waypoints)
    {
        result.addError(path, "object already has a Waypoints component");
        return;
    }

    const auto points = json.find("points");
    if (points == json.end() || !points->is_array())
        return;

    // Two passes: every node has to exist before any link can name one.
    for (const nlohmann::json& entry : *points)
    {
        glm::vec3 position(0.0f);
        const auto positionField = entry.find("position");
        if (positionField != entry.end() && positionField->is_array() && positionField->size() == 3)
            position = glm::vec3((*positionField)[0].get<f32>(), (*positionField)[1].get<f32>(),
                                 (*positionField)[2].get<f32>());
        f32 radius = 1.5f;
        const auto radiusField = entry.find("radius");
        if (radiusField != entry.end() && radiusField->is_number())
            radius = radiusField->get<f32>();
        waypoints->addPoint(position, radius);
    }

    u32 index = 0;
    for (const nlohmann::json& entry : *points)
    {
        const auto links = entry.find("links");
        if (links != entry.end() && links->is_array())
            for (const nlohmann::json& link : *links)
                if (link.is_number_unsigned())
                    waypoints->link(index, link.get<u32>());
        ++index;
    }

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        waypoints->setActive(false);
}

// ------------------------------------------------------ NavMeshSurface

nlohmann::json writeNavMeshSurface(NavMeshSurface& surface)
{
    const AI::NavMeshConfig& config = surface.config();
    nlohmann::json json;
    json["type"] = "NavMeshSurface";
    json["version"] = 1;
    json["active"] = surface.active();
    // Only the recipe is stored, never the baked Detour data: it would be
    // megabytes in the scene file and stale the moment the level mesh
    // changed. `baked` records that a surface HAD been built, so loading
    // rebuilds it instead of coming back up saying it never was.
    json["baked"] = surface.built();
    // A baked surface saved to its own file is loaded straight back instead
    // of rebuilt - the recipe below is then only what a future re-bake would
    // use, not what this scene pays for on every open.
    json["navData"] = surface.navDataFile();
    const glm::vec3& seed = surface.groundSeed();
    json["groundSeed"] = {seed.x, seed.y, seed.z};
    // Empty means "just the owner's own mesh", same as a scene saved before
    // this list existed - so an old scene loads with the identical result.
    nlohmann::json sources = nlohmann::json::array();
    for (u32 i = 0; i < surface.sourceCount(); ++i)
        sources.push_back(surface.sourceId(i));
    json["sources"] = sources;
    json["cellSize"] = config.cellSize;
    json["cellHeight"] = config.cellHeight;
    json["agentHeight"] = config.agentHeight;
    json["agentRadius"] = config.agentRadius;
    json["agentMaxClimb"] = config.agentMaxClimb;
    json["agentMaxSlope"] = config.agentMaxSlope;
    json["regionMinSize"] = config.regionMinSize;
    json["regionMergeSize"] = config.regionMergeSize;
    json["edgeMaxLen"] = config.edgeMaxLen;
    json["edgeMaxError"] = config.edgeMaxError;
    json["vertsPerPoly"] = config.vertsPerPoly;
    json["detailSampleDist"] = config.detailSampleDist;
    json["detailSampleMaxError"] = config.detailSampleMaxError;
    return json;
}

void readNavMeshSurface(GameObject& object, const nlohmann::json& json, const std::string& path,
                        SceneLoadResult& result)
{
    NavMeshSurface* surface = object.addComponent<NavMeshSurface>();
    if (!surface)
    {
        result.addError(path, "object already has a NavMeshSurface component");
        return;
    }

    AI::NavMeshConfig& config = surface->config();
    readFloatField(json, "cellSize", config.cellSize, path, result);
    readFloatField(json, "cellHeight", config.cellHeight, path, result);
    readFloatField(json, "agentHeight", config.agentHeight, path, result);
    readFloatField(json, "agentRadius", config.agentRadius, path, result);
    readFloatField(json, "agentMaxClimb", config.agentMaxClimb, path, result);
    readFloatField(json, "agentMaxSlope", config.agentMaxSlope, path, result);
    readFloatField(json, "edgeMaxLen", config.edgeMaxLen, path, result);
    readFloatField(json, "edgeMaxError", config.edgeMaxError, path, result);
    readFloatField(json, "detailSampleDist", config.detailSampleDist, path, result);
    readFloatField(json, "detailSampleMaxError", config.detailSampleMaxError, path, result);

    const auto minSize = json.find("regionMinSize");
    if (minSize != json.end() && minSize->is_number())
        config.regionMinSize = minSize->get<s32>();
    const auto mergeSize = json.find("regionMergeSize");
    if (mergeSize != json.end() && mergeSize->is_number())
        config.regionMergeSize = mergeSize->get<s32>();
    const auto verts = json.find("vertsPerPoly");
    if (verts != json.end() && verts->is_number())
        config.vertsPerPoly = verts->get<s32>();

    const auto seedField = json.find("groundSeed");
    if (seedField != json.end() && seedField->is_array() && seedField->size() == 3)
        surface->setGroundSeed(glm::vec3((*seedField)[0].get<f32>(), (*seedField)[1].get<f32>(),
                                         (*seedField)[2].get<f32>()));

    // Resolved immediately, same as readTargetField() above: createObjects()
    // already guarantees every id in the file exists by now. Missing or
    // empty means an old scene, saved before this list existed - build()
    // then falls back to the owner's own mesh exactly as it always has.
    const auto sourcesField = json.find("sources");
    if (sourcesField != json.end() && sourcesField->is_array())
    {
        for (const auto& entry : *sourcesField)
        {
            u64 sourceId = 0;
            if (!readNonNegativeInteger(entry, sourceId) || sourceId == 0)
            {
                result.addWarning(path + ".sources", "not a valid id, ignored");
                continue;
            }
            if (!object.scene() || !object.scene()->findGameObject(sourceId))
                result.addWarning(path + ".sources", "object " + std::to_string(sourceId) +
                                                          " does not exist");
            surface->addSourceId(sourceId);
        }
    }

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        surface->setActive(false);

    // A surface that was baked when the scene was saved is restored here.
    // Reading the baked file back is preferred over rebuilding: same result,
    // none of the Recast pipeline's cost. Rebuilding is the fallback for a
    // scene saved before any file existed, or one whose file has since gone.
    const auto navDataField = json.find("navData");
    const std::string navDataFile =
        navDataField != json.end() && navDataField->is_string() ? navDataField->get<std::string>()
                                                                : std::string();
    const auto bakedField = json.find("baked");
    const bool wasBaked =
        bakedField != json.end() && bakedField->is_boolean() && bakedField->get<bool>();
    if (!navDataFile.empty() && surface->loadNavData(navDataFile))
        return;
    if (wasBaked)
        surface->build();
}

// ------------------------------------------------------ SelfDestroy

nlohmann::json writeSelfDestroy(SelfDestroy& selfDestroy)
{
    nlohmann::json json;
    json["type"] = "SelfDestroy";
    json["version"] = 1;
    json["active"] = selfDestroy.active();
    json["lifetime"] = selfDestroy.lifetime();
    return json;
}

void readSelfDestroy(GameObject& object, const nlohmann::json& json, const std::string& path,
                     SceneLoadResult& result)
{
    SelfDestroy* selfDestroy = object.addComponent<SelfDestroy>();
    if (!selfDestroy)
    {
        result.addError(path, "object already has a SelfDestroy component");
        return;
    }

    f32 lifetime = 1.0f;
    if (readFloatField(json, "lifetime", lifetime, path, result))
        selfDestroy->setLifetime(lifetime);

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        selfDestroy->setActive(false);
}

// ------------------------------------------------------ AudioPlayer

nlohmann::json writeAudioPlayer(AudioPlayer& player)
{
    nlohmann::json json;
    json["type"] = "AudioPlayer";
    json["version"] = 1;
    json["active"] = player.active();
    json["source"] = player.source();
    json["music"] = player.music();
    json["autoplay"] = player.autoplay();
    json["loop"] = player.loop();
    json["volume"] = player.volume();
    json["pitch"] = player.pitch();
    json["pan"] = player.pan();
    json["spatial"] = player.spatial();
    json["minDistance"] = player.minDistance();
    json["maxDistance"] = player.maxDistance();
    json["rolloff"] = player.rolloff();
    return json;
}

void readAudioPlayer(GameObject& object, const nlohmann::json& json, const std::string& path,
                     SceneLoadResult& result)
{
    AudioPlayer* player = object.addComponent<AudioPlayer>();
    if (!player)
    {
        result.addError(path, "object already has an AudioPlayer component");
        return;
    }

    // Before setSource(): switching music on or off releases the loaded
    // sound, so setting it afterwards would throw away the file just read.
    player->setMusic(readBoolOr(json, "music", false));

    const auto sourceField = json.find("source");
    if (sourceField != json.end() && sourceField->is_string())
        player->setSource(sourceField->get<std::string>());

    player->setAutoplay(readBoolOr(json, "autoplay", false));
    player->setLoop(readBoolOr(json, "loop", false));

    f32 value = 0.0f;
    if (readFloatField(json, "volume", value, path, result))
        player->setVolume(value);
    if (readFloatField(json, "pitch", value, path, result))
        player->setPitch(value);
    if (readFloatField(json, "pan", value, path, result))
        player->setPan(value);
    // Distances before spatial(): setSpatial pushes min/max/rolloff to a
    // live voice, and would push the defaults if it ran first.
    if (readFloatField(json, "minDistance", value, path, result))
        player->setMinDistance(value);
    if (readFloatField(json, "maxDistance", value, path, result))
        player->setMaxDistance(value);
    if (readFloatField(json, "rolloff", value, path, result))
        player->setRolloff(value);
    player->setSpatial(readBoolOr(json, "spatial", false));

    player->setActive(readBoolOr(json, "active", true));
}

// ------------------------------------------------------ UiControl (shared)

void writeUiControl(const UiControl& control, nlohmann::json& json)
{
    json["anchors"] = writeVec4(control.anchors());
    json["offsets"] = writeVec4(control.offsets());
    json["interactive"] = control.interactive();
    json["layer"] = control.layer();
}

void readUiControl(UiControl& control, const nlohmann::json& json)
{
    glm::vec4 anchors = control.anchors();
    const auto anchorsField = json.find("anchors");
    if (anchorsField != json.end() && readVec4(*anchorsField, anchors))
        control.setAnchors(anchors);

    glm::vec4 offsets = control.offsets();
    const auto offsetsField = json.find("offsets");
    if (offsetsField != json.end() && readVec4(*offsetsField, offsets))
        control.setOffsets(offsets);

    control.setInteractive(readBoolOr(json, "interactive", control.interactive()));
    control.setLayer(
        static_cast<s32>(readNumberOr(json, "layer", static_cast<f32>(control.layer()))));
}

// ------------------------------------------------------------- UiPanel

nlohmann::json writeUiPanel(UiPanel& panel)
{
    nlohmann::json json;
    json["type"] = "UiPanel";
    json["version"] = 1;
    json["active"] = panel.active();
    writeUiControl(panel, json);
    json["color"] = panel.color().value();
    return json;
}

void readUiPanel(GameObject& object, const nlohmann::json& json, const std::string& path,
                 SceneLoadResult& result)
{
    UiPanel* panel = object.addComponent<UiPanel>();
    if (!panel)
    {
        result.addError(path, "object already has a UiPanel component");
        return;
    }
    readUiControl(*panel, json);

    const auto colorField = json.find("color");
    if (colorField != json.end() && colorField->is_number_unsigned())
        panel->setColor(Color(colorField->get<u32>()));

    panel->setActive(readBoolOr(json, "active", true));
}

// ------------------------------------------------------------- UiLabel

nlohmann::json writeUiLabel(UiLabel& label)
{
    nlohmann::json json;
    json["type"] = "UiLabel";
    json["version"] = 1;
    json["active"] = label.active();
    writeUiControl(label, json);
    json["text"] = label.text();
    json["fontSize"] = label.fontSize();
    json["color"] = label.color().value();
    return json;
}

void readUiLabel(GameObject& object, const nlohmann::json& json, const std::string& path,
                 SceneLoadResult& result)
{
    UiLabel* label = object.addComponent<UiLabel>();
    if (!label)
    {
        result.addError(path, "object already has a UiLabel component");
        return;
    }
    readUiControl(*label, json);

    const auto textField = json.find("text");
    if (textField != json.end() && textField->is_string())
        label->setText(textField->get<std::string>());
    label->setFontSize(readNumberOr(json, "fontSize", label->fontSize()));

    const auto colorField = json.find("color");
    if (colorField != json.end() && colorField->is_number_unsigned())
        label->setColor(Color(colorField->get<u32>()));

    label->setActive(readBoolOr(json, "active", true));
}

// ------------------------------------------------------------ UiButton

nlohmann::json writeUiButton(UiButton& button)
{
    nlohmann::json json;
    json["type"] = "UiButton";
    json["version"] = 1;
    json["active"] = button.active();
    writeUiControl(button, json);
    json["text"] = button.text();
    return json;
}

void readUiButton(GameObject& object, const nlohmann::json& json, const std::string& path,
                  SceneLoadResult& result)
{
    UiButton* button = object.addComponent<UiButton>();
    if (!button)
    {
        result.addError(path, "object already has a UiButton component");
        return;
    }
    readUiControl(*button, json);

    const auto textField = json.find("text");
    if (textField != json.end() && textField->is_string())
        button->setText(textField->get<std::string>());

    button->setActive(readBoolOr(json, "active", true));
}

// ----------------------------------------------------------- UiCheckBox

nlohmann::json writeUiCheckBox(UiCheckBox& checkBox)
{
    nlohmann::json json;
    json["type"] = "UiCheckBox";
    json["version"] = 1;
    json["active"] = checkBox.active();
    writeUiControl(checkBox, json);
    json["text"] = checkBox.text();
    json["checked"] = checkBox.checked();
    return json;
}

void readUiCheckBox(GameObject& object, const nlohmann::json& json, const std::string& path,
                    SceneLoadResult& result)
{
    UiCheckBox* checkBox = object.addComponent<UiCheckBox>();
    if (!checkBox)
    {
        result.addError(path, "object already has a UiCheckBox component");
        return;
    }
    readUiControl(*checkBox, json);

    const auto textField = json.find("text");
    if (textField != json.end() && textField->is_string())
        checkBox->setText(textField->get<std::string>());
    checkBox->setChecked(readBoolOr(json, "checked", false));

    checkBox->setActive(readBoolOr(json, "active", true));
}

// ------------------------------------------------------------- UiSlider

nlohmann::json writeUiSlider(UiSlider& slider)
{
    nlohmann::json json;
    json["type"] = "UiSlider";
    json["version"] = 1;
    json["active"] = slider.active();
    writeUiControl(slider, json);
    json["minimum"] = slider.minimum();
    json["maximum"] = slider.maximum();
    json["value"] = slider.value();
    return json;
}

void readUiSlider(GameObject& object, const nlohmann::json& json, const std::string& path,
                  SceneLoadResult& result)
{
    UiSlider* slider = object.addComponent<UiSlider>();
    if (!slider)
    {
        result.addError(path, "object already has a UiSlider component");
        return;
    }
    readUiControl(*slider, json);

    const f32 minimum = readNumberOr(json, "minimum", slider->minimum());
    const f32 maximum = readNumberOr(json, "maximum", slider->maximum());
    slider->setRange(minimum, maximum);
    slider->setValue(readNumberOr(json, "value", slider->value()));

    slider->setActive(readBoolOr(json, "active", true));
}

// --------------------------------------------------------- Collider

const char* colliderShapeName(ColliderShape shape)
{
    switch (shape)
    {
    case ColliderShape::Sphere:
        return "Sphere";
    case ColliderShape::Box:
        return "Box";
    case ColliderShape::Capsule:
        return "Capsule";
    case ColliderShape::Mesh:
        return "Mesh";
    }
    return "Sphere";
}

bool colliderShapeFromName(const std::string& name, ColliderShape& out)
{
    if (name == "Sphere")
        out = ColliderShape::Sphere;
    else if (name == "Box")
        out = ColliderShape::Box;
    else if (name == "Capsule")
        out = ColliderShape::Capsule;
    else if (name == "Mesh")
        out = ColliderShape::Mesh;
    else
        return false;
    return true;
}

const char* collisionResponseName(CollisionResponse response)
{
    switch (response)
    {
    case CollisionResponse::None:
        return "None";
    case CollisionResponse::Stop:
        return "Stop";
    case CollisionResponse::Slide:
        return "Slide";
    case CollisionResponse::SlideXZ:
        return "SlideXZ";
    }
    return "None";
}

bool collisionResponseFromName(const std::string& name, CollisionResponse& out)
{
    if (name == "None")
        out = CollisionResponse::None;
    else if (name == "Stop")
        out = CollisionResponse::Stop;
    else if (name == "Slide")
        out = CollisionResponse::Slide;
    else if (name == "SlideXZ")
        out = CollisionResponse::SlideXZ;
    else
        return false;
    return true;
}

nlohmann::json writeCollider(Collider& collider)
{
    nlohmann::json json;
    json["type"] = "Collider";
    json["version"] = 1;
    json["active"] = collider.active();
    json["shape"] = colliderShapeName(collider.shape());
    json["radius"] = collider.radius();
    json["halfExtents"] = writeVec3(collider.halfExtents());
    json["height"] = collider.height();
    json["collisionType"] = collider.type();
    json["response"] = collisionResponseName(collider.response());
    return json;
}

// The octree itself is never written - Mesh rebuilds it from the sibling
// MeshRenderer's mesh asset, the way NavMeshSurface rebuilds its nav mesh
// from the same source, so it must appear first in this object's component
// array (writeComponents() already orders MeshRenderer ahead of Collider).
void readCollider(GameObject& object, const nlohmann::json& json, const std::string& path,
                  SceneLoadResult& result)
{
    ColliderShape shape = ColliderShape::Sphere;
    const auto shapeField = json.find("shape");
    if (shapeField == json.end() || !shapeField->is_string() ||
        !colliderShapeFromName(shapeField->get<std::string>(), shape))
    {
        result.addError(path + ".shape", "missing or not one of Sphere/Box/Capsule/Mesh");
        return;
    }

    f32 radius = 0.5f, height = 1.0f;
    glm::vec3 halfExtents(0.5f);
    bool ok = true;
    ok &= readFloatField(json, "radius", radius, path, result);
    ok &= readVec3Field(json, "halfExtents", halfExtents, path, result);
    ok &= readFloatField(json, "height", height, path, result);
    if (!ok)
        return;

    CollisionResponse response = CollisionResponse::None;
    const auto responseField = json.find("response");
    if (responseField == json.end() || !responseField->is_string() ||
        !collisionResponseFromName(responseField->get<std::string>(), response))
    {
        result.addError(path + ".response", "missing or not one of None/Stop/Slide/SlideXZ");
        return;
    }

    Collider* collider = object.addComponent<Collider>();
    if (!collider)
    {
        result.addError(path, "object already has a Collider component");
        return;
    }

    switch (shape)
    {
    case ColliderShape::Sphere:
        collider->setSphere(radius);
        break;
    case ColliderShape::Box:
        collider->setBox(halfExtents);
        break;
    case ColliderShape::Capsule:
        collider->setCapsule(radius, height);
        break;
    case ColliderShape::Mesh:
        if (!collider->rebuildMeshFromRenderer())
            result.addWarning(path + ".shape", "Mesh collider has no sibling MeshRenderer with "
                                                "geometry to build from");
        break;
    }

    collider->setType(static_cast<u32>(readNumberOr(json, "collisionType", 0.0f) + 0.5f));
    collider->setResponse(response);

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        collider->setActive(false);
}

// ----------------------------------------------------- BoxCollider

nlohmann::json writeBoxCollider(BoxCollider& collider)
{
    nlohmann::json json;
    json["type"] = "BoxCollider";
    json["version"] = 1;
    json["active"] = collider.active();
    json["center"] = writeVec3(collider.center());
    json["size"] = writeVec3(collider.size());
    return json;
}

void readBoxCollider(GameObject& object, const nlohmann::json& json, const std::string& path,
                     SceneLoadResult& result)
{
    glm::vec3 center(0.0f), size(1.0f);
    bool ok = true;
    ok &= readVec3Field(json, "center", center, path, result);
    ok &= readVec3Field(json, "size", size, path, result);
    if (!ok)
        return;

    BoxCollider* collider = object.addComponent<BoxCollider>();
    if (!collider)
    {
        result.addError(path, "could not add a BoxCollider component");
        return;
    }
    collider->setCenter(center);
    collider->setSize(size);

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        collider->setActive(false);
}

// ----------------------------------------------------- SphereCollider

nlohmann::json writeSphereCollider(SphereCollider& collider)
{
    nlohmann::json json;
    json["type"] = "SphereCollider";
    json["version"] = 1;
    json["active"] = collider.active();
    json["center"] = writeVec3(collider.center());
    json["radius"] = collider.radius();
    return json;
}

void readSphereCollider(GameObject& object, const nlohmann::json& json, const std::string& path,
                        SceneLoadResult& result)
{
    glm::vec3 center(0.0f);
    f32 radius = 0.5f;
    bool ok = true;
    ok &= readVec3Field(json, "center", center, path, result);
    ok &= readFloatField(json, "radius", radius, path, result);
    if (!ok)
        return;

    SphereCollider* collider = object.addComponent<SphereCollider>();
    if (!collider)
    {
        result.addError(path, "could not add a SphereCollider component");
        return;
    }
    collider->setCenter(center);
    collider->setRadius(radius);

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        collider->setActive(false);
}

// ----------------------------------------------------- CapsuleCollider

const char* capsuleColliderDirectionName(CapsuleColliderDirection direction)
{
    switch (direction)
    {
    case CapsuleColliderDirection::X:
        return "X";
    case CapsuleColliderDirection::Y:
        return "Y";
    case CapsuleColliderDirection::Z:
        return "Z";
    }
    return "Y";
}

bool capsuleColliderDirectionFromName(const std::string& name, CapsuleColliderDirection& out)
{
    if (name == "X")
        out = CapsuleColliderDirection::X;
    else if (name == "Y")
        out = CapsuleColliderDirection::Y;
    else if (name == "Z")
        out = CapsuleColliderDirection::Z;
    else
        return false;
    return true;
}

nlohmann::json writeCapsuleCollider(CapsuleCollider& collider)
{
    nlohmann::json json;
    json["type"] = "CapsuleCollider";
    json["version"] = 1;
    json["active"] = collider.active();
    json["center"] = writeVec3(collider.center());
    json["radius"] = collider.radius();
    json["height"] = collider.height();
    json["direction"] = capsuleColliderDirectionName(collider.direction());
    return json;
}

void readCapsuleCollider(GameObject& object, const nlohmann::json& json, const std::string& path,
                         SceneLoadResult& result)
{
    glm::vec3 center(0.0f);
    f32 radius = 0.5f, height = 1.0f;
    bool ok = true;
    ok &= readVec3Field(json, "center", center, path, result);
    ok &= readFloatField(json, "radius", radius, path, result);
    ok &= readFloatField(json, "height", height, path, result);
    if (!ok)
        return;

    CapsuleColliderDirection direction = CapsuleColliderDirection::Y;
    const auto directionField = json.find("direction");
    if (directionField == json.end() || !directionField->is_string() ||
        !capsuleColliderDirectionFromName(directionField->get<std::string>(), direction))
    {
        result.addError(path + ".direction", "missing or not one of X/Y/Z");
        return;
    }

    CapsuleCollider* collider = object.addComponent<CapsuleCollider>();
    if (!collider)
    {
        result.addError(path, "could not add a CapsuleCollider component");
        return;
    }
    collider->setCenter(center);
    collider->setRadius(radius);
    collider->setHeight(height);
    collider->setDirection(direction);

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        collider->setActive(false);
}

// ----------------------------------------------------- PlaneCollider

nlohmann::json writePlaneCollider(PlaneCollider& collider)
{
    nlohmann::json json;
    json["type"] = "PlaneCollider";
    json["version"] = 1;
    json["active"] = collider.active();
    json["center"] = writeVec3(collider.center());
    json["normal"] = writeVec3(collider.normal());
    return json;
}

void readPlaneCollider(GameObject& object, const nlohmann::json& json, const std::string& path,
                       SceneLoadResult& result)
{
    glm::vec3 center(0.0f), normal(0.0f, 1.0f, 0.0f);
    bool ok = true;
    ok &= readVec3Field(json, "center", center, path, result);
    ok &= readVec3Field(json, "normal", normal, path, result);
    if (!ok)
        return;

    PlaneCollider* collider = object.addComponent<PlaneCollider>();
    if (!collider)
    {
        result.addError(path, "could not add a PlaneCollider component");
        return;
    }
    collider->setCenter(center);
    collider->setNormal(normal);

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        collider->setActive(false);
}

// ----------------------------------------------------- MeshCollider

nlohmann::json writeMeshCollider(MeshCollider& collider)
{
    nlohmann::json json;
    json["type"] = "MeshCollider";
    json["version"] = 1;
    json["active"] = collider.active();
    json["convex"] = collider.convex();
    return json;
}

// The shape itself is never written - it rebuilds from the sibling
// MeshRenderer's mesh asset, the way Collider's own Mesh shape does, so a
// MeshCollider must appear after MeshRenderer in this object's component
// array (writeComponents() already orders MeshRenderer first).
void readMeshCollider(GameObject& object, const nlohmann::json& json, const std::string& path,
                     SceneLoadResult& result)
{
    const bool convex = readBoolOr(json, "convex", false);

    MeshCollider* collider = object.addComponent<MeshCollider>();
    if (!collider)
    {
        result.addError(path, "could not add a MeshCollider component");
        return;
    }
    // setConvex() only rebuilds when it actually flips the flag, which is a
    // no-op for the common `convex == false` case matching the freshly
    // constructed default - so the sibling mesh still needs an explicit
    // first build either way.
    if (convex)
        collider->setConvex(true);
    if (!collider->rebuild())
        result.addWarning(path + ".convex", "MeshCollider has no sibling MeshRenderer with "
                                            "geometry to build from");

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        collider->setActive(false);
}

// ----------------------------------------------------- RigidBody

const char* rigidBodyShapeName(Physics::RigidBodyShape shape)
{
    switch (shape)
    {
    case Physics::RigidBodyShape::None:
        return "None";
    case Physics::RigidBodyShape::Sphere:
        return "Sphere";
    case Physics::RigidBodyShape::Box:
        return "Box";
    case Physics::RigidBodyShape::Capsule:
        return "Capsule";
    }
    return "None";
}

bool rigidBodyShapeFromName(const std::string& name, Physics::RigidBodyShape& out)
{
    if (name == "None")
        out = Physics::RigidBodyShape::None;
    else if (name == "Sphere")
        out = Physics::RigidBodyShape::Sphere;
    else if (name == "Box")
        out = Physics::RigidBodyShape::Box;
    else if (name == "Capsule")
        out = Physics::RigidBodyShape::Capsule;
    else
        return false;
    return true;
}

const char* rigidBodyTypeName(Physics::BodyType type)
{
    switch (type)
    {
    case Physics::BodyType::Static:
        return "Static";
    case Physics::BodyType::Dynamic:
        return "Dynamic";
    case Physics::BodyType::Kinematic:
        return "Kinematic";
    }
    return "Dynamic";
}

bool rigidBodyTypeFromName(const std::string& name, Physics::BodyType& out)
{
    if (name == "Static")
        out = Physics::BodyType::Static;
    else if (name == "Dynamic")
        out = Physics::BodyType::Dynamic;
    else if (name == "Kinematic")
        out = Physics::BodyType::Kinematic;
    else
        return false;
    return true;
}

nlohmann::json writeRigidBody(Physics::RigidBody& body)
{
    nlohmann::json json;
    json["type"] = "RigidBody";
    json["version"] = 1;
    json["active"] = body.active();
    json["bodyType"] = rigidBodyTypeName(body.bodyType());
    json["shape"] = rigidBodyShapeName(body.shapeKind());
    json["radius"] = body.radius();
    json["halfExtents"] = writeVec3(body.halfExtents());
    json["height"] = body.height();
    json["mass"] = body.mass();
    json["friction"] = body.friction();
    json["restitution"] = body.restitution();
    json["collisionGroup"] = body.collisionGroup();
    json["collisionMask"] = body.collisionMask();
    json["linearDamping"] = body.linearDamping();
    json["angularDamping"] = body.angularDamping();
    json["canSleep"] = body.canSleep();
    json["sleepEpsilon"] = body.sleepEpsilon();
    json["bullet"] = body.isBullet();
    // Only when it was set by hand: left alone the tensor is derived from the
    // shape and the mass on load, and writing a derived one back would pin it.
    if (body.hasInertiaOverride())
        json["inertiaTensor"] = writeMat3(body.inertiaTensor());
    json["enabled"] = body.enabled();
    return json;
}

void readRigidBody(GameObject& object, const nlohmann::json& json, const std::string& path,
                   SceneLoadResult& result)
{
    Physics::RigidBodyShape shape = Physics::RigidBodyShape::None;
    const auto shapeField = json.find("shape");
    if (shapeField == json.end() || !shapeField->is_string() ||
        !rigidBodyShapeFromName(shapeField->get<std::string>(), shape))
    {
        result.addError(path + ".shape", "missing or not one of None/Sphere/Box/Capsule");
        return;
    }

    Physics::BodyType bodyType = Physics::BodyType::Dynamic;
    const auto bodyTypeField = json.find("bodyType");
    if (bodyTypeField == json.end() || !bodyTypeField->is_string() ||
        !rigidBodyTypeFromName(bodyTypeField->get<std::string>(), bodyType))
    {
        result.addError(path + ".bodyType", "missing or not one of Static/Dynamic/Kinematic");
        return;
    }

    f32 radius = 0.5f, height = 1.0f, mass = 1.0f, friction = 0.5f, restitution = 0.0f;
    glm::vec3 halfExtents(0.5f);
    bool ok = true;
    ok &= readFloatField(json, "radius", radius, path, result);
    ok &= readVec3Field(json, "halfExtents", halfExtents, path, result);
    ok &= readFloatField(json, "height", height, path, result);
    ok &= readFloatField(json, "mass", mass, path, result);
    ok &= readFloatField(json, "friction", friction, path, result);
    ok &= readFloatField(json, "restitution", restitution, path, result);
    if (!ok)
        return;

    u32 collisionGroup = 1;
    const auto groupField = json.find("collisionGroup");
    if (groupField != json.end() && groupField->is_number_unsigned())
        collisionGroup = groupField->get<u32>();

    u32 collisionMask = 0xFFFFFFFFu;
    const auto maskField = json.find("collisionMask");
    if (maskField != json.end() && maskField->is_number_unsigned())
        collisionMask = maskField->get<u32>();

    // A collider read earlier in this same object's array may already have
    // asked Scene for an implicit static body (Scene::notifyColliderShapeChanged())
    // before this authored RigidBody entry is reached - reuse and promote it
    // rather than fail to add a second one into the single RigidBody slot.
    Physics::RigidBody* body = object.getComponent<Physics::RigidBody>();
    if (body && body->isImplicit())
        body->setImplicit(false);
    else
        body = object.addComponent<Physics::RigidBody>();
    if (!body)
    {
        result.addError(path, "object already has a RigidBody component");
        return;
    }

    switch (shape)
    {
    case Physics::RigidBodyShape::Sphere:
        body->setSphere(radius);
        break;
    case Physics::RigidBodyShape::Box:
        body->setBox(halfExtents);
        break;
    case Physics::RigidBodyShape::Capsule:
        body->setCapsule(radius, height);
        break;
    case Physics::RigidBodyShape::None:
        break;
    }

    body->setMass(mass);
    body->setBodyType(bodyType);
    body->setFriction(friction);
    body->setRestitution(restitution);
    body->setCollisionGroup(collisionGroup);
    body->setCollisionMask(collisionMask);
    body->setDamping(readNumberOr(json, "linearDamping", body->linearDamping()),
                     readNumberOr(json, "angularDamping", body->angularDamping()));
    body->setCanSleep(readBoolOr(json, "canSleep", body->canSleep()));
    body->setSleepEpsilon(readNumberOr(json, "sleepEpsilon", body->sleepEpsilon()));
    body->setBullet(readBoolOr(json, "bullet", body->isBullet()));
    body->setEnabled(readBoolOr(json, "enabled", true));

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        body->setActive(false);

    // Promoted from an implicit body, or authored alongside collider
    // components that were read earlier in this same array: either way,
    // colliders outrank the shape field above once this body is real, and
    // now also reach its descendants (the implicit path never did).
    body->rebuildColliderShape();

    // Last: setting the shape derives a tensor from it, so an authored one has
    // to be written after that or it would be recomputed away.
    glm::mat3 inertiaTensor(1.0f);
    if (readMat3(json, "inertiaTensor", inertiaTensor))
        body->setInertiaTensor(inertiaTensor);
}

// ----------------------------------------------------- Joint

const char* jointKindName(Physics::JointKind kind)
{
    switch (kind)
    {
    case Physics::JointKind::Distance:
        return "Distance";
    case Physics::JointKind::Fixed:
        return "Fixed";
    case Physics::JointKind::Hinge:
        return "Hinge";
    case Physics::JointKind::Slider:
        return "Slider";
    case Physics::JointKind::Piston:
        return "Piston";
    case Physics::JointKind::Universal:
        return "Universal";
    case Physics::JointKind::Point:
        return "Point";
    case Physics::JointKind::Wheel:
        return "Wheel";
    default:
        break;
    }
    return "Hinge";
}

bool jointKindFromName(const std::string& name, Physics::JointKind& out)
{
    if (name == "Distance")
        out = Physics::JointKind::Distance;
    else if (name == "Fixed")
        out = Physics::JointKind::Fixed;
    else if (name == "Hinge")
        out = Physics::JointKind::Hinge;
    else if (name == "Slider")
        out = Physics::JointKind::Slider;
    else if (name == "Piston")
        out = Physics::JointKind::Piston;
    else if (name == "Universal")
        out = Physics::JointKind::Universal;
    else if (name == "Point")
        out = Physics::JointKind::Point;
    else if (name == "Wheel")
        out = Physics::JointKind::Wheel;
    else
        return false;
    return true;
}

nlohmann::json writeJoint(Physics::Joint& joint)
{
    nlohmann::json json;
    json["type"] = "Joint";
    json["version"] = 1;
    json["active"] = joint.active();
    json["jointKind"] = jointKindName(joint.kind());
    json["target"] = joint.connectedBody() ? nlohmann::json(joint.connectedBody()->id())
                                           : nlohmann::json(nullptr);
    json["enabled"] = joint.enabled();

    // Every subtype field is written unconditionally, same convention as
    // Camera/Light above - unused ones for the current jointKind just carry
    // the class's own default.
    glm::vec3 axis(0.0f, 1.0f, 0.0f);
    f32 minDistance = 0.0f, maxDistance = 1.0f;
    f32 minAngle = 0.0f, maxAngle = 0.0f;
    f32 motorTargetVelocity = 0.0f, motorMaxForce = 0.0f;
    f32 motorTargetAngularVelocity = 0.0f, motorMaxTorque = 0.0f;
    switch (joint.kind())
    {
    case Physics::JointKind::Hinge:
    {
        Physics::HingeJoint& hinge = static_cast<Physics::HingeJoint&>(joint);
        axis = hinge.authoredAxis();
        minAngle = hinge.minAngle();
        maxAngle = hinge.maxAngle();
        motorTargetAngularVelocity = hinge.motorTargetVelocity();
        motorMaxTorque = hinge.motorMaxTorque();
        break;
    }
    case Physics::JointKind::Slider:
    {
        Physics::SliderJoint& slider = static_cast<Physics::SliderJoint&>(joint);
        axis = slider.authoredAxis();
        minDistance = slider.minDistance();
        maxDistance = slider.maxDistance();
        motorTargetVelocity = slider.motorTargetVelocity();
        motorMaxForce = slider.motorMaxForce();
        break;
    }
    case Physics::JointKind::Piston:
    {
        Physics::PistonJoint& piston = static_cast<Physics::PistonJoint&>(joint);
        axis = piston.authoredAxis();
        minDistance = piston.minLinearDistance();
        maxDistance = piston.maxLinearDistance();
        minAngle = piston.minAngularAngle();
        maxAngle = piston.maxAngularAngle();
        motorTargetVelocity = piston.linearMotorTargetVelocity();
        motorMaxForce = piston.linearMotorMaxForce();
        motorTargetAngularVelocity = piston.angularMotorTargetVelocity();
        motorMaxTorque = piston.angularMotorMaxTorque();
        break;
    }
    case Physics::JointKind::Universal:
        axis = static_cast<Physics::UniversalJoint&>(joint).authoredAxis();
        break;
    case Physics::JointKind::Distance:
        minDistance = static_cast<Physics::DistanceJoint&>(joint).authoredMinDistance();
        maxDistance = static_cast<Physics::DistanceJoint&>(joint).authoredMaxDistance();
        break;
    case Physics::JointKind::Wheel:
    {
        // The wheel carries two axes and a spring, so it writes its own
        // fields rather than borrowing the shared ones above; `axis` stays
        // the suspension one so a reader that only knows the common shape
        // still gets something meaningful.
        Physics::WheelJoint& wheel = static_cast<Physics::WheelJoint&>(joint);
        axis = wheel.authoredSuspensionAxis();
        minAngle = wheel.minSteeringAngle();
        maxAngle = wheel.maxSteeringAngle();
        motorTargetAngularVelocity = wheel.steeringMotorTargetVelocity();
        motorMaxTorque = wheel.steeringMotorMaxTorque();
        json["spinAxis"] = writeVec3(wheel.authoredSpinAxis());
        json["suspensionRestLength"] = wheel.suspensionRestLength();
        json["suspensionStiffness"] = wheel.suspensionStiffness();
        json["suspensionDamping"] = wheel.suspensionDamping();
        json["driveTargetVelocity"] = wheel.spinMotorTargetVelocity();
        json["driveMaxTorque"] = wheel.spinMotorMaxTorque();
        json["steerServoEnabled"] = wheel.steeringServoEnabled();
        json["steerServoTarget"] = wheel.steeringServoTargetAngle();
        json["steerServoMaxVelocity"] = wheel.steeringServoMaxAngularVelocity();
        break;
    }
    default:
        break;
    }
    // A servo holds an angle instead of a speed; without these two a joint
    // set up as a servo comes back as a dead motor.
    if (joint.kind() == Physics::JointKind::Hinge)
    {
        Physics::HingeJoint& hinge = static_cast<Physics::HingeJoint&>(joint);
        json["servoEnabled"] = hinge.servoEnabled();
        json["servoTarget"] = hinge.servoTargetAngle();
        json["servoMaxVelocity"] = hinge.servoMaxAngularVelocity();
    }
    else if (joint.kind() == Physics::JointKind::Slider)
    {
        Physics::SliderJoint& slider = static_cast<Physics::SliderJoint&>(joint);
        json["servoEnabled"] = slider.servoEnabled();
        json["servoTarget"] = slider.servoTargetPosition();
        json["servoMaxVelocity"] = slider.servoMaxSpeed();
    }
    json["axis"] = writeVec3(axis);
    json["minDistance"] = minDistance;
    json["maxDistance"] = maxDistance;
    json["minAngle"] = minAngle;
    json["maxAngle"] = maxAngle;
    json["motorTargetVelocity"] = motorTargetVelocity;
    json["motorMaxForce"] = motorMaxForce;
    json["motorTargetAngularVelocity"] = motorTargetAngularVelocity;
    json["motorMaxTorque"] = motorMaxTorque;
    return json;
}

void readJoint(GameObject& object, const nlohmann::json& json, const std::string& path, Scene& out,
              SceneLoadResult& result)
{
    Physics::JointKind kind = Physics::JointKind::Hinge;
    const auto kindField = json.find("jointKind");
    if (kindField == json.end() || !kindField->is_string() ||
        !jointKindFromName(kindField->get<std::string>(), kind))
    {
        result.addError(path + ".jointKind",
                        "missing or not one of Distance/Fixed/Hinge/Slider/Piston/Universal/Point");
        return;
    }

    // Only the fields the resolved kind actually consumes are required.
    const bool needsAxis = kind == Physics::JointKind::Hinge ||
                           kind == Physics::JointKind::Slider ||
                           kind == Physics::JointKind::Piston ||
                           kind == Physics::JointKind::Universal;
    glm::vec3 axis(0.0f, 1.0f, 0.0f);
    if (needsAxis && !readVec3Field(json, "axis", axis, path, result))
        return;

    f32 minDistance = 0.0f, maxDistance = 1.0f;
    if ((kind == Physics::JointKind::Distance || kind == Physics::JointKind::Slider ||
        kind == Physics::JointKind::Piston) &&
        (!readFloatField(json, "minDistance", minDistance, path, result) ||
         !readFloatField(json, "maxDistance", maxDistance, path, result)))
        return;

    f32 minAngle = 0.0f, maxAngle = 0.0f;
    if ((kind == Physics::JointKind::Hinge || kind == Physics::JointKind::Piston) &&
        (!readFloatField(json, "minAngle", minAngle, path, result) ||
         !readFloatField(json, "maxAngle", maxAngle, path, result)))
        return;

    f32 motorTargetVelocity = 0.0f, motorMaxForce = 0.0f;
    if ((kind == Physics::JointKind::Slider || kind == Physics::JointKind::Piston) &&
        (!readFloatField(json, "motorTargetVelocity", motorTargetVelocity, path, result) ||
         !readFloatField(json, "motorMaxForce", motorMaxForce, path, result)))
        return;

    f32 motorTargetAngularVelocity = 0.0f, motorMaxTorque = 0.0f;
    if ((kind == Physics::JointKind::Hinge || kind == Physics::JointKind::Piston) &&
        (!readFloatField(json, "motorTargetAngularVelocity", motorTargetAngularVelocity, path,
                         result) ||
         !readFloatField(json, "motorMaxTorque", motorMaxTorque, path, result)))
        return;

    GameObject* target = readTargetField(json, out, path, result);

    Physics::Joint* joint = nullptr;
    switch (kind)
    {
    case Physics::JointKind::Distance:
        if (Physics::DistanceJoint* distance = object.addComponent<Physics::DistanceJoint>())
        {
            distance->setAuthoredDistance(minDistance, maxDistance);
            joint = distance;
        }
        break;
    case Physics::JointKind::Fixed:
        joint = object.addComponent<Physics::FixedJoint>();
        break;
    case Physics::JointKind::Hinge:
        if (Physics::HingeJoint* hinge = object.addComponent<Physics::HingeJoint>())
        {
            hinge->setAuthoredAxis(axis);
            hinge->setLimits(minAngle, maxAngle);
            hinge->setMotor(motorTargetAngularVelocity, motorMaxTorque);
            joint = hinge;
        }
        break;
    case Physics::JointKind::Slider:
        if (Physics::SliderJoint* slider = object.addComponent<Physics::SliderJoint>())
        {
            slider->setAuthoredAxis(axis);
            slider->setLimits(minDistance, maxDistance);
            slider->setMotor(motorTargetVelocity, motorMaxForce);
            joint = slider;
        }
        break;
    case Physics::JointKind::Piston:
        if (Physics::PistonJoint* piston = object.addComponent<Physics::PistonJoint>())
        {
            piston->setAuthoredAxis(axis);
            piston->setLinearLimits(minDistance, maxDistance);
            piston->setAngularLimits(minAngle, maxAngle);
            piston->setLinearMotor(motorTargetVelocity, motorMaxForce);
            piston->setAngularMotor(motorTargetAngularVelocity, motorMaxTorque);
            joint = piston;
        }
        break;
    case Physics::JointKind::Universal:
        if (Physics::UniversalJoint* universal = object.addComponent<Physics::UniversalJoint>())
        {
            universal->setAuthoredAxis(axis);
            joint = universal;
        }
        break;
    case Physics::JointKind::Point:
        joint = object.addComponent<Physics::PointJoint>();
        break;
    case Physics::JointKind::Wheel:
        if (Physics::WheelJoint* wheel = object.addComponent<Physics::WheelJoint>())
        {
            glm::vec3 suspensionAxis(0.0f, -1.0f, 0.0f);
            glm::vec3 spinAxis(1.0f, 0.0f, 0.0f);
            readVec3Field(json, "axis", suspensionAxis, path, result);
            readVec3Field(json, "spinAxis", spinAxis, path, result);
            wheel->setAuthoredSuspensionAxis(suspensionAxis);
            wheel->setAuthoredSpinAxis(spinAxis);
            wheel->setSuspension(readNumberOr(json, "suspensionRestLength", 0.5f),
                                 readNumberOr(json, "suspensionStiffness", 0.0f),
                                 readNumberOr(json, "suspensionDamping", 0.0f));
            wheel->setSteeringLimits(readNumberOr(json, "minAngle", 0.0f),
                                     readNumberOr(json, "maxAngle", 0.0f));
            wheel->setSteeringMotor(readNumberOr(json, "motorTargetAngularVelocity", 0.0f),
                                    readNumberOr(json, "motorMaxTorque", 0.0f));
            wheel->setSpinMotor(readNumberOr(json, "driveTargetVelocity", 0.0f),
                                readNumberOr(json, "driveMaxTorque", 0.0f));
            // After setSteeringMotor above, since the two share the motor
            // and the last one written is the one that holds.
            if (readBoolOr(json, "steerServoEnabled", false))
                wheel->setSteeringServo(readNumberOr(json, "steerServoTarget", 0.0f),
                                        readNumberOr(json, "motorMaxTorque", 0.0f),
                                        readNumberOr(json, "steerServoMaxVelocity", 0.0f));
            joint = wheel;
        }
        break;
    default:
        break;
    }
    if (!joint)
    {
        result.addError(path, "object already has a Joint component");
        return;
    }

    // Applied after construction so it overrides the plain motor the kind
    // may have just been given: a servo and a velocity motor share the same
    // machinery, and whichever is written last wins.
    if (readBoolOr(json, "servoEnabled", false))
    {
        const f32 servoTarget = readNumberOr(json, "servoTarget", 0.0f);
        const f32 servoMaxVelocity = readNumberOr(json, "servoMaxVelocity", 0.0f);
        if (kind == Physics::JointKind::Hinge)
            static_cast<Physics::HingeJoint*>(joint)->setServo(servoTarget, motorMaxTorque,
                                                               servoMaxVelocity);
        else if (kind == Physics::JointKind::Slider)
            static_cast<Physics::SliderJoint*>(joint)->setServo(servoTarget, motorMaxForce,
                                                                servoMaxVelocity);
    }

    if (target)
        joint->setConnectedBody(target);
    joint->setEnabled(readBoolOr(json, "enabled", true));

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        joint->setActive(false);
}

// ----------------------------------------------------- ZenBehaviour

nlohmann::json writeZenBehaviour(ZenBehaviour& behaviour)
{
    nlohmann::json json;
    json["type"] = "ZenBehaviour";
    json["version"] = 1;
    json["active"] = behaviour.active();
    json["script"] = behaviour.scriptPath();

    // Only the overrides. The defaults belong to the script's __init__, and
    // writing them here would freeze a copy that goes stale the moment the
    // script is edited - the scene would keep resurrecting the old value.
    nlohmann::json properties = nlohmann::json::array();
    for (usize i = 0; i < behaviour.overrideCount(); ++i)
    {
        const ScriptProperty* property = behaviour.overrideAt(i);
        nlohmann::json entry;
        entry["name"] = property->name;
        switch (property->kind)
        {
        case ScriptProperty::Kind::Number:
            if (property->integer)
                entry["int"] = (s64)property->number;
            else
                entry["number"] = property->number;
            break;
        case ScriptProperty::Kind::String:
            entry["string"] = property->text;
            break;
        case ScriptProperty::Kind::Bool:
            entry["bool"] = property->flag;
            break;
        }
        properties.push_back(entry);
    }
    if (!properties.empty())
        json["properties"] = properties;
    return json;
}

// The value field's own name carries the type, so a number that was written
// as an int comes back as an int - a script testing "self.lives == 3" would
// break against a 3.0 restored from the file.
void readZenBehaviourProperty(ZenBehaviour& behaviour, const nlohmann::json& json,
                              const std::string& path, SceneLoadResult& result)
{
    if (!json.is_object())
    {
        result.addWarning(path, "expected an object, ignored");
        return;
    }
    const auto nameField = json.find("name");
    if (nameField == json.end() || !nameField->is_string())
    {
        result.addWarning(path + ".name", "missing or not a string, ignored");
        return;
    }
    const std::string name = nameField->get<std::string>();

    const auto intField = json.find("int");
    if (intField != json.end() && intField->is_number())
    {
        behaviour.setNumberOverride(name, (f64)intField->get<s64>(), true);
        return;
    }
    const auto numberField = json.find("number");
    if (numberField != json.end() && numberField->is_number())
    {
        behaviour.setNumberOverride(name, numberField->get<f64>(), false);
        return;
    }
    const auto stringField = json.find("string");
    if (stringField != json.end() && stringField->is_string())
    {
        behaviour.setStringOverride(name, stringField->get<std::string>());
        return;
    }
    const auto boolField = json.find("bool");
    if (boolField != json.end() && boolField->is_boolean())
    {
        behaviour.setBoolOverride(name, boolField->get<bool>());
        return;
    }
    result.addWarning(path, "no int/number/string/bool value, ignored");
}

void readZenBehaviour(GameObject& object, const nlohmann::json& json, const std::string& path,
                      SceneLoadResult& result)
{
    ZenBehaviour* behaviour = object.addComponent<ZenBehaviour>();
    if (!behaviour)
    {
        result.addError(path, "object already has a component in the Script slot");
        return;
    }

    const auto scriptField = json.find("script");
    const std::string script = scriptField != json.end() && scriptField->is_string()
                                   ? scriptField->get<std::string>()
                                   : std::string();
    // A script file that is gone or no longer compiles is a warning, not a
    // load error: the component and its path come back either way, so the
    // file can be fixed and reloaded from the inspector instead of the whole
    // scene refusing to open.
    if (!script.empty() && !behaviour->loadFile(script))
        result.addWarning(path + ".script", behaviour->lastError());

    // After the load, so the script's own declarations are known. The values
    // only reach the VM when the instance is built, on the first update.
    const auto propertiesField = json.find("properties");
    if (propertiesField != json.end() && propertiesField->is_array())
    {
        for (usize i = 0; i < propertiesField->size(); ++i)
            readZenBehaviourProperty(*behaviour, (*propertiesField)[i],
                                     path + ".properties[" + std::to_string(i) + "]", result);
    }

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        behaviour->setActive(false);
}

// -------------------------------------------------------- ParticleEffect

nlohmann::json writeParticleEffect(ParticleEffect& effect)
{
    const ParticleSystem::Emitter& emitter = effect.emitter();
    nlohmann::json json;
    json["type"] = "ParticleEffect";
    json["version"] = 1;
    json["active"] = effect.active();
    json["mode"] = particleEffectModeName(effect.mode());
    json["burstCount"] = effect.burstCount();
    json["autoDestroy"] = effect.autoDestroy();
    json["useOwnerDirection"] = effect.useOwnerDirection();
    json["playing"] = effect.isPlaying();
    // emitter.position is set from the owner every frame while playing
    // (see ParticleEffect::onUpdate()) - not worth round-tripping.
    json["rate"] = emitter.rate;
    json["direction"] = {emitter.direction.x, emitter.direction.y, emitter.direction.z};
    json["spread"] = emitter.spread;
    json["speedMin"] = emitter.speedMin;
    json["speedMax"] = emitter.speedMax;
    json["lifeMin"] = emitter.lifeMin;
    json["lifeMax"] = emitter.lifeMax;
    json["sizeBegin"] = emitter.sizeBegin;
    json["sizeEnd"] = emitter.sizeEnd;
    json["colorBegin"] = writeVec4(emitter.colorBegin);
    json["colorEnd"] = writeVec4(emitter.colorEnd);
    json["mass"] = emitter.mass;
    json["rotationVelocity"] = emitter.rotationVelocity;
    json["startRadius"] = emitter.startRadius;
    return json;
}

void readParticleEffect(GameObject& object, const nlohmann::json& json, const std::string& path,
                        SceneLoadResult& result)
{
    ParticleEffect* effect = object.addComponent<ParticleEffect>();
    if (!effect)
    {
        result.addError(path, "object already has a ParticleEffect component");
        return;
    }

    ParticleSystem::Emitter emitter;
    bool ok = true;
    ok &= readFloatField(json, "rate", emitter.rate, path, result);
    glm::vec3 direction = emitter.direction;
    const auto directionField = json.find("direction");
    ok &= directionField != json.end() && readVec3(*directionField, direction);
    emitter.direction = direction;
    ok &= readFloatField(json, "spread", emitter.spread, path, result);
    ok &= readFloatField(json, "speedMin", emitter.speedMin, path, result);
    ok &= readFloatField(json, "speedMax", emitter.speedMax, path, result);
    ok &= readFloatField(json, "lifeMin", emitter.lifeMin, path, result);
    ok &= readFloatField(json, "lifeMax", emitter.lifeMax, path, result);
    ok &= readFloatField(json, "sizeBegin", emitter.sizeBegin, path, result);
    ok &= readFloatField(json, "sizeEnd", emitter.sizeEnd, path, result);
    const auto colorBeginField = json.find("colorBegin");
    ok &= colorBeginField != json.end() && readVec4(*colorBeginField, emitter.colorBegin);
    const auto colorEndField = json.find("colorEnd");
    ok &= colorEndField != json.end() && readVec4(*colorEndField, emitter.colorEnd);
    ok &= readFloatField(json, "mass", emitter.mass, path, result);
    ok &= readFloatField(json, "rotationVelocity", emitter.rotationVelocity, path, result);
    ok &= readFloatField(json, "startRadius", emitter.startRadius, path, result);
    if (ok)
        effect->setEmitter(emitter);

    const auto modeField = json.find("mode");
    ParticleEffectMode mode = ParticleEffectMode::OneShot;
    if (modeField != json.end() && modeField->is_string() &&
        particleEffectModeFromName(modeField->get<std::string>(), mode))
        effect->setMode(mode);

    const auto burstCountField = json.find("burstCount");
    if (burstCountField != json.end() && burstCountField->is_number_unsigned())
        effect->setBurstCount(burstCountField->get<u32>());

    const auto autoDestroyField = json.find("autoDestroy");
    if (autoDestroyField != json.end() && autoDestroyField->is_boolean())
        effect->setAutoDestroy(autoDestroyField->get<bool>());

    const auto useOwnerField = json.find("useOwnerDirection");
    if (useOwnerField != json.end() && useOwnerField->is_boolean())
        effect->setUseOwnerDirection(useOwnerField->get<bool>());

    const auto playingField = json.find("playing");
    if (playingField != json.end() && playingField->is_boolean() && playingField->get<bool>())
        effect->play();

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        effect->setActive(false);
}

// ------------------------------------------------------- ParticleEmitter

const char* particleEmitterShapeName(ParticleEmitterShape shape)
{
    switch (shape)
    {
    case ParticleEmitterShape::Point:
        return "Point";
    case ParticleEmitterShape::Sphere:
        return "Sphere";
    case ParticleEmitterShape::Box:
        return "Box";
    case ParticleEmitterShape::Cone:
        return "Cone";
    case ParticleEmitterShape::Circle:
        return "Circle";
    case ParticleEmitterShape::Ring:
        return "Ring";
    }
    return "Point";
}

bool particleEmitterShapeFromName(const std::string& name, ParticleEmitterShape& out)
{
    if (name == "Point")
    {
        out = ParticleEmitterShape::Point;
        return true;
    }
    if (name == "Sphere")
    {
        out = ParticleEmitterShape::Sphere;
        return true;
    }
    if (name == "Box")
    {
        out = ParticleEmitterShape::Box;
        return true;
    }
    if (name == "Cone")
    {
        out = ParticleEmitterShape::Cone;
        return true;
    }
    if (name == "Circle")
    {
        out = ParticleEmitterShape::Circle;
        return true;
    }
    if (name == "Ring")
    {
        out = ParticleEmitterShape::Ring;
        return true;
    }
    return false;
}

const char* particleEmissionModeName(ParticleEmissionMode mode)
{
    switch (mode)
    {
    case ParticleEmissionMode::Continuous:
        return "Continuous";
    case ParticleEmissionMode::Burst:
        return "Burst";
    case ParticleEmissionMode::OneShot:
        return "OneShot";
    case ParticleEmissionMode::Pulse:
        return "Pulse";
    }
    return "Continuous";
}

bool particleEmissionModeFromName(const std::string& name, ParticleEmissionMode& out)
{
    if (name == "Continuous")
    {
        out = ParticleEmissionMode::Continuous;
        return true;
    }
    if (name == "Burst")
    {
        out = ParticleEmissionMode::Burst;
        return true;
    }
    if (name == "OneShot")
    {
        out = ParticleEmissionMode::OneShot;
        return true;
    }
    if (name == "Pulse")
    {
        out = ParticleEmissionMode::Pulse;
        return true;
    }
    return false;
}

nlohmann::json writeParticleEmitter(ParticleEmitter& emitter)
{
    nlohmann::json json;
    json["type"] = "ParticleEmitter";
    json["version"] = 1;
    json["active"] = emitter.active();
    json["maxParticles"] = emitter.maxParticles();
    json["emissionMode"] = particleEmissionModeName(emitter.emissionMode());
    json["emissionRate"] = emitter.emissionRate();
    json["burstCount"] = emitter.burstCount();
    json["burstInterval"] = emitter.burstInterval();
    json["oneShotCount"] = emitter.oneShotCount();
    json["pulseRate"] = emitter.pulseRate();
    json["particlesPerPulse"] = emitter.particlesPerPulse();
    json["shape"] = particleEmitterShapeName(emitter.shape());
    json["shapeRadius"] = emitter.shapeRadius();
    json["shapeInnerRadius"] = emitter.shapeInnerRadius();
    json["shapeConeAngle"] = emitter.shapeConeAngle();
    json["shapeBoxSize"] = {emitter.shapeBoxSize().x, emitter.shapeBoxSize().y,
                            emitter.shapeBoxSize().z};
    json["emissionOffset"] = {emitter.emissionOffset().x, emitter.emissionOffset().y,
                              emitter.emissionOffset().z};
    json["emissionDirection"] = {emitter.emissionDirection().x, emitter.emissionDirection().y,
                                 emitter.emissionDirection().z};
    json["spreadAngle"] = emitter.spreadAngle();
    json["lifetimeMin"] = emitter.lifetimeMin();
    json["lifetimeMax"] = emitter.lifetimeMax();
    json["speedMin"] = emitter.speedMin();
    json["speedMax"] = emitter.speedMax();
    json["sizeStart"] = {emitter.sizeStart().x, emitter.sizeStart().y};
    json["sizeEnd"] = {emitter.sizeEnd().x, emitter.sizeEnd().y};
    json["colorStart"] = emitter.colorStart().value();
    json["colorEnd"] = emitter.colorEnd().value();
    json["rotationSpeedMin"] = emitter.rotationSpeedMin();
    json["rotationSpeedMax"] = emitter.rotationSpeedMax();
    json["gravity"] = {emitter.gravity().x, emitter.gravity().y, emitter.gravity().z};
    json["drag"] = emitter.drag();
    json["duration"] = emitter.duration();
    json["loop"] = emitter.loop();
    json["usesAtlas"] = emitter.usesAtlas();
    json["atlasCols"] = emitter.atlasCols();
    json["atlasRows"] = emitter.atlasRows();
    json["additive"] = emitter.additive();
    json["depthTest"] = emitter.depthTest();
    json["billboardMode"] = billboardModeName(emitter.billboardMode());
    json["texture"] = emitter.textureFile();
    json["affectors"] = nlohmann::json::array();
    for (ParticleAffector* affector : emitter.affectors())
    {
        nlohmann::json value{{"enabled", affector->enabled}};
        if (const auto* gravity = dynamic_cast<const GravityAffector*>(affector))
            value["type"] = "Gravity", value["gravity"] = writeVec3(gravity->gravity);
        else if (const auto* drag = dynamic_cast<const DragAffector*>(affector))
            value["type"] = "Drag", value["drag"] = drag->drag;
        else if (const auto* vortex = dynamic_cast<const VortexAffector*>(affector))
            value["type"] = "Vortex", value["center"] = writeVec3(vortex->center), value["strength"] = vortex->strength, value["radius"] = vortex->radius;
        else if (const auto* attractor = dynamic_cast<const AttractorAffector*>(affector))
            value["type"] = "Attractor", value["position"] = writeVec3(attractor->position), value["strength"] = attractor->strength, value["radius"] = attractor->radius, value["repulse"] = attractor->repulse;
        else if (const auto* turbulence = dynamic_cast<const TurbulenceAffector*>(affector))
            value["type"] = "Turbulence", value["strength"] = turbulence->strength, value["frequency"] = turbulence->frequency;
        else if (const auto* color = dynamic_cast<const ColorOverLifetimeAffector*>(affector))
            value["type"] = "ColorOverLifetime", value["start"] = color->startColor.value(), value["end"] = color->endColor.value();
        else if (const auto* size = dynamic_cast<const SizeOverLifetimeAffector*>(affector))
            value["type"] = "SizeOverLifetime", value["start"] = {size->startSize.x, size->startSize.y}, value["end"] = {size->endSize.x, size->endSize.y};
        else
            continue;
        json["affectors"].push_back(value);
    }
    json["playing"] = emitter.isPlaying();
    return json;
}

void readParticleEmitter(GameObject& object, const nlohmann::json& json, const std::string& path,
                         SceneLoadResult& result)
{
    ParticleEmitter* emitter = object.addComponent<ParticleEmitter>();
    if (!emitter)
    {
        result.addError(path, "object already has a ParticleEmitter component");
        return;
    }

    const auto texture = json.find("texture");
    if (texture != json.end() && texture->is_string())
        emitter->setTextureFile(texture->get<std::string>());
    const auto affectors = json.find("affectors");
    if (affectors != json.end() && affectors->is_array())
        for (const auto& value : *affectors)
        {
            const auto typeField = value.find("type");
            if (!value.is_object() || typeField == value.end() || !typeField->is_string()) continue;
            const std::string type = typeField->get<std::string>();
            const auto readAffectorVec3 = [&](const char* key, glm::vec3& out)
            {
                const auto field = value.find(key);
                return field != value.end() && readVec3(*field, out);
            };
            const auto readAffectorBool = [&](const char* key, bool fallback)
            {
                const auto field = value.find(key);
                return field != value.end() && field->is_boolean() ? field->get<bool>() : fallback;
            };
            const auto readAffectorColor = [&](const char* key, Color& out)
            {
                const auto field = value.find(key);
                u64 packed = 0;
                if (field == value.end() || !readNonNegativeInteger(*field, packed) ||
                    packed > std::numeric_limits<u32>::max())
                    return false;
                out = Color(static_cast<u32>(packed));
                return true;
            };
            ParticleAffector* affector = nullptr;
            if (type == "Gravity") { glm::vec3 v; if (readAffectorVec3("gravity", v)) affector = new GravityAffector(v); }
            else if (type == "Drag") affector = new DragAffector(readNumberOr(value, "drag", 0.0f));
            else if (type == "Vortex") { glm::vec3 v; if (readAffectorVec3("center", v)) affector = new VortexAffector(v, readNumberOr(value, "strength", 0.0f), readNumberOr(value, "radius", 1.0f)); }
            else if (type == "Attractor") { glm::vec3 v; if (readAffectorVec3("position", v)) affector = new AttractorAffector(v, readNumberOr(value, "strength", 0.0f), readNumberOr(value, "radius", 1.0f), readAffectorBool("repulse", false)); }
            else if (type == "Turbulence") affector = new TurbulenceAffector(readNumberOr(value, "strength", 0.0f), readNumberOr(value, "frequency", 1.0f));
            else if (type == "ColorOverLifetime")
            {
                Color start;
                Color end;
                if (readAffectorColor("start", start) && readAffectorColor("end", end))
                    affector = new ColorOverLifetimeAffector(start, end);
            }
            else if (type == "SizeOverLifetime")
            {
                glm::vec2 a(0.0f), b(0.0f);
                const auto start = value.find("start");
                const auto end = value.find("end");
                if (start == value.end() || !start->is_array() || start->size() != 2 ||
                    !(*start)[0].is_number() || !(*start)[1].is_number() ||
                    end == value.end() || !end->is_array() || end->size() != 2 ||
                    !(*end)[0].is_number() || !(*end)[1].is_number())
                    continue;
                a = {(*start)[0].get<f32>(), (*start)[1].get<f32>()};
                b = {(*end)[0].get<f32>(), (*end)[1].get<f32>()};
                affector = new SizeOverLifetimeAffector(a, b);
            }
            if (affector) { affector->enabled = readAffectorBool("enabled", true); emitter->addAffector(affector); }
        }

    const auto maxParticlesField = json.find("maxParticles");
    if (maxParticlesField != json.end() && maxParticlesField->is_number_unsigned())
        emitter->setMaxParticles(maxParticlesField->get<u32>());

    const auto shapeField = json.find("shape");
    ParticleEmitterShape shape = ParticleEmitterShape::Point;
    if (shapeField != json.end() && shapeField->is_string() &&
        particleEmitterShapeFromName(shapeField->get<std::string>(), shape))
    {
        const f32 radius = readNumberOr(json, "shapeRadius", 1.0f);
        const f32 innerRadius = readNumberOr(json, "shapeInnerRadius", 0.5f);
        const f32 coneAngle = readNumberOr(json, "shapeConeAngle", 45.0f);
        glm::vec3 boxSize(1.0f);
        const auto boxSizeField = json.find("shapeBoxSize");
        if (boxSizeField != json.end())
            readVec3(*boxSizeField, boxSize);

        switch (shape)
        {
        case ParticleEmitterShape::Point:
            emitter->setShapePoint();
            break;
        case ParticleEmitterShape::Sphere:
            emitter->setShapeSphere(radius);
            break;
        case ParticleEmitterShape::Box:
            emitter->setShapeBox(boxSize);
            break;
        case ParticleEmitterShape::Cone:
            emitter->setShapeCone(coneAngle, radius);
            break;
        case ParticleEmitterShape::Circle:
            emitter->setShapeCircle(radius);
            break;
        case ParticleEmitterShape::Ring:
            emitter->setShapeRing(radius, innerRadius);
            break;
        }
    }

    const auto emissionOffsetField = json.find("emissionOffset");
    glm::vec3 emissionOffset(0.0f);
    if (emissionOffsetField != json.end() && readVec3(*emissionOffsetField, emissionOffset))
        emitter->setEmissionOffset(emissionOffset);

    const auto emissionDirectionField = json.find("emissionDirection");
    glm::vec3 emissionDirection(0.0f, 1.0f, 0.0f);
    if (emissionDirectionField != json.end() &&
        readVec3(*emissionDirectionField, emissionDirection))
        emitter->setEmissionDirection(emissionDirection);

    const auto spreadAngleField = json.find("spreadAngle");
    if (spreadAngleField != json.end() && spreadAngleField->is_number())
        emitter->setSpreadAngle(spreadAngleField->get<f32>());

    f32 lifetimeMin = 0.0f, lifetimeMax = 0.0f;
    const bool hasLifetimeMin = readFloatField(json, "lifetimeMin", lifetimeMin, path, result);
    const bool hasLifetimeMax = readFloatField(json, "lifetimeMax", lifetimeMax, path, result);
    if (hasLifetimeMin || hasLifetimeMax)
        emitter->setLifetime(hasLifetimeMin ? lifetimeMin : emitter->lifetimeMin(),
                             hasLifetimeMax ? lifetimeMax : emitter->lifetimeMax());

    f32 speedMin = 0.0f, speedMax = 0.0f;
    const bool hasSpeedMin = readFloatField(json, "speedMin", speedMin, path, result);
    const bool hasSpeedMax = readFloatField(json, "speedMax", speedMax, path, result);
    if (hasSpeedMin || hasSpeedMax)
        emitter->setSpeed(hasSpeedMin ? speedMin : emitter->speedMin(),
                          hasSpeedMax ? speedMax : emitter->speedMax());

    glm::vec3 sizeStart3(0.0f), sizeEnd3(0.0f);
    const auto sizeStartField = json.find("sizeStart");
    const bool hasSizeStart = sizeStartField != json.end() && sizeStartField->is_array() &&
                              sizeStartField->size() == 2 && (*sizeStartField)[0].is_number() &&
                              (*sizeStartField)[1].is_number();
    const auto sizeEndField = json.find("sizeEnd");
    const bool hasSizeEnd = sizeEndField != json.end() && sizeEndField->is_array() &&
                            sizeEndField->size() == 2 && (*sizeEndField)[0].is_number() &&
                            (*sizeEndField)[1].is_number();
    if (hasSizeStart || hasSizeEnd)
    {
        const glm::vec2 sizeStart = hasSizeStart ? glm::vec2((*sizeStartField)[0].get<f32>(),
                                                             (*sizeStartField)[1].get<f32>())
                                                 : emitter->sizeStart();
        const glm::vec2 sizeEnd =
            hasSizeEnd ? glm::vec2((*sizeEndField)[0].get<f32>(), (*sizeEndField)[1].get<f32>())
                       : emitter->sizeEnd();
        emitter->setSize(sizeStart, sizeEnd);
    }

    const auto colorStartField = json.find("colorStart");
    const auto colorEndField = json.find("colorEnd");
    if (colorStartField != json.end() && colorStartField->is_number_unsigned() &&
        colorEndField != json.end() && colorEndField->is_number_unsigned())
        emitter->setColor(Color(colorStartField->get<u32>()), Color(colorEndField->get<u32>()));

    f32 rotationMin = 0.0f, rotationMax = 0.0f;
    const bool hasRotationMin = readFloatField(json, "rotationSpeedMin", rotationMin, path, result);
    const bool hasRotationMax = readFloatField(json, "rotationSpeedMax", rotationMax, path, result);
    if (hasRotationMin || hasRotationMax)
        emitter->setRotationSpeed(hasRotationMin ? rotationMin : emitter->rotationSpeedMin(),
                                  hasRotationMax ? rotationMax : emitter->rotationSpeedMax());

    const auto gravityField = json.find("gravity");
    glm::vec3 gravity(0.0f);
    if (gravityField != json.end() && readVec3(*gravityField, gravity))
        emitter->setGravity(gravity);

    f32 drag = 0.0f;
    if (readFloatField(json, "drag", drag, path, result))
        emitter->setDrag(drag);

    f32 duration = -1.0f;
    if (readFloatField(json, "duration", duration, path, result))
        emitter->setDuration(duration);

    const auto loopField = json.find("loop");
    if (loopField != json.end() && loopField->is_boolean())
        emitter->setLoop(loopField->get<bool>());

    const auto usesAtlasField = json.find("usesAtlas");
    const auto atlasColsField = json.find("atlasCols");
    const auto atlasRowsField = json.find("atlasRows");
    if (usesAtlasField != json.end() && usesAtlasField->is_boolean() &&
        usesAtlasField->get<bool>() && atlasColsField != json.end() &&
        atlasColsField->is_number_unsigned() && atlasRowsField != json.end() &&
        atlasRowsField->is_number_unsigned())
        emitter->setAtlasGrid(atlasColsField->get<u32>(), atlasRowsField->get<u32>());

    const auto additiveField = json.find("additive");
    if (additiveField != json.end() && additiveField->is_boolean())
        emitter->setAdditive(additiveField->get<bool>());

    const auto depthTestField = json.find("depthTest");
    if (depthTestField != json.end() && depthTestField->is_boolean())
        emitter->setDepthTest(depthTestField->get<bool>());

    const auto billboardModeField = json.find("billboardMode");
    BillboardMode billboardMode = BillboardMode::Free;
    if (billboardModeField != json.end() && billboardModeField->is_string() &&
        billboardModeFromName(billboardModeField->get<std::string>(), billboardMode))
        emitter->setBillboardMode(billboardMode);

    // Emission mode is set last: setContinuous()/setBurst()/setOneShot()/
    // setPulse() each also assign the mode's own rate/count fields, which
    // the calls above already read from more specific keys - this only
    // fixes up which mode those values apply under.
    const auto emissionModeField = json.find("emissionMode");
    ParticleEmissionMode emissionMode = ParticleEmissionMode::Continuous;
    if (emissionModeField != json.end() && emissionModeField->is_string() &&
        particleEmissionModeFromName(emissionModeField->get<std::string>(), emissionMode))
    {
        switch (emissionMode)
        {
        case ParticleEmissionMode::Continuous:
            emitter->setContinuous(readNumberOr(json, "emissionRate", emitter->emissionRate()));
            break;
        case ParticleEmissionMode::Burst:
            emitter->setBurst((u32)readNumberOr(json, "burstCount", (f32)emitter->burstCount()),
                              readNumberOr(json, "burstInterval", emitter->burstInterval()));
            break;
        case ParticleEmissionMode::OneShot:
            emitter->setOneShot(
                (u32)readNumberOr(json, "oneShotCount", (f32)emitter->oneShotCount()));
            break;
        case ParticleEmissionMode::Pulse:
            emitter->setPulse(
                readNumberOr(json, "pulseRate", emitter->pulseRate()),
                (u32)readNumberOr(json, "particlesPerPulse", (f32)emitter->particlesPerPulse()));
            break;
        }
    }

    const auto playingField = json.find("playing");
    if (playingField != json.end() && playingField->is_boolean() && playingField->get<bool>())
        emitter->play();

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        emitter->setActive(false);
}

// -------------------------------------------------------------- Animator

nlohmann::json writeAnimator(Animator& animator)
{
    nlohmann::json json;
    json["type"] = "Animator";
    json["version"] = 1;
    json["active"] = animator.active();

    const AnimationSetHandle handle = animator.animationSet();
    const std::string& skeletonFile = Animations().skeletonSourceFile(handle);
    if (skeletonFile.empty() && animator.bound())
        Log::warning("SceneSerializer: Animator on '%s' is bound to an animation set not loaded "
                     "through AnimationManager::loadFromFiles(), not saved",
                     animator.owner() ? animator.owner()->name().c_str() : "?");
    json["skeleton"] = skeletonFile;
    nlohmann::json clips = nlohmann::json::array();
    for (const std::string& file : Animations().animationSourceFiles(handle))
        clips.push_back(file);
    json["clips"] = clips;

    std::string clip;
    f32 time = 0.0f;
    if (animator.layerCount() > 0)
    {
        AnimationLayer& layer = animator.layer(0);
        clip = layer.current();
        time = layer.time();
    }
    json["clip"] = clip;
    json["time"] = time;

    // Authored IK chains are part of the object, not of playback: without
    // them here a chain vanishes on save, and undo - which restores the
    // scene from exactly this - could never bring one back.
    nlohmann::json chains = nlohmann::json::array();
    for (u32 i = 0; i < animator.ikChainCount(); ++i)
    {
        const IKChain* chain = const_cast<Animator&>(animator).ikChain(i);
        if (!chain)
            continue;
        nlohmann::json entry;
        entry["tipBone"] = chain->tipBone;
        entry["target"] = writeVec3(chain->target);
        entry["length"] = chain->length;
        entry["iterations"] = chain->iterations;
        entry["enabled"] = chain->enabled;
        nlohmann::json constraints = nlohmann::json::array();
        const u32 linkCount = glm::min(chain->length, IKChain::MaxLinks);
        for (u32 link = 0; link < linkCount; ++link)
        {
            const IKConstraint& constraint = chain->constraints[link];
            nlohmann::json limits;
            limits["enabled"] = constraint.enabled;
            limits["minimum"] = writeVec3(constraint.minimum);
            limits["maximum"] = writeVec3(constraint.maximum);
            constraints.push_back(limits);
        }
        entry["constraints"] = constraints;
        chains.push_back(entry);
    }
    json["ikChains"] = chains;

    // A hand-authored pose - a character sat down to be placed in a car -
    // is not playback state to be resampled, it IS the object: without it
    // here, a scene reloads with the pose thrown away and the clip playing
    // again. Written by bone NAME, which survives a re-import that renumbers
    // bones, and only while pose editing is on, so an ordinary animated
    // character does not carry a copy of one frame of its own clip.
    json["poseEdit"] = animator.poseEditMode();
    if (animator.poseEditMode())
    {
        const Skeleton* skeleton = animator.skeleton();
        // Save the pre-IK source pose. Saving localPose() here would bake the
        // solved joints while also saving the chain, so loading would apply
        // IK a second time and compound the rotations again.
        const std::vector<LocalPose>& pose = animator.authoredPose();
        nlohmann::json bones = nlohmann::json::array();
        if (skeleton && pose.size() == skeleton->boneCount())
        {
            for (u32 i = 0; i < skeleton->boneCount(); ++i)
            {
                const LocalPose& local = pose[i];
                nlohmann::json entry;
                entry["bone"] = skeleton->bone(i).name;
                entry["position"] = writeVec3(local.position);
                entry["rotation"] = {local.rotation.x, local.rotation.y, local.rotation.z,
                                     local.rotation.w};
                entry["scale"] = writeVec3(local.scale);
                bones.push_back(entry);
            }
        }
        json["pose"] = bones;
    }

    // Known gap: AnimationLayer has no mode()/speed() getter (play()/
    // setSpeed() are setter-only), so PlayMode and playback speed cannot be
    // written back - a reload always restores Loop at speed 1. Only layer 0
    // is covered; multi-layer blending is not v1 scope.
    return json;
}

void readAnimator(GameObject& object, const nlohmann::json& json, const std::string& path,
                  SceneLoadResult& result)
{
    const auto skeletonField = json.find("skeleton");
    const std::string skeletonFile = (skeletonField != json.end() && skeletonField->is_string())
                                         ? skeletonField->get<std::string>()
                                         : std::string();
    std::vector<std::string> clipFiles;
    const auto clipsField = json.find("clips");
    if (clipsField != json.end() && clipsField->is_array())
        for (const nlohmann::json& entry : *clipsField)
            if (entry.is_string())
                clipFiles.push_back(entry.get<std::string>());
    const auto clipField = json.find("clip");
    const std::string clip = (clipField != json.end() && clipField->is_string())
                                 ? clipField->get<std::string>()
                                 : std::string();
    f32 time = 0.0f;
    const auto timeField = json.find("time");
    if (timeField != json.end() && timeField->is_number())
    {
        const f32 value = timeField->get<f32>();
        if (std::isfinite(value))
            time = value;
    }

    Animator* animator = object.addComponent<Animator>();
    if (!animator)
    {
        result.addError(path, "object already has an Animator component");
        return;
    }

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        animator->setActive(false);

    if (skeletonFile.empty())
        return; // valid: nothing bound yet

    // AnimationManager::loadFromFiles() caches by (skeleton, clips) itself,
    // so several Animators naming the same character within one load still
    // only decode the files once - no cache needed here on top of it.
    const AnimationSetHandle handle = Animations().loadFromFiles(skeletonFile, clipFiles);
    if (!handle.valid())
    {
        result.addWarning(path + ".skeleton",
                          "could not load skeleton/animations from '" + skeletonFile + "'");
        return;
    }
    animator->bind(handle);
    if (!clip.empty())
    {
        animator->play(clip, PlayMode::Loop, 0.0f);
        if (animator->layerCount() > 0)
            animator->layer(0).seek(time);
    }

    // Pose edit mode goes on BEFORE the bones are written: with it off,
    // update() resamples the clip into the pose every frame and would wipe
    // what is restored here on the very next tick.
    const bool poseEdit = readBoolOr(json, "poseEdit", false);
    if (poseEdit)
    {
        animator->setPoseEditMode(true);
        const auto poseField = json.find("pose");
        const Skeleton* skeleton = animator->skeleton();
        if (poseField != json.end() && poseField->is_array() && skeleton)
        {
            for (const nlohmann::json& entry : *poseField)
            {
                if (!entry.is_object())
                    continue;
                const auto nameField = entry.find("bone");
                if (nameField == entry.end() || !nameField->is_string())
                    continue;
                const s32 bone = skeleton->findBone(nameField->get<std::string>().c_str());
                if (bone < 0)
                    continue;

                LocalPose local = animator->localPose()[static_cast<usize>(bone)];
                const auto positionField = entry.find("position");
                if (positionField != entry.end())
                    readVec3(*positionField, local.position);
                const auto rotationField = entry.find("rotation");
                if (rotationField != entry.end() && readQuat(*rotationField, local.rotation))
                    local.rotation = glm::normalize(local.rotation);
                const auto scaleField = entry.find("scale");
                if (scaleField != entry.end())
                    readVec3(*scaleField, local.scale);
                animator->setBoneLocalPose(static_cast<u32>(bone), local);
            }
        }
    }

    // After bind(), so a chain is added against the skeleton its tip bone
    // index was written for.
    const auto chainsField = json.find("ikChains");
    if (chainsField == json.end() || !chainsField->is_array())
        return;
    for (const nlohmann::json& entry : *chainsField)
    {
        if (!entry.is_object())
            continue;
        IKChain chain;
        chain.tipBone = static_cast<s32>(readNumberOr(entry, "tipBone", -1.0f));
        if (chain.tipBone < 0)
            continue;
        const auto targetField = entry.find("target");
        if (targetField != entry.end())
            readVec3(*targetField, chain.target);
        chain.length = static_cast<u32>(
            glm::max(1.0f, readNumberOr(entry, "length", static_cast<f32>(chain.length))));
        chain.iterations = static_cast<u32>(
            glm::max(1.0f, readNumberOr(entry, "iterations", static_cast<f32>(chain.iterations))));
        chain.enabled = readBoolOr(entry, "enabled", chain.enabled);

        const auto constraintsField = entry.find("constraints");
        if (constraintsField != entry.end() && constraintsField->is_array())
        {
            u32 link = 0;
            for (const nlohmann::json& limits : *constraintsField)
            {
                if (link >= IKChain::MaxLinks)
                    break;
                if (!limits.is_object())
                {
                    ++link;
                    continue;
                }
                IKConstraint& constraint = chain.constraints[link];
                constraint.enabled = readBoolOr(limits, "enabled", constraint.enabled);
                const auto minimumField = limits.find("minimum");
                if (minimumField != limits.end())
                    readVec3(*minimumField, constraint.minimum);
                const auto maximumField = limits.find("maximum");
                if (maximumField != limits.end())
                    readVec3(*maximumField, constraint.maximum);
                ++link;
            }
        }
        animator->addIKChain(chain);
    }
}

// -------------------------------------------------------------- BoneAttachment

// A bone is named, not indexed, in the file: an index is only stable within
// one build of one skeleton, and BoneAttachment::bind() itself is content to
// take either - see Skeleton::bone(index).name for how the name is read back
// out for writing.
struct PendingBoneAttachment
{
    BoneAttachment* attachment = nullptr;
    u64 targetId = 0;
    std::string boneName;
    std::string path;
};

nlohmann::json writeBoneAttachment(BoneAttachment& attachment)
{
    nlohmann::json json;
    json["type"] = "BoneAttachment";
    json["version"] = 1;
    json["active"] = attachment.active();

    Animator* animator = attachment.animator();
    const Skeleton* skeleton = animator ? animator->skeleton() : nullptr;
    const s32 boneIndex = attachment.boneIndex();
    if (animator && animator->owner() && skeleton && boneIndex >= 0 &&
        static_cast<u32>(boneIndex) < skeleton->boneCount())
    {
        json["target"] = animator->owner()->id();
        json["bone"] = skeleton->bone(static_cast<u32>(boneIndex)).name;
    }
    else
    {
        json["target"] = nullptr;
        json["bone"] = "";
    }
    return json;
}

// Only creates the component and records what it should end up bound to -
// the bind() call itself waits for resolveBoneAttachments(), run once every
// object's every component has been read, because the target's Animator may
// not exist yet at this point (it can appear later in the array).
void readBoneAttachment(GameObject& object, const nlohmann::json& json, const std::string& path,
                        std::vector<PendingBoneAttachment>& pending, SceneLoadResult& result)
{
    BoneAttachment* attachment = object.addComponent<BoneAttachment>();
    if (!attachment)
    {
        result.addError(path, "object already has a BoneAttachment component");
        return;
    }

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        attachment->setActive(false);

    const auto targetField = json.find("target");
    if (targetField == json.end() || targetField->is_null())
        return; // valid: unbound

    u64 targetId = 0;
    if (!readNonNegativeInteger(*targetField, targetId) || targetId == 0)
    {
        result.addWarning(path + ".target", "not a valid id, ignored");
        return;
    }
    const auto boneField = json.find("bone");
    if (boneField == json.end() || !boneField->is_string() || boneField->get<std::string>().empty())
    {
        result.addWarning(path + ".bone", "missing bone name, attachment left unbound");
        return;
    }
    pending.push_back({attachment, targetId, boneField->get<std::string>(), path});
}

void resolveBoneAttachments(Scene& out, const std::vector<PendingBoneAttachment>& pending,
                            SceneLoadResult& result)
{
    for (const PendingBoneAttachment& entry : pending)
    {
        BoneAttachment* attachment = entry.attachment;
        if (!attachment)
            continue; // created moments ago by readBoneAttachment(); should always exist

        GameObject* target = out.findGameObject(entry.targetId);
        Animator* animator = target ? target->getComponent<Animator>() : nullptr;
        if (!animator)
        {
            result.addWarning(entry.path, "target object " + std::to_string(entry.targetId) +
                                              " has no Animator component");
            continue;
        }
        if (!attachment->bind(animator, entry.boneName))
            result.addWarning(entry.path,
                              "bone '" + entry.boneName + "' not found on target's skeleton");
    }
}

// -------------------------------------------------------------- Agent

nlohmann::json writeBehavior(const AI::Behavior& behavior)
{
    nlohmann::json json;
    json["type"] = AI::BehaviorFactory::name(behavior.type());
    json["gain"] = behavior.gain();

    nlohmann::json params = nlohmann::json::object();
    const u32 count = behavior.paramCount();
    for (u32 i = 0; i < count; ++i)
    {
        const AI::BehaviorParam& info = behavior.paramInfo(i);
        if (!info.name)
            continue;
        switch (info.kind)
        {
        case AI::BehaviorParam::Kind::Float:
            params[info.name] = behavior.paramFloat(i);
            break;
        case AI::BehaviorParam::Kind::Int:
            params[info.name] = static_cast<s32>(behavior.paramFloat(i));
            break;
        case AI::BehaviorParam::Kind::Bool:
            params[info.name] = behavior.paramBool(i);
            break;
        case AI::BehaviorParam::Kind::Vec3:
            params[info.name] = writeVec3(behavior.paramVec3(i));
            break;
        }
    }
    json["params"] = params;
    return json;
}

// Parameters come back by name, not by index: a table that gains a parameter
// in the middle would otherwise shift every later value of a saved scene into
// the wrong field.
void readBehavior(AI::Behavior& behavior, const nlohmann::json& json, const std::string& path,
                  SceneLoadResult& result)
{
    behavior.setGain(readNumberOr(json, "gain", behavior.gain()));

    const auto params = json.find("params");
    if (params == json.end())
        return;
    if (!params->is_object())
    {
        result.addWarning(path + ".params", "expected an object, ignored");
        return;
    }

    const u32 count = behavior.paramCount();
    for (u32 i = 0; i < count; ++i)
    {
        const AI::BehaviorParam& info = behavior.paramInfo(i);
        if (!info.name)
            continue;
        const auto field = params->find(info.name);
        if (field == params->end())
            continue;
        const std::string fieldPath = path + ".params." + info.name;
        switch (info.kind)
        {
        case AI::BehaviorParam::Kind::Float:
        case AI::BehaviorParam::Kind::Int:
            if (!field->is_number() || !std::isfinite(field->get<f32>()))
                result.addWarning(fieldPath, "not a finite number, ignored");
            else
                behavior.setParamFloat(i, field->get<f32>());
            break;
        case AI::BehaviorParam::Kind::Bool:
            if (!field->is_boolean())
                result.addWarning(fieldPath, "not a boolean, ignored");
            else
                behavior.setParamBool(i, field->get<bool>());
            break;
        case AI::BehaviorParam::Kind::Vec3:
        {
            glm::vec3 value(0.0f);
            if (!readVec3(*field, value))
                result.addWarning(fieldPath, "expected [x, y, z] of finite numbers, ignored");
            else
                behavior.setParamVec3(i, value);
            break;
        }
        }
    }
}

nlohmann::json writeAgent(Agent& agent)
{
    nlohmann::json json;
    json["type"] = "Agent";
    json["version"] = 1;
    json["active"] = agent.active();
    json["agentType"] = agent.type();
    json["friendMask"] = agent.friendMask();
    json["groupId"] = agent.groupId();
    json["senseRange"] = agent.senseRange();
    json["maxForce"] = agent.maxForce();
    json["maxSpeed"] = agent.maxSpeed();
    json["desiredSpeed"] = agent.desiredSpeed();
    json["radius"] = agent.radius();
    json["moveScalars"] = writeVec3(
        glm::vec3(agent.moveXScalar(), agent.moveYScalar(), agent.moveZScalar()));
    json["health"] = agent.health();
    json["syncPosition"] = agent.syncPosition();
    json["syncRotation"] = agent.syncRotation();
    json["modelYawOffset"] = agent.modelYawOffset();

    nlohmann::json behaviors = nlohmann::json::array();
    const usize count = agent.behaviorCount();
    for (usize i = 0; i < count; ++i)
    {
        const AI::Behavior* behavior = agent.behaviorAt(i);
        // A behavior outside the factory's registry (SteerBehavior wraps a
        // C++ callable) has no name to write and no way to be rebuilt.
        if (!behavior || behavior->type() == AI::BehaviorType::Count)
            continue;
        behaviors.push_back(writeBehavior(*behavior));
    }
    json["behaviors"] = behaviors;
    return json;
}

void readAgent(GameObject& object, const nlohmann::json& json, const std::string& path,
               SceneLoadResult& result)
{
    Agent* agent = object.addComponent<Agent>();
    if (!agent)
    {
        result.addError(path, "object already has an Agent component");
        return;
    }

    const auto agentType = json.find("agentType");
    if (agentType != json.end() && agentType->is_number_unsigned())
        agent->setType(agentType->get<AgentType>());
    const auto friendMask = json.find("friendMask");
    if (friendMask != json.end() && friendMask->is_number_unsigned())
        agent->setFriendMask(friendMask->get<AgentType>());
    const auto groupId = json.find("groupId");
    if (groupId != json.end() && groupId->is_number_unsigned())
        agent->setGroupId(groupId->get<u32>());

    agent->setSenseRange(readNumberOr(json, "senseRange", agent->senseRange()));
    agent->setMaxForce(readNumberOr(json, "maxForce", agent->maxForce()));
    agent->setMaxSpeed(readNumberOr(json, "maxSpeed", agent->maxSpeed()));
    agent->setDesiredSpeed(readNumberOr(json, "desiredSpeed", agent->desiredSpeed()));
    agent->setRadius(readNumberOr(json, "radius", agent->radius()));
    agent->setHealth(readNumberOr(json, "health", agent->health()));

    glm::vec3 moveScalars(agent->moveXScalar(), agent->moveYScalar(), agent->moveZScalar());
    const auto scalars = json.find("moveScalars");
    if (scalars != json.end() && !readVec3(*scalars, moveScalars))
        result.addWarning(path + ".moveScalars", "expected [x, y, z] of finite numbers, ignored");
    agent->setMoveScalars(moveScalars.x, moveScalars.y, moveScalars.z);

    agent->setSyncPosition(readBoolOr(json, "syncPosition", agent->syncPosition()));
    agent->setSyncRotation(readBoolOr(json, "syncRotation", agent->syncRotation()));
    agent->setModelYawOffset(readNumberOr(json, "modelYawOffset", agent->modelYawOffset()));

    const auto behaviors = json.find("behaviors");
    if (behaviors != json.end() && behaviors->is_array())
    {
        usize index = 0;
        for (const nlohmann::json& entry : *behaviors)
        {
            const std::string entryPath = path + ".behaviors[" + std::to_string(index) + "]";
            ++index;
            if (!entry.is_object())
            {
                result.addWarning(entryPath, "expected an object, ignored");
                continue;
            }
            const auto typeField = entry.find("type");
            AI::BehaviorType type = AI::BehaviorType::Count;
            if (typeField == entry.end() || !typeField->is_string() ||
                !AI::BehaviorFactory::fromName(typeField->get<std::string>().c_str(), type))
            {
                result.addWarning(entryPath + ".type", "unknown behavior type, ignored");
                continue;
            }
            AI::Behavior* behavior = agent->addBehavior(type);
            if (!behavior)
            {
                result.addWarning(entryPath, "behavior could not be created, ignored");
                continue;
            }
            readBehavior(*behavior, entry, entryPath, result);
        }
    }

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        agent->setActive(false);
}

// -------------------------------------------------------------- Obstacle

const char* obstacleShapeName(ObstacleShape shape)
{
    switch (shape)
    {
    case ObstacleShape::Sphere:
        return "Sphere";
    case ObstacleShape::Plane:
        return "Plane";
    case ObstacleShape::Rectangle:
        return "Rectangle";
    case ObstacleShape::Box:
        return "Box";
    }
    return "Sphere";
}

bool obstacleShapeFromName(const std::string& name, ObstacleShape& out)
{
    if (name == "Sphere")
        out = ObstacleShape::Sphere;
    else if (name == "Plane")
        out = ObstacleShape::Plane;
    else if (name == "Rectangle")
        out = ObstacleShape::Rectangle;
    else if (name == "Box")
        out = ObstacleShape::Box;
    else
        return false;
    return true;
}

const char* obstacleSeenFromName(AI::ObstacleSeenFrom seenFrom)
{
    switch (seenFrom)
    {
    case AI::ObstacleSeenFrom::Outside:
        return "Outside";
    case AI::ObstacleSeenFrom::Inside:
        return "Inside";
    case AI::ObstacleSeenFrom::Both:
        return "Both";
    }
    return "Outside";
}

bool obstacleSeenFromName(const std::string& name, AI::ObstacleSeenFrom& out)
{
    if (name == "Outside")
        out = AI::ObstacleSeenFrom::Outside;
    else if (name == "Inside")
        out = AI::ObstacleSeenFrom::Inside;
    else if (name == "Both")
        out = AI::ObstacleSeenFrom::Both;
    else
        return false;
    return true;
}

nlohmann::json writeObstacleShape(const ObstacleShapeDesc& desc)
{
    nlohmann::json json;
    json["shape"] = obstacleShapeName(desc.shape);
    json["seenFrom"] = obstacleSeenFromName(desc.seenFrom);
    // Every dimension is written whatever the shape, so switching shape in
    // the inspector and switching back does not zero the other one's size.
    json["radius"] = desc.radius;
    json["width"] = desc.width;
    json["height"] = desc.height;
    json["depth"] = desc.depth;
    json["offset"] = writeVec3(desc.offset);
    json["rotation"] = {desc.rotation.x, desc.rotation.y, desc.rotation.z, desc.rotation.w};
    return json;
}

nlohmann::json writeObstacle(Obstacle& obstacle)
{
    nlohmann::json json;
    json["type"] = "Obstacle";
    json["version"] = 2;
    json["active"] = obstacle.active();
    nlohmann::json shapes = nlohmann::json::array();
    const u32 count = obstacle.shapeCount();
    for (u32 i = 0; i < count; ++i)
        shapes.push_back(writeObstacleShape(obstacle.shapeDesc(i)));
    json["shapes"] = shapes;
    return json;
}

// One entry of the "shapes" array, or - for a version 1 file - the component
// object itself, whose shape fields sat at the top level.
bool readObstacleShape(const nlohmann::json& json, const std::string& path,
                       SceneLoadResult& result, ObstacleShapeDesc& out)
{
    const auto shapeField = json.find("shape");
    if (shapeField == json.end() || !shapeField->is_string() ||
        !obstacleShapeFromName(shapeField->get<std::string>(), out.shape))
    {
        result.addError(path + ".shape", "missing or not one of Sphere/Plane/Rectangle/Box");
        return false;
    }

    out.radius = readNumberOr(json, "radius", out.radius);
    out.width = readNumberOr(json, "width", out.width);
    out.height = readNumberOr(json, "height", out.height);
    out.depth = readNumberOr(json, "depth", out.depth);

    const auto offsetField = json.find("offset");
    if (offsetField != json.end() && !readVec3(*offsetField, out.offset))
        result.addWarning(path + ".offset", "not three finite numbers, ignored");
    const auto rotationField = json.find("rotation");
    if (rotationField != json.end())
    {
        // readQuat() only rejects a degenerate quaternion, so normalize here
        // the way GameObject::setRotation() does for the transform.
        if (readQuat(*rotationField, out.rotation))
            out.rotation = glm::normalize(out.rotation);
        else
            result.addWarning(path + ".rotation", "not four finite numbers, ignored");
    }

    const auto seenFromField = json.find("seenFrom");
    if (seenFromField != json.end())
    {
        if (!seenFromField->is_string() ||
            !obstacleSeenFromName(seenFromField->get<std::string>(), out.seenFrom))
            result.addWarning(path + ".seenFrom", "not one of Outside/Inside/Both, ignored");
    }
    return true;
}

void readObstacle(GameObject& object, const nlohmann::json& json, const std::string& path,
                  SceneLoadResult& result)
{
    // Version 1 wrote a single shape's fields at the top level of the
    // component object; version 2 writes a "shapes" array. A file without
    // "shapes" is read as one entry with no offset and no rotation, which is
    // exactly what version 1 meant.
    std::vector<ObstacleShapeDesc> shapes;
    const auto shapesField = json.find("shapes");
    if (shapesField != json.end())
    {
        if (!shapesField->is_array())
        {
            result.addError(path + ".shapes", "not an array");
            return;
        }
        usize index = 0;
        for (const nlohmann::json& entry : *shapesField)
        {
            const std::string entryPath = path + ".shapes[" + std::to_string(index) + "]";
            ++index;
            if (!entry.is_object())
            {
                result.addError(entryPath, "not an object");
                continue;
            }
            ObstacleShapeDesc desc;
            if (readObstacleShape(entry, entryPath, result, desc))
                shapes.push_back(desc);
        }
    }
    else
    {
        ObstacleShapeDesc desc;
        if (!readObstacleShape(json, path, result, desc))
            return;
        shapes.push_back(desc);
    }

    Obstacle* obstacle = object.addComponent<Obstacle>();
    if (!obstacle)
    {
        result.addError(path, "object already has an Obstacle component");
        return;
    }

    obstacle->clearShapes();
    for (const ObstacleShapeDesc& desc : shapes)
        obstacle->addShape(desc);

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        obstacle->setActive(false);
}

// -------------------------------------------------------------- Ragdoll

const char* ragdollShapeKindName(Physics::Ragdoll::ShapeKind kind)
{
    switch (kind)
    {
    case Physics::Ragdoll::ShapeKind::Capsule: return "Capsule";
    case Physics::Ragdoll::ShapeKind::Box: return "Box";
    case Physics::Ragdoll::ShapeKind::Sphere: return "Sphere";
    }
    return "Capsule";
}

Physics::Ragdoll::ShapeKind ragdollShapeKindFromName(const std::string& name)
{
    if (name == "Box")
        return Physics::Ragdoll::ShapeKind::Box;
    if (name == "Sphere")
        return Physics::Ragdoll::ShapeKind::Sphere;
    return Physics::Ragdoll::ShapeKind::Capsule;
}

nlohmann::json writeRagdollProfile(const Physics::Ragdoll::PartProfile& profile)
{
    nlohmann::json json;
    json["boneName"] = profile.boneName;
    json["farBoneName"] = profile.farBoneName;
    json["shapeKind"] = ragdollShapeKindName(profile.shapeKind);
    json["capsuleRadius"] = profile.capsuleRadius;
    json["capsuleHalfHeight"] = profile.capsuleHalfHeight;
    json["boxHalfExtents"] = writeVec3(profile.boxHalfExtents);
    json["sphereRadius"] = profile.sphereRadius;
    json["sizeScale"] = profile.sizeScale;
    json["localOffset"] = writeVec3(profile.localOffset);
    json["localRotation"] = {profile.localRotation.x, profile.localRotation.y,
                             profile.localRotation.z, profile.localRotation.w};
    // Both derived - mass from Ragdoll::totalMass() times this part's fixed
    // anatomical fraction, density from mass over this part's own shape
    // volume - recomputed fresh by computePlacement() every activate()/
    // previewPart(), nothing authored to persist in either. Written anyway,
    // read-only, so a scene file opened outside the editor still shows what
    // this part massed (and its implied density) the moment it was saved.
    json["mass"] = profile.mass;
    json["density"] = profile.density;
    json["hingeMinAngle"] = profile.hingeMinAngle;
    json["hingeMaxAngle"] = profile.hingeMaxAngle;
    json["swingLimitY"] = profile.swingLimitY;
    json["swingLimitZ"] = profile.swingLimitZ;
    json["twistMinAngle"] = profile.twistMinAngle;
    json["twistMaxAngle"] = profile.twistMaxAngle;
    return json;
}

void readRagdollProfile(const nlohmann::json& json, Physics::Ragdoll::PartProfile& profile)
{
    if (const auto field = json.find("shapeKind"); field != json.end() && field->is_string())
        profile.shapeKind = ragdollShapeKindFromName(field->get<std::string>());
    if (const auto field = json.find("capsuleRadius"); field != json.end() && field->is_number())
        profile.capsuleRadius = field->get<f32>();
    if (const auto field = json.find("capsuleHalfHeight"); field != json.end() && field->is_number())
        profile.capsuleHalfHeight = field->get<f32>();
    glm::vec3 boxHalfExtents;
    if (const auto field = json.find("boxHalfExtents");
        field != json.end() && readVec3(*field, boxHalfExtents))
        profile.boxHalfExtents = boxHalfExtents;
    if (const auto field = json.find("sphereRadius"); field != json.end() && field->is_number())
        profile.sphereRadius = field->get<f32>();
    if (const auto field = json.find("sizeScale"); field != json.end() && field->is_number())
        profile.sizeScale = field->get<f32>();
    glm::vec3 localOffset;
    if (const auto field = json.find("localOffset");
        field != json.end() && readVec3(*field, localOffset))
        profile.localOffset = localOffset;
    glm::quat localRotation;
    if (const auto field = json.find("localRotation");
        field != json.end() && readQuat(*field, localRotation))
        profile.localRotation = glm::normalize(localRotation);
    // Neither mass nor density is read back - see writeRagdollProfile()'s own
    // comment - both are overwritten by the first activate()/previewPart()
    // regardless, from Ragdoll::totalMass() (read separately, see
    // readRagdoll() below) and the shape this file's own fields just set up.
    if (const auto field = json.find("hingeMinAngle"); field != json.end() && field->is_number())
        profile.hingeMinAngle = field->get<f32>();
    if (const auto field = json.find("hingeMaxAngle"); field != json.end() && field->is_number())
        profile.hingeMaxAngle = field->get<f32>();
    if (const auto field = json.find("swingLimitY"); field != json.end() && field->is_number())
        profile.swingLimitY = field->get<f32>();
    if (const auto field = json.find("swingLimitZ"); field != json.end() && field->is_number())
        profile.swingLimitZ = field->get<f32>();
    if (const auto field = json.find("twistMinAngle"); field != json.end() && field->is_number())
        profile.twistMinAngle = field->get<f32>();
    if (const auto field = json.find("twistMaxAngle"); field != json.end() && field->is_number())
        profile.twistMaxAngle = field->get<f32>();
}

nlohmann::json writeRagdoll(Ragdoll& ragdoll)
{
    nlohmann::json json;
    json["type"] = "Ragdoll";
    json["version"] = 2;
    // Every component's `active` field means Enabled. Ragdoll::active()
    // deliberately reports whether its physics bodies are simulating and
    // hides Component::active(), so qualify the base call here. Otherwise a
    // perfectly enabled, not-yet-triggered scripted ragdoll saves as false
    // and reload disables the component before the script can use it.
    json["active"] = ragdoll.Component::active();
    json["collisionMask"] = ragdoll.collisionMask();
    json["activateOnStart"] = ragdoll.activateOnStart();
    json["totalMass"] = ragdoll.physics().totalMass();

    // Only meaningful once build() has run at least once (ensureBuilt(),
    // called below so an object saved right after Add Component still
    // writes its ten default profiles, not nothing).
    ragdoll.ensureBuilt();
    nlohmann::json parts = nlohmann::json::array();
    for (u32 i = 0; i < static_cast<u32>(Physics::RagdollPart::Count); ++i)
    {
        const auto p = static_cast<Physics::RagdollPart>(i);
        nlohmann::json part = writeRagdollProfile(ragdoll.physics().profile(p));
        part["resolved"] = ragdoll.physics().resolved(p);
        const Physics::RagdollPart parentOverride = ragdoll.physics().parentOverride(p);
        if (parentOverride != Physics::RagdollPart::Count)
            part["parentOverride"] = static_cast<u32>(parentOverride);
        parts.push_back(part);
    }
    json["parts"] = parts;
    return json;
}

void readRagdoll(GameObject& object, const nlohmann::json& json, const std::string& path,
                 SceneLoadResult& result)
{
    Ragdoll* ragdoll = object.addComponent<Ragdoll>();
    if (!ragdoll)
    {
        result.addError(path, "object already has a Ragdoll component");
        return;
    }

    const auto maskField = json.find("collisionMask");
    if (maskField != json.end() && maskField->is_number_unsigned())
        ragdoll->setCollisionMask(maskField->get<u32>());

    const auto activateOnStartField = json.find("activateOnStart");
    if (activateOnStartField != json.end() && activateOnStartField->is_boolean())
        ragdoll->setActivateOnStart(activateOnStartField->get<bool>());

    // ensureBuilt() below seeds mTotalMass at its own 75 kg default before
    // this ever runs, so a file with no totalMass field (older than this
    // field, or one that just never changed it) keeps that default rather
    // than reading 0.
    const auto totalMassField = json.find("totalMass");
    if (totalMassField != json.end() && totalMassField->is_number())
        ragdoll->physics().setTotalMass(totalMassField->get<f32>());

    // Bone reassignment and per-part tuning both sit on top of whatever
    // build() resolves by itself - has to run before either is applied, the
    // same way ensureBuilt() runs lazily from the first onUpdate() otherwise.
    ragdoll->ensureBuilt();
    const Skeleton* skeleton = ragdoll->skeleton();
    const auto partsField = json.find("parts");
    if (partsField != json.end() && partsField->is_array())
    {
        const u32 partCount = glm::min<u32>(static_cast<u32>(partsField->size()),
                                            static_cast<u32>(Physics::RagdollPart::Count));
        for (u32 i = 0; i < partCount; ++i)
        {
            const auto p = static_cast<Physics::RagdollPart>(i);
            const nlohmann::json& part = (*partsField)[i];
            const auto boneNameField = part.find("boneName");
            if (skeleton && boneNameField != part.end() && boneNameField->is_string())
            {
                const std::string boneName = boneNameField->get<std::string>();
                const s32 boneIndex = boneName.empty() ? -1 : skeleton->findBone(boneName.c_str());
                if (boneIndex != ragdoll->physics().boneIndex(p))
                    ragdoll->assignBone(p, boneIndex);
            }
            readRagdollProfile(part, ragdoll->physics().profile(p));
        }
        // Second pass, once every part's bone is in place: an override
        // naming a part whose own bone assignment appears later in this
        // same array would otherwise be rejected as "not an ancestor yet".
        for (u32 i = 0; i < partCount; ++i)
        {
            const auto p = static_cast<Physics::RagdollPart>(i);
            const nlohmann::json& part = (*partsField)[i];
            const auto overrideField = part.find("parentOverride");
            if (overrideField != part.end() && overrideField->is_number_unsigned() &&
                overrideField->get<u32>() < static_cast<u32>(Physics::RagdollPart::Count))
                ragdoll->setParentOverride(
                    p, static_cast<Physics::RagdollPart>(overrideField->get<u32>()));
        }
    }

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        ragdoll->setActive(false);
}

// -------------------------------------------------------------- SoftBody

const char* softBodyPinModeName(SoftBody::PinMode mode)
{
    switch (mode)
    {
    case SoftBody::PinMode::None: return "None";
    case SoftBody::PinMode::TopRow: return "TopRow";
    case SoftBody::PinMode::Corners: return "Corners";
    case SoftBody::PinMode::HeightThreshold: return "HeightThreshold";
    case SoftBody::PinMode::Anchors: return "Anchors";
    }
    return "TopRow";
}

bool softBodyPinModeFromName(const std::string& name, SoftBody::PinMode& out)
{
    if (name == "None") { out = SoftBody::PinMode::None; return true; }
    if (name == "TopRow") { out = SoftBody::PinMode::TopRow; return true; }
    if (name == "Corners") { out = SoftBody::PinMode::Corners; return true; }
    if (name == "HeightThreshold") { out = SoftBody::PinMode::HeightThreshold; return true; }
    if (name == "Anchors") { out = SoftBody::PinMode::Anchors; return true; }
    return false;
}

const char* softBodyBendTypeName(Physics::SoftBody::BendType type)
{
    switch (type)
    {
    case Physics::SoftBody::BendType::None: return "None";
    case Physics::SoftBody::BendType::Distance: return "Distance";
    case Physics::SoftBody::BendType::Dihedral: return "Dihedral";
    }
    return "Distance";
}

bool softBodyBendTypeFromName(const std::string& name, Physics::SoftBody::BendType& out)
{
    if (name == "None") { out = Physics::SoftBody::BendType::None; return true; }
    if (name == "Distance") { out = Physics::SoftBody::BendType::Distance; return true; }
    if (name == "Dihedral") { out = Physics::SoftBody::BendType::Dihedral; return true; }
    return false;
}

nlohmann::json writeSoftBody(SoftBody& softBody)
{
    nlohmann::json json;
    json["type"] = "SoftBody";
    json["version"] = 1;
    json["active"] = softBody.active();
    json["totalMass"] = softBody.totalMass();
    json["structuralCompliance"] = softBody.structuralCompliance();
    json["bendCompliance"] = softBody.bendCompliance();
    json["bendType"] = softBodyBendTypeName(softBody.bendType());
    json["damping"] = softBody.damping();
    json["maxLinearVelocity"] = softBody.maxLinearVelocity();
    json["collisionMargin"] = softBody.collisionMargin();
    json["gravity"] = writeVec3(softBody.gravity());
    json["substeps"] = softBody.substeps();
    json["useLongRangeAttachments"] = softBody.useLongRangeAttachments();
    json["lraMultiplier"] = softBody.lraMultiplier();
    json["wind"] = writeVec3(softBody.wind());
    json["collideWithWorld"] = softBody.collideWithWorld();
    json["twoWayCoupling"] = softBody.twoWayCoupling();
    json["useVolumeConstraint"] = softBody.useVolumeConstraint();
    json["volumeCompliance"] = softBody.volumeCompliance();
    json["pressure"] = softBody.pressure();
    json["pinMode"] = softBodyPinModeName(softBody.pinMode());
    json["pinEpsilon"] = softBody.pinEpsilon();
    json["heightThreshold"] = softBody.heightThreshold();
    json["leftAnchor"] = softBody.leftAnchorId();
    json["rightAnchor"] = softBody.rightAnchorId();
    json["simulateInEditor"] = softBody.simulateInEditor();
    return json;
}

void readSoftBody(GameObject& object, const nlohmann::json& json, const std::string& path,
                  SceneLoadResult& result)
{
    (void)path;
    (void)result;
    SoftBody* softBody = object.addComponent<SoftBody>();
    if (!softBody)
    {
        result.addError(path, "object already has a SoftBody component");
        return;
    }

    softBody->setTotalMass(readNumberOr(json, "totalMass", softBody->totalMass()));
    softBody->setStructuralCompliance(
        readNumberOr(json, "structuralCompliance", softBody->structuralCompliance()));
    softBody->setBendCompliance(readNumberOr(json, "bendCompliance", softBody->bendCompliance()));

    const auto bendTypeField = json.find("bendType");
    Physics::SoftBody::BendType bendType = softBody->bendType();
    if (bendTypeField != json.end() && bendTypeField->is_string() &&
        softBodyBendTypeFromName(bendTypeField->get<std::string>(), bendType))
        softBody->setBendType(bendType);

    softBody->setDamping(readNumberOr(json, "damping", softBody->damping()));
    softBody->setMaxLinearVelocity(
        readNumberOr(json, "maxLinearVelocity", softBody->maxLinearVelocity()));
    softBody->setCollisionMargin(readNumberOr(json, "collisionMargin", softBody->collisionMargin()));

    glm::vec3 gravity = softBody->gravity();
    const auto gravityField = json.find("gravity");
    if (gravityField != json.end() && readVec3(*gravityField, gravity))
        softBody->setGravity(gravity);

    softBody->setSubsteps(
        static_cast<u32>(glm::max(1.0f, readNumberOr(json, "substeps", (f32)softBody->substeps()))));
    softBody->setUseLongRangeAttachments(
        readBoolOr(json, "useLongRangeAttachments", softBody->useLongRangeAttachments()));
    softBody->setLraMultiplier(readNumberOr(json, "lraMultiplier", softBody->lraMultiplier()));

    glm::vec3 wind = softBody->wind();
    const auto windField = json.find("wind");
    if (windField != json.end() && readVec3(*windField, wind))
        softBody->setWind(wind);

    softBody->setCollideWithWorld(readBoolOr(json, "collideWithWorld", softBody->collideWithWorld()));
    softBody->setTwoWayCoupling(readBoolOr(json, "twoWayCoupling", softBody->twoWayCoupling()));
    softBody->setUseVolumeConstraint(
        readBoolOr(json, "useVolumeConstraint", softBody->useVolumeConstraint()));
    softBody->setVolumeCompliance(
        readNumberOr(json, "volumeCompliance", softBody->volumeCompliance()));
    softBody->setPressure(readNumberOr(json, "pressure", softBody->pressure()));

    const auto pinModeField = json.find("pinMode");
    SoftBody::PinMode pinMode = softBody->pinMode();
    if (pinModeField != json.end() && pinModeField->is_string() &&
        softBodyPinModeFromName(pinModeField->get<std::string>(), pinMode))
        softBody->setPinMode(pinMode);

    softBody->setPinEpsilon(readNumberOr(json, "pinEpsilon", softBody->pinEpsilon()));
    softBody->setHeightThreshold(readNumberOr(json, "heightThreshold", softBody->heightThreshold()));

    // Ids go in as ids: the object being read is not necessarily in a scene
    // yet (Play/Stop rebuilds objects before attaching them), and the
    // anchors resolve through the scene only when they are actually used.
    u64 anchorId = 0;
    const auto leftField = json.find("leftAnchor");
    if (leftField != json.end() && readNonNegativeInteger(*leftField, anchorId))
        softBody->setLeftAnchorId(anchorId);
    const auto rightField = json.find("rightAnchor");
    if (rightField != json.end() && readNonNegativeInteger(*rightField, anchorId))
        softBody->setRightAnchorId(anchorId);

    softBody->setSimulateInEditor(
        readBoolOr(json, "simulateInEditor", softBody->simulateInEditor()));

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        softBody->setActive(false);
}

// -------------------------------------------------------------- Vehicle

nlohmann::json writeVehicleWheel(const Vehicle::WheelSetup& wheel)
{
    nlohmann::json json;
    json["connectionLocal"] = writeVec3(wheel.connectionLocal);
    json["directionLocal"] = writeVec3(wheel.directionLocal);
    json["axleLocal"] = writeVec3(wheel.axleLocal);
    json["restLength"] = wheel.restLength;
    json["radius"] = wheel.radius;
    json["isFrontWheel"] = wheel.isFrontWheel;
    json["steers"] = wheel.steers;
    json["powered"] = wheel.powered;
    json["brakes"] = wheel.brakes;
    json["visualObjectId"] = wheel.visualObjectId;
    json["stiffness"] = wheel.stiffness;
    json["dampingCompression"] = wheel.dampingCompression;
    json["dampingRelaxation"] = wheel.dampingRelaxation;
    json["frictionSlip"] = wheel.frictionSlip;
    json["rollInfluence"] = wheel.rollInfluence;
    json["maxSuspensionTravelCm"] = wheel.maxSuspensionTravelCm;
    json["maxSuspensionForce"] = wheel.maxSuspensionForce;
    return json;
}

void readVehicleWheel(const nlohmann::json& json, Vehicle::WheelSetup& wheel)
{
    readVec3(json.value("connectionLocal", nlohmann::json::array()), wheel.connectionLocal);
    readVec3(json.value("directionLocal", nlohmann::json::array()), wheel.directionLocal);
    readVec3(json.value("axleLocal", nlohmann::json::array()), wheel.axleLocal);
    wheel.restLength = readNumberOr(json, "restLength", wheel.restLength);
    wheel.radius = readNumberOr(json, "radius", wheel.radius);
    wheel.isFrontWheel = readBoolOr(json, "isFrontWheel", wheel.isFrontWheel);
    wheel.steers = readBoolOr(json, "steers", wheel.steers);
    wheel.powered = readBoolOr(json, "powered", wheel.powered);
    wheel.brakes = readBoolOr(json, "brakes", wheel.brakes);
    const auto visualField = json.find("visualObjectId");
    if (visualField != json.end())
        readNonNegativeInteger(*visualField, wheel.visualObjectId);
    wheel.stiffness = readNumberOr(json, "stiffness", wheel.stiffness);
    wheel.dampingCompression = readNumberOr(json, "dampingCompression", wheel.dampingCompression);
    wheel.dampingRelaxation = readNumberOr(json, "dampingRelaxation", wheel.dampingRelaxation);
    wheel.frictionSlip = readNumberOr(json, "frictionSlip", wheel.frictionSlip);
    wheel.rollInfluence = readNumberOr(json, "rollInfluence", wheel.rollInfluence);
    wheel.maxSuspensionTravelCm =
        readNumberOr(json, "maxSuspensionTravelCm", wheel.maxSuspensionTravelCm);
    wheel.maxSuspensionForce = readNumberOr(json, "maxSuspensionForce", wheel.maxSuspensionForce);
}

nlohmann::json writeVehicle(Vehicle& vehicle)
{
    nlohmann::json json;
    json["type"] = "Vehicle";
    json["version"] = 1;
    json["active"] = vehicle.active();
    json["maxEngineForce"] = vehicle.maxEngineForce();
    json["maxBrakeForce"] = vehicle.maxBrakeForce();
    json["maxSteerAngle"] = vehicle.maxSteerAngle();
    json["maxSpeedKmh"] = vehicle.maxSpeedKmh();
    json["autoThrottle"] = vehicle.autoThrottle();

    nlohmann::json wheels = nlohmann::json::array();
    for (u32 i = 0; i < vehicle.wheelCount(); ++i)
        wheels.push_back(writeVehicleWheel(vehicle.wheelSetup(i)));
    json["wheels"] = wheels;
    return json;
}

void readVehicle(GameObject& object, const nlohmann::json& json, const std::string& path,
                 SceneLoadResult& result)
{
    Vehicle* vehicle = object.addComponent<Vehicle>();
    if (!vehicle)
    {
        result.addError(path, "object already has a Vehicle component");
        return;
    }

    vehicle->setMaxEngineForce(readNumberOr(json, "maxEngineForce", vehicle->maxEngineForce()));
    vehicle->setMaxBrakeForce(readNumberOr(json, "maxBrakeForce", vehicle->maxBrakeForce()));
    vehicle->setMaxSteerAngle(readNumberOr(json, "maxSteerAngle", vehicle->maxSteerAngle()));
    vehicle->setMaxSpeedKmh(readNumberOr(json, "maxSpeedKmh", 0.0f));
    vehicle->setAutoThrottle(readNumberOr(json, "autoThrottle", 0.0f));

    const auto wheelsField = json.find("wheels");
    if (wheelsField != json.end() && wheelsField->is_array())
    {
        for (const nlohmann::json& wheelJson : *wheelsField)
        {
            Vehicle::WheelSetup setup;
            readVehicleWheel(wheelJson, setup);
            vehicle->addWheel(setup);
        }
    }

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        vehicle->setActive(false);
}

// ---------------------------------------------------------- Motorcycle

nlohmann::json writeMotorcycleWheel(const Motorcycle::WheelSetup& wheel)
{
    nlohmann::json json;
    json["connectionLocal"] = writeVec3(wheel.connectionLocal);
    json["directionLocal"] = writeVec3(wheel.directionLocal);
    json["axleLocal"] = writeVec3(wheel.axleLocal);
    json["restLength"] = wheel.restLength;
    json["radius"] = wheel.radius;
    json["visualObjectId"] = wheel.visualObjectId;
    json["stiffness"] = wheel.stiffness;
    json["dampingCompression"] = wheel.dampingCompression;
    json["dampingRelaxation"] = wheel.dampingRelaxation;
    json["frictionSlip"] = wheel.frictionSlip;
    json["rollInfluence"] = wheel.rollInfluence;
    json["maxSuspensionTravelCm"] = wheel.maxSuspensionTravelCm;
    json["maxSuspensionForce"] = wheel.maxSuspensionForce;
    return json;
}

void readMotorcycleWheel(const nlohmann::json& json, Motorcycle::WheelSetup& wheel)
{
    readVec3(json.value("connectionLocal", nlohmann::json::array()), wheel.connectionLocal);
    readVec3(json.value("directionLocal", nlohmann::json::array()), wheel.directionLocal);
    readVec3(json.value("axleLocal", nlohmann::json::array()), wheel.axleLocal);
    wheel.restLength = readNumberOr(json, "restLength", wheel.restLength);
    wheel.radius = readNumberOr(json, "radius", wheel.radius);
    const auto visualField = json.find("visualObjectId");
    if (visualField != json.end())
        readNonNegativeInteger(*visualField, wheel.visualObjectId);
    wheel.stiffness = readNumberOr(json, "stiffness", wheel.stiffness);
    wheel.dampingCompression = readNumberOr(json, "dampingCompression", wheel.dampingCompression);
    wheel.dampingRelaxation = readNumberOr(json, "dampingRelaxation", wheel.dampingRelaxation);
    wheel.frictionSlip = readNumberOr(json, "frictionSlip", wheel.frictionSlip);
    wheel.rollInfluence = readNumberOr(json, "rollInfluence", wheel.rollInfluence);
    wheel.maxSuspensionTravelCm =
        readNumberOr(json, "maxSuspensionTravelCm", wheel.maxSuspensionTravelCm);
    wheel.maxSuspensionForce = readNumberOr(json, "maxSuspensionForce", wheel.maxSuspensionForce);
}

nlohmann::json writeMotorcycle(Motorcycle& motorcycle)
{
    nlohmann::json json;
    json["type"] = "Motorcycle";
    json["version"] = 1;
    json["active"] = motorcycle.active();
    json["maxEngineForce"] = motorcycle.maxEngineForce();
    json["maxBrakeForce"] = motorcycle.maxBrakeForce();
    json["maxSteerAngle"] = motorcycle.maxSteerAngle();
    json["maxSpeedKmh"] = motorcycle.maxSpeedKmh();
    json["autoThrottle"] = motorcycle.autoThrottle();
    json["casterAngle"] = motorcycle.casterAngle();
    json["maxLeanAngle"] = motorcycle.maxLeanAngle();
    json["leanSpringConstant"] = motorcycle.leanSpringConstant();
    json["leanSpringDamping"] = motorcycle.leanSpringDamping();
    json["leanSpringIntegrationCoefficient"] = motorcycle.leanSpringIntegrationCoefficient();
    json["leanSpringIntegrationCoefficientDecay"] =
        motorcycle.leanSpringIntegrationCoefficientDecay();
    json["leanSmoothingFactor"] = motorcycle.leanSmoothingFactor();
    json["leanControllerEnabled"] = motorcycle.leanControllerEnabled();
    json["frontWheel"] = writeMotorcycleWheel(motorcycle.frontWheel());
    json["rearWheel"] = writeMotorcycleWheel(motorcycle.rearWheel());
    return json;
}

void readMotorcycle(GameObject& object, const nlohmann::json& json, const std::string& path,
                    SceneLoadResult& result)
{
    Motorcycle* motorcycle = object.addComponent<Motorcycle>();
    if (!motorcycle)
    {
        result.addError(path, "object already has a Motorcycle component");
        return;
    }

    motorcycle->setMaxEngineForce(
        readNumberOr(json, "maxEngineForce", motorcycle->maxEngineForce()));
    motorcycle->setMaxBrakeForce(
        readNumberOr(json, "maxBrakeForce", motorcycle->maxBrakeForce()));
    motorcycle->setMaxSteerAngle(
        readNumberOr(json, "maxSteerAngle", motorcycle->maxSteerAngle()));
    motorcycle->setMaxSpeedKmh(readNumberOr(json, "maxSpeedKmh", 0.0f));
    motorcycle->setAutoThrottle(readNumberOr(json, "autoThrottle", 0.0f));
    motorcycle->setCasterAngle(readNumberOr(json, "casterAngle", motorcycle->casterAngle()));
    motorcycle->setMaxLeanAngle(readNumberOr(json, "maxLeanAngle", motorcycle->maxLeanAngle()));
    motorcycle->setLeanSpringConstant(
        readNumberOr(json, "leanSpringConstant", motorcycle->leanSpringConstant()));
    motorcycle->setLeanSpringDamping(
        readNumberOr(json, "leanSpringDamping", motorcycle->leanSpringDamping()));
    motorcycle->setLeanSpringIntegrationCoefficient(readNumberOr(
        json, "leanSpringIntegrationCoefficient", motorcycle->leanSpringIntegrationCoefficient()));
    motorcycle->setLeanSpringIntegrationCoefficientDecay(
        readNumberOr(json, "leanSpringIntegrationCoefficientDecay",
                    motorcycle->leanSpringIntegrationCoefficientDecay()));
    motorcycle->setLeanSmoothingFactor(
        readNumberOr(json, "leanSmoothingFactor", motorcycle->leanSmoothingFactor()));
    motorcycle->setLeanControllerEnabled(
        readBoolOr(json, "leanControllerEnabled", motorcycle->leanControllerEnabled()));

    const auto frontField = json.find("frontWheel");
    if (frontField != json.end())
    {
        Motorcycle::WheelSetup setup = motorcycle->frontWheel();
        readMotorcycleWheel(*frontField, setup);
        motorcycle->frontWheel() = setup;
    }
    const auto rearField = json.find("rearWheel");
    if (rearField != json.end())
    {
        Motorcycle::WheelSetup setup = motorcycle->rearWheel();
        readMotorcycleWheel(*rearField, setup);
        motorcycle->rearWheel() = setup;
    }
    motorcycle->markDirty();

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        motorcycle->setActive(false);
}

// -------------------------------------------------------------- SkidMarks

nlohmann::json writeSkidMarks(SkidMarks& skidMarks)
{
    nlohmann::json json;
    json["type"] = "SkidMarks";
    json["version"] = 1;
    json["active"] = skidMarks.active();
    json["width"] = skidMarks.width();
    json["slipThreshold"] = skidMarks.slipThreshold();
    json["lifetime"] = skidMarks.lifetime();
    json["maxPointsPerWheel"] = skidMarks.maxPointsPerWheel();
    json["groundOffset"] = skidMarks.groundOffset();
    json["color"] = skidMarks.color().value();
    json["opacity"] = skidMarks.opacity();
    json["minDistance"] = skidMarks.minDistance();

    nlohmann::json wheels = nlohmann::json::array();
    for (u32 i = 0; i < SkidMarks::MaxWheels; ++i)
        wheels.push_back(skidMarks.wheelEnabled(i));
    json["wheelEnabled"] = wheels;
    return json;
}

void readSkidMarks(GameObject& object, const nlohmann::json& json, const std::string& path,
                   SceneLoadResult& result)
{
    SkidMarks* skidMarks = object.addComponent<SkidMarks>();
    if (!skidMarks)
    {
        result.addError(path, "object already has a SkidMarks component");
        return;
    }

    skidMarks->setWidth(readNumberOr(json, "width", skidMarks->width()));
    skidMarks->setSlipThreshold(readNumberOr(json, "slipThreshold", skidMarks->slipThreshold()));
    skidMarks->setLifetime(readNumberOr(json, "lifetime", skidMarks->lifetime()));
    const auto maxPointsField = json.find("maxPointsPerWheel");
    if (maxPointsField != json.end() && maxPointsField->is_number_unsigned())
        skidMarks->setMaxPointsPerWheel(maxPointsField->get<u32>());
    skidMarks->setGroundOffset(readNumberOr(json, "groundOffset", skidMarks->groundOffset()));
    const auto colorField = json.find("color");
    if (colorField != json.end() && colorField->is_number_unsigned())
        skidMarks->setColor(Color(colorField->get<u32>()));
    skidMarks->setOpacity(readNumberOr(json, "opacity", skidMarks->opacity()));
    skidMarks->setMinDistance(readNumberOr(json, "minDistance", skidMarks->minDistance()));

    const auto wheelsField = json.find("wheelEnabled");
    if (wheelsField != json.end() && wheelsField->is_array())
    {
        u32 index = 0;
        for (const nlohmann::json& enabledJson : *wheelsField)
        {
            if (index >= SkidMarks::MaxWheels)
                break;
            if (enabledJson.is_boolean())
                skidMarks->setWheelEnabled(index, enabledJson.get<bool>());
            ++index;
        }
    }

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        skidMarks->setActive(false);
}

// -------------------------------------------------------------- MorphRenderer

// No keyframe data is written here: MorphRenderer has no file source yet
// (the MD2/MD3 loaders and the RVAN link are a later step -
// MORPH_ANIMATION_PLAN.md 5). What already exists - clips authored through
// script or the inspector, and which one was playing - round-trips today;
// once a loader fills setKeyframes() from a file, this gains the field that
// names it, the same way SkeletonLink was added to MeshRenderer's own save
// only once RadionSkeletonIO existed to read it back.
nlohmann::json writeMorphRenderer(MorphRenderer& renderer)
{
    nlohmann::json json;
    json["type"] = "MorphRenderer";
    json["version"] = 1;
    json["active"] = renderer.active();
    json["animationEnabled"] = renderer.animationEnabled();

    nlohmann::json clipArray = nlohmann::json::array();
    for (const auto& [name, clip] : renderer.animator().clips())
    {
        nlohmann::json clipJson;
        clipJson["name"] = clip.name;
        clipJson["first"] = clip.first;
        clipJson["last"] = clip.last;
        clipJson["fps"] = clip.fps;
        clipJson["loop"] = clip.loop;
        clipArray.push_back(std::move(clipJson));
    }
    json["clips"] = std::move(clipArray);

    if (!renderer.animator().currentClip().empty())
    {
        json["currentClip"] = renderer.animator().currentClip();
        json["time"] = renderer.animator().time();
    }
    return json;
}

void readMorphRenderer(GameObject& object, const nlohmann::json& json, const std::string& path,
                       SceneLoadResult& result)
{
    (void)path;
    (void)result;
    MorphRenderer* renderer = object.addComponent<MorphRenderer>();
    if (!renderer)
    {
        result.addError(path, "object already has a MorphRenderer component");
        return;
    }

    renderer->setAnimationEnabled(readBoolOr(json, "animationEnabled", renderer->animationEnabled()));

    const auto clipsField = json.find("clips");
    if (clipsField != json.end() && clipsField->is_array())
    {
        for (const auto& clipJson : *clipsField)
        {
            if (!clipJson.is_object())
                continue;
            const auto nameField = clipJson.find("name");
            if (nameField == clipJson.end() || !nameField->is_string())
                continue;
            const s32 first = static_cast<s32>(readNumberOr(clipJson, "first", 0.0f));
            const s32 last = static_cast<s32>(readNumberOr(clipJson, "last", 0.0f));
            const f32 fps = readNumberOr(clipJson, "fps", 10.0f);
            const bool loop = readBoolOr(clipJson, "loop", true);
            renderer->animator().addClip(nameField->get<std::string>(), first, last, fps, loop);
        }
    }

    const auto currentClipField = json.find("currentClip");
    if (currentClipField != json.end() && currentClipField->is_string())
    {
        renderer->play(currentClipField->get<std::string>(), 0.0f);
        renderer->seek(readNumberOr(json, "time", 0.0f));
    }

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        renderer->setActive(false);
}

// -------------------------------------------------------------- TagAttachment

struct PendingTagAttachment
{
    TagAttachment* attachment = nullptr;
    u64 targetId = 0;
    std::string tagName;
    std::string path;
};

nlohmann::json writeTagAttachment(TagAttachment& attachment)
{
    nlohmann::json json;
    json["type"] = "TagAttachment";
    json["version"] = 1;
    json["active"] = attachment.active();

    MorphRenderer* renderer = attachment.renderer();
    GameObject* rendererOwner = renderer ? renderer->owner() : nullptr;
    if (rendererOwner && !attachment.tagName().empty())
    {
        json["target"] = rendererOwner->id();
        json["tag"] = attachment.tagName();
    }
    else
    {
        json["target"] = nullptr;
        json["tag"] = "";
    }
    return json;
}

// Only creates the component and records what it should end up bound to -
// the bind() call itself waits for resolveTagAttachments(), run once every
// object's every component has been read, the same reasoning as
// readBoneAttachment(): the target's MorphRenderer may not exist yet.
void readTagAttachment(GameObject& object, const nlohmann::json& json, const std::string& path,
                       std::vector<PendingTagAttachment>& pending, SceneLoadResult& result)
{
    TagAttachment* attachment = object.addComponent<TagAttachment>();
    if (!attachment)
    {
        result.addError(path, "object already has a TagAttachment component");
        return;
    }

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        attachment->setActive(false);

    const auto targetField = json.find("target");
    if (targetField == json.end() || targetField->is_null())
        return; // valid: unbound

    u64 targetId = 0;
    if (!readNonNegativeInteger(*targetField, targetId) || targetId == 0)
    {
        result.addWarning(path + ".target", "not a valid id, ignored");
        return;
    }
    const auto tagField = json.find("tag");
    if (tagField == json.end() || !tagField->is_string() || tagField->get<std::string>().empty())
    {
        result.addWarning(path + ".tag", "missing tag name, attachment left unbound");
        return;
    }
    pending.push_back({attachment, targetId, tagField->get<std::string>(), path});
}

void resolveTagAttachments(Scene& out, const std::vector<PendingTagAttachment>& pending,
                           SceneLoadResult& result)
{
    for (const PendingTagAttachment& entry : pending)
    {
        TagAttachment* attachment = entry.attachment;
        if (!attachment)
            continue; // created moments ago by readTagAttachment(); should always exist

        GameObject* target = out.findGameObject(entry.targetId);
        MorphRenderer* renderer = target ? target->getComponent<MorphRenderer>() : nullptr;
        if (!renderer)
        {
            result.addWarning(entry.path, "target object " + std::to_string(entry.targetId) +
                                              " has no MorphRenderer component");
            continue;
        }
        if (!attachment->bind(renderer, entry.tagName))
            result.addWarning(entry.path,
                              "tag '" + entry.tagName + "' not found on target's MorphRenderer");
    }
}

// -------------------------------------------------------------- Fracture

// Shards are derived, not authored: bake() rebuilds the exact same cells
// from cellCount()/seed() alone, and the GameObjects break()/breakAt() spawn
// are ordinary objects that serialize themselves through the normal object
// array. Nothing here writes mBroken either - a saved scene always reopens
// with its source object intact, which is the one state a reload can put it
// back into on its own; whatever shard objects existed at save time are
// still in the file as their own entries and come back exactly as they were.
nlohmann::json writeFracture(Fracture& fracture)
{
    nlohmann::json json;
    json["type"] = "Fracture";
    json["version"] = 1;
    json["active"] = fracture.active();
    json["cellCount"] = fracture.cellCount();
    json["seed"] = fracture.seed();
    json["totalMass"] = fracture.totalMass();
    json["impactImpulse"] = fracture.impactImpulse();
    json["shardLifetime"] = fracture.shardLifetime();
    json["shardsCollideEachOther"] = fracture.shardsCollideEachOther();
    json["bakeOnFirstBreak"] = fracture.bakeOnFirstBreak();
    return json;
}

void readFracture(GameObject& object, const nlohmann::json& json, const std::string& path,
                  SceneLoadResult& result)
{
    Fracture* fracture = object.addComponent<Fracture>();
    if (!fracture)
    {
        result.addError(path, "object already has a Fracture component");
        return;
    }

    fracture->setCellCount(
        static_cast<u32>(glm::max(2.0f, readNumberOr(json, "cellCount", (f32)fracture->cellCount()))));
    fracture->setSeed(static_cast<u32>(readNumberOr(json, "seed", (f32)fracture->seed())));
    fracture->setTotalMass(readNumberOr(json, "totalMass", fracture->totalMass()));
    fracture->setImpactImpulse(readNumberOr(json, "impactImpulse", fracture->impactImpulse()));
    fracture->setShardLifetime(readNumberOr(json, "shardLifetime", fracture->shardLifetime()));
    fracture->setShardsCollideEachOther(
        readBoolOr(json, "shardsCollideEachOther", fracture->shardsCollideEachOther()));
    fracture->setBakeOnFirstBreak(readBoolOr(json, "bakeOnFirstBreak", fracture->bakeOnFirstBreak()));

    const auto activeField = json.find("active");
    if (activeField != json.end() && activeField->is_boolean() && !activeField->get<bool>())
        fracture->setActive(false);
}

// -------------------------------------------------------------- dispatch

// Bundles what a handful of component readers need beyond their own
// GameObject& and json - resolving a cross-object reference (Orbit/Maya's
// target, RibbonTrail's base/tip) needs `out` to look objects up in;
// BoneAttachment defers its bind() until every object's components exist
// (see resolveBoneAttachments()). A struct instead of more parameters
// growing on every read function down the chain as more components need
// cross-cutting state.
struct ComponentReadContext
{
    Scene& out;
    std::vector<PendingBoneAttachment>& pendingBoneAttachments;
    std::vector<PendingTagAttachment>& pendingTagAttachments;
};

// Fails to compile when a ComponentType is added or removed, which is the
// only moment anyone can be told that this function needs a matching writer.
// Nothing else catches it: writeComponents() asks for the types it knows and
// therefore cannot notice the one it was never taught, so a new component
// would save as nothing at all and the scene would come back missing it,
// silently. On a break: add the writer and its reader, or list the type in
// the "Not written" note at the bottom of writeComponents() with the reason,
// then update this count.
static_assert(static_cast<u8>(ComponentType::Count) == 61,
              "ComponentType changed - teach writeComponents()/readComponent() about it (or "
              "record why it is deliberately not serialized) before updating this count");

template <class T, class Writer>
void appendComponents(GameObject& object, nlohmann::json& array, Writer&& write)
{
    object.forEachComponent<T>([&](T& component)
    {
        nlohmann::json json = write(component);
        json["componentId"] = component.id();
        array.push_back(std::move(json));
    });
}

nlohmann::json writeComponents(GameObject& object)
{
    nlohmann::json array = nlohmann::json::array();
    // A switch over ComponentType would have to skip every type Grupo C
    // still owns no writer for; checking each covered type directly is
    // simpler while the list is this short. Revisit as a real dispatch table
    // once more component types are covered (see PLANO_SERIALIZACAO_CENA.md).
    appendComponents<Camera>(object, array, writeCamera);
    appendComponents<Light>(object, array, writeLight);
    // A MeshRenderer that another component generated and owns is derived
    // data, not authored data: its mesh is built in code and has no recipe to
    // write, so trying produced an "anonymous mesh, not saved" error on every
    // single save. The owning component writes its own settings and rebuilds
    // the renderer on load, which is where that mesh actually comes back from.
    object.forEachComponent<MeshRenderer>([&](MeshRenderer& renderer)
    {
        if (!renderer.generated())
        {
            nlohmann::json json = writeMeshRenderer(renderer);
            json["componentId"] = renderer.id();
            array.push_back(std::move(json));
        }
    });
    appendComponents<CharacterController>(object, array, writeCharacterController);
    appendComponents<FreeFly>(object, array,
                              [](FreeFly& component) { return writeFreeLookController("FreeFly", component); });
    appendComponents<FPS>(object, array,
                          [](FPS& component) { return writeFreeLookController("FPS", component); });
    appendComponents<Orbit>(object, array, writeOrbit);
    appendComponents<Maya>(object, array, writeMaya);
    appendComponents<ThirdPerson>(object, array, writeThirdPerson);
    appendComponents<RibbonTrail>(object, array, writeRibbonTrail);
    appendComponents<Billboard>(object, array, writeBillboard);
    appendComponents<Text3D>(object, array, writeText3D);
    appendComponents<SelfDestroy>(object, array, writeSelfDestroy);
    appendComponents<AudioPlayer>(object, array, writeAudioPlayer);
    appendComponents<UiPanel>(object, array, writeUiPanel);
    appendComponents<UiLabel>(object, array, writeUiLabel);
    appendComponents<UiButton>(object, array, writeUiButton);
    appendComponents<UiCheckBox>(object, array, writeUiCheckBox);
    appendComponents<UiSlider>(object, array, writeUiSlider);
    appendComponents<Collider>(object, array, writeCollider);
    appendComponents<BoxCollider>(object, array, writeBoxCollider);
    appendComponents<SphereCollider>(object, array, writeSphereCollider);
    appendComponents<CapsuleCollider>(object, array, writeCapsuleCollider);
    appendComponents<PlaneCollider>(object, array, writePlaneCollider);
    appendComponents<MeshCollider>(object, array, writeMeshCollider);
    // An implicit RigidBody Scene created under a lone collider is derived
    // state, not authored data - it would recreate itself from those same
    // colliders on load, the same reasoning writeComponents() already uses
    // to skip a MeshRenderer a component generated for itself.
    object.forEachComponent<Physics::RigidBody>([&](Physics::RigidBody& body)
    {
        if (!body.isImplicit())
        {
            nlohmann::json json = writeRigidBody(body);
            json["componentId"] = body.id();
            array.push_back(std::move(json));
        }
    });
    appendComponents<Physics::Joint>(object, array, writeJoint);
    appendComponents<Waypoints>(object, array, writeWaypoints);
    appendComponents<NavMeshSurface>(object, array, writeNavMeshSurface);
    appendComponents<ParticleEffect>(object, array, writeParticleEffect);
    appendComponents<ParticleEmitter>(object, array, writeParticleEmitter);
    appendComponents<Animator>(object, array, writeAnimator);
    appendComponents<BoneAttachment>(object, array, writeBoneAttachment);
    appendComponents<ReflectionProbe>(object, array, writeReflectionProbe);
    const auto writeMarker = [](const char* type, const Component& component)
    {
        return nlohmann::json{{"type", type}, {"version", 1}, {"active", component.active()}};
    };
    // These components currently expose creation but no authoring controls
    // in the editor. Persisting the component and active state still matters:
    // an object created from Hierarchy must not reopen as an empty node.
    appendComponents<Terrain>(object, array, writeTerrain);
    appendComponents<TiledTerrain>(object, array, writeTiledTerrain);
    appendComponents<Landscape>(object, array,
                                [&writeMarker](Landscape& component) { return writeMarker("Landscape", component); });
    appendComponents<UiCanvas>(object, array,
                               [&writeMarker](UiCanvas& component) { return writeMarker("UiCanvas", component); });
    appendComponents<Road>(object, array, writeRoad);
    appendComponents<Grass>(object, array, writeGrass);
    appendComponents<Hair>(object, array, writeHair);
    appendComponents<Forest>(object, array, writeForest);
    appendComponents<Ocean>(object, array, writeOcean);
    appendComponents<Water>(object, array, writeWater);
    appendComponents<Mirror>(object, array, writeMirror);
    appendComponents<VoxelWorldComponent>(object, array, writeVoxelWorld);
    appendComponents<ZenBehaviour>(object, array, writeZenBehaviour);
    appendComponents<Agent>(object, array, writeAgent);
    appendComponents<Obstacle>(object, array, writeObstacle);
    appendComponents<Ragdoll>(object, array, writeRagdoll);
    appendComponents<SoftBody>(object, array, writeSoftBody);
    appendComponents<Vehicle>(object, array, writeVehicle);
    appendComponents<Motorcycle>(object, array, writeMotorcycle);
    appendComponents<SkidMarks>(object, array, writeSkidMarks);
    appendComponents<Fracture>(object, array, writeFracture);
    appendComponents<MorphRenderer>(object, array, writeMorphRenderer);
    appendComponents<TagAttachment>(object, array, writeTagAttachment);
    // Not written: ActionRunner (no getters over its command queue - cannot
    // be read back at all, see PLANO_SERIALIZACAO_CENA.md) and a C++
    // ScriptComponent subclass other than ZenBehaviour (user extension slot,
    // no fixed shape to write).
    return array;
}

void readComponent(GameObject& object, const nlohmann::json& json, const std::string& path,
                   ComponentReadContext& context, SceneLoadResult& result)
{
    if (!json.is_object())
    {
        result.addError(path, "expected an object");
        return;
    }
    const auto typeField = json.find("type");
    if (typeField == json.end() || !typeField->is_string())
    {
        result.addError(path + ".type", "missing or not a string");
        return;
    }
    const std::string type = typeField->get<std::string>();
    const auto componentId = json.find("componentId");
    if (componentId != json.end())
    {
        u64 value = 0;
        if (!readNonNegativeInteger(*componentId, value) || value == 0 ||
            value > std::numeric_limits<u32>::max())
            result.addWarning(path + ".componentId", "invalid component ID ignored");
        else
            object.reserveNextComponentId(static_cast<u32>(value));
    }
    const auto readMarker = [&](auto* marker)
    {
        using ComponentType = std::remove_pointer_t<decltype(marker)>;
        ComponentType* component = object.addComponent<ComponentType>();
        if (!component)
        {
            result.addError(path, "object already has a " + type + " component");
            return;
        }
        const auto active = json.find("active");
        if (active != json.end() && active->is_boolean())
            component->setActive(active->get<bool>());
    };
    if (type == "Camera")
        readCamera(object, json, path, result);
    else if (type == "Light")
        readLight(object, json, path, result);
    else if (type == "MeshRenderer")
        readMeshRenderer(object, json, path, result,
                         context.out.runningInEditor() || context.out.asyncMeshLoad());
    else if (type == "ReflectionProbe")
        readReflectionProbe(object, json, path, result);
    else if (type == "Terrain")
        readTerrain(object, json, path, result);
    else if (type == "TiledTerrain")
        readTiledTerrain(object, json, path, result);
    else if (type == "Landscape")
        readMarker(static_cast<Landscape*>(nullptr));
    else if (type == "Road")
        readRoad(object, json, path, context.out, result);
    else if (type == "Grass")
        readGrass(object, json, path, result);
    else if (type == "Hair")
        readHair(object, json, path, result);
    else if (type == "Forest")
        readForest(object, json, path, result);
    else if (type == "Ocean")
        readOcean(object, json, path, result);
    else if (type == "Water")
        readWater(object, json, path, result);
    else if (type == "Mirror")
        readMirror(object, json, path, result);
    else if (type == "VoxelWorld")
        readVoxelWorld(object, json, path, result);
    else if (type == "CharacterController")
        readCharacterController(object, json, path, result);
    else if (type == "FreeFly")
        readFreeLookController<FreeFly>(object, json, path, result);
    else if (type == "FPS")
        readFreeLookController<FPS>(object, json, path, result);
    else if (type == "Orbit")
        readOrbit(object, json, path, context.out, result);
    else if (type == "Maya")
        readMaya(object, json, path, context.out, result);
    else if (type == "ThirdPerson")
        readThirdPerson(object, json, path, context.out, result);
    else if (type == "RibbonTrail")
        readRibbonTrail(object, json, path, context.out, result);
    else if (type == "Billboard")
        readBillboard(object, json, path, result);
    else if (type == "Text3D")
        readText3D(object, json, path, result);
    else if (type == "SelfDestroy")
        readSelfDestroy(object, json, path, result);
    else if (type == "AudioPlayer")
        readAudioPlayer(object, json, path, result);
    else if (type == "UiCanvas")
        readMarker(static_cast<UiCanvas*>(nullptr));
    else if (type == "UiPanel")
        readUiPanel(object, json, path, result);
    else if (type == "UiLabel")
        readUiLabel(object, json, path, result);
    else if (type == "UiButton")
        readUiButton(object, json, path, result);
    else if (type == "UiCheckBox")
        readUiCheckBox(object, json, path, result);
    else if (type == "UiSlider")
        readUiSlider(object, json, path, result);
    else if (type == "Collider")
        readCollider(object, json, path, result);
    else if (type == "BoxCollider")
        readBoxCollider(object, json, path, result);
    else if (type == "SphereCollider")
        readSphereCollider(object, json, path, result);
    else if (type == "CapsuleCollider")
        readCapsuleCollider(object, json, path, result);
    else if (type == "PlaneCollider")
        readPlaneCollider(object, json, path, result);
    else if (type == "MeshCollider")
        readMeshCollider(object, json, path, result);
    else if (type == "RigidBody")
        readRigidBody(object, json, path, result);
    else if (type == "Joint")
        readJoint(object, json, path, context.out, result);
    else if (type == "ZenBehaviour")
        readZenBehaviour(object, json, path, result);
    else if (type == "Waypoints")
        readWaypoints(object, json, path, result);
    else if (type == "NavMeshSurface")
        readNavMeshSurface(object, json, path, result);
    else if (type == "Agent")
        readAgent(object, json, path, result);
    else if (type == "Obstacle")
        readObstacle(object, json, path, result);
    else if (type == "Ragdoll")
        readRagdoll(object, json, path, result);
    else if (type == "SoftBody")
        readSoftBody(object, json, path, result);
    else if (type == "Vehicle")
        readVehicle(object, json, path, result);
    else if (type == "Motorcycle")
        readMotorcycle(object, json, path, result);
    else if (type == "SkidMarks")
        readSkidMarks(object, json, path, result);
    else if (type == "Fracture")
        readFracture(object, json, path, result);
    else if (type == "ParticleEffect")
        readParticleEffect(object, json, path, result);
    else if (type == "ParticleEmitter")
        readParticleEmitter(object, json, path, result);
    else if (type == "Animator")
        readAnimator(object, json, path, result);
    else if (type == "BoneAttachment")
        readBoneAttachment(object, json, path, context.pendingBoneAttachments, result);
    else if (type == "MorphRenderer")
        readMorphRenderer(object, json, path, result);
    else if (type == "TagAttachment")
        readTagAttachment(object, json, path, context.pendingTagAttachments, result);
    else if (type == "ActionRunner")
        result.addWarning(path + ".type",
                          "ActionRunner is not serializable yet (no read-back API), ignored");
    else
        result.addWarning(path + ".type", "unknown component type '" + type + "', ignored");
    object.clearReservedComponentId();
}

// One GameObject entry read out of the "objects" array, before any Scene
// call is made. Parsing and hierarchy validation happen entirely over this
// - not over GameObject/Scene - so a malformed file never has a chance to
// mutate `out` (see SceneSerializer.h's transactional contract).
struct ParsedObject
{
    u64 id = 0; // 0 means the id field itself failed to parse
    bool hasParent = false;
    u64 parentId = 0;
    std::string name;
    std::string tag;
    std::string prefabSource;
    bool active = true;
    bool visible = true;
    bool isStatic = false;
    glm::vec3 position{0.0f};
    glm::quat rotation{1.0f, 0.0f, 0.0f, 0.0f};
    glm::vec3 scale{1.0f};
};

void parseObjects(const nlohmann::json& objectsJson, std::vector<ParsedObject>& parsed,
                  SceneLoadResult& result)
{
    parsed.reserve(objectsJson.size());
    for (usize i = 0; i < objectsJson.size(); ++i)
    {
        const std::string base = indexPath(i);
        const nlohmann::json& entry = objectsJson[i];
        if (!entry.is_object())
        {
            result.addError(base, "expected an object");
            parsed.emplace_back();
            continue;
        }

        ParsedObject object;

        const auto idField = entry.find("id");
        u64 idValue = 0;
        if (idField == entry.end() || !readNonNegativeInteger(*idField, idValue) || idValue == 0)
            result.addError(base + ".id", "missing or invalid (must be a positive integer)");
        else
            object.id = idValue;

        const auto parentField = entry.find("parent");
        u64 parentValue = 0;
        if (parentField == entry.end())
        {
            result.addError(base + ".parent", "missing field");
        }
        else if (parentField->is_null())
        {
            object.hasParent = false;
        }
        else if (readNonNegativeInteger(*parentField, parentValue) && parentValue != 0)
        {
            object.hasParent = true;
            object.parentId = parentValue;
        }
        else
        {
            result.addError(base + ".parent", "must be null or a positive integer id");
        }

        if (object.id != 0 && object.hasParent && object.parentId == object.id)
            result.addError(base + ".parent", "an object cannot be its own parent");

        const auto nameField = entry.find("name");
        if (nameField != entry.end() && nameField->is_string())
            object.name = nameField->get<std::string>();
        else
            result.addWarning(base + ".name", "missing or not a string, defaulting to empty");

        const auto tagField = entry.find("tag");
        if (tagField != entry.end() && tagField->is_string())
            object.tag = tagField->get<std::string>();

        // Absent on every scene written before prefab links existed, and on
        // every object that is not an instance root - not a diagnostic, just
        // an ordinary object.
        const auto prefabField = entry.find("prefab");
        if (prefabField != entry.end() && prefabField->is_string())
            object.prefabSource = prefabField->get<std::string>();

        const auto flagsField = entry.find("flags");
        if (flagsField != entry.end() && flagsField->is_object())
        {
            const auto activeField = flagsField->find("active");
            if (activeField != flagsField->end() && activeField->is_boolean())
                object.active = activeField->get<bool>();
            const auto visibleField = flagsField->find("visible");
            if (visibleField != flagsField->end() && visibleField->is_boolean())
                object.visible = visibleField->get<bool>();
            const auto staticField = flagsField->find("static");
            if (staticField != flagsField->end() && staticField->is_boolean())
                object.isStatic = staticField->get<bool>();
        }
        else
        {
            result.addWarning(base + ".flags", "missing, defaulting to active/visible/non-static");
        }

        const auto transformField = entry.find("transform");
        if (transformField == entry.end() || !transformField->is_object())
        {
            result.addError(base + ".transform", "missing transform block");
        }
        else
        {
            const auto positionField = transformField->find("position");
            if (positionField == transformField->end() ||
                !readVec3(*positionField, object.position))
                result.addError(base + ".transform.position",
                                "expected [x, y, z] of finite numbers");

            const auto rotationField = transformField->find("rotation");
            if (rotationField == transformField->end() ||
                !readQuat(*rotationField, object.rotation))
                result.addError(base + ".transform.rotation",
                                "expected [x, y, z, w], a non-degenerate quaternion");

            const auto scaleField = transformField->find("scale");
            if (scaleField == transformField->end() || !readVec3(*scaleField, object.scale) ||
                glm::abs(object.scale.x) < kMinScaleComponent ||
                glm::abs(object.scale.y) < kMinScaleComponent ||
                glm::abs(object.scale.z) < kMinScaleComponent)
                result.addError(base + ".transform.scale",
                                "expected [x, y, z] of finite, non-zero numbers");
        }

        // Components are Fase 2's dispatch, not read here - the field is
        // reserved by the format but simply skipped for now.

        parsed.push_back(object);
    }
}

// Validates the id/parent graph and returns a creation order where every
// parent lands before its children - Scene::createGameObject() needs the
// parent GameObject* to already exist. Repeated array sweeps (Kahn's
// algorithm) rather than an adjacency list: scenes here are hundreds to
// thousands of objects, not the size where the O(depth) extra sweeps show up.
bool buildCreationOrder(const std::vector<ParsedObject>& parsed, std::vector<usize>& order,
                        SceneLoadResult& result)
{
    HashMap<u64, usize> idToIndex;
    for (usize i = 0; i < parsed.size(); ++i)
    {
        if (parsed[i].id == 0)
            continue; // already an error from parseObjects
        const auto existing = idToIndex.find(parsed[i].id);
        if (existing != idToIndex.end())
        {
            result.addError(indexPath(i) + ".id", "duplicate id " + std::to_string(parsed[i].id) +
                                                      ", first used by " +
                                                      indexPath(existing->second));
            continue;
        }
        idToIndex[parsed[i].id] = i;
    }

    for (usize i = 0; i < parsed.size(); ++i)
    {
        const ParsedObject& object = parsed[i];
        if (object.id == 0 || !object.hasParent || object.parentId == object.id)
            continue; // self-parent already reported by parseObjects
        if (idToIndex.find(object.parentId) == idToIndex.end())
            result.addError(indexPath(i) + ".parent",
                            "parent id " + std::to_string(object.parentId) + " does not exist");
    }

    if (!result.success())
        return false;

    std::vector<bool> placed(parsed.size(), false);
    order.clear();
    order.reserve(parsed.size());
    usize remaining = parsed.size();
    while (remaining > 0)
    {
        usize placedThisSweep = 0;
        for (usize i = 0; i < parsed.size(); ++i)
        {
            if (placed[i])
                continue;
            const ParsedObject& object = parsed[i];
            const bool ready = !object.hasParent || placed[idToIndex[object.parentId]];
            if (!ready)
                continue;
            placed[i] = true;
            order.push_back(i);
            ++placedThisSweep;
            --remaining;
        }
        if (placedThisSweep == 0)
        {
            // Every still-unplaced object's parent chain loops back on
            // itself - direct self-parent is caught above, this is the
            // longer A -> B -> A case.
            for (usize i = 0; i < parsed.size(); ++i)
                if (!placed[i])
                    result.addError(indexPath(i) + ".parent", "parent cycle");
            return false;
        }
    }
    return true;
}

bool createObjects(Scene& out, const std::vector<ParsedObject>& parsed,
                   const std::vector<usize>& order, SceneLoadResult& result)
{
    HashMap<u64, GameObject*> idToObject;
    for (usize index : order)
    {
        const ParsedObject& object = parsed[index];
        GameObject* parent = object.hasParent ? idToObject[object.parentId] : nullptr;
        GameObject* created = out.createGameObject(object.id, object.name, parent);
        if (!created)
        {
            result.addError(indexPath(index) + ".id",
                            "Scene refused id " + std::to_string(object.id));
            return false;
        }
        created->setTag(object.tag);
        created->setPrefabSource(object.prefabSource);
        created->setActive(object.active);
        created->setVisible(object.visible);
        created->setStatic(object.isStatic);
        created->setPosition(object.position);
        created->setRotation(object.rotation);
        created->setScale(object.scale);
        idToObject[object.id] = created;
    }
    return true;
}

// Every object from createObjects() already exists (this only runs once that
// pass succeeded in full), so components attach straight onto them - no id
// resolution needed here, `objectsJson` and `parsed` still line up 1:1 by
// array index the way parseObjects() built them.
void readComponentsPass(Scene& out, const nlohmann::json& objectsJson,
                        const std::vector<ParsedObject>& parsed, ComponentReadContext& context,
                        SceneLoadResult& result)
{
    for (usize i = 0; i < parsed.size(); ++i)
    {
        if (parsed[i].id == 0)
            continue; // never created - already an error from parseObjects
        GameObject* object = out.findGameObject(parsed[i].id);
        if (!object)
            continue;
        const auto componentsField = objectsJson[i].find("components");
        if (componentsField == objectsJson[i].end())
            continue;
        if (!componentsField->is_array())
        {
            result.addError(indexPath(i) + ".components", "must be an array");
            continue;
        }
        for (usize c = 0; c < componentsField->size(); ++c)
            readComponent(*object, (*componentsField)[c],
                          indexPath(i) + ".components[" + std::to_string(c) + "]", context, result);
    }
}

void collectPreOrder(GameObject& node, std::vector<GameObject*>& out)
{
    for (usize i = 0; i < node.childCount(); ++i)
    {
        GameObject* child = node.child(i);
        out.push_back(child);
        collectPreOrder(*child, out);
    }
}

nlohmann::json writeObject(GameObject& object, GameObject& root)
{
    nlohmann::json json;
    json["id"] = object.id();
    json["parent"] =
        object.parent() == &root ? nlohmann::json(nullptr) : nlohmann::json(object.parent()->id());
    json["name"] = object.name();
    json["tag"] = object.tag();
    // Only instance roots carry it, so writing it unconditionally would put
    // an empty string on every object in the file for nothing.
    if (object.isPrefabInstance())
        json["prefab"] = object.prefabSource();

    nlohmann::json flags;
    flags["active"] = object.active();
    flags["visible"] = object.visible();
    flags["static"] = object.isStatic();
    json["flags"] = flags;

    nlohmann::json transform;
    const glm::vec3& position = object.position();
    const glm::quat& rotation = object.rotation();
    const glm::vec3& scale = object.scale();
    transform["position"] = {position.x, position.y, position.z};
    // [x, y, z, w] on disk - see readQuat() for the constructor-order note.
    transform["rotation"] = {rotation.x, rotation.y, rotation.z, rotation.w};
    transform["scale"] = {scale.x, scale.y, scale.z};
    json["transform"] = transform;

    json["components"] = writeComponents(object);

    return json;
}

// --------------------------------------------------------- render settings

nlohmann::json writeCascadeShadowSettings(const CascadeShadowSettings& settings)
{
    nlohmann::json json;
    json["count"] = settings.count;
    json["resolution"] = settings.resolution;
    json["distance"] = settings.distance;
    json["quality"] = settings.quality;
    json["splitOffsets"] = {settings.splitOffset[0], settings.splitOffset[1],
                            settings.splitOffset[2]};
    json["bias"] = settings.bias;
    json["normalBias"] = settings.normalBias;
    json["pancakeSize"] = settings.pancakeSize;
    json["blur"] = settings.blur;
    json["fadeStart"] = settings.fadeStart;
    json["opacity"] = settings.opacity;
    json["angularDiameter"] = settings.angularDiameter;
    json["blend"] = settings.blend;
    json["enabled"] = settings.enabled;
    return json;
}

void readCascadeShadowSettings(const nlohmann::json& json, CascadeShadowSettings& out)
{
    out.count = json.value("count", out.count);
    out.resolution = json.value("resolution", out.resolution);
    out.distance = json.value("distance", out.distance);
    out.quality = json.value("quality", out.quality);
    const auto splitField = json.find("splitOffsets");
    if (splitField != json.end() && splitField->is_array() && splitField->size() == 3)
        for (usize i = 0; i < 3; ++i)
            if ((*splitField)[i].is_number())
                out.splitOffset[i] = (*splitField)[i].get<f32>();
    out.bias = json.value("bias", out.bias);
    out.normalBias = json.value("normalBias", out.normalBias);
    out.pancakeSize = json.value("pancakeSize", out.pancakeSize);
    out.blur = json.value("blur", out.blur);
    out.fadeStart = json.value("fadeStart", out.fadeStart);
    out.opacity = json.value("opacity", out.opacity);
    out.angularDiameter = json.value("angularDiameter", out.angularDiameter);
    out.blend = json.value("blend", out.blend);
    out.enabled = json.value("enabled", out.enabled);
}

nlohmann::json writeShadowAtlasSettings(const ShadowAtlasSettings& settings)
{
    nlohmann::json json;
    json["size"] = settings.size;
    json["maximumTileSize"] = settings.maximumTileSize;
    json["minimumTileSize"] = settings.minimumTileSize;
    json["volumetricPriority"] = settings.volumetricPriority;
    json["pointPriority"] = settings.pointPriority;
    json["pointBias"] = settings.pointBias;
    json["biasSlope"] = settings.biasSlope;
    json["biasConstant"] = settings.biasConstant;
    json["point"] = settings.point;
    json["spot"] = settings.spot;
    return json;
}

void readShadowAtlasSettings(const nlohmann::json& json, ShadowAtlasSettings& out)
{
    out.size = json.value("size", out.size);
    out.maximumTileSize = json.value("maximumTileSize", out.maximumTileSize);
    out.minimumTileSize = json.value("minimumTileSize", out.minimumTileSize);
    out.volumetricPriority = json.value("volumetricPriority", out.volumetricPriority);
    out.pointPriority = json.value("pointPriority", out.pointPriority);
    out.pointBias = json.value("pointBias", out.pointBias);
    out.biasSlope = json.value("biasSlope", out.biasSlope);
    out.biasConstant = json.value("biasConstant", out.biasConstant);
    out.point = json.value("point", out.point);
    out.spot = json.value("spot", out.spot);
}

const char* toneMapModeName(ToneMapMode mode)
{
    switch (mode)
    {
    case ToneMapMode::None:
        return "None";
    case ToneMapMode::Reinhard:
        return "Reinhard";
    case ToneMapMode::ACES:
        return "ACES";
    }
    return "ACES";
}

bool toneMapModeFromName(const std::string& name, ToneMapMode& out)
{
    if (name == "None")
        out = ToneMapMode::None;
    else if (name == "Reinhard")
        out = ToneMapMode::Reinhard;
    else if (name == "ACES")
        out = ToneMapMode::ACES;
    else
        return false;
    return true;
}

const char* postEffectName(PostEffect effect)
{
    switch (effect)
    {
    case PostEffect::ToneMap:
        return "ToneMap";
    case PostEffect::Bloom:
        return "Bloom";
    case PostEffect::FXAA:
        return "FXAA";
    }
    return "ToneMap";
}

bool postEffectFromName(const std::string& name, PostEffect& out)
{
    if (name == "ToneMap")
        out = PostEffect::ToneMap;
    else if (name == "Bloom")
        out = PostEffect::Bloom;
    else if (name == "FXAA")
        out = PostEffect::FXAA;
    else
        return false;
    return true;
}

nlohmann::json writePostProcessSettings(const PostProcessStack& stack)
{
    nlohmann::json json;
    json["exposure"] = stack.exposure;
    json["toneMap"] = toneMapModeName(stack.toneMap);
    json["bloomThreshold"] = stack.bloomThreshold;
    json["bloomSoftKnee"] = stack.bloomSoftKnee;
    json["bloomStrength"] = stack.bloomStrength;
    json["fxaaSubpixel"] = stack.fxaaSubpixel;
    json["fxaaEdgeThreshold"] = stack.fxaaEdgeThreshold;
    json["fxaaEdgeThresholdMin"] = stack.fxaaEdgeThresholdMin;
    json["ssaoEnabled"] = stack.ssaoEnabled;
    json["ssaoRadius"] = stack.ssaoRadius;
    json["ssaoBias"] = stack.ssaoBias;
    json["ssaoIntensity"] = stack.ssaoIntensity;
    json["ssaoSamples"] = stack.ssaoSamples;
    json["ssaoDepthSigma"] = stack.ssaoDepthSigma;
    json["ssaoBlur"] = stack.ssaoBlur;
    json["ssaoDebug"] = stack.ssaoDebug;
    json["taaEnabled"] = stack.taaEnabled;
    json["taaFeedback"] = stack.taaFeedback;
    json["taaMotionFeedback"] = stack.taaMotionFeedback;
    json["taaClipWidth"] = stack.taaClipWidth;
    json["taaSharpness"] = stack.taaSharpness;
    json["enabled"] = stack.enabled;

    // Order matters (each layer draws into the next) - an array, not a set
    // of per-effect enabled flags, so move()'d ordering round-trips too.
    nlohmann::json layers = nlohmann::json::array();
    for (const PostLayer& layer : stack.layers())
    {
        nlohmann::json entry;
        entry["effect"] = postEffectName(layer.effect);
        entry["enabled"] = layer.enabled;
        layers.push_back(entry);
    }
    json["layers"] = layers;
    return json;
}

void readPostProcessSettings(const nlohmann::json& json, PostProcessStack& out)
{
    out.exposure = json.value("exposure", out.exposure);
    ToneMapMode toneMap;
    if (toneMapModeFromName(json.value("toneMap", std::string(toneMapModeName(out.toneMap))),
                            toneMap))
        out.toneMap = toneMap;
    out.bloomThreshold = json.value("bloomThreshold", out.bloomThreshold);
    out.bloomSoftKnee = json.value("bloomSoftKnee", out.bloomSoftKnee);
    out.bloomStrength = json.value("bloomStrength", out.bloomStrength);
    out.fxaaSubpixel = json.value("fxaaSubpixel", out.fxaaSubpixel);
    out.fxaaEdgeThreshold = json.value("fxaaEdgeThreshold", out.fxaaEdgeThreshold);
    out.fxaaEdgeThresholdMin = json.value("fxaaEdgeThresholdMin", out.fxaaEdgeThresholdMin);
    out.ssaoEnabled = json.value("ssaoEnabled", out.ssaoEnabled);
    out.ssaoRadius = json.value("ssaoRadius", out.ssaoRadius);
    out.ssaoBias = json.value("ssaoBias", out.ssaoBias);
    out.ssaoIntensity = json.value("ssaoIntensity", out.ssaoIntensity);
    out.ssaoSamples = json.value("ssaoSamples", out.ssaoSamples);
    out.ssaoDepthSigma = json.value("ssaoDepthSigma", out.ssaoDepthSigma);
    out.ssaoBlur = json.value("ssaoBlur", out.ssaoBlur);
    out.ssaoDebug = json.value("ssaoDebug", out.ssaoDebug);
    out.taaEnabled = json.value("taaEnabled", out.taaEnabled);
    out.taaFeedback = json.value("taaFeedback", out.taaFeedback);
    out.taaMotionFeedback = json.value("taaMotionFeedback", out.taaMotionFeedback);
    out.taaClipWidth = json.value("taaClipWidth", out.taaClipWidth);
    out.taaSharpness = json.value("taaSharpness", out.taaSharpness);
    out.enabled = json.value("enabled", out.enabled);

    const auto layersField = json.find("layers");
    if (layersField != json.end() && layersField->is_array())
    {
        // Replaces the whole chain rather than patching it in place - a
        // saved scene's layer list (which effects, what order) is the
        // authority once one exists, the same way loading a scene's object
        // list replaces whatever was there before, not merges with it.
        out.clear();
        for (const nlohmann::json& entry : *layersField)
        {
            if (!entry.is_object())
                continue;
            PostEffect effect;
            if (!postEffectFromName(entry.value("effect", std::string()), effect))
                continue;
            PostLayer& layer = out.add(effect);
            layer.enabled = entry.value("enabled", true);
        }
    }
}

nlohmann::json writeLensFlareSettings(const LensFlarePass& pass)
{
    nlohmann::json json;
    json["enabled"] = pass.enabled;
    json["occlusionRadius"] = pass.occlusionRadius;
    json["sunDistance"] = pass.sunDistance;
    json["debugOcclusion"] = pass.debugOcclusion;
    return json;
}

void readLensFlareSettings(const nlohmann::json& json, LensFlarePass& out)
{
    out.enabled = json.value("enabled", out.enabled);
    out.occlusionRadius = json.value("occlusionRadius", out.occlusionRadius);
    out.sunDistance = json.value("sunDistance", out.sunDistance);
    out.debugOcclusion = json.value("debugOcclusion", out.debugOcclusion);
}

nlohmann::json writeEnvironmentProbeSettings(const EnvironmentProbe& probe)
{
    return {{"enabled", probe.enabled},
            {"resolution", probe.resolution()},
            {"refresh", environmentProbeRefreshName(probe.refresh)},
            {"interval", probe.interval},
            {"content", environmentProbeContentName(probe.content)},
            {"position", writeVec3(probe.position)},
            {"extents", writeVec3(probe.extents)},
            {"influenceRadius", probe.influenceRadius},
            {"intensity", probe.intensity},
            {"nearPlane", probe.nearPlane},
            {"farPlane", probe.farPlane}};
}

void readEnvironmentProbeSettings(const nlohmann::json& json, EnvironmentProbe& probe)
{
    const u32 resolution = json.value("resolution", probe.resolution());
    if (resolution > 0 && resolution != probe.resolution())
        probe.create(resolution);
    probe.enabled = json.value("enabled", probe.enabled);
    EnvironmentProbe::Refresh refresh;
    if (environmentProbeRefreshFromName(json.value("refresh", std::string()), refresh))
        probe.refresh = refresh;
    EnvironmentProbe::Content content;
    if (environmentProbeContentFromName(json.value("content", std::string()), content))
        probe.content = content;
    probe.interval = json.value("interval", probe.interval);
    const auto position = json.find("position");
    if (position != json.end())
        readVec3(*position, probe.position);
    const auto extents = json.find("extents");
    if (extents != json.end())
        readVec3(*extents, probe.extents);
    probe.influenceRadius = json.value("influenceRadius", probe.influenceRadius);
    probe.intensity = json.value("intensity", probe.intensity);
    probe.nearPlane = json.value("nearPlane", probe.nearPlane);
    probe.farPlane = json.value("farPlane", probe.farPlane);
    probe.invalidate();
}

nlohmann::json writeLightingSettings(const Lighting& lighting)
{
    return {{"tiled", lighting.tiled},
            {"use25D", lighting.use25D},
            {"debugTiles", lighting.debugTiles},
            {"decalsEnabled", lighting.decalsEnabled}};
}

void readLightingSettings(const nlohmann::json& json, Lighting& lighting)
{
    lighting.tiled = json.value("tiled", lighting.tiled);
    lighting.use25D = json.value("use25D", lighting.use25D);
    lighting.debugTiles = json.value("debugTiles", lighting.debugTiles);
    lighting.decalsEnabled = json.value("decalsEnabled", lighting.decalsEnabled);
}

nlohmann::json writeVolumetricSettings(const VolumetricPass& pass)
{
    return {{"sunEnabled", pass.sunEnabled}, {"spotEnabled", pass.spotEnabled},
            {"pointEnabled", pass.pointEnabled}, {"rectEnabled", pass.rectEnabled},
            {"blurEnabled", pass.blurEnabled}, {"samples", pass.samples},
            {"scattering", pass.scattering}, {"maxDistance", pass.maxDistance},
            {"strength", pass.strength}, {"debugFallback", pass.debugFallback},
            {"sunDensity", pass.sunDensity}, {"spotDensity", pass.spotDensity},
            {"spotStrength", pass.spotStrength}, {"pointDensity", pass.pointDensity},
            {"pointStrength", pass.pointStrength}, {"rectDensity", pass.rectDensity},
            {"rectStrength", pass.rectStrength}, {"pointProxyIsCube", pass.pointProxyIsCube}};
}

void readVolumetricSettings(const nlohmann::json& json, VolumetricPass& pass)
{
    pass.sunEnabled = json.value("sunEnabled", pass.sunEnabled);
    pass.spotEnabled = json.value("spotEnabled", pass.spotEnabled);
    pass.pointEnabled = json.value("pointEnabled", pass.pointEnabled);
    pass.rectEnabled = json.value("rectEnabled", pass.rectEnabled);
    pass.blurEnabled = json.value("blurEnabled", pass.blurEnabled);
    pass.samples = json.value("samples", pass.samples);
    pass.scattering = json.value("scattering", pass.scattering);
    pass.maxDistance = json.value("maxDistance", pass.maxDistance);
    pass.strength = json.value("strength", pass.strength);
    pass.debugFallback = json.value("debugFallback", pass.debugFallback);
    pass.sunDensity = json.value("sunDensity", pass.sunDensity);
    pass.spotDensity = json.value("spotDensity", pass.spotDensity);
    pass.spotStrength = json.value("spotStrength", pass.spotStrength);
    pass.pointDensity = json.value("pointDensity", pass.pointDensity);
    pass.pointStrength = json.value("pointStrength", pass.pointStrength);
    pass.rectDensity = json.value("rectDensity", pass.rectDensity);
    pass.rectStrength = json.value("rectStrength", pass.rectStrength);
    pass.pointProxyIsCube = json.value("pointProxyIsCube", pass.pointProxyIsCube);
}

nlohmann::json writeSkySettings(const SkySettings& sky)
{
    return {{"enabled", sky.enabled}, {"mode", static_cast<u8>(sky.mode)},
            {"automaticSun", sky.automaticSun}, {"sunFromSky", sky.sunFromSky},
            {"timeOfDay", sky.timeOfDay},
            {"sunAzimuth", sky.sunAzimuth}, {"sunElevation", sky.sunElevation},
            {"northOffset", sky.northOffset}, {"maximumElevation", sky.maximumElevation},
            {"ambient", writeVec3(sky.ambient)}, {"ambientStrength", sky.ambientStrength},
            {"intensity", sky.intensity}, {"lightmapIntensity", sky.lightmapIntensity},
            {"lightmapShadowLift", sky.lightmapShadowLift}, {"sunIntensity", sky.sunIntensity},
            {"rayleigh", sky.rayleigh}, {"mie", sky.mie}, {"mieG", sky.mieG},
            {"atmosphereExposure", sky.atmosphereExposure}, {"viewSteps", sky.viewSteps},
            {"lightSteps", sky.lightSteps}, {"cubemapName", sky.cubemapName},
            {"cloudsEnabled", sky.cloudsEnabled}, {"cloudHeight", sky.cloudHeight},
            {"cloudScale", sky.cloudScale}, {"cloudCoverage", sky.cloudCoverage},
            {"cloudDensity", sky.cloudDensity}, {"cloudSpeed", sky.cloudSpeed},
            {"cloudDirection", {sky.cloudDirection.x, sky.cloudDirection.y}},
            {"cloudColor", writeVec3(sky.cloudColor)}};
}

void readSkySettings(const nlohmann::json& json, SkySettings& sky)
{
    sky.enabled = json.value("enabled", sky.enabled);
    sky.mode = static_cast<SkyMode>(json.value("mode", static_cast<u8>(sky.mode)));
    sky.automaticSun = json.value("automaticSun", sky.automaticSun);
    sky.sunFromSky = json.value("sunFromSky", sky.sunFromSky);
    sky.timeOfDay = json.value("timeOfDay", sky.timeOfDay);
    sky.sunAzimuth = json.value("sunAzimuth", sky.sunAzimuth);
    sky.sunElevation = json.value("sunElevation", sky.sunElevation);
    sky.northOffset = json.value("northOffset", sky.northOffset);
    sky.maximumElevation = json.value("maximumElevation", sky.maximumElevation);
    const auto ambient = json.find("ambient");
    if (ambient != json.end()) readVec3(*ambient, sky.ambient);
    sky.ambientStrength = json.value("ambientStrength", sky.ambientStrength);
    sky.intensity = json.value("intensity", sky.intensity);
    sky.lightmapIntensity = json.value("lightmapIntensity", sky.lightmapIntensity);
    sky.lightmapShadowLift = json.value("lightmapShadowLift", sky.lightmapShadowLift);
    sky.sunIntensity = json.value("sunIntensity", sky.sunIntensity);
    sky.rayleigh = json.value("rayleigh", sky.rayleigh);
    sky.mie = json.value("mie", sky.mie);
    sky.mieG = json.value("mieG", sky.mieG);
    sky.atmosphereExposure = json.value("atmosphereExposure", sky.atmosphereExposure);
    sky.viewSteps = json.value("viewSteps", sky.viewSteps);
    sky.lightSteps = json.value("lightSteps", sky.lightSteps);
    const std::string cubemapName = json.value("cubemapName", sky.cubemapName);
    if (!cubemapName.empty() && cubemapName != sky.cubemapName)
        loadSkyCubemap(sky, cubemapName);
    sky.cloudsEnabled = json.value("cloudsEnabled", sky.cloudsEnabled);
    sky.cloudHeight = json.value("cloudHeight", sky.cloudHeight);
    sky.cloudScale = json.value("cloudScale", sky.cloudScale);
    sky.cloudCoverage = json.value("cloudCoverage", sky.cloudCoverage);
    sky.cloudDensity = json.value("cloudDensity", sky.cloudDensity);
    sky.cloudSpeed = json.value("cloudSpeed", sky.cloudSpeed);
    const auto direction = json.find("cloudDirection");
    if (direction != json.end() && direction->is_array() && direction->size() == 2)
        sky.cloudDirection = glm::vec2((*direction)[0].get<f32>(), (*direction)[1].get<f32>());
    const auto color = json.find("cloudColor");
    if (color != json.end()) readVec3(*color, sky.cloudColor);
}

} // namespace

bool SceneLoadResult::success() const
{
    for (const SceneDiagnostic& diagnostic : diagnostics)
        if (diagnostic.severity == SceneDiagnosticSeverity::Error)
            return false;
    return true;
}

void SceneLoadResult::addWarning(const std::string& jsonPath, const std::string& message)
{
    diagnostics.push_back({SceneDiagnosticSeverity::Warning, jsonPath, message});
}

void SceneLoadResult::addError(const std::string& jsonPath, const std::string& message)
{
    diagnostics.push_back({SceneDiagnosticSeverity::Error, jsonPath, message});
}

nlohmann::json SceneSerializer::toJson(const Scene& scene,
                                       const SceneRenderSettings* settings) const
{
    // root()/child()/parent() stay non-const even through a const Scene& -
    // an existing pattern on GameObject (see GameObject.h), not something
    // introduced here. Nothing below mutates the hierarchy.
    GameObject& root = const_cast<Scene&>(scene).root();

    std::vector<GameObject*> objects;
    collectPreOrder(root, objects);

    nlohmann::json objectsJson = nlohmann::json::array();
    for (GameObject* object : objects)
        objectsJson.push_back(writeObject(*object, root));

    nlohmann::json sceneJson;
    sceneJson["name"] = root.name();
    Camera* activeCamera = scene.activeCamera();
    sceneJson["activeCamera"] = (activeCamera && activeCamera->owner())
                                    ? nlohmann::json(activeCamera->owner()->id())
                                    : nlohmann::json(nullptr);
    sceneJson["objects"] = objectsJson;
    sceneJson["culling"] = {{"static", scene.staticCullingEnabled()},
                             {"dynamic", scene.dynamicCullingEnabled()},
                             {"occlusion", scene.occlusionQueryEnabled()}};

    nlohmann::json document;
    document["format"] = kFormatName;
    document["version"] = kFormatVersion;
    document["scene"] = sceneJson;

    // Absent entirely (not even an empty object) when the caller passed no
    // settings, or owns none of the three - an old reader opening a file a
    // new one wrote sees nothing different for a section it never asked for.
    if (settings)
    {
        nlohmann::json renderSettingsJson = renderSettingsToJson(*settings);
        if (!renderSettingsJson.empty())
            document["renderSettings"] = renderSettingsJson;
    }
    return document;
}

nlohmann::json SceneSerializer::renderSettingsToJson(const SceneRenderSettings& settings) const
{
    nlohmann::json json;
    if (settings.shadows)
        json["cascadeShadows"] = writeCascadeShadowSettings(*settings.shadows);
    if (settings.shadowAtlas)
        json["shadowAtlas"] = writeShadowAtlasSettings(*settings.shadowAtlas);
    if (settings.postProcess)
        json["postProcess"] = writePostProcessSettings(*settings.postProcess);
    if (settings.lensFlare)
        json["lensFlare"] = writeLensFlareSettings(*settings.lensFlare);
    if (settings.environmentProbe)
        json["environmentProbe"] = writeEnvironmentProbeSettings(*settings.environmentProbe);
    if (settings.lighting)
        json["lighting"] = writeLightingSettings(*settings.lighting);
    if (settings.volumetric)
        json["volumetric"] = writeVolumetricSettings(*settings.volumetric);
    if (settings.sky)
        json["sky"] = writeSkySettings(*settings.sky);
    if (settings.renderResolution)
        json["renderResolution"] = {{"width", settings.renderResolution->width},
                                    {"height", settings.renderResolution->height},
                                    {"scale", settings.renderResolution->scale}};
    if (settings.particles)
        json["particles"] = {{"texture", settings.particles->textureFile()}};
    return json;
}

bool SceneSerializer::fromJson(const nlohmann::json& root, Scene& out, SceneLoadResult& result,
                               const SceneRenderSettings* settings) const
{
    if (!root.is_object())
    {
        result.addError("", "root is not a JSON object");
        return false;
    }

    const auto formatField = root.find("format");
    if (formatField == root.end() || !formatField->is_string() ||
        formatField->get<std::string>() != kFormatName)
    {
        result.addError("format", std::string("missing or not '") + kFormatName + "'");
        return false;
    }

    const auto versionField = root.find("version");
    u64 versionValue = 0;
    if (versionField == root.end() || !readNonNegativeInteger(*versionField, versionValue) ||
        versionValue == 0)
    {
        result.addError("version", "missing or not a positive integer");
        return false;
    }
    const u32 version = static_cast<u32>(versionValue);
    if (version > kFormatVersion)
    {
        result.addError("version", "file is version " + std::to_string(version) +
                                       ", newer than this build's " +
                                       std::to_string(kFormatVersion));
        return false;
    }
    if (version < kFormatVersion)
    {
        // No migrations exist yet - every version below current is
        // unreadable until SceneSerializer grows a migrateVNtoVN+1() for it.
        result.addError("version", "file is version " + std::to_string(version) +
                                       " and no migration to " + std::to_string(kFormatVersion) +
                                       " exists yet");
        return false;
    }

    const auto sceneField = root.find("scene");
    if (sceneField == root.end() || !sceneField->is_object())
    {
        result.addError("scene", "missing scene object");
        return false;
    }

    nlohmann::json emptyArray = nlohmann::json::array();
    const auto objectsField = sceneField->find("objects");
    if (objectsField != sceneField->end() && !objectsField->is_array())
        result.addError("scene.objects", "must be an array");
    const nlohmann::json& objectsJson =
        (objectsField != sceneField->end() && objectsField->is_array()) ? *objectsField
                                                                        : emptyArray;

    std::vector<ParsedObject> parsed;
    parseObjects(objectsJson, parsed, result);

    std::vector<usize> order;
    buildCreationOrder(parsed, order, result);

    if (!result.success())
        return false;

    if (!createObjects(out, parsed, order, result))
        return false;

    // Components attach directly onto mComponents, independent of whether
    // the owning object has been flushed into Scene's own lists yet (see the
    // update(0.0f) comment right below) - so this can run before that flush
    // and registerBranch() still picks every one of them up correctly.
    std::vector<PendingBoneAttachment> pendingBoneAttachments;
    std::vector<PendingTagAttachment> pendingTagAttachments;
    ComponentReadContext context{out, pendingBoneAttachments, pendingTagAttachments};
    readComponentsPass(out, objectsJson, parsed, context, result);

    // Fourth pass: cross-object references that needed every component to
    // exist first - a BoneAttachment's target Animator, or a TagAttachment's
    // target MorphRenderer, may have been read after the attachment itself.
    resolveBoneAttachments(out, pendingBoneAttachments, result);
    resolveTagAttachments(out, pendingTagAttachments, result);

    // Scene::createGameObject() with no parent queues the object rather than
    // linking it under root() right away (see Scene::add()'s mPendingAdd
    // path) - by design, so code mid-frame never mutates mObjects out from
    // under an iteration in progress. A load is not mid-frame: the caller
    // expects `out` fully usable the moment this returns, so the queue is
    // flushed here. deltaTime 0 means no component actually ticks - Fase 2
    // is the first phase with components to create, so this is inert today.
    // It also touches ParticleEffectPool (rebinds its singleton to `out`),
    // consistent with `out` being expected fresh per this class's contract.
    out.update(0.0f);

    // Scene::mSunLight is never itself part of a DirectionalLight's own
    // serialized data (writeLight() has no field for it) - nothing else
    // ever set it either (setSunLight() has exactly one caller in the whole
    // tree, a demo's own main.cpp), so a scene reload always drops the link
    // even when the object it pointed at is right there in the file. The
    // first DirectionalLight found standing in for "whichever one the
    // scene had" is the same convention SettingsPanel's own Shadows section
    // already assumes when it says "Sun shadows" for a scene with exactly
    // one directional light, the overwhelming majority of scenes.
    if (!out.sunLight())
        for (Light* light : out.lights())
            if (light->lightType() == LightType::Directional)
            {
                out.setSunLight(static_cast<DirectionalLight*>(light));
                break;
            }

    const auto nameField = sceneField->find("name");
    if (nameField != sceneField->end() && nameField->is_string())
        out.root().setName(nameField->get<std::string>());
    const auto cullingField = sceneField->find("culling");
    if (cullingField != sceneField->end() && cullingField->is_object())
    {
        out.setStaticCullingEnabled(cullingField->value("static", out.staticCullingEnabled()));
        out.setDynamicCullingEnabled(cullingField->value("dynamic", out.dynamicCullingEnabled()));
        out.setOcclusionQueryEnabled(cullingField->value("occlusion", out.occlusionQueryEnabled()));
    }

    // Active camera is resolved last, after readComponentsPass() above has
    // had a chance to attach a Camera - and never fatal: a scene with no
    // camera set is valid.
    const auto activeCameraField = sceneField->find("activeCamera");
    if (activeCameraField != sceneField->end() && !activeCameraField->is_null())
    {
        u64 id = 0;
        if (!readNonNegativeInteger(*activeCameraField, id) || id == 0)
        {
            result.addWarning("scene.activeCamera", "not an integer id, ignored");
        }
        else
        {
            GameObject* object = out.findGameObject(id);
            Camera* camera = object ? object->findComponent<Camera>() : nullptr;
            if (camera)
                out.setActiveCamera(camera);
            else
                result.addWarning("scene.activeCamera",
                                  "object " + std::to_string(id) + " has no Camera component");
        }
    }

    // Best-effort, never a load error: a missing/malformed field just keeps
    // whatever Engine already had (its own constructor defaults, most of the
    // time), the same way a Play/Stop snapshot or an older scene file with no
    // "renderSettings" section at all works today.
    if (settings)
    {
        const auto renderSettingsField = root.find("renderSettings");
        if (renderSettingsField != root.end() && renderSettingsField->is_object())
        {
            if (settings->shadows)
            {
                const auto field = renderSettingsField->find("cascadeShadows");
                if (field != renderSettingsField->end() && field->is_object())
                    readCascadeShadowSettings(*field, *settings->shadows);
            }
            if (settings->shadowAtlas)
            {
                const auto field = renderSettingsField->find("shadowAtlas");
                if (field != renderSettingsField->end() && field->is_object())
                    readShadowAtlasSettings(*field, *settings->shadowAtlas);
            }
            if (settings->postProcess)
            {
                const auto field = renderSettingsField->find("postProcess");
                if (field != renderSettingsField->end() && field->is_object())
                    readPostProcessSettings(*field, *settings->postProcess);
            }
            if (settings->renderResolution)
            {
                const auto field = renderSettingsField->find("renderResolution");
                if (field != renderSettingsField->end() && field->is_object())
                {
                    settings->renderResolution->width =
                        field->value("width", settings->renderResolution->width);
                    settings->renderResolution->height =
                        field->value("height", settings->renderResolution->height);
                    settings->renderResolution->scale =
                        field->value("scale", settings->renderResolution->scale);
                }
            }
            if (settings->lensFlare)
            {
                const auto field = renderSettingsField->find("lensFlare");
                if (field != renderSettingsField->end() && field->is_object())
                    readLensFlareSettings(*field, *settings->lensFlare);
            }
            if (settings->environmentProbe)
            {
                const auto field = renderSettingsField->find("environmentProbe");
                if (field != renderSettingsField->end() && field->is_object())
                    readEnvironmentProbeSettings(*field, *settings->environmentProbe);
            }
            if (settings->lighting)
            {
                const auto field = renderSettingsField->find("lighting");
                if (field != renderSettingsField->end() && field->is_object())
                    readLightingSettings(*field, *settings->lighting);
            }
            if (settings->volumetric)
            {
                const auto field = renderSettingsField->find("volumetric");
                if (field != renderSettingsField->end() && field->is_object())
                    readVolumetricSettings(*field, *settings->volumetric);
            }
            if (settings->sky)
            {
                const auto field = renderSettingsField->find("sky");
                if (field != renderSettingsField->end() && field->is_object())
                    readSkySettings(*field, *settings->sky);
            }
            if (settings->particles)
            {
                const auto field = renderSettingsField->find("particles");
                if (field != renderSettingsField->end() && field->is_object())
                {
                    const auto texture = field->find("texture");
                    if (texture != field->end() && texture->is_string())
                        settings->particles->setTextureFile(texture->get<std::string>());
                }
            }
        }
    }

    return result.success();
}

GameObject* SceneSerializer::cloneObject(GameObject& source, Scene& out, GameObject* newParent,
                                         SceneLoadResult& result) const
{
    return subtreeFromJson(subtreeToJson(source), out, newParent, result);
}

nlohmann::json SceneSerializer::subtreeToJson(GameObject& source) const
{
    Scene* scene = source.scene();
    if (!scene)
        return nlohmann::json();

    std::vector<GameObject*> objects;
    objects.push_back(&source);
    collectPreOrder(source, objects);

    // Written exactly like toJson() writes any other object - each entry's
    // "parent" is whatever GameObject::parent() really is, which for every
    // one of these except `source` itself already lands inside this same
    // array (a descendant's parent is either `source` or another
    // descendant). `source`'s own real parent lies outside the subtree (or
    // is Scene's root, which nothing here was ever going to reference
    // anyway) - forced to null right after so buildCreationOrder() never
    // has to resolve an id it was never given. Whoever reads this document
    // is what places the subtree; this only has to parse successfully.
    nlohmann::json objectsJson = nlohmann::json::array();
    for (GameObject* object : objects)
        objectsJson.push_back(writeObject(*object, scene->root()));
    objectsJson[0]["parent"] = nullptr;

    nlohmann::json sceneJson;
    sceneJson["name"] = source.name();
    sceneJson["activeCamera"] = nullptr;
    sceneJson["objects"] = objectsJson;

    nlohmann::json document;
    document["format"] = kFormatName;
    document["version"] = kFormatVersion;
    document["scene"] = sceneJson;
    return document;
}

GameObject* SceneSerializer::subtreeFromJson(const nlohmann::json& document, Scene& out,
                                             GameObject* newParent, SceneLoadResult& result) const
{
    const auto sceneField = document.find("scene");
    if (sceneField == document.end() || !sceneField->is_object())
    {
        result.addError("/", "document has no scene object");
        return nullptr;
    }
    const auto objectsField = sceneField->find("objects");
    if (objectsField == sceneField->end() || !objectsField->is_array() || objectsField->empty())
    {
        result.addError("/scene/objects", "subtree has no objects");
        return nullptr;
    }

    nlohmann::json objectsJson = *objectsField;

    // Fresh ids throughout, minted up front from the same counter
    // createGameObject() itself draws from - creating these into `out` (very
    // often the exact Scene the subtree was written from) must never collide
    // with the originals sitting right next to them. One remap pass, applied
    // to both "id" and every "parent" that points within this same set.
    HashMap<u64, u64> remap;
    for (nlohmann::json& entry : objectsJson)
    {
        const u64 oldId = entry.value("id", u64(0));
        const u64 newId = out.reserveId();
        remap[oldId] = newId;
        entry["id"] = newId;
    }
    for (nlohmann::json& entry : objectsJson)
        if (entry.contains("parent") && !entry["parent"].is_null())
        {
            const auto found = remap.find(entry["parent"].get<u64>());
            entry["parent"] =
                found != remap.end() ? nlohmann::json(found->second) : nlohmann::json(nullptr);
        }

    // The subtree's own root is the first entry - subtreeToJson() writes it
    // there and nulls its parent.
    const u64 rootId = objectsJson[0].value("id", u64(0));

    // Built fresh rather than copied from the document: everything else a
    // scene object can carry - the root's name, culling, render settings -
    // belongs to the scene the subtree came from, and must not follow it
    // into the one it is being dropped into.
    nlohmann::json sceneJson;
    sceneJson["objects"] = objectsJson;
    sceneJson["activeCamera"] = nullptr;

    nlohmann::json patched;
    patched["format"] = kFormatName;
    patched["version"] = kFormatVersion;
    patched["scene"] = sceneJson;

    if (!fromJson(patched, out, result))
        return nullptr;

    GameObject* clone = out.findGameObject(rootId);
    if (clone && newParent)
        out.reparent(clone, newParent);
    return clone;
}

bool SceneSerializer::save(const Scene& scene, const std::string& filename,
                           const SceneRenderSettings* settings) const
{
    const nlohmann::json document = toJson(scene, settings);
    // Plain write for now, same convention as Scene::saveCamera(); Fase 3
    // upgrades this to a tmp-file + atomic rename.
    if (!FileSystem::getSingleton().writeText(filename, document.dump(4) + '\n'))
    {
        Log::error("SceneSerializer: could not write '%s'", filename.c_str());
        return false;
    }
    return true;
}

bool SceneSerializer::load(const std::string& filename, Scene& out, SceneLoadResult& result,
                           const SceneRenderSettings* settings) const
{
    const std::string text = FileSystem::getSingleton().readText(filename);
    if (text.empty())
    {
        result.addError("", "could not read '" + filename + "'");
        return false;
    }

    nlohmann::json document;
    try
    {
        document = nlohmann::json::parse(text);
    }
    catch (const std::exception& error)
    {
        result.addError("", "'" + filename + "' is not valid JSON: " + error.what());
        return false;
    }

    return fromJson(document, out, result, settings);
}

} // namespace Radion
