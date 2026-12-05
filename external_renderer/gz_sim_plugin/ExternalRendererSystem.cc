#include "ExternalRendererSystem.hh"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/common/Image.hh>
#include <gz/common/Material.hh>
#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/Pbr.hh>
#include <gz/common/SubMesh.hh>
#include <gz/common/Util.hh>
#include <gz/math/Color.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector2.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/msgs/PointCloudPackedUtils.hh>
#include <gz/msgs/Utility.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/CastShadows.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/GpuLidar.hh>
#include <gz/sim/components/Light.hh>
#include <gz/sim/components/Material.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/RgbdCamera.hh>
#include <gz/sim/components/Scene.hh>
#include <gz/sim/components/SourceFilePath.hh>
#include <gz/sim/components/Visual.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>

#include <sdf/Box.hh>
#include <sdf/Camera.hh>
#include <sdf/Capsule.hh>
#include <sdf/Cone.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Ellipsoid.hh>
#include <sdf/Geometry.hh>
#include <sdf/Lidar.hh>
#include <sdf/Light.hh>
#include <sdf/Material.hh>
#include <sdf/Mesh.hh>
#include <sdf/Pbr.hh>
#include <sdf/Plane.hh>
#include <sdf/Scene.hh>
#include <sdf/Sensor.hh>
#include <sdf/Sky.hh>
#include <sdf/Sphere.hh>

#include "protocol.hh"
#include "zenoh_transport.hh"

namespace fs = std::filesystem;

namespace gz::sim::systems
{

namespace
{

std::string ToLower(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return s;
}

bool IsGltfFile(const std::string &path)
{
  const auto ext = ToLower(fs::path(path).extension().string());
  return ext == ".glb" || ext == ".gltf";
}

ext_render::PoseWire ToPoseWire(const math::Pose3d &p)
{
  ext_render::PoseWire w{};
  w.px = static_cast<float>(p.Pos().X());
  w.py = static_cast<float>(p.Pos().Y());
  w.pz = static_cast<float>(p.Pos().Z());
  w.qx = static_cast<float>(p.Rot().X());
  w.qy = static_cast<float>(p.Rot().Y());
  w.qz = static_cast<float>(p.Rot().Z());
  w.qw = static_cast<float>(p.Rot().W());
  return w;
}

bool PoseChanged(const math::Pose3d &a, const math::Pose3d &b)
{
  if (a.Pos().Distance(b.Pos()) > 1e-4) return true;
  const double dot = std::abs(a.Rot().X() * b.Rot().X() +
                              a.Rot().Y() * b.Rot().Y() +
                              a.Rot().Z() * b.Rot().Z() +
                              a.Rot().W() * b.Rot().W());
  return dot < 0.999999;
}

std::string FindSourceFilePath(Entity entity, const EntityComponentManager &ecm)
{
  Entity cur = entity;
  while (cur != kNullEntity)
  {
    if (auto *sfp = ecm.Component<components::SourceFilePath>(cur))
    {
      if (!sfp->Data().empty()) return sfp->Data();
    }
    auto *parent = ecm.Component<components::ParentEntity>(cur);
    if (!parent) break;
    cur = parent->Data();
  }
  return {};
}

std::string ResolveAssetPath(const std::string &uri, const std::string &sourceFilePath)
{
  if (uri.empty()) return {};
  if (fs::exists(uri)) return fs::weakly_canonical(uri).string();

  std::string full = asFullPath(uri, sourceFilePath);
  if (!full.empty() && fs::exists(full)) return fs::weakly_canonical(full).string();

  std::string found = common::findFile(full);
  if (!found.empty() && fs::exists(found)) return fs::weakly_canonical(found).string();

  found = common::findFile(uri);
  if (!found.empty() && fs::exists(found)) return fs::weakly_canonical(found).string();

  // Also try relative to source file directory directly
  if (!sourceFilePath.empty())
  {
    fs::path base = fs::path(sourceFilePath);
    if (fs::is_regular_file(base)) base = base.parent_path();
    fs::path candidate = base / uri;
    if (fs::exists(candidate)) return fs::weakly_canonical(candidate).string();
  }
  return full.empty() ? uri : full;
}

}  // namespace

class ExternalRendererSystemPrivate
{
 public:
  std::string sessionName;
  std::string zenohEndpoint;
  ext_render::ZenohNode zenoh;
  std::shared_ptr<ext_render::ZenohNode::Publisher> scenePub;
  std::shared_ptr<ext_render::ZenohNode::Publisher> sensorTrigPub;
  transport::Node gzNode;

  std::atomic<bool> snapshotRequested{false};
  std::atomic<bool> rendererConnected{false};
  bool initialConnectWaitDone{false};
  bool syncSensors{false};
  int syncSensorTimeoutMs{5000};
  bool logSensorStats{false};

  struct SensorEntry
  {
    Entity entity{kNullEntity};
    ext_render::SensorKind kind{ext_render::SensorKind::RgbdCamera};
    ext_render::SensorUpsertWire config{};
    std::string topic;
    std::string infoTopic;
    std::string frameId;
    double periodSec{1.0 / 30.0};
    double nextTriggerSimTime{-1.0};
    uint64_t nextSeq{1};
    uint64_t inFlightSeq{0};
    uint64_t lastCompletedSeq{0};
    math::Pose3d lastTriggerPose;
    std::chrono::steady_clock::time_point triggerWallTime;

    // Gazebo transport publishers
    transport::Node::Publisher imagePub;       // RGBD: <topic>/image
    transport::Node::Publisher depthPub;       // RGBD: <topic>/depth_image
    transport::Node::Publisher infoPub;        // RGBD: <topic>/camera_info
    transport::Node::Publisher pointPub;       // RGBD & Lidar: <topic>/points
    transport::Node::Publisher scanPub;        // Lidar: <topic>

    // Reusable pre-initialized protobuf templates
    msgs::PointCloudPacked rgbdCloudMsg;
    msgs::PointCloudPacked lidarCloudMsg;
    msgs::LaserScan scanMsg;
    msgs::CameraInfo infoMsg;

    // Performance counters
    uint64_t framesReceived{0};
    double sumRenderMs{0.0};
    double sumRttMs{0.0};
  };

  std::mutex sensorMtx;
  std::condition_variable sensorCv;
  std::unordered_map<Entity, std::unique_ptr<SensorEntry>> sensors;
  ext_render::PacketBuilder trigBuilder;
  double lastTriggerSimTimeSec{-1.0};

  static void AdvanceNextTrigger(SensorEntry &entry, double simTimeSec)
  {
    if (entry.nextTriggerSimTime < 0.0)
    {
      entry.nextTriggerSimTime = simTimeSec + entry.periodSec;
      return;
    }
    entry.nextTriggerSimTime += entry.periodSec;
    // Clamp catch-up cleanly if far behind (e.g. subscriber reconnected after
    // being idle or an async frame stalled) so we never burst-fire on
    // consecutive physics steps.
    if (entry.nextTriggerSimTime <= simTimeSec + 1e-6)
    {
      entry.nextTriggerSimTime = simTimeSec + entry.periodSec;
    }
  }

  struct RectLightConfig
  {
    uint64_t id{0};
    math::Pose3d pose;
    float width{1.0f};
    float height{1.0f};
    float intensity{1000.0f};
    float range{30.0f};
    float color[3]{1.0f, 1.0f, 1.0f};
    float spread{0.0f};       // Radians (0 => default pi / 180 deg)
    bool castShadows{false};
  };

  bool configured{false};
  bool worldConfigSent{false};
  bool hasConfigCameraPose{false};
  math::Pose3d configCameraPose;
  float configCameraHfov{1.0472f};
  std::string configEnvMapUri;
  float configEnvMapIntensity{350.0f};
  bool configDisableDefaultIbl{false};
  bool hasConfigSkyIntensity{false};
  float configSkyIntensity{1.0f};
  std::vector<RectLightConfig> configRectLights;

  std::unordered_set<uint64_t> sentTextures;
  std::unordered_set<uint64_t> sentMeshes;
  std::unordered_set<Entity> sentVisuals;
  std::unordered_set<Entity> sentLights;
  std::unordered_map<Entity, math::Pose3d> lastPoses;

  std::chrono::steady_clock::time_point lastTransformSend;
  std::chrono::steady_clock::time_point lastPeriodicCheck;
  ext_render::PacketBuilder builder;

  uint64_t EnsureTextureFromFile(const std::string &rawPath,
                                 const std::string &sourceFilePath,
                                 ext_render::TextureFormat fmt)
  {
    if (rawPath.empty()) return 0;
    const std::string path = ResolveAssetPath(rawPath, sourceFilePath);
    if (path.empty() || !fs::exists(path))
    {
      return 0;
    }
    const std::string key = path + "|" + std::to_string(static_cast<int>(fmt));
    const uint64_t texId = ext_render::HashString64(key);
    if (sentTextures.count(texId)) return texId;

    common::Image img;
    if (img.Load(path, common::Image::RGBA_INT8) != 0)
    {
      gzwarn << "[ExternalRendererSystem] Failed to load texture: " << path << std::endl;
      return 0;
    }
    const uint32_t w = img.Width();
    const uint32_t h = img.Height();
    if (w == 0 || h == 0) return 0;

    const auto rawData = img.Data();
    if (rawData.size() < static_cast<size_t>(w) * h * 4)
    {
      return 0;
    }

    SendTextureBytes(texId, w, h, fmt, rawData.data(), static_cast<size_t>(w) * h * 4);
    sentTextures.insert(texId);
    return texId;
  }

  uint64_t EnsureTextureFromMemory(const std::shared_ptr<const common::Image> &imgPtr,
                                   const std::string &cacheKey,
                                   ext_render::TextureFormat fmt)
  {
    if (!imgPtr) return 0;
    const uint64_t texId = ext_render::HashString64(cacheKey);
    if (sentTextures.count(texId)) return texId;

    const uint32_t w = imgPtr->Width();
    const uint32_t h = imgPtr->Height();
    if (w == 0 || h == 0) return 0;

    const auto rgba = imgPtr->RGBAData();
    if (rgba.size() < static_cast<size_t>(w) * h * 4)
    {
      return 0;
    }
    SendTextureBytes(texId, w, h, fmt, rgba.data(), static_cast<size_t>(w) * h * 4);
    sentTextures.insert(texId);
    return texId;
  }

  // Pack separate SDF roughness_map and metalness_map into glTF/Bevy convention:
  //   R = 255, G = Roughness, B = Metalness, A = 255 (linear RGBA8_UNORM)
  uint64_t EnsureMetallicRoughnessTexture(const std::string &roughPathRaw,
                                          const std::string &metalPathRaw,
                                          const std::string &sourceFilePath,
                                          float defaultRough,
                                          float defaultMetal)
  {
    const std::string rPath = ResolveAssetPath(roughPathRaw, sourceFilePath);
    const std::string mPath = ResolveAssetPath(metalPathRaw, sourceFilePath);
    const bool hasR = !rPath.empty() && fs::exists(rPath);
    const bool hasM = !mPath.empty() && fs::exists(mPath);
    if (!hasR && !hasM) return 0;

    // If both point to the exact same file, it is likely already glTF packed (G=rough, B=metal)
    if (hasR && hasM && rPath == mPath)
    {
      return EnsureTextureFromFile(rPath, sourceFilePath, ext_render::TextureFormat::Rgba8Unorm);
    }

    const std::string key = "mr_pack|" + rPath + "|" + mPath;
    const uint64_t texId = ext_render::HashString64(key);
    if (sentTextures.count(texId)) return texId;

    common::Image rImg, mImg;
    bool loadedR = hasR && (rImg.Load(rPath, common::Image::RGBA_INT8) == 0);
    bool loadedM = hasM && (mImg.Load(mPath, common::Image::RGBA_INT8) == 0);
    if (!loadedR && !loadedM) return 0;

    uint32_t w = loadedR ? rImg.Width() : mImg.Width();
    uint32_t h = loadedR ? rImg.Height() : mImg.Height();
    if (w == 0 || h == 0) return 0;

    std::vector<unsigned char> rBuf;
    if (loadedR) rBuf = rImg.Data();

    std::vector<unsigned char> mBuf;
    if (loadedM) mBuf = mImg.Data();

    const uint32_t rw = loadedR ? rImg.Width() : 1;
    const uint32_t rh = loadedR ? rImg.Height() : 1;
    const uint32_t mw = loadedM ? mImg.Width() : 1;
    const uint32_t mh = loadedM ? mImg.Height() : 1;

    const uint8_t defR = static_cast<uint8_t>(std::clamp(defaultRough, 0.0f, 1.0f) * 255.0f);
    const uint8_t defM = static_cast<uint8_t>(std::clamp(defaultMetal, 0.0f, 1.0f) * 255.0f);

    std::vector<uint8_t> packed(static_cast<size_t>(w) * h * 4);
    for (uint32_t y = 0; y < h; ++y)
    {
      for (uint32_t x = 0; x < w; ++x)
      {
        uint8_t roughVal = defR;
        if (loadedR && !rBuf.empty())
        {
          uint32_t rx = (x * rw) / w;
          uint32_t ry = (y * rh) / h;
          const size_t idx = (static_cast<size_t>(ry) * rw + rx) * 4;
          if (idx + 1 < rBuf.size())
            roughVal = rBuf[idx + 1];
        }

        uint8_t metalVal = defM;
        if (loadedM && !mBuf.empty())
        {
          uint32_t mx = (x * mw) / w;
          uint32_t my = (y * mh) / h;
          const size_t idx = (static_cast<size_t>(my) * mw + mx) * 4;
          if (idx + 2 < mBuf.size())
            metalVal = mBuf[idx + 2];
        }

        const size_t dst = (static_cast<size_t>(y) * w + x) * 4;
        packed[dst + 0] = 255;
        packed[dst + 1] = roughVal;
        packed[dst + 2] = metalVal;
        packed[dst + 3] = 255;
      }
    }

    SendTextureBytes(texId, w, h, ext_render::TextureFormat::Rgba8Unorm, packed.data(), packed.size());
    sentTextures.insert(texId);
    return texId;
  }

  void SendTextureBytes(uint64_t texId,
                        uint32_t w,
                        uint32_t h,
                        ext_render::TextureFormat fmt,
                        const uint8_t *pixels,
                        size_t byteLen)
  {
    if (!scenePub) return;
    ext_render::TextureDataWire td{};
    td.texture_id = texId;
    td.width = w;
    td.height = h;
    td.format = static_cast<uint8_t>(fmt);
    td.data_len = static_cast<uint32_t>(byteLen);
    builder.Reset(ext_render::MsgType::TextureData, 1);
    builder.AppendPod(td);
    builder.AppendBytes(pixels, byteLen);
    scenePub->Publish(builder.Finish(), true);
  }

  uint64_t EnsureSubMesh(const std::string &meshKey, const common::SubMesh &sub)
  {
    const uint64_t meshId = ext_render::HashString64(meshKey);
    if (sentMeshes.count(meshId)) return meshId;

    const unsigned int vCount = sub.VertexCount();
    const unsigned int nCount = sub.NormalCount();
    const unsigned int uvCount = sub.TexCoordCount();
    const unsigned int rawICount = sub.IndexCount();
    if (vCount == 0) return 0;

    std::vector<float> positions;
    positions.reserve(vCount * 3);
    for (unsigned int i = 0; i < vCount; ++i)
    {
      const auto v = sub.Vertex(i);
      positions.push_back(static_cast<float>(v.X()));
      positions.push_back(static_cast<float>(v.Y()));
      positions.push_back(static_cast<float>(v.Z()));
    }

    const bool hasNormals = (nCount == vCount && nCount > 0);
    std::vector<float> normals;
    if (hasNormals)
    {
      normals.reserve(vCount * 3);
      for (unsigned int i = 0; i < vCount; ++i)
      {
        const auto n = sub.Normal(i);
        normals.push_back(static_cast<float>(n.X()));
        normals.push_back(static_cast<float>(n.Y()));
        normals.push_back(static_cast<float>(n.Z()));
      }
    }

    const bool hasUvs = (uvCount == vCount && uvCount > 0);
    std::vector<float> uvs;
    if (hasUvs)
    {
      uvs.reserve(vCount * 2);
      for (unsigned int i = 0; i < vCount; ++i)
      {
        const auto uv = sub.TexCoord(i);
        uvs.push_back(static_cast<float>(uv.X()));
        uvs.push_back(static_cast<float>(uv.Y()));
      }
    }

    // Triangulate indices according to primitive type
    std::vector<uint32_t> indices;
    const auto ptype = sub.SubMeshPrimitiveType();
    if (rawICount > 0)
    {
      if (ptype == common::SubMesh::TRIANGLES)
      {
        indices.reserve(rawICount);
        for (unsigned int i = 0; i < rawICount; ++i)
          indices.push_back(static_cast<uint32_t>(sub.Index(i)));
      }
      else if (ptype == common::SubMesh::TRISTRIPS && rawICount >= 3)
      {
        for (unsigned int i = 0; i + 2 < rawICount; ++i)
        {
          uint32_t i0 = static_cast<uint32_t>(sub.Index(i));
          uint32_t i1 = static_cast<uint32_t>(sub.Index(i + 1));
          uint32_t i2 = static_cast<uint32_t>(sub.Index(i + 2));
          if (i % 2 == 0)
          {
            indices.push_back(i0);
            indices.push_back(i1);
            indices.push_back(i2);
          }
          else
          {
            indices.push_back(i0);
            indices.push_back(i2);
            indices.push_back(i1);
          }
        }
      }
      else if (ptype == common::SubMesh::TRIFANS && rawICount >= 3)
      {
        uint32_t i0 = static_cast<uint32_t>(sub.Index(0));
        for (unsigned int i = 1; i + 1 < rawICount; ++i)
        {
          indices.push_back(i0);
          indices.push_back(static_cast<uint32_t>(sub.Index(i)));
          indices.push_back(static_cast<uint32_t>(sub.Index(i + 1)));
        }
      }
      else
      {
        // Unsupported non-triangle primitive (POINTS/LINES)
        return 0;
      }
    }
    else if (ptype == common::SubMesh::TRIANGLES)
    {
      indices.resize(vCount);
      for (unsigned int i = 0; i < vCount; ++i) indices[i] = i;
    }
    else
    {
      return 0;
    }

    if (indices.size() < 3) return 0;

    ext_render::MeshDataWire md{};
    md.mesh_id = meshId;
    md.vertex_count = vCount;
    md.index_count = static_cast<uint32_t>(indices.size());
    md.has_normals = hasNormals ? 1 : 0;
    md.has_uvs = hasUvs ? 1 : 0;
    md.has_tangents = 0;

    builder.Reset(ext_render::MsgType::MeshData, 1);
    builder.AppendPod(md);
    builder.AppendBytes(positions.data(), positions.size() * sizeof(float));
    if (hasNormals) builder.AppendBytes(normals.data(), normals.size() * sizeof(float));
    if (hasUvs) builder.AppendBytes(uvs.data(), uvs.size() * sizeof(float));
    builder.AppendBytes(indices.data(), indices.size() * sizeof(uint32_t));
    scenePub->Publish(builder.Finish(), true);

    sentMeshes.insert(meshId);
    return meshId;
  }

  ext_render::PbrMaterialWire ExtractMaterial(const common::Material *meshMat,
                                              const sdf::Material *sdfMat,
                                              const std::string &meshPath,
                                              const std::string &sourceFilePath,
                                              uint8_t &outDoubleSided,
                                              uint8_t &outAlphaMode)
  {
    ext_render::PbrMaterialWire out{};
    outDoubleSided = 0;
    outAlphaMode = static_cast<uint8_t>(ext_render::AlphaMode::Opaque);

    const std::string meshDir =
        meshPath.empty() ? sourceFilePath : fs::path(meshPath).parent_path().string();

    // 1. Base values from embedded mesh material (Assimp / Collada / OBJ)
    if (meshMat)
    {
      const auto diff = meshMat->Diffuse();
      out.base_color[0] = diff.R();
      out.base_color[1] = diff.G();
      out.base_color[2] = diff.B();
      out.base_color[3] = static_cast<float>(1.0 - meshMat->Transparency());

      const auto emis = meshMat->Emissive();
      out.emissive[0] = emis.R();
      out.emissive[1] = emis.G();
      out.emissive[2] = emis.B();
      out.emissive[3] = 1.0f;

      if (meshMat->TwoSidedEnabled()) outDoubleSided = 1;
      if (meshMat->TextureAlphaEnabled())
      {
        outAlphaMode = static_cast<uint8_t>(ext_render::AlphaMode::Mask);
        out.alpha_cutoff = static_cast<float>(meshMat->AlphaThreshold());
      }

      if (auto texImg = meshMat->TextureData())
      {
        out.base_color_tex = EnsureTextureFromMemory(
            texImg, meshPath + "|tex|" + meshMat->TextureImage(),
            ext_render::TextureFormat::Rgba8Srgb);
      }
      else if (!meshMat->TextureImage().empty())
      {
        out.base_color_tex = EnsureTextureFromFile(
            meshMat->TextureImage(), meshDir, ext_render::TextureFormat::Rgba8Srgb);
      }

      if (const auto *pbr = meshMat->PbrMaterial())
      {
        out.metallic = static_cast<float>(pbr->Metalness());
        out.roughness = static_cast<float>(pbr->Roughness());
        if (!pbr->AlbedoMap().empty())
        {
          out.base_color_tex = EnsureTextureFromFile(
              pbr->AlbedoMap(), meshDir, ext_render::TextureFormat::Rgba8Srgb);
        }
        if (!pbr->NormalMap().empty())
        {
          out.normal_tex = EnsureTextureFromFile(
              pbr->NormalMap(), meshDir, ext_render::TextureFormat::Rgba8Unorm);
        }
        else if (auto nData = pbr->NormalMapData())
        {
          out.normal_tex = EnsureTextureFromMemory(
              nData, meshPath + "|norm|" + meshMat->Name(),
              ext_render::TextureFormat::Rgba8Unorm);
        }
        if (!pbr->RoughnessMap().empty() || !pbr->MetalnessMap().empty())
        {
          out.metallic_roughness_tex = EnsureMetallicRoughnessTexture(
              pbr->RoughnessMap(), pbr->MetalnessMap(), meshDir, out.roughness, out.metallic);
        }
        if (!pbr->AmbientOcclusionMap().empty())
        {
          out.occlusion_tex = EnsureTextureFromFile(
              pbr->AmbientOcclusionMap(), meshDir, ext_render::TextureFormat::Rgba8Unorm);
        }
        if (!pbr->EmissiveMap().empty())
        {
          out.emissive_tex = EnsureTextureFromFile(
              pbr->EmissiveMap(), meshDir, ext_render::TextureFormat::Rgba8Srgb);
        }
      }
    }

    // 2. Overlay SDF <material> overrides
    if (sdfMat)
    {
      const std::string matBase =
          sdfMat->FilePath().empty() ? sourceFilePath : sdfMat->FilePath();

      const auto diff = sdfMat->Diffuse();
      out.base_color[0] = diff.R();
      out.base_color[1] = diff.G();
      out.base_color[2] = diff.B();
      out.base_color[3] = diff.A();

      const auto emis = sdfMat->Emissive();
      out.emissive[0] = emis.R();
      out.emissive[1] = emis.G();
      out.emissive[2] = emis.B();
      out.emissive[3] = emis.A();

      if (sdfMat->DoubleSided()) outDoubleSided = 1;

      if (const auto *pbr = sdfMat->PbrMaterial())
      {
        if (const auto *wf = pbr->Workflow(sdf::PbrWorkflowType::METAL))
        {
          out.metallic = static_cast<float>(wf->Metalness());
          out.roughness = static_cast<float>(wf->Roughness());

          if (!wf->AlbedoMap().empty())
          {
            uint64_t tid = EnsureTextureFromFile(
                wf->AlbedoMap(), matBase, ext_render::TextureFormat::Rgba8Srgb);
            if (tid != 0)
            {
              out.base_color_tex = tid;
              // SDF defaults diffuse to (0.8, 0.8, 0.8) if not explicitly set; keep white if albedo map drives color
              if (out.base_color[0] < 0.01f && out.base_color[1] < 0.01f && out.base_color[2] < 0.01f)
              {
                out.base_color[0] = out.base_color[1] = out.base_color[2] = 1.0f;
              }
            }
          }
          if (!wf->NormalMap().empty())
          {
            uint64_t tid = EnsureTextureFromFile(
                wf->NormalMap(), matBase, ext_render::TextureFormat::Rgba8Unorm);
            if (tid != 0) out.normal_tex = tid;
          }
          if (!wf->RoughnessMap().empty() || !wf->MetalnessMap().empty())
          {
            uint64_t tid = EnsureMetallicRoughnessTexture(
                wf->RoughnessMap(), wf->MetalnessMap(), matBase, out.roughness, out.metallic);
            if (tid != 0)
            {
              out.metallic_roughness_tex = tid;
              // Bevy multiplies factor * texture; ensure non-zero factors when maps exist
              if (!wf->RoughnessMap().empty() && out.roughness <= 0.01f) out.roughness = 1.0f;
              if (!wf->MetalnessMap().empty() && out.metallic <= 0.01f) out.metallic = 1.0f;
            }
          }
          if (!wf->AmbientOcclusionMap().empty())
          {
            uint64_t tid = EnsureTextureFromFile(
                wf->AmbientOcclusionMap(), matBase, ext_render::TextureFormat::Rgba8Unorm);
            if (tid != 0) out.occlusion_tex = tid;
          }
          if (!wf->EmissiveMap().empty())
          {
            uint64_t tid = EnsureTextureFromFile(
                wf->EmissiveMap(), matBase, ext_render::TextureFormat::Rgba8Srgb);
            if (tid != 0) out.emissive_tex = tid;
          }
        }
      }
    }

    return out;
  }

  void SendWorldConfig(const EntityComponentManager &ecm)
  {
    if (!scenePub) return;
    ext_render::WorldConfigWire cfg{};
    cfg.ambient[0] = cfg.ambient[1] = cfg.ambient[2] = 0.4f;
    cfg.ambient[3] = 1.0f;
    cfg.background[0] = cfg.background[1] = cfg.background[2] = 0.22f;
    cfg.background[3] = 1.0f;
    cfg.has_sky = 1;
    cfg.sky_intensity = 1.0f;

    std::string worldSourceFile;
    ecm.Each<components::World, components::Scene>(
        [&](const Entity &we, const components::World *, const components::Scene *sceneComp) -> bool {
          const auto &s = sceneComp->Data();
          cfg.ambient[0] = s.Ambient().R();
          cfg.ambient[1] = s.Ambient().G();
          cfg.ambient[2] = s.Ambient().B();
          cfg.ambient[3] = s.Ambient().A();
          cfg.background[0] = s.Background().R();
          cfg.background[1] = s.Background().G();
          cfg.background[2] = s.Background().B();
          cfg.background[3] = s.Background().A();
          cfg.has_sky = (s.Sky() != nullptr) ? 1 : 0;
          worldSourceFile = FindSourceFilePath(we, ecm);
          return false;
        });

    if (hasConfigCameraPose)
    {
      cfg.has_camera_pose = 1;
      cfg.camera_pose = ToPoseWire(configCameraPose);
      cfg.camera_hfov = configCameraHfov;
    }

    std::string resolvedEnvMap;
    if (!configEnvMapUri.empty())
    {
      resolvedEnvMap = ResolveAssetPath(configEnvMapUri, worldSourceFile);
      cfg.env_map_len = static_cast<uint32_t>(resolvedEnvMap.size());
      cfg.sky_intensity = configEnvMapIntensity;
    }
    else if (hasConfigSkyIntensity)
    {
      cfg.sky_intensity = configSkyIntensity;
    }
    if (configDisableDefaultIbl ||
        (resolvedEnvMap.empty() && cfg.has_sky == 0 && hasConfigSkyIntensity &&
         configSkyIntensity <= 1e-4f))
    {
      cfg.flags |= ext_render::kWorldCfgNoDefaultIbl;
    }

    builder.Reset(ext_render::MsgType::WorldConfig, 1);
    builder.AppendPod(cfg);
    if (!resolvedEnvMap.empty())
    {
      builder.AppendString(resolvedEnvMap);
    }
    scenePub->Publish(builder.Finish(), true);
    worldConfigSent = true;
  }

  void SendLight(Entity entity, const sdf::Light &light, const EntityComponentManager &ecm)
  {
    if (!scenePub) return;
    ext_render::LightUpsertWire lw{};
    lw.entity_id = static_cast<uint64_t>(entity);
    switch (light.Type())
    {
      case sdf::LightType::DIRECTIONAL:
        lw.light_type = static_cast<uint8_t>(ext_render::LightType::Directional);
        break;
      case sdf::LightType::POINT:
        lw.light_type = static_cast<uint8_t>(ext_render::LightType::Point);
        break;
      case sdf::LightType::SPOT:
        lw.light_type = static_cast<uint8_t>(ext_render::LightType::Spot);
        break;
      default:
        return;
    }
    lw.cast_shadows = light.CastShadows() ? 1 : 0;
    lw.intensity = static_cast<float>(light.Intensity());

    math::Pose3d wp = worldPose(entity, ecm);
    if (wp == math::Pose3d::Zero) wp = light.RawPose();
    lw.pose = ToPoseWire(wp);

    lw.direction[0] = static_cast<float>(light.Direction().X());
    lw.direction[1] = static_cast<float>(light.Direction().Y());
    lw.direction[2] = static_cast<float>(light.Direction().Z());
    lw.range = static_cast<float>(light.AttenuationRange());
    lw.color[0] = light.Diffuse().R();
    lw.color[1] = light.Diffuse().G();
    lw.color[2] = light.Diffuse().B();
    lw.color[3] = light.Diffuse().A();
    lw.inner_angle = static_cast<float>(light.SpotInnerAngle().Radian());
    lw.outer_angle = static_cast<float>(light.SpotOuterAngle().Radian());
    lw.atten_constant = static_cast<float>(light.ConstantAttenuationFactor());
    lw.atten_linear = static_cast<float>(light.LinearAttenuationFactor());
    lw.atten_quadratic = static_cast<float>(light.QuadraticAttenuationFactor());

    builder.Reset(ext_render::MsgType::LightUpsert, 1);
    builder.AppendPod(lw);
    scenePub->Publish(builder.Finish(), true);
    sentLights.insert(entity);
  }

  void SendVisual(Entity entity,
                  const sdf::Geometry &geom,
                  const sdf::Material *sdfMat,
                  const EntityComponentManager &ecm)
  {
    if (!scenePub) return;
    const math::Pose3d wp = worldPose(entity, ecm);
    lastPoses[entity] = wp;

    bool castShadows = true;
    if (auto *cs = ecm.Component<components::CastShadows>(entity))
    {
      castShadows = cs->Data();
    }
    const std::string srcFile = FindSourceFilePath(entity, ecm);

    auto publishSimple = [&](ext_render::VisualKind kind, float p0, float p1, float p2, float p3) {
      ext_render::SpawnVisualWire sv{};
      sv.visual_id = static_cast<uint64_t>(entity) << 16;
      sv.parent_entity_id = static_cast<uint64_t>(entity);
      sv.kind = static_cast<uint8_t>(kind);
      sv.cast_shadows = castShadows ? 1 : 0;
      sv.parent_pose = ToPoseWire(wp);
      sv.local_pose = ToPoseWire(math::Pose3d::Zero);
      sv.params[0] = p0;
      sv.params[1] = p1;
      sv.params[2] = p2;
      sv.params[3] = p3;
      sv.material = ExtractMaterial(nullptr, sdfMat, "", srcFile, sv.double_sided, sv.alpha_mode);

      builder.Reset(ext_render::MsgType::SpawnVisual, 1);
      builder.AppendPod(sv);
      scenePub->Publish(builder.Finish(), true);
    };

    switch (geom.Type())
    {
      case sdf::GeometryType::BOX:
        if (auto *b = geom.BoxShape())
        {
          publishSimple(ext_render::VisualKind::Box,
                        static_cast<float>(b->Size().X()),
                        static_cast<float>(b->Size().Y()),
                        static_cast<float>(b->Size().Z()), 0.0f);
        }
        break;
      case sdf::GeometryType::SPHERE:
        if (auto *s = geom.SphereShape())
        {
          publishSimple(ext_render::VisualKind::Sphere,
                        static_cast<float>(s->Radius()), 0.0f, 0.0f, 0.0f);
        }
        break;
      case sdf::GeometryType::CYLINDER:
        if (auto *c = geom.CylinderShape())
        {
          publishSimple(ext_render::VisualKind::Cylinder,
                        static_cast<float>(c->Radius()),
                        static_cast<float>(c->Length()), 0.0f, 0.0f);
        }
        break;
      case sdf::GeometryType::CAPSULE:
        if (auto *c = geom.CapsuleShape())
        {
          publishSimple(ext_render::VisualKind::Capsule,
                        static_cast<float>(c->Radius()),
                        static_cast<float>(c->Length()), 0.0f, 0.0f);
        }
        break;
      case sdf::GeometryType::PLANE:
        if (auto *p = geom.PlaneShape())
        {
          publishSimple(ext_render::VisualKind::Plane,
                        static_cast<float>(p->Size().X()),
                        static_cast<float>(p->Size().Y()), 0.0f, 0.0f);
        }
        break;
      case sdf::GeometryType::CONE:
        if (auto *c = geom.ConeShape())
        {
          publishSimple(ext_render::VisualKind::Cone,
                        static_cast<float>(c->Radius()),
                        static_cast<float>(c->Length()), 0.0f, 0.0f);
        }
        break;
      case sdf::GeometryType::ELLIPSOID:
        if (auto *el = geom.EllipsoidShape())
        {
          publishSimple(ext_render::VisualKind::Ellipsoid,
                        static_cast<float>(el->Radii().X()),
                        static_cast<float>(el->Radii().Y()),
                        static_cast<float>(el->Radii().Z()), 0.0f);
        }
        break;
      case sdf::GeometryType::MESH:
      {
        const auto *m = geom.MeshShape();
        if (!m) break;
        const std::string uri = m->Uri();
        const std::string meshBase = m->FilePath().empty() ? srcFile : m->FilePath();
        const std::string resolved = ResolveAssetPath(uri, meshBase);
        const auto sc = m->Scale();

        // Hybrid strategy: pass resolved .glb/.gltf directly to Bevy's native glTF PBR loader!
        if (IsGltfFile(resolved) && fs::exists(resolved) && m->Submesh().empty())
        {
          ext_render::SpawnVisualWire sv{};
          sv.visual_id = static_cast<uint64_t>(entity) << 16;
          sv.parent_entity_id = static_cast<uint64_t>(entity);
          sv.kind = static_cast<uint8_t>(ext_render::VisualKind::GltfUri);
          sv.cast_shadows = castShadows ? 1 : 0;
          sv.uri_len = static_cast<uint32_t>(resolved.size());
          sv.parent_pose = ToPoseWire(wp);
          sv.local_pose = ToPoseWire(math::Pose3d::Zero);
          sv.params[0] = static_cast<float>(sc.X());
          sv.params[1] = static_cast<float>(sc.Y());
          sv.params[2] = static_cast<float>(sc.Z());
          sv.params[3] = 0.0f;

          builder.Reset(ext_render::MsgType::SpawnVisual, 1);
          builder.AppendPod(sv);
          builder.AppendString(resolved);
          scenePub->Publish(builder.Finish(), true);
          break;
        }

        // Otherwise load via gz-common MeshManager (.dae, .obj, .stl, or submesh-filtered glTF)
        // and stream raw vertices/normals/UVs/indices + PBR textures over Zenoh SHM!
        auto *meshMgr = common::MeshManager::Instance();
        const common::Mesh *mesh = meshMgr->Load(resolved);
        if (!mesh)
        {
          gzwarn << "[ExternalRendererSystem] MeshManager failed to load: " << resolved << std::endl;
          break;
        }

        const std::string filterSub = m->Submesh();
        const unsigned int subCount = mesh->SubMeshCount();
        for (unsigned int i = 0; i < subCount; ++i)
        {
          auto subWeak = mesh->SubMeshByIndex(i);
          auto sub = subWeak.lock();
          if (!sub) continue;
          if (!filterSub.empty() && sub->Name() != filterSub) continue;

          const std::string meshKey = resolved + "#" + std::to_string(i) + "#" + sub->Name();
          const uint64_t meshId = EnsureSubMesh(meshKey, *sub);
          if (meshId == 0) continue;

          const common::Material *subMat = nullptr;
          if (auto matIdx = sub->GetMaterialIndex())
          {
            subMat = mesh->MaterialByIndex(*matIdx).get();
          }

          ext_render::SpawnVisualWire sv{};
          sv.visual_id = (static_cast<uint64_t>(entity) << 16) | static_cast<uint64_t>(i & 0xFFFFu);
          sv.parent_entity_id = static_cast<uint64_t>(entity);
          sv.kind = static_cast<uint8_t>(ext_render::VisualKind::StreamedMesh);
          sv.cast_shadows = castShadows ? 1 : 0;
          sv.parent_pose = ToPoseWire(wp);
          sv.local_pose = ToPoseWire(math::Pose3d::Zero);
          sv.params[0] = static_cast<float>(sc.X());
          sv.params[1] = static_cast<float>(sc.Y());
          sv.params[2] = static_cast<float>(sc.Z());
          sv.params[3] = 0.0f;
          sv.mesh_id = meshId;
          sv.material = ExtractMaterial(
              subMat, sdfMat, resolved, meshBase, sv.double_sided, sv.alpha_mode);

          builder.Reset(ext_render::MsgType::SpawnVisual, 1);
          builder.AppendPod(sv);
          scenePub->Publish(builder.Finish(), true);
        }
        break;
      }
      default:
        break;
    }

    sentVisuals.insert(entity);
  }

  static void SetStamp(msgs::Header *hdr, double simTimeSec)
  {
    if (!hdr) return;
    double secWhole = std::floor(simTimeSec);
    int64_t sec = static_cast<int64_t>(secWhole);
    int32_t nsec = static_cast<int32_t>(std::llround((simTimeSec - secWhole) * 1e9));
    if (nsec >= 1000000000)
    {
      sec += 1;
      nsec -= 1000000000;
    }
    else if (nsec < 0)
    {
      sec -= 1;
      nsec += 1000000000;
    }
    hdr->mutable_stamp()->set_sec(sec);
    hdr->mutable_stamp()->set_nsec(nsec);
  }

  static void SetFrameId(msgs::Header *hdr, const std::string &frameId)
  {
    if (!hdr) return;
    for (int i = 0; i < hdr->data_size(); ++i)
    {
      if (hdr->data(i).key() == "frame_id")
      {
        hdr->mutable_data(i)->clear_value();
        hdr->mutable_data(i)->add_value(frameId);
        return;
      }
    }
    auto *d = hdr->add_data();
    d->set_key("frame_id");
    d->add_value(frameId);
  }

  static std::string ResolveSensorTopic(Entity entity,
                                        const sdf::Sensor &sdfSensor,
                                        const EntityComponentManager &ecm)
  {
    std::string topic = sdfSensor.Topic();
    if (topic.empty())
    {
      topic = scopedName(entity, ecm, "/", false);
    }
    return transport::TopicUtils::AsValidTopic(topic);
  }

  void SendSensorUpsert(const SensorEntry &entry)
  {
    if (!scenePub) return;
    builder.Reset(ext_render::MsgType::SensorUpsert, 1);
    builder.AppendPod(entry.config);
    scenePub->Publish(builder.Finish(), false);
  }

  void RegisterRgbdCamera(Entity entity,
                          const sdf::Sensor &sdfSensor,
                          const EntityComponentManager &ecm)
  {
    const sdf::Camera *cam = sdfSensor.CameraSensor();
    if (!cam) return;
    const uint32_t w = cam->ImageWidth();
    const uint32_t h = cam->ImageHeight();
    if (w == 0 || h == 0) return;

    std::lock_guard<std::mutex> lk(sensorMtx);
    auto it = sensors.find(entity);
    if (it != sensors.end())
    {
      it->second->config.pose = ToPoseWire(worldPose(entity, ecm));
      SendSensorUpsert(*it->second);
      return;
    }

    auto entry = std::make_unique<SensorEntry>();
    entry->entity = entity;
    entry->kind = ext_render::SensorKind::RgbdCamera;
    entry->topic = ResolveSensorTopic(entity, sdfSensor, ecm);
    entry->infoTopic = !cam->CameraInfoTopic().empty()
        ? transport::TopicUtils::AsValidTopic(cam->CameraInfoTopic())
        : transport::TopicUtils::AsValidTopic(entry->topic + "/camera_info");
    entry->frameId = scopedName(entity, ecm, "::", false);
    const double rate = sdfSensor.UpdateRate() > 0.0 ? sdfSensor.UpdateRate() : 30.0;
    entry->periodSec = 1.0 / rate;

    auto &cfg = entry->config;
    cfg.entity_id = static_cast<uint64_t>(entity);
    cfg.kind = static_cast<uint8_t>(ext_render::SensorKind::RgbdCamera);
    cfg.enabled = 1;
    cfg.pose = ToPoseWire(worldPose(entity, ecm));
    cfg.update_rate = static_cast<float>(rate);
    cfg.width = w;
    cfg.height = h;
    cfg.hfov = static_cast<float>(cam->HorizontalFov().Radian());
    cfg.near_clip = static_cast<float>(cam->NearClip());
    cfg.far_clip = static_cast<float>(cam->FarClip());
    cfg.depth_near = (cam->HasDepthCamera() && cam->HasDepthNearClip())
        ? static_cast<float>(cam->DepthNearClip())
        : 0.0f;
    cfg.depth_far = (cam->HasDepthCamera() && cam->HasDepthFarClip())
        ? static_cast<float>(cam->DepthFarClip())
        : 0.0f;
    cfg.output_mask = ext_render::kSensorOutRgb | ext_render::kSensorOutDepth;

    // Advertise exact Gazebo RgbdCameraSensor topics
    entry->imagePub = gzNode.Advertise<msgs::Image>(entry->topic + "/image");
    entry->depthPub = gzNode.Advertise<msgs::Image>(entry->topic + "/depth_image");
    entry->pointPub = gzNode.Advertise<msgs::PointCloudPacked>(entry->topic + "/points");
    entry->infoPub = gzNode.Advertise<msgs::CameraInfo>(entry->infoTopic);

    // Pre-initialize CameraInfo template
    const double fx = static_cast<double>(w) / (2.0 * std::tan(cfg.hfov * 0.5));
    const double fy = fx;
    const double cx = static_cast<double>(w) * 0.5;
    const double cy = static_cast<double>(h) * 0.5;
    entry->infoMsg.set_width(w);
    entry->infoMsg.set_height(h);
    auto *intr = entry->infoMsg.mutable_intrinsics();
    for (double v : {fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0}) intr->add_k(v);
    auto *proj = entry->infoMsg.mutable_projection();
    for (double v : {fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0}) proj->add_p(v);
    for (double v : {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0})
      entry->infoMsg.add_rectification_matrix(v);
    SetFrameId(entry->infoMsg.mutable_header(), entry->frameId);

    // Pre-initialize RGB-D PointCloudPacked template (xyz + rgb)
    msgs::InitPointCloudPacked(entry->rgbdCloudMsg, entry->frameId, true,
        {{"xyz", msgs::PointCloudPacked::Field::FLOAT32},
         {"rgb", msgs::PointCloudPacked::Field::FLOAT32}});
    entry->rgbdCloudMsg.set_width(w);
    entry->rgbdCloudMsg.set_height(h);
    entry->rgbdCloudMsg.set_row_step(entry->rgbdCloudMsg.point_step() * w);

    SendSensorUpsert(*entry);
    gzmsg << "[ExternalRendererSystem] Registered RGB-D sensor '" << sdfSensor.Name()
          << "' (" << w << "x" << h << " @ " << rate << " Hz) on "
          << entry->topic << "/{image,depth_image,points,camera_info}" << std::endl;
    sensors[entity] = std::move(entry);
  }

  void RegisterGpuLidar(Entity entity,
                        const sdf::Sensor &sdfSensor,
                        const EntityComponentManager &ecm)
  {
    const sdf::Lidar *lidar = sdfSensor.LidarSensor();
    if (!lidar) return;
    const uint32_t hCount = std::max(1u, lidar->HorizontalScanSamples());
    const uint32_t vCount = std::max(1u, lidar->VerticalScanSamples());

    std::lock_guard<std::mutex> lk(sensorMtx);
    auto it = sensors.find(entity);
    if (it != sensors.end())
    {
      it->second->config.pose = ToPoseWire(worldPose(entity, ecm));
      SendSensorUpsert(*it->second);
      return;
    }

    auto entry = std::make_unique<SensorEntry>();
    entry->entity = entity;
    entry->kind = ext_render::SensorKind::GpuLidar;
    entry->topic = ResolveSensorTopic(entity, sdfSensor, ecm);
    entry->frameId = scopedName(entity, ecm, "::", false);
    const double rate = sdfSensor.UpdateRate() > 0.0 ? sdfSensor.UpdateRate() : 10.0;
    entry->periodSec = 1.0 / rate;

    auto &cfg = entry->config;
    cfg.entity_id = static_cast<uint64_t>(entity);
    cfg.kind = static_cast<uint8_t>(ext_render::SensorKind::GpuLidar);
    cfg.enabled = 1;
    cfg.pose = ToPoseWire(worldPose(entity, ecm));
    cfg.update_rate = static_cast<float>(rate);
    cfg.width = hCount;
    cfg.height = vCount;
    cfg.near_clip = static_cast<float>(lidar->RangeMin());
    cfg.far_clip = static_cast<float>(lidar->RangeMax());
    cfg.h_angle_min = static_cast<float>(lidar->HorizontalScanMinAngle().Radian());
    cfg.h_angle_max = static_cast<float>(lidar->HorizontalScanMaxAngle().Radian());
    cfg.v_angle_min = static_cast<float>(lidar->VerticalScanMinAngle().Radian());
    cfg.v_angle_max = static_cast<float>(lidar->VerticalScanMaxAngle().Radian());
    cfg.output_mask = ext_render::kSensorOutDepth;

    // Advertise exact Gazebo GpuLidarSensor topics
    entry->scanPub = gzNode.Advertise<msgs::LaserScan>(entry->topic);
    entry->pointPub = gzNode.Advertise<msgs::PointCloudPacked>(entry->topic + "/points");

    // Pre-initialize LaserScan template
    const double hStep = hCount > 1
        ? (cfg.h_angle_max - cfg.h_angle_min) / static_cast<double>(hCount - 1)
        : 0.0;
    const double vStep = vCount > 1
        ? (cfg.v_angle_max - cfg.v_angle_min) / static_cast<double>(vCount - 1)
        : 0.0;
    entry->scanMsg.set_frame(entry->frameId);
    entry->scanMsg.set_angle_min(cfg.h_angle_min);
    entry->scanMsg.set_angle_max(cfg.h_angle_max);
    entry->scanMsg.set_angle_step(hStep);
    entry->scanMsg.set_count(hCount);
    entry->scanMsg.set_vertical_angle_min(cfg.v_angle_min);
    entry->scanMsg.set_vertical_angle_max(cfg.v_angle_max);
    entry->scanMsg.set_vertical_angle_step(vStep);
    entry->scanMsg.set_vertical_count(vCount);
    entry->scanMsg.set_range_min(cfg.near_clip);
    entry->scanMsg.set_range_max(cfg.far_clip);
    SetFrameId(entry->scanMsg.mutable_header(), entry->frameId);

    // Pre-initialize Lidar PointCloudPacked template (xyz + intensity + ring)
    msgs::InitPointCloudPacked(entry->lidarCloudMsg, entry->frameId, false,
        {{"xyz", msgs::PointCloudPacked::Field::FLOAT32},
         {"intensity", msgs::PointCloudPacked::Field::FLOAT32},
         {"ring", msgs::PointCloudPacked::Field::UINT16}});
    entry->lidarCloudMsg.set_width(hCount);
    entry->lidarCloudMsg.set_height(vCount);
    entry->lidarCloudMsg.set_row_step(entry->lidarCloudMsg.point_step() * hCount);

    SendSensorUpsert(*entry);
    gzmsg << "[ExternalRendererSystem] Registered GPU Lidar sensor '" << sdfSensor.Name()
          << "' (" << hCount << "x" << vCount << " @ " << rate << " Hz) on "
          << entry->topic << " (+ /points)" << std::endl;
    sensors[entity] = std::move(entry);
  }

  void OnSensorData(const uint8_t *data, size_t len, bool /*is_shm*/)
  {
    if (len < sizeof(ext_render::MsgHeader) + sizeof(ext_render::SensorDataWire)) return;
    ext_render::MsgHeader hdr{};
    std::memcpy(&hdr, data, sizeof(hdr));
    if (hdr.magic != ext_render::kProtocolMagic ||
        hdr.msg_type != static_cast<uint16_t>(ext_render::MsgType::SensorData))
      return;

    ext_render::SensorDataWire sd{};
    std::memcpy(&sd, data + sizeof(hdr), sizeof(sd));
    const size_t baseOff = sizeof(hdr) + sizeof(sd);
    const size_t totalNeeded = baseOff + sd.rgb_bytes + sd.depth_bytes + sd.intensity_bytes;
    if (len < totalNeeded) return;

    const uint8_t *rgbPtr = (sd.has_rgb && sd.rgb_bytes > 0) ? (data + baseOff) : nullptr;
    const uint8_t *depthBytesPtr = (sd.has_depth && sd.depth_bytes > 0)
        ? (data + baseOff + sd.rgb_bytes)
        : nullptr;
    const uint8_t *intBytesPtr = (sd.has_intensity && sd.intensity_bytes > 0)
        ? (data + baseOff + sd.rgb_bytes + sd.depth_bytes)
        : nullptr;

    rendererConnected.store(true, std::memory_order_release);

    std::unique_lock<std::mutex> lk(sensorMtx);
    auto it = sensors.find(static_cast<Entity>(sd.entity_id));
    if (it == sensors.end()) return;
    SensorEntry &entry = *it->second;

    const auto now = std::chrono::steady_clock::now();
    const double rttMs = std::chrono::duration<double, std::milli>(
        now - entry.triggerWallTime).count();
    entry.framesReceived += 1;
    entry.sumRenderMs += sd.render_ms;
    entry.sumRttMs += rttMs;
    if (logSensorStats && (entry.framesReceived <= 3 || entry.framesReceived % 20 == 0))
    {
      gzmsg << "[ExtSensorStats] topic=" << entry.topic
            << " kind=" << (entry.kind == ext_render::SensorKind::RgbdCamera ? "rgbd" : "lidar")
            << " seq=" << sd.seq
            << " render_ms=" << sd.render_ms
            << " rtt_ms=" << rttMs << std::endl;
    }

    const uint32_t w = sd.width;
    const uint32_t h = sd.height;
    const size_t count = static_cast<size_t>(w) * h;

    if (entry.kind == ext_render::SensorKind::RgbdCamera)
    {
      if (entry.infoPub && entry.infoPub.HasConnections())
      {
        SetStamp(entry.infoMsg.mutable_header(), sd.sim_time);
        entry.infoPub.Publish(entry.infoMsg);
      }

      if (rgbPtr && sd.rgb_bytes >= count * 3 &&
          entry.imagePub && entry.imagePub.HasConnections())
      {
        msgs::Image msg;
        msg.set_width(w);
        msg.set_height(h);
        msg.set_step(w * 3);
        msg.set_pixel_format_type(msgs::PixelFormatType::RGB_INT8);
        SetStamp(msg.mutable_header(), sd.sim_time);
        SetFrameId(msg.mutable_header(), entry.frameId);
        msg.set_data(rgbPtr, count * 3);
        entry.imagePub.Publish(msg);
      }

      if (depthBytesPtr && sd.depth_bytes >= count * sizeof(float))
      {
        if (entry.depthPub && entry.depthPub.HasConnections())
        {
          msgs::Image msg;
          msg.set_width(w);
          msg.set_height(h);
          msg.set_step(w * sizeof(float));
          msg.set_pixel_format_type(msgs::PixelFormatType::R_FLOAT32);
          SetStamp(msg.mutable_header(), sd.sim_time);
          SetFrameId(msg.mutable_header(), entry.frameId);
          msg.set_data(depthBytesPtr, count * sizeof(float));
          entry.depthPub.Publish(msg);
        }

        if (rgbPtr && sd.rgb_bytes >= count * 3 &&
            entry.pointPub && entry.pointPub.HasConnections())
        {
          // Fill RGB-D PointCloudPacked matching gz-sensors PointCloudUtil::FillMsg
          auto &pmsg = entry.rgbdCloudMsg;
          SetStamp(pmsg.mutable_header(), sd.sim_time);
          std::string *buf = pmsg.mutable_data();
          buf->resize(static_cast<size_t>(pmsg.row_step()) * h);
          char *dst = buf->data();
          const uint32_t pstep = pmsg.point_step();
          const uint32_t offX = pmsg.field(0).offset();
          const uint32_t offY = pmsg.field(1).offset();
          const uint32_t offZ = pmsg.field(2).offset();
          const uint32_t offRgb = pmsg.field(3).offset();
          const double fl = static_cast<double>(w) /
              (2.0 * std::tan(static_cast<double>(entry.config.hfov) * 0.5));
          const double invFl = (fl > 0.0) ? (1.0 / fl) : 0.0;
          bool isDense = true;
          for (uint32_t j = 0; j < h; ++j)
          {
            const float tanP = (h > 1)
                ? static_cast<float>((static_cast<double>(h - j - 1) - 0.5 * (h - 1)) * invFl)
                : 0.0f;
            for (uint32_t i = 0; i < w; ++i)
            {
              float d = 0.0f;
              std::memcpy(&d, depthBytesPtr + (static_cast<size_t>(j) * w + i) * sizeof(float), sizeof(float));
              if (isDense && (std::isnan(d) || std::isinf(d))) isDense = false;
              const float tanY = (w > 1)
                  ? static_cast<float>((0.5 * (w - 1) - static_cast<double>(i)) * invFl)
                  : 0.0f;
              const float x = d;
              const float y = d * tanY;
              const float z = d * tanP;
              std::memcpy(dst + offX, &x, 4);
              std::memcpy(dst + offY, &y, 4);
              std::memcpy(dst + offZ, &z, 4);
              const size_t rgbOff = (static_cast<size_t>(j) * w + i) * 3;
              dst[offRgb + 0] = static_cast<char>(rgbPtr[rgbOff + 2]);
              dst[offRgb + 1] = static_cast<char>(rgbPtr[rgbOff + 1]);
              dst[offRgb + 2] = static_cast<char>(rgbPtr[rgbOff + 0]);
              dst[offRgb + 3] = static_cast<char>(0xFF);
              dst += pstep;
            }
          }
          pmsg.set_is_dense(isDense);
          entry.pointPub.Publish(pmsg);
        }
      }
    }
    else if (entry.kind == ext_render::SensorKind::GpuLidar &&
             depthBytesPtr && sd.depth_bytes >= count * sizeof(float))
    {
      if (entry.scanPub && entry.scanPub.HasConnections())
      {
        auto &smsg = entry.scanMsg;
        SetStamp(smsg.mutable_header(), sd.sim_time);
        msgs::Set(smsg.mutable_world_pose(), entry.lastTriggerPose);
        if (static_cast<size_t>(smsg.ranges_size()) != count)
        {
          smsg.clear_ranges();
          smsg.clear_intensities();
          smsg.mutable_ranges()->Resize(static_cast<int>(count), 0.0);
          smsg.mutable_intensities()->Resize(static_cast<int>(count), 0.0);
        }
        auto *ranges = smsg.mutable_ranges()->mutable_data();
        auto *intens = smsg.mutable_intensities()->mutable_data();
        for (size_t idx = 0; idx < count; ++idx)
        {
          float r = 0.0f;
          std::memcpy(&r, depthBytesPtr + idx * sizeof(float), sizeof(float));
          ranges[idx] = static_cast<double>(r);
          float iv = 0.0f;
          if (intBytesPtr && sd.intensity_bytes >= (idx + 1) * sizeof(float))
          {
            std::memcpy(&iv, intBytesPtr + idx * sizeof(float), sizeof(float));
          }
          intens[idx] = static_cast<double>(iv);
        }
        entry.scanPub.Publish(smsg);
      }

      if (entry.pointPub && entry.pointPub.HasConnections())
      {
        auto &pmsg = entry.lidarCloudMsg;
        SetStamp(pmsg.mutable_header(), sd.sim_time);
        std::string *buf = pmsg.mutable_data();
        buf->resize(static_cast<size_t>(pmsg.row_step()) * h);
        char *dst = buf->data();
        const uint32_t pstep = pmsg.point_step();
        const uint32_t offX = pmsg.field(0).offset();
        const uint32_t offY = pmsg.field(1).offset();
        const uint32_t offZ = pmsg.field(2).offset();
        const uint32_t offInt = pmsg.field(3).offset();
        const uint32_t offRing = pmsg.field(4).offset();
        const double hStep = w > 1
            ? (entry.config.h_angle_max - entry.config.h_angle_min) / static_cast<double>(w - 1)
            : 0.0;
        const double vStep = h > 1
            ? (entry.config.v_angle_max - entry.config.v_angle_min) / static_cast<double>(h - 1)
            : 0.0;
        bool isDense = true;
        for (uint32_t j = 0; j < h; ++j)
        {
          const double inc = entry.config.v_angle_min + j * vStep;
          const double cosInc = std::cos(inc);
          const double sinInc = std::sin(inc);
          const uint16_t ring = static_cast<uint16_t>(j);
          for (uint32_t i = 0; i < w; ++i)
          {
            const size_t idx = static_cast<size_t>(j) * w + i;
            float r = 0.0f;
            std::memcpy(&r, depthBytesPtr + idx * sizeof(float), sizeof(float));
            if (isDense && (std::isnan(r) || std::isinf(r))) isDense = false;
            const double az = entry.config.h_angle_min + i * hStep;
            const float x = static_cast<float>(r * cosInc * std::cos(az));
            const float y = static_cast<float>(r * cosInc * std::sin(az));
            const float z = static_cast<float>(r * sinInc);
            float iv = 0.0f;
            if (intBytesPtr && sd.intensity_bytes >= (idx + 1) * sizeof(float))
            {
              std::memcpy(&iv, intBytesPtr + idx * sizeof(float), sizeof(float));
            }
            std::memcpy(dst + offX, &x, 4);
            std::memcpy(dst + offY, &y, 4);
            std::memcpy(dst + offZ, &z, 4);
            std::memcpy(dst + offInt, &iv, 4);
            std::memcpy(dst + offRing, &ring, 2);
            dst += pstep;
          }
        }
        pmsg.set_is_dense(isDense);
        entry.pointPub.Publish(pmsg);
      }
    }

    if (sd.seq >= entry.lastCompletedSeq)
    {
      entry.lastCompletedSeq = sd.seq;
    }
    if (entry.inFlightSeq == sd.seq)
    {
      entry.inFlightSeq = 0;
    }
    lk.unlock();
    sensorCv.notify_all();
  }

  void FlushDirtyTransforms(double simTimeSec, const EntityComponentManager &ecm)
  {
    std::vector<ext_render::TransformItemWire> dirty;
    for (Entity e : sentVisuals)
    {
      const math::Pose3d wp = worldPose(e, ecm);
      auto it = lastPoses.find(e);
      if (it == lastPoses.end() || PoseChanged(wp, it->second))
      {
        lastPoses[e] = wp;
        ext_render::TransformItemWire item{};
        item.entity_id = static_cast<uint64_t>(e);
        item.pose = ToPoseWire(wp);
        dirty.push_back(item);
      }
    }
    if (!dirty.empty())
    {
      ext_render::TransformBatchHeaderWire bh{};
      bh.sim_time = simTimeSec;
      builder.Reset(ext_render::MsgType::TransformBatch, static_cast<uint32_t>(dirty.size()));
      builder.AppendPod(bh);
      builder.AppendBytes(dirty.data(), dirty.size() * sizeof(ext_render::TransformItemWire));
      scenePub->Publish(builder.Finish(), true);
    }
  }

  void TriggerDueSensors(const UpdateInfo &info, const EntityComponentManager &ecm)
  {
    if (!sensorTrigPub || sensors.empty()) return;
    const double simTimeSec = std::chrono::duration<double>(info.simTime).count();

    // Brief one-time wait before the first synchronous sensor batch so a
    // concurrently starting renderer has a chance to send its SnapshotRequest
    // (if the renderer started first, it already received the initial snapshot).
    if (syncSensors && !rendererConnected.load(std::memory_order_acquire) && !initialConnectWaitDone)
    {
      initialConnectWaitDone = true;
      const auto deadline = std::chrono::steady_clock::now() +
          std::chrono::milliseconds(300);
      while (!rendererConnected.load(std::memory_order_acquire) &&
             std::chrono::steady_clock::now() < deadline)
      {
        if (snapshotRequested.exchange(false, std::memory_order_acq_rel))
        {
          SendFullSnapshot(ecm);
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
    }

    std::vector<std::pair<Entity, uint64_t>> triggered;
    bool flushedTransforms = false;

    {
      std::lock_guard<std::mutex> lk(sensorMtx);
      if (lastTriggerSimTimeSec >= 0.0 && simTimeSec + 1e-6 < lastTriggerSimTimeSec)
      {
        // Simulation time moved backwards (e.g. world reset); re-anchor schedules.
        for (auto &[_, entryPtr] : sensors)
        {
          entryPtr->nextTriggerSimTime = -1.0;
        }
      }
      lastTriggerSimTimeSec = simTimeSec;

      for (auto &[entity, entryPtr] : sensors)
      {
        SensorEntry &entry = *entryPtr;
        if (entry.nextTriggerSimTime >= 0.0 && simTimeSec + 1e-6 < entry.nextTriggerSimTime)
        {
          continue;
        }

        uint32_t outMask = 0;
        if (entry.kind == ext_render::SensorKind::RgbdCamera)
        {
          const bool hasPts = entry.pointPub && entry.pointPub.HasConnections();
          const bool hasRgb = (entry.imagePub && entry.imagePub.HasConnections()) || hasPts;
          const bool hasDepth = (entry.depthPub && entry.depthPub.HasConnections()) || hasPts;
          const bool hasInfo = entry.infoPub && entry.infoPub.HasConnections();
          if (hasRgb) outMask |= ext_render::kSensorOutRgb;
          if (hasDepth) outMask |= ext_render::kSensorOutDepth;
          if (outMask == 0)
          {
            if (hasInfo)
            {
              SetStamp(entry.infoMsg.mutable_header(), simTimeSec);
              entry.infoPub.Publish(entry.infoMsg);
              AdvanceNextTrigger(entry, simTimeSec);
            }
            continue;
          }
        }
        else if (entry.kind == ext_render::SensorKind::GpuLidar)
        {
          const bool hasScan = entry.scanPub && entry.scanPub.HasConnections();
          const bool hasPts = entry.pointPub && entry.pointPub.HasConnections();
          if (!hasScan && !hasPts) continue;
          outMask |= ext_render::kSensorOutDepth;
        }

        // In async mode, skip if a frame for this sensor is already in flight
        if (!syncSensors && entry.inFlightSeq != 0)
        {
          const auto elapsed = std::chrono::steady_clock::now() - entry.triggerWallTime;
          if (elapsed < std::chrono::milliseconds(2000))
          {
            continue;
          }
        }

        if (!flushedTransforms)
        {
          FlushDirtyTransforms(simTimeSec, ecm);
          flushedTransforms = true;
        }

        const math::Pose3d wp = worldPose(entity, ecm);
        const uint64_t seq = entry.nextSeq++;
        entry.inFlightSeq = seq;
        entry.lastTriggerPose = wp;
        entry.triggerWallTime = std::chrono::steady_clock::now();
        AdvanceNextTrigger(entry, simTimeSec);

        ext_render::SensorTriggerWire trig{};
        trig.entity_id = static_cast<uint64_t>(entity);
        trig.seq = seq;
        trig.sim_time = simTimeSec;
        trig.pose = ToPoseWire(wp);
        trig.output_mask = outMask;

        trigBuilder.Reset(ext_render::MsgType::SensorTrigger, 1);
        trigBuilder.AppendPod(trig);
        sensorTrigPub->Publish(trigBuilder.Finish(), false);
        triggered.emplace_back(entity, seq);
      }
    }

    if (syncSensors && !triggered.empty())
    {
      const auto deadline = std::chrono::steady_clock::now() +
          std::chrono::milliseconds(syncSensorTimeoutMs);
      std::unique_lock<std::mutex> lk(sensorMtx);
      sensorCv.wait_until(lk, deadline, [&]() {
        if (snapshotRequested.load(std::memory_order_acquire))
        {
          return true;
        }
        for (const auto &[e, seq] : triggered)
        {
          auto it = sensors.find(e);
          if (it != sensors.end() && it->second->lastCompletedSeq < seq)
          {
            return false;
          }
        }
        return true;
      });
    }
  }

  void SendFullSnapshot(const EntityComponentManager &ecm)
  {
    if (!scenePub) return;
    sentTextures.clear();
    sentMeshes.clear();
    sentVisuals.clear();
    sentLights.clear();
    lastPoses.clear();

    builder.Reset(ext_render::MsgType::ClearWorld, 0);
    scenePub->Publish(builder.Finish(), false);

    SendWorldConfig(ecm);

    // Lights (standard SDF directional/point/spot)
    ecm.Each<components::Light>(
        [&](const Entity &e, const components::Light *lightComp) -> bool {
          SendLight(e, lightComp->Data(), ecm);
          return true;
        });

    // Optional rectangular area lights configured on ExternalRendererSystem (<area_light> / <rect_light>)
    for (const auto &rl : configRectLights)
    {
      ext_render::LightUpsertWire lw{};
      lw.entity_id = rl.id;
      lw.light_type = static_cast<uint8_t>(ext_render::LightType::Rect);
      lw.cast_shadows = rl.castShadows ? 1 : 0;
      lw.spread_mrad = rl.spread > 0.0f
          ? static_cast<uint16_t>(std::clamp(std::lround(rl.spread * 1000.0f), 1L, 3142L))
          : 0u;
      lw.intensity = rl.intensity;
      lw.pose = ToPoseWire(rl.pose);
      lw.direction[0] = 0.0f;
      lw.direction[1] = 0.0f;
      lw.direction[2] = -1.0f;
      lw.range = rl.range;
      lw.color[0] = rl.color[0];
      lw.color[1] = rl.color[1];
      lw.color[2] = rl.color[2];
      lw.color[3] = 1.0f;
      // For LightType::Rect, inner_angle carries width and outer_angle carries height (meters)
      lw.inner_angle = rl.width;
      lw.outer_angle = rl.height;

      builder.Reset(ext_render::MsgType::LightUpsert, 1);
      builder.AppendPod(lw);
      scenePub->Publish(builder.Finish(), true);
    }

    // Visuals
    ecm.Each<components::Visual, components::Geometry>(
        [&](const Entity &e,
            const components::Visual *,
            const components::Geometry *geomComp) -> bool {
          const auto *matComp = ecm.Component<components::Material>(e);
          const sdf::Material *sdfMat = matComp ? &matComp->Data() : nullptr;
          SendVisual(e, geomComp->Data(), sdfMat, ecm);
          return true;
        });

    // Sensors (RGB-D cameras & GPU lidars)
    ecm.Each<components::RgbdCamera>(
        [&](const Entity &e, const components::RgbdCamera *rgbd) -> bool {
          RegisterRgbdCamera(e, rgbd->Data(), ecm);
          return true;
        });
    ecm.Each<components::GpuLidar>(
        [&](const Entity &e, const components::GpuLidar *lidar) -> bool {
          RegisterGpuLidar(e, lidar->Data(), ecm);
          return true;
        });

    gzmsg << "[ExternalRendererSystem] Sent snapshot: " << sentVisuals.size()
          << " visuals, " << sentLights.size() << " sdf lights, "
          << configRectLights.size() << " area lights, " << sensors.size() << " sensors, "
          << sentMeshes.size() << " streamed submeshes, " << sentTextures.size()
          << " streamed textures (SHM=" << (zenoh.HasShm() ? "on" : "off") << ")" << std::endl;
  }
};

ExternalRendererSystem::ExternalRendererSystem()
    : dataPtr(std::make_unique<ExternalRendererSystemPrivate>())
{
}

ExternalRendererSystem::~ExternalRendererSystem()
{
  if (this->dataPtr)
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->sensorMtx);
    for (const auto &[e, s] : this->dataPtr->sensors)
    {
      if (s->framesReceived > 0)
      {
        gzmsg << "[ExtSensorSummary] topic=" << s->topic
              << " kind=" << (s->kind == ext_render::SensorKind::RgbdCamera ? "rgbd" : "lidar")
              << " frames=" << s->framesReceived
              << " avg_render_ms=" << (s->sumRenderMs / s->framesReceived)
              << " avg_rtt_ms=" << (s->sumRttMs / s->framesReceived) << std::endl;
      }
    }
  }
}

void ExternalRendererSystem::Configure(const Entity & /*_entity*/,
                                       const std::shared_ptr<const sdf::Element> &_sdf,
                                       EntityComponentManager & /*_ecm*/,
                                       EventManager & /*_eventMgr*/)
{
  this->dataPtr->sessionName = ext_render::DefaultSessionName();
  this->dataPtr->zenohEndpoint = ext_render::DefaultZenohEndpoint();

  if (_sdf)
  {
    if (_sdf->HasElement("session"))
    {
      this->dataPtr->sessionName = _sdf->Get<std::string>("session");
    }
    if (_sdf->HasElement("endpoint"))
    {
      this->dataPtr->zenohEndpoint = _sdf->Get<std::string>("endpoint");
    }
    if (_sdf->HasElement("camera_pose"))
    {
      this->dataPtr->configCameraPose = _sdf->Get<math::Pose3d>("camera_pose");
      this->dataPtr->hasConfigCameraPose = true;
    }
    if (_sdf->HasElement("camera_hfov"))
    {
      double hfov = _sdf->Get<double>("camera_hfov");
      if (hfov > 3.2) hfov = hfov * 3.14159265358979323846 / 180.0;
      this->dataPtr->configCameraHfov = static_cast<float>(hfov);
    }
    if (_sdf->HasElement("environment_map"))
    {
      std::string uri = _sdf->Get<std::string>("environment_map");
      std::string lower = uri;
      std::transform(lower.begin(), lower.end(), lower.begin(),
                     [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
      if (lower == "none" || lower == "off" || lower == "false" || lower == "0")
      {
        this->dataPtr->configEnvMapUri.clear();
        this->dataPtr->configDisableDefaultIbl = true;
      }
      else
      {
        this->dataPtr->configEnvMapUri = uri;
      }
    }
    if (_sdf->HasElement("default_ibl"))
    {
      this->dataPtr->configDisableDefaultIbl = !_sdf->Get<bool>("default_ibl");
    }
    if (_sdf->HasElement("environment_intensity"))
    {
      this->dataPtr->configEnvMapIntensity =
          static_cast<float>(_sdf->Get<double>("environment_intensity"));
    }
    if (_sdf->HasElement("sky_intensity"))
    {
      this->dataPtr->configSkyIntensity =
          static_cast<float>(_sdf->Get<double>("sky_intensity"));
      this->dataPtr->hasConfigSkyIntensity = true;
    }

    // Parse physical rectangular area lights (<area_light> defaults to cast_shadows=true;
    // <rect_light> defaults to cast_shadows=false for legacy Bevy LTC configs).
    uint64_t rectIdx = 0;
    auto parseAreaLights = [&](const std::string &tagName, bool defaultShadows) {
      for (auto elem = _sdf->FindElement(tagName); elem != nullptr;
           elem = elem->GetNextElement(tagName))
      {
        ExternalRendererSystemPrivate::RectLightConfig rl{};
        rl.id = 0xBEEF000000000000ULL | (++rectIdx);
        rl.castShadows = defaultShadows;
        if (elem->HasElement("pose"))
        {
          rl.pose = elem->Get<math::Pose3d>("pose");
        }
        if (elem->HasElement("size"))
        {
          auto sz = elem->Get<math::Vector2d>("size");
          rl.width = static_cast<float>(sz.X());
          rl.height = static_cast<float>(sz.Y());
        }
        if (elem->HasElement("width"))
        {
          rl.width = static_cast<float>(elem->Get<double>("width"));
        }
        if (elem->HasElement("height"))
        {
          rl.height = static_cast<float>(elem->Get<double>("height"));
        }
        if (elem->HasElement("power"))
        {
          rl.intensity = static_cast<float>(elem->Get<double>("power"));
        }
        else if (elem->HasElement("intensity"))
        {
          rl.intensity = static_cast<float>(elem->Get<double>("intensity"));
        }
        if (elem->HasElement("spread"))
        {
          double sp = elem->Get<double>("spread");
          if (sp > 3.2) sp = sp * 3.14159265358979323846 / 180.0;
          rl.spread = static_cast<float>(sp);
        }
        if (elem->HasElement("cast_shadows"))
        {
          rl.castShadows = elem->Get<bool>("cast_shadows");
        }
        if (elem->HasElement("range"))
        {
          rl.range = static_cast<float>(elem->Get<double>("range"));
        }
        if (elem->HasElement("color"))
        {
          auto c = elem->Get<math::Vector3d>("color");
          rl.color[0] = static_cast<float>(c.X());
          rl.color[1] = static_cast<float>(c.Y());
          rl.color[2] = static_cast<float>(c.Z());
        }
        else if (elem->HasElement("diffuse"))
        {
          auto c = elem->Get<math::Color>("diffuse");
          rl.color[0] = c.R();
          rl.color[1] = c.G();
          rl.color[2] = c.B();
        }
        this->dataPtr->configRectLights.push_back(rl);
      }
    };
    parseAreaLights("rect_light", false);
    parseAreaLights("area_light", true);

    if (_sdf->HasElement("sync_sensors"))
    {
      this->dataPtr->syncSensors = _sdf->Get<bool>("sync_sensors");
    }
    if (_sdf->HasElement("sync_sensor_timeout_ms"))
    {
      this->dataPtr->syncSensorTimeoutMs = _sdf->Get<int>("sync_sensor_timeout_ms");
    }
  }

  if (const char *envSync = std::getenv("GZ_EXT_RENDER_SYNC_SENSORS"))
  {
    std::string s(envSync);
    if (s == "1" || s == "true" || s == "on") this->dataPtr->syncSensors = true;
    else if (s == "0" || s == "false" || s == "off") this->dataPtr->syncSensors = false;
  }
  if (const char *envStats = std::getenv("GZ_EXT_RENDER_SENSOR_STATS"))
  {
    std::string s(envStats);
    this->dataPtr->logSensorStats = (s == "1" || s == "true" || s == "on");
  }

  // Open Zenoh peer connecting to Bevy's listener with 128 MB POSIX SHM pool for heavy meshes/textures
  if (!this->dataPtr->zenoh.Open(this->dataPtr->zenohEndpoint, false, 128 * 1024 * 1024))
  {
    gzerr << "[ExternalRendererSystem] Could not open Zenoh session on "
          << this->dataPtr->zenohEndpoint << std::endl;
    return;
  }

  const std::string prefix = "gz_ext/" + this->dataPtr->sessionName;
  this->dataPtr->scenePub = this->dataPtr->zenoh.DeclarePublisher(prefix + "/scene/events", true);
  this->dataPtr->sensorTrigPub = this->dataPtr->zenoh.DeclarePublisher(prefix + "/sensor/trigger", true);
  this->dataPtr->zenoh.DeclareSubscriber(
      prefix + "/scene/snapshot_req",
      [this](const uint8_t *, size_t, bool) {
        this->dataPtr->rendererConnected.store(true, std::memory_order_release);
        this->dataPtr->snapshotRequested.store(true, std::memory_order_release);
        this->dataPtr->sensorCv.notify_all();
      });
  this->dataPtr->zenoh.DeclareSubscriber(
      prefix + "/sensor/data",
      [this](const uint8_t *data, size_t len, bool is_shm) {
        this->dataPtr->OnSensorData(data, len, is_shm);
      });

  this->dataPtr->configured = true;
  this->dataPtr->lastTransformSend = std::chrono::steady_clock::now();
  this->dataPtr->lastPeriodicCheck = std::chrono::steady_clock::now();

  gzmsg << "[ExternalRendererSystem] Configured session='" << this->dataPtr->sessionName
        << "' endpoint='" << this->dataPtr->zenohEndpoint
        << "' SHM=" << (this->dataPtr->zenoh.HasShm() ? "enabled" : "disabled")
        << " sync_sensors=" << (this->dataPtr->syncSensors ? "true" : "false") << std::endl;
}

void ExternalRendererSystem::PostUpdate(const UpdateInfo &_info,
                                        const EntityComponentManager &_ecm)
{
  if (!this->dataPtr->configured || !this->dataPtr->scenePub) return;

  // 1. Handle late-joiner SnapshotRequest from external renderer
  if (this->dataPtr->snapshotRequested.exchange(false, std::memory_order_acq_rel))
  {
    this->dataPtr->SendFullSnapshot(_ecm);
    if (!this->dataPtr->syncSensors)
    {
      return;
    }
  }

  // 2. Incrementally sync newly spawned visuals, lights, and sensors
  _ecm.EachNew<components::Light>(
      [&](const Entity &e, const components::Light *lightComp) -> bool {
        this->dataPtr->SendLight(e, lightComp->Data(), _ecm);
        return true;
      });

  _ecm.EachNew<components::Visual, components::Geometry>(
      [&](const Entity &e,
          const components::Visual *,
          const components::Geometry *geomComp) -> bool {
        const auto *matComp = _ecm.Component<components::Material>(e);
        const sdf::Material *sdfMat = matComp ? &matComp->Data() : nullptr;
        this->dataPtr->SendVisual(e, geomComp->Data(), sdfMat, _ecm);
        return true;
      });

  _ecm.EachNew<components::RgbdCamera>(
      [&](const Entity &e, const components::RgbdCamera *rgbd) -> bool {
        this->dataPtr->RegisterRgbdCamera(e, rgbd->Data(), _ecm);
        return true;
      });

  _ecm.EachNew<components::GpuLidar>(
      [&](const Entity &e, const components::GpuLidar *lidar) -> bool {
        this->dataPtr->RegisterGpuLidar(e, lidar->Data(), _ecm);
        return true;
      });

  // 3. Despawn removed visuals, lights, and sensors
  _ecm.EachRemoved<components::Visual>(
      [&](const Entity &e, const components::Visual *) -> bool {
        this->dataPtr->sentVisuals.erase(e);
        this->dataPtr->lastPoses.erase(e);
        ext_render::DespawnEntityWire de{static_cast<uint64_t>(e)};
        this->dataPtr->builder.Reset(ext_render::MsgType::DespawnEntity, 1);
        this->dataPtr->builder.AppendPod(de);
        this->dataPtr->scenePub->Publish(this->dataPtr->builder.Finish(), false);
        return true;
      });

  _ecm.EachRemoved<components::Light>(
      [&](const Entity &e, const components::Light *) -> bool {
        this->dataPtr->sentLights.erase(e);
        ext_render::DespawnEntityWire de{static_cast<uint64_t>(e)};
        this->dataPtr->builder.Reset(ext_render::MsgType::DespawnEntity, 1);
        this->dataPtr->builder.AppendPod(de);
        this->dataPtr->scenePub->Publish(this->dataPtr->builder.Finish(), false);
        return true;
      });

  auto removeSensor = [&](const Entity &e) {
    {
      std::lock_guard<std::mutex> lk(this->dataPtr->sensorMtx);
      this->dataPtr->sensors.erase(e);
    }
    ext_render::DespawnEntityWire de{static_cast<uint64_t>(e)};
    this->dataPtr->builder.Reset(ext_render::MsgType::DespawnEntity, 1);
    this->dataPtr->builder.AppendPod(de);
    this->dataPtr->scenePub->Publish(this->dataPtr->builder.Finish(), false);
  };
  _ecm.EachRemoved<components::RgbdCamera>(
      [&](const Entity &e, const components::RgbdCamera *) -> bool {
        removeSensor(e);
        return true;
      });
  _ecm.EachRemoved<components::GpuLidar>(
      [&](const Entity &e, const components::GpuLidar *) -> bool {
        removeSensor(e);
        return true;
      });

  // 4. Trigger any RGB-D or GPU Lidar sensors due at this simTime
  this->dataPtr->TriggerDueSensors(_info, _ecm);

  // 5. Stream dirty world transforms at up to ~60Hz wall-clock for interactive viewport
  const auto now = std::chrono::steady_clock::now();
  if (now - this->dataPtr->lastTransformSend < std::chrono::milliseconds(16))
  {
    return;
  }
  this->dataPtr->lastTransformSend = now;
  const double simTimeSec = std::chrono::duration<double>(_info.simTime).count();
  this->dataPtr->FlushDirtyTransforms(simTimeSec, _ecm);
}

}  // namespace gz::sim::systems

GZ_ADD_PLUGIN(
    gz::sim::systems::ExternalRendererSystem,
    gz::sim::System,
    gz::sim::systems::ExternalRendererSystem::ISystemConfigure,
    gz::sim::systems::ExternalRendererSystem::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(
    gz::sim::systems::ExternalRendererSystem,
    "gz::sim::systems::ExternalRendererSystem")
