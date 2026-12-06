/*
 * Copyright (C) 2026 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */
// End-to-end smoke test for Wire Protocol v2 Reference External Renderer Server
// (gz_remote_ogre2_server): tests Handshake, dual namespaces (world/* +
// gui/<cid>/*), SceneDeltaBatch, SceneMeta, chunked Snapshot, DynamicGeometry,
// VisualFlags, RayPick, SensorBatch (Camera + RgbdCamera + GpuRays +
// ThermalCamera + SegmentationCamera), Tier 1 SHM Viewport Ring + resize
// (generation++), PNG frame dump, and GUI disconnect GC.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include <gz/common/Image.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/DepthCamera.hh>
#include <gz/rendering/GpuRays.hh>
#include <gz/rendering/Image.hh>
#include <gz/rendering/PixelFormat.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/remote/RemoteProtocol.hh>
#include <gz/rendering/remote/RemoteTransport.hh>
#include <gz/rendering/remote/RemoteViewportInterface.hh>
#include <gz/rendering/remote/SensorBufferRing.hh>
#include <gz/rendering/remote/ShmViewportRing.hh>

namespace fs = std::filesystem;
namespace proto = gz::rendering::remote;

namespace
{

#define CHECK(cond, msg)                                                 \
  do                                                                     \
  {                                                                      \
    if (!(cond))                                                         \
    {                                                                    \
      std::cerr << "[FAIL] " << (msg) << " (line " << __LINE__ << ")\n"; \
      return 1;                                                          \
    }                                                                    \
  } while (0)

proto::Pose3d LookAtPose(
    const gz::math::Vector3d &_eye, const gz::math::Vector3d &_target)
{
  const auto fwd = (_target - _eye).Normalized();
  const auto right = fwd.Cross(gz::math::Vector3d::UnitZ).Normalized();
  const auto up = right.Cross(fwd).Normalized();
  const auto left = -right;
  gz::math::Matrix3d m(
      fwd.X(), left.X(), up.X(),
      fwd.Y(), left.Y(), up.Y(),
      fwd.Z(), left.Z(), up.Z());
  gz::math::Quaterniond q(m);
  proto::Pose3d p;
  p.px = _eye.X();
  p.py = _eye.Y();
  p.pz = _eye.Z();
  p.qx = q.X();
  p.qy = q.Y();
  p.qz = q.Z();
  p.qw = q.W();
  return p;
}

bool HasNonUniformPixels(
    const uint8_t *_data, uint32_t _w, uint32_t _h, uint32_t _stride,
    uint32_t _bpp)
{
  if (!_data || _w == 0 || _h == 0)
    return false;
  uint8_t r0 = _data[0], g0 = _data[1], b0 = _data[2];
  size_t nonZero = 0;
  size_t diffFromFirst = 0;
  for (uint32_t y = 0; y < _h; y += 2)
  {
    const uint8_t *row = _data + static_cast<size_t>(y) * _stride;
    for (uint32_t x = 0; x < _w; x += 2)
    {
      const uint8_t r = row[x * _bpp + 0];
      const uint8_t g = row[x * _bpp + 1];
      const uint8_t b = row[x * _bpp + 2];
      if (r != 0 || g != 0 || b != 0)
        ++nonZero;
      if (std::abs(int(r) - int(r0)) > 8 ||
          std::abs(int(g) - int(g0)) > 8 ||
          std::abs(int(b) - int(b0)) > 8)
        ++diffFromFirst;
    }
  }
  return nonZero > 10 && diffFromFirst > 10;
}

}  // namespace

int main(int argc, char **argv)
{
  std::string session = "smoke_v2";
  std::string endpoint = "tcp/127.0.0.1:17491";
  std::string viewportPngPath;
  std::string cameraPngPath;
  bool requireExternal = false;

  for (int i = 1; i < argc; ++i)
  {
    const std::string arg = argv[i];
    if (arg == "--session" && i + 1 < argc)
      session = argv[++i];
    else if (arg == "--endpoint" && i + 1 < argc)
      endpoint = argv[++i];
    else if (arg == "--viewport-png" && i + 1 < argc)
      viewportPngPath = argv[++i];
    else if (arg == "--camera-png" && i + 1 < argc)
      cameraPngPath = argv[++i];
    else if (arg == "--require-external")
      requireExternal = true;
  }

  std::cout << "[test_remote_ogre2_server] Connecting to " << endpoint
            << " session='" << session << "'" << std::endl;

  proto::RemoteTransport authTransport;
  CHECK(authTransport.Open(endpoint, false, 16u * 1024u * 1024u),
        "Failed to open authoritative Zenoh client");

  // Wait briefly for server queryables to become reachable
  proto::HandshakeReply authRep;
  bool connected = false;
  for (int attempt = 0; attempt < 30; ++attempt)
  {
    proto::HandshakeRequest req;
    req.protocol_version = proto::kProtocolVersion;
    req.role = proto::ClientRole::Authoritative;
    req.client_name = "smoke_sim_server";
    req.supported_transports = proto::kTransportShm;
    if (authTransport.CallHandshake(session, req, authRep, 1000) &&
        authRep.accepted == 1)
    {
      connected = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  CHECK(connected, "Authoritative Handshake failed");
  CHECK(authRep.protocol_version == 2, "Expected protocol version 2");
  CHECK(authRep.client_id > 0, "Expected non-zero authoritative client_id");
  CHECK(authRep.authoritative_present == 1, "Expected authoritative_present=1");
  CHECK((authRep.supported_transports & proto::kTransportShm) != 0,
        "Expected SHM transport capability");
  std::cout << "[PASS] 1. Authoritative handshake (client_id="
            << authRep.client_id << ", backend=" << authRep.backend_name
            << ", epoch=" << authRep.world_epoch << ")" << std::endl;

  // 2. Connect second client as OverlayClient GUI
  proto::RemoteTransport guiTransport;
  CHECK(guiTransport.Open(endpoint, false, 16u * 1024u * 1024u),
        "Failed to open GUI Zenoh client");
  proto::HandshakeRequest guiReq;
  guiReq.protocol_version = proto::kProtocolVersion;
  guiReq.role = proto::ClientRole::OverlayClient;
  guiReq.client_name = "smoke_gui_overlay";
  guiReq.supported_transports = proto::kTransportShm;
  proto::HandshakeReply guiRep;
  CHECK(guiTransport.CallHandshake(session, guiReq, guiRep, 3000) &&
            guiRep.accepted == 1,
        "OverlayClient handshake failed");
  CHECK(guiRep.client_id != authRep.client_id, "Expected unique GUI client_id");
  CHECK(guiRep.authoritative_present == 1,
        "Expected GUI to see authoritative_present=1");
  std::cout << "[PASS] 2. OverlayClient handshake (client_id="
            << guiRep.client_id << ", auth_present=1)" << std::endl;

  // 3. Publish world SceneDeltaBatch (ground, box, sphere, lights, 5 sensors)
  auto authDeltaPub =
      authTransport.DeclarePublisher(proto::topics::SceneDeltaPub(session), true);
  CHECK(authDeltaPub != nullptr, "Failed to declare world delta publisher");

  proto::SceneDeltaBatch worldBatch;
  worldBatch.client_id = authRep.client_id;
  worldBatch.namespace_prefix = "world";
  worldBatch.world_epoch = authRep.world_epoch;
  worldBatch.seq = 1;
  worldBatch.has_scene_config = true;
  worldBatch.scene_config.has_ambient = true;
  worldBatch.scene_config.ambient[0] = 0.45f;
  worldBatch.scene_config.ambient[1] = 0.45f;
  worldBatch.scene_config.ambient[2] = 0.45f;
  worldBatch.scene_config.ambient[3] = 1.0f;
  worldBatch.scene_config.has_background = true;
  worldBatch.scene_config.background[0] = 0.15f;
  worldBatch.scene_config.background[1] = 0.25f;
  worldBatch.scene_config.background[2] = 0.40f;
  worldBatch.scene_config.background[3] = 1.0f;

  // Materials
  {
    proto::MaterialUpsert m;
    m.material_id = 1;
    m.name = "ground_mat";
    m.ambient[0] = m.diffuse[0] = 0.45f;
    m.ambient[1] = m.diffuse[1] = 0.48f;
    m.ambient[2] = m.diffuse[2] = 0.45f;
    m.roughness = 0.85f;
    worldBatch.materials.push_back(m);
  }
  {
    proto::MaterialUpsert m;
    m.material_id = 2;
    m.name = "box_orange";
    m.ambient[0] = m.diffuse[0] = 0.95f;
    m.ambient[1] = m.diffuse[1] = 0.40f;
    m.ambient[2] = m.diffuse[2] = 0.10f;
    m.roughness = 0.35f;
    m.metallic = 0.1f;
    worldBatch.materials.push_back(m);
  }
  {
    proto::MaterialUpsert m;
    m.material_id = 3;
    m.name = "sphere_cyan";
    m.ambient[0] = m.diffuse[0] = 0.10f;
    m.ambient[1] = m.diffuse[1] = 0.80f;
    m.ambient[2] = m.diffuse[2] = 0.90f;
    m.roughness = 0.2f;
    m.metallic = 0.6f;
    worldBatch.materials.push_back(m);
  }

  // Ground plane
  {
    proto::NodeUpsert n;
    n.node_id = 10;
    n.entity_id = 99;
    n.name = "ground_plane";
    n.is_visual = true;
    n.geom_kind = proto::GeometryKind::Plane;
    n.local_scale = {20.0, 20.0, 1.0};
    n.material_id = 1;
    n.label = 1;
    worldBatch.nodes.push_back(n);
  }
  // Box at origin (0, 0, 0.5)
  {
    proto::NodeUpsert n;
    n.node_id = 11;
    n.entity_id = 100;
    n.name = "target_box";
    n.is_visual = true;
    n.local_pose.pz = 0.5;
    n.geom_kind = proto::GeometryKind::Box;
    n.local_scale = {1.0, 1.0, 1.0};
    n.material_id = 2;
    n.label = 7;
    n.has_temperature = true;
    n.temperature = 340.0f;
    worldBatch.nodes.push_back(n);
  }
  // Sphere at (0, 1.6, 0.6)
  {
    proto::NodeUpsert n;
    n.node_id = 12;
    n.entity_id = 101;
    n.name = "target_sphere";
    n.is_visual = true;
    n.local_pose.py = 1.6;
    n.local_pose.pz = 0.6;
    n.geom_kind = proto::GeometryKind::Sphere;
    n.local_scale = {1.2, 1.2, 1.2};
    n.material_id = 3;
    n.label = 12;
    worldBatch.nodes.push_back(n);
  }

  // Sun directional light
  {
    proto::LightUpsert l;
    l.light_id = 20;
    l.name = "sun";
    l.kind = proto::LightKind::Directional;
    l.direction = {-0.5f, 0.2f, -0.9f};
    l.diffuse[0] = l.diffuse[1] = l.diffuse[2] = 1.0f;
    l.intensity = 1.5f;
    l.cast_shadows = true;
    worldBatch.lights.push_back(l);
  }

  const auto sensorPose = LookAtPose({4.0, 0.0, 1.2}, {0.0, 0.0, 0.5});

  // Sensors: 30=Camera, 31=RgbdCamera, 32=GpuRays, 33=ThermalCamera, 34=SegCam
  {
    proto::SensorUpsert s;
    s.sensor_id = 30;
    s.name = "rgb_cam";
    s.kind = proto::SensorKind::Camera;
    s.local_pose = sensorPose;
    s.width = 320;
    s.height = 240;
    s.pixel_format = static_cast<uint32_t>(gz::rendering::PF_R8G8B8);
    s.output_mask = proto::kSensorOutRgb;
    worldBatch.sensors.push_back(s);
  }
  {
    proto::SensorUpsert s;
    s.sensor_id = 31;
    s.name = "rgbd_cam";
    s.kind = proto::SensorKind::RgbdCamera;
    s.local_pose = sensorPose;
    s.width = 160;
    s.height = 120;
    s.near_clip = 0.1;
    s.far_clip = 25.0;
    s.output_mask = proto::kSensorOutRgb | proto::kSensorOutDepth;
    worldBatch.sensors.push_back(s);
  }
  {
    proto::SensorUpsert s;
    s.sensor_id = 32;
    s.name = "gpu_lidar";
    s.kind = proto::SensorKind::GpuRays;
    s.local_pose = sensorPose;
    s.h_angle_min = -0.8;
    s.h_angle_max = 0.8;
    s.v_angle_min = -0.25;
    s.v_angle_max = 0.25;
    s.h_count = 64;
    s.v_count = 8;
    s.range_min = 0.1;
    s.range_max = 25.0;
    s.output_mask = proto::kSensorOutDepth | proto::kSensorOutIntensity;
    worldBatch.sensors.push_back(s);
  }
  {
    proto::SensorUpsert s;
    s.sensor_id = 33;
    s.name = "thermal_cam";
    s.kind = proto::SensorKind::ThermalCamera;
    s.local_pose = sensorPose;
    s.width = 128;
    s.height = 96;
    s.ambient_temp = 295.0f;
    s.thermal_resolution = 0.01f;
    s.output_mask = proto::kSensorOutThermal;
    worldBatch.sensors.push_back(s);
  }
  {
    proto::SensorUpsert s;
    s.sensor_id = 34;
    s.name = "seg_cam";
    s.kind = proto::SensorKind::SegmentationCamera;
    s.local_pose = sensorPose;
    s.width = 128;
    s.height = 96;
    s.segmentation_type = 0;  // semantic
    s.output_mask = proto::kSensorOutSemanticId | proto::kSensorOutRgb;
    worldBatch.sensors.push_back(s);
  }

  CHECK(authDeltaPub->Publish(proto::Encode(worldBatch), true),
        "Failed to publish world SceneDeltaBatch");

  // 4. Query SceneMeta as OverlayClient
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  proto::SceneMetaRequest metaReq;
  metaReq.client_id = guiRep.client_id;
  proto::SceneMetaReply metaRep;
  CHECK(guiTransport.CallSceneMeta(session, metaReq, metaRep, 5000),
        "CallSceneMeta failed");
  CHECK(metaRep.authoritative_present == 1, "SceneMeta missing authoritative");
  bool foundBoxMeta = false;
  bool foundSphereMeta = false;
  for (const auto &e : metaRep.entries)
  {
    if (e.entity_id == 100 && e.name == "target_box")
    {
      foundBoxMeta = true;
      CHECK(e.aabb_max.x > e.aabb_min.x, "Box AABB should be non-degenerate");
      CHECK(e.has_local_aabb, "Box SceneMeta should populate has_local_aabb=true");
      CHECK(std::abs(e.local_aabb_min.x - (-0.5)) < 0.05 &&
                std::abs(e.local_aabb_max.x - 0.5) < 0.05 &&
                std::abs(e.local_aabb_min.z - (-0.5)) < 0.05 &&
                std::abs(e.local_aabb_max.z - 0.5) < 0.05,
            "Box local AABB should be centered at local origin [-0.5, 0.5]");
      CHECK(std::abs(e.aabb_min.z - 0.0) < 0.05 &&
                std::abs(e.aabb_max.z - 1.0) < 0.05,
            "Box world AABB should reflect world pose pz=0.5 ([0.0, 1.0])");
    }
    if (e.entity_id == 101 && e.name == "target_sphere")
    {
      foundSphereMeta = true;
      CHECK(e.has_local_aabb, "Sphere SceneMeta should populate has_local_aabb=true");
      CHECK(std::abs(e.local_aabb_max.x - e.local_aabb_min.x - 1.2) < 0.1,
            "Sphere local AABB should reflect local_scale=1.2");
    }
  }
  CHECK(foundBoxMeta && foundSphereMeta,
        "SceneMeta missing target_box or target_sphere");
  std::cout << "[PASS] 3. SceneDeltaBatch + SceneMeta ("
            << metaRep.entries.size() << " entries)" << std::endl;

  // 5. Query chunked Snapshot
  proto::SnapshotRequest snapReq;
  snapReq.client_id = guiRep.client_id;
  std::vector<proto::SnapshotChunk> chunks;
  CHECK(guiTransport.CallSnapshot(session, snapReq, chunks, 5000),
        "CallSnapshot failed");
  CHECK(!chunks.empty(), "Expected at least 1 SnapshotChunk");
  size_t totalSnapNodes = 0;
  for (const auto &c : chunks)
    totalSnapNodes += c.batch.nodes.size();
  CHECK(totalSnapNodes == 3, "Snapshot should contain 3 world nodes");
  std::cout << "[PASS] 4. SnapshotQueryable (" << chunks.size()
            << " chunk(s), " << totalSnapNodes << " nodes)" << std::endl;

  // 6. GUI Overlay primitives (DynamicGeometry + VisualFlags) in gui/<cid>
  auto guiDeltaPub =
      guiTransport.DeclarePublisher(proto::topics::SceneDeltaPub(session), true);
  CHECK(guiDeltaPub != nullptr, "Failed to declare GUI delta publisher");
  {
    proto::SceneDeltaBatch guiBatch;
    guiBatch.client_id = guiRep.client_id;
    guiBatch.namespace_prefix = "gui/" + std::to_string(guiRep.client_id);
    guiBatch.world_epoch = guiRep.world_epoch;
    guiBatch.seq = 1;

    proto::DynamicGeometryUpsert dg;
    dg.geom_id = 500;
    dg.prim_type = proto::DynamicPrimType::Lines;
    dg.line_width = 2.0f;
    // Simple green grid cross at z = 0.02
    dg.positions = {
        -3.0f, 0.0f, 0.02f,  3.0f, 0.0f, 0.02f,
         0.0f, -3.0f, 0.02f, 0.0f, 3.0f, 0.02f,
    };
    dg.colors = {
        0.1f, 0.9f, 0.2f, 1.0f,  0.1f, 0.9f, 0.2f, 1.0f,
        0.1f, 0.9f, 0.2f, 1.0f,  0.1f, 0.9f, 0.2f, 1.0f,
    };
    guiBatch.dynamic_geoms.push_back(dg);

    // Attempt to send a grey background scene_config from overlay_client;
    // server must ignore it so authoritative world sky stays blue!
    guiBatch.has_scene_config = true;
    guiBatch.scene_config.has_background = true;
    guiBatch.scene_config.background[0] = 0.85f;
    guiBatch.scene_config.background[1] = 0.85f;
    guiBatch.scene_config.background[2] = 0.85f;
    guiBatch.scene_config.background[3] = 1.0f;

    // Apply transparency override (0.65f) on cyan sphere (entity_id=101);
    // sphere must keep its cyan tint rather than turning neutral grey.
    proto::VisualFlagsUpdate vf;
    vf.entity_id = 101;
    vf.mask_bits = proto::kVisualFlagWireframe | proto::kVisualFlagTransparency;
    vf.wireframe = false;
    vf.transparency_override = 0.65f;
    guiBatch.visual_flags.push_back(vf);

    CHECK(guiDeltaPub->Publish(proto::Encode(guiBatch), true),
          "Failed to publish GUI overlay delta");
  }

  // 7. Configure Tier 1 SHM Viewport (640x480) + acquire frame + dump PNG
  const uint64_t kVpCamId = 77;
  proto::ViewportConfig vpCfg;
  vpCfg.client_id = guiRep.client_id;
  vpCfg.camera_id = kVpCamId;
  vpCfg.width = 640;
  vpCfg.height = 480;
  vpCfg.pixel_format = static_cast<uint32_t>(proto::ShmPixelFormat::RGBA8_SRGB);
  vpCfg.requested_transport = proto::kTransportShm;
  vpCfg.camera_pose = LookAtPose({4.2, -2.5, 2.2}, {0.0, 0.4, 0.5});
  vpCfg.hfov = 1.0472;
  vpCfg.near_clip = 0.05;
  vpCfg.far_clip = 200.0;
  vpCfg.active = true;

  proto::ViewportConfigReply vpRep;
  CHECK(guiTransport.CallViewportConfig(session, vpCfg, vpRep, 5000),
        "CallViewportConfig (640x480) failed");
  CHECK(vpRep.ok == 1, "ViewportConfigReply not ok");
  CHECK(vpRep.generation == 1, "Expected initial generation == 1");
  CHECK(!vpRep.shm_name.empty(), "Expected non-empty shm_name");

  proto::ShmViewportReader shmReader;
  CHECK(shmReader.Open(vpRep.shm_name), "Failed to open ShmViewportReader");
  {
    auto frame = shmReader.AcquireScoped(0);
    CHECK(static_cast<bool>(frame), "Failed to acquire initial SHM frame");
    const auto &v = frame.View();
    CHECK(v.width == 640 && v.height == 480, "Unexpected SHM frame dimensions");
    CHECK(HasNonUniformPixels(v.data, v.width, v.height, v.stride_bytes, 4),
          "SHM viewport frame looks blank/uniform!");
    // Top-left pixel is sky background: verify overlay_client's grey (0.85)
    // did NOT clobber authoritative world's blue sky (0.15, 0.25, 0.40) -> B > R
    const uint8_t skyR = v.data[0];
    const uint8_t skyB = v.data[2];
    CHECK(skyB > skyR + 20,
          "Overlay client scene_config clobbered authoritative world sky!");

    if (!viewportPngPath.empty())
    {
      std::vector<uint8_t> packed(static_cast<size_t>(v.width) * v.height * 4u);
      for (uint32_t y = 0; y < v.height; ++y)
      {
        std::memcpy(packed.data() + static_cast<size_t>(y) * v.width * 4u,
                    v.data + static_cast<size_t>(y) * v.stride_bytes,
                    static_cast<size_t>(v.width) * 4u);
      }
      gz::common::Image img;
      img.SetFromData(packed.data(), v.width, v.height,
                      gz::common::Image::RGBA_INT8);
      img.SavePNG(viewportPngPath);
      CHECK(fs::exists(viewportPngPath), "Failed to save viewport PNG");
      std::cout << "  -> Dumped SHM viewport PNG: " << viewportPngPath
                << std::endl;
    }
    std::cout << "[PASS] 5. SHM Viewport Ring (" << v.width << "x" << v.height
              << ", stride=" << v.stride_bytes << ", gen=" << v.generation
              << ", frame_id=" << v.frame_id << ", render_ms=" << v.render_ms
              << ")" << std::endl;
  }

  // 8. Dynamic Resize (odd non-64B-aligned width 500x360 to test strided path!)
  vpCfg.width = 500;
  vpCfg.height = 360;
  proto::ViewportConfigReply vpRep2;
  CHECK(guiTransport.CallViewportConfig(session, vpCfg, vpRep2, 5000),
        "CallViewportConfig (resize 500x360) failed");
  CHECK(vpRep2.ok == 1 && vpRep2.generation == 2,
        "Expected generation == 2 on resize");
  CHECK(vpRep2.shm_name != vpRep.shm_name,
        "Expected new SHM name after resize");
  shmReader.Close();
  CHECK(shmReader.Open(vpRep2.shm_name), "Failed to open resized SHM ring");
  {
    auto frame = shmReader.AcquireScoped(0);
    CHECK(static_cast<bool>(frame), "Failed to acquire resized SHM frame");
    const auto &v = frame.View();
    CHECK(v.width == 500 && v.height == 360, "Unexpected resized dimensions");
    CHECK(HasNonUniformPixels(v.data, v.width, v.height, v.stride_bytes, 4),
          "Resized SHM viewport frame looks blank/uniform!");
    std::cout << "[PASS] 6. SHM Viewport Dynamic Resize (" << v.width << "x"
              << v.height << ", stride=" << v.stride_bytes
              << ", gen=" << v.generation << ")" << std::endl;
  }
  // 8b. Multi-GUI SHM isolation: second overlay GUI using the same camera_id
  // must get a distinct SHM segment name and not clobber GUI 1's SHM ring.
  {
    proto::RemoteTransport gui2Transport;
    CHECK(gui2Transport.Open(endpoint, false, 4u * 1024u * 1024u),
          "Failed to open second GUI Zenoh client");
    proto::HandshakeRequest gui2Req;
    gui2Req.protocol_version = proto::kProtocolVersion;
    gui2Req.role = proto::ClientRole::OverlayClient;
    gui2Req.client_name = "smoke_gui_overlay_2";
    gui2Req.supported_transports = proto::kTransportShm;
    proto::HandshakeReply gui2Rep;
    CHECK(gui2Transport.CallHandshake(session, gui2Req, gui2Rep, 3000) &&
              gui2Rep.accepted == 1,
          "Second OverlayClient handshake failed");

    proto::ViewportConfig vpCfg2 = vpCfg;
    vpCfg2.client_id = gui2Rep.client_id;
    vpCfg2.camera_id = kVpCamId;  // Intentionally same camera_id as GUI 1!
    vpCfg2.width = 320;
    vpCfg2.height = 240;
    proto::ViewportConfigReply vp2Rep;
    CHECK(gui2Transport.CallViewportConfig(session, vpCfg2, vp2Rep, 5000) &&
              vp2Rep.ok == 1,
          "Second GUI ViewportConfig failed");
    CHECK(vp2Rep.shm_name != vpRep.shm_name &&
              vp2Rep.shm_name != vpRep2.shm_name,
          "Multi-GUI SHM segment names collided!");

    proto::ShmViewportReader r2;
    CHECK(r2.Open(vp2Rep.shm_name), "Failed to open GUI 2 SHM ring");
    auto f2 = r2.AcquireScoped(0);
    CHECK(static_cast<bool>(f2) && f2.View().width == 320 &&
              f2.View().height == 240,
          "GUI 2 SHM frame invalid");
    r2.Close();

    // GUI 1's SHM ring must still be readable and intact
    auto f1Still = shmReader.AcquireScoped(0);
    CHECK(static_cast<bool>(f1Still) && f1Still.View().width == 500 &&
              f1Still.View().height == 360,
          "GUI 1 SHM ring was clobbered by GUI 2!");

    auto disc2Pub = gui2Transport.DeclarePublisher(
        proto::topics::ClientDisconnectPub(session), true);
    proto::ClientDisconnect dc2;
    dc2.client_id = gui2Rep.client_id;
    dc2.namespace_prefix = "gui/" + std::to_string(gui2Rep.client_id);
    disc2Pub->Publish(proto::Encode(dc2), false);
    std::cout << "[PASS] 6b. Multi-GUI SHM Isolation (gui1='" << vpRep2.shm_name
              << "', gui2='" << vp2Rep.shm_name << "')" << std::endl;
  }
  shmReader.Close();

  // 9. RayPick aimed directly at target_box (explicit ray + camera pick)
  {
    proto::RayPickRequest pickReq;
    pickReq.client_id = guiRep.client_id;
    pickReq.camera_id = kVpCamId;
    pickReq.use_explicit_ray = true;
    pickReq.ray_origin = {4.0, 0.0, 0.5};
    pickReq.ray_dir = {-1.0, 0.0, 0.0};
    proto::RayPickReply pickRep;
    CHECK(guiTransport.CallRayPick(session, pickReq, pickRep, 3000),
          "CallRayPick (explicit) failed");
    CHECK(pickRep.hit == 1, "Expected RayPick hit on target_box");
    CHECK(pickRep.entity_id == 100, "Expected RayPick entity_id == 100");
    CHECK(pickRep.distance > 3.0 && pickRep.distance < 4.0,
          "Expected RayPick distance ~3.5m");

    // Also test camera-screen-space (u, v) picking from sensor camera 30 (aimed at target_box center)
    proto::RayPickRequest camPick;
    camPick.client_id = authRep.client_id;
    camPick.camera_id = 30;
    camPick.use_explicit_ray = false;
    camPick.u = 0.5f;
    camPick.v = 0.5f;
    proto::RayPickReply camPickRep;
    CHECK(authTransport.CallRayPick(session, camPick, camPickRep, 3000),
          "CallRayPick (camera u,v) failed");
    CHECK(camPickRep.hit == 1 && camPickRep.entity_id == 100,
          "Expected camera-space RayPick hit on target_box (entity_id=100)");

    std::cout << "[PASS] 7. RayPickQueryable (explicit dist="
              << pickRep.distance << "m, camera(0.5,0.5) hit='"
              << camPickRep.visual_name << "' entity_id="
              << camPickRep.entity_id << ")" << std::endl;
  }

  // 10. Batched SensorBatchQueryable (all 5 sensor types in ONE RPC!)
  {
    proto::SensorBatchTrigger trig;
    trig.client_id = authRep.client_id;
    trig.world_epoch = authRep.world_epoch;
    trig.batch_seq = 1;
    trig.sim_time = 0.1;

    for (uint64_t sid : {30ull, 31ull, 32ull, 33ull, 34ull})
    {
      proto::SensorTriggerItem item;
      item.sensor_id = sid;
      item.world_pose = sensorPose;
      trig.items.push_back(item);
    }

    proto::SensorBatchResult res;
    CHECK(authTransport.CallSensorBatch(session, trig, res, 15000),
          "CallSensorBatch failed");
    CHECK(res.results.size() == 5, "Expected 5 sensor results in batch");

    const bool expectExternal =
        requireExternal ||
        (authRep.backend_name.find("gz_remote_ogre2_server") != std::string::npos &&
         proto::PreferredSensorBufferKind() != proto::BufferKind::InlineCpu);

    proto::SensorBufferPoolCache poolCache;
    size_t extPlaneCount = 0;
    proto::BufferKind observedExtKind = proto::BufferKind::InlineCpu;

    auto resolveExternal = [&](const proto::ExternalBufferDescriptor &_desc,
                               proto::RemoteSensorBufferLease &_lease) -> bool {
      if (!_desc.IsExternal())
        return false;
      auto reader = poolCache.GetOrOpen(_desc);
      if (!reader)
        return false;
      proto::SensorBufferView view;
      if (!reader->AcquireSlot(_desc, view))
        return false;
      _lease = proto::RemoteSensorBufferLease(std::move(reader), view);
      ++extPlaneCount;
      observedExtKind = _desc.kind;
      return true;
    };

    // 30: Camera
    const auto &rCam = res.results[0];
    CHECK(rCam.sensor_id == 30, "Camera sensor_id mismatch");
    proto::RemoteSensorBufferLease camLease;
    const uint8_t *camRgbPtr = nullptr;
    size_t camRgbBytes = 0;
    uint32_t camStride = 320u * 3u;
    uint32_t camBpp = 3u;
    if (rCam.rgb_buf.IsExternal())
    {
      CHECK(rCam.rgb_data.empty(),
            "Camera external buffer reply must omit inline rgb_data");
      CHECK(resolveExternal(rCam.rgb_buf, camLease),
            "Failed to open/pin Camera external RGB buffer");
      camRgbPtr = camLease.Data();
      camRgbBytes = static_cast<size_t>(camLease.ByteLength());
      camBpp = (camLease.View().pixel_format ==
                static_cast<uint32_t>(gz::rendering::PF_R8G8B8A8))
                   ? 4u : 3u;
      camStride = camLease.View().stride_bytes > 0
                      ? camLease.View().stride_bytes : (320u * camBpp);
    }
    else
    {
      CHECK(!expectExternal,
            "Expected non-inline ExternalBufferDescriptor for Camera RGB");
      camRgbPtr = rCam.rgb_data.data();
      camRgbBytes = rCam.rgb_data.size();
    }
    CHECK(camRgbPtr != nullptr && camRgbBytes >= static_cast<size_t>(camStride) * 240u,
          "Camera RGB buffer size mismatch");
    CHECK(HasNonUniformPixels(camRgbPtr, 320, 240, camStride, camBpp),
          "Camera RGB frame looks blank/uniform");
    if (!cameraPngPath.empty() && camBpp == 3u && camStride == 320u * 3u)
    {
      gz::common::Image img;
      img.SetFromData(camRgbPtr, 320, 240, gz::common::Image::RGB_INT8);
      img.SavePNG(cameraPngPath);
      CHECK(fs::exists(cameraPngPath), "Failed to save camera PNG");
      std::cout << "  -> Dumped RGB camera PNG: " << cameraPngPath << std::endl;
    }

    // 31: RgbdCamera
    const auto &rRgbd = res.results[1];
    CHECK(rRgbd.sensor_id == 31, "RgbdCamera sensor_id mismatch");
    proto::RemoteSensorBufferLease rgbdDepthLease, rgbdRgbLease;
    const float *rgbdDepthPtr = nullptr;
    size_t rgbdDepthN = 0;
    if (rRgbd.depth_buf.IsExternal())
    {
      CHECK(rRgbd.depth_data.empty(),
            "RgbdCamera external buffer reply must omit inline depth_data");
      CHECK(resolveExternal(rRgbd.depth_buf, rgbdDepthLease),
            "Failed to open/pin RgbdCamera external depth buffer");
      rgbdDepthPtr = reinterpret_cast<const float *>(rgbdDepthLease.Data());
      rgbdDepthN = static_cast<size_t>(rgbdDepthLease.ByteLength() / sizeof(float));
    }
    else
    {
      CHECK(!expectExternal,
            "Expected non-inline ExternalBufferDescriptor for RgbdCamera depth");
      rgbdDepthPtr = rRgbd.depth_data.data();
      rgbdDepthN = rRgbd.depth_data.size();
    }
    CHECK(rgbdDepthPtr != nullptr && rgbdDepthN == 160u * 120u,
          "RgbdCamera depth buffer size mismatch");

    const uint8_t *rgbdRgbPtr = nullptr;
    size_t rgbdRgbBytes = 0;
    if (rRgbd.rgb_buf.IsExternal())
    {
      CHECK(rRgbd.rgb_data.empty(),
            "RgbdCamera external buffer reply must omit inline rgb_data");
      CHECK(resolveExternal(rRgbd.rgb_buf, rgbdRgbLease),
            "Failed to open/pin RgbdCamera external RGB buffer");
      rgbdRgbPtr = rgbdRgbLease.Data();
      rgbdRgbBytes = static_cast<size_t>(rgbdRgbLease.ByteLength());
    }
    else
    {
      CHECK(!expectExternal,
            "Expected non-inline ExternalBufferDescriptor for RgbdCamera RGB");
      rgbdRgbPtr = rRgbd.rgb_data.data();
      rgbdRgbBytes = rRgbd.rgb_data.size();
    }
    CHECK(rgbdRgbPtr != nullptr && rgbdRgbBytes >= 160u * 120u * 3u,
          "RgbdCamera RGB buffer size mismatch");
    size_t finiteDepth = 0;
    for (size_t i = 0; i < rgbdDepthN; ++i)
      if (std::isfinite(rgbdDepthPtr[i]) && rgbdDepthPtr[i] > 0.2f &&
          rgbdDepthPtr[i] < 20.0f)
        ++finiteDepth;
    CHECK(finiteDepth > 100, "RgbdCamera expected valid finite depth hits");

    // 32: GpuRays
    const auto &rLidar = res.results[2];
    CHECK(rLidar.sensor_id == 32, "GpuRays sensor_id mismatch");
    proto::RemoteSensorBufferLease lidarDepthLease, lidarIntenLease;
    const float *lidarDepthPtr = nullptr;
    size_t lidarDepthN = 0;
    if (rLidar.depth_buf.IsExternal())
    {
      CHECK(rLidar.depth_data.empty(),
            "GpuRays external buffer reply must omit inline depth_data");
      CHECK(resolveExternal(rLidar.depth_buf, lidarDepthLease),
            "Failed to open/pin GpuRays external depth buffer");
      lidarDepthPtr = reinterpret_cast<const float *>(lidarDepthLease.Data());
      lidarDepthN = static_cast<size_t>(lidarDepthLease.ByteLength() / sizeof(float));
      if (rLidar.intensity_buf.IsExternal())
      {
        CHECK(rLidar.intensity_data.empty(),
              "GpuRays external buffer reply must omit inline intensity_data");
        CHECK(resolveExternal(rLidar.intensity_buf, lidarIntenLease),
              "Failed to open/pin GpuRays external intensity buffer");
      }
    }
    else
    {
      CHECK(!expectExternal,
            "Expected non-inline ExternalBufferDescriptor for GpuRays depth");
      lidarDepthPtr = rLidar.depth_data.data();
      lidarDepthN = rLidar.depth_data.size();
    }
    CHECK(lidarDepthPtr != nullptr && lidarDepthN == 64u * 8u,
          "GpuRays range buffer size mismatch");
    size_t finiteRays = 0;
    for (size_t i = 0; i < lidarDepthN; ++i)
      if (std::isfinite(lidarDepthPtr[i]) && lidarDepthPtr[i] > 0.2f &&
          lidarDepthPtr[i] < 20.0f)
        ++finiteRays;
    CHECK(finiteRays > 10, "GpuRays expected valid finite range hits");

    // 33: ThermalCamera
    const auto &rTherm = res.results[3];
    CHECK(rTherm.sensor_id == 33, "ThermalCamera sensor_id mismatch");
    proto::RemoteSensorBufferLease thermLease;
    const uint16_t *thermPtr = nullptr;
    size_t thermN = 0;
    if (rTherm.thermal_buf.IsExternal())
    {
      CHECK(rTherm.thermal_data.empty(),
            "ThermalCamera external buffer reply must omit inline thermal_data");
      CHECK(resolveExternal(rTherm.thermal_buf, thermLease),
            "Failed to open/pin ThermalCamera external buffer");
      thermPtr = reinterpret_cast<const uint16_t *>(thermLease.Data());
      thermN = static_cast<size_t>(thermLease.ByteLength() / sizeof(uint16_t));
    }
    else
    {
      CHECK(!expectExternal,
            "Expected non-inline ExternalBufferDescriptor for ThermalCamera");
      thermPtr = rTherm.thermal_data.data();
      thermN = rTherm.thermal_data.size();
    }
    CHECK(thermPtr != nullptr && thermN == 128u * 96u,
          "ThermalCamera buffer size mismatch");
    uint16_t maxTherm = 0;
    for (size_t i = 0; i < thermN; ++i)
      if (thermPtr[i] > maxTherm) maxTherm = thermPtr[i];
    CHECK(maxTherm > 0, "ThermalCamera expected non-zero temperature readings");

    // 34: SegmentationCamera
    const auto &rSeg = res.results[4];
    CHECK(rSeg.sensor_id == 34, "SegmentationCamera sensor_id mismatch");
    proto::RemoteSensorBufferLease segSemLease, segRgbLease;
    const uint32_t *segPtr = nullptr;
    size_t segN = 0;
    if (rSeg.semantic_buf.IsExternal())
    {
      CHECK(rSeg.semantic_id_data.empty(),
            "SegmentationCamera external buffer reply must omit inline semantic_id_data");
      CHECK(resolveExternal(rSeg.semantic_buf, segSemLease),
            "Failed to open/pin SegmentationCamera external semantic buffer");
      segPtr = reinterpret_cast<const uint32_t *>(segSemLease.Data());
      segN = static_cast<size_t>(segSemLease.ByteLength() / sizeof(uint32_t));
      if (rSeg.rgb_buf.IsExternal())
      {
        CHECK(rSeg.rgb_data.empty(),
              "SegmentationCamera external buffer reply must omit inline rgb_data");
        CHECK(resolveExternal(rSeg.rgb_buf, segRgbLease),
              "Failed to open/pin SegmentationCamera external RGB buffer");
      }
    }
    else
    {
      CHECK(!expectExternal,
            "Expected non-inline ExternalBufferDescriptor for SegmentationCamera");
      segPtr = rSeg.semantic_id_data.data();
      segN = rSeg.semantic_id_data.size();
    }
    CHECK(segPtr != nullptr && segN == 128u * 96u,
          "SegmentationCamera buffer size mismatch");
    size_t boxLabelHits = 0;
    for (size_t i = 0; i < segN; ++i)
      if (segPtr[i] == 7u) ++boxLabelHits;
    CHECK(boxLabelHits > 50,
          "SegmentationCamera expected pixels labeled 7 (target_box)");

    std::cout << "[PASS] 8. SensorBatchQueryable (5 sensors in 1 RPC, ext_planes="
              << extPlaneCount << ", kind=" << static_cast<int>(observedExtKind)
              << ": Cam=" << rCam.render_ms << "ms, "
              << "RGBD=" << rRgbd.render_ms << "ms [" << finiteDepth
              << " depth hits], "
              << "Lidar=" << rLidar.render_ms << "ms [" << finiteRays
              << " ray hits], "
              << "Thermal=" << rTherm.render_ms << "ms [max=" << maxTherm
              << "], "
              << "Seg=" << rSeg.render_ms << "ms [label7=" << boxLabelHits
              << " px])" << std::endl;
  }

  // 10b. RendererSettingsQueryable (Get, SetFeatures for Shadows, ResetDefaults)
  {
    proto::RendererSettingsRequest req;
    req.op = static_cast<uint8_t>(proto::RendererSettingsOp::Get);
    proto::RendererSettingsReply rep;
    CHECK(guiTransport.CallRendererSettings(session, req, rep, 3000),
          "RendererSettings Get failed");
    CHECK(rep.ok == 1, "RendererSettings Get ok != 1");
    CHECK(!rep.current.backend_name.empty(),
          "RendererSettings expected non-empty backend_name");
    const bool isOgre2 = (rep.current.backend_name == "Ogre2");
    const uint32_t origEnabled = rep.current.enabled_features;
    if (isOgre2)
    {
      CHECK(rep.current.supported_features == proto::kFeatureShadows,
            "RendererSettings expected supported_features == kFeatureShadows");
      CHECK((rep.current.enabled_features & proto::kFeatureShadows) != 0u,
            "RendererSettings expected shadows initially enabled");

      // Disable Shadows live
      proto::RendererSettingsRequest offReq;
      offReq.op = static_cast<uint8_t>(proto::RendererSettingsOp::SetFeatures);
      offReq.feature_mask = proto::kFeatureShadows | proto::kFeatureIbl;
      offReq.feature_values = proto::kFeatureIbl;  // Shadows OFF, unsupported IBL ignored
      proto::RendererSettingsReply offRep;
      CHECK(guiTransport.CallRendererSettings(session, offReq, offRep, 3000),
            "RendererSettings SetFeatures(off) failed");
      CHECK(offRep.ok == 1, "RendererSettings SetFeatures(off) ok != 1");
      CHECK((offRep.current.enabled_features & proto::kFeatureShadows) == 0u,
            "RendererSettings expected shadows disabled");
      CHECK((offRep.current.enabled_features & proto::kFeatureIbl) == 0u,
            "RendererSettings must not enable unsupported IBL bit");
    }
    else if ((rep.current.supported_features & proto::kFeatureShadows) != 0u)
    {
      proto::RendererSettingsRequest offReq;
      offReq.op = static_cast<uint8_t>(proto::RendererSettingsOp::SetFeatures);
      offReq.feature_mask = proto::kFeatureShadows;
      offReq.feature_values = 0u;
      proto::RendererSettingsReply offRep;
      CHECK(guiTransport.CallRendererSettings(session, offReq, offRep, 3000),
            "RendererSettings SetFeatures(off) failed");
      CHECK(offRep.ok == 1, "RendererSettings SetFeatures(off) ok != 1");
      CHECK((offRep.current.enabled_features & proto::kFeatureShadows) == 0u,
            "RendererSettings expected shadows disabled");
    }

    // ResetDefaults restores original feature mask
    proto::RendererSettingsRequest resetReq;
    resetReq.op = static_cast<uint8_t>(proto::RendererSettingsOp::ResetDefaults);
    proto::RendererSettingsReply resetRep;
    CHECK(guiTransport.CallRendererSettings(session, resetReq, resetRep, 3000),
          "RendererSettings ResetDefaults failed");
    CHECK(resetRep.ok == 1, "RendererSettings ResetDefaults ok != 1");
    CHECK(resetRep.current.enabled_features == origEnabled,
          "RendererSettings ResetDefaults expected original features restored");

    std::cout << "[PASS] 9. RendererSettingsQueryable (backend="
              << rep.current.backend_name
              << ", shadows toggle off/reset verified)" << std::endl;
  }

  // 11. GUI disconnect -> verify gui/<cid> GC without affecting world/*
  {
    auto discPub = guiTransport.DeclarePublisher(
        proto::topics::ClientDisconnectPub(session), true);
    proto::ClientDisconnect dc;
    dc.client_id = guiRep.client_id;
    dc.namespace_prefix = "gui/" + std::to_string(guiRep.client_id);
    CHECK(discPub->Publish(proto::Encode(dc), false),
          "Failed to publish ClientDisconnect");
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    // Verify authoritative world still intact via SceneMeta
    proto::SceneMetaRequest mr;
    mr.client_id = authRep.client_id;
    proto::SceneMetaReply mrep;
    CHECK(authTransport.CallSceneMeta(session, mr, mrep, 3000),
          "SceneMeta after GUI disconnect failed");
    CHECK(mrep.entries.size() >= 3,
          "World entities must survive GUI disconnect");
    std::cout << "[PASS] 10. ClientDisconnect GC (world intact: "
              << mrep.entries.size() << " entries)" << std::endl;
  }

  // 12. RemoteSensorBufferInterface E2E parity via gz::rendering remote engine
  if (requireExternal ||
      (authRep.backend_name.find("gz_remote_ogre2_server") != std::string::npos &&
       proto::PreferredSensorBufferKind() != proto::BufferKind::InlineCpu))
  {
    std::map<std::string, std::string> rparams;
    rparams["endpoint"] = endpoint;
    rparams["session"] = session;
    rparams["role"] = "overlay_client";
    auto *rEngine = gz::rendering::engine("remote", rparams);
    CHECK(rEngine != nullptr, "Failed to load gz-rendering remote engine");

    gz::rendering::ScenePtr rScene;
    struct EngineGuard
    {
      gz::rendering::RenderEngine *eng = nullptr;
      gz::rendering::ScenePtr *scenePtr = nullptr;
      ~EngineGuard()
      {
        if (eng && scenePtr && *scenePtr)
        {
          eng->DestroyScene(*scenePtr);
          scenePtr->reset();
        }
        gz::rendering::unloadEngine("remote");
      }
    } engineGuard{rEngine, &rScene};

    rScene = rEngine->CreateScene("smoke_ext_buf_scene");
    CHECK(rScene != nullptr, "Failed to create RemoteScene");

    auto rCam = rScene->CreateCamera("ext_rgb_cam");
    CHECK(rCam != nullptr, "Failed to create RemoteCamera");
    rCam->SetImageWidth(160);
    rCam->SetImageHeight(120);
    rCam->SetImageFormat(gz::rendering::PF_R8G8B8);
    const gz::math::Pose3d camPose(
        sensorPose.px, sensorPose.py, sensorPose.pz,
        sensorPose.qw, sensorPose.qx, sensorPose.qy, sensorPose.qz);
    rCam->SetLocalPose(camPose);
    rScene->RootVisual()->AddChild(rCam);

    auto rDepth = rScene->CreateDepthCamera("ext_rgbd_cam");
    CHECK(rDepth != nullptr, "Failed to create RemoteDepthCamera");
    rDepth->SetImageWidth(160);
    rDepth->SetImageHeight(120);
    rDepth->SetNearClipPlane(0.1);
    rDepth->SetFarClipPlane(25.0);
    rDepth->SetLocalPose(camPose);
    rScene->RootVisual()->AddChild(rDepth);

    auto rLidar = rScene->CreateGpuRays("ext_gpu_lidar");
    CHECK(rLidar != nullptr, "Failed to create RemoteGpuRays");
    rLidar->SetNearClipPlane(0.1);
    rLidar->SetFarClipPlane(25.0);
    rLidar->SetAngleMin(-0.8);
    rLidar->SetAngleMax(0.8);
    rLidar->SetVerticalAngleMin(-0.25);
    rLidar->SetVerticalAngleMax(0.25);
    rLidar->SetRayCount(64);
    rLidar->SetVerticalRayCount(8);
    rLidar->SetLocalPose(camPose);
    rScene->RootVisual()->AddChild(rLidar);

    std::vector<float> cbDepth;
    auto depthConn = rDepth->ConnectNewDepthFrame(
        [&cbDepth](const float *_scan, unsigned int _w, unsigned int _h,
                   unsigned int, const std::string &) {
          cbDepth.assign(_scan, _scan + static_cast<size_t>(_w) * _h);
        });
    std::vector<float> cbLidar;
    auto lidarConn = rLidar->ConnectNewGpuRaysFrame(
        [&cbLidar](const float *_scan, unsigned int _w, unsigned int _h,
                   unsigned int _ch, const std::string &) {
          cbLidar.assign(_scan, _scan + static_cast<size_t>(_w) * _h * _ch);
        });

    rScene->PreRender();

    auto camImg = rCam->CreateImage();
    rCam->Capture(camImg);
    rDepth->Render();
    rDepth->PostRender();
    rLidar->Render();
    rLidar->PostRender();

    auto camIface = std::dynamic_pointer_cast<proto::RemoteSensorBufferInterface>(rCam);
    auto depthIface = std::dynamic_pointer_cast<proto::RemoteSensorBufferInterface>(rDepth);
    auto lidarIface = std::dynamic_pointer_cast<proto::RemoteSensorBufferInterface>(rLidar);
    CHECK(camIface && depthIface && lidarIface,
          "Remote sensors must implement RemoteSensorBufferInterface");

    CHECK(camIface->HasExternalBuffer(proto::SensorPlane::Rgb),
          "RemoteCamera must report HasExternalBuffer(Rgb)");
    proto::RemoteSensorBufferLease camLease;
    CHECK(camIface->LatestExternalBuffer(proto::SensorPlane::Rgb, camLease) &&
              camLease.Valid() &&
              camLease.Kind() != proto::BufferKind::InlineCpu &&
              camLease.ByteLength() >= 160u * 120u * 3u,
          "RemoteCamera LatestExternalBuffer(Rgb) invalid");
    {
      const auto &cv = camLease.View();
      const uint32_t cbpp =
          (cv.pixel_format == static_cast<uint32_t>(gz::rendering::PF_R8G8B8A8))
              ? 4u : 3u;
      const uint32_t cstride =
          (cv.stride_bytes >= 160u * cbpp) ? cv.stride_bytes : (160u * cbpp);
      CHECK(static_cast<uint64_t>(cstride) * 120u <= camLease.ByteLength(),
            "RemoteCamera external buffer stride/length mismatch");
      const auto *imgData = camImg.Data<uint8_t>();
      for (uint32_t y = 0; y < 120u; ++y)
      {
        const uint8_t *srow = camLease.Data() + static_cast<size_t>(y) * cstride;
        const uint8_t *drow = imgData + static_cast<size_t>(y) * 160u * 3u;
        for (uint32_t x = 0; x < 160u; ++x)
        {
          CHECK(srow[x * cbpp + 0] == drow[x * 3 + 0] &&
                    srow[x * cbpp + 1] == drow[x * 3 + 1] &&
                    srow[x * cbpp + 2] == drow[x * 3 + 2],
                "RemoteCamera external buffer pixels differ from Camera::Copy(Image)");
        }
      }
      CHECK(HasNonUniformPixels(camLease.Data(), 160, 120, cstride, cbpp),
            "RemoteCamera external RGB image looks blank");
    }

    CHECK(depthIface->HasExternalBuffer(proto::SensorPlane::Depth),
          "RemoteDepthCamera must report HasExternalBuffer(Depth)");
    proto::RemoteSensorBufferLease depthLease;
    CHECK(depthIface->LatestExternalBuffer(proto::SensorPlane::Depth, depthLease) &&
              depthLease.Valid() &&
              depthLease.Kind() != proto::BufferKind::InlineCpu &&
              depthLease.ByteLength() == 160u * 120u * sizeof(float),
          "RemoteDepthCamera LatestExternalBuffer(Depth) invalid");
    CHECK(cbDepth.size() == 160u * 120u &&
              std::memcmp(depthLease.Data(), cbDepth.data(),
                          depthLease.ByteLength()) == 0,
          "RemoteDepthCamera external depth bytes differ from callback");

    CHECK(lidarIface->HasExternalBuffer(proto::SensorPlane::Depth),
          "RemoteGpuRays must report HasExternalBuffer(Depth)");
    proto::RemoteSensorBufferLease lidarLease;
    CHECK(lidarIface->LatestExternalBuffer(proto::SensorPlane::Depth, lidarLease) &&
              lidarLease.Valid() &&
              lidarLease.Kind() != proto::BufferKind::InlineCpu &&
              lidarLease.ByteLength() == 64u * 8u * sizeof(float),
          "RemoteGpuRays LatestExternalBuffer(Depth) invalid");
    CHECK(cbLidar.size() == 64u * 8u * 3u, "RemoteGpuRays callback size mismatch");
    const float *extRanges = reinterpret_cast<const float *>(lidarLease.Data());
    for (size_t i = 0; i < 64u * 8u; ++i)
    {
      CHECK(std::memcmp(&extRanges[i], &cbLidar[i * 3u], sizeof(float)) == 0,
            "RemoteGpuRays external range differs from callback");
    }

    const int kindInt = static_cast<int>(camLease.Kind());
    const uint32_t ioId = camLease.IosurfaceId();
    camLease.Release();
    depthLease.Release();
    lidarLease.Release();
    depthConn.reset();
    lidarConn.reset();

    std::cout << "[PASS] 11. RemoteSensorBufferInterface E2E parity (kind="
              << kindInt << ", cam_iosurface_id=" << ioId
              << ", Cam+Depth+Lidar byte-exact)" << std::endl;
  }

  std::cout << "[ALL PASS] gz_remote_ogre2_server Wire Protocol v2 smoke test "
               "succeeded!"
            << std::endl;
  return 0;
}
