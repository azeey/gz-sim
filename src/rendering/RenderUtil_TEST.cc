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

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <map>
#include <string>

#include <sdf/Box.hh>
#include <sdf/Camera.hh>
#include <sdf/Collision.hh>
#include <sdf/Geometry.hh>
#include <sdf/Joint.hh>
#include <sdf/Light.hh>
#include <sdf/Plane.hh>
#include <sdf/Scene.hh>
#include <sdf/Sensor.hh>
#include <sdf/Visual.hh>

#include <gz/math/Inertial.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>

#include <gz/rendering/GraphicsAPI.hh>
#include <gz/rendering/Grid.hh>
#include <gz/rendering/LightVisual.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/ThermalCamera.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/remote/RemoteViewportInterface.hh>

#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/Types.hh"
#include "gz/sim/components/CastShadows.hh"
#include "gz/sim/components/Collision.hh"
#include "gz/sim/components/Geometry.hh"
#include "gz/sim/components/Inertial.hh"
#include "gz/sim/components/LaserRetro.hh"
#include "gz/sim/components/Light.hh"
#include "gz/sim/components/LightCmd.hh"
#include "gz/sim/components/Link.hh"
#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/components/ParentEntity.hh"
#include "gz/sim/components/Pose.hh"
#include "gz/sim/components/Scene.hh"
#include "gz/sim/components/SemanticLabel.hh"
#include "gz/sim/components/Sensor.hh"
#include "gz/sim/components/SourceFilePath.hh"
#include "gz/sim/components/Temperature.hh"
#include "gz/sim/components/TemperatureRange.hh"
#include "gz/sim/components/ThermalCamera.hh"
#include "gz/sim/components/Transparency.hh"
#include "gz/sim/components/Visibility.hh"
#include "gz/sim/components/Visual.hh"
#include "gz/sim/components/World.hh"
#include "gz/sim/rendering/RenderUtil.hh"
#include "gz/sim/rendering/SceneManager.hh"

using namespace gz;
using namespace gz::sim;

namespace
{
struct TestWorldEntities
{
  Entity world{kNullEntity};
  Entity model{kNullEntity};
  Entity link{kNullEntity};
  Entity visual{kNullEntity};
  Entity collision{kNullEntity};
  Entity light{kNullEntity};
};

TestWorldEntities PopulateTestWorld(EntityComponentManager &_ecm)
{
  TestWorldEntities ids;
  ids.world = _ecm.CreateEntity();
  _ecm.CreateComponent(ids.world, components::World());
  _ecm.CreateComponent(ids.world, components::Name("test_world"));
  sdf::Scene sceneSdf;
  sceneSdf.SetGrid(true);
  _ecm.CreateComponent(ids.world, components::Scene(sceneSdf));

  ids.model = _ecm.CreateEntity();
  _ecm.CreateComponent(ids.model, components::Model());
  _ecm.CreateComponent(ids.model, components::Name("box_model"));
  _ecm.CreateComponent(ids.model, components::Pose(math::Pose3d(1, 2, 3, 0, 0, 0)));
  _ecm.CreateComponent(ids.model, components::ParentEntity(ids.world));

  ids.link = _ecm.CreateEntity();
  _ecm.CreateComponent(ids.link, components::Link());
  _ecm.CreateComponent(ids.link, components::Name("box_link"));
  _ecm.CreateComponent(ids.link, components::Pose(math::Pose3d::Zero));
  _ecm.CreateComponent(ids.link, components::ParentEntity(ids.model));
  math::Inertiald inertial;
  inertial.SetMassMatrix(math::MassMatrix3d(1.0, {0.1, 0.1, 0.1}, {0, 0, 0}));
  _ecm.CreateComponent(ids.link, components::Inertial(inertial));

  sdf::Geometry geom;
  geom.SetType(sdf::GeometryType::BOX);
  sdf::Box box;
  box.SetSize(math::Vector3d(1.0, 1.0, 1.0));
  geom.SetBoxShape(box);

  ids.visual = _ecm.CreateEntity();
  _ecm.CreateComponent(ids.visual, components::Visual());
  _ecm.CreateComponent(ids.visual, components::Name("box_visual"));
  _ecm.CreateComponent(ids.visual, components::Pose(math::Pose3d::Zero));
  _ecm.CreateComponent(ids.visual, components::Geometry(geom));
  _ecm.CreateComponent(ids.visual, components::CastShadows(true));
  _ecm.CreateComponent(ids.visual, components::Transparency(0.0f));
  _ecm.CreateComponent(ids.visual, components::VisibilityFlags(0xFFFFFFFFu));
  _ecm.CreateComponent(ids.visual, components::ParentEntity(ids.link));

  sdf::Collision colSdf;
  colSdf.SetName("box_collision");
  colSdf.SetGeom(geom);
  ids.collision = _ecm.CreateEntity();
  _ecm.CreateComponent(ids.collision, components::Collision());
  _ecm.CreateComponent(ids.collision, components::Name("box_collision"));
  _ecm.CreateComponent(ids.collision, components::Pose(math::Pose3d::Zero));
  _ecm.CreateComponent(ids.collision, components::Geometry(geom));
  _ecm.CreateComponent(ids.collision, components::CollisionElement(colSdf));
  _ecm.CreateComponent(ids.collision, components::ParentEntity(ids.link));

  sdf::Light lightSdf;
  lightSdf.SetName("sun");
  lightSdf.SetType(sdf::LightType::DIRECTIONAL);
  ids.light = _ecm.CreateEntity();
  _ecm.CreateComponent(ids.light, components::Light(lightSdf));
  _ecm.CreateComponent(ids.light, components::Name("sun"));
  _ecm.CreateComponent(ids.light, components::Pose(math::Pose3d::Zero));
  _ecm.CreateComponent(ids.light, components::ParentEntity(ids.world));

  return ids;
}
}  // namespace

/////////////////////////////////////////////////
TEST(RenderUtilTest, EngineParamsAndOverlayAccessors)
{
  RenderUtil renderUtil;
  EXPECT_FALSE(renderUtil.OverlayClient());
  EXPECT_TRUE(renderUtil.EngineParams().empty());

  std::map<std::string, std::string> params{
      {"endpoint", "tcp/127.0.0.1:17447"},
      {"sensor_endpoints",
       "tcp/127.0.0.1:17448,tcp/127.0.0.1:17449,tcp/127.0.0.1:17450"},
      {"session", "unit_test_sess"},
      {"role", "authoritative"}};
  renderUtil.SetEngineParams(params);
  EXPECT_EQ(params, renderUtil.EngineParams());

  renderUtil.SetOverlayClient(true);
  EXPECT_TRUE(renderUtil.OverlayClient());
  renderUtil.SetOverlayClient(false);
  EXPECT_FALSE(renderUtil.OverlayClient());
}

/////////////////////////////////////////////////
TEST(RenderUtilTest, SceneManagerMirroredVisualLifecycle)
{
  rendering::unloadEngine("remote");
  std::map<std::string, std::string> params{
      {"offline", "true"},
      {"role", "overlay_client"}};
  auto *engine = rendering::engine("remote", params);
  ASSERT_NE(nullptr, engine);
  EXPECT_EQ(rendering::GraphicsAPI::REMOTE, engine->GraphicsAPI());

  auto scene = engine->CreateScene("mirror_lifecycle_scene");
  ASSERT_NE(nullptr, scene);

  SceneManager sm;
  sm.SetScene(scene);
  sm.SetWorldId(1);

  auto serverLinkVis = scene->CreateVisual("server_link");
  ASSERT_NE(nullptr, serverLinkVis);
  scene->RootVisual()->AddChild(serverLinkVis);

  const Entity linkId = 42;
  const Entity colId = 43;
  EXPECT_TRUE(sm.RegisterMirroredVisual(linkId, serverLinkVis));
  EXPECT_TRUE(sm.HasEntity(linkId));
  EXPECT_TRUE(sm.IsMirroredEntity(linkId));
  EXPECT_EQ(serverLinkVis, sm.VisualById(linkId));
  EXPECT_EQ(serverLinkVis, sm.NodeById(linkId));

  // GUI-owned collision visual attaches to the mirrored parent visual.
  sdf::Geometry geom;
  geom.SetType(sdf::GeometryType::BOX);
  sdf::Box box;
  box.SetSize(math::Vector3d(1, 1, 1));
  geom.SetBoxShape(box);
  sdf::Collision colSdf;
  colSdf.SetName("box_col");
  colSdf.SetGeom(geom);

  auto colVis = sm.CreateCollision(colId, colSdf, linkId);
  ASSERT_NE(nullptr, colVis);
  EXPECT_TRUE(sm.HasEntity(colId));
  EXPECT_FALSE(sm.IsMirroredEntity(colId));
  EXPECT_TRUE(colVis->HasUserData("gui-only"));
  EXPECT_EQ(serverLinkVis, colVis->Parent());
  const std::string colName = colVis->Name();

  // Removing a mirrored entity unregisters it WITHOUT destroying the server's
  // visual in the scene.
  sm.RemoveEntity(linkId);
  EXPECT_FALSE(sm.HasEntity(linkId));
  EXPECT_FALSE(sm.IsMirroredEntity(linkId));
  EXPECT_EQ(serverLinkVis, scene->VisualByName("server_link"));

  // Removing a GUI-owned collision visual destroys it from the scene.
  sm.RemoveEntity(colId);
  EXPECT_FALSE(sm.HasEntity(colId));
  EXPECT_EQ(nullptr, scene->VisualByName(colName));

  sm.Clear();
  engine->DestroyScene(scene);
  rendering::unloadEngine("remote");
}

/////////////////////////////////////////////////
TEST(RenderUtilTest, OverlayClientSkipsWorldAndRunsGuiOverlays)
{
  rendering::unloadEngine("remote");
  std::map<std::string, std::string> params{
      {"offline", "true"},
      {"role", "overlay_client"}};
  auto *engine = rendering::engine("remote", params);
  ASSERT_NE(nullptr, engine);

  auto scene = engine->CreateScene("overlay_client_scene");
  ASSERT_NE(nullptr, scene);
  auto remoteScene =
      std::dynamic_pointer_cast<rendering::remote::RemoteSceneInterface>(scene);
  ASSERT_NE(nullptr, remoteScene);
  EXPECT_TRUE(remoteScene->IsOverlayClient());

  EntityComponentManager ecm;
  const auto ids = PopulateTestWorld(ecm);
  UpdateInfo info;
  info.iterations = 1;
  info.simTime = std::chrono::milliseconds(16);

  RenderUtil renderUtil;
  // Intentionally call UpdateFromECM BEFORE SetScene (matching GzSceneManager
  // startup order) to verify queued server entities are still skipped.
  renderUtil.UpdateFromECM(info, ecm);
  renderUtil.SetScene(scene);
  EXPECT_TRUE(renderUtil.OverlayClient());

  renderUtil.Update();

  // World light and world model/link/visual must NOT be duplicated.
  EXPECT_EQ(0u, scene->LightCount());
  EXPECT_EQ(nullptr, scene->VisualByName("box_model"));
  EXPECT_EQ(nullptr, scene->VisualByName("box_model::box_link"));
  EXPECT_EQ(nullptr, scene->VisualByName("box_model::box_link::box_visual"));

  // Grid (GUI-only) MUST still be created.
  bool foundGrid = false;
  for (unsigned int i = 0; i < scene->VisualCount(); ++i)
  {
    auto v = scene->VisualByIndex(i);
    for (unsigned int g = 0; v && g < v->GeometryCount(); ++g)
    {
      if (std::dynamic_pointer_cast<rendering::Grid>(v->GeometryByIndex(g)))
        foundGrid = true;
    }
  }
  EXPECT_TRUE(foundGrid);

  // Simulate mirrored server visuals bound in SceneManager (as SyncSceneMeta
  // does when connected to a live renderer).
  auto mirroredLink = scene->CreateVisual("box_model::box_link");
  auto mirroredVis = scene->CreateVisual("box_model::box_link::box_visual");
  mirroredLink->SetLocalPose(math::Pose3d(1, 2, 3, 0, 0, 0));
  mirroredLink->SetUserData("gazebo-entity", static_cast<uint64_t>(ids.link));
  mirroredLink->SetUserData("pause-update", static_cast<int>(0));
  mirroredVis->SetUserData("gazebo-entity", static_cast<uint64_t>(ids.visual));
  mirroredVis->SetUserData("pause-update", static_cast<int>(0));
  scene->RootVisual()->AddChild(mirroredLink);
  mirroredLink->AddChild(mirroredVis);
  ASSERT_TRUE(renderUtil.SceneManager().RegisterMirroredVisual(
      ids.link, mirroredLink));
  ASSERT_TRUE(renderUtil.SceneManager().RegisterMirroredVisual(
      ids.visual, mirroredVis));

  // Pose updates in ECM must NOT overwrite server-owned mirrored poses.
  ecm.Component<components::Pose>(ids.link)->Data() =
      math::Pose3d(9, 8, 7, 0, 0, 0);
  info.iterations = 2;
  renderUtil.UpdateFromECM(info, ecm);
  renderUtil.Update();
  EXPECT_EQ(math::Pose3d(1, 2, 3, 0, 0, 0), mirroredLink->LocalPose());

  // GUI-only overlays (collision, wireframe, transparency, inertia, COM) must
  // all execute cleanly against the mirrored entities.
  renderUtil.ViewCollisions(ids.model);
  renderUtil.ViewWireframes(ids.model);
  renderUtil.ViewTransparent(ids.model);
  renderUtil.ViewInertia(ids.model);
  renderUtil.ViewCOM(ids.model);
  info.iterations = 3;
  renderUtil.UpdateFromECM(info, ecm);
  renderUtil.Update();

  EXPECT_NE(nullptr, renderUtil.SceneManager().VisualById(ids.collision));
  EXPECT_TRUE(mirroredVis->Wireframe());

  // Toggle transparency & wireframe off cleanly.
  renderUtil.ViewTransparent(ids.model);
  renderUtil.ViewWireframes(ids.model);
  EXPECT_FALSE(mirroredVis->Wireframe());

  // Selection highlight / deselect works on mirrored visual.
  renderUtil.SetSelectedEntity(mirroredVis);
  EXPECT_EQ(1u, renderUtil.SelectedEntities().size());
  EXPECT_EQ(ids.visual, renderUtil.SelectedEntities().front());
  renderUtil.DeselectAllEntities();
  EXPECT_TRUE(renderUtil.SelectedEntities().empty());

  engine->DestroyScene(scene);
  rendering::unloadEngine("remote");
}

/////////////////////////////////////////////////
TEST(RenderUtilTest, StandaloneModePreservesFullSceneCreation)
{
  rendering::unloadEngine("remote");
  std::map<std::string, std::string> params{
      {"offline", "true"},
      {"role", "standalone"}};
  auto *engine = rendering::engine("remote", params);
  ASSERT_NE(nullptr, engine);

  auto scene = engine->CreateScene("standalone_scene");
  ASSERT_NE(nullptr, scene);
  auto remoteScene =
      std::dynamic_pointer_cast<rendering::remote::RemoteSceneInterface>(scene);
  ASSERT_NE(nullptr, remoteScene);
  EXPECT_FALSE(remoteScene->IsOverlayClient());
  EXPECT_EQ("standalone", remoteScene->Role());

  EntityComponentManager ecm;
  const auto ids = PopulateTestWorld(ecm);
  UpdateInfo info;
  info.iterations = 1;
  info.simTime = std::chrono::milliseconds(16);

  RenderUtil renderUtil;
  renderUtil.SetScene(scene);
  EXPECT_FALSE(renderUtil.OverlayClient());

  renderUtil.UpdateFromECM(info, ecm);
  renderUtil.Update();

  // In standalone mode, existing creation behavior is preserved 100%.
  EXPECT_EQ(1u, scene->LightCount());
  EXPECT_NE(nullptr, renderUtil.SceneManager().VisualById(ids.model));
  EXPECT_NE(nullptr, renderUtil.SceneManager().VisualById(ids.link));
  EXPECT_NE(nullptr, renderUtil.SceneManager().VisualById(ids.visual));
  EXPECT_NE(nullptr, renderUtil.SceneManager().NodeById(ids.light));

  engine->DestroyScene(scene);
  rendering::unloadEngine("remote");
}

/////////////////////////////////////////////////
TEST(RenderUtilTest, DebugVisualsGuiVisibilityAndCollisionDisambiguation)
{
  rendering::unloadEngine("remote");
  std::map<std::string, std::string> params{
      {"offline", "true"},
      {"role", "standalone"}};
  auto *engine = rendering::engine("remote", params);
  ASSERT_NE(nullptr, engine);

  auto scene = engine->CreateScene("debug_visuals_scene");
  ASSERT_NE(nullptr, scene);

  SceneManager sm;
  sm.SetScene(scene);
  sm.SetWorldId(1);

  sdf::Link linkSdf;
  linkSdf.SetName("link_0");
  auto linkVis = sm.CreateLink(10, linkSdf, 1);
  ASSERT_NE(nullptr, linkVis);

  sdf::Geometry geom;
  geom.SetType(sdf::GeometryType::BOX);
  sdf::Box box;
  box.SetSize(math::Vector3d(1.0, 1.0, 1.0));
  geom.SetBoxShape(box);

  // Create visual and collision sharing the exact same SDF name ("box").
  sdf::Visual visSdf;
  visSdf.SetName("box");
  visSdf.SetGeom(geom);
  auto realVis = sm.CreateVisual(11, visSdf, 10);
  ASSERT_NE(nullptr, realVis);

  sdf::Collision colSdf;
  colSdf.SetName("box");
  colSdf.SetGeom(geom);
  auto colVis = sm.CreateCollision(12, colSdf, 10);
  ASSERT_NE(nullptr, colVis);
  EXPECT_NE(realVis, colVis);
  EXPECT_NE(realVis->Name(), colVis->Name());
  EXPECT_EQ(GZ_VISIBILITY_GUI, colVis->VisibilityFlags());
  ASSERT_TRUE(colVis->HasUserData("gui-only"));
  EXPECT_TRUE(std::get<bool>(colVis->UserData("gui-only")));
  ASSERT_GT(colVis->GeometryCount(), 0u);
  auto colMat = colVis->GeometryByIndex(0)->Material();
  ASSERT_NE(nullptr, colMat);
  EXPECT_NEAR(0.3, colMat->Transparency(), 1e-3);
  EXPECT_FALSE(colMat->CastShadows());

  math::Inertiald inertial;
  inertial.SetMassMatrix(math::MassMatrix3d(2.0, {0.2, 0.2, 0.2}, {0, 0, 0}));

  auto comVis = sm.CreateCOMVisual(13, inertial, 10);
  ASSERT_NE(nullptr, comVis);
  EXPECT_EQ(GZ_VISIBILITY_GUI, comVis->VisibilityFlags());
  EXPECT_TRUE(std::get<bool>(comVis->UserData("gui-only")));

  auto inertiaVis = sm.CreateInertiaVisual(14, inertial, 10);
  ASSERT_NE(nullptr, inertiaVis);
  EXPECT_EQ(GZ_VISIBILITY_GUI, inertiaVis->VisibilityFlags());
  EXPECT_TRUE(std::get<bool>(inertiaVis->UserData("gui-only")));

  sdf::Joint fixedJoint;
  fixedJoint.SetName("fixed_j");
  fixedJoint.SetType(sdf::JointType::FIXED);
  auto jointVis = sm.CreateJointVisual(15, fixedJoint, 10, 1);
  ASSERT_NE(nullptr, jointVis);
  EXPECT_EQ(GZ_VISIBILITY_GUI, jointVis->VisibilityFlags());
  EXPECT_TRUE(std::get<bool>(jointVis->UserData("gui-only")));

  // Fixed joint attached to worldId (parent == nullptr) must not crash.
  sdf::Joint worldFixedJoint;
  worldFixedJoint.SetName("world_fixed_j");
  worldFixedJoint.SetType(sdf::JointType::FIXED);
  auto worldJointVis = sm.CreateJointVisual(16, worldFixedJoint, 1, 1);
  ASSERT_NE(nullptr, worldJointVis);
  EXPECT_EQ(GZ_VISIBILITY_GUI, worldJointVis->VisibilityFlags());

  // Overlay-style LightVisual attached directly to world root without a local
  // rendering::Light parent.
  sdf::Light lightSdf;
  lightSdf.SetName("spot_light");
  lightSdf.SetType(sdf::LightType::SPOT);
  lightSdf.SetRawPose(math::Pose3d(1, 2, 3, 0, 0, 0));
  lightSdf.SetVisualize(true);
  auto lightVis = sm.CreateLightVisual(17, lightSdf, "spot_light", 1);
  ASSERT_NE(nullptr, lightVis);
  EXPECT_EQ(GZ_VISIBILITY_GUI, lightVis->VisibilityFlags());
  EXPECT_TRUE(std::get<bool>(lightVis->UserData("gui-only")));
  EXPECT_EQ(math::Pose3d(1, 2, 3, 0, 0, 0), lightVis->LocalPose());

  sm.Clear();
  engine->DestroyScene(scene);
  rendering::unloadEngine("remote");
}

/////////////////////////////////////////////////
TEST(RenderUtilTest, OverlayClientLightVisualLifecycleAndToggle)
{
  rendering::unloadEngine("remote");
  std::map<std::string, std::string> params{
      {"offline", "true"},
      {"role", "overlay_client"}};
  auto *engine = rendering::engine("remote", params);
  ASSERT_NE(nullptr, engine);

  auto scene = engine->CreateScene("overlay_light_visual_scene");
  ASSERT_NE(nullptr, scene);

  EntityComponentManager ecm;
  const auto ids = PopulateTestWorld(ecm);
  ecm.Component<components::Pose>(ids.light)->Data() =
      math::Pose3d(0, 0, 10, 0, 0, 0);

  UpdateInfo info;
  info.iterations = 1;
  info.simTime = std::chrono::milliseconds(16);

  RenderUtil renderUtil;
  renderUtil.SetScene(scene);
  EXPECT_TRUE(renderUtil.OverlayClient());

  renderUtil.UpdateFromECM(info, ecm);
  renderUtil.Update();

  // World light must NOT be duplicated, while its GUI-only LightVisual MUST
  // be created with GZ_VISIBILITY_GUI and matching pose.
  EXPECT_EQ(0u, scene->LightCount());
  auto sunVis = scene->VisualByName("sunVisual");
  ASSERT_NE(nullptr, sunVis);
  EXPECT_EQ(GZ_VISIBILITY_GUI, sunVis->VisibilityFlags());
  ASSERT_TRUE(sunVis->HasUserData("gui-only"));
  EXPECT_TRUE(std::get<bool>(sunVis->UserData("gui-only")));
  EXPECT_EQ(math::Pose3d(0, 0, 10, 0, 0, 0), sunVis->LocalPose());
  // Synthetic ID must not collide with lightEntity + 1.
  ASSERT_TRUE(sunVis->HasUserData("gazebo-entity"));
  EXPECT_NE(static_cast<uint64_t>(ids.light + 1),
      std::get<uint64_t>(sunVis->UserData("gazebo-entity")));

  // Pose updates in ECM must move the overlay LightVisual.
  ecm.Component<components::Pose>(ids.light)->Data() =
      math::Pose3d(2, 3, 12, 0, 0, 0);
  info.iterations = 2;
  renderUtil.UpdateFromECM(info, ecm);
  renderUtil.Update();
  EXPECT_EQ(math::Pose3d(2, 3, 12, 0, 0, 0), sunVis->LocalPose());

  // ComponentInspector light_config toggle (components::LightCmd) must toggle
  // the overlay LightVisual visibility.
  msgs::Light hideCmd;
  hideCmd.set_name("sun");
  hideCmd.set_visualize_visual(false);
  ecm.CreateComponent(ids.light, components::LightCmd(hideCmd));
  info.iterations = 3;
  renderUtil.UpdateECM(info, ecm);
  renderUtil.UpdateFromECM(info, ecm);
  renderUtil.Update();

  msgs::Light showCmd;
  showCmd.set_name("sun");
  showCmd.set_visualize_visual(true);
  ecm.SetComponentData<components::LightCmd>(ids.light, showCmd);
  info.iterations = 4;
  renderUtil.UpdateECM(info, ecm);
  renderUtil.UpdateFromECM(info, ecm);
  renderUtil.Update();

  // Removing the light entity must remove its GUI-only LightVisual.
  // Systems observe EachRemoved before ProcessRemoveEntityRequests().
  ecm.RequestRemoveEntity(ids.light);
  info.iterations = 5;
  renderUtil.UpdateFromECM(info, ecm);
  ecm.ProcessRemoveEntityRequests();
  renderUtil.Update();
  EXPECT_EQ(nullptr, scene->VisualByName("sunVisual"));

  engine->DestroyScene(scene);
  rendering::unloadEngine("remote");
}

/////////////////////////////////////////////////
TEST(RenderUtilTest, ThermalCameraConfigRetainedAcrossAsyncUpdate)
{
  rendering::unloadEngine("remote");
  std::map<std::string, std::string> params{
      {"offline", "true"},
      {"role", "authoritative"}};
  auto *engine = rendering::engine("remote", params);
  ASSERT_NE(nullptr, engine);

  auto scene = engine->CreateScene("thermal_async_race_scene");
  ASSERT_NE(nullptr, scene);

  EntityComponentManager ecm;
  const auto ids = PopulateTestWorld(ecm);

  const Entity thermalEnt = ecm.CreateEntity();
  sdf::Sensor thermalSdf;
  thermalSdf.SetName("thermal_cam");
  thermalSdf.SetType(sdf::SensorType::THERMAL_CAMERA);
  sdf::Camera camSdf;
  camSdf.SetImageWidth(64);
  camSdf.SetImageHeight(48);
  thermalSdf.SetCameraSensor(camSdf);
  ecm.CreateComponent(thermalEnt, components::ThermalCamera(thermalSdf));
  ecm.CreateComponent(thermalEnt, components::Name("thermal_cam"));
  ecm.CreateComponent(thermalEnt, components::Pose(math::Pose3d::Zero));
  ecm.CreateComponent(thermalEnt, components::ParentEntity(ids.link));
  ecm.CreateComponent(thermalEnt,
      components::TemperatureLinearResolution(0.05));
  components::TemperatureRangeInfo rangeInfo;
  rangeInfo.min = 250.0;
  rangeInfo.max = 450.0;
  ecm.CreateComponent(thermalEnt, components::TemperatureRange(rangeInfo));

  RenderUtil renderUtil;
  renderUtil.SetScene(scene);

  std::string createdName;
  renderUtil.SetEnableSensors(true,
      [&](const Entity &, const sdf::Sensor &_sdf,
          const std::string &_parentName) -> std::string
      {
        createdName = _parentName + "::" + _sdf.Name();
        auto cam = scene->CreateThermalCamera(createdName);
        if (auto parent = scene->NodeByName(_parentName))
          parent->AddChild(cam);
        else
          scene->RootVisual()->AddChild(cam);
        return createdName;
      });

  UpdateInfo info;
  info.iterations = 1;
  info.simTime = std::chrono::milliseconds(16);

  // Simulate async race: UpdateECM drains ThermalSensor components and an
  // intermediate Update() tick fires BEFORE UpdateFromECM queues newSensors.
  renderUtil.UpdateECM(info, ecm);
  EXPECT_EQ(nullptr,
      ecm.Component<components::TemperatureLinearResolution>(thermalEnt));
  EXPECT_EQ(nullptr,
      ecm.Component<components::TemperatureRange>(thermalEnt));
  renderUtil.Update();
  EXPECT_TRUE(createdName.empty());

  // Now UpdateFromECM queues the ThermalCamera sensor and Update() creates it.
  // Pending thermal config must still be applied.
  renderUtil.UpdateFromECM(info, ecm);
  renderUtil.Update();
  ASSERT_FALSE(createdName.empty());

  auto thermalCam = std::dynamic_pointer_cast<rendering::ThermalCamera>(
      scene->SensorByName(createdName));
  ASSERT_NE(nullptr, thermalCam);
  EXPECT_FLOAT_EQ(0.05f, thermalCam->LinearResolution());
  EXPECT_FLOAT_EQ(250.0f, thermalCam->MinTemperature());
  EXPECT_FLOAT_EQ(450.0f, thermalCam->MaxTemperature());

  // Subsequent resolution-only update must preserve existing temperature range.
  ecm.CreateComponent(thermalEnt,
      components::TemperatureLinearResolution(0.02));
  info.iterations = 2;
  renderUtil.UpdateECM(info, ecm);
  renderUtil.Update();
  EXPECT_FLOAT_EQ(0.02f, thermalCam->LinearResolution());
  EXPECT_FLOAT_EQ(250.0f, thermalCam->MinTemperature());
  EXPECT_FLOAT_EQ(450.0f, thermalCam->MaxTemperature());

  engine->DestroyScene(scene);
  rendering::unloadEngine("remote");
}

/////////////////////////////////////////////////
TEST(RenderUtilTest, RotatedPlaneGeomChildInheritsSensorMetadata)
{
  rendering::unloadEngine("remote");
  std::map<std::string, std::string> params{
      {"offline", "true"},
      {"role", "authoritative"}};
  auto *engine = rendering::engine("remote", params);
  ASSERT_NE(nullptr, engine);

  auto scene = engine->CreateScene("rotated_plane_metadata_scene");
  ASSERT_NE(nullptr, scene);

  EntityComponentManager ecm;
  const auto ids = PopulateTestWorld(ecm);

  auto makeRotatedPlaneGeom = []()
  {
    sdf::Geometry geom;
    geom.SetType(sdf::GeometryType::PLANE);
    sdf::Plane plane;
    plane.SetNormal(math::Vector3d(0.0, 1.0, 0.0));
    plane.SetSize(math::Vector2d(2.0, 2.0));
    geom.SetPlaneShape(plane);
    return geom;
  };

  // Visual 1: rotated plane with laser_retro, semantic label, uniform temp.
  const Entity planeUniform = ecm.CreateEntity();
  ecm.CreateComponent(planeUniform, components::Visual());
  ecm.CreateComponent(planeUniform, components::Name("plane_uniform"));
  ecm.CreateComponent(planeUniform, components::Pose(math::Pose3d::Zero));
  ecm.CreateComponent(planeUniform, components::Geometry(makeRotatedPlaneGeom()));
  ecm.CreateComponent(planeUniform, components::CastShadows(true));
  ecm.CreateComponent(planeUniform, components::Transparency(0.0f));
  ecm.CreateComponent(planeUniform, components::VisibilityFlags(GZ_VISIBILITY_ALL));
  ecm.CreateComponent(planeUniform, components::ParentEntity(ids.link));
  ecm.CreateComponent(planeUniform, components::LaserRetro(123.5));
  ecm.CreateComponent(planeUniform, components::SemanticLabel(7));
  ecm.CreateComponent(planeUniform,
      components::Temperature(math::Temperature(310.0)));

  // Visual 2: rotated plane with laser_retro, label, and heat-signature texture.
  const Entity planeHeatSig = ecm.CreateEntity();
  ecm.CreateComponent(planeHeatSig, components::Visual());
  ecm.CreateComponent(planeHeatSig, components::Name("plane_heatsig"));
  ecm.CreateComponent(planeHeatSig, components::Pose(math::Pose3d::Zero));
  ecm.CreateComponent(planeHeatSig, components::Geometry(makeRotatedPlaneGeom()));
  ecm.CreateComponent(planeHeatSig, components::CastShadows(true));
  ecm.CreateComponent(planeHeatSig, components::Transparency(0.0f));
  ecm.CreateComponent(planeHeatSig, components::VisibilityFlags(GZ_VISIBILITY_ALL));
  ecm.CreateComponent(planeHeatSig, components::ParentEntity(ids.link));
  ecm.CreateComponent(planeHeatSig, components::LaserRetro(45.0));
  ecm.CreateComponent(planeHeatSig, components::SemanticLabel(12));
  ecm.CreateComponent(planeHeatSig,
      components::SourceFilePath("/tmp/heat_signature.png"));
  components::TemperatureRangeInfo heatRange;
  heatRange.min = 280.0;
  heatRange.max = 360.0;
  ecm.CreateComponent(planeHeatSig, components::TemperatureRange(heatRange));

  RenderUtil renderUtil;
  renderUtil.SetScene(scene);

  UpdateInfo info;
  info.iterations = 1;
  info.simTime = std::chrono::milliseconds(16);
  renderUtil.UpdateFromECM(info, ecm);
  renderUtil.Update();

  const std::string uniformName = "box_model::box_link::plane_uniform";
  auto uniformVis = scene->VisualByName(uniformName);
  ASSERT_NE(nullptr, uniformVis);
  auto uniformGeomVis = std::dynamic_pointer_cast<rendering::Visual>(
      uniformVis->ChildByName(uniformName + "_geom"));
  ASSERT_NE(nullptr, uniformGeomVis);

  for (const auto &vis : {uniformVis, uniformGeomVis})
  {
    ASSERT_TRUE(vis->HasUserData("laser_retro"));
    EXPECT_DOUBLE_EQ(123.5, std::get<double>(vis->UserData("laser_retro")));
    ASSERT_TRUE(vis->HasUserData("label"));
    EXPECT_EQ(7, std::get<int>(vis->UserData("label")));
    ASSERT_TRUE(vis->HasUserData("temperature"));
    EXPECT_FLOAT_EQ(310.0f, std::get<float>(vis->UserData("temperature")));
  }

  const std::string heatName = "box_model::box_link::plane_heatsig";
  auto heatVis = scene->VisualByName(heatName);
  ASSERT_NE(nullptr, heatVis);
  auto heatGeomVis = std::dynamic_pointer_cast<rendering::Visual>(
      heatVis->ChildByName(heatName + "_geom"));
  ASSERT_NE(nullptr, heatGeomVis);

  for (const auto &vis : {heatVis, heatGeomVis})
  {
    ASSERT_TRUE(vis->HasUserData("laser_retro"));
    EXPECT_DOUBLE_EQ(45.0, std::get<double>(vis->UserData("laser_retro")));
    ASSERT_TRUE(vis->HasUserData("label"));
    EXPECT_EQ(12, std::get<int>(vis->UserData("label")));
    ASSERT_TRUE(vis->HasUserData("minTemp"));
    EXPECT_FLOAT_EQ(280.0f, std::get<float>(vis->UserData("minTemp")));
    ASSERT_TRUE(vis->HasUserData("maxTemp"));
    EXPECT_FLOAT_EQ(360.0f, std::get<float>(vis->UserData("maxTemp")));
    ASSERT_TRUE(vis->HasUserData("temperature"));
    EXPECT_EQ("/tmp/heat_signature.png",
        std::get<std::string>(vis->UserData("temperature")));
  }

  engine->DestroyScene(scene);
  rendering::unloadEngine("remote");
}
