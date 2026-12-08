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
#include <tinyxml2.h>

#include <chrono>
#include <map>
#include <memory>
#include <string>

#include <sdf/Box.hh>
#include <sdf/Collision.hh>
#include <sdf/Geometry.hh>
#include <sdf/Joint.hh>
#include <sdf/JointAxis.hh>
#include <sdf/Light.hh>
#include <sdf/Scene.hh>

#include <gz/common/Filesystem.hh>
#include <gz/common/SystemPaths.hh>
#include <gz/gui/Application.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/gui/Plugin.hh>
#include <gz/math/Inertial.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Loader.hh>
#include <gz/rendering/AxisVisual.hh>
#include <gz/rendering/COMVisual.hh>
#include <gz/rendering/Grid.hh>
#include <gz/rendering/InertiaVisual.hh>
#include <gz/rendering/JointVisual.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>
#include <gz/transport/Node.hh>

#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/components/CastShadows.hh"
#include "gz/sim/components/ChildLinkName.hh"
#include "gz/sim/components/Collision.hh"
#include "gz/sim/components/Geometry.hh"
#include "gz/sim/components/Inertial.hh"
#include "gz/sim/components/Joint.hh"
#include "gz/sim/components/JointAxis.hh"
#include "gz/sim/components/JointType.hh"
#include "gz/sim/components/Light.hh"
#include "gz/sim/components/Link.hh"
#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/components/ParentEntity.hh"
#include "gz/sim/components/ParentLinkName.hh"
#include "gz/sim/components/Pose.hh"
#include "gz/sim/components/Scene.hh"
#include "gz/sim/components/Transparency.hh"
#include "gz/sim/components/Visibility.hh"
#include "gz/sim/components/Visual.hh"
#include "gz/sim/components/World.hh"
#include "gz/sim/gui/GuiSystem.hh"
#include "../../GuiRunner.hh"
#include "test_config.hh"
#include "../../../../test/helpers/EnvTestFixture.hh"

int g_argc = 1;
char *g_argv[] =
{
  reinterpret_cast<char *>(const_cast<char *>("GzSceneManager_TEST")),
};

using namespace gz;

class GzSceneManagerTest : public InternalFixture<::testing::Test>
{
};

/////////////////////////////////////////////////
TEST_F(GzSceneManagerTest, OverlayClientModeSkipsWorldDuplicates)
{
  auto app = std::make_unique<gui::Application>(g_argc, g_argv);
  ASSERT_NE(nullptr, app);

  auto *mainWin = app->findChild<gui::MainWindow *>();
  ASSERT_NE(nullptr, mainWin);

  rendering::unloadEngine("remote");
  std::map<std::string, std::string> engineParams{
      {"offline", "true"},
      {"role", "overlay_client"}};
  auto *engine = rendering::engine("remote", engineParams);
  ASSERT_NE(nullptr, engine);
  auto scene = engine->CreateScene("gz_scene_manager_overlay_scene");
  ASSERT_NE(nullptr, scene);

  app->AddPluginPath(common::joinPaths(PROJECT_BINARY_PATH, "lib"));

  auto *runner = new sim::GuiRunner("test");
  runner->setParent(gui::App());

  tinyxml2::XMLDocument doc;
  ASSERT_EQ(tinyxml2::XML_SUCCESS,
            doc.Parse(
                "<plugin filename=\"GzSceneManager\">"
                "<remote_role>overlay_client</remote_role>"
                "</plugin>"));
  ASSERT_TRUE(app->LoadPlugin("GzSceneManager", doc.RootElement()));

  auto plugins = mainWin->findChildren<sim::GuiSystem *>();
  ASSERT_EQ(1, plugins.size());
  auto *sceneMgr = plugins[0];
  ASSERT_NE(nullptr, sceneMgr);

  sim::EntityComponentManager ecm;
  auto worldEntity = ecm.CreateEntity();
  ecm.CreateComponent(worldEntity, sim::components::World());
  ecm.CreateComponent(worldEntity, sim::components::Name("default"));
  sdf::Scene sceneSdf;
  sceneSdf.SetGrid(true);
  ecm.CreateComponent(worldEntity, sim::components::Scene(sceneSdf));

  auto modelEntity = ecm.CreateEntity();
  ecm.CreateComponent(modelEntity, sim::components::Model());
  ecm.CreateComponent(modelEntity, sim::components::Name("box_model"));
  ecm.CreateComponent(modelEntity, sim::components::Pose(math::Pose3d::Zero));
  ecm.CreateComponent(modelEntity, sim::components::ParentEntity(worldEntity));

  auto linkEntity = ecm.CreateEntity();
  ecm.CreateComponent(linkEntity, sim::components::Link());
  ecm.CreateComponent(linkEntity, sim::components::Name("box_link"));
  ecm.CreateComponent(linkEntity, sim::components::Pose(math::Pose3d::Zero));
  ecm.CreateComponent(linkEntity, sim::components::ParentEntity(modelEntity));

  sdf::Geometry geom;
  geom.SetType(sdf::GeometryType::BOX);
  sdf::Box box;
  box.SetSize(math::Vector3d(1, 1, 1));
  geom.SetBoxShape(box);

  auto visEntity = ecm.CreateEntity();
  ecm.CreateComponent(visEntity, sim::components::Visual());
  ecm.CreateComponent(visEntity, sim::components::Name("box_visual"));
  ecm.CreateComponent(visEntity, sim::components::Pose(math::Pose3d::Zero));
  ecm.CreateComponent(visEntity, sim::components::Geometry(geom));
  ecm.CreateComponent(visEntity, sim::components::CastShadows(true));
  ecm.CreateComponent(visEntity, sim::components::Transparency(0.0f));
  ecm.CreateComponent(visEntity, sim::components::VisibilityFlags(0xFFFFFFFFu));
  ecm.CreateComponent(visEntity, sim::components::ParentEntity(linkEntity));

  sdf::Light lightSdf;
  lightSdf.SetName("sun");
  lightSdf.SetType(sdf::LightType::DIRECTIONAL);
  auto lightEntity = ecm.CreateEntity();
  ecm.CreateComponent(lightEntity, sim::components::Light(lightSdf));
  ecm.CreateComponent(lightEntity, sim::components::Name("sun"));
  ecm.CreateComponent(lightEntity, sim::components::Pose(math::Pose3d::Zero));
  ecm.CreateComponent(lightEntity, sim::components::ParentEntity(worldEntity));

  sim::UpdateInfo info;
  info.iterations = 1;
  info.simTime = std::chrono::milliseconds(16);
  sceneMgr->Update(info, ecm);

  gz::gui::events::Render renderEvent;
  app->sendEvent(mainWin, &renderEvent);
  QCoreApplication::processEvents();

  // Server-owned entities must not be duplicated into the overlay client scene.
  EXPECT_EQ(0u, scene->LightCount());
  EXPECT_EQ(nullptr, scene->VisualByName("box_model"));
  EXPECT_EQ(nullptr, scene->VisualByName("box_model::box_link::box_visual"));

  // GUI-only Grid overlay must still be created.
  bool foundGrid = false;
  for (unsigned int i = 0; i < scene->VisualCount(); ++i)
  {
    auto vis = scene->VisualByIndex(i);
    for (unsigned int g = 0; vis && g < vis->GeometryCount(); ++g)
    {
      if (std::dynamic_pointer_cast<rendering::Grid>(vis->GeometryByIndex(g)))
        foundGrid = true;
    }
  }
  EXPECT_TRUE(foundGrid);

  plugins.clear();
  app.reset();
  engine->DestroyScene(scene);
  rendering::unloadEngine("remote");
}

/////////////////////////////////////////////////
TEST_F(GzSceneManagerTest, VisualizationCapabilitiesRemoteOverlays)
{
  auto app = std::make_unique<gui::Application>(g_argc, g_argv);
  ASSERT_NE(nullptr, app);

  auto *mainWin = app->findChild<gui::MainWindow *>();
  ASSERT_NE(nullptr, mainWin);

  rendering::unloadEngine("remote");
  std::map<std::string, std::string> engineParams{
      {"offline", "true"},
      {"role", "overlay_client"}};
  auto *engine = rendering::engine("remote", engineParams);
  ASSERT_NE(nullptr, engine);
  auto scene = engine->CreateScene("viz_caps_remote_scene");
  ASSERT_NE(nullptr, scene);

  app->AddPluginPath(common::joinPaths(PROJECT_BINARY_PATH, "lib"));
  ASSERT_TRUE(app->LoadPlugin("VisualizationCapabilities"));

  auto plugins = mainWin->findChildren<sim::GuiSystem *>();
  ASSERT_EQ(1, plugins.size());
  auto *vizCaps = plugins[0];
  ASSERT_NE(nullptr, vizCaps);

  sim::EntityComponentManager ecm;
  auto worldEntity = ecm.CreateEntity();
  ecm.CreateComponent(worldEntity, sim::components::World());
  ecm.CreateComponent(worldEntity, sim::components::Name("default"));
  ecm.CreateComponent(worldEntity, sim::components::Scene(sdf::Scene()));

  auto modelEntity = ecm.CreateEntity();
  ecm.CreateComponent(modelEntity, sim::components::Model());
  ecm.CreateComponent(modelEntity, sim::components::Name("robot"));
  ecm.CreateComponent(modelEntity, sim::components::Pose(math::Pose3d::Zero));
  ecm.CreateComponent(modelEntity, sim::components::ParentEntity(worldEntity));

  auto baseLinkEntity = ecm.CreateEntity();
  ecm.CreateComponent(baseLinkEntity, sim::components::Link());
  ecm.CreateComponent(baseLinkEntity, sim::components::Name("base"));
  ecm.CreateComponent(baseLinkEntity,
      sim::components::Pose(math::Pose3d::Zero));
  ecm.CreateComponent(baseLinkEntity,
      sim::components::ParentEntity(modelEntity));
  math::Inertiald inertial;
  inertial.SetMassMatrix(math::MassMatrix3d(1.5, {0.1, 0.1, 0.1}, {0, 0, 0}));
  ecm.CreateComponent(baseLinkEntity, sim::components::Inertial(inertial));

  auto armLinkEntity = ecm.CreateEntity();
  ecm.CreateComponent(armLinkEntity, sim::components::Link());
  ecm.CreateComponent(armLinkEntity, sim::components::Name("arm"));
  ecm.CreateComponent(armLinkEntity,
      sim::components::Pose(math::Pose3d(0, 0, 1, 0, 0, 0)));
  ecm.CreateComponent(armLinkEntity,
      sim::components::ParentEntity(modelEntity));
  ecm.CreateComponent(armLinkEntity, sim::components::Inertial(inertial));

  sdf::Geometry geom;
  geom.SetType(sdf::GeometryType::BOX);
  sdf::Box box;
  box.SetSize(math::Vector3d(1, 1, 1));
  geom.SetBoxShape(box);

  // Visual intentionally omits optional CastShadows / VisibilityFlags to test
  // resilient ECM lookup, and shares name "body" with collision below.
  auto visEntity = ecm.CreateEntity();
  ecm.CreateComponent(visEntity, sim::components::Visual());
  ecm.CreateComponent(visEntity, sim::components::Name("body"));
  ecm.CreateComponent(visEntity, sim::components::Pose(math::Pose3d::Zero));
  ecm.CreateComponent(visEntity, sim::components::Geometry(geom));
  ecm.CreateComponent(visEntity, sim::components::Transparency(0.2f));
  ecm.CreateComponent(visEntity,
      sim::components::ParentEntity(baseLinkEntity));

  sdf::Collision colSdf;
  colSdf.SetName("body");
  colSdf.SetGeom(geom);
  auto colEntity = ecm.CreateEntity();
  ecm.CreateComponent(colEntity, sim::components::Collision());
  ecm.CreateComponent(colEntity, sim::components::Name("body"));
  ecm.CreateComponent(colEntity, sim::components::Pose(math::Pose3d::Zero));
  ecm.CreateComponent(colEntity, sim::components::Geometry(geom));
  ecm.CreateComponent(colEntity, sim::components::CollisionElement(colSdf));
  ecm.CreateComponent(colEntity,
      sim::components::ParentEntity(baseLinkEntity));

  // 2-axis REVOLUTE2 joint so SetParentAxis lookup via VisualByEntity is tested.
  auto jointEntity = ecm.CreateEntity();
  ecm.CreateComponent(jointEntity, sim::components::Joint());
  ecm.CreateComponent(jointEntity, sim::components::Name("hinge2"));
  ecm.CreateComponent(jointEntity,
      sim::components::JointType(sdf::JointType::REVOLUTE2));
  ecm.CreateComponent(jointEntity, sim::components::Pose(math::Pose3d::Zero));
  ecm.CreateComponent(jointEntity,
      sim::components::ParentEntity(modelEntity));
  ecm.CreateComponent(jointEntity, sim::components::ParentLinkName("base"));
  ecm.CreateComponent(jointEntity, sim::components::ChildLinkName("arm"));
  sdf::JointAxis axis1;
  axis1.SetXyz(math::Vector3d::UnitZ);
  sdf::JointAxis axis2;
  axis2.SetXyz(math::Vector3d::UnitX);
  ecm.CreateComponent(jointEntity, sim::components::JointAxis(axis1));
  ecm.CreateComponent(jointEntity, sim::components::JointAxis2(axis2));

  // Create mirrored visuals in the overlay_client scene (simulating SceneMeta).
  auto modelVis = scene->CreateVisual("robot");
  auto baseVis = scene->CreateVisual("robot::base");
  auto armVis = scene->CreateVisual("robot::arm");
  auto bodyVis = scene->CreateVisual("robot::base::body");
  modelVis->SetUserData("gazebo-entity", static_cast<uint64_t>(modelEntity));
  baseVis->SetUserData("gazebo-entity", static_cast<uint64_t>(baseLinkEntity));
  armVis->SetUserData("gazebo-entity", static_cast<uint64_t>(armLinkEntity));
  bodyVis->SetUserData("gazebo-entity", static_cast<uint64_t>(visEntity));
  scene->RootVisual()->AddChild(modelVis);
  modelVis->AddChild(baseVis);
  modelVis->AddChild(armVis);
  baseVis->AddChild(bodyVis);

  sim::UpdateInfo info;
  info.iterations = 1;
  info.simTime = std::chrono::milliseconds(16);

  auto pumpCycle = [&]()
  {
    vizCaps->Update(info, ecm);
    gz::gui::events::Render renderEvent;
    app->sendEvent(mainWin, &renderEvent);
    QCoreApplication::processEvents();
    ++info.iterations;
  };

  pumpCycle();

  transport::Node node;
  auto requestView = [&](const std::string &_service, const std::string &_name)
  {
    msgs::StringMsg req;
    req.set_data(_name);
    msgs::Boolean rep;
    bool result = false;
    ASSERT_TRUE(node.Request(_service, req, 2000, rep, result));
    EXPECT_TRUE(result);
    EXPECT_TRUE(rep.data());
    pumpCycle();
    pumpCycle();
  };

  requestView("/gui/view/frames", "robot");
  requestView("/gui/view/com", "robot");
  requestView("/gui/view/inertia", "robot");
  requestView("/gui/view/joints", "robot");
  requestView("/gui/view/collisions", "robot");
  requestView("/gui/view/wireframes", "robot");
  requestView("/gui/view/transparent", "robot");

  // Verify wireframe toggled on mirrored visual.
  EXPECT_TRUE(bodyVis->Wireframe());

  // Verify original-transparency metadata was captured from ECM.
  ASSERT_TRUE(bodyVis->HasUserData("original-transparency"));
  EXPECT_NEAR(0.2, std::get<double>(bodyVis->UserData("original-transparency")),
      1e-3);

  // Inspect all created debug visuals: non-zero IDs, GZ_VISIBILITY_GUI,
  // gui-only, and collision disambiguation.
  int frameCount = 0;
  int comCount = 0;
  int inertiaCount = 0;
  int jointCount = 0;
  int colCount = 0;
  for (unsigned int i = 0; i < scene->VisualCount(); ++i)
  {
    auto v = scene->VisualByIndex(i);
    ASSERT_NE(nullptr, v);
    if (v->Name().find("::Frame_") != std::string::npos)
    {
      ++frameCount;
      EXPECT_NE(0u, v->Id());
      EXPECT_EQ(GZ_VISIBILITY_GUI, v->VisibilityFlags());
      ASSERT_TRUE(v->HasUserData("gui-only"));
      EXPECT_TRUE(std::get<bool>(v->UserData("gui-only")));
    }
    else if (std::dynamic_pointer_cast<rendering::COMVisual>(v))
    {
      ++comCount;
      EXPECT_NE(0u, v->Id());
      EXPECT_EQ(GZ_VISIBILITY_GUI, v->VisibilityFlags());
      ASSERT_TRUE(v->HasUserData("gazebo-entity"));
      EXPECT_NE(0u, std::get<uint64_t>(v->UserData("gazebo-entity")));
    }
    else if (std::dynamic_pointer_cast<rendering::InertiaVisual>(v))
    {
      ++inertiaCount;
      EXPECT_NE(0u, v->Id());
      EXPECT_EQ(GZ_VISIBILITY_GUI, v->VisibilityFlags());
      ASSERT_TRUE(v->HasUserData("gazebo-entity"));
      EXPECT_NE(0u, std::get<uint64_t>(v->UserData("gazebo-entity")));
    }
    else if (auto jv = std::dynamic_pointer_cast<rendering::JointVisual>(v))
    {
      ++jointCount;
      EXPECT_EQ(GZ_VISIBILITY_GUI, v->VisibilityFlags());
      EXPECT_EQ(rendering::JointVisualType::JVT_REVOLUTE2, jv->Type());
    }
    else if (v->Name().find("__gz_collision_") != std::string::npos)
    {
      ++colCount;
      EXPECT_NE(bodyVis, v);
      EXPECT_EQ(GZ_VISIBILITY_GUI, v->VisibilityFlags());
      ASSERT_TRUE(v->HasUserData("gui-only"));
      EXPECT_TRUE(std::get<bool>(v->UserData("gui-only")));
    }
  }

  EXPECT_GT(frameCount, 0);
  EXPECT_EQ(2, comCount);
  EXPECT_EQ(2, inertiaCount);
  EXPECT_EQ(1, jointCount);
  EXPECT_EQ(1, colCount);

  // Toggle wireframe and transparent off cleanly.
  requestView("/gui/view/wireframes", "robot");
  requestView("/gui/view/transparent", "robot");
  EXPECT_FALSE(bodyVis->Wireframe());

  plugins.clear();
  app.reset();
  engine->DestroyScene(scene);
  rendering::unloadEngine("remote");
}
