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
#include <sdf/Geometry.hh>
#include <sdf/Light.hh>
#include <sdf/Scene.hh>

#include <gz/common/Filesystem.hh>
#include <gz/common/SystemPaths.hh>
#include <gz/gui/Application.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/gui/Plugin.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Loader.hh>
#include <gz/rendering/Grid.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>

#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/components/CastShadows.hh"
#include "gz/sim/components/Geometry.hh"
#include "gz/sim/components/Light.hh"
#include "gz/sim/components/Link.hh"
#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/components/ParentEntity.hh"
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
