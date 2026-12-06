#ifndef GZ_WASM_STATIC_PLUGIN_REGISTRY_HH_
#define GZ_WASM_STATIC_PLUGIN_REGISTRY_HH_

#include <memory>
#include <string>

#include "Base.hh"
#include "EntityManagementFeatures.hh"
#include "FreeGroupFeatures.hh"
#include "JointFeatures.hh"
#include "KinematicsFeatures.hh"
#include "LinkFeatures.hh"
#include "SDFFeatures.hh"
#include "ShapeFeatures.hh"
#include "SimulationFeatures.hh"
#include "WorldFeatures.hh"

namespace gz
{
namespace sim
{
namespace wasm
{

/// \brief Statically instantiated gz-physics MuJoCo engine plugin for
/// WebAssembly (eliminates dlopen while running the genuine gz-physics
/// MuJoCo feature implementations against MuJoCo 3.11.0).
class StaticMujocoPhysicsPlugin :
    public virtual gz::physics::mujoco::Base,
    public virtual gz::physics::mujoco::EntityManagementFeatures,
    public virtual gz::physics::mujoco::FreeGroupFeatures,
    public virtual gz::physics::mujoco::JointFeatures,
    public virtual gz::physics::mujoco::KinematicsFeatures,
    public virtual gz::physics::mujoco::LinkFeatures,
    public virtual gz::physics::mujoco::SDFFeatures,
    public virtual gz::physics::mujoco::ShapeFeatures,
    public virtual gz::physics::mujoco::SimulationFeatures,
    public virtual gz::physics::mujoco::WorldFeatures
{
  public: gz::physics::Identity InitiateEngine(std::size_t /*_engineID*/) override
  {
    return this->GenerateIdentity(0);
  }

  public: gz::physics::FrameID LinkFrameId(const gz::physics::Identity &_linkID) const
  {
    return this->GenerateFrameID(_linkID);
  }

  public: gz::physics::Identity FindFreeGroup(const gz::physics::Identity &_modelID) const
  {
    const auto *iface = static_cast<
        const gz::physics::FindFreeGroupFeature::Implementation<
            gz::physics::FeaturePolicy3d> *>(this);
    return iface->FindFreeGroupForModel(_modelID);
  }

  public: void SetFreeGroupPose(
      const gz::physics::Identity &_groupID,
      const gz::physics::Pose3d &_pose)
  {
    auto *iface = static_cast<
        gz::physics::SetFreeGroupWorldPose::Implementation<
            gz::physics::FeaturePolicy3d> *>(this);
    iface->SetFreeGroupWorldPose(_groupID, _pose);
  }

  public: void SetFreeGroupLinearVel(
      const gz::physics::Identity &_groupID,
      const gz::physics::LinearVector3d &_vel)
  {
    auto *iface = static_cast<
        gz::physics::SetFreeGroupWorldVelocity::Implementation<
            gz::physics::FeaturePolicy3d> *>(this);
    iface->SetFreeGroupWorldLinearVelocity(_groupID, _vel);
  }

  public: void SetFreeGroupAngularVel(
      const gz::physics::Identity &_groupID,
      const gz::physics::AngularVector3d &_vel)
  {
    auto *iface = static_cast<
        gz::physics::SetFreeGroupWorldVelocity::Implementation<
            gz::physics::FeaturePolicy3d> *>(this);
    iface->SetFreeGroupWorldAngularVelocity(_groupID, _vel);
  }
};

/// \brief Minimal static plugin registry replacing dlopen in Wasm builds.
class StaticPluginRegistry
{
  public: static std::unique_ptr<StaticMujocoPhysicsPlugin> CreatePhysicsEngine(
      const std::string &_engineName = "mujoco")
  {
    (void)_engineName;
    return std::make_unique<StaticMujocoPhysicsPlugin>();
  }
};

}  // namespace wasm
}  // namespace sim
}  // namespace gz

#endif
