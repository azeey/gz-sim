#ifndef GZ_REAL_BEVY_BRIDGE_SYSTEM_HH_
#define GZ_REAL_BEVY_BRIDGE_SYSTEM_HH_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/System.hh>

#include "gz_real_bridge_abi.h"

namespace gz_real_bridge
{

class BevyBridgeSystem final
    : public gz::sim::System,
      public gz::sim::ISystemConfigure,
      public gz::sim::ISystemConfigurePriority,
      public gz::sim::ISystemPreUpdate,
      public gz::sim::ISystemPostUpdate
{
  public: explicit BevyBridgeSystem(
      bool _stripPhysics, bool _applyCommandsWithPhysics = false);
  public: ~BevyBridgeSystem() override = default;

  // ISystemConfigurePriority: run before Physics (-64), ForceTorque (-32),
  // Contact (0), Sensors (0), and DopplerVelocityLogSystem (0).
  public: gz::sim::System::PriorityType ConfigurePriority() override;

  public: void Configure(
      const gz::sim::Entity &_entity,
      const std::shared_ptr<const sdf::Element> &_sdf,
      gz::sim::EntityComponentManager &_ecm,
      gz::sim::EventManager &_eventMgr) override;

  public: void PreUpdate(
      const gz::sim::UpdateInfo &_info,
      gz::sim::EntityComponentManager &_ecm) override;

  public: void PostUpdate(
      const gz::sim::UpdateInfo &_info,
      const gz::sim::EntityComponentManager &_ecm) override;

  // Staging methods called from C ABI before Server::RunOnce().
  public: void StagePoses(const PoseDelta *_deltas, std::size_t _count);
  public: void StageVelocities(const VelocityDelta *_deltas, std::size_t _count);
  public: void StageJointCmds(const JointCmdDelta *_deltas, std::size_t _count);
  public: void StageWrenches(const WrenchDelta *_deltas, std::size_t _count);
  public: void StageContacts(
      const ContactHeader *_headers, std::size_t _headerCount,
      const ContactPoint *_points, std::size_t _pointCount);

  // Pull accessors referencing internal bridge scratch buffers.
  public: const std::vector<EntityDesc> &Entities() const noexcept
  {
    return this->entityDescs;
  }

  public: const std::vector<SensorSubDesc> &Subscriptions() const noexcept
  {
    return this->subscriptionDescs;
  }

  public: const std::vector<PoseDelta> &PulledPoses() const noexcept
  {
    return this->pullPoses;
  }

  public: const std::vector<VelocityDelta> &PulledVelocities() const noexcept
  {
    return this->pullVelocities;
  }

  public: const std::vector<JointSlabHeader> &PulledJointHeaders() const noexcept
  {
    return this->pullJointHeaders;
  }

  public: const std::vector<double> &PulledJointValues() const noexcept
  {
    return this->pullJointValues;
  }

  public: const std::vector<WrenchDelta> &PulledWrenches() const noexcept
  {
    return this->pullWrenches;
  }

  public: const std::vector<ContactHeader> &PulledContactHeaders() const noexcept
  {
    return this->pullContactHeaders;
  }

  public: const std::vector<ContactPoint> &PulledContactPoints() const noexcept
  {
    return this->pullContactPoints;
  }

  public: double LastSimTime() const noexcept { return this->lastSimTime; }
  public: double LastDt() const noexcept { return this->lastDt; }
  public: uint64_t LastIterations() const noexcept { return this->lastIterations; }
  public: uint64_t LastExtractNs() const noexcept { return this->lastExtractNs; }
  public: uint64_t LastInjectNs() const noexcept { return this->lastInjectNs; }

  private: void DiscoverEntities(const gz::sim::EntityComponentManager &_ecm);
  private: void DiscoverSubscriptions(const gz::sim::EntityComponentManager &_ecm);
  private: void EnableActuatedJointFeedback(
      gz::sim::EntityComponentManager &_ecm);
  private: void RebuildEntityDescPointers();

  private: bool stripPhysics{false};
  private: bool applyCommandsWithPhysics{false};
  private: bool configured{false};

  // Discovered world metadata (persistent strings + POD descriptors).
  private: std::vector<std::string> entityNameStorage;
  private: std::vector<EntityDesc> entityDescs;
  private: std::unordered_map<gz::sim::Entity, std::string> entityNameMap;
  private: std::unordered_set<gz::sim::Entity> knownEntities;

  // Opt-in sensor subscriptions (only subscribed collisions & joints).
  private: std::vector<SensorSubDesc> subscriptionDescs;
  private: std::vector<gz::sim::Entity> subscribedContactEntities;
  private: std::unordered_set<gz::sim::Entity> subscribedContactSet;
  private: std::vector<gz::sim::Entity> subscribedWrenchEntities;
  private: std::unordered_set<gz::sim::Entity> subscribedWrenchSet;

  // Staging input buffers (Rust -> C++ PreUpdate).
  private: std::vector<PoseDelta> stagedPoses;
  private: std::vector<VelocityDelta> stagedVelocities;
  private: std::vector<JointCmdDelta> stagedJointCmds;
  private: std::vector<WrenchDelta> stagedWrenches;
  private: std::vector<ContactHeader> stagedContactHeaders;
  private: std::vector<ContactPoint> stagedContactPoints;
  private: bool contactsStagedThisTick{false};

  // Scratch sets reused in PreUpdate to avoid per-tick heap allocations.
  private: std::unordered_set<gz::sim::Entity> preUpdatePoseEntities;
  private: std::unordered_set<gz::sim::Entity> preUpdateVelEntities;
  private: std::unordered_set<gz::sim::Entity> preUpdateTouchedContacts;

  // Pulled dirty output buffers (C++ PostUpdate -> Rust).
  private: std::vector<PoseDelta> pullPoses;
  private: std::vector<VelocityDelta> pullVelocities;
  private: std::vector<JointSlabHeader> pullJointHeaders;
  private: std::vector<double> pullJointValues;
  private: std::vector<WrenchDelta> pullWrenches;
  private: std::vector<ContactHeader> pullContactHeaders;
  private: std::vector<ContactPoint> pullContactPoints;
  private: std::unordered_set<gz::sim::Entity> postUpdateVelSeen;

  // Timing & step metadata.
  private: double lastSimTime{0.0};
  private: double lastDt{0.0};
  private: uint64_t lastIterations{0};
  private: uint64_t lastExtractNs{0};
  private: uint64_t lastInjectNs{0};
};

}  // namespace gz_real_bridge

#endif  // GZ_REAL_BEVY_BRIDGE_SYSTEM_HH_
