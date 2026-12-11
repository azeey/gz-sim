#include "bevy_bridge_system.hh"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>

#include <gz/msgs/contact.pb.h>
#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/wrench.pb.h>

#include <gz/sim/Util.hh>
#include <gz/sim/components/AngularVelocity.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensor.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/CustomSensor.hh>
#include <gz/sim/components/ExternalWorldWrenchCmd.hh>
#include <gz/sim/components/ForceTorque.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointTransmittedWrench.hh>
#include <gz/sim/components/JointType.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Sensor.hh>
#include <gz/sim/components/World.hh>

namespace gz_real_bridge
{
namespace
{

uint32_t ClassifyEntityKind(
    gz::sim::Entity _entity,
    const gz::sim::EntityComponentManager &_ecm)
{
  using namespace gz::sim;
  if (_ecm.EntityHasComponentType(_entity, components::Sensor::typeId) ||
      _ecm.EntityHasComponentType(_entity, components::CustomSensor::typeId) ||
      _ecm.EntityHasComponentType(_entity, components::ContactSensor::typeId) ||
      _ecm.EntityHasComponentType(_entity, components::ForceTorque::typeId))
  {
    return GZ_ENTITY_SENSOR;
  }
  if (_ecm.EntityHasComponentType(_entity, components::Collision::typeId))
    return GZ_ENTITY_COLLISION;
  if (_ecm.EntityHasComponentType(_entity, components::Joint::typeId))
    return GZ_ENTITY_JOINT;
  if (_ecm.EntityHasComponentType(_entity, components::Link::typeId))
    return GZ_ENTITY_LINK;
  if (_ecm.EntityHasComponentType(_entity, components::Model::typeId))
    return GZ_ENTITY_MODEL;
  return GZ_ENTITY_OTHER;
}

inline uint64_t ElapsedNs(
    std::chrono::steady_clock::time_point _start) noexcept
{
  const auto end = std::chrono::steady_clock::now();
  return static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(end - _start)
          .count());
}

}  // namespace

//////////////////////////////////////////////////
BevyBridgeSystem::BevyBridgeSystem(
    bool _stripPhysics, bool _applyCommandsWithPhysics)
    : stripPhysics(_stripPhysics),
      applyCommandsWithPhysics(_applyCommandsWithPhysics)
{
}

//////////////////////////////////////////////////
gz::sim::System::PriorityType BevyBridgeSystem::ConfigurePriority()
{
  return -1000;
}

//////////////////////////////////////////////////
void BevyBridgeSystem::Configure(
    const gz::sim::Entity & /*_entity*/,
    const std::shared_ptr<const sdf::Element> & /*_sdf*/,
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::EventManager & /*_eventMgr*/)
{
  this->DiscoverEntities(_ecm);
  this->DiscoverSubscriptions(_ecm);
  if (this->applyCommandsWithPhysics)
  {
    this->EnableActuatedJointFeedback(_ecm);
  }
  this->configured = true;
}

//////////////////////////////////////////////////
void BevyBridgeSystem::StagePoses(const PoseDelta *_deltas, std::size_t _count)
{
  this->stagedPoses.clear();
  if (_deltas != nullptr && _count > 0)
  {
    this->stagedPoses.assign(_deltas, _deltas + _count);
  }
}

//////////////////////////////////////////////////
void BevyBridgeSystem::StageVelocities(
    const VelocityDelta *_deltas, std::size_t _count)
{
  this->stagedVelocities.clear();
  if (_deltas != nullptr && _count > 0)
  {
    this->stagedVelocities.assign(_deltas, _deltas + _count);
  }
}

//////////////////////////////////////////////////
void BevyBridgeSystem::StageJointCmds(
    const JointCmdDelta *_deltas, std::size_t _count)
{
  this->stagedJointCmds.clear();
  if (_deltas != nullptr && _count > 0)
  {
    this->stagedJointCmds.assign(_deltas, _deltas + _count);
  }
}

//////////////////////////////////////////////////
void BevyBridgeSystem::StageWrenches(
    const WrenchDelta *_deltas, std::size_t _count)
{
  this->stagedWrenches.clear();
  if (_deltas != nullptr && _count > 0)
  {
    this->stagedWrenches.assign(_deltas, _deltas + _count);
  }
}

//////////////////////////////////////////////////
void BevyBridgeSystem::StageContacts(
    const ContactHeader *_headers, std::size_t _headerCount,
    const ContactPoint *_points, std::size_t _pointCount)
{
  this->stagedContactHeaders.clear();
  this->stagedContactPoints.clear();
  if (_headers != nullptr && _headerCount > 0)
  {
    this->stagedContactHeaders.assign(_headers, _headers + _headerCount);
  }
  if (_points != nullptr && _pointCount > 0)
  {
    this->stagedContactPoints.assign(_points, _points + _pointCount);
  }
  this->contactsStagedThisTick = true;
}

//////////////////////////////////////////////////
void BevyBridgeSystem::PreUpdate(
    const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &_ecm)
{
  using namespace gz::sim;
  const auto t0 = std::chrono::steady_clock::now();

  if (_info.paused)
  {
    this->lastInjectNs = ElapsedNs(t0);
    return;
  }

  if (!this->stripPhysics)
  {
    // Mode 1 (observe-real) or closed-loop live-physics mode
    // (applyCommandsWithPhysics == true): consume staged pose/vel/contact
    // reverse-sync buffers without fighting live DART/MuJoCo integration.
    volatile std::size_t sink = 0;
    sink += this->stagedPoses.size();
    sink += this->stagedVelocities.size();
    sink += this->stagedContactHeaders.size();
    sink += this->stagedContactPoints.size();
    if (!this->applyCommandsWithPhysics)
    {
      sink += this->stagedWrenches.size();
    }
    (void)sink;

    // Apply staged joint velocity / force commands cleanly under live physics.
    for (const auto &cmd : this->stagedJointCmds)
    {
      const Entity ent = static_cast<Entity>(cmd.entity);
      if (ent == kNullEntity)
        continue;
      if (cmd.has_force != 0)
      {
        auto *comp = _ecm.Component<components::JointForceCmd>(ent);
        if (comp != nullptr)
        {
          comp->Data() = {cmd.force};
        }
        else
        {
          _ecm.CreateComponent(ent, components::JointForceCmd({cmd.force}));
        }
        _ecm.SetChanged(
            ent, components::JointForceCmd::typeId,
            ComponentState::OneTimeChange);
      }
      if (cmd.has_vel != 0)
      {
        auto *comp = _ecm.Component<components::JointVelocityCmd>(ent);
        if (comp != nullptr)
        {
          comp->Data() = {cmd.vel};
        }
        else
        {
          _ecm.CreateComponent(ent, components::JointVelocityCmd({cmd.vel}));
        }
        _ecm.SetChanged(
            ent, components::JointVelocityCmd::typeId,
            ComponentState::OneTimeChange);
      }
      if (this->applyCommandsWithPhysics)
      {
        if (_ecm.Component<components::JointPosition>(ent) == nullptr)
          _ecm.CreateComponent(ent, components::JointPosition());
        if (_ecm.Component<components::JointVelocity>(ent) == nullptr)
          _ecm.CreateComponent(ent, components::JointVelocity());
      }
    }

    // When apply_commands_with_physics is enabled, apply staged WrenchDelta
    // as components::ExternalWorldWrenchCmd on the target link entity.
    if (this->applyCommandsWithPhysics)
    {
      for (const auto &w : this->stagedWrenches)
      {
        const Entity ent = static_cast<Entity>(w.entity);
        if (ent == kNullEntity)
          continue;
        auto *comp = _ecm.Component<components::ExternalWorldWrenchCmd>(ent);
        if (comp == nullptr)
        {
          _ecm.CreateComponent(ent, components::ExternalWorldWrenchCmd());
          comp = _ecm.Component<components::ExternalWorldWrenchCmd>(ent);
        }
        if (comp != nullptr)
        {
          auto *f = comp->Data().mutable_force();
          f->set_x(w.fx);
          f->set_y(w.fy);
          f->set_z(w.fz);
          auto *t = comp->Data().mutable_torque();
          t->set_x(w.tx);
          t->set_y(w.ty);
          t->set_z(w.tz);
          _ecm.SetChanged(
              ent, components::ExternalWorldWrenchCmd::typeId,
              ComponentState::OneTimeChange);
        }
      }
    }

    this->stagedPoses.clear();
    this->stagedVelocities.clear();
    this->stagedJointCmds.clear();
    this->stagedWrenches.clear();
    this->stagedContactHeaders.clear();
    this->stagedContactPoints.clear();
    this->contactsStagedThisTick = false;
    this->lastInjectNs = ElapsedNs(t0);
    return;
  }

  // Mode 2 (strip_physics != 0): Rust/Bevy drives real ECM state directly.
  this->preUpdatePoseEntities.clear();
  this->preUpdateVelEntities.clear();
  this->preUpdateTouchedContacts.clear();

  // 1. Poses (update components::Pose + WorldPose if present)
  for (const auto &d : this->stagedPoses)
  {
    const Entity ent = static_cast<Entity>(d.entity);
    if (ent == kNullEntity)
      continue;

    const gz::math::Pose3d pose(d.x, d.y, d.z, d.qw, d.qx, d.qy, d.qz);
    auto *poseComp = _ecm.Component<components::Pose>(ent);
    if (poseComp != nullptr)
    {
      poseComp->Data() = pose;
    }
    else
    {
      _ecm.CreateComponent(ent, components::Pose(pose));
    }
    _ecm.SetChanged(
        ent, components::Pose::typeId, ComponentState::OneTimeChange);

    if (auto *wpComp = _ecm.Component<components::WorldPose>(ent))
    {
      wpComp->Data() = gz::sim::worldPose(ent, _ecm);
      _ecm.SetChanged(
          ent, components::WorldPose::typeId, ComponentState::OneTimeChange);
    }

    this->preUpdatePoseEntities.insert(ent);
  }

  // 2. Velocities (WorldLinearVelocity + WorldAngularVelocity)
  for (const auto &d : this->stagedVelocities)
  {
    const Entity ent = static_cast<Entity>(d.entity);
    if (ent == kNullEntity)
      continue;

    const gz::math::Vector3d lin(d.vx, d.vy, d.vz);
    const gz::math::Vector3d ang(d.wx, d.wy, d.wz);

    auto *wLin = _ecm.Component<components::WorldLinearVelocity>(ent);
    if (wLin != nullptr)
    {
      wLin->Data() = lin;
    }
    else
    {
      _ecm.CreateComponent(ent, components::WorldLinearVelocity(lin));
    }
    _ecm.SetChanged(
        ent, components::WorldLinearVelocity::typeId,
        ComponentState::OneTimeChange);

    auto *wAng = _ecm.Component<components::WorldAngularVelocity>(ent);
    if (wAng != nullptr)
    {
      wAng->Data() = ang;
    }
    else
    {
      _ecm.CreateComponent(ent, components::WorldAngularVelocity(ang));
    }
    _ecm.SetChanged(
        ent, components::WorldAngularVelocity::typeId,
        ComponentState::OneTimeChange);

    if (auto *locLin = _ecm.Component<components::LinearVelocity>(ent))
    {
      locLin->Data() = lin;
      _ecm.SetChanged(
          ent, components::LinearVelocity::typeId,
          ComponentState::OneTimeChange);
    }
    if (auto *locAng = _ecm.Component<components::AngularVelocity>(ent))
    {
      locAng->Data() = ang;
      _ecm.SetChanged(
          ent, components::AngularVelocity::typeId,
          ComponentState::OneTimeChange);
    }

    this->preUpdateVelEntities.insert(ent);
  }

  // 2b. Propagate WorldPose / WorldLinearVelocity / WorldAngularVelocity to
  // descendant entities that opted into them (e.g. DopplerVelocityLogSystem
  // enables WorldPose+WorldLinearVelocity+WorldAngularVelocity on the DVL
  // sensor entity, whose parent is base_link -> tethys model).
  if (!this->preUpdatePoseEntities.empty() ||
      !this->preUpdateVelEntities.empty())
  {
    _ecm.Each<components::WorldPose,
              components::WorldLinearVelocity,
              components::WorldAngularVelocity>(
        [&](const Entity &_ent,
            components::WorldPose *_wp,
            components::WorldLinearVelocity *_wLin,
            components::WorldAngularVelocity *_wAng) -> bool
        {
          const bool directPose =
              this->preUpdatePoseEntities.count(_ent) > 0;
          const bool directVel =
              this->preUpdateVelEntities.count(_ent) > 0;
          if (directPose && directVel)
            return true;

          // Walk ancestor chain to find nearest staged pose/velocity ancestor.
          Entity cur = _ent;
          Entity velAnc = kNullEntity;
          bool anyAncPose = false;
          for (int depth = 0; depth < 16; ++depth)
          {
            auto *parentComp = _ecm.Component<components::ParentEntity>(cur);
            if (parentComp == nullptr || parentComp->Data() == kNullEntity)
              break;
            cur = parentComp->Data();
            if (this->preUpdatePoseEntities.count(cur) > 0)
              anyAncPose = true;
            if (velAnc == kNullEntity &&
                this->preUpdateVelEntities.count(cur) > 0)
            {
              velAnc = cur;
            }
          }

          if (!directPose && (anyAncPose || velAnc != kNullEntity))
          {
            _wp->Data() = gz::sim::worldPose(_ent, _ecm);
            _ecm.SetChanged(
                _ent, components::WorldPose::typeId,
                ComponentState::OneTimeChange);
          }

          if (!directVel && velAnc != kNullEntity)
          {
            const auto ancPose = gz::sim::worldPose(velAnc, _ecm);
            const auto entPose = _wp->Data();
            const auto *ancLin =
                _ecm.Component<components::WorldLinearVelocity>(velAnc);
            const auto *ancAng =
                _ecm.Component<components::WorldAngularVelocity>(velAnc);
            const gz::math::Vector3d vAnc =
                ancLin ? ancLin->Data() : gz::math::Vector3d::Zero;
            const gz::math::Vector3d wAnc =
                ancAng ? ancAng->Data() : gz::math::Vector3d::Zero;
            _wLin->Data() = vAnc + wAnc.Cross(entPose.Pos() - ancPose.Pos());
            _wAng->Data() = wAnc;
            _ecm.SetChanged(
                _ent, components::WorldLinearVelocity::typeId,
                ComponentState::OneTimeChange);
            _ecm.SetChanged(
                _ent, components::WorldAngularVelocity::typeId,
                ComponentState::OneTimeChange);
          }
          return true;
        });
  }

  // 3. Joint commands
  for (const auto &cmd : this->stagedJointCmds)
  {
    const Entity ent = static_cast<Entity>(cmd.entity);
    if (cmd.has_force != 0)
    {
      auto *comp = _ecm.Component<components::JointForceCmd>(ent);
      if (comp != nullptr)
        comp->Data() = {cmd.force};
      else
        _ecm.CreateComponent(ent, components::JointForceCmd({cmd.force}));
      _ecm.SetChanged(
          ent, components::JointForceCmd::typeId,
          ComponentState::OneTimeChange);
    }
    if (cmd.has_vel != 0)
    {
      auto *comp = _ecm.Component<components::JointVelocityCmd>(ent);
      if (comp != nullptr)
        comp->Data() = {cmd.vel};
      else
        _ecm.CreateComponent(ent, components::JointVelocityCmd({cmd.vel}));
      _ecm.SetChanged(
          ent, components::JointVelocityCmd::typeId,
          ComponentState::OneTimeChange);
    }
  }

  // 4. Opt-in JointTransmittedWrench (direct 6-double in-place fill, zero
  // protobuf serialization)
  for (const auto &w : this->stagedWrenches)
  {
    const Entity ent = static_cast<Entity>(w.entity);
    if (ent == kNullEntity)
      continue;

    auto *wrenchComp = _ecm.Component<components::JointTransmittedWrench>(ent);
    if (wrenchComp == nullptr)
    {
      _ecm.CreateComponent(ent, components::JointTransmittedWrench());
      wrenchComp = _ecm.Component<components::JointTransmittedWrench>(ent);
    }
    if (wrenchComp != nullptr)
    {
      auto *f = wrenchComp->Data().mutable_force();
      f->set_x(w.fx);
      f->set_y(w.fy);
      f->set_z(w.fz);
      auto *t = wrenchComp->Data().mutable_torque();
      t->set_x(w.tx);
      t->set_y(w.ty);
      t->set_z(w.tz);
      _ecm.SetChanged(
          ent, components::JointTransmittedWrench::typeId,
          ComponentState::OneTimeChange);
    }
  }

  // 5. Opt-in ContactSensorData (refill cached msgs::Contacts in-place via
  // Clear() / clear_contact(); clear omitted subscribed collisions so
  // non-contact ticks publish nothing).
  for (const auto &hdr : this->stagedContactHeaders)
  {
    const Entity sensorCol = static_cast<Entity>(hdr.sensor_entity);
    if (sensorCol == kNullEntity)
      continue;

    auto *contactComp = _ecm.Component<components::ContactSensorData>(sensorCol);
    if (contactComp == nullptr)
    {
      _ecm.CreateComponent(sensorCol, components::ContactSensorData());
      contactComp = _ecm.Component<components::ContactSensorData>(sensorCol);
    }
    if (contactComp == nullptr)
      continue;

    auto &contactsMsg = contactComp->Data();
    if (this->preUpdateTouchedContacts.insert(sensorCol).second)
    {
      contactsMsg.clear_contact();
    }

    auto *cMsg = contactsMsg.add_contact();
    cMsg->mutable_collision1()->set_id(hdr.col1_entity);
    if (auto it = this->entityNameMap.find(static_cast<Entity>(hdr.col1_entity));
        it != this->entityNameMap.end())
    {
      cMsg->mutable_collision1()->set_name(it->second);
    }
    cMsg->mutable_collision2()->set_id(hdr.col2_entity);
    if (auto it = this->entityNameMap.find(static_cast<Entity>(hdr.col2_entity));
        it != this->entityNameMap.end())
    {
      cMsg->mutable_collision2()->set_name(it->second);
    }

    const std::size_t beginIdx = static_cast<std::size_t>(hdr.point_offset);
    const std::size_t endIdx = std::min(
        beginIdx + static_cast<std::size_t>(hdr.point_count),
        this->stagedContactPoints.size());
    for (std::size_t k = beginIdx; k < endIdx; ++k)
    {
      const ContactPoint &pt = this->stagedContactPoints[k];
      auto *pos = cMsg->add_position();
      pos->set_x(pt.px);
      pos->set_y(pt.py);
      pos->set_z(pt.pz);

      auto *norm = cMsg->add_normal();
      norm->set_x(pt.nx);
      norm->set_y(pt.ny);
      norm->set_z(pt.nz);

      cMsg->add_depth(pt.depth);

      auto *jw = cMsg->add_wrench();
      jw->set_body_1_id(static_cast<uint32_t>(hdr.col1_entity));
      jw->set_body_2_id(static_cast<uint32_t>(hdr.col2_entity));
      auto *b1f = jw->mutable_body_1_wrench()->mutable_force();
      b1f->set_x(pt.fx);
      b1f->set_y(pt.fy);
      b1f->set_z(pt.fz);
      auto *b1t = jw->mutable_body_1_wrench()->mutable_torque();
      b1t->set_x(pt.tx);
      b1t->set_y(pt.ty);
      b1t->set_z(pt.tz);
    }

    _ecm.SetChanged(
        sensorCol, components::ContactSensorData::typeId,
        ComponentState::OneTimeChange);
  }

  // Clear subscribed collision entities that received no contacts on this tick.
  if (this->contactsStagedThisTick || this->preUpdateTouchedContacts.empty())
  {
    for (const Entity colEnt : this->subscribedContactEntities)
    {
      if (this->preUpdateTouchedContacts.count(colEnt) > 0)
        continue;
      auto *contactComp = _ecm.Component<components::ContactSensorData>(colEnt);
      if (contactComp != nullptr && contactComp->Data().contact_size() > 0)
      {
        contactComp->Data().clear_contact();
        _ecm.SetChanged(
            colEnt, components::ContactSensorData::typeId,
            ComponentState::OneTimeChange);
      }
    }
  }

  this->stagedPoses.clear();
  this->stagedVelocities.clear();
  this->stagedJointCmds.clear();
  this->stagedWrenches.clear();
  this->stagedContactHeaders.clear();
  this->stagedContactPoints.clear();
  this->contactsStagedThisTick = false;
  this->lastInjectNs = ElapsedNs(t0);
}

//////////////////////////////////////////////////
void BevyBridgeSystem::PostUpdate(
    const gz::sim::UpdateInfo &_info,
    const gz::sim::EntityComponentManager &_ecm)
{
  using namespace gz::sim;

  this->lastSimTime =
      std::chrono::duration<double>(_info.simTime).count();
  this->lastDt = std::chrono::duration<double>(_info.dt).count();
  this->lastIterations = _info.iterations;

  // Pick up any dynamically-added entities or lazily-created opt-in
  // subscriptions (e.g. ForceTorque creating JointTransmittedWrench on Tick 2,
  // or Contact::PreUpdate creating ContactSensorData).
  this->DiscoverEntities(_ecm);
  this->DiscoverSubscriptions(_ecm);

  const auto t0 = std::chrono::steady_clock::now();

  this->pullPoses.clear();
  this->pullVelocities.clear();
  this->pullJointHeaders.clear();
  this->pullJointValues.clear();
  this->pullWrenches.clear();
  this->pullContactHeaders.clear();
  this->pullContactPoints.clear();
  this->postUpdateVelSeen.clear();

  const bool initialSnapshot = _info.paused && (_info.iterations == 0);

  // 1. Dirty-only Pose extraction (full snapshot on paused bootstrap tick 0)
  _ecm.Each<components::Pose>(
      [&](const Entity &_ent, const components::Pose *_pose) -> bool
      {
        if (!initialSnapshot &&
            _ecm.ComponentState(_ent, components::Pose::typeId) ==
                ComponentState::NoChange)
        {
          return true;
        }
        const auto &p = _pose->Data();
        const auto &pos = p.Pos();
        const auto &rot = p.Rot();
        this->pullPoses.push_back(PoseDelta{
            static_cast<uint64_t>(_ent),
            pos.X(), pos.Y(), pos.Z(),
            rot.W(), rot.X(), rot.Y(), rot.Z()});
        return true;
      });

  // 2. Dirty-only Velocity extraction (WorldLinearVelocity / WorldAngularVelocity)
  _ecm.Each<components::WorldLinearVelocity>(
      [&](const Entity &_ent,
          const components::WorldLinearVelocity *_wLin) -> bool
      {
        const bool linChanged =
            _ecm.ComponentState(
                _ent, components::WorldLinearVelocity::typeId) !=
            ComponentState::NoChange;
        const auto *wAng =
            _ecm.Component<components::WorldAngularVelocity>(_ent);
        const bool angChanged =
            (wAng != nullptr) &&
            (_ecm.ComponentState(
                 _ent, components::WorldAngularVelocity::typeId) !=
             ComponentState::NoChange);
        if (!initialSnapshot && !linChanged && !angChanged)
          return true;

        const auto &v = _wLin->Data();
        const gz::math::Vector3d w =
            (wAng != nullptr) ? wAng->Data() : gz::math::Vector3d::Zero;
        this->pullVelocities.push_back(VelocityDelta{
            static_cast<uint64_t>(_ent),
            v.X(), v.Y(), v.Z(),
            w.X(), w.Y(), w.Z()});
        this->postUpdateVelSeen.insert(_ent);
        return true;
      });

  _ecm.Each<components::WorldAngularVelocity>(
      [&](const Entity &_ent,
          const components::WorldAngularVelocity *_wAng) -> bool
      {
        if (this->postUpdateVelSeen.count(_ent) > 0)
          return true;
        if (!initialSnapshot &&
            _ecm.ComponentState(
                _ent, components::WorldAngularVelocity::typeId) ==
                ComponentState::NoChange)
        {
          return true;
        }
        const auto &w = _wAng->Data();
        this->pullVelocities.push_back(VelocityDelta{
            static_cast<uint64_t>(_ent),
            0.0, 0.0, 0.0,
            w.X(), w.Y(), w.Z()});
        return true;
      });

  // 3. Dirty-only JointPosition / JointVelocity slab extraction
  _ecm.Each<components::Joint>(
      [&](const Entity &_ent, const components::Joint *) -> bool
      {
        const auto *posComp = _ecm.Component<components::JointPosition>(_ent);
        const auto *velComp = _ecm.Component<components::JointVelocity>(_ent);
        const bool posChanged =
            (posComp != nullptr) &&
            (initialSnapshot ||
             _ecm.ComponentState(_ent, components::JointPosition::typeId) !=
                 ComponentState::NoChange);
        const bool velChanged =
            (velComp != nullptr) &&
            (initialSnapshot ||
             _ecm.ComponentState(_ent, components::JointVelocity::typeId) !=
                 ComponentState::NoChange);
        if (!posChanged && !velChanged)
          return true;

        JointSlabHeader hdr{};
        hdr.entity = static_cast<uint64_t>(_ent);
        hdr.pos_off = static_cast<uint32_t>(this->pullJointValues.size());
        if (posComp != nullptr)
        {
          const auto &vals = posComp->Data();
          hdr.pos_len = static_cast<uint32_t>(vals.size());
          this->pullJointValues.insert(
              this->pullJointValues.end(), vals.begin(), vals.end());
        }
        hdr.vel_off = static_cast<uint32_t>(this->pullJointValues.size());
        if (velComp != nullptr)
        {
          const auto &vals = velComp->Data();
          hdr.vel_len = static_cast<uint32_t>(vals.size());
          this->pullJointValues.insert(
              this->pullJointValues.end(), vals.begin(), vals.end());
        }
        this->pullJointHeaders.push_back(hdr);
        return true;
      });

  // 4. Opt-in dirty JointTransmittedWrench extraction (zero protobuf ser)
  for (const Entity jointEnt : this->subscribedWrenchEntities)
  {
    const auto *wrenchComp =
        _ecm.Component<components::JointTransmittedWrench>(jointEnt);
    if (wrenchComp == nullptr)
      continue;
    if (!initialSnapshot &&
        _ecm.ComponentState(
            jointEnt, components::JointTransmittedWrench::typeId) ==
            ComponentState::NoChange)
    {
      continue;
    }
    const auto &f = wrenchComp->Data().force();
    const auto &t = wrenchComp->Data().torque();
    this->pullWrenches.push_back(WrenchDelta{
        static_cast<uint64_t>(jointEnt),
        f.x(), f.y(), f.z(),
        t.x(), t.y(), t.z()});
  }

  // 5. Opt-in dirty ContactSensorData extraction (flat headers + points)
  for (const Entity colEnt : this->subscribedContactEntities)
  {
    const auto *contactComp =
        _ecm.Component<components::ContactSensorData>(colEnt);
    if (contactComp == nullptr)
      continue;
    if (!initialSnapshot &&
        _ecm.ComponentState(
            colEnt, components::ContactSensorData::typeId) ==
            ComponentState::NoChange)
    {
      continue;
    }
    const auto &contactsMsg = contactComp->Data();
    for (int i = 0; i < contactsMsg.contact_size(); ++i)
    {
      const auto &c = contactsMsg.contact(i);
      const uint32_t pointOffset =
          static_cast<uint32_t>(this->pullContactPoints.size());
      const int nPts = std::max(
          {c.position_size(), c.normal_size(), c.depth_size(),
           c.wrench_size()});

      ContactHeader hdr{};
      hdr.sensor_entity = static_cast<uint64_t>(colEnt);
      hdr.col1_entity = c.has_collision1() ? c.collision1().id() : 0u;
      hdr.col2_entity = c.has_collision2() ? c.collision2().id() : 0u;
      hdr.point_offset = pointOffset;
      hdr.point_count = static_cast<uint32_t>(nPts);
      this->pullContactHeaders.push_back(hdr);

      for (int k = 0; k < nPts; ++k)
      {
        ContactPoint pt{};
        if (k < c.position_size())
        {
          pt.px = c.position(k).x();
          pt.py = c.position(k).y();
          pt.pz = c.position(k).z();
        }
        if (k < c.normal_size())
        {
          pt.nx = c.normal(k).x();
          pt.ny = c.normal(k).y();
          pt.nz = c.normal(k).z();
        }
        if (k < c.depth_size())
        {
          pt.depth = c.depth(k);
        }
        if (k < c.wrench_size() && c.wrench(k).has_body_1_wrench())
        {
          const auto &bw = c.wrench(k).body_1_wrench();
          if (bw.has_force())
          {
            pt.fx = bw.force().x();
            pt.fy = bw.force().y();
            pt.fz = bw.force().z();
          }
          if (bw.has_torque())
          {
            pt.tx = bw.torque().x();
            pt.ty = bw.torque().y();
            pt.tz = bw.torque().z();
          }
        }
        this->pullContactPoints.push_back(pt);
      }
    }
  }

  this->lastExtractNs = ElapsedNs(t0);
}

//////////////////////////////////////////////////
void BevyBridgeSystem::DiscoverEntities(
    const gz::sim::EntityComponentManager &_ecm)
{
  using namespace gz::sim;
  bool addedAny = false;

  _ecm.Each<components::Name>(
      [&](const Entity &_ent, const components::Name *_name) -> bool
      {
        if (this->knownEntities.count(_ent) > 0)
          return true;

        const uint32_t kind = ClassifyEntityKind(_ent, _ecm);
        const bool isWorld =
            _ecm.EntityHasComponentType(_ent, components::World::typeId);
        if (kind == GZ_ENTITY_OTHER && !isWorld)
          return true;

        std::string sName = gz::sim::scopedName(_ent, _ecm, "::", false);
        if (!isWorld && !sName.empty())
          sName = gz::sim::removeParentScope(sName, "::");
        if (sName.empty())
          sName = _name->Data();

        Entity parentEnt = kNullEntity;
        if (const auto *p = _ecm.Component<components::ParentEntity>(_ent))
          parentEnt = p->Data();

        this->knownEntities.insert(_ent);
        this->entityNameMap[_ent] = sName;
        this->entityNameStorage.push_back(std::move(sName));

        EntityDesc desc{};
        desc.entity = static_cast<uint64_t>(_ent);
        desc.parent_entity = static_cast<uint64_t>(parentEnt);
        desc.entity_kind = kind;
        desc._pad = 0;
        desc.name = nullptr;
        this->entityDescs.push_back(desc);
        addedAny = true;
        return true;
      });

  if (addedAny)
  {
    this->RebuildEntityDescPointers();
  }
}

//////////////////////////////////////////////////
void BevyBridgeSystem::EnableActuatedJointFeedback(
    gz::sim::EntityComponentManager &_ecm)
{
  using namespace gz::sim;
  _ecm.Each<components::Joint>(
      [&](const Entity &_ent, const components::Joint *) -> bool
      {
        const auto *jType = _ecm.Component<components::JointType>(_ent);
        if (jType != nullptr)
        {
          const sdf::JointType t = jType->Data();
          if (t == sdf::JointType::FIXED || t == sdf::JointType::BALL)
            return true;
        }
        if (_ecm.Component<components::JointPosition>(_ent) == nullptr)
        {
          _ecm.CreateComponent(_ent, components::JointPosition());
        }
        if (_ecm.Component<components::JointVelocity>(_ent) == nullptr)
        {
          _ecm.CreateComponent(_ent, components::JointVelocity());
        }
        return true;
      });
}

//////////////////////////////////////////////////
void BevyBridgeSystem::RebuildEntityDescPointers()
{
  for (std::size_t i = 0; i < this->entityDescs.size(); ++i)
  {
    this->entityDescs[i].name = this->entityNameStorage[i].c_str();
  }
}

//////////////////////////////////////////////////
void BevyBridgeSystem::DiscoverSubscriptions(
    const gz::sim::EntityComponentManager &_ecm)
{
  using namespace gz::sim;

  auto addContactSub = [&](Entity _colEnt)
  {
    if (_colEnt == kNullEntity)
      return;
    if (this->subscribedContactSet.insert(_colEnt).second)
    {
      this->subscribedContactEntities.push_back(_colEnt);
      this->subscriptionDescs.push_back(SensorSubDesc{
          static_cast<uint64_t>(_colEnt), GZ_SUB_CONTACT, 0u});
    }
  };

  auto addWrenchSub = [&](Entity _jointEnt)
  {
    if (_jointEnt == kNullEntity)
      return;
    if (this->subscribedWrenchSet.insert(_jointEnt).second)
    {
      this->subscribedWrenchEntities.push_back(_jointEnt);
      this->subscriptionDescs.push_back(SensorSubDesc{
          static_cast<uint64_t>(_jointEnt), GZ_SUB_JOINT_WRENCH, 0u});
    }
  };

  // 1. Existing ContactSensorData components on collisions
  _ecm.Each<components::ContactSensorData>(
      [&](const Entity &_ent, const components::ContactSensorData *) -> bool
      {
        addContactSub(_ent);
        return true;
      });

  // 2. ContactSensor SDF declarations (discovers target collision even before
  // Contact::PreUpdate runs)
  _ecm.Each<components::ContactSensor, components::ParentEntity>(
      [&](const Entity & /*_ent*/,
          const components::ContactSensor *_sensor,
          const components::ParentEntity *_parent) -> bool
      {
        if (_sensor->Data() == nullptr ||
            !_sensor->Data()->HasElement("contact"))
        {
          return true;
        }
        auto contactElem = _sensor->Data()->GetElement("contact");
        if (!contactElem || !contactElem->HasElement("collision"))
          return true;

        for (auto colElem = contactElem->GetElement("collision");
             colElem;
             colElem = colElem->GetNextElement("collision"))
        {
          const std::string colName = colElem->Get<std::string>();
          auto children = _ecm.ChildrenByComponents(
              _parent->Data(),
              components::Collision(),
              components::Name(colName));
          if (!children.empty())
          {
            addContactSub(children.front());
          }
        }
        return true;
      });

  // 3. Existing JointTransmittedWrench components on joints
  _ecm.Each<components::JointTransmittedWrench>(
      [&](const Entity &_ent,
          const components::JointTransmittedWrench *) -> bool
      {
        addWrenchSub(_ent);
        return true;
      });

  // 4. ForceTorque sensor declarations (parent entity is the instrumented
  // joint; discovers subscription immediately on Configure before Tick 2!)
  _ecm.Each<components::ForceTorque, components::ParentEntity>(
      [&](const Entity & /*_ent*/,
          const components::ForceTorque *,
          const components::ParentEntity *_parent) -> bool
      {
        if (_ecm.EntityHasComponentType(
                _parent->Data(), components::Joint::typeId))
        {
          addWrenchSub(_parent->Data());
        }
        return true;
      });
}

}  // namespace gz_real_bridge
