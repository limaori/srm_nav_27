// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#include "ObstacleMotion.hh"
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include <ignition/common/Console.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/ContactSensorData.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/plugin/Register.hh>
#include <sdf/Element.hh>

namespace srm27::gazebo::systems
{
namespace gz = ignition::gazebo;
using Vec = ignition::math::Vector2d;

// Each car samples its own route on a convex, planar part of the field. No ego
// position, navigation goals or wall time enter the motion generator.
class RandomObstacleSystem final : public gz::System,
  public gz::ISystemConfigure, public gz::ISystemPreUpdate
{
public:
  void Configure(const gz::Entity &, const std::shared_ptr<const sdf::Element> & sdf,
    gz::EntityComponentManager &, gz::EventManager &) override
  {
    name_ = sdf->Get<std::string>("model");
    const auto seed = sdf->Get<unsigned int>("seed", 27u).first;
    const auto mode = sdf->Get<std::string>("motion", "classic").first;
    const auto speed = sdf->Get<double>("speed");
    slope_y_ = sdf->Get<double>("ground_slope_y", 0.).first;
    const auto lo = sdf->Get<Vec>("lower");
    const auto hi = sdf->Get<Vec>("upper");
    if (!(ObstacleMotion::supported(mode) && speed > 0 && speed <= 3 &&
      std::abs(slope_y_) <= 0.1 && hi.X() > lo.X() && hi.Y() > lo.Y()))
    {
      ignerr << "Invalid obstacle motion/bounds/speed for " << name_ << std::endl;
      name_.clear();
      return;
    }
    motion_.emplace(mode, seed, lo, hi, speed);
    if (sdf->HasElement("telemetry")) {
      log_.open(sdf->Get<std::string>("telemetry"));
      log_ << "t,x,y,z,ego_contact,field_contact\n" << std::fixed << std::setprecision(6);
    }
    ignmsg << name_ << " motion=" << mode << " seed=" << seed << " cruise=" << speed
           << " m/s bounds=" << lo << " / " << hi << std::endl;
  }

  void PreUpdate(const gz::UpdateInfo & info, gz::EntityComponentManager & ecm) override
  {
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (info.paused || !motion_ || dt <= 0.0 || dt > 0.1) {return;}
    if (link_ == gz::kNullEntity) {
      const auto id = ecm.EntityByComponents(
        gz::components::Name(name_), gz::components::Model());
      if (id == gz::kNullEntity) {return;}
      gz::Model model(id);
      link_ = model.LinkByName(ecm, "base_link");
      if (link_ == gz::kNullEntity) {return;}
      gz::Link(link_).EnableVelocityChecks(ecm);
      if (log_.is_open()) {
        for (const auto link : model.Links(ecm)) {
          for (const auto collision : gz::Link(link).Collisions(ecm)) {
            collisions_.push_back(collision);
            if (!ecm.Component<gz::components::ContactSensorData>(collision)) {
              ecm.CreateComponent(collision, gz::components::ContactSensorData());
            }
          }
        }
      }
    }
    const auto pose = gz::worldPose(link_, ecm);
    const Vec pos(pose.Pos().X(), pose.Pos().Y());
    record(ecm, std::chrono::duration<double>(info.simTime).count(), pose.Pos());
    const auto velocity = motion_->step(pos, dt);
    gz::Link link(link_);
    const auto measured = link.WorldLinearVelocity(ecm).value_or(ignition::math::Vector3d::Zero);
    link.SetLinearVelocity(ecm, pose.Rot().RotateVectorReverse(
      motion_->driveVelocity(velocity, measured, slope_y_, dt)));
    link.SetAngularVelocity(ecm, motion_->levelingRate(pose.Rot(), slope_y_));
  }

private:
  // Latch contacts every physics tick. Decimation only affects the CSV output.
  void record(const gz::EntityComponentManager & ecm, double t, const ignition::math::Vector3d & p)
  {
    if (!log_.is_open()) {return;}
    for (const auto id : collisions_) {
      auto data = ecm.Component<gz::components::ContactSensorData>(id);
      if (!data) {continue;}
      for (const auto & hit : data->Data().contact()) {
        const auto other = hit.collision1().id() == id ? hit.collision2().id() : hit.collision1().id();
        const auto model = ecm.ParentEntity(ecm.ParentEntity(other));
        const auto name = ecm.Component<gz::components::Name>(model);
        if (!name) {continue;}
        if (name->Data() == "official_field") {field_contact_ = true;}
        if (name->Data() == "red_standard_robot1") {ego_contact_ = true;}
      }
    }
    if (t < next_log_) {return;}
    next_log_ = t + 0.02 - 1e-6;
    log_ << t << ',' << p.X() << ',' << p.Y() << ',' << p.Z() << ','
         << ego_contact_ << ',' << field_contact_ << '\n';
    if (++rows_ % 25 == 0) {log_.flush();}
    ego_contact_ = field_contact_ = false;
  }

  gz::Entity link_{gz::kNullEntity};
  std::string name_;
  std::optional<ObstacleMotion> motion_;
  double slope_y_{0}, next_log_{0};
  std::ofstream log_;
  std::vector<gz::Entity> collisions_;
  bool ego_contact_{false}, field_contact_{false};
  unsigned rows_{0};
};
}
IGNITION_ADD_PLUGIN(srm27::gazebo::systems::RandomObstacleSystem,
  ignition::gazebo::System, ignition::gazebo::ISystemConfigure,
  ignition::gazebo::ISystemPreUpdate)
