// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <random>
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
    seed_.seed(sdf->Get<unsigned int>("seed", 27u).first);
    speed_ = sdf->Get<double>("speed");
    slope_y_ = sdf->Get<double>("ground_slope_y", 0.).first;
    lo_ = sdf->Get<Vec>("lower");
    hi_ = sdf->Get<Vec>("upper");
    if (!(speed_ > 0 && speed_ <= 3 && std::abs(slope_y_) <= 0.1 &&
      hi_.X() > lo_.X() && hi_.Y() > lo_.Y()))
    {
      ignerr << "Invalid obstacle bounds/speed for " << name_ << std::endl;
      name_.clear();
      return;
    }
    if (sdf->HasElement("telemetry")) {
      log_.open(sdf->Get<std::string>("telemetry"));
      log_ << "t,x,y,z,ego_contact,field_contact\n" << std::fixed << std::setprecision(6);
    }
    ignmsg << name_ << " cruise=" << speed_ << " m/s bounds=" << lo_ << " / " << hi_ << std::endl;
  }

  void PreUpdate(const gz::UpdateInfo & info, gz::EntityComponentManager & ecm) override
  {
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (info.paused || name_.empty() || dt <= 0.0 || dt > 0.1) {return;}
    if (link_ == gz::kNullEntity) {
      const auto id = ecm.EntityByComponents(
        gz::components::Name(name_), gz::components::Model());
      if (id == gz::kNullEntity) {return;}
      gz::Model model(id);
      link_ = model.LinkByName(ecm, "base_link");
      if (link_ == gz::kNullEntity) {return;}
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
      const auto start = gz::worldPose(link_, ecm).Pos();
      target_.Set(start.X(), start.Y());
    }
    const auto pose = gz::worldPose(link_, ecm);
    const Vec pos(pose.Pos().X(), pose.Pos().Y());
    record(ecm, std::chrono::duration<double>(info.simTime).count(), pose.Pos());
    if (pos.Distance(target_) < 0.045) {
      // Reject short hops so even a 3 m/s vehicle gets to cruise between turns.
      const double min_leg = (hi_ - lo_).Length() * 0.43;
      for (int attempt = 0; attempt < 32; ++attempt) {
        target_.Set(std::uniform_real_distribution<double>(lo_.X(), hi_.X())(seed_),
          std::uniform_real_distribution<double>(lo_.Y(), hi_.Y())(seed_));
        if (pos.Distance(target_) >= min_leg) {break;}
      }
    }
    constexpr double accel = 12.0;
    const auto delta = target_ - pos;
    const auto distance = delta.Length();
    const auto desired = delta * (std::min(speed_, std::sqrt(2 * accel * distance)) /
      std::max(distance, 1e-6));
    auto change = desired - velocity_;
    if (change.Length() > accel * dt) {change *= accel * dt / change.Length();}
    velocity_ += change;
    gz::Link link(link_);
    // Follow the carpet tangent, including downhill, without changing XY speed.
    link.SetLinearVelocity(ecm, pose.Rot().RotateVectorReverse(
      {velocity_.X(), velocity_.Y(), velocity_.Y() * slope_y_}));
    link.SetAngularVelocity(ecm, ignition::math::Vector3d::Zero);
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
  Vec lo_, hi_, target_, velocity_{0, 0};
  std::mt19937 seed_;
  double speed_{0}, slope_y_{0}, next_log_{0};
  std::ofstream log_;
  std::vector<gz::Entity> collisions_;
  bool ego_contact_{false}, field_contact_{false};
  unsigned rows_{0};
};
}
IGNITION_ADD_PLUGIN(srm27::gazebo::systems::RandomObstacleSystem,
  ignition::gazebo::System, ignition::gazebo::ISystemConfigure,
  ignition::gazebo::ISystemPreUpdate)
