// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <random>
#include <vector>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/plugin/Register.hh>
#include <sdf/Element.hh>
#include <ignition/common/Console.hh>

namespace srm27::gazebo::systems
{
// 物理步内连续执行速度，避免 set_pose 跳变及逐帧创建外部命令进程。
class RandomObstacleSystem final : public ignition::gazebo::System,
  public ignition::gazebo::ISystemConfigure, public ignition::gazebo::ISystemPreUpdate
{
public:
  void Configure(const ignition::gazebo::Entity & entity,
    const std::shared_ptr<const sdf::Element> & sdf,
    ignition::gazebo::EntityComponentManager & ecm,
    ignition::gazebo::EventManager &) override
  {
    ignition::gazebo::Model model(entity);
    if (model.Valid(ecm)) {
      model_name_ = model.Name(ecm);
      link_ = model.LinkByName(ecm, "base_link");
    } else if (sdf->HasElement("model")) {
      model_name_ = sdf->Get<std::string>("model");
    }
    seed_.seed(sdf->Get<unsigned int>("seed", 27u).first);
    minimum_ = sdf->Get<double>("min_speed", 0.25).first;
    maximum_ = sdf->Get<double>("max_speed", 1.2).first;
    if (!(minimum_ > 0.0 && maximum_ >= minimum_ && maximum_ <= 3.0)) {
      link_ = ignition::gazebo::kNullEntity;
      return;
    }
    auto config = sdf->Clone();
    auto point = config->GetElement("point");
    while (point) {
      points_.push_back(point->Get<ignition::math::Vector2d>());
      point = point->GetNextElement("point");
    }
    ignmsg << "RandomObstacleSystem 配置 model=" << model_name_
           << " link=" << link_ << " points=" << points_.size()
           << " speed=[" << minimum_ << "," << maximum_ << "]" << std::endl;
    target_ = points_.size() > 1 ? 1 : 0;
    chooseSpeed();
  }
  void PreUpdate(const ignition::gazebo::UpdateInfo & info,
    ignition::gazebo::EntityComponentManager & ecm) override
  {
    if (info.paused || points_.size() < 2) {return;}
    if (link_ == ignition::gazebo::kNullEntity && !model_name_.empty()) {
      const auto model_entity = ecm.EntityByComponents(
        ignition::gazebo::components::Name(model_name_),
        ignition::gazebo::components::Model());
      if (model_entity != ignition::gazebo::kNullEntity) {
        link_ = ignition::gazebo::Model(model_entity).LinkByName(ecm, "base_link");
      }
    }
    if (link_ == ignition::gazebo::kNullEntity) {return;}
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (dt <= 0.0 || dt > 0.1) {return;}
    const auto pose = ignition::gazebo::worldPose(link_, ecm);
    ignition::math::Vector2d difference(
      points_[target_].X() - pose.Pos().X(), points_[target_].Y() - pose.Pos().Y());
    const double distance = difference.Length();
    if (distance < 0.10) {
      target_ = (target_ + 1) % points_.size();
      chooseSpeed();
    }
    const double now = std::chrono::duration<double>(info.simTime).count();
    if (now >= next_change_) {
      chooseSpeed();
      next_change_ = now + std::uniform_real_distribution<double>(2.0, 6.0)(seed_);
    }
    const double speed = std::min(speed_, std::sqrt(2.0 * 0.8 * distance));
    const auto desired = distance > 1e-6 ? difference * (speed / distance) :
      ignition::math::Vector2d::Zero;
    auto delta = desired - velocity_;
    if (delta.Length() > 0.8 * dt) {delta *= 0.8 * dt / delta.Length();}
    velocity_ += delta;
    ignition::gazebo::Link link(link_);
    link.SetLinearVelocity(ecm, {velocity_.X(), velocity_.Y(), 0.0});
    link.SetAngularVelocity(ecm, ignition::math::Vector3d::Zero);
    if (static_cast<unsigned long long>(info.iterations) % 500ULL == 0ULL) {
      ignmsg << "RandomObstacleSystem model pose=(" << pose.Pos().X() << ","
             << pose.Pos().Y() << ") target=(" << points_[target_].X() << ","
             << points_[target_].Y() << ") v=(" << velocity_.X() << ","
             << velocity_.Y() << ")" << std::endl;
    }
  }
private:
  void chooseSpeed() {speed_ = std::uniform_real_distribution<double>(minimum_, maximum_)(seed_);}
  ignition::gazebo::Entity link_{ignition::gazebo::kNullEntity};
  std::string model_name_;
  std::vector<ignition::math::Vector2d> points_;
  ignition::math::Vector2d velocity_{0.0, 0.0};
  std::mt19937 seed_;
  std::size_t target_{0};
  double minimum_{0.25}, maximum_{1.2}, speed_{0.5}, next_change_{0.0};
};
}
IGNITION_ADD_PLUGIN(srm27::gazebo::systems::RandomObstacleSystem,
  ignition::gazebo::System, ignition::gazebo::ISystemConfigure,
  ignition::gazebo::ISystemPreUpdate)
