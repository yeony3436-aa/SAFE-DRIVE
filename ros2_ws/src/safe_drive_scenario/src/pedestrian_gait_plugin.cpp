#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <utility>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

namespace safe_drive_scenario
{

constexpr double kPi = 3.14159265358979323846;

// The scenario manager owns the pedestrian's world pose. This plugin only
// moves visual-only limbs, leaving the original body contact shape intact.
class PedestrianGaitPlugin final : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr) override
  {
    model_ = std::move(model);
    const std::array<std::string, 4> names{
      "left_hip", "right_hip", "left_shoulder", "right_shoulder"};
    for (std::size_t index = 0; index < names.size(); ++index) {
      joints_[index] = model_->GetJoint(names[index]);
      if (!joints_[index]) {
        gzerr << "Pedestrian gait joint missing: " << names[index] << '\n';
        return;
      }
    }
    last_y_ = model_->WorldPose().Pos().Y();
    std::cerr << "SAFE-Drive pedestrian gait loaded for " << model_->GetName() << '\n';
    update_connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&PedestrianGaitPlugin::OnUpdate, this, std::placeholders::_1));
  }

private:
  void OnUpdate(const gazebo::common::UpdateInfo & info)
  {
    const double now = info.simTime.Double();
    if (last_update_time_ < 0.0 || now < last_update_time_) {
      last_update_time_ = now;
      last_motion_time_ = -1.0;
      last_y_ = model_->WorldPose().Pos().Y();
      return;
    }
    const double distance = std::abs(model_->WorldPose().Pos().Y() - last_y_);
    last_y_ = model_->WorldPose().Pos().Y();
    if (distance > 0.001) {
      last_motion_time_ = now;
    }
    const double elapsed = now - last_update_time_;
    if (elapsed < 0.02) {
      return;
    }
    last_update_time_ = now;

    // The position service runs at 20 Hz. A short hold prevents the limbs
    // from freezing between successive pose updates, then settles to standing.
    const double time_since_motion = now - last_motion_time_;
    const double activity = last_motion_time_ < 0.0 ? 0.0 :
      std::clamp((0.32 - time_since_motion) / 0.20, 0.0, 1.0);
    if (activity > 0.0) {
      phase_ += elapsed * 2.0 * kPi * 1.35;
    }
    const double swing = 0.38 * activity * std::sin(phase_);
    // Arms move opposite their corresponding legs.
    const std::array<double, 4> angles{swing, -swing, -0.75 * swing, 0.75 * swing};
    bool set_succeeded = true;
    for (std::size_t index = 0; index < joints_.size(); ++index) {
      set_succeeded &= joints_[index]->SetPosition(0, angles[index]);
    }
    if (activity > 0.0 && !reported_motion_) {
      std::cerr << "SAFE-Drive pedestrian gait moving; requested=" << angles[0]
                << " measured=" << joints_[0]->Position(0)
                << " set_succeeded=" << set_succeeded << '\n';
      reported_motion_ = true;
    }
  }

  gazebo::physics::ModelPtr model_;
  std::array<gazebo::physics::JointPtr, 4> joints_;
  gazebo::event::ConnectionPtr update_connection_;
  double last_y_{0.0};
  double last_update_time_{-1.0};
  double last_motion_time_{-1.0};
  double phase_{0.0};
  bool reported_motion_{false};
};

GZ_REGISTER_MODEL_PLUGIN(PedestrianGaitPlugin)

}  // namespace safe_drive_scenario
