#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <sstream>
#include <string>
#include <utility>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Quaternion.hh>

namespace safe_drive_scenario
{

// The scenario manager moves the pedestrian collision body. This plugin, on
// that body, inserts a visual-only skinned actor and keeps it on the body's
// pose. Gazebo Classic actors have no collision shapes, so contact, LiDAR,
// and the scenario measurements still use the body's single cylinder.
class PedestrianAppearancePlugin final : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = std::move(model);
    world_ = model_->GetWorld();
    actor_name_ = Get<std::string>(sdf, "actor_name", "walking_person_visual");
    skin_ = Get<std::string>(sdf, "skin", "model://pedestrian_appearance/meshes/walk_orange.dae");
    walk_animation_ = Get<std::string>(sdf, "walk_animation", "walk.dae");
    stand_animation_ = Get<std::string>(sdf, "stand_animation", "stand.dae");
    root_height_ = Get<double>(sdf, "root_height", 1.0);
    // Distance walked (m) to animation seconds; matches stride to speed.
    animation_factor_ = Get<double>(sdf, "animation_factor", 5.1);
    // The skin's local axes differ from the body's (+x forward, +z up).
    roll_offset_ = Get<double>(sdf, "roll_offset", M_PI / 2.0);
    yaw_offset_ = Get<double>(sdf, "yaw_offset", M_PI / 2.0);
    // Visual-only impact reaction. The ego footprint matches the chassis
    // collision box in safe_drive_description; the pedestrian radius matches
    // this model's collision cylinder.
    impact_enabled_ = Get<bool>(sdf, "impact_reaction", true);
    ego_name_ = Get<std::string>(sdf, "ego_name", "safe_drive_ego");
    ego_half_length_ = Get<double>(sdf, "ego_length", 4.20) / 2.0;
    ego_half_width_ = Get<double>(sdf, "ego_width", 1.80) / 2.0;
    pedestrian_radius_ = Get<double>(sdf, "pedestrian_radius", 0.28);
    fall_seconds_ = Get<double>(sdf, "fall_seconds", 0.65);
    slide_deceleration_ = Get<double>(sdf, "slide_deceleration", 4.5);
    throw_speed_factor_ = Get<double>(sdf, "throw_speed_factor", 1.15);
    lying_hip_height_ = Get<double>(sdf, "lying_hip_height", 0.16);
    // Below this ego speed the scripted pedestrian has walked into a nearly
    // stopped car: show the person stopping against it instead of falling.
    knockdown_min_speed_ = Get<double>(sdf, "knockdown_min_speed", 1.0);

    if (!world_->ModelByName(actor_name_)) {
      world_->InsertModelString(ActorSdf());
    }
    last_position_ = model_->WorldPose().Pos();
    std::cerr << "SAFE-Drive pedestrian appearance requested: " << actor_name_ << '\n';
    update_connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&PedestrianAppearancePlugin::OnUpdate, this, std::placeholders::_1));
  }

private:
  template<typename T>
  static T Get(const sdf::ElementPtr & sdf, const std::string & key, const T & fallback)
  {
    return sdf && sdf->HasElement(key) ? sdf->Get<T>(key) : fallback;
  }

  std::string ActorSdf() const
  {
    std::ostringstream text;
    text << "<sdf version='1.6'><actor name='" << actor_name_ << "'>"
         << "<pose>0 0 -10 0 0 0</pose>"
         << "<skin><filename>" << skin_ << "</filename><scale>1.0</scale></skin>"
         << "<animation name='walking'><filename>" << walk_animation_
         << "</filename><scale>1.0</scale><interpolate_x>true</interpolate_x></animation>"
         << "<animation name='standing'><filename>" << stand_animation_
         << "</filename><scale>1.0</scale></animation>"
         << "</actor></sdf>";
    return text.str();
  }

  void SetTrajectory(const std::string & type)
  {
    if (type == trajectory_type_) {
      return;
    }
    gazebo::physics::TrajectoryInfoPtr info(new gazebo::physics::TrajectoryInfo());
    info->type = type;
    info->duration = 1.0;
    actor_->SetCustomTrajectory(info);
    trajectory_type_ = type;
  }

  void OnUpdate(const gazebo::common::UpdateInfo & info)
  {
    if (!actor_) {
      actor_ = boost::dynamic_pointer_cast<gazebo::physics::Actor>(
        world_->ModelByName(actor_name_));
      if (!actor_) {
        return;  // Insertion is processed on a later world update.
      }
      SetTrajectory("standing");
      std::cerr << "SAFE-Drive pedestrian appearance attached to " << model_->GetName() << '\n';
    }

    const double now = info.simTime.Double();
    const double elapsed = last_time_ < 0.0 || now < last_time_ ? 0.0 : now - last_time_;
    last_time_ = now;

    if (impact_time_ >= 0.0) {
      UpdateImpact(now);
      return;
    }
    const ignition::math::Pose3d body = model_->WorldPose();
    if (impact_enabled_ && DetectImpact(body, now)) {
      UpdateImpact(now);
      return;
    }
    const double distance = (body.Pos() - last_position_).Length();
    last_position_ = body.Pos();
    if (distance > 1e-4) {
      last_motion_time_ = now;
    }
    // The pose service updates the body at 20 Hz, so hold the walking clip
    // briefly between updates before settling into the standing clip.
    const bool walking = last_motion_time_ >= 0.0 && now - last_motion_time_ < 0.3;
    SetTrajectory(walking ? "walking" : "standing");

    const double heading = body.Rot().Yaw();
    ignition::math::Pose3d pose(
      body.Pos().X(), body.Pos().Y(), body.Pos().Z() + root_height_,
      roll_offset_, 0.0, heading + yaw_offset_);
    actor_->SetWorldPose(pose, false, false);
    actor_->SetScriptTime(actor_->ScriptTime() + (walking ? distance * animation_factor_ : elapsed));
  }

  // Overlap of the pedestrian cylinder with the ego chassis footprint, both
  // projected on the ground plane. On the first overlap, record the throw.
  bool DetectImpact(const ignition::math::Pose3d & body, double now)
  {
    if (!ego_) {
      ego_ = world_->ModelByName(ego_name_);
      if (!ego_) {
        return false;
      }
    }
    const ignition::math::Pose3d ego = ego_->WorldPose();
    const double yaw = ego.Rot().Yaw();
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double dx = body.Pos().X() - ego.Pos().X();
    const double dy = body.Pos().Y() - ego.Pos().Y();
    const double local_x = c * dx + s * dy;
    const double local_y = -s * dx + c * dy;
    const double near_x = std::max(-ego_half_length_, std::min(ego_half_length_, local_x));
    const double near_y = std::max(-ego_half_width_, std::min(ego_half_width_, local_y));
    const double gap_x = local_x - near_x;
    const double gap_y = local_y - near_y;
    if (gap_x * gap_x + gap_y * gap_y > pedestrian_radius_ * pedestrian_radius_) {
      return false;
    }
    const ignition::math::Vector3d velocity = ego_->WorldLinearVel();
    const double speed = std::hypot(velocity.X(), velocity.Y());
    // Thrown along the ego travel direction, nudged away from the side that
    // was hit so a glancing contact does not push the person into the body.
    double direction_x = speed > 0.05 ? velocity.X() / speed : c;
    double direction_y = speed > 0.05 ? velocity.Y() / speed : s;
    const double side = local_y >= 0.0 ? 1.0 : -1.0;
    const double lateral = std::abs(local_x) > ego_half_length_ - 0.2 ? 0.15 : 0.45;
    direction_x += -s * side * lateral;
    direction_y += c * side * lateral;
    const double norm = std::hypot(direction_x, direction_y);
    impact_direction_ = ignition::math::Vector3d(direction_x / norm, direction_y / norm, 0.0);
    knockdown_ = speed >= knockdown_min_speed_;
    impact_speed_ = throw_speed_factor_ * speed;
    impact_feet_ = ignition::math::Vector3d(body.Pos().X(), body.Pos().Y(), body.Pos().Z());
    impact_heading_ = body.Rot().Yaw();
    impact_time_ = now;
    last_time_impact_ = now;
    std::cerr << "SAFE-Drive pedestrian appearance: impact at ego speed " << speed
              << " m/s; visual " << (knockdown_ ? "knock-down" : "stop against the car")
              << " only, contact measurement unchanged\n";
    return true;
  }

  // Slide the feet along the throw with constant deceleration and tip the
  // body over about the horizontal axis normal to the throw. The animation
  // clock is frozen so the walking pose at impact is kept.
  void UpdateImpact(double now)
  {
    if (!knockdown_) {
      SetTrajectory("standing");
      actor_->SetWorldPose(ignition::math::Pose3d(
          impact_feet_.X(), impact_feet_.Y(), impact_feet_.Z() + root_height_,
          roll_offset_, 0.0, impact_heading_ + yaw_offset_), false, false);
      actor_->SetScriptTime(actor_->ScriptTime() + std::max(0.0, now - last_time_impact_));
      last_time_impact_ = now;
      return;
    }
    const double t = std::max(0.0, now - impact_time_);
    const double stop_time = impact_speed_ / slide_deceleration_;
    const double slide_t = std::min(t, stop_time);
    const double slide = impact_speed_ * slide_t - 0.5 * slide_deceleration_ * slide_t * slide_t;
    const ignition::math::Vector3d feet = impact_feet_ + impact_direction_ * slide;
    const double progress = std::min(1.0, t / fall_seconds_);
    // Ease-in: a falling body accelerates as it tips over.
    const double angle = 0.5 * M_PI * progress * progress;
    const ignition::math::Vector3d axis(-impact_direction_.Y(), impact_direction_.X(), 0.0);
    const ignition::math::Quaterniond fall(axis, angle);
    const ignition::math::Quaterniond upright(roll_offset_, 0.0, impact_heading_ + yaw_offset_);
    ignition::math::Vector3d hip = feet + fall.RotateVector(
      ignition::math::Vector3d(0.0, 0.0, root_height_));
    hip.Z(std::max(hip.Z(), feet.Z() + lying_hip_height_));
    actor_->SetWorldPose(ignition::math::Pose3d(hip, fall * upright), false, false);
  }

  gazebo::physics::ModelPtr model_;
  gazebo::physics::ModelPtr ego_;
  gazebo::physics::WorldPtr world_;
  gazebo::physics::ActorPtr actor_;
  gazebo::event::ConnectionPtr update_connection_;
  std::string actor_name_;
  std::string skin_;
  std::string walk_animation_;
  std::string stand_animation_;
  std::string trajectory_type_;
  ignition::math::Vector3d last_position_;
  double root_height_{1.0};
  double animation_factor_{5.1};
  double roll_offset_{M_PI / 2.0};
  double yaw_offset_{M_PI / 2.0};
  double last_time_{-1.0};
  double last_motion_time_{-1.0};
  bool impact_enabled_{true};
  std::string ego_name_;
  double ego_half_length_{2.1};
  double ego_half_width_{0.9};
  double pedestrian_radius_{0.28};
  double fall_seconds_{0.65};
  double slide_deceleration_{4.5};
  double throw_speed_factor_{1.15};
  double lying_hip_height_{0.16};
  double knockdown_min_speed_{1.0};
  bool knockdown_{false};
  double last_time_impact_{0.0};
  double impact_time_{-1.0};
  double impact_speed_{0.0};
  double impact_heading_{0.0};
  ignition::math::Vector3d impact_direction_;
  ignition::math::Vector3d impact_feet_;
};

GZ_REGISTER_MODEL_PLUGIN(PedestrianAppearancePlugin)

}  // namespace safe_drive_scenario
