#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

#include <ignition/math/Pose3.hh>
#include <ignition/math/Quaternion.hh>
#include <ignition/math/Vector3.hh>

#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

namespace gazebo
{

namespace
{

double normalizeAngle(double angle) {
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

ignition::math::Vector3d parseWaypoint(const std::string& text) {
  ignition::math::Vector3d waypoint(0.0, 0.0, 0.0);
  std::stringstream ss(text);
  ss >> waypoint.X() >> waypoint.Y() >> waypoint.Z();
  return waypoint;
}

}  // namespace

class ObstaclePathPlugin : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = model;
    if (!model_) {
      gzerr << "[obstaclePathPlugin] No model pointer received.\n";
      return;
    }

    if (sdf->HasElement("velocity")) {
      velocity_ = std::max(0.0, sdf->Get<double>("velocity"));
    }
    if (sdf->HasElement("angular_velocity")) {
      angular_velocity_ = std::max(0.0, sdf->Get<double>("angular_velocity"));
    }
    if (sdf->HasElement("loop")) {
      loop_ = sdf->Get<bool>("loop");
    }

    if (sdf->HasElement("path")) {
      sdf::ElementPtr path = sdf->GetElement("path");
      if (path->HasElement("waypoint")) {
        sdf::ElementPtr waypoint = path->GetElement("waypoint");
        while (waypoint) {
          waypoints_.push_back(parseWaypoint(waypoint->Get<std::string>()));
          waypoint = waypoint->GetNextElement("waypoint");
        }
      }
    }

    if (waypoints_.empty()) {
      gzerr << "[obstaclePathPlugin] Model '" << model_->GetName()
            << "' has no waypoints; obstacle will remain static.\n";
      return;
    }

    ignition::math::Pose3d pose = model_->WorldPose();
    pose.Pos() = waypoints_.front();
    if (waypoints_.size() > 1) {
      const ignition::math::Vector3d direction = waypoints_[1] - waypoints_[0];
      pose.Rot() = ignition::math::Quaterniond(0.0, 0.0, std::atan2(direction.Y(), direction.X()));
      target_index_ = 1;
    }
    model_->SetWorldPose(pose);

    update_connection_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&ObstaclePathPlugin::onUpdate, this, std::placeholders::_1));

    gzmsg << "[obstaclePathPlugin] Model '" << model_->GetName()
          << "' loaded with " << waypoints_.size() << " waypoints, velocity="
          << velocity_ << " m/s.\n";
  }

private:
  void onUpdate(const common::UpdateInfo& info) {
    if (!model_ || waypoints_.size() < 2 || velocity_ <= 0.0) {
      last_sim_time_ = info.simTime;
      return;
    }

    if (last_sim_time_ == common::Time::Zero) {
      last_sim_time_ = info.simTime;
      return;
    }

    const double dt = (info.simTime - last_sim_time_).Double();
    last_sim_time_ = info.simTime;
    if (dt <= 0.0) {
      return;
    }

    ignition::math::Pose3d pose = model_->WorldPose();
    ignition::math::Vector3d position = pose.Pos();
    const ignition::math::Vector3d target = waypoints_[target_index_];
    const ignition::math::Vector3d delta = target - position;
    const double distance = delta.Length();

    if (distance < 1e-4) {
      advanceTarget();
      return;
    }

    const double step = velocity_ * dt;
    const ignition::math::Vector3d direction = delta / distance;
    if (step >= distance) {
      position = target;
      advanceTarget();
    } else {
      position += direction * step;
    }

    const double target_yaw = std::atan2(direction.Y(), direction.X());
    double yaw = pose.Rot().Yaw();
    if (angular_velocity_ > 0.0) {
      const double yaw_error = normalizeAngle(target_yaw - yaw);
      const double max_yaw_step = angular_velocity_ * dt;
      yaw += std::max(-max_yaw_step, std::min(max_yaw_step, yaw_error));
    } else {
      yaw = target_yaw;
    }

    pose.Pos() = position;
    pose.Rot() = ignition::math::Quaterniond(0.0, 0.0, yaw);
    model_->SetWorldPose(pose);
  }

  void advanceTarget() {
    if (loop_) {
      target_index_ = (target_index_ + 1) % waypoints_.size();
      return;
    }

    if (forward_) {
      if (target_index_ + 1 < waypoints_.size()) {
        target_index_++;
      } else {
        forward_ = false;
        target_index_ = waypoints_.size() - 2;
      }
    } else {
      if (target_index_ > 0) {
        target_index_--;
      } else {
        forward_ = true;
        target_index_ = 1;
      }
    }
  }

  physics::ModelPtr model_;
  event::ConnectionPtr update_connection_;
  std::vector<ignition::math::Vector3d> waypoints_;
  common::Time last_sim_time_;
  double velocity_ = 0.5;
  double angular_velocity_ = 0.8;
  std::size_t target_index_ = 0;
  bool loop_ = false;
  bool forward_ = true;
};

GZ_REGISTER_MODEL_PLUGIN(ObstaclePathPlugin)

}  // namespace gazebo
