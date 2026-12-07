#include <cmath>
#include <limits>
#include <string>

#include "geometry_msgs/Twist.h"
#include "ros/ros.h"
#include "sensor_msgs/Range.h"

namespace {

struct SensorState {
  float range_m = std::numeric_limits<float>::infinity();
  bool received = false;
};

SensorState g_front_sensor;
SensorState g_right_sensor;
SensorState g_left_sensor;

void frontScanCallback(const sensor_msgs::Range::ConstPtr& msg) {
  g_front_sensor.range_m = msg->range;
  g_front_sensor.received = true;
}

void rightScanCallback(const sensor_msgs::Range::ConstPtr& msg) {
  g_right_sensor.range_m = msg->range;
  g_right_sensor.received = true;
}

void leftScanCallback(const sensor_msgs::Range::ConstPtr& msg) {
  g_left_sensor.range_m = msg->range;
  g_left_sensor.received = true;
}

bool isObstacleWithinThreshold(const SensorState& sensor, double threshold_m, const std::string& side) {
  if (!sensor.received || !std::isfinite(sensor.range_m)) {
    return false;
  }
  if (sensor.range_m < threshold_m) {
    ROS_WARN_THROTTLE(1.0, "Collision risk on %s IR sensor (%.3f m < %.3f m). Halting robot.",
                      side.c_str(), sensor.range_m, threshold_m);
    return true;
  }
  return false;
}

bool hasCollisionRisk(double threshold_m) {
  bool front = isObstacleWithinThreshold(g_front_sensor, threshold_m, "front");
  bool right = isObstacleWithinThreshold(g_right_sensor, threshold_m, "right");
  bool left = isObstacleWithinThreshold(g_left_sensor, threshold_m, "left");
  return front || right || left;
}

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "square_test");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  double linear_speed = 0.05;      // m/s
  double angular_speed = M_PI / 4; // rad/s (45 deg/s)
  double side_length = 0.5;        // meters
  double turn_angle = M_PI / 2;    // radians (90 deg)
  double pause_duration = 1.0;     // seconds
  double safety_distance_m = 0.15; // meters
  double loop_rate_hz = 10.0;

  pnh.param("linear_speed", linear_speed, linear_speed);
  pnh.param("angular_speed", angular_speed, angular_speed);
  pnh.param("side_length", side_length, side_length);
  pnh.param("turn_angle", turn_angle, turn_angle);
  pnh.param("pause_duration", pause_duration, pause_duration);
  pnh.param("safety_distance_m", safety_distance_m, safety_distance_m);
  pnh.param("loop_rate_hz", loop_rate_hz, loop_rate_hz);

  if (linear_speed <= 0.0 || angular_speed <= 0.0) {
    ROS_ERROR("linear_speed and angular_speed must be strictly positive.");
    return 1;
  }

  ros::Publisher cmd_vel_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
  ros::Subscriber ir_front_sub = nh.subscribe("/ir_front_sensor", 10, frontScanCallback);
  ros::Subscriber ir_right_sub = nh.subscribe("/ir_right_sensor", 10, rightScanCallback);
  ros::Subscriber ir_left_sub = nh.subscribe("/ir_left_sensor", 10, leftScanCallback);

  geometry_msgs::Twist stop_cmd;
  stop_cmd.linear.x = 0.0;
  stop_cmd.angular.z = 0.0;

  geometry_msgs::Twist move_cmd = stop_cmd;
  ros::Rate loop_rate(loop_rate_hz);

  enum class State { FORWARD, PAUSE_AFTER_FORWARD, TURN, PAUSE_AFTER_TURN };
  State state = State::FORWARD;
  ros::Time state_start = ros::Time::now();

  while (ros::ok()) {
    ros::spinOnce();

    if (hasCollisionRisk(safety_distance_m)) {
      cmd_vel_pub.publish(stop_cmd);
      // Hold state timer while paused for safety obstacle clearance.
      state_start = ros::Time::now();
      loop_rate.sleep();
      continue;
    }

    const double elapsed = (ros::Time::now() - state_start).toSec();

    switch (state) {
      case State::FORWARD:
        move_cmd.linear.x = linear_speed;
        move_cmd.angular.z = 0.0;
        if (elapsed >= side_length / linear_speed) {
          state = State::PAUSE_AFTER_FORWARD;
          state_start = ros::Time::now();
        }
        break;

      case State::PAUSE_AFTER_FORWARD:
        move_cmd = stop_cmd;
        if (elapsed >= pause_duration) {
          state = State::TURN;
          state_start = ros::Time::now();
        }
        break;

      case State::TURN:
        move_cmd.linear.x = 0.0;
        move_cmd.angular.z = angular_speed;
        if (elapsed >= turn_angle / angular_speed) {
          state = State::PAUSE_AFTER_TURN;
          state_start = ros::Time::now();
        }
        break;

      case State::PAUSE_AFTER_TURN:
        move_cmd = stop_cmd;
        if (elapsed >= pause_duration) {
          state = State::FORWARD;
          state_start = ros::Time::now();
        }
        break;
    }

    cmd_vel_pub.publish(move_cmd);
    loop_rate.sleep();
  }

  cmd_vel_pub.publish(stop_cmd);
  return 0;
}
