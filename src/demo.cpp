/**
 * @file main.cpp
 * @author LDRobot (support@ldrobot.com)
 * @brief  main process App
 *         This code is only applicable to LDROBOT LiDAR LD06 products 
 * sold by Shenzhen LDROBOT Co., LTD    
 * @version 0.1
 * @date 2021-10-28
 *
 * @copyright Copyright (c) 2021  SHENZHEN LDROBOT CO., LTD. All rights
 * reserved.
 * Licensed under the MIT License (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License in the file LICENSE
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <algorithm>
#include <cmath>

#include "ros2_api.h"
#include "ldlidar_driver.h"

void  ToLaserscanMessagePublish(ldlidar::Points2D& src, double lidar_spin_freq, LaserScanSetting& setting,
  rclcpp::Node::SharedPtr& node, rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr& lidarpub);

uint64_t GetSystemTimeStamp(void);

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("ldlidar_published"); // create a ROS2 Node
  std::string product_name;
	std::string topic_name;
	std::string port_name;
  int serial_port_baudrate;
  ldlidar::LDType type_name;
  LaserScanSetting setting;
	setting.frame_id = "base_laser";
  setting.laser_scan_dir = true;
  setting.enable_angle_crop_func = false;
  setting.angle_crop_min = 0.0;
  setting.angle_crop_max = 0.0;
  setting.min_valid_points = 16;
  setting.min_valid_ratio = 0.25;
  setting.enable_filter = true;
  
  // declare ros2 param
  node->declare_parameter<std::string>("product_name", product_name);
  node->declare_parameter<std::string>("topic_name", topic_name);
  node->declare_parameter<std::string>("frame_id", setting.frame_id);
  node->declare_parameter<std::string>("port_name", port_name);
  node->declare_parameter<int>("port_baudrate", serial_port_baudrate);
  node->declare_parameter<bool>("laser_scan_dir", setting.laser_scan_dir);
  node->declare_parameter<bool>("enable_angle_crop_func", setting.enable_angle_crop_func);
  node->declare_parameter<double>("angle_crop_min", setting.angle_crop_min);
  node->declare_parameter<double>("angle_crop_max", setting.angle_crop_max);
  node->declare_parameter<int>("min_valid_points", setting.min_valid_points);
  node->declare_parameter<double>("min_valid_ratio", setting.min_valid_ratio);
  node->declare_parameter<bool>("enable_filter", setting.enable_filter);

  // get ros2 param
  node->get_parameter("product_name", product_name);
  node->get_parameter("topic_name", topic_name);
  node->get_parameter("frame_id", setting.frame_id);
  node->get_parameter("port_name", port_name);
  node->get_parameter("port_baudrate", serial_port_baudrate);
  node->get_parameter("laser_scan_dir", setting.laser_scan_dir);
  node->get_parameter("enable_angle_crop_func", setting.enable_angle_crop_func);
  node->get_parameter("angle_crop_min", setting.angle_crop_min);
  node->get_parameter("angle_crop_max", setting.angle_crop_max);
  node->get_parameter("min_valid_points", setting.min_valid_points);
  node->get_parameter("min_valid_ratio", setting.min_valid_ratio);
  node->get_parameter("enable_filter", setting.enable_filter);

  setting.min_valid_points = std::max(0, setting.min_valid_points);
  setting.min_valid_ratio = std::max(0.0, std::min(1.0, setting.min_valid_ratio));

  ldlidar::LDLidarDriver* ldlidarnode = new ldlidar::LDLidarDriver();

  RCLCPP_INFO(node->get_logger(), "LDLiDAR SDK Pack Version is: %s", ldlidarnode->GetLidarSdkVersionNumber().c_str());
  RCLCPP_INFO(node->get_logger(), "<product_name>: %s", product_name.c_str());
  RCLCPP_INFO(node->get_logger(), "<topic_name>: %s", topic_name.c_str());
  RCLCPP_INFO(node->get_logger(), "<frame_id>: %s", setting.frame_id.c_str());
  RCLCPP_INFO(node->get_logger(), "<port_name>: %s", port_name.c_str());
  RCLCPP_INFO(node->get_logger(), "<port_baudrate>: %d", serial_port_baudrate);
  RCLCPP_INFO(node->get_logger(), "<laser_scan_dir>: %s", (setting.laser_scan_dir?"Counterclockwise":"Clockwise"));
  RCLCPP_INFO(node->get_logger(), "<enable_angle_crop_func>: %s", (setting.enable_angle_crop_func?"true":"false"));
  RCLCPP_INFO(node->get_logger(), "<angle_crop_min>: %f", setting.angle_crop_min);
  RCLCPP_INFO(node->get_logger(), "<angle_crop_max>: %f", setting.angle_crop_max);
  RCLCPP_INFO(node->get_logger(), "<min_valid_points>: %d", setting.min_valid_points);
  RCLCPP_INFO(node->get_logger(), "<min_valid_ratio>: %.2f", setting.min_valid_ratio);
  RCLCPP_INFO(node->get_logger(), "<enable_filter>: %s", (setting.enable_filter ? "true" : "false"));

  if (product_name == "LDLiDAR_LD06") {
    type_name = ldlidar::LDType::LD_06;
  } else if (product_name == "LDLiDAR_LD19") {
    type_name = ldlidar::LDType::LD_19;
  } else if (product_name == "LDLiDAR_STL27L") {
    type_name = ldlidar::LDType::STL_27L;
  } else {
    RCLCPP_ERROR(node->get_logger(), "Error, input <product_name> is illegal.");
    delete ldlidarnode;
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  ldlidarnode->RegisterGetTimestampFunctional(std::bind(&GetSystemTimeStamp)); 

  ldlidarnode->EnableFilterAlgorithnmProcess(setting.enable_filter);

  if (ldlidarnode->Start(type_name, port_name, serial_port_baudrate, ldlidar::COMM_SERIAL_MODE)) {
    RCLCPP_INFO(node->get_logger(), "ldlidar node start is success");
  } else {
    RCLCPP_ERROR(node->get_logger(), "ldlidar node start is fail");
    delete ldlidarnode;
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  bool comm_connected = false;
  const auto connect_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(3000);
  while (rclcpp::ok() && std::chrono::steady_clock::now() < connect_deadline) {
    if (ldlidarnode->WaitLidarCommConnect(100)) {
      comm_connected = true;
      break;
    }
  }
  if (comm_connected) {
    RCLCPP_INFO(node->get_logger(), "ldlidar communication is normal.");
  } else {
    RCLCPP_ERROR(node->get_logger(), "ldlidar communication is abnormal.");
    ldlidarnode->Stop();
    delete ldlidarnode;
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  // create ldlidar data topic and publisher
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher = 
      node->create_publisher<sensor_msgs::msg::LaserScan>(topic_name, 10);
  
  rclcpp::WallRate r(10); //10hz

  ldlidar::Points2D laser_scan_points;
  double lidar_scan_freq;
  auto last_restart_attempt = std::chrono::steady_clock::now() - std::chrono::seconds(10);
  RCLCPP_INFO(node->get_logger(), "Publish topic message:ldlidar scan data.");
  while (rclcpp::ok()) {
    switch (ldlidarnode->GetLaserScanData(laser_scan_points, 1500)){
      case ldlidar::LidarStatus::NORMAL: 
        ldlidarnode->GetLidarScanFreq(lidar_scan_freq);
        ToLaserscanMessagePublish(laser_scan_points, lidar_scan_freq, setting, node, publisher);
        break;
      case ldlidar::LidarStatus::DATA_TIME_OUT:
        RCLCPP_ERROR_THROTTLE(
          node->get_logger(), *node->get_clock(), 1000,
          "get ldlidar data is time out, restarting driver to recover.");
        ldlidarnode->Stop();
        last_restart_attempt = std::chrono::steady_clock::now();
        if (ldlidarnode->Start(type_name, port_name, serial_port_baudrate, ldlidar::COMM_SERIAL_MODE)) {
          RCLCPP_WARN(node->get_logger(), "ldlidar driver restarted after DATA_TIME_OUT.");
        } else {
          RCLCPP_ERROR_THROTTLE(
            node->get_logger(), *node->get_clock(), 2000,
            "ldlidar driver restart failed on %s; will retry.", port_name.c_str());
        }
        break;
      case ldlidar::LidarStatus::STOP: {
        auto now_steady = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::milliseconds>(
              now_steady - last_restart_attempt).count() >= 1000) {
          last_restart_attempt = now_steady;
          if (ldlidarnode->Start(type_name, port_name, serial_port_baudrate, ldlidar::COMM_SERIAL_MODE)) {
            RCLCPP_WARN(node->get_logger(), "ldlidar driver reconnected on %s.", port_name.c_str());
          } else {
            RCLCPP_ERROR_THROTTLE(
              node->get_logger(), *node->get_clock(), 2000,
              "ldlidar driver reconnect failed on %s; will retry.", port_name.c_str());
          }
        }
        break;
      }
      case ldlidar::LidarStatus::DATA_WAIT:
        break;
      default:
        break;
    }

    r.sleep();
  }

  ldlidarnode->Stop();

  delete ldlidarnode;
  ldlidarnode = nullptr;

  RCLCPP_INFO(node->get_logger(), "ldlidar_published is end");
  rclcpp::shutdown();

  return 0;
}

void  ToLaserscanMessagePublish(ldlidar::Points2D& src,  double lidar_spin_freq, LaserScanSetting& setting,
  rclcpp::Node::SharedPtr& node, rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr& lidarpub) {
  if (lidar_spin_freq <= 0.0) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *node->get_clock(), 1000,
      "Dropping LaserScan with non-positive spin frequency: %.3f Hz.", lidar_spin_freq);
    return;
  }

  int beam_size = static_cast<int>(src.size());
  if (beam_size <= 1) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *node->get_clock(), 1000,
      "Dropping degenerate LaserScan with %d points (<= 1).", beam_size);
    return;
  }

  const rclcpp::Time now = node->now();
  rclcpp::Time start_scan_time = now;
  double scan_time = 1.0 / lidar_spin_freq;
  if (src.front().stamp > 0 && src.back().stamp >= src.front().stamp) {
    start_scan_time = rclcpp::Time(
      static_cast<int64_t>(src.front().stamp), now.get_clock_type());
    const double measured_scan_time =
      static_cast<double>(src.back().stamp - src.front().stamp) * 1e-9;
    if (measured_scan_time > 0.0) {
      scan_time = measured_scan_time;
    }
    const double scan_age = (now - start_scan_time).seconds();
    if (scan_age > 1.0) {
      RCLCPP_WARN_THROTTLE(
        node->get_logger(), *node->get_clock(), 1000,
        "Dropping stale LaserScan (age %.3fs > 1.0s).", scan_age);
      return;
    }
  }

  // Adjust the parameters according to the demand
  const float angle_min = 0.0f;
  const float angle_max = static_cast<float>(2.0 * M_PI);
  const float range_min = 0.02f;
  const float range_max = 25.0f;
  const float angle_increment = (angle_max - angle_min) / static_cast<float>(beam_size - 1);

  sensor_msgs::msg::LaserScan output;
  output.header.stamp = start_scan_time;
  output.header.frame_id = setting.frame_id;
  output.angle_min = angle_min;
  output.angle_max = angle_max;
  output.range_min = range_min;
  output.range_max = range_max;
  output.angle_increment = angle_increment;
  output.time_increment = static_cast<float>(scan_time / static_cast<double>(beam_size - 1));
  output.scan_time = static_cast<float>(scan_time);
  // First fill all the data with Nan
  output.ranges.assign(beam_size, std::numeric_limits<float>::quiet_NaN());
  output.intensities.assign(beam_size, std::numeric_limits<float>::quiet_NaN());
  for (const auto& point : src) {
    float range = point.distance / 1000.f;  // distance unit transform to meters
    float intensity = point.intensity;      // laser receive intensity 
    float dir_angle = point.angle;

    if (!std::isfinite(dir_angle)) {
      continue;
    }

    if ((point.distance == 0) && (point.intensity == 0)) { // filter is handled to  0, Nan will be assigned variable.
      range = std::numeric_limits<float>::quiet_NaN(); 
      intensity = std::numeric_limits<float>::quiet_NaN();
    }

    if (setting.enable_angle_crop_func) { // Angle crop setting, Mask data within the set angle range
      if ((dir_angle >= setting.angle_crop_min) && (dir_angle <= setting.angle_crop_max)) {
        range = std::numeric_limits<float>::quiet_NaN();
        intensity = std::numeric_limits<float>::quiet_NaN();
      }
    }

    float angle = ANGLE_TO_RADIAN(dir_angle); // Lidar angle unit form degree transform to radian
    int index = static_cast<int>(ceil((angle - angle_min) / angle_increment));
    if (index < 0 || index >= beam_size) {
      RCLCPP_WARN_THROTTLE(
        node->get_logger(), *node->get_clock(), 1000,
        "Out-of-bounds scan index: %d (beam_size: %d, angle: %f, angle_min: %f, angle_increment: %f)",
        index, beam_size, angle, angle_min, angle_increment);
      continue;
    }

    const int target_index = setting.laser_scan_dir ? (beam_size - index - 1) : index;
    // If the current content is Nan, it is assigned directly
    if (std::isnan(output.ranges[target_index])) {
      output.ranges[target_index] = range;
      output.intensities[target_index] = intensity;
    } else if (!std::isnan(range) && range < output.ranges[target_index]) {
      // Otherwise, only when the distance is less than the current value, it can be reassigned
      output.ranges[target_index] = range;
      output.intensities[target_index] = intensity;
    }
  }

  int valid_count = 0;
  for (float r : output.ranges) {
    if (std::isfinite(r) && r >= range_min && r <= range_max) {
      valid_count++;
    }
  }
  const double valid_ratio = static_cast<double>(valid_count) / static_cast<double>(beam_size);
  if (valid_count < setting.min_valid_points || valid_ratio < setting.min_valid_ratio) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *node->get_clock(), 1000,
      "Dropping sparse LaserScan: valid=%d/%d (%.1f%% < min_valid_points=%d or min_valid_ratio=%.1f%%)",
      valid_count, beam_size, valid_ratio * 100.0,
      setting.min_valid_points, setting.min_valid_ratio * 100.0);
    return;
  }

  lidarpub->publish(output);
}

uint64_t GetSystemTimeStamp(void) {
  std::chrono::time_point<std::chrono::system_clock, std::chrono::nanoseconds> tp = 
    std::chrono::time_point_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now());
  auto tmp = std::chrono::duration_cast<std::chrono::nanoseconds>(tp.time_since_epoch());
  return ((uint64_t)tmp.count());
}

/********************* (C) COPYRIGHT SHENZHEN LDROBOT CO., LTD *******END OF
 * FILE ********/