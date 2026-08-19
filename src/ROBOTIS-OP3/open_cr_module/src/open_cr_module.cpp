/*******************************************************************************
* Copyright 2017 ROBOTIS CO., LTD.
*
* Licensed under the Apache License, Version 2.0 (the "License");
* you may not use this file except in compliance with the License.
* You may obtain a copy of the License at
*
*     http://www.apache.org/licenses/LICENSE-2.0
*
* Unless required by applicable law or agreed to in writing, software
* distributed under the License is distributed on an "AS IS" BASIS,
* WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
* See the License for the specific language governing permissions and
* limitations under the License.
*******************************************************************************/

/* Author: Kayman, Jay Song */

#include "open_cr_module/open_cr_module.h"

#include <cmath>

using namespace robotis_op;

OpenCRModule::OpenCRModule()
    : Node("open_cr_module"),
      control_cycle_msec_(8),
      DEBUG_PRINT(false),
      previous_volt_(0.0),
      present_volt_(0.0)
{
  module_name_ = "open_cr_module";  // set unique module name

  result_["gyro_x"] = 0.0;
  result_["gyro_y"] = 0.0;
  result_["gyro_z"] = 0.0;

  result_["acc_x"] = 0.0;
  result_["acc_y"] = 0.0;
  result_["acc_z"] = 0.0;

  result_["button_mode"] = 0;
  result_["button_start"] = 0;
  result_["button_user"] = 0;

  result_["present_voltage"] = 0.0;

  buttons_["button_mode"] = false;
  buttons_["button_start"] = false;
  buttons_["button_user"] = false;
  buttons_["published_mode"] = false;
  buttons_["published_start"] = false;
  buttons_["published_user"] = false;

  previous_result_["gyro_x"] = 0.0;
  previous_result_["gyro_y"] = 0.0;
  previous_result_["gyro_z"] = 0.0;

  previous_result_["acc_x"] = 0.0;
  previous_result_["acc_y"] = 0.0;
  previous_result_["acc_z"] = 0.0;

  stationary_count_ = 0;
  yaw_frozen_value_ = 0.0;
  yaw_frozen_ = false;
  gyro_bias_z_ = 0.0;
  bias_sample_count_ = 0;
  yaw_base_ = 0.0;
  yaw_integral_ = 0.0;

  last_msg_time_ = rclcpp::Clock().now();
}

OpenCRModule::~OpenCRModule()
{
  if (queue_thread_.joinable())
    queue_thread_.join();
}

void OpenCRModule::initialize(const int control_cycle_msec, robotis_framework::Robot *robot)
{
  control_cycle_msec_ = control_cycle_msec;
  queue_thread_ = std::thread(&OpenCRModule::queueThread, this);
}

void OpenCRModule::queueThread()
{
  auto executor = rclcpp::executors::SingleThreadedExecutor();
  executor.add_node(this->get_node_base_interface());

  /* publisher */
  status_msg_pub_ = this->create_publisher<robotis_controller_msgs::msg::StatusMsg>("/robotis/status", 1);
  imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/robotis/open_cr/imu", 1);
  button_pub_ = this->create_publisher<std_msgs::msg::String>("/robotis/open_cr/button", 1);
  dxl_power_msg_pub_ = this->create_publisher<robotis_controller_msgs::msg::SyncWriteItem>("/robotis/sync_write_item", 1);
  yaw_pub_ = this->create_publisher<std_msgs::msg::Float64>("/robotis/open_cr/yaw", 1);

  rclcpp::WallRate rate(1000.0 / control_cycle_msec_);
  while (rclcpp::ok())
  {
    executor.spin_some();
    rate.sleep();
  }
}

void OpenCRModule::process(std::map<std::string, robotis_framework::Dynamixel *> dxls,
                           std::map<std::string, robotis_framework::Sensor *> sensors)
{
  if (sensors["open-cr"] == NULL)
    return;

  // RCLCPP_INFO(this->get_logger(), "PROCESS()");

  int16_t gyro_x = sensors["open-cr"]->sensor_state_->bulk_read_table_["gyro_x"];
  int16_t gyro_y = sensors["open-cr"]->sensor_state_->bulk_read_table_["gyro_y"];
  int16_t gyro_z = sensors["open-cr"]->sensor_state_->bulk_read_table_["gyro_z"];

  int16_t acc_x = sensors["open-cr"]->sensor_state_->bulk_read_table_["acc_x"];
  int16_t acc_y = sensors["open-cr"]->sensor_state_->bulk_read_table_["acc_y"];
  int16_t acc_z = sensors["open-cr"]->sensor_state_->bulk_read_table_["acc_z"];

  // tambahan yaw
  int16_t yaw_raw = sensors["open-cr"]->sensor_state_->bulk_read_table_["yaw"];
  int16_t pitch_raw = sensors["open-cr"]->sensor_state_->bulk_read_table_["pitch"];
  int16_t roll_raw = sensors["open-cr"]->sensor_state_->bulk_read_table_["roll"];

  uint16_t present_volt = sensors["open-cr"]->sensor_state_->bulk_read_table_["present_voltage"];

  result_["gyro_x"] = lowPassFilter(0.4, -getGyroValue(gyro_x), previous_result_["gyro_x"]);
  result_["gyro_y"] = lowPassFilter(0.4, -getGyroValue(gyro_y), previous_result_["gyro_y"]);
  result_["gyro_z"] = lowPassFilter(0.4, getGyroValue(gyro_z), previous_result_["gyro_z"]);

  // yaw: freeze saat diam + kalibrasi bias gyro + integrasi ulang
  {
    const int FREEZE_MS = 24;
    const int freeze_cycles = std::max(1, FREEZE_MS / control_cycle_msec_);
    const double dt = control_cycle_msec_ / 1000.0;
    static bool first_run = true;

    if (first_run)
    {
      yaw_base_ = yaw_raw;
      yaw_integral_ = 0.0;
      first_run = false;
    }

    bool stationary = (fabs(result_["gyro_z"]) < 0.03);

    if (stationary)
      stationary_count_++;
    else
    {
      if (stationary_count_ > freeze_cycles)
      {
        yaw_base_ = result_["yaw"];
        yaw_integral_ = 0.0;
      }
      stationary_count_ = 0;
    }

    if (stationary_count_ > freeze_cycles)
    {
      if (!yaw_frozen_)
      {
        yaw_frozen_ = true;
        bias_sample_count_ = 0;
        gyro_bias_z_ = 0.0;
        yaw_frozen_value_ = result_["yaw"];
      }
      bias_sample_count_++;
      gyro_bias_z_ += (result_["gyro_z"] - gyro_bias_z_) / bias_sample_count_;

      result_["yaw"] = yaw_frozen_value_;
    }
    else
    {
      yaw_frozen_ = false;
      if (!stationary)
        yaw_integral_ += (result_["gyro_z"] - gyro_bias_z_) * (1.0 / DEGREE2RADIAN) * 10.0 * dt;

      result_["yaw"] = yaw_base_ + yaw_integral_;
    }
  }

  result_["roll"] = roll_raw;
  result_["pitch"] = pitch_raw;

  // RCLCPP_INFO(this->get_logger(), "YAW=%d", yaw_raw);
  // =================================================

  RCLCPP_INFO_EXPRESSION(this->get_logger(), DEBUG_PRINT, " ======================= Gyro ======================== ");
  RCLCPP_INFO_EXPRESSION(this->get_logger(), DEBUG_PRINT,"Raw : %d, %d, %d", gyro_x, gyro_y, gyro_z);
  RCLCPP_INFO_EXPRESSION(this->get_logger(), DEBUG_PRINT,"Filtered : %f, %f, %f", result_["gyro_x"], result_["gyro_y"], result_["gyro_z"]);

  // align axis of Accelerometer to robot and
  result_["acc_x"] = lowPassFilter(0.4, -getAccValue(acc_x), previous_result_["acc_x"]);
  result_["acc_y"] = lowPassFilter(0.4, -getAccValue(acc_y), previous_result_["acc_y"]);
  result_["acc_z"] = lowPassFilter(0.4, getAccValue(acc_z), previous_result_["acc_z"]);

  RCLCPP_INFO_EXPRESSION(this->get_logger(), DEBUG_PRINT, " ======================= Acc ======================== ");
  RCLCPP_INFO_EXPRESSION(this->get_logger(), DEBUG_PRINT, "Raw : %d, %d, %d", acc_x, acc_y, acc_z);
  RCLCPP_INFO_EXPRESSION(this->get_logger(), DEBUG_PRINT, "Filtered : %f, %f, %f", result_["acc_x"], result_["acc_y"], result_["acc_z"]);

  rclcpp::Time update_time(sensors["open-cr"]->sensor_state_->update_time_stamp_.sec_, sensors["open-cr"]->sensor_state_->update_time_stamp_.nsec_);
  rclcpp::Duration update_duration = rclcpp::Clock().now() - update_time;
  if ((update_duration.seconds() * 1000000000 + update_duration.nanoseconds()) > 100000000)
    publishDXLPowerMsg(1);

  uint8_t button_flag = sensors["open-cr"]->sensor_state_->bulk_read_table_["button"];
  result_["button_mode"] = button_flag & 0x01;
  result_["button_start"] = (button_flag & 0x02) >> 1;
  result_["button_user"] = (button_flag & 0x04) >> 2;

  handleButton("mode");
  handleButton("start");
  handleButton("user");

  result_["present_voltage"] = present_volt * 0.1;
  handleVoltage(result_["present_voltage"]);

  publishIMU();

  std_msgs::msg::Float64 yaw_msg;
  // wrap ke rentang [0, 360) — habis 360 kembali ke 0
  double yaw_deg = result_["yaw"] / 10.0;
  yaw_msg.data = std::fmod(yaw_deg, 360.0);
  if (yaw_msg.data < 0.0)
    yaw_msg.data += 360.0;
  yaw_pub_->publish(yaw_msg);

}

// -2000 ~ 2000dps(-32800 ~ 32800), scale factor : 16.4, dps -> rps
double OpenCRModule::getGyroValue(int raw_value)
{
  return (double) raw_value * GYRO_FACTOR * DEGREE2RADIAN;
}

// -2.0 ~ 2.0g(-32768 ~ 32768), 1g = 9.8 m/s^2
double OpenCRModule::getAccValue(int raw_value)
{
  return (double) raw_value * ACCEL_FACTOR;
}

void OpenCRModule::publishIMU()
{
  // fusion imu data
  imu_msg_.header.stamp = this->get_clock()->now();
  imu_msg_.header.frame_id = "body_link";

  //in rad/s
  imu_msg_.angular_velocity.x = result_["gyro_x"];
  imu_msg_.angular_velocity.y = result_["gyro_y"];
  imu_msg_.angular_velocity.z = result_["gyro_z"];

  //in m/s^2
  imu_msg_.linear_acceleration.x = result_["acc_x"] * G_ACC;
  imu_msg_.linear_acceleration.y = result_["acc_y"] * G_ACC;
  imu_msg_.linear_acceleration.z = result_["acc_z"] * G_ACC;

  //Estimation of roll and pitch based on accelerometer data, see http://www.nxp.com/files/sensors/doc/app_note/AN3461.pdf
  double roll   = result_["roll"] / 10.0 * DEGREE2RADIAN;
  double pitch  = result_["pitch"] / 10.0 * DEGREE2RADIAN;
  double yaw    = result_["yaw"] / 10.0 * DEGREE2RADIAN;

  Eigen::Quaterniond orientation = robotis_framework::convertRPYToQuaternion(roll, pitch, yaw);

  imu_msg_.orientation.x = orientation.x();
  imu_msg_.orientation.y = orientation.y();
  imu_msg_.orientation.z = orientation.z();
  imu_msg_.orientation.w = orientation.w();

  imu_pub_->publish(imu_msg_);
}

void OpenCRModule::handleButton(const std::string &button_name)
{
  std::string button_key = "button_" + button_name;
  std::string button_published = "published_" + button_name;

  bool pushed = (result_[button_key] == 1.0);
  // same state
  if (buttons_[button_key] == pushed)
  {
    if (pushed == true && buttons_[button_published] == false)
    {
      // check long press
      rclcpp::Duration button_duration = rclcpp::Clock().now() - buttons_press_time_[button_name];
      if (button_duration.seconds() > 2.0)
      {
        publishButtonMsg(button_name + "_long");
        buttons_[button_published] = true;
      }
    }
  }
  else    // state is changed
  {
    buttons_[button_key] = pushed;

    if (pushed == true)
    {
      buttons_press_time_[button_name] = rclcpp::Clock().now();
      buttons_[button_published] = false;
    }
    else
    {
      rclcpp::Duration button_duration = rclcpp::Clock().now() - buttons_press_time_[button_name];

      if (button_duration.seconds() < 2.0)     // short press
        publishButtonMsg(button_name);
      else
        // long press
        ;
    }
  }
}

void OpenCRModule::publishButtonMsg(const std::string &button_name)
{
  std_msgs::msg::String button_msg;
  button_msg.data = button_name;

  button_pub_->publish(button_msg);
  publishStatusMsg(robotis_controller_msgs::msg::StatusMsg::STATUS_INFO, "Button : " + button_name);
}

void OpenCRModule::handleVoltage(double present_volt)
{
  double voltage_ratio = 0.4;
  previous_volt_ =
      (previous_volt_ != 0) ? previous_volt_ * (1 - voltage_ratio) + present_volt * voltage_ratio : present_volt;

  if (fabs(present_volt_ - previous_volt_) >= 0.1)
  {
    // check last published time
    rclcpp::Time now = rclcpp::Clock().now();
    rclcpp::Duration dur = now - last_msg_time_;
    if (dur.seconds() < 1)
      return;

    last_msg_time_ = now;

    present_volt_ = previous_volt_;
    std::stringstream log_stream;
    log_stream << "Present Volt : " << present_volt_ << "V";
    publishStatusMsg(
        (present_volt_ < 11 ? 
            robotis_controller_msgs::msg::StatusMsg::STATUS_WARN : robotis_controller_msgs::msg::StatusMsg::STATUS_INFO),
        log_stream.str());
    RCLCPP_INFO_EXPRESSION(this->get_logger(), DEBUG_PRINT, "Present Volt : %fV, Read Volt : %fV", previous_volt_, result_["present_voltage"]);
  }
}

void OpenCRModule::publishStatusMsg(unsigned int type, std::string msg)
{
  robotis_controller_msgs::msg::StatusMsg status_msg;
  status_msg.header.stamp = this->get_clock()->now();
  status_msg.type = type;
  status_msg.module_name = "SENSOR";
  status_msg.status_msg = msg;

  status_msg_pub_->publish(status_msg);
}

void OpenCRModule::publishDXLPowerMsg(unsigned int value)
{
  robotis_controller_msgs::msg::SyncWriteItem sync_write_msg;
  sync_write_msg.item_name = "dynamixel_power";
  sync_write_msg.joint_name.push_back("open-cr");
  sync_write_msg.value.push_back(value);

  dxl_power_msg_pub_->publish(sync_write_msg);
}

double OpenCRModule::lowPassFilter(double alpha, double x_new, double &x_old)
{
  double filtered_value = alpha * x_new + (1.0 - alpha) * x_old;
  x_old = filtered_value;

  return filtered_value;
}
