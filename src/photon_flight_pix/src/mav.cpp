#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/bool.hpp>
#include <mavros_msgs/srv/set_mode.hpp>

/*
  ONCE AGAIN I HAVE NOT TESTED STOP COMMAND OR PHOTOS THIS IS PROOF OF CONCEPT UNTIL I CAN TEST AT OAIRE
*/

class PixNode : public rclcpp::Node {
public:
  PixNode() : Node("pix_node") {
    gps_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("gps/readings", 10);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", 10);
    camera_trigger_pub_ = create_publisher<std_msgs::msg::Bool>("/camera/trigger", 10);
    mavros_set_mode_client_ = create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");

    cmd_stop_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/cmd_stop", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data) {
          RCLCPP_WARN(get_logger(), "ANOMALY DETECTED - Setting BRAKE mode and triggering camera");
          auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
          request->custom_mode = "BRAKE";
          mavros_set_mode_client_->async_send_request(request);

          std_msgs::msg::Bool trigger;
          trigger.data = true;
          camera_trigger_pub_->publish(trigger);
        }
      });

    gps_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      "/mavros/global_position/global", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::NavSatFix::SharedPtr m) {
        if (m->status.status < 0) {  // STATUS_NO_FIX = -1
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No GPS fix");
          return;
        }
        std_msgs::msg::Float64MultiArray out;
        const double gps_timestamp = m->header.stamp.sec
          + static_cast<double>(m->header.stamp.nanosec) / 1e9;
        out.data = {m->latitude, m->longitude, m->altitude, gps_timestamp};
        gps_pub_->publish(out);
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "GPS fix: lat=%.6f lon=%.6f altitude=%.2f m timestamp=%.3f",
          m->latitude, m->longitude, m->altitude, gps_timestamp);
      });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/mavros/imu/data", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::SharedPtr m) {
        sensor_msgs::msg::Imu message;
        message.header.stamp = m->header.stamp;
        message.header.frame_id = "imu_link";
        
        // https://www.mathwords.com/q/quaternion.htm
        // orientation is a quanternion, commonly used in aerospace and robotics for 3d rotation 
        // x, y and z are imaginary numbers and the w is the magnitude of rotation 
        message.orientation = m->orientation;
        message.orientation_covariance = m->orientation_covariance;
        message.linear_acceleration_covariance[0] = -1;
        message.angular_velocity_covariance[0] = -1;
        imu_pub_->publish(message);
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "IMU: orientation=[%.3f, %.3f, %.3f, %.3f] accel=[%.3f, %.3f, %.3f] m/s^2 "
          "gyro=[%.3f, %.3f, %.3f] rad/s",
          message.orientation.x, message.orientation.y,
          message.orientation.z, message.orientation.w,
          m->linear_acceleration.x, m->linear_acceleration.y,
          m->linear_acceleration.z, m->angular_velocity.x,
          m->angular_velocity.y, m->angular_velocity.z);
      });
  }
private:
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr cmd_stop_sub_;
  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr mavros_set_mode_client_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr gps_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr camera_trigger_pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PixNode>());
  rclcpp::shutdown();
}
