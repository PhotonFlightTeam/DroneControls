#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

/*
Reads the Cube+ (ArduPilot) GPS and IMU through MAVROS.
Run this node with:
  ros2 run photon_flight_pix mav
Run mavros first, e.g.
  ros2 run mavros mavros_node --ros-args -p fcu_url:=/dev/ttyACM0:921600
MAVROS publishes
  /mavros/global_position/global  GPS fix (NavSatFix)
  /mavros/imu/data                IMU orientation, acceleration, and angular velocity
Acceleration is in m/s^2 and angular velocity in rad/s, both in the FCU body frame
(z reads ~ +/-9.8 when sitting still)

Publishes
  gps/readings  Float64MultiArray {lat, lon, altitude, timestamp}
  /imu/data     sensor_msgs/Imu with orientation only; acceleration and angular velocity are unavailable
Don't run this alongside gpscapture / imucapture, they publish on the same topics
*/
class PixNode : public rclcpp::Node {
public:
  PixNode() : Node("pix_node") {
    gps_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("gps/readings", 10);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", 10);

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
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr gps_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PixNode>());
  rclcpp::shutdown();
}
