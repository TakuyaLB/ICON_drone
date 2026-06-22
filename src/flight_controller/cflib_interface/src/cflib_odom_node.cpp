#include "nav_msgs/msg/odometry.hpp"
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>

// Adapter: /{cf_name}/odom (published by the EXTERNAL crazyswarm2 crazyflie_server)
// -> /odom, for controller_manager (its px4_odom_sub_ is hardcoded to /odom).
//
// FRAME CONTRACT controller_manager expects on /odom: position in world ENU,
// linear velocity in world ENU, orientation as a ROS quaternion.
//
// ⚠️ THE CATCH (why this is not a pure relay): crazyswarm2 fills twist.linear from the
// Crazyflie firmware Kalman states kalman.statePX/PY/PZ. Those are velocity in the
// BODY frame — confirmed in firmware: kalman_core.h states "PX, PY, PZ: the quad's
// velocity in its body frame", and estimator_kalman.c logs statePX as the raw
// S[KC_STATE_PX]. (The message also declares it via child_frame_id = the drone.)
// So we rotate velocity body->world here using the message's own orientation.
//
// Position and orientation are already world-frame and pass through unchanged. The twist.angular is the BODY-frame gyro rate (p,q,r), NOT Euler-angle rates. It is currently unused by controller_manager (getOdom() returns head<9>(), dropping the angular-velocity components 9-11), so we leave it unconverted and pass it through.

class CflibOdomNode : public rclcpp::Node
{
public:
  CflibOdomNode() : Node("cflib_odom_node")
  {
    declare_parameter("cf_name", std::string("crazyflie_real"));
    const std::string cf_name = get_parameter("cf_name").as_string();
    const std::string cf_odom_topic = "/" + cf_name + "/odom";

    pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::QoS(200));
    sub_ = create_subscription<nav_msgs::msg::Odometry>(
      cf_odom_topic, rclcpp::QoS(200),
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        nav_msgs::msg::Odometry out = *msg;

        // Rotate body-frame linear velocity into the world frame using the pose
        // orientation (world<-body). q = (w, x, y, z).
        const auto& q = msg->pose.pose.orientation;
        Eigen::Quaterniond R(q.w, q.x, q.y, q.z);
        R.normalize();
        const Eigen::Vector3d v_body(msg->twist.twist.linear.x,
                                     msg->twist.twist.linear.y,
                                     msg->twist.twist.linear.z);
        const Eigen::Vector3d v_world = R * v_body;
        out.twist.twist.linear.x = v_world.x();
        out.twist.twist.linear.y = v_world.y();
        out.twist.twist.linear.z = v_world.z();

        pub_->publish(out);
      });

    RCLCPP_INFO(get_logger(),
                "Relaying %s -> /odom (velocity rotated body->world)", cf_odom_topic.c_str());
  }

private:
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
};

int main(int argc, char** argv)
{
  setvbuf(stdout, NULL, _IONBF, BUFSIZ);
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CflibOdomNode>());
  rclcpp::shutdown();
  return 0;
}
