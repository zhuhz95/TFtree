// 动态广播: 订阅 /turtle1/pose，把乌龟位姿实时发成 world -> turtle1
#include <functional>
#include <memory>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <turtlesim/msg/pose.hpp>

class TurtleTfBroadcaster : public rclcpp::Node {
public:
  TurtleTfBroadcaster() : Node("dynamic_tf_broadcaster") {
    // 动态广播器发的是 /tf（volatile），每来一帧位姿都要重发一次
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    sub_ = this->create_subscription<turtlesim::msg::Pose>(
        "/turtle1/pose", 10,
        std::bind(&TurtleTfBroadcaster::on_pose, this, std::placeholders::_1));
  }

private:
  void on_pose(const turtlesim::msg::Pose::SharedPtr msg) {
    geometry_msgs::msg::TransformStamped tf;

    tf.header.stamp = this->now();   // 动态边必须用当前时间，不能填 0
    tf.header.frame_id = "world";    // 父坐标系: turtlesim 世界系
    tf.child_frame_id = "turtle1";   // 子坐标系: 小乌龟

    // 平移就是乌龟在 world 里的位置，平面运动 z = 0
    tf.transform.translation.x = msg->x;
    tf.transform.translation.y = msg->y;
    tf.transform.translation.z = 0.0;

    // 旋转只有绕 z 的 yaw，就是乌龟的朝向 theta
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, msg->theta);
    tf.transform.rotation.x = q.x();
    tf.transform.rotation.y = q.y();
    tf.transform.rotation.z = q.z();
    tf.transform.rotation.w = q.w();

    broadcaster_->sendTransform(tf);

    // pose 话题约 60 Hz，打印节流到 1 s 一条，别刷屏
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                         "translation: %.2f %.2f 0.00  yaw: %.2f rad",
                         msg->x, msg->y, msg->theta);
  }

  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr sub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TurtleTfBroadcaster>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
