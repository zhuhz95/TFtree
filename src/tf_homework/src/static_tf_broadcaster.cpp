// 静态广播: 车体 base_link 上装雷达 laser（前 0.35 m、高 0.18 m、向下倾斜 10°）
#include <memory>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/static_transform_broadcaster.h>

class StaticTfBroadcaster : public rclcpp::Node {
public:
  StaticTfBroadcaster() : Node("static_tf_broadcaster") {
    // 静态广播器用 transient_local 的 /tf_static，必须活到节点结束，所以放成员里
    broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    send();
  }

private:
  void send() {
    geometry_msgs::msg::TransformStamped tf;

    tf.header.stamp = this->now();      // 静态边与时间无关，填当前时刻即可
    tf.header.frame_id = "base_link";   // 父坐标系
    tf.child_frame_id = "laser";        // 子坐标系

    // 平移: 前 0.35 m、左右居中、高 0.18 m（REP-103: x 前、y 左、z 上）
    tf.transform.translation.x = 0.35;
    tf.transform.translation.y = 0.00;
    tf.transform.translation.z = 0.18;

    // 旋转: 向下倾斜 10° 是绕 y 的 pitch，10° = 0.1745 rad
    tf2::Quaternion q;
    q.setRPY(0.0, 0.1745, 0.0);
    tf.transform.rotation.x = q.x();
    tf.transform.rotation.y = q.y();
    tf.transform.rotation.z = q.z();
    tf.transform.rotation.w = q.w();

    broadcaster_->sendTransform(tf);    // 静态边只发一次

    RCLCPP_INFO(this->get_logger(), "translation: %.2f %.2f %.2f",
                tf.transform.translation.x, tf.transform.translation.y,
                tf.transform.translation.z);
    RCLCPP_INFO(this->get_logger(), "rotation:    %.2f %.2f %.2f %.2f",
                tf.transform.rotation.x, tf.transform.rotation.y,
                tf.transform.rotation.z, tf.transform.rotation.w);
  }

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<StaticTfBroadcaster>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
