// 监听方: 每 1 s 查一次 base_link -> laser 的变换，打印平移与旋转
#include <functional>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

using namespace std::chrono_literals;

class TfListener : public rclcpp::Node {
public:
  TfListener() : Node("tf_listener") {
    // buffer 先建，再交给 listener
    buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
    timer_ = this->create_wall_timer(1s, std::bind(&TfListener::on_timer, this));
  }

private:
  void on_timer() {
    try {
      // 目标帧、源帧、时间: 查当前时刻
      auto tf = buffer_->lookupTransform("base_link", "laser", this->now());
      auto t = tf.transform.translation;   // 平移
      auto r = tf.transform.rotation;      // 四元数

      RCLCPP_INFO(this->get_logger(), "translation: %.2f %.2f %.2f", t.x, t.y, t.z);
      RCLCPP_INFO(this->get_logger(), "rotation:    %.2f %.2f %.2f %.2f",
                  r.x, r.y, r.z, r.w);

      // 顺便换成角度，和题目里的 10° 对照
      tf2::Quaternion q(r.x, r.y, r.z, r.w);
      double roll = 0.0, pitch = 0.0, yaw = 0.0;
      tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
      const double r2d = 180.0 / 3.14159265358979323846;
      RCLCPP_INFO(this->get_logger(), "rpy(deg):    %.1f %.1f %.1f",
                  roll * r2d, pitch * r2d, yaw * r2d);
    } catch (const tf2::TransformException & ex) {
      // 边还没发出来时走这里，不是崩溃
      RCLCPP_WARN(this->get_logger(), "%s", ex.what());
    }
  }

  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TfListener>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
