# ROS 2 Humble TF 树作业

> 依据：《TF树作业.docx》三道题（静态广播 / 动态广播 / 监听器）。
>
> 环境：Ubuntu 22.04 + ROS 2 Humble（WSL2）。`colcon build` 已通过，三个节点都实跑过，
> 本文里的数值都是实测输出。

## 0. 三题一览

| 题目 | 发布 / 查询的边 | 节点 | 核心接口 | 验收命令 |
| --- | --- | --- | --- | --- |
| 1 静态 | `base_link -> laser` | `static_tf_broadcaster` | `tf2_ros::StaticTransformBroadcaster` → `/tf_static`（`transient_local` 锁存） | `ros2 run tf2_ros tf2_echo base_link laser` |
| 2 动态 | `world -> turtle1` | `dynamic_tf_broadcaster` | `tf2_ros::TransformBroadcaster` → `/tf`（每帧重发） | `ros2 run tf2_ros tf2_echo world turtle1` |
| 3 监听器 | 查询 `base_link -> laser` | `tf_listener` | `tf2_ros::Buffer::lookupTransform(target, source, time)`，每 1 s 一次 | `ros2 run tf_homework tf_listener` |

三个节点都在同一个 ament_cmake 功能包 `tf_homework` 里，共用一次编译；也可以用
[`launch/tf_homework.launch.py`](src/tf_homework/launch/tf_homework.launch.py) 一条命令起全部，
见 §5。

## 1. 目录结构与代码风格

```
tf_homework/                          # colcon 工作空间
├── .vscode/settings.json             # cmake.sourceDirectory 指向功能包
├── .gitignore                        # 忽略 build/install/log、C++ 中间产物等
├── README.md                         # 本文（作业说明）
├── build/                            # colcon 构建产物（已 gitignore）
├── install/
├── log/
└── src/
    └── tf_homework/                  # 功能包
        ├── CMakeLists.txt
        ├── package.xml
        ├── launch/
        │   └── tf_homework.launch.py # 一键启动（带参数）
        └── src/
            ├── static_tf_broadcaster.cpp
            ├── dynamic_tf_broadcaster.cpp
            └── tf_listener.cpp
```

三个节点写法统一：

- 类和函数的花括号与签名同一行（`class X : public rclcpp::Node {`、`void on_timer() {`）；
- 成员变量放在类末尾，回调方法放 `private:`；
- ROS 头文件用尖括号（`<rclcpp/rclcpp.hpp>`、`<tf2_ros/buffer.h>`）；
- `main` 里先建节点再 spin，便于以后加 executor / 多线程：

```cpp
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TfListener>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
```

## 2. 第 1 题：静态广播 `base_link -> laser`

### 2.1 思路

雷达是固定安装，位姿不随时间变化，所以用 `StaticTransformBroadcaster`：它把边发到
`/tf_static`，QoS 是 `transient_local`（锁存），后启动的 `tf2_echo`、RViz 也能立刻拿到。
因此 `sendTransform()` 只在构造函数里调一次，但 **`main` 里必须继续 `spin`**，
节点一退出锁存就没了。

### 2.2 位姿取值

REP-103 约定：x 向前、y 向左、z 向上。

| 题目描述 | 分量 | 值 |
| --- | --- | --- |
| 相对中心前 0.35 m | `translation.x` | 0.35 |
| 左右居中 | `translation.y` | 0.00 |
| 高 0.18 m | `translation.z` | 0.18 |
| 向下倾斜 10° | `pitch`（绕 y） | +0.1745 rad |

“向下倾斜”是绕 **+y** 转正角：绕 +y 旋转会把 x 轴压向 −z，正好是低头，所以 pitch 取正号。
四元数 = (0, sin5°, 0, cos5°) = **(0, 0.0871, 0, 0.9962)**，与题目预期的
`0.00 0.09 0.00 1.00` 一致。

### 2.3 关键代码

```cpp
StaticTfBroadcaster() : Node("static_tf_broadcaster") {
  // 静态广播器用 transient_local 的 /tf_static，必须活到节点结束，所以放成员里
  broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
  send();
}

void send() {
  tf.header.stamp = this->now();
  tf.header.frame_id = "base_link";   // 父坐标系
  tf.child_frame_id = "laser";        // 子坐标系

  tf.transform.translation.x = 0.35;  // 前 0.35 m
  tf.transform.translation.z = 0.18;  // 高 0.18 m

  tf2::Quaternion q;
  q.setRPY(0.0, 0.1745, 0.0);         // 向下倾斜 10° = 0.1745 rad
  ...
  broadcaster_->sendTransform(tf);    // 静态边只发一次
}
```

### 2.4 运行与实测输出

```bash
ros2 run tf_homework static_tf_broadcaster      # 终端 A
ros2 run tf2_ros tf2_echo base_link laser       # 终端 B
```

终端 A：

```
[INFO] [static_tf_broadcaster]: translation: 0.35 0.00 0.18
[INFO] [static_tf_broadcaster]: rotation:    0.00 0.09 0.00 1.00
```

终端 B：

```
At time 0.0
- Translation: [0.350, 0.000, 0.180]
- Rotation: in Quaternion (xyzw) [0.000, 0.087, 0.000, 0.996]
- Rotation: in RPY (radian) [0.000, 0.174, 0.000]
- Rotation: in RPY (degree) [0.000, 9.998, 0.000]
- Matrix:
  0.985  0.000  0.174  0.350
  0.000  1.000  0.000  0.000
 -0.174  0.000  0.985  0.180
  0.000  0.000  0.000  1.000
```

与题目预期一致：`0.35 0.00 0.18`、`0.00 0.09 0.00 1.00`，RPY 只有 pitch ≈ 10°。
`At time 0.0` 是因为静态变换在缓冲区里的时间戳恒为 0。

另外两种自查方式：

```bash
ros2 topic echo /tf_static --once        # 直接看这条 latch 的边
ros2 run tf2_tools view_frames           # 生成 frames.pdf，里面只有一个箭头
```

## 3. 第 2 题：动态广播 `world -> turtle1`

### 3.1 思路

乌龟一直在动，这条边必须每帧重发，用 `TransformBroadcaster` 发到 `/tf`（volatile，不锁存），
所以在 `/turtle1/pose` 的回调里发：

- 父坐标系 `world`（turtlesim 世界系，原点在画布左下角，x 向右、y 向上），子坐标系 `turtle1`；
- 平移 = `(msg->x, msg->y, 0)`：平面运动，z 恒为 0；
- 旋转只有绕 z 的 yaw = `msg->theta`，即 `q.setRPY(0, 0, msg->theta)`；
- **时间戳必须是 `this->now()`**：tf2 查询时按时间插值，用 0 或未来时间会让 RViz 报
  `extrapolation into the future`；
- 话题频率约 60 Hz，逐帧打印会刷屏，日志用 `RCLCPP_INFO_THROTTLE` 节流到 1 s 一条。

### 3.2 关键代码

```cpp
TurtleTfBroadcaster() : Node("dynamic_tf_broadcaster") {
  broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  sub_ = this->create_subscription<turtlesim::msg::Pose>(
      "/turtle1/pose", 10,
      std::bind(&TurtleTfBroadcaster::on_pose, this, std::placeholders::_1));
}

void on_pose(const turtlesim::msg::Pose::SharedPtr msg) {
  tf.header.stamp = this->now();
  tf.header.frame_id = "world";
  tf.child_frame_id = "turtle1";
  tf.transform.translation.x = msg->x;
  tf.transform.translation.y = msg->y;
  tf.transform.translation.z = 0.0;

  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, msg->theta);     // 只有 yaw
  ...
  broadcaster_->sendTransform(tf);
}
```

### 3.3 运行

```bash
ros2 run turtlesim turtlesim_node              # 终端 A：乌龟窗口
ros2 run turtlesim turtle_teleop_key           # 终端 B：方向键控制
ros2 run tf_homework dynamic_tf_broadcaster    # 终端 C：位姿转 TF
ros2 run tf2_ros tf2_echo world turtle1        # 终端 D：观察这条边
```

没有图形界面时（比如 WSL 里不开窗口），用同样格式往话题灌位姿，效果等价：

```bash
ros2 topic pub -r 5 /turtle1/pose turtlesim/msg/Pose \
  "{x: 3.0, y: 4.0, theta: 0.7854, linear_velocity: 0.0, angular_velocity: 0.0}"
```

### 3.4 实测输出

终端 C：

```
[INFO] [dynamic_tf_broadcaster]: translation: 3.00 4.00 0.00  yaw: 0.79 rad
```

终端 D：

```
At time 1796129909.833
- Translation: [3.000, 4.000, 0.000]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.383, 0.924]
- Rotation: in RPY (radian) [0.000, -0.000, 0.785]
- Rotation: in RPY (degree) [0.000, -0.000, 45.000]
```

平移跟着 `(x, y)` 走、姿态只有 yaw 变化，符合题目要求。RViz 里验证：
`rviz2` → Global Options → Fixed Frame 选 `world` → Add → TF，能看到两个坐标系跟着乌龟动。

## 4. 第 3 题：监听器，以及 source/target 怎么分

### 4.1 source 和 target

tf2 的接口是 `lookupTransform(target_frame, source_frame, time)`：返回的变换能把 **source**
坐标系里的数据变换到 **target** 坐标系，也就是 source 原点在 target 中的位姿。

题目要“从 base_link 到 laser 的平移和旋转”，即雷达相对车体的安装位姿，读作
“laser 在 base_link 下”：laser 是被描述的对象（**source**），base_link 是参考系（**target**）。

```cpp
auto tf = buffer_->lookupTransform("base_link", "laser", this->now());
```

命令行工具 `tf2_echo base_link laser` 的参数顺序同样是 (target, source)，两边结果一致。

写反成 `lookupTransform("laser", "base_link", …)` 拿到的是逆变换：平移变成约
**(-0.313, 0.000, -0.238)、俯仰 −10°**。数值看着“不对”，其实只是 source/target 弄反了，
这是本题最容易踩的坑。

### 4.2 关键代码

```cpp
TfListener() : Node("tf_listener") {
  // buffer 先建，再交给 listener
  buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
  timer_ = this->create_wall_timer(1s, std::bind(&TfListener::on_timer, this));
}

void on_timer() {
  try {
    // 目标帧、源帧、时间: 查当前时刻
    auto tf = buffer_->lookupTransform("base_link", "laser", this->now());
    auto t = tf.transform.translation;   // 平移
    auto r = tf.transform.rotation;      // 四元数
    RCLCPP_INFO(this->get_logger(), "translation: %.2f %.2f %.2f", t.x, t.y, t.z);
    RCLCPP_INFO(this->get_logger(), "rotation:    %.2f %.2f %.2f %.2f", r.x, r.y, r.z, r.w);
    // 再换成角度，和题目里的 10° 对照
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
  } catch (const tf2::TransformException & ex) {
    // 边还没发出来时走这里，不是崩溃
    RCLCPP_WARN(this->get_logger(), "%s", ex.what());
  }
}
```

### 4.3 运行与实测输出

```bash
ros2 run tf_homework static_tf_broadcaster     # 终端 A（先起第 1 题的节点）
ros2 run tf_homework tf_listener               # 终端 B
```

终端 B 每秒一组：

```
[INFO] [tf_listener]: translation: 0.35 0.00 0.18
[INFO] [tf_listener]: rotation:    0.00 0.09 0.00 1.00
[INFO] [tf_listener]: rpy(deg):    0.0 10.0 0.0
```

数值稳定不变，因为静态边只有一条；第三行是四元数换算出的欧拉角，正好是 10° 俯角。
若先起监听器再起广播节点，头几次会提示 `... does not exist` 一类警告，广播节点起来后自动恢复正常。

## 5. 一键启动（launch）

`src/tf_homework/launch/tf_homework.launch.py`，四个参数：

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `with_static` | `true` | 第 1 题静态广播 + 第 3 题监听器（监听器延迟 2 s 起，避开前几次查询失败） |
| `with_turtle` | `false` | 第 2 题：`turtlesim_node` + 动态广播 |
| `use_rviz` | `false` | 同时打开 RViz |
| `rviz_frame` | `world` | RViz 的 Fixed Frame（看乌龟用 `world`，只看雷达用 `base_link`） |

```bash
# 第 1 + 3 题
ros2 launch tf_homework tf_homework.launch.py

# 第 2 题（带上 turtlesim），另开终端按方向键：
ros2 launch tf_homework tf_homework.launch.py with_turtle:=true
ros2 run turtlesim turtle_teleop_key

# 只要乌龟那条边 + RViz
ros2 launch tf_homework tf_homework.launch.py with_static:=false with_turtle:=true use_rviz:=true

# 看参数说明
ros2 launch tf_homework tf_homework.launch.py --show-args
```

实测（`with_turtle:=true`，去掉时间戳和 pid 后的关键行）：

```
[INFO] [static_tf_broadcaster-1]: process started with pid [98083]
[INFO] [turtlesim_node-2]: process started with pid [98085]
[INFO] [dynamic_tf_broadcaster-3]: process started with pid [98087]
[static_tf_broadcaster-1] [INFO] [static_tf_broadcaster]: translation: 0.35 0.00 0.18
[static_tf_broadcaster-1] [INFO] [static_tf_broadcaster]: rotation:    0.00 0.09 0.00 1.00
[turtlesim_node-2] [INFO] [turtlesim]: Spawning turtle [turtle1] at x=[5.544445], y=[5.544445], theta=[0.000000]
[dynamic_tf_broadcaster-3] [INFO] [dynamic_tf_broadcaster]: translation: 5.54 5.54 0.00  yaw: 0.00 rad
[INFO] [tf_listener-4]: process started with pid [98132]
[tf_listener-4] [INFO] [tf_listener]: translation: 0.35 0.00 0.18
```

可以看到 `tf_listener` 是 2 s 后才起的（编号 -4），前几次查询不会报 frame 不存在。

两条边分属两棵独立的树（`base_link -> laser` 和 `world -> turtle1`），launch 同时起它们时
TF 里就是两个互不相连的根，这是正常的 —— 三题本来就是独立的场景。

`turtle_teleop_key` 要读键盘，故意没放进 launch，用的时候另开终端跑。

## 6. 编译

```bash
cd ~/tf_homework              # 工作空间根目录，功能包在 src/tf_homework
colcon build --packages-select tf_homework
source install/setup.bash
```

产物：`install/tf_homework/lib/tf_homework/` 下三个可执行文件，launch 文件在
`install/tf_homework/share/tf_homework/launch/`。

依赖都在 `package.xml` 里：编译期 `rclcpp`、`tf2`、`tf2_ros`、`geometry_msgs`、`turtlesim`
（第 2 题要包含 `turtlesim/msg/pose.hpp`）；运行期 `launch`、`launch_ros`、`rviz2`。
`CMakeLists.txt` 里除了 `ament_target_dependencies` 要带 `turtlesim`，还要
`install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})`，否则 `ros2 launch` 找不到文件。

## 7. 实测数值汇总

| 检查项 | 题目预期 | 实测 |
| --- | --- | --- |
| `base_link -> laser` 平移 | `0.35 0.00 0.18` | `0.35 0.00 0.18`（`tf2_echo`：`[0.350, 0.000, 0.180]`） |
| 同上，旋转四元数 | `0.00 0.09 0.00 1.00` | `0.00 0.09 0.00 1.00` |
| 同上，RPY | pitch 10° | `0.0 10.0 0.0` 度（`tf2_echo`：`9.998°`） |
| `world -> turtle1` @ pose (3, 4, 45°) | `(3, 4, 0)`、yaw 45° | `3.00 4.00 0.00`、`45.000°` |
| `tf_listener` 输出 | 每秒一组平移 + 旋转 | `translation: 0.35 0.00 0.18` / `rotation: 0.00 0.09 0.00 1.00` |
| `ros2 launch` 拉起节点 | 4 个（静态、监听、turtlesim、动态） | 全部 `process started`，日志正常 |

## 8. 常见问题

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| `Invalid frame ID "base_link" ... frame does not exist` / LookupException | 广播节点没起来，或 frame 名拼错 | 先起 `static_tf_broadcaster`；`base_link`、`laser`、`world`、`turtle1` 区分大小写 |
| `extrapolation into the future` | 动态边 stamp 用了 0 或未来时间 | 用 `this->now()`；RViz 的 TF 缓存时间给足 |
| `/tf_static` 上没有数据 | 静态广播器写成局部变量被析构，或 `sendTransform` 后节点退出 | 广播器做成成员变量，`main` 里保持 `spin` |
| RViz 里乌龟坐标系不动 | Fixed Frame 不是 `world`，或没 Add TF display | 改 Fixed Frame 为 `world`，Add → TF |
| `ros2 launch` 报 `file 'tf_homework.launch.py' was not found` | `CMakeLists.txt` 没装 `launch` 目录 | 加 `install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})` 后重新 `colcon build` |
| 编译报找不到 `turtlesim/msg/pose.hpp` | `package.xml` 缺 `turtlesim`，或 `ament_target_dependencies` 漏了 | 两处都加上 `turtlesim` |
