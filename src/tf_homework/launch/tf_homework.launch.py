# TF 树作业一键启动
#
# 常用：
#   ros2 launch tf_homework tf_homework.launch.py                        # 第 1 题 + 第 3 题
#   ros2 launch tf_homework tf_homework.launch.py with_turtle:=true      # 再带上第 2 题
#   ros2 launch tf_homework tf_homework.launch.py with_static:=false with_turtle:=true use_rviz:=true
#
# 注意：第 2 题的方向键控制 turtle_teleop_key 需要自己的终端接键盘，不能在这里起，
#       另开一个终端执行 ros2 run turtlesim turtle_teleop_key
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    with_static = LaunchConfiguration("with_static")
    with_turtle = LaunchConfiguration("with_turtle")
    use_rviz = LaunchConfiguration("use_rviz")
    rviz_frame = LaunchConfiguration("rviz_frame")

    return LaunchDescription([
        DeclareLaunchArgument(
            "with_static", default_value="true",
            description="第 1 题静态广播，以及第 3 题监听器"),
        DeclareLaunchArgument(
            "with_turtle", default_value="false",
            description="第 2 题 turtlesim 和动态广播"),
        DeclareLaunchArgument(
            "use_rviz", default_value="false",
            description="是否同时打开 RViz"),
        DeclareLaunchArgument(
            "rviz_frame", default_value="world",
            description="RViz 的 Fixed Frame：看乌龟用 world，只看雷达到车体用 base_link"),

        # 第 1 题：静态边 base_link -> laser（发一次到 /tf_static）
        Node(
            package="tf_homework",
            executable="static_tf_broadcaster",
            name="static_tf_broadcaster",
            output="screen",
            condition=IfCondition(with_static),
        ),

        # 第 3 题：监听器。晚 2 s 起，等静态边先发出来，省掉前几次查询失败的警告
        TimerAction(period=2.0, actions=[
            Node(
                package="tf_homework",
                executable="tf_listener",
                name="tf_listener",
                output="screen",
                condition=IfCondition(with_static),
            ),
        ]),

        # 第 2 题：turtlesim 与动态边 world -> turtle1
        Node(
            package="turtlesim",
            executable="turtlesim_node",
            name="turtlesim",
            output="screen",
            condition=IfCondition(with_turtle),
        ),
        Node(
            package="tf_homework",
            executable="dynamic_tf_broadcaster",
            name="dynamic_tf_broadcaster",
            output="screen",
            condition=IfCondition(with_turtle),
        ),

        # 可选：RViz，Fixed Frame 由 rviz_frame 决定
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-f", rviz_frame],
            output="screen",
            condition=IfCondition(use_rviz),
        ),
    ])
