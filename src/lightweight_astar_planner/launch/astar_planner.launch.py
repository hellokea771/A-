from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    map_yaml_arg = DeclareLaunchArgument(
        "map_yaml",
        default_value="/home/li/A*/map.yaml",
        description="Path to map.yaml",
    )

    inflation_radius_arg = DeclareLaunchArgument(
        "inflation_radius",
        default_value="0.30",
        description="Obstacle inflation radius in meters",
    )

    robot_radius_arg = DeclareLaunchArgument(
        "robot_radius",
        default_value="0.20",
        description="Robot radius in meters; costmap uses max(robot_radius, inflation_radius)",
    )

    allow_diagonal_arg = DeclareLaunchArgument(
        "allow_diagonal",
        default_value="true",
        description="Whether A* can move diagonally",
    )

    allow_unknown_arg = DeclareLaunchArgument(
        "allow_unknown",
        default_value="false",
        description="Whether A* can pass through unknown cells",
    )

    cost_weight_arg = DeclareLaunchArgument(
        "cost_weight",
        default_value="2.0",
        description="Weight of costmap value in A* search",
    )

    publish_period_arg = DeclareLaunchArgument(
        "publish_period",
        default_value="1.0",
        description="Map publish period in seconds",
    )

    planner = Node(
        package="lightweight_astar_planner",
        executable="astar_planner_node",
        name="lightweight_astar_planner",
        output="screen",
        parameters=[
            {
                "map_yaml": LaunchConfiguration("map_yaml"),
                "inflation_radius": ParameterValue(LaunchConfiguration("inflation_radius"), value_type=float),
                "robot_radius": ParameterValue(LaunchConfiguration("robot_radius"), value_type=float),
                "allow_diagonal": ParameterValue(LaunchConfiguration("allow_diagonal"), value_type=bool),
                "allow_unknown": ParameterValue(LaunchConfiguration("allow_unknown"), value_type=bool),
                "cost_weight": ParameterValue(LaunchConfiguration("cost_weight"), value_type=float),
                "publish_period": ParameterValue(LaunchConfiguration("publish_period"), value_type=float),
            }
        ],
    )

    rviz_config = PathJoinSubstitution([
        FindPackageShare("lightweight_astar_planner"),
        "rviz",
        "astar_planner.rviz",
    ])

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
    )

    return LaunchDescription([
        map_yaml_arg,
        inflation_radius_arg,
        robot_radius_arg,
        allow_diagonal_arg,
        allow_unknown_arg,
        cost_weight_arg,
        publish_period_arg,
        planner,
        rviz,
    ])
