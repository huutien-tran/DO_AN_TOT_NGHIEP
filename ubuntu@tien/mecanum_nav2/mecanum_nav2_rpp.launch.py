from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def _lifecycle_step(node_name: str, expected_state: str, transition: str) -> list[str]:
    script = (
        f"until ros2 lifecycle get /{node_name} 2>/dev/null | grep -q '{expected_state}'; do sleep 0.5; done; "
        f"ros2 lifecycle set /{node_name} {transition}"
    )
    return ["bash", "-lc", script]


def generate_launch_description():
    map_yaml = "/home/ubuntu/maps/phong_ngu1.yaml"
    amcl_params = "/home/ubuntu/mecanum_nav2/map_amcl_params.yaml"
    rpp_params = "/home/ubuntu/mecanum_nav2/rpp_params.yaml"
    planner_params = "/home/ubuntu/mecanum_nav2/nav2_planner_params.yaml"
    default_bt_xml = "/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml"

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[{"use_sim_time": False, "yaml_filename": map_yaml}],
    )
    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[amcl_params],
    )
    planner_server = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[planner_params],
    )
    controller_server = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=[rpp_params],
    )
    bt_navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",
        parameters=[rpp_params, {"default_nav_to_pose_bt_xml": default_bt_xml}],
    )

    nodes = [
        ("map_server", 2.0),
        ("amcl", 3.0),
        ("planner_server", 4.0),
        ("controller_server", 5.0),
        ("bt_navigator", 6.0),
    ]
    steps = []
    for name, t in nodes:
        steps.append(TimerAction(period=t, actions=[ExecuteProcess(cmd=_lifecycle_step(name, "unconfigured", "configure"), output="screen")]))
        steps.append(TimerAction(period=t + 0.5, actions=[ExecuteProcess(cmd=_lifecycle_step(name, "inactive", "activate"), output="screen")]))

    return LaunchDescription([map_server, amcl, planner_server, controller_server, bt_navigator, *steps])
