import logging
import os
from pathlib import Path

import launch.logging
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    ExecuteProcess,
    SetEnvironmentVariable,
    TimerAction,
)
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from ros_gz_sim.actions import GzServer


def generate_launch_description():
    # =========================================================================
    # 1. 取得套件路徑與設定檔路徑
    # =========================================================================
    pkg_name = "physical_simulation"
    pkg_dir = Path(get_package_share_directory(pkg_name))
    config_path = pkg_dir / "launch" / "Config.yaml"

    with open(config_path, "r") as f:
        config = yaml.safe_load(f)
    UAV_count = config["UAV"]["UAV_count"]
    use_sim_time = config["System"]["use_sim_time"]

    # PX4-Autopilot 編譯檔與 Gazebo 模型路徑
    px4_dir = Path.home() / "PX4-Autopilot"
    ros2_dir = Path.home() / "ros2_ws"
    px4_bin = px4_dir / "build" / "px4_sitl_default" / "bin" / "px4"
    gz_models_dir = px4_dir / "Tools" / "simulation" / "gz" / "models"
    gz_custom_dir = ros2_dir / "src" / "Gazebo_configuration"
    gz_server_config = px4_dir / "Tools" / "simulation" / "gz" / "server.config"
    world_file = gz_custom_dir / "default_simplify.sdf"

    # 自訂目錄放前面，優先解析自訂模型與世界檔
    custom_resource_path = f"{gz_custom_dir}:{gz_models_dir}"

    launch_actions = []

    # =========================================================================
    # 2. 設定 Gazebo 資源環境變數
    # =========================================================================
    set_gz_models = AppendEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH", value=custom_resource_path
    )
    launch_actions.append(set_gz_models)

    set_gz_config = SetEnvironmentVariable(
        name="GZ_SIM_SERVER_CONFIG_PATH",
        value=str(gz_server_config),
    )
    launch_actions.append(set_gz_config)

    set_gz_plugins = AppendEnvironmentVariable(
        name="GZ_SIM_SYSTEM_PLUGIN_PATH",
        value=str(ros2_dir / "install" / pkg_name / "lib"),
    )
    launch_actions.append(set_gz_plugins)

    # =========================================================================
    # 3. 啟動 Gazebo Harmonic 使用 GzServer 模式
    # =========================================================================
    gz_server = GzServer(
        world_sdf_file=str(world_file),
        use_composition=False,
        verbosity_level=3,
    )
    launch_actions.append(gz_server)

    bridge_args = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]
    for i in range(UAV_count):
        uid = i + 1
        bridge_args.append(
            f"/model/H380_{uid}/battery/linear_battery/state"
            "@sensor_msgs/msg/BatteryState[gz.msgs.BatteryState"
        )
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gz_clock_bridge",
        arguments=bridge_args,
        output="screen",
    )
    launch_actions.append(clock_bridge)

    # =========================================================================
    # 4. 啟動 Micro-XRCE-DDS Agent
    # =========================================================================
    xrce_agent_process = ExecuteProcess(
        cmd=["MicroXRCEAgent", "udp4", "-p", "8888", "-v", "3"],
        name="micro_xrce_agent",
        output="screen",
    )
    launch_actions.append(xrce_agent_process)

    # =========================================================================
    # 5. 動態啟動多個 PX4 SITL Process 與對應的 ComposableNode
    # =========================================================================
    composable_nodes = []

    main_control_node = ComposableNode(
        package=pkg_name,
        plugin="MainControl",
        name="main_control",
        parameters=[{"UAV_count": UAV_count}, {"use_sim_time": use_sim_time}],
        extra_arguments=[{"use_intra_process_comms": True}],
    )
    composable_nodes.append(main_control_node)

    spacing_m = 10.0

    for i in range(UAV_count):
        px4_instance_id = i + 1
        spawn_x = 0.0
        spawn_y = i * spacing_m

        # 為每台 PX4 建立獨立工作目錄，隔離 parameters.bson 與 dataman
        instance_dir = (
            px4_dir / "build" / "px4_sitl_default" / f"instance_{px4_instance_id}"
        )
        instance_dir.mkdir(parents=True, exist_ok=True)

        # 5.2 啟動 PX4 SITL 獨立 Process
        px4_env = os.environ.copy()

        # 確保 PX4 子行程也能找到自訂的 Gazebo 模型
        existing_gz_path = px4_env.get("GZ_SIM_RESOURCE_PATH", "")
        px4_env["GZ_SIM_RESOURCE_PATH"] = (
            f"{custom_resource_path}:{existing_gz_path}"
            if existing_gz_path
            else custom_resource_path
        )
        px4_env["PX4_GZ_MODELS"] = str(gz_custom_dir)

        # 切換成自訂 H380 Airframe 與模型
        px4_env["PX4_SYS_AUTOSTART"] = "4099"
        px4_env["PX4_SIM_MODEL"] = "gz_H380"
        px4_env["PX4_GZ_STANDALONE"] = "1"
        px4_env["PX4_GZ_NO_FOLLOW"] = "1"
        px4_env["PX4_GZ_WORLD"] = "default_simplify"
        px4_env["PX4_GZ_MODEL_POSE"] = f"{spawn_x},{spawn_y},0.0,0.0,0.0,0.0"
        px4_env["PX4_UXRCE_DDS_NS"] = f"px4_{px4_instance_id}"

        # 模擬環境用安全檢查略過（若已寫入 H380_airframe 也可一併刪除）
        px4_env["PX4_PARAM_COM_RCL_EXCEPT"] = "4"
        px4_env["PX4_PARAM_NAV_DLL_ACT"] = "0"
        px4_env["PX4_PARAM_CBRK_SUPPLY_CHK"] = "894281"
        px4_env["PX4_PARAM_SDLOG_BACKEND"] = "0"

        px4_sitl_process = ExecuteProcess(
            cmd=[
                str(px4_bin),
                "-i",
                str(px4_instance_id),
                "-d",
                str(px4_dir / "build" / "px4_sitl_default" / "etc"),
                "-w",
                str(instance_dir),
            ],
            cwd=str(instance_dir),
            env=px4_env,
            name=f"px4_sitl_{px4_instance_id}",
            output="screen",
        )

        launch_actions.append(px4_sitl_process)

        # 5.3 建立對應的 UAVNode
        uav_node = ComposableNode(
            package=pkg_name,
            plugin="UAVNode",
            name=f"uav_{px4_instance_id}",
            namespace=f"/px4_{px4_instance_id}",
            parameters=[{"UAV_id": px4_instance_id}, {"use_sim_time": use_sim_time}],
            extra_arguments=[{"use_intra_process_comms": True}],
        )
        composable_nodes.append(uav_node)

    # =========================================================================
    # 6. 建立 Multi-threaded Component Container
    # =========================================================================
    container = ComposableNodeContainer(
        name="swarm_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        composable_node_descriptions=composable_nodes,
        parameters=[{"use_sim_time": use_sim_time}],
        ros_arguments=[
            "--disable-external-lib-logs",
            "--disable-rosout-logs",
        ],
        output="screen",
    )

    launch.logging.launch_config.level = logging.INFO

    delayed_container = TimerAction(period=5.0, actions=[container])
    launch_actions.append(delayed_container)

    return LaunchDescription(launch_actions)
