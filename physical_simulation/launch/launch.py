import logging
import os
import re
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
    # 1. 取得套件路徑與讀取 Config.yaml
    # =========================================================================
    pkg_name = "physical_simulation"
    pkg_dir = Path(get_package_share_directory(pkg_name))
    config_path = pkg_dir / "launch" / "Config.yaml"

    with open(config_path, "r") as f:
        config = yaml.safe_load(f)

    UAV_count = int(config["UAV"]["UAV_count"])
    use_sim_time = bool(config["System"]["use_sim_time"])
    flight_control = str(config["System"].get("flight_control", "PX4")).strip()
    fc_lower = flight_control.lower()

    if fc_lower == "ardupilot":
        is_ardupilot = True
        fc_param_value = "ardupilot"
    elif fc_lower == "px4":
        is_ardupilot = False
        fc_param_value = "px4"
    else:
        raise ValueError(
            f"Config.yaml 中的 System.flight_control='{flight_control}' 無效，"
            "請設定為 'PX4' 或 'Ardupilot'。"
        )
    # =========================================================================
    # 2. 路徑設定
    # =========================================================================

    # 共用路徑
    ros2_dir = Path.home() / "ros2_ws"
    gz_custom_dir = ros2_dir / "src" / "Gazebo_configuration"
    world_file = gz_custom_dir / "worlds" / "default_simplify.sdf"
    world_name = "default_simplify"

    # px4專屬路徑設定
    px4_dir = Path.home() / "PX4-Autopilot"
    px4_bin = px4_dir / "build" / "px4_sitl_default" / "bin" / "px4"
    px4_models_dir = gz_custom_dir / "PX4_models"
    px4_server_config = px4_dir / "Tools" / "simulation" / "gz" / "server.config"

    # ArduPilot 專用路徑與 Docker 映像設定
    ap_models_dir = gz_custom_dir / "ardupilot_models"
    ap_model_sdf = ap_models_dir / "H380_ardupilot" / "model.sdf"
    ap_dir = Path.home() / "ardupilot_docker"
    ap_src_dir = ap_dir / "ardupilot"
    ap_gz_plugin_dir = ap_dir / "ardupilot_gazebo" / "build"
    ap_parm_file = ap_dir / "params" / "dds_udp.parm"
    ap_docker_image = "ardupilot-copter:4.7.3"
    ap_agent_image = "microros/micro-ros-agent:jazzy"
    ap_sitl_bin_in_container = "/ardupilot/build/sitl/bin/arducopter"

    # 自訂目錄放最前面，優先解析自訂模型與世界檔
    resource_paths = [str(gz_custom_dir), str(px4_models_dir)]
    if ap_models_dir.exists():
        resource_paths.insert(0, str(ap_models_dir))
    custom_resource_path = ":".join(resource_paths)

    plugin_paths = [str(ros2_dir / "install" / pkg_name / "lib")]
    if is_ardupilot:
        plugin_paths.append(str(ap_gz_plugin_dir))
    custom_plugin_path = ":".join(plugin_paths)

    launch_actions = []

    # =========================================================================
    # 3. 設定 Gazebo 資源與外掛環境變數（PX4 / ArduPilot 共用）
    # =========================================================================
    launch_actions.append(
        AppendEnvironmentVariable(
            name="GZ_SIM_RESOURCE_PATH", value=custom_resource_path
        )
    )
    launch_actions.append(
        SetEnvironmentVariable(
            name="GZ_SIM_SERVER_CONFIG_PATH", value=str(px4_server_config)
        )
    )
    launch_actions.append(
        AppendEnvironmentVariable(
            name="GZ_SIM_SYSTEM_PLUGIN_PATH", value=custom_plugin_path
        )
    )

    # =========================================================================
    # 4. 啟動 Gazebo Harmonic (GzServer) 與 ros_gz_bridge（雙飛控共用）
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
    # 5. 建立 ComposableNode 清單（MainControl 雙飛控共用）
    # =========================================================================
    composable_nodes = [
        ComposableNode(
            package=pkg_name,
            plugin="MainControl",
            name="main_control",
            parameters=[{"UAV_count": UAV_count}, {"use_sim_time": use_sim_time}],
            extra_arguments=[{"use_intra_process_comms": True}],
        )
    ]

    spacing_m = 10.0

    # =========================================================================
    # 6A. PX4 啟動分支（完整保留原本邏輯）
    # =========================================================================
    if not is_ardupilot:
        xrce_agent_process = ExecuteProcess(
            cmd=["MicroXRCEAgent", "udp4", "-p", "8888", "-v", "3"],
            name="micro_xrce_agent",
            output="screen",
        )
        launch_actions.append(xrce_agent_process)

        for i in range(UAV_count):
            px4_instance_id = i + 1
            spawn_x = 0.0
            spawn_y = i * spacing_m

            instance_dir = (
                px4_dir / "build" / "px4_sitl_default" / f"instance_{px4_instance_id}"
            )
            instance_dir.mkdir(parents=True, exist_ok=True)

            px4_env = os.environ.copy()
            existing_gz_path = px4_env.get("GZ_SIM_RESOURCE_PATH", "")
            px4_env["GZ_SIM_RESOURCE_PATH"] = (
                f"{custom_resource_path}:{existing_gz_path}"
                if existing_gz_path
                else custom_resource_path
            )
            px4_env["PX4_GZ_MODELS"] = str(px4_models_dir)

            px4_env["PX4_SYS_AUTOSTART"] = "4099"
            px4_env["PX4_SIM_MODEL"] = "gz_H380"
            px4_env["PX4_GZ_STANDALONE"] = "1"
            px4_env["PX4_GZ_NO_FOLLOW"] = "1"
            px4_env["PX4_GZ_WORLD"] = world_name
            px4_env["PX4_GZ_MODEL_POSE"] = f"{spawn_x},{spawn_y},0.0,0.0,0.0,0.0"
            px4_env["PX4_UXRCE_DDS_NS"] = f"px4_{px4_instance_id}"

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

            uav_node = ComposableNode(
                package=pkg_name,
                plugin="UAVNode",
                name=f"uav_{px4_instance_id}",
                namespace=f"/px4_{px4_instance_id}",
                parameters=[
                    {"UAV_id": px4_instance_id},
                    {"use_sim_time": use_sim_time},
                    {"flight_controller": fc_param_value},
                ],
                extra_arguments=[{"use_intra_process_comms": True}],
            )
            composable_nodes.append(uav_node)

    # =========================================================================
    # 6B. ArduPilot 啟動分支（Docker Compose: SITL + micro-ROS Agent + 動態 Spawn）
    # =========================================================================
    else:
        if not ap_model_sdf.exists():
            raise FileNotFoundError(
                f"找不到 ArduPilot 模型檔: {ap_model_sdf}\n"
                "請建立含 ArduPilotPlugin 的 H380_ardupilot/model.sdf，或更新 ap_model_sdf 路徑。"
            )

        raw_ap_sdf = ap_model_sdf.read_text(encoding="utf-8")
        ap_runtime_dir = Path("/tmp/ardupilot_sitl_runtime")
        ap_runtime_dir.mkdir(parents=True, exist_ok=True)

        compose_services = {}
        ap_spawn_actions = []

        # 6B.1 所有實例共用 2019 埠，靠 SYSID_THISMAV 區分 client_key 與 /ap_{uid}
        compose_services = {
            "micro_ros_agent": {
                "image": ap_agent_image,
                "container_name": "ap_micro_ros_agent",
                "network_mode": "host",
                "init": True,
                "command": ["udp4", "-p", "2019", "-v", "3"],
            }
        }

        for i in range(UAV_count):
            uid = i + 1
            spawn_x = 0.0
            spawn_y = i * spacing_m
            fdm_port_in = 9002 + 10 * i
            fdm_port_out = 9003 + 10 * i

            # 6B.2 產生各機專屬覆寫參數檔（區隔 SYSID 與 DDS UDP Port）
            instance_parm = ap_runtime_dir / f"uav_{uid}.parm"
            instance_parm.write_text(
                f"SYSID_THISMAV {uid}\nDDS_ENABLE 1\nDDS_UDP_PORT 2019\n",
                encoding="utf-8",
            )

            # 6B.3：掛載主機 arducopter、獨立 /tmp 工作目錄、移除 -S 並加上 --serial0 tcp:0
            base_parm = "/ardupilot/Tools/autotest/default_params/copter.parm"
            volumes = [
                f"{ap_src_dir}:/ardupilot:ro",
                f"{instance_parm}:/tmp/uav_{uid}.parm:ro",
            ]
            if ap_parm_file.exists():
                volumes.append(f"{ap_parm_file}:/tmp/dds_udp.parm:ro")
                defaults_arg = f"{base_parm},/tmp/dds_udp.parm,/tmp/uav_{uid}.parm"
            else:
                defaults_arg = f"{base_parm},/tmp/uav_{uid}.parm"

            compose_services[f"ardupilot_sitl_{uid}"] = {
                "image": ap_docker_image,
                "container_name": f"ardupilot_sitl_{uid}",
                "network_mode": "host",
                "init": True,
                "working_dir": "/tmp",
                "depends_on": ["micro_ros_agent"],
                "volumes": volumes,
                "command": [
                    ap_sitl_bin_in_container,
                    "--model",
                    "JSON",
                    "--speedup",
                    "1",
                    "--slave",
                    "0",
                    "--instance",
                    str(i),
                    "--serial0",
                    "tcp:0",
                    "--defaults",
                    defaults_arg,
                ],
            }

            # 6B.4 動態替換 SDF 內的 FDM UDP Port 並命名為 H380_{uid}（對齊電池 bridge）
            instance_sdf = re.sub(
                r"<fdm_port_in>\s*\d+\s*</fdm_port_in>",
                f"<fdm_port_in>{fdm_port_in}</fdm_port_in>",
                raw_ap_sdf,
            )
            instance_sdf = re.sub(
                r"<fdm_port_out>\s*\d+\s*</fdm_port_out>",
                f"<fdm_port_out>{fdm_port_out}</fdm_port_out>",
                instance_sdf,
            )

            spawn_node = Node(
                package="ros_gz_sim",
                executable="create",
                name=f"spawn_h380_ap_{uid}",
                arguments=[
                    "-world",
                    world_name,
                    "-name",
                    f"H380_{uid}",
                    "-string",
                    instance_sdf,
                    "-x",
                    str(spawn_x),
                    "-y",
                    str(spawn_y),
                    "-z",
                    "0.2",
                ],
                output="screen",
            )
            ap_spawn_actions.append(spawn_node)

            # 6B.5 建立對應的 UAVNode
            uav_node = ComposableNode(
                package=pkg_name,
                plugin="UAVNode",
                name=f"uav_{uid}",
                namespace=f"/uav_{uid}",
                parameters=[
                    {"UAV_id": uid},
                    {"use_sim_time": use_sim_time},
                    {"flight_controller": fc_param_value},
                ],
                extra_arguments=[{"use_intra_process_comms": True}],
                remappings=[
                    ("/ap_1/pose/filtered", "/ap/pose/filtered"),
                    ("/ap_1/twist/filtered", "/ap/twist/filtered"),
                    ("/ap_1/cmd_vel", "/ap/cmd_vel"),
                    ("/ap_1/prearm_check", "/ap/prearm_check"),
                    ("/ap_1/mode_switch", "/ap/mode_switch"),
                    ("/ap_1/arm_motors", "/ap/arm_motors"),
                    ("/ap_1/experimental/takeoff", "/ap/experimental/takeoff"),
                ],
            )
            composable_nodes.append(uav_node)

        # 6B.6 寫出動態產生的 docker-compose.yml（依 UAV_count 產生對應數量服務）
        compose_file = ap_runtime_dir / "docker-compose.yml"
        compose_file.write_text(
            yaml.safe_dump({"services": compose_services}, sort_keys=False),
            encoding="utf-8",
        )

        # 6B.7 統一由 docker compose 啟動所有 micro-ros-agent 與 SITL 容器
        docker_compose_proc = ExecuteProcess(
            cmd=[
                "docker",
                "compose",
                "-p",
                "ardupilot_swarm",
                "-f",
                str(compose_file),
                "up",
                "--remove-orphans",
                "--force-recreate",
            ],
            name="ardupilot_docker_compose",
            output="screen",
        )

        # 等 GzServer 啟動 2 秒後再 spawn 模型並啟動 docker compose
        launch_actions.append(
            TimerAction(
                period=2.0,
                actions=[*ap_spawn_actions, docker_compose_proc],
            )
        )

    # =========================================================================
    # 7. 建立 Multi-threaded Component Container（雙飛控共用）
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
