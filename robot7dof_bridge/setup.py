from glob import glob

from setuptools import setup

package_name = "robot7dof_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/config/scenes", glob("config/scenes/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="huydq",
    description="Cầu nối MoveIt2 <-> STM32 qua UART",
    license="MIT",
    entry_points={
        "console_scripts": [
            "bridge = robot7dof_bridge.bridge_node:main",
            "pc_tool = robot7dof_bridge.pc_tool:main",
            "move_pose = robot7dof_bridge.move_pose:main",
            "scene = robot7dof_bridge.scene:main",
            "pick_place = robot7dof_bridge.pick_place:main",
            "pick_loop = robot7dof_bridge.pick_loop:main",
            "results_table = robot7dof_bridge.results_table:main",
            "ik_bench = robot7dof_bridge.ik_bench:main",
            "measure_tau = robot7dof_bridge.measure_tau:main",
            "track_report = robot7dof_bridge.track_log:main",
            "pause_test = robot7dof_bridge.pause_test:main",
            "repeat_test = robot7dof_bridge.repeat_test:main",
            "stop_test = robot7dof_bridge.stop_test:main",
            "stop_online = robot7dof_bridge.stop_online:main",
            "vision_scene_sync = robot7dof_bridge.vision_scene_sync:main",
            "hmi_monitor = robot7dof_bridge.hmi_monitor:main",
            "hmi_gateway = robot7dof_bridge.hmi_gateway:main",
            "unity_endpoint = robot7dof_bridge.unity_endpoint:main",
            "twin_recorder = robot7dof_bridge.twin_recorder:main",
            "twin_report = robot7dof_bridge.twin_report:main",
            "dyn_obstacle_sim = robot7dof_bridge.dyn_obstacle_sim:main",
        ],
    },
)
