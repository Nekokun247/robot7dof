from glob import glob
from setuptools import setup

package_name = "robot7dof_gazebo"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/urdf", glob("urdf/*")),
        ("share/" + package_name + "/worlds", glob("worlds/*")),
        ("share/" + package_name + "/config", glob("config/*")),
        ("share/" + package_name + "/meshes", glob("meshes/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="huydq",
    maintainer_email="huydq@example.com",
    description="Mô phỏng Gazebo cho robot 7 bậc",
    license="MIT",
    entry_points={"console_scripts": [
        "gz_scene = robot7dof_gazebo.gz_scene:main",
        "scene_sync = robot7dof_gazebo.scene_sync:main",
        "stop_shim = robot7dof_gazebo.stop_shim:main",
        "depth_mm = robot7dof_gazebo.depth_mm:main",
        "grasp_assist = robot7dof_gazebo.grasp_assist:main",
    ]},
)
