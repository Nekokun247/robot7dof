from glob import glob

from setuptools import Extension, find_packages, setup

package_name = "robot7dof_vision"

setup(
    name=package_name,
    version="0.4.15",
    ext_modules=[Extension("robot7dof_vision._spatial", ["robot7dof_vision/_spatial.cpp"],
                           extra_compile_args=["-O3", "-std=c++17"], optional=True),
                 Extension("robot7dof_vision._fit", ["robot7dof_vision/_fit.cpp"],
                           extra_compile_args=["-O3", "-std=c++17", "-ffp-contract=off"], optional=True),
                 Extension("robot7dof_vision._projection", ["robot7dof_vision/_projection.cpp"],
                           extra_compile_args=["-O3", "-std=c++17", "-ffp-contract=off"], optional=True)],
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml") + ["config/cyclone_vision_rx.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="huydq",
    description="Depth camera: kiểm tra ảnh, hiệu chuẩn camera -> world bằng ArUco",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "make_board = robot7dof_vision.make_board:main",
            "check_depth = robot7dof_vision.check_depth:main",
            "camera_calib = robot7dof_vision.camera_calib:main",
            "verify_calib = robot7dof_vision.verify_calib:main",
            "shift_calib = robot7dof_vision.shift_calib:main",
            "depth_filter = robot7dof_vision.depth_filter:main",
            "depth_pipeline = robot7dof_vision.depth_pipeline:main",
            "color_enhance = robot7dof_vision.color_enhance:main",
            "image_quality = robot7dof_vision.image_quality:main",
            "pick_roi = robot7dof_vision.pick_roi:main",
            "camera_view = robot7dof_vision.camera_view:main",
            "derive_intrinsics = robot7dof_vision.derive_intrinsics:main",
            "depth_flatfield = robot7dof_vision.depth_flatfield:main",
            "capture_background = robot7dof_vision.capture_background:main",
            "pick_workspace = robot7dof_vision.capture_background:main_pick_workspace",
            "obstacle_detector = robot7dof_vision.obstacle_detector:main",
            "capture_dataset = robot7dof_vision.capture_dataset:main",
            "prelabel = robot7dof_vision.dataset_tools:main_prelabel",
            "check_labels = robot7dof_vision.dataset_tools:main_check",
            "split_dataset = robot7dof_vision.dataset_tools:main_split",
            "yolo_detector = robot7dof_vision.yolo_detector:main",
            "vision_engine = robot7dof_vision.vision_engine:main",
            "camera_rate = robot7dof_vision.camera_rate:main",
            "vision_benchmark = robot7dof_vision.vision_benchmark:main",
            "vision_driver_report = robot7dof_vision.driver_trace:main",
        ],
    },
)
