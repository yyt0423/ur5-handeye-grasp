from glob import glob

from setuptools import setup

package_name = "ur5_vision_grasp"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml") + glob("config/*.srdf")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="you",
    maintainer_email="you@example.com",
    description="UR5 vision grasping pipeline nodes (ROS 2 Humble).",
    license="MIT",
    entry_points={
        "console_scripts": [
            "test_detect_charuco = ur5_vision_grasp.test_detect_charuco:main",
            "calibration_collector = ur5_vision_grasp.calibration_collector:main",
            "hand_eye_calibrator = ur5_vision_grasp.hand_eye_calibrator:main",
            "object_detector = ur5_vision_grasp.object_detector:main",
            "run_trials = ur5_vision_grasp.run_trials:main",
            "episode_recorder = ur5_vision_grasp.episode_recorder:main",
            "depth_grabber = ur5_vision_grasp.depth_grabber:main",
            "act_inference_node = ur5_vision_grasp.act_inference_node:main",
        ],
    },
)
