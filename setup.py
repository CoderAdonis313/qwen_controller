from setuptools import find_packages, setup
import os
from glob import glob

package_name = "qwen_controller"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.json")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="abhinav",
    maintainer_email="coderadonis@gmail.com",
    description="TODO: Package description",
    license="TODO: License declaration",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            f"pose_grab_node = {package_name}.pose_grab_node:main",
            f"qwen_client_node = {package_name}.qwen_client_node:main",
            f"qwen_voice_client_node = {package_name}.qwen_voice_client_node:main",
            f"controller_node = {package_name}.controller_node:main",
            f"cam_node = {package_name}.cam_node:main",
        ],
    },
)
