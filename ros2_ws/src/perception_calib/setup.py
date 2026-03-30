from setuptools import find_packages, setup
import os
from glob import glob

package_name = "perception_calib"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="user",
    maintainer_email="user@example.com",
    description="Print-bed TF, ROI, timestamp verification",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "static_platform_tf_node = perception_calib.static_platform_tf_node:main",
            "timestamp_verifier_node = perception_calib.timestamp_verifier_node:main",
            "roi_params_log_node = perception_calib.roi_params_log_node:main",
            "roi_monitor_node = perception_calib.roi_monitor_node:main",
            "tf_chain_verifier_node = perception_calib.tf_chain_verifier_node:main",
            "defect_rules_node = perception_calib.defect_rules_node:main",
        ],
    },
)
