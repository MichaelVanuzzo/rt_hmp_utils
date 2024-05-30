import os
from glob import glob
from setuptools import find_packages, setup

package_name = "rt_hmp_utils"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="michael",
    maintainer_email="michaelvanuzzo@gmail.com",
    description="TODO: Package description",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "input_data_processor = rt_hmp_utils.input_data_processor:main",
            "hmp_model = rt_hmp_utils.hmp_model:main",
            "pose_publisher = rt_hmp_utils.pose_publisher:main",
        ],
    },
)
