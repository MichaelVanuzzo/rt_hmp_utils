import os
from setuptools import setup, find_packages


def find_files(directory):
    paths = []
    for root, _, files in os.walk(directory):
        for file in files:
            paths.append(os.path.relpath(os.path.join(root, file), "rt_hmp_utils"))
    return paths


setup(
    name="rt_hmp_utils",
    version="0.0.1",
    author="Michael Vanuzzo",
    author_email="michaelvanuzzo@gmail.com",
    description="Real-Time Human Motion Prediction Utilities",
    packages=find_packages(),
    license="GNU Affero General Public License v3 (AGPL-3.0)",
    license_files=("LICENSE",),
    # url="",  # You may want to add a project URL here
    classifiers=[
        "Programming Language :: Python :: 3",
        "License :: OSI Approved :: GNU Affero General Public License v3",
        "Operating System :: OS Independent",
    ],
    install_requires=[
        "numpy",
        "torch",
        "pyyaml",
        "hmp_utils>=0.1.0",
    ],
    package_data={
        "rt_hmp_utils": find_files("rt_hmp_utils/hmp_processors"),
    },
    python_requires=">=3.6",
)
