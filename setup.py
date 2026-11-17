import os
from setuptools import setup, find_packages


def find_files(directory):
    excluded_dirs = {".git", "__pycache__", ".vscode"}
    excluded_exts = (".pyc", ".pyo")
    paths = []
    for root, dirs, files in os.walk(directory):
        dirs[:] = [d for d in dirs if d not in excluded_dirs]
        for file in files:
            if file == ".DS_Store" or file.endswith(excluded_exts):
                continue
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
    url="https://github.com/MichaelVanuzzo/rt_hmp_utils",
    classifiers=[
        "Programming Language :: Python :: 3",
        "License :: OSI Approved :: GNU Affero General Public License v3",
        "Operating System :: OS Independent",
    ],
    install_requires=[
        "numpy",
        "torch",
        "pyyaml",
        "hmp_utils @ git+https://github.com/MichaelVanuzzo/hmp_utils.git",
    ],
    package_data={
        "rt_hmp_utils": find_files("rt_hmp_utils/hmp_processors"),
    },
    python_requires=">=3.9",
)
