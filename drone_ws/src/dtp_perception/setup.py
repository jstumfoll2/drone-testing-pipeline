from glob import glob

from setuptools import find_packages, setup

package_name = "dtp_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", glob("config/*.yaml")),
        (f"share/{package_name}/models", glob("models/*.onnx")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Jason Stumfoll",
    maintainer_email="100043919+jstumfoll2@users.noreply.github.com",
    description="Landing-marker perception (ArUco for V1, learned candidates + ArUco for V2/V3).",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "marker_detector = dtp_perception.marker_detector_node:main",
        ],
    },
)
