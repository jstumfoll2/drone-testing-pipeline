from glob import glob

from setuptools import find_packages, setup

package_name = "dtp_test"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/scenarios", glob("scenarios/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Jason Stumfoll",
    maintainer_email="100043919+jstumfoll2@users.noreply.github.com",
    description="Scenario definitions, metrics and test runners for the drone testing pipeline.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "smoke_flight = dtp_test.smoke_flight:main",
            "run_scenario = dtp_test.run_scenario:main",
            "campaign = dtp_test.campaign:main",
            "flight_report = dtp_test.flight_report:main",
            "sensor_faults = dtp_test.sensor_faults:main",
            "link_emulator = dtp_test.link_emulator:main",
            "mocap_bridge = dtp_test.mocap_bridge:main",
            "safety_monitor = dtp_test.safety_monitor:main",
            "preflight = dtp_test.preflight:main",
        ],
    },
)
