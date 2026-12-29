from setuptools import find_packages, setup

package_name = "dtp_landing"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Jason Stumfoll",
    maintainer_email="100043919+jstumfoll2@users.noreply.github.com",
    description="Autonomous marker landing (MLS-V1/V2/V3) for the drone testing pipeline.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "landing = dtp_landing.landing_node:main",
        ],
    },
)
