from setuptools import find_packages, setup

package_name = "focus_v2"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Cyril Moron",
    maintainer_email="cyril.moron@gmail.com",
    description="Focus V2 sailboat closed-loop helmsman (wind-driven mark rounding).",
    license="EPL-2.0",
    entry_points={
        "console_scripts": [
            "helmsman = focus_v2.helmsman:main",
        ],
    },
)
