from glob import glob

from setuptools import setup

package = "aspirante"

setup(
    name=package,
    version="2.0.0",
    packages=[package],
    package_dir={"": "src"},
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package}"]),
        (f"share/{package}", ["package.xml"]),
        (f"share/{package}/launch", glob("launch/*.py")),
        (f"share/{package}/config", glob("config/*")),
        (f"share/{package}/worlds", glob("worlds/*.sdf")),
        (f"share/{package}/maps", glob("maps/*.yaml") + glob("maps/*.pgm")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Sebastián Calderón",
    maintainer_email="s.calderon.a@ug.uchile.cl",
    description="Coverage path planning for a robot vacuum in Gazebo with Nav2.",
    license="TODO",
    entry_points={
        "console_scripts": [
            "coverage_planner = aspirante.planner_node:main",
            "coverage_monitor = aspirante.monitor_node:main",
            "recorder = aspirante.recorder_node:main",
            "generate_worlds = aspirante.worlds:main",
        ],
    },
)
