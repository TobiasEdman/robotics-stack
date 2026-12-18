from glob import glob

from setuptools import setup

package_name = "ugv_slamdemo"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    package_data={package_name: ["web/map.html"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    description="Wall following + SLAM demo for the Waveshare UGV rover",
    license="TODO",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "wall_follower = ugv_slamdemo.wallfollow_node:main",
            "map_view = ugv_slamdemo.mapview_node:main",
            "lite_slam = ugv_slamdemo.liteslam_node:main",
            "demo_sim = ugv_slamdemo.sim_demo:main",
        ],
    },
)
