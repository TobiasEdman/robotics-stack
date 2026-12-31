from setuptools import setup

package_name = "ugv_pong"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    package_data={package_name: ["web/index.html"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="Fehmi Ben Abdesslem",
    maintainer_email="fehmi8@users.noreply.github.com",
    description="LiDAR Pong for the Waveshare UGV rover",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "pong = ugv_pong.node:main",
            "pong_sim = ugv_pong.sim:main",
        ],
    },
)
