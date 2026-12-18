from glob import glob
from setuptools import find_packages, setup

pkg = "ugv_turret"

setup(
    name=pkg,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    package_data={pkg: ["web/*"]},
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{pkg}"]),
        (f"share/{pkg}", ["package.xml"]),
        (f"share/{pkg}/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Fehmi",
    maintainer_email="fehmi@example.com",
    description="Pan-tilt turret person tracker and laptop simulator (no wheel motion).",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "turret_tracker = ugv_turret.node:main",
            "turret_sim = ugv_turret.sim:main",
        ],
    },
)
