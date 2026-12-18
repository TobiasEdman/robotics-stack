from glob import glob
from setuptools import find_packages, setup

pkg = "ugv_follow"

setup(
    name=pkg,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{pkg}"]),
        (f"share/{pkg}", ["package.xml"]),
        (f"share/{pkg}/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Fehmi",
    maintainer_email="fehmi@example.com",
    description="Person-following rover (wheels + pan-tilt turret) with offline Vosk voice override.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "person_follower = ugv_follow.node:main",
            "voice_node = ugv_follow.voice:main",
            "follow_sim = ugv_follow.sim_world:main",
        ],
    },
)
