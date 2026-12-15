from setuptools import find_packages, setup


package_name = "exploration_core"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        (
            "share/" + package_name,
            ["package.xml"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Core autonomous exploration algorithms for Stretch 3.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "lidar_frontier_node = "
            "exploration_core.nodes.lidar_frontier_node:main",
	    "classical_explorer_node = "
            "exploration_core.nodes.classical_explorer_node:main",
            "classical_explorer_timeout_node = "
            "exploration_core.nodes.classical_explorer_timeout_node:main",
            "information_gain_explorer_node = "
            "exploration_core.nodes.information_gain_explorer_node:main",
            "information_gain_distance_explorer_node = "
            "exploration_core.nodes.information_gain_distance_explorer_node:main",
            "bayesian_explorer_node = "
            "exploration_core.nodes.bayesian_explorer_node:main",
            "bayesian_clustered_explorer_node = "
            "exploration_core.nodes.bayesian_clustered_explorer_node:main",

        ],
    },
)
