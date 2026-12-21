"""Build the distribution chooser with the same theme as both ROS guides."""

project = "DEPHAN LiDAR driver"
author = "DEPHAN LLC"
copyright = "2024–2026, DEPHAN LLC"
html_theme = "sphinx_rtd_theme"
templates_path = ["_templates", "../source/_templates"]
html_context = {
    "current_version": "All ROS distributions",
    "versions": [("ROS 2 Jazzy", "jazzy"), ("ROS 1 Noetic", "noetic")],
}
