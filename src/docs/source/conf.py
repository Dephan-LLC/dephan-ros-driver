"""Build the API reference from this checkout, including offline builds."""
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

docs = Path(__file__).resolve().parents[1]
package = ET.parse(docs.parent / "mech_lidar_driver" / "package.xml")
(docs / "build" / "doxygen").mkdir(parents=True, exist_ok=True)
subprocess.run(["doxygen", "Doxyfile"], cwd=docs, check=True)

project = "DEPHAN LiDAR driver"
author = "DEPHAN LLC"
copyright = "2024–2026, DEPHAN LLC"
release = package.findtext("version")
extensions = ["breathe", "sphinx_copybutton", "sphinx_rtd_theme"]
templates_path = ["_templates"]
breathe_projects = {project: str(docs / "build" / "doxygen" / "xml")}
breathe_default_project = project
html_theme = "sphinx_rtd_theme"
html_context = {
    "current_version": "ROS 1 Noetic",
    "versions": [
        ("ROS 2 Jazzy", "https://dephan-llc.github.io/dephan-ros-driver/jazzy"),
        ("ROS 1 Noetic", "https://dephan-llc.github.io/dephan-ros-driver/noetic"),
    ],
}
primary_domain = "cpp"
highlight_language = "cpp"
