"""What the release needs of the image (29 Nov 2026): the base pinned by its multi-platform index digest, every
source the build fetches pinned by commit (rs_driver as the submodule, rslidar_msg by RSLIDAR_MSG_COMMIT), and every
LIDAR_MODEL the contract takes named in the com.metrolla.driver.models label (read by metrolla-edge)."""

from __future__ import annotations

import importlib.util
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
DOCKERFILE = (REPO / "Dockerfile").read_text()


def test_the_base_is_pinned_by_its_index_digest():
    assert re.findall(r"^FROM (\S+)", DOCKERFILE, re.M) == [
        "ros:jazzy-ros-base@sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6"]


def test_every_fetched_source_is_pinned_by_commit():
    assert re.search(r"^ARG RSLIDAR_MSG_COMMIT=[0-9a-f]{40}$", DOCKERFILE, re.M)
    assert 'test "$(git -C rslidar_msg rev-parse HEAD)" = "${RSLIDAR_MSG_COMMIT}"' in DOCKERFILE
    clones = re.findall(r"git clone (\S+)", DOCKERFILE)
    assert clones == ["https://github.com/RoboSense-LiDAR/rslidar_msg.git"]
    assert "src/rs_driver is empty" in DOCKERFILE           # the submodule, never a clone of its default branch


def test_the_models_label_names_every_model_the_contract_takes():
    label = re.search(r'^LABEL com\.metrolla\.driver\.models="([^"]*)"', DOCKERFILE, re.M).group(1)
    spec = importlib.util.spec_from_file_location("rslidar_env_models", REPO / "docker" / "rslidar_env.py")
    env = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = env
    spec.loader.exec_module(env)
    assert label.split(",") == sorted(env.MODELS)
