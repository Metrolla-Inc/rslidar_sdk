"""The synthetic captures the recording tests read (docker/smoke/robosense_pcap.py), and a fixture
that makes docker/rslidar_env.py read them as if they were at /var/lib/metrolla/recordings/ (the
smoke test mounts the same files there)."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "docker" / "smoke"))

import robosense_pcap  # noqa: E402
from contract_run import rslidar_env  # noqa: E402


@pytest.fixture(scope="session")
def fixture_files(tmp_path_factory) -> Path:
    directory = tmp_path_factory.mktemp("recordings")
    robosense_pcap.write_fixtures(directory)
    return directory


@pytest.fixture
def recordings(fixture_files, tmp_path, monkeypatch) -> Path:
    """The fixture captures at RECORDINGS_DIR, and an empty writable directory at STATE_DIR."""
    state = tmp_path / "recording-state"
    state.mkdir()
    monkeypatch.setattr(rslidar_env, "RECORDINGS_FS_ROOT", str(fixture_files) + "/")
    monkeypatch.setattr(rslidar_env, "STATE_FS_ROOT", str(state) + "/")
    return fixture_files
