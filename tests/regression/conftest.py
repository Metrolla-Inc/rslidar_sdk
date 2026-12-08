import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "helpers"))

import pytest  # noqa: E402

from recordings import fixture_files, recordings  # noqa: E402,F401  (fixtures)


@pytest.fixture(autouse=True)
def _recordings_at_the_image_path(recordings):
    """Every regression test reads the synthetic captures as the image would at
    /var/lib/metrolla/recordings/ (the contract goldens include recording cases)."""
