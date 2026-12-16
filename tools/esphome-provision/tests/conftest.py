import os
from pathlib import Path

import pytest

DUMPS_ENV = "ZM_DUMPS_DIR"


@pytest.fixture
def dumps() -> Path:
    value = os.environ.get(DUMPS_ENV)
    if not value or not Path(value).is_dir():
        pytest.skip(f"{DUMPS_ENV} is not set")
    return Path(value)
