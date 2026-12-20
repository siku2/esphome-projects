import pytest
from esphome.core import CORE


@pytest.fixture(autouse=True)
def reset_core():
    CORE.reset()
    yield
    CORE.reset()
