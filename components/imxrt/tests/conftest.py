import importlib.util
import sys
from pathlib import Path

import pytest

PACKAGE_DIR = Path(__file__).parent.parent
MODULE = "esphome.components.imxrt"


def load(name: str, path: Path, package: bool = False):
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(
        name,
        path,
        submodule_search_locations=[str(path.parent)] if package else None,
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="session")
def imxrt():
    return load(MODULE, PACKAGE_DIR / "__init__.py", package=True)


@pytest.fixture(scope="session")
def framework(imxrt):
    return sys.modules[f"{MODULE}.framework"]


@pytest.fixture(scope="session")
def devicetree(imxrt):
    return load(f"{MODULE}.devicetree", PACKAGE_DIR / "devicetree.py")


@pytest.fixture(scope="session")
def ota_upload(imxrt):
    return load(f"{MODULE}.ota_upload", PACKAGE_DIR / "ota_upload.py")


@pytest.fixture(scope="session")
def pwm_output(imxrt):
    return load(f"{MODULE}.output", PACKAGE_DIR / "output.py")
