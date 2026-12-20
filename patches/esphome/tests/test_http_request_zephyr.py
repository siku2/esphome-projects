from unittest.mock import patch

import esphome.config_validation as cv
import pytest
from cryptography import x509
from cryptography.hazmat.primitives import serialization
from esphome.components import http_request, ota
from esphome.const import (
    CONF_OTA,
    CONF_PLATFORM,
    KEY_CORE,
    KEY_FRAMEWORK_VERSION,
    KEY_TARGET_FRAMEWORK,
    KEY_TARGET_PLATFORM,
)
from esphome.core import CORE, EsphomeError

BACKEND_FILES = [
    "http_request_zephyr.cpp",
    "http_request_zephyr.h",
]


def use_platform(platform: str, framework: str = "zephyr") -> None:
    CORE.data[KEY_CORE] = {
        KEY_TARGET_PLATFORM: platform,
        KEY_TARGET_FRAMEWORK: framework,
        KEY_FRAMEWORK_VERSION: cv.Version(4, 5, 0),
    }


def collect_options(function, *args) -> dict:
    options = {}
    with patch(
        "esphome.components.zephyr.zephyr_add_prj_conf",
        side_effect=lambda k, v, *a: options.update({k: v}),
    ):
        function(*args)
    return options


def test_backend_is_compiled_for_imxrt():
    use_platform("imxrt")
    excluded = http_request.FILTER_SOURCE_FILES()
    assert not set(BACKEND_FILES) & set(excluded)


@pytest.mark.parametrize(
    ("platform", "framework"),
    [("nrf52", "zephyr"), ("esp32", "esp-idf"), ("esp8266", "arduino")],
)
def test_backend_is_excluded_elsewhere(platform, framework):
    use_platform(platform, framework)
    excluded = http_request.FILTER_SOURCE_FILES()
    assert set(BACKEND_FILES) <= set(excluded)


def test_imxrt_selects_the_zephyr_backend():
    use_platform("imxrt")
    declared = http_request._declare_request_class("http")
    assert declared.type is http_request.HttpRequestZephyr


def test_nrf52_keeps_its_behaviour():
    use_platform("nrf52")
    assert http_request._declare_request_class("http") is NotImplementedError


def test_schema_is_accepted_on_imxrt():
    use_platform("imxrt")
    config = http_request.CONFIG_SCHEMA({})
    assert config[http_request.CONF_VERIFY_SSL] is True
    assert config[http_request.CONF_MAX_CONCURRENT_REQUESTS] == 1


def test_schema_is_still_rejected_on_nrf52():
    use_platform("nrf52")
    with pytest.raises(cv.Invalid, match="incompatible"):
        http_request.CONFIG_SCHEMA({})


def test_ca_certificate_path_is_accepted_on_imxrt(tmp_path):
    use_platform("imxrt")
    CORE.config_path = tmp_path / "config.yaml"
    path = tmp_path / "ca.pem"
    path.write_text("-----BEGIN CERTIFICATE-----\n")
    config = http_request.CONFIG_SCHEMA({http_request.CONF_CA_CERTIFICATE_PATH: path})
    assert str(config[http_request.CONF_CA_CERTIFICATE_PATH]) == str(path)


def test_tls_options_are_added():
    use_platform("imxrt")
    options = collect_options(
        http_request._zephyr_to_code, {"max_concurrent_requests": 2}, 3
    )
    assert options["NET_SOCKETS_SOCKOPT_TLS"] is True
    assert options["MBEDTLS_X509_CRT_PARSE_C"] is True
    assert options["MBEDTLS_AES_ROM_TABLES"] is True
    assert "MBEDTLS_ENABLE_HEAP" not in options
    assert options["MBEDTLS_PSA_STATIC_KEY_SLOTS"] is False
    assert "MBEDTLS_PLATFORM_NO_STD_FUNCTIONS" not in options
    assert options["MBEDTLS_SSL_IN_CONTENT_LEN"] == 16384
    assert options["NET_SOCKETS_TLS_MAX_CONTEXTS"] == 2
    assert options["TLS_MAX_CREDENTIALS_NUMBER"] == 3
    assert options["NET_SOCKETS_TLS_MAX_CREDENTIALS"] == 3


def test_no_credential_options_without_certificates():
    use_platform("imxrt")
    options = collect_options(
        http_request._zephyr_to_code, {"max_concurrent_requests": 1}, 0
    )
    assert "TLS_MAX_CREDENTIALS_NUMBER" not in options


def der(pem: str) -> list[bytes]:
    return [
        cert.public_bytes(serialization.Encoding.DER)
        for cert in x509.load_pem_x509_certificates(pem.encode())
    ]


def test_default_roots_are_converted_to_der():
    use_platform("imxrt")
    certificates = http_request._zephyr_ca_certificates({})
    assert len(certificates) == 2
    assert all(cert[0] == 0x30 for cert in certificates)
    assert certificates == der(http_request.DEFAULT_ROOT_CERTIFICATES)


def test_user_file_replaces_the_default_roots(tmp_path):
    use_platform("imxrt")
    first, second = der(http_request.DEFAULT_ROOT_CERTIFICATES)
    path = tmp_path / "ca.pem"
    path.write_text(http_request.DEFAULT_ROOT_CERTIFICATES)
    config = {http_request.CONF_CA_CERTIFICATE_PATH: path}
    assert http_request._zephyr_ca_certificates(config) == [first, second]
    pem = http_request.DEFAULT_ROOT_CERTIFICATES
    path.write_text(pem[: pem.index("-----BEGIN", 10)])
    assert http_request._zephyr_ca_certificates(config) == [first]


def test_invalid_user_file_is_rejected(tmp_path):
    use_platform("imxrt")
    path = tmp_path / "ca.pem"
    path.write_text("-----BEGIN CERTIFICATE-----\nnot a certificate\n")
    with pytest.raises(EsphomeError, match="CA certificates"):
        http_request._zephyr_ca_certificates(
            {http_request.CONF_CA_CERTIFICATE_PATH: path}
        )


def test_ota_backend_is_compiled_for_any_ota_platform():
    use_platform("imxrt")
    CORE.config = {CONF_OTA: [{CONF_PLATFORM: "http_request"}]}
    assert "ota_backend_zephyr.cpp" not in ota.FILTER_SOURCE_FILES()


def test_ota_backend_is_excluded_without_ota():
    use_platform("imxrt")
    CORE.config = {}
    assert "ota_backend_zephyr.cpp" in ota.FILTER_SOURCE_FILES()


def test_ota_backend_options_are_added_for_every_platform():
    use_platform("imxrt")
    options = collect_options(ota._zephyr_to_code)
    assert options["STREAM_FLASH"] is True
    assert options["MCUBOOT_IMG_MANAGER"] is True
