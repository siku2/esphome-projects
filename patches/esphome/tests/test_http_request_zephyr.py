import asyncio
import datetime
import struct
from unittest.mock import AsyncMock, MagicMock, patch

import esphome.config_validation as cv
import pytest
from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.x509.oid import NameOID
from esphome.components import http_request, ota
from esphome.components.esp32 import ESP_IDF_FRAMEWORK_VERSION_LOOKUP
from esphome.components.http_request import zephyr_bundle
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


def make_certificate(subject, issuer, key, issuer_key, ca=True):
    now = datetime.datetime(2026, 1, 1, tzinfo=datetime.UTC)
    return (
        x509.CertificateBuilder()
        .subject_name(x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, subject)]))
        .issuer_name(x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, issuer)]))
        .public_key(key.public_key())
        .serial_number(x509.random_serial_number())
        .not_valid_before(now)
        .not_valid_after(now + datetime.timedelta(days=365))
        .add_extension(x509.BasicConstraints(ca=ca, path_length=None), critical=True)
        .sign(issuer_key, hashes.SHA256())
    )


def pem_of(*certificates):
    return b"".join(c.public_bytes(serialization.Encoding.PEM) for c in certificates)


def lookup(bundle: bytes, name: bytes):
    """Mirrors the binary search of the device"""
    count = struct.unpack_from("<H", bundle)[0]
    low, high = 0, count
    while low < high:
        mid = (low + high) // 2
        (offset,) = struct.unpack_from("<I", bundle, 2 + 4 * mid)
        name_len, key_len = struct.unpack_from("<HH", bundle, offset)
        entry = bundle[offset + 4 : offset + 4 + name_len]
        if name == entry:
            return bundle[offset + 4 + name_len : offset + 4 + name_len + key_len]
        if name < entry:
            high = mid
        else:
            low = mid + 1
    return None


def test_ca_certificate_path_is_converted_to_der(tmp_path):
    use_platform("imxrt")
    key = ec.generate_private_key(ec.SECP256R1())
    first = make_certificate("first", "first", key, key)
    second = make_certificate("second", "second", key, key)
    path = tmp_path / "ca.pem"
    path.write_bytes(pem_of(first, second))
    config = {http_request.CONF_CA_CERTIFICATE_PATH: path}
    assert http_request._zephyr_ca_certificates(config) == [
        c.public_bytes(serialization.Encoding.DER) for c in (first, second)
    ]


def test_invalid_user_file_is_rejected(tmp_path):
    use_platform("imxrt")
    path = tmp_path / "ca.pem"
    path.write_text("-----BEGIN CERTIFICATE-----\nnot a certificate\n")
    with pytest.raises(EsphomeError, match="CA certificates"):
        http_request._zephyr_ca_certificates(
            {http_request.CONF_CA_CERTIFICATE_PATH: path}
        )


def test_bundle_option_is_added_on_request():
    use_platform("imxrt")
    config = {"max_concurrent_requests": 1}
    options = collect_options(http_request._zephyr_to_code, config, 1, True)
    assert options["NET_SOCKETS_TLS_CERT_VERIFY_CALLBACK"] is True
    options = collect_options(http_request._zephyr_to_code, config, 1)
    assert "NET_SOCKETS_TLS_CERT_VERIFY_CALLBACK" not in options


def test_pem_bundle_is_split_by_name():
    key = ec.generate_private_key(ec.SECP256R1())
    first = make_certificate("first", "first", key, key)
    second = make_certificate("second", "second", key, key)
    pem = (
        "## comment\n\nFirst Root\n==========\n"
        + pem_of(first).decode()
        + "\nSecond Root\n===========\n"
        + pem_of(second).decode()
    )
    roots = zephyr_bundle.parse_roots(pem)
    assert roots == {
        "First Root": first.public_bytes(serialization.Encoding.DER),
        "Second Root": second.public_bytes(serialization.Encoding.DER),
    }


def test_authorities_are_read_from_the_second_column():
    text = 'Owner,Name\nA,Root 1\n"B, Inc",Root 2\n'
    assert zephyr_bundle.parse_authorities(text) == {"Root 1", "Root 2"}


def test_unknown_authority_is_rejected():
    with pytest.raises(EsphomeError, match="Root 2"):
        zephyr_bundle.select_roots({"Root 1": b""}, {"Root 1", "Root 2"})


def test_bundle_lookup_finds_the_issuer_and_its_key():
    keys = [ec.generate_private_key(ec.SECP256R1()) for _ in range(5)]
    roots = [
        make_certificate(f"root {i}", f"root {i}", k, k) for i, k in enumerate(keys)
    ]
    bundle = zephyr_bundle.build_bundle(
        [r.public_bytes(serialization.Encoding.DER) for r in roots]
    )
    intermediate_key = ec.generate_private_key(ec.SECP256R1())
    intermediate = make_certificate("intermediate", "root 3", intermediate_key, keys[3])
    key = lookup(bundle, intermediate.issuer.public_bytes())
    assert key is not None
    public = serialization.load_der_public_key(key)
    public.verify(
        intermediate.signature,
        intermediate.tbs_certificate_bytes,
        ec.ECDSA(hashes.SHA256()),
    )
    other = make_certificate("intermediate", "unknown", intermediate_key, keys[0])
    assert lookup(bundle, other.issuer.public_bytes()) is None


def test_bundle_names_are_sorted_and_prefixes_do_not_match():
    key = ec.generate_private_key(ec.SECP256R1())
    names = ["b", "ab", "a", "abc", "c"]
    certificates = [make_certificate(n, n, key, key) for n in names]
    bundle = zephyr_bundle.build_bundle(
        [c.public_bytes(serialization.Encoding.DER) for c in certificates]
    )
    for certificate in certificates:
        assert lookup(bundle, certificate.subject.public_bytes()) is not None
    missing = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "abcd")])
    assert lookup(bundle, missing.public_bytes()) is None


@pytest.fixture
def data_dir(tmp_path):
    CORE.config_path = tmp_path / "test.yaml"
    return tmp_path / ".esphome"


def fake_download(files):
    def download(url, path, *args, **kwargs):
        return files[url.rsplit("/", 1)[1]].encode()

    return download


def test_default_bundle_holds_the_common_authorities(data_dir):
    key = ec.generate_private_key(ec.SECP256R1())
    root = make_certificate("Root", "Root", key, key)
    pem = "Root\n====\n" + pem_of(root).decode()
    files = {
        zephyr_bundle.ROOT_CERTIFICATES: pem,
        zephyr_bundle.COMMON_AUTHORITIES: "Name,Root\nx,Root\n",
    }
    with patch.object(
        zephyr_bundle.external_files, "download_content", fake_download(files)
    ):
        bundle, dummy = zephyr_bundle.default_bundle()
    der = root.public_bytes(serialization.Encoding.DER)
    assert struct.unpack_from("<H", bundle)[0] == 1
    assert dummy == der
    assert lookup(bundle, root.subject.public_bytes()) is not None


def test_certificate_files_come_from_the_recommended_idf_version():
    version = ESP_IDF_FRAMEWORK_VERSION_LOOKUP["recommended"]
    url = zephyr_bundle.certificate_url("cacrt_all.pem")
    assert url == (
        f"https://raw.githubusercontent.com/espressif/esp-idf/v{version}"
        "/components/mbedtls/esp_crt_bundle/cacrt_all.pem"
    )


def test_certificate_files_are_cached_in_the_data_directory(data_dir):
    mock = MagicMock(return_value=b"data")
    with patch.object(zephyr_bundle.external_files, "download_content", mock):
        assert zephyr_bundle.fetch_certificate_file("cacrt_all.pem") == "data"
    url, path = mock.call_args.args
    assert url == zephyr_bundle.certificate_url("cacrt_all.pem")
    assert path.parent == data_dir / zephyr_bundle.CERTIFICATE_DOMAIN


def test_failed_download_is_reported(data_dir):
    with (
        patch.object(
            zephyr_bundle.external_files,
            "download_content",
            side_effect=cv.Invalid("Could not download from the host"),
        ),
        pytest.raises(EsphomeError, match="default root certificates.*download"),
    ):
        zephyr_bundle.default_bundle()


def test_ota_backend_is_compiled_for_any_ota_platform():
    use_platform("imxrt")
    CORE.config = {CONF_OTA: [{CONF_PLATFORM: "http_request"}]}
    assert "ota_backend_zephyr.cpp" not in ota.FILTER_SOURCE_FILES()


def test_ota_backend_is_excluded_without_ota():
    use_platform("imxrt")
    CORE.config = {}
    assert "ota_backend_zephyr.cpp" in ota.FILTER_SOURCE_FILES()


def test_ota_backend_options_are_added_for_zephyr_ota():
    use_platform("imxrt")
    options = collect_options(ota._zephyr_to_code)
    assert options["STREAM_FLASH"] is True
    assert options["MCUBOOT_IMG_MANAGER"] is True


def test_ota_backend_is_not_used_on_nrf52():
    use_platform("nrf52")
    CORE.config = {CONF_OTA: [{CONF_PLATFORM: "zephyr_mcumgr"}]}
    assert "ota_backend_zephyr.cpp" in ota.FILTER_SOURCE_FILES()


def test_ota_backend_options_are_not_added_on_nrf52():
    use_platform("nrf52")
    with (
        patch.object(ota.cg, "past_safe_mode", new=AsyncMock()),
        patch.object(ota, "_zephyr_to_code") as zephyr_to_code,
    ):
        asyncio.run(ota.ota_to_code(MagicMock(), {}))
    zephyr_to_code.assert_not_called()
