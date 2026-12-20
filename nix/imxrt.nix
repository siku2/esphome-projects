{
  pkgs,
  lib,
  esphomeUnwrapped,
  extraZephyrPatches ? [ ],
}:
let
  python = pkgs.python3;
  # Generic Zephyr support and the platform registration, see patches/esphome
  esphome = esphomeUnwrapped.overridePythonAttrs (old: {
    patches = (old.patches or [ ]) ++ [
      ../patches/esphome/zephyr-network-mac.patch
      ../patches/esphome/zephyr-reset-reason.patch
      ../patches/esphome/logger-zephyr.patch
      ../patches/esphome/debug-zephyr.patch
      ../patches/esphome/ethernet-zephyr.patch
      ../patches/esphome/ota-zephyr.patch
      ../patches/esphome/mdns-zephyr.patch
      ../patches/esphome/zephyr_pwm-devicetree.patch
      ../patches/esphome/zephyr-kconfig-name.patch
      ../patches/esphome/socket-zephyr.patch
      ../patches/esphome/time-zephyr.patch
      ../patches/esphome/http_request-zephyr.patch
      ../patches/esphome/imxrt-platform.patch
    ];
  });
  # esphome is an application, so the checks add it as a build input next to this
  testPython = python.withPackages (ps: [ ps.pytest ]);
  fetchZephyr =
    repo: rev: hash:
    pkgs.fetchFromGitHub {
      owner = "zephyrproject-rtos";
      inherit repo rev hash;
    };
  zephyrPython = python.withPackages (ps: [
    ps.west
    ps.pyelftools
    ps.pyyaml
    ps.pykwalify
    ps.packaging
    ps.jsonschema
    ps.colorama
    ps.intelhex
    ps.canopen
    ps.psutil
    ps.anytree
    ps.natsort
    ps.pyserial
    ps.click
    ps.cbor2
    ps.cryptography
  ]);
  zephyrTools = [
    pkgs.gcc-arm-embedded
    pkgs.cmake
    pkgs.ninja
    pkgs.dtc
    pkgs.gperf
    zephyrPython
  ];
  zephyr = pkgs.applyPatches {
    name = "zephyr-4-5-0-patched";
    src =
      fetchZephyr "zephyr" "d6e5dc6ae358a6bbe05d040e0428e4161f09d006"
        "sha256-yUulf01nuayfpZPMPCtWzM/BTEGwoFU9muCu/M1P6Hc=";
    patches = [
      ../components/imxrt/patches/zephyr/mimxrt1021-src.patch
      ../components/imxrt/patches/zephyr/mimxrt10xx-src-sysresetreq.patch
    ]
    ++ extraZephyrPatches;
  };
  mcubootSrc = pkgs.fetchFromGitHub {
    owner = "mcu-tools";
    repo = "mcuboot";
    rev = "725d63c9d5bc1bb572d802e7a768daf504186daf";
    hash = "sha256-OHur1Z0FJaK7P1evHYilbEeSweBlaM1leg1/XYDwzNg=";
  };
  zephyrModules = pkgs.runCommand "zephyr-modules" { } ''
    mkdir $out
    cp -rs ${
      fetchZephyr "hal_nxp" "a8b437ef366ff9a6f9bee3377dc189c4d2623f5b"
        "sha256-x3ekG6m82m/080hhtCy1dGCFzY2Dnw6o9wgog81WFsM="
    } $out/hal_nxp
    cp -rs ${
      fetchZephyr "cmsis" "512cc7e895e8491696b61f7ba8066b4a182569b8"
        "sha256-IR4Za8TuYY7nkqK57xUJ2uWnCp7wB9B4/ZjhalLhCUU="
    } $out/cmsis
    cp -rs ${
      fetchZephyr "CMSIS_6" "1c1840af7a7e757d6e2fec3ddb0e5ce0dfcc93c8"
        "sha256-IiE4Wzh1aWgPI589n7CaoDM8l25KtrRsGwUF0r74b18="
    } $out/cmsis_6
    cp -rs ${
      fetchZephyr "picolibc" "01254932e8e81085817ed61fd858648584ffe37c"
        "sha256-fnqYMlO7u0h8ERUxDarnaEBuQCaZOeSPeG1rcCxLy3o="
    } $out/picolibc
    cp -rs ${
      fetchZephyr "mbedtls" "c43f34b93797e81fd0257c30004dcd0ae332ae51"
        "sha256-jUvtMDot7/Y8geDqNkoNRcaveWLPV8dGslwlCfAOqNk="
    } $out/mbedtls
    cp -rs ${
      fetchZephyr "tf-psa-crypto" "765af96a20a2b408474dcd950372ba9af4d26b62"
        "sha256-/TE5i1wocpwhiKsn1wdtCYhJYusJWrcWiQA7bng0+hs="
    } $out/tf-psa-crypto
    cp -rs ${mcubootSrc} $out/mcuboot
    cp -rs ${
      fetchZephyr "zcbor" "9164bd18dcd88ff9d9ef98279501fc1093571017"
        "sha256-2lgS4KXxy3BsZvGn75vqu+v5lJOil7G1aq3/iQauH9s="
    } $out/zcbor
    chmod -R u+w $out
  '';
  zephyrEnv = {
    ZEPHYR_TOOLCHAIN_VARIANT = "gnuarmemb";
    GNUARMEMB_TOOLCHAIN_PATH = "${pkgs.gcc-arm-embedded}";
    ZEPHYR_BASE = zephyr;
    ZEPHYR_MODULES = lib.concatStringsSep ";" (
      map (name: "${zephyrModules}/${name}") [
        "hal_nxp"
        "cmsis"
        "cmsis_6"
        "picolibc"
        "mbedtls"
        "tf-psa-crypto"
        "mcuboot"
        "zcbor"
      ]
    );
  };
  # The imxrt platform reads the Zephyr tree and toolchain from the environment.
  appEnv =
    removeAttrs zephyrEnv [
      "ZEPHYR_TOOLCHAIN_VARIANT"
      "GNUARMEMB_TOOLCHAIN_PATH"
    ]
    // {
      ESPHOME_IMXRT_TOOLCHAIN_PATH = "${pkgs.gcc-arm-embedded}";
    };
  esphomeImxrt = pkgs.writeShellApplication {
    name = "esphome-imxrt";
    runtimeInputs = zephyrTools;
    text = ''
      ${lib.concatStrings (
        lib.mapAttrsToList (name: value: "export ${name}=${lib.escapeShellArg value}\n") appEnv
      )}
      export ESPHOME_IMXRT_BUILD_PYTHONPATH=${zephyrPython}/${python.sitePackages}
      exec ${lib.getExe esphome} "$@"
    '';
  };
in
{
  inherit
    esphome
    testPython
    zephyrEnv
    zephyrTools
    mcubootSrc
    ;
  packages = {
    esphome-imxrt = esphomeImxrt;
    imxrt-zephyr = zephyr;
    imxrt-zephyr-modules = zephyrModules;
  };
  zephyrShell = pkgs.mkShell (
    zephyrEnv
    // {
      packages = zephyrTools;
    }
  );
}
