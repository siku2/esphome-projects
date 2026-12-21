{
  pkgs,
  lib,
  imxrt,
  ihbV2,
}:
let
  # The nixpkgs sdl2-config has an empty includedir and prints -I/SDL2.
  sdl2 = pkgs.SDL2.overrideAttrs (old: {
    postFixup = (old.postFixup or "") + ''
      substituteInPlace "$dev/bin/sdl2-config" \
        --replace-fail "in /SDL2 " 'in ''${includedir}/SDL2 '
    '';
  });
  # The root certificates of ESPHome on ESP32, from the ESP-IDF version it builds with
  idfCertificate =
    name: hash:
    pkgs.fetchurl {
      url = "https://raw.githubusercontent.com/espressif/esp-idf/v5.5.6/components/mbedtls/esp_crt_bundle/${name}";
      inherit hash;
    };
  idfRootCertificates = idfCertificate "cacrt_all.pem" "sha256-UKYnfsaRE/AMX9RfCei5eks+MtqjXTqVqzATelU4bO8=";
  idfCommonAuthorities = idfCertificate "cmn_crt_authorities.csv" "sha256-+cKRIp64Z2IPPe75uqP8LR4NoQIbaCvqHDHz6F+Ya3k=";
  esphomeUnwrapped = pkgs.esphome.overridePythonAttrs (old: {
    patches = (old.patches or [ ]) ++ imxrt.esphomePatches;
    postInstall = (old.postInstall or "") + ''
      directory=$out/${pkgs.python3.sitePackages}/esphome/components/http_request/idf_certificates
      mkdir -p "$directory"
      cp ${idfRootCertificates} "$directory/cacrt_all.pem"
      cp ${idfCommonAuthorities} "$directory/cmn_crt_authorities.csv"
    '';
    # The nixpkgs test suite takes minutes and does not cover the patches
    doCheck = false;
  });
  esphomeEnv =
    imxrt.esphomeEnv
    // ihbV2.esphomeEnv
    // {
      # ESP32 builds keep the cmake and ninja of ESP-IDF even though imxrt puts newer ones on PATH
      ESPHOME_IDF_DEFAULT_TOOLS_FORCE = "required;cmake;ninja";
    };
  exportEnv = lib.concatStrings (
    lib.mapAttrsToList (name: value: "export ${name}=${lib.escapeShellArg value}\n") esphomeEnv
  );
  # ESPHome downloads generic Linux binaries for the ESP-IDF toolchain.
  esphome =
    if pkgs.stdenv.hostPlatform.isLinux then
      pkgs.buildFHSEnv {
        pname = "esphome";
        inherit (esphomeUnwrapped) version;
        targetPkgs =
          _:
          imxrt.esphomeTools
          ++ [
            esphomeUnwrapped
            pkgs.python3
            pkgs.zlib
            pkgs.libusb1
            pkgs.udev
            pkgs.ncurses
            pkgs.libffi
            pkgs.openssl
            pkgs.stdenv.cc.cc.lib
          ];
        profile = exportEnv;
        runScript = "esphome";
        extraInstallCommands = ''
          ln -s ${esphomeUnwrapped}/share $out/share
        '';
        meta.mainProgram = "esphome";
      }
    else
      pkgs.symlinkJoin {
        name = "esphome-${esphomeUnwrapped.version}";
        paths = [ esphomeUnwrapped ];
        nativeBuildInputs = [ pkgs.makeWrapper ];
        postBuild = ''
          wrapProgram $out/bin/esphome \
            ${
              lib.concatStringsSep " " (
                lib.mapAttrsToList (n: v: "--set ${n} ${lib.escapeShellArg v}") esphomeEnv
              )
            } \
            --prefix PATH : ${lib.makeBinPath imxrt.esphomeTools}
        '';
        meta.mainProgram = "esphome";
      };
  # clangd queries the ESP-IDF compiler for its target and headers.
  clangd =
    if pkgs.stdenv.hostPlatform.isLinux then
      pkgs.buildFHSEnv {
        name = "clangd";
        targetPkgs = _: [
          pkgs.clang-tools
          pkgs.zlib
        ];
        runScript = "clangd";
      }
    else
      pkgs.clang-tools;
  validateConfigs = pkgs.writeShellApplication {
    name = "validate-configs";
    runtimeInputs = [
      esphome
      pkgs.git
      sdl2.dev
    ];
    text = ''
      cd "$(git rev-parse --show-toplevel)"
      if [ "$#" -eq 0 ]; then set -- tests/*.yaml; fi
      exec esphome config "$@"
    '';
  };
in
{
  inherit
    sdl2
    esphomeUnwrapped
    esphomeEnv
    esphome
    clangd
    validateConfigs
    ;
}
