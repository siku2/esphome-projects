{ pkgs }:
let
  # The nixpkgs sdl2-config has an empty includedir and prints -I/SDL2.
  sdl2 = pkgs.SDL2.overrideAttrs (old: {
    postFixup = (old.postFixup or "") + ''
      substituteInPlace "$dev/bin/sdl2-config" \
        --replace-fail "in /SDL2 " 'in ''${includedir}/SDL2 '
    '';
  });
  esphomeUnwrapped = pkgs.esphome.overridePythonAttrs (old: {
    patches = (old.patches or [ ]) ++ [
      ../patches/esphome/const-imxrt.patch
      ../patches/esphome/zephyr-network-mac.patch
      ../patches/esphome/zephyr-reset-reason.patch
      ../patches/esphome/logger-zephyr.patch
      ../patches/esphome/logger-imxrt.patch
      ../patches/esphome/debug-zephyr.patch
      ../patches/esphome/ethernet-zephyr.patch
      ../patches/esphome/ota-zephyr.patch
      ../patches/esphome/ota-imxrt.patch
      ../patches/esphome/mdns-zephyr.patch
      ../patches/esphome/zephyr_pwm-devicetree.patch
    ];
  });
  # ESPHome downloads generic Linux binaries for the ESP-IDF toolchain.
  esphome =
    if pkgs.stdenv.hostPlatform.isLinux then
      pkgs.buildFHSEnv {
        pname = "esphome";
        inherit (esphomeUnwrapped) version;
        targetPkgs = _: [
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
        runScript = "esphome";
        extraInstallCommands = ''
          ln -s ${esphomeUnwrapped}/share $out/share
        '';
        meta.mainProgram = "esphome";
      }
    else
      esphomeUnwrapped;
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
    esphome
    clangd
    validateConfigs
    ;
}
