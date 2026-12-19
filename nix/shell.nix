{
  pkgs,
  esphome,
  clangd,
  sdl2,
  nixGL,
  treefmt,
  validateConfigs,
  pythonDev,
  bean,
  esphomeImxrt,
}:
pkgs.mkShell {
  packages = [
    esphome
    clangd
    sdl2
    sdl2.dev
    pkgs.openssl
    pkgs.openssl.dev
    pkgs.clang-tools
    pkgs.ruff
    pythonDev
    treefmt.config.build.wrapper
    validateConfigs
    bean
    esphomeImxrt
    pkgs.esptool
    pkgs.wireshark
  ]
  ++ nixGL;
  shellHook = ''
    export CLANGD_FLAGS="--query-driver=$HOME/.cache/esphome/idf/tools/**/xtensa-*"
  '';
}
