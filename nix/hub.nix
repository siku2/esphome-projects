{
  pkgs,
  lib,
  esphome,
}:
let
  boardDir = ../boards/sureflap/hub;
  imxrt = import ./imxrt.nix {
    inherit
      pkgs
      lib
      esphome
      boardDir
      ;
  };
  inherit (imxrt) zephyrEnv zephyrTools mcubootSrc;

  mcuboot = pkgs.stdenv.mkDerivation (
    zephyrEnv
    // {
      name = "sureflap-hub-mcuboot";
      src = lib.fileset.toSource {
        root = boardDir;
        fileset = boardDir;
      };
      nativeBuildInputs = zephyrTools;
      dontConfigure = true;
      buildPhase = ''
        export HOME=$TMPDIR
        cmake -GNinja -S ${mcubootSrc}/boot/zephyr -B build \
          -DBOARD=sureflap_hub -DBOARD_ROOT=$PWD/zephyr \
          -DEXTRA_CONF_FILE=$PWD/mcuboot/mcuboot.conf \
          -DEXTRA_DTC_OVERLAY_FILE=$PWD/mcuboot/mcuboot.overlay \
          -DUSER_CACHE_DIR=$TMPDIR/cache
        ninja -C build
      '';
      installPhase = ''
        mkdir $out
        cp build/zephyr/zephyr.bin build/zephyr/zephyr.elf build/zephyr/zephyr.map $out/
        cp build/zephyr/.config $out/zephyr.config
      '';
    }
  );
in
{
  packages = {
    esphome-hub = imxrt.esphomeHub;
    sureflap-hub-zephyr = imxrt.zephyr;
    sureflap-hub-zephyr-modules = imxrt.zephyrModules;
    sureflap-hub-mcuboot = mcuboot;
  };
  zephyrShell = pkgs.mkShell (
    zephyrEnv
    // {
      packages = zephyrTools ++ [ pkgs.smpmgr ];
    }
  );
}
