{
  pkgs,
  lib,
  esphome,
}:
let
  boardDir = ../boards/sureflap/ihb_v2;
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
      name = "ihb-v2-mcuboot";
      src = lib.fileset.toSource {
        root = boardDir;
        fileset = boardDir;
      };
      nativeBuildInputs = zephyrTools;
      dontConfigure = true;
      buildPhase = ''
        export HOME=$TMPDIR
        cmake -GNinja -S ${mcubootSrc}/boot/zephyr -B build \
          -DBOARD=sureflap_ihb_v2 -DBOARD_ROOT=$PWD/zephyr \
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
    esphome-imxrt = imxrt.esphomeImxrt;
    imxrt-zephyr = imxrt.zephyr;
    imxrt-zephyr-modules = imxrt.zephyrModules;
    ihb-v2-mcuboot = mcuboot;
  };
  zephyrShell = pkgs.mkShell (
    zephyrEnv
    // {
      packages = zephyrTools;
    }
  );
}
