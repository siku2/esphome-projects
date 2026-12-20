{
  pkgs,
  lib,
  imxrt,
}:
let
  boardDir = ../boards/sureflap/ihb_v2;
  inherit (imxrt) zephyrEnv zephyrTools;

  mcubootSrc = pkgs.applyPatches {
    name = "ihb-v2-mcuboot-src";
    src = imxrt.mcubootSrc;
    patches = [ (boardDir + "/mcuboot/mcuboot-swap-serial-wait.patch") ];
  };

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
  zephyrPatches = [ (boardDir + "/patches/flexspi-nor-mx25l3233f.patch") ];

  esphomeEnv.ESPHOME_IHB_V2_MCUBOOT = "${mcuboot}/zephyr.bin";

  packages = {
    ihb-v2-mcuboot = mcuboot;
  };
}
