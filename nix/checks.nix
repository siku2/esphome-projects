{
  pkgs,
  lib,
  self,
  treefmt,
  pythonDev,
  esphomeUnwrapped,
  esphomeEnv,
  bean,
  imxrt,
  ihbV2,
  cliSrc,
  pythonFiles,
}:
{
  formatting = treefmt.config.build.check self;

  # treefmt runs `ruff check --fix`, which reports what it cannot fix as
  # a formatting failure.
  lint-python =
    pkgs.runCommand "check-lint-python"
      {
        nativeBuildInputs = [ pkgs.ruff ];
        src = lib.fileset.toSource {
          root = ../.;
          fileset = lib.fileset.unions [
            ../ruff.toml
            (pythonFiles ../components)
            (pythonFiles ../projects)
            (pythonFiles ../cli)
            (pythonFiles ../patches/esphome/tests)
          ];
        };
      }
      ''
        ruff check --no-cache "$src"
        touch "$out"
      '';

  typecheck-python =
    pkgs.runCommand "check-typecheck-python"
      {
        nativeBuildInputs = [
          pythonDev
          esphomeUnwrapped
        ];
        src = cliSrc;
      }
      ''
        cd "$src"
        mypy --strict --cache-dir "$TMPDIR/mypy" bean tests
        touch "$out"
      '';

  inherit bean;

  inherit (ihbV2.packages) ihb-v2-mcuboot;

  test-imxrt =
    pkgs.runCommand "check-test-imxrt"
      {
        nativeBuildInputs = [
          imxrt.testPython
          esphomeUnwrapped
        ];
        src = lib.fileset.toSource {
          root = ../.;
          fileset = lib.fileset.unions [
            (pythonFiles ../components/imxrt)
            ../patches/esphome/tests
          ];
        };
      }
      ''
        cd "$src"
        HOME=$TMPDIR pytest -q -p no:cacheprovider components/imxrt/tests patches/esphome/tests
        touch "$out"
      '';

  validate-imxrt =
    pkgs.runCommand "check-validate-imxrt"
      (
        esphomeEnv
        // {
          nativeBuildInputs = [ esphomeUnwrapped ];
          src = lib.fileset.toSource {
            root = ../.;
            fileset = lib.fileset.unions [
              ../components/imxrt
              ../components/surenet_hub
              ../components/task_util
              ../boards/sureflap/ihb_v2
              ../base
              ../projects/surenet-hub
              ../tests/imxrt/mimxrt1020_evk.yaml
              ../tests/imxrt/ihb_v2.yaml
              ../tests/imxrt/surenet-hub.yaml
            ];
          };
        }
      )
      ''
        export HOME=$TMPDIR
        cp -r "$src" "$TMPDIR/work"
        chmod -R u+w "$TMPDIR/work"
        cd "$TMPDIR/work/tests/imxrt"
        esphome config mimxrt1020_evk.yaml
        esphome config ihb_v2.yaml
        esphome config surenet-hub.yaml
        touch "$out"
      '';

  test-grill-cook =
    pkgs.runCommand "check-test-grill-cook"
      {
        nativeBuildInputs = [ pkgs.stdenv.cc ];
        src = lib.fileset.toSource {
          root = ../.;
          fileset = lib.fileset.unions [
            ../components/grill_cook/cook_model.h
            ../components/grill_cook/tests/cook_model_test.cpp
          ];
        };
      }
      ''
        g++ -std=c++17 -Wall -Wextra -Werror \
          -o cook_model_test "$src/components/grill_cook/tests/cook_model_test.cpp"
        ./cook_model_test
        touch "$out"
      '';

  test-surenet-hub =
    pkgs.runCommand "check-test-surenet-hub"
      {
        nativeBuildInputs = [ pkgs.stdenv.cc ];
        src = lib.fileset.toSource {
          root = ../.;
          fileset = ../components/surenet_hub;
        };
      }
      ''
        dir="$src/components/surenet_hub"
        for test in "$dir"/tests/*_test.cpp; do
          name="$(basename "$test" .cpp)"
          g++ -std=c++17 -Wall -Wextra -Werror -o "$name" "$dir"/surenet_*.cpp "$dir"/flap*.cpp "$dir"/hub_rf233.cpp "$test"
          ./"$name"
        done
        touch "$out"
      '';

  test-ir-media-player =
    pkgs.runCommand "check-test-ir-media-player"
      {
        nativeBuildInputs = [ pkgs.stdenv.cc ];
        src = lib.fileset.toSource {
          root = ../.;
          fileset = lib.fileset.unions [
            ../components/ir_media_player/ir_toggle_state.h
            ../components/ir_media_player/tests/ir_toggle_state_test.cpp
          ];
        };
      }
      ''
        g++ -std=c++17 -Wall -Wextra -Werror \
          -o ir_toggle_state_test "$src/components/ir_media_player/tests/ir_toggle_state_test.cpp"
        ./ir_toggle_state_test
        touch "$out"
      '';

  test-meter-reader =
    pkgs.runCommand "check-test-meter-reader"
      {
        nativeBuildInputs = [ pkgs.stdenv.cc ];
        src = lib.fileset.toSource {
          root = ../.;
          fileset = lib.fileset.unions [
            ../components/meter_reader/reader_core.h
            ../components/meter_reader/tests/reader_core_test.cpp
          ];
        };
      }
      ''
        g++ -std=c++17 -Wall -Wextra -Werror \
          -o reader_core_test "$src/components/meter_reader/tests/reader_core_test.cpp"
        ./reader_core_test
        touch "$out"
      '';

  test-crop-rect =
    pkgs.runCommand "check-test-crop-rect"
      {
        nativeBuildInputs = [ pkgs.stdenv.cc ];
        src = lib.fileset.toSource {
          root = ../.;
          fileset = lib.fileset.unions [
            ../components/tflite/rect.h
            ../components/tflite/tests/rect_test.cpp
          ];
        };
      }
      ''
        g++ -std=c++17 -Wall -Wextra -Werror \
          -o rect_test "$src/components/tflite/tests/rect_test.cpp"
        ./rect_test
        touch "$out"
      '';

  test-voxel-cloud-calibration =
    pkgs.runCommand "check-test-voxel-cloud-calibration"
      {
        nativeBuildInputs = [ pkgs.stdenv.cc ];
        src = lib.fileset.toSource {
          root = ../.;
          fileset = lib.fileset.unions [
            ../components/voxel_cloud/calibration_code.h
            ../components/voxel_cloud/tests/calibration_code_test.cpp
          ];
        };
      }
      ''
        g++ -std=c++17 -Wall -Wextra -Werror \
          -o calibration_code_test "$src/components/voxel_cloud/tests/calibration_code_test.cpp"
        ./calibration_code_test
        touch "$out"
      '';
}
