{
  description = "ESPHome components, packages and device configurations";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    nixgl = {
      url = "github:nix-community/nixGL";
      inputs.nixpkgs.follows = "nixpkgs";
    };
    treefmt-nix = {
      url = "github:numtide/treefmt-nix";
      inputs.nixpkgs.follows = "nixpkgs";
    };
  };

  outputs =
    {
      self,
      nixpkgs,
      nixgl,
      treefmt-nix,
    }:
    let
      inherit (nixpkgs) lib;

      systems = [
        "x86_64-linux"
        "aarch64-linux"
        "aarch64-darwin"
        "x86_64-darwin"
      ];

      pythonFiles = lib.fileset.fileFilter (file: file.hasExt "py");

      cliSrc = lib.fileset.toSource {
        root = ./cli;
        fileset = lib.fileset.unions [
          ./cli/pyproject.toml
          (pythonFiles ./cli)
        ];
      };

      voxelCloudSrc = lib.fileset.toSource {
        root = ./tools/voxel-cloud;
        fileset = lib.fileset.unions [
          ./tools/voxel-cloud/pyproject.toml
          ./tools/voxel-cloud/src/voxel_cloud/static
          (pythonFiles ./tools/voxel-cloud)
        ];
      };

      perSystem = lib.genAttrs systems (
        system:
        let
          pkgs = nixpkgs.legacyPackages.${system};
          python = pkgs.python3;
          nixGL = lib.optional pkgs.stdenv.hostPlatform.isLinux nixgl.packages.${system}.nixGLIntel;
          # The nixpkgs sdl2-config has an empty includedir and prints -I/SDL2.
          sdl2 = pkgs.SDL2.overrideAttrs (old: {
            postFixup = (old.postFixup or "") + ''
              substituteInPlace "$dev/bin/sdl2-config" \
                --replace-fail "in /SDL2 " 'in ''${includedir}/SDL2 '
            '';
          });
          esphomeUnwrapped = pkgs.esphome;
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
        in
        {
          inherit
            pkgs
            sdl2
            nixGL
            esphome
            esphomeUnwrapped
            clangd
            ;
          pythonDev = python.withPackages (ps: [
            ps.aioesphomeapi
            ps.aiohttp
            ps.cryptography
            esphomeUnwrapped
            ps.mypy
            ps.pyserial
            ps.pytest
            ps.pyyaml
            ps.types-pyyaml
          ]);
          bean = python.pkgs.buildPythonApplication {
            pname = "bean";
            version = "0.1.0";
            pyproject = true;
            src = cliSrc;
            build-system = [ python.pkgs.hatchling ];
            dependencies = [
              python.pkgs.aioesphomeapi
              python.pkgs.aiohttp
              python.pkgs.cryptography
              esphomeUnwrapped
              python.pkgs.pyserial
              python.pkgs.pyyaml
              python.pkgs.tkinter
            ];
            nativeCheckInputs = [
              python.pkgs.pytestCheckHook
              pkgs.git
            ];
            pythonImportsCheck = [ "bean" ];
            # `bean sim run` compiles the host build.
            # `bean provision` runs esptool and checks the backup path with git.
            makeWrapperArgs = [
              "--prefix"
              "PATH"
              ":"
              (lib.makeBinPath (
                [
                  esphome
                  sdl2
                  sdl2.dev
                  pkgs.openssl
                  pkgs.openssl.dev
                  pkgs.stdenv.cc
                  pkgs.esptool
                  pkgs.git
                ]
                ++ nixGL
              ))
              "--prefix"
              "CPATH"
              ":"
              "${pkgs.openssl.dev}/include"
              "--prefix"
              "LIBRARY_PATH"
              ":"
              "${lib.getLib pkgs.openssl}/lib"
            ];
            meta.mainProgram = "bean";
          };
          voxelCloud = python.pkgs.buildPythonApplication {
            pname = "voxel-cloud";
            version = "0.1.0";
            pyproject = true;
            src = voxelCloudSrc;
            build-system = [ python.pkgs.hatchling ];
            dependencies = [
              python.pkgs.aioesphomeapi
              python.pkgs.aiohttp
              python.pkgs.numpy
              python.pkgs.opencv4
              python.pkgs.scipy
            ];
            # The nixpkgs OpenCV has no Python package metadata.
            pythonRemoveDeps = [ "opencv-python" ];
            nativeCheckInputs = [ python.pkgs.pytestCheckHook ];
            pythonImportsCheck = [ "voxel_cloud" ];
            meta.mainProgram = "voxel-cloud";
          };
          treefmt = treefmt-nix.lib.evalModule pkgs ./treefmt.nix;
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
        }
      );

      forSystems = f: lib.mapAttrs (_: f) perSystem;
    in
    {
      formatter = forSystems ({ treefmt, ... }: treefmt.config.build.wrapper);

      packages = forSystems (
        {
          esphome,
          bean,
          voxelCloud,
          ...
        }:
        {
          inherit esphome bean;
          voxel-cloud = voxelCloud;
        }
      );

      checks = forSystems (
        {
          pkgs,
          treefmt,
          pythonDev,
          esphomeUnwrapped,
          bean,
          voxelCloud,
          ...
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
                  root = ./.;
                  fileset = lib.fileset.unions [
                    ./ruff.toml
                    (pythonFiles ./components)
                    (pythonFiles ./projects)
                    (pythonFiles ./cli)
                    (pythonFiles ./tools/voxel-cloud)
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

          voxel-cloud = voxelCloud;

          test-grill-cook =
            pkgs.runCommand "check-test-grill-cook"
              {
                nativeBuildInputs = [ pkgs.stdenv.cc ];
                src = lib.fileset.toSource {
                  root = ./.;
                  fileset = lib.fileset.unions [
                    ./components/grill_cook/cook_model.h
                    ./components/grill_cook/tests/cook_model_test.cpp
                  ];
                };
              }
              ''
                g++ -std=c++17 -Wall -Wextra -Werror \
                  -o cook_model_test "$src/components/grill_cook/tests/cook_model_test.cpp"
                ./cook_model_test
                touch "$out"
              '';

          test-ir-media-player =
            pkgs.runCommand "check-test-ir-media-player"
              {
                nativeBuildInputs = [ pkgs.stdenv.cc ];
                src = lib.fileset.toSource {
                  root = ./.;
                  fileset = lib.fileset.unions [
                    ./components/ir_media_player/ir_toggle_state.h
                    ./components/ir_media_player/tests/ir_toggle_state_test.cpp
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
                  root = ./.;
                  fileset = lib.fileset.unions [
                    ./components/meter_reader/reader_core.h
                    ./components/meter_reader/tests/reader_core_test.cpp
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
                  root = ./.;
                  fileset = lib.fileset.unions [
                    ./components/tflite/rect.h
                    ./components/tflite/tests/rect_test.cpp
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
                  root = ./.;
                  fileset = lib.fileset.unions [
                    ./components/voxel_cloud/calibration_code.h
                    ./components/voxel_cloud/tests/calibration_code_test.cpp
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
      );

      apps = forSystems (
        {
          validateConfigs,
          bean,
          voxelCloud,
          ...
        }:
        {
          validate-configs = {
            type = "app";
            program = lib.getExe validateConfigs;
            meta.description = "Run `esphome config` on every device configuration";
          };
          bean = {
            type = "app";
            program = lib.getExe bean;
            meta.description = "Simulate, provision and debug the ESPHome projects";
          };
          voxel-cloud = {
            type = "app";
            program = lib.getExe voxelCloud;
            meta.description = "Calibrate and preview volumetric LED strips";
          };
        }
      );

      devShells = forSystems (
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
          voxelCloud,
          ...
        }:
        {
          default = pkgs.mkShell {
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
              voxelCloud
              pkgs.esptool
              pkgs.wireshark
            ]
            ++ nixGL;
            shellHook = ''
              export CLANGD_FLAGS="--query-driver=$HOME/.cache/esphome/idf/tools/**/xtensa-*"
            '';
          };
        }
      );
    };
}
