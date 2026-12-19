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
          ./cli/bean/voxel_cloud/static
          (pythonFiles ./cli)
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
          esphomeUnwrapped = pkgs.esphome.overridePythonAttrs (old: {
            patches = (old.patches or [ ]) ++ [
              ./components/imxrt/patches/logger-imxrt.patch
              ./components/imxrt/patches/debug-imxrt.patch
              ./components/imxrt/patches/ethernet-zephyr.patch
              ./components/imxrt/patches/ota-zephyr.patch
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
          hubDir = ./boards/sureflap/hub;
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
          hubZephyr = pkgs.applyPatches {
            name = "zephyr-4-5-0-patched";
            src =
              fetchZephyr "zephyr" "d6e5dc6ae358a6bbe05d040e0428e4161f09d006"
                "sha256-yUulf01nuayfpZPMPCtWzM/BTEGwoFU9muCu/M1P6Hc=";
            patches = [
              ./boards/sureflap/hub/mcuboot/flexspi-nor-mx25l3233f.patch
              ./boards/sureflap/hub/mcuboot/mimxrt1021-src.patch
            ];
          };
          hubMcubootSrc = pkgs.applyPatches {
            name = "zephyr-mcuboot-patched";
            src = pkgs.fetchFromGitHub {
              owner = "mcu-tools";
              repo = "mcuboot";
              rev = "725d63c9d5bc1bb572d802e7a768daf504186daf";
              hash = "sha256-OHur1Z0FJaK7P1evHYilbEeSweBlaM1leg1/XYDwzNg=";
            };
            patches = [ ./boards/sureflap/hub/mcuboot/mcuboot-swap-serial-wait.patch ];
          };
          hubZephyrModules = pkgs.runCommand "zephyr-modules" { } ''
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
            cp -rs ${hubMcubootSrc} $out/mcuboot
            cp -rs ${
              fetchZephyr "zcbor" "9164bd18dcd88ff9d9ef98279501fc1093571017"
                "sha256-2lgS4KXxy3BsZvGn75vqu+v5lJOil7G1aq3/iQauH9s="
            } $out/zcbor
            chmod -R u+w $out
          '';
          hubZephyrEnv = {
            ZEPHYR_TOOLCHAIN_VARIANT = "gnuarmemb";
            GNUARMEMB_TOOLCHAIN_PATH = "${pkgs.gcc-arm-embedded}";
            ZEPHYR_BASE = hubZephyr;
            ZEPHYR_MODULES = lib.concatStringsSep ";" (
              map (name: "${hubZephyrModules}/${name}") [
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
          hubMcuboot = pkgs.stdenv.mkDerivation (
            hubZephyrEnv
            // {
              name = "sureflap-hub-mcuboot";
              src = lib.fileset.toSource {
                root = hubDir;
                fileset = hubDir;
              };
              nativeBuildInputs = zephyrTools;
              dontConfigure = true;
              buildPhase = ''
                export HOME=$TMPDIR
                cmake -GNinja -S ${hubMcubootSrc}/boot/zephyr -B build \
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
          # The imxrt platform reads the Zephyr tree and toolchain from the environment.
          hubAppEnv =
            removeAttrs hubZephyrEnv [
              "ZEPHYR_TOOLCHAIN_VARIANT"
              "GNUARMEMB_TOOLCHAIN_PATH"
            ]
            // {
              ESPHOME_IMXRT_TOOLCHAIN_PATH = "${pkgs.gcc-arm-embedded}";
            };
          esphomeHub = pkgs.writeShellApplication {
            name = "esphome-hub";
            runtimeInputs = zephyrTools;
            text = ''
              ${lib.concatStrings (
                lib.mapAttrsToList (name: value: "export ${name}=${lib.escapeShellArg value}\n") hubAppEnv
              )}
              export ESPHOME_IMXRT_BUILD_PYTHONPATH=${zephyrPython}/${python.sitePackages}
              exec ${lib.getExe esphome} "$@"
            '';
          };
          hubFirstFlash = pkgs.writeShellApplication {
            name = "sureflap-hub-first-flash";
            runtimeInputs = [ python ];
            text = ''
              if [ "$#" -ne 2 ]; then
                echo "usage: sureflap-hub-first-flash SIGNED_APP OUTPUT" >&2
                exit 2
              fi
              tools=${
                lib.fileset.toSource {
                  root = ./tools/sureflap-hub;
                  fileset = lib.fileset.fileFilter (file: file.hasExt "py") ./tools/sureflap-hub;
                }
              }
              python3 "$tools/make_flash_image.py" ${hubMcuboot}/zephyr.bin "$1" "$2"
              python3 "$tools/check_boot_image.py" ${hubMcuboot}/zephyr.bin --app "$1"
            '';
          };
        in
        {
          inherit hubFirstFlash;
          hubPackages = {
            esphome-hub = esphomeHub;
            sureflap-hub-zephyr = hubZephyr;
            sureflap-hub-zephyr-modules = hubZephyrModules;
            sureflap-hub-mcuboot = hubMcuboot;
            sureflap-hub-first-flash-tool = hubFirstFlash;
          };
          hubZephyrShell = pkgs.mkShell (
            hubZephyrEnv
            // {
              packages = zephyrTools ++ [ pkgs.smpmgr ];
            }
          );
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
            ps.numpy
            ps.opencv4
            ps.pyserial
            ps.pytest
            ps.pyyaml
            ps.scipy
            ps.scipy-stubs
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
              python.pkgs.numpy
              python.pkgs.opencv4
              python.pkgs.pyserial
              python.pkgs.pyyaml
              python.pkgs.scipy
              python.pkgs.tkinter
            ];
            # The nixpkgs OpenCV has no Python package metadata.
            pythonRemoveDeps = [ "opencv-python" ];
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
          hubPackages,
          ...
        }:
        hubPackages
        // {
          inherit esphome bean;
        }
      );

      checks = forSystems (
        {
          pkgs,
          treefmt,
          pythonDev,
          esphomeUnwrapped,
          bean,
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

          test-surenet-hub =
            pkgs.runCommand "check-test-surenet-hub"
              {
                nativeBuildInputs = [ pkgs.stdenv.cc ];
                src = lib.fileset.toSource {
                  root = ./.;
                  fileset = ./components/surenet_hub;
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
          hubFirstFlash,
          ...
        }:
        {
          sureflap-hub-first-flash = {
            type = "app";
            program = lib.getExe hubFirstFlash;
            meta.description = "Build the first-flash image for the SureFlap hub from a signed app";
          };
          validate-configs = {
            type = "app";
            program = lib.getExe validateConfigs;
            meta.description = "Run `esphome config` on every device configuration";
          };
          bean = {
            type = "app";
            program = lib.getExe bean;
            meta.description = "Simulate, provision, debug and calibrate the ESPHome projects";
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
          hubZephyrShell,
          hubPackages,
          ...
        }:
        {
          zephyr-sureflap-hub = hubZephyrShell;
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
              hubPackages.esphome-hub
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
