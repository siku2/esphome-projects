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

      perSystem = lib.genAttrs systems (
        system:
        let
          pkgs = nixpkgs.legacyPackages.${system};
          inherit (import ./nix/esphome.nix { inherit pkgs; })
            sdl2
            esphomeUnwrapped
            esphome
            clangd
            validateConfigs
            ;
          inherit
            (import ./nix/bean.nix {
              inherit
                pkgs
                lib
                nixgl
                esphome
                esphomeUnwrapped
                sdl2
                pythonFiles
                ;
            })
            bean
            cliSrc
            pythonDev
            nixGL
            ;
          imxrt = import ./nix/imxrt.nix {
            inherit pkgs lib esphome;
            extraZephyrPatches = ihbV2.zephyrPatches;
          };
          ihbV2 = import ./nix/ihb-v2.nix { inherit pkgs lib imxrt; };
          treefmt = treefmt-nix.lib.evalModule pkgs ./treefmt.nix;
        in
        {
          formatter = treefmt.config.build.wrapper;

          packages =
            imxrt.packages
            // ihbV2.packages
            // {
              inherit esphome bean;
            };

          checks = import ./nix/checks.nix {
            inherit
              pkgs
              lib
              self
              treefmt
              pythonDev
              esphomeUnwrapped
              bean
              cliSrc
              pythonFiles
              ;
            imxrtZephyrEnv = imxrt.zephyrEnv;
          };

          apps = {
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
          };

          devShells.zephyr-imxrt = imxrt.zephyrShell;

          devShells.default = import ./nix/shell.nix {
            inherit
              pkgs
              esphome
              clangd
              sdl2
              nixGL
              treefmt
              validateConfigs
              pythonDev
              bean
              ;
            esphomeImxrt = imxrt.packages.esphome-imxrt;
          };
        }
      );
    in
    lib.genAttrs [
      "formatter"
      "packages"
      "checks"
      "apps"
      "devShells"
    ] (output: lib.mapAttrs (_: outputs: outputs.${output}) perSystem);
}
