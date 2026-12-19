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

      perSystem = lib.genAttrs systems (
        system:
        let
          pkgs = nixpkgs.legacyPackages.${system};
          esphomePkgs = import ./nix/esphome.nix { inherit pkgs lib; };
          inherit (esphomePkgs)
            sdl2
            esphomeUnwrapped
            esphome
            clangd
            validateConfigs
            ;
          beanPkgs = import ./nix/bean.nix {
            inherit
              pkgs
              lib
              nixgl
              esphome
              esphomeUnwrapped
              sdl2
              ;
          };
          inherit (beanPkgs) bean pythonDev nixGL;
          ihbV2 = import ./nix/ihb-v2.nix { inherit pkgs lib esphome; };
          treefmt = treefmt-nix.lib.evalModule pkgs ./treefmt.nix;
        in
        {
          inherit
            esphome
            bean
            treefmt
            validateConfigs
            ;
          ihbV2Packages = ihbV2.packages;
          imxrtZephyrShell = ihbV2.zephyrShell;
          checks = import ./nix/checks.nix {
            inherit
              pkgs
              lib
              self
              treefmt
              pythonDev
              esphomeUnwrapped
              bean
              ;
            inherit (beanPkgs) cliSrc pythonFiles;
          };
          defaultShell = import ./nix/shell.nix {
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
            esphomeImxrt = ihbV2.packages.esphome-imxrt;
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
          ihbV2Packages,
          ...
        }:
        ihbV2Packages
        // {
          inherit esphome bean;
        }
      );

      checks = forSystems ({ checks, ... }: checks);

      apps = forSystems (
        { validateConfigs, bean, ... }:
        {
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
        { defaultShell, imxrtZephyrShell, ... }:
        {
          zephyr-imxrt = imxrtZephyrShell;
          default = defaultShell;
        }
      );
    };
}
