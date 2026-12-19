{
  pkgs,
  lib,
  nixgl,
  esphome,
  esphomeUnwrapped,
  sdl2,
}:
let
  python = pkgs.python3;
  nixGL =
    lib.optional pkgs.stdenv.hostPlatform.isLinux
      nixgl.packages.${pkgs.stdenv.hostPlatform.system}.nixGLIntel;

  pythonFiles = lib.fileset.fileFilter (file: file.hasExt "py");

  cliSrc = lib.fileset.toSource {
    root = ../cli;
    fileset = lib.fileset.unions [
      ../cli/pyproject.toml
      ../cli/bean/voxel_cloud/static
      (pythonFiles ../cli)
    ];
  };

  pythonDev = python.withPackages (ps: [
    ps.aioesphomeapi
    ps.aiohttp
    ps.cbor2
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
      python.pkgs.cbor2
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
in
{
  inherit
    bean
    pythonDev
    pythonFiles
    cliSrc
    nixGL
    ;
}
