{
  description = "Coppella sim python stuff";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-26.05";
  };

  outputs = { self, nixpkgs }:
    let
      system = "x86_64-linux";
      pkgs = nixpkgs.legacyPackages.${system};

    in {
      devShells.${system}.default = pkgs.mkShell {
        # Packages available in the shell, primarily development tools
        packages = with pkgs; [
          python313
          git
          zeromq
          libGL
          libz
          libxcb
          glib
          glibc
          stdenv.cc.cc.lib
          gcc
        ];# Expose dynamic libraries to Python packages installed via pip
        shellHook = ''
          export LD_LIBRARY_PATH="lib:${pkgs.libxcb}/lib:${pkgs.libGL}/lib:${pkgs.libz}/lib:${pkgs.stdenv.cc.cc.lib}/lib:${pkgs.zeromq}/lib:$LD_LIBRARY_PATH"
          echo "Development shell activated with patched library paths."
        '';
      };
    };
}