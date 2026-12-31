{
  inputs = {
    nix-ros-overlay.url = "github:lopsided98/nix-ros-overlay/master";
    nixpkgs.follows = "nix-ros-overlay/nixpkgs"; # IMPORTANT!!!

    jetpack.url = "github:anduril/jetpack-nixos/master";
    jetpack.inputs.nixpkgs.follows = "nix-ros-overlay/nixpkgs";

    disko.url = "github:nix-community/disko"; # was missing
    disko.inputs.nixpkgs.follows = "nixpkgs";
    nixos-facter-modules.url = "github:numtide/nixos-facter-modules";

    colmena.url = "github:nix-community/colmena";
    colmena.inputs.nixpkgs.follows = "nixpkgs";
  };

  outputs = { self, nix-ros-overlay, nixpkgs, jetpack, disko, nixos-facter-modules, colmena, ... }@inputs:
    let
      rosDistro = "jazzy";

      # Hoisted out of eachDefaultSystem so the NixOS system can use them too
      applyDistroOverlay = rosOverlay: rosPackages:
        rosPackages
        // builtins.mapAttrs (
          _: rosPkgs: if rosPkgs ? overrideScope then rosPkgs.overrideScope rosOverlay else rosPkgs
        ) rosPackages;

      rosDistroOverlays = final: prev: {
        # Keep both CUDA-free: a CUDA-enabled SuiteSparse's cholmod.h needs CUDA
        # headers, which a CPU-only Ceres build doesn't have.
        suitesparse = prev.suitesparse.override { enableCuda = false; };
        ceres-solver = prev.ceres-solver.override { cudaSupport = false; };
        rosPackages = applyDistroOverlay (rfinal: rprev:
          (import ./overlay.nix rfinal rprev) // {
            slam-toolbox = rprev.slam-toolbox.overrideAttrs (old: {
              nativeBuildInputs = (old.nativeBuildInputs or [ ])
                ++ (final.lib.optional (final.config.cudaSupport or false) final.cudaPackages.cuda_nvcc)
                ++ (final.lib.optional (final.config.cudaSupport or false) final.cudaPackages.libcublas);
            });
          }
        ) prev.rosPackages;
      };

      # Order matters: the base overlay must come first
      overlays = [
        nix-ros-overlay.overlays.default
        rosDistroOverlays
      ];

      # Colmena hive information
      curiosityModule = { config, pkgs, ... }: {
        deployment = {
          targetHost = "192.168.1.64";
          targetUser = "nixos";
          buildOnTarget = false;
        };
        imports = [
          disko.nixosModules.disko
          jetpack.nixosModules.default
          ./os/configuration.nix
          ./os/hardware-configuration.nix
          ./os/services.nix
        ];
        nixpkgs.overlays = overlays;
      };
    in
    {
      colmena = {
        meta = {
          nixpkgs = import nixpkgs {
            system = "aarch64-linux";
            # inherit overlays;
            config = {
              allowUnfree = true;
              cudaSupport = true;
              cudaCapabilities = [ "8.7" ];
            };
          };
          specialArgs = { inherit inputs; };
        };
        curiosity = curiosityModule;
      };
      colmenaHive = colmena.lib.makeHive self.outputs.colmena;

      nixosConfigurations.curiosity = nixpkgs.lib.nixosSystem {
        system = "aarch64-linux";
        modules = [
          colmena.nixosModules.deploymentOptions
          curiosityModule
        ];
      };
      nixosConfigurations.nixos = self.nixosConfigurations.curiosity;
    }
    // nix-ros-overlay.inputs.flake-utils.lib.eachDefaultSystem (system:
      let
        pkgs = import nixpkgs { inherit system overlays; };
      in {
        legacyPackages = pkgs.rosPackages;
        packages = builtins.intersectAttrs (import ./overlay.nix null null) pkgs.rosPackages.${rosDistro};
        checks = builtins.intersectAttrs (import ./overlay.nix null null) pkgs.rosPackages.${rosDistro};
        devShells.default = import ./shell.nix {
          inherit pkgs rosDistro;
          extraPkgs = { };
          extraPaths = [ pkgs.colmena ];
        };
      });

  nixConfig = {
    extra-platforms = [ "aarch64-linux" ];
    extra-substituters = [
      "https://ros.cachix.org"
      "http://100.88.115.111:8080/c/admin/storm"
    ];
    extra-trusted-public-keys = [
      "ros.cachix.org-1:dSyZxI8geDCJrwgvCOHDoAfOm5sV1wCPjBkKL+38Rvo="
      "storm:RTLiL/cOBRghdd9rDH6BDq9d2A0dJ93bUlnfdZ3xin4="
    ];
  };
}