{
  description = "FC6-II avionics and per-rocket profile SDK";

  inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixos-24.11";

  outputs = { self, nixpkgs }:
    let
      systems = [ "x86_64-linux" "aarch64-linux" ];
      forAll = f: builtins.listToAttrs (
        map (s: { name = s; value = f s; }) systems
      );
      profile = "${self}/rockets/s-lx";
      sdk = "${self}/sdk";
      # Rust needs LLVM; the C core is still built with gcc, never clang.
      sdkScript = pkgs: name: extra: pkgs.writeShellApplication {
        inherit name;
        runtimeInputs = with pkgs; [ gnumake gcc rustc cargo ];
        text = ''
          work="$(mktemp -d)"
          mkdir -p "$work/rockets"
          cp -r ${sdk} "$work/sdk"
          cp -r ${profile} "$work/rockets/s-lx"
          chmod -R u+w "$work"
          export RUSTFLAGS="-L native=$work/sdk/build"
          exec make -C "$work/sdk" ${extra} CC=${pkgs.gcc}/bin/gcc CARGO=${pkgs.cargo}/bin/cargo
        '';
      };
    in {
      devShells = forAll (s:
        let pkgs = import nixpkgs { system = s; }; in {
          default = pkgs.mkShell {
            name = "fc6-rockets";
            packages = with pkgs; [
              gcc
              gnumake
              pkg-config
              python3
              llvmPackages_18.llvm
              cargo
              rustc
              zlib
            ];
            env.CC = "${pkgs.gcc}/bin/gcc";
          };
        }
      );

      # CFD, physics and the Rust visualiser moved to the sibling
      # FC6-II-simulator flake. This repo only builds avionics + SDK.
      packages = forAll (s:
        let pkgs = import nixpkgs { system = s; }; in {
          slx-sdk-test = sdkScript pkgs "slx-sdk-test" "test";
          slx-sdk-validate = sdkScript pkgs "slx-sdk-validate" "validate";
          slx-sdk-solve = sdkScript pkgs "slx-sdk-solve" "solve";
          slx-sdk-simulate = sdkScript pkgs "slx-sdk-simulate" "simulate";
        }
      );

      apps = forAll (s:
        let pkgs = import nixpkgs { system = s; }; in {
          slx-sdk-test = {
            type = "app";
            program = "${self.packages.${s}.slx-sdk-test}/bin/slx-sdk-test";
          };
          slx-sdk-validate = {
            type = "app";
            program = "${self.packages.${s}.slx-sdk-validate}/bin/slx-sdk-validate";
          };
          slx-sdk-solve = {
            type = "app";
            program = "${self.packages.${s}.slx-sdk-solve}/bin/slx-sdk-solve";
          };
          slx-sdk-simulate = {
            type = "app";
            program = "${self.packages.${s}.slx-sdk-simulate}/bin/slx-sdk-simulate";
          };
        }
      );
    };
}
