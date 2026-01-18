{
  description = "Self-balancing robot - ROS2 + ESP32 + Isaac Lab";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-24.05";
    flake-utils.url = "github:numtide/flake-utils";

    nix-ros-overlay = {
      url = "github:lopsided98/nix-ros-overlay/master";
      inputs.nixpkgs.follows = "nixpkgs";
    };
  };

  outputs = { self, nixpkgs, flake-utils, nix-ros-overlay }:
    let
      # Firmware shell for all systems (including macOS)
      firmwareShell = system:
        let
          pkgs = import nixpkgs { inherit system; };
        in
        pkgs.mkShell {
          name = "esp32-firmware";

          buildInputs = with pkgs; [
            python3
            python3Packages.pip
            python3Packages.pyserial
          ] ++ pkgs.lib.optionals pkgs.stdenv.isLinux [
            platformio-core
            minicom
            picocom
          ];

          shellHook = ''
            export PLATFORMIO_CORE_DIR=$PWD/.platformio
            export VENV_DIR=$PWD/.venv

            # Create and activate venv
            if [ ! -d "$VENV_DIR" ]; then
              echo "Creating Python virtual environment..."
              python3 -m venv "$VENV_DIR"
            fi
            source "$VENV_DIR/bin/activate"

            # Install platformio in venv if not available
            if ! command -v pio &> /dev/null; then
              echo "Installing PlatformIO in venv..."
              pip install platformio
            fi

            echo ""
            echo "=== ESP32 Firmware Dev Environment ==="
            echo "  cd firmware && pio run -t upload"
            echo ""
          '';
        };

      # ROS2 shell (Linux only)
      ros2Shell = system:
        let
          pkgs = import nixpkgs {
            inherit system;
            overlays = [ nix-ros-overlay.overlays.default ];
          };

          rosDistro = "humble";
          ros = pkgs.rosPackages.${rosDistro};

          rosPackages = with ros; [
            ros-core
            rclcpp
            std-msgs
            sensor-msgs
            geometry-msgs

            ament-cmake
            ament-cmake-auto

            ros2-control
            ros2-controllers
            controller-manager
            hardware-interface
            joint-state-broadcaster
            imu-sensor-broadcaster
            forward-command-controller

            robot-state-publisher
            joint-state-publisher
            xacro
            urdf

            tf2
            tf2-ros
            tf2-geometry-msgs

            imu-filter-madgwick

            rviz2
            rqt
            rqt-graph
            rqt-topic

            launch
            launch-ros

            colcon-common-extensions
          ];

          systemDeps = with pkgs; [
            cmake
            pkg-config
            ninja
            gcc
            gnumake
            onnxruntime
            python3
            python3Packages.pip
            platformio-core
            git
            gdb
            minicom
            picocom
          ];

        in
        pkgs.mkShell {
          name = "self-balancing-robot";

          buildInputs = rosPackages ++ systemDeps;

          shellHook = ''
            export ROS_DOMAIN_ID=0
            export ROS_LOCALHOST_ONLY=0
            export COLCON_HOME=$PWD/ros2_ws/.colcon
            export ONNXRUNTIME_ROOT=${pkgs.onnxruntime}
            export PLATFORMIO_CORE_DIR=$PWD/.platformio

            echo ""
            echo "=== Self-Balancing Robot Dev Environment ==="
            echo "  ROS2: ${rosDistro}"
            echo ""
            echo "Commands:"
            echo "  ROS2:    cd ros2_ws && colcon build --symlink-install"
            echo "  ESP32:   cd firmware && pio run -t upload"
            echo ""
          '';

          ROS_DISTRO = rosDistro;
        };

    in
    {
      devShells = {
        # Linux: full environment + firmware
        x86_64-linux = {
          default = ros2Shell "x86_64-linux";
          firmware = firmwareShell "x86_64-linux";
        };
        aarch64-linux = {
          default = ros2Shell "aarch64-linux";
          firmware = firmwareShell "aarch64-linux";
        };

        # macOS: firmware only
        x86_64-darwin = {
          default = firmwareShell "x86_64-darwin";
          firmware = firmwareShell "x86_64-darwin";
        };
        aarch64-darwin = {
          default = firmwareShell "aarch64-darwin";
          firmware = firmwareShell "aarch64-darwin";
        };
      };
    };
}
