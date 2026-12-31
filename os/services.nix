{ config, lib, pkgs, ... }:
let
  rosDistro = "jazzy";
  rosPkgs = pkgs.rosPackages.${rosDistro};

  # Unified environment with runtime dependencies and nodes
  rosEnv = rosPkgs.buildEnv {
    paths = [
      # Core CLI & Launch
      rosPkgs.ros-core
      rosPkgs.ros2launch
      rosPkgs.rmw-cyclonedds-cpp

      # STORM Packages
      rosPkgs.storm-bringup
      rosPkgs.storm-control
      rosPkgs.storm-description
      rosPkgs.storm-hardware
      rosPkgs.storm-sensors
      rosPkgs.storm-navigation
      rosPkgs.storm-teleop

      # ROS 2 Control & Navigation Execution
      rosPkgs.controller-manager
      rosPkgs.diff-drive-controller
      rosPkgs.joint-state-broadcaster
      rosPkgs.robot-state-publisher
      rosPkgs.tf2-ros
    ];
  };
in
{
  # System account for rover services
  users.users.ros = {
    isSystemUser = true;
    group = "ros";
    extraGroups = [ "dialout" "video" ];
  };
  users.groups.ros = { };

  # Expose ROS environment to system interactive shells
  environment.systemPackages = [ rosEnv ];

  # Initialize SocketCAN interface before ROS node launch
  systemd.services.can0-bringup = {
    description = "SocketCAN interface can0 bringup";
    before = [ "ros-bringup.service" ];
    wantedBy = [ "multi-user.target" ];
    path = [ pkgs.iproute2 ];
    serviceConfig = {
      Type = "oneshot";
      RemainAfterExit = true;
      ExecStart = pkgs.writeShellScript "can0-up" ''
        if ip link show can0 >/dev/null 2>&1; then
          ip link set can0 type can bitrate 1000000 || true
          ip link set can0 up
        fi
      '';
      ExecStop = pkgs.writeShellScript "can0-down" ''
        if ip link show can0 >/dev/null 2>&1; then
          ip link set can0 down
        fi
      '';
    };
  };

  # Main Rover Bringup Service
  systemd.services.ros-bringup = {
    description = "STORM Rover ROS 2 Bringup Stack";
    after = [ "network.target" "can0-bringup.service" ];
    wants = [ "can0-bringup.service" ];
    wantedBy = [ "multi-user.target" ];

    #  I think this might be a better way to setup the environment for the service.
    # inherit (config.systemd.services.ros-bringup.environment)
    # ROS_DISTRO ROS_DOMAIN_ID RMW_IMPLEMENTATION
    # AMENT_PREFIX_PATH PYTHONPATH HOME ROS_LOG_DIR;
    environment = {
      ROS_DISTRO = rosDistro;
      ROS_DOMAIN_ID = "42";
      RMW_IMPLEMENTATION = "rmw_cyclonedds_cpp";
      AMENT_PREFIX_PATH = "${rosEnv}";
      PYTHONPATH = "${rosEnv}/${pkgs.python3.sitePackages}";
      HOME = "/var/lib/ros";
      ROS_LOG_DIR = "/var/log/ros";
    };
    path = [ rosEnv ];

    serviceConfig = {
      User = "ros";
      Group = "ros";
      # CAP_NET_RAW allows non-root access to AF_CAN / SocketCAN
      AmbientCapabilities = [ "CAP_NET_RAW" ];
      CapabilityBoundingSet = [ "CAP_NET_RAW" ];

      StateDirectory = "ros";
      LogsDirectory = "ros";

      # Hardware CAN bringup: switch to hardware:=mock for bench dry-runs
      ExecStart = "${rosEnv}/bin/ros2 launch storm_bringup robot.launch.py hardware:=can can_interface:=can0 navigation:=false";

      # Clean ROS 2 node shutdown sequence
      KillSignal = "SIGINT";
      TimeoutStopSec = 15;
      Restart = "on-failure";
      RestartSec = 3;
    };
  };
}
