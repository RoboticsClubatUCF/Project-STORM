{ config, lib, pkgs, ... }:
let
  rosDistro = "jazzy";
  rosPkgs = pkgs.rosPackages.${rosDistro};

  # One env with everything the nodes need at runtime
  rosEnv = rosPkgs.buildEnv {
    paths = with rosPkgs; [ ros-core my-controller my-perception my-lidar-driver ];
  };

  nodes = {
    lidar = {
      args = "launch my_lidar_driver driver.launch.py";
      groups = [ "dialout" ];
    };
    perception = {
      args = "run my_perception segmenter";
      groups = [ "video" ];
    };
    controller = {
      args = "launch my_car controller.launch.py";
      restartIfChanged = false;   # don't restart mid-drive on a deploy
    };
  };

  mkNode = name: n: lib.nameValuePair "ros-${name}" {
    description = "ROS 2 node: ${name}";
    wantedBy = [ "ros-stack.target" ];
    partOf = [ "ros-stack.target" ];
    after = [ "network.target" ];
    restartIfChanged = n.restartIfChanged or true;

    environment = {
      ROS_DOMAIN_ID = "42";
      RMW_IMPLEMENTATION = "rmw_cyclonedds_cpp";   # make sure this RMW is in rosEnv
      HOME = "/var/lib/ros/${name}";
      ROS_LOG_DIR = "/var/log/ros/${name}";
    };

    serviceConfig = {
      ExecStart = "${rosEnv}/bin/ros2 ${n.args}";
      User = "ros";
      SupplementaryGroups = n.groups or [ ];
      StateDirectory = "ros/${name}";   # writable, outside the store
      LogsDirectory = "ros/${name}";
      Restart = "on-failure";
      RestartSec = 2;
      KillSignal = "SIGINT";            # ROS 2 shuts down cleanly on SIGINT
    };
  };
in
{
  users.users.ros = { isSystemUser = true; group = "ros"; };
  users.groups.ros = { };

  systemd.targets.ros-stack = {
    description = "ROS 2 car stack";
    wantedBy = [ "multi-user.target" ];
  };

  systemd.services = lib.mapAttrs' mkNode nodes;
}