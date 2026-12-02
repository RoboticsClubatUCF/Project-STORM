# Project STORM — NixOS & Colmena Deployment

Architecture and deployment specifications for the NVIDIA Jetson Orin Nano rover computer running NixOS, Jetpack-NixOS, and ROS 2 Jazzy.

## Target Hardware & Network

| Parameter | Value |
| :--- | :--- |
| **Device** | NVIDIA Jetson Orin Nano (8 GB Developer Kit) |
| **SoM / Carrier** | `orin-nano`, Super mode (`p3767_0003`), `devkit` carrier board |
| **Architecture** | `aarch64-linux` |
| **Storage** | NVMe SSD (`/dev/nvme0n1`), GPT partition table managed by Disko |
| **Network Hostname** | `curiosity` |
| **IP Address** | `192.168.1.64/24` (static on `eth0`, gateway `192.168.1.1`) |
| **CAN Interface** | `can0` (SocketCAN, 1,000,000 bps) |

## Flake & Colmena Setup

- **Hive Configuration**: Defined in `flake.nix` under `outputs.colmena` targeting node `curiosity`.
- **Host-Side Build**: `deployment.buildOnTarget = false` is configured so your workstation compiles and substitutes the complete system closure using its internet connection, then transfers store paths over SSH (`192.168.1.64`). The Jetson requires zero internet access. After initial provisioning with `nixos-anywhere`, base dependencies already exist in the Jetson's `/nix/store`, meaning subsequent Colmena deploys only transfer the small diff of modified packages.
- **Host Architecture Support**: `flake.nix` declares `extra-platforms = [ "aarch64-linux" ]` in `nixConfig`. On an `x86_64` workstation, QEMU binfmt support is required to build un-cached `aarch64` packages:
  - Ubuntu / Debian: `sudo apt-get install -y qemu-user-static binfmt-support`
  - NixOS: `boot.binfmt.emulatedSystems = [ "aarch64-linux" ];`
- **Binary Substituters**: Configured in `nixConfig` for both ROS and Jetpack binaries:
  - `https://ros.cachix.org`
  - `https://jetpack-nixos.cachix.org`
- **Colmena Meta Nixpkgs**: `colmena.meta.nixpkgs` is configured with `system = "aarch64-linux"`, `config.cudaSupport = true`, and `config.cudaCapabilities = [ "8.7" ]` to satisfy JetPack Orin SoC userspace requirements.
- **Deployment Modules**: `colmena.nixosModules.deploymentOptions` is imported on the standalone `nixosConfigurations.curiosity` output so the configuration evaluates cleanly under Colmena as well as standard tools (`nixos-rebuild`, `nixos-anywhere`).
### Deployment Commands

```bash
# Deploy changes to the rover via Colmena:
colmena apply --on curiosity

# Initial provisioning / remote flash over SSH:
export DEPLOY_HOST="192.168.1.64"
bash remote-flash.sh
```

## Systemd ROS Bringup Architecture

The rover stack uses two dedicated systemd services configured in `os/services.nix`:

### 1. `can0-bringup.service`
- **Type**: `oneshot`
- **Order**: Runs before `ros-bringup.service`.
- **Function**: Configures SocketCAN link bitrate to 1 Mbps and brings interface `can0` up on boot:
  ```bash
  ip link set can0 type can bitrate 1000000
  ip link set can0 up
  ```

### 2. `ros-bringup.service`
- **User & Groups**: Runs under dedicated system user `ros:ros` with supplementary groups `dialout` (serial devices) and `video` (cameras).
- **Linux Capabilities**: Grants `CAP_NET_RAW` via `AmbientCapabilities` and `CapabilityBoundingSet` to allow opening `AF_CAN` raw sockets without root permissions.
- **Environment & Path**: Sets `path = [ rosEnv ]` for binary lookup and exports `AMENT_PREFIX_PATH`, `PYTHONPATH`, `ROS_DOMAIN_ID=42`, and `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`.
- **Execution Command**:
  ```bash
  ros2 launch storm_bringup robot.launch.py hardware:=can can_interface:=can0 navigation:=false
  ```
- **Lifecycle & Shutdown**: Configured with `KillSignal = "SIGINT"` and `TimeoutStopSec = 15` to ensure ROS 2 lifecycle nodes terminate cleanly and send zero-velocity commands before shutdown.

## Networking & Firewall

- **Trusted Interface**: `eth0` is added to `networking.firewall.trustedInterfaces`. This permits ROS 2 DDS UDP discovery multicast (port `7400`+) and ephemeral unicast UDP streams between the rover and operator workstations.
- **TCP Ports**: Ports `22` (SSH), `8080`, and `8765` (STORM dashboard / WebRTC) are exposed.

## Summary of Configuration Changes

1. **Colmena Hive**: Exported `outputs.colmena` with `curiosity` node; replaced placeholder container templates.
2. **Driver Isolation**: Dropped desktop PCIe `hardware.nvidia` and `services.xserver.videoDrivers` to prevent conflicts with Tegra L4T kernel modules.
3. **Container GPU**: Switched to `hardware.nvidia-container-toolkit.enable = true`.
4. **Services Module**: Fixed broken relative imports, populated `rosEnv` with all required ROS packages, and switched from simulation launch (`simulation.launch.py`) to physical robot bringup (`robot.launch.py`).
