#!/usr/bin/env python3
import ipaddress
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

# The Limbic <-> Neo direct crossover-Ethernet link. A host is treated as
# "on the robot" only if it owns one of these exact addresses; otherwise DDS
# falls back to loopback. Order matters: index 0 = Limbic, index 1 = Neo.
CROSSOVER_PEERS = ('192.168.10.1', '192.168.10.2')

# CycloneDDS config is assembled at runtime (see _cyclonedds_uri):
#   - sim, or any dev box not on the crossover link -> loopback (local-only).
#   - real Limbic/Neo hardware -> peer-to-peer config bound to the crossover
#     interface, multicast off (no switch/router on that link).
# Set DDS_INTERFACE in .env to force the peer-to-peer config onto a named
# interface (see docs/network-setup.md).


class DevkitManager:
    def __init__(self):
        self.image_name = 'sowbot:jazzy'
        self.container_name = 'sowbot_runtime'
        self.root_dir = Path(__file__).parent.resolve()
        signal.signal(signal.SIGINT, self._handle_exit)

    def _log(self, msg: str, level: str = "INFO"):
        print(f"[{time.strftime('%H:%M:%S')}] [{level}] {msg}")

    def _handle_exit(self, signum, frame):
        self._log("Shutdown signal received. Stopping container...", "WARN")
        subprocess.run(['docker', 'stop', self.container_name], capture_output=True, check= False)
        sys.exit(0)

    def pull_caatinga(self):
        """git pull caatingarobotics inside the running container, then
        colcon rebuild only the caatinga packages. No image rebuild needed
        because the workspace uses --symlink-install; pure Python changes
        are live immediately, but a colcon pass is still needed for new
        entry points or any C++ changes."""
        CAATINGA_PKGS = [
            'caatinga_nav',
            'caatinga_vision',
            'sowbot_row_follow',
        ]
        script = (
            "set -e && "
            "cd /workspace/src/caatingarobotics && git pull && "
            "source /opt/ros/jazzy/setup.bash && "
            "source /workspace/install/setup.bash && "
            f"colcon build --symlink-install "
            f"--packages-select {' '.join(CAATINGA_PKGS)}"
        )
        self._log("Pulling caatingarobotics and rebuilding packages...")
        result = subprocess.run(
            ['docker', 'exec', '-it', self.container_name, 'bash', '-c', script], check=False
        )
        if result.returncode != 0:
            self._log("pull-caatinga failed.", "ERROR")
            sys.exit(1)
        self._log("pull-caatinga done.")

    def build(self, full_clean: bool = False, sim: bool = False, pull_external: bool = False):
        """Builds the Docker image.

        Use the repository root as the build context and working directory.
        Set sim to include Gazebo dependencies. full_clean takes precedence
        over pull_external when both are set.

        Three modes, matched by Dockerfile cache boundaries:
          - build             : local-only. Docker cache reused for everything,
                                 including external git clones (Stage 8), as
                                 long as the Dockerfile text and EXTERNAL_CACHEBUST
                                 haven't changed. Local src/ edits only
                                 invalidate Stage 7.5 onward.
          - build +pull       : re-clones the external repos (Stage 8) via a
                                 bumped EXTERNAL_CACHEBUST build-arg, but still
                                 reuses cached apt/pip layers above it.
          - full-build        : --no-cache. Drops everything, rebuilds from
                                 scratch (also implies a fresh external pull,
                                 since nothing is cached).

        Raise SystemExit(1) if Docker reports a build failure. Errors starting
        the build process propagate.
        """
        build_cmd = ['docker', 'build', '-t', self.image_name, '-f', 'docker/Dockerfile', '.']

        if full_clean:
            self._log("Full rebuild requested: Purging Docker cache...", "WARN")
            build_cmd.insert(2, '--no-cache')
        elif pull_external:
            self._log("Re-pulling external repos (Stage 8) only...", "WARN")
            build_cmd += ['--build-arg', f'EXTERNAL_CACHEBUST={int(time.time())}']

        if sim:
            build_cmd += ['--build-arg', 'INSTALL_SIM=true']

        env = {**os.environ, 'DOCKER_BUILDKIT': '1'}
        if subprocess.run(build_cmd, env=env, cwd=self.root_dir, check=False).returncode != 0:
            self._log("Build failed.", "ERROR")
            sys.exit(1)

    def _get_env_config(self) -> dict[str, str]:
        env_file = self.root_dir / '.env'
        if not env_file.exists():
            return {}
        return {k.strip(): v.strip() for line in env_file.read_text().splitlines()
                if '=' in line and not line.startswith('#') for k, v in [line.split('=', 1)]}

    def _find_ublox_interfaces(self) -> list[str]:
        """Returns sysfs interface names for bound ublox cdc_acm devices."""
        ifaces = []
        cdc_path = Path('/sys/bus/usb/drivers/cdc_acm')
        if not cdc_path.exists():
            return ifaces
        for entry in cdc_path.iterdir():
            if not entry.is_symlink():
                continue
            vendor_file = entry / 'device' / 'idVendor'
            if not vendor_file.exists():
                parts = entry.name.split(':')
                if len(parts) == 2:
                    vendor_file = Path(f'/sys/bus/usb/devices/{parts[0]}/idVendor')
            try:
                if vendor_file.exists() and vendor_file.read_text().strip() == '1546':
                    ifaces.append(entry.name)
            except Exception:
                # Best-effort hardware probe; an unreadable entry just means "not found".
                pass
        return ifaces

    def _cdc_acm_bind(self, ifaces: list[str]):
        for iface in ifaces:
            subprocess.run(
                ['sudo', 'sh', '-c', f'echo "{iface}" > /sys/bus/usb/drivers/cdc_acm/bind'],
                stderr=subprocess.DEVNULL, check=False)

    def _cdc_acm_unbind(self, ifaces: list[str]):
        for iface in ifaces:
            subprocess.run(
                ['sudo', 'sh', '-c', f'echo "{iface}" > /sys/bus/usb/drivers/cdc_acm/unbind'],
                stderr=subprocess.DEVNULL, check=False)

    def _usb_reset_f9p(self, usb_path: str):
        """Hard-resets F9P to clear stale libusb state."""
        if not usb_path or usb_path == 'virtual':
            return
        if subprocess.run(['which', 'usbreset'], capture_output=True, check=False).returncode != 0:
            self._log("usbreset not found. Install with: sudo apt install usbutils", "WARN")
            return
        self._log(f"USB reset of F9P at {usb_path}...")
        result = subprocess.run(['sudo', 'usbreset', usb_path], capture_output=True, text=True, check=False)
        if result.returncode == 0:
            self._log("F9P USB reset complete.")
            time.sleep(1.0)
        else:
            self._log(f"USB reset failed: {result.stderr.strip()}", "WARN")

    def _wake_mcu(self, port: str) -> None:
        """Set the MCU serial port to 115200 baud, then send it one byte without blocking.

        The port is passed as an argument, never interpolated into a shell command.
        """
        if subprocess.run(['stty', '-F', port, '115200'], check=False).returncode != 0:
            self._log(f"stty failed on {port}; MCU not woken.", "WARN")
            return
        subprocess.Popen(['sh', '-c', 'echo s > "$1"', 'sh', port], start_new_session=True,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def _unmeasured_lever_arm(self) -> bool | None:
        """Return True if gnss.lever_arm_x/y/z in fusioncore.yaml are all zero, None if unreadable.

        Zero is the shipped placeholder: positions would be reported for the antenna, not base_link.
        Commented-out lines are ignored.
        """
        config = self.root_dir / 'src' / 'devkit_bringup' / 'config' / 'fusioncore.yaml'
        try:
            text = config.read_text()
        except OSError:
            return None
        values = {}
        for axis, raw in re.findall(r'^\s*gnss\.lever_arm_([xyz]):\s*(\S+)', text, flags=re.MULTILINE):
            try:
                values[axis] = float(raw)
            except ValueError:
                return None
        if set(values) != {'x', 'y', 'z'}:
            return None
        return all(value == 0.0 for value in values.values())

    def _check_lever_arm(self, cfg: dict[str, str]) -> None:
        """Check FusionCore lever arms, exiting with status 1 if all are zero without the cfg override.

        Unreadable values only produce a warning. Set ALLOW_UNMEASURED_LEVER_ARM=1
        in cfg to allow the zero placeholder values.
        """
        unmeasured = self._unmeasured_lever_arm()
        if unmeasured is None:
            self._log("Could not read gnss.lever_arm_x/y/z from fusioncore.yaml: lever arms not checked.", "WARN")
        elif unmeasured and cfg.get('ALLOW_UNMEASURED_LEVER_ARM') != '1':
            self._log("Hardware mode, but gnss.lever_arm_x/y/z in fusioncore.yaml are still zero. Measure the "
                      "antenna offset from base_link and set them, or set ALLOW_UNMEASURED_LEVER_ARM=1 in .env "
                      "for bench work. Do not quote positioning accuracy until they are measured.", "ERROR")
            sys.exit(1)
        elif unmeasured:
            self._log("ALLOW_UNMEASURED_LEVER_ARM=1: running with zero antenna lever arms.", "WARN")

    def _unconfirmed_settings(self) -> list[str]:
        """Return config lines in sowbot_monitor.yaml still marked `TODO: CONFIRM`."""
        config = self.root_dir / 'src' / 'devkit_bringup' / 'config' / 'sowbot_monitor.yaml'
        try:
            lines = config.read_text().splitlines()
        except OSError:
            return []
        return [line.strip() for line in lines if 'TODO: CONFIRM' in line]

    def _find_crossover_interface(self) -> str:
        """Returns the interface that owns a CROSSOVER_PEERS address, else None.

        This is how we tell a real robot host from a dev box: the peer-to-peer
        DDS config only functions for a host whose own IP is in the peer list.
        """
        try:
            result = subprocess.run(['ip', '-4', '-o', 'addr', 'show'],
                                    capture_output=True, text=True, check=False)
            if result.returncode != 0:
                return None
            for line in result.stdout.splitlines():
                # e.g. "3: end0    inet 192.168.10.1/24 brd ... scope global end0"
                parts = line.split()
                if len(parts) >= 4 and parts[2] == 'inet':
                    if parts[3].split('/')[0] in CROSSOVER_PEERS:
                        return parts[1]
        except Exception:
            # Best-effort hardware probe; an unreadable entry just means "not found".
            pass
        return None

    def _loopback_dds_uri(self) -> str:
        """Single-host DDS config: discovery over loopback multicast.

        Always valid — every node runs in one container, so loopback reaches
        all of them and needs no real network interface.
        """
        return (
            "<CycloneDDS><Domain><General><Interfaces>"
            "<NetworkInterface name=\"lo\" priority=\"default\" multicast=\"true\"/>"
            "</Interfaces></General><Discovery>"
            "<MaxAutoParticipantIndex>200</MaxAutoParticipantIndex>"
            "<ParticipantIndex>auto</ParticipantIndex>"
            "</Discovery></Domain></CycloneDDS>"
        )

    def _crossover_dds_uri(self, iface: str) -> str:
        """Peer-to-peer DDS config bound to the Limbic<->Neo crossover link.

        Multicast disabled; explicit peer list so discovery works without a
        router or switch on the direct Ethernet link.
        """
        peers = "".join(f"<Peer address=\"{ip}\"/>" for ip in CROSSOVER_PEERS)
        return (
            "<CycloneDDS><Domain><General><Interfaces>"
            f"<NetworkInterface name=\"{iface}\" priority=\"default\" multicast=\"false\"/>"
            "</Interfaces></General><Discovery>"
            "<MaxAutoParticipantIndex>200</MaxAutoParticipantIndex>"
            "<ParticipantIndex>auto</ParticipantIndex>"
            f"<Peers>{peers}</Peers>"
            "</Discovery></Domain></CycloneDDS>"
        )

    def _cyclonedds_uri(self, cfg: dict[str, str], is_sim: bool) -> str:
        """Picks the right CycloneDDS config for where we're actually running."""
        if is_sim:
            self._log("Sim mode: CycloneDDS on loopback (local-only DDS).")
            return self._loopback_dds_uri()

        override = (cfg.get('DDS_INTERFACE') or '').strip()
        if override:
            self._log(f"DDS_INTERFACE override: peer-to-peer DDS on '{override}'.")
            return self._crossover_dds_uri(override)

        iface = self._find_crossover_interface()
        if iface:
            self._log(f"Crossover link found on '{iface}': peer-to-peer DDS.")
            return self._crossover_dds_uri(iface)

        self._log("Not on the 192.168.10.0/24 crossover link; "
                  "CycloneDDS falling back to loopback (local-only DDS).", "WARN")
        return self._loopback_dds_uri()

    def _gpu_render_flags(self) -> list[str]:
        # NVIDIA: --gpus. Intel/AMD: /dev/dri (mounted via /dev). Else llvmpipe.
        if shutil.which('nvidia-smi') and subprocess.run(
                ['nvidia-smi'], capture_output=True, check=False).returncode == 0:
            self._log("NVIDIA GPU — hardware rendering.", "INFO")
            return ['--gpus', 'all',
                    '--env', 'NVIDIA_VISIBLE_DEVICES=all',
                    '--env', 'NVIDIA_DRIVER_CAPABILITIES=all',
                    '--env', '__GLX_VENDOR_LIBRARY_NAME=nvidia']
        if list(Path('/dev/dri').glob('renderD*')):
            self._log("Intel/AMD GPU (/dev/dri) — hardware rendering.", "INFO")
            return []
        self._log("No GPU — software rendering (llvmpipe).", "WARN")
        return ['--env', 'GALLIUM_DRIVER=llvmpipe',
                '--env', 'MESA_LOADER_DRIVER_OVERRIDE=llvmpipe']

    def _base_docker_cmd(self, env_file: Path, cyclonedds_uri: str,
                         extra_flags: list[str] | None = None) -> list[str]:
        """Common docker run flags shared by all launch modes.

        extra_flags lets a mode add its own volumes/env vars (e.g. limbic-only
        sim mounts) before the image name.
        """
        # -it requires both stdin and stdout to be a real TTY; fall back to -i
        # so non-interactive invocations (cron, CI, piped) don't hard-fail.
        interactive_flags = ['-it'] if sys.stdin.isatty() and sys.stdout.isatty() else ['-i']
        env_cfg = self._get_env_config()
        driver_ui_port = env_cfg.get('DEVKIT_DRIVER_UI_PORT', '8090')
        tools_host = self._tools_bind_host(env_cfg)

        cmd = [
            'docker', 'run', *interactive_flags, '--rm', '--name', self.container_name,
            # Dashboard and camera stream: reachable from the network. The dashboard
            # needs SOWBOT_UI_PASSWORD on hardware (see run()).
            '-p', '80:80',
            '-p', '8081:8081',
            '-p', f'{driver_ui_port}:{driver_ui_port}',
            # Diagnostic and remote-desktop tools have no authentication: loopback unless
            # TOOLS_BIND in .env names another address.
            '-p', f'{tools_host}:8080:8080',
            '-p', '127.0.0.1:6081:6081',
            '-p', f'{tools_host}:8765:8765',
            '-p', f'{tools_host}:6080:6080',
            '-p', f'{tools_host}:8734:8734',
            '-p', f'{tools_host}:8888:8888',
            '--privileged',
            # The ports above are published on the host's loopback (or TOOLS_BIND), and Docker forwards
            # them to the container's own address, not its loopback. The Medkit gateway therefore has to
            # listen on all container interfaces; the host-side bind above is what limits exposure.
            '--env', 'MEDKIT_SERVER_HOST=0.0.0.0',
            '--env', 'RMW_IMPLEMENTATION=rmw_cyclonedds_cpp',
            '--env', 'PYTHONPATH=/root/.lizard:/workspace/install/lib/python3.12/site-packages',
            '--env', f'DISPLAY={os.environ.get("DISPLAY", ":0")}',
            '--env', 'QT_X11_NO_MITSHM=1',
            *self._gpu_render_flags(),
            '--env', f'CYCLONEDDS_URI={cyclonedds_uri}',
            '--env', 'GZ_SIM_RESOURCE_PATH=/workspace/models:/workspace/install/virtual_maize_field/share/virtual_maize_field/models',
            '-v', '/tmp/.X11-unix:/tmp/.X11-unix:rw',
            '--env-file', str(env_file) if env_file.exists() else '/dev/null',
            '-v', '/dev:/dev',
            '-v', f'{self.root_dir}/maps:/workspace/maps',
            # Imported soil assets (textures) persist on the host so they
            # survive image rebuilds. topo_to_forest3d stages them into
            # models/ground/texture at world-rebuild time.
            '-v', f'{self.root_dir}/uploads:/workspace/uploads',
        ]
        # Live-mount the devkit source packages (the exact dirs the Dockerfile
        # COPYs). The image builds with colcon --symlink-install, so install/
        # symlinks resolve to these — Python/launch/world edits go live on the
        # next container restart with no rebuild (C++/new entry points still
        # need `colcon build --symlink-install --packages-select <pkg>` inside
        # the container). NOT a blanket src/ mount: externals (ublox_dgnss,
        # ros2graph_explorer, F2C) are git-cloned at build time and would be
        # shadowed by empty/host dirs.
        for pkg in ('devkit_driver', 'devkit_bringup',
                    'devkit_ui', 'devkit_simulation', 'devkit_mavlink_bridge'):
            src = self.root_dir / 'src' / pkg
            if src.is_dir():
                cmd += ['-v', f'{src}:/workspace/src/{pkg}']
        # Live-mount the static Forest3D asset categories so model.sdf/mesh edits
        # (scales, swaps) go live on relaunch with no image rebuild. Only crop/
        # and weed/ — NOT all of models/: ground/ is generated into the image at
        # world-build time, and bind-mounting it would write the generated
        # terrain back into the repo. Read-only since these are pure assets.
        for cat in ('crop', 'weed'):
            asset = self.root_dir / 'docker' / 'forest3d-models' / cat
            if asset.is_dir():
                cmd += ['-v', f'{asset}:/workspace/models/{cat}:rw']
        if extra_flags:
            cmd += extra_flags
        cmd += [self.image_name, 'bash', '-c']
        return cmd

    def _tools_bind_host(self, cfg: dict[str, str]) -> str:
        """Address the unauthenticated tool ports bind to: TOOLS_BIND from .env, else loopback."""
        value = (cfg.get('TOOLS_BIND') or '').strip()
        if not value:
            return '127.0.0.1'
        try:
            return str(ipaddress.ip_address(value))
        except ValueError:
            self._log(f"TOOLS_BIND={value!r} is not an IP address; binding tool ports to 127.0.0.1.", "WARN")
            return '127.0.0.1'

    def _ros_source(self) -> str:
        """ROS sourcing preamble — used by all modes."""
        return (
            "source /opt/ros/jazzy/setup.bash && "
            "if [ -f /workspace/install/setup.bash ]; then source /workspace/install/setup.bash; fi"
        )

    def run(self, extra_args: list[str]):
        """Run the limbic ROS 2 stack within Docker, waiting for it to exit.

        Arguments beginning with --sim, or FORCE_SIM=1 in .env or the process
        environment, select simulation even with detected hardware. Otherwise,
        simulation is selected only when both rover and MCU ports are 'virtual'
        and MAVLINK_ENDPOINT is empty.
        Forward extra_args to ros2 launch after removing --sim-prefixed entries.

        Hardware detection may regenerate .env and rebind USB interfaces even
        when simulation is forced. Simulation prepares the world and topology;
        hardware mode attempts to reset the receiver and wake an available MCU.

        Raise SystemExit(1) for a placeholder MAVLINK_ENDPOINT, even in simulation.
        In hardware mode, also exit if the dashboard has no password or, without
        a MAVLink endpoint, all FusionCore antenna lever arms are zero, unless the
        corresponding .env override allows it. Unreadable lever arms do not block
        startup; a MAVLink endpoint skips the FusionCore lever-arm check.

        Errors reading .env or starting Docker propagate. A failed fixusb.py
        invocation raises CalledProcessError. A nonzero Docker exit status does
        not raise or become a return value.
        """
        env_file = self.root_dir / '.env'
        usb_devices_path = Path('/sys/bus/usb/devices')
        has_usb_hardware = usb_devices_path.exists()

        if not has_usb_hardware:
            self._log("No USB hardware detected. Skipping hardware detection.", "WARN")

        if has_usb_hardware and (self.root_dir / 'tools' / 'fixusb.py').exists():
            # Prep for fixusb.py: bind so it can detect serial ports
            bound_before = self._find_ublox_interfaces()
            if not bound_before:
                ublox_ifaces = []
                for dev in usb_devices_path.iterdir():
                    try:
                        if (dev / 'idVendor').read_text().strip() == '1546':
                            ublox_ifaces = [f'{dev.name}:1.0', f'{dev.name}:1.1']
                            break
                    except Exception:
                        # Best-effort hardware probe; an unreadable entry just means "not found".
                        pass
                if ublox_ifaces:
                    self._log("Binding cdc_acm for GPS detection...")
                    self._cdc_acm_bind(ublox_ifaces)

            subprocess.run(['sudo', 'python3', str(self.root_dir / 'tools' / 'fixusb.py')],
                           cwd=self.root_dir, check=True)

            # Restore ownership of .env to the actual user
            real_user = os.environ.get('SUDO_USER') or os.environ.get('USER') or os.getlogin()
            if env_file.exists():
                subprocess.run(['sudo', 'chown', f'{real_user}:', str(env_file)], capture_output=True, check=False)
                self._log(f"Restored {env_file.name} ownership to {real_user}")

            # Unbind so ublox_dgnss can claim the device via libusb
            ifaces_to_unbind = self._find_ublox_interfaces()
            if ifaces_to_unbind:
                self._log("Unbinding cdc_acm for libusb access...")
                self._cdc_acm_unbind(ifaces_to_unbind)
                time.sleep(0.5)

        cfg = self._get_env_config()
        r_port = cfg.get('GPS_PORT_ROVER', 'virtual')
        mcu_port = cfg.get('MCU_PORT', 'virtual')
        # ArduPilot path: the flight controller carries the GNSS receivers and EKF3, so the SBC
        # sees no rover port or MCU. MAVLINK_ENDPOINT is what marks this as real hardware.
        mavlink_endpoint = cfg.get('MAVLINK_ENDPOINT', '').strip()
        if mavlink_endpoint.upper() == 'TODO_SERIAL_DEVICE_HERE':
            self._log("MAVLINK_ENDPOINT is still the placeholder TODO_SERIAL_DEVICE_HERE. Set it to the flight "
                      "controller's serial device or connection string, or leave it empty.", "ERROR")
            sys.exit(1)
        # A detected GPS used to silently flip us out of sim, leaving a sim
        # field with a real-GPS-anchored base_link 27 km off the costmap and
        # no fake_nav2_server (so no virtual robot rendered). FORCE_SIM keeps
        # the sim backend regardless of attached hardware.
        force_sim = any(a.startswith('--sim') for a in extra_args) \
            or cfg.get('FORCE_SIM') == '1' \
            or os.environ.get('FORCE_SIM') == '1'
        no_hardware = r_port == 'virtual' and mcu_port == 'virtual' and not mavlink_endpoint
        is_sim = 'true' if (force_sim or no_hardware) else 'false'
        if force_sim and not no_hardware:
            self._log(
                f"FORCE_SIM/--sim is active: detected hardware (rover={r_port}, "
                f"mcu={mcu_port}, mavlink={mavlink_endpoint or 'none'}) will be IGNORED "
                "and the stack starts in sim. "
                "Remove FORCE_SIM from .env to drive the real robot.", "WARN")

        # Survey origin for the topo map datum. In real-GPS runs this MUST match
        # fusioncore's GNSS reference origin, or the field frame and base_link
        # will disagree by the lat/lon offset. Defaults to Field 27's location
        # (matching ui_node.py's _FAKE_GPS_LAT/LON fake-GPS shim, its leaflet
        # defaults, and test_contour_planning.py's --anchor-lat/lon) rather
        # than (0, 0) — see ui_node.py's shim comment: a mismatch above ~53m
        # between that shim and this map's back-solved origin trips
        # FusionCore's outlier gate and silently rejects every subsequent
        # real GPS fix for the rest of the run. Keep these in lockstep.
        datum_lat = cfg.get('FIELD_DATUM_LAT', '48.0046000')
        datum_lon = cfg.get('FIELD_DATUM_LON', '3.6644000')
        # Altitude is NOT part of the lockstep requirement above: 2.318m is
        # Field 27's real surveyed elevation, while ui_node.py's
        # _FAKE_GPS_ALT (40.0) is an arbitrary sim-only placeholder.
        # FusionCore's outlier gate referenced above only checks horizontal
        # (lat/lon) offset, so this mismatch is intentional, not drift.
        datum_alt = cfg.get('FIELD_DATUM_ALT', '2.318')

        if is_sim == 'false' and not cfg.get('SOWBOT_UI_PASSWORD') and cfg.get('SOWBOT_UI_ALLOW_OPEN') != '1':
            self._log("Hardware mode, but SOWBOT_UI_PASSWORD is not set in .env: the dashboard joystick "
                      "and soft e-stop would accept any client on the network. Set a password, or set "
                      "SOWBOT_UI_ALLOW_OPEN=1 to accept that on a private network.", "ERROR")
            sys.exit(1)

        if is_sim == 'false':
            if mavlink_endpoint:
                self._log("MAVLINK_ENDPOINT is set: the ArduPilot EKF3 localises and FusionCore is not launched, "
                          "so the fusioncore.yaml lever-arm check is skipped. Set the antenna offsets on the "
                          "flight controller (GPS_MB1_OFS_X/Y/Z) before quoting positioning accuracy.", "WARN")
            else:
                self._check_lever_arm(cfg)
            for line in self._unconfirmed_settings():
                self._log(f"Unconfirmed setting in sowbot_monitor.yaml: {line}", "WARN")

        # --sim is our own flag; don't forward it to ros2 launch.
        # Use startswith so variants like --sim, --sim., --sim=true all match.
        extra_args = [a for a in extra_args if not a.startswith('--sim')]

        if is_sim == 'false':
            self._usb_reset_f9p(cfg.get('GPS_USB_PATH_ROVER', 'virtual'))
            if Path(mcu_port).exists():
                self._log(f"Waking MCU on {mcu_port}")
                self._wake_mcu(mcu_port)

        # World + topo generation is sim-only. On real hardware you want your
        # surveyed field map, not a freshly generated maize sim that would
        # overwrite it.
        # World + topo generation is sim-only. Direction: topo map is the
        # source of truth, the Gazebo world is derived from it (plants studded
        # in the inter-row gaps of the saved R*_IN/OUT nodes). On first boot
        # there's no authored map yet, so we bootstrap the node positions from
        # a vmf gt_map.csv via get_maize_topo.py, then build maize.world FROM
        # that map with the forest3d pipeline (topo_to_forest3d.py). The vmf
        # generated.world is no longer launched, so we no longer symlink it.
        world_gen = (
            # Map bootstrap: ensure a topo map exists (unchanged — still only
            # runs once, on first-ever boot).
            #
            # spawn_pose.txt MUST also exist before sim_nav.launch.py starts
            # below, because sim_nav.launch.py runs at container boot and
            # publishes the map->odom static transform from it immediately
            # (see sim_nav.launch.py's _read_spawn_xy()). worldgen.sh is what
            # writes spawn_pose.txt (via topo_to_forest3d.py), but it was
            # previously only invoked from sowbot_sim.launch.py's world_gen
            # step, which only runs when the user later presses Launch Sim.
            # That left a window — every fresh boot — where sim_nav.launch.py
            # read a nonexistent spawn_pose.txt, fell back to (0,0), and
            # published an identity map->odom: the robot's believed map-frame
            # position was then off by the entire real spawn offset until the
            # user pressed Launch Sim and fix_map_to_odom (sowbot_sim.launch.py)
            # got around to correcting it 30-45s later.
            #
            # The Gazebo world is NOT built here. It is built on a user button
            # press: Launch Sim (sowbot_sim.launch.py world_gen step) or the UI
            # Rebuild button. Building it at boot failed on any map larger than
            # the uploaded ground mesh and, being chained with &&, stopped the
            # nav stack from starting. Until Launch Sim runs, spawn_pose.txt may
            # be absent, so sim_nav.launch.py publishes an identity map->odom;
            # sowbot_sim.launch.py's fix_map_to_odom corrects it after world-gen.
            "([ -f /workspace/maps/maize_map ] || ("
            "ros2 run virtual_maize_field generate_world fre22_task_navigation_mini 2>/dev/null && "
            "python3 /workspace/get_maize_topo.py "
            "--csv /root/.ros/virtual_maize_field/gt_map.csv "
            f"--out /workspace/maps/maize_map --name maize_map --rows 6 "
            f"--lat {datum_lat} --lon {datum_lon} --alt {datum_alt})) && "
            "echo '[world] map ready' && "
        ) if is_sim == 'true' else ""

        # In sim mode launch sowbot_sim (real Nav2 + topo nav + UI) instead of
        # devkit.launch.py.  fake_nav2_server is intentionally not copied — it
        # must not run alongside Gazebo or it steals /navigate_to_pose goals
        # before real Nav2 can handle them.
        if is_sim == 'true':
            # sim_nav.launch.py starts topo nav + Nav2 + UI but NOT Gazebo.
            # Gazebo is started by the user from the UI Sim tab, which runs
            # sowbot_sim.launch.py.  Separating them prevents a duplicate Gazebo
            # instance on container boot and lets the user restart Gazebo without
            # tearing down the nav stack.
            nav_launch_cmd = (
                "ros2 launch devkit_bringup sim_nav.launch.py "
                + " ".join(extra_args)
            )
        else:
            nav_launch_cmd = (
                f"ros2 launch devkit_bringup devkit.launch.py "
                f"sim:={is_sim} rover_port:={r_port} mcu_port:={mcu_port} "
                + " ".join(extra_args)
            )

        ros_command = (
            f"{self._ros_source()} && "
            + world_gen
            + nav_launch_cmd
        )

        if shutil.which('xhost'):
            subprocess.run(['xhost', '+local:docker'], capture_output=True, check=False)
        (self.root_dir / 'maps').mkdir(exist_ok=True)

        # Limbic-only flags: topological map env + get_maize_topo.py mount.
        limbic_flags = [
            '--env', 'TMAP2_FILE=/workspace/maps/maize_map',
            '-v', f'{self.root_dir}/worldgen/get_maize_topo.py:/workspace/get_maize_topo.py:ro',
            '-v', f'{self.root_dir}/worldgen/topo_to_forest3d.py:/workspace/topo_to_forest3d.py:ro',
            # Shared world generator (cache + generation) used by both the
            # Launch Sim button and the UI Rebuild button.
            '-v', f'{self.root_dir}/worldgen/worldgen.sh:/workspace/worldgen.sh:ro',
        ]
        cyclonedds_uri = self._cyclonedds_uri(cfg, is_sim == 'true')
        docker_cmd = [*self._base_docker_cmd(env_file, cyclonedds_uri, limbic_flags), ros_command]

        self._log(f"Runtime active. Sim: {is_sim.upper()}")
        subprocess.run(docker_cmd, check=False)

    def run_neo(self, extra_args: list[str]):
        """Runs the Neo camera/row-follow stack within Docker.

        Intentionally minimal — no world generation, no GPS, no MCU wakeup.
        Neo only needs: source ROS, launch crop_row_nav.launch.py.
        """
        env_file = self.root_dir / '.env'
        cfg = self._get_env_config()

        ros_command = (
            f"{self._ros_source()} && "
            "ros2 launch devkit_bringup neo.launch.py " +
            " ".join(extra_args)
        )

        if shutil.which('xhost'):
            subprocess.run(['xhost', '+local:docker'], capture_output=True, check=False)

        # Neo is a hardware stack: peer-to-peer DDS when on the crossover link,
        # loopback fallback when run standalone on a dev box.
        cyclonedds_uri = self._cyclonedds_uri(cfg, is_sim=False)
        docker_cmd = [*self._base_docker_cmd(env_file, cyclonedds_uri), ros_command]

        self._log("Neo runtime active.")
        subprocess.run(docker_cmd, check=False)


if __name__ == '__main__':
    manager = DevkitManager()
    action = sys.argv[1] if len(sys.argv) > 1 else 'up'
    sim = '+sim' in sys.argv
    pull_external = '+pull' in sys.argv

    if action == 'build':
        # build        -> local-only (Docker cache reused, see build() docstring)
        # build +pull  -> also re-clone external repos (Stage 8)
        # build +sim   -> combinable with either of the above
        manager.build(full_clean=False, sim=sim, pull_external=pull_external)
    elif action == 'pull-caatinga':
        manager.pull_caatinga()
    elif action == 'full-build':
        # full-build -> --no-cache, drops everything (local + external + apt/pip)
        manager.build(full_clean=True, sim=sim)
    elif action == 'neo':
        manager.run_neo(sys.argv[2:])
    elif action == 'neo-tsm':
        # Same Neo stack, Triangle Scan Method detector. detector:=tsm is
        # prepended so an explicit detector:= on the command line still wins.
        manager.run_neo(['detector:=tsm', *sys.argv[2:]])
    else:
        # 'up' or bare invocation: pass remaining args (or all argv[1:] if not 'up')
        manager.run(sys.argv[2:] if action == 'up' else sys.argv[1:])
