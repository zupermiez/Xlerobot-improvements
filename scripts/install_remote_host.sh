#!/usr/bin/env bash
# Remote teleop: set up the ROBOT laptop (the one that stays at home with the robot).
# Run after scripts/install.sh. Safe to re-run. Every step that needs sudo or starts the
# robot asks first.
#
#   ./scripts/install_remote_host.sh            # everything, asking at each step
#   ONLY=mediamtx ./scripts/install_remote_host.sh   # one step: tailscale|mediamtx|cameras|power|service
#
# See docs/remote_teleop.md.
set -euo pipefail

WORKDIR="${XLEROBOT_WORKDIR:-$HOME/codeprojects/LEROBOT}"
LEROBOT_DIR="$WORKDIR/lerobot"
CONDA_ENV_NAME="${CONDA_ENV_NAME:-lerobot}"
TS_HOSTNAME="${XLEROBOT_TS_HOSTNAME:-xlerobot}"
CONF_DIR="$HOME/.config/xlerobot-remote"
ENV_FILE="$CONF_DIR/host.env"
UNIT="$HOME/.config/systemd/user/xlerobot-remote-host.service"

ask() { local a; read -r -p "$1 [y/N] " a; [[ "$a" =~ ^[Yy] ]]; }
want() { [ -z "${ONLY:-}" ] || [ "$ONLY" = "$1" ]; }

PY="$(conda info --base 2>/dev/null)/envs/$CONDA_ENV_NAME/bin/python"
[ -x "$PY" ] || PY="$HOME/miniforge3/envs/$CONDA_ENV_NAME/bin/python"
[ -x "$PY" ] || { echo "conda env '$CONDA_ENV_NAME' not found: run scripts/install.sh first"; exit 1; }
[ -f "$LEROBOT_DIR/examples/remote_host.py" ] || { echo "$LEROBOT_DIR/examples/remote_host.py missing: run scripts/install.sh (payload)"; exit 1; }

if want tailscale; then
  echo "==> Tailscale (private network between your two laptops, works through NAT)"
  if ! command -v tailscale >/dev/null; then
    if ask "    Tailscale isn't installed. Install it (curl https://tailscale.com/install.sh | sh)?"; then
      curl -fsSL https://tailscale.com/install.sh | sh
    fi
  fi
  if command -v tailscale >/dev/null; then
    if tailscale status >/dev/null 2>&1; then
      echo "    already logged in: $(tailscale ip -4 2>/dev/null | head -1)"
    elif ask "    Log this laptop in as '$TS_HOSTNAME' (sudo tailscale up --hostname=$TS_HOSTNAME)?"; then
      sudo tailscale up --hostname="$TS_HOSTNAME"
    fi
    echo "    In the Tailscale admin console, consider 'Disable key expiry' for this machine,"
    echo "    or it drops off the network every few months while you're away."
  fi
fi

if want mediamtx; then
  echo "==> MediaMTX (camera -> WebRTC server, single binary in ~/.local/bin)"
  if [ -x "$HOME/.local/bin/mediamtx" ]; then
    echo "    already installed: $("$HOME/.local/bin/mediamtx" --version 2>/dev/null || echo present)"
  else
    arch="$(uname -m)"; case "$arch" in x86_64) a=amd64;; aarch64) a=arm64;; *) echo "unsupported $arch"; exit 1;; esac
    url="$(curl -fsSL https://api.github.com/repos/bluenviron/mediamtx/releases/latest \
      | grep -o "https://[^\"]*linux_${a}\.tar\.gz" | head -1)"
    [ -n "$url" ] || { echo "    couldn't find a MediaMTX release for linux_$a"; exit 1; }
    tmp="$(mktemp -d)"; trap 'rm -rf "$tmp"' EXIT
    echo "    downloading $url"
    curl -fsSL "$url" -o "$tmp/m.tgz"
    tar -xzf "$tmp/m.tgz" -C "$tmp" mediamtx
    mkdir -p "$HOME/.local/bin"
    install -m 755 "$tmp/mediamtx" "$HOME/.local/bin/mediamtx"
    echo "    installed $("$HOME/.local/bin/mediamtx" --version 2>/dev/null)"
  fi
  command -v ffmpeg >/dev/null || { echo "    ffmpeg missing: sudo apt-get install ffmpeg"; }
fi

if want cameras; then
  # /dev/videoN numbers change between boots. by-id names are stable but collide when two cameras of the
  # same model report the same serial (our two wrist cameras both say "USB2.0_CAM1"): only one link survives.
  # by-path names the USB port instead, so each camera must stay in the port it was in when this ran.
  echo "==> Cameras (by USB port: keep each camera in the port it is in now)"
  mkdir -p "$CONF_DIR"
  found=(); labels=(); serials=()
  for d in /dev/v4l/by-path/*-video-index0; do
    [ -e "$d" ] || continue
    dev="$(readlink -f "$d")"
    usbdev="$(readlink -f "/sys/class/video4linux/$(basename "$dev")/device/..")"
    [ "$(cat "$usbdev/removable" 2>/dev/null)" = fixed ] && continue  # the laptop's built-in webcam
    # Multi-sensor cameras (e.g. Orbbec Gemini depth + IR + color) have several nodes: keep the ones that
    # stream MJPEG (what remote_host.py asks for by default). Depth (Z16) and IR nodes don't.
    if command -v v4l2-ctl >/dev/null && ! v4l2-ctl -d "$dev" --list-formats 2>/dev/null | grep -q "'MJPG'"; then
      continue
    fi
    props="$(udevadm info -q property -n "$dev" 2>/dev/null)"
    found+=("$d")
    labels+=("$(sed -n 's/^ID_V4L_PRODUCT=//p' <<<"$props" | cut -d: -f1)")
    serials+=("$(sed -n 's/^ID_SERIAL=//p' <<<"$props")")
  done
  if [ ${#found[@]} -eq 0 ]; then
    echo "    no USB cameras found. Plug them in and re-run with ONLY=cameras."
  else
    for i in "${!found[@]}"; do echo "    ${labels[$i]}: ${found[$i]}"; done
  fi
  # A camera whose model appears only once goes first (= head, the big view): on our robot the wrist
  # cameras are a matching pair and the head camera is a different model.
  order=()
  for pass in unique pair; do
    for i in "${!found[@]}"; do
      n=0; for s in "${serials[@]}"; do [ "$s" = "${serials[$i]}" ] && n=$((n + 1)); done
      { [ "$pass" = unique ] && [ "$n" -eq 1 ]; } || { [ "$pass" = pair ] && [ "$n" -gt 1 ]; } && order+=("$i")
    done
  done
  if [ ! -f "$ENV_FILE" ]; then
    {
      echo "# Arguments for examples/remote_host.py (read by the systemd service)."
      echo "# One --camera name=device per camera, the first is the big view. Names: head, left_wrist, right_wrist."
      args=""
      names=(head left_wrist right_wrist)
      for k in "${!order[@]}"; do
        i="${order[$k]}"
        [ "$k" -lt 3 ] || continue
        args+="--camera ${names[$k]}=${found[$i]} "
        echo "#   ${names[$k]} = ${labels[$i]}"
      done
      echo "# Devices are named by USB port: moving a camera to another port breaks its entry."
      echo "# Left/right wrist is a guess: check which is which on the dashboard and swap the names if needed."
      echo "XLEROBOT_REMOTE_ARGS=\"${args% }\""
      echo "# Robot options as for the local scripts, e.g.:"
      echo "# XLEROBOT_ID=my_xlerobot_2wheels_lab"
      echo "# XLEROBOT_ARM_MAX_SPEED=60"
    } > "$ENV_FILE"
    echo "    wrote $ENV_FILE (edit it to name the cameras)"
  else
    echo "    keeping existing $ENV_FILE"
  fi
fi

if want power; then
  echo "==> Unattended laptop: don't suspend on lid close or idle"
  if ask "    Write /etc/systemd/logind.conf.d/xlerobot-remote.conf (lid close = ignore) and mask sleep targets? (sudo)"; then
    sudo mkdir -p /etc/systemd/logind.conf.d
    printf '[Login]\nHandleLidSwitch=ignore\nHandleLidSwitchExternalPower=ignore\nHandleLidSwitchDocked=ignore\nIdleAction=ignore\n' \
      | sudo tee /etc/systemd/logind.conf.d/xlerobot-remote.conf >/dev/null
    sudo systemctl mask sleep.target suspend.target hibernate.target hybrid-sleep.target
    sudo systemctl kill -s HUP systemd-logind  # reload config without ending the desktop session
    echo "    done (undo: sudo systemctl unmask sleep.target suspend.target hibernate.target hybrid-sleep.target)"
  fi
  if grep -qs 'Automatic-Reboot "true"' /etc/apt/apt.conf.d/*unattended* 2>/dev/null; then
    echo "    NOTE: unattended-upgrades reboots automatically. The service comes back after a reboot,"
    echo "    but you'll lose the session mid-task. Consider Automatic-Reboot \"false\"."
  fi
fi

if want service; then
  echo "==> systemd user service xlerobot-remote-host (starts at boot, restarts if it exits)"
  mkdir -p "$(dirname "$UNIT")" "$CONF_DIR"
  [ -f "$ENV_FILE" ] || echo 'XLEROBOT_REMOTE_ARGS=""' > "$ENV_FILE"
  cat > "$UNIT" <<EOF
[Unit]
Description=XLeRobot remote teleop host (examples/remote_host.py)
After=network-online.target

[Service]
WorkingDirectory=$LEROBOT_DIR
EnvironmentFile=$ENV_FILE
Environment=PYTHONUNBUFFERED=1
ExecStart=/bin/sh -c 'exec "$PY" examples/remote_host.py \$XLEROBOT_REMOTE_ARGS'
Restart=always
RestartSec=3
KillSignal=SIGINT
TimeoutStopSec=15

[Install]
WantedBy=default.target
EOF
  systemctl --user daemon-reload
  echo "    wrote $UNIT"
  loginctl enable-linger "$USER" && echo "    linger on: the service runs at boot without anyone logging in"
  echo "    The service owns the serial ports while it runs: stop it before local teleop scripts,"
  echo "    motor_dashboard.py or bus tools (systemctl --user stop xlerobot-remote-host)."
  if ask "    Enable it at boot and start it now? Starting opens the motor buses and torques the arms on."; then
    systemctl --user enable --now xlerobot-remote-host
    sleep 3
    systemctl --user --no-pager status xlerobot-remote-host | head -12 || true
  else
    echo "    later: systemctl --user enable --now xlerobot-remote-host"
  fi
fi

echo
echo "Dashboard: http://$TS_HOSTNAME:8080  (from the remote laptop, over Tailscale)"
echo "Logs:      journalctl --user -u xlerobot-remote-host -f   and   $LEROBOT_DIR/debug_logs/"
