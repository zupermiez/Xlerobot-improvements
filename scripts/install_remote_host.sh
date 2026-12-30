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
[ "$(id -u)" -ne 0 ] || { echo "Run this as your normal user, not with sudo: ./scripts/install_remote_host.sh (it asks for sudo itself where needed)"; exit 1; }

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
      cur="$(tailscale status --json 2>/dev/null | "$PY" -c 'import json,sys; print(json.load(sys.stdin)["Self"]["HostName"])' 2>/dev/null || true)"
      if [ -n "$cur" ] && [ "$cur" != "$TS_HOSTNAME" ]; then
        echo "    its Tailscale name is '$cur'; the remote client looks for '$TS_HOSTNAME' by default"
        if ask "    Rename it to '$TS_HOSTNAME' (sudo tailscale set --hostname=$TS_HOSTNAME)?"; then
          sudo tailscale set --hostname="$TS_HOSTNAME"
          echo "    renamed. If the admin console shows another name (renamed there by hand), rename it there too."
        else
          echo "    kept '$cur': connect from the remote laptop with: xlerobot-remote $cur"
        fi
      fi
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
  # Cameras are found by what they are, not by port (ports change): serial:<usb serial> when a camera's
  # serial is unique, model:<vid:pid> for identical cameras. Our two wrist cameras are identical (same
  # serial string, nothing else differs), so the host tells left from right by nudging each gripper
  # at Engage and remembers the answer per USB port (remote/cameras.py).
  echo "==> Cameras"
  mkdir -p "$CONF_DIR"
  block="$(cd "$LEROBOT_DIR" && "$PY" - <<'PYEOF'
from collections import Counter
from lerobot.robots.xlerobot_2wheels.remote.cameras import scan

nodes = scan()
count = Counter(n.serial for n in nodes)
unique = [n for n in nodes if count[n.serial] == 1 and n.serial]
twins = [n for n in nodes if n not in unique]
specs, notes = [], []
names = iter(["head", "left_wrist", "right_wrist"] if len(twins) < 2 else ["head"])
for n in unique:
    name = next(names, f"cam{len(specs) + 1}")
    specs.append(f"{name}=serial:{n.serial}")
    notes.append(f"#   {name} = {n.product} (serial {n.serial}, now USB {n.port})")
if len(twins) >= 2:
    vp = twins[0].vidpid
    specs += [f"left_wrist=model:{vp}", f"right_wrist=model:{vp}"]
    notes.append(f"#   left_wrist/right_wrist = 2x {twins[0].product} ({vp}): identical, told apart at Engage by a gripper nudge")
elif twins:
    specs.append(f"{next(names, 'cam9')}=model:{twins[0].vidpid}")
for line in notes:
    print(line)
print("XLEROBOT_REMOTE_ARGS=\"" + " ".join("--camera " + s for s in specs) + "\"")
PYEOF
)" || block=""
  if [ -z "$block" ] || ! grep -q -- "--camera" <<<"$block"; then
    echo "    no USB cameras found. Plug them in and re-run with ONLY=cameras."
  else
    grep '^#' <<<"$block" | sed 's/^#  /   /'
  fi
  if [ ! -f "$ENV_FILE" ]; then
    {
      echo "# Arguments for examples/remote_host.py (read by the systemd service)."
      echo "# One --camera name=source per camera, the first is the big view. Names: head, left_wrist, right_wrist."
      echo "# Sources: serial:<usb serial> or model:<vid:pid> work in any USB port; /dev/... and test also work."
      if [ -n "$block" ]; then echo "$block"; else echo 'XLEROBOT_REMOTE_ARGS=""'; fi
      echo "# Robot options as for the local scripts, e.g.:"
      echo "# XLEROBOT_ID=my_xlerobot_2wheels_lab"
      echo "# XLEROBOT_ARM_MAX_SPEED=60"
    } > "$ENV_FILE"
    echo "    wrote $ENV_FILE"
  else
    echo "    keeping existing $ENV_FILE (delete it and re-run with ONLY=cameras to regenerate)"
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
