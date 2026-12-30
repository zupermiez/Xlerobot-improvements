#!/usr/bin/env bash
# Remote teleop: set up the REMOTE laptop (the one you take with you, with the Joy-Cons).
# Run after scripts/install.sh (it installs lerobot, joycon-robotics and the Joy-Con driver).
# Gives you one command, `xlerobot-remote`, and an app-menu entry that does the same.
#
# See docs/remote_teleop.md.
set -euo pipefail
[ "$(id -u)" -ne 0 ] || { echo "Run this as your normal user, not with sudo: ./scripts/install_remote_client.sh (it asks for sudo itself where needed)"; exit 1; }

WORKDIR="${XLEROBOT_WORKDIR:-$HOME/codeprojects/LEROBOT}"
LEROBOT_DIR="$WORKDIR/lerobot"
CONDA_ENV_NAME="${CONDA_ENV_NAME:-lerobot}"
ROBOT_HOST="${XLEROBOT_REMOTE_HOST:-xlerobot}"

ask() { local a; read -r -p "$1 [y/N] " a; [[ "$a" =~ ^[Yy] ]]; }

PY="$(conda info --base 2>/dev/null)/envs/$CONDA_ENV_NAME/bin/python"
[ -x "$PY" ] || PY="$HOME/miniforge3/envs/$CONDA_ENV_NAME/bin/python"
[ -x "$PY" ] || { echo "conda env '$CONDA_ENV_NAME' not found: run scripts/install.sh first"; exit 1; }
[ -f "$LEROBOT_DIR/examples/remote_client.py" ] || { echo "$LEROBOT_DIR/examples/remote_client.py missing: run scripts/install.sh"; exit 1; }

echo "==> Tailscale"
if ! command -v tailscale >/dev/null && ask "    Install Tailscale (curl https://tailscale.com/install.sh | sh)?"; then
  curl -fsSL https://tailscale.com/install.sh | sh
fi
if command -v tailscale >/dev/null && ! tailscale status >/dev/null 2>&1; then
  ask "    Log this laptop in (sudo tailscale up)? Use the same account as the robot laptop." && sudo tailscale up
fi

echo "==> xlerobot-remote command"
mkdir -p "$HOME/.local/bin" "$HOME/.local/share/applications"
cat > "$HOME/.local/bin/xlerobot-remote" <<EOF
#!/bin/sh
# Remote teleop client: checks the link and Joy-Cons, opens the dashboard, streams the Joy-Cons.
cd "$LEROBOT_DIR" && exec "$PY" examples/remote_client.py "\${@:-$ROBOT_HOST}"
EOF
chmod +x "$HOME/.local/bin/xlerobot-remote"
cat > "$HOME/.local/share/applications/xlerobot-remote.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=XLeRobot remote
Comment=Teleoperate the XLeRobot at home with the Joy-Cons
Exec=$HOME/.local/bin/xlerobot-remote
Terminal=true
Categories=Utility;
EOF
echo "    run: xlerobot-remote        (robot host: $ROBOT_HOST; or xlerobot-remote <name-or-ip>)"
case ":$PATH:" in *":$HOME/.local/bin:"*) ;; *) echo "    add ~/.local/bin to PATH, or run $HOME/.local/bin/xlerobot-remote";; esac
