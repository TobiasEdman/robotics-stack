#!/usr/bin/env bash
# Unified pre-deploy simulator & test runner for jafar2.
#
# Tier 1 (fast laptop simulators & automated tests — no ROS or rover required):
#   ./scripts/sim.sh test                 Run all package unit & simulation tests
#   ./scripts/sim.sh slam [args...]       Wall-following + Lite-SLAM simulator (port 8092)
#   ./scripts/sim.sh turret [args...]     Pan-tilt turret tracker simulator (port 8093)
#   ./scripts/sim.sh theremin [args...]   LiDAR Theremin simulator (port 8090)
#   ./scripts/sim.sh pong [args...]       LiDAR Pong simulator (port 8091)
#
# Tier 2 (full hardware-in-the-loop digital twin via joakimeriksson/ugv-rover-twin):
#   ./scripts/sim.sh twin-setup           Clone & build ugv-rover-twin, sbc-emu, esp32sim
#   ./scripts/sim.sh twin --check         Check digital-twin prerequisites without launching
#   ./scripts/sim.sh twin                 Launch ESP32 + 3D physics viewer (port 8000)
#   ./scripts/sim.sh twin --orin          Also boot emulated Jetson Orin Nano
#   ./scripts/sim.sh twin --ros           Boot Waveshare Jetson image + ROS 2 stack (needs WAVESHARE_IMAGE)
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TWIN_DIR="${TWIN_DIR:-$ROOT/../ugv-rover-twin}"
SBC_EMU="${SBC_EMU:-$ROOT/../sbc-emu}"
ESP32SIM="${ESP32SIM:-$ROOT/../esp32sim}"
ESP32_ROM="${ESP32_ROM:-$HOME/.espressif/tools/esp-rom-elfs/20241011/esp32_rev300_rom.elf}"

usage() {
  sed -n '2,16p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

run_pytest() {
  local pkg_dir="$1"
  shift
  # ugv_follow imports ugv_turret; the YOLOX decode tests need numpy.
  local pypath="$pkg_dir:$ROOT/src/ugv_theremin:$ROOT/src/ugv_turret${PYTHONPATH:+:$PYTHONPATH}"
  if python3 -c "import pytest, numpy" >/dev/null 2>&1; then
    (cd "$pkg_dir" && PYTHONPATH="$pypath" python3 -m pytest test "$@")
  elif command -v uv >/dev/null 2>&1; then
    (cd "$pkg_dir" && PYTHONPATH="$pypath" uv run --with pytest --with numpy python -m pytest test "$@")
  elif python3 -c "import pytest" >/dev/null 2>&1; then
    (cd "$pkg_dir" && PYTHONPATH="$pypath" python3 -m pytest test "$@")
  else
    echo "error: pytest not found (install pytest or uv)" >&2
    return 1
  fi
}

cmd_test() {
  local pkgs=("ugv_theremin" "ugv_pong" "ugv_slamdemo" "ugv_turret" "ugv_follow")
  for pkg in "${pkgs[@]}"; do
    echo "=== Running simulation & unit tests: $pkg ==="
    run_pytest "$ROOT/src/$pkg" "$@"
  done
  echo "=== All pre-deploy simulation & unit tests passed ==="
}

check_twin_prereqs() {
  local need_orin="${1:-0}"
  local need_ros="${2:-0}"
  local ok=0

  echo "Digital twin paths:"
  if [ -d "$TWIN_DIR/.git" ]; then
    echo "  [OK]      ugv-rover-twin: $TWIN_DIR"
  else
    echo "  [MISSING] ugv-rover-twin: $TWIN_DIR (run: ./scripts/sim.sh twin-setup)"
    ok=1
  fi

  if [ -x "$ESP32SIM/target/release/esp32sim" ]; then
    echo "  [OK]      esp32sim:       $ESP32SIM/target/release/esp32sim"
  else
    echo "  [MISSING] esp32sim binary: $ESP32SIM/target/release/esp32sim (run: ./scripts/sim.sh twin-setup)"
    ok=1
  fi

  if [ -s "$ESP32_ROM" ]; then
    echo "  [OK]      ESP32 ROM:      $ESP32_ROM"
  else
    echo "  [MISSING] ESP32 ROM:      $ESP32_ROM (set ESP32_ROM or install Espressif esp-rom-elfs)"
    ok=1
  fi

  if [ -s "$TWIN_DIR/cache/factory-fw/flash.bin" ] || [ -s "$TWIN_DIR/firmware/build-src/.pio/build/general_driver/firmware.bin" ]; then
    echo "  [OK]      ESP32 firmware: ready"
  else
    echo "  [MISSING] ESP32 firmware: unpack UGV_RoverFACTORY-*.zip via scripts/factory-flash.py, or build with PlatformIO (see ugv-rover-twin README)"
    ok=1
  fi

  if [ "$need_orin" = 1 ] || [ "$need_ros" = 1 ] || [ -n "${WAVESHARE_IMAGE:-}" ]; then
    if [ -x "$SBC_EMU/target/release/sbc-emu" ]; then
      echo "  [OK]      sbc-emu:        $SBC_EMU/target/release/sbc-emu"
    else
      echo "  [MISSING] sbc-emu binary: $SBC_EMU/target/release/sbc-emu (run: ./scripts/sim.sh twin-setup)"
      ok=1
    fi
  else
    if [ -x "$SBC_EMU/target/release/sbc-emu" ]; then
      echo "  [OK]      sbc-emu:        $SBC_EMU/target/release/sbc-emu (optional for ESP32-only mode)"
    else
      echo "  [INFO]    sbc-emu:        not built yet (only needed for --orin / --ros)"
    fi
  fi

  if [ "$need_ros" = 1 ]; then
    if [ -n "${WAVESHARE_IMAGE:-}" ] && [ -s "${WAVESHARE_IMAGE:-}" ]; then
      echo "  [OK]      WAVESHARE_IMAGE: $WAVESHARE_IMAGE"
    else
      echo "  [MISSING] WAVESHARE_IMAGE: set WAVESHARE_IMAGE=/path/to/UGV_Rover_jetson_ros2.img for --ros mode"
      ok=1
    fi
  fi

  return "$ok"
}

cmd_twin_setup() {
  local rebuild=0
  if [ "${1:-}" = "--rebuild" ]; then
    rebuild=1
  fi

  if [ ! -d "$TWIN_DIR/.git" ]; then
    echo "Cloning joakimeriksson/ugv-rover-twin -> $TWIN_DIR"
    git clone https://github.com/joakimeriksson/ugv-rover-twin "$TWIN_DIR"
  else
    echo "Found existing ugv-rover-twin at $TWIN_DIR"
  fi

  if [ ! -d "$SBC_EMU/.git" ]; then
    echo "Cloning joakimeriksson/sbc-emu -> $SBC_EMU"
    git clone https://github.com/joakimeriksson/sbc-emu "$SBC_EMU"
  else
    echo "Found existing sbc-emu at $SBC_EMU"
  fi

  if [ ! -d "$ESP32SIM/.git" ]; then
    echo "Cloning mikroverk/esp32sim -> $ESP32SIM"
    git clone https://github.com/mikroverk/esp32sim "$ESP32SIM"
  else
    echo "Found existing esp32sim at $ESP32SIM"
  fi

  if [ ! -s "$TWIN_DIR/viewer/model/ugv_rover.urdf" ]; then
    echo "Fetching 3D rover URDF & STL meshes..."
    sh "$TWIN_DIR/viewer/fetch-model.sh"
  fi

  if command -v cargo >/dev/null 2>&1; then
    if [ "$rebuild" = 1 ] || [ ! -x "$ESP32SIM/target/release/esp32sim" ]; then
      echo "Building esp32sim (release)..."
      (cd "$ESP32SIM" && cargo build --release)
    fi
    if [ "$rebuild" = 1 ] || [ ! -x "$SBC_EMU/target/release/sbc-emu" ]; then
      echo "Building sbc-emu (release)..."
      (cd "$SBC_EMU" && cargo build --release)
    fi
  else
    echo "warning: cargo not found — install Rust (https://rustup.rs) to build esp32sim and sbc-emu" >&2
  fi

  echo ""
  check_twin_prereqs 0 0 || true
}

cmd_twin() {
  local check_only=0
  local use_orin=0
  local use_ros=0
  while [ $# -gt 0 ]; do
    case "$1" in
      --check) check_only=1 ;;
      --orin)  use_orin=1 ;;
      --ros)   use_ros=1; use_orin=1 ;;
      -h|--help) usage; return 0 ;;
      *) echo "error: unknown twin flag '$1'" >&2; return 2 ;;
    esac
    shift
  done

  if ! check_twin_prereqs "$use_orin" "$use_ros"; then
    return 1
  fi
  if [ "$check_only" = 1 ]; then
    echo "Digital twin prerequisites satisfied."
    return 0
  fi

  export SBC_EMU ESP32SIM ESP32_ROM
  if [ "$use_ros" = 1 ]; then
    export ROS=1 GPU=1
  elif [ "$use_orin" = 1 ]; then
    export ORIN=1
  fi
  exec sh "$TWIN_DIR/run-viewer.sh"
}

cmd="${1:-}"
if [ -z "$cmd" ] || [ "$cmd" = "-h" ] || [ "$cmd" = "--help" ]; then
  usage
  exit 0
fi
shift

case "$cmd" in
  test)
    cmd_test "$@"
    ;;
  slam)
    cd "$ROOT/src/ugv_slamdemo"
    exec python3 -m ugv_slamdemo.sim_demo "$@"
    ;;
  turret)
    cd "$ROOT/src/ugv_turret"
    exec python3 -m ugv_turret.sim "$@"
    ;;
  theremin)
    cd "$ROOT/src/ugv_theremin"
    exec python3 -m ugv_theremin.sim "$@"
    ;;
  pong)
    cd "$ROOT/src/ugv_pong"
    PYTHONPATH="$ROOT/src/ugv_theremin${PYTHONPATH:+:$PYTHONPATH}" exec python3 -m ugv_pong.sim "$@"
    ;;
  twin-setup)
    cmd_twin_setup "$@"
    ;;
  twin)
    cmd_twin "$@"
    ;;
  *)
    echo "error: unknown subcommand '$cmd'" >&2
    usage >&2
    exit 2
    ;;
esac
