#!/usr/bin/env bash
set -Eeuo pipefail

MODEL_DIR="${MODEL_DIR:-$HOME/user_ws/model}"
OSNET_DIR="$MODEL_DIR/osnet-qnn_dlc-float"

OSNET_URL='https://qaihub-public-assets.s3.us-west-2.amazonaws.com/qai-hub-models/models/osnet/releases/v0.63.0/osnet-qnn_dlc-float.zip'

YOLO_MODEL="${YOLO_MODEL:-$MODEL_DIR/yolov8_detection_qcs9075.bin}"
YOLO_LABEL="${YOLO_LABEL:-$MODEL_DIR/coco8.yaml}"
LOG_DIR="${LOG_DIR:-$HOME/followme_logs}"

# ============================================================
# QNN / Hexagon DSP Environment
# ============================================================

# Required DSP library directories.
DSP_LIBRARY_PATH="/usr/lib/dsp/cdsp;/usr/lib/dsp/cdsp1"

# Preserve any existing ADSP_LIBRARY_PATH entries.
EXISTING_ADSP_LIBRARY_PATH="${ADSP_LIBRARY_PATH:-}"

# Ensure required DSP directories are always included.
export ADSP_LIBRARY_PATH="$DSP_LIBRARY_PATH"

if [[ -n "$EXISTING_ADSP_LIBRARY_PATH" ]]; then
    export ADSP_LIBRARY_PATH="${ADSP_LIBRARY_PATH};${EXISTING_ADSP_LIBRARY_PATH}"
fi

# ============================================================
# Utilities
# ============================================================

usage() {
    echo "Usage: $0 {prepare-osnet|check|start|auto|stop|status}"
}

require() {
    command -v "$1" >/dev/null || {
        echo "Missing command: $1" >&2
        exit 1
    }
}

find_osnet_bin() {
    find "$MODEL_DIR" -type f -name osnet.bin -print -quit
}

# ============================================================
# Prepare OSNet QNN Model
# ============================================================

prepare_osnet() {
    require wget
    require unzip
    require qnn-context-binary-generator

    mkdir -p "$MODEL_DIR" "$OSNET_DIR"

    if [[ ! -f "$MODEL_DIR/osnet-qnn_dlc-float.zip" ]]; then
        wget -O \
            "$MODEL_DIR/osnet-qnn_dlc-float.zip" \
            "$OSNET_URL"
    fi

    unzip -o \
        "$MODEL_DIR/osnet-qnn_dlc-float.zip" \
        -d "$MODEL_DIR"

    local dlc
    dlc="$(find "$MODEL_DIR" -type f -name osnet.dlc -print -quit)"

    [[ -n "$dlc" ]] || {
        echo "osnet.dlc not found after unzip" >&2
        exit 1
    }

    local output_dir
    output_dir="$(dirname "$dlc")"

    echo "Using DLC: $dlc"
    echo "ADSP_LIBRARY_PATH=$ADSP_LIBRARY_PATH"

    qnn-context-binary-generator \
        --backend /usr/lib/libQnnHtp.so \
        --model /usr/lib/libQnnModelDlc.so \
        --dlc_path "$dlc" \
        --binary_file osnet \
        --output_dir "$output_dir" \
        --log_level debug \
        2>&1 | tee "$output_dir/qnn_debug.log"

    [[ -s "$output_dir/osnet.bin" ]] || {
        echo "Context binary was not created." >&2
        echo "Inspect $output_dir/qnn_debug.log" >&2
        exit 1
    }

    echo "Created $output_dir/osnet.bin"
}

# ============================================================
# Check Environment
# ============================================================

check() {
    require ros2

    echo "=== QNN Environment ==="
    echo "ADSP_LIBRARY_PATH=$ADSP_LIBRARY_PATH"

    echo
    echo "=== Required Files ==="

    for f in \
        /usr/lib/libQnnHtp.so \
        /usr/lib/libQnnModelDlc.so \
        "$YOLO_MODEL" \
        "$YOLO_LABEL"
    do
        if [[ -f "$f" ]]; then
            echo "OK: $f"
        else
            echo "MISSING: $f"
        fi
    done

    local b
    b="$(find_osnet_bin)"

    if [[ -n "$b" ]]; then
        echo "OSNet: $b"
    else
        echo "MISSING: OSNet context binary"
    fi

    echo
    echo "=== ROS Packages ==="

    for pkg in \
        qrb_ros_people_reid \
        qrb_followme \
        qrb_followme_behaviors
    do
        if ros2 pkg prefix "$pkg" >/dev/null 2>&1; then
            echo "OK ROS package: $pkg"
        else
            echo "MISSING ROS package: $pkg"
        fi
    done
}

# ============================================================
# Start Follow-Me Processes
# ============================================================

start() {
    require ros2

    local b
    b="$(find_osnet_bin)"

    [[ -n "$b" && -f "$YOLO_MODEL" && -f "$YOLO_LABEL" ]] || {
        check
        echo "Required models/labels missing" >&2
        exit 1
    }

    mkdir -p "$LOG_DIR"

    [[ ! -f "$LOG_DIR/pids" ]] || {
        echo "PID file exists: $LOG_DIR/pids"
        echo "Run stop first."
        exit 1
    }

    : > "$LOG_DIR/pids"

    echo "========================================"
    echo "Starting QRB Follow-Me"
    echo "========================================"
    echo "ADSP_LIBRARY_PATH=$ADSP_LIBRARY_PATH"
    echo "OSNet model: $b"
    echo "YOLO model: $YOLO_MODEL"
    echo "Log directory: $LOG_DIR"
    echo

    # --------------------------------------------------------
    # 1. People Re-ID
    # --------------------------------------------------------

    echo "[1/3] Starting People Re-ID..."

    env ADSP_LIBRARY_PATH="$ADSP_LIBRARY_PATH" \
        ros2 launch qrb_ros_people_reid \
        qrb_sample_people_reid.launch.py \
        reid_model_path:="$b" \
        >"$LOG_DIR/reid.log" 2>&1 &

    echo "$!" >> "$LOG_DIR/pids"

    # --------------------------------------------------------
    # 2. YOLO Object Detection
    # --------------------------------------------------------

    echo "[2/3] Starting YOLO Detection..."

    env ADSP_LIBRARY_PATH="$ADSP_LIBRARY_PATH" \
        ros2 launch qrb_followme \
        launch_qrb_ros_object_detect.py \
        label_file:="$YOLO_LABEL" \
        model:="$YOLO_MODEL" \
        score_thres:=0.4 \
        >"$LOG_DIR/yolo.log" 2>&1 &

    echo "$!" >> "$LOG_DIR/pids"

    # --------------------------------------------------------
    # 3. Follow-Me People Controller
    # --------------------------------------------------------

    echo "[3/3] Starting Follow-Me Controller..."

    env ADSP_LIBRARY_PATH="$ADSP_LIBRARY_PATH" \
        ros2 run qrb_followme_behaviors \
        followme_people_controller \
        --ros-args \
        -p movement_speed:=0.3 \
        >"$LOG_DIR/controller.log" 2>&1 &

    echo "$!" >> "$LOG_DIR/pids"

    # --------------------------------------------------------
    # Verify Processes
    # --------------------------------------------------------

    sleep 2

    echo
    echo "=== Process Status ==="

    local failed=0

    while read -r pid; do

        if kill -0 "$pid" 2>/dev/null; then
            echo "RUNNING PID=$pid"

            if [[ -r "/proc/$pid/environ" ]]; then
                tr '\0' '\n' < "/proc/$pid/environ" \
                    | grep '^ADSP_LIBRARY_PATH=' || true
            fi
        else
            echo "EXITED PID=$pid"
            failed=1
        fi

    done < "$LOG_DIR/pids"

    echo

    if [[ "$failed" -ne 0 ]]; then
        echo "WARNING: One or more processes exited."
        echo "Inspect logs in $LOG_DIR"
    else
        echo "All three processes are running."
    fi

    echo
    echo "To enable automatic following:"
    echo "  $0 auto"
}

# ============================================================
# Enable Automatic Follow Mode
# ============================================================

auto() {
    require ros2

    ros2 topic pub --once \
        /followme_person/control_mode \
        std_msgs/msg/String \
        "{data: 'auto'}"
}

# ============================================================
# Stop Processes
# ============================================================

stop() {
    if [[ ! -f "$LOG_DIR/pids" ]]; then
        echo "No PID file"
        return
    fi

    while read -r pid; do
        kill "$pid" 2>/dev/null || true
    done < "$LOG_DIR/pids"

    rm -f "$LOG_DIR/pids"

    echo "Sent stop signals to launch processes."
}

# ============================================================
# Show Status
# ============================================================

status() {
    if [[ -f "$LOG_DIR/pids" ]]; then

        while read -r pid; do
            ps -p "$pid" -o pid=,stat=,args= || true
        done < "$LOG_DIR/pids"

    else
        echo "Not started by this script"
    fi

    if [[ -d "$LOG_DIR" ]]; then
        ls -lh "$LOG_DIR"/*.log 2>/dev/null || true
    fi
}

# ============================================================
# Main
# ============================================================

case "${1:-}" in
    prepare-osnet)
        prepare_osnet
        ;;
    check)
        check
        ;;
    start)
        start
        ;;
    auto)
        auto
        ;;
    stop)
        stop
        ;;
    status)
        status
        ;;
    *)
        usage
        exit 2
        ;;
esac
