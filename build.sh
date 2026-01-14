#!/bin/bash
# HZMIR Vision System - Build Script

set -e
cd "$(dirname "${BASH_SOURCE[0]}")"

RED='\033[0;31m'
GREEN='\033[0;32m'
CYAN='\033[0;36m'
NC='\033[0m'

install_deps() {
    echo -e "${CYAN}[*] Installing dependencies...${NC}"
    if [ "$EUID" -ne 0 ]; then SUDO="sudo"; else SUDO=""; fi
    
    $SUDO apt update
    $SUDO apt install -y build-essential cmake git pkg-config wget curl gnupg2
    $SUDO apt install -y libopencv-dev libfmt-dev libeigen3-dev libspdlog-dev \
        libyaml-cpp-dev nlohmann-json3-dev libceres-dev libusb-1.0-0-dev
    
    if [ ! -d "/opt/intel/openvino_2024" ]; then
        wget -qO - https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB | \
            $SUDO gpg --dearmor -o /usr/share/keyrings/intel-openvino-archive-keyring.gpg 2>/dev/null || true
        echo "deb [signed-by=/usr/share/keyrings/intel-openvino-archive-keyring.gpg] https://apt.repos.intel.com/openvino/2024 ubuntu22 main" | \
            $SUDO tee /etc/apt/sources.list.d/intel-openvino-2024.list
        $SUDO apt update && $SUDO apt install -y openvino-2024.6.0
    fi
    
    echo -e "${GREEN}[OK] Done${NC}"
    exit 0
}

clean() {
    rm -rf build/ infantry runtime_config.yaml
    echo -e "${GREEN}[OK] Cleaned${NC}"
    exit 0
}

case "$1" in
    install) install_deps ;;
    clean) clean ;;
esac

echo -e "${CYAN}[*] Building HZMIR Vision...${NC}"

[ ! -f "config.yaml" ] && echo -e "${RED}[Error] config.yaml not found${NC}" && exit 1

get_config() { grep "^$1:" config.yaml | sed "s/$1: *//" | tr -d '\r' | sed 's/ *$//'; }

CAMERA_TYPE=$(get_config "camera_type")
WEBCAM_ID=$(get_config "webcam_id")
SERIAL_PORT=$(get_config "serial_port")
ENABLE_SERIAL=$(get_config "enable_serial")
OUR_COLOR=$(get_config "our_color")
BULLET_SPEED=$(get_config "bullet_speed")
EXPOSURE_MS=$(get_config "exposure_ms")
GAIN=$(get_config "gain")
DEVICE=$(get_config "device")

# 设置默认值
[ -z "$BULLET_SPEED" ] && BULLET_SPEED="27.0"
[ -z "$EXPOSURE_MS" ] && EXPOSURE_MS="2"
[ -z "$GAIN" ] && GAIN="16"
[ -z "$DEVICE" ] && DEVICE="CPU"

# Set enemy color based on our color
if [ "$OUR_COLOR" = "red" ]; then
    ENEMY_COLOR="blue"
else
    ENEMY_COLOR="red"
fi

echo -e "${CYAN}[*] Our color: $OUR_COLOR, Enemy color: $ENEMY_COLOR${NC}"

RUN_MODE=$(get_config "run_mode")

# Demo mode uses demo.yaml directly (has correct camera calibration for demo video)
if [ "$RUN_MODE" = "1" ]; then
    echo -e "${CYAN}[*] Demo mode - using configs/demo.yaml${NC}"
    if [ ! -f "configs/demo.yaml" ]; then
        echo -e "${RED}[Error] configs/demo.yaml not found${NC}"
        exit 1
    fi
    cp configs/demo.yaml runtime_config.yaml
else
    # Other modes: generate runtime_config.yaml from standard4.yaml
    cat > runtime_config.yaml << EOF
camera_name: "$CAMERA_TYPE"
webcam_id: $WEBCAM_ID
com_port: "$SERIAL_PORT"
enable_serial: $ENABLE_SERIAL
yolo_name: yolov5
device: $DEVICE
bullet_speed: $BULLET_SPEED
enemy_color: "$ENEMY_COLOR"
exposure_ms: $EXPOSURE_MS
gain: $GAIN
EOF

    if [ -f "configs/standard4.yaml" ]; then
        # 排除会被 config.yaml 覆盖的参数
        grep -v "^camera_name:\|^webcam_id:\|^com_port:\|^enable_serial:\|^yolo_name:\|^device:\|^enemy_color:\|^exposure_ms:\|^gain:" \
            configs/standard4.yaml >> runtime_config.yaml 2>/dev/null || true
    fi
fi

cmake -B build
make -C build -j$(nproc) infantry

cp build/infantry ./infantry
chmod +x ./infantry

echo -e "${GREEN}[OK] Build complete! Run: ./run.sh${NC}"
