#!/bin/bash
set -Eeuo pipefail

#############################
# Default confguration
#############################

LAPTOP_IP=${LAPTOP_IP:-192.168.1.100}
PORT=${PORT:-5000}
DEVICE=${DEVICE:-/dev/video0}
WIDTH=${WIDTH:-640}
HEIGHT=${HEIGHT:-480}
FPS=${FPS:-30}
BITRATE=${BITRATE:-4M}
DEBUG=0






# colors
RED="\033[0;31m"
GREEN="\033[0;32m"
YELLOW="\033[1;33m"
BLUE="\033[0;34m"
NC="\033[0m"

print_info()  { echo -e "${BLUE}[INFO]${NC} $1"; }
print_ok()    { echo -e "${GREEN}[OK]${NC} $1"; }
print_warn()  { echo -e "${YELLOW}[WARN]${NC} $1"; }
print_error() { echo -e "${RED}[ERROR]${NC} $1"; }




# usage

usage() {
cat <<EOF
UDP Camera Stream Script

Options:
  -i IP        Laptop IP address (default: $LAPTOP_IP)
  -p PORT      UDP Port (default: $PORT)
  -d DEVICE    Video device (default: $DEVICE)
  -r WxH       Resolution (default: ${WIDTH}x${HEIGHT})
  -f FPS       Framerate (default: $FPS)
  -b BITRATE   Video bitrate (default: $BITRATE)
  --debug      Enable ffmpeg debug logging
  -h           Show this help

Example:
  ./udp_camera_stream.sh -i 192.168.1.42 -p 5000 -r 1280x720 -f 60
EOF
}






# arg parsing


while [[ $# -gt 0 ]]; do
    case "$1" in
        -i) LAPTOP_IP="$2"; shift 2 ;;
        -p) PORT="$2"; shift 2 ;;
        -d) DEVICE="$2"; shift 2 ;;
        -r)
            WIDTH="${2%x*}"
            HEIGHT="${2#*x}"
            shift 2
            ;;
        -f) FPS="$2"; shift 2 ;;
        -b) BITRATE="$2"; shift 2 ;;
        --debug) DEBUG=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *)
            print_error "Unknown option: $1"
            usage
            exit 1
            ;;
    esac
done


# checks

if ! command -v ffmpeg &>/dev/null; then
    print_error "ffmpeg not installed."
    exit 1
fi

if [[ ! -e "$DEVICE" ]]; then
    print_error "Device $DEVICE not found."
fi



# interrupt

cleanup() {
    print_warn "Stopping stream..."
    exit 0
}
trap cleanup SIGINT SIGTERM








#########################
# start stream
#########################



print_info "Starting UDP camera stream"
print_info "Target: $LAPTOP_IP:$PORT"
print_info "Device: $DEVICE"
print_info "Resolution: ${WIDTH}x${HEIGHT} @ ${FPS}fps"
print_info "Bitrate: $BITRATE"
print_info "fish"
print_info "tim is n pfosten"


FF_LOGLEVEL="error"
[[ "$DEBUG" -eq 1 ]] && FF_LOGLEVEL="info"

exec ffmpeg \
-loglevel "$FF_LOGLEVEL" \
-f v4l2 \
-input_format mjpeg \
-video_size ${WIDTH}x${HEIGHT} \
-framerate ${FPS} \
-i "${DEVICE}" \
-an \
-c:v libx264 \
-b:v "$BITRATE" \
-preset ultrafast \
-tune zerolatency \
-x264-params keyint=${FPS}:min-keyint=${FPS}:no-scenecut=1 \
-g ${FPS} \
-pix_fmt yuv420p \
-f mpegts \
"udp://${LAPTOP_IP}:${PORT}?pkt_size=1316"
