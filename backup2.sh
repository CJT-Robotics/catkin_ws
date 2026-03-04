#!/usr/bin/env bash
set -Eeuo pipefail

#############################
# Default configuration
#############################

LAPTOP_IP=${LAPTOP_IP:-192.168.1.122}
PORT=${PORT:-5000}
DEVICE=${DEVICE:-/dev/video0}

WIDTH=${WIDTH:-640}
HEIGHT=${HEIGHT:-480}
FPS=${FPS:-30}

CRF=${CRF:-28}
MAXRATE=${MAXRATE:-2M}
BUFSIZE=${BUFSIZE:-2M}

ROTATE=${ROTATE:-180}
DEBUG=0

#############################
# Colors
#############################

RED="\033[0;31m"
GREEN="\033[0;32m"
YELLOW="\033[1;33m"
BLUE="\033[0;34m"
NC="\033[0m"

print_info()  { echo -e "${BLUE}[INFO]${NC} $1"; }
print_ok()    { echo -e "${GREEN}[OK]${NC} $1"; }
print_warn()  { echo -e "${YELLOW}[WARN]${NC} $1"; }
print_error() { echo -e "${RED}[ERROR]${NC} $1"; }

#############################
# Usage
#############################

usage() {
cat <<EOF
UDP Camera Stream Script

Options:
  -i IP            Laptop IP address (default: $LAPTOP_IP)
  -p PORT          UDP Port (default: $PORT)
  -d DEVICE        Video device (default: $DEVICE)
  -r WxH           Resolution (default: ${WIDTH}x${HEIGHT})
  -f FPS           Framerate (default: $FPS)

  --crf VALUE      Constant Rate Factor (default: $CRF)
  --maxrate RATE   Max bitrate ceiling (default: $MAXRATE)
  --bufsize RATE   Rate control buffer (default: $BUFSIZE)

  --rotate DEG     Rotate image (0, 90, 180, 270)
  --debug          Enable ffmpeg debug logging
  -h               Show this help

Example:
  ./udp_camera_stream.sh -i 192.168.1.42 -p 5000 -r 640x360 -f 20 --crf 28
EOF
}

#############################
# Argument parsing
#############################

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

        --crf) CRF="$2"; shift 2 ;;
        --maxrate) MAXRATE="$2"; shift 2 ;;
        --bufsize) BUFSIZE="$2"; shift 2 ;;

        --rotate) ROTATE="$2"; shift 2 ;;
        --debug) DEBUG=1; shift ;;

        -h|--help) usage; exit 0 ;;
        *)
            print_error "Unknown option: $1"
            usage
            exit 1
            ;;
    esac
done

#############################
# Checks
#############################

if ! command -v ffmpeg &>/dev/null; then
    print_error "ffmpeg not installed."
    exit 1
fi

if [[ ! -e "$DEVICE" ]]; then
    print_error "Device $DEVICE not found."
    exit 1
fi

#############################
# Interrupt handling
#############################

cleanup() {
    echo
    print_warn "Stopping stream..."
    exit 0
}
trap cleanup SIGINT SIGTERM

#############################
# Info Output
#############################

print_info "Starting UDP camera stream"
print_info "Target: $LAPTOP_IP:$PORT"
print_info "Device: $DEVICE"
print_info "Resolution: ${WIDTH}x${HEIGHT} @ ${FPS}fps"
print_info "CRF: $CRF | Maxrate: $MAXRATE | Bufsize: $BUFSIZE"

#############################
# Network Checks
#############################

print_info "Checking network connectivity..."

if ping -c 2 -W 1 "$LAPTOP_IP" > /dev/null 2>&1; then
    print_ok "Laptop reachable via ICMP"
else
    print_warn "Laptop NOT reachable via ping (ICMP blocked or offline)"
fi

timeout 1 bash -c "echo > /dev/udp/${LAPTOP_IP}/${PORT}" 2>/dev/null \
    && print_ok "UDP route seems available" \
    || print_warn "UDP route may not be reachable"

echo

#############################
# Rotation Filter Setup
#############################

VIDEO_FILTER=""

case "$ROTATE" in
    0) ;;
    90) VIDEO_FILTER="transpose=1" ;;
    180) VIDEO_FILTER="transpose=2,transpose=2" ;;
    270) VIDEO_FILTER="transpose=2" ;;
    *)
        print_error "Invalid rotation value. Use 0, 90, 180, or 270."
        exit 1
        ;;
esac

if [[ -n "$VIDEO_FILTER" ]]; then
    print_info "Rotation enabled: ${ROTATE}°"
fi

#############################
# Encoding Setup
#############################

GOP=$((FPS * 2))   # 2-second keyframe interval

FF_LOGLEVEL="error"
[[ "$DEBUG" -eq 1 ]] && FF_LOGLEVEL="info"

print_info "Starting stream..."
print_info "Press CTRL+C to stop"

#############################
# Start Streaming
#############################

ffmpeg \
-loglevel "$FF_LOGLEVEL" \
-f v4l2 \
-input_format mjpeg \
-video_size ${WIDTH}x${HEIGHT} \
-framerate ${FPS} \
-i "${DEVICE}" \
-an \
${VIDEO_FILTER:+-vf "$VIDEO_FILTER"} \
-c:v libx264 \
-preset veryfast \
-tune zerolatency \
-crf "$CRF" \
-maxrate "$MAXRATE" \
-bufsize "$BUFSIZE" \
-x264-params keyint=${GOP}:min-keyint=${GOP}:no-scenecut=1 \
-g ${GOP} \
-pix_fmt yuv420p \
-fflags nobuffer \
-flags low_delay \
-f mpegts \
-max_delay 100000 \
-reorder_queue_size 0 \
"udp://${LAPTOP_IP}:${PORT}?pkt_size=1316&buffer_size=0" &

FFMPEG_PID=$!

#############################
# Live Status Indicator
#############################

while kill -0 "$FFMPEG_PID" 2>/dev/null; do
    echo -ne "\r${GREEN}[STREAMING]${NC} UDP -> ${LAPTOP_IP}:${PORT}  ($(date +%H:%M:%S))"
    sleep 1
done

echo
print_warn "Stream stopped."





# ffmpeg \
# -loglevel "$FF_LOGLEVEL" \
# -f v4l2 \
# -input_format mjpeg \
# -video_size ${WIDTH}x${HEIGHT} \
# -framerate ${FPS} \
# -i "${DEVICE}" \
# -an \
# ${VIDEO_FILTER:+-vf "$VIDEO_FILTER"} \
# -c:v libx264 \
# -b:v "$BITRATE" \
# -preset ultrafast \
# -tune zerolatency \
# -x264-params keyint=${FPS}:min-keyint=${FPS}:no-scenecut=1 \
# -g ${FPS} \
# -pix_fmt yuv420p \
# -f mpegts \
# "udp://${LAPTOP_IP}:${PORT}?pkt_size=1316" &


#nload eno2
