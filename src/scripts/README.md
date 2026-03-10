# udp camera stream
## camera_stream.sh

use to stream the camera from the robot to the operator

### usage examples

./camera_stream.sh -i 192.168.1.122 -d /dev/video0 --crf 18 --maxrate 4M --bufsize 4M

./camera_stream.sh -p 5001 -d /dev/video2

./camera_stream.sh --help

---

## camera_viewer.sh

use to get a debug viewer for the stream, NOT OPTIMIZED FOR LOW LATENCY!

## nload.sh

check bandwith usage

## gst_viewer.sh

view via gstreamer, only for debugging

ffmpeg -f dshow -video_size 640x480 -framerate 30 -i video="Webcam C170" -an -c:v libx264 -preset ultrafast -tune zerolatency -crf 28 -bf 0 -g 2 -keyint_min 2 -sc_threshold 0 -pix_fmt yuv420p -f mpegts -muxdelay 0 -muxpreload 0 udp://192.168.178.135:5000
