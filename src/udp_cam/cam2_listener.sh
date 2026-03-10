rosrun udp_cam udp_mpegts_h264_to_compressed_cpp \
  __name:=cam2_listener \
  _port:=5001 \
  _topic:=/udp_cam2/image_raw/compressed \
  _jpeg_quality:=80
