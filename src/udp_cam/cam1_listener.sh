rosrun udp_cam udp_mpegts_h264_to_compressed_cpp \
  __name:=cam1_listener \
  _port:=5000 \
  _topic:=/udp_cam1/image_raw/compressed \
  _jpeg_quality:=80
