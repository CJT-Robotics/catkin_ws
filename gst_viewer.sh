gst-launch-1.0 -v udpsrc port=5000 buffer-size=0 ! tsdemux ! h264parse ! avdec_h264 ! videoconvert ! autovideosink sync=false
