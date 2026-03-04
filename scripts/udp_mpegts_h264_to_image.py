#!/usr/bin/env python3
import threading
import time

import rospy
from sensor_msgs.msg import Image

import gi
gi.require_version("Gst", "1.0")
gi.require_version("GstVideo", "1.0")
from gi.repository import Gst, GstVideo

import numpy as np


class UdpMpegTsToRos:
    def __init__(self):
        rospy.init_node("udp_mpegts_h264_to_image", anonymous=False)

        port = int(rospy.get_param("~port", 5000))
        self.topic = rospy.get_param("~topic", "/udp_cam/image_raw")
        self.frame_id = rospy.get_param("~frame_id", "camera")

        self.pub = rospy.Publisher(self.topic, Image, queue_size=1)

        self.pipeline_str = rospy.get_param(
            "~pipeline",
            f'udpsrc port={port} buffer-size=0 do-timestamp=true '
            f'caps="video/mpegts,systemstream=(boolean)true,packetsize=(int)188" ! '
            "queue max-size-buffers=1 max-size-time=0 max-size-bytes=0 leaky=downstream ! "
            "tsparse ! "
            "tsdemux name=demux "
            "demux. ! queue max-size-buffers=1 leaky=downstream ! "
            "h264parse config-interval=-1 ! "
            "avdec_h264 ! videoconvert ! video/x-raw,format=BGR ! "
            "appsink name=sink sync=false max-buffers=1 drop=true emit-signals=false"
        )

        Gst.init(None)
        self.pipeline = Gst.parse_launch(self.pipeline_str)

        self.appsink = self.pipeline.get_by_name("sink")
        if self.appsink is None:
            raise RuntimeError("Pipeline must contain appsink named 'sink'")

        self.bus = self.pipeline.get_bus()

        ret = self.pipeline.set_state(Gst.State.PLAYING)
        rospy.loginfo("Pipeline set_state PLAYING returned: %s", ret.value_nick)
        rospy.loginfo("Listening UDP MPEG-TS/H264 on port %d; publishing %s", port, self.topic)
        rospy.loginfo("GStreamer pipeline: %s", self.pipeline_str)

        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._pull_loop, daemon=True)
        self._thread.start()

        rospy.on_shutdown(self.shutdown)

    def _drain_bus(self):
        while True:
            msg = self.bus.pop()
            if msg is None:
                return
            t = msg.type
            if t == Gst.MessageType.ERROR:
                err, dbg = msg.parse_error()
                rospy.logerr("GStreamer ERROR: %s", err)
                if dbg:
                    rospy.logerr("GStreamer DEBUG: %s", dbg)
            elif t == Gst.MessageType.WARNING:
                warn, dbg = msg.parse_warning()
                rospy.logwarn("GStreamer WARNING: %s", warn)
                if dbg:
                    rospy.logwarn("GStreamer DEBUG: %s", dbg)
            elif t == Gst.MessageType.STATE_CHANGED:
                if msg.src == self.pipeline:
                    old, new, pending = msg.parse_state_changed()
                    rospy.loginfo(
                        "Pipeline state: %s -> %s (pending %s)",
                        old.value_nick,
                        new.value_nick,
                        pending.value_nick,
                    )

    def _pull_loop(self):
        last_sample_time = time.time()

        while not rospy.is_shutdown() and not self._stop.is_set():
            self._drain_bus()

            sample = self.appsink.emit("pull-sample")
            if sample is None:
                continue

            last_sample_time = time.time()
            rospy.loginfo_throttle(5.0, "Appsink caps: %s", sample.get_caps().to_string())

            buf = sample.get_buffer()
            caps = sample.get_caps()

            info = GstVideo.VideoInfo()
            info.from_caps(caps)

            width = info.width
            height = info.height
            fmt = info.finfo.name
            stride0 = info.stride[0]

            ok, mapinfo = buf.map(Gst.MapFlags.READ)
            if not ok:
                continue

            try:
                data = mapinfo.data

                if fmt != "BGR":
                    rospy.logwarn_throttle(
                        2.0,
                        "Unexpected raw format from appsink: %s (caps=%s)",
                        fmt,
                        caps.to_string(),
                    )
                    continue

                # Stride-aware extraction
                arr = np.frombuffer(data, dtype=np.uint8).reshape((height, stride0))[:, : width * 3]
                frame = arr.reshape((height, width, 3))

                frame_contig = np.ascontiguousarray(frame, dtype=np.uint8)

                msg = Image()
                msg.header.stamp = rospy.Time.now()
                msg.header.frame_id = self.frame_id
                msg.height = height
                msg.width = width
                msg.encoding = "bgr8"
                msg.is_bigendian = 0
                msg.step = width * 3
                msg.data = frame_contig.tobytes()

                self.pub.publish(msg)
                rospy.loginfo_throttle(2.0, "Publishing frames to %s (%dx%d)", self.topic, width, height)
                rospy.loginfo_throttle(5.0, "First 12 bytes: %s", list(frame_contig.ravel()[:12]))
            finally:
                buf.unmap(mapinfo)

            if time.time() - last_sample_time > 2.0:
                rospy.logwarn_throttle(2.0, "No samples received from appsink yet...")

    def shutdown(self):
        self._stop.set()
        try:
            self.pipeline.set_state(Gst.State.NULL)
        except Exception:
            pass

    def spin(self):
        rospy.spin()


if __name__ == "__main__":
    UdpMpegTsToRos().spin()