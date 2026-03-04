#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

import gi
gi.require_version("Gst", "1.0")
from gi.repository import Gst

import numpy as np

class UdpMpegTsToRos:
    def __init__(self):
        rospy.init_node("udp_mpegts_h264_to_image", anonymous=False)

        port = int(rospy.get_param("~port", 5000))
        self.topic = rospy.get_param("~topic", "/camera/image_raw")
        self.frame_id = rospy.get_param("~frame_id", "camera")
        self.encoding = rospy.get_param("~encoding", "bgr8")

        # For teleop: keep queue tiny, drop old frames, avoid sync to clock.
        # NOTE: This matches your sender: MPEG-TS over UDP containing H264.
        default_pipeline = (
            f"udpsrc port={port} buffer-size=0 do-timestamp=false ! "
            "queue max-size-buffers=1 max-size-time=0 max-size-bytes=0 leaky=downstream ! "
            "tsdemux name=demux "
            "demux. ! queue max-size-buffers=1 leaky=downstream ! "
            "h264parse config-interval=-1 ! "
            "avdec_h264 lowres=0 skip-frame=0 ! "
            "videoconvert ! video/x-raw,format=BGR ! "
            "appsink name=sink emit-signals=true sync=false max-buffers=1 drop=true"
        )
        self.pipeline_str = rospy.get_param("~pipeline", default_pipeline)

        self.pub = rospy.Publisher(self.topic, Image, queue_size=1)
        self.bridge = CvBridge()

        Gst.init(None)
        self.pipeline = Gst.parse_launch(self.pipeline_str)
        self.appsink = self.pipeline.get_by_name("sink")
        if self.appsink is None:
            raise RuntimeError("Pipeline must contain appsink named 'sink'")

        self.appsink.connect("new-sample", self._on_sample)

        rospy.on_shutdown(self._shutdown)
        self.pipeline.set_state(Gst.State.PLAYING)
        rospy.loginfo("Listening UDP MPEG-TS/H264 on port %d; publishing %s", port, self.topic)
        rospy.loginfo("GStreamer pipeline: %s", self.pipeline_str)

    def _on_sample(self, sink):
        sample = sink.emit("pull-sample")
        buf = sample.get_buffer()
        caps = sample.get_caps()
        s = caps.get_structure(0)
        width = s.get_value("width")
        height = s.get_value("height")

        ok, mapinfo = buf.map(Gst.MapFlags.READ)
        if not ok:
            return Gst.FlowReturn.OK
        try:
            frame = np.frombuffer(mapinfo.data, dtype=np.uint8).reshape((height, width, 3))
            msg = self.bridge.cv2_to_imgmsg(frame, encoding=self.encoding)
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = self.frame_id
            self.pub.publish(msg)
        finally:
            buf.unmap(mapinfo)

        return Gst.FlowReturn.OK

    def _shutdown(self):
        try:
            self.pipeline.set_state(Gst.State.NULL)
        except Exception:
            pass

    def spin(self):
        rospy.spin()

if __name__ == "__main__":
    UdpMpegTsToRos().spin()