#include <atomic>
#include <csignal>
#include <cstring>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <sensor_msgs/CompressedImage.h>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/core.hpp>

#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#include <gst/video/video.h>

static std::atomic<bool> g_stop{false};

// IMPORTANT: keep signal handler minimal (async-signal-safe).
// Do NOT call ros::shutdown() from a signal handler.
static void sigintHandler(int) { g_stop = true; }

static void drainBus(GstBus* bus) {
  while (true) {
    GstMessage* msg = gst_bus_pop(bus);
    if (!msg) return;

    switch (GST_MESSAGE_TYPE(msg)) {
      case GST_MESSAGE_ERROR: {
        GError* err = nullptr;
        gchar* dbg = nullptr;
        gst_message_parse_error(msg, &err, &dbg);
        ROS_ERROR_STREAM("GStreamer ERROR: " << (err ? err->message : "unknown"));
        if (dbg) ROS_ERROR_STREAM("GStreamer DEBUG: " << dbg);
        if (err) g_error_free(err);
        if (dbg) g_free(dbg);
        break;
      }
      case GST_MESSAGE_WARNING: {
        GError* warn = nullptr;
        gchar* dbg = nullptr;
        gst_message_parse_warning(msg, &warn, &dbg);
        ROS_WARN_STREAM("GStreamer WARNING: " << (warn ? warn->message : "unknown"));
        if (dbg) ROS_WARN_STREAM("GStreamer DEBUG: " << dbg);
        if (warn) g_error_free(warn);
        if (dbg) g_free(dbg);
        break;
      }
      default:
        break;
    }

    gst_message_unref(msg);
  }
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "udp_mpegts_h264_to_compressed_cpp", ros::init_options::NoSigintHandler);
  std::signal(SIGINT, sigintHandler);

  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  // Let ROS process callbacks in the background (more robust than relying on spinOnce in a tight loop)
  ros::AsyncSpinner spinner(1);
  spinner.start();

  int port = 5000;
  std::string topic = "/udp_cam/image_raw/compressed";  // default "compressed-style"
  std::string frame_id = "camera";
  int jpeg_quality = 80;

  pnh.param("port", port, port);
  pnh.param("topic", topic, topic);
  pnh.param("frame_id", frame_id, frame_id);
  pnh.param("jpeg_quality", jpeg_quality, jpeg_quality);

  ros::Publisher pub = nh.advertise<sensor_msgs::CompressedImage>(topic, 1);

  // More stable buffering before demux; low-latency after decode.
  std::string pipeline_str =
      "udpsrc port=" + std::to_string(port) +
      " buffer-size=1048576 do-timestamp=true caps=\"video/mpegts,systemstream=(boolean)true,packetsize=(int)188\" ! "
      "queue max-size-time=2000000000 max-size-buffers=0 max-size-bytes=0 leaky=no ! "
      "tsparse ! "
      "tsdemux name=demux "
      "demux. ! queue max-size-buffers=1 max-size-time=0 max-size-bytes=0 leaky=downstream ! "
      "h264parse config-interval=-1 ! "
      "avdec_h264 ! videoconvert ! video/x-raw,format=BGR ! "
      "appsink name=sink sync=false async=false max-buffers=1 drop=true emit-signals=false";

  gst_init(nullptr, nullptr);

  GError* error = nullptr;
  GstElement* pipeline = gst_parse_launch(pipeline_str.c_str(), &error);
  if (!pipeline) {
    std::string msg = error ? error->message : "unknown gst_parse_launch error";
    if (error) g_error_free(error);
    ROS_FATAL_STREAM("Failed to create pipeline: " << msg);
    return 1;
  }

  GstElement* sink_elem = gst_bin_get_by_name(GST_BIN(pipeline), "sink");
  if (!sink_elem) {
    ROS_FATAL("Pipeline has no element named 'sink'");
    gst_object_unref(pipeline);
    return 1;
  }
  GstAppSink* appsink = GST_APP_SINK(sink_elem);

  GstBus* bus = gst_element_get_bus(pipeline);

  GstStateChangeReturn scr = gst_element_set_state(pipeline, GST_STATE_PLAYING);
  ROS_INFO_STREAM("Pipeline set_state PLAYING returned: " << gst_element_state_change_return_get_name(scr));
  ROS_INFO_STREAM("Publishing topic: " << topic);
  ROS_INFO_STREAM("Pipeline: " << pipeline_str);

  // JPEG params
  std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, jpeg_quality};

  uint64_t published_frames = 0;

  while (ros::ok() && !g_stop) {
    drainBus(bus);

    GstSample* sample = gst_app_sink_try_pull_sample(appsink, 100 * GST_MSECOND);
    if (!sample) {
      if (gst_app_sink_is_eos(appsink)) {
        ROS_INFO("Appsink reached EOS, stopping.");
        break;
      }
      continue;
    }

    GstCaps* caps = gst_sample_get_caps(sample);
    GstBuffer* buffer = gst_sample_get_buffer(sample);
    if (!caps || !buffer) {
      gst_sample_unref(sample);
      continue;
    }

    GstVideoInfo vinfo;
    if (!gst_video_info_from_caps(&vinfo, caps)) {
      gst_sample_unref(sample);
      continue;
    }

    const int width = GST_VIDEO_INFO_WIDTH(&vinfo);
    const int height = GST_VIDEO_INFO_HEIGHT(&vinfo);

    // Use GstVideoFrame mapping (handles stride/memory layout safely)
    GstVideoFrame vframe;
    std::memset(&vframe, 0, sizeof(vframe));
    if (!gst_video_frame_map(&vframe, &vinfo, buffer, GST_MAP_READ)) {
      gst_sample_unref(sample);
      continue;
    }

    const uint8_t* src = static_cast<const uint8_t*>(GST_VIDEO_FRAME_PLANE_DATA(&vframe, 0));
    const int src_stride = GST_VIDEO_FRAME_PLANE_STRIDE(&vframe, 0);

    // Wrap with cv::Mat using stride, then copy to contiguous (required for stable encoding)
    cv::Mat bgr(height, width, CV_8UC3, const_cast<uint8_t*>(src), static_cast<size_t>(src_stride));
    cv::Mat bgr_contig = bgr.clone();

    gst_video_frame_unmap(&vframe);
    gst_sample_unref(sample);

    std::vector<uchar> jpeg;
    if (!cv::imencode(".jpg", bgr_contig, jpeg, params)) {
      ROS_WARN_THROTTLE(2.0, "cv::imencode(.jpg) failed");
      continue;
    }

    sensor_msgs::CompressedImage msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = frame_id;
    msg.format = "jpeg";
    msg.data.assign(jpeg.begin(), jpeg.end());
    pub.publish(msg);

    published_frames++;

    // Heartbeat: proves publish() is being called and whether anyone is subscribed
    ROS_INFO_THROTTLE(1.0, "Published compressed frames=%lu subs=%u (topic=%s)",
                      static_cast<unsigned long>(published_frames),
                      pub.getNumSubscribers(),
                      topic.c_str());
  }

  // If we were stopped via SIGINT, now shutdown ROS cleanly from normal code path.
  if (!ros::isShuttingDown()) {
    ros::shutdown();
  }

  ROS_INFO("Shutting down pipeline...");
  gst_element_set_state(pipeline, GST_STATE_NULL);

  if (bus) gst_object_unref(bus);
  if (sink_elem) gst_object_unref(sink_elem);
  if (pipeline) gst_object_unref(pipeline);

  return 0;
}