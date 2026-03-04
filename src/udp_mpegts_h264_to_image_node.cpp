#include <atomic>
#include <csignal>
#include <cstring>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <sensor_msgs/Image.h>

#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#include <gst/video/video.h>

static std::atomic<bool> g_stop{false};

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
      case GST_MESSAGE_STATE_CHANGED: {
        if (GST_MESSAGE_SRC(msg) && GST_IS_PIPELINE(GST_MESSAGE_SRC(msg))) {
          GstState old_s, new_s, pending_s;
          gst_message_parse_state_changed(msg, &old_s, &new_s, &pending_s);
          ROS_INFO_STREAM("Pipeline state: " << gst_element_state_get_name(old_s)
                                             << " -> " << gst_element_state_get_name(new_s)
                                             << " (pending " << gst_element_state_get_name(pending_s) << ")");
        }
        break;
      }
      default:
        break;
    }

    gst_message_unref(msg);
  }
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "udp_mpegts_h264_to_image_cpp", ros::init_options::NoSigintHandler);
  std::signal(SIGINT, sigintHandler);

  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  int port = 5000;
  std::string topic = "/udp_cam/image_raw";
  std::string frame_id = "camera";

  pnh.param("port", port, port);
  pnh.param("topic", topic, topic);
  pnh.param("frame_id", frame_id, frame_id);

  ros::Publisher pub = nh.advertise<sensor_msgs::Image>(topic, 1);

  // Pipeline notes:
  // - Force MPEG-TS caps on udpsrc (188-byte packets)
  // - tsparse before tsdemux
  // - videoconvert + capsfilter to BGR
  // - appsink drop=true max-buffers=1 for low latency
  // - appsink async=false helps avoid getting stuck in PAUSED preroll on live pipelines
  // - identity silent=false is a debug aid to prove buffers are flowing (remove once stable)
  std::string pipeline_str =
      "udpsrc port=" + std::to_string(port) +
      " buffer-size=0 do-timestamp=true caps=\"video/mpegts,systemstream=(boolean)true,packetsize=(int)188\" ! "
      "identity silent=false ! "
      "queue max-size-buffers=1 max-size-time=0 max-size-bytes=0 leaky=downstream ! "
      "tsparse ! "
      "tsdemux name=demux "
      "demux. ! queue max-size-buffers=1 leaky=downstream ! "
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
  ROS_INFO_STREAM("Pipeline: " << pipeline_str);

  // Wait briefly for PLAYING so we don't block forever without any diagnosis.
  GstState state, pending;
  GstStateChangeReturn gsr = gst_element_get_state(pipeline, &state, &pending, 5 * GST_SECOND);
  ROS_INFO_STREAM("get_state returned: " << gst_element_state_change_return_get_name(gsr)
                                         << " state=" << gst_element_state_get_name(state)
                                         << " pending=" << gst_element_state_get_name(pending));

  while (ros::ok() && !g_stop) {
    drainBus(bus);

    // Blocks until a decoded video frame arrives at appsink.
    GstSample* sample = gst_app_sink_pull_sample(appsink);
    if (!sample) continue;

    GstCaps* caps = gst_sample_get_caps(sample);
    GstBuffer* buffer = gst_sample_get_buffer(sample);
    if (!caps || !buffer) {
      gst_sample_unref(sample);
      continue;
    }

    ROS_INFO_STREAM_THROTTLE(5.0, "appsink caps: " << gst_caps_to_string(caps));

    GstVideoInfo vinfo;
    if (!gst_video_info_from_caps(&vinfo, caps)) {
      ROS_WARN_THROTTLE(2.0, "Failed to parse video caps");
      gst_sample_unref(sample);
      continue;
    }

    const int width = GST_VIDEO_INFO_WIDTH(&vinfo);
    const int height = GST_VIDEO_INFO_HEIGHT(&vinfo);
    const int src_stride = GST_VIDEO_INFO_PLANE_STRIDE(&vinfo, 0);
    const int dst_step = width * 3;

    GstMapInfo map;
    if (!gst_buffer_map(buffer, &map, GST_MAP_READ)) {
      gst_sample_unref(sample);
      continue;
    }

    // Copy row-by-row to tightly packed BGR8 (eliminates padding/stride artifacts).
    std::vector<uint8_t> out;
    out.resize(static_cast<size_t>(dst_step) * static_cast<size_t>(height));

    const uint8_t* src = static_cast<const uint8_t*>(map.data);
    uint8_t* dst = out.data();

    for (int y = 0; y < height; ++y) {
      std::memcpy(dst + static_cast<size_t>(y) * dst_step,
                  src + static_cast<size_t>(y) * src_stride,
                  dst_step);
    }

    gst_buffer_unmap(buffer, &map);

    sensor_msgs::Image msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = frame_id;
    msg.height = height;
    msg.width = width;
    msg.encoding = "bgr8";
    msg.is_bigendian = 0;
    msg.step = dst_step;
    msg.data = std::move(out);

    pub.publish(msg);
    gst_sample_unref(sample);

    ros::spinOnce();
  }

  ROS_INFO("Shutting down pipeline...");
  gst_element_set_state(pipeline, GST_STATE_NULL);

  if (bus) gst_object_unref(bus);
  if (sink_elem) gst_object_unref(sink_elem);
  if (pipeline) gst_object_unref(pipeline);

  return 0;
}