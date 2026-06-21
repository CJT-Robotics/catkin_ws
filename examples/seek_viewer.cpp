// Seek Thermal Viewer/Streamer
// http://github.com/fnoop/maverick

#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include "seek.h"
#include "SeekCam.h"
#include <iostream>
#include <string>
#include <signal.h>
#include <memory>
#include "args.h"
#include <sstream>
#include <fcntl.h>

#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>

#ifdef __linux__
#include <linux/videodev2.h>
#include <unistd.h>
#include <sys/ioctl.h>
#endif

using namespace cv;
using namespace LibSeek;

bool auto_exposure_lock = false;

// Normalize the image so that it uses the full color space available for display. 
void normalize(Mat &inframe) {
    static double min =-1, max = -1;
    static float multiplier = -1;

    if (auto_exposure_lock) {
        if (min == -1) {
            cv::minMaxLoc(inframe, &min, &max);
            multiplier = 65535 / (max - min);
        }
        for (int y = 0; y < inframe.rows; y++) {
            for (int x = 0; x < inframe.cols; x++) {
                uint16_t val = inframe.at<uint16_t>(y, x);
                if (val > max) {
                    val = 65535;
                } else if (val < min) {
                    val = 0;
                } else {
                    val = (val - min) * multiplier;
                }
                inframe.at<uint16_t>(y, x) = val;
            }
        }
    } else {
        normalize(inframe, inframe, 0, 65535, NORM_MINMAX);
        min = -1;
    }
}

// Function to process a raw (corrected) seek frame
void process_frame(Mat &inframe, Mat &outframe, float scale, int colormap, int rotate) {
    Mat frame_g8; // Transient Mat containers for processing

    normalize(inframe);

    // Convert seek CV_16UC1 to CV_8UC1
    inframe.convertTo(frame_g8, CV_8UC1, 1.0/256.0 );

    // Rotate image
    if (rotate == 90) {
        transpose(frame_g8, frame_g8);
        flip(frame_g8, frame_g8, 1);
    } else if (rotate == 180) {
        flip(frame_g8, frame_g8, -1);
    } else if (rotate == 270) {
        transpose(frame_g8, frame_g8);
        flip(frame_g8, frame_g8, 0);
    }

    // Resize image
    if (scale != 1.0) {
        resize(frame_g8, frame_g8, Size(), scale, scale, INTER_LINEAR);
    }

    // Apply colormap
    if (colormap != -1) {
        applyColorMap(frame_g8, outframe, colormap);
    } else {
        cv::cvtColor(frame_g8, outframe, cv::COLOR_GRAY2BGR);
    }
}

#ifdef __linux__
// Function to setup output to a v4l2 device
int setup_v4l2(std::string output, int width, int height) {
    int v4l2 = open(output.c_str(), O_RDWR); 
    if(v4l2 < 0) {
        std::cout << "Error opening v4l2 device: " << strerror(errno) << std::endl;
        exit(1);
    }

    struct v4l2_format v;
    int t;
    v.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    t = ioctl(v4l2, VIDIOC_G_FMT, &v);
    if( t < 0 ) {
        std::cout << "VIDIOC_G_FMT error: " << strerror(errno) << std::endl;
        exit(t);
    }
    
    v.fmt.pix.width = width;
    v.fmt.pix.height = height;
    v.fmt.pix.pixelformat = V4L2_PIX_FMT_RGB24;
    v.fmt.pix.sizeimage = width * height * 3;
    t = ioctl(v4l2, VIDIOC_S_FMT, &v);
    if( t < 0 ) {
        std::cout << "VIDIOC_S_FMT error: " << strerror(errno) << std::endl;
        exit(t);
    }

    std::cout << "Opened v4l2 device" << std::endl;
    return v4l2;
}

void v4l2_out(int v4l2, Mat& outframe) {
    cvtColor(outframe, outframe, COLOR_BGR2RGB);
    int framesize = outframe.total() * outframe.elemSize();
    int written = write(v4l2, outframe.data, framesize);
    if (written < 0) {
        std::cout << "Error writing v4l2 device" << std::endl;
        close(v4l2);
        exit(1);
    }
}
#else
int setup_v4l2(std::string output, int width, int height) {
    std::cout << "v4l2 is not supported on this platform" << std::endl;
    exit(1);
    return -1; 
}
void v4l2_out(int v4l2, Mat& outframe) {}
#endif // __linux__


int main(int argc, char** argv) {
    ros::init(argc, argv, "seek_thermal_node");
    ros::NodeHandle nh;
    image_transport::ImageTransport it(nh);
    image_transport::Publisher pub = it.advertise("seek/image_raw", 1);

    // Setup arguments for parser
    args::ArgumentParser parser("Seek Thermal Streamer");
    args::HelpFlag help(parser, "help", "Display this help menu", {'h', "help"});
    args::ValueFlag<std::string> _mode(parser, "mode", "The mode to use - v4l2, file, ros (default)", {'m', "mode"});
    args::ValueFlag<std::string> _output(parser, "output", "Name of the file or video device to write to", {'o', "output"});
    args::ValueFlag<std::string> _ffc(parser, "FFC", "Additional Flat Field calibration - provide ffc file", {'F', "FFC"});
    args::ValueFlag<int> _fps(parser, "fps", "Video Output FPS - Kludge factor", {'f', "fps"});
    args::ValueFlag<float> _scale(parser, "scaling", "Output Scaling - multiple of original image", {'s', "scale"});
    args::ValueFlag<int> _colormap(parser, "colormap", "Color Map - number between 0 and 21", { 'c', "colormap" });
    args::ValueFlag<int> _rotate(parser, "rotate", "Rotation - 0, 90, 180 or 270 (default) degrees", {'r', "rotate"});
    args::ValueFlag<std::string> _camtype(parser, "camtype", "Seek Thermal Camera Model - seek or seekpro", {'t', "camtype"});

    // Parse arguments
    try {
        parser.ParseCLI(argc, argv);
    }
    catch (args::Help) {
        std::cout << parser;
        return 0;
    }
    catch (args::ParseError e) {
        std::cerr << e.what() << std::endl;
        std::cerr << parser;
        return 1;
    }
    catch (args::ValidationError e) {
        std::cerr << e.what() << std::endl;
        std::cerr << parser;
        return 1;
    }
    
    float scale = 1.0;
    if (_scale) scale = args::get(_scale);

    std::string mode = "ros";
    if (_mode) mode = args::get(_mode);

    std::string camtype = "seek";
    if (_camtype) camtype = args::get(_camtype);

    int fps = 7;
    if (_fps) fps = args::get(_fps);

    int colormap = 2;
    if (_colormap) colormap = args::get(_colormap);

    int rotate = 270;
    if (_rotate) rotate = args::get(_rotate);

    std::string output = "";
    if (_output) output = args::get(_output);

    if (output.empty()) {
        if (mode == "v4l2") {
            std::cout << "Please specify a video device to output to eg: /dev/video0" << std::endl;
            return 1;
        } else if (mode == "file") {
            std::cout << "Please specify a file to save the output to eg: seek.mp4" << std::endl;
            return 1;
        }
    }

    // Setup seek camera
    LibSeek::SeekCam* seek;
    LibSeek::SeekThermalPro seekpro(args::get(_ffc));
    LibSeek::SeekThermal seekclassic(args::get(_ffc));
    if (camtype == "seekpro") {
        seek = &seekpro;
    } else {
        seek = &seekclassic;
    }

    if (!seek->open()) {
        std::cout << "Error accessing camera" << std::endl;
        return 1;
    }

    Mat seekframe, outframe;

    if (!seek->read(seekframe)) {
        std::cout << "Failed to read initial frame from camera, exiting" << std::endl;
        return 1;
    }

    process_frame(seekframe, outframe, scale, colormap, rotate);

    int v4l2 = -1;
    if (mode == "v4l2") {
        v4l2 = setup_v4l2(output, outframe.size().width, outframe.size().height);
    }

    VideoWriter writer;
    if (mode == "file") {
#if CV_MAJOR_VERSION > 2
        writer.open(output, VideoWriter::fourcc('F', 'M', 'P', '4'), fps, Size(outframe.cols, outframe.rows));
#else  
        writer.open(output, CV_FOURCC('F', 'M', 'P', '4'), fps, Size(outframe.cols, outframe.rows));
#endif
        if (!writer.isOpened()) {
            std::cerr << "Error can't create video writer" << std::endl;
            return 1;
        }
        std::cout << "Video stream created, dimension: " << outframe.cols << "x" << outframe.rows << ", fps:" << fps << std::endl;
    }

    std::cout << "ROS-Stream gestartet. Veröffentliche auf Topic: /seek/image_raw" << std::endl;

    while (ros::ok()) {

        if (!seek->read(seekframe)) {
            std::cout << "Failed to read frame from camera, exiting" << std::endl;
            return 1;
        }

        process_frame(seekframe, outframe, scale, colormap, rotate);

        sensor_msgs::ImagePtr msg = cv_bridge::CvImage(std_msgs::Header(), "bgr8", outframe).toImageMsg();
        msg->header.stamp = ros::Time::now();
        pub.publish(msg);
        
        ros::spinOnce();

        if (mode == "v4l2") {
            v4l2_out(v4l2, outframe);
        } else if (mode == "file") {
            writer << outframe;
        }
    }

    std::cout << "Node shut down" << std::endl;
    return 0;
}