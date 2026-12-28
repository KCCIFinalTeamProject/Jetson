#pragma once

#include <NvInfer.h>
#include <cuda_runtime.h>
#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#include <opencv2/core.hpp>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using namespace std;

double monotonic_sec();

class FrameBuffer {
public:
    void add_viewer();
    void remove_viewer();
    bool has_viewers() const;
    void update(vector<uint8_t> jpeg);
    bool wait_next(uint64_t& last_seq, vector<uint8_t>& out_jpeg);
    void stop();

private:
    mutable mutex mu_;
    condition_variable cv_;
    vector<uint8_t> jpeg_;
    uint64_t seq_{0};
    int viewers_{0};
    bool stopped_{false};
};

class MjpegServer {
public:
    MjpegServer(const string& host, int port, FrameBuffer& frames);
    ~MjpegServer();

    MjpegServer(const MjpegServer&) = delete;
    MjpegServer& operator=(const MjpegServer&) = delete;

    void stop();

private:
    static bool send_all(int fd, const void* data, size_t len);
    void accept_loop();
    void handle_client(int fd);

    FrameBuffer& frames_;
    int listen_fd_{-1};
    atomic<bool> stopped_{false};
    thread accept_thread_;
};

string build_pipeline(int sensor_id);

class GstCamera {
public:
    explicit GstCamera(int sensor_id);
    ~GstCamera();

    GstCamera(const GstCamera&) = delete;
    GstCamera& operator=(const GstCamera&) = delete;

    void start();
    void check_bus();
    cv::Mat read(GstAppSink* sink);
    void stop();

    const string& label() const { return label_; }
    GstAppSink* infer_sink() const { return infer_sink_; }
    GstAppSink* preview_sink() const { return preview_sink_; }

private:
    string label_;
    GstElement* pipeline_{nullptr};
    GstBus* bus_{nullptr};
    GstAppSink* infer_sink_{nullptr};
    GstAppSink* preview_sink_{nullptr};
};

struct Box {
    float x1;
    float y1;
    float x2;
    float y2;
    float confidence;
};

struct Detections {
    int rows{0};
    int cols{0};
    double timestamp{0.0};
    vector<Box> boxes;
};

class TrtLogger final : public nvinfer1::ILogger {
public:
    void log(Severity severity, const char* msg) noexcept override;
};

class TrtYoloDetector {
public:
    TrtYoloDetector(const string& engine_path, int imgsz, int person_id = 0);
    ~TrtYoloDetector();

    TrtYoloDetector(const TrtYoloDetector&) = delete;
    TrtYoloDetector& operator=(const TrtYoloDetector&) = delete;

    vector<Box> predict(const cv::Mat& bgr, float conf_thresh, float iou_thresh = 0.45f);

private:
    struct TrtDeleter {
        template <typename T>
        void operator()(T* ptr) const {
            delete ptr;
        }
    };

    TrtLogger logger_;
    unique_ptr<nvinfer1::IRuntime, TrtDeleter> runtime_;
    unique_ptr<nvinfer1::ICudaEngine, TrtDeleter> engine_;
    unique_ptr<nvinfer1::IExecutionContext, TrtDeleter> context_;
    cudaStream_t stream_{nullptr};
    void* dev_input_{nullptr};
    void* dev_output_{nullptr};
    vector<float> host_input_;
    vector<float> host_output_;
    string input_name_;
    string output_name_;
    nvinfer1::Dims input_dims_{};
    nvinfer1::Dims output_dims_{};
    int imgsz_{640};
    int person_id_{0};
};

struct Args {
    int sensor_id = 0;
    string model = "yolov8n.engine";
    string device = "0";
    bool export_engine = false;
    int imgsz = 640;
    float conf = 0.35f;
    double infer_fps = 8.0;
    double preview_fps = 30.0;
    int jpeg_quality = 80;
    double frame_timeout = 12.0;
    bool no_gui = false;
    string host = "0.0.0.0";
    int port = 8080;
};

void draw_detections(cv::Mat& frame, const shared_ptr<const Detections>& result, double max_age);
void print_help(const char* prog);
Args parse_args(int argc, char** argv);
void run(const Args& args);
