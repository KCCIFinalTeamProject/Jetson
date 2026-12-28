#pragma once

#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#include <opencv2/core.hpp>
#include <string>

using namespace std;

// Jetson CSI 카메라를 GStreamer로 열고 프레임을 읽어오는 클래스
class Camera {
public:
    explicit Camera(int sensor_id);
    ~Camera();

    // 카메라 실행 및 정지
    void start();
    void stop();

    // 카메라 오류 메시지 확인 (오류 시 예외 발생)
    void check_error();

    // 추론용 / 프리뷰용 프레임 1장 읽기 (실패/타임아웃 시 빈 Mat 반환)
    cv::Mat read_infer_frame();
    cv::Mat read_preview_frame();

    string name() const { return label_; }

private:
    cv::Mat read_from_sink(GstAppSink* sink);

    string label_;
    GstElement* pipeline_ = nullptr;
    GstBus* bus_ = nullptr;
    GstAppSink* infer_sink_ = nullptr;
    GstAppSink* preview_sink_ = nullptr;
};
