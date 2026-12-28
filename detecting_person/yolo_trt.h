#pragma once

#include <NvInfer.h>
#include <cuda_runtime.h>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

using namespace std;

// 감지된 사람 1명의 박스 좌표와 신뢰도
struct PersonBox {
    float x1 = 0;
    float y1 = 0;
    float x2 = 0;
    float y2 = 0;
    float confidence = 0;
};

// 한 프레임의 추론 결과 묶음
struct DetectionResult {
    int frame_height = 0;
    int frame_width = 0;
    double timestamp = 0.0;
    vector<PersonBox> boxes;
};

// 단계별 추론 지연시간(ms) 측정 결과
struct DetectTiming {
    double preprocess_ms = 0.0;
    double trt_ms = 0.0;
    double postprocess_ms = 0.0;
    double total_ms = 0.0;
};

// TensorRT 경고/오류 메시지 출력용 로거
class TrtLogger : public nvinfer1::ILogger {
public:
    void log(Severity severity, const char* msg) noexcept override;
};

// TensorRT .engine 파일로 YOLOv8 사람 인식을 수행하는 클래스
class YoloDetector {
public:
    YoloDetector(const string& engine_path, int imgsz, int person_class_id = 0);
    ~YoloDetector();

    // BGR 이미지를 입력받아 사람 박스 목록 반환
    vector<PersonBox> detect(const cv::Mat& frame, float conf_thresh,
                             float iou_thresh = 0.45f,
                             DetectTiming* timing = nullptr);

private:
    void preprocess(const cv::Mat& frame, float& scale, float& pad_x, float& pad_y);
    vector<PersonBox> postprocess(float conf_thresh, float iou_thresh,
                                  float scale, float pad_x, float pad_y);

    TrtLogger logger_;
    nvinfer1::IRuntime* runtime_ = nullptr;
    nvinfer1::ICudaEngine* engine_ = nullptr;
    nvinfer1::IExecutionContext* context_ = nullptr;

    cudaStream_t stream_ = nullptr;
    void* gpu_input_ = nullptr;
    void* gpu_output_ = nullptr;

    vector<float> cpu_input_;
    vector<float> cpu_output_;

    string input_name_;
    string output_name_;
    nvinfer1::Dims input_dims_{};
    nvinfer1::Dims output_dims_{};

    int imgsz_ = 640;
    int person_id_ = 0;
};

// 현재 시간(초 단위) 반환
double now_seconds();

// 영상 위에 사람 박스와 점수 그리기
void draw_person_boxes(cv::Mat& frame, const DetectionResult& result, double max_age_sec);
