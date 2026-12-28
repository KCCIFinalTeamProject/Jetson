#include "yolo_trt.h"

#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

static void check_cuda(cudaError_t err, const char* step_name) {
    if (err != cudaSuccess) {
        throw runtime_error(string(step_name) + " 오류: " + cudaGetErrorString(err));
    }
}

double now_seconds() {
    auto now = chrono::steady_clock::now().time_since_epoch();
    return chrono::duration<double>(now).count();
}

void TrtLogger::log(Severity severity, const char* msg) noexcept {
    if (severity <= Severity::kWARNING) {
        cerr << "[TRT] " << msg << "\n";
    }
}

YoloDetector::YoloDetector(const string& engine_path, int imgsz, int person_class_id)
    : imgsz_(imgsz), person_id_(person_class_id) {
    // 1. .engine 파일 전체를 메모리로 읽기
    ifstream file(engine_path, ios::binary | ios::ate);
    if (!file.is_open()) {
        throw runtime_error("엔진 파일을 열 수 없습니다: " + engine_path);
    }
    size_t file_size = static_cast<size_t>(file.tellg());
    file.seekg(0, ios::beg);

    vector<char> buffer(file_size);
    if (!file.read(buffer.data(), static_cast<streamsize>(file_size))) {
        throw runtime_error("엔진 파일을 읽을 수 없습니다: " + engine_path);
    }

    // Ultralytics가 만든 .engine 파일은 앞부분에 4바이트 길이 + JSON 메타데이터가 붙어 있음
    size_t offset = 0;
    if (file_size > 8) {
        uint32_t meta_len = 0;
        memcpy(&meta_len, buffer.data(), sizeof(meta_len));
        if (meta_len > 0 && static_cast<size_t>(meta_len) + 4 < file_size && buffer[4] == '{') {
            offset = 4 + static_cast<size_t>(meta_len);
        }
    }

    // 2. TensorRT 런타임, 엔진, 실행 컨텍스트 생성
    runtime_ = nvinfer1::createInferRuntime(logger_);
    if (runtime_ == nullptr) {
        throw runtime_error("TensorRT 런타임 생성 실패");
    }

    engine_ = runtime_->deserializeCudaEngine(buffer.data() + offset, file_size - offset);
    if (engine_ == nullptr) {
        throw runtime_error("TensorRT 엔진 로드 실패: " + engine_path);
    }

    context_ = engine_->createExecutionContext();
    if (context_ == nullptr) {
        throw runtime_error("TensorRT 실행 컨텍스트 생성 실패");
    }

    // 3. 입력/출력 텐서 이름과 크기 확인
    for (int i = 0; i < engine_->getNbIOTensors(); ++i) {
        const char* name = engine_->getIOTensorName(i);
        auto mode = engine_->getTensorIOMode(name);
        auto dims = engine_->getTensorShape(name);
        if (mode == nvinfer1::TensorIOMode::kINPUT) {
            input_name_ = name;
            input_dims_ = dims;
        } else {
            output_name_ = name;
            output_dims_ = dims;
        }
    }
    if (input_name_.empty() || output_name_.empty()) {
        throw runtime_error("엔진의 입력/출력 텐서를 찾을 수 없습니다.");
    }
    if (input_dims_.nbDims == 4 && input_dims_.d[2] > 0) {
        imgsz_ = static_cast<int>(input_dims_.d[2]);
    }

    size_t input_count = 1;
    for (int i = 0; i < input_dims_.nbDims; ++i) {
        input_count *= static_cast<size_t>(max<int64_t>(1, input_dims_.d[i]));
    }
    size_t output_count = 1;
    for (int i = 0; i < output_dims_.nbDims; ++i) {
        output_count *= static_cast<size_t>(max<int64_t>(1, output_dims_.d[i]));
    }

    // 4. CPU/GPU 버퍼 및 CUDA 스트림 할당
    cpu_input_.resize(input_count);
    cpu_output_.resize(output_count);
    check_cuda(cudaMalloc(&gpu_input_, input_count * sizeof(float)), "GPU 입력 메모리 할당");
    check_cuda(cudaMalloc(&gpu_output_, output_count * sizeof(float)), "GPU 출력 메모리 할당");
    check_cuda(cudaStreamCreate(&stream_), "CUDA 스트림 생성");

    context_->setTensorAddress(input_name_.c_str(), gpu_input_);
    context_->setTensorAddress(output_name_.c_str(), gpu_output_);
}

YoloDetector::~YoloDetector() {
    if (stream_ != nullptr) cudaStreamDestroy(stream_);
    if (gpu_input_ != nullptr) cudaFree(gpu_input_);
    if (gpu_output_ != nullptr) cudaFree(gpu_output_);
    delete context_;
    delete engine_;
    delete runtime_;
}

void YoloDetector::preprocess(const cv::Mat& frame, float& scale, float& pad_x, float& pad_y) {
    // 비율을 유지하며 imgsz x imgsz 크기에 맞춤 (레터박스)
    scale = min(static_cast<float>(imgsz_) / frame.cols,
                static_cast<float>(imgsz_) / frame.rows);
    int new_w = static_cast<int>(round(frame.cols * scale));
    int new_h = static_cast<int>(round(frame.rows * scale));
    pad_x = (imgsz_ - new_w) * 0.5f;
    pad_y = (imgsz_ - new_h) * 0.5f;

    cv::Mat resized;
    cv::resize(frame, resized, cv::Size(new_w, new_h), 0, 0, cv::INTER_LINEAR);

    cv::Mat canvas(imgsz_, imgsz_, CV_8UC3, cv::Scalar(114, 114, 114));
    cv::Rect roi(static_cast<int>(floor(pad_x)), static_cast<int>(floor(pad_y)), new_w, new_h);
    resized.copyTo(canvas(roi));

    // BGR -> RGB 변환 및 0~1 정규화 (CHW 순서로 저장)
    cv::Mat rgb;
    cv::cvtColor(canvas, rgb, cv::COLOR_BGR2RGB);

    size_t plane_size = static_cast<size_t>(imgsz_) * imgsz_;
    float* r_plane = cpu_input_.data();
    float* g_plane = r_plane + plane_size;
    float* b_plane = g_plane + plane_size;
    const float inv255 = 1.0f / 255.0f;

    for (int y = 0; y < imgsz_; ++y) {
        const uint8_t* row = rgb.ptr<uint8_t>(y);
        for (int x = 0; x < imgsz_; ++x) {
            size_t idx = static_cast<size_t>(y) * imgsz_ + x;
            r_plane[idx] = row[x * 3 + 0] * inv255;
            g_plane[idx] = row[x * 3 + 1] * inv255;
            b_plane[idx] = row[x * 3 + 2] * inv255;
        }
    }
}

vector<PersonBox> YoloDetector::postprocess(float conf_thresh, float iou_thresh,
                                            float scale, float pad_x, float pad_y) {
    // 출력 텐서 구조: [1, 4 + 클래스수, 후보박스수]
    int num_channels = static_cast<int>(output_dims_.d[1]);
    int num_anchors = static_cast<int>(output_dims_.d[2]);
    if (4 + person_id_ >= num_channels) {
        throw runtime_error("모델 출력에 person 클래스가 포함되어 있지 않습니다.");
    }

    vector<cv::Rect2d> candidates;
    vector<float> scores;

    for (int i = 0; i < num_anchors; ++i) {
        float score = cpu_output_[(4 + person_id_) * num_anchors + i];
        if (score < conf_thresh) {
            continue;
        }

        float cx = cpu_output_[0 * num_anchors + i];
        float cy = cpu_output_[1 * num_anchors + i];
        float bw = cpu_output_[2 * num_anchors + i];
        float bh = cpu_output_[3 * num_anchors + i];

        // 레터박스 좌표를 원본 프레임 좌표로 복원
        float x1 = (cx - bw * 0.5f - pad_x) / scale;
        float y1 = (cy - bh * 0.5f - pad_y) / scale;
        float x2 = (cx + bw * 0.5f - pad_x) / scale;
        float y2 = (cy + bh * 0.5f - pad_y) / scale;

        candidates.emplace_back(x1, y1, x2 - x1, y2 - y1);
        scores.push_back(score);
    }

    // 겹치는 박스 제거 (NMS)
    vector<int> keep_indices;
    cv::dnn::NMSBoxes(candidates, scores, conf_thresh, iou_thresh, keep_indices);

    vector<PersonBox> results;
    for (int idx : keep_indices) {
        const cv::Rect2d& r = candidates[idx];
        PersonBox box;
        box.x1 = static_cast<float>(r.x);
        box.y1 = static_cast<float>(r.y);
        box.x2 = static_cast<float>(r.x + r.width);
        box.y2 = static_cast<float>(r.y + r.height);
        box.confidence = scores[idx];
        results.push_back(box);
    }
    return results;
}

vector<PersonBox> YoloDetector::detect(const cv::Mat& frame, float conf_thresh,
                                       float iou_thresh, DetectTiming* timing) {
    double t0 = (timing != nullptr) ? now_seconds() : 0.0;

    float scale = 1.0f, pad_x = 0.0f, pad_y = 0.0f;
    preprocess(frame, scale, pad_x, pad_y);
    double t1 = (timing != nullptr) ? now_seconds() : 0.0;

    // CPU -> GPU 복사, 추론 실행, GPU -> CPU 복사
    check_cuda(cudaMemcpyAsync(gpu_input_, cpu_input_.data(),
                               cpu_input_.size() * sizeof(float),
                               cudaMemcpyHostToDevice, stream_),
               "입력 복사");

    if (!context_->enqueueV3(stream_)) {
        throw runtime_error("TensorRT 추론(enqueueV3) 실패");
    }

    check_cuda(cudaMemcpyAsync(cpu_output_.data(), gpu_output_,
                               cpu_output_.size() * sizeof(float),
                               cudaMemcpyDeviceToHost, stream_),
               "출력 복사");
    check_cuda(cudaStreamSynchronize(stream_), "CUDA 동기화");
    double t2 = (timing != nullptr) ? now_seconds() : 0.0;

    vector<PersonBox> boxes = postprocess(conf_thresh, iou_thresh, scale, pad_x, pad_y);
    if (timing != nullptr) {
        double t3 = now_seconds();
        timing->preprocess_ms = (t1 - t0) * 1000.0;
        timing->trt_ms = (t2 - t1) * 1000.0;
        timing->postprocess_ms = (t3 - t2) * 1000.0;
        timing->total_ms = (t3 - t0) * 1000.0;
    }
    return boxes;
}

void draw_person_boxes(cv::Mat& frame, const DetectionResult& result, double max_age_sec) {
    if (result.frame_height != frame.rows || result.frame_width != frame.cols) {
        return;
    }
    if (now_seconds() - result.timestamp > max_age_sec) {
        return;
    }

    const cv::Scalar green(48, 216, 80);
    for (const PersonBox& box : result.boxes) {
        int left = clamp(static_cast<int>(lround(box.x1)), 0, frame.cols - 1);
        int right = clamp(static_cast<int>(lround(box.x2)), 0, frame.cols - 1);
        int top = clamp(static_cast<int>(lround(box.y1)), 0, frame.rows - 1);
        int bottom = clamp(static_cast<int>(lround(box.y2)), 0, frame.rows - 1);

        cv::rectangle(frame, cv::Point(left, top), cv::Point(right, bottom), green, 2);

        ostringstream text;
        text << "person " << fixed << setprecision(2) << box.confidence;
        cv::putText(frame, text.str(), cv::Point(left, max(14, top - 5)),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, green, 1, cv::LINE_AA);
    }
}
