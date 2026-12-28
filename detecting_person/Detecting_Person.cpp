// Jetson CSI 카메라 + TensorRT YOLOv8 실시간 사람 인식 메인 프로그램

#include "camera.h"
#include "web_preview.h"
#include "yolo_trt.h"

#include <cuda_runtime.h>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace std;

// Ctrl+C 신호가 들어오면 true로 바뀌어 안전하게 종료함
static atomic<bool> g_stop_requested{false};

static void on_sigint(int) {
    g_stop_requested = true;
}

// 실행 옵션 구조체
struct AppConfig {
    int sensor_id = 0;
    string model = "yolov8n_trt10.engine";
    int device = 0;
    bool export_engine = false;
    int imgsz = 640;
    float conf = 0.35f;
    double infer_fps = 8.0;
    double preview_fps = 30.0;
    int jpeg_quality = 80;
    double frame_timeout = 12.0;
    bool no_gui = false;
    bool perf = false;
    string host = "0.0.0.0";
    int port = 8080;
};

static void print_help(const char* prog) {
    cout << "사용법: " << prog << " [옵션]\n\n"
         << "옵션:\n"
         << "  -h, --help                 도움말 출력\n"
         << "  --sensor-id N              Jetson CSI 카메라 번호 (기본값: 0)\n"
         << "  --model PATH               TensorRT .engine 파일 경로\n"
         << "  --device N                 CUDA GPU 번호 (기본값: 0)\n"
         << "  --export-engine            .onnx 모델을 .engine(FP16)으로 변환 후 종료\n"
         << "  --imgsz N                  YOLO 입력 크기 (기본값: 640)\n"
         << "  --conf FLOAT               신뢰도 임계값 0~1 (기본값: 0.35)\n"
         << "  --infer-fps FPS            초당 최대 추론 횟수 (기본값: 8)\n"
         << "  --preview-fps FPS          초당 최대 프리뷰 FPS (기본값: 30)\n"
         << "  --jpeg-quality N           웹 JPEG 화질 1~100 (기본값: 80)\n"
         << "  --frame-timeout SEC        카메라 응답 대기 시간 (기본값: 12)\n"
         << "  --no-gui                   OpenCV 창 띄우지 않고 웹 프리뷰만 사용\n"
         << "  --perf                     FPS 및 단계별 지연시간(ms) 성능 측정 출력\n"
         << "  --host IP                  웹 프리뷰 바인딩 IP (기본값: 0.0.0.0)\n"
         << "  --port PORT                웹 프리뷰 포트, 0이면 끔 (기본값: 8080)\n";
}

static AppConfig parse_args(int argc, char** argv) {
    AppConfig cfg;
    for (int i = 1; i < argc; ++i) {
        string arg = argv[i];
        auto next_val = [&]() -> string {
            if (i + 1 >= argc) throw runtime_error(arg + " 옵션에 값이 없습니다.");
            return argv[++i];
        };

        if (arg == "-h" || arg == "--help") {
            print_help(argv[0]);
            exit(0);
        } else if (arg == "--sensor-id") cfg.sensor_id = stoi(next_val());
        else if (arg == "--model") cfg.model = next_val();
        else if (arg == "--device") {
            string d = next_val();
            cfg.device = (d == "auto") ? 0 : stoi(d);
        }
        else if (arg == "--export-engine") cfg.export_engine = true;
        else if (arg == "--imgsz") cfg.imgsz = stoi(next_val());
        else if (arg == "--conf") cfg.conf = stof(next_val());
        else if (arg == "--infer-fps") cfg.infer_fps = stod(next_val());
        else if (arg == "--preview-fps") cfg.preview_fps = stod(next_val());
        else if (arg == "--jpeg-quality") cfg.jpeg_quality = stoi(next_val());
        else if (arg == "--frame-timeout") cfg.frame_timeout = stod(next_val());
        else if (arg == "--no-gui") cfg.no_gui = true;
        else if (arg == "--perf") cfg.perf = true;
        else if (arg == "--host") cfg.host = next_val();
        else if (arg == "--port") cfg.port = stoi(next_val());
        else throw runtime_error("알 수 없는 옵션: " + arg);
    }

    if (cfg.sensor_id < 0) throw runtime_error("--sensor-id는 0 이상이어야 합니다.");
    if (cfg.conf < 0.0f || cfg.conf > 1.0f) throw runtime_error("--conf는 0~1 사이여야 합니다.");
    if (cfg.port < 0 || cfg.port > 65535) throw runtime_error("--port는 0~65535 사이여야 합니다.");
    if (cfg.jpeg_quality < 1 || cfg.jpeg_quality > 100) throw runtime_error("--jpeg-quality는 1~100 사이여야 합니다.");
    if (cfg.infer_fps <= 0 || cfg.preview_fps <= 0 || cfg.frame_timeout <= 0) {
        throw runtime_error("FPS와 --frame-timeout은 양수여야 합니다.");
    }
    return cfg;
}

static void export_onnx_to_engine(const filesystem::path& onnx_path) {
    filesystem::path out_engine = onnx_path;
    out_engine.replace_extension(".engine");

    string cmd = "trtexec --onnx=\"" + onnx_path.string() +
                 "\" --saveEngine=\"" + out_engine.string() + "\" --fp16";
    if (system(cmd.c_str()) != 0) {
        throw runtime_error("trtexec 엔진 변환 실패");
    }
    cout << "TensorRT FP16 엔진 생성 완료: " << out_engine << endl;
}

struct PerfSnapshot {
    double infer_fps = 0.0;
    double max_infer_fps = 0.0;
    double pre_ms = 0.0;
    double trt_ms = 0.0;
    double post_ms = 0.0;
    double total_ms = 0.0;
    double preview_fps = 0.0;
    double jpeg_ms = 0.0;
    int persons = 0;
    int viewers = 0;
    bool valid = false;
};

class PerfTracker {
public:
    explicit PerfTracker(double start_time)
        : run_start_(start_time), win_start_(start_time) {}

    void record_infer(const DetectTiming& t, int persons) {
        lock_guard<mutex> lock(mu_);
        win_infer_count_++;
        win_pre_ms_ += t.preprocess_ms;
        win_trt_ms_ += t.trt_ms;
        win_post_ms_ += t.postprocess_ms;
        win_total_ms_ += t.total_ms;

        total_infer_count_++;
        sum_pre_ms_ += t.preprocess_ms;
        sum_trt_ms_ += t.trt_ms;
        sum_post_ms_ += t.postprocess_ms;
        sum_total_ms_ += t.total_ms;
        min_total_ms_ = min(min_total_ms_, t.total_ms);
        max_total_ms_ = max(max_total_ms_, t.total_ms);
        latest_persons_ = persons;
    }

    void record_preview(double jpeg_ms, bool did_jpeg) {
        lock_guard<mutex> lock(mu_);
        win_preview_count_++;
        total_preview_count_++;
        if (did_jpeg) {
            win_jpeg_count_++;
            win_jpeg_ms_ += jpeg_ms;
            total_jpeg_count_++;
            sum_jpeg_ms_ += jpeg_ms;
        }
    }

    bool maybe_roll_window(double now, int viewers, PerfSnapshot& out) {
        lock_guard<mutex> lock(mu_);
        double elapsed = now - win_start_;
        if (elapsed < 1.0) {
            return false;
        }

        PerfSnapshot snap;
        snap.infer_fps = win_infer_count_ / elapsed;
        if (win_infer_count_ > 0) {
            snap.pre_ms = win_pre_ms_ / win_infer_count_;
            snap.trt_ms = win_trt_ms_ / win_infer_count_;
            snap.post_ms = win_post_ms_ / win_infer_count_;
            snap.total_ms = win_total_ms_ / win_infer_count_;
            snap.max_infer_fps = (snap.total_ms > 0.0) ? (1000.0 / snap.total_ms) : 0.0;
        }
        snap.preview_fps = win_preview_count_ / elapsed;
        snap.jpeg_ms = (win_jpeg_count_ > 0) ? (win_jpeg_ms_ / win_jpeg_count_) : 0.0;
        snap.persons = latest_persons_;
        snap.viewers = viewers;
        snap.valid = true;

        latest_snapshot_ = snap;
        out = snap;

        win_start_ = now;
        win_infer_count_ = 0;
        win_pre_ms_ = 0.0;
        win_trt_ms_ = 0.0;
        win_post_ms_ = 0.0;
        win_total_ms_ = 0.0;
        win_preview_count_ = 0;
        win_jpeg_count_ = 0;
        win_jpeg_ms_ = 0.0;
        return true;
    }

    PerfSnapshot current_snapshot() const {
        lock_guard<mutex> lock(mu_);
        return latest_snapshot_;
    }

    void print_summary(double end_time, bool use_gui) const {
        lock_guard<mutex> lock(mu_);
        double elapsed = max(1e-6, end_time - run_start_);
        double avg_infer_fps = total_infer_count_ / elapsed;
        double avg_preview_fps = total_preview_count_ / elapsed;

        cout << fixed << setprecision(1)
             << "\n[PERF SUMMARY] Elapsed: " << elapsed << " s"
             << " | Infer frames: " << total_infer_count_
             << " | Avg Infer: " << avg_infer_fps << " fps";
        if (total_infer_count_ > 0) {
            double avg_pre = sum_pre_ms_ / total_infer_count_;
            double avg_trt = sum_trt_ms_ / total_infer_count_;
            double avg_post = sum_post_ms_ / total_infer_count_;
            double avg_total = sum_total_ms_ / total_infer_count_;
            double max_fps = (avg_total > 0.0) ? (1000.0 / avg_total) : 0.0;
            cout << " (theoretical max " << max_fps << " fps)\n"
                 << "               Latency avg: " << avg_total << " ms"
                 << " (Pre " << avg_pre << " / TRT " << avg_trt << " / Post " << avg_post << ")"
                 << " | min/max: " << min_total_ms_ << "/" << max_total_ms_ << " ms";
        }
        cout << "\n               Avg Preview: " << avg_preview_fps << " fps";
        if (!use_gui && total_jpeg_count_ > 0) {
            cout << " | Avg JPEG: " << (sum_jpeg_ms_ / total_jpeg_count_) << " ms";
        }
        cout << endl;
    }

private:
    mutable mutex mu_;
    double run_start_ = 0.0;
    double win_start_ = 0.0;

    int win_infer_count_ = 0;
    double win_pre_ms_ = 0.0;
    double win_trt_ms_ = 0.0;
    double win_post_ms_ = 0.0;
    double win_total_ms_ = 0.0;
    int win_preview_count_ = 0;
    int win_jpeg_count_ = 0;
    double win_jpeg_ms_ = 0.0;

    uint64_t total_infer_count_ = 0;
    double sum_pre_ms_ = 0.0;
    double sum_trt_ms_ = 0.0;
    double sum_post_ms_ = 0.0;
    double sum_total_ms_ = 0.0;
    double min_total_ms_ = numeric_limits<double>::max();
    double max_total_ms_ = 0.0;
    uint64_t total_preview_count_ = 0;
    uint64_t total_jpeg_count_ = 0;
    double sum_jpeg_ms_ = 0.0;

    int latest_persons_ = 0;
    PerfSnapshot latest_snapshot_;
};

static void print_perf_line(const PerfSnapshot& snap, bool use_gui) {
    cout << fixed << setprecision(1)
         << "[PERF] Infer: " << snap.infer_fps << " fps (max " << snap.max_infer_fps << ")"
         << " | Latency: " << snap.total_ms << "ms"
         << " (Pre " << snap.pre_ms << " / TRT " << snap.trt_ms << " / Post " << snap.post_ms << ")";
    if (use_gui) {
        cout << " | Preview: " << snap.preview_fps << " fps (GUI)";
    } else if (snap.viewers == 0 && snap.preview_fps == 0.0) {
        cout << " | Preview: 0.0 fps (no viewers, JPEG skipped)";
    } else {
        cout << " | Preview: " << snap.preview_fps << " fps"
             << " | JPEG: " << snap.jpeg_ms << "ms (viewers: " << snap.viewers << ")";
    }
    cout << " | Persons: " << snap.persons << endl;
}

static void draw_perf_overlay(cv::Mat& frame, const PerfSnapshot& snap, bool use_gui) {
    if (frame.empty()) {
        return;
    }

    vector<string> lines;
    if (!snap.valid) {
        lines.push_back("PERF: measuring...");
    } else {
        ostringstream l1, l2, l3;
        l1 << fixed << setprecision(1)
           << "Infer: " << snap.infer_fps << " fps (max " << snap.max_infer_fps
           << ") | Preview: " << snap.preview_fps << " fps";
        l2 << fixed << setprecision(1)
           << "Latency: " << snap.total_ms << "ms (Pre " << snap.pre_ms
           << " / TRT " << snap.trt_ms << " / Post " << snap.post_ms << ")";
        if (use_gui) {
            l3 << "Persons: " << snap.persons << " | Mode: GUI";
        } else {
            l3 << fixed << setprecision(1)
               << "Persons: " << snap.persons << " | JPEG: " << snap.jpeg_ms
               << "ms | Viewers: " << snap.viewers;
        }
        lines.push_back(l1.str());
        lines.push_back(l2.str());
        lines.push_back(l3.str());
    }

    const int font = cv::FONT_HERSHEY_SIMPLEX;
    const double scale = 0.45;
    const int thickness = 1;
    int max_w = 0;
    int line_h = 0;
    int baseline = 0;
    for (const string& line : lines) {
        cv::Size sz = cv::getTextSize(line, font, scale, thickness, &baseline);
        max_w = max(max_w, sz.width);
        line_h = max(line_h, sz.height + baseline + 4);
    }

    const int rx = min(8, frame.cols);
    const int ry = min(8, frame.rows);
    const int rw = min(max_w + 16, frame.cols - rx);
    const int rh = min(static_cast<int>(lines.size()) * line_h + 10, frame.rows - ry);
    if (rw <= 0 || rh <= 0) {
        return;
    }

    cv::Mat roi = frame(cv::Rect(rx, ry, rw, rh));
    cv::Mat bg(roi.size(), roi.type(), cv::Scalar(0, 0, 0));
    cv::addWeighted(bg, 0.55, roi, 0.45, 0.0, roi);

    int text_y = ry + line_h;
    for (const string& line : lines) {
        if (text_y >= frame.rows) {
            break;
        }
        cv::putText(frame, line, cv::Point(rx + 8, text_y), font, scale,
                    cv::Scalar(240, 240, 240), thickness, cv::LINE_AA);
        text_y += line_h;
    }
}

static void run_app(const AppConfig& cfg) {
    int gpu_count = 0;
    if (cudaGetDeviceCount(&gpu_count) != cudaSuccess || gpu_count < 1) {
        throw runtime_error("NVIDIA CUDA GPU를 찾을 수 없습니다.");
    }
    cudaSetDevice(cfg.device);

    filesystem::path model_path(cfg.model);
    string ext = model_path.extension().string();
    transform(ext.begin(), ext.end(), ext.begin(), ::tolower);

    if (cfg.export_engine) {
        if (ext != ".onnx") {
            throw runtime_error("--export-engine은 .onnx 파일이 필요합니다.");
        }
        export_onnx_to_engine(model_path);
        return;
    }
    if (ext != ".engine") {
        throw runtime_error("C++ 실행에는 .engine 파일이 필요합니다: " + cfg.model);
    }

    // 1. 모델과 카메라 준비
    YoloDetector detector(cfg.model, cfg.imgsz);
    Camera camera(cfg.sensor_id);

    bool has_display = (getenv("DISPLAY") != nullptr || getenv("WAYLAND_DISPLAY") != nullptr);
    bool use_gui = has_display && !cfg.no_gui;

    // 2. GUI 창 또는 웹 프리뷰 서버 준비
    FrameBuffer frames;
    WebPreviewServer* server = nullptr;
    const string window_title = "YOLO person detection (Q or Esc to quit)";

    if (use_gui) {
        cv::namedWindow(window_title, cv::WINDOW_NORMAL);
    } else if (cfg.port > 0) {
        server = new WebPreviewServer(cfg.host, cfg.port, frames);
        cout << "Preview: http://127.0.0.1:" << cfg.port
             << "/ (다른 PC에서는 Jetson IP로 접속)" << endl;
    }

    camera.start();
    cout << "Camera: " << camera.name() << "; model: " << cfg.model
         << "; device: " << cfg.device << "; max inference: " << cfg.infer_fps << " fps" << endl;

    PerfTracker perf(now_seconds());

    // 3. 추론 스레드와 화면 출력 스레드 사이에서 공유하는 변수
    atomic<bool> stopped{false};
    mutex result_mutex;
    DetectionResult latest_result;

    mutex error_mutex;
    string worker_error;

    // 4. 백그라운드 추론 스레드 시작
    thread infer_thread([&]() {
        double next_infer_time = 0.0;
        double last_frame_time = now_seconds();
        int last_person_count = -1;

        try {
            while (!stopped && !g_stop_requested) {
                double now = now_seconds();
                if (now < next_infer_time) {
                    this_thread::sleep_for(chrono::milliseconds(5));
                    continue;
                }

                cv::Mat frame = camera.read_infer_frame();
                if (frame.empty()) {
                    if (now_seconds() - last_frame_time > cfg.frame_timeout) {
                        throw runtime_error(camera.name() + "에서 프레임이 들어오지 않습니다.");
                    }
                    continue;
                }

                last_frame_time = now_seconds();
                next_infer_time = last_frame_time + (1.0 / cfg.infer_fps);

                DetectTiming timing;
                vector<PersonBox> boxes = detector.detect(
                    frame, cfg.conf, 0.45f, cfg.perf ? &timing : nullptr);
                int count = static_cast<int>(boxes.size());
                if (cfg.perf) {
                    perf.record_infer(timing, count);
                }

                {
                    lock_guard<mutex> lock(result_mutex);
                    latest_result.frame_height = frame.rows;
                    latest_result.frame_width = frame.cols;
                    latest_result.timestamp = last_frame_time;
                    latest_result.boxes = boxes;
                }

                if (!use_gui && !cfg.perf && count != last_person_count) {
                    last_person_count = count;
                    cout << "Detected persons: " << count << endl;
                }
            }
        } catch (const exception& e) {
            lock_guard<mutex> lock(error_mutex);
            worker_error = e.what();
            stopped = true;
        }
    });

    // 5. 메인 루프: 프리뷰 영상에 박스를 그려 화면 또는 웹으로 전송
    double next_preview_time = 0.0;
    while (!stopped && !g_stop_requested) {
        try {
            camera.check_error();
        } catch (...) {
            stopped = true;
            frames.stop();
            camera.stop();
            if (infer_thread.joinable()) infer_thread.join();
            delete server;
            if (use_gui) cv::destroyAllWindows();
            throw;
        }

        if (cfg.perf) {
            PerfSnapshot snap;
            if (perf.maybe_roll_window(now_seconds(), frames.viewer_count(), snap)) {
                print_perf_line(snap, use_gui);
            }
        }

        if (!use_gui && (server == nullptr || !frames.has_viewers())) {
            this_thread::sleep_for(chrono::milliseconds(50));
            continue;
        }

        if (now_seconds() < next_preview_time) {
            this_thread::sleep_for(chrono::milliseconds(5));
            continue;
        }

        cv::Mat frame = camera.read_preview_frame();
        if (!frame.empty()) {
            next_preview_time = now_seconds() + (1.0 / cfg.preview_fps);

            DetectionResult current;
            {
                lock_guard<mutex> lock(result_mutex);
                current = latest_result;
            }
            draw_person_boxes(frame, current, max(0.5, 3.0 / cfg.infer_fps));
            if (cfg.perf) {
                draw_perf_overlay(frame, perf.current_snapshot(), use_gui);
            }

            if (use_gui) {
                cv::imshow(window_title, frame);
                if (cfg.perf) {
                    perf.record_preview(0.0, false);
                }
            } else {
                vector<uint8_t> jpeg;
                double enc_t0 = cfg.perf ? now_seconds() : 0.0;
                bool ok = cv::imencode(".jpg", frame, jpeg, {cv::IMWRITE_JPEG_QUALITY, cfg.jpeg_quality});
                double jpeg_ms = cfg.perf ? (now_seconds() - enc_t0) * 1000.0 : 0.0;
                if (ok) {
                    frames.update(jpeg);
                }
                if (cfg.perf) {
                    perf.record_preview(jpeg_ms, ok);
                }
            }
        }

        if (use_gui) {
            int key = cv::waitKey(1) & 0xFF;
            if (key == 'q' || key == 'Q' || key == 27) {
                break;
            }
        }
    }

    // 6. 종료 정리
    stopped = true;
    frames.stop();
    camera.stop();
    if (infer_thread.joinable()) infer_thread.join();
    if (cfg.perf) {
        perf.print_summary(now_seconds(), use_gui);
    }
    delete server;
    if (use_gui) cv::destroyAllWindows();

    lock_guard<mutex> lock(error_mutex);
    if (!worker_error.empty()) {
        throw runtime_error(worker_error);
    }
}

int main(int argc, char** argv) {
    signal(SIGINT, on_sigint);
    signal(SIGTERM, on_sigint);

    try {
        AppConfig cfg = parse_args(argc, argv);
        run_app(cfg);
        return 0;
    } catch (const exception& e) {
        cerr << e.what() << "\n";
        return 1;
    }
}
