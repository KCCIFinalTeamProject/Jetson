#include "camera.h"

#include <gst/video/video.h>
#include <stdexcept>

// CSI 카메라 1대에서 추론용(infer_sink)과 화면용(preview_sink) 두 갈래로 영상을 받음
static string make_pipeline_text(int sensor_id) {
    string infer_branch =
        " fanout. ! queue leaky=downstream max-size-buffers=1 max-size-bytes=0 max-size-time=0"
        " ! appsink name=infer_sink sync=false max-buffers=1 drop=true"
        " enable-last-sample=false wait-on-eos=false";

    string preview_branch =
        " fanout. ! queue leaky=downstream max-size-buffers=1 max-size-bytes=0 max-size-time=0"
        " ! appsink name=preview_sink sync=false max-buffers=1 drop=true"
        " enable-last-sample=false wait-on-eos=false";

    return "nvarguscamerasrc sensor-id=" + to_string(sensor_id) +
           " ! video/x-raw(memory:NVMM),format=NV12,width=1920,height=1080,framerate=30/1"
           " ! nvvidconv ! video/x-raw,format=BGRx,width=640,height=360"
           " ! videoconvert ! video/x-raw,format=BGR ! tee name=fanout" +
           infer_branch + preview_branch;
}

Camera::Camera(int sensor_id) {
    gst_init(nullptr, nullptr);

    // Jetson 전용 GStreamer 플러그인이 설치되어 있는지 확인
    const char* required_plugins[] = {"nvarguscamerasrc", "nvvidconv"};
    for (const char* plugin : required_plugins) {
        GstElementFactory* factory = gst_element_factory_find(plugin);
        if (factory == nullptr) {
            throw runtime_error(string("GStreamer 플러그인 '") + plugin + "' 이 없습니다.");
        }
        gst_object_unref(factory);
    }

    label_ = "Jetson CSI camera (sensor-id " + to_string(sensor_id) + ")";
    string pipeline_text = make_pipeline_text(sensor_id);

    GError* error = nullptr;
    pipeline_ = gst_parse_launch(pipeline_text.c_str(), &error);
    if (pipeline_ == nullptr || error != nullptr) {
        string msg = (error != nullptr) ? error->message : "카메라 파이프라인 생성 실패";
        if (error != nullptr) {
            g_error_free(error);
        }
        throw runtime_error(msg);
    }

    bus_ = gst_element_get_bus(pipeline_);
    infer_sink_ = GST_APP_SINK(gst_bin_get_by_name(GST_BIN(pipeline_), "infer_sink"));
    preview_sink_ = GST_APP_SINK(gst_bin_get_by_name(GST_BIN(pipeline_), "preview_sink"));
    if (infer_sink_ == nullptr || preview_sink_ == nullptr) {
        throw runtime_error("카메라 appsink를 찾을 수 없습니다.");
    }
}

Camera::~Camera() {
    stop();
    if (infer_sink_ != nullptr) gst_object_unref(infer_sink_);
    if (preview_sink_ != nullptr) gst_object_unref(preview_sink_);
    if (bus_ != nullptr) gst_object_unref(bus_);
    if (pipeline_ != nullptr) gst_object_unref(pipeline_);
}

void Camera::start() {
    GstStateChangeReturn ret = gst_element_set_state(pipeline_, GST_STATE_PLAYING);
    if (ret == GST_STATE_CHANGE_FAILURE) {
        check_error();
        throw runtime_error(label_ + " 시작 실패");
    }
}

void Camera::stop() {
    if (pipeline_ != nullptr) {
        gst_element_set_state(pipeline_, GST_STATE_NULL);
    }
}

void Camera::check_error() {
    GstMessage* msg = gst_bus_pop_filtered(
        bus_, static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_EOS));
    if (msg == nullptr) {
        return;
    }

    if (GST_MESSAGE_TYPE(msg) == GST_MESSAGE_ERROR) {
        GError* err = nullptr;
        gst_message_parse_error(msg, &err, nullptr);
        string text = (err != nullptr) ? err->message : "알 수 없는 GStreamer 오류";
        if (err != nullptr) g_error_free(err);
        gst_message_unref(msg);
        throw runtime_error(label_ + ": " + text);
    }

    gst_message_unref(msg);
    throw runtime_error(label_ + " 영상 수신이 중단되었습니다.");
}

cv::Mat Camera::read_infer_frame() {
    return read_from_sink(infer_sink_);
}

cv::Mat Camera::read_preview_frame() {
    return read_from_sink(preview_sink_);
}

cv::Mat Camera::read_from_sink(GstAppSink* sink) {
    // 최대 0.2초(GST_SECOND / 5) 동안 새 프레임이 올 때까지 대기
    GstSample* sample = gst_app_sink_try_pull_sample(sink, GST_SECOND / 5);
    if (sample == nullptr) {
        return cv::Mat();
    }

    GstCaps* caps = gst_sample_get_caps(sample);
    GstBuffer* buffer = gst_sample_get_buffer(sample);

    GstVideoInfo info;
    if (!gst_video_info_from_caps(&info, caps)) {
        gst_sample_unref(sample);
        throw runtime_error("GStreamer 영상 포맷을 읽을 수 없습니다.");
    }

    GstVideoMeta* meta = gst_buffer_get_video_meta(buffer);
    gsize offset = (meta != nullptr) ? meta->offset[0] : info.offset[0];
    gint stride = (meta != nullptr) ? meta->stride[0] : info.stride[0];

    GstMapInfo map{};
    if (!gst_buffer_map(buffer, &map, GST_MAP_READ)) {
        gst_sample_unref(sample);
        throw runtime_error("카메라 프레임 메모리를 읽을 수 없습니다.");
    }

    // GStreamer 버퍼를 OpenCV BGR 이미지로 복사
    cv::Mat view(info.height, info.width, CV_8UC3, map.data + offset, static_cast<size_t>(stride));
    cv::Mat frame = view.clone();

    gst_buffer_unmap(buffer, &map);
    gst_sample_unref(sample);
    return frame;
}
