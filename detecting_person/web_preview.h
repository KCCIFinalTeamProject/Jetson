#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using namespace std;

// 최신 JPEG 프레임을 저장하고 웹 브라우저 접속자 수를 관리하는 버퍼
class FrameBuffer {
public:
    void add_viewer();
    void remove_viewer();
    bool has_viewers() const;
    int viewer_count() const;

    void update(const vector<uint8_t>& jpeg);
    bool wait_next(uint64_t& last_seq, vector<uint8_t>& out_jpeg);
    void stop();

private:
    mutable mutex mu_;
    condition_variable cv_;
    vector<uint8_t> jpeg_;
    uint64_t seq_ = 0;
    int viewers_ = 0;
    bool stopped_ = false;
};

// 웹 브라우저로 MJPEG 실시간 영상을 송출하는 간단한 HTTP 서버
class WebPreviewServer {
public:
    WebPreviewServer(const string& host, int port, FrameBuffer& frames);
    ~WebPreviewServer();

    void stop();

private:
    static bool send_all(int fd, const void* data, size_t len);
    void accept_loop();
    void handle_client(int client_fd);

    FrameBuffer& frames_;
    int listen_fd_ = -1;
    atomic<bool> stopped_{false};
    thread accept_thread_;
};
