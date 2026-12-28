#include "web_preview.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <sstream>
#include <stdexcept>

void FrameBuffer::add_viewer() {
    lock_guard<mutex> lock(mu_);
    viewers_++;
}

void FrameBuffer::remove_viewer() {
    lock_guard<mutex> lock(mu_);
    viewers_--;
    if (viewers_ <= 0) {
        viewers_ = 0;
        jpeg_.clear();
    }
}

bool FrameBuffer::has_viewers() const {
    lock_guard<mutex> lock(mu_);
    return viewers_ > 0;
}

int FrameBuffer::viewer_count() const {
    lock_guard<mutex> lock(mu_);
    return viewers_;
}

void FrameBuffer::update(const vector<uint8_t>& jpeg) {
    lock_guard<mutex> lock(mu_);
    if (viewers_ > 0 && !stopped_) {
        jpeg_ = jpeg;
        seq_++;
        cv_.notify_all();
    }
}

bool FrameBuffer::wait_next(uint64_t& last_seq, vector<uint8_t>& out_jpeg) {
    unique_lock<mutex> lock(mu_);
    cv_.wait_for(lock, chrono::seconds(1), [&] {
        return seq_ != last_seq || stopped_;
    });

    if (stopped_) {
        return false;
    }
    if (seq_ != last_seq && !jpeg_.empty()) {
        last_seq = seq_;
        out_jpeg = jpeg_;
    } else {
        out_jpeg.clear();
    }
    return true;
}

void FrameBuffer::stop() {
    lock_guard<mutex> lock(mu_);
    stopped_ = true;
    cv_.notify_all();
}

WebPreviewServer::WebPreviewServer(const string& host, int port, FrameBuffer& frames)
    : frames_(frames) {
    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd_ < 0) {
        throw runtime_error("HTTP 프리뷰 소켓 생성 실패");
    }

    int opt = 1;
    ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(port));

    if (host == "0.0.0.0" || host.empty()) {
        addr.sin_addr.s_addr = INADDR_ANY;
    } else if (::inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1) {
        ::close(listen_fd_);
        throw runtime_error("잘못된 --host IP 주소: " + host);
    }

    if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(listen_fd_);
        throw runtime_error("포트 " + to_string(port) + " 열기 실패");
    }
    if (::listen(listen_fd_, 8) < 0) {
        ::close(listen_fd_);
        throw runtime_error("HTTP 서버 listen 실패");
    }

    accept_thread_ = thread(&WebPreviewServer::accept_loop, this);
}

WebPreviewServer::~WebPreviewServer() {
    stop();
}

void WebPreviewServer::stop() {
    if (stopped_.exchange(true)) {
        return;
    }
    if (listen_fd_ >= 0) {
        ::shutdown(listen_fd_, SHUT_RDWR);
        ::close(listen_fd_);
        listen_fd_ = -1;
    }
    if (accept_thread_.joinable()) {
        accept_thread_.join();
    }
}

bool WebPreviewServer::send_all(int fd, const void* data, size_t len) {
    const uint8_t* ptr = static_cast<const uint8_t*>(data);
    size_t sent = 0;
    while (sent < len) {
        ssize_t n = ::send(fd, ptr + sent, len - sent, MSG_NOSIGNAL);
        if (n <= 0) {
            return false;
        }
        sent += static_cast<size_t>(n);
    }
    return true;
}

void WebPreviewServer::accept_loop() {
    while (!stopped_.load()) {
        sockaddr_in client_addr{};
        socklen_t client_len = sizeof(client_addr);
        int client_fd = ::accept(listen_fd_, reinterpret_cast<sockaddr*>(&client_addr), &client_len);
        if (client_fd < 0) {
            if (stopped_.load()) break;
            continue;
        }
        thread(&WebPreviewServer::handle_client, this, client_fd).detach();
    }
}

void WebPreviewServer::handle_client(int client_fd) {
    timeval tv{5, 0};
    ::setsockopt(client_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    ::setsockopt(client_fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    char buf[2048];
    ssize_t n = ::recv(client_fd, buf, sizeof(buf) - 1, 0);
    if (n <= 0) {
        ::close(client_fd);
        return;
    }
    buf[n] = '\0';

    istringstream req(buf);
    string method, path;
    req >> method >> path;

    size_t qpos = path.find('?');
    if (qpos != string::npos) {
        path = path.substr(0, qpos);
    }

    if (path == "/" || path == "/index.html") {
        string html =
            "<!doctype html><html><head><meta charset='utf-8'>"
            "<title>YOLO Person Detection</title></head>"
            "<body style='margin:0;background:#111;display:grid;"
            "place-items:center;min-height:100vh'>"
            "<img src='/stream' alt='YOLO Person Detection' "
            "style='max-width:100%;height:auto'></body></html>";
        string header =
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: text/html; charset=utf-8\r\n"
            "Content-Length: " + to_string(html.size()) + "\r\n"
            "Connection: close\r\n\r\n";
        send_all(client_fd, header.data(), header.size());
        send_all(client_fd, html.data(), html.size());
    } else if (path == "/stream") {
        string header =
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
            "Cache-Control: no-cache, no-store\r\n\r\n";
        if (send_all(client_fd, header.data(), header.size())) {
            frames_.add_viewer();
            uint64_t last_seq = 0;
            vector<uint8_t> jpeg;
            while (!stopped_.load() && frames_.wait_next(last_seq, jpeg)) {
                if (jpeg.empty()) continue;

                string part =
                    "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                    to_string(jpeg.size()) + "\r\n\r\n";
                if (!send_all(client_fd, part.data(), part.size()) ||
                    !send_all(client_fd, jpeg.data(), jpeg.size()) ||
                    !send_all(client_fd, "\r\n", 2)) {
                    break;
                }
            }
            frames_.remove_viewer();
        }
    } else {
        const char* not_found =
            "HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
        send_all(client_fd, not_found, strlen(not_found));
    }

    ::close(client_fd);
}
