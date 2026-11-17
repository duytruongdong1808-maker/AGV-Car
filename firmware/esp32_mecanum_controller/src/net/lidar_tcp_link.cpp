#ifdef ARDUINO
#include "net/lidar_tcp_link.h"

#include <cerrno>
#include <lwip/sockets.h>

void LidarTcpLink::poll() {
    if (!listening_ && WiFi.status() == WL_CONNECTED) {
        server_.begin();
        server_.setNoDelay(true);
        listening_ = true;
    }
    if (!listening_) return;

    const bool now_connected = connected();
    if (was_connected_ && !now_connected) {
        client_.stop();
        outbox_.clear();
        disconnected_ = true;
    }
    was_connected_ = now_connected;

    WiFiClient incoming = server_.available();
    if (incoming) {
        if (connected()) {
            incoming.stop();  // One client at a time; the first keeps the link.
        } else {
            client_ = incoming;
            client_.setNoDelay(true);
            outbox_.clear();
            was_connected_ = true;
        }
    }
    flush();
}

int LidarTcpLink::read() {
    if (!connected() || client_.available() <= 0) return -1;
    return client_.read();
}

bool LidarTcpLink::send_line(const char* data, size_t length) {
    if (!connected() || !outbox_.load(data, length)) return false;
    flush();
    return true;
}

bool LidarTcpLink::take_disconnected() {
    const bool value = disconnected_;
    disconnected_ = false;
    return value;
}

void LidarTcpLink::flush() {
    if (!connected()) return;
    const int fd = client_.fd();
    outbox_.flush([fd](const char* data, size_t length) -> size_t {
        const ssize_t sent = lwip_send(fd, data, length, MSG_DONTWAIT);
        return sent > 0 ? static_cast<size_t>(sent) : 0;
    });
}
#endif
