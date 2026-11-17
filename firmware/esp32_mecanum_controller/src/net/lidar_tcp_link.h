#pragma once
#ifdef ARDUINO

#include <WiFi.h>

#include "lidar/line_outbox.h"

// One-client TCP link for the LiDAR console protocol (same JSON lines as USB).
// Owned and polled by the USB task; every socket call is non-blocking so a
// slow Wi-Fi peer cannot stall USB or LiDAR service.
class LidarTcpLink {
public:
    static constexpr uint16_t kPort = 8770;
    static constexpr size_t kLineBytes = 8192;

    void poll();  // Start the server once Wi-Fi is up; accept/refuse clients.
    bool connected() { return client_ && client_.connected(); }
    int read();   // Next received byte, or -1.
    bool busy() const { return outbox_.busy(); }
    // Loads one whole line if no earlier line is still in flight.
    bool send_line(const char* data, size_t length);
    void count_drop() { ++dropped_; }
    uint32_t dropped() const { return dropped_; }
    // True once after a connected client went away.
    bool take_disconnected();

private:
    void flush();

    WiFiServer server_{kPort};
    WiFiClient client_;
    bool listening_ = false, was_connected_ = false, disconnected_ = false;
    uint32_t dropped_ = 0;
    lidar::LineOutbox<kLineBytes> outbox_;
};

#endif
