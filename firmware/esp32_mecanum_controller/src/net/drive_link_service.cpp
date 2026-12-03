#include "net/drive_link_service.h"

#include <WiFi.h>
#include <esp_system.h>
#include <esp_timer.h>

#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#endif
#ifndef ORC_DRIVE_LINK_SECRET
#define ORC_DRIVE_LINK_SECRET ""
#endif

namespace {

constexpr char kSecret[] = ORC_DRIVE_LINK_SECRET;
constexpr uint32_t kStatePeriodMs = 50;

void fill_random(uint8_t* out, size_t size) { esp_fill_random(out, size); }

bool secret_configured() {
    if (std::strlen(kSecret) < 32) return false;
    for (unsigned char byte : kSecret)
        if (byte > 0x7f) return false;
    return true;
}

}  // namespace

DriveLinkService::DriveLinkService(const ITelemetrySource& telemetry, RemoteChannel& channel, Print& log)
    : telemetry_(telemetry), channel_(channel), session_(kSecret, esp_random(), esp_random, fill_random), enabled_(secret_configured()) {
    if (!enabled_)
        log.println("Drive link disabled: ORC_DRIVE_LINK_SECRET requires at least 32 ASCII characters.");
}

void DriveLinkService::send(const drive_link::Datagram& packet, drive_link::Peer dest) {
    if (udp_.beginPacket(IPAddress(dest.ip), dest.port)) {
        udp_.write(packet.bytes, packet.size);
        udp_.endPacket();
    }
}

void DriveLinkService::service() {
    if (!enabled_) return;
    const uint32_t now = millis();
    if (WiFi.status() != WL_CONNECTED) {
        if (listening_) {
            udp_.stop();
            session_.disconnect();
            channel_.replace_session(0);
            listening_ = false;
        }
        next_bind_ms_ = now;
        return;
    }
    if (!listening_) {
        if (static_cast<int32_t>(now - next_bind_ms_) < 0) return;
        listening_ = udp_.begin(8771);
        if (!listening_) {
            next_bind_ms_ = now + 1000;
            return;
        }
    }

    // One datagram per poll bounds receive work even when the socket is busy.
    drive_link::Datagram reply;
    const int size = udp_.parsePacket();
    if (size > 0) {
        const drive_link::Peer source{udp_.remoteIP(), udp_.remotePort()};
        // Keep one excess byte so a truncated packet can never look valid.
        uint8_t input[drive_link::kMaxDatagram + 1];
        const int count = std::min(size, static_cast<int>(sizeof(input)));
        const int received = udp_.read(input, count);
        udp_.flush();  // Discard the remainder of an oversized datagram.
        if (received == count) {
            const auto result = session_.receive(input, count, source,
                                                 esp_timer_get_time() / 1000, reply, channel_);
            if (result == drive_link::Received::Challenge) {
                send(reply, source);
            } else if (result == drive_link::Received::Welcome) {
                send(reply, session_.peer());
                next_state_ms_ = now + kStatePeriodMs;
            } else if (result == drive_link::Received::BufferStatusRequested &&
                       session_.buffer_state(telemetry_.read_snapshot(micros()), reply)) {
                send(reply, session_.peer());
            }
        }
    }

    if (session_.id() && static_cast<int32_t>(now - next_state_ms_) >= 0) {
        // Keep the 20 Hz phase, skipping missed slots after a slow HTTP poll.
        next_state_ms_ += ((now - next_state_ms_) / kStatePeriodMs + 1) * kStatePeriodMs;
        if (session_.state(telemetry_.read_snapshot(micros()), esp_timer_get_time() / 1000, reply))
            send(reply, session_.peer());
        else channel_.replace_session(0);
    }
}
