#pragma once

#include <WiFiUdp.h>

#include "drive_link/session.h"

class DriveLinkService {
public:
    DriveLinkService(const ITelemetrySource& telemetry, Print& log);
    void service();

private:
    void send(const drive_link::Datagram& packet);

    const ITelemetrySource& telemetry_;
    drive_link::Session session_;
    WiFiUDP udp_;
    bool enabled_;
    bool listening_ = false;
    uint32_t next_bind_ms_ = 0;
    uint32_t next_state_ms_ = 0;
};
