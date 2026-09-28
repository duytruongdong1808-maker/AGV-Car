#pragma once

// Copy this file to wifi_secrets.h and set your 2.4 GHz network values.
// A password is optional for temporary bench tests; keep the LAN private.
#define ORC_WIFI_SSID ""
#define ORC_WIFI_PASSWORD ""
// Set this to the same random token in dashboard/.env.local. Use at least 32
// characters; an empty value disables the gesture mode, arm, and command routes.
#define ORC_GESTURE_API_TOKEN ""
