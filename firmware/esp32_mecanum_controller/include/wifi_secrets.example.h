#pragma once

// Copy this file to wifi_secrets.h and set your 2.4 GHz network values.
// A password is optional for temporary bench tests; keep the LAN private.
#define ORC_WIFI_SSID ""
#define ORC_WIFI_PASSWORD ""
// Generate with: python -c "import secrets; print(secrets.token_hex(32))"
// Use the same 64-character hex value as ORC_GESTURE_TOKEN in dashboard/.env.local.
#define ORC_GESTURE_TOKEN ""
