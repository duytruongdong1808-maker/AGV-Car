#pragma once

// The metadata header is generated into the active PlatformIO environment's
// BUILD_DIR so parallel environments never share generated identity data.
#include "firmware_build_metadata.h"

#ifdef ARDUINO
#include <Arduino.h>

namespace firmware_build {

// Call during setup, before other tasks begin writing to the selected output.
// Values have fixed or generator-bounded lengths, so this banner stays bounded.
inline void print_boot_identity(Print& out) {
    out.print(F("firmware="));
    out.print(kFirmware);
    out.print(F(" protocol="));
    out.println(kProtocol);

    out.print(F("firmware_control_revision="));
    out.println(kControlRevision);
    out.print(F("source_revision="));
    out.println(kSourceRevision);
    out.print(F("source_dirty="));
    out.println(kSourceDirty ? F("true") : F("false"));
    out.print(F("source_dirty_known="));
    out.println(kSourceDirtyKnown ? F("true") : F("false"));
    out.print(F("build_environment="));
    out.println(kBuildEnvironment);
    out.print(F("source_fingerprint="));
    out.println(kSourceFingerprint);
}

}  // namespace firmware_build
#endif  // ARDUINO
