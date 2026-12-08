#pragma once

#include "configuration.h"

// BLE for the Pico W, on the BTstack arduino-pico links when an env sets -DPIO_FRAMEWORK_ARDUINO_ENABLE_BLUETOOTH
// (which defines ENABLE_BLE). Elsewhere this header is empty and HAS_BLUETOOTH stays 0.
#if defined(ARCH_RP2040) && defined(ENABLE_BLE) && HAS_BLUETOOTH

#define MESHTASTIC_PICOW_BLE 1

#include <cstddef>
#include <cstdint>

/// The Meshtastic BLE service plus Battery Level; method names match the other BLE backends. The methods only record a
/// request and wake a main-loop thread, which makes the BTstack calls, so any task may call them.
class PicoWBluetooth
{
  public:
    /// Start the service: GATT table, pairing setup, controller power-on and advertising. Call once.
    void setup();
    /// Stop advertising only; an established connection stays up (PowerFSM serial state).
    void shutdown();
    /// Advertise again after shutdown().
    void resumeAdvertising();
    /// Stop advertising and drop the connection until reboot.
    void deinit();

    /// Forget every bonded phone. Works whether or not setup() ran.
    static void clearBonds();
    /// The controller's public address, most significant byte first; false until the controller is up.
    static bool getAddress(uint8_t *addr);

    bool isConnected();
    int getRssi();
    /// setup() ran and deinit() has not.
    bool isEnabled();
    void sendLog(const uint8_t *logMessage, size_t length);
    void setBatteryLevel(uint8_t level);
};

#endif
