#include "../core/WindowsSerialTransport.h"

#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <thread>

int main()
{
    constexpr uint8_t kId = 1;
    WindowsSerialTransport serial("COM7", 9600);
    if (!serial.isOpen()) return 1;
    WindowsClock clock;
    WooDrive drive(serial, clock);
    drive.setTimeout(300);

    uint8_t actualId = 0, faultBefore = 0, eventId = 0;
    if (!drive.getId(kId, actualId) || !drive.pollFaultResponse(eventId) ||
        eventId != kId || !drive.getFault(kId, faultBefore) || faultBefore == 0) return 2;
    std::cout << "BEFORE clear: id=" << static_cast<unsigned>(actualId)
              << " event_id=" << static_cast<unsigned>(eventId)
              << " fault=0x" << std::hex << static_cast<unsigned>(faultBefore)
              << std::dec << "\n";

    if (!drive.clearFault(kId)) return 3;
    uint8_t faultAfter = 0;
    bool faultReturned = false;
    int elapsedMs = 0;
    for (int attempt = 1; attempt <= 20; ++attempt) {
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        elapsedMs = attempt * 500;
        bool getOk = drive.getId(kId, actualId);
        bool eventOk = drive.pollFaultResponse(eventId);
        bool faultOk = drive.getFault(kId, faultAfter);
        std::cout << "RECHECK " << elapsedMs << " ms: get=" << getOk
                  << " event=" << eventOk
                  << " fault=0x" << std::hex << static_cast<unsigned>(faultAfter)
                  << std::dec << "\n";
        if (getOk && eventOk && eventId == kId && faultOk && faultAfter != 0) {
            faultReturned = true;
            break;
        }
    }
    if (!faultReturned) return 4;
    uint8_t enabled = 0xFF, brake = 0xFF;
    if (!drive.getMotorEnable(kId, enabled) || !drive.getMotorBrake(kId, brake)) return 5;
    std::cout << "AFTER clear with wires disconnected: event_id="
              << static_cast<unsigned>(eventId)
              << " fault=0x" << std::hex << static_cast<unsigned>(faultAfter)
              << std::dec << " enable=" << static_cast<unsigned>(enabled)
              << " brake=" << static_cast<unsigned>(brake)
              << " reappeared_ms=" << elapsedMs << "\n";
    return faultAfter != 0 && enabled == 0 && brake == 0 ? 0 : 6;
}
