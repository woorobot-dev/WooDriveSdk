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

    uint8_t faultBefore = 0;
    if (!drive.getFault(kId, faultBefore)) return 2;
    std::cout << "FAULT before clear=0x" << std::hex
              << static_cast<unsigned>(faultBefore) << std::dec << "\n";
    if (!drive.clearFault(kId)) return 3;

    for (int attempt = 1; attempt <= 30; ++attempt) {
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        uint8_t actualId = 0, fault = 0, eventId = 0;
        const bool idOk = drive.getId(kId, actualId) && actualId == kId;
        const bool faultEvent = drive.pollFaultResponse(eventId);
        const bool faultOk = drive.getFault(kId, fault);
        std::cout << "RECOVERY " << attempt * 500 << " ms: id=" << idOk
                  << " event=" << faultEvent
                  << " fault=0x" << std::hex << static_cast<unsigned>(fault)
                  << std::dec << "\n" << std::flush;
        if (!idOk || !faultOk || faultEvent || fault != 0) return 4;
    }

    uint8_t enabled = 0xFF, brake = 0xFF;
    if (!drive.getMotorEnable(kId, enabled) || !drive.getMotorBrake(kId, brake)) return 5;
    std::cout << "RECOVERED enable=" << static_cast<unsigned>(enabled)
              << " brake=" << static_cast<unsigned>(brake) << "\n";
    return enabled == 0 && brake == 0 ? 0 : 6;
}
