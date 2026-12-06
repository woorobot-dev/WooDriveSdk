#include "../core/WindowsSerialTransport.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <thread>

int main()
{
    constexpr uint8_t kId = 1;
    WindowsSerialTransport serial("COM7", 9600);
    if (!serial.isOpen()) return 1;
    WindowsClock clock;
    WooDrive drive(serial, clock);
    drive.setTimeout(200);

    uint16_t originalWatchdog = 0;
    uint8_t fault = 0;
    if (!drive.getCommunicationWatchdog(kId, originalWatchdog) ||
        !drive.getFault(kId, fault) || fault != 0) return 2;
    if (!drive.setCommunicationWatchdog(kId, 500) ||
        !drive.setMotorBrake(kId, 1) || !drive.setMotorEnable(kId, 1) ||
        !drive.setMotorMotionAll(kId, 1000, 1000, 0x74, 500.0f, 20.0f, 1)) return 3;

    std::cout << "WATCHDOG silence begins\n" << std::flush;
    std::this_thread::sleep_for(std::chrono::seconds(2));

    WooDrive::MotorStatus status{};
    bool readOk = false;
    for (int attempt = 0; attempt < 5 && !readOk; ++attempt) {
        const bool faultOk = drive.getFault(kId, fault);
        const bool statusOk = drive.getMotorStatusAll(kId, status);
        readOk = faultOk && statusOk;
        if (!readOk) std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    drive.setMotorDirection(kId, 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    drive.setMotorEnable(kId, 0);
    drive.setMotorBrake(kId, 0);
    drive.setCommunicationWatchdog(kId, originalWatchdog);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    uint16_t restored = 0xFFFF;
    const bool restoreOk = drive.getCommunicationWatchdog(kId, restored) &&
                           restored == originalWatchdog;

    std::cout << "WATCHDOG result read=" << readOk
              << " velocity=" << status.velocity
              << " fault=" << static_cast<unsigned>(fault)
              << " restored=" << restoreOk << "\n";
    return readOk && restoreOk && std::abs(status.velocity) < 1.0f ? 0 : 4;
}
