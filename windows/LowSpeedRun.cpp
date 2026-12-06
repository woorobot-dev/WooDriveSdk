#include "../core/WindowsSerialTransport.h"

#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

namespace {
constexpr uint8_t kTargetId = 1;
constexpr uint16_t kAccelMs = 1000;
constexpr uint16_t kDecelMs = 1000;
constexpr uint8_t kMotionMode = 116;
constexpr float kSubTarget = 500.0f;  // max acceleration [rpm/s], FW >= 1.1.1
constexpr float kTargetRpm = 20.0f;
constexpr uint8_t kStopDirection = 0;

void sleepMs(unsigned ms)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

bool command(WooDrive& drive, float rpm, uint8_t direction)
{
    uint8_t runMode = 0;
    if (!drive.getRunMode(kTargetId, runMode)) return false;
    if ((runMode & 0xF0) != 0x10) {
        return drive.setMotorMotionAll(kTargetId, kAccelMs, kDecelMs,
                                       kMotionMode, kSubTarget, rpm, direction);
    }
    if (!drive.setRunMode(kTargetId, 0x10)) return false;
    sleepMs(50);
    return drive.setMotorMotionAll(kTargetId, kAccelMs, kDecelMs,
                                   kMotionMode, kSubTarget, rpm, direction) &&
           drive.setRunMode(kTargetId, 0x11);
}

void safeStop(WooDrive& drive)
{
    command(drive, 0.0f, kStopDirection);
    sleepMs(300);
    drive.setMotorEnable(kTargetId, 0);
    sleepMs(100);
    drive.setMotorBrake(kTargetId, 0);
}
}

int main(int argc, char** argv)
{
    const uint8_t runDirection = argc > 1
        ? static_cast<uint8_t>(std::stoi(argv[1])) : 1;
    if (runDirection != 1 && runDirection != 2) {
        std::cerr << "FAIL: direction must be 1 (positive) or 2 (negative)\n";
        return 1;
    }

    WindowsSerialTransport serial("COM7", 9600);
    if (!serial.isOpen()) {
        std::cerr << "FAIL: cannot open COM7\n";
        return 1;
    }

    WindowsClock clock;
    WooDrive drive(serial, clock);
    drive.setTimeout(100);

    uint8_t id = 0;
    uint8_t fault = 0;
    if (!drive.getId(kTargetId, id) || !drive.getFault(kTargetId, fault)) {
        std::cerr << "FAIL: communication check\n";
        return 2;
    }
    if (fault != 0) {
        std::cerr << "ABORT: pre-run fault 0x" << std::hex
                  << static_cast<unsigned>(fault) << std::dec << "\n";
        return 3;
    }

    float positionBefore = 0.0f;
    int64_t pulseBefore = 0;
    if (!drive.getPositionNow(kTargetId, positionBefore) ||
        !drive.getMotorPulseCountNow(kTargetId, pulseBefore)) {
        std::cerr << "FAIL: pre-run position feedback\n";
        return 3;
    }

    if (!drive.setMotorBrake(kTargetId, 1) ||
        !drive.setMotorEnable(kTargetId, 1)) {
        std::cerr << "FAIL: motor enable\n";
        safeStop(drive);
        return 4;
    }

    if (!command(drive, kTargetRpm, runDirection)) {
        std::cerr << "FAIL: speed command\n";
        safeStop(drive);
        return 5;
    }

    bool healthy = true;
    for (int i = 0; i < 10; ++i) {
        WooDrive::MotorStatus status{};
        if (!drive.getFault(kTargetId, fault) ||
            !drive.getMotorStatusAll(kTargetId, status)) {
            std::cerr << "FAIL: status read\n";
            healthy = false;
            break;
        }
        std::cout << "t=" << std::fixed << std::setprecision(1) << i * 0.2
                  << "s velocity=" << status.velocity
                  << " fault=0x" << std::hex << static_cast<unsigned>(fault)
                  << std::dec << "\n";
        if (fault != 0) {
            healthy = false;
            break;
        }
        sleepMs(200);
    }

    safeStop(drive);
    float positionAfter = 0.0f;
    int64_t pulseAfter = 0;
    if (!drive.getPositionNow(kTargetId, positionAfter) ||
        !drive.getMotorPulseCountNow(kTargetId, pulseAfter)) {
        healthy = false;
    }
    uint8_t enabled = 0xFF;
    uint8_t brake = 0xFF;
    const bool stoppedState = drive.getMotorEnable(kTargetId, enabled) &&
                              drive.getMotorBrake(kTargetId, brake) &&
                              enabled == 0 && brake == 0;
    std::cout << "STOP: speed zero, motor disabled, dynamic brake"
              << " (enable=" << static_cast<unsigned>(enabled)
              << ", brake=" << static_cast<unsigned>(brake) << ")\n";
    std::cout << "FEEDBACK: position " << positionBefore << " -> " << positionAfter
              << " deg, pulse " << pulseBefore << " -> " << pulseAfter << "\n";
    if (!stoppedState) healthy = false;
    return healthy ? 0 : 6;
}
