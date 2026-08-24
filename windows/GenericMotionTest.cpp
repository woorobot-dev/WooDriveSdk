#include "../core/WindowsSerialTransport.h"

#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

namespace {
constexpr uint8_t kId = 1;
void sleepMs(unsigned ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

void safeStop(WooDrive& drive)
{
    drive.setMotorDirection(kId, 0);
    sleepMs(300);
    drive.setMotorEnable(kId, 0);
    sleepMs(100);
    drive.setMotorBrake(kId, 0);
}
}

int main(int argc, char** argv)
{
    if (argc < 4 || argc > 5) {
        std::cerr << "usage: WooDriveGenericMotionTest MODE SUB_TARGET MAIN_TARGET [DIRECTION]\n";
        return 1;
    }
    const uint8_t mode = static_cast<uint8_t>(std::stoul(argv[1], nullptr, 0));
    const float subTarget = std::stof(argv[2]);
    const float mainTarget = std::stof(argv[3]);
    const uint8_t direction = argc == 5
        ? static_cast<uint8_t>(std::stoul(argv[4], nullptr, 0)) : 1;

    WindowsSerialTransport serial("COM7", 9600);
    if (!serial.isOpen()) return 2;
    WindowsClock clock;
    WooDrive drive(serial, clock);
    drive.setTimeout(100);

    uint8_t fault = 0;
    if (!drive.getFault(kId, fault) || fault != 0) return 3;
    if (!drive.setMotorBrake(kId, 1) || !drive.setMotorEnable(kId, 1)) {
        safeStop(drive);
        return 4;
    }
    if ((mode & 0xF0) == 0xF0) {
        if (!drive.setMotorMotionAll(kId, 1000, 1000, mode, subTarget, mainTarget, 0)) {
            safeStop(drive);
            return 4;
        }
        sleepMs(1000);
    }
    if (!drive.setMotorMotionAll(kId, 1000, 1000, mode, subTarget, mainTarget, direction)) {
        safeStop(drive);
        return 4;
    }

    bool healthy = true;
    for (int i = 0; i < 12; ++i) {
        WooDrive::MotorStatus status{};
        if (!drive.getFault(kId, fault) || !drive.getMotorStatusAll(kId, status) || fault != 0) {
            healthy = false;
            break;
        }
        std::cout << "mode=0x" << std::hex << static_cast<unsigned>(mode) << std::dec
                  << " t=" << std::fixed << std::setprecision(1) << i * 0.2
                  << " position=" << status.position
                  << " velocity=" << status.velocity
                  << " iq=" << status.iqCurrent
                  << " vq=" << status.vqVoltage
                  << " temp=" << status.temperature
                  << " fault=" << static_cast<unsigned>(fault) << "\n";
        if (status.temperature > 60.0f || status.busCurrent > 2.0f) {
            healthy = false;
            break;
        }
        sleepMs(200);
    }
    safeStop(drive);
    uint8_t enabled = 0xFF, brake = 0xFF;
    healthy = healthy && drive.getMotorEnable(kId, enabled) &&
              drive.getMotorBrake(kId, brake) && enabled == 0 && brake == 0;
    std::cout << "STOP enable=" << static_cast<unsigned>(enabled)
              << " brake=" << static_cast<unsigned>(brake) << "\n";
    return healthy ? 0 : 5;
}
