#include "../core/WindowsSerialTransport.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <thread>

namespace {
constexpr uint8_t kId = 1;
void sleepMs(unsigned ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
void safeStop(WooDrive& drive)
{
    drive.setMotorDirection(kId, 0);
    sleepMs(300);
    drive.setMotorEnable(kId, 0);
    drive.setMotorBrake(kId, 0);
}
}

int main()
{
    WindowsSerialTransport serial("COM7", 9600);
    if (!serial.isOpen()) return 1;
    WindowsClock clock;
    WooDrive drive(serial, clock);
    drive.setTimeout(200);

    uint8_t fault = 0;
    if (!drive.getFault(kId, fault) || fault != 0 ||
        !drive.setMotorBrake(kId, 1) || !drive.setMotorEnable(kId, 1)) return 2;

    for (int leg = 1; leg <= 6; ++leg) {
        const uint8_t direction = leg % 2 ? 1 : 2;
        const float signedTarget = direction == 1 ? 20.0f : -20.0f;
        if (!drive.setMotorMotionAll(kId, 1000, 1000, 0x74, 500.0f, 20.0f, direction)) {
            safeStop(drive);
            return 3;
        }

        float minVelocity = std::numeric_limits<float>::max();
        float maxVelocity = std::numeric_limits<float>::lowest();
        float velocitySum = 0.0f;
        float maxTemperature = 0.0f;
        int samples = 0;
        for (int i = 0; i < 80; ++i) {
            WooDrive::MotorStatus status{};
            if (!drive.getFault(kId, fault) || fault != 0 ||
                !drive.getMotorStatusAll(kId, status)) {
                safeStop(drive);
                return 4;
            }
            if (i >= 8) {
                minVelocity = std::min(minVelocity, status.velocity);
                maxVelocity = std::max(maxVelocity, status.velocity);
                velocitySum += status.velocity;
                maxTemperature = std::max(maxTemperature, status.temperature);
                ++samples;
            }
            if (status.temperature > 60.0f || std::abs(status.busCurrent) > 3.0f) {
                safeStop(drive);
                return 5;
            }
            sleepMs(250);
        }
        const float average = velocitySum / samples;
        std::cout << "LEG " << leg << " target=" << signedTarget
                  << " avg=" << std::fixed << std::setprecision(2) << average
                  << " min=" << minVelocity << " max=" << maxVelocity
                  << " max_temp=" << maxTemperature
                  << " fault=" << static_cast<unsigned>(fault) << "\n" << std::flush;
        if ((direction == 1 && average < 10.0f) ||
            (direction == 2 && average > -10.0f)) {
            safeStop(drive);
            return 6;
        }
    }

    safeStop(drive);
    uint8_t enabled = 0xFF, brake = 0xFF;
    const bool safe = drive.getMotorEnable(kId, enabled) &&
                      drive.getMotorBrake(kId, brake) && enabled == 0 && brake == 0;
    std::cout << "FINAL enable=" << static_cast<unsigned>(enabled)
              << " brake=" << static_cast<unsigned>(brake) << "\n";
    return safe ? 0 : 7;
}
