#include "../core/WindowsSerialTransport.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <thread>

namespace {
constexpr uint8_t kId = 1;
void sleepMs(unsigned ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

bool safeStop(WooDrive& drive)
{
    const bool directionOk = drive.setMotorDirection(kId, 0);
    sleepMs(300);
    const bool enableOk = drive.setMotorEnable(kId, 0);
    sleepMs(100);
    const bool brakeOk = drive.setMotorBrake(kId, 0);
    return directionOk && enableOk && brakeOk;
}
}

int main()
{
    WindowsSerialTransport serial("COM7", 9600);
    if (!serial.isOpen()) return 1;
    WindowsClock clock;
    WooDrive drive(serial, clock);
    drive.setTimeout(200);

    for (int cycle = 1; cycle <= 10; ++cycle) {
        uint8_t fault = 0, runMode = 0, direction = 0;
        WooDrive::MotorStatus before{};
        if (!drive.getFault(kId, fault) || fault != 0 ||
            !drive.getMotorStatusAll(kId, before)) return 2;

        const uint8_t commandDirection = cycle % 2 ? 1 : 2;
        const float expectedDelta = commandDirection == 1 ? 360.0f : -360.0f;
        if (!drive.setMotorBrake(kId, 1) || !drive.setMotorEnable(kId, 1) ||
            !drive.setMotorMotionAll(kId, 1000, 1000, 0xF5, 20.0f, 360.0f,
                                     commandDirection)) {
            safeStop(drive);
            return 3;
        }

        bool settled = false;
        int settledSamples = 0;
        WooDrive::MotorStatus status{};
        for (int sample = 0; sample < 150; ++sample) {
            if (!drive.getFault(kId, fault) || fault != 0 ||
                !drive.getMotorStatusAll(kId, status)) break;
            const float delta = status.position - before.position;
            if (std::abs(delta - expectedDelta) < 5.0f &&
                std::abs(status.velocity) < 1.0f) {
                if (++settledSamples >= 5) {
                    settled = true;
                    break;
                }
            } else {
                settledSamples = 0;
            }
            sleepMs(100);
        }

        const bool stopOk = safeStop(drive);
        drive.getRunMode(kId, runMode);
        drive.getMotorDirection(kId, direction);
        uint8_t enabled = 0xFF, brake = 0xFF;
        drive.getMotorEnable(kId, enabled);
        drive.getMotorBrake(kId, brake);
        const float delta = status.position - before.position;
        std::cout << "CYCLE " << cycle
                  << " dir=" << static_cast<unsigned>(commandDirection)
                  << " start=" << std::fixed << std::setprecision(2) << before.position
                  << " end=" << status.position << " delta=" << delta
                  << " velocity=" << status.velocity
                  << " fault=" << static_cast<unsigned>(fault)
                  << " run_mode=" << static_cast<unsigned>(runMode)
                  << " direction=" << static_cast<unsigned>(direction)
                  << " enable=" << static_cast<unsigned>(enabled)
                  << " brake=" << static_cast<unsigned>(brake)
                  << " settled=" << settled << "\n" << std::flush;
        if (!settled || !stopOk || fault != 0 || enabled != 0 || brake != 0) return 4;
        sleepMs(500);
    }
    return 0;
}
