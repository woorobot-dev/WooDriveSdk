#include "../core/WindowsSerialTransport.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <thread>

namespace {
constexpr uint8_t kId = 1;

void sleepMs(unsigned ms)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

void safeStop(WooDrive& drive)
{
    drive.setMotorDirection(kId, 0);
    sleepMs(300);
    drive.setMotorEnable(kId, 0);
    sleepMs(100);
    drive.setMotorBrake(kId, 0);
}
}

int main()
{
    WindowsSerialTransport serial("COM7", 9600);
    if (!serial.isOpen()) return 1;

    WindowsClock clock;
    WooDrive drive(serial, clock);
    // MotorStatusAll is a long response; 100 ms is marginal at 9600 bps.
    drive.setTimeout(300);

    uint8_t fault = 0;
    uint8_t previousMode = 0;
    WooDrive::MotorStatus before{};
    if (!drive.getFault(kId, fault) || fault != 0 ||
        !drive.getMotorMotionMode(kId, previousMode) ||
        !drive.getMotorStatusAll(kId, before)) {
        std::cerr << "ABORT: pre-run check failed, fault="
                  << static_cast<unsigned>(fault) << "\n";
        return 2;
    }

    std::cout << "START position=" << before.position << " deg\n";
    if (!drive.setMotorBrake(kId, 1) || !drive.setMotorEnable(kId, 1)) {
        safeStop(drive);
        return 3;
    }

    // Use Zero Override only when crossing into the position-control family.
    // Repeating DIR=0 while already in mode 245 does not create a new trigger
    // on the tested controller and can prevent the next relative move.
    if (previousMode != 245) {
        if (!drive.setMotorMotionAll(kId, 1000, 1000, 245, 20.0f, 360.0f, 0)) {
            safeStop(drive);
            return 4;
        }
        bool zeroSettled = false;
        int zeroSettledSamples = 0;
        for (int i = 0; i < 200; ++i) {
            WooDrive::MotorStatus zeroStatus{};
            if (!drive.getMotorStatusAll(kId, zeroStatus)) {
                safeStop(drive);
                return 4;
            }
            if (std::abs(zeroStatus.position) < 2.0f && std::abs(zeroStatus.velocity) < 1.0f) {
                if (++zeroSettledSamples >= 5) {
                    zeroSettled = true;
                    break;
                }
            } else {
                zeroSettledSamples = 0;
            }
            sleepMs(50);
        }
        if (!zeroSettled) {
            std::cerr << "ABORT: zero override did not settle\n";
            safeStop(drive);
            return 4;
        }
    }
    WooDrive::MotorStatus motionStart{};
    if (!drive.getMotorStatusAll(kId, motionStart)) {
        safeStop(drive);
        return 4;
    }
    std::cout << "MOTION_START position=" << motionStart.position << " deg\n";
    if (!drive.setMotorMotionAll(kId, 1000, 1000, 245, 20.0f, 360.0f, 1)) {
        safeStop(drive);
        return 4;
    }
    uint8_t mode = 0, direction = 0, runMode = 0, enabled = 0, brake = 0;
    float subTarget = 0.0f, mainTarget = 0.0f;
    uint32_t positionPGain = 0;
    float positionCcwMax = 0.0f, positionCwMax = 0.0f;
    const bool commandReadback =
        drive.getMotorMotionMode(kId, mode) &&
        drive.getMotorSubTarget(kId, subTarget) &&
        drive.getMotorMainTarget(kId, mainTarget) &&
        drive.getMotorDirection(kId, direction) &&
        drive.getRunMode(kId, runMode) &&
        drive.getMotorEnable(kId, enabled) &&
        drive.getMotorBrake(kId, brake) &&
        drive.getPositionPGain(kId, positionPGain) &&
        drive.getPositionCcwMax(kId, positionCcwMax) &&
        drive.getPositionCwMax(kId, positionCwMax);
    std::cout << "COMMAND_READBACK ok=" << commandReadback
              << " mode=" << static_cast<unsigned>(mode)
              << " sub=" << subTarget
              << " main=" << mainTarget
              << " direction=" << static_cast<unsigned>(direction)
              << " run_mode=" << static_cast<unsigned>(runMode)
              << " enable=" << static_cast<unsigned>(enabled)
              << " brake=" << static_cast<unsigned>(brake)
              << " position_p_gain=" << positionPGain
              << " ccw_max=" << positionCcwMax
              << " cw_max=" << positionCwMax << "\n";
    if (!commandReadback) {
        safeStop(drive);
        return 4;
    }

    bool healthy = true;
    bool settled = false;
    int settledSamples = 0;
    for (int i = 0; i < 200; ++i) {
        WooDrive::MotorStatus status{};
        if (!drive.getFault(kId, fault) ||
            !drive.getMotorStatusAll(kId, status) || fault != 0) {
            healthy = false;
            break;
        }
        std::cout << "position=" << std::fixed << std::setprecision(2) << status.position
                  << " velocity=" << status.velocity
                  << " fault=" << static_cast<unsigned>(fault) << "\n";

        if (i == 30 && std::abs(status.position - motionStart.position) < 1.0f &&
            std::abs(status.velocity) < 1.0f) {
            std::cerr << "ABORT: no position motion after command\n";
            healthy = false;
            break;
        }

        const float delta = status.position - motionStart.position;
        if (std::abs(delta) > 540.0f) {
            std::cerr << "ABORT: relative move exceeded 540 degrees\n";
            healthy = false;
            break;
        }
        if (std::abs(delta) > 300.0f && std::abs(status.velocity) < 1.0f) {
            if (++settledSamples >= 5) {
                settled = true;
                break;
            }
        } else {
            settledSamples = 0;
        }
        sleepMs(50);
    }

    WooDrive::MotorStatus after{};
    const bool finalRead = drive.getMotorStatusAll(kId, after);
    safeStop(drive);
    if (finalRead) {
        std::cout << "FINAL position=" << after.position
                  << " delta=" << (after.position - motionStart.position) << " deg\n";
    }
    std::cout << "STOPPED AND DISABLED\n";
    return healthy && finalRead && settled ? 0 : 5;
}
