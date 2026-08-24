#include "../core/WindowsSerialTransport.h"

#include <chrono>
#include <cstdint>
#include <iostream>
#include <thread>

namespace {
constexpr uint8_t kId = 1;
void sleepMs(unsigned ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

bool checkAtBaud(uint32_t baud, uint32_t* reportedBps = nullptr)
{
    WindowsSerialTransport serial("COM7", static_cast<int>(baud));
    if (!serial.isOpen()) return false;
    WindowsClock clock;
    WooDrive drive(serial, clock);
    drive.setTimeout(150);
    uint8_t actualId = 0;
    uint32_t bps = 0;
    const bool ok = drive.getId(kId, actualId) && actualId == kId && drive.getBps(kId, bps);
    if (ok && reportedBps) *reportedBps = bps;
    return ok;
}
}

int main()
{
    uint16_t originalWatchdog = 0;
    uint32_t originalBps = 0;
    {
        WindowsSerialTransport serial("COM7", 9600);
        if (!serial.isOpen()) return 1;
        WindowsClock clock;
        WooDrive drive(serial, clock);
        drive.setTimeout(150);

        if (!drive.getCommunicationWatchdog(kId, originalWatchdog) ||
            !drive.getBps(kId, originalBps)) return 2;
        std::cout << "ORIGINAL watchdog=" << originalWatchdog << " bps=" << originalBps << "\n";

        // Broadcast is used for SET only. Verify its effect with a unicast GET;
        // never issue a broadcast GET on a multi-controller RS-485 bus.
        if (!drive.setMotorBrake(0x00, 0)) return 3;
        sleepMs(100);
        uint8_t brake = 0xFF;
        if (!drive.getMotorBrake(kId, brake) || brake != 0) return 4;
        std::cout << "BROADCAST brake=0 verified on ID 1\n";

        constexpr uint16_t kTestWatchdog = 500;
        if (!drive.setCommunicationWatchdog(kId, kTestWatchdog)) return 5;
        sleepMs(100);
        uint16_t watchdogReadback = 0;
        if (!drive.getCommunicationWatchdog(kId, watchdogReadback) ||
            watchdogReadback != kTestWatchdog) return 6;
        if (!drive.setCommunicationWatchdog(kId, originalWatchdog)) return 7;
        sleepMs(100);
        if (!drive.getCommunicationWatchdog(kId, watchdogReadback) ||
            watchdogReadback != originalWatchdog) return 8;
        std::cout << "WATCHDOG set/get/restore verified\n";

        if (!drive.setBps(kId, 115200)) return 9;
    }

    sleepMs(500);
    uint32_t reportedBps = 0;
    if (!checkAtBaud(115200, &reportedBps) || reportedBps != 115200) {
        std::cerr << "FAIL: no response at 115200; trying recovery\n";
        return checkAtBaud(9600) ? 10 : 11;
    }
    std::cout << "BPS 115200 connection verified\n";

    {
        WindowsSerialTransport serial("COM7", 115200);
        if (!serial.isOpen()) return 12;
        WindowsClock clock;
        WooDrive drive(serial, clock);
        drive.setTimeout(150);
        if (!drive.setBps(kId, originalBps)) return 13;
    }
    sleepMs(500);
    if (!checkAtBaud(originalBps, &reportedBps) || reportedBps != originalBps) return 14;
    std::cout << "BPS restored to " << originalBps << "\n";

    const uint32_t highRates[] = {500000, 1000000};
    for (uint32_t testRate : highRates) {
        {
            WindowsSerialTransport serial("COM7", static_cast<int>(originalBps));
            if (!serial.isOpen()) return 16;
            WindowsClock clock;
            WooDrive drive(serial, clock);
            drive.setTimeout(200);
            if (!drive.setBps(kId, testRate)) return 17;
        }
        sleepMs(500);
        if (!checkAtBaud(testRate, &reportedBps) || reportedBps != testRate) return 18;
        std::cout << "BPS " << testRate << " connection verified\n";
        {
            WindowsSerialTransport serial("COM7", static_cast<int>(testRate));
            if (!serial.isOpen()) return 19;
            WindowsClock clock;
            WooDrive drive(serial, clock);
            drive.setTimeout(200);
            if (!drive.setBps(kId, originalBps)) return 20;
        }
        sleepMs(500);
        if (!checkAtBaud(originalBps, &reportedBps) || reportedBps != originalBps) return 21;
        std::cout << "BPS restored to " << originalBps << " after " << testRate << "\n";
    }
    return 0;
}
