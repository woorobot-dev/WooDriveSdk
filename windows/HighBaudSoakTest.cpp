#include "../core/WindowsSerialTransport.h"

#include <chrono>
#include <cstdint>
#include <iostream>
#include <thread>

namespace {
constexpr uint8_t kId = 1;
void sleepMs(unsigned ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

bool switchRate(uint32_t from, uint32_t to)
{
    WindowsSerialTransport serial("COM7", static_cast<int>(from));
    if (!serial.isOpen()) return false;
    WindowsClock clock;
    WooDrive drive(serial, clock);
    drive.setTimeout(300);
    return drive.setBps(kId, to);
}

bool soakAtRate(uint32_t rate, int cycles)
{
    WindowsSerialTransport serial("COM7", static_cast<int>(rate));
    if (!serial.isOpen()) return false;
    WindowsClock clock;
    WooDrive drive(serial, clock);
    drive.setTimeout(300);

    for (int i = 1; i <= cycles; ++i) {
        uint8_t id = 0, fault = 0;
        WooDrive::MotorStatus status{};
        if (!drive.getId(kId, id) || id != kId ||
            !drive.getFault(kId, fault) || fault != 0 ||
            !drive.getMotorStatusAll(kId, status)) return false;
        if (i % 50 == 0 && !drive.setMotorBrake(kId, 0)) return false;
        if (i % 100 == 0) {
            std::cout << "RATE " << rate << " cycle=" << i
                      << " voltage=" << status.busVoltage
                      << " temp=" << status.temperature << "\n" << std::flush;
        }
    }
    return true;
}
}

int main()
{
    constexpr uint32_t kOriginal = 9600;
    const uint32_t rates[] = {500000, 1000000};
    for (uint32_t rate : rates) {
        if (!switchRate(kOriginal, rate)) return 1;
        sleepMs(500);
        const bool soakOk = soakAtRate(rate, 500);
        const bool restoreOk = switchRate(rate, kOriginal);
        sleepMs(500);
        std::cout << "RATE " << rate << " soak=" << soakOk
                  << " restored=" << restoreOk << "\n";
        if (!soakOk || !restoreOk) return 2;
    }
    return 0;
}
