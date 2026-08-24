#include "../core/WindowsSerialTransport.h"

#include <chrono>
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
    drive.setTimeout(150);

    uint8_t fault = 0;
    if (!drive.getFault(kId, fault) || fault != 0) return 2;
    if (!drive.setMotorEnable(kId, 0) || !drive.setMotorBrake(kId, 0) ||
        !drive.setPolePairs(kId, 4)) return 3;
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    if (!drive.setAutoMotorSetup(kId, 0)) return 4;
    std::cout << "AUTO SETUP command sent\n" << std::flush;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(240);
    uint8_t setupState = 0xFF;
    int attempts = 0;
    while (std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::seconds(5));
        ++attempts;
        if (drive.getAutoMotorSetup(kId, setupState)) {
            std::cout << "AUTO SETUP response restored: state="
                      << static_cast<unsigned>(setupState)
                      << " attempts=" << attempts << "\n";
            if (!drive.getFault(kId, fault)) return 5;
            std::cout << "FAULT after setup=0x" << std::hex
                      << static_cast<unsigned>(fault) << std::dec << "\n";
            return fault == 0 ? 0 : 6;
        }
        std::cout << "AUTO SETUP busy: " << attempts * 5 << " s\n" << std::flush;
    }
    std::cerr << "AUTO SETUP timeout\n";
    return 7;
}
