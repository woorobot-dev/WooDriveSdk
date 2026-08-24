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
    drive.setTimeout(100);

    uint8_t fault = 0;
    if (!drive.getFault(kId, fault)) return 2;
    if (!drive.setMotorEnable(kId, 0)) return 3;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (!drive.setMotorBrake(kId, 0)) return 4;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    if (!drive.setReset(kId, static_cast<uint8_t>(ResetCommand::SoftwareReset))) return 5;
    std::cout << "Software reset sent to ID 1 while disabled and dynamically braked\n";
    std::this_thread::sleep_for(std::chrono::seconds(2));
    return 0;
}
