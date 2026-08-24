#include "../core/WindowsSerialTransport.h"

#include <cstdint>
#include <iostream>

int main()
{
    constexpr uint8_t kId = 1;
    WindowsSerialTransport serial("COM7", 9600);
    if (!serial.isOpen()) return 1;
    WindowsClock clock;
    WooDrive drive(serial, clock);
    drive.setTimeout(200);

    WooDrive::BoardConfig board{};
    WooDrive::MotorConfig config{};
    WooDrive::MotorFocSetting foc{};
    WooDrive::MotorParam param{};
    WooDrive::MotorGain gain{};
    WooDrive::MotorLimit limit{};
    WooDrive::MotorControl control{};
    WooDrive::MotorStatus status{};

    const bool boardOk = drive.getBoardConfigAll(kId, board);
    const bool configOk = drive.getMotorConfigAll(kId, config);
    const bool focOk = drive.getMotorFocSettingAll(kId, foc);
    const bool paramOk = drive.getMotorParamAll(kId, param);
    const bool gainOk = drive.getMotorGainAll(kId, gain);
    const bool limitOk = drive.getMotorLimitAll(kId, limit);
    const bool controlOk = drive.getMotorControlAll(kId, control);
    const bool statusOk = drive.getMotorStatusAll(kId, status);
    std::cout << "ALL_READ board=" << boardOk << " config=" << configOk
              << " foc=" << focOk << " param=" << paramOk
              << " gain=" << gainOk << " limit=" << limitOk
              << " control=" << controlOk << " status=" << statusOk << "\n";

    uint8_t brakePresent = 0, externalBrake = 0;
    const bool externalOk = drive.getExternalBrakePresent(kId, brakePresent) &&
                            drive.getExternalBrake(kId, externalBrake);
    std::cout << "EXTERNAL_BRAKE read=" << externalOk
              << " present=" << static_cast<unsigned>(brakePresent)
              << " pwm=" << static_cast<unsigned>(externalBrake) << "\n";
    if (externalOk && brakePresent != 0) {
        if (!drive.setExternalBrake(kId, externalBrake)) return 3;
        uint8_t readback = 0;
        if (!drive.getExternalBrake(kId, readback) || readback != externalBrake) return 4;
        std::cout << "EXTERNAL_BRAKE same-value SET/GET verified\n";
    }

    return boardOk && configOk && focOk && paramOk && gainOk &&
           limitOk && controlOk && statusOk && externalOk ? 0 : 2;
}
