#include "../core/WindowsSerialTransport.h"

#include <chrono>
#include <cstdint>
#include <iostream>

int main(int argc, char** argv)
{
    const char* port = argc > 1 ? argv[1] : "COM7";
    const int baudrate = argc > 2 ? std::stoi(argv[2]) : 9600;
    const uint8_t targetId = argc > 3 ? static_cast<uint8_t>(std::stoi(argv[3])) : 1;

    std::cout << "WooDrive read-only check: " << port << ", " << baudrate
              << " baud, target ID " << static_cast<unsigned>(targetId) << "\n";

    WindowsSerialTransport serial(port, baudrate);
    if (!serial.isOpen()) {
        std::cerr << "ERROR: cannot open " << port << " (Windows error "
                  << GetLastError() << ")\n";
        return 1;
    }

    WindowsClock clock;
    WooDrive drive(serial, clock);
    drive.setTimeout(100);

    uint8_t actualId = 0;
    if (!drive.getId(targetId, actualId)) {
        std::cerr << "FAIL: no ID response\n";
        return 2;
    }
    std::cout << "ID OK: " << static_cast<unsigned>(actualId) << "\n";

    uint8_t repeatedId = 0;
    if (!drive.getId(targetId, repeatedId)) {
        std::cerr << "FAIL: repeated ID response\n";
        return 2;
    }
    uint8_t faultResponseId = 0;
    const bool faultEvent = drive.pollFaultResponse(faultResponseId);
    uint8_t duplicateEventId = 0;
    const bool duplicateEvent = drive.pollFaultResponse(duplicateEventId);
    std::cout << "FAULT RSP EVENT: present=" << faultEvent
              << " id=" << static_cast<unsigned>(faultResponseId)
              << " duplicate=" << duplicateEvent << "\n";

    uint8_t fault = 0;
    if (!drive.getFault(targetId, fault)) {
        std::cerr << "FAIL: no fault response\n";
        return 3;
    }
    std::cout << "FAULT: 0x" << std::hex << static_cast<unsigned>(fault) << std::dec << "\n";
    uint8_t getFaultEventId = 0;
    const bool getFaultCreatedEvent = drive.pollFaultResponse(getFaultEventId);
    std::cout << "GET FAULT EVENT LOOP: " << getFaultCreatedEvent << "\n";
    if (fault != 0 && (!faultEvent || faultResponseId != targetId || duplicateEvent ||
                       getFaultCreatedEvent)) {
        std::cerr << "FAIL: Fault RSP queue semantics\n";
        return 3;
    }

    uint8_t polePairs = 0;
    if (!drive.getPolePairs(targetId, polePairs)) {
        std::cerr << "FAIL: no pole-pairs response\n";
        return 4;
    }
    std::cout << "POLE PAIRS: " << static_cast<unsigned>(polePairs) << "\n";

    uint8_t motorType = 0, feedbackType = 0, startupFeedbackType = 0, feedbackDir = 0;
    uint8_t runMode = 0, enabled = 0, brake = 0;
    uint32_t feedbackResolution = 0;
    float busVoltage = 0.0f, temperature = 0.0f, position = 0.0f;
    int64_t pulseCount = 0;
    const bool diagnostics =
        drive.getMotorType(targetId, motorType) &&
        drive.getFeedbackType(targetId, feedbackType) &&
        drive.getStartupFeedbackType(targetId, startupFeedbackType) &&
        drive.getFeedbackDir(targetId, feedbackDir) &&
        drive.getFeedbackResolution(targetId, feedbackResolution) &&
        drive.getRunMode(targetId, runMode) &&
        drive.getMotorEnable(targetId, enabled) &&
        drive.getMotorBrake(targetId, brake) &&
        drive.getBusVoltageNow(targetId, busVoltage) &&
        drive.getTemperatureNow(targetId, temperature) &&
        drive.getPositionNow(targetId, position) &&
        drive.getMotorPulseCountNow(targetId, pulseCount);
    if (!diagnostics) {
        std::cerr << "FAIL: diagnostic read\n";
        return 6;
    }
    std::cout << "MOTOR TYPE: " << static_cast<unsigned>(motorType) << "\n"
              << "FEEDBACK: type=" << static_cast<unsigned>(feedbackType)
              << " startup=" << static_cast<unsigned>(startupFeedbackType)
              << " dir=" << static_cast<unsigned>(feedbackDir)
              << " resolution=" << feedbackResolution << "\n"
              << "DRIVE STATE: run_mode=" << static_cast<unsigned>(runMode)
              << " enable=" << static_cast<unsigned>(enabled)
              << " brake=" << static_cast<unsigned>(brake) << "\n"
              << "BUS VOLTAGE: " << busVoltage << " V\n"
              << "TEMPERATURE: " << temperature << " C\n"
              << "POSITION: " << position << " deg\n"
              << "PULSE COUNT: " << pulseCount << "\n";

    uint8_t missingId = 0;
    const auto timeoutStart = std::chrono::steady_clock::now();
    const bool unexpectedResponse = drive.getId(0xFE, missingId);
    const auto timeoutMs = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - timeoutStart).count();
    std::cout << "HOST TIMEOUT CHECK: response=" << unexpectedResponse
              << " elapsed=" << timeoutMs << " ms\n";
    if (unexpectedResponse || timeoutMs < 80 || timeoutMs > 500) {
        std::cerr << "FAIL: host timeout behavior\n";
        return 7;
    }
    std::cout << "RESULT: PASS\n";
    return fault == 0 ? 0 : 5;
}
