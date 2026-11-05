// playground/ communication test -- continuous read-only motor status
// monitor.
//
// Repeatedly sends two safe GET requests -- WooDrive::getFault() and
// WooDrive::getMotorStatusAll() -- to one device ID and prints one line
// per poll until Ctrl+C. No SET requests, no motor enable/speed/position
// commands anywhere in this file.
//
// Reuses core/WooDriveSdk.h as-is (PosixSerialTransport, StdClock,
// WooDrive::getFault(), WooDrive::getMotorStatusAll()) -- no protocol
// framing/CRC logic is reimplemented here. Same reuse pattern as
// ../check_id/check_id.cpp; see this folder's README.md for details.
//
// Usage:
//   read_status <port> <id> [--baud <rate>] [--rate-hz <n>]

#include "WooDriveSdk.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <csignal>
#include <string>
#include <thread>

namespace {

// Matches core/WooDriveSdk.h's own PosixSerialTransport default (see its
// constructor declaration). Override with --baud if your controller is
// configured for a different rate.
constexpr uint32_t kDefaultBaudrate = 9600;

// Default poll rate. Override with --rate-hz.
constexpr double kDefaultRateHz = 2.0;

std::atomic<bool> g_stop{false};

void onSigint(int)
{
    g_stop = true;
}

void printUsage(const char* argv0)
{
    std::fprintf(stderr,
        "Usage:\n"
        "  %s <port> <id> [--baud <rate>] [--rate-hz <n>]\n"
        "\n"
        "Examples:\n"
        "  %s /dev/ttyUSB0 1\n"
        "  %s /dev/ttyUSB0 1 --baud 1000000\n"
        "  %s /dev/ttyUSB0 1 --baud 1000000 --rate-hz 5\n"
        "\n"
        "Prints one line per poll (fault code + WooDrive::MotorStatus fields)\n"
        "until Ctrl+C. Read-only -- no SET/enable/speed/position commands.\n",
        argv0, argv0, argv0, argv0);
}

void printHeader()
{
    std::printf("%8s %6s %12s %10s %8s %8s %8s %8s %8s %8s %12s\n",
        "t(s)", "fault", "position", "velocity", "iqA", "idA", "busA",
        "busV", "tempC", "elapsedMs", "pulses");
}

void printRow(double elapsedSec, uint8_t fault, const WooDrive::MotorStatus& s)
{
    std::printf("%8.2f %6u %12.2f %10.2f %8.3f %8.3f %8.3f %8.2f %8.2f %8u %12lld\n",
        elapsedSec, static_cast<unsigned>(fault),
        s.position, s.velocity, s.iqCurrent, s.idCurrent, s.busCurrent,
        s.busVoltage, s.temperature, static_cast<unsigned>(s.elapsedTime),
        static_cast<long long>(s.pulseCount));
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc < 3) {
        printUsage(argv[0]);
        return 1;
    }

    const std::string port = argv[1];
    const int idArg = std::atoi(argv[2]);
    uint32_t baudrate = kDefaultBaudrate;
    double rateHz = kDefaultRateHz;

    for (int i = 3; i < argc; ++i) {
        if (std::strcmp(argv[i], "--baud") == 0 && i + 1 < argc) {
            baudrate = static_cast<uint32_t>(std::atol(argv[i + 1]));
            ++i;
        } else if (std::strcmp(argv[i], "--rate-hz") == 0 && i + 1 < argc) {
            rateHz = std::atof(argv[i + 1]);
            ++i;
        } else {
            std::fprintf(stderr, "Unknown argument: %s\n", argv[i]);
            printUsage(argv[0]);
            return 1;
        }
    }

    if (idArg < 1 || idArg > 255) {
        std::fprintf(stderr, "Invalid device ID: %d (must be 1..255)\n", idArg);
        return 1;
    }
    if (rateHz <= 0.0) {
        std::fprintf(stderr, "Invalid --rate-hz: %g (must be > 0)\n", rateHz);
        return 1;
    }
    const uint8_t id = static_cast<uint8_t>(idArg);

    PosixSerialTransport serial(port.c_str(), baudrate);
    if (!serial.isOpen()) {
        std::fprintf(stderr, "Failed to open serial port: %s\n", port.c_str());
        return 1;
    }
    StdClock clock;
    WooDrive drive(serial, clock);
    drive.setTimeout(200);  // ms to wait for a response before declaring "no response"

    // Confirm the device answers before starting the loop -- same
    // reachability-first pattern as ../check_id.
    uint8_t idRead = 0;
    if (!drive.getId(id, idRead)) {
        std::fprintf(stderr, "No response from ID=%u -- check wiring/ID/baud before monitoring.\n", id);
        return 1;
    }

    // Identity + comm watchdog (all GETs): which firmware this is, and
    // whether the drive will brake by itself when communication stops. This
    // monitor's polling also feeds an enabled watchdog.
    {
        uint8_t fwMaj = 0, fwMin = 0, fwPat = 0, pMaj = 0, pMin = 0;
        uint16_t wd = 0;
        const bool fwOk = drive.getFirmwareVersion(id, fwMaj, fwMin, fwPat);
        const bool pOk = drive.getProtocolVersion(id, pMaj, pMin);
        const bool wdOk = drive.getCommunicationWatchdog(id, wd);
        std::printf("id=%u: ", id);
        if (fwOk) std::printf("FW %u.%u.%u", fwMaj, fwMin, fwPat); else std::printf("FW unreadable");
        if (pOk)  std::printf(", protocol %u.%u", pMaj, pMin);
        if (!wdOk)        std::printf(", watchdog unreadable\n");
        else if (wd == 0) std::printf(", watchdog OFF\n");
        else              std::printf(", watchdog ON %ums\n", wd);
    }

    std::signal(SIGINT, onSigint);

    const auto periodMs = std::chrono::milliseconds(
        static_cast<long long>(1000.0 / rateHz));
    const auto startTime = std::chrono::steady_clock::now();

    std::printf("read_status -- port=%s id=%u baud=%u rate=%.2fHz (Ctrl+C to stop)\n",
        port.c_str(), id, baudrate, rateHz);
    printHeader();

    int consecutiveFailures = 0;
    while (!g_stop) {
        const auto now = std::chrono::steady_clock::now();
        const double elapsedSec =
            std::chrono::duration<double>(now - startTime).count();

        uint8_t fault = 0;
        WooDrive::MotorStatus status{};
        const bool okFault = drive.getFault(id, fault);
        const bool okStatus = drive.getMotorStatusAll(id, status);

        if (okFault && okStatus) {
            printRow(elapsedSec, fault, status);
            consecutiveFailures = 0;
        } else {
            ++consecutiveFailures;
            std::printf("%8.2f  READ FAIL (getFault=%s getMotorStatusAll=%s)\n",
                elapsedSec, okFault ? "ok" : "fail", okStatus ? "ok" : "fail");
        }

        // Always sleep regardless of success/failure -- no busy-wait on a
        // disconnected or misbehaving bus.
        std::this_thread::sleep_for(periodMs);
    }

    std::printf("\nStopped (Ctrl+C). %d consecutive read failure(s) at exit.\n",
        consecutiveFailures);
    return 0;
}
