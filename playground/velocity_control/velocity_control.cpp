// playground/ communication test -- signed (relative) velocity control
// with live status feedback.
//
// Unlike ../check_id and ../read_status, this tool DOES drive the motor:
// it enables one device, commands a single signed rpm target (no separate
// direction argument -- positive/negative IS the direction, i.e. "relative
// velocity"), then polls and prints WooDrive::MotorStatus + fault every
// cycle until Ctrl+C or a fault is reported. On any exit path it always
// ramps back to 0 rpm (dir=0) and then applies ONE final stop action:
// brake=0 (--stop-mode brake, default) or enable=0 (--stop-mode coast).
//
// Aligned with WooDrive firmware V1.1.3: the sub-target of motion mode
// 116/117 is the MAX ACCELERATION in rpm/s (firmware >= 1.1.1), not a
// current limit. Start = enable=1, brake=1 (release), then the speed
// command. enable=0 and brake=0 are not additive -- the drive acts on
// whichever was written last -- so only one is sent. Firmware version and
// the comm watchdog are READ at startup, never written; the polling loop is
// what keeps an enabled watchdog fed.
//
// Reuses core/WooDriveSdk.h as-is -- no protocol framing/CRC logic is
// reimplemented here. The enable/disable/stop call sequence is copied
// verbatim from ros2/projects/amr_2wheel_robot/src/dual_motor_node.cpp
// (onEnable() / finalStop()), and the status polling/printing is copied
// from ../read_status/read_status.cpp. See this folder's README.md.
//
// Usage:
//   velocity_control <port> <id> <rpm> [--baud <rate>] [--rate-hz <n>]
//                     [--accel-ms <n>] [--decel-ms <n>]
//                     [--sub-target <rpm/s>] [--motion-mode <mode>]
//                     [--stop-mode brake|coast]
//
// main() below is deliberately kept to just the sequence of steps --
// everything except the 3 calls that actually command the motor
// (enable, the one setMotorMotionAllSigned() speed command, and the
// safeStop() sequence) lives in a named helper. Look for the "=== N)"
// comments in main() to find those 3 calls.

#include "WooDriveSdk.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <csignal>
#include <string>
#include <thread>

namespace {

constexpr uint32_t kDefaultBaudrate = 9600;
constexpr double kDefaultRateHz = 2.0;
constexpr uint16_t kDefaultAccelMs = 500;
constexpr uint16_t kDefaultDecelMs = 500;
// Max acceleration in rpm/s (firmware >= 1.1.1; raw unit 0.01 rpm/s). Only a
// cap -- the ramp is shaped by --accel-ms/--decel-ms -- so keep it high. (The
// old default 5.0 meant "5 A" to pre-1.1.1 firmware, but is a crawling
// 5 rpm/s on current firmware.)
constexpr float kDefaultSubTarget = 500.0f;
constexpr float kStandstillRpm = 0.5f;  // |rpm| below this counts as stopped

// 116 (0x74) = "Vel Curr Abs": current-limited absolute velocity target --
// same default used by woodrive_ros2/examples/speed_node.cpp and
// amr_2wheel_robot/dual_motor_node.cpp. See core/WooDriveSdk.h / the
// protocol doc's motion mode table for the full set.
constexpr uint8_t kDefaultMotionMode = 116;

std::atomic<bool> g_stop{false};
std::atomic<int> g_sigints{0};  // 2nd Ctrl+C skips the "wait for standstill" step

void onSigint(int)
{
    g_stop = true;
    ++g_sigints;
}

enum class StopMode { Brake, Coast };

void printUsage(const char* argv0)
{
    std::fprintf(stderr,
        "Usage:\n"
        "  %s <port> <id> <rpm> [--baud <rate>] [--rate-hz <n>]\n"
        "                 [--accel-ms <n>] [--decel-ms <n>]\n"
        "                 [--sub-target <rpm/s>] [--motion-mode <mode>]\n"
        "                 [--stop-mode brake|coast]\n"
        "\n"
        "--sub-target: max acceleration in rpm/s (firmware >= 1.1.1), default %.0f.\n"
        "--motion-mode: velocity family only (0x7_), default 116 (0x74, absolute).\n"
        "--stop-mode: how the run ends, after dir=0 and waiting for ~0 rpm:\n"
        "  brake (default)  brake=0 (shorted/braked)   coast  enable=0 (torque off, free)\n"
        "  Only one is sent -- the drive acts on whichever came last. With a\n"
        "  gravity load prefer brake.\n"
        "\n"
        "Examples:\n"
        "  %s /dev/ttyUSB0 1 20\n"
        "  %s /dev/ttyUSB0 1 -20 --baud 1000000\n"
        "  %s /dev/ttyUSB0 1 20 --baud 1000000 --accel-ms 1000 --sub-target 300\n"
        "\n"
        "<rpm> is signed: positive/negative IS the direction (no separate\n"
        "direction argument -- \"relative velocity\"). Drives the motor --\n"
        "always ramps to 0 and stops on exit (Ctrl+C or fault; see --stop-mode).\n",
        argv0, kDefaultSubTarget, argv0, argv0, argv0);
}

// All the command-line inputs, parsed and validated once.
struct Args
{
    std::string port;
    uint8_t id = 0;
    float rpm = 0.0f;
    uint32_t baudrate = kDefaultBaudrate;
    double rateHz = kDefaultRateHz;
    uint16_t accelMs = kDefaultAccelMs;
    uint16_t decelMs = kDefaultDecelMs;
    float subTarget = kDefaultSubTarget;
    uint8_t motionMode = kDefaultMotionMode;
    StopMode stopMode = StopMode::Brake;
};

// Parses argv into `out`. Prints usage/an error and returns false on any
// problem -- caller just needs to `if (!parseArgs(...)) return 1;`.
bool parseArgs(int argc, char** argv, Args& out)
{
    if (argc < 4) {
        printUsage(argv[0]);
        return false;
    }

    out.port = argv[1];
    const int idArg = std::atoi(argv[2]);
    out.rpm = std::strtof(argv[3], nullptr);

    for (int i = 4; i < argc; ++i) {
        if (std::strcmp(argv[i], "--baud") == 0 && i + 1 < argc) {
            out.baudrate = static_cast<uint32_t>(std::atol(argv[i + 1])); ++i;
        } else if (std::strcmp(argv[i], "--rate-hz") == 0 && i + 1 < argc) {
            out.rateHz = std::atof(argv[i + 1]); ++i;
        } else if (std::strcmp(argv[i], "--accel-ms") == 0 && i + 1 < argc) {
            out.accelMs = static_cast<uint16_t>(std::atoi(argv[i + 1])); ++i;
        } else if (std::strcmp(argv[i], "--decel-ms") == 0 && i + 1 < argc) {
            out.decelMs = static_cast<uint16_t>(std::atoi(argv[i + 1])); ++i;
        } else if (std::strcmp(argv[i], "--sub-target") == 0 && i + 1 < argc) {
            out.subTarget = std::strtof(argv[i + 1], nullptr); ++i;
        } else if (std::strcmp(argv[i], "--motion-mode") == 0 && i + 1 < argc) {
            out.motionMode = static_cast<uint8_t>(std::atoi(argv[i + 1])); ++i;
        } else if (std::strcmp(argv[i], "--stop-mode") == 0 && i + 1 < argc) {
            if (std::strcmp(argv[i + 1], "brake") == 0) {
                out.stopMode = StopMode::Brake;
            } else if (std::strcmp(argv[i + 1], "coast") == 0) {
                out.stopMode = StopMode::Coast;
            } else {
                std::fprintf(stderr, "Invalid --stop-mode: %s (use brake or coast)\n", argv[i + 1]);
                return false;
            }
            ++i;
        } else {
            std::fprintf(stderr, "Unknown argument: %s\n", argv[i]);
            printUsage(argv[0]);
            return false;
        }
    }

    if (idArg < 1 || idArg > 255) {
        std::fprintf(stderr, "Invalid device ID: %d (must be 1..255)\n", idArg);
        return false;
    }
    if (out.rateHz <= 0.0) {
        std::fprintf(stderr, "Invalid --rate-hz: %g (must be > 0)\n", out.rateHz);
        return false;
    }
    // dir=0 only means "stop" in the velocity family (0x7_); in the position
    // family it means "go to the origin", so those modes are refused.
    if ((out.motionMode & 0xF0) != 0x70) {
        std::fprintf(stderr,
            "Invalid --motion-mode: %u (0x%02X) -- only velocity modes (0x70..0x7D) are "
            "allowed; dir=0 would move a position-mode drive to its origin.\n",
            out.motionMode, out.motionMode);
        return false;
    }
    if (out.subTarget <= 0.0f) {
        std::fprintf(stderr, "Invalid --sub-target: %g (must be > 0; 0 is treated as the minimum)\n",
                     out.subTarget);
        return false;
    }
    out.id = static_cast<uint8_t>(idArg);
    return true;
}

// Prints an error and returns false if the port didn't open.
bool requireOpen(const PosixSerialTransport& serial, const std::string& port)
{
    if (serial.isOpen()) return true;
    std::fprintf(stderr, "Failed to open serial port: %s\n", port.c_str());
    return false;
}

// Reachability check before touching enable/motion at all -- same pattern
// as ../check_id and ../read_status. Prints an error and returns false if
// the device didn't answer.
bool requireReachable(WooDrive& drive, uint8_t id)
{
    uint8_t idRead = 0;
    if (drive.getId(id, idRead)) return true;
    std::fprintf(stderr, "No response from ID=%u -- check wiring/ID/baud. Nothing was commanded.\n", id);
    return false;
}

void printStartupBanner(const Args& a)
{
    std::printf(
        "velocity_control -- port=%s id=%u baud=%u rpm=%.2f accel=%ums decel=%ums "
        "max_accel=%.2frpm/s motion_mode=%u rate=%.2fHz stop_mode=%s (Ctrl+C to stop)\n",
        a.port.c_str(), a.id, a.baudrate, a.rpm, a.accelMs, a.decelMs,
        a.subTarget, a.motionMode, a.rateHz,
        (a.stopMode == StopMode::Brake) ? "brake" : "coast");
}

// Read-only startup probe: firmware version (decides the sub-target unit)
// and the comm watchdog. Nothing is ever written to the drive's settings.
void printDriveInfo(WooDrive& drive, const Args& a)
{
    uint8_t maj = 0, min = 0, pat = 0;
    uint16_t wd = 0;
    const bool fwOk = drive.getFirmwareVersion(a.id, maj, min, pat);
    const bool wdOk = drive.getCommunicationWatchdog(a.id, wd);
    std::printf("id=%u: ", a.id);
    if (fwOk) std::printf("FW %u.%u.%u", maj, min, pat); else std::printf("FW unreadable");
    if (!wdOk)         std::printf(", watchdog unreadable\n");
    else if (wd == 0)  std::printf(", watchdog OFF\n");
    else               std::printf(", watchdog ON %ums\n", wd);

    if (!fwOk) {
        std::printf("  WARNING: firmware version unknown -- sub-target unit (rpm/s since 1.1.1) unverified.\n");
    } else if (maj < 1 || (maj == 1 && (min < 1 || (min == 1 && pat < 1)))) {
        // Legacy unit: raw 1 = 0.1 rad/s^2, and the SDK sends value*100 as raw.
        std::printf("  WARNING: FW < 1.1.1 -- sub-target is a legacy value (raw 1 = 0.1 rad/s^2), so "
                    "%.2f means about %.0f rpm/s here.\n", a.subTarget,
                    a.subTarget * 10.0f * 60.0f / 6.2831853f);
    }
    if (wdOk && wd != 0) {
        const double tickMs = 1000.0 / a.rateHz;
        std::printf("  Watchdog is ON: status polling every %.0f ms keeps it fed.\n", tickMs);
        if (tickMs * 3.0 > wd) {
            std::printf("  WARNING: polling interval %.0f ms is more than 1/3 of the watchdog -- "
                        "use --rate-hz %.1f or higher.\n", tickMs, 3000.0 / wd);
        }
    }
}

// dir=0 (DIR_ZERO) is the protocol's real stop signal. Note that
// setMotorMotionAllSigned(..., 0.0f) can NOT produce it (exact 0 is treated
// as the CCW branch -> dir=1/magnitude 0), so go through the unsigned
// setMotorMotionAll() with dir passed explicitly.
bool sendDirZeroStop(WooDrive& drive, const Args& a)
{
    return drive.setMotorMotionAll(a.id, a.accelMs, a.decelMs, a.motionMode, a.subTarget, 0.0f, /*dir=*/0);
}

void printHeader()
{
    std::printf("%8s %6s %12s %10s %8s %8s %8s %8s %8s\n",
        "t(s)", "fault", "position", "velocity", "iqA", "idA", "busA",
        "busV", "tempC");
}

void printRow(double elapsedSec, uint8_t fault, const WooDrive::MotorStatus& s)
{
    std::printf("%8.2f %6u %12.2f %10.2f %8.3f %8.3f %8.3f %8.2f %8.2f\n",
        elapsedSec, static_cast<unsigned>(fault),
        s.position, s.velocity, s.iqCurrent, s.idCurrent, s.busCurrent,
        s.busVoltage, s.temperature);
}

// Polls getFault()+getMotorStatusAll() at a.rateHz and prints one line per
// poll until Ctrl+C (g_stop) or a nonzero fault code is seen. Read-only --
// no SET calls in here. Returns true if it stopped because of a fault.
bool runPollingLoop(WooDrive& drive, const Args& a)
{
    const auto periodMs = std::chrono::milliseconds(static_cast<long long>(1000.0 / a.rateHz));
    const auto startTime = std::chrono::steady_clock::now();
    printHeader();

    while (!g_stop) {
        const auto now = std::chrono::steady_clock::now();
        const double elapsedSec = std::chrono::duration<double>(now - startTime).count();

        uint8_t fault = 0;
        WooDrive::MotorStatus status{};
        const bool okFault = drive.getFault(a.id, fault);
        const bool okStatus = drive.getMotorStatusAll(a.id, status);

        if (okFault && okStatus) {
            printRow(elapsedSec, fault, status);
            if (fault != 0) {
                std::printf("Fault code %u reported -- stopping.\n", static_cast<unsigned>(fault));
                return true;
            }
        } else {
            std::printf("%8.2f  READ FAIL (getFault=%s getMotorStatusAll=%s)\n",
                elapsedSec, okFault ? "ok" : "fail", okStatus ? "ok" : "fail");
        }

        // Always sleep regardless of read success/failure -- no busy-wait.
        std::this_thread::sleep_for(periodMs);
    }
    return false;
}

// After dir=0 the drive still has to decelerate: wait until it reads ~0 rpm
// (up to decel time + 1.5 s) before the final brake / torque-off. A 2nd
// Ctrl+C skips the wait.
void waitForStandstill(WooDrive& drive, const Args& a)
{
    using Clock = std::chrono::steady_clock;
    const auto end = Clock::now() + std::chrono::milliseconds(a.decelMs + 1500);
    while (Clock::now() < end && g_sigints < 2) {
        float v = 0.0f;
        if (drive.getVelocityNow(a.id, v) && std::fabs(v) <= kStandstillRpm) return;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (g_sigints < 2) {
        std::fprintf(stderr, "WARNING: standstill not confirmed in time -- applying the stop anyway.\n");
    }
}

// dir=0, (optionally) wait for standstill, then ONE final action:
//   brake : setMotorBrake(id, 0)  -- 0 = brake (shorted); torque stays on
//   coast : setMotorEnable(id, 0) -- torque off, free-wheeling
// waitStandstill=false (fault / startup failure) stops as fast as possible.
// Only ever called after the polling loop has stopped, so nothing else is
// talking to `drive` concurrently (this tool is single-threaded).
void safeStop(WooDrive& drive, const Args& a, bool waitStandstill)
{
    const bool okZero = sendDirZeroStop(drive, a);
    if (waitStandstill) waitForStandstill(drive, a);
    const bool coast = (a.stopMode == StopMode::Coast);
    const bool okFinal = coast ? drive.setMotorEnable(a.id, 0) : drive.setMotorBrake(a.id, 0);
    std::printf("Stop sequence: dir=0 %s, %s %s\n", okZero ? "ok" : "FAILED",
        coast ? "enable=0 (coast)" : "brake=0 (brake)", okFinal ? "ok" : "FAILED");
    if (!okZero || !okFinal) {
        std::fprintf(stderr,
            "WARNING: stop sequence did not fully succeed -- verify the motor "
            "is actually stopped (e.g. with ../read_status) before walking away.\n");
    }
}

}  // namespace

int main(int argc, char** argv)
{
    Args a;
    if (!parseArgs(argc, argv, a)) return 1;

    PosixSerialTransport serial(a.port.c_str(), a.baudrate);
    if (!requireOpen(serial, a.port)) return 1;

    StdClock clock;
    WooDrive drive(serial, clock);
    drive.setTimeout(200);

    if (!requireReachable(drive, a.id)) return 1;

    std::signal(SIGINT, onSigint);
    printStartupBanner(a);
    printDriveInfo(drive, a);

    // === 1) ENABLE -- enable=1 first, then brake=1 (release); the first of
    // the 3 calls that actually touch the motor.
    if (!drive.setMotorEnable(a.id, 1) || !drive.setMotorBrake(a.id, 1)) {
        std::fprintf(stderr, "Failed to enable ID=%u -- nothing was commanded.\n", a.id);
        return 1;
    }

    // === 2) SPEED COMMAND -- the only call that sets a target velocity.
    if (!drive.setMotorMotionAllSigned(a.id, a.accelMs, a.decelMs, a.motionMode, a.subTarget, a.rpm)) {
        std::fprintf(stderr, "Failed to send motion command -- stopping.\n");
        safeStop(drive, a, /*waitStandstill=*/false);
        return 1;
    }

    const bool faulted = runPollingLoop(drive, a);

    std::printf(faulted ? "\nStopping (fault).\n" : "\nStopping (Ctrl+C).\n");
    // === 3) STOP SEQUENCE -- dir=0, wait, brake=0 or enable=0 (see safeStop()).
    safeStop(drive, a, /*waitStandstill=*/!faulted);
    return faulted ? 1 : 0;
}
