#pragma once

#include "MotionTransport.hpp"

#include <functional>
#include <string>
#include <vector>

namespace motion {

/**
 * MotionTransport implementation for Marlin over a Linux USB serial device.
 *
 * motion::MotionController is the recommended interface for applications because it
 * applies configured travel and speed limits. sendCommand is a low-level
 * escape hatch that sends arbitrary G-code and does not apply those limits.
 */
class MarlinTransport final : public MotionTransport {
public:
    /** Create a transport for a serial device; does not open it until connect(). */
    explicit MarlinTransport(std::string port, int baudRate = 115200);
    ~MarlinTransport() override;

    MarlinTransport(const MarlinTransport&) = delete;
    MarlinTransport& operator=(const MarlinTransport&) = delete;

    /** Open/configure the serial port. */
    void connect() override;
    void disconnect() noexcept override;
    bool isConnected() const noexcept override;
    std::string firmwareInfo(std::chrono::milliseconds timeout) override;
    /** Read Marlin's step-derived XYZ coordinate estimate. */
    Position position(std::chrono::milliseconds timeout) override;
    /** Set firmware coordinates with G92; does not physically align the axes. */
    void setCurrentPosition(Position position, std::chrono::milliseconds timeout) override;
    /** Send a relative move, wait using M400, restore absolute mode, and read M114. */
    Position moveRelative(Axis axis,
                          double distanceMm,
                          double feedrateMmPerMinute,
                          std::chrono::milliseconds timeout) override;
    /** Send an absolute move, wait using M400, and read M114. */
    Position moveAbsolute(Axis axis,
                          double targetPositionMm,
                          double feedrateMmPerMinute,
                          std::chrono::milliseconds timeout) override;
    /** Send one coordinated absolute G1 move, then wait for completion. */
    Position moveAbsolute(Position target,
                          double feedrateMmPerMinute,
                          std::chrono::milliseconds timeout) override;
    /** Send one full-circle G2/G3 move using center offsets from current XY. */
    Position moveArcXY(double centerOffsetXmm,
                       double centerOffsetYmm,
                       bool clockwise,
                       double feedrateMmPerMinute,
                       std::chrono::milliseconds timeout) override;
    /** Send a full XZ circle using Marlin G18 and G2/G3 I/K offsets. */
    Position moveArcXZ(double centerOffsetXmm,
                       double centerOffsetZmm,
                       bool clockwise,
                       double feedrateMmPerMinute,
                       std::chrono::milliseconds timeout) override;

    /** Wait for queued motion; on failure, request M410 and report uncertain position. */
    void waitForMotionCompletion(std::chrono::milliseconds timeout);

    /**
     * Send one raw G-code line and collect response lines through "ok".
     * Avoid motion G-code here unless the caller provides its own safety checks.
     * Optional callbacks report response lines and periodic wait progress.
     */
    std::vector<std::string> sendCommand(
        const std::string& command,
        std::chrono::milliseconds timeout = std::chrono::seconds(5),
        const std::function<void(const std::string&)>& onResponseLine = {},
        const std::function<void(std::chrono::milliseconds)>& onWaiting = {});

private:
    std::string port_;
    int baudRate_;
    int fileDescriptor_{-1};
};

}
