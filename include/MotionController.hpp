#pragma once

#include "MotionTransport.hpp"

#include <chrono>
#include <memory>
#include <string>

namespace motion {

/**
 * Application-side travel and timing limits. All positions and distances are
 * in millimetres; feedrate is in millimetres per minute.
 */
struct MotionLimits {
    Position maximumPosition;                  ///< Positive coordinate ceiling for X, Y and Z.
    double maximumDistancePerMoveMm;           ///< Maximum absolute distance in one command.
    double maximumFeedrateMmPerMinute;         ///< Maximum requested feedrate.
    std::chrono::milliseconds maximumDuration; ///< Maximum requested/estimated move duration.
    std::chrono::milliseconds commandTimeout;  ///< Timeout passed to transport operations.
};

/**
 * Unit-aware, transport-independent API for XYZ motion.
 *
 * Position is unknown after construction and connection. The caller must
 * physically establish an origin and call setCurrentPosition before motion.
 * Operations are synchronous and throw on validation, communication, or
 * firmware errors. Any failed operation that may affect coordinates
 * invalidates position certainty.
 */
class MotionController {
public:
    /**
     * Take ownership of a transport and validate the safety limits.
     * @throws std::invalid_argument for a null transport or invalid limits.
     */
    MotionController(std::unique_ptr<MotionTransport> transport, MotionLimits limits);

    /** Connect and verify a non-empty firmware-identification response. */
    void connect();
    /** Disconnect and mark the current position unknown. */
    void disconnect();
    bool isConnected() const noexcept;

    /** Return the firmware identification string. */
    std::string firmwareInfo();
    /**
     * Read the firmware-estimated position. This does not establish an origin.
     * @throws std::runtime_error on communication or response errors.
     */
    Position position();
    /** Whether a trusted coordinate origin has been explicitly established. */
    bool isPositionKnown() const noexcept;

    /**
     * Adopt Marlin's reported position as the current host-side position
     * without changing firmware coordinates. Call only after homing and
     * verifying that the firmware coordinate frame is physically trustworthy.
     */
    Position synchronizePositionFromFirmware();

    /**
     * Set the current coordinate without physically moving the machine.
     * The caller must first align the machine to the chosen physical origin.
     */
    void setCurrentPosition(Position position);
    /**
     * Move by a signed distance in the requested duration.
     *
     * Duration determines the requested average feedrate; acceleration and
     * firmware settings mean it is not a guarantee of exact physical elapsed
     * time. The call waits synchronously for completion.
     */
    void move(Axis axis, double distanceMm, std::chrono::milliseconds duration);
    /** Synchronously move an axis to an absolute coordinate at feedrate mm/min. */
    void moveTo(Axis axis, double targetPositionMm, double feedrateMmPerMinute);
    /** Synchronously interpolate multiple axes to absolute coordinates. */
    void moveTo(Position target, double feedrateMmPerMinute);
    /** Execute one full XY circle around the given center offset from current XY. */
    void moveArcXY(double centerOffsetXmm,
                   double centerOffsetYmm,
                   bool clockwise,
                   double feedrateMmPerMinute);
    /** Execute one full XZ circle; requires firmware CNC_WORKSPACE_PLANES support. */
    void moveArcXZ(double centerOffsetXmm,
                   double centerOffsetZmm,
                   bool clockwise,
                   double feedrateMmPerMinute);

private:
    void ensureConnected() const;
    void validatePosition(Position position) const;
    void validateFeedrate(double feedrateMmPerMinute) const;
    void executeMove(Axis axis, double distanceMm, double feedrateMmPerMinute);
    void executeMoveTo(Axis axis, double targetPositionMm, double feedrateMmPerMinute);
    void executeMoveTo(Position target, double feedrateMmPerMinute);
    void executeArcXY(double centerOffsetXmm,
                      double centerOffsetYmm,
                      bool clockwise,
                      double feedrateMmPerMinute);
    void executeArcXZ(double centerOffsetXmm,
                      double centerOffsetZmm,
                      bool clockwise,
                      double feedrateMmPerMinute);

    std::unique_ptr<MotionTransport> transport_;
    MotionLimits limits_;
    Position currentPosition_{0.0, 0.0, 0.0};
    bool positionKnown_{false};
};

}
