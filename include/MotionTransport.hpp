#pragma once

#include <chrono>
#include <string>

namespace motion {

/** Logical motion axis understood by the controller API. */
enum class Axis {
    X,
    Y,
    Z
};

/** Firmware-reported Cartesian position in millimetres. */
struct Position {
    double x;
    double y;
    double z;
};

/**
 * Communication boundary used by motion::MotionController.
 *
 * Implementations own connection resources. Positions/distances use mm and
 * feedrates use mm/min, matching Marlin G0/G1. Move operations must return
 * only after the device's motion queue has completed and a position has been
 * read, or throw on failure.
 */
class MotionTransport {
public:
    virtual ~MotionTransport() = default;

    /** Open the transport; throws if the device cannot be opened. */
    virtual void connect() = 0;
    /** Close the transport. Safe to call more than once. */
    virtual void disconnect() noexcept = 0;
    virtual bool isConnected() const noexcept = 0;
    virtual std::string firmwareInfo(std::chrono::milliseconds timeout) = 0;
    virtual Position position(std::chrono::milliseconds timeout) = 0;
    virtual void setCurrentPosition(Position position, std::chrono::milliseconds timeout) = 0;
    /** Move by a signed distance; positive and negative values select direction. */
    virtual Position moveRelative(Axis axis,
                                  double distanceMm,
                                  double feedrateMmPerMinute,
                                  std::chrono::milliseconds timeout) = 0;
    /** Move to an absolute coordinate in millimetres. */
    virtual Position moveAbsolute(Axis axis,
                                  double targetPositionMm,
                                  double feedrateMmPerMinute,
                                  std::chrono::milliseconds timeout) = 0;
    /** Move multiple axes to absolute coordinates as one interpolated move. */
    virtual Position moveAbsolute(Position target,
                                  double feedrateMmPerMinute,
                                  std::chrono::milliseconds timeout) = 0;
    /** Execute a full XY circle; offsets are relative to the current position. */
    virtual Position moveArcXY(double centerOffsetXmm,
                               double centerOffsetYmm,
                               bool clockwise,
                               double feedrateMmPerMinute,
                               std::chrono::milliseconds timeout) = 0;
    /** Execute a full XZ circle; offsets are relative to the current position. */
    virtual Position moveArcXZ(double centerOffsetXmm,
                               double centerOffsetZmm,
                               bool clockwise,
                               double feedrateMmPerMinute,
                               std::chrono::milliseconds timeout) = 0;
};

}
