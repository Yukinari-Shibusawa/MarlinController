#include "MotionController.hpp"

#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace motion {
namespace {
double coordinate(Position position, Axis axis) {
    switch (axis) {
    case Axis::X: return position.x;
    case Axis::Y: return position.y;
    case Axis::Z: return position.z;
    }
    throw std::invalid_argument("Invalid axis");
}

double maximumCoordinate(Position position, Axis axis) {
    return coordinate(position, axis);
}

void validatePositiveFinite(double value, const char* field) {
    if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument(std::string(field) + " must be finite and positive");
    }
}
}

MotionController::MotionController(std::unique_ptr<MotionTransport> transport, MotionLimits limits)
    : transport_(std::move(transport)), limits_(limits) {
    if (!transport_) {
        throw std::invalid_argument("Motion transport must not be null");
    }
    validatePositiveFinite(limits_.maximumPosition.x, "maximum X position");
    validatePositiveFinite(limits_.maximumPosition.y, "maximum Y position");
    validatePositiveFinite(limits_.maximumPosition.z, "maximum Z position");
    validatePositiveFinite(limits_.maximumDistancePerMoveMm, "maximum move distance");
    validatePositiveFinite(limits_.maximumFeedrateMmPerMinute, "maximum feedrate");
    if (limits_.maximumDuration.count() <= 0 || limits_.commandTimeout.count() <= 0 ||
        limits_.commandTimeout < limits_.maximumDuration) {
        throw std::invalid_argument(
            "Duration limits must be positive and command timeout must cover maximum duration");
    }
}

void MotionController::connect() {
    if (transport_->isConnected()) {
        return;
    }
    transport_->connect();
    try {
        if (transport_->firmwareInfo(limits_.commandTimeout).empty()) {
            throw std::runtime_error("Firmware did not return identifying information");
        }
    } catch (...) {
        transport_->disconnect();
        throw;
    }
    positionKnown_ = false;
}

void MotionController::disconnect() {
    transport_->disconnect();
    positionKnown_ = false;
}

bool MotionController::isConnected() const noexcept {
    return transport_->isConnected();
}

std::string MotionController::firmwareInfo() {
    ensureConnected();
    try {
        return transport_->firmwareInfo(limits_.commandTimeout);
    } catch (...) {
        positionKnown_ = false;
        throw;
    }
}

Position MotionController::position() {
    ensureConnected();
    try {
        const Position reportedPosition = transport_->position(limits_.commandTimeout);
        if (positionKnown_) {
            validatePosition(reportedPosition);
            currentPosition_ = reportedPosition;
        }
        return reportedPosition;
    } catch (...) {
        positionKnown_ = false;
        throw;
    }
}

bool MotionController::isPositionKnown() const noexcept {
    return positionKnown_;
}

Position MotionController::synchronizePositionFromFirmware() {
    ensureConnected();
    positionKnown_ = false;
    try {
        const Position reportedPosition = transport_->position(limits_.commandTimeout);
        validatePosition(reportedPosition);
        currentPosition_ = reportedPosition;
        positionKnown_ = true;
        return reportedPosition;
    } catch (...) {
        positionKnown_ = false;
        throw;
    }
}

void MotionController::setCurrentPosition(Position position) {
    ensureConnected();
    validatePosition(position);
    positionKnown_ = false;
    transport_->setCurrentPosition(position, limits_.commandTimeout);
    currentPosition_ = position;
    positionKnown_ = true;
}

void MotionController::move(Axis axis,
                            double distanceMm,
                            std::chrono::milliseconds duration) {
    ensureConnected();
    if (!positionKnown_) {
        throw std::runtime_error("Position is unknown; set the current position before moving");
    }
    if (!std::isfinite(distanceMm) || distanceMm == 0.0) {
        throw std::invalid_argument("Move distance must be finite and non-zero");
    }
    if (std::abs(distanceMm) > limits_.maximumDistancePerMoveMm) {
        throw std::out_of_range("Move distance exceeds the configured per-move limit");
    }
    if (duration.count() <= 0 || duration > limits_.maximumDuration) {
        throw std::out_of_range("Requested duration must be positive and within the configured limit");
    }

    Position target = currentPosition_;
    switch (axis) {
    case Axis::X: target.x += distanceMm; break;
    case Axis::Y: target.y += distanceMm; break;
    case Axis::Z: target.z += distanceMm; break;
    default: throw std::invalid_argument("Invalid axis");
    }
    validatePosition(target);

    const double durationSeconds = std::chrono::duration<double>(duration).count();
    const double feedrateMmPerMinute = std::abs(distanceMm) / durationSeconds * 60.0;
    validateFeedrate(feedrateMmPerMinute);
    executeMove(axis, distanceMm, feedrateMmPerMinute);
}

void MotionController::moveTo(Axis axis,
                              double targetPositionMm,
                              double feedrateMmPerMinute) {
    ensureConnected();
    if (!positionKnown_) {
        throw std::runtime_error("Position is unknown; set the current position before moving");
    }
    if (!std::isfinite(targetPositionMm)) {
        throw std::invalid_argument("Target position must be finite");
    }
    validateFeedrate(feedrateMmPerMinute);

    const double distanceMm = targetPositionMm - coordinate(currentPosition_, axis);
    if (std::abs(distanceMm) > limits_.maximumDistancePerMoveMm) {
        throw std::out_of_range("Move distance exceeds the configured per-move limit");
    }
    Position target = currentPosition_;
    switch (axis) {
    case Axis::X: target.x = targetPositionMm; break;
    case Axis::Y: target.y = targetPositionMm; break;
    case Axis::Z: target.z = targetPositionMm; break;
    default: throw std::invalid_argument("Invalid axis");
    }
    validatePosition(target);
    if (distanceMm == 0.0) {
        return;
    }
    const double estimatedDurationSeconds =
        std::abs(distanceMm) * 60.0 / feedrateMmPerMinute;
    if (estimatedDurationSeconds * 1000.0 >
        static_cast<double>(limits_.maximumDuration.count())) {
        throw std::out_of_range("Estimated move duration exceeds the configured maximum");
    }
    executeMoveTo(axis, targetPositionMm, feedrateMmPerMinute);
}

void MotionController::moveTo(Position target, double feedrateMmPerMinute) {
    ensureConnected();
    if (!positionKnown_) {
        throw std::runtime_error("Position is unknown; set the current position before moving");
    }
    validatePosition(target);
    validateFeedrate(feedrateMmPerMinute);
    const double dx = target.x - currentPosition_.x;
    const double dy = target.y - currentPosition_.y;
    const double dz = target.z - currentPosition_.z;
    const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (distance > limits_.maximumDistancePerMoveMm) {
        throw std::out_of_range("Move distance exceeds the configured per-move limit");
    }
    if (distance == 0.0) return;
    const double estimatedDurationSeconds = distance * 60.0 / feedrateMmPerMinute;
    if (estimatedDurationSeconds * 1000.0 >
        static_cast<double>(limits_.maximumDuration.count())) {
        throw std::out_of_range("Estimated move duration exceeds the configured maximum");
    }
    executeMoveTo(target, feedrateMmPerMinute);
}

void MotionController::moveArcXY(double centerOffsetXmm,
                                 double centerOffsetYmm,
                                 bool clockwise,
                                 double feedrateMmPerMinute) {
    ensureConnected();
    if (!positionKnown_) {
        throw std::runtime_error("Position is unknown; set the current position before moving");
    }
    if (!std::isfinite(centerOffsetXmm) || !std::isfinite(centerOffsetYmm)) {
        throw std::invalid_argument("Arc center offsets must be finite");
    }
    validateFeedrate(feedrateMmPerMinute);
    const double radius = std::hypot(centerOffsetXmm, centerOffsetYmm);
    if (radius <= 0.0) {
        throw std::invalid_argument("Arc radius must be positive");
    }
    const double minimumX = currentPosition_.x + centerOffsetXmm - radius;
    const double maximumX = currentPosition_.x + centerOffsetXmm + radius;
    const double minimumY = currentPosition_.y + centerOffsetYmm - radius;
    const double maximumY = currentPosition_.y + centerOffsetYmm + radius;
    if (minimumX < 0.0 || maximumX > limits_.maximumPosition.x ||
        minimumY < 0.0 || maximumY > limits_.maximumPosition.y) {
        throw std::out_of_range("Arc is outside configured XY travel limits");
    }
    const double pathLength = 2.0 * std::acos(-1.0) * radius;
    if (pathLength > limits_.maximumDistancePerMoveMm) {
        throw std::out_of_range("Arc length exceeds the configured per-move limit");
    }
    const double estimatedDurationSeconds = pathLength * 60.0 / feedrateMmPerMinute;
    if (estimatedDurationSeconds * 1000.0 >
        static_cast<double>(limits_.maximumDuration.count())) {
        throw std::out_of_range("Estimated move duration exceeds the configured maximum");
    }
    executeArcXY(centerOffsetXmm, centerOffsetYmm, clockwise, feedrateMmPerMinute);
}

void MotionController::moveArcXZ(double centerOffsetXmm,
                                 double centerOffsetZmm,
                                 bool clockwise,
                                 double feedrateMmPerMinute) {
    ensureConnected();
    if (!positionKnown_) {
        throw std::runtime_error("Position is unknown; set the current position before moving");
    }
    if (!std::isfinite(centerOffsetXmm) || !std::isfinite(centerOffsetZmm)) {
        throw std::invalid_argument("Arc center offsets must be finite");
    }
    validateFeedrate(feedrateMmPerMinute);
    const double radius = std::hypot(centerOffsetXmm, centerOffsetZmm);
    if (radius <= 0.0) {
        throw std::invalid_argument("Arc radius must be positive");
    }
    const double minimumX = currentPosition_.x + centerOffsetXmm - radius;
    const double maximumX = currentPosition_.x + centerOffsetXmm + radius;
    const double minimumZ = currentPosition_.z + centerOffsetZmm - radius;
    const double maximumZ = currentPosition_.z + centerOffsetZmm + radius;
    if (minimumX < 0.0 || maximumX > limits_.maximumPosition.x ||
        minimumZ < 0.0 || maximumZ > limits_.maximumPosition.z) {
        throw std::out_of_range("Arc is outside configured XZ travel limits");
    }
    const double pathLength = 2.0 * std::acos(-1.0) * radius;
    if (pathLength > limits_.maximumDistancePerMoveMm) {
        throw std::out_of_range("Arc length exceeds the configured per-move limit");
    }
    const double estimatedDurationSeconds = pathLength * 60.0 / feedrateMmPerMinute;
    if (estimatedDurationSeconds * 1000.0 >
        static_cast<double>(limits_.maximumDuration.count())) {
        throw std::out_of_range("Estimated move duration exceeds the configured maximum");
    }
    executeArcXZ(centerOffsetXmm, centerOffsetZmm, clockwise, feedrateMmPerMinute);
}

void MotionController::ensureConnected() const {
    if (!transport_->isConnected()) {
        throw std::runtime_error("Motion controller is not connected");
    }
}

void MotionController::validatePosition(Position position) const {
    const std::array<double, 3> coordinates{position.x, position.y, position.z};
    const std::array<double, 3> maximums{
        maximumCoordinate(limits_.maximumPosition, Axis::X),
        maximumCoordinate(limits_.maximumPosition, Axis::Y),
        maximumCoordinate(limits_.maximumPosition, Axis::Z)};
    for (std::size_t index = 0; index < coordinates.size(); ++index) {
        if (!std::isfinite(coordinates[index]) || coordinates[index] < 0.0 ||
            coordinates[index] > maximums[index]) {
            throw std::out_of_range("Position is outside configured travel limits");
        }
    }
}

void MotionController::validateFeedrate(double feedrateMmPerMinute) const {
    validatePositiveFinite(feedrateMmPerMinute, "Feedrate");
    if (feedrateMmPerMinute > limits_.maximumFeedrateMmPerMinute) {
        throw std::out_of_range("Feedrate exceeds the configured maximum");
    }
}

void MotionController::executeMove(Axis axis,
                                   double distanceMm,
                                   double feedrateMmPerMinute) {
    // The endpoint is unknown until transport reports the completed move and a fresh position.
    positionKnown_ = false;
    try {
        currentPosition_ =
            transport_->moveRelative(axis, distanceMm, feedrateMmPerMinute,
                                     limits_.commandTimeout);
        validatePosition(currentPosition_);
        positionKnown_ = true;
    } catch (...) {
        positionKnown_ = false;
        throw;
    }
}

void MotionController::executeMoveTo(Axis axis,
                                     double targetPositionMm,
                                     double feedrateMmPerMinute) {
    positionKnown_ = false;
    try {
        currentPosition_ = transport_->moveAbsolute(
            axis, targetPositionMm, feedrateMmPerMinute, limits_.commandTimeout);
        validatePosition(currentPosition_);
        positionKnown_ = true;
    } catch (...) {
        positionKnown_ = false;
        throw;
    }
}

void MotionController::executeMoveTo(Position target, double feedrateMmPerMinute) {
    positionKnown_ = false;
    try {
        currentPosition_ =
            transport_->moveAbsolute(target, feedrateMmPerMinute, limits_.commandTimeout);
        validatePosition(currentPosition_);
        positionKnown_ = true;
    } catch (...) {
        positionKnown_ = false;
        throw;
    }
}

void MotionController::executeArcXY(double centerOffsetXmm,
                                    double centerOffsetYmm,
                                    bool clockwise,
                                    double feedrateMmPerMinute) {
    positionKnown_ = false;
    try {
        currentPosition_ = transport_->moveArcXY(centerOffsetXmm, centerOffsetYmm,
                                                 clockwise, feedrateMmPerMinute,
                                                 limits_.commandTimeout);
        validatePosition(currentPosition_);
        positionKnown_ = true;
    } catch (...) {
        positionKnown_ = false;
        throw;
    }
}

void MotionController::executeArcXZ(double centerOffsetXmm,
                                    double centerOffsetZmm,
                                    bool clockwise,
                                    double feedrateMmPerMinute) {
    positionKnown_ = false;
    try {
        currentPosition_ = transport_->moveArcXZ(centerOffsetXmm, centerOffsetZmm,
                                                 clockwise, feedrateMmPerMinute,
                                                 limits_.commandTimeout);
        validatePosition(currentPosition_);
        positionKnown_ = true;
    } catch (...) {
        positionKnown_ = false;
        throw;
    }
}

}
