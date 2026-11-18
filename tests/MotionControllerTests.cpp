#include "MotionController.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
class MockTransport final : public motion::MotionTransport {
public:
    void connect() override { connected = true; }
    void disconnect() noexcept override { connected = false; }
    bool isConnected() const noexcept override { return connected; }
    std::string firmwareInfo(std::chrono::milliseconds) override { return "mock firmware"; }
    motion::Position position(std::chrono::milliseconds) override { return currentPosition; }

    void setCurrentPosition(motion::Position position, std::chrono::milliseconds) override {
        currentPosition = position;
        ++setCurrentPositionCount;
    }

    motion::Position moveRelative(motion::Axis axis,
                                  double distanceMm,
                                  double feedrateMmPerMinute,
                                  std::chrono::milliseconds timeout) override {
        lastAxis = axis;
        lastDistanceMm = distanceMm;
        lastFeedrateMmPerMinute = feedrateMmPerMinute;
        lastTimeout = timeout;
        ++moveCount;
        if (failMove) {
            throw std::runtime_error("mock transport failure");
        }
        switch (axis) {
        case motion::Axis::X: currentPosition.x += distanceMm; break;
        case motion::Axis::Y: currentPosition.y += distanceMm; break;
        case motion::Axis::Z: currentPosition.z += distanceMm; break;
        }
        return currentPosition;
    }

    motion::Position moveAbsolute(motion::Axis axis,
                                  double targetPositionMm,
                                  double feedrateMmPerMinute,
                                  std::chrono::milliseconds timeout) override {
        lastAxis = axis;
        lastDistanceMm = targetPositionMm;
        lastFeedrateMmPerMinute = feedrateMmPerMinute;
        lastTimeout = timeout;
        absoluteTargets.push_back(targetPositionMm);
        ++absoluteMoveCount;
        switch (axis) {
        case motion::Axis::X: currentPosition.x = targetPositionMm; break;
        case motion::Axis::Y: currentPosition.y = targetPositionMm; break;
        case motion::Axis::Z: currentPosition.z = targetPositionMm; break;
        }
        return currentPosition;
    }

    motion::Position moveAbsolute(motion::Position target,
                                  double feedrateMmPerMinute,
                                  std::chrono::milliseconds timeout) override {
        lastFeedrateMmPerMinute = feedrateMmPerMinute;
        lastTimeout = timeout;
        coordinatedTargets.push_back(target);
        ++coordinatedMoveCount;
        currentPosition = target;
        return currentPosition;
    }

    motion::Position moveArcXY(double centerOffsetXmm,
                               double centerOffsetYmm,
                               bool clockwise,
                               double feedrateMmPerMinute,
                               std::chrono::milliseconds timeout) override {
        lastArcOffsetXmm = centerOffsetXmm;
        lastArcOffsetYmm = centerOffsetYmm;
        lastArcClockwise = clockwise;
        lastFeedrateMmPerMinute = feedrateMmPerMinute;
        lastTimeout = timeout;
        ++arcMoveCount;
        return currentPosition;
    }

    motion::Position moveArcXZ(double centerOffsetXmm,
                               double centerOffsetZmm,
                               bool clockwise,
                               double feedrateMmPerMinute,
                               std::chrono::milliseconds timeout) override {
        lastArcOffsetXmm = centerOffsetXmm;
        lastArcOffsetYmm = centerOffsetZmm;
        lastArcClockwise = clockwise;
        lastFeedrateMmPerMinute = feedrateMmPerMinute;
        lastTimeout = timeout;
        ++arcMoveCount;
        return currentPosition;
    }

    bool connected{false};
    bool failMove{false};
    int moveCount{0};
    int setCurrentPositionCount{0};
    int absoluteMoveCount{0};
    int coordinatedMoveCount{0};
    int arcMoveCount{0};
    motion::Axis lastAxis{motion::Axis::X};
    double lastDistanceMm{0.0};
    double lastFeedrateMmPerMinute{0.0};
    std::chrono::milliseconds lastTimeout{0};
    std::vector<double> absoluteTargets;
    std::vector<motion::Position> coordinatedTargets;
    double lastArcOffsetXmm{0.0};
    double lastArcOffsetYmm{0.0};
    bool lastArcClockwise{true};
    motion::Position currentPosition{0.0, 0.0, 0.0};
};

motion::MotionLimits testLimits() {
    return {{200.0, 200.0, 180.0}, 150.0, 7200.0,
            std::chrono::seconds(30), std::chrono::seconds(35)};
}

void expect(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

template <typename Function>
void expectThrows(Function&& function, const std::string& message) {
    bool threw = false;
    try {
        function();
    } catch (const std::exception&) {
        threw = true;
    }
    expect(threw, message);
}

void testSynchronizePositionFromFirmware() {
    auto transport = std::make_unique<MockTransport>();
    auto* mock = transport.get();
    mock->currentPosition = {12.5, 34.0, 5.0};
    motion::MotionController controller(std::move(transport), testLimits());
    controller.connect();

    const auto synchronized = controller.synchronizePositionFromFirmware();
    expect(controller.isPositionKnown(),
           "A validated firmware position should establish host-side position certainty");
    expect(synchronized.x == 12.5 && synchronized.y == 34.0 && synchronized.z == 5.0,
           "Synchronization should return the firmware-reported coordinates");
    expect(mock->setCurrentPositionCount == 0,
           "Synchronization must not send G92 or change firmware coordinates");
}

void testPositionSynchronizationRejectsOutOfRangePosition() {
    auto transport = std::make_unique<MockTransport>();
    transport->currentPosition = {201.0, 0.0, 0.0};
    motion::MotionController controller(std::move(transport), testLimits());
    controller.connect();

    expectThrows([&] { controller.synchronizePositionFromFirmware(); },
                 "Firmware positions outside configured limits must be rejected");
    expect(!controller.isPositionKnown(),
           "Rejected firmware positions must not establish host-side position certainty");
}

void testTimedRelativeMove() {
    auto transport = std::make_unique<MockTransport>();
    auto* mock = transport.get();
    motion::MotionController controller(std::move(transport), testLimits());
    controller.connect();
    controller.setCurrentPosition({0.0, 0.0, 0.0});
    controller.move(motion::Axis::X, 100.0, std::chrono::milliseconds(1000));

    expect(mock->lastAxis == motion::Axis::X, "Move should target X");
    expect(std::abs(mock->lastDistanceMm - 100.0) < 1e-9, "Move should preserve distance");
    expect(std::abs(mock->lastFeedrateMmPerMinute - 6000.0) < 1e-9,
           "100 mm in 1000 ms should request 6000 mm/min");
    expect(controller.isPositionKnown(), "Position should remain known after completed move");
    expect(std::abs(controller.position().x - 100.0) < 1e-9, "Position should update after move");
}

void testMoveRequiresKnownPosition() {
    auto transport = std::make_unique<MockTransport>();
    auto* mock = transport.get();
    motion::MotionController controller(std::move(transport), testLimits());
    controller.connect();
    expectThrows(
        [&] { controller.move(motion::Axis::X, 10.0, std::chrono::seconds(1)); },
        "Move without an explicitly established position must fail");
    expect(mock->moveCount == 0, "Rejected move must not reach the transport");
}

void testConfiguredLimitsRejectMove() {
    auto transport = std::make_unique<MockTransport>();
    auto* mock = transport.get();
    motion::MotionController controller(std::move(transport), testLimits());
    controller.connect();
    controller.setCurrentPosition({150.0, 0.0, 0.0});
    expectThrows(
        [&] { controller.move(motion::Axis::X, 60.0, std::chrono::seconds(1)); },
        "Move outside the configured travel range must fail");
    expect(mock->moveCount == 0, "Out-of-range move must not reach the transport");

    expectThrows(
        [&] { controller.move(motion::Axis::X, 100.0, std::chrono::milliseconds(500)); },
        "Move exceeding maximum speed must fail");
    expect(mock->moveCount == 0, "Over-speed move must not reach the transport");
}

void testTransportFailureInvalidatesPosition() {
    auto transport = std::make_unique<MockTransport>();
    auto* mock = transport.get();
    motion::MotionController controller(std::move(transport), testLimits());
    controller.connect();
    controller.setCurrentPosition({0.0, 0.0, 0.0});
    mock->failMove = true;

    expectThrows(
        [&] { controller.move(motion::Axis::Y, 10.0, std::chrono::seconds(1)); },
        "Transport failure should propagate");
    expect(!controller.isPositionKnown(), "Transport failure must invalidate position certainty");
}

void testAbsoluteMoveUsesTransportAbsoluteOperation() {
    auto transport = std::make_unique<MockTransport>();
    auto* mock = transport.get();
    motion::MotionController controller(std::move(transport), testLimits());
    controller.connect();
    controller.setCurrentPosition({10.0, 0.0, 0.0});
    controller.moveTo(motion::Axis::X, 75.0, 1500.0);

    expect(mock->absoluteMoveCount == 1, "Absolute move should use the transport absolute operation");
    expect(mock->moveCount == 0, "Absolute move should not be sent as a relative move");
    expect(std::abs(mock->lastDistanceMm - 75.0) < 1e-9, "Absolute target should be preserved");
    expect(std::abs(mock->lastFeedrateMmPerMinute - 1500.0) < 1e-9,
           "Absolute move feedrate should be in mm/min");
    expect(std::abs(controller.position().x - 75.0) < 1e-9,
           "Position should reflect the completed absolute move");
}

void testSequentialAbsoluteMoves() {
    auto transport = std::make_unique<MockTransport>();
    auto* mock = transport.get();
    motion::MotionController controller(std::move(transport), testLimits());
    controller.connect();
    controller.setCurrentPosition({0.0, 0.0, 0.0});

    controller.moveTo(motion::Axis::X, 100.0, 600.0);
    controller.moveTo(motion::Axis::X, 50.0, 600.0);

    expect(mock->absoluteTargets.size() == 2, "Both absolute moves should reach the transport");
    expect(mock->absoluteTargets[0] == 100.0 && mock->absoluteTargets[1] == 50.0,
           "Absolute moves should be issued in the requested order");
    expect(controller.isPositionKnown(), "Position should remain known after completed moves");
    expect(std::abs(controller.position().x - 50.0) < 1e-9,
           "Final position should reflect the second absolute move");
}

void testEachAxisAndMultiAxisSequences() {
    auto transport = std::make_unique<MockTransport>();
    auto* mock = transport.get();
    motion::MotionController controller(std::move(transport), testLimits());
    controller.connect();
    controller.setCurrentPosition({0.0, 0.0, 0.0});

    controller.move(motion::Axis::X, 1.0, std::chrono::seconds(1));
    expect(mock->lastAxis == motion::Axis::X, "Single-axis X move should address only X");
    expect(controller.position().x == 1.0 && controller.position().y == 0.0 &&
               controller.position().z == 0.0,
           "Single-axis X move must leave the other coordinates unchanged");

    controller.move(motion::Axis::Y, 2.0, std::chrono::seconds(1));
    expect(mock->lastAxis == motion::Axis::Y, "Single-axis Y move should address only Y");
    controller.move(motion::Axis::Z, 3.0, std::chrono::seconds(1));
    expect(mock->lastAxis == motion::Axis::Z, "Single-axis Z move should address only Z");

    const auto finalPosition = controller.position();
    expect(finalPosition.x == 1.0 && finalPosition.y == 2.0 && finalPosition.z == 3.0,
           "A sequence using X, Y and Z should update each axis independently");
    expect(mock->moveCount == 3, "Each requested axis should produce exactly one transport move");
}

void testCoordinatedMoveAndCircle() {
    auto transport = std::make_unique<MockTransport>();
    auto* mock = transport.get();
    motion::MotionController controller(std::move(transport), testLimits());
    controller.connect();
    controller.setCurrentPosition({50.0, 50.0, 0.0});
    controller.moveTo({100.0, 100.0, 0.0}, 600.0);
    expect(mock->coordinatedMoveCount == 1,
           "Multi-axis move should use one coordinated transport operation");
    expect(mock->coordinatedTargets.size() == 1 &&
               mock->coordinatedTargets.front().x == 100.0 &&
               mock->coordinatedTargets.front().y == 100.0,
           "Coordinated move should preserve all target coordinates");

    controller.setCurrentPosition({50.0, 50.0, 0.0});
    controller.moveArcXY(10.0, 0.0, false, 600.0);
    expect(mock->arcMoveCount == 1 && mock->lastArcOffsetXmm == 10.0 &&
               mock->lastArcOffsetYmm == 0.0 && !mock->lastArcClockwise,
           "Arc move should preserve center offsets and direction");
    expect(controller.isPositionKnown(),
           "A successfully completed circle should preserve position certainty");

    controller.setCurrentPosition({50.0, 50.0, 50.0});
    controller.moveArcXZ(10.0, 0.0, false, 600.0);
    expect(mock->arcMoveCount == 2 && mock->lastArcOffsetXmm == 10.0 &&
               mock->lastArcOffsetYmm == 0.0 && !mock->lastArcClockwise,
           "XZ arc should preserve X/Z center offsets and direction");
}

void testArcTravelLimitRejectsBeforeTransport() {
    auto transport = std::make_unique<MockTransport>();
    auto* mock = transport.get();
    motion::MotionController controller(std::move(transport), testLimits());
    controller.connect();
    controller.setCurrentPosition({50.0, 50.0, 0.0});
    expectThrows([&] { controller.moveArcXY(0.0, 0.0, true, 600.0); },
                 "Zero-radius arc must fail");
    expectThrows([&] { controller.moveArcXY(100.0, 0.0, true, 600.0); },
                 "Arc outside travel limits must fail");
    expectThrows([&] { controller.moveArcXZ(0.0, 0.0, true, 600.0); },
                 "Zero-radius XZ arc must fail");
    expectThrows([&] { controller.moveArcXZ(100.0, 0.0, true, 600.0); },
                 "XZ arc outside travel limits must fail");
    expect(mock->arcMoveCount == 0, "Rejected arcs must not reach the transport");
}

}

int main() {
    try {
        testTimedRelativeMove();
        testMoveRequiresKnownPosition();
        testSynchronizePositionFromFirmware();
        testPositionSynchronizationRejectsOutOfRangePosition();
        testConfiguredLimitsRejectMove();
        testTransportFailureInvalidatesPosition();
        testAbsoluteMoveUsesTransportAbsoluteOperation();
        testSequentialAbsoluteMoves();
        testEachAxisAndMultiAxisSequences();
        testCoordinatedMoveAndCircle();
        testArcTravelLimitRejectsBeforeTransport();
    } catch (const std::exception& error) {
        std::cerr << "Test failure: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
    std::cout << "All MotionController tests passed\n";
    return EXIT_SUCCESS;
}
