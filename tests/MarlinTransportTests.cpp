#include "MotionController.hpp"
#include "MarlinTransport.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <exception>
#include <fcntl.h>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

namespace {
void expect(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void runSerialEmulator(int masterFd,
                       std::atomic<bool>& stop,
                       std::mutex& commandsMutex,
                       std::vector<std::string>& commands,
                       bool suppressM400Response = false) {
    std::string line;
    while (!stop.load()) {
        pollfd descriptor{masterFd, POLLIN, 0};
        const int pollResult = ::poll(&descriptor, 1, 20);
        if (pollResult <= 0) {
            continue;
        }

        char buffer[256];
        const auto bytesRead = ::read(masterFd, buffer, sizeof(buffer));
        if (bytesRead < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EIO) {
                continue;
            }
            return;
        }
        for (ssize_t index = 0; index < bytesRead; ++index) {
            const char character = buffer[index];
            if (character != '\n') {
                if (character != '\r') {
                    line.push_back(character);
                }
                continue;
            }

            {
                std::lock_guard<std::mutex> lock(commandsMutex);
                commands.push_back(line);
            }
            const std::string response = suppressM400Response && line == "M400"
                ? ""
                : line == "M115"
                ? "FIRMWARE_NAME:MockMarlin\nok\n"
                : line == "M114"
                    ? "X:100.000 Y:50.000 Z:0.000\nok\n"
                    : line == "G28"
                        ? "echo:Unknown command: \"M420 S1\"\nok\n"
                    : line == "NOT_A_COMMAND"
                        ? "echo:Unknown command: \"NOT_A_COMMAND\"\nok\n"
                    : "ok\n";
            std::size_t written = 0;
            while (written < response.size()) {
                const auto result = ::write(masterFd, response.data() + written,
                                            response.size() - written);
                if (result < 0) {
                    if (errno == EINTR) {
                        continue;
                    }
                    return;
                }
                written += static_cast<std::size_t>(result);
            }
            line.clear();
        }
    }
}

void testTimedOutM400RequestsQuickstop() {
    int masterFd = ::posix_openpt(O_RDWR | O_NOCTTY);
    expect(masterFd >= 0, "Could not create pseudo-terminal master");
    try {
        expect(::grantpt(masterFd) == 0, "Could not grant pseudo-terminal access");
        expect(::unlockpt(masterFd) == 0, "Could not unlock pseudo-terminal");
        char* slavePath = ::ptsname(masterFd);
        expect(slavePath != nullptr, "Could not obtain pseudo-terminal path");

        std::atomic<bool> stop{false};
        std::mutex commandsMutex;
        std::vector<std::string> commands;
        std::thread emulator(runSerialEmulator, masterFd, std::ref(stop),
                             std::ref(commandsMutex), std::ref(commands), true);

        std::exception_ptr testFailure;
        try {
            motion::MarlinTransport transport(slavePath, 115200);
            transport.connect();
            bool reportedQuickstop = false;
            try {
                transport.moveAbsolute(motion::Axis::X, 10.0, 600.0,
                                       std::chrono::milliseconds(50));
            } catch (const std::runtime_error& error) {
                const std::string message = error.what();
                reportedQuickstop =
                    message.find("M410 quickstop request was acknowledged") !=
                    std::string::npos &&
                    message.find("position is unknown") != std::string::npos;
            }
            expect(reportedQuickstop,
                   "An M400 timeout should request M410 and report uncertain position");
            transport.disconnect();
        } catch (...) {
            testFailure = std::current_exception();
        }

        stop.store(true);
        emulator.join();
        ::close(masterFd);
        masterFd = -1;
        if (testFailure) {
            std::rethrow_exception(testFailure);
        }

        std::lock_guard<std::mutex> lock(commandsMutex);
        expect(std::find(commands.begin(), commands.end(), "M400") != commands.end(),
               "The move should wait for M400 before applying timeout recovery");
        expect(std::find(commands.begin(), commands.end(), "M410") != commands.end(),
               "An M400 timeout should send a quickstop request");
    } catch (...) {
        if (masterFd >= 0) {
            ::close(masterFd);
        }
        throw;
    }
}

void testMarlinFeedrateAndMoveCompletion() {
    int masterFd = ::posix_openpt(O_RDWR | O_NOCTTY);
    expect(masterFd >= 0, "Could not create pseudo-terminal master");
    try {
        expect(::grantpt(masterFd) == 0, "Could not grant pseudo-terminal access");
        expect(::unlockpt(masterFd) == 0, "Could not unlock pseudo-terminal");
        char* slavePath = ::ptsname(masterFd);
        expect(slavePath != nullptr, "Could not obtain pseudo-terminal path");

        std::atomic<bool> stop{false};
        std::mutex commandsMutex;
        std::vector<std::string> commands;
        std::thread emulator(runSerialEmulator, masterFd, std::ref(stop),
                             std::ref(commandsMutex), std::ref(commands), false);

        std::exception_ptr testFailure;
        try {
            motion::MotionLimits limits{
                {200.0, 200.0, 180.0},
                100.0,
                6000.0,
                std::chrono::seconds(2),
                std::chrono::seconds(5)};
            auto transport = std::make_unique<motion::MarlinTransport>(slavePath, 115200);
            auto* marlinTransport = transport.get();
            motion::MotionController controller(std::move(transport), limits);
            controller.connect();
            expect(controller.firmwareInfo().find("MockMarlin") != std::string::npos,
                   "Firmware response should be returned to the API caller");
            controller.setCurrentPosition({0.0, 0.0, 0.0});
            controller.move(motion::Axis::X, 100.0, std::chrono::milliseconds(1000));
            expect(controller.isPositionKnown(), "Completed move should report known firmware position");
            expect(controller.position().x == 100.0, "M114 response should be parsed");
            controller.moveTo({100.0, 100.0, 0.0}, 6000.0);
            controller.moveArcXY(-10.0, 0.0, true, 6000.0);
            marlinTransport->moveArcXZ(-10.0, 0.0, true, 6000.0,
                                       std::chrono::seconds(2));

            std::vector<std::string> homingProgress;
            const auto homingResponse = marlinTransport->sendCommand(
                "G28", std::chrono::seconds(2),
                [&homingProgress](const std::string& line) {
                    homingProgress.push_back(line);
                });
            expect(std::find(homingResponse.begin(), homingResponse.end(),
                             "echo:Unknown command: \"M420 S1\"") != homingResponse.end(),
                   "The optional M420 leveling-restore warning should be preserved in the G28 response");
            expect(homingProgress == homingResponse,
                   "Response lines should be reported as they arrive during long commands");

            bool rejectedUnknownCommand = false;
            try {
                marlinTransport->sendCommand("NOT_A_COMMAND");
            } catch (const std::runtime_error& error) {
                rejectedUnknownCommand =
                    std::string(error.what()).find("Unknown command") != std::string::npos;
            }
            expect(rejectedUnknownCommand,
                   "Unknown commands other than the optional M420 homing warning must still fail");
            expect(marlinTransport->position(std::chrono::seconds(2)).x == 100.0,
                   "The final ok from a rejected command must be consumed to keep responses synchronized");
            controller.disconnect();
        } catch (...) {
            testFailure = std::current_exception();
        }

        stop.store(true);
        emulator.join();
        ::close(masterFd);
        masterFd = -1;
        if (testFailure) {
            std::rethrow_exception(testFailure);
        }

        std::lock_guard<std::mutex> lock(commandsMutex);
        const auto moveCommand = std::find(commands.begin(), commands.end(),
                                           "G1 X100.000 F6000.000");
        expect(moveCommand != commands.end(),
               "The API feedrate in mm/min should be sent unchanged to Marlin");
        const auto queueWait = std::find(moveCommand, commands.end(), "M400");
        const auto absoluteModeRestore = std::find(moveCommand, commands.end(), "G90");
        const auto positionQuery = std::find(moveCommand, commands.end(), "M114");
        expect(queueWait != commands.end() && absoluteModeRestore != commands.end() &&
                   positionQuery != commands.end(),
               "Move must wait for the queue, restore absolute mode, then query position");
        expect(moveCommand < queueWait && queueWait < absoluteModeRestore &&
                   absoluteModeRestore < positionQuery,
               "Move completion and position query commands must be ordered safely");
        expect(std::find(commands.begin(), commands.end(),
                         "G1 X100.000 Y100.000 Z0.000 F6000.000") != commands.end(),
               "Coordinated XY motion should be sent as one interpolated G1 command");
        const auto arcCommand = std::find(commands.begin(), commands.end(),
                                          "G2 I-10.000 J0.000 F6000.000");
        expect(arcCommand != commands.end(),
               "Clockwise circle should be sent as a full-circle G2 command");
        expect(std::find(arcCommand, commands.end(), "M400") != commands.end(),
               "Arc move should wait for Marlin's motion queue");
        const auto xzPlane = std::find(commands.begin(), commands.end(), "G18");
        const auto xzArc = std::find(commands.begin(), commands.end(),
                                     "G2 I-10.000 K0.000 F6000.000");
        const auto xyPlaneRestore = std::find(commands.begin(), commands.end(), "G17");
        expect(xzPlane != commands.end() && xzArc != commands.end() &&
                   xyPlaneRestore != commands.end() && xzPlane < xzArc &&
                   xzArc < xyPlaneRestore,
               "XZ circle should select G18, send one G2 I/K arc, and restore G17");
        expect(std::find(xzArc, commands.end(), "M400") != commands.end(),
               "XZ arc should wait for Marlin's planner before restoring the plane");
    } catch (...) {
        if (masterFd >= 0) {
            ::close(masterFd);
        }
        throw;
    }
}
}

int main() {
    try {
        testMarlinFeedrateAndMoveCompletion();
        testTimedOutM400RequestsQuickstop();
    } catch (const std::exception& error) {
        std::cerr << "Test failure: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
    std::cout << "All MarlinTransport tests passed\n";
    return EXIT_SUCCESS;
}
