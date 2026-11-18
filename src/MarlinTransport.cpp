#include "MarlinTransport.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstring>
#include <exception>
#include <fcntl.h>
#include <iomanip>
#include <limits>
#include <locale>
#include <poll.h>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <termios.h>
#include <unistd.h>
#include <utility>

namespace motion {
namespace {
speed_t toTermiosSpeed(int baudRate) {
    switch (baudRate) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    default:
        throw std::invalid_argument("Unsupported baud rate: " + std::to_string(baudRate));
    }
}

void writeAll(int fileDescriptor, const std::string& data) {
    std::size_t written = 0;
    while (written < data.size()) {
        const auto result = ::write(fileDescriptor, data.data() + written, data.size() - written);
        if (result < 0) {
            if (errno == EINTR) {
                continue;
            }
            throw std::runtime_error("Serial write failed: " + std::string(std::strerror(errno)));
        }
        if (result == 0) {
            throw std::runtime_error("Serial write returned no data");
        }
        written += static_cast<std::size_t>(result);
    }
}

std::string formatNumber(double number) {
    if (!std::isfinite(number)) {
        throw std::invalid_argument("G-code values must be finite");
    }
    std::ostringstream output;
    output.imbue(std::locale::classic());
    output << std::fixed << std::setprecision(3) << number;
    return output.str();
}

char axisLetter(Axis axis) {
    switch (axis) {
    case Axis::X: return 'X';
    case Axis::Y: return 'Y';
    case Axis::Z: return 'Z';
    }
    throw std::invalid_argument("Invalid axis");
}

void validateMove(double distanceOrPosition, double feedrateMmPerMinute,
                  std::chrono::milliseconds timeout) {
    if (!std::isfinite(distanceOrPosition) || !std::isfinite(feedrateMmPerMinute) ||
        feedrateMmPerMinute <= 0.0 || timeout.count() <= 0) {
        throw std::invalid_argument("Invalid move parameters");
    }
}

class MotionCompletionError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

void waitForMotionCompletionCommand(MarlinTransport& transport,
                                    std::chrono::milliseconds timeout) {
    try {
        // M400 blocks until queued motion completes; its acknowledgement is the sync point.
        transport.sendCommand("M400", timeout);
    } catch (const std::exception& completionError) {
        try {
            // A timeout/error is not proof that motion stopped, so request Marlin quickstop.
            transport.sendCommand("M410", std::chrono::seconds(2));
        } catch (const std::exception& quickstopError) {
            throw MotionCompletionError(
                "M400 failed (" + std::string(completionError.what()) +
                "); M410 quickstop request failed (" + quickstopError.what() +
                "). Motion may still be active; position is unknown");
        }
        throw MotionCompletionError(
            "M400 failed (" + std::string(completionError.what()) +
            "); M410 quickstop request was acknowledged. Physical stop is not "
            "verified; position is unknown");
    }
}

}

MarlinTransport::MarlinTransport(std::string port, int baudRate)
    : port_(std::move(port)), baudRate_(baudRate) {
    if (port_.empty()) {
        throw std::invalid_argument("Serial port path must not be empty");
    }
    toTermiosSpeed(baudRate_);
}

MarlinTransport::~MarlinTransport() {
    disconnect();
}

void MarlinTransport::connect() {
    if (isConnected()) {
        return;
    }
    const speed_t speed = toTermiosSpeed(baudRate_);
    fileDescriptor_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY);
    if (fileDescriptor_ < 0) {
        throw std::runtime_error("Cannot open serial port " + port_ + ": " +
                                 std::string(std::strerror(errno)));
    }

    termios settings{};
    if (tcgetattr(fileDescriptor_, &settings) != 0) {
        const std::string error = std::strerror(errno);
        disconnect();
        throw std::runtime_error("Cannot read serial port settings: " + error);
    }

    cfmakeraw(&settings);
    if (cfsetispeed(&settings, speed) != 0 || cfsetospeed(&settings, speed) != 0) {
        const std::string error = std::strerror(errno);
        disconnect();
        throw std::runtime_error("Cannot set serial baud rate: " + error);
    }
    settings.c_cflag |= CLOCAL | CREAD;
    settings.c_cflag &= ~CSTOPB;
    settings.c_cflag &= ~PARENB;
#ifdef CRTSCTS
    settings.c_cflag &= ~CRTSCTS;
#endif
    settings.c_cflag &= ~CSIZE;
    settings.c_cflag |= CS8;
    settings.c_cc[VMIN] = 0;
    settings.c_cc[VTIME] = 0;

    if (tcsetattr(fileDescriptor_, TCSANOW, &settings) != 0) {
        const std::string error = std::strerror(errno);
        disconnect();
        throw std::runtime_error("Cannot configure serial port: " + error);
    }
    if (tcflush(fileDescriptor_, TCIOFLUSH) != 0) {
        const std::string error = std::strerror(errno);
        disconnect();
        throw std::runtime_error("Cannot flush serial port: " + error);
    }
}

void MarlinTransport::disconnect() noexcept {
    if (fileDescriptor_ >= 0) {
        ::close(fileDescriptor_);
        fileDescriptor_ = -1;
    }
}

bool MarlinTransport::isConnected() const noexcept {
    return fileDescriptor_ >= 0;
}

std::string MarlinTransport::firmwareInfo(std::chrono::milliseconds timeout) {
    const auto response = sendCommand("M115", timeout);
    std::ostringstream output;
    for (const auto& line : response) {
        std::string normalized = line;
        std::transform(normalized.begin(), normalized.end(), normalized.begin(),
                       [](unsigned char character) {
                           return static_cast<char>(std::tolower(character));
                       });
        if (normalized != "ok" && normalized.rfind("ok ", 0) != 0) {
            if (output.tellp() > 0) {
                output << '\n';
            }
            output << line;
        }
    }
    return output.str();
}

Position MarlinTransport::position(std::chrono::milliseconds timeout) {
    const auto response = sendCommand("M114", timeout);
    static const std::regex coordinates(
        R"(X:\s*(-?[0-9]+(?:\.[0-9]+)?)\s+Y:\s*(-?[0-9]+(?:\.[0-9]+)?)\s+Z:\s*(-?[0-9]+(?:\.[0-9]+)?))",
        std::regex::icase);
    for (const auto& line : response) {
        std::smatch match;
        if (std::regex_search(line, match, coordinates)) {
            return {std::stod(match[1]), std::stod(match[2]), std::stod(match[3])};
        }
    }
    throw std::runtime_error("Could not parse XYZ position from M114 response");
}

void MarlinTransport::setCurrentPosition(Position position, std::chrono::milliseconds timeout) {
    sendCommand("G21", timeout);
    sendCommand("G92 X" + formatNumber(position.x) +
                " Y" + formatNumber(position.y) +
                " Z" + formatNumber(position.z), timeout);
}

Position MarlinTransport::moveRelative(Axis axis,
                                       double distanceMm,
                                       double feedrateMmPerMinute,
                                       std::chrono::milliseconds timeout) {
    validateMove(distanceMm, feedrateMmPerMinute, timeout);
    sendCommand("G21");
    try {
        // G91 changes modal state; restore G90 on every recoverable path.
        sendCommand("G91");
        sendCommand(std::string("G1 ") + axisLetter(axis) + formatNumber(distanceMm) +
                        " F" + formatNumber(feedrateMmPerMinute),
                    timeout);
        waitForMotionCompletion(timeout);
        sendCommand("G90");
    } catch (const MotionCompletionError&) {
        // M400/M410 failure makes the physical endpoint uncertain; do not mask that state.
        throw;
    } catch (...) {
        const std::exception_ptr moveError = std::current_exception();
        try {
            sendCommand("G90");
        } catch (const std::exception& recoveryError) {
            try {
                std::rethrow_exception(moveError);
            } catch (const std::exception& originalError) {
                throw std::runtime_error(
                    "Move failed (" + std::string(originalError.what()) +
                    ") and Marlin could not be restored to absolute mode (" +
                    recoveryError.what() + ")");
            }
        }
        std::rethrow_exception(moveError);
    }
    return position(timeout);
}

Position MarlinTransport::moveAbsolute(Axis axis,
                                       double targetPositionMm,
                                       double feedrateMmPerMinute,
                                       std::chrono::milliseconds timeout) {
    validateMove(targetPositionMm, feedrateMmPerMinute, timeout);
    sendCommand("G21");
    sendCommand("G90");
    sendCommand(std::string("G1 ") + axisLetter(axis) + formatNumber(targetPositionMm) +
                    " F" + formatNumber(feedrateMmPerMinute),
                timeout);
    waitForMotionCompletion(timeout);
    return position(timeout);
}

Position MarlinTransport::moveAbsolute(Position target,
                                       double feedrateMmPerMinute,
                                       std::chrono::milliseconds timeout) {
    validateMove(target.x, feedrateMmPerMinute, timeout);
    validateMove(target.y, feedrateMmPerMinute, timeout);
    validateMove(target.z, feedrateMmPerMinute, timeout);
    sendCommand("G21", timeout);
    sendCommand("G90", timeout);
    sendCommand("G1 X" + formatNumber(target.x) +
                    " Y" + formatNumber(target.y) +
                    " Z" + formatNumber(target.z) +
                    " F" + formatNumber(feedrateMmPerMinute),
                timeout);
    waitForMotionCompletion(timeout);
    return position(timeout);
}

Position MarlinTransport::moveArcXY(double centerOffsetXmm,
                                    double centerOffsetYmm,
                                    bool clockwise,
                                    double feedrateMmPerMinute,
                                    std::chrono::milliseconds timeout) {
    validateMove(centerOffsetXmm, feedrateMmPerMinute, timeout);
    validateMove(centerOffsetYmm, feedrateMmPerMinute, timeout);
    if (std::hypot(centerOffsetXmm, centerOffsetYmm) <= 0.0) {
        throw std::invalid_argument("Arc radius must be positive");
    }
    sendCommand("G21", timeout);
    sendCommand("G90", timeout);
    sendCommand(std::string(clockwise ? "G2" : "G3") +
                    " I" + formatNumber(centerOffsetXmm) +
                    " J" + formatNumber(centerOffsetYmm) +
                    " F" + formatNumber(feedrateMmPerMinute),
                timeout);
    waitForMotionCompletion(timeout);
    return position(timeout);
}

Position MarlinTransport::moveArcXZ(double centerOffsetXmm,
                                    double centerOffsetZmm,
                                    bool clockwise,
                                    double feedrateMmPerMinute,
                                    std::chrono::milliseconds timeout) {
    validateMove(centerOffsetXmm, feedrateMmPerMinute, timeout);
    validateMove(centerOffsetZmm, feedrateMmPerMinute, timeout);
    if (std::hypot(centerOffsetXmm, centerOffsetZmm) <= 0.0) {
        throw std::invalid_argument("Arc radius must be positive");
    }
    sendCommand("G21", timeout);
    sendCommand("G90", timeout);
    // XZ arcs require G18; restore the normal XY plane even if the arc fails.
    sendCommand("G18", timeout);
    try {
        sendCommand(std::string(clockwise ? "G2" : "G3") +
                        " I" + formatNumber(centerOffsetXmm) +
                        " K" + formatNumber(centerOffsetZmm) +
                        " F" + formatNumber(feedrateMmPerMinute),
                    timeout);
        waitForMotionCompletion(timeout);
    } catch (const MotionCompletionError&) {
        throw;
    } catch (...) {
        const std::exception_ptr arcError = std::current_exception();
        try {
            sendCommand("G17", timeout);
        } catch (const std::exception& restoreError) {
            try {
                std::rethrow_exception(arcError);
            } catch (const std::exception& originalError) {
                throw std::runtime_error(
                    "XZ arc failed (" + std::string(originalError.what()) +
                    ") and Marlin could not be restored to the XY plane (" +
                    restoreError.what() + ")");
            }
        }
        std::rethrow_exception(arcError);
    }
    sendCommand("G17", timeout);
    return position(timeout);
}

void MarlinTransport::waitForMotionCompletion(std::chrono::milliseconds timeout) {
    waitForMotionCompletionCommand(*this, timeout);
}

std::vector<std::string> MarlinTransport::sendCommand(
    const std::string& command,
    std::chrono::milliseconds timeout,
    const std::function<void(const std::string&)>& onResponseLine,
    const std::function<void(std::chrono::milliseconds)>& onWaiting) {
    if (!isConnected()) {
        throw std::runtime_error("Serial transport is not connected");
    }
    if (command.empty() || command.find_first_of("\r\n") != std::string::npos) {
        throw std::invalid_argument("Command must be a single non-empty line");
    }
    if (timeout.count() <= 0 ||
        timeout.count() > static_cast<long long>(std::numeric_limits<int>::max())) {
        throw std::invalid_argument("Serial command timeout is invalid");
    }

    if (tcflush(fileDescriptor_, TCIFLUSH) != 0) {
        const std::string error = std::strerror(errno);
        disconnect();
        throw std::runtime_error("Cannot clear serial input: " + error);
    }
    try {
        writeAll(fileDescriptor_, command + "\n");
    } catch (...) {
        disconnect();
        throw;
    }

    std::vector<std::string> response;
    std::string line;
    std::string firmwareError;
    std::string normalizedCommand = command;
    std::transform(normalizedCommand.begin(), normalizedCommand.end(), normalizedCommand.begin(),
                   [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
    const bool isHomingCommand = normalizedCommand == "g28" ||
                                normalizedCommand.rfind("g28 ", 0) == 0;
    const auto started = std::chrono::steady_clock::now();
    const auto deadline = started + timeout;
    auto nextProgress = started + std::chrono::seconds(5);
    char character = '\0';

    while (std::chrono::steady_clock::now() < deadline) {
        const auto now = std::chrono::steady_clock::now();
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - now).count();
        auto pollTimeout = remaining;
        if (onWaiting) {
            const auto untilProgress = std::chrono::duration_cast<std::chrono::milliseconds>(
                nextProgress - now).count();
            pollTimeout = std::min(pollTimeout, std::max(1L, untilProgress));
        }
        pollfd descriptor{fileDescriptor_, POLLIN, 0};
        const int pollResult = ::poll(&descriptor, 1, static_cast<int>(pollTimeout));
        if (pollResult < 0) {
            if (errno == EINTR) {
                continue;
            }
            const std::string error = std::strerror(errno);
            disconnect();
            throw std::runtime_error("Serial poll failed: " + error);
        }
        if (pollResult == 0) {
            const auto waitedUntil = std::chrono::steady_clock::now();
            if (onWaiting && waitedUntil >= nextProgress && waitedUntil < deadline) {
                onWaiting(std::chrono::duration_cast<std::chrono::milliseconds>(
                    waitedUntil - started));
                nextProgress = waitedUntil + std::chrono::seconds(5);
            }
            continue;
        }
        if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
            disconnect();
            throw std::runtime_error("Serial device disconnected or reported an I/O error");
        }

        const auto bytesRead = ::read(fileDescriptor_, &character, 1);
        if (bytesRead < 0) {
            if (errno == EINTR || errno == EAGAIN) {
                continue;
            }
            const std::string error = std::strerror(errno);
            disconnect();
            throw std::runtime_error("Serial read failed: " + error);
        }
        if (bytesRead == 0) {
            continue;
        }
        if (character != '\n') {
            line.push_back(character);
            continue;
        }

        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (line.empty()) {
            continue;
        }
        // Firmware can emit progress/status lines before the terminal OK or error response.
        response.push_back(line);
        if (onResponseLine) {
            onResponseLine(line);
        }
        std::string normalized = line;
        std::transform(normalized.begin(), normalized.end(), normalized.begin(),
                       [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
        if (normalized == "ok" || normalized.rfind("ok ", 0) == 0) {
            if (!firmwareError.empty()) {
                throw std::runtime_error("Firmware rejected command: " + firmwareError);
            }
            return response;
        }
        if (normalized.rfind("error:", 0) == 0 || normalized.rfind("!!", 0) == 0) {
            if (firmwareError.empty()) {
                firmwareError = line;
            }
        } else if (normalized.find("unknown command") != std::string::npos) {
            const bool optionalLevelingRestoreWarning =
                isHomingCommand &&
                normalized == "echo:unknown command: \"m420 s1\"";
            if (!optionalLevelingRestoreWarning && firmwareError.empty()) {
                firmwareError = line;
            }
        }
        line.clear();
    }

    if (!firmwareError.empty()) {
        throw std::runtime_error("Firmware rejected command: " + firmwareError);
    }
    throw std::runtime_error("Timed out waiting for firmware response to: " + command);
}

}
