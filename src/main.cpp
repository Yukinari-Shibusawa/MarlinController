#include "MarlinTransport.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <optional>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
struct Position {
    double x;
    double y;
    double z;
};

struct EndstopReport {
    std::array<bool, 3> axesReported{false, false, false};
    std::vector<std::string> lines;
};

struct CliConfig {
    std::array<double, 3> limits{220.0, 320.0, 320.0};
    double defaultFeedrateMmPerMinute{1000.0};
};

double parseNumber(const std::string& value);

std::string lower(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
    return value;
}

void printHelp(const char* executable) {
    std::cout << "Usage: " << executable
              << " --port DEVICE [--baud RATE] [--config FILE]\n"
              << "Example: " << executable
              << " --port /dev/ttyUSB0 --baud 115200 --config marlincontroller.toml\n";
}

std::map<std::string, std::string> parseOptions(int argc, char* argv[]) {
    std::map<std::string, std::string> options;
    for (int index = 1; index < argc; ++index) {
        const std::string option = argv[index];
        if (option == "--help" || option == "-h") {
            printHelp(argv[0]);
            std::exit(0);
        }
        if ((option != "--port" && option != "--baud" && option != "--config") ||
            index + 1 >= argc) {
            throw std::invalid_argument("Unknown option or missing value: " + option);
        }
        options[option] = argv[++index];
    }
    if (options.find("--port") == options.end()) {
        throw std::invalid_argument("--port is required");
    }
    return options;
}

std::string trim(const std::string& value) {
    const auto first = value.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return {};
    }
    const auto last = value.find_last_not_of(" \t\r\n");
    return value.substr(first, last - first + 1);
}

CliConfig loadConfig(const std::string& path) {
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("Cannot open config file: " + path);
    }

    CliConfig config;
    std::map<std::string, bool> seenKeys;
    std::map<std::string, bool> seenSections;
    const std::map<std::string, std::size_t> limitKeys{
        {"limits.x_mm", 0}, {"limits.y_mm", 1}, {"limits.z_mm", 2}};
    std::string section;
    std::string line;
    std::size_t lineNumber = 0;
    while (std::getline(file, line)) {
        ++lineNumber;
        const auto comment = line.find('#');
        if (comment != std::string::npos) {
            line.erase(comment);
        }
        line = trim(line);
        if (line.empty()) {
            continue;
        }
        if (line.front() == '[' && line.back() == ']') {
            section = trim(line.substr(1, line.size() - 2));
            if (section != "limits" && section != "motion") {
                throw std::runtime_error("Unknown config section at " + path + ":" +
                                         std::to_string(lineNumber) + ": " + section);
            }
            if (seenSections[section]) {
                throw std::runtime_error("Duplicate config section at " + path + ":" +
                                         std::to_string(lineNumber) + ": " + section);
            }
            seenSections[section] = true;
            continue;
        }
        if (section.empty()) {
            throw std::runtime_error("Config key is outside a section at " + path + ":" +
                                     std::to_string(lineNumber));
        }
        const auto separator = line.find('=');
        if (separator == std::string::npos) {
            throw std::runtime_error("Invalid config entry at " + path + ":" +
                                     std::to_string(lineNumber) + " (expected TOML key = value)");
        }
        const std::string key = trim(line.substr(0, separator));
        const std::string value = trim(line.substr(separator + 1));
        if (key.empty() || value.empty()) {
            throw std::runtime_error("Empty config key or value at " + path + ":" +
                                     std::to_string(lineNumber));
        }
        const std::string qualifiedKey = section + "." + key;
        if (seenKeys[qualifiedKey]) {
            throw std::runtime_error("Duplicate config key at " + path + ":" +
                                     std::to_string(lineNumber) + ": " + qualifiedKey);
        }
        seenKeys[qualifiedKey] = true;
        const double number = parseNumber(value);
        const auto limit = limitKeys.find(qualifiedKey);
        if (limit != limitKeys.end()) {
            if (number <= 0.0) {
                throw std::runtime_error("Config limits must be positive at " + path + ":" +
                                         std::to_string(lineNumber));
            }
            config.limits[limit->second] = number;
        } else if (qualifiedKey == "motion.default_feedrate_mm_min") {
            if (number <= 0.0) {
                throw std::runtime_error("Default feedrate must be positive at " + path + ":" +
                                         std::to_string(lineNumber));
            }
            config.defaultFeedrateMmPerMinute = number;
        } else {
            throw std::runtime_error("Unknown config key at " + path + ":" +
                                     std::to_string(lineNumber) + ": " + qualifiedKey);
        }
    }
    if (file.bad()) {
        throw std::runtime_error("Error reading config file: " + path);
    }
    return config;
}

Position parsePosition(const std::vector<std::string>& lines) {
    static const std::regex coordinates(
        R"(X:\s*(-?[0-9]+(?:\.[0-9]+)?)\s+Y:\s*(-?[0-9]+(?:\.[0-9]+)?)\s+Z:\s*(-?[0-9]+(?:\.[0-9]+)?))",
        std::regex::icase);
    for (const auto& line : lines) {
        std::smatch match;
        if (std::regex_search(line, match, coordinates)) {
            return {std::stod(match[1]), std::stod(match[2]), std::stod(match[3])};
        }
    }
    throw std::runtime_error("Could not parse XYZ position from M114 response");
}

double parseNumber(const std::string& value) {
    std::size_t parsed = 0;
    const double number = std::stod(value, &parsed);
    if (parsed != value.size() || !std::isfinite(number)) {
        throw std::invalid_argument("Invalid numeric value: " + value);
    }
    return number;
}

EndstopReport parseEndstops(const std::vector<std::string>& lines) {
    static const std::regex endstop(R"(([xyz])_(min|max)\s*:\s*(open|triggered))",
                                   std::regex::icase);
    EndstopReport report;
    report.lines = lines;
    for (const auto& line : lines) {
        for (std::sregex_iterator iterator(line.begin(), line.end(), endstop), end;
             iterator != end; ++iterator) {
            const char axis = static_cast<char>(std::toupper((*iterator)[1].str()[0]));
            report.axesReported[static_cast<std::size_t>(axis - 'X')] = true;
        }
    }
    return report;
}

void printLines(const std::vector<std::string>& lines) {
    for (const auto& line : lines) {
        if (lower(line) != "ok") {
            std::cout << "  " << line << '\n';
        }
    }
}

bool confirm(const std::string& prompt) {
    std::cout << prompt << " [y/N]: " << std::flush;
    std::string answer;
    std::getline(std::cin, answer);
    return lower(answer) == "y" || lower(answer) == "yes";
}

void printPosition(const Position& position) {
    std::cout << "Firmware-reported position (mm): X=" << position.x
              << " Y=" << position.y << " Z=" << position.z << '\n';
}

void setManualOrigin(motion::MarlinTransport& controller, bool& positionKnown, Position& position) {
    if (!confirm("各軸を手動で機械原点に合わせましたか？")) {
        std::cout << "原点設定を中止しました。\n";
        return;
    }
    positionKnown = false;
    controller.sendCommand("G92 X0 Y0 Z0");
    position = parsePosition(controller.sendCommand("M114"));
    positionKnown = true;
    std::cout << "手動原点を座標 (0, 0, 0) として設定しました。\n";
    printPosition(position);
}

void maybeHome(motion::MarlinTransport& controller, bool& positionKnown, Position& position) {
    const auto report = parseEndstops(controller.sendCommand("M119"));
    printLines(report.lines);
    const bool allAxesReported = std::all_of(report.axesReported.begin(), report.axesReported.end(),
                                             [](bool reported) { return reported; });
    if (!allAxesReported) {
        std::cout << "XYZ 全軸のエンドストップ入力が Marlin から報告されませんでした。"
                     "G28 は実行せず、必要なら手動で原点設定してください。\n";
        return;
    }
    std::cout << "Marlin は XYZ のエンドストップ入力を報告していますが、"
                 "物理スイッチが接続されているかは自動判定できません。\n";
    if (!confirm("スイッチの実装と安全な移動経路を確認済みの場合、G28 で XYZ を原点復帰しますか？")) {
        std::cout << "自動原点復帰を行いません。必要なら各軸を手動で原点に合わせてください。\n";
        return;
    }
    positionKnown = false;
    std::cout << "G28 を送信しました。ホーム動作の応答を待っています...\n" << std::flush;
    controller.sendCommand(
        "G28", std::chrono::milliseconds(120000),
        [](const std::string& line) {
            if (lower(line) != "ok") {
                std::cout << "  " << line << '\n' << std::flush;
            }
        },
        [](std::chrono::milliseconds elapsed) {
            std::cout << "  Marlinの完了応答待ち: " << elapsed.count() / 1000
                      << "秒\n" << std::flush;
        });
    position = parsePosition(controller.sendCommand("M114"));
    positionKnown = true;
    std::cout << "原点復帰が完了しました。\n";
    printPosition(position);
}

void showPosition(motion::MarlinTransport& controller, bool positionKnown, Position& position) {
    position = parsePosition(controller.sendCommand("M114"));
    printPosition(position);
    std::cout << "注: Marlin の位置はステップ指令からの推定値で、実際のモーター位置ではありません。\n";
    if (!positionKnown) {
        std::cout << "原点が未確定のため、位置を表示しましたが移動許可には使用しません。\n";
    }
}

void setTravelLimits(std::array<double, 3>& limits, std::istringstream& input) {
    std::array<double, 3> newLimits;
    std::string extra;
    if (!(input >> newLimits[0] >> newLimits[1] >> newLimits[2]) || (input >> extra) ||
        !std::isfinite(newLimits[0]) || !std::isfinite(newLimits[1]) ||
        !std::isfinite(newLimits[2]) || newLimits[0] <= 0 || newLimits[1] <= 0 ||
        newLimits[2] <= 0) {
        std::cout << "形式: limits <X_mm> <Y_mm> <Z_mm> (例: limits 220 320 320、すべて正の値)\n";
        return;
    }
    // Apply the new limits only after the complete input has passed validation.
    limits = newLimits;
    std::cout << "アプリ内移動上限を設定しました: X=" << limits[0]
              << " Y=" << limits[1] << " Z=" << limits[2] << " mm\n";
}

void moveTo(motion::MarlinTransport& controller,
            bool& positionKnown,
            Position& position,
            const std::array<double, 3>& limits,
            double defaultFeedrateMmPerMinute,
            std::istringstream& input) {
    if (!positionKnown) {
        std::cout << "位置が確定していません。先に home または origin を実行してください。\n";
        return;
    }
    std::array<std::optional<double>, 3> targets;
    double feedrate = defaultFeedrateMmPerMinute;
    bool feedrateSpecified = false;
    std::string token;
    while (input >> token) {
        const auto separator = token.find('=');
        if (separator == std::string::npos) {
            throw std::invalid_argument("移動引数は X=10 の形式で指定してください");
        }
        const auto key = lower(token.substr(0, separator));
        if (key != "x" && key != "y" && key != "z" && key != "f") {
            throw std::invalid_argument("不明な移動軸または引数: " + key);
        }
        const double value = parseNumber(token.substr(separator + 1));
        if (key == "x" || key == "y" || key == "z") {
            const auto axis = static_cast<std::size_t>(key[0] - 'x');
            if (value < 0 || value > limits[axis]) {
                throw std::invalid_argument("移動先が設定したソフトリミット範囲外です");
            }
            if (targets[axis]) {
                throw std::invalid_argument("同じ軸を複数回指定できません");
            }
            targets[axis] = value;
        } else if (key == "f") {
            if (value <= 0) {
                throw std::invalid_argument("速度 F は正の mm/min で指定してください");
            }
            if (feedrateSpecified) {
                throw std::invalid_argument("速度 F は一度だけ指定してください");
            }
            feedrate = value;
            feedrateSpecified = true;
        }
    }
    if (std::none_of(targets.begin(), targets.end(),
                     [](const auto& target) { return target.has_value(); })) {
        throw std::invalid_argument("形式: move X=10 Y=20 Z=5 [F=600] (軸は一つ以上)");
    }
    std::string command = "G1";
    const std::array<char, 3> axes{'X', 'Y', 'Z'};
    for (std::size_t axis = 0; axis < targets.size(); ++axis) {
        if (targets[axis]) {
            command += " ";
            command += axes[axis];
            command += std::to_string(*targets[axis]);
        }
    }
    command += " F" + std::to_string(feedrate);
    controller.sendCommand("G21");
    controller.sendCommand("G90");
    positionKnown = false;
    printLines(controller.sendCommand(command, std::chrono::milliseconds(120000)));
    controller.waitForMotionCompletion(std::chrono::milliseconds(120000));
    position = parsePosition(controller.sendCommand("M114"));
    positionKnown = true;
    printPosition(position);
}

void sendRawGcode(motion::MarlinTransport& controller,
                  bool& positionKnown,
                  const std::string& command) {
    const std::string gcode = trim(command);
    if (gcode.empty()) {
        std::cout << "G-codeを入力してください (例: M119 または G1 X5 F120)\n";
        return;
    }
    if (!confirm("生G-codeを送信します。アプリの移動制限を迂回する可能性があります。送信しますか？")) {
        std::cout << "G-code送信を中止しました。\n";
        return;
    }

    positionKnown = false;
    printLines(controller.sendCommand(gcode));
    std::cout << "生G-codeを送信しました。位置・原点状態は不明として扱います。"
                 "通常のmoveを再開する前に home または origin で位置を確定してください。\n";
}

void runInteractive(motion::MarlinTransport& controller,
                    bool& positionKnown,
                    Position& position,
                    const CliConfig& config) {
    auto limits = config.limits;
    std::cout << "\nコマンド: status, position, home, origin, limits <X_mm> <Y_mm> <Z_mm>, "
                 "move X=... Y=... Z=... [F=...], G/M-codeを直接入力, quit\n"
              << "移動上限: X=" << limits[0] << " Y=" << limits[1]
              << " Z=" << limits[2] << " mm\n"
              << "move の速度初期値: F=" << config.defaultFeedrateMmPerMinute << " mm/min\n";
    static const std::regex rawGcodeCommand(R"([gmt][0-9]+)", std::regex::icase);
    std::string line;
    while (std::cout << "> " && std::getline(std::cin, line)) {
        std::istringstream input(line);
        std::string command;
        input >> command;
        command = lower(command);
        try {
            if (command.empty()) {
                continue;
            } else if (std::regex_match(command, rawGcodeCommand)) {
                sendRawGcode(controller, positionKnown, line);
            } else if (command == "quit" || command == "exit") {
                break;
            } else if (command == "status") {
                printLines(controller.sendCommand("M115"));
                printLines(controller.sendCommand("M119"));
            } else if (command == "position") {
                showPosition(controller, positionKnown, position);
            } else if (command == "home") {
                maybeHome(controller, positionKnown, position);
            } else if (command == "origin") {
                setManualOrigin(controller, positionKnown, position);
            } else if (command == "limits") {
                setTravelLimits(limits, input);
            } else if (command == "move") {
                moveTo(controller, positionKnown, position, limits,
                       config.defaultFeedrateMmPerMinute, input);
            } else {
                std::cout << "不明なコマンドです。\n";
            }
        } catch (const std::exception& error) {
            std::cerr << "エラー: " << error.what() << '\n';
        }
    }
}
}

int main(int argc, char* argv[]) {
    try {
        const auto options = parseOptions(argc, argv);
        const CliConfig config = options.count("--config")
                                     ? loadConfig(options.at("--config"))
                                     : CliConfig{};
        int baudRate = 115200;
        if (options.count("--baud")) {
            std::size_t parsed = 0;
            baudRate = std::stoi(options.at("--baud"), &parsed);
            if (parsed != options.at("--baud").size()) {
                throw std::invalid_argument("Invalid baud rate: " + options.at("--baud"));
            }
        }
        motion::MarlinTransport controller(options.at("--port"), baudRate);
        controller.connect();

        std::cout << "Marlin の応答を確認しています...\n";
        const auto firmware = controller.sendCommand("M115");
        std::cout << "Marlin に接続しました。ファームウェア情報:\n";
        printLines(firmware);
        controller.sendCommand("G21");
        controller.sendCommand("G90");

        std::cout << "エンドストップ状態:\n";
        bool positionKnown = false;
        Position position{0, 0, 0};
        maybeHome(controller, positionKnown, position);
        runInteractive(controller, positionKnown, position, config);
    } catch (const std::exception& error) {
        std::cerr << "エラー: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
