# MarlinController

**English** | [日本語](README.ja.md)

[![CI](https://github.com/Yukinari-Shibusawa/MarlinController/actions/workflows/ci.yml/badge.svg)](https://github.com/Yukinari-Shibusawa/MarlinController/actions/workflows/ci.yml) [![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE) ![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C.svg)

## Demo

[![Demo: automatic water dispenser converted from a 3D printer](https://img.youtube.com/vi/6bAElQh5MVo/hqdefault.jpg)](https://www.youtube.com/watch?v=6bAElQh5MVo)

Prototype automatic water dispenser converted from a 3D printer, built with MachineCoordinator, ArduinoController, MarlinController and EasyMachineLanguage ([watch on YouTube](https://www.youtube.com/watch?v=6bAElQh5MVo)).

## Overview

A general-purpose motion controller library written in C++17, with an experimental CLI for talking to Marlin.
The public API is not tied to any particular application, and the communication layer can be replaced. The current
real-hardware implementation sends Marlin G-code over USB serial on Linux.

## Features

- `motion::MotionController`, which manages position and travel limits for single-axis XYZ moves, interpolated multi-axis moves and full XY/XZ circles
- `MotionTransport`, an abstract communication interface, and its Marlin implementation
- A public API that uses mm for position and distance, and mm/min for feed rate
- Tests that use mock communication and pseudo-terminals, and never move real hardware

## Requirements

- CMake 3.16 or later
- A C++17 compiler
- Linux (for Marlin communication over USB serial)

## Build and test

```sh
make build
make test
```

## Quick start

Specify the serial port explicitly when you start the CLI.

```sh
./build/MarlinController --port /dev/ttyUSB0
```

See the usage guide for library examples, how the position origin is handled, travel limits, and how to operate real
hardware safely. The library's `move`/`moveTo` functions move the real machine.

## Documentation

- [Usage guide (Japanese)](docs/USAGE.md): API, configuration, CLI, operating real hardware and safety notes
- [Development guide (Japanese)](docs/DEVELOPMENT.md): structure, tests, how to make changes, manual acceptance tests

## Related projects

These libraries can be used on their own or together:

| Repository | Role |
|---|---|
| [ArduinoController](https://github.com/Yukinari-Shibusawa/ArduinoController) | Arduino Uno GPIO output (digital, PWM, servo) over USB serial |
| **MarlinController** (this repo) | XYZ motion through Marlin firmware G-code |
| [BeltConveyorController](https://github.com/Yukinari-Shibusawa/BeltConveyorController) | Belt conveyor registration and motion sequences |
| [EasyMachineLanguage](https://github.com/Yukinari-Shibusawa/EasyMachineLanguage) | Small FOR/IF control language for machine programs |
| [MachineCoordinator](https://github.com/Yukinari-Shibusawa/MachineCoordinator) | Combines the libraries above into one machine |

## License and disclaimer

Released under the [MIT License](LICENSE). You are free to copy, modify, redistribute and use it commercially.

This software is provided "AS IS", without warranty of any kind, including any warranty of operation, safety or
fitness for a particular purpose. **You use it entirely at your own risk.**
The author is not liable for any damage arising from the use of, or inability to use, this software (including
equipment damage, injury, fire, data loss and damage to third parties).

Before running real hardware such as motors or pumps, check the range of motion, wiring, power supply and emergency
stop yourself. Start with slow, small movements in an environment where no person or property can be harmed.
