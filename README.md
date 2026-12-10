<div align="center">

<a href="https://www.aidinrobotics.co.kr/">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/assets/readme/aidin_robotics_logo_dark.png">
    <img width="640" src="docs/assets/readme/aidin_robotics_logo_light.png" alt="AIDIN ROBOTICS">
  </picture>
</a>

<h1>AIDIN Hand Gen2 SDK</h1>

The SDK for the AIDIN Hand Gen2, a robot hand with integrated tactile sensors. It provides C++ and Python (planned) APIs.

[![version](https://img.shields.io/badge/version-1.0.0-blue)](CHANGELOG.md) [![build + unit tests](https://img.shields.io/github/actions/workflow/status/aidinrobotics/aidin-hand2-sdk/ci.yml?branch=main&label=x86_64%20%C2%B7%20arm64%20%7C%20Ubuntu%2022.04%20%7C%2024.04)](https://github.com/aidinrobotics/aidin-hand2-sdk/actions/workflows/ci.yml) [![License](https://img.shields.io/github/license/aidinrobotics/aidin-hand2-sdk?label=License)](LICENSE)

[Build](#build-from-source) | [Documentation](#documentation) | [Changelog](CHANGELOG.md) | [Official Site](https://www.aidinrobotics.co.kr/) | English | [한국어](README.ko.md)

</div>

## Latest release

- [1.0.0](CHANGELOG.md#100---2026-12-11) (2026-12-11)
  - `HandDescription` gives the layout of a hand model, and every public array is a `std::vector` sized by it.
  - `connection_mode` and the safety policies are added, and a running hand stops when an actuator error does not clear or the program ends abruptly.
  - `HandLifecycle::Stopped`, `reconnect()` and `start_homing()` are removed, `clear_fault()` leaves `Faulted`, and the error numbers are renumbered.
- [0.9.1](CHANGELOG.md#091---2026-11-18) (2026-11-18)
  - The SDK no longer needs `libspdlog-dev`, and `libaidin_hand2.so` exports only the public API.
- [0.9.0](CHANGELOG.md#090---2026-11-18) (2026-11-18)
  - The hand model is chosen with the `HandConfig::hand_model` field, not at build time.
  - `Exception::code()` returns the error number, such as 401, which `what()` shows as `[E401]`.

All changes are in the [CHANGELOG](CHANGELOG.md).

## System Requirements

The configuration below is verified for building and running the SDK.

| Component | Requirement |
|---|---|
| Operating System | Ubuntu 22.04 / 24.04 |
| Compiler | GCC ≥ 11 |
| Build system | CMake ≥ 3.16 |
| CAN interface | USB to CAN FD adapter ([SocketCAN](https://docs.kernel.org/networking/can.html)), 1 Mbit/s nominal, 5 Mbit/s data phase |
| Python bindings (planned) | Python ≥ 3.10, numpy |
| ROS 2 wrapper (optional) | Humble |

The real-time permission (`sudo scripts/setup_realtime.sh`) is required on a computer that controls the robot hand, and a PREEMPT_RT kernel is recommended. Custom or RT-patched kernels (e.g. Jetson) may ship without the CAN driver. Enable it yourself.

See [Real-time setup](docs/en/03_real_time_kernel_setup.md) and [CAN FD setup](docs/en/04_can_fd_setup.md) for setup steps.

## Architecture

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/assets/readme/architecture_dark.svg">
  <img src="docs/assets/readme/architecture.svg" alt="Architecture">
</picture>

For the lifecycle and the command/state API, see the [C++ usage guide](docs/en/06_cpp_usage_guide.md).

## Hand Viewer

The joint names this documentation uses and each joint's rotation direction can be
checked by moving them in the viewer below. You can test the Kapandji motion.

<div align="center">

<a href="https://aidinrobotics.github.io/aidin-hand2-ros2/"><img src="docs/assets/readme/viewer_preview.webp" alt="AIDIN Hand Gen2 joint viewer"></a>

</div>

## Build from source

Install dependencies:

```bash
sudo apt update
sudo apt install -y build-essential cmake
```

Build:

```bash
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build cpp/build -j"$(nproc)"
```

Install:

```bash
sudo cmake --install cpp/build
sudo ldconfig
```

## Documentation

### Hardware

- [Specification](docs/en/01_specification.md): Key specifications, joint and actuator order, tactile sensor numbers
- [Hardware setup](docs/en/02_hardware_setup.md): Mounting and wiring

### Getting started

- [Real-time setup](docs/en/03_real_time_kernel_setup.md): real-time permission (required) and PREEMPT_RT kernel (recommended)
- [CAN FD setup](docs/en/04_can_fd_setup.md): driver check and CAN FD interface bring-up
- [Build and installation](docs/en/05_sdk_build_and_install.md): build, test, install, and verify with the example

### C++ guide

- [C++ usage guide](docs/en/06_cpp_usage_guide.md): creation, operation, homing, commands, observation
- [API reference](docs/en/07_cpp_api_reference.md): per-header symbols with field, unit, and contract
- [C++ logging](docs/en/08_cpp_logging.md): log sinks, callbacks, and reading a record

### Python guide (planned)

- [Python usage guide](docs/en/09_python_usage_guide.md): lifecycle, ownership, and command modes
- [Python API reference](docs/en/10_python_api_reference.md): type, unit, state, and diagnostics contracts
- [Python logging](docs/en/11_python_logging.md): log sinks, callbacks, and diagnostics

### Operations

- [Joint limits](docs/en/12_workspace_limits.md): the range commands are clamped to
- [Error messages](docs/en/13_error_messages.md): the cause and fix for each error code

## Related repositories

- [aidin-hand2-ros2](https://github.com/aidinrobotics/aidin-hand2-ros2): ROS 2 wrapper
- [aidin-hand2-gui](https://github.com/aidinrobotics/aidin-hand2-gui): GUI

## License

The AIDIN Hand Gen2 SDK is licensed under the [Apache License 2.0](LICENSE). [NOTICE](NOTICE) holds the attribution notice that the license requires a downstream distribution to carry.

The SDK also includes and links third-party software. [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) lists each component with its license and where its source can be obtained, and [licenses/](licenses) holds the full license texts. The CANable 2.0 Pro firmware in [firmware/canable2/](firmware/canable2) is listed there too.

`cpp/prebuilt/<arch>/libaidin_hand2_kinematics_type_<t>.a` is covered by the same Apache License 2.0 as the rest of the repository. It ships as a binary because the kinematics equations and the hand geometry constants are not published, and the license permits distribution in object form. The build absorbs the archive into `libaidin_hand2.so`, so it is not installed.
