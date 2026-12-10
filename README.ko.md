<div align="center">

<a href="https://www.aidinrobotics.co.kr/">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/assets/readme/aidin_robotics_logo_dark.png">
    <img width="640" src="docs/assets/readme/aidin_robotics_logo_light.png" alt="AIDIN ROBOTICS">
  </picture>
</a>

<h1>AIDIN Hand Gen2 SDK</h1>

촉각 센서가 통합된 로봇 핸드 AIDIN Hand Gen2용 SDK입니다. C++와 Python API를 제공합니다.

[![version](https://img.shields.io/badge/version-0.9.1-blue)](CHANGELOG.md) [![build + unit tests](https://img.shields.io/github/actions/workflow/status/aidinrobotics/aidin-hand2-sdk/ci.yml?branch=main&label=x86_64%20%C2%B7%20arm64%20%7C%20Ubuntu%2022.04%20%7C%2024.04)](https://github.com/aidinrobotics/aidin-hand2-sdk/actions/workflows/ci.yml) [![License](https://img.shields.io/github/license/aidinrobotics/aidin-hand2-sdk?label=License)](LICENSE)

[빌드](#소스에서-빌드) | [문서](#문서) | [변경 이력](CHANGELOG.md) | [공식 사이트](https://www.aidinrobotics.co.kr/) | [English](README.md) | 한국어

</div>

## 최신 릴리스

[0.9.1](CHANGELOG.md#091---2026-11-18) (2026-11-18). 전체 변경은 [CHANGELOG](CHANGELOG.md)에 있습니다.

## 시스템 요구 사항

아래는 SDK 빌드·실행이 검증된 구성입니다.

| 구성 요소 | 요구 사항 |
|---|---|
| Operating System | Ubuntu 22.04 / 24.04 |
| Compiler | GCC ≥ 11 |
| Build system | CMake ≥ 3.16 |
| CAN interface | USB to CAN FD adapter ([SocketCAN](https://docs.kernel.org/networking/can.html)), nominal 1 Mbit/s, data phase 5 Mbit/s |
| Python bindings (예정) | Python ≥ 3.10, numpy |
| ROS 2 wrapper (선택) | Humble |

로봇 핸드를 제어하는 컴퓨터에는 실시간 권한 설정(`sudo scripts/setup_realtime.sh`)이 필수이고, PREEMPT_RT kernel은 권장합니다. 커스텀·RT 패치 kernel(예: Jetson)은 CAN driver가 빠져 있을 수 있어 직접 설정해야 합니다.

셋업 절차는 [실시간 설정](docs/ko/03_real_time_kernel_setup.md)과 [CAN FD 설정](docs/ko/04_can_fd_setup.md)을 참고하십시오.

## 아키텍처

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/assets/readme/architecture_dark.svg">
  <img src="docs/assets/readme/architecture.svg" alt="아키텍처">
</picture>

lifecycle과 명령·상태 API는 [C++ 사용 가이드](docs/ko/06_cpp_usage_guide.md)를 참고하십시오.


문서에서 사용하는 joint 이름과 회전 방향은 아래 뷰어에서 직접 움직여 확인할 수 있습니다.

<div align="center">

<a href="https://aidinrobotics.github.io/aidin-hand2-ros2/"><img src="docs/assets/readme/viewer_preview.webp" alt="AIDIN Hand Gen2 joint viewer"></a>

</div>

## 테스트

빌드·unit test(하드웨어 비의존). GitHub Actions가 `main`으로의 push와 pull request마다 GitHub 제공 Ubuntu 22.04·24.04 runner에서 x86_64와 arm64 양쪽으로 실행하고, unit test를 ThreadSanitizer로 한 번 더 실행합니다. 위 배지가 최근 결과를 나타냅니다.

| 플랫폼 | build + unit tests |
|---|---|
| x86_64 · Ubuntu 22.04 | ✅ |
| x86_64 · Ubuntu 24.04 | ✅ |
| arm64 · Ubuntu 22.04 | ✅ |
| arm64 · Ubuntu 24.04 | ✅ |

표가 담는 것은 빌드와 unit test뿐입니다. CAN FD, PREEMPT_RT, 500 Hz 제어·통신 루프는 kernel에 의존하므로
실제 로봇 핸드에서 검증합니다.

## 소스에서 빌드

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

## 문서

### 하드웨어

- [사양](docs/ko/01_specification.md): 주요 사양, joint·actuator 순서, tactile 센서 번호
- [하드웨어 셋업](docs/ko/02_hardware_setup.md): 마운트와 배선

### 시작하기

- [실시간 설정](docs/ko/03_real_time_kernel_setup.md): 실시간 권한 설정(필수)과 PREEMPT_RT kernel(권장)
- [CAN FD 설정](docs/ko/04_can_fd_setup.md): driver 확인과 CAN FD interface bring-up
- [빌드와 설치](docs/ko/05_sdk_build_and_install.md): 빌드·테스트·설치와 예제

### C++ 가이드

- [C++ 사용 가이드](docs/ko/06_cpp_usage_guide.md): 생성, 운전, homing, 명령, 관측
- [API 레퍼런스](docs/ko/07_cpp_api_reference.md): 헤더별 심볼과 필드·단위·계약
- [C++ 로깅](docs/ko/08_cpp_logging.md): log sink, callback, record 해석

### Python 가이드

- Python 사용 가이드: lifecycle, 소유권, command mode (예정)
- Python API 레퍼런스: type·unit·state·diagnostics 계약 (예정)
- Python 로깅: log sink, callback, diagnostics (예정)

### 참고

- [Joint 동작 범위](docs/ko/12_workspace_limits.md): 명령이 clamp 되는 범위
- [오류 메시지](docs/ko/13_error_messages.md): 오류 번호별 원인과 조치

## 관련 저장소

- [aidin-hand2-ros2](https://github.com/aidinrobotics/aidin-hand2-ros2): ROS 2 wrapper
- [aidin-hand2-gui](https://github.com/aidinrobotics/aidin-hand2-gui): GUI

## 라이선스

AIDIN Hand Gen2 SDK는 [Apache License 2.0](LICENSE)으로 배포됩니다. 라이선스가 하위 배포자에게 유지하도록 요구하는 고지 사항은 [NOTICE](NOTICE) 파일에 있습니다.

SDK는 서드파티 소프트웨어를 포함하고 링크합니다. 구성 요소별 라이선스와 소스 입수 경로는 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)에 정리했고, 라이선스 전문은 [licenses/](licenses) 디렉터리에 두었습니다. [firmware/canable2/](firmware/canable2)의 CANable 2.0 Pro 펌웨어도 같은 문서에 있습니다.

`cpp/prebuilt/<arch>/libaidin_hand2_kinematics_type_<t>.a` 파일에도 repo의 나머지와 동일하게 Apache License 2.0이 적용됩니다. kinematics 방정식과 핸드 기하 상수를 공개하지 않기 때문에 바이너리로 배포하며, Apache License 2.0은 object 형태의 배포를 허용합니다. 빌드가 이 아카이브를 `libaidin_hand2.so`에 흡수하므로 따로 설치되지 않습니다.
