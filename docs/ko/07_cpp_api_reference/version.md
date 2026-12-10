[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/version.md) | 한국어

# `version.hpp`

| 심볼 | 타입 | 설명 |
|---|---|---|
| `kVersionMajor` | `inline constexpr int` | 빌드한 SDK 버전의 major 번호 |
| `kVersionMinor` | `inline constexpr int` | 빌드한 SDK 버전의 minor 번호 |
| `kVersionPatch` | `inline constexpr int` | 빌드한 SDK 버전의 patch 번호 |
| `kVersionString` | `inline constexpr const char*` | 빌드한 SDK 버전의 문자열. major, minor, patch를 `.`으로 이은 형태 |

연결 방법은 [빌드와 설치](../05_sdk_build_and_install.md#3-설치와-링크), 전체 흐름을
보여 주는 예제는 [`20_exit_on_failure.cpp`](../../../cpp/examples/20_exit_on_failure.cpp)에 있습니다.
