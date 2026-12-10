[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/version.md) | 한국어

# `version.hpp`

| 심볼 | 타입 | 설명 |
|---|---|---|
| `kVersionMajor` | `inline constexpr int` | 빌드한 SDK 버전의 major 번호 |
| `kVersionMinor` | `inline constexpr int` | 빌드한 SDK 버전의 minor 번호 |
| `kVersionPatch` | `inline constexpr int` | 빌드한 SDK 버전의 patch 번호 |
| `kVersionString` | `inline constexpr const char*` | 빌드한 SDK 버전의 문자열<br>major, minor, patch 번호를 `.`으로 연결한 형태 |

SDK를 애플리케이션에 링크하는 방법은 [5.3 설치와 링크](../05_sdk_build_and_install.md#3-설치와-링크)에 있습니다.
