[← AIDIN Hand Gen2 SDK](../../README.ko.md) | [English](../en/05_sdk_build_and_install.md) | 한국어

# 빌드와 설치

SDK를 빌드·테스트·설치하고 예제로 동작을 확인합니다. 먼저 [CAN FD 설정](04_can_fd_setup.md)을
마치십시오. [실시간 설정](03_real_time_kernel_setup.md)의 실시간 권한 설정은 로봇 핸드를 제어하는 컴퓨터에
필수이며, 빌드와 설치에는 필요하지 않습니다.

## 목차

&nbsp;&nbsp;[**1. 의존성 설치**](#1-의존성-설치)<br>
&nbsp;&nbsp;[**2. 빌드**](#2-빌드)<br>
&nbsp;&nbsp;[**3. 설치와 링크**](#3-설치와-링크)<br>
&nbsp;&nbsp;[**4. 테스트 프로그램**](#4-테스트-프로그램)<br>
&nbsp;&nbsp;[**5. 제거**](#5-제거)

## 1. 의존성 설치

Ubuntu 22.04 / 24.04를 지원합니다. 두 배포판의 apt 패키지가 요구 버전을 충족하므로
버전을 따로 지정할 필요는 없습니다.

```bash
sudo apt update
sudo apt install -y build-essential cmake
```

최소 요구는 C++17 컴파일러입니다. spdlog와 fmt는 저장소에 들어 있어 SDK와 함께 빌드되고,
Eigen은 kinematics 구현에만 쓰이며 그 부분이 미리 빌드되어 배포되므로 셋 모두 따로 설치하지
않아도 됩니다.

## 2. 빌드

이후 명령어는 모두 SDK repo 루트에서 실행합니다.

```bash
cd aidin-hand2-sdk
```

> [!NOTE]
> hand model(`Gen2`·`Gen2B`)은 빌드할 때 지정하지 않습니다. 한 빌드가 두 모델의 kinematics를 모두
> 포함하고, 프로그램이 [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-구조체)의 `hand_model` 필드로
> 지정합니다.

```bash
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build cpp/build -j"$(nproc)"
```

선택적으로 코드 로직 테스트를 실행할 수 있습니다.

```bash
ctest --test-dir cpp/build --output-on-failure
```

테스트가 실패하면 install로 넘어가지 마십시오. 출력 로그와 아래 명령어가 출력하는 환경 정보를
[issue](https://github.com/aidinrobotics/aidin-hand2-sdk/issues)에 그대로 붙이십시오. 별도
설명은 없어도 됩니다.

```bash
lsb_release -d; uname -srm; gcc --version | head -1; cmake --version | head -1
```

## 3. 설치와 링크

설치되는 것은 공개 header, shared library 두 개, CMake package config입니다.

두 방법 중 **하나만** 따르십시오. `/usr/local`이 기본이고, `sudo`를 쓸 수 없을 때만 b)로
가십시오.

**a) `/usr/local`에 설치 (권장)**

`/usr/local`은 CMake의 기본 탐색 경로이면서 loader가 캐시에 등록하는 경로이므로, 애플리케이션의
CMakeLists.txt에 SDK 경로를 지정하지 않아도 됩니다.

```bash
sudo cmake --install cpp/build
sudo ldconfig
```

`ldconfig`는 shared library를 loader 캐시에 등록합니다. 빠뜨리면 실행 시점에 라이브러리를 찾지
못합니다.

애플리케이션의 CMakeLists.txt는 두 줄입니다. 버전을 반드시 지정하십시오. SDK는 minor가 다르면
호환되지 않는데, 지정하지 않으면 CMake가 버전 검사를 건너뜁니다.

```cmake
find_package(aidin_hand2 0.9 REQUIRED)
target_link_libraries(your_app PRIVATE aidin_hand2::aidin_hand2)
```

**b) 사용자 prefix에 설치**

b) 방법은 `sudo`를 쓸 수 없을 때만 사용합니다. `ldconfig`는 필요하지 않지만, 대신 애플리케이션의
CMakeLists.txt에 경로 두 가지를 지정해야 합니다.

```bash
cmake --install cpp/build --prefix "$HOME/.local"
```

애플리케이션의 CMakeLists.txt에 prefix를 알려 줍니다.

```cmake
list(APPEND CMAKE_PREFIX_PATH "$ENV{HOME}/.local")
find_package(aidin_hand2 0.9 REQUIRED)
target_link_libraries(your_app PRIVATE aidin_hand2::aidin_hand2)
```

애플리케이션을 install한다면 그 시점에 CMake가 RUNPATH를 제거하므로 `INSTALL_RPATH`를 지정해야
합니다. 지정하지 않으면 설치된 애플리케이션이 SDK를 찾지 못합니다.

```cmake
set_target_properties(your_app PROPERTIES INSTALL_RPATH "$ENV{HOME}/.local/lib")
```

> [!WARNING]
> a)와 b)를 **함께 쓰지 마십시오.** 나중에 `/usr/local`로 옮긴다면 이전 prefix의 SDK를 먼저
> 지우십시오. 두 곳에 남아 있으면 `find_package`가 어느 쪽을 찾을지 정해지지 않고, 서로 다른
> 릴리스의 라이브러리가 한 프로세스에 올라갈 수 있습니다.
>
> ```bash
> rm -rf "$HOME/.local/lib/libaidin_hand2"* "$HOME/.local/lib/cmake/aidin_hand2" \
>        "$HOME/.local/include/aidin_hand2"
> ```
>
> prefix에 설치된 SDK 버전은 다음 명령어로 확인합니다.
>
> ```bash
> grep -m1 'set(PACKAGE_VERSION "' <prefix>/lib/cmake/aidin_hand2/aidin_hand2ConfigVersion.cmake
> ```

## 4. 테스트 프로그램

2절에서 빌드하면 예제 실행 파일 `cpp/build/basic_control`이 생깁니다. 연결 → 호밍 →
관절을 0번부터 순서대로 하나씩 50° 움직였다 복귀(외전 제외) → 정지 순으로 동작을
확인합니다.

먼저 어느 interface에 어느 손이 연결되어 있는지 `candump`로 확인합니다. 로봇 핸드 전원이 켜져 있으면
state 프레임이 들어오며, 프레임 ID는 **왼손이 `0x2xx`(예: `0x221`), 오른손이 `0x1xx`(예: `0x121`)**입니다.

```bash
candump -n 20 can0        # 확인할 interface. 올라오는 ID의 첫 자리로 손 판별
#   0x2xx 관측 → 왼손,  0x1xx 관측 → 오른손
```

확인한 side와 interface를 `basic_control`의 인자로 전달합니다.

```bash
./cpp/build/basic_control left can0      # [left|right] [interface]: 위에서 확인한 값
```

정상 실행 시 출력은 다음과 같습니다.

```text
<!-- TODO: 실물 hand 로 basic_control 을 실행한 실제 정상 로그로 교체 -->
```

## 5. 제거

install한 파일 목록은 build tree의 `install_manifest.txt`에 있습니다. build tree가 남아 있다면 그
목록으로 지우는 것이 가장 정확합니다.

```bash
xargs -a cpp/build/install_manifest.txt sudo rm -f
sudo rm -rf /usr/local/include/aidin_hand2 /usr/local/lib/cmake/aidin_hand2
sudo ldconfig
```

manifest에는 파일만 기록되고 디렉터리는 기록되지 않으므로 두 디렉터리를 따로 지웁니다. `ldconfig`는 지운
라이브러리를 loader 캐시에서 제거합니다.

build tree가 없다면 경로로 지웁니다. `<prefix>`는 install할 때 지정한 prefix이고, 지정하지 않았다면
`/usr/local`입니다.

```bash
sudo rm -rf <prefix>/include/aidin_hand2 \
            <prefix>/lib/cmake/aidin_hand2 \
            <prefix>/lib/libaidin_hand2.so*
sudo ldconfig
```

SDK 0.5.2 이하에서 업그레이드했다면 0.5.2 이하가 설치한 kinematics 라이브러리가 남아 있습니다.
0.6.0부터는 SDK가 kinematics 라이브러리를 설치하지 않으므로 함께 지웁니다.

```bash
sudo rm -f <prefix>/lib/libaidin_hand2_kinematics.so*
sudo ldconfig
```

어느 방법으로 지웠든 다음 명령어로 SDK 파일이 남아 있지 않은지 확인합니다.

```bash
ldconfig -p | grep aidin_hand2        # 아무것도 출력되지 않아야 합니다
ls <prefix>/lib/cmake/aidin_hand2     # No such file or directory 여야 합니다
```

SDK를 여러 prefix에 설치한 적이 있다면 prefix마다 반복하십시오. 한 곳만 지우면 남은 prefix의 SDK가
계속 탐색 대상이 되어, 서로 다른 릴리스의 라이브러리가 한 프로세스에 적재될 수 있습니다.
