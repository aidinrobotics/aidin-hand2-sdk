[← AIDIN Hand Gen2 SDK](../../README.md) | English | [한국어](../ko/05_sdk_build_and_install.md)

# Build and installation

Build, test, and install the SDK, then confirm it works with the example. Complete
[CAN FD setup](04_can_fd_setup.md) first. The real-time permission in
[Real-time setup](03_real_time_kernel_setup.md) is required on a computer that controls the robot hand, and
the build and the installation do not need it.

## Contents

&nbsp;&nbsp;[**1. Install dependencies**](#1-install-dependencies)<br>
&nbsp;&nbsp;[**2. Build**](#2-build)<br>
&nbsp;&nbsp;[**3. Install and link**](#3-install-and-link)<br>
&nbsp;&nbsp;[**4. Test program**](#4-test-program)<br>
&nbsp;&nbsp;[**5. Uninstall**](#5-uninstall)

## 1. Install dependencies

The SDK supports Ubuntu 22.04 / 24.04. The apt packages of both distributions meet the required
versions, so you do not need to pin versions.

```bash
sudo apt update
sudo apt install -y build-essential cmake
```

The minimum requirement is a C++17 compiler. spdlog and fmt are included in the repository and
build with the SDK, and only the kinematics implementation uses Eigen, which ships prebuilt, so you
do not need to install any of the three.

## 2. Build

Run all following commands from the SDK repo root.

```bash
cd aidin-hand2-sdk
```

> [!NOTE]
> The hand model (`Gen2` or `Gen2B`) is not specified at build time. One build includes the kinematics of
> both models, and the program specifies one through the `hand_model` field of the
> [`HandConfig`](07_cpp_api_reference/types_config.md#handconfig-struct) struct.

```bash
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build cpp/build -j"$(nproc)"
```

Optionally, run the code-logic tests.

```bash
ctest --test-dir cpp/build --output-on-failure
```

If the tests fail, don't proceed to install. Paste the output log and the environment info that the
command below prints into an [issue](https://github.com/aidinrobotics/aidin-hand2-sdk/issues) as-is.
No extra explanation is needed.

```bash
lsb_release -d; uname -srm; gcc --version | head -1; cmake --version | head -1
```

## 3. Install and link

What gets installed is the public headers, two shared libraries, and the CMake package config.

Follow **one** of the two below. `/usr/local` is the default; go to b) only when you cannot use
`sudo`.

**a) Install into `/usr/local` (recommended)**

`/usr/local` is both a default CMake search path and a path the loader keeps in its cache, so
your application's CMakeLists.txt does not have to name the SDK path.

```bash
sudo cmake --install cpp/build
sudo ldconfig
```

`ldconfig` registers the shared libraries in the loader cache. Skip it and the libraries are not
found at run time.

Your application's CMakeLists.txt is two lines. Always request the version: a different minor is
not compatible, and CMake skips the version check when none is requested.

```cmake
find_package(aidin_hand2 0.9 REQUIRED)
target_link_libraries(your_app PRIVATE aidin_hand2::aidin_hand2)
```

**b) Install into a user prefix**

Use method b) only when `sudo` is unavailable. `ldconfig` is not needed, but your application's
CMakeLists.txt has to name two paths instead.

```bash
cmake --install cpp/build --prefix "$HOME/.local"
```

Tell your application's CMakeLists.txt where the prefix is.

```cmake
list(APPEND CMAKE_PREFIX_PATH "$ENV{HOME}/.local")
find_package(aidin_hand2 0.9 REQUIRED)
target_link_libraries(your_app PRIVATE aidin_hand2::aidin_hand2)
```

If you install your application itself, CMake strips the RUNPATH at install time, so set
`INSTALL_RPATH` as well. Without it the installed application does not find the SDK.

```cmake
set_target_properties(your_app PROPERTIES INSTALL_RPATH "$ENV{HOME}/.local/lib")
```

> [!WARNING]
> Do **not** use a) and b) together. If you later move to `/usr/local`, remove the SDK from the
> earlier prefix first. With the SDK in two prefixes, which one `find_package` picks is not
> determined, and libraries from two different releases can end up in one process.
>
> ```bash
> rm -rf "$HOME/.local/lib/libaidin_hand2"* "$HOME/.local/lib/cmake/aidin_hand2" \
>        "$HOME/.local/include/aidin_hand2"
> ```
>
> Check which SDK version a prefix holds with the following command.
>
> ```bash
> grep -m1 'set(PACKAGE_VERSION "' <prefix>/lib/cmake/aidin_hand2/aidin_hand2ConfigVersion.cmake
> ```

## 4. Test program

Building in section 2 produces the example executable `cpp/build/basic_control`. It confirms
operation in this order: connect → homing → move each joint one by one from index 0 to 50° and
back (abduction excluded) → stop.

First, use `candump` to check which hand is connected to which interface. With the robot hand
powered on, state frames come in. Their IDs are **`0x2xx` for the left hand (for example `0x221`) and
`0x1xx` for the right hand (for example `0x121`)**.

```bash
candump -n 20 can0        # the interface to check. the first digit of the incoming IDs tells the hand
#   0x2xx observed → left,  0x1xx observed → right
```

Pass the side and interface you confirmed as arguments to `basic_control`.

```bash
./cpp/build/basic_control left can0      # [left|right] [interface]: the values confirmed above
```

A normal run produces the following output.

```text
<!-- TODO: replace with the actual normal log from running basic_control on real hardware -->
```

## 5. Uninstall

The build tree's `install_manifest.txt` lists what was installed. When the build tree is still
around, removing what that file names is the most accurate way.

```bash
xargs -a cpp/build/install_manifest.txt sudo rm -f
sudo rm -rf /usr/local/include/aidin_hand2 /usr/local/lib/cmake/aidin_hand2
sudo ldconfig
```

The manifest lists files only and leaves the directories behind, so those two go separately.
`ldconfig` then removes the deleted libraries from the loader cache.

Without the build tree, remove the paths directly. `<prefix>` is the prefix you installed into,
or `/usr/local` if you named none.

```bash
sudo rm -rf <prefix>/include/aidin_hand2 \
            <prefix>/lib/cmake/aidin_hand2 \
            <prefix>/lib/libaidin_hand2.so*
sudo ldconfig
```

If you are upgrading from 0.5.2 or older, the kinematics library that those releases installed is
still there. 0.6.0 and later do not install it, so remove it as well.

```bash
sudo rm -f <prefix>/lib/libaidin_hand2_kinematics.so*
sudo ldconfig
```

Either way, confirm with the following commands that no SDK file is left.

```bash
ldconfig -p | grep aidin_hand2        # should print nothing
ls <prefix>/lib/cmake/aidin_hand2     # should say No such file or directory
```

Repeat this for every prefix you have installed into. Clearing one and leaving another keeps the
remaining prefix on the search path, so libraries from two different releases can still end up in
one process.
