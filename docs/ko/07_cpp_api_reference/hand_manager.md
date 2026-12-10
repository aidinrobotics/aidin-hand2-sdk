[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/hand_manager.md) | 한국어

# `hand/hand_manager.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`HandManager`](#handmanager-클래스) | 클래스 | `HandCore` 객체를 생성하고 파기하는 factory |

---

## `HandManager` 클래스

`HandManager` 객체는 CAN에 연결하지 않습니다. 연결과 제어는 [`create()`](#handmanagercreate) 함수가 반환한
[`Hand`](hand.md#hand-클래스) 객체로 수행합니다. `HandManager` 객체가 소멸하거나 [`destroy()`](#handmanagerdestroy)·
[`destroy_all()`](#handmanagerdestroy_all) 함수를 호출하면 `HandCore` 객체가 파기되고, 파기된 `HandCore` 객체를 가리키던 `Hand` 객체는 모두 무효가 됩니다. 무효가 된
`Hand` 객체에서는 상태 전이 함수와 `get_description()` 함수를 제외한 `get_*()` 함수가 E207 예외를 던지고,
`set_*()`·`reset_tactile_bias()` 함수가 `false`를 반환합니다. `get_description()` 함수는 파기 전과 같은 값을 반환합니다.

`HandCore` 객체를 파기할 때 `Running` 상태에서는 stop 확인 → 통신 연결 끊음 → 파기 순서이고, `Connected`·`Faulted` 상태에서는
통신 연결 끊음 → 파기 순서입니다.

| 멤버 | 설명 |
|---|---|
| [`HandManager()`](#handmanagerhandmanager) | 빈 `HandManager` 객체 생성<br>다른 `HandManager` 객체에서 이동 |
| [`~HandManager()`](#handmanagerhandmanager-1) | 소유한 `HandCore` 객체를 모두 파기 |
| [`operator=`](#handmanageroperator) | 이동 대입 |
| [`create()`](#handmanagercreate) | `HandCore` 객체를 생성하고 `Hand` 객체 반환 |
| [`destroy()`](#handmanagerdestroy) | `HandCore` 객체 하나를 파기 |
| [`destroy_all()`](#handmanagerdestroy_all) | 소유한 `HandCore` 객체를 모두 파기 |

---

### `HandManager::HandManager()`

```cpp
HandManager();
HandManager(HandManager&& other) noexcept;
HandManager(const HandManager&) = delete;
```

기본 생성자는 `HandCore` 객체를 소유하지 않은 `HandManager` 객체를 생성합니다. 이동 생성자는 `other` 인자가 소유한
`HandCore` 객체의 소유권을 가져오고, `other` 인자는 빈 `HandManager` 객체가 됩니다. `HandManager` 객체는 복사할 수 없습니다.

---

### `HandManager::~HandManager()`

```cpp
~HandManager();
```

소유한 `HandCore` 객체를 모두 파기합니다.

`HandCore` 객체를 파기하지 않고 프로그램이 끝나면 SDK는 다음과 같이 동작합니다.

| 프로그램이 끝나는 방식 | SDK의 동작 |
|---|---|
| 파기하지 않은 `HandCore` 객체가 남은 채 `exit()`로 종료(예: static `HandManager` 객체) | 파기와 같은 순서: stop 확인 → 연결 해제 |
| 잡지 않은 예외(`std::terminate`), `quick_exit()` | `Running` 상태인 로봇 핸드에 stop 송신 → 최대 100 ms 대기 → 종료 |

---

### `HandManager::operator=`

```cpp
HandManager& operator=(HandManager&& other) noexcept;
HandManager& operator=(const HandManager&) = delete;
```

소유한 `HandCore` 객체를 모두 파기하고 `other` 인자가 소유한 `HandCore` 객체의 소유권을 가져옵니다. `other` 인자는 빈
`HandManager` 객체가 됩니다.

**Returns**        ｜ 자기 자신에 대한 참조

---

### `HandManager::create()`

```cpp
[[nodiscard]] Hand create(const HandConfig& config);
```

`HandCore` 객체 하나를 생성하고, 생성한 `HandCore` 객체를 가리키는 `Hand` 객체를 반환합니다. 통신 연결은
[`connect()`](hand.md#handconnect) 함수가 수행합니다.

**Parameters**     ｜ `config`: `Hand` 클래스의 동작을 설정하는 [`HandConfig`](types_config.md#handconfig-구조체) 구조체<br>
**Returns**        ｜ 생성한 `HandCore` 객체를 가리키는 [`Hand`](hand.md#hand-클래스) 객체<br>
**Throws**         ｜ E103(`hand_model` 필드 값이 `HandModel`에 없는 값인 경우)

---

### `HandManager::destroy()`

```cpp
void destroy(Hand& hand);
```

`hand` 인자가 가리키는 `HandCore` 객체를 파기합니다. stop을 확인하지 못해도 예외 없이 파기하고, SDK가 stop 확인에 실패한
시점에 critical log를 남깁니다. `hand` 인자가 이미 무효가 된 `Hand` 객체이면 즉시 반환합니다.

**Parameters**     ｜ `hand`: 파기할 `HandCore` 객체를 가리키는 [`Hand`](hand.md#hand-클래스) 객체<br>
**Postconditions** ｜ 같은 `HandCore` 객체를 가리키던 모든 `Hand` 객체가 무효인 상태

---

### `HandManager::destroy_all()`

```cpp
void destroy_all();
```

소유한 `HandCore` 객체를 모두 파기합니다.

**Postconditions** ｜ `HandManager` 객체가 소유한 `HandCore` 객체가 없고, `HandManager` 객체가 반환한 모든 `Hand` 객체가 무효인 상태
