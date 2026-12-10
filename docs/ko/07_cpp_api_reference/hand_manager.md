[← C++ API Reference](../07_cpp_api_reference.md) | [English](../../en/07_cpp_api_reference/hand_manager.md) | 한국어

# `hand/hand_manager.hpp`

| 심볼 | 종류 | 설명 |
|---|---|---|
| [`HandManager`](#handmanager-클래스) | 클래스 | hand 자원을 만들고 소유하는 move-only 타입 |

---

## `HandManager` 클래스

manager 자신은 CAN에 연결하지 않습니다. 연결과 제어는 [`create()`](#handmanagercreate) 함수가 반환한 [`Hand`](hand.md#hand-클래스) 클래스로
합니다. manager가 소멸하거나 [`destroy()`](#handmanagerdestroy) 함수를 호출하면 파기된 `HandCore` 객체를 가리키던 `Hand` 객체가 전부
무효가 됩니다. 무효가 된 `Hand` 객체에서는 상태 전이 함수와 `get_description()`을 제외한 `get_*()` 함수가 E207 예외를
던지고, `set_*()`·`reset_tactile_bias()` 함수가 `false`를 반환합니다. `get_description()` 함수는 파기 전과 같은 값을
반환합니다.

hand를 종료할 때 `Running` 상태인 hand는 stop을 확인한 뒤 연결을 끊습니다. `Faulted`인
hand에는 아무것도 송신하지 않습니다.

| 멤버 | 설명 |
|---|---|
| [`HandManager()`](#handmanagerhandmanager) | 빈 manager를 만들거나 다른 manager에서 이동 |
| [`~HandManager()`](#handmanagerhandmanager-1) | 소유한 hand를 모두 종료 |
| [`operator=`](#handmanageroperator) | 이동 대입 |
| [`create()`](#handmanagercreate) | hand를 만듦 |
| [`destroy()`](#handmanagerdestroy) | hand 하나를 종료 |
| [`destroy_all()`](#handmanagerdestroy_all) | 소유한 hand를 전부 종료 |

---

### `HandManager::HandManager()`

```cpp
HandManager();
HandManager(HandManager&& other) noexcept;
HandManager(const HandManager&) = delete;
```

기본 생성자는 hand가 없는 manager를 만듭니다. 이동 생성자는 `other`가 갖고 있던 hand의
소유권을 가져오고, `other`는 빈 manager로 남습니다. 복사는 막혀 있습니다.

---

### `HandManager::~HandManager()`

```cpp
~HandManager();
```

소유한 hand를 모두 종료하고 자원을 반납합니다.

hand를 파기하지 않고 프로그램이 끝나면 SDK는 다음과 같이 동작합니다.

| 프로그램이 끝나는 방식 | SDK의 동작 |
|---|---|
| 파기되지 않은 hand가 남은 채 `exit()`(예: static `HandManager`) | 파기와 같은 순서로 정리: stop 확인 → 연결 해제 |
| 잡지 않은 예외(`std::terminate`), `quick_exit()` | `Running`인 hand에 stop 전송 → 최대 100 ms 대기 → 종료 |

---

### `HandManager::operator=`

```cpp
HandManager& operator=(HandManager&& other) noexcept;
HandManager& operator=(const HandManager&) = delete;
```

갖고 있던 hand를 모두 종료하고 `other`의 소유권을 받습니다. `other`는 빈 manager로 남습니다.

**Returns**        ｜ 자기 자신에 대한 참조

---

### `HandManager::create()`

```cpp
[[nodiscard]] Hand create(const HandConfig& config);
```

hand 하나를 만듭니다. CAN 연결은 반환된 `Hand` 클래스의 [`connect()`](hand.md#handconnect) 함수로 합니다.

**Parameters**     ｜ `config`: 만들 hand의 설정<br>
**Returns**        ｜ 새로 만든 `HandCore`를 가리키는 [`Hand`](hand.md#hand-클래스)<br>
**Throws**         ｜ E103(`hand_model` 필드가 `HandModel`에 없는 값)

---

### `HandManager::destroy()`

```cpp
void destroy(Hand& hand);
```

`hand`가 가리키는 대상을 종료하고 자원을 반납합니다. stop을 확인하지 못해도 예외 없이
반납하고, 확인에 실패한 시점에 SDK가 critical log를 남깁니다. 이미 무효가 된 핸들이면 즉시 반환합니다.

**Parameters**     ｜ `hand`: 종료할 대상의 핸들<br>
**Postconditions** ｜ 같은 `HandCore`를 가리키던 [`Hand`](hand.md#hand-클래스) 클래스가 모두 무효가 됨

---

### `HandManager::destroy_all()`

```cpp
void destroy_all();
```

소유한 hand를 전부 종료하고 자원을 반납합니다.

**Postconditions** ｜ manager가 비고, 기존 핸들이 모두 무효가 됨
