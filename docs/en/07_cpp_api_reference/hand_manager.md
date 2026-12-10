[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/hand_manager.md)

# `hand/hand_manager.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`HandManager`](#handmanager) | class | Move-only type that creates and owns a hand's resources |

---

## `HandManager`

The manager itself does not connect to CAN. Connection and control go through the [`Hand`](hand.md#hand) that
[`create()`](#handmanagercreate) returns. When the manager goes away or you call [`destroy()`](#handmanagerdestroy),
every `Hand` that pointed at the destroyed `HandCore` becomes invalid, and the methods of an invalid `Hand` throw.

When the manager shuts down a hand that is `Running`, it confirms the actuators' stop and then disconnects. It sends nothing to a hand that is `Faulted`.

| Member | Description |
|---|---|
| [`HandManager()`](#handmanagerhandmanager) | Create an empty manager, or move from another one |
| [`~HandManager()`](#handmanagerhandmanager-1) | Shut down every hand it owns |
| [`operator=`](#handmanageroperator) | Move assignment |
| [`create()`](#handmanagercreate) | Create a hand |
| [`destroy()`](#handmanagerdestroy) | Shut down one hand |
| [`destroy_all()`](#handmanagerdestroy_all) | Shut down every hand it owns |

---

### `HandManager::HandManager()`

```cpp
HandManager();
HandManager(HandManager&& other) noexcept;
HandManager(const HandManager&) = delete;
```

The default constructor creates a manager with no hands. The move constructor takes over the ownership of the
hands that `other` held, and `other` remains as an empty manager. Copying is disabled.

---

### `HandManager::~HandManager()`

```cpp
~HandManager();
```

Shuts down every hand it owns and releases the resources.

When the program ends without destroying a hand, the SDK behaves as follows.

| How the program ends | What the SDK does |
|---|---|
| `exit()` with a hand not yet destroyed (for example, a static `HandManager`) | Closes the hand as destruction does: stop confirmation → disconnect |
| An uncaught exception (`std::terminate`), `quick_exit()` | Sends a stop to the hands in `Running` → waits up to 100 ms → ends |

---

### `HandManager::operator=`

```cpp
HandManager& operator=(HandManager&& other) noexcept;
HandManager& operator=(const HandManager&) = delete;
```

Shuts down every hand it holds and takes over the ownership from `other`. `other` remains as an empty manager.

**Returns**        ｜ A reference to itself

---

### `HandManager::create()`

```cpp
[[nodiscard]] Hand create(const HandConfig& config);
```

Creates one hand. Connect to CAN with [`connect()`](hand.md#handconnect) of the returned `Hand`.

**Parameters**     ｜ `config`: the settings of the hand to create<br>
**Returns**        ｜ A [`Hand`](hand.md#hand) pointing at the newly created `HandCore`<br>
**Throws**         ｜ E103 (the `hand_model` field holds a value outside `HandModel`)

---

### `HandManager::destroy()`

```cpp
void destroy(Hand& hand);
```

Shuts down the target that `hand` points at and releases its resources. Even if it cannot confirm the stop,
it releases them without throwing and leaves a critical log at the moment the confirmation fails. If the handle is
already invalid, it does nothing.

**Parameters**     ｜ `hand`: the handle of the target to shut down<br>
**Postconditions** ｜ Every [`Hand`](hand.md#hand) pointing at the same `HandCore` becomes invalid

---

### `HandManager::destroy_all()`

```cpp
void destroy_all();
```

Shuts down every hand it owns and releases the resources.

**Postconditions** ｜ The manager is empty and every existing handle is invalid
