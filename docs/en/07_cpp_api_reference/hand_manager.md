[← C++ API Reference](../07_cpp_api_reference.md) | English | [한국어](../../ko/07_cpp_api_reference/hand_manager.md)

# `hand/hand_manager.hpp`

| Symbol | Kind | Description |
|---|---|---|
| [`HandManager`](#handmanager-class) | class | A factory that creates and destroys `HandCore` objects |

---

## `HandManager` class

A `HandManager` object does not connect to CAN. You connect and control through the
[`Hand`](hand.md#hand-class) object that the [`create()`](#handmanagercreate) function returns. When the
`HandManager` object is destroyed or you call the [`destroy()`](#handmanagerdestroy) or
[`destroy_all()`](#handmanagerdestroy_all) function, the `HandCore` object is destroyed, and every `Hand` object
that pointed at the destroyed `HandCore` object becomes invalid. On an invalid `Hand` object, the `get_*()`
functions other than the state transition functions and the `get_description()` function throw the E207
exception, and the `set_*()` functions and the `reset_tactile_bias()` function return `false`. The
`get_description()` function returns the same value as before the destruction.

When the SDK destroys a `HandCore` object, the order is stop confirmation → closing the connection → destruction
in the `Running` state, and closing the connection → destruction in the `Connected` and `Faulted` states.

| Member | Description |
|---|---|
| [`HandManager()`](#handmanagerhandmanager) | Creates an empty `HandManager` object<br>Moves from another `HandManager` object |
| [`~HandManager()`](#handmanagerhandmanager-1) | Destroys every `HandCore` object it owns |
| [`operator=`](#handmanageroperator) | Move assignment |
| [`create()`](#handmanagercreate) | Creates a `HandCore` object and returns a `Hand` object |
| [`destroy()`](#handmanagerdestroy) | Destroys one `HandCore` object |
| [`destroy_all()`](#handmanagerdestroy_all) | Destroys every `HandCore` object it owns |

---

### `HandManager::HandManager()`

```cpp
HandManager();
HandManager(HandManager&& other) noexcept;
HandManager(const HandManager&) = delete;
```

The default constructor creates a `HandManager` object that owns no `HandCore` object. The move constructor takes over the
ownership of the `HandCore` objects that the `other` argument owned, and the `other` argument becomes an empty
`HandManager` object. You cannot copy a `HandManager` object.

---

### `HandManager::~HandManager()`

```cpp
~HandManager();
```

Destroys every `HandCore` object it owns.

When the program ends without destroying the `HandCore` objects, the SDK behaves as follows.

| How the program ends | What the SDK does |
|---|---|
| `exit()` with `HandCore` objects not yet destroyed (for example, a static `HandManager` object) | The same order as destruction: stop confirmation → disconnect |
| An uncaught exception (`std::terminate`), `quick_exit()` | Sends a stop to the robot hands in the `Running` state → waits up to 100 ms → ends |

---

### `HandManager::operator=`

```cpp
HandManager& operator=(HandManager&& other) noexcept;
HandManager& operator=(const HandManager&) = delete;
```

Destroys every `HandCore` object it owns and takes over the ownership of the `HandCore` objects that the `other`
argument owns. The `other` argument becomes an empty `HandManager` object.

**Returns**        ｜ A reference to itself

---

### `HandManager::create()`

```cpp
[[nodiscard]] Hand create(const HandConfig& config);
```

Creates one `HandCore` object and returns a `Hand` object that points at the created `HandCore` object. The
[`connect()`](hand.md#handconnect) function makes the communication connection.

**Parameters**     ｜ `config`: the [`HandConfig`](types_config.md#handconfig-struct) struct that configures the behavior of the `Hand` class<br>
**Returns**        ｜ A [`Hand`](hand.md#hand-class) object that points at the created `HandCore` object<br>
**Throws**         ｜ E103 (the `hand_model` field value is a value that `HandModel` does not have)

---

### `HandManager::destroy()`

```cpp
void destroy(Hand& hand);
```

Destroys the `HandCore` object that the `hand` argument points at. Even when the SDK cannot confirm the stop, it destroys
the object without throwing an exception and writes a critical log at the moment the stop confirmation fails. When the
`hand` argument is already an invalid `Hand` object, the function returns immediately.

**Parameters**     ｜ `hand`: the [`Hand`](hand.md#hand-class) object that points at the `HandCore` object to destroy<br>
**Postconditions** ｜ Every `Hand` object that pointed at the same `HandCore` object is invalid

---

### `HandManager::destroy_all()`

```cpp
void destroy_all();
```

Destroys every `HandCore` object it owns.

**Postconditions** ｜ The `HandManager` object owns no `HandCore` object, and every `Hand` object that the `HandManager` object returned is invalid
