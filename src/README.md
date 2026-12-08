# Public API and integration contract

The supported consumer include is:

```cpp
#include <ModbusRTUSlave.h>
```

`ModbusRTUSlave.h` declares the public class and `ModbusRTUSlave.cpp` provides
the implementation. The journal under `src/detail/` is an implementation
detail rather than a separate public include.

## Required service loop

Receive parsing and transmit completion are cooperative. Call both methods
frequently. `poll()` may parse a request, mutate a table, and start a reply.
`tx_pump()` waits for the calculated drain deadline, flushes the UART, applies
target compensation where configured, and returns driver enable low.

```cpp
#include <Arduino.h>
#include <ModbusRTUSlave.h>

bool coils[16] = {};
bool discreteInputs[16] = {};
uint16_t holdingRegisters[32] = {};
uint16_t inputRegisters[32] = {};
ModbusRTUSlave slave(Serial1, 2);

void setup() {
  slave.configureCoils(coils, 16);
  slave.configureDiscreteInputs(discreteInputs, 16);
  slave.configureHoldingRegisters(holdingRegisters, 32);
  slave.configureInputRegisters(inputRegisters, 32);
  slave.begin(7, 115200UL, SERIAL_8N1);
}

void loop() {
  slave.poll();
  slave.tx_pump();
}
```

`begin()` accepts IDs 1 through 247, calculates T1.5/T3.5, starts the selected
UART, initializes DE low, and discards bytes already buffered. `HardwareSerial`
is supported. `Serial_` is also supported when the Arduino core defines
`HAVE_CDCSERIAL`. `SoftwareSerial` is not supported.

## Wire behavior

The implementation handles FC 1, 2, 3, 4, 5, 6, 15, and 16. Unit-zero reads
are ignored. Unit-zero writes mutate the configured table without a reply.

FC `0x45` is a targeted-broadcast extension. It wraps FC 5, 6, 15, or 16 with
a target unit. Only that unit mutates, and no unit replies. A unicast FC
`0x45` receives an illegal-function exception.

Frames complete after at least the calculated T3.5 idle interval. The
deadline calculations are safe across the wrapping Arduino microsecond clock.
If more traffic is already queued, CRC-valid standard requests, peer responses,
exceptions, and FC `0x45` requests are peeled one at a time so a delayed
cooperative poll does not merge and discard multiple frames.

Call `setAdditionalFrameCandidateFn()` once during setup to support deterministic
custom function shapes in the same buffered recovery path. A single callback
may recognize multiple function/length combinations. It is not consulted for
ordinary T3.5-framed traffic.

## Optional compile-time features

The default build adds no platform mutex, journal, or diagnostics state.
Guarded declarations in
[`ModbusRTUSlave.h`](ModbusRTUSlave.h) provide these optional features:

- one caller-provided mutex per Modbus table;
- `workState()` and `hasWorkPending()` for cooperative schedulers;
- request, response, timing, and transmit diagnostics;
- optional receive purging after transmit; and
- durable admitted-write snapshots for a store-and-forward worker.

Define the needed flags for both the application and the library source:

| Flag | Effect |
| --- | --- |
| `MBUS_RTU_SLAVE_USE_MUTEX` | Enables caller-provided table mutexes. |
| `MBUS_RTU_SLAVE_MUTEX_HEADER` | Selects the header that defines `PlatformMutex`, `SafePlatformMutex`, and `LockGuard`. Defaults to `"platform/PlatformMutex.h"`. |
| `MBUS_RTU_SLAVE_WORK_ACCESSORS` | Adds `workState()` and `hasWorkPending()`. |
| `MBUS_RTU_SLAVE_DIAGNOSTICS` | Adds protocol and timing counters. |
| `MBUS_RTU_SLAVE_EVENT_CALLBACKS` | Adds an allocation-free callback for parser, protocol, admission, and journal-overflow events. |
| `MBUS_RTU_SLAVE_PURGE_RX_AFTER_TX` | Discards received bytes after a reply drains. |
| `MBUS_RTU_SLAVE_BRIDGE_MODE` | Adds the fixed-capacity ingress API. |
| `MBUS_RTU_SLAVE_BRIDGE_TX_DIAGNOSTICS=1` | Adds aggregate bridge reply timing counters. |

Bridge mode defaults to 64 coil values per snapshot, 32 holding registers per
snapshot, and 50 journal slots. Override these before including the header
with `MBUS_RTU_SLAVE_BRIDGE_MAX_COILS`,
`MBUS_RTU_SLAVE_BRIDGE_MAX_HOLDING_REGISTERS`, and
`MBUS_RTU_SLAVE_BRIDGE_QUEUE_SIZE`.

Build flags that change declarations, object layout, or behavior must be
defined consistently for the application and the library source.

For example, an application with its own portable lock adapter can enable
mutex support without occupying the default header path:

```ini
build_flags =
    -DMBUS_RTU_SLAVE_USE_MUTEX
    -DMBUS_RTU_SLAVE_MUTEX_HEADER=\"platform/PlatformLock.h\"
```

## Bridge callbacks and ordering

An advanced integration can provide static callbacks for write admission,
local-range classification, and applied-write notification:

```cpp
bool admit(uint16_t start, uint16_t count, bool isCoil,
           bool fireAndForget, uint16_t& context);
bool isLocal(uint16_t start, uint16_t count, bool isCoil);
void writeApplied(uint16_t start, uint16_t count, bool isCoil, bool isLocal);

ModbusRTUSlave::setBridgeAdmissionFn(&admit);
ModbusRTUSlave::setBridgeLocalRangeFn(&isLocal);
ModbusRTUSlave::setBridgeWriteAppliedFn(&writeApplied);
```

Without an admission callback, non-local writes are admitted with context
zero. No coil or register address has built-in application meaning. A local
range bypasses the ingress journal. The applied-write callback, when set, runs
after every successful local or journalled table mutation and before a unicast
reply is queued. Its `isLocal` argument is the result of the range callback, so
an observer can retain a cheap forwarded-write path. This lets an integration
observe control registers without embedding their addresses in the protocol
library.

With `MBUS_RTU_SLAVE_EVENT_CALLBACKS`, an integration can also retain error
accounting outside the protocol library:

```cpp
void onModbusEvent(uint16_t code, uint16_t units) {
  // Record, publish, or aggregate the event without logging in the hot path.
}

ModbusRTUSlave::setEventFn(&onModbusEvent);
```

For an admitted non-local write, the order is:

1. reserve journal capacity;
2. mutate the table under its configured lock;
3. publish an immutable snapshot; and
4. queue the Modbus reply when the request expects one.

`bridgePeekNext()` preserves acceptance order across coil and holding-register
rings and returns the selected `BridgeIngressTable`. Retire the item with
`bridgeCommit()` only after the destination has accepted it, using that table
and the exact source token returned by the peek. If the destination is full,
leave the source item uncommitted:

```cpp
ModbusRTUSlave::BridgeIngressEntry entry;
auto table = ModbusRTUSlave::BridgeIngressTable::Coils;

if (slave.bridgePeekNext(entry, table)) {
  if (destination.tryPush(entry, table)) {
    // A stale or cross-table token is rejected rather than retiring new work.
    slave.bridgeCommit(table, entry.sourceToken);
  }
}
```

Use `bridgePeek(table, entry)` when an application intentionally services one
accepted-write ring at a time. Rejected admission and journal saturation are
not accepted writes; inspect and retire those diagnostic records separately
with `bridgePeekDrop()` and `bridgeCommitDrop()`.

`ModbusRTUSlave::BridgeIngressEntry` exposes `start`, `count`, caller-defined
`context`, monotonic `sourceToken`, `units`, `attributes`, `snapshotCount`, and
the immutable coil or holding-register snapshot.
`kBridgeIngressFlagFireForget` marks a no-response targeted broadcast;
`kBridgeIngressFlagResponseRequired` marks a request whose caller expects a
response. Rejected admission and full-journal records are available through
the drop API with a `BridgeDropReason` in the low bits of `attributes`. Drop
records never imply that the write was acknowledged or that an application
owes a later completion signal.

## Ingress journal

`detail/ModbusRTUIngressJournal.h` is allocation-free and C++11-compatible. It
stores reservations, immutable value chunks, and overflow records in fixed
compile-time capacity. Consumers should access it through
`ModbusRTUSlave` so journal storage remains an internal detail.

## Buffered parser recovery

If multiple complete RTU frames are buffered before one `poll()`, Arduino
`Stream` does not preserve their physical T3.5 gaps. The parser therefore uses
deterministic function lengths plus CRC to peel one prefix per call and leaves
the following bytes queued. Foreign requests, peer responses, and exceptions
are ignored after framing; broadcasts remain actionable without a reply.

A buffered local unicast is dropped before mutation or transmission because a
conforming RTU master does not pipeline reply-bearing requests and RTU provides
no transaction ID for safely matching a late response. Its trailing frame is
preserved. A final local request still waits for the existing T3.5 boundary and
then follows the normal dispatcher and response path.

Unknown-length traffic and noise are not searched for an embedded CRC. An
overflow enters a bounded discard state until an idle boundary is observed,
after which clean traffic can be parsed normally. Physical UART arrival timing
and hardware overruns remain outside what the `Stream` API can recover.

## Framed leaf transport

A single-port leaf can define `MBUS_RTU_SLAVE_LEAF_PROFILE_HEADER` to a
quoted application header. It supplies the following foreground interface in
namespace `ModbusRTUSlaveLeaf`:

```cpp
enum class Event : uint8_t { Idle, Start, Byte, Corrupt, End, Superseded };
void begin(uint8_t unitId);
Event next(bool inFrame, uint8_t& value);
void coilsApplied(uint16_t first, uint16_t count);
```

`begin()` initializes the receiver after UART setup. `Start` carries the
validated first byte of a new frame and `Byte` carries its continuation.
Return `End` when wire silence completes the open frame. Return `Superseded`
when a later transaction has already started, including one addressed to a
different slave. Leave any queued next start available for the next poll.
A superseded unicast has lost its reply window and is discarded before
dispatch. A complete superseded broadcast still undergoes CRC and length
validation and takes effect silently. Return `Idle` when more data or gap
time is needed. An ordered
`Corrupt` event abandons just the affected frame. Its remainder must stay
suppressed until the next physical frame boundary.

`coilsApplied()` runs once after a successful local coil write, including
ordinary and targeted broadcasts. The callback can inspect the complete
applied range. Keep it bounded so the foreground can send the response
promptly. The bridge and purge-after-TX modes have separate receive ownership.
