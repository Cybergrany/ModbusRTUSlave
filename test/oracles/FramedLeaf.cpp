#include "ModbusRTUSlave.h"
#include "FramedLeafTestProfile.h"
#include <cassert>
#include <deque>
#include <initializer_list>
#include <vector>

// The standalone target uses the public HardwareSerial test stub. The source
// under test receives events from the same boundary as the real leaf driver.
static_assert(MBUS_RTU_SLAVE_LEAF_PROFILE_API_VERSION == 2,
              "This fixture exercises the version 2 framed leaf profile");

namespace {
using ModbusRTUSlaveLeaf::Event;

class Bus : public HardwareSerial {
 public:
  void begin(unsigned long) override {}
  void begin(unsigned long, uint32_t) override {}
  int available() override { return 0; }
  int read() override { return -1; }
  size_t write(const uint8_t*, size_t len) override { ++replies; return len; }
  void flush() override {}
  unsigned replies = 0;
};

struct Input { Event event; uint8_t value; };
std::deque<Input> incoming;
uint8_t unitId;
bool coils[3]{};
std::vector<uint16_t> snapshots;

void request(std::initializer_list<uint8_t> pdu) {
  uint16_t crc = 0xffff;
  Event event = Event::Start;
  for (uint8_t byte : pdu) {
    incoming.push_back({event, byte});
    event = Event::Byte;
    crc ^= byte;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = crc & 1 ? (crc >> 1) ^ 0xa001 : crc >> 1;
    }
  }
  incoming.push_back({Event::Byte, static_cast<uint8_t>(crc)});
  incoming.push_back({Event::Byte, static_cast<uint8_t>(crc >> 8)});
}
}

namespace ModbusRTUSlaveLeaf {
void begin(uint8_t unit) { unitId = unit; incoming.clear(); }

Event next(bool inFrame, uint8_t& value) {
  if (incoming.empty()) return inFrame ? Event::End : Event::Idle;
  const auto item = incoming.front();
  if (inFrame && item.event == Event::Start) return Event::Superseded;
  incoming.pop_front();
  value = item.value;
  return item.event;
}

void coilsApplied(uint16_t first, uint16_t count) {
  // The write must already be visible when the application captures its cue.
  snapshots.push_back(first*100 + count*10 + coils[first]);
}
}

int main() {
  Bus bus;
  ModbusRTUSlave slave(bus);
  slave.configureCoils(coils, 3);
  slave.begin(17, 250000);
  assert(unitId == 17);

  request({17,5,0,1,0xff,0});
  slave.poll();
  assert((snapshots == std::vector<uint16_t>{111}) && bus.replies == 1);

  // The next transaction has started while foreground polling was delayed.
  // Leave the stale write unapplied and consume the new transaction in order.
  request({17,5,0,2,0xff,0});
  incoming.push_back({Event::Start,17});
  incoming.push_back({Event::Byte,5});
  incoming.push_back({Event::Corrupt,0});
  incoming.push_back({Event::Byte,0}); // remainder of damaged frame
  request({0,69,17,15,0,0,0,2,1,1});
  slave.poll();
  assert((snapshots == std::vector<uint16_t>{111}) && !coils[2] && bus.replies == 1);
  slave.poll();
  assert((snapshots == std::vector<uint16_t>{111,21}) && bus.replies == 1);
  assert(coils[0] && !coils[1]);

  request({0,5,0,0,0,0});       // normal broadcast clears and reports full applied range
  request({0,69,18,5,0,1,0xff,0}); // other target stays silent
  request({17,15,0,1,0,2,1,3});
  slave.poll();
  slave.poll();
  slave.poll();
  assert((snapshots == std::vector<uint16_t>{111,21,10,121}));
  assert(bus.replies == 2 && !coils[0] && coils[1] && coils[2]);

  // The transport can discard a foreign frame before it reaches the queue.
  // Its observed start still ends the old local reply window.
  request({17,1,0,0,0,1});
  incoming.push_back({Event::Superseded,0});
  slave.poll();
  assert(bus.replies == 2);
  request({17,5,0,2,0,0});
  incoming.push_back({Event::Superseded,0});
  slave.poll();
  assert(snapshots.size() == 4 && coils[2] && bus.replies == 2);

  // The stale read and the fresh write both have valid CRCs. Only the current
  // request may transmit or commit, even if both are addressed to this unit.
  request({17,1,0,0,0,1});
  request({17,5,0,2,0,0});
  slave.poll();
  assert(snapshots.size() == 4 && coils[2] && bus.replies == 2);
  slave.poll();
  assert(snapshots.size() == 5 && !coils[2] && bus.replies == 3);

  // A complete broadcast before a filtered foreign request is still valid.
  request({0,5,0,2,0xff,0});
  incoming.push_back({Event::Superseded,0});
  slave.poll();
  assert(snapshots.size() == 6 && coils[2] && bus.replies == 3);

  // Supersession does not bypass the CRC check on broadcasts.
  request({0,5,0,2,0,0});
  incoming.back().value ^= 1U;
  request({17,1,0,0,0,1});
  slave.poll();
  assert(snapshots.size() == 6 && coils[2] && bus.replies == 3);
  slave.poll();
  assert(bus.replies == 4);

  // A malformed local request cannot reach the application. Normal traffic
  // immediately following it must still be dispatched exactly once.
  request({17,5,0,0});
  request({17,15,0,0,0,1,1});
  request({17,5,0,0,0,0});
  slave.poll();
  slave.poll();
  slave.poll();
  assert(snapshots.size() == 7 && snapshots.back() == 10 && bus.replies == 5);
}
