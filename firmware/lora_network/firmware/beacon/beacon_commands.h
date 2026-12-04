// beacon_commands.h - debug commands typed in the Serial Monitor (from zip 1's beacon_debug.cpp).
//   HELP                  list the commands
//   SHOW                  the stored memory in words + its bytes
//   STATUS                counters, settings, next advertisement
//   ERASE                 forget the memory (blank again) - for tests
//   SIMULATE_RX <hex>     FAKE radio only: pretend this 34-byte message was received
// Plain C++: answers go out through `print`, one line at a time.
#pragma once
#include "beacon_node.h"
#include "radio.h"

typedef void (*PrintLineFunction)(const char* line, void* context);

// fakeRadio: theFakeRadio() (nullptr with the real radio: SIMULATE_RX is then refused).
void beaconHandleCommand(const char* line, BeaconNode& node, FakeRadio* fakeRadio,
                         unsigned long nowMs, PrintLineFunction print, void* context);
