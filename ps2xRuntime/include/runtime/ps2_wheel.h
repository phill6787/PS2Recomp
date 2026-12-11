#pragma once

#include <cstdint>

// Fills a 24-byte LGDEV input record from the host gamepad (or keyboard
// fallback) so the emulated lgDev RPC server can report wheel state.
// Returns true when a record was produced.
bool PS2ReadLgdevRecord(uint8_t *out24);
