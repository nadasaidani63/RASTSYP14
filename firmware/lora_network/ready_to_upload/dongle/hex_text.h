// hex_text.h - bytes <-> hexadecimal text, shared by the dongle and the beacon's
// debug commands (so this code exists only once). Plain C++.
#pragma once
#include <stdint.h>
#include <stddef.h>

// "02 04 0a..." or "02040A..." -> bytes. Spaces and tabs are allowed anywhere.
// Returns the number of bytes, or -1 if a character is not hex, the number of digits
// is odd, or there are more than `capacity` bytes.
int hexToBytes(const char* text, uint8_t* out, size_t capacity);

// bytes -> "0204..." (upper case, no spaces). Always ends the text with '\0'.
// Returns false if `outSize` is too small for the whole text.
bool bytesToHex(const uint8_t* data, size_t length, char* out, size_t outSize);
