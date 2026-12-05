// hex_text.cpp - see hex_text.h
#include "hex_text.h"

static int hexDigitValue(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

int hexToBytes(const char* text, uint8_t* out, size_t capacity) {
  int firstDigit = -1;  // first half of a byte, waiting for its second half (-1 = none)
  size_t count = 0;
  for (; *text != '\0'; text++) {
    if (*text == ' ' || *text == '\t') continue;
    int v = hexDigitValue(*text);
    if (v < 0) return -1;                        // not a hex digit
    if (firstDigit < 0) {
      firstDigit = v;
    } else {
      if (count >= capacity) return -1;          // too many bytes
      out[count++] = (uint8_t)(firstDigit * 16 + v);
      firstDigit = -1;
    }
  }
  return (firstDigit < 0) ? (int)count : -1;     // odd number of digits = error
}

bool bytesToHex(const uint8_t* data, size_t length, char* out, size_t outSize) {
  static const char DIGITS[] = "0123456789ABCDEF";
  if (outSize == 0) return false;
  size_t pos = 0;
  for (size_t i = 0; i < length; i++) {
    if (pos + 2 >= outSize) {                   // no room for 2 digits + end marker
      out[pos] = '\0';
      return false;
    }
    out[pos++] = DIGITS[data[i] >> 4];           // high half of the byte
    out[pos++] = DIGITS[data[i] & 0x0F];         // low half
  }
  out[pos] = '\0';
  return true;
}
