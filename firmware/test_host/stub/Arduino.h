// SPDX-License-Identifier: Apache-2.0
//
// Host stand-in for <Arduino.h>, for the servo bus host check only: just the Stream interface
// that ServoBus uses. The real one comes with the Teensy core.

#ifndef HG_TEST_HOST_STUB_ARDUINO_H_
#define HG_TEST_HOST_STUB_ARDUINO_H_

#include <cstddef>
#include <cstdint>

class Print {
 public:
  virtual ~Print() {}
  virtual size_t write(uint8_t byte) = 0;
  virtual size_t write(const uint8_t* buffer, size_t size) {
    size_t written = 0;
    while (size-- > 0) written += write(*buffer++);
    return written;
  }
  virtual int availableForWrite() { return 0; }
};

class Stream : public Print {
 public:
  virtual int available() = 0;
  virtual int read() = 0;
};

#endif  // HG_TEST_HOST_STUB_ARDUINO_H_
