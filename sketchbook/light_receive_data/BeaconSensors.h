#pragma once

#include <stdint.h>

// The receiver is active low. Timestamp transitions so serial traffic and
// analogRead() can run throughout a window without delaying sensor polling.
class IrWindow {
 public:
  void record(uint32_t nowUs, bool low) volatile {
    if (low_) lowUs_ += nowUs - lastUs_;
    lastUs_ = nowUs;
    low_ = low;
  }

  // Called with interrupts masked. Keep floating-point work outside the ISR.
  uint32_t finish(uint32_t nowUs) volatile {
    record(nowUs, low_);
    const uint32_t duration = lowUs_;
    lowUs_ = 0;
    return duration;
  }

 private:
  uint32_t lastUs_ = 0;
  uint32_t lowUs_ = 0;
  bool low_ = false;
};

class LightSamples {
 public:
  bool full() const { return count_ == 10; }

  void add(uint16_t reading) {
    if (full()) return;
    ++count_;
    sum_ += reading;
    if (reading < minimum_) minimum_ = reading;
    if (reading > maximum_) maximum_ = reading;
  }

  uint16_t trimmedMean() const {
    if (count_ < 3) return 0;
    return (sum_ - minimum_ - maximum_) / (count_ - 2);
  }

 private:
  uint8_t count_ = 0;
  uint16_t sum_ = 0;
  uint16_t minimum_ = 1023, maximum_ = 0;
};
