#pragma once

#include <stdint.h>

// Only the hardware boundary is simulated. The test links the actual PID library.
enum { LOW = 0, HIGH = 1, INPUT = 0, OUTPUT = 1, CHANGE = 1 };
uint32_t millis();
void pinMode(uint8_t pin, int mode);
void digitalWrite(uint8_t pin, int value);
void analogWrite(uint8_t pin, int value);
int digitalRead(uint8_t pin);
int digitalPinToInterrupt(uint8_t pin);
void attachInterrupt(int id, void (*callback)(), int mode);
void noInterrupts();
void interrupts();
