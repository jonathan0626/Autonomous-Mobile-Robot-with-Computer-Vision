#include <Arduino.h>
#include <RobotDrive.h>
#include <RosDrive.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Int16.h>
#include "BeaconSensors.h"

constexpr uint8_t lightPin = A0;
constexpr uint8_t irPin = 13;
constexpr uint32_t publishUs = 50000;  // 20 Hz
constexpr uint32_t lightSpacingUs = 500;
constexpr float irAlpha = 0.6f;

robot::RosDrive<2> drive;
std_msgs::Int16 light;
std_msgs::Float32 irRatio;
ros::Publisher lightPublisher("light_data", &light);
ros::Publisher irPublisher("ir_ratio", &irRatio);

LightSamples samples;
volatile IrWindow ir;
uint32_t windowStartUs, lastLightUs;

#if defined(__AVR_ATmega328P__)
// Uno D13 is PB5 (PCINT5). D2 and D3 already handle the wheel encoders.
ISR(PCINT0_vect) {
  ir.record(micros(), digitalRead(irPin) == LOW);
}
#endif

void setup() {
  drive.begin(robot::navigation);
  drive.node.advertise(lightPublisher);
  drive.node.advertise(irPublisher);
  pinMode(lightPin, INPUT);
  analogReference(DEFAULT);
  pinMode(irPin, INPUT);

  noInterrupts();
  windowStartUs = micros();
  ir.record(windowStartUs, digitalRead(irPin) == LOW);
#if defined(__AVR_ATmega328P__)
  PCMSK0 |= _BV(PCINT5);
  PCICR |= _BV(PCIE0);
#endif
  interrupts();
}

void loop() {
  drive.spin();
  const uint32_t now = micros();
#if !defined(__AVR_ATmega328P__)
  ir.record(now, digitalRead(irPin) == LOW);
#endif
  if (!samples.full() && now - lastLightUs >= lightSpacingUs) {
    samples.add(analogRead(lightPin));
    lastLightUs = now;
  }
  if (now - windowStartUs < publishUs) return;

  noInterrupts();
  const uint32_t endUs = micros();
  const uint32_t lowUs = ir.finish(endUs);
  interrupts();
  const float ratio = static_cast<float>(lowUs) / (endUs - windowStartUs);
  irRatio.data += irAlpha * (ratio - irRatio.data);
  windowStartUs = endUs;

  if (drive.node.connected()) {
    if (samples.full()) {
      light.data = samples.trimmedMean();
      lightPublisher.publish(&light);
    }
    irPublisher.publish(&irRatio);
  }
  samples = LightSamples();
}
