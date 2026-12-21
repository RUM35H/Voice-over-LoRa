#include <Arduino.h>
#include "config.h"
#include "diagnostics.h"

bool ready;
bool rawPressed;
bool stablePressed;
uint32_t changedMs;

bool buttonPressed() {
  const uint32_t now = millis();
  const bool pressed = digitalRead(BUTTON1_PIN) == LOW;
  if (pressed != rawPressed) {
    rawPressed = pressed;
    changedMs = now;
  }
  if (pressed != stablePressed && now - changedMs >= BUTTON_DEBOUNCE_MS) {
    stablePressed = pressed;
    return pressed;
  }
  return false;
}

void setup() {
  Serial.setTxBufferSize(2048);
  Serial.begin(SERIAL_BAUD);
  if constexpr (BUTTON_MODE) {
    pinMode(BUTTON1_PIN, INPUT_PULLUP);
    rawPressed = stablePressed = digitalRead(BUTTON1_PIN) == LOW;
  }
  if constexpr (MIC_MODE) ready = setupMicrophone();
  else ready = setupRadio();
}

void loop() {
  if (ready) {
    const bool pressed = BUTTON_MODE && buttonPressed();
    if constexpr (MIC_MODE) serviceMicrophone(pressed);
    else serviceRadio(pressed);
  }
  delay(1);
}

