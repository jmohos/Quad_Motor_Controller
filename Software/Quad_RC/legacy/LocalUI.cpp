#include "LocalUI.h"

volatile int16_t LocalUI::_encCount   = 0;
volatile bool    LocalUI::_btnPressed = false;
volatile uint8_t LocalUI::_encHistory = 0xFF;

void LocalUI::begin() {
    pinMode(ENC_CLK_PIN, INPUT_PULLUP);
    pinMode(ENC_DT_PIN,  INPUT_PULLUP);
    pinMode(ENC_SW_PIN,  INPUT_PULLUP);

    pinMode(DISP_DC_PIN,  OUTPUT);
    pinMode(DISP_CS_PIN,  OUTPUT);
    pinMode(DISP_RST_PIN, OUTPUT);
    digitalWrite(DISP_CS_PIN,  HIGH);
    digitalWrite(DISP_RST_PIN, HIGH);

    uint8_t s = ((uint8_t)digitalRead(ENC_CLK_PIN) << 1)
               | (uint8_t)digitalRead(ENC_DT_PIN);
    _encHistory = (s << 6) | (s << 4) | (s << 2) | s;

    attachInterrupt(digitalPinToInterrupt(ENC_CLK_PIN), _encISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_DT_PIN),  _encISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_SW_PIN),  _btnISR, FALLING);
}

int16_t LocalUI::encoderDelta() {
    noInterrupts();
    int16_t delta = _encCount;
    _encCount = 0;
    interrupts();
    return delta;
}

bool LocalUI::buttonPressed() {
    noInterrupts();
    bool pressed = _btnPressed;
    _btnPressed = false;
    interrupts();
    return pressed;
}

void LocalUI::_encISR() {
    uint8_t state = ((uint8_t)digitalRead(ENC_CLK_PIN) << 1)
                  |  (uint8_t)digitalRead(ENC_DT_PIN);
    if (state == (_encHistory & 0x03)) return;
    _encHistory = (_encHistory << 2) | state;
    if (state != 3) return;
    if      (_encHistory == 0x87) _encCount++;
    else if (_encHistory == 0x4B) _encCount--;
}

void LocalUI::_btnISR() {
    static uint32_t lastUs = 0;
    uint32_t now = micros();
    if (now - lastUs < 50000UL) return;
    lastUs = now;
    _btnPressed = true;
}
