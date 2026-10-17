#include "ParkingController.h"

namespace {
const uint32_t SYNC_HIGH_MIN_US = 1500;
const uint32_t SYNC_HIGH_MAX_US = 2400;
const uint32_t SYNC_LOW_MIN_US = 700;
const uint32_t SYNC_LOW_MAX_US = 1300;
const uint32_t SHORT_MIN_US = 50;
const uint32_t SHORT_MAX_US = 150;
const uint32_t LONG_MIN_US = 151;
const uint32_t LONG_MAX_US = 280;
}

ParkingController *volatile ParkingController::_receivers[MAX_INSTANCES] = {};

void (*const ParkingController::_interruptHandlers[MAX_INSTANCES])() = {
    interruptHandler0, interruptHandler1, interruptHandler2, interruptHandler3,
    interruptHandler4, interruptHandler5, interruptHandler6, interruptHandler7,
};

ParkingController::ParkingController(uint8_t pin)
    : _pin(pin),
      _interruptNumber(NOT_AN_INTERRUPT),
      _slot(-1),
      _state(WAIT_SYNC_HIGH),
      _lastEdgeUs(0),
      _workingBits(0),
      _bitCount(0),
      _currentBit(false),
      _pendingWireBytes{NO_READING, NO_READING, NO_READING, NO_READING},
      _frameAvailable(false),
      _invalidFrames(0) {}

ParkingController::~ParkingController() {
    end();
}

bool ParkingController::begin(uint8_t inputMode) {
    if (_slot >= 0) {
        return true;
    }

    const int interruptNumber = digitalPinToInterrupt(_pin);
    if (interruptNumber == NOT_AN_INTERRUPT) {
        return false;
    }

    int8_t freeSlot = -1;
    for (uint8_t slot = 0; slot < MAX_INSTANCES; ++slot) {
        ParkingController *receiver = _receivers[slot];
        if (receiver != nullptr) {
            if (receiver->_interruptNumber == interruptNumber) {
                return false;
            }
        } else if (freeSlot < 0) {
            freeSlot = static_cast<int8_t>(slot);
        }
    }
    if (freeSlot < 0) {
        return false;
    }

    pinMode(_pin, inputMode);
    resetFrame();
    _frameAvailable = false;
    _lastEdgeUs = micros();
    _interruptNumber = interruptNumber;
    _slot = freeSlot;
    _receivers[_slot] = this;
    attachInterrupt(_interruptNumber, _interruptHandlers[_slot], CHANGE);
    return true;
}

void ParkingController::end() {
    if (_slot < 0) {
        return;
    }
    detachInterrupt(_interruptNumber);
    _receivers[_slot] = nullptr;
    _slot = -1;
    _interruptNumber = NOT_AN_INTERRUPT;
    _frameAvailable = false;
    resetFrame();
}

bool ParkingController::available() const {
    return _frameAvailable;
}

bool ParkingController::read(ParkingControllerFrame &frame) {
    noInterrupts();
    if (!_frameAvailable) {
        interrupts();
        return false;
    }

    const uint8_t sensorA = _pendingWireBytes[0];
    const uint8_t sensorD = _pendingWireBytes[1];
    const uint8_t sensorC = _pendingWireBytes[2];
    const uint8_t sensorB = _pendingWireBytes[3];
    _frameAvailable = false;
    interrupts();

    frame.sensorA = sensorA;
    frame.sensorB = sensorB;
    frame.sensorC = sensorC;
    frame.sensorD = sensorD;
    return true;
}

uint32_t ParkingController::invalidFrameCount() const {
    noInterrupts();
    const uint32_t count = _invalidFrames;
    interrupts();
    return count;
}

bool ParkingController::isClose(uint8_t tenths) {
    return tenths <= CLOSE_MAX_TENTHS;
}

bool ParkingController::isNoReading(uint8_t tenths) {
    return tenths == NO_READING || tenths > MAX_DISTANCE_TENTHS;
}

float ParkingController::toMeters(uint8_t tenths) {
    return isNoReading(tenths) ? NAN : tenths / 10.0f;
}

// Use ordinary functions: ESP32 toolchains can ignore IRAM_ATTR on templates.
void IRAM_ATTR ParkingController::interruptHandler0() { dispatchInterrupt(0); }
void IRAM_ATTR ParkingController::interruptHandler1() { dispatchInterrupt(1); }
void IRAM_ATTR ParkingController::interruptHandler2() { dispatchInterrupt(2); }
void IRAM_ATTR ParkingController::interruptHandler3() { dispatchInterrupt(3); }
void IRAM_ATTR ParkingController::interruptHandler4() { dispatchInterrupt(4); }
void IRAM_ATTR ParkingController::interruptHandler5() { dispatchInterrupt(5); }
void IRAM_ATTR ParkingController::interruptHandler6() { dispatchInterrupt(6); }
void IRAM_ATTR ParkingController::interruptHandler7() { dispatchInterrupt(7); }

void IRAM_ATTR ParkingController::dispatchInterrupt(uint8_t slot) {
    ParkingController *receiver = _receivers[slot];
    if (receiver != nullptr) {
        receiver->handleEdge();
    }
}

void IRAM_ATTR ParkingController::handleEdge() {
    const uint32_t now = micros();
    const uint32_t duration = now - _lastEdgeUs;
    const bool level = digitalRead(_pin);
    _lastEdgeUs = now;

    switch (_state) {
        case WAIT_SYNC_HIGH:
            if (!level && duration >= SYNC_HIGH_MIN_US && duration <= SYNC_HIGH_MAX_US) {
                _state = WAIT_SYNC_LOW;
            }
            break;

        case WAIT_SYNC_LOW:
            if (level && duration >= SYNC_LOW_MIN_US && duration <= SYNC_LOW_MAX_US) {
                _state = WAIT_LEAD_HIGH;
            } else {
                ++_invalidFrames;
                resetFrame();
            }
            break;

        case WAIT_LEAD_HIGH:
            if (!level && isShort(duration)) {
                _workingBits = 0;
                _bitCount = 0;
                _state = WAIT_DATA_LOW;
            } else {
                ++_invalidFrames;
                resetFrame();
            }
            break;

        case WAIT_DATA_LOW:
            if (!level || (!isShort(duration) && !isLong(duration))) {
                ++_invalidFrames;
                resetFrame();
                break;
            }

            _currentBit = isShort(duration);
            _workingBits = (_workingBits << 1) | (_currentBit ? 1U : 0U);
            _state = WAIT_DATA_HIGH;
            break;

        case WAIT_DATA_HIGH:
            if (level || (_currentBit ? !isLong(duration) : !isShort(duration))) {
                ++_invalidFrames;
                resetFrame();
                break;
            }

            ++_bitCount;
            if (_bitCount == 32) {
                _pendingWireBytes[0] = static_cast<uint8_t>(_workingBits >> 24);
                _pendingWireBytes[1] = static_cast<uint8_t>(_workingBits >> 16);
                _pendingWireBytes[2] = static_cast<uint8_t>(_workingBits >> 8);
                _pendingWireBytes[3] = static_cast<uint8_t>(_workingBits);
                _frameAvailable = true;
                resetFrame();
            } else {
                _state = WAIT_DATA_LOW;
            }
            break;
    }
}

void IRAM_ATTR ParkingController::resetFrame() {
    _state = WAIT_SYNC_HIGH;
    _workingBits = 0;
    _bitCount = 0;
    _currentBit = false;
}

bool IRAM_ATTR ParkingController::isShort(uint32_t durationUs) {
    return durationUs >= SHORT_MIN_US && durationUs <= SHORT_MAX_US;
}

bool IRAM_ATTR ParkingController::isLong(uint32_t durationUs) {
    return durationUs >= LONG_MIN_US && durationUs <= LONG_MAX_US;
}
