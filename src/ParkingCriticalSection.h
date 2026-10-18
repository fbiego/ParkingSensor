#pragma once

#include <Arduino.h>

#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif

#if defined(ARDUINO_ARCH_ESP32) || defined(ESP32)
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#endif

namespace ParkingSensorDetail {

struct Mutex {
#if defined(ARDUINO_ARCH_ESP32) || defined(ESP32)
    portMUX_TYPE native = portMUX_INITIALIZER_UNLOCKED;
#endif
};

// Internal guard. ESP32 excludes both cores; single-core targets save the
// interrupt mask where the architecture exposes it. Never copy a guard.
class CriticalSection {
public:
    // Force inlining into IRAM callers; section attributes on constructors and
    // destructors conflict with the aliases emitted by ESP32 GCC toolchains.
    inline __attribute__((always_inline)) CriticalSection(Mutex &mutex, bool fromISR = false)
#if defined(ARDUINO_ARCH_ESP32) || defined(ESP32)
        : _mutex(mutex), _fromISR(fromISR)
#endif
    {
#if defined(ARDUINO_ARCH_ESP32) || defined(ESP32)
        if (_fromISR) {
            portENTER_CRITICAL_ISR(&_mutex.native);
        } else {
            portENTER_CRITICAL(&_mutex.native);
        }
#else
        (void)mutex;
        (void)fromISR;
#if defined(__AVR__)
        _saved = SREG;
        noInterrupts();
#elif defined(__arm__) || defined(__thumb__)
        __asm__ __volatile__("mrs %0, primask\n\tcpsid i" : "=r"(_saved) :: "memory");
#elif defined(ESP8266)
        __asm__ __volatile__("rsil %0, 15" : "=a"(_saved) :: "memory");
#elif defined(__riscv)
        __asm__ __volatile__("csrrci %0, mstatus, 8" : "=r"(_saved) :: "memory");
#else
        _fromISR = fromISR;
        if (!_fromISR) {
            noInterrupts();
        }
#endif
#endif
    }

    inline __attribute__((always_inline)) ~CriticalSection() {
#if defined(ARDUINO_ARCH_ESP32) || defined(ESP32)
        if (_fromISR) {
            portEXIT_CRITICAL_ISR(&_mutex.native);
        } else {
            portEXIT_CRITICAL(&_mutex.native);
        }
#elif defined(__AVR__)
        SREG = _saved;
        __asm__ __volatile__("" ::: "memory");
#elif defined(__arm__) || defined(__thumb__)
        __asm__ __volatile__("msr primask, %0" :: "r"(_saved) : "memory");
#elif defined(ESP8266)
        __asm__ __volatile__("wsr %0, ps\n\trsync" :: "a"(_saved) : "memory");
#elif defined(__riscv)
        if (_saved & 8U) {
            __asm__ __volatile__("csrsi mstatus, 8" ::: "memory");
        }
#else
        if (!_fromISR) {
            interrupts();
        }
#endif
    }

    CriticalSection(const CriticalSection &) = delete;
    CriticalSection &operator=(const CriticalSection &) = delete;

private:
#if defined(ARDUINO_ARCH_ESP32) || defined(ESP32)
    Mutex &_mutex;
    bool _fromISR;
#elif defined(__AVR__)
    uint8_t _saved;
#elif defined(__arm__) || defined(__thumb__) || defined(ESP8266) || defined(__riscv)
    uint32_t _saved;
#else
    bool _fromISR;
#endif
};

} // namespace ParkingSensorDetail
