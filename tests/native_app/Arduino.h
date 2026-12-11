#pragma once
#include <stdint.h>
#include <cstdio>
#include <cstdarg>
#include <string>
#include <vector>
#define LOW 0
#define HIGH 1
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define INPUT_PULLDOWN 3
#define CHANGE 4
#define ADC_11db 3
#define SERIAL_8N1 0
#define ARDUINO_ISR_ATTR
struct portMUX_TYPE {};
#define portMUX_INITIALIZER_UNLOCKED {}
inline void portENTER_CRITICAL(portMUX_TYPE*) {}
inline void portEXIT_CRITICAL(portMUX_TYPE*) {}
inline void portENTER_CRITICAL_ISR(portMUX_TYPE*) {}
inline void portEXIT_CRITICAL_ISR(portMUX_TYPE*) {}
struct MockInterrupt {
    void (*handler)(void*) = nullptr;
    void* context = nullptr;
};
inline MockInterrupt mock_interrupts[64];
inline void attachInterruptArg(uint8_t pin, void (*handler)(void*), void* context, int) {
    mock_interrupts[pin] = {handler, context};
}
inline void detachInterrupt(uint8_t pin) { mock_interrupts[pin] = {}; }
inline void mockInputEdge(uint8_t pin, int value);
inline uint64_t mock_us = 0;
inline int mock_gpio[64] = {};
inline void mockInputEdge(uint8_t pin, int value) {
    if (mock_gpio[pin] == value) return;
    mock_gpio[pin] = value;
    const auto interrupt = mock_interrupts[pin];
    if (interrupt.handler) interrupt.handler(interrupt.context);
}
inline uint8_t mock_gray = 0xff;
inline bool mock_watch_sampling = false;
inline bool mock_sampled_while_moving = false;
inline uint32_t millis() { return static_cast<uint32_t>(mock_us / 1000); }
inline uint32_t micros() { return static_cast<uint32_t>(mock_us); }
inline void delay(unsigned long ms) { mock_us += static_cast<uint64_t>(ms) * 1000; }
inline void delayMicroseconds(unsigned int us) { mock_us += us; }
inline void pinMode(uint8_t, int) {}
inline void digitalWrite(uint8_t pin, int value) { mock_gpio[pin] = value; }
struct MockSerial {
    std::vector<std::string> frames;
    bool moving = false;
    void begin(unsigned long, int = 0, int = -1, int = -1) {}
    int available() { return 0; }
    int read() { return -1; }
    void println(const char* = "") {}
    void print(const char*) {}
    int printf(const char* format, ...) {
        char buffer[512]; va_list args; va_start(args,format);
        int count = std::vsnprintf(buffer,sizeof(buffer),format,args); va_end(args);
        frames.emplace_back(buffer);
        if (frames.back().rfind("$Car_Pwm:",0) == 0) {
            double a,b,c,d;
            if (std::sscanf(buffer,"$Car_Pwm:%lf,%lf,%lf,%lf!",&a,&b,&c,&d)==4)
                moving = a != 0 || b != 0 || c != 0 || d != 0;
        }
        return count;
    }
};
inline MockSerial Serial, Serial2;
inline int digitalRead(uint8_t pin) {
    if (pin == 34) {
        if (mock_watch_sampling && Serial2.moving) mock_sampled_while_moving = true;
        int index = (mock_gpio[25] << 2) | (mock_gpio[26] << 1) | mock_gpio[27];
        return (mock_gray >> index) & 1;
    }
    return mock_gpio[pin];
}
inline int analogRead(uint8_t) { return 0; }
inline void analogReadResolution(int) {}
inline void analogSetPinAttenuation(uint8_t, int) {}
