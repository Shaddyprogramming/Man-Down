// =============================================================================
//  log.h  -  Serial log in the format  [t_ms][MODULE] message
// -----------------------------------------------------------------------------
//  Level fixed at compile time with -DLOG_LEVEL=<n> (platformio.ini):
//    0 none, 1 error, 2 warn, 3 info (default), 4 debug
//  Each line is formatted into a stack buffer and written with ONE
//  Serial.write() call, so lines from different FreeRTOS tasks do not
//  interleave (the ESP32 UART / USB-CDC driver locks per write).
//
//  NEVER log from an ESP-NOW callback or an ISR.
//
//  Host builds (unit tests) define LOG_HOST to print to stdout instead.
// =============================================================================
#pragma once

#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>

#define LOG_LVL_NONE  0
#define LOG_LVL_ERROR 1
#define LOG_LVL_WARN  2
#define LOG_LVL_INFO  3
#define LOG_LVL_DEBUG 4

#ifndef LOG_LEVEL
#define LOG_LEVEL LOG_LVL_INFO
#endif

#ifndef LOG_LINE_MAX
#define LOG_LINE_MAX 200
#endif

#ifdef LOG_HOST
#include <chrono>
namespace mdlog {
inline uint32_t now_ms() {
    using namespace std::chrono;
    static const auto t0 = steady_clock::now();
    return (uint32_t)duration_cast<milliseconds>(steady_clock::now() - t0).count();
}
inline void write_line(const char* s, size_t n) { fwrite(s, 1, n, stdout); }
}  // namespace mdlog
#else
#include <Arduino.h>
namespace mdlog {
inline uint32_t now_ms() { return millis(); }
inline void write_line(const char* s, size_t n) { Serial.write(reinterpret_cast<const uint8_t*>(s), n); }
}  // namespace mdlog
#endif

namespace mdlog {

inline void vlog(const char* tag, const char* module, const char* fmt, va_list ap) {
    char buf[LOG_LINE_MAX];
    int n = snprintf(buf, sizeof(buf), "[%lu][%s] %s", (unsigned long)now_ms(), module, tag);
    if (n < 0) return;
    if ((size_t)n < sizeof(buf)) {
        int m = vsnprintf(buf + n, sizeof(buf) - (size_t)n, fmt, ap);
        if (m > 0) n += m;
    }
    if ((size_t)n > sizeof(buf) - 2) n = (int)sizeof(buf) - 2;   // truncated: keep room for \n
    buf[n++] = '\n';
    write_line(buf, (size_t)n);
}

inline void log(const char* tag, const char* module, const char* fmt, ...)
    __attribute__((format(printf, 3, 4)));
inline void log(const char* tag, const char* module, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vlog(tag, module, fmt, ap);
    va_end(ap);
}

// Raw line (CSV for the laptop plot): appended '\n', single write.
inline void line(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
inline void line(const char* fmt, ...) {
    char buf[LOG_LINE_MAX];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf) - 1, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if ((size_t)n > sizeof(buf) - 2) n = (int)sizeof(buf) - 2;
    buf[n++] = '\n';
    write_line(buf, (size_t)n);
}

}  // namespace mdlog

#define LOGE(mod, ...) do { if (LOG_LEVEL >= LOG_LVL_ERROR) mdlog::log("ERROR ", mod, __VA_ARGS__); } while (0)
#define LOGW(mod, ...) do { if (LOG_LEVEL >= LOG_LVL_WARN)  mdlog::log("WARN ",  mod, __VA_ARGS__); } while (0)
#define LOGI(mod, ...) do { if (LOG_LEVEL >= LOG_LVL_INFO)  mdlog::log("",       mod, __VA_ARGS__); } while (0)
#define LOGD(mod, ...) do { if (LOG_LEVEL >= LOG_LVL_DEBUG) mdlog::log("dbg ",   mod, __VA_ARGS__); } while (0)
