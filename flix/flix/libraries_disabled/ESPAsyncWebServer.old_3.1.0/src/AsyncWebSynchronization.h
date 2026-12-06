#ifndef ASYNCWEBSYNCHRONIZATION_H_
#define ASYNCWEBSYNCHRONIZATION_H_

// Synchronisation is only available on ESP32, as the ESP8266 isn't using FreeRTOS by default

#include <ESPAsyncWebServer.h>

#if defined(ESP32) || (defined(LIBRETINY) && LT_HAS_FREERTOS)

// This is the ESP32 version of the Sync Lock, using the FreeRTOS Semaphore
//
// 兼容 arduino-esp32 3.x / ESP-IDF 5.x：
//   旧实现用 `extern void *pxCurrentTCB;` 判断「是否同一任务重复加锁」，
//   而 IDF 5.x 不再导出该内核符号（链接报 undefined reference to `pxCurrentTCB'）。
//   这里改用 FreeRTOS 递归互斥量，语义等价（同一任务可重入）且不依赖内核私有符号。
class AsyncWebLock
{
private:
  SemaphoreHandle_t _lock;

public:
  AsyncWebLock() {
    _lock = xSemaphoreCreateRecursiveMutex();
  }

  ~AsyncWebLock() {
    if (_lock != nullptr) vSemaphoreDelete(_lock);
  }

  bool lock() const {
    if (_lock == nullptr) return false;
    return xSemaphoreTakeRecursive(_lock, portMAX_DELAY) == pdTRUE;
  }

  void unlock() const {
    if (_lock != nullptr) xSemaphoreGiveRecursive(_lock);
  }
};

#else

// This is the 8266 version of the Sync Lock which is currently unimplemented
class AsyncWebLock
{

public:
  AsyncWebLock() {
  }

  ~AsyncWebLock() {
  }

  bool lock() const {
    return false;
  }

  void unlock() const {
  }
};
#endif

class AsyncWebLockGuard
{
private:
  const AsyncWebLock *_lock;

public:
  AsyncWebLockGuard(const AsyncWebLock &l) {
    if (l.lock()) {
      _lock = &l;
    } else {
      _lock = NULL;
    }
  }

  ~AsyncWebLockGuard() {
    if (_lock) {
      _lock->unlock();
    }
  }
};

#endif // ASYNCWEBSYNCHRONIZATION_H_
