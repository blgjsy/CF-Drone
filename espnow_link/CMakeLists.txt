cmake_minimum_required(VERSION 3.16)
project(espnow_link LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)

find_package(Threads REQUIRED)

# 与硬件无关的全部逻辑：编解码、校验/签名、串口、环回、链路、模拟无人机、自检
add_library(elcore STATIC
  src/md5.cpp
  src/protocol.cpp
  src/console_utf8.cpp
    src/params.cpp
    src/telemetry.cpp
  src/logger.cpp
  src/serial_transport.cpp
  src/loopback_transport.cpp
  src/link.cpp
  src/drone_sim.cpp
  src/selftest.cpp
  src/station.cpp
)
target_include_directories(elcore PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(elcore PUBLIC Threads::Threads)

# 源码是 UTF-8：MSVC 默认按本地代码页(GBK)读源码，会把中文字面量转成 GBK 塞进 exe，
# 运行时再按 UTF-8 解就全是乱码；/utf-8 让它按 UTF-8 读源码、按 UTF-8 生成字面量。
# GCC/MinGW 默认就是 UTF-8，不需要额外选项。
if(MSVC)
  target_compile_options(elcore PUBLIC /utf-8)
endif()

# 交互式上位机
add_executable(espnow_link src/main.cpp)
target_link_libraries(espnow_link PRIVATE elcore)

# 原生窗口地面站（Win32 + GDI，不引第三方库；控制台版本保留全权限）
add_executable(espnow_gui WIN32 src/gui_main.cpp)
target_link_libraries(espnow_gui PRIVATE elcore comctl32 gdi32 user32 shell32 imm32 comdlg32)

# 协议自检（CI 用：返回码 0 = 全过）
add_executable(protocol_tests tests/test_protocol.cpp)
target_link_libraries(protocol_tests PRIVATE elcore)

# MinGW 下静态链接运行时，生成的 exe 不依赖 libstdc++-6.dll / libwinpthread-1.dll
if(MINGW)
  target_link_options(espnow_link PRIVATE -static)
  target_link_options(protocol_tests PRIVATE -static)
endif()
