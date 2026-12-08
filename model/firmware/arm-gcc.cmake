# Cross toolchain for building model/ as a static library for the STM32F765 (Cortex-M7, FPv5 single/double hard-float):
#   cmake -S model -B model/build-arm -DCMAKE_TOOLCHAIN_FILE=model/firmware/arm-gcc.cmake && cmake --build model/build-arm
# The CubeMX project can instead add_subdirectory(model) and link fd_main; its own toolchain file then applies.
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_CXX_COMPILER arm-none-eabi-g++)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
set(FD_ARCH "-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb")
set(CMAKE_C_FLAGS_INIT "${FD_ARCH} -ffunction-sections -fdata-sections")
set(CMAKE_CXX_FLAGS_INIT "${FD_ARCH} -ffunction-sections -fdata-sections -fno-threadsafe-statics -fno-use-cxa-atexit")
