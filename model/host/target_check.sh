#!/bin/sh
# Syntax-check every target source against the CubeMX HAL/CMSIS headers with the host compiler in
# 32-bit mode (-DFD_TARGET selects the target branch of platform.h). Not a substitute for
# arm-none-eabi-g++, but catches HAL API / type / include mistakes before flashing.
# usage: target_check.sh MODEL_DIR CUBE_PROJECT_DIR GENERATED_DIR
set -e
M=$1; F=$2; G=$3
for f in "$M"/src/app/camera_stm32.cpp "$M"/src/app/app.cpp "$M"/src/vision/*.cpp "$M"/src/track/*.cpp; do
  g++ -m32 -std=c++17 -fsyntax-only -Wall -Wextra -Werror -Wno-error=int-to-pointer-cast -fno-exceptions -fno-rtti \
      -DFD_TARGET -D__ARM_FEATURE_DSP=1 -DSTM32F765xx -DUSE_HAL_DRIVER \
      -I"$M/src" -I"$M/src/vision" -I"$M/src/track" -I"$M/src/app" -I"$G" \
      -isystem "$F/Inc" -isystem "$F/Drivers/STM32F7xx_HAL_Driver/Inc" \
      -isystem "$F/Drivers/CMSIS/Device/ST/STM32F7xx/Include" -isystem "$F/Drivers/CMSIS/Include" "$f"
done
echo "target sources OK"
