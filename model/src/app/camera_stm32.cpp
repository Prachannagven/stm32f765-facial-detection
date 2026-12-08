// STM32F765 glue: DCMI capture (DMA, triple-buffered), cache maintenance, USB CDC output, main loop.
// Integration (firmware/ov7670_camera, see README):
//   - from HAL_DCMI_FrameEventCallback():  fd_dcmi_frame_event(hdcmi);
//   - after MX_*_Init() and the sensor setup:  fd_run(&hdcmi, frame_buffer, sizeof(frame_buffer));
#include <string.h>
#include "app.h"
#include "platform.h"
#include "stm32f7xx_hal.h"

#ifndef FD_CAM_YUV_DECIM
// 1: sensor in YUV422 QVGA; DCMI keeps 1 byte in 4 (a Y) and every other line -> 160x120 luma by DMA.
// 0: sensor in RGB565 QVGA (current firmware); CPU converts 320x240 -> 160x120 gray.
#define FD_CAM_YUV_DECIM 1
#endif
#ifndef FD_CAM_Y_BYTE
#define FD_CAM_Y_BYTE DCMI_OEBS_ODD   // which byte of the YUYV/UYVY pair is Y; flip if the image looks flat
#endif
#ifndef FD_CAM_RGB_SWAP
#define FD_CAM_RGB_SWAP 1             // RGB565 high byte arrives first
#endif

extern "C" uint8_t CDC_Transmit_FS(uint8_t* buf, uint16_t len);   // usbd_cdc_if.c; returns 1 (USBD_BUSY) while busy

namespace {

constexpr uint32_t kYSize = FD_BASE_W * FD_BASE_H;
constexpr uint32_t kRgbSize = 320 * 240 * 2;
fd::App g_app;
DCMI_HandleTypeDef* g_dcmi;
uint8_t* g_buf[3];
volatile int g_dma = 0, g_ready = -1, g_cpu = -1;

void start_capture(int idx) {
    g_dma = idx;
    HAL_DCMI_Start_DMA(g_dcmi, DCMI_MODE_SNAPSHOT, (uint32_t)g_buf[idx],
                       (FD_CAM_YUV_DECIM ? kYSize : kRgbSize) / 4);
}

}  // namespace

// USB CDC sink. Two alternating static buffers: CDC needs the data alive until the transfer ends,
// and BUSY on buffer i^1 implies buffer i is still in flight. Gives up after ~2 ms (drops data).
void fd::fd_write(const void* data, uint32_t len) {
    static uint8_t tx[2][256];
    static int cur = 0;
    const uint8_t* p = (const uint8_t*)data;
    while (len) {
        const uint16_t n = (uint16_t)(len > sizeof(tx[0]) ? sizeof(tx[0]) : len);
        memcpy(tx[cur], p, n);
        const uint32_t t0 = fd_cycles();
        while (CDC_Transmit_FS(tx[cur], n) == 1)
            if (fd_cycles() - t0 > FD_CPU_HZ / 500) return;
        cur ^= 1;
        p += n;
        len -= n;
    }
}

extern "C" void fd_dcmi_frame_event(DCMI_HandleTypeDef* hdcmi) {
    if (hdcmi != g_dcmi) return;
#if FD_CAM_YUV_DECIM
    const int done = g_dma;
    g_ready = done;
    int next = 0;
    while (next == done || next == g_cpu) next++;   // 3 buffers: always one free
    start_capture(next);
#else
    g_ready = 0;   // single RGB565 buffer: restarted by fd_run after conversion
#endif
}

extern "C" void fd_run(DCMI_HandleTypeDef* hdcmi, uint8_t* cam_mem, uint32_t cam_size) {
    SCB_EnableICache();
    SCB_EnableDCache();
    g_dcmi = hdcmi;
    // Reconfigure the DCMI for the selected capture format (CubeMX init is ALL bytes / ALL lines).
    HAL_DCMI_DeInit(hdcmi);
#if FD_CAM_YUV_DECIM
    hdcmi->Init.ByteSelectMode = DCMI_BSM_ALTERNATE_4;
    hdcmi->Init.ByteSelectStart = FD_CAM_Y_BYTE;
    hdcmi->Init.LineSelectMode = DCMI_LSM_ALTERNATE_2;
    hdcmi->Init.LineSelectStart = DCMI_OELS_ODD;
    if (cam_size < 3 * kYSize) for (;;) {}
    for (int i = 0; i < 3; i++) g_buf[i] = cam_mem + i * kYSize;   // cam_mem must be 32-byte aligned
#else
    hdcmi->Init.ByteSelectMode = DCMI_BSM_ALL;
    hdcmi->Init.LineSelectMode = DCMI_LSM_ALL;
    if (cam_size < kRgbSize) for (;;) {}
    g_buf[0] = cam_mem;
    static uint8_t gray[kYSize];
#endif
    HAL_DCMI_Init(hdcmi);
    g_app.init();
    start_capture(0);

    for (;;) {
        const uint32_t tw = fd_cycles();
        while (g_ready < 0) __WFI();   // DCMI/DMA IRQs wake us
        const uint32_t cap = fd_cycles() - tw;
        __disable_irq();
        const int idx = g_ready;
        g_ready = -1;
        g_cpu = idx;
        __enable_irq();
        // DMA wrote behind the D-cache: drop stale lines before reading (buffers are 32-byte aligned
        // and their sizes are multiples of 32, so no neighbouring data is invalidated).
        SCB_InvalidateDCache_by_Addr((uint32_t*)g_buf[idx], FD_CAM_YUV_DECIM ? kYSize : kRgbSize);
#if FD_CAM_YUV_DECIM
        g_app.process_gray(g_buf[idx], cap, 0);
#else
        const uint32_t td = fd_cycles();
        fd::gray_from_rgb565((const uint16_t*)g_buf[0], 320, 240, FD_CAM_RGB_SWAP, gray, FD_BASE_W, FD_BASE_H);
        start_capture(0);   // buffer is free again
        g_app.process_gray(gray, cap, fd_cycles() - td);
#endif
        g_cpu = -1;
    }
}
