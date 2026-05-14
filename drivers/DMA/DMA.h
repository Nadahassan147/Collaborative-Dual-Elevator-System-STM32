#ifndef DMA_H
#define DMA_H

#include "Std_Types.h"

/* ================= DMA IDs ================= */
#define DMA1 1U
#define DMA2 2U

#define DMA_STREAM0 0U
#define DMA_STREAM1 1U
#define DMA_STREAM2 2U
#define DMA_STREAM3 3U
#define DMA_STREAM4 4U
#define DMA_STREAM5 5U
#define DMA_STREAM6 6U
#define DMA_STREAM7 7U

/* ================= Direction ================= */
#define DMA_PERIPH_TO_MEMORY  0U
#define DMA_MEMORY_TO_PERIPH  1U

/* ================= Data size ================= */
#define DMA_BYTE  0U
#define DMA_HALF  1U
#define DMA_WORD  2U

/* ================= Basic API ================= */

/* Init DMA stream (minimal config) */
void DMA_Init(uint8 dma,
              uint8 stream,
              uint32 periphAddr,
              uint32 memAddr,
              uint16 length,
              uint8 direction,
              uint8 circular,
              uint8 dataSize);

/* Enable / Disable */
void DMA_Start(uint8 dma, uint8 stream);
void DMA_Stop(uint8 dma, uint8 stream);

/* Status */
uint16 DMA_GetRemaining(uint8 dma, uint8 stream);

/* Interrupt flags */
uint8 DMA_GetTC(uint8 dma, uint8 stream);
void DMA_ClearTC(uint8 dma, uint8 stream);

/* IRQ handler hook */
void DMA2_Stream2_IRQHandler(void);

#endif