#include "DMA.h"

/* ===== Base addresses ===== */
#define DMA1_BASE 0x40026000UL
#define DMA2_BASE 0x40026400UL

typedef struct {
    volatile uint32 CR;
    volatile uint32 NDTR;
    volatile uint32 PAR;
    volatile uint32 M0AR;
    volatile uint32 M1AR;
    volatile uint32 FCR;
} DMA_Stream_t;

typedef struct {
    volatile uint32 LISR;
    volatile uint32 HISR;
    volatile uint32 LIFCR;
    volatile uint32 HIFCR;
} DMA_t;

/* stream pointer */
static DMA_Stream_t* DMA_GetStream(uint8 dma, uint8 stream)
{
    uint32 base = (dma == DMA1) ? DMA1_BASE : DMA2_BASE;
    return (DMA_Stream_t*)(base + 0x10 + (stream * 0x18));
}

static DMA_t* DMA_GetDMA(uint8 dma)
{
    return (DMA_t*)((dma == DMA1) ? DMA1_BASE : DMA2_BASE);
}

/* ================= INIT ================= */
void DMA_Init(uint8 dma,
              uint8 stream,
              uint32 periphAddr,
              uint32 memAddr,
              uint16 length,
              uint8 direction,
              uint8 circular,
              uint8 dataSize)
{
    DMA_Stream_t *s = DMA_GetStream(dma, stream);

    /* disable stream */
    s->CR &= ~(1U << 0);
    while (s->CR & (1U << 0));

    uint32 cr = 0;

    /* direction */
    if (direction == DMA_MEMORY_TO_PERIPH)
        cr |= (1U << 6);

    /* circular */
    if (circular)
        cr |= (1U << 8);

    /* increment memory */
    cr |= (1U << 10);

    /* data size */
    if (dataSize == DMA_HALF)
        cr |= (1U << 13);
    else if (dataSize == DMA_WORD)
        cr |= (1U << 14);

    /* priority high (fixed simple) */
    cr |= (2U << 16);

    s->CR = cr;

    s->PAR  = periphAddr;
    s->M0AR = memAddr;
    s->NDTR = length;
}

/* ================= CONTROL ================= */
void DMA_Start(uint8 dma, uint8 stream)
{
    DMA_GetStream(dma, stream)->CR |= 1U;
}

void DMA_Stop(uint8 dma, uint8 stream)
{
    DMA_GetStream(dma, stream)->CR &= ~1U;
}

/* ================= STATUS ================= */
uint16 DMA_GetRemaining(uint8 dma, uint8 stream)
{
    return DMA_GetStream(dma, stream)->NDTR;
}

/* ================= INTERRUPT FLAGS ================= */
uint8 DMA_GetTC(uint8 dma, uint8 stream)
{
    DMA_t *d = DMA_GetDMA(dma);

    if (stream < 4)
        return (d->LISR >> (stream * 6 + 5)) & 1U;
    else
        return (d->HISR >> ((stream - 4) * 6 + 5)) & 1U;
}

void DMA_ClearTC(uint8 dma, uint8 stream)
{
    DMA_t *d = DMA_GetDMA(dma);

    if (stream < 4)
        d->LIFCR = (1U << (stream * 6 + 5));
    else
        d->HIFCR = (1U << ((stream - 4) * 6 + 5));
}

/* ================= IRQ EXAMPLE ================= */
void DMA2_Stream2_IRQHandler(void)
{
    if (DMA_GetTC(DMA2, DMA_STREAM2))
    {
        DMA_ClearTC(DMA2, DMA_STREAM2);

        /* هنا بقى تربطيه بالUART */
        extern void Usart1_HandleDMA(void);
        Usart1_HandleDMA();
    }
}