/*
 * Spi.c  –  Full-Duplex SPI1 driver for the Dual-Elevator IPC link
 *
 * STM32F401xE @ 16 MHz HSI
 *
 * Pin assignments (SPI1):
 *   PA4  – CS    (Master drives LOW; Slave monitors via EXTI or GPIO poll)
 *   PB3  – SCK   (AF5)
 *   PB4  – MISO  (AF5)
 *   PB5  – MOSI  (AF5)
 *
 * Slave non-blocking strategy:
 *   - SPI1 RXNE interrupt fires after each byte received by the Slave.
 *   - A 8-byte state machine assembles the incoming frame.
 *   - The outgoing frame is pre-loaded into the TX shift register before
 *     the Master drives the first clock edge (Spi_SlavePreload).
 *   - A volatile flag (g_slave_rx_ready) tells the main loop new data arrived.
 */

#include "stm32f401xe.h"
#include "Spi.h"
#include "Gpio.h"
#include "Rcc.h"
#include "Nvic.h"
#include "Std_Types.h"
#include <stddef.h>

/* -----------------------------------------------------------------------
 * Internal state for the Slave ISR-driven receiver
 * ----------------------------------------------------------------------- */
static volatile uint8  g_slave_rx_buf[SPI_PACKET_SIZE];
static volatile uint8  g_slave_rx_idx   = 0;
static volatile uint8  g_slave_rx_ready = 0;   /* set by ISR, cleared by app */

/* TX packet the Slave wants to send – updated by Spi_SlavePreload */
static volatile uint8  g_slave_tx_buf[SPI_PACKET_SIZE];
static volatile uint8  g_slave_tx_idx   = 0;

/* -----------------------------------------------------------------------
 * Checksum helpers
 * ----------------------------------------------------------------------- */
static uint8 compute_checksum(const uint8 *data, uint8 len) {
    uint8 cs = 0;
    for (uint8 i = 0; i < len; i++) cs ^= data[i];
    return cs;
}

void Spi_BuildPacket(SpiPacket *pkt, uint8 state, uint8 floor,
                     uint8 target, uint8 dir, uint8 emergency) {
    pkt->header      = SPI_PACKET_HEADER;
    pkt->state       = state;
    pkt->currentFloor= floor;
    pkt->targetFloor = target;
    pkt->direction   = dir;
    pkt->emergency   = emergency;
    pkt->reserved    = 0;
    pkt->checksum    = compute_checksum((const uint8 *)pkt, SPI_PACKET_SIZE - 1);
}

uint8 Spi_ValidPacket(const SpiPacket *pkt) {
    if (pkt->header != SPI_PACKET_HEADER) return 0;
    uint8 cs = compute_checksum((const uint8 *)pkt, SPI_PACKET_SIZE - 1);
    return (cs == pkt->checksum) ? 1U : 0U;
}

/* -----------------------------------------------------------------------
 * CS pin (PA4, active-low, driven by Master only)
 * ----------------------------------------------------------------------- */
void Spi_CS_Assert(void) {
    /* Clear PA4 */
    GPIOA->BSRR = (1UL << (4 + 16));
}

void Spi_CS_Deassert(void) {
    /* Set PA4 */
    GPIOA->BSRR = (1UL << 4);
}

/* -----------------------------------------------------------------------
 * Spi1_Init  –  configures SPI1, GPIO, and (for Slave) enables RXNE IRQ
 * ----------------------------------------------------------------------- */
void Spi1_Init(uint8 MasterSlave, uint8 ClkPol, uint8 ClkPhase) {

    /* ── Clock enables ─────────────────────────────────────────────── */
    Rcc_Enable(RCC_GPIOA);
    Rcc_Enable(RCC_GPIOB);
    Rcc_Enable(RCC_SPI1);
    Rcc_Enable(RCC_SYSCFG);

    /* ── SCK / MOSI / MISO  (PB3, PB4, PB5, AF5) ───────────────────── */
    Gpio_Init(GPIO_B, 3, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_Init(GPIO_B, 4, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_Init(GPIO_B, 5, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_SetAF(GPIO_B, 3, GPIO_AF5);
    Gpio_SetAF(GPIO_B, 4, GPIO_AF5);
    Gpio_SetAF(GPIO_B, 5, GPIO_AF5);



    /* ── CS pin ─────────────────────────────────────────────────────── */
    if (MasterSlave == SPI_MASTER) {
        /* PA4 → output, start HIGH (de-asserted) */
        Gpio_Init(GPIO_A, 4, GPIO_OUTPUT, GPIO_PUSH_PULL);
        Spi_CS_Deassert();
    } else {
        /* PA4 → input with pull-up (monitored by Slave) */
        Gpio_Init(GPIO_A, 4, GPIO_INPUT, GPIO_PULL_UP);
    }

    /* ── SPI1 CR1 ────────────────────────────────────────────────────── */
    SPI1->CR1 = 0;

    /* Software slave management – Master sets SSI=1 internally */
    SPI1->CR1 |= SPI_CR1_SSM;
    if (MasterSlave == SPI_MASTER) SPI1->CR1 |= SPI_CR1_SSI;

    /* Master / Slave */
    if (MasterSlave == SPI_MASTER) SPI1->CR1 |= SPI_CR1_MSTR;

    /* CPOL / CPHA */
    if (ClkPol   == SPI_IDLE_HIGH)           SPI1->CR1 |= SPI_CR1_CPOL;
    if (ClkPhase == SPI_SAMPLE_SECOND_TRANSITION) SPI1->CR1 |= SPI_CR1_CPHA;

    /* Baud rate: fPCLK2 (84 MHz on F401) / 32 ≈ 2.6 MHz  → BR[2:0] = 100 */
    /* With 16 MHz HSI: fPCLK2 = 16 MHz / 16 = 1 MHz  → BR = 011 (div8)  */
    SPI1->CR1 &= ~SPI_CR1_BR;
    SPI1->CR1 |=  (0x2 << SPI_CR1_BR_Pos);   /* div8 → 2 MHz @ 16 MHz  */

    /* 8-bit data frame (default), MSB first (default) */

    /* ── Slave: enable RXNE interrupt ──────────────────────────────── */
    if (MasterSlave == SPI_SLAVE) {
        SPI1->CR2 |= SPI_CR2_RXNEIE;
        Nvic_EnableIrq(35);   /* SPI1_IRQn = 35 on F401 */
    }

    /* ── Enable SPI ─────────────────────────────────────────────────── */
    SPI1->CR1 |= SPI_CR1_SPE;
}
uint8 Spi1_TransmitReceiveByte(uint8 TxData, uint8 *RxData) {
    uint32 timeout;

    /* Wait for TX buffer empty */
    timeout = 1000000UL;
    while (!(SPI1->SR & SPI_SR_TXE) && --timeout);
    if (timeout == 0) return SPI_NOK;

    SPI1->DR = TxData;

    /* Wait for RX buffer not-empty (byte clocked in) */
    timeout = 1000000UL;
    while (!(SPI1->SR & SPI_SR_RXNE) && --timeout);
    if (timeout == 0) return SPI_NOK;

    *RxData = (uint8)SPI1->DR;

    return SPI_OK;
}

/* -----------------------------------------------------------------------
 * Master: 8-byte full-duplex exchange  (blocking per byte, non-blocking frame)
 * ----------------------------------------------------------------------- */
uint8 Spi_MasterExchange(const SpiPacket *txPkt, SpiPacket *rxPkt) {
    const uint8 *tx = (const uint8 *)txPkt;
    uint8       *rx = (uint8 *)rxPkt;

    Spi_CS_Assert();

    for (uint8 i = 0; i < SPI_PACKET_SIZE; i++) {
        /* Wait for TX buffer empty */
        uint32 timeout = 1000000UL;
        while (!(SPI1->SR & SPI_SR_TXE) && --timeout);
        if (timeout == 0) { Spi_CS_Deassert(); return SPI_NOK; }

        SPI1->DR = tx[i];

        /* Wait for RX buffer not-empty (byte transferred) */
        timeout = 1000000UL;
        while (!(SPI1->SR & SPI_SR_RXNE) && --timeout);
        if (timeout == 0) { Spi_CS_Deassert(); return SPI_NOK; }

        rx[i] = (uint8)SPI1->DR;
    }

    /* Wait until not busy */
    while (SPI1->SR & SPI_SR_BSY);
    Spi_CS_Deassert();

    return Spi_ValidPacket(rxPkt) ? SPI_OK : SPI_NOK;
}

/* -----------------------------------------------------------------------
 * Slave: pre-load the TX buffer so the first byte is ready before Master clocks
 * ----------------------------------------------------------------------- */
void Spi_SlavePreload(const SpiPacket *txPkt) {
    /* Enter critical section */
    __disable_irq();
    const uint8 *src = (const uint8 *)txPkt;
    for (uint8 i = 0; i < SPI_PACKET_SIZE; i++) {
        g_slave_tx_buf[i] = src[i];
    }
    g_slave_tx_idx = 0;
    /* Pre-stuff first byte into DR */
    SPI1->DR = g_slave_tx_buf[0];
    SPI1->CR2 |= SPI_CR2_TXEIE;
    __enable_irq();
}

/* -----------------------------------------------------------------------
 * Slave: poll from main loop – returns SPI_OK + fills rxPkt if frame ready
 * ----------------------------------------------------------------------- */
uint8 Spi_SlaveGetRx(SpiPacket *rxPkt) {
    if (!g_slave_rx_ready) return SPI_NOK;

    __disable_irq();
    uint8 *dst = (uint8 *)rxPkt;
    for (uint8 i = 0; i < SPI_PACKET_SIZE; i++) {
        dst[i] = g_slave_rx_buf[i];
    }
    g_slave_rx_ready = 0;
    __enable_irq();

    return Spi_ValidPacket(rxPkt) ? SPI_OK : SPI_NOK;
}

/* -----------------------------------------------------------------------
 * SPI1 ISR  –  Slave receive + transmit handler
 * ----------------------------------------------------------------------- */
void SPI1_IRQHandler(void) {
    /* ── RX: byte received from Master ─────────────────────────────── */
    if (SPI1->SR & SPI_SR_RXNE) {
        uint8 byte = (uint8)SPI1->DR;   /* reading DR clears RXNE */

        if (g_slave_rx_idx < SPI_PACKET_SIZE) {
            g_slave_rx_buf[g_slave_rx_idx++] = byte;
        }

        if (g_slave_rx_idx >= SPI_PACKET_SIZE) {
            g_slave_rx_idx   = 0;
            g_slave_rx_ready = 1;
        }
    }

    /* ── TX: Master wants next byte ─────────────────────────────────── */
    if (SPI1->SR & SPI_SR_TXE) {
        g_slave_tx_idx++;
        if (g_slave_tx_idx < SPI_PACKET_SIZE) {
            SPI1->DR = g_slave_tx_buf[g_slave_tx_idx];
        } else {
            /* Disable TXE interrupt until next Spi_SlavePreload call */
            SPI1->CR2 &= ~SPI_CR2_TXEIE;
        }
    }
}
