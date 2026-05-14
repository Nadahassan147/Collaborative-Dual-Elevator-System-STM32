#ifndef SPI_H
#define SPI_H

#include "Std_Types.h"

/* -----------------------------------------------------------------------
 * SPI IPC Packet Definition (8 bytes, Full-Duplex)
 *
 *  Byte 0 : Header  = 0xA5
 *  Byte 1 : State   (ElevatorState enum value)
 *  Byte 2 : Current Floor  (1-4)
 *  Byte 3 : Target Floor   (1-4, 0 = none)
 *  Byte 4 : Direction      (0=IDLE, 1=UP, 2=DOWN)
 *  Byte 5 : Emergency flag (0 or 1)
 *  Byte 6 : Reserved / future use
 *  Byte 7 : Checksum = XOR of bytes 0..6
 * ----------------------------------------------------------------------- */
#define SPI_PACKET_SIZE     8U
#define SPI_PACKET_HEADER   0xA5U

typedef struct {
    uint8 header;       /* 0xA5 */
    uint8 state;        /* ElevatorState */
    uint8 currentFloor;
    uint8 targetFloor;  /* 0 = no target */
    uint8 direction;    /* 0=IDLE, 1=UP, 2=DOWN */
    uint8 emergency;
    uint8 reserved;
    uint8 checksum;     /* XOR[0..6] */
} SpiPacket;

/* Master or Slave */
#define SPI_SLAVE           0
#define SPI_MASTER          1

/* Clock Polarity */
#define SPI_IDLE_LOW        0
#define SPI_IDLE_HIGH       1

/* Clock Phase */
#define SPI_SAMPLE_FIRST_TRANSITION  0
#define SPI_SAMPLE_SECOND_TRANSITION 1

#define SPI_OK              0U
#define SPI_NOK             1U
#define SPI_TIMEOUT_MS      100U   /* ms before declaring comm fault */

/* -----------------------------------------------------------------------
 * Low-level init (keep existing signature unchanged)
 * ----------------------------------------------------------------------- */
void Spi1_Init(uint8 MasterSlave, uint8 ClkPol, uint8 ClkPhase);

/* -----------------------------------------------------------------------
 * Packet-level API
 * Spi_BuildPacket  : fill all fields + compute checksum
 * Spi_ValidPacket  : verify header + checksum
 * Spi_MasterExchange : Master drives 8-byte full-duplex transfer
 * Spi_SlavePreload   : Slave pre-loads TX register before Master clocks
 * Spi_SlaveGetRx     : Slave retrieves the received packet (ISR-filled)
 * ----------------------------------------------------------------------- */
void  Spi_BuildPacket(SpiPacket *pkt, uint8 state, uint8 floor,
                      uint8 target, uint8 dir, uint8 emergency);
uint8 Spi_ValidPacket(const SpiPacket *pkt);

/* Master: sends txPkt, fills rxPkt; returns SPI_OK or SPI_NOK */
uint8 Spi_MasterExchange(const SpiPacket *txPkt, SpiPacket *rxPkt);

/* Slave: call once at startup and after every received packet */
void  Spi_SlavePreload(const SpiPacket *txPkt);

/* Slave: call in main loop; returns SPI_OK + fills rxPkt when new data ready */
uint8 Spi_SlaveGetRx(SpiPacket *rxPkt);

/* CS pin helpers (PA4 used as software CS by Master) */
void  Spi_CS_Assert(void);
void  Spi_CS_Deassert(void);

uint8 Spi1_TransmitReceiveByte(uint8 data, uint8 *rxByte);


#endif /* SPI_H */
