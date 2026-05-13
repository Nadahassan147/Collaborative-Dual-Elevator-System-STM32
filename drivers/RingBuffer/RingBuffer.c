/*
 * RingBuffer.c  –  Generic circular (ring) buffer driver
 *
 * Design notes:
 *   - Buffer size RB_SIZE is 256 (power of two).
 *     Modulo is replaced by a bitmask: (index & (RB_SIZE - 1))
 *     which compiles to a single AND instruction — no division.
 *
 *   - writeIndex / readIndex / count are volatile because this buffer
 *     is shared between ISRs (producer) and the main loop (consumer).
 *     The caller is responsible for entering a critical section when
 *     atomicity of multi-field updates is required (e.g. Enqueue from
 *     an ISR while the main loop calls Available).
 *
 *   - count is kept as a separate field (rather than deriving it from
 *     writeIndex - readIndex) so that RB_IsFull and RB_IsEmpty are
 *     unambiguous even when both indices are equal.
 *
 *   - RB_Peek returns 0x00 on an empty buffer — callers must check
 *     RB_IsEmpty() first if 0x00 is a valid data byte.
 */

#include "RingBuffer.h"

/* Internal bitmask — works because RB_SIZE is a power of two */
#define RB_MASK  (RB_SIZE - 1U)

/* -----------------------------------------------------------------------
 * RB_Init
 * Reset all indices and count. Safe to call at any time (e.g. on error
 * recovery), but do so inside a critical section if the buffer is live.
 * ----------------------------------------------------------------------- */
void RB_Init(RingBufferType *rb)
{
    rb->writeIndex = 0U;
    rb->readIndex  = 0U;
    rb->count      = 0U;
}

/* -----------------------------------------------------------------------
 * RB_Enqueue
 * Write one byte to the tail of the buffer.
 * Returns TRUE  on success.
 * Returns FALSE if the buffer is full — the byte is silently dropped.
 * ----------------------------------------------------------------------- */
boolean RB_Enqueue(RingBufferType *rb, uint8 byte)
{
    if (rb->count >= RB_SIZE)
    {
        return FALSE;   /* full – byte dropped */
    }

    rb->buffer[rb->writeIndex & RB_MASK] = byte;
    rb->writeIndex++;
    rb->count++;

    return TRUE;
}

/* -----------------------------------------------------------------------
 * RB_Dequeue
 * Read and remove one byte from the head of the buffer.
 * Returns TRUE  and fills *byte on success.
 * Returns FALSE if the buffer is empty — *byte is left unchanged.
 * ----------------------------------------------------------------------- */
boolean RB_Dequeue(RingBufferType *rb, uint8 *byte)
{
    if (rb->count == 0U)
    {
        return FALSE;   /* empty */
    }

    *byte = rb->buffer[rb->readIndex & RB_MASK];
    rb->readIndex++;
    rb->count--;

    return TRUE;
}

/* -----------------------------------------------------------------------
 * RB_Peek
 * Read the byte at the head WITHOUT removing it.
 * Returns 0x00 if the buffer is empty (caller should check RB_IsEmpty).
 * ----------------------------------------------------------------------- */
uint8 RB_Peek(const RingBufferType *rb)
{
    if (rb->count == 0U)
    {
        return 0x00U;
    }

    return rb->buffer[rb->readIndex & RB_MASK];
}

/* -----------------------------------------------------------------------
 * RB_IsEmpty
 * Returns TRUE if no bytes are available to read.
 * ----------------------------------------------------------------------- */
boolean RB_IsEmpty(const RingBufferType *rb)
{
    return (rb->count == 0U) ? TRUE : FALSE;
}

/* -----------------------------------------------------------------------
 * RB_IsFull
 * Returns TRUE if no space remains for new bytes.
 * ----------------------------------------------------------------------- */
boolean RB_IsFull(const RingBufferType *rb)
{
    return (rb->count >= RB_SIZE) ? TRUE : FALSE;
}

/* -----------------------------------------------------------------------
 * RB_Available
 * Returns the number of bytes currently stored (ready to read).
 * ----------------------------------------------------------------------- */
uint32 RB_Available(const RingBufferType *rb)
{
    return rb->count;
}

/* -----------------------------------------------------------------------
 * RB_Flush
 * Discard all data. Safe to call from the main loop; call inside a
 * critical section if an ISR producer is active.
 * ----------------------------------------------------------------------- */
void RB_Flush(RingBufferType *rb)
{
    rb->writeIndex = 0U;
    rb->readIndex  = 0U;
    rb->count      = 0U;
}
