/*
 * serial_driver.h - Serial transport + packet framing
 *
 * Set USE_BAREMETAL_SERIAL to 0 to use Arduino Serial (easy debug).
 * Set USE_BAREMETAL_SERIAL to 1 to use bare-metal USART0 + circular buffers.
 */

#pragma once

#include <Arduino.h>
#include <avr/interrupt.h>
#include <string.h>
#include "packets.h"

// Default: Arduino Serial for easy debugging. Change to 1 for bare-metal.
#define USE_BAREMETAL_SERIAL 0

// =============================================================
// Circular TX/RX buffers (bare-metal path)
// =============================================================

#define TX_BUFFER_SIZE  128
#define TX_BUFFER_MASK  (TX_BUFFER_SIZE - 1)
#define RX_BUFFER_SIZE  256
#define RX_BUFFER_MASK  (RX_BUFFER_SIZE - 1)

#if USE_BAREMETAL_SERIAL

volatile uint8_t tx_buf[TX_BUFFER_SIZE];
volatile uint8_t tx_head = 0, tx_tail = 0;

volatile uint8_t rx_buf[RX_BUFFER_SIZE];
volatile uint8_t rx_head = 0, rx_tail = 0;

void usartInit(uint16_t ubrr) {
    UBRR0H = (uint8_t)(ubrr >> 8);
    UBRR0L = (uint8_t)(ubrr);
    UCSR0B = (1 << TXEN0) | (1 << RXEN0) | (1 << RXCIE0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

bool txEnqueue(const uint8_t *data, uint8_t len) {
    uint8_t freeSpace = (tx_tail - tx_head - 1) & TX_BUFFER_MASK;
    if (freeSpace < len) return false;
    for (uint8_t i = 0; i < len; i++) {
        tx_buf[tx_head] = data[i];
        tx_head = (tx_head + 1) & TX_BUFFER_MASK;
    }
    UCSR0B |= (1 << UDRIE0);
    return true;
}

ISR(USART0_UDRE_vect) {
    if (tx_head == tx_tail) {
        UCSR0B &= ~(1 << UDRIE0);
    } else {
        UDR0 = tx_buf[tx_tail];
        tx_tail = (tx_tail + 1) & TX_BUFFER_MASK;
    }
}

bool rxDequeue(uint8_t *data, uint8_t len) {
    uint8_t available = (rx_head - rx_tail) & RX_BUFFER_MASK;
    if (available < len) return false;
    for (uint8_t i = 0; i < len; i++) {
        data[i] = rx_buf[rx_tail];
        rx_tail = (rx_tail + 1) & RX_BUFFER_MASK;
    }
    return true;
}

ISR(USART0_RX_vect) {
    uint8_t received = UDR0;
    uint8_t nextHead = (rx_head + 1) & RX_BUFFER_MASK;
    if (nextHead != rx_tail) {
        rx_buf[rx_head] = received;
        rx_head = nextHead;
    }
}

#else
// Arduino Serial path
void usartInit(uint16_t ubrr) {
    (void)ubrr;
    Serial.begin(9600);
}
#endif

// =============================================================
// Framing: 0xDEAD magic + XOR checksum
// =============================================================

static uint8_t computeChecksum(const uint8_t *data, uint8_t len) {
    uint8_t cs = 0;
    for (uint8_t i = 0; i < len; i++) cs ^= data[i];
    return cs;
}

static void sendFrame(const TPacket *pkt) {
    uint8_t frame[FRAME_SIZE];
    frame[0] = MAGIC_HI;
    frame[1] = MAGIC_LO;
    memcpy(&frame[2], pkt, TPACKET_SIZE);
    frame[2 + TPACKET_SIZE] = computeChecksum((const uint8_t *)pkt, TPACKET_SIZE);

#if USE_BAREMETAL_SERIAL
    while (!txEnqueue(frame, FRAME_SIZE)) ;
#else
    Serial.write(frame, FRAME_SIZE);
    Serial.flush();
#endif
}

static bool receiveFrame(TPacket *pkt) {
#if USE_BAREMETAL_SERIAL
    while (((rx_head - rx_tail) & RX_BUFFER_MASK) >= FRAME_SIZE) {
        uint8_t hi = rx_buf[rx_tail];
        uint8_t lo = rx_buf[(rx_tail + 1) & RX_BUFFER_MASK];
        if (hi == MAGIC_HI && lo == MAGIC_LO) {
            uint8_t frame[FRAME_SIZE];
            for (uint8_t i = 0; i < FRAME_SIZE; i++)
                frame[i] = rx_buf[(rx_tail + i) & RX_BUFFER_MASK];
            uint8_t expected = computeChecksum(&frame[2], TPACKET_SIZE);
            if (frame[FRAME_SIZE - 1] == expected) {
                memcpy(pkt, &frame[2], TPACKET_SIZE);
                rx_tail = (rx_tail + FRAME_SIZE) & RX_BUFFER_MASK;
                return true;
            }
        }
        rx_tail = (rx_tail + 1) & RX_BUFFER_MASK;
    }
    return false;
#else
    static uint8_t rx_buf[FRAME_SIZE * 2];
    static uint16_t rx_len = 0;

    while (Serial.available() > 0) {
        if (rx_len == sizeof(rx_buf)) {
            memmove(rx_buf, rx_buf + 1, rx_len - 1);
            rx_len--;
        }
        rx_buf[rx_len++] = (uint8_t)Serial.read();
    }

    while (rx_len >= FRAME_SIZE) {
        if (rx_buf[0] == MAGIC_HI && rx_buf[1] == MAGIC_LO) {
            uint8_t expected = computeChecksum(&rx_buf[2], TPACKET_SIZE);
            if (rx_buf[FRAME_SIZE - 1] == expected) {
                memcpy(pkt, &rx_buf[2], TPACKET_SIZE);
                memmove(rx_buf, rx_buf + FRAME_SIZE, rx_len - FRAME_SIZE);
                rx_len -= FRAME_SIZE;
                return true;
            }
        }
        memmove(rx_buf, rx_buf + 1, rx_len - 1);
        rx_len--;
    }
    return false;
#endif
}
