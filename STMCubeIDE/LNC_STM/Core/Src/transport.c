#include "transport.h"
#include "main.h"
#include <stdint.h>
#include "encoder.h"

/* External handles */
extern UART_HandleTypeDef huart2;
extern int loss_percentage;

/* ================= DMA TX BUFFER ================= */
static uint8_t tx_frame[257];
volatile uint8_t tx_busy = 0;

/* ================= RNG ================= */
static uint16_t lfsr = 0xBEEF;

static uint8_t rand8(void)
{
    lfsr ^= (lfsr << 5);
    lfsr ^= (lfsr >> 7);
    lfsr ^= (lfsr << 3);
    return (uint8_t)(lfsr & 0xFF);
}

/*
 * Frame format:
 * [0] 0x7E
 * [1] length
 * [2..] payload
 * [end] crc8
 */

static uint8_t crc8(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0x00;

    for (uint16_t i = 0; i < len; i++)
    {
        crc ^= data[i];

        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc & 0x80)
                crc = (crc << 1) ^ 0x07;
            else
                crc <<= 1;
        }
    }

    return crc;
}

uint8_t transport_send_packet(uint8_t *data, uint16_t len)
{
	static uint8_t seeded = 0;

	if (!seeded)
	{
	    uint32_t seed = HAL_GetTick();

	    lfsr ^= (uint16_t)seed;
	    lfsr ^= (uint16_t)(seed >> 16);

	    lfsr ^= (lfsr << 5);
	    lfsr ^= (lfsr >> 7);

	    seeded = 1;
	}
    /* ================= SAFETY ================= */
    if (len == 0 || len > TRANSPORT_MAX_PAYLOAD)
        return 0;

#ifdef DEBUG
    if (len != ENCODED_PACKET_SIZE)
        return 0;
#endif

    /* ================= LOSS ================= */
    uint16_t threshold = (uint16_t)((loss_percentage * 256) / 100);

    if ((uint16_t)rand8() < threshold)
        return 0;

    /* ================= DMA BUSY ================= */
    while (tx_busy);
    //return 0;

    /* ================= BUILD FRAME ================= */
    tx_frame[0] = 0x7E;
    tx_frame[1] = (uint8_t)len;

    /* copy payload */
    for (uint16_t i = 0; i < len; i++)
    {
        tx_frame[2 + i] = data[i];
    }

    /* compute CRC over payload ONLY */
    uint8_t crc = crc8(data, len);

    /* append CRC */
    tx_frame[2 + len] = crc;

    /* ================= SEND ================= */
    tx_busy = 1;

    if (HAL_UART_Transmit_DMA(&huart2, tx_frame, 2 + len + 1) != HAL_OK)
    {
        tx_busy = 0;
        return 0;
    }

    return 1;
}
