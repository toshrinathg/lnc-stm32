#include "encoder.h"
#include <stdint.h>

/* ================= GF(256) ================= */

#define PRIMITIVE_POLY 0x11D

static uint8_t gf_exp[512];
static uint8_t gf_log[256];
static uint8_t gf_initialized = 0;

/* ================= STORAGE ================= */

static uint8_t source[RLNC_K][PACKET_SIZE];
static uint8_t coeff_row[RLNC_K];
static uint8_t coded[PACKET_SIZE];

static uint8_t current_packet = 0;
static uint8_t current_gen = 0;
static uint8_t ready = 0;

/* ================= RNG (LFSR) ================= */

static uint16_t lfsr = 0xACE1;

static uint8_t rand8(void)
{
    lfsr ^= lfsr << 7;
    lfsr ^= lfsr >> 9;
    lfsr ^= lfsr << 8;
    return (uint8_t)(lfsr & 0xFF);
}

/* ================= GF INIT ================= */

static void gf_init(void)
{
    uint16_t x = 1;

    for (int i = 0; i < 255; i++)
    {
        gf_exp[i] = (uint8_t)x;
        gf_log[x]  = (uint8_t)i;

        x <<= 1;
        if (x & 0x100)
            x ^= PRIMITIVE_POLY;
    }

    /* Duplicate table to avoid modular arithmetic in gf_mul */
    for (int i = 255; i < 512; i++)
        gf_exp[i] = gf_exp[i - 255];

    /* gf_log[0] is undefined mathematically; set to 0 to be explicit.
       gf_mul already guards against zero inputs so this is never used. */
    gf_log[0] = 0;
}

static uint8_t gf_mul(uint8_t a, uint8_t b)
{
    if (a == 0 || b == 0)
        return 0;

    return gf_exp[gf_log[a] + gf_log[b]];
}

/* ================= PUBLIC API ================= */

void encoder_init(void)
{
    if (!gf_initialized)
    {
        gf_init();
        gf_initialized = 1;
    }

    /* Seed LFSR using system time */
    uint32_t seed = HAL_GetTick();

    lfsr ^= (uint16_t)seed;
    lfsr ^= (uint16_t)(seed >> 16);

    /* Mix bits to avoid weak seeds */
    lfsr ^= (lfsr << 7);
    lfsr ^= (lfsr >> 9);
}

void encoder_load_source(const uint8_t data[RLNC_K][PACKET_SIZE])
{
    for (int i = 0; i < RLNC_K; i++)
        for (int j = 0; j < PACKET_SIZE; j++)
            source[i][j] = data[i][j];

    ready = 1;
}

uint8_t encoder_start_generation(uint8_t gen_id)
{
    if (!ready)
        return 0;

    current_gen    = gen_id;
    current_packet = 0;
    ready          = 0;

    return 1;
}

uint8_t encoder_get_next_packet(uint8_t *buffer)
{
    if (current_packet >= RLNC_N)
        return 0;

    /* ================= SYSTEMATIC (first K packets) ================= */
    if (current_packet < RLNC_K)
    {
        for (int i = 0; i < RLNC_K; i++)
            coeff_row[i] = (i == current_packet) ? 1 : 0;

        for (int j = 0; j < PACKET_SIZE; j++)
            coded[j] = source[current_packet][j];
    }
    else
    {
        /* ================= RANDOM RLNC (redundant packets) ================= */
        uint8_t all_zero;

        do
        {
            all_zero = 1;

            for (int i = 0; i < RLNC_K; i++)
            {
                coeff_row[i] = rand8();
                if (coeff_row[i] != 0)
                    all_zero = 0;
            }

        } while (all_zero);

        for (int j = 0; j < PACKET_SIZE; j++)
        {
            coded[j] = 0;

            for (int k = 0; k < RLNC_K; k++)
                coded[j] ^= gf_mul(coeff_row[k], source[k][j]);
        }
    }

    /* ================= PACKET FORMAT ================= *
     * [0]        generation ID
     * [1]        packet index
     * [2..2+K-1] coding coefficients
     * [2+K..]    coded payload
     */
    buffer[0] = current_gen;
    buffer[1] = current_packet;

    for (int i = 0; i < RLNC_K; i++)
        buffer[2 + i] = coeff_row[i];

    for (int i = 0; i < PACKET_SIZE; i++)
        buffer[2 + RLNC_K + i] = coded[i];

    current_packet++;

    return ENCODED_PACKET_SIZE;
}
