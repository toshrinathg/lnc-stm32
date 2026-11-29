#ifndef INC_ENCODER_H_
#define INC_ENCODER_H_

#include <stdint.h>

/* ================= RLNC PARAMETERS ================= */

#define RLNC_K 6
#define RLNC_N 12
#define PACKET_SIZE 8

/* Packet structure:
 * [gen_id][packet_id][coeffs(RLNC_K)][coded_data(PACKET_SIZE)]
 */
#define RLNC_HEADER_SIZE (1 + 1 + RLNC_K)
#define ENCODED_PACKET_SIZE (RLNC_HEADER_SIZE + PACKET_SIZE)

/* ================= LIMITS ================= */

#define MAX_GENERATION_ID 255
#define MAX_PACKET_ID     RLNC_N

/* ================= SAFETY CHECKS ================= */

#if (RLNC_N <= RLNC_K)
#error "RLNC_N must be greater than RLNC_K for redundancy"
#endif

#if (RLNC_K == 0)
#error "RLNC_K must be > 0"
#endif

#if (PACKET_SIZE == 0)
#error "PACKET_SIZE must be > 0"
#endif

#if (ENCODED_PACKET_SIZE > 254)
#error "Encoded packet exceeds transport capacity"
#endif

/* ================= PUBLIC API ================= */

void encoder_init(void);

/* Load K source packets (each of size PACKET_SIZE) */
void encoder_load_source(const uint8_t data[RLNC_K][PACKET_SIZE]);

/* Start new generation (returns 1 if OK, 0 if not ready) */
uint8_t encoder_start_generation(uint8_t gen_id);

/* Get next encoded packet
 * Returns:
 * 0 → no more packets
 * >0 → length of packet (ENCODED_PACKET_SIZE)
 */
uint8_t encoder_get_next_packet(uint8_t *buffer);

#endif /* INC_ENCODER_H_ */
