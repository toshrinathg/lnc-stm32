#ifndef INC_TRANSPORT_H_
#define INC_TRANSPORT_H_

#include <stdint.h>

#define TRANSPORT_MAX_PAYLOAD 254

uint8_t transport_send_packet(uint8_t *data, uint16_t len);

extern volatile uint8_t tx_busy;

#endif

