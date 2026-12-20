#ifndef MD9600_REMOTE_HEAD_H
#define MD9600_REMOTE_HEAD_H

#include <stdbool.h>
#include <stdint.h>

// Call after PIN_KEY_K4 is configured as input pull-up and rows K0-K3 are idle high.
// If K4 is pulled low, activates USART3 (PB10/PB11) + DMA1 and returns true.
bool md9600_remote_head_detect_init(void);
bool md9600_remote_head_active(void);

// Input state (updated from DMA1_Stream1 RX ISR)
uint16_t md9600_remote_head_keys(void);
bool md9600_remote_head_ptt(void);
int8_t md9600_remote_head_encoder_take(void);
bool md9600_remote_head_mic_rowcol(uint8_t *row, uint8_t *col);

// Display / control TX (DMA1_Stream3)
void md9600_remote_head_tx_begin(void);
void md9600_remote_head_tx_cmd(uint8_t cmd);
void md9600_remote_head_tx_data(const uint8_t *data, uint32_t len);
void md9600_remote_head_tx_end(void);
void md9600_remote_head_set_backlight(uint8_t percent);
void md9600_remote_head_power_down(void);
void md9600_remote_head_gps_power(bool on);
void md9600_remote_head_gps_enable(bool on);
void md9600_remote_head_poll_rx(void);

#endif
