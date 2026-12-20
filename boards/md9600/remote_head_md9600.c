// SPDX-License-Identifier: MIT
// G4EML OpenMD9600 remote head driver for TYT MD-9600 (USART3 on PB10/PB11, 250000 8N1)
#include "remote_head_md9600.h"
#include "config.h"
#include "md9600.h"
#include "pins.h"
#include "hal_time.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

#define REMOTE_TX_BUF_SIZE	2048u
#define REMOTE_DMA_IRQ_PRIO	6	// <= RTOS max syscall level (5); no RTOS calls in ISR

static bool active;
static volatile uint16_t rh_keys;
static volatile uint8_t rh_ptt;
static volatile int32_t rh_rotary;
static volatile uint8_t rh_mic_row = 5;
static volatile uint8_t rh_mic_col = 4;

static uint8_t rx_state;
static uint8_t rx_cmd;
static uint8_t rx_b1;

static uint8_t tx_buf[REMOTE_TX_BUF_SIZE];
static uint32_t tx_len;
static volatile bool tx_busy;
static uint8_t last_backlight = 255;

static void tx_wait(void)
{
	while (tx_busy) {
		if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
			vTaskDelay(1);
		}
	}
}

static void tx_start(uint32_t len)
{
	if (len == 0) {
		return;
	}
	tx_busy = true;
	DMA1_Stream3->CR &= ~DMA_SxCR_EN;
	while (DMA1_Stream3->CR & DMA_SxCR_EN) {
	}
	DMA1->LIFCR = DMA_LIFCR_CTCIF3 | DMA_LIFCR_CHTIF3 | DMA_LIFCR_CTEIF3 |
		      DMA_LIFCR_CDMEIF3 | DMA_LIFCR_CFEIF3;
	DMA1_Stream3->M0AR = (uint32_t)tx_buf;
	DMA1_Stream3->NDTR = len;
	USART3->SR &= ~USART_SR_TC;
	DMA1_Stream3->CR |= DMA_SxCR_EN;
}

static void process_rx_frame(uint8_t cmd, uint8_t b1, uint8_t b2)
{
	switch (cmd) {
	case 'K':
		rh_ptt = (b1 & 0x80u) ? 1u : 0u;
		if (b1 & 0x40u) {
			rh_rotary++;
		}
		if (b1 & 0x20u) {
			rh_rotary--;
		}
		rh_keys = ((uint16_t)(b1 & 0x1Fu) << 8) | b2;
		break;
	case 'M':
		rh_mic_row = b1;
		rh_mic_col = b2;
		break;
	case 'G':
#if CONFIG_GPS
		md9600_gps_remote_byte(b1);
		if (b2 > 0) {
			md9600_gps_remote_byte(b2);
		}
#endif
		break;
	default:
		break;
	}
}

static void rx_feed_byte(uint8_t b)
{
	if (rx_state == 0) {
		if (b == 'K' || b == 'M' || b == 'G') {
			rx_cmd = b;
			rx_state = 1;
		}
	} else if (rx_state == 1) {
		rx_b1 = b;
		rx_state = 2;
	} else {
		process_rx_frame(rx_cmd, rx_b1, b);
		rx_state = 0;
	}
}

void md9600_remote_head_poll_rx(void)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();

	uint32_t sr = USART3->SR;
	while (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
		uint8_t b = (uint8_t)USART3->DR;
		if ((sr & USART_SR_RXNE) && !(sr & USART_SR_FE)) {
			rx_feed_byte(b);
		}
		sr = USART3->SR;
	}

	if (!primask) {
		__enable_irq();
	}
}

void USART3_IRQHandler(void)
{
	md9600_remote_head_poll_rx();
}

void DMA1_Stream3_IRQHandler(void)
{
	uint32_t lisr = DMA1->LISR;
	if (lisr & DMA_LISR_TCIF3) {
		DMA1->LIFCR = DMA_LIFCR_CTCIF3;
		DMA1_Stream3->CR &= ~DMA_SxCR_EN;
		tx_busy = false;
	}
	if (lisr & (DMA_LISR_TEIF3 | DMA_LISR_DMEIF3 | DMA_LISR_FEIF3)) {
		DMA1->LIFCR = DMA_LIFCR_CTEIF3 | DMA_LIFCR_CDMEIF3 | DMA_LIFCR_CFEIF3;
		DMA1_Stream3->CR &= ~DMA_SxCR_EN;
		tx_busy = false;
	}
}

bool md9600_remote_head_detect_init(void)
{
	if (active) {
		return true;
	}

	// Ensure K4 pull-up is active before sampling (K4 low = remote head attached)
	stm32_pin_in(GPIOD, PIN_MASK(PIN_KEY_K4), GPIO_PULLUP);
	hal_delay_us(10);
	if (PIN_READ(PIN_KEY_K4)) {
		return false;
	}
	active = true;

	// Mux PB10 (USART3_TX) and PB11 (USART3_RX) to AF7
	stm32_pin_af(GPIOB, PIN_MASK(PIN_ENC_A) | PIN_MASK(PIN_ENC_B),
		     GPIO_AF7_USART3, false, GPIO_NOPULL);

	RCC->APB1ENR |= RCC_APB1ENR_USART3EN;
	RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
	(void)RCC->AHB1ENR;

	// USART3: 250,000 baud on 36 MHz APB1 -> BRR = 144 (0x90)
	USART3->CR1 = 0;
	USART3->BRR = 36000000u / 250000u;
	USART3->CR2 = 0;
	USART3->CR3 = USART_CR3_DMAT;	// TX via DMA1_Stream3; RX via RXNE interrupt/poll
	(void)USART3->SR;
	(void)USART3->DR;
	rx_state = 0;
	USART3->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

	// DMA1 Stream 3, Channel 4: USART3_TX, normal mode
	DMA1_Stream3->CR = 0;
	while (DMA1_Stream3->CR & DMA_SxCR_EN) {
	}
	DMA1->LIFCR = DMA_LIFCR_CTCIF3 | DMA_LIFCR_CHTIF3 | DMA_LIFCR_CTEIF3 |
		      DMA_LIFCR_CDMEIF3 | DMA_LIFCR_CFEIF3;
	DMA1_Stream3->PAR = (uint32_t)&USART3->DR;
	DMA1_Stream3->FCR = 0;
	DMA1_Stream3->CR = (4u << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_DIR_0 |
			   DMA_SxCR_MINC | DMA_SxCR_TCIE;

	HAL_NVIC_SetPriority(USART3_IRQn, REMOTE_DMA_IRQ_PRIO, 0);
	HAL_NVIC_EnableIRQ(USART3_IRQn);
	HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, REMOTE_DMA_IRQ_PRIO, 0);
	HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);

	// Wait 100 ms for initial key state packet (safe in board_early_init before SysTick/RTOS)
	for (uint32_t i = 0; i < 100u; i++) {
		IWDG->KR = 0xAAAAu;
		md9600_remote_head_poll_rx();
		hal_delay_us(1000);
	}
	return true;
}

bool md9600_remote_head_active(void)
{
	return active;
}

uint16_t md9600_remote_head_keys(void)
{
	return rh_keys;
}

bool md9600_remote_head_ptt(void)
{
	return rh_ptt != 0;
}

int8_t md9600_remote_head_encoder_take(void)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	int32_t d = rh_rotary;
	rh_rotary = 0;
	if (!primask) {
		__enable_irq();
	}
	if (d > 127) {
		return 127;
	}
	if (d < -128) {
		return -128;
	}
	return (int8_t)d;
}

bool md9600_remote_head_mic_rowcol(uint8_t *row, uint8_t *col)
{
	uint8_t r = rh_mic_row;
	uint8_t c = rh_mic_col;
	if (r < 5 && c < 4) {
		*row = 4u - r;	// Remote head rows are inverted relative to mic_map[]
		*col = c;
		return true;
	}
	return false;
}

void md9600_remote_head_tx_begin(void)
{
	tx_wait();
	tx_len = 0;
}

void md9600_remote_head_tx_cmd(uint8_t cmd)
{
	if (tx_len + 2u <= REMOTE_TX_BUF_SIZE) {
		tx_buf[tx_len++] = 'C';
		tx_buf[tx_len++] = cmd;
	}
}

void md9600_remote_head_tx_data(const uint8_t *data, uint32_t len)
{
	while (len > 0) {
		uint32_t chunk = len > 255u ? 255u : len;
		if (tx_len + 2u + chunk > REMOTE_TX_BUF_SIZE) {
			break;
		}
		tx_buf[tx_len++] = 'D';
		tx_buf[tx_len++] = (uint8_t)chunk;
		memcpy(&tx_buf[tx_len], data, chunk);
		tx_len += chunk;
		data += chunk;
		len -= chunk;
	}
}

void md9600_remote_head_tx_end(void)
{
	tx_start(tx_len);
}

static void tx_cmd2(uint8_t cmd, uint8_t val)
{
	tx_wait();
	tx_buf[0] = cmd;
	tx_buf[1] = val;
	tx_start(2);
}

void md9600_remote_head_set_backlight(uint8_t percent)
{
	if (percent == last_backlight) {
		return;
	}
	last_backlight = percent;
	uint8_t pwm = (percent == 0) ? 0u : (percent >= 100 ? 255u : (uint8_t)((percent * 255u) / 100u));
	tx_cmd2('B', pwm);
}

void md9600_remote_head_power_down(void)
{
	if (!active) {
		return;
	}
	tx_cmd2('O', 0);
	tx_wait();
	for (uint32_t i = 0; i < 10u; i++) {
		hal_delay_us(1000);
	}
}

void md9600_remote_head_gps_power(bool on)
{
	if (active) {
		tx_cmd2('P', on ? 1u : 0u);
	}
}

void md9600_remote_head_gps_enable(bool on)
{
	if (active) {
		tx_cmd2('G', on ? 1u : 0u);
	}
}
