#include "remote_head_md9600.h"
#include "md9600.h"
#include "pins.h"
#include "hal_time.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include "config.h"

#define REMOTE_RX_BUF_SIZE	6u	// 2 x 3-byte frames (half-transfer + transfer-complete)
#define REMOTE_TX_BUF_SIZE	2048u
#define REMOTE_DMA_IRQ_PRIO	6	// <= RTOS max syscall level (5); no RTOS calls in ISR

static bool active;
static volatile uint16_t rh_keys;
static volatile uint8_t rh_ptt;
static volatile int32_t rh_rotary;
static volatile uint8_t rh_mic_row = 5;
static volatile uint8_t rh_mic_col = 4;

static uint8_t rx_buf[REMOTE_RX_BUF_SIZE];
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
		// Optional: forward b1 (and b2 if > 0) to your GPS NMEA ring buffer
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

void DMA1_Stream1_IRQHandler(void)
{
	uint32_t lisr = DMA1->LISR;
	if (lisr & DMA_LISR_HTIF1) {
		DMA1->LIFCR = DMA_LIFCR_CHTIF1;
		process_rx_frame(rx_buf[0], rx_buf[1], rx_buf[2]);
	}
	if (lisr & DMA_LISR_TCIF1) {
		DMA1->LIFCR = DMA_LIFCR_CTCIF1;
		process_rx_frame(rx_buf[3], rx_buf[4], rx_buf[5]);
	}
	if (lisr & (DMA_LISR_TEIF1 | DMA_LISR_DMEIF1 | DMA_LISR_FEIF1)) {
		DMA1->LIFCR = DMA_LIFCR_CTEIF1 | DMA_LIFCR_CDMEIF1 | DMA_LIFCR_CFEIF1;
	}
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
	// Ensure K4 has its pull-up enabled before sampling
	stm32_pin_in(GPIOD, PIN_MASK(PIN_KEY_K4), GPIO_PULLUP);
	hal_delay_us(10);
	if (PIN_READ(PIN_KEY_K4)) {
		return false;	// K4 high = local front panel
	}
	active = true;

	// Mux PB10 (USART3_TX) and PB11 (USART3_RX) to AF7
	stm32_pin_af(GPIOB, PIN_MASK(PIN_ENC_A) | PIN_MASK(PIN_ENC_B),
		     GPIO_AF7_USART3, false, GPIO_NOPULL);

	RCC->APB1ENR |= RCC_APB1ENR_USART3EN;
	RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
	(void)RCC->AHB1ENR;

	// USART3: 250,000 baud on 36 MHz APB1 -> BRR = 36,000,000 / 250,000 = 144 (0x90)
	USART3->CR1 = 0;
	USART3->BRR = 36000000u / 250000u;
	USART3->CR2 = 0;
	USART3->CR3 = USART_CR3_DMAR | USART_CR3_DMAT;
	USART3->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;

	// DMA1 Stream 1, Channel 4: USART3_RX, circular 6-byte double buffer
	DMA1_Stream1->CR = 0;
	while (DMA1_Stream1->CR & DMA_SxCR_EN) {
	}
	DMA1->LIFCR = DMA_LIFCR_CTCIF1 | DMA_LIFCR_CHTIF1 | DMA_LIFCR_CTEIF1 |
		      DMA_LIFCR_CDMEIF1 | DMA_LIFCR_CFEIF1;
	DMA1_Stream1->PAR = (uint32_t)&USART3->DR;
	DMA1_Stream1->M0AR = (uint32_t)rx_buf;
	DMA1_Stream1->NDTR = REMOTE_RX_BUF_SIZE;
	DMA1_Stream1->FCR = 0;
	DMA1_Stream1->CR = (4u << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MINC |
			   DMA_SxCR_CIRC | DMA_SxCR_HTIE | DMA_SxCR_TCIE | DMA_SxCR_EN;

	// DMA1 Stream 3, Channel 4: USART3_TX, normal mode
	DMA1_Stream3->CR = 0;
	while (DMA1_Stream3->CR & DMA_SxCR_EN) {
	}
	DMA1_Stream3->PAR = (uint32_t)&USART3->DR;
	DMA1_Stream3->FCR = 0;
	DMA1_Stream3->CR = (4u << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_DIR_0 |
			   DMA_SxCR_MINC | DMA_SxCR_TCIE;

	HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, REMOTE_DMA_IRQ_PRIO, 0);
	HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
	HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, REMOTE_DMA_IRQ_PRIO, 0);
	HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);

	hal_delay_ms(100);	// allow initial key state packet to arrive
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
	__disable_irq();
	int32_t d = rh_rotary;
	rh_rotary = 0;
	__enable_irq();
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
		*row = 4u - r;	// OpenGD77 / head rows are inverted relative to mic_map[]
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
	hal_delay_ms(10);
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
