// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// MD-9600 GPS: an optional module's NMEA on USART1 RX (PA10), detected at run time (docs/spec/hardware-md9600.md 13),
// through the shared STM32 GPS receiver (platform/stm32f4/gps_uart). The module's supply is PA9, which also powers the
// hand mic, so it stays on whatever the GPS setting says while the radio runs (off in standby, power_md9600.c); the
// setting off stops the USART (no power hook). 9600 baud first (8N1, receive only), then the other usual rates: a line
// that stays silent for the first window ends the search, so a radio without a module listens once and turns the UART
// off again.
#include "config.h"
#if CONFIG_GPS
#include "md9600.h"
#include "pins.h"
#include "remote_head_md9600.h"
#include "hal_time.h"
#include "gps_uart/gps_uart.h"
#include "gps/gps_rx/gps_rx.h"
#include "position/position.h"
#include "FreeRTOS.h"
#include "task.h"

#define LISTEN_MS	3000u	// local USART1 rate-hunt window
#define RH_LISTEN_MS	5000u	// remote head GPS probe window

static const uint32_t rates[] = { 9600, 4800, 19200, 38400, 57600, 115200 };

static const stm32_gps_cfg_t gps = {
	.uart = USART1, .irq = USART1_IRQn,
	.rx_port = PIN_PORT(PIN_GPS_RX), .rx_pin = PIN_MASK(PIN_GPS_RX), .rx_af = GPIO_AF7_USART1,
	.rates = rates, .n_rates = sizeof rates / sizeof rates[0], .listen_ms = LISTEN_MS,
};

static gps_rx_t rh_rx;
static volatile bool rh_want_on = true;
static volatile bool rh_running;

void USART1_IRQHandler(void)
{
	stm32_gps_irq();
}

void md9600_gps_remote_byte(uint8_t c)
{
	if (rh_running) {
		gps_rx_byte(&rh_rx, c);
	}
}

static void on_sentence(const char *s, uint8_t len, uint32_t now_ms)
{
	position_nmea(s, len, true, now_ms);
}

static void rh_gps_set(bool on)
{
	if (on == rh_running) {
		return;
	}
	rh_running = on;
	md9600_remote_head_gps_power(on);
	md9600_remote_head_gps_enable(on);
}

static void rh_gps_task(void *arg)
{
	(void)arg;
	gps_rx_init(&rh_rx, xTaskGetTickCount() * portTICK_PERIOD_MS, RH_LISTEN_MS);
	rh_gps_set(true);

	for (;;) {
		gps_rx_state_t st = gps_rx_poll(&rh_rx, xTaskGetTickCount() * portTICK_PERIOD_MS, on_sentence);
		if (st == GPS_RX_ABSENT) {
			rh_gps_set(false);
			vTaskDelete(NULL);
		}
		if (st == GPS_RX_FOUND || st == GPS_RX_PRESENT) {
			rh_gps_set(rh_want_on);
		}
		vTaskDelay(pdMS_TO_TICKS(20));
	}
}

void md9600_gps_init(void)
{
	if (md9600_remote_head_active()) {
		xTaskCreate(rh_gps_task, "rh_gps", 256, NULL, tskIDLE_PRIORITY + 1, NULL);
		return;
	}
	stm32_gps_init(&gps);
}

static bool gps_present(void)
{
	return md9600_remote_head_active() ? rh_rx.present : stm32_gps.present();
}

static void gps_enable(bool on)
{
	if (md9600_remote_head_active()) {
		rh_want_on = on;
		return;
	}
	stm32_gps.enable(on);
}

static bool gps_running(void)
{
	return md9600_remote_head_active() ? rh_running : stm32_gps.running();
}

static void gps_counts(uint32_t *good, uint32_t *bad, uint32_t *bytes)
{
	if (md9600_remote_head_active()) {
		gps_rx_counts(&rh_rx, good, bad, bytes);
		return;
	}
	stm32_gps.counts(good, bad, bytes);
}

static uint32_t gps_baud(void)
{
	if (md9600_remote_head_active()) {
		return rh_rx.present ? 9600u : 0u;
	}
	return stm32_gps.baud();
}

const hal_gps_t md9600_gps = {
	.present = gps_present,
	.enable = gps_enable,
	.running = gps_running,
	.counts = gps_counts,
	.baud = gps_baud,
};

#endif	// CONFIG_GPS
