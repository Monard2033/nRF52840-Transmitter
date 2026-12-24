/*
 * Copyright (c) 2024 Monard2033
 * SPDX-License-Identifier: Apache-2.0
 *
 * Minimal transparent bridge:
 *   complete 12-byte SPI frame -> unchanged ESB frame -> hardware ACK.
 *
 * The SPI slave layer uses the Zephyr spi_transceive driver with a fresh
 * reverse-ACK snapshot armed before every transaction. This is the reverse
 * (MISO) mechanism hardware-proven during the August 19 OTA sessions; the
 * direct-nrfx double-buffered rewrite never clocked a single byte onto MISO
 * (see the RP2040 [MISO] witness capture, 2026-08-22).
 */

#include <errno.h>
#include <string.h>

#include <esb.h>
#include <hal/nrf_gpio.h>
#include <hal/nrf_spis.h>
#include <nrfx.h>
#include <zephyr/device.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/poweroff.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(transmitter, LOG_LEVEL_INF);

#define LINK_MAGIC           0xA5U
#define LINK_VERSION         0x03U
#define LINK_FRAME_SIZE      12U
#define LINK_TYPE_CONTROL    0x03U
#define LINK_TYPE_DFU_STATUS 0x13U
#define LINK_CONTROL_SYSTEM_OFF 0x01U
#define LINK_CONTROL_POLL_ACK   0x02U
/* RP2040 -> Transmitter: the keyboard goes DORMANT because the host is off.
 * Instead of System OFF, stay in System ON idle and query the Receiver every
 * HOST_SNIFF_INTERVAL_MS; on HOST_ON pulse MISO to wake the RP2040. */
#define LINK_CONTROL_HOST_SLEEP 0x04U
#define LINK_CONTROL_HOST_QUERY 0x05U
#define LINK_ACK_TYPE_HOST_STATE 0x03U
#define HOST_STATE_ON        0x02U
#define HOST_SNIFF_INTERVAL_MS 1000U
#define HOST_QUERY_BURST     4U
#define HOST_QUERY_GAP_MS    2U
#define HOST_WAKE_PULSE_MS   5U
#define SPI_MISO_PIN         NRF_GPIO_PIN_MAP(0, 8)
#define LINK_ACK_MAGIC       0x5AU
#define LINK_ACK_TYPE_DFU    0x02U
/* Local link status on MISO (never sent over the air): data[0] = 0 when the
 * Receiver acknowledged a frame since boot, 1 when the last frame was
 * dropped after every retry (dongle unpowered / PC 5 V cut). The RP2040 uses
 * a persistent "down" to decide that the host is gone. */
#define LINK_ACK_TYPE_LINK_STATUS 0x04U
#define LINK_STATUS_UP       0x00U
#define LINK_STATUS_DOWN     0x01U
enum esb_link_state {
	ESB_LINK_UNKNOWN = 0,
	ESB_LINK_UP,
	ESB_LINK_DOWN,
};
#define LINK_RF_CHANNEL      90U
/* DFU OTA command range (0x10..0x1F). DFU frames are strictly ordered,
 * opaque protocol data owned by the RP2040 DFU handler; the RP2040 already
 * replays the stored reply for redelivered commands, so suppressing a
 * repeated DFU frame here would silently corrupt the OTA staging stream. */
#define LINK_TYPE_DFU_FIRST  0x10U
#define LINK_TYPE_DFU_LAST   0x1FU
#define REPORT_QUEUE_DEPTH   256U
#define ESB_EVENT_TIMEOUT_US 15000U
#define RETRY_BACKOFF_US     50U
#define ESB_MAX_TX_RETRIES   5U
#define RETRY_BACKOFF_MS     1U
#define POWEROFF_DRAIN_TIMEOUT_MS 50U
#define FALLBACK_IDLE_TIMEOUT_MS (5U * 60U * 1000U)
#define SPI_CSN_PIN          NRF_GPIO_PIN_MAP(0, 22)
#define CSN_SETTLE_TIMEOUT_MS 50U

struct link_frame {
	uint8_t magic;
	uint8_t version;
	uint8_t type;
	uint8_t sequence;
	uint8_t data[8];
} __packed;

BUILD_ASSERT(sizeof(struct link_frame) == LINK_FRAME_SIZE);

K_MSGQ_DEFINE(report_queue, sizeof(struct link_frame), REPORT_QUEUE_DEPTH,
	      sizeof(uint32_t));
K_MSGQ_DEFINE(dfu_miso_queue, sizeof(struct link_frame), 64, 4);
static K_SEM_DEFINE(esb_tx_done, 0, 1);
static K_SEM_DEFINE(esb_started, 0, 1);
static K_SEM_DEFINE(poweroff_requested, 0, 1);

static struct esb_config esb_config = ESB_DEFAULT_CONFIG;
static struct esb_payload esb_tx_payload;
static struct esb_payload esb_rx_payload;
static atomic_t esb_last_tx_succeeded;
static atomic_t esb_link_state;
/* Normal link: 6 hardware retransmits. Host-sleep queries use 2. */
static uint8_t esb_retransmit_count = 6U;

static struct k_spinlock spi_ack_lock;
static struct link_frame spi_ack_response __aligned(4) = {
	.magic = LINK_ACK_MAGIC,
	.version = LINK_VERSION,
};

static atomic_t spi_frames;
static atomic_t spi_errors;
static atomic_t spi_duplicates;
static atomic_t report_queue_overruns;
static atomic_t esb_tx_successes;
static atomic_t esb_tx_failures;
static atomic_t esb_tx_timeouts;
static atomic_t esb_tx_dropped;
static atomic_t radio_frame_in_flight;
static atomic_t poweroff_pending;
static atomic_t host_sleep_pending;
static atomic_t last_spi_activity_uptime_ms;

static struct link_frame last_spi_frame;
static bool last_spi_frame_valid;

static const struct device *const spi_device = DEVICE_DT_GET(DT_NODELABEL(spi1));
static const struct spi_config spi_slave_config = {
	.operation = SPI_OP_MODE_SLAVE | SPI_WORD_SET(8) | SPI_TRANSFER_MSB,
	.slave = 0,
};

static void transmitter_esb_event_handler(const struct esb_evt *event)
{
	switch (event->evt_id) {
	case ESB_EVENT_TX_SUCCESS:
		atomic_set(&esb_last_tx_succeeded, 1);
		atomic_inc(&esb_tx_successes);
		k_sem_give(&esb_tx_done);
		break;
	case ESB_EVENT_TX_FAILED:
		atomic_set(&esb_last_tx_succeeded, 0);
		atomic_inc(&esb_tx_failures);
		k_sem_give(&esb_tx_done);
		break;
	case ESB_EVENT_RX_RECEIVED:
		while (esb_read_rx_payload(&esb_rx_payload) == 0) {
			struct link_frame ack;

			if (esb_rx_payload.length != sizeof(ack)) {
				continue;
			}

			memcpy(&ack, esb_rx_payload.data, sizeof(ack));
			if (ack.magic != LINK_ACK_MAGIC ||
			    ack.version != LINK_VERSION) {
				continue;
			}

			if (ack.type == LINK_ACK_TYPE_DFU) {
				k_msgq_put(&dfu_miso_queue, &ack, K_NO_WAIT);
			} else {
				k_spinlock_key_t key = k_spin_lock(&spi_ack_lock);
				memcpy(&spi_ack_response, &ack, sizeof(ack));
				k_spin_unlock(&spi_ack_lock, key);
			}
		}
		break;
	default:
		break;
	}
}

static void spi_ack_snapshot(struct link_frame *output)
{
	if (k_msgq_get(&dfu_miso_queue, output, K_NO_WAIT) == 0) {
		return;
	}

	atomic_val_t const link = atomic_get(&esb_link_state);

	if (link == ESB_LINK_DOWN) {
		/* Any cached Receiver state is stale while nothing is heard. */
		memset(output, 0, sizeof(*output));
		output->magic = LINK_ACK_MAGIC;
		output->version = LINK_VERSION;
		output->type = LINK_ACK_TYPE_LINK_STATUS;
		output->data[0] = LINK_STATUS_DOWN;
		return;
	}

	k_spinlock_key_t key = k_spin_lock(&spi_ack_lock);
	memcpy(output, &spi_ack_response, sizeof(*output));
	k_spin_unlock(&spi_ack_lock, key);

	if (link == ESB_LINK_UP && output->type == 0x00U) {
		/* Receiver alive but nothing cached: say so explicitly. */
		output->type = LINK_ACK_TYPE_LINK_STATUS;
		output->data[0] = LINK_STATUS_UP;
	}
}

static int esb_initialize(void)
{
	static const uint8_t base_address_0[4] = {
		0xE7, 0xE7, 0xE7, 0xE7
	};
	static const uint8_t base_address_1[4] = {
		0xC2, 0xC2, 0xC2, 0xC2
	};
	static const uint8_t address_prefixes[8] = {
		0xE7, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8
	};
	int err;

	esb_config.protocol = ESB_PROTOCOL_ESB_DPL;
	esb_config.mode = ESB_MODE_PTX;
	esb_config.bitrate = ESB_BITRATE_2MBPS;
	esb_config.tx_output_power = ESB_TX_POWER_8DBM;
	esb_config.retransmit_delay = 450;
	esb_config.retransmit_count = esb_retransmit_count;
	esb_config.payload_length = sizeof(struct link_frame);
	esb_config.selective_auto_ack = true;
	esb_config.use_fast_ramp_up = true;
	esb_config.event_handler = transmitter_esb_event_handler;

	err = esb_init(&esb_config);
	if (err != 0) return err;
	err = esb_set_base_address_0(base_address_0);
	if (err != 0) return err;
	err = esb_set_base_address_1(base_address_1);
	if (err != 0) return err;
	err = esb_set_prefixes(address_prefixes, ARRAY_SIZE(address_prefixes));
	if (err != 0) return err;
	return esb_set_rf_channel(LINK_RF_CHANNEL);
}

static int esb_send_once(const struct link_frame *frame)
{
	k_sem_reset(&esb_tx_done);
	atomic_set(&esb_last_tx_succeeded, 0);
	esb_flush_tx();

	esb_tx_payload.length = sizeof(*frame);
	esb_tx_payload.pipe = 0;
	esb_tx_payload.noack = false;
	memcpy(esb_tx_payload.data, frame, sizeof(*frame));

	int err = esb_write_payload(&esb_tx_payload);
	if (err != 0) return err;

	err = k_sem_take(&esb_tx_done, K_USEC(ESB_EVENT_TIMEOUT_US));
	if (err != 0) {
		atomic_inc(&esb_tx_timeouts);
		esb_flush_tx();
		return -ETIMEDOUT;
	}
	return atomic_get(&esb_last_tx_succeeded) != 0 ? 0 : -EIO;
}

static void radio_thread(void)
{
	struct link_frame frame;

	k_sem_take(&esb_started, K_FOREVER);
	for (;;) {
		k_msgq_get(&report_queue, &frame, K_FOREVER);
		if (atomic_get(&poweroff_pending) != 0) {
			atomic_inc(&esb_tx_dropped);
			continue;
		}

		atomic_set(&radio_frame_in_flight, 1);

		/* Bounded retry loop: max ESB_MAX_TX_RETRIES attempts (each attempt includes
		 * 6 ESB hardware retransmits). If Receiver is disconnected or unreachable,
		 * drop frame after max attempts to prevent 100% CPU lock and battery drain. */
		uint32_t retries = 0;
		bool sent = true;
		while (esb_send_once(&frame) != 0) {
			retries++;
			if (retries >= ESB_MAX_TX_RETRIES ||
			    atomic_get(&poweroff_pending) != 0) {
				atomic_inc(&esb_tx_dropped);
				sent = false;
				break;
			}
			k_sleep(K_MSEC(RETRY_BACKOFF_MS));
		}
		if (sent) {
			atomic_set(&esb_link_state, ESB_LINK_UP);
		} else if (atomic_get(&poweroff_pending) == 0) {
			atomic_set(&esb_link_state, ESB_LINK_DOWN);
		}
		atomic_set(&radio_frame_in_flight, 0);
	}
}

/* One query burst. Returns true only on an explicit HOST_ON from the Receiver;
 * stale payloads (LED, HOST_OFF) queued ahead of it are skipped by the later
 * queries of the burst. A missing ACK ends the burst: no Receiver in range. */
static bool host_query_burst(void)
{
	for (uint8_t i = 0; i < HOST_QUERY_BURST; ++i) {
		struct link_frame const query = {
			.magic = LINK_MAGIC,
			.version = LINK_VERSION,
			.type = LINK_TYPE_CONTROL,
			.sequence = i,
			.data = { LINK_CONTROL_HOST_QUERY },
		};
		struct link_frame reply;

		k_spinlock_key_t key = k_spin_lock(&spi_ack_lock);
		spi_ack_response.type = 0x00U;
		k_spin_unlock(&spi_ack_lock, key);

		if (esb_send_once(&query) != 0) {
			return false;
		}

		/* The ACK payload (RX_RECEIVED) is handled in the same ESB event
		 * pass that released esb_tx_done, so it is already cached. */
		key = k_spin_lock(&spi_ack_lock);
		memcpy(&reply, &spi_ack_response, sizeof(reply));
		k_spin_unlock(&spi_ack_lock, key);

		if (reply.type == LINK_ACK_TYPE_HOST_STATE &&
		    reply.data[0] == HOST_STATE_ON) {
			return true;
		}
		k_sleep(K_MSEC(HOST_QUERY_GAP_MS));
	}
	return false;
}

/* Keyboard is DORMANT: System ON idle (RTC only) between short query bursts.
 * The SPI slave is shut down and MISO is driven low so the RP2040's
 * rising-edge DORMANT wake on that line can only come from here. */
static FUNC_NORETURN void host_sleep_sniff(void)
{
	esb_disable();
	nrf_spis_disable(NRF_SPIS1);
	nrf_gpio_cfg_output(SPI_MISO_PIN);
	nrf_gpio_pin_clear(SPI_MISO_PIN);
	esb_retransmit_count = 2U;

	for (;;) {
		k_sleep(K_MSEC(HOST_SNIFF_INTERVAL_MS));

		if (esb_initialize() != 0) {
			esb_disable();
			continue;
		}
		bool const host_on = host_query_burst();
		esb_disable();

		if (host_on) {
			nrf_gpio_pin_set(SPI_MISO_PIN);
			k_busy_wait(HOST_WAKE_PULSE_MS * 1000U);
			nrf_gpio_pin_clear(SPI_MISO_PIN);
			/* Fresh boot restores SPIS and the normal link for the
			 * rebooting RP2040. */
			NVIC_SystemReset();
		}
	}
}

K_THREAD_DEFINE(radio_thread_id, 1536, radio_thread,
		NULL, NULL, NULL, 5, 0, 0);

/* SPI slave thread: one blocking transaction at a time, arming a FRESH
 * reverse-ACK snapshot before each one so the RP2040 reads the newest LED
 * or DFU state on the very next transfer. This mirrors the hardware-proven
 * August 19 mechanism. */
static void spi_slave_thread(void)
{
	static struct link_frame spi_tx __aligned(4);
	static struct link_frame spi_rx __aligned(4);

	for (;;) {
		spi_ack_snapshot(&spi_tx);

		struct spi_buf tx_buffer = {
			.buf = &spi_tx,
			.len = sizeof(spi_tx),
		};
		const struct spi_buf_set tx = {
			.buffers = &tx_buffer,
			.count = 1,
		};
		struct spi_buf rx_buffer = {
			.buf = &spi_rx,
			.len = sizeof(spi_rx),
		};
		const struct spi_buf_set rx = {
			.buffers = &rx_buffer,
			.count = 1,
		};

		memset(&spi_rx, 0, sizeof(spi_rx));
		int err = spi_transceive(spi_device, &spi_slave_config, &tx, &rx);
		if (err < 0) {
			atomic_inc(&spi_errors);
			k_yield();
			continue;
		}

		/* Zephyr slave mode returns the number of received 8-bit frames. */
		if (err != sizeof(spi_rx)) {
			atomic_inc(&spi_errors);
			continue;
		}

		if (spi_rx.magic != LINK_MAGIC ||
		    spi_rx.version != LINK_VERSION) {
			atomic_inc(&spi_errors);
			continue;
		}

		atomic_set(&last_spi_activity_uptime_ms, (atomic_val_t)k_uptime_get_32());

		/* DFU commands are never suppressed: the RP2040 DFU handler owns
		 * all replay/duplicate policy for the OTA stream. */
		if (spi_rx.type >= LINK_TYPE_DFU_FIRST &&
		    spi_rx.type <= LINK_TYPE_DFU_LAST) {
			if (k_msgq_put(&report_queue, &spi_rx, K_NO_WAIT) != 0) {
				atomic_inc(&report_queue_overruns);
				continue;
			}
			memcpy(&last_spi_frame, &spi_rx, sizeof(spi_rx));
			last_spi_frame_valid = true;
			atomic_inc(&spi_frames);
			continue;
		}

		if (last_spi_frame_valid &&
		    memcmp(&spi_rx, &last_spi_frame, sizeof(spi_rx)) == 0) {
			/* RP2040 safety copy with the same sequence: suppress
			 * before ESB; HID semantics remain untouched. */
			atomic_inc(&spi_duplicates);
			continue;
		}

		if (spi_rx.type == LINK_TYPE_CONTROL &&
		    (spi_rx.data[0] == LINK_CONTROL_SYSTEM_OFF ||
		     spi_rx.data[0] == LINK_CONTROL_HOST_SLEEP)) {
			if (spi_rx.data[0] == LINK_CONTROL_HOST_SLEEP) {
				atomic_set(&host_sleep_pending, 1);
			}
			memcpy(&last_spi_frame, &spi_rx, sizeof(spi_rx));
			last_spi_frame_valid = true;
			atomic_inc(&spi_frames);
			atomic_set(&poweroff_pending, 1);
			k_sem_give(&poweroff_requested);
			continue;
		}

		if (k_msgq_put(&report_queue, &spi_rx, K_NO_WAIT) != 0) {
			atomic_inc(&report_queue_overruns);
			continue;
		}
		memcpy(&last_spi_frame, &spi_rx, sizeof(spi_rx));
		last_spi_frame_valid = true;
		atomic_inc(&spi_frames);
	}
}

K_THREAD_DEFINE(spi_slave_thread_id, 2048, spi_slave_thread,
		NULL, NULL, NULL, 4, 0, 0);

#if CONFIG_LOG
static void status_thread(void)
{
	for (;;) {
		k_sleep(K_SECONDS(5));
		LOG_INF("SPI=%ld err=%ld duplicates=%ld queue_full=%ld ESB_ok=%ld fail=%ld timeout=%ld dropped=%ld",
			(long)atomic_get(&spi_frames),
			(long)atomic_get(&spi_errors),
			(long)atomic_get(&spi_duplicates),
			(long)atomic_get(&report_queue_overruns),
			(long)atomic_get(&esb_tx_successes),
			(long)atomic_get(&esb_tx_failures),
			(long)atomic_get(&esb_tx_timeouts),
			(long)atomic_get(&esb_tx_dropped));
	}
}

K_THREAD_DEFINE(status_thread_id, 1024, status_thread,
		NULL, NULL, NULL, 7, 0, 0);
#endif

int main(void)
{
	int err = esb_initialize();
	if (err != 0) return err;

	if (!device_is_ready(spi_device)) {
		LOG_ERR("SPI slave device is not ready");
		return -ENODEV;
	}
	atomic_set(&last_spi_activity_uptime_ms, (atomic_val_t)k_uptime_get_32());
	k_sem_give(&esb_started);

	for (;;) {
		int ret = k_sem_take(&poweroff_requested, K_SECONDS(1));
		if (ret != 0) {
			/* No explicit poweroff requested: check fallback idle timeout (5 minutes) */
			uint32_t now = k_uptime_get_32();
			uint32_t last = (uint32_t)atomic_get(&last_spi_activity_uptime_ms);
			if ((now - last) >= FALLBACK_IDLE_TIMEOUT_MS) {
				LOG_INF("Fallback idle timeout expired (%u ms without SPI activity); entering System OFF",
					FALLBACK_IDLE_TIMEOUT_MS);
				atomic_set(&poweroff_pending, 1);
			} else {
				continue;
			}
		}

		if (atomic_get(&poweroff_pending) == 0) {
			continue;
		}

		/* Give RP2040's same-sequence SPI safety copy time to complete, then
		 * wait only for already-accepted urgent ESB traffic up to POWEROFF_DRAIN_TIMEOUT_MS. */
		k_sleep(K_MSEC(2));
		int64_t drain_start = k_uptime_get();
		while ((k_msgq_num_used_get(&report_queue) != 0U ||
		        atomic_get(&radio_frame_in_flight) != 0) &&
		       (k_uptime_get() - drain_start < (int64_t)POWEROFF_DRAIN_TIMEOUT_MS)) {
			k_sleep(K_MSEC(1));
		}

		/* If timeout hit, force purge queue and clear in-flight flag to prevent deadlock */
		if (k_msgq_num_used_get(&report_queue) != 0U ||
		    atomic_get(&radio_frame_in_flight) != 0) {
			LOG_WRN("Poweroff drain timeout (%u ms) expired; purging queue and forcing radio release",
				POWEROFF_DRAIN_TIMEOUT_MS);
			k_msgq_purge(&report_queue);
			atomic_set(&radio_frame_in_flight, 0);
		}

		if (atomic_get(&host_sleep_pending) != 0) {
			host_sleep_sniff();
		}

		/* Check CSN pin (P0.22) state before arming SENSE_LOW to prevent instant wake-up loop.
		 * If RP2040 is holding CSN LOW, wait up to CSN_SETTLE_TIMEOUT_MS for it to return HIGH. */
		nrf_gpio_cfg_input(SPI_CSN_PIN, NRF_GPIO_PIN_PULLUP);
		uint32_t csn_wait_ms = 0;
		while (nrf_gpio_pin_read(SPI_CSN_PIN) == 0) {
			k_sleep(K_MSEC(1));
			csn_wait_ms++;
			if (csn_wait_ms >= CSN_SETTLE_TIMEOUT_MS) {
				LOG_WRN("CSN (P0.22) held LOW for >%u ms; aborting poweroff to prevent wake loop",
					CSN_SETTLE_TIMEOUT_MS);
				break;
			}
		}

		if (nrf_gpio_pin_read(SPI_CSN_PIN) == 0) {
			LOG_ERR("CSN pin still LOW; cancelling poweroff");
			atomic_set(&poweroff_pending, 0);
			continue;
		}

		esb_disable();

		/* Final verification of CSN level prior to entering System OFF */
		if (nrf_gpio_pin_read(SPI_CSN_PIN) == 0) {
			LOG_WRN("CSN went LOW immediately before poweroff; re-enabling ESB");
			atomic_set(&poweroff_pending, 0);
			esb_initialize();
			continue;
		}

		nrf_gpio_cfg_sense_input(SPI_CSN_PIN,
					 NRF_GPIO_PIN_PULLUP,
					 NRF_GPIO_PIN_SENSE_LOW);
		LOG_INF("Transmitter entering System OFF (sense wake on CSN LOW)");
		sys_poweroff();
	}
}
