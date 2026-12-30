/*
 * Copyright (c) 2026 Carlo Caione <ccaione@baylibre.com>
 * Copyright (c) 2026 Giuseppe Fabiano <gfabiano40@gmail.com>
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/lora.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/sys/time_units.h>

#include "lora_radio.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(lora_radio, CONFIG_LORA_LOG_LEVEL);

/*
 * What a transmission may take beyond its time on air: the start of the oscillator and of the power
 * amplifier. An eighth of the time on air is added to it, for a system clock that runs from an RC
 * oscillator. Neither matters much: it only takes that long to notice a radio that has failed.
 */
#define LORA_RADIO_TX_MARGIN_MS 100U

/* Waits between the attempts to resume a reception, doubled each time. The first one has none. */
#define LORA_RADIO_RETRY_MIN_MS 100U
#define LORA_RADIO_RETRY_MAX_MS 10000U

/* A caller blocked on an operation, and where its result goes */
struct lora_radio_waiter {
	struct k_sem done;
	int status;
	/* Sending: when to look whether the transmission still goes on */
	uint32_t check_ms;
	uint8_t *buf;
	uint8_t size;
	int16_t *rssi;
	int8_t *snr;
	/* Waiting on a reception without limit, which a packet does not end */
	bool continuous;
};

/* Whether an error comes from the radio, and not from the caller or one of its callbacks */
static bool lora_radio_is_failure(int err)
{
	return (err < 0) && (err != -ECANCELED) && (err != -EINVAL) && (err != -ENOTSUP);
}

/* Reset a radio that has failed */
static int lora_radio_recover(const struct device *dev)
{
	const struct lora_radio_config *config = dev->config;
	struct lora_radio_data *data = dev->data;
	int ret;

	ret = config->ops->recover(dev);
	data->failed = (ret < 0);
	if (ret < 0) {
		LOG_ERR("Failed to recover the radio: %d", ret);
		/* What can still be switched off */
		(void)config->ops->sleep(dev);
		return ret;
	}

	data->irq_stale = false;
	LOG_WRN("Radio reset after a failure");

	return 0;
}

/* Put the radio in standby while it is kept awake, else to sleep */
static int lora_radio_rest(const struct device *dev)
{
	const struct lora_radio_config *config = dev->config;
	struct lora_radio_data *data = dev->data;

	if (data->keep_awake && config->ops->standby != NULL) {
		return config->ops->standby(dev);
	}

	return config->ops->sleep(dev);
}

/* Leave the radio idle */
static void lora_radio_idle(const struct device *dev)
{
	struct lora_radio_data *data = dev->data;

	if (!data->failed) {
		data->failed = (lora_radio_rest(dev) < 0);
	}

	/*
	 * It may go on sending or listening until it is reset. That takes time and stack, so it is
	 * left to the work, or to the next operation if that comes first.
	 */
	if (data->failed) {
		k_work_reschedule(&data->check_work, K_NO_WAIT);
	}
}

/* Look after the operation in flight in ms */
static void lora_radio_check_in(struct lora_radio_data *data, uint32_t ms)
{
	data->check_at = sys_timepoint_calc(K_MSEC(ms));
	k_work_reschedule(&data->check_work, K_MSEC(ms));
}

/* Claim the radio for an operation and wake it up */
static int lora_radio_op_begin(const struct device *dev, enum lora_radio_op op)
{
	const struct lora_radio_config *config = dev->config;
	struct lora_radio_data *data = dev->data;
	uint32_t stale;
	int ret = 0;

	if (data->op != LORA_RADIO_OP_NONE) {
		return -EBUSY;
	}

	if (!data->failed) {
		ret = config->ops->wake(dev, op);

		/* Interrupts an earlier operation left behind are not this one's */
		if (ret == 0 && data->irq_stale) {
			ret = config->ops->irq_get(dev, &stale);
			data->irq_stale = (ret < 0);
		}
	}

	if (data->failed || ret < 0) {
		ret = lora_radio_recover(dev);
		if (ret < 0) {
			return ret;
		}
	}

	data->op = op;
	data->check_at = sys_timepoint_calc(K_FOREVER);

	return 0;
}

/* Give the radio back and tell whoever is waiting how the operation went */
static void lora_radio_op_end(const struct device *dev, int status)
{
	struct lora_radio_data *data = dev->data;
	struct lora_radio_waiter *waiter = data->waiter;
	struct k_poll_signal *async = data->tx_async_signal;

	data->waiter = NULL;
	data->tx_async_signal = NULL;
	data->rx_cb = NULL;
	data->rx_cb_user_data = NULL;

	/*
	 * No check any more. Not cancelled: while it runs, which can be what ends the operation,
	 * the work would then refuse what is scheduled next.
	 */
	k_work_reschedule(&data->check_work, K_FOREVER);

	lora_radio_idle(dev);

	data->op = LORA_RADIO_OP_NONE;
	data->ops_ended++;

	if (async != NULL) {
		k_poll_signal_raise(async, status);
	}

	if (waiter != NULL) {
		waiter->status = status;
		k_sem_give(&waiter->done);
	}
}

/* End an operation the radio is still busy with. Returns how stopping it went. */
static int lora_radio_op_abort(const struct device *dev, int status)
{
	const struct lora_radio_config *config = dev->config;
	struct lora_radio_data *data = dev->data;
	uint32_t stale;
	int ret = 0;

	/* A radio that has failed is stopped by its reset */
	if (!data->failed) {
		ret = config->ops->stop(dev, data->op);

		/* What it raised meanwhile must not be taken for the next operation's */
		data->failed = (ret < 0) || (config->ops->irq_get(dev, &stale) < 0);
	}

	lora_radio_op_end(dev, status);

	return ret;
}

/* End an operation that has failed */
static void lora_radio_op_fail(const struct device *dev, int err)
{
	struct lora_radio_data *data = dev->data;

	if (lora_radio_is_failure(err)) {
		data->failed = true;
	}

	lora_radio_op_abort(dev, err);
}

static void lora_radio_register_waiter(struct lora_radio_data *data,
				       struct lora_radio_waiter *waiter)
{
	if (waiter != NULL) {
		k_sem_init(&waiter->done, 0, 1);
	}

	data->waiter = waiter;
}

/* Wait for the reception to end, stopping it when it outlasts the timeout */
static int lora_radio_wait(const struct device *dev, struct lora_radio_waiter *waiter,
			   k_timeout_t timeout)
{
	struct lora_radio_data *data = dev->data;

	if (k_sem_take(&waiter->done, timeout) != 0) {
		k_mutex_lock(&data->lock, K_FOREVER);

		/* Still registered: the interrupt work has not ended it meanwhile */
		if (data->waiter == waiter) {
			lora_radio_op_abort(dev, -EAGAIN);
		}

		k_mutex_unlock(&data->lock);
	}

	return waiter->status;
}

/* (Re)start listening the way the operation in flight wants it */
static int lora_radio_rx_arm(const struct device *dev, uint32_t timeout_ms)
{
	const struct lora_radio_config *config = dev->config;
	struct lora_radio_data *data = dev->data;

	if (data->op == LORA_RADIO_OP_RX_DUTY_CYCLE) {
		return config->ops->rx_duty_cycle_start(dev, data->duty_cycle.rx_ms,
							data->duty_cycle.sleep_ms);
	}

	return config->ops->rx_start(dev, timeout_ms);
}

/* Have a look at a plain reception without limit from time to time */
static void lora_radio_rx_check_later(struct lora_radio_data *data)
{
	if (CONFIG_LORA_NATIVE_RADIO_RX_CHECK_PERIOD > 0 && data->op == LORA_RADIO_OP_RX) {
		lora_radio_check_in(data, CONFIG_LORA_NATIVE_RADIO_RX_CHECK_PERIOD * MSEC_PER_SEC);
	}
}

/* The radio has failed during a reception */
static void lora_radio_rx_failed(const struct device *dev, int err)
{
	struct lora_radio_data *data = dev->data;

	LOG_ERR("Reception failed: %d", err);
	data->failed = true;

	if (data->rx_cb == NULL) {
		/* The one who waits for the packet gets to know */
		lora_radio_op_abort(dev, err);
		return;
	}

	/* Nobody would: the reception goes on, after a reset of the radio */
	lora_radio_check_in(data, data->retry_ms);
	data->retry_ms = CLAMP(2U * data->retry_ms, LORA_RADIO_RETRY_MIN_MS,
			       LORA_RADIO_RETRY_MAX_MS);
}

static void lora_radio_rx_restart(const struct device *dev)
{
	struct lora_radio_data *data = dev->data;
	int ret;

	ret = lora_radio_rx_arm(dev, 0);
	if (ret < 0) {
		lora_radio_rx_failed(dev, ret);
		return;
	}

	data->retry_ms = 0U;
}

/* Try to go on with a reception during which the radio has failed */
static void lora_radio_rx_resume(const struct device *dev)
{
	const struct lora_radio_config *config = dev->config;
	struct lora_radio_data *data = dev->data;
	int ret;

	ret = lora_radio_recover(dev);
	if (ret == 0) {
		ret = config->ops->rx_prepare(dev);
	}

	if (ret == 0) {
		ret = lora_radio_rx_arm(dev, 0);
	}

	if (ret < 0) {
		lora_radio_rx_failed(dev, ret);
		return;
	}

	/* The next wait is kept until the reception is known to work */
	lora_radio_rx_check_later(data);
}

static void lora_radio_rx_done(const struct device *dev, uint32_t irq_status)
{
	const struct lora_radio_config *config = dev->config;
	struct lora_radio_data *data = dev->data;
	struct lora_radio_waiter *waiter = data->waiter;
	lora_recv_cb cb = data->rx_cb;
	void *user_data = data->rx_cb_user_data;
	uint32_t ended = data->ops_ended;
	int16_t rssi = 0;
	int8_t snr = 0;
	int len;

	len = config->ops->rx_read(dev, irq_status, data->rx_buf, sizeof(data->rx_buf),
				   &rssi, &snr);

	if (cb == NULL) {
		if (len > 0 && waiter != NULL) {
			len = MIN(len, waiter->size);
			memcpy(waiter->buf, data->rx_buf, len);
			if (waiter->rssi != NULL) {
				*waiter->rssi = rssi;
			}
			if (waiter->snr != NULL) {
				*waiter->snr = snr;
			}
		}

		if (waiter != NULL && waiter->continuous) {
			lora_radio_op_abort(dev, len);
		} else {
			lora_radio_op_end(dev, len);
		}
		return;
	}

	/* Async mode: deliver valid packets, drop errors silently */
	if (len > 0) {
		/* Unlocked: the callback may call back into the driver */
		k_mutex_unlock(&data->lock);
		cb(dev, data->rx_buf, len, rssi, snr, user_data);
		k_mutex_lock(&data->lock, K_FOREVER);
	}

	/*
	 * Restart the reception unless the callback ended it, even to start another, or found the
	 * radio to have failed
	 */
	if (data->ops_ended == ended && !data->failed) {
		lora_radio_rx_restart(dev);
	}
}

/* Handle what the radio has raised, if anything */
static void lora_radio_irq_handle(const struct device *dev)
{
	const struct lora_radio_config *config = dev->config;
	const struct lora_radio_ops *ops = config->ops;
	struct lora_radio_data *data = dev->data;
	uint32_t irq_status = 0;
	int ret;

	/* Asleep with nothing in flight, or after a failure, the radio cannot be asked */
	if ((data->op == LORA_RADIO_OP_NONE && ops->sleeps) || data->failed) {
		return;
	}

	ret = ops->irq_get(dev, &irq_status);
	if (ret < 0) {
		/* A fill callback that aborts its transmission is no error of the radio */
		if (ret != -ECANCELED) {
			LOG_ERR("Failed to get IRQ status: %d", ret);
		}

		/* How the operation went is unknown. CW is ended by its own caller. */
		switch (data->op) {
		case LORA_RADIO_OP_TX:
			lora_radio_op_fail(dev, ret);
			break;
		case LORA_RADIO_OP_RX:
		case LORA_RADIO_OP_RX_DUTY_CYCLE:
			lora_radio_rx_failed(dev, ret);
			break;
		default:
			data->failed = true;
			break;
		}

		return;
	}

	switch (data->op) {
	case LORA_RADIO_OP_TX:
		if ((irq_status & ops->irq_tx_done) != 0) {
			lora_radio_op_end(dev, 0);
		} else if ((irq_status & ops->irq_timeout) != 0) {
			lora_radio_op_end(dev, -ETIMEDOUT);
		}
		break;
	case LORA_RADIO_OP_RX:
		if ((irq_status & ops->irq_rx_done) != 0) {
			lora_radio_rx_done(dev, irq_status);
		} else if ((irq_status & ops->irq_timeout) != 0) {
			if (data->rx_cb != NULL) {
				/* It has no limit, so the radio has lost what it was told */
				lora_radio_rx_failed(dev, -EIO);
			} else {
				lora_radio_op_end(dev, -EAGAIN);
			}
		}
		break;
	case LORA_RADIO_OP_RX_DUTY_CYCLE:
		if ((irq_status & ops->irq_rx_done) != 0) {
			lora_radio_rx_done(dev, irq_status);
		} else if ((irq_status & ops->irq_timeout) != 0) {
			/*
			 * Preamble was detected but full packet reception failed.
			 * The radio fell back to standby, restart the duty cycle.
			 */
			lora_radio_rx_restart(dev);
		}
		break;
	default:
		break;
	}

	/* Re-enable the interrupt for the next event */
	if (data->op != LORA_RADIO_OP_NONE) {
		ops->irq_rearm(dev);
	}
}

static void lora_radio_irq_work_handler(struct k_work *work)
{
	struct lora_radio_data *data = CONTAINER_OF(work, struct lora_radio_data, irq_work);

	k_mutex_lock(&data->lock, K_FOREVER);
	lora_radio_irq_handle(data->dev);
	k_mutex_unlock(&data->lock);
}

/*
 * Note how much of the packet being sent is loaded, and return how long that can take to send, in
 * ms. The radio holds no more than the longest packet at a time.
 */
static uint32_t lora_radio_tx_time(const struct device *dev)
{
	const struct lora_radio_config *config = dev->config;
	struct lora_radio_data *data = dev->data;
	uint32_t airtime;

	if (config->ops->tx_loaded != NULL) {
		data->tx_len = MAX(data->tx_len, config->ops->tx_loaded(dev));
	}

	airtime = config->ops->airtime(dev, MIN(data->tx_len, LORA_RADIO_MAX_PAYLOAD_LEN));

	return airtime + airtime / 8U + LORA_RADIO_TX_MARGIN_MS;
}

/*
 * The bytes the radio had at the last check have had the time to go out. Returns when to check
 * again, in ms, if there have been more since: a packet can go on without limit.
 */
static uint32_t lora_radio_tx_check(const struct device *dev)
{
	struct lora_radio_data *data = dev->data;
	uint32_t len = data->tx_len;
	uint32_t next;

	/* The packet may be over, its interrupt lost or yet to be handled */
	lora_radio_irq_handle(dev);
	if (data->op != LORA_RADIO_OP_TX) {
		return 0U;
	}

	next = lora_radio_tx_time(dev);
	if (data->tx_len != len) {
		return next;
	}

	LOG_ERR("Transmission does not end");
	lora_radio_op_fail(dev, -ETIMEDOUT);

	return 0U;
}

/* Check that the radio still listens: it says nothing when it does not */
static void lora_radio_rx_check(const struct device *dev)
{
	const struct lora_radio_config *config = dev->config;
	struct lora_radio_data *data = dev->data;
	uint32_t ended = data->ops_ended;
	int ret;

	/* An interrupt that was lost would be the last one */
	lora_radio_irq_handle(dev);
	if (data->ops_ended != ended || data->failed) {
		return;
	}

	ret = config->ops->rx_check(dev);
	if (ret < 0) {
		lora_radio_rx_failed(dev, ret);
		return;
	}

	data->retry_ms = 0U;
	lora_radio_rx_check_later(data);
}

static void lora_radio_check_work_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct lora_radio_data *data = CONTAINER_OF(dwork, struct lora_radio_data, check_work);
	const struct device *dev = data->dev;
	uint32_t next;

	k_mutex_lock(&data->lock, K_FOREVER);

	if (data->op == LORA_RADIO_OP_NONE) {
		/* Once: if this fails, the next operation tries again */
		if (data->failed && lora_radio_recover(dev) == 0) {
			data->failed = (lora_radio_rest(dev) < 0);
		}

		goto unlock;
	}

	/*
	 * It was meant for an operation that has ended while this waited for the lock. The one in
	 * flight has scheduled its own check, if it wants one.
	 */
	if (!sys_timepoint_expired(data->check_at)) {
		goto unlock;
	}

	switch (data->op) {
	case LORA_RADIO_OP_TX:
		next = lora_radio_tx_check(dev);
		if (next != 0U) {
			lora_radio_check_in(data, next);
		}
		break;
	case LORA_RADIO_OP_RX:
	case LORA_RADIO_OP_RX_DUTY_CYCLE:
		if (data->failed) {
			lora_radio_rx_resume(dev);
		} else if (data->op == LORA_RADIO_OP_RX) {
			lora_radio_rx_check(dev);
		} else {
			/* Asleep most of the time, the radio is not asked */
		}
		break;
	default:
		break;
	}

unlock:
	k_mutex_unlock(&data->lock);
}

void lora_radio_irq(const struct device *dev)
{
	struct lora_radio_data *data = dev->data;

	k_work_submit(&data->irq_work);
}

void lora_radio_init(const struct device *dev)
{
	struct lora_radio_data *data = dev->data;

	k_mutex_init(&data->lock);
	k_work_init(&data->irq_work, lora_radio_irq_work_handler);
	k_work_init_delayable(&data->check_work, lora_radio_check_work_handler);
	data->dev = dev;
	data->op = LORA_RADIO_OP_NONE;
	data->configured = false;
	data->failed = false;
}

int lora_radio_configure(const struct device *dev, lora_radio_config_fn fn, const void *cfg)
{
	struct lora_radio_data *data = dev->data;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);

	ret = lora_radio_op_begin(dev, LORA_RADIO_OP_CONFIG);
	if (ret < 0) {
		goto unlock;
	}

	ret = fn(dev, cfg);
	/* A configuration that failed may have left the radio half set up */
	data->configured = (ret >= 0);
	data->failed = lora_radio_is_failure(ret);

	lora_radio_op_end(dev, 0);

unlock:
	k_mutex_unlock(&data->lock);

	return ret;
}

static int lora_radio_tx_start(const struct device *dev,
			       uint8_t *data_buf, uint32_t data_len,
			       struct k_poll_signal *async, struct lora_radio_waiter *waiter)
{
	const struct lora_radio_config *config = dev->config;
	struct lora_radio_data *data = dev->data;
	uint32_t check_ms;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);

	/* Checked under the lock: a configuration in flight is over by now */
	if (!data->configured) {
		LOG_ERR("Not configured");
		ret = -EINVAL;
		goto unlock;
	}

	if (data_len > LORA_RADIO_MAX_PAYLOAD_LEN) {
		LOG_ERR("Payload too long: %u", data_len);
		ret = -EINVAL;
		goto unlock;
	}

	if (config->ops->tx_check != NULL) {
		ret = config->ops->tx_check(dev, data_len);
		if (ret < 0) {
			goto unlock;
		}
	}

	ret = lora_radio_op_begin(dev, LORA_RADIO_OP_TX);
	if (ret < 0) {
		if (ret == -EBUSY) {
			LOG_ERR("Busy");
		}
		goto unlock;
	}

	ret = config->ops->tx_start(dev, data_buf, data_len);
	if (ret < 0) {
		data->failed = lora_radio_is_failure(ret);
		lora_radio_op_end(dev, ret);
		goto unlock;
	}

	data->tx_async_signal = async;
	lora_radio_register_waiter(data, waiter);

	data->tx_len = data_len;
	check_ms = lora_radio_tx_time(dev);
	if (waiter != NULL) {
		waiter->check_ms = check_ms;
	} else {
		lora_radio_check_in(data, check_ms);
	}

unlock:
	k_mutex_unlock(&data->lock);
	return ret;
}

int lora_radio_send_async(const struct device *dev,
			  uint8_t *data_buf, uint32_t data_len,
			  struct k_poll_signal *async)
{
	return lora_radio_tx_start(dev, data_buf, data_len, async, NULL);
}

int lora_radio_send(const struct device *dev,
		    uint8_t *data_buf, uint32_t data_len)
{
	struct lora_radio_waiter waiter = {0};
	struct lora_radio_data *data = dev->data;
	int ret;

	ret = lora_radio_tx_start(dev, data_buf, data_len, NULL, &waiter);
	if (ret < 0) {
		return ret;
	}

	/* Checked from here, not from the work: this may be the thread that runs it */
	while (k_sem_take(&waiter.done, K_MSEC(waiter.check_ms)) != 0) {
		k_mutex_lock(&data->lock, K_FOREVER);

		/* Still registered: the interrupt work has not ended it meanwhile */
		if (data->waiter == &waiter) {
			waiter.check_ms = lora_radio_tx_check(dev);
		}

		k_mutex_unlock(&data->lock);
	}

	return waiter.status;
}

/*
 * rx_ms is how long the radio listens: until it gives up on a plain
 * reception, 0 for no limit, or in each window of a duty-cycled one.
 */
static int lora_radio_rx_start(const struct device *dev, enum lora_radio_op op,
			       uint32_t rx_ms, uint32_t sleep_ms,
			       lora_recv_cb cb, void *user_data,
			       struct lora_radio_waiter *waiter)
{
	const struct lora_radio_config *config = dev->config;
	struct lora_radio_data *data = dev->data;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);

	if (!data->configured) {
		LOG_ERR("Not configured");
		ret = -EINVAL;
		goto unlock;
	}

	ret = lora_radio_op_begin(dev, op);
	if (ret < 0) {
		if (ret == -EBUSY) {
			LOG_ERR("Busy");
		}
		goto unlock;
	}

	if (op == LORA_RADIO_OP_RX_DUTY_CYCLE) {
		data->duty_cycle.rx_ms = rx_ms;
		data->duty_cycle.sleep_ms = sleep_ms;
	}

	ret = config->ops->rx_prepare(dev);
	if (ret == 0) {
		ret = lora_radio_rx_arm(dev, rx_ms);
	}

	if (ret < 0) {
		data->failed = lora_radio_is_failure(ret);
		lora_radio_op_end(dev, ret);
		goto unlock;
	}

	data->rx_cb = cb;
	data->rx_cb_user_data = user_data;
	lora_radio_register_waiter(data, waiter);

	data->retry_ms = 0U;
	if (rx_ms == 0U) {
		lora_radio_rx_check_later(data);
	}

unlock:
	k_mutex_unlock(&data->lock);
	return ret;
}

/* Stop a reception of the given kind, if one is in flight */
static int lora_radio_rx_stop(const struct device *dev, enum lora_radio_op op)
{
	struct lora_radio_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);

	if (data->op == op) {
		lora_radio_op_abort(dev, -EAGAIN);
	}

	k_mutex_unlock(&data->lock);

	return 0;
}

int lora_radio_recv(const struct device *dev, uint8_t *data_buf,
		    uint8_t size, k_timeout_t timeout,
		    int16_t *rssi, int8_t *snr)
{
	struct lora_radio_waiter waiter = {
		.buf = data_buf,
		.size = size,
		.rssi = rssi,
		.snr = snr,
	};
	uint32_t timeout_ms;
	int ret;

	/* 0 = continuous for K_FOREVER */
	timeout_ms = K_TIMEOUT_EQ(timeout, K_FOREVER)
		     ? 0 : k_ticks_to_ms_ceil32(timeout.ticks);
	waiter.continuous = (timeout_ms == 0);
	ret = lora_radio_rx_start(dev, LORA_RADIO_OP_RX, timeout_ms, 0, NULL, NULL, &waiter);
	if (ret < 0) {
		return ret;
	}

	return lora_radio_wait(dev, &waiter, timeout);
}

int lora_radio_recv_async(const struct device *dev,
			  lora_recv_cb cb, void *user_data)
{
	if (cb == NULL) {
		return lora_radio_rx_stop(dev, LORA_RADIO_OP_RX);
	}

	return lora_radio_rx_start(dev, LORA_RADIO_OP_RX, 0, 0, cb, user_data, NULL);
}

int lora_radio_recv_duty_cycle(const struct device *dev,
			       k_timeout_t rx_period,
			       k_timeout_t sleep_period,
			       uint8_t *data_buf, uint8_t size,
			       k_timeout_t timeout,
			       int16_t *rssi, int8_t *snr)
{
	struct lora_radio_waiter waiter = {
		.buf = data_buf,
		.size = size,
		.rssi = rssi,
		.snr = snr,
	};
	int ret;

	ret = lora_radio_rx_start(dev, LORA_RADIO_OP_RX_DUTY_CYCLE,
				  k_ticks_to_ms_ceil32(rx_period.ticks),
				  k_ticks_to_ms_ceil32(sleep_period.ticks), NULL, NULL, &waiter);
	if (ret < 0) {
		return ret;
	}

	return lora_radio_wait(dev, &waiter, timeout);
}

int lora_radio_recv_duty_cycle_async(const struct device *dev,
				     k_timeout_t rx_period,
				     k_timeout_t sleep_period,
				     lora_recv_cb cb, void *user_data)
{
	if (cb == NULL) {
		return lora_radio_rx_stop(dev, LORA_RADIO_OP_RX_DUTY_CYCLE);
	}

	return lora_radio_rx_start(dev, LORA_RADIO_OP_RX_DUTY_CYCLE,
				   k_ticks_to_ms_ceil32(rx_period.ticks),
				   k_ticks_to_ms_ceil32(sleep_period.ticks), cb, user_data, NULL);
}

int lora_radio_test_cw(const struct device *dev, uint32_t frequency,
		       int8_t tx_power, uint16_t duration)
{
	const struct lora_radio_config *config = dev->config;
	struct lora_radio_data *data = dev->data;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);

	ret = lora_radio_op_begin(dev, LORA_RADIO_OP_CW);
	if (ret < 0) {
		goto unlock;
	}

	ret = config->ops->cw_start(dev, frequency, tx_power);
	if (ret < 0) {
		/* It may have set up the radio for the carrier already */
		lora_radio_op_fail(dev, ret);
		goto unlock;
	}

	k_mutex_unlock(&data->lock);

	/* Wait for duration */
	k_sleep(K_SECONDS(duration));

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = lora_radio_op_abort(dev, ret);

unlock:
	k_mutex_unlock(&data->lock);

	return ret;
}

int lora_radio_rssi(const struct device *dev, int16_t *rssi)
{
	const struct lora_radio_config *config = dev->config;
	struct lora_radio_data *data = dev->data;
	int ret;

	if (config->ops->rssi == NULL) {
		return -ENOSYS;
	}

	k_mutex_lock(&data->lock, K_FOREVER);

	/* Not in a duty cycle: the radio is asleep for most of it */
	if (data->op != LORA_RADIO_OP_RX) {
		ret = -EBUSY;
	} else if (data->failed) {
		ret = -EIO;
	} else {
		ret = config->ops->rssi(dev, rssi);
		if (lora_radio_is_failure(ret)) {
			lora_radio_rx_failed(dev, ret);
		}
	}

	k_mutex_unlock(&data->lock);

	return ret;
}

void lora_radio_wait_since(uint32_t start_cyc, uint32_t wait_us)
{
	/* The start may be anywhere within the cycle counted */
	uint32_t wait = k_us_to_cyc_ceil32(wait_us) + 1U;
	uint32_t elapsed = k_cycle_get_32() - start_cyc;
	uint32_t ticks;

	if (elapsed >= wait) {
		return;
	}

	/* A sleep of n ticks takes up to n + 1 of them */
	ticks = k_cyc_to_ticks_floor32(wait - elapsed);
	if (ticks >= 2U) {
		k_sleep(K_TICKS(ticks - 1U));

		elapsed = k_cycle_get_32() - start_cyc;
		if (elapsed >= wait) {
			return;
		}
	}

	k_busy_wait(k_cyc_to_us_ceil32(wait - elapsed));
}

int lora_radio_keep_awake(const struct device *dev, bool enable)
{
	const struct lora_radio_config *config = dev->config;
	struct lora_radio_data *data = dev->data;
	bool was_awake;

	if (config->ops->standby == NULL) {
		return -ENOSYS;
	}

	k_mutex_lock(&data->lock, K_FOREVER);

	was_awake = data->keep_awake;
	data->keep_awake = enable;

	/* A radio left in standby goes to sleep, unless an operation has it */
	if (was_awake && !enable && data->op == LORA_RADIO_OP_NONE) {
		lora_radio_idle(dev);
	}

	k_mutex_unlock(&data->lock);

	return 0;
}

uint32_t lora_radio_airtime(const struct device *dev, uint32_t data_len)
{
	const struct lora_radio_config *config = dev->config;
	struct lora_radio_data *data = dev->data;
	uint32_t airtime = 0;

	k_mutex_lock(&data->lock, K_FOREVER);

	if (data->configured) {
		airtime = config->ops->airtime(dev, data_len);
	}

	k_mutex_unlock(&data->lock);

	return airtime;
}

uint32_t lora_radio_lora_airtime_ms(uint32_t bw_hz, uint8_t sf, uint8_t cr,
				    uint32_t preamble_len, bool ldro, bool explicit_hdr,
				    bool crc, uint32_t payload_len)
{
	uint64_t quarters;
	uint32_t n_payload;
	int32_t tmp;
	int32_t de = ldro ? 1 : 0;
	/* SF5 and SF6 add two symbols of fine synchronization to the preamble */
	bool fine_sync = sf < 7;

	/* Payload symbol count */
	tmp = 8 * (int32_t)payload_len - 4 * sf + (fine_sync ? 0 : 8) + (explicit_hdr ? 20 : 0) +
	      (crc ? 16 : 0);
	if (tmp < 0) {
		tmp = 0;
	}

	n_payload = 8U + (uint32_t)(((tmp + 4 * (sf - 2 * de) - 1) / (4 * (sf - 2 * de))) *
				    (cr + 4));

	/* Quarter symbols: preamble, 4.25 extra (6.25 with fine synchronization), payload */
	quarters = 4ULL * ((uint64_t)preamble_len + n_payload) + (fine_sync ? 25U : 17U);

	/*
	 * A symbol lasts 2^SF / BW. Rounding it would shorten the total by up to
	 * one microsecond per symbol, which shows at the widest bandwidths.
	 */
	return (uint32_t)((quarters * BIT(sf) * MSEC_PER_SEC + 2ULL * bw_hz) / (4ULL * bw_hz));
}

uint32_t lora_radio_gfsk_airtime_ms(const struct lora_modem_config_gfsk *cfg,
				    uint32_t data_len, uint32_t header_bits)
{
	uint32_t payload = cfg->fixed_len ? cfg->payload_len : data_len;
	uint64_t bits;

	bits = (uint64_t)(cfg->preamble_len + cfg->sync_word_len + payload +
			  (cfg->packet_crc_disable ? 0U : 2U)) *
	       BITS_PER_BYTE;
	if (!cfg->fixed_len) {
		bits += header_bits;
	}

	return (uint32_t)DIV_ROUND_UP(bits * MSEC_PER_SEC, cfg->bitrate);
}
