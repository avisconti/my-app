/*
 * Copyright (c) 2026 STMicroelectronics
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/rtio/rtio.h>

#define PRESSURE_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(st_lps22df)

#if !DT_NODE_EXISTS(PRESSURE_NODE)
#error "No enabled LPS22DF node found"
#endif

#if !DT_NODE_HAS_PROP(PRESSURE_NODE, drdy_gpios)
#error "LPS22DF FIFO streaming requires drdy-gpios"
#endif

static const struct device *const sensor = DEVICE_DT_GET(PRESSURE_NODE);

SENSOR_DT_STREAM_IODEV(pressure_iodev, PRESSURE_NODE,
		      {SENSOR_TRIG_FIFO_WATERMARK, SENSOR_STREAM_DATA_INCLUDE});

/*
 * One 512-byte block holds the driver's FIFO header and up to
 * 128 three-byte pressure samples. Multiple blocks allow acquisition
 * to continue while the application prints the preceding batch.
 */
RTIO_DEFINE_WITH_MEMPOOL(stream_rtio, 4, 8, 8, 512, 8);

static int print_pressure_batch(const struct sensor_decoder_api *decoder,
				const uint8_t *buffer, uint32_t batch)
{
	struct sensor_chan_spec channel = {
		.chan_type = SENSOR_CHAN_PRESS,
		.chan_idx = 0,
	};
	uint16_t frames = 0;
	uint32_t fit = 0;
	int ret;

	if (!decoder->has_trigger(buffer, SENSOR_TRIG_FIFO_WATERMARK)) {
		printk("Batch %u: missing FIFO watermark event\n", batch);
		return -EIO;
	}

	ret = decoder->get_frame_count(buffer, channel, &frames);
	if (ret != 0) {
		printk("Get pressure frame count failed: %d\n", ret);
		return ret;
	}
	if (frames == 0) {
		printk("Batch %u: no pressure samples\n", batch);
		return -ENODATA;
	}

	printk("FIFO batch %u: %u pressure samples\n", batch, frames);

	while (fit < frames) {
		struct sensor_q31_data out = {0};
		uint32_t previous_fit = fit;

		/* Decode one sample into storage sized for one reading. */
		ret = decoder->decode(buffer, channel, &fit, 1, &out);
		if (ret != 1 || fit <= previous_fit) {
			printk("Pressure decode failed: %d, iterator %u\n", ret, fit);
			return ret < 0 ? ret : -EIO;
		}

		printk("Pressure: %" PRIsensor_q31_data " kPa\n",
		       PRIsensor_q31_data_arg(out, 0));
	}

	return 0;
}

int main(void)
{
	const struct sensor_decoder_api *decoder;
	struct sensor_value odr = {.val1 = 25, .val2 = 0};
	uint32_t batch = 0;
	int ret;

	if (!device_is_ready(sensor)) {
		printk("LPS22DF is not ready\n");
		return 0;
	}

	ret = sensor_get_decoder(sensor, &decoder);
	if (ret != 0) {
		printk("Get decoder failed: %d\n", ret);
		return 0;
	}

	/* Configure before starting the stream, never during acquisition. */
	ret = sensor_attr_set(sensor, SENSOR_CHAN_ALL,
			      SENSOR_ATTR_SAMPLING_FREQUENCY, &odr);
	if (ret != 0) {
		printk("Set ODR failed: %d\n", ret);
		return 0;
	}

	printk("Starting %s FIFO watermark stream at 25 Hz\n", sensor->name);
	printk("Watermark: %u pressure samples\n",
	       (unsigned int)DT_PROP(PRESSURE_NODE, fifo_watermark));
	printk("Cancellation/restart are not tested; reset the board to stop\n");

	ret = sensor_stream(&pressure_iodev, &stream_rtio, NULL, NULL);
	if (ret != 0) {
		printk("Start stream failed: %d\n", ret);
		return 0;
	}

	for (;;) {
		struct rtio_cqe *cqe;
		uint8_t *buffer = NULL;
		uint32_t buffer_len = 0;
		int result;
		int buffer_ret;
		int64_t deadline = k_uptime_get() + 10000;

		/* A bounded wait makes missing FIFO interrupts visible. */
		do {
			cqe = rtio_cqe_consume(&stream_rtio);
			if (cqe == NULL) {
				k_sleep(K_MSEC(1));
			}
		} while (cqe == NULL && k_uptime_get() < deadline);

		if (cqe == NULL) {
			printk("No completion within 10 seconds; reset the board\n");
			return 0;
		}

		result = cqe->result;
		buffer_ret = rtio_cqe_get_mempool_buffer(
			&stream_rtio, cqe, &buffer, &buffer_len);
		rtio_cqe_release(&stream_rtio, cqe);

		if (result == 0 && buffer_ret == 0 && buffer != NULL) {
			ret = print_pressure_batch(decoder, buffer, ++batch);
			if (ret != 0) {
				printk("Batch processing failed: %d\n", ret);
			}
		} else {
			printk("Stream completion: result %d, buffer result %d\n",
			       result, buffer_ret);
		}

		if (buffer_ret == 0 && buffer != NULL) {
			rtio_release_buffer(&stream_rtio, buffer, buffer_len);
		}

		if (result < 0) {
			printk("Stream terminated; reset the board before restarting\n");
			return 0;
		}
	}
}
