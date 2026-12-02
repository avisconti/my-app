#include <zephyr/kernel.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/rtio/rtio.h>

#define PRESSURE_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(st_lps22df)

#if !DT_NODE_EXISTS(PRESSURE_NODE)
#error "No enabled LPS22DF node found"
#endif

static const struct device *const sensor = DEVICE_DT_GET(PRESSURE_NODE);

SENSOR_DT_READ_IODEV(pressure_iodev, PRESSURE_NODE,
		    {SENSOR_CHAN_PRESS, 0},
		    {SENSOR_CHAN_AMBIENT_TEMP, 0});

RTIO_DEFINE(read_rtio, 4, 4);

static int print_reading(const struct sensor_decoder_api *decoder,
			 const uint8_t *buffer, enum sensor_channel channel,
			 const char *name, const char *unit)
{
	struct sensor_chan_spec chan = {
		.chan_type = channel,
		.chan_idx = 0,
	};
	struct sensor_q31_data out = {0};
	uint32_t fit = 0;
	int ret;

	ret = decoder->decode(buffer, chan, &fit, 1, &out);
	if (ret != 1) {
		printk("%s decode failed: %d\n", name, ret);
		return ret < 0 ? ret : -EIO;
	}

	printk("%s: %" PRIsensor_q31_data " %s\n",
	       name, PRIsensor_q31_data_arg(out, 0), unit);
	return 0;
}

int main(void)
{
	const struct sensor_decoder_api *decoder;
	struct sensor_value odr = {.val1 = 25, .val2 = 0};
	uint8_t buffer[64] __aligned(8);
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

	/* Enable continuous measurements before reading output registers. */
	ret = sensor_attr_set(sensor, SENSOR_CHAN_ALL,
			      SENSOR_ATTR_SAMPLING_FREQUENCY, &odr);
	if (ret != 0) {
		printk("Set ODR failed: %d\n", ret);
		return 0;
	}

	k_sleep(K_MSEC(200));

	while (true) {
		ret = sensor_read(&pressure_iodev, &read_rtio,
				  buffer, sizeof(buffer));
		if (ret != 0) {
			printk("Read failed: %d\n", ret);
		} else {
			(void)print_reading(decoder, buffer, SENSOR_CHAN_PRESS,
					    "Pressure", "kPa");
			(void)print_reading(decoder, buffer,
					    SENSOR_CHAN_AMBIENT_TEMP,
					    "Temperature", "deg C");
		}

		k_sleep(K_SECONDS(1));
	}

	return 0;
}
