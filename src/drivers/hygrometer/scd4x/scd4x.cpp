/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include "scd4x.h"

SCD4X::SCD4X(const I2CSPIDriverConfig &config) :
	I2C(config),
	I2CSPIDriver(config),
	_sample_perf(perf_alloc(PC_ELAPSED, MODULE_NAME": read")),
	_comms_errors(perf_alloc(PC_COUNT, MODULE_NAME": comms errors")),
	_crc_errors(perf_alloc(PC_COUNT, MODULE_NAME": crc errors"))
{
	_sensor_co2.device_id = get_device_id();
}

SCD4X::~SCD4X()
{
	ScheduleClear();
	perf_free(_sample_perf);
	perf_free(_comms_errors);
	perf_free(_crc_errors);
}

int SCD4X::probe()
{
	// The sensor keeps measuring across an MCU reset and ignores most commands while it does,
	// so always stop periodic measurement first. This is harmless if it was already idle.
	send_command(SCD4X_CMD_STOP_PERIODIC_MEASUREMENT);
	px4_usleep(SCD4X_STOP_PERIODIC_DELAY);

	if (send_command(SCD4X_CMD_GET_SERIAL_NUMBER) != PX4_OK) {
		return PX4_ERROR;
	}

	px4_usleep(SCD4X_READ_DELAY);

	uint16_t serial[3] {};

	if (read_words(serial, 3) != PX4_OK) {
		return PX4_ERROR;
	}

	_serial_number = ((uint64_t)serial[0] << 32) | ((uint64_t)serial[1] << 16) | serial[2];

	return PX4_OK;
}

int SCD4X::init()
{
	int ret = I2C::init();

	if (ret != PX4_OK) {
		PX4_DEBUG("I2C init failed");
		return ret;
	}

	ret = send_command(SCD4X_CMD_START_PERIODIC_MEASUREMENT);

	if (ret != PX4_OK) {
		PX4_ERR("start periodic measurement failed");
		return ret;
	}

	_last_measurement = hrt_absolute_time();
	_sensor_co2_pub.advertise();

	// First measurement is available after one full measurement interval
	_state = State::RequestDataReady;
	ScheduleDelayed(SCD4X_MEASUREMENT_INTERVAL);
	return PX4_OK;
}

void SCD4X::RunImpl()
{
	switch (_state) {
	case State::RequestDataReady:
		if (hrt_elapsed_time(&_last_measurement) > SCD4X_MEASUREMENT_TIMEOUT) {
			// Sensor may have been power cycled, restart periodic measurement (NACKed if already running)
			send_command(SCD4X_CMD_START_PERIODIC_MEASUREMENT);
			_last_measurement = hrt_absolute_time();
			ScheduleDelayed(SCD4X_MEASUREMENT_INTERVAL);
			return;
		}

		if (send_command(SCD4X_CMD_GET_DATA_READY_STATUS) != PX4_OK) {
			break;
		}

		_state = State::ReadDataReady;
		ScheduleDelayed(SCD4X_READ_DELAY);
		return;

	case State::ReadDataReady: {
			uint16_t status = 0;

			if (read_words(&status, 1) != PX4_OK) {
				break;
			}

			// Data is ready if any of the lower 11 bits are set
			if ((status & 0x07FF) == 0) {
				_state = State::RequestDataReady;
				ScheduleDelayed(SCD4X_DATA_READY_POLL_INTERVAL);
				return;
			}

			if (send_command(SCD4X_CMD_READ_MEASUREMENT) != PX4_OK) {
				break;
			}

			_state = State::ReadMeasurement;
			ScheduleDelayed(SCD4X_READ_DELAY);
			return;
		}

	case State::ReadMeasurement: {
			perf_begin(_sample_perf);
			const hrt_abstime timestamp_sample = hrt_absolute_time();
			uint16_t data[3] {};
			const int ret = read_words(data, 3);
			perf_end(_sample_perf);

			if (ret != PX4_OK) {
				break;
			}

			_last_measurement = timestamp_sample;

			_sensor_co2.timestamp_sample = timestamp_sample;
			_sensor_co2.co2 = data[0];
			_sensor_co2.temperature = -45.f + 175.f * data[1] / 65535.f;
			_sensor_co2.humidity = 100.f * data[2] / 65535.f;
			_sensor_co2.timestamp = hrt_absolute_time();
			_sensor_co2_pub.publish(_sensor_co2);

			// Next sample is not due for a while, wake up shortly before it
			_state = State::RequestDataReady;
			ScheduleDelayed(SCD4X_MEASUREMENT_INTERVAL - 500_ms);
			return;
		}
	}

	// Communication failed, start over
	perf_count(_comms_errors);
	_state = State::RequestDataReady;
	ScheduleDelayed(1_s);
}

int SCD4X::send_command(uint16_t command)
{
	const uint8_t cmd[2] = {(uint8_t)(command >> 8), (uint8_t)(command & 0xFF)};
	return transfer(cmd, sizeof(cmd), nullptr, 0);
}

int SCD4X::read_words(uint16_t *words, unsigned num_words)
{
	// Each 16 bit word is followed by a CRC byte
	uint8_t buffer[9] {};

	if (num_words * 3 > sizeof(buffer)) {
		return PX4_ERROR;
	}

	if (transfer(nullptr, 0, buffer, num_words * 3) != PX4_OK) {
		return PX4_ERROR;
	}

	for (unsigned i = 0; i < num_words; i++) {
		const uint8_t *word = &buffer[3 * i];

		if (crc8(word, 2) != word[2]) {
			perf_count(_crc_errors);
			return PX4_ERROR;
		}

		words[i] = (word[0] << 8) | word[1];
	}

	return PX4_OK;
}

uint8_t SCD4X::crc8(const uint8_t *data, unsigned len)
{
	// Sensirion CRC-8: polynomial 0x31, init 0xFF
	uint8_t crc = 0xFF;

	for (unsigned i = 0; i < len; i++) {
		crc ^= data[i];

		for (int bit = 0; bit < 8; bit++) {
			crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : (crc << 1);
		}
	}

	return crc;
}
