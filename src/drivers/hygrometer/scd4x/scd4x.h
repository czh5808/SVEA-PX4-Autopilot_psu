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

/**
 * @file scd4x.h
 *
 * Driver for the Sensirion SCD4x (SCD40/SCD41) CO2, temperature and humidity sensor connected via I2C.
 * Command set based on the Sensirion SCD4x datasheet and the MicroPython_SCD4X library.
 */

#pragma once

#include <stdint.h>
#include <drivers/device/i2c.h>
#include <drivers/drv_hrt.h>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/i2c_spi_buses.h>
#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/sensor_co2.h>

using namespace time_literals;

static constexpr uint8_t SCD4X_I2C_ADDRESS = 0x62;

// 16 bit commands, sent MSB first
static constexpr uint16_t SCD4X_CMD_START_PERIODIC_MEASUREMENT = 0x21B1;
static constexpr uint16_t SCD4X_CMD_READ_MEASUREMENT = 0xEC05;
static constexpr uint16_t SCD4X_CMD_STOP_PERIODIC_MEASUREMENT = 0x3F86;
static constexpr uint16_t SCD4X_CMD_GET_DATA_READY_STATUS = 0xE4B8;
static constexpr uint16_t SCD4X_CMD_GET_SERIAL_NUMBER = 0x3682;

// Execution times before a response can be read or the next command is accepted
static constexpr hrt_abstime SCD4X_READ_DELAY = 1_ms;
static constexpr hrt_abstime SCD4X_STOP_PERIODIC_DELAY = 500_ms;

// Periodic mode produces a new measurement every 5 s
static constexpr hrt_abstime SCD4X_MEASUREMENT_INTERVAL = 5_s;
static constexpr hrt_abstime SCD4X_DATA_READY_POLL_INTERVAL = 250_ms;

// Restart periodic measurement if no sample arrived for this long (e.g. after a sensor power cycle)
static constexpr hrt_abstime SCD4X_MEASUREMENT_TIMEOUT = 15_s;

class SCD4X : public device::I2C, public I2CSPIDriver<SCD4X>
{
public:
	SCD4X(const I2CSPIDriverConfig &config);
	~SCD4X() override;

	int init() override;
	int probe() override;
	void RunImpl();
	static void print_usage();

protected:
	void print_status() override;

private:
	enum class State : uint8_t {
		RequestDataReady,
		ReadDataReady,
		ReadMeasurement,
	};

	int send_command(uint16_t command);
	int read_words(uint16_t *words, unsigned num_words);
	static uint8_t crc8(const uint8_t *data, unsigned len);

	uORB::PublicationMulti<sensor_co2_s> _sensor_co2_pub{ORB_ID(sensor_co2)};

	sensor_co2_s _sensor_co2{};
	State _state{State::RequestDataReady};
	hrt_abstime _last_measurement{0};
	uint64_t _serial_number{0};

	perf_counter_t _sample_perf;
	perf_counter_t _comms_errors;
	perf_counter_t _crc_errors;
};
