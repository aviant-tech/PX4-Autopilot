/****************************************************************************
 *
 *   Copyright (C) 2026 PX4 Development Team. All rights reserved.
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

// to run: make tests TESTFILTER=FailureDetector

#include <gtest/gtest.h>
#include <drivers/drv_hrt.h>
#include <lib/parameters/param.h>
#include <uORB/Publication.hpp>
#include "FailureDetector.hpp"

using namespace time_literals;

static constexpr float ALT_LOSS_LIMIT = 20.f;     // FD_MR_ALOS_LIM [m]
static constexpr float START_Z = -60.f;           // NED, 60 m up [m]
static constexpr float HEIGHT_RESET = 25.f;       // EKF height reset larger than the limit [m]
static constexpr float HOVER_TIME = 1.f;          // settled hover before the reset [s]
static constexpr hrt_abstime DT = 10_ms;
static constexpr float DT_S = DT * 1e-6f;

static constexpr int steps(float time_s) { return static_cast<int>(time_s / DT_S); }

class FailureDetectorTester : public FailureDetector
{
public:
	FailureDetectorTester() : FailureDetector(nullptr) {}
	using FailureDetector::updateParams;
};

class FailureDetectorTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		param_control_autosave(false); // the test has no hrt to schedule the autosave on
		setParam("FD_MR_ALOS_LIM", ALT_LOSS_LIMIT);
		_detector.updateParams();
		_vtol_status.vehicle_vtol_state = vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC;
	}

	static void setParam(const char *name, float value)
	{
		param_set(param_find(name), &value);
	}

	// one sample of drone height z, sink speed vz and setpoint z, returns the altitude loss flag
	bool step(float z, float vz, float setpoint_z, uint8_t z_reset_counter = 0, float delta_z = 0.f)
	{
		_time += DT;
		vehicle_local_position_setpoint_s setpoint{};
		setpoint.timestamp = _time;
		setpoint.z = setpoint_z;
		_setpoint_pub.publish(setpoint);

		vehicle_local_position_s position{};
		position.timestamp = _time;
		position.z = z;
		position.vz = vz;
		position.z_valid = true;
		position.v_z_valid = true;
		position.z_reset_counter = z_reset_counter;
		position.delta_z = delta_z;
		_position_pub.publish(position);

		_detector.update(_vehicle_status, _control_mode, _vtol_status);
		return _detector.getStatusFlags().mr_altloss;
	}

	FailureDetectorTester _detector;
	vehicle_status_s _vehicle_status{};
	vehicle_control_mode_s _control_mode{};
	vtol_vehicle_status_s _vtol_status{};
	hrt_abstime _time{1_s};
	uORB::Publication<vehicle_local_position_s> _position_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<vehicle_local_position_setpoint_s> _setpoint_pub{ORB_ID(vehicle_local_position_setpoint)};
};

TEST_F(FailureDetectorTest, HeightResetDoesNotTrigger)
{
	// hover, then the EKF height jumps down by more than the limit, with the setpoint not shifted yet
	for (int i = 0; i < steps(HOVER_TIME); i++) {
		ASSERT_FALSE(step(START_Z, 0.f, START_Z));
	}

	EXPECT_FALSE(step(START_Z + HEIGHT_RESET, 0.f, START_Z, 1, HEIGHT_RESET));
	EXPECT_FALSE(step(START_Z + HEIGHT_RESET, 0.f, START_Z + HEIGHT_RESET, 1));
}
