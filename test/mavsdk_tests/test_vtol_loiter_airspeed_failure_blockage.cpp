/****************************************************************************
 *
 *   Copyright (c) 2023 PX4 Development Team. All rights reserved.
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

#include "autopilot_tester.h"
#include "autopilot_tester_failure.h"


TEST_CASE("Fly VTOL Loiter with airspeed failure", "[vtol_airspeed_fail]")
{
	AutopilotTesterFailure tester;
	tester.connect(connection_url);
	tester.wait_until_ready();

	tester.enable_fixedwing_mectrics();

	// configuration
	const float takeoff_altitude = 10.f;
	tester.set_takeoff_altitude(takeoff_altitude);

	tester.load_qgc_mission_raw_and_move_here("test/mavsdk_tests/vtol_mission_straight_south.plan");
	tester.arm();

	tester.takeoff();
	tester.wait_until_altitude(takeoff_altitude, std::chrono::seconds(30));
	tester.transition_to_fixedwing();


	// tester.wait_until_altitude(50.f, std::chrono::seconds(30));
	std::this_thread::sleep_for(std::chrono::seconds(10));
	tester.inject_failure(mavsdk::Failure::FailureUnit::SensorAirspeed, mavsdk::Failure::FailureType::Wrong, 0,
			      mavsdk::Failure::Result::Success);


	std::this_thread::sleep_for(std::chrono::seconds(10));

	tester.check_airspeed_is_invalid(); // it's enough to check once after landing, as invalidation is permanent
}

TEST_CASE("VTOL with a pitot that reads high", "[vtol_airspeed_fail]")
{
	AutopilotTester tester;
	tester.connect(connection_url);
	tester.wait_until_ready();

	tester.enable_fixedwing_mectrics();

	// lift check fitted to this model in healthy flight
	tester.set_param_float("ASPD_LIFT_K0", 0.05f);
	tester.set_param_float("ASPD_LIFT_K1", 0.8f);

	const float takeoff_altitude = 10.f;
	tester.set_takeoff_altitude(takeoff_altitude);

	// sensors only applies parameter changes while disarmed, every 0.5 s
	const auto sensors_param_update_time = std::chrono::seconds(1);

	// Flight 1: the pitot reads about 9 m/s high in cruise, but stays under the hover limit.
	// Trim and transition airspeed are raised, so the true airspeed stays close to normal.
	// The higher maximum also lets the second flight arm with its sealed pitot.
	const float high_pitot_pressure_pa = 220.f;
	tester.set_param_float("SENS_DPRES_OFF", -high_pitot_pressure_pa);
	tester.set_param_float("FW_AIRSPD_MAX", 30.f);
	tester.set_param_float("FW_AIRSPD_TRIM", 24.f);
	tester.set_param_float("VT_ARSP_TRANS", 22.f);
	tester.sleep_for(sensors_param_update_time);

	tester.arm();
	tester.takeoff();
	tester.wait_until_altitude(takeoff_altitude, std::chrono::seconds(30));
	tester.check_airspeed_is_valid();

	tester.transition_to_fixedwing();
	tester.wait_until_fixedwing(std::chrono::seconds(30));

	// the lift check waits 5 s, filters for about 3 s and then needs 2 s to fail
	const auto lift_check_time = std::chrono::seconds(15);
	tester.sleep_for(lift_check_time);
	tester.check_airspeed_is_invalid();

	tester.transition_to_multicopter();
	tester.land();
	tester.wait_until_disarmed();

	// Flight 2: a pitot sealed on the ground reads high in hover, as after about 40 m of climb.
	// The airspeed may turn valid again only now, so the first landing does not use the high pitot.
	const float sealed_pitot_pressure_pa = 500.f;
	tester.set_param_float("SENS_DPRES_OFF", -sealed_pitot_pressure_pa);
	const int airspeed_valid_again_delay_s = 5;
	tester.set_param_int("ASPD_FS_T_START", airspeed_valid_again_delay_s);
	tester.sleep_for(std::chrono::seconds(2 * airspeed_valid_again_delay_s));
	tester.check_airspeed_is_valid();

	tester.arm();
	tester.takeoff();
	tester.wait_until_altitude(takeoff_altitude, std::chrono::seconds(30));

	// the hover check filters the airspeed for 3 s
	const auto hover_check_time = std::chrono::seconds(5);
	tester.sleep_for(hover_check_time);
	tester.check_airspeed_is_invalid();
}
