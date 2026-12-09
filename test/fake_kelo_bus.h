#ifndef KELOTULIP_TEST_FAKE_KELO_BUS_H
#define KELOTULIP_TEST_FAKE_KELO_BUS_H

#include <cassert>
#include <cstring>
#include <vector>

#include "kelo_tulip/PlatformDriver.h"

namespace kelo_test {

constexpr int kWheels = 4;
constexpr double kCycleMs = 1.0;

// A driver on the test's clock: recovery, ramp, command watchdog and stop all
// read it, so seconds pass in microseconds.
class ClockedDriver : public kelo::PlatformDriver {
public:
	ClockedDriver(const std::vector<kelo::WheelConfig>& configs, const std::vector<kelo::WheelData>& data)
		: kelo::PlatformDriver(configs, data) {}

	double nowMs() const override { return clockMs; }
	double clockMs = 0.0;
};

// Four KELOdrives as the driver sees them: a process image each, and a model
// of what the drive reports back for what it was commanded.
class FakeBus {
public:
	explicit FakeBus(kelo::DriveLayout layout = kelo::DriveLayout::Legacy174) : layout_(layout) {
		std::memset(slaves_, 0, sizeof(slaves_));
		std::memset(inputs_, 0, sizeof(inputs_));
		std::memset(outputs_, 0, sizeof(outputs_));
		for (int i = 1; i <= kWheels; i++) {
			slaves_[i].inputs = inputs_[i];
			slaves_[i].outputs = reinterpret_cast<uint8*>(&outputs_[i]);
			slaves_[i].Ibytes = static_cast<uint32>(kelo::driveInputBytes(layout));
			slaves_[i].Obytes = sizeof(rxpdo1_t);
			slaves_[i].state = EC_STATE_OPERATIONAL;
			slaves_[i].islost = FALSE;
		}
	}

	ec_slavet* slaves() { return slaves_; }
	const rxpdo1_t& command(int wheel) const { return outputs_[wheel + 1]; }
	// The wheel's input image in its layout; asking for the other layout is a test bug.
	txpdo1_t& report(int wheel) {
		assert(layout_ == kelo::DriveLayout::Legacy174);
		return *reinterpret_cast<txpdo1_t*>(inputs_[wheel + 1]);
	}
	txpdo_kd1xxa_t& reportKd1xxa(int wheel) {
		assert(layout_ == kelo::DriveLayout::Kd1xxa170);
		return *reinterpret_cast<txpdo_kd1xxa_t*>(inputs_[wheel + 1]);
	}
	// What the master finds in the slave list: the mapped sizes and the id.
	void setMappedSizes(int wheel, uint32 inputBytes, uint32 outputBytes) {
		slaves_[wheel + 1].Ibytes = inputBytes;
		slaves_[wheel + 1].Obytes = outputBytes;
	}
	void setProductId(int wheel, uint32 id) { slaves_[wheel + 1].eep_id = id; }
	kelo::DriveLayout layout() const { return layout_; }

	void loseSlave(int wheel) {
		slaves_[wheel + 1].islost = TRUE;
		lost_[wheel] = true;
		std::memset(inputs_[wheel + 1], 0, sizeof(inputs_[wheel + 1]));
	}
	// Back, as observed after a dropout: motor 2 not enabled until the drive
	// has been disabled and enabled again.
	void returnSlave(int wheel, bool comesBackStuck) {
		slaves_[wheel + 1].islost = FALSE;
		lost_[wheel] = false;
		stuck_[wheel] = comesBackStuck;
		sawDisable_[wheel] = false;
	}
	// The E-stop opens the emergency pair: the drive goes to safe torque off.
	// Closed again, it keeps EXT_DISABLE_ERR and the OSSD errors latched until
	// it has been disabled and then enabled.
	void openPair(int wheel) { pairOpen_[wheel] = true; }
	void closePair(int wheel) { pairOpen_[wheel] = false; }
	void setState(int wheel, int state) { slaves_[wheel + 1].state = static_cast<uint16>(state); }
	void setFault(int wheel, uint16_t extraBits) { faultBits_[wheel] = extraBits; }
	// A hub turning faster than commanded (pushed, or still braking).
	void setExtraSpeed(int wheel, float radPerSec) { extraSpeed_[wheel] = radPerSec; }
	void setCoastSpeed(int wheel, float radPerSec) { coastSpeed_[wheel] = radPerSec; }

	// What each drive reports after the driver's last command.
	void update() {
		for (int w = 0; w < kWheels; w++) {
			if (lost_[w])
				continue;
			const bool enabled = (outputs_[w + 1].command1 & (COM1_ENABLE1 | COM1_ENABLE2)) != 0;
			if (!enabled)
				sawDisable_[w] = true;
			if (stuck_[w] && enabled && sawDisable_[w])
				stuck_[w] = false;
			updatePair(w, enabled);
			const uint16_t status2 = pairOpen_[w] || pairLatched_[w] ? 51203 : 2051;
			uint16_t status1;
			if (pairOpen_[w]) {
				status1 = 5177;
			} else if (pairLatched_[w]) {
				status1 = 1085;
			} else if (stuck_[w]) {
				status1 = 61;
			} else {
				status1 = static_cast<uint16_t>((enabled ? 63 : 60) | faultBits_[w]);
			}
			// The hubs follow a drive with torque; one without reports what it
			// was told to coast at.
			const bool torque = enabled && !pairOpen_[w] && !pairLatched_[w];
			const rxpdo1_t& out = outputs_[w + 1];
			const float velocity1 = torque ? out.setpoint1 + extraSpeed_[w] : coastSpeed_[w];
			const float velocity2 = torque ? out.setpoint2 + extraSpeed_[w] : coastSpeed_[w];
			if (layout_ == kelo::DriveLayout::Legacy174) {
				txpdo1_t& in = report(w);
				in.status1 = status1;
				in.status2 = status2;
				in.voltage_bus = 51.5f;
				in.velocity_1 = velocity1;
				in.velocity_2 = velocity2;
			} else {
				txpdo_kd1xxa_t& in = reportKd1xxa(w);
				in.Status1 = status1;
				in.Status2 = status2;
				in.Sys_bus_voltage = 51.5f;
				in.M1_velocity = velocity1;
				in.M2_velocity = velocity2;
			}
		}
	}

private:
	void updatePair(int w, bool enabled) {
		if (pairOpen_[w]) {
			pairLatched_[w] = true;
			pairDisabledSinceClose_[w] = false;
		} else if (pairLatched_[w]) {
			if (!enabled)
				pairDisabledSinceClose_[w] = true;
			else if (pairDisabledSinceClose_[w])
				pairLatched_[w] = false;
		}
	}

	ec_slavet slaves_[kWheels + 1];
	// Large enough for either layout; the slave's Ibytes says how much is its image.
	alignas(8) uint8_t inputs_[kWheels + 1][sizeof(txpdo1_t)];
	rxpdo1_t outputs_[kWheels + 1];
	kelo::DriveLayout layout_;
	bool lost_[kWheels] = {};
	bool stuck_[kWheels] = {};
	bool sawDisable_[kWheels] = {};
	bool pairOpen_[kWheels] = {};
	bool pairLatched_[kWheels] = {};
	bool pairDisabledSinceClose_[kWheels] = {};
	uint16_t faultBits_[kWheels] = {};
	float extraSpeed_[kWheels] = {};
	float coastSpeed_[kWheels] = {};
};

inline std::vector<kelo::WheelConfig> fakeWheelConfigs() {
	std::vector<kelo::WheelConfig> configs;
	for (int i = 0; i < kWheels; i++) {
		kelo::WheelConfig c{};
		c.ethercatNumber = i + 1;
		c.x = (i < 2) ? 0.5 : -0.5;
		c.y = (i % 2) ? 0.25 : -0.25;
		c.a = 0.0;
		c.enable = true;
		c.reverseVelocity = false;
		configs.push_back(c);
	}
	return configs;
}

inline std::vector<kelo::WheelData> fakeWheelData() {
	return std::vector<kelo::WheelData>(kWheels, kelo::WheelData{true, false, false});
}

}  // namespace kelo_test

#endif  // KELOTULIP_TEST_FAKE_KELO_BUS_H
