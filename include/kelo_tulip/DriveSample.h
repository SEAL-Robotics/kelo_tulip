#ifndef KELOTULIP_DRIVESAMPLE_H_
#define KELOTULIP_DRIVESAMPLE_H_

#include <cstddef>
#include <cstdint>
#include <cstring>

extern "C" {
#include "kelo_tulip/soem/ethercattype.h"
#include "kelo_tulip/KeloDriveAPI.h"
}

namespace kelo {

// The TxPDO a drive sends comes in two layouts, chosen by the drive firmware.
// Both have the same RxPDO. The layout is read from the slave's mapped sizes at
// start-up and never guessed from the product id: a size no layout has means
// the struct would read the wrong bytes, so the driver refuses to start.
enum class DriveLayout : std::uint8_t {
	Legacy174,  // txpdo1_t
	Kd1xxa170,  // txpdo_kd1xxa_t
};

inline const char* driveLayoutName(DriveLayout layout) {
	return layout == DriveLayout::Legacy174 ? "174-byte (txpdo1_t)" : "170-byte (txpdo_kd1xxa_t)";
}

inline std::size_t driveInputBytes(DriveLayout layout) {
	return layout == DriveLayout::Legacy174 ? sizeof(txpdo1_t) : sizeof(txpdo_kd1xxa_t);
}

// False for any pair of mapped sizes that is not exactly one known layout.
inline bool driveLayoutFromSizes(std::uint32_t inputBytes, std::uint32_t outputBytes, DriveLayout& layout) {
	if (outputBytes != sizeof(rxpdo1_t))
		return false;
	if (inputBytes == sizeof(txpdo1_t))
		layout = DriveLayout::Legacy174;
	else if (inputBytes == sizeof(txpdo_kd1xxa_t))
		layout = DriveLayout::Kd1xxa170;
	else
		return false;
	return true;
}

// What the driver reads from a drive, whichever layout sent it. Names follow
// txpdo1_t, so the ROS message that publishes it is unchanged.
//
// The first block is read by the driver and exists in both layouts. The second
// block is only published: the legacy layout fills it from its own fields, the
// 170-byte layout fills what it has an entry for (the temperatures, the bus
// current) and leaves the rest zero (phase currents and voltages, d-axis
// current, IMU slots), since it carries no such quantities.
struct DriveSample {
	std::uint16_t ddata = 0;
	std::uint16_t status1 = 0;
	std::uint16_t status2 = 0;
	std::uint64_t sensor_ts = 0;    // ns, a new value for every sample the drive takes
	std::uint64_t setpoint_ts = 0;  // ns, advances with every process data update
	float encoder_1 = 0.0f;         // rad
	float velocity_1 = 0.0f;        // rad/s
	float encoder_2 = 0.0f;
	float velocity_2 = 0.0f;
	float current_1_q = 0.0f;       // normalised torque, -1..+1, not amps
	float current_2_q = 0.0f;
	float encoder_pivot = 0.0f;     // rad
	float velocity_pivot = 0.0f;    // rad/s
	float voltage_bus = 0.0f;       // V

	float current_1_d = 0.0f, current_1_u = 0.0f, current_1_v = 0.0f, current_1_w = 0.0f;
	float voltage_1 = 0.0f, voltage_1_u = 0.0f, voltage_1_v = 0.0f, voltage_1_w = 0.0f;
	float temperature_1 = 0.0f;  // raw drive value
	float current_2_d = 0.0f, current_2_u = 0.0f, current_2_v = 0.0f, current_2_w = 0.0f;
	float voltage_2 = 0.0f, voltage_2_u = 0.0f, voltage_2_v = 0.0f, voltage_2_w = 0.0f;
	float temperature_2 = 0.0f;
	std::uint64_t imu_ts = 0;
	float accel_x = 0.0f, accel_y = 0.0f, accel_z = 0.0f;
	float gyro_x = 0.0f, gyro_y = 0.0f, gyro_z = 0.0f;
	float temperature_imu = 0.0f;  // control board, degC
	float pressure = 0.0f;         // power stage, raw drive value
	float current_in = 0.0f;       // bus current, A
};

// Reads exactly driveInputBytes(layout) bytes at `image`, which the caller has
// checked against the slave's Ibytes.
inline DriveSample decodeDriveInput(const void* image, DriveLayout layout) {
	DriveSample s;
	if (layout == DriveLayout::Legacy174) {
		txpdo1_t in;
		std::memcpy(&in, image, sizeof(in));
		s.ddata = in.ddata;
		s.status1 = in.status1;
		s.status2 = in.status2;
		s.sensor_ts = in.sensor_ts;
		s.setpoint_ts = in.setpoint_ts;
		s.encoder_1 = in.encoder_1;
		s.velocity_1 = in.velocity_1;
		s.current_1_d = in.current_1_d;
		s.current_1_q = in.current_1_q;
		s.current_1_u = in.current_1_u;
		s.current_1_v = in.current_1_v;
		s.current_1_w = in.current_1_w;
		s.voltage_1 = in.voltage_1;
		s.voltage_1_u = in.voltage_1_u;
		s.voltage_1_v = in.voltage_1_v;
		s.voltage_1_w = in.voltage_1_w;
		s.temperature_1 = in.temperature_1;
		s.encoder_2 = in.encoder_2;
		s.velocity_2 = in.velocity_2;
		s.current_2_d = in.current_2_d;
		s.current_2_q = in.current_2_q;
		s.current_2_u = in.current_2_u;
		s.current_2_v = in.current_2_v;
		s.current_2_w = in.current_2_w;
		s.voltage_2 = in.voltage_2;
		s.voltage_2_u = in.voltage_2_u;
		s.voltage_2_v = in.voltage_2_v;
		s.voltage_2_w = in.voltage_2_w;
		s.temperature_2 = in.temperature_2;
		s.encoder_pivot = in.encoder_pivot;
		s.velocity_pivot = in.velocity_pivot;
		s.voltage_bus = in.voltage_bus;
		s.imu_ts = in.imu_ts;
		s.accel_x = in.accel_x;
		s.accel_y = in.accel_y;
		s.accel_z = in.accel_z;
		s.gyro_x = in.gyro_x;
		s.gyro_y = in.gyro_y;
		s.gyro_z = in.gyro_z;
		s.temperature_imu = in.temperature_imu;
		s.pressure = in.pressure;
		s.current_in = in.current_in;
		return s;
	}

	txpdo_kd1xxa_t in;
	std::memcpy(&in, image, sizeof(in));
	s.ddata = in.Ddata;
	s.status1 = in.Status1;
	s.status2 = in.Status2;
	s.sensor_ts = in.Loop_ts;
	s.setpoint_ts = in.Ecat_ts;
	s.encoder_1 = in.M1_position;
	s.velocity_1 = in.M1_velocity;
	s.encoder_2 = in.M2_position;
	s.velocity_2 = in.M2_velocity;
	s.current_1_q = in.M1_torque;
	s.current_2_q = in.M2_torque;
	s.encoder_pivot = in.Pivot_position;
	s.velocity_pivot = in.Pivot_velocity;
	s.voltage_bus = in.Sys_bus_voltage;
	s.temperature_1 = in.M1_temperature;
	s.temperature_2 = in.M2_temperature;
	s.temperature_imu = in.Sys_board_temperature;
	s.pressure = in.Sys_ps_temperature;
	s.current_in = in.Sys_bus_current;
	return s;
}

// Command1 for an enabled or disabled drive. The older firmware has always
// been sent the velocity-mode bits too; the 170-byte layout takes B1:B0 only
// and requires every other bit to be 0.
inline std::uint16_t driveCommand1(DriveLayout layout, bool enabled) {
	const std::uint16_t enable = enabled ? (COM1_ENABLE1 | COM1_ENABLE2) : 0;
	return layout == DriveLayout::Legacy174 ? static_cast<std::uint16_t>(enable | COM1_MODE_VELOCITY) : enable;
}

// The setpoint timestamp field: reserved in the 170-byte layout, where it
// stays 0.
inline std::uint64_t driveCommandTimestamp(DriveLayout layout, std::uint64_t sensorTs) {
	return layout == DriveLayout::Legacy174 ? sensorTs + 100 * 1000 : 0;
}

}  // namespace kelo

#endif  // KELOTULIP_DRIVESAMPLE_H_
