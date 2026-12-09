#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>

#include "fake_kelo_bus.h"
#include "kelo_tulip/DriveSample.h"
#include "kelo_tulip/PlatformDriver.h"

namespace {

using kelo::DriveLayout;
using kelo_test::ClockedDriver;
using kelo_test::FakeBus;
using kelo_test::kCycleMs;
using kelo_test::kWheels;

// Values written at byte offsets taken from the drives' documents, not from the
// structs, so a struct with a field in the wrong place fails here.
template <typename T>
void put(std::uint8_t* image, std::size_t offset, T value) {
	std::memcpy(image + offset, &value, sizeof(value));
}

constexpr std::uint16_t kStatus1 = 63;
constexpr std::uint16_t kStatus2 = 2051;
constexpr std::uint64_t kLoopTs = 123456789012ULL;
constexpr std::uint64_t kEcatTs = 123456790000ULL;

std::array<std::uint8_t, 174> legacyImage() {
	std::array<std::uint8_t, 174> img{};
	std::uint8_t* p = img.data();
	put<std::uint16_t>(p, 2, kStatus1);
	put<std::uint16_t>(p, 4, kStatus2);
	put<std::uint64_t>(p, 6, kLoopTs);
	put<std::uint64_t>(p, 14, kEcatTs);
	put<float>(p, 22, 1.25f);    // motor 1 position
	put<float>(p, 26, -3.5f);    // motor 1 velocity
	put<float>(p, 34, 0.25f);    // motor 1 torque
	put<float>(p, 66, 2100.0f);  // motor 1 temperature
	put<float>(p, 70, 2.5f);     // motor 2 position
	put<float>(p, 74, 4.5f);     // motor 2 velocity
	put<float>(p, 82, -0.5f);    // motor 2 torque
	put<float>(p, 114, 2200.0f); // motor 2 temperature
	put<float>(p, 118, 5.75f);   // pivot position
	put<float>(p, 122, 0.125f);  // pivot velocity
	put<float>(p, 126, 51.5f);   // bus voltage
	put<float>(p, 162, 41.0f);   // board temperature
	put<float>(p, 166, 1900.0f); // power stage temperature
	put<float>(p, 170, 6.5f);    // bus current
	return img;
}

std::array<std::uint8_t, 170> kd1xxaImage() {
	std::array<std::uint8_t, 170> img{};
	std::uint8_t* p = img.data();
	put<std::uint16_t>(p, 2, kStatus1);
	put<std::uint16_t>(p, 4, kStatus2);
	put<std::uint64_t>(p, 6, kLoopTs);
	put<std::uint64_t>(p, 14, kEcatTs);
	put<float>(p, 22, 1.25f);
	put<float>(p, 26, -3.5f);
	put<float>(p, 30, 0.25f);
	put<float>(p, 34, 2100.0f);
	put<float>(p, 58, 2.5f);
	put<float>(p, 62, 4.5f);
	put<float>(p, 66, -0.5f);
	put<float>(p, 70, 2200.0f);
	put<float>(p, 94, 5.75f);
	put<float>(p, 98, 0.125f);
	put<float>(p, 102, 51.5f);
	put<float>(p, 106, 6.5f);
	put<float>(p, 110, 41.0f);
	put<float>(p, 114, 1900.0f);
	return img;
}

void expectSamePhysicalSample(const kelo::DriveSample& a, const kelo::DriveSample& b) {
	EXPECT_EQ(a.status1, b.status1);
	EXPECT_EQ(a.status2, b.status2);
	EXPECT_EQ(a.sensor_ts, b.sensor_ts);
	EXPECT_EQ(a.setpoint_ts, b.setpoint_ts);
	EXPECT_EQ(a.encoder_1, b.encoder_1);
	EXPECT_EQ(a.velocity_1, b.velocity_1);
	EXPECT_EQ(a.encoder_2, b.encoder_2);
	EXPECT_EQ(a.velocity_2, b.velocity_2);
	EXPECT_EQ(a.current_1_q, b.current_1_q);
	EXPECT_EQ(a.current_2_q, b.current_2_q);
	EXPECT_EQ(a.encoder_pivot, b.encoder_pivot);
	EXPECT_EQ(a.velocity_pivot, b.velocity_pivot);
	EXPECT_EQ(a.voltage_bus, b.voltage_bus);
	EXPECT_EQ(a.temperature_1, b.temperature_1);
	EXPECT_EQ(a.temperature_2, b.temperature_2);
	EXPECT_EQ(a.temperature_imu, b.temperature_imu);
	EXPECT_EQ(a.pressure, b.pressure);
	EXPECT_EQ(a.current_in, b.current_in);
}

TEST(DriveLayoutDecode, bothLayoutsGiveTheSameSampleForTheSamePhysicalValues) {
	const auto legacy = legacyImage();
	const auto kd1xxa = kd1xxaImage();
	const kelo::DriveSample a = kelo::decodeDriveInput(legacy.data(), DriveLayout::Legacy174);
	const kelo::DriveSample b = kelo::decodeDriveInput(kd1xxa.data(), DriveLayout::Kd1xxa170);

	expectSamePhysicalSample(a, b);
	// The values themselves, so two decoders that agree on garbage do not pass.
	EXPECT_EQ(b.status1, kStatus1);
	EXPECT_EQ(b.sensor_ts, kLoopTs);
	EXPECT_EQ(b.setpoint_ts, kEcatTs);
	EXPECT_EQ(b.encoder_2, 2.5f);
	EXPECT_EQ(b.velocity_2, 4.5f);
	EXPECT_EQ(b.current_1_q, 0.25f);
	EXPECT_EQ(b.current_2_q, -0.5f);
	EXPECT_EQ(b.encoder_pivot, 5.75f);
	EXPECT_EQ(b.voltage_bus, 51.5f);
}

TEST(DriveLayoutDecode, aReservedEntryOfTheNewLayoutIsNotTakenForAMeasurement) {
	auto img = kd1xxaImage();
	put<float>(img.data(), 38, 7.0f);   // M1_mv1
	put<float>(img.data(), 118, 9.0f);  // Gen_mv1
	const kelo::DriveSample s = kelo::decodeDriveInput(img.data(), DriveLayout::Kd1xxa170);
	EXPECT_EQ(s.current_1_u, 0.0f);
	EXPECT_EQ(s.imu_ts, 0u);
	EXPECT_EQ(s.accel_x, 0.0f);
	EXPECT_EQ(s.encoder_pivot, 5.75f);
}

struct SizeCase {
	std::uint32_t in, out;
	bool ok;
	DriveLayout layout;
};

TEST(DriveLayoutSizes, onlyExactlyTheTwoKnownPairsAreAccepted) {
	const SizeCase cases[] = {
		{174, 38, true, DriveLayout::Legacy174},
		{170, 38, true, DriveLayout::Kd1xxa170},
		{172, 38, false, DriveLayout::Legacy174},
		{178, 38, false, DriveLayout::Legacy174},
		{174, 34, false, DriveLayout::Legacy174},
		{170, 40, false, DriveLayout::Legacy174},
		{0, 0, false, DriveLayout::Legacy174},
		{38, 174, false, DriveLayout::Legacy174},
	};
	for (const SizeCase& c : cases) {
		DriveLayout layout = DriveLayout::Legacy174;
		EXPECT_EQ(kelo::driveLayoutFromSizes(c.in, c.out, layout), c.ok) << c.in << "/" << c.out;
		if (c.ok)
			EXPECT_EQ(layout, c.layout) << c.in << "/" << c.out;
	}
}

TEST(DriveLayoutCommand, theNewLayoutSendsOnlyTheEnableBitsAndNoTimestamp) {
	EXPECT_EQ(kelo::driveCommand1(DriveLayout::Kd1xxa170, true), 0x0003);
	EXPECT_EQ(kelo::driveCommand1(DriveLayout::Kd1xxa170, false), 0x0000);
	EXPECT_EQ(kelo::driveCommandTimestamp(DriveLayout::Kd1xxa170, 5000), 0u);
}

TEST(DriveLayoutCommand, theLegacyLayoutKeepsItsVelocityModeWordAndSetpointTimestamp) {
	EXPECT_EQ(kelo::driveCommand1(DriveLayout::Legacy174, true), 0x000B);
	EXPECT_EQ(kelo::driveCommand1(DriveLayout::Legacy174, false), 0x0008);
	EXPECT_EQ(kelo::driveCommandTimestamp(DriveLayout::Legacy174, 5000), 105000u);
}

class DriveLayoutInit : public ::testing::Test {
protected:
	void SetUp() override {
		driver = std::make_unique<ClockedDriver>(kelo_test::fakeWheelConfigs(), kelo_test::fakeWheelData());
	}

	FakeBus bus;
	std::unique_ptr<ClockedDriver> driver;
};

TEST_F(DriveLayoutInit, aSlaveMappingAnUnknownInputSizeIsRefused) {
	bus.setMappedSizes(2, 168, 38);
	EXPECT_FALSE(driver->initEtherCAT(bus.slaves(), kWheels));
}

TEST_F(DriveLayoutInit, aSlaveMappingAnUnknownOutputSizeIsRefused) {
	bus.setMappedSizes(1, 174, 36);
	EXPECT_FALSE(driver->initEtherCAT(bus.slaves(), kWheels));
}

TEST_F(DriveLayoutInit, aSlaveWithNothingMappedIsRefused) {
	bus.setMappedSizes(3, 0, 0);
	EXPECT_FALSE(driver->initEtherCAT(bus.slaves(), kWheels));
}

TEST_F(DriveLayoutInit, theNewDrivesProductIdsAreAccepted) {
	for (const std::uint32_t id : {0x1000320aU, 0x1000520aU}) {
		for (int w = 0; w < kWheels; w++)
			bus.setProductId(w, id);
		EXPECT_TRUE(driver->initEtherCAT(bus.slaves(), kWheels)) << std::hex << id;
	}
}

TEST_F(DriveLayoutInit, anUnlistedProductIdIsStillRefused) {
	bus.setProductId(0, 0x1000520bU);
	EXPECT_FALSE(driver->initEtherCAT(bus.slaves(), kWheels));
}

// The whole driver on each layout: the same drive behaviour, so the same wheels
// are healthy, enabled and given setpoints.
class DriveLayoutDriver : public ::testing::TestWithParam<DriveLayout> {
protected:
	void SetUp() override {
		bus = std::make_unique<FakeBus>(GetParam());
		driver = std::make_unique<ClockedDriver>(kelo_test::fakeWheelConfigs(), kelo_test::fakeWheelData());
		driver->setMaxvlin(1.0);
		driver->setMaxvlinacc(1.0e6);
		driver->setMaxvlindec(1.0e6);
		ASSERT_TRUE(driver->initEtherCAT(bus->slaves(), kWheels));
		bus->update();
	}

	void cycle() {
		driver->clockMs += kCycleMs;
		if (commanding)
			driver->setTargetVelocity(0.3, 0.0, 0.0);
		sensorTs += 1000000;
		if (GetParam() == DriveLayout::Legacy174)
			bus->report(0).sensor_ts = sensorTs;
		else
			bus->reportKd1xxa(0).Loop_ts = sensorTs;
		driver->step();
		bus->update();
	}

	void run(double ms) {
		for (int i = 0; i < static_cast<int>(ms / kCycleMs); i++)
			cycle();
	}

	std::uint16_t enabledWord() const { return GetParam() == DriveLayout::Legacy174 ? 0x000B : 0x0003; }
	std::uint16_t disabledWord() const { return GetParam() == DriveLayout::Legacy174 ? 0x0008 : 0x0000; }

	std::unique_ptr<FakeBus> bus;
	std::unique_ptr<ClockedDriver> driver;
	bool commanding = false;
	std::uint64_t sensorTs = 7000000000ULL;
};

TEST_P(DriveLayoutDriver, theStartSequenceSendsTheDisableWordAndAZeroDcmd) {
	cycle();
	for (int w = 0; w < kWheels; w++) {
		EXPECT_EQ(bus->command(w).command1, disabledWord()) << "wheel " << w;
		EXPECT_EQ(bus->command(w).dcmd, 0) << "wheel " << w;
	}
}

TEST_P(DriveLayoutDriver, healthyWheelsAreEnabledWithTheLayoutsEnableWordAndDriven) {
	driver->setCanChangeActive();
	run(200);
	commanding = true;
	run(50);
	for (int w = 0; w < kWheels; w++) {
		const rxpdo1_t& out = bus->command(w);
		EXPECT_EQ(out.command1, enabledWord()) << "wheel " << w;
		EXPECT_EQ(out.dcmd, 0) << "wheel " << w;
		EXPECT_EQ(out.command2, COM2_MODE_VELOCITY) << "wheel " << w;
		EXPECT_GT(std::fabs(out.setpoint1) + std::fabs(out.setpoint2), 0.1f) << "wheel " << w;
		EXPECT_LE(std::fabs(out.limit1_p), 1.0f) << "wheel " << w;
	}
}

TEST_P(DriveLayoutDriver, theSetpointTimestampIsReservedOnlyInTheNewLayout) {
	driver->setCanChangeActive();
	run(200);
	const std::uint64_t timestamp = bus->command(0).timestamp;
	if (GetParam() == DriveLayout::Kd1xxa170)
		EXPECT_EQ(timestamp, 0u);
	else
		EXPECT_EQ(timestamp, sensorTs + 100 * 1000);
}

TEST_P(DriveLayoutDriver, theDriverReadsTheFieldsOfTheLayoutItFound) {
	for (int w = 0; w < kWheels; w++) {
		if (GetParam() == DriveLayout::Legacy174) {
			txpdo1_t& in = bus->report(w);
			in.encoder_2 = 2.5f;
			in.encoder_pivot = 5.75f;
			in.voltage_bus = 51.5f;
		} else {
			txpdo_kd1xxa_t& in = bus->reportKd1xxa(w);
			in.M2_position = 2.5f;
			in.Pivot_position = 5.75f;
			in.Sys_bus_voltage = 51.5f;
		}
		const kelo::DriveSample s = driver->getWheelProcessData(w);
		EXPECT_EQ(s.encoder_2, 2.5f) << "wheel " << w;
		EXPECT_EQ(s.encoder_pivot, 5.75f) << "wheel " << w;
		EXPECT_EQ(s.voltage_bus, 51.5f) << "wheel " << w;
	}
}

INSTANTIATE_TEST_SUITE_P(Layouts, DriveLayoutDriver,
	::testing::Values(DriveLayout::Legacy174, DriveLayout::Kd1xxa170),
	[](const ::testing::TestParamInfo<DriveLayout>& info) {
		return info.param == DriveLayout::Legacy174 ? "Legacy174" : "Kd1xxa170";
	});

}  // namespace
