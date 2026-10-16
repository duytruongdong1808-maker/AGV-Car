#include <gtest/gtest.h>

#include <array>
#include <vector>

#include "sensors/mpu6050_poller.h"

namespace {
class SensorBus {
public:
    void beginTransmission(uint8_t value) { address = value; bytes.clear(); }
    void write(uint8_t value) { bytes.push_back(value); }
    int endTransmission(bool = true) {
        ++transactions;
        if (fail || (address == 0x68 && !present0) ||
                    (address == 0x69 && !present1)) return 2;
        reg = bytes[0];
        if (bytes.size() == 2) registers[reg] = bytes[1];
        return 0;
    }
    size_t requestFrom(int, int length) {
        read_index = 0;
        return short_read ? 0 : static_cast<size_t>(length);
    }
    int read() {
        if (reg == 0x75) return chip_id;
        return read_index++ == 0 ? gyro_high : gyro_low;
    }
    bool present0 = true;
    bool present1 = false;
    bool fail = false;
    bool short_read = false;
    uint8_t chip_id = 0x68;
    uint8_t gyro_high = 0;
    uint8_t gyro_low = 0;
    unsigned transactions = 0;
    unsigned read_index = 0;
    uint8_t reg = 0;
    uint8_t address = 0;
    std::vector<uint8_t> bytes;
    std::array<uint8_t, 256> registers{};
};

void complete_initialization(Mpu6050Poller<SensorBus>& sensor, uint32_t wake_us) {
    EXPECT_FALSE(sensor.service(wake_us));
    EXPECT_FALSE(sensor.service(wake_us + 199999u));
    EXPECT_FALSE(sensor.service(wake_us + 200000u));
    EXPECT_FALSE(sensor.service(wake_us + 220000u));
    EXPECT_FALSE(sensor.service(wake_us + 240000u));
    EXPECT_FALSE(sensor.service(wake_us + 260000u));
    EXPECT_TRUE(sensor.service(wake_us + 280000u));
}

TEST(Mpu6050PollerTest, InitializesInBoundedStepsWithoutBlockingWait) {
    SensorBus bus;
    Mpu6050Poller<SensorBus> sensor(bus);
    EXPECT_FALSE(sensor.service(0));  // Probe
    EXPECT_EQ(bus.transactions, 1u);
    EXPECT_FALSE(sensor.service(20000));  // Wake
    const unsigned before_wait = bus.transactions;
    for (uint32_t time = 40000; time < 220000; time += 20000) {
        EXPECT_FALSE(sensor.service(time));
        EXPECT_EQ(bus.transactions, before_wait);
    }
    EXPECT_FALSE(sensor.service(220000));
    for (uint32_t time = 240000; time <= 300000; time += 20000) {
        const unsigned before = bus.transactions;
        sensor.service(time);
        EXPECT_EQ(bus.transactions, before + 1);
    }
    EXPECT_TRUE(sensor.ready());
    EXPECT_EQ(bus.registers[0x6b], 0x01);
    EXPECT_EQ(bus.registers[0x37], 0x02);
    EXPECT_EQ(bus.registers[0x6a], 0x00);
    EXPECT_EQ(bus.registers[0x1c], 0x08);
    EXPECT_EQ(bus.registers[0x1b], 0x08);
}

TEST(Mpu6050PollerTest, AlternateAddressAndWaitSurviveMicrosecondWrap) {
    SensorBus bus;
    bus.present0 = false;
    bus.present1 = true;
    Mpu6050Poller<SensorBus> sensor(bus);
    EXPECT_FALSE(sensor.service(0xFFFF0000u));
    EXPECT_FALSE(sensor.service(0xFFFF1000u));
    complete_initialization(sensor, 0xFFFF2000u);
    EXPECT_EQ(bus.address, 0x69);
}

TEST(Mpu6050PollerTest, MissingSensorBacksOffAndCanRecover) {
    SensorBus bus;
    bus.present0 = false;
    Mpu6050Poller<SensorBus> sensor(bus);
    EXPECT_FALSE(sensor.service(0));
    EXPECT_FALSE(sensor.service(20000));
    const unsigned attempts = bus.transactions;
    bus.present0 = true;
    EXPECT_FALSE(sensor.service(1019999));
    EXPECT_EQ(bus.transactions, attempts);
    EXPECT_FALSE(sensor.service(1020000));
    complete_initialization(sensor, 1040000);
}

TEST(Mpu6050PollerTest, FailedConfigurationCannotAdvertiseReady) {
    SensorBus bus;
    Mpu6050Poller<SensorBus> sensor(bus);
    sensor.service(0);
    bus.fail = true;
    EXPECT_FALSE(sensor.service(20000));
    EXPECT_FALSE(sensor.ready());
    const unsigned attempts = bus.transactions;
    bus.fail = false;
    sensor.service(1019999);
    EXPECT_EQ(bus.transactions, attempts);
    sensor.service(1020000);
    complete_initialization(sensor, 1040000);
}

TEST(Mpu6050PollerTest, RejectsWrongChipAndShortRead) {
    SensorBus bus;
    bus.chip_id = 0x71;
    Mpu6050Poller<SensorBus> sensor(bus);
    EXPECT_FALSE(sensor.service(0));
    EXPECT_FALSE(sensor.service(20000));
    EXPECT_FALSE(sensor.ready());
    bus.chip_id = 0x68;
    bus.short_read = true;
    EXPECT_FALSE(sensor.service(1020000));
    EXPECT_FALSE(sensor.service(1040000));
    EXPECT_FALSE(sensor.ready());
}

TEST(Mpu6050PollerTest, ReadsSignedGyroUsingConfiguredScaleAndReportsReadFailure) {
    SensorBus bus;
    Mpu6050Poller<SensorBus> sensor(bus);
    sensor.service(0);
    complete_initialization(sensor, 20000);
    const int16_t raw = -655;
    bus.gyro_high = static_cast<uint16_t>(raw) >> 8;
    bus.gyro_low = static_cast<uint16_t>(raw) & 0xff;
    float radps = 0;
    ASSERT_TRUE(sensor.read_gyro_z(radps));
    EXPECT_NEAR(radps, -10.0f * 3.14159265f / 180.0f, 1e-6f);
    bus.short_read = true;
    EXPECT_FALSE(sensor.read_gyro_z(radps));
    sensor.lost(400000);
    EXPECT_FALSE(sensor.ready());
    EXPECT_FALSE(sensor.read_gyro_z(radps));
    bus.short_read = false;
    EXPECT_FALSE(sensor.service(1399999));
    EXPECT_FALSE(sensor.service(1400000));
    complete_initialization(sensor, 1420000);
}
}  // namespace
