#include "racecar_sensors/bno055.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <functional>
#include <poll.h>
#include <pty.h>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace racecar_sensors;
namespace {
void put(std::array<std::uint8_t, sample_size> & data, int index, std::int16_t value) {
  const auto number = static_cast<std::uint16_t>(value);
  data[index] = number & 255; data[index+1] = number >> 8;
}
bool read_exact(int fd, std::uint8_t * bytes, std::size_t size) {
  std::size_t count = 0;
  while (count < size) {
    pollfd p{fd, POLLIN, 0};
    if (::poll(&p, 1, 500) <= 0) return false;
    const auto n = ::read(fd, bytes+count, size-count);
    if (n <= 0) return false;
    count += static_cast<std::size_t>(n);
  }
  return true;
}
void reply(int fd, const std::uint8_t * bytes, std::size_t count) {
  EXPECT_EQ(::write(fd, bytes, count), static_cast<ssize_t>(count));
}
struct Port {
  int master{-1}; std::string name;
  Port() {
    int slave; char path[128]{};
    if (::openpty(&master, &slave, path, nullptr, nullptr) != 0) throw std::runtime_error("openpty");
    name = path; ::close(slave);
  }
  ~Port() { ::close(master); }
};
}
TEST(Decode, SIUnitsAndNegativeGyroAreCorrect) {
  std::array<std::uint8_t, sample_size> data{};
  put(data, 4, 981); put(data, 16, -900); put(data, 24, 16384); data[45] = 0x30;
  BnoSample sample; ASSERT_TRUE(decode_sample(data, sample));
  EXPECT_DOUBLE_EQ(sample.acceleration[2], 9.81);
  EXPECT_DOUBLE_EQ(sample.angular_velocity[2], -1.0);
  EXPECT_DOUBLE_EQ(sample.quaternion[0], 1.0); EXPECT_EQ(sample.calibration, 0x30);
}
TEST(Decode, StartupZeroQuaternionIsRejected) {
  std::array<std::uint8_t, sample_size> data{}; BnoSample sample;
  EXPECT_FALSE(decode_sample(data, sample));
}
TEST(Decode, MalformedQuaternionIsRejected) {
  std::array<std::uint8_t, sample_size> data{}; BnoSample sample;
  for (int i=0; i<4; ++i) put(data, 24+i*2, 32767);
  EXPECT_FALSE(decode_sample(data, sample));
}
TEST(Decode, QuaternionIsNormalized) {
  std::array<std::uint8_t, sample_size> data{}; BnoSample sample;
  put(data, 24, 15000); put(data, 26, 1000);
  ASSERT_TRUE(decode_sample(data, sample));
  EXPECT_NEAR(sample.quaternion[0]*sample.quaternion[0]+sample.quaternion[1]*sample.quaternion[1], 1, 1e-12);
}
TEST(Uart, FragmentedReadIsAssembled) {
  Port port; Uart uart(port.name, 115200, 100); std::atomic<bool> valid{false};
  std::thread device([&]() {
    std::uint8_t request[4]; if (!read_exact(port.master, request, 4)) return;
    valid = request[0] == 0xAA && request[1] == 1 && request[2] == 0x08 && request[3] == 3;
    for (std::uint8_t b : {0xBB, 3, 1, 2, 3}) {
      reply(port.master, &b, 1); std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  });
  std::uint8_t output[3]{}; const bool success = uart.read_registers(0x08, output, 3);
  device.join(); EXPECT_TRUE(success); EXPECT_TRUE(valid); EXPECT_EQ(output[2], 3);
}
TEST(Uart, DeviceErrorIsNotMistakenForSample) {
  Port port; Uart uart(port.name); std::thread device([&]() {
    std::uint8_t request[4]; if (!read_exact(port.master, request, 4)) return;
    const std::uint8_t error[]{0xEE, 0x04}; reply(port.master, error, 2);
  });
  std::uint8_t out{}; const bool success = uart.read_registers(0x08, &out, 1);
  device.join(); EXPECT_FALSE(success); EXPECT_EQ(uart.last_error(), 4);
}
TEST(Uart, IncorrectLengthIsRejected) {
  Port port; Uart uart(port.name); std::thread device([&]() {
    std::uint8_t request[4]; if (!read_exact(port.master, request, 4)) return;
    const std::uint8_t response[]{0xBB, 3, 0, 0, 0}; reply(port.master, response, 5);
  });
  std::uint8_t out{}; const bool success = uart.read_registers(0x08, &out, 1);
  device.join(); EXPECT_FALSE(success);
  ASSERT_TRUE(uart.has_response_header());
  EXPECT_EQ(uart.last_response_header()[0], 0xBB);
  EXPECT_EQ(uart.last_response_header()[1], 3);
  EXPECT_FALSE(uart.read_registers(0x08, &out, 1));
  EXPECT_FALSE(uart.has_response_header());
}
TEST(Uart, TimeoutIsBounded) {
  Port port; Uart uart(port.name, 115200, 15); std::uint8_t out{};
  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(uart.read_registers(0x08, &out, 1));
  EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count(), .2);
}
TEST(Uart, WritesRequireCorrectAcknowledgementHeader) {
  Port port; Uart uart(port.name); std::thread device([&]() {
    std::uint8_t request[5]; if (!read_exact(port.master, request, 5)) return;
    const std::uint8_t bad[]{0xBB, 0x01}; reply(port.master, bad, 2);
  });
  const std::uint8_t value = 0x0C;
  const bool success = uart.write_registers(0x3D, &value, 1);
  device.join(); EXPECT_FALSE(success);
}
TEST(Uart, FullConfigurationUsesSIUnitsAndPreservesCalibrationRegisters) {
  Port port; Uart uart(port.name, 115200, 100); std::atomic<bool> valid{true};
  std::vector<std::pair<int, int>> writes;
  std::thread device([&]() {
    for (int i=0; i<7; ++i) {
      std::uint8_t header[4]; if (!read_exact(port.master, header, 4)) { valid=false; return; }
      if (i == 0 && (header[1] != 1 || header[2] != 0 || header[3] != 1)) valid=false;
      if (header[1] == 1) {
        const std::uint8_t chip[]{0xBB, 1, 0xA0}; reply(port.master, chip, 3);
      } else {
        std::vector<std::uint8_t> data(header[3]);
        if (!read_exact(port.master, data.data(), data.size())) { valid=false; return; }
        writes.emplace_back(header[2], data[0]);
        if (header[2] >= 0x55) valid=false;
        const std::uint8_t okay[]{0xEE, 1}; reply(port.master, okay, 2);
      }
    }
  });
  const bool success = configure_bno055(uart); device.join();
  EXPECT_TRUE(success); EXPECT_TRUE(valid);
  EXPECT_NE(std::find(writes.begin(), writes.end(), std::make_pair(0x3B, 0x82)), writes.end());
}
TEST(Uart, UnsupportedBaudrateIsRejectedBeforeOpeningDevice) {
  EXPECT_THROW(Uart("/dev/invalid", 9600), std::invalid_argument);
}
TEST(Uart, IdentityIsCheckedBeforeAnyConfigurationWrite) {
  Port port; Uart uart(port.name, 115200, 100); std::atomic<bool> read_id{false};
  std::thread device([&]() {
    std::uint8_t request[4]; if (!read_exact(port.master, request, 4)) return;
    read_id = request[0] == 0xAA && request[1] == 1 && request[2] == 0 && request[3] == 1;
    const std::uint8_t wrong_device[]{0xBB, 1, 0}; reply(port.master, wrong_device, 3);
  });
  std::string stage;
  const bool success = configure_bno055(uart, 0x24, 0x06, &stage);
  device.join(); EXPECT_FALSE(success); EXPECT_TRUE(read_id); EXPECT_EQ(stage, "CHIP_ID");
  pollfd pending{port.master, POLLIN, 0}; EXPECT_EQ(::poll(&pending, 1, 10), 0);
}
TEST(Uart, RuntimeTimeoutCanBeRestoredAfterStartup) {
  Port port; Uart uart(port.name, 115200, 100);
  EXPECT_THROW(uart.set_timeout_ms(0), std::invalid_argument);
  EXPECT_THROW(uart.set_timeout_ms(1001), std::invalid_argument);
  uart.set_timeout_ms(15);
  std::uint8_t value{}; const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(uart.read_registers(0x00, &value, 1));
  EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count(), .2);
}

TEST(Uart, CompleteEchoAndStartupNoiseRequireARealResponse) {
  Port port; Uart uart(port.name, 115200, 100);
  std::thread device([&]() {
    std::uint8_t request[4]; if (!read_exact(port.master, request, 4)) return;
    const std::uint8_t response[]{0, 0, 0xAA, 1, 0, 1, 0xBB, 1, 0xA0};
    for (auto byte : response) {
      reply(port.master, &byte, 1);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  });
  std::uint8_t identity{}; const bool success=uart.read_registers(0, &identity, 1);
  device.join(); EXPECT_TRUE(success); EXPECT_EQ(identity, 0xA0);
  EXPECT_EQ(uart.discarded_bytes(), 6U);
  EXPECT_EQ(uart.last_error(), 0);
}

TEST(Uart, EchoAloneNeverPassesIdentityAndNeverWritesConfiguration) {
  Port port; Uart uart(port.name, 115200, 30);
  std::thread device([&]() {
    std::uint8_t request[4]; if (!read_exact(port.master, request, 4)) return;
    reply(port.master, request, 4);
  });
  std::string stage;
  const bool success=configure_bno055(uart, 0x24, 0x06, &stage);
  device.join(); EXPECT_FALSE(success); EXPECT_EQ(stage, "CHIP_ID");
  EXPECT_EQ(uart.discarded_bytes(), 4U);
  ASSERT_GE(uart.last_rx_size(), 2U);
  EXPECT_EQ(uart.last_rx_prefix()[0], 0xAA);
  EXPECT_EQ(uart.last_rx_prefix()[1], 1);
  pollfd pending{port.master, POLLIN, 0}; EXPECT_EQ(::poll(&pending, 1, 10), 0);
}

TEST(Uart, NoiseBudgetStopsAnUnboundedGarbageStream) {
  Port port; Uart uart(port.name, 115200, 100);
  std::thread device([&]() {
    std::uint8_t request[4]; if (!read_exact(port.master, request, 4)) return;
    std::array<std::uint8_t, 80> noise{}; reply(port.master, noise.data(), noise.size());
  });
  std::uint8_t output{}; const auto start=std::chrono::steady_clock::now();
  const bool success=uart.read_registers(0, &output, 1);
  device.join(); EXPECT_FALSE(success); EXPECT_EQ(uart.discarded_bytes(), 64U);
  EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count(), .2);
}

TEST(Uart, EchoedWriteStillRequiresCorrectSensorAcknowledgement) {
  Port port; Uart uart(port.name, 115200, 100);
  std::thread device([&]() {
    std::uint8_t request[5]; if (!read_exact(port.master, request, 5)) return;
    reply(port.master, request, 5);
    const std::uint8_t okay[]{0xEE, 1}; reply(port.master, okay, 2);
  });
  const std::uint8_t value=0x0C;
  const bool success=uart.write_registers(0x3D, &value, 1);
  device.join(); EXPECT_TRUE(success); EXPECT_EQ(uart.discarded_bytes(), 5U);
}

TEST(Uart, ExplicitDeviceErrorIsNotSkippedToFindASuccess) {
  Port port; Uart uart(port.name, 115200, 100);
  std::thread device([&]() {
    std::uint8_t request[4]; if (!read_exact(port.master, request, 4)) return;
    const std::uint8_t response[]{0, 0xEE, 4, 0xBB, 1, 0xA0};
    reply(port.master, response, sizeof(response));
  });
  std::uint8_t output{}; const bool success=uart.read_registers(0, &output, 1);
  device.join(); EXPECT_FALSE(success); EXPECT_EQ(uart.last_error(), 4);
}

TEST(Uart, OverrunResendsOnlyRejectedConfigWrite) {
  Port port;
  Uart uart(port.name, 115200, 100);
  std::thread device([&]() {
    for (int i=0; i<2; ++i) {
      std::array<std::uint8_t, 5> request{};
      ASSERT_TRUE(read_exact(port.master, request.data(), request.size()));
      const std::array<std::uint8_t, 5> config{{0xAA, 0, 0x3D, 1, 0}};
      EXPECT_EQ(request, config);
      const std::uint8_t status[]{0xEE, static_cast<std::uint8_t>(i ? 1 : 7)};
      reply(port.master, status, sizeof(status));
    }
  });
  const std::uint8_t mode = 0;
  EXPECT_TRUE(uart.write_registers(0x3D, &mode, 1));
  device.join();
}

TEST(Uart, RepeatedOverrunStopsAfterThreeRequests) {
  Port port;
  Uart uart(port.name, 115200, 100);
  std::thread device([&]() {
    for (int i=0; i<3; ++i) {
      std::uint8_t request[4]{};
      ASSERT_TRUE(read_exact(port.master, request, sizeof(request)));
      const std::uint8_t status[]{0xEE, 7};
      reply(port.master, status, sizeof(status));
    }
  });
  std::uint8_t value{};
  EXPECT_FALSE(uart.read_registers(0x08, &value, 1));
  device.join();
  EXPECT_EQ(uart.last_error(), 7);
  pollfd pending{port.master, POLLIN, 0};
  EXPECT_EQ(::poll(&pending, 1, 10), 0);
}

TEST(Uart, FreshReadResponseRequiredAfterOverrun) {
  Port port;
  Uart uart(port.name, 115200, 100);
  std::thread device([&]() {
    std::uint8_t request[4]{};
    ASSERT_TRUE(read_exact(port.master, request, sizeof(request)));
    const std::uint8_t rejected[]{0xEE, 7, 0xBB, 1, 0xFF};
    reply(port.master, rejected, sizeof(rejected));
    ASSERT_TRUE(read_exact(port.master, request, sizeof(request)));
    const std::uint8_t fresh[]{0xBB, 1, 0xA0};
    reply(port.master, fresh, sizeof(fresh));
  });
  std::uint8_t value{};
  EXPECT_TRUE(uart.read_registers(0, &value, 1));
  device.join();
  EXPECT_EQ(value, 0xA0);
}
