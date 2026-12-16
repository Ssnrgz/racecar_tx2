#include "vesc_driver/vesc_interface.hpp"
#include "vesc_driver/vesc_packet_factory.hpp"
#include "vesc_driver/datatypes.hpp"
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <poll.h>
#include <pty.h>
#include <thread>
#include <unistd.h>

using namespace vesc_driver;
namespace {
Buffer frame(const Buffer & payload) {
  Buffer bytes(payload.size()+5, 0);
  bytes[0]=2; bytes[1]=static_cast<std::uint8_t>(payload.size());
  std::copy(payload.begin(), payload.end(), bytes.begin()+2);
  const auto crc = CRC::Calculate(payload.data(), payload.size(), VescFrame::CRC_TYPE);
  bytes[bytes.size()-3]=crc >> 8; bytes[bytes.size()-2]=crc & 255; bytes.back()=3;
  return bytes;
}
VescPacketPtr parse(const Buffer & bytes) {
  int needed=0; std::string error;
  return VescPacketFactory::createPacket(bytes.begin(), bytes.end(), &needed, &error);
}
struct Port {
  int master{-1}; std::string path;
  Port() { int slave; char name[128]{}; if (::openpty(&master, &slave, name, nullptr, nullptr)) throw std::runtime_error("openpty"); path=name; ::close(slave); }
  ~Port() { if (master >= 0) ::close(master); }
};
bool read_exact(int fd, Buffer & data) {
  std::size_t pos=0;
  while (pos < data.size()) {
    pollfd p{fd,POLLIN,0}; if (::poll(&p,1,200) <= 0) return false;
    const auto n=::read(fd,data.data()+pos,data.size()-pos); if(n<=0) return false;
    pos+=static_cast<std::size_t>(n);
  }
  return true;
}
}
TEST(VescPacket, MinimalFirmwareReplyDoesNotReadPastPayload) {
  auto packet=parse(frame({COMM_FW_VERSION,6,5}));
  auto version=std::dynamic_pointer_cast<VescPacketFWVersion>(packet);
  ASSERT_TRUE(version); EXPECT_EQ(version->fwMajor(),6); EXPECT_EQ(version->fwMinor(),5);
  EXPECT_EQ(version->hwname(),"unknown");
}
TEST(VescPacket, TruncatedFirmwareReplyIsRejected) {
  EXPECT_FALSE(parse(frame({COMM_FW_VERSION,6})));
}
TEST(VescPacket, TruncatedTelemetryIsRejected) {
  EXPECT_FALSE(parse(frame({COMM_GET_VALUES,0,0,0})));
}
TEST(VescPacket, OlderTelemetryKeepsEssentialDataAndMarksMissingExtras) {
  Buffer payload(54,0); payload[0]=COMM_GET_VALUES;
  auto packet=std::dynamic_pointer_cast<VescPacketValues>(parse(frame(payload)));
  ASSERT_TRUE(packet); EXPECT_DOUBLE_EQ(packet->rpm(),0);
  EXPECT_TRUE(std::isnan(packet->avg_vq())); EXPECT_TRUE(std::isnan(packet->pid_pos_now()));
  EXPECT_EQ(packet->controller_id(),-1);
}
TEST(VescPacket, InvalidChecksumIsRejected) {
  Buffer bytes=frame({COMM_FW_VERSION,6,5}); bytes[bytes.size()-2]^=1;
  EXPECT_FALSE(parse(bytes));
}
TEST(VescPacket, TruncatedSelectedImuFieldsAreRejected) {
  EXPECT_FALSE(parse(frame({COMM_GET_IMU_DATA,0xFF,0xFF})));
}
TEST(VescTransport, CompleteTemporaryPacketIsWrittenBeforeReturn) {
  Port port; VescInterface interface(port.path);
  const Buffer expected=VescPacketSetRPM(1234).frame();
  interface.setSpeed(1234); Buffer received(expected.size());
  ASSERT_TRUE(read_exact(port.master,received)); EXPECT_EQ(received,expected);
}
TEST(VescTransport, DisconnectDoesNotWaitForFirmwareResponse) {
  Port port; VescInterface interface(port.path);
  const auto start=std::chrono::steady_clock::now(); interface.disconnect();
  EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count(),.2);
  EXPECT_FALSE(interface.isConnected());
}
TEST(VescTransport, FragmentedFirmwareReplyReachesHandler) {
  Port port; std::atomic<int> version{0};
  VescInterface interface(port.path,[&](const VescPacketConstPtr & packet) {
    auto result=std::dynamic_pointer_cast<const VescPacketFWVersion>(packet);
    if(result)version=result->fwMajor();
  });
  const auto bytes=frame({COMM_FW_VERSION,6,5});
  for(auto byte:bytes) { ASSERT_EQ(::write(port.master,&byte,1),1); }
  const auto end=std::chrono::steady_clock::now()+std::chrono::milliseconds(200);
  while(version.load()!=6 && std::chrono::steady_clock::now()<end) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  EXPECT_EQ(version.load(),6);
}
TEST(VescTransport, UnplugStopsRxWithoutTermination) {
  Port port; VescInterface interface(port.path);
  ::close(port.master); port.master=-1;
  const auto end=std::chrono::steady_clock::now()+std::chrono::milliseconds(200);
  while(interface.isConnected() && std::chrono::steady_clock::now()<end) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  EXPECT_FALSE(interface.isConnected()); EXPECT_NO_THROW(interface.disconnect());
}
TEST(VescTransport, SendsOnClosedPortFailExplicitly) {
  VescInterface interface; EXPECT_THROW(interface.setSpeed(0),SerialException);
}
