// Copyright 2020 F1TENTH Foundation
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//   * Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
//
//   * Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
//
//   * Neither the name of the {copyright_holder} nor the names of its
//     contributors may be used to endorse or promote products derived from
//     this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

// -*- mode:c++; fill-column: 100; -*-

#include "vesc_driver/vesc_interface.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <mutex>
#include <thread>
#include <vector>
#include "vesc_driver/vesc_packet_factory.hpp"
#include "vesc_driver/serial_port.hpp"

namespace vesc_driver {
class VescInterface::Impl {
public:
  std::unique_ptr<SerialPort> port;
  std::thread worker;
  std::atomic<bool> running{false};
  std::mutex callbacks;
  PacketHandlerFunction packet_handler;
  ErrorHandlerFunction error_handler;
  Buffer pending;
  void report(const std::string & text) {
    ErrorHandlerFunction handler;
    { std::lock_guard<std::mutex> lock(callbacks); handler = error_handler; }
    if (handler) handler(text);
  }
  void loop() {
    std::array<std::uint8_t, 2048> bytes{};
    pending.reserve(8192);
    while (running.load()) {
      try {
        const auto count = port->receive(bytes.data(), bytes.size());
        if (!count) continue;
        if (pending.size()+count > 8192) { pending.clear(); report("VESC RX buffer limit; resynchronizing"); }
        pending.insert(pending.end(), bytes.begin(), bytes.begin()+count);
        std::size_t used = 0;
        while (used < pending.size()) {
          if (pending[used] != 2 && pending[used] != 3) { ++used; continue; }
          int needed = 0; std::string error;
          const auto packet = VescPacketFactory::createPacket(
            pending.cbegin()+used, pending.cend(), &needed, &error);
          if (packet) {
            PacketHandlerFunction handler;
            { std::lock_guard<std::mutex> lock(callbacks); handler = packet_handler; }
            if (handler) handler(packet);
            used += packet->frame().size();
          } else if (needed > 0) { break; }
          else { ++used; if (!error.empty()) report(error); }
        }
        pending.erase(pending.begin(), pending.begin()+used);
      } catch (const std::exception & error) {
        running = false; report(error.what());
      }
    }
  }
};
VescInterface::VescInterface(const std::string & path, const PacketHandlerFunction & packet,
                            const ErrorHandlerFunction & error) : impl_(new Impl) {
  setPacketHandler(packet); setErrorHandler(error);
  if (!path.empty()) connect(path);
}
VescInterface::~VescInterface() { disconnect(); }
void VescInterface::setPacketHandler(const PacketHandlerFunction & handler) {
  std::lock_guard<std::mutex> lock(impl_->callbacks); impl_->packet_handler = handler;
}
void VescInterface::setErrorHandler(const ErrorHandlerFunction & handler) {
  std::lock_guard<std::mutex> lock(impl_->callbacks); impl_->error_handler = handler;
}
void VescInterface::connect(const std::string & path) {
  if (impl_->port) throw SerialException("Already connected");
  try {
    impl_->port = std::make_unique<SerialPort>(path); impl_->running = true;
    impl_->worker = std::thread([this]() { impl_->loop(); });
  } catch (const std::exception & error) {
    impl_->running = false; impl_->port.reset(); throw SerialException(error.what());
  }
}
void VescInterface::disconnect() {
  impl_->running = false;
  if (impl_->worker.joinable()) impl_->worker.join();
  impl_->port.reset(); impl_->pending.clear();
}
bool VescInterface::isConnected() const { return impl_->port && impl_->port->connected(); }
void VescInterface::send(const VescPacket & packet) {
  if (!isConnected()) throw SerialException("VESC UART not connected");
  try { impl_->port->send(packet.frame().data(), packet.frame().size()); }
  catch (const std::exception & error) { throw SerialException(error.what()); }
}

void VescInterface::requestFWVersion()
{
  send(VescPacketRequestFWVersion());
}

void VescInterface::requestState()
{
  send(VescPacketRequestValues());
}

void VescInterface::setDutyCycle(double duty_cycle)
{
  send(VescPacketSetDuty(duty_cycle));
}

void VescInterface::setCurrent(double current)
{
  send(VescPacketSetCurrent(current));
}

void VescInterface::setBrake(double brake)
{
  send(VescPacketSetCurrentBrake(brake));
}

void VescInterface::setSpeed(double speed)
{
  send(VescPacketSetRPM(speed));
}

void VescInterface::setPosition(double position)
{
  send(VescPacketSetPos(position));
}

void VescInterface::setServo(double servo)
{
  send(VescPacketSetServoPos(servo));
}

void VescInterface::requestImuData()
{
  send(VescPacketRequestImu());
}

}  // namespace vesc_driver
