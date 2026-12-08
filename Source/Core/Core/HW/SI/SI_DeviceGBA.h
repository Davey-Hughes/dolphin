// Copyright 2008 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include <array>
#include <cstddef>
#include <memory>

#include <SFML/Network.hpp>

#include "Common/CommonTypes.h"
#include "Core/HW/SI/SI_Device.h"

// GameBoy Advance "Link Cable"

// Declared in Core/Host.h, at global scope with the other Host_ hooks: it is a
// thing a FRONTEND provides, not a part of the serial interface.
class GBALinkPort;
enum class GBALinkEvent;

namespace CoreTiming
{
class CoreTimingManager;
}  // namespace CoreTiming

namespace SerialInterface
{
void GBAConnectionWaiter_Shutdown();

// A reply a link port holds until the device reads it, and when it landed.
// One transfer is in flight at a time, so more than a couple held is a fault.
struct GBALinkReply
{
  u64 landing;
  u8 len;
  std::array<u8, 5> data;
};
using GBALinkReplies = std::array<GBALinkReply, 8>;

// The held replies in a state: the count, then every slot. With no port the
// device keeps the same bytes, so a state loads with or without a bus.
void DoGBALinkReplies(PointerWrap& p, size_t& count, GBALinkReplies& replies);

class GBASockServer
{
public:
  explicit GBASockServer(int device_number = 0);
  ~GBASockServer();

  bool Connect();
  bool IsConnected();
  void ClockSync(Core::System& system);
  // On a frontend-hosted bus, whether the reply due at due_ticks of this
  // GameCube's clock can be read now, after at most one advance of the bus
  // towards it. False when due_ticks is at or past this frame's end, or that
  // advance did not reach it. Always true on sockets.
  bool AwaitReply(u64 due_ticks);
  // On a bus the command reaches the GBA at landing_ticks. Sockets have no
  // clock to send it on.
  void Send(const u8* si_buffer, u64 landing_ticks);
  int Receive(u8* si_buffer, u8 bytes);
  void Flush();

private:
  void Disconnect();
  GBALinkPort* LinkPort() const;

  std::unique_ptr<sf::TcpSocket> m_client;
  std::unique_ptr<sf::TcpSocket> m_clock_sync;

  int m_device_number = 0;
  u64 m_reply_due = 0;

  u64 m_last_time_slice = 0;
  bool m_booted = false;
};

class CSIDevice_GBA final : public ISIDevice
{
public:
  CSIDevice_GBA(Core::System& system, SIDevices device, int device_number);

  // The link bus's CoreTiming events, registered whether or not a bus is there,
  // so that a state naming them always loads.
  static void Init(CoreTiming::CoreTimingManager& core_timing);
  static void ScheduleLinkEvent(Core::System& system, GBALinkEvent event, s64 cycles);
  static void RemoveLinkEvents(Core::System& system);

  int RunBuffer(u8* buffer, int request_length) override;
  int TransferInterval() override;
  DataResponse GetData(u32& hi, u32& low) override;
  void SendCommand(u32 command, u8 poll) override;
  void DoState(PointerWrap& p) override;

private:
  enum class NextAction
  {
    SendCommand,
    WaitTransferTime,
    ReceiveResponse
  };

  GBASockServer m_sock_server;
  NextAction m_next_action = NextAction::SendCommand;
  EBufferCommands m_last_cmd = EBufferCommands::CMD_STATUS;
  u64 m_timestamp_sent = 0;
};
}  // namespace SerialInterface
