// Copyright 2009 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/HW/SI/SI_DeviceGBA.h"

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <memory>
#include <mutex>
#include <queue>
#include <thread>

#include "Common/ChunkFile.h"
#include "Common/CommonTypes.h"
#include "Common/Flag.h"
#include "Common/Logging/Log.h"
#include "Common/Thread.h"
#include "Core/CoreTiming.h"
#include "Core/HW/SI/SI_Device.h"
#include "Core/HW/SystemTimers.h"
#include "Core/Host.h"
#include "Core/System.h"

namespace SerialInterface
{
namespace
{
std::thread s_connection_thread;
std::queue<std::unique_ptr<sf::TcpSocket>> s_waiting_socks;
std::queue<std::unique_ptr<sf::TcpSocket>> s_waiting_clocks;
std::mutex s_cs_gba;
std::mutex s_cs_gba_clk;
int s_num_connected;
Common::Flag s_server_running;

CoreTiming::EventType* s_event_link_tick = nullptr;
CoreTiming::EventType* s_event_link_frame_end = nullptr;
}  // namespace

constexpr auto SEND_MAX_SIZE = 5, RECV_MAX_SIZE = 5;

// --- GameBoy Advance "Link Cable" ---

static void GBAConnectionWaiter()
{
  s_server_running.Set();

  Common::SetCurrentThreadName("GBA Connection Waiter");

  sf::TcpListener server;
  sf::TcpListener clock_server;

  // "dolphin gba"
  if (server.listen(0xd6ba) != sf::Socket::Status::Done)
    return;

  // "clock"
  if (clock_server.listen(0xc10c) != sf::Socket::Status::Done)
    return;

  server.setBlocking(false);
  clock_server.setBlocking(false);

  auto new_client = std::make_unique<sf::TcpSocket>();
  while (s_server_running.IsSet())
  {
    if (server.accept(*new_client) == sf::Socket::Status::Done)
    {
      std::lock_guard lk(s_cs_gba);
      s_waiting_socks.push(std::move(new_client));

      new_client = std::make_unique<sf::TcpSocket>();
    }
    if (clock_server.accept(*new_client) == sf::Socket::Status::Done)
    {
      std::lock_guard lk(s_cs_gba_clk);
      s_waiting_clocks.push(std::move(new_client));

      new_client = std::make_unique<sf::TcpSocket>();
    }

    Common::SleepCurrentThread(1);
  }
}

void GBAConnectionWaiter_Shutdown()
{
  s_server_running.Clear();
  if (s_connection_thread.joinable())
    s_connection_thread.join();
}

template <typename T>
static std::unique_ptr<T> MoveFromFront(std::queue<std::unique_ptr<T>>& ptrs)
{
  if (ptrs.empty())
    return nullptr;
  std::unique_ptr<T> ptr = std::move(ptrs.front());
  ptrs.pop();
  return ptr;
}

static std::unique_ptr<sf::TcpSocket> GetNextSock()
{
  std::lock_guard lk(s_cs_gba);
  return MoveFromFront(s_waiting_socks);
}

static std::unique_ptr<sf::TcpSocket> GetNextClock()
{
  std::lock_guard lk(s_cs_gba_clk);
  return MoveFromFront(s_waiting_clocks);
}

GBASockServer::GBASockServer(int device_number) : m_device_number(device_number)
{
  // The connection waiter is started even where a bus carries this port,
  // because it has to be listening before an mGBA dials in, and it costs one
  // idle thread on a machine that turns out to have a bus after all.
  if (!s_connection_thread.joinable())
    s_connection_thread = std::thread(GBAConnectionWaiter);

  s_num_connected = 0;
}

GBASockServer::~GBASockServer()
{
  Disconnect();
}

void GBASockServer::Disconnect()
{
  if (m_client)
  {
    s_num_connected--;
    m_client->disconnect();
    m_client = nullptr;
  }
  if (m_clock_sync)
  {
    m_clock_sync->disconnect();
    m_clock_sync = nullptr;
  }
  m_last_time_slice = 0;
  m_booted = false;
}

void GBASockServer::ClockSync(Core::System& system)
{
  // On a bus there is no time slice to send. The socket version sends one
  // because TCP has no shared clock and the Game Boy Advance would otherwise
  // have no idea how far to run; a frontend running both emulators has a clock
  // they are both on, and converts between a GameCube's tick rate and a GBA's
  // itself. Letting the other machine catch up is all that is left, and that is
  // what AwaitReply does, in the SI device where the wait belongs.
  if (LinkPort())
    return;

  if (!m_clock_sync)
    if (!(m_clock_sync = GetNextClock()))
      return;

  const auto& core_timing = system.GetCoreTiming();

  u32 time_slice = 0;

  if (m_last_time_slice == 0)
  {
    s_num_connected++;
    m_last_time_slice = core_timing.GetTicks();
    time_slice = (u32)(system.GetSystemTimers().GetTicksPerSecond() / 60);
  }
  else
  {
    time_slice = (u32)(core_timing.GetTicks() - m_last_time_slice);
  }

  time_slice = (u32)((u64)time_slice * 16777216 / system.GetSystemTimers().GetTicksPerSecond());
  m_last_time_slice = core_timing.GetTicks();
  char bytes[4] = {0, 0, 0, 0};
  bytes[0] = (time_slice >> 24) & 0xff;
  bytes[1] = (time_slice >> 16) & 0xff;
  bytes[2] = (time_slice >> 8) & 0xff;
  bytes[3] = time_slice & 0xff;

  const sf::Socket::Status status = m_clock_sync->send(bytes, 4);
  if (status == sf::Socket::Status::Disconnected)
  {
    m_clock_sync->disconnect();
    m_clock_sync = nullptr;
  }
}

bool GBASockServer::Connect()
{
  if (GBALinkPort* port = LinkPort())
    return port->Connected();

  if (!IsConnected())
  {
    m_client = GetNextSock();
    if (m_client)
      m_client->setBlocking(false);
  }
  return IsConnected();
}

bool GBASockServer::IsConnected()
{
  if (GBALinkPort* port = LinkPort())
    return port->Connected();
  return static_cast<bool>(m_client);
}

// The frontend's bus on this port. Null means there is none and the sockets
// stand.
GBALinkPort* GBASockServer::LinkPort() const
{
  return Host_GetGBALinkPort(m_device_number);
}

void GBASockServer::Send(const u8* si_buffer, u64 landing_ticks)
{
  if (!Connect())
    return;

  std::array<u8, SEND_MAX_SIZE> send_data;
  for (size_t i = 0; i < send_data.size(); i++)
    send_data[i] = si_buffer[i];

  const auto cmd = static_cast<EBufferCommands>(send_data[0]);
  // Only a write carries its four bytes; everything else is the command alone.
  const size_t len = (cmd == EBufferCommands::CMD_WRITE_GBA) ? send_data.size() : 1;

  if (GBALinkPort* port = LinkPort())
  {
    port->SendCommand(send_data.data(), len, landing_ticks);
    return;
  }

  sf::Socket::Status status = m_client->send(send_data.data(), len);

  if (status == sf::Socket::Status::Disconnected)
    Disconnect();
}

int GBASockServer::Receive(u8* si_buffer, u8 bytes)
{
  if (GBALinkPort* port = LinkPort())
    return port->TakeReply(si_buffer, bytes, m_reply_due);

  if (!m_client)
    return 0;

  if (m_booted)
  {
    sf::SocketSelector selector;
    selector.add(*m_client);
    (void)selector.wait(sf::milliseconds(1000));
  }

  size_t num_received = 0;
  std::array<u8, RECV_MAX_SIZE> recv_data;
  const sf::Socket::Status recv_stat = m_client->receive(recv_data.data(), bytes, num_received);
  if (recv_stat == sf::Socket::Status::Disconnected)
  {
    Disconnect();
    return 0;
  }

  if (recv_stat == sf::Socket::Status::NotReady || num_received == 0)
  {
    m_booted = false;
    return 0;
  }
  m_booted = true;

  for (size_t i = 0; i < recv_data.size(); i++)
    si_buffer[i] = recv_data[i];
  return static_cast<int>(std::min(num_received, recv_data.size()));
}

bool GBASockServer::AwaitReply(u64 due_ticks)
{
  GBALinkPort* port = LinkPort();
  if (!port)
    return true;
  m_reply_due = due_ticks;
  return port->AwaitReply(due_ticks);
}

void GBASockServer::Flush()
{
  // On a bus the port drops a reply left over from a poll that timed out when
  // the next command is sent, by the tick the reply landed at.
  if (LinkPort())
    return;

  if (!m_client)
    return;

  size_t num_received = 1;
  u8 byte;
  while (num_received)
  {
    const sf::Socket::Status recv_stat = m_client->receive(&byte, 1, num_received);
    if (recv_stat != sf::Socket::Status::Done)
      break;
  }
}

CSIDevice_GBA::CSIDevice_GBA(Core::System& system, SIDevices device, int device_number)
    : ISIDevice(system, device, device_number), m_sock_server(device_number)
{
}

void CSIDevice_GBA::Init(CoreTiming::CoreTimingManager& core_timing)
{
  s_event_link_tick = core_timing.RegisterEvent(
      "GBALinkTick", [](Core::System& system, u64, s64 cycles_late) {
        Host_GBALinkEvent(system, GBALinkEvent::Tick, cycles_late);
      });
  s_event_link_frame_end = core_timing.RegisterEvent(
      "GBALinkFrameEnd", [](Core::System& system, u64, s64 cycles_late) {
        Host_GBALinkEvent(system, GBALinkEvent::FrameEnd, cycles_late);
      });
}

void CSIDevice_GBA::ScheduleLinkEvent(Core::System& system, GBALinkEvent event, s64 cycles)
{
  system.GetCoreTiming().ScheduleEvent(
      cycles, event == GBALinkEvent::Tick ? s_event_link_tick : s_event_link_frame_end);
}

void CSIDevice_GBA::RemoveLinkEvents(Core::System& system)
{
  auto& core_timing = system.GetCoreTiming();
  core_timing.RemoveEvent(s_event_link_tick);
  core_timing.RemoveEvent(s_event_link_frame_end);
}

int CSIDevice_GBA::RunBuffer(u8* buffer, int request_length)
{
  switch (m_next_action)
  {
  case NextAction::SendCommand:
  {
    m_sock_server.ClockSync(m_system);
    if (m_sock_server.Connect())
    {
#ifdef _DEBUG
      NOTICE_LOG_FMT(SERIALINTERFACE, "{} cmd {:02x} [> {:02x}{:02x}{:02x}{:02x}]", m_device_number,
                     buffer[0], buffer[1], buffer[2], buffer[3], buffer[4]);
#endif
      m_sock_server.Flush();  // Clear out any replies we might have timed out waiting for
      m_last_cmd = static_cast<EBufferCommands>(buffer[0]);
      m_timestamp_sent = m_system.GetCoreTiming().GetTicks();
      m_sock_server.Send(buffer, m_timestamp_sent + SIDevice_GetGBACommandTime(
                                                        m_system.GetSystemTimers(), m_last_cmd));
    }
    else
    {
      return -1;
    }

    m_next_action = NextAction::WaitTransferTime;
    return 0;
  }

  case NextAction::WaitTransferTime:
  {
    const int transfer_time = SIDevice_GetGBATransferTime(m_system.GetSystemTimers(), m_last_cmd);
    const int elapsed_time =
        static_cast<int>(m_system.GetCoreTiming().GetTicks() - m_timestamp_sent);
    // Tell SI to ask again after TransferInterval() cycles
    if (transfer_time > elapsed_time)
      return 0;

    // On a bus the answer is not sitting in a socket waiting to be read: the
    // Game Boy Advance has to have RUN to the point where it gave one. Waiting
    // for it here is the whole of the clock the socket version has to fake with
    // a time slice, and it is why this can be exact where that one is a guess.
    // One due at or past this frame's end, or not granted yet, is asked for
    // again after TransferInterval() cycles: the first in the next frame.
    if (!m_sock_server.AwaitReply(m_timestamp_sent + static_cast<u64>(transfer_time)))
      return 0;

    m_next_action = NextAction::ReceiveResponse;
    [[fallthrough]];
  }

  case NextAction::ReceiveResponse:
  {
    u8 bytes = 1;
    switch (m_last_cmd)
    {
    case EBufferCommands::CMD_RESET:
    case EBufferCommands::CMD_STATUS:
      bytes = 3;
      break;
    case EBufferCommands::CMD_READ_GBA:
      bytes = 5;
      break;
    default:
      break;
    }
    const int num_data_received = m_sock_server.Receive(buffer, bytes);

    m_next_action = NextAction::SendCommand;
    if (num_data_received == 0)
      return -1;
#ifdef _DEBUG
    const Common::Log::LogLevel log_level =
        (m_last_cmd == EBufferCommands::CMD_STATUS || m_last_cmd == EBufferCommands::CMD_RESET) ?
            Common::Log::LogLevel::LERROR :
            Common::Log::LogLevel::LWARNING;
    GENERIC_LOG_FMT(Common::Log::LogType::SERIALINTERFACE, log_level,
                    "{}                              [< {:02x}{:02x}{:02x}{:02x}{:02x}] ({})",
                    m_device_number, buffer[0], buffer[1], buffer[2], buffer[3], buffer[4],
                    num_data_received);
#endif
    return num_data_received;
  }
  }

  // This should never happen, but appease MSVC which thinks it might.
  ERROR_LOG_FMT(SERIALINTERFACE, "Unknown state {}\n", static_cast<int>(m_next_action));
  return 0;
}

int CSIDevice_GBA::TransferInterval()
{
  return SIDevice_GetGBATransferTime(m_system.GetSystemTimers(), m_last_cmd);
}

DataResponse CSIDevice_GBA::GetData(u32& hi, u32& low)
{
  return DataResponse::NoData;
}

void CSIDevice_GBA::SendCommand(u32 command, u8 poll)
{
}

void DoGBALinkReplies(PointerWrap& p, size_t& count, GBALinkReplies& replies)
{
  u32 held = static_cast<u32>(count);
  p.Do(held);
  count = std::min<size_t>(held, replies.size());
  for (GBALinkReply& reply : replies)
  {
    p.Do(reply.landing);
    p.Do(reply.len);
    p.Do(reply.data);
  }
}

// A transfer in progress, and the replies the port holds. With no port the
// slots are kept empty, and replies a bus held are dropped on a load.
void CSIDevice_GBA::DoState(PointerWrap& p)
{
  p.Do(m_next_action);
  p.Do(m_last_cmd);
  p.Do(m_timestamp_sent);

  if (GBALinkPort* port = Host_GetGBALinkPort(m_device_number))
  {
    port->DoState(p);
    return;
  }
  size_t count = 0;
  GBALinkReplies replies{};
  DoGBALinkReplies(p, count, replies);
}
}  // namespace SerialInterface
