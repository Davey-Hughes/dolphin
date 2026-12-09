// Copyright 2026 RetroXR
// SPDX-License-Identifier: GPL-2.0-or-later

// A GameCube's serial ports reaching Game Boy Advances the frontend is also
// running, over a bus the frontend hosts.
//
// Dolphin has always been able to talk to an external mGBA, over a pair of TCP
// sockets: one carrying JOY bus commands and replies, the other carrying a time
// slice, because TCP has no shared clock and the Game Boy Advance would
// otherwise have no idea how far to run. A frontend running both emulators has
// a clock they are both on. The four controller ports join its bus at load,
// and this console keeps to the bus's rules of time: every retro_run covers the
// same span of emulated time, starts with an advance of every port, ends with
// a publish at the frame-end tick, and between the two a CoreTiming tick meets
// the bus before the CPU passes its grant.

#include "DolphinLibretro/GBALink.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <thread>

#include "Common/ChunkFile.h"
#include "Common/CommonTypes.h"
#include "Common/Event.h"
#include "Common/Logging/Log.h"
#include "Core/Core.h"
#include "Core/CoreTiming.h"
#include "Core/HW/CPU.h"
#include "Core/HW/SI/SI_Device.h"
#include "Core/HW/SI/SI_DeviceGBA.h"
#include "Core/Host.h"
#include "Core/System.h"
#include "VideoCommon/Fifo.h"

#include "DolphinLibretro/Link.h"

namespace Libretro::GBALink
{
namespace
{
constexpr unsigned NUM_PORTS = 4;

// Named the same at both ends, which is what lets the frontend refuse to join a
// GameCube lead to a Game Boy link lead. They are different cables and different
// conversations, and a bus that let one stand in for the other would produce a
// machine that answers in a language nobody asked a question in.
constexpr const char JOYLINK_PROTOCOL[] = "gba-joy";

// The GameCube's clock: every port counts CoreTiming ticks.
constexpr u64 TICKS_PER_SECOND = 486000000;

// How far ahead of where it stands this console promises to send nothing: a
// command lands at the GBA no sooner than a one-byte command's time on the
// wire (46.5 us) after its transfer starts.
constexpr u64 PROMISE_AHEAD = 22599;

// Message kinds, matching the driver at the other end byte for byte. Packed by
// hand rather than shipped as a struct: the two ends are separate programs and
// a shared layout would be an assumption nobody remembers having made.
//
// THESE ARE POSITIONS IN mGBA'S ENUM, NOT NAMES, and that enum lives in
// another repository. It reads:
//
//     NL_MODE = 1, NL_XFER_START, NL_XFER_DATA, NL_LINES, NL_STATE_ACK,
//     NL_JOY_CMD, NL_JOY_REPLY
//
// so the GameCube's two are 6 and 7. They were 5 and 6 until mGBA's
// 0192b7b7f (2026-08-24) added NL_STATE_ACK in the MIDDLE of that list,
// renumbering everything after it and leaving these two stale. Nothing
// failed loudly: Dolphin went on sending a 5, mGBA read 5 as NL_STATE_ACK,
// dropped it as not-a-JOY-command and never replied. Measured, the console
// sent 2863 commands and received nothing across ninety seconds while the
// handheld sat on the BIOS screen -- and the probe still said PASS.
//
// If a new kind is ever needed, APPEND it. Inserting one silently breaks
// this file, and only this file, from a commit in a different repository.
constexpr size_t MSG_SIZE = 12;
constexpr u8 NL_JOY_CMD = 6;
constexpr u8 NL_JOY_REPLY = 7;

const retro_link_port_info s_port_info[NUM_PORTS] = {
    {0, JOYLINK_PROTOCOL, "Game Boy Advance cable", TICKS_PER_SECOND, 2, 0, 0},
    {1, JOYLINK_PROTOCOL, "Game Boy Advance cable", TICKS_PER_SECOND, 2, 0, 0},
    {2, JOYLINK_PROTOCOL, "Game Boy Advance cable", TICKS_PER_SECOND, 2, 0, 0},
    {3, JOYLINK_PROTOCOL, "Game Boy Advance cable", TICKS_PER_SECOND, 2, 0, 0},
};
const retro_link_port_info* const s_port_list[NUM_PORTS + 1] = {
    &s_port_info[0], &s_port_info[1], &s_port_info[2], &s_port_info[3], nullptr};

bool s_attached = false;

// Taken at the attach, and kept until the unload.
u64 s_span = 0;
// Where the current retro_run started, kept in a save state; not known after
// an attach or a retro_run that stopped short of its frame end.
bool s_edge_known = false;
u64 s_edge = 0;
u64 s_frame_end = 0;
// From the frame-start advance until GBALinkFrameEnd falls due.
bool s_running = false;

// What the latest advance published, and the lowest grant it got.
bool s_published = false;
u64 s_local = 0;
u64 s_promise = 0;
u64 s_grant = RETRO_LINK_UNBOUNDED;

// Link calls after GBALinkFrameEnd in the same retro_run that would need the
// bus: a tick, an advance, or a wait for a reply that would have to advance.
u64 s_late_calls = 0;
// The block the CPU finishes after GBALinkFrameEnd: its commands, held for the
// next frame start, and its takes of replies already landed with its polls for
// a reply due at or past the frame end.
u64 s_held_sends = 0;
u64 s_overrun_takes = 0;
// Polls inside the frame for a reply due at or past its end, asked again next
// frame.
u64 s_waits_deferred = 0;
// Polls for a reply due inside the frame whose grant was still short of the
// due tick after one advance, asked again after the SI's transfer interval.
u64 s_waits_short = 0;

// The thread running retro_run, the only one the bus takes calls on.
std::atomic<std::thread::id> s_run_thread;
// From a frame start until the FrameEnd that closes it.
bool s_frame_started = false;

// In dual core the link calls come from the CPU's own thread. It hands each
// to the retro_run thread, which makes it from RunGpuLoop's pump, and waits
// for the answer.
struct HandOver
{
  enum class Call
  {
    AdvanceAll,
    Send,
  };
  Call call = Call::AdvanceAll;
  // AdvanceAll's arguments and its lowest grant.
  u64 local = 0;
  u64 request = 0;
  bool reports = false;
  u64 grant = 0;
  // send_msg's, and whether the bus took it.
  retro_link_port_t* handle = nullptr;
  u64 stamp = 0;
  const u8* msg = nullptr;
  bool sent = false;
  Common::Event done;
};

// One call at a time, so the bus sees them in single core's order.
std::atomic<HandOver*> s_hand_over{nullptr};
// Kept across calls, since the retro_run thread may still be inside done.Set()
// when the CPU thread wakes.
thread_local HandOver tls_hand_over;

// The hand-overs and the CPU thread's wait for each, counted on that thread,
// and the retro_run thread's time making them.
u64 s_hand_overs = 0;
std::chrono::steady_clock::duration s_hand_over_waited{};
std::chrono::steady_clock::duration s_hand_over_longest{};
std::chrono::steady_clock::duration s_hand_over_served{};

bool OnRunThread()
{
  return std::this_thread::get_id() == s_run_thread.load(std::memory_order_relaxed);
}

void HandOverAndWait(HandOver& call)
{
  const auto start = std::chrono::steady_clock::now();
  // Sequentially consistent, as is the pump's check: Wakeup reads the loop's
  // state after it, and with a weaker store may skip the wake and lose it.
  s_hand_over.store(&call);
  Core::System::GetInstance().GetFifo().WakeGpuLoop();
  call.done.Wait();
  const auto waited = std::chrono::steady_clock::now() - start;
  ++s_hand_overs;
  s_hand_over_waited += waited;
  s_hand_over_longest = std::max(s_hand_over_longest, waited);
}

bool SendMsg(retro_link_port_t* handle, u64 stamp, const u8* msg)
{
  return GetLinkInterface()->send_msg(handle, stamp, RETRO_LINK_BROADCAST, msg, MSG_SIZE);
}

bool SendOnRunThread(retro_link_port_t* handle, u64 stamp, const u8* msg)
{
  if (OnRunThread())
    return SendMsg(handle, stamp, msg);
  HandOver& call = tls_hand_over;
  call.call = HandOver::Call::Send;
  call.handle = handle;
  call.stamp = stamp;
  call.msg = msg;
  HandOverAndWait(call);
  return call.sent;
}

// A command made after GBALinkFrameEnd, sent at the next frame start with the
// stamp it was made with.
struct HeldSend
{
  bool held = false;
  u64 stamp = 0;
  std::array<u8, MSG_SIZE> msg{};
};

// One controller port's lead, which the SI device borrows.
class Port final : public GBALinkPort
{
public:
  retro_link_port_t* Handle() const { return m_handle; }

  void Attach(retro_link_port_t* handle)
  {
    m_handle = handle;
    m_connected = false;
    m_held_count = 0;
    m_send = {};
  }

  void Detach()
  {
    if (m_handle)
      GetLinkInterface()->detach(m_handle);
    Attach(nullptr);
  }

  void ReadPeers()
  {
    unsigned count = 0;
    m_connected = GetLinkInterface()->peers(m_handle, &count) >= 0 && count >= 2;
  }

  // After every advance: the peers again when the bus has changed, then the
  // replies that have landed, held with their landing ticks.
  void Receive(u32 wake_flags)
  {
    const retro_link_interface* link = GetLinkInterface();
    if (wake_flags & (RETRO_LINK_WAKE_TOPOLOGY | RETRO_LINK_WAKE_DETACHED))
      ReadPeers();

    std::array<u8, MSG_SIZE> msg;
    for (;;)
    {
      u64 landing = 0;
      size_t len = msg.size();
      if (!link->recv_msg(m_handle, &landing, nullptr, msg.data(), &len))
      {
        if (!len)
          break;
        // Too long for a JOY message, and it would block the queue.
        link->recv_msg(m_handle, nullptr, nullptr, nullptr, &len);
        continue;
      }
      if (len == MSG_SIZE && msg[0] == NL_JOY_REPLY)
        Hold(landing, msg);
    }
  }

  bool Connected() override { return m_connected; }

  void SendCommand(const u8* data, size_t len, u64 landing_ticks) override
  {
    const auto cmd = static_cast<SerialInterface::EBufferCommands>(data[0]);
    const u64 start = landing_ticks - SerialInterface::SIDevice_GetGBACommandTime(
                                          Core::System::GetInstance().GetSystemTimers(), cmd);
    size_t stale = 0;
    while (stale < m_held_count && m_held[stale].landing < start)
      stale++;
    Drop(stale);

    std::array<u8, MSG_SIZE> msg{};
    msg[0] = NL_JOY_CMD;
    msg[4] = data[0];
    if (len > 1)
      std::memcpy(&msg[5], &data[1], std::min<size_t>(len - 1, 4));

    if (!s_running)
    {
      if (m_send.held)
      {
        ERROR_LOG_FMT(CORE, "GBA link: a command held already; {:02x} landing at {} is dropped",
                      data[0], landing_ticks);
        return;
      }
      m_send = {true, landing_ticks, msg};
      ++s_held_sends;
      return;
    }
    Send(landing_ticks, msg);
  }

  // At the frame start, after the frame-start advance.
  void SendHeld()
  {
    if (!m_send.held)
      return;
    m_send.held = false;
    Send(m_send.stamp, m_send.msg);
  }

  HeldSend& Held() { return m_send; }

  // A check, not a wait: the SI device asks once the transfer time has passed,
  // and by then the link tick has run the bus to the due tick, or to within
  // the CPU's overrun of it, which one advance covers. A reply landing at the
  // due tick is received once the grant passes it.
  bool AwaitReply(u64 due_ticks) override
  {
    if (due_ticks >= s_frame_end)
    {
      if (s_running)
        ++s_waits_deferred;
      else
        ++s_overrun_takes;
      return false;
    }
    if (s_grant <= due_ticks)
    {
      if (!s_running)
      {
        ++s_late_calls;
        return false;
      }
      Advance(due_ticks + 1);
    }
    if (s_grant > due_ticks)
      return true;
    ++s_waits_short;
    return false;
  }

  // Never advances, so after the frame end it reads only replies already
  // landed.
  int TakeReply(u8* data, u8 bytes, u64 due_ticks) override
  {
    if (!s_running)
      ++s_overrun_takes;
    if (!m_held_count || m_held[0].landing > due_ticks)
      return 0;
    const u8 got = std::min(bytes, m_held[0].len);
    std::memcpy(data, m_held[0].data.data(), got);
    Drop(1);
    return got;
  }

  // The replies held, which landed before the frame edge the state is taken
  // at.
  void DoState(PointerWrap& p) override
  {
    SerialInterface::DoGBALinkReplies(p, m_held_count, m_held);
  }

private:
  void Send(u64 stamp, const std::array<u8, MSG_SIZE>& msg)
  {
    if (stamp < s_promise)
      ERROR_LOG_FMT(CORE, "GBA link: command stamp {} below the promise {}", stamp, s_promise);
    if (!SendOnRunThread(m_handle, stamp, msg.data()))
      ERROR_LOG_FMT(CORE, "GBA link: command {:02x} landing at {} refused", msg[4], stamp);
  }

  // Replies come off the bus in landing order, so they are held in it.
  void Hold(u64 landing, const std::array<u8, MSG_SIZE>& msg)
  {
    if (m_held_count == m_held.size())
    {
      ERROR_LOG_FMT(CORE, "GBA link: {} replies held already; one landing at {} is dropped",
                    m_held.size(), landing);
      return;
    }
    SerialInterface::GBALinkReply& reply = m_held[m_held_count++];
    reply.landing = landing;
    reply.len = std::min<u8>(msg[4], static_cast<u8>(reply.data.size()));
    std::memcpy(reply.data.data(), &msg[5], reply.len);
  }

  void Drop(size_t count)
  {
    if (!count)
      return;
    std::move(m_held.begin() + count, m_held.begin() + m_held_count, m_held.begin());
    m_held_count -= count;
  }

  retro_link_port_t* m_handle = nullptr;
  // Whether a GBA is on the other end of the cable.
  bool m_connected = false;
  SerialInterface::GBALinkReplies m_held{};
  size_t m_held_count = 0;
  HeldSend m_send;
};

std::array<Port, NUM_PORTS> s_ports;

// The one advance_multi: every attached port at the same local tick, promise
// and request. Then every port is drained. Returns the lowest grant.
u64 AdvanceAll(u64 local, u64 request, bool reports)
{
  const retro_link_interface* link = GetLinkInterface();
  u64 safe = local + PROMISE_AHEAD;

  if (s_published && local < s_local)
    ERROR_LOG_FMT(CORE, "GBA link: local tick {} below the last, {}", local, s_local);
  if (safe < s_promise)
  {
    ERROR_LOG_FMT(CORE, "GBA link: promise {} below the last, {}", safe, s_promise);
    safe = s_promise;
  }
  if (request > safe || request > s_frame_end)
  {
    ERROR_LOG_FMT(CORE, "GBA link: request {} past the promise {} or the frame end {}", request,
                  safe, s_frame_end);
  }

  std::array<retro_link_wait, NUM_PORTS> waits{};
  std::array<retro_link_wait*, NUM_PORTS> list{};
  std::array<Port*, NUM_PORTS> ports{};
  unsigned count = 0;
  for (Port& port : s_ports)
  {
    if (!port.Handle())
      continue;
    retro_link_wait& wait = waits[count];
    wait.handle = port.Handle();
    wait.local_tick = local;
    wait.safe_tick = safe;
    wait.request_tick = request;
    wait.grant = RETRO_LINK_UNBOUNDED;
    wait.wake_flags = reports ? RETRO_LINK_WAKE_MESSAGE | RETRO_LINK_WAKE_TOPOLOGY |
                                    RETRO_LINK_WAKE_DETACHED :
                                RETRO_LINK_WAKE_NONE;
    ports[count] = &port;
    list[count++] = &wait;
  }
  link->advance_multi(list.data(), count);

  s_published = true;
  s_local = local;
  s_promise = safe;
  s_grant = RETRO_LINK_UNBOUNDED;
  for (unsigned i = 0; i < count; i++)
    s_grant = std::min(s_grant, waits[i].grant);

  for (unsigned i = 0; i < count; i++)
    ports[i]->Receive(waits[i].wake_flags);
  return s_grant;
}

u64 AdvanceAllOnRunThread(u64 local, u64 request, bool reports)
{
  if (OnRunThread())
    return AdvanceAll(local, request, reports);
  HandOver& call = tls_hand_over;
  call.call = HandOver::Call::AdvanceAll;
  call.local = local;
  call.request = request;
  call.reports = reports;
  HandOverAndWait(call);
  return call.grant;
}

// RunGpuLoop's pump, on the retro_run thread. An advance the bus cannot grant
// yet parks this thread here while the frontend runs the other consoles.
void ServeHandOver()
{
  if (!s_hand_over.load())
    return;
  HandOver* call = s_hand_over.exchange(nullptr, std::memory_order_acquire);
  if (!call)
    return;
  const auto start = std::chrono::steady_clock::now();
  switch (call->call)
  {
  case HandOver::Call::AdvanceAll:
    call->grant = AdvanceAll(call->local, call->request, call->reports);
    break;
  case HandOver::Call::Send:
    call->sent = SendMsg(call->handle, call->stamp, call->msg);
    break;
  }
  s_hand_over_served += std::chrono::steady_clock::now() - start;
  call->done.Set();
}

// FrameStart and FrameEnd book and remove CoreTiming events, which only the
// CPU thread may. In dual core they run on the retro_run thread while the CPU
// thread is idle, declared as it, as retro_serialize does.
class AsCPUThread
{
public:
  AsCPUThread() : m_was_cpu(Core::IsCPUThread())
  {
    if (!m_was_cpu)
      Core::DeclareAsCPUThread();
  }
  ~AsCPUThread()
  {
    if (!m_was_cpu)
      Core::UndeclareAsCPUThread();
  }
  AsCPUThread(const AsCPUThread&) = delete;
  AsCPUThread& operator=(const AsCPUThread&) = delete;

private:
  bool m_was_cpu;
};

// The CPU meets the bus again at the lowest grant, and at most a promise's
// reach after the tick it published. Nothing to meet while nothing bounds it.
void BookTick(Core::System& system)
{
  if (s_grant == RETRO_LINK_UNBOUNDED)
    return;
  const u64 at = std::min(s_grant, s_local + PROMISE_AHEAD);
  const u64 now = system.GetCoreTiming().GetTicks();
  SerialInterface::CSIDevice_GBA::ScheduleLinkEvent(system, GBALinkEvent::Tick,
                                                    at > now ? static_cast<s64>(at - now) : 0);
}

void Tick(Core::System& system)
{
  if (!s_running)
  {
    ++s_late_calls;
    return;
  }
  Advance(s_frame_end);
  BookTick(system);
}

void FrameEndDue(Core::System& system)
{
  s_running = false;
  SerialInterface::CSIDevice_GBA::RemoveLinkEvents(system);
  // The events due after this one run in the next retro_run, after its
  // frame-start advance.
  system.GetCoreTiming().EndDispatch();
  Core::EndFrameByTime(system);
}

// Dual core: DoFrameStep's, before it resumes the CPU thread, which can tick
// or send at once. Paused is not idle: after a Break the CPU thread runs on to
// its slice's end.
void FrameStartHook(Core::System& system)
{
  system.GetCPU().WaitForIdle();
  FrameStart(system);
}
}  // namespace

void Probe()
{
  ProbeLinkInterface(s_port_list);
}

void AttachPorts()
{
  const retro_link_interface* link = GetLinkInterface();
  Core::System& system = Core::System::GetInstance();
  if (!link || system.IsWii() || system.IsTriforce())
    return;

  for (unsigned port = 0; port < NUM_PORTS; port++)
  {
    s_ports[port].Attach(link->attach(port, JOYLINK_PROTOCOL, TICKS_PER_SECOND));
    if (s_ports[port].Handle())
      s_attached = true;
  }
  if (!s_attached)
    return;

  if (system.IsDualCoreMode())
  {
    system.GetFifo().SetGpuLoopPump(ServeHandOver);
    Core::SetFrameStartHook(FrameStartHook);
  }

  // The frame the core reports to the frontend: NTSC 8108100 ticks, PAL 9720000.
  // Not GetTicksPerField() at the first frame, where the boot video defaults
  // give half a field.
  retro_system_av_info av_info{};
  retro_get_system_av_info(&av_info);
  s_span = static_cast<u64>(std::llround(TICKS_PER_SECOND / av_info.timing.fps));
  INFO_LOG_FMT(CORE, "GBA link: ports on the frontend's bus at {} Hz, each retro_run spans {} ticks",
               TICKS_PER_SECOND, s_span);
}

void DetachPorts()
{
  if (!s_attached)
    return;

  const u64 fields_off_span = Core::FieldsOffSpan();
  const auto level = s_late_calls                     ? Common::Log::LogLevel::LERROR :
                     fields_off_span || s_waits_short ? Common::Log::LogLevel::LWARNING :
                                                        Common::Log::LogLevel::LINFO;
  GENERIC_LOG_FMT(Common::Log::LogType::CORE, level,
                  "GBA link: late_calls {} held_sends {} overrun_takes {} fields_off_span {} "
                  "waits_deferred {} waits_short {}",
                  s_late_calls, s_held_sends, s_overrun_takes, fields_off_span, s_waits_deferred,
                  s_waits_short);
  const auto us = [](std::chrono::steady_clock::duration d) {
    return std::chrono::duration_cast<std::chrono::microseconds>(d).count();
  };
  INFO_LOG_FMT(CORE, "GBA link: hand-overs {} waited {} us (longest {} us) served {} us",
               s_hand_overs, us(s_hand_over_waited), us(s_hand_over_longest),
               us(s_hand_over_served));

  Core::System& system = Core::System::GetInstance();
  system.GetFifo().SetGpuLoopPump(nullptr);
  Core::SetFrameStartHook(nullptr);
  for (Port& port : s_ports)
    port.Detach();
  Core::SetFrameEndByTime(0);

  s_attached = false;
  s_span = 0;
  s_edge_known = false;
  s_running = false;
  s_published = false;
  s_promise = 0;
  s_grant = RETRO_LINK_UNBOUNDED;
  s_late_calls = 0;
  s_held_sends = 0;
  s_overrun_takes = 0;
  s_waits_deferred = 0;
  s_waits_short = 0;
  s_frame_started = false;
  s_hand_overs = 0;
  s_hand_over_waited = {};
  s_hand_over_longest = {};
  s_hand_over_served = {};
}

bool Attached()
{
  return s_attached;
}

void DoState(PointerWrap& p)
{
  // The CPU stops past the frame-end tick, so the clock at an edge is not the
  // edge, which the bus has paired with an instant of its timeline.
  bool edge_known = s_edge_known;
  u64 edge = s_edge;
  p.Do(edge_known);
  p.Do(edge);
  // A command the CPU made past the frame end waits across the edge.
  std::array<HeldSend, NUM_PORTS> sends;
  for (unsigned port = 0; port < NUM_PORTS; port++)
  {
    sends[port] = s_ports[port].Held();
    p.Do(sends[port].held);
    p.Do(sends[port].stamp);
    p.Do(sends[port].msg);
  }
  if (!p.IsReadMode() || !s_attached)
    return;
  s_edge_known = edge_known;
  s_edge = edge;
  for (unsigned port = 0; port < NUM_PORTS; port++)
    s_ports[port].Held() = s_ports[port].Handle() ? sends[port] : HeldSend{};
  Core::ForgetLastField();

  // Nothing published before the load bounds the next advance. A state is
  // taken at a frame edge, where no link event is booked.
  s_published = false;
  s_local = 0;
  s_promise = 0;
  s_grant = RETRO_LINK_UNBOUNDED;

  // The bus loaded with the state reports no change of membership.
  for (Port& port : s_ports)
  {
    if (port.Handle())
      port.ReadPeers();
  }
}

void EnterRun()
{
  s_run_thread.store(std::this_thread::get_id(), std::memory_order_relaxed);
}

void FrameStart(Core::System& system)
{
  AsCPUThread as_cpu_thread;
  s_frame_started = true;
  auto& core_timing = system.GetCoreTiming();
  if (!s_edge_known)
  {
    s_edge = core_timing.GetTicks();
    s_edge_known = true;
  }
  s_frame_end = s_edge + s_span;
  s_running = true;
  Core::SetFrameEndByTime(s_span);

  AdvanceAll(s_edge, s_edge, true);
  for (Port& port : s_ports)
    port.SendHeld();

  // Booked first, so that a tick due at the same tick comes after it.
  const u64 now = core_timing.GetTicks();
  SerialInterface::CSIDevice_GBA::ScheduleLinkEvent(
      system, GBALinkEvent::FrameEnd, s_frame_end > now ? static_cast<s64>(s_frame_end - now) : 0);
  BookTick(system);
}

void FrameEnd(Core::System& system)
{
  AsCPUThread as_cpu_thread;
  s_frame_started = false;
  SerialInterface::CSIDevice_GBA::RemoveLinkEvents(system);
  if (s_running)
  {
    WARN_LOG_FMT(CORE, "GBA link: retro_run stopped at tick {}, short of its frame end {}",
                 system.GetCoreTiming().GetTicks(), s_frame_end);
    s_running = false;
    s_edge_known = false;
    return;
  }

  // The CPU may have finished an instruction past the frame end; on the bus it
  // stopped there, and carries the rest into the next retro_run.
  AdvanceAll(s_frame_end, s_frame_end, false);
  s_edge = s_frame_end;
}

bool FrameStarted()
{
  return s_frame_started;
}

u64 Advance(u64 target)
{
  if (!s_running)
  {
    ++s_late_calls;
    return s_grant;
  }
  const u64 now = Core::System::GetInstance().GetCoreTiming().GetTicks();
  const u64 local = std::min({now, s_grant, s_frame_end});
  const u64 safe = std::max(s_promise, local + PROMISE_AHEAD);
  return AdvanceAllOnRunThread(local, std::min({target, safe, s_frame_end}), false);
}
}  // namespace Libretro::GBALink

GBALinkPort* Host_GetGBALinkPort(int device_number)
{
  if (device_number < 0 || device_number >= static_cast<int>(Libretro::GBALink::NUM_PORTS))
    return nullptr;
  auto& port = Libretro::GBALink::s_ports[device_number];
  return port.Handle() ? &port : nullptr;
}

void Host_GBALinkEvent(Core::System& system, GBALinkEvent event, s64)
{
  if (!Libretro::GBALink::Attached())
    return;
  switch (event)
  {
  case GBALinkEvent::Tick:
    Libretro::GBALink::Tick(system);
    break;
  case GBALinkEvent::FrameEnd:
    Libretro::GBALink::FrameEndDue(system);
    break;
  }
}
