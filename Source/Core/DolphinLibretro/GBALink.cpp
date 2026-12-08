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
#include <cmath>

#include "Common/CommonTypes.h"
#include "Common/Logging/Log.h"
#include "Core/Core.h"
#include "Core/CoreTiming.h"
#include "Core/HW/SI/SI_DeviceGBA.h"
#include "Core/Host.h"
#include "Core/System.h"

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

const retro_link_port_info s_port_info[NUM_PORTS] = {
    {0, JOYLINK_PROTOCOL, "Game Boy Advance cable", TICKS_PER_SECOND, 2, 0, 0},
    {1, JOYLINK_PROTOCOL, "Game Boy Advance cable", TICKS_PER_SECOND, 2, 0, 0},
    {2, JOYLINK_PROTOCOL, "Game Boy Advance cable", TICKS_PER_SECOND, 2, 0, 0},
    {3, JOYLINK_PROTOCOL, "Game Boy Advance cable", TICKS_PER_SECOND, 2, 0, 0},
};
const retro_link_port_info* const s_port_list[NUM_PORTS + 1] = {
    &s_port_info[0], &s_port_info[1], &s_port_info[2], &s_port_info[3], nullptr};

std::array<retro_link_port_t*, NUM_PORTS> s_handles{};
bool s_attached = false;

// Taken at the attach, and kept until the unload.
u64 s_span = 0;
// Where the current retro_run started; not known after an attach or a
// retro_run that stopped short of its frame end.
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

// Link work after GBALinkFrameEnd in the same retro_run.
u64 s_late_calls = 0;
// Transfers whose reply was due past the frame end, asked again next frame.
u64 s_waits_deferred = 0;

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
  unsigned count = 0;
  for (retro_link_port_t* handle : s_handles)
  {
    if (!handle)
      continue;
    retro_link_wait& wait = waits[count];
    wait.handle = handle;
    wait.local_tick = local;
    wait.safe_tick = safe;
    wait.request_tick = request;
    wait.grant = RETRO_LINK_UNBOUNDED;
    wait.wake_flags = reports ? RETRO_LINK_WAKE_MESSAGE | RETRO_LINK_WAKE_TOPOLOGY |
                                    RETRO_LINK_WAKE_DETACHED :
                                RETRO_LINK_WAKE_NONE;
    list[count++] = &wait;
  }
  link->advance_multi(list.data(), count);

  s_published = true;
  s_local = local;
  s_promise = safe;
  s_grant = RETRO_LINK_UNBOUNDED;
  for (unsigned i = 0; i < count; i++)
    s_grant = std::min(s_grant, waits[i].grant);

  // No serial device reads a reply yet, so what has landed is dropped.
  for (unsigned i = 0; i < count; i++)
  {
    while (link->recv_msg(waits[i].handle, nullptr, nullptr, nullptr, nullptr))
    {
    }
  }
  return s_grant;
}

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
  Core::EndFrameByTime(system);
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
  if (!link || system.IsWii())
    return;
  if (system.IsDualCoreMode())
  {
    WARN_LOG_FMT(CORE, "GBA link: no port attached: the CPU runs on a thread of its own");
    return;
  }

  for (unsigned port = 0; port < NUM_PORTS; port++)
  {
    s_handles[port] = link->attach(port, JOYLINK_PROTOCOL, TICKS_PER_SECOND);
    if (s_handles[port])
      s_attached = true;
  }
  if (!s_attached)
    return;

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
  const auto level = s_late_calls || fields_off_span || s_waits_deferred ?
                         Common::Log::LogLevel::LWARNING :
                         Common::Log::LogLevel::LINFO;
  GENERIC_LOG_FMT(Common::Log::LogType::CORE, level,
                  "GBA link: late_calls {} fields_off_span {} waits_deferred {}", s_late_calls,
                  fields_off_span, s_waits_deferred);

  const retro_link_interface* link = GetLinkInterface();
  for (retro_link_port_t*& handle : s_handles)
  {
    if (handle)
      link->detach(handle);
    handle = nullptr;
  }
  Core::SetFrameEndByTime(0);

  s_attached = false;
  s_span = 0;
  s_edge_known = false;
  s_running = false;
  s_published = false;
  s_promise = 0;
  s_grant = RETRO_LINK_UNBOUNDED;
  s_late_calls = 0;
  s_waits_deferred = 0;
}

bool Attached()
{
  return s_attached;
}

void FrameStart(Core::System& system)
{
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

  // Booked first, so that a tick due at the same tick comes after it.
  const u64 now = core_timing.GetTicks();
  SerialInterface::CSIDevice_GBA::ScheduleLinkEvent(
      system, GBALinkEvent::FrameEnd, s_frame_end > now ? static_cast<s64>(s_frame_end - now) : 0);
  BookTick(system);
}

void FrameEnd(Core::System& system)
{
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
  return AdvanceAll(local, std::min({target, safe, s_frame_end}), false);
}
}  // namespace Libretro::GBALink

GBALinkPort* Host_GetGBALinkPort(int)
{
  return nullptr;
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
