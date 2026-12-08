// Copyright 2026 RetroXR
// SPDX-License-Identifier: GPL-2.0-or-later

// The frontend-hosted link bus, asked for once and shared by every emulated
// cable this core can be on. Each wire protocol attaches its own ports on it.

#include "DolphinLibretro/Link.h"

#include "Common/Logging/Log.h"

#include "DolphinLibretro/Common/Globals.h"

namespace Libretro
{
namespace
{
retro_link_interface s_stored{};
const retro_link_interface* g_link = nullptr;
}  // namespace

void ProbeLinkInterface(const retro_link_port_info* const* ports)
{
  g_link = nullptr;
  if (!environ_cb)
    return;

  // The frontend FILLS THE STRUCT, it does not hand back a pointer to one. The
  // address of a pointer variable is the wrong thing to pass and does not fail
  // politely: the function pointers land on eight bytes of stack and the process
  // dies somewhere else entirely.
  retro_link_interface probe{};
  probe.interface_version = RETRO_LINK_INTERFACE_VERSION;
  probe.ports = ports;
  probe.flags = 0;
  if (environ_cb(RETRO_ENVIRONMENT_GET_LINK_INTERFACE, &probe) && probe.attach && probe.detach &&
      probe.peers && probe.send_msg && probe.recv_msg && probe.advance_multi)
  {
    s_stored = probe;
    g_link = &s_stored;
  }

  if (g_link)
    INFO_LOG_FMT(CORE, "Link: the frontend hosts a link bus");
}

const retro_link_interface* GetLinkInterface()
{
  return g_link;
}
}  // namespace Libretro
