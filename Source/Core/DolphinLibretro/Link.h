// Copyright 2026 RetroXR
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include <libretro.h>

namespace Libretro
{
// Asks the frontend for its link bus (RETRO_ENVIRONMENT_GET_LINK_INTERFACE),
// giving it this core's port list. Called from retro_init.
void ProbeLinkInterface(const retro_link_port_info* const* ports);

// The frontend's link bus, or nullptr when it has none. Shared by every cable
// this core can be on.
const retro_link_interface* GetLinkInterface();
}  // namespace Libretro
