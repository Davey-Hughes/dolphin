// Copyright 2026 RetroXR
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include "Common/CommonTypes.h"

class PointerWrap;

namespace Core
{
class System;
}  // namespace Core

// A GameCube's four controller ports as gba-joy ports on the frontend's link
// bus. While they are attached, each retro_run covers a fixed span of emulated
// time and ends at its frame-end tick, not on a VI field.
namespace Libretro::GBALink
{
// Gives the frontend the four ports' entries. retro_init.
void Probe();
// retro_load_game: attaches the four ports for a GameCube disc.
void AttachPorts();
// retro_unload_game, before the core shuts down. Logs the counters.
void DetachPorts();
bool Attached();
// retro_serialize_size, retro_serialize and retro_unserialize, after Dolphin's
// own state: the tick of the frame edge the ports stand at, and the commands
// held for the next frame start. A load numbers the ports from the tick again.
void DoState(PointerWrap& p);

// retro_run, first: the thread the bus takes calls on. A link call made on
// another, the CPU thread in dual core, is handed over to it.
void EnterRun();

// retro_run, around RunSingleFrame: the frame-start advance and the booking of
// the frame-end and link tick events, then the frame-end publish. In dual core
// FrameStart is made by DoFrameStep as it resumes the CPU thread, and FrameEnd
// after RunGpuLoop once that thread is idle, if FrameStarted().
void FrameStart(Core::System& system);
void FrameEnd(Core::System& system);
bool FrameStarted();

// Publishes where the GameCube stands and asks to run on to target, never past
// the promise or the frame end. Receives what landed. Returns the lowest grant.
u64 Advance(u64 target);
}  // namespace Libretro::GBALink
