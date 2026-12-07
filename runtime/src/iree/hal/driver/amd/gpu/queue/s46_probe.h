// Copyright 2026 The IREE Authors
//
// Licensed under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception

// Slice-46 instrumented-build probes: log-only diagnostics plus dormant
// behavior flags (default OFF). All heavy per-submit logging goes through an
// in-memory ring owned by the PM4 KMQ storage TU and is flushed only when a
// device-lost latch is observed, so the submit path keeps its ~50/50 timing.
// Synchronous stderr lines from slices 42/44 are left untouched as the timing
// baseline. Dormant flags are getenv switches read at emit time so a later run
// can enable them without a rebuild; while OFF (default) emission is
// bit-identical to the uninstrumented path.

#ifndef IREE_HAL_DRIVER_AMD_GPU_QUEUE_S46_PROBE_H_
#define IREE_HAL_DRIVER_AMD_GPU_QUEUE_S46_PROBE_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif  // __cplusplus

// Appends one formatted line to the shared ring (never touches stderr).
void s46_ring_log(const char* fmt, ...);

// Flushes all buffered ring lines to stderr with a reason tag.
void s46_ring_flush(const char* reason);

// Dormant behavior switch: true only when the named environment variable is
// set to a value starting with '1'. All slice-46 switches default OFF.
int s46_flag(const char* name);

// Ring-buffers the 64-byte signal line for slots [0,8) of the signal's block
// plus the producing slot identity and queue ordinal. The tag names the
// producer (e.g. "pm4-release" for the compute release vs "sdma-fence").
// Slots past the block capacity log as all-ones. Never touches stderr.
struct iree_hal_amd_gpu_signal_t;
void s46_ring_log_signal_line(const char* tag, unsigned queue_ordinal,
                              const struct iree_hal_amd_gpu_signal_t* signal);

#ifdef __cplusplus
}  // extern "C"
#endif  // __cplusplus

#endif  // IREE_HAL_DRIVER_AMD_GPU_QUEUE_S46_PROBE_H_
