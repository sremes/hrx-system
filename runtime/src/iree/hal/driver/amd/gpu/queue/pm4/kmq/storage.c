// Copyright 2026 The IREE Authors
//
// Licensed under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception

#include "iree/hal/driver/amd/gpu/queue/pm4/kmq/storage.h"

#include "iree/base/time.h"
#include "iree/hal/driver/amd/gpu/queue/backing.h"
#include "iree/hal/driver/amd/gpu/queue/s46_probe.h"
#include "iree/hal/driver/amd/gpu/queue/signal.h"
#include "iree/hal/driver/amd/status.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

// Slice-46 shared ring: heavy per-submit diagnostics buffer here and flush
// only on a device-lost latch so the submit path keeps its timing. Single
// definition for the whole iree.dll; all runtime TUs share it.
#define S46_RING_LINES 256
#define S46_RING_WORDS 240
static char s46_ring_buf[S46_RING_LINES][S46_RING_WORDS];
static int s46_ring_head = 0;
static int s46_ring_count = 0;

void s46_ring_log(const char* fmt, ...) {
  char* dst = s46_ring_buf[s46_ring_head];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(dst, S46_RING_WORDS, fmt, ap);
  va_end(ap);
  dst[S46_RING_WORDS - 1] = '\0';
  s46_ring_head = (s46_ring_head + 1) % S46_RING_LINES;
  if (s46_ring_count < S46_RING_LINES) ++s46_ring_count;
}

void s46_ring_flush(const char* reason) {
  int i;
  fprintf(stderr, "[s46-ring] flush reason=%s lines=%d\n", reason,
          s46_ring_count);
  for (i = 0; i < s46_ring_count; ++i) {
    int idx =
        (s46_ring_head - s46_ring_count + i + 2 * S46_RING_LINES) %
        S46_RING_LINES;
    fprintf(stderr, "[s46-ring] %s\n", s46_ring_buf[idx]);
  }
  fflush(stderr);
  // One-shot evidence: a later latch prints only lines buffered after this
  // flush, so multiple flush sites never duplicate the same lines.
  s46_ring_count = 0;
}

int s46_flag(const char* name) {
  const char* value = getenv(name);
  return value != NULL && value[0] == '1';
}

// Slice-47 position-based IB capture: every submit's IB dwords plus host
// timestamps, kept in memory with no submit-path stderr. Dwarf submits are at
// most 80 dwords (320 B), so 128 dwords per entry captures them fully; larger
// prefill submits truncate with the total length retained. ~50 KB total.
#define S47_MAX_SUBMITS 128
#define S47_MAX_DWORDS 128
typedef struct {
  int has;
  int printed;
  void* queue;
  uint64_t position;
  uint64_t pending_off;
  uint64_t pending_len;
  int64_t t_ns;
  int64_t wall_s;
  uint64_t point;
  int point_valid;
  uint32_t ndwords;
  uint32_t dwords[S47_MAX_DWORDS];
} s47_entry_t;
static s47_entry_t s47_entries[S47_MAX_SUBMITS];
static int s47_used = 0;
static int s47_destroy_flushed = 0;

void s47_capture_submit(uint64_t position, uint64_t pending_off,
                        uint64_t pending_len, const uint32_t* dwords,
                        uint64_t data_len_bytes, int64_t t_ns, int64_t wall_s,
                        void* queue) {
  int i, idx = -1;
  for (i = 0; i < s47_used; ++i) {
    if (s47_entries[i].has && s47_entries[i].position == position &&
        s47_entries[i].queue == queue) {
      idx = i;
      break;
    }
  }
  if (idx < 0) {
    if (s47_used < S47_MAX_SUBMITS) {
      idx = s47_used++;
    } else {
      idx = (int)(position % (uint64_t)S47_MAX_SUBMITS);
    }
  }
  s47_entry_t* e = &s47_entries[idx];
  e->has = 1;
  e->printed = 0;
  e->queue = queue;
  e->position = position;
  e->pending_off = pending_off;
  e->pending_len = pending_len;
  e->t_ns = t_ns;
  e->wall_s = wall_s;
  e->point = 0;
  e->point_valid = 0;
  e->ndwords = 0;
  if (dwords != NULL && pending_len != 0) {
    uint64_t want = pending_len / 4;
    uint32_t n = want > S47_MAX_DWORDS ? S47_MAX_DWORDS : (uint32_t)want;
    // Guard against a torn pending extent: only copy what fits.
    if (pending_off + (uint64_t)n * 4 <= data_len_bytes) {
      uint32_t k;
      for (k = 0; k < n; ++k) e->dwords[k] = dwords[k];
      e->ndwords = n;
    }
  }
}

void s47_capture_point(uint64_t position, uint64_t point, void* queue) {
  int i;
  for (i = 0; i < s47_used; ++i) {
    if (s47_entries[i].has && s47_entries[i].position == position &&
        s47_entries[i].queue == queue) {
      s47_entries[i].point = point;
      s47_entries[i].point_valid = 1;
      return;
    }
  }
}

static void s47_print_entry(const s47_entry_t* e) {
  int r, rows;
  fprintf(stderr,
          "[s47-ib] position=%llu queue=%p off=%llu len=%llu ndwords=%u "
          "t_ns=%lld wall_s=%lld point=%llu%s\n",
          (unsigned long long)e->position, e->queue,
          (unsigned long long)e->pending_off,
          (unsigned long long)e->pending_len, e->ndwords, (long long)e->t_ns,
          (long long)e->wall_s, (unsigned long long)e->point,
          e->point_valid ? "" : " (no-point)");
  rows = (e->ndwords + 15) / 16;
  for (r = 0; r < rows; ++r) {
    int c;
    char line[256];
    int off = 0;
    off += snprintf(line + off, sizeof(line) - off, "[s47-ib-dw] pos=%llu r=%d/%d",
                    (unsigned long long)e->position, r, rows);
    for (c = 0; c < 16; ++c) {
      uint32_t idx = (uint32_t)r * 16 + (uint32_t)c;
      if (idx < e->ndwords && off + 10 < (int)sizeof(line)) {
        off += snprintf(line + off, sizeof(line) - off, " %08X",
                        e->dwords[idx]);
      }
    }
    fprintf(stderr, "%s\n", line);
  }
  if (e->pending_len / 4 > e->ndwords) {
    fprintf(stderr,
            "[s47-ib] position=%llu truncated total_dwords=%llu kept=%u\n",
            (unsigned long long)e->position,
            (unsigned long long)(e->pending_len / 4), e->ndwords);
  }
}

static const s47_entry_t* s47_find(uint64_t position) {
  int i;
  const s47_entry_t* best = NULL;
  for (i = 0; i < s47_used; ++i) {
    if (s47_entries[i].has && s47_entries[i].position == position) {
      // Prefer the most recently captured queue on collision.
      best = &s47_entries[i];
    }
  }
  return best;
}

void s47_flush_window(uint64_t center_position, int radius) {
  int64_t p;
  static int s47_window_done = 0;
  // First latch wins: the stuck queue's tail. Later queues latching on the
  // same wedge would only duplicate the same window.
  if (s47_window_done) {
    fprintf(stderr, "[s47] flush-window already done center=%llu (skip)\n",
            (unsigned long long)center_position);
    fflush(stderr);
    return;
  }
  s47_window_done = 1;
  fprintf(stderr, "[s47] flush-window center=%llu radius=%d used=%d\n",
          (unsigned long long)center_position, radius, s47_used);
  for (p = (int64_t)center_position - radius;
       p <= (int64_t)center_position + radius; ++p) {
    const s47_entry_t* found;
    int i;
    if (p < 0) continue;
    found = s47_find((uint64_t)p);
    if (found == NULL) {
      fprintf(stderr, "[s47-ib] position=%lld missing (no native submit)\n",
              (long long)p);
      continue;
    }
    // Mark the backing entry printed to keep the destroy flush disjoint.
    for (i = 0; i < s47_used; ++i) {
      if (s47_entries[i].has &&
          s47_entries[i].position == (uint64_t)p) {
        s47_print_entry(&s47_entries[i]);
        s47_entries[i].printed = 1;
      }
    }
  }
  fflush(stderr);
  s47_dump_pools("latch-window");
}

void s47_flush_all(const char* reason) {
  int i;
  // Deterministic order: ascending position over the captured set.
  fprintf(stderr, "[s47] flush-all reason=%s used=%d\n", reason, s47_used);
  for (;;) {
    uint64_t best_pos = UINT64_MAX;
    int best = -1;
    for (i = 0; i < s47_used; ++i) {
      if (s47_entries[i].has && !s47_entries[i].printed &&
          s47_entries[i].position < best_pos) {
        best_pos = s47_entries[i].position;
        best = i;
      }
    }
    if (best < 0) break;
    s47_print_entry(&s47_entries[best]);
    s47_entries[best].printed = 1;
  }
  fflush(stderr);
}

// Slice-47 pool registry: one live block per queue ordinal, remembered from
// each pm4-release / sdma-fence producer. The latch dumps both 64B lines
// (slots [0,8) and [8,16)) so slot 11 (0x3830058 on q=0) is named with its
// producing queue instead of assumed same-queue.
#define S47_MAX_POOLS 8
static struct {
  int has;
  unsigned queue_ordinal;
  uint64_t base;
  uint8_t* host_values;
  uint32_t stride;
  uint32_t capacity;
} s47_pools[S47_MAX_POOLS];

void s47_register_signal_block(
    unsigned queue_ordinal, const struct iree_hal_amd_gpu_signal_t* signal) {
  const iree_hal_amd_gpu_signal_block_t* block;
  const iree_hal_amd_gpu_signal_frontiers_t* frontiers;
  int i, slot = -1;
  if (signal == NULL || signal->block == NULL) return;
  block = signal->block;
  frontiers = iree_hal_amd_gpu_signal_block_frontiers(block);
  for (i = 0; i < S47_MAX_POOLS; ++i) {
    if (s47_pools[i].has && s47_pools[i].queue_ordinal == queue_ordinal) {
      slot = i;
      break;
    }
    if (!s47_pools[i].has && slot < 0) slot = i;
  }
  if (slot < 0) slot = (int)(queue_ordinal % S47_MAX_POOLS);
  s47_pools[slot].has = 1;
  s47_pools[slot].queue_ordinal = queue_ordinal;
  s47_pools[slot].base = block->device_address;
  s47_pools[slot].host_values = block->host_values;
  s47_pools[slot].stride = block->stride;
  s47_pools[slot].capacity =
      frontiers ? frontiers->capacity : 0;
}

void s47_dump_pools(const char* reason) {
  int i, s;
  fprintf(stderr, "[s47-pool] dump reason=%s pools=%d\n", reason,
          S47_MAX_POOLS);
  for (i = 0; i < S47_MAX_POOLS; ++i) {
    uint64_t line0[8], line1[8];
    if (!s47_pools[i].has) continue;
    for (s = 0; s < 8; ++s) {
      if ((uint32_t)s < s47_pools[i].capacity && s47_pools[i].host_values) {
        memcpy(&line0[s], s47_pools[i].host_values + (uint64_t)s *
                                                      s47_pools[i].stride,
               sizeof(line0[s]));
      } else {
        line0[s] = UINT64_MAX;
      }
      if ((uint32_t)(8 + s) < s47_pools[i].capacity &&
          s47_pools[i].host_values) {
        memcpy(&line1[s], s47_pools[i].host_values +
                              (uint64_t)(8 + s) * s47_pools[i].stride,
               sizeof(line1[s]));
      } else {
        line1[s] = UINT64_MAX;
      }
    }
    fprintf(stderr,
            "[s47-pool] q=%u base=0x%llx stride=%u cap=%u "
            "slots0-7=%llx %llx %llx %llx %llx %llx %llx %llx\n",
            s47_pools[i].queue_ordinal,
            (unsigned long long)s47_pools[i].base, s47_pools[i].stride,
            s47_pools[i].capacity, (unsigned long long)line0[0],
            (unsigned long long)line0[1], (unsigned long long)line0[2],
            (unsigned long long)line0[3], (unsigned long long)line0[4],
            (unsigned long long)line0[5], (unsigned long long)line0[6],
            (unsigned long long)line0[7]);
    fprintf(stderr,
            "[s47-pool] q=%u base=0x%llx stride=%u cap=%u "
            "slots8-15=%llx %llx %llx %llx %llx %llx %llx %llx\n",
            s47_pools[i].queue_ordinal,
            (unsigned long long)s47_pools[i].base, s47_pools[i].stride,
            s47_pools[i].capacity, (unsigned long long)line1[0],
            (unsigned long long)line1[1], (unsigned long long)line1[2],
            (unsigned long long)line1[3], (unsigned long long)line1[4],
            (unsigned long long)line1[5], (unsigned long long)line1[6],
            (unsigned long long)line1[7]);
  }
  fflush(stderr);
}

iree_status_t iree_hal_amd_gpu_pm4_kmq_storage_allocate(
    iree_hal_amd_gpu_context_t* context, uint32_t family_ordinal,
    uint64_t command_capacity, uint32_t submission_capacity,
    const iree_hal_amd_fabric_memory_options_t* memory_options,
    iree_allocator_t host_allocator,
    iree_hal_amd_gpu_pm4_kmq_storage_t** out_storage,
    iree_hal_amd_gpu_pm4_ring_t* out_ring) {
  *out_storage = NULL;
  iree_hal_amd_gpu_pm4_kmq_storage_t* storage = NULL;
  IREE_RETURN_IF_ERROR(iree_allocator_malloc_aligned(
      host_allocator, sizeof(*storage) + submission_capacity * sizeof(uint64_t),
      iree_alignof(iree_hal_amd_gpu_pm4_kmq_storage_t), 0, (void**)&storage));
  *out_storage = storage;
  storage->context = context;
  storage->host_allocator = host_allocator;
  storage->points = (uint64_t*)(storage + 1);
  storage->capacity_mask = submission_capacity - 1;
  iree_atomic_store(&storage->wake_required, 1, iree_memory_order_relaxed);
  const amdf_gpu_kernel_queue_create_info_t create_info = {
      .type = AMDF_STRUCTURE_TYPE_GPU_KERNEL_QUEUE_CREATE_INFO,
      .structure_size = sizeof(create_info),
      .queue_family_ordinal = family_ordinal,
      .maximum_pending_submission_count = submission_capacity,
  };
  IREE_RETURN_IF_ERROR(IREE_HAL_AMD_STATUS_FROM_AMDF(
      context->gpu->kernel_queue_create(context->device, &create_info,
                                        &storage->queue),
      "gpu.kernel_queue_create"));
  amdf_kernel_queue_info_t info;
  IREE_RETURN_IF_ERROR(iree_hal_amd_gpu_context_query_kernel_queue(
      context, storage->queue, &info, &storage->progress));
  fprintf(stderr, "[devlost] kmq-create queue=%p fence_base=%p\n",
          (void*)storage->queue, (void*)storage->progress);
  fflush(stderr);
  IREE_RETURN_IF_ERROR(iree_hal_amd_gpu_backing_allocate(
      context, memory_options, command_capacity, 64, &storage->memory,
      &storage->address));
  s46_ring_log("[s46-table] kmq-ib range addr=0x%llx len=%llu queue=%p",
               (unsigned long long)storage->address,
               (unsigned long long)command_capacity, (void*)storage->queue);
  iree_hal_amd_gpu_pm4_ring_initialize(
      (uint32_t*)storage->memory.contents.data,
      (uint32_t)(command_capacity / sizeof(uint32_t)),
      AMDF_CACHE_TRANSITION_EXECUTOR_NONE, out_ring);
  return iree_ok_status();
}

amdf_status_t iree_hal_amd_gpu_pm4_kmq_storage_submit(
    iree_hal_amd_gpu_pm4_kmq_storage_t* storage, uint64_t position) {
  const amdf_gpu_kernel_queue_submission_info_t submission = {
      .type = AMDF_STRUCTURE_TYPE_GPU_KERNEL_QUEUE_SUBMISSION_INFO,
      .structure_size = sizeof(submission),
      .command_count = 1,
      .commands = &storage->pending,
  };
  uint64_t point = 0;
  const uint64_t pending_offset = storage->pending.byte_offset;
  const uint64_t pending_length = storage->pending.byte_length;
  // Slice-47: position-based capture of EVERY submit (no shape gating). The
  // (1056,320) predicate missed twice; this copy is in-memory with no stderr.
  {
    const uint32_t* s47_dwords = NULL;
    if (pending_length != 0 &&
        pending_offset + pending_length <=
            storage->memory.contents.data_length) {
      s47_dwords = (const uint32_t*)(storage->memory.contents.data +
                                     pending_offset);
    }
    s47_capture_submit(position, pending_offset, pending_length, s47_dwords,
                       storage->memory.contents.data_length,
                       (int64_t)iree_time_now(), (int64_t)time(NULL),
                       (void*)storage->queue);
  }
  if (pending_offset == 1056 && pending_length == 320 &&
      pending_offset + pending_length <= storage->memory.contents.data_length) {
    const uint32_t* dwords =
        (const uint32_t*)(storage->memory.contents.data + pending_offset);
    fprintf(stderr,
            "[devlost] kmq-ib position=%llu off=%llu len=%llu "
            "%08X %08X %08X %08X %08X %08X %08X %08X "
            "%08X %08X %08X %08X %08X %08X %08X %08X\n",
            (unsigned long long)position, (unsigned long long)pending_offset,
            (unsigned long long)pending_length, dwords[0], dwords[1], dwords[2],
            dwords[3], dwords[4], dwords[5], dwords[6], dwords[7], dwords[8],
            dwords[9], dwords[10], dwords[11], dwords[12], dwords[13],
            dwords[14], dwords[15]);
    fflush(stderr);
    // Slice-46: the synchronous line above stays 16 dwords as the timing
    // baseline; the full 80-dword point-7-class IB goes to the ring and is
    // flushed only on a device-lost latch.
    for (int s46_row = 0; s46_row < 5; ++s46_row) {
      const uint32_t* row = dwords + s46_row * 16;
      s46_ring_log(
          "[s46-ib] position=%llu row=%d/5 %08X %08X %08X %08X %08X %08X %08X "
          "%08X %08X %08X %08X %08X %08X %08X %08X %08X",
          (unsigned long long)position, s46_row, row[0], row[1], row[2], row[3],
          row[4], row[5], row[6], row[7], row[8], row[9], row[10], row[11],
          row[12], row[13], row[14], row[15]);
    }
  }
  amdf_status_t status = storage->context->gpu->kernel_queue_submit(
      storage->queue, &submission, &point);
  s47_capture_point(position, point, (void*)storage->queue);
  {
    const uint64_t slot = position & storage->capacity_mask;
    fprintf(stderr,
            "[devlost] kmq-submit position=%llu pending_off=%llu "
            "pending_len=%llu point=%llu points_slot=%llu last_submission=%llu "
            "status=0x%016llX t_ns=%lld wall_s=%lld\n",
            (unsigned long long)position, (unsigned long long)pending_offset,
            (unsigned long long)pending_length, (unsigned long long)point,
            (unsigned long long)storage->points[slot],
            (unsigned long long)storage->last_submission,
            (unsigned long long)status, (long long)iree_time_now(),
            (long long)time(NULL));
    fflush(stderr);
  }
  if (amdf_status_is_ok(status)) {
    storage->points[position & storage->capacity_mask] = point;
    storage->last_submission = point;
    storage->pending.byte_length = 0;
  }
  return status;
}

amdf_status_t iree_hal_amd_gpu_pm4_kmq_storage_refresh(
    iree_hal_amd_gpu_pm4_kmq_storage_t* storage, uint64_t* out_retired) {
  amdf_kernel_queue_status_t snapshot = {
      .type = AMDF_STRUCTURE_TYPE_KERNEL_QUEUE_STATUS,
      .structure_size = sizeof(snapshot),
  };
  amdf_status_t status = storage->context->api->kernel_queue_refresh_status(
      storage->queue, &snapshot);
  {
    const uint64_t retired =
        amdf_status_is_ok(status) ? snapshot.retired_submission : UINT64_MAX;
    fprintf(stderr,
            "[devlost] kmq-refresh retired=%llu terminal=0x%016llX "
            "status=0x%016llX t_ns=%lld wall_s=%lld\n",
            (unsigned long long)retired,
            (unsigned long long)snapshot.terminal_status,
            (unsigned long long)status, (long long)iree_time_now(),
            (long long)time(NULL));
    fflush(stderr);
  }
  if (amdf_status_is_ok(status)) {
    status = snapshot.terminal_status;
    *out_retired = snapshot.retired_submission;
  }
  return status;
}

amdf_status_t iree_hal_amd_gpu_pm4_kmq_storage_arm(
    iree_hal_amd_gpu_pm4_kmq_storage_t* storage, uint64_t submission) {
  if (submission == storage->armed_submission) {
    return AMDF_STATUS_OK;
  }
  amdf_status_t status =
      storage->context->api->kernel_queue_request_notification(
          storage->queue, submission, &storage->context->kernel_notification);
  if (amdf_status_is_ok(status)) {
    storage->armed_submission = submission;
  }
  return status;
}

static void iree_hal_amd_gpu_pm4_kmq_storage_released(void* user_data) {
  iree_hal_amd_gpu_pm4_kmq_storage_t* storage = user_data;
  iree_allocator_free_aligned(storage->host_allocator, storage);
}

amdf_status_t iree_hal_amd_gpu_pm4_kmq_storage_inactivate(
    iree_hal_amd_gpu_pm4_kmq_storage_t* storage) {
  if (!storage) {
    return AMDF_STATUS_OK;
  }
  if (!amdf_status_is_ok(storage->removal_status)) {
    return storage->removal_status;
  }
  if (storage->queue && !storage->inactivated) {
    const amdf_status_t status =
        storage->context->gpu->kernel_queue_inactivate(storage->queue);
    if (!amdf_status_is_ok(status)) {
      storage->removal_status = status;
      return status;
    }
    storage->inactivated = true;
  }
  return AMDF_STATUS_OK;
}

amdf_status_t iree_hal_amd_gpu_pm4_kmq_storage_free(
    iree_hal_amd_gpu_pm4_kmq_storage_t* storage) {
  if (!storage) {
    return AMDF_STATUS_OK;
  }
  if (!amdf_status_is_ok(storage->removal_status)) {
    return storage->removal_status;
  }
  iree_hal_amd_gpu_context_t* context = storage->context;
  if (storage->queue && storage->last_submission && !storage->inactivated) {
    amdf_status_t status = context->api->kernel_queue_wait(
        storage->queue, storage->last_submission, AMDF_TIMEOUT_INFINITE, 0);
    if (!amdf_status_is_ok(status)) {
      return status;
    }
  }
  // Slice-47: clean-exit survivor baseline. The first destroy to run flushes
  // every captured submit not already printed by a latch window; later
  // destroys are no-ops so the four KMQ queues share one baseline dump.
  if (!s47_destroy_flushed) {
    s47_destroy_flushed = 1;
    s47_flush_all("kmq-destroy-clean");
    s47_dump_pools("destroy-clean");
  }
  if (storage->queue) {
    fprintf(stderr, "[devlost] kmq-destroy queue=%p fence_base=%p\n",
            (void*)storage->queue, (void*)storage->progress);
    fflush(stderr);
    const amdf_status_t status =
        context->api->kernel_queue_destroy(storage->queue);
    if (status == amdf_make_api_status(AMDF_STATUS_CODE_BUSY)) {
      return status;
    }
    storage->queue = NULL;
    storage->removal_status = status;
    if (!amdf_status_is_ok(status)) {
      return status;
    }
  }
  iree_hal_amd_gpu_context_release_memory(
      context, 1, &storage->memory,
      (iree_hal_amd_fabric_memory_release_callback_t){
          .fn = iree_hal_amd_gpu_pm4_kmq_storage_released,
          .user_data = storage},
      &storage->release);
  return AMDF_STATUS_OK;
}
