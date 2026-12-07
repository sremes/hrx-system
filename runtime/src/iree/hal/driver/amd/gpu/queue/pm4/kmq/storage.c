// Copyright 2026 The IREE Authors
//
// Licensed under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception

#include "iree/hal/driver/amd/gpu/queue/pm4/kmq/storage.h"

#include "iree/base/time.h"
#include "iree/hal/driver/amd/gpu/queue/backing.h"
#include "iree/hal/driver/amd/gpu/queue/s46_probe.h"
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
