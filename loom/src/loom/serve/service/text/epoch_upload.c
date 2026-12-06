// Copyright 2026 The IREE Authors
//
// Licensed under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception

#include "loom/serve/service/text/epoch_upload.h"

#include <stdio.h>

#include "loom/runtime/program/transfer_plan.h"

iree_status_t loom_serve_text_epoch_upload(
    loom_runtime_execution_t* execution, iree_const_byte_span_t plan,
    const iree_const_byte_span_t packets[LOOM_SERVE_TEXT_UPLOAD_PACKET_COUNT],
    iree_hal_buffer_t* const targets[LOOM_SERVE_TEXT_UPLOAD_PACKET_COUNT]) {
  uint64_t source_lengths[LOOM_SERVE_TEXT_UPLOAD_PACKET_COUNT];
  uint64_t target_lengths[LOOM_SERVE_TEXT_UPLOAD_PACKET_COUNT];
  for (iree_host_size_t i = 0; i < LOOM_SERVE_TEXT_UPLOAD_PACKET_COUNT; ++i) {
    source_lengths[i] = packets[i].data_length;
    target_lengths[i] = iree_hal_buffer_byte_length(targets[i]);
  }
  loom_runtime_transfer_plan_t placements;
  iree_status_t plan_status = loom_runtime_transfer_plan_initialize(
      plan, IREE_ARRAYSIZE(source_lengths), source_lengths,
      IREE_ARRAYSIZE(target_lengths), target_lengths, &placements);
  if (!iree_status_is_ok(plan_status)) {
    // Slice 28 LOUD bound: surface the offending extents instead of silently
    // submitting a truncated plan. plan.data_length is the authored byte
    // table; source/target lengths are the packet and slab extents above.
    fprintf(stderr,
            "[serve-disc] epoch-upload plan REJECTED plan_bytes=%zu "
            "src=[%llu,%llu] dst=[%llu,%llu]\n",
            plan.data_length, (unsigned long long)source_lengths[0],
            (unsigned long long)source_lengths[1],
            (unsigned long long)target_lengths[0],
            (unsigned long long)target_lengths[1]);
    fflush(stderr);
    return plan_status;
  }
  // Batching bounds stack use, not the number of source ranges. HAL captures
  // the descriptors during submission; only packet bytes escape this call.
  iree_hal_transfer_operation_t operations[64];
  iree_hal_transfer_region_t operations_regions[IREE_ARRAYSIZE(operations)];
  iree_host_size_t operation_count = 0;
  uint64_t completion = 0;
  iree_status_t status = iree_ok_status();
  for (iree_host_size_t i = 0;
       i < placements.count && iree_status_is_ok(status); ++i) {
    const loom_runtime_transfer_range_t range =
        loom_runtime_transfer_plan_range(placements, i);
    if (!range.length) {
      continue;
    }
    // Slice 28 LOUD re-assert: offsets must stay inside data_length even
    // though the plan initializer already checked them. Fail here, never
    // submit a pointer past the packet or slab end.
    if (range.source_offset + range.length >
            source_lengths[range.source_binding] ||
        range.target_offset + range.length >
            target_lengths[range.target_binding]) {
      fprintf(stderr,
              "[serve-disc] epoch-upload range OOB i=%zu src=%llu off=%llu "
              "len=%llu src_len=%llu dst=%llu off=%llu dst_len=%llu\n",
              i, (unsigned long long)range.source_binding,
              (unsigned long long)range.source_offset,
              (unsigned long long)range.length,
              (unsigned long long)source_lengths[range.source_binding],
              (unsigned long long)range.target_binding,
              (unsigned long long)range.target_offset,
              (unsigned long long)target_lengths[range.target_binding]);
      fflush(stderr);
      return iree_make_status(
          IREE_STATUS_OUT_OF_RANGE,
          "epoch upload range exceeds packet data_length or slab length");
    }
    operations_regions[operation_count] = (iree_hal_transfer_region_t){
        .row_length = range.length, .row_count = 1, .slice_count = 1};
    operations[operation_count] = (iree_hal_transfer_operation_t){
        .type = IREE_HAL_TRANSFER_OPERATION_TYPE_UPLOAD,
        .upload = {.source =
                       packets[range.source_binding].data + range.source_offset,
                   .target_buffer = targets[range.target_binding],
                   .target_offset = range.target_offset,
                   .region = &operations_regions[operation_count]},
    };
    ++operation_count;
    if (operation_count == IREE_ARRAYSIZE(operations)) {
      status = loom_runtime_execution_transfer(execution, operation_count,
                                               operations, &completion);
      operation_count = 0;
    }
  }
  if (iree_status_is_ok(status) && operation_count) {
    status = loom_runtime_execution_transfer(execution, operation_count,
                                             operations, &completion);
  }
  return status;
}
