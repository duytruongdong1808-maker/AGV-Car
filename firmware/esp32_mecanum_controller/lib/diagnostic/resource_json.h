#pragma once

#include "resource_metrics.h"

namespace resource_metrics {

template <typename Writer>
void append_memory_json(Writer& out, const MemoryPoolUsage& memory) {
    if (!memory.available) { out.append("null"); return; }
    out.append("{\"static_bytes\":%lu,\"heap_total_bytes\":%lu,\"heap_free_bytes\":%lu,"
               "\"min_free_bytes\":%lu,\"largest_free_block_bytes\":%lu,"
               "\"used_bytes\":%lu,\"capacity_bytes\":%lu,\"used_pct\":%u}",
               static_cast<unsigned long>(memory.static_bytes),
               static_cast<unsigned long>(memory.heap_total_bytes),
               static_cast<unsigned long>(memory.heap_free_bytes),
               static_cast<unsigned long>(memory.min_free_bytes),
               static_cast<unsigned long>(memory.largest_free_block_bytes),
               static_cast<unsigned long>(memory.used_bytes),
               static_cast<unsigned long>(memory.capacity_bytes),
               static_cast<unsigned>(memory.used_percent));
}

// Preserve the existing HTTP cpu/memory schema and share it with USB status.
// Unknown measurements are null, distinct from a measured zero margin/gap.
template <typename Writer>
void append_resource_json(Writer& out, const ResourceTelemetry& resources) {
    out.append("{\"cpu\":{\"window_ms\":%lu", static_cast<unsigned long>(resources.cpu_window_ms));
    for (unsigned core = 0; core < 2; ++core) {
        out.append(",\"core%u_pct\":", core);
        if (resources.cpu[core].valid)
            out.append("%u", static_cast<unsigned>(resources.cpu[core].busy_percent));
        else out.append("null");
    }
    out.append("},\"memory\":{\"internal\":");
    append_memory_json(out, resources.internal_memory);
    out.append(",\"psram\":");
    append_memory_json(out, resources.psram_memory);
    out.append("},\"runtime\":{\"stack_min_free_bytes\":{");
    for (unsigned index = 0; index < 3; ++index) {
        out.append("%s\"%s\":", index ? "," : "", kTaskNames[index]);
        if (resources.task_stacks[index].available)
            out.append("%lu", static_cast<unsigned long>(resources.task_stacks[index].minimum_free_bytes));
        else out.append("null");
    }
    out.append("},\"service_max_gap_us\":{\"usb\":");
    if (resources.usb_service_gap.available)
        out.append("%lu", static_cast<unsigned long>(resources.usb_service_gap.maximum_us));
    else out.append("null");
    out.append(",\"wifi_http\":");
    if (resources.wifi_service_gap.available)
        out.append("%lu", static_cast<unsigned long>(resources.wifi_service_gap.maximum_us));
    else out.append("null");
    out.append("},\"output_queue_full_drops\":%lu,\"output_oversized_line_drops\":%lu}}",
               static_cast<unsigned long>(resources.output_queue_full_drops),
               static_cast<unsigned long>(resources.output_oversized_line_drops));
}

}  // namespace resource_metrics
