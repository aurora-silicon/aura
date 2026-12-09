#include "types.h"
struct hv_pt_hw_info {
    u64 pa;
    u64 span_size;
    u32 memattr;
    bool writable;
    bool is_hw;
    bool is_mapped;
};
bool hv_pt_lookup_hw(u64 ipa, struct hv_pt_hw_info *out);
bool hv_pt_is_ram(u64 ipa);
