# SPDX-License-Identifier: GPL-2.0-only
"""T8152: /chosen apple,dcp-rtkit-running tells the native display driver in every start of a Mac
without a panel whether to take the main DCP's RTKit session over (1) or to start one (0)."""

from fdt_harness import definition
from t8152_dcp_harness import KBOOT, run_handoff

FUNCTIONS = [
    definition(KBOOT, "static int dt_set_status_okay_iommu("),
    definition(KBOOT, "static int dt_set_t8152_dcp_handoff_one("),
    definition(KBOOT, "static int dt_set_t8152_dcp_handoff("),
    definition(KBOOT, "static int dt_reserve_t8152_dcp_segments("),
    definition(KBOOT, "static int dt_t8152_dcp_node("),
    definition(KBOOT, "static int dt_set_dcpext_t8152_one("),
    definition(KBOOT, "static void dt_set_dcpext_t8152("),
    definition(KBOOT, "static int dt_set_dcp_state_t8152("),
]


def run_case(tmp_path, name, main):
    run_handoff(tmp_path, name, FUNCTIONS, r'''
/* In dt_prepare_t8152()'s order. */
#define HANDOFF() ({ \
    int ret_ = dt_set_t8152_dcp_handoff(); \
    dt_set_dcpext_t8152(); \
    ret_ | dt_set_dcp_state_t8152(); \
})
#define RUNNING() value("/chosen", "apple,dcp-rtkit-running")
''' + main)


def test_a_dcp_nobody_started_is_to_be_started(tmp_path):
    run_case(tmp_path, "cold", r'''
    /* A stage 2 without displays, and an iBoot that lit none. */
    machine();
    native_tree(DCP);
    assert(!HANDOFF());
    assert(okay(dcp_path[DCP]) && okay(DISPLAY));
    assert(RUNNING() == 0);

    /* The same with a picture of iBoot's own: its firmware waits for a session, too. */
    machine();
    maps_picture(DCP, 0x20000000, VRAM, VRAM_SIZE);
    native_tree(DCP);
    assert(!HANDOFF());
    assert(RUNNING() == 0);
''')


def test_a_macbooks_tree_gets_no_state(tmp_path):
    """The J804's. The native driver asks for no state of its panel's DCP. apple_dcpib, which has
    the external ones, would take a 0 for theirs and wake one that runs."""
    run_case(tmp_path, "macbook", r'''
    /* As iBoot leaves it: each external DCP is to be woken, and its own node says so. */
    machine();
    panel = true;
    native_tree(-1);
    assert(!HANDOFF());
    assert(okay(dcp_path[DCP]) && RUNNING() == -1);
    for (int n = DCPEXT0; n < NDCP; n++)
        assert(prop(dcp_path[n], "apple,rtkit-wake", NULL));

    /* One that runs already has no such mark, so a 0 in /chosen would count. */
    state_here[DCPEXT0] = 1;
    native_tree(-1);
    assert(!HANDOFF());
    assert(okay(dcp_path[DCP]) && RUNNING() == -1);
    assert(!prop(dcp_path[DCPEXT0], "apple,rtkit-wake", NULL));
''')


def test_a_session_an_aura_stage_left_running_is_said_to_run(tmp_path):
    run_case(tmp_path, "running", r'''
    /* This stage lit a display on it. */
    machine();
    state_here[DCP] = 1;
    maps_heap(DCP);
    maps_picture(DCP, 0x20000000, VRAM, VRAM_SIZE);
    native_tree(DCP);
    assert(!HANDOFF());
    assert(RUNNING() == 1);

    /* An earlier stage did, and this one only adopted the picture: its RTKit buffers show it. */
    state_here[DCP] = -1;
    native_tree(DCP);
    assert(!HANDOFF());
    assert(RUNNING() == 1);

    /* What a tree claims does not count. */
    machine();
    native_tree(DCP);
    assert(!fdt_setprop_u32(dt, fdt_path_offset(dt, "/chosen"), "apple,dcp-rtkit-running", 1));
    assert(!HANDOFF());
    assert(RUNNING() == 0);
''')


def test_a_dcp_this_stage_quiesced_is_to_be_started(tmp_path):
    run_case(tmp_path, "quiesced", r'''
    machine();
    state_here[DCP] = 0;
    /* Its own word counts more than a buffer that could not be unmapped. */
    maps_heap(DCP);
    native_tree(DCP);
    assert(!HANDOFF());
    assert(RUNNING() == 0);
''')


def test_the_iboot_interface_still_gets_a_state_only_for_a_dcp_aura_started(tmp_path):
    """apple_dcpib wakes a DCP without a state, but leaves the outputs of a quiesced one alone."""
    run_case(tmp_path, "iboot", r'''
    for (int state = -1; state <= 1; state++) {
        machine();
        state_here[DCP] = state;
        native_tree(DCP);
        for (int n = 0; n < NDCP; n++)
            iboot_node(n);
        assert(!HANDOFF());
        assert(!okay(dcp_path[DCP]));
        assert(RUNNING() == state);
    }
''')


def test_a_refused_handoff_publishes_nothing(tmp_path):
    run_case(tmp_path, "refused", r'''
    /* The firmware maps a page that is neither its own, nor a picture's, nor a loader's. */
    machine();
    stream_maps(DCP, FIRMWARE, 0x30000000, DRAM + 0x500000000ULL, SZ_16K);
    native_tree(DCP);
    static unsigned char before[sizeof(tree)];
    memcpy(before, tree, sizeof(tree));
    assert(HANDOFF() == -1);
    assert(!memcmp(before, tree, sizeof(tree)));
''')
