/* SPDX-License-Identifier: MIT */
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <assert.h>
#include "payload_profile.h"
#include "t8122_25g83.h"

static void check_mtp(const char *board, const char *helper, bool paired)
{
    char base[2048], marked[2048];
    assert(!fdt_create_empty_tree(base, sizeof(base)));
    assert(!fdt_setprop_string(base, 0, "compatible", board));
    int mtp = fdt_add_subnode(base, 0, "mtp");
    assert(mtp >= 0 && !fdt_setprop_string(base, mtp, "compatible", helper));
    assert(!fdt_appendprop_string(base, mtp, "compatible", "apple,mtp"));
    assert(!fdt_open_into(base, marked, sizeof(marked)));
    mtp = fdt_subnode_offset(marked, 0, "mtp");
    assert(mtp >= 0 && !fdt_setprop_empty(marked, mtp, "apple,rtkit-keep-running"));

    for (int os27 = 0; os27 <= 1; os27++) {
        assert(payload_profile_rank_fw(base, false, os27) == 1);
        int expected = paired ? (os27 ? 2 : 0) : 1;
        assert(payload_profile_rank_fw(marked, false, os27) == expected);
        if (!paired)
            continue;

        for (int order = 0; order < 2; order++) {
            const void *trees[] = {order ? marked : base, order ? base : marked};
            const void *selected = NULL;
            int rank = 0;
            for (int i = 0; i < 2; i++) {
                int candidate = payload_profile_rank_fw(trees[i], false, os27);
                if (candidate && candidate >= rank) {
                    rank = candidate;
                    selected = trees[i];
                }
            }
            assert(selected == (os27 ? marked : base));
        }
    }
}

int main(void)
{
    char legacy[2048], profile[4096];
    assert(!fdt_create_empty_tree(legacy, sizeof(legacy)));
    assert(!fdt_setprop_string(legacy, 0, "compatible", "apple,j613"));
    assert(!fdt_open_into(legacy, profile, sizeof(profile)));
    int dcp = fdt_add_subnode(profile, 0, "dcp");
    assert(dcp >= 0);
    assert(!fdt_setprop_u32(profile, dcp, "apple,j613-25g83-profile", 1));
    fdt32_t fw[] = {cpu_to_fdt32(26), cpu_to_fdt32(6), cpu_to_fdt32(2)};
    assert(!fdt_setprop(profile, dcp, "apple,firmware-compat", fw, sizeof(fw)));
    int aliases = fdt_add_subnode(profile, 0, "aliases");
    assert(aliases >= 0 && !fdt_setprop_string(profile, aliases, "dcp", "/dcp"));
    assert(payload_profile_rank(legacy, false) == 1);
    assert(payload_profile_rank(profile, false) == 0);
    assert(payload_profile_rank(legacy, true) == 1);
    assert(payload_profile_rank(profile, true) == 2);
    /* Packed payloads put the next DTB immediately after the previous one.
     * Exercise the read-only scan and the copy into the aligned working DT. */
    _Alignas(8) char archive[sizeof(profile) + 7], work[sizeof(profile)];
    for (int offset = 0; offset < 8; offset++) {
        const void *tree = memcpy(archive + offset, profile, sizeof(profile));
        assert(!fdt_check_header(tree));
        assert(payload_profile_rank_fw(tree, true, false) == 2);
        assert(payload_profile_rank_fw(tree, false, true) == 0);
        assert(!fdt_open_into(tree, work, sizeof(work)));
        assert(payload_profile_rank(work, true) == 2);
    }
    /* Exact profile wins both archive orders, while legacy remains fallback. */
    for (int order = 0; order < 2; order++) {
        const void *trees[] = {order ? profile : legacy, order ? legacy : profile};
        int rank = 0; const void *selected = NULL;
        for (int i = 0; i < 2; i++) {
            int candidate = payload_profile_rank(trees[i], true);
            if (candidate && candidate >= rank) rank = candidate, selected = trees[i];
        }
        assert(selected == profile);
    }
    dcp = fdt_path_offset(profile, "dcp");
    assert(!fdt_delprop(profile, dcp, "apple,firmware-compat"));
    assert(payload_profile_rank(profile, true) == 0);
    assert(!fdt_setprop(profile, dcp, "apple,firmware-compat", fw, sizeof(fw)));
    assert(!fdt_setprop_u32(profile, dcp, "apple,j613-25g83-profile", 2));
    assert(payload_profile_rank(profile, true) == 0);
    assert(!fdt_setprop_u32(profile, dcp, "apple,j613-25g83-profile", 1));
    /* The J615 25G83 tree (experimental) ranks like the J613's; other boards do not. */
    assert(!fdt_setprop_string(profile, 0, "compatible", "apple,j615"));
    assert(payload_profile_rank(profile, true) == 2);
    assert(payload_profile_rank(profile, false) == 0);
    assert(!fdt_setprop_string(profile, 0, "compatible", "apple,j504"));
    assert(payload_profile_rank(profile, true) == 0);
    /* Handoffs: a J613, or a J615 only with chosen.aurora,j615-25g83-experimental=1. */
    assert(!fdt_setprop_string(profile, 0, "compatible", "apple,j613"));
    assert(t8122_25g83_board(profile));
    static const char ambiguous[] = "apple,j613\0apple,j615\0";
    assert(!fdt_setprop(profile, 0, "compatible", ambiguous, sizeof(ambiguous)));
    assert(!t8122_25g83_board(profile));
    assert(payload_profile_rank(profile, true) == 0);
    assert(!fdt_setprop_string(profile, 0, "compatible", "apple,j615"));
    assert(!t8122_25g83_board(profile));
    int chosen = fdt_add_subnode(profile, 0, "chosen");
    assert(chosen >= 0);
    assert(!t8122_25g83_board(profile));
    assert(!fdt_setprop_string(profile, chosen, T8122_25G83_J615_OPT_IN, "0"));
    assert(!t8122_25g83_board(profile));
    assert(!fdt_setprop_string(profile, chosen, T8122_25G83_J615_OPT_IN, "11"));
    assert(!t8122_25g83_board(profile));
    static const char invalid[][4] = {{'1'}, {'1',0,0}, {0,0,0,1}, {'1','1',0}, {'0',0}};
    static const int invalid_lengths[] = {1,3,4,3,2};
    for (unsigned i = 0; i < sizeof(invalid_lengths)/sizeof(*invalid_lengths); i++) {
        assert(!fdt_setprop(profile, chosen, T8122_25G83_J615_OPT_IN, invalid[i], invalid_lengths[i]));
        assert(!t8122_25g83_board(profile));
    }
    assert(!fdt_setprop_string(profile, chosen, T8122_25G83_J615_OPT_IN, "1"));
    assert(t8122_25g83_board(profile));
    assert(!fdt_setprop(profile, 0, "compatible", ambiguous, sizeof(ambiguous)));
    assert(!t8122_25g83_board(profile));
    assert(payload_profile_rank(profile, true) == 0);
    assert(!fdt_setprop_string(profile, 0, "compatible", "apple,j504"));
    assert(!t8122_25g83_board(profile));

    /* Both archive orders on each helper with paired firmware profiles. */
    check_mtp("apple,j413", "apple,t8112-mtp", true);
    check_mtp("apple,j415", "apple,t8112-mtp", true);
    check_mtp("apple,j493", "apple,t8112-mtp", true);
    check_mtp("apple,j414s", "apple,t6020-mtp", true);
    check_mtp("apple,j416s", "apple,t6020-mtp", true);
    check_mtp("apple,j414c", "apple,t6020-mtp", true);
    check_mtp("apple,j416c", "apple,t6020-mtp", true);
    /* The marker on a single-profile helper does not select a firmware. */
    check_mtp("apple,j613", "apple,t8122-mtp", false);
    check_mtp("apple,j514s", "apple,t6030-mtp", false);

    /* Malformed root compatible: no compare may read past the property, terminator included. */
    const char unterminated[] = "apple,j516c"; /* the NUL just past listlen must not count */
    assert(!fdt_stringlist_contains(unterminated, sizeof(unterminated) - 1, "apple,j516c"));
    assert(fdt_stringlist_contains(unterminated, sizeof(unterminated), "apple,j516c"));
    assert(!fdt_stringlist_contains(unterminated, 0, ""));
    char bad[2048];
    assert(!fdt_create_empty_tree(bad, sizeof(bad)));
    assert(fdt_node_check_compatible(bad, 0, "apple,j516c") == -FDT_ERR_NOTFOUND); /* missing */
    assert(!fdt_setprop(bad, 0, "compatible", "", 0));
    assert(fdt_node_check_compatible(bad, 0, "apple,j516c") == 1); /* empty */
    assert(!fdt_setprop(bad, 0, "compatible", unterminated, sizeof(unterminated) - 1));
    int blen;
    char *bp = fdt_getprop_w(bad, 0, "compatible", &blen);
    assert(bp && blen == 11);
    bp[blen] = '\0'; /* tag padding past the property, as a NUL that the old loop accepted */
    assert(fdt_node_check_compatible(bad, 0, "apple,j516c") == 1);
    /* A terminated first entry still matches; an unterminated last one never does. */
    assert(!fdt_setprop(bad, 0, "compatible", "apple,j516c\0apple,t603", 22));
    bp = fdt_getprop_w(bad, 0, "compatible", &blen);
    assert(bp && blen == 22);
    bp[blen] = '\0';
    assert(fdt_node_check_compatible(bad, 0, "apple,j516c") == 0);
    assert(fdt_node_check_compatible(bad, 0, "apple,t603") == 1);
    return 0;
}
