#include "ivp_test.h"
#include <ivp/containers/ivp_minlist.h>
#include "data/minlist_reference_model.h"
#include <ivp/containers/ivp_vhash.h>
#include <ivp/containers/ivp_hashmap.h>
#include <ivp/utility/ivp_hash.h>
#include <ivp/base/ivp_allocator.h>
#include <ivp/base/ivp_assert.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* Vhash comparison function for pointer equality */
static bool ptr_compare(const void *a, const void *b) {
    return a == b;
}

/* Test data */
static int dummy_a = 1;
static int dummy_b = 2;
static int dummy_c = 3;
static int dummy_d = 4;
static int dummy_e = 5;

/* ========== Minlist Tests ========== */

IVP_TEST(minlist_init_destroy) {
    ivp_minlist_t ml;
    ivp_minlist_init(&ml, ivp_default_allocator(), 16);

    IVP_ASSERT_FALSE(ivp_minlist_has_elements(&ml));
    IVP_ASSERT_EQ(ivp_minlist_count(&ml), 0);

    ivp_minlist_destroy(&ml);
}

IVP_TEST(minlist_add_single) {
    ivp_minlist_t ml;
    ivp_minlist_init(&ml, ivp_default_allocator(), 16);

    ivp_minlist_add(&ml, &dummy_a, 5.0f);

    IVP_ASSERT_TRUE(ivp_minlist_has_elements(&ml));
    IVP_ASSERT_EQ(ivp_minlist_count(&ml), 1);
    IVP_ASSERT_NEAR(ivp_minlist_find_min_value(&ml), 5.0f, 0.001f);

    ivp_minlist_destroy(&ml);
}

IVP_TEST(minlist_add_sorted_order) {
    ivp_minlist_t ml;
    ivp_minlist_init(&ml, ivp_default_allocator(), 16);

    ivp_minlist_add(&ml, &dummy_a, 5.0f);
    ivp_minlist_add(&ml, &dummy_b, 1.0f);
    ivp_minlist_add(&ml, &dummy_c, 3.0f);

    IVP_ASSERT_EQ(ivp_minlist_count(&ml), 3);
    IVP_ASSERT_NEAR(ivp_minlist_find_min_value(&ml), 1.0f, 0.001f);

    ivp_minlist_destroy(&ml);
}

IVP_TEST(minlist_remove) {
    ivp_minlist_t ml;
    ivp_minlist_init(&ml, ivp_default_allocator(), 16);

    ivp_minlist_add(&ml, &dummy_a, 5.0f);
    ivp_minlist_add(&ml, &dummy_b, 1.0f);
    ivp_minlist_index_t idx_c = ivp_minlist_add(&ml, &dummy_c, 3.0f);

    /* Remove middle element (3.0) */
    ivp_minlist_remove(&ml, idx_c);

    IVP_ASSERT_EQ(ivp_minlist_count(&ml), 2);
    IVP_ASSERT_NEAR(ivp_minlist_find_min_value(&ml), 1.0f, 0.001f);

    ivp_minlist_destroy(&ml);
}

IVP_TEST(minlist_remove_min) {
    ivp_minlist_t ml;
    ivp_minlist_init(&ml, ivp_default_allocator(), 16);

    ivp_minlist_add(&ml, &dummy_a, 5.0f);
    ivp_minlist_index_t idx_min = ivp_minlist_add(&ml, &dummy_b, 1.0f);
    ivp_minlist_add(&ml, &dummy_c, 3.0f);

    /* Remove minimum element (1.0) */
    ivp_minlist_remove(&ml, idx_min);

    IVP_ASSERT_EQ(ivp_minlist_count(&ml), 2);
    IVP_ASSERT_NEAR(ivp_minlist_find_min_value(&ml), 3.0f, 0.001f);

    ivp_minlist_destroy(&ml);
}

IVP_TEST(minlist_find_min_elem) {
    ivp_minlist_t ml;
    ivp_minlist_init(&ml, ivp_default_allocator(), 16);

    ivp_minlist_add(&ml, &dummy_a, 5.0f);
    ivp_minlist_add(&ml, &dummy_b, 1.0f);
    ivp_minlist_add(&ml, &dummy_c, 3.0f);

    void *min_elem = ivp_minlist_find_min_elem(&ml);
    IVP_ASSERT_NOT_NULL(min_elem);
    IVP_ASSERT_TRUE(min_elem == &dummy_b);

    ivp_minlist_destroy(&ml);
}

IVP_TEST(minlist_enumerator) {
    ivp_minlist_t ml;
    ivp_minlist_init(&ml, ivp_default_allocator(), 16);

    /* Add 5 elements in unsorted order */
    ivp_minlist_add(&ml, &dummy_a, 5.0f);
    ivp_minlist_add(&ml, &dummy_b, 1.0f);
    ivp_minlist_add(&ml, &dummy_c, 4.0f);
    ivp_minlist_add(&ml, &dummy_d, 2.0f);
    ivp_minlist_add(&ml, &dummy_e, 3.0f);

    /* Enumerate all elements - should be in ascending order */
    ivp_minlist_enumerator_t en;
    ivp_minlist_enum_init(&en, &ml);

    void *elem1 = ivp_minlist_enum_next(&en);
    IVP_ASSERT_TRUE(elem1 == &dummy_b); /* 1.0 */

    void *elem2 = ivp_minlist_enum_next(&en);
    IVP_ASSERT_TRUE(elem2 == &dummy_d); /* 2.0 */

    void *elem3 = ivp_minlist_enum_next(&en);
    IVP_ASSERT_TRUE(elem3 == &dummy_e); /* 3.0 */

    void *elem4 = ivp_minlist_enum_next(&en);
    IVP_ASSERT_TRUE(elem4 == &dummy_c); /* 4.0 */

    void *elem5 = ivp_minlist_enum_next(&en);
    IVP_ASSERT_TRUE(elem5 == &dummy_a); /* 5.0 */

    void *elem_null = ivp_minlist_enum_next(&en);
    IVP_ASSERT_NULL(elem_null);

    ivp_minlist_destroy(&ml);
}

IVP_TEST(minlist_enum_next_lt) {
    ivp_minlist_t ml;
    ivp_minlist_init(&ml, ivp_default_allocator(), 16);

    /* Add 5 elements */
    ivp_minlist_add(&ml, &dummy_a, 5.0f);
    ivp_minlist_add(&ml, &dummy_b, 1.0f);
    ivp_minlist_add(&ml, &dummy_c, 4.0f);
    ivp_minlist_add(&ml, &dummy_d, 2.0f);
    ivp_minlist_add(&ml, &dummy_e, 3.0f);

    /* Enumerate elements with max_limit=3.5 */
    ivp_minlist_enumerator_t en;
    ivp_minlist_enum_init(&en, &ml);

    void *elem1 = ivp_minlist_enum_next_lt(&en, 3.5f);
    IVP_ASSERT_TRUE(elem1 == &dummy_b); /* 1.0 < 3.5 */

    void *elem2 = ivp_minlist_enum_next_lt(&en, 3.5f);
    IVP_ASSERT_TRUE(elem2 == &dummy_d); /* 2.0 < 3.5 */

    void *elem3 = ivp_minlist_enum_next_lt(&en, 3.5f);
    IVP_ASSERT_TRUE(elem3 == &dummy_e); /* 3.0 < 3.5 */

    void *elem_null = ivp_minlist_enum_next_lt(&en, 3.5f);
    IVP_ASSERT_NULL(elem_null); /* 4.0 >= 3.5, stops */

    ivp_minlist_destroy(&ml);
}

IVP_TEST(minlist_grow_many) {
    ivp_minlist_t ml;
    ivp_minlist_init(&ml, ivp_default_allocator(), 4);

    int values[40];
    for (int i = 0; i < 40; i++) {
        values[i] = i;
        ivp_minlist_index_t idx = ivp_minlist_add(&ml, &values[i], (float)(40 - i));
        IVP_ASSERT_TRUE(idx != IVP_MINLIST_UNUSED);
    }

    IVP_ASSERT_EQ(ivp_minlist_count(&ml), 40);
    IVP_ASSERT_NEAR(ivp_minlist_find_min_value(&ml), 1.0f, 0.001f);

    ivp_minlist_enumerator_t en;
    ivp_minlist_enum_init(&en, &ml);
    for (int i = 39; i >= 0; i--) {
        void *elem = ivp_minlist_enum_next(&en);
        IVP_ASSERT_TRUE(elem == &values[i]);
    }
    IVP_ASSERT_NULL(ivp_minlist_enum_next(&en));

    ivp_minlist_destroy(&ml);
}

IVP_TEST(minlist_supports_32bit_indices) {
    enum { COUNT = 100001 };
    ivp_minlist_t ml;
    ivp_minlist_init(&ml, ivp_default_allocator(), 4);

    ivp_minlist_index_t high = IVP_MINLIST_UNUSED;
    for (uint32_t i = 0; i < COUNT; i++) {
        ivp_minlist_index_t index = ivp_minlist_add(
            &ml, (void *)(uintptr_t)(i + 1u), (float)(COUNT - i));
        IVP_ASSERT_TRUE(index != IVP_MINLIST_UNUSED);
        if (index > UINT16_MAX) high = index;
    }
    IVP_ASSERT_TRUE(high > UINT16_MAX);
    IVP_ASSERT_EQ(ivp_minlist_count(&ml), (uint32_t)COUNT);

    for (uint32_t i = 0; i < COUNT; i++) ivp_minlist_remove(&ml, i);
    IVP_ASSERT_FALSE(ivp_minlist_has_elements(&ml));
    ivp_minlist_destroy(&ml);
}

IVP_TEST(minlist_equal_zero_and_index_reuse) {
    ivp_minlist_t ml;
    ivp_minlist_init(&ml, ivp_default_allocator(), 4);
    ivp_minlist_index_t ia = ivp_minlist_add(&ml, &dummy_a, -0.0f);
    ivp_minlist_index_t ib = ivp_minlist_add(&ml, &dummy_b, 0.0f);
    ivp_minlist_index_t ic = ivp_minlist_add(&ml, &dummy_c, -0.0f);
    ivp_minlist_enumerator_t en;
    ivp_minlist_enum_init(&en, &ml);
    IVP_ASSERT_TRUE(ivp_minlist_enum_next(&en) == &dummy_c);
    IVP_ASSERT_TRUE(ivp_minlist_enum_next(&en) == &dummy_b);
    IVP_ASSERT_TRUE(ivp_minlist_enum_next(&en) == &dummy_a);
    IVP_ASSERT_TRUE(signbit(ivp_minlist_find_min_value(&ml)) != 0);

    ivp_minlist_remove(&ml, ib);
    ivp_minlist_index_t reused = ivp_minlist_add(&ml, &dummy_d, 1.0f);
    IVP_ASSERT_EQ(reused, ib);
    ivp_minlist_remove(&ml, ia);
    ivp_minlist_remove(&ml, ic);
    ivp_minlist_remove(&ml, reused);
    ivp_minlist_destroy(&ml);
}

IVP_TEST(minlist_nonfinite_values_use_reference_fallback) {
    ivp_minlist_t ml;
    ivp_minlist_init(&ml, ivp_default_allocator(), 4);
    ivp_minlist_index_t finite_a = ivp_minlist_add(&ml, &dummy_a, 1.0f);
    ivp_minlist_index_t nan_value = ivp_minlist_add(&ml, &dummy_b, NAN);
    ivp_minlist_index_t finite_b = ivp_minlist_add(&ml, &dummy_c, 2.0f);
    ivp_minlist_index_t pos_inf = ivp_minlist_add(&ml, &dummy_d, INFINITY);
    ivp_minlist_index_t neg_inf = ivp_minlist_add(&ml, &dummy_e, -INFINITY);
    IVP_ASSERT_EQ(ml.tree_root, IVP_MINLIST_LONG_UNUSED);
    ivp_minlist_enumerator_t en;
    ivp_minlist_enum_init(&en, &ml);
    IVP_ASSERT_TRUE(ivp_minlist_enum_next(&en) == &dummy_e);
    IVP_ASSERT_TRUE(ivp_minlist_enum_next(&en) == &dummy_a);
    IVP_ASSERT_TRUE(ivp_minlist_enum_next(&en) == &dummy_c);
    IVP_ASSERT_TRUE(ivp_minlist_enum_next(&en) == &dummy_d);
    IVP_ASSERT_TRUE(ivp_minlist_enum_next(&en) == &dummy_b);
    IVP_ASSERT_NULL(ivp_minlist_enum_next(&en));
    ivp_minlist_remove(&ml, nan_value);
    ivp_minlist_remove(&ml, pos_inf);
    ivp_minlist_remove(&ml, neg_inf);
    ivp_minlist_index_t later = ivp_minlist_add(&ml, &dummy_e, 3.0f);
    IVP_ASSERT_EQ(ml.tree_root, IVP_MINLIST_LONG_UNUSED);
    ivp_minlist_remove(&ml, later);
    ivp_minlist_remove(&ml, finite_b);
    ivp_minlist_remove(&ml, finite_a);
    ivp_minlist_destroy(&ml);
}

IVP_TEST(minlist_index_activates_for_finite_values) {
    ivp_minlist_t ml;
    ivp_minlist_init(&ml, ivp_default_allocator(), 4);
    for (int i = 0; i < 2048; ++i)
        ivp_minlist_add(&ml, (void *)(uintptr_t)(i + 1), (float)(i % 71));
    IVP_ASSERT_EQ(ml.nonfinite_count, 0);
    IVP_ASSERT_TRUE(ml.tree_active);
    ivp_minlist_destroy(&ml);

    ivp_minlist_init(&ml, ivp_default_allocator(), 4);
    ivp_minlist_index_t nan_index = ivp_minlist_add(&ml, &dummy_a, NAN);
    for (int i = 0; i < 2048; ++i)
        ivp_minlist_add(&ml, (void *)(uintptr_t)(i + 1), (float)i);
    IVP_ASSERT_EQ(ml.nonfinite_count, 1);
    IVP_ASSERT_FALSE(ml.tree_active);
    ivp_minlist_remove(&ml, nan_index);
    IVP_ASSERT_EQ(ml.nonfinite_count, 0);
    IVP_ASSERT_TRUE(ml.tree_active);
    ivp_minlist_destroy(&ml);
}

IVP_TEST(minlist_indexed_repopulation_preserves_reference_order) {
    ivp_minlist_t ml;
    ivp_minlist_init(&ml, ivp_default_allocator(), 4);
    for (int i = 0; i < 2048; ++i)
        ivp_minlist_add(&ml, &dummy_a, (float)i);
    while (ivp_minlist_has_elements(&ml))
        ivp_minlist_remove(&ml, ml.first_element);
    IVP_ASSERT_TRUE(ml.tree_active);
    IVP_ASSERT_EQ(ml.tree_root, IVP_MINLIST_TREE_UNUSED);

    /* Refill an empty index. Equal keys precede older entries even when
     * their insertion parent is not the first entry with that key. */
    float keys[] = {4, 2, 6, 1, 3, 5, 7, 4, 2, 6};
    const int order[] = {3, 8, 1, 4, 7, 0, 5, 9, 2, 6};
    enum { count = sizeof(keys) / sizeof(keys[0]) };
    ivp_minlist_index_t ids[count];
    for (int i = 0; i < count; ++i)
        ids[i] = ivp_minlist_add(&ml, &keys[i], keys[i]);
    for (int i = 0; i < count; ++i) {
        const ivp_minlist_elem_t *e = &ml.elems[ids[order[i]]];
        IVP_ASSERT_EQ(e->prev, i ? ids[order[i - 1]] : IVP_MINLIST_UNUSED);
        IVP_ASSERT_EQ(e->next, i + 1 < count ? ids[order[i + 1]] : IVP_MINLIST_UNUSED);
    }
    for (int i = 0; i < count; ++i) {
        IVP_ASSERT_EQ(ml.first_element, ids[order[i]]);
        ivp_minlist_remove(&ml, ml.first_element);
    }
    IVP_ASSERT_FALSE(ivp_minlist_has_elements(&ml));

    /* A NaN can separate tree neighbors in the list even after removal.
     * Reference insertion prefers the successor over the predecessor. */
    ivp_minlist_index_t one = ivp_minlist_add(&ml, &dummy_a, 1.0f);
    ivp_minlist_index_t three = ivp_minlist_add(&ml, &dummy_b, 3.0f);
    ivp_minlist_add(&ml, &dummy_c, 5.0f);
    ivp_minlist_index_t barrier = ivp_minlist_add(&ml, &dummy_d, NAN);
    ivp_minlist_index_t four = ivp_minlist_add(&ml, &dummy_e, 4.0f);
    ivp_minlist_remove(&ml, barrier);
    ivp_minlist_index_t two = ivp_minlist_add(&ml, &dummy_d, 2.0f);
    IVP_ASSERT_EQ(ml.elems[one].next, four);
    IVP_ASSERT_EQ(ml.elems[four].next, two);
    IVP_ASSERT_EQ(ml.elems[two].next, three);
    ivp_minlist_destroy(&ml);
}

IVP_TEST(minlist_indexed_zero_and_nonfinite_keys) {
    ivp_minlist_t ml;
    ivp_minlist_init(&ml, ivp_default_allocator(), 4);
    for (int i = 0; i < 2048; ++i)
        ivp_minlist_add(&ml, (void *)(uintptr_t)(i + 1), (float)(i + 1));
    IVP_ASSERT_TRUE(ml.tree_active);
    ivp_minlist_index_t a = ivp_minlist_add(&ml, &dummy_a, -0.0f);
    ivp_minlist_index_t b = ivp_minlist_add(&ml, &dummy_b, 0.0f);
    ivp_minlist_index_t c = ivp_minlist_add(&ml, &dummy_c, -0.0f);
    ivp_minlist_enumerator_t en;
    ivp_minlist_enum_init(&en, &ml);
    IVP_ASSERT_TRUE(ivp_minlist_enum_next(&en) == &dummy_c);
    IVP_ASSERT_TRUE(ivp_minlist_enum_next(&en) == &dummy_b);
    IVP_ASSERT_TRUE(ivp_minlist_enum_next(&en) == &dummy_a);
    IVP_ASSERT_TRUE(signbit(ivp_minlist_find_min_value(&ml)) != 0);
    ivp_minlist_remove(&ml, b);
    ivp_minlist_index_t reused = ivp_minlist_add(&ml, &dummy_d, 0.0f);
    IVP_ASSERT_EQ(reused, b);
    ivp_minlist_index_t nan_index = ivp_minlist_add(&ml, &dummy_e, NAN);
    IVP_ASSERT_EQ(ml.nonfinite_count, 1);
    ivp_minlist_index_t negative = ivp_minlist_add(&ml, &dummy_b, -1.0f);
    IVP_ASSERT_TRUE(ivp_minlist_find_min_elem(&ml) == &dummy_b);
    ivp_minlist_remove(&ml, nan_index);
    ivp_minlist_remove(&ml, negative);
    IVP_ASSERT_EQ(ml.nonfinite_count, 0);
    ivp_minlist_enum_init(&en, &ml);
    IVP_ASSERT_TRUE(ivp_minlist_enum_next(&en) == &dummy_d);
    IVP_ASSERT_TRUE(ivp_minlist_enum_next(&en) == &dummy_c);
    IVP_ASSERT_TRUE(ivp_minlist_enum_next(&en) == &dummy_a);
    ivp_minlist_index_t infinity = ivp_minlist_add(&ml, &dummy_e, INFINITY);
    IVP_ASSERT_EQ(ml.nonfinite_count, 1);
    ivp_minlist_remove(&ml, infinity);
    IVP_ASSERT_EQ(ml.nonfinite_count, 0);
    ivp_minlist_remove(&ml, a);
    ivp_minlist_remove(&ml, c);
    ivp_minlist_remove(&ml, reused);
    ivp_minlist_destroy(&ml);
}

typedef struct minlist_model_entry {
    float value;
    uint32_t sequence;
    ivp_minlist_index_t handle;
    bool active;
} minlist_model_entry_t;

static uint32_t minlist_test_rand(uint32_t *state)
{
    *state = *state * UINT32_C(1664525) + UINT32_C(1013904223);
    return *state;
}

static void minlist_verify_model(ivp_minlist_t *ml, const minlist_model_entry_t *entries,
                                 const uint32_t *order, uint32_t order_count, int *_fail_count)
{
    IVP_ASSERT_EQ(ivp_minlist_count(ml), order_count);
    ivp_minlist_enumerator_t en;
    ivp_minlist_enum_init(&en, ml);
    for (uint32_t i = 0; i < order_count; i++) {
        void *actual = ivp_minlist_enum_next(&en);
        IVP_ASSERT_TRUE(actual == (void *)(uintptr_t)(order[i] + 1u));
        if (i > 0) {
            const minlist_model_entry_t *prev = &entries[order[i - 1u]];
            const minlist_model_entry_t *current = &entries[order[i]];
            IVP_ASSERT_TRUE(prev->value < current->value ||
                            (prev->value == current->value &&
                             prev->sequence > current->sequence));
        }
    }
    IVP_ASSERT_NULL(ivp_minlist_enum_next(&en));
}

IVP_TEST(minlist_skip_history_matches_reference) {
    /* Comparing enumeration alone for finite keys misses a changed auxiliary
     * history. Match both chains, then exercise one nonfinite insertion before
     * teardown (the legacy model does not support arbitrary NaN removal). */
    for (uint32_t seed = 1; seed <= 40; seed++) {
        ivp_minlist_t actual, model;
        ivp_minlist_init(&actual, ivp_default_allocator(), 1024);
        ivp_minlist_init(&model, ivp_default_allocator(), 1024);
        uint32_t state = seed, handles[512], n = 0, id = 0;
        for (uint32_t op = 0; op < 4000; op++) {
            if (n && (n == 512 || (op != 3999 && minlist_test_rand(&state) % 4u == 0))) {
                uint32_t pos = minlist_test_rand(&state) % n;
                ivp_minlist_remove(&actual, handles[pos]);
                minlist_model_remove(&model, handles[pos]);
                handles[pos] = handles[--n];
                if (op != 3999) goto verify_chains;
            }
            if (n < 512) {
                float value = (float)((int)(minlist_test_rand(&state) % 257u) - 128);
                if (op % 7u == 0) value = op % 14u ? -0.0f : 0.0f;
                if (op == 3999) value = seed % 3u == 0 ? NAN : seed % 3u == 1 ? INFINITY : -INFINITY;
                void *element = (void *)(uintptr_t)(++id);
                uint32_t a = ivp_minlist_add(&actual, element, value);
                uint32_t b = minlist_model_add(&model, element, value);
                IVP_ASSERT_EQ(a, b);
                handles[n++] = a;
            }
verify_chains:
            IVP_ASSERT_EQ(actual.first_element, model.first_element);
            IVP_ASSERT_EQ(actual.first_long, model.first_long);
            IVP_ASSERT_TRUE(memcmp(&actual.min_value, &model.min_value, sizeof(float)) == 0);
            uint32_t seen = 0;
            for (uint32_t i = actual.first_element; i != IVP_MINLIST_UNUSED; i = actual.elems[i].next) {
                IVP_ASSERT_TRUE(++seen <= n);
                IVP_ASSERT_EQ(actual.elems[i].next, model.elems[i].next);
                IVP_ASSERT_EQ(actual.elems[i].prev, model.elems[i].prev);
                IVP_ASSERT_EQ(actual.elems[i].tree_left, model.elems[i].tree_left);
                if (actual.elems[i].tree_left != IVP_MINLIST_LONG_UNUSED)
                    IVP_ASSERT_EQ(actual.elems[i].tree_right, model.elems[i].tree_right);
                IVP_ASSERT_TRUE(actual.elems[i].element == model.elems[i].element);
                IVP_ASSERT_TRUE(memcmp(&actual.elems[i].value, &model.elems[i].value, sizeof(float)) == 0);
            }
            IVP_ASSERT_EQ(seen, n);
        }
        ivp_minlist_destroy(&actual);
        ivp_minlist_destroy(&model);
    }
}

IVP_TEST(minlist_local_reinsert_differential) {
    enum { count = 512, operations = 8000 };
    minlist_model_entry_t entries[count] = {0};
    uint32_t order[count];
    uint32_t order_count = 0, random_state = UINT32_C(0xa441c88d);
    ivp_minlist_t ml;
    ivp_minlist_init(&ml, ivp_default_allocator(), 4);
    for (uint32_t id = 0; id < count; id++) {
        float value = (float)(minlist_test_rand(&random_state) % 257u);
        entries[id].value = value;
        entries[id].sequence = id;
        entries[id].handle = ivp_minlist_add(&ml, (void *)(uintptr_t)(id + 1u), value);
        uint32_t pos = 0;
        while (pos < order_count && entries[order[pos]].value < value) pos++;
        memmove(order + pos + 1u, order + pos, (size_t)(order_count - pos) * sizeof(*order));
        order[pos] = id;
        order_count++;
    }
    IVP_ASSERT_FALSE(ml.tree_active);
    /* This is the real hull pattern: remove and immediately reinsert, reusing
     * the handle. Include deleting the cached node and both search directions. */
    for (uint32_t op = 0; op < operations; op++) {
        uint32_t pos = minlist_test_rand(&random_state) % count;
        if (op % 3u == 0 && ml.tree_root < ml.malloced_size) {
            uint32_t recent = (uint32_t)(uintptr_t)ml.elems[ml.tree_root].element - 1u;
            pos = 0;
            while (order[pos] != recent) pos++;
        }
        uint32_t id = order[pos];
        ivp_minlist_index_t old_handle = entries[id].handle;
        ivp_minlist_remove(&ml, old_handle);
        memmove(order + pos, order + pos + 1u, (size_t)(count - pos - 1u) * sizeof(*order));
        float value = entries[id].value + (float)((int)(minlist_test_rand(&random_state) % 17u) - 8);
        if (op % 17u == 0) value = op % 34u ? -0.0f : 0.0f;
        entries[id].value = value;
        entries[id].sequence = count + op;
        entries[id].handle = ivp_minlist_add(&ml, (void *)(uintptr_t)(id + 1u), value);
        IVP_ASSERT_EQ(entries[id].handle, old_handle);
        if (ml.tree_root < ml.malloced_size) {
            uint32_t rank = 0, anchor = ml.first_long;
            while (anchor != IVP_MINLIST_UNUSED) {
                rank++;
                if (anchor == ml.tree_root) break;
                anchor = ml.elems[anchor].tree_left;
            }
            IVP_ASSERT_EQ(anchor, ml.tree_root);
            IVP_ASSERT_EQ(ml.elems[anchor].tree_parent_color, rank);
        }
        pos = 0;
        while (pos < count - 1u && entries[order[pos]].value < value) pos++;
        memmove(order + pos + 1u, order + pos, (size_t)(count - pos - 1u) * sizeof(*order));
        order[pos] = id;
        minlist_verify_model(&ml, entries, order, count, _fail_count);
        if (*_fail_count) break;
        IVP_ASSERT_TRUE(memcmp(&ml.min_value, &entries[order[0]].value, sizeof(float)) == 0);
        if (op % 257u == 0) {
            /* Hull/time-manager rebasing changes the keys externally. A
             * finger must retain a handle, not a stale key or element pointer. */
            for (uint32_t i = 0; i < count; i++) entries[i].value += 1.25f;
            for (uint32_t i = ml.first_element; i != IVP_MINLIST_UNUSED; i = ml.elems[i].next)
                ml.elems[i].value += 1.25f;
            ml.min_value += 1.25f;
        }
    }
    /* Dropping below the threshold must leave no anchor for handle reuse. */
    for (uint32_t i = 0; i < count; i++) {
        ivp_minlist_remove(&ml, entries[order[i]].handle);
        if (ml.counter < 64u) IVP_ASSERT_EQ(ml.tree_root, IVP_MINLIST_TREE_UNUSED);
    }
    ivp_minlist_destroy(&ml);
}

IVP_TEST(minlist_randomized_differential) {
    enum { operations = 12000, max_entries = 7000 };
    minlist_model_entry_t *entries =
        (minlist_model_entry_t *)calloc(max_entries, sizeof(*entries));
    uint32_t *order = (uint32_t *)malloc(max_entries * sizeof(*order));
    IVP_ASSERT_NOT_NULL(entries);
    IVP_ASSERT_NOT_NULL(order);
    if (!entries || !order) {
        free(entries);
        free(order);
        return;
    }

    ivp_minlist_t ml;
    ivp_minlist_init(&ml, ivp_default_allocator(), 4);
    uint32_t random_state = UINT32_C(0x51a7b00b);
    uint32_t entry_count = 0;
    uint32_t order_count = 0;
    for (uint32_t op = 0; op < operations; op++) {
        bool add = order_count < 1400u ||
                   (entry_count < max_entries && (minlist_test_rand(&random_state) & 3u) != 0u);
        if (add) {
            uint32_t id = entry_count++;
            float value = (float)((int)(minlist_test_rand(&random_state) % 257u) - 128);
            entries[id].value = value;
            entries[id].sequence = id;
            entries[id].active = true;
            entries[id].handle = ivp_minlist_add(
                &ml, (void *)(uintptr_t)(id + 1u), value);
            IVP_ASSERT_TRUE(entries[id].handle != IVP_MINLIST_UNUSED);
            uint32_t pos = 0;
            while (pos < order_count && entries[order[pos]].value < value) pos++;
            memmove(&order[pos + 1u], &order[pos],
                    (size_t)(order_count - pos) * sizeof(*order));
            order[pos] = id;
            order_count++;
        } else {
            uint32_t pos = minlist_test_rand(&random_state) % order_count;
            uint32_t id = order[pos];
            ivp_minlist_remove(&ml, entries[id].handle);
            entries[id].active = false;
            memmove(&order[pos], &order[pos + 1u],
                    (size_t)(order_count - pos - 1u) * sizeof(*order));
            order_count--;
        }
        if ((op & 31u) == 0u) {
            minlist_verify_model(&ml, entries, order, order_count, _fail_count);
            if (*_fail_count != 0) return;
        }
    }
    minlist_verify_model(&ml, entries, order, order_count, _fail_count);
    if (*_fail_count != 0) return;
    while (order_count > 0) {
        uint32_t id = order[--order_count];
        ivp_minlist_remove(&ml, entries[id].handle);
    }
    ivp_minlist_destroy(&ml);
    free(order);
    free(entries);
}

/* ========== Vhash Tests ========== */

IVP_TEST(vhash_init_destroy) {
    ivp_vhash_t h;
    ivp_vhash_init(&h, ivp_default_allocator(), 16, ptr_compare);

    IVP_ASSERT_EQ(ivp_vhash_count(&h), 0);
    IVP_ASSERT_EQ(ivp_vhash_capacity(&h), 16);

    ivp_vhash_destroy(&h);
}

IVP_TEST(vhash_add_find) {
    ivp_vhash_t h;
    ivp_vhash_init(&h, ivp_default_allocator(), 16, ptr_compare);

    uint32_t hash = ivp_vhash_ptr_index(&dummy_a);
    ivp_vhash_add(&h, &dummy_a, hash);

    void *found = ivp_vhash_find(&h, &dummy_a, hash);
    IVP_ASSERT_NOT_NULL(found);
    IVP_ASSERT_TRUE(found == &dummy_a);

    ivp_vhash_destroy(&h);
}

IVP_TEST(vhash_find_not_found) {
    ivp_vhash_t h;
    ivp_vhash_init(&h, ivp_default_allocator(), 16, ptr_compare);

    uint32_t hash = ivp_vhash_ptr_index(&dummy_a);
    ivp_vhash_add(&h, &dummy_a, hash);

    /* Try to find a different element */
    uint32_t hash_b = ivp_vhash_ptr_index(&dummy_b);
    void *found = ivp_vhash_find(&h, &dummy_b, hash_b);
    IVP_ASSERT_NULL(found);

    ivp_vhash_destroy(&h);
}

IVP_TEST(vhash_remove) {
    ivp_vhash_t h;
    ivp_vhash_init(&h, ivp_default_allocator(), 16, ptr_compare);

    uint32_t hash = ivp_vhash_ptr_index(&dummy_a);
    ivp_vhash_add(&h, &dummy_a, hash);

    void *removed = ivp_vhash_remove(&h, &dummy_a, hash);
    IVP_ASSERT_NOT_NULL(removed);
    IVP_ASSERT_TRUE(removed == &dummy_a);

    /* Verify element is no longer found */
    void *found = ivp_vhash_find(&h, &dummy_a, hash);
    IVP_ASSERT_NULL(found);

    ivp_vhash_destroy(&h);
}

IVP_TEST(vhash_touch_untouch) {
    ivp_vhash_t h;
    ivp_vhash_init(&h, ivp_default_allocator(), 16, ptr_compare);

    uint32_t hash_a = ivp_vhash_ptr_index(&dummy_a);
    uint32_t hash_b = ivp_vhash_ptr_index(&dummy_b);

    ivp_vhash_add(&h, &dummy_a, hash_a);
    ivp_vhash_add(&h, &dummy_b, hash_b);

    /* Touch first element */
    void *touched = ivp_vhash_touch(&h, &dummy_a, hash_a);
    IVP_ASSERT_NOT_NULL(touched);
    IVP_ASSERT_TRUE(touched == &dummy_a);

    /* Untouch all elements */
    ivp_vhash_untouch_all(&h);

    /* After untouch, we can't directly verify touched state from outside,
       but the function should execute without error */
    IVP_ASSERT_EQ(ivp_vhash_count(&h), 2);

    ivp_vhash_destroy(&h);
}

IVP_TEST(vhash_raw_hash_without_touch_bit_survives_rehash) {
    ivp_vhash_t h;
    ivp_vhash_init(&h, ivp_default_allocator(), 4, ptr_compare);

    int items[16];
    for (int i = 0; i < 16; ++i) {
        items[i] = i;
        /* Pass hash explicitly WITHOUT IVP_VHASH_TOUCH_BIT across multiple rehashes */
        uint32_t raw_hash = ivp_vhash_ptr_index(&items[i]) & ~IVP_VHASH_TOUCH_BIT;
        ivp_vhash_add(&h, &items[i], raw_hash);
        if (i == 3) {
            /* Untouch early entries and ensure subsequent rehashes preserve untouched state */
            ivp_vhash_untouch_all(&h);
        }
    }
    IVP_ASSERT_EQ(ivp_vhash_count(&h), 16);
    for (int i = 0; i < 4; ++i) {
        bool seen = false;
        for (int s = 0; s <= h.size_mm; ++s) {
            if (h.elems[s].elem == &items[i]) {
                IVP_ASSERT_EQ(h.elems[s].hash_index & IVP_VHASH_TOUCH_BIT, 0u);
                seen = true;
            }
        }
        IVP_ASSERT_TRUE(seen);
    }
    for (int i = 0; i < 16; ++i) {
        uint32_t raw_hash = ivp_vhash_ptr_index(&items[i]) & ~IVP_VHASH_TOUCH_BIT;
        IVP_ASSERT_TRUE(ivp_vhash_find(&h, &items[i], raw_hash) == &items[i]);
        IVP_ASSERT_TRUE(ivp_vhash_remove(&h, &items[i], raw_hash) == &items[i]);
    }
    IVP_ASSERT_EQ(ivp_vhash_count(&h), 0);
    ivp_vhash_destroy(&h);
}

IVP_TEST(vhash_store_add_find_remove) {
    ivp_vhash_store_t store;
    ivp_vhash_store_init(&store, ivp_default_allocator(), 16);

    /* Add key-value pair */
    ivp_vhash_store_add(&store, &dummy_a, &dummy_b);

    /* Find value by key */
    void *value = ivp_vhash_store_find(&store, &dummy_a);
    IVP_ASSERT_NOT_NULL(value);
    IVP_ASSERT_TRUE(value == &dummy_b);

    /* Remove key-value pair */
    void *removed_value = ivp_vhash_store_remove(&store, &dummy_a);
    IVP_ASSERT_NOT_NULL(removed_value);
    IVP_ASSERT_TRUE(removed_value == &dummy_b);

    /* Verify key no longer exists */
    void *not_found = ivp_vhash_store_find(&store, &dummy_a);
    IVP_ASSERT_NULL(not_found);

    ivp_vhash_store_destroy(&store);
}

static int g_store_assert_count = 0;
static void store_count_assert(const char *expr, const char *file, int line,
                               const char *func, const char *msg, void *userdata) {
    (void)expr; (void)file; (void)line; (void)func; (void)msg; (void)userdata;
    g_store_assert_count++;
}

IVP_TEST(vhash_store_null_value_collision_path) {
    ivp_vhash_store_t store;
    ivp_vhash_store_init(&store, ivp_default_allocator(), 16);

    uint32_t shared_hash = ivp_vhash_ptr_index(&dummy_a);
    ivp_vhash_store_add_hash(&store, &dummy_a, NULL, shared_hash);
    ivp_vhash_store_add_hash(&store, &dummy_b, &dummy_c, shared_hash);

    void *found_b = ivp_vhash_store_find_hash(&store, &dummy_b, shared_hash);
    IVP_ASSERT_NOT_NULL(found_b);
    IVP_ASSERT_TRUE(found_b == &dummy_c);

    /* IVP_VHash_Store::remove_elem asserts e->elem (a NULL value) */
    g_store_assert_count = 0;
    ivp_set_assert_handler(store_count_assert, NULL);
    void *removed_null = ivp_vhash_store_remove_hash(&store, &dummy_a, shared_hash);
    ivp_set_assert_handler(NULL, NULL);
#ifdef IVP_ENABLE_ASSERTS
    IVP_ASSERT_EQ(g_store_assert_count, 1);
#endif
    IVP_ASSERT_NULL(removed_null);
    IVP_ASSERT_EQ(ivp_vhash_store_count(&store), 1);

    found_b = ivp_vhash_store_find_hash(&store, &dummy_b, shared_hash);
    IVP_ASSERT_NOT_NULL(found_b);
    IVP_ASSERT_TRUE(found_b == &dummy_c);

    void *removed_b = ivp_vhash_store_remove_hash(&store, &dummy_b, shared_hash);
    IVP_ASSERT_NOT_NULL(removed_b);
    IVP_ASSERT_TRUE(removed_b == &dummy_c);
    IVP_ASSERT_EQ(ivp_vhash_store_count(&store), 0);

    ivp_vhash_store_destroy(&store);
}

/* ========== OOM Allocator for Resilience Tests ========== */

typedef struct oom_ctx {
    bool fail;  /* when true, alloc returns NULL */
} oom_ctx_t;

static void *oom_alloc(size_t size, void *ctx) {
    oom_ctx_t *oc = (oom_ctx_t *)ctx;
    if (oc->fail) return NULL;
    return malloc(size);
}

static void *oom_realloc(void *ptr, size_t old_size, size_t new_size, void *ctx) {
    (void)old_size;
    oom_ctx_t *oc = (oom_ctx_t *)ctx;
    if (oc->fail) return NULL;
    return realloc(ptr, new_size);
}

static void oom_free(void *ptr, size_t size, void *ctx) {
    (void)size;
    (void)ctx;
    free(ptr);
}

/* ========== OOM Resilience Tests ========== */

IVP_TEST(vhash_add_survives_rehash_oom) {
    oom_ctx_t oc = { .fail = false };
    ivp_allocator_t alloc = { oom_alloc, oom_realloc, oom_free, &oc };

    ivp_vhash_t h;
    ivp_vhash_init(&h, &alloc, 4, ptr_compare);

    /* Fill to 50% load (2 out of 4 slots) — next add triggers rehash */
    uint32_t hash_a = ivp_vhash_ptr_index(&dummy_a);
    uint32_t hash_b = ivp_vhash_ptr_index(&dummy_b);
    ivp_vhash_add(&h, &dummy_a, hash_a);
    ivp_vhash_add(&h, &dummy_b, hash_b);
    IVP_ASSERT_EQ(ivp_vhash_count(&h), 2);

    /* Make allocator fail — rehash will silently fail, add should not hang */
    oc.fail = true;
    uint32_t hash_c = ivp_vhash_ptr_index(&dummy_c);
    ivp_vhash_add(&h, &dummy_c, hash_c);

    /* Existing entries should remain intact */
    oc.fail = false;
    void *found_a = ivp_vhash_find(&h, &dummy_a, hash_a);
    IVP_ASSERT_NOT_NULL(found_a);
    IVP_ASSERT_TRUE(found_a == &dummy_a);
    void *found_b = ivp_vhash_find(&h, &dummy_b, hash_b);
    IVP_ASSERT_NOT_NULL(found_b);
    IVP_ASSERT_TRUE(found_b == &dummy_b);

    ivp_vhash_destroy(&h);
}

IVP_TEST(vhash_store_add_survives_rehash_oom) {
    oom_ctx_t oc = { .fail = false };
    ivp_allocator_t alloc = { oom_alloc, oom_realloc, oom_free, &oc };

    ivp_vhash_store_t store;
    ivp_vhash_store_init(&store, &alloc, 4);

    /* Fill to 50% load (2 out of 4 slots) — next add triggers rehash */
    ivp_vhash_store_add(&store, &dummy_a, &dummy_b);
    ivp_vhash_store_add(&store, &dummy_c, &dummy_d);
    IVP_ASSERT_EQ(ivp_vhash_store_count(&store), 2);

    /* Make allocator fail — rehash will silently fail, add should not hang */
    oc.fail = true;
    ivp_vhash_store_add(&store, &dummy_e, &dummy_a);

    /* Existing entries should remain intact */
    oc.fail = false;
    void *found_a = ivp_vhash_store_find(&store, &dummy_a);
    IVP_ASSERT_NOT_NULL(found_a);
    IVP_ASSERT_TRUE(found_a == &dummy_b);
    void *found_c = ivp_vhash_store_find(&store, &dummy_c);
    IVP_ASSERT_NOT_NULL(found_c);
    IVP_ASSERT_TRUE(found_c == &dummy_d);

    ivp_vhash_store_destroy(&store);
}

IVP_TEST(hashmap_put_returns_error_on_rehash_oom) {
    oom_ctx_t oc = { .fail = false };
    ivp_allocator_t alloc = { oom_alloc, oom_realloc, oom_free, &oc };

    ivp_hashmap_t map;
    ivp_result_t r = ivp_hashmap_init(&map, &alloc, 16,
                                       ivp_hash_u32, ivp_eq_memcmp, sizeof(uint32_t));
    IVP_ASSERT_TRUE(ivp_ok(r));

    /* Fill to exactly 50% load (8 out of 16) — next put triggers rehash */
    uint32_t keys[8];
    for (int i = 0; i < 8; i++) {
        keys[i] = (uint32_t)(i + 100);
        r = ivp_hashmap_put(&map, &keys[i], &dummy_a);
        IVP_ASSERT_TRUE(ivp_ok(r));
    }
    IVP_ASSERT_EQ(ivp_hashmap_count(&map), 8);

    /* Next put triggers rehash (count >= capacity/2). Make allocator fail. */
    oc.fail = true;
    uint32_t key_oom = 999;
    r = ivp_hashmap_put(&map, &key_oom, &dummy_b);
    IVP_ASSERT_TRUE(r == IVP_ERR_OUT_OF_MEMORY);

    /* Existing entries should remain intact */
    oc.fail = false;
    IVP_ASSERT_EQ(ivp_hashmap_count(&map), 8);
    for (int i = 0; i < 8; i++) {
        void *val = ivp_hashmap_get(&map, &keys[i]);
        IVP_ASSERT_NOT_NULL(val);
        IVP_ASSERT_TRUE(val == &dummy_a);
    }

    ivp_hashmap_destroy(&map);
}

/* ========== Main Test Runner ========== */

int main(void) {
    /* Minlist tests */
    IVP_REGISTER(minlist_init_destroy);
    IVP_REGISTER(minlist_add_single);
    IVP_REGISTER(minlist_add_sorted_order);
    IVP_REGISTER(minlist_remove);
    IVP_REGISTER(minlist_remove_min);
    IVP_REGISTER(minlist_find_min_elem);
    IVP_REGISTER(minlist_enumerator);
    IVP_REGISTER(minlist_enum_next_lt);
    IVP_REGISTER(minlist_grow_many);
    IVP_REGISTER(minlist_supports_32bit_indices);
    IVP_REGISTER(minlist_equal_zero_and_index_reuse);
    IVP_REGISTER(minlist_nonfinite_values_use_reference_fallback);
    IVP_REGISTER(minlist_index_activates_for_finite_values);
    IVP_REGISTER(minlist_indexed_repopulation_preserves_reference_order);
    IVP_REGISTER(minlist_indexed_zero_and_nonfinite_keys);
    IVP_REGISTER(minlist_randomized_differential);
    IVP_REGISTER(minlist_local_reinsert_differential);
    IVP_REGISTER(minlist_skip_history_matches_reference);

    /* Vhash tests */
    IVP_REGISTER(vhash_init_destroy);
    IVP_REGISTER(vhash_add_find);
    IVP_REGISTER(vhash_find_not_found);
    IVP_REGISTER(vhash_remove);
    IVP_REGISTER(vhash_touch_untouch);
    IVP_REGISTER(vhash_raw_hash_without_touch_bit_survives_rehash);
    IVP_REGISTER(vhash_store_add_find_remove);
    IVP_REGISTER(vhash_store_null_value_collision_path);

    /* OOM resilience tests */
    IVP_REGISTER(vhash_add_survives_rehash_oom);
    IVP_REGISTER(vhash_store_add_survives_rehash_oom);
    IVP_REGISTER(hashmap_put_returns_error_on_rehash_oom);

    IVP_RUN_ALL();
}
