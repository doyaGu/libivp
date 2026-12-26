/* Validate compact hull geometry and serialization with either Qhull backend.
 * The bundled Qhull also uses fixtures captured from the original IVP
 * pointsoup builder for its point order, edge indices and mass properties.
 */
#include "ivp_test.h"
#include "builder/ivp_build_polygon_convex_internal.h"
#include <ivp/builder/ivp_build_surface.h>
#include <ivp/builder/ivp_build_ledge.h>
#include <ivp/geometry/ivp_compact_surface.h>
#include <ivp/geometry/ivp_compact_ledge.h>
#include <ivp/geometry/ivp_compact_triangle.h>
#include <ivp/geometry/ivp_compact_edge.h>
#include <ivp/geometry/ivp_compact_ledge_geom.h>
#include <ivp/geometry/ivp_ledgetree.h>
#include <ivp/math/ivp_fpu.h>

#include <math.h>
#include <stdint.h>
#include <string.h>

static uint32_t f_bits(float f)
{
    uint32_t u;
    memcpy(&u, &f, sizeof(u));
    return u;
}

/* corners for sx, sy, sz in -1, +1 (reference runner build_box_compact_surface) */
static ivp_compact_surface_t *box_pointsoup(double hx, double hy, double hz)
{
    double c[24];
    int n = 0;
    for (int sx = -1; sx <= 1; sx += 2) {
        for (int sy = -1; sy <= 1; sy += 2) {
            for (int sz = -1; sz <= 1; sz += 2) {
                c[n++] = (double)sx * hx;
                c[n++] = (double)sy * hy;
                c[n++] = (double)sz * hz;
            }
        }
    }
    return ivp_build_convex_surface_d(NULL, c, 8);
}

#if !IVP_TEST_REENTRANT_QHULL
/* reference start_point_index(opposite_index) of edges 0..2, triangles 0..11 */
static const int box_edges[12][3][2] = {
    { { 0, 6 }, { 1, 25 }, { 2, 6 } },     { { 0, 12 }, { 3, 29 }, { 1, -6 } },
    { { 0, -6 }, { 2, 3 }, { 4, 11 } },    { { 4, -3 }, { 2, 12 }, { 5, 28 } },
    { { 3, -12 }, { 0, 3 }, { 6, 18 } },   { { 6, -3 }, { 0, -11 }, { 4, 24 } },
    { { 1, 6 }, { 5, -12 }, { 2, -25 } },  { { 1, 5 }, { 7, 11 }, { 5, -6 } },
    { { 3, 6 }, { 7, -5 }, { 1, -29 } },   { { 3, -18 }, { 6, 8 }, { 7, -6 } },
    { { 5, -11 }, { 7, 3 }, { 4, -28 } },  { { 4, -3 }, { 7, -8 }, { 6, -24 } },
};

/* reference point order (sign of x, y, z) */
static const int box_point_sign[8][3] = {
    { -1, +1, +1 }, { +1, -1, +1 }, { +1, +1, +1 }, { -1, -1, +1 },
    { -1, +1, -1 }, { +1, +1, -1 }, { -1, -1, -1 }, { +1, -1, -1 },
};

#if IVP_X87_ARITHMETIC
/* The 0.6 hull selects a different initial simplex in extended precision.
 * These indices were captured from the original IVP pointsoup builder. */
static const int box_0_6_x87_edges[12][3][2] = {
    { { 0, 6 }, { 1, 15 }, { 2, 6 } },
    { { 0, 22 }, { 3, 29 }, { 1, -6 } },
    { { 0, -6 }, { 2, 3 }, { 4, 18 } },
    { { 4, -3 }, { 2, 5 }, { 5, 32 } },
    { { 2, -15 }, { 1, 3 }, { 5, -5 } },
    { { 5, -3 }, { 1, 12 }, { 6, 20 } },
    { { 0, 6 }, { 7, 11 }, { 3, -22 } },
    { { 0, -18 }, { 4, 16 }, { 7, -6 } },
    { { 3, 6 }, { 6, -12 }, { 1, -29 } },
    { { 3, -11 }, { 7, 3 }, { 6, -6 } },
    { { 6, -3 }, { 7, 3 }, { 5, -20 } },
    { { 5, -3 }, { 7, -16 }, { 4, -32 } },
};
static const int box_0_6_x87_point_sign[8][3] = {
    { -1, -1, +1 },
    { +1, +1, +1 },
    { -1, +1, +1 },
    { +1, -1, +1 },
    { -1, -1, -1 },
    { -1, +1, -1 },
    { +1, +1, -1 },
    { +1, -1, -1 },
};
#endif

static void check_box_reference_layout(int *_fail_count, const ivp_compact_ledge_t *ledge, double h)
{
    const int (*point_sign)[3] = box_point_sign;
    const int (*edges)[3][2] = box_edges;
#if IVP_X87_ARITHMETIC
    if (h == 0.6) {
        point_sign = box_0_6_x87_point_sign;
        edges = box_0_6_x87_edges;
    }
#endif
    const ivp_compact_poly_point_t *points = ivp_ledge_get_point_array(ledge);
    for (int i = 0; i < 8; ++i) {
        for (int axis = 0; axis < 3; ++axis)
            IVP_ASSERT_EQ(f_bits(points[i].k[axis]), f_bits((float)(point_sign[i][axis] * h)));
    }
    const ivp_compact_triangle_t *tris = ivp_ledge_get_first_triangle(ledge);
    for (int i = 0; i < 12; ++i) {
        IVP_ASSERT_EQ(ivp_tri_get_pierce_index(&tris[i]), 11 - i);
        for (int edge = 0; edge < 3; ++edge) {
            IVP_ASSERT_EQ(ivp_edge_get_start_point_index(&tris[i].edges[edge]), edges[i][edge][0]);
            IVP_ASSERT_EQ(ivp_edge_get_opposite_index(&tris[i].edges[edge]), edges[i][edge][1]);
        }
    }
}
#endif

static void check_box_layout(int *_fail_count, const ivp_compact_ledge_t *ledge, double h)
{
    IVP_ASSERT_NOT_NULL(ledge);
    IVP_ASSERT_EQ(ivp_ledge_get_n_points(ledge), 8);
    IVP_ASSERT_EQ(ivp_ledge_get_n_triangles(ledge), 12);
    IVP_ASSERT_EQ(ivp_ledge_get_size(ledge), 336);
    const ivp_compact_poly_point_t *points = ivp_ledge_get_point_array(ledge);
    const float extent = (float)h;
    unsigned corners = 0;
    for (int i = 0; i < 8; ++i) {
        unsigned corner = 0;
        for (int axis = 0; axis < 3; ++axis) {
            const float component = points[i].k[axis];
            IVP_ASSERT_TRUE(component == extent || component == -extent);
            corner |= (unsigned)(component > 0.0f) << axis;
        }
        corners |= 1u << corner;
        IVP_ASSERT_EQ(f_bits(points[i].hesse_val), 0u);
    }
    IVP_ASSERT_EQ(corners, 0xffu);
    const ivp_compact_triangle_t *tris = ivp_ledge_get_first_triangle(ledge);
    for (int i = 0; i < 12; ++i) {
        IVP_ASSERT_TRUE(ivp_tri_get_pierce_index(&tris[i]) < 12);
        IVP_ASSERT_EQ(ivp_tri_get_material_index(&tris[i]), 0);
        IVP_ASSERT_EQ(ivp_tri_get_is_virtual(&tris[i]), 0);
        for (int edge = 0; edge < 3; ++edge)
            IVP_ASSERT_EQ(ivp_edge_get_is_virtual(&tris[i].edges[edge]), 0);
    }
    IVP_ASSERT_TRUE(ivp_compact_ledge_check(ledge));
#if !IVP_TEST_REENTRANT_QHULL
    check_box_reference_layout(_fail_count, ledge, h);
#endif
}

IVP_TEST(box_0_6_layout_and_mass_center)
{
    ivp_compact_surface_t *s = box_pointsoup(0.6, 0.6, 0.6);
    IVP_ASSERT_NOT_NULL(s);
    check_box_layout(_fail_count, ivp_surface_get_single_convex(s), 0.6);

    /* The reference integral accumulates the triangles in ledge order. */
#if IVP_TEST_REENTRANT_QHULL
    for (int axis = 0; axis < 3; ++axis) {
        IVP_ASSERT_NEAR(s->mass_center[axis], 0.0f, 1e-7f);
        IVP_ASSERT_NEAR(s->rotation_inertia[axis], 0x1.5b8ea2p-3f, 1e-7f);
    }
#else
#if IVP_X87_ARITHMETIC
    static const uint32_t mass_center[3] = { 0xaf77c866u, 0xb1cd4629u, 0xaf77c866u };
#else
    static const uint32_t mass_center[3] = { 0x2f952cdeu, 0x2f952cdeu, 0x2f952cdeu };
#endif
    for (int k = 0; k < 3; k++) {
        IVP_ASSERT_EQ(f_bits(s->mass_center[k]), mass_center[k]);
        IVP_ASSERT_EQ(f_bits(s->rotation_inertia[k]), 0x3e2dc751u); /* 0x1.5b8ea2p-3 */
    }
#endif
    IVP_ASSERT_EQ(f_bits(s->upper_limit_radius), 0x3f850582u); /* 0x1.0a0b04p+0 */
    IVP_ASSERT_EQ(ivp_surface_get_max_deviation(s), 205);
    IVP_ASSERT_EQ(ivp_surface_get_byte_size(s), 412);
    ivp_compact_surface_free(NULL, s);
}

IVP_TEST(box_0_6_serialization)
{
    ivp_compact_surface_t *surface = box_pointsoup(0.6, 0.6, 0.6);
    ivp_compact_surface_t *repeat = box_pointsoup(0.6, 0.6, 0.6);
    IVP_ASSERT_NOT_NULL(surface);
    IVP_ASSERT_NOT_NULL(repeat);
    const int size = ivp_surface_get_byte_size(surface);
    IVP_ASSERT_EQ(size, 412);
    IVP_ASSERT_EQ(ivp_surface_get_byte_size(repeat), size);
    IVP_ASSERT_TRUE(ivp_compact_surface_check(surface, (size_t)size));
    IVP_ASSERT_EQ(memcmp(surface, repeat, (size_t)size), 0);
    ivp_compact_surface_free(NULL, repeat);

#if !IVP_TEST_REENTRANT_QHULL
    /* complete reference compact surface (header, ledge, ledgetree node),
     * little endian */
    static const char ref_hex[] =
#if IVP_X87_ARITHMETIC
        "66c877af2946cdb166c877af51c72d3e51c72d3e51c72d3e8205853fcd9c0100"
        "80010000000000000000000000000000d000000000000000041500000c000000"
        "00b000000000060001000f000200060001a000000000160003001d000100fa7f"
        "029000000000fa7f0200030004001200038000000400fd7f0200050005002000"
        "047000000200f17f010003000500fb7f056000000500fd7f01000c0006001400"
        "065000000000060007000b000300ea7f074000000000ee7f040010000700fa7f"
        "08300000030006000600f47f0100e37f092000000300f57f070003000600fa7f"
        "0a1000000600fd7f070003000500ec7f0b0000000500fd7f0700f07f0400e07f"
        "9a9919bf9a9919bf9a99193f000000009a99193f9a99193f9a99193f00000000"
        "9a9919bf9a99193f9a99193f000000009a99193f9a9919bf9a99193f00000000"
        "9a9919bf9a9919bf9a9919bf000000009a9919bf9a99193f9a9919bf00000000"
        "9a99193f9a99193f9a9919bf000000009a99193f9a9919bf9a9919bf00000000"
        "00000000b0feffff0000000000000000000000008205853f91919100";
#else
        "de2c952fde2c952fde2c952f"
        "51c72d3e51c72d3e51c72d3e8205853fcd9c0100"
        "80010000000000000000000000000000d000000000000000041500000c000000"
        "00b0000000000600010019000200060001a0000000000c0003001d000100fa7f"
        "029000000000fa7f0200030004000b00038000000400fd7f02000c0005001c00"
        "047000000300f47f0000030006001200056000000600fd7f0000f57f04001800"
        "06500000010006000500f47f0200e77f074000000100050007000b000500fa7f"
        "08300000030006000700fb7f0100e37f092000000300ee7f060008000700fa7f"
        "0a1000000500f57f070003000400e47f0b0000000400fd7f0700f87f0600e87f"
        "9a9919bf9a99193f9a99193f000000009a99193f9a9919bf9a99193f00000000"
        "9a99193f9a99193f9a99193f000000009a9919bf9a9919bf9a99193f00000000"
        "9a9919bf9a99193f9a9919bf000000009a99193f9a99193f9a9919bf00000000"
        "9a9919bf9a9919bf9a9919bf000000009a99193f9a9919bf9a9919bf00000000"
        "00000000b0feffff0000000000000000000000008205853f91919100";
#endif
    const uint16_t probe = 1;
    unsigned char little_endian;
    memcpy(&little_endian, &probe, 1);
    if (little_endian) {
        IVP_ASSERT_EQ(size * 2, (int)strlen(ref_hex));
        const unsigned char *bytes = (const unsigned char *)surface;
        int first_diff = -1;
        for (int i = 0; i < size; ++i) {
            unsigned int value = 0;
            for (int digit = 0; digit < 2; ++digit) {
                const char c = ref_hex[2 * i + digit];
                value = value * 16u + (unsigned int)(c <= '9' ? c - '0' : c - 'a' + 10);
            }
            if (bytes[i] != (unsigned char)value) {
                first_diff = i;
                break;
            }
        }
        IVP_ASSERT_EQ(first_diff, -1);
    }
#endif
    ivp_compact_surface_free(NULL, surface);
}

IVP_TEST(box_0_4_mass_center)
{
    ivp_compact_surface_t *s = box_pointsoup(0.4, 0.4, 0.4);
    IVP_ASSERT_NOT_NULL(s);
    check_box_layout(_fail_count, ivp_surface_get_single_convex(s), 0.4);
    /* reference mass center (-0x1.42111p-28, 0x1.054442p-28, 0x1.054442p-28) */
#if IVP_TEST_REENTRANT_QHULL
    for (int axis = 0; axis < 3; ++axis) {
        IVP_ASSERT_NEAR(s->mass_center[axis], 0.0f, 1e-7f);
        IVP_ASSERT_NEAR(s->rotation_inertia[axis], 0x1.34f08ep-4f, 1e-7f);
    }
#else
#if IVP_X87_ARITHMETIC
    static const uint32_t mass_center[3] = { 0xb1807777u, 0x31731110u, 0xaedddddeu };
#else
    static const uint32_t mass_center[3] = { 0xb1a10888u, 0x3182a221u, 0x3182a221u };
#endif
    for (int k = 0; k < 3; k++) {
        IVP_ASSERT_EQ(f_bits(s->mass_center[k]), mass_center[k]);
        IVP_ASSERT_EQ(f_bits(s->rotation_inertia[k]), 0x3d9a7847u); /* 0x1.34f08ep-4 */
    }
#endif
    ivp_compact_surface_free(NULL, s);
}

IVP_TEST(box_builder_uses_pointsoup_layout)
{
    /* ivp_build_box_surface == pointsoup of the 8 corners */
    ivp_compact_surface_t *a = ivp_build_box_surface(NULL, 0.6f, 0.6f, 0.6f);
    ivp_compact_surface_t *b = box_pointsoup((double)0.6f, (double)0.6f, (double)0.6f);
    IVP_ASSERT_NOT_NULL(a);
    IVP_ASSERT_NOT_NULL(b);
    IVP_ASSERT_EQ(ivp_surface_get_byte_size(a), ivp_surface_get_byte_size(b));
    IVP_ASSERT_EQ(memcmp(a, b, (size_t)ivp_surface_get_byte_size(a)), 0);
    check_box_layout(_fail_count, ivp_surface_get_single_convex(a), 0.6f);
    ivp_compact_surface_free(NULL, a);
    ivp_compact_surface_free(NULL, b);
}

IVP_TEST(triangle_ledge_layout)
{
    /* convert_triangle_to_compace_ledge: two sided template ledge */
    const double c[9] = { 0, 0, 0, 1, 0, 0, 0, 1, 0 };
    ivp_compact_ledge_t *l = ivp_build_convex_ledge_d(NULL, c, 3);
    IVP_ASSERT_NOT_NULL(l);
    IVP_ASSERT_EQ(ivp_ledge_get_n_triangles(l), 2);
    IVP_ASSERT_EQ(ivp_ledge_get_n_points(l), 3);
    static const int edges[2][3][2] = {
        { { 0, 4 }, { 1, 5 }, { 2, 3 } },
        { { 1, -4 }, { 0, -3 }, { 2, -5 } },
    };
    const ivp_compact_triangle_t *t = ivp_ledge_get_first_triangle(l);
    for (int i = 0; i < 2; i++) {
        IVP_ASSERT_EQ(ivp_tri_get_tri_index(&t[i]), i);
        IVP_ASSERT_EQ(ivp_tri_get_pierce_index(&t[i]), 1 - i);
        for (int e = 0; e < 3; e++) {
            IVP_ASSERT_EQ(ivp_edge_get_start_point_index(&t[i].edges[e]), edges[i][e][0]);
            IVP_ASSERT_EQ(ivp_edge_get_opposite_index(&t[i].edges[e]), edges[i][e][1]);
        }
    }
    ivp_compact_ledge_free(NULL, l);

    /* degenerate triangle */
    const double d[9] = { 0, 0, 0, 1, 0, 0, 2, 0, 0 };
    IVP_ASSERT_NULL(ivp_build_convex_ledge_d(NULL, d, 3));
}

/* fast_impacts, ledges[7]. The ordered facets, oriented normals and
 * triangle starts were captured from IVP_SurfaceBuilder_Pointsoup in the
 * native C++ runner (e739979, libqhull_r 8.0.2). Indices refer to the
 * input points, since compact ledges renumber them on first use. */
static const double plate_points[8 * 3] = {
    -1.5, 0.5, -2.4, -1.5, 0.5, 2.4, -3.0, -1.5, -2.4, -3.0, -1.5, 2.4,
    -1.54, 0.53, -2.4, -1.54, 0.53, 2.4, -3.04, -1.47, -2.4, -3.04, -1.47, 2.4
};

static void check_plate_triangles(int *_fail_count, const ivp_compact_ledge_t *ledge)
{
    static const int expected[12][3] = {
        {3, 0, 1}, {3, 2, 0}, {1, 7, 3}, {1, 5, 7}, {5, 1, 4}, {4, 1, 0},
        {7, 2, 3}, {7, 6, 2}, {7, 5, 6}, {6, 5, 4}, {6, 4, 0}, {6, 0, 2}
    };
    IVP_ASSERT_NOT_NULL(ledge);
    IVP_ASSERT_EQ(ivp_ledge_get_n_points(ledge), 8);
    IVP_ASSERT_EQ(ivp_ledge_get_n_triangles(ledge), 12);
    IVP_ASSERT_TRUE(ivp_compact_ledge_check(ledge));
    const ivp_compact_triangle_t *tris = ivp_ledge_get_first_triangle(ledge);
    const ivp_compact_poly_point_t *points = ivp_ledge_get_point_array(ledge);
    for (int i = 0; i < 12; ++i) {
        for (int e = 0; e < 3; ++e) {
            int p = ivp_edge_get_start_point_index(&tris[i].edges[e]);
            const double *v = &plate_points[3 * expected[i][e]];
            for (int k = 0; k < 3; ++k)
                IVP_ASSERT_EQ(f_bits(points[p].k[k]), f_bits((float)v[k]));
        }
    }
}

IVP_TEST(tilted_plate_reference_facets)
{
    /* Replay the same faces in every domain to isolate polygon conversion
     * from Qhull's choice of the first vertex of each quad. */
    static const int ids[6][4] = {
        {4, 6, 2, 0}, {5, 7, 6, 4}, {7, 3, 2, 6},
        {1, 5, 4, 0}, {1, 3, 7, 5}, {3, 1, 0, 2}
    };
    static const ivp_pc_plane_t planes[6] = {
        {{0, 0, -1}, 4, ids[0]},
        {{-0x1.9999999999999p-1, 0x1.3333333333333p-1, 0}, 4, ids[1]},
        {{-0x1.3333333333333p-1, -0x1.999999999999ap-1, 0}, 4, ids[2]},
        {{0x1.3333333333334p-1, 0x1.999999999999ap-1, -0.0}, 4, ids[3]},
        {{0, -0.0, 1}, 4, ids[4]},
        {{0x1.9999999999999p-1, -0x1.3333333333333p-1, -0.0}, 4, ids[5]}
    };
    ivp_pc_templ_polygon_t templ;
    IVP_ASSERT_TRUE(ivp_pc_planes_to_template(&templ, NULL, plate_points, 8, planes, 6));
    ivp_compact_ledge_t *ledge = ivp_pc_template_to_ledge(NULL, &templ);
    ivp_pc_template_destroy(&templ);
    check_plate_triangles(_fail_count, ledge);
    ivp_compact_ledge_free(NULL, ledge);
}

IVP_TEST(tilted_plate_pointsoup_layout)
{
    /* Duplicate removal must preserve the input order. Even rotating the
     * vertex list of a quad can change its diagonal and the impact. */
    double repeated[16 * 3];
    for (int i = 0; i < 16; ++i)
        memcpy(&repeated[3 * i], &plate_points[3 * (i / 2)], 3 * sizeof(double));

    ivp_compact_ledge_t *a = ivp_build_convex_ledge_d(NULL, plate_points, 8);
    ivp_compact_ledge_t *b = ivp_build_convex_ledge_d(NULL, repeated, 16);
    IVP_ASSERT_NOT_NULL(a);
    IVP_ASSERT_NOT_NULL(b);
    IVP_ASSERT_TRUE(ivp_compact_ledge_check(a));
    IVP_ASSERT_EQ(ivp_ledge_get_n_points(a), 8);
    IVP_ASSERT_EQ(ivp_ledge_get_n_triangles(a), 12);
    IVP_ASSERT_EQ(ivp_ledge_get_size(a), ivp_ledge_get_size(b));
    IVP_ASSERT_EQ(memcmp(a, b, (size_t)ivp_ledge_get_size(a)), 0);
#if IVP_TEST_REENTRANT_QHULL && !IVP_STABLE_INTERNAL_STATE && !IVP_X87_ARITHMETIC
    /* This is the configuration that produced the C++ facet fixture. */
    check_plate_triangles(_fail_count, a);
#endif
    ivp_compact_ledge_free(NULL, b);
    ivp_compact_ledge_free(NULL, a);
}

IVP_TEST(prism16_valid_ledge)
{
    /* 16-gon caps are triangulated by P_Sur_2D (ear cutting in the face
     * plane); every edge must be linked and the hull convex */
    double c[32 * 3];
    for (int i = 0; i < 16; i++) {
        double a = 6.283185307179586 * i / 16;
        c[3 * i + 0] = cos(a);
        c[3 * i + 1] = sin(a);
        c[3 * i + 2] = -0.5;
        c[3 * (16 + i) + 0] = cos(a);
        c[3 * (16 + i) + 1] = sin(a);
        c[3 * (16 + i) + 2] = 0.5;
    }
    ivp_compact_ledge_t *l = ivp_build_convex_ledge_d(NULL, c, 32);
    IVP_ASSERT_NOT_NULL(l);
    IVP_ASSERT_EQ(ivp_ledge_get_n_points(l), 32);
    IVP_ASSERT_EQ(ivp_ledge_get_n_triangles(l), 60);
    IVP_ASSERT_TRUE(ivp_compact_ledge_check(l));
    ivp_compact_ledge_free(NULL, l);
}

IVP_TEST(octagonal_prism_coplanar_merge_preserves_mass_center)
{
    const double diagonal = 0.24748737341529164;
    const double ring[8][2] = {
        {0.35, 0.0}, {diagonal, diagonal}, {0.0, 0.35}, {-diagonal, diagonal},
        {-0.35, 0.0}, {-diagonal, -diagonal}, {0.0, -0.35}, {diagonal, -diagonal},
    };
    double points[16 * 3];
    for (int cap = 0; cap < 2; ++cap) {
        for (int vertex = 0; vertex < 8; ++vertex) {
            const int offset = (cap * 8 + vertex) * 3;
            points[offset] = ring[vertex][0];
            points[offset + 1] = ring[vertex][1];
            points[offset + 2] = cap == 0 ? -0.4 : 0.4;
        }
    }
    ivp_compact_surface_t *surface = ivp_build_convex_surface_d(NULL, points, 16);
    IVP_ASSERT_NOT_NULL(surface);
    const ivp_compact_ledge_t *ledge = ivp_surface_get_single_convex(surface);
    const int point_count = ledge ? ivp_ledge_get_n_points(ledge) : 0;
    const int triangle_count = ledge ? ivp_ledge_get_n_triangles(ledge) : 0;
    const bool valid = ivp_compact_surface_check(surface, 0);
    float center[3];
    memcpy(center, surface->mass_center, sizeof(center));
    ivp_compact_surface_free(NULL, surface);

    IVP_ASSERT_EQ(point_count, 16);
    IVP_ASSERT_EQ(triangle_count, 28);
    IVP_ASSERT_TRUE(valid);
    for (int axis = 0; axis < 3; ++axis)
        IVP_ASSERT_NEAR(center[axis], 0.0f, 1e-7f);
    /* The retail Qhull facet order fixes the mass integration order. */
#if !IVP_REFERENCE_NATIVE && IVP_X87_ARITHMETIC && defined(IVP_REAL_DOUBLE) && \
    !IVP_TEST_REENTRANT_QHULL && !IVP_STABLE_INTERNAL_STATE
    IVP_ASSERT_EQ(center[1], -0x1.e82a16p-32f);
#endif
}

static uint16_t host_control_word;
static unsigned host_control_writes;

static uint16_t read_control_word(void)
{
    return host_control_word;
}

static void write_control_word(uint16_t word)
{
    host_control_word = word;
    ++host_control_writes;
}

IVP_TEST(pointsoup_selects_extended_host_precision)
{
    const double points[] = {0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    host_control_word = 0x087fu;
    host_control_writes = 0;
    ivp_set_fpu_control_word_callbacks(read_control_word, write_control_word);
    ivp_compact_ledge_t *first = ivp_build_convex_ledge_d(NULL, points, 3);
    ivp_compact_ledge_t *second = ivp_build_convex_ledge_d(NULL, points, 3);
    ivp_set_fpu_control_word_callbacks(NULL, NULL);

    const bool built = first && second;
    if (first)
        ivp_compact_ledge_free(NULL, first);
    if (second)
        ivp_compact_ledge_free(NULL, second);
    IVP_ASSERT_TRUE(built);
#if IVP_X87_ARITHMETIC
    IVP_ASSERT_EQ(host_control_word, 0x0b7fu);
    IVP_ASSERT_EQ(host_control_writes, 1);
#else
    IVP_ASSERT_EQ(host_control_word, 0x087fu);
    IVP_ASSERT_EQ(host_control_writes, 0);
#endif
}

int main(void)
{
    IVP_REGISTER(box_0_6_layout_and_mass_center);
    IVP_REGISTER(box_0_6_serialization);
    IVP_REGISTER(box_0_4_mass_center);
    IVP_REGISTER(box_builder_uses_pointsoup_layout);
    IVP_REGISTER(triangle_ledge_layout);
    IVP_REGISTER(tilted_plate_reference_facets);
    IVP_REGISTER(tilted_plate_pointsoup_layout);
    IVP_REGISTER(prism16_valid_ledge);
    IVP_REGISTER(pointsoup_selects_extended_host_precision);
    IVP_REGISTER(octagonal_prism_coplanar_merge_preserves_mass_center);

    IVP_RUN_ALL();
}
