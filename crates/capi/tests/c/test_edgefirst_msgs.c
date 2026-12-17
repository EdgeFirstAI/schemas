/**
 * @file test_edgefirst_msgs.c
 * @brief Criterion tests for edgefirst_msgs types
 *
 * Buffer-backed types: Track, Box (DetectBox), Detect, Mask,
 *   RadarCube, RadarInfo, Model, ModelInfo, LocalTime, Vibration,
 *   CostmapStatus, PlannerStatus
 *
 * Types with builder encode: Mask, CostmapStatus, PlannerStatus
 * Types without encode: Track, Box, Detect, RadarCube, RadarInfo,
 *   Model, ModelInfo, LocalTime
 */

#include <criterion/criterion.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "edgefirst/schemas.h"

static int build_mask(uint8_t **bytes, size_t *len,
                      uint32_t height, uint32_t width, uint32_t length,
                      const char *encoding, const uint8_t *data, size_t data_len,
                      bool boxed) {
    edgefirst_msgs_mask_builder_t *b = edgefirst_msgs_mask_builder_new();
    if (!b) return -1;
    edgefirst_msgs_mask_builder_set_height(b, height);
    edgefirst_msgs_mask_builder_set_width(b, width);
    edgefirst_msgs_mask_builder_set_length(b, length);
    edgefirst_msgs_mask_builder_set_boxed(b, boxed);
    if (edgefirst_msgs_mask_builder_set_encoding(b, encoding) != 0 ||
        edgefirst_msgs_mask_builder_set_mask(b, data, data_len) != 0) {
        edgefirst_msgs_mask_builder_free(b);
        return -1;
    }
    int ret = edgefirst_msgs_mask_builder_build(b, bytes, len);
    edgefirst_msgs_mask_builder_free(b);
    return ret;
}

// Load a golden CDR fixture from testdata/ at runtime. Returns a malloc'd
// buffer (caller frees) and writes length via *out_len. Prefer this to
// hex-embedding additional fixture variants — keeps the C suite in
// lock-step with the Python generator without bloating the test source.
static uint8_t *load_fixture(const char *relpath, size_t *out_len) {
    FILE *f = fopen(relpath, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 0) { fclose(f); return NULL; }
    uint8_t *buf = (uint8_t *) malloc((size_t) sz);
    if (!buf) { fclose(f); return NULL; }
    size_t got = fread(buf, 1, (size_t) sz, f);
    fclose(f);
    if (got != (size_t) sz) { free(buf); return NULL; }
    *out_len = got;
    return buf;
}

// ============================================================================
// Track Tests (buffer-backed — no encode)
// ============================================================================

Test(edgefirst_msgs, track_from_cdr_null) {
    errno = 0;
    edgefirst_msgs_track_t *handle = edgefirst_msgs_track_from_cdr(NULL, 100);
    cr_assert_null(handle);
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, track_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    edgefirst_msgs_track_t *handle = edgefirst_msgs_track_from_cdr(bad, sizeof(bad));
    cr_assert_null(handle);
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, track_free_null) {
    edgefirst_msgs_track_free(NULL);
}

Test(edgefirst_msgs, track_getters_null) {
    cr_assert_null(edgefirst_msgs_track_get_id(NULL));
    cr_assert_eq(edgefirst_msgs_track_get_lifetime(NULL), 0);
}

// ============================================================================
// Box (DetectBox) Tests (buffer-backed — no encode)
// ============================================================================

Test(edgefirst_msgs, box_from_cdr_null) {
    errno = 0;
    edgefirst_msgs_box_t *handle = edgefirst_msgs_box_from_cdr(NULL, 100);
    cr_assert_null(handle);
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, box_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    edgefirst_msgs_box_t *handle = edgefirst_msgs_box_from_cdr(bad, sizeof(bad));
    cr_assert_null(handle);
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, box_free_null) {
    edgefirst_msgs_box_free(NULL);
}

Test(edgefirst_msgs, box_getters_null) {
    cr_assert_float_eq(edgefirst_msgs_box_get_center_x(NULL), 0.0f, 0.0001f);
    cr_assert_float_eq(edgefirst_msgs_box_get_center_y(NULL), 0.0f, 0.0001f);
    cr_assert_float_eq(edgefirst_msgs_box_get_width(NULL), 0.0f, 0.0001f);
    cr_assert_float_eq(edgefirst_msgs_box_get_height(NULL), 0.0f, 0.0001f);
    cr_assert_null(edgefirst_msgs_box_get_label(NULL));
    cr_assert_float_eq(edgefirst_msgs_box_get_score(NULL), 0.0f, 0.0001f);
    cr_assert_float_eq(edgefirst_msgs_box_get_distance(NULL), 0.0f, 0.0001f);
    cr_assert_float_eq(edgefirst_msgs_box_get_speed(NULL), 0.0f, 0.0001f);
    cr_assert_null(edgefirst_msgs_box_get_track_id(NULL));
    cr_assert_eq(edgefirst_msgs_box_get_track_lifetime(NULL), 0);
    cr_assert_eq(edgefirst_msgs_box_get_track_created_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_box_get_track_created_nanosec(NULL), 0u);
}

/* Box.cdr golden: center_x=0.5 center_y=0.5 width=0.1 height=0.2 label="car"
 * score=0.98 distance=10.0 speed=5.0 track_id="t1" track_lifetime=5
 * track_created={sec=95, nanosec=0}
 */
static const uint8_t box_cdr[] = {
    0x00,0x01,0x00,0x00,0x00,0x00,0x00,0x3f,0x00,0x00,0x00,0x3f,0xcd,0xcc,0xcc,0x3d,
    0xcd,0xcc,0x4c,0x3e,0x04,0x00,0x00,0x00,0x63,0x61,0x72,0x00,0x48,0xe1,0x7a,0x3f,
    0x00,0x00,0x20,0x41,0x00,0x00,0xa0,0x40,0x03,0x00,0x00,0x00,0x74,0x31,0x00,0x00,
    0x05,0x00,0x00,0x00,0x5f,0x00,0x00,0x00,0x00,0x00,0x00,0x00
};

Test(edgefirst_msgs, box_track_created_roundtrip) {
    edgefirst_msgs_box_t *handle = edgefirst_msgs_box_from_cdr(box_cdr, sizeof(box_cdr));
    cr_assert_not_null(handle);
    cr_assert_eq(edgefirst_msgs_box_get_track_created_sec(handle), 95);
    cr_assert_eq(edgefirst_msgs_box_get_track_created_nanosec(handle), 0u);
    edgefirst_msgs_box_free(handle);
}

// ============================================================================
// Detect Tests (buffer-backed — no encode)
// ============================================================================

Test(edgefirst_msgs, detect_from_cdr_null) {
    errno = 0;
    edgefirst_msgs_detect_t *handle = edgefirst_msgs_detect_from_cdr(NULL, 100);
    cr_assert_null(handle);
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, detect_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    edgefirst_msgs_detect_t *handle = edgefirst_msgs_detect_from_cdr(bad, sizeof(bad));
    cr_assert_null(handle);
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, detect_free_null) {
    edgefirst_msgs_detect_free(NULL);
}

Test(edgefirst_msgs, detect_getters_null) {
    cr_assert_eq(edgefirst_msgs_detect_get_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_detect_get_stamp_nanosec(NULL), 0);
    cr_assert_null(edgefirst_msgs_detect_get_frame_id(NULL));
    cr_assert_eq(edgefirst_msgs_detect_get_boxes_len(NULL), 0);
}

// ============================================================================
// Mask Tests (buffer-backed — has encode)
// ============================================================================

Test(edgefirst_msgs, mask_encode_from_cdr_roundtrip) {
    uint8_t mask_data[] = {0xFF, 0x00, 0xFF, 0x00};
    uint8_t *bytes = NULL;
    size_t len = 0;

    int ret = build_mask(&bytes, &len, 100, 200, 4, "raw",
                         mask_data, sizeof(mask_data), false);
    cr_assert_eq(ret, 0);
    cr_assert_not_null(bytes);

    edgefirst_msgs_mask_t *handle = edgefirst_msgs_mask_from_cdr(bytes, len);
    cr_assert_not_null(handle);

    cr_assert_eq(edgefirst_msgs_mask_get_height(handle), 100);
    cr_assert_eq(edgefirst_msgs_mask_get_width(handle), 200);
    cr_assert_eq(edgefirst_msgs_mask_get_length(handle), 4);
    cr_assert_str_eq(edgefirst_msgs_mask_get_encoding(handle), "raw");
    cr_assert_eq(edgefirst_msgs_mask_get_boxed(handle), false);

    size_t data_len = 0;
    const uint8_t *data = edgefirst_msgs_mask_get_data(handle, &data_len);
    cr_assert_eq(data_len, sizeof(mask_data));
    for (size_t i = 0; i < data_len; i++) {
        cr_assert_eq(data[i], mask_data[i]);
    }

    edgefirst_msgs_mask_free(handle);
    edgefirst_schemas_bytes_free(bytes, len);
}

Test(edgefirst_msgs, mask_encode_boxed) {
    uint8_t *bytes = NULL;
    size_t len = 0;

    int ret = build_mask(&bytes, &len, 480, 640, 0, "rle", NULL, 0, true);
    cr_assert_eq(ret, 0);

    edgefirst_msgs_mask_t *handle = edgefirst_msgs_mask_from_cdr(bytes, len);
    cr_assert_not_null(handle);
    cr_assert_eq(edgefirst_msgs_mask_get_boxed(handle), true);

    edgefirst_msgs_mask_free(handle);
    edgefirst_schemas_bytes_free(bytes, len);
}

Test(edgefirst_msgs, mask_from_cdr_null) {
    errno = 0;
    edgefirst_msgs_mask_t *handle = edgefirst_msgs_mask_from_cdr(NULL, 100);
    cr_assert_null(handle);
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, mask_free_null) {
    edgefirst_msgs_mask_free(NULL);
}

Test(edgefirst_msgs, mask_getters_null) {
    cr_assert_eq(edgefirst_msgs_mask_get_height(NULL), 0);
    cr_assert_eq(edgefirst_msgs_mask_get_width(NULL), 0);
    cr_assert_eq(edgefirst_msgs_mask_get_length(NULL), 0);
    cr_assert_null(edgefirst_msgs_mask_get_encoding(NULL));
    cr_assert_null(edgefirst_msgs_mask_get_data(NULL, NULL));
    cr_assert_eq(edgefirst_msgs_mask_get_boxed(NULL), false);
}

// ============================================================================
// RadarCube Tests (buffer-backed — no encode)
// ============================================================================

Test(edgefirst_msgs, radar_cube_from_cdr_null) {
    errno = 0;
    edgefirst_msgs_radar_cube_t *handle = edgefirst_msgs_radar_cube_from_cdr(NULL, 100);
    cr_assert_null(handle);
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, radar_cube_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    edgefirst_msgs_radar_cube_t *handle = edgefirst_msgs_radar_cube_from_cdr(bad, sizeof(bad));
    cr_assert_null(handle);
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, radar_cube_free_null) {
    edgefirst_msgs_radar_cube_free(NULL);
}

Test(edgefirst_msgs, radar_cube_getters_null) {
    cr_assert_eq(edgefirst_msgs_radar_cube_get_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_radar_cube_get_stamp_nanosec(NULL), 0);
    cr_assert_null(edgefirst_msgs_radar_cube_get_frame_id(NULL));
    cr_assert_eq(edgefirst_msgs_radar_cube_get_timestamp(NULL), 0);
    cr_assert_null(edgefirst_msgs_radar_cube_get_layout(NULL, NULL));
    cr_assert_null(edgefirst_msgs_radar_cube_get_cube_raw(NULL, NULL));
    cr_assert_eq(edgefirst_msgs_radar_cube_get_cube_len(NULL), 0);
    cr_assert_eq(edgefirst_msgs_radar_cube_get_is_complex(NULL), false);
}

// ============================================================================
// RadarInfo Tests (buffer-backed — no encode)
// ============================================================================

Test(edgefirst_msgs, radar_info_from_cdr_null) {
    errno = 0;
    edgefirst_msgs_radar_info_t *handle = edgefirst_msgs_radar_info_from_cdr(NULL, 100);
    cr_assert_null(handle);
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, radar_info_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    edgefirst_msgs_radar_info_t *handle = edgefirst_msgs_radar_info_from_cdr(bad, sizeof(bad));
    cr_assert_null(handle);
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, radar_info_free_null) {
    edgefirst_msgs_radar_info_free(NULL);
}

Test(edgefirst_msgs, radar_info_getters_null) {
    cr_assert_eq(edgefirst_msgs_radar_info_get_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_radar_info_get_stamp_nanosec(NULL), 0);
    cr_assert_null(edgefirst_msgs_radar_info_get_frame_id(NULL));
    cr_assert_null(edgefirst_msgs_radar_info_get_center_frequency(NULL));
    cr_assert_null(edgefirst_msgs_radar_info_get_frequency_sweep(NULL));
    cr_assert_null(edgefirst_msgs_radar_info_get_range_toggle(NULL));
    cr_assert_null(edgefirst_msgs_radar_info_get_detection_sensitivity(NULL));
    cr_assert_eq(edgefirst_msgs_radar_info_get_cube(NULL), false);
}

// ============================================================================
// Model Tests (buffer-backed — no encode)
// ============================================================================

Test(edgefirst_msgs, model_from_cdr_null) {
    errno = 0;
    edgefirst_msgs_model_t *handle = edgefirst_msgs_model_from_cdr(NULL, 100);
    cr_assert_null(handle);
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, model_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    edgefirst_msgs_model_t *handle = edgefirst_msgs_model_from_cdr(bad, sizeof(bad));
    cr_assert_null(handle);
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, model_free_null) {
    edgefirst_msgs_model_free(NULL);
}

Test(edgefirst_msgs, model_getters_null) {
    cr_assert_eq(edgefirst_msgs_model_get_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_model_get_stamp_nanosec(NULL), 0);
    cr_assert_null(edgefirst_msgs_model_get_frame_id(NULL));
    cr_assert_eq(edgefirst_msgs_model_get_boxes_len(NULL), 0);
    cr_assert_eq(edgefirst_msgs_model_get_masks_len(NULL), 0);
}

// ============================================================================
// ModelInfo Tests (buffer-backed — no encode)
// ============================================================================

Test(edgefirst_msgs, model_info_from_cdr_null) {
    errno = 0;
    edgefirst_msgs_model_info_t *handle = edgefirst_msgs_model_info_from_cdr(NULL, 100);
    cr_assert_null(handle);
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, model_info_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    edgefirst_msgs_model_info_t *handle = edgefirst_msgs_model_info_from_cdr(bad, sizeof(bad));
    cr_assert_null(handle);
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, model_info_free_null) {
    edgefirst_msgs_model_info_free(NULL);
}

Test(edgefirst_msgs, model_info_getters_null) {
    cr_assert_eq(edgefirst_msgs_model_info_get_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_model_info_get_stamp_nanosec(NULL), 0);
    cr_assert_null(edgefirst_msgs_model_info_get_frame_id(NULL));
    cr_assert_null(edgefirst_msgs_model_info_get_model_name(NULL));
    cr_assert_null(edgefirst_msgs_model_info_get_model_type(NULL));
    cr_assert_null(edgefirst_msgs_model_info_get_model_format(NULL));
    cr_assert_eq(edgefirst_msgs_model_info_get_input_type(NULL), 0);
    cr_assert_eq(edgefirst_msgs_model_info_get_output_type(NULL), 0);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_model_info_get_input_dtype(NULL),
                 EDGEFIRST_MSGS_MODEL_INFO_DTYPE_UNKNOWN);
    cr_assert_eq(errno, EINVAL);
    cr_assert_eq(edgefirst_msgs_model_info_get_output_dtype(NULL),
                 EDGEFIRST_MSGS_MODEL_INFO_DTYPE_UNKNOWN);
    cr_assert_not(edgefirst_msgs_model_info_has_dtype_fields(NULL));
    cr_assert_null(edgefirst_msgs_model_info_get_input_shape(NULL, NULL));
    cr_assert_null(edgefirst_msgs_model_info_get_output_shape(NULL, NULL));
    cr_assert_eq(edgefirst_msgs_model_info_get_labels_len(NULL), 0);
    cr_assert_null(edgefirst_msgs_model_info_get_label(NULL, 0));
}

// ============================================================================
// LocalTime Tests (buffer-backed — no encode)
// ============================================================================

Test(edgefirst_msgs, local_time_from_cdr_null) {
    errno = 0;
    edgefirst_msgs_local_time_t *handle = edgefirst_msgs_local_time_from_cdr(NULL, 100);
    cr_assert_null(handle);
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, local_time_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    edgefirst_msgs_local_time_t *handle = edgefirst_msgs_local_time_from_cdr(bad, sizeof(bad));
    cr_assert_null(handle);
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, local_time_free_null) {
    edgefirst_msgs_local_time_free(NULL);
}

Test(edgefirst_msgs, local_time_getters_null) {
    cr_assert_eq(edgefirst_msgs_local_time_get_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_local_time_get_stamp_nanosec(NULL), 0);
    cr_assert_null(edgefirst_msgs_local_time_get_frame_id(NULL));
    cr_assert_eq(edgefirst_msgs_local_time_get_timezone(NULL), 0);
}

// ============================================================================
// Indexed child accessor tests — edgefirst_msgs_detect_get_box
//
// Uses golden CDR from testdata/cdr/edgefirst_msgs/Detect_multi.cdr
// which contains 3 boxes: label="a" score=0.95, label="person" score=0.87,
// label="ab" score=0.50.
// ============================================================================

// Detect_multi.cdr embedded as a literal byte array
static const uint8_t detect_multi_cdr[] = {
    0x00,0x01,0x00,0x00,0xd2,0x02,0x96,0x49,0x15,0xcd,0x5b,0x07,0x0b,0x00,0x00,0x00,
    0x74,0x65,0x73,0x74,0x5f,0x66,0x72,0x61,0x6d,0x65,0x00,0x00,0xd2,0x02,0x96,0x49,
    0x15,0xcd,0x5b,0x07,0x00,0x00,0x00,0x00,0x40,0x42,0x0f,0x00,0x00,0x00,0x00,0x00,
    0x80,0x84,0x1e,0x00,0x03,0x00,0x00,0x00,0xcd,0xcc,0xcc,0x3d,0xcd,0xcc,0x4c,0x3e,
    0x00,0x00,0x00,0x3f,0x9a,0x99,0x19,0x3f,0x02,0x00,0x00,0x00,0x61,0x00,0x00,0x00,
    0x33,0x33,0x73,0x3f,0x00,0x00,0xa0,0x40,0x00,0x00,0x80,0x3f,0x02,0x00,0x00,0x00,
    0x74,0x00,0x00,0x00,0x01,0x00,0x00,0x00,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x9a,0x99,0x99,0x3e,0xcd,0xcc,0xcc,0x3e,0xcd,0xcc,0x4c,0x3e,0x9a,0x99,0x99,0x3e,
    0x07,0x00,0x00,0x00,0x70,0x65,0x72,0x73,0x6f,0x6e,0x00,0x00,0x52,0xb8,0x5e,0x3f,
    0x00,0x00,0x40,0x41,0x00,0x00,0x40,0x40,0x0e,0x00,0x00,0x00,0x74,0x72,0x61,0x63,
    0x6b,0x5f,0x6c,0x6f,0x6e,0x67,0x5f,0x69,0x64,0x00,0x00,0x00,0x0a,0x00,0x00,0x00,
    0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x33,0x33,0x33,0x3f,0xcd,0xcc,0x4c,0x3f,
    0xcd,0xcc,0xcc,0x3d,0xcd,0xcc,0xcc,0x3d,0x03,0x00,0x00,0x00,0x61,0x62,0x00,0x00,
    0x00,0x00,0x00,0x3f,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x04,0x00,0x00,0x00,
    0x61,0x62,0x63,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00
};

Test(edgefirst_msgs, detect_get_box_roundtrip) {
    edgefirst_msgs_detect_t *handle = edgefirst_msgs_detect_from_cdr(detect_multi_cdr, sizeof(detect_multi_cdr));
    cr_assert_not_null(handle);

    uint32_t len = edgefirst_msgs_detect_get_boxes_len(handle);
    cr_assert_eq(len, 3u);

    // Box 0: label="a"
    const edgefirst_msgs_box_t *box0 = edgefirst_msgs_detect_get_box(handle, 0);
    cr_assert_not_null(box0);
    cr_assert_str_eq(edgefirst_msgs_box_get_label(box0), "a");
    cr_assert_str_eq(edgefirst_msgs_box_get_track_id(box0), "t");
    cr_assert_float_eq(edgefirst_msgs_box_get_score(box0), 0.95f, 0.001f);

    // Box 1: label="person"
    const edgefirst_msgs_box_t *box1 = edgefirst_msgs_detect_get_box(handle, 1);
    cr_assert_not_null(box1);
    cr_assert_str_eq(edgefirst_msgs_box_get_label(box1), "person");
    cr_assert_str_eq(edgefirst_msgs_box_get_track_id(box1), "track_long_id");
    cr_assert_eq(edgefirst_msgs_box_get_track_lifetime(box1), 10);

    // Box 2: label="ab"
    const edgefirst_msgs_box_t *box2 = edgefirst_msgs_detect_get_box(handle, 2);
    cr_assert_not_null(box2);
    cr_assert_str_eq(edgefirst_msgs_box_get_label(box2), "ab");
    cr_assert_str_eq(edgefirst_msgs_box_get_track_id(box2), "abc");

    edgefirst_msgs_detect_free(handle);
}

Test(edgefirst_msgs, detect_get_box_null_view) {
    errno = 0;
    const edgefirst_msgs_box_t *box = edgefirst_msgs_detect_get_box(NULL, 0);
    cr_assert_null(box);
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, detect_get_box_out_of_bounds) {
    edgefirst_msgs_detect_t *handle = edgefirst_msgs_detect_from_cdr(detect_multi_cdr, sizeof(detect_multi_cdr));
    cr_assert_not_null(handle);

    uint32_t len = edgefirst_msgs_detect_get_boxes_len(handle);
    errno = 0;
    const edgefirst_msgs_box_t *box = edgefirst_msgs_detect_get_box(handle, len); // one past the end
    cr_assert_null(box);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_detect_free(handle);
}

// ============================================================================
// Indexed child accessor tests — edgefirst_msgs_model_get_box / edgefirst_msgs_model_get_mask
//
// Uses golden CDR from testdata/cdr/edgefirst_msgs/Model.cdr
// which contains 1 box (label="car") and 1 mask (encoding="raw", 8 bytes).
// ============================================================================

// Model.cdr embedded as a literal byte array
static const uint8_t model_cdr[] = {
    0x00,0x01,0x00,0x00,0xd2,0x02,0x96,0x49,0x15,0xcd,0x5b,0x07,0x0b,0x00,0x00,0x00,
    0x74,0x65,0x73,0x74,0x5f,0x66,0x72,0x61,0x6d,0x65,0x00,0x00,0x00,0x00,0x00,0x00,
    0x40,0x42,0x0f,0x00,0x00,0x00,0x00,0x00,0x40,0x4b,0x4c,0x00,0x00,0x00,0x00,0x00,
    0x20,0xa1,0x07,0x00,0x00,0x00,0x00,0x00,0x40,0x0d,0x03,0x00,0x01,0x00,0x00,0x00,
    0x00,0x00,0x00,0x3f,0x00,0x00,0x00,0x3f,0xcd,0xcc,0xcc,0x3d,0xcd,0xcc,0x4c,0x3e,
    0x04,0x00,0x00,0x00,0x63,0x61,0x72,0x00,0x48,0xe1,0x7a,0x3f,0x00,0x00,0x20,0x41,
    0x00,0x00,0xa0,0x40,0x03,0x00,0x00,0x00,0x74,0x31,0x00,0x00,0x05,0x00,0x00,0x00,
    0x5f,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x00,0x00,0x02,0x00,0x00,0x00,
    0x04,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x08,0x00,0x00,0x00,0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x01
};

Test(edgefirst_msgs, model_get_box_roundtrip) {
    edgefirst_msgs_model_t *handle = edgefirst_msgs_model_from_cdr(model_cdr, sizeof(model_cdr));
    cr_assert_not_null(handle);

    uint32_t boxes_len = edgefirst_msgs_model_get_boxes_len(handle);
    cr_assert_eq(boxes_len, 1u);

    const edgefirst_msgs_box_t *box0 = edgefirst_msgs_model_get_box(handle, 0);
    cr_assert_not_null(box0);
    cr_assert_str_eq(edgefirst_msgs_box_get_label(box0), "car");
    cr_assert_float_eq(edgefirst_msgs_box_get_score(box0), 0.98f, 0.001f);

    edgefirst_msgs_model_free(handle);
}

Test(edgefirst_msgs, model_get_box_null_view) {
    errno = 0;
    const edgefirst_msgs_box_t *box = edgefirst_msgs_model_get_box(NULL, 0);
    cr_assert_null(box);
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, model_get_box_out_of_bounds) {
    edgefirst_msgs_model_t *handle = edgefirst_msgs_model_from_cdr(model_cdr, sizeof(model_cdr));
    cr_assert_not_null(handle);

    uint32_t len = edgefirst_msgs_model_get_boxes_len(handle);
    errno = 0;
    const edgefirst_msgs_box_t *box = edgefirst_msgs_model_get_box(handle, len);
    cr_assert_null(box);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_model_free(handle);
}

Test(edgefirst_msgs, model_get_mask_roundtrip) {
    edgefirst_msgs_model_t *handle = edgefirst_msgs_model_from_cdr(model_cdr, sizeof(model_cdr));
    cr_assert_not_null(handle);

    uint32_t masks_len = edgefirst_msgs_model_get_masks_len(handle);
    cr_assert_eq(masks_len, 1u);

    const edgefirst_msgs_mask_t *mask0 = edgefirst_msgs_model_get_mask(handle, 0);
    cr_assert_not_null(mask0);
    cr_assert_eq(edgefirst_msgs_mask_get_height(mask0), 2u);
    cr_assert_eq(edgefirst_msgs_mask_get_width(mask0), 4u);
    cr_assert_eq(edgefirst_msgs_mask_get_boxed(mask0), true);
    size_t data_len = 0;
    const uint8_t *data = edgefirst_msgs_mask_get_data(mask0, &data_len);
    cr_assert_not_null(data);
    cr_assert_eq(data_len, 8u);

    edgefirst_msgs_model_free(handle);
}

Test(edgefirst_msgs, model_get_mask_null_view) {
    errno = 0;
    const edgefirst_msgs_mask_t *mask = edgefirst_msgs_model_get_mask(NULL, 0);
    cr_assert_null(mask);
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, model_get_mask_out_of_bounds) {
    edgefirst_msgs_model_t *handle = edgefirst_msgs_model_from_cdr(model_cdr, sizeof(model_cdr));
    cr_assert_not_null(handle);

    uint32_t len = edgefirst_msgs_model_get_masks_len(handle);
    errno = 0;
    const edgefirst_msgs_mask_t *mask = edgefirst_msgs_model_get_mask(handle, len);
    cr_assert_null(mask);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_model_free(handle);
}

// ============================================================================
// Defensive ownership tag: edgefirst_msgs_box_free / edgefirst_msgs_mask_free on parent-borrowed
// handles must safely no-op and set errno=EINVAL instead of corrupting the
// parent's internal child vector. Hardening added in response to PR #15
// review comments 7 and 8 (Copilot code review).
// ============================================================================

Test(memory_safety, edgefirst_msgs_box_free_rejects_parent_borrowed) {
    // Decode a Detect and obtain a parent-borrowed child box pointer.
    edgefirst_msgs_detect_t *parent = edgefirst_msgs_detect_from_cdr(detect_multi_cdr,
                                                sizeof(detect_multi_cdr));
    cr_assert_not_null(parent);

    const edgefirst_msgs_box_t *borrowed = edgefirst_msgs_detect_get_box(parent, 0);
    cr_assert_not_null(borrowed);
    cr_assert_str_eq(edgefirst_msgs_box_get_label(borrowed), "a");

    // Mistakenly cast away const and call edgefirst_msgs_box_free. The defensive
    // ownership tag must detect this, set errno=EINVAL, and NOT free
    // the pointer (which would corrupt the parent's child_boxes Vec).
    errno = 0;
    edgefirst_msgs_box_free((edgefirst_msgs_box_t *) borrowed);
    cr_assert_eq(errno, EINVAL,
                 "edgefirst_msgs_box_free on a parent-borrowed handle must set errno=EINVAL");

    // The parent must still be intact — re-fetching the same child returns
    // the same valid pointer with intact fields.
    const edgefirst_msgs_box_t *again = edgefirst_msgs_detect_get_box(parent, 0);
    cr_assert_not_null(again);
    cr_assert_eq(again, borrowed, "parent-borrowed pointer must be stable");
    cr_assert_str_eq(edgefirst_msgs_box_get_label(again), "a");

    // Parent free still works and releases all child storage cleanly.
    edgefirst_msgs_detect_free(parent);
}

Test(memory_safety, edgefirst_msgs_box_free_still_frees_standalone) {
    // Positive control: edgefirst_msgs_box_free on a edgefirst_msgs_box_from_cdr result still
    // works exactly as before (the owned flag is true for standalone
    // handles). This ensures the hardening did not break the happy path.
    edgefirst_msgs_box_t *owned = edgefirst_msgs_box_from_cdr(box_cdr, sizeof(box_cdr));
    cr_assert_not_null(owned);

    errno = 0;
    edgefirst_msgs_box_free(owned);
    // No errno expected on success — we can't read `owned` here (freed),
    // but the test passing under ASan proves there was no double-free.
    cr_assert_eq(errno, 0,
                 "edgefirst_msgs_box_free on a standalone handle must not set errno");
}

Test(memory_safety, edgefirst_msgs_mask_free_rejects_parent_borrowed) {
    // Decode a Model and obtain a parent-borrowed child mask pointer.
    edgefirst_msgs_model_t *parent = edgefirst_msgs_model_from_cdr(model_cdr, sizeof(model_cdr));
    cr_assert_not_null(parent);

    const edgefirst_msgs_mask_t *borrowed = edgefirst_msgs_model_get_mask(parent, 0);
    cr_assert_not_null(borrowed);
    cr_assert_eq(edgefirst_msgs_mask_get_height(borrowed), 2u);

    // Mistakenly cast away const and call edgefirst_msgs_mask_free. Must no-op and
    // set errno=EINVAL.
    errno = 0;
    edgefirst_msgs_mask_free((edgefirst_msgs_mask_t *) borrowed);
    cr_assert_eq(errno, EINVAL,
                 "edgefirst_msgs_mask_free on a parent-borrowed handle must set errno=EINVAL");

    // Parent is still intact.
    const edgefirst_msgs_mask_t *again = edgefirst_msgs_model_get_mask(parent, 0);
    cr_assert_not_null(again);
    cr_assert_eq(again, borrowed);
    cr_assert_eq(edgefirst_msgs_mask_get_height(again), 2u);

    edgefirst_msgs_model_free(parent);
}

Test(memory_safety, edgefirst_msgs_mask_free_still_frees_standalone) {
    // Positive control: verify a standalone mask decoded from a
    // freshly-encoded CDR buffer is still correctly freed.
    uint8_t *bytes = NULL;
    size_t   len = 0;
    uint8_t  mdata[] = {1, 2, 3, 4, 5, 6, 7, 8};
    int rc = build_mask(&bytes, &len, 2u, 4u, (uint32_t)sizeof(mdata),
                        "mono8", mdata, sizeof(mdata), true);
    cr_assert_eq(rc, 0);
    cr_assert_not_null(bytes);

    edgefirst_msgs_mask_t *owned = edgefirst_msgs_mask_from_cdr(bytes, len);
    cr_assert_not_null(owned);

    errno = 0;
    edgefirst_msgs_mask_free(owned);
    cr_assert_eq(errno, 0);

    edgefirst_schemas_bytes_free(bytes, len);
}

// ============================================================================
// Regression test for NULL-view out_len initialization (commits 3a14cbe, 991903f)
//
// Task #43: Verify that blob getters and as_cdr functions explicitly write 0 to
// *out_len when the view is NULL, preventing uninitialized memory reads.
// This test uses sentinel values (0xDEADBEEF) pre-assigned to out_len to catch
// any code path that leaves out_len untouched.
// ============================================================================

Test(memory_safety, blob_getters_null_view_initializes_out_len) {
    size_t out_len;
    const uint8_t *data_ptr;

    // ========================================================================
    // Test representative blob getters (commit 3a14cbe fixes)
    // ========================================================================

    // sensor_msgs_image_get_data: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    data_ptr = sensor_msgs_image_get_data(NULL, &out_len);
    cr_assert_null(data_ptr, "sensor_msgs_image_get_data should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "sensor_msgs_image_get_data must initialize out_len to 0 on NULL view");

    // sensor_msgs_compressed_image_get_data: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    data_ptr = sensor_msgs_compressed_image_get_data(NULL, &out_len);
    cr_assert_null(data_ptr, "sensor_msgs_compressed_image_get_data should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "sensor_msgs_compressed_image_get_data must initialize out_len to 0 on NULL view");

    // foxglove_msgs_compressed_video_get_data: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    data_ptr = foxglove_msgs_compressed_video_get_data(NULL, &out_len);
    cr_assert_null(data_ptr, "foxglove_msgs_compressed_video_get_data should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "foxglove_msgs_compressed_video_get_data must initialize out_len to 0 on NULL view");

    // edgefirst_msgs_mask_get_data: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    data_ptr = edgefirst_msgs_mask_get_data(NULL, &out_len);
    cr_assert_null(data_ptr, "edgefirst_msgs_mask_get_data should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "edgefirst_msgs_mask_get_data must initialize out_len to 0 on NULL view");

    // edgefirst_msgs_radar_cube_get_cube_raw: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    data_ptr = edgefirst_msgs_radar_cube_get_cube_raw(NULL, &out_len);
    cr_assert_null(data_ptr, "edgefirst_msgs_radar_cube_get_cube_raw should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "edgefirst_msgs_radar_cube_get_cube_raw must initialize out_len to 0 on NULL view");

    // sensor_msgs_point_cloud2_get_data: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    data_ptr = sensor_msgs_point_cloud2_get_data(NULL, &out_len);
    cr_assert_null(data_ptr, "sensor_msgs_point_cloud2_get_data should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "sensor_msgs_point_cloud2_get_data must initialize out_len to 0 on NULL view");

    // edgefirst_msgs_model_info_get_input_shape: NULL view must initialize out_len to 0
    // Note: returns *const u32, but uses same out_len mechanism
    out_len = 0xDEADBEEF;
    const uint32_t *shape_ptr = edgefirst_msgs_model_info_get_input_shape(NULL, &out_len);
    cr_assert_null(shape_ptr, "edgefirst_msgs_model_info_get_input_shape should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "edgefirst_msgs_model_info_get_input_shape must initialize out_len to 0 on NULL view");

    // edgefirst_msgs_model_info_get_output_shape: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    shape_ptr = edgefirst_msgs_model_info_get_output_shape(NULL, &out_len);
    cr_assert_null(shape_ptr, "edgefirst_msgs_model_info_get_output_shape should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "edgefirst_msgs_model_info_get_output_shape must initialize out_len to 0 on NULL view");

    // ========================================================================
    // Test representative macro-generated as_cdr functions (commit 991903f fixes)
    // The impl_as_cdr! macro expands 15 times; we test a representative subset
    // ========================================================================

    // std_msgs_header_as_cdr: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    data_ptr = std_msgs_header_as_cdr(NULL, &out_len);
    cr_assert_null(data_ptr, "std_msgs_header_as_cdr should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "std_msgs_header_as_cdr must initialize out_len to 0 on NULL view");

    // sensor_msgs_image_as_cdr: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    data_ptr = sensor_msgs_image_as_cdr(NULL, &out_len);
    cr_assert_null(data_ptr, "sensor_msgs_image_as_cdr should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "sensor_msgs_image_as_cdr must initialize out_len to 0 on NULL view");

    // sensor_msgs_compressed_image_as_cdr: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    data_ptr = sensor_msgs_compressed_image_as_cdr(NULL, &out_len);
    cr_assert_null(data_ptr, "sensor_msgs_compressed_image_as_cdr should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "sensor_msgs_compressed_image_as_cdr must initialize out_len to 0 on NULL view");

    // sensor_msgs_point_cloud2_as_cdr: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    data_ptr = sensor_msgs_point_cloud2_as_cdr(NULL, &out_len);
    cr_assert_null(data_ptr, "sensor_msgs_point_cloud2_as_cdr should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "sensor_msgs_point_cloud2_as_cdr must initialize out_len to 0 on NULL view");

    // sensor_msgs_imu_as_cdr: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    data_ptr = sensor_msgs_imu_as_cdr(NULL, &out_len);
    cr_assert_null(data_ptr, "sensor_msgs_imu_as_cdr should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "sensor_msgs_imu_as_cdr must initialize out_len to 0 on NULL view");

    // edgefirst_msgs_radar_cube_as_cdr: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    data_ptr = edgefirst_msgs_radar_cube_as_cdr(NULL, &out_len);
    cr_assert_null(data_ptr, "edgefirst_msgs_radar_cube_as_cdr should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "edgefirst_msgs_radar_cube_as_cdr must initialize out_len to 0 on NULL view");

    // edgefirst_msgs_track_as_cdr: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    data_ptr = edgefirst_msgs_track_as_cdr(NULL, &out_len);
    cr_assert_null(data_ptr, "edgefirst_msgs_track_as_cdr should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "edgefirst_msgs_track_as_cdr must initialize out_len to 0 on NULL view");

    // edgefirst_msgs_local_time_as_cdr: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    data_ptr = edgefirst_msgs_local_time_as_cdr(NULL, &out_len);
    cr_assert_null(data_ptr, "edgefirst_msgs_local_time_as_cdr should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "edgefirst_msgs_local_time_as_cdr must initialize out_len to 0 on NULL view");

    // ========================================================================
    // Test manually-written as_cdr functions (also fixed in commit 3a14cbe)
    // ========================================================================

    // edgefirst_msgs_detect_as_cdr: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    data_ptr = edgefirst_msgs_detect_as_cdr(NULL, &out_len);
    cr_assert_null(data_ptr, "edgefirst_msgs_detect_as_cdr should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "edgefirst_msgs_detect_as_cdr must initialize out_len to 0 on NULL view");

    // edgefirst_msgs_model_as_cdr: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    data_ptr = edgefirst_msgs_model_as_cdr(NULL, &out_len);
    cr_assert_null(data_ptr, "edgefirst_msgs_model_as_cdr should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "edgefirst_msgs_model_as_cdr must initialize out_len to 0 on NULL view");

    // ========================================================================
    // Test radar layout getter (commit 991903f fix)
    // ========================================================================

    // edgefirst_msgs_radar_cube_get_layout: NULL view must initialize out_len to 0
    out_len = 0xDEADBEEF;
    const uint8_t *layout_ptr = edgefirst_msgs_radar_cube_get_layout(NULL, &out_len);
    cr_assert_null(layout_ptr, "edgefirst_msgs_radar_cube_get_layout should return NULL for NULL view");
    cr_assert_eq(out_len, 0, "edgefirst_msgs_radar_cube_get_layout must initialize out_len to 0 on NULL view");
}

Test(edgefirst_msgs, model_info_dtype_from_golden_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ModelInfo_labels.cdr", &len);
    cr_assert_not_null(b, "failed to load ModelInfo_labels fixture");
    edgefirst_msgs_model_info_t *v = edgefirst_msgs_model_info_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert(edgefirst_msgs_model_info_has_dtype_fields(v));
    cr_assert_eq(edgefirst_msgs_model_info_get_input_dtype(v), EDGEFIRST_MSGS_MODEL_INFO_DTYPE_U8);
    cr_assert_eq(edgefirst_msgs_model_info_get_output_dtype(v), EDGEFIRST_MSGS_MODEL_INFO_DTYPE_F16);
    edgefirst_msgs_model_info_free(v);
    free(b);
}

Test(edgefirst_msgs, model_info_dtype_from_legacy_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ModelInfo_legacy.cdr", &len);
    cr_assert_not_null(b, "failed to load ModelInfo_legacy fixture");
    edgefirst_msgs_model_info_t *v = edgefirst_msgs_model_info_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_not(edgefirst_msgs_model_info_has_dtype_fields(v));
    cr_assert_eq(edgefirst_msgs_model_info_get_input_dtype(v), EDGEFIRST_MSGS_MODEL_INFO_DTYPE_U8);
    cr_assert_eq(edgefirst_msgs_model_info_get_output_dtype(v), EDGEFIRST_MSGS_MODEL_INFO_DTYPE_F32);
    cr_assert_str_eq(edgefirst_msgs_model_info_get_model_name(v), "yolov8n");
    edgefirst_msgs_model_info_free(v);
    free(b);
}

/* One byte after model_name is a truncated current-layout message. */
Test(edgefirst_msgs, model_info_truncated_dtype_fields_rejected) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ModelInfo_legacy.cdr", &len);
    cr_assert_not_null(b, "failed to load ModelInfo_legacy fixture");
    uint8_t *t = realloc(b, len + 1);
    cr_assert_not_null(t);
    t[len] = EDGEFIRST_MSGS_MODEL_INFO_DTYPE_I8;
    errno = 0;
    cr_assert_null(edgefirst_msgs_model_info_from_cdr(t, len + 1));
    cr_assert_eq(errno, EBADMSG);
    free(t);
}

Test(edgefirst_msgs, model_info_builder_dtype_round_trip) {
    edgefirst_msgs_model_info_builder_t *b = edgefirst_msgs_model_info_builder_new();
    cr_assert_not_null(b);
    edgefirst_msgs_model_info_builder_set_input_dtype(b, EDGEFIRST_MSGS_MODEL_INFO_DTYPE_I8);
    edgefirst_msgs_model_info_builder_set_output_dtype(b, EDGEFIRST_MSGS_MODEL_INFO_DTYPE_F32);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_model_info_builder_build(b, &bytes, &len), 0);
    edgefirst_msgs_model_info_builder_free(b);

    cr_assert_eq(edgefirst_msgs_model_info_set_output_dtype(bytes, len,
                                                            EDGEFIRST_MSGS_MODEL_INFO_DTYPE_U16), 0);
    edgefirst_msgs_model_info_t *v = edgefirst_msgs_model_info_from_cdr(bytes, len);
    cr_assert_not_null(v);
    cr_assert(edgefirst_msgs_model_info_has_dtype_fields(v));
    cr_assert_eq(edgefirst_msgs_model_info_get_input_dtype(v), EDGEFIRST_MSGS_MODEL_INFO_DTYPE_I8);
    cr_assert_eq(edgefirst_msgs_model_info_get_output_dtype(v), EDGEFIRST_MSGS_MODEL_INFO_DTYPE_U16);
    edgefirst_msgs_model_info_free(v);
    edgefirst_schemas_bytes_free(bytes, len);
}

// ============================================================================
// Vibration Tests (TOP2-770)
// ============================================================================

Test(edgefirst_msgs, vibration_from_golden_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Vibration.cdr", &len);
    cr_assert_not_null(b, "failed to load Vibration fixture");
    edgefirst_msgs_vibration_t *v = edgefirst_msgs_vibration_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_str_eq(edgefirst_msgs_vibration_get_frame_id(v), "test_frame");
    cr_assert_eq(edgefirst_msgs_vibration_get_measurement_type(v),
                 ROS_VIBRATION_MEASUREMENT_RMS);
    cr_assert_eq(edgefirst_msgs_vibration_get_unit(v), ROS_VIBRATION_UNIT_ACCEL_M_PER_S2);
    cr_assert_float_eq(edgefirst_msgs_vibration_get_band_lower_hz(v), 10.0f, 1e-5);
    cr_assert_float_eq(edgefirst_msgs_vibration_get_band_upper_hz(v), 1000.0f, 1e-5);
    double x = 0, y = 0, z = 0;
    edgefirst_msgs_vibration_get_vibration(v, &x, &y, &z);
    cr_assert_float_eq(x, 0.42, 1e-12);
    cr_assert_float_eq(y, 0.51, 1e-12);
    cr_assert_float_eq(z, 0.37, 1e-12);
    cr_assert_eq(edgefirst_msgs_vibration_get_clipping_len(v), 3);
    uint32_t cl[4] = {0};
    uint32_t n = edgefirst_msgs_vibration_get_clipping(v, cl, 4);
    cr_assert_eq(n, 3);
    cr_assert_eq(cl[0], 3);
    cr_assert_eq(cl[1], 1);
    cr_assert_eq(cl[2], 0);
    edgefirst_msgs_vibration_free(v);
    free(b);
}

Test(edgefirst_msgs, vibration_from_cdr_null) {
    errno = 0;
    cr_assert_null(edgefirst_msgs_vibration_from_cdr(NULL, 100));
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, vibration_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    cr_assert_null(edgefirst_msgs_vibration_from_cdr(bad, sizeof(bad)));
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, vibration_free_null) {
    edgefirst_msgs_vibration_free(NULL);
}

Test(edgefirst_msgs, vibration_getters_null) {
    cr_assert_eq(edgefirst_msgs_vibration_get_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_vibration_get_unit(NULL), 0);
    cr_assert_eq(edgefirst_msgs_vibration_get_clipping_len(NULL), 0);
    cr_assert_eq(edgefirst_msgs_vibration_get_clipping(NULL, NULL, 0), 0);
    cr_assert_null(edgefirst_msgs_vibration_get_frame_id(NULL));
    edgefirst_msgs_vibration_get_vibration(NULL, NULL, NULL, NULL);
}

// ============================================================================
// CostmapStatus Tests
// ============================================================================

static edgefirst_msgs_costmap_status_builder_t *costmap_status_golden_builder(void) {
    edgefirst_msgs_costmap_status_builder_t *b = edgefirst_msgs_costmap_status_builder_new();
    if (!b) return NULL;
    edgefirst_msgs_costmap_status_builder_set_stamp(b, 1234567890, 123456789);
    if (edgefirst_msgs_costmap_status_builder_set_frame_id(b, "test_frame") != 0) {
        edgefirst_msgs_costmap_status_builder_free(b);
        return NULL;
    }
    edgefirst_msgs_costmap_status_builder_set_reset_stamp(b, 1234567000, 500);
    edgefirst_msgs_costmap_status_builder_set_scans_processed(b, 1200);
    edgefirst_msgs_costmap_status_builder_set_scans_skipped(b, 7);
    edgefirst_msgs_costmap_status_builder_set_scans_dropped(b, 3);
    edgefirst_msgs_costmap_status_builder_set_class_misses(b, 11);
    edgefirst_msgs_costmap_status_builder_set_conflicts(b, 42);
    edgefirst_msgs_costmap_status_builder_set_flags(
        b, EDGEFIRST_MSGS_COSTMAP_STATUS_FLAG_POSE_EXTRAPOLATED |
               EDGEFIRST_MSGS_COSTMAP_STATUS_FLAG_CLASS_MISS);
    edgefirst_msgs_costmap_status_builder_set_trusted_range(b, 5.5f);
    edgefirst_msgs_costmap_status_builder_set_pose_source(b, EDGEFIRST_MSGS_COSTMAP_STATUS_POSE_SOURCE_STATIC);
    edgefirst_msgs_costmap_status_builder_set_source_mode(b, EDGEFIRST_MSGS_COSTMAP_STATUS_SOURCE_LIDAR_CAMERA);
    edgefirst_msgs_costmap_status_builder_set_lidar_health(b, EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_OK);
    edgefirst_msgs_costmap_status_builder_set_camera_health(b, EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_STALE);
    edgefirst_msgs_costmap_status_builder_set_imu_health(b, EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_MISSING);
    return b;
}

Test(edgefirst_msgs, costmap_status_constants) {
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_FLAG_POSE_EXTRAPOLATED, 1u);
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_FLAG_SINGLE_SCAN, 2u);
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_FLAG_CLASS_MISS, 4u);
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_FLAG_OBSTRUCTED, 8u);
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_POSE_SOURCE_UNKNOWN, 0);
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_POSE_SOURCE_ODOMETRY, 1);
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_POSE_SOURCE_EXTERNAL, 2);
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_POSE_SOURCE_STATIC, 3);
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_POSE_SOURCE_NONE, 4);
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_SOURCE_UNKNOWN, 0);
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_SOURCE_LIDAR_CAMERA, 1);
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_SOURCE_LIDAR, 2);
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_SOURCE_CAMERA, 3);
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_SOURCE_NONE, 4);
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_UNKNOWN, 0);
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_OK, 1);
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_STALE, 2);
    cr_assert_eq(EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_MISSING, 3);
}

Test(edgefirst_msgs, costmap_status_from_golden_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/CostmapStatus.cdr", &len);
    cr_assert_not_null(b, "failed to load CostmapStatus fixture");
    edgefirst_msgs_costmap_status_t *v = edgefirst_msgs_costmap_status_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_stamp_sec(v), 1234567890);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_stamp_nanosec(v), 123456789u);
    cr_assert_str_eq(edgefirst_msgs_costmap_status_get_frame_id(v), "test_frame");
    cr_assert_eq(edgefirst_msgs_costmap_status_get_reset_stamp_sec(v), 1234567000);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_reset_stamp_nanosec(v), 500u);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_scans_processed(v), 1200u);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_scans_skipped(v), 7u);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_scans_dropped(v), 3u);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_class_misses(v), 11u);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_conflicts(v), 42u);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_flags(v), 5u);
    cr_assert_float_eq(edgefirst_msgs_costmap_status_get_trusted_range(v), 5.5f, 1e-6);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_pose_source(v), 3);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_source_mode(v), 1);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_lidar_health(v), 1);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_camera_health(v), 2);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_imu_health(v), 3);
    size_t cdr_len = 0;
    const uint8_t *cdr = edgefirst_msgs_costmap_status_as_cdr(v, &cdr_len);
    cr_assert_eq(cdr, b);
    cr_assert_eq(cdr_len, len);
    edgefirst_msgs_costmap_status_free(v);
    free(b);
}

Test(edgefirst_msgs, costmap_status_builder_build_matches_golden) {
    size_t golden_len = 0;
    uint8_t *golden = load_fixture("testdata/cdr/edgefirst_msgs/CostmapStatus.cdr", &golden_len);
    cr_assert_not_null(golden);
    edgefirst_msgs_costmap_status_builder_t *b = costmap_status_golden_builder();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_build(b, &bytes, &len), 0);
    cr_assert_eq(len, golden_len);
    cr_assert_eq(memcmp(bytes, golden, len), 0);
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_costmap_status_builder_free(b);
    free(golden);
}

Test(edgefirst_msgs, costmap_status_builder_encode_into_matches_golden) {
    size_t golden_len = 0;
    uint8_t *golden = load_fixture("testdata/cdr/edgefirst_msgs/CostmapStatus.cdr", &golden_len);
    cr_assert_not_null(golden);
    edgefirst_msgs_costmap_status_builder_t *b = costmap_status_golden_builder();
    cr_assert_not_null(b);
    uint8_t buf[256];
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_encode_into(b, buf, sizeof(buf), &len), 0);
    cr_assert_eq(len, golden_len);
    cr_assert_eq(memcmp(buf, golden, len), 0);

    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_encode_into(b, buf, golden_len - 1, &len), -1);
    cr_assert_eq(errno, ENOBUFS);

    edgefirst_msgs_costmap_status_builder_free(b);
    free(golden);
}

Test(edgefirst_msgs, costmap_status_builder_defaults) {
    edgefirst_msgs_costmap_status_builder_t *b = edgefirst_msgs_costmap_status_builder_new();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_build(b, &bytes, &len), 0);
    edgefirst_msgs_costmap_status_t *v = edgefirst_msgs_costmap_status_from_cdr(bytes, len);
    cr_assert_not_null(v);
    cr_assert_str_eq(edgefirst_msgs_costmap_status_get_frame_id(v), "");
    cr_assert_eq(edgefirst_msgs_costmap_status_get_scans_processed(v), 0u);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_flags(v), 0u);
    cr_assert(isnan(edgefirst_msgs_costmap_status_get_trusted_range(v)));
    cr_assert_eq(edgefirst_msgs_costmap_status_get_pose_source(v),
                 EDGEFIRST_MSGS_COSTMAP_STATUS_POSE_SOURCE_UNKNOWN);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_imu_health(v),
                 EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_UNKNOWN);
    edgefirst_msgs_costmap_status_free(v);
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_costmap_status_builder_free(b);
}

Test(edgefirst_msgs, costmap_status_builder_null_args) {
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_set_frame_id(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_costmap_status_builder_t *b = edgefirst_msgs_costmap_status_builder_new();
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_set_frame_id(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t *bytes = NULL;
    size_t len = 0;
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_build(NULL, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_build(b, NULL, &len), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t buf[128];
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_encode_into(NULL, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_encode_into(b, NULL, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_encode_into(b, buf, sizeof(buf), NULL), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_costmap_status_builder_set_stamp(NULL, 1, 2);
    edgefirst_msgs_costmap_status_builder_set_reset_stamp(NULL, 1, 2);
    edgefirst_msgs_costmap_status_builder_set_scans_processed(NULL, 1);
    edgefirst_msgs_costmap_status_builder_set_trusted_range(NULL, 1.0f);
    edgefirst_msgs_costmap_status_builder_set_imu_health(NULL, 1);
    edgefirst_msgs_costmap_status_builder_free(NULL);
    edgefirst_msgs_costmap_status_builder_free(b);
}

Test(edgefirst_msgs, costmap_status_in_place_setters) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/CostmapStatus.cdr", &len);
    cr_assert_not_null(b);
    cr_assert_eq(edgefirst_msgs_costmap_status_set_stamp(b, len, 10, 20), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_set_reset_stamp(b, len, 30, 40), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_set_scans_processed(b, len, 101), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_set_scans_skipped(b, len, 102), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_set_scans_dropped(b, len, 103), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_set_class_misses(b, len, 104), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_set_conflicts(b, len, 105), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_set_flags(
                     b, len, EDGEFIRST_MSGS_COSTMAP_STATUS_FLAG_SINGLE_SCAN), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_set_trusted_range(b, len, 12.25f), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_set_pose_source(
                     b, len, EDGEFIRST_MSGS_COSTMAP_STATUS_POSE_SOURCE_NONE), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_set_source_mode(
                     b, len, EDGEFIRST_MSGS_COSTMAP_STATUS_SOURCE_CAMERA), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_set_lidar_health(
                     b, len, EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_MISSING), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_set_camera_health(
                     b, len, EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_OK), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_set_imu_health(
                     b, len, EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_STALE), 0);

    edgefirst_msgs_costmap_status_t *v = edgefirst_msgs_costmap_status_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_stamp_sec(v), 10);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_stamp_nanosec(v), 20u);
    cr_assert_str_eq(edgefirst_msgs_costmap_status_get_frame_id(v), "test_frame");
    cr_assert_eq(edgefirst_msgs_costmap_status_get_reset_stamp_sec(v), 30);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_reset_stamp_nanosec(v), 40u);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_scans_processed(v), 101u);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_scans_skipped(v), 102u);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_scans_dropped(v), 103u);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_class_misses(v), 104u);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_conflicts(v), 105u);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_flags(v), EDGEFIRST_MSGS_COSTMAP_STATUS_FLAG_SINGLE_SCAN);
    cr_assert_float_eq(edgefirst_msgs_costmap_status_get_trusted_range(v), 12.25f, 1e-6);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_pose_source(v), EDGEFIRST_MSGS_COSTMAP_STATUS_POSE_SOURCE_NONE);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_source_mode(v), EDGEFIRST_MSGS_COSTMAP_STATUS_SOURCE_CAMERA);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_lidar_health(v), EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_MISSING);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_camera_health(v), EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_OK);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_imu_health(v), EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_STALE);
    edgefirst_msgs_costmap_status_free(v);
    free(b);
}

Test(edgefirst_msgs, costmap_status_in_place_setter_errors) {
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_set_stamp(NULL, 0, 1, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_set_reset_stamp(NULL, 0, 1, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_set_trusted_range(NULL, 0, 1.0f), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_set_imu_health(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);

    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/CostmapStatus.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_set_flags(b, len - 1, 1), -1);
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, costmap_status_from_cdr_null) {
    errno = 0;
    cr_assert_null(edgefirst_msgs_costmap_status_from_cdr(NULL, 100));
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, costmap_status_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    cr_assert_null(edgefirst_msgs_costmap_status_from_cdr(bad, sizeof(bad)));
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, costmap_status_from_cdr_truncated) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/CostmapStatus.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_null(edgefirst_msgs_costmap_status_from_cdr(b, len - 1));
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, costmap_status_free_null) {
    edgefirst_msgs_costmap_status_free(NULL);
}

Test(edgefirst_msgs, costmap_status_getters_null) {
    cr_assert_eq(edgefirst_msgs_costmap_status_get_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_stamp_nanosec(NULL), 0u);
    cr_assert_null(edgefirst_msgs_costmap_status_get_frame_id(NULL));
    cr_assert_eq(edgefirst_msgs_costmap_status_get_reset_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_reset_stamp_nanosec(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_scans_processed(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_flags(NULL), 0u);
    cr_assert_float_eq(edgefirst_msgs_costmap_status_get_trusted_range(NULL), 0.0f, 0.0);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_imu_health(NULL), 0);
    size_t out_len = 99;
    cr_assert_null(edgefirst_msgs_costmap_status_as_cdr(NULL, &out_len));
    cr_assert_eq(out_len, 0u);
}

// ============================================================================
// PlannerStatus Tests
// ============================================================================

static edgefirst_msgs_planner_status_builder_t *planner_status_golden_builder(void) {
    edgefirst_msgs_planner_status_builder_t *b = edgefirst_msgs_planner_status_builder_new();
    if (!b) return NULL;
    edgefirst_msgs_planner_status_builder_set_stamp(b, 1234567890, 123456789);
    if (edgefirst_msgs_planner_status_builder_set_frame_id(b, "test_frame") != 0) {
        edgefirst_msgs_planner_status_builder_free(b);
        return NULL;
    }
    edgefirst_msgs_planner_status_builder_set_reset_stamp(b, 1234567000, 500);
    edgefirst_msgs_planner_status_builder_set_plans(b, 345);
    edgefirst_msgs_planner_status_builder_set_failed_checks(b, 12);
    edgefirst_msgs_planner_status_builder_set_inputs_skipped(b, 4);
    edgefirst_msgs_planner_status_builder_set_known_free_length(b, 3.25f);
    edgefirst_msgs_planner_status_builder_set_speed_limit(b, 0.75f);
    edgefirst_msgs_planner_status_builder_set_time_to_collision(b, 2.5f);
    edgefirst_msgs_planner_status_builder_set_state(b, EDGEFIRST_MSGS_PLANNER_STATUS_STATE_REPLANNING);
    edgefirst_msgs_planner_status_builder_set_speed_limit_term(
        b, EDGEFIRST_MSGS_PLANNER_STATUS_TERM_TIME_TO_COLLISION);
    return b;
}

Test(edgefirst_msgs, planner_status_constants) {
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_STATE_UNKNOWN, 0);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_STATE_NO_GOAL, 1);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_STATE_PLANNING, 2);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_STATE_FOLLOWING, 3);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_STATE_REPLANNING, 4);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_STATE_NO_PATH, 5);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_STATE_GOAL_BLOCKED, 6);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_TERM_NONE, 0);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_TERM_STOPPING_DISTANCE, 1);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_TERM_TIME_TO_COLLISION, 2);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_TERM_CLEARANCE, 3);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_TERM_CURVATURE, 4);
}

Test(edgefirst_msgs, planner_status_from_golden_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus.cdr", &len);
    cr_assert_not_null(b, "failed to load PlannerStatus fixture");
    edgefirst_msgs_planner_status_t *v = edgefirst_msgs_planner_status_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_planner_status_get_stamp_sec(v), 1234567890);
    cr_assert_eq(edgefirst_msgs_planner_status_get_stamp_nanosec(v), 123456789u);
    cr_assert_str_eq(edgefirst_msgs_planner_status_get_frame_id(v), "test_frame");
    cr_assert_eq(edgefirst_msgs_planner_status_get_reset_stamp_sec(v), 1234567000);
    cr_assert_eq(edgefirst_msgs_planner_status_get_reset_stamp_nanosec(v), 500u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_plans(v), 345u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_failed_checks(v), 12u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_inputs_skipped(v), 4u);
    cr_assert_float_eq(edgefirst_msgs_planner_status_get_known_free_length(v), 3.25f, 1e-6);
    cr_assert_float_eq(edgefirst_msgs_planner_status_get_speed_limit(v), 0.75f, 1e-6);
    cr_assert_float_eq(edgefirst_msgs_planner_status_get_time_to_collision(v), 2.5f, 1e-6);
    cr_assert_eq(edgefirst_msgs_planner_status_get_state(v), 4);
    cr_assert_eq(edgefirst_msgs_planner_status_get_speed_limit_term(v), 2);
    size_t cdr_len = 0;
    const uint8_t *cdr = edgefirst_msgs_planner_status_as_cdr(v, &cdr_len);
    cr_assert_eq(cdr, b);
    cr_assert_eq(cdr_len, len);
    edgefirst_msgs_planner_status_free(v);
    free(b);
}

Test(edgefirst_msgs, planner_status_builder_build_matches_golden) {
    size_t golden_len = 0;
    uint8_t *golden = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus.cdr", &golden_len);
    cr_assert_not_null(golden);
    edgefirst_msgs_planner_status_builder_t *b = planner_status_golden_builder();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_build(b, &bytes, &len), 0);
    cr_assert_eq(len, golden_len);
    cr_assert_eq(memcmp(bytes, golden, len), 0);
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_planner_status_builder_free(b);
    free(golden);
}

Test(edgefirst_msgs, planner_status_builder_encode_into_matches_golden) {
    size_t golden_len = 0;
    uint8_t *golden = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus.cdr", &golden_len);
    cr_assert_not_null(golden);
    edgefirst_msgs_planner_status_builder_t *b = planner_status_golden_builder();
    cr_assert_not_null(b);
    uint8_t buf[256];
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_encode_into(b, buf, sizeof(buf), &len), 0);
    cr_assert_eq(len, golden_len);
    cr_assert_eq(memcmp(buf, golden, len), 0);

    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_encode_into(b, buf, golden_len - 1, &len), -1);
    cr_assert_eq(errno, ENOBUFS);

    edgefirst_msgs_planner_status_builder_free(b);
    free(golden);
}

Test(edgefirst_msgs, planner_status_builder_defaults) {
    edgefirst_msgs_planner_status_builder_t *b = edgefirst_msgs_planner_status_builder_new();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_build(b, &bytes, &len), 0);
    edgefirst_msgs_planner_status_t *v = edgefirst_msgs_planner_status_from_cdr(bytes, len);
    cr_assert_not_null(v);
    cr_assert_str_eq(edgefirst_msgs_planner_status_get_frame_id(v), "");
    cr_assert_eq(edgefirst_msgs_planner_status_get_plans(v), 0u);
    cr_assert(isnan(edgefirst_msgs_planner_status_get_known_free_length(v)));
    cr_assert(isnan(edgefirst_msgs_planner_status_get_speed_limit(v)));
    cr_assert(isnan(edgefirst_msgs_planner_status_get_time_to_collision(v)));
    cr_assert_eq(edgefirst_msgs_planner_status_get_state(v), EDGEFIRST_MSGS_PLANNER_STATUS_STATE_UNKNOWN);
    cr_assert_eq(edgefirst_msgs_planner_status_get_speed_limit_term(v), EDGEFIRST_MSGS_PLANNER_STATUS_TERM_NONE);
    edgefirst_msgs_planner_status_free(v);
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_planner_status_builder_free(b);
}

Test(edgefirst_msgs, planner_status_builder_null_args) {
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_frame_id(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_planner_status_builder_t *b = edgefirst_msgs_planner_status_builder_new();
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_frame_id(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t *bytes = NULL;
    size_t len = 0;
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_build(NULL, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_build(b, &bytes, NULL), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t buf[128];
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_encode_into(NULL, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_encode_into(b, NULL, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_encode_into(b, buf, sizeof(buf), NULL), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_planner_status_builder_set_stamp(NULL, 1, 2);
    edgefirst_msgs_planner_status_builder_set_reset_stamp(NULL, 1, 2);
    edgefirst_msgs_planner_status_builder_set_plans(NULL, 1);
    edgefirst_msgs_planner_status_builder_set_speed_limit(NULL, 1.0f);
    edgefirst_msgs_planner_status_builder_set_state(NULL, 1);
    edgefirst_msgs_planner_status_builder_free(NULL);
    edgefirst_msgs_planner_status_builder_free(b);
}

Test(edgefirst_msgs, planner_status_in_place_setters) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus.cdr", &len);
    cr_assert_not_null(b);
    cr_assert_eq(edgefirst_msgs_planner_status_set_stamp(b, len, 10, 20), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_set_reset_stamp(b, len, 30, 40), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_set_plans(b, len, 201), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_set_failed_checks(b, len, 202), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_set_inputs_skipped(b, len, 203), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_set_known_free_length(b, len, 7.5f), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_set_speed_limit(b, len, 1.25f), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_set_time_to_collision(b, len, NAN), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_set_state(
                     b, len, EDGEFIRST_MSGS_PLANNER_STATUS_STATE_GOAL_BLOCKED), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_set_speed_limit_term(
                     b, len, EDGEFIRST_MSGS_PLANNER_STATUS_TERM_CURVATURE), 0);

    edgefirst_msgs_planner_status_t *v = edgefirst_msgs_planner_status_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_planner_status_get_stamp_sec(v), 10);
    cr_assert_eq(edgefirst_msgs_planner_status_get_stamp_nanosec(v), 20u);
    cr_assert_str_eq(edgefirst_msgs_planner_status_get_frame_id(v), "test_frame");
    cr_assert_eq(edgefirst_msgs_planner_status_get_reset_stamp_sec(v), 30);
    cr_assert_eq(edgefirst_msgs_planner_status_get_reset_stamp_nanosec(v), 40u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_plans(v), 201u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_failed_checks(v), 202u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_inputs_skipped(v), 203u);
    cr_assert_float_eq(edgefirst_msgs_planner_status_get_known_free_length(v), 7.5f, 1e-6);
    cr_assert_float_eq(edgefirst_msgs_planner_status_get_speed_limit(v), 1.25f, 1e-6);
    cr_assert(isnan(edgefirst_msgs_planner_status_get_time_to_collision(v)));
    cr_assert_eq(edgefirst_msgs_planner_status_get_state(v), EDGEFIRST_MSGS_PLANNER_STATUS_STATE_GOAL_BLOCKED);
    cr_assert_eq(edgefirst_msgs_planner_status_get_speed_limit_term(v), EDGEFIRST_MSGS_PLANNER_STATUS_TERM_CURVATURE);
    edgefirst_msgs_planner_status_free(v);
    free(b);
}

Test(edgefirst_msgs, planner_status_in_place_setter_errors) {
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_set_stamp(NULL, 0, 1, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_set_reset_stamp(NULL, 0, 1, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_set_speed_limit(NULL, 0, 1.0f), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_set_state(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);

    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_set_plans(b, len - 1, 1), -1);
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, planner_status_from_cdr_null) {
    errno = 0;
    cr_assert_null(edgefirst_msgs_planner_status_from_cdr(NULL, 100));
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, planner_status_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    cr_assert_null(edgefirst_msgs_planner_status_from_cdr(bad, sizeof(bad)));
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, planner_status_from_cdr_truncated) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_null(edgefirst_msgs_planner_status_from_cdr(b, len - 1));
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, planner_status_free_null) {
    edgefirst_msgs_planner_status_free(NULL);
}

Test(edgefirst_msgs, planner_status_getters_null) {
    cr_assert_eq(edgefirst_msgs_planner_status_get_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_get_stamp_nanosec(NULL), 0u);
    cr_assert_null(edgefirst_msgs_planner_status_get_frame_id(NULL));
    cr_assert_eq(edgefirst_msgs_planner_status_get_reset_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_get_reset_stamp_nanosec(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_plans(NULL), 0u);
    cr_assert_float_eq(edgefirst_msgs_planner_status_get_speed_limit(NULL), 0.0f, 0.0);
    cr_assert_eq(edgefirst_msgs_planner_status_get_state(NULL), 0);
    size_t out_len = 99;
    cr_assert_null(edgefirst_msgs_planner_status_as_cdr(NULL, &out_len));
    cr_assert_eq(out_len, 0u);
}
