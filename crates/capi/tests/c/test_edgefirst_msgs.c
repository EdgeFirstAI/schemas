/**
 * @file test_edgefirst_msgs.c
 * @brief Criterion tests for edgefirst_msgs types
 *
 * Buffer-backed types: Track, Box (DetectBox), Detect, Mask,
 *   RadarCube, RadarInfo, Model, ModelInfo, LocalTime, Vibration,
 *   Reason, Target, CostmapStatus, PlannerStatus, ObstacleTrack,
 *   ObstacleTrackArray, Passage, PassageArray, SurfaceGrid, LidarInfo,
 *   ControllerStatus
 *
 * Types with builder encode: Mask, Reason, Target, CostmapStatus,
 *   PlannerStatus, ObstacleTrack, ObstacleTrackArray, Passage,
 *   PassageArray, SurfaceGrid, LidarInfo, ControllerStatus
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
// Reason Tests
// ============================================================================

static bool same_f32(float a, float b) {
    return (isnan(a) && isnan(b)) || a == b;
}

static bool same_f64(double a, double b) {
    return (isnan(a) && isnan(b)) || a == b;
}

// Asserts that `bytes` equals the golden fixture at `relpath`.
static void assert_matches_fixture(const uint8_t *bytes, size_t len, const char *relpath) {
    size_t golden_len = 0;
    uint8_t *golden = load_fixture(relpath, &golden_len);
    cr_assert_not_null(golden, "failed to load %s", relpath);
    cr_assert_eq(len, golden_len);
    cr_assert_eq(memcmp(bytes, golden, len), 0);
    free(golden);
}

// Asserts that every field of `r` equals the matching field of `want`.
static void assert_reason(const edgefirst_msgs_reason_t *r, const edgefirst_msgs_reason_elem_t *want) {
    cr_assert_not_null(r);
    cr_assert_eq(edgefirst_msgs_reason_get_code(r), want->code);
    cr_assert_eq(edgefirst_msgs_reason_get_subject(r), want->subject);
    cr_assert_eq(edgefirst_msgs_reason_get_motion(r), want->motion);
    cr_assert_eq(edgefirst_msgs_reason_get_side(r), want->side);
    cr_assert_str_eq(edgefirst_msgs_reason_get_label(r), want->label);
    cr_assert_eq(edgefirst_msgs_reason_get_subject_id(r), want->subject_id);
    double x = 0.0, y = 0.0, z = 0.0;
    edgefirst_msgs_reason_get_position(r, &x, &y, &z);
    cr_assert(same_f64(x, want->position_x));
    cr_assert(same_f64(y, want->position_y));
    cr_assert(same_f64(z, want->position_z));
    cr_assert(same_f32(edgefirst_msgs_reason_get_distance(r), want->distance));
    cr_assert(same_f32(edgefirst_msgs_reason_get_along(r), want->along));
    cr_assert(same_f32(edgefirst_msgs_reason_get_time_in(r), want->time_in));
    cr_assert(same_f32(edgefirst_msgs_reason_get_time_out(r), want->time_out));
    cr_assert(same_f32(edgefirst_msgs_reason_get_eta(r), want->eta));
    cr_assert(same_f32(edgefirst_msgs_reason_get_value(r), want->value));
    cr_assert(same_f32(edgefirst_msgs_reason_get_limit(r), want->limit));
}

static edgefirst_msgs_reason_elem_t reason_unset(void) {
    edgefirst_msgs_reason_elem_t e;
    edgefirst_msgs_reason_elem_init(&e);
    return e;
}

// Reason of Reason.cdr and the cause of PlannerStatus.cdr.
static edgefirst_msgs_reason_elem_t reason_path_blocked(void) {
    edgefirst_msgs_reason_elem_t e = reason_unset();
    e.code = EDGEFIRST_MSGS_REASON_CODE_PATH_BLOCKED;
    e.subject = EDGEFIRST_MSGS_REASON_SUBJECT_OBSTACLE;
    e.motion = EDGEFIRST_MSGS_REASON_MOTION_CROSSING;
    e.side = EDGEFIRST_MSGS_REASON_SIDE_LEFT;
    e.label = "person";
    e.subject_id = 17;
    e.position_x = 1.25;
    e.position_y = -0.5;
    e.position_z = 0.0;
    e.distance = 2.5f;
    e.along = 1.75f;
    e.time_in = 0.5f;
    e.time_out = 3.25f;
    e.eta = 2.0f;
    e.value = 0.125f;
    e.limit = 0.375f;
    return e;
}

// last_change of CostmapStatus.cdr.
static edgefirst_msgs_reason_elem_t reason_poses_lost(void) {
    edgefirst_msgs_reason_elem_t e = reason_unset();
    e.code = EDGEFIRST_MSGS_REASON_CODE_POSES_LOST;
    e.subject = EDGEFIRST_MSGS_REASON_SUBJECT_SENSOR;
    e.label = "odometry";
    e.value = 1.5f;
    e.limit = 1.0f;
    return e;
}

// last_change of PlannerStatus.cdr.
static edgefirst_msgs_reason_elem_t reason_rerouted(void) {
    edgefirst_msgs_reason_elem_t e = reason_unset();
    e.code = EDGEFIRST_MSGS_REASON_CODE_REROUTED;
    e.subject = EDGEFIRST_MSGS_REASON_SUBJECT_OBSTACLE;
    e.motion = EDGEFIRST_MSGS_REASON_MOTION_STATIONARY;
    e.side = EDGEFIRST_MSGS_REASON_SIDE_RIGHT;
    e.label = "car";
    e.position_x = 3.0;
    e.position_y = 1.5;
    e.position_z = 0.0;
    e.distance = 3.5f;
    e.along = 3.0f;
    e.value = 0.625f;
    return e;
}

#define PLANNER_GOLDEN_ADVISORIES 3

// advisories of PlannerStatus.cdr.
static void reason_golden_advisories(edgefirst_msgs_reason_elem_t out[PLANNER_GOLDEN_ADVISORIES]) {
    out[0] = reason_unset();
    out[0].code = EDGEFIRST_MSGS_REASON_CODE_WILL_ENTER;
    out[0].subject = EDGEFIRST_MSGS_REASON_SUBJECT_OBSTACLE;
    out[0].motion = EDGEFIRST_MSGS_REASON_MOTION_TOWARDS;
    out[0].side = EDGEFIRST_MSGS_REASON_SIDE_RIGHT;
    out[0].label = "forklift";
    out[0].subject_id = 23;
    out[0].position_x = 5.5;
    out[0].position_y = -2.0;
    out[0].position_z = 0.0;
    out[0].distance = 5.75f;
    out[0].along = 5.0f;
    out[0].time_in = 4.5f;
    out[0].time_out = 7.0f;
    out[0].eta = 6.25f;

    out[1] = reason_unset();
    out[1].code = EDGEFIRST_MSGS_REASON_CODE_HELD;
    out[1].value = 2.5f;
    out[1].limit = 10.0f;

    out[2] = reason_unset();
    out[2].code = EDGEFIRST_MSGS_REASON_CODE_SURFACE_COST;
    out[2].subject = EDGEFIRST_MSGS_REASON_SUBJECT_SURFACE;
    out[2].side = EDGEFIRST_MSGS_REASON_SIDE_AHEAD;
    out[2].label = "grass";
    out[2].along = 6.5f;
    out[2].value = 40.0f;
    out[2].limit = 1.0f;
}

static edgefirst_msgs_reason_builder_t *reason_golden_builder(void) {
    edgefirst_msgs_reason_builder_t *b = edgefirst_msgs_reason_builder_new();
    if (!b) return NULL;
    edgefirst_msgs_reason_builder_set_code(b, EDGEFIRST_MSGS_REASON_CODE_PATH_BLOCKED);
    edgefirst_msgs_reason_builder_set_subject(b, EDGEFIRST_MSGS_REASON_SUBJECT_OBSTACLE);
    edgefirst_msgs_reason_builder_set_motion(b, EDGEFIRST_MSGS_REASON_MOTION_CROSSING);
    edgefirst_msgs_reason_builder_set_side(b, EDGEFIRST_MSGS_REASON_SIDE_LEFT);
    if (edgefirst_msgs_reason_builder_set_label(b, "person") != 0) {
        edgefirst_msgs_reason_builder_free(b);
        return NULL;
    }
    edgefirst_msgs_reason_builder_set_subject_id(b, 17);
    edgefirst_msgs_reason_builder_set_position(b, 1.25, -0.5, 0.0);
    edgefirst_msgs_reason_builder_set_distance(b, 2.5f);
    edgefirst_msgs_reason_builder_set_along(b, 1.75f);
    edgefirst_msgs_reason_builder_set_time_in(b, 0.5f);
    edgefirst_msgs_reason_builder_set_time_out(b, 3.25f);
    edgefirst_msgs_reason_builder_set_eta(b, 2.0f);
    edgefirst_msgs_reason_builder_set_value(b, 0.125f);
    edgefirst_msgs_reason_builder_set_limit(b, 0.375f);
    return b;
}

Test(edgefirst_msgs, reason_constants) {
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_NONE, 0);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_GOAL_NOT_FINITE, 1);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_GOAL_OUTSIDE_GRID, 2);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_GOAL_OUTSIDE_VIEW, 3);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_GOAL_BLOCKED, 4);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_GOAL_FRAME_UNKNOWN, 5);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_GOAL_BEYOND_GRID, 6);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_AT_STANDOFF, 7);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_PATH_BLOCKED, 20);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_NO_OPENING, 21);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_START_BLOCKED, 22);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_VIEW_OBSTRUCTED, 23);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_UNSEEN_FLOOR, 24);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_NO_GRID, 25);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_GRID_REFUSED, 26);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_COLLISION_PREDICTED, 27);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_PASSAGE_CLOSED, 28);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_NEW_GOAL, 40);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_REROUTED, 41);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_SHORTER_FOUND, 42);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_OPENED, 43);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_CUT_BACK, 44);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_GOAL_CLEARED, 45);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_FRAME_CHANGED, 46);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_OFF_PATH, 47);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_EXTENDED, 48);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_TARGET_SET, 49);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_TARGET_MOVED, 50);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_PASSAGE_OPENED, 51);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_WILL_ENTER, 60);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_IN_CORRIDOR, 61);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_WILL_CLEAR, 62);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_HELD, 63);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_SURFACE_COST, 64);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_YIELD, 65);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_TARGET_HIDDEN, 66);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_TARGET_LOST, 67);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_TARGET_SILENT, 68);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_UNSEEN_AHEAD, 69);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_KEEPING_VIEW, 70);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_PASSAGE_AHEAD, 71);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_OBSTACLE_AHEAD, 80);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_TURN_BLOCKED, 81);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_DYNAMIC_MARGIN, 82);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_UNSEEN_DIRECTION, 83);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_DATA_STALE, 84);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_NO_POSE, 85);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_BAD_COMMAND, 86);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_OPERATOR_STOP, 87);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_WAITING, 88);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_NO_PROGRESS, 89);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_ARRIVED, 90);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_NOT_IN_AUTO, 91);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_SPEED_CAPPED, 92);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_YIELDING, 93);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_TURN_LIMITED, 94);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_HOLDING, 95);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_AT_PASSAGE, 96);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_MANUAL_OVERRIDE, 97);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_PREVIEW, 98);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_MAP_STARTED, 100);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_POSES_STARTED, 101);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_POSES_LOST, 102);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_CODE_POSES_RESTARTED, 103);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_SUBJECT_NONE, 0);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_SUBJECT_OBSTACLE, 1);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_SUBJECT_SURFACE, 2);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_SUBJECT_VOID, 3);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_SUBJECT_UNSEEN, 4);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_SUBJECT_HIDDEN, 5);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_SUBJECT_GRID_EDGE, 6);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_SUBJECT_SENSOR, 7);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_SUBJECT_TARGET, 8);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_SUBJECT_PASSAGE, 9);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_MOTION_UNKNOWN, 0);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_MOTION_STATIONARY, 1);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_MOTION_TOWARDS, 2);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_MOTION_AWAY, 3);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_MOTION_CROSSING, 4);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_MOTION_ALONG, 5);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_MOTION_AGAINST, 6);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_SIDE_UNKNOWN, 0);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_SIDE_LEFT, 1);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_SIDE_RIGHT, 2);
    cr_assert_eq(EDGEFIRST_MSGS_REASON_SIDE_AHEAD, 3);
}

Test(edgefirst_msgs, reason_from_golden_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Reason.cdr", &len);
    cr_assert_not_null(b, "failed to load Reason fixture");
    edgefirst_msgs_reason_t *v = edgefirst_msgs_reason_from_cdr(b, len);
    edgefirst_msgs_reason_elem_t want = reason_path_blocked();
    assert_reason(v, &want);
    edgefirst_msgs_reason_free(v);
    free(b);
}

Test(edgefirst_msgs, reason_from_empty_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Reason_empty.cdr", &len);
    cr_assert_not_null(b, "failed to load Reason_empty fixture");
    edgefirst_msgs_reason_t *v = edgefirst_msgs_reason_from_cdr(b, len);
    edgefirst_msgs_reason_elem_t want = reason_unset();
    assert_reason(v, &want);
    edgefirst_msgs_reason_free(v);
    free(b);
}

Test(edgefirst_msgs, reason_builder_build_matches_golden) {
    edgefirst_msgs_reason_builder_t *b = reason_golden_builder();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_reason_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/Reason.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_reason_builder_free(b);
}

Test(edgefirst_msgs, reason_builder_encode_into_matches_golden) {
    edgefirst_msgs_reason_builder_t *b = reason_golden_builder();
    cr_assert_not_null(b);
    uint8_t buf[256];
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_reason_builder_encode_into(b, buf, sizeof(buf), &len), 0);
    assert_matches_fixture(buf, len, "testdata/cdr/edgefirst_msgs/Reason.cdr");

    errno = 0;
    cr_assert_eq(edgefirst_msgs_reason_builder_encode_into(b, buf, len - 1, &len), -1);
    cr_assert_eq(errno, ENOBUFS);

    edgefirst_msgs_reason_builder_free(b);
}

Test(edgefirst_msgs, reason_builder_defaults) {
    edgefirst_msgs_reason_builder_t *b = edgefirst_msgs_reason_builder_new();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_reason_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/Reason_empty.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_reason_builder_free(b);
}

Test(edgefirst_msgs, reason_elem_init) {
    edgefirst_msgs_reason_elem_t e;
    memset(&e, 0x5A, sizeof(e));
    edgefirst_msgs_reason_elem_init(&e);
    cr_assert_eq(e.code, EDGEFIRST_MSGS_REASON_CODE_NONE);
    cr_assert_eq(e.subject, EDGEFIRST_MSGS_REASON_SUBJECT_NONE);
    cr_assert_eq(e.motion, EDGEFIRST_MSGS_REASON_MOTION_UNKNOWN);
    cr_assert_eq(e.side, EDGEFIRST_MSGS_REASON_SIDE_UNKNOWN);
    cr_assert_str_eq(e.label, "");
    cr_assert_eq(e.subject_id, 0u);
    cr_assert(isnan(e.position_x) && isnan(e.position_y) && isnan(e.position_z));
    cr_assert(isnan(e.distance) && isnan(e.along) && isnan(e.time_in) && isnan(e.time_out));
    cr_assert(isnan(e.eta) && isnan(e.value) && isnan(e.limit));
    edgefirst_msgs_reason_elem_init(NULL);
}

Test(edgefirst_msgs, reason_builder_null_args) {
    errno = 0;
    cr_assert_eq(edgefirst_msgs_reason_builder_set_label(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_reason_builder_t *b = edgefirst_msgs_reason_builder_new();
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_reason_builder_set_label(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    const char bad_utf8[] = {(char) 0xFF, 0};
    errno = 0;
    cr_assert_eq(edgefirst_msgs_reason_builder_set_label(b, bad_utf8), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t *bytes = NULL;
    size_t len = 0;
    errno = 0;
    cr_assert_eq(edgefirst_msgs_reason_builder_build(NULL, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_reason_builder_build(b, NULL, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_reason_builder_build(b, &bytes, NULL), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t buf[128];
    errno = 0;
    cr_assert_eq(edgefirst_msgs_reason_builder_encode_into(NULL, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_reason_builder_encode_into(b, NULL, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_reason_builder_encode_into(b, buf, sizeof(buf), NULL), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_reason_builder_set_code(NULL, 1);
    edgefirst_msgs_reason_builder_set_subject(NULL, 1);
    edgefirst_msgs_reason_builder_set_motion(NULL, 1);
    edgefirst_msgs_reason_builder_set_side(NULL, 1);
    edgefirst_msgs_reason_builder_set_subject_id(NULL, 1);
    edgefirst_msgs_reason_builder_set_position(NULL, 1.0, 2.0, 3.0);
    edgefirst_msgs_reason_builder_set_distance(NULL, 1.0f);
    edgefirst_msgs_reason_builder_set_along(NULL, 1.0f);
    edgefirst_msgs_reason_builder_set_time_in(NULL, 1.0f);
    edgefirst_msgs_reason_builder_set_time_out(NULL, 1.0f);
    edgefirst_msgs_reason_builder_set_eta(NULL, 1.0f);
    edgefirst_msgs_reason_builder_set_value(NULL, 1.0f);
    edgefirst_msgs_reason_builder_set_limit(NULL, 1.0f);
    edgefirst_msgs_reason_builder_free(NULL);
    edgefirst_msgs_reason_builder_free(b);
}

Test(edgefirst_msgs, reason_in_place_setters) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Reason.cdr", &len);
    cr_assert_not_null(b);
    cr_assert_eq(edgefirst_msgs_reason_set_code(b, len, EDGEFIRST_MSGS_REASON_CODE_YIELDING), 0);
    cr_assert_eq(edgefirst_msgs_reason_set_subject(b, len, EDGEFIRST_MSGS_REASON_SUBJECT_VOID), 0);
    cr_assert_eq(edgefirst_msgs_reason_set_motion(b, len, EDGEFIRST_MSGS_REASON_MOTION_AWAY), 0);
    cr_assert_eq(edgefirst_msgs_reason_set_side(b, len, EDGEFIRST_MSGS_REASON_SIDE_AHEAD), 0);
    cr_assert_eq(edgefirst_msgs_reason_set_subject_id(b, len, 99), 0);
    cr_assert_eq(edgefirst_msgs_reason_set_position(b, len, 7.0, 8.0, 9.0), 0);
    cr_assert_eq(edgefirst_msgs_reason_set_distance(b, len, 10.5f), 0);
    cr_assert_eq(edgefirst_msgs_reason_set_along(b, len, 11.5f), 0);
    cr_assert_eq(edgefirst_msgs_reason_set_time_in(b, len, 12.5f), 0);
    cr_assert_eq(edgefirst_msgs_reason_set_time_out(b, len, 13.5f), 0);
    cr_assert_eq(edgefirst_msgs_reason_set_eta(b, len, 14.5f), 0);
    cr_assert_eq(edgefirst_msgs_reason_set_value(b, len, 15.5f), 0);
    cr_assert_eq(edgefirst_msgs_reason_set_limit(b, len, 16.5f), 0);

    edgefirst_msgs_reason_elem_t want = reason_unset();
    want.code = EDGEFIRST_MSGS_REASON_CODE_YIELDING;
    want.subject = EDGEFIRST_MSGS_REASON_SUBJECT_VOID;
    want.motion = EDGEFIRST_MSGS_REASON_MOTION_AWAY;
    want.side = EDGEFIRST_MSGS_REASON_SIDE_AHEAD;
    want.label = "person";
    want.subject_id = 99;
    want.position_x = 7.0;
    want.position_y = 8.0;
    want.position_z = 9.0;
    want.distance = 10.5f;
    want.along = 11.5f;
    want.time_in = 12.5f;
    want.time_out = 13.5f;
    want.eta = 14.5f;
    want.value = 15.5f;
    want.limit = 16.5f;
    edgefirst_msgs_reason_t *v = edgefirst_msgs_reason_from_cdr(b, len);
    assert_reason(v, &want);
    edgefirst_msgs_reason_free(v);
    free(b);
}

Test(edgefirst_msgs, reason_in_place_setter_errors) {
    errno = 0;
    cr_assert_eq(edgefirst_msgs_reason_set_code(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_reason_set_position(NULL, 0, 1.0, 2.0, 3.0), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_reason_set_limit(NULL, 0, 1.0f), -1);
    cr_assert_eq(errno, EINVAL);

    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Reason.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_reason_set_limit(b, len - 1, 1.0f), -1);
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, reason_from_cdr_null) {
    errno = 0;
    cr_assert_null(edgefirst_msgs_reason_from_cdr(NULL, 100));
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, reason_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    cr_assert_null(edgefirst_msgs_reason_from_cdr(bad, sizeof(bad)));
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, reason_from_cdr_truncated) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Reason.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_null(edgefirst_msgs_reason_from_cdr(b, len - 1));
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, reason_free_null) {
    edgefirst_msgs_reason_free(NULL);
}

Test(edgefirst_msgs, reason_getters_null) {
    cr_assert_eq(edgefirst_msgs_reason_get_code(NULL), 0);
    cr_assert_eq(edgefirst_msgs_reason_get_subject(NULL), 0);
    cr_assert_eq(edgefirst_msgs_reason_get_motion(NULL), 0);
    cr_assert_eq(edgefirst_msgs_reason_get_side(NULL), 0);
    cr_assert_null(edgefirst_msgs_reason_get_label(NULL));
    cr_assert_eq(edgefirst_msgs_reason_get_subject_id(NULL), 0u);
    double x = 7.0, y = 8.0, z = 9.0;
    edgefirst_msgs_reason_get_position(NULL, &x, &y, &z);
    cr_assert(x == 7.0 && y == 8.0 && z == 9.0);
    cr_assert_float_eq(edgefirst_msgs_reason_get_distance(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_reason_get_along(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_reason_get_time_in(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_reason_get_time_out(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_reason_get_eta(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_reason_get_value(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_reason_get_limit(NULL), 0.0f, 0.0);

    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Reason.cdr", &len);
    cr_assert_not_null(b);
    edgefirst_msgs_reason_t *v = edgefirst_msgs_reason_from_cdr(b, len);
    cr_assert_not_null(v);
    edgefirst_msgs_reason_get_position(v, NULL, &y, NULL);
    cr_assert(y == -0.5);
    edgefirst_msgs_reason_free(v);
    free(b);
}

Test(memory_safety, edgefirst_msgs_reason_free_rejects_parent_borrowed) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus.cdr", &len);
    cr_assert_not_null(b);
    edgefirst_msgs_planner_status_t *parent = edgefirst_msgs_planner_status_from_cdr(b, len);
    cr_assert_not_null(parent);

    const edgefirst_msgs_reason_t *borrowed = edgefirst_msgs_planner_status_get_advisory(parent, 0);
    cr_assert_not_null(borrowed);
    cr_assert_str_eq(edgefirst_msgs_reason_get_label(borrowed), "forklift");

    errno = 0;
    edgefirst_msgs_reason_free((edgefirst_msgs_reason_t *) borrowed);
    cr_assert_eq(errno, EINVAL,
                 "edgefirst_msgs_reason_free on a parent-borrowed handle must set errno=EINVAL");

    const edgefirst_msgs_reason_t *again = edgefirst_msgs_planner_status_get_advisory(parent, 0);
    cr_assert_eq(again, borrowed, "parent-borrowed pointer must be stable");
    cr_assert_str_eq(edgefirst_msgs_reason_get_label(again), "forklift");

    errno = 0;
    edgefirst_msgs_reason_free((edgefirst_msgs_reason_t *) edgefirst_msgs_planner_status_get_cause(parent));
    cr_assert_eq(errno, EINVAL);
    cr_assert_str_eq(edgefirst_msgs_reason_get_label(edgefirst_msgs_planner_status_get_cause(parent)), "person");

    edgefirst_msgs_planner_status_free(parent);
    free(b);
}

Test(memory_safety, edgefirst_msgs_reason_free_still_frees_standalone) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Reason.cdr", &len);
    cr_assert_not_null(b);
    edgefirst_msgs_reason_t *owned = edgefirst_msgs_reason_from_cdr(b, len);
    cr_assert_not_null(owned);
    errno = 0;
    edgefirst_msgs_reason_free(owned);
    cr_assert_eq(errno, 0, "edgefirst_msgs_reason_free on a standalone handle must not set errno");
    free(b);
}

// ============================================================================
// Target Tests
// ============================================================================

// Asserts that every field of `t` equals the matching field of `want`.
static void assert_target(const edgefirst_msgs_target_t *t, const edgefirst_msgs_target_elem_t *want) {
    cr_assert_not_null(t);
    cr_assert_eq(edgefirst_msgs_target_get_stamp_sec(t), want->stamp_sec);
    cr_assert_eq(edgefirst_msgs_target_get_stamp_nanosec(t), want->stamp_nanosec);
    cr_assert_str_eq(edgefirst_msgs_target_get_frame_id(t), want->frame_id);
    cr_assert_eq(edgefirst_msgs_target_get_id(t), want->id);
    cr_assert_eq(edgefirst_msgs_target_get_state(t), want->state);
    cr_assert_eq(edgefirst_msgs_target_get_sources(t), want->sources);
    cr_assert_str_eq(edgefirst_msgs_target_get_label(t), want->label);
    cr_assert(same_f32(edgefirst_msgs_target_get_confidence(t), want->confidence));
    cr_assert_eq(edgefirst_msgs_target_get_track_id(t), want->track_id);
    double x = 0.0, y = 0.0, z = 0.0;
    edgefirst_msgs_target_get_position(t, &x, &y, &z);
    cr_assert(same_f64(x, want->position_x));
    cr_assert(same_f64(y, want->position_y));
    cr_assert(same_f64(z, want->position_z));
    edgefirst_msgs_target_get_velocity(t, &x, &y, &z);
    cr_assert(same_f64(x, want->velocity_x));
    cr_assert(same_f64(y, want->velocity_y));
    cr_assert(same_f64(z, want->velocity_z));
    float cov[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    edgefirst_msgs_target_get_position_covariance(t, cov);
    for (int i = 0; i < 4; i++) {
        cr_assert(same_f32(cov[i], want->position_covariance[i]));
    }
    cr_assert(same_f32(edgefirst_msgs_target_get_radius(t), want->radius));
    cr_assert(same_f32(edgefirst_msgs_target_get_standoff(t), want->standoff));
    cr_assert(same_f32(edgefirst_msgs_target_get_unseen(t), want->unseen));
}

static edgefirst_msgs_target_elem_t target_none(void) {
    edgefirst_msgs_target_elem_t e;
    edgefirst_msgs_target_elem_init(&e);
    return e;
}

// Target of Target.cdr and the target of PlannerStatus.cdr.
static edgefirst_msgs_target_elem_t target_followed(void) {
    edgefirst_msgs_target_elem_t e = target_none();
    e.stamp_sec = 1234567880;
    e.stamp_nanosec = 500000000u;
    e.frame_id = "test_frame";
    e.id = 7;
    e.state = EDGEFIRST_MSGS_TARGET_STATE_PREDICTED;
    e.sources = EDGEFIRST_MSGS_TARGET_SOURCE_CAMERA | EDGEFIRST_MSGS_TARGET_SOURCE_MARKER;
    e.label = "person";
    e.confidence = 0.875f;
    e.track_id = 17;
    e.position_x = 3.5;
    e.position_y = -0.75;
    e.position_z = 0.0;
    e.velocity_x = 0.5;
    e.velocity_y = 0.125;
    e.velocity_z = 0.0;
    e.position_covariance[0] = 0.25f;
    e.position_covariance[1] = 0.0625f;
    e.position_covariance[2] = -0.0625f;
    e.position_covariance[3] = 0.5f;
    e.radius = 0.375f;
    e.standoff = 1.5f;
    e.unseen = 0.75f;
    return e;
}

static edgefirst_msgs_target_builder_t *target_golden_builder(void) {
    edgefirst_msgs_target_builder_t *b = edgefirst_msgs_target_builder_new();
    if (!b) return NULL;
    const float cov[4] = {0.25f, 0.0625f, -0.0625f, 0.5f};
    if (edgefirst_msgs_target_builder_set_frame_id(b, "test_frame") != 0 ||
        edgefirst_msgs_target_builder_set_label(b, "person") != 0 ||
        edgefirst_msgs_target_builder_set_position_covariance(b, cov) != 0) {
        edgefirst_msgs_target_builder_free(b);
        return NULL;
    }
    edgefirst_msgs_target_builder_set_stamp(b, 1234567880, 500000000u);
    edgefirst_msgs_target_builder_set_id(b, 7);
    edgefirst_msgs_target_builder_set_state(b, EDGEFIRST_MSGS_TARGET_STATE_PREDICTED);
    edgefirst_msgs_target_builder_set_sources(
        b, EDGEFIRST_MSGS_TARGET_SOURCE_CAMERA | EDGEFIRST_MSGS_TARGET_SOURCE_MARKER);
    edgefirst_msgs_target_builder_set_confidence(b, 0.875f);
    edgefirst_msgs_target_builder_set_track_id(b, 17);
    edgefirst_msgs_target_builder_set_position(b, 3.5, -0.75, 0.0);
    edgefirst_msgs_target_builder_set_velocity(b, 0.5, 0.125, 0.0);
    edgefirst_msgs_target_builder_set_radius(b, 0.375f);
    edgefirst_msgs_target_builder_set_standoff(b, 1.5f);
    edgefirst_msgs_target_builder_set_unseen(b, 0.75f);
    return b;
}

Test(edgefirst_msgs, target_constants) {
    cr_assert_eq(EDGEFIRST_MSGS_TARGET_STATE_NONE, 0);
    cr_assert_eq(EDGEFIRST_MSGS_TARGET_STATE_OBSERVED, 1);
    cr_assert_eq(EDGEFIRST_MSGS_TARGET_STATE_PREDICTED, 2);
    cr_assert_eq(EDGEFIRST_MSGS_TARGET_STATE_LOST, 3);
    cr_assert_eq(EDGEFIRST_MSGS_TARGET_SOURCE_LIDAR, 1);
    cr_assert_eq(EDGEFIRST_MSGS_TARGET_SOURCE_CAMERA, 2);
    cr_assert_eq(EDGEFIRST_MSGS_TARGET_SOURCE_RADAR, 4);
    cr_assert_eq(EDGEFIRST_MSGS_TARGET_SOURCE_MARKER, 8);
    cr_assert_eq(EDGEFIRST_MSGS_TARGET_SOURCE_RADIO, 16);
    cr_assert_eq(EDGEFIRST_MSGS_TARGET_SOURCE_OPERATOR, 32);
}

Test(edgefirst_msgs, target_from_golden_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Target.cdr", &len);
    cr_assert_not_null(b, "failed to load Target fixture");
    edgefirst_msgs_target_t *v = edgefirst_msgs_target_from_cdr(b, len);
    edgefirst_msgs_target_elem_t want = target_followed();
    assert_target(v, &want);

    size_t cdr_len = 0;
    const uint8_t *cdr = edgefirst_msgs_target_as_cdr(v, &cdr_len);
    cr_assert_eq(cdr, b);
    cr_assert_eq(cdr_len, len);
    cr_assert_eq(edgefirst_msgs_target_as_cdr(v, NULL), b);
    edgefirst_msgs_target_free(v);
    free(b);
}

Test(edgefirst_msgs, target_from_empty_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Target_empty.cdr", &len);
    cr_assert_not_null(b, "failed to load Target_empty fixture");
    edgefirst_msgs_target_t *v = edgefirst_msgs_target_from_cdr(b, len);
    edgefirst_msgs_target_elem_t want = target_none();
    assert_target(v, &want);
    edgefirst_msgs_target_free(v);
    free(b);
}

Test(edgefirst_msgs, target_builder_build_matches_golden) {
    edgefirst_msgs_target_builder_t *b = target_golden_builder();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/Target.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_target_builder_free(b);
}

Test(edgefirst_msgs, target_builder_encode_into_matches_golden) {
    edgefirst_msgs_target_builder_t *b = target_golden_builder();
    cr_assert_not_null(b);
    uint8_t buf[256];
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_encode_into(b, buf, sizeof(buf), &len), 0);
    assert_matches_fixture(buf, len, "testdata/cdr/edgefirst_msgs/Target.cdr");

    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_encode_into(b, buf, len - 1, &len), -1);
    cr_assert_eq(errno, ENOBUFS);

    edgefirst_msgs_target_builder_free(b);
}

Test(edgefirst_msgs, target_builder_defaults) {
    edgefirst_msgs_target_builder_t *b = edgefirst_msgs_target_builder_new();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/Target_empty.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_target_builder_free(b);
}

Test(edgefirst_msgs, target_elem_init) {
    edgefirst_msgs_target_elem_t e;
    memset(&e, 0x5A, sizeof(e));
    edgefirst_msgs_target_elem_init(&e);
    cr_assert_eq(e.stamp_sec, 0);
    cr_assert_eq(e.stamp_nanosec, 0u);
    cr_assert_str_eq(e.frame_id, "");
    cr_assert_eq(e.id, 0u);
    cr_assert_eq(e.state, EDGEFIRST_MSGS_TARGET_STATE_NONE);
    cr_assert_eq(e.sources, 0);
    cr_assert_str_eq(e.label, "");
    cr_assert(isnan(e.confidence));
    cr_assert_eq(e.track_id, 0u);
    cr_assert(isnan(e.position_x) && isnan(e.position_y) && isnan(e.position_z));
    cr_assert(isnan(e.velocity_x) && isnan(e.velocity_y) && isnan(e.velocity_z));
    for (int i = 0; i < 4; i++) {
        cr_assert(isnan(e.position_covariance[i]));
    }
    cr_assert(isnan(e.radius) && isnan(e.standoff) && isnan(e.unseen));
    edgefirst_msgs_target_elem_init(NULL);
}

Test(edgefirst_msgs, target_builder_null_args) {
    const float cov[4] = {1.0f, 2.0f, 3.0f, 4.0f};
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_set_frame_id(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_set_label(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_set_position_covariance(NULL, cov), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_target_builder_t *b = edgefirst_msgs_target_builder_new();
    cr_assert_not_null(b);
    const char bad_utf8[] = {(char) 0xFF, 0};
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_set_frame_id(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_set_frame_id(b, bad_utf8), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_set_label(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_set_label(b, bad_utf8), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_set_position_covariance(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t *bytes = NULL;
    size_t len = 0;
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_build(NULL, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_build(b, NULL, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_build(b, &bytes, NULL), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t buf[256];
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_encode_into(NULL, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_encode_into(b, NULL, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_builder_encode_into(b, buf, sizeof(buf), NULL), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_target_builder_set_stamp(NULL, 1, 2);
    edgefirst_msgs_target_builder_set_id(NULL, 1);
    edgefirst_msgs_target_builder_set_state(NULL, 1);
    edgefirst_msgs_target_builder_set_sources(NULL, 1);
    edgefirst_msgs_target_builder_set_confidence(NULL, 1.0f);
    edgefirst_msgs_target_builder_set_track_id(NULL, 1);
    edgefirst_msgs_target_builder_set_position(NULL, 1.0, 2.0, 3.0);
    edgefirst_msgs_target_builder_set_velocity(NULL, 1.0, 2.0, 3.0);
    edgefirst_msgs_target_builder_set_radius(NULL, 1.0f);
    edgefirst_msgs_target_builder_set_standoff(NULL, 1.0f);
    edgefirst_msgs_target_builder_set_unseen(NULL, 1.0f);
    edgefirst_msgs_target_builder_free(NULL);
    edgefirst_msgs_target_builder_free(b);
}

Test(edgefirst_msgs, target_in_place_setters) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Target.cdr", &len);
    cr_assert_not_null(b);
    const float cov[4] = {20.5f, 21.5f, 22.5f, 23.5f};
    cr_assert_eq(edgefirst_msgs_target_set_stamp(b, len, 42, 43), 0);
    cr_assert_eq(edgefirst_msgs_target_set_id(b, len, 99), 0);
    cr_assert_eq(edgefirst_msgs_target_set_state(b, len, EDGEFIRST_MSGS_TARGET_STATE_LOST), 0);
    cr_assert_eq(edgefirst_msgs_target_set_sources(b, len, EDGEFIRST_MSGS_TARGET_SOURCE_RADIO), 0);
    cr_assert_eq(edgefirst_msgs_target_set_confidence(b, len, 0.5f), 0);
    cr_assert_eq(edgefirst_msgs_target_set_track_id(b, len, 98), 0);
    cr_assert_eq(edgefirst_msgs_target_set_position(b, len, 7.0, 8.0, 9.0), 0);
    cr_assert_eq(edgefirst_msgs_target_set_velocity(b, len, 10.0, 11.0, 12.0), 0);
    cr_assert_eq(edgefirst_msgs_target_set_position_covariance(b, len, cov), 0);
    cr_assert_eq(edgefirst_msgs_target_set_radius(b, len, 13.5f), 0);
    cr_assert_eq(edgefirst_msgs_target_set_standoff(b, len, 14.5f), 0);
    cr_assert_eq(edgefirst_msgs_target_set_unseen(b, len, 15.5f), 0);

    edgefirst_msgs_target_elem_t want = target_none();
    want.stamp_sec = 42;
    want.stamp_nanosec = 43;
    want.frame_id = "test_frame";
    want.id = 99;
    want.state = EDGEFIRST_MSGS_TARGET_STATE_LOST;
    want.sources = EDGEFIRST_MSGS_TARGET_SOURCE_RADIO;
    want.label = "person";
    want.confidence = 0.5f;
    want.track_id = 98;
    want.position_x = 7.0;
    want.position_y = 8.0;
    want.position_z = 9.0;
    want.velocity_x = 10.0;
    want.velocity_y = 11.0;
    want.velocity_z = 12.0;
    memcpy(want.position_covariance, cov, sizeof(cov));
    want.radius = 13.5f;
    want.standoff = 14.5f;
    want.unseen = 15.5f;
    edgefirst_msgs_target_t *v = edgefirst_msgs_target_from_cdr(b, len);
    assert_target(v, &want);
    edgefirst_msgs_target_free(v);
    free(b);
}

Test(edgefirst_msgs, target_in_place_setter_errors) {
    const float cov[4] = {1.0f, 2.0f, 3.0f, 4.0f};
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_set_stamp(NULL, 0, 1, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_set_position(NULL, 0, 1.0, 2.0, 3.0), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_set_position_covariance(NULL, 0, cov), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_set_unseen(NULL, 0, 1.0f), -1);
    cr_assert_eq(errno, EINVAL);

    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Target.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_set_position_covariance(b, len, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_target_set_unseen(b, len - 1, 1.0f), -1);
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, target_from_cdr_null) {
    errno = 0;
    cr_assert_null(edgefirst_msgs_target_from_cdr(NULL, 100));
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, target_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    cr_assert_null(edgefirst_msgs_target_from_cdr(bad, sizeof(bad)));
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, target_from_cdr_truncated) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Target.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_null(edgefirst_msgs_target_from_cdr(b, len - 1));
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, target_free_null) {
    edgefirst_msgs_target_free(NULL);
}

Test(edgefirst_msgs, target_getters_null) {
    cr_assert_eq(edgefirst_msgs_target_get_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_target_get_stamp_nanosec(NULL), 0u);
    cr_assert_null(edgefirst_msgs_target_get_frame_id(NULL));
    cr_assert_eq(edgefirst_msgs_target_get_id(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_target_get_state(NULL), 0);
    cr_assert_eq(edgefirst_msgs_target_get_sources(NULL), 0);
    cr_assert_null(edgefirst_msgs_target_get_label(NULL));
    cr_assert_float_eq(edgefirst_msgs_target_get_confidence(NULL), 0.0f, 0.0);
    cr_assert_eq(edgefirst_msgs_target_get_track_id(NULL), 0u);
    double x = 7.0, y = 8.0, z = 9.0;
    edgefirst_msgs_target_get_position(NULL, &x, &y, &z);
    cr_assert(x == 7.0 && y == 8.0 && z == 9.0);
    edgefirst_msgs_target_get_velocity(NULL, &x, &y, &z);
    cr_assert(x == 7.0 && y == 8.0 && z == 9.0);
    float cov[4] = {7.0f, 7.0f, 7.0f, 7.0f};
    edgefirst_msgs_target_get_position_covariance(NULL, cov);
    cr_assert(cov[0] == 7.0f && cov[1] == 7.0f && cov[2] == 7.0f && cov[3] == 7.0f);
    cr_assert_float_eq(edgefirst_msgs_target_get_radius(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_target_get_standoff(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_target_get_unseen(NULL), 0.0f, 0.0);
    size_t out_len = 99;
    errno = 0;
    cr_assert_null(edgefirst_msgs_target_as_cdr(NULL, &out_len));
    cr_assert_eq(out_len, 0u);
    cr_assert_eq(errno, 0);

    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Target.cdr", &len);
    cr_assert_not_null(b);
    edgefirst_msgs_target_t *v = edgefirst_msgs_target_from_cdr(b, len);
    cr_assert_not_null(v);
    edgefirst_msgs_target_get_position(v, NULL, &y, NULL);
    cr_assert(y == -0.75);
    edgefirst_msgs_target_get_velocity(v, &x, NULL, NULL);
    cr_assert(x == 0.5);
    edgefirst_msgs_target_get_position_covariance(v, NULL);
    edgefirst_msgs_target_free(v);
    free(b);
}

Test(memory_safety, edgefirst_msgs_target_free_rejects_parent_borrowed) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus.cdr", &len);
    cr_assert_not_null(b);
    edgefirst_msgs_planner_status_t *parent = edgefirst_msgs_planner_status_from_cdr(b, len);
    cr_assert_not_null(parent);

    const edgefirst_msgs_target_t *borrowed = edgefirst_msgs_planner_status_get_target(parent);
    cr_assert_not_null(borrowed);
    cr_assert_str_eq(edgefirst_msgs_target_get_label(borrowed), "person");

    errno = 0;
    edgefirst_msgs_target_free((edgefirst_msgs_target_t *) borrowed);
    cr_assert_eq(errno, EINVAL,
                 "edgefirst_msgs_target_free on a parent-borrowed handle must set errno=EINVAL");

    const edgefirst_msgs_target_t *again = edgefirst_msgs_planner_status_get_target(parent);
    cr_assert_eq(again, borrowed, "parent-borrowed pointer must be stable");
    cr_assert_str_eq(edgefirst_msgs_target_get_label(again), "person");

    size_t cdr_len = 99;
    errno = 0;
    cr_assert_null(edgefirst_msgs_target_as_cdr(borrowed, &cdr_len));
    cr_assert_eq(cdr_len, 0u);
    cr_assert_eq(errno, EINVAL,
                 "edgefirst_msgs_target_as_cdr on a parent-borrowed handle must set errno=EINVAL");

    edgefirst_msgs_planner_status_free(parent);
    free(b);
}

Test(memory_safety, edgefirst_msgs_target_free_still_frees_standalone) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Target.cdr", &len);
    cr_assert_not_null(b);
    edgefirst_msgs_target_t *owned = edgefirst_msgs_target_from_cdr(b, len);
    cr_assert_not_null(owned);
    errno = 0;
    edgefirst_msgs_target_free(owned);
    cr_assert_eq(errno, 0, "edgefirst_msgs_target_free on a standalone handle must not set errno");
    free(b);
}

// ============================================================================
// CostmapStatus Tests
// ============================================================================

// `last_change` is borrowed by the returned builder.
static edgefirst_msgs_costmap_status_builder_t *
costmap_status_golden_builder(const edgefirst_msgs_reason_elem_t *last_change) {
    edgefirst_msgs_costmap_status_builder_t *b = edgefirst_msgs_costmap_status_builder_new();
    if (!b) return NULL;
    edgefirst_msgs_costmap_status_builder_set_stamp(b, 1234567890, 123456789);
    if (edgefirst_msgs_costmap_status_builder_set_frame_id(b, "test_frame") != 0 ||
        edgefirst_msgs_costmap_status_builder_set_last_change(b, last_change) != 0) {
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
    edgefirst_msgs_costmap_status_builder_set_map_stamp(b, 1234567100, 750);
    edgefirst_msgs_costmap_status_builder_set_last_change_stamp(b, 1234567800, 250);
    edgefirst_msgs_costmap_status_builder_set_blind_range(b, 0.875f);
    edgefirst_msgs_costmap_status_builder_set_tracks(b, 5);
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
    cr_assert_eq(edgefirst_msgs_costmap_status_get_map_stamp_sec(v), 1234567100);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_map_stamp_nanosec(v), 750u);
    edgefirst_msgs_reason_elem_t last_change = reason_poses_lost();
    assert_reason(edgefirst_msgs_costmap_status_get_last_change(v), &last_change);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_last_change_stamp_sec(v), 1234567800);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_last_change_stamp_nanosec(v), 250u);
    cr_assert_float_eq(edgefirst_msgs_costmap_status_get_blind_range(v), 0.875f, 1e-6);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_tracks(v), 5u);
    size_t cdr_len = 0;
    const uint8_t *cdr = edgefirst_msgs_costmap_status_as_cdr(v, &cdr_len);
    cr_assert_eq(cdr, b);
    cr_assert_eq(cdr_len, len);
    edgefirst_msgs_costmap_status_free(v);
    free(b);
}

Test(edgefirst_msgs, costmap_status_from_empty_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/CostmapStatus_empty.cdr", &len);
    cr_assert_not_null(b, "failed to load CostmapStatus_empty fixture");
    edgefirst_msgs_costmap_status_t *v = edgefirst_msgs_costmap_status_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_str_eq(edgefirst_msgs_costmap_status_get_frame_id(v), "");
    cr_assert_eq(edgefirst_msgs_costmap_status_get_map_stamp_sec(v), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_map_stamp_nanosec(v), 0u);
    edgefirst_msgs_reason_elem_t unset = reason_unset();
    assert_reason(edgefirst_msgs_costmap_status_get_last_change(v), &unset);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_last_change_stamp_sec(v), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_last_change_stamp_nanosec(v), 0u);
    cr_assert(isnan(edgefirst_msgs_costmap_status_get_blind_range(v)));
    cr_assert_eq(edgefirst_msgs_costmap_status_get_tracks(v), 0u);
    edgefirst_msgs_costmap_status_free(v);
    free(b);
}

Test(edgefirst_msgs, costmap_status_builder_build_matches_golden) {
    edgefirst_msgs_reason_elem_t last_change = reason_poses_lost();
    edgefirst_msgs_costmap_status_builder_t *b = costmap_status_golden_builder(&last_change);
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/CostmapStatus.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_costmap_status_builder_free(b);
}

Test(edgefirst_msgs, costmap_status_builder_encode_into_matches_golden) {
    edgefirst_msgs_reason_elem_t last_change = reason_poses_lost();
    edgefirst_msgs_costmap_status_builder_t *b = costmap_status_golden_builder(&last_change);
    cr_assert_not_null(b);
    uint8_t buf[256];
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_encode_into(b, buf, sizeof(buf), &len), 0);
    assert_matches_fixture(buf, len, "testdata/cdr/edgefirst_msgs/CostmapStatus.cdr");

    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_encode_into(b, buf, len - 1, &len), -1);
    cr_assert_eq(errno, ENOBUFS);

    edgefirst_msgs_costmap_status_builder_free(b);
}

Test(edgefirst_msgs, costmap_status_builder_defaults) {
    edgefirst_msgs_costmap_status_builder_t *b = edgefirst_msgs_costmap_status_builder_new();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/CostmapStatus_empty.cdr");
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
    cr_assert_eq(edgefirst_msgs_reason_get_code(edgefirst_msgs_costmap_status_get_last_change(v)),
                 EDGEFIRST_MSGS_REASON_CODE_NONE);
    cr_assert(isnan(edgefirst_msgs_costmap_status_get_blind_range(v)));
    cr_assert_eq(edgefirst_msgs_costmap_status_get_tracks(v), 0u);
    edgefirst_msgs_costmap_status_free(v);
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_costmap_status_builder_free(b);
}

Test(edgefirst_msgs, costmap_status_builder_last_change_null_selects_unset) {
    edgefirst_msgs_reason_elem_t last_change = reason_poses_lost();
    edgefirst_msgs_costmap_status_builder_t *b = edgefirst_msgs_costmap_status_builder_new();
    cr_assert_not_null(b);
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_set_last_change(b, &last_change), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_set_last_change(b, NULL), 0);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/CostmapStatus_empty.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_costmap_status_builder_free(b);
}

Test(edgefirst_msgs, costmap_status_builder_null_args) {
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_set_frame_id(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);
    edgefirst_msgs_reason_elem_t reason = reason_unset();
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_set_last_change(NULL, &reason), -1);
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

    uint8_t buf[256];
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_encode_into(NULL, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_encode_into(b, NULL, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_encode_into(b, buf, sizeof(buf), NULL), -1);
    cr_assert_eq(errno, EINVAL);

    reason.label = NULL;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_set_last_change(b, &reason), 0);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_build(b, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_builder_encode_into(b, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_costmap_status_builder_set_stamp(NULL, 1, 2);
    edgefirst_msgs_costmap_status_builder_set_reset_stamp(NULL, 1, 2);
    edgefirst_msgs_costmap_status_builder_set_scans_processed(NULL, 1);
    edgefirst_msgs_costmap_status_builder_set_trusted_range(NULL, 1.0f);
    edgefirst_msgs_costmap_status_builder_set_imu_health(NULL, 1);
    edgefirst_msgs_costmap_status_builder_set_map_stamp(NULL, 1, 2);
    edgefirst_msgs_costmap_status_builder_set_last_change_stamp(NULL, 1, 2);
    edgefirst_msgs_costmap_status_builder_set_blind_range(NULL, 1.0f);
    edgefirst_msgs_costmap_status_builder_set_tracks(NULL, 1);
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
    cr_assert_eq(edgefirst_msgs_costmap_status_set_map_stamp(b, len, 50, 60), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_set_last_change_stamp(b, len, 70, 80), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_set_blind_range(b, len, 1.75f), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_set_tracks(b, len, 106), 0);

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
    cr_assert_eq(edgefirst_msgs_costmap_status_get_map_stamp_sec(v), 50);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_map_stamp_nanosec(v), 60u);
    edgefirst_msgs_reason_elem_t last_change = reason_poses_lost();
    assert_reason(edgefirst_msgs_costmap_status_get_last_change(v), &last_change);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_last_change_stamp_sec(v), 70);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_last_change_stamp_nanosec(v), 80u);
    cr_assert_float_eq(edgefirst_msgs_costmap_status_get_blind_range(v), 1.75f, 1e-6);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_tracks(v), 106u);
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
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_set_map_stamp(NULL, 0, 1, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_set_last_change_stamp(NULL, 0, 1, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_set_blind_range(NULL, 0, 1.0f), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_set_tracks(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);

    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/CostmapStatus.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_set_flags(b, len - 1, 1), -1);
    cr_assert_eq(errno, EBADMSG);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_costmap_status_set_tracks(b, len - 1, 1), -1);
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
    cr_assert_eq(edgefirst_msgs_costmap_status_get_map_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_map_stamp_nanosec(NULL), 0u);
    errno = 0;
    cr_assert_null(edgefirst_msgs_costmap_status_get_last_change(NULL));
    cr_assert_eq(errno, EINVAL);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_last_change_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_last_change_stamp_nanosec(NULL), 0u);
    cr_assert_float_eq(edgefirst_msgs_costmap_status_get_blind_range(NULL), 0.0f, 0.0);
    cr_assert_eq(edgefirst_msgs_costmap_status_get_tracks(NULL), 0u);
    size_t out_len = 99;
    cr_assert_null(edgefirst_msgs_costmap_status_as_cdr(NULL, &out_len));
    cr_assert_eq(out_len, 0u);
}

// ============================================================================
// PlannerStatus Tests
// ============================================================================

// `cause`, `last_change`, `advisories` and `target` are borrowed by the returned builder.
static edgefirst_msgs_planner_status_builder_t *
planner_status_golden_builder(const edgefirst_msgs_reason_elem_t *cause,
                              const edgefirst_msgs_reason_elem_t *last_change,
                              const edgefirst_msgs_reason_elem_t *advisories, size_t advisories_count,
                              const edgefirst_msgs_target_elem_t *target) {
    edgefirst_msgs_planner_status_builder_t *b = edgefirst_msgs_planner_status_builder_new();
    if (!b) return NULL;
    edgefirst_msgs_planner_status_builder_set_stamp(b, 1234567890, 123456789);
    if (edgefirst_msgs_planner_status_builder_set_frame_id(b, "test_frame") != 0 ||
        edgefirst_msgs_planner_status_builder_set_cause(b, cause) != 0 ||
        edgefirst_msgs_planner_status_builder_set_last_change(b, last_change) != 0 ||
        edgefirst_msgs_planner_status_builder_set_advisories(b, advisories, advisories_count) != 0 ||
        edgefirst_msgs_planner_status_builder_set_target(b, target) != 0) {
        edgefirst_msgs_planner_status_builder_free(b);
        return NULL;
    }
    edgefirst_msgs_planner_status_builder_set_reset_stamp(b, 1234567000, 500);
    edgefirst_msgs_planner_status_builder_set_plans(b, 345);
    edgefirst_msgs_planner_status_builder_set_failed_checks(b, 12);
    edgefirst_msgs_planner_status_builder_set_inputs_skipped(b, 4);
    edgefirst_msgs_planner_status_builder_set_changes(b, 9);
    edgefirst_msgs_planner_status_builder_set_reroutes(b, 3);
    edgefirst_msgs_planner_status_builder_set_holds(b, 6);
    edgefirst_msgs_planner_status_builder_set_length(b, 7.5f);
    edgefirst_msgs_planner_status_builder_set_cost(b, 9.25f);
    edgefirst_msgs_planner_status_builder_set_known_free_length(b, 3.25f);
    edgefirst_msgs_planner_status_builder_set_speed_limit(b, 0.75f);
    edgefirst_msgs_planner_status_builder_set_time_to_collision(b, 2.5f);
    edgefirst_msgs_planner_status_builder_set_state(b, EDGEFIRST_MSGS_PLANNER_STATUS_STATE_REPLANNING);
    edgefirst_msgs_planner_status_builder_set_speed_limit_term(
        b, EDGEFIRST_MSGS_PLANNER_STATUS_TERM_TIME_TO_COLLISION);
    edgefirst_msgs_planner_status_builder_set_last_change_stamp(b, 1234567800, 250);
    edgefirst_msgs_planner_status_builder_set_suggested_goal(b, 4.5, -2.25, 0.0);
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
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_STATE_GOAL_REFUSED, 7);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_STATE_AT_TARGET, 8);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_TERM_NONE, 0);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_TERM_STOPPING_DISTANCE, 1);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_TERM_TIME_TO_COLLISION, 2);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_TERM_CLEARANCE, 3);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_TERM_CURVATURE, 4);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_TERM_YIELD, 5);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_TERM_SEEN_FLOOR, 6);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_TERM_TARGET, 7);
    cr_assert_eq(EDGEFIRST_MSGS_PLANNER_STATUS_TERM_PASSAGE, 8);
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
    cr_assert_eq(edgefirst_msgs_planner_status_get_changes(v), 9u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_reroutes(v), 3u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_holds(v), 6u);
    cr_assert_float_eq(edgefirst_msgs_planner_status_get_length(v), 7.5f, 1e-6);
    cr_assert_float_eq(edgefirst_msgs_planner_status_get_cost(v), 9.25f, 1e-6);
    cr_assert_float_eq(edgefirst_msgs_planner_status_get_known_free_length(v), 3.25f, 1e-6);
    cr_assert_float_eq(edgefirst_msgs_planner_status_get_speed_limit(v), 0.75f, 1e-6);
    cr_assert_float_eq(edgefirst_msgs_planner_status_get_time_to_collision(v), 2.5f, 1e-6);
    cr_assert_eq(edgefirst_msgs_planner_status_get_state(v), 4);
    cr_assert_eq(edgefirst_msgs_planner_status_get_speed_limit_term(v), 2);

    edgefirst_msgs_reason_elem_t cause = reason_path_blocked();
    edgefirst_msgs_reason_elem_t last_change = reason_rerouted();
    edgefirst_msgs_reason_elem_t advisories[PLANNER_GOLDEN_ADVISORIES];
    reason_golden_advisories(advisories);
    assert_reason(edgefirst_msgs_planner_status_get_cause(v), &cause);
    assert_reason(edgefirst_msgs_planner_status_get_last_change(v), &last_change);
    cr_assert_eq(edgefirst_msgs_planner_status_get_last_change_stamp_sec(v), 1234567800);
    cr_assert_eq(edgefirst_msgs_planner_status_get_last_change_stamp_nanosec(v), 250u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_advisories_len(v), PLANNER_GOLDEN_ADVISORIES);
    for (uint32_t i = 0; i < PLANNER_GOLDEN_ADVISORIES; i++) {
        assert_reason(edgefirst_msgs_planner_status_get_advisory(v, i), &advisories[i]);
    }
    errno = 0;
    cr_assert_null(edgefirst_msgs_planner_status_get_advisory(v, PLANNER_GOLDEN_ADVISORIES));
    cr_assert_eq(errno, EINVAL);
    double x = 0.0, y = 0.0, z = 1.0;
    edgefirst_msgs_planner_status_get_suggested_goal(v, &x, &y, &z);
    cr_assert(x == 4.5 && y == -2.25 && z == 0.0);
    edgefirst_msgs_target_elem_t target = target_followed();
    assert_target(edgefirst_msgs_planner_status_get_target(v), &target);

    size_t cdr_len = 0;
    const uint8_t *cdr = edgefirst_msgs_planner_status_as_cdr(v, &cdr_len);
    cr_assert_eq(cdr, b);
    cr_assert_eq(cdr_len, len);
    edgefirst_msgs_planner_status_free(v);
    free(b);
}

Test(edgefirst_msgs, planner_status_from_empty_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus_empty.cdr", &len);
    cr_assert_not_null(b, "failed to load PlannerStatus_empty fixture");
    edgefirst_msgs_planner_status_t *v = edgefirst_msgs_planner_status_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_str_eq(edgefirst_msgs_planner_status_get_frame_id(v), "");
    cr_assert_eq(edgefirst_msgs_planner_status_get_changes(v), 0u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_reroutes(v), 0u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_holds(v), 0u);
    cr_assert(isnan(edgefirst_msgs_planner_status_get_length(v)));
    cr_assert(isnan(edgefirst_msgs_planner_status_get_cost(v)));
    edgefirst_msgs_reason_elem_t unset = reason_unset();
    assert_reason(edgefirst_msgs_planner_status_get_cause(v), &unset);
    assert_reason(edgefirst_msgs_planner_status_get_last_change(v), &unset);
    cr_assert_eq(edgefirst_msgs_planner_status_get_last_change_stamp_sec(v), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_get_last_change_stamp_nanosec(v), 0u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_advisories_len(v), 0u);
    errno = 0;
    cr_assert_null(edgefirst_msgs_planner_status_get_advisory(v, 0));
    cr_assert_eq(errno, EINVAL);
    double x = 0.0, y = 0.0, z = 0.0;
    edgefirst_msgs_planner_status_get_suggested_goal(v, &x, &y, &z);
    cr_assert(isnan(x) && isnan(y) && isnan(z));
    edgefirst_msgs_target_elem_t none = target_none();
    assert_target(edgefirst_msgs_planner_status_get_target(v), &none);
    edgefirst_msgs_planner_status_free(v);
    free(b);
}

Test(edgefirst_msgs, planner_status_builder_build_matches_golden) {
    edgefirst_msgs_reason_elem_t cause = reason_path_blocked();
    edgefirst_msgs_reason_elem_t last_change = reason_rerouted();
    edgefirst_msgs_reason_elem_t advisories[PLANNER_GOLDEN_ADVISORIES];
    reason_golden_advisories(advisories);
    edgefirst_msgs_target_elem_t target = target_followed();
    edgefirst_msgs_planner_status_builder_t *b =
        planner_status_golden_builder(&cause, &last_change, advisories, PLANNER_GOLDEN_ADVISORIES, &target);
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/PlannerStatus.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_planner_status_builder_free(b);
}

Test(edgefirst_msgs, planner_status_builder_encode_into_matches_golden) {
    edgefirst_msgs_reason_elem_t cause = reason_path_blocked();
    edgefirst_msgs_reason_elem_t last_change = reason_rerouted();
    edgefirst_msgs_reason_elem_t advisories[PLANNER_GOLDEN_ADVISORIES];
    reason_golden_advisories(advisories);
    edgefirst_msgs_target_elem_t target = target_followed();
    edgefirst_msgs_planner_status_builder_t *b =
        planner_status_golden_builder(&cause, &last_change, advisories, PLANNER_GOLDEN_ADVISORIES, &target);
    cr_assert_not_null(b);
    uint8_t buf[1024];
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_encode_into(b, buf, sizeof(buf), &len), 0);
    assert_matches_fixture(buf, len, "testdata/cdr/edgefirst_msgs/PlannerStatus.cdr");

    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_encode_into(b, buf, len - 1, &len), -1);
    cr_assert_eq(errno, ENOBUFS);

    edgefirst_msgs_planner_status_builder_free(b);
}

Test(edgefirst_msgs, planner_status_builder_defaults) {
    edgefirst_msgs_planner_status_builder_t *b = edgefirst_msgs_planner_status_builder_new();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/PlannerStatus_empty.cdr");
    edgefirst_msgs_planner_status_t *v = edgefirst_msgs_planner_status_from_cdr(bytes, len);
    cr_assert_not_null(v);
    cr_assert_str_eq(edgefirst_msgs_planner_status_get_frame_id(v), "");
    cr_assert_eq(edgefirst_msgs_planner_status_get_plans(v), 0u);
    cr_assert(isnan(edgefirst_msgs_planner_status_get_known_free_length(v)));
    cr_assert(isnan(edgefirst_msgs_planner_status_get_speed_limit(v)));
    cr_assert(isnan(edgefirst_msgs_planner_status_get_time_to_collision(v)));
    cr_assert_eq(edgefirst_msgs_planner_status_get_state(v), EDGEFIRST_MSGS_PLANNER_STATUS_STATE_UNKNOWN);
    cr_assert_eq(edgefirst_msgs_planner_status_get_speed_limit_term(v), EDGEFIRST_MSGS_PLANNER_STATUS_TERM_NONE);
    cr_assert(isnan(edgefirst_msgs_planner_status_get_length(v)));
    cr_assert(isnan(edgefirst_msgs_planner_status_get_cost(v)));
    cr_assert_eq(edgefirst_msgs_reason_get_code(edgefirst_msgs_planner_status_get_cause(v)),
                 EDGEFIRST_MSGS_REASON_CODE_NONE);
    cr_assert_eq(edgefirst_msgs_planner_status_get_advisories_len(v), 0u);
    cr_assert_eq(edgefirst_msgs_target_get_state(edgefirst_msgs_planner_status_get_target(v)),
                 EDGEFIRST_MSGS_TARGET_STATE_NONE);
    edgefirst_msgs_planner_status_free(v);
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_planner_status_builder_free(b);
}

Test(edgefirst_msgs, planner_status_builder_reasons_null_select_unset) {
    edgefirst_msgs_reason_elem_t reason = reason_path_blocked();
    edgefirst_msgs_planner_status_builder_t *b = edgefirst_msgs_planner_status_builder_new();
    cr_assert_not_null(b);
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_cause(b, &reason), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_last_change(b, &reason), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_advisories(b, &reason, 1), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_cause(b, NULL), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_last_change(b, NULL), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_advisories(b, NULL, 0), 0);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/PlannerStatus_empty.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_planner_status_builder_free(b);
}

Test(edgefirst_msgs, planner_status_builder_target_null_selects_none) {
    edgefirst_msgs_target_elem_t target = target_followed();
    edgefirst_msgs_planner_status_builder_t *b = edgefirst_msgs_planner_status_builder_new();
    cr_assert_not_null(b);
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_target(b, &target), 0);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_build(b, &bytes, &len), 0);
    edgefirst_msgs_planner_status_t *v = edgefirst_msgs_planner_status_from_cdr(bytes, len);
    cr_assert_not_null(v);
    assert_target(edgefirst_msgs_planner_status_get_target(v), &target);
    edgefirst_msgs_planner_status_free(v);
    edgefirst_schemas_bytes_free(bytes, len);

    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_target(b, NULL), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/PlannerStatus_empty.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_planner_status_builder_free(b);
}

Test(edgefirst_msgs, planner_status_builder_target_invalid_strings) {
    const char bad_utf8[] = {(char) 0xFF, 0};
    const char *const bad[] = {NULL, bad_utf8};
    edgefirst_msgs_planner_status_builder_t *b = edgefirst_msgs_planner_status_builder_new();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    uint8_t buf[512];
    for (size_t i = 0; i < 2; i++) {
        edgefirst_msgs_target_elem_t target = target_none();
        target.frame_id = bad[i];
        cr_assert_eq(edgefirst_msgs_planner_status_builder_set_target(b, &target), 0);
        errno = 0;
        cr_assert_eq(edgefirst_msgs_planner_status_builder_build(b, &bytes, &len), -1);
        cr_assert_eq(errno, EINVAL);
        errno = 0;
        cr_assert_eq(edgefirst_msgs_planner_status_builder_encode_into(b, buf, sizeof(buf), &len), -1);
        cr_assert_eq(errno, EINVAL);

        target = target_none();
        target.label = bad[i];
        cr_assert_eq(edgefirst_msgs_planner_status_builder_set_target(b, &target), 0);
        errno = 0;
        cr_assert_eq(edgefirst_msgs_planner_status_builder_build(b, &bytes, &len), -1);
        cr_assert_eq(errno, EINVAL);
        errno = 0;
        cr_assert_eq(edgefirst_msgs_planner_status_builder_encode_into(b, buf, sizeof(buf), &len), -1);
        cr_assert_eq(errno, EINVAL);
    }
    edgefirst_msgs_planner_status_builder_free(b);
}

Test(edgefirst_msgs, planner_status_builder_null_args) {
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_frame_id(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);
    edgefirst_msgs_reason_elem_t reason = reason_unset();
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_cause(NULL, &reason), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_last_change(NULL, &reason), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_advisories(NULL, &reason, 1), -1);
    cr_assert_eq(errno, EINVAL);
    edgefirst_msgs_target_elem_t target = target_none();
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_target(NULL, &target), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_planner_status_builder_t *b = edgefirst_msgs_planner_status_builder_new();
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_frame_id(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_advisories(b, NULL, 2), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t *bytes = NULL;
    size_t len = 0;
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_build(NULL, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_build(b, &bytes, NULL), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t buf[512];
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_encode_into(NULL, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_encode_into(b, NULL, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_encode_into(b, buf, sizeof(buf), NULL), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_reason_elem_t advisories[2] = {reason_unset(), reason_unset()};
    advisories[1].label = NULL;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_advisories(b, advisories, 2), 0);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_build(b, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_encode_into(b, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_advisories(b, NULL, 0), 0);

    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_cause(b, &advisories[1]), 0);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_build(b, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_cause(b, NULL), 0);

    cr_assert_eq(edgefirst_msgs_planner_status_builder_set_last_change(b, &advisories[1]), 0);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_builder_build(b, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_planner_status_builder_set_stamp(NULL, 1, 2);
    edgefirst_msgs_planner_status_builder_set_reset_stamp(NULL, 1, 2);
    edgefirst_msgs_planner_status_builder_set_plans(NULL, 1);
    edgefirst_msgs_planner_status_builder_set_speed_limit(NULL, 1.0f);
    edgefirst_msgs_planner_status_builder_set_state(NULL, 1);
    edgefirst_msgs_planner_status_builder_set_changes(NULL, 1);
    edgefirst_msgs_planner_status_builder_set_reroutes(NULL, 1);
    edgefirst_msgs_planner_status_builder_set_holds(NULL, 1);
    edgefirst_msgs_planner_status_builder_set_length(NULL, 1.0f);
    edgefirst_msgs_planner_status_builder_set_cost(NULL, 1.0f);
    edgefirst_msgs_planner_status_builder_set_last_change_stamp(NULL, 1, 2);
    edgefirst_msgs_planner_status_builder_set_suggested_goal(NULL, 1.0, 2.0, 3.0);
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
                     b, len, EDGEFIRST_MSGS_PLANNER_STATUS_STATE_GOAL_REFUSED), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_set_speed_limit_term(
                     b, len, EDGEFIRST_MSGS_PLANNER_STATUS_TERM_YIELD), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_set_changes(b, len, 204), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_set_reroutes(b, len, 205), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_set_holds(b, len, 206), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_set_length(b, len, 12.5f), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_set_cost(b, len, 14.25f), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_set_last_change_stamp(b, len, 50, 60), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_set_suggested_goal(b, len, 1.5, -2.5, 0.25), 0);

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
    cr_assert_eq(edgefirst_msgs_planner_status_get_state(v), EDGEFIRST_MSGS_PLANNER_STATUS_STATE_GOAL_REFUSED);
    cr_assert_eq(edgefirst_msgs_planner_status_get_speed_limit_term(v), EDGEFIRST_MSGS_PLANNER_STATUS_TERM_YIELD);
    cr_assert_eq(edgefirst_msgs_planner_status_get_changes(v), 204u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_reroutes(v), 205u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_holds(v), 206u);
    cr_assert_float_eq(edgefirst_msgs_planner_status_get_length(v), 12.5f, 1e-6);
    cr_assert_float_eq(edgefirst_msgs_planner_status_get_cost(v), 14.25f, 1e-6);
    edgefirst_msgs_reason_elem_t cause = reason_path_blocked();
    edgefirst_msgs_reason_elem_t last_change = reason_rerouted();
    edgefirst_msgs_reason_elem_t advisories[PLANNER_GOLDEN_ADVISORIES];
    reason_golden_advisories(advisories);
    assert_reason(edgefirst_msgs_planner_status_get_cause(v), &cause);
    assert_reason(edgefirst_msgs_planner_status_get_last_change(v), &last_change);
    cr_assert_eq(edgefirst_msgs_planner_status_get_last_change_stamp_sec(v), 50);
    cr_assert_eq(edgefirst_msgs_planner_status_get_last_change_stamp_nanosec(v), 60u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_advisories_len(v), PLANNER_GOLDEN_ADVISORIES);
    assert_reason(edgefirst_msgs_planner_status_get_advisory(v, 2), &advisories[2]);
    double x = 0.0, y = 0.0, z = 0.0;
    edgefirst_msgs_planner_status_get_suggested_goal(v, &x, &y, &z);
    cr_assert(x == 1.5 && y == -2.5 && z == 0.25);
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
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_set_changes(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_set_reroutes(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_set_holds(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_set_length(NULL, 0, 1.0f), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_set_cost(NULL, 0, 1.0f), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_set_last_change_stamp(NULL, 0, 1, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_set_suggested_goal(NULL, 0, 1.0, 2.0, 3.0), -1);
    cr_assert_eq(errno, EINVAL);

    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_set_plans(b, len - 1, 1), -1);
    cr_assert_eq(errno, EBADMSG);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_planner_status_set_suggested_goal(b, len - 1, 1.0, 2.0, 3.0), -1);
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
    cr_assert_eq(edgefirst_msgs_planner_status_get_changes(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_reroutes(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_holds(NULL), 0u);
    cr_assert_float_eq(edgefirst_msgs_planner_status_get_length(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_planner_status_get_cost(NULL), 0.0f, 0.0);
    errno = 0;
    cr_assert_null(edgefirst_msgs_planner_status_get_cause(NULL));
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_null(edgefirst_msgs_planner_status_get_last_change(NULL));
    cr_assert_eq(errno, EINVAL);
    cr_assert_eq(edgefirst_msgs_planner_status_get_last_change_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_planner_status_get_last_change_stamp_nanosec(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_planner_status_get_advisories_len(NULL), 0u);
    errno = 0;
    cr_assert_null(edgefirst_msgs_planner_status_get_advisory(NULL, 0));
    cr_assert_eq(errno, EINVAL);
    double x = 7.0, y = 8.0, z = 9.0;
    edgefirst_msgs_planner_status_get_suggested_goal(NULL, &x, &y, &z);
    cr_assert(x == 7.0 && y == 8.0 && z == 9.0);
    errno = 0;
    cr_assert_null(edgefirst_msgs_planner_status_get_target(NULL));
    cr_assert_eq(errno, EINVAL);
    size_t out_len = 99;
    cr_assert_null(edgefirst_msgs_planner_status_as_cdr(NULL, &out_len));
    cr_assert_eq(out_len, 0u);
}

// ============================================================================
// ObstacleTrack Tests
// ============================================================================

static const double person_prediction[] = {2.75, -1.125, 0.0, 3.0, -1.0, 0.0, 3.25, -0.875, 0.0};
static const float person_prediction_sigma[] = {0.125f, 0.25f, 0.5f};
static const double forklift_prediction[] = {4.0, -2.0, 0.0};
static const float forklift_prediction_sigma[] = {0.75f};

static edgefirst_msgs_obstacle_track_elem_t track_unset(void) {
    edgefirst_msgs_obstacle_track_elem_t e;
    edgefirst_msgs_obstacle_track_elem_init(&e);
    return e;
}

static void set_cov(float cov[4], float a, float b, float c, float d) {
    cov[0] = a;
    cov[1] = b;
    cov[2] = c;
    cov[3] = d;
}

// Track of ObstacleTrack.cdr and the first track of ObstacleTrackArray.cdr.
static edgefirst_msgs_obstacle_track_elem_t track_person(void) {
    edgefirst_msgs_obstacle_track_elem_t e = track_unset();
    e.id = 17;
    e.camera_track_id = 42;
    e.state = EDGEFIRST_MSGS_OBSTACLE_TRACK_STATE_CONFIRMED;
    e.sources = EDGEFIRST_MSGS_OBSTACLE_TRACK_SOURCE_LIDAR | EDGEFIRST_MSGS_OBSTACLE_TRACK_SOURCE_CAMERA;
    e.dynamic = true;
    e.label = "person";
    e.confidence = 0.875f;
    e.position_x = 2.5;
    e.position_y = -1.25;
    e.position_z = 0.0;
    e.velocity_x = 0.5;
    e.velocity_y = 0.25;
    e.velocity_z = 0.0;
    set_cov(e.position_covariance, 0.5f, 0.125f, 0.125f, 0.25f);
    set_cov(e.velocity_covariance, 1.0f, -0.0625f, -0.0625f, 2.0f);
    e.radius = 0.375f;
    e.expected_radius = 0.25f;
    e.length = 0.625f;
    e.width = 0.3125f;
    e.heading = -2.5f;
    e.height = 1.75f;
    e.points = 57;
    e.age = 12.5f;
    e.unseen = 0.0f;
    e.prediction_step = 0.5f;
    e.prediction = person_prediction;
    e.prediction_count = 3;
    e.prediction_sigma = person_prediction_sigma;
    e.prediction_sigma_count = 3;
    return e;
}

// Second track of ObstacleTrackArray.cdr.
static edgefirst_msgs_obstacle_track_elem_t track_forklift(void) {
    edgefirst_msgs_obstacle_track_elem_t e = track_unset();
    e.id = 23;
    e.camera_track_id = 0;
    e.state = EDGEFIRST_MSGS_OBSTACLE_TRACK_STATE_COASTING;
    e.sources = EDGEFIRST_MSGS_OBSTACLE_TRACK_SOURCE_LIDAR;
    e.dynamic = true;
    e.label = "forklift";
    e.confidence = 0.5f;
    e.position_x = 5.5;
    e.position_y = -2.0;
    e.position_z = 0.0;
    e.velocity_x = -1.5;
    e.velocity_y = 0.0;
    e.velocity_z = 0.0;
    set_cov(e.position_covariance, 0.25f, 0.0f, 0.0f, 0.25f);
    set_cov(e.velocity_covariance, 0.5f, 0.0f, 0.0f, 0.5f);
    e.radius = 1.25f;
    e.expected_radius = 1.5f;
    e.length = 2.0f;
    e.width = 1.125f;
    e.heading = 3.0f;
    e.height = 2.25f;
    e.points = 0;
    e.age = 3.5f;
    e.unseen = 0.75f;
    e.prediction_step = 1.0f;
    e.prediction = forklift_prediction;
    e.prediction_count = 1;
    e.prediction_sigma = forklift_prediction_sigma;
    e.prediction_sigma_count = 1;
    return e;
}

// Third track of ObstacleTrackArray.cdr.
static edgefirst_msgs_obstacle_track_elem_t track_unlabelled(void) {
    edgefirst_msgs_obstacle_track_elem_t e = track_unset();
    e.id = 24;
    e.state = EDGEFIRST_MSGS_OBSTACLE_TRACK_STATE_TENTATIVE;
    e.sources = EDGEFIRST_MSGS_OBSTACLE_TRACK_SOURCE_RADAR;
    e.position_x = -1.0;
    e.position_y = 0.5;
    e.position_z = 0.0;
    e.radius = 0.125f;
    e.points = 3;
    e.age = 0.25f;
    e.unseen = 0.0f;
    return e;
}

// Asserts that every field of `t` equals the matching field of `want`.
static void assert_track(const edgefirst_msgs_obstacle_track_t *t,
                         const edgefirst_msgs_obstacle_track_elem_t *want) {
    cr_assert_not_null(t);
    cr_assert_eq(edgefirst_msgs_obstacle_track_get_id(t), want->id);
    cr_assert_eq(edgefirst_msgs_obstacle_track_get_camera_track_id(t), want->camera_track_id);
    cr_assert_eq(edgefirst_msgs_obstacle_track_get_state(t), want->state);
    cr_assert_eq(edgefirst_msgs_obstacle_track_get_sources(t), want->sources);
    cr_assert_eq(edgefirst_msgs_obstacle_track_get_dynamic(t), want->dynamic);
    cr_assert_str_eq(edgefirst_msgs_obstacle_track_get_label(t), want->label);
    cr_assert(same_f32(edgefirst_msgs_obstacle_track_get_confidence(t), want->confidence));
    double x = 0.0, y = 0.0, z = 0.0;
    edgefirst_msgs_obstacle_track_get_position(t, &x, &y, &z);
    cr_assert(same_f64(x, want->position_x));
    cr_assert(same_f64(y, want->position_y));
    cr_assert(same_f64(z, want->position_z));
    edgefirst_msgs_obstacle_track_get_velocity(t, &x, &y, &z);
    cr_assert(same_f64(x, want->velocity_x));
    cr_assert(same_f64(y, want->velocity_y));
    cr_assert(same_f64(z, want->velocity_z));
    float cov[4] = {0};
    edgefirst_msgs_obstacle_track_get_position_covariance(t, cov);
    for (int i = 0; i < 4; i++) cr_assert(same_f32(cov[i], want->position_covariance[i]));
    edgefirst_msgs_obstacle_track_get_velocity_covariance(t, cov);
    for (int i = 0; i < 4; i++) cr_assert(same_f32(cov[i], want->velocity_covariance[i]));
    cr_assert(same_f32(edgefirst_msgs_obstacle_track_get_radius(t), want->radius));
    cr_assert(same_f32(edgefirst_msgs_obstacle_track_get_expected_radius(t), want->expected_radius));
    cr_assert(same_f32(edgefirst_msgs_obstacle_track_get_length(t), want->length));
    cr_assert(same_f32(edgefirst_msgs_obstacle_track_get_width(t), want->width));
    cr_assert(same_f32(edgefirst_msgs_obstacle_track_get_heading(t), want->heading));
    cr_assert(same_f32(edgefirst_msgs_obstacle_track_get_height(t), want->height));
    cr_assert_eq(edgefirst_msgs_obstacle_track_get_points(t), want->points);
    cr_assert(same_f32(edgefirst_msgs_obstacle_track_get_age(t), want->age));
    cr_assert(same_f32(edgefirst_msgs_obstacle_track_get_unseen(t), want->unseen));
    cr_assert(same_f32(edgefirst_msgs_obstacle_track_get_prediction_step(t), want->prediction_step));

    uint32_t n = edgefirst_msgs_obstacle_track_get_prediction_len(t);
    cr_assert_eq(n, want->prediction_count);
    for (uint32_t i = 0; i < n; i++) {
        cr_assert_eq(edgefirst_msgs_obstacle_track_get_prediction(t, i, &x, &y, &z), 0);
        cr_assert(x == want->prediction[3 * i] && y == want->prediction[3 * i + 1] &&
                  z == want->prediction[3 * i + 2]);
    }
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_get_prediction(t, n, &x, &y, &z), -1);
    cr_assert_eq(errno, EINVAL);

    size_t sigma_len = 99;
    const float *sigma = edgefirst_msgs_obstacle_track_get_prediction_sigma(t, &sigma_len);
    cr_assert_eq(sigma_len, want->prediction_sigma_count);
    for (size_t i = 0; i < sigma_len; i++) cr_assert(sigma[i] == want->prediction_sigma[i]);
}

static edgefirst_msgs_obstacle_track_builder_t *obstacle_track_golden_builder(void) {
    static const float position_covariance[4] = {0.5f, 0.125f, 0.125f, 0.25f};
    static const float velocity_covariance[4] = {1.0f, -0.0625f, -0.0625f, 2.0f};
    edgefirst_msgs_obstacle_track_builder_t *b = edgefirst_msgs_obstacle_track_builder_new();
    if (!b) return NULL;
    edgefirst_msgs_obstacle_track_builder_set_id(b, 17);
    edgefirst_msgs_obstacle_track_builder_set_camera_track_id(b, 42);
    edgefirst_msgs_obstacle_track_builder_set_state(b, EDGEFIRST_MSGS_OBSTACLE_TRACK_STATE_CONFIRMED);
    edgefirst_msgs_obstacle_track_builder_set_sources(
        b, EDGEFIRST_MSGS_OBSTACLE_TRACK_SOURCE_LIDAR | EDGEFIRST_MSGS_OBSTACLE_TRACK_SOURCE_CAMERA);
    edgefirst_msgs_obstacle_track_builder_set_dynamic(b, true);
    edgefirst_msgs_obstacle_track_builder_set_confidence(b, 0.875f);
    edgefirst_msgs_obstacle_track_builder_set_position(b, 2.5, -1.25, 0.0);
    edgefirst_msgs_obstacle_track_builder_set_velocity(b, 0.5, 0.25, 0.0);
    edgefirst_msgs_obstacle_track_builder_set_radius(b, 0.375f);
    edgefirst_msgs_obstacle_track_builder_set_expected_radius(b, 0.25f);
    edgefirst_msgs_obstacle_track_builder_set_length(b, 0.625f);
    edgefirst_msgs_obstacle_track_builder_set_width(b, 0.3125f);
    edgefirst_msgs_obstacle_track_builder_set_heading(b, -2.5f);
    edgefirst_msgs_obstacle_track_builder_set_height(b, 1.75f);
    edgefirst_msgs_obstacle_track_builder_set_points(b, 57);
    edgefirst_msgs_obstacle_track_builder_set_age(b, 12.5f);
    edgefirst_msgs_obstacle_track_builder_set_unseen(b, 0.0f);
    edgefirst_msgs_obstacle_track_builder_set_prediction_step(b, 0.5f);
    if (edgefirst_msgs_obstacle_track_builder_set_label(b, "person") != 0 ||
        edgefirst_msgs_obstacle_track_builder_set_position_covariance(b, position_covariance) != 0 ||
        edgefirst_msgs_obstacle_track_builder_set_velocity_covariance(b, velocity_covariance) != 0 ||
        edgefirst_msgs_obstacle_track_builder_set_prediction(b, person_prediction, 3) != 0 ||
        edgefirst_msgs_obstacle_track_builder_set_prediction_sigma(b, person_prediction_sigma, 3) != 0) {
        edgefirst_msgs_obstacle_track_builder_free(b);
        return NULL;
    }
    return b;
}

Test(edgefirst_msgs, obstacle_track_constants) {
    cr_assert_eq(EDGEFIRST_MSGS_OBSTACLE_TRACK_STATE_UNKNOWN, 0);
    cr_assert_eq(EDGEFIRST_MSGS_OBSTACLE_TRACK_STATE_TENTATIVE, 1);
    cr_assert_eq(EDGEFIRST_MSGS_OBSTACLE_TRACK_STATE_CONFIRMED, 2);
    cr_assert_eq(EDGEFIRST_MSGS_OBSTACLE_TRACK_STATE_COASTING, 3);
    cr_assert_eq(EDGEFIRST_MSGS_OBSTACLE_TRACK_SOURCE_LIDAR, 1);
    cr_assert_eq(EDGEFIRST_MSGS_OBSTACLE_TRACK_SOURCE_CAMERA, 2);
    cr_assert_eq(EDGEFIRST_MSGS_OBSTACLE_TRACK_SOURCE_RADAR, 4);
}

Test(edgefirst_msgs, obstacle_track_from_golden_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrack.cdr", &len);
    cr_assert_not_null(b, "failed to load ObstacleTrack fixture");
    edgefirst_msgs_obstacle_track_t *v = edgefirst_msgs_obstacle_track_from_cdr(b, len);
    edgefirst_msgs_obstacle_track_elem_t want = track_person();
    assert_track(v, &want);
    edgefirst_msgs_obstacle_track_free(v);
    free(b);
}

Test(edgefirst_msgs, obstacle_track_from_empty_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrack_empty.cdr", &len);
    cr_assert_not_null(b, "failed to load ObstacleTrack_empty fixture");
    edgefirst_msgs_obstacle_track_t *v = edgefirst_msgs_obstacle_track_from_cdr(b, len);
    edgefirst_msgs_obstacle_track_elem_t want = track_unset();
    assert_track(v, &want);
    edgefirst_msgs_obstacle_track_free(v);
    free(b);
}

Test(edgefirst_msgs, obstacle_track_builder_build_matches_golden) {
    edgefirst_msgs_obstacle_track_builder_t *b = obstacle_track_golden_builder();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/ObstacleTrack.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_obstacle_track_builder_free(b);
}

Test(edgefirst_msgs, obstacle_track_builder_encode_into_matches_golden) {
    edgefirst_msgs_obstacle_track_builder_t *b = obstacle_track_golden_builder();
    cr_assert_not_null(b);
    uint8_t buf[512];
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_encode_into(b, buf, sizeof(buf), &len), 0);
    assert_matches_fixture(buf, len, "testdata/cdr/edgefirst_msgs/ObstacleTrack.cdr");

    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_encode_into(b, buf, len - 1, &len), -1);
    cr_assert_eq(errno, ENOBUFS);

    edgefirst_msgs_obstacle_track_builder_free(b);
}

Test(edgefirst_msgs, obstacle_track_builder_defaults) {
    edgefirst_msgs_obstacle_track_builder_t *b = edgefirst_msgs_obstacle_track_builder_new();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/ObstacleTrack_empty.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_obstacle_track_builder_free(b);
}

Test(edgefirst_msgs, obstacle_track_elem_init) {
    edgefirst_msgs_obstacle_track_elem_t e;
    memset(&e, 0x5A, sizeof(e));
    edgefirst_msgs_obstacle_track_elem_init(&e);
    cr_assert_eq(e.id, 0u);
    cr_assert_eq(e.camera_track_id, 0u);
    cr_assert_eq(e.state, EDGEFIRST_MSGS_OBSTACLE_TRACK_STATE_UNKNOWN);
    cr_assert_eq(e.sources, 0);
    cr_assert_not(e.dynamic);
    cr_assert_str_eq(e.label, "");
    cr_assert(isnan(e.confidence));
    cr_assert(isnan(e.position_x) && isnan(e.position_y) && isnan(e.position_z));
    cr_assert(isnan(e.velocity_x) && isnan(e.velocity_y) && isnan(e.velocity_z));
    for (int i = 0; i < 4; i++) {
        cr_assert(isnan(e.position_covariance[i]) && isnan(e.velocity_covariance[i]));
    }
    cr_assert(isnan(e.radius) && isnan(e.expected_radius) && isnan(e.height));
    cr_assert(isnan(e.length) && isnan(e.width) && isnan(e.heading));
    cr_assert_eq(e.points, 0u);
    cr_assert(isnan(e.age) && isnan(e.unseen));
    cr_assert_float_eq(e.prediction_step, 0.0f, 0.0);
    cr_assert_null(e.prediction);
    cr_assert_eq(e.prediction_count, 0u);
    cr_assert_null(e.prediction_sigma);
    cr_assert_eq(e.prediction_sigma_count, 0u);
    edgefirst_msgs_obstacle_track_elem_init(NULL);
}

Test(edgefirst_msgs, obstacle_track_builder_null_args) {
    const float cov[4] = {0};
    const double xyz[3] = {0};
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_set_label(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_set_position_covariance(NULL, cov), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_set_velocity_covariance(NULL, cov), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_set_prediction(NULL, xyz, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_set_prediction_sigma(NULL, cov, 1), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_obstacle_track_builder_t *b = edgefirst_msgs_obstacle_track_builder_new();
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_set_label(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_set_position_covariance(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_set_velocity_covariance(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_set_prediction(b, NULL, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_set_prediction_sigma(b, NULL, 2), -1);
    cr_assert_eq(errno, EINVAL);
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_set_prediction(b, NULL, 0), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_set_prediction_sigma(b, NULL, 0), 0);

    uint8_t *bytes = NULL;
    size_t len = 0;
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_build(NULL, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_build(b, NULL, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_build(b, &bytes, NULL), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t buf[128];
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_encode_into(NULL, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_encode_into(b, NULL, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_builder_encode_into(b, buf, sizeof(buf), NULL), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_obstacle_track_builder_set_id(NULL, 1);
    edgefirst_msgs_obstacle_track_builder_set_camera_track_id(NULL, 1);
    edgefirst_msgs_obstacle_track_builder_set_state(NULL, 1);
    edgefirst_msgs_obstacle_track_builder_set_sources(NULL, 1);
    edgefirst_msgs_obstacle_track_builder_set_dynamic(NULL, true);
    edgefirst_msgs_obstacle_track_builder_set_confidence(NULL, 1.0f);
    edgefirst_msgs_obstacle_track_builder_set_position(NULL, 1.0, 2.0, 3.0);
    edgefirst_msgs_obstacle_track_builder_set_velocity(NULL, 1.0, 2.0, 3.0);
    edgefirst_msgs_obstacle_track_builder_set_radius(NULL, 1.0f);
    edgefirst_msgs_obstacle_track_builder_set_expected_radius(NULL, 1.0f);
    edgefirst_msgs_obstacle_track_builder_set_length(NULL, 1.0f);
    edgefirst_msgs_obstacle_track_builder_set_width(NULL, 1.0f);
    edgefirst_msgs_obstacle_track_builder_set_heading(NULL, 1.0f);
    edgefirst_msgs_obstacle_track_builder_set_height(NULL, 1.0f);
    edgefirst_msgs_obstacle_track_builder_set_points(NULL, 1);
    edgefirst_msgs_obstacle_track_builder_set_age(NULL, 1.0f);
    edgefirst_msgs_obstacle_track_builder_set_unseen(NULL, 1.0f);
    edgefirst_msgs_obstacle_track_builder_set_prediction_step(NULL, 1.0f);
    edgefirst_msgs_obstacle_track_builder_free(NULL);
    edgefirst_msgs_obstacle_track_builder_free(b);
}

Test(edgefirst_msgs, obstacle_track_in_place_setters) {
    const float position_covariance[4] = {1.0f, 2.0f, 3.0f, 4.0f};
    const float velocity_covariance[4] = {5.0f, 6.0f, 7.0f, 8.0f};
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrack.cdr", &len);
    cr_assert_not_null(b);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_id(b, len, 101), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_camera_track_id(b, len, 102), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_state(
                     b, len, EDGEFIRST_MSGS_OBSTACLE_TRACK_STATE_COASTING), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_sources(
                     b, len, EDGEFIRST_MSGS_OBSTACLE_TRACK_SOURCE_RADAR), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_dynamic(b, len, false), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_confidence(b, len, 0.25f), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_position(b, len, 7.0, 8.0, 9.0), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_velocity(b, len, 10.0, 11.0, 12.0), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_position_covariance(b, len, position_covariance), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_velocity_covariance(b, len, velocity_covariance), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_radius(b, len, 13.5f), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_expected_radius(b, len, 14.5f), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_length(b, len, 19.5f), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_width(b, len, 20.5f), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_heading(b, len, -1.5f), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_height(b, len, 15.5f), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_points(b, len, 103), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_age(b, len, 16.5f), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_unseen(b, len, 17.5f), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_prediction_step(b, len, 18.5f), 0);

    edgefirst_msgs_obstacle_track_elem_t want = track_person();
    want.id = 101;
    want.camera_track_id = 102;
    want.state = EDGEFIRST_MSGS_OBSTACLE_TRACK_STATE_COASTING;
    want.sources = EDGEFIRST_MSGS_OBSTACLE_TRACK_SOURCE_RADAR;
    want.dynamic = false;
    want.confidence = 0.25f;
    want.position_x = 7.0;
    want.position_y = 8.0;
    want.position_z = 9.0;
    want.velocity_x = 10.0;
    want.velocity_y = 11.0;
    want.velocity_z = 12.0;
    memcpy(want.position_covariance, position_covariance, sizeof(position_covariance));
    memcpy(want.velocity_covariance, velocity_covariance, sizeof(velocity_covariance));
    want.radius = 13.5f;
    want.expected_radius = 14.5f;
    want.length = 19.5f;
    want.width = 20.5f;
    want.heading = -1.5f;
    want.height = 15.5f;
    want.points = 103;
    want.age = 16.5f;
    want.unseen = 17.5f;
    want.prediction_step = 18.5f;
    edgefirst_msgs_obstacle_track_t *v = edgefirst_msgs_obstacle_track_from_cdr(b, len);
    assert_track(v, &want);
    edgefirst_msgs_obstacle_track_free(v);
    free(b);
}

Test(edgefirst_msgs, obstacle_track_in_place_setter_errors) {
    const float cov[4] = {0};
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_id(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_position(NULL, 0, 1.0, 2.0, 3.0), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_position_covariance(NULL, 0, cov), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_prediction_step(NULL, 0, 1.0f), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_heading(NULL, 0, 1.0f), -1);
    cr_assert_eq(errno, EINVAL);

    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrack.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_position_covariance(b, len, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_velocity_covariance(b, len, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_set_prediction_step(b, len - 1, 1.0f), -1);
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, obstacle_track_from_cdr_null) {
    errno = 0;
    cr_assert_null(edgefirst_msgs_obstacle_track_from_cdr(NULL, 100));
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, obstacle_track_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    cr_assert_null(edgefirst_msgs_obstacle_track_from_cdr(bad, sizeof(bad)));
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, obstacle_track_from_cdr_truncated) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrack.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_null(edgefirst_msgs_obstacle_track_from_cdr(b, len - 1));
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, obstacle_track_free_null) {
    edgefirst_msgs_obstacle_track_free(NULL);
}

Test(edgefirst_msgs, obstacle_track_getters_null) {
    cr_assert_eq(edgefirst_msgs_obstacle_track_get_id(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_obstacle_track_get_camera_track_id(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_obstacle_track_get_state(NULL), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_get_sources(NULL), 0);
    cr_assert_not(edgefirst_msgs_obstacle_track_get_dynamic(NULL));
    cr_assert_null(edgefirst_msgs_obstacle_track_get_label(NULL));
    cr_assert_float_eq(edgefirst_msgs_obstacle_track_get_confidence(NULL), 0.0f, 0.0);
    double x = 7.0, y = 8.0, z = 9.0;
    edgefirst_msgs_obstacle_track_get_position(NULL, &x, &y, &z);
    edgefirst_msgs_obstacle_track_get_velocity(NULL, &x, &y, &z);
    cr_assert(x == 7.0 && y == 8.0 && z == 9.0);
    float cov[4] = {5.0f, 5.0f, 5.0f, 5.0f};
    edgefirst_msgs_obstacle_track_get_position_covariance(NULL, cov);
    edgefirst_msgs_obstacle_track_get_velocity_covariance(NULL, cov);
    cr_assert(cov[0] == 5.0f && cov[3] == 5.0f);
    cr_assert_float_eq(edgefirst_msgs_obstacle_track_get_radius(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_obstacle_track_get_expected_radius(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_obstacle_track_get_length(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_obstacle_track_get_width(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_obstacle_track_get_heading(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_obstacle_track_get_height(NULL), 0.0f, 0.0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_get_points(NULL), 0u);
    cr_assert_float_eq(edgefirst_msgs_obstacle_track_get_age(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_obstacle_track_get_unseen(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_obstacle_track_get_prediction_step(NULL), 0.0f, 0.0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_get_prediction_len(NULL), 0u);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_get_prediction(NULL, 0, &x, &y, &z), -1);
    cr_assert_eq(errno, EINVAL);
    size_t out_len = 99;
    cr_assert_null(edgefirst_msgs_obstacle_track_get_prediction_sigma(NULL, &out_len));
    cr_assert_eq(out_len, 0u);

    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrack.cdr", &len);
    cr_assert_not_null(b);
    edgefirst_msgs_obstacle_track_t *v = edgefirst_msgs_obstacle_track_from_cdr(b, len);
    cr_assert_not_null(v);
    edgefirst_msgs_obstacle_track_get_position_covariance(v, NULL);
    edgefirst_msgs_obstacle_track_get_velocity_covariance(v, NULL);
    cr_assert_not_null(edgefirst_msgs_obstacle_track_get_prediction_sigma(v, NULL));
    cr_assert_eq(edgefirst_msgs_obstacle_track_get_prediction(v, 0, NULL, NULL, NULL), 0);
    edgefirst_msgs_obstacle_track_free(v);
    free(b);
}

Test(memory_safety, edgefirst_msgs_obstacle_track_free_rejects_parent_borrowed) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrackArray.cdr", &len);
    cr_assert_not_null(b);
    edgefirst_msgs_obstacle_track_array_t *parent = edgefirst_msgs_obstacle_track_array_from_cdr(b, len);
    cr_assert_not_null(parent);

    const edgefirst_msgs_obstacle_track_t *borrowed = edgefirst_msgs_obstacle_track_array_get_track(parent, 1);
    cr_assert_not_null(borrowed);
    cr_assert_str_eq(edgefirst_msgs_obstacle_track_get_label(borrowed), "forklift");

    errno = 0;
    edgefirst_msgs_obstacle_track_free((edgefirst_msgs_obstacle_track_t *) borrowed);
    cr_assert_eq(errno, EINVAL,
                 "edgefirst_msgs_obstacle_track_free on a parent-borrowed handle must set errno=EINVAL");

    const edgefirst_msgs_obstacle_track_t *again = edgefirst_msgs_obstacle_track_array_get_track(parent, 1);
    cr_assert_eq(again, borrowed, "parent-borrowed pointer must be stable");
    cr_assert_str_eq(edgefirst_msgs_obstacle_track_get_label(again), "forklift");

    edgefirst_msgs_obstacle_track_array_free(parent);
    free(b);
}

Test(memory_safety, edgefirst_msgs_obstacle_track_free_still_frees_standalone) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrack.cdr", &len);
    cr_assert_not_null(b);
    edgefirst_msgs_obstacle_track_t *owned = edgefirst_msgs_obstacle_track_from_cdr(b, len);
    cr_assert_not_null(owned);
    errno = 0;
    edgefirst_msgs_obstacle_track_free(owned);
    cr_assert_eq(errno, 0, "edgefirst_msgs_obstacle_track_free on a standalone handle must not set errno");
    free(b);
}

// ============================================================================
// ObstacleTrackArray Tests
// ============================================================================

#define TRACK_ARRAY_GOLDEN_TRACKS 3

static void golden_tracks(edgefirst_msgs_obstacle_track_elem_t out[TRACK_ARRAY_GOLDEN_TRACKS]) {
    out[0] = track_person();
    out[1] = track_forklift();
    out[2] = track_unlabelled();
}

// `tracks` is borrowed by the returned builder.
static edgefirst_msgs_obstacle_track_array_builder_t *
obstacle_track_array_golden_builder(const edgefirst_msgs_obstacle_track_elem_t *tracks, size_t count) {
    edgefirst_msgs_obstacle_track_array_builder_t *b = edgefirst_msgs_obstacle_track_array_builder_new();
    if (!b) return NULL;
    edgefirst_msgs_obstacle_track_array_builder_set_stamp(b, 1234567890, 123456789);
    if (edgefirst_msgs_obstacle_track_array_builder_set_frame_id(b, "test_frame") != 0 ||
        edgefirst_msgs_obstacle_track_array_builder_set_tracks(b, tracks, count) != 0) {
        edgefirst_msgs_obstacle_track_array_builder_free(b);
        return NULL;
    }
    return b;
}

Test(edgefirst_msgs, obstacle_track_array_from_golden_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrackArray.cdr", &len);
    cr_assert_not_null(b, "failed to load ObstacleTrackArray fixture");
    edgefirst_msgs_obstacle_track_array_t *v = edgefirst_msgs_obstacle_track_array_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_get_stamp_sec(v), 1234567890);
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_get_stamp_nanosec(v), 123456789u);
    cr_assert_str_eq(edgefirst_msgs_obstacle_track_array_get_frame_id(v), "test_frame");
    edgefirst_msgs_obstacle_track_elem_t want[TRACK_ARRAY_GOLDEN_TRACKS];
    golden_tracks(want);
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_get_tracks_len(v), TRACK_ARRAY_GOLDEN_TRACKS);
    for (uint32_t i = 0; i < TRACK_ARRAY_GOLDEN_TRACKS; i++) {
        assert_track(edgefirst_msgs_obstacle_track_array_get_track(v, i), &want[i]);
    }
    errno = 0;
    cr_assert_null(edgefirst_msgs_obstacle_track_array_get_track(v, TRACK_ARRAY_GOLDEN_TRACKS));
    cr_assert_eq(errno, EINVAL);
    size_t cdr_len = 0;
    const uint8_t *cdr = edgefirst_msgs_obstacle_track_array_as_cdr(v, &cdr_len);
    cr_assert_eq(cdr, b);
    cr_assert_eq(cdr_len, len);
    edgefirst_msgs_obstacle_track_array_free(v);
    free(b);
}

Test(edgefirst_msgs, obstacle_track_array_from_empty_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrackArray_empty.cdr", &len);
    cr_assert_not_null(b, "failed to load ObstacleTrackArray_empty fixture");
    edgefirst_msgs_obstacle_track_array_t *v = edgefirst_msgs_obstacle_track_array_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_get_stamp_sec(v), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_get_stamp_nanosec(v), 0u);
    cr_assert_str_eq(edgefirst_msgs_obstacle_track_array_get_frame_id(v), "");
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_get_tracks_len(v), 0u);
    errno = 0;
    cr_assert_null(edgefirst_msgs_obstacle_track_array_get_track(v, 0));
    cr_assert_eq(errno, EINVAL);
    edgefirst_msgs_obstacle_track_array_free(v);
    free(b);
}

Test(edgefirst_msgs, obstacle_track_array_builder_build_matches_golden) {
    edgefirst_msgs_obstacle_track_elem_t tracks[TRACK_ARRAY_GOLDEN_TRACKS];
    golden_tracks(tracks);
    edgefirst_msgs_obstacle_track_array_builder_t *b = obstacle_track_array_golden_builder(tracks, TRACK_ARRAY_GOLDEN_TRACKS);
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/ObstacleTrackArray.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_obstacle_track_array_builder_free(b);
}

Test(edgefirst_msgs, obstacle_track_array_builder_encode_into_matches_golden) {
    edgefirst_msgs_obstacle_track_elem_t tracks[TRACK_ARRAY_GOLDEN_TRACKS];
    golden_tracks(tracks);
    edgefirst_msgs_obstacle_track_array_builder_t *b = obstacle_track_array_golden_builder(tracks, TRACK_ARRAY_GOLDEN_TRACKS);
    cr_assert_not_null(b);
    uint8_t buf[1024];
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_encode_into(b, buf, sizeof(buf), &len), 0);
    assert_matches_fixture(buf, len, "testdata/cdr/edgefirst_msgs/ObstacleTrackArray.cdr");

    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_encode_into(b, buf, len - 1, &len), -1);
    cr_assert_eq(errno, ENOBUFS);

    edgefirst_msgs_obstacle_track_array_builder_free(b);
}

Test(edgefirst_msgs, obstacle_track_array_builder_defaults) {
    edgefirst_msgs_obstacle_track_array_builder_t *b = edgefirst_msgs_obstacle_track_array_builder_new();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/ObstacleTrackArray_empty.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_obstacle_track_array_builder_free(b);
}

Test(edgefirst_msgs, obstacle_track_array_builder_null_args) {
    edgefirst_msgs_obstacle_track_elem_t tracks[2] = {track_unset(), track_unset()};
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_set_frame_id(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_set_tracks(NULL, tracks, 2), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_obstacle_track_array_builder_t *b = edgefirst_msgs_obstacle_track_array_builder_new();
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_set_frame_id(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_set_tracks(b, NULL, 2), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t *bytes = NULL;
    size_t len = 0;
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_build(NULL, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_build(b, NULL, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_build(b, &bytes, NULL), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t buf[128];
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_encode_into(NULL, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_encode_into(b, NULL, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_encode_into(b, buf, sizeof(buf), NULL), -1);
    cr_assert_eq(errno, EINVAL);

    tracks[1].label = NULL;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_set_tracks(b, tracks, 2), 0);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_build(b, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_encode_into(b, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);

    tracks[1].label = "";
    tracks[1].prediction_count = 2;
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_build(b, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);

    tracks[1].prediction_count = 0;
    tracks[1].prediction_sigma_count = 2;
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_build(b, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);

    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_set_tracks(b, NULL, 0), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/ObstacleTrackArray_empty.cdr");
    edgefirst_schemas_bytes_free(bytes, len);

    edgefirst_msgs_obstacle_track_array_builder_set_stamp(NULL, 1, 2);
    edgefirst_msgs_obstacle_track_array_builder_free(NULL);
    edgefirst_msgs_obstacle_track_array_builder_free(b);
}

Test(edgefirst_msgs, obstacle_track_array_in_place_set_stamp) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrackArray.cdr", &len);
    cr_assert_not_null(b);
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_set_stamp(b, len, 10, 20), 0);
    edgefirst_msgs_obstacle_track_array_t *v = edgefirst_msgs_obstacle_track_array_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_get_stamp_sec(v), 10);
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_get_stamp_nanosec(v), 20u);
    cr_assert_str_eq(edgefirst_msgs_obstacle_track_array_get_frame_id(v), "test_frame");
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_get_tracks_len(v), TRACK_ARRAY_GOLDEN_TRACKS);
    edgefirst_msgs_obstacle_track_array_free(v);

    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_set_stamp(NULL, 0, 1, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_set_stamp(b, len - 1, 1, 2), -1);
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, obstacle_track_array_from_cdr_null) {
    errno = 0;
    cr_assert_null(edgefirst_msgs_obstacle_track_array_from_cdr(NULL, 100));
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, obstacle_track_array_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    cr_assert_null(edgefirst_msgs_obstacle_track_array_from_cdr(bad, sizeof(bad)));
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, obstacle_track_array_from_cdr_truncated) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrackArray.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_null(edgefirst_msgs_obstacle_track_array_from_cdr(b, len - 1));
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, obstacle_track_array_free_null) {
    edgefirst_msgs_obstacle_track_array_free(NULL);
}

Test(edgefirst_msgs, obstacle_track_array_getters_null) {
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_get_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_get_stamp_nanosec(NULL), 0u);
    cr_assert_null(edgefirst_msgs_obstacle_track_array_get_frame_id(NULL));
    cr_assert_eq(edgefirst_msgs_obstacle_track_array_get_tracks_len(NULL), 0u);
    errno = 0;
    cr_assert_null(edgefirst_msgs_obstacle_track_array_get_track(NULL, 0));
    cr_assert_eq(errno, EINVAL);
    size_t out_len = 99;
    cr_assert_null(edgefirst_msgs_obstacle_track_array_as_cdr(NULL, &out_len));
    cr_assert_eq(out_len, 0u);
}

// ============================================================================
// Passage Tests
// ============================================================================

static edgefirst_msgs_passage_elem_t passage_unset(void) {
    edgefirst_msgs_passage_elem_t e;
    edgefirst_msgs_passage_elem_init(&e);
    return e;
}

// Passage of Passage.cdr and the first passage of PassageArray.cdr.
static edgefirst_msgs_passage_elem_t passage_door(void) {
    edgefirst_msgs_passage_elem_t e = passage_unset();
    e.id = 3;
    e.kind = EDGEFIRST_MSGS_PASSAGE_KIND_SWING;
    e.state = EDGEFIRST_MSGS_PASSAGE_STATE_PARTLY_OPEN;
    e.sources = EDGEFIRST_MSGS_PASSAGE_SOURCE_LIDAR | EDGEFIRST_MSGS_PASSAGE_SOURCE_CAMERA | EDGEFIRST_MSGS_PASSAGE_SOURCE_MAP;
    e.opens = EDGEFIRST_MSGS_PASSAGE_OPENS_BY_PERSON;
    e.label = "door";
    e.confidence = 0.875f;
    e.start_x = 4.0;
    e.start_y = 1.5;
    e.start_z = 0.0;
    e.end_x = 4.0;
    e.end_y = 2.375;
    e.end_z = 0.0;
    e.clear_width = 0.375f;
    e.swing = 1.5f;
    e.angle = 0.5f;
    e.unseen = 0.25f;
    e.since_change = 12.5f;
    return e;
}

// Second passage of PassageArray.cdr.
static edgefirst_msgs_passage_elem_t passage_barrier(void) {
    edgefirst_msgs_passage_elem_t e = passage_unset();
    e.id = 4;
    e.kind = EDGEFIRST_MSGS_PASSAGE_KIND_RISING;
    e.state = EDGEFIRST_MSGS_PASSAGE_STATE_OPENING;
    e.sources = EDGEFIRST_MSGS_PASSAGE_SOURCE_MARKER | EDGEFIRST_MSGS_PASSAGE_SOURCE_CONTROLLER;
    e.opens = EDGEFIRST_MSGS_PASSAGE_OPENS_ON_APPROACH;
    e.label = "barrier";
    e.confidence = 1.0f;
    e.start_x = -2.0;
    e.start_y = 6.0;
    e.start_z = 0.125;
    e.end_x = 1.0;
    e.end_y = 6.5;
    e.end_z = 0.25;
    e.clear_width = 1.25f;
    e.swing = 0.0f;
    e.angle = -0.75f;
    e.unseen = 0.0625f;
    e.since_change = 1.75f;
    return e;
}

// Third passage of PassageArray.cdr.
static edgefirst_msgs_passage_elem_t passage_unknown(void) {
    edgefirst_msgs_passage_elem_t e = passage_unset();
    e.id = 5;
    return e;
}

// Asserts that every field of `p` equals the matching field of `want`.
static void assert_passage(const edgefirst_msgs_passage_t *p, const edgefirst_msgs_passage_elem_t *want) {
    cr_assert_not_null(p);
    cr_assert_eq(edgefirst_msgs_passage_get_id(p), want->id);
    cr_assert_eq(edgefirst_msgs_passage_get_kind(p), want->kind);
    cr_assert_eq(edgefirst_msgs_passage_get_state(p), want->state);
    cr_assert_eq(edgefirst_msgs_passage_get_sources(p), want->sources);
    cr_assert_eq(edgefirst_msgs_passage_get_opens(p), want->opens);
    cr_assert_str_eq(edgefirst_msgs_passage_get_label(p), want->label);
    cr_assert(same_f32(edgefirst_msgs_passage_get_confidence(p), want->confidence));
    double x = 0.0, y = 0.0, z = 0.0;
    edgefirst_msgs_passage_get_start(p, &x, &y, &z);
    cr_assert(same_f64(x, want->start_x));
    cr_assert(same_f64(y, want->start_y));
    cr_assert(same_f64(z, want->start_z));
    edgefirst_msgs_passage_get_end(p, &x, &y, &z);
    cr_assert(same_f64(x, want->end_x));
    cr_assert(same_f64(y, want->end_y));
    cr_assert(same_f64(z, want->end_z));
    cr_assert(same_f32(edgefirst_msgs_passage_get_clear_width(p), want->clear_width));
    cr_assert(same_f32(edgefirst_msgs_passage_get_swing(p), want->swing));
    cr_assert(same_f32(edgefirst_msgs_passage_get_angle(p), want->angle));
    cr_assert(same_f32(edgefirst_msgs_passage_get_unseen(p), want->unseen));
    cr_assert(same_f32(edgefirst_msgs_passage_get_since_change(p), want->since_change));
}

static edgefirst_msgs_passage_builder_t *passage_golden_builder(void) {
    edgefirst_msgs_passage_builder_t *b = edgefirst_msgs_passage_builder_new();
    if (!b) return NULL;
    edgefirst_msgs_passage_builder_set_id(b, 3);
    edgefirst_msgs_passage_builder_set_kind(b, EDGEFIRST_MSGS_PASSAGE_KIND_SWING);
    edgefirst_msgs_passage_builder_set_state(b, EDGEFIRST_MSGS_PASSAGE_STATE_PARTLY_OPEN);
    edgefirst_msgs_passage_builder_set_sources(
        b, EDGEFIRST_MSGS_PASSAGE_SOURCE_LIDAR | EDGEFIRST_MSGS_PASSAGE_SOURCE_CAMERA | EDGEFIRST_MSGS_PASSAGE_SOURCE_MAP);
    edgefirst_msgs_passage_builder_set_opens(b, EDGEFIRST_MSGS_PASSAGE_OPENS_BY_PERSON);
    edgefirst_msgs_passage_builder_set_confidence(b, 0.875f);
    edgefirst_msgs_passage_builder_set_start(b, 4.0, 1.5, 0.0);
    edgefirst_msgs_passage_builder_set_end(b, 4.0, 2.375, 0.0);
    edgefirst_msgs_passage_builder_set_clear_width(b, 0.375f);
    edgefirst_msgs_passage_builder_set_swing(b, 1.5f);
    edgefirst_msgs_passage_builder_set_angle(b, 0.5f);
    edgefirst_msgs_passage_builder_set_unseen(b, 0.25f);
    edgefirst_msgs_passage_builder_set_since_change(b, 12.5f);
    if (edgefirst_msgs_passage_builder_set_label(b, "door") != 0) {
        edgefirst_msgs_passage_builder_free(b);
        return NULL;
    }
    return b;
}

Test(edgefirst_msgs, passage_constants) {
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_KIND_UNKNOWN, 0);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_KIND_OPENING, 1);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_KIND_SWING, 2);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_KIND_DOUBLE_SWING, 3);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_KIND_SLIDING, 4);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_KIND_DOUBLE_SLIDING, 5);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_KIND_RISING, 6);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_KIND_REVOLVING, 7);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_STATE_UNKNOWN, 0);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_STATE_CLOSED, 1);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_STATE_OPENING, 2);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_STATE_OPEN, 3);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_STATE_CLOSING, 4);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_STATE_PARTLY_OPEN, 5);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_SOURCE_LIDAR, 1);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_SOURCE_CAMERA, 2);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_SOURCE_RADAR, 4);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_SOURCE_MARKER, 8);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_SOURCE_RADIO, 16);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_SOURCE_OPERATOR, 32);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_SOURCE_MAP, 64);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_SOURCE_CONTROLLER, 128);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_OPENS_UNKNOWN, 0);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_OPENS_ON_APPROACH, 1);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_OPENS_ON_REQUEST, 2);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_OPENS_BY_PUSH, 3);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_OPENS_BY_PERSON, 4);
    cr_assert_eq(EDGEFIRST_MSGS_PASSAGE_OPENS_NEVER, 5);
}

Test(edgefirst_msgs, passage_from_golden_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Passage.cdr", &len);
    cr_assert_not_null(b, "failed to load Passage fixture");
    edgefirst_msgs_passage_t *v = edgefirst_msgs_passage_from_cdr(b, len);
    edgefirst_msgs_passage_elem_t want = passage_door();
    assert_passage(v, &want);
    edgefirst_msgs_passage_free(v);
    free(b);
}

Test(edgefirst_msgs, passage_from_empty_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Passage_empty.cdr", &len);
    cr_assert_not_null(b, "failed to load Passage_empty fixture");
    edgefirst_msgs_passage_t *v = edgefirst_msgs_passage_from_cdr(b, len);
    edgefirst_msgs_passage_elem_t want = passage_unset();
    assert_passage(v, &want);
    edgefirst_msgs_passage_free(v);
    free(b);
}

Test(edgefirst_msgs, passage_builder_build_matches_golden) {
    edgefirst_msgs_passage_builder_t *b = passage_golden_builder();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_passage_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/Passage.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_passage_builder_free(b);
}

Test(edgefirst_msgs, passage_builder_encode_into_matches_golden) {
    edgefirst_msgs_passage_builder_t *b = passage_golden_builder();
    cr_assert_not_null(b);
    uint8_t buf[256];
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_passage_builder_encode_into(b, buf, sizeof(buf), &len), 0);
    assert_matches_fixture(buf, len, "testdata/cdr/edgefirst_msgs/Passage.cdr");

    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_builder_encode_into(b, buf, len - 1, &len), -1);
    cr_assert_eq(errno, ENOBUFS);

    edgefirst_msgs_passage_builder_free(b);
}

Test(edgefirst_msgs, passage_builder_defaults) {
    edgefirst_msgs_passage_builder_t *b = edgefirst_msgs_passage_builder_new();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_passage_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/Passage_empty.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_passage_builder_free(b);
}

Test(edgefirst_msgs, passage_elem_init) {
    edgefirst_msgs_passage_elem_t e;
    memset(&e, 0x5A, sizeof(e));
    edgefirst_msgs_passage_elem_init(&e);
    cr_assert_eq(e.id, 0u);
    cr_assert_eq(e.kind, EDGEFIRST_MSGS_PASSAGE_KIND_UNKNOWN);
    cr_assert_eq(e.state, EDGEFIRST_MSGS_PASSAGE_STATE_UNKNOWN);
    cr_assert_eq(e.sources, 0);
    cr_assert_eq(e.opens, EDGEFIRST_MSGS_PASSAGE_OPENS_UNKNOWN);
    cr_assert_str_eq(e.label, "");
    cr_assert(isnan(e.confidence));
    cr_assert(isnan(e.start_x) && isnan(e.start_y) && isnan(e.start_z));
    cr_assert(isnan(e.end_x) && isnan(e.end_y) && isnan(e.end_z));
    cr_assert(isnan(e.clear_width) && isnan(e.swing) && isnan(e.angle));
    cr_assert(isnan(e.unseen) && isnan(e.since_change));
    edgefirst_msgs_passage_elem_init(NULL);
}

Test(edgefirst_msgs, passage_builder_null_args) {
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_builder_set_label(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_passage_builder_t *b = edgefirst_msgs_passage_builder_new();
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_builder_set_label(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_builder_set_label(b, "\xff\xfe"), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t *bytes = NULL;
    size_t len = 0;
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_builder_build(NULL, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_builder_build(b, NULL, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_builder_build(b, &bytes, NULL), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t buf[128];
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_builder_encode_into(NULL, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_builder_encode_into(b, NULL, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_builder_encode_into(b, buf, sizeof(buf), NULL), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_passage_builder_set_id(NULL, 1);
    edgefirst_msgs_passage_builder_set_kind(NULL, 1);
    edgefirst_msgs_passage_builder_set_state(NULL, 1);
    edgefirst_msgs_passage_builder_set_sources(NULL, 1);
    edgefirst_msgs_passage_builder_set_opens(NULL, 1);
    edgefirst_msgs_passage_builder_set_confidence(NULL, 1.0f);
    edgefirst_msgs_passage_builder_set_start(NULL, 1.0, 2.0, 3.0);
    edgefirst_msgs_passage_builder_set_end(NULL, 1.0, 2.0, 3.0);
    edgefirst_msgs_passage_builder_set_clear_width(NULL, 1.0f);
    edgefirst_msgs_passage_builder_set_swing(NULL, 1.0f);
    edgefirst_msgs_passage_builder_set_angle(NULL, 1.0f);
    edgefirst_msgs_passage_builder_set_unseen(NULL, 1.0f);
    edgefirst_msgs_passage_builder_set_since_change(NULL, 1.0f);
    edgefirst_msgs_passage_builder_free(NULL);
    edgefirst_msgs_passage_builder_free(b);
}

Test(edgefirst_msgs, passage_in_place_setters) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Passage.cdr", &len);
    cr_assert_not_null(b);
    cr_assert_eq(edgefirst_msgs_passage_set_id(b, len, 101), 0);
    cr_assert_eq(edgefirst_msgs_passage_set_kind(b, len, EDGEFIRST_MSGS_PASSAGE_KIND_REVOLVING), 0);
    cr_assert_eq(edgefirst_msgs_passage_set_state(b, len, EDGEFIRST_MSGS_PASSAGE_STATE_CLOSING), 0);
    cr_assert_eq(edgefirst_msgs_passage_set_sources(b, len, EDGEFIRST_MSGS_PASSAGE_SOURCE_RADIO), 0);
    cr_assert_eq(edgefirst_msgs_passage_set_opens(b, len, EDGEFIRST_MSGS_PASSAGE_OPENS_NEVER), 0);
    cr_assert_eq(edgefirst_msgs_passage_set_confidence(b, len, 0.25f), 0);
    cr_assert_eq(edgefirst_msgs_passage_set_start(b, len, 7.0, 8.0, 9.0), 0);
    cr_assert_eq(edgefirst_msgs_passage_set_end(b, len, 10.0, 11.0, 12.0), 0);
    cr_assert_eq(edgefirst_msgs_passage_set_clear_width(b, len, 13.5f), 0);
    cr_assert_eq(edgefirst_msgs_passage_set_swing(b, len, -14.5f), 0);
    cr_assert_eq(edgefirst_msgs_passage_set_angle(b, len, 15.5f), 0);
    cr_assert_eq(edgefirst_msgs_passage_set_unseen(b, len, 16.5f), 0);
    cr_assert_eq(edgefirst_msgs_passage_set_since_change(b, len, 17.5f), 0);

    edgefirst_msgs_passage_elem_t want = passage_door();
    want.id = 101;
    want.kind = EDGEFIRST_MSGS_PASSAGE_KIND_REVOLVING;
    want.state = EDGEFIRST_MSGS_PASSAGE_STATE_CLOSING;
    want.sources = EDGEFIRST_MSGS_PASSAGE_SOURCE_RADIO;
    want.opens = EDGEFIRST_MSGS_PASSAGE_OPENS_NEVER;
    want.confidence = 0.25f;
    want.start_x = 7.0;
    want.start_y = 8.0;
    want.start_z = 9.0;
    want.end_x = 10.0;
    want.end_y = 11.0;
    want.end_z = 12.0;
    want.clear_width = 13.5f;
    want.swing = -14.5f;
    want.angle = 15.5f;
    want.unseen = 16.5f;
    want.since_change = 17.5f;
    edgefirst_msgs_passage_t *v = edgefirst_msgs_passage_from_cdr(b, len);
    assert_passage(v, &want);
    edgefirst_msgs_passage_free(v);
    free(b);
}

Test(edgefirst_msgs, passage_in_place_setter_errors) {
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_set_id(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_set_start(NULL, 0, 1.0, 2.0, 3.0), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_set_end(NULL, 0, 1.0, 2.0, 3.0), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_set_since_change(NULL, 0, 1.0f), -1);
    cr_assert_eq(errno, EINVAL);

    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Passage.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_set_since_change(b, len - 1, 1.0f), -1);
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, passage_from_cdr_null) {
    errno = 0;
    cr_assert_null(edgefirst_msgs_passage_from_cdr(NULL, 100));
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, passage_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    cr_assert_null(edgefirst_msgs_passage_from_cdr(bad, sizeof(bad)));
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, passage_from_cdr_truncated) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Passage.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_null(edgefirst_msgs_passage_from_cdr(b, len - 1));
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, passage_free_null) {
    edgefirst_msgs_passage_free(NULL);
}

Test(edgefirst_msgs, passage_getters_null) {
    cr_assert_eq(edgefirst_msgs_passage_get_id(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_passage_get_kind(NULL), 0);
    cr_assert_eq(edgefirst_msgs_passage_get_state(NULL), 0);
    cr_assert_eq(edgefirst_msgs_passage_get_sources(NULL), 0);
    cr_assert_eq(edgefirst_msgs_passage_get_opens(NULL), 0);
    cr_assert_null(edgefirst_msgs_passage_get_label(NULL));
    cr_assert_float_eq(edgefirst_msgs_passage_get_confidence(NULL), 0.0f, 0.0);
    double x = 7.0, y = 8.0, z = 9.0;
    edgefirst_msgs_passage_get_start(NULL, &x, &y, &z);
    edgefirst_msgs_passage_get_end(NULL, &x, &y, &z);
    cr_assert(x == 7.0 && y == 8.0 && z == 9.0);
    cr_assert_float_eq(edgefirst_msgs_passage_get_clear_width(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_passage_get_swing(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_passage_get_angle(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_passage_get_unseen(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_passage_get_since_change(NULL), 0.0f, 0.0);

    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Passage.cdr", &len);
    cr_assert_not_null(b);
    edgefirst_msgs_passage_t *v = edgefirst_msgs_passage_from_cdr(b, len);
    cr_assert_not_null(v);
    edgefirst_msgs_passage_get_start(v, NULL, &y, NULL);
    cr_assert(y == 1.5);
    edgefirst_msgs_passage_get_end(v, NULL, &y, NULL);
    cr_assert(y == 2.375);
    edgefirst_msgs_passage_get_start(v, NULL, NULL, NULL);
    edgefirst_msgs_passage_free(v);
    free(b);
}

Test(memory_safety, edgefirst_msgs_passage_free_rejects_parent_borrowed) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/PassageArray.cdr", &len);
    cr_assert_not_null(b);
    edgefirst_msgs_passage_array_t *parent = edgefirst_msgs_passage_array_from_cdr(b, len);
    cr_assert_not_null(parent);

    const edgefirst_msgs_passage_t *borrowed = edgefirst_msgs_passage_array_get_passage(parent, 1);
    cr_assert_not_null(borrowed);
    cr_assert_str_eq(edgefirst_msgs_passage_get_label(borrowed), "barrier");

    errno = 0;
    edgefirst_msgs_passage_free((edgefirst_msgs_passage_t *) borrowed);
    cr_assert_eq(errno, EINVAL,
                 "edgefirst_msgs_passage_free on a parent-borrowed handle must set errno=EINVAL");

    const edgefirst_msgs_passage_t *again = edgefirst_msgs_passage_array_get_passage(parent, 1);
    cr_assert_eq(again, borrowed, "parent-borrowed pointer must be stable");
    cr_assert_str_eq(edgefirst_msgs_passage_get_label(again), "barrier");

    edgefirst_msgs_passage_array_free(parent);
    free(b);
}

Test(memory_safety, edgefirst_msgs_passage_free_still_frees_standalone) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/Passage.cdr", &len);
    cr_assert_not_null(b);
    edgefirst_msgs_passage_t *owned = edgefirst_msgs_passage_from_cdr(b, len);
    cr_assert_not_null(owned);
    errno = 0;
    edgefirst_msgs_passage_free(owned);
    cr_assert_eq(errno, 0, "edgefirst_msgs_passage_free on a standalone handle must not set errno");
    free(b);
}

// ============================================================================
// PassageArray Tests
// ============================================================================

#define PASSAGE_ARRAY_GOLDEN_PASSAGES 3

static void golden_passages(edgefirst_msgs_passage_elem_t out[PASSAGE_ARRAY_GOLDEN_PASSAGES]) {
    out[0] = passage_door();
    out[1] = passage_barrier();
    out[2] = passage_unknown();
}

// `passages` is borrowed by the returned builder.
static edgefirst_msgs_passage_array_builder_t *
passage_array_golden_builder(const edgefirst_msgs_passage_elem_t *passages, size_t count) {
    edgefirst_msgs_passage_array_builder_t *b = edgefirst_msgs_passage_array_builder_new();
    if (!b) return NULL;
    edgefirst_msgs_passage_array_builder_set_stamp(b, 1234567890, 123456789);
    if (edgefirst_msgs_passage_array_builder_set_frame_id(b, "test_frame") != 0 ||
        edgefirst_msgs_passage_array_builder_set_source(b, "costmap") != 0 ||
        edgefirst_msgs_passage_array_builder_set_passages(b, passages, count) != 0) {
        edgefirst_msgs_passage_array_builder_free(b);
        return NULL;
    }
    return b;
}

Test(edgefirst_msgs, passage_array_from_golden_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/PassageArray.cdr", &len);
    cr_assert_not_null(b, "failed to load PassageArray fixture");
    edgefirst_msgs_passage_array_t *v = edgefirst_msgs_passage_array_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_passage_array_get_stamp_sec(v), 1234567890);
    cr_assert_eq(edgefirst_msgs_passage_array_get_stamp_nanosec(v), 123456789u);
    cr_assert_str_eq(edgefirst_msgs_passage_array_get_frame_id(v), "test_frame");
    cr_assert_str_eq(edgefirst_msgs_passage_array_get_source(v), "costmap");
    edgefirst_msgs_passage_elem_t want[PASSAGE_ARRAY_GOLDEN_PASSAGES];
    golden_passages(want);
    cr_assert_eq(edgefirst_msgs_passage_array_get_passages_len(v), PASSAGE_ARRAY_GOLDEN_PASSAGES);
    for (uint32_t i = 0; i < PASSAGE_ARRAY_GOLDEN_PASSAGES; i++) {
        assert_passage(edgefirst_msgs_passage_array_get_passage(v, i), &want[i]);
    }
    errno = 0;
    cr_assert_null(edgefirst_msgs_passage_array_get_passage(v, PASSAGE_ARRAY_GOLDEN_PASSAGES));
    cr_assert_eq(errno, EINVAL);
    size_t cdr_len = 0;
    const uint8_t *cdr = edgefirst_msgs_passage_array_as_cdr(v, &cdr_len);
    cr_assert_eq(cdr, b);
    cr_assert_eq(cdr_len, len);
    edgefirst_msgs_passage_array_free(v);
    free(b);
}

Test(edgefirst_msgs, passage_array_from_empty_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/PassageArray_empty.cdr", &len);
    cr_assert_not_null(b, "failed to load PassageArray_empty fixture");
    edgefirst_msgs_passage_array_t *v = edgefirst_msgs_passage_array_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_passage_array_get_stamp_sec(v), 0);
    cr_assert_eq(edgefirst_msgs_passage_array_get_stamp_nanosec(v), 0u);
    cr_assert_str_eq(edgefirst_msgs_passage_array_get_frame_id(v), "");
    cr_assert_str_eq(edgefirst_msgs_passage_array_get_source(v), "");
    cr_assert_eq(edgefirst_msgs_passage_array_get_passages_len(v), 0u);
    errno = 0;
    cr_assert_null(edgefirst_msgs_passage_array_get_passage(v, 0));
    cr_assert_eq(errno, EINVAL);
    edgefirst_msgs_passage_array_free(v);
    free(b);
}

Test(edgefirst_msgs, passage_array_builder_build_matches_golden) {
    edgefirst_msgs_passage_elem_t passages[PASSAGE_ARRAY_GOLDEN_PASSAGES];
    golden_passages(passages);
    edgefirst_msgs_passage_array_builder_t *b = passage_array_golden_builder(passages, PASSAGE_ARRAY_GOLDEN_PASSAGES);
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/PassageArray.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_passage_array_builder_free(b);
}

Test(edgefirst_msgs, passage_array_builder_encode_into_matches_golden) {
    edgefirst_msgs_passage_elem_t passages[PASSAGE_ARRAY_GOLDEN_PASSAGES];
    golden_passages(passages);
    edgefirst_msgs_passage_array_builder_t *b = passage_array_golden_builder(passages, PASSAGE_ARRAY_GOLDEN_PASSAGES);
    cr_assert_not_null(b);
    uint8_t buf[1024];
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_encode_into(b, buf, sizeof(buf), &len), 0);
    assert_matches_fixture(buf, len, "testdata/cdr/edgefirst_msgs/PassageArray.cdr");

    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_encode_into(b, buf, len - 1, &len), -1);
    cr_assert_eq(errno, ENOBUFS);

    edgefirst_msgs_passage_array_builder_free(b);
}

Test(edgefirst_msgs, passage_array_builder_defaults) {
    edgefirst_msgs_passage_array_builder_t *b = edgefirst_msgs_passage_array_builder_new();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/PassageArray_empty.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_passage_array_builder_free(b);
}

Test(edgefirst_msgs, passage_array_builder_null_args) {
    edgefirst_msgs_passage_elem_t passages[2] = {passage_unset(), passage_unset()};
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_set_frame_id(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_set_source(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_set_passages(NULL, passages, 2), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_passage_array_builder_t *b = edgefirst_msgs_passage_array_builder_new();
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_set_frame_id(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_set_source(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_set_passages(b, NULL, 2), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t *bytes = NULL;
    size_t len = 0;
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_build(NULL, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_build(b, NULL, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_build(b, &bytes, NULL), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t buf[128];
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_encode_into(NULL, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_encode_into(b, NULL, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_encode_into(b, buf, sizeof(buf), NULL), -1);
    cr_assert_eq(errno, EINVAL);

    passages[1].label = NULL;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_set_passages(b, passages, 2), 0);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_build(b, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_encode_into(b, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);

    passages[1].label = "\xff\xfe";
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_builder_build(b, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);

    cr_assert_eq(edgefirst_msgs_passage_array_builder_set_passages(b, NULL, 0), 0);
    cr_assert_eq(edgefirst_msgs_passage_array_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/PassageArray_empty.cdr");
    edgefirst_schemas_bytes_free(bytes, len);

    edgefirst_msgs_passage_array_builder_set_stamp(NULL, 1, 2);
    edgefirst_msgs_passage_array_builder_free(NULL);
    edgefirst_msgs_passage_array_builder_free(b);
}

Test(edgefirst_msgs, passage_array_in_place_set_stamp) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/PassageArray.cdr", &len);
    cr_assert_not_null(b);
    cr_assert_eq(edgefirst_msgs_passage_array_set_stamp(b, len, 10, 20), 0);
    edgefirst_msgs_passage_array_t *v = edgefirst_msgs_passage_array_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_passage_array_get_stamp_sec(v), 10);
    cr_assert_eq(edgefirst_msgs_passage_array_get_stamp_nanosec(v), 20u);
    cr_assert_str_eq(edgefirst_msgs_passage_array_get_frame_id(v), "test_frame");
    cr_assert_str_eq(edgefirst_msgs_passage_array_get_source(v), "costmap");
    cr_assert_eq(edgefirst_msgs_passage_array_get_passages_len(v), PASSAGE_ARRAY_GOLDEN_PASSAGES);
    edgefirst_msgs_passage_array_free(v);

    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_set_stamp(NULL, 0, 1, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_passage_array_set_stamp(b, len - 1, 1, 2), -1);
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, passage_array_from_cdr_null) {
    errno = 0;
    cr_assert_null(edgefirst_msgs_passage_array_from_cdr(NULL, 100));
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, passage_array_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    cr_assert_null(edgefirst_msgs_passage_array_from_cdr(bad, sizeof(bad)));
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, passage_array_from_cdr_truncated) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/PassageArray.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_null(edgefirst_msgs_passage_array_from_cdr(b, len - 1));
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, passage_array_free_null) {
    edgefirst_msgs_passage_array_free(NULL);
}

Test(edgefirst_msgs, passage_array_getters_null) {
    cr_assert_eq(edgefirst_msgs_passage_array_get_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_passage_array_get_stamp_nanosec(NULL), 0u);
    cr_assert_null(edgefirst_msgs_passage_array_get_frame_id(NULL));
    cr_assert_null(edgefirst_msgs_passage_array_get_source(NULL));
    cr_assert_eq(edgefirst_msgs_passage_array_get_passages_len(NULL), 0u);
    errno = 0;
    cr_assert_null(edgefirst_msgs_passage_array_get_passage(NULL, 0));
    cr_assert_eq(errno, EINVAL);
    size_t out_len = 99;
    cr_assert_null(edgefirst_msgs_passage_array_as_cdr(NULL, &out_len));
    cr_assert_eq(out_len, 0u);
}

// ============================================================================
// SurfaceGrid Tests
// ============================================================================

static const char *const grid_labels[] = {"floor", "carpet", "grass", "a"};
static const uint8_t grid_cost[] = {0, 10, 100, 55};
static const uint8_t grid_data[] = {0, 0, 1, 1, 0, 2, 2, 255, 3, 0, 255, 255};

static edgefirst_msgs_surface_grid_builder_t *surface_grid_golden_builder(const char *frame_id) {
    edgefirst_msgs_surface_grid_builder_t *b = edgefirst_msgs_surface_grid_builder_new();
    if (!b) return NULL;
    edgefirst_msgs_surface_grid_builder_set_stamp(b, 1234567890, 123456789);
    edgefirst_msgs_surface_grid_builder_set_info(b, 1234567000, 500, 0.25f, 4, 3,
                                                 -0.5, -0.375, 0.0, 0.0, 0.0, 0.0, 1.0);
    if (edgefirst_msgs_surface_grid_builder_set_frame_id(b, frame_id) != 0 ||
        edgefirst_msgs_surface_grid_builder_set_labels(b, grid_labels, 4) != 0 ||
        edgefirst_msgs_surface_grid_builder_set_cost(b, grid_cost, sizeof(grid_cost)) != 0 ||
        edgefirst_msgs_surface_grid_builder_set_data(b, grid_data, sizeof(grid_data)) != 0) {
        edgefirst_msgs_surface_grid_builder_free(b);
        return NULL;
    }
    return b;
}

// Asserts the fields of the golden SurfaceGrid at `relpath`, whose frame_id is `frame_id`.
static void assert_surface_grid_golden(const char *relpath, const char *frame_id) {
    size_t len = 0;
    uint8_t *b = load_fixture(relpath, &len);
    cr_assert_not_null(b, "failed to load %s", relpath);
    edgefirst_msgs_surface_grid_t *v = edgefirst_msgs_surface_grid_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_surface_grid_get_stamp_sec(v), 1234567890);
    cr_assert_eq(edgefirst_msgs_surface_grid_get_stamp_nanosec(v), 123456789u);
    cr_assert_str_eq(edgefirst_msgs_surface_grid_get_frame_id(v), frame_id);

    int32_t sec = 0;
    uint32_t nanosec = 0, width = 0, height = 0;
    float resolution = 0.0f;
    double px = 9.0, py = 9.0, pz = 9.0, ox = 9.0, oy = 9.0, oz = 9.0, ow = 9.0;
    edgefirst_msgs_surface_grid_get_info(v, &sec, &nanosec, &resolution, &width, &height,
                                         &px, &py, &pz, &ox, &oy, &oz, &ow);
    cr_assert_eq(sec, 1234567000);
    cr_assert_eq(nanosec, 500u);
    cr_assert_float_eq(resolution, 0.25f, 0.0);
    cr_assert_eq(width, 4u);
    cr_assert_eq(height, 3u);
    cr_assert(px == -0.5 && py == -0.375 && pz == 0.0);
    cr_assert(ox == 0.0 && oy == 0.0 && oz == 0.0 && ow == 1.0);
    width = 0;
    edgefirst_msgs_surface_grid_get_info(v, NULL, NULL, NULL, &width, NULL,
                                         NULL, NULL, NULL, NULL, NULL, NULL, NULL);
    cr_assert_eq(width, 4u);

    cr_assert_eq(edgefirst_msgs_surface_grid_get_labels_len(v), 4u);
    for (uint32_t i = 0; i < 4; i++) {
        cr_assert_str_eq(edgefirst_msgs_surface_grid_get_label(v, i), grid_labels[i]);
    }
    errno = 0;
    cr_assert_null(edgefirst_msgs_surface_grid_get_label(v, 4));
    cr_assert_eq(errno, EINVAL);

    size_t n = 0;
    const uint8_t *cost = edgefirst_msgs_surface_grid_get_cost(v, &n);
    cr_assert_eq(n, sizeof(grid_cost));
    cr_assert_eq(memcmp(cost, grid_cost, n), 0);
    cr_assert_eq(cost[0], EDGEFIRST_MSGS_SURFACE_GRID_COST_FREE);
    cr_assert_eq(cost[2], EDGEFIRST_MSGS_SURFACE_GRID_COST_IMPASSABLE);
    const uint8_t *data = edgefirst_msgs_surface_grid_get_data(v, &n);
    cr_assert_eq(n, sizeof(grid_data));
    cr_assert_eq(memcmp(data, grid_data, n), 0);
    cr_assert_eq(data[7], EDGEFIRST_MSGS_SURFACE_GRID_CLASS_UNKNOWN);
    cr_assert_not_null(edgefirst_msgs_surface_grid_get_cost(v, NULL));

    size_t cdr_len = 0;
    const uint8_t *cdr = edgefirst_msgs_surface_grid_as_cdr(v, &cdr_len);
    cr_assert_eq(cdr, b);
    cr_assert_eq(cdr_len, len);
    edgefirst_msgs_surface_grid_free(v);
    free(b);
}

Test(edgefirst_msgs, surface_grid_constants) {
    cr_assert_eq(EDGEFIRST_MSGS_SURFACE_GRID_COST_FREE, 0);
    cr_assert_eq(EDGEFIRST_MSGS_SURFACE_GRID_COST_IMPASSABLE, 100);
    cr_assert_eq(EDGEFIRST_MSGS_SURFACE_GRID_CLASS_UNKNOWN, 255);
}

Test(edgefirst_msgs, surface_grid_from_golden_fixture) {
    assert_surface_grid_golden("testdata/cdr/edgefirst_msgs/SurfaceGrid.cdr", "test_frame");
}

Test(edgefirst_msgs, surface_grid_from_short_frame_id_fixture) {
    assert_surface_grid_golden("testdata/cdr/edgefirst_msgs/SurfaceGrid_short_frame_id.cdr", "odom");
}

Test(edgefirst_msgs, surface_grid_from_empty_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/SurfaceGrid_empty.cdr", &len);
    cr_assert_not_null(b, "failed to load SurfaceGrid_empty fixture");
    edgefirst_msgs_surface_grid_t *v = edgefirst_msgs_surface_grid_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_surface_grid_get_stamp_sec(v), 0);
    cr_assert_str_eq(edgefirst_msgs_surface_grid_get_frame_id(v), "");
    float resolution = 9.0f;
    uint32_t width = 9;
    double ow = 9.0;
    edgefirst_msgs_surface_grid_get_info(v, NULL, NULL, &resolution, &width, NULL,
                                         NULL, NULL, NULL, NULL, NULL, NULL, &ow);
    cr_assert_float_eq(resolution, 0.0f, 0.0);
    cr_assert_eq(width, 0u);
    cr_assert(ow == 0.0);
    cr_assert_eq(edgefirst_msgs_surface_grid_get_labels_len(v), 0u);
    size_t n = 99;
    edgefirst_msgs_surface_grid_get_cost(v, &n);
    cr_assert_eq(n, 0u);
    n = 99;
    edgefirst_msgs_surface_grid_get_data(v, &n);
    cr_assert_eq(n, 0u);
    edgefirst_msgs_surface_grid_free(v);
    free(b);
}

Test(edgefirst_msgs, surface_grid_builder_build_matches_golden) {
    edgefirst_msgs_surface_grid_builder_t *b = surface_grid_golden_builder("test_frame");
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/SurfaceGrid.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_surface_grid_builder_free(b);
}

Test(edgefirst_msgs, surface_grid_builder_encode_into_matches_golden) {
    edgefirst_msgs_surface_grid_builder_t *b = surface_grid_golden_builder("test_frame");
    cr_assert_not_null(b);
    uint8_t buf[512];
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_encode_into(b, buf, sizeof(buf), &len), 0);
    assert_matches_fixture(buf, len, "testdata/cdr/edgefirst_msgs/SurfaceGrid.cdr");

    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_encode_into(b, buf, len - 1, &len), -1);
    cr_assert_eq(errno, ENOBUFS);

    edgefirst_msgs_surface_grid_builder_free(b);
}

Test(edgefirst_msgs, surface_grid_builder_matches_short_frame_id_golden) {
    edgefirst_msgs_surface_grid_builder_t *b = surface_grid_golden_builder("odom");
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/SurfaceGrid_short_frame_id.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_surface_grid_builder_free(b);
}

Test(edgefirst_msgs, surface_grid_builder_defaults) {
    edgefirst_msgs_surface_grid_builder_t *b = edgefirst_msgs_surface_grid_builder_new();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/SurfaceGrid_empty.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_surface_grid_builder_free(b);
}

Test(edgefirst_msgs, surface_grid_builder_null_args) {
    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_set_frame_id(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_set_labels(NULL, grid_labels, 4), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_set_cost(NULL, grid_cost, 4), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_set_data(NULL, grid_data, 4), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_surface_grid_builder_t *b = edgefirst_msgs_surface_grid_builder_new();
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_set_frame_id(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_set_labels(b, NULL, 2), -1);
    cr_assert_eq(errno, EINVAL);
    const char *const with_null[] = {"floor", NULL};
    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_set_labels(b, with_null, 2), -1);
    cr_assert_eq(errno, EINVAL);
    const char bad_utf8[] = {(char) 0xFF, 0};
    const char *const with_bad_utf8[] = {"floor", bad_utf8};
    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_set_labels(b, with_bad_utf8, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_set_cost(b, NULL, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_set_data(b, NULL, 2), -1);
    cr_assert_eq(errno, EINVAL);
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_set_labels(b, NULL, 0), 0);
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_set_cost(b, NULL, 0), 0);
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_set_data(b, NULL, 0), 0);

    uint8_t *bytes = NULL;
    size_t len = 0;
    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_build(NULL, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_build(b, NULL, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_build(b, &bytes, NULL), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t buf[128];
    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_encode_into(NULL, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_encode_into(b, NULL, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_builder_encode_into(b, buf, sizeof(buf), NULL), -1);
    cr_assert_eq(errno, EINVAL);

    cr_assert_eq(edgefirst_msgs_surface_grid_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/SurfaceGrid_empty.cdr");
    edgefirst_schemas_bytes_free(bytes, len);

    edgefirst_msgs_surface_grid_builder_set_stamp(NULL, 1, 2);
    edgefirst_msgs_surface_grid_builder_set_info(NULL, 0, 0, 0.0f, 0, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    edgefirst_msgs_surface_grid_builder_free(NULL);
    edgefirst_msgs_surface_grid_builder_free(b);
}

Test(edgefirst_msgs, surface_grid_in_place_set_stamp) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/SurfaceGrid.cdr", &len);
    cr_assert_not_null(b);
    cr_assert_eq(edgefirst_msgs_surface_grid_set_stamp(b, len, 10, 20), 0);
    edgefirst_msgs_surface_grid_t *v = edgefirst_msgs_surface_grid_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_surface_grid_get_stamp_sec(v), 10);
    cr_assert_eq(edgefirst_msgs_surface_grid_get_stamp_nanosec(v), 20u);
    cr_assert_str_eq(edgefirst_msgs_surface_grid_get_frame_id(v), "test_frame");
    cr_assert_str_eq(edgefirst_msgs_surface_grid_get_label(v, 3), "a");
    edgefirst_msgs_surface_grid_free(v);

    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_set_stamp(NULL, 0, 1, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_surface_grid_set_stamp(b, len - 1, 1, 2), -1);
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, surface_grid_from_cdr_null) {
    errno = 0;
    cr_assert_null(edgefirst_msgs_surface_grid_from_cdr(NULL, 100));
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, surface_grid_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    cr_assert_null(edgefirst_msgs_surface_grid_from_cdr(bad, sizeof(bad)));
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, surface_grid_from_cdr_truncated) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/SurfaceGrid.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_null(edgefirst_msgs_surface_grid_from_cdr(b, len - 1));
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, surface_grid_free_null) {
    edgefirst_msgs_surface_grid_free(NULL);
}

Test(edgefirst_msgs, surface_grid_getters_null) {
    cr_assert_eq(edgefirst_msgs_surface_grid_get_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_surface_grid_get_stamp_nanosec(NULL), 0u);
    cr_assert_null(edgefirst_msgs_surface_grid_get_frame_id(NULL));
    float resolution = 9.0f;
    edgefirst_msgs_surface_grid_get_info(NULL, NULL, NULL, &resolution, NULL, NULL,
                                         NULL, NULL, NULL, NULL, NULL, NULL, NULL);
    cr_assert_float_eq(resolution, 9.0f, 0.0);
    cr_assert_eq(edgefirst_msgs_surface_grid_get_labels_len(NULL), 0u);
    cr_assert_null(edgefirst_msgs_surface_grid_get_label(NULL, 0));
    size_t out_len = 99;
    cr_assert_null(edgefirst_msgs_surface_grid_get_cost(NULL, &out_len));
    cr_assert_eq(out_len, 0u);
    out_len = 99;
    cr_assert_null(edgefirst_msgs_surface_grid_get_data(NULL, &out_len));
    cr_assert_eq(out_len, 0u);
    out_len = 99;
    cr_assert_null(edgefirst_msgs_surface_grid_as_cdr(NULL, &out_len));
    cr_assert_eq(out_len, 0u);
}

// ============================================================================
// LidarInfo Tests
// ============================================================================

static const char *const lidar_parameter_names[] = {"return_mode", "fps", "sync"};
static const char *const lidar_parameter_values[] = {"dual", "10", "gptp"};
static const float lidar_elevation_low[] = {-0.5f, -0.625f, -0.75f, -0.625f, -0.5f};
static const float lidar_elevation_high[] = {0.5f, 0.625f, 0.75f, 0.625f, 0.5f};

static edgefirst_msgs_lidar_info_builder_t *lidar_info_golden_builder(void) {
    edgefirst_msgs_lidar_info_builder_t *b = edgefirst_msgs_lidar_info_builder_new();
    if (!b) return NULL;
    edgefirst_msgs_lidar_info_builder_set_stamp(b, 1234567890, 123456789);
    if (edgefirst_msgs_lidar_info_builder_set_frame_id(b, "test_frame") != 0 ||
        edgefirst_msgs_lidar_info_builder_set_family(b, "robosense") != 0 ||
        edgefirst_msgs_lidar_info_builder_set_model(b, "E1R") != 0 ||
        edgefirst_msgs_lidar_info_builder_set_serial(b, "1A2B3C4D5E") != 0 ||
        edgefirst_msgs_lidar_info_builder_set_firmware(b, "1.2.3") != 0 ||
        edgefirst_msgs_lidar_info_builder_set_parameter_names(b, lidar_parameter_names, 3) != 0 ||
        edgefirst_msgs_lidar_info_builder_set_parameter_values(b, lidar_parameter_values, 3) != 0 ||
        edgefirst_msgs_lidar_info_builder_set_elevation_low(b, lidar_elevation_low, 5) != 0 ||
        edgefirst_msgs_lidar_info_builder_set_elevation_high(b, lidar_elevation_high, 5) != 0) {
        edgefirst_msgs_lidar_info_builder_free(b);
        return NULL;
    }
    edgefirst_msgs_lidar_info_builder_set_time_sync(b, EDGEFIRST_MSGS_LIDAR_INFO_TIME_SYNC_GPTP);
    edgefirst_msgs_lidar_info_builder_set_scan_rate(b, 10.0f);
    edgefirst_msgs_lidar_info_builder_set_scan_duration(b, 0.09375f);
    edgefirst_msgs_lidar_info_builder_set_points(b, 26000);
    edgefirst_msgs_lidar_info_builder_set_columns(b, 0);
    edgefirst_msgs_lidar_info_builder_set_rows(b, 0);
    edgefirst_msgs_lidar_info_builder_set_returns(b, 2);
    edgefirst_msgs_lidar_info_builder_set_range_min(b, 0.25f);
    edgefirst_msgs_lidar_info_builder_set_range_max(b, 30.0f);
    edgefirst_msgs_lidar_info_builder_set_azimuth_min(b, -1.0f);
    edgefirst_msgs_lidar_info_builder_set_azimuth_max(b, 1.0f);
    edgefirst_msgs_lidar_info_builder_set_elevation_min(b, -0.75f);
    edgefirst_msgs_lidar_info_builder_set_elevation_max(b, 0.75f);
    edgefirst_msgs_lidar_info_builder_set_azimuth_step(b, 0.5f);
    return b;
}

Test(edgefirst_msgs, lidar_info_constants) {
    cr_assert_eq(EDGEFIRST_MSGS_LIDAR_INFO_TIME_SYNC_UNKNOWN, 0);
    cr_assert_eq(EDGEFIRST_MSGS_LIDAR_INFO_TIME_SYNC_NONE, 1);
    cr_assert_eq(EDGEFIRST_MSGS_LIDAR_INFO_TIME_SYNC_PTP, 2);
    cr_assert_eq(EDGEFIRST_MSGS_LIDAR_INFO_TIME_SYNC_GPTP, 3);
}

Test(edgefirst_msgs, lidar_info_from_golden_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/LidarInfo.cdr", &len);
    cr_assert_not_null(b, "failed to load LidarInfo fixture");
    edgefirst_msgs_lidar_info_t *v = edgefirst_msgs_lidar_info_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_stamp_sec(v), 1234567890);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_stamp_nanosec(v), 123456789u);
    cr_assert_str_eq(edgefirst_msgs_lidar_info_get_frame_id(v), "test_frame");
    cr_assert_str_eq(edgefirst_msgs_lidar_info_get_family(v), "robosense");
    cr_assert_str_eq(edgefirst_msgs_lidar_info_get_model(v), "E1R");
    cr_assert_str_eq(edgefirst_msgs_lidar_info_get_serial(v), "1A2B3C4D5E");
    cr_assert_str_eq(edgefirst_msgs_lidar_info_get_firmware(v), "1.2.3");
    cr_assert_eq(edgefirst_msgs_lidar_info_get_parameter_names_len(v), 3u);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_parameter_values_len(v), 3u);
    for (uint32_t i = 0; i < 3; i++) {
        cr_assert_str_eq(edgefirst_msgs_lidar_info_get_parameter_name(v, i), lidar_parameter_names[i]);
        cr_assert_str_eq(edgefirst_msgs_lidar_info_get_parameter_value(v, i), lidar_parameter_values[i]);
    }
    errno = 0;
    cr_assert_null(edgefirst_msgs_lidar_info_get_parameter_name(v, 3));
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_null(edgefirst_msgs_lidar_info_get_parameter_value(v, 3));
    cr_assert_eq(errno, EINVAL);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_time_sync(v), EDGEFIRST_MSGS_LIDAR_INFO_TIME_SYNC_GPTP);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_scan_rate(v), 10.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_scan_duration(v), 0.09375f, 0.0);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_points(v), 26000u);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_columns(v), 0u);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_rows(v), 0u);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_returns(v), 2);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_range_min(v), 0.25f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_range_max(v), 30.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_azimuth_min(v), -1.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_azimuth_max(v), 1.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_elevation_min(v), -0.75f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_elevation_max(v), 0.75f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_azimuth_step(v), 0.5f, 0.0);
    size_t n = 0;
    const float *low = edgefirst_msgs_lidar_info_get_elevation_low(v, &n);
    cr_assert_eq(n, 5u);
    cr_assert_eq(memcmp(low, lidar_elevation_low, sizeof(lidar_elevation_low)), 0);
    const float *high = edgefirst_msgs_lidar_info_get_elevation_high(v, &n);
    cr_assert_eq(n, 5u);
    cr_assert_eq(memcmp(high, lidar_elevation_high, sizeof(lidar_elevation_high)), 0);
    cr_assert_not_null(edgefirst_msgs_lidar_info_get_elevation_low(v, NULL));
    size_t cdr_len = 0;
    const uint8_t *cdr = edgefirst_msgs_lidar_info_as_cdr(v, &cdr_len);
    cr_assert_eq(cdr, b);
    cr_assert_eq(cdr_len, len);
    edgefirst_msgs_lidar_info_free(v);
    free(b);
}

Test(edgefirst_msgs, lidar_info_from_empty_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/LidarInfo_empty.cdr", &len);
    cr_assert_not_null(b, "failed to load LidarInfo_empty fixture");
    edgefirst_msgs_lidar_info_t *v = edgefirst_msgs_lidar_info_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_stamp_sec(v), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_stamp_nanosec(v), 0u);
    cr_assert_str_eq(edgefirst_msgs_lidar_info_get_frame_id(v), "");
    cr_assert_str_eq(edgefirst_msgs_lidar_info_get_family(v), "");
    cr_assert_str_eq(edgefirst_msgs_lidar_info_get_model(v), "");
    cr_assert_str_eq(edgefirst_msgs_lidar_info_get_serial(v), "");
    cr_assert_str_eq(edgefirst_msgs_lidar_info_get_firmware(v), "");
    cr_assert_eq(edgefirst_msgs_lidar_info_get_parameter_names_len(v), 0u);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_parameter_values_len(v), 0u);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_time_sync(v), EDGEFIRST_MSGS_LIDAR_INFO_TIME_SYNC_UNKNOWN);
    cr_assert(isnan(edgefirst_msgs_lidar_info_get_scan_rate(v)));
    cr_assert(isnan(edgefirst_msgs_lidar_info_get_scan_duration(v)));
    cr_assert_eq(edgefirst_msgs_lidar_info_get_points(v), 0u);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_columns(v), 0u);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_rows(v), 0u);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_returns(v), 0);
    cr_assert(isnan(edgefirst_msgs_lidar_info_get_range_min(v)));
    cr_assert(isnan(edgefirst_msgs_lidar_info_get_range_max(v)));
    cr_assert(isnan(edgefirst_msgs_lidar_info_get_azimuth_min(v)));
    cr_assert(isnan(edgefirst_msgs_lidar_info_get_azimuth_max(v)));
    cr_assert(isnan(edgefirst_msgs_lidar_info_get_elevation_min(v)));
    cr_assert(isnan(edgefirst_msgs_lidar_info_get_elevation_max(v)));
    cr_assert(isnan(edgefirst_msgs_lidar_info_get_azimuth_step(v)));
    size_t n = 99;
    edgefirst_msgs_lidar_info_get_elevation_low(v, &n);
    cr_assert_eq(n, 0u);
    n = 99;
    edgefirst_msgs_lidar_info_get_elevation_high(v, &n);
    cr_assert_eq(n, 0u);
    edgefirst_msgs_lidar_info_free(v);
    free(b);
}

Test(edgefirst_msgs, lidar_info_builder_build_matches_golden) {
    edgefirst_msgs_lidar_info_builder_t *b = lidar_info_golden_builder();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/LidarInfo.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_lidar_info_builder_free(b);
}

Test(edgefirst_msgs, lidar_info_builder_encode_into_matches_golden) {
    edgefirst_msgs_lidar_info_builder_t *b = lidar_info_golden_builder();
    cr_assert_not_null(b);
    uint8_t buf[512];
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_encode_into(b, buf, sizeof(buf), &len), 0);
    assert_matches_fixture(buf, len, "testdata/cdr/edgefirst_msgs/LidarInfo.cdr");

    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_encode_into(b, buf, len - 1, &len), -1);
    cr_assert_eq(errno, ENOBUFS);

    edgefirst_msgs_lidar_info_builder_free(b);
}

Test(edgefirst_msgs, lidar_info_builder_defaults) {
    edgefirst_msgs_lidar_info_builder_t *b = edgefirst_msgs_lidar_info_builder_new();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/LidarInfo_empty.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_lidar_info_builder_free(b);
}

Test(edgefirst_msgs, lidar_info_builder_null_args) {
    const char *const with_null[] = {"fps", NULL};
    const char bad_utf8[] = {(char) 0xFF, 0};
    const char *const with_bad_utf8[] = {"fps", bad_utf8};
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_frame_id(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_family(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_model(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_serial(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_firmware(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_parameter_names(NULL, lidar_parameter_names, 3), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_parameter_values(NULL, lidar_parameter_values, 3), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_elevation_low(NULL, lidar_elevation_low, 5), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_elevation_high(NULL, lidar_elevation_high, 5), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_lidar_info_builder_t *b = edgefirst_msgs_lidar_info_builder_new();
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_frame_id(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_family(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_model(b, bad_utf8), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_serial(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_firmware(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_parameter_names(b, NULL, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_parameter_names(b, with_null, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_parameter_values(b, NULL, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_parameter_values(b, with_bad_utf8, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_elevation_low(b, NULL, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_elevation_high(b, NULL, 2), -1);
    cr_assert_eq(errno, EINVAL);
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_parameter_names(b, NULL, 0), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_parameter_values(b, NULL, 0), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_elevation_low(b, NULL, 0), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_set_elevation_high(b, NULL, 0), 0);

    uint8_t *bytes = NULL;
    size_t len = 0;
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_build(NULL, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_build(b, NULL, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_build(b, &bytes, NULL), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t buf[128];
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_encode_into(NULL, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_encode_into(b, NULL, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_builder_encode_into(b, buf, sizeof(buf), NULL), -1);
    cr_assert_eq(errno, EINVAL);

    cr_assert_eq(edgefirst_msgs_lidar_info_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/LidarInfo_empty.cdr");
    edgefirst_schemas_bytes_free(bytes, len);

    edgefirst_msgs_lidar_info_builder_set_stamp(NULL, 1, 2);
    edgefirst_msgs_lidar_info_builder_set_time_sync(NULL, 1);
    edgefirst_msgs_lidar_info_builder_set_scan_rate(NULL, 1.0f);
    edgefirst_msgs_lidar_info_builder_set_scan_duration(NULL, 1.0f);
    edgefirst_msgs_lidar_info_builder_set_points(NULL, 1);
    edgefirst_msgs_lidar_info_builder_set_columns(NULL, 1);
    edgefirst_msgs_lidar_info_builder_set_rows(NULL, 1);
    edgefirst_msgs_lidar_info_builder_set_returns(NULL, 1);
    edgefirst_msgs_lidar_info_builder_set_range_min(NULL, 1.0f);
    edgefirst_msgs_lidar_info_builder_set_range_max(NULL, 1.0f);
    edgefirst_msgs_lidar_info_builder_set_azimuth_min(NULL, 1.0f);
    edgefirst_msgs_lidar_info_builder_set_azimuth_max(NULL, 1.0f);
    edgefirst_msgs_lidar_info_builder_set_elevation_min(NULL, 1.0f);
    edgefirst_msgs_lidar_info_builder_set_elevation_max(NULL, 1.0f);
    edgefirst_msgs_lidar_info_builder_set_azimuth_step(NULL, 1.0f);
    edgefirst_msgs_lidar_info_builder_free(NULL);
    edgefirst_msgs_lidar_info_builder_free(b);
}

Test(edgefirst_msgs, lidar_info_in_place_setters) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/LidarInfo.cdr", &len);
    cr_assert_not_null(b);
    cr_assert_eq(edgefirst_msgs_lidar_info_set_stamp(b, len, 10, 20), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_set_time_sync(b, len, EDGEFIRST_MSGS_LIDAR_INFO_TIME_SYNC_PTP), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_set_scan_rate(b, len, 20.0f), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_set_scan_duration(b, len, 0.5f), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_set_points(b, len, 101), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_set_columns(b, len, 102), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_set_rows(b, len, 103), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_set_returns(b, len, 3), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_set_range_min(b, len, 1.5f), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_set_range_max(b, len, 2.5f), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_set_azimuth_min(b, len, 3.5f), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_set_azimuth_max(b, len, 4.5f), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_set_elevation_min(b, len, 5.5f), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_set_elevation_max(b, len, 6.5f), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_set_azimuth_step(b, len, 7.5f), 0);

    edgefirst_msgs_lidar_info_t *v = edgefirst_msgs_lidar_info_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_stamp_sec(v), 10);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_stamp_nanosec(v), 20u);
    cr_assert_str_eq(edgefirst_msgs_lidar_info_get_frame_id(v), "test_frame");
    cr_assert_str_eq(edgefirst_msgs_lidar_info_get_firmware(v), "1.2.3");
    cr_assert_str_eq(edgefirst_msgs_lidar_info_get_parameter_value(v, 2), "gptp");
    cr_assert_eq(edgefirst_msgs_lidar_info_get_time_sync(v), EDGEFIRST_MSGS_LIDAR_INFO_TIME_SYNC_PTP);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_scan_rate(v), 20.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_scan_duration(v), 0.5f, 0.0);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_points(v), 101u);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_columns(v), 102u);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_rows(v), 103u);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_returns(v), 3);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_range_min(v), 1.5f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_range_max(v), 2.5f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_azimuth_min(v), 3.5f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_azimuth_max(v), 4.5f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_elevation_min(v), 5.5f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_elevation_max(v), 6.5f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_azimuth_step(v), 7.5f, 0.0);
    size_t n = 0;
    const float *high = edgefirst_msgs_lidar_info_get_elevation_high(v, &n);
    cr_assert_eq(n, 5u);
    cr_assert_eq(memcmp(high, lidar_elevation_high, sizeof(lidar_elevation_high)), 0);
    edgefirst_msgs_lidar_info_free(v);
    free(b);
}

Test(edgefirst_msgs, lidar_info_in_place_setter_errors) {
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_set_stamp(NULL, 0, 1, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_set_time_sync(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_set_points(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_set_azimuth_step(NULL, 0, 1.0f), -1);
    cr_assert_eq(errno, EINVAL);

    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/LidarInfo.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_lidar_info_set_azimuth_step(b, len - 1, 1.0f), -1);
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, lidar_info_from_cdr_null) {
    errno = 0;
    cr_assert_null(edgefirst_msgs_lidar_info_from_cdr(NULL, 100));
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, lidar_info_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    cr_assert_null(edgefirst_msgs_lidar_info_from_cdr(bad, sizeof(bad)));
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, lidar_info_from_cdr_truncated) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/LidarInfo.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_null(edgefirst_msgs_lidar_info_from_cdr(b, len - 1));
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, lidar_info_free_null) {
    edgefirst_msgs_lidar_info_free(NULL);
}

Test(edgefirst_msgs, lidar_info_getters_null) {
    cr_assert_eq(edgefirst_msgs_lidar_info_get_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_stamp_nanosec(NULL), 0u);
    cr_assert_null(edgefirst_msgs_lidar_info_get_frame_id(NULL));
    cr_assert_null(edgefirst_msgs_lidar_info_get_family(NULL));
    cr_assert_null(edgefirst_msgs_lidar_info_get_model(NULL));
    cr_assert_null(edgefirst_msgs_lidar_info_get_serial(NULL));
    cr_assert_null(edgefirst_msgs_lidar_info_get_firmware(NULL));
    cr_assert_eq(edgefirst_msgs_lidar_info_get_parameter_names_len(NULL), 0u);
    cr_assert_null(edgefirst_msgs_lidar_info_get_parameter_name(NULL, 0));
    cr_assert_eq(edgefirst_msgs_lidar_info_get_parameter_values_len(NULL), 0u);
    cr_assert_null(edgefirst_msgs_lidar_info_get_parameter_value(NULL, 0));
    cr_assert_eq(edgefirst_msgs_lidar_info_get_time_sync(NULL), 0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_scan_rate(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_scan_duration(NULL), 0.0f, 0.0);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_points(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_columns(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_rows(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_lidar_info_get_returns(NULL), 0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_range_min(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_range_max(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_azimuth_min(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_azimuth_max(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_elevation_min(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_elevation_max(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_lidar_info_get_azimuth_step(NULL), 0.0f, 0.0);
    size_t out_len = 99;
    cr_assert_null(edgefirst_msgs_lidar_info_get_elevation_low(NULL, &out_len));
    cr_assert_eq(out_len, 0u);
    out_len = 99;
    cr_assert_null(edgefirst_msgs_lidar_info_get_elevation_high(NULL, &out_len));
    cr_assert_eq(out_len, 0u);
    out_len = 99;
    cr_assert_null(edgefirst_msgs_lidar_info_as_cdr(NULL, &out_len));
    cr_assert_eq(out_len, 0u);
}

// ============================================================================
// ControllerStatus Tests
// ============================================================================

// Reason of ControllerStatus.cdr.
static edgefirst_msgs_reason_elem_t reason_obstacle_ahead(void) {
    edgefirst_msgs_reason_elem_t e = reason_unset();
    e.code = EDGEFIRST_MSGS_REASON_CODE_OBSTACLE_AHEAD;
    e.subject = EDGEFIRST_MSGS_REASON_SUBJECT_OBSTACLE;
    e.motion = EDGEFIRST_MSGS_REASON_MOTION_TOWARDS;
    e.side = EDGEFIRST_MSGS_REASON_SIDE_AHEAD;
    e.label = "person";
    e.subject_id = 17;
    e.position_x = 1.5;
    e.position_y = 0.25;
    e.position_z = 0.0;
    e.distance = 1.75f;
    e.along = 1.5f;
    e.time_in = 1.25f;
    e.time_out = 3.5f;
    e.eta = 2.25f;
    e.value = 0.875f;
    e.limit = 0.625f;
    return e;
}

typedef void (*controller_twist_getter)(const edgefirst_msgs_controller_status_t *,
                                        double *, double *, double *,
                                        double *, double *, double *);

// Asserts that the twist read through `get` has the six components given.
static void assert_controller_twist(const edgefirst_msgs_controller_status_t *v, controller_twist_getter get,
                                    double lx, double ly, double lz,
                                    double ax, double ay, double az) {
    double t[6] = {9.0, 9.0, 9.0, 9.0, 9.0, 9.0};
    get(v, &t[0], &t[1], &t[2], &t[3], &t[4], &t[5]);
    cr_assert(same_f64(t[0], lx) && same_f64(t[1], ly) && same_f64(t[2], lz));
    cr_assert(same_f64(t[3], ax) && same_f64(t[4], ay) && same_f64(t[5], az));
}

// `reason` is borrowed by the returned builder.
static edgefirst_msgs_controller_status_builder_t *
controller_status_golden_builder(const edgefirst_msgs_reason_elem_t *reason) {
    edgefirst_msgs_controller_status_builder_t *b = edgefirst_msgs_controller_status_builder_new();
    if (!b) return NULL;
    edgefirst_msgs_controller_status_builder_set_stamp(b, 1234567890, 123456789);
    if (edgefirst_msgs_controller_status_builder_set_frame_id(b, "base") != 0 ||
        edgefirst_msgs_controller_status_builder_set_reason(b, reason) != 0) {
        edgefirst_msgs_controller_status_builder_free(b);
        return NULL;
    }
    edgefirst_msgs_controller_status_builder_set_reset_stamp(b, 1234567000, 500);
    edgefirst_msgs_controller_status_builder_set_stops(b, 14);
    edgefirst_msgs_controller_status_builder_set_slowdowns(b, 27);
    edgefirst_msgs_controller_status_builder_set_waits(b, 5);
    edgefirst_msgs_controller_status_builder_set_blocks(b, 2);
    edgefirst_msgs_controller_status_builder_set_mode(b, EDGEFIRST_MSGS_CONTROLLER_STATUS_MODE_DRIVE);
    edgefirst_msgs_controller_status_builder_set_state(b, EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_ARRIVED);
    edgefirst_msgs_controller_status_builder_set_owner(b, EDGEFIRST_MSGS_CONTROLLER_STATUS_OWNER_NAVIGATION);
    edgefirst_msgs_controller_status_builder_set_robot_mode(b, EDGEFIRST_MSGS_CONTROLLER_STATUS_ROBOT_MODE_ESTOP);
    edgefirst_msgs_controller_status_builder_set_verdict(b, EDGEFIRST_MSGS_CONTROLLER_STATUS_VERDICT_STOPPED);
    edgefirst_msgs_controller_status_builder_set_speed_cap_term(b, EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_GUARD);
    edgefirst_msgs_controller_status_builder_set_speed_cap(b, 0.375f);
    edgefirst_msgs_controller_status_builder_set_free_distance(b, 1.25f);
    edgefirst_msgs_controller_status_builder_set_cross_track_error(b, -0.0625f);
    edgefirst_msgs_controller_status_builder_set_goal_distance(b, 8.5f);
    edgefirst_msgs_controller_status_builder_set_target_bearing(b, -0.25f);
    edgefirst_msgs_controller_status_builder_set_requested(b, 0.75, 0.125, 0.0, 0.0, 0.0, 0.25);
    edgefirst_msgs_controller_status_builder_set_sent(b, 0.375, 0.0625, 0.0, 0.0, 0.0, 0.125);
    edgefirst_msgs_controller_status_builder_set_measured(b, 0.5, -0.03125, 0.015625, -0.25, 0.5, 0.1875);
    return b;
}

Test(edgefirst_msgs, controller_status_constants) {
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_MODE_UNKNOWN, 0);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_MODE_WATCH, 1);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_MODE_DRIVE, 2);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_MODE_PREVIEW, 3);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_UNKNOWN, 0);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_IDLE, 1);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_FOLLOWING, 2);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_YIELDING, 3);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_BLOCKED, 4);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_ARRIVED, 5);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_PAUSED, 6);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_HOLDING, 7);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_AT_PASSAGE, 8);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_OWNER_NONE, 0);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_OWNER_NAVIGATION, 1);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_OWNER_FOLLOW, 2);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_OWNER_TELEOP, 3);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_OWNER_OPERATOR_STOP, 4);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_ROBOT_MODE_UNKNOWN, 0);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_ROBOT_MODE_MANUAL, 1);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_ROBOT_MODE_AUTO, 2);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_ROBOT_MODE_HOLD, 3);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_ROBOT_MODE_ESTOP, 4);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_VERDICT_UNKNOWN, 0);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_VERDICT_ADMIT, 1);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_VERDICT_SLOWED, 2);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_VERDICT_STOPPED, 3);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_NONE, 0);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_ROBOT_LIMIT, 1);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_PLANNER, 2);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_CURVATURE, 3);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_CLEARANCE, 4);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_APPROACH, 5);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_GUARD, 6);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_TARGET, 7);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_SEEN_FLOOR, 8);
    cr_assert_eq(EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_PASSAGE, 9);
}

Test(edgefirst_msgs, controller_status_from_golden_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ControllerStatus.cdr", &len);
    cr_assert_not_null(b, "failed to load ControllerStatus fixture");
    edgefirst_msgs_controller_status_t *v = edgefirst_msgs_controller_status_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_controller_status_get_stamp_sec(v), 1234567890);
    cr_assert_eq(edgefirst_msgs_controller_status_get_stamp_nanosec(v), 123456789u);
    cr_assert_str_eq(edgefirst_msgs_controller_status_get_frame_id(v), "base");
    cr_assert_eq(edgefirst_msgs_controller_status_get_reset_stamp_sec(v), 1234567000);
    cr_assert_eq(edgefirst_msgs_controller_status_get_reset_stamp_nanosec(v), 500u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_stops(v), 14u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_slowdowns(v), 27u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_waits(v), 5u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_blocks(v), 2u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_mode(v), EDGEFIRST_MSGS_CONTROLLER_STATUS_MODE_DRIVE);
    cr_assert_eq(edgefirst_msgs_controller_status_get_state(v), EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_ARRIVED);
    cr_assert_eq(edgefirst_msgs_controller_status_get_owner(v), EDGEFIRST_MSGS_CONTROLLER_STATUS_OWNER_NAVIGATION);
    cr_assert_eq(edgefirst_msgs_controller_status_get_robot_mode(v), EDGEFIRST_MSGS_CONTROLLER_STATUS_ROBOT_MODE_ESTOP);
    cr_assert_eq(edgefirst_msgs_controller_status_get_verdict(v), EDGEFIRST_MSGS_CONTROLLER_STATUS_VERDICT_STOPPED);
    cr_assert_eq(edgefirst_msgs_controller_status_get_speed_cap_term(v), EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_GUARD);
    cr_assert(edgefirst_msgs_controller_status_get_speed_cap(v) == 0.375f);
    cr_assert(edgefirst_msgs_controller_status_get_free_distance(v) == 1.25f);
    cr_assert(edgefirst_msgs_controller_status_get_cross_track_error(v) == -0.0625f);
    cr_assert(edgefirst_msgs_controller_status_get_goal_distance(v) == 8.5f);
    cr_assert(edgefirst_msgs_controller_status_get_target_bearing(v) == -0.25f);
    assert_controller_twist(v, edgefirst_msgs_controller_status_get_requested, 0.75, 0.125, 0.0, 0.0, 0.0, 0.25);
    assert_controller_twist(v, edgefirst_msgs_controller_status_get_sent, 0.375, 0.0625, 0.0, 0.0, 0.0, 0.125);
    assert_controller_twist(v, edgefirst_msgs_controller_status_get_measured, 0.5, -0.03125, 0.015625, -0.25, 0.5, 0.1875);
    double lx = 9.0, az = 9.0;
    edgefirst_msgs_controller_status_get_requested(v, &lx, NULL, NULL, NULL, NULL, &az);
    cr_assert(lx == 0.75 && az == 0.25);
    edgefirst_msgs_reason_elem_t reason = reason_obstacle_ahead();
    assert_reason(edgefirst_msgs_controller_status_get_reason(v), &reason);

    size_t cdr_len = 0;
    const uint8_t *cdr = edgefirst_msgs_controller_status_as_cdr(v, &cdr_len);
    cr_assert_eq(cdr, b);
    cr_assert_eq(cdr_len, len);
    edgefirst_msgs_controller_status_free(v);
    free(b);
}

Test(edgefirst_msgs, controller_status_from_empty_fixture) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ControllerStatus_empty.cdr", &len);
    cr_assert_not_null(b, "failed to load ControllerStatus_empty fixture");
    edgefirst_msgs_controller_status_t *v = edgefirst_msgs_controller_status_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_controller_status_get_stamp_sec(v), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_get_stamp_nanosec(v), 0u);
    cr_assert_str_eq(edgefirst_msgs_controller_status_get_frame_id(v), "");
    cr_assert_eq(edgefirst_msgs_controller_status_get_reset_stamp_sec(v), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_get_reset_stamp_nanosec(v), 0u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_stops(v), 0u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_slowdowns(v), 0u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_waits(v), 0u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_blocks(v), 0u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_mode(v), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_get_state(v), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_get_owner(v), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_get_robot_mode(v), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_get_verdict(v), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_get_speed_cap_term(v), 0);
    cr_assert(isnan(edgefirst_msgs_controller_status_get_speed_cap(v)));
    cr_assert(isnan(edgefirst_msgs_controller_status_get_free_distance(v)));
    cr_assert(isnan(edgefirst_msgs_controller_status_get_cross_track_error(v)));
    cr_assert(isnan(edgefirst_msgs_controller_status_get_goal_distance(v)));
    cr_assert(isnan(edgefirst_msgs_controller_status_get_target_bearing(v)));
    assert_controller_twist(v, edgefirst_msgs_controller_status_get_requested, NAN, NAN, NAN, NAN, NAN, NAN);
    assert_controller_twist(v, edgefirst_msgs_controller_status_get_sent, NAN, NAN, NAN, NAN, NAN, NAN);
    assert_controller_twist(v, edgefirst_msgs_controller_status_get_measured, NAN, NAN, NAN, NAN, NAN, NAN);
    edgefirst_msgs_reason_elem_t unset = reason_unset();
    assert_reason(edgefirst_msgs_controller_status_get_reason(v), &unset);
    edgefirst_msgs_controller_status_free(v);
    free(b);
}

Test(edgefirst_msgs, controller_status_builder_build_matches_golden) {
    edgefirst_msgs_reason_elem_t reason = reason_obstacle_ahead();
    edgefirst_msgs_controller_status_builder_t *b = controller_status_golden_builder(&reason);
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/ControllerStatus.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_controller_status_builder_free(b);
}

Test(edgefirst_msgs, controller_status_builder_encode_into_matches_golden) {
    edgefirst_msgs_reason_elem_t reason = reason_obstacle_ahead();
    edgefirst_msgs_controller_status_builder_t *b = controller_status_golden_builder(&reason);
    cr_assert_not_null(b);
    uint8_t buf[1024];
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_builder_encode_into(b, buf, sizeof(buf), &len), 0);
    assert_matches_fixture(buf, len, "testdata/cdr/edgefirst_msgs/ControllerStatus.cdr");

    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_builder_encode_into(b, buf, len - 1, &len), -1);
    cr_assert_eq(errno, ENOBUFS);

    edgefirst_msgs_controller_status_builder_free(b);
}

Test(edgefirst_msgs, controller_status_builder_defaults) {
    edgefirst_msgs_controller_status_builder_t *b = edgefirst_msgs_controller_status_builder_new();
    cr_assert_not_null(b);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/ControllerStatus_empty.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_controller_status_builder_free(b);
}

Test(edgefirst_msgs, controller_status_builder_reason_null_selects_unset) {
    edgefirst_msgs_reason_elem_t reason = reason_obstacle_ahead();
    edgefirst_msgs_controller_status_builder_t *b = edgefirst_msgs_controller_status_builder_new();
    cr_assert_not_null(b);
    cr_assert_eq(edgefirst_msgs_controller_status_builder_set_reason(b, &reason), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_builder_set_reason(b, NULL), 0);
    uint8_t *bytes = NULL;
    size_t len = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_builder_build(b, &bytes, &len), 0);
    assert_matches_fixture(bytes, len, "testdata/cdr/edgefirst_msgs/ControllerStatus_empty.cdr");
    edgefirst_schemas_bytes_free(bytes, len);
    edgefirst_msgs_controller_status_builder_free(b);
}

Test(edgefirst_msgs, controller_status_builder_null_args) {
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_builder_set_frame_id(NULL, "x"), -1);
    cr_assert_eq(errno, EINVAL);
    edgefirst_msgs_reason_elem_t reason = reason_unset();
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_builder_set_reason(NULL, &reason), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_controller_status_builder_t *b = edgefirst_msgs_controller_status_builder_new();
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_builder_set_frame_id(b, NULL), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t *bytes = NULL;
    size_t len = 0;
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_builder_build(NULL, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_builder_build(b, &bytes, NULL), -1);
    cr_assert_eq(errno, EINVAL);

    uint8_t buf[512];
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_builder_encode_into(NULL, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_builder_encode_into(b, NULL, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_builder_encode_into(b, buf, sizeof(buf), NULL), -1);
    cr_assert_eq(errno, EINVAL);

    reason.label = NULL;
    cr_assert_eq(edgefirst_msgs_controller_status_builder_set_reason(b, &reason), 0);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_builder_build(b, &bytes, &len), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_builder_encode_into(b, buf, sizeof(buf), &len), -1);
    cr_assert_eq(errno, EINVAL);

    edgefirst_msgs_controller_status_builder_set_stamp(NULL, 1, 2);
    edgefirst_msgs_controller_status_builder_set_reset_stamp(NULL, 1, 2);
    edgefirst_msgs_controller_status_builder_set_stops(NULL, 1);
    edgefirst_msgs_controller_status_builder_set_slowdowns(NULL, 1);
    edgefirst_msgs_controller_status_builder_set_waits(NULL, 1);
    edgefirst_msgs_controller_status_builder_set_blocks(NULL, 1);
    edgefirst_msgs_controller_status_builder_set_mode(NULL, 1);
    edgefirst_msgs_controller_status_builder_set_state(NULL, 1);
    edgefirst_msgs_controller_status_builder_set_owner(NULL, 1);
    edgefirst_msgs_controller_status_builder_set_robot_mode(NULL, 1);
    edgefirst_msgs_controller_status_builder_set_verdict(NULL, 1);
    edgefirst_msgs_controller_status_builder_set_speed_cap_term(NULL, 1);
    edgefirst_msgs_controller_status_builder_set_speed_cap(NULL, 1.0f);
    edgefirst_msgs_controller_status_builder_set_free_distance(NULL, 1.0f);
    edgefirst_msgs_controller_status_builder_set_cross_track_error(NULL, 1.0f);
    edgefirst_msgs_controller_status_builder_set_goal_distance(NULL, 1.0f);
    edgefirst_msgs_controller_status_builder_set_target_bearing(NULL, 1.0f);
    edgefirst_msgs_controller_status_builder_set_requested(NULL, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0);
    edgefirst_msgs_controller_status_builder_set_sent(NULL, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0);
    edgefirst_msgs_controller_status_builder_set_measured(NULL, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0);
    edgefirst_msgs_controller_status_builder_free(NULL);
    edgefirst_msgs_controller_status_builder_free(b);
}

Test(edgefirst_msgs, controller_status_in_place_setters) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ControllerStatus.cdr", &len);
    cr_assert_not_null(b);
    cr_assert_eq(edgefirst_msgs_controller_status_set_stamp(b, len, 10, 20), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_reset_stamp(b, len, 30, 40), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_stops(b, len, 301), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_slowdowns(b, len, 302), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_waits(b, len, 303), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_blocks(b, len, 304), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_mode(b, len, EDGEFIRST_MSGS_CONTROLLER_STATUS_MODE_WATCH), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_state(b, len, EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_YIELDING), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_owner(b, len, EDGEFIRST_MSGS_CONTROLLER_STATUS_OWNER_TELEOP), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_robot_mode(b, len, EDGEFIRST_MSGS_CONTROLLER_STATUS_ROBOT_MODE_HOLD), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_verdict(b, len, EDGEFIRST_MSGS_CONTROLLER_STATUS_VERDICT_SLOWED), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_speed_cap_term(b, len, EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_APPROACH), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_speed_cap(b, len, 0.25f), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_free_distance(b, len, 3.5f), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_cross_track_error(b, len, -0.125f), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_goal_distance(b, len, 6.75f), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_target_bearing(b, len, 0.5f), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_requested(b, len, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_sent(b, len, -1.0, -2.0, -3.0, -4.0, -5.0, -6.0), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_set_measured(b, len, 0.5, 0.25, 0.125, -0.5, -0.25, -0.125), 0);

    edgefirst_msgs_controller_status_t *v = edgefirst_msgs_controller_status_from_cdr(b, len);
    cr_assert_not_null(v);
    cr_assert_eq(edgefirst_msgs_controller_status_get_stamp_sec(v), 10);
    cr_assert_eq(edgefirst_msgs_controller_status_get_stamp_nanosec(v), 20u);
    cr_assert_str_eq(edgefirst_msgs_controller_status_get_frame_id(v), "base");
    cr_assert_eq(edgefirst_msgs_controller_status_get_reset_stamp_sec(v), 30);
    cr_assert_eq(edgefirst_msgs_controller_status_get_reset_stamp_nanosec(v), 40u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_stops(v), 301u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_slowdowns(v), 302u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_waits(v), 303u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_blocks(v), 304u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_mode(v), EDGEFIRST_MSGS_CONTROLLER_STATUS_MODE_WATCH);
    cr_assert_eq(edgefirst_msgs_controller_status_get_state(v), EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_YIELDING);
    cr_assert_eq(edgefirst_msgs_controller_status_get_owner(v), EDGEFIRST_MSGS_CONTROLLER_STATUS_OWNER_TELEOP);
    cr_assert_eq(edgefirst_msgs_controller_status_get_robot_mode(v), EDGEFIRST_MSGS_CONTROLLER_STATUS_ROBOT_MODE_HOLD);
    cr_assert_eq(edgefirst_msgs_controller_status_get_verdict(v), EDGEFIRST_MSGS_CONTROLLER_STATUS_VERDICT_SLOWED);
    cr_assert_eq(edgefirst_msgs_controller_status_get_speed_cap_term(v), EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_APPROACH);
    cr_assert(edgefirst_msgs_controller_status_get_speed_cap(v) == 0.25f);
    cr_assert(edgefirst_msgs_controller_status_get_free_distance(v) == 3.5f);
    cr_assert(edgefirst_msgs_controller_status_get_cross_track_error(v) == -0.125f);
    cr_assert(edgefirst_msgs_controller_status_get_goal_distance(v) == 6.75f);
    cr_assert(edgefirst_msgs_controller_status_get_target_bearing(v) == 0.5f);
    assert_controller_twist(v, edgefirst_msgs_controller_status_get_requested, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0);
    assert_controller_twist(v, edgefirst_msgs_controller_status_get_sent, -1.0, -2.0, -3.0, -4.0, -5.0, -6.0);
    assert_controller_twist(v, edgefirst_msgs_controller_status_get_measured, 0.5, 0.25, 0.125, -0.5, -0.25, -0.125);
    edgefirst_msgs_reason_elem_t reason = reason_obstacle_ahead();
    assert_reason(edgefirst_msgs_controller_status_get_reason(v), &reason);
    edgefirst_msgs_controller_status_free(v);
    free(b);
}

Test(edgefirst_msgs, controller_status_in_place_setter_errors) {
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_stamp(NULL, 0, 1, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_reset_stamp(NULL, 0, 1, 2), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_stops(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_slowdowns(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_waits(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_blocks(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_mode(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_state(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_owner(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_robot_mode(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_verdict(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_speed_cap_term(NULL, 0, 1), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_speed_cap(NULL, 0, 1.0f), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_free_distance(NULL, 0, 1.0f), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_cross_track_error(NULL, 0, 1.0f), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_goal_distance(NULL, 0, 1.0f), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_target_bearing(NULL, 0, 1.0f), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_requested(NULL, 0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_sent(NULL, 0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0), -1);
    cr_assert_eq(errno, EINVAL);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_measured(NULL, 0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0), -1);
    cr_assert_eq(errno, EINVAL);

    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ControllerStatus.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_stops(b, len - 1, 1), -1);
    cr_assert_eq(errno, EBADMSG);
    errno = 0;
    cr_assert_eq(edgefirst_msgs_controller_status_set_measured(b, len - 1, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0), -1);
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, controller_status_from_cdr_null) {
    errno = 0;
    cr_assert_null(edgefirst_msgs_controller_status_from_cdr(NULL, 100));
    cr_assert_eq(errno, EINVAL);
}

Test(edgefirst_msgs, controller_status_from_cdr_invalid) {
    uint8_t bad[] = {0xDE, 0xAD, 0xBE, 0xEF};
    errno = 0;
    cr_assert_null(edgefirst_msgs_controller_status_from_cdr(bad, sizeof(bad)));
    cr_assert_eq(errno, EBADMSG);
}

Test(edgefirst_msgs, controller_status_from_cdr_truncated) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ControllerStatus.cdr", &len);
    cr_assert_not_null(b);
    errno = 0;
    cr_assert_null(edgefirst_msgs_controller_status_from_cdr(b, len - 1));
    cr_assert_eq(errno, EBADMSG);
    free(b);
}

Test(edgefirst_msgs, controller_status_free_null) {
    edgefirst_msgs_controller_status_free(NULL);
}

Test(edgefirst_msgs, controller_status_getters_null) {
    cr_assert_eq(edgefirst_msgs_controller_status_get_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_get_stamp_nanosec(NULL), 0u);
    cr_assert_null(edgefirst_msgs_controller_status_get_frame_id(NULL));
    cr_assert_eq(edgefirst_msgs_controller_status_get_reset_stamp_sec(NULL), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_get_reset_stamp_nanosec(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_stops(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_slowdowns(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_waits(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_blocks(NULL), 0u);
    cr_assert_eq(edgefirst_msgs_controller_status_get_mode(NULL), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_get_state(NULL), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_get_owner(NULL), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_get_robot_mode(NULL), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_get_verdict(NULL), 0);
    cr_assert_eq(edgefirst_msgs_controller_status_get_speed_cap_term(NULL), 0);
    cr_assert_float_eq(edgefirst_msgs_controller_status_get_speed_cap(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_controller_status_get_free_distance(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_controller_status_get_cross_track_error(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_controller_status_get_goal_distance(NULL), 0.0f, 0.0);
    cr_assert_float_eq(edgefirst_msgs_controller_status_get_target_bearing(NULL), 0.0f, 0.0);
    assert_controller_twist(NULL, edgefirst_msgs_controller_status_get_requested, 9.0, 9.0, 9.0, 9.0, 9.0, 9.0);
    assert_controller_twist(NULL, edgefirst_msgs_controller_status_get_sent, 9.0, 9.0, 9.0, 9.0, 9.0, 9.0);
    assert_controller_twist(NULL, edgefirst_msgs_controller_status_get_measured, 9.0, 9.0, 9.0, 9.0, 9.0, 9.0);
    errno = 0;
    cr_assert_null(edgefirst_msgs_controller_status_get_reason(NULL));
    cr_assert_eq(errno, EINVAL);
    size_t out_len = 99;
    cr_assert_null(edgefirst_msgs_controller_status_as_cdr(NULL, &out_len));
    cr_assert_eq(out_len, 0u);
}

Test(memory_safety, edgefirst_msgs_reason_free_rejects_controller_status_borrowed) {
    size_t len = 0;
    uint8_t *b = load_fixture("testdata/cdr/edgefirst_msgs/ControllerStatus.cdr", &len);
    cr_assert_not_null(b);
    edgefirst_msgs_controller_status_t *v = edgefirst_msgs_controller_status_from_cdr(b, len);
    cr_assert_not_null(v);
    const edgefirst_msgs_reason_t *borrowed = edgefirst_msgs_controller_status_get_reason(v);
    cr_assert_not_null(borrowed);
    errno = 0;
    edgefirst_msgs_reason_free((edgefirst_msgs_reason_t *) borrowed);
    cr_assert_eq(errno, EINVAL);
    edgefirst_msgs_reason_elem_t reason = reason_obstacle_ahead();
    assert_reason(edgefirst_msgs_controller_status_get_reason(v), &reason);
    edgefirst_msgs_controller_status_free(v);
    free(b);
}
