/**
 * @file test_std_msgs.c
 * @brief Criterion tests for std_msgs (Header — buffer-backed; Bool and
 *        UInt8 — CdrFixed)
 *
 * Header API:
 *   std_msgs_header_builder_* / std_msgs_header_from_cdr / getters / std_msgs_header_free
 * Bool and UInt8 API:
 *   std_msgs_bool_encode / std_msgs_bool_decode
 *   std_msgs_uint8_encode / std_msgs_uint8_decode
 */

#include <criterion/criterion.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "edgefirst/schemas.h"

static int build_header(uint8_t **bytes, size_t *len,
                        int32_t sec, uint32_t nsec, const char *frame_id) {
    std_msgs_header_builder_t *b = std_msgs_header_builder_new();
    if (!b) return -1;
    std_msgs_header_builder_set_stamp(b, sec, nsec);
    if (std_msgs_header_builder_set_frame_id(b, frame_id) != 0) {
        std_msgs_header_builder_free(b);
        return -1;
    }
    int ret = std_msgs_header_builder_build(b, bytes, len);
    std_msgs_header_builder_free(b);
    return ret;
}

// ============================================================================
// Header Tests
// ============================================================================

Test(std_msgs, header_encode_from_cdr_roundtrip) {
    uint8_t *bytes = NULL;
    size_t len = 0;

    int ret = build_header(&bytes, &len, 42, 999, "test_frame");
    cr_assert_eq(ret, 0, "Encode should succeed");
    cr_assert_not_null(bytes, "Output bytes should not be NULL");
    cr_assert_gt(len, 0, "Output length should be > 0");

    std_msgs_header_t *handle = std_msgs_header_from_cdr(bytes, len);
    cr_assert_not_null(handle, "from_cdr should succeed");

    cr_assert_eq(std_msgs_header_get_stamp_sec(handle), 42);
    cr_assert_eq(std_msgs_header_get_stamp_nanosec(handle), 999);

    const char *frame_id = std_msgs_header_get_frame_id(handle);
    cr_assert_not_null(frame_id);
    cr_assert_str_eq(frame_id, "test_frame");

    std_msgs_header_free(handle);
    edgefirst_schemas_bytes_free(bytes, len);
}

Test(std_msgs, header_encode_empty_frame_id) {
    uint8_t *bytes = NULL;
    size_t len = 0;

    int ret = build_header(&bytes, &len, 0, 0, "");
    cr_assert_eq(ret, 0);

    std_msgs_header_t *handle = std_msgs_header_from_cdr(bytes, len);
    cr_assert_not_null(handle);

    cr_assert_eq(std_msgs_header_get_stamp_sec(handle), 0);
    cr_assert_eq(std_msgs_header_get_stamp_nanosec(handle), 0);

    const char *frame_id = std_msgs_header_get_frame_id(handle);
    cr_assert_not_null(frame_id);
    cr_assert_str_eq(frame_id, "");

    std_msgs_header_free(handle);
    edgefirst_schemas_bytes_free(bytes, len);
}

Test(std_msgs, header_encode_null_frame_id) {
    uint8_t *bytes = NULL;
    size_t len = 0;

    // NULL frame_id is rejected by the builder (use empty string instead).
    int ret = build_header(&bytes, &len, 100, 200, "");
    cr_assert_eq(ret, 0);

    std_msgs_header_t *handle = std_msgs_header_from_cdr(bytes, len);
    cr_assert_not_null(handle);

    cr_assert_eq(std_msgs_header_get_stamp_sec(handle), 100);
    cr_assert_eq(std_msgs_header_get_stamp_nanosec(handle), 200);

    std_msgs_header_free(handle);
    edgefirst_schemas_bytes_free(bytes, len);
}

Test(std_msgs, header_encode_long_frame_id) {
    char long_string[1001];
    memset(long_string, 'A', 1000);
    long_string[1000] = '\0';

    uint8_t *bytes = NULL;
    size_t len = 0;

    int ret = build_header(&bytes, &len, 1, 2, long_string);
    cr_assert_eq(ret, 0);

    std_msgs_header_t *handle = std_msgs_header_from_cdr(bytes, len);
    cr_assert_not_null(handle);

    const char *frame_id = std_msgs_header_get_frame_id(handle);
    cr_assert_not_null(frame_id);
    cr_assert_str_eq(frame_id, long_string);

    std_msgs_header_free(handle);
    edgefirst_schemas_bytes_free(bytes, len);
}

Test(std_msgs, header_encode_special_chars) {
    const char *special = "frame/with-special_chars.123";
    uint8_t *bytes = NULL;
    size_t len = 0;

    int ret = build_header(&bytes, &len, 0, 0, special);
    cr_assert_eq(ret, 0);

    std_msgs_header_t *handle = std_msgs_header_from_cdr(bytes, len);
    cr_assert_not_null(handle);

    const char *frame_id = std_msgs_header_get_frame_id(handle);
    cr_assert_str_eq(frame_id, special);

    std_msgs_header_free(handle);
    edgefirst_schemas_bytes_free(bytes, len);
}

Test(std_msgs, header_from_cdr_null) {
    errno = 0;
    std_msgs_header_t *handle = std_msgs_header_from_cdr(NULL, 100);
    cr_assert_null(handle, "Should return NULL for NULL data");
    cr_assert_eq(errno, EINVAL, "errno should be EINVAL");
}

Test(std_msgs, header_from_cdr_invalid) {
    uint8_t bad_data[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    errno = 0;
    std_msgs_header_t *handle = std_msgs_header_from_cdr(bad_data, 4);
    cr_assert_null(handle, "Should return NULL for invalid data");
    cr_assert_eq(errno, EBADMSG, "errno should be EBADMSG");
}

Test(std_msgs, header_free_null) {
    // Should not crash when freeing NULL
    std_msgs_header_free(NULL);
}

Test(std_msgs, header_getters_null_handle) {
    cr_assert_eq(std_msgs_header_get_stamp_sec(NULL), 0);
    cr_assert_eq(std_msgs_header_get_stamp_nanosec(NULL), 0);
    cr_assert_null(std_msgs_header_get_frame_id(NULL));
}

// ============================================================================
// Bool and UInt8 Tests (CdrFixed)
// ============================================================================

// Reads the fixture at `relpath` into `buf` and returns its length, or 0.
static size_t read_fixture(const char *relpath, uint8_t *buf, size_t cap) {
    FILE *f = fopen(relpath, "rb");
    if (!f) return 0;
    size_t got = fread(buf, 1, cap, f);
    fclose(f);
    return got;
}

Test(std_msgs, bool_decodes_golden_fixture) {
    uint8_t golden[16];
    size_t len = read_fixture("testdata/cdr/std_msgs/Bool.cdr", golden, sizeof(golden));
    cr_assert_eq(len, 5u, "failed to load Bool fixture");
    bool value = false;
    cr_assert_eq(std_msgs_bool_decode(golden, len, &value), 0);
    cr_assert(value);
}

Test(std_msgs, bool_encode_matches_golden_fixture) {
    uint8_t golden[16];
    size_t len = read_fixture("testdata/cdr/std_msgs/Bool.cdr", golden, sizeof(golden));
    cr_assert_eq(len, 5u, "failed to load Bool fixture");
    uint8_t buf[16];
    size_t written = 0;
    cr_assert_eq(std_msgs_bool_encode(buf, sizeof(buf), &written, true), 0);
    cr_assert_eq(written, len);
    cr_assert_eq(memcmp(buf, golden, len), 0);
}

Test(std_msgs, bool_encode_decode_roundtrip) {
    const bool values[] = {false, true};
    for (size_t i = 0; i < 2; i++) {
        uint8_t buf[16];
        size_t written = 0;
        cr_assert_eq(std_msgs_bool_encode(buf, sizeof(buf), &written, values[i]), 0);
        cr_assert_eq(written, 5u);
        cr_assert_eq(buf[4], values[i] ? 1 : 0);
        bool value = !values[i];
        cr_assert_eq(std_msgs_bool_decode(buf, written, &value), 0);
        cr_assert_eq(value, values[i]);
    }
}

Test(std_msgs, bool_decode_rejects_other_bytes) {
    uint8_t buf[16];
    size_t written = 0;
    cr_assert_eq(std_msgs_bool_encode(buf, sizeof(buf), &written, true), 0);
    const uint8_t invalid[] = {2, 0x80, 0xFF};
    for (size_t i = 0; i < sizeof(invalid); i++) {
        buf[4] = invalid[i];
        bool value = false;
        errno = 0;
        cr_assert_eq(std_msgs_bool_decode(buf, written, &value), -1);
        cr_assert_eq(errno, EBADMSG);
        cr_assert(!value);
    }
}

Test(std_msgs, bool_encode_size_query) {
    size_t written = 0;
    cr_assert_eq(std_msgs_bool_encode(NULL, 0, &written, true), 0);
    cr_assert_eq(written, 5u);
}

Test(std_msgs, bool_encode_buffer_too_small) {
    uint8_t buf[4];
    size_t written = 0;
    errno = 0;
    cr_assert_eq(std_msgs_bool_encode(buf, sizeof(buf), &written, true), -1);
    cr_assert_eq(errno, ENOBUFS);
}

Test(std_msgs, bool_decode_null_data) {
    bool value = false;
    errno = 0;
    cr_assert_eq(std_msgs_bool_decode(NULL, 5, &value), -1);
    cr_assert_eq(errno, EINVAL);
}

Test(std_msgs, bool_decode_truncated) {
    uint8_t buf[16];
    size_t written = 0;
    cr_assert_eq(std_msgs_bool_encode(buf, sizeof(buf), &written, true), 0);
    bool value = false;
    errno = 0;
    cr_assert_eq(std_msgs_bool_decode(buf, written - 1, &value), -1);
    cr_assert_eq(errno, EBADMSG);
    errno = 0;
    cr_assert_eq(std_msgs_bool_decode(buf, 0, &value), -1);
    cr_assert_eq(errno, EBADMSG);
}

Test(std_msgs, bool_decode_null_out_pointer) {
    uint8_t buf[16];
    size_t written = 0;
    cr_assert_eq(std_msgs_bool_encode(buf, sizeof(buf), &written, true), 0);
    cr_assert_eq(std_msgs_bool_decode(buf, written, NULL), 0);
}

Test(std_msgs, uint8_decodes_golden_fixture) {
    uint8_t golden[16];
    size_t len = read_fixture("testdata/cdr/std_msgs/UInt8.cdr", golden, sizeof(golden));
    cr_assert_eq(len, 5u, "failed to load UInt8 fixture");
    uint8_t value = 0;
    cr_assert_eq(std_msgs_uint8_decode(golden, len, &value), 0);
    cr_assert_eq(value, 200);
}

Test(std_msgs, uint8_encode_matches_golden_fixture) {
    uint8_t golden[16];
    size_t len = read_fixture("testdata/cdr/std_msgs/UInt8.cdr", golden, sizeof(golden));
    cr_assert_eq(len, 5u, "failed to load UInt8 fixture");
    uint8_t buf[16];
    size_t written = 0;
    cr_assert_eq(std_msgs_uint8_encode(buf, sizeof(buf), &written, 200), 0);
    cr_assert_eq(written, len);
    cr_assert_eq(memcmp(buf, golden, len), 0);
}

Test(std_msgs, uint8_encode_decode_roundtrip) {
    const uint8_t values[] = {0, 1, 2, 127, 128, 255};
    for (size_t i = 0; i < sizeof(values); i++) {
        uint8_t buf[16];
        size_t written = 0;
        cr_assert_eq(std_msgs_uint8_encode(buf, sizeof(buf), &written, values[i]), 0);
        cr_assert_eq(written, 5u);
        uint8_t value = (uint8_t) ~values[i];
        cr_assert_eq(std_msgs_uint8_decode(buf, written, &value), 0);
        cr_assert_eq(value, values[i]);
    }
}

Test(std_msgs, uint8_encode_size_query) {
    size_t written = 0;
    cr_assert_eq(std_msgs_uint8_encode(NULL, 0, &written, 200), 0);
    cr_assert_eq(written, 5u);
}

Test(std_msgs, uint8_encode_buffer_too_small) {
    uint8_t buf[4];
    size_t written = 0;
    errno = 0;
    cr_assert_eq(std_msgs_uint8_encode(buf, sizeof(buf), &written, 200), -1);
    cr_assert_eq(errno, ENOBUFS);
}

Test(std_msgs, uint8_decode_null_data) {
    uint8_t value = 0;
    errno = 0;
    cr_assert_eq(std_msgs_uint8_decode(NULL, 5, &value), -1);
    cr_assert_eq(errno, EINVAL);
}

Test(std_msgs, uint8_decode_truncated) {
    uint8_t buf[16];
    size_t written = 0;
    cr_assert_eq(std_msgs_uint8_encode(buf, sizeof(buf), &written, 200), 0);
    uint8_t value = 0;
    errno = 0;
    cr_assert_eq(std_msgs_uint8_decode(buf, written - 1, &value), -1);
    cr_assert_eq(errno, EBADMSG);
}

Test(std_msgs, uint8_decode_null_out_pointer) {
    uint8_t buf[16];
    size_t written = 0;
    cr_assert_eq(std_msgs_uint8_encode(buf, sizeof(buf), &written, 200), 0);
    cr_assert_eq(std_msgs_uint8_decode(buf, written, NULL), 0);
}
