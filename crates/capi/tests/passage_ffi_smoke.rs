// SPDX-License-Identifier: Apache-2.0
// Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

//! Smoke tests for the C FFI of `edgefirst_msgs/Passage` and
//! `edgefirst_msgs/PassageArray`.
//!
//! Views are checked against the golden CDR fixtures under
//! `testdata/cdr/edgefirst_msgs/`; the builders must reproduce the same
//! fixtures byte for byte, and the in-place setters and the NULL and error
//! paths are covered.

#![allow(non_camel_case_types)]

// Compiled as an in-crate unit test module (see src/lib.rs), so the crate's
// `#[no_mangle]` FFI exports are defined in this same test binary and the
// `extern "C"` declarations below bind to them directly.

use edgefirst_schemas::builtin_interfaces::Time;
use edgefirst_schemas::edgefirst_msgs::{self, passage, PassageView};
use edgefirst_schemas::geometry_msgs::Point;
use std::ffi::{CStr, CString};
use std::mem::MaybeUninit;
use std::os::raw::c_char;
use std::ptr;

enum edgefirst_msgs_passage_t {}
enum edgefirst_msgs_passage_builder_t {}
enum edgefirst_msgs_passage_array_t {}
enum edgefirst_msgs_passage_array_builder_t {}

/// C-POD descriptor for a `Passage`.
#[repr(C)]
struct edgefirst_msgs_passage_elem_t {
    id: u32,
    kind: u8,
    state: u8,
    sources: u8,
    opens: u8,
    label: *const c_char,
    confidence: f32,
    start_x: f64,
    start_y: f64,
    start_z: f64,
    end_x: f64,
    end_y: f64,
    end_z: f64,
    clear_width: f32,
    swing: f32,
    angle: f32,
    unseen: f32,
    since_change: f32,
}

extern "C" {
    fn edgefirst_msgs_passage_from_cdr(
        data: *const u8,
        len: usize,
    ) -> *mut edgefirst_msgs_passage_t;
    fn edgefirst_msgs_passage_free(view: *mut edgefirst_msgs_passage_t);
    fn edgefirst_msgs_passage_get_id(view: *const edgefirst_msgs_passage_t) -> u32;
    fn edgefirst_msgs_passage_get_kind(view: *const edgefirst_msgs_passage_t) -> u8;
    fn edgefirst_msgs_passage_get_state(view: *const edgefirst_msgs_passage_t) -> u8;
    fn edgefirst_msgs_passage_get_sources(view: *const edgefirst_msgs_passage_t) -> u8;
    fn edgefirst_msgs_passage_get_opens(view: *const edgefirst_msgs_passage_t) -> u8;
    fn edgefirst_msgs_passage_get_label(view: *const edgefirst_msgs_passage_t) -> *const c_char;
    fn edgefirst_msgs_passage_get_confidence(view: *const edgefirst_msgs_passage_t) -> f32;
    fn edgefirst_msgs_passage_get_start(
        view: *const edgefirst_msgs_passage_t,
        x: *mut f64,
        y: *mut f64,
        z: *mut f64,
    );
    fn edgefirst_msgs_passage_get_end(
        view: *const edgefirst_msgs_passage_t,
        x: *mut f64,
        y: *mut f64,
        z: *mut f64,
    );
    fn edgefirst_msgs_passage_get_clear_width(view: *const edgefirst_msgs_passage_t) -> f32;
    fn edgefirst_msgs_passage_get_swing(view: *const edgefirst_msgs_passage_t) -> f32;
    fn edgefirst_msgs_passage_get_angle(view: *const edgefirst_msgs_passage_t) -> f32;
    fn edgefirst_msgs_passage_get_unseen(view: *const edgefirst_msgs_passage_t) -> f32;
    fn edgefirst_msgs_passage_get_since_change(view: *const edgefirst_msgs_passage_t) -> f32;

    fn edgefirst_msgs_passage_elem_init(elem: *mut edgefirst_msgs_passage_elem_t);
    fn edgefirst_msgs_passage_builder_new() -> *mut edgefirst_msgs_passage_builder_t;
    fn edgefirst_msgs_passage_builder_free(b: *mut edgefirst_msgs_passage_builder_t);
    fn edgefirst_msgs_passage_builder_set_id(b: *mut edgefirst_msgs_passage_builder_t, v: u32);
    fn edgefirst_msgs_passage_builder_set_kind(b: *mut edgefirst_msgs_passage_builder_t, v: u8);
    fn edgefirst_msgs_passage_builder_set_state(b: *mut edgefirst_msgs_passage_builder_t, v: u8);
    fn edgefirst_msgs_passage_builder_set_sources(b: *mut edgefirst_msgs_passage_builder_t, v: u8);
    fn edgefirst_msgs_passage_builder_set_opens(b: *mut edgefirst_msgs_passage_builder_t, v: u8);
    fn edgefirst_msgs_passage_builder_set_label(
        b: *mut edgefirst_msgs_passage_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_passage_builder_set_confidence(
        b: *mut edgefirst_msgs_passage_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_passage_builder_set_start(
        b: *mut edgefirst_msgs_passage_builder_t,
        x: f64,
        y: f64,
        z: f64,
    );
    fn edgefirst_msgs_passage_builder_set_end(
        b: *mut edgefirst_msgs_passage_builder_t,
        x: f64,
        y: f64,
        z: f64,
    );
    fn edgefirst_msgs_passage_builder_set_clear_width(
        b: *mut edgefirst_msgs_passage_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_passage_builder_set_swing(b: *mut edgefirst_msgs_passage_builder_t, v: f32);
    fn edgefirst_msgs_passage_builder_set_angle(b: *mut edgefirst_msgs_passage_builder_t, v: f32);
    fn edgefirst_msgs_passage_builder_set_unseen(b: *mut edgefirst_msgs_passage_builder_t, v: f32);
    fn edgefirst_msgs_passage_builder_set_since_change(
        b: *mut edgefirst_msgs_passage_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_passage_builder_build(
        b: *mut edgefirst_msgs_passage_builder_t,
        out_bytes: *mut *mut u8,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_passage_builder_encode_into(
        b: *mut edgefirst_msgs_passage_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    fn edgefirst_msgs_passage_set_id(buf: *mut u8, len: usize, v: u32) -> i32;
    fn edgefirst_msgs_passage_set_kind(buf: *mut u8, len: usize, v: u8) -> i32;
    fn edgefirst_msgs_passage_set_state(buf: *mut u8, len: usize, v: u8) -> i32;
    fn edgefirst_msgs_passage_set_sources(buf: *mut u8, len: usize, v: u8) -> i32;
    fn edgefirst_msgs_passage_set_opens(buf: *mut u8, len: usize, v: u8) -> i32;
    fn edgefirst_msgs_passage_set_confidence(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_passage_set_start(buf: *mut u8, len: usize, x: f64, y: f64, z: f64) -> i32;
    fn edgefirst_msgs_passage_set_end(buf: *mut u8, len: usize, x: f64, y: f64, z: f64) -> i32;
    fn edgefirst_msgs_passage_set_clear_width(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_passage_set_swing(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_passage_set_angle(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_passage_set_unseen(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_passage_set_since_change(buf: *mut u8, len: usize, v: f32) -> i32;

    fn edgefirst_msgs_passage_array_from_cdr(
        data: *const u8,
        len: usize,
    ) -> *mut edgefirst_msgs_passage_array_t;
    fn edgefirst_msgs_passage_array_free(view: *mut edgefirst_msgs_passage_array_t);
    fn edgefirst_msgs_passage_array_get_stamp_sec(
        view: *const edgefirst_msgs_passage_array_t,
    ) -> i32;
    fn edgefirst_msgs_passage_array_get_stamp_nanosec(
        view: *const edgefirst_msgs_passage_array_t,
    ) -> u32;
    fn edgefirst_msgs_passage_array_get_frame_id(
        view: *const edgefirst_msgs_passage_array_t,
    ) -> *const c_char;
    fn edgefirst_msgs_passage_array_get_source(
        view: *const edgefirst_msgs_passage_array_t,
    ) -> *const c_char;
    fn edgefirst_msgs_passage_array_get_passages_len(
        view: *const edgefirst_msgs_passage_array_t,
    ) -> u32;
    fn edgefirst_msgs_passage_array_get_passage(
        view: *const edgefirst_msgs_passage_array_t,
        index: u32,
    ) -> *const edgefirst_msgs_passage_t;
    fn edgefirst_msgs_passage_array_as_cdr(
        view: *const edgefirst_msgs_passage_array_t,
        out_len: *mut usize,
    ) -> *const u8;

    fn edgefirst_msgs_passage_array_builder_new() -> *mut edgefirst_msgs_passage_array_builder_t;
    fn edgefirst_msgs_passage_array_builder_free(b: *mut edgefirst_msgs_passage_array_builder_t);
    fn edgefirst_msgs_passage_array_builder_set_stamp(
        b: *mut edgefirst_msgs_passage_array_builder_t,
        sec: i32,
        nanosec: u32,
    );
    fn edgefirst_msgs_passage_array_builder_set_frame_id(
        b: *mut edgefirst_msgs_passage_array_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_passage_array_builder_set_source(
        b: *mut edgefirst_msgs_passage_array_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_passage_array_builder_set_passages(
        b: *mut edgefirst_msgs_passage_array_builder_t,
        passages: *const edgefirst_msgs_passage_elem_t,
        count: usize,
    ) -> i32;
    fn edgefirst_msgs_passage_array_builder_build(
        b: *mut edgefirst_msgs_passage_array_builder_t,
        out_bytes: *mut *mut u8,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_passage_array_builder_encode_into(
        b: *mut edgefirst_msgs_passage_array_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_passage_array_set_stamp(buf: *mut u8, len: usize, sec: i32, nsec: u32)
        -> i32;
}

// ── helpers ─────────────────────────────────────────────────────────

const STAMP: Time = Time {
    sec: 1234567890,
    nanosec: 123456789,
};
const FRAME_ID: &str = "test_frame";
const SOURCE: &str = "costmap";

type BuildFn<B> = unsafe extern "C" fn(*mut B, *mut *mut u8, *mut usize) -> i32;
type EncodeIntoFn<B> = unsafe extern "C" fn(*mut B, *mut u8, usize, *mut usize) -> i32;

fn fixture(name: &str) -> Vec<u8> {
    let path = format!(
        "{}/../../testdata/cdr/edgefirst_msgs/{name}.cdr",
        env!("CARGO_MANIFEST_DIR")
    );
    std::fs::read(&path).unwrap_or_else(|e| panic!("{path}: {e}"))
}

fn errno() -> i32 {
    errno::errno().0
}

fn clear_errno() {
    errno::set_errno(errno::Errno(0));
}

unsafe fn text<'a>(p: *const c_char) -> &'a str {
    assert!(!p.is_null());
    CStr::from_ptr(p).to_str().unwrap()
}

fn c(s: &str) -> CString {
    CString::new(s).unwrap()
}

fn point(x: f64, y: f64, z: f64) -> Point {
    Point { x, y, z }
}

fn bits3(p: Point) -> [u64; 3] {
    [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]
}

/// Encode with `build` and `encode_into`, check that both give the same
/// bytes and that a buffer one byte short gives ENOBUFS, and return the bytes.
unsafe fn finish<B>(b: *mut B, build: BuildFn<B>, encode_into: EncodeIntoFn<B>) -> Vec<u8> {
    let mut out: *mut u8 = ptr::null_mut();
    let mut len: usize = 0;
    assert_eq!(build(b, &mut out, &mut len), 0);
    let built = std::slice::from_raw_parts(out, len).to_vec();
    crate::edgefirst_schemas_bytes_free(out, len);

    let mut buf = vec![0u8; built.len()];
    let mut written: usize = 0;
    assert_eq!(encode_into(b, buf.as_mut_ptr(), buf.len(), &mut written), 0);
    assert_eq!(written, built.len());
    assert_eq!(buf, built);

    clear_errno();
    assert_eq!(
        encode_into(b, buf.as_mut_ptr(), buf.len() - 1, &mut written),
        -1
    );
    assert_eq!(errno(), libc::ENOBUFS);
    built
}

/// Check that `build` and `encode_into` both fail with `code`.
unsafe fn assert_finish_fails<B>(
    b: *mut B,
    build: BuildFn<B>,
    encode_into: EncodeIntoFn<B>,
    code: i32,
) {
    let mut out: *mut u8 = ptr::null_mut();
    let mut len: usize = 0;
    clear_errno();
    assert_eq!(build(b, &mut out, &mut len), -1);
    assert_eq!(errno(), code);
    assert!(out.is_null());

    let mut buf = [0u8; 1024];
    clear_errno();
    assert_eq!(encode_into(b, buf.as_mut_ptr(), buf.len(), &mut len), -1);
    assert_eq!(errno(), code);
}

/// Check the NULL-argument contract of a builder's `build` and `encode_into`.
unsafe fn assert_finish_null_args<B>(b: *mut B, build: BuildFn<B>, encode_into: EncodeIntoFn<B>) {
    let mut out: *mut u8 = ptr::null_mut();
    let mut len: usize = 0;
    let mut buf = [0u8; 16];

    clear_errno();
    assert_eq!(build(ptr::null_mut(), &mut out, &mut len), -1);
    assert_eq!(errno(), libc::EINVAL);
    clear_errno();
    assert_eq!(build(b, ptr::null_mut(), &mut len), -1);
    assert_eq!(errno(), libc::EINVAL);
    clear_errno();
    assert_eq!(build(b, &mut out, ptr::null_mut()), -1);
    assert_eq!(errno(), libc::EINVAL);

    clear_errno();
    assert_eq!(
        encode_into(ptr::null_mut(), buf.as_mut_ptr(), buf.len(), &mut len),
        -1
    );
    assert_eq!(errno(), libc::EINVAL);
    clear_errno();
    assert_eq!(encode_into(b, ptr::null_mut(), 16, &mut len), -1);
    assert_eq!(errno(), libc::EINVAL);
    clear_errno();
    assert_eq!(
        encode_into(b, buf.as_mut_ptr(), buf.len(), ptr::null_mut()),
        -1
    );
    assert_eq!(errno(), libc::EINVAL);
}

/// Check a `from_cdr` function against NULL data and a truncated buffer.
unsafe fn assert_from_cdr_errors<V>(
    from_cdr: unsafe extern "C" fn(*const u8, usize) -> *mut V,
    valid: &[u8],
) {
    clear_errno();
    assert!(from_cdr(ptr::null(), 0).is_null());
    assert_eq!(errno(), libc::EINVAL);
    clear_errno();
    assert!(from_cdr(valid.as_ptr(), valid.len() - 1).is_null());
    assert_eq!(errno(), libc::EBADMSG);
    clear_errno();
    assert!(from_cdr(valid.as_ptr(), 3).is_null());
    assert_eq!(errno(), libc::EBADMSG);
}

// ── expected values of the golden fixtures ──────────────────────────

fn door() -> PassageView<'static> {
    PassageView {
        id: 3,
        kind: passage::KIND_SWING,
        state: passage::STATE_PARTLY_OPEN,
        sources: passage::SOURCE_LIDAR | passage::SOURCE_CAMERA | passage::SOURCE_MAP,
        opens: passage::OPENS_BY_PERSON,
        label: "door",
        confidence: 0.875,
        start: point(4.0, 1.5, 0.0),
        end: point(4.0, 2.375, 0.0),
        clear_width: 0.375,
        swing: 1.5,
        angle: 0.5,
        unseen: 0.25,
        since_change: 12.5,
    }
}

fn barrier() -> PassageView<'static> {
    PassageView {
        id: 4,
        kind: passage::KIND_RISING,
        state: passage::STATE_OPENING,
        sources: passage::SOURCE_MARKER | passage::SOURCE_CONTROLLER,
        opens: passage::OPENS_ON_APPROACH,
        label: "barrier",
        confidence: 1.0,
        start: point(-2.0, 6.0, 0.125),
        end: point(1.0, 6.5, 0.25),
        clear_width: 1.25,
        swing: 0.0,
        angle: -0.75,
        unseen: 0.0625,
        since_change: 1.75,
    }
}

fn unknown_passage() -> PassageView<'static> {
    PassageView {
        id: 5,
        ..PassageView::default()
    }
}

// ── readers and descriptors shared by the tests ─────────────────────

unsafe fn assert_passage(h: *const edgefirst_msgs_passage_t, want: &PassageView<'_>) {
    assert!(!h.is_null());
    assert_eq!(edgefirst_msgs_passage_get_id(h), want.id);
    assert_eq!(edgefirst_msgs_passage_get_kind(h), want.kind);
    assert_eq!(edgefirst_msgs_passage_get_state(h), want.state);
    assert_eq!(edgefirst_msgs_passage_get_sources(h), want.sources);
    assert_eq!(edgefirst_msgs_passage_get_opens(h), want.opens);
    assert_eq!(text(edgefirst_msgs_passage_get_label(h)), want.label);
    let mut p = point(0.0, 0.0, 0.0);
    edgefirst_msgs_passage_get_start(h, &mut p.x, &mut p.y, &mut p.z);
    assert_eq!(bits3(p), bits3(want.start));
    edgefirst_msgs_passage_get_end(h, &mut p.x, &mut p.y, &mut p.z);
    assert_eq!(bits3(p), bits3(want.end));
    let got = [
        edgefirst_msgs_passage_get_confidence(h),
        edgefirst_msgs_passage_get_clear_width(h),
        edgefirst_msgs_passage_get_swing(h),
        edgefirst_msgs_passage_get_angle(h),
        edgefirst_msgs_passage_get_unseen(h),
        edgefirst_msgs_passage_get_since_change(h),
    ];
    let wanted = [
        want.confidence,
        want.clear_width,
        want.swing,
        want.angle,
        want.unseen,
        want.since_change,
    ];
    assert_eq!(got.map(f32::to_bits), wanted.map(f32::to_bits));
}

unsafe fn passage_elem_init() -> edgefirst_msgs_passage_elem_t {
    let mut e = MaybeUninit::<edgefirst_msgs_passage_elem_t>::uninit();
    edgefirst_msgs_passage_elem_init(e.as_mut_ptr());
    e.assume_init()
}

/// Descriptor carrying every field of `want`; `label` must be its label.
unsafe fn passage_elem(want: &PassageView<'_>, label: &CStr) -> edgefirst_msgs_passage_elem_t {
    let mut e = passage_elem_init();
    e.id = want.id;
    e.kind = want.kind;
    e.state = want.state;
    e.sources = want.sources;
    e.opens = want.opens;
    e.label = label.as_ptr();
    e.confidence = want.confidence;
    e.start_x = want.start.x;
    e.start_y = want.start.y;
    e.start_z = want.start.z;
    e.end_x = want.end.x;
    e.end_y = want.end.y;
    e.end_z = want.end.z;
    e.clear_width = want.clear_width;
    e.swing = want.swing;
    e.angle = want.angle;
    e.unseen = want.unseen;
    e.since_change = want.since_change;
    e
}

// ============================================================================
// Passage
// ============================================================================

#[test]
fn edgefirst_msgs_passage_view_decodes_golden_fixture() {
    let bytes = fixture("Passage");
    unsafe {
        let v = edgefirst_msgs_passage_from_cdr(bytes.as_ptr(), bytes.len());
        assert_passage(v, &door());
        edgefirst_msgs_passage_free(v);
    }
}

#[test]
fn edgefirst_msgs_passage_view_decodes_empty_fixture() {
    let bytes = fixture("Passage_empty");
    unsafe {
        let v = edgefirst_msgs_passage_from_cdr(bytes.as_ptr(), bytes.len());
        assert_passage(v, &PassageView::default());
        edgefirst_msgs_passage_free(v);
    }
}

#[test]
fn edgefirst_msgs_passage_builder_matches_golden_fixture() {
    let want = door();
    let label = c(want.label);
    unsafe {
        let b = edgefirst_msgs_passage_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_passage_builder_set_id(b, want.id);
        edgefirst_msgs_passage_builder_set_kind(b, want.kind);
        edgefirst_msgs_passage_builder_set_state(b, want.state);
        edgefirst_msgs_passage_builder_set_sources(b, want.sources);
        edgefirst_msgs_passage_builder_set_opens(b, want.opens);
        assert_eq!(
            edgefirst_msgs_passage_builder_set_label(b, label.as_ptr()),
            0
        );
        edgefirst_msgs_passage_builder_set_confidence(b, want.confidence);
        edgefirst_msgs_passage_builder_set_start(b, want.start.x, want.start.y, want.start.z);
        edgefirst_msgs_passage_builder_set_end(b, want.end.x, want.end.y, want.end.z);
        edgefirst_msgs_passage_builder_set_clear_width(b, want.clear_width);
        edgefirst_msgs_passage_builder_set_swing(b, want.swing);
        edgefirst_msgs_passage_builder_set_angle(b, want.angle);
        edgefirst_msgs_passage_builder_set_unseen(b, want.unseen);
        edgefirst_msgs_passage_builder_set_since_change(b, want.since_change);
        let built = finish(
            b,
            edgefirst_msgs_passage_builder_build,
            edgefirst_msgs_passage_builder_encode_into,
        );
        assert_eq!(built, fixture("Passage"));
        edgefirst_msgs_passage_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_passage_builder_defaults_match_empty_fixture() {
    unsafe {
        let b = edgefirst_msgs_passage_builder_new();
        let built = finish(
            b,
            edgefirst_msgs_passage_builder_build,
            edgefirst_msgs_passage_builder_encode_into,
        );
        assert_eq!(built, fixture("Passage_empty"));
        edgefirst_msgs_passage_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_passage_elem_init_gives_unknown_passage() {
    unsafe {
        let e = passage_elem_init();
        assert_eq!((e.id, e.kind, e.state, e.sources, e.opens), (0, 0, 0, 0, 0));
        assert_eq!(text(e.label), "");
        for v in [e.start_x, e.start_y, e.start_z, e.end_x, e.end_y, e.end_z] {
            assert!(v.is_nan());
        }
        for v in [
            e.confidence,
            e.clear_width,
            e.swing,
            e.angle,
            e.unseen,
            e.since_change,
        ] {
            assert!(v.is_nan());
        }
        edgefirst_msgs_passage_elem_init(ptr::null_mut());
    }
}

#[test]
fn edgefirst_msgs_passage_view_null_and_error_paths() {
    let bytes = fixture("Passage");
    unsafe {
        assert_from_cdr_errors(edgefirst_msgs_passage_from_cdr, &bytes);

        let null: *const edgefirst_msgs_passage_t = ptr::null();
        assert_eq!(edgefirst_msgs_passage_get_id(null), 0);
        assert_eq!(edgefirst_msgs_passage_get_kind(null), 0);
        assert_eq!(edgefirst_msgs_passage_get_state(null), 0);
        assert_eq!(edgefirst_msgs_passage_get_sources(null), 0);
        assert_eq!(edgefirst_msgs_passage_get_opens(null), 0);
        assert!(edgefirst_msgs_passage_get_label(null).is_null());
        assert_eq!(edgefirst_msgs_passage_get_confidence(null), 0.0);
        let mut p = point(5.0, 6.0, 7.0);
        edgefirst_msgs_passage_get_start(null, &mut p.x, &mut p.y, &mut p.z);
        edgefirst_msgs_passage_get_end(null, &mut p.x, &mut p.y, &mut p.z);
        assert_eq!(p, point(5.0, 6.0, 7.0));
        assert_eq!(edgefirst_msgs_passage_get_clear_width(null), 0.0);
        assert_eq!(edgefirst_msgs_passage_get_swing(null), 0.0);
        assert_eq!(edgefirst_msgs_passage_get_angle(null), 0.0);
        assert_eq!(edgefirst_msgs_passage_get_unseen(null), 0.0);
        assert_eq!(edgefirst_msgs_passage_get_since_change(null), 0.0);
        edgefirst_msgs_passage_free(ptr::null_mut());

        let v = edgefirst_msgs_passage_from_cdr(bytes.as_ptr(), bytes.len());
        let mut y = 0.0;
        edgefirst_msgs_passage_get_start(v, ptr::null_mut(), &mut y, ptr::null_mut());
        assert_eq!(y, 1.5);
        edgefirst_msgs_passage_get_end(v, ptr::null_mut(), &mut y, ptr::null_mut());
        assert_eq!(y, 2.375);
        edgefirst_msgs_passage_free(v);
    }
}

#[test]
fn edgefirst_msgs_passage_builder_null_and_error_paths() {
    unsafe {
        let null: *mut edgefirst_msgs_passage_builder_t = ptr::null_mut();
        let label = c("x");
        edgefirst_msgs_passage_builder_free(null);
        edgefirst_msgs_passage_builder_set_id(null, 1);
        edgefirst_msgs_passage_builder_set_kind(null, 1);
        edgefirst_msgs_passage_builder_set_state(null, 1);
        edgefirst_msgs_passage_builder_set_sources(null, 1);
        edgefirst_msgs_passage_builder_set_opens(null, 1);
        edgefirst_msgs_passage_builder_set_confidence(null, 1.0);
        edgefirst_msgs_passage_builder_set_start(null, 1.0, 2.0, 3.0);
        edgefirst_msgs_passage_builder_set_end(null, 1.0, 2.0, 3.0);
        edgefirst_msgs_passage_builder_set_clear_width(null, 1.0);
        edgefirst_msgs_passage_builder_set_swing(null, 1.0);
        edgefirst_msgs_passage_builder_set_angle(null, 1.0);
        edgefirst_msgs_passage_builder_set_unseen(null, 1.0);
        edgefirst_msgs_passage_builder_set_since_change(null, 1.0);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_passage_builder_set_label(null, label.as_ptr()),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);

        let b = edgefirst_msgs_passage_builder_new();
        clear_errno();
        assert_eq!(edgefirst_msgs_passage_builder_set_label(b, ptr::null()), -1);
        assert_eq!(errno(), libc::EINVAL);
        let bad_utf8 = [0xffu8, 0xfe, 0];
        clear_errno();
        assert_eq!(
            edgefirst_msgs_passage_builder_set_label(b, bad_utf8.as_ptr().cast()),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        assert_finish_null_args(
            b,
            edgefirst_msgs_passage_builder_build,
            edgefirst_msgs_passage_builder_encode_into,
        );
        edgefirst_msgs_passage_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_passage_in_place_setters() {
    let mut buf = fixture("Passage");
    let len = buf.len();
    let p = buf.as_mut_ptr();
    unsafe {
        assert_eq!(edgefirst_msgs_passage_set_id(p, len, 101), 0);
        assert_eq!(
            edgefirst_msgs_passage_set_kind(p, len, passage::KIND_REVOLVING),
            0
        );
        assert_eq!(
            edgefirst_msgs_passage_set_state(p, len, passage::STATE_CLOSING),
            0
        );
        assert_eq!(
            edgefirst_msgs_passage_set_sources(p, len, passage::SOURCE_RADIO),
            0
        );
        assert_eq!(
            edgefirst_msgs_passage_set_opens(p, len, passage::OPENS_NEVER),
            0
        );
        assert_eq!(edgefirst_msgs_passage_set_confidence(p, len, 0.25), 0);
        assert_eq!(edgefirst_msgs_passage_set_start(p, len, 7.0, 8.0, 9.0), 0);
        assert_eq!(edgefirst_msgs_passage_set_end(p, len, 10.0, 11.0, 12.0), 0);
        assert_eq!(edgefirst_msgs_passage_set_clear_width(p, len, 13.5), 0);
        assert_eq!(edgefirst_msgs_passage_set_swing(p, len, -14.5), 0);
        assert_eq!(edgefirst_msgs_passage_set_angle(p, len, 15.5), 0);
        assert_eq!(edgefirst_msgs_passage_set_unseen(p, len, 16.5), 0);
        assert_eq!(edgefirst_msgs_passage_set_since_change(p, len, 17.5), 0);
    }
    let got = edgefirst_msgs::Passage::from_cdr(&buf[..]).unwrap();
    assert_eq!(got.id(), 101);
    assert_eq!(got.kind(), passage::KIND_REVOLVING);
    assert_eq!(got.state(), passage::STATE_CLOSING);
    assert_eq!(got.sources(), passage::SOURCE_RADIO);
    assert_eq!(got.opens(), passage::OPENS_NEVER);
    assert_eq!(got.label(), "door");
    assert_eq!(got.confidence(), 0.25);
    assert_eq!(got.start(), point(7.0, 8.0, 9.0));
    assert_eq!(got.end(), point(10.0, 11.0, 12.0));
    assert_eq!(got.clear_width(), 13.5);
    assert_eq!(got.swing(), -14.5);
    assert_eq!(got.angle(), 15.5);
    assert_eq!(got.unseen(), 16.5);
    assert_eq!(got.since_change(), 17.5);
}

#[test]
fn edgefirst_msgs_passage_in_place_errors() {
    let rc = unsafe { edgefirst_msgs_passage_set_id(ptr::null_mut(), 0, 1) };
    assert_eq!(rc, -1);
    assert_eq!(errno(), libc::EINVAL);

    let mut buf = fixture("Passage");
    clear_errno();
    let rc = unsafe { edgefirst_msgs_passage_set_since_change(buf.as_mut_ptr(), 20, 1.0) };
    assert_eq!(rc, -1);
    assert_eq!(errno(), libc::EBADMSG);
}

// ============================================================================
// PassageArray
// ============================================================================

#[test]
fn edgefirst_msgs_passage_array_view_decodes_golden_fixture() {
    let bytes = fixture("PassageArray");
    unsafe {
        let v = edgefirst_msgs_passage_array_from_cdr(bytes.as_ptr(), bytes.len());
        assert!(!v.is_null());
        assert_eq!(edgefirst_msgs_passage_array_get_stamp_sec(v), STAMP.sec);
        assert_eq!(
            edgefirst_msgs_passage_array_get_stamp_nanosec(v),
            STAMP.nanosec
        );
        assert_eq!(text(edgefirst_msgs_passage_array_get_frame_id(v)), FRAME_ID);
        assert_eq!(text(edgefirst_msgs_passage_array_get_source(v)), SOURCE);
        let want = [door(), barrier(), unknown_passage()];
        assert_eq!(
            edgefirst_msgs_passage_array_get_passages_len(v) as usize,
            want.len()
        );
        for (i, w) in want.iter().enumerate() {
            assert_passage(edgefirst_msgs_passage_array_get_passage(v, i as u32), w);
        }
        clear_errno();
        assert!(edgefirst_msgs_passage_array_get_passage(v, 3).is_null());
        assert_eq!(errno(), libc::EINVAL);

        let mut cdr_len: usize = 0;
        let cdr = edgefirst_msgs_passage_array_as_cdr(v, &mut cdr_len);
        assert_eq!(cdr, bytes.as_ptr());
        assert_eq!(cdr_len, bytes.len());

        let child = edgefirst_msgs_passage_array_get_passage(v, 1);
        clear_errno();
        edgefirst_msgs_passage_free(child as *mut edgefirst_msgs_passage_t);
        assert_eq!(errno(), libc::EINVAL);
        assert_passage(edgefirst_msgs_passage_array_get_passage(v, 1), &want[1]);
        edgefirst_msgs_passage_array_free(v);
    }
}

#[test]
fn edgefirst_msgs_passage_array_view_decodes_empty_fixture() {
    let bytes = fixture("PassageArray_empty");
    unsafe {
        let v = edgefirst_msgs_passage_array_from_cdr(bytes.as_ptr(), bytes.len());
        assert!(!v.is_null());
        assert_eq!(edgefirst_msgs_passage_array_get_stamp_sec(v), 0);
        assert_eq!(edgefirst_msgs_passage_array_get_stamp_nanosec(v), 0);
        assert_eq!(text(edgefirst_msgs_passage_array_get_frame_id(v)), "");
        assert_eq!(text(edgefirst_msgs_passage_array_get_source(v)), "");
        assert_eq!(edgefirst_msgs_passage_array_get_passages_len(v), 0);
        clear_errno();
        assert!(edgefirst_msgs_passage_array_get_passage(v, 0).is_null());
        assert_eq!(errno(), libc::EINVAL);
        edgefirst_msgs_passage_array_free(v);
    }
}

#[test]
fn edgefirst_msgs_passage_array_view_null_and_error_paths() {
    let bytes = fixture("PassageArray");
    unsafe {
        assert_from_cdr_errors(edgefirst_msgs_passage_array_from_cdr, &bytes);

        let null: *const edgefirst_msgs_passage_array_t = ptr::null();
        assert_eq!(edgefirst_msgs_passage_array_get_stamp_sec(null), 0);
        assert_eq!(edgefirst_msgs_passage_array_get_stamp_nanosec(null), 0);
        assert!(edgefirst_msgs_passage_array_get_frame_id(null).is_null());
        assert!(edgefirst_msgs_passage_array_get_source(null).is_null());
        assert_eq!(edgefirst_msgs_passage_array_get_passages_len(null), 0);
        clear_errno();
        assert!(edgefirst_msgs_passage_array_get_passage(null, 0).is_null());
        assert_eq!(errno(), libc::EINVAL);
        let mut len: usize = 7;
        assert!(edgefirst_msgs_passage_array_as_cdr(null, &mut len).is_null());
        assert_eq!(len, 0);
        edgefirst_msgs_passage_array_free(ptr::null_mut());
    }
}

#[test]
fn edgefirst_msgs_passage_array_builder_matches_golden_fixture() {
    let want = [door(), barrier(), unknown_passage()];
    let labels: Vec<CString> = want.iter().map(|p| c(p.label)).collect();
    let frame = c(FRAME_ID);
    let source = c(SOURCE);
    unsafe {
        let elems: Vec<edgefirst_msgs_passage_elem_t> = want
            .iter()
            .zip(&labels)
            .map(|(p, label)| passage_elem(p, label))
            .collect();
        let b = edgefirst_msgs_passage_array_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_passage_array_builder_set_stamp(b, STAMP.sec, STAMP.nanosec);
        assert_eq!(
            edgefirst_msgs_passage_array_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        assert_eq!(
            edgefirst_msgs_passage_array_builder_set_source(b, source.as_ptr()),
            0
        );
        assert_eq!(
            edgefirst_msgs_passage_array_builder_set_passages(b, elems.as_ptr(), elems.len()),
            0
        );
        let built = finish(
            b,
            edgefirst_msgs_passage_array_builder_build,
            edgefirst_msgs_passage_array_builder_encode_into,
        );
        assert_eq!(built, fixture("PassageArray"));
        edgefirst_msgs_passage_array_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_passage_array_builder_defaults_match_empty_fixture() {
    unsafe {
        let b = edgefirst_msgs_passage_array_builder_new();
        let built = finish(
            b,
            edgefirst_msgs_passage_array_builder_build,
            edgefirst_msgs_passage_array_builder_encode_into,
        );
        assert_eq!(built, fixture("PassageArray_empty"));

        let elem = passage_elem_init();
        assert_eq!(
            edgefirst_msgs_passage_array_builder_set_passages(b, &elem, 1),
            0
        );
        assert_eq!(
            edgefirst_msgs_passage_array_builder_set_passages(b, ptr::null(), 0),
            0
        );
        let cleared = finish(
            b,
            edgefirst_msgs_passage_array_builder_build,
            edgefirst_msgs_passage_array_builder_encode_into,
        );
        assert_eq!(cleared, fixture("PassageArray_empty"));
        edgefirst_msgs_passage_array_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_passage_array_builder_null_and_error_paths() {
    unsafe {
        let null: *mut edgefirst_msgs_passage_array_builder_t = ptr::null_mut();
        let name = c("x");
        let good = passage_elem_init();
        edgefirst_msgs_passage_array_builder_free(null);
        edgefirst_msgs_passage_array_builder_set_stamp(null, 1, 2);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_passage_array_builder_set_frame_id(null, name.as_ptr()),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_passage_array_builder_set_source(null, name.as_ptr()),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_passage_array_builder_set_passages(null, &good, 1),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);

        let b = edgefirst_msgs_passage_array_builder_new();
        clear_errno();
        assert_eq!(
            edgefirst_msgs_passage_array_builder_set_frame_id(b, ptr::null()),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_passage_array_builder_set_source(b, ptr::null()),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_passage_array_builder_set_passages(b, ptr::null(), 1),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        assert_finish_null_args(
            b,
            edgefirst_msgs_passage_array_builder_build,
            edgefirst_msgs_passage_array_builder_encode_into,
        );

        let mut null_label = passage_elem_init();
        null_label.label = ptr::null();
        let bad_utf8 = [0xffu8, 0xfe, 0];
        let mut bad_label = passage_elem_init();
        bad_label.label = bad_utf8.as_ptr().cast();
        for bad in [null_label, bad_label] {
            let elems = [passage_elem_init(), bad];
            assert_eq!(
                edgefirst_msgs_passage_array_builder_set_passages(b, elems.as_ptr(), 2),
                0
            );
            assert_finish_fails(
                b,
                edgefirst_msgs_passage_array_builder_build,
                edgefirst_msgs_passage_array_builder_encode_into,
                libc::EINVAL,
            );
        }
        edgefirst_msgs_passage_array_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_passage_array_in_place_set_stamp() {
    let mut buf = fixture("PassageArray");
    let len = buf.len();
    unsafe {
        assert_eq!(
            edgefirst_msgs_passage_array_set_stamp(buf.as_mut_ptr(), len, 42, 43),
            0
        );
        let v = edgefirst_msgs_passage_array_from_cdr(buf.as_ptr(), len);
        assert_eq!(edgefirst_msgs_passage_array_get_stamp_sec(v), 42);
        assert_eq!(edgefirst_msgs_passage_array_get_stamp_nanosec(v), 43);
        assert_eq!(text(edgefirst_msgs_passage_array_get_source(v)), SOURCE);
        assert_passage(edgefirst_msgs_passage_array_get_passage(v, 1), &barrier());
        edgefirst_msgs_passage_array_free(v);

        clear_errno();
        assert_eq!(
            edgefirst_msgs_passage_array_set_stamp(ptr::null_mut(), 0, 1, 2),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_passage_array_set_stamp(buf.as_mut_ptr(), 3, 1, 2),
            -1
        );
        assert_eq!(errno(), libc::EBADMSG);
    }
}
