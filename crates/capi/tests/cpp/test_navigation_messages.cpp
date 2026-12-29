/**
 * @file test_navigation_messages.cpp
 * @brief C++ tests for edgefirst_msgs Reason, Target, ObstacleTrack,
 *        ObstacleTrackArray, Passage, PassageArray, SurfaceGrid and
 *        LidarInfo.
 *
 * SPDX-License-Identifier: Apache-2.0
 * Copyright (c) 2026 Au-Zone Technologies. All Rights Reserved.
 */

#define CATCH_CONFIG_MAIN
#include "catch.hpp"
#include <edgefirst/schemas.hpp>

#include <array>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <type_traits>
#include <vector>

namespace ef = edgefirst::schemas;
using ef::builtin_interfaces::Time;
using ef::edgefirst_msgs::LidarInfoBuilder;
using ef::edgefirst_msgs::LidarInfoView;
using ef::edgefirst_msgs::ObstacleTrackArrayBuilder;
using ef::edgefirst_msgs::ObstacleTrackArrayView;
using ef::edgefirst_msgs::ObstacleTrackBuilder;
using ef::edgefirst_msgs::ObstacleTrackView;
using ef::edgefirst_msgs::PassageArrayBuilder;
using ef::edgefirst_msgs::PassageArrayView;
using ef::edgefirst_msgs::PassageBuilder;
using ef::edgefirst_msgs::PassageView;
using ef::edgefirst_msgs::PlannerStatusView;
using ef::edgefirst_msgs::ReasonBuilder;
using ef::edgefirst_msgs::ReasonView;
using ef::edgefirst_msgs::SurfaceGridBuilder;
using ef::edgefirst_msgs::SurfaceGridView;
using ef::edgefirst_msgs::TargetBuilder;
using ef::edgefirst_msgs::TargetView;

struct ReleasedGuard {
    ef::Released r;
    ~ReleasedGuard() { edgefirst_schemas_bytes_free(r.data, r.size); }
};

static std::vector<std::uint8_t> load_fixture(const std::string& relpath) {
    std::FILE* f = std::fopen(relpath.c_str(), "rb");
    REQUIRE(f != nullptr);
    REQUIRE(std::fseek(f, 0, SEEK_END) == 0);
    long sz = std::ftell(f);
    REQUIRE(sz >= 0);
    REQUIRE(std::fseek(f, 0, SEEK_SET) == 0);
    std::vector<std::uint8_t> buf(static_cast<std::size_t>(sz));
    std::size_t got = std::fread(buf.data(), 1, buf.size(), f);
    std::fclose(f);
    REQUIRE(got == buf.size());
    return buf;
}

static bool same(double a, double b) {
    return (std::isnan(a) && std::isnan(b)) || a == b;
}

// Checks that `build()` and `encode_into()` both give the bytes of the fixture
// at `relpath`, and that a buffer one byte short gives ENOBUFS.
template <typename Builder>
static void check_builder_matches(Builder& b, const std::string& relpath) {
    auto golden = load_fixture(relpath);
    auto built = b.build();
    REQUIRE(built.has_value());
    ReleasedGuard guard{*built};
    const ef::Released* rel = &guard.r;
    REQUIRE(rel->size == golden.size());
    CHECK(std::memcmp(rel->data, golden.data(), golden.size()) == 0);

    std::vector<std::uint8_t> buf(golden.size());
    auto n = b.encode_into({buf.data(), buf.size()});
    REQUIRE(n.has_value());
    CHECK(*n == golden.size());
    CHECK(buf == golden);

    auto short_n = b.encode_into({buf.data(), buf.size() - 1});
    REQUIRE_FALSE(short_n.has_value());
    CHECK(short_n.error().code == ENOBUFS);
}

// ============================================================================
// Reason
// ============================================================================

TEST_CASE("ReasonView constants match the schema", "[reason]") {
    STATIC_REQUIRE(ReasonView::CODE_NONE == 0);
    STATIC_REQUIRE(ReasonView::CODE_GOAL_NOT_FINITE == 1);
    STATIC_REQUIRE(ReasonView::CODE_GOAL_OUTSIDE_GRID == 2);
    STATIC_REQUIRE(ReasonView::CODE_GOAL_OUTSIDE_VIEW == 3);
    STATIC_REQUIRE(ReasonView::CODE_GOAL_BLOCKED == 4);
    STATIC_REQUIRE(ReasonView::CODE_GOAL_FRAME_UNKNOWN == 5);
    STATIC_REQUIRE(ReasonView::CODE_GOAL_BEYOND_GRID == 6);
    STATIC_REQUIRE(ReasonView::CODE_AT_STANDOFF == 7);
    STATIC_REQUIRE(ReasonView::CODE_PATH_BLOCKED == 20);
    STATIC_REQUIRE(ReasonView::CODE_NO_OPENING == 21);
    STATIC_REQUIRE(ReasonView::CODE_START_BLOCKED == 22);
    STATIC_REQUIRE(ReasonView::CODE_VIEW_OBSTRUCTED == 23);
    STATIC_REQUIRE(ReasonView::CODE_UNSEEN_FLOOR == 24);
    STATIC_REQUIRE(ReasonView::CODE_NO_GRID == 25);
    STATIC_REQUIRE(ReasonView::CODE_GRID_REFUSED == 26);
    STATIC_REQUIRE(ReasonView::CODE_COLLISION_PREDICTED == 27);
    STATIC_REQUIRE(ReasonView::CODE_PASSAGE_CLOSED == 28);
    STATIC_REQUIRE(ReasonView::CODE_NEW_GOAL == 40);
    STATIC_REQUIRE(ReasonView::CODE_REROUTED == 41);
    STATIC_REQUIRE(ReasonView::CODE_SHORTER_FOUND == 42);
    STATIC_REQUIRE(ReasonView::CODE_OPENED == 43);
    STATIC_REQUIRE(ReasonView::CODE_CUT_BACK == 44);
    STATIC_REQUIRE(ReasonView::CODE_GOAL_CLEARED == 45);
    STATIC_REQUIRE(ReasonView::CODE_FRAME_CHANGED == 46);
    STATIC_REQUIRE(ReasonView::CODE_OFF_PATH == 47);
    STATIC_REQUIRE(ReasonView::CODE_EXTENDED == 48);
    STATIC_REQUIRE(ReasonView::CODE_TARGET_SET == 49);
    STATIC_REQUIRE(ReasonView::CODE_TARGET_MOVED == 50);
    STATIC_REQUIRE(ReasonView::CODE_PASSAGE_OPENED == 51);
    STATIC_REQUIRE(ReasonView::CODE_WILL_ENTER == 60);
    STATIC_REQUIRE(ReasonView::CODE_IN_CORRIDOR == 61);
    STATIC_REQUIRE(ReasonView::CODE_WILL_CLEAR == 62);
    STATIC_REQUIRE(ReasonView::CODE_HELD == 63);
    STATIC_REQUIRE(ReasonView::CODE_SURFACE_COST == 64);
    STATIC_REQUIRE(ReasonView::CODE_YIELD == 65);
    STATIC_REQUIRE(ReasonView::CODE_TARGET_HIDDEN == 66);
    STATIC_REQUIRE(ReasonView::CODE_TARGET_LOST == 67);
    STATIC_REQUIRE(ReasonView::CODE_TARGET_SILENT == 68);
    STATIC_REQUIRE(ReasonView::CODE_UNSEEN_AHEAD == 69);
    STATIC_REQUIRE(ReasonView::CODE_KEEPING_VIEW == 70);
    STATIC_REQUIRE(ReasonView::CODE_PASSAGE_AHEAD == 71);
    STATIC_REQUIRE(ReasonView::CODE_OBSTACLE_AHEAD == 80);
    STATIC_REQUIRE(ReasonView::CODE_TURN_BLOCKED == 81);
    STATIC_REQUIRE(ReasonView::CODE_DYNAMIC_MARGIN == 82);
    STATIC_REQUIRE(ReasonView::CODE_UNSEEN_DIRECTION == 83);
    STATIC_REQUIRE(ReasonView::CODE_DATA_STALE == 84);
    STATIC_REQUIRE(ReasonView::CODE_NO_POSE == 85);
    STATIC_REQUIRE(ReasonView::CODE_BAD_COMMAND == 86);
    STATIC_REQUIRE(ReasonView::CODE_OPERATOR_STOP == 87);
    STATIC_REQUIRE(ReasonView::CODE_WAITING == 88);
    STATIC_REQUIRE(ReasonView::CODE_NO_PROGRESS == 89);
    STATIC_REQUIRE(ReasonView::CODE_ARRIVED == 90);
    STATIC_REQUIRE(ReasonView::CODE_NOT_IN_AUTO == 91);
    STATIC_REQUIRE(ReasonView::CODE_SPEED_CAPPED == 92);
    STATIC_REQUIRE(ReasonView::CODE_YIELDING == 93);
    STATIC_REQUIRE(ReasonView::CODE_TURN_LIMITED == 94);
    STATIC_REQUIRE(ReasonView::CODE_HOLDING == 95);
    STATIC_REQUIRE(ReasonView::CODE_AT_PASSAGE == 96);
    STATIC_REQUIRE(ReasonView::CODE_MANUAL_OVERRIDE == 97);
    STATIC_REQUIRE(ReasonView::CODE_PREVIEW == 98);
    STATIC_REQUIRE(ReasonView::CODE_MAP_STARTED == 100);
    STATIC_REQUIRE(ReasonView::CODE_POSES_STARTED == 101);
    STATIC_REQUIRE(ReasonView::CODE_POSES_LOST == 102);
    STATIC_REQUIRE(ReasonView::CODE_POSES_RESTARTED == 103);
    STATIC_REQUIRE(ReasonView::SUBJECT_NONE == 0);
    STATIC_REQUIRE(ReasonView::SUBJECT_OBSTACLE == 1);
    STATIC_REQUIRE(ReasonView::SUBJECT_SURFACE == 2);
    STATIC_REQUIRE(ReasonView::SUBJECT_VOID == 3);
    STATIC_REQUIRE(ReasonView::SUBJECT_UNSEEN == 4);
    STATIC_REQUIRE(ReasonView::SUBJECT_HIDDEN == 5);
    STATIC_REQUIRE(ReasonView::SUBJECT_GRID_EDGE == 6);
    STATIC_REQUIRE(ReasonView::SUBJECT_SENSOR == 7);
    STATIC_REQUIRE(ReasonView::SUBJECT_TARGET == 8);
    STATIC_REQUIRE(ReasonView::SUBJECT_PASSAGE == 9);
    STATIC_REQUIRE(ReasonView::MOTION_UNKNOWN == 0);
    STATIC_REQUIRE(ReasonView::MOTION_STATIONARY == 1);
    STATIC_REQUIRE(ReasonView::MOTION_TOWARDS == 2);
    STATIC_REQUIRE(ReasonView::MOTION_AWAY == 3);
    STATIC_REQUIRE(ReasonView::MOTION_CROSSING == 4);
    STATIC_REQUIRE(ReasonView::MOTION_ALONG == 5);
    STATIC_REQUIRE(ReasonView::MOTION_AGAINST == 6);
    STATIC_REQUIRE(ReasonView::SIDE_UNKNOWN == 0);
    STATIC_REQUIRE(ReasonView::SIDE_LEFT == 1);
    STATIC_REQUIRE(ReasonView::SIDE_RIGHT == 2);
    STATIC_REQUIRE(ReasonView::SIDE_AHEAD == 3);
    STATIC_REQUIRE(std::is_same_v<decltype(ReasonView::CODE_PATH_BLOCKED), const std::uint16_t>);
    STATIC_REQUIRE(std::is_same_v<decltype(ReasonView::SIDE_LEFT), const std::uint8_t>);
    STATIC_REQUIRE(ef::BorrowedReasonView::CODE_HELD == ReasonView::CODE_HELD);
}

TEST_CASE("ReasonView decodes golden fixture", "[reason]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/Reason.cdr");
    auto view = ReasonView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    CHECK(view->code() == ReasonView::CODE_PATH_BLOCKED);
    CHECK(view->subject() == ReasonView::SUBJECT_OBSTACLE);
    CHECK(view->motion() == ReasonView::MOTION_CROSSING);
    CHECK(view->side() == ReasonView::SIDE_LEFT);
    CHECK(view->label() == "person");
    CHECK(view->subject_id() == 17u);
    const auto p = view->position();
    CHECK(p.x == 1.25);
    CHECK(p.y == -0.5);
    CHECK(p.z == 0.0);
    CHECK(view->distance() == 2.5f);
    CHECK(view->along() == 1.75f);
    CHECK(view->time_in() == 0.5f);
    CHECK(view->time_out() == 3.25f);
    CHECK(view->eta() == 2.0f);
    CHECK(view->value() == 0.125f);
    CHECK(view->limit() == 0.375f);
}

TEST_CASE("ReasonView decodes empty fixture", "[reason]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/Reason_empty.cdr");
    auto view = ReasonView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    CHECK(view->code() == ReasonView::CODE_NONE);
    CHECK(view->subject() == ReasonView::SUBJECT_NONE);
    CHECK(view->motion() == ReasonView::MOTION_UNKNOWN);
    CHECK(view->side() == ReasonView::SIDE_UNKNOWN);
    CHECK(view->label().empty());
    CHECK(view->subject_id() == 0u);
    const auto p = view->position();
    CHECK(std::isnan(p.x));
    CHECK(std::isnan(p.y));
    CHECK(std::isnan(p.z));
    CHECK(std::isnan(view->distance()));
    CHECK(std::isnan(view->along()));
    CHECK(std::isnan(view->time_in()));
    CHECK(std::isnan(view->time_out()));
    CHECK(std::isnan(view->eta()));
    CHECK(std::isnan(view->value()));
    CHECK(std::isnan(view->limit()));
}

TEST_CASE("ReasonView rejects malformed CDR", "[reason]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/Reason.cdr");
    auto view = ReasonView::from_cdr({bytes.data(), bytes.size() - 1});
    REQUIRE_FALSE(view.has_value());
    CHECK(view.error().code == EBADMSG);
}

TEST_CASE("ReasonBuilder reproduces golden bytes", "[reason][builder]") {
    auto b = ReasonBuilder::create();
    REQUIRE(b.has_value());
    REQUIRE(b->label("person").has_value());
    b->code(ReasonView::CODE_PATH_BLOCKED)
      .subject(ReasonView::SUBJECT_OBSTACLE)
      .motion(ReasonView::MOTION_CROSSING)
      .side(ReasonView::SIDE_LEFT)
      .subject_id(17)
      .position(ef::geometry_msgs::Point{1.25, -0.5, 0.0})
      .distance(2.5f)
      .along(1.75f)
      .time_in(0.5f)
      .time_out(3.25f)
      .eta(2.0f)
      .value(0.125f)
      .limit(0.375f);
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/Reason.cdr");
}

TEST_CASE("ReasonBuilder defaults", "[reason][builder]") {
    auto b = ReasonBuilder::create();
    REQUIRE(b.has_value());
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/Reason_empty.cdr");
}

TEST_CASE("ReasonBuilder label rejects null", "[reason][builder]") {
    auto b = ReasonBuilder::create();
    REQUIRE(b.has_value());
    auto r = b->label(nullptr);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().code == EINVAL);
}

TEST_CASE("ReasonView is move-only", "[reason]") {
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<ReasonView>);
    STATIC_REQUIRE(std::is_move_constructible_v<ReasonView>);
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<ReasonBuilder>);
    STATIC_REQUIRE(std::is_move_constructible_v<ReasonBuilder>);
    STATIC_REQUIRE(std::is_copy_constructible_v<ef::BorrowedReasonView>);
}

TEST_CASE("BorrowedReasonView reads the reasons of a PlannerStatus", "[reason]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus.cdr");
    auto status = PlannerStatusView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(status.has_value());
    const ef::BorrowedReasonView cause = status->cause();
    CHECK(cause.code() == ReasonView::CODE_PATH_BLOCKED);
    CHECK(cause.label() == "person");
    CHECK(cause.position().y == -0.5);
    std::vector<std::string> labels;
    for (ef::BorrowedReasonView advisory : status->advisories()) {
        labels.emplace_back(advisory.label());
    }
    CHECK(labels == std::vector<std::string>{"forklift", "", "grass"});
}

// ============================================================================
// Target
// ============================================================================

static const std::array<float, 4> kTargetCovariance{0.25f, 0.0625f, -0.0625f, 0.5f};

// Checks that `t` is the target of Target.cdr and of PlannerStatus.cdr.
template <typename Target>
static void check_followed(const Target& t) {
    CHECK(t.stamp().sec == 1234567880);
    CHECK(t.stamp().nanosec == 500000000u);
    CHECK(t.frame_id() == "test_frame");
    CHECK(t.id() == 7u);
    CHECK(t.state() == TargetView::STATE_PREDICTED);
    CHECK(t.sources() == (TargetView::SOURCE_CAMERA | TargetView::SOURCE_MARKER));
    CHECK(t.label() == "person");
    CHECK(t.confidence() == 0.875f);
    CHECK(t.track_id() == 17u);
    const auto p = t.position();
    CHECK(p.x == 3.5);
    CHECK(p.y == -0.75);
    CHECK(p.z == 0.0);
    const auto v = t.velocity();
    CHECK(v.x == 0.5);
    CHECK(v.y == 0.125);
    CHECK(v.z == 0.0);
    CHECK(t.position_covariance() == kTargetCovariance);
    CHECK(t.radius() == 0.375f);
    CHECK(t.standoff() == 1.5f);
    CHECK(t.unseen() == 0.75f);
}

// Checks that `t` is no target.
template <typename Target>
static void check_no_target(const Target& t) {
    CHECK(t.stamp().sec == 0);
    CHECK(t.stamp().nanosec == 0u);
    CHECK(t.frame_id().empty());
    CHECK(t.id() == 0u);
    CHECK(t.state() == TargetView::STATE_NONE);
    CHECK(t.sources() == 0);
    CHECK(t.label().empty());
    CHECK(std::isnan(t.confidence()));
    CHECK(t.track_id() == 0u);
    const auto p = t.position();
    CHECK(std::isnan(p.x));
    CHECK(std::isnan(p.y));
    CHECK(std::isnan(p.z));
    const auto v = t.velocity();
    CHECK(std::isnan(v.x));
    CHECK(std::isnan(v.y));
    CHECK(std::isnan(v.z));
    for (float c : t.position_covariance()) {
        CHECK(std::isnan(c));
    }
    CHECK(std::isnan(t.radius()));
    CHECK(std::isnan(t.standoff()));
    CHECK(std::isnan(t.unseen()));
}

TEST_CASE("TargetView constants match the schema", "[target]") {
    STATIC_REQUIRE(TargetView::STATE_NONE == 0);
    STATIC_REQUIRE(TargetView::STATE_OBSERVED == 1);
    STATIC_REQUIRE(TargetView::STATE_PREDICTED == 2);
    STATIC_REQUIRE(TargetView::STATE_LOST == 3);
    STATIC_REQUIRE(TargetView::SOURCE_LIDAR == 1);
    STATIC_REQUIRE(TargetView::SOURCE_CAMERA == 2);
    STATIC_REQUIRE(TargetView::SOURCE_RADAR == 4);
    STATIC_REQUIRE(TargetView::SOURCE_MARKER == 8);
    STATIC_REQUIRE(TargetView::SOURCE_RADIO == 16);
    STATIC_REQUIRE(TargetView::SOURCE_OPERATOR == 32);
    STATIC_REQUIRE(std::is_same_v<decltype(TargetView::STATE_LOST), const std::uint8_t>);
    STATIC_REQUIRE(std::is_same_v<decltype(TargetView::SOURCE_OPERATOR), const std::uint8_t>);
    STATIC_REQUIRE(ef::BorrowedTargetView::STATE_PREDICTED == TargetView::STATE_PREDICTED);
}

TEST_CASE("TargetView decodes golden fixture", "[target]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/Target.cdr");
    auto view = TargetView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    check_followed(*view);
    auto cdr = view->as_cdr();
    CHECK(cdr.data() == bytes.data());
    CHECK(cdr.size() == bytes.size());
}

TEST_CASE("TargetView decodes empty fixture", "[target]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/Target_empty.cdr");
    auto view = TargetView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    check_no_target(*view);
}

TEST_CASE("TargetView rejects malformed CDR", "[target]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/Target.cdr");
    auto view = TargetView::from_cdr({bytes.data(), bytes.size() - 1});
    REQUIRE_FALSE(view.has_value());
    CHECK(view.error().code == EBADMSG);
}

TEST_CASE("TargetBuilder reproduces golden bytes", "[target][builder]") {
    auto b = TargetBuilder::create();
    REQUIRE(b.has_value());
    REQUIRE(b->frame_id("test_frame").has_value());
    REQUIRE(b->label("person").has_value());
    REQUIRE(b->position_covariance(kTargetCovariance).has_value());
    b->stamp(Time{1234567880, 500000000})
      .id(7)
      .state(TargetView::STATE_PREDICTED)
      .sources(TargetView::SOURCE_CAMERA | TargetView::SOURCE_MARKER)
      .confidence(0.875f)
      .track_id(17)
      .position(ef::geometry_msgs::Point{3.5, -0.75, 0.0})
      .velocity(ef::geometry_msgs::Vector3{0.5, 0.125, 0.0})
      .radius(0.375f)
      .standoff(1.5f)
      .unseen(0.75f);
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/Target.cdr");
}

TEST_CASE("TargetBuilder defaults", "[target][builder]") {
    auto b = TargetBuilder::create();
    REQUIRE(b.has_value());
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/Target_empty.cdr");
}

TEST_CASE("TargetBuilder frame_id and label reject null", "[target][builder]") {
    auto b = TargetBuilder::create();
    REQUIRE(b.has_value());
    auto frame = b->frame_id(nullptr);
    REQUIRE_FALSE(frame.has_value());
    CHECK(frame.error().code == EINVAL);
    auto label = b->label(nullptr);
    REQUIRE_FALSE(label.has_value());
    CHECK(label.error().code == EINVAL);
}

TEST_CASE("TargetView is move-only", "[target]") {
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<TargetView>);
    STATIC_REQUIRE(std::is_move_constructible_v<TargetView>);
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<TargetBuilder>);
    STATIC_REQUIRE(std::is_move_constructible_v<TargetBuilder>);
    STATIC_REQUIRE(std::is_copy_constructible_v<ef::BorrowedTargetView>);
}

TEST_CASE("BorrowedTargetView reads the target of a PlannerStatus", "[target]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus.cdr");
    auto status = PlannerStatusView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(status.has_value());
    const ef::BorrowedTargetView held = status->target();
    check_followed(held);

    auto empty = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus_empty.cdr");
    auto idle = PlannerStatusView::from_cdr({empty.data(), empty.size()});
    REQUIRE(idle.has_value());
    check_no_target(idle->target());
}

// ============================================================================
// ObstacleTrack
// ============================================================================

static const std::array<double, 9> kPersonPrediction{2.75, -1.125, 0.0, 3.0, -1.0, 0.0, 3.25, -0.875, 0.0};
static const std::array<float, 3> kPersonSigma{0.125f, 0.25f, 0.5f};
static const std::array<double, 3> kForkliftPrediction{4.0, -2.0, 0.0};
static const std::array<float, 1> kForkliftSigma{0.75f};

static edgefirst_msgs_obstacle_track_elem_t unset_track() {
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
static edgefirst_msgs_obstacle_track_elem_t person() {
    auto e = unset_track();
    e.id = 17;
    e.camera_track_id = 42;
    e.state = ObstacleTrackView::STATE_CONFIRMED;
    e.sources = ObstacleTrackView::SOURCE_LIDAR | ObstacleTrackView::SOURCE_CAMERA;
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
    e.prediction = kPersonPrediction.data();
    e.prediction_count = kPersonPrediction.size() / 3;
    e.prediction_sigma = kPersonSigma.data();
    e.prediction_sigma_count = kPersonSigma.size();
    return e;
}

// Second track of ObstacleTrackArray.cdr.
static edgefirst_msgs_obstacle_track_elem_t forklift() {
    auto e = unset_track();
    e.id = 23;
    e.state = ObstacleTrackView::STATE_COASTING;
    e.sources = ObstacleTrackView::SOURCE_LIDAR;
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
    e.prediction = kForkliftPrediction.data();
    e.prediction_count = kForkliftPrediction.size() / 3;
    e.prediction_sigma = kForkliftSigma.data();
    e.prediction_sigma_count = kForkliftSigma.size();
    return e;
}

// Third track of ObstacleTrackArray.cdr.
static edgefirst_msgs_obstacle_track_elem_t unlabelled() {
    auto e = unset_track();
    e.id = 24;
    e.state = ObstacleTrackView::STATE_TENTATIVE;
    e.sources = ObstacleTrackView::SOURCE_RADAR;
    e.position_x = -1.0;
    e.position_y = 0.5;
    e.position_z = 0.0;
    e.radius = 0.125f;
    e.points = 3;
    e.age = 0.25f;
    e.unseen = 0.0f;
    return e;
}

template <typename Track>
static void check_track(const Track& t, const edgefirst_msgs_obstacle_track_elem_t& want) {
    CHECK(t.id() == want.id);
    CHECK(t.camera_track_id() == want.camera_track_id);
    CHECK(t.state() == want.state);
    CHECK(t.sources() == want.sources);
    CHECK(t.dynamic() == want.dynamic);
    CHECK(t.label() == want.label);
    CHECK(same(t.confidence(), want.confidence));
    const auto p = t.position();
    CHECK(same(p.x, want.position_x));
    CHECK(same(p.y, want.position_y));
    CHECK(same(p.z, want.position_z));
    const auto v = t.velocity();
    CHECK(same(v.x, want.velocity_x));
    CHECK(same(v.y, want.velocity_y));
    CHECK(same(v.z, want.velocity_z));
    const auto pc = t.position_covariance();
    const auto vc = t.velocity_covariance();
    for (std::size_t i = 0; i < 4; ++i) {
        CHECK(same(pc[i], want.position_covariance[i]));
        CHECK(same(vc[i], want.velocity_covariance[i]));
    }
    CHECK(same(t.radius(), want.radius));
    CHECK(same(t.expected_radius(), want.expected_radius));
    CHECK(same(t.length(), want.length));
    CHECK(same(t.width(), want.width));
    CHECK(same(t.heading(), want.heading));
    CHECK(same(t.height(), want.height));
    CHECK(t.points() == want.points);
    CHECK(same(t.age(), want.age));
    CHECK(same(t.unseen(), want.unseen));
    CHECK(same(t.prediction_step(), want.prediction_step));

    REQUIRE(t.prediction_len() == want.prediction_count);
    for (std::uint32_t i = 0; i < t.prediction_len(); ++i) {
        auto point = t.prediction(i);
        REQUIRE(point.has_value());
        CHECK(point->x == want.prediction[3 * i]);
        CHECK(point->y == want.prediction[3 * i + 1]);
        CHECK(point->z == want.prediction[3 * i + 2]);
    }
    auto past_end = t.prediction(t.prediction_len());
    REQUIRE_FALSE(past_end.has_value());
    CHECK(past_end.error().code == EINVAL);

    const auto sigma = t.prediction_sigma();
    REQUIRE(sigma.size() == want.prediction_sigma_count);
    for (std::size_t i = 0; i < sigma.size(); ++i) {
        CHECK(sigma[i] == want.prediction_sigma[i]);
    }
}

TEST_CASE("ObstacleTrackView constants match the schema", "[obstacle_track]") {
    STATIC_REQUIRE(ObstacleTrackView::STATE_UNKNOWN == 0);
    STATIC_REQUIRE(ObstacleTrackView::STATE_TENTATIVE == 1);
    STATIC_REQUIRE(ObstacleTrackView::STATE_CONFIRMED == 2);
    STATIC_REQUIRE(ObstacleTrackView::STATE_COASTING == 3);
    STATIC_REQUIRE(ObstacleTrackView::SOURCE_LIDAR == 1);
    STATIC_REQUIRE(ObstacleTrackView::SOURCE_CAMERA == 2);
    STATIC_REQUIRE(ObstacleTrackView::SOURCE_RADAR == 4);
    STATIC_REQUIRE(std::is_same_v<decltype(ObstacleTrackView::SOURCE_RADAR), const std::uint8_t>);
    STATIC_REQUIRE(ef::BorrowedObstacleTrackView::STATE_COASTING == ObstacleTrackView::STATE_COASTING);
}

TEST_CASE("ObstacleTrackView decodes golden fixture", "[obstacle_track]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrack.cdr");
    auto view = ObstacleTrackView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    check_track(*view, person());
}

TEST_CASE("ObstacleTrackView decodes empty fixture", "[obstacle_track]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrack_empty.cdr");
    auto view = ObstacleTrackView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    check_track(*view, unset_track());
    CHECK(std::isnan(view->length()));
    CHECK(std::isnan(view->width()));
    CHECK(std::isnan(view->heading()));
    CHECK(view->label().empty());
    CHECK(view->prediction_sigma().empty());
}

TEST_CASE("ObstacleTrackView rejects malformed CDR", "[obstacle_track]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrack.cdr");
    auto view = ObstacleTrackView::from_cdr({bytes.data(), bytes.size() - 1});
    REQUIRE_FALSE(view.has_value());
    CHECK(view.error().code == EBADMSG);
}

TEST_CASE("ObstacleTrackBuilder reproduces golden bytes", "[obstacle_track][builder]") {
    auto b = ObstacleTrackBuilder::create();
    REQUIRE(b.has_value());
    REQUIRE(b->label("person").has_value());
    REQUIRE(b->position_covariance({0.5f, 0.125f, 0.125f, 0.25f}).has_value());
    REQUIRE(b->velocity_covariance({1.0f, -0.0625f, -0.0625f, 2.0f}).has_value());
    REQUIRE(b->prediction({kPersonPrediction.data(), kPersonPrediction.size()}).has_value());
    REQUIRE(b->prediction_sigma({kPersonSigma.data(), kPersonSigma.size()}).has_value());
    b->id(17)
      .camera_track_id(42)
      .state(ObstacleTrackView::STATE_CONFIRMED)
      .sources(ObstacleTrackView::SOURCE_LIDAR | ObstacleTrackView::SOURCE_CAMERA)
      .dynamic(true)
      .confidence(0.875f)
      .position(ef::geometry_msgs::Point{2.5, -1.25, 0.0})
      .velocity(ef::geometry_msgs::Vector3{0.5, 0.25, 0.0})
      .radius(0.375f)
      .expected_radius(0.25f)
      .length(0.625f)
      .width(0.3125f)
      .heading(-2.5f)
      .height(1.75f)
      .points(57)
      .age(12.5f)
      .unseen(0.0f)
      .prediction_step(0.5f);
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/ObstacleTrack.cdr");
}

TEST_CASE("ObstacleTrackBuilder defaults", "[obstacle_track][builder]") {
    auto b = ObstacleTrackBuilder::create();
    REQUIRE(b.has_value());
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/ObstacleTrack_empty.cdr");
}

TEST_CASE("ObstacleTrackBuilder rejects a null label", "[obstacle_track][builder]") {
    auto b = ObstacleTrackBuilder::create();
    REQUIRE(b.has_value());
    auto label = b->label(nullptr);
    REQUIRE_FALSE(label.has_value());
    CHECK(label.error().code == EINVAL);
}

TEST_CASE("ObstacleTrackBuilder prediction takes whole xyz triples", "[obstacle_track][builder]") {
    const std::array<double, 4> xyz{1.0, 2.0, 3.0, 4.0};
    const std::array<float, 1> sigma{0.5f};
    auto b = ObstacleTrackBuilder::create();
    REQUIRE(b.has_value());
    REQUIRE(b->prediction({xyz.data(), xyz.size()}).has_value());
    REQUIRE(b->prediction_sigma({sigma.data(), sigma.size()}).has_value());
    {
        auto built = b->build();
        REQUIRE(built.has_value());
        ReleasedGuard guard{*built};
        auto view = ObstacleTrackView::from_cdr({guard.r.data, guard.r.size});
        REQUIRE(view.has_value());
        REQUIRE(view->prediction_len() == 1u);
        auto point = view->prediction(0);
        REQUIRE(point.has_value());
        CHECK(point->x == 1.0);
        CHECK(point->y == 2.0);
        CHECK(point->z == 3.0);
        REQUIRE(view->prediction_sigma().size() == 1u);
        CHECK(view->prediction_sigma()[0] == 0.5f);
    }
    REQUIRE(b->prediction({}).has_value());
    REQUIRE(b->prediction_sigma({}).has_value());
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/ObstacleTrack_empty.cdr");
}

TEST_CASE("ObstacleTrackView is move-only", "[obstacle_track]") {
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<ObstacleTrackView>);
    STATIC_REQUIRE(std::is_move_constructible_v<ObstacleTrackView>);
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<ObstacleTrackBuilder>);
    STATIC_REQUIRE(std::is_move_constructible_v<ObstacleTrackBuilder>);
    STATIC_REQUIRE(std::is_copy_constructible_v<ef::BorrowedObstacleTrackView>);
}

// ============================================================================
// ObstacleTrackArray
// ============================================================================

TEST_CASE("ObstacleTrackArrayView decodes golden fixture", "[obstacle_track_array]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrackArray.cdr");
    auto view = ObstacleTrackArrayView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    CHECK(view->stamp().sec == 1234567890);
    CHECK(view->stamp().nanosec == 123456789u);
    CHECK(view->frame_id() == "test_frame");
    const std::vector<edgefirst_msgs_obstacle_track_elem_t> want{person(), forklift(), unlabelled()};
    REQUIRE(view->tracks_len() == want.size());
    CHECK(view->tracks().size() == want.size());
    std::size_t i = 0;
    for (ef::BorrowedObstacleTrackView track : view->tracks()) {
        check_track(track, want[i]);
        ++i;
    }
    CHECK(i == want.size());
    auto cdr = view->as_cdr();
    CHECK(cdr.data() == bytes.data());
    CHECK(cdr.size() == bytes.size());
}

TEST_CASE("ObstacleTrackArrayView decodes empty fixture", "[obstacle_track_array]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrackArray_empty.cdr");
    auto view = ObstacleTrackArrayView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    CHECK(view->stamp().sec == 0);
    CHECK(view->frame_id().empty());
    CHECK(view->tracks_len() == 0u);
    CHECK(view->tracks().empty());
    CHECK(view->tracks().begin() == view->tracks().end());
}

TEST_CASE("ObstacleTrackArrayView rejects malformed CDR", "[obstacle_track_array]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/ObstacleTrackArray.cdr");
    auto view = ObstacleTrackArrayView::from_cdr({bytes.data(), bytes.size() - 1});
    REQUIRE_FALSE(view.has_value());
    CHECK(view.error().code == EBADMSG);
}

TEST_CASE("ObstacleTrackArrayBuilder reproduces golden bytes", "[obstacle_track_array][builder]") {
    const std::vector<edgefirst_msgs_obstacle_track_elem_t> tracks{person(), forklift(), unlabelled()};
    auto b = ObstacleTrackArrayBuilder::create();
    REQUIRE(b.has_value());
    b->stamp(Time{1234567890, 123456789});
    REQUIRE(b->frame_id("test_frame").has_value());
    REQUIRE(b->tracks({tracks.data(), tracks.size()}).has_value());
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/ObstacleTrackArray.cdr");
}

TEST_CASE("ObstacleTrackArrayBuilder defaults", "[obstacle_track_array][builder]") {
    auto b = ObstacleTrackArrayBuilder::create();
    REQUIRE(b.has_value());
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/ObstacleTrackArray_empty.cdr");
}

TEST_CASE("ObstacleTrackArrayBuilder rejects a null label", "[obstacle_track_array][builder]") {
    std::vector<edgefirst_msgs_obstacle_track_elem_t> tracks{unset_track(), unset_track()};
    tracks[1].label = nullptr;
    auto b = ObstacleTrackArrayBuilder::create();
    REQUIRE(b.has_value());
    auto frame = b->frame_id(nullptr);
    REQUIRE_FALSE(frame.has_value());
    CHECK(frame.error().code == EINVAL);
    REQUIRE(b->tracks({tracks.data(), tracks.size()}).has_value());
    auto built = b->build();
    REQUIRE_FALSE(built.has_value());
    CHECK(built.error().code == EINVAL);
    REQUIRE(b->tracks({}).has_value());
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/ObstacleTrackArray_empty.cdr");
}

TEST_CASE("ObstacleTrackArrayView is move-only", "[obstacle_track_array]") {
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<ObstacleTrackArrayView>);
    STATIC_REQUIRE(std::is_move_constructible_v<ObstacleTrackArrayView>);
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<ObstacleTrackArrayBuilder>);
    STATIC_REQUIRE(std::is_move_constructible_v<ObstacleTrackArrayBuilder>);
}

// ============================================================================
// Passage
// ============================================================================

static edgefirst_msgs_passage_elem_t unset_passage() {
    edgefirst_msgs_passage_elem_t e;
    edgefirst_msgs_passage_elem_init(&e);
    return e;
}

// Passage of Passage.cdr and the first passage of PassageArray.cdr.
static edgefirst_msgs_passage_elem_t door() {
    auto e = unset_passage();
    e.id = 3;
    e.kind = PassageView::KIND_SWING;
    e.state = PassageView::STATE_PARTLY_OPEN;
    e.sources = PassageView::SOURCE_LIDAR | PassageView::SOURCE_CAMERA | PassageView::SOURCE_MAP;
    e.opens = PassageView::OPENS_BY_PERSON;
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
static edgefirst_msgs_passage_elem_t barrier() {
    auto e = unset_passage();
    e.id = 4;
    e.kind = PassageView::KIND_RISING;
    e.state = PassageView::STATE_OPENING;
    e.sources = PassageView::SOURCE_MARKER | PassageView::SOURCE_CONTROLLER;
    e.opens = PassageView::OPENS_ON_APPROACH;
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
static edgefirst_msgs_passage_elem_t unknown_passage() {
    auto e = unset_passage();
    e.id = 5;
    return e;
}

template <typename Passage>
static void check_passage(const Passage& p, const edgefirst_msgs_passage_elem_t& want) {
    CHECK(p.id() == want.id);
    CHECK(p.kind() == want.kind);
    CHECK(p.state() == want.state);
    CHECK(p.sources() == want.sources);
    CHECK(p.opens() == want.opens);
    CHECK(p.label() == want.label);
    CHECK(same(p.confidence(), want.confidence));
    const auto start = p.start();
    CHECK(same(start.x, want.start_x));
    CHECK(same(start.y, want.start_y));
    CHECK(same(start.z, want.start_z));
    const auto end = p.end();
    CHECK(same(end.x, want.end_x));
    CHECK(same(end.y, want.end_y));
    CHECK(same(end.z, want.end_z));
    CHECK(same(p.clear_width(), want.clear_width));
    CHECK(same(p.swing(), want.swing));
    CHECK(same(p.angle(), want.angle));
    CHECK(same(p.unseen(), want.unseen));
    CHECK(same(p.since_change(), want.since_change));
}

TEST_CASE("PassageView constants match the schema", "[passage]") {
    STATIC_REQUIRE(PassageView::KIND_UNKNOWN == 0);
    STATIC_REQUIRE(PassageView::KIND_OPENING == 1);
    STATIC_REQUIRE(PassageView::KIND_SWING == 2);
    STATIC_REQUIRE(PassageView::KIND_DOUBLE_SWING == 3);
    STATIC_REQUIRE(PassageView::KIND_SLIDING == 4);
    STATIC_REQUIRE(PassageView::KIND_DOUBLE_SLIDING == 5);
    STATIC_REQUIRE(PassageView::KIND_RISING == 6);
    STATIC_REQUIRE(PassageView::KIND_REVOLVING == 7);
    STATIC_REQUIRE(PassageView::STATE_UNKNOWN == 0);
    STATIC_REQUIRE(PassageView::STATE_CLOSED == 1);
    STATIC_REQUIRE(PassageView::STATE_OPENING == 2);
    STATIC_REQUIRE(PassageView::STATE_OPEN == 3);
    STATIC_REQUIRE(PassageView::STATE_CLOSING == 4);
    STATIC_REQUIRE(PassageView::STATE_PARTLY_OPEN == 5);
    STATIC_REQUIRE(PassageView::SOURCE_LIDAR == 1);
    STATIC_REQUIRE(PassageView::SOURCE_CAMERA == 2);
    STATIC_REQUIRE(PassageView::SOURCE_RADAR == 4);
    STATIC_REQUIRE(PassageView::SOURCE_MARKER == 8);
    STATIC_REQUIRE(PassageView::SOURCE_RADIO == 16);
    STATIC_REQUIRE(PassageView::SOURCE_OPERATOR == 32);
    STATIC_REQUIRE(PassageView::SOURCE_MAP == 64);
    STATIC_REQUIRE(PassageView::SOURCE_CONTROLLER == 128);
    STATIC_REQUIRE(PassageView::OPENS_UNKNOWN == 0);
    STATIC_REQUIRE(PassageView::OPENS_ON_APPROACH == 1);
    STATIC_REQUIRE(PassageView::OPENS_ON_REQUEST == 2);
    STATIC_REQUIRE(PassageView::OPENS_BY_PUSH == 3);
    STATIC_REQUIRE(PassageView::OPENS_BY_PERSON == 4);
    STATIC_REQUIRE(PassageView::OPENS_NEVER == 5);
    STATIC_REQUIRE(std::is_same_v<decltype(PassageView::SOURCE_CONTROLLER), const std::uint8_t>);
    STATIC_REQUIRE(ef::BorrowedPassageView::STATE_PARTLY_OPEN == PassageView::STATE_PARTLY_OPEN);
}

TEST_CASE("PassageView decodes golden fixture", "[passage]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/Passage.cdr");
    auto view = PassageView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    check_passage(*view, door());
}

TEST_CASE("PassageView decodes empty fixture", "[passage]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/Passage_empty.cdr");
    auto view = PassageView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    check_passage(*view, unset_passage());
    CHECK(view->label().empty());
    CHECK(std::isnan(view->start().x));
    CHECK(std::isnan(view->end().z));
    CHECK(std::isnan(view->since_change()));
}

TEST_CASE("PassageView rejects malformed CDR", "[passage]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/Passage.cdr");
    auto view = PassageView::from_cdr({bytes.data(), bytes.size() - 1});
    REQUIRE_FALSE(view.has_value());
    CHECK(view.error().code == EBADMSG);
}

TEST_CASE("PassageBuilder reproduces golden bytes", "[passage][builder]") {
    auto b = PassageBuilder::create();
    REQUIRE(b.has_value());
    REQUIRE(b->label("door").has_value());
    b->id(3)
      .kind(PassageView::KIND_SWING)
      .state(PassageView::STATE_PARTLY_OPEN)
      .sources(PassageView::SOURCE_LIDAR | PassageView::SOURCE_CAMERA | PassageView::SOURCE_MAP)
      .opens(PassageView::OPENS_BY_PERSON)
      .confidence(0.875f)
      .start(ef::geometry_msgs::Point{4.0, 1.5, 0.0})
      .end(ef::geometry_msgs::Point{4.0, 2.375, 0.0})
      .clear_width(0.375f)
      .swing(1.5f)
      .angle(0.5f)
      .unseen(0.25f)
      .since_change(12.5f);
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/Passage.cdr");
}

TEST_CASE("PassageBuilder defaults", "[passage][builder]") {
    auto b = PassageBuilder::create();
    REQUIRE(b.has_value());
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/Passage_empty.cdr");
}

TEST_CASE("PassageBuilder rejects a null label", "[passage][builder]") {
    auto b = PassageBuilder::create();
    REQUIRE(b.has_value());
    auto label = b->label(nullptr);
    REQUIRE_FALSE(label.has_value());
    CHECK(label.error().code == EINVAL);
}

TEST_CASE("PassageView is move-only", "[passage]") {
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<PassageView>);
    STATIC_REQUIRE(std::is_move_constructible_v<PassageView>);
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<PassageBuilder>);
    STATIC_REQUIRE(std::is_move_constructible_v<PassageBuilder>);
    STATIC_REQUIRE(std::is_copy_constructible_v<ef::BorrowedPassageView>);
}

// ============================================================================
// PassageArray
// ============================================================================

TEST_CASE("PassageArrayView decodes golden fixture", "[passage_array]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/PassageArray.cdr");
    auto view = PassageArrayView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    CHECK(view->stamp().sec == 1234567890);
    CHECK(view->stamp().nanosec == 123456789u);
    CHECK(view->frame_id() == "test_frame");
    CHECK(view->source() == "costmap");
    const std::vector<edgefirst_msgs_passage_elem_t> want{door(), barrier(), unknown_passage()};
    REQUIRE(view->passages_len() == want.size());
    CHECK(view->passages().size() == want.size());
    std::size_t i = 0;
    for (ef::BorrowedPassageView passage : view->passages()) {
        check_passage(passage, want[i]);
        ++i;
    }
    CHECK(i == want.size());
    auto cdr = view->as_cdr();
    CHECK(cdr.data() == bytes.data());
    CHECK(cdr.size() == bytes.size());
}

TEST_CASE("PassageArrayView decodes empty fixture", "[passage_array]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/PassageArray_empty.cdr");
    auto view = PassageArrayView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    CHECK(view->stamp().sec == 0);
    CHECK(view->frame_id().empty());
    CHECK(view->source().empty());
    CHECK(view->passages_len() == 0u);
    CHECK(view->passages().empty());
    CHECK(view->passages().begin() == view->passages().end());
}

TEST_CASE("PassageArrayView rejects malformed CDR", "[passage_array]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/PassageArray.cdr");
    auto view = PassageArrayView::from_cdr({bytes.data(), bytes.size() - 1});
    REQUIRE_FALSE(view.has_value());
    CHECK(view.error().code == EBADMSG);
}

TEST_CASE("PassageArrayBuilder reproduces golden bytes", "[passage_array][builder]") {
    const std::vector<edgefirst_msgs_passage_elem_t> passages{door(), barrier(), unknown_passage()};
    auto b = PassageArrayBuilder::create();
    REQUIRE(b.has_value());
    b->stamp(Time{1234567890, 123456789});
    REQUIRE(b->frame_id("test_frame").has_value());
    REQUIRE(b->source("costmap").has_value());
    REQUIRE(b->passages({passages.data(), passages.size()}).has_value());
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/PassageArray.cdr");
}

TEST_CASE("PassageArrayBuilder defaults", "[passage_array][builder]") {
    auto b = PassageArrayBuilder::create();
    REQUIRE(b.has_value());
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/PassageArray_empty.cdr");
}

TEST_CASE("PassageArrayBuilder rejects null strings", "[passage_array][builder]") {
    std::vector<edgefirst_msgs_passage_elem_t> passages{unset_passage(), unset_passage()};
    passages[1].label = nullptr;
    auto b = PassageArrayBuilder::create();
    REQUIRE(b.has_value());
    auto frame = b->frame_id(nullptr);
    REQUIRE_FALSE(frame.has_value());
    CHECK(frame.error().code == EINVAL);
    auto source = b->source(nullptr);
    REQUIRE_FALSE(source.has_value());
    CHECK(source.error().code == EINVAL);
    REQUIRE(b->passages({passages.data(), passages.size()}).has_value());
    auto built = b->build();
    REQUIRE_FALSE(built.has_value());
    CHECK(built.error().code == EINVAL);
    REQUIRE(b->passages({}).has_value());
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/PassageArray_empty.cdr");
}

TEST_CASE("PassageArrayView is move-only", "[passage_array]") {
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<PassageArrayView>);
    STATIC_REQUIRE(std::is_move_constructible_v<PassageArrayView>);
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<PassageArrayBuilder>);
    STATIC_REQUIRE(std::is_move_constructible_v<PassageArrayBuilder>);
}

// ============================================================================
// SurfaceGrid
// ============================================================================

static const std::array<const char*, 4> kGridLabels{"floor", "carpet", "grass", "a"};
static const std::array<std::uint8_t, 4> kGridCost{0, 10, 100, 55};
static const std::array<std::uint8_t, 12> kGridData{0, 0, 1, 1, 0, 2, 2, 255, 3, 0, 255, 255};

static void check_surface_grid_golden(const std::string& relpath, const std::string& frame_id) {
    auto bytes = load_fixture(relpath);
    auto view = SurfaceGridView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    CHECK(view->stamp().sec == 1234567890);
    CHECK(view->stamp().nanosec == 123456789u);
    CHECK(view->frame_id() == frame_id);
    const auto info = view->info();
    CHECK(info.map_load_time.sec == 1234567000);
    CHECK(info.map_load_time.nanosec == 500u);
    CHECK(info.resolution == 0.25f);
    CHECK(info.width == 4u);
    CHECK(info.height == 3u);
    CHECK(info.origin.px == -0.5);
    CHECK(info.origin.py == -0.375);
    CHECK(info.origin.pz == 0.0);
    CHECK(info.origin.ox == 0.0);
    CHECK(info.origin.oy == 0.0);
    CHECK(info.origin.oz == 0.0);
    CHECK(info.origin.ow == 1.0);
    REQUIRE(view->labels_len() == kGridLabels.size());
    for (std::uint32_t i = 0; i < view->labels_len(); ++i) {
        CHECK(view->label(i) == kGridLabels[i]);
    }
    CHECK(view->label(view->labels_len()).empty());
    const auto cost = view->cost();
    REQUIRE(cost.size() == kGridCost.size());
    CHECK(std::memcmp(cost.data(), kGridCost.data(), cost.size()) == 0);
    CHECK(cost[0] == SurfaceGridView::COST_FREE);
    CHECK(cost[2] == SurfaceGridView::COST_IMPASSABLE);
    const auto data = view->data();
    REQUIRE(data.size() == kGridData.size());
    CHECK(std::memcmp(data.data(), kGridData.data(), data.size()) == 0);
    CHECK(data[7] == SurfaceGridView::CLASS_UNKNOWN);
    auto cdr = view->as_cdr();
    CHECK(cdr.data() == bytes.data());
    CHECK(cdr.size() == bytes.size());
}

static void check_surface_grid_builder(const char* frame_id, const std::string& relpath) {
    ef::nav_msgs::MapMetaData info;
    info.map_load_time = Time{1234567000, 500};
    info.resolution = 0.25f;
    info.width = 4;
    info.height = 3;
    info.origin = ef::geometry_msgs::Pose{-0.5, -0.375, 0.0, 0.0, 0.0, 0.0, 1.0};
    auto b = SurfaceGridBuilder::create();
    REQUIRE(b.has_value());
    b->stamp(Time{1234567890, 123456789}).info(info);
    REQUIRE(b->frame_id(frame_id).has_value());
    REQUIRE(b->labels(kGridLabels.data(), kGridLabels.size()).has_value());
    REQUIRE(b->cost({kGridCost.data(), kGridCost.size()}).has_value());
    REQUIRE(b->data({kGridData.data(), kGridData.size()}).has_value());
    check_builder_matches(*b, relpath);
}

TEST_CASE("SurfaceGridView constants match the schema", "[surface_grid]") {
    STATIC_REQUIRE(SurfaceGridView::COST_FREE == 0);
    STATIC_REQUIRE(SurfaceGridView::COST_IMPASSABLE == 100);
    STATIC_REQUIRE(SurfaceGridView::CLASS_UNKNOWN == 255);
    STATIC_REQUIRE(std::is_same_v<decltype(SurfaceGridView::CLASS_UNKNOWN), const std::uint8_t>);
}

TEST_CASE("SurfaceGridView decodes golden fixture", "[surface_grid]") {
    check_surface_grid_golden("testdata/cdr/edgefirst_msgs/SurfaceGrid.cdr", "test_frame");
}

TEST_CASE("SurfaceGridView decodes short frame_id fixture", "[surface_grid]") {
    check_surface_grid_golden("testdata/cdr/edgefirst_msgs/SurfaceGrid_short_frame_id.cdr", "odom");
}

TEST_CASE("SurfaceGridView decodes empty fixture", "[surface_grid]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/SurfaceGrid_empty.cdr");
    auto view = SurfaceGridView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    CHECK(view->stamp().sec == 0);
    CHECK(view->frame_id().empty());
    const auto info = view->info();
    CHECK(info.resolution == 0.0f);
    CHECK(info.width == 0u);
    CHECK(info.height == 0u);
    CHECK(info.origin.ow == 0.0);
    CHECK(view->labels_len() == 0u);
    CHECK(view->label(0).empty());
    CHECK(view->cost().empty());
    CHECK(view->data().empty());
}

TEST_CASE("SurfaceGridView rejects malformed CDR", "[surface_grid]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/SurfaceGrid.cdr");
    auto view = SurfaceGridView::from_cdr({bytes.data(), bytes.size() - 1});
    REQUIRE_FALSE(view.has_value());
    CHECK(view.error().code == EBADMSG);
}

TEST_CASE("SurfaceGridBuilder reproduces golden bytes", "[surface_grid][builder]") {
    check_surface_grid_builder("test_frame", "testdata/cdr/edgefirst_msgs/SurfaceGrid.cdr");
}

TEST_CASE("SurfaceGridBuilder reproduces short frame_id golden bytes", "[surface_grid][builder]") {
    check_surface_grid_builder("odom", "testdata/cdr/edgefirst_msgs/SurfaceGrid_short_frame_id.cdr");
}

TEST_CASE("SurfaceGridBuilder defaults", "[surface_grid][builder]") {
    auto b = SurfaceGridBuilder::create();
    REQUIRE(b.has_value());
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/SurfaceGrid_empty.cdr");
}

TEST_CASE("SurfaceGridBuilder rejects null strings", "[surface_grid][builder]") {
    auto b = SurfaceGridBuilder::create();
    REQUIRE(b.has_value());
    auto frame = b->frame_id(nullptr);
    REQUIRE_FALSE(frame.has_value());
    CHECK(frame.error().code == EINVAL);
    const std::array<const char*, 2> with_null{"floor", nullptr};
    auto labels = b->labels(with_null.data(), with_null.size());
    REQUIRE_FALSE(labels.has_value());
    CHECK(labels.error().code == EINVAL);
    auto missing = b->labels(nullptr, 2);
    REQUIRE_FALSE(missing.has_value());
    CHECK(missing.error().code == EINVAL);
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/SurfaceGrid_empty.cdr");
}

TEST_CASE("SurfaceGridView is move-only", "[surface_grid]") {
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<SurfaceGridView>);
    STATIC_REQUIRE(std::is_move_constructible_v<SurfaceGridView>);
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<SurfaceGridBuilder>);
    STATIC_REQUIRE(std::is_move_constructible_v<SurfaceGridBuilder>);
}

// ============================================================================
// LidarInfo
// ============================================================================

static const std::array<const char*, 3> kLidarNames{"return_mode", "fps", "sync"};
static const std::array<const char*, 3> kLidarValues{"dual", "10", "gptp"};
static const std::array<float, 5> kLidarLow{-0.5f, -0.625f, -0.75f, -0.625f, -0.5f};
static const std::array<float, 5> kLidarHigh{0.5f, 0.625f, 0.75f, 0.625f, 0.5f};

TEST_CASE("LidarInfoView constants match the schema", "[lidar_info]") {
    STATIC_REQUIRE(LidarInfoView::TIME_SYNC_UNKNOWN == 0);
    STATIC_REQUIRE(LidarInfoView::TIME_SYNC_NONE == 1);
    STATIC_REQUIRE(LidarInfoView::TIME_SYNC_PTP == 2);
    STATIC_REQUIRE(LidarInfoView::TIME_SYNC_GPTP == 3);
    STATIC_REQUIRE(std::is_same_v<decltype(LidarInfoView::TIME_SYNC_GPTP), const std::uint8_t>);
}

TEST_CASE("LidarInfoView decodes golden fixture", "[lidar_info]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/LidarInfo.cdr");
    auto view = LidarInfoView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    CHECK(view->stamp().sec == 1234567890);
    CHECK(view->stamp().nanosec == 123456789u);
    CHECK(view->frame_id() == "test_frame");
    CHECK(view->family() == "robosense");
    CHECK(view->model() == "E1R");
    CHECK(view->serial() == "1A2B3C4D5E");
    CHECK(view->firmware() == "1.2.3");
    REQUIRE(view->parameter_names_len() == kLidarNames.size());
    REQUIRE(view->parameter_values_len() == kLidarValues.size());
    for (std::uint32_t i = 0; i < view->parameter_names_len(); ++i) {
        CHECK(view->parameter_name(i) == kLidarNames[i]);
        CHECK(view->parameter_value(i) == kLidarValues[i]);
    }
    CHECK(view->parameter_name(3).empty());
    CHECK(view->parameter_value(3).empty());
    CHECK(view->time_sync() == LidarInfoView::TIME_SYNC_GPTP);
    CHECK(view->scan_rate() == 10.0f);
    CHECK(view->scan_duration() == 0.09375f);
    CHECK(view->points() == 26000u);
    CHECK(view->columns() == 0u);
    CHECK(view->rows() == 0u);
    CHECK(view->returns() == 2);
    CHECK(view->range_min() == 0.25f);
    CHECK(view->range_max() == 30.0f);
    CHECK(view->azimuth_min() == -1.0f);
    CHECK(view->azimuth_max() == 1.0f);
    CHECK(view->elevation_min() == -0.75f);
    CHECK(view->elevation_max() == 0.75f);
    CHECK(view->azimuth_step() == 0.5f);
    const auto low = view->elevation_low();
    REQUIRE(low.size() == kLidarLow.size());
    const auto high = view->elevation_high();
    REQUIRE(high.size() == kLidarHigh.size());
    for (std::size_t i = 0; i < low.size(); ++i) {
        CHECK(low[i] == kLidarLow[i]);
        CHECK(high[i] == kLidarHigh[i]);
    }
    auto cdr = view->as_cdr();
    CHECK(cdr.data() == bytes.data());
    CHECK(cdr.size() == bytes.size());
}

TEST_CASE("LidarInfoView decodes empty fixture", "[lidar_info]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/LidarInfo_empty.cdr");
    auto view = LidarInfoView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    CHECK(view->stamp().sec == 0);
    CHECK(view->frame_id().empty());
    CHECK(view->family().empty());
    CHECK(view->model().empty());
    CHECK(view->serial().empty());
    CHECK(view->firmware().empty());
    CHECK(view->parameter_names_len() == 0u);
    CHECK(view->parameter_values_len() == 0u);
    CHECK(view->time_sync() == LidarInfoView::TIME_SYNC_UNKNOWN);
    CHECK(std::isnan(view->scan_rate()));
    CHECK(std::isnan(view->scan_duration()));
    CHECK(view->points() == 0u);
    CHECK(view->columns() == 0u);
    CHECK(view->rows() == 0u);
    CHECK(view->returns() == 0);
    CHECK(std::isnan(view->range_min()));
    CHECK(std::isnan(view->range_max()));
    CHECK(std::isnan(view->azimuth_min()));
    CHECK(std::isnan(view->azimuth_max()));
    CHECK(std::isnan(view->elevation_min()));
    CHECK(std::isnan(view->elevation_max()));
    CHECK(std::isnan(view->azimuth_step()));
    CHECK(view->elevation_low().empty());
    CHECK(view->elevation_high().empty());
}

TEST_CASE("LidarInfoView rejects malformed CDR", "[lidar_info]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/LidarInfo.cdr");
    auto view = LidarInfoView::from_cdr({bytes.data(), bytes.size() - 1});
    REQUIRE_FALSE(view.has_value());
    CHECK(view.error().code == EBADMSG);
}

TEST_CASE("LidarInfoBuilder reproduces golden bytes", "[lidar_info][builder]") {
    auto b = LidarInfoBuilder::create();
    REQUIRE(b.has_value());
    REQUIRE(b->frame_id("test_frame").has_value());
    REQUIRE(b->family("robosense").has_value());
    REQUIRE(b->model("E1R").has_value());
    REQUIRE(b->serial("1A2B3C4D5E").has_value());
    REQUIRE(b->firmware("1.2.3").has_value());
    REQUIRE(b->parameter_names(kLidarNames.data(), kLidarNames.size()).has_value());
    REQUIRE(b->parameter_values(kLidarValues.data(), kLidarValues.size()).has_value());
    REQUIRE(b->elevation_low({kLidarLow.data(), kLidarLow.size()}).has_value());
    REQUIRE(b->elevation_high({kLidarHigh.data(), kLidarHigh.size()}).has_value());
    b->stamp(Time{1234567890, 123456789})
      .time_sync(LidarInfoView::TIME_SYNC_GPTP)
      .scan_rate(10.0f)
      .scan_duration(0.09375f)
      .points(26000)
      .columns(0)
      .rows(0)
      .returns(2)
      .range_min(0.25f)
      .range_max(30.0f)
      .azimuth_min(-1.0f)
      .azimuth_max(1.0f)
      .elevation_min(-0.75f)
      .elevation_max(0.75f)
      .azimuth_step(0.5f);
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/LidarInfo.cdr");
}

TEST_CASE("LidarInfoBuilder defaults", "[lidar_info][builder]") {
    auto b = LidarInfoBuilder::create();
    REQUIRE(b.has_value());
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/LidarInfo_empty.cdr");
}

TEST_CASE("LidarInfoBuilder rejects null strings", "[lidar_info][builder]") {
    auto b = LidarInfoBuilder::create();
    REQUIRE(b.has_value());
    for (auto r : {b->frame_id(nullptr), b->family(nullptr), b->model(nullptr),
                   b->serial(nullptr), b->firmware(nullptr)}) {
        REQUIRE_FALSE(r.has_value());
        CHECK(r.error().code == EINVAL);
    }
    const std::array<const char*, 2> with_null{"fps", nullptr};
    auto names = b->parameter_names(with_null.data(), with_null.size());
    REQUIRE_FALSE(names.has_value());
    CHECK(names.error().code == EINVAL);
    auto values = b->parameter_values(nullptr, 2);
    REQUIRE_FALSE(values.has_value());
    CHECK(values.error().code == EINVAL);
    check_builder_matches(*b, "testdata/cdr/edgefirst_msgs/LidarInfo_empty.cdr");
}

TEST_CASE("LidarInfoView is move-only", "[lidar_info]") {
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<LidarInfoView>);
    STATIC_REQUIRE(std::is_move_constructible_v<LidarInfoView>);
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<LidarInfoBuilder>);
    STATIC_REQUIRE(std::is_move_constructible_v<LidarInfoBuilder>);
}
