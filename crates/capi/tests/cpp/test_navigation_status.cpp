/**
 * @file test_navigation_status.cpp
 * @brief C++ tests for edgefirst_msgs CostmapStatus, PlannerStatus and
 *        ControllerStatus.
 *
 * The Reason, Target, ObstacleTrack, ObstacleTrackArray, SurfaceGrid and
 * LidarInfo wrappers are covered in test_navigation_messages.cpp.
 *
 * SPDX-License-Identifier: Apache-2.0
 * Copyright (c) 2026 Au-Zone Technologies. All Rights Reserved.
 */

#define CATCH_CONFIG_MAIN
#include "catch.hpp"
#include <edgefirst/schemas.hpp>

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
using ef::edgefirst_msgs::ControllerStatusBuilder;
using ef::edgefirst_msgs::ControllerStatusView;
using ef::edgefirst_msgs::CostmapStatusBuilder;
using ef::edgefirst_msgs::CostmapStatusView;
using ef::edgefirst_msgs::PlannerStatusBuilder;
using ef::edgefirst_msgs::PlannerStatusView;
using ef::edgefirst_msgs::ReasonView;
using ef::edgefirst_msgs::TargetView;
using ef::geometry_msgs::Twist;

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

static edgefirst_msgs_reason_elem_t unset_reason() {
    edgefirst_msgs_reason_elem_t e;
    edgefirst_msgs_reason_elem_init(&e);
    return e;
}

// cause of PlannerStatus.cdr.
static edgefirst_msgs_reason_elem_t path_blocked() {
    auto e = unset_reason();
    e.code = ReasonView::CODE_PATH_BLOCKED;
    e.subject = ReasonView::SUBJECT_OBSTACLE;
    e.motion = ReasonView::MOTION_CROSSING;
    e.side = ReasonView::SIDE_LEFT;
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
static edgefirst_msgs_reason_elem_t poses_lost() {
    auto e = unset_reason();
    e.code = ReasonView::CODE_POSES_LOST;
    e.subject = ReasonView::SUBJECT_SENSOR;
    e.label = "odometry";
    e.value = 1.5f;
    e.limit = 1.0f;
    return e;
}

// last_change of PlannerStatus.cdr.
static edgefirst_msgs_reason_elem_t rerouted() {
    auto e = unset_reason();
    e.code = ReasonView::CODE_REROUTED;
    e.subject = ReasonView::SUBJECT_OBSTACLE;
    e.motion = ReasonView::MOTION_STATIONARY;
    e.side = ReasonView::SIDE_RIGHT;
    e.label = "car";
    e.position_x = 3.0;
    e.position_y = 1.5;
    e.position_z = 0.0;
    e.distance = 3.5f;
    e.along = 3.0f;
    e.value = 0.625f;
    return e;
}

// advisories of PlannerStatus.cdr.
static std::vector<edgefirst_msgs_reason_elem_t> golden_advisories() {
    std::vector<edgefirst_msgs_reason_elem_t> a(3, unset_reason());
    a[0].code = ReasonView::CODE_WILL_ENTER;
    a[0].subject = ReasonView::SUBJECT_OBSTACLE;
    a[0].motion = ReasonView::MOTION_TOWARDS;
    a[0].side = ReasonView::SIDE_RIGHT;
    a[0].label = "forklift";
    a[0].subject_id = 23;
    a[0].position_x = 5.5;
    a[0].position_y = -2.0;
    a[0].position_z = 0.0;
    a[0].distance = 5.75f;
    a[0].along = 5.0f;
    a[0].time_in = 4.5f;
    a[0].time_out = 7.0f;
    a[0].eta = 6.25f;

    a[1].code = ReasonView::CODE_HELD;
    a[1].value = 2.5f;
    a[1].limit = 10.0f;

    a[2].code = ReasonView::CODE_SURFACE_COST;
    a[2].subject = ReasonView::SUBJECT_SURFACE;
    a[2].side = ReasonView::SIDE_AHEAD;
    a[2].label = "grass";
    a[2].along = 6.5f;
    a[2].value = 40.0f;
    a[2].limit = 1.0f;
    return a;
}

static edgefirst_msgs_target_elem_t no_target() {
    edgefirst_msgs_target_elem_t e;
    edgefirst_msgs_target_elem_init(&e);
    return e;
}

// target of PlannerStatus.cdr.
static edgefirst_msgs_target_elem_t followed() {
    auto e = no_target();
    e.stamp_sec = 1234567880;
    e.stamp_nanosec = 500000000u;
    e.frame_id = "test_frame";
    e.id = 7;
    e.state = TargetView::STATE_PREDICTED;
    e.sources = TargetView::SOURCE_CAMERA | TargetView::SOURCE_MARKER;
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

template <typename Target>
static void check_target(const Target& t, const edgefirst_msgs_target_elem_t& want) {
    CHECK(t.stamp().sec == want.stamp_sec);
    CHECK(t.stamp().nanosec == want.stamp_nanosec);
    CHECK(t.frame_id() == want.frame_id);
    CHECK(t.id() == want.id);
    CHECK(t.state() == want.state);
    CHECK(t.sources() == want.sources);
    CHECK(t.label() == want.label);
    CHECK(same(t.confidence(), want.confidence));
    CHECK(t.track_id() == want.track_id);
    const auto p = t.position();
    CHECK(same(p.x, want.position_x));
    CHECK(same(p.y, want.position_y));
    CHECK(same(p.z, want.position_z));
    const auto v = t.velocity();
    CHECK(same(v.x, want.velocity_x));
    CHECK(same(v.y, want.velocity_y));
    CHECK(same(v.z, want.velocity_z));
    const auto cov = t.position_covariance();
    for (std::size_t i = 0; i < cov.size(); ++i) {
        CHECK(same(cov[i], want.position_covariance[i]));
    }
    CHECK(same(t.radius(), want.radius));
    CHECK(same(t.standoff(), want.standoff));
    CHECK(same(t.unseen(), want.unseen));
}

template <typename Reason>
static void check_reason(const Reason& r, const edgefirst_msgs_reason_elem_t& want) {
    CHECK(r.code() == want.code);
    CHECK(r.subject() == want.subject);
    CHECK(r.motion() == want.motion);
    CHECK(r.side() == want.side);
    CHECK(r.label() == want.label);
    CHECK(r.subject_id() == want.subject_id);
    const auto p = r.position();
    CHECK(same(p.x, want.position_x));
    CHECK(same(p.y, want.position_y));
    CHECK(same(p.z, want.position_z));
    CHECK(same(r.distance(), want.distance));
    CHECK(same(r.along(), want.along));
    CHECK(same(r.time_in(), want.time_in));
    CHECK(same(r.time_out(), want.time_out));
    CHECK(same(r.eta(), want.eta));
    CHECK(same(r.value(), want.value));
    CHECK(same(r.limit(), want.limit));
}

// ============================================================================
// CostmapStatus
// ============================================================================

TEST_CASE("CostmapStatusView constants match the schema", "[costmap_status]") {
    STATIC_REQUIRE(CostmapStatusView::FLAG_POSE_EXTRAPOLATED == 1u);
    STATIC_REQUIRE(CostmapStatusView::FLAG_SINGLE_SCAN == 2u);
    STATIC_REQUIRE(CostmapStatusView::FLAG_CLASS_MISS == 4u);
    STATIC_REQUIRE(CostmapStatusView::FLAG_OBSTRUCTED == 8u);
    STATIC_REQUIRE(CostmapStatusView::POSE_SOURCE_UNKNOWN == 0);
    STATIC_REQUIRE(CostmapStatusView::POSE_SOURCE_ODOMETRY == 1);
    STATIC_REQUIRE(CostmapStatusView::POSE_SOURCE_EXTERNAL == 2);
    STATIC_REQUIRE(CostmapStatusView::POSE_SOURCE_STATIC == 3);
    STATIC_REQUIRE(CostmapStatusView::POSE_SOURCE_NONE == 4);
    STATIC_REQUIRE(CostmapStatusView::SOURCE_UNKNOWN == 0);
    STATIC_REQUIRE(CostmapStatusView::SOURCE_LIDAR_CAMERA == 1);
    STATIC_REQUIRE(CostmapStatusView::SOURCE_LIDAR == 2);
    STATIC_REQUIRE(CostmapStatusView::SOURCE_CAMERA == 3);
    STATIC_REQUIRE(CostmapStatusView::SOURCE_NONE == 4);
    STATIC_REQUIRE(CostmapStatusView::HEALTH_UNKNOWN == 0);
    STATIC_REQUIRE(CostmapStatusView::HEALTH_OK == 1);
    STATIC_REQUIRE(CostmapStatusView::HEALTH_STALE == 2);
    STATIC_REQUIRE(CostmapStatusView::HEALTH_MISSING == 3);
    STATIC_REQUIRE(std::is_same_v<decltype(CostmapStatusView::FLAG_CLASS_MISS),
                                  const std::uint32_t>);
    STATIC_REQUIRE(std::is_same_v<decltype(CostmapStatusView::HEALTH_OK),
                                  const std::uint8_t>);
}

TEST_CASE("CostmapStatusView decodes golden fixture", "[costmap_status]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/CostmapStatus.cdr");
    auto view = CostmapStatusView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    CHECK(view->stamp().sec == 1234567890);
    CHECK(view->stamp().nanosec == 123456789u);
    CHECK(view->frame_id() == "test_frame");
    CHECK(view->reset_stamp().sec == 1234567000);
    CHECK(view->reset_stamp().nanosec == 500u);
    CHECK(view->scans_processed() == 1200u);
    CHECK(view->scans_skipped() == 7u);
    CHECK(view->scans_dropped() == 3u);
    CHECK(view->class_misses() == 11u);
    CHECK(view->conflicts() == 42u);
    CHECK(view->flags() == (CostmapStatusView::FLAG_POSE_EXTRAPOLATED |
                            CostmapStatusView::FLAG_CLASS_MISS));
    CHECK(view->trusted_range() == Approx(5.5f));
    CHECK(view->pose_source() == CostmapStatusView::POSE_SOURCE_STATIC);
    CHECK(view->source_mode() == CostmapStatusView::SOURCE_LIDAR_CAMERA);
    CHECK(view->lidar_health() == CostmapStatusView::HEALTH_OK);
    CHECK(view->camera_health() == CostmapStatusView::HEALTH_STALE);
    CHECK(view->imu_health() == CostmapStatusView::HEALTH_MISSING);
    CHECK(view->map_stamp().sec == 1234567100);
    CHECK(view->map_stamp().nanosec == 750u);
    check_reason(view->last_change(), poses_lost());
    CHECK(view->last_change_stamp().sec == 1234567800);
    CHECK(view->last_change_stamp().nanosec == 250u);
    CHECK(view->blind_range() == 0.875f);
    CHECK(view->tracks() == 5u);
    auto cdr = view->as_cdr();
    CHECK(cdr.data() == bytes.data());
    CHECK(cdr.size() == bytes.size());
}

TEST_CASE("CostmapStatusView decodes empty fixture", "[costmap_status]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/CostmapStatus_empty.cdr");
    auto view = CostmapStatusView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    CHECK(view->frame_id().empty());
    CHECK(view->map_stamp().sec == 0);
    CHECK(view->map_stamp().nanosec == 0u);
    check_reason(view->last_change(), unset_reason());
    CHECK(view->last_change_stamp().sec == 0);
    CHECK(view->last_change_stamp().nanosec == 0u);
    CHECK(std::isnan(view->blind_range()));
    CHECK(view->tracks() == 0u);
}

TEST_CASE("CostmapStatusView rejects malformed CDR", "[costmap_status]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/CostmapStatus.cdr");
    auto view = CostmapStatusView::from_cdr({bytes.data(), bytes.size() - 1});
    REQUIRE_FALSE(view.has_value());
    CHECK(view.error().code == EBADMSG);
}

TEST_CASE("CostmapStatusBuilder reproduces golden bytes", "[costmap_status][builder]") {
    auto golden = load_fixture("testdata/cdr/edgefirst_msgs/CostmapStatus.cdr");
    const auto last_change = poses_lost();
    auto b = CostmapStatusBuilder::create();
    REQUIRE(b.has_value());
    b->stamp(Time{1234567890, 123456789});
    REQUIRE(b->frame_id("test_frame").has_value());
    REQUIRE(b->last_change(&last_change).has_value());
    b->reset_stamp(Time{1234567000, 500})
      .scans_processed(1200)
      .scans_skipped(7)
      .scans_dropped(3)
      .class_misses(11)
      .conflicts(42)
      .flags(CostmapStatusView::FLAG_POSE_EXTRAPOLATED | CostmapStatusView::FLAG_CLASS_MISS)
      .trusted_range(5.5f)
      .pose_source(CostmapStatusView::POSE_SOURCE_STATIC)
      .source_mode(CostmapStatusView::SOURCE_LIDAR_CAMERA)
      .lidar_health(CostmapStatusView::HEALTH_OK)
      .camera_health(CostmapStatusView::HEALTH_STALE)
      .imu_health(CostmapStatusView::HEALTH_MISSING)
      .map_stamp(Time{1234567100, 750})
      .last_change_stamp(Time{1234567800, 250})
      .blind_range(0.875f)
      .tracks(5);

    auto built = b->build();
    REQUIRE(built.has_value());
    ReleasedGuard guard{*built};
    const ef::Released* rel = &guard.r;
    REQUIRE(rel->size == golden.size());
    CHECK(std::memcmp(rel->data, golden.data(), golden.size()) == 0);

    std::vector<std::uint8_t> buf(golden.size());
    auto n = b->encode_into({buf.data(), buf.size()});
    REQUIRE(n.has_value());
    CHECK(*n == golden.size());
    CHECK(buf == golden);

    auto short_n = b->encode_into({buf.data(), buf.size() - 1});
    REQUIRE_FALSE(short_n.has_value());
    CHECK(short_n.error().code == ENOBUFS);
}

TEST_CASE("CostmapStatusBuilder defaults", "[costmap_status][builder]") {
    auto golden = load_fixture("testdata/cdr/edgefirst_msgs/CostmapStatus_empty.cdr");
    auto b = CostmapStatusBuilder::create();
    REQUIRE(b.has_value());
    auto built = b->build();
    REQUIRE(built.has_value());
    ReleasedGuard guard{*built};
    const ef::Released* rel = &guard.r;
    REQUIRE(rel->size == golden.size());
    CHECK(std::memcmp(rel->data, golden.data(), golden.size()) == 0);
    auto view = CostmapStatusView::from_cdr({rel->data, rel->size});
    REQUIRE(view.has_value());
    CHECK(view->frame_id().empty());
    CHECK(view->flags() == 0u);
    CHECK(std::isnan(view->trusted_range()));
    CHECK(view->pose_source() == CostmapStatusView::POSE_SOURCE_UNKNOWN);
    CHECK(view->last_change().code() == ReasonView::CODE_NONE);
    CHECK(std::isnan(view->blind_range()));
    CHECK(view->tracks() == 0u);
}

TEST_CASE("CostmapStatusBuilder last_change accepts null and rejects a null label",
          "[costmap_status][builder]") {
    auto golden = load_fixture("testdata/cdr/edgefirst_msgs/CostmapStatus_empty.cdr");
    auto reason = poses_lost();
    auto b = CostmapStatusBuilder::create();
    REQUIRE(b.has_value());

    reason.label = nullptr;
    REQUIRE(b->last_change(&reason).has_value());
    auto failed = b->build();
    REQUIRE_FALSE(failed.has_value());
    CHECK(failed.error().code == EINVAL);
    std::vector<std::uint8_t> buf(golden.size());
    auto failed_n = b->encode_into({buf.data(), buf.size()});
    REQUIRE_FALSE(failed_n.has_value());
    CHECK(failed_n.error().code == EINVAL);

    REQUIRE(b->last_change(nullptr).has_value());
    auto n = b->encode_into({buf.data(), buf.size()});
    REQUIRE(n.has_value());
    CHECK(buf == golden);
}

TEST_CASE("CostmapStatusBuilder frame_id rejects null", "[costmap_status][builder]") {
    auto b = CostmapStatusBuilder::create();
    REQUIRE(b.has_value());
    auto r = b->frame_id(nullptr);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().code == EINVAL);
}

TEST_CASE("CostmapStatusView is move-only", "[costmap_status]") {
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<CostmapStatusView>);
    STATIC_REQUIRE(std::is_move_constructible_v<CostmapStatusView>);
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<CostmapStatusBuilder>);
    STATIC_REQUIRE(std::is_move_constructible_v<CostmapStatusBuilder>);
}

// ============================================================================
// PlannerStatus
// ============================================================================

TEST_CASE("PlannerStatusView constants match the schema", "[planner_status]") {
    STATIC_REQUIRE(PlannerStatusView::STATE_UNKNOWN == 0);
    STATIC_REQUIRE(PlannerStatusView::STATE_NO_GOAL == 1);
    STATIC_REQUIRE(PlannerStatusView::STATE_PLANNING == 2);
    STATIC_REQUIRE(PlannerStatusView::STATE_FOLLOWING == 3);
    STATIC_REQUIRE(PlannerStatusView::STATE_REPLANNING == 4);
    STATIC_REQUIRE(PlannerStatusView::STATE_NO_PATH == 5);
    STATIC_REQUIRE(PlannerStatusView::STATE_GOAL_BLOCKED == 6);
    STATIC_REQUIRE(PlannerStatusView::STATE_GOAL_REFUSED == 7);
    STATIC_REQUIRE(PlannerStatusView::STATE_AT_TARGET == 8);
    STATIC_REQUIRE(PlannerStatusView::TERM_NONE == 0);
    STATIC_REQUIRE(PlannerStatusView::TERM_STOPPING_DISTANCE == 1);
    STATIC_REQUIRE(PlannerStatusView::TERM_TIME_TO_COLLISION == 2);
    STATIC_REQUIRE(PlannerStatusView::TERM_CLEARANCE == 3);
    STATIC_REQUIRE(PlannerStatusView::TERM_CURVATURE == 4);
    STATIC_REQUIRE(PlannerStatusView::TERM_YIELD == 5);
    STATIC_REQUIRE(PlannerStatusView::TERM_SEEN_FLOOR == 6);
    STATIC_REQUIRE(PlannerStatusView::TERM_TARGET == 7);
    STATIC_REQUIRE(PlannerStatusView::TERM_PASSAGE == 8);
}

TEST_CASE("PlannerStatusView decodes golden fixture", "[planner_status]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus.cdr");
    auto view = PlannerStatusView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    CHECK(view->stamp().sec == 1234567890);
    CHECK(view->stamp().nanosec == 123456789u);
    CHECK(view->frame_id() == "test_frame");
    CHECK(view->reset_stamp().sec == 1234567000);
    CHECK(view->reset_stamp().nanosec == 500u);
    CHECK(view->plans() == 345u);
    CHECK(view->failed_checks() == 12u);
    CHECK(view->inputs_skipped() == 4u);
    CHECK(view->known_free_length() == Approx(3.25f));
    CHECK(view->speed_limit() == Approx(0.75f));
    CHECK(view->time_to_collision() == Approx(2.5f));
    CHECK(view->state() == PlannerStatusView::STATE_REPLANNING);
    CHECK(view->speed_limit_term() == PlannerStatusView::TERM_TIME_TO_COLLISION);
    CHECK(view->changes() == 9u);
    CHECK(view->reroutes() == 3u);
    CHECK(view->holds() == 6u);
    CHECK(view->length() == 7.5f);
    CHECK(view->cost() == 9.25f);
    check_reason(view->cause(), path_blocked());
    check_reason(view->last_change(), rerouted());
    CHECK(view->last_change_stamp().sec == 1234567800);
    CHECK(view->last_change_stamp().nanosec == 250u);
    const auto want = golden_advisories();
    REQUIRE(view->advisories_len() == want.size());
    CHECK(view->advisories().size() == want.size());
    std::size_t i = 0;
    for (auto advisory : view->advisories()) {
        check_reason(advisory, want[i]);
        ++i;
    }
    CHECK(i == want.size());
    const auto goal = view->suggested_goal();
    CHECK(goal.x == 4.5);
    CHECK(goal.y == -2.25);
    CHECK(goal.z == 0.0);
    check_target(view->target(), followed());
    auto cdr = view->as_cdr();
    CHECK(cdr.data() == bytes.data());
    CHECK(cdr.size() == bytes.size());
}

TEST_CASE("PlannerStatusView decodes empty fixture", "[planner_status]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus_empty.cdr");
    auto view = PlannerStatusView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    CHECK(view->frame_id().empty());
    CHECK(view->changes() == 0u);
    CHECK(view->reroutes() == 0u);
    CHECK(view->holds() == 0u);
    CHECK(std::isnan(view->length()));
    CHECK(std::isnan(view->cost()));
    check_reason(view->cause(), unset_reason());
    check_reason(view->last_change(), unset_reason());
    CHECK(view->last_change_stamp().sec == 0);
    CHECK(view->advisories_len() == 0u);
    CHECK(view->advisories().empty());
    CHECK(view->advisories().begin() == view->advisories().end());
    const auto goal = view->suggested_goal();
    CHECK(std::isnan(goal.x));
    CHECK(std::isnan(goal.y));
    CHECK(std::isnan(goal.z));
    check_target(view->target(), no_target());
}

TEST_CASE("PlannerStatusView rejects malformed CDR", "[planner_status]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus.cdr");
    auto view = PlannerStatusView::from_cdr({bytes.data(), bytes.size() - 1});
    REQUIRE_FALSE(view.has_value());
    CHECK(view.error().code == EBADMSG);
}

TEST_CASE("PlannerStatusBuilder reproduces golden bytes", "[planner_status][builder]") {
    auto golden = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus.cdr");
    const auto cause = path_blocked();
    const auto last_change = rerouted();
    const auto advisories = golden_advisories();
    const auto target = followed();
    auto b = PlannerStatusBuilder::create();
    REQUIRE(b.has_value());
    b->stamp(Time{1234567890, 123456789});
    REQUIRE(b->frame_id("test_frame").has_value());
    REQUIRE(b->cause(&cause).has_value());
    REQUIRE(b->last_change(&last_change).has_value());
    REQUIRE(b->advisories({advisories.data(), advisories.size()}).has_value());
    REQUIRE(b->target(&target).has_value());
    b->reset_stamp(Time{1234567000, 500})
      .plans(345)
      .failed_checks(12)
      .inputs_skipped(4)
      .known_free_length(3.25f)
      .speed_limit(0.75f)
      .time_to_collision(2.5f)
      .state(PlannerStatusView::STATE_REPLANNING)
      .speed_limit_term(PlannerStatusView::TERM_TIME_TO_COLLISION)
      .changes(9)
      .reroutes(3)
      .holds(6)
      .length(7.5f)
      .cost(9.25f)
      .last_change_stamp(Time{1234567800, 250})
      .suggested_goal(ef::geometry_msgs::Point{4.5, -2.25, 0.0});

    auto built = b->build();
    REQUIRE(built.has_value());
    ReleasedGuard guard{*built};
    const ef::Released* rel = &guard.r;
    REQUIRE(rel->size == golden.size());
    CHECK(std::memcmp(rel->data, golden.data(), golden.size()) == 0);

    std::vector<std::uint8_t> buf(golden.size());
    auto n = b->encode_into({buf.data(), buf.size()});
    REQUIRE(n.has_value());
    CHECK(*n == golden.size());
    CHECK(buf == golden);

    auto short_n = b->encode_into({buf.data(), buf.size() - 1});
    REQUIRE_FALSE(short_n.has_value());
    CHECK(short_n.error().code == ENOBUFS);
}

TEST_CASE("PlannerStatusBuilder defaults", "[planner_status][builder]") {
    auto golden = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus_empty.cdr");
    auto b = PlannerStatusBuilder::create();
    REQUIRE(b.has_value());
    auto built = b->build();
    REQUIRE(built.has_value());
    ReleasedGuard guard{*built};
    const ef::Released* rel = &guard.r;
    REQUIRE(rel->size == golden.size());
    CHECK(std::memcmp(rel->data, golden.data(), golden.size()) == 0);
    auto view = PlannerStatusView::from_cdr({rel->data, rel->size});
    REQUIRE(view.has_value());
    CHECK(view->frame_id().empty());
    CHECK(view->plans() == 0u);
    CHECK(std::isnan(view->known_free_length()));
    CHECK(std::isnan(view->speed_limit()));
    CHECK(std::isnan(view->time_to_collision()));
    CHECK(view->state() == PlannerStatusView::STATE_UNKNOWN);
    CHECK(view->speed_limit_term() == PlannerStatusView::TERM_NONE);
    CHECK(std::isnan(view->length()));
    CHECK(std::isnan(view->cost()));
    CHECK(view->cause().code() == ReasonView::CODE_NONE);
    CHECK(view->advisories_len() == 0u);
    CHECK(view->target().state() == TargetView::STATE_NONE);
}

TEST_CASE("PlannerStatusBuilder reasons accept null and reject a null label",
          "[planner_status][builder]") {
    auto golden = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus_empty.cdr");
    auto bad = path_blocked();
    bad.label = nullptr;
    const std::vector<edgefirst_msgs_reason_elem_t> advisories{unset_reason(), bad};
    auto b = PlannerStatusBuilder::create();
    REQUIRE(b.has_value());
    std::vector<std::uint8_t> buf(golden.size());

    REQUIRE(b->cause(&bad).has_value());
    auto failed = b->encode_into({buf.data(), buf.size()});
    REQUIRE_FALSE(failed.has_value());
    CHECK(failed.error().code == EINVAL);
    REQUIRE(b->cause(nullptr).has_value());

    REQUIRE(b->last_change(&bad).has_value());
    failed = b->encode_into({buf.data(), buf.size()});
    REQUIRE_FALSE(failed.has_value());
    CHECK(failed.error().code == EINVAL);
    REQUIRE(b->last_change(nullptr).has_value());

    REQUIRE(b->advisories({advisories.data(), advisories.size()}).has_value());
    auto failed_build = b->build();
    REQUIRE_FALSE(failed_build.has_value());
    CHECK(failed_build.error().code == EINVAL);
    REQUIRE(b->advisories({}).has_value());

    auto n = b->encode_into({buf.data(), buf.size()});
    REQUIRE(n.has_value());
    CHECK(buf == golden);
}

TEST_CASE("PlannerStatusBuilder target accepts null and rejects a null frame_id or label",
          "[planner_status][builder]") {
    auto golden = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus_empty.cdr");
    auto b = PlannerStatusBuilder::create();
    REQUIRE(b.has_value());
    std::vector<std::uint8_t> buf(golden.size() + 64);

    auto bad_frame = followed();
    bad_frame.frame_id = nullptr;
    REQUIRE(b->target(&bad_frame).has_value());
    auto failed = b->encode_into({buf.data(), buf.size()});
    REQUIRE_FALSE(failed.has_value());
    CHECK(failed.error().code == EINVAL);

    auto bad_label = followed();
    bad_label.label = nullptr;
    REQUIRE(b->target(&bad_label).has_value());
    auto failed_build = b->build();
    REQUIRE_FALSE(failed_build.has_value());
    CHECK(failed_build.error().code == EINVAL);

    const auto target = followed();
    REQUIRE(b->target(&target).has_value());
    auto n = b->encode_into({buf.data(), buf.size()});
    REQUIRE(n.has_value());
    auto view = PlannerStatusView::from_cdr({buf.data(), *n});
    REQUIRE(view.has_value());
    check_target(view->target(), target);

    REQUIRE(b->target(nullptr).has_value());
    n = b->encode_into({buf.data(), buf.size()});
    REQUIRE(n.has_value());
    REQUIRE(*n == golden.size());
    CHECK(std::memcmp(buf.data(), golden.data(), golden.size()) == 0);
}

TEST_CASE("PlannerStatusBuilder frame_id rejects null", "[planner_status][builder]") {
    auto b = PlannerStatusBuilder::create();
    REQUIRE(b.has_value());
    auto r = b->frame_id(nullptr);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().code == EINVAL);
}

TEST_CASE("PlannerStatusView is move-only", "[planner_status]") {
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<PlannerStatusView>);
    STATIC_REQUIRE(std::is_move_constructible_v<PlannerStatusView>);
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<PlannerStatusBuilder>);
    STATIC_REQUIRE(std::is_move_constructible_v<PlannerStatusBuilder>);
}

// ============================================================================
// ControllerStatus
// ============================================================================

// reason of ControllerStatus.cdr.
static edgefirst_msgs_reason_elem_t obstacle_ahead() {
    auto e = unset_reason();
    e.code = ReasonView::CODE_OBSTACLE_AHEAD;
    e.subject = ReasonView::SUBJECT_OBSTACLE;
    e.motion = ReasonView::MOTION_TOWARDS;
    e.side = ReasonView::SIDE_AHEAD;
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

static void check_twist(const Twist& t, const Twist& want) {
    CHECK(same(t.lx, want.lx));
    CHECK(same(t.ly, want.ly));
    CHECK(same(t.lz, want.lz));
    CHECK(same(t.ax, want.ax));
    CHECK(same(t.ay, want.ay));
    CHECK(same(t.az, want.az));
}

TEST_CASE("ControllerStatusView constants match the schema", "[controller_status]") {
    STATIC_REQUIRE(ControllerStatusView::MODE_UNKNOWN == 0);
    STATIC_REQUIRE(ControllerStatusView::MODE_WATCH == 1);
    STATIC_REQUIRE(ControllerStatusView::MODE_DRIVE == 2);
    STATIC_REQUIRE(ControllerStatusView::MODE_PREVIEW == 3);
    STATIC_REQUIRE(ControllerStatusView::STATE_UNKNOWN == 0);
    STATIC_REQUIRE(ControllerStatusView::STATE_IDLE == 1);
    STATIC_REQUIRE(ControllerStatusView::STATE_FOLLOWING == 2);
    STATIC_REQUIRE(ControllerStatusView::STATE_YIELDING == 3);
    STATIC_REQUIRE(ControllerStatusView::STATE_BLOCKED == 4);
    STATIC_REQUIRE(ControllerStatusView::STATE_ARRIVED == 5);
    STATIC_REQUIRE(ControllerStatusView::STATE_PAUSED == 6);
    STATIC_REQUIRE(ControllerStatusView::STATE_HOLDING == 7);
    STATIC_REQUIRE(ControllerStatusView::STATE_AT_PASSAGE == 8);
    STATIC_REQUIRE(ControllerStatusView::OWNER_NONE == 0);
    STATIC_REQUIRE(ControllerStatusView::OWNER_NAVIGATION == 1);
    STATIC_REQUIRE(ControllerStatusView::OWNER_FOLLOW == 2);
    STATIC_REQUIRE(ControllerStatusView::OWNER_TELEOP == 3);
    STATIC_REQUIRE(ControllerStatusView::OWNER_OPERATOR_STOP == 4);
    STATIC_REQUIRE(ControllerStatusView::ROBOT_MODE_UNKNOWN == 0);
    STATIC_REQUIRE(ControllerStatusView::ROBOT_MODE_MANUAL == 1);
    STATIC_REQUIRE(ControllerStatusView::ROBOT_MODE_AUTO == 2);
    STATIC_REQUIRE(ControllerStatusView::ROBOT_MODE_HOLD == 3);
    STATIC_REQUIRE(ControllerStatusView::ROBOT_MODE_ESTOP == 4);
    STATIC_REQUIRE(ControllerStatusView::VERDICT_UNKNOWN == 0);
    STATIC_REQUIRE(ControllerStatusView::VERDICT_ADMIT == 1);
    STATIC_REQUIRE(ControllerStatusView::VERDICT_SLOWED == 2);
    STATIC_REQUIRE(ControllerStatusView::VERDICT_STOPPED == 3);
    STATIC_REQUIRE(ControllerStatusView::TERM_NONE == 0);
    STATIC_REQUIRE(ControllerStatusView::TERM_ROBOT_LIMIT == 1);
    STATIC_REQUIRE(ControllerStatusView::TERM_PLANNER == 2);
    STATIC_REQUIRE(ControllerStatusView::TERM_CURVATURE == 3);
    STATIC_REQUIRE(ControllerStatusView::TERM_CLEARANCE == 4);
    STATIC_REQUIRE(ControllerStatusView::TERM_APPROACH == 5);
    STATIC_REQUIRE(ControllerStatusView::TERM_GUARD == 6);
    STATIC_REQUIRE(ControllerStatusView::TERM_TARGET == 7);
    STATIC_REQUIRE(ControllerStatusView::TERM_SEEN_FLOOR == 8);
    STATIC_REQUIRE(ControllerStatusView::TERM_PASSAGE == 9);
}

TEST_CASE("ControllerStatusView decodes golden fixture", "[controller_status]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/ControllerStatus.cdr");
    auto view = ControllerStatusView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    CHECK(view->stamp().sec == 1234567890);
    CHECK(view->stamp().nanosec == 123456789u);
    CHECK(view->frame_id() == "base");
    CHECK(view->reset_stamp().sec == 1234567000);
    CHECK(view->reset_stamp().nanosec == 500u);
    CHECK(view->stops() == 14u);
    CHECK(view->slowdowns() == 27u);
    CHECK(view->waits() == 5u);
    CHECK(view->blocks() == 2u);
    CHECK(view->mode() == ControllerStatusView::MODE_DRIVE);
    CHECK(view->state() == ControllerStatusView::STATE_ARRIVED);
    CHECK(view->owner() == ControllerStatusView::OWNER_NAVIGATION);
    CHECK(view->robot_mode() == ControllerStatusView::ROBOT_MODE_ESTOP);
    CHECK(view->verdict() == ControllerStatusView::VERDICT_STOPPED);
    CHECK(view->speed_cap_term() == ControllerStatusView::TERM_GUARD);
    CHECK(view->speed_cap() == 0.375f);
    CHECK(view->free_distance() == 1.25f);
    CHECK(view->cross_track_error() == -0.0625f);
    CHECK(view->goal_distance() == 8.5f);
    CHECK(view->target_bearing() == -0.25f);
    check_twist(view->requested(), Twist{0.75, 0.125, 0.0, 0.0, 0.0, 0.25});
    check_twist(view->sent(), Twist{0.375, 0.0625, 0.0, 0.0, 0.0, 0.125});
    check_twist(view->measured(), Twist{0.5, -0.03125, 0.015625, -0.25, 0.5, 0.1875});
    check_reason(view->reason(), obstacle_ahead());
    auto cdr = view->as_cdr();
    CHECK(cdr.data() == bytes.data());
    CHECK(cdr.size() == bytes.size());
}

TEST_CASE("ControllerStatusView decodes empty fixture", "[controller_status]") {
    const double nan = std::nan("");
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/ControllerStatus_empty.cdr");
    auto view = ControllerStatusView::from_cdr({bytes.data(), bytes.size()});
    REQUIRE(view.has_value());
    CHECK(view->stamp().sec == 0);
    CHECK(view->stamp().nanosec == 0u);
    CHECK(view->frame_id().empty());
    CHECK(view->reset_stamp().sec == 0);
    CHECK(view->reset_stamp().nanosec == 0u);
    CHECK(view->stops() == 0u);
    CHECK(view->slowdowns() == 0u);
    CHECK(view->waits() == 0u);
    CHECK(view->blocks() == 0u);
    CHECK(view->mode() == 0);
    CHECK(view->state() == 0);
    CHECK(view->owner() == 0);
    CHECK(view->robot_mode() == 0);
    CHECK(view->verdict() == 0);
    CHECK(view->speed_cap_term() == 0);
    CHECK(std::isnan(view->speed_cap()));
    CHECK(std::isnan(view->free_distance()));
    CHECK(std::isnan(view->cross_track_error()));
    CHECK(std::isnan(view->goal_distance()));
    CHECK(std::isnan(view->target_bearing()));
    check_twist(view->requested(), Twist{nan, nan, nan, nan, nan, nan});
    check_twist(view->sent(), Twist{nan, nan, nan, nan, nan, nan});
    check_twist(view->measured(), Twist{nan, nan, nan, nan, nan, nan});
    check_reason(view->reason(), unset_reason());
}

TEST_CASE("ControllerStatusView rejects malformed CDR", "[controller_status]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/ControllerStatus.cdr");
    auto view = ControllerStatusView::from_cdr({bytes.data(), bytes.size() - 1});
    REQUIRE_FALSE(view.has_value());
    CHECK(view.error().code == EBADMSG);
}

TEST_CASE("ControllerStatusBuilder reproduces golden bytes", "[controller_status][builder]") {
    auto golden = load_fixture("testdata/cdr/edgefirst_msgs/ControllerStatus.cdr");
    const auto reason = obstacle_ahead();
    auto b = ControllerStatusBuilder::create();
    REQUIRE(b.has_value());
    b->stamp(Time{1234567890, 123456789});
    REQUIRE(b->frame_id("base").has_value());
    REQUIRE(b->reason(&reason).has_value());
    b->reset_stamp(Time{1234567000, 500})
      .stops(14)
      .slowdowns(27)
      .waits(5)
      .blocks(2)
      .mode(ControllerStatusView::MODE_DRIVE)
      .state(ControllerStatusView::STATE_ARRIVED)
      .owner(ControllerStatusView::OWNER_NAVIGATION)
      .robot_mode(ControllerStatusView::ROBOT_MODE_ESTOP)
      .verdict(ControllerStatusView::VERDICT_STOPPED)
      .speed_cap_term(ControllerStatusView::TERM_GUARD)
      .speed_cap(0.375f)
      .free_distance(1.25f)
      .cross_track_error(-0.0625f)
      .goal_distance(8.5f)
      .target_bearing(-0.25f)
      .requested(Twist{0.75, 0.125, 0.0, 0.0, 0.0, 0.25})
      .sent(Twist{0.375, 0.0625, 0.0, 0.0, 0.0, 0.125})
      .measured(Twist{0.5, -0.03125, 0.015625, -0.25, 0.5, 0.1875});

    auto built = b->build();
    REQUIRE(built.has_value());
    ReleasedGuard guard{*built};
    const ef::Released* rel = &guard.r;
    REQUIRE(rel->size == golden.size());
    CHECK(std::memcmp(rel->data, golden.data(), golden.size()) == 0);

    std::vector<std::uint8_t> buf(golden.size());
    auto n = b->encode_into({buf.data(), buf.size()});
    REQUIRE(n.has_value());
    CHECK(*n == golden.size());
    CHECK(buf == golden);

    auto short_n = b->encode_into({buf.data(), buf.size() - 1});
    REQUIRE_FALSE(short_n.has_value());
    CHECK(short_n.error().code == ENOBUFS);
}

TEST_CASE("ControllerStatusBuilder defaults", "[controller_status][builder]") {
    auto golden = load_fixture("testdata/cdr/edgefirst_msgs/ControllerStatus_empty.cdr");
    auto b = ControllerStatusBuilder::create();
    REQUIRE(b.has_value());
    auto built = b->build();
    REQUIRE(built.has_value());
    ReleasedGuard guard{*built};
    const ef::Released* rel = &guard.r;
    REQUIRE(rel->size == golden.size());
    CHECK(std::memcmp(rel->data, golden.data(), golden.size()) == 0);
}

TEST_CASE("ControllerStatusBuilder reason accepts null and rejects a null label",
          "[controller_status][builder]") {
    auto golden = load_fixture("testdata/cdr/edgefirst_msgs/ControllerStatus_empty.cdr");
    auto bad = obstacle_ahead();
    bad.label = nullptr;
    auto b = ControllerStatusBuilder::create();
    REQUIRE(b.has_value());
    std::vector<std::uint8_t> buf(golden.size());

    REQUIRE(b->reason(&bad).has_value());
    auto failed = b->encode_into({buf.data(), buf.size()});
    REQUIRE_FALSE(failed.has_value());
    CHECK(failed.error().code == EINVAL);
    auto failed_build = b->build();
    REQUIRE_FALSE(failed_build.has_value());
    CHECK(failed_build.error().code == EINVAL);
    REQUIRE(b->reason(nullptr).has_value());

    auto n = b->encode_into({buf.data(), buf.size()});
    REQUIRE(n.has_value());
    CHECK(buf == golden);
}

TEST_CASE("ControllerStatusBuilder frame_id rejects null", "[controller_status][builder]") {
    auto b = ControllerStatusBuilder::create();
    REQUIRE(b.has_value());
    auto r = b->frame_id(nullptr);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().code == EINVAL);
}

TEST_CASE("ControllerStatusView is move-only", "[controller_status]") {
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<ControllerStatusView>);
    STATIC_REQUIRE(std::is_move_constructible_v<ControllerStatusView>);
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<ControllerStatusBuilder>);
    STATIC_REQUIRE(std::is_move_constructible_v<ControllerStatusBuilder>);
}
