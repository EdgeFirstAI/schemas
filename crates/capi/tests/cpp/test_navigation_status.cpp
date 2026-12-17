/**
 * @file test_navigation_status.cpp
 * @brief C++ tests for edgefirst_msgs CostmapStatus and PlannerStatus.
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
using ef::edgefirst_msgs::CostmapStatusBuilder;
using ef::edgefirst_msgs::CostmapStatusView;
using ef::edgefirst_msgs::PlannerStatusBuilder;
using ef::edgefirst_msgs::PlannerStatusView;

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
    auto cdr = view->as_cdr();
    CHECK(cdr.data() == bytes.data());
    CHECK(cdr.size() == bytes.size());
}

TEST_CASE("CostmapStatusView rejects malformed CDR", "[costmap_status]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/CostmapStatus.cdr");
    auto view = CostmapStatusView::from_cdr({bytes.data(), bytes.size() - 1});
    REQUIRE_FALSE(view.has_value());
    CHECK(view.error().code == EBADMSG);
}

TEST_CASE("CostmapStatusBuilder reproduces golden bytes", "[costmap_status][builder]") {
    auto golden = load_fixture("testdata/cdr/edgefirst_msgs/CostmapStatus.cdr");
    auto b = CostmapStatusBuilder::create();
    REQUIRE(b.has_value());
    b->stamp(Time{1234567890, 123456789});
    REQUIRE(b->frame_id("test_frame").has_value());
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
      .imu_health(CostmapStatusView::HEALTH_MISSING);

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
    auto b = CostmapStatusBuilder::create();
    REQUIRE(b.has_value());
    auto built = b->build();
    REQUIRE(built.has_value());
    ReleasedGuard guard{*built};
    const ef::Released* rel = &guard.r;
    auto view = CostmapStatusView::from_cdr({rel->data, rel->size});
    REQUIRE(view.has_value());
    CHECK(view->frame_id().empty());
    CHECK(view->flags() == 0u);
    CHECK(std::isnan(view->trusted_range()));
    CHECK(view->pose_source() == CostmapStatusView::POSE_SOURCE_UNKNOWN);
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
    STATIC_REQUIRE(PlannerStatusView::TERM_NONE == 0);
    STATIC_REQUIRE(PlannerStatusView::TERM_STOPPING_DISTANCE == 1);
    STATIC_REQUIRE(PlannerStatusView::TERM_TIME_TO_COLLISION == 2);
    STATIC_REQUIRE(PlannerStatusView::TERM_CLEARANCE == 3);
    STATIC_REQUIRE(PlannerStatusView::TERM_CURVATURE == 4);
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
    auto cdr = view->as_cdr();
    CHECK(cdr.data() == bytes.data());
    CHECK(cdr.size() == bytes.size());
}

TEST_CASE("PlannerStatusView rejects malformed CDR", "[planner_status]") {
    auto bytes = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus.cdr");
    auto view = PlannerStatusView::from_cdr({bytes.data(), bytes.size() - 1});
    REQUIRE_FALSE(view.has_value());
    CHECK(view.error().code == EBADMSG);
}

TEST_CASE("PlannerStatusBuilder reproduces golden bytes", "[planner_status][builder]") {
    auto golden = load_fixture("testdata/cdr/edgefirst_msgs/PlannerStatus.cdr");
    auto b = PlannerStatusBuilder::create();
    REQUIRE(b.has_value());
    b->stamp(Time{1234567890, 123456789});
    REQUIRE(b->frame_id("test_frame").has_value());
    b->reset_stamp(Time{1234567000, 500})
      .plans(345)
      .failed_checks(12)
      .inputs_skipped(4)
      .known_free_length(3.25f)
      .speed_limit(0.75f)
      .time_to_collision(2.5f)
      .state(PlannerStatusView::STATE_REPLANNING)
      .speed_limit_term(PlannerStatusView::TERM_TIME_TO_COLLISION);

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
    auto b = PlannerStatusBuilder::create();
    REQUIRE(b.has_value());
    auto built = b->build();
    REQUIRE(built.has_value());
    ReleasedGuard guard{*built};
    const ef::Released* rel = &guard.r;
    auto view = PlannerStatusView::from_cdr({rel->data, rel->size});
    REQUIRE(view.has_value());
    CHECK(view->frame_id().empty());
    CHECK(view->plans() == 0u);
    CHECK(std::isnan(view->known_free_length()));
    CHECK(std::isnan(view->speed_limit()));
    CHECK(std::isnan(view->time_to_collision()));
    CHECK(view->state() == PlannerStatusView::STATE_UNKNOWN);
    CHECK(view->speed_limit_term() == PlannerStatusView::TERM_NONE);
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
