#include <D-Map/D-Map.h>
#include <gtest/gtest.h>
#include <cmath>
#include <limits>

namespace {

constexpr double kScoreTolerance = 1e-5;

PointType Point(float x, float y, float z) {
	PointType point;
	point.x = x;
	point.y = y;
	point.z = z;
	point.intensity = 1.0f;
	return point;
}

BoxPointType Box(float xmin, float ymin, float zmin, float xmax, float ymax, float zmax) {
	BoxPointType box;
	box.vertex_min[0] = xmin;
	box.vertex_min[1] = ymin;
	box.vertex_min[2] = zmin;
	box.vertex_max[0] = xmax;
	box.vertex_max[1] = ymax;
	box.vertex_max[2] = zmax;
	return box;
}

PointVector Points(std::initializer_list<PointType> points) {
	return PointVector(points);
}

PointClouds Cloud(std::initializer_list<PointType> points) {
	PointClouds cloud;
	for (const auto &point : points)
		cloud.push_back(point);
	return cloud;
}

TEST(StaleVoxel, FractionalScoreHitGapAndRange) {
	DMap::gridmap<PointType> map;
	map.SetMapParams(0.2f, Box(-2, -2, -2, 15, 2, 2), 20.0f);
	OdomType odom(Eigen::Matrix3f::Identity());
	PointType target = Point(5.1f, 0.1f, 0.1f);
	PointType far = Point(11.1f, 0.1f, 0.1f);
	PointVector initial = Points({target, far});
	map.AddPoints(odom, initial);
	// Previous count-based implementation:
	// const auto always_miss = [](const PointType &, const BoxPointType &) { return true; };
	// map.ApplyFreeEvidence(empty, odom, 1.0, 10.0f, 3, 5.0, always_miss);
	// EXPECT_EQ(map.GetMissCount(target), 1);
	const auto partial_miss = [](const PointType &, const BoxPointType &) { return 0.4; };
	const auto no_miss = [](const PointType &, const BoxPointType &) { return 0.0; };
	PointVector empty;

	auto first = map.ApplyFreeEvidence(empty, odom, 1.0, 10.0f, 1.1, 5.0, partial_miss);
	EXPECT_EQ(first.misses, 1u);
	EXPECT_NEAR(map.GetMissScore(target), 0.4, kScoreTolerance);
	EXPECT_NEAR(map.GetMissScore(far), 0.0, kScoreTolerance); // Outside the 10 m check range.

	map.ApplyFreeEvidence(empty, odom, 2.0, 10.0f, 1.1, 5.0, no_miss);
	EXPECT_NEAR(map.GetMissScore(target), 0.4, kScoreTolerance); // No evidence keeps the score.

	auto after_gap = map.ApplyFreeEvidence(empty, odom, 8.0, 10.0f, 1.1, 5.0, no_miss);
	EXPECT_EQ(after_gap.expired, 1u);
	EXPECT_NEAR(map.GetMissScore(target), 0.0, kScoreTolerance); // Timeout without a valid depth.
	map.ApplyFreeEvidence(empty, odom, 8.5, 10.0f, 1.1, 5.0, partial_miss);
	EXPECT_NEAR(map.GetMissScore(target), 0.4, kScoreTolerance);

	PointVector hits = Points({target, target});
	auto hit = map.ApplyFreeEvidence(hits, odom, 9.0, 10.0f, 1.1, 5.0, partial_miss);
	EXPECT_EQ(hit.hits, 1u); // Multiple points in the same voxel reset it once.
	EXPECT_EQ(hit.misses, 0u); // A hit cannot also gain miss evidence in this scan.
	EXPECT_NEAR(map.GetMissScore(target), 0.0, kScoreTolerance);

	// Previous count-based implementation: three +1 misses reached threshold 3.
	// auto third = map.ApplyFreeEvidence(empty, odom, 12.0, 10.0f, 3, 5.0, always_miss);
	map.ApplyFreeEvidence(empty, odom, 10.0, 10.0f, 1.1, 5.0, partial_miss);
	map.ApplyFreeEvidence(empty, odom, 11.0, 10.0f, 1.1, 5.0, partial_miss);
	EXPECT_NEAR(map.GetMissScore(target), 0.8, kScoreTolerance);
	ASSERT_TRUE(map.CheckOccupied(target));
	auto third = map.ApplyFreeEvidence(empty, odom, 12.0, 10.0f, 1.1, 5.0, partial_miss);
	EXPECT_EQ(third.removed, 1u);
	EXPECT_FALSE(map.CheckOccupied(target));
	EXPECT_NEAR(map.GetMissScore(target), 0.0, kScoreTolerance);
	EXPECT_TRUE(map.CheckOccupied(far));
}

TEST(StaleVoxel, FractionalThresholdBelowOne) {
	DMap::gridmap<PointType> map;
	map.SetMapParams(0.2f, Box(-2, -2, -2, 15, 2, 2), 20.0f);
	OdomType odom(Eigen::Matrix3f::Identity());
	PointType target = Point(5.1f, 0.1f, 0.1f);
	auto initial = Points({target});
	map.AddPoints(odom, initial);
	PointVector empty;
	const auto partial_miss = [](const PointType &, const BoxPointType &) { return 0.3; };

	auto first = map.ApplyFreeEvidence(empty, odom, 1.0, 10.0f, 0.5, 5.0, partial_miss);
	EXPECT_EQ(first.removed, 0u);
	EXPECT_NEAR(map.GetMissScore(target), 0.3, kScoreTolerance);
	ASSERT_TRUE(map.CheckOccupied(target));
	auto second = map.ApplyFreeEvidence(empty, odom, 2.0, 10.0f, 0.5, 5.0, partial_miss);
	EXPECT_EQ(second.removed, 1u);
	EXPECT_FALSE(map.CheckOccupied(target));
}

TEST(StaleVoxel, DecimalAccumulationReachesThresholdWithoutExtraScan) {
	DMap::gridmap<PointType> map;
	map.SetMapParams(0.2f, Box(-2, -2, -2, 15, 2, 2), 20.0f);
	OdomType odom(Eigen::Matrix3f::Identity());
	PointType target = Point(5.1f, 0.1f, 0.1f);
	auto initial = Points({target});
	map.AddPoints(odom, initial);
	PointVector empty;
	const auto tenth = [](const PointType &, const BoxPointType &) { return 0.1; };

	for (int scan = 1; scan < 10; ++scan) {
		auto stats = map.ApplyFreeEvidence(empty, odom, double(scan), 10.0f, 1.0, 5.0, tenth);
		EXPECT_EQ(stats.removed, 0u);
		ASSERT_TRUE(map.CheckOccupied(target));
		EXPECT_NEAR(map.GetMissScore(target), 0.1 * scan, kScoreTolerance);
	}
	auto tenth_scan = map.ApplyFreeEvidence(empty, odom, 10.0, 10.0f, 1.0, 5.0, tenth);
	EXPECT_EQ(tenth_scan.removed, 1u);
	EXPECT_FALSE(map.CheckOccupied(target));
}

TEST(StaleVoxel, InvalidWeightsDoNotContributeOrRefreshTimeout) {
	DMap::gridmap<PointType> map;
	map.SetMapParams(0.2f, Box(-2, -2, -2, 15, 2, 2), 20.0f);
	OdomType odom(Eigen::Matrix3f::Identity());
	PointType target = Point(5.1f, 0.1f, 0.1f);
	auto initial = Points({target});
	map.AddPoints(odom, initial);
	PointVector empty;
	const auto partial_miss = [](const PointType &, const BoxPointType &) { return 0.25; };
	const auto no_miss = [](const PointType &, const BoxPointType &) { return 0.0; };
	map.ApplyFreeEvidence(empty, odom, 1.0, 10.0f, 0.9, 5.0, partial_miss);

	const double invalid_weights[] = {0.0, -0.1, -std::numeric_limits<double>::infinity(),
		std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
		1.000001, 2.0};
	for (double weight : invalid_weights) {
		SCOPED_TRACE(weight);
		const auto invalid = [weight](const PointType &, const BoxPointType &) { return weight; };
		auto stats = map.ApplyFreeEvidence(empty, odom, 2.0, 10.0f, 0.9, 5.0, invalid);
		EXPECT_EQ(stats.misses, 0u);
		EXPECT_EQ(stats.removed, 0u);
		EXPECT_NEAR(map.GetMissScore(target), 0.25, kScoreTolerance);
		ASSERT_TRUE(map.CheckOccupied(target));
	}
	// Invalid evidence at t=2 must not postpone the expiry of valid evidence at t=1.
	auto expired = map.ApplyFreeEvidence(empty, odom, 7.0, 10.0f, 0.9, 5.0, no_miss);
	EXPECT_EQ(expired.expired, 1u);
	EXPECT_NEAR(map.GetMissScore(target), 0.0, kScoreTolerance);
}

TEST(StaleVoxel, InvalidTimeAndClockReset) {
	DMap::gridmap<PointType> map;
	map.SetMapParams(0.2f, Box(-2, -2, -2, 15, 2, 2), 20.0f);
	OdomType odom(Eigen::Matrix3f::Identity());
	PointType target = Point(5.1f, 0.1f, 0.1f);
	auto initial = Points({target});
	map.AddPoints(odom, initial);
	PointVector empty;
	const auto partial_miss = [](const PointType &, const BoxPointType &) { return 0.25; };
	const auto no_miss = [](const PointType &, const BoxPointType &) { return 0.0; };
	map.ApplyFreeEvidence(empty, odom, 1.0, 10.0f, 0.9, 5.0, partial_miss);

	const double invalid_times[] = {std::numeric_limits<double>::quiet_NaN(),
		std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
	for (double scan_time : invalid_times) {
		SCOPED_TRACE(scan_time);
		// Even a current hit must not mutate stale state when scan time is invalid.
		auto stats = map.ApplyFreeEvidence(initial, odom, scan_time, 10.0f, 0.9, 5.0, partial_miss);
		EXPECT_EQ(stats.hits, 0u);
		EXPECT_EQ(stats.misses, 0u);
		EXPECT_EQ(stats.expired, 0u);
		EXPECT_EQ(stats.removed, 0u);
		EXPECT_NEAR(map.GetMissScore(target), 0.25, kScoreTolerance);
	}
	auto at_limit = map.ApplyFreeEvidence(empty, odom, 6.0, 10.0f, 0.9, 5.0, no_miss);
	EXPECT_EQ(at_limit.expired, 0u);
	EXPECT_NEAR(map.GetMissScore(target), 0.25, kScoreTolerance);
	auto after_limit = map.ApplyFreeEvidence(empty, odom, 6.1, 10.0f, 0.9, 5.0, no_miss);
	EXPECT_EQ(after_limit.expired, 1u);
	EXPECT_NEAR(map.GetMissScore(target), 0.0, kScoreTolerance);
	map.ApplyFreeEvidence(empty, odom, 7.0, 10.0f, 0.9, 5.0, partial_miss);
	auto backward = map.ApplyFreeEvidence(empty, odom, 6.5, 10.0f, 0.9, 5.0, no_miss);
	EXPECT_EQ(backward.expired, 1u);
	EXPECT_NEAR(map.GetMissScore(target), 0.0, kScoreTolerance);
	EXPECT_TRUE(map.CheckOccupied(target));
}

TEST(StaleVoxel, ActualDepthRayMustCrossVoxel) {
	DMap::dmap map(0.2f, 1.0f, 0.9f);
	std::vector<double> theta{-180.0, 180.0};
	std::vector<double> phi{-15.5, 15.5};
	std::vector<double> hor{0.2};
	std::vector<double> vert{2.0};
	map.Set_Sensor_Params(0, theta, phi, 20.0f, hor, vert);
	map.Initialize(Box(-2, -3, -1, 12, 3, 2), 5.0f);
	// Previous count-based implementation:
	// map.Set_StaleRemoval(true, 10.0, 0.2, 3, 5.0);
	// EXPECT_EQ(map.GetMissCount(target_pos), 1);
	map.Set_StaleRemoval(true, 10.0, 0.2, 2.5, 5.0);
	OdomType odom(Eigen::Matrix3f::Identity());
	PointType target = Point(5.1f, 0.1f, 0.1f);
	PointType barely_behind = Point(5.3f, 5.3f * 0.1f / 5.1f, 5.3f * 0.1f / 5.1f);
	PointType behind = Point(8.0f, 8.0f * 0.1f / 5.1f, 8.0f * 0.1f / 5.1f);
	PointType occluder = Point(3.0f, 3.0f * 0.1f / 5.1f, 3.0f * 0.1f / 5.1f);
	const Eigen::Vector3d target_pos(target.x, target.y, target.z);

	auto first = Cloud({target});
	map.UpdateMap(odom, first, 0.0);
	ASSERT_TRUE(map.CheckOccupied(target_pos));
	auto inside_margin = Cloud({barely_behind});
	map.UpdateMap(odom, inside_margin, 0.5);
	EXPECT_NEAR(map.GetMissScore(target_pos), 0.0, kScoreTolerance); // Inside the depth margin.

	auto farther = Cloud({behind, behind}); // Two returns in one scan still give one miss.
	map.UpdateMap(odom, farther, 1.0);
	EXPECT_NEAR(map.GetMissScore(target_pos), 1.0, kScoreTolerance);

	auto hidden = Cloud({behind, occluder}); // The nearest actual return must win this pixel.
	map.UpdateMap(odom, hidden, 2.0);
	EXPECT_NEAR(map.GetMissScore(target_pos), 1.0, kScoreTolerance); // Closer return is occlusion.

	auto elsewhere = Cloud({Point(3.0f, 2.0f, 0.0f)});
	map.UpdateMap(odom, elsewhere, 3.0);
	EXPECT_NEAR(map.GetMissScore(target_pos), 1.0, kScoreTolerance); // No depth at the target pixel.

	auto hit = Cloud({target, behind});
	map.UpdateMap(odom, hit, 4.0);
	EXPECT_NEAR(map.GetMissScore(target_pos), 0.0, kScoreTolerance);

	for (int scan = 5; scan <= 7; ++scan) {
		auto farther_again = Cloud({behind});
		map.UpdateMap(odom, farther_again, static_cast<double>(scan));
	}
	EXPECT_FALSE(map.CheckOccupied(target_pos));
}

TEST(StaleVoxel, SameDepthPixelButDifferentRayIsNotAMiss) {
	DMap::dmap map(0.2f, 1.0f, 0.9f);
	std::vector<double> theta{-180.0, 180.0};
	std::vector<double> phi{-15.5, 15.5};
	std::vector<double> hor{0.2};
	std::vector<double> vert{2.0};
	map.Set_Sensor_Params(0, theta, phi, 20.0f, hor, vert);
	map.Initialize(Box(-2, -3, -1, 15, 3, 2), 5.0f);
	map.Set_StaleRemoval(true, 10.0, 0.2, 2.5, 5.0);
	OdomType odom(Eigen::Matrix3f::Identity());
	PointType target = Point(9.1f, 0.1f, 0.1f);
	const Eigen::Vector3d target_pos(target.x, target.y, target.z);
	auto first = Cloud({target});
	map.UpdateMap(odom, first, 0.0);
	ASSERT_TRUE(map.CheckOccupied(target_pos));

	// Both directions fall into the same 2-degree vertical depth pixel, but the
	// second ray passes above the target's 0.20 m voxel at x = 9.1 m.
	PointType above = Point(13.0f, 13.0f * 0.1f / 9.1f, 13.0f * tan(1.5 * M_PI / 180.0));
	Eigen::Vector3f target_ray(target.x, target.y, target.z);
	Eigen::Vector3f above_ray(above.x, above.y, above.z);
	polar3D target_pixel, above_pixel;
	map.euc2polar(target_ray, &target_pixel);
	map.euc2polar(above_ray, &above_pixel);
	ASSERT_EQ(target_pixel.theta, above_pixel.theta);
	ASSERT_EQ(target_pixel.phi, above_pixel.phi);
	for (int scan = 1; scan <= 3; ++scan) {
		auto cloud = Cloud({above});
		map.UpdateMap(odom, cloud, static_cast<double>(scan));
	}
	// Previous count-based implementation: EXPECT_EQ(map.GetMissCount(target_pos), 0);
	EXPECT_NEAR(map.GetMissScore(target_pos), 0.0, kScoreTolerance);
	EXPECT_TRUE(map.CheckOccupied(target_pos));
}

void ConfigureGeometryMap(DMap::dmap &map, double score_threshold) {
	std::vector<double> theta{-180.0, 180.0};
	std::vector<double> phi{-60.0, 60.0};
	std::vector<double> hor{10.0};
	std::vector<double> vert{10.0};
	map.Set_Sensor_Params(0, theta, phi, 20.0f, hor, vert);
	map.Initialize(Box(-2, -6, -2, 12, 12, 12), 5.0f);
	map.Set_StaleRemoval(true, 15.0, 0.2, score_threshold, 5.0);
}

Eigen::Matrix3f GeometryRotation() {
	// The voxel box stays world-aligned while the depth image uses this sensor pose.
	return Eigen::AngleAxisf(23.0f * M_PI / 180.0f, Eigen::Vector3f::UnitZ()).toRotationMatrix();
}

void ExpectRayWeight(const Eigen::Vector3f &origin, PointType target, PointType behind,
					 double expected_weight, double score_threshold) {
	DMap::dmap map(1.0f, 1.0f, 0.9f);
	ConfigureGeometryMap(map, score_threshold);
	OdomType odom(GeometryRotation(), origin.x(), origin.y(), origin.z());
	const Eigen::Vector3d target_pos(target.x, target.y, target.z);
	Eigen::Vector3f local_target = odom.R.transpose() *
		(Eigen::Vector3f(target.x, target.y, target.z) - odom.pos);
	Eigen::Vector3f local_behind = odom.R.transpose() *
		(Eigen::Vector3f(behind.x, behind.y, behind.z) - odom.pos);
	polar3D target_pixel, behind_pixel;
	map.euc2polar(local_target, &target_pixel);
	map.euc2polar(local_behind, &behind_pixel);
	ASSERT_EQ(target_pixel.theta, behind_pixel.theta);
	ASSERT_EQ(target_pixel.phi, behind_pixel.phi);

	auto initial = Cloud({target});
	map.UpdateMap(odom, initial, 0.0);
	ASSERT_TRUE(map.CheckOccupied(target_pos));
	for (int scan = 1; scan <= 2; ++scan) {
		auto farther = Cloud({behind, behind});
		map.UpdateMap(odom, farther, double(scan));
		EXPECT_NEAR(map.GetMissScore(target_pos), expected_weight * scan, kScoreTolerance);
		ASSERT_TRUE(map.CheckOccupied(target_pos));
	}
	// The third scan reaches the selected analytical threshold; geometry tests
	// normally leave a gap, with one explicit full-chord integer-boundary case.
	auto farther = Cloud({behind});
	map.UpdateMap(odom, farther, 3.0);
	EXPECT_FALSE(map.CheckOccupied(target_pos));
	EXPECT_NEAR(map.GetMissScore(target_pos), 0.0, kScoreTolerance);
}

TEST(StaleVoxel, AxisAlignedFullPassHasUnitWeightWithRotatedPose) {
	// World cube [4,5] x [0,1] x [0,1]: chord = L_max = 1 m.
	ExpectRayWeight(Eigen::Vector3f(0.0f, 0.5f, 0.5f),
		Point(4.5f, 0.5f, 0.5f), Point(8.0f, 0.5f, 0.5f), 1.0, 2.5);
}

TEST(StaleVoxel, AxisAlignedFullPassReachesIntegerThresholdOnThirdScan) {
	// Opposite faces on the same axis form a full chord, including after rotation.
	ExpectRayWeight(Eigen::Vector3f(0.0f, 0.5f, 0.5f),
		Point(4.5f, 0.5f, 0.5f), Point(8.0f, 0.5f, 0.5f), 1.0, 3.0);
}

TEST(StaleVoxel, PlanarDiagonalFullPassHasUnitWeightWithRotatedPose) {
	// World cube [4,5] x [4,5] x [0,1]: chord = L_max = sqrt(2) m.
	ExpectRayWeight(Eigen::Vector3f(0.0f, 0.0f, 0.5f),
		Point(4.5f, 4.5f, 0.5f), Point(8.0f, 8.0f, 0.5f), 1.0, 2.5);
}

TEST(StaleVoxel, SpatialDiagonalFullPassHasUnitWeightWithRotatedPose) {
	// World cube [4,5]^3: chord = L_max = sqrt(3) m.
	ExpectRayWeight(Eigen::Vector3f::Zero(),
		Point(4.5f, 4.5f, 4.5f), Point(8.0f, 8.0f, 8.0f), 1.0, 2.5);
}

TEST(StaleVoxel, ClippedRayGetsHalfWeightWithRotatedPose) {
	// In [4,5] x [0,1] x [0,1], y=x-4.5 enters at (4.5,0,0.5)
	// and exits at (5,0.5,0.5): chord = 0.5*sqrt(2), L_max = sqrt(2).
	ExpectRayWeight(Eigen::Vector3f(0.0f, -4.5f, 0.5f),
		Point(4.5f, 0.5f, 0.5f), Point(8.0f, 3.5f, 0.5f), 0.5, 1.2);
}

TEST(StaleVoxel, DMapAcceptsScoreThresholdBelowOne) {
	DMap::dmap map(1.0f, 1.0f, 0.9f);
	ConfigureGeometryMap(map, 0.75);
	OdomType odom(GeometryRotation(), 0.0f, 0.5f, 0.5f);
	const Eigen::Vector3d target_pos(4.5, 0.5, 0.5);
	auto initial = Cloud({Point(4.5f, 0.5f, 0.5f)});
	map.UpdateMap(odom, initial, 0.0);
	ASSERT_TRUE(map.CheckOccupied(target_pos));
	auto farther = Cloud({Point(8.0f, 0.5f, 0.5f)});
	map.UpdateMap(odom, farther, 1.0);
	EXPECT_FALSE(map.CheckOccupied(target_pos));
}

TEST(StaleVoxel, LongRangeDiagonalTiedFacesGiveExactUnitWeight) {
	DMap::dmap map(0.2f, 1.0f, 0.9f);
	std::vector<double> theta{-180.0, 180.0}, phi{-60.0, 60.0};
	std::vector<double> hor{10.0}, vert{10.0};
	map.Set_Sensor_Params(0, theta, phi, 100.0f, hor, vert);
	map.Initialize(Box(-2, -2, -2, 60, 60, 2), 5.0f);
	map.Set_StaleRemoval(true, 80.0, 0.2, 3.0, 5.0);
	OdomType odom(Eigen::Matrix3f::Identity(), 0.0f, 0.0f, 0.05f);
	const Eigen::Vector3d target_pos(40.1f, 40.1f, 0.1f);
	// Keep both rays above the zero-elevation pixel boundary while preserving
	// identical X/Y directions and a complete chord through the target voxel.
	const PointType behind = Point(45.0f, 45.0f, 0.10625f);
	polar3D target_pixel, behind_pixel;
	Eigen::Vector3f target_ray = target_pos.cast<float>() - odom.pos;
	Eigen::Vector3f behind_ray = Eigen::Vector3f(behind.x, behind.y, behind.z) - odom.pos;
	map.euc2polar(target_ray, &target_pixel);
	map.euc2polar(behind_ray, &behind_pixel);
	ASSERT_EQ(target_pixel.theta, behind_pixel.theta);
	ASSERT_EQ(target_pixel.phi, behind_pixel.phi);
	auto initial = Cloud({Point(40.1f, 40.1f, 0.1f)});
	map.UpdateMap(odom, initial, 0.0);
	ASSERT_TRUE(map.CheckOccupied(target_pos));
	// X and Y limit both slab endpoints. Subtracting long ranges must not
	// turn the full chord into a slightly sub-unit weight or delay deletion.
	for (int scan = 1; scan <= 2; ++scan) {
		auto farther = Cloud({behind});
		map.UpdateMap(odom, farther, double(scan));
		EXPECT_DOUBLE_EQ(map.GetMissScore(target_pos), double(scan));
		ASSERT_TRUE(map.CheckOccupied(target_pos));
	}
	auto farther = Cloud({behind});
	map.UpdateMap(odom, farther, 3.0);
	EXPECT_FALSE(map.CheckOccupied(target_pos));
}

} // namespace

int main(int argc, char **argv) {
	::testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}
