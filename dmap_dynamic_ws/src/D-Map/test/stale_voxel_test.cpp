#include <D-Map/D-Map.h>
#include <gtest/gtest.h>

namespace {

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

TEST(StaleVoxel, CountHitGapAndRange) {
	DMap::gridmap<PointType> map;
	map.SetMapParams(0.2f, Box(-2, -2, -2, 15, 2, 2), 20.0f);
	OdomType odom(Eigen::Matrix3f::Identity());
	PointType target = Point(5.1f, 0.1f, 0.1f);
	PointType far = Point(11.1f, 0.1f, 0.1f);
	PointVector initial = Points({target, far});
	map.AddPoints(odom, initial);
	const auto always_miss = [](const PointType &, const BoxPointType &) { return true; };
	const auto no_miss = [](const PointType &, const BoxPointType &) { return false; };
	PointVector empty;

	auto first = map.ApplyFreeEvidence(empty, odom, 1.0, 10.0f, 3, 5.0, always_miss);
	EXPECT_EQ(first.misses, 1u);
	EXPECT_EQ(map.GetMissCount(target), 1);
	EXPECT_EQ(map.GetMissCount(far), 0); // Outside the 10 m deletion-check range.

	map.ApplyFreeEvidence(empty, odom, 2.0, 10.0f, 3, 5.0, no_miss);
	EXPECT_EQ(map.GetMissCount(target), 1); // No evidence keeps the count.

	auto after_gap = map.ApplyFreeEvidence(empty, odom, 8.0, 10.0f, 3, 5.0, no_miss);
	EXPECT_EQ(after_gap.expired, 1u);
	EXPECT_EQ(map.GetMissCount(target), 0); // Timeout applies without a valid depth.
	map.ApplyFreeEvidence(empty, odom, 8.5, 10.0f, 3, 5.0, always_miss);
	EXPECT_EQ(map.GetMissCount(target), 1);

	PointVector hits = Points({target, target});
	auto hit = map.ApplyFreeEvidence(hits, odom, 9.0, 10.0f, 3, 5.0, always_miss);
	EXPECT_EQ(hit.hits, 1u); // Multiple points in the same scan count once.
	EXPECT_EQ(map.GetMissCount(target), 0);

	map.ApplyFreeEvidence(empty, odom, 10.0, 10.0f, 3, 5.0, always_miss);
	map.ApplyFreeEvidence(empty, odom, 11.0, 10.0f, 3, 5.0, always_miss);
	auto third = map.ApplyFreeEvidence(empty, odom, 12.0, 10.0f, 3, 5.0, always_miss);
	EXPECT_EQ(third.removed, 1u);
	EXPECT_FALSE(map.CheckOccupied(target));
	EXPECT_TRUE(map.CheckOccupied(far));
}

TEST(StaleVoxel, ActualDepthRayMustCrossVoxel) {
	DMap::dmap map(0.2f, 1.0f, 0.9f);
	std::vector<double> theta{-180.0, 180.0};
	std::vector<double> phi{-15.5, 15.5};
	std::vector<double> hor{0.2};
	std::vector<double> vert{2.0};
	map.Set_Sensor_Params(0, theta, phi, 20.0f, hor, vert);
	map.Initialize(Box(-2, -3, -1, 12, 3, 2), 5.0f);
	map.Set_StaleRemoval(true, 10.0, 0.2, 3, 5.0);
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
	EXPECT_EQ(map.GetMissCount(target_pos), 0); // Not 0.20 m beyond the voxel's back face.

	auto farther = Cloud({behind, behind}); // Two returns in one scan still give one miss.
	map.UpdateMap(odom, farther, 1.0);
	EXPECT_EQ(map.GetMissCount(target_pos), 1);

	auto hidden = Cloud({occluder});
	map.UpdateMap(odom, hidden, 2.0);
	EXPECT_EQ(map.GetMissCount(target_pos), 1); // Closer return is occlusion.

	auto elsewhere = Cloud({Point(3.0f, 2.0f, 0.0f)});
	map.UpdateMap(odom, elsewhere, 3.0);
	EXPECT_EQ(map.GetMissCount(target_pos), 1); // No depth at the target pixel.

	auto hit = Cloud({target, behind});
	map.UpdateMap(odom, hit, 4.0);
	EXPECT_EQ(map.GetMissCount(target_pos), 0);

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
	map.Set_StaleRemoval(true, 10.0, 0.2, 3, 5.0);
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
	EXPECT_EQ(map.GetMissCount(target_pos), 0);
	EXPECT_TRUE(map.CheckOccupied(target_pos));
}

} // namespace

int main(int argc, char **argv) {
	::testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}
