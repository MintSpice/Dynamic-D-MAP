#include "GridMap.h"
#include <tools/tools_kd_hash.hpp>
#include <cmath>
#include <limits>
#include <unordered_set>

namespace DMap {
	template <typename PointType>
	gridmap<PointType>::gridmap() {
		MapParams_SET = false;
	}

	template <typename PointType>
	gridmap<PointType>::gridmap(float res, BoxPointType box) {
		resolution = res;
		BoundingBox = box;
		MapParams_SET = true;
	}

	template <typename PointType>
	gridmap<PointType>::~gridmap() {
		clear();
		printf("[GridMap]: Map Deleted\n");
	}

	template <typename PointType>
	int gridmap<PointType>::size() {
		return map.total_size();
	}

	template <typename PointType>
	void gridmap<PointType>::SetMapParams(float res, BoxPointType box, float range) {
		resolution = res;
		BoundingBox = box;
		MapParams_SET = true;
		for (int i = 0; i < 3; i++) {
			side_L[i] = ceil((box.vertex_max[i] - box.vertex_min[i]) / resolution);
		}
		max_range = range;
		// map.reserve(5e7);
	}

	template <typename PointType>
	BoxPointType gridmap<PointType>::AcquireBox(PointType p) {
		BoxPointType box;
		box.vertex_min[0] = floor((p.x - BoundingBox.vertex_min[0]) / resolution) * resolution + BoundingBox.vertex_min[0];
		box.vertex_min[1] = floor((p.y - BoundingBox.vertex_min[1]) / resolution) * resolution + BoundingBox.vertex_min[1];
		box.vertex_min[2] = floor((p.z - BoundingBox.vertex_min[2]) / resolution) * resolution + BoundingBox.vertex_min[2];
		for (int i = 0; i < 3; i++)
			box.vertex_max[i] = box.vertex_min[i] + resolution;
		return box;
	}

	template <typename PointType>
	PointType gridmap<PointType>::AcquireCenter(PointType p) {
		PointType center;
		center.x = floor((p.x - BoundingBox.vertex_min[0]) / resolution) * resolution + BoundingBox.vertex_min[0] + resolution / 2.0;
		center.y = floor((p.y - BoundingBox.vertex_min[1]) / resolution) * resolution + BoundingBox.vertex_min[1] + resolution / 2.0;
		center.z = floor((p.z - BoundingBox.vertex_min[2]) / resolution) * resolution + BoundingBox.vertex_min[2] + resolution / 2.0;
		return center;
	}

	template <typename PointType>
	bool gridmap<PointType>::InsideBox(PointType p) {
		if (p.x < BoundingBox.vertex_min[0] + EPSS || p.x > BoundingBox.vertex_max[0] - EPSS)
			return false;
		if (p.y < BoundingBox.vertex_min[1] + EPSS || p.y > BoundingBox.vertex_max[1] - EPSS)
			return false;
		if (p.z < BoundingBox.vertex_min[2] + EPSS || p.z > BoundingBox.vertex_max[2] - EPSS)
			return false;
		return true;
	}

	template <typename PointType>
	void gridmap<PointType>::AddPoints(OdomType odom, PointVector &points) {
		assert(MapParams_SET && "GridMap Params Unset");
		size_t i;
		float cur_dist, new_dist;
		for (i = 0; i < points.size(); i++) {
			if (!InsideBox(points[i]))
				continue;
			Vector3f p(points[i].x, points[i].y, points[i].z);
			if ((p - odom.pos).norm() > max_range)
				continue;
			PointType center = AcquireCenter(points[i]);
			if (map.if_exist(center.x, center.y, center.z)) {
				PointType *cur_p = map.get_data(center.x, center.y, center.z);
				cur_dist = CalcDist(*cur_p, center);
				new_dist = CalcDist(points[i], center);
				if (new_dist < cur_dist) {
					*cur_p = points[i];
				}
			} else {
				map.insert(center.x, center.y, center.z, points[i]);
			}
		}
	}

	template <typename PointType>
	typename gridmap<PointType>::FreeEvidenceStats gridmap<PointType>::ApplyFreeEvidence(
		const PointVector &current_points, const OdomType &odom, double scan_time,
		float check_range, double score_threshold, double reset_seconds, const MissEvaluator &is_miss) {
		FreeEvidenceStats stats;
		// Previous count-based threshold guard: miss_threshold < 1.
		if (!MapParams_SET || !std::isfinite(scan_time) ||
			!std::isfinite(score_threshold) || score_threshold <= 0.0 ||
			!std::isfinite(check_range) || check_range <= 0.0f ||
			!std::isfinite(reset_seconds) || reset_seconds < 0.0) {
			stats.pending = miss_states.total_size();
			return stats;
		}
		// A timeout overrides an otherwise unchanged count on an unobserved scan.
		for (auto it = miss_states.m_map_3d_hash_map.begin(); it != miss_states.m_map_3d_hash_map.end();) {
			if (scan_time < it->second.last_valid_time ||
				scan_time - it->second.last_valid_time > reset_seconds) {
				it = miss_states.m_map_3d_hash_map.erase(it);
				stats.expired++;
			} else {
				++it;
			}
		}

		// Each occupied voxel can receive at most one hit or miss per scan.
		std::unordered_set<Hash_3D_key> hit_keys;
		hit_keys.reserve(current_points.size());
		for (const auto &point : current_points) {
			if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
				continue;
			if (!InsideBox(point))
				continue;
			Vector3f p(point.x, point.y, point.z);
			if ((p - odom.pos).norm() > max_range)
				continue;
			PointType center = AcquireCenter(point);
			hit_keys.emplace(center.x * map.N, center.y * map.N, center.z * map.N);
		}
		for (const auto &key : hit_keys) {
			if (map.m_map_3d_hash_map.find(key) != map.m_map_3d_hash_map.end()) {
				stats.hits++;
				miss_states.m_map_3d_hash_map.erase(key);
			}
		}

		const float check_range_sq = check_range * check_range;
		for (auto it = map.m_map_3d_hash_map.begin(); it != map.m_map_3d_hash_map.end();) {
			if (hit_keys.find(it->first) != hit_keys.end()) {
				++it;
				continue;
			}
			PointType center = AcquireCenter(it->second);
			Vector3f delta(center.x - odom.pos.x(), center.y - odom.pos.y(), center.z - odom.pos.z());
			if (delta.squaredNorm() > check_range_sq) {
				++it;
				continue;
			}
			stats.candidates++;
			BoxPointType box = AcquireBox(it->second);
			// Previous count-based implementation: if (!is_miss(center, box)) ...
			const double weight = is_miss(center, box);
			if (!std::isfinite(weight) || weight <= 0.0 || weight > 1.0) {
				++it;
				continue;
			}
			stats.misses++;
			MissState *state = miss_states.get_data(center.x, center.y, center.z);
			if (!state) {
				miss_states.insert(center.x, center.y, center.z, MissState{});
				state = miss_states.get_data(center.x, center.y, center.z);
			}
			// Previous count-based implementation:
			// state->count++;
			// if (state->count >= miss_threshold) { ... remove occupied voxel ... }
			state->score += weight;
			state->last_valid_time = scan_time;
			// Allow only double-roundoff at the boundary (e.g. ten weights of 0.1).
			const double roundoff = 8.0 * std::numeric_limits<double>::epsilon() *
				std::max(state->score, score_threshold);
			if (state->score >= score_threshold || score_threshold - state->score <= roundoff) {
				miss_states.erase_data(center.x, center.y, center.z);
				it = map.m_map_3d_hash_map.erase(it);
				stats.removed++;
			} else {
				++it;
			}
		}
		stats.pending = miss_states.total_size();
		return stats;
	}

	template <typename PointType>
	// Previous count-based API: int gridmap<PointType>::GetMissCount(PointType point).
	double gridmap<PointType>::GetMissScore(PointType point) {
		if (!InsideBox(point))
			return 0;
		PointType center = AcquireCenter(point);
		MissState *state = miss_states.get_data(center.x, center.y, center.z);
		// Previous count-based implementation: return state ? state->count : 0;
		return state ? state->score : 0.0;
	}

	template <typename PointType>
	void gridmap<PointType>::AddPoints(PointVector &points) {
		assert(MapParams_SET && "GridMap Params Unset");
		size_t i;
		float cur_dist, new_dist;
		for (i = 0; i < points.size(); i++) {
			if (!InsideBox(points[i]))
				continue;
			PointType center = AcquireCenter(points[i]);
			if (map.if_exist(center.x, center.y, center.z)) {
				PointType *cur_p = map.get_data(center.x, center.y, center.z);
				cur_dist = CalcDist(*cur_p, center);
				new_dist = CalcDist(points[i], center);
				if (new_dist < cur_dist) {
					*cur_p = points[i];
				}
			} else {
				map.insert(center.x, center.y, center.z, points[i]);
			}
		}
	}

	template <typename PointType>
	float gridmap<PointType>::CalcDist(PointType p1, PointType p2) {
		return ((p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y) + (p1.z - p2.z) * (p1.z - p2.z));
	}

	template <typename PointType>
	void gridmap<PointType>::RetrievePoints(PointVector &points) {
		std::vector<PointType> tmp;
		map.all_data(tmp);
		points.clear();
		points.resize(tmp.size());
		for (size_t i = 0; i < points.size(); i++)
			points[i] = tmp[i];
	}

	template <typename PointType>
	void gridmap<PointType>::RetrievePointCenters(PointVector &points) {
		std::vector<PointType> tmp;
		map.all_data(tmp);
		points.clear();
		points.resize(tmp.size());
		for (size_t i = 0; i < points.size(); i++)
			points[i] = AcquireCenter(tmp[i]);
	}

	template <typename PointType>
	void gridmap<PointType>::OutputMap(FILE *fp) {
		std::vector<PointType> tmp;
		map.all_data(tmp);
		for (size_t i = 0; i < tmp.size(); i++) {
			fprintf(fp, "%0.6f,%0.6f,%0.6f\n", tmp[i].x, tmp[i].y, tmp[i].z);
		}
	}

	template <typename PointType>
	bool gridmap<PointType>::CheckOccupied(PointType point) {
		if (!InsideBox(point))
			return false;
		PointType center = AcquireCenter(point);
		return (map.if_exist(center.x, center.y, center.z));
	}

	template <typename PointType>
	void gridmap<PointType>::SlideMap(BoxPointType new_bbx) {
		map.erase_data_out_of_range(new_bbx.vertex_min[0], new_bbx.vertex_max[0], new_bbx.vertex_min[1], new_bbx.vertex_max[1], new_bbx.vertex_min[2], new_bbx.vertex_max[2]);
		miss_states.erase_data_out_of_range(new_bbx.vertex_min[0], new_bbx.vertex_max[0], new_bbx.vertex_min[1], new_bbx.vertex_max[1], new_bbx.vertex_min[2], new_bbx.vertex_max[2]);
		BoundingBox = new_bbx;
		// }
	}

	template <typename PointType>
	void gridmap<PointType>::clear() {
		map.clear();
		miss_states.clear();
	}

	template <typename PointType>
	size_t gridmap<PointType>::GetMemory() {
		return (map.get_memory() + miss_states.get_memory() + sizeof(*this));
	}

	template <typename PointType>
	double gridmap<PointType>::GetMemKB() {
		return double(GetMemory()) / 1024.0;
	}

	template <typename PointType>
	double gridmap<PointType>::GetMemMB() {
		return double(GetMemory()) / 1024.0 / 1024.0;
	}

	template <typename PointType>
	double gridmap<PointType>::GetMemGB() {
		return double(GetMemory()) / 1024.0 / 1024.0 / 1024.0;
	}

} // namespace DMap

template class DMap::gridmap<PointType>;
