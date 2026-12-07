#include <D-Map/lib_common.h>
#include <tools/tools_kd_hash.hpp>
#include <functional>

namespace DMap {
	template <typename PointType>

	class gridmap {
	public:
		using PointVector = vector<PointType, Eigen::aligned_allocator<PointType>>;

	private:
		BoxPointType BoundingBox;
		// BoxPointType ActualBox;
		float resolution;
		float max_range;
		bool MapParams_SET = false;
		Hash_map_3d<float, PointType> map;
		struct MissState {
			// Previous count-based implementation: int count = 0;
			double score = 0.0;
			double last_valid_time = 0.0;
		};
		Hash_map_3d<float, MissState> miss_states;
		int len_low[3], len_high;
		int size_low, size_high;
		int active_cnt = 0;

		float CalcDist(PointType p1, PointType p2);
		bool InsideBox(PointType p);
		BoxPointType AcquireBox(PointType p);
		PointType AcquireCenter(PointType p);

		float l_hit;

		int side_L[3];

	public:
		struct FreeEvidenceStats {
			size_t candidates = 0;
			size_t hits = 0;
			size_t misses = 0;
			size_t expired = 0;
			size_t removed = 0;
			size_t pending = 0;
		};
		// Previous count-based implementation:
		// using MissEvaluator = std::function<bool(const PointType &, const BoxPointType &)>;
		// Return 0 for no free evidence, or a ray-length weight in (0, 1].
		using MissEvaluator = std::function<double(const PointType &, const BoxPointType &)>;

		gridmap();
		gridmap(float res, BoxPointType box);
		~gridmap();
		int size();
		void SetMapParams(float res, BoxPointType box, float range = INFINITY);
		void AddPoints(PointVector &points);
		void AddPoints(OdomType odom, PointVector &points);
		FreeEvidenceStats ApplyFreeEvidence(const PointVector &current_points, const OdomType &odom,
											  double scan_time, float check_range, double score_threshold,
											  double reset_seconds, const MissEvaluator &is_miss);
		// Previous count-based API: int GetMissCount(PointType point);
		double GetMissScore(PointType point);
		void RetrievePoints(PointVector &points);
		void RetrievePointCenters(PointVector &points);
		void SlideMap(BoxPointType new_bbx);

		bool CheckOccupied(PointType point);
		void OutputMap(FILE *fp);
		void clear();
		double GetMemGB();
		double GetMemMB();
		double GetMemKB();
		size_t GetMemory();
	};
} // namespace DMap
