#include <iostream>
#include <vector>
#include <random>
#include <chrono>
#include <cstdint>
#include <numeric>
#include <cmath>
#include <algorithm>
#include <sstream>
#include <Windows.h>

////////// 필요한 것들 ///////////////////////////////////////////////////////////////

using Clock = std::chrono::high_resolution_clock;
using TimePoint = std::chrono::time_point<Clock>;

struct Vector3
{
	float x;
	float y;
	float z;

	static Vector3 Min(const Vector3& a, const Vector3& b)
	{
		return { std::min<float>(a.x, b.x), std::min<float>(a.y, b.y), std::min<float>(a.z, b.z) };
	}

	static Vector3 Max(const Vector3& a, const Vector3& b)
	{
		return { std::max<float>(a.x, b.x), std::max<float>(a.y, b.y), std::max<float>(a.z, b.z) };
	}
};

struct AABB
{
	Vector3 center{};
	Vector3 extents{};

	Vector3 Min() const
	{
		return { center.x - extents.x, center.y - extents.y, center.z - extents.z };
	}

	Vector3 Max() const
	{
		return { center.x + extents.x, center.y + extents.y, center.z + extents.z };
	}

	static AABB MakeWithMinMax(const Vector3& min, const Vector3& max)
	{
		Vector3 extents{ (max.x - min.x) / 2, (max.y - min.y) / 2, (max.z - min.z) / 2 };
		Vector3 center{ min.x + extents.x, min.y + extents.y, min.z + extents.z };

		return { center, extents };
	}

	static bool IsIntersect(const AABB& a, const AABB& b)
	{
		return !(a.center.x + a.extents.x < b.center.x - b.extents.x ||
			a.center.y + a.extents.y < b.center.y - b.extents.y ||
			a.center.z + a.extents.z < b.center.z - b.extents.z ||
			a.center.x - a.extents.x > b.center.x + b.extents.x ||
			a.center.y - a.extents.y > b.center.y + b.extents.y ||
			a.center.z - a.extents.z > b.center.z + b.extents.z);
	}
};

std::mt19937 g_gen{ std::random_device{}() };

TimePoint g_lastTimestamp = Clock::now();
TimePoint g_previousTime = Clock::now();
TimePoint g_currentTime = Clock::now();

float g_deltaTime = 0.0f;
int g_frameCount = 0;
int g_lastFPS = 1;

float RandomFloat(float min, float max)
{
	return std::uniform_real_distribution<float>(min, max)(g_gen);
}

void UpdateDeltaTime()
{
	g_currentTime = Clock::now();

	std::chrono::duration<float> duration(g_currentTime - g_previousTime);

	g_deltaTime = duration.count();

	g_previousTime = g_currentTime;
}

bool UpdateFPS()
{
	++g_frameCount;

	if (std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - g_lastTimestamp).count() >= 1000)
	{
		g_lastTimestamp = g_lastTimestamp + std::chrono::milliseconds(1000);

		g_lastFPS = g_frameCount;

		g_frameCount = 0;

		return true;
	}

	return false;
}

////////////////////////////////////////////////////////////////////////////////////////

///////// BVH /////////

struct BVHNode
{
	AABB bounds;
	std::uint32_t left;
	std::uint32_t right;
	std::uint32_t firstObject;
	std::uint32_t objectCount;

	bool IsLeaf() const
	{
		return objectCount != 0;
	}
};

enum class Axis
{
	NONE, X, Y, Z
};

enum class Way
{
	NONE, LEFT, RIGHT
};

struct CachedData
{
	Axis sortedAxis = Axis::NONE;
	Way recursionWay = Way::NONE;
	Vector3 centerMinMax;
	Vector3 minMax;
};

std::vector<BVHNode> g_nodes;
std::vector<std::uint32_t> g_objectIndices;
std::vector<AABB> g_objectAABBs;

constexpr std::uint32_t NUM_BOUNDS = 1000000;
constexpr std::uint32_t LEAF_LIMITS = 2;

std::uint32_t MakeBVH(std::uint32_t begin, std::uint32_t end, const CachedData& cachedData)
{
	Vector3 centerMin{ INFINITY, INFINITY, INFINITY };
	Vector3 centerMax{ -INFINITY, -INFINITY, -INFINITY };
	Vector3 min{ INFINITY, INFINITY, INFINITY };
	Vector3 max{ -INFINITY, -INFINITY, -INFINITY };

	// 재귀 방향에 따라서 min, max 다시 안 구해도 됨 -->> todo: 오류임 수정해야됨
	switch (cachedData.recursionWay)
	{
	case Way::NONE:
		for (std::uint32_t i = begin; i < end; ++i)
		{
			const auto& bounds = g_objectAABBs[g_objectIndices[i]];
			centerMin = Vector3::Min(centerMin, bounds.center);
			centerMax = Vector3::Max(centerMax, bounds.center);
			min = Vector3::Min(min, bounds.Min());
			max = Vector3::Max(max, bounds.Max());
		}
		break;

	case Way::RIGHT:
		centerMax = cachedData.centerMinMax;
		max = cachedData.minMax;

		for (std::uint32_t i = begin; i < end; ++i)
		{
			const auto& bounds = g_objectAABBs[g_objectIndices[i]];
			centerMin = Vector3::Min(centerMin, bounds.center);
			min = Vector3::Min(min, bounds.Min());
		}
		break;

	case Way::LEFT:
		centerMin = cachedData.centerMinMax;
		min = cachedData.minMax;

		for (std::uint32_t i = begin; i < end; ++i)
		{
			const auto& bounds = g_objectAABBs[g_objectIndices[i]];
			centerMax = Vector3::Max(centerMax, bounds.center);
			max = Vector3::Max(max, bounds.Max());
		}
		break;
	}

	if (end - begin <= LEAF_LIMITS)
	{
		g_nodes.push_back({ AABB::MakeWithMinMax(min, max), 0, 0, begin, end - begin });

		return static_cast<std::uint32_t>(g_nodes.size() - 1);
	}

	std::uint32_t currentNodeIndex = static_cast<std::uint32_t>(g_nodes.size());
	g_nodes.push_back({ AABB::MakeWithMinMax(min, max), 0, 0, 0, 0 });

	float lengthX = centerMax.x - centerMin.x;
	float lengthY = centerMax.y - centerMin.y;
	float lengthZ = centerMax.z - centerMin.z;

	Axis sortAxis = Axis::NONE;

	if (lengthX > lengthY && lengthX > lengthZ)
	{
		sortAxis = Axis::X;
	}
	else if (lengthY > lengthX && lengthY > lengthZ)
	{
		sortAxis = Axis::Y;
	}
	else
	{
		sortAxis = Axis::Z;
	}

	// 부모의 긴 축이랑 같다면 정렬 안해도 됨
	if (cachedData.sortedAxis != sortAxis)
	{
		switch (sortAxis)
		{
		case Axis::X:
			std::sort(g_objectIndices.begin() + begin, g_objectIndices.begin() + end,
				[](auto a, auto b)
				{
					return g_objectAABBs[a].center.x < g_objectAABBs[b].center.x;
				}
			);
			break;

		case Axis::Y:
			std::sort(g_objectIndices.begin() + begin, g_objectIndices.begin() + end,
				[](auto a, auto b)
				{
					return g_objectAABBs[a].center.y < g_objectAABBs[b].center.y;
				}
			);
			break;

		case Axis::Z:
			std::sort(g_objectIndices.begin() + begin, g_objectIndices.begin() + end,
				[](auto a, auto b)
				{
					return g_objectAABBs[a].center.z < g_objectAABBs[b].center.z;
				}
			);
			break;
		}
	}

	std::uint32_t mid = begin + (end - begin) / 2;

	std::uint32_t leftIndex = MakeBVH(begin, mid, { sortAxis, Way::LEFT, centerMin, min });
	std::uint32_t rightIndex = MakeBVH(mid, end, { sortAxis, Way::RIGHT, centerMax, max });

	g_nodes[currentNodeIndex].left = leftIndex;
	g_nodes[currentNodeIndex].right = rightIndex;

	return currentNodeIndex;
}

void FrustumCullBVH(std::uint32_t index, const AABB& frustum, std::vector<std::uint32_t>& outVisible)
{
	const auto& node = g_nodes[index];

	if (!AABB::IsIntersect(frustum, node.bounds))
	{
		return;
	}

	if (node.IsLeaf())
	{
		for (std::uint32_t i = 0; i < node.objectCount; ++i)
		{
			if (AABB::IsIntersect(frustum, g_objectAABBs[g_objectIndices[node.firstObject + i]]))
			{
				outVisible.push_back(g_objectIndices[node.firstObject + i]);
			}
		}
	}
	else
	{
		FrustumCullBVH(node.left, frustum, outVisible);
		FrustumCullBVH(node.right, frustum, outVisible);
	}
}

void FrustumCullBruteForce(const AABB& frustum, std::vector<std::uint32_t>& outVisible)
{
	for (std::uint32_t i = 0; i < NUM_BOUNDS; ++i)
	{
		if (AABB::IsIntersect(frustum, g_objectAABBs[i]))
		{
			outVisible.push_back(i);
		}
	}
}

void SimulateDrawCall()
{
	static int buffer[8];
	for (int i = 0; i < 8; ++i) {
		buffer[i] = i * 123 + rand();
	}
}

int main()
{
	std::cout << "초기화 중...";

	g_objectAABBs.reserve(NUM_BOUNDS);
	g_objectIndices.resize(NUM_BOUNDS);
	std::iota(g_objectIndices.begin(), g_objectIndices.end(), 0);
	g_nodes.reserve(NUM_BOUNDS * 2 - 1);

	// 원근 투영은 평면 6개 만들어서 AABB의 꼭짓점중 하나라도 안쪽인지 확인
	// 근데 직교 투영이라고 가정하고 그냥 AABB 충돌 확인
	float frustumSize = 50.0f;
	AABB frustum{ { 0.0f, 0.0f, 0.0f }, { frustumSize, frustumSize, frustumSize } };
	
	for (std::uint32_t i = 0; i < NUM_BOUNDS; ++i)
	{
		g_objectAABBs.push_back(
			{
				{ // center
					RandomFloat(-1000.0f, 1000.0f),
					RandomFloat(-1000.0f, 1000.0f),
					RandomFloat(-1000.0f, 1000.0f)
				},
				{ // extents(size 1 ~ 3)
					RandomFloat(0.5f, 1.5f),
					RandomFloat(0.5f, 1.5f),
					RandomFloat(0.5f, 1.5f)
				}
			}
		);
	}

	MakeBVH(0, NUM_BOUNDS, {});

	bool useBVH = false;
	std::uint64_t totalProcessTime = 0;
	std::vector<std::uint32_t> visible;
	visible.reserve(NUM_BOUNDS);

	auto renderInfo = [&](bool changingFrustum)
		{
			system("cls");

			std::ostringstream oss;

			oss << "AABB 개수: " << NUM_BOUNDS << '\n';
			oss << "컬링 옵션: " << (useBVH ? "BVH" : "Brute-Force") << '\n';
			if (changingFrustum)
			{
				oss << "FPS: --" << '\n';
				oss << "프레임 당 컬링에 걸린 시간 평균: " << "--μs" << '\n';
			}
			else
			{
				oss << "FPS: " << g_lastFPS << '\n';
				oss << "프레임 당 컬링에 걸린 시간 평균: " << totalProcessTime / g_lastFPS << "μs" << '\n';
			}
			oss << "보이는 AABB 개수: " << visible.size() << '\n';
			oss << "절두체 크기: " << frustumSize << '\n';

			oss << '\n';
			oss << '\n';

			oss << "BVH 사용하기 \t\t1" << '\n';
			oss << "Brute-Force 사용하기 \t2" << '\n';
			oss << "절두체 크기 줄이기 \t3" << '\n';
			oss << "절두체 크기 늘리기 \t4" << '\n';
			oss << "종료하기 \t\tEsc" << '\n';

			std::cout << oss.str();
		};

	while (true)
	{
		UpdateDeltaTime();

		if (GetAsyncKeyState('1') & 0x8000)
		{
			useBVH = true;
		}
		else if (GetAsyncKeyState('2') & 0x8000)
		{
			useBVH = false;
		}
		else if (GetAsyncKeyState('4') & 0x8000)
		{
			frustumSize += 50.0f * g_deltaTime;

			frustum = { { 0.0f, 0.0f, 0.0f }, { frustumSize, frustumSize, frustumSize } };
			renderInfo(true);
		}
		else if (GetAsyncKeyState('3') & 0x8000)
		{
			frustumSize -= 50.0f * g_deltaTime;

			if (frustumSize < 10.0f)
			{
				frustumSize = 10.0f;
			}

			frustum = { { 0.0f, 0.0f, 0.0f }, { frustumSize, frustumSize, frustumSize } };
			renderInfo(true);
		}
		else if (GetAsyncKeyState(VK_ESCAPE) & 0x8000)
		{
			break;
		}

		visible.clear();

		auto startTime = Clock::now();
		if (useBVH)
		{
			FrustumCullBVH(0, frustum, visible);
		}
		else
		{
			FrustumCullBruteForce(frustum, visible);
		}
		auto endTime = Clock::now();

		totalProcessTime += std::chrono::duration_cast<std::chrono::microseconds>(endTime - startTime).count();

		if (UpdateFPS())
		{
			renderInfo(false);

			totalProcessTime = 0;
		}
		
		//for (auto& aabb : visible)
		//{
		//	SimulateDrawCall();
		//}
	}
}