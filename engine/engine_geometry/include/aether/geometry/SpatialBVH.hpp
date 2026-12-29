#pragma once
#include "BMesh.hpp"
#include <cstdint>
#include <vector>
namespace aether::geometry {
struct Triangle { glm::dvec3 a,b,c; std::uint32_t sourceFace{}; };
struct RayHit { bool hit{}; double distance{}; glm::dvec3 position{}; std::uint32_t triangle{}; };
class TriangleBVH {
public:
 void build(std::vector<Triangle> triangles);
 RayHit intersect(const glm::dvec3& origin,const glm::dvec3& direction,double maxDistance=1e30) const;
 std::size_t triangleCount()const noexcept{return triangles_.size();}
private:
 struct Node{glm::dvec3 lo{},hi{};std::uint32_t begin{},count{},left{},right{};bool leaf{};};
 std::vector<Triangle> triangles_;std::vector<Node> nodes_;
 std::uint32_t buildNode(std::uint32_t begin,std::uint32_t end);
};
}
