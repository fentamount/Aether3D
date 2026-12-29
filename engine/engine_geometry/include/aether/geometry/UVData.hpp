#pragma once
#include <glm/glm.hpp>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>
namespace aether::geometry {
struct UVLayer { std::string name; std::unordered_map<std::uint32_t,glm::dvec2> loopUV; };
struct UVPackingOptions { double margin{0.02}; bool rotateIslands{true}; };
// UV data is stored per loop, not per vertex, so seams can split UV coordinates.
struct UVSeamSet { std::vector<std::uint32_t> edgeIds; };
}
