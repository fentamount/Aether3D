#pragma once
#include <glm/glm.hpp>
#include "aether/geometry/SlotPool.hpp"
#include <cstdint>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>
#include <memory>

namespace aether::geometry {
using Index=std::uint32_t;
struct BMVert; struct BMEdge; struct BMLoop; struct BMFace;
struct BMVert { Index id{}; uint32_t slot{},generation{1}; glm::dvec3 co{}; std::vector<float> weights; std::vector<BMEdge*> diskEdges; std::uint64_t revision{1}; };
struct BMEdge { Index id{}; uint32_t slot{},generation{1}; BMVert* v0{}; BMVert* v1{}; BMLoop* radial{}; std::uint32_t radialCount{}; float crease{},bevelWeight{}; bool seam{}; std::uint64_t revision{1}; };
struct BMLoop { Index id{}; uint32_t slot{},generation{1}; BMVert* vert{}; BMEdge* edge{}; BMFace* face{}; BMLoop* next{}; BMLoop* prev{}; BMLoop* radialNext{}; BMLoop* radialPrev{}; std::vector<glm::dvec2> uv; };
struct BMFace { Index id{}; uint32_t slot{},generation{1}; BMLoop* loop{}; std::uint32_t degree{}; glm::dvec3 normal{}; bool selected{}; std::uint64_t revision{1}; };
struct ValidationReport { bool valid{true}; std::vector<std::string> errors; };
struct TopologyReport { bool is_valid{true}; uint32_t broken_radial_cycles{},broken_disk_cycles{},degenerate_edges{},degenerate_faces{},winding_conflicts{},boundary_edges{},manifold_edges{},non_manifold_edges{},wire_edges{},connected_components{}; };
class BMeshTransaction;
class BMesh {
public:
 explicit BMesh(std::size_t initialBytes=64*1024);
 ~BMesh();
 BMesh(const BMesh&)=delete;
 BMesh& operator=(const BMesh&)=delete;
 BMesh(BMesh&& other) noexcept;
 BMesh& operator=(BMesh&& other) noexcept;
 BMesh clone() const;
 BMVert* addVertex(const glm::dvec3& co); BMFace* addFace(std::span<BMVert* const> vertices);
 bool extrudeFace(BMFace& face,const glm::dvec3& offset,BMFace*& topFace);
 void setVertex(BMVert& v,const glm::dvec3& co); void markFaceDirty(BMFace& f);
 ValidationReport validate(bool requireClosedManifold=false) const;
 TopologyReport validateTopology() const;
 std::vector<BMVert*> vertices()const; std::vector<BMEdge*> edges()const; std::vector<BMFace*> faces()const;
 std::uint64_t revision()const noexcept{return revision_;}
 std::uint64_t topologyRevision()const noexcept{return topologyRevision_;}
 VertHandle handle(const BMVert* p)const noexcept; EdgeHandle handle(const BMEdge* p)const noexcept; FaceHandle handle(const BMFace* p)const noexcept; LoopHandle handle(const BMLoop* p)const noexcept;
 bool isAlive(VertHandle h)const noexcept{return vertPool_.get(h.index,h.generation)!=nullptr;} bool isAlive(EdgeHandle h)const noexcept{return edgePool_.get(h.index,h.generation)!=nullptr;} bool isAlive(FaceHandle h)const noexcept{return facePool_.get(h.index,h.generation)!=nullptr;} bool isAlive(LoopHandle h)const noexcept{return loopPool_.get(h.index,h.generation)!=nullptr;}
 BMVert* resolve(VertHandle h)noexcept{return vertPool_.get(h.index,h.generation);} BMEdge* resolve(EdgeHandle h)noexcept{return edgePool_.get(h.index,h.generation);} const BMEdge* resolve(EdgeHandle h)const noexcept{return edgePool_.get(h.index,h.generation);} BMFace* resolve(FaceHandle h)noexcept{return facePool_.get(h.index,h.generation);} const BMFace* resolve(FaceHandle h)const noexcept{return facePool_.get(h.index,h.generation);} BMLoop* resolve(LoopHandle h)noexcept{return loopPool_.get(h.index,h.generation);} const BMLoop* resolve(LoopHandle h)const noexcept{return loopPool_.get(h.index,h.generation);}
 uint32_t vertexCapacity()const noexcept{return vertPool_.capacity();} uint32_t edgeCapacity()const noexcept{return edgePool_.capacity();} uint32_t loopCapacity()const noexcept{return loopPool_.capacity();} uint32_t faceCapacity()const noexcept{return facePool_.capacity();}
 VertHandle createVertex(const glm::dvec3& p); bool killVertex(VertHandle h);
 EdgeHandle findEdge(VertHandle a,VertHandle b)const; EdgeHandle createEdge(VertHandle a,VertHandle b); bool killEdge(EdgeHandle h);
 FaceHandle createFace(std::span<const VertHandle> vs); bool killFace(FaceHandle h);
 VertHandle splitEdge(EdgeHandle h,float factor); bool collapseOrJoinEdge(EdgeHandle h); bool joinEdgeKillVert(VertHandle h);
 bool flipFaceWinding(FaceHandle h); bool recalcNormalsConsistent();
 // Batch removal: one order-preserving sweep instead of one per element. Stale or
 // repeated handles and still-referenced edges/vertices are skipped and make the call return false.
 bool killFaces(std::span<const FaceHandle> hs); bool killEdges(std::span<const EdgeHandle> hs); bool killVertices(std::span<const VertHandle> hs);
private:
 struct EdgeKey{Index a,b;bool operator==(const EdgeKey&)const=default;}; struct EdgeKeyHash{std::size_t operator()(const EdgeKey& k)const noexcept;};
 SlotPool<BMVert> vertPool_; SlotPool<BMEdge> edgePool_; SlotPool<BMLoop> loopPool_; SlotPool<BMFace> facePool_;
 std::vector<BMVert*> verts_;std::vector<BMEdge*> edges_;std::vector<BMLoop*> loops_;std::vector<BMFace*> faces_;
 std::unordered_map<EdgeKey,BMEdge*,EdgeKeyHash> edgeMap_; Index nextVert_{1},nextEdge_{1},nextLoop_{1},nextFace_{1};std::uint64_t revision_{1}; std::uint64_t topologyRevision_{1};
 BMEdge* findOrCreateEdge(BMVert*a,BMVert*b); void unlinkLoop(BMLoop* l); void refreshLists(); friend class BMeshTransaction;
};
class BMeshTransaction { public: explicit BMeshTransaction(BMesh& mesh); ~BMeshTransaction(); BMeshTransaction(const BMeshTransaction&)=delete; BMeshTransaction& operator=(const BMeshTransaction&)=delete; void commit()noexcept{committed_=true;} void rollback(); private:
 BMesh& mesh_; bool committed_{false};
 SlotPool<BMVert>::Snapshot vertsSnap_; SlotPool<BMEdge>::Snapshot edgesSnap_; SlotPool<BMLoop>::Snapshot loopsSnap_; SlotPool<BMFace>::Snapshot facesSnap_;
 std::vector<BMVert*> verts_; std::vector<BMEdge*> edges_; std::vector<BMLoop*> loops_; std::vector<BMFace*> faces_;
 std::unordered_map<BMesh::EdgeKey,BMEdge*,BMesh::EdgeKeyHash> edgeMap_;
 Index nextVert_{},nextEdge_{},nextLoop_{},nextFace_{}; std::uint64_t revision_{}; std::uint64_t topologyRevision_{};
};
}
