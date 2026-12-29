#include "aether/geometry/BMesh.hpp"
#include "aether/geometry/Triangulation.hpp"
#include "aether/geometry/ModelingOps.hpp"
#include "aether/geometry/SpatialBVH.hpp"
#include <gtest/gtest.h>
using namespace aether::geometry;
TEST(BMesh, BuildsRadialCyclesForQuad){BMesh m;auto*a=m.addVertex({0,0,0});auto*b=m.addVertex({1,0,0});auto*c=m.addVertex({1,1,0});auto*d=m.addVertex({0,1,0});BMVert* v[]={a,b,c,d};m.addFace(v);EXPECT_TRUE(m.validate(false).valid);EXPECT_EQ(m.edges().size(),4u);}
TEST(BMesh, ExtrudeFaceCreatesClosedPrism){BMesh m;auto*a=m.addVertex({0,0,0});auto*b=m.addVertex({1,0,0});auto*c=m.addVertex({1,1,0});auto*d=m.addVertex({0,1,0});BMVert* v[]={a,b,c,d};auto*f=m.addFace(v);BMFace* top=nullptr;ASSERT_TRUE(m.extrudeFace(*f,{0,0,1},top));ASSERT_NE(top,nullptr);auto r=m.validate(true);EXPECT_TRUE(r.valid) << (r.errors.empty()?"":r.errors.front());}
TEST(Triangulation, EarClipsPentagon){BMesh m;auto*a=m.addVertex({0,0,0});auto*b=m.addVertex({2,0,0});auto*c=m.addVertex({3,1,0});auto*d=m.addVertex({1.5,2,0});auto*e=m.addVertex({0,1,0});BMVert* v[]={a,b,c,d,e};auto*f=m.addFace(v);std::vector<std::array<BMVert*,3>> t;EXPECT_TRUE(triangulateFaceEarClip(*f,t));EXPECT_EQ(t.size(),3u);}
TEST(DirtyCache, RebuildsAfterVertexEdit){BMesh m;auto*a=m.addVertex({0,0,0});auto*b=m.addVertex({1,0,0});auto*c=m.addVertex({0,1,0});BMVert* v[]={a,b,c};m.addFace(v);DirtyMeshCache cache;EXPECT_EQ(cache.update(m).indices.size(),3u);m.setVertex(*c,{0,2,0});EXPECT_EQ(cache.update(m).indices.size(),3u);}
TEST(BevelOptions, RejectsInvalidSegments){EXPECT_FALSE(validateBevelParameters({0.1,0,0.5,true}).success);}
TEST(BVH, RayHitsTriangle){TriangleBVH b;b.build({Triangle{{-1,-1,0},{1,-1,0},{0,1,0},7}});auto h=b.intersect({0,0,2},{0,0,-1});EXPECT_TRUE(h.hit);EXPECT_NEAR(h.distance,2.0,1e-9);}

TEST(PoolAllocator, RecyclesSlotsWithoutGrowthAndRejectsStaleHandles){
 BMesh m; auto stale=m.createVertex({0,0,0}); ASSERT_TRUE(m.isAlive(stale)); EXPECT_TRUE(m.killVertex(stale));
 for(int i=0;i<10000;++i){auto a=m.createVertex({double(i),0,0}),b=m.createVertex({double(i)+1,0,0}),c=m.createVertex({double(i),1,0});VertHandle tri[]={a,b,c};auto f=m.createFace(tri);ASSERT_TRUE(m.isAlive(f));std::vector<EdgeHandle> edges;for(auto*e:m.edges())edges.push_back(m.handle(e));EXPECT_TRUE(m.killFace(f));for(auto e:edges)if(m.isAlive(e))EXPECT_TRUE(m.killEdge(e));EXPECT_TRUE(m.killVertex(a));EXPECT_TRUE(m.killVertex(b));EXPECT_TRUE(m.killVertex(c));}
 EXPECT_EQ(m.vertexCapacity(),256u);EXPECT_EQ(m.edgeCapacity(),256u);EXPECT_EQ(m.loopCapacity(),256u);EXPECT_EQ(m.faceCapacity(),256u);EXPECT_FALSE(m.isAlive(stale)); auto fresh=m.createVertex({1,2,3});EXPECT_TRUE(m.isAlive(fresh));EXPECT_NE(fresh.generation,stale.generation);
}
TEST(EulerOps, SplitEdgePreservesManifoldAndInterpolatesUV){
 BMesh m;auto*a=m.addVertex({0,0,0});auto*b=m.addVertex({1,0,0});auto*c=m.addVertex({1,1,0});auto*d=m.addVertex({0,1,0});BMVert*vs[]={a,b,c,d};auto*f=m.addFace(vs);auto*l=f->loop;for(int i=0;i<4;++i,l=l->next)l->uv={{double(i),double(i*2)}};
 auto eh=m.findEdge(m.handle(a),m.handle(b));auto nh=m.splitEdge(eh,.25f);ASSERT_TRUE(m.isAlive(nh));auto*n=m.resolve(nh);EXPECT_NEAR(n->co.x,.25,1e-9);EXPECT_EQ(n->weights.size(),0u);auto report=m.validateTopology();EXPECT_EQ(report.winding_conflicts,0u);EXPECT_EQ(report.broken_radial_cycles,0u);EXPECT_EQ(report.degenerate_faces,0u);
 bool found=false;for(auto*face:m.faces()){auto*loop=face->loop;for(uint32_t i=0;i<face->degree;++i,loop=loop->next)if(loop->vert==n){found=true;if(!loop->uv.empty())EXPECT_NEAR(loop->uv[0].x,.25,1e-9);}}EXPECT_TRUE(found);
}
TEST(TopologyV2, DetectsWindingConflictAndFixesWithRecalcNormals){
 BMesh m;auto*a=m.addVertex({0,0,0});auto*b=m.addVertex({1,0,0});auto*c=m.addVertex({2,0,0});auto*d=m.addVertex({0,1,0});auto*e=m.addVertex({1,1,0});auto*f=m.addVertex({2,1,0});BMVert*l[]={a,b,e,d};BMVert*r[]={b,c,f,e};m.addFace(l);auto*rf=m.addFace(r);m.flipFaceWinding(m.handle(rf));EXPECT_EQ(m.validateTopology().winding_conflicts,1u);m.recalcNormalsConsistent();EXPECT_EQ(m.validateTopology().winding_conflicts,0u);
}
TEST(TopologyV2, ClassifiesBoundaryManifoldAndNonManifoldEdges){
 BMesh open;auto*a=open.addVertex({0,0,0});auto*b=open.addVertex({1,0,0});auto*c=open.addVertex({1,1,0});auto*d=open.addVertex({0,1,0});BMVert*q[]={a,b,c,d};open.addFace(q);EXPECT_EQ(open.validateTopology().boundary_edges,4u);
 BMesh cube;auto*v0=cube.addVertex({0,0,0});auto*v1=cube.addVertex({1,0,0});auto*v2=cube.addVertex({1,1,0});auto*v3=cube.addVertex({0,1,0});auto*v4=cube.addVertex({0,0,1});auto*v5=cube.addVertex({1,0,1});auto*v6=cube.addVertex({1,1,1});auto*v7=cube.addVertex({0,1,1});BMVert*f0[]={v0,v1,v2,v3};BMVert*f1[]={v4,v7,v6,v5};BMVert*f2[]={v0,v4,v5,v1};BMVert*f3[]={v1,v5,v6,v2};BMVert*f4[]={v2,v6,v7,v3};BMVert*f5[]={v3,v7,v4,v0};cube.addFace(f0);cube.addFace(f1);cube.addFace(f2);cube.addFace(f3);cube.addFace(f4);cube.addFace(f5);EXPECT_EQ(cube.validateTopology().manifold_edges,12u);
 BMesh t;auto*p=t.addVertex({0,0,0});auto*x=t.addVertex({1,0,0});auto*y=t.addVertex({0,1,0});auto*z=t.addVertex({0,-1,0});auto*w=t.addVertex({0,0,1});BMVert*t0[]={p,x,y};BMVert*t1[]={x,p,z};BMVert*t2[]={p,x,w};t.addFace(t0);t.addFace(t1);t.addFace(t2);EXPECT_EQ(t.validateTopology().non_manifold_edges,1u);
}
TEST(Transaction, RollbackRestoresStateAndRevision){
 BMesh m;auto*a=m.addVertex({0,0,0});auto*b=m.addVertex({1,0,0});auto*c=m.addVertex({1,1,0});auto*d=m.addVertex({0,1,0});BMVert*v[]={a,b,c,d};m.addFace(v);auto before=m.validateTopology();auto rev=m.revision();auto nv=m.vertices().size(),ne=m.edges().size(),nf=m.faces().size();auto pos=a->co;
 {BMeshTransaction tx(m);auto edge=m.findEdge(m.handle(a),m.handle(b));m.splitEdge(edge,.5f);BMFace*top=nullptr;m.extrudeFace(*m.faces().front(),{0,0,1},top);if(!m.faces().empty())m.killFace(m.handle(m.faces().back()));}
 EXPECT_EQ(m.vertices().size(),nv);EXPECT_EQ(m.edges().size(),ne);EXPECT_EQ(m.faces().size(),nf);EXPECT_EQ(m.revision(),rev);EXPECT_NEAR(m.vertices().front()->co.x,pos.x,1e-12);auto after=m.validateTopology();EXPECT_EQ(after.broken_radial_cycles,before.broken_radial_cycles);EXPECT_EQ(after.degenerate_faces,before.degenerate_faces);EXPECT_EQ(after.boundary_edges,before.boundary_edges);
}

TEST(Transaction, RollbackPreservesExactHandlesGenerationsAndFreeList){
 BMesh m; auto a=m.createVertex({0,0,0}); auto b=m.createVertex({1,0,0}); auto* ap=m.resolve(a); auto* bp=m.resolve(b); ASSERT_NE(ap,nullptr); ASSERT_NE(bp,nullptr);
 auto dead=m.createVertex({2,0,0}); ASSERT_TRUE(m.killVertex(dead)); const auto revision=m.revision(); VertHandle transient;
 { BMeshTransaction tx(m); transient=m.createVertex({3,0,0}); ASSERT_TRUE(m.isAlive(transient));
   VertHandle nested;
   { BMeshTransaction inner(m); nested=m.createVertex({5,0,0}); ASSERT_TRUE(m.isAlive(nested)); }
   EXPECT_FALSE(m.isAlive(nested)); EXPECT_TRUE(m.isAlive(transient)); EXPECT_TRUE(m.killVertex(a));
 }
 EXPECT_TRUE(m.isAlive(a)); EXPECT_TRUE(m.isAlive(b)); EXPECT_EQ(m.resolve(a),ap); EXPECT_EQ(m.resolve(b),bp); EXPECT_FALSE(m.isAlive(transient)); EXPECT_EQ(m.revision(),revision);
 auto reused=m.createVertex({4,0,0}); EXPECT_EQ(reused.index,dead.index); EXPECT_EQ(reused.generation,dead.generation+1);
}
TEST(Winding, FlipInPlacePreservesFaceLoopHandlesAndUVs){
 BMesh m; auto*a=m.addVertex({0,0,0}); auto*b=m.addVertex({1,0,0}); auto*c=m.addVertex({1,1,0}); auto*d=m.addVertex({0,1,0}); BMVert* vs[]={a,b,c,d}; auto*f=m.addFace(vs); auto fh=m.handle(f); std::vector<BMLoop*> ptrs; std::vector<LoopHandle> handles; std::vector<std::vector<glm::dvec2>> uvs;
 auto*l=f->loop; for(int i=0;i<4;++i,l=l->next){l->uv={{double(i)+.25,double(i)+.5}};ptrs.push_back(l);handles.push_back(m.handle(l));uvs.push_back(l->uv);}
 ASSERT_TRUE(m.flipFaceWinding(fh)); EXPECT_EQ(m.resolve(fh),f); for(size_t i=0;i<ptrs.size();++i){EXPECT_EQ(m.resolve(handles[i]),ptrs[i]);EXPECT_EQ(ptrs[i]->uv.size(),uvs[i].size());EXPECT_NEAR(ptrs[i]->uv[0].x,uvs[i][0].x,1e-12);EXPECT_NEAR(ptrs[i]->uv[0].y,uvs[i][0].y,1e-12);EXPECT_EQ(ptrs[i]->edge->radialCount,1u);EXPECT_TRUE((ptrs[i]->edge->v0==ptrs[i]->vert&&ptrs[i]->edge->v1==ptrs[i]->next->vert)||(ptrs[i]->edge->v1==ptrs[i]->vert&&ptrs[i]->edge->v0==ptrs[i]->next->vert));}
 EXPECT_EQ(m.validateTopology().broken_radial_cycles,0u);
}
TEST(EulerOps, JoinEdgeKillVertOnManifoldFacesRestoresQuad){
 BMesh m; auto*u=m.addVertex({0,0,0}); auto*v=m.addVertex({1,0,0}); auto*w=m.addVertex({2,0,0}); auto*a=m.addVertex({2,1,0}); auto*b=m.addVertex({1,2,0}); auto*c=m.addVertex({0,1,0}); auto*d=m.addVertex({1,-1,0});
 BMVert* f0[]={u,v,w,a,b}; BMVert* f1[]={u,v,w,d,c}; m.addFace(f0); m.addFace(f1); auto vh=m.handle(v); ASSERT_EQ(v->diskEdges.size(),2u);
 EXPECT_EQ(m.validateTopology().manifold_edges,2u); ASSERT_TRUE(m.joinEdgeKillVert(vh)); EXPECT_FALSE(m.isAlive(vh)); ASSERT_EQ(m.faces().size(),2u); EXPECT_EQ(m.faces()[0]->degree,4u); EXPECT_EQ(m.faces()[1]->degree,4u); EXPECT_EQ(m.validateTopology().broken_radial_cycles,0u); EXPECT_EQ(m.validateTopology().degenerate_faces,0u);
}
TEST(EulerOps, JoinEdgeKillVertRejectsDegenerateTriangleSafely){
 BMesh m; auto*a=m.addVertex({0,0,0}); auto*b=m.addVertex({1,0,0}); auto*c=m.addVertex({0,1,0}); BMVert* tri[]={a,b,c}; m.addFace(tri); const auto before=m.revision(); EXPECT_FALSE(m.joinEdgeKillVert(m.handle(b))); EXPECT_EQ(m.revision(),before); EXPECT_EQ(m.validateTopology().broken_radial_cycles,0u);
 BMesh duplicate; auto*u=duplicate.addVertex({0,0,0}); auto*v=duplicate.addVertex({1,0,0}); auto*w=duplicate.addVertex({2,0,0}); auto*x=duplicate.addVertex({0,1,0}); auto*y=duplicate.addVertex({2,1,0}); BMVert* q0[]={u,v,w,x}; BMVert* q1[]={u,v,w,y}; duplicate.addFace(q0); duplicate.addFace(q1); ASSERT_TRUE(duplicate.createEdge(duplicate.handle(u),duplicate.handle(w))); const auto duplicateRevision=duplicate.revision(); EXPECT_FALSE(duplicate.joinEdgeKillVert(duplicate.handle(v))); EXPECT_EQ(duplicate.revision(),duplicateRevision); EXPECT_EQ(duplicate.validateTopology().broken_radial_cycles,0u);
}

TEST(BevelProfile, SuperellipseEndpointsAndProfileVariation) {
 const glm::dvec3 p0{1.0,0.0,0.0}, p1{0.0,1.0,0.0}, corner{0.0,0.0,0.0};
 glm::dvec3 start{}, circle{}, flat{}, concave{}, end{};
 ASSERT_TRUE(superellipseProfilePoint(p0,p1,corner,0.5,0,4,start));
 ASSERT_TRUE(superellipseProfilePoint(p0,p1,corner,0.5,2,4,circle));
 ASSERT_TRUE(superellipseProfilePoint(p0,p1,corner,0.25,2,4,flat));
 ASSERT_TRUE(superellipseProfilePoint(p0,p1,corner,0.15,2,4,concave));
 ASSERT_TRUE(superellipseProfilePoint(p0,p1,corner,0.5,4,4,end));
 EXPECT_NEAR(start.x,p0.x,1e-12); EXPECT_NEAR(start.y,p0.y,1e-12);
 EXPECT_NEAR(end.x,p1.x,1e-12); EXPECT_NEAR(end.y,p1.y,1e-12);
 EXPECT_NEAR(circle.x,1.0-std::sqrt(0.5),1e-9);
 EXPECT_NEAR(flat.x,0.5,1e-9);
 EXPECT_NEAR(concave.x,1.0-std::sqrt(0.15),1e-9);
 const auto distance=[](const glm::dvec3& a,const glm::dvec3& b) {
   const double dx=a.x-b.x, dy=a.y-b.y, dz=a.z-b.z;
   return std::sqrt(dx*dx+dy*dy+dz*dz);
 };
 EXPECT_TRUE(distance(circle,corner)<distance(flat,corner));
 EXPECT_TRUE(distance(flat,corner)<distance(concave,corner));
}

TEST(BevelStage02A2a1, EmptySelectionIsRejected) {
 BMesh mesh; BevelOptions options; const auto before=mesh.revision();
 const auto result=bevelEdges(mesh,{},options);
 EXPECT_EQ(static_cast<int>(result.status),static_cast<int>(BevelStatus::EmptySelection));
 EXPECT_EQ(mesh.revision(),before);
}
TEST(BevelStage02A2a1, StaleHandleIsRejectedWithoutMutation) {
 BMesh mesh; auto a=mesh.createVertex({0,0,0}); auto b=mesh.createVertex({1,0,0});
 auto edge=mesh.createEdge(a,b); ASSERT_TRUE(mesh.isAlive(edge)); ASSERT_TRUE(mesh.killEdge(edge));
 const auto before=mesh.revision(); const auto result=bevelEdges(mesh,{edge},BevelOptions{});
 EXPECT_EQ(static_cast<int>(result.status),static_cast<int>(BevelStatus::InvalidHandle));
 EXPECT_EQ(mesh.revision(),before);
}
TEST(BevelStage02A2a1, ClosedManifoldSingleEdgeBuildsValence3Bevel) {
 BMesh mesh;
 auto* a=mesh.addVertex({1,1,1}); auto* b=mesh.addVertex({-1,-1,1});
 auto* c=mesh.addVertex({-1,1,-1}); auto* d=mesh.addVertex({1,-1,-1});
 BMVert* f0[]={a,b,c}; BMVert* f1[]={a,d,b}; BMVert* f2[]={a,c,d}; BMVert* f3[]={b,d,c};
 mesh.addFace(f0); mesh.addFace(f1); mesh.addFace(f2); mesh.addFace(f3);
 const auto edge=mesh.findEdge(mesh.handle(a),mesh.handle(b)); ASSERT_TRUE(mesh.isAlive(edge));
 BevelOptions options; options.width=0.1; options.segments=2; options.profile=0.5;
 const auto result=bevelEdges(mesh,{edge},options);
 EXPECT_TRUE(result.ok());
 if (!result.ok()) return;
 EXPECT_EQ(mesh.vertices().size(),8u); EXPECT_EQ(mesh.faces().size(),6u);
 EXPECT_EQ(mesh.validateTopology().boundary_edges,0u);
 EXPECT_EQ(mesh.validateTopology().non_manifold_edges,0u);
 EXPECT_EQ(mesh.validateTopology().winding_conflicts,0u);
}
TEST(BevelStage02A2a1, BoundaryEdgeIsRejectedAndRollsBack) {
 BMesh mesh; auto* a=mesh.addVertex({0,0,0}); auto* b=mesh.addVertex({1,0,0}); auto* c=mesh.addVertex({0,1,0});
 BMVert* tri[]={a,b,c}; mesh.addFace(tri); const auto edge=mesh.findEdge(mesh.handle(a),mesh.handle(b));
 const auto rev=mesh.revision(); const auto result=bevelEdges(mesh,{edge},BevelOptions{});
 EXPECT_EQ(static_cast<int>(result.status),static_cast<int>(BevelStatus::UnsupportedTopologyInCurrentStage));
 EXPECT_EQ(mesh.revision(),rev); EXPECT_EQ(mesh.vertices().size(),3u); EXPECT_EQ(mesh.faces().size(),1u); EXPECT_TRUE(mesh.isAlive(edge));
}


namespace {
struct CubeFixture {
 BMesh mesh;
 BMVert* vertices[8]{};
 EdgeHandle selected{};
 CubeFixture() {
  vertices[0]=mesh.addVertex({0,0,0}); vertices[1]=mesh.addVertex({1,0,0});
  vertices[2]=mesh.addVertex({1,1,0}); vertices[3]=mesh.addVertex({0,1,0});
  vertices[4]=mesh.addVertex({0,0,1}); vertices[5]=mesh.addVertex({1,0,1});
  vertices[6]=mesh.addVertex({1,1,1}); vertices[7]=mesh.addVertex({0,1,1});
  BMVert* bottom[]={vertices[0],vertices[3],vertices[2],vertices[1]};
  BMVert* top[]={vertices[4],vertices[5],vertices[6],vertices[7]};
  BMVert* front[]={vertices[0],vertices[1],vertices[5],vertices[4]};
  BMVert* right[]={vertices[1],vertices[2],vertices[6],vertices[5]};
  BMVert* back[]={vertices[2],vertices[3],vertices[7],vertices[6]};
  BMVert* left[]={vertices[3],vertices[0],vertices[4],vertices[7]};
  mesh.addFace(bottom); mesh.addFace(top); mesh.addFace(front);
  mesh.addFace(right); mesh.addFace(back); mesh.addFace(left);
  selected=mesh.findEdge(mesh.handle(vertices[0]),mesh.handle(vertices[1]));
 }
};

double signedVolume(const BMesh& mesh) {
 double volume=0.0;
 for (const BMFace* face:mesh.faces()) {
  std::vector<glm::dvec3> points;
  const BMLoop* loop=face->loop;
  for (std::uint32_t i=0;i<face->degree;++i,loop=loop->next) points.push_back(loop->vert->co);
  for (std::size_t i=1;i+1<points.size();++i)
   volume+=glm::dot(points[0],glm::cross(points[i],points[i+1]))/6.0;
 }
 return volume;
}

double distanceToSegment(const glm::dvec3& point,const glm::dvec3& a,const glm::dvec3& b) {
 const glm::dvec3 ab=b-a;
 const double lengthSquared=glm::dot(ab,ab);
 const double t=std::clamp(glm::dot(point-a,ab)/lengthSquared,0.0,1.0);
 return glm::length(point-(a+ab*t));
}

bool finiteUv(const glm::dvec2& uv) {
 return std::isfinite(uv.x)&&std::isfinite(uv.y);
}
}

TEST(Bevel, SingleEdgeCubeGeometryAndEuler) {
 for (const std::uint32_t segments:{1U,4U}) {
  CubeFixture cube;
  BevelOptions options; options.width=0.1; options.segments=segments; options.profile=0.5;
  const double originalVolume=signedVolume(cube.mesh);
  const auto result=bevelEdges(cube.mesh,{cube.selected},options);
  ASSERT_TRUE(result.ok());
  const auto report=cube.mesh.validateTopology();
  EXPECT_TRUE(report.is_valid);
  EXPECT_EQ(report.boundary_edges,0u); EXPECT_EQ(report.non_manifold_edges,0u);
  EXPECT_EQ(report.wire_edges,0u); EXPECT_EQ(report.winding_conflicts,0u);
  EXPECT_EQ(report.degenerate_edges,0u); EXPECT_EQ(report.degenerate_faces,0u);
  EXPECT_EQ(report.manifold_edges,cube.mesh.edges().size());
  EXPECT_EQ(cube.mesh.vertices().size(),8U+2U*segments);
  EXPECT_EQ(cube.mesh.edges().size(),12U+3U*segments);
  EXPECT_EQ(cube.mesh.faces().size(),6U+segments);
  const auto euler=static_cast<long long>(cube.mesh.vertices().size())-
                   static_cast<long long>(cube.mesh.edges().size())+
                   static_cast<long long>(cube.mesh.faces().size());
  EXPECT_EQ(euler,2LL);
  const double volume=signedVolume(cube.mesh);
  EXPECT_TRUE(volume>0.0); EXPECT_TRUE(volume<originalVolume);
 }
 // Disconnected selected edges are processed sequentially even when their
 // one-ring face snapshots overlap, provided their endpoint sets are disjoint.
 CubeFixture multi;
 const EdgeHandle opposite=multi.mesh.findEdge(multi.mesh.handle(multi.vertices[6]),
                                                multi.mesh.handle(multi.vertices[7]));
 BevelOptions multiOptions; multiOptions.width=0.08; multiOptions.segments=2;
 const auto multiResult=bevelEdges(multi.mesh,{multi.selected,opposite},multiOptions);
 ASSERT_TRUE(multiResult.ok());
 EXPECT_EQ(multi.mesh.vertices().size(),16u);
 EXPECT_EQ(multi.mesh.edges().size(),24u);
 EXPECT_EQ(multi.mesh.faces().size(),10u);
 const auto multiReport=multi.mesh.validateTopology();
 EXPECT_TRUE(multiReport.is_valid); EXPECT_EQ(multiReport.boundary_edges,0u);
 EXPECT_EQ(multiReport.non_manifold_edges,0u); EXPECT_EQ(multiReport.winding_conflicts,0u);

 CubeFixture widthCube;
 BevelOptions widthOptions; widthOptions.width=0.1; widthOptions.segments=2;
 widthOptions.offsetType=BevelOffsetType::WIDTH;
 const auto widthResult=bevelEdges(widthCube.mesh,{widthCube.selected},widthOptions);
 ASSERT_TRUE(widthResult.ok());
 EXPECT_EQ(widthCube.mesh.validateTopology().boundary_edges,0u);
 EXPECT_EQ(widthCube.mesh.validateTopology().winding_conflicts,0u);
}

TEST(Bevel, PreservesUVWeightsAndRebuildsGpuMesh) {
 CubeFixture cube;
 for (BMVert* vertex:cube.mesh.vertices())
  vertex->weights={static_cast<float>(0.2+0.2*vertex->co.x),
                   static_cast<float>(0.8-0.2*vertex->co.y)};
 for (BMFace* face:cube.mesh.faces()) {
  BMLoop* loop=face->loop;
  for (std::uint32_t i=0;i<face->degree;++i,loop=loop->next) {
   const auto& p=loop->vert->co;
   loop->uv={{p.x,p.y},{p.z,p.x}};
  }
 }
 const auto revision=cube.mesh.revision();
 BevelOptions options; options.width=0.1; options.segments=3; options.profile=0.5;
 const auto result=bevelEdges(cube.mesh,{cube.selected},options);
 ASSERT_TRUE(result.ok());
 EXPECT_TRUE(cube.mesh.revision()>revision);
 for (const BMVert* vertex:cube.mesh.vertices()) {
  ASSERT_EQ(vertex->weights.size(),2u);
  for (float weight:vertex->weights) { EXPECT_TRUE(std::isfinite(weight)); EXPECT_GE(weight,0.0F); EXPECT_LE(weight,1.0F); }
 }
 for (const BMFace* face:cube.mesh.faces()) {
  const BMLoop* loop=face->loop;
  for (std::uint32_t i=0;i<face->degree;++i,loop=loop->next) {
   ASSERT_EQ(loop->uv.size(),2u);
   for (const auto& uv:loop->uv) {
    EXPECT_TRUE(finiteUv(uv)); EXPECT_GE(uv.x,0.0); EXPECT_LE(uv.x,1.0);
    EXPECT_GE(uv.y,0.0); EXPECT_LE(uv.y,1.0);
   }
  }
 }
 DirtyMeshCache cache;
 const auto& indexed=cache.update(cube.mesh);
 ASSERT_TRUE(!indexed.indices.empty());
 EXPECT_EQ(indexed.indices.size()%3U,0U);
 for (std::uint32_t index:indexed.indices) EXPECT_TRUE(index<indexed.vertices.size());
}

TEST(Bevel, GeometricProfileCurveVariation) {
 std::vector<double> distances;
 for (const double profile:{0.5,0.25,0.15}) {
  CubeFixture cube;
  BevelOptions options; options.width=0.1; options.segments=4; options.profile=profile;
  const glm::dvec3 originalA=cube.vertices[0]->co;
  const glm::dvec3 originalB=cube.vertices[1]->co;
  const auto result=bevelEdges(cube.mesh,{cube.selected},options);
  ASSERT_TRUE(result.ok());
  const auto vertices=cube.mesh.vertices();
  const std::size_t remainingOriginalVertices=6U;
  const glm::dvec3 midpoint0=vertices[remainingOriginalVertices+2U]->co;
  const glm::dvec3 midpoint1=vertices[remainingOriginalVertices+5U+2U]->co;
  const glm::dvec3 midpoint=(midpoint0+midpoint1)*0.5;
  distances.push_back(distanceToSegment(midpoint,originalA,originalB));
 }
 ASSERT_EQ(distances.size(),3u);
 EXPECT_TRUE(distances[0]<distances[1]);
 EXPECT_TRUE(distances[1]<distances[2]);
}

namespace {
// Box with one loop cut: vertices 0-3 bottom, 4-7 middle ring, 8-11 top
// (V=12, E=20, F=10). `bulge` pushes the middle ring outward; 0 is a true box.
struct LoopCutBoxFixture {
 BMesh mesh;
 BMVert* v[12]{};
 explicit LoopCutBoxFixture(double bulge=0.0) {
  const double xs[]={-1.0,1.0,1.0,-1.0};
  const double ys[]={-1.0,-1.0,1.0,1.0};
  for (int level=0;level<3;++level) {
   const double s=level==1?1.0+bulge:1.0;
   for (int i=0;i<4;++i) v[level*4+i]=mesh.addVertex({xs[i]*s,ys[i]*s,double(level-1)});
  }
  BMVert* bottom[]={v[0],v[3],v[2],v[1]};
  BMVert* top[]={v[8],v[9],v[10],v[11]};
  mesh.addFace(bottom); mesh.addFace(top);
  for (int level=0;level<2;++level) {
   for (int i=0;i<4;++i) {
    const int a=level*4+i, b=level*4+(i+1)%4;
    BMVert* side[]={v[a],v[b],v[b+4],v[a+4]};
    mesh.addFace(side);
   }
  }
  for (BMFace* face:mesh.faces()) {
   BMLoop* loop=face->loop;
   for (std::uint32_t i=0;i<face->degree;++i,loop=loop->next) {
    const auto& p=loop->vert->co;
    loop->uv={{p.x+p.y,p.z}};
   }
  }
 }
 EdgeHandle edge(int a,int b) { return mesh.findEdge(mesh.handle(v[a]),mesh.handle(v[b])); }
};

void expectClosedBevel(const BMesh& mesh,std::size_t vertices,std::size_t edges,std::size_t faces) {
 const auto report=mesh.validateTopology();
 EXPECT_TRUE(report.is_valid);
 EXPECT_EQ(report.winding_conflicts,0u); EXPECT_EQ(report.wire_edges,0u);
 EXPECT_EQ(report.boundary_edges,0u); EXPECT_EQ(report.non_manifold_edges,0u);
 EXPECT_EQ(report.degenerate_edges,0u); EXPECT_EQ(report.degenerate_faces,0u);
 EXPECT_EQ(report.manifold_edges,mesh.edges().size());
 EXPECT_EQ(mesh.vertices().size(),vertices);
 EXPECT_EQ(mesh.edges().size(),edges);
 EXPECT_EQ(mesh.faces().size(),faces);
 EXPECT_EQ(static_cast<long long>(mesh.vertices().size())-
           static_cast<long long>(mesh.edges().size())+
           static_cast<long long>(mesh.faces().size()),2LL);
 EXPECT_TRUE(signedVolume(mesh)>0.0);
 for (const BMFace* face:mesh.faces()) {
  const BMLoop* loop=face->loop;
  for (std::uint32_t i=0;i<face->degree;++i,loop=loop->next) {
   EXPECT_EQ(loop->uv.size(),1u);
   for (const auto& uv:loop->uv) EXPECT_TRUE(finiteUv(uv));
  }
 }
}

void expectValidGpuMesh(const BMesh& mesh) {
 DirtyMeshCache cache;
 const auto& indexed=cache.update(mesh);
 EXPECT_TRUE(!indexed.indices.empty());
 EXPECT_EQ(indexed.indices.size()%3U,0U);
 for (std::uint32_t index:indexed.indices) EXPECT_TRUE(index<indexed.vertices.size());
}

void expectPositiveAreasAndFullTriangulation(const BMesh& mesh) {
 std::size_t triangles=0;
 for (const BMFace* face:mesh.faces()) {
  const BMLoop* loop=face->loop;
  const glm::dvec3 origin=loop->vert->co;
  glm::dvec3 area{0.0,0.0,0.0};
  for (std::uint32_t i=0;i<face->degree;++i,loop=loop->next)
   area=area+glm::cross(loop->vert->co-origin,loop->next->vert->co-origin);
  EXPECT_TRUE(0.5*glm::length(area)>1e-7);
  triangles+=face->degree-2U;
 }
 const auto vertices=mesh.vertices();
 for (std::size_t i=0;i<vertices.size();++i)
  for (std::size_t j=i+1;j<vertices.size();++j)
   EXPECT_TRUE(glm::length(vertices[i]->co-vertices[j]->co)>1e-6);
 DirtyMeshCache cache;
 EXPECT_EQ(cache.update(mesh).indices.size(),3U*triangles);
}
}

TEST(Bevel, OneWayValenceFourTerminalCap) {
 BevelOptions options; options.width=0.2; options.profile=0.5;

 // A: vertical lower edge, valence-3 corner to valence-4 ring vertex.
 for (const std::uint32_t S:{1U,3U}) {
  LoopCutBoxFixture box;
  expectClosedBevel(box.mesh,12U,20U,10U);
  options.segments=S;
  const auto result=bevelEdges(box.mesh,{box.edge(0,4)},options);
  EXPECT_TRUE(result.ok());
  if (!result.ok()) return;
  expectClosedBevel(box.mesh,12U+2U*S+1U,20U+3U*S+2U,10U+S+1U);
  expectValidGpuMesh(box.mesh);
 }

 // B: ring edge, both ends valence 4 (V0 and V1 cap windings). The ring is
 // bulged so the two walls meet at a real dihedral angle.
 {
  const std::uint32_t S=2U;
  LoopCutBoxFixture box(0.25);
  options.segments=S;
  const auto result=bevelEdges(box.mesh,{box.edge(4,5)},options);
  EXPECT_TRUE(result.ok());
  if (!result.ok()) return;
  expectClosedBevel(box.mesh,12U+2U*S+2U,20U+3U*S+4U,10U+S+2U);
  expectValidGpuMesh(box.mesh);
  expectPositiveAreasAndFullTriangulation(box.mesh);
 }
}

TEST(Bevel, CoplanarValenceFourRejectsCleanly) {
 LoopCutBoxFixture box;
 std::vector<VertHandle> vertices; std::vector<EdgeHandle> edges; std::vector<FaceHandle> faces;
 std::vector<glm::dvec3> positions;
 for (BMVert* v:box.mesh.vertices()) { vertices.push_back(box.mesh.handle(v)); positions.push_back(v->co); }
 for (BMEdge* e:box.mesh.edges()) edges.push_back(box.mesh.handle(e));
 for (BMFace* f:box.mesh.faces()) faces.push_back(box.mesh.handle(f));
 const auto revision=box.mesh.revision();
 BevelOptions options; options.width=0.2; options.segments=2;
 const auto result=bevelEdges(box.mesh,{box.edge(4,5)},options);
 EXPECT_EQ(static_cast<int>(result.status),static_cast<int>(BevelStatus::UnsupportedTopologyInCurrentStage));
 EXPECT_EQ(box.mesh.revision(),revision);
 EXPECT_EQ(box.mesh.vertices().size(),12u);
 EXPECT_EQ(box.mesh.edges().size(),20u);
 EXPECT_EQ(box.mesh.faces().size(),10u);
 for (std::size_t i=0;i<vertices.size();++i) {
  EXPECT_TRUE(box.mesh.isAlive(vertices[i]));
  if (box.mesh.isAlive(vertices[i])) EXPECT_NEAR(glm::length(box.mesh.resolve(vertices[i])->co-positions[i]),0.0,1e-12);
 }
 for (const EdgeHandle e:edges) EXPECT_TRUE(box.mesh.isAlive(e));
 for (const FaceHandle f:faces) EXPECT_TRUE(box.mesh.isAlive(f));
 const auto report=box.mesh.validateTopology();
 EXPECT_TRUE(report.is_valid); EXPECT_EQ(report.manifold_edges,20u); EXPECT_EQ(report.winding_conflicts,0u);
}

TEST(Bevel, BatchDisjointEdgesSharingFace) {
 // Edges 4-5 and 6-7 share F_top, F_left, F_right and the two top edges that
 // are slid from both ends. width=0.9 drives those edges into the 0.48 clamp.
 for (const double width:{0.1,0.9}) {
  for (const std::uint32_t S:{1U,3U}) {
   CubeFixture cube;
   for (BMFace* face:cube.mesh.faces()) {
    BMLoop* loop=face->loop;
    for (std::uint32_t i=0;i<face->degree;++i,loop=loop->next) {
     const auto& p=loop->vert->co;
     loop->uv={{p.x+p.z,p.y}};
    }
   }
   const auto first=cube.mesh.findEdge(cube.mesh.handle(cube.vertices[4]),cube.mesh.handle(cube.vertices[5]));
   const auto second=cube.mesh.findEdge(cube.mesh.handle(cube.vertices[6]),cube.mesh.handle(cube.vertices[7]));
   BevelOptions options; options.width=width; options.segments=S; options.profile=0.5;
   const auto result=bevelEdges(cube.mesh,{first,second},options);
   EXPECT_TRUE(result.ok());
   if (!result.ok()) return;
   expectClosedBevel(cube.mesh,8U+4U*S,12U+6U*S,6U+2U*S);
   expectValidGpuMesh(cube.mesh);
   expectPositiveAreasAndFullTriangulation(cube.mesh);
  }
 }
}

namespace {
void addCubeUvs(BMesh& mesh) {
 for (BMFace* face:mesh.faces()) {
  BMLoop* loop=face->loop;
  for (std::uint32_t i=0;i<face->degree;++i,loop=loop->next) {
   const auto& p=loop->vert->co;
   loop->uv={{p.x+p.z,p.y+p.z}};
  }
 }
}

EdgeHandle cubeEdge(CubeFixture& cube,int a,int b) {
 return cube.mesh.findEdge(cube.mesh.handle(cube.vertices[a]),cube.mesh.handle(cube.vertices[b]));
}

struct MeshState {
 std::uint64_t revision{};
 std::vector<std::pair<VertHandle,glm::dvec3>> vertices;
 std::vector<EdgeHandle> edges;
 std::vector<FaceHandle> faces;
 explicit MeshState(const BMesh& mesh):revision(mesh.revision()) {
  for (const BMVert* v:mesh.vertices()) vertices.push_back({mesh.handle(v),v->co});
  for (const BMEdge* e:mesh.edges()) edges.push_back(mesh.handle(e));
  for (const BMFace* f:mesh.faces()) faces.push_back(mesh.handle(f));
 }
 void expectUnchanged(BMesh& mesh) const {
  EXPECT_EQ(mesh.revision(),revision);
  EXPECT_EQ(mesh.vertices().size(),vertices.size());
  EXPECT_EQ(mesh.edges().size(),edges.size());
  EXPECT_EQ(mesh.faces().size(),faces.size());
  for (const auto& [handle,position]:vertices) {
   EXPECT_TRUE(mesh.isAlive(handle));
   if (mesh.isAlive(handle)) EXPECT_NEAR(glm::length(mesh.resolve(handle)->co-position),0.0,1e-12);
  }
  for (const EdgeHandle handle:edges) EXPECT_TRUE(mesh.isAlive(handle));
  for (const FaceHandle handle:faces) EXPECT_TRUE(mesh.isAlive(handle));
 }
};

void expectRejected(BMesh& mesh,const std::vector<EdgeHandle>& edges) {
 const MeshState before(mesh);
 BevelOptions options; options.width=0.1; options.segments=2;
 const auto result=bevelEdges(mesh,edges,options);
 EXPECT_EQ(static_cast<int>(result.status),static_cast<int>(BevelStatus::UnsupportedTopologyInCurrentStage));
 before.expectUnchanged(mesh);
}
}

TEST(Bevel, TwoWayMiterAdjacentCubeEdges) {
 for (const std::uint32_t S:{1U,3U}) {
  CubeFixture cube; addCubeUvs(cube.mesh);
  BevelOptions options; options.width=0.1; options.segments=S; options.profile=0.5;
  const auto result=bevelEdges(cube.mesh,{cubeEdge(cube,4,5),cubeEdge(cube,5,6)},options);
  EXPECT_TRUE(result.ok());
  if (!result.ok()) return;
  expectClosedBevel(cube.mesh,8U+3U*S,12U+5U*S,6U+2U*S);
  expectValidGpuMesh(cube.mesh);
  expectPositiveAreasAndFullTriangulation(cube.mesh);
 }
 // Octahedron: two adjacent edges leave two non-beveled edges in one sector.
 BMesh m;
 auto* xp=m.addVertex({1,0,0}); auto* xn=m.addVertex({-1,0,0});
 auto* yp=m.addVertex({0,1,0}); auto* yn=m.addVertex({0,-1,0});
 auto* zp=m.addVertex({0,0,1}); auto* zn=m.addVertex({0,0,-1});
 BMVert* ring[]={xp,yp,xn,yn};
 for (int i=0;i<4;++i) {
  BMVert* upper[]={ring[i],ring[(i+1)%4],zp}; m.addFace(upper);
  BMVert* lower[]={ring[(i+1)%4],ring[i],zn}; m.addFace(lower);
 }
 expectRejected(m,{m.findEdge(m.handle(zp),m.handle(xp)),m.findEdge(m.handle(zp),m.handle(yp))});
}

TEST(Bevel, TwoWayStraightChainAcrossValenceFour) {
 for (const std::uint32_t S:{1U,3U}) {
  LoopCutBoxFixture box;
  BevelOptions options; options.width=0.2; options.segments=S; options.profile=0.5;
  const auto result=bevelEdges(box.mesh,{box.edge(1,5),box.edge(5,9)},options);
  EXPECT_TRUE(result.ok());
  if (!result.ok()) return;
  expectClosedBevel(box.mesh,12U+3U*S,20U+5U*S,10U+2U*S);
  expectValidGpuMesh(box.mesh);
  expectPositiveAreasAndFullTriangulation(box.mesh);
 }
}

TEST(Bevel, TwoWayClosedTopRingCube) {
 for (const std::uint32_t S:{1U,3U}) {
  CubeFixture cube; addCubeUvs(cube.mesh);
  BevelOptions options; options.width=0.1; options.segments=S; options.profile=0.5;
  const auto result=bevelEdges(cube.mesh,{cubeEdge(cube,4,5),cubeEdge(cube,5,6),
                                          cubeEdge(cube,6,7),cubeEdge(cube,7,4)},options);
  EXPECT_TRUE(result.ok());
  if (!result.ok()) return;
  expectClosedBevel(cube.mesh,8U+4U*S,12U+8U*S,6U+4U*S);
  expectValidGpuMesh(cube.mesh);
  expectPositiveAreasAndFullTriangulation(cube.mesh);
 }
}

TEST(Bevel, SelfIntersectionGuardRejectsExtremeConcaveOverlap) {
 BevelOptions options; options.width=5.0; options.profile=0.15;
 options.clampOverlap=false;  // oversized widths must now be rejected
 const auto failedValidation=static_cast<int>(BevelStatus::TopologyValidationFailed);
 // Selections that the 02A-2a-2B kernel accepted with missing triangles.
 for (const std::uint32_t S:{4U,5U,16U}) {
  options.segments=S;
  {
   CubeFixture cube; addCubeUvs(cube.mesh);
   const MeshState before(cube.mesh);
   const auto result=bevelEdges(cube.mesh,{cubeEdge(cube,0,1),cubeEdge(cube,2,6)},options);
   EXPECT_FALSE(result.ok());
   EXPECT_EQ(static_cast<int>(result.status),failedValidation);
   before.expectUnchanged(cube.mesh);
  }
  {
   CubeFixture cube; addCubeUvs(cube.mesh);
   const MeshState before(cube.mesh);
   const auto result=bevelEdges(cube.mesh,{cubeEdge(cube,0,1),cubeEdge(cube,2,3),cubeEdge(cube,4,7)},options);
   EXPECT_FALSE(result.ok());
   EXPECT_EQ(static_cast<int>(result.status),failedValidation);
   before.expectUnchanged(cube.mesh);
  }
 }
 // Every disjoint 2- and 3-edge cube selection: either a clean rollback, or a
 // result with positive volume and no missing triangle. This does not prove
 // accepted results are free of self-intersection (see ARCHITECTURE_STATE.md).
 std::vector<std::pair<int,int>> all;
 {
  CubeFixture cube;
  for (int i=0;i<8;++i)
   for (int j=i+1;j<8;++j)
    if (cube.mesh.isAlive(cubeEdge(cube,i,j))) all.push_back({i,j});
 }
 EXPECT_EQ(all.size(),12u);
 std::size_t rejected=0;
 const int count=static_cast<int>(all.size());
 for (int mask=1;mask<(1<<count);++mask) {
  std::vector<int> degree(8,0);
  std::vector<std::pair<int,int>> picked;
  bool disjoint=true;
  for (int k=0;k<count;++k) {
   if (!(mask&(1<<k))) continue;
   picked.push_back(all[static_cast<std::size_t>(k)]);
   if (++degree[static_cast<std::size_t>(picked.back().first)]>1 ||
       ++degree[static_cast<std::size_t>(picked.back().second)]>1) disjoint=false;
  }
  if (!disjoint || picked.size()<2U || picked.size()>3U) continue;
  for (const std::uint32_t S:{1U,4U}) {
   CubeFixture cube;
   std::vector<EdgeHandle> edges;
   for (const auto& [a,b]:picked) edges.push_back(cubeEdge(cube,a,b));
   const MeshState before(cube.mesh);
   options.segments=S;
   const auto result=bevelEdges(cube.mesh,edges,options);
   if (!result.ok()) {
    ++rejected;
    before.expectUnchanged(cube.mesh);
    continue;
   }
   EXPECT_TRUE(signedVolume(cube.mesh)>0.0);
   std::size_t triangles=0;
   for (const BMFace* face:cube.mesh.faces()) triangles+=face->degree-2U;
   DirtyMeshCache cache;
   EXPECT_EQ(cache.update(cube.mesh).indices.size(),3U*triangles);
  }
 }
 EXPECT_TRUE(rejected>0U);
}

namespace {
std::vector<EdgeHandle> allEdges(const BMesh& mesh) {
 std::vector<EdgeHandle> edges;
 for (const BMEdge* e:mesh.edges()) edges.push_back(mesh.handle(e));
 return edges;
}

void expectSolid(const BMesh& mesh,std::size_t v,std::size_t e,std::size_t f) {
 const auto report=mesh.validateTopology();
 EXPECT_TRUE(report.is_valid);
 EXPECT_EQ(report.winding_conflicts,0u); EXPECT_EQ(report.wire_edges,0u);
 EXPECT_EQ(report.boundary_edges,0u); EXPECT_EQ(report.non_manifold_edges,0u);
 EXPECT_EQ(report.manifold_edges,mesh.edges().size());
 EXPECT_EQ(mesh.vertices().size(),v);
 EXPECT_EQ(mesh.edges().size(),e);
 EXPECT_EQ(mesh.faces().size(),f);
 EXPECT_EQ(static_cast<long long>(mesh.vertices().size())-
           static_cast<long long>(mesh.edges().size())+
           static_cast<long long>(mesh.faces().size()),2LL);
 EXPECT_TRUE(signedVolume(mesh)>0.0);
 expectValidGpuMesh(mesh);
 expectPositiveAreasAndFullTriangulation(mesh);
}
}

TEST(Bevel, FullCubeAllEdges) {
 const std::size_t expected[4][3]={{24,48,26},{56,108,54},{96,192,98},{152,300,150}};
 for (std::uint32_t S=1;S<=4;++S) {
  CubeFixture cube; addCubeUvs(cube.mesh);
  for (BMVert* v:cube.mesh.vertices())
   v->weights={static_cast<float>(v->co.x),static_cast<float>(1.0-v->co.z)};
  BevelOptions options; options.width=0.2; options.segments=S; options.profile=0.5;
  const auto result=bevelEdges(cube.mesh,allEdges(cube.mesh),options);
  EXPECT_TRUE(result.ok());
  if (!result.ok()) return;
  expectSolid(cube.mesh,expected[S-1][0],expected[S-1][1],expected[S-1][2]);
  EXPECT_EQ(static_cast<std::size_t>(result.created_vertices),expected[S-1][0]);
  EXPECT_EQ(static_cast<std::size_t>(result.created_faces),expected[S-1][2]);
  for (const BMVert* v:cube.mesh.vertices()) {
   for (int axis=0;axis<3;++axis) { EXPECT_GE(v->co[axis],-1e-4); EXPECT_LE(v->co[axis],1.0+1e-4); }
   EXPECT_EQ(v->weights.size(),2u);
   for (const float w:v->weights) { EXPECT_TRUE(std::isfinite(w)); EXPECT_GE(w,0.0F); EXPECT_LE(w,1.0F); }
  }
  // Original UVs are (x+z, y+z) on the unit cube, so both lie in [0,2].
  for (const BMFace* face:cube.mesh.faces()) {
   const BMLoop* loop=face->loop;
   for (std::uint32_t i=0;i<face->degree;++i,loop=loop->next) {
    EXPECT_EQ(loop->uv.size(),1u);
    for (const auto& uv:loop->uv) {
     EXPECT_TRUE(finiteUv(uv));
     EXPECT_GE(uv.x,-1e-9); EXPECT_LE(uv.x,2.0+1e-9);
     EXPECT_GE(uv.y,-1e-9); EXPECT_LE(uv.y,2.0+1e-9);
    }
   }
  }
 }
 // Large segment counts need more than 32 smoothing sweeps to stay unfolded.
 CubeFixture dense;
 BevelOptions denseOptions; denseOptions.width=0.2; denseOptions.segments=64;
 EXPECT_TRUE(bevelEdges(dense.mesh,allEdges(dense.mesh),denseOptions).ok());
 EXPECT_EQ(dense.mesh.validateTopology().winding_conflicts,0u);
}

TEST(Bevel, PentagonalPrismAllEdges) {
 for (const std::uint32_t S:{1U,3U}) {
  BMesh m;
  BMVert* bottom[5]; BMVert* top[5];
  const double step=2.0*std::acos(-1.0)/5.0;
  for (int i=0;i<5;++i) {
   bottom[i]=m.addVertex({std::cos(step*i),std::sin(step*i),0.0});
   top[i]=m.addVertex({std::cos(step*i),std::sin(step*i),1.0});
  }
  BMVert* lower[]={bottom[4],bottom[3],bottom[2],bottom[1],bottom[0]};
  m.addFace(lower); m.addFace(top);
  for (int i=0;i<5;++i) {
   BMVert* side[]={bottom[i],bottom[(i+1)%5],top[(i+1)%5],top[i]};
   m.addFace(side);
  }
  expectSolid(m,10,15,7);
  BevelOptions options; options.width=0.1; options.segments=S;
  const auto result=bevelEdges(m,allEdges(m),options);
  EXPECT_TRUE(result.ok());
  if (!result.ok()) return;
  if (S==1U) expectSolid(m,30,60,32); else expectSolid(m,120,240,122);
 }
}

TEST(Bevel, FourWayCornerOctahedron) {
 const std::size_t expected[3][3]={{24,48,26},{54,108,56},{96,192,98}};
 for (std::uint32_t S=1;S<=3;++S) {
  BMesh m;
  auto* xp=m.addVertex({1,0,0}); auto* xn=m.addVertex({-1,0,0});
  auto* yp=m.addVertex({0,1,0}); auto* yn=m.addVertex({0,-1,0});
  auto* zp=m.addVertex({0,0,1}); auto* zn=m.addVertex({0,0,-1});
  BMVert* ring[]={xp,yp,xn,yn};
  for (int i=0;i<4;++i) {
   BMVert* upper[]={ring[i],ring[(i+1)%4],zp}; m.addFace(upper);
   BMVert* lower[]={ring[(i+1)%4],ring[i],zn}; m.addFace(lower);
  }
  BevelOptions options; options.width=0.15; options.segments=S;
  const auto result=bevelEdges(m,allEdges(m),options);
  EXPECT_TRUE(result.ok());
  if (!result.ok()) return;
  expectSolid(m,expected[S-1][0],expected[S-1][1],expected[S-1][2]);
 }
}

TEST(Bevel, MixedThreeWayCornerAndOneWayTerminals) {
 const std::size_t expected[3][3]={{13,21,10},{20,33,15},{28,48,22}};
 for (std::uint32_t S=1;S<=3;++S) {
  CubeFixture cube; addCubeUvs(cube.mesh);
  BevelOptions options; options.width=0.15; options.segments=S;
  const auto result=bevelEdges(cube.mesh,{cubeEdge(cube,0,1),cubeEdge(cube,0,3),cubeEdge(cube,0,4)},options);
  EXPECT_TRUE(result.ok());
  if (!result.ok()) return;
  expectSolid(cube.mesh,expected[S-1][0],expected[S-1][1],expected[S-1][2]);
 }
}

namespace {
// Strict edge-through-triangle test over all triangle pairs. Touching and
// coplanar overlap are not counted.
bool segmentCrossesTriangle(const glm::dvec3& p,const glm::dvec3& q,const glm::dvec3& a,
                            const glm::dvec3& b,const glm::dvec3& c) {
 const auto d=q-p, e1=b-a, e2=c-a, h=glm::cross(d,e2);
 const double det=glm::dot(e1,h);
 if (std::abs(det)<1e-14) return false;
 // Both ends must be clearly off the triangle's plane, on opposite sides;
 // otherwise nearly coplanar neighbours register as crossings from rounding.
 const auto normal=glm::normalize(glm::cross(e1,e2));
 const double dp=glm::dot(p-a,normal), dq=glm::dot(q-a,normal);
 if (!(dp*dq<0.0) || std::min(std::abs(dp),std::abs(dq))<1e-9) return false;
 const auto s=p-a;
 const double u=glm::dot(s,h)/det;
 const auto r=glm::cross(s,e1);
 const double v=glm::dot(d,r)/det, t=glm::dot(e2,r)/det;
 const double eps=1e-7;
 return u>eps&&v>eps&&u+v<1.0-eps&&t>eps&&t<1.0-eps;
}

bool selfIntersects(const BMesh& mesh) {
 std::vector<std::array<glm::dvec3,3>> triangles;
 for (const BMFace* face:mesh.faces()) {
  std::vector<std::array<BMVert*,3>> ears;
  if (!triangulateFaceEarClip(*face,ears)) return true;
  for (const auto& t:ears) triangles.push_back({t[0]->co,t[1]->co,t[2]->co});
 }
 for (std::size_t i=0;i<triangles.size();++i)
  for (std::size_t j=0;j<triangles.size();++j) {
   if (i==j) continue;
   for (int k=0;k<3;++k)
    if (segmentCrossesTriangle(triangles[i][k],triangles[i][(k+1)%3],
                               triangles[j][0],triangles[j][1],triangles[j][2])) return true;
  }
 return false;
}

void expectInUnitBox(const BMesh& mesh) {
 for (const BMVert* v:mesh.vertices())
  for (int axis=0;axis<3;++axis) { EXPECT_GE(v->co[axis],-1e-4); EXPECT_LE(v->co[axis],1.0+1e-4); }
}

// 2x2 quad grid, vertex (i,j) at index j*3+i. With bend, column i=2 folds up 90 degrees.
struct GridFixture {
 BMesh mesh;
 BMVert* v[9]{};
 explicit GridFixture(bool bend) {
  for (int j=0;j<3;++j)
   for (int i=0;i<3;++i) {
    const double x=(bend&&i==2)?1.0:double(i);
    const double z=(bend&&i==2)?1.0:0.0;
    v[j*3+i]=mesh.addVertex({x,double(j),z});
   }
  for (int j=0;j<2;++j)
   for (int i=0;i<2;++i) {
    BMVert* quad[]={v[j*3+i],v[j*3+i+1],v[j*3+i+4],v[j*3+i+3]};
    mesh.addFace(quad);
   }
  for (BMFace* face:mesh.faces()) {
   BMLoop* loop=face->loop;
   for (std::uint32_t k=0;k<face->degree;++k,loop=loop->next)
    loop->uv={{loop->vert->co.x+loop->vert->co.z,loop->vert->co.y}};
  }
 }
 EdgeHandle edge(int a,int b) { return mesh.findEdge(mesh.handle(v[a]),mesh.handle(v[b])); }
};

void expectOpenBevel(const BMesh& mesh,std::size_t v,std::size_t f,std::size_t boundary) {
 const auto report=mesh.validateTopology();
 EXPECT_TRUE(report.is_valid);
 EXPECT_EQ(report.winding_conflicts,0u); EXPECT_EQ(report.non_manifold_edges,0u);
 EXPECT_EQ(report.wire_edges,0u); EXPECT_EQ(report.degenerate_faces,0u);
 EXPECT_EQ(static_cast<std::size_t>(report.boundary_edges),boundary);
 EXPECT_EQ(mesh.vertices().size(),v);
 EXPECT_EQ(mesh.faces().size(),f);
 // An open disk.
 EXPECT_EQ(static_cast<long long>(mesh.vertices().size())-
           static_cast<long long>(mesh.edges().size())+
           static_cast<long long>(mesh.faces().size()),1LL);
 for (const BMFace* face:mesh.faces()) {
  const BMLoop* loop=face->loop;
  for (std::uint32_t i=0;i<face->degree;++i,loop=loop->next)
   for (const auto& uv:loop->uv) EXPECT_TRUE(finiteUv(uv));
 }
 expectValidGpuMesh(mesh);
 expectPositiveAreasAndFullTriangulation(mesh);
}
}

TEST(Bevel, ClampOverlapPreventsInversionOnCubeAllEdges) {
 const std::pair<std::uint32_t,double> cases[]={{1U,0.5},{3U,0.5},{3U,0.15}};
 for (const auto& [S,profile]:cases) {
  CubeFixture cube; addCubeUvs(cube.mesh);
  BevelOptions options; options.width=10.0; options.segments=S; options.profile=profile;
  options.clampOverlap=true;
  const auto result=bevelEdges(cube.mesh,allEdges(cube.mesh),options);
  EXPECT_TRUE(result.ok());
  if (!result.ok()) return;
  EXPECT_TRUE(result.effective_clamp_scale>0.0F);
  EXPECT_TRUE(result.effective_clamp_scale<0.2F);
  const auto report=cube.mesh.validateTopology();
  expectSolid(cube.mesh,cube.mesh.vertices().size(),cube.mesh.edges().size(),cube.mesh.faces().size());
  EXPECT_EQ(report.winding_conflicts,0u);
  expectInUnitBox(cube.mesh);
  EXPECT_FALSE(selfIntersects(cube.mesh));
 }
}

TEST(Bevel, ClampOverlapFixesExtremeConcaveMultiEdge) {
 {
  CubeFixture cube; addCubeUvs(cube.mesh);
  BevelOptions options; options.width=5.0; options.profile=0.15; options.segments=4;
  const auto result=bevelEdges(cube.mesh,{cubeEdge(cube,0,1),cubeEdge(cube,2,3),cubeEdge(cube,4,5)},options);
  EXPECT_TRUE(result.ok());
  if (!result.ok()) return;
  EXPECT_TRUE(result.effective_clamp_scale<1.0F);
  expectSolid(cube.mesh,cube.mesh.vertices().size(),cube.mesh.edges().size(),cube.mesh.faces().size());
  EXPECT_FALSE(selfIntersects(cube.mesh));
 }
 CubeFixture cube; addCubeUvs(cube.mesh);
 const MeshState before(cube.mesh);
 BevelOptions options; options.width=10.0; options.segments=3; options.clampOverlap=false;
 const auto result=bevelEdges(cube.mesh,allEdges(cube.mesh),options);
 EXPECT_FALSE(result.ok());
 EXPECT_EQ(static_cast<int>(result.status),static_cast<int>(BevelStatus::TopologyValidationFailed));
 EXPECT_EQ(result.effective_clamp_scale,1.0F);
 before.expectUnchanged(cube.mesh);
}

TEST(Bevel, OpenBoundaryFlatAndFoldedSheet) {
 // A: flat 2x2 grid, two collinear interior edges from border to border.
 for (const std::uint32_t S:{1U,3U}) {
  GridFixture grid(false);
  BevelOptions options; options.width=0.2; options.segments=S;
  const auto result=bevelEdges(grid.mesh,{grid.edge(1,4),grid.edge(4,7)},options);
  EXPECT_TRUE(result.ok());
  if (!result.ok()) return;
  expectOpenBevel(grid.mesh,9U+3U*S,4U+2U*S,8U+2U*S);
  for (const BMFace* face:grid.mesh.faces()) {
   const BMLoop* loop=face->loop;
   glm::dvec3 area{0.0,0.0,0.0};
   const glm::dvec3 origin=loop->vert->co;
   for (std::uint32_t i=0;i<face->degree;++i,loop=loop->next)
    area=area+glm::cross(loop->vert->co-origin,loop->next->vert->co-origin);
   EXPECT_TRUE(area.z>0.0);
  }
 }
 // B: two quads folded 90 degrees, bevel the hinge.
 for (const std::uint32_t S:{1U,4U}) {
  BMesh m;
  auto* a=m.addVertex({0,0,0}); auto* b=m.addVertex({0,1,0});
  auto* c=m.addVertex({1,0,0}); auto* d=m.addVertex({1,1,0});
  auto* e=m.addVertex({0,0,1}); auto* f=m.addVertex({0,1,1});
  BMVert* floor[]={a,c,d,b}; BMVert* wall[]={a,b,f,e};
  m.addFace(floor); m.addFace(wall);
  BevelOptions options; options.width=0.2; options.segments=S;
  const auto result=bevelEdges(m,{m.findEdge(m.handle(a),m.handle(b))},options);
  EXPECT_TRUE(result.ok());
  if (!result.ok()) return;
  expectOpenBevel(m,6U+2U*S,2U+S,6U+2U*S);
 }
 // C: bent grid, one pure boundary end and one interior valence-4 end.
 {
  GridFixture grid(true);
  BevelOptions options; options.width=0.2; options.segments=2;
  const auto result=bevelEdges(grid.mesh,{grid.edge(1,4)},options);
  EXPECT_TRUE(result.ok());
  if (!result.ok()) return;
  expectOpenBevel(grid.mesh,14U,7U,10U);
 }
 // D: boundary vertex of valence >= 4 (open cone). The selected edge has a
 // face across one slide edge only (spoke 1) or across both (spoke 2).
 const std::pair<int,int> fans[]={{4,1},{5,2}};
 for (const auto& [spokes,chosen]:fans) {
  const std::uint32_t S=2U;
  BMesh m;
  auto* apex=m.addVertex({0,0,0.6});
  std::vector<BMVert*> rim;
  for (int i=0;i<spokes;++i) {
   const double angle=0.8*i;
   rim.push_back(m.addVertex({std::cos(angle),std::sin(angle),0.0}));
  }
  for (int i=0;i+1<spokes;++i) {
   BMVert* face[]={apex,rim[static_cast<std::size_t>(i)],rim[static_cast<std::size_t>(i+1)]};
   m.addFace(face);
  }
  const std::size_t vertices=m.vertices().size();
  const std::size_t faces=m.faces().size();
  BevelOptions options; options.width=0.1; options.segments=S;
  const auto result=bevelEdges(m,{m.findEdge(m.handle(apex),m.handle(rim[static_cast<std::size_t>(chosen)]))},options);
  EXPECT_TRUE(result.ok());
  if (!result.ok()) return;
  // Apex is kept and capped; the rim end is a pure boundary end. The cap side
  // on a boundary spoke (spoke 1) adds one more boundary edge.
  const std::size_t boundary=static_cast<std::size_t>(spokes)+S+(chosen==1?2U:1U);
  expectOpenBevel(m,vertices-1U+2U*(S+1U),faces+S+1U,boundary);
 }
 // E: all four grid spokes, a 4-way interior corner with four boundary ends.
 {
  GridFixture grid(true);
  BevelOptions options; options.width=0.2; options.segments=2;
  const auto result=bevelEdges(grid.mesh,{grid.edge(1,4),grid.edge(3,4),grid.edge(4,5),grid.edge(4,7)},options);
  EXPECT_TRUE(result.ok());
  if (!result.ok()) return;
  const auto report=grid.mesh.validateTopology();
  EXPECT_EQ(report.winding_conflicts,0u); EXPECT_EQ(report.non_manifold_edges,0u);
  expectPositiveAreasAndFullTriangulation(grid.mesh);
 }
}

TEST(Bevel, RejectsBoundaryEdgeAsSelectedInput) {
 GridFixture grid(false);
 expectRejected(grid.mesh,{grid.edge(0,1)});
 // A boundary edge mixed with a valid one rejects the whole selection.
 expectRejected(grid.mesh,{grid.edge(1,4),grid.edge(6,7)});
 // Two beveled edges meeting at a boundary vertex are not supported.
 BMesh fan;
 auto* apex=fan.addVertex({0,0,0.6});
 std::vector<BMVert*> rim;
 for (int i=0;i<5;++i) rim.push_back(fan.addVertex({std::cos(0.8*i),std::sin(0.8*i),0.0}));
 for (int i=0;i<4;++i) {
  BMVert* face[]={apex,rim[static_cast<std::size_t>(i)],rim[static_cast<std::size_t>(i+1)]};
  fan.addFace(face);
 }
 expectRejected(fan,{fan.findEdge(fan.handle(apex),fan.handle(rim[1])),
                     fan.findEdge(fan.handle(apex),fan.handle(rim[2]))});
}
