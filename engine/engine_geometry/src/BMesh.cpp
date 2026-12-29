#include "aether/geometry/BMesh.hpp"
#include <algorithm>
#include <cmath>
#include <queue>
#include <unordered_set>
#include <stdexcept>
#include <utility>
namespace aether::geometry {
BMesh::BMesh(std::size_t) {}
BMesh::~BMesh() = default;

BMesh::BMesh(BMesh&& other) noexcept
    : vertPool_(std::move(other.vertPool_)), edgePool_(std::move(other.edgePool_)),
      loopPool_(std::move(other.loopPool_)), facePool_(std::move(other.facePool_)),
      verts_(std::move(other.verts_)), edges_(std::move(other.edges_)),
      loops_(std::move(other.loops_)), faces_(std::move(other.faces_)),
      edgeMap_(std::move(other.edgeMap_)), nextVert_(other.nextVert_),
      nextEdge_(other.nextEdge_), nextLoop_(other.nextLoop_), nextFace_(other.nextFace_),
      revision_(other.revision_), topologyRevision_(other.topologyRevision_) {
    other.nextVert_ = other.nextEdge_ = other.nextLoop_ = other.nextFace_ = 1;
    other.revision_ = other.topologyRevision_ = 1;
}

BMesh& BMesh::operator=(BMesh&& other) noexcept {
    if (this == &other) return *this;
    vertPool_ = std::move(other.vertPool_);
    edgePool_ = std::move(other.edgePool_);
    loopPool_ = std::move(other.loopPool_);
    facePool_ = std::move(other.facePool_);
    verts_ = std::move(other.verts_);
    edges_ = std::move(other.edges_);
    loops_ = std::move(other.loops_);
    faces_ = std::move(other.faces_);
    edgeMap_ = std::move(other.edgeMap_);
    nextVert_ = other.nextVert_;
    nextEdge_ = other.nextEdge_;
    nextLoop_ = other.nextLoop_;
    nextFace_ = other.nextFace_;
    revision_ = other.revision_;
    topologyRevision_ = other.topologyRevision_;
    other.nextVert_ = other.nextEdge_ = other.nextLoop_ = other.nextFace_ = 1;
    other.revision_ = other.topologyRevision_ = 1;
    return *this;
}

BMesh BMesh::clone() const {
    BMesh copy;
    std::unordered_map<const BMVert*, BMVert*> vertexMap;
    std::unordered_map<const BMEdge*, BMEdge*> edgeMap;
    std::unordered_map<const BMFace*, BMFace*> faceMap;
    std::unordered_map<const BMLoop*, BMLoop*> loopMap;
    vertexMap.reserve(verts_.size());
    edgeMap.reserve(edges_.size());
    faceMap.reserve(faces_.size());
    loopMap.reserve(loops_.size());

    for (const BMVert* source : verts_) {
        auto [target, slot] = copy.vertPool_.emplace();
        target->id = source->id;
        target->slot = slot;
        target->generation = copy.vertPool_.generation(slot);
        target->co = source->co;
        target->weights = source->weights;
        target->revision = source->revision;
        vertexMap.emplace(source, target);
        copy.verts_.push_back(target);
    }
    for (const BMEdge* source : edges_) {
        auto [target, slot] = copy.edgePool_.emplace();
        target->id = source->id;
        target->slot = slot;
        target->generation = copy.edgePool_.generation(slot);
        target->v0 = vertexMap.at(source->v0);
        target->v1 = vertexMap.at(source->v1);
        target->radialCount = source->radialCount;
        target->crease = source->crease;
        target->bevelWeight = source->bevelWeight;
        target->seam = source->seam;
        target->revision = source->revision;
        target->v0->diskEdges.push_back(target);
        target->v1->diskEdges.push_back(target);
        edgeMap.emplace(source, target);
        copy.edges_.push_back(target);
        const Index a = std::min(target->v0->id, target->v1->id);
        const Index b = std::max(target->v0->id, target->v1->id);
        copy.edgeMap_.emplace(EdgeKey{a, b}, target);
    }
    for (const BMFace* source : faces_) {
        auto [target, slot] = copy.facePool_.emplace();
        target->id = source->id;
        target->slot = slot;
        target->generation = copy.facePool_.generation(slot);
        target->degree = source->degree;
        target->normal = source->normal;
        target->selected = source->selected;
        target->revision = source->revision;
        faceMap.emplace(source, target);
        copy.faces_.push_back(target);
    }
    for (const BMLoop* source : loops_) {
        auto [target, slot] = copy.loopPool_.emplace();
        target->id = source->id;
        target->slot = slot;
        target->generation = copy.loopPool_.generation(slot);
        target->uv = source->uv;
        target->vert = vertexMap.at(source->vert);
        target->edge = edgeMap.at(source->edge);
        target->face = faceMap.at(source->face);
        loopMap.emplace(source, target);
        copy.loops_.push_back(target);
    }
    for (const BMLoop* source : loops_) {
        BMLoop* target = loopMap.at(source);
        target->next = loopMap.at(source->next);
        target->prev = loopMap.at(source->prev);
        target->radialNext = loopMap.at(source->radialNext);
        target->radialPrev = loopMap.at(source->radialPrev);
    }
    for (const BMEdge* source : edges_)
        edgeMap.at(source)->radial = source->radial ? loopMap.at(source->radial) : nullptr;
    for (const BMFace* source : faces_)
        faceMap.at(source)->loop = source->loop ? loopMap.at(source->loop) : nullptr;

    copy.nextVert_ = nextVert_;
    copy.nextEdge_ = nextEdge_;
    copy.nextLoop_ = nextLoop_;
    copy.nextFace_ = nextFace_;
    copy.revision_ = revision_;
    copy.topologyRevision_ = topologyRevision_;
    return copy;
}

std::size_t BMesh::EdgeKeyHash::operator()(const EdgeKey& k)const noexcept{return (static_cast<std::size_t>(k.a)<<32)^k.b;}
VertHandle BMesh::handle(const BMVert*p)const noexcept{return p?VertHandle{p->slot,p->generation}:VertHandle::invalid();}
EdgeHandle BMesh::handle(const BMEdge*p)const noexcept{return p?EdgeHandle{p->slot,p->generation}:EdgeHandle::invalid();}
FaceHandle BMesh::handle(const BMFace*p)const noexcept{return p?FaceHandle{p->slot,p->generation}:FaceHandle::invalid();}
LoopHandle BMesh::handle(const BMLoop*p)const noexcept{return p?LoopHandle{p->slot,p->generation}:LoopHandle::invalid();}
BMVert* BMesh::addVertex(const glm::dvec3&p){auto [v,i]=vertPool_.emplace();v->id=nextVert_++;v->slot=i;v->generation=vertPool_.generation(i);v->co=p;verts_.push_back(v);++revision_;++topologyRevision_;return v;}
VertHandle BMesh::createVertex(const glm::dvec3&p){return handle(addVertex(p));}
BMEdge* BMesh::findOrCreateEdge(BMVert*a,BMVert*b){if(!a||!b||a==b)throw std::invalid_argument("edge endpoints must be distinct");Index x=std::min(a->id,b->id),y=std::max(a->id,b->id);EdgeKey k{x,y};auto it=edgeMap_.find(k);if(it!=edgeMap_.end())return it->second;auto[e,i]=edgePool_.emplace();e->id=nextEdge_++;e->slot=i;e->generation=edgePool_.generation(i);e->v0=a;e->v1=b;a->diskEdges.push_back(e);b->diskEdges.push_back(e);edges_.push_back(e);edgeMap_[k]=e;return e;}
EdgeHandle BMesh::findEdge(VertHandle a,VertHandle b)const{auto*va=vertPool_.get(a.index,a.generation);auto*vb=vertPool_.get(b.index,b.generation);if(!va||!vb)return EdgeHandle::invalid();auto it=edgeMap_.find({std::min(va->id,vb->id),std::max(va->id,vb->id)});return it==edgeMap_.end()?EdgeHandle::invalid():handle(it->second);}
EdgeHandle BMesh::createEdge(VertHandle a,VertHandle b){auto*va=resolve(a);auto*vb=resolve(b);if(!va||!vb||va==vb)return EdgeHandle::invalid();auto*e=findOrCreateEdge(va,vb);++revision_;++topologyRevision_;return handle(e);}
BMFace* BMesh::addFace(std::span<BMVert* const>vs){if(vs.size()<3||vs.size()>65535)throw std::invalid_argument("invalid face degree");for(size_t i=0;i<vs.size();++i){if(!vs[i])throw std::invalid_argument("null vertex");for(size_t j=i+1;j<vs.size();++j)if(vs[i]==vs[j])throw std::invalid_argument("duplicate face vertex");}
 auto[f,fi]=facePool_.emplace();f->id=nextFace_++;f->slot=fi;f->generation=facePool_.generation(fi);f->degree=static_cast<uint32_t>(vs.size());faces_.push_back(f);std::vector<BMLoop*> ls;ls.reserve(vs.size());
 for(size_t i=0;i<vs.size();++i){auto[l,li]=loopPool_.emplace();l->id=nextLoop_++;l->slot=li;l->generation=loopPool_.generation(li);l->vert=vs[i];l->face=f;l->edge=findOrCreateEdge(vs[i],vs[(i+1)%vs.size()]);loops_.push_back(l);ls.push_back(l);}
 for(size_t i=0;i<ls.size();++i){auto*l=ls[i];l->next=ls[(i+1)%ls.size()];l->prev=ls[(i+ls.size()-1)%ls.size()];auto*e=l->edge;if(!e->radial){e->radial=l;l->radialNext=l->radialPrev=l;}else{auto*h=e->radial;auto*t=h->radialPrev;l->radialNext=h;l->radialPrev=t;t->radialNext=l;h->radialPrev=l;}++e->radialCount;}
 f->loop=ls.front();glm::dvec3 n(0);for(size_t i=0;i<vs.size();++i){auto&a=vs[i]->co;auto&b=vs[(i+1)%vs.size()]->co;n.x+=(a.y-b.y)*(a.z+b.z);n.y+=(a.z-b.z)*(a.x+b.x);n.z+=(a.x-b.x)*(a.y+b.y);}double len=glm::length(n);f->normal=len>1e-15?n/len:glm::dvec3(0);++revision_;++topologyRevision_;return f;}
FaceHandle BMesh::createFace(std::span<const VertHandle> hs){std::vector<BMVert*>v;for(auto h:hs){auto*p=resolve(h);if(!p)return FaceHandle::invalid();v.push_back(p);}try{return handle(addFace(v));}catch(...){return FaceHandle::invalid();}}
void BMesh::unlinkLoop(BMLoop*l){if(!l||!l->edge)return;auto*e=l->edge;if(e->radialCount==1){e->radial=nullptr;e->radialCount=0;}else{l->radialPrev->radialNext=l->radialNext;l->radialNext->radialPrev=l->radialPrev;if(e->radial==l)e->radial=l->radialNext;--e->radialCount;}loopPool_.erase(l->slot);loops_.erase(std::remove(loops_.begin(),loops_.end(),l),loops_.end());}
bool BMesh::killFace(FaceHandle h){auto*f=resolve(h);if(!f)return false;auto*l=f->loop;for(uint32_t i=0;i<f->degree;++i){auto*n=l->next;unlinkLoop(l);l=n;}facePool_.erase(f->slot);faces_.erase(std::remove(faces_.begin(),faces_.end(),f),faces_.end());++revision_;++topologyRevision_;return true;}
bool BMesh::killEdge(EdgeHandle h){auto*e=resolve(h);if(!e||e->radialCount)return false;EdgeKey k{std::min(e->v0->id,e->v1->id),std::max(e->v0->id,e->v1->id)};edgeMap_.erase(k);for(auto*v:{e->v0,e->v1})v->diskEdges.erase(std::remove(v->diskEdges.begin(),v->diskEdges.end(),e),v->diskEdges.end());edgePool_.erase(e->slot);edges_.erase(std::remove(edges_.begin(),edges_.end(),e),edges_.end());++revision_;++topologyRevision_;return true;}
bool BMesh::killVertex(VertHandle h){auto*v=resolve(h);if(!v)return false;if(!v->diskEdges.empty())return false;vertPool_.erase(v->slot);verts_.erase(std::remove(verts_.begin(),verts_.end(),v),verts_.end());++revision_;++topologyRevision_;return true;}
bool BMesh::killFaces(std::span<const FaceHandle>hs){bool all=true;std::unordered_set<const BMFace*>deadFaces;std::unordered_set<const BMLoop*>deadLoops;
 for(auto h:hs){auto*f=resolve(h);if(!f){all=false;continue;}auto*l=f->loop;for(uint32_t i=0;i<f->degree;++i){auto*n=l->next;auto*e=l->edge;if(e->radialCount==1){e->radial=nullptr;e->radialCount=0;}else{l->radialPrev->radialNext=l->radialNext;l->radialNext->radialPrev=l->radialPrev;if(e->radial==l)e->radial=l->radialNext;--e->radialCount;}deadLoops.insert(l);loopPool_.erase(l->slot);l=n;}deadFaces.insert(f);facePool_.erase(f->slot);++revision_;}
 std::erase_if(loops_,[&](const BMLoop*l){return deadLoops.contains(l);});std::erase_if(faces_,[&](const BMFace*f){return deadFaces.contains(f);});if(!deadFaces.empty())++topologyRevision_;return all;}
bool BMesh::killEdges(std::span<const EdgeHandle>hs){bool all=true;std::unordered_set<const BMEdge*>dead;
 for(auto h:hs){auto*e=resolve(h);if(!e||e->radialCount){all=false;continue;}edgeMap_.erase({std::min(e->v0->id,e->v1->id),std::max(e->v0->id,e->v1->id)});for(auto*v:{e->v0,e->v1})std::erase(v->diskEdges,e);dead.insert(e);edgePool_.erase(e->slot);++revision_;}
 std::erase_if(edges_,[&](const BMEdge*e){return dead.contains(e);});if(!dead.empty())++topologyRevision_;return all;}
bool BMesh::killVertices(std::span<const VertHandle>hs){bool all=true;std::unordered_set<const BMVert*>dead;
 for(auto h:hs){auto*v=resolve(h);if(!v||!v->diskEdges.empty()){all=false;continue;}dead.insert(v);vertPool_.erase(v->slot);++revision_;}
 std::erase_if(verts_,[&](const BMVert*v){return dead.contains(v);});if(!dead.empty())++topologyRevision_;return all;}
VertHandle BMesh::splitEdge(EdgeHandle h,float factor){auto*e=resolve(h);if(!e||factor<=0||factor>=1)return VertHandle::invalid();auto oldEdgeHandle=h;auto*a=e->v0;auto*b=e->v1;auto*nv=addVertex(a->co+(b->co-a->co)*static_cast<double>(factor));nv->weights.resize(std::max(a->weights.size(),b->weights.size()));for(size_t i=0;i<nv->weights.size();++i){float x=i<a->weights.size()?a->weights[i]:0,y=i<b->weights.size()?b->weights[i]:0;nv->weights[i]=x+(y-x)*factor;}
 std::vector<BMFace*> affected;auto*l=e->radial;for(uint32_t i=0;i<e->radialCount;++i){affected.push_back(l->face);l=l->radialNext;}for(auto*f:affected){std::vector<BMVert*> vs;std::vector<std::vector<glm::dvec2>> uv;auto*cur=f->loop;for(uint32_t i=0;i<f->degree;++i){vs.push_back(cur->vert);uv.push_back(cur->uv);if(cur->edge==e){vs.push_back(nv);std::vector<glm::dvec2> mid;if(cur->uv.size()&&cur->next->uv.size()){size_t n=std::min(cur->uv.size(),cur->next->uv.size());for(size_t j=0;j<n;++j)mid.push_back(cur->uv[j]+(cur->next->uv[j]-cur->uv[j])*static_cast<double>(factor));}uv.push_back(std::move(mid));}cur=cur->next;}killFace(handle(f));auto*nf=addFace(vs);auto*nl=nf->loop;for(size_t i=0;i<uv.size();++i,nl=nl->next)nl->uv=uv[i];}
 // Remove the now-unused original edge if it survived as an orphan.
 if(auto*old=resolve(oldEdgeHandle);old&&old->radialCount==0){killEdge(oldEdgeHandle);}
 ++revision_;return handle(nv);}
bool BMesh::joinEdgeKillVert(VertHandle h){
 auto* v=resolve(h); if(!v) return false;
 std::vector<BMEdge*> incident=v->diskEdges; if(incident.size()!=2) return false;
 auto* e0=incident[0]; auto* e1=incident[1];
 BMVert* u=e0->v0==v?e0->v1:e0->v0; BMVert* w=e1->v0==v?e1->v1:e1->v0;
 if(!u||!w||u==w) return false;
 auto duplicate=findEdge(handle(u),handle(w)); if(duplicate) return false;
 if(e0->radialCount>2||e1->radialCount>2) return false;
 std::vector<BMLoop*> atV;
 for(auto* e:{e0,e1}){ auto* l=e->radial; for(uint32_t i=0;i<e->radialCount;++i){ if(l->vert==v) atV.push_back(l); l=l->radialNext; } }
 for(auto* l:atV) if(l->face && l->face->degree<=3) return false;
 BMeshTransaction tx(*this);
 auto* merged=findOrCreateEdge(u,w); merged->crease=std::max(e0->crease,e1->crease); merged->bevelWeight=std::max(e0->bevelWeight,e1->bevelWeight); merged->seam=e0->seam||e1->seam;
 auto detach=[&](BMLoop* l){ auto* e=l->edge; if(!e||!e->radialCount) return; if(e->radialCount==1){e->radial=nullptr;e->radialCount=0;}else{l->radialPrev->radialNext=l->radialNext;l->radialNext->radialPrev=l->radialPrev;if(e->radial==l)e->radial=l->radialNext;--e->radialCount;} };
 auto attach=[&](BMLoop* l){ auto* e=l->edge; if(!e->radial){e->radial=l;l->radialNext=l->radialPrev=l;}else{auto* head=e->radial;auto* tail=head->radialPrev;l->radialNext=head;l->radialPrev=tail;tail->radialNext=l;head->radialPrev=l;}++e->radialCount; };
 for(auto* l:atV){ auto* prev=l->prev; auto* next=l->next; auto* face=l->face; if(!prev||!next||prev->vert==next->vert) return false;
   detach(prev); detach(l); prev->edge=merged; attach(prev);
   prev->next=next; next->prev=prev; if(face->loop==l) face->loop=next; --face->degree; ++face->revision;
   loopPool_.erase(l->slot); loops_.erase(std::remove(loops_.begin(),loops_.end(),l),loops_.end());
 }
 // The two original edges must now be unused; remove them from endpoint adjacency and storage.
 for(auto* e:{e0,e1}){ if(e->radialCount!=0) return false; EdgeKey key{std::min(e->v0->id,e->v1->id),std::max(e->v0->id,e->v1->id)}; edgeMap_.erase(key); for(auto* endpoint:{e->v0,e->v1}) endpoint->diskEdges.erase(std::remove(endpoint->diskEdges.begin(),endpoint->diskEdges.end(),e),endpoint->diskEdges.end()); edgePool_.erase(e->slot); edges_.erase(std::remove(edges_.begin(),edges_.end(),e),edges_.end()); }
 if(!killVertex(h)) { return false; }
 ++revision_; ++topologyRevision_; tx.commit(); return true;
}
bool BMesh::collapseOrJoinEdge(EdgeHandle h){auto*e=resolve(h);if(!e)return false;BMVert*v=e->v0;return joinEdgeKillVert(handle(v));}
bool BMesh::flipFaceWinding(FaceHandle h){
 auto* f=resolve(h); if(!f||!f->loop||f->degree<3) return false;
 const uint32_t k=f->degree;
 std::vector<BMLoop*> loops; std::vector<BMEdge*> oldEdges;
 loops.reserve(k); oldEdges.reserve(k);
 auto* cur=f->loop;
 for(uint32_t i=0;i<k;++i){ if(!cur||cur->face!=f||!cur->edge) return false; loops.push_back(cur); oldEdges.push_back(cur->edge); cur=cur->next; }
 if(cur!=f->loop) return false;
 // Phase A: unlink every loop while all old edge assignments are intact.
 for(uint32_t i=0;i<k;++i){
   auto* e=oldEdges[i]; auto* l=loops[i];
   if(e->radialCount==0||!l->radialNext||!l->radialPrev) return false;
   if(l->radialNext==l){ e->radial=nullptr; e->radialCount=0; }
   else { if(e->radial==l) e->radial=l->radialNext; l->radialPrev->radialNext=l->radialNext; l->radialNext->radialPrev=l->radialPrev; --e->radialCount; }
   l->radialNext=nullptr; l->radialPrev=nullptr;
 }
 // Phase B: rewire solely from the captured loop/edge arrays.
 for(uint32_t i=0;i<k;++i){
   const uint32_t prev=(i+k-1)%k, next=(i+1)%k;
   loops[i]->next=loops[prev]; loops[i]->prev=loops[next]; loops[i]->edge=oldEdges[prev];
 }
 // Phase C: relink all loops after every edge assignment is final.
 for(uint32_t i=0;i<k;++i){
   auto* l=loops[i]; auto* e=l->edge;
   if(!e->radial){ e->radial=l; l->radialNext=l->radialPrev=l; }
   else { auto* head=e->radial; auto* tail=head->radialPrev; l->radialNext=head; l->radialPrev=tail; tail->radialNext=l; head->radialPrev=l; }
   ++e->radialCount;
 }
 for(auto* l:loops){
   if(!l->next||!l->edge||!((l->edge->v0==l->vert&&l->edge->v1==l->next->vert)||(l->edge->v1==l->vert&&l->edge->v0==l->next->vert))) return false;
   uint32_t seen=0; auto* r=l->edge->radial; if(!r) return false;
   do { if(r==l) ++seen; r=r->radialNext; } while(r&&r!=l->edge->radial&&seen<=1);
   if(seen!=1) return false;
 }
 f->loop=loops.front(); f->normal=glm::dvec3(-f->normal.x,-f->normal.y,-f->normal.z); ++f->revision; ++revision_; ++topologyRevision_; return true;
}
bool BMesh::recalcNormalsConsistent(){
 std::unordered_map<BMFace*,bool> shouldFlip; std::vector<BMFace*> flipList;
 for(auto* seed:faces_){
   if(shouldFlip.contains(seed)) continue;
   std::queue<BMFace*> q; shouldFlip.emplace(seed,false); q.push(seed);
   while(!q.empty()){
     auto* f=q.front(); q.pop(); auto* l=f->loop;
     for(uint32_t i=0;i<f->degree;++i,l=l->next){
       auto* e=l->edge; if(!e||e->radialCount!=2||!e->radial) continue;
       BMLoop* other=nullptr; auto* r=e->radial;
       if(r==l) other=r->radialNext; else if(r->radialNext==l) other=r; else continue;
       if(!other||other->face==f) continue;
       const bool sameDirection=(l->vert==other->vert);
       const bool target=sameDirection?!shouldFlip[f]:shouldFlip[f];
       auto it=shouldFlip.find(other->face);
       if(it==shouldFlip.end()){ shouldFlip.emplace(other->face,target); q.push(other->face); }
     }
   }
 }
 for(const auto& entry:shouldFlip) if(entry.second) flipList.push_back(entry.first);
 bool changed=false;
 for(auto* f:flipList) if(flipFaceWinding(handle(f))) changed=true;
 return changed;
}
void BMesh::setVertex(BMVert&v,const glm::dvec3&p){v.co=p;++v.revision;++revision_;for(auto*e:edges_)if(e->v0==&v||e->v1==&v)++e->revision;for(auto*f:faces_){auto*l=f->loop;for(uint32_t i=0;i<f->degree;++i,l=l->next)if(l->vert==&v){++f->revision;break;}}}
void BMesh::markFaceDirty(BMFace&f){++f.revision;++revision_;}
bool BMesh::extrudeFace(BMFace&f,const glm::dvec3&off,BMFace*&top){if(f.degree<3||!f.loop)return false;std::vector<BMVert*>old;auto*l=f.loop;for(uint32_t i=0;i<f.degree;++i,l=l->next)old.push_back(l->vert);std::vector<BMVert*>dup;for(auto*v:old)dup.push_back(addVertex(v->co+off));top=addFace(dup);for(size_t i=0;i<old.size();++i){size_t j=(i+1)%old.size();BMVert*q[4]={old[i],old[j],dup[j],dup[i]};addFace(std::span<BMVert*const>(q,4));}++f.revision;++revision_;return true;}
TopologyReport BMesh::validateTopology()const{TopologyReport r;std::unordered_set<const BMFace*> seen;for(auto*f:faces_){if(!f->loop||f->degree<3){++r.degenerate_faces;r.is_valid=false;continue;}std::unordered_set<const BMVert*> unique;auto*l=f->loop;bool bad=false;for(uint32_t i=0;i<f->degree;++i){if(!l||!l->next||!l->prev||l->next->prev!=l||l->prev->next!=l||l->face!=f||!l->edge){bad=true;break;}unique.insert(l->vert);l=l->next;}if(bad||l!=f->loop){r.is_valid=false;}if(unique.size()<3||unique.size()!=f->degree)++r.degenerate_faces;}
 std::unordered_map<const BMFace*,std::vector<const BMFace*>> adj;for(auto*e:edges_){if(!e->v0||!e->v1||e->v0==e->v1)++r.degenerate_edges;uint32_t count=0;auto*l=e->radial;if(!l){if(e->radialCount)++r.broken_radial_cycles;}else{auto*start=l;do{if(!l||l->edge!=e||!l->radialNext||!l->radialPrev||l->radialNext->radialPrev!=l||l->radialPrev->radialNext!=l){++r.broken_radial_cycles;break;}++count;l=l->radialNext;if(count>e->radialCount+1){++r.broken_radial_cycles;break;}}while(l!=start);if(count!=e->radialCount)++r.broken_radial_cycles;}
 if(e->radialCount==0)++r.wire_edges;else if(e->radialCount==1)++r.boundary_edges;else if(e->radialCount==2)++r.manifold_edges;else ++r.non_manifold_edges;
 if(e->radialCount==2&&e->radial){auto*a=e->radial;auto*b=a->radialNext;if(a->vert==b->vert)++r.winding_conflicts;adj[a->face].push_back(b->face);adj[b->face].push_back(a->face);}}
 for(auto*v:verts_){for(auto*e:v->diskEdges)if(!e||(e->v0!=v&&e->v1!=v))++r.broken_disk_cycles;}for(auto*e:edges_){if(std::count(e->v0->diskEdges.begin(),e->v0->diskEdges.end(),e)!=1||std::count(e->v1->diskEdges.begin(),e->v1->diskEdges.end(),e)!=1)++r.broken_disk_cycles;}
 for(auto*f:faces_)if(!seen.contains(f)){++r.connected_components;std::queue<const BMFace*>q;q.push(f);seen.insert(f);while(!q.empty()){auto*x=q.front();q.pop();for(auto*y:adj[x])if(seen.insert(y).second)q.push(y);}}
 if(r.broken_radial_cycles||r.broken_disk_cycles||r.degenerate_edges||r.degenerate_faces){r.is_valid=false;}
 return r;}
ValidationReport BMesh::validate(bool closed)const{ValidationReport out;auto t=validateTopology();if(!t.is_valid){out.valid=false;out.errors.push_back("topology integrity failure");}if(t.non_manifold_edges){out.valid=false;out.errors.push_back("non-manifold edge");}if(closed&&t.boundary_edges){out.valid=false;out.errors.push_back("boundary edge in closed mesh");}return out;}
std::vector<BMVert*> BMesh::vertices()const{return verts_;}std::vector<BMEdge*> BMesh::edges()const{return edges_;}std::vector<BMFace*> BMesh::faces()const{return faces_;}
BMeshTransaction::BMeshTransaction(BMesh& m)
 : mesh_(m), vertsSnap_(m.vertPool_.captureSnapshot()), edgesSnap_(m.edgePool_.captureSnapshot()),
   loopsSnap_(m.loopPool_.captureSnapshot()), facesSnap_(m.facePool_.captureSnapshot()),
   verts_(m.verts_), edges_(m.edges_), loops_(m.loops_), faces_(m.faces_), edgeMap_(m.edgeMap_),
   nextVert_(m.nextVert_), nextEdge_(m.nextEdge_), nextLoop_(m.nextLoop_), nextFace_(m.nextFace_), revision_(m.revision_), topologyRevision_(m.topologyRevision_) {}
BMeshTransaction::~BMeshTransaction(){if(!committed_)rollback();}
void BMeshTransaction::rollback(){
 if(committed_) return;
 mesh_.vertPool_.restoreSnapshot(vertsSnap_); mesh_.edgePool_.restoreSnapshot(edgesSnap_);
 mesh_.loopPool_.restoreSnapshot(loopsSnap_); mesh_.facePool_.restoreSnapshot(facesSnap_);
 mesh_.verts_=verts_; mesh_.edges_=edges_; mesh_.loops_=loops_; mesh_.faces_=faces_; mesh_.edgeMap_=edgeMap_;
 mesh_.nextVert_=nextVert_; mesh_.nextEdge_=nextEdge_; mesh_.nextLoop_=nextLoop_; mesh_.nextFace_=nextFace_; mesh_.revision_=revision_; mesh_.topologyRevision_=topologyRevision_;
 committed_=true;
}

}
