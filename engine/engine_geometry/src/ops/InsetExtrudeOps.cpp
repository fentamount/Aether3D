#include "aether/geometry/InsetExtrudeOps.hpp"
#include "aether/geometry/Triangulation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace aether::geometry {
namespace {

using UvSet = std::vector<glm::dvec2>;  // one entry per UV layer
using Points = std::vector<glm::dvec3>;

constexpr double kExtrudeMinArea = 1e-12;
constexpr double kInsetMinArea = 1e-7;
constexpr double kMinEdgeRatio = 0.05;
constexpr double kMaxMiter = 3.0;
constexpr int kMaxBackoff = 8;

// ------------------------------------------------------------------ geometry

bool finite(const glm::dvec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

glm::dvec3 newell(const Points& p) {
    glm::dvec3 n(0.0);
    for (std::size_t i = 0; i < p.size(); ++i) {
        const glm::dvec3& a = p[i];
        const glm::dvec3& b = p[(i + 1) % p.size()];
        n.x += (a.y - b.y) * (a.z + b.z);
        n.y += (a.z - b.z) * (a.x + b.x);
        n.z += (a.x - b.x) * (a.y + b.y);
    }
    return n;
}

glm::dvec3 unitOrZero(const glm::dvec3& v) {
    const double len = glm::length(v);
    return len > 1e-12 ? v / len : glm::dvec3(0.0);
}

// Runs the kernel's ear clipper on bare positions; yields corner indices.
bool triangulate(const Points& p, std::vector<std::array<std::size_t, 3>>& out) {
    out.clear();
    const std::size_t n = p.size();
    if (n < 3) return false;
    std::vector<BMVert> verts(n);
    std::vector<BMLoop> loops(n);
    for (std::size_t i = 0; i < n; ++i) {
        verts[i].co = p[i];
        loops[i].vert = &verts[i];
        loops[i].next = &loops[(i + 1) % n];
        loops[i].prev = &loops[(i + n - 1) % n];
    }
    BMFace face;
    face.loop = loops.data();
    face.degree = static_cast<std::uint32_t>(n);
    std::vector<std::array<BMVert*, 3>> tris;
    if (!triangulateFaceEarClip(face, tris) || tris.size() != n - 2) return false;
    for (const auto& t : tris)
        out.push_back({static_cast<std::size_t>(t[0] - verts.data()),
                       static_cast<std::size_t>(t[1] - verts.data()),
                       static_cast<std::size_t>(t[2] - verts.data())});
    return true;
}

// Proper (strict) crossing of segments ab and cd seen along `n`.
bool crosses(const glm::dvec3& a, const glm::dvec3& b, const glm::dvec3& c, const glm::dvec3& d,
             const glm::dvec3& n) {
    auto side = [&n](const glm::dvec3& p, const glm::dvec3& q, const glm::dvec3& r) {
        const double s = glm::dot(glm::cross(q - p, r - p), n);
        return s > 1e-12 ? 1 : (s < -1e-12 ? -1 : 0);
    };
    return side(a, b, c) * side(a, b, d) < 0 && side(c, d, a) * side(c, d, b) < 0;
}

bool isSimple(const Points& p, const glm::dvec3& n) {
    const std::size_t k = p.size();
    for (std::size_t i = 0; i < k; ++i)
        for (std::size_t j = i + 2; j < k; ++j) {
            if (i == 0 && j == k - 1) continue;
            if (crosses(p[i], p[i + 1], p[j], p[(j + 1) % k], n)) return false;
        }
    return true;
}

// Whether `after` is an acceptable deformation of polygon `before`.
bool deformationOk(const Points& before, const Points& after, double minEdgeRatio,
                   double minNormalDot) {
    const std::size_t k = before.size();
    for (std::size_t i = 0; i < k; ++i) {
        const glm::dvec3 oldEdge = before[(i + 1) % k] - before[i];
        const glm::dvec3 newEdge = after[(i + 1) % k] - after[i];
        if (!(glm::dot(newEdge, oldEdge) > minEdgeRatio * glm::dot(oldEdge, oldEdge)))
            return false;
    }
    const glm::dvec3 nOld = unitOrZero(newell(before));
    const glm::dvec3 nv = newell(after);
    if (!(0.5 * glm::length(nv) > kInsetMinArea)) return false;
    if (!(glm::dot(unitOrZero(nv), nOld) > minNormalDot)) return false;
    std::vector<std::array<std::size_t, 3>> tris;
    return triangulate(after, tris) && isSimple(after, nOld);
}

// Largest scale <= `scale` keeping every edge at >= kMinEdgeRatio of its direction.
double edgeBound(const Points& p, const Points& disp, double scale) {
    for (std::size_t i = 0; i < p.size(); ++i) {
        const std::size_t j = (i + 1) % p.size();
        const glm::dvec3 e = p[j] - p[i];
        const double k = glm::dot(disp[j] - disp[i], e);
        if (k < 0.0)
            scale = std::min(scale, 0.999 * (1.0 - kMinEdgeRatio) * glm::dot(e, e) / -k);
    }
    return scale;
}

Points displaced(const Points& p, const Points& disp, double scale) {
    Points out;
    out.reserve(p.size());
    for (std::size_t i = 0; i < p.size(); ++i) out.push_back(p[i] + disp[i] * scale);
    return out;
}

// Offset direction per unit thickness for two inward edge perpendiculars.
glm::dvec3 miter(const glm::dvec3& a, const glm::dvec3& b, bool even) {
    const glm::dvec3 sum = a + b;
    if (!(glm::length(sum) > 1e-9)) return b;
    if (!even) return unitOrZero(sum);
    const double denom = 1.0 + glm::dot(a, b);
    if (!(denom > 1e-12)) return unitOrZero(sum) * kMaxMiter;
    const glm::dvec3 m = sum / denom;
    const double len = glm::length(m);
    return len > kMaxMiter ? m * (kMaxMiter / len) : m;
}

// ------------------------------------------------------------------ snapshot

struct FaceData {
    FaceHandle handle;
    BMFace* face = nullptr;
    std::vector<BMVert*> v;
    std::vector<BMEdge*> e;  // e[i] joins v[i] and v[i+1]
    std::vector<UvSet> uv;
    Points p;
    glm::dvec3 n{};
    bool selected = false;

    std::size_t size() const { return v.size(); }
    std::size_t next(std::size_t i) const { return (i + 1) % v.size(); }
    std::size_t prev(std::size_t i) const { return (i + v.size() - 1) % v.size(); }
};

bool snapshotFace(BMesh& mesh, BMFace& face, FaceData& out) {
    out.handle = mesh.handle(&face);
    out.face = &face;
    out.selected = face.selected;
    BMLoop* l = face.loop;
    for (uint32_t i = 0; i < face.degree; ++i, l = l->next) {
        if (!finite(l->vert->co)) return false;
        out.v.push_back(l->vert);
        out.e.push_back(l->edge);
        out.uv.push_back(l->uv);
        out.p.push_back(l->vert->co);
    }
    const glm::dvec3 n = newell(out.p);
    const double len = glm::length(n);
    if (!(len > 1e-15)) return false;
    out.n = n / len;
    return true;
}

// Deduplicated and ordered by face id, so results do not depend on input order.
bool snapshotSelection(BMesh& mesh, const std::vector<FaceHandle>& handles,
                       std::vector<FaceData>& out, std::string& error) {
    if (handles.empty()) {
        error = "No faces selected";
        return false;
    }
    std::map<Index, BMFace*> byId;
    for (const FaceHandle h : handles) {
        BMFace* f = mesh.resolve(h);
        if (!f) {
            error = "Stale or invalid face handle";
            return false;
        }
        byId.emplace(f->id, f);
    }
    out.reserve(byId.size());
    for (const auto& entry : byId) {
        FaceData data;
        if (!snapshotFace(mesh, *entry.second, data)) {
            error = "Selected face is degenerate or non-finite";
            return false;
        }
        out.push_back(std::move(data));
    }
    return true;
}

struct EdgeUse {
    uint32_t count = 0;
    std::size_t face = 0;  // first selected face using the edge
};
using EdgeUses = std::unordered_map<const BMEdge*, EdgeUse>;

EdgeUses countUses(const std::vector<FaceData>& faces) {
    EdgeUses uses;
    for (std::size_t f = 0; f < faces.size(); ++f)
        for (const BMEdge* e : faces[f].e) {
            EdgeUse& u = uses[e];
            if (u.count++ == 0) u.face = f;
        }
    return uses;
}

// Faces connected through shared edges, in order of their lowest face id.
std::vector<std::vector<std::size_t>> islandsOf(const std::vector<FaceData>& faces,
                                                const EdgeUses& uses) {
    std::vector<std::size_t> parent(faces.size());
    for (std::size_t i = 0; i < parent.size(); ++i) parent[i] = i;
    auto find = [&parent](std::size_t i) {
        while (parent[i] != i) i = parent[i] = parent[parent[i]];
        return i;
    };
    for (std::size_t f = 0; f < faces.size(); ++f)
        for (const BMEdge* e : faces[f].e) {
            const std::size_t a = find(f), b = find(uses.at(e).face);
            if (a != b) parent[std::max(a, b)] = std::min(a, b);
        }
    std::vector<std::vector<std::size_t>> out;
    std::unordered_map<std::size_t, std::size_t> slot;
    for (std::size_t f = 0; f < faces.size(); ++f) {
        const auto it = slot.emplace(find(f), out.size()).first;
        if (it->second == out.size()) out.emplace_back();
        out[it->second].push_back(f);
    }
    return out;
}

// Area-independent sum of face normals at every vertex of the listed faces.
std::unordered_map<const BMVert*, glm::dvec3> vertexNormalSums(
    const std::vector<FaceData>& faces, const std::vector<std::size_t>& ids) {
    std::unordered_map<const BMVert*, glm::dvec3> sums;
    for (const std::size_t f : ids)
        for (const BMVert* v : faces[f].v) {
            glm::dvec3& s = sums.emplace(v, glm::dvec3(0.0)).first->second;
            s = s + faces[f].n;
        }
    return sums;
}

// ------------------------------------------------------------------ sampling

// Barycentric lookup of UVs and weights over an original face.
class Sampler {
public:
    bool init(const FaceData& face) {
        face_ = &face;
        if (!triangulate(face.p, tris_)) return false;
        for (const BMVert* v : face.v) weights_.push_back(v->weights);
        return true;
    }

    // UVs are extrapolated when clampUv is false; weights are always clamped.
    void sample(const glm::dvec3& point, bool clampUv, UvSet& uv,
                std::vector<float>* weights) const {
        std::array<std::size_t, 3> best = tris_.front();
        std::array<double, 3> bary{1.0, 0.0, 0.0};
        double bestOutside = -1.0;
        for (const auto& t : tris_) {
            const glm::dvec3 a = face_->p[t[0]];
            const glm::dvec3 e1 = face_->p[t[1]] - a, e2 = face_->p[t[2]] - a, d = point - a;
            const double d11 = glm::dot(e1, e1), d12 = glm::dot(e1, e2), d22 = glm::dot(e2, e2);
            const double det = d11 * d22 - d12 * d12;
            if (!(det > 1e-24)) continue;
            const double x = glm::dot(d, e1), y = glm::dot(d, e2);
            const double b = (d22 * x - d12 * y) / det, c = (d11 * y - d12 * x) / det;
            const std::array<double, 3> w{1.0 - b - c, b, c};
            double outside = 0.0;
            for (const double value : w) outside += std::max(0.0, -value);
            if (bestOutside < 0.0 || outside < bestOutside) {
                bestOutside = outside;
                best = t;
                bary = w;
            }
        }
        std::array<double, 3> inside{};
        double total = 0.0;
        for (std::size_t i = 0; i < 3; ++i) total += inside[i] = std::clamp(bary[i], 0.0, 1.0);
        for (double& value : inside) value /= total;  // total >= 1 since bary sums to 1

        const auto& uvBary = clampUv ? inside : bary;
        const UvSet &u0 = face_->uv[best[0]], &u1 = face_->uv[best[1]], &u2 = face_->uv[best[2]];
        uv.clear();
        for (std::size_t l = 0; l < std::min({u0.size(), u1.size(), u2.size()}); ++l)
            uv.push_back(u0[l] * uvBary[0] + u1[l] * uvBary[1] + u2[l] * uvBary[2]);

        if (!weights) return;
        std::size_t groups = 0;
        for (const std::size_t i : best) groups = std::max(groups, weights_[i].size());
        weights->assign(groups, 0.0f);
        for (std::size_t g = 0; g < groups; ++g) {
            double sum = 0.0;
            for (std::size_t i = 0; i < 3; ++i) {
                const auto& w = weights_[best[i]];
                if (g < w.size() && std::isfinite(w[g])) sum += inside[i] * w[g];
            }
            (*weights)[g] = static_cast<float>(sum);
        }
    }

private:
    const FaceData* face_ = nullptr;
    std::vector<std::array<std::size_t, 3>> tris_;
    std::vector<std::vector<float>> weights_;
};

// ------------------------------------------------------------------ topology

struct NewFace {
    std::vector<BMVert*> v;
    std::vector<UvSet> uv;
    bool cap = false;
    bool selected = false;

    void reverse() {
        std::reverse(v.begin(), v.end());
        std::reverse(uv.begin(), uv.end());
    }
};

BMFace* build(BMesh& mesh, const NewFace& spec) {
    std::vector<VertHandle> handles;
    handles.reserve(spec.v.size());
    for (const BMVert* v : spec.v) handles.push_back(mesh.handle(v));
    BMFace* face = mesh.resolve(mesh.createFace(handles));
    if (!face) return nullptr;
    BMLoop* loop = face->loop;
    for (const UvSet& uv : spec.uv) {
        loop->uv = uv;
        loop = loop->next;
    }
    face->selected = spec.selected;
    return face;
}

struct EdgeAttr {
    BMVert* a;
    BMVert* b;
    float crease;
    float bevelWeight;
    bool seam;
};

// Remembers the attributes of `from` for the edge a-b, applied after rebuilding.
void carry(std::vector<EdgeAttr>& out, const BMEdge& from, BMVert* a, BMVert* b) {
    if (from.seam || from.crease != 0.0f || from.bevelWeight != 0.0f)
        out.push_back({a, b, from.crease, from.bevelWeight, from.seam});
}

void applyAttributes(BMesh& mesh, const std::vector<EdgeAttr>& attributes) {
    for (const EdgeAttr& at : attributes)
        if (BMEdge* e = mesh.resolve(mesh.findEdge(mesh.handle(at.a), mesh.handle(at.b)))) {
            e->crease = at.crease;
            e->bevelWeight = at.bevelWeight;
            e->seam = at.seam;
        }
}

// Removes the edges and vertices that the dead faces no longer need.
struct Orphans {
    std::vector<EdgeHandle> edges;
    std::vector<VertHandle> verts;
    std::unordered_set<const BMEdge*> seenEdges;
    std::unordered_set<const BMVert*> seenVerts;

    void add(const BMesh& mesh, const FaceData& f) {
        for (const BMEdge* e : f.e)
            if (seenEdges.insert(e).second) edges.push_back(mesh.handle(e));
        for (const BMVert* v : f.v)
            if (seenVerts.insert(v).second) verts.push_back(mesh.handle(v));
    }

    bool sweep(BMesh& mesh) const {
        std::vector<EdgeHandle> deadEdges;
        for (const EdgeHandle h : edges)
            if (const BMEdge* e = mesh.resolve(h); e && e->radialCount == 0) deadEdges.push_back(h);
        if (!mesh.killEdges(deadEdges)) return false;
        std::vector<VertHandle> deadVerts;
        for (const VertHandle h : verts)
            if (const BMVert* v = mesh.resolve(h); v && v->diskEdges.empty()) deadVerts.push_back(h);
        return mesh.killVertices(deadVerts);
    }
};

// Updates cached normals after vertices were moved in place.
void refresh(BMesh& mesh, BMFace& face) {
    Points p;
    BMLoop* l = face.loop;
    for (uint32_t i = 0; i < face.degree; ++i, l = l->next) p.push_back(l->vert->co);
    face.normal = unitOrZero(newell(p));
    mesh.markFaceDirty(face);
}

glm::dvec3 currentNormal(const BMFace& face) {
    Points p;
    const BMLoop* l = face.loop;
    for (uint32_t i = 0; i < face.degree; ++i, l = l->next) p.push_back(l->vert->co);
    return unitOrZero(newell(p));
}

// Rejects new topological defects and unusable faces.
bool gate(BMesh& mesh, const TopologyReport& before, const std::vector<FaceHandle>& faces,
          double minArea) {
    const TopologyReport after = mesh.validateTopology();
    if (after.broken_radial_cycles > before.broken_radial_cycles ||
        after.broken_disk_cycles > before.broken_disk_cycles ||
        after.degenerate_edges > before.degenerate_edges ||
        after.degenerate_faces > before.degenerate_faces ||
        after.winding_conflicts > before.winding_conflicts ||
        after.non_manifold_edges > before.non_manifold_edges ||
        after.wire_edges > before.wire_edges)
        return false;
    for (const FaceHandle h : faces) {
        const BMFace* f = mesh.resolve(h);
        if (!f) return false;
        Points p;
        const BMLoop* l = f->loop;
        for (uint32_t i = 0; i < f->degree; ++i, l = l->next) {
            if (!finite(l->vert->co)) return false;
            p.push_back(l->vert->co);
        }
        std::vector<std::array<std::size_t, 3>> tris;
        if (!(0.5 * glm::length(newell(p)) > minArea) || !triangulate(p, tris)) return false;
    }
    return true;
}

// -------------------------------------------------------------- inset shared

struct Boundary {
    std::size_t face = 0;
    std::size_t corner = 0;  // edge corner -> corner + 1
    bool set = false;
};
struct Sides {
    Boundary in, out;
};
using BoundaryMap = std::unordered_map<const BMVert*, Sides>;

// One incoming and one outgoing selection-boundary edge per vertex, or failure.
bool boundaryMap(const std::vector<FaceData>& faces, const std::vector<std::size_t>& ids,
                 const EdgeUses& uses, BoundaryMap& out) {
    for (const std::size_t f : ids)
        for (std::size_t i = 0; i < faces[f].size(); ++i) {
            if (uses.at(faces[f].e[i]).count != 1) continue;
            Sides& from = out[faces[f].v[i]];
            Sides& to = out[faces[f].v[faces[f].next(i)]];
            if (from.out.set || to.in.set) return false;
            from.out = {f, i, true};
            to.in = {f, i, true};
        }
    for (const auto& entry : out)
        if (!entry.second.in.set || !entry.second.out.set) return false;
    return true;
}

struct Perp {
    glm::dvec3 inA, inB;  // inward perpendiculars of the incoming / outgoing edge
    glm::dvec3 prev, next;
};

Perp perpendiculars(const std::vector<FaceData>& faces, const Sides& s) {
    const FaceData& a = faces[s.in.face];
    const FaceData& b = faces[s.out.face];
    const glm::dvec3 prev = a.p[s.in.corner], v = b.p[s.out.corner],
                     next = b.p[b.next(s.out.corner)];
    return {unitOrZero(glm::cross(a.n, v - prev)), unitOrZero(glm::cross(b.n, next - v)), prev,
            next};
}

InsetResult fail(InsetResult result, const char* message) {
    result = InsetResult{};
    result.message = message;
    return result;
}

// ---------------------------------------------------------- inset individual

InsetResult insetIndividual(BMesh& mesh, const std::vector<FaceData>& faces,
                            const InsetOptions& options) {
    const double thickness = options.thickness, depth = options.depth;
    InsetResult result;
    const TopologyReport before = mesh.validateTopology();
    BMeshTransaction tx(mesh);

    std::vector<NewFace> specs;
    std::vector<FaceHandle> dead;
    double smallest = 1.0;
    for (const FaceData& f : faces) {
        const std::size_t k = f.size();
        Points disp;
        for (std::size_t i = 0; i < k; ++i) {
            const glm::dvec3 inPrev = unitOrZero(glm::cross(f.n, f.p[i] - f.p[f.prev(i)]));
            const glm::dvec3 inNext = unitOrZero(glm::cross(f.n, f.p[f.next(i)] - f.p[i]));
            disp.push_back(miter(inPrev, inNext, options.offsetEven) * thickness);
        }
        double s = options.clamp ? edgeBound(f.p, disp, 1.0) : 1.0;
        Points inner;
        bool accepted = false;
        for (int attempt = 0; attempt <= (options.clamp ? kMaxBackoff : 0); ++attempt, s *= 0.75) {
            inner = displaced(f.p, disp, s);
            bool ok = deformationOk(f.p, inner, options.clamp ? kMinEdgeRatio : 0.0, 0.5);
            for (std::size_t i = 0; ok && i < k; ++i)
                for (std::size_t j = 0; ok && j < k; ++j)
                    ok = !crosses(inner[i], inner[f.next(i)], f.p[j], f.p[f.next(j)], f.n);
            if (ok) {
                accepted = true;
                break;
            }
        }
        if (!accepted) return fail(result, "Inset would invert or self-intersect a face");
        smallest = std::min(smallest, s);

        Sampler sampler;
        if (!sampler.init(f)) return fail(result, "Selected face cannot be triangulated");
        NewFace cap;
        cap.cap = true;
        cap.selected = f.selected;
        for (std::size_t i = 0; i < k; ++i) {
            UvSet uv;
            std::vector<float> weights;
            sampler.sample(inner[i], true, uv, &weights);
            BMVert* v = mesh.addVertex(inner[i] + f.n * depth);
            v->weights = std::move(weights);
            cap.v.push_back(v);
            cap.uv.push_back(std::move(uv));
        }
        result.createdVertices += static_cast<uint32_t>(k);
        for (std::size_t i = 0; i < k; ++i) {
            const std::size_t j = f.next(i);
            specs.push_back({{f.v[i], f.v[j], cap.v[j], cap.v[i]},
                             {f.uv[i], f.uv[j], cap.uv[j], cap.uv[i]},
                             false,
                             false});
        }
        specs.push_back(std::move(cap));
        dead.push_back(f.handle);
    }

    if (!mesh.killFaces(dead)) return fail(result, "Failed to remove original faces");
    std::vector<FaceHandle> created;
    for (const NewFace& spec : specs) {
        const BMFace* face = build(mesh, spec);
        if (!face) return fail(result, "Failed to build a face");
        created.push_back(mesh.handle(face));
        (spec.cap ? result.insetFaces : result.rimFaces).push_back(created.back());
    }
    if (!gate(mesh, before, created, kInsetMinArea))
        return fail(result, "Inset result failed topology validation");
    tx.commit();
    result.ok = true;
    result.createdFaces = static_cast<uint32_t>(created.size());
    result.effectiveClampScale = static_cast<float>(smallest);
    result.message = "Inset individual faces";
    return result;
}

// -------------------------------------------------------------- inset region

InsetResult insetRegion(BMesh& mesh, const std::vector<FaceData>& faces,
                        const InsetOptions& options) {
    const double thickness = options.thickness, depth = options.depth;
    InsetResult result;
    const EdgeUses uses = countUses(faces);
    for (const auto& entry : uses)
        if (entry.second.count > 2) return fail(result, "Non-manifold edge inside the selection");

    auto active = [&](const Boundary& b) {
        return options.useBoundary || faces[b.face].e[b.corner]->radialCount != 1;
    };

    struct Vertex {
        BMVert* v;
        glm::dvec3 disp;    // full in-plane offset
        glm::dvec3 lift;    // depth offset
        bool duplicate;     // false: moved in place by `lift` only
        BMVert* created = nullptr;
    };
    struct Island {
        std::vector<std::size_t> faces;
        std::vector<Vertex> verts;
        std::unordered_map<const BMVert*, std::size_t> index;
        bool rebuild = false;
    };
    std::vector<Island> islands;
    for (const auto& ids : islandsOf(faces, uses)) {
        Island island;
        island.faces = ids;
        BoundaryMap sides;
        if (!boundaryMap(faces, ids, uses, sides))
            return fail(result, "Unsupported pinched or inconsistently wound selection boundary");
        const auto normals = vertexNormalSums(faces, ids);
        for (const std::size_t f : ids)
            for (std::size_t i = 0; i < faces[f].size(); ++i) {
                BMVert* v = faces[f].v[i];
                if (!island.index.emplace(v, island.verts.size()).second) continue;
                Vertex data{v, glm::dvec3(0.0), unitOrZero(normals.at(v)) * depth, false};
                const auto it = sides.find(v);
                if (it != sides.end()) {
                    const bool inOn = active(it->second.in), outOn = active(it->second.out);
                    if (inOn || outOn) {
                        const Perp q = perpendiculars(faces, it->second);
                        glm::dvec3 d(0.0);
                        if (inOn && outOn) {
                            d = miter(q.inA, q.inB, options.offsetEven);
                        } else {
                            // Slide along the inactive mesh boundary edge.
                            const glm::dvec3 perp = inOn ? q.inA : q.inB;
                            const glm::dvec3 along =
                                unitOrZero((inOn ? q.next : q.prev) - v->co);
                            const double c = glm::dot(along, perp);
                            if (c < -1e-6)
                                return fail(result,
                                            "Cannot slide along a reflex mesh boundary corner");
                            if (c <= 1e-6)
                                d = perp;
                            else
                                d = along *
                                    (options.offsetEven ? std::min(1.0 / c, kMaxMiter) : 1.0);
                        }
                        data.disp = d * thickness;
                        data.duplicate = true;
                        island.rebuild = true;
                    }
                }
                island.verts.push_back(data);
            }
        islands.push_back(std::move(island));
    }

    const bool anyRebuild = std::any_of(islands.begin(), islands.end(),
                                        [](const Island& i) { return i.rebuild; });
    if (!anyRebuild && depth == 0.0) {
        result.ok = true;
        result.message = "Selection has no active boundary; nothing to inset";
        return result;
    }

    auto dispOf = [&](const Island& island, const FaceData& f) {
        Points disp;
        for (const BMVert* v : f.v) disp.push_back(island.verts[island.index.at(v)].disp);
        return disp;
    };

    // One thickness scale for the whole selection.
    double s = 1.0;
    if (options.clamp)
        for (const Island& island : islands)
            if (island.rebuild)
                for (const std::size_t f : island.faces)
                    s = edgeBound(faces[f].p, dispOf(island, faces[f]), s);
    bool accepted = false;
    for (int attempt = 0; attempt <= (options.clamp ? kMaxBackoff : 0); ++attempt, s *= 0.75) {
        bool ok = true;
        for (const Island& island : islands) {
            if (!ok || !island.rebuild) continue;
            for (const std::size_t f : island.faces) {
                const Points after = displaced(faces[f].p, dispOf(island, faces[f]), s);
                if (!deformationOk(faces[f].p, after, options.clamp ? kMinEdgeRatio : 0.0, 0.0)) {
                    ok = false;
                    break;
                }
            }
        }
        if (ok) {
            accepted = true;
            break;
        }
    }
    if (!accepted) return fail(result, "Inset would invert or self-intersect a face");

    const TopologyReport before = mesh.validateTopology();
    BMeshTransaction tx(mesh);

    std::vector<Sampler> samplers(faces.size());
    for (std::size_t f = 0; f < faces.size(); ++f)
        if (!samplers[f].init(faces[f]))
            return fail(result, "Selected face cannot be triangulated");

    std::vector<NewFace> specs;
    std::vector<FaceHandle> dead, kept;
    std::vector<EdgeAttr> attributes;
    Orphans orphans;
    for (Island& island : islands) {
        if (!island.rebuild) continue;
        for (Vertex& data : island.verts) {
            if (!data.duplicate) continue;
            const glm::dvec3 planar = data.v->co + data.disp * s;
            // Weights come from the first face that contains the new position.
            std::vector<float> weights = data.v->weights;
            for (const std::size_t f : island.faces) {
                const auto& fv = faces[f].v;
                if (std::find(fv.begin(), fv.end(), data.v) == fv.end()) continue;
                UvSet unused;
                samplers[f].sample(planar, false, unused, &weights);
                break;
            }
            data.created = mesh.addVertex(planar + data.lift);
            data.created->weights = std::move(weights);
            ++result.createdVertices;
        }
    }

    for (Island& island : islands) {
        if (!island.rebuild) continue;
        auto target = [&island](BMVert* v) {
            const Vertex& data = island.verts[island.index.at(v)];
            return data.duplicate ? data.created : v;
        };
        for (const std::size_t fi : island.faces) {
            const FaceData& f = faces[fi];
            NewFace cap;
            cap.cap = true;
            cap.selected = f.selected;
            for (std::size_t i = 0; i < f.size(); ++i) {
                const Vertex& data = island.verts[island.index.at(f.v[i])];
                UvSet uv = f.uv[i];
                if (data.duplicate)
                    samplers[fi].sample(data.v->co + data.disp * s, false, uv, nullptr);
                cap.v.push_back(target(f.v[i]));
                cap.uv.push_back(std::move(uv));
            }
            for (std::size_t i = 0; i < f.size(); ++i) {
                const std::size_t j = f.next(i);
                const BMEdge& e = *f.e[i];
                const bool boundary = uses.at(f.e[i]).count == 1;
                if (boundary && active({fi, i, true})) {
                    specs.push_back({{f.v[i], f.v[j], cap.v[j], cap.v[i]},
                                     {f.uv[i], f.uv[j], cap.uv[j], cap.uv[i]},
                                     false,
                                     false});
                    continue;
                }
                if (cap.v[i] != f.v[i] || cap.v[j] != f.v[j])
                    carry(attributes, e, cap.v[i], cap.v[j]);
                if (boundary) {  // inactive mesh boundary: keep the leftover pieces marked
                    if (cap.v[i] != f.v[i]) carry(attributes, e, f.v[i], cap.v[i]);
                    if (cap.v[j] != f.v[j]) carry(attributes, e, f.v[j], cap.v[j]);
                }
            }
            specs.push_back(std::move(cap));
            dead.push_back(f.handle);
            orphans.add(mesh, f);
        }
    }

    if (!mesh.killFaces(dead)) return fail(result, "Failed to remove original faces");
    // Vertices that are not duplicated only receive the depth offset.
    std::unordered_set<const BMVert*> lifted;
    if (depth != 0.0)
        for (const Island& island : islands)
            for (const Vertex& data : island.verts)
                if (!data.duplicate && lifted.insert(data.v).second) {
                    data.v->co = data.v->co + data.lift;
                    ++data.v->revision;
                }

    std::vector<FaceHandle> created;
    for (const NewFace& spec : specs) {
        const BMFace* face = build(mesh, spec);
        if (!face) return fail(result, "Failed to build a face");
        created.push_back(mesh.handle(face));
        (spec.cap ? result.insetFaces : result.rimFaces).push_back(created.back());
    }
    result.createdFaces = static_cast<uint32_t>(created.size());
    applyAttributes(mesh, attributes);
    if (!orphans.sweep(mesh)) return fail(result, "Failed to remove orphaned elements");

    for (const Island& island : islands)
        if (!island.rebuild && depth != 0.0)
            for (const std::size_t f : island.faces) kept.push_back(faces[f].handle);
    result.insetFaces.insert(result.insetFaces.end(), kept.begin(), kept.end());
    if (!lifted.empty())
        for (BMFace* face : mesh.faces()) {
            BMLoop* l = face->loop;
            for (uint32_t i = 0; i < face->degree; ++i, l = l->next)
                if (lifted.contains(l->vert)) {
                    refresh(mesh, *face);
                    created.push_back(mesh.handle(face));
                    break;
                }
        }
    if (!gate(mesh, before, created, kInsetMinArea))
        return fail(result, "Inset result failed topology validation");
    tx.commit();
    result.ok = true;
    result.effectiveClampScale = static_cast<float>(s);
    result.message = "Inset region";
    return result;
}

// -------------------------------------------------------------------- outset

InsetResult outsetRegion(BMesh& mesh, const std::vector<FaceData>& faces,
                         const InsetOptions& options) {
    const double thickness = options.thickness, depth = options.depth;
    InsetResult result;
    const EdgeUses uses = countUses(faces);
    for (const FaceData& f : faces)
        for (const BMEdge* e : f.e) {
            const uint32_t count = uses.at(e).count;
            if (count > 2) return fail(result, "Non-manifold edge inside the selection");
            if (count == 1 && e->radialCount != 2)
                return fail(result,
                            "Outset needs an unselected neighbour on every selection boundary "
                            "edge (found an open or non-manifold edge)");
        }
    std::vector<std::size_t> all(faces.size());
    for (std::size_t i = 0; i < all.size(); ++i) all[i] = i;
    BoundaryMap sides;
    if (!boundaryMap(faces, all, uses, sides))
        return fail(result, "Unsupported pinched or inconsistently wound selection boundary");
    if (sides.empty())
        return fail(result, "Outset needs a selection boundary (closed shell selected)");
    const auto normals = vertexNormalSums(faces, all);

    std::unordered_set<const BMFace*> selected;
    for (const FaceData& f : faces) selected.insert(f.face);

    // Unselected faces touching the selection boundary, ordered by id.
    std::map<Index, BMFace*> affected;
    struct Vertex {
        BMVert* v;
        glm::dvec3 disp;
        BMVert* slide = nullptr;  // end of the single unselected edge, if any
        BMVert* created = nullptr;
    };
    std::vector<Vertex> verts;
    std::unordered_map<const BMVert*, std::size_t> index;
    for (const FaceData& f : faces)
        for (BMVert* v : f.v) {
            const auto it = sides.find(v);
            if (it == sides.end() || !index.emplace(v, verts.size()).second) continue;
            std::map<Index, BMFace*> around;
            std::vector<BMVert*> freeEdges;
            for (const BMEdge* e : v->diskEdges) {
                bool touchesSelection = false;
                BMLoop* l = e->radial;
                for (uint32_t i = 0; i < e->radialCount; ++i, l = l->radialNext) {
                    if (selected.contains(l->face))
                        touchesSelection = true;
                    else
                        around.emplace(l->face->id, l->face);
                }
                if (!touchesSelection && e->radialCount) freeEdges.push_back(e->v0 == v ? e->v1 : e->v0);
            }
            affected.insert(around.begin(), around.end());

            const Perp q = perpendiculars(faces, it->second);
            Vertex data{v, glm::dvec3(0.0)};
            if (freeEdges.size() == 1) {
                const glm::dvec3 along = unitOrZero(freeEdges[0]->co - v->co);
                double sine = 1.0;
                for (const glm::dvec3& end : {q.prev, q.next}) {
                    const glm::dvec3 edge = unitOrZero(end - v->co);
                    sine = std::min(sine, glm::length(along - edge * glm::dot(along, edge)));
                }
                if (!(sine > 1e-6)) return fail(result, "Outset slide edge follows the boundary");
                data.disp =
                    along * (thickness * (options.offsetEven ? std::min(1.0 / sine, kMaxMiter) : 1.0));
                data.slide = freeEdges[0];
            } else {
                const glm::dvec3 outward = miter(q.inA, q.inB, options.offsetEven) * -1.0;
                glm::dvec3 sum(0.0);
                for (const auto& entry : around) sum = sum + currentNormal(*entry.second);
                const glm::dvec3 n = unitOrZero(sum);
                const glm::dvec3 flat = outward - n * glm::dot(outward, n);
                if (glm::length(flat) > 0.5 * glm::length(outward)) {
                    data.disp = unitOrZero(flat) * (glm::length(outward) * thickness);
                } else {
                    // The neighbours stand (nearly) perpendicular to the selection, so the
                    // projection is undefined: offset inside the neighbour faces instead.
                    auto neighbourNormal = [&](const Boundary& b) {
                        const BMLoop* l = faces[b.face].e[b.corner]->radial;
                        if (selected.contains(l->face)) l = l->radialNext;
                        return currentNormal(*l->face);
                    };
                    const glm::dvec3 a = unitOrZero(
                        glm::cross(neighbourNormal(it->second.in), q.prev - v->co));
                    const glm::dvec3 b = unitOrZero(
                        glm::cross(neighbourNormal(it->second.out), v->co - q.next));
                    data.disp = miter(a, b, options.offsetEven) * thickness;
                    if (!(glm::length(data.disp) > 0.0) && thickness > 0.0)
                        return fail(result, "Outset direction is undefined at a boundary vertex");
                }
            }
            verts.push_back(data);
        }

    std::vector<FaceData> others;
    std::unordered_map<const BMFace*, std::size_t> otherIndex;
    for (const auto& entry : affected) {
        FaceData data;
        if (!snapshotFace(mesh, *entry.second, data))
            return fail(result, "Neighbouring face is degenerate or non-finite");
        otherIndex.emplace(entry.second, others.size());
        others.push_back(std::move(data));
    }
    auto dispOf = [&](const FaceData& f) {
        Points disp;
        for (const BMVert* v : f.v) {
            const auto it = index.find(v);
            disp.push_back(it == index.end() ? glm::dvec3(0.0) : verts[it->second].disp);
        }
        return disp;
    };

    double s = 1.0;
    if (options.clamp)
        for (const FaceData& f : others) s = edgeBound(f.p, dispOf(f), s);
    bool accepted = false;
    for (int attempt = 0; attempt <= (options.clamp ? kMaxBackoff : 0); ++attempt, s *= 0.75) {
        const bool ok = std::all_of(others.begin(), others.end(), [&](const FaceData& f) {
            return deformationOk(f.p, displaced(f.p, dispOf(f), s),
                                 options.clamp ? kMinEdgeRatio : 0.0, 0.0);
        });
        if (ok) {
            accepted = true;
            break;
        }
    }
    if (!accepted) return fail(result, "Outset would invert or self-intersect a neighbour");

    const TopologyReport before = mesh.validateTopology();
    BMeshTransaction tx(mesh);

    std::vector<Sampler> samplers(others.size());
    for (std::size_t f = 0; f < others.size(); ++f)
        if (!samplers[f].init(others[f]))
            return fail(result, "Neighbouring face cannot be triangulated");

    for (Vertex& data : verts) {
        const glm::dvec3 position = data.v->co + data.disp * s;
        std::vector<float> weights = data.v->weights;
        for (std::size_t f = 0; f < others.size(); ++f) {
            const auto& fv = others[f].v;
            if (std::find(fv.begin(), fv.end(), data.v) == fv.end()) continue;
            UvSet unused;
            samplers[f].sample(position, false, unused, &weights);
            break;
        }
        data.created = mesh.addVertex(position);
        data.created->weights = std::move(weights);
    }
    result.createdVertices = static_cast<uint32_t>(verts.size());

    std::vector<EdgeAttr> attributes;
    std::vector<NewFace> rebuilt;
    std::vector<std::vector<UvSet>> movedUv;  // per neighbour, per corner
    std::vector<FaceHandle> dead;
    Orphans orphans;
    for (std::size_t fi = 0; fi < others.size(); ++fi) {
        const FaceData& f = others[fi];
        NewFace spec;
        spec.selected = f.selected;
        for (std::size_t i = 0; i < f.size(); ++i) {
            const auto it = index.find(f.v[i]);
            UvSet uv = f.uv[i];
            if (it == index.end()) {
                spec.v.push_back(f.v[i]);
            } else {
                spec.v.push_back(verts[it->second].created);
                samplers[fi].sample(verts[it->second].created->co, false, uv, nullptr);
            }
            spec.uv.push_back(std::move(uv));
        }
        for (std::size_t i = 0; i < f.size(); ++i) {
            const std::size_t j = f.next(i);
            const auto use = uses.find(f.e[i]);
            if (use == uses.end() && (spec.v[i] != f.v[i] || spec.v[j] != f.v[j]))
                carry(attributes, *f.e[i], spec.v[i], spec.v[j]);
        }
        movedUv.push_back(spec.uv);
        rebuilt.push_back(std::move(spec));
        dead.push_back(f.handle);
        orphans.add(mesh, f);
    }
    for (const Vertex& data : verts)
        if (data.slide)
            if (const BMEdge* e = mesh.resolve(mesh.findEdge(mesh.handle(data.v), mesh.handle(data.slide))))
                carry(attributes, *e, data.v, data.created);

    // Rim quads replace the selected face's edge u->v with v->u.
    std::vector<NewFace> rims;
    for (const FaceData& f : faces)
        for (std::size_t i = 0; i < f.size(); ++i) {
            const BMEdge* e = f.e[i];
            if (uses.at(e).count != 1) continue;
            const BMLoop* other = e->radial;
            if (selected.contains(other->face)) other = other->radialNext;
            const std::size_t fi = otherIndex.at(other->face);
            const FaceData& adj = others[fi];
            BMVert* u = f.v[i];
            BMVert* v = f.v[f.next(i)];
            const auto corner = [&adj](const BMVert* x) {
                return static_cast<std::size_t>(std::find(adj.v.begin(), adj.v.end(), x) -
                                                adj.v.begin());
            };
            const std::size_t cu = corner(u), cv = corner(v);
            rims.push_back({{verts[index.at(u)].created, verts[index.at(v)].created, v, u},
                            {movedUv[fi][cu], movedUv[fi][cv], adj.uv[cv], adj.uv[cu]},
                            false,
                            false});
        }

    if (!mesh.killFaces(dead)) return fail(result, "Failed to remove neighbouring faces");
    std::vector<FaceHandle> created;
    for (const NewFace& spec : rebuilt) {
        const BMFace* face = build(mesh, spec);
        if (!face) return fail(result, "Failed to rebuild a neighbouring face");
        created.push_back(mesh.handle(face));
    }
    for (const NewFace& spec : rims) {
        const BMFace* face = build(mesh, spec);
        if (!face) return fail(result, "Failed to build a rim face");
        created.push_back(mesh.handle(face));
        result.rimFaces.push_back(created.back());
    }
    applyAttributes(mesh, attributes);
    if (!orphans.sweep(mesh)) return fail(result, "Failed to remove orphaned elements");

    if (depth != 0.0) {
        std::unordered_set<const BMVert*> lifted;
        for (const FaceData& f : faces)
            for (BMVert* v : f.v)
                if (lifted.insert(v).second) {
                    v->co = v->co + unitOrZero(normals.at(v)) * depth;
                    ++v->revision;
                }
        for (BMFace* face : mesh.faces()) {
            BMLoop* l = face->loop;
            for (uint32_t i = 0; i < face->degree; ++i, l = l->next)
                if (lifted.contains(l->vert)) {
                    refresh(mesh, *face);
                    created.push_back(mesh.handle(face));
                    break;
                }
        }
    }
    for (const FaceData& f : faces) result.insetFaces.push_back(f.handle);
    if (!gate(mesh, before, created, kInsetMinArea))
        return fail(result, "Outset result failed topology validation");
    tx.commit();
    result.ok = true;
    result.createdFaces = static_cast<uint32_t>(result.rimFaces.size());
    result.effectiveClampScale = static_cast<float>(s);
    result.message = "Outset region";
    return result;
}

}  // namespace

namespace ModelingOps {

ExtrudeResult extrudeFaces(BMesh& mesh, const std::vector<FaceHandle>& handles,
                           const ExtrudeOptions& options) {
    ExtrudeResult result;
    auto reject = [](const char* message) {
        ExtrudeResult r;
        r.message = message;
        return r;
    };
    const double distance = options.distance;
    if (!std::isfinite(distance) || distance == 0.0)
        return reject("Extrude distance must be finite and non-zero");
    const bool custom = options.useCustomDirection && options.mode != ExtrudeMode::AlongNormals;
    glm::dvec3 direction(0.0);
    if (custom) {
        direction = unitOrZero(glm::dvec3(options.direction));
        if (!finite(direction) || !(glm::length(direction) > 0.5))
            return reject("Custom direction must be a finite non-zero vector");
    }
    std::vector<FaceData> faces;
    std::string error;
    if (!snapshotSelection(mesh, handles, faces, error)) return reject(error.c_str());

    const EdgeUses uses = countUses(faces);
    const bool individual = options.mode == ExtrudeMode::Individual;
    std::vector<std::vector<std::size_t>> groups;
    if (individual) {
        for (std::size_t f = 0; f < faces.size(); ++f) groups.push_back({f});
    } else {
        for (const auto& entry : uses)
            if (entry.second.count > 2) return reject("Non-manifold edge inside the selection");
        groups = islandsOf(faces, uses);
    }

    const TopologyReport before = mesh.validateTopology();
    BMeshTransaction tx(mesh);

    std::vector<NewFace> specs;
    std::vector<FaceHandle> dead, flip;
    std::vector<EdgeAttr> attributes;
    Orphans orphans;
    for (const auto& group : groups) {
        // Side walls replace these directed edges.
        std::vector<std::pair<std::size_t, std::size_t>> boundary;
        bool standalone = true, open = false;
        for (const std::size_t f : group)
            for (std::size_t i = 0; i < faces[f].size(); ++i) {
                const BMEdge* e = faces[f].e[i];
                const uint32_t inGroup = individual ? 1u : uses.at(e).count;
                if (inGroup == 1) boundary.emplace_back(f, i);
                if (e->radialCount != inGroup) standalone = false;
                if (e->radialCount == 1) open = true;
            }
        const bool closing = !boundary.empty() && standalone && open && options.closeOpenSheet;
        const bool keepBase = boundary.empty() || closing;

        const auto normalSums = vertexNormalSums(faces, group);
        glm::dvec3 groupNormal(0.0);
        for (const std::size_t f : group) groupNormal = groupNormal + faces[f].n;
        if (!custom && options.mode != ExtrudeMode::AlongNormals) {
            if (!(glm::length(groupNormal) > 1e-9 * static_cast<double>(group.size())))
                return reject(
                    "Average normal of an island is zero; use AlongNormals or a custom direction");
            groupNormal = unitOrZero(groupNormal);
        }

        std::unordered_map<const BMVert*, glm::dvec3> delta;
        std::unordered_map<const BMVert*, double> dotSum;
        std::unordered_map<const BMVert*, double> dotCount;
        if (options.mode == ExtrudeMode::AlongNormals) {
            for (const std::size_t f : group)
                for (const BMVert* v : faces[f].v) {
                    dotSum[v] += glm::dot(unitOrZero(normalSums.at(v)), faces[f].n);
                    dotCount[v] += 1.0;
                }
        }
        double alignment = 0.0;
        for (const std::size_t f : group)
            for (const BMVert* v : faces[f].v) {
                glm::dvec3 d(0.0);
                if (options.mode == ExtrudeMode::AlongNormals) {
                    const glm::dvec3 n = unitOrZero(normalSums.at(v));
                    if (!(glm::length(n) > 0.5)) return reject("Vertex normal is undefined");
                    double scale = 1.0;
                    if (options.offsetEven)
                        scale = std::clamp(1.0 / std::max(dotSum.at(v) / dotCount.at(v), 0.2), 1.0,
                                           2.5);
                    d = n * (distance * scale);
                } else {
                    d = (custom ? direction : groupNormal) * distance;
                }
                delta.emplace(v, d);
                alignment += glm::dot(d, faces[f].n);
            }

        // A sheet pushed against its normals needs the opposite orientation.
        bool invert = false;
        if (closing) {
            if (!(std::abs(alignment) > 1e-9 * std::abs(distance)))
                return reject("Extrude direction is parallel to the open sheet");
            invert = alignment < 0.0;
        }

        std::unordered_map<const BMVert*, BMVert*> copy;
        for (const std::size_t f : group)
            for (BMVert* v : faces[f].v) {
                if (copy.contains(v)) continue;
                BMVert* created = mesh.addVertex(v->co + delta.at(v));
                created->weights = v->weights;
                copy.emplace(v, created);
                ++result.createdVertices;
            }

        for (const std::size_t f : group) {
            const FaceData& face = faces[f];
            NewFace cap;
            cap.cap = true;
            cap.selected = face.selected;
            cap.uv = face.uv;
            for (BMVert* v : face.v) cap.v.push_back(copy.at(v));
            for (std::size_t i = 0; i < face.size(); ++i)
                carry(attributes, *face.e[i], cap.v[i], cap.v[face.next(i)]);
            if (invert)
                cap.reverse();
            specs.push_back(std::move(cap));
            if (!keepBase) {
                dead.push_back(face.handle);
                orphans.add(mesh, face);
            } else if (closing && !invert) {
                flip.push_back(face.handle);
            }
        }
        for (const auto& [f, i] : boundary) {
            const FaceData& face = faces[f];
            const std::size_t j = face.next(i);
            NewFace side{{face.v[i], face.v[j], copy.at(face.v[j]), copy.at(face.v[i])},
                         {face.uv[i], face.uv[j], face.uv[j], face.uv[i]},
                         false,
                         false};
            if (invert) side.reverse();
            specs.push_back(std::move(side));
        }
    }

    if (!mesh.killFaces(dead)) return reject("Failed to remove original faces");
    for (const FaceHandle h : flip)
        if (!mesh.flipFaceWinding(h)) return reject("Failed to flip the bottom cap");
    std::vector<FaceHandle> created;
    for (const NewFace& spec : specs) {
        const BMFace* face = build(mesh, spec);
        if (!face) return reject("Failed to build a face");
        created.push_back(mesh.handle(face));
        (spec.cap ? result.capFaces : result.sideFaces).push_back(created.back());
    }
    applyAttributes(mesh, attributes);
    if (!orphans.sweep(mesh)) return reject("Failed to remove orphaned elements");
    if (!gate(mesh, before, created, kExtrudeMinArea))
        return reject("Extrude result failed topology validation");
    tx.commit();
    result.ok = true;
    result.createdFaces = static_cast<uint32_t>(created.size());
    result.message = "Extruded faces";
    return result;
}

InsetResult insetFaces(BMesh& mesh, const std::vector<FaceHandle>& handles,
                       const InsetOptions& options) {
    InsetResult result;
    if (!std::isfinite(options.thickness) || options.thickness < 0.0f ||
        !std::isfinite(options.depth))
        return fail(result, "Thickness must be finite and >= 0, depth must be finite");
    if (options.individual && options.outset)
        return fail(result, "Outset is not supported together with individual faces");
    std::vector<FaceData> faces;
    std::string error;
    if (!snapshotSelection(mesh, handles, faces, error)) return fail(result, error.c_str());
    if (options.thickness == 0.0f && options.depth == 0.0f) {
        result.ok = true;
        result.message = "Zero thickness and depth; nothing to do";
        return result;
    }
    if (options.individual) return insetIndividual(mesh, faces, options);
    if (options.outset) return outsetRegion(mesh, faces, options);
    return insetRegion(mesh, faces, options);
}

}  // namespace ModelingOps
}  // namespace aether::geometry
