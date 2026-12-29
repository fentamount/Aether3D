#include "aether/editor/ViewportOverlayBuilder.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "aether/editor/EditModeSelection.hpp"
#include "aether/geometry/Triangulation.hpp"
#include "aether/scene/Transform.hpp"

namespace aether::editor {
namespace {
constexpr float kPi = 3.14159265358979323846f;
const glm::vec4 kAxisX{0.95f,0.18f,0.16f,1.0f};
const glm::vec4 kAxisY{0.20f,0.88f,0.28f,1.0f};
const glm::vec4 kAxisZ{0.20f,0.48f,1.00f,1.0f};
const glm::vec4 kOrange{1.00f,0.48f,0.08f,1.0f};
const glm::vec4 kOtherSelected{1.00f,0.68f,0.12f,1.0f};
const glm::vec4 kSeam{1.00f,0.20f,0.08f,1.0f};
const glm::vec4 kCrease{0.95f,0.20f,0.90f,1.0f};
const glm::vec4 kHighlight{1.00f,0.95f,0.20f,1.0f};
const glm::vec4 kEditOrange{1.00f,0.56f,0.06f,1.0f};
const glm::vec4 kFaceFill{1.00f,0.68f,0.12f,0.34f};
const glm::vec4 kPlaneFill{0.95f,0.78f,0.24f,0.30f};

float dot3(glm::vec3 a,glm::vec3 b){return a.x*b.x+a.y*b.y+a.z*b.z;}
glm::vec3 cross3(glm::vec3 a,glm::vec3 b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
glm::vec3 add3(glm::vec3 a,glm::vec3 b){return {a.x+b.x,a.y+b.y,a.z+b.z};}
glm::vec3 sub3(glm::vec3 a,glm::vec3 b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
glm::vec3 scale3(glm::vec3 a,float s){return {a.x*s,a.y*s,a.z*s};}
glm::vec3 normalize3(glm::vec3 v){const float l2=dot3(v,v);if(!(l2>1.0e-20f)||!std::isfinite(l2))return {0,0,0};return scale3(v,1.0f/std::sqrt(l2));}
bool finite3(glm::vec3 v){return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z);}
bool finite4(glm::vec4 v){return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z)&&std::isfinite(v.w);}
void line(std::vector<OverlayVertex>& out,glm::vec3 a,glm::vec3 b,glm::vec4 color){
    if(!finite3(a)||!finite3(b)||!finite4(color))return;
    out.push_back({a,color});out.push_back({b,color});
}
void triangle(OverlayDrawList& out,glm::vec3 a,glm::vec3 b,glm::vec3 c,glm::vec4 color){
    if(!finite3(a)||!finite3(b)||!finite3(c)||!finite4(color))return;
    const std::uint32_t base=static_cast<std::uint32_t>(out.xrayTriangles.size());
    out.xrayTriangles.push_back({a,color});out.xrayTriangles.push_back({b,color});out.xrayTriangles.push_back({c,color});
    out.xrayTriangleIndices.push_back(base);out.xrayTriangleIndices.push_back(base+1U);out.xrayTriangleIndices.push_back(base+2U);
}
void quad(OverlayDrawList& out,glm::vec3 a,glm::vec3 b,glm::vec3 c,glm::vec3 d,glm::vec4 color){
    triangle(out,a,b,c,color);triangle(out,a,c,d,color);
}
std::array<glm::vec3,3> worldBasis(const scene::SceneNodeData& node,scene::GizmoSpace space){
    if(space==scene::GizmoSpace::World)return {{{1,0,0},{0,1,0},{0,0,1}}};
    const glm::mat4& m=node.worldMatrix;
    return {{normalize3({scene::mat4Get(m,0,0),scene::mat4Get(m,0,1),scene::mat4Get(m,0,2)}),
             normalize3({scene::mat4Get(m,1,0),scene::mat4Get(m,1,1),scene::mat4Get(m,1,2)}),
             normalize3({scene::mat4Get(m,2,0),scene::mat4Get(m,2,1),scene::mat4Get(m,2,2)})}};
}
glm::vec4 axisColor(std::size_t index){return index==0U?kAxisX:(index==1U?kAxisY:kAxisZ);}
scene::GizmoAxis axisName(std::size_t index){return index==0U?scene::GizmoAxis::X:(index==1U?scene::GizmoAxis::Y:scene::GizmoAxis::Z);}
glm::vec4 chosenColor(std::size_t i,scene::GizmoAxis active){return axisName(i)==active?kHighlight:axisColor(i);}
void appendCone(OverlayDrawList& out,glm::vec3 base,glm::vec3 tip,glm::vec3 axis,
                glm::vec4 color,float radius){
    glm::vec3 helper=std::abs(axis.y)<0.8f?glm::vec3{0,1,0}:glm::vec3{1,0,0};
    const glm::vec3 u=normalize3(cross3(axis,helper));
    const glm::vec3 v=normalize3(cross3(axis,u));
    constexpr int sides=10;
    glm::vec3 previous=add3(base,scale3(u,radius));
    for(int i=1;i<=sides;++i){
        const float a=2.0f*kPi*static_cast<float>(i)/static_cast<float>(sides);
        const glm::vec3 current=add3(base,add3(scale3(u,radius*std::cos(a)),scale3(v,radius*std::sin(a))));
        triangle(out,tip,previous,current,color);previous=current;
    }
}
void appendCube(OverlayDrawList& out,glm::vec3 center,const std::array<glm::vec3,3>& basis,
                float halfExtent,glm::vec4 color){
    std::array<glm::vec3,8> p{};
    for(int i=0;i<8;++i){
        glm::vec3 value=center;
        value=add3(value,scale3(basis[0],(i&1)?halfExtent:-halfExtent));
        value=add3(value,scale3(basis[1],(i&2)?halfExtent:-halfExtent));
        value=add3(value,scale3(basis[2],(i&4)?halfExtent:-halfExtent));p[static_cast<std::size_t>(i)]=value;
    }
    constexpr std::array<std::array<int,3>,12> faces{{
        {{0,2,3}},{{0,3,1}},{{4,5,7}},{{4,7,6}},{{0,1,5}},{{0,5,4}},
        {{2,6,7}},{{2,7,3}},{{0,4,6}},{{0,6,2}},{{1,3,7}},{{1,7,5}}}};
    for(const auto& f:faces)triangle(out,p[static_cast<std::size_t>(f[0])],p[static_cast<std::size_t>(f[1])],p[static_cast<std::size_t>(f[2])],color);
}
void buildGizmo(OverlayDrawList& out,const scene::SceneNodeData& node,
                const scene::OrbitCamera& camera,const scene::TransformGizmo& gizmo,
                const OverlayState& state,glm::vec3 pivot){
    if(state.toolMode==ToolMode::Select)return;
    const float radius=gizmo.computeWorldRadius(camera,pivot);
    if(!(radius>0.0f)||!std::isfinite(radius))return;
    const auto basis=worldBasis(node,state.gizmoSpace);
    const scene::GizmoAxis active=state.activeAxis!=scene::GizmoAxis::None?state.activeAxis:state.hoveredAxis;
    if(state.toolMode==ToolMode::Rotate){
        constexpr int segments=48;
        for(std::size_t axis=0;axis<3U;++axis){
            glm::vec3 helper=std::abs(basis[axis].y)<0.8f?glm::vec3{0,1,0}:glm::vec3{1,0,0};
            const glm::vec3 u=normalize3(cross3(basis[axis],helper));
            const glm::vec3 v=normalize3(cross3(basis[axis],u));
            glm::vec3 previous=add3(pivot,scale3(u,radius*0.78f));
            const glm::vec4 color=chosenColor(axis,active);
            for(int i=1;i<=segments;++i){
                const float angle=2.0f*kPi*static_cast<float>(i)/static_cast<float>(segments);
                const glm::vec3 current=add3(pivot,scale3(add3(scale3(u,std::cos(angle)),scale3(v,std::sin(angle))),radius*0.78f));
                line(out.xrayLines,previous,current,color);previous=current;
            }
        }
        return;
    }
    for(std::size_t axis=0;axis<3U;++axis){
        const glm::vec4 color=chosenColor(axis,active);
        const glm::vec3 direction=basis[axis];
        const glm::vec3 start=add3(pivot,scale3(direction,radius*0.08f));
        const glm::vec3 tip=add3(pivot,scale3(direction,radius));
        if(state.toolMode==ToolMode::Translate){
            const glm::vec3 coneBase=add3(pivot,scale3(direction,radius*0.78f));
            line(out.xrayLines,start,coneBase,color);
            appendCone(out,coneBase,tip,direction,color,radius*0.075f);
        }else{
            const glm::vec3 cubeCenter=add3(pivot,scale3(direction,radius*0.88f));
            line(out.xrayLines,start,cubeCenter,color);
            appendCube(out,cubeCenter,basis,radius*0.075f,color);
        }
    }
    if(state.toolMode==ToolMode::Translate){
        constexpr std::array<std::array<int,2>,3> pairs{{{{0,1}},{{1,2}},{{0,2}}}};
        constexpr std::array<scene::GizmoAxis,3> names{{scene::GizmoAxis::XY,scene::GizmoAxis::YZ,scene::GizmoAxis::XZ}};
        for(std::size_t i=0;i<pairs.size();++i){
            const glm::vec3 a=basis[static_cast<std::size_t>(pairs[i][0])];
            const glm::vec3 b=basis[static_cast<std::size_t>(pairs[i][1])];
            const glm::vec3 p0=add3(pivot,scale3(add3(a,b),radius*0.22f));
            const glm::vec3 p1=add3(pivot,add3(scale3(a,radius*0.40f),scale3(b,radius*0.22f)));
            const glm::vec3 p2=add3(pivot,scale3(add3(a,b),radius*0.40f));
            const glm::vec3 p3=add3(pivot,add3(scale3(a,radius*0.22f),scale3(b,radius*0.40f)));
            const glm::vec4 color=(names[i]==active)?kHighlight:kPlaneFill;
            quad(out,p0,p1,p2,p3,color);
        }
    }
}
void appendEditHighlights(OverlayDrawList& out,const scene::SceneNodeData& node,
                          const scene::OrbitCamera& camera,const scene::TransformGizmo& gizmo,
                          const OverlayState& state){
    if(!state.editSelection||!node.baseMesh)return;
    const geometry::BMesh& mesh=*node.baseMesh;
    const float size=std::max(1.0e-4f,gizmo.computeWorldRadius(camera,{0,0,0})*0.025f);
    for(const auto handle:state.editSelection->vertices()){
        const geometry::BMVert* vertex=const_cast<geometry::BMesh&>(mesh).resolve(handle);if(!vertex)continue;
        const glm::vec3 world=scene::mat4TransformPoint(node.worldMatrix,
            {static_cast<float>(vertex->co.x),static_cast<float>(vertex->co.y),static_cast<float>(vertex->co.z)});
        glm::vec3 right=camera.right(),up=camera.up();
        line(out.xrayLines,sub3(world,scale3(right,size)),add3(world,scale3(right,size)),kHighlight);
        line(out.xrayLines,sub3(world,scale3(up,size)),add3(world,scale3(up,size)),kHighlight);
    }
    for(const auto handle:state.editSelection->edges()){
        const geometry::BMEdge* edge=mesh.resolve(handle);if(!edge)continue;
        const glm::vec3 a=scene::mat4TransformPoint(node.worldMatrix,
            {static_cast<float>(edge->v0->co.x),static_cast<float>(edge->v0->co.y),static_cast<float>(edge->v0->co.z)});
        const glm::vec3 b=scene::mat4TransformPoint(node.worldMatrix,
            {static_cast<float>(edge->v1->co.x),static_cast<float>(edge->v1->co.y),static_cast<float>(edge->v1->co.z)});
        line(out.xrayLines,a,b,kEditOrange);
    }
    for(const auto handle:state.editSelection->faces()){
        const geometry::BMFace* face=mesh.resolve(handle);if(!face)continue;
        std::vector<std::array<geometry::BMVert*,3>> triangles;
        if(!geometry::triangulateFaceEarClip(*face,triangles))continue;
        for(const auto& tri:triangles){
            const auto worldPoint=[&](const geometry::BMVert* v){return scene::mat4TransformPoint(node.worldMatrix,
                {static_cast<float>(v->co.x),static_cast<float>(v->co.y),static_cast<float>(v->co.z)});};
            triangle(out,worldPoint(tri[0]),worldPoint(tri[1]),worldPoint(tri[2]),kFaceFill);
        }
    }
}
}  // namespace

OverlayDrawList buildViewportOverlays(const scene::Scene& scene,const scene::OrbitCamera& camera,
                                      const scene::TransformGizmo& gizmo,const OverlayState& state,
                                      const OverlayBuildOptions& options){
    OverlayDrawList out;
    if(options.showWorldAxes){
        const float length=std::isfinite(options.worldAxisLength)?std::max(0.0f,options.worldAxisLength):5.0f;
        line(out.depthTestedLines,{0,0,0},{length,0,0},kAxisX);
        line(out.depthTestedLines,{0,0,0},{0,length,0},kAxisY);
        line(out.depthTestedLines,{0,0,0},{0,0,length},kAxisZ);
    }
    if(options.showSelectedWireframe){
        for(const scene::NodeHandle handle:scene.selectedNodes()){
            const scene::SceneNodeData* node=scene.getNode(handle);
            if(!node||!node->visible)continue;
            (void)const_cast<scene::Scene&>(scene).evaluateNode(handle);
            const geometry::BMesh* mesh=scene.evaluatedMesh(handle);
            if(!mesh)mesh=node->baseMesh.get();
            if(!mesh)continue;
            const glm::vec4 wire=(handle==scene.activeNode())?kOrange:kOtherSelected;
            for(const geometry::BMEdge* edge:mesh->edges()){
                glm::vec4 color=wire;
                if(options.showSeamAndCreaseEdges&&edge->seam)color=kSeam;
                else if(options.showSeamAndCreaseEdges&&edge->crease>0.0f)color=kCrease;
                const glm::vec3 a=scene::mat4TransformPoint(const_cast<scene::Scene&>(scene).worldMatrix(handle),
                    {static_cast<float>(edge->v0->co.x),static_cast<float>(edge->v0->co.y),static_cast<float>(edge->v0->co.z)});
                const glm::vec3 b=scene::mat4TransformPoint(const_cast<scene::Scene&>(scene).worldMatrix(handle),
                    {static_cast<float>(edge->v1->co.x),static_cast<float>(edge->v1->co.y),static_cast<float>(edge->v1->co.z)});
                line(out.depthTestedLines,a,b,color);
            }
        }
    }
    const scene::NodeHandle active=scene.activeNode();
    const scene::SceneNodeData* node=scene.getNode(active);
    if(node){
        (void)const_cast<scene::Scene&>(scene).updateWorldTransforms();
        glm::vec3 pivot=scene::mat4TransformPoint(const_cast<scene::Scene&>(scene).worldMatrix(active),{0.0f,0.0f,0.0f});
        if(state.interactionMode==InteractionMode::Edit&&state.editSelection){
            glm::vec3 centroid;
            if(state.editSelection->computeSelectionWorldCentroid(scene,centroid))pivot=centroid;
        }
        if(options.showGizmo&&state.toolMode!=ToolMode::Select)
            buildGizmo(out,*node,camera,gizmo,state,pivot);
        if(options.showEditElements&&state.interactionMode==InteractionMode::Edit)
            appendEditHighlights(out,*node,camera,gizmo,state);
    }
    return out;
}

}  // namespace aether::editor
