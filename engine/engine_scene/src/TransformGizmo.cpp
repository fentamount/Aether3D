#include "aether/scene/TransformGizmo.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

namespace aether::scene {
namespace {
constexpr float kPi = 3.14159265358979323846f;
float dot3(glm::vec3 a, glm::vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
glm::vec3 cross3(glm::vec3 a, glm::vec3 b) {
    return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}
glm::vec3 normalize3(glm::vec3 v) {
    const float l2 = dot3(v,v);
    if (!(l2 > 1.0e-20f) || !std::isfinite(l2)) return {0.0f, 0.0f, 0.0f};
    return v * (1.0f/std::sqrt(l2));
}
float length3(glm::vec3 v) { return std::sqrt(dot3(v,v)); }
float pointSegmentDistance(glm::vec2 p, glm::vec2 a, glm::vec2 b) {
    const float dx=b.x-a.x, dy=b.y-a.y;
    const float denom=dx*dx+dy*dy;
    const float t=denom>1.0e-12f ? std::clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/denom,0.0f,1.0f) : 0.0f;
    const float x=a.x+t*dx, y=a.y+t*dy;
    return std::sqrt((p.x-x)*(p.x-x)+(p.y-y)*(p.y-y));
}
bool intersectPlane(const OrbitCamera& camera, float x, float y, glm::vec3 point,
                    glm::vec3 normal, glm::vec3& hit) {
    glm::vec3 origin, direction;
    if (!camera.screenToWorldRay(x,y,origin,direction)) return false;
    const float denominator=dot3(direction,normal);
    if (std::abs(denominator)<1.0e-6f) return false;
    const float t=dot3(point-origin,normal)/denominator;
    if (!(t>=0.0f) || !std::isfinite(t)) return false;
    hit=origin+direction*t;
    return true;
}
bool closestRayAxis(const OrbitCamera& camera, float x, float y, glm::vec3 pivot,
                    glm::vec3 axis, float& axisParameter) {
    glm::vec3 origin, direction;
    if (!camera.screenToWorldRay(x,y,origin,direction)) return false;
    const glm::vec3 w=origin-pivot;
    const float a=dot3(direction,direction), b=dot3(direction,axis), c=dot3(axis,axis);
    const float d=dot3(direction,w), e=dot3(axis,w);
    const float denom=a*c-b*b;
    if (std::abs(denom)<1.0e-6f) return false;
    axisParameter=(a*e-b*d)/denom;
    return std::isfinite(axisParameter);
}
Quat quatFromMatrix(const glm::mat4& matrix) {
    glm::vec3 x=normalize3({mat4Get(matrix,0,0),mat4Get(matrix,0,1),mat4Get(matrix,0,2)});
    glm::vec3 y=normalize3({mat4Get(matrix,1,0),mat4Get(matrix,1,1),mat4Get(matrix,1,2)});
    glm::vec3 z=normalize3(cross3(x,y));
    y=normalize3(cross3(z,x));
    const float m00=x.x, m11=y.y, m22=z.z;
    const float trace=m00+m11+m22;
    Quat q;
    if (trace>0.0f) {
        const float s=std::sqrt(trace+1.0f)*2.0f;
        q.w=0.25f*s; q.x=(y.z-z.y)/s; q.y=(z.x-x.z)/s; q.z=(x.y-y.x)/s;
    } else if (m00>m11 && m00>m22) {
        const float s=std::sqrt(1.0f+m00-m11-m22)*2.0f;
        q.w=(y.z-z.y)/s; q.x=0.25f*s; q.y=(y.x+x.y)/s; q.z=(z.x+x.z)/s;
    } else if (m11>m22) {
        const float s=std::sqrt(1.0f+m11-m00-m22)*2.0f;
        q.w=(z.x-x.z)/s; q.x=(y.x+x.y)/s; q.y=0.25f*s; q.z=(z.y+y.z)/s;
    } else {
        const float s=std::sqrt(1.0f+m22-m00-m11)*2.0f;
        q.w=(x.y-y.x)/s; q.x=(z.x+x.z)/s; q.y=(z.y+y.z)/s; q.z=0.25f*s;
    }
    return q.normalized();
}
std::array<glm::vec3,3> basisFor(const Quat& rotation, GizmoSpace space) {
    if (space==GizmoSpace::World) return {{{1,0,0},{0,1,0},{0,0,1}}};
    return {{rotation.rotateVec({1,0,0}),rotation.rotateVec({0,1,0}),rotation.rotateVec({0,0,1})}};
}
int axisIndex(GizmoAxis axis) {
    return axis==GizmoAxis::X ? 0 : (axis==GizmoAxis::Y ? 1 : (axis==GizmoAxis::Z ? 2 : -1));
}
float snapValue(float value, float step) {
    return step>0.0f && std::isfinite(step) ? std::round(value/step)*step : value;
}
}  // namespace

float TransformGizmo::computeWorldRadius(const OrbitCamera& camera, const glm::vec3& pivotWorldPos) const {
    (void)pivotWorldPos;
    const float minPixels=static_cast<float>(std::min(camera.viewportWidth,camera.viewportHeight));
    if (minPixels<=0.0f) return 0.0f;
    const float worldHeight=camera.orthographic ? 2.0f*std::clamp(camera.orthoHalfHeight,0.05f,5000.0f)
        : 2.0f*std::clamp(camera.distance,0.05f,5000.0f)*
          std::tan(std::clamp(camera.fovYRadians,0.08f,2.6f)*0.5f);
    const float ratio=std::isfinite(style.screenSizeRatio)?std::max(0.0f,style.screenSizeRatio):0.18f;
    return std::max(1.0e-4f,ratio*minPixels*worldHeight/
                    static_cast<float>(std::max(1U,camera.viewportHeight)));
}

GizmoAxis TransformGizmo::hitTest(const OrbitCamera& camera, const glm::vec3& pivot,
    const Quat& targetWorldRot, GizmoMode mode, GizmoSpace space, float screenX, float screenY) const {
    const auto axes=basisFor(targetWorldRot,space);
    const float radius=computeWorldRadius(camera,pivot);
    glm::vec2 center;
    if (!(radius>0.0f) || !camera.worldToScreen(pivot,center)) return GizmoAxis::None;
    const glm::vec2 mouse{screenX,screenY};
    float best=style.hitTolerancePx;
    GizmoAxis bestAxis=GizmoAxis::None;
    const std::array<GizmoAxis,3> axisNames{GizmoAxis::X,GizmoAxis::Y,GizmoAxis::Z};
    if (mode==GizmoMode::Rotate) {
        for (int axisIndexValue=0;axisIndexValue<3;++axisIndexValue) {
            const glm::vec3 n=axes[static_cast<std::size_t>(axisIndexValue)];
            glm::vec3 helper=std::abs(n.y)<0.8f ? glm::vec3{0,1,0} : glm::vec3{1,0,0};
            const glm::vec3 u=normalize3(cross3(n,helper));
            const glm::vec3 v=normalize3(cross3(n,u));
            glm::vec2 previous;
            bool previousValid=camera.worldToScreen(pivot+u*(radius*0.78f),previous);
            for (int segment=1;segment<=48;++segment) {
                const float angle=2.0f*kPi*static_cast<float>(segment)/48.0f;
                glm::vec2 current;
                const bool currentValid=camera.worldToScreen(pivot+
                    (u*std::cos(angle)+v*std::sin(angle))*(radius*0.78f),current);
                if (previousValid && currentValid) {
                    const float distance=pointSegmentDistance(mouse,previous,current);
                    if (distance<best) { best=distance; bestAxis=axisNames[static_cast<std::size_t>(axisIndexValue)]; }
                }
                previous=current; previousValid=currentValid;
            }
        }
        return bestAxis;
    }
    for (int i=0;i<3;++i) {
        glm::vec2 end;
        if (!camera.worldToScreen(pivot+axes[static_cast<std::size_t>(i)]*radius,end)) continue;
        const float distance=pointSegmentDistance(mouse,center,end);
        if (distance<best) { best=distance; bestAxis=axisNames[static_cast<std::size_t>(i)]; }
    }
    if (mode==GizmoMode::Translate) {
        const std::array<std::array<int,2>,3> pairs{{{{0,1}},{{1,2}},{{0,2}}}};
        const std::array<GizmoAxis,3> names{GizmoAxis::XY,GizmoAxis::YZ,GizmoAxis::XZ};
        for (std::size_t i=0;i<pairs.size();++i) {
            const glm::vec3 p=pivot+(axes[static_cast<std::size_t>(pairs[i][0])]+axes[static_cast<std::size_t>(pairs[i][1])])*
                (radius*0.5f*(style.planeHandleMin+style.planeHandleMax));
            glm::vec2 screen;
            if (!camera.worldToScreen(p,screen)) continue;
            const float dx=mouse.x-screen.x,dy=mouse.y-screen.y;
            const float d=std::sqrt(dx*dx+dy*dy);
            if (d<best*0.8f) { best=d; bestAxis=names[i]; }
        }
    }
    return bestAxis;
}

bool TransformGizmo::beginDrag(const OrbitCamera& camera, NodeHandle node, const Transform& initialLocal,
    const glm::mat4& parentWorldMatrix, GizmoMode mode, GizmoSpace space,
    float screenX, float screenY, GizmoAxis forcedAxis) {
    endDrag();
    glm::mat4 inverseParent(1.0f);
    if (!mat4TryInverse(parentWorldMatrix,inverseParent)) return false;
    activeAxis_=forcedAxis;
    if (activeAxis_==GizmoAxis::None) {
        const Quat parentRotation=quatFromMatrix(parentWorldMatrix);
        const Quat worldRotation=(parentRotation*initialLocal.rotation).normalized();
        activeAxis_=hitTest(camera,mat4TransformPoint(parentWorldMatrix,initialLocal.position),
                            worldRotation,mode,space,screenX,screenY);
    }
    if (activeAxis_==GizmoAxis::None) return false;
    activeNode_=node; initialLocal_=initialLocal; parentWorld_=parentWorldMatrix; inverseParent_=inverseParent;
    mode_=mode; space_=space;
    pivotWorld_=mat4TransformPoint(parentWorld_,initialLocal_.position);
    const Quat worldRotation=(quatFromMatrix(parentWorld_)*initialLocal_.rotation).normalized();
    const auto axes=basisFor(worldRotation,space_);
    const int selectedIndex=axisIndex(activeAxis_);
    if (selectedIndex>=0) axisWorld_=normalize3(axes[static_cast<std::size_t>(selectedIndex)]);
    else if (activeAxis_==GizmoAxis::XY) axisWorld_=normalize3(cross3(axes[0],axes[1]));
    else if (activeAxis_==GizmoAxis::YZ) axisWorld_=normalize3(cross3(axes[1],axes[2]));
    else axisWorld_=normalize3(cross3(axes[0],axes[2]));
    planeNormal_=mode_==GizmoMode::Rotate ? axisWorld_ : camera.forward();
    worldRadius_=computeWorldRadius(camera,pivotWorld_);
    glm::vec3 origin,direction;
    if (!camera.screenToWorldRay(screenX,screenY,origin,direction)) { endDrag(); return false; }
    if (mode_==GizmoMode::Rotate) {
        if (!intersectPlane(camera,screenX,screenY,pivotWorld_,axisWorld_,dragStartWorld_)) { endDrag(); return false; }
        rotateStartVector_=normalize3(dragStartWorld_-pivotWorld_);
        startValid_=length3(rotateStartVector_)>0.5f;
    } else if (selectedIndex>=0 && (activeAxis_==GizmoAxis::X || activeAxis_==GizmoAxis::Y || activeAxis_==GizmoAxis::Z)) {
        startValid_=closestRayAxis(camera,screenX,screenY,pivotWorld_,axisWorld_,startAxisParameter_);
    } else {
        const auto axesLocal=basisFor(worldRotation,space_);
        if (activeAxis_==GizmoAxis::XY) planeNormal_=normalize3(cross3(axesLocal[0],axesLocal[1]));
        else if (activeAxis_==GizmoAxis::YZ) planeNormal_=normalize3(cross3(axesLocal[1],axesLocal[2]));
        else planeNormal_=normalize3(cross3(axesLocal[0],axesLocal[2]));
        startValid_=intersectPlane(camera,screenX,screenY,pivotWorld_,planeNormal_,dragStartWorld_);
    }
    dragging_=startValid_;
    if (!dragging_) endDrag();
    return dragging_;
}

Transform TransformGizmo::updateDrag(const OrbitCamera& camera, float screenX, float screenY) const {
    if (!dragging_) return initialLocal_;
    Transform result=initialLocal_;
    if (mode_==GizmoMode::Rotate) {
        glm::vec3 current;
        if (!intersectPlane(camera,screenX,screenY,pivotWorld_,axisWorld_,current)) return result;
        const glm::vec3 currentVector=normalize3(current-pivotWorld_);
        float angle=std::atan2(dot3(axisWorld_,cross3(rotateStartVector_,currentVector)),
                               std::clamp(dot3(rotateStartVector_,currentVector),-1.0f,1.0f));
        angle=snapValue(angle,style.snapRotateRadians);
        if (space_==GizmoSpace::Local) {
            glm::vec3 localAxis{1.0f,0.0f,0.0f};
            if (activeAxis_==GizmoAxis::Y) localAxis={0.0f,1.0f,0.0f};
            else if (activeAxis_==GizmoAxis::Z) localAxis={0.0f,0.0f,1.0f};
            result.rotation=(initialLocal_.rotation*Quat::fromAxisAngle(localAxis,angle)).normalized();
        } else {
            const Quat parentRotation=quatFromMatrix(parentWorld_);
            const glm::vec3 axisInParent=parentRotation.conjugate().rotateVec(axisWorld_);
            result.rotation=(Quat::fromAxisAngle(axisInParent,angle)*initialLocal_.rotation).normalized();
        }
        return result;
    }
    glm::vec3 deltaWorld{0.0f};
    if (activeAxis_==GizmoAxis::X || activeAxis_==GizmoAxis::Y || activeAxis_==GizmoAxis::Z) {
        float parameter=0.0f;
        if (!closestRayAxis(camera,screenX,screenY,pivotWorld_,axisWorld_,parameter)) return result;
        float delta=parameter-startAxisParameter_;
        if (mode_==GizmoMode::Translate) {
            delta=snapValue(delta,style.snapTranslate);
            deltaWorld=axisWorld_*delta;
        } else {
            float factor=1.0f+delta/std::max(worldRadius_,1.0e-4f);
            factor=snapValue(factor,style.snapScale);
            const Quat parentRotation=quatFromMatrix(parentWorld_);
            glm::vec3 localAxis=parentRotation.conjugate().rotateVec(axisWorld_);
            if (space_==GizmoSpace::Local) {
                localAxis={1.0f,0.0f,0.0f};
                if (activeAxis_==GizmoAxis::Y) localAxis={0.0f,1.0f,0.0f};
                else if (activeAxis_==GizmoAxis::Z) localAxis={0.0f,0.0f,1.0f};
            }
            const int index=std::abs(localAxis.x)>std::abs(localAxis.y)
                ? (std::abs(localAxis.x)>std::abs(localAxis.z)?0:2)
                : (std::abs(localAxis.y)>std::abs(localAxis.z)?1:2);
            float* scale=&result.scale.x;
            float next=scale[index]*factor;
            if (std::abs(next)<1.0e-3f) next=std::signbit(next)?-1.0e-3f:1.0e-3f;
            scale[index]=next;
            return result;
        }
    } else {
        glm::vec3 current;
        if (!intersectPlane(camera,screenX,screenY,pivotWorld_,planeNormal_,current)) return result;
        deltaWorld=current-dragStartWorld_;
        if (mode_==GizmoMode::Translate) {
            const float snap=style.snapTranslate;
            if (snap>0.0f) {
                deltaWorld.x=snapValue(deltaWorld.x,snap);
                deltaWorld.y=snapValue(deltaWorld.y,snap);
                deltaWorld.z=snapValue(deltaWorld.z,snap);
            }
        } else {
            const Quat parentRotation=quatFromMatrix(parentWorld_);
            const glm::vec3 localDelta=parentRotation.conjugate().rotateVec(deltaWorld);
            const float factor=std::max(1.0e-3f,1.0f+length3(localDelta)/std::max(worldRadius_,1.0e-4f));
            const auto axes=basisFor((parentRotation*initialLocal_.rotation).normalized(),space_);
            const float value=factor;
            for (int i=0;i<3;++i) {
                const float contribution=std::abs(dot3(localDelta,axes[static_cast<std::size_t>(i)]));
                if (contribution>0.0f) {
                    float* scale=&result.scale.x;
                    float next=scale[i]*(1.0f+contribution/std::max(worldRadius_,1.0e-4f));
                    if (std::abs(next)<1.0e-3f) next=1.0e-3f;
                    scale[i]=next;
                }
            }
            (void)value;
            return result;
        }
    }
    const glm::vec3 localDelta=mat4TransformVector(inverseParent_,deltaWorld);
    result.position=initialLocal_.position+localDelta;
    return result;
}

void TransformGizmo::endDrag() {
    dragging_=false; activeAxis_=GizmoAxis::None; activeNode_={}; startValid_=false;
}
bool TransformGizmo::isDragging() const { return dragging_; }
GizmoAxis TransformGizmo::activeAxis() const { return activeAxis_; }
NodeHandle TransformGizmo::activeNode() const { return activeNode_; }
const Transform& TransformGizmo::initialLocalTransform() const { return initialLocal_; }

}  // namespace aether::scene
