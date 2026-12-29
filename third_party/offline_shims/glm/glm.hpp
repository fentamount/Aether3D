#pragma once
#include <algorithm>
#include <cmath>
namespace glm {
template<class T> struct tvec4;
template<class T> struct tvec2 { T x{},y{}; tvec2()=default; tvec2(T a,T b):x(a),y(b){}; };
template<class T> struct tvec3 { T x{},y{},z{}; tvec3()=default; explicit tvec3(T s):x(s),y(s),z(s){}; tvec3(T a,T b,T c):x(a),y(b),z(c){}; template<class U> explicit tvec3(const tvec3<U>&v):x(T(v.x)),y(T(v.y)),z(T(v.z)){}; explicit tvec3(const tvec4<T>&v); T& operator[](int i){return (&x)[i];} const T& operator[](int i)const{return (&x)[i];} };
template<class T> struct tvec4 { T x{},y{},z{},w{}; tvec4()=default; tvec4(T a,T b,T c,T d):x(a),y(b),z(c),w(d){}; tvec4(tvec2<T> a,T c,T d):x(a.x),y(a.y),z(c),w(d){}; explicit tvec4(const tvec3<T>&v,T d):x(v.x),y(v.y),z(v.z),w(d){}; };
using vec2=tvec2<float>; using vec3=tvec3<float>; using vec4=tvec4<float>; using dvec2=tvec2<double>; using dvec3=tvec3<double>;
template<class T> tvec3<T>::tvec3(const tvec4<T>&v):x(v.x),y(v.y),z(v.z){}
template<class T> tvec3<T> operator+(tvec3<T>a,tvec3<T>b){return {a.x+b.x,a.y+b.y,a.z+b.z};}
template<class T> tvec2<T> operator-(tvec2<T>a,tvec2<T>b){return {a.x-b.x,a.y-b.y};}
template<class T> tvec2<T> operator+(tvec2<T>a,tvec2<T>b){return {a.x+b.x,a.y+b.y};}
template<class T> tvec2<T> operator*(tvec2<T>a,T s){return {a.x*s,a.y*s};}
template<class T> tvec3<T> operator-(tvec3<T>a,tvec3<T>b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
template<class T> tvec3<T> operator*(tvec3<T>a,T s){return {a.x*s,a.y*s,a.z*s};}
template<class T> tvec3<T> operator*(T s,tvec3<T>a){return a*s;}
template<class T> tvec3<T> operator/(tvec3<T>a,T s){return {a.x/s,a.y/s,a.z/s};}
template<class T> tvec4<T> operator-(tvec4<T>a,tvec4<T>b){return {a.x-b.x,a.y-b.y,a.z-b.z,a.w-b.w};}
template<class T> tvec4<T>& operator/=(tvec4<T>&a,T s){a.x/=s;a.y/=s;a.z/=s;a.w/=s;return a;}
template<class T> T dot(tvec3<T>a,tvec3<T>b){return a.x*b.x+a.y*b.y+a.z*b.z;}
template<class T> tvec3<T> cross(tvec3<T>a,tvec3<T>b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
template<class T> T length(tvec3<T>a){return std::sqrt(dot(a,a));}
template<class T> tvec3<T> normalize(tvec3<T>a){T l=length(a);return l? a/l:a;}
template<class T> tvec3<T> min(tvec3<T>a,tvec3<T>b){return {std::min(a.x,b.x),std::min(a.y,b.y),std::min(a.z,b.z)};}
template<class T> tvec3<T> max(tvec3<T>a,tvec3<T>b){return {std::max(a.x,b.x),std::max(a.y,b.y),std::max(a.z,b.z)};}
struct mat4 { float m[4][4]{}; mat4(float d=1.f){for(int i=0;i<4;i++)m[i][i]=d;} };
inline vec4 operator*(const mat4&m,vec4 v){return {m.m[0][0]*v.x+m.m[0][1]*v.y+m.m[0][2]*v.z+m.m[0][3]*v.w,m.m[1][0]*v.x+m.m[1][1]*v.y+m.m[1][2]*v.z+m.m[1][3]*v.w,m.m[2][0]*v.x+m.m[2][1]*v.y+m.m[2][2]*v.z+m.m[2][3]*v.w,m.m[3][0]*v.x+m.m[3][1]*v.y+m.m[3][2]*v.z+m.m[3][3]*v.w};}
inline vec3 operator-(vec3 a,vec3 b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
inline float length(vec3 a){return std::sqrt(a.x*a.x+a.y*a.y+a.z*a.z);}
inline vec3 normalize(vec3 a){float l=length(a);return l?a*(1.f/l):a;}
}
