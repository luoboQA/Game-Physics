#include "EPA.h"
#include "RigidBody.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace {
const float kTolerance = 1e-4f;
struct Face { int a, b, c; Vec3 normal; float distance; };
bool MakeFace(const std::vector<CSOSupport>& v, int a, int b, int c, Face& out) {
    Vec3 n = (v[b].csoPoint - v[a].csoPoint).Cross(v[c].csoPoint - v[a].csoPoint);
    float len = n.Length();
    if (len < 1e-7f) return false;
    n *= 1.0f / len;
    if (n.Dot(v[a].csoPoint) < 0) { std::swap(b, c); n = -n; }
    out = {a, b, c, n, n.Dot(v[a].csoPoint)};
    return true;
}
struct Edge { int a, b; };
void AddBoundaryEdge(std::vector<Edge>& edges, int a, int b) {
    for (std::vector<Edge>::iterator it = edges.begin(); it != edges.end(); ++it)
        if (it->a == b && it->b == a) { edges.erase(it); return; }
    edges.push_back({a, b});
}
}

bool EPA(const Collider* a, const Collider* b, const std::vector<CSOSupport>& simplex, ContactManifold* result) {
    if (!a || !b || !result || simplex.size() != 4) return false;
    std::vector<CSOSupport> vertices = simplex;
    std::vector<Face> faces;
    Face f;
    if (MakeFace(vertices, 0, 1, 2, f)) faces.push_back(f);
    if (MakeFace(vertices, 0, 3, 1, f)) faces.push_back(f);
    if (MakeFace(vertices, 0, 2, 3, f)) faces.push_back(f);
    if (MakeFace(vertices, 1, 3, 2, f)) faces.push_back(f);
    if (faces.size() != 4) return false;
    for (int iteration = 0; iteration < 64; ++iteration) {
        int closest = 0;
        for (size_t i = 1; i < faces.size(); ++i) if (faces[i].distance < faces[closest].distance) closest = (int)i;
        Face face = faces[closest];
        CSOSupport p = GetCSOSupport(a, b, face.normal);
        const float supportDistance = p.csoPoint.Dot(face.normal);
        if (supportDistance - face.distance < kTolerance) {
            float u, v, w;
            ClosestPointOnTriangle(Vec3(), vertices[face.a].csoPoint, vertices[face.b].csoPoint, vertices[face.c].csoPoint, u, v, w);
            // For A - B this face normal points from A towards B, which is
            // the convention used by the impulse solver.
            result->normal = face.normal;
            result->penetrationDepth = std::max(0.0f, face.distance);
            result->contactPointA = vertices[face.a].pointA * u + vertices[face.b].pointA * v + vertices[face.c].pointA * w;
            result->contactPointB = vertices[face.a].pointB * u + vertices[face.b].pointB * v + vertices[face.c].pointB * w;
            result->localContactA = a->body ? a->body->GlobalToLocal(result->contactPointA) : result->contactPointA;
            result->localContactB = b->body ? b->body->GlobalToLocal(result->contactPointB) : result->contactPointB;
            return true;
        }
        int newIndex = (int)vertices.size(); vertices.push_back(p);
        std::vector<Edge> boundary;
        for (std::vector<Face>::iterator it = faces.begin(); it != faces.end();) {
            if (it->normal.Dot(p.csoPoint - vertices[it->a].csoPoint) > kTolerance) {
                AddBoundaryEdge(boundary, it->a, it->b); AddBoundaryEdge(boundary, it->b, it->c); AddBoundaryEdge(boundary, it->c, it->a);
                it = faces.erase(it);
            } else ++it;
        }
        for (size_t i = 0; i < boundary.size(); ++i) if (MakeFace(vertices, boundary[i].a, boundary[i].b, newIndex, f)) faces.push_back(f);
        if (faces.empty()) return false;
    }
    return false;
}

Vec3 ClosestPointOnTriangle(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c, float& u, float& v, float& w) {
    Vec3 ab=b-a, ac=c-a, ap=p-a; float d1=ab.Dot(ap), d2=ac.Dot(ap);
    if (d1<=0 && d2<=0) { u=1;v=w=0;return a; }
    Vec3 bp=p-b; float d3=ab.Dot(bp), d4=ac.Dot(bp);
    if (d3>=0 && d4<=d3) { v=1;u=w=0;return b; }
    float vc=d1*d4-d3*d2; if (vc<=0 && d1>=0 && d3<=0) { v=d1/(d1-d3);u=1-v;w=0;return a+ab*v; }
    Vec3 cp=p-c; float d5=ab.Dot(cp), d6=ac.Dot(cp);
    if (d6>=0 && d5<=d6) { w=1;u=v=0;return c; }
    float vb=d5*d2-d1*d6; if (vb<=0 && d2>=0 && d6<=0) { w=d2/(d2-d6);u=1-w;v=0;return a+ac*w; }
    float va=d3*d6-d5*d4; if (va<=0 && d4-d3>=0 && d5-d6>=0) { w=(d4-d3)/((d4-d3)+(d5-d6));u=0;v=1-w;return b+(c-b)*w; }
    float inv=1.0f/(va+vb+vc); v=vb*inv; w=vc*inv; u=1-v-w; return a+ab*v+ac*w;
}
