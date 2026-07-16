#include "GJK.h"
#include "RigidBody.h"
#include <cmath>

namespace {
const float kEpsilon = 1e-6f;

bool SameDirection(const Vec3& a, const Vec3& b) { return a.Dot(b) > 0.0f; }

// The newest simplex vertex is always at the end of the vector.
bool HandleSimplex(std::vector<CSOSupport>& s, Vec3& direction) {
    const Vec3 A = s.back().csoPoint;
    const Vec3 AO = -A;
    if (s.size() == 2) {
        const Vec3 B = s[0].csoPoint;
        const Vec3 AB = B - A;
        if (SameDirection(AB, AO)) direction = AB.Cross(AO).Cross(AB);
        else { s.erase(s.begin()); direction = AO; }
        return false;
    }
    if (s.size() == 3) {
        const Vec3 B = s[1].csoPoint;
        const Vec3 C = s[0].csoPoint;
        const Vec3 AB = B - A, AC = C - A;
        const Vec3 ABC = AB.Cross(AC);
        const Vec3 acPerp = ABC.Cross(AC);
        if (SameDirection(acPerp, AO)) {
            if (SameDirection(AC, AO)) { s.erase(s.begin() + 1); direction = AC.Cross(AO).Cross(AC); }
            else { s.erase(s.begin()); s.erase(s.begin()); direction = AO; }
            return false;
        }
        const Vec3 abPerp = AB.Cross(ABC);
        if (SameDirection(abPerp, AO)) {
            if (SameDirection(AB, AO)) { s.erase(s.begin()); direction = AB.Cross(AO).Cross(AB); }
            else { s.erase(s.begin()); s.erase(s.begin()); direction = AO; }
            return false;
        }
        if (SameDirection(ABC, AO)) direction = ABC;
        else { std::swap(s[0], s[1]); direction = -ABC; }
        return false;
    }
    const Vec3 B = s[2].csoPoint, C = s[1].csoPoint, D = s[0].csoPoint;
    const Vec3 AB = B - A, AC = C - A, AD = D - A;
    Vec3 ABC = AB.Cross(AC), ACD = AC.Cross(AD), ADB = AD.Cross(AB);
    // Orient every face away from its opposite tetrahedron vertex.
    if (ABC.Dot(AD) > 0) ABC = -ABC;
    if (ACD.Dot(AB) > 0) ACD = -ACD;
    if (ADB.Dot(AC) > 0) ADB = -ADB;
    if (SameDirection(ABC, AO)) { s.erase(s.begin()); direction = ABC; return false; }
    if (SameDirection(ACD, AO)) { s.erase(s.begin() + 2); direction = ACD; return false; }
    if (SameDirection(ADB, AO)) { s.erase(s.begin() + 1); direction = ADB; return false; }
    return true;
}
}

CSOSupport GetCSOSupport(const Collider* a, const Collider* b, const Vec3& direction) {
    CSOSupport out;
    Vec3 d = direction.LengthSq() > kEpsilon * kEpsilon ? direction.Normalized() : Vec3(1, 0, 0);
    out.pointA = a->SupportWorld(d);
    out.pointB = b->SupportWorld(-d);
    out.localPointA = a->body ? a->body->GlobalToLocal(out.pointA) : out.pointA;
    out.localPointB = b->body ? b->body->GlobalToLocal(out.pointB) : out.pointB;
    out.csoPoint = out.pointA - out.pointB;
    return out;
}

bool UpdateSimplex(std::vector<CSOSupport>& simplex, Vec3& newDirection) {
    return HandleSimplex(simplex, newDirection);
}
bool LineCase(const std::vector<CSOSupport>&, Vec3&) { return false; }
bool TriangleCase(std::vector<CSOSupport>& simplex, Vec3& direction) { return HandleSimplex(simplex, direction); }
bool TetrahedronCase(std::vector<CSOSupport>& simplex, Vec3& direction) { return HandleSimplex(simplex, direction); }

bool GJK(const Collider* a, const Collider* b, GJKResult* result) {
    if (result) { result->isColliding = false; result->simplex.clear(); }
    if (!a || !b) return false;
    std::vector<CSOSupport> simplex;
    Vec3 direction = b->GetWorldCentroid() - a->GetWorldCentroid();
    if (direction.LengthSq() < kEpsilon * kEpsilon) direction = Vec3(1, 0, 0);
    simplex.push_back(GetCSOSupport(a, b, direction));
    direction = -simplex.back().csoPoint;
    for (int i = 0; i < 64; ++i) {
        if (direction.LengthSq() < kEpsilon * kEpsilon) break;
        CSOSupport p = GetCSOSupport(a, b, direction);
        if (p.csoPoint.Dot(direction) < kEpsilon) { if (result) result->simplex = simplex; return false; }
        simplex.push_back(p);
        if (HandleSimplex(simplex, direction)) {
            if (result) { result->isColliding = true; result->simplex = simplex; }
            return true;
        }
    }
    if (result) result->simplex = simplex;
    return false;
}
