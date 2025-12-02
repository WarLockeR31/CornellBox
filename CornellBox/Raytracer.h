#pragma once
#include <cmath>
#include <algorithm>
#include <limits>
#include <random>

#include "Vec3.h"

struct Ray
{
    Vec3 origin;
    Vec3 dir; 
};

enum WallId
{
    WALL_FLOOR = 0,
    WALL_CEILING,
    WALL_LEFT,
    WALL_RIGHT,
    WALL_BACK,
    WALL_FRONT,
    WALL_COUNT
};

struct SceneState
{
    int  mirrorWall = -1;          
    bool causticsEnabled = false; 

    bool secondLightEnabled = false;
    Vec3 secondLightPos     = Vec3(1.5f, 1.5f, 0.0f);

    bool cubeMirror        = false;
    bool sphereMirror      = false;
    bool cubeTransparent   = false;
    bool sphereTransparent = false;

    bool cube2Mirror        = false;
    bool sphere2Mirror      = false;
    bool cube2Transparent   = false;
    bool sphere2Transparent = false;
};

struct HitInfo
{
    float t;
    Vec3  pos;
    Vec3  normal;
    Vec3  color;
    bool  mirror;
    bool  transparent;
    float transparency; 
    int   objectId;
};

constexpr float BOX_SIZE                = 3.0f;
constexpr float EPSILON                 = 0.001f;
constexpr int   MAX_SHADOW_STEPS        = 6;
constexpr int   MAX_DEPTH               = 8;
constexpr float TRANSPARENCY_GLASS      = 0.96f;
constexpr float TRANSPARENCY_GLASS_CUBE = 0.70f;
constexpr float IOR_GLASS               = 1.4f;

const Vec3  LIGHT0_CENTER   = Vec3(0.0f, BOX_SIZE - 0.1f, -1.5f); 
const float LIGHT0_HALF_X  = 0.8f;  
const float LIGHT0_HALF_Z  = 0.5f;  

const Vec3  LIGHT0_EMISSIVE_COLOR       = Vec3(1.0f, 1.0f, 1.0f);
const float LIGHT0_EMISSIVE_INTENSITY   = 15.0f; 


const Vec3  COLOR_WHITE     (0.8f, 0.8f, 0.8f);
const Vec3  COLOR_RED       (0.8f, 0.1f, 0.1f);
const Vec3  COLOR_GREEN     (0.1f, 0.8f, 0.1f);
const Vec3  COLOR_GRAY      (0.7f, 0.7f, 0.7f);
const Vec3  COLOR_BLUE      (0.1f, 0.1f, 0.9f);
const Vec3  COLOR_YELLOW    (0.8f, 0.8f, 0.2f); 
const Vec3  COLOR_CYAN      (0.2f, 0.8f, 0.8f); 
const Vec3  BACKGROUND_COLOR(0.0f, 0.0f, 0.0f);

constexpr int   CAUSTIC_RES_X = 1024;
constexpr int   CAUSTIC_RES_Z = 1024;
static float    g_caustics[CAUSTIC_RES_X][CAUSTIC_RES_Z];
static bool     g_causticsBuilt = true;


inline float clampf(float x, float a, float b)
{
    return std::max(a, std::min(b, x));
}

inline Vec3 reflectVec(const Vec3& I, const Vec3& N)
{
    return I - N * (2.0f * dot(N, I));
}

inline bool refractVec(const Vec3& I, const Vec3& N, float eta, Vec3& outRefr)
{
    float cosi = -dot(N, I);
    float k = 1.0f - eta * eta * (1.0f - cosi * cosi);
    if (k < 0.0f)
    {
        return false;
    }
    outRefr = I * eta + N * (eta * cosi - std::sqrt(k));
    return true;
}

inline float fresnelSchlick(float cosTheta, float etai, float etat)
{
    float r0 = (etai - etat) / (etai + etat);
    r0 = r0 * r0;
    float oneMinusCos = 1.0f - cosTheta;
    return r0 + (1.0f - r0) * std::pow(oneMinusCos, 5.0f);
}


#pragma region Intersections
// ------------------------------------------------------------- Intersections -------------------------------------------------------------
inline bool intersectSingleWall(const SceneState& scene, int wallId, const Ray& ray, HitInfo& hit)
{
    Vec3 n;
    float planeCoord;
    float denom;
    float t;

    const Vec3& ro = ray.origin;
    const Vec3& rd = ray.dir;

    if (wallId == WALL_FLOOR)
    {
        n = Vec3(0.0f, 1.0f, 0.0f);
        planeCoord = -BOX_SIZE;
        denom = rd.y;
        if (std::fabs(denom) < 1e-6f) return false;
        t = (planeCoord - ro.y) / denom;
    }
    else if (wallId == WALL_CEILING)
    {
        n = Vec3(0.0f, -1.0f, 0.0f);
        planeCoord = BOX_SIZE;
        denom = rd.y;
        if (std::fabs(denom) < 1e-6f) return false;
        t = (planeCoord - ro.y) / denom;
    }
    else if (wallId == WALL_LEFT)
    {
        n = Vec3(1.0f, 0.0f, 0.0f);
        planeCoord = -BOX_SIZE;
        denom = rd.x;
        if (std::fabs(denom) < 1e-6f) return false;
        t = (planeCoord - ro.x) / denom;
    }
    else if (wallId == WALL_RIGHT)
    {
        n = Vec3(-1.0f, 0.0f, 0.0f);
        planeCoord = BOX_SIZE;
        denom = rd.x;
        if (std::fabs(denom) < 1e-6f) return false;
        t = (planeCoord - ro.x) / denom;
    }
    else if (wallId == WALL_BACK)
    {
        n = Vec3(0.0f, 0.0f, 1.0f);
        planeCoord = -BOX_SIZE;
        denom = rd.z;
        if (std::fabs(denom) < 1e-6f) return false;
        t = (planeCoord - ro.z) / denom;
    }
    else
    {
        n = Vec3(0.0f, 0.0f, -1.0f);
        planeCoord = BOX_SIZE;
        denom = rd.z;
        if (std::fabs(denom) < 1e-6f) return false;
        t = (planeCoord - ro.z) / denom;
    }

    if (t <= EPSILON) return false;

    Vec3 p = ro + rd * t;

    if (wallId == WALL_FLOOR || wallId == WALL_CEILING)
    {
        // x,z
        if (p.x < -BOX_SIZE || p.x > BOX_SIZE || p.z < -BOX_SIZE || p.z > BOX_SIZE)
            return false;
    }
    else if (wallId == WALL_LEFT || wallId == WALL_RIGHT)
    {
        // y,z
        if (p.y < -BOX_SIZE || p.y > BOX_SIZE || p.z < -BOX_SIZE || p.z > BOX_SIZE)
            return false;
    }
    else
    {
        // x,y
        if (p.x < -BOX_SIZE || p.x > BOX_SIZE || p.y < -BOX_SIZE || p.y > BOX_SIZE)
            return false;
    }

    hit.t = t;
    hit.pos = p;
    hit.normal = normalize(n);
    hit.mirror = (wallId == scene.mirrorWall);
    hit.transparent = false;
    hit.transparency = 0.0f;
    hit.objectId = wallId;

    if      (wallId == WALL_LEFT)   hit.color = COLOR_RED;
    else if (wallId == WALL_RIGHT)  hit.color = COLOR_GREEN;
    else                            hit.color = COLOR_WHITE;

    return true;
}

inline bool intersectWalls(const SceneState& scene, const Ray& ray, HitInfo& bestHit)
{
    bool hitAnything = false;
    bestHit.t = std::numeric_limits<float>::infinity();

    HitInfo h;
    for (int wall = 0; wall < WALL_COUNT; ++wall)
    {
        if (intersectSingleWall(scene, wall, ray, h) && h.t < bestHit.t)
        {
            bestHit = h;
            hitAnything = true;
        }
    }
    return hitAnything;
}

// ---------------------- CUBE 1 ----------------------
inline bool intersectCube(const SceneState& scene, const Ray& ray, HitInfo& hit)
{
    // Transform
    Vec3 center   = Vec3(-1.3f, -BOX_SIZE + 1.6f, -1.3f);
    Vec3 halfSize = Vec3(1.0f, 1.6f, 1.0f);

    const float angleDeg = 35.0f;
    const float angleRad = angleDeg * (3.14159265f / 180.0f);

    float c = std::cos(-angleRad);
    float s = std::sin(-angleRad);

    Vec3 roWorld = ray.origin;
    Vec3 rdWorld = ray.dir;

    Vec3 ro = roWorld - center;
    Vec3 rd = rdWorld;

    Vec3 roLocal(
        ro.x * c - ro.z * s,
        ro.y,
        ro.x * s + ro.z * c
    );

    Vec3 rdLocal(
        rd.x * c - rd.z * s,
        rd.y,
        rd.x * s + rd.z * c
    );

    // Bounding box intersection
    Vec3 minB = -halfSize;
    Vec3 maxB =  halfSize;

    Vec3 invDir(1.0f / rdLocal.x, 1.0f / rdLocal.y, 1.0f / rdLocal.z);
    Vec3 t0 = (minB - roLocal) * invDir;
    Vec3 t1 = (maxB - roLocal) * invDir;

    Vec3 tmin = minVec(t0, t1);
    Vec3 tmax = maxVec(t0, t1);

    float tNear = std::max(std::max(tmin.x, tmin.y), tmin.z);
    float tFar  = std::min(std::min(tmax.x, tmax.y), tmax.z);

    if (tFar < EPSILON || tNear > tFar)
        return false;

    float tHit = (tNear > EPSILON) ? tNear : tFar;
    if (tHit <= EPSILON)
        return false;

    // Point and normal
    Vec3 hitPosLocal = roLocal + rdLocal * tHit;

    Vec3 nLocal(0.0f, 0.0f, 0.0f);
    float eps = 1e-3f;

    if      (std::fabs(hitPosLocal.x - minB.x) < eps) nLocal = Vec3(-1.0f, 0.0f, 0.0f);
    else if (std::fabs(hitPosLocal.x - maxB.x) < eps) nLocal = Vec3( 1.0f, 0.0f, 0.0f);
    else if (std::fabs(hitPosLocal.y - minB.y) < eps) nLocal = Vec3( 0.0f,-1.0f, 0.0f);
    else if (std::fabs(hitPosLocal.y - maxB.y) < eps) nLocal = Vec3( 0.0f, 1.0f, 0.0f);
    else if (std::fabs(hitPosLocal.z - minB.z) < eps) nLocal = Vec3( 0.0f, 0.0f,-1.0f);
    else if (std::fabs(hitPosLocal.z - maxB.z) < eps) nLocal = Vec3( 0.0f, 0.0f, 1.0f);

    // World space
    float cW = std::cos(angleRad);
    float sW = std::sin(angleRad);

    Vec3 hitPosWorld(
        hitPosLocal.x * cW - hitPosLocal.z * sW,
        hitPosLocal.y,
        hitPosLocal.x * sW + hitPosLocal.z * cW
    );
    hitPosWorld += center;

    Vec3 nWorld(
        nLocal.x * cW - nLocal.z * sW,
        nLocal.y,
        nLocal.x * sW + nLocal.z * cW
    );

    hit.t          = tHit;
    hit.pos        = hitPosWorld;
    hit.normal     = normalize(nWorld);
    hit.color      = COLOR_GRAY;
    hit.mirror     = scene.cubeMirror;
    hit.transparent = scene.cubeTransparent;
    hit.transparency = scene.cubeTransparent ? TRANSPARENCY_GLASS_CUBE : 0.0f;
    hit.objectId   = 10;

    return true;
}

// ---------------------- CUBE 2 ----------------------
inline bool intersectCube2(const SceneState& scene, const Ray& ray, HitInfo& hit)
{
    Vec3 center   = Vec3(0.f, -BOX_SIZE + 0.5f, 0.f);
    Vec3 halfSize = Vec3(0.5f, 0.5f, 0.5f);

    const float angleDeg = -20.0f;
    const float angleRad = angleDeg * (3.14159265f / 180.0f);

    float c = std::cos(-angleRad);
    float s = std::sin(-angleRad);

    Vec3 roWorld = ray.origin;
    Vec3 rdWorld = ray.dir;

    Vec3 ro = roWorld - center;
    Vec3 rd = rdWorld;

    Vec3 roLocal(ro.x * c - ro.z * s, ro.y, ro.x * s + ro.z * c);
    Vec3 rdLocal(rd.x * c - rd.z * s, rd.y, rd.x * s + rd.z * c);

    Vec3 minB = -halfSize;
    Vec3 maxB =  halfSize;

    Vec3 invDir(1.0f / rdLocal.x, 1.0f / rdLocal.y, 1.0f / rdLocal.z);
    Vec3 t0 = (minB - roLocal) * invDir;
    Vec3 t1 = (maxB - roLocal) * invDir;

    Vec3 tmin = minVec(t0, t1);
    Vec3 tmax = maxVec(t0, t1);

    float tNear = std::max(std::max(tmin.x, tmin.y), tmin.z);
    float tFar  = std::min(std::min(tmax.x, tmax.y), tmax.z);

    if (tFar < EPSILON || tNear > tFar) return false;

    float tHit = (tNear > EPSILON) ? tNear : tFar;
    if (tHit <= EPSILON) return false;

    Vec3 hitPosLocal = roLocal + rdLocal * tHit;
    Vec3 nLocal(0.0f, 0.0f, 0.0f);
    float eps = 1e-3f;

    if      (std::fabs(hitPosLocal.x - minB.x) < eps) nLocal = Vec3(-1.0f, 0.0f, 0.0f);
    else if (std::fabs(hitPosLocal.x - maxB.x) < eps) nLocal = Vec3( 1.0f, 0.0f, 0.0f);
    else if (std::fabs(hitPosLocal.y - minB.y) < eps) nLocal = Vec3( 0.0f,-1.0f, 0.0f);
    else if (std::fabs(hitPosLocal.y - maxB.y) < eps) nLocal = Vec3( 0.0f, 1.0f, 0.0f);
    else if (std::fabs(hitPosLocal.z - minB.z) < eps) nLocal = Vec3( 0.0f, 0.0f,-1.0f);
    else if (std::fabs(hitPosLocal.z - maxB.z) < eps) nLocal = Vec3( 0.0f, 0.0f, 1.0f);

    float cW = std::cos(angleRad);
    float sW = std::sin(angleRad);
    Vec3 hitPosWorld(
        hitPosLocal.x * cW - hitPosLocal.z * sW,
        hitPosLocal.y,
        hitPosLocal.x * sW + hitPosLocal.z * cW
    );
    hitPosWorld += center;

    Vec3 nWorld(
        nLocal.x * cW - nLocal.z * sW,
        nLocal.y,
        nLocal.x * sW + nLocal.z * cW
    );

    hit.t            = tHit;
    hit.pos          = hitPosWorld;
    hit.normal       = normalize(nWorld);
    hit.color        = COLOR_YELLOW;
    hit.mirror       = scene.cube2Mirror;
    hit.transparent  = scene.cube2Transparent;
    hit.transparency = scene.cube2Transparent ? TRANSPARENCY_GLASS_CUBE : 0.0f;
    hit.objectId     = 11; 

    return true;
}


// ---------------------- SPHERE 1 ----------------------
inline bool intersectSphere(const SceneState& scene, const Ray& ray, HitInfo& hit)
{
    Vec3 ro = ray.origin;
    Vec3 rd = ray.dir;

    Vec3 center(1.5f, -BOX_SIZE + 1.2f, -1.0f);
    float radius = 1.0f;

    Vec3 oc = ro - center;
    float b = dot(oc, rd);
    float c = dot(oc, oc) - radius * radius;
    float disc = b * b - c;
    if (disc < 0.0f) return false;

    float s = std::sqrt(disc);
    float t1 = -b - s;
    float t2 = -b + s;

    float tHit = (t1 > EPSILON) ? t1 : t2;
    if (tHit <= EPSILON) return false;

    hit.t = tHit;
    hit.pos = ro + rd * tHit;
    hit.normal = normalize(hit.pos - center);
    hit.color = COLOR_BLUE;
    hit.mirror = scene.sphereMirror;
    hit.transparent = scene.sphereTransparent;
    hit.transparency = scene.sphereTransparent ? TRANSPARENCY_GLASS : 0.0f;
    hit.objectId = 20;
    return true;
}

// ---------------------- SPHERE 2 ----------------------
inline bool intersectSphere2(const SceneState& scene, const Ray& ray, HitInfo& hit)
{
    Vec3 ro = ray.origin;
    Vec3 rd = ray.dir;
    Vec3 center(-1.3f, -BOX_SIZE + 4.0f, -1.3f);
    float radius = 0.8f;

    Vec3 oc = ro - center;
    float b = dot(oc, rd);
    float c = dot(oc, oc) - radius * radius;
    float disc = b * b - c;
    if (disc < 0.0f) return false;

    float s = std::sqrt(disc);
    float t1 = -b - s;
    float t2 = -b + s;

    float tHit = (t1 > EPSILON) ? t1 : t2;
    if (tHit <= EPSILON) return false;

    hit.t = tHit;
    hit.pos = ro + rd * tHit;
    hit.normal = normalize(hit.pos - center);
    hit.color = COLOR_CYAN;
    hit.mirror = scene.sphere2Mirror;
    hit.transparent = scene.sphere2Transparent;
    hit.transparency = scene.sphere2Transparent ? TRANSPARENCY_GLASS : 0.0f;
    hit.objectId = 21; // ID 21
    return true;
}

// ---------------------- SCENE INTERSECTION ----------------------
inline bool intersectScene(const SceneState& scene, const Ray& ray, HitInfo& bestHit)
{
    bool hitAnything = false;
    bestHit.t = std::numeric_limits<float>::infinity();

    HitInfo h;
    if (intersectWalls(scene, ray, h) && h.t < bestHit.t)
    {
        bestHit = h;
        hitAnything = true;
    }
    // Cube 1
    if (intersectCube(scene, ray, h) && h.t < bestHit.t)
    {
        bestHit = h;
        hitAnything = true;
    }
    // Cube 2 (New)
    if (intersectCube2(scene, ray, h) && h.t < bestHit.t)
    {
        bestHit = h;
        hitAnything = true;
    }
    // Sphere 1
    if (intersectSphere(scene, ray, h) && h.t < bestHit.t)
    {
        bestHit = h;
        hitAnything = true;
    }
    // Sphere 2 (New)
    if (intersectSphere2(scene, ray, h) && h.t < bestHit.t)
    {
        bestHit = h;
        hitAnything = true;
    }

    return hitAnything;
}
#pragma endregion


#pragma region Caustics
// ------------------------------------------------------------- Caustics -------------------------------------------------------------
inline bool floorToCausticUV(const Vec3& p, int& ix, int& iz)
{
    float u = (p.x + BOX_SIZE) / (2.0f * BOX_SIZE); // 0..1
    float v = (p.z + BOX_SIZE) / (2.0f * BOX_SIZE); // 0..1

    if (u < 0.f || u > 1.f || v < 0.f || v > 1.f)
        return false;

    ix = std::clamp(int(u * CAUSTIC_RES_X), 0, CAUSTIC_RES_X - 1);
    iz = std::clamp(int(v * CAUSTIC_RES_Z), 0, CAUSTIC_RES_Z - 1);
    return true;
}

inline void clearCaustics()
{
    for (int x = 0; x < CAUSTIC_RES_X; ++x)
        for (int z = 0; z < CAUSTIC_RES_Z; ++z)
            g_caustics[x][z] = 0.0f;

    g_causticsBuilt = false;
}

inline void buildCaustics(const SceneState& scene, int photonCount = 100000000)
{
    clearCaustics();

    if (!scene.causticsEnabled) 
    {
        g_causticsBuilt = true; 
        return;
    }

    std::mt19937 rng(1234);
    std::uniform_real_distribution<float> uni(0.0f, 1.0f);
    
    Vec3 lightCenter = LIGHT0_CENTER;
    float halfSizeX = LIGHT0_HALF_X;
    float halfSizeZ = LIGHT0_HALF_Z;

    Vec3 totalFlux(40.0f, 40.0f, 40.0f);
    Vec3 photonPower = totalFlux / float(photonCount);

    for (int i = 0; i < photonCount; ++i)
    {
        float rx = uni(rng) * 2.0f - 1.0f; 
        float rz = uni(rng) * 2.0f - 1.0f;
        Vec3 pos = lightCenter + Vec3(rx * halfSizeX, 0.0f, rz * halfSizeZ);

        float r1 = uni(rng);
        float r2 = uni(rng);
        float phi = 2.0f * 3.14159265f * r1;
        float cosTheta = r2;            
        float sinTheta = std::sqrt(1.0f - cosTheta * cosTheta);

        Vec3 dir(
            sinTheta * std::cos(phi),
            -cosTheta,                  
            sinTheta * std::sin(phi)
        );
        dir = normalize(dir);

        Ray ray;
        ray.origin = pos;
        ray.dir    = dir;

        Vec3 power = photonPower;
        bool cameFromSpecular = false;

        // Photon tracing
        for (int bounce = 0; bounce < 6; ++bounce)
        {
            HitInfo hit;
            if (!intersectScene(scene, ray, hit))
                break;

            if (hit.transparent)
            {
                // Glass
                Vec3 I = ray.dir;
                Vec3 N = hit.normal;

                float etai = 1.0f;
                float etat = IOR_GLASS;
                if (dot(I, N) > 0.0f)
                {
                    N = -N;
                    std::swap(etai, etat);
                }

                float eta = etai / etat;
                Vec3 refrDir;
                if (!refractVec(I, N, eta, refrDir))
                {
                    ray.origin = hit.pos + N * EPSILON;
                    ray.dir    = normalize(reflectVec(I, N));
                }
                else
                {
                    ray.origin = hit.pos - N * EPSILON;
                    ray.dir    = normalize(refrDir);
                }

                power *= hit.transparency;
                cameFromSpecular = true;
                continue;
            }
            else if (hit.mirror)
            {
                // Mirrors
                ray.origin = hit.pos + hit.normal * EPSILON;
                ray.dir    = normalize(reflectVec(ray.dir, hit.normal));
                cameFromSpecular = true;
                continue;
            }
            else
            {
                // Diffuse
                if (cameFromSpecular && hit.objectId == WALL_FLOOR)
                {
                    int ix, iz;
                    if (floorToCausticUV(hit.pos, ix, iz))
                    {
                        // Summing power
                        float lum = (power.x + power.y + power.z) / 3.0f;
                        g_caustics[ix][iz] += lum;
                    }
                }
                break;
            }
        }
    }

    // Map normalization
    float maxV = 0.0f;
    for (int x = 0; x < CAUSTIC_RES_X; ++x)
        for (int z = 0; z < CAUSTIC_RES_Z; ++z)
            maxV = std::max(maxV, g_caustics[x][z]);

    if (maxV > 0.0f)
    {
        for (int x = 0; x < CAUSTIC_RES_X; ++x)
            for (int z = 0; z < CAUSTIC_RES_Z; ++z)
                g_caustics[x][z] /= maxV;
    }

    g_causticsBuilt = true;
}
#pragma endregion 


#pragma region Shadows
// ------------------------------------------------------------- Shadows -------------------------------------------------------------
inline float shadowSingle(const SceneState& scene, const Vec3& surfPos, const Vec3& surfNormal, const Vec3& lightPos)
{
    Vec3 toLight = lightPos - surfPos;
    float maxDist = length(toLight);
    if (maxDist <= 0.0f) return 1.0f;

    Vec3 dir = toLight / maxDist;

    float shadow = 1.0f;
    Vec3 origin = surfPos + surfNormal * EPSILON;
    bool wasTransparent = false;

    for (int i = 0; i < MAX_SHADOW_STEPS; ++i)
    {
        Ray r;
        r.origin = origin;
        r.dir = dir;

        HitInfo sh;
        if (!intersectScene(scene, r, sh))
            break;

        if (sh.t > maxDist)
            break;

        if (sh.transparent)
        {
            // Glass
            shadow *= 0.7f;
            origin = sh.pos + dir * EPSILON;
            wasTransparent = true;
            continue;
        }
        else
        {
            if (wasTransparent)
                break;
            // Diffuse
            shadow = 0.0f;
            break;
        }
    }

    return shadow;
}

// Smoothed shadows
inline float shadowFactorRectCeiling(
    const SceneState& scene,
    const Vec3& surfPos,
    const Vec3& surfNormal,
    const Vec3& rectCenter,  
    float halfSizeX,         
    float halfSizeZ,         
    int samplesX,            
    int samplesZ             
)
{
    if (samplesX <= 0 || samplesZ <= 0)
        return shadowSingle(scene, surfPos, surfNormal, rectCenter);

    int totalSamples = samplesX * samplesZ;
    float sumShadow = 0.0f;

    // Rect grid
    for (int ix = 0; ix < samplesX; ++ix)
    {
        // [-1..1]
        float u = ((ix + 0.5f) / float(samplesX)) * 2.0f - 1.0f;

        for (int iz = 0; iz < samplesZ; ++iz)
        {
            // [-1..1]
            float v = ((iz + 0.5f) / float(samplesZ)) * 2.0f - 1.0f;
            
            Vec3 samplePos(
                rectCenter.x + u * halfSizeX,
                rectCenter.y,                
                rectCenter.z + v * halfSizeZ
            );

            
            sumShadow += shadowSingle(scene, surfPos, surfNormal, samplePos);
        }
    }

    return sumShadow / float(totalSamples);
}
#pragma endregion


#pragma region Local Shading
// ------------------------------------------------------------- Local Shading -------------------------------------------------------------
inline Vec3 shade(const SceneState& scene, const HitInfo& hit, const Ray& ray)
{
    Vec3 baseColor = hit.color;
    Vec3 color(0.0f);

    // Diffuse ambient
    if (!hit.transparent)
    {
        color += baseColor * 0.05f;
    }

    Vec3 viewDir = normalize(ray.origin - hit.pos);

    for (int i = 0; i < 2; ++i)
    {
        Vec3 lightPos;
        Vec3 lightColor;
        bool enabled = false;

        if (i == 0)
        {
            // First light
            lightPos   = Vec3(0.0f, BOX_SIZE - 0.2f, 0.0f);
            lightColor = Vec3(1.0f, 1.0f, 1.0f);
            enabled    = true;
        }
        else
        {
            // Second light
            lightPos   = scene.secondLightPos;
            lightColor = Vec3(0.7f, 0.7f, 0.7f);
            enabled    = scene.secondLightEnabled;
        }

        if (!enabled) continue;

        Vec3 toLight = lightPos - hit.pos;
        float dist   = length(toLight);
        if (dist <= 0.0f) continue;

        Vec3 lightDir = toLight / dist;

        float shadow = 1.0f;

        if (i == 0)
        {
            const int   samplesX   = 4;   
            const int   samplesZ   = 4;
            
            shadow = shadowFactorRectCeiling(
                scene,
                hit.pos,
                hit.normal,
                LIGHT0_CENTER,    
                LIGHT0_HALF_X,
                LIGHT0_HALF_Z,
                samplesX,
                samplesZ
            );
        }
        else
        {
            shadow = shadowSingle(scene, hit.pos, hit.normal, LIGHT0_CENTER);
        }

        if (shadow <= 0.0f) continue;


        float NdotL = std::max(dot(hit.normal, lightDir), 0.0f);

        // Diffuse
        Vec3 diffuse(0.0f);
        if (!hit.transparent)
        {
            diffuse = baseColor * lightColor * NdotL;
        }
        else
        {
            diffuse = baseColor *  0.15f;
        }

        // Specular
        Vec3 halfDir = normalize(lightDir + viewDir);
        float shininess     = hit.mirror ? 120.0f : (hit.transparent ? 120.0f : 40.0f);
        float specBase      = std::pow(std::max(dot(hit.normal, halfDir), 0.0f), shininess);
        float specStrength  = hit.mirror ? 0.9f : (hit.transparent ? 1.0f : 0.3f);
        
        Vec3 specular = lightColor * (specBase * specStrength);
        float attenuation = 1.0f / (1.0f + 0.1f * dist + 0.01f * dist * dist);
        color += (diffuse + specular) * (shadow * attenuation);
    }

    if (scene.causticsEnabled && g_causticsBuilt && hit.objectId == WALL_FLOOR)
    {
        int ix, iz;
        if (floorToCausticUV(hit.pos, ix, iz))
        {
            float c = g_caustics[ix][iz];      
            
            Vec3 causticColor = Vec3(c * 2.0f); 
            color += causticColor * 0.37f;       
        }
    }

    return color;
}
#pragma endregion 


inline Vec3 trace(const SceneState& scene, const Ray& ray, int depth = 0)
{
    if (depth > MAX_DEPTH)
        return BACKGROUND_COLOR;

    HitInfo hit;
    if (!intersectScene(scene, ray, hit))
        return BACKGROUND_COLOR;

    if (hit.objectId == WALL_CEILING)
    {
        // Light source
        if (std::fabs(hit.pos.x - LIGHT0_CENTER.x) <= LIGHT0_HALF_X &&
            std::fabs(hit.pos.z - LIGHT0_CENTER.z) <= LIGHT0_HALF_Z)
        {
            return LIGHT0_EMISSIVE_COLOR * LIGHT0_EMISSIVE_INTENSITY;
        }
    }

    Vec3 local = shade(scene, hit, ray);

    // Glass
    if (hit.transparent)
    {
        Vec3 I = ray.dir;
        Vec3 N = hit.normal;

        float etai = 1.0f;
        float etat = IOR_GLASS;

        // Inside -> Outside
        if (dot(I, N) > 0.0f)
        {
            N = -N;
            std::swap(etai, etat);
        }

        float cosi = clampf(-dot(I, N), 0.0f, 1.0f);

        float eta = etai / etat;
        Vec3 refrDir;
        bool hasRefract = refractVec(I, N, eta, refrDir);
        float Fr = fresnelSchlick(cosi, etai, etat);
        
        // Reflect ray
        Ray reflRay;
        reflRay.origin = hit.pos + N * EPSILON;
        reflRay.dir    = normalize(reflectVec(I, N));
        Vec3 reflCol   = trace(scene, reflRay, depth + 1);

        Vec3 result = local; 

        if (hasRefract)
        {
            // Refract ray
            Ray refrRay;
            refrRay.origin = hit.pos - N * EPSILON;
            refrRay.dir    = normalize(refrDir);
            Vec3 refrCol   = trace(scene, refrRay, depth + 1);

            result += reflCol * Fr
                    + refrCol * ((1.0f - Fr) * hit.transparency);
        }
        else
        {
            // Total internal reflection
            result += reflCol;
        }

        return result;
    }

    // Mirror
    if (hit.mirror)
    {
        Ray reflRay;
        reflRay.origin = hit.pos + hit.normal * EPSILON;
        reflRay.dir    = normalize(reflectVec(ray.dir, hit.normal));
        Vec3 reflCol   = trace(scene, reflRay, depth + 1);

        return local + reflCol * 0.8f;
    }

    // Diffuse
    return local;
}


inline Ray makeCameraRay(float u, float v, float aspect)
{
    float fovDeg = 88.0f;
    float fovRad = fovDeg * 3.1415926535f / 180.0f;

    float ndcX = u * 2.0f - 1.0f;
    float ndcY = v * 2.0f - 1.0f;

    float scale = std::tan(fovRad * 0.5f);

    Vec3 dir(
        ndcX * aspect * scale,
        ndcY * scale,
        -1.0f
    );
    dir = normalize(dir);

    Ray r;
    r.origin = Vec3(0.0f, 0.0f, BOX_SIZE - 0.01f); 
    r.dir    = dir;
    return r;
}