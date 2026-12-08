// The lightmap bake of one texel on the graphics card: the same light BakeLightmap works out on the
// processor (LightBake.cpp), but the bounce followed surface to surface (a path a ray, `bounces`
// times) where the processor reads the probes. Written once for the Vulkan shader (bake.comp) and
// the OptiX programs (bake_optix.cu): in what GLSL and CUDA both read, the backend giving
//   types vec3, vec4, ivec4, uint, and dot, cross, normalize, length, mix, clamp, abs, min, max,
//   floor, sqrt, pow, sin, cos, asin, atan2, asuint, asint; FN before a function; OUT(T) for an out
//   parameter;
//   BOX(i), NODE(i), PATCH(i), LAMP(i), SKYFACE(i), PLACE(i), FACE(i), LIGHTER(i), SKYDATA(i), PARAMS;
//   rtClosest(o, d, tMax, t, box): the nearest box a ray meets, box -1 where it meets one from
//   inside (the ray starts in something solid), and
//   rtBlocked(o, d, tMax, passLamps): whether anything stands in the way (a ray that starts in
//   something solid is stopped by it).
// A box met from inside stops the ray, where the processor's tracer lets it out: a path picked up
// past a seam (a point on the floor a hair under a wall standing on it, by rounding) went on
// through the floor to the sky outside a closed room.
#ifndef LOCO_BAKE_COMMON_H
#define LOCO_BAKE_COMMON_H

#define BAKE_PI 3.14159265f
#define BAKE_INV_PI 0.31830988618f

FN bool rtClosest(vec3 o, vec3 d, float tMax, OUT(float) t, OUT(int) box);
FN bool rtBlocked(vec3 o, vec3 d, float tMax, bool passLamps);

FN vec3 xyz(vec4 v) { return vec3(v.x, v.y, v.z); }
FN vec3 qrot(vec4 q, vec3 v) {
    vec3 u = vec3(q.x, q.y, q.z);
    vec3 t = 2.0f * cross(u, v);
    return v + q.w * t + cross(u, t);
}
FN vec3 qinv(vec4 q, vec3 v) { return qrot(vec4(-q.x, -q.y, -q.z, q.w), v); }
FN float maxOf(vec3 c) { return max(c.x, max(c.y, c.z)); }

FN uint hashU32(uint x) {
    x ^= x >> 16;
    x *= 0x7feb352du;
    x ^= x >> 15;
    x *= 0x846ca68bu;
    x ^= x >> 16;
    return x;
}
FN float hash01(uint x) { return float(hashU32(x) & 0xffffffu) / 16777216.0f; }

FN int boxFlags(int b) { return int(BOX(b).ext.w + 0.5f); }

// Whether a ray crossing a see-through mass goes through it (PassesThrough, LightBake.cpp).
FN bool passesThrough(vec3 o, vec3 d, int box, float share) {
    uint h = 2166136261u ^ uint(box) * 0x9E3779B9u;
    h = (h ^ asuint(o.x)) * 16777619u;
    h ^= h >> 15;
    h = (h ^ asuint(o.y)) * 16777619u;
    h ^= h >> 15;
    h = (h ^ asuint(o.z)) * 16777619u;
    h ^= h >> 15;
    h = (h ^ asuint(d.x)) * 16777619u;
    h ^= h >> 15;
    h = (h ^ asuint(d.y)) * 16777619u;
    h ^= h >> 15;
    h = (h ^ asuint(d.z)) * 16777619u;
    h ^= h >> 15;
    h *= 0x2C1B3C6Du;
    h ^= h >> 12;
    return float(h & 0xffffffu) / 16777216.0f < share;
}

// The way box b faces at a point p of it.
FN vec3 boxNormal(int b, vec3 p) {
    vec4 rot = BOX(b).rot;
    vec3 h   = xyz(BOX(b).ext);
    vec3 l   = qinv(rot, p - xyz(BOX(b).center));
    if ((boxFlags(b) & BAKE_BALL) != 0) return normalize(qrot(rot, l / (h * h)));
    vec3 r  = abs(l) / h;
    int  a  = r.x > r.y ? (r.x > r.z ? 0 : 2) : (r.y > r.z ? 1 : 2);
    vec3 ln = vec3(0.0f);
    ln[a]   = l[a] > 0.0f ? 1.0f : -1.0f;
    return qrot(rot, ln);
}

// Whether p is inside anything that stops light, or within `grow` of it (Tracer::Inside).
FN bool insideAny(vec3 p, float grow) {
    if (PARAMS.more.y <= 0) return false;
    int stack[64];
    int top      = 0;
    stack[top++] = 0;
    while (top > 0) {
        top -= 1;
        int  at = stack[top];
        vec4 lo = NODE(at).lo, hi = NODE(at).hi;
        if (p.x < lo.x - grow || p.y < lo.y - grow || p.z < lo.z - grow || p.x > hi.x + grow || p.y > hi.y + grow || p.z > hi.z + grow) continue;
        ivec4 kids = NODE(at).kids;
        if (kids.w > 0) {
            for (int i = kids.z; i < kids.z + kids.w; ++i) {
                if ((boxFlags(i) & BAKE_LAMP) != 0 || BOX(i).center.w > 0.0f) continue;
                vec3 h = xyz(BOX(i).ext);
                vec3 l = qinv(BOX(i).rot, p - xyz(BOX(i).center));
                if ((boxFlags(i) & BAKE_BALL) != 0) {
                    vec3 s = l / h;
                    if (dot(s, s) < 1.0f) return true;
                } else if (abs(l.x) < h.x + grow && abs(l.y) < h.y + grow && abs(l.z) < h.z + grow) {
                    return true;
                }
            }
        } else if (top < 62) {
            stack[top++] = kids.x;
            stack[top++] = kids.y;
        }
    }
    return false;
}

// What a glowing rectangle (middle c, half sides a and b) gives a point x facing n, per unit of its
// radiance (RectIrradiance).
FN float rectIrradiance(vec3 x, vec3 n, vec3 c, vec3 a, vec3 b) {
    vec3 poly[8];
    int  count = 0;
    for (int k = 0; k < 4; ++k) {
        float sa = (k == 1 || k == 2) ? 1.0f : -1.0f, sb = k >= 2 ? 1.0f : -1.0f;
        float ta = (k == 0 || k == 1) ? 1.0f : -1.0f, tb = (k == 1 || k == 2) ? 1.0f : -1.0f;
        vec3  p = c + a * sa + b * sb - x;
        vec3  q = c + a * ta + b * tb - x;
        float dp = dot(n, p), dq = dot(n, q);
        if (dp >= 0.0f) poly[count++] = p;
        if ((dp >= 0.0f) != (dq >= 0.0f)) poly[count++] = p + (q - p) * (dp / (dp - dq));
    }
    if (count < 3) return 0.0f;
    float sum = 0.0f;
    for (int k = 0; k < count; ++k) {
        vec3  p = poly[k], q = poly[(k + 1) % count];
        float lp = length(p), lq = length(q);
        if (lp < 1e-7f || lq < 1e-7f) continue;
        vec3  g = cross(p / lp, q / lq);
        float s = length(g);
        if (s < 1e-9f) continue;
        sum += atan2(s, dot(p / lp, q / lq)) * dot(n, g) / s;
    }
    return 0.5f * abs(sum);
}

FN vec3 skyTexel(int base, int width, int x, int y) {
    int xm = x - width * int(floor(float(x) / float(width)));
    int i  = base + (y * width + xm) * 3;
    return vec3(SKYDATA(i), SKYDATA(i + 1), SKYDATA(i + 2));
}
// The sky's light coming along -dir (BakeSky::Radiance).
FN vec3 skyRadiance(int place, vec3 dir) {
    ivec4 sky   = PLACE(place).sky;
    float scale = PLACE(place).zenith.w;
    vec3  below = xyz(PLACE(place).below);
    if (sky.x == 2) {
        int   W = sky.z, H = sky.w;
        float fx = (atan2(dir.z, dir.x) / 6.2831853f + 0.5f) * float(W) - 0.5f;
        float fy = (asin(clamp(dir.y, -1.0f, 1.0f)) / BAKE_PI + 0.5f) * float(H) - 0.5f;
        int   x0 = int(floor(fx)), y0 = clamp(int(floor(fy)), 0, H - 2);
        float ax = fx - float(x0), ay = clamp(fy - float(y0), 0.0f, 1.0f);
        vec3  c0 = mix(skyTexel(sky.y, W, x0, y0), skyTexel(sky.y, W, x0 + 1, y0), ax);
        vec3  c1 = mix(skyTexel(sky.y, W, x0, y0 + 1), skyTexel(sky.y, W, x0 + 1, y0 + 1), ax);
        return mix(c0, c1, ay) * scale;
    }
    if (sky.x == 1) {
        int   W = sky.z, H = sky.w;
        float fx = (atan2(dir.z, dir.x) / 6.2831853f + 1.0f) * float(W) - 0.5f;
        float fy = sqrt(clamp(dir.y, 0.0f, 1.0f)) * float(H - 1);
        int   x0 = int(floor(fx)), y0 = min(int(fy), H - 2);
        float ax = fx - float(x0), ay = clamp(fy - float(y0), 0.0f, 1.0f);
        vec3  c0 = mix(skyTexel(sky.y, W, x0, y0), skyTexel(sky.y, W, x0 + 1, y0), ax);
        vec3  c1 = mix(skyTexel(sky.y, W, x0, y0 + 1), skyTexel(sky.y, W, x0 + 1, y0 + 1), ax);
        vec3  c  = mix(c0, c1, ay);
        if (dir.y < 0.0f) c = mix(c, below, clamp(-dir.y * 8.0f, 0.0f, 1.0f));
        return c * scale;
    }
    vec3 horizon = xyz(PLACE(place).horizon), zenith = xyz(PLACE(place).zenith);
    vec3 c       = dir.y >= 0.0f ? mix(horizon, zenith, pow(clamp(dir.y, 0.0f, 1.0f), 0.45f)) : mix(horizon, below, clamp(-dir.y * 8.0f, 0.0f, 1.0f));
    return c * scale;
}

// Whether a ray from p along d leaves by one of the place's holes to the sky, p on its outer side.
FN bool leavesBy(int place, vec3 p, vec3 d) {
    ivec4 r = PLACE(place).lamps;
    for (int k = r.z; k < r.z + r.w; ++k) {
        vec3  c = xyz(SKYFACE(k).c), n = xyz(SKYFACE(k).n), eu = xyz(SKYFACE(k).eu), ew = xyz(SKYFACE(k).ew);
        float side = dot(n, p - c), dn = dot(d, n);
        if (side <= 0.0f || dn >= -1e-6f) continue;
        vec3 q = p + d * (-side / dn) - c;
        if (abs(dot(q, eu)) <= dot(eu, eu) && abs(dot(q, ew)) <= dot(ew, ew)) return true;
    }
    return false;
}

// The light the sun and the lamps put on a surface, shadows and all (Direct::On). A point inside
// something gets none: its shadow rays meet that box from inside (rtBlocked), where the processor
// looks for the box round it first (Tracer::Inside, a walk of the tree at every surface a path met).
FN vec3 directOn(int place, vec3 p, vec3 n) {
    vec3 e    = vec3(0.0f);
    vec3 from = p + n * 0.02f;
    vec4  toSun = PLACE(place).toSun;
    float nl    = dot(n, xyz(toSun));
    if (toSun.w > 0.0f && nl > 0.0f && !rtBlocked(from, xyz(toSun), 400.0f, false)) e += xyz(PLACE(place).sunColor) * (toSun.w * nl);
    ivec4 r = PLACE(place).lamps;
    for (int k = r.x; k < r.x + r.y; ++k) {
        vec4  pos = LAMP(k).pos;
        vec3  to  = xyz(pos) - p;
        float d2  = dot(to, to);
        if (d2 >= pos.w * pos.w) continue;
        float d = sqrt(max(d2, 1e-8f));
        vec3  w = to / d;
        float c = dot(n, w);
        if (c <= 0.0f) continue;
        float cone = 1.0f;
        vec4  dir  = LAMP(k).dir;
        if (dir.w > 0.0f) {
            float cosOuter = cos(dir.w * (BAKE_PI / 180.0f)), cosInner = cosOuter + (1.0f - cosOuter) * 0.45f;
            float t        = clamp((dot(xyz(dir), -w) - cosOuter) / max(cosInner - cosOuter, 1e-4f), 0.0f, 1.0f);
            cone           = t * t * (3.0f - 2.0f * t);
            if (cone <= 0.0f) continue;
        }
        float f = d2 / (pos.w * pos.w), window = clamp(1.0f - f * f, 0.0f, 1.0f);
        if (rtBlocked(from, w, max(d - 0.06f, 0.0f), true)) continue;
        e += xyz(LAMP(k).color) * (LAMP(k).color.w * c * cone * window * window / max(d2, 0.04f));
    }
    return e;
}

FN vec3 cosineAbout(vec3 n, float u1, float u2) {
    vec3  a = abs(n.y) < 0.9f ? vec3(0.0f, 1.0f, 0.0f) : vec3(1.0f, 0.0f, 0.0f);
    vec3  t = normalize(cross(a, n)), b = cross(n, t);
    float r = sqrt(u1), phi = 6.2831853f * u2;
    return normalize(t * (r * cos(phi)) + b * (r * sin(phi)) + n * sqrt(max(0.0f, 1.0f - u1)));
}

// What glows, met two ways at each surface a path meets: a point picked on one of the place's
// glowing patches (by its power: radiance.w, the power of the patches up to it as a share of all),
// and the path itself running into a glowing box. Each is weighed by how likely it was to find
// that light against how likely the other was (the power heuristic): the patch beside a point,
// which the path finds often, comes mostly from the path; a small bright panel across the room,
// mostly from the pick. A patch picked by its power alone, near a point that sees it large, came
// out 35 times its light on a texel or two.
FN float glowPick(int place, float lum, float d2, float cosAt) {  // the odds of a pick, per steradian
    float power = PLACE(place).sunColor.w;
    return power > 0.0f && cosAt > 0.0f ? lum / power * d2 / cosAt : 0.0f;
}
FN bool glowNear(int place, int b) {  // whether a glowing box is among the place's patches (EmitterPatches)
    vec4 q  = BOX(b).rot;
    vec3 h  = xyz(BOX(b).ext);
    vec3 ex = abs(qrot(q, vec3(h.x, 0.0f, 0.0f))) + abs(qrot(q, vec3(0.0f, h.y, 0.0f))) + abs(qrot(q, vec3(0.0f, 0.0f, h.z)));
    vec3 c  = xyz(BOX(b).center);
    vec3 r  = max(max(xyz(PLACE(place).lo) - (c + ex), (c - ex) - xyz(PLACE(place).hi)), vec3(0.0f));
    return length(r) <= 25.0f;
}
FN float lumOf(vec3 c) { return dot(c, vec3(0.2126f, 0.7152f, 0.0722f)); }
FN vec3 emitAt(int place, vec3 x, vec3 n, uint seed) {
    ivec4 e = PLACE(place).skyPatches;  // z, w: what glows
    if (e.w <= 0 || PLACE(place).sunColor.w <= 0.0f) return vec3(0.0f);
    float u  = hash01(seed);
    int   lo = e.z, hi = e.z + e.w - 1;
    while (lo < hi) {
        int mid = (lo + hi) / 2;
        if (PATCH(mid).radiance.w < u) lo = mid + 1;
        else hi = mid;
    }
    vec3  y     = xyz(PATCH(lo).pos) + xyz(PATCH(lo).eu) * (2.0f * hash01(seed + 0x3C6EF372u) - 1.0f) + xyz(PATCH(lo).ew) * (2.0f * hash01(seed + 0xA54FF53Au) - 1.0f);
    vec3  seat  = x + n * 0.01f;
    vec3  to    = y - seat;
    float d2    = max(dot(to, to), 1e-6f);
    float d     = sqrt(d2);
    vec3  dir   = to / d;
    float cosX  = dot(n, dir), cosY = -dot(xyz(PATCH(lo).n), dir);
    vec3  L     = xyz(PATCH(lo).radiance);
    float pick  = glowPick(place, lumOf(L), d2, cosY);
    if (cosX <= 0.0f || pick <= 0.0f || rtBlocked(seat, dir, d - 4e-3f, true)) return vec3(0.0f);
    float path = cosX * BAKE_INV_PI;
    return L * (cosX / pick * (pick * pick / (pick * pick + path * path)));
}

// The light reaching a surface at x facing n from all round, but for the sun's and the lamps' own
// rays on it: one path (as LightReference::Indirect follows each), each surface it meets lit by
// the sun, the lamps and what glows (emitAt, and the path running into it). Past its third surface
// a path goes on with the odds of what it still carries, counted the more for it, up to `bounces`
// surfaces: in a closed white room the fourth bounce still brings half the third's light.
FN vec3 indirectAt(int place, vec3 x, vec3 n, uint seed, int bounces) {
    vec3 o = x + n * 0.01f, on = n, weight = vec3(1.0f), got = vec3(0.0f);
    vec3 glow = emitAt(place, x, n, hashU32(seed ^ 0x5BD1E995u));
    vec3 d    = cosineAbout(n, hash01(seed), hash01(seed + 0x68E31DA4u));
    for (int b = 0; b < bounces; ++b) {
        float t;
        int   box;
        if (!rtClosest(o, d, 2000.0f, t, box)) {
            got += weight * skyRadiance(place, d);
            break;
        }
        if (box < 0) break;
        vec3 z  = o + d * t;
        vec3 hn = boxNormal(box, z);
        if (dot(hn, d) > 0.0f) hn = -hn;
        if ((boxFlags(box) & BAKE_LAMP) != 0) {
            vec3  L    = xyz(BOX(box).emissive);
            float path = dot(on, d) * BAKE_INV_PI;
            float pick = glowNear(place, box) ? glowPick(place, lumOf(L), t * t, -dot(hn, d)) : 0.0f;
            got += weight * L * (path * path / max(path * path + pick * pick, 1e-20f));
        }
        vec3 albedo = xyz(BOX(box).albedo);
        uint s      = hashU32(seed + uint(b + 1) * 0x9E3779B9u);
        got += weight * albedo * BAKE_INV_PI * (directOn(place, z, hn) + emitAt(place, z, hn, hashU32(s ^ 0x5BD1E995u)));
        weight = weight * albedo;
        if (b >= 2) {
            float keep = min(maxOf(weight), 0.95f);
            if (keep <= 0.0f || hash01(s ^ 0x2C1B3C6Du) >= keep) break;
            weight = weight / keep;
        }
        o  = z + hn * 0.01f;
        on = hn;
        d  = cosineAbout(hn, hash01(s), hash01(s + 0x68E31DA4u));
    }
    return got * BAKE_PI + glow;
}

// A face's frame.
struct BakeFrame {
    vec3 c, ext, n, t1, t2, ln;
    vec4 rot;
    int  axis, u, w;
};
FN BakeFrame frameOf(int face) {
    BakeFrame f;
    f.c    = xyz(FACE(face).center);
    f.rot  = FACE(face).rot;
    f.ext = xyz(FACE(face).ext);
    f.axis = FACE(face).shape.x;
    f.u    = (f.axis + 1) % 3;
    f.w    = (f.axis + 2) % 3;
    f.ln   = vec3(0.0f);
    f.ln[f.axis] = (FACE(face).shape.y & 1) != 0 ? 1.0f : -1.0f;
    vec3 lu = vec3(0.0f), lw = vec3(0.0f);
    lu[f.u] = 1.0f;
    lw[f.w] = 1.0f;
    f.n     = qrot(f.rot, f.ln);
    f.t1    = qrot(f.rot, lu);
    f.t2    = qrot(f.rot, lw);
    return f;
}

// What a patch that glows gives a point, nothing standing between (shareOf, LightBake.cpp).
FN vec3 shareOf(int q, vec3 seat, vec3 n, OUT(vec3) dir, OUT(float) d) {
    vec3  to = xyz(PATCH(q).pos) - seat;
    float d2 = max(dot(to, to), 1e-4f);
    d        = sqrt(d2);
    dir      = to / d;
    vec3  pn = xyz(PATCH(q).n);
    float here = dot(n, dir), there = dot(pn, -dir);
    if (there <= 0.0f || here <= 0.0f) return vec3(0.0f);
    vec3  eu = xyz(PATCH(q).eu), ew = xyz(PATCH(q).ew);
    float side2 = 4.0f * max(dot(eu, eu), dot(ew, ew));
    float share = side2 > 0.0f && d2 < 36.0f * side2 ? rectIrradiance(seat, n, xyz(PATCH(q).pos), eu, ew) : min(PATCH(q).pos.w * there / d2, 1.5f) * here;
    vec3  add   = xyz(PATCH(q).radiance) * share;
    return maxOf(add) < 1e-4f ? vec3(0.0f) : add;
}

// One texel: index `at` of face `face`, `W` x `H` texels.
FN void bakeTexel(int face, int at, OUT(vec4) glowOut, OUT(vec4) bounceOut, OUT(vec4) pointOut) {
    glowOut   = vec4(0.0f, 0.0f, 0.0f, 0.0f);
    bounceOut = vec4(0.0f, 0.0f, 0.0f, 1e30f);
    pointOut  = vec4(0.0f, 0.0f, 0.0f, 0.0f);
    BakeFrame f = frameOf(face);
    int   W = FACE(face).shape.z, H = FACE(face).shape.w, i = at % W, j = at / W;
    int   place = FACE(face).work.x;
    vec3  l     = f.ln * f.ext[f.axis];
    l[f.u]      = -f.ext[f.u] + 2.0f * f.ext[f.u] * (float(i) + 0.5f) / float(W);
    l[f.w]      = -f.ext[f.w] + 2.0f * f.ext[f.w] * (float(j) + 0.5f) / float(H);
    float du = 0.6f * f.ext[f.u] / float(W), dw = 0.6f * f.ext[f.w] / float(H);
    // Where it is looked from: its middle, or a third of a texel to one side (lookFrom).
    vec3 p = vec3(0.0f), from = vec3(0.0f);
    bool found = false;
    for (int k = 0; k < 9 && !found; ++k) {
        float a = k == 1 || k == 5 || k == 7 ? 1.0f : (k == 2 || k == 6 || k == 8 ? -1.0f : 0.0f);
        float b = k == 3 || k == 5 || k == 6 ? 1.0f : (k == 4 || k == 7 || k == 8 ? -1.0f : 0.0f);
        vec3  lk = l;
        lk[f.u] += a * du;
        lk[f.w] += b * dw;
        p    = f.c + qrot(f.rot, lk);
        from = p + f.n * 0.02f;
        found = !insideAny(from, 0.003f);
    }
    if (!found) return;
    pointOut = vec4(from.x, from.y, from.z, 1.0f);
    // What glows (and the lit patches), each where nothing stands between.
    vec3 seat = insideAny(p + f.n * 0.002f, 0.0f) ? from : p + f.n * 0.002f;
    vec3 glow = vec3(0.0f);
    ivec4 work = FACE(face).work;
    for (int k = work.y; k < work.y + work.z; ++k) {
        vec3  dir;
        float d;
        vec3  add = shareOf(LIGHTER(k), seat, f.n, dir, d);
        if (maxOf(add) <= 0.0f) continue;
        if (!rtBlocked(seat, dir, d - 4e-3f, true)) glow += add;
    }
    glowOut = vec4(glow.x, glow.y, glow.z, 1.0f);
    // The sky through the holes, patch by patch.
    vec3  skyIn = vec3(0.0f);
    ivec4 sp    = PLACE(place).skyPatches;
    for (int k = sp.x; k < sp.x + sp.y; ++k) {
        vec3 c = xyz(SKYFACE(k).c), sn = xyz(SKYFACE(k).n), eu = xyz(SKYFACE(k).eu), ew = xyz(SKYFACE(k).ew);
        if (dot(sn, from - c) <= 0.0f) continue;
        vec3  to = c - from;
        float d  = length(to);
        if (d < 1e-4f || dot(f.n, to) <= 0.0f) continue;
        float share = rectIrradiance(from, f.n, c, eu, ew);
        if (share < 1e-6f) continue;
        float open = 0.0f;
        for (int q = 0; q < 4; ++q) {
            vec3 s = c + eu * ((q & 1) != 0 ? 0.5f : -0.5f) + ew * ((q & 2) != 0 ? 0.5f : -0.5f) - from;
            if (dot(f.n, s) <= 0.0f) continue;
            if (!rtBlocked(from, normalize(s), 400.0f, false)) open += 0.25f;
        }
        skyIn += skyRadiance(place, to / d) * (share * open);
    }
    // What the surfaces round it send: each ray to the first surface, and that surface's light
    // followed on (indirectAt) where the processor reads the probes.
    int   rays    = PARAMS.counts.w, bounces = PARAMS.more.x;
    uint  key     = uint(FACE(face).seed.x) * 7919u + uint(at);
    float turn    = hash01(key) * 6.2831853f, ct = cos(turn), st = sin(turn);
    vec3  sum     = vec3(0.0f);
    float nearest = 1e30f;
    for (int k = 0; k < rays; ++k) {
        float r = sqrt((float(k) + 0.5f) / float(rays)), a = 2.39996323f * float(k);
        float hx = r * cos(a), hy = r * sin(a), hz = sqrt(max(0.0f, 1.0f - r * r));
        vec3  dir = f.t1 * (hx * ct - hy * st) + f.t2 * (hx * st + hy * ct) + f.n * hz;
        float t;
        int   box;
        if (!rtClosest(from, dir, 400.0f, t, box)) {
            if (!leavesBy(place, from, dir)) sum += skyRadiance(place, dir);
            continue;
        }
        if (box < 0) continue;
        nearest  = min(nearest, t);
        vec3 hp  = from + dir * t;
        vec3 hn  = boxNormal(box, hp);
        vec3 in1 = (boxFlags(box) & BAKE_PLAIN) != 0 ? vec3(0.0f) : directOn(place, hp, hn);
        if (bounces > 0) {
            vec3 on = dot(hn, dir) > 0.0f ? -hn : hn;
            in1 += indirectAt(place, hp, on, hashU32(key * 0x2545F491u + uint(k) * 0x9E3779B9u), bounces);
        }
        sum += xyz(BOX(box).albedo) * BAKE_INV_PI * in1;
    }
    vec3 bounce = sum * (BAKE_PI / float(rays)) + skyIn;
    bounceOut   = vec4(bounce.x, bounce.y, bounce.z, nearest);
}

#endif
