#include "world/Weapons.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

namespace loco {

namespace {

using V2 = glm::vec2;

// A rectangle in the side view (z, y), turned about +X by tiltDeg (+ leans its top towards the
// muzzle), as WeaponPart does.
std::vector<V2> Rect(float zc, float yc, float hz, float hy, float tiltDeg = 0.0f) {
    const float     a = glm::radians(tiltDeg), s = std::sin(a), c = std::cos(a);
    std::vector<V2> out;
    for (V2 l : {V2(-hz, -hy), V2(hz, -hy), V2(hz, hy), V2(-hz, hy)}) out.push_back({zc + l.y * s + l.x * c, yc + l.y * c - l.x * s});
    return out;
}

// A point given in a tilted frame (the grip's, a magazine's), in the side view.
V2 InTilted(V2 centre, float tiltDeg, float lz, float ly) {
    const float a = glm::radians(tiltDeg), s = std::sin(a), c = std::cos(a);
    return {centre.x + ly * s + lz * c, centre.y + ly * c - lz * s};
}

struct Builder {
    WeaponLook& look;

    WeaponShape& Block(std::vector<V2> outline, float x, float hw, WeaponMat mat, WeaponPiece piece = WeaponPiece::Body, float chamfer = 0.0015f) {
        WeaponShape s;
        s.kind      = WeaponShape::Block;
        s.outline   = std::move(outline);
        s.x         = x;
        s.halfWidth = hw;
        s.mat       = mat;
        s.piece     = piece;
        s.chamfer   = std::min(chamfer, hw * 0.6f);
        look.shapes.push_back(std::move(s));
        return look.shapes.back();
    }
    // An axis-aligned box from its z and y ranges.
    WeaponShape& Box(float z0, float z1, float y0, float y1, float x, float hw, WeaponMat mat, WeaponPiece piece = WeaponPiece::Body, float chamfer = 0.0012f) {
        return Block(Rect(0.5f * (z0 + z1), 0.5f * (y0 + y1), 0.5f * (z1 - z0), 0.5f * (y1 - y0)), x, hw, mat, piece, chamfer);
    }
    WeaponShape& Part(const WeaponPart& p, WeaponMat mat, WeaponPiece piece = WeaponPiece::Body, float chamfer = 0.002f) {
        return Block(Rect(p.centre.z, p.centre.y, p.half.z, p.half.y, p.tiltDeg), p.centre.x, p.half.x, mat, piece, chamfer);
    }
    WeaponShape& Tube(float x, float y, float z0, float z1, float r0, float r1, WeaponMat mat, WeaponPiece piece = WeaponPiece::Body, int segments = 20, float chamfer = 0.0f) {
        WeaponShape s;
        s.kind     = WeaponShape::Tube;
        s.axis     = {x, y};
        s.z0       = z0;
        s.z1       = z1;
        s.r0       = r0;
        s.r1       = r1;
        s.segments = segments;
        s.chamfer  = chamfer;
        s.mat      = mat;
        s.piece    = piece;
        look.shapes.push_back(std::move(s));
        return look.shapes.back();
    }
    // The same feature on both sides (x and -x).
    void Both(float z0, float z1, float y0, float y1, float x, float hw, WeaponMat mat, WeaponPiece piece = WeaponPiece::Body) {
        Box(z0, z1, y0, y1, x, hw, mat, piece, 0.0003f);
        Box(z0, z1, y0, y1, -x, hw, mat, piece, 0.0003f);
    }

    // --- Cuts (see WeaponShape::cut) ---------------------------------------------------------
    // A pocket `depth` deep into a side face at x = surface (its sign says which side), from
    // half a millimetre outside it.
    WeaponShape& SideCut(float z0, float z1, float y0, float y1, float surface, float depth, WeaponMat mat, WeaponPiece piece = WeaponPiece::Body, float chamfer = 0.0004f) {
        const float out = surface + (surface < 0.0f ? -0.0005f : 0.0005f), in = surface + (surface < 0.0f ? depth : -depth);
        WeaponShape& s  = Box(z0, z1, y0, y1, 0.5f * (out + in), 0.5f * std::abs(out - in), mat, piece, chamfer);
        s.cut           = true;
        return s;
    }
    // Grooves across both flanks (serrations): `count` of them from z0 to z1.
    void Grooves(float z0, float z1, int count, float width, float y0, float y1, float surface, float depth, WeaponMat mat, WeaponPiece piece) {
        for (int i = 0; i < count; ++i) {
            const float z = count > 1 ? z0 + (z1 - z0) * static_cast<float>(i) / static_cast<float>(count - 1) : 0.5f * (z0 + z1);
            for (float side : {surface, -surface}) SideCut(z - 0.5f * width, z + 0.5f * width, y0, y1, side, depth, mat, piece, 0.0002f);
        }
    }
    // Slots across the top (rail slots, ports): from y0 up through the top, the whole width.
    void TopSlots(float z0, float z1, int count, float width, float y0, float y1, float hw, WeaponMat mat, WeaponPiece piece = WeaponPiece::Body) {
        for (int i = 0; i < count; ++i) {
            const float z = count > 1 ? z0 + (z1 - z0) * static_cast<float>(i) / static_cast<float>(count - 1) : 0.5f * (z0 + z1);
            Box(z - 0.5f * width, z + 0.5f * width, y0, y1 + 0.0005f, 0.0f, hw + 0.0005f, mat, piece, 0.0003f).cut = true;
        }
    }
    // A round hole along z (a bore, a lens seat).
    void CutTube(float x, float y, float z0, float z1, float r, WeaponMat mat, WeaponPiece piece = WeaponPiece::Body) { Tube(x, y, z0, z1, r, r, mat, piece, 24, 0.0003f).cut = true; }
};

// --------------------------------------------------------------------------------------------
// One hand: the grip, the trigger and the guard are the same on every pistol.
const WeaponPart kPistolGrip{{0.0f, -0.0427f, -0.0514f}, {0.015f, 0.0519f, 0.017f}, 15.0f};
const glm::vec3  kPistolGripPoint{0.0f, -0.030f, -0.045f};   // where the closed hand is
const glm::vec3  kPistolTrigger{0.0f, -0.004f, -0.0045f};    // the face the finger presses
const V2         kPistolGripCentre{kPistolGrip.centre.z, kPistolGrip.centre.y};

void PistolLower(Builder& b, float frontZ, WeaponMat frame, WeaponMat gripMat, bool panels) {
    // The frame under the slide: dust cover in front, the grip's top behind, a tail over the hand.
    b.Block({{frontZ, 0.029f}, {frontZ, 0.010f}, {frontZ - 0.005f, 0.004f}, {0.016f, 0.003f}, {0.014f, 0.001f}, {-0.022f, 0.001f}, {-0.054f, 0.012f},
             {-0.074f, 0.016f}, {-0.080f, 0.022f}, {-0.079f, 0.029f}},
            0.0f, 0.0115f, frame, WeaponPiece::Body, 0.0016f);
    b.Box(0.022f, frontZ - 0.006f, -0.0025f, 0.004f, 0.0f, 0.0095f, frame);  // accessory rail under the dust cover, slotted
    for (int i = 0; i < 4; ++i) {
        const float z = 0.026f + (frontZ - 0.036f) * static_cast<float>(i) / 3.0f;
        b.Box(z - 0.00125f, z + 0.00125f, -0.0031f, -0.0010f, 0.0f, 0.0100f, frame, WeaponPiece::Body, 0.0003f).cut = true;
    }
    b.Part(kPistolGrip, gripMat, WeaponPiece::Body, 0.0028f);
    if (panels) {
        // Grip panels on both sides, standing a little off the frame.
        for (float x : {0.0153f, -0.0153f}) b.Block(Rect(InTilted(kPistolGripCentre, 15.0f, 0.0f, -0.002f).x, InTilted(kPistolGripCentre, 15.0f, 0.0f, -0.002f).y, 0.0125f, 0.040f, 15.0f), x, 0.0009f, WeaponMat::Wood, WeaponPiece::Body, 0.0006f);
    } else {
        // Stippled panels.
        for (float x : {0.0151f, -0.0151f}) b.Block(Rect(InTilted(kPistolGripCentre, 15.0f, 0.0f, -0.004f).x, InTilted(kPistolGripCentre, 15.0f, 0.0f, -0.004f).y, 0.012f, 0.034f, 15.0f), x, 0.0006f, WeaponMat::Rubber, WeaponPiece::Body, 0.0004f);
    }
    // Trigger guard, round from the frame to the front of the grip.
    b.Block({{0.0160f, 0.002f}, {0.0160f, -0.0080f}, {0.0130f, -0.0115f}, {-0.0265f, -0.0115f}, {-0.0255f, -0.0085f}, {0.0100f, -0.0085f}, {0.0125f, -0.0065f}, {0.0125f, 0.002f}},
            0.0f, 0.0045f, frame, WeaponPiece::Body, 0.0012f);
    // The trigger blade, its face at the trigger point.
    b.Block({{-0.0075f, 0.0015f}, {-0.0045f, 0.0015f}, {-0.0040f, -0.0040f}, {-0.0046f, -0.0092f}, {-0.0066f, -0.0094f}, {-0.0062f, -0.0040f}}, 0.0f, 0.0022f, WeaponMat::Steel,
            WeaponPiece::Trigger, 0.0006f);
    // Slide stop and magazine release on the left.
    b.Box(-0.026f, 0.004f, 0.019f, 0.0245f, 0.0127f, 0.0011f, WeaponMat::Steel);
    b.Box(-0.0245f, -0.0175f, -0.0045f, 0.0015f, 0.0116f, 0.0013f, WeaponMat::Steel);
}

void PistolSlide(Builder& b, float zB, float zF, float yTop, float barrelY, float barrelR, WeaponMat mat) {
    b.Block({{zF, yTop - 0.0065f}, {zF, 0.029f}, {zF - 0.004f, 0.026f}, {zB + 0.002f, 0.026f}, {zB, 0.029f}, {zB, yTop - 0.004f}, {zB + 0.003f, yTop}, {zF - 0.007f, yTop}},
            0.0f, 0.0125f, mat, WeaponPiece::Slide, 0.0022f);
    b.Grooves(zB + 0.006f, zB + 0.026f, 7, 0.0013f, 0.030f, yTop - 0.006f, 0.0125f, 0.0007f, mat, WeaponPiece::Slide);  // rear serrations
    b.Grooves(zF - 0.040f, zF - 0.026f, 5, 0.0013f, 0.031f, yTop - 0.008f, 0.0125f, 0.0007f, mat, WeaponPiece::Slide);  // front serrations
    // Ejection port on the right, deep enough to show the barrel's hood behind it.
    b.SideCut(0.002f, 0.036f, 0.042f, yTop - 0.004f, -0.0125f, 0.008f, WeaponMat::Bore, WeaponPiece::Slide);
    b.Box(0.006f, 0.033f, 0.044f, yTop - 0.0065f, -0.0045f, 0.0045f, WeaponMat::Bright, WeaponPiece::Body, 0.0006f);
    // Sights: a notch at the back, a post at the front.
    b.Box(zB + 0.003f, zB + 0.013f, yTop - 0.001f, yTop + 0.0035f, 0.0f, 0.0058f, WeaponMat::Steel, WeaponPiece::Slide, 0.0008f);
    b.Both(zB + 0.003f, zB + 0.013f, yTop + 0.003f, yTop + 0.0075f, 0.0038f, 0.0019f, WeaponMat::Steel, WeaponPiece::Slide);
    b.Box(zF - 0.015f, zF - 0.007f, yTop - 0.001f, yTop + 0.0065f, 0.0f, 0.0016f, WeaponMat::Steel, WeaponPiece::Slide, 0.0005f);
    // The barrel: inside the slide, out in front of it when the slide is back; the slide's face
    // is bored round it and the barrel bored through.
    b.CutTube(0.0f, barrelY, zF - 0.006f, zF + 0.001f, barrelR + 0.0008f, WeaponMat::Bore, WeaponPiece::Slide);
    b.Tube(0.0f, barrelY, -0.030f, zF + 0.0005f, barrelR, barrelR, WeaponMat::Bright, WeaponPiece::Body, 18);
    b.CutTube(0.0f, barrelY, zF - 0.020f, zF + 0.002f, barrelR * 0.65f, WeaponMat::Bore);
}

void PistolMagazine(Builder& b, float bottom, WeaponMat base) {
    // Down the grip, at its angle; only the base plate shows while it is in.
    const float top = 0.045f, mid = 0.5f * (top + bottom), half = 0.5f * (top - bottom);
    const V2    c   = InTilted(kPistolGripCentre, 15.0f, 0.0f, mid);
    b.Block(Rect(c.x, c.y, 0.0130f, half, 15.0f), 0.0f, 0.0105f, WeaponMat::Steel, WeaponPiece::Magazine, 0.0012f);
    const V2 cap = InTilted(kPistolGripCentre, 15.0f, 0.0015f, bottom - 0.0028f);
    b.Block(Rect(cap.x, cap.y, 0.0172f, 0.0030f, 15.0f), 0.0f, 0.0146f, base, WeaponPiece::Magazine, 0.0012f);
    const V2 round = InTilted(kPistolGripCentre, 15.0f, 0.002f, top - 0.002f);
    b.Block(Rect(round.x, round.y, 0.0090f, 0.0030f, 15.0f), 0.0f, 0.0042f, WeaponMat::Brass, WeaponPiece::Magazine, 0.0010f);
    const V2 centre = InTilted(kPistolGripCentre, 15.0f, 0.0f, mid - 0.003f);
    b.look.magCentre = {0.0f, centre.y, centre.x};
    b.look.magHalf   = {0.0146f, half + 0.003f, 0.0172f};
    b.look.magTilt   = 15.0f;
}

// --------------------------------------------------------------------------------------------
// Long guns: the pistol grip, the trigger, the guard and the butt's place are shared.
const WeaponPart kRifleGrip{{0.002f, -0.0651f, -0.1412f}, {0.015f, 0.0654f, 0.020f}, 22.0f};
const glm::vec3  kRifleGripPoint{0.0f, -0.068f, -0.14f};
const glm::vec3  kRifleTrigger{0.0f, -0.027f, -0.0845f};
const glm::vec3  kRifleButt{0.0f, 0.0f, -0.41f};

void RifleGripTrigger(Builder& b, WeaponMat grip, WeaponMat guard) {
    b.Part(kRifleGrip, grip, WeaponPiece::Body, 0.0035f);
    // Finger grooves on the front strap, as low ridges.
    for (int i = 0; i < 3; ++i) {
        const V2 at = InTilted({kRifleGrip.centre.z, kRifleGrip.centre.y}, 22.0f, 0.0195f, 0.020f - 0.022f * static_cast<float>(i));
        b.Block(Rect(at.x, at.y, 0.0018f, 0.0045f, 22.0f), 0.002f, 0.0135f, grip, WeaponPiece::Body, 0.0012f);
    }
    b.Block({{-0.0570f, -0.012f}, {-0.0570f, -0.040f}, {-0.0610f, -0.0435f}, {-0.1105f, -0.0435f}, {-0.1095f, -0.0395f}, {-0.0630f, -0.0395f}, {-0.0605f, -0.0370f}, {-0.0605f, -0.012f}},
            0.0f, 0.0045f, guard, WeaponPiece::Body, 0.0012f);
    b.Block({{-0.0875f, -0.0125f}, {-0.0845f, -0.0125f}, {-0.0840f, -0.025f}, {-0.0850f, -0.036f}, {-0.0875f, -0.0362f}, {-0.0870f, -0.025f}}, 0.0f, 0.0025f, WeaponMat::Steel,
            WeaponPiece::Trigger, 0.0006f);
}

// Lower receiver: the magazine well in front of the guard, the grip under it.
void RifleLower(Builder& b, float frontZ, WeaponMat mat) {
    b.Block({{frontZ, 0.018f}, {frontZ, -0.004f}, {0.016f, -0.010f}, {0.016f, -0.034f}, {-0.056f, -0.034f}, {-0.058f, -0.012f}, {-0.140f, -0.012f}, {-0.165f, 0.000f}, {-0.205f, 0.004f},
             {-0.205f, 0.018f}},
            0.0f, 0.0135f, mat, WeaponPiece::Body, 0.0016f);
    b.Box(-0.068f, -0.061f, -0.004f, 0.004f, -0.0144f, 0.0016f, WeaponMat::Steel);  // magazine release (right)
    b.Box(-0.126f, -0.110f, 0.002f, 0.008f, 0.0144f, 0.0012f, WeaponMat::Steel);    // selector (left)
    b.Box(-0.040f, -0.026f, -0.003f, 0.010f, 0.0142f, 0.0010f, WeaponMat::Steel);   // bolt catch (left)
}

// Upper receiver with a rail on top, the port on the right, the charging handle behind.
void RifleUpper(Builder& b, float frontZ, float railFront, WeaponMat mat) {
    b.Block({{frontZ, 0.054f}, {frontZ, 0.018f}, {-0.205f, 0.018f}, {-0.205f, 0.047f}, {-0.199f, 0.054f}}, 0.0f, 0.0145f, mat, WeaponPiece::Body, 0.002f);
    b.Box(-0.198f, railFront, 0.054f, 0.065f, 0.0f, 0.0105f, mat);  // the rail, slotted every 10 mm
    b.TopSlots(-0.192f, railFront - 0.006f, std::max(2, static_cast<int>((railFront + 0.186f) / 0.010f) + 1), 0.0053f, 0.0615f, 0.065f, 0.0105f, mat);
    b.SideCut(-0.075f, -0.022f, 0.024f, 0.046f, -0.0145f, 0.0075f, WeaponMat::Bore);  // ejection port
    b.Box(-0.055f, -0.032f, 0.028f, 0.042f, -0.0095f, 0.0025f, WeaponMat::Bright, WeaponPiece::Slide, 0.0008f);  // the bolt in it
    b.Tube(-0.0155f, 0.040f, -0.152f, -0.122f, 0.0058f, 0.0058f, mat, WeaponPiece::Body, 14, 0.0012f);          // forward assist
    b.Box(-0.222f, -0.200f, 0.0465f, 0.0545f, 0.0f, 0.019f, WeaponMat::Steel, WeaponPiece::Charger, 0.002f);     // charging handle
    b.look.ejectPort     = {-0.016f, 0.036f, -0.045f};
    b.look.slideTravel   = 0.018f;
    b.look.chargerTravel = 0.065f;
}

void RedDot(Builder& b, float z, float axisY) {
    b.Block(Rect(z - 0.019f, axisY - 0.024f, 0.022f, 0.0065f), 0.0f, 0.011f, WeaponMat::Steel, WeaponPiece::Body, 0.0015f);
    b.Tube(0.0f, axisY, z - 0.042f, z + 0.004f, 0.0165f, 0.0165f, WeaponMat::Steel, WeaponPiece::Body, 24, 0.002f);
    // The lenses sit 3 mm down in the tube's ends.
    b.CutTube(0.0f, axisY, z + 0.001f, z + 0.0045f, 0.0138f, WeaponMat::Steel);
    b.CutTube(0.0f, axisY, z - 0.0425f, z - 0.039f, 0.0138f, WeaponMat::Steel);
    b.Tube(0.0f, axisY, z + 0.0006f, z + 0.0012f, 0.0139f, 0.0139f, WeaponMat::Glass, WeaponPiece::Body, 24);
    b.Tube(0.0f, axisY, z - 0.0392f, z - 0.0386f, 0.0139f, 0.0139f, WeaponMat::Glass, WeaponPiece::Body, 24);
    b.Box(z - 0.030f, z - 0.016f, axisY + 0.015f, axisY + 0.021f, 0.0f, 0.006f, WeaponMat::Steel, WeaponPiece::Body, 0.0012f);  // brightness knob
}

void MuzzleBrake(Builder& b, float y, float z0, float z1, float r) {
    b.Tube(0.0f, y, z0, z1, r, r, WeaponMat::Steel, WeaponPiece::Body, 20, 0.0016f);
    // Three ports right through it, side to side, and the bore.
    const float span = z1 - z0;
    for (int i = 0; i < 3; ++i) {
        const float z = z0 + span * (0.22f + 0.26f * static_cast<float>(i));
        b.Box(z - 0.0025f, z + 0.0025f, y - 0.004f, y + 0.004f, 0.0f, r + 0.001f, WeaponMat::Bore, WeaponPiece::Body, 0.0004f).cut = true;
    }
    b.CutTube(0.0f, y, z1 - 0.030f, z1 + 0.001f, r * 0.38f, WeaponMat::Bore);
}

// The handguard: fingers of the support hand close on it from below (Parts()[2]).
void Handguard(Builder& b, const WeaponPart& guard, WeaponMat mat, bool slots) {
    b.Part(guard, mat, WeaponPiece::Body, 0.0065f);
    if (!slots) return;
    const float z0 = guard.centre.z - guard.half.z + 0.018f, z1 = guard.centre.z + guard.half.z - 0.018f;
    const int   n  = std::max(2, static_cast<int>((z1 - z0) / 0.04f));
    for (int i = 0; i < n; ++i) {
        const float z = z0 + (z1 - z0) * static_cast<float>(i) / static_cast<float>(n - 1);
        for (float side : {guard.half.x, -guard.half.x}) b.SideCut(z - 0.011f, z + 0.011f, guard.centre.y - 0.010f, guard.centre.y + 0.001f, side, 0.003f, WeaponMat::Bore, WeaponPiece::Body, 0.0012f);
    }
}

void RifleMagazineCurved(Builder& b) {
    b.Block({{0.010f, -0.004f}, {0.012f, -0.045f}, {0.018f, -0.085f}, {0.028f, -0.124f}, {-0.026f, -0.133f}, {-0.029f, -0.128f}, {-0.036f, -0.088f}, {-0.041f, -0.046f}, {-0.044f, -0.004f}},
            0.0f, 0.0115f, WeaponMat::Steel, WeaponPiece::Magazine, 0.0018f);
    b.Block({{0.029f, -0.121f}, {0.030f, -0.128f}, {-0.026f, -0.137f}, {-0.028f, -0.130f}}, 0.0f, 0.0125f, WeaponMat::Polymer, WeaponPiece::Magazine, 0.0015f);
    b.Block(Rect(-0.016f, -0.002f, 0.024f, 0.003f), 0.0f, 0.0045f, WeaponMat::Brass, WeaponPiece::Magazine, 0.001f);
    // Ribs pressed into the sides.
    for (int i = 0; i < 3; ++i) b.Block(Rect(-0.012f + 0.004f * static_cast<float>(i), -0.050f - 0.024f * static_cast<float>(i), 0.012f, 0.006f, -10.0f), 0.0f, 0.0119f, WeaponMat::Steel, WeaponPiece::Magazine, 0.0008f);
    b.look.magCentre = {0.0f, -0.068f, -0.010f};
    b.look.magHalf   = {0.0125f, 0.066f, 0.031f};
    b.look.magTilt   = -10.0f;
}

void ButtPad(Builder& b, float yc, float hy, float hw) {
    b.Block(Rect(-0.409f, yc, 0.005f, hy), 0.0f, hw, WeaponMat::Rubber, WeaponPiece::Body, 0.002f);
    b.look.plateZ     = -0.414f;
    b.look.plateY0    = yc - hy;
    b.look.plateY1    = yc + hy;
    b.look.plateHalfX = hw;
}

void BoxMagazine(Builder& b, float zc, float yTop, float yBottom, float hz, float hw, float tilt, WeaponMat body, WeaponMat round) {
    const float yc = 0.5f * (yTop + yBottom), hy = 0.5f * (yTop - yBottom);
    b.Block(Rect(zc, yc, hz, hy, tilt), 0.0f, hw, body, WeaponPiece::Magazine, 0.002f);
    const V2 cap = InTilted({zc, yc}, tilt, 0.0f, -hy - 0.0026f);
    b.Block(Rect(cap.x, cap.y, hz + 0.002f, 0.0028f, tilt), 0.0f, hw + 0.001f, WeaponMat::Polymer, WeaponPiece::Magazine, 0.0012f);
    const V2 top = InTilted({zc, yc}, tilt, -0.003f, hy + 0.0025f);
    b.Block(Rect(top.x, top.y, hz * 0.75f, 0.0035f, tilt), 0.0f, hw * 0.7f, round, WeaponPiece::Magazine, 0.0012f);
    b.look.magCentre = {0.0f, yc, zc};
    b.look.magHalf   = {hw + 0.001f, hy + 0.004f, hz + 0.002f};
    b.look.magTilt   = tilt;
}

// --------------------------------------------------------------------------------------------
struct ModelData {
    PropDef                 def;
    WeaponLook              look;
    std::vector<WeaponPart> parts;
    ReloadTimeline          reload;
};

// Timelines of the three reload clips (see Weapons.h).
ReloadTimeline PistolReload() {
    ReloadTimeline r;
    r.slot    = "pistol_reload";
    r.magOut  = 0.22f;
    r.magDrop = 0.22f;
    r.magGrab = 0.62f;
    r.magIn   = 1.05f;
    r.rackFrom = 1.22f, r.rackTo = 1.45f;
    return r;
}
ReloadTimeline RifleReload() {
    ReloadTimeline r;
    r.slot    = "rifle_reload";
    r.magOut  = 0.40f;
    r.magDrop = 0.52f;
    r.magGrab = 0.78f;
    r.magIn   = 1.28f;
    r.rackFrom = 1.42f, r.rackTo = 1.62f;
    return r;
}
ReloadTimeline ShotgunReload() {
    ReloadTimeline r;
    r.slot    = "shotgun_reload";
    r.magOut  = 0.45f;
    r.magDrop = 0.66f;
    r.magGrab = 0.98f;
    r.magIn   = 1.45f;
    r.rackFrom = 1.80f, r.rackTo = 2.05f;
    return r;
}

PropDef BaseDef(const char* id, WeaponKind kind, WeaponModel model) {
    PropDef d;
    d.name         = id;
    d.carry        = CarryKind::Weapon;
    d.weapon.kind  = kind;
    d.weapon.model = model;
    d.color        = {0.08f, 0.08f, 0.09f};
    d.metallic     = 0.8f;
    d.roughness    = 0.4f;
    if (kind == WeaponKind::Pistol) {
        d.grip           = kPistolGripPoint;
        d.weapon.trigger = kPistolTrigger;
    } else {
        d.grip           = kRifleGripPoint;
        d.weapon.trigger = kRifleTrigger;
        d.weapon.butt    = kRifleButt;
    }
    return d;
}

ModelData MakePistol() {
    ModelData m;
    m.def                     = BaseDef("pistol", WeaponKind::Pistol, WeaponModel::Pistol);
    m.def.mass                = 0.9f;
    m.def.weapon.automatic    = false;
    m.def.weapon.fireInterval = 0.17f;
    m.def.weapon.damage       = 24.0f;
    m.def.weapon.impulse      = 16.0f;
    m.def.weapon.spreadDeg    = 0.5f;
    m.def.weapon.recoilKick   = 0.07f;
    m.def.weapon.recoilBack   = 0.025f;
    m.def.weapon.magazine     = 15;
    m.def.weapon.reserve      = 60;
    m.def.weapon.muzzle       = {0.0f, 0.045f, 0.095f};
    m.def.weapon.sight        = 0.072f;
    Builder b{m.look};
    PistolLower(b, 0.062f, WeaponMat::Polymer, WeaponMat::Polymer, false);
    PistolSlide(b, -0.095f, 0.095f, 0.064f, 0.045f, 0.0068f, WeaponMat::Steel);
    PistolMagazine(b, -0.056f, WeaponMat::Polymer);
    m.look.slideTravel = 0.030f;
    m.look.ejectPort   = {-0.013f, 0.055f, 0.018f};
    m.parts            = {kPistolGrip, {{0.0f, 0.045f, 0.0f}, {0.013f, 0.019f, 0.095f}}, {{0.0f, 0.015f, -0.01f}, {0.012f, 0.014f, 0.07f}}};
    m.reload           = PistolReload();
    return m;
}

ModelData MakeHeavyPistol() {
    ModelData m;
    m.def                     = BaseDef("heavy_pistol", WeaponKind::Pistol, WeaponModel::HeavyPistol);
    m.def.mass                = 1.3f;
    m.def.color               = {0.55f, 0.56f, 0.58f};
    m.def.weapon.fireInterval = 0.32f;
    m.def.weapon.damage       = 48.0f;
    m.def.weapon.impulse      = 24.0f;
    m.def.weapon.spreadDeg    = 0.45f;
    m.def.weapon.recoilKick   = 0.13f;
    m.def.weapon.recoilBack   = 0.04f;
    m.def.weapon.magazine     = 8;
    m.def.weapon.reserve      = 40;
    m.def.weapon.reloadRate   = 0.95f;
    m.def.weapon.muzzle       = {0.0f, 0.047f, 0.112f};
    m.def.weapon.sight        = 0.076f;
    Builder b{m.look};
    PistolLower(b, 0.078f, WeaponMat::Steel, WeaponMat::Steel, true);
    PistolSlide(b, -0.100f, 0.112f, 0.068f, 0.047f, 0.0078f, WeaponMat::Bright);
    // An exposed hammer behind the slide.
    b.Block({{-0.097f, 0.040f}, {-0.104f, 0.047f}, {-0.109f, 0.056f}, {-0.105f, 0.059f}, {-0.098f, 0.051f}}, 0.0f, 0.0035f, WeaponMat::Steel, WeaponPiece::Body, 0.0008f);
    PistolMagazine(b, -0.056f, WeaponMat::Steel);
    m.look.slideTravel = 0.034f;
    m.look.ejectPort   = {-0.013f, 0.057f, 0.022f};
    m.parts            = {kPistolGrip, {{0.0f, 0.047f, 0.006f}, {0.013f, 0.021f, 0.106f}}, {{0.0f, 0.015f, -0.003f}, {0.012f, 0.014f, 0.078f}}};
    m.reload           = PistolReload();
    return m;
}

ModelData MakeMachinePistol() {
    ModelData m;
    m.def                     = BaseDef("machine_pistol", WeaponKind::Pistol, WeaponModel::MachinePistol);
    m.def.mass                = 1.1f;
    m.def.color               = {0.55f, 0.45f, 0.30f};
    m.def.weapon.automatic    = true;
    m.def.weapon.fireInterval = 0.055f;
    m.def.weapon.damage       = 14.0f;
    m.def.weapon.impulse      = 12.0f;
    m.def.weapon.spreadDeg    = 1.6f;
    m.def.weapon.recoilKick   = 0.05f;
    m.def.weapon.recoilBack   = 0.02f;
    m.def.weapon.magazine     = 30;
    m.def.weapon.reserve      = 150;
    m.def.weapon.reloadRate   = 1.05f;
    m.def.weapon.muzzle       = {0.0f, 0.045f, 0.100f};
    m.def.weapon.sight        = 0.072f;
    Builder b{m.look};
    PistolLower(b, 0.060f, WeaponMat::Tan, WeaponMat::Tan, false);
    PistolSlide(b, -0.090f, 0.078f, 0.064f, 0.045f, 0.0068f, WeaponMat::Steel);
    // A compensator on the barrel, ported on top.
    b.Block({{0.100f, 0.058f}, {0.100f, 0.032f}, {0.097f, 0.029f}, {0.078f, 0.029f}, {0.078f, 0.061f}, {0.096f, 0.061f}}, 0.0f, 0.0122f, WeaponMat::Steel, WeaponPiece::Body, 0.0025f);
    b.TopSlots(0.083f, 0.095f, 3, 0.0028f, 0.048f, 0.061f, 0.0060f, WeaponMat::Bore);  // down into the bore
    b.CutTube(0.0f, 0.045f, 0.079f, 0.101f, 0.0045f, WeaponMat::Bore);
    b.Box(-0.086f, -0.078f, 0.056f, 0.062f, 0.0132f, 0.0012f, WeaponMat::Bright, WeaponPiece::Slide);  // fire selector
    PistolMagazine(b, -0.108f, WeaponMat::Tan);
    m.look.slideTravel = 0.026f;
    m.look.ejectPort   = {-0.013f, 0.055f, 0.016f};
    m.parts            = {kPistolGrip, {{0.0f, 0.045f, -0.003f}, {0.013f, 0.019f, 0.087f}}, {{0.0f, 0.015f, -0.01f}, {0.012f, 0.014f, 0.07f}}};
    m.reload           = PistolReload();
    return m;
}

ModelData MakeRifle() {
    ModelData m;
    m.def                     = BaseDef("rifle", WeaponKind::Rifle, WeaponModel::Rifle);
    m.def.mass                = 3.4f;
    m.def.weapon.automatic    = true;
    m.def.weapon.fireInterval = 0.095f;
    m.def.weapon.damage       = 30.0f;
    m.def.weapon.impulse      = 26.0f;
    m.def.weapon.spreadDeg    = 0.8f;
    m.def.weapon.recoilKick   = 0.03f;
    m.def.weapon.recoilBack   = 0.018f;
    m.def.weapon.magazine     = 30;
    m.def.weapon.reserve      = 120;
    m.def.weapon.muzzle       = {0.0f, 0.02f, 0.42f};
    m.def.weapon.sight        = 0.095f;
    const WeaponPart guard{{0.0f, 0.0215f, 0.19f}, {0.021f, 0.0325f, 0.10f}};
    m.def.weapon.foregrip = {0.0f, guard.centre.y - guard.half.y, guard.centre.z - 0.02f};
    Builder b{m.look};
    RifleUpper(b, 0.105f, 0.100f, WeaponMat::Steel);
    RifleLower(b, 0.040f, WeaponMat::Steel);
    RifleGripTrigger(b, WeaponMat::Polymer, WeaponMat::Steel);
    Handguard(b, guard, WeaponMat::Polymer, true);
    b.Box(0.094f, 0.286f, 0.054f, 0.065f, 0.0f, 0.0105f, WeaponMat::Polymer);
    b.TopSlots(0.100f, 0.280f, 19, 0.0053f, 0.0615f, 0.065f, 0.0105f, WeaponMat::Polymer);
    b.Tube(0.0f, 0.020f, 0.288f, 0.395f, 0.0085f, 0.0085f, WeaponMat::Steel, WeaponPiece::Body, 18);
    b.Tube(0.0f, 0.020f, 0.300f, 0.318f, 0.0125f, 0.0125f, WeaponMat::Steel, WeaponPiece::Body, 18, 0.0015f);  // gas block
    MuzzleBrake(b, 0.020f, 0.395f, 0.425f, 0.0112f);
    b.Box(0.268f, 0.280f, 0.065f, 0.081f, 0.0f, 0.0040f, WeaponMat::Steel, WeaponPiece::Body, 0.001f);  // front sight post, folded up
    b.Box(-0.188f, -0.176f, 0.065f, 0.071f, 0.0f, 0.0095f, WeaponMat::Steel, WeaponPiece::Body, 0.001f);  // rear sight, folded down
    RedDot(b, 0.004f, 0.095f);
    RifleMagazineCurved(b);
    // Collapsible stock on its buffer tube.
    b.Tube(0.0f, 0.034f, -0.332f, -0.205f, 0.0145f, 0.0145f, WeaponMat::Steel, WeaponPiece::Body, 20, 0.0015f);
    b.Block({{-0.265f, 0.054f}, {-0.404f, 0.058f}, {-0.404f, -0.050f}, {-0.385f, -0.050f}, {-0.330f, -0.020f}, {-0.290f, 0.012f}, {-0.265f, 0.022f}}, 0.0f, 0.017f, WeaponMat::Polymer,
            WeaponPiece::Body, 0.004f);
    ButtPad(b, 0.004f, 0.056f, 0.0175f);
    m.parts = {kRifleGrip, {{0.0f, 0.02f, -0.05f}, {0.020f, 0.034f, 0.16f}}, guard, {{0.0f, -0.067f, -0.0205f}, {0.012f, 0.061f, 0.028f}, -10.0f}, {{0.0f, -0.005f, -0.31f}, {0.017f, 0.042f, 0.10f}, 5.0f}};
    m.reload = RifleReload();
    return m;
}

ModelData MakeSmg() {
    ModelData m;
    m.def                     = BaseDef("smg", WeaponKind::Rifle, WeaponModel::Smg);
    m.def.mass                = 2.6f;
    m.def.weapon.automatic    = true;
    m.def.weapon.fireInterval = 0.07f;
    m.def.weapon.damage       = 19.0f;
    m.def.weapon.impulse      = 15.0f;
    m.def.weapon.range        = 90.0f;
    m.def.weapon.spreadDeg    = 1.2f;
    m.def.weapon.recoilKick   = 0.022f;
    m.def.weapon.recoilBack   = 0.012f;
    m.def.weapon.magazine     = 30;
    m.def.weapon.reserve      = 150;
    m.def.weapon.reloadRate   = 1.1f;
    m.def.weapon.muzzle       = {0.0f, 0.02f, 0.232f};
    m.def.weapon.sight        = 0.074f;
    const WeaponPart guard{{0.0f, 0.016f, 0.105f}, {0.0195f, 0.024f, 0.045f}};
    m.def.weapon.foregrip = {0.0f, guard.centre.y - guard.half.y, guard.centre.z - 0.02f};
    Builder b{m.look};
    // One receiver, rounded, with the magazine well under it.
    b.Block({{0.065f, 0.050f}, {0.065f, -0.004f}, {0.050f, -0.012f}, {-0.140f, -0.012f}, {-0.165f, 0.000f}, {-0.205f, 0.006f}, {-0.205f, 0.050f}, {-0.198f, 0.056f}, {0.058f, 0.056f}},
            0.0f, 0.0155f, WeaponMat::Steel, WeaponPiece::Body, 0.0045f);
    b.Box(-0.054f, -0.004f, -0.040f, -0.010f, 0.0f, 0.0135f, WeaponMat::Steel, WeaponPiece::Body, 0.002f);
    RifleGripTrigger(b, WeaponMat::Polymer, WeaponMat::Polymer);
    b.Part(guard, WeaponMat::Polymer, WeaponPiece::Body, 0.0065f);
    for (int i = 0; i < 4; ++i) {
        const float z = 0.070f + 0.022f * static_cast<float>(i);
        for (float side : {guard.half.x, -guard.half.x}) b.SideCut(z, z + 0.004f, guard.centre.y - 0.016f, guard.centre.y + 0.014f, side, 0.0025f, WeaponMat::Bore, WeaponPiece::Body, 0.0006f);
    }
    b.Tube(0.0f, 0.020f, 0.150f, 0.216f, 0.0085f, 0.0085f, WeaponMat::Steel, WeaponPiece::Body, 18);
    b.Tube(0.0f, 0.020f, 0.215f, 0.232f, 0.0105f, 0.0105f, WeaponMat::Steel, WeaponPiece::Body, 18, 0.0015f);
    b.CutTube(0.0f, 0.020f, 0.205f, 0.233f, 0.0045f, WeaponMat::Bore);
    // Hooded front post, drum sight behind.
    b.Box(0.132f, 0.146f, 0.040f, 0.074f, 0.0f, 0.0030f, WeaponMat::Steel, WeaponPiece::Body, 0.001f);
    b.Both(0.130f, 0.148f, 0.044f, 0.078f, 0.0085f, 0.0015f, WeaponMat::Steel);
    b.Box(0.128f, 0.150f, 0.040f, 0.046f, 0.0f, 0.010f, WeaponMat::Steel, WeaponPiece::Body, 0.001f);
    b.Box(-0.192f, -0.172f, 0.056f, 0.072f, 0.0f, 0.0120f, WeaponMat::Steel, WeaponPiece::Body, 0.0015f);
    b.Both(-0.190f, -0.176f, 0.072f, 0.079f, 0.0060f, 0.0030f, WeaponMat::Steel);
    // Cocking lever in its slot on the left, the bolt in the port on the right.
    b.SideCut(-0.040f, 0.052f, 0.042f, 0.048f, 0.0155f, 0.006f, WeaponMat::Bore);
    b.Box(0.030f, 0.046f, 0.040f, 0.050f, 0.022f, 0.0065f, WeaponMat::Steel, WeaponPiece::Charger, 0.0015f);
    b.Box(0.034f, 0.042f, 0.043f, 0.047f, 0.0125f, 0.0035f, WeaponMat::Steel, WeaponPiece::Charger, 0.0006f);  // its stem in the slot
    b.SideCut(-0.085f, -0.040f, 0.020f, 0.044f, -0.0155f, 0.007f, WeaponMat::Bore);
    b.Box(-0.068f, -0.046f, 0.024f, 0.040f, -0.0115f, 0.0025f, WeaponMat::Bright, WeaponPiece::Slide, 0.0008f);
    BoxMagazine(b, -0.029f, -0.004f, -0.140f, 0.0195f, 0.0105f, 0.0f, WeaponMat::Steel, WeaponMat::Brass);
    // Skeleton stock: four rods to a butt plate.
    for (float x : {0.012f, -0.012f}) {
        b.Tube(x, 0.042f, -0.400f, -0.200f, 0.0042f, 0.0042f, WeaponMat::Steel, WeaponPiece::Body, 12);
        b.Tube(x, -0.020f, -0.400f, -0.200f, 0.0042f, 0.0042f, WeaponMat::Steel, WeaponPiece::Body, 12);
    }
    b.Box(-0.300f, -0.292f, -0.024f, 0.046f, 0.0f, 0.0160f, WeaponMat::Steel, WeaponPiece::Body, 0.002f);
    b.Block({{-0.398f, 0.056f}, {-0.398f, -0.050f}, {-0.404f, -0.054f}, {-0.404f, 0.060f}}, 0.0f, 0.019f, WeaponMat::Steel, WeaponPiece::Body, 0.002f);
    ButtPad(b, 0.003f, 0.056f, 0.019f);
    m.look.ejectPort     = {-0.017f, 0.032f, -0.060f};
    m.look.slideTravel   = 0.015f;
    m.look.chargerTravel = 0.070f;
    m.parts = {kRifleGrip, {{0.0f, 0.022f, -0.07f}, {0.0155f, 0.034f, 0.135f}}, guard, {{0.0f, -0.072f, -0.029f}, {0.0105f, 0.068f, 0.0195f}}, {{0.0f, 0.003f, -0.305f}, {0.019f, 0.053f, 0.10f}}};
    m.reload = RifleReload();
    return m;
}

ModelData MakeShotgun() {
    ModelData m;
    m.def                        = BaseDef("shotgun", WeaponKind::Rifle, WeaponModel::Shotgun);
    m.def.mass                   = 3.6f;
    m.def.color                  = {0.32f, 0.17f, 0.08f};
    m.def.weapon.automatic       = false;
    m.def.weapon.fireInterval    = 0.33f;
    m.def.weapon.damage          = 12.0f;
    m.def.weapon.impulse         = 7.0f;
    m.def.weapon.range           = 45.0f;
    m.def.weapon.spreadDeg       = 0.3f;
    m.def.weapon.pellets         = 8;
    m.def.weapon.pelletSpreadDeg = 2.6f;
    m.def.weapon.recoilKick      = 0.12f;
    m.def.weapon.recoilBack      = 0.045f;
    m.def.weapon.magazine        = 8;
    m.def.weapon.reserve         = 40;
    m.def.weapon.muzzle          = {0.0f, 0.032f, 0.52f};
    m.def.weapon.sight           = 0.073f;
    const WeaponPart guard{{0.0f, 0.0125f, 0.22f}, {0.0225f, 0.0265f, 0.11f}};
    m.def.weapon.foregrip = {0.0f, guard.centre.y - guard.half.y, guard.centre.z - 0.02f};
    Builder b{m.look};
    b.Block({{0.070f, 0.054f}, {0.070f, -0.006f}, {0.016f, -0.012f}, {-0.140f, -0.012f}, {-0.165f, 0.000f}, {-0.205f, 0.006f}, {-0.205f, 0.044f}, {-0.190f, 0.054f}}, 0.0f, 0.0165f,
            WeaponMat::Steel, WeaponPiece::Body, 0.003f);
    b.Box(-0.066f, 0.004f, -0.034f, -0.010f, 0.0f, 0.0175f, WeaponMat::Steel, WeaponPiece::Body, 0.002f);  // magazine well
    RifleGripTrigger(b, WeaponMat::Polymer, WeaponMat::Steel);
    // Barrel with a rib, the gas tube under it, a wooden forend round both.
    b.Tube(0.0f, 0.032f, 0.070f, 0.516f, 0.0118f, 0.0118f, WeaponMat::Steel, WeaponPiece::Body, 22);
    b.Tube(0.0f, 0.032f, 0.515f, 0.520f, 0.0128f, 0.0128f, WeaponMat::Bright, WeaponPiece::Body, 22, 0.001f);
    b.CutTube(0.0f, 0.032f, 0.480f, 0.521f, 0.0095f, WeaponMat::Bore);
    b.Box(0.080f, 0.505f, 0.0435f, 0.0475f, 0.0f, 0.0040f, WeaponMat::Steel, WeaponPiece::Body, 0.0008f);
    b.Tube(0.0f, 0.008f, 0.070f, 0.360f, 0.0095f, 0.0095f, WeaponMat::Steel, WeaponPiece::Body, 18);
    b.Tube(0.0f, 0.008f, 0.358f, 0.372f, 0.0106f, 0.0106f, WeaponMat::Steel, WeaponPiece::Body, 18, 0.002f);
    b.Part(guard, WeaponMat::Wood, WeaponPiece::Body, 0.007f);
    for (int i = 0; i < 7; ++i) {
        const float z = 0.140f + 0.026f * static_cast<float>(i);
        for (float side : {guard.half.x, -guard.half.x}) b.SideCut(z, z + 0.0025f, -0.006f, 0.030f, side, 0.002f, WeaponMat::Wood, WeaponPiece::Body, 0.0004f);
    }
    // Front post on a ramp, a ghost ring at the back.
    b.Block({{0.482f, 0.0475f}, {0.512f, 0.0475f}, {0.512f, 0.0560f}}, 0.0f, 0.0035f, WeaponMat::Steel, WeaponPiece::Body, 0.0006f);
    b.Box(0.503f, 0.510f, 0.0475f, 0.0745f, 0.0f, 0.0028f, WeaponMat::Steel, WeaponPiece::Body, 0.0008f);
    b.Box(-0.162f, -0.138f, 0.054f, 0.060f, 0.0f, 0.0120f, WeaponMat::Steel, WeaponPiece::Body, 0.0012f);
    b.Both(-0.156f, -0.144f, 0.060f, 0.079f, 0.0085f, 0.0025f, WeaponMat::Steel);
    b.Box(-0.154f, -0.146f, 0.0765f, 0.079f, 0.0f, 0.0060f, WeaponMat::Steel, WeaponPiece::Body, 0.0006f);
    // Bolt handle on the right, the port it works in.
    b.SideCut(-0.100f, -0.025f, 0.018f, 0.046f, -0.0165f, 0.008f, WeaponMat::Bore);
    b.Box(-0.050f, -0.035f, 0.022f, 0.040f, -0.0120f, 0.0025f, WeaponMat::Bright, WeaponPiece::Slide, 0.0008f);
    b.Box(-0.055f, -0.049f, 0.030f, 0.036f, -0.0155f, 0.0035f, WeaponMat::Steel, WeaponPiece::Slide, 0.0008f);  // the handle's stem
    b.Box(-0.058f, -0.046f, 0.028f, 0.038f, -0.026f, 0.0075f, WeaponMat::Steel, WeaponPiece::Slide, 0.002f);
    BoxMagazine(b, -0.031f, -0.006f, -0.110f, 0.026f, 0.0155f, -6.0f, WeaponMat::Steel, WeaponMat::ShellRed);
    b.Block({{-0.205f, 0.046f}, {-0.300f, 0.056f}, {-0.404f, 0.062f}, {-0.404f, -0.062f}, {-0.380f, -0.062f}, {-0.300f, -0.030f}, {-0.230f, -0.010f}, {-0.205f, -0.004f}}, 0.0f, 0.0175f,
            WeaponMat::Wood, WeaponPiece::Body, 0.005f);
    ButtPad(b, 0.000f, 0.062f, 0.018f);
    m.look.ejectPort   = {-0.018f, 0.034f, -0.060f};
    m.look.slideTravel = 0.045f;
    m.look.shell       = true;
    m.parts = {kRifleGrip, {{0.0f, 0.021f, -0.0675f}, {0.0165f, 0.033f, 0.1375f}}, guard, {{0.0f, -0.058f, -0.031f}, {0.0155f, 0.052f, 0.026f}, -6.0f}, {{0.0f, 0.0f, -0.305f}, {0.0175f, 0.06f, 0.10f}}};
    m.reload = ShotgunReload();
    return m;
}

// A 40 mm launcher fed from a box under it: a short fat barrel, a shotgun's stock and grip.
ModelData MakeGrenadeLauncher() {
    ModelData m;
    m.def                     = BaseDef("grenade_launcher", WeaponKind::Rifle, WeaponModel::GrenadeLauncher);
    m.def.mass                = 5.3f;
    m.def.color               = {0.16f, 0.19f, 0.12f};
    m.def.weapon.automatic    = false;
    m.def.weapon.fireInterval = 0.75f;
    m.def.weapon.damage       = 260.0f;  // at the middle of the burst
    m.def.weapon.impulse      = 620.0f;  // N s on a person standing at the middle of it
    m.def.weapon.range        = 100.0f;
    m.def.weapon.spreadDeg    = 0.5f;
    m.def.weapon.recoilKick   = 0.16f;
    m.def.weapon.recoilBack   = 0.06f;
    m.def.weapon.magazine     = 6;
    m.def.weapon.reserve      = 18;
    m.def.weapon.launchSpeed  = 30.0f;
    m.def.weapon.blastRadius  = 6.5f;
    m.def.weapon.fuse         = 2.5f;
    m.def.weapon.muzzle       = {0.0f, 0.034f, 0.42f};
    m.def.weapon.sight        = 0.088f;
    const WeaponPart guard{{0.0f, 0.0f, 0.23f}, {0.0255f, 0.0300f, 0.095f}};
    m.def.weapon.foregrip = {0.0f, guard.centre.y - guard.half.y, guard.centre.z - 0.02f};
    Builder b{m.look};
    b.Block({{0.070f, 0.060f}, {0.070f, -0.006f}, {0.016f, -0.012f}, {-0.140f, -0.012f}, {-0.165f, 0.000f}, {-0.205f, 0.006f}, {-0.205f, 0.048f}, {-0.190f, 0.060f}}, 0.0f, 0.0200f,
            WeaponMat::Steel, WeaponPiece::Body, 0.004f);
    b.Box(-0.070f, 0.008f, -0.034f, -0.010f, 0.0f, 0.0215f, WeaponMat::Steel, WeaponPiece::Body, 0.002f);  // magazine well
    RifleGripTrigger(b, WeaponMat::Polymer, WeaponMat::Steel);
    // The barrel: as wide as the round, a band at the muzzle, the bore.
    b.Tube(0.0f, 0.034f, 0.070f, 0.415f, 0.0265f, 0.0265f, WeaponMat::Steel, WeaponPiece::Body, 28);
    b.Tube(0.0f, 0.034f, 0.395f, 0.420f, 0.0290f, 0.0290f, WeaponMat::Bright, WeaponPiece::Body, 28, 0.0015f);
    b.Tube(0.0f, 0.034f, 0.070f, 0.095f, 0.0300f, 0.0300f, WeaponMat::Steel, WeaponPiece::Body, 28, 0.002f);
    b.CutTube(0.0f, 0.034f, 0.340f, 0.421f, 0.0205f, WeaponMat::Bore);
    b.Part(guard, WeaponMat::Polymer, WeaponPiece::Body, 0.008f);
    for (int i = 0; i < 6; ++i) {
        const float z = 0.160f + 0.026f * static_cast<float>(i);
        for (float side : {guard.half.x, -guard.half.x}) b.SideCut(z, z + 0.003f, -0.016f, 0.012f, side, 0.002f, WeaponMat::Polymer, WeaponPiece::Body, 0.0004f);
    }
    // A leaf sight standing at the back (the round drops: it is aimed over the barrel), a post in front.
    b.Box(-0.150f, -0.142f, 0.060f, 0.094f, 0.0f, 0.0110f, WeaponMat::Steel, WeaponPiece::Body, 0.001f);
    b.Box(-0.151f, -0.141f, 0.076f, 0.090f, 0.0f, 0.0045f, WeaponMat::Bore, WeaponPiece::Body, 0.0005f);
    b.Block({{0.360f, 0.0605f}, {0.392f, 0.0605f}, {0.392f, 0.0900f}}, 0.0f, 0.0035f, WeaponMat::Steel, WeaponPiece::Body, 0.0006f);
    // The bolt handle and its port, as the reload works them.
    b.SideCut(-0.100f, -0.020f, 0.020f, 0.050f, -0.0200f, 0.008f, WeaponMat::Bore);
    b.Box(-0.050f, -0.035f, 0.024f, 0.044f, -0.0150f, 0.0030f, WeaponMat::Bright, WeaponPiece::Slide, 0.0008f);
    b.Box(-0.058f, -0.046f, 0.028f, 0.040f, -0.030f, 0.0080f, WeaponMat::Steel, WeaponPiece::Slide, 0.002f);
    BoxMagazine(b, -0.031f, -0.006f, -0.135f, 0.036f, 0.0200f, 0.0f, WeaponMat::Steel, WeaponMat::Brass);
    b.Block({{-0.205f, 0.050f}, {-0.300f, 0.058f}, {-0.404f, 0.062f}, {-0.404f, -0.062f}, {-0.380f, -0.062f}, {-0.300f, -0.030f}, {-0.230f, -0.010f}, {-0.205f, -0.004f}}, 0.0f, 0.0190f,
            WeaponMat::Polymer, WeaponPiece::Body, 0.005f);
    ButtPad(b, 0.000f, 0.062f, 0.019f);
    m.look.ejectPort   = {-0.022f, 0.036f, -0.060f};
    m.look.slideTravel = 0.040f;
    m.parts = {kRifleGrip, {{0.0f, 0.024f, -0.0675f}, {0.0200f, 0.036f, 0.1375f}}, guard, {{0.0f, -0.070f, -0.031f}, {0.0200f, 0.065f, 0.036f}}, {{0.0f, 0.0f, -0.305f}, {0.0190f, 0.06f, 0.10f}}};
    m.reload = ShotgunReload();
    return m;
}

// The test gun: the launcher's body in sand-coloured furniture, throwing whatever prop is loaded
// (PropLibrary::GunLoads) instead of a grenade. Fed from a long box: a level's worth of tries.
ModelData MakePropGun() {
    ModelData m               = MakeGrenadeLauncher();
    m.def.name                = "prop_gun";
    m.def.weapon.model        = WeaponModel::PropGun;
    m.def.color               = {0.50f, 0.41f, 0.27f};
    m.def.weapon.firesProps   = true;
    m.def.weapon.fireInterval = 0.35f;
    m.def.weapon.damage       = 0.0f;  // what it hurts, the prop hurts as it lands
    m.def.weapon.impulse      = 0.0f;
    m.def.weapon.blastRadius  = 0.0f;
    m.def.weapon.launchSpeed  = 16.0f;
    m.def.weapon.recoilKick   = 0.10f;
    m.def.weapon.magazine     = 12;
    m.def.weapon.reserve      = 240;
    for (WeaponShape& s : m.look.shapes) {
        if (s.mat == WeaponMat::Polymer) s.mat = WeaponMat::Tan;
    }
    return m;
}

ModelData MakeMarksman() {
    ModelData m;
    m.def                     = BaseDef("marksman", WeaponKind::Rifle, WeaponModel::Marksman);
    m.def.mass                = 4.6f;
    m.def.color               = {0.55f, 0.45f, 0.30f};
    m.def.weapon.automatic    = false;
    m.def.weapon.fireInterval = 0.45f;
    m.def.weapon.damage       = 85.0f;
    m.def.weapon.impulse      = 34.0f;
    m.def.weapon.range        = 250.0f;
    m.def.weapon.spreadDeg    = 0.05f;
    m.def.weapon.recoilKick   = 0.08f;
    m.def.weapon.recoilBack   = 0.03f;
    m.def.weapon.magazine     = 10;
    m.def.weapon.reserve      = 40;
    m.def.weapon.reloadRate   = 0.9f;
    m.def.weapon.muzzle       = {0.0f, 0.02f, 0.64f};
    m.def.weapon.sight        = 0.106f;
    const WeaponPart guard{{0.0f, 0.0215f, 0.215f}, {0.021f, 0.0325f, 0.115f}};
    m.def.weapon.foregrip = {0.0f, guard.centre.y - guard.half.y, guard.centre.z - 0.02f};
    Builder b{m.look};
    RifleUpper(b, 0.105f, 0.100f, WeaponMat::Steel);
    RifleLower(b, 0.040f, WeaponMat::Steel);
    RifleGripTrigger(b, WeaponMat::Tan, WeaponMat::Steel);
    Handguard(b, guard, WeaponMat::Tan, true);
    b.Box(0.094f, 0.326f, 0.054f, 0.065f, 0.0f, 0.0105f, WeaponMat::Steel);
    b.TopSlots(0.100f, 0.320f, 23, 0.0053f, 0.0615f, 0.065f, 0.0105f, WeaponMat::Steel);
    b.Tube(0.0f, 0.020f, 0.328f, 0.602f, 0.0105f, 0.0092f, WeaponMat::Steel, WeaponPiece::Body, 20);
    MuzzleBrake(b, 0.020f, 0.600f, 0.640f, 0.0125f);
    // Scope: eyepiece, tube, turrets, objective bell, on two rings.
    const float ax = 0.106f;
    for (float z : {-0.045f, 0.060f}) b.Box(z - 0.008f, z + 0.008f, 0.063f, ax - 0.004f, 0.0f, 0.0135f, WeaponMat::Steel, WeaponPiece::Body, 0.0015f);
    b.Tube(0.0f, ax, -0.152f, -0.140f, 0.0175f, 0.0175f, WeaponMat::Rubber, WeaponPiece::Body, 24, 0.002f);
    b.CutTube(0.0f, ax, -0.1525f, -0.149f, 0.0142f, WeaponMat::Rubber);  // the eyepiece lens 3 mm in
    b.Tube(0.0f, ax, -0.1494f, -0.1488f, 0.0143f, 0.0143f, WeaponMat::Glass, WeaponPiece::Body, 24);
    b.Tube(0.0f, ax, -0.140f, -0.080f, 0.0175f, 0.0125f, WeaponMat::Steel, WeaponPiece::Body, 24);
    b.Tube(0.0f, ax, -0.080f, 0.100f, 0.0125f, 0.0125f, WeaponMat::Steel, WeaponPiece::Body, 24);
    b.Tube(0.0f, ax, 0.100f, 0.150f, 0.0125f, 0.0210f, WeaponMat::Steel, WeaponPiece::Body, 24);
    b.Tube(0.0f, ax, 0.150f, 0.172f, 0.0210f, 0.0210f, WeaponMat::Steel, WeaponPiece::Body, 24, 0.002f);
    b.CutTube(0.0f, ax, 0.169f, 0.1725f, 0.0182f, WeaponMat::Steel);  // and the objective's
    b.Tube(0.0f, ax, 0.1688f, 0.1694f, 0.0183f, 0.0183f, WeaponMat::Glass, WeaponPiece::Body, 24);
    b.Box(-0.001f, 0.021f, ax + 0.010f, ax + 0.029f, 0.0f, 0.0110f, WeaponMat::Steel, WeaponPiece::Body, 0.002f);
    b.Box(-0.001f, 0.021f, ax - 0.011f, ax + 0.011f, -0.019f, 0.0070f, WeaponMat::Steel, WeaponPiece::Body, 0.002f);
    BoxMagazine(b, -0.028f, -0.005f, -0.079f, 0.022f, 0.0115f, 0.0f, WeaponMat::Steel, WeaponMat::Brass);
    // Folded bipod under the handguard.
    b.Box(0.288f, 0.312f, -0.022f, -0.010f, 0.0f, 0.012f, WeaponMat::Steel, WeaponPiece::Body, 0.0015f);
    for (float x : {0.009f, -0.009f}) b.Tube(x, -0.018f, 0.150f, 0.292f, 0.0045f, 0.0045f, WeaponMat::Steel, WeaponPiece::Body, 12, 0.001f);
    // Precision stock with a cheek rest.
    b.Block({{-0.205f, 0.048f}, {-0.240f, 0.050f}, {-0.255f, 0.070f}, {-0.360f, 0.070f}, {-0.375f, 0.062f}, {-0.404f, 0.062f}, {-0.404f, -0.066f}, {-0.388f, -0.066f}, {-0.340f, -0.050f},
             {-0.300f, -0.030f}, {-0.235f, -0.014f}, {-0.205f, -0.006f}},
            0.0f, 0.018f, WeaponMat::Tan, WeaponPiece::Body, 0.005f);
    ButtPad(b, -0.002f, 0.064f, 0.0185f);
    m.parts = {kRifleGrip, {{0.0f, 0.02f, -0.05f}, {0.020f, 0.034f, 0.16f}}, guard, {{0.0f, -0.042f, -0.028f}, {0.0115f, 0.037f, 0.022f}}, {{0.0f, 0.0f, -0.305f}, {0.018f, 0.068f, 0.10f}}};
    m.reload = RifleReload();
    return m;
}

// The box the body collides as when it lies free: round all it is made of, centred on its origin.
void FitShape(ModelData& m) {
    glm::vec3 lo(1e9f), hi(-1e9f);
    for (const WeaponShape& s : m.look.shapes) {
        if (s.cut || (s.piece == WeaponPiece::Magazine && m.def.weapon.kind == WeaponKind::Pistol)) continue;
        if (s.kind == WeaponShape::Block) {
            for (const V2& p : s.outline) {
                lo = glm::min(lo, glm::vec3(s.x - s.halfWidth, p.y, p.x));
                hi = glm::max(hi, glm::vec3(s.x + s.halfWidth, p.y, p.x));
            }
        } else {
            const float r = std::max(s.r0, s.r1);
            lo            = glm::min(lo, glm::vec3(s.axis.x - r, s.axis.y - r, s.z0));
            hi            = glm::max(hi, glm::vec3(s.axis.x + r, s.axis.y + r, s.z1));
        }
    }
    m.def.shape.type = ShapeDesc::Box;
    m.def.shape.half = glm::max(glm::max(glm::abs(lo), glm::abs(hi)), glm::vec3(0.012f));
}

const std::vector<ModelData>& Data() {
    static const std::vector<ModelData> all = [] {
        std::vector<ModelData> v(static_cast<size_t>(WeaponModel::Count));
        v[static_cast<size_t>(WeaponModel::Pistol)]        = MakePistol();
        v[static_cast<size_t>(WeaponModel::HeavyPistol)]   = MakeHeavyPistol();
        v[static_cast<size_t>(WeaponModel::MachinePistol)] = MakeMachinePistol();
        v[static_cast<size_t>(WeaponModel::Smg)]           = MakeSmg();
        v[static_cast<size_t>(WeaponModel::Rifle)]         = MakeRifle();
        v[static_cast<size_t>(WeaponModel::Shotgun)]       = MakeShotgun();
        v[static_cast<size_t>(WeaponModel::Marksman)]      = MakeMarksman();
        v[static_cast<size_t>(WeaponModel::GrenadeLauncher)] = MakeGrenadeLauncher();
        v[static_cast<size_t>(WeaponModel::PropGun)]         = MakePropGun();
        for (auto& m : v) {
            if (m.def.weapon.model != WeaponModel::None) FitShape(m);
        }
        return v;
    }();
    return all;
}

const ModelData& Of(WeaponModel model) {
    const auto& all = Data();
    const size_t i  = static_cast<size_t>(model);
    return i < all.size() && all[i].def.weapon.model != WeaponModel::None ? all[i] : all[static_cast<size_t>(WeaponModel::Pistol)];
}

}  // namespace

namespace Weapons {
const WeaponLook&     Look(WeaponModel model) { return Of(model).look; }
const ReloadTimeline& Reload(WeaponModel model) { return Of(model).reload; }
const char*           Name(WeaponModel model) {
    switch (model) {
        case WeaponModel::Pistol: return "Pistola";
        case WeaponModel::HeavyPistol: return "Pistola pesada";
        case WeaponModel::MachinePistol: return "Pistola automática";
        case WeaponModel::Smg: return "Submetralhadora";
        case WeaponModel::Rifle: return "Fuzil";
        case WeaponModel::Shotgun: return "Escopeta";
        case WeaponModel::Marksman: return "Fuzil de precisão";
        case WeaponModel::GrenadeLauncher: return "Lança-granadas";
        case WeaponModel::PropGun: return "Lança-objetos";
        default: return "Nenhuma";
    }
}
const char* Id(WeaponModel model) {
    switch (model) {
        case WeaponModel::Pistol: return "pistol";
        case WeaponModel::HeavyPistol: return "heavy_pistol";
        case WeaponModel::MachinePistol: return "machine_pistol";
        case WeaponModel::Smg: return "smg";
        case WeaponModel::Rifle: return "rifle";
        case WeaponModel::Shotgun: return "shotgun";
        case WeaponModel::Marksman: return "marksman";
        case WeaponModel::GrenadeLauncher: return "grenade_launcher";
        case WeaponModel::PropGun: return "prop_gun";
        default: return "none";
    }
}
WeaponModel FromId(const std::string& id) {
    for (WeaponModel m : All()) {
        if (id == Id(m)) return m;
    }
    return WeaponModel::None;
}
std::vector<WeaponModel> All() {
    return {WeaponModel::Pistol, WeaponModel::HeavyPistol, WeaponModel::MachinePistol, WeaponModel::Smg, WeaponModel::Rifle, WeaponModel::Shotgun, WeaponModel::Marksman, WeaponModel::GrenadeLauncher, WeaponModel::PropGun};
}

namespace {
// The shapes array, numbers printed the same way on every machine ("%.6g": 1 um at most).
std::string ShapesJson(WeaponModel model) {
    std::string out = "[";
    char        num[32];
    auto        f = [&](float v) {
        std::snprintf(num, sizeof num, "%.6g", static_cast<double>(v));
        return std::string(num);
    };
    bool first = true;
    for (const WeaponShape& s : Look(model).shapes) {
        out += first ? "\n {" : ",\n {";
        first = false;
        out += std::string("\"kind\": \"") + (s.kind == WeaponShape::Block ? "block" : "tube") + "\"";
        out += ", \"piece\": " + std::to_string(static_cast<int>(s.piece)) + ", \"mat\": " + std::to_string(static_cast<int>(s.mat));
        out += std::string(", \"cut\": ") + (s.cut ? "true" : "false") + ", \"chamfer\": " + f(s.chamfer);
        if (s.kind == WeaponShape::Block) {
            out += ", \"x\": " + f(s.x) + ", \"hw\": " + f(s.halfWidth) + ", \"outline\": [";
            for (size_t i = 0; i < s.outline.size(); ++i) out += (i ? ", [" : "[") + f(s.outline[i].x) + ", " + f(s.outline[i].y) + "]";
            out += "]";
        } else {
            out += ", \"axis\": [" + f(s.axis.x) + ", " + f(s.axis.y) + "], \"z0\": " + f(s.z0) + ", \"z1\": " + f(s.z1) + ", \"r0\": " + f(s.r0) + ", \"r1\": " + f(s.r1);
            out += ", \"segments\": " + std::to_string(s.segments);
        }
        out += "}";
    }
    return out + "\n]";
}
}  // namespace

uint32_t RecipeHash(WeaponModel model) {
    uint32_t h = 2166136261u;  // FNV-1a
    for (unsigned char c : ShapesJson(model)) h = (h ^ c) * 16777619u;
    return h;
}

std::string Recipe(WeaponModel model) {
    return std::string("{\"id\": \"") + Id(model) + "\", \"hash\": " + std::to_string(RecipeHash(model)) + ", \"shapes\": " + ShapesJson(model) + "}\n";
}
}  // namespace Weapons

namespace PropLibrary {
PropDef Weapon(WeaponModel model) { return Of(model).def; }
const std::vector<WeaponPart>& Parts(WeaponModel model) { return Of(model).parts; }
const std::vector<WeaponPart>& Parts(WeaponKind kind) {
    static const std::vector<WeaponPart> none;
    return kind == WeaponKind::Rifle ? Parts(WeaponModel::Rifle) : kind == WeaponKind::Pistol ? Parts(WeaponModel::Pistol) : none;
}
}  // namespace PropLibrary

}  // namespace loco
