#include "world/Sound.h"
#include "world/EngineSynth.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <initializer_list>
#include <string>

#include "physics/PhysicsWorld.h"
#include "sim/Simulation.h"
#include "world/Islands.h"
#include "world/Level.h"
#include "world/TerrainPaint.h"

namespace loco {

namespace {

// Which recordings, how loud a thing it is (m at full level), its level, how much its pitch varies.
// (The folders are filled by scripts/sounds.ps1 from the packs the recordings came in: which file
// went where, and why those, is said there and in the README.)
const CueInfo kInfo[static_cast<int>(Cue::Count)] = {
    {"passos/tenis_concreto/step_walk", 1.6f, 0.50f, 0.05f},      // StepWalk
    {"passos/tenis_concreto/step_run", 2.0f, 0.62f, 0.05f},       // StepRun
    {"passos/tenis_concreto/step_strafe", 1.6f, 0.50f, 0.05f},    // StepStrafe
    {"passos/tenis_concreto/step_back", 1.6f, 0.48f, 0.05f},      // StepBack
    {"passos/tenis_concreto/step_run_back", 2.0f, 0.58f, 0.05f},  // StepRunBack
    {"passos/tenis_concreto/scuff", 1.5f, 0.40f, 0.08f},          // Scuff
    {"passos/tenis_concreto/pivot", 1.5f, 0.40f, 0.08f},          // Pivot
    {"passos/tenis_concreto/jump", 1.8f, 0.55f, 0.05f},           // Jump
    {"passos/tenis_concreto/land", 2.4f, 0.75f, 0.05f},           // Land
    {"corpo/hand", 1.5f, 0.50f, 0.06f},           // HandPlant
    {"corpo/body_fall", 2.6f, 0.80f, 0.06f},      // BodyFall
    {"corpo/cloth", 1.0f, 0.22f, 0.08f},          // Cloth
    {"armas/lyra/shot_pistol", 26.0f, 1.00f, 0.03f},   // ShotPistol
    {"armas/lyra/shot_rifle", 34.0f, 1.00f, 0.03f},    // ShotRifle
    {"armas/lyra/shot_shotgun", 34.0f, 1.00f, 0.03f},  // ShotShotgun
    {"armas/lyra/tail_pistol", 30.0f, 0.55f, 0.03f},   // TailPistol
    {"armas/lyra/tail_rifle", 40.0f, 0.60f, 0.03f},    // TailRifle
    {"armas/lyra/tail_shotgun", 40.0f, 0.60f, 0.03f},  // TailShotgun
    {"armas/lyra/tail_far", 90.0f, 0.70f, 0.04f},      // TailFar
    {"armas/lyra/mech_pistol", 1.5f, 0.35f, 0.04f},    // MechPistol
    {"armas/lyra/mech_rifle", 1.5f, 0.35f, 0.04f},     // MechRifle
    {"armas/lyra/mech_shotgun", 1.5f, 0.40f, 0.04f},   // MechShotgun
    {"armas/lyra/launcher", 14.0f, 0.90f, 0.03f},      // LauncherThump
    {"armas/lyra/dry_fire", 1.5f, 0.55f, 0.03f},       // DryFire
    {"armas/lyra/clip_out", 1.5f, 0.55f, 0.03f},       // ClipOut
    {"armas/lyra/clip_in", 1.5f, 0.60f, 0.03f},        // ClipIn
    {"armas/lyra/slide", 1.5f, 0.60f, 0.03f},          // SlideRack
    {"armas/lyra/draw", 1.3f, 0.35f, 0.06f},           // Draw
    {"impactos/impact_wall", 5.0f, 0.75f, 0.08f},    // ImpactWall
    {"impactos/impact_debris", 3.0f, 0.45f, 0.10f},  // ImpactDebris
    {"impactos/impact_glass", 6.0f, 0.80f, 0.06f},   // ImpactGlass
    {"impactos/glass_debris", 4.0f, 0.55f, 0.08f},   // GlassDebris
    {"impactos/impact_body", 3.5f, 0.70f, 0.08f},    // ImpactBody
    {"impactos/impact_head", 3.5f, 0.70f, 0.06f},    // ImpactHead
    {"impactos/impact_thud", 4.0f, 0.70f, 0.10f},    // ImpactThud
    {"impactos/whiz", 2.0f, 0.85f, 0.08f},           // Whiz
    {"impactos/whiz_far", 3.0f, 0.55f, 0.08f},       // WhizFar
    {"explosoes/boom", 70.0f, 1.00f, 0.04f},          // Boom
    {"explosoes/blast_noise", 60.0f, 0.85f, 0.04f},   // BlastNoise
    {"explosoes/blast_body", 60.0f, 0.75f, 0.04f},    // BlastBody
    {"explosoes/blast_far", 160.0f, 0.90f, 0.05f},    // BlastFar
    {"explosoes/shrapnel", 5.0f, 0.45f, 0.12f},       // Shrapnel
    {"explosoes/grenade_bounce", 4.0f, 0.60f, 0.06f}, // GrenadeBounce
    {"", 18.0f, 1.00f, 0.08f},              // CarCrash (made)
    {"", 16.0f, 1.00f, 0.08f},              // SplashBig (made)
    {"", 6.0f, 0.75f, 0.12f},               // SplashSmall (made)
    {"", 3.0f, 0.55f, 0.15f},               // BulletPlip (made)
    {"", 2.0f, 0.50f, 0.10f},               // Wade (made)
    {"", 2.0f, 0.45f, 0.15f},               // Bubbles (made)
};

// The surface pack (assets/sounds/passos/<surface>/footstep_<kind>_NN.wav): which of its kinds are
// steps and which scrapes on each ground, and its level against the concrete set. The levels are
// from the files' measured loudness (RMS: grit 1750 to metal 3700, against about 2500 for the
// concrete set): quiet recordings up, loud ones down, so a step is a step whatever it is on. (Its
// files longer than 0.9 s, a squelch with a long tail, and shorter than 0.08 s, a cut-off
// fragment, are left out when they are loaded: app/Audio.cpp.)
const GroundInfo kGround[kGrounds] = {
    {"concrete", "", "", 1.0f},
    {"asphalt", "passos/concreto_asfalto_pedra/footstep_asphalt_step", "passos/concreto_asfalto_pedra/footstep_asphalt_scuff", 1.3f},
    {"tile", "passos/concreto_asfalto_pedra/footstep_tile_step", "passos/concreto_asfalto_pedra/footstep_concrete_scuff", 1.0f},
    // (Wood: the fourteen hollow steps the user chose, 2026-12-10; loud recordings (RMS 5100), so
    // turned down to where the old set was.)
    {"wood", "passos/madeira/footstep_wood_hollow_step", "passos/madeira/footstep_wood_creak_scuff", 0.6f, true},
    {"metal", "passos/metal/footstep_metal_step;passos/metal/footstep_metal_hollow_step", "passos/metal/footstep_metal_grate_scuff;passos/metal/footstep_metal_hollow_scuff", 0.8f},
    {"grass", "passos/grama_e_folhagem/footstep_foliage_step", "passos/grama_e_folhagem/footstep_foliage_scuff", 0.9f},
    {"dirt", "passos/terra_e_barro/footstep_grit_walk", "passos/areia/footstep_sand_scuff", 1.3f},
    {"mud", "passos/terra_e_barro/footstep_mud_step", "passos/terra_e_barro/footstep_mud_scuff", 1.2f},
    // (Gravel: the user's nineteen steps, nine shallow and ten deep, two of them under 0.08 s,
    // 2026-12-10; the three deep scrapes for a stop or a turn.)
    {"gravel", "passos/cascalho/footstep_gravel_step;passos/cascalho/footstep_gravel_deep_step", "passos/cascalho/footstep_gravel_deep_scuff", 0.85f, true},
    // (Sand: the seven compact steps the user chose, 2026-12-10, three of them crunches of 40 to 80 ms.)
    {"sand", "passos/areia/footstep_sand_compact_step", "passos/areia/footstep_sand_scuff", 0.85f, true},
    {"carpet", "passos/carpete_e_tecido/footstep_carpet_step;passos/carpete_e_tecido/footstep_soft_walk", "passos/carpete_e_tecido/footstep_carpet_scuff", 0.8f},
    {"puddle", "passos/agua_e_poca/footstep_wet_walk;passos/agua_e_poca/footstep_water_step", "passos/agua_e_poca/footstep_water_scuff", 1.2f},
    // (The pack has only crunches of a shoe in snow, kept with the sand: steps and scrapes alike.)
    {"snow", "passos/areia/footstep_snow_crunch_scuff", "passos/areia/footstep_snow_crunch_scuff", 1.0f},
    // (Dry leaves: the five the user chose, 2026-12-10, quiet ones (RMS 1750); scrapes the grass's.)
    {"leaves", "passos/madeira/footstep_leaves_step", "passos/grama_e_folhagem/footstep_foliage_scuff", 1.4f, true},
};

// The 26 ways out of a point: towards the faces, edges and corners of a cube round it.
struct Ways {
    glm::vec3 d[26];
    Ways() {
        int n = 0;
        for (int x = -1; x <= 1; ++x)
            for (int y = -1; y <= 1; ++y)
                for (int z = -1; z <= 1; ++z)
                    if (x || y || z) d[n++] = glm::normalize(glm::vec3(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)));
    }
};
const Ways& AllWays() {
    static const Ways w;
    return w;
}
constexpr float kReach = 60.0f;  // m a ray looks for a wall
constexpr float kFar   = 25.0f;  // m: a way that runs this far is open air (what a shot echoes in)
// What a wall takes of the sound that meets it (plaster, brick, a few furnishings): the share not
// sent back. Bare concrete is some 0.05, a furnished room on average 0.2 to 0.3.
constexpr float kWall = 0.2f;

}  // namespace

const CueInfo& Info(Cue cue) { return kInfo[static_cast<int>(cue)]; }

const GroundInfo& Info(Ground ground) { return kGround[std::min(static_cast<int>(ground), kGrounds - 1)]; }

bool IsFootCue(Cue cue) { return cue <= Cue::StepRunBack || cue == Cue::Scuff || cue == Cue::Pivot || cue == Cue::Jump || cue == Cue::Land; }

Ground GroundOf(Surface surface) {
    switch (surface) {
        case Surface::Metal: return Ground::Metal;
        case Surface::Wood:
        case Surface::Grain: return Ground::Wood;  // (wood showing its grain)
        case Surface::Fabric: return Ground::Carpet;
        case Surface::Asphalt: return Ground::Asphalt;
        case Surface::Grass: return Ground::Grass;
        case Surface::Water: return Ground::Puddle;
        // The floor, concrete, paint, plaster, cast, brick, rubber; and stone tiles and slabs, which
        // only the test level has (its apartment, the PBR lab): the user wants the concrete set
        // there (2026-12-10).
        default: return Ground::Concrete;
    }
}

Ground GroundOfRole(const char* role) {
    std::string r = role ? role : "";
    for (char& ch : r) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    auto has = [&](std::initializer_list<const char*> words) {
        for (const char* w : words)
            if (r.find(w) != std::string::npos) return true;
        return false;
    };
    // (In this order: "mud_rocks" is mud, "trail_rocks" and "river_rock" gravel, "dirt_road" dirt,
    // "mossy_rock" rock, "forest_soil" soil, "mud_leaves" mud, "leafy_grass" grass, "forest_litter"
    // leaves.)
    if (has({"puddle", "water"})) return Ground::Puddle;
    if (has({"snow", "ice"})) return Ground::Snow;
    if (has({"mud"})) return Ground::Mud;
    if (has({"gravel", "_rocks", "pebble", "rubble", "river_rock"})) return Ground::Gravel;
    if (has({"sand", "beach", "seabed"})) return Ground::Sand;
    if (has({"trail", "soil", "dirt", "earth", "path"})) return Ground::Dirt;
    if (has({"rock", "stone", "cliff", "boulder", "concrete", "sidewalk", "pavement"})) return Ground::Concrete;
    if (has({"asphalt", "road"})) return Ground::Asphalt;
    if (has({"tile"})) return Ground::Tile;
    if (has({"wood", "plank"})) return Ground::Wood;
    if (has({"leaves", "litter", "forest"})) return Ground::Leaves;
    if (has({"grass", "leaf", "moss", "meadow"})) return Ground::Grass;
    return Ground::Dirt;
}

float TailIn(const Acoustics& at) { return Saturate((at.open - 0.15f) / 0.45f); }
// Through a wall: some 11 dB down, and dull. (A wall passes the low end and takes the top.)
float OccludedGain(float occluded) { return Lerp(1.0f, 0.28f, Saturate(occluded)); }
float OccludedCutoff(float occluded) { return occluded <= 0.01f ? 0.0f : Lerp(6000.0f, 650.0f, Saturate(occluded)); }

Acoustics SoundDirector::Space(Simulation& sim, const glm::vec3& at) {
    Acoustics a;
    int       hits = 0, up = 0, upHits = 0, wide = 0, level = 0;  // (not `far`: a Windows macro)
    float     sum = 0.0f, cube = 0.0f, nearest = kReach;
    for (const glm::vec3& d : AllWays().d) {
        RayHit      hit;
        const bool  got  = sim.Physics().Raycast(at, at + d * kReach, hit, Layer::Static);
        const float dist = got ? glm::distance(hit.point, at) : kReach;
        if (d.y > 0.5f) {
            ++up;
            upHits += got ? 1 : 0;
        }
        if (got) {
            ++hits;
            sum += dist, cube += dist * dist * dist;
            nearest = std::min(nearest, dist);
        }
        // (Open is counted level and upwards: the ground is under everyone, in or out.)
        if (d.y > -0.1f) {
            ++level;
            if (!got || dist >= kFar) ++wide;
        }
    }
    const float n = static_cast<float>(std::size(AllWays().d));
    a.closed      = static_cast<float>(hits) / n;
    a.roof        = up > 0 ? static_cast<float>(upHits) / static_cast<float>(up) : 0.0f;
    a.open        = level > 0 ? static_cast<float>(wide) / static_cast<float>(level) : 0.0f;
    // The mean free way between walls (Sabine's l = 4 V / S) is longer than the mean distance to
    // them from one point in the room: 1.1 times from the middle of a box, 1.5 from anywhere in it
    // on average. (From r^3 over r^2 instead, one ray out of a door into a hall made a closet a
    // concert hall.)
    a.size        = hits > 0 ? 1.3f * sum / static_cast<float>(hits) : kReach;
    // The ways out with nothing in them take all of the sound that goes that way: openings are
    // perfect absorbers (a room with its windows open, a yard, the street).
    const float absorb = kWall + (1.0f - kWall) * (1.0f - a.closed);
    // Sabine: T60 = 0.161 V / (S a). With the mean free way between walls l = 4 V / S, that is
    // 0.04 l / a.
    a.decay = std::clamp(0.04f * a.size / absorb, 0.1f, 8.0f);
    // The reverberant level against the sound itself a metre off: 4 / R against 1 / (4 pi), R the
    // room constant S a / (1 - a). (V from the distances to the walls, S from V and l.)
    if (hits > 0 && absorb < 0.98f) {
        const float V = 4.18879f * cube / static_cast<float>(hits);
        const float S = 4.0f * V / std::max(a.size, 0.3f);
        const float R = S * absorb / (1.0f - absorb);
        // (Half open, the reverberation is weaker still than the openings alone make it: what is
        // left is a scatter off the nearest walls, not a field.)
        a.wet = Saturate(0.8f * std::sqrt(4.0f * kPi / std::max(R, 1e-3f))) * a.closed * a.closed;
    }
    a.early = std::clamp(2.0f * nearest / 343.0f, 0.0f, 0.3f);
    return a;
}

Ground SoundDirector::GroundUnder(Simulation& sim, const glm::vec3& at) {
    // Water over the ground at the foot: a puddle (deeper, the legs wade: Step says that).
    if (sim.WaterDepth(at) > 0.01f) return Ground::Puddle;
    RayHit hit;
    if (!sim.Physics().Raycast(at + kUp * 0.4f, at - kUp * 0.6f, hit, Layer::Static | Layer::Walkway | Layer::Prop | Layer::Vehicle | Layer::Debris) || !hit.hit) return Ground::Concrete;
    if (hit.tag.kind == BodyKind::Prop) return Ground::Wood;  // (crates, pallets, boards)
    if (hit.tag.kind == BodyKind::Vehicle || hit.tag.kind == BodyKind::VehiclePart || hit.tag.kind == BodyKind::Debris) return Ground::Metal;
    const Level& L = sim.GetLevel();
    for (const LevelBox& b : L.boxes)
        if (b.body == hit.body) return GroundOf(b.surface);
    Ground g = Ground::Concrete;  // a scene's own meshes, the rest
    GroundOfTerrain(L, hit.point, g);
    return g;
}

bool GroundOfTerrain(const Level& L, const glm::vec3& at, Ground& out) {
    auto        is = [&](Ground g) { return out = g, true; };
    const float x = at.x, z = at.z;
    for (const LevelHeightfield& f : L.fields) {
        if (!f.Covers(x, z) || std::abs(f.Height(x, z) - at.y) > 0.2f) continue;
        if (f.look == "terrain") {
            // The layer that most of the ground is there (none painted: grass).
            if (f.layers.empty()) return is(Ground::Grass);
            const auto w   = TerrainWeights(f, x, z);
            int        top = 0;
            for (int k = 1; k < static_cast<int>(f.layers.size()) && k < LevelHeightfield::kLayers; ++k)
                if (w[static_cast<size_t>(k)] > w[static_cast<size_t>(top)]) top = k;
            return is(GroundOfRole(f.layers[static_cast<size_t>(top)].role.c_str()));
        }
        if (f.look == "forest") {
            // Its paint: R the trail, G the clearing's grass, B mud, A rocky ground; none, the
            // forest floor's leaves.
            if (!f.paint || f.paintSize <= 0) return is(Ground::Leaves);
            const float w  = static_cast<float>(f.columns - 1) * f.spacing, d = static_cast<float>(f.rows - 1) * f.spacing;
            const int   tx = std::clamp(static_cast<int>((x - f.corner.x) / w * static_cast<float>(f.paintSize)), 0, f.paintSize - 1);
            const int   tz = std::clamp(static_cast<int>((z - f.corner.y) / d * static_cast<float>(f.paintSize)), 0, f.paintSize - 1);
            const uint8_t* px = &(*f.paint)[(static_cast<size_t>(tz) * static_cast<size_t>(f.paintSize) + static_cast<size_t>(tx)) * 4];
            const int      ch = static_cast<int>(std::max_element(px, px + 4) - px);
            if (px[ch] < 100) return is(Ground::Leaves);
            static const Ground kByChannel[4] = {Ground::Dirt, Ground::Grass, Ground::Mud, Ground::Gravel};
            return is(kByChannel[ch]);
        }
        return is(Ground::Sand);  // the water lab's beach
    }
    if (L.islands && std::abs(L.islands->Height(x, z) - at.y) < 0.3f) {
        // An island: the road, the beach (under 1.2 m), a mangrove's mud, grass.
        if (L.islands->RoadDistance(x, z) < 4.0f) return is(Ground::Asphalt);
        IslandKind kind = IslandKind::Main;
        L.islands->LandMetres(x, z, &kind);
        if (kind == IslandKind::Mangrove) return is(Ground::Mud);
        return is(at.y < 1.2f ? Ground::Sand : Ground::Grass);
    }
    return false;  // a scene's own meshes, the rest
}

float SoundDirector::Occlusion(Simulation& sim, const glm::vec3& from, const glm::vec3& ear) {
    auto clear = [&](const glm::vec3& a, const glm::vec3& b) {
        RayHit h;
        return !sim.Physics().Raycast(a, b, h, Layer::Static);
    };
    // (From a little above where it is: a step is on the floor, a ray along it could graze it.)
    const glm::vec3 src = from + kUp * 0.3f;
    if (glm::distance(src, ear) < 1.0f || clear(src, ear)) return 0.0f;
    // A way round: past the edge of what is between, near the ear or near the sound (a metre or so
    // to either side, or over the top). Sound bends round an edge and loses less than through it.
    const glm::vec3 along = SafeNormalize(ear - src, kFwd);
    const glm::vec3 side  = SafeNormalize(glm::cross(along, kUp), glm::vec3(1.0f, 0.0f, 0.0f));
    int             ways  = 0;
    for (const glm::vec3& off : {side * 1.2f, -side * 1.2f, kUp * 1.1f}) {
        for (const glm::vec3& p : {ear + off, src + off}) {
            if (clear(src, p) && clear(p, ear)) {
                ++ways;
                break;
            }
        }
    }
    return ways >= 2 ? 0.35f : ways == 1 ? 0.6f : 1.0f;
}

const Acoustics& SoundDirector::SpaceAt(Simulation& sim, const glm::vec3& at) {
    auto cell = [](float v) { return static_cast<int64_t>(std::floor(v / 2.0f)) + (1 << 20); };
    const int64_t key = (cell(at.x) << 42) ^ (cell(at.y) << 21) ^ cell(at.z);
    auto          it  = spaces_.find(key);
    if (it == spaces_.end()) it = spaces_.emplace(key, Space(sim, glm::floor(at / 2.0f) * 2.0f + glm::vec3(1.0f, 1.2f, 1.0f))).first;
    return it->second;
}

Heard Hear(float dist, float ref) {
    Heard h;
    dist = std::max(dist, 0.0f);
    // Full within its own distance, then as one over the distance; and gone altogether a long way
    // out (thirty times that distance), so that nothing is played that nobody could hear.
    h.gain = dist <= ref ? 1.0f : ref / dist;
    const float out = ref * 30.0f;
    h.gain *= Saturate((out - dist) / (out * 0.3f));
    // The air takes the top of it: nothing lost near, a dull thump by a few hundred metres.
    h.cutoff = dist < 6.0f ? 0.0f : std::clamp(20000.0f / (1.0f + (dist - 6.0f) / 28.0f), 700.0f, 20000.0f);
    h.delay  = dist / 343.0f;
    return h;
}

float SoundDirector::Rand() {
    seed_ ^= seed_ << 13;
    seed_ ^= seed_ >> 17;
    seed_ ^= seed_ << 5;
    return static_cast<float>(seed_ & 0xffffffu) / 16777216.0f;
}

void SoundDirector::Reset() {
    bodies_.clear();
    crashSeen_.clear();
    spaces_.clear();
    roomKnown_ = false;
    tick_ = 0;
    steps = shots = impacts = whizzes = blasts = landings = falls = handling = 0;
    splashes = wades = bubbles = 0;
    for (int& n : stepsOn) n = 0;
}

void SoundDirector::Step(Simulation& sim, const glm::vec3& ear, float dt, std::vector<Sound>& out, std::vector<EngineSound>* engines) {
    ++tick_;
    const auto& people = sim.Characters();
    if (bodies_.size() != people.size()) bodies_.assign(people.size(), Body{});
    // The listener's space, ten times a second, eased from one place to the next (through a door
    // the room's ring comes up over a fraction of a second, as it does).
    if (!roomKnown_ || tick_ % 6 == 0) {
        const Acoustics now = Space(sim, ear);
        if (!roomKnown_) {
            room_      = now;
            roomKnown_ = true;
        } else {
            const float k = Damp(5.0f, dt * 6.0f);
            room_.closed += (now.closed - room_.closed) * k, room_.roof += (now.roof - room_.roof) * k, room_.open += (now.open - room_.open) * k;
            room_.size += (now.size - room_.size) * k, room_.decay += (now.decay - room_.decay) * k, room_.wet += (now.wet - room_.wet) * k;
            room_.early += (now.early - room_.early) * k;
        }
    }
    auto say = [&](Cue cue, const glm::vec3& at, float gain, int who, float pitch = 1.0f, float delay = 0.0f, Ground ground = Ground::Concrete) {
        // (Nothing nobody could hear.)
        if (Hear(glm::distance(at, ear), Info(cue).ref).gain * gain < 0.004f) return;
        out.push_back({cue, at, gain, pitch, delay, who, Occlusion(sim, at, ear), ground});
    };

    // ---- feet, hands, bodies --------------------------------------------------------------------
    for (size_t i = 0; i < people.size(); ++i) {
        const Character& c = *people[i];
        Body&            b = bodies_[i];
        const int        who = static_cast<int>(i);
        const BodyState  state = c.State();
        const glm::vec3  feet  = c.Position();
        const glm::vec3  vel   = Flatten(c.Velocity());
        const float      speed = glm::length(vel);
        b.since[0] += dt, b.since[1] += dt;
        b.scuffIn -= dt;
        // What the feet are on: looked up once a foot cue needs it, at most once a step.
        bool   groundKnown = false;
        Ground ground      = Ground::Concrete;
        auto   under       = [&] {
            if (!groundKnown) ground = GroundUnder(sim, feet), groundKnown = true;
            return ground;
        };
        auto foot = [&](Cue cue, float gain) { say(cue, feet, gain, who, 1.0f, 0.0f, under()); };
        if (state == BodyState::Locomotion || state == BodyState::Land) {
            // A foot coming down: heard as its heel strikes. The clip's contact flag says a foot is
            // down only once the ankle is still, the whole sole on the ground (user, 2026-12-10: the
            // steps sounded late). Measured 2026-12-11 on the default set: walking, the heel comes
            // within 1 cm of the floor 170 to 200 ms before the flag; running, the flag comes with
            // the heel, so a run's steps keep the flag's timing. The strike:
            // the ankle, coming down, stopped by the ground (its fall cut to a quarter in a tick)
            // within 4 cm of where it rests when planted. Missed (a shuffle, a foot set down
            // softly), the flag still gives the step.
            const auto& db = c.Debug();
            for (int s = 0; s < 2; ++s) {
                const bool  on   = db.contact[s] > (b.down[s] ? 0.35f : 0.65f);
                const int   bone = c.Skel().Map().foot[s];
                const float h    = bone >= 0 ? c.BoneWorld(bone).pos.y - feet.y : -1.0f;
                const float fall = b.ankle[s] >= 0.0f && h >= 0.0f && dt > 0.0f ? (b.ankle[s] - h) / dt : 0.0f;  // m/s down
                b.ankle[s]       = h;
                if (on && b.down[s] && h >= 0.0f) b.rest[s] = b.rest[s] < 0.0f ? h : b.rest[s] + 0.1f * (h - b.rest[s]);
                if (!b.heard[s]) b.drop[s] = std::max(b.drop[s], fall);
                // Lifted: off the ground by the flag (the toe leaving it), or back up 5 cm without
                // the flag ever saying it was down.
                if (b.heard[s] && !on && (b.down[s] || h > b.low[s] + 0.05f)) b.heard[s] = false, b.drop[s] = 0.0f, b.atStrike[s] = false;
                if (b.heard[s]) b.low[s] = std::min(b.low[s], h);
                const bool strike = !b.heard[s] && h >= 0.0f && b.rest[s] >= 0.0f && b.drop[s] > 0.2f && fall < 0.25f * b.drop[s] && h < b.rest[s] + 0.04f;
                const bool flag   = on && !b.down[s];
                if (flag && b.atStrike[s]) strikeLead += b.since[s], ++strikeLeads, b.atStrike[s] = false;
                if ((strike || flag) && !b.heard[s]) {
                    b.heard[s] = true, b.low[s] = h, b.atStrike[s] = strike && !flag;
                } else {
                    b.down[s] = on;
                    continue;
                }
                if (b.since[s] > 0.16f && speed > 0.35f && state == BodyState::Locomotion) {
                    const float along = glm::dot(vel, c.Forward()) / std::max(speed, 0.01f);
                    const bool  fast  = speed > 3.6f;
                    Cue         cue   = fast ? Cue::StepRun : Cue::StepWalk;
                    if (along < -0.35f) cue = fast ? Cue::StepRunBack : Cue::StepBack;
                    else if (std::abs(along) < 0.6f) cue = Cue::StepStrafe;
                    const float level = std::clamp(0.42f + 0.11f * speed, 0.3f, 1.0f) * (c.Crouched() ? 0.55f : 1.0f);
                    // In water: the legs pushing through it, and the shoe on the bottom less (not at
                    // all once the water is up to the knees, or the foot is on nothing but water).
                    const float wet = std::max(sim.WaterDepth(feet), 0.0f);
                    if (wet < 0.45f) foot(cue, level * (1.0f - wet / 0.45f));
                    if (wet > 0.06f) {
                        const float in = std::min(wet, 1.0f);
                        say(Cue::Wade, feet + kUp * std::min(wet, 0.6f), std::clamp(0.35f + 0.5f * in + 0.12f * speed, 0.3f, 1.2f), who, 1.15f - 0.4f * in);
                        ++wades;
                    }
                    if (speed > 1.2f) say(Cue::Cloth, feet + kUp * 1.0f, 0.5f + 0.1f * speed, who);
                    b.since[s] = 0.0f;
                    ++steps;
                    ++stepsOn[static_cast<int>(under())];
                    stepsAtStrike += b.atStrike[s] ? 1 : 0;
                } else {
                    b.atStrike[s] = false;
                }
                b.down[s] = on;
            }
            // A hard stop, or a turn on the spot at speed: the shoe scrapes.
            if (state == BodyState::Locomotion && b.scuffIn <= 0.0f) {
                if (b.speedWas > 3.2f && speed < b.speedWas - 2.2f * std::max(dt * 6.0f, 0.1f)) foot(Cue::Scuff, Saturate(b.speedWas / 6.0f)), b.scuffIn = 0.6f;
                else if (speed > 2.5f && std::abs(WrapAngle(YawOf(vel) - b.yawWas)) > 1.1f) foot(Cue::Pivot, 0.8f), b.scuffIn = 0.6f;
            }
        }
        if (speed > 0.5f && tick_ % 12 == 0) b.yawWas = YawOf(vel);
        if (tick_ % 12 == 0) b.speedWas = speed;
        // Off the ground, and back on it.
        const BodyState was = static_cast<BodyState>(b.state);
        if (state == BodyState::JumpStart && was != BodyState::JumpStart) foot(Cue::Jump, 0.9f);
        if (state == BodyState::Air) b.fallSpeed = std::max(b.fallSpeed, -c.Velocity().y);
        if (was == BodyState::Air && (state == BodyState::Land || state == BodyState::Locomotion)) {
            foot(Cue::Land, std::clamp(0.35f + b.fallSpeed / 9.0f, 0.4f, 1.3f));
            ++landings;
        }
        if (state != BodyState::Air) b.fallSpeed = 0.0f;
        // Out of one's depth: the arms and legs keeping the head up stir the water now and then. A
        // head going under lets out a breath of bubbles, and a few more while it stays down.
        if (state != BodyState::Dead) {
            const float deep = sim.WaterDepth(feet);
            if (deep > 1.1f) {
                b.stir -= dt * (0.6f + 0.5f * std::min(speed, 2.0f));
                if (b.stir <= 0.0f) {
                    say(Cue::Wade, feet + kUp * deep, 0.45f + 0.2f * std::min(speed, 2.0f), who, 0.85f + 0.1f * Rand());
                    b.stir = 1.0f + 0.4f * Rand();
                    ++wades;
                }
            }
            const bool under = sim.WaterDepth(c.HeadWorld()) > 0.1f;
            if (under && !b.under) say(Cue::Bubbles, c.HeadWorld(), 1.0f, who), b.bubbleIn = 2.5f, ++bubbles;
            if (under && (b.bubbleIn -= dt) <= 0.0f) say(Cue::Bubbles, c.HeadWorld(), 0.5f, who, 1.1f), b.bubbleIn = 2.0f + 2.0f * Rand(), ++bubbles;
            b.under = under;
        }
        // Hands on a ledge.
        const bool climbing = c.Traversal().active;
        if (climbing && !b.climbing) say(Cue::HandPlant, feet + kUp * 1.2f + c.Forward() * 0.4f, 0.9f, who);
        b.climbing = climbing;
        // Down: the body meets the ground.
        if (state == BodyState::Ragdoll || state == BodyState::Dead) {
            if (was != BodyState::Ragdoll && was != BodyState::Dead) b.landed = false;
            if (!b.landed) {
                const glm::vec3 hips = c.GetRagdoll().BoneWorld(Ragdoll::Pelvis).pos;
                RayHit          hit;
                if (sim.Physics().Raycast(hips, hips - kUp * 0.42f, hit, Layer::Static | Layer::Vehicle | Layer::Prop)) {
                    b.landed = true;
                    say(Cue::BodyFall, hips, 1.0f, who);
                    ++falls;
                }
            }
        } else {
            b.landed = true;
        }
        b.state = static_cast<int>(state);

        // ---- the weapon in its hands: handled ----------------------------------------------------
        const glm::vec3 hands = c.ChestWorld() + c.Forward() * 0.35f;
        if (c.Drawing() && !b.drawing) say(Cue::Draw, hands, 1.0f, who), ++handling;
        b.drawing = c.Drawing();
        if (c.DryFiring() && !b.dry) say(Cue::DryFire, hands, 1.0f, who), ++handling;
        b.dry = c.DryFiring();
        const bool reloading = c.Reloading();
        if (reloading) {
            if (c.ReloadOut() && !b.out) say(Cue::ClipOut, hands, 1.0f, who), ++handling;
            if (c.ReloadIn() && !b.in) say(Cue::ClipIn, hands, 1.0f, who), ++handling;
            if (c.ReloadLocked() && !b.locked) say(Cue::SlideRack, hands, 1.0f, who), ++handling;
            b.out = c.ReloadOut(), b.in = c.ReloadIn(), b.locked = c.ReloadLocked();
        } else {
            b.out = b.in = b.locked = false;
        }
        b.reloading = reloading;
    }

    // ---- what happened this step ------------------------------------------------------------------
    for (const SimEvent& e : sim.Events()) {
        switch (e.type) {
            case SimEvent::Shot: {
                // (A load of shot is one bang, however many pellets.)
                const int who = e.character;
                if (who >= 0 && who < static_cast<int>(bodies_.size())) {
                    if (bodies_[static_cast<size_t>(who)].shotTick == tick_) break;
                    bodies_[static_cast<size_t>(who)].shotTick = tick_;
                }
                WeaponModel model = WeaponModel::Rifle;
                if (const Character* c = who >= 0 ? sim.GetCharacter(who) : nullptr) {
                    const int prop = c->WeaponProp(c->Equipped());
                    if (prop >= 0) model = sim.Props()[static_cast<size_t>(prop)].def.weapon.model;
                }
                const float dist = glm::distance(e.a, ear);
                Cue         shot = Cue::ShotRifle, tail = Cue::TailRifle, mech = Cue::MechRifle;
                float       pitch = 1.0f;
                switch (model) {
                    case WeaponModel::Pistol: shot = Cue::ShotPistol, tail = Cue::TailPistol, mech = Cue::MechPistol; break;
                    case WeaponModel::HeavyPistol: shot = Cue::ShotPistol, tail = Cue::TailPistol, mech = Cue::MechPistol, pitch = 0.88f; break;
                    case WeaponModel::MachinePistol: shot = Cue::ShotPistol, tail = Cue::TailPistol, mech = Cue::MechPistol, pitch = 1.07f; break;
                    case WeaponModel::Smg: pitch = 1.14f; break;
                    case WeaponModel::Marksman: pitch = 0.86f; break;
                    case WeaponModel::Shotgun: shot = Cue::ShotShotgun, tail = Cue::TailShotgun, mech = Cue::MechShotgun; break;
                    default: break;
                }
                if (model == WeaponModel::GrenadeLauncher || model == WeaponModel::PropGun) {
                    say(Cue::LauncherThump, e.a, 1.0f, who);
                    say(Cue::MechShotgun, e.a, 0.8f, who, 1.0f, 0.12f);
                } else {
                    say(shot, e.a, 1.0f, who, pitch);
                    // (From far off the shot has no crack left: what is heard is its rumble.)
                    // The tail is the shot's echo off buildings in the open: none in a room (the room
                    // rings instead, Room()), some in a yard, all of it in the street.
                    say(dist > 55.0f ? Cue::TailFar : tail, e.a, TailIn(SpaceAt(sim, e.a)), who, pitch);
                    say(mech, e.a, 1.0f, who, pitch, 0.03f);
                }
                ++shots;
                // A round that passes the listener close, fired by somebody else.
                if (who != 0) {
                    const glm::vec3 d   = e.b - e.a;
                    const float     len = glm::length(d);
                    if (len > 4.0f) {
                        const float t = glm::dot(ear - e.a, d) / (len * len);
                        if (t > 0.05f && t < 0.97f) {
                            const glm::vec3 at   = e.a + d * t;
                            const float     miss = glm::distance(at, ear);
                            if (miss < 3.0f) say(Cue::Whiz, at, 1.0f - 0.2f * miss, -1), ++whizzes;
                            else if (miss < 9.0f) say(Cue::WhizFar, at, 1.0f - 0.07f * miss, -1), ++whizzes;
                        }
                    }
                }
                break;
            }
            case SimEvent::Impact: {
                const auto kind = static_cast<BodyKind>(static_cast<int>(e.value + 0.5f));
                if (kind == BodyKind::Character || kind == BodyKind::RagdollBone) break;  // (the Hit says it)
                if (e.matter == 1) {  // glass (world/Ballistics.h): the crack and what falls
                    say(Cue::GlassDebris, e.a, 1.0f, -1, 1.1f);
                } else if (kind == BodyKind::Vehicle || kind == BodyKind::VehiclePart || kind == BodyKind::Debris) {
                    say(Cue::ImpactThud, e.a, 1.0f, -1, 1.25f);
                    if (Rand() < 0.35f) say(Cue::GlassDebris, e.a, 0.7f, -1, 1.0f, 0.05f);
                } else if (kind == BodyKind::Prop) {
                    say(Cue::ImpactThud, e.a, 0.9f, -1);
                } else {
                    say(Cue::ImpactWall, e.a, 1.0f, -1);
                    if (Rand() < 0.6f) say(Cue::ImpactDebris, e.a, 0.9f, -1, 1.0f, 0.06f);
                }
                ++impacts;
                break;
            }
            case SimEvent::Hit: {
                const Character* victim = e.character >= 0 ? sim.GetCharacter(e.character) : nullptr;
                const bool       head   = victim && glm::distance(e.a, victim->HeadWorld()) < 0.2f;
                say(head ? Cue::ImpactHead : Cue::ImpactBody, e.a, 1.0f, e.character);
                ++impacts;
                break;
            }
            case SimEvent::Splash: {
                if (e.b.z > 0.5f) {  // a round
                    say(Cue::BulletPlip, e.a, 1.0f, e.character);
                    ++splashes;
                    break;
                }
                // What it threw up: its weight and how fast it went in. A body or a car is a deep
                // thump and a wall of spray; a brick, a slap and a plop. The heavier, the lower.
                const float energy = 0.5f * e.b.y * e.value * e.value;  // J
                const bool  big    = e.b.y >= 30.0f && energy >= 250.0f;
                const float gain   = std::clamp(0.3f + 0.2f * std::log10(1.0f + energy), 0.3f, 1.4f);
                const float pitch  = std::clamp(1.25f - 0.12f * std::log10(1.0f + e.b.y), 0.7f, 1.3f);
                say(big ? Cue::SplashBig : Cue::SplashSmall, e.a, gain, e.character, pitch);
                // (and what it took down with it coming back up)
                if (big || e.b.y > 5.0f) say(Cue::Bubbles, e.a - kUp * 0.4f, 0.4f * gain, e.character, pitch, 0.3f);
                ++splashes;
                break;
            }
            case SimEvent::Thump: say(Cue::ImpactThud, e.a, std::clamp(e.value / 25.0f, 0.3f, 1.2f), e.character); break;
            case SimEvent::Bounce: say(Cue::GrenadeBounce, e.a, std::clamp(e.value / 12.0f, 0.4f, 1.0f), -1); break;
            case SimEvent::Crash: {
                const Car* car = sim.GetCar(e.character);
                if (car) say(Cue::CarCrash, car->vehicle.Origin().pos + kUp * 0.6f, std::clamp(e.value / 9.0f, 0.15f, 1.3f), -1);
                break;
            }
            case SimEvent::Explosion: {
                const float dist = glm::distance(e.a, ear);
                if (dist < 80.0f) {
                    say(Cue::Boom, e.a, 1.0f, -1);
                    say(Cue::BlastNoise, e.a, 1.0f, -1);
                    say(Cue::BlastBody, e.a, 1.0f, -1, 1.0f, 0.02f);
                    // Bits of it, a moment after, about the place.
                    for (int k = 0; k < 3; ++k) say(Cue::Shrapnel, e.a + glm::vec3(Rand() - 0.5f, 0.2f, Rand() - 0.5f) * 8.0f, 0.8f, -1, 1.0f, 0.15f + 0.35f * Rand());
                } else {
                    say(Cue::BlastFar, e.a, 1.0f, -1);
                }
                ++blasts;
                break;
            }
            default: break;
        }
    }

    // ---- engines and tyres ------------------------------------------------------------------------
    if (engines) {
        for (int k = 0; k < sim.CarCount(); ++k) {
            const Car* car = sim.GetCar(k);
            if (!car) continue;
            EngineSound      s;
            const auto&      t = car->vehicle.Telemetry();
            s.car      = k;
            s.pos      = car->vehicle.Origin().pos + kUp * 0.5f;
            s.rpm      = t.rpm;
            s.throttle = t.throttle;
            s.speed    = std::abs(t.speed);
            s.roll     = static_cast<float>(t.wheelsOnGround) * 0.25f;
            const EngineSpec& eng = car->def.spec.engine;
            s.kind     = static_cast<uint8_t>(eng.diesel ? EngineKind::Diesel : eng.cylinders >= 8 ? EngineKind::Eight : eng.cylinders >= 6 ? EngineKind::Six : EngineKind::Four);
            s.on       = car->vehicle.EngineOn() && car->occupant[0] >= 0;
            float slide = 0.0f;
            for (int w = 0; w < 4; ++w) {
                const WheelState& wheel = car->vehicle.Wheel(w);
                if (!wheel.grounded) continue;
                slide = std::max(slide, std::max(Saturate((std::abs(wheel.slipAngle) - 0.14f) / 0.25f), Saturate((std::abs(wheel.slipRatio) - 0.25f) / 0.5f)));
            }
            s.skid = slide * Saturate((glm::length(car->vehicle.Velocity()) - 2.0f) / 5.0f);
            engines->push_back(s);
        }
    }
}

}  // namespace loco
