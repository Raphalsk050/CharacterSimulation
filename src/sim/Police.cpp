#include "sim/Police.h"

#include <algorithm>
#include <string>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>

#include "sim/Simulation.h"
#include "vehicle/Car.h"

namespace loco {

namespace {

constexpr float kArrive = 0.45f;  // m: there
constexpr float kApart  = 1.25f;  // m between two officers' middles: nearer, they step apart
float           Flat(const glm::vec3& a, const glm::vec3& b) { return glm::length(Flatten(a - b)); }
// Adds the ms from here to the end of the scope to `into`.
struct Clock {
    float&                                      into;
    std::chrono::steady_clock::time_point       t0 = std::chrono::steady_clock::now();
    ~Clock() { into += std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count(); }
};

}  // namespace

const char* PoliceSquad::Name(Cop::State s) {
    switch (s) {
        case Cop::State::Idle: return "idle";
        case Cop::State::ToCover: return "to cover";
        case Cop::State::Hide: return "hidden";
        case Cop::State::Peek: return "firing";
        case Cop::State::Open: return "in the open";
        case Cop::State::Advance: return "to a line of fire";
        case Cop::State::Chase: return "going to look";
        case Cop::State::Search: return "searching";
        case Cop::State::Flee: return "running from a grenade";
        case Cop::State::Drive: return "with a car";
        case Cop::State::Down: return "down";
    }
    return "?";
}

const char* PoliceSquad::Name(Cop::Role r) {
    switch (r) {
        case Cop::Role::Base: return "base of fire";
        case Cop::Role::Flank: return "flank";
        case Cop::Role::Cut: return "cutting off";
    }
    return "?";
}

const char* PoliceSquad::Name(SquadOrder o) {
    switch (o) {
        case SquadOrder::Normal: return "normal";
        case SquadOrder::FallBack: return "falling back";
        case SquadOrder::Lull: return "a stand-off";
        case SquadOrder::Escalate: return "going in";
    }
    return "?";
}

float PoliceSquad::Range(const Cop& cop, const Character& c) const {
    // (Going in, the ones sent are not held off by what they feel: the order is to be near.)
    if (order_ == SquadOrder::Escalate && !cop.suppress) return tuning.nearRange + (Hurt(c) ? 6.0f : 0.0f);
    const float base = order_ == SquadOrder::FallBack ? tuning.fallBackRange : tuning.idealRange;
    return base + (Hurt(c) ? 10.0f : 0.0f) + 12.0f * cop.fearHeld - 5.0f * cop.angerHeld;  // hurt, or afraid: from further back; angry: nearer
}

float PoliceSquad::Rand() {
    seed_ ^= seed_ << 13;
    seed_ ^= seed_ >> 17;
    seed_ ^= seed_ << 5;
    return static_cast<float>(seed_ & 0xffffffu) / 16777216.0f;
}

void PoliceSquad::Rebuild() {
    const Level& level = sim_.GetLevel();
    // (People here walk at the height they were put down at: the level's own floor.)
    const float ground = level.playerSpawn.y;
    nav_.Build(level, ground);
    covers_.Build(level, nav_, ground);
    // Where a car fits: the same floor, shut a car's half width from everything, and without the
    // cars themselves (they are what moves over it; one in the way is seen from the wheel).
    {
        Level bare = level;
        bare.cars.clear();
        NavGrid::Options wide;
        wide.agentRadius = 1.35f;
        carNav_.Build(bare, ground, wide);
    }
    // The spots of the sweep: the open floor, every four metres.
    spots_.clear();
    if (!nav_.Empty()) {
        const glm::vec2 lo = nav_.Lo(), hi = nav_.Hi();
        const float     step = 4.0f;
        for (float z = lo.y + 0.5f * step; z < hi.y; z += step) {
            for (float x = lo.x + 0.5f * step; x < hi.x; x += step) {
                Spot s;
                if (nav_.Nearest({x, ground, z}, s.pos, 1.6f)) spots_.push_back(s);
            }
        }
    }
    for (Cop& cop : cops_) cop.spot = -1;
}

int PoliceSquad::SpotsLeft() const {
    int         n = 0;
    const float r = SearchRadius();
    for (const Spot& s : spots_) n += !s.looked && Flat(s.pos, searchCentre_) <= r ? 1 : 0;
    return n;
}

float PoliceSquad::SearchRadius() const {
    const float k = tuning.searchNarrow > 0.0f ? std::min(searchTime_ / tuning.searchNarrow, 1.0f) : 1.0f;
    return std::max(tuning.searchNear, tuning.searchFar + (tuning.searchNear - tuning.searchFar) * k);
}

void PoliceSquad::Release(Cop& cop) {
    if (cop.spot >= 0 && cop.spot < static_cast<int>(spots_.size()) && spots_[static_cast<size_t>(cop.spot)].taker == static_cast<int>(&cop - cops_.data())) {
        spots_[static_cast<size_t>(cop.spot)].taker = -1;
    }
    cop.spot = -1;
}

bool PoliceSquad::Hurt(const Character& c) const { return c.Health() < tuning.hurtBelow * c.tuning.maxHealth; }

// What an officer sees of the sweep's spots from where it stands: those in front of it, near
// enough, with nothing between. A few rays each time, taken in turn.
void PoliceSquad::LookAtSpots(Cop& cop, const Character& c) {
    if (spots_.empty()) return;
    const glm::vec3 eye = c.HeadWorld(), fwd = c.Forward(), pos = c.Position();
    int             rays = 0;
    size_t          n = 0;
    for (; n < spots_.size() && rays < 12; ++n) {
        Spot& s = spots_[(cop.spotCursor + n) % spots_.size()];
        if (s.looked) continue;
        const glm::vec3 to = Flatten(s.pos - pos);
        const float     d  = glm::length(to);
        if (d > tuning.spotSight) continue;
        if (d > 2.5f && glm::dot(to / d, fwd) < 0.15f) continue;  // behind it: not seen (unless it stands on it)
        ++rays;
        if (CoverMap::Clear(eye, s.pos + kUp * 0.9f, sim_.Physics())) s.looked = true;
    }
    cop.spotCursor = (cop.spotCursor + n) % spots_.size();
}

// The next spot for this officer: near it, near where they were last seen, nobody else's, and
// away from where the others are going.
bool PoliceSquad::ChooseSpot(Cop& cop, const Character& c) {
    const int       me  = static_cast<int>(&cop - cops_.data());
    const glm::vec3 pos = c.Position();
    Release(cop);
    cop.fanning = false;
    // Its first look of the search: out along a line of the fan, if there is one to look along.
    if (cop.fanPending) {
        cop.fanPending = false;
        if (searchTime_ < tuning.fanFor && FanSpot(cop, c)) return true;
    }
    const float radius = SearchRadius();
    for (int attempt = 0; attempt < 3; ++attempt) {
        float best = 1e30f;
        int   pick = -1;
        for (size_t i = 0; i < spots_.size(); ++i) {
            const Spot& s = spots_[i];
            if (s.looked || s.taker >= 0) continue;
            const float fromLast = Flat(s.pos, searchCentre_);
            if (fromLast > radius) continue;
            float cost = Flat(s.pos, pos) + tuning.searchPull * fromLast;
            for (const Cop& o : cops_) {
                if (&o == &cop || o.spot < 0) continue;
                const float d = Flat(spots_[static_cast<size_t>(o.spot)].pos, s.pos);
                if (d < 12.0f) cost += (12.0f - d) * 0.9f;
            }
            if (cost < best) best = cost, pick = static_cast<int>(i);
        }
        if (pick < 0) return false;
        if (GoTo(cop, c, spots_[static_cast<size_t>(pick)].pos, false)) {
            cop.spot = pick;
            spots_[static_cast<size_t>(pick)].taker = me;
            return true;
        }
        spots_[static_cast<size_t>(pick)].looked = true;  // nobody can get there: nobody is there
    }
    return false;
}

// The first look of a search, from where they were lost (doc 09 3.4): out ahead the way they
// were going, on a line of the fan of its own. The lines open from a point behind the place
// (`FanFrom`), so that going out along one is going away from that point: the searchers spread
// forward across the way the player most likely went, not all to the nearest corner.
bool PoliceSquad::FanSpot(Cop& cop, const Character& c) {
    if (!tuning.fan || glm::dot(lostDir_, lostDir_) < 0.5f || spots_.empty()) return false;
    const int       me   = static_cast<int>(&cop - cops_.data());
    const glm::vec3 pos  = c.Position(), from = FanFrom();
    const glm::vec3 side{-lostDir_.z, 0.0f, lostDir_.x};  // to the right of the way they were going
    const float     wide = tuning.fanAngle;
    // Where it stands across the fan, seen from the point it opens from ...
    const glm::vec3 rel  = Flatten(pos - from);
    const float     own  = std::clamp(std::atan2(glm::dot(rel, side), std::max(glm::dot(rel, lostDir_), 0.5f)), -wide, wide);
    // ... and its line: of seven across the fan, the one furthest from the lines already taken,
    // nearest its own side (nobody crosses the others to get to theirs).
    float angle = 0.0f, best = -1e30f;
    for (int k = 0; k < 7; ++k) {
        const float a     = -wide + 2.0f * wide * static_cast<float>(k) / 6.0f;
        float       apart = 2.0f * wide;
        for (float t : fanTaken_) apart = std::min(apart, std::abs(a - t));
        const float score = apart - 0.5f * std::abs(a - own);
        if (score > best) best = score, angle = a;
    }
    const glm::vec3 dir    = lostDir_ * std::cos(angle) + side * std::sin(angle);
    const glm::vec3 across = glm::vec3(-dir.z, 0.0f, dir.x);
    const float     radius = SearchRadius();
    for (int attempt = 0; attempt < 3; ++attempt) {
        float cost = 1e30f;
        int   pick = -1;
        for (size_t i = 0; i < spots_.size(); ++i) {
            const Spot& s = spots_[i];
            if (s.looked || s.taker >= 0 || Flat(s.pos, searchCentre_) > radius) continue;
            // Ahead of where they were lost, on its line (within 0.35 rad of it, seen from behind).
            if (glm::dot(Flatten(s.pos - lostFrom_), lostDir_) < 2.0f) continue;
            const glm::vec3 r     = Flatten(s.pos - from);
            const float     along = glm::dot(r, dir);
            if (along <= 0.0f) continue;
            const float off = std::abs(std::atan2(glm::dot(r, across), along));
            if (off > 0.35f) continue;
            // As far out as the reach, nearest the line, and not the far side of the yard from it.
            const float k = std::abs(Flat(s.pos, lostFrom_) - tuning.fanReach) + 10.0f * off + 0.15f * Flat(s.pos, pos);
            if (k < cost) cost = k, pick = static_cast<int>(i);
        }
        if (pick < 0) return false;  // nowhere out that way (a wall, the edge of the yard): the nearest spots, then
        if (GoTo(cop, c, spots_[static_cast<size_t>(pick)].pos, false)) {
            cop.spot     = pick;
            cop.fanning  = true;
            cop.fanAngle = angle;
            cop.fanGoal  = spots_[static_cast<size_t>(pick)].pos;
            ++cop.fans;
            spots_[static_cast<size_t>(pick)].taker = me;
            fanTaken_.push_back(angle);
            return true;
        }
        spots_[static_cast<size_t>(pick)].looked = true;  // nobody can get there: nobody is there
    }
    return false;
}

// ---- searching in file ------------------------------------------------------------------------
// Searchers near each other go in line behind a leader, each stepping where it stepped: the
// leader looks ahead and clears the corners, the one behind it looks past its shoulder, the last
// back the way they came. Kept while the squad searches; gone with the search.
void PoliceSquad::LeaveFile(Cop& cop) {
    cop.file = -1, cop.rank = 0, cop.onTrail = false, cop.sweepFor = 0.0f;
    cop.path.clear(), cop.leg = 0;
}

void PoliceSquad::KeepFiles() {
    if (!searching_ || tuning.fileSize <= 1) {
        for (Cop& o : cops_) {
            if (o.file >= 0) LeaveFile(o);
        }
        files_.clear();
        return;
    }
    // Out of its file: down, no longer searching, or so far from its leader it has lost it.
    for (size_t f = 0; f < files_.size(); ++f) {
        File&            file = files_[f];
        std::vector<int> kept;
        for (int i : file.who) {
            Cop&             o    = cops_[static_cast<size_t>(i)];
            const Character* oc   = sim_.GetCharacter(o.character);
            bool             stay = o.file == static_cast<int>(f) && o.state == Cop::State::Search && oc && oc->Alive();
            if (stay && !kept.empty()) {
                const Character* lc = sim_.GetCharacter(cops_[static_cast<size_t>(kept.front())].character);
                stay                = lc && Flat(oc->Position(), lc->Position()) < tuning.fileLost;
            }
            if (stay) kept.push_back(i);
            else if (o.file == static_cast<int>(f)) LeaveFile(o);
        }
        // Its leader gone: the next takes the lead from where it stands, and the rest fall in
        // behind it again.
        if (!kept.empty() && kept.front() != file.who.front()) {
            ++file.leaders;
            Cop&             lead = cops_[static_cast<size_t>(kept.front())];
            const Character* lc   = sim_.GetCharacter(lead.character);
            file.trail.assign(1, lc->Position());
            file.gone = 0;
            for (int i : kept) cops_[static_cast<size_t>(i)].onTrail = false;
            lead.path.clear(), lead.leg = 0, lead.waited = 0.0f, lead.cornerAt = glm::vec3(1e9f), lead.spot = -1;
        }
        file.who = std::move(kept);
    }
    // (Empty files go; the rest are numbered again, and so is everyone in them.)
    files_.erase(std::remove_if(files_.begin(), files_.end(), [](const File& f) { return f.who.empty(); }), files_.end());
    for (size_t f = 0; f < files_.size(); ++f) {
        for (size_t k = 0; k < files_[f].who.size(); ++k) {
            Cop& o = cops_[static_cast<size_t>(files_[f].who[k])];
            o.file = static_cast<int>(f), o.rank = static_cast<int>(k);
        }
    }
    // A searcher in none: behind the nearest leader near enough whose file has room; or it leads
    // one of its own.
    for (size_t i = 0; i < cops_.size(); ++i) {
        Cop&             o  = cops_[i];
        const Character* oc = sim_.GetCharacter(o.character);
        if (o.file >= 0 || o.state != Cop::State::Search || !oc || !oc->Alive() || oc->State() != BodyState::Locomotion) continue;
        int   pick = -1;
        float best = tuning.fileJoin;
        for (size_t f = 0; f < files_.size(); ++f) {
            if (static_cast<int>(files_[f].who.size()) >= tuning.fileSize) continue;
            const Character* lc = sim_.GetCharacter(cops_[static_cast<size_t>(files_[f].who.front())].character);
            const float      d  = lc ? Flat(lc->Position(), oc->Position()) : 1e9f;
            if (d < best) best = d, pick = static_cast<int>(f);
        }
        if (pick >= 0) {
            File& file = files_[static_cast<size_t>(pick)];
            o.file = pick, o.rank = static_cast<int>(file.who.size()), o.onTrail = false, o.rejoinIn = 0.0f;
            file.who.push_back(static_cast<int>(i));
            Release(o);
            o.path.clear(), o.leg = 0, o.sweepFor = 0.0f;
        } else {
            File file;
            file.who.push_back(static_cast<int>(i));
            file.trail.push_back(oc->Position());
            files_.push_back(std::move(file));
            o.file = static_cast<int>(files_.size()) - 1, o.rank = 0, o.waited = 0.0f, o.cornerAt = glm::vec3(1e9f);
        }
    }
    // The leaders' footsteps (no more of them kept than the ones behind still have to walk, and
    // the last sixteen metres always: the places in line are in them).
    for (File& file : files_) {
        const Character* lc = sim_.GetCharacter(cops_[static_cast<size_t>(file.who.front())].character);
        if (lc && Flat(lc->Position(), file.trail.back()) >= 0.4f) file.trail.push_back(lc->Position());
        if (file.trail.size() > 200) {
            size_t keep = file.gone + file.trail.size() - 40;
            for (size_t k = 1; k < file.who.size(); ++k) {
                const Cop& o = cops_[static_cast<size_t>(file.who[k])];
                if (o.onTrail) keep = std::min(keep, o.trailAt > file.gone + 1 ? o.trailAt - 1 : file.gone);
            }
            if (keep > file.gone) {
                file.trail.erase(file.trail.begin(), file.trail.begin() + static_cast<std::ptrdiff_t>(keep - file.gone));
                file.gone = keep;
            }
        }
    }
}

// The way to the leader's next spot goes back past its own file: the file turns about, and the
// last in line leads it there (nobody walks back through the others to get to the front).
bool PoliceSquad::TurnAbout(Cop& lead) {
    if (lead.file < 0 || lead.path.empty()) return false;
    File& file = files_[static_cast<size_t>(lead.file)];
    if (file.who.size() < 2) return false;
    const Character* lc = sim_.GetCharacter(lead.character);
    const Character* tc = sim_.GetCharacter(cops_[static_cast<size_t>(file.who.back())].character);
    if (!lc || !tc) return false;
    const glm::vec3 back = Flatten(tc->Position() - lc->Position());
    // (Where the way goes: a few metres along it.)
    glm::vec3 ahead = lead.path.back();
    for (const glm::vec3& p : lead.path) {
        if (Flat(p, lc->Position()) >= 2.5f) {
            ahead = p;
            break;
        }
    }
    const glm::vec3 way = Flatten(ahead - lc->Position());
    if (glm::length(back) < 1.0f || glm::length(way) < 0.5f || glm::dot(glm::normalize(way), glm::normalize(back)) < 0.5f) return false;
    const int spot = lead.spot;
    Release(lead);
    std::reverse(file.who.begin(), file.who.end());
    ++file.turns;
    file.trail.assign(1, tc->Position());
    file.gone = 0;
    for (size_t k = 0; k < file.who.size(); ++k) {
        Cop& o = cops_[static_cast<size_t>(file.who[k])];
        o.rank = static_cast<int>(k), o.onTrail = false, o.sweepFor = 0.0f, o.rejoinIn = 0.0f;
        o.path.clear(), o.leg = 0;
    }
    Cop& head = cops_[static_cast<size_t>(file.who.front())];
    head.waited = 0.0f, head.cornerAt = glm::vec3(1e9f);
    if (spot >= 0 && GoTo(head, *tc, spots_[static_cast<size_t>(spot)].pos, false)) head.spot = spot, spots_[static_cast<size_t>(spot)].taker = file.who.front();
    return true;
}

// Behind its leader: to its place in line the shortest way, and once on the leader's footsteps,
// along them, never past its place. At the leader's sweep the first behind holds its weapon past
// the leader's shoulder on what it sweeps; the others, back the way they came.
void PoliceSquad::FollowFile(Cop& cop, const Character& c, CharacterInput& in, float dt) {
    const File&      file = files_[static_cast<size_t>(cop.file)];
    const Cop&       lead = cops_[static_cast<size_t>(file.who.front())];
    const Character* lc   = sim_.GetCharacter(lead.character);
    if (!lc) return;
    const glm::vec3 pos = c.Position();
    auto            at  = [&](size_t k) { return file.trail[k - file.gone]; };
    const size_t    end = file.gone + file.trail.size() - 1;  // the newest
    // Its place: this far back along the footsteps from where the leader is.
    const float want = tuning.fileGap * static_cast<float>(cop.rank);
    float       back = Flat(lc->Position(), at(end));
    size_t      slot = end;
    while (slot > file.gone && back < want) back += Flat(at(slot), at(slot - 1)), --slot;
    const bool early = back < want;  // (the leader has not gone that far yet)
    // (... and no nearer the one in front than that, if it is behind its own place.)
    if (cop.rank > 1) {
        const Cop& front = cops_[static_cast<size_t>(file.who[static_cast<size_t>(cop.rank - 1)])];
        if (front.onTrail && front.trailAt > file.gone) {
            size_t k   = std::min(front.trailAt - 1, end);
            float  gap = 0.0f;
            while (k > file.gone && gap < tuning.fileGap) gap += Flat(at(k), at(k - 1)), --k;
            slot = std::min(slot, k);
        }
    }
    in.hasLookPoint  = true;
    in.lookPoint     = lc->HeadWorld() + SafeNormalize(Flatten(lc->Forward()), kFwd) * 6.0f;  // (where the leader is going)
    auto stand = [&] {
        in.move          = glm::vec3(0.0f);
        cop.trailStill   = 0.0f;
        cop.progressFrom = pos, cop.progressIn = 1.2f;  // (standing on purpose is not getting nowhere)
    };
    if (!cop.onTrail) {
        // Not in line yet. Beside a leader that has not set off: where it stands.
        if (early && Flat(pos, lc->Position()) < want + 1.0f) {
            stand();
        } else {
            cop.rejoinIn -= dt;
            const glm::vec3 place = at(slot);
            if (cop.leg >= cop.path.size() || (cop.rejoinIn <= 0.0f && Flat(cop.goal, place) > 1.5f)) {
                cop.rejoinIn = 0.8f;
                if (!GoTo(cop, c, place, false)) {
                    LeaveFile(cop);  // (nowhere it can get to: on by itself)
                    return;
                }
            }
            Follow(cop, c, in, Flat(pos, place) > 10.0f, dt);
            if (cop.state != Cop::State::Search) return;
        }
        // On the footsteps: the nearest of them within reach, not past its place.
        if (!early) {
            size_t pick = SIZE_MAX;
            float  best = 1.0f;
            for (size_t k = slot + 1; k-- > file.gone && k + 40 > slot;) {
                const float d = Flat(pos, at(k));
                if (d < best) best = d, pick = k;
            }
            if (pick != SIZE_MAX) cop.onTrail = true, cop.trailAt = pick, cop.trailStill = 0.0f, cop.path.clear(), cop.leg = 0;
        }
    } else {
        // In line: on along the footsteps, up to its place.
        const size_t was = cop.trailAt;
        cop.trailAt      = std::max(cop.trailAt, file.gone);
        while (cop.trailAt < slot && Flat(pos, at(cop.trailAt)) < 0.6f) ++cop.trailAt;
        float rest = Flat(pos, at(std::min(cop.trailAt, slot)));
        for (size_t k = cop.trailAt; k < slot; ++k) rest += Flat(at(k), at(k + 1));
        if (early || (cop.trailAt >= slot && rest < 0.5f)) {
            stand();
        } else {
            // (Towards the point after the next: the leader's corners rounded as it rounded them.)
            in.move   = SafeNormalize(Flatten(at(std::min(cop.trailAt + 1, slot)) - pos), c.Forward());
            in.walk   = rest < 1.2f || (lead.gait == 0 && rest < 3.0f);
            in.sprint = rest > 8.0f;
            // Getting nowhere along them (a colleague in the way, a door frame): its place found
            // again the shortest way.
            cop.trailStill = cop.trailAt == was ? cop.trailStill + dt : 0.0f;
            if (cop.trailStill > 2.0f) cop.onTrail = false, cop.rejoinIn = 0.0f, ++cop.timesStuck;
        }
    }
    if (lead.sweepFor > 0.0f) {
        // (Up only where it has a few metres clear: a weapon is not held at a wall at arm's length,
        // nor at the back of the leader's head round a corner; with nowhere, it stays low.)
        const glm::vec3 eye   = c.HeadWorld();
        auto            clear = [&](const glm::vec3& p) { return CoverMap::Clear(eye, eye + SafeNormalize(p - eye, c.Forward()) * 2.6f, sim_.Physics()); };
        glm::vec3       point{0.0f};
        bool            have = false;
        if (cop.rank == 1) {
            const glm::vec3 straight = glm::vec3(lc->HeadWorld().x, lc->Position().y + 1.25f, lc->HeadWorld().z) + glm::vec3(std::sin(lead.sweepFrom), 0.0f, std::cos(lead.sweepFrom)) * 6.0f;
            for (const glm::vec3& p : {SweepPoint(lead, *lc), straight}) {
                if (clear(p)) {
                    point = p, have = true;
                    break;
                }
            }
        } else {
            // Back the way they came: the furthest of the footsteps it can see, three metres off or more.
            for (size_t steps : {20, 16, 12, 8}) {
                if (slot < file.gone + steps) continue;
                const glm::vec3 p = at(slot - steps) + kUp * 1.25f;
                if (Flat(p, pos) >= 3.0f && CoverMap::Clear(eye, p, sim_.Physics())) {
                    point = p, have = true;
                    break;
                }
            }
        }
        if (!have) return;
        in.aim          = true;
        in.aimPoint     = point;
        in.aimDir       = SafeNormalize(point - c.HeadWorld(), c.Forward());
        in.lookPoint    = point;
        cop.aimAt = point, cop.aimHold = 0.0f;  // (as at the sweep: Sweep)
    }
}

// Out of sight past a turn: the way on, up to `cornerProbe` along it; and where the way turns,
// round further the way it turns as well (along the face of what it turns round, where someone
// waiting for whoever comes round would stand), as far as there is floor up to the same length.
bool PoliceSquad::Blind(const glm::vec3& eye, const glm::vec3& corner, const glm::vec3& next) const {
    const glm::vec3 on  = Flatten(next - corner);
    const float     len = glm::length(on);
    if (len < 0.05f) return false;
    const glm::vec3 come    = Flatten(corner - eye);
    const float     yawOn   = std::atan2(on.x, on.z);
    const float     turn    = glm::length(come) < 0.05f ? 0.0f : WrapAngle(yawOn - std::atan2(come.x, come.z));
    const bool      bends   = std::cos(turn) < tuning.cornerDot;
    const glm::vec3 up      = kUp * 1.2f;
    if (!CoverMap::Clear(eye, corner + on * (std::min(tuning.cornerProbe, len) / len) + up, sim_.Physics())) return true;
    if (!bends) return false;
    for (float round : {0.5f, 1.0f}) {
        const float     yaw = yawOn + (turn >= 0.0f ? round : -round);
        const glm::vec3 dir{std::sin(yaw), 0.0f, std::cos(yaw)};
        for (float reach : {tuning.cornerProbe, 0.75f * tuning.cornerProbe, 0.5f * tuning.cornerProbe, 0.3f * tuning.cornerProbe}) {
            const glm::vec3 at = corner + dir * reach;
            if (!nav_.Walkable(at) || !nav_.LineClear(corner, at)) continue;
            if (!CoverMap::Clear(eye, at + up, sim_.Physics())) return true;
            break;
        }
    }
    return false;
}

// The turn of its way ahead, judged once, from up to `cornerProbe` before it: one it cannot see
// past is come up to at a walk, right to the turn (where the way on is in sight), and there it
// stops and sweeps round what it could not see before it goes on. (A turn it can see past is
// gone round as any other: nobody stops to look at what they can see.)
void PoliceSquad::Corner(Cop& cop, const Character& c, CharacterInput& in) {
    const glm::vec3 pos = c.Position();
    if (cop.cornerBlind && !cop.cornerSwept) {
        const float d = Flat(pos, cop.cornerAt);
        if (d <= tuning.cornerProbe + 1.0f) {
            in.walk = true, in.sprint = false;
            // (To the turn itself: past the point where the way already bends to the next leg.)
            if (d < 1.2f) in.move = SafeNormalize(Flatten(cop.cornerAt - pos), c.Forward());
            if (d < 0.35f) {
                cop.cornerSwept = true;
                in.move         = glm::vec3(0.0f);
                // The sweep: from straight on past the turn round to the way on, and past that to
                // the side of the wall it went round; only the ways it has a couple of metres clear
                // from where it stands (not the wall beside it, at arm's length: the far wall of a
                // small room is where a sweep across it ends), the run of them that holds the way on.
                const glm::vec3 eye  = c.HeadWorld();
                const float     from = cop.sweepFrom, to = cop.sweepTo + (cop.sweepTo >= cop.sweepFrom ? 0.6f : -0.6f);
                constexpr int   kSteps = 12;
                bool            clear[kSteps + 1];
                for (int k = 0; k <= kSteps; ++k) {
                    const float yaw = from + (to - from) * static_cast<float>(k) / kSteps;
                    clear[k]        = CoverMap::Clear(eye, eye + glm::vec3(std::sin(yaw), 0.0f, std::cos(yaw)) * 2.6f, sim_.Physics());
                }
                const int on = static_cast<int>(std::lround(kSteps * (cop.sweepTo - from) / (to - from)));
                int       at = -1;
                for (int k = 0; k <= kSteps && at < 0; ++k) {
                    if (on - k >= 0 && clear[on - k]) at = on - k;
                    else if (on + k <= kSteps && clear[on + k]) at = on + k;
                }
                if (at < 0) return;  // (nothing in sight from here to sweep: on)
                int a = at, b = at;
                while (a > 0 && clear[a - 1]) --a;
                while (b < kSteps && clear[b + 1]) ++b;
                cop.sweepFrom = from + (to - from) * static_cast<float>(a) / kSteps;
                cop.sweepTo   = from + (to - from) * static_cast<float>(b) / kSteps;
                cop.sweepLen = cop.sweepFor = tuning.sweepTime * (1.0f + cop.discipline);
                ++cop.cornersSwept;
            }
            return;
        }
        cop.cornerBlind = false;  // (its way no longer goes by it)
    }
    if (cop.leg + 1 >= cop.path.size()) return;
    const glm::vec3 v = cop.path[cop.leg], next = cop.path[cop.leg + 1];
    if (Flat(v, cop.cornerAt) <= 0.3f || Flat(pos, v) > tuning.cornerProbe) return;
    const glm::vec3 come = SafeNormalize(Flatten(v - (cop.leg > 0 ? cop.path[cop.leg - 1] : pos)), c.Forward());
    const glm::vec3 on   = SafeNormalize(Flatten(next - v), come);
    const bool      turn = glm::dot(come, on) < tuning.cornerDot;
    cop.cornerAt    = v;
    cop.cornerSwept = false;
    cop.cornerBlind = turn && Blind(c.HeadWorld(), v, next);
    if (turn && !cop.cornerBlind) ++cop.cornersSeen;
    if (cop.cornerBlind) {
        // (The sweep's ends, as the way runs: made good where it stops.)
        cop.sweepFrom = std::atan2(come.x, come.z);
        cop.sweepTo   = cop.sweepFrom + WrapAngle(std::atan2(on.x, on.z) - cop.sweepFrom);
    }
}

// At a blind corner: stopped, down, the weapon up and swept round what is past it.
void PoliceSquad::Sweep(Cop& cop, const Character& c, CharacterInput& in, float dt) {
    cop.sweepFor          = std::max(cop.sweepFor - dt, 0.0f);
    const glm::vec3 point = SweepPoint(cop, c);
    in.move               = glm::vec3(0.0f);
    in.crouch             = true;
    in.aim                = true;
    in.aimPoint           = point;
    in.aimDir             = SafeNormalize(point - c.HeadWorld(), c.Forward());
    in.hasLookPoint       = true;
    in.lookPoint          = point;
    cop.progressFrom = c.Position(), cop.progressIn = 1.2f;  // (stopped on purpose)
    // (What the weapon is on is this; and once the sweep is over it comes down, it is not held up
    // a moment longer on whatever it was last on.)
    cop.aimAt = point, cop.aimHold = 0.0f;
}

// A moment still (the hand up: the ones behind stop), then round from straight past the corner,
// what comes into sight first, to the way on and past it to the side of the wall it went round,
// where someone pressed to it would be; at chest height, a few metres off.
glm::vec3 PoliceSquad::SweepPoint(const Cop& cop, const Character& c) const {
    const float     u    = 1.0f - cop.sweepFor / std::max(cop.sweepLen, 1e-3f);
    const float     s    = glm::smoothstep(0.15f, 0.85f, u);
    const float     yaw  = cop.sweepFrom + (cop.sweepTo - cop.sweepFrom) * s;
    const glm::vec3 eye  = c.HeadWorld();
    return glm::vec3(eye.x, c.Position().y + 1.25f, eye.z) + glm::vec3(std::sin(yaw), 0.0f, std::cos(yaw)) * 6.0f;
}

// A place to shoot from when no cover gives a line of fire: open floor round where the player
// is, with a clear sight of them, near this officer and not where the others stand.
bool PoliceSquad::ChooseVantage(Cop& cop, const Character& c, glm::vec3& out) {
    Clock           clock{thinking_.vantageMs};
    const glm::vec3 pos = c.Position(), chest = lastKnown_ + kUp * 1.2f;
    struct Candidate {
        float     cost;
        glm::vec3 at;
    };
    std::vector<Candidate> list;
    // (How far off it means to stand: nearer when it is angry, further when it is afraid.)
    // (Going in, the few steps off it was sent to; falling back, as far as it now keeps.)
    const float mean = order_ == SquadOrder::Escalate && !cop.suppress ? std::max(tuning.nearRange, tuning.nearest + 2.0f)
                       : order_ == SquadOrder::FallBack                 ? std::min(Range(cop, c), tuning.furthest)
                                                                        : std::clamp(tuning.idealRange - 5.0f * cop.angerHeld + 5.0f * cop.fearHeld, tuning.nearest + 2.0f, tuning.idealRange * 1.6f);
    const float            radii[3] = {mean, mean * 0.6f, mean * 1.7f};
    for (int k = 0; k < 3; ++k) {
        for (int i = 0; i < 16; ++i) {
            const float a = kTwoPi * (static_cast<float>(i) + 0.33f * static_cast<float>(k)) / 16.0f;
            glm::vec3   p;
            if (!nav_.Nearest(lastKnown_ + glm::vec3(std::cos(a), 0.0f, std::sin(a)) * radii[k], p, 1.5f)) continue;
            if (Flat(p, lastKnown_) < tuning.nearest) continue;
            float cost = Flat(p, pos) + 0.3f * std::abs(radii[k] - mean);
            cost += 9.0f * (1.0f - glm::dot(SafeNormalize(Flatten(p - cop.focus), cop.sector), cop.sector));  // its own side of them
            for (const Cop& o : cops_) {
                if (&o == &cop || o.state == Cop::State::Down) continue;
                const Character* oc = sim_.GetCharacter(o.character);
                if (!oc) continue;
                const float d = Flat(o.state == Cop::State::Advance ? o.goal : oc->Position(), p);
                if (d < 4.0f) cost += (4.0f - d) * 3.0f;
            }
            list.push_back({cost, p});
        }
    }
    std::sort(list.begin(), list.end(), [](const Candidate& a, const Candidate& b) { return a.cost < b.cost; });
    int tried = 0;
    for (const Candidate& cand : list) {
        if (++tried > 12) break;
        if (!CoverMap::Clear(cand.at + kUp * CoverMap::kStandEye, chest, sim_.Physics())) continue;
        if (tuning.mindWalls && !CoverMap::Clear(cand.at + kUp * 1.3f, chest, sim_.Physics())) continue;  // (the weapon's height)
        out = cand.at;
        return true;
    }
    return false;
}

int PoliceSquad::Add(int character, WeaponModel weapon) {
    if (nav_.Empty()) Rebuild();
    cops_.push_back(Fresh(character, weapon, cops_.size()));
    return static_cast<int>(cops_.size()) - 1;
}

void PoliceSquad::Renew(int character, WeaponModel weapon) {
    Cop* cop = Find(character);
    if (!cop) return;
    Release(*cop);
    // (Numbered past the squad's first members: not one of them over again.)
    *cop = Fresh(character, weapon, cops_.size() + ++renewed_);
}

Cop PoliceSquad::Fresh(int character, WeaponModel weapon, size_t number) {
    Cop cop;
    cop.character = character;
    if (weapon != WeaponModel::None) {
        const WeaponDef& def = PropLibrary::Weapon(weapon).weapon;
        cop.scatter = Radians(def.spreadDeg + def.pelletSpreadDeg);
        cop.reach   = weapon == WeaponModel::Rifle ? 90.0f : weapon == WeaponModel::Shotgun ? 28.0f : 50.0f;
    }
    // Its own nerve and its own hand: no two officers alike.
    cop.nerve     = 0.2f + 0.7f * Rand();
    cop.skill     = 0.3f + 0.6f * Rand();
    // (Its temper and its discipline from its number, not from the squad's dice: who it is does
    // not change what the dice give everyone else.)
    {
        auto part = [&](uint32_t salt) {
            uint32_t h = static_cast<uint32_t>(number + 1) * 2654435761u + salt * 40503u;
            h ^= h >> 15, h *= 2246822519u, h ^= h >> 13;
            return static_cast<float>(h & 0xffffu) / 65535.0f;
        };
        cop.temper     = 0.15f + 0.75f * part(1);
        cop.discipline = 0.2f + 0.7f * part(2);
    }
    // (Never in the step it joins: a body made anew is work enough for one step, police_reinforce.)
    cop.thinkIn   = 0.02f + 0.05f * static_cast<float>(number % 7);
    cop.lookIn    = 0.013f * static_cast<float>(number % 8);
    return cop;
}

const Cop* PoliceSquad::Find(int character) const {
    for (const Cop& c : cops_) {
        if (c.character == character) return &c;
    }
    return nullptr;
}
Cop* PoliceSquad::Find(int character) { return const_cast<Cop*>(static_cast<const PoliceSquad*>(this)->Find(character)); }

glm::vec3 PoliceSquad::ThreatEye() const { return lastKnown_ + kUp * 1.6f; }

void PoliceSquad::Hear(const glm::vec3& where) {
    bool near_ = cops_.empty();
    for (const Cop& cop : cops_) {
        const Character* c = sim_.GetCharacter(cop.character);
        if (c && c->Alive() && glm::distance(c->Position(), where) < tuning.hearRange) near_ = true;
    }
    if (!near_) return;
    alerted_    = true;
    standDown_  = 0.0f;
    sinceHeard_ = 0.0f;
    // A shot says where it came from, roughly: as good as a glimpse a moment old.
    if (sinceSeen_ > 1.0f) {
        lastKnown_ = {where.x, nav_.Ground(), where.z};
        sinceSeen_ = std::max(0.0f, tuning.lostAfter - 2.0f);
        for (Cop& cop : cops_) cop.thinkIn = std::min(cop.thinkIn, 0.1f);
    }
}

// Fear goes up by `by`, less for the bold (and not at all with the switch off).
void PoliceSquad::Frighten(Cop& cop, float by) {
    if (!tuning.feelFear) return;
    cop.fear = std::clamp(cop.fear + by * (1.25f - cop.nerve), 0.0f, 1.0f);
}

Persona PoliceSquad::Who(const Cop& cop) const {
    Persona who;
    who.nerve = cop.nerve, who.skill = cop.skill, who.temper = cop.temper, who.discipline = cop.discipline;
    return who;
}

Mood PoliceSquad::How(const Cop& cop) const {
    Mood how;
    how.fear = cop.fear, how.anger = cop.anger, how.startle = cop.startle;
    return how;
}

// Something happens to an officer: what it does to its mood is by who it is (sim/Mind.h).
void PoliceSquad::Feel(Cop& cop, Stimulus what, float strength) {
    if (!tuning.feelFear) return;
    Mood how = How(cop);
    loco::Feel(Who(cop), how, what, strength);
    cop.fear = how.fear, cop.anger = how.anger, cop.startle = how.startle;
    if (what != Stimulus::Missing) cop.stimulus = what, cop.stimulusAge = 0.0f;
}

// What nobody tells it of: a weapon on it, someone running at it, a car coming, being found.
void PoliceSquad::Sense(Cop& cop, Character& c, float dt) {
    const Character& player = sim_.Player();
    cop.foundIn = std::max(cop.foundIn - dt, 0.0f);
    cop.pinned  = std::max(cop.pinned - dt, 0.0f);
    cop.duckIn -= dt;
    cop.keepDown = std::max(cop.keepDown - dt, 0.0f);
    cop.dodgeIn -= dt;
    if (c.State() != BodyState::Locomotion || cop.state == Cop::State::Drive || cop.state == Cop::State::Flee) {
        cop.aimedFor = cop.chargedFor = cop.coveredFor = 0.0f;
        return;
    }
    const glm::vec3 eye = player.HeadWorld(), dir = sim_.Camera().Forward();
    // 1. A weapon on it ...
    const float on = percept::AimedAt(player, eye, dir, c, sim_.Physics());
    cop.aimedFor   = on > 0.0f ? cop.aimedFor + dt : std::max(cop.aimedFor - 2.0f * dt, 0.0f);
    if (on > 0.0f) Feel(cop, Stimulus::AimedAt, on * dt);
    // ... or on the top of what it is behind.
    {
        bool covered = false;
        if (cop.state == Cop::State::Hide && cop.cover >= 0 && player.Alive() && player.Aiming() && player.Equipped() != WeaponKind::None && !player.InVehicle()) {
            const CoverPoint& p     = covers_.Points()[static_cast<size_t>(cop.cover)];
            const glm::vec3   to    = p.pos + kUp * std::min(p.height, 1.6f) - eye;
            const float       along = glm::dot(to, dir);
            covered                 = along > 1.0f && along < 60.0f && glm::length(to - dir * along) < 0.9f + 0.03f * along;
        }
        cop.coveredFor = covered ? cop.coveredFor + dt : 0.0f;
    }
    // 2. Someone running at it.
    const float closing = percept::Charged(player, c);
    cop.chargedFor      = closing > 0.0f ? cop.chargedFor + dt : std::max(cop.chargedFor - 2.0f * dt, 0.0f);
    if (closing > 0.0f) Feel(cop, Stimulus::Charged, dt * std::min(closing / 5.0f, 1.4f));
    // 3. A car that will be where it stands.
    if (tuning.dodgeCars && cop.dodgeFor <= 0.0f && cop.dodgeIn <= 0.0f) {
        for (int k = 0; k < sim_.CarCount(); ++k) {
            const Car* car = sim_.GetCar(k);
            float      in  = 0.0f;
            glm::vec3  aside;
            if (!car || !percept::CarComing(*car, c.Position(), sim_.Physics(), 1.5f, in, aside)) continue;
            // (To the side it is already on, unless there is no floor there.)
            if (!nav_.Walkable(c.Position() + aside * 2.0f) && nav_.Walkable(c.Position() - aside * 2.0f)) aside = -aside;
            cop.dodgeFor  = 0.85f;
            cop.dodgeIn   = 2.2f;
            cop.dodgeDir  = aside;
            ++cop.dodges;
            Feel(cop, Stimulus::CarComing);
            break;
        }
    }
    // 4. Found: behind what it took for cover, and the player is looking at it; or no sight of them
    // for a while, and there they are a few steps off.
    if (cop.foundIn <= 0.0f && cop.reactIn <= 0.0f && player.Alive() && !player.InVehicle()) {
        const float d    = glm::distance(eye, c.ChestWorld());
        const bool  seen = d < 10.0f && CoverMap::Clear(eye, c.ChestWorld(), sim_.Physics());
        const bool  inCover = cop.state == Cop::State::Hide && cop.cover >= 0 && cop.stateTime > 1.0f && !cop.blind;
        if (seen && (inCover || (cop.unseenFor > 2.5f && d < 8.0f))) {
            cop.foundIn = 8.0f;
            ++cop.founds;
            Feel(cop, Stimulus::Discovered);
            cop.reactIn = Reaction(Who(cop), How(cop));
        }
    }
}

void PoliceSquad::Struck(int shooter) {
    if (Cop* cop = Find(shooter)) cop->struck = true;
    missedSince_ = 0;
    struckLately_ += 1.0f;
}

void PoliceSquad::Blast(const glm::vec3& at, float radius) {
    Hear(at);
    for (Cop& cop : cops_) {
        const Character* c = sim_.GetCharacter(cop.character);
        if (!c || !c->Alive()) continue;
        const float d = glm::distance(c->Position(), at);
        if (d < radius * 3.0f) Feel(cop, Stimulus::Blast, (1.0f - d / (radius * 3.0f)) + 0.22f);
    }
}

// How wide of the mark: the hand's own error, and everything that makes a hand worse.
float PoliceSquad::Sigma(const Cop& cop, const Character& c, float dist, float settle, bool blind) const {
    const float own    = tuning.aimError * (1.6f - cop.skill);                                // 0.7 .. 1.3 of the usual hand
    // A mark that moves: a little for moving at all; and for going across the line of sight, by
    // how fast the weapon has to be swung to stay on it (the nearer, the faster).
    const glm::vec3 toMark = Flatten(lastKnown_ - c.Position());
    const float     range  = std::max(glm::length(toMark), 3.0f);
    const glm::vec3 going  = Flatten(lastVel_);
    const float     across = glm::length(going - toMark / range * glm::dot(going, toMark / range));
    const float     target = 0.3f * tuning.movingError * glm::length(going) / 5.0f + 0.10f * std::min(across / range, 0.5f);
    const float self   = 0.034f * std::min(glm::length(Flatten(c.Velocity())) / 3.2f, 1.6f);  // a shooter that moves
    const float string = 0.0045f * std::min(cop.heat, 6.0f);                                  // shot after shot
    float       sigma  = own + target + self + string;
    sigma *= 1.0f + 1.6f * std::exp(-settle / 0.45f);              // the weapon only just up
    sigma *= 1.0f + 1.3f * cop.fear;                               // afraid
    sigma *= 1.0f + 0.3f * cop.anger + 0.8f * cop.startle;         // angry; startled
    sigma *= Hurt(c) ? 1.25f : 1.0f;                               // hurt
    sigma *= 1.0f + 0.6f * (dist / std::max(cop.reach, 1.0f)) * (dist / std::max(cop.reach, 1.0f));  // far, for what it carries
    sigma *= 1.0f - 0.35f * cop.care;                              // taking its time
    if (blind) sigma *= tuning.blindWorse;                         // not looking
    return sigma;
}

void PoliceSquad::ShotFired(const glm::vec3& from, const glm::vec3& dir) {
    Hear(from);
    if (!alerted_) return;
    const glm::vec3 d = SafeNormalize(dir, kFwd);
    for (Cop& cop : cops_) {
        const Character* c = sim_.GetCharacter(cop.character);
        if (!c || !c->Alive() || cop.state == Cop::State::Down) continue;
        const glm::vec3 head  = c->HeadWorld();
        const float     along = glm::dot(head - from, d);
        if (along < 1.0f || glm::length((head - from) - d * along) > tuning.duckWithin) continue;
        ++cop.ducks;
        cop.keepDown = tuning.hideMin;
        Feel(cop, Stimulus::NearMiss);
        if (cop.state == Cop::State::Peek) {
            // Down behind what it has, and a little longer than usual.
            Enter(cop, Cop::State::Hide);
            cop.timer = Rand(tuning.hideMin, tuning.hideMax) + 0.4f;
        } else if (cop.state == Cop::State::Hide) {
            cop.timer = std::max(cop.timer, Rand(0.6f, 1.2f));
        } else if (cop.state == Cop::State::Open || cop.state == Cop::State::Advance) {
            // Nothing to get behind: the other way, and a thought for somewhere better at once.
            cop.thinkIn  = 0.0f;
            cop.strafe   = -cop.strafe;
            cop.strafeIn = Rand(0.8f, 1.6f);
        }
    }
}

void PoliceSquad::Enter(Cop& cop, Cop::State state) {
    // In a car, or on the way in or out of one: nothing else until it is on its feet again.
    if (cop.state == Cop::State::Drive && state != Cop::State::Drive) {
        const Character* c = sim_.GetCharacter(cop.character);
        if (state != Cop::State::Down && c && c->Alive() && c->VehiclePhase() != CarPhase::None) return;
        if (state == Cop::State::Down && c && c->InVehicle()) {
            // (Dead at the wheel: the car is left to stop.)
            if (Car* car = sim_.GetCar(cop.car)) {
                DriveInput stop;
                stop.handbrake = 1.0f;
                car->vehicle.SetInput(stop);
            }
        }
        cop.car     = -1;
        cop.leaving = false;
    }
    if (state != Cop::State::Search) Release(cop), cop.sweepFor = 0.0f;
    if (state != Cop::State::Open && state != Cop::State::Advance) cop.pushing = false;
    // (Gone up on someone who is not shooting back, it stands and shoots for longer than someone
    // caught in the open under fire, who is off again in a couple of seconds.)
    if (state == Cop::State::Open) cop.plant = true, cop.timer = Rand(1.8f, 3.2f) * (cop.pushing ? 2.5f : 1.0f);
    cop.state     = state;
    cop.stateTime = 0.0f;
}

// ---- once a step: what the squad knows -------------------------------------------------------
void PoliceSquad::Update(float dt) {
    thinkMs_ = 0.0f, slowest_ = {};
    if (cops_.empty()) return;
    const Character& player = sim_.Player();
    sinceSeen_  += dt;
    sinceHeard_ += dt;
    const bool fighting = alerted_;  // (as the step began: an officer who sees the player later in it does not make a fight of losses earlier in it)
    // In a car, what is seen of them is the car (the line to just over its roof: its own body is
    // not a wall they are hidden behind), and it is the car's speed they go at.
    const Car*      theirs = player.InVehicle() ? sim_.GetCar(player.CarIndex()) : nullptr;
    auto            over   = [](const Car& car) { return car.vehicle.ToWorld({0.0f, car.model->boundsMax.y + 0.2f, 0.0f}); };
    const glm::vec3 chest = theirs ? over(*theirs) : player.ChestWorld(), head = theirs ? chest + kUp * 0.15f : player.HeadWorld();
    for (Cop& cop : cops_) {
        Character* c = sim_.GetCharacter(cop.character);
        if (!c) continue;
        cop.stateTime += dt;
        if (!c->Alive()) {
            if (cop.state != Cop::State::Down) {
                Enter(cop, Cop::State::Down), cop.cover = -1, cop.sees = false, cop.path.clear();
                cop.chestFor = 0.0f, cop.suppress = false;
                if (fighting) fallen_.push_back(clock_);
                // A colleague down: those who are near enough to see it feel it.
                for (Cop& o : cops_) {
                    const Character* oc = sim_.GetCharacter(o.character);
                    if (&o != &cop && oc && oc->Alive() && glm::distance(oc->Position(), c->Position()) < 30.0f) Feel(o, Stimulus::AllyDown);
                }
            }
            continue;
        }
        if (alerted_) cop.alertedFor += dt;
        cop.sinceShot += dt;
        cop.heat *= std::exp(-dt / 0.6f);
        // Fear ebbs towards what the moment warrants (more of it alone, or hurt), faster behind
        // cover and when nobody has seen the player for a while.
        {
            int alive = 0;
            for (const Cop& o : cops_) alive += o.state != Cop::State::Down ? 1 : 0;
            const float rest = tuning.feelFear ? std::clamp(0.06f + (alive <= 2 ? 0.22f : 0.0f) + (Hurt(*c) ? 0.2f : 0.0f) - 0.08f * cop.nerve, 0.0f, 1.0f) : 0.0f;
            const float rate = (cop.state == Cop::State::Hide ? 0.16f : 0.07f) + (sinceSeen_ > 3.0f ? 0.07f : 0.0f);
            cop.fear += (rest - cop.fear) * (1.0f - std::exp(-rate * dt));
            if (std::abs(cop.fear - cop.fearHeld) > 0.25f) cop.fearHeld = cop.fear;
            // Anger goes slower than fear, and the hot-tempered never lose all of it; the start of
            // a surprise is gone in a second.
            cop.anger += ((tuning.feelFear ? 0.06f * cop.temper : 0.0f) - cop.anger) * (1.0f - std::exp(-(0.05f + 0.05f * (1.0f - cop.temper)) * dt));
            cop.startle *= std::exp(-dt / 0.35f);
            if (std::abs(cop.anger - cop.angerHeld) > 0.25f) cop.angerHeld = cop.anger;
            cop.stimulusAge += dt;
        }
        // Hurt: by as much as it was. (On its way somewhere: the way went where the player shoots.)
        if (cop.healthWas < 0.0f) cop.healthWas = c->Health();
        if (c->Health() < cop.healthWas - 0.01f && (cop.state == Cop::State::ToCover || cop.state == Cop::State::Advance || cop.state == Cop::State::Chase)) BadRoute(c->Position());
        if (c->Health() < cop.healthWas - 0.01f) Feel(cop, Stimulus::Hit, 0.9f + 3.0f * (cop.healthWas - c->Health()) / std::max(c->tuning.maxHealth, 1.0f));
        cop.healthWas = c->Health();
        // Shot: the alarm, whoever fired and from wherever.
        if (c->SinceHurt() < dt * 1.5f) {
            if (!alerted_ || sinceSeen_ > tuning.lostAfter) Hear(player.Position());
            alerted_ = true;
        }
        // Eyes, ten times a second, each officer at its own moment.
        cop.lookIn -= dt;
        if (cop.lookIn <= 0.0f) {
            cop.lookIn += 0.1f;
            const Car*      own = c->InVehicle() ? sim_.GetCar(c->CarIndex()) : nullptr;
            const glm::vec3 eye = own ? over(*own) : c->HeadWorld();
            const float     d   = glm::distance(eye, chest);
            bool            sees = player.Alive() && d < tuning.sightRange;
            if (sees && !alerted_) {
                const glm::vec3 to = SafeNormalize(Flatten(chest - eye), kFwd);
                sees = d < 7.0f || glm::dot(to, c->Forward()) > tuning.frontCos;
            }
            cop.seesChest = sees && CoverMap::Clear(eye, chest, sim_.Physics());
            cop.seesHead  = sees && CoverMap::Clear(eye, head, sim_.Physics());
            sees          = cop.seesChest || cop.seesHead;
            if (sees && !cop.sees) cop.thinkIn = std::min(cop.thinkIn, 0.12f);  // it has come into view: think again soon
            cop.sees = sees;
            if (sees) cop.lastSeen = player.Position();
            cop.chestFor = cop.seesChest ? cop.chestFor + 0.1f : 0.0f;
            if (searching_ && c->State() == BodyState::Locomotion) LookAtSpots(cop, *c);
        }
        if (tuning.senses && alerted_) Sense(cop, *c, dt);
        // Between looks the one it sees is followed as far as a body goes in the time; one
        // somewhere else at once (put there) is not where it looked, and is not seen there before
        // it looks again.
        if (cop.sees && Flat(player.Position(), cop.lastSeen) > 1.0f + 2.0f * dt * glm::length(theirs ? theirs->vehicle.Velocity() : player.Velocity())) {
            cop.sees = cop.seesChest = cop.seesHead = false;
            cop.chestFor = 0.0f;
        }
        if (cop.sees) {
            cop.seenFor  += dt;
            cop.unseenFor = 0.0f;
            cop.lastSeen  = player.Position();
            lastKnown_    = player.Position();
            lastVel_      = theirs ? theirs->vehicle.Velocity() : player.Velocity();
            sinceSeen_    = 0.0f;
            alerted_      = true;
            standDown_    = 0.0f;
        } else {
            cop.seenFor    = 0.0f;
            cop.unseenFor += dt;
        }
    }
    if (sinceSeen_ > 3.0f) missedSince_ = 0;
    firedLately_  *= std::exp(-dt / 15.0f);
    for (glm::vec4& b : bad_) b.z -= tuning.badFade * dt;
    bad_.erase(std::remove_if(bad_.begin(), bad_.end(), [](const glm::vec4& b) { return b.z <= 0.0f; }), bad_.end());
    struckLately_ *= std::exp(-dt / 15.0f);
    if (tuning.fleeGrenades) WatchGrenades();
    // Lost: the sweep begins, with nowhere looked at yet.
    const bool lost = alerted_ && player.Alive() && sinceSeen_ >= tuning.lostAfter;
    if (lost && !searching_) {
        for (Spot& s : spots_) s.looked = false, s.taker = -1;
        // Where they were lost, and the way they were going (if they were going anywhere): the
        // first look is out ahead that way, the searchers fanned across it.
        const glm::vec3 going = Flatten(lastVel_);
        const float     speed = glm::length(going);
        lostFrom_     = lastKnown_;
        searchCentre_ = lastKnown_;
        lostDir_      = speed >= tuning.fanSpeed ? going / speed : glm::vec3(0.0f);
        searchTime_ = 0.0f;
        fanTaken_.clear();
        for (Cop& cop : cops_) cop.spot = -1, cop.fanPending = tuning.fan && speed >= tuning.fanSpeed, cop.fanning = false;
        sweeps_ = 0;
    }
    if (lost) {
        searchTime_ += dt;
        // The sweep's middle drifts the way they really are, and keeps up with them past its lag.
        const glm::vec3 to   = Flatten(player.Position() - searchCentre_);
        const float     gap  = glm::length(to);
        const float     lag  = player.InVehicle() ? tuning.searchLagCar : tuning.searchLag;
        if (gap > 1e-3f) {
            const float step = std::max(std::min(gap, tuning.searchDrift * dt), gap - lag);
            searchCentre_ += to / gap * step;
        }
    } else if (searching_) {
        for (Cop& cop : cops_) cop.fanPending = false, cop.fanning = false;
    }
    searching_ = lost;
    KeepFiles();
    // The plan, a few times a second while there is a player to plan round.
    planIn_ -= dt;
    if (alerted_ && !lost && planIn_ <= 0.0f) {
        planIn_ = 0.35f;
        Plan();
    }
    if (!alerted_ || lost) chasing_ = false;
    // The squad's order: how long since anyone had a clear sight of them, and once a second, what now.
    clock_     += dt;
    orderTime_ += dt;
    {
        bool clear = false;
        for (const Cop& cop : cops_) clear = clear || (cop.state != Cop::State::Down && cop.chestFor >= tuning.clearSight);
        // (Counted only while the squad knows where they are: one that has swept for someone and
        // found them is not ten seconds into a stand-off with them the moment it does.)
        clearAgo_ = alerted_ && !clear && !searching_ ? clearAgo_ + dt : 0.0f;
    }
    directIn_ -= dt;
    if (directIn_ <= 0.0f) {
        directIn_ = 1.0f;
        Direct();
    }
    Mount(dt);
    // With the player dead, or nothing seen or heard for a long while, the squad stands down.
    if (alerted_) {
        standDown_ += dt;
        const bool over = !player.Alive() ? standDown_ > 2.5f : (sinceSeen_ > tuning.lostAfter + tuning.searchFor && sinceHeard_ > 12.0f);
        if (over) {
            alerted_ = false;
            SetOrder(SquadOrder::Normal);
            fallen_.clear();
            bad_.clear();
            for (Cop& cop : cops_) {
                if (cop.state != Cop::State::Down) Enter(cop, Cop::State::Idle), cop.cover = -1, cop.path.clear();
            }
        }
    }
}

// The ways out for someone at `asked` going `going`, the best first: each a place a run away,
// scored as someone running from the squad would score it (far from the nearest officer, out of
// the sight of as many as can be, a long clear run with room to go on after it, no doubling
// back for nothing). No two of them within fifty degrees of each other.
std::vector<glm::vec3> PoliceSquad::Escapes(const glm::vec3& asked, const glm::vec3& going, int count) const {
    // (Pressed against a wall one stands where the grid has no floor: from the nearest of it.)
    glm::vec3 from = asked;
    nav_.Nearest(asked, from, 3.0f);
    struct Way {
        float     score;
        glm::vec3 at, dir;
    };
    std::vector<Way> ways;
    const glm::vec3  way = SafeNormalize(Flatten(going), kFwd);
    for (int i = 0; i < 24; ++i) {
        const float     a = kTwoPi * static_cast<float>(i) / 24.0f;
        const glm::vec3 dir{std::cos(a), 0.0f, std::sin(a)};
        for (float reach : {16.0f, 9.0f, 5.0f}) {
            const glm::vec3 at = from + dir * reach;
            if (!nav_.Walkable(at) || !nav_.LineClear(from, at)) continue;
            float nearest = 1e9f;
            int   alive = 0, blind = 0;
            for (const Cop& cop : cops_) {
                const Character* c = sim_.GetCharacter(cop.character);
                if (!c || !c->Alive()) continue;
                ++alive;
                nearest = std::min(nearest, Flat(c->Position(), at));
                blind += CoverMap::Clear(c->HeadWorld(), at + kUp * 1.2f, sim_.Physics()) ? 0 : 1;
            }
            // Room to go on from there: a corner is the end of a run.
            int open = 0;
            for (int k = 0; k < 8; ++k) {
                const float b = kTwoPi * static_cast<float>(k) / 8.0f;
                open += nav_.LineClear(at, at + glm::vec3(std::cos(b), 0.0f, std::sin(b)) * 11.0f) ? 1 : 0;
            }
            ways.push_back({std::min(nearest, 30.0f) + 14.0f * static_cast<float>(blind) / static_cast<float>(std::max(alive, 1)) + 1.6f * static_cast<float>(open) + 0.3f * reach + 5.0f * glm::dot(dir, way), at,
                            dir});
            break;
        }
    }
    std::sort(ways.begin(), ways.end(), [](const Way& x, const Way& y) { return x.score > y.score; });
    std::vector<glm::vec3> out, dirs;
    for (const Way& w : ways) {
        if (static_cast<int>(out.size()) >= count) break;
        bool apart = true;
        for (const glm::vec3& d : dirs) apart = apart && glm::dot(d, w.dir) < 0.64f;
        if (!apart) continue;
        out.push_back(w.at);
        dirs.push_back(w.dir);
    }
    return out;
}

glm::vec3 PoliceSquad::FleeFrom(const glm::vec3& from, const glm::vec3& going) const {
    const std::vector<glm::vec3> ways = Escapes(from, going, 1);
    return ways.empty() ? from : ways.front();
}

// ---- together ---------------------------------------------------------------------------------
int PoliceSquad::GunsUp(const Cop* but) const {
    int n = 0;
    for (const Cop& o : cops_) {
        if (&o == but || !o.sees) continue;
        if ((o.state == Cop::State::Peek && o.stateTime > 0.25f) || o.state == Cop::State::Open) ++n;
    }
    return n;
}

// An officer sets off across open ground: the hidden ones nearest to showing themselves do it
// now, so that the player has something else to mind.
void PoliceSquad::CallCover(Cop& mover) {
    if (sinceSeen_ > 1.5f || GunsUp(&mover) >= 2) return;
    int called = 0;
    for (int pass = 0; pass < 2 && called < 2; ++pass) {
        for (Cop& o : cops_) {
            if (&o == &mover || o.state != Cop::State::Hide || o.cover < 0 || called >= 2) continue;
            // (Not one just put down by a round past its head: called up again at once, it was
            // showing itself a fifth of a second later.)
            if (o.keepDown > 0.0f) continue;
            if ((pass == 0) != (o.role == Cop::Role::Base)) continue;  // the base of fire first
            const Character* oc = sim_.GetCharacter(o.character);
            if (!oc || oc->Reloading() || oc->Ammo() <= 0 || Hurt(*oc)) continue;
            o.timer = std::min(o.timer, 0.15f + 0.2f * static_cast<float>(called));
            ++called;
        }
    }
    if (called > 0) ++mover.coverCalls;
}

// Who stands where: an arc round the player, a side for each (see Police.h).
void PoliceSquad::Plan() {
    const Character& player = sim_.Player();
    const glm::vec3  vel    = Flatten(lastVel_);
    const float      speed  = glm::length(vel);
    // Running, and seen doing it: led. (Hysteresis: a step to one side is not running away.)
    const bool wasChasing = chasing_;
    chasing_              = sinceSeen_ < 1.5f && player.Alive() && speed > (chasing_ ? 1.8f : 3.0f);
    // A chase begun: whoever is on a way round the line of fire (found at the alarm, before the
    // player was seen running) takes the straight one to the same place.
    if (chasing_) chasedAt_ = clock_;
    if (chasing_ && !wasChasing) {
        for (Cop& cop : cops_) {
            const Character* c = sim_.GetCharacter(cop.character);
            if (!c || !c->Alive() || !cop.flanked || cop.path.empty() || (cop.state != Cop::State::ToCover && cop.state != Cop::State::Advance && cop.state != Cop::State::Chase)) continue;
            const glm::vec3 to = cop.goal;
            GoTo(cop, *c, to);
        }
    }
    auto ahead = [&](float seconds) {
        glm::vec3 at = lastKnown_ + vel * seconds, open;
        // (No further than they can get: not through a wall.)
        for (int i = 0; i < 4 && !nav_.LineClear(lastKnown_, at); ++i) at = lastKnown_ + (at - lastKnown_) * 0.6f;
        return nav_.Nearest(at, open, 3.0f) ? open : lastKnown_;
    };
    focus_ = chasing_ ? ahead(tuning.lead) : lastKnown_;
    const glm::vec3 cutFocus = chasing_ ? ahead(tuning.leadCut) : lastKnown_;
    // The officers on their feet, by where they stand round the focus.
    struct Slot {
        Cop*  cop;
        float angle;
    };
    std::vector<Slot> order;
    glm::vec3         middle(0.0f);
    for (Cop& cop : cops_) {
        const Character* c = sim_.GetCharacter(cop.character);
        if (!c || !c->Alive() || cop.state == Cop::State::Down) continue;
        middle += c->Position();
        order.push_back({&cop, 0.0f});
    }
    if (order.empty()) return;
    middle /= static_cast<float>(order.size());
    // The arc's own middle: where the squad is, seen from the focus. A runner's arc is behind them.
    glm::vec3 axis = SafeNormalize(Flatten(middle - focus_), kFwd);
    if (chasing_) axis = SafeNormalize(axis * 0.5f - vel / std::max(speed, 0.1f), axis);
    const glm::vec3 left = glm::cross(kUp, axis);
    for (Slot& s : order) {
        const glm::vec3 to = Flatten(sim_.GetCharacter(s.cop->character)->Position() - focus_);
        s.angle            = std::atan2(glm::dot(to, left), glm::dot(to, axis));
    }
    std::sort(order.begin(), order.end(), [](const Slot& a, const Slot& b) { return a.angle < b.angle; });
    const int   n    = static_cast<int>(order.size());
    // (Going in, the ends of the arc go round the sides: wider, and still short of two officers
    // facing each other across the player.)
    const float arc  = Radians(chasing_ ? tuning.arcChasing : order_ == SquadOrder::Escalate ? std::max(tuning.arc, 170.0f) : tuning.arc) * (n >= 3 ? 1.0f : 0.6f);
    for (int i = 0; i < n; ++i) {
        Cop&        cop = *order[static_cast<size_t>(i)].cop;
        const float a   = n == 1 ? 0.0f : arc * (static_cast<float>(i) / static_cast<float>(n - 1) - 0.5f);
        cop.sector      = axis * std::cos(a) + left * std::sin(a);
        const bool end  = n >= 3 && (i == 0 || i == n - 1);
        cop.role        = end ? (chasing_ ? Cop::Role::Cut : Cop::Role::Flank) : Cop::Role::Base;
        cop.focus       = cop.role == Cop::Role::Cut ? cutFocus : focus_;
        cop.block       = false;
    }
    // The ones sent ahead think as the runner does: where would someone run to from there, to be
    // rid of this squad, and where from there, and from there? That is the way they will go. Each
    // of the two takes one such way (the best, and the best that begins another way) and makes
    // for the first place on it that it can be at before the runner is: in front of them, not
    // behind. (With an officer there it is no longer a way out, and the next plan finds the next.)
    for (Cop& cop : cops_) cop.cutFor = std::max(0.0f, cop.cutFor - 0.35f);
    if (chasing_ && n >= 3) {
        constexpr float kRunner = 6.0f, kOfficer = 5.4f;  // m/s at a run
        // Who goes ahead: the two at the ends of the arc. But whoever has been going ahead goes on
        // doing it for a few seconds, wherever the arc's ends have got to meanwhile: an officer
        // told every third of a second to cut them off, then to take cover, then to cut them off
        // runs nowhere, in zigzags.
        Cop* ends[2] = {nullptr, nullptr};
        int  have_   = 0;
        for (const Slot& sl : order) {
            if (have_ < 2 && sl.cop->cutFor > 0.0f) ends[have_++] = sl.cop;
        }
        for (Cop* end : {order.front().cop, order.back().cop}) {
            if (have_ < 2 && end != ends[0] && end != ends[1]) ends[have_++] = end, end->cutFor = 3.2f;
        }
        for (const Slot& sl : order) {
            const bool cut = sl.cop == ends[0] || sl.cop == ends[1];
            if (cut && sl.cop->role != Cop::Role::Cut) sl.cop->role = Cop::Role::Cut, sl.cop->focus = cutFocus;
            if (!cut && sl.cop->role == Cop::Role::Cut) sl.cop->role = Cop::Role::Base, sl.cop->focus = focus_;
        }
        glm::vec3       at[2];
        bool            have[2] = {false, false};
        for (int first = 0; first < 2; ++first) {
            // The way: four runs of it, some eight or ten seconds of running.
            std::vector<glm::vec3> way;
            glm::vec3              from = lastKnown_, going = vel;
            for (int k = 0; k < 4; ++k) {
                const size_t                 pick = k == 0 ? static_cast<size_t>(first) : 0;
                const std::vector<glm::vec3> out  = Escapes(from, going, static_cast<int>(pick) + 1);
                if (out.size() <= pick) break;
                way.push_back(out[pick]);
                going = out[pick] - from;
                from  = out[pick];
            }
            if (way.empty()) continue;
            // Whichever of the two is better placed for this way takes it (the other, the other).
            Cop* cop = ends[first];
            if (first == 0) {
                const float a = Flat(sim_.GetCharacter(ends[0]->character)->Position(), way.back()), b = Flat(sim_.GetCharacter(ends[1]->character)->Position(), way.back());
                if (b < a) std::swap(ends[0], ends[1]), cop = ends[0];
            }
            const glm::vec3 pos = sim_.GetCharacter(cop->character)->Position();
            float           run = 0.0f;
            glm::vec3       prev = lastKnown_, place = way.back();
            for (const glm::vec3& w : way) {
                run += Flat(prev, w);
                prev = w;
                if (Flat(pos, w) / kOfficer + 0.4f < run / kRunner) {
                    place = w;
                    break;
                }
            }
            at[first]   = place;
            have[first] = true;
        }
        for (int i = 0; i < 2; ++i) {
            if (!have[i]) continue;
            ends[i]->focus = at[i];
            ends[i]->block = true;
        }
    }
}

void PoliceSquad::SetOrder(SquadOrder o) {
    if (o == order_) return;
    if (static const bool trace = std::getenv("LOCO_POLICE_TRACE") != nullptr; trace) {
        std::printf("## squad order: %s -> %s after %.1f s (clear sight %.1f s ago, %zu down lately)%c", Name(order_), Name(o), orderTime_, clearAgo_, fallen_.size(), 10);
    }
    order_     = o;
    orderTime_ = 0.0f;
    ++orders_[static_cast<int>(o)];
    for (Cop& cop : cops_) cop.suppress = false;
    // Going in: a third stays up to keep their head down, the ones with the best sight of them
    // (a sight now, from behind something, from the middle of the arc); the rest go.
    if (o == SquadOrder::Escalate) {
        std::vector<std::pair<float, Cop*>> who;
        for (Cop& cop : cops_) {
            if (cop.state == Cop::State::Down || cop.state == Cop::State::Drive) continue;
            const float score = (cop.sees ? 0.0f : 10.0f) + (cop.state == Cop::State::Hide || cop.state == Cop::State::Peek ? 0.0f : 4.0f) + (cop.role == Cop::Role::Base ? 0.0f : 2.0f) +
                                std::min(cop.unseenFor, 5.0f);
            who.push_back({score, &cop});
        }
        std::sort(who.begin(), who.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        const int n    = static_cast<int>(who.size());
        const int stay = n >= 2 ? std::max(1, (n + 1) / 3) : 0;
        for (int i = 0; i < n; ++i) {
            who[static_cast<size_t>(i)].second->suppress = i < stay;
            who[static_cast<size_t>(i)].second->thinkIn  = std::min(who[static_cast<size_t>(i)].second->thinkIn, 0.1f * static_cast<float>(i));  // (the ones who go, about now: not all in one tick)
        }
    }
    if (o == SquadOrder::FallBack) {
        for (Cop& cop : cops_) cop.pushing = false, cop.thinkIn = std::min(cop.thinkIn, 0.2f);
    }
}

// What the squad is under, once a second (see Police.h).
void PoliceSquad::Direct() {
    const Character& player = sim_.Player();
    while (!fallen_.empty() && clock_ - fallen_.front() > tuning.lostWithin) fallen_.erase(fallen_.begin());
    if (!tuning.director || !alerted_ || !player.Alive()) {
        SetOrder(SquadOrder::Normal);
        return;
    }
    int alive = 0;
    for (const Cop& cop : cops_) alive += cop.state != Cop::State::Down ? 1 : 0;
    if (alive == 0) {
        SetOrder(SquadOrder::Normal);  // (nobody left to give an order to)
        return;
    }
    const float share = static_cast<float>(fallen_.size()) / static_cast<float>(std::max(alive + static_cast<int>(fallen_.size()), 1));
    // (A grenade launcher in their hands: one round of it and a squad bunched up is half a squad.)
    const bool heavy = player.EquippedModel() == WeaponModel::GrenadeLauncher;
    if (alive > 0 && (share >= tuning.lostShare - 1e-3f || heavy)) {
        SetOrder(SquadOrder::FallBack);
        return;
    }
    if (order_ == SquadOrder::FallBack && orderTime_ < tuning.fallBackMin) return;
    // A stand-off is something that happens to a squad that knows where they are and cannot get
    // a clear sight of them: not to one sweeping for someone lost, nor to one after a runner.
    if (searching_ || chasing_ || clearAgo_ < 1.0f) {
        SetOrder(SquadOrder::Normal);
        return;
    }
    switch (order_) {
        case SquadOrder::Escalate:
            if (orderTime_ >= tuning.escalateFor) SetOrder(SquadOrder::Normal), clearAgo_ = 0.0f;  // (it came to nothing: a stand-off is counted again from now)
            break;
        case SquadOrder::Lull:
            if (orderTime_ >= tuning.lullFor) SetOrder(SquadOrder::Escalate);
            break;
        default:
            SetOrder(clearAgo_ >= tuning.lullAfter ? SquadOrder::Lull : SquadOrder::Normal);
            break;
    }
}

// ---- cars -------------------------------------------------------------------------------------
namespace {
int DriversDoor(const Car& car) {
    for (const CarSeat& seat : car.model->seats) {
        if (seat.driver) return seat.door;
    }
    return -1;
}
bool Usable(const Car& car) {
    return car.model && car.occupant[0] < 0 && DriversDoor(car) >= 0 && car.DoorPart(DriversDoor(car)) >= 0 && !car.vehicle.Telemetry().upsideDown && car.vehicle.EngineHealth() > 0.2f &&
           glm::length(car.vehicle.Velocity()) < 1.0f && (car.vehicle.Origin().rot * kUp).y > 0.8f;
}
}  // namespace

bool PoliceSquad::TakeCar(int index, int carIndex) {
    if (index < 0 || index >= static_cast<int>(cops_.size())) return false;
    Cop&       cop = cops_[static_cast<size_t>(index)];
    Character* c   = sim_.GetCharacter(cop.character);
    Car*       car = sim_.GetCar(carIndex);
    if (!c || !c->Alive() || c->State() != BodyState::Locomotion || !car || !Usable(*car) || cop.state == Cop::State::Drive) return false;
    for (const Cop& o : cops_) {
        if (&o != &cop && o.car == carIndex) return false;
    }
    glm::vec3 door;
    if (!nav_.Nearest(car->StandWorld(DriversDoor(*car)), door, 3.0f)) return false;
    if (std::getenv("LOCO_POLICE_TRACE")) std::printf("## car: officer %d takes car %d%c", cop.character, carIndex, 10);
    Enter(cop, Cop::State::Drive);
    cop.car     = carIndex;
    cop.leaving = false;
    cop.carFor  = 0.0f;
    cop.cover   = -1;
    cop.blind   = false;
    cop.path.clear();
    cop.stuckFor = cop.reverseFor = cop.stoppedFor = 0.0f;
    cop.timesStuckDriving = 0;
    ++cop.drives;
    alerted_ = true;
    return true;
}

// Someone getting away faster than legs go: the officers nearest the cars take them.
void PoliceSquad::Mount(float dt) {
    const Character& player = sim_.Player();
    const Car*       theirs = player.InVehicle() ? sim_.GetCar(player.CarIndex()) : nullptr;
    float            nearest = 1e9f;
    int              alive = 0, driving = 0;
    for (const Cop& cop : cops_) {
        const Character* c = sim_.GetCharacter(cop.character);
        if (!c || !c->Alive()) continue;
        ++alive;
        driving += cop.state == Cop::State::Drive ? 1 : 0;
        nearest = std::min(nearest, Flat(c->Position(), lastKnown_));
    }
    // In a car and going, or in one a long shot off; or on foot and further than anyone will run.
    // (On foot: running, and a street away from all of them. Across a yard, legs: six officers
    // who went for the cars every time someone ran sixty metres spent the chase at car doors.)
    const bool away = alerted_ && player.Alive() && sinceSeen_ < 8.0f &&
                      (theirs ? glm::length(theirs->vehicle.Velocity()) > 4.0f || nearest > 30.0f : chasing_ && nearest > 90.0f);
    awayFor_ = away ? std::min(awayFor_ + dt, 1.5f) : std::max(awayFor_ - dt, 0.0f);
    mountIn_ -= dt;
    if (!away || awayFor_ < 0.8f || mountIn_ > 0.0f) return;
    mountIn_ = 0.5f;
    // (Half of them at most: the rest hold where they are, for when the car comes round again.)
    for (int i = 0; i < sim_.CarCount() && driving < std::max(1, alive / 2); ++i) {
        const Car* car = sim_.GetCar(i);
        if (!car || car == theirs || !Usable(*car)) continue;
        bool taken = false;
        for (const Cop& o : cops_) taken = taken || o.car == i;
        if (taken) continue;
        const glm::vec3 door = car->StandWorld(DriversDoor(*car));
        int             who  = -1;
        float           best = 40.0f;
        for (size_t k = 0; k < cops_.size(); ++k) {
            const Cop&       cop = cops_[k];
            const Character* c   = sim_.GetCharacter(cop.character);
            if (!c || !c->Alive() || c->State() != BodyState::Locomotion || cop.state == Cop::State::Drive || cop.state == Cop::State::Flee || Hurt(*c)) continue;
            const float d = Flat(c->Position(), door);
            if (d < best) best = d, who = static_cast<int>(k);
        }
        if (who >= 0 && TakeCar(who, i)) ++driving;
    }
}

// The point `ahead` metres along a way from `from` (the way's end, if it is shorter).
glm::vec3 PoliceSquad::Along(const std::vector<glm::vec3>& path, size_t& leg, const glm::vec3& from, float ahead) {
    if (path.empty()) return from;
    // (The corners already passed: nearer than a car's length, or behind the next one.)
    while (leg + 1 < path.size() && (Flat(from, path[leg]) < 2.5f || glm::dot(Flatten(path[leg] - from), Flatten(path[leg + 1] - path[leg])) < 0.0f)) ++leg;
    glm::vec3 at = from;
    for (size_t i = std::min(leg, path.size() - 1); i < path.size(); ++i) {
        const float d = Flat(at, path[i]);
        if (d >= ahead) return at + Flatten(path[i] - at) * (ahead / d);
        ahead -= d;
        at = path[i];
    }
    return path.back();
}

DriveInput PoliceSquad::SteerAt(const Car& car, const glm::vec3& aim, float want) {
    DriveInput      d;
    const glm::vec3 local = car.vehicle.ToCar(aim);                 // (x left, z forward)
    const float     speed = car.vehicle.Telemetry().speed;
    const float     angle = std::atan2(local.x, std::max(local.z, 0.01f)) + (local.z < 0.0f ? (local.x >= 0.0f ? 1.2f : -1.2f) : 0.0f);
    d.steer = std::clamp(angle * 1.6f, -1.0f, 1.0f);
    if (want < 0.3f) {
        // To a stand: the brake while it rolls, then held.
        if (speed > 0.8f) d.backward = std::clamp(speed * 0.4f, 0.3f, 1.0f);
        else if (speed < -0.8f) d.forward = std::clamp(-speed * 0.4f, 0.3f, 1.0f);
        else d.handbrake = 1.0f;
        return d;
    }
    if (speed < want - 0.4f) d.forward = std::clamp((want - speed) * 0.3f, 0.2f, 1.0f);
    else if (speed > want + 1.2f) d.backward = std::clamp((speed - want) * 0.25f, 0.0f, 1.0f);
    return d;
}

// The officer and its car, from the walk to it until it is out of it again.
void PoliceSquad::Ride(Cop& cop, Character& c, CharacterInput& in, float dt) {
    Car* car = sim_.GetCar(cop.car);
    cop.carFor += dt;
    static const bool trace = std::getenv("LOCO_POLICE_TRACE") != nullptr;
    auto quit = [&](const char* why) {
        if (trace) std::printf("## car: officer %d leaves car %d after %.1f s: %s%c", cop.character, cop.car, cop.carFor, why, 10);
        cop.path.clear();
        Enter(cop, Cop::State::Idle);
        cop.thinkIn = 0.0f;
    };
    in.dropAim = true;
    const CarPhase phase = c.VehiclePhase();
    if (!car) return quit("no such car");
    if (phase == CarPhase::None) {
        // On foot: out of it again, or not yet in.
        if (cop.leaving) return quit("out of it");
        if (c.State() != BodyState::Locomotion) return quit("knocked off its feet");
        if (!Usable(*car)) return quit("the car is no use, or taken");
        if (cop.carFor > 16.0f) return quit("too long getting to it");
        // (Whoever it was going after is on foot a few steps off: legs will do.)
        if (!sim_.Player().InVehicle() && sinceSeen_ < 2.0f && Flat(c.Position(), lastKnown_) < 25.0f) return quit("the player is on foot and near");
        const glm::vec3 door = car->StandWorld(DriversDoor(*car));
        if (Flat(c.Position(), door) < 4.5f) {
            // (The last steps, the door and the seat are the character's own.)
            cop.path.clear();
            if (!c.StartEnterCar(7.0f, cop.car)) return quit("no door to it");
            return;
        }
        if (cop.path.empty() || cop.leg >= cop.path.size()) {
            glm::vec3 at;
            if (!nav_.Nearest(door, at, 3.0f) || !GoTo(cop, c, at, false)) return quit("no way to its door");
        }
        Follow(cop, c, in, true, dt);
        if (cop.state != Cop::State::Drive) return;
        in.sprint = Flat(c.Position(), door) > 7.0f;
        return;
    }
    if (phase != CarPhase::Seated) return;  // (getting in, getting out)
    if (!c.Driving()) {
        in.vehicle = true, cop.leaving = true;
        return;
    }
    Drive(cop, c, *car, in, dt);
}

void PoliceSquad::Drive(Cop& cop, Character& c, Car& car, CharacterInput& in, float dt) {
    (void)c;
    const Character& player = sim_.Player();
    const Car*       theirs = player.InVehicle() ? sim_.GetCar(player.CarIndex()) : nullptr;
    const Xform      origin = car.vehicle.Origin();
    const glm::vec3  pos    = origin.pos;
    const float      speed  = car.vehicle.Telemetry().speed;
    const float      dist   = Flat(pos, lastKnown_);
    cop.driven += std::abs(speed) * dt;
    cop.fastest = std::max(cop.fastest, std::abs(speed));
    cop.sinceStuck += dt;
    if (cop.sinceStuck > 8.0f) cop.timesStuckDriving = 0;
    // Out: near enough to someone on foot; beside a car that has stopped; or when the car is no
    // more use (on its roof, its engine gone, stuck for good), or there is nobody to go after.
    const bool theirStopped = theirs && glm::length(theirs->vehicle.Velocity()) < 1.5f;
    cop.stoppedFor = theirStopped ? cop.stoppedFor + dt : 0.0f;
    bool out = !player.Alive() || car.vehicle.Telemetry().upsideDown || car.vehicle.EngineHealth() <= 0.05f || cop.timesStuckDriving >= 4 || sinceSeen_ > 20.0f;
    if (!theirs) out = out || dist < (cop.sees ? 17.0f : 9.0f);
    else out = out || (cop.stoppedFor > 1.2f && dist < 12.0f);
    if (out || cop.leaving) {
        if (static const bool trace = std::getenv("LOCO_POLICE_TRACE") != nullptr; trace && !cop.leaving && std::abs(speed) < 1.0f) {
            std::printf("## car: officer %d stops car %d: alive %d roof %d engine %.2f stuck %d unseen %.1f s, player in car %d (stopped %.1f s), %.1f m off, sees %d%c", cop.character, cop.car, player.Alive() ? 1 : 0,
                        car.vehicle.Telemetry().upsideDown ? 1 : 0, car.vehicle.EngineHealth(), cop.timesStuckDriving, sinceSeen_, theirs ? 1 : 0, cop.stoppedFor, dist, cop.sees ? 1 : 0, 10);
        }
        car.vehicle.SetInput(SteerAt(car, pos + origin.rot * kFwd * 5.0f, 0.0f));
        if (std::abs(speed) < 1.0f) in.vehicle = true, cop.leaving = true;
        return;
    }
    // Where to: them; in a car, where they will be when it gets there.
    glm::vec3 to = lastKnown_;
    if (theirs) to += Flatten(lastVel_) * std::min(dist / std::max(std::abs(speed), 8.0f), 1.2f);
    cop.replanIn -= dt;
    if (cop.replanIn <= 0.0f) {
        cop.replanIn = 0.4f;
        cop.leg      = 0;
        cop.path.clear();
        glm::vec3 a, b;
        if (carNav_.Nearest(pos, a, 5.0f) && carNav_.Nearest(to, b, 10.0f)) carNav_.FindPath(a, b, cop.path);
    }
    const float     ahead = std::clamp(4.5f + 0.55f * std::abs(speed), 5.0f, 11.0f);
    const glm::vec3 aim   = cop.path.empty() ? to : Along(cop.path, cop.leg, pos, ahead);
    const glm::vec3 local = car.vehicle.ToCar(aim);
    const float     angle = std::abs(std::atan2(local.x, std::max(local.z, 0.01f)));
    // As fast as the bend allows; slowing for where it will stop.
    float want = std::clamp(13.0f - 11.0f * angle, 4.0f, 13.0f);
    if (!theirs) want = std::min(want, 3.0f + std::sqrt(2.0f * 4.0f * std::max(dist - 15.0f, 0.0f)));
    else if (theirStopped) want = std::min(want, 2.0f + std::sqrt(2.0f * 4.0f * std::max(dist - 9.0f, 0.0f)));
    // Behind a car that is going, it sits a few lengths off at the car's own pace (it is there to
    // stay with it until it stops, not to be in its boot at the first bend).
    if (theirs && !theirStopped) want = std::clamp(glm::length(theirs->vehicle.Velocity()) + (dist - 11.0f) * 0.6f, 0.0f, want);
    // What is ahead of its nose: a wall, a car, a crate; and anybody on foot.
    const float     nose  = car.model->boundsMax.z, half = 0.5f * (car.model->boundsMax.x - car.model->boundsMin.x);
    const float     look  = std::clamp(2.0f + std::abs(speed) * 0.8f, 3.0f, 13.0f);
    const glm::vec3 fwd   = origin.rot * kFwd, left = origin.rot * glm::vec3(1.0f, 0.0f, 0.0f);
    const glm::vec3 turn  = glm::normalize(fwd + left * (car.vehicle.Input().steer * 0.35f));
    float           room  = look;
    for (float side : {0.0f, 0.75f, -0.75f}) {
        const glm::vec3 from = car.vehicle.ToWorld({side * half, 0.55f, nose + 0.12f});
        RayHit          hit;
        if (sim_.Physics().Raycast(from, from + turn * look, hit, Layer::Static | Layer::Vehicle | Layer::Prop) && hit.body != car.vehicle.Body()) room = std::min(room, hit.fraction * look);
    }
    // (Anybody: where they are and where they will be in half a second, straight ahead and on the
    // way the wheel is turned.)
    const glm::vec3 noseAt = car.vehicle.ToWorld({0.0f, 0.0f, nose}), turnLeft = glm::cross(kUp, turn);
    bool            behind = false;
    for (const auto& other : sim_.Characters()) {
        if (!other || other.get() == &c || !other->Alive() || other->InVehicle()) continue;
        for (const glm::vec3& where : {other->Position(), other->Position() + Flatten(other->Velocity()) * 0.5f}) {
            const glm::vec3 at = car.vehicle.ToCar(where);
            if (at.z > nose - 0.6f && at.z < nose + look && std::abs(at.x) < half + 0.8f) room = std::min(room, std::max(at.z - nose, 0.0f));
            const glm::vec3 rel = Flatten(where - noseAt);
            const float     on  = glm::dot(rel, turn);
            if (on > -0.6f && on < look && std::abs(glm::dot(rel, turnLeft)) < half + 0.8f) room = std::min(room, std::max(on, 0.0f));
            behind = behind || (at.z < car.model->boundsMin.z + 0.6f && at.z > car.model->boundsMin.z - 3.5f && std::abs(at.x) < half + 0.8f);
        }
    }
    if (room < look) want = std::min(want, std::max(room - 1.4f, 0.0f) * 1.6f);
    // Other cars: one ahead that it would meet in the next second or so is given way to.
    const glm::vec3 mine = car.vehicle.Velocity();
    for (int k = 0; k < sim_.CarCount(); ++k) {
        const Car* o = sim_.GetCar(k);
        if (!o || o == &car) continue;
        const glm::vec3 at = car.vehicle.ToCar(o->vehicle.Origin().pos);
        if (at.z < 0.0f || glm::length(at) > 26.0f) continue;
        for (float t : {0.4f, 0.8f, 1.2f}) {
            if (glm::length(Flatten(pos + mine * t - (o->vehicle.Origin().pos + o->vehicle.Velocity() * t))) > 3.6f) continue;
            want = std::min(want, std::max(glm::dot(o->vehicle.Velocity(), fwd) - 1.0f, 0.0f));
            break;
        }
    }
    // Feelers out to each side of the way ahead: it keeps off what it would brush past, and takes
    // the bend slower.
    float feel[2] = {look, look};
    for (int k = 0; k < 2; ++k) {
        const float     side = k == 0 ? 1.0f : -1.0f;
        const glm::vec3 from = car.vehicle.ToWorld({side * half, 0.55f, nose - 0.2f});
        const glm::vec3 dir  = glm::normalize(turn + turnLeft * (side * 0.5f));
        RayHit          hit;
        if (sim_.Physics().Raycast(from, from + dir * (look * 0.6f), hit, Layer::Static | Layer::Vehicle | Layer::Prop) && hit.body != car.vehicle.Body()) feel[k] = hit.fraction * look * 0.6f;
    }
    DriveInput d = SteerAt(car, aim, std::min(want, 3.0f + 1.4f * std::min(feel[0], feel[1])));
    if (std::min(feel[0], feel[1]) < look * 0.6f) d.steer = std::clamp(d.steer + (feel[0] - feel[1]) / (look * 0.6f) * 0.9f, -1.0f, 1.0f);
    // Got nowhere: back out of it, the wheel the other way, and try again.
    if (cop.reverseFor > 0.0f) {
        cop.reverseFor -= dt;
        d           = DriveInput{};
        d.backward  = 0.75f;
        d.steer     = -cop.reverseSteer;
        // (Nor backwards into anything.)
        RayHit          hit;
        const glm::vec3 from = car.vehicle.ToWorld({0.0f, 0.55f, car.model->boundsMin.z - 0.12f});
        if (sim_.Physics().Raycast(from, from - fwd * 2.0f, hit, Layer::Static | Layer::Vehicle | Layer::Prop) && hit.body != car.vehicle.Body()) cop.reverseFor = 0.0f;
        if (behind) cop.reverseFor = 0.0f, d = SteerAt(car, aim, 0.0f);  // (nor over anybody)
    } else {
        cop.stuckFor = std::abs(speed) < 0.5f ? cop.stuckFor + dt : 0.0f;
        if (cop.stuckFor > (room < 1.8f ? 0.35f : 1.3f)) {
            cop.stuckFor     = 0.0f;
            cop.reverseFor   = 1.6f;
            // (The nose is to come round to the side with more room; with as much on both, to where it is going.)
            cop.reverseSteer = std::abs(feel[0] - feel[1]) > 0.5f ? (feel[0] > feel[1] ? 1.0f : -1.0f) : std::abs(d.steer) > 0.2f ? (d.steer > 0.0f ? 1.0f : -1.0f) : (Rand() < 0.5f ? 1.0f : -1.0f);
            cop.sinceStuck   = 0.0f;
            ++cop.timesStuckDriving;
            if (static const bool trace = std::getenv("LOCO_POLICE_TRACE") != nullptr; trace) {
                std::printf("## car: officer %d stuck in car %d at %.1f %.1f (time %d), room %.1f of %.1f, want %.1f, way of %zu%c", cop.character, cop.car, pos.x, pos.z, cop.timesStuckDriving, room, look, want, cop.path.size(), 10);
            }
        }
    }
    car.vehicle.SetInput(d);
}

// ---- grenades ---------------------------------------------------------------------------------
// Somewhere out of a blast's reach: behind something that stands between, if there is any within
// a short run; else straight away from it.
bool PoliceSquad::FleeFrom(Cop& cop, const Character& c, const glm::vec3& danger, float radius, float until) {
    const glm::vec3 pos = c.Position(), eye = danger + kUp * 0.3f;
    const auto&     points = covers_.Points();
    glm::vec3       goal = pos;
    int             cover = -1;
    // (Not one it would still be running to when it goes off: at 4 m/s, as fast as an officer runs
    // from one (police_grenade), and a third of a second to set off. `until`: when it goes off.)
    auto inTime = [&](float run) { return run / 4.0f + 0.35f <= until; };
    std::vector<std::pair<float, int>> near_;
    for (size_t i = 0; i < points.size(); ++i) {
        const CoverPoint& p = points[i];
        const float       run = Flat(p.pos, pos), off = Flat(p.pos, danger);
        if (run > 12.0f || off < radius * 0.7f || off < Flat(pos, danger) - 1.0f || !inTime(run)) continue;
        // (Run towards it and past it is no way to get clear of it.)
        if (glm::dot(SafeNormalize(Flatten(p.pos - pos), kFwd), SafeNormalize(Flatten(danger - pos), kFwd)) > 0.3f) continue;
        bool taken = false;
        for (const Cop& o : cops_) taken = taken || (&o != &cop && o.cover == static_cast<int>(i));
        if (taken || !CoverMap::Hides(p, eye, sim_.Physics())) continue;
        near_.push_back({run, static_cast<int>(i)});
    }
    // The soonest reached of the nearest few, by the way there and not by the straight line (one
    // beyond a wall is a run round it), and from the way it is going: at a run the other way, it
    // has to stop and turn first (6 m/s each second: a run of 5.8 m/s turned round took a second).
    std::sort(near_.begin(), near_.end());
    std::vector<glm::vec3> way;
    const glm::vec3        vel  = Flatten(c.Velocity());
    float                  soon = 1e30f;
    for (size_t k = 0; k < near_.size() && k < 4; ++k) {
        const glm::vec3& at = points[static_cast<size_t>(near_[k].second)].pos;
        if (!nav_.FindPath(pos, at, way) || way.empty()) continue;
        const float against = std::max(0.0f, -glm::dot(vel, SafeNormalize(Flatten(way.front() - pos), kFwd)));
        const float run     = NavGrid::Length(way, pos) + 4.0f * against / 6.0f;  // (as metres at a run)
        if (!inTime(run) || run >= soon) continue;
        soon = run, goal = at, cover = near_[k].second;
    }
    if (cover < 0) {
        const glm::vec3 away = SafeNormalize(Flatten(pos - danger), -c.Forward());
        for (float turn : {0.0f, 0.5f, -0.5f, 1.0f, -1.0f, 1.5f, -1.5f}) {
            const glm::vec3 dir = glm::angleAxis(turn, kUp) * away;
            glm::vec3       at;
            if (!nav_.Nearest(danger + dir * (radius + 4.0f), at, 2.5f) || !nav_.LineClear(pos, at)) continue;
            goal = at;
            break;
        }
    }
    if (Flat(goal, pos) < 0.5f || !GoTo(cop, c, goal, false)) return false;
    cop.cover    = cover;
    cop.fleeFrom = danger;
    cop.fleeFor  = until + 0.6f;  // (and a little after)
    cop.blind    = false;
    ++cop.fled;
    Enter(cop, Cop::State::Flee);
    Feel(cop, Stimulus::Grenade);
    return true;
}

// Every grenade there is: where it will burst (where it lies, or where its flight ends), and who
// is within its reach and knows of it.
void PoliceSquad::WatchGrenades() {
    for (const Grenade& g : sim_.Grenades()) {
        const float radius = g.weapon.blastRadius;
        if (radius <= 0.0f) continue;
        // Where: a dud lies where it is until its fuse runs out; one in flight goes on to the ground.
        glm::vec3 at = g.pos, vel = g.vel;
        float     until = std::max(g.weapon.fuse - g.age, 0.0f);
        if (!g.dud && glm::length(vel) > 3.0f) {
            float t = 0.0f;
            for (; t < 1.6f && at.y > nav_.Ground() + 0.1f; t += 0.04f) vel.y -= 9.81f * 0.04f, at += vel * 0.04f;
            until = std::min(until, t);
        }
        if (until < 0.15f) continue;  // (no time to do anything about it)
        for (Cop& cop : cops_) {
            Character* c = sim_.GetCharacter(cop.character);
            if (!c || !c->Alive() || c->State() != BodyState::Locomotion) continue;
            if (cop.state == Cop::State::Flee && Flat(cop.fleeFrom, at) < 3.0f) {
                // Running from it already. It rolls: is where it runs to still out of its reach?
                const bool hidden = cop.cover >= 0 && CoverMap::Hides(covers_.Points()[static_cast<size_t>(cop.cover)], at + kUp * 0.3f, sim_.Physics());
                if (hidden || Flat(cop.goal, at) > radius + 0.8f || Flat(cop.fleeFrom, at) < 0.5f) continue;
            }
            const float d = Flat(c->Position(), at);
            if (d > radius + 2.5f) continue;
            // It knows of it: it is near enough to hear it land, or sees it.
            if (d > 9.0f && !CoverMap::Clear(c->HeadWorld(), g.pos, sim_.Physics())) continue;
            FleeFrom(cop, *c, at, radius, until);
        }
    }
}

// ---- where to go ------------------------------------------------------------------------------
void PoliceSquad::BadRoute(const glm::vec3& at) {
    for (glm::vec4& b : bad_) {
        if (glm::length(glm::vec2(b.x - at.x, b.y - at.z)) < tuning.badRadius) {
            b.z += 1.0f;  // (the same place again: it is worse, not a second place)
            return;
        }
    }
    bad_.push_back({at.x, at.z, 1.0f, 0.0f});
}

PathCost PoliceSquad::FlankCost(const glm::vec3& from) const {
    PathCost cost;
    // (LOCO_FLANK=0: never, whatever the tuning says; =noline, =nospots: without that part. Any
    // scenario run both ways.)
    static const std::string how = [] { const char* v = std::getenv("LOCO_FLANK"); return std::string(v ? v : ""); }();
    if (!tuning.flank || how == "0") return cost;
    // (Not after a runner: ahead of one it is the time that counts, and one running is not lying in
    // wait along a line of fire.)
    // (Nor for a moment after: one who stops a second to shoot runs on.)
    if (alerted_ && !chasing_ && clock_ - chasedAt_ > tuning.flankAfterChase && how != "noline") cost.a = {lastKnown_.x, lastKnown_.z}, cost.b = {from.x, from.z}, cost.radius = tuning.flankRadius, cost.weight = tuning.flankWeight;
    if (how != "nospots") {
        for (const glm::vec4& b : bad_) cost.spots.push_back({b.x, b.y, tuning.badRadius, tuning.badWeight * b.z});
    }
    return cost;
}

bool PoliceSquad::GoTo(Cop& cop, const Character& c, const glm::vec3& goal, bool flank) {
    cop.leg = 0;
    cop.path.clear();
    ++cop.repaths;
    int  looked = 0;
    bool found;
    {
        Clock clock{thinking_.pathMs};
        // (Not round the line of fire when it runs for anything that hides it: by the shortest way.)
        PathCost cost = FlankCost(c.Position());
        // (In a rage it goes more nearly straight at them: three tenths of the way round, furious.)
        cost.weight *= 1.0f - 0.7f * std::clamp(cop.angerHeld, 0.0f, 1.0f);
        cop.flanked  = flank && cop.pinned <= 0.0f && cost.Any();
        found        = nav_.FindPath(c.Position(), goal, cop.path, &looked, cop.flanked ? &cost : nullptr);
        // A way round is worth a walk half as long again as the shortest, no more: where every way in
        // crosses the line (the player in a corner), it is the shortest way.
        if (found && cop.flanked) {
            const float round = NavGrid::Length(cop.path, c.Position());
            std::vector<glm::vec3> shortest;
            if (round > tuning.flankLonger * Flat(goal, c.Position()) + 2.0f && nav_.FindPath(c.Position(), goal, shortest) &&
                round > tuning.flankLonger * NavGrid::Length(shortest, c.Position()) + 2.0f) {
                cop.path.swap(shortest), cop.flanked = false;
                ++cop.flankRefused;
            }
        }
    }
    ++thinking_.paths, thinking_.expanded = std::max(thinking_.expanded, looked);
    if (!found) return false;
    cop.goal         = cop.path.back();
    cop.longWay      = NavGrid::Length(cop.path, c.Position()) > 14.0f;
    cop.progressFrom = c.Position();
    cop.progressIn   = 1.2f;
    return true;
}

// The best place of cover for where the danger is. `mustSee`: only places with a line of fire.
// `closer`: nearer the player than it is now (the squad is closing in).
bool PoliceSquad::ChooseCover(Cop& cop, const Character& c, bool mustSee, bool closer) {
    Clock           clock{thinking_.coverMs};
    const auto&     points = covers_.Points();
    const glm::vec3 pos    = c.Position(), eye = ThreatEye(), chest = lastKnown_ + kUp * 1.2f;
    const float     mine   = Flat(pos, lastKnown_);
    const float     ideal  = Range(cop, c);
    // Where the others are, as seen from the player: to come at them from another side.
    glm::vec3 others(0.0f);
    int       n = 0;
    for (const Cop& o : cops_) {
        if (&o == &cop || o.state == Cop::State::Down) continue;
        const Character* oc = sim_.GetCharacter(o.character);
        if (!oc) continue;
        const glm::vec3 at = o.cover >= 0 ? points[static_cast<size_t>(o.cover)].pos : oc->Position();
        others += SafeNormalize(Flatten(at - lastKnown_), kFwd);
        ++n;
    }
    if (n > 0) others = SafeNormalize(others, kFwd);
    struct Candidate {
        float cost;
        int   index;
    };
    std::vector<Candidate> list;
    for (size_t i = 0; i < points.size(); ++i) {
        if (static_cast<int>(i) == cop.shunned && cop.shunFor > 0.0f) continue;
        const CoverPoint& p  = points[i];
        const float       dp = Flat(p.pos, lastKnown_), dm = Flat(p.pos, pos);
        if (dm > 45.0f || dp < tuning.nearest) continue;
        // (Too far off to fight from: taken only on the way in, as a place that brings it nearer.)
        if (dp > tuning.furthest && dp > mine - 6.0f) continue;
        if (closer && dp > mine - 2.0f) continue;
        // The obstacle has to be between the place and the danger, more or less.
        const glm::vec3 toThreat = SafeNormalize(Flatten(lastKnown_ - p.pos), kFwd);
        // (Something low is shot over, so it has to be across the line; a high thing is shot past.)
        if (glm::dot(toThreat, p.wall) < (p.low ? 0.5f : 0.25f)) continue;
        // Not somebody else's, nor at their elbow.
        bool taken = false;
        for (const Cop& o : cops_) {
            if (&o == &cop || o.state == Cop::State::Down || o.cover < 0) continue;
            if (o.cover == static_cast<int>(i) || Flat(points[static_cast<size_t>(o.cover)].pos, p.pos) < 2.2f) taken = true;
        }
        if (taken) continue;
        float cost = dm * 1.0f + std::abs(dp - ideal) * 0.45f;
        if (dp > cop.reach * 0.85f) cost += (dp - cop.reach * 0.85f) * 1.5f;  // out of its weapon's reach: worth little
        // A place that does not put it between the player and the place it comes from.
        const glm::vec3 fromThreat = SafeNormalize(Flatten(p.pos - lastKnown_), kFwd);
        if (n > 0) cost += 3.0f * std::max(0.0f, glm::dot(fromThreat, others));  // beside the others: dearer; across from them: cheap
        // Its own side of the player (the squad's arc): the further round from it, the dearer.
        cost += 22.0f * (1.0f - glm::dot(SafeNormalize(Flatten(p.pos - cop.focus), fromThreat), cop.sector));
        // Ahead of a runner the place has to be near where they are going, not where they were.
        if (cop.role == Cop::Role::Cut) cost += 0.5f * Flat(p.pos, cop.focus);
        // Running at the player to reach it is no way to take cover.
        if (dp < mine * 0.5f && mine > 12.0f) cost += 6.0f;
        if (static_cast<int>(i) == cop.cover) cost -= 3.0f;  // where it is already: worth a little to stay
        list.push_back({cost, static_cast<int>(i)});
    }
    std::sort(list.begin(), list.end(), [](const Candidate& a, const Candidate& b) { return a.cost < b.cost; });
    // The rays, on the likeliest few only.
    int tried = 0, fallback = -1;
    for (const Candidate& cand : list) {
        if (++tried > 14) break;
        const CoverPoint& p = points[static_cast<size_t>(cand.index)];
        if (!CoverMap::Hides(p, eye, sim_.Physics())) continue;
        const bool sees = CoverMap::SeesFrom(p, chest, sim_.Physics());
        if (!sees) {
            if (fallback < 0) fallback = cand.index;
            if (mustSee || tried < 8) continue;  // a place it can shoot from is worth looking a little further for
        }
        cop.cover = cand.index;
        return true;
    }
    if (!mustSee && fallback >= 0) {
        cop.cover = fallback;
        return true;
    }
    return false;
}

// ---- what to do -------------------------------------------------------------------------------
void PoliceSquad::Think(Cop& cop, Character& c) {
    const auto t0 = std::chrono::steady_clock::now();
    thinking_     = {};
    cop.thinkIn   = Rand(0.30f, 0.45f);
    const auto&     points = covers_.Points();
    const glm::vec3 pos    = c.Position();
    const bool      knows  = sinceSeen_ < tuning.lostAfter;
    auto done = [&] {
        thinking_.ms = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
        if (thinking_.ms > thinkMs_) thinkMs_ = thinking_.ms, slowest_ = thinking_;
    };

    if (!knows) {
        // Nobody has seen them for a while: to where they were last, each from a side of its own.
        if (cop.state != Cop::State::Chase && cop.state != Cop::State::Search) {
            cop.cover = -1;
            const int       index = static_cast<int>(&cop - cops_.data());
            const float     angle = 2.399963f * static_cast<float>(index);  // the golden angle: spread whatever the number
            const glm::vec3 near_ = lastKnown_ + glm::vec3(std::cos(angle), 0.0f, std::sin(angle)) * (2.0f + 1.2f * static_cast<float>(index % 3));
            glm::vec3       goal;
            if (!nav_.Nearest(near_, goal, 5.0f)) goal = lastKnown_;
            // (Beside where they were, not beside it through a wall: a place that looks on it, or the place itself.)
            if (!CoverMap::Clear(goal + kUp * 1.5f, lastKnown_ + kUp * 1.2f, sim_.Physics()) && !nav_.Nearest(lastKnown_, goal, 3.0f)) goal = lastKnown_;
            else if (!CoverMap::Clear(goal + kUp * 1.5f, lastKnown_ + kUp * 1.2f, sim_.Physics())) nav_.Nearest(lastKnown_, goal, 3.0f);
            GoTo(cop, c, goal);
            Enter(cop, Cop::State::Chase);
        }
        done();
        return;
    }
    const float     dist = Flat(pos, lastKnown_);
    const glm::vec3 eye  = ThreatEye(), chest = lastKnown_ + kUp * 1.2f;
    // Sent ahead of a runner: no cover to cover for this one. Straight, at a run, to a place in
    // front of where they are going and to its own side of it; the place moves as they do.
    if (chasing_ && cop.role == Cop::Role::Cut) {
        glm::vec3 at;
        // (Its place: the way out it was given to shut, or, with none, ahead of them on its own side.)
        if (cop.block) at = cop.focus;
        else if (!nav_.Nearest(cop.focus + cop.sector * (tuning.idealRange * 0.6f), at, 4.0f)) at = cop.focus;
        // (The place moves as the runner does; the way to it is not thrown away for every metre it moves.)
        cop.retargetIn -= 0.35f;
        if (cop.state != Cop::State::Advance || cop.leg >= cop.path.size() || (Flat(cop.goal, at) > 6.0f && cop.retargetIn <= 0.0f)) {
            cop.retargetIn = 0.9f;
            if (GoTo(cop, c, at, false)) {  // (ahead of a runner it is the time that counts, not the way)
                if (cop.state != Cop::State::Advance) ++cop.vantages, Enter(cop, Cop::State::Advance);
                cop.cover = -1;
            }
        }
        if (cop.state == Cop::State::Advance) {
            done();
            return;
        }
    }
    // Gone up out of cover on someone who was not shooting back: on, and then out there standing
    // to shoot, for as long as that holds. Shot at, hurt or afraid, it is back to thinking of cover.
    if (cop.pushing) {
        // (Sent in, being shot at is what it was sent in against.)
        if ((sinceHeard_ < 2.0f && order_ != SquadOrder::Escalate) || (cop.fear >= 0.5f && DriveOf(cop) <= 0.2f) || cop.pinned > 0.0f || c.SinceHurt() < 1.5f || (cop.state != Cop::State::Advance && cop.state != Cop::State::Open)) {
            cop.pushing = false;
        } else {
            done();
            return;
        }
    }
    // Is the place it has still any good?
    bool keep = false;
    if (cop.cover >= 0 && (cop.state == Cop::State::Hide || cop.state == Cop::State::Peek || cop.state == Cop::State::ToCover)) {
        const CoverPoint& p  = points[static_cast<size_t>(cop.cover)];
        const float       dp = Flat(p.pos, lastKnown_);
        keep = CoverMap::Hides(p, eye, sim_.Physics()) && dp > tuning.nearest * 0.8f && dp < std::min(tuning.furthest * 1.15f, cop.reach);
        // (On its way to one further off than that: it is let get there, and goes on from it.)
        if (!keep && cop.state == Cop::State::ToCover && CoverMap::Hides(p, eye, sim_.Physics()) && dp > tuning.nearest * 0.8f) keep = true;
        // Shown twice running without a sight of them: this is not a place to shoot from. (Once,
        // a few steps from them: a room's doorway that sees nothing of the room is no use at all.)
        if (keep && cop.blindPeeks >= (dp <= tuning.closeHold ? 1 : 2)) keep = false;
        // They are running and it has lost them: no waiting behind a wall for them to come back.
        if (keep && chasing_ && cop.unseenFor > 1.0f && cop.state != Cop::State::ToCover) keep = false, cop.blindPeeks = 2;
        // The one sent ahead does not sit where the runner has already gone by.
        if (keep && cop.role == Cop::Role::Cut && cop.state != Cop::State::ToCover && glm::dot(SafeNormalize(Flatten(p.pos - cop.focus), cop.sector), cop.sector) < -0.2f) keep = false;
        // Falling back: a place well inside the range it now keeps is left for one further off.
        if (keep && order_ == SquadOrder::FallBack && cop.state != Cop::State::ToCover && dp < Range(cop, c) - 10.0f) keep = false;
    }
    // The squad closes in when nobody has had a sight for a moment: half of them move at a time.
    // (Not falling back.)
    bool closer = false;
    const bool fallBack = order_ == SquadOrder::FallBack;
    // Going in: the ones sent leave a place further off than the few steps they are to be at, for
    // the next one nearer, round their own side. (The ones staying cover them as they go.)
    if (keep && order_ == SquadOrder::Escalate && !cop.suppress && (cop.state == Cop::State::Hide || cop.state == Cop::State::Peek) && cop.stateTime > 0.5f &&
        Flat(points[static_cast<size_t>(cop.cover)].pos, lastKnown_) > tuning.nearRange + 4.0f)
        closer = true, keep = false;
    if (keep && !fallBack && sinceSeen_ > 1.6f && cop.state == Cop::State::Hide && cop.stateTime > 0.8f) {
        int moving = 0, alive = 0;
        for (const Cop& o : cops_) {
            if (o.state == Cop::State::Down) continue;
            ++alive;
            if (o.state == Cop::State::ToCover || o.state == Cop::State::Chase) ++moving;
        }
        // (By turns: while it goes, someone stays with a weapon up, if anyone has a sight at all.)
        if (moving * 2 < alive && (GunsUp(&cop) >= 1 || sinceSeen_ > 2.5f)) closer = true, keep = false;
    }
    // Behind cover a long shot off, with the player in the open and not shooting back: the calm
    // ones leave it and go up to a fair range, a few at a time, the rest firing from where they
    // are. (Six officers who sit forty metres off with pistols have the player pinned and are
    // never going to hit them.)
    // (Only then: from further than a pistol is any use at, or with their rounds going wide of
    // them for a while. A squad that is hitting someone from behind cover stays behind it.)
    const bool wasted = firedLately_ >= 8.0f && struckLately_ < 0.12f * firedLately_;
    if (keep && !fallBack && !cop.suppress && !tuning.holdFire && cop.cover >= 0 && cop.state == Cop::State::Hide && (cop.fear < 0.5f || DriveOf(cop) > 0.2f) && sinceHeard_ > 3.5f && sinceSeen_ < 1.0f &&
        Flat(points[static_cast<size_t>(cop.cover)].pos, lastKnown_) > tuning.idealRange + 11.0f && (wasted || Flat(points[static_cast<size_t>(cop.cover)].pos, lastKnown_) > 32.0f) && GunsUp(&cop) >= 1) {
        int out = 0;
        for (const Cop& o : cops_) out += &o != &cop && (o.state == Cop::State::Open || o.state == Cop::State::Advance) ? 1 : 0;
        glm::vec3 at;
        if (out < 3 && ChooseVantage(cop, c, at) && GoTo(cop, c, at)) {
            ++cop.pushes;
            cop.cover   = -1;
            cop.storm   = false;
            cop.pushing = true;
            Enter(cop, Cop::State::Advance);
            CallCover(cop);
            done();
            return;
        }
    }
    // They are running and getting away: no sitting behind a wall a long shot off. On, to the
    // next place nearer where they are going.
    if (keep && !fallBack && chasing_ && cop.cover >= 0 && cop.state != Cop::State::ToCover &&
        Flat(points[static_cast<size_t>(cop.cover)].pos, cop.focus) > tuning.idealRange + 9.0f) {
        // Shot at as they go, it is by bounds: half of them on the move at a time, the rest behind
        // what they have, shooting. (All six running after someone who turns and fires were all
        // six in the open at once.)
        bool go = true;
        if (sinceHeard_ < 3.0f) {
            int moving = 0, alive = 0;
            for (const Cop& o : cops_) {
                if (o.state == Cop::State::Down) continue;
                ++alive;
                moving += o.state == Cop::State::ToCover || o.state == Cop::State::Advance || o.state == Cop::State::Open ? 1 : 0;
            }
            go = moving * 2 < alive;
        }
        if (go) closer = true, keep = false;
    }
    if (keep) {
        done();
        return;
    }
    const int had = cop.cover;
    // (On its way to a line of fire, or with one in the open: only cover that keeps it is worth leaving for.)
    // (Shot at, out there: behind anything that hides it, now; the line of fire is found after.)
    const bool underFire = (sinceHeard_ < 3.0f && !chasing_) || cop.pinned > 0.0f;
    // Found where it was looking for them, and not shot at: a place that gives up the sight of
    // them is a retreat, not cover. (Found in a room at six metres, all three in the hut went
    // back out behind walls that see nothing of it, and fired four rounds in eight seconds.)
    const bool found     = cop.state == Cop::State::Search && !underFire;
    const bool mustSee   = cop.blindPeeks >= (dist <= tuning.closeHold ? 1 : 2) || closer || found || (!underFire && (cop.state == Cop::State::Advance || (cop.state == Cop::State::Open && cop.sees)));
    const bool goingIn   = closer && order_ == SquadOrder::Escalate && !cop.suppress;
    // Face to face at a few metres with someone who is not shooting at it, and a sight of them:
    // it keeps that sight and fights from where it stands, the weapon on them. (Found in the back
    // room, the ones in the hut each left a doorway that saw them for a cover point that did not:
    // nobody saw them for 2.7 s of 8, and weapons were up at walls.)
    if (cop.seesChest && !underFire && dist <= tuning.closeHold && cop.state != Cop::State::Hide && cop.state != Cop::State::Peek && cop.state != Cop::State::ToCover) {
        if (cop.state != Cop::State::Open) {
            cop.cover = -1;
            cop.path.clear();
            Enter(cop, Cop::State::Open);
            cop.strafeIn = 0.0f;
            ++cop.closeHolds;
        }
        done();
        return;
    }
    if (ChooseCover(cop, c, mustSee, closer) || (closer && !goingIn && ChooseCover(cop, c, false, false))) {
        cop.blindPeeks = 0;
        if (cop.cover != had || cop.state == Cop::State::Open || cop.state == Cop::State::Idle || cop.state == Cop::State::Chase || cop.state == Cop::State::Search) {
            if (GoTo(cop, c, points[static_cast<size_t>(cop.cover)].pos)) {
                if (cop.cover != had) ++cop.coversTaken;
                Enter(cop, Cop::State::ToCover);
                CallCover(cop);
                done();
                return;
            }
            // No way there: not that one again for a while.
            cop.shunned = cop.cover, cop.shunFor = 6.0f, cop.cover = -1;
        } else {
            done();
            return;
        }
    }
    // Sent in, and no cover nearer with a line of fire: to open floor that has one, a few steps
    // off them, round its own side, and on until it is there (a head over a wall is in sight all
    // the way: that is not what it was sent for).
    if (goingIn) {
        glm::vec3 at;
        if (ChooseVantage(cop, c, at) && Flat(at, lastKnown_) < dist - 2.0f && GoTo(cop, c, at)) {
            ++cop.vantages;
            cop.cover   = -1;
            cop.storm   = false;
            cop.pushing = true;
            Enter(cop, Cop::State::Advance);
            CallCover(cop);
            done();
            return;
        }
        // (Nowhere: it stays where it was, and is asked again in a moment.)
        if (had >= 0) {
            cop.cover = had;
            done();
            return;
        }
    }
    cop.cover = -1;
    // No cover worth having. Without a sight of them from here (or with one, and a wall in the
    // way of the weapon): to somewhere that has one.
    const bool walled = cop.walled > 0.8f;
    if ((!cop.sees && cop.unseenFor > 0.8f) || walled) {
        cop.walled = 0.0f;
        if ((!walled || cop.storm) && cop.state == Cop::State::Advance && cop.leg < cop.path.size() && Flat(cop.goal, lastKnown_) < (cop.storm ? 6.0f : tuning.furthest)) {
            done();
            return;  // (on its way already)
        }
        glm::vec3 at;
        if (ChooseVantage(cop, c, at) && GoTo(cop, c, at)) {
            ++cop.vantages;
            cop.blindPeeks = 0;
            cop.storm      = false;
            Enter(cop, Cop::State::Advance);
            CallCover(cop);
            done();
            return;
        }
        // Nowhere out here has a line of fire: they are in a room, round a corner. In, then, after
        // them: two at a time (a doorway takes no more), the rest hold what they have.
        int in = 0, calmer = 0;
        for (const Cop& o : cops_) {
            in += &o != &cop && o.state == Cop::State::Advance && o.storm ? 1 : 0;
            calmer += &o != &cop && o.state != Cop::State::Down && o.fear < cop.fear ? 1 : 0;
        }
        // (The calm ones go: someone frightened goes in only when nobody steadier is left to.)
        const bool willing = (cop.fear < 0.6f || calmer < 2 || DriveOf(cop) > 0.2f) && !fallBack;
        if (willing && in < 2 && nav_.Nearest(lastKnown_, at, 3.0f) && Flat(at, pos) > 2.5f && GoTo(cop, c, at)) {
            ++cop.storms;
            cop.blindPeeks = 0;
            cop.storm      = true;
            cop.stormShots = cop.shots;
            Enter(cop, Cop::State::Advance);
            CallCover(cop);
            done();
            return;
        }
    }
    // Nowhere to hide: it fights where it stands, and keeps moving.
    if (cop.state != Cop::State::Open) {
        cop.cover = -1;
        cop.path.clear();
        Enter(cop, Cop::State::Open);
        cop.strafeIn = 0.0f;
    }
    (void)dist;
    done();
}

// Walks the way it has. True once it is at the end of it.
bool PoliceSquad::Follow(Cop& cop, const Character& c, CharacterInput& in, bool sprint, float dt) {
    const glm::vec3 pos = c.Position();
    while (cop.leg < cop.path.size() && Flat(pos, cop.path[cop.leg]) < (cop.leg + 1 == cop.path.size() ? kArrive : 0.7f)) ++cop.leg;
    if (cop.leg >= cop.path.size()) return true;
    glm::vec3 dir = SafeNormalize(Flatten(cop.path[cop.leg] - pos), c.Forward());
    // A corner is rounded, not turned on: within a stride of it the way begins to bend to the next leg.
    if (cop.leg + 1 < cop.path.size()) {
        const float d = Flat(pos, cop.path[cop.leg]);
        if (d < 1.4f) dir = SafeNormalize(glm::mix(SafeNormalize(Flatten(cop.path[cop.leg + 1] - cop.path[cop.leg]), dir), dir, d / 1.4f), dir);
    }
    in.move   = dir;
    // (A run is for a long way: over a few steps it would be a second of sprint and then a jog.)
    in.sprint = sprint && (cop.longWay || sinceHeard_ < 3.0f || cop.pinned > 0.0f) && Flat(pos, cop.goal) > 3.5f;
    // Is it getting anywhere?
    cop.progressIn -= dt;
    if (cop.progressIn <= 0.0f) {
        if (Flat(pos, cop.progressFrom) < 0.3f) {
            ++cop.stuck;
            ++cop.timesStuck;
            const glm::vec3 goal = cop.goal;
            BadRoute(pos);  // (somebody else's way through here is no better)
            if (cop.stuck >= 3 || !GoTo(cop, c, goal, cop.flanked)) {
                // It cannot get there: somewhere else, then.
                if (cop.cover >= 0) cop.shunned = cop.cover, cop.shunFor = 8.0f;
                cop.cover = -1, cop.stuck = 0, cop.thinkIn = 0.0f;
                cop.path.clear();
                Enter(cop, Cop::State::Open);
                return false;
            }
        } else {
            cop.stuck = 0;
        }
        cop.progressFrom = pos;
        cop.progressIn   = 1.2f;
    }
    return false;
}

// Nobody of its own in the line of fire.
bool PoliceSquad::LaneClear(const Cop& cop, const glm::vec3& from, const glm::vec3& to) const {
    const glm::vec3 d   = to - from;
    const float     len = glm::length(d);
    if (len < 1e-3f) return true;
    const glm::vec3 dir = d / len;
    // (By what the hand is off by: an aimed shot's own error is in the margins below already, and
    // what a moving mark adds is allowed for up to a point; one fired without looking, all of it.)
    const float wide = cop.blind ? 1.5f * cop.sigma : std::min(cop.sigma, 0.05f) * 0.5f;
    for (const Cop& o : cops_) {
        if (&o == &cop || o.state == Cop::State::Down) continue;
        const Character* oc = sim_.GetCharacter(o.character);
        if (!oc) continue;
        const glm::vec3 chest = oc->ChestWorld();
        const float     along = glm::dot(chest - from, dir);
        if (along < 0.3f || along > len + 45.0f) continue;
        const float off = glm::length((chest - from) - dir * along);
        // Beyond the mark: a round that misses, a pellet of a load, goes on to whoever is behind
        // it (the squad comes at the player from several sides: someone often is).
        if (along > len) {
            if (off < 0.3f + (0.03f + cop.scatter + wide) * along) return false;
            continue;
        }
        // (Wider the further off: by what the weapon scatters, what the hand is off by, and a
        // colleague a long way down the line may step into it.)
        if (off < 0.5f + (0.035f + cop.scatter + wide) * along) return false;
    }
    return true;
}

// Nothing solid between the weapon and the mark. A round leaves the muzzle, not the eyes: what
// the eyes have over the top of a wall, the muzzle a hand lower may not; and it goes where the
// barrel points, which is not yet at the mark while the weapon still comes round.
bool PoliceSquad::MuzzleClear(const Character& c, const glm::vec3& at) const {
    glm::vec3 muzzle = c.Debug().muzzleWorld;
    // (At someone in a car: clear as far as the car. Its body is what the rounds are for.)
    glm::vec3 mark = at;
    if (sim_.Player().InVehicle() && glm::distance(at, sim_.Player().ChestWorld()) < 2.5f) {
        const float d = glm::distance(at, muzzle);
        mark          = muzzle + (at - muzzle) * (std::max(d - 3.2f, 0.5f) / std::max(d, 0.5f));
    }
    if (glm::distance(muzzle, c.HeadWorld()) > 2.0f) muzzle = c.ChestWorld() + kUp * 0.2f;  // (not out yet: as it will be held)
    // The barrel itself in something (the corner it is shooting round): no.
    if (c.Metrics().muzzleInWall > 0.005f || c.Metrics().wallBlock > 0.35f) return false;
    // From the breech, not the muzzle: a ray that begins inside a wall, or a hand's width off its
    // face, is told of nothing, and a barrel pushed past a corner is exactly there.
    const glm::vec3 along  = SafeNormalize(c.Debug().muzzleDirWorld, mark - muzzle);
    const glm::vec3 breech = muzzle - along * 0.6f;
    if (!CoverMap::Clear(breech, mark, sim_.Physics())) return false;
    // With room to spare for the first metres: a round does not leave on the line exactly (the
    // weapon's own scatter, the hand), and a line that passes a corner by a finger's width is a
    // round in that corner.
    {
        const glm::vec3 to   = mark - muzzle;
        const float     dist = glm::length(to);
        if (dist > 0.3f) {
            const glm::vec3 dir = to / dist;
            RayHit          hit;
            const glm::vec3 from = muzzle - dir * 0.15f, end = muzzle + dir * std::min(dist - 0.2f, 9.0f);
            if (sim_.Physics().SweepSphere(from, end, 0.09f, hit, Layer::Static | Layer::Vehicle | Layer::Prop)) return false;
        }
    }
    // (Where the barrel points now, for the first metres: the top of its own cover, a wall beside it.)
    const float reach = std::min(glm::distance(muzzle, mark), 7.0f);
    return CoverMap::Clear(breech, muzzle + along * reach, sim_.Physics());
}

// Aims at the player and, when it may, fires. `settle`: s since it brought the weapon up.
void PoliceSquad::Shoot(Cop& cop, Character& c, CharacterInput& in, float dt, float settle) {
    const Character& player = sim_.Player();
    const bool       blind  = cop.blind && cop.state == Cop::State::Hide;
    const glm::vec3  head   = c.HeadWorld();
    // The mark: the middle of them; with only their head showing over what they are behind, that.
    const bool       headOnly = tuning.mindWalls && cop.sees && cop.seesHead && !cop.seesChest;
    const glm::vec3  chest  = !cop.sees || blind ? lastKnown_ + kUp * 1.2f : headOnly ? player.HeadWorld() - kUp * 0.04f : player.ChestWorld();
    const float      dist   = glm::distance(head, chest);
    // The aim wanders about the mark: more at a moving target, more just after the weapon comes up.
    cop.noiseIn -= dt;
    if (cop.noiseIn <= 0.0f) {
        cop.noiseIn = Rand(0.18f, 0.32f);
        cop.sigma         = Sigma(cop, c, dist, settle, blind);
        const float sigma = dist * cop.sigma;
        // (Three uniform numbers summed: near enough the bell curve a hand's error has.)
        auto bell = [&] { return (Rand() + Rand() + Rand() - 1.5f) * 2.0f; };
        cop.noiseGoal = glm::vec3(bell(), bell() * 0.7f, bell()) * sigma;
    }
    cop.noise += (cop.noiseGoal - cop.noise) * Damp(9.0f, dt);
    // Where they will be when the round gets there, not where they are.
    const glm::vec3 lead = cop.sees ? lastVel_ * std::min(dist / 320.0f, 0.2f) : glm::vec3(0.0f);
    cop.aimAt   = chest;
    in.aim      = true;
    in.aimPoint = chest + lead + cop.noise * (headOnly ? 0.5f : 1.0f);
    in.aimDir   = SafeNormalize(in.aimPoint - head, c.Forward());
    in.hasLookPoint = true, in.lookPoint = chest;
    // Over the top without looking: the weapon up at arm's length, and no head. (For the whole of
    // it, not only as each round goes: an arm that went up and down with every shot would hit the
    // cover with half of them.)
    if (blind) in.blindFire = true, in.crouch = true, in.hasLookPoint = false;
    cop.fireIn -= dt;
    // With no sight of them, a weapon is not held up at a wall a few steps off: it stays at the
    // ready and the eyes stay on where they were. (Up at a far wall is waiting for them to show.)
    // (Not so behind its own cover: there the weapon comes up at the top of it on purpose, and the
    // character rises over it by its own rule.)
    const bool rising = cop.state == Cop::State::Peek && cop.cover >= 0 && covers_.Points()[static_cast<size_t>(cop.cover)].low && !cop.stand;
    // (From the eyes, and from where the muzzle is with the weapon up, at the right shoulder: in a
    // doorway the eyes see through it while the barrel is against the jamb.)
    if (tuning.mindWalls && !cop.sees && !rising && !blind) {
        RayHit          hit;
        const glm::vec3 right  = SafeNormalize(glm::cross(in.aimDir, kUp), c.Forward());
        const glm::vec3 muzzle = head + right * 0.22f - kUp * 0.12f + in.aimDir * 0.45f;
        if (sim_.Physics().Raycast(head, head + in.aimDir * 4.5f, hit, Layer::Static | Layer::Vehicle | Layer::Prop) ||
            sim_.Physics().Raycast(muzzle, muzzle + in.aimDir * 3.0f, hit, Layer::Static | Layer::Vehicle | Layer::Prop)) {
            in.aim     = false;
            in.dropAim = true;  // (down now, not a second after its last shot)
            return;
        }
    }
    const WeaponKind kind = c.Equipped();
    if (kind == WeaponKind::None) return;
    if (c.Ammo() <= 0) {
        if (!c.Reloading()) in.reload = true;
        return;
    }
    if (tuning.holdFire || !player.Alive() || c.Reloading() || settle < 0.25f) return;
    if (!blind && (!cop.sees || cop.seenFor < tuning.reaction)) return;
    // Standing. On the move only when it has to: at someone a few steps off, or giving ground to
    // someone running at it (a step back at a time, the weapon on them). Run at while it goes
    // somewhere else (to cover, round them), it keeps the weapon on them and fires once there.
    const float going = glm::length(Flatten(c.Velocity()));
    if (going > 1.1f && glm::distance(c.Position(), player.Position()) > (cop.backing ? 15.0f : tuning.closeFire)) return;
    // ... and then, knowing how wide it shoots at a run: when that is wider than the mark is, or
    // the last rounds hit nobody, it stops for a moment and shoots standing. Unless it is being
    // shot at with something to get behind a few steps off: then it runs.
    // (Not while it gives ground to someone running at it: that one shoots as it goes, however wide.)
    if (going > 1.1f && !cop.backing && (cop.sigma * dist > 0.32f || cop.missed >= 2)) {
        const bool running = cop.state == Cop::State::ToCover && (sinceHeard_ < 2.0f || cop.fear > 0.55f) && Flat(c.Position(), cop.goal) < 8.0f;
        if (!running && cop.steadyFor <= 0.0f && cop.haltIn <= 0.0f) cop.steadyFor = Rand(1.1f, 1.6f), cop.haltIn = cop.steadyFor + 2.5f, ++cop.steadies;
        return;
    }
    // Giving ground it shoots as it goes while it steps back; hurrying back (faster than a walk),
    // only what would hit. (Wider than the mark at a run is spraying, backwards or not.)
    if (cop.backing && going > 1.3f && cop.sigma * dist > 0.32f) return;
    if (dist > cop.reach) return;  // too far for what it carries
    if (cop.fireIn > 0.0f) return;
    // Facing them: the weapon is not on the mark while the body still turns.
    if (glm::dot(SafeNormalize(Flatten(chest - head), kFwd), c.Forward()) < 0.5f) return;
    if (!LaneClear(cop, head, chest) || !LaneClear(cop, head, in.aimPoint)) return;
    // Only when the weapon answers at once. (A pull it cannot answer yet is kept by the character
    // and goes off later, wherever the barrel is by then: back behind the corner, often.)
    if (!c.ReadyToFire()) return;
    // Nor into a wall.
    // (Neither where the weapon is pointed nor where the mark itself is: the hand's error may put
    // the first in the clear with the second behind a wall.)
    if (blind && (sinceSeen_ > 2.5f || !CoverMap::Clear(head + kUp * 0.55f, chest, sim_.Physics()))) return;
    const glm::vec3 pointed = blind ? head + in.aimDir * std::min(dist, 9.0f) : in.aimPoint;
    if (tuning.mindWalls && (!MuzzleClear(c, pointed) || !MuzzleClear(c, chest))) {
        ++cop.heldShots;
        cop.walled += std::max(cop.fireIn, 0.0f) <= 0.0f ? 0.12f : 0.0f;
        cop.fireIn  = 0.12f;  // (looked at again in a moment: the weapon is still coming round, or the player moves)
        return;
    }
    cop.walled = 0.0f;
    in.fire = true;
    ++cop.shots;
    if (static const bool trace = std::getenv("LOCO_POLICE_TRACE") != nullptr; trace && going > 1.1f) {
        std::printf("## shot on the move: officer %d %s going %.2f m/s, %.1f m off, backing %d, charged %.2f s, wide %.2f m%c", cop.character, Name(cop.state), going, dist, cop.backing ? 1 : 0, cop.chargedFor, cop.sigma * dist, 10);
    }
    ++missedSince_;
    firedLately_ += 1.0f;
    ++(blind ? cop.blindShots : cop.aimedShots);
    // Did the last one hurt anybody? A string of misses makes it take its time.
    if (cop.sinceShot < 4.0f) cop.missed = cop.struck ? 0 : cop.missed + 1;
    if (cop.missed > 0 && !cop.struck) Feel(cop, Stimulus::Missing);
    cop.struck = false;
    cop.care += ((cop.missed >= 2 ? Saturate(static_cast<float>(cop.missed) / 4.0f) : 0.0f) - cop.care) * 0.5f;
    cop.sinceShot = 0.0f;
    cop.heat += 1.0f;
    // Short bursts with a long gun, single aimed shots with a pistol.
    if (kind == WeaponKind::Rifle) {
        if (cop.burst <= 0) cop.burst = 2 + static_cast<int>(Rand() * 3.0f);
        cop.fireIn = --cop.burst > 0 ? 0.11f : Rand(0.45f, 0.9f) * (1.0f + 0.8f * cop.care);
    } else {
        cop.fireIn = Rand(0.30f, 0.55f) * (1.0f + 0.8f * cop.care) * (1.0f - 0.3f * cop.anger);
    }
    if (blind) cop.fireIn *= 1.4f;
    // A stand-off: half the rate, the pause between bursts and the rounds of one alike.
    if (order_ == SquadOrder::Lull) cop.fireIn /= std::max(tuning.lullFire, 0.05f);
}

bool CoverPosesDefault() {
    static const char* v = std::getenv("LOCO_POLICE_COVER");
    return !(v && v[0] == '0');
}

// At a cover point: in cover there (the character's own), its back to the wall, looking the way it
// would step out round a high one, or along a low one towards where the player was.
void PoliceSquad::HoldCover(const Character& c, const CoverPoint& p, CharacterInput& in) const {
    in.coverHold         = 1;
    in.coverDir          = p.wall;
    const glm::vec3 t    = glm::cross(kUp, p.wall);
    const glm::vec3 to   = Flatten(lastKnown_ - c.Position());
    in.coverFace         = p.low ? t * glm::dot(to, t) : p.side;
}

CharacterInput PoliceSquad::Input(int character, float dt) {
    CharacterInput in;
    Cop*           found = Find(character);
    Character*     cp    = sim_.GetCharacter(character);
    if (!found || !cp) return in;
    in.coverHold = tuning.coverPoses ? 0 : -1;  // (out of cover but where Hide and Peek say)
    Cop&       cop = *found;
    Character& c   = *cp;
    in.aimDir   = c.Forward();
    in.aimPoint = c.HeadWorld() + c.Forward() * 10.0f;
    if (cop.state == Cop::State::Down || !c.Alive()) return in;
    cop.shunFor = std::max(0.0f, cop.shunFor - dt);
    if (cop.state != Cop::State::ToCover) cop.haltIn -= dt;
    if (cop.state == Cop::State::Drive && (c.VehiclePhase() != CarPhase::None || c.State() != BodyState::Locomotion)) {
        Ride(cop, c, in, dt);
        return in;
    }
    // On the ground, or getting up: nothing to decide until it is on its feet.
    if (c.State() != BodyState::Locomotion) {
        cop.thinkIn = 0.0f;
        return in;
    }
    if (!alerted_) {
        if (cop.state != Cop::State::Idle) Enter(cop, Cop::State::Idle);
        return in;
    }
    const Character& player = sim_.Player();
    const auto&      points = covers_.Points();
    const glm::vec3  pos    = c.Position();
    // A car coming at it: out of its way, and nothing else until it is.
    if (cop.dodgeFor > 0.0f) {
        cop.dodgeFor -= dt;
        in.move    = cop.dodgeDir;
        in.sprint  = true;
        in.dropAim = true;
        cop.steadyFor = 0.0f;
        cop.thinkIn   = 0.0f;
        return in;
    }
    // Found: a moment in which it does nothing but turn to them. Then, by who it is and how it
    // is: at them where it stands (its first rounds wide), or away to somewhere else at a run.
    if (cop.reactIn > 0.0f) {
        cop.reactIn -= dt;
        in.hasLookPoint = true, in.lookPoint = player.HeadWorld();
        if (cop.reactIn <= 0.0f) {
            if (cop.cover >= 0) cop.shunned = cop.cover, cop.shunFor = 8.0f;
            cop.cover = -1;
            cop.blind = false;
            cop.path.clear();
            if (DriveOf(cop) >= 0.0f) {
                Enter(cop, Cop::State::Open);
                cop.fireIn  = 0.12f;
                cop.heat   += 3.0f;
                cop.thinkIn = Rand(1.2f, 1.8f);
                ++cop.stoodGround;
            } else {
                Enter(cop, Cop::State::Idle);
                cop.pinned  = 3.0f;
                cop.thinkIn = 0.0f;
                ++cop.backedOff;
            }
        }
        return in;
    }
    // A weapon held on it for longer than it takes to notice. The ones it frightens: shown over
    // cover, down; out in the open, to anything that hides them, at a run. The bold and the
    // angry stand, and fire sooner.
    if (cop.aimedFor > Reaction(Who(cop), How(cop)) && cop.duckIn <= 0.0f) {
        if (DriveOf(cop) < 0.15f) {
            cop.duckIn = 2.5f;
            ++cop.aimedDucks;
            if (cop.state == Cop::State::Peek) {
                Enter(cop, Cop::State::Hide);
                cop.timer = Rand(tuning.hideMin, tuning.hideMax) * (1.0f + cop.fear);
            } else if (cop.state == Cop::State::Open || cop.state == Cop::State::ToCover || (cop.state == Cop::State::Advance && !cop.storm)) {
                cop.pinned  = 2.5f;
                cop.thinkIn = 0.0f;
                if (cop.state == Cop::State::Open) cop.timer = 0.0f;
            }
        } else {
            cop.duckIn = 1.0f;
            cop.fireIn = std::min(cop.fireIn, 0.15f);
            ++cop.stoodGround;
        }
    }
    // ... on the top of what it is behind: it does not come up into it. (The bold do, after a moment.)
    if (cop.state == Cop::State::Hide && cop.coveredFor > 0.3f && cop.coveredFor < 1.2f + 3.0f * (1.0f - cop.nerve) && DriveOf(cop) < 0.35f) cop.timer = std::max(cop.timer, 0.4f);
    // The weapon out.
    if (c.Equipped() == WeaponKind::None && !c.Drawing()) in.equip = c.WeaponProp(WeaponKind::Rifle) >= 0 ? 2 : c.WeaponProp(WeaponKind::Pistol) >= 0 ? 1 : -1;
    // Hit out in the open: no waiting for the next thought.
    if (c.SinceHurt() < dt * 1.5f && cop.state != Cop::State::Hide) cop.thinkIn = 0.0f, cop.blindPeeks = 0;
    cop.thinkIn -= dt;
    if (cop.state != Cop::State::Flee && cop.state != Cop::State::Drive && (cop.thinkIn <= 0.0f || cop.state == Cop::State::Idle)) Think(cop, c);

    in.hasLookPoint = true;
    in.lookPoint    = (cop.sees ? player.HeadWorld() : lastKnown_ + kUp * 1.5f);
    // (Someone running at it is fired at on the move from further off than someone who is not.)
    const bool close = cop.sees && glm::distance(pos, player.Position()) < (cop.chargedFor > 0.25f ? 15.0f : tuning.closeFire);

    switch (cop.state) {
        case Cop::State::ToCover: {
            const bool there = Follow(cop, c, in, !close, dt);
            if (cop.state != Cop::State::ToCover) break;  // (it gave the place up)
            // After someone who runs and does not shoot back, with a sight of them in range and a
            // way still to go: whoever is not sent round or ahead halts where it is, shoots for a
            // couple of seconds, and goes on. (Six officers running from wall to wall behind a
            // runner never fired a round at them.)
            cop.haltIn -= dt;
            if (chasing_ && cop.role == Cop::Role::Base && !there && cop.haltIn <= 0.0f && cop.steadyFor <= 0.0f && cop.sees && cop.seenFor > 0.5f && sinceHeard_ > 3.0f &&
                Flat(pos, lastKnown_) < std::min(cop.reach * 0.7f, 38.0f) && Flat(pos, cop.goal) > 6.0f && cop.fear < 0.5f) {
                cop.steadyLen = cop.steadyFor = Rand(1.8f, 2.8f);
                cop.haltIn    = cop.steadyFor + Rand(3.0f, 5.0f);
                ++cop.halts;
            }
            // Close enough to be shot at point blank: it shoots back as it goes.
            if (close) Shoot(cop, c, in, dt, cop.stateTime);
            else if (cop.steadyFor > 0.0f && cop.steadyLen > 0.0f) Shoot(cop, c, in, dt, cop.steadyLen - cop.steadyFor);
            if (there) {
                Enter(cop, Cop::State::Hide);
                cop.timer = Rand(tuning.hideMin, tuning.hideMax) * 0.6f;
            }
            break;
        }
        case Cop::State::Hide: {
            if (cop.cover < 0) {
                cop.thinkIn = 0.0f;
                break;
            }
            const CoverPoint& p = points[static_cast<size_t>(cop.cover)];
            // Into it at the point itself: taken short of it, the rest was along the wall, and the
            // walk along something low goes higher than the kneel (heads seen over it).
            if (tuning.coverPoses && (c.InCover() || Flat(pos, p.pos) < 0.25f)) HoldCover(c, p, in);
            if (c.InCover()) {
                // Along the wall only, to the point's place on it.
                const glm::vec3 t     = glm::cross(kUp, c.Cover().normal);
                const float     along = glm::dot(Flatten(p.pos - pos), t);
                if (std::abs(along) > 0.3f) in.move = t * (along > 0.0f ? 1.0f : -1.0f), in.walk = true;
            } else if (Flat(pos, p.pos) > 0.16f) {
                in.move = SafeNormalize(Flatten(p.pos - pos), c.Forward()), in.walk = true;
            }
            in.crouch  = p.low;
            in.dropAim = true;  // down at once: no standing there with the sights still up
            // Facing what it hides behind, the weapon held ready and low.
            in.aimDir   = SafeNormalize(Flatten(lastKnown_ - pos), p.wall);
            in.aimPoint = c.HeadWorld() + in.aimDir * 10.0f;
            if (c.Ammo() <= 0 && !c.Reloading() && c.Equipped() != WeaponKind::None) in.reload = true;
            if (c.SinceHurt() < 0.6f) cop.timer = std::max(cop.timer, 0.5f);
            // Too frightened to put its head up, behind something low, and it knows about where they
            // are: the weapon goes up over the top and it fires without looking. It will not hit
            // much; it keeps their head down, and its own.
            if (tuning.blindFire && !cop.blind && p.low && p.height <= 1.3f && cop.stateTime > 0.5f && cop.blindFor <= 0.0f && sinceSeen_ < 5.0f && c.Ammo() > 0 && !c.Reloading() &&
                player.Alive() && cop.fear > 0.45f && DriveOf(cop) < 0.15f && Flat(pos, p.pos) < 0.3f && Rand() < (cop.fear - 0.3f) * dt * 2.5f &&
                CoverMap::Clear(p.pos + p.wall * 0.5f + kUp * (p.height + 0.2f), lastKnown_ + kUp * 1.2f, sim_.Physics())) {
                cop.blind    = true;
                cop.blindFor = Rand(1.4f, 2.4f);
                cop.fireIn   = 0.45f;
                cop.burst    = 0;
            }
            if (cop.blind) {
                cop.blindFor -= dt;
                in.dropAim = false;
                Shoot(cop, c, in, dt, cop.blindFor > 0.0f ? 2.4f - cop.blindFor : 0.0f);
                if (cop.blindFor <= 0.0f || c.Ammo() <= 0) {
                    cop.blind    = false;
                    cop.blindFor = Rand(2.0f, 4.0f);  // (not again for a while)
                    cop.timer    = std::max(cop.timer, Rand(0.6f, 1.2f));
                }
                break;
            }
            cop.blindFor = std::max(cop.blindFor - dt, 0.0f);
            cop.timer -= dt;
            if (cop.timer <= 0.0f && !c.Reloading() && c.Ammo() > 0 && player.Alive()) {
                Enter(cop, Cop::State::Peek);
                cop.stand = false;
                cop.held  = 0.0f;
                cop.timer = Rand(tuning.peekMin, tuning.peekMax) * (1.0f - 0.45f * cop.fear) * (1.0f + 0.4f * cop.anger) * (cop.suppress ? 2.5f : 1.0f);  // (keeping their head down: up for longer)
                cop.burst = 0;
                cop.fireIn = 0.0f;
            }
            break;
        }
        case Cop::State::Peek: {
            if (cop.cover < 0) {
                cop.thinkIn = 0.0f;
                break;
            }
            const CoverPoint& p    = points[static_cast<size_t>(cop.cover)];
            // Its back to the wall: up over it, or along it to the end and out round it (the
            // character's own cover). Not yet at the end: no shot this tick.
            bool along = false;
            if (tuning.coverPoses && c.InCover()) {
                HoldCover(c, p, in);
                const CoverStatus& cs  = c.Cover();
                const glm::vec3    t   = glm::cross(kUp, cs.normal);
                const int          way = glm::dot(p.side, t) >= 0.0f ? 1 : 0;
                if (!p.low && cs.phase != CoverPhase::Peek) {
                    if (cs.edge[way] < 0.0f) in.coverHold = 0;  // (no end of it near: as before, off the wall)
                    else if (cs.side != way || cs.edge[way] > 0.65f) in.move = t * (way ? 1.0f : -1.0f), in.walk = true, along = true;
                }
            }
            // (Past the end of something high: a step further out where the corner is in the weapon's way.)
            if (cop.outAt != cop.cover) cop.outAt = cop.cover, cop.out = 0.0f;
            if (!p.low && cop.walled > 0.3f && cop.out < 0.75f) cop.out += 0.38f, cop.walled = 0.0f;
            const glm::vec3   spot = CoverMap::FiringSpot(p) + p.side * (p.low ? 0.0f : cop.out);
            if (!c.InCover() && Flat(pos, spot) > 0.25f) in.move = SafeNormalize(Flatten(spot - pos), c.Forward()), in.walk = true;
            // Behind something low it stays "crouched" and aims: the character itself rises over what
            // its weapon would otherwise point into. Where it does not (the top is off to one side
            // of the line) and there is no sight of them from down there, the officer stands.
            if (p.low && !cop.stand && cop.stateTime > 0.5f && !cop.sees && !c.Metrics().coverRise) cop.stand = true;
            in.crouch = p.low && !cop.stand;
            if (!along) Shoot(cop, c, in, dt, cop.stateTime);
            // In sight, and a wall in the way of the weapon all the same: on its feet, if it is not;
            // and if that does not clear it, this is no place to shoot from.
            if (cop.walled > 0.45f && p.low && !cop.stand) cop.stand = true, cop.walled = 0.0f;
            else if (cop.walled > 0.9f) cop.blindPeeks = 2, cop.timer = 0.0f, cop.walled = 0.0f;
            cop.timer -= dt;
            const bool empty = c.Ammo() <= 0;
            // Its time is up, but a colleague is crossing open ground and nobody else has a weapon
            // up: it stays, a little, and keeps firing. (Told to cover those going in: as long as
            // their way takes, round the player's line of fire, half as long again as straight.)
            if (cop.timer <= 0.0f && !empty && cop.sees && cop.held < (cop.suppress ? 10.0f : 2.0f) && !Hurt(c) && (GunsUp(&cop) == 0 || cop.suppress)) {
                bool crossing = false;
                for (const Cop& o : cops_) crossing = crossing || (&o != &cop && (o.state == Cop::State::ToCover || o.state == Cop::State::Advance));
                if (crossing) {
                    if (cop.held <= 0.0f) ++cop.coverHolds;
                    cop.held  += 0.5f;
                    cop.timer  = 0.5f;
                }
            }
            if (cop.timer <= 0.0f || empty || c.SinceHurt() < dt * 1.5f) {
                cop.blindPeeks = cop.unseenFor > cop.stateTime * 0.8f && cop.stateTime > 0.6f ? cop.blindPeeks + 1 : 0;
                Enter(cop, Cop::State::Hide);
                // (In a stand-off, down for longer as well: half the rounds is half the looking out.)
                cop.timer = Rand(tuning.hideMin, tuning.hideMax) * (Hurt(c) ? 1.8f : 1.0f) * (1.0f + 1.6f * cop.fear) * (1.0f - 0.45f * cop.anger) * (cop.suppress ? 0.4f : 1.0f) *
                                (order_ == SquadOrder::Lull ? 1.0f / std::max(tuning.lullFire, 0.05f) : 1.0f) +
                            (empty ? 0.6f : 0.0f);
                if (cop.blindPeeks >= (Flat(pos, lastKnown_) <= tuning.closeHold ? 1 : 2)) cop.thinkIn = 0.0f;
            }
            break;
        }
        case Cop::State::Open: {
            // No cover. It stands to shoot: feet planted, a few seconds of fire, then a few steps to
            // another spot (its own place in the squad's arc if it is off it, else to one side:
            // nobody stands still for long in the open), and planted again. It fires on the way
            // only at someone a few steps off.
            const float     d      = Flat(pos, lastKnown_);
            const glm::vec3 to     = SafeNormalize(Flatten(lastKnown_ - pos), c.Forward());
            const glm::vec3 across = glm::cross(kUp, to);
            const float     range  = std::min(order_ == SquadOrder::Normal || order_ == SquadOrder::Lull ? tuning.idealRange + 6.0f - 5.0f * cop.angerHeld : Range(cop, c) + 4.0f, cop.reach * 0.8f);
            const bool      crowded = d < tuning.nearest + 1.0f, outOfReach = cop.sees && d > cop.reach * 0.95f;
            cop.timer -= dt;
            if (cop.plant) {
                Shoot(cop, c, in, dt, cop.stateTime);
                const bool blind = !cop.sees && cop.unseenFor > 0.8f;
                if (cop.timer <= 0.0f || crowded || outOfReach || blind) {
                    // Where to: back from someone on top of it, up to someone out of reach, to its own
                    // place in the arc, or a few steps to one side.
                    glm::vec3 spot = pos, place;
                    bool      go = false, sideways = false;
                    if (crowded) spot = pos - to * 3.5f, go = true;
                    else if (outOfReach) spot = pos + to * std::min(d - cop.reach * 0.7f, 7.0f), go = true;
                    else if (nav_.Nearest(cop.focus + cop.sector * std::clamp(d, tuning.nearest + 3.0f, range), place, 3.0f) && Flat(place, pos) > 2.5f && nav_.LineClear(pos, place) &&
                             (!tuning.mindWalls || CoverMap::Clear(place + kUp * 1.3f, lastKnown_ + kUp * 1.2f, sim_.Physics()))) {
                        spot = place, go = true;
                    } else if (!blind) {
                        cop.strafe = Rand() < 0.5f ? -1.0f : 1.0f;
                        for (int tries = 0; tries < 2 && !go; ++tries, cop.strafe = -cop.strafe) {
                            const glm::vec3 side = pos + across * (cop.strafe * Rand(2.0f, 3.4f));
                            if (nav_.Walkable(side) && nav_.LineClear(pos, side) && (!tuning.mindWalls || CoverMap::Clear(side + kUp * 1.3f, lastKnown_ + kUp * 1.2f, sim_.Physics()))) spot = side, go = true, sideways = true;
                        }
                    }
                    glm::vec3  open, at;
                    const bool straight = go && nav_.Nearest(spot, open, 2.0f) && nav_.LineClear(pos, open);
                    // Well off the range it shoots from with no straight way in, or only a step to the
                    // side: round by the way there is, to a place with a sight of them. (Stood where it
                    // was, stepping from side to side and firing on, officers spent half a minute fifty
                    // metres off a cornered player, one with a shotgun it could not reach them with.)
                    if ((!straight || sideways) && d > range + 6.0f && ChooseVantage(cop, c, at) && GoTo(cop, c, at)) {
                        cop.plant   = false;
                        cop.storm   = false;
                        cop.pushing = true;
                        Enter(cop, Cop::State::Advance);
                        break;
                    }
                    if (straight) {
                        cop.plant   = false;
                        cop.shiftTo = open;
                        cop.timer   = 0.6f + Flat(open, pos) / 2.6f;  // (time enough to get there at a jog, and no more)
                    } else {
                        cop.timer = Rand(1.2f, 2.2f);  // (nowhere to go: it stays, and fires on)
                    }
                }
            } else {
                const glm::vec3 gap = Flatten(cop.shiftTo - pos);
                if (glm::length(gap) < 0.45f || cop.timer <= 0.0f) {
                    cop.plant = true;
                    cop.timer = Rand(1.8f, 3.2f) * (cop.pushing ? 2.5f : 1.0f);
                } else {
                    in.move = glm::normalize(gap);
                    if (close) Shoot(cop, c, in, dt, cop.stateTime);
                }
            }
            break;
        }
        case Cop::State::Advance: {
            // To a place with a line of fire; once it has one, it fights from where it is.
            const bool there = Follow(cop, c, in, !close, dt);
            if (cop.state != Cop::State::Advance) break;
            if (close) Shoot(cop, c, in, dt, cop.seenFor);  // (someone a few steps off: it has to)
            // (Ahead of a runner it keeps going with them in sight: it stops when it is there.)
            const bool cutting = chasing_ && cop.role == Cop::Role::Cut;
            // Going in after them it keeps on until its weapon has a line to them (a sight of them
            // round a door frame is not that yet), or it is on top of them. There it stops, and
            // shoots standing.
            const bool lined = cop.sees && cop.seenFor > 0.35f && (MuzzleClear(c, player.ChestWorld()) || MuzzleClear(c, player.HeadWorld()));
            // (Gone up out of cover it already has a sight of them: it is the range it goes for.)
            const bool stop  = cop.storm ? lined || Flat(pos, cop.goal) < 2.2f : cop.seenFor > 0.6f && !cutting && !cop.pushing;
            if (there || stop) {
                cop.storm = false;
                cop.path.clear();
                Enter(cop, Cop::State::Open);
                cop.strafeIn = 0.0f;
                cop.thinkIn  = 0.0f;
            }
            break;
        }
        case Cop::State::Chase: {
            // The place moved on (someone caught a glimpse, a shot was heard): the way is found again.
            if (Flat(cop.goal, lastKnown_) > 9.0f && cop.stateTime > 1.0f) {
                Enter(cop, Cop::State::Idle);
                cop.thinkIn = 0.0f;
                break;
            }
            if (Follow(cop, c, in, true, dt) && cop.state == Cop::State::Chase) {
                Enter(cop, Cop::State::Search);
                cop.path.clear();
                cop.leg = 0;
            }
            break;
        }
        case Cop::State::Search: {
            // In a file, behind its leader: where the leader stepped. At a blind corner: stopped,
            // sweeping round it.
            if (cop.file >= 0 && cop.rank > 0) {
                FollowFile(cop, c, in, dt);
                break;
            }
            if (cop.sweepFor > 0.0f) {
                Sweep(cop, c, in, dt);
                break;
            }
            // The sweep: to the nearest spot nobody has looked at, and on to the next once it has
            // been seen (by this officer or another, from wherever).
            if (cop.spot >= 0 && spots_[static_cast<size_t>(cop.spot)].looked) Release(cop), cop.path.clear(), cop.leg = 0;
            if (cop.spot < 0) {
                if (!ChooseSpot(cop, c)) {
                    // Everywhere has been looked at and they are not found: they moved meanwhile. Again.
                    if (SpotsLeft() == 0) {
                        ++sweeps_;
                        for (Spot& s : spots_) s.looked = false;
                    }
                    break;
                }
                if (TurnAbout(cop)) break;
            }
            const int going = cop.spot;
            // Leading a file: not off on its own. Whoever is behind it a long way back, it stands
            // for (a few seconds in all: one that does not come comes on by itself), and a little
            // way back, it walks.
            float behind = 0.0f;
            if (cop.file >= 0 && files_[static_cast<size_t>(cop.file)].who.size() > 1) {
                if (const Character* nc = sim_.GetCharacter(cops_[static_cast<size_t>(files_[static_cast<size_t>(cop.file)].who[1])].character)) behind = Flat(nc->Position(), pos) - tuning.fileGap;
            }
            if (behind > 6.0f && cop.waited < tuning.fileWait) {
                cop.waited      += dt;
                in.move          = glm::vec3(0.0f);
                in.lookPoint     = spots_[static_cast<size_t>(going)].pos + kUp * 1.3f;
                cop.progressFrom = pos, cop.progressIn = 1.2f;  // (standing on purpose is not getting nowhere)
                break;
            }
            const bool there = Follow(cop, c, in, false, dt);
            if (cop.state != Cop::State::Search) {
                // (It could not get there: nor is anyone hiding where nobody can go.)
                if (going >= 0) spots_[static_cast<size_t>(going)].looked = true, spots_[static_cast<size_t>(going)].taker = -1;
                break;
            }
            if (there) {
                spots_[static_cast<size_t>(going)].looked = true, Release(cop), cop.path.clear(), cop.leg = 0;
            } else {
                in.lookPoint = spots_[static_cast<size_t>(going)].pos + kUp * 1.3f;
                if (behind > 3.0f) in.walk = true;
                if (tuning.clearCorners) Corner(cop, c, in);
            }
            break;
        }
        case Cop::State::Flee: {
            // Out of its reach, at a run, and down behind whatever there is until it has burst.
            cop.fleeFor -= dt;
            const bool there = Follow(cop, c, in, true, dt);
            if (cop.state != Cop::State::Flee) break;
            in.sprint       = !there;
            in.dropAim      = true;
            in.hasLookPoint = false;
            if (there) in.crouch = true, in.move = glm::vec3(0.0f);
            if (cop.fleeFor <= 0.0f) {
                cop.path.clear();
                if (cop.cover >= 0 && there) Enter(cop, Cop::State::Hide), cop.timer = Rand(tuning.hideMin, tuning.hideMax);
                else Enter(cop, Cop::State::Idle), cop.cover = -1;
                cop.thinkIn = 0.0f;
            }
            break;
        }
        case Cop::State::Drive:
            Ride(cop, c, in, dt);
            in.hasLookPoint = false;
            if (c.VehiclePhase() != CarPhase::None) return in;  // (it has gone to the door: the rest is the character's own)
            break;
        case Cop::State::Idle:
        case Cop::State::Down: break;
    }
    // Run at, out where there is nothing between: the ones it frightens give ground, facing them;
    // the rest stand where they are.
    if (cop.chargedFor > 0.25f && (cop.state == Cop::State::Open || cop.state == Cop::State::Advance || cop.state == Cop::State::ToCover) && DriveOf(cop) < -0.05f) {
        const glm::vec3 away = SafeNormalize(Flatten(pos - player.Position()), -c.Forward());
        if (nav_.Walkable(pos + away * 1.5f)) {
            in.move   = away;
            in.sprint = false;
            if (!cop.backing) ++cop.backedOff;
            cop.backing   = true;
            cop.steadyFor = 0.0f;
            // ... and with them all but on top of it, it turns and runs: once it has taken in how near
            // they are (a frightened person's moment, a third of a second).
            cop.closeFor = Flat(pos, player.Position()) < 7.0f ? cop.closeFor + dt : 0.0f;
            if (cop.closeFor > 0.3f) in.sprint = true, in.aim = false, in.fire = false, in.dropAim = true;
            if (static const bool trace = std::getenv("LOCO_POLICE_TRACE") != nullptr; trace) {
                std::printf("## backing: officer %d %s at %.2f %.2f going %.2f m/s, away %.2f %.2f, player %.1f m off, drive %.2f%c", cop.character, Name(cop.state), pos.x, pos.z, glm::length(Flatten(c.Velocity())), away.x, away.z,
                            Flat(pos, player.Position()), DriveOf(cop), 10);
            }
        }
    } else {
        cop.backing  = false;
        cop.closeFor = 0.0f;
    }
    // Standing still to shoot straight (it was firing at a run, and wide).
    if (cop.steadyFor > 0.0f) {
        cop.steadyFor -= dt;
        if (cop.state != Cop::State::Flee) in.move = glm::vec3(0.0f);
        // (Standing on purpose is not getting nowhere.)
        cop.progressFrom = pos, cop.progressIn = 1.2f;
        if (cop.steadyFor <= 0.0f) cop.steadyLen = 0.0f;
    }
    // ---- The hand between the mind and the body ------------------------------------------------
    // The weapon is not flicked up and down: up, it stays up most of a second; down, it stays
    // down a moment. (Unless it is told to come down at once: ducking, a wall in front of it, or
    // nothing in sight: held up on where they were, it was up at a door jamb for half a second.)
    cop.aimHold -= dt;
    if (in.aim != cop.aimOn) {
        if (cop.aimHold <= 0.0f || in.dropAim || (!in.aim && !cop.sees)) {
            cop.aimOn   = in.aim;
            cop.aimHold = in.aim ? 0.8f : 0.45f;
        } else if (cop.aimOn) {
            in.aim      = true;  // (held on what it was last on)
            in.aimPoint = cop.aimAt;
            in.aimDir   = SafeNormalize(cop.aimAt - c.HeadWorld(), c.Forward());
        } else {
            in.aim = false;
        }
    }
    // Down with nothing in sight: now, not a second after its last shot (it would be held up at
    // whatever is in front of it meanwhile: a wall, a colleague's back).
    if (!in.aim && !cop.sees) in.dropAim = true;
    // The gait is held a moment before it changes: a walk, a jog or a run, not a flutter of the three.
    {
        const int want = in.sprint ? 2 : in.walk ? 0 : 1;
        cop.gaitHold -= dt;
        if (want != cop.gait && (cop.gaitHold <= 0.0f || cop.state == Cop::State::Flee) && glm::length(in.move) > 0.05f) cop.gait = want, cop.gaitHold = 1.6f;
        in.sprint = cop.gait == 2;
        in.walk   = cop.gait == 0;
    }
    // The weapon comes out standing: nobody draws at a dead run.
    if (c.Drawing() && cop.alertedFor < 2.0f) in.move = glm::vec3(0.0f);
    // Never through a colleague, whatever it is doing: a step away from whoever is at its elbow,
    // and a little to the right of them (two coming at each other pass, they do not dance). One
    // settled behind cover holds its place: it is for the one going by to go round.
    {
        // (Settled behind cover it holds its place, and it is for the one going by to go round:
        // but not with someone inside its own shoulders. Stepping out to shoot into a colleague
        // who had stopped beside its cover, the two stood in one place.)
        const float apart = cop.state == Cop::State::Hide || cop.state == Cop::State::Peek || cop.sweepFor > 0.0f ? 0.7f : kApart;  // (sweeping a corner, too)
        glm::vec3 push(0.0f);
        for (const Cop& o : cops_) {
            if (&o == &cop || o.state == Cop::State::Down) continue;
            const Character* oc = sim_.GetCharacter(o.character);
            if (!oc || oc->State() != BodyState::Locomotion) continue;
            // (Where the two will be in a moment: at a run they are on each other before a step
            // aside that waits for arm's length can be taken.)
            glm::vec3 away = Flatten((pos + c.Velocity() * 0.22f) - (oc->Position() + oc->Velocity() * 0.22f));
            float     d    = std::min(glm::length(away), glm::length(Flatten(pos - oc->Position())) + 0.15f);
            if (d >= apart) continue;
            if (d < 1e-3f) away = (&cop < &o ? 1.0f : -1.0f) * glm::cross(kUp, c.Forward()), d = 1e-3f;
            const glm::vec3 n = SafeNormalize(away, c.Forward());
            push += (n + glm::cross(kUp, n) * 0.35f) * ((kApart - d) / kApart) * (d < 0.75f ? 2.5f : 1.0f);
        }
        const float p = glm::length(push);
        if (p > 1e-3f) {
            const glm::vec3 move = in.move + push * 2.2f;
            in.move = glm::length(move) > 1.0f ? glm::normalize(move) : move;
            if (cop.gait == 2) in.sprint = false;  // (at a colleague's elbow it does not sprint)
        }
    }
    // The way it goes turns at the rate a body turns, and it sets off and stops over a step, not
    // in a tick: what was asked for a moment ago is not thrown away for what is asked for now.
    {
        const float want = glm::length(Flatten(in.move));
        float       mag  = std::min(want, 1.0f);
        if (want > 0.05f) {
            const float yaw = std::atan2(in.move.x, in.move.z);
            if (cop.moveMag < 0.05f) {
                cop.moveYaw = yaw;  // (from standing: whichever way)
            } else {
                const float off = WrapAngle(yaw - cop.moveYaw);
                // At a walk it turns almost on the spot; at speed, round an arc (a right angle in a
                // quarter of a second is not something legs at a run do).
                const float speed = glm::length(Flatten(c.Velocity()));
                const float turn  = speed < 1.2f ? 3.7f : std::clamp(8.0f / speed, 2.4f, 3.3f);
                cop.moveYaw += std::clamp(off, -turn * dt, turn * dt);
                // Off its line, it slows, the further off the more: a tight corner is taken slowly, and
                // it never goes round and round a place it is too fast to turn into.
                if (std::abs(off) > 1.9f) mag *= 0.25f;  // (about to go back the way it came: it slows through the turn)
                else if (std::abs(off) > 0.45f) mag *= std::clamp(std::cos(std::abs(off)), 0.3f, 1.0f);
            }
        }
        cop.moveMag += (mag - cop.moveMag) * (1.0f - std::exp(-dt / (mag > cop.moveMag ? 0.14f : 0.09f)));
        in.move = cop.moveMag > 0.03f ? glm::vec3(std::sin(cop.moveYaw), 0.0f, std::cos(cop.moveYaw)) * cop.moveMag : glm::vec3(0.0f);
    }
    return in;
}

}  // namespace loco
