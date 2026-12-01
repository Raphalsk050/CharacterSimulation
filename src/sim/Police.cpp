#include "sim/Police.h"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "sim/Simulation.h"

namespace loco {

namespace {

constexpr float kArrive = 0.45f;  // m: there
constexpr float kApart  = 1.25f;  // m between two officers' middles: nearer, they step apart
float           Flat(const glm::vec3& a, const glm::vec3& b) { return glm::length(Flatten(a - b)); }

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
    int n = 0;
    for (const Spot& s : spots_) n += !s.looked && Flat(s.pos, lastKnown_) <= tuning.searchRadius ? 1 : 0;
    return n;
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
    for (int attempt = 0; attempt < 3; ++attempt) {
        float best = 1e30f;
        int   pick = -1;
        for (size_t i = 0; i < spots_.size(); ++i) {
            const Spot& s = spots_[i];
            if (s.looked || s.taker >= 0) continue;
            const float fromLast = Flat(s.pos, lastKnown_);
            if (fromLast > tuning.searchRadius) continue;
            float cost = Flat(s.pos, pos) + 0.35f * fromLast;
            for (const Cop& o : cops_) {
                if (&o == &cop || o.spot < 0) continue;
                const float d = Flat(spots_[static_cast<size_t>(o.spot)].pos, s.pos);
                if (d < 12.0f) cost += (12.0f - d) * 0.9f;
            }
            if (cost < best) best = cost, pick = static_cast<int>(i);
        }
        if (pick < 0) return false;
        if (GoTo(cop, c, spots_[static_cast<size_t>(pick)].pos)) {
            cop.spot = pick;
            spots_[static_cast<size_t>(pick)].taker = me;
            return true;
        }
        spots_[static_cast<size_t>(pick)].looked = true;  // nobody can get there: nobody is there
    }
    return false;
}

// A place to shoot from when no cover gives a line of fire: open floor round where the player
// is, with a clear sight of them, near this officer and not where the others stand.
bool PoliceSquad::ChooseVantage(Cop& cop, const Character& c, glm::vec3& out) {
    const glm::vec3 pos = c.Position(), chest = lastKnown_ + kUp * 1.2f;
    struct Candidate {
        float     cost;
        glm::vec3 at;
    };
    std::vector<Candidate> list;
    const float            radii[3] = {tuning.idealRange, tuning.idealRange * 0.6f, tuning.idealRange * 1.7f};
    for (int k = 0; k < 3; ++k) {
        for (int i = 0; i < 16; ++i) {
            const float a = kTwoPi * (static_cast<float>(i) + 0.33f * static_cast<float>(k)) / 16.0f;
            glm::vec3   p;
            if (!nav_.Nearest(lastKnown_ + glm::vec3(std::cos(a), 0.0f, std::sin(a)) * radii[k], p, 1.5f)) continue;
            if (Flat(p, lastKnown_) < tuning.nearest) continue;
            float cost = Flat(p, pos) + 0.3f * std::abs(radii[k] - tuning.idealRange);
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
    Cop cop;
    cop.character = character;
    if (weapon != WeaponModel::None) {
        const WeaponDef& def = PropLibrary::Weapon(weapon).weapon;
        cop.scatter = Radians(def.spreadDeg + def.pelletSpreadDeg);
        cop.reach   = weapon == WeaponModel::Rifle ? 90.0f : weapon == WeaponModel::Shotgun ? 28.0f : 50.0f;
    }
    cop.thinkIn   = 0.05f * static_cast<float>(cops_.size() % 7);
    cop.lookIn    = 0.013f * static_cast<float>(cops_.size() % 8);
    cops_.push_back(cop);
    return static_cast<int>(cops_.size()) - 1;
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
    if (state != Cop::State::Search) Release(cop);
    cop.state     = state;
    cop.stateTime = 0.0f;
}

// ---- once a step: what the squad knows -------------------------------------------------------
void PoliceSquad::Update(float dt) {
    thinkMs_ = 0.0f;
    if (cops_.empty()) return;
    const Character& player = sim_.Player();
    sinceSeen_  += dt;
    sinceHeard_ += dt;
    const glm::vec3 chest = player.ChestWorld(), head = player.HeadWorld();
    for (Cop& cop : cops_) {
        Character* c = sim_.GetCharacter(cop.character);
        if (!c) continue;
        cop.stateTime += dt;
        if (!c->Alive()) {
            if (cop.state != Cop::State::Down) Enter(cop, Cop::State::Down), cop.cover = -1, cop.sees = false, cop.path.clear();
            continue;
        }
        if (alerted_) cop.alertedFor += dt;
        // Shot: the alarm, whoever fired and from wherever.
        if (c->SinceHurt() < dt * 1.5f) {
            if (!alerted_ || sinceSeen_ > tuning.lostAfter) Hear(player.Position());
            alerted_ = true;
        }
        // Eyes, ten times a second, each officer at its own moment.
        cop.lookIn -= dt;
        if (cop.lookIn <= 0.0f) {
            cop.lookIn += 0.1f;
            const glm::vec3 eye = c->HeadWorld();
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
            if (searching_ && c->State() == BodyState::Locomotion) LookAtSpots(cop, *c);
        }
        if (cop.sees) {
            cop.seenFor  += dt;
            cop.unseenFor = 0.0f;
            cop.lastSeen  = player.Position();
            lastKnown_    = player.Position();
            lastVel_      = player.Velocity();
            sinceSeen_    = 0.0f;
            alerted_      = true;
            standDown_    = 0.0f;
        } else {
            cop.seenFor    = 0.0f;
            cop.unseenFor += dt;
        }
    }
    // Lost: the sweep begins, with nowhere looked at yet.
    const bool lost = alerted_ && player.Alive() && sinceSeen_ >= tuning.lostAfter;
    if (lost && !searching_) {
        for (Spot& s : spots_) s.looked = false, s.taker = -1;
        for (Cop& cop : cops_) cop.spot = -1;
        sweeps_ = 0;
    }
    searching_ = lost;
    // The plan, a few times a second while there is a player to plan round.
    planIn_ -= dt;
    if (alerted_ && !lost && planIn_ <= 0.0f) {
        planIn_ = 0.35f;
        Plan();
    }
    if (!alerted_ || lost) chasing_ = false;
    // With the player dead, or nothing seen or heard for a long while, the squad stands down.
    if (alerted_) {
        standDown_ += dt;
        const bool over = !player.Alive() ? standDown_ > 2.5f : (sinceSeen_ > tuning.lostAfter + tuning.searchFor && sinceHeard_ > 12.0f);
        if (over) {
            alerted_ = false;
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
    chasing_ = sinceSeen_ < 1.5f && player.Alive() && speed > (chasing_ ? 1.8f : 3.0f);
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
    const float arc  = Radians(chasing_ ? tuning.arcChasing : tuning.arc) * (n >= 3 ? 1.0f : 0.6f);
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
    if (chasing_ && n >= 3) {
        constexpr float kRunner = 6.0f, kOfficer = 5.4f;  // m/s at a run
        Cop*            ends[2] = {order.front().cop, order.back().cop};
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

// ---- where to go ------------------------------------------------------------------------------
bool PoliceSquad::GoTo(Cop& cop, const Character& c, const glm::vec3& goal) {
    cop.leg = 0;
    cop.path.clear();
    ++cop.repaths;
    if (!nav_.FindPath(c.Position(), goal, cop.path)) return false;
    cop.goal         = cop.path.back();
    cop.progressFrom = c.Position();
    cop.progressIn   = 1.2f;
    return true;
}

// The best place of cover for where the danger is. `mustSee`: only places with a line of fire.
// `closer`: nearer the player than it is now (the squad is closing in).
bool PoliceSquad::ChooseCover(Cop& cop, const Character& c, bool mustSee, bool closer) {
    const auto&     points = covers_.Points();
    const glm::vec3 pos    = c.Position(), eye = ThreatEye(), chest = lastKnown_ + kUp * 1.2f;
    const float     mine   = Flat(pos, lastKnown_);
    const float     ideal  = tuning.idealRange + (Hurt(c) ? 10.0f : 0.0f);  // hurt: from further back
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
    cop.thinkIn   = Rand(0.30f, 0.45f);
    const auto&     points = covers_.Points();
    const glm::vec3 pos    = c.Position();
    const bool      knows  = sinceSeen_ < tuning.lostAfter;
    auto done = [&] { thinkMs_ = std::max(thinkMs_, std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count()); };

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
        if (cop.state != Cop::State::Advance || Flat(cop.goal, at) > 4.0f || cop.leg >= cop.path.size()) {
            if (GoTo(cop, c, at)) {
                if (cop.state != Cop::State::Advance) ++cop.vantages, Enter(cop, Cop::State::Advance);
                cop.cover = -1;
            }
        }
        if (cop.state == Cop::State::Advance) {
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
        // Shown twice running without a sight of them: this is not a place to shoot from.
        if (keep && cop.blindPeeks >= 2) keep = false;
        // They are running and it has lost them: no waiting behind a wall for them to come back.
        if (keep && chasing_ && cop.unseenFor > 1.0f && cop.state != Cop::State::ToCover) keep = false, cop.blindPeeks = 2;
        // The one sent ahead does not sit where the runner has already gone by.
        if (keep && cop.role == Cop::Role::Cut && cop.state != Cop::State::ToCover && glm::dot(SafeNormalize(Flatten(p.pos - cop.focus), cop.sector), cop.sector) < -0.2f) keep = false;
    }
    // The squad closes in when nobody has had a sight for a moment: half of them move at a time.
    bool closer = false;
    if (keep && sinceSeen_ > 1.6f && cop.state == Cop::State::Hide && cop.stateTime > 0.8f) {
        int moving = 0, alive = 0;
        for (const Cop& o : cops_) {
            if (o.state == Cop::State::Down) continue;
            ++alive;
            if (o.state == Cop::State::ToCover || o.state == Cop::State::Chase) ++moving;
        }
        // (By turns: while it goes, someone stays with a weapon up, if anyone has a sight at all.)
        if (moving * 2 < alive && (GunsUp(&cop) >= 1 || sinceSeen_ > 2.5f)) closer = true, keep = false;
    }
    // They are running and getting away: no sitting behind a wall a long shot off. On, to the
    // next place nearer where they are going.
    if (keep && chasing_ && cop.cover >= 0 && cop.state != Cop::State::ToCover &&
        Flat(points[static_cast<size_t>(cop.cover)].pos, cop.focus) > tuning.idealRange + 9.0f) {
        closer = true, keep = false;
    }
    if (keep) {
        done();
        return;
    }
    const int had = cop.cover;
    // (On its way to a line of fire, or with one in the open: only cover that keeps it is worth leaving for.)
    const bool mustSee = cop.blindPeeks >= 2 || closer || cop.state == Cop::State::Advance || (cop.state == Cop::State::Open && cop.sees);
    if (ChooseCover(cop, c, mustSee, closer) || (closer && ChooseCover(cop, c, false, false))) {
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
        int in = 0;
        for (const Cop& o : cops_) in += &o != &cop && o.state == Cop::State::Advance && o.storm ? 1 : 0;
        if (in < 2 && nav_.Nearest(lastKnown_, at, 3.0f) && Flat(at, pos) > 2.5f && GoTo(cop, c, at)) {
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
    const glm::vec3 dir = SafeNormalize(Flatten(cop.path[cop.leg] - pos), c.Forward());
    in.move   = dir;
    in.sprint = sprint && Flat(pos, cop.goal) > 4.0f;
    // Is it getting anywhere?
    cop.progressIn -= dt;
    if (cop.progressIn <= 0.0f) {
        if (Flat(pos, cop.progressFrom) < 0.3f) {
            ++cop.stuck;
            ++cop.timesStuck;
            const glm::vec3 goal = cop.goal;
            if (cop.stuck >= 3 || !GoTo(cop, c, goal)) {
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
            if (off < 0.3f + (0.03f + cop.scatter) * along) return false;
            continue;
        }
        // (Wider the further off: by what the weapon scatters, what the hand is off by, and a
        // colleague a long way down the line may step into it.)
        if (off < 0.5f + (0.035f + cop.scatter) * along) return false;
    }
    return true;
}

// Nothing solid between the weapon and the mark. A round leaves the muzzle, not the eyes: what
// the eyes have over the top of a wall, the muzzle a hand lower may not; and it goes where the
// barrel points, which is not yet at the mark while the weapon still comes round.
bool PoliceSquad::MuzzleClear(const Character& c, const glm::vec3& mark) const {
    glm::vec3 muzzle = c.Debug().muzzleWorld;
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
    const glm::vec3  head   = c.HeadWorld();
    // The mark: the middle of them; with only their head showing over what they are behind, that.
    const bool       headOnly = tuning.mindWalls && cop.sees && cop.seesHead && !cop.seesChest;
    const glm::vec3  chest  = !cop.sees ? lastKnown_ + kUp * 1.2f : headOnly ? player.HeadWorld() - kUp * 0.04f : player.ChestWorld();
    const float      dist   = glm::distance(head, chest);
    // The aim wanders about the mark: more at a moving target, more just after the weapon comes up.
    cop.noiseIn -= dt;
    if (cop.noiseIn <= 0.0f) {
        cop.noiseIn = Rand(0.18f, 0.32f);
        const float sigma = dist * (tuning.aimError + tuning.movingError * glm::length(lastVel_) / 5.0f) * (1.0f + 1.6f * std::exp(-settle / 0.45f));
        // (Three uniform numbers summed: near enough the bell curve a hand's error has.)
        auto bell = [&] { return (Rand() + Rand() + Rand() - 1.5f) * 2.0f; };
        cop.noiseGoal = glm::vec3(bell(), bell() * 0.7f, bell()) * sigma;
    }
    cop.noise += (cop.noiseGoal - cop.noise) * Damp(9.0f, dt);
    // Where they will be when the round gets there, not where they are.
    const glm::vec3 lead = cop.sees ? lastVel_ * std::min(dist / 320.0f, 0.2f) : glm::vec3(0.0f);
    in.aim      = true;
    in.aimPoint = chest + lead + cop.noise * (headOnly ? 0.5f : 1.0f);
    in.aimDir   = SafeNormalize(in.aimPoint - head, c.Forward());
    in.hasLookPoint = true, in.lookPoint = chest;
    cop.fireIn -= dt;
    // With no sight of them, a weapon is not held up at a wall a few steps off: it stays at the
    // ready and the eyes stay on where they were. (Up at a far wall is waiting for them to show.)
    // (Not so behind its own cover: there the weapon comes up at the top of it on purpose, and the
    // character rises over it by its own rule.)
    const bool rising = cop.state == Cop::State::Peek && cop.cover >= 0 && covers_.Points()[static_cast<size_t>(cop.cover)].low && !cop.stand;
    if (tuning.mindWalls && !cop.sees && !rising) {
        RayHit hit;
        if (sim_.Physics().Raycast(head, head + in.aimDir * 4.5f, hit, Layer::Static | Layer::Vehicle | Layer::Prop)) {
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
    if (tuning.holdFire || !player.Alive() || !cop.sees || cop.seenFor < tuning.reaction || c.Reloading() || settle < 0.25f) return;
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
    if (tuning.mindWalls && (!MuzzleClear(c, in.aimPoint) || !MuzzleClear(c, chest))) {
        ++cop.heldShots;
        cop.walled += std::max(cop.fireIn, 0.0f) <= 0.0f ? 0.12f : 0.0f;
        cop.fireIn  = 0.12f;  // (looked at again in a moment: the weapon is still coming round, or the player moves)
        return;
    }
    cop.walled = 0.0f;
    in.fire = true;
    ++cop.shots;
    // Short bursts with a long gun, single aimed shots with a pistol.
    if (kind == WeaponKind::Rifle) {
        if (cop.burst <= 0) cop.burst = 2 + static_cast<int>(Rand() * 3.0f);
        cop.fireIn = --cop.burst > 0 ? 0.11f : Rand(0.45f, 0.9f);
    } else {
        cop.fireIn = Rand(0.30f, 0.55f);
    }
}

CharacterInput PoliceSquad::Input(int character, float dt) {
    CharacterInput in;
    Cop*           found = Find(character);
    Character*     cp    = sim_.GetCharacter(character);
    if (!found || !cp) return in;
    Cop&       cop = *found;
    Character& c   = *cp;
    in.aimDir   = c.Forward();
    in.aimPoint = c.HeadWorld() + c.Forward() * 10.0f;
    if (cop.state == Cop::State::Down || !c.Alive()) return in;
    cop.shunFor = std::max(0.0f, cop.shunFor - dt);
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
    // The weapon out.
    if (c.Equipped() == WeaponKind::None && !c.Drawing()) in.equip = c.WeaponProp(WeaponKind::Rifle) >= 0 ? 2 : c.WeaponProp(WeaponKind::Pistol) >= 0 ? 1 : -1;
    // Hit out in the open: no waiting for the next thought.
    if (c.SinceHurt() < dt * 1.5f && cop.state != Cop::State::Hide) cop.thinkIn = 0.0f, cop.blindPeeks = 0;
    cop.thinkIn -= dt;
    if (cop.thinkIn <= 0.0f || cop.state == Cop::State::Idle) Think(cop, c);

    in.hasLookPoint = true;
    in.lookPoint    = (cop.sees ? player.HeadWorld() : lastKnown_ + kUp * 1.5f);
    const bool close = cop.sees && glm::distance(pos, player.Position()) < tuning.closeFire;

    switch (cop.state) {
        case Cop::State::ToCover: {
            const bool there = Follow(cop, c, in, !close, dt);
            if (cop.state != Cop::State::ToCover) break;  // (it gave the place up)
            // Close enough to be shot at point blank: it shoots back as it goes.
            if (close) Shoot(cop, c, in, dt, cop.stateTime);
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
            if (Flat(pos, p.pos) > 0.16f) in.move = SafeNormalize(Flatten(p.pos - pos), c.Forward()), in.walk = true;
            in.crouch  = p.low;
            in.dropAim = true;  // down at once: no standing there with the sights still up
            // Facing what it hides behind, the weapon held ready and low.
            in.aimDir   = SafeNormalize(Flatten(lastKnown_ - pos), p.wall);
            in.aimPoint = c.HeadWorld() + in.aimDir * 10.0f;
            if (c.Ammo() <= 0 && !c.Reloading() && c.Equipped() != WeaponKind::None) in.reload = true;
            if (c.SinceHurt() < 0.6f) cop.timer = std::max(cop.timer, 0.5f);
            cop.timer -= dt;
            if (cop.timer <= 0.0f && !c.Reloading() && c.Ammo() > 0 && player.Alive()) {
                Enter(cop, Cop::State::Peek);
                cop.stand = false;
                cop.held  = 0.0f;
                cop.timer = Rand(tuning.peekMin, tuning.peekMax);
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
            // (Past the end of something high: a step further out where the corner is in the weapon's way.)
            if (cop.outAt != cop.cover) cop.outAt = cop.cover, cop.out = 0.0f;
            if (!p.low && cop.walled > 0.3f && cop.out < 0.75f) cop.out += 0.38f, cop.walled = 0.0f;
            const glm::vec3   spot = CoverMap::FiringSpot(p) + p.side * (p.low ? 0.0f : cop.out);
            if (Flat(pos, spot) > 0.25f) in.move = SafeNormalize(Flatten(spot - pos), c.Forward()), in.walk = true;
            // Behind something low it stays "crouched" and aims: the character itself rises over what
            // its weapon would otherwise point into. Where it does not (the top is off to one side
            // of the line) and there is no sight of them from down there, the officer stands.
            if (p.low && !cop.stand && cop.stateTime > 0.5f && !cop.sees && !c.Metrics().coverRise) cop.stand = true;
            in.crouch = p.low && !cop.stand;
            Shoot(cop, c, in, dt, cop.stateTime);
            // In sight, and a wall in the way of the weapon all the same: on its feet, if it is not;
            // and if that does not clear it, this is no place to shoot from.
            if (cop.walled > 0.45f && p.low && !cop.stand) cop.stand = true, cop.walled = 0.0f;
            else if (cop.walled > 0.9f) cop.blindPeeks = 2, cop.timer = 0.0f, cop.walled = 0.0f;
            cop.timer -= dt;
            const bool empty = c.Ammo() <= 0;
            // Its time is up, but a colleague is crossing open ground and nobody else has a weapon
            // up: it stays, a little, and keeps firing.
            if (cop.timer <= 0.0f && !empty && cop.sees && cop.held < 2.0f && !Hurt(c) && GunsUp(&cop) == 0) {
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
                cop.timer = Rand(tuning.hideMin, tuning.hideMax) * (Hurt(c) ? 1.8f : 1.0f) + (empty ? 0.6f : 0.0f);
                if (cop.blindPeeks >= 2) cop.thinkIn = 0.0f;
            }
            break;
        }
        case Cop::State::Open: {
            // No cover: at a fair range, moving sideways, never the same way for long.
            const float     d       = Flat(pos, lastKnown_);
            const glm::vec3 to      = SafeNormalize(Flatten(lastKnown_ - pos), c.Forward());
            const glm::vec3 across  = glm::cross(kUp, to);
            cop.strafeIn -= dt;
            if (cop.strafeIn <= 0.0f) cop.strafeIn = Rand(1.0f, 2.2f), cop.strafe = Rand() < 0.5f ? -1.0f : 1.0f;
            glm::vec3 move = across * cop.strafe;
            const float range = std::min(tuning.idealRange + 6.0f, cop.reach * 0.8f);
            if (d > range) move += to * 1.2f;
            else if (d < tuning.nearest + 2.0f) move -= to * 1.2f;
            move = SafeNormalize(move, across);
            // Its own place in the squad's arc: its side of the player, at a fair range. Off it, it
            // goes there (a squad in the open is a line round the player, not a huddle); on it, it
            // steps from side to side as above.
            bool      far_ = false;
            glm::vec3 place;
            if (nav_.Nearest(cop.focus + cop.sector * std::clamp(d, tuning.nearest + 3.0f, range), place, 3.0f) &&
                (!tuning.mindWalls || CoverMap::Clear(place + kUp * 1.3f, lastKnown_ + kUp * 1.2f, sim_.Physics()))) {
                const glm::vec3 gap = Flatten(place - pos);
                if (glm::length(gap) > 2.5f) move = glm::normalize(gap), far_ = glm::length(gap) > 7.0f;
            }
            // Not into a wall: the other way, and if that is shut too, stand.
            if (!nav_.Walkable(pos + move * 0.9f)) {
                cop.strafe = -cop.strafe;
                move       = SafeNormalize(across * cop.strafe, across);
                if (!nav_.Walkable(pos + move * 0.9f)) move = glm::vec3(0.0f);
            }
            in.move = move;
            in.walk = !far_;
            Shoot(cop, c, in, dt, cop.stateTime);
            break;
        }
        case Cop::State::Advance: {
            // To a place with a line of fire; once it has one, it fights from where it is.
            const bool there = Follow(cop, c, in, !close, dt);
            if (cop.state != Cop::State::Advance) break;
            if (cop.sees) Shoot(cop, c, in, dt, cop.seenFor);
            // (Ahead of a runner it keeps going with them in sight: it stops when it is there.)
            const bool cutting = chasing_ && cop.role == Cop::Role::Cut;
            // (Going in after them it keeps on until it has had a shot at them, or is on top of them:
            // a sight of them round the door frame is not yet a line of fire.)
            const bool stop = cop.storm ? cop.shots > cop.stormShots || Flat(pos, cop.goal) < 2.2f : cop.seenFor > 0.6f && !cutting;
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
            // The sweep: to the nearest spot nobody has looked at, and on to the next once it has
            // been seen (by this officer or another, from wherever).
            if (cop.spot >= 0 && spots_[static_cast<size_t>(cop.spot)].looked) Release(cop), cop.path.clear(), cop.leg = 0;
            if (cop.spot < 0 && !ChooseSpot(cop, c)) {
                // Everywhere has been looked at and they are not found: they moved meanwhile. Again.
                if (SpotsLeft() == 0) {
                    ++sweeps_;
                    for (Spot& s : spots_) s.looked = false;
                }
                break;
            }
            const int  going = cop.spot;
            const bool there = Follow(cop, c, in, false, dt);
            if (cop.state != Cop::State::Search) {
                // (It could not get there: nor is anyone hiding where nobody can go.)
                if (going >= 0) spots_[static_cast<size_t>(going)].looked = true, spots_[static_cast<size_t>(going)].taker = -1;
                break;
            }
            if (there) spots_[static_cast<size_t>(going)].looked = true, Release(cop), cop.path.clear(), cop.leg = 0;
            else in.lookPoint = spots_[static_cast<size_t>(going)].pos + kUp * 1.3f;
            break;
        }
        case Cop::State::Idle:
        case Cop::State::Down: break;
    }
    // Not aiming: the weapon comes down now, not a second after its last shot (it would be held up
    // at whatever is in front of it meanwhile: a wall, a colleague's back).
    if (!in.aim) in.dropAim = true;
    // Never through a colleague, whatever it is doing: a step away from whoever is at its elbow,
    // and a little to the right of them (two coming at each other pass, they do not dance). One
    // settled behind cover holds its place: it is for the one going by to go round.
    if (cop.state != Cop::State::Hide && cop.state != Cop::State::Peek) {
        glm::vec3 push(0.0f);
        for (const Cop& o : cops_) {
            if (&o == &cop || o.state == Cop::State::Down) continue;
            const Character* oc = sim_.GetCharacter(o.character);
            if (!oc || oc->State() != BodyState::Locomotion) continue;
            // (Where the two will be in a moment: at a run they are on each other before a step
            // aside that waits for arm's length can be taken.)
            glm::vec3 away = Flatten((pos + c.Velocity() * 0.22f) - (oc->Position() + oc->Velocity() * 0.22f));
            float     d    = std::min(glm::length(away), glm::length(Flatten(pos - oc->Position())) + 0.15f);
            if (d >= kApart) continue;
            if (d < 1e-3f) away = (&cop < &o ? 1.0f : -1.0f) * glm::cross(kUp, c.Forward()), d = 1e-3f;
            const glm::vec3 n = SafeNormalize(away, c.Forward());
            push += (n + glm::cross(kUp, n) * 0.35f) * ((kApart - d) / kApart);
        }
        const float p = glm::length(push);
        if (p > 1e-3f) {
            const glm::vec3 move = in.move + push * 2.2f;
            in.move   = glm::length(move) > 1.0f ? glm::normalize(move) : move;
            in.sprint = false;
        }
    }
    return in;
}

}  // namespace loco
