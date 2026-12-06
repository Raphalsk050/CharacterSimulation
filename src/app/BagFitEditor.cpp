#include "app/BagFitEditor.h"

#include <ImGuizmo.h>
#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstring>

#include "sim/Simulation.h"

namespace loco {

namespace {

constexpr float kPickPixels = 14.0f;

Xform FromMat4(const glm::mat4& m) {
    glm::mat3 r(m);
    for (int i = 0; i < 3; ++i) r[i] = SafeNormalize(r[i], glm::vec3(i == 0, i == 1, i == 2));
    return {glm::vec3(m[3]), glm::normalize(glm::quat_cast(r))};
}

bool Same(const BagWear& a, const BagWear& b) {
    if (a.bone != b.bone || a.pos != b.pos || a.turn != b.turn || a.ends[0] != b.ends[0] || a.ends[1] != b.ends[1] || a.strap.size() != b.strap.size()) return false;
    if (a.width != b.width || a.thickness != b.thickness || a.follow != b.follow || a.spring != b.spring || a.damping != b.damping || a.collide != b.collide) return false;
    if (a.endTwist[0] != b.endTwist[0] || a.endTwist[1] != b.endTwist[1]) return false;
    for (size_t i = 0; i < a.strap.size(); ++i) {
        if (a.strap[i].bone != b.strap[i].bone || a.strap[i].pos != b.strap[i].pos || a.strap[i].twist != b.strap[i].twist) return false;
    }
    return true;
}

bool BoneCombo(const char* label, WearBone& bone) {
    bool changed = false;
    if (ImGui::BeginCombo(label, WearBoneName(bone))) {
        for (int i = 0; i < static_cast<int>(WearBone::Count); ++i) {
            const WearBone b = static_cast<WearBone>(i);
            if (ImGui::Selectable(WearBoneName(b), b == bone)) {
                changed = b != bone;
                bone    = b;
            }
        }
        ImGui::EndCombo();
    }
    return changed;
}

// Across the strap's run `t` with no twist, then turned `deg` about it.
glm::vec3 Across(const glm::vec3& t, float deg) {
    const glm::vec3 y = SafeNormalize(glm::cross(t, kUp), SafeNormalize(glm::cross(t, kFwd), glm::vec3(1, 0, 0)));
    return glm::angleAxis(Radians(deg), t) * y;
}

glm::quat RunFrame(const glm::vec3& t, float deg) {
    const glm::vec3 y = Across(t, deg);
    return glm::normalize(glm::quat_cast(glm::mat3(t, y, glm::cross(t, y))));
}

}  // namespace

glm::vec3 BagFitEditor::Along(Simulation& sim, const BagWear& wear) const {
    const std::vector<Marker> m = Markers(sim, wear);
    if (m.size() < 3) return kFwd;
    std::vector<glm::vec3> run = {m[1].at};  // end 1, the points, end 2
    for (size_t i = 3; i < m.size(); ++i) run.push_back(m[i].at);
    run.push_back(m[2].at);
    const int last = static_cast<int>(run.size()) - 1;
    const int k    = pick_ == Pick::End0 ? 0 : pick_ == Pick::End1 ? last : std::clamp(index_ + 1, 0, last);
    return SafeNormalize(run[static_cast<size_t>(std::min(k + 1, last))] - run[static_cast<size_t>(std::max(k - 1, 0))], kFwd);
}

float* BagFitEditor::Twist(BagWear& wear) const {
    if (pick_ == Pick::End0 || pick_ == Pick::End1) return &wear.endTwist[pick_ == Pick::End0 ? 0 : 1];
    if (pick_ == Pick::Point && index_ >= 0 && index_ < static_cast<int>(wear.strap.size())) return &wear.strap[static_cast<size_t>(index_)].twist;
    return nullptr;
}

glm::vec3 BagFitEditor::Forward() const {
    const float y = Radians(yaw_), p = Radians(pitch_);
    return {std::cos(p) * std::cos(y), std::sin(p), std::cos(p) * std::sin(y)};
}

BagWears::Entry* BagFitEditor::Entry(Simulation& sim, std::string* model) const {
    const int bag = sim.Player().WornBag();
    if (bag < 0 || bag >= static_cast<int>(sim.Props().size())) return nullptr;
    const Prop& p = sim.Props()[static_cast<size_t>(bag)];
    if (model) *model = p.def.model;
    BagWears::Entry& e = BagWears::Get(p.def.model);
    return e.has ? &e : nullptr;
}

void BagFitEditor::Toggle(Simulation& sim, const glm::vec3& eye, const glm::vec3& forward) {
    open_ = !open_;
    std::string model;
    if (BagWears::Entry* e = Entry(sim, &model)) {
        e->still = open_;
        if (!open_ && dirty_) Save(*e, model);  // closing keeps what was changed
    }
    if (!open_) return;
    pause_ = true;
    eye_      = eye;
    yaw_      = Degrees(std::atan2(forward.z, forward.x));
    pitch_    = Degrees(std::asin(std::clamp(forward.y, -1.0f, 1.0f)));
    pivot_    = Pivot(sim);
    haveLast_ = false;
    status_.clear();
}

glm::vec3 BagFitEditor::Pivot(Simulation& sim) const {
    BagWears::Entry* e = Entry(sim);
    if (!e) return sim.Player().ChestWorld();
    for (const Marker& m : Markers(sim, e->wear)) {
        if (m.pick == pick_ && (m.pick != Pick::Point || m.index == index_)) return m.at;
    }
    return sim.Player().ChestWorld();
}

std::vector<BagFitEditor::Marker> BagFitEditor::Markers(Simulation& sim, const BagWear& wear) const {
    std::vector<Marker> out;
    const Character&    pl  = sim.Player();
    const int           bag = pl.WornBag();
    if (bag < 0) return out;
    const Prop& p     = sim.Props()[static_cast<size_t>(bag)];
    const Xform place = pl.WearFrame(wear.bone) * Xform{wear.pos, wear.Turn()};
    out.push_back({Pick::Bag, 0, place.pos});
    for (int e = 0; e < 2; ++e) {
        const glm::vec3 at = p.soft && p.soft->Ready() ? p.soft->Deformed(wear.ends[e]) : place.Apply(wear.ends[e]);
        out.push_back({e == 0 ? Pick::End0 : Pick::End1, e, at});
    }
    for (size_t i = 0; i < wear.strap.size(); ++i) out.push_back({Pick::Point, static_cast<int>(i), pl.WearFrame(wear.strap[i].bone).Apply(wear.strap[i].pos)});
    return out;
}

std::vector<BagFitEditor::Marker> BagFitEditor::MarkersNow(Simulation& sim) const {
    BagWears::Entry* e = Entry(sim);
    return e ? Markers(sim, e->wear) : std::vector<Marker>{};
}

bool BagFitEditor::ToScreen(const glm::mat4& viewProj, const glm::vec2& display, const glm::vec2& origin, const glm::vec3& p, glm::vec2& out) {
    const glm::vec4 c = viewProj * glm::vec4(p, 1.0f);
    if (c.w <= 1e-4f) return false;  // behind the eye
    out = origin + glm::vec2((c.x / c.w * 0.5f + 0.5f) * display.x, (0.5f - c.y / c.w * 0.5f) * display.y);
    return true;
}

bool BagFitEditor::PickAt(Simulation& sim, const glm::mat4& viewProj, const glm::vec2& display, const glm::vec2& mouse, float reach, const glm::vec2& origin) {
    float best  = reach;
    bool  found = false;
    for (const Marker& m : MarkersNow(sim)) {
        glm::vec2 s;
        if (!ToScreen(viewProj, display, origin, m.at, s)) continue;
        const float d = glm::distance(s, mouse);
        if (d < best) best = d, pick_ = m.pick, index_ = m.index, found = true;
    }
    return found;
}

bool BagFitEditor::SelectedWorld(Simulation& sim, const BagWear& wear, glm::mat4& out) const {
    const Character& pl    = sim.Player();
    const int        bag   = pl.WornBag();
    if (bag < 0) return false;
    const Prop&      p     = sim.Props()[static_cast<size_t>(bag)];
    const Xform      place = pl.WearFrame(wear.bone) * Xform{wear.pos, wear.Turn()};
    switch (pick_) {
        case Pick::Bag: out = place.ToMat4(); return true;
        case Pick::End0:
        case Pick::End1: {
            const int   e   = pick_ == Pick::End0 ? 0 : 1;
            const Xform fit = p.soft && p.soft->Ready() ? p.soft->Pose() : place;
            out             = Xform{fit.Apply(wear.ends[e]), RunFrame(Along(sim, wear), wear.endTwist[e])}.ToMat4();
            return true;
        }
        case Pick::Point: {
            if (index_ < 0 || index_ >= static_cast<int>(wear.strap.size())) return false;
            const WearPoint& q = wear.strap[static_cast<size_t>(index_)];
            const Xform      f = pl.WearFrame(q.bone);
            out                = Xform{f.Apply(q.pos), RunFrame(Along(sim, wear), q.twist)}.ToMat4();
            return true;
        }
    }
    return false;
}

void BagFitEditor::ApplyWorld(Simulation& sim, BagWear& wear, const glm::mat4& world) {
    const Character& pl  = sim.Player();
    const int        bag = pl.WornBag();
    if (bag < 0) return;
    const Prop&      p = sim.Props()[static_cast<size_t>(bag)];
    const Xform      w = FromMat4(world);
    switch (pick_) {
        case Pick::Bag: {
            const Xform local = pl.WearFrame(wear.bone).Inverse() * w;
            wear.pos          = local.pos;
            wear.SetTurn(local.rot);
            break;
        }
        case Pick::End0:
        case Pick::End1: {
            const Xform place = pl.WearFrame(wear.bone) * Xform{wear.pos, wear.Turn()};
            const Xform fit   = p.soft && p.soft->Ready() ? p.soft->Pose() : place;
            wear.ends[pick_ == Pick::End0 ? 0 : 1] = fit.Inverse().Apply(w.pos);
            break;
        }
        case Pick::Point:
            if (index_ >= 0 && index_ < static_cast<int>(wear.strap.size())) {
                WearPoint& q = wear.strap[static_cast<size_t>(index_)];
                q.pos        = pl.WearFrame(q.bone).Inverse().Apply(w.pos);
            }
            break;
    }
}

void BagFitEditor::TrackUndo(const BagWear& now) {
    if (!haveLast_) {
        last_     = now;
        haveLast_ = true;
        return;
    }
    if (!Same(now, last_)) {
        if (!changing_) {
            undo_.push_back(last_);
            if (undo_.size() > 100) undo_.erase(undo_.begin());
            redo_.clear();
            status_ = "changed (not saved)";
            dirty_  = true;
        }
        changing_ = true;
    } else {
        changing_ = false;
    }
    last_ = now;
}

void BagFitEditor::Update(float dt, const Input& in, Simulation& sim) {
    if (!open_) return;
    std::string      model;
    BagWears::Entry* entry = Entry(sim, &model);
    // Keys of the editor (not while typing in a field, not while flying).
    // (Ctrl with a letter also while a field of the panel has the keys, not while typing in it.)
    const bool ctrl = in.ctrl || ImGui::GetIO().KeyCtrl;
    if (!in.right && ctrl && !ImGui::GetIO().WantTextInput && entry) {
        if (in.zPressed) Undo(*entry);
        if (in.yPressed) Redo(*entry);
        if (in.sPressed) Save(*entry, model);
    }
    if (!in.uiWantsKeys && !in.right && !ctrl) {
        if (in.wPressed) turn_ = false;
        if (in.ePressed) turn_ = true;
        if (in.fPressed) Focus(sim);
    }
    if (!freeCam_) return;
    const glm::vec3 f     = Forward();
    const glm::vec3 right = SafeNormalize(glm::cross(f, kUp), glm::vec3(1, 0, 0));
    const glm::vec3 up    = glm::cross(right, f);
    const bool      mouse = !in.uiWantsMouse || in.right || in.middle || orbiting_;
    if (in.right && mouse) {
        // Look round and fly.
        yaw_ += in.mouseDelta.x * 0.15f;
        pitch_ = std::clamp(pitch_ - in.mouseDelta.y * 0.15f, -89.0f, 89.0f);
        if (in.scroll != 0.0f) speed_ = std::clamp(speed_ * std::pow(1.25f, in.scroll), 0.1f, 40.0f);
        const glm::vec3 move = f * (static_cast<float>(in.w) - static_cast<float>(in.s)) + right * (static_cast<float>(in.d) - static_cast<float>(in.a)) +
                               kUp * (static_cast<float>(in.e) - static_cast<float>(in.q));
        eye_ += move * speed_ * (in.shift ? 3.0f : 1.0f) * dt;
    } else if (in.middle && mouse) {
        const float k = 0.0015f * std::max(glm::distance(eye_, pivot_), 0.3f);
        eye_ += -right * in.mouseDelta.x * k + up * in.mouseDelta.y * k;
        pivot_ += -right * in.mouseDelta.x * k + up * in.mouseDelta.y * k;
    } else if (in.alt && in.left && (mouse || orbiting_)) {
        orbiting_        = true;
        const float dist = std::max(glm::distance(eye_, pivot_), 0.2f);
        yaw_ += in.mouseDelta.x * 0.3f;
        pitch_ = std::clamp(pitch_ - in.mouseDelta.y * 0.3f, -89.0f, 89.0f);
        eye_   = pivot_ - Forward() * dist;
    } else if (in.scroll != 0.0f && !in.uiWantsMouse) {
        const float dist = glm::distance(eye_, pivot_);
        eye_ += f * in.scroll * std::max(dist * 0.15f, 0.03f);
    }
    if (!in.left) orbiting_ = false;
}

void BagFitEditor::Draw(Simulation& sim, const glm::mat4& view, const glm::mat4& proj) {
    if (!open_) return;
    const ImGuiIO& io = ImGui::GetIO();
    display_          = {io.DisplaySize.x, io.DisplaySize.y};
    std::string      model;
    BagWears::Entry* entry = Entry(sim, &model);
    bool             keep  = true;
    Menu(sim, entry, model);
    if (!open_) return;  // closed from the menu
    entry = Entry(sim, &model);  // (the menu may have put a bag on or taken it off)
    if (showPanel_) {
        ImGui::SetNextWindowSize(ImVec2(400.0f, 680.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowPos(ImVec2(display_.x - 420.0f, 28.0f), ImGuiCond_FirstUseEver);
        if (ImGui::Begin("Bag fit (F8)", &keep)) {
            if (!entry) {
                ImGui::TextWrapped("Not wearing a bag.");
                if (ImGui::Button("Put on the nearest bag")) PutOnNearest(sim);
                if (!status_.empty()) ImGui::TextUnformatted(status_.c_str());
            } else {
                Panel(sim, *entry, model);
            }
        }
        ImGui::End();
    }
    if (!keep) {
        Toggle(sim, eye_, Forward());
        return;
    }
    if (!entry) return;
    BagWear& wear = entry->wear;

    // Markers: the bag, the strap's ends (1, 2) and its points, the points joined in order.
    // (ImGui viewports are on: its coordinates are the desktop's, the view's top left at the
    // window's place on it, as the HUD's crosshair has it.)
    const glm::mat4 vp     = proj * view;
    const ImVec2    corner = ImGui::GetMainViewport()->Pos;
    const glm::vec2 origin(corner.x, corner.y);
    auto            toScreen = [&](const glm::vec3& p, ImVec2& s) {
        glm::vec2 at;
        if (!ToScreen(vp, display_, origin, p, at)) return false;
        s = ImVec2(at.x, at.y);
        return true;
    };
    const std::vector<Marker> marks = Markers(sim, wear);
    ImDrawList*               dl    = ImGui::GetBackgroundDrawList();
    ImVec2                    prev;
    bool                      havePrev = false;
    const ImU32               line = IM_COL32(230, 230, 230, 140), point = IM_COL32(60, 200, 255, 255), end = IM_COL32(255, 150, 40, 255), bagCol = IM_COL32(120, 255, 120, 255),
                selCol = IM_COL32(255, 230, 0, 255);
    auto selected = [&](const Marker& m) { return m.pick == pick_ && (m.pick != Pick::Point || m.index == index_); };
    std::vector<ImVec2> order;  // end 1, the points, end 2: the strap's run
    ImVec2              s;
    if (marks.size() >= 3 && toScreen(marks[1].at, s)) order.push_back(s);
    for (const Marker& m : marks) {
        if (m.pick == Pick::Point && toScreen(m.at, s)) order.push_back(s);
    }
    if (marks.size() >= 3 && toScreen(marks[2].at, s)) order.push_back(s);
    for (const ImVec2& o : order) {
        if (havePrev) dl->AddLine(prev, o, line, 1.0f);
        prev     = o;
        havePrev = true;
    }
    for (const Marker& m : marks) {
        if (!toScreen(m.at, s)) continue;
        const bool  sel = selected(m);
        const ImU32 col = sel ? selCol : m.pick == Pick::Bag ? bagCol : m.pick == Pick::Point ? point : end;
        const float r   = sel ? 7.0f : 5.0f;
        if (m.pick == Pick::Bag) {
            dl->AddRect(ImVec2(s.x - r, s.y - r), ImVec2(s.x + r, s.y + r), col, 0.0f, 0, 2.0f);
        } else {
            dl->AddCircleFilled(s, r, col);
            dl->AddCircle(s, r + 1.0f, IM_COL32(0, 0, 0, 200), 0, 1.5f);
        }
        char label[16];
        if (m.pick == Pick::Point) std::snprintf(label, sizeof(label), "%d", m.index + 1);
        else if (m.pick == Pick::Bag) std::snprintf(label, sizeof(label), "bag");
        else std::snprintf(label, sizeof(label), "end %d", m.index + 1);
        dl->AddText(ImVec2(s.x + r + 3.0f, s.y - r - 2.0f), IM_COL32(0, 0, 0, 220), label);
        dl->AddText(ImVec2(s.x + r + 2.0f, s.y - r - 3.0f), col, label);
    }

    // A click on a marker picks it: ImGui's own click and cursor (the space the markers are drawn
    // in), not on a panel, not while the gizmo is held or Alt orbits; over the gizmo's handles only
    // a click right on a marker's dot.
    if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !io.KeyAlt && !ImGui::IsWindowHovered(ImGuiHoveredFlags_AnyWindow) && !ImGui::IsAnyItemActive() &&
        !ImGuizmo::IsUsing()) {
        PickAt(sim, vp, display_, {io.MousePos.x, io.MousePos.y}, ImGuizmo::IsOver() ? 6.0f : kPickPixels, origin);
    }

    // The gizmo on the selected thing.
    ImGuizmo::SetOrthographic(false);
    ImGuizmo::BeginFrame();
    ImGuizmo::SetRect(origin.x, origin.y, display_.x, display_.y);
    glm::mat4 world;
    if (SelectedWorld(sim, wear, world)) {
        // Turning a strap point or end: about the strap's run alone (its local x).
        const bool          rotate = turn_;
        const bool          onRun  = rotate && pick_ != Pick::Bag;
        const ImGuizmo::OPERATION op = !rotate ? ImGuizmo::TRANSLATE : onRun ? ImGuizmo::ROTATE_X : ImGuizmo::ROTATE;
        const bool          snapping = snap_ || ImGui::GetIO().KeyCtrl;
        const float         step     = rotate ? snapTurn_ : snapMove_;
        float               snap[3]  = {step, step, step};
        glm::mat4           v = view, pr = proj;
        if (ImGuizmo::Manipulate(&v[0][0], &pr[0][0], op, local_ || onRun ? ImGuizmo::LOCAL : ImGuizmo::WORLD, &world[0][0], nullptr, snapping ? snap : nullptr)) {
            if (float* tw = onRun ? Twist(wear) : nullptr) {
                // The twist: the gizmo's y against the strap's untwisted across, about the run.
                const glm::vec3 t  = Along(sim, wear);
                const glm::vec3 y0 = Across(t, 0.0f), y = SafeNormalize(glm::vec3(world[1]), y0);
                *tw = Degrees(std::atan2(glm::dot(glm::cross(y0, y), t), glm::dot(y0, y)));
            } else if (!onRun) {
                ApplyWorld(sim, wear, world);
            }
            ++entry->version;
        }
    }
    TrackUndo(wear);
}

void BagFitEditor::Panel(Simulation& sim, BagWears::Entry& entry, const std::string& model) {
    BagWear&    wear = entry.wear;
    Character&  pl   = sim.Player();
    ImGui::Text("%s", model.c_str());
    ImGui::TextDisabled("%s", entry.fromFile ? BagWears::Path(model).c_str() : "no file yet: laid out by the wearer");
    if (ImGui::Button("Save (Ctrl+S)")) Save(entry, model);
    ImGui::SameLine();
    if (ImGui::Button("Reload")) ReloadFile(sim, entry, model);
    ImGui::SameLine();
    if (ImGui::Button("Default")) Default(sim, entry);
    ImGui::SameLine();
    ImGui::BeginDisabled(undo_.empty());
    if (ImGui::Button("Undo")) Undo(entry);
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(redo_.empty());
    if (ImGui::Button("Redo")) Redo(entry);
    ImGui::EndDisabled();
    if (!status_.empty()) ImGui::TextUnformatted(status_.c_str());

    ImGui::SeparatorText("View");
    ImGui::Checkbox("Free camera", &freeCam_);
    ImGui::SameLine();
    ImGui::Checkbox("No swing", &entry.still);
    ImGui::SameLine();
    ImGui::Checkbox("Body stopped (P)", &pause_);
    ImGui::TextDisabled("Right mouse: look, WASD/QE fly, wheel speed");
    ImGui::TextDisabled("Wheel: zoom   Middle: pan   Alt+left: orbit   F: focus");

    ImGui::SeparatorText("Gizmo");
    if (ImGui::RadioButton("Move (W)", !turn_)) turn_ = false;
    ImGui::SameLine();
    if (ImGui::RadioButton("Turn (E)", turn_)) turn_ = true;
    ImGui::Checkbox("Local axes", &local_);
    ImGui::SameLine();
    ImGui::Checkbox("Snap (or hold Ctrl)", &snap_);
    ImGui::SetNextItemWidth(90.0f);
    float cm = snapMove_ * 100.0f;
    if (ImGui::DragFloat("cm##snap", &cm, 0.05f, 0.05f, 10.0f, "%.2f")) snapMove_ = cm / 100.0f;
    ImGui::SameLine();
    ImGui::SetNextItemWidth(90.0f);
    ImGui::DragFloat("deg##snap", &snapTurn_, 0.1f, 0.5f, 45.0f, "%.1f");

    ImGui::SeparatorText("Pick (or click a marker)");
    if (ImGui::BeginListBox("##picks", ImVec2(-1.0f, 150.0f))) {
        if (ImGui::Selectable("bag", pick_ == Pick::Bag)) pick_ = Pick::Bag;
        if (ImGui::Selectable("end 1 (sewn on the bag)", pick_ == Pick::End0)) pick_ = Pick::End0;
        for (size_t i = 0; i < wear.strap.size(); ++i) {
            char label[64];
            std::snprintf(label, sizeof(label), "point %zu (%s)", i + 1, WearBoneName(wear.strap[i].bone));
            if (ImGui::Selectable(label, pick_ == Pick::Point && index_ == static_cast<int>(i))) pick_ = Pick::Point, index_ = static_cast<int>(i);
        }
        if (ImGui::Selectable("end 2 (sewn on the bag)", pick_ == Pick::End1)) pick_ = Pick::End1;
        ImGui::EndListBox();
    }
    bool changed = false;
    switch (pick_) {
        case Pick::Bag:
            ImGui::TextDisabled("The bag's middle, the body's rest pose (m); its turn (deg)");
            if (WearBone b = wear.bone; BoneCombo("carried by", b)) {
                // Kept where it is: its place carried over to the other bone.
                const Xform place = pl.WearFrame(wear.bone) * Xform{wear.pos, wear.Turn()};
                const Xform local = pl.WearFrame(b).Inverse() * place;
                wear.bone         = b;
                wear.pos          = local.pos;
                wear.SetTurn(local.rot);
                changed = true;
            }
            changed |= ImGui::DragFloat3("position", &wear.pos.x, 0.001f, -2.0f, 2.0f, "%.3f");
            changed |= ImGui::DragFloat3("turn", &wear.turn.x, 0.2f, -180.0f, 180.0f, "%.1f");
            break;
        case Pick::End0:
        case Pick::End1: {
            ImGui::TextDisabled("Where the strap is sewn on, the bag's frame (m)");
            changed |= ImGui::DragFloat3("on the bag", &wear.ends[pick_ == Pick::End0 ? 0 : 1].x, 0.001f, -1.0f, 1.0f, "%.3f");
            changed |= ImGui::DragFloat("twist (deg)", &wear.endTwist[pick_ == Pick::End0 ? 0 : 1], 0.5f, -180.0f, 180.0f, "%.1f");
            break;
        }
        case Pick::Point: {
            if (index_ < 0 || index_ >= static_cast<int>(wear.strap.size())) {
                pick_ = Pick::Bag;
                break;
            }
            WearPoint& q = wear.strap[static_cast<size_t>(index_)];
            ImGui::TextDisabled("Fixed on the body: the rest pose (m), carried by a bone");
            if (WearBone b = q.bone; BoneCombo("carried by", b)) {
                const glm::vec3 at = pl.WearFrame(q.bone).Apply(q.pos);
                q.bone             = b;
                q.pos              = pl.WearFrame(b).Inverse().Apply(at);
                changed            = true;
            }
            changed |= ImGui::DragFloat3("position", &q.pos.x, 0.001f, -2.0f, 2.0f, "%.3f");
            changed |= ImGui::DragFloat("twist (deg)", &q.twist, 0.5f, -180.0f, 180.0f, "%.1f");
            break;
        }
    }
    if (changed) ++entry.version;
    changed = false;
    // Points: add one after the picked one (half way to the next), take it away, move it along.
    if (ImGui::Button("Add point")) AddPoint(sim, entry);
    ImGui::SameLine();
    ImGui::BeginDisabled(pick_ != Pick::Point || wear.strap.empty());
    if (ImGui::Button("Remove point")) RemovePoint(entry);
    ImGui::SameLine();
    if (ImGui::Button("Earlier")) MovePoint(entry, -1);
    ImGui::SameLine();
    if (ImGui::Button("Later")) MovePoint(entry, +1);
    ImGui::EndDisabled();

    ImGui::SeparatorText("Strap");
    float widthCm = wear.width * 100.0f, thickMm = wear.thickness * 1000.0f;
    if (ImGui::DragFloat("width (cm)", &widthCm, 0.05f, 0.5f, 12.0f, "%.2f")) wear.width = widthCm / 100.0f, changed = true;
    if (ImGui::DragFloat("thickness (mm)", &thickMm, 0.1f, 0.5f, 20.0f, "%.1f")) wear.thickness = thickMm / 1000.0f, changed = true;

    ImGui::SeparatorText("Swing");
    changed |= ImGui::SliderFloat("stuck to the back", &wear.follow, 0.0f, 1.0f, "%.2f");
    changed |= ImGui::SliderFloat("swing (Hz)", &wear.spring, 0.3f, 6.0f, "%.2f");
    changed |= ImGui::SliderFloat("damping (of critical)", &wear.damping, 0.0f, 1.5f, "%.2f");
    changed |= ImGui::Checkbox("kept off the back", &wear.collide);
    if (changed) ++entry.version;

    ImGui::Separator();
    if (ImGui::Button("Take the bag off")) wantDrop_ = true;
}

void BagFitEditor::Save(BagWears::Entry& entry, const std::string& model) {
    std::string error;
    const std::string path = BagWears::Path(model);
    const bool        ok   = BagWears::Write(path, entry.wear, &error);
    status_                = ok ? "saved: " + path : "not saved: " + error;
    if (ok) entry.fromFile = true, dirty_ = false;
}

void BagFitEditor::ReloadFile(Simulation& sim, BagWears::Entry& entry, const std::string& model) {
    BagWears::Reload(model);
    Character& pl = sim.Player();
    if (!entry.has && pl.WornBag() >= 0) {
        entry.wear = pl.DefaultWear(sim.Props()[static_cast<size_t>(pl.WornBag())].def.shape.half);
        entry.has  = true;
    }
    entry.still = true;
    status_     = entry.error.empty() ? "reloaded" : "file broken: " + entry.error;
}

void BagFitEditor::Default(Simulation& sim, BagWears::Entry& entry) {
    Character& pl = sim.Player();
    if (pl.WornBag() < 0) return;
    entry.wear = pl.DefaultWear(sim.Props()[static_cast<size_t>(pl.WornBag())].def.shape.half);
    ++entry.version;
    status_ = "laid out by the wearer (not saved)";
}

void BagFitEditor::Undo(BagWears::Entry& entry) {
    if (undo_.empty()) return;
    redo_.push_back(entry.wear);
    entry.wear = undo_.back();
    undo_.pop_back();
    dirty_ = true;
    last_ = entry.wear;
    ++entry.version;
}

void BagFitEditor::Redo(BagWears::Entry& entry) {
    if (redo_.empty()) return;
    undo_.push_back(entry.wear);
    entry.wear = redo_.back();
    redo_.pop_back();
    dirty_ = true;
    last_ = entry.wear;
    ++entry.version;
}

void BagFitEditor::AddPoint(Simulation& sim, BagWears::Entry& entry) {
    BagWear&                  wear  = entry.wear;
    const std::vector<Marker> marks = Markers(sim, wear);
    if (marks.size() < 3) return;
    const int at = pick_ == Pick::Point ? index_ + 1 : pick_ == Pick::End1 ? static_cast<int>(wear.strap.size()) : 0;
    // The run: end 1, points, end 2 (markers 1, 3.., 2).
    std::vector<glm::vec3> run = {marks[1].at};
    for (size_t i = 3; i < marks.size(); ++i) run.push_back(marks[i].at);
    run.push_back(marks[2].at);
    const glm::vec3 mid  = (run[static_cast<size_t>(at)] + run[static_cast<size_t>(at + 1)]) * 0.5f;
    const WearBone  bone = !wear.strap.empty() ? wear.strap[static_cast<size_t>(std::clamp(at - 1, 0, static_cast<int>(wear.strap.size()) - 1))].bone : WearBone::Chest;
    wear.strap.insert(wear.strap.begin() + at, WearPoint{bone, sim.Player().WearFrame(bone).Inverse().Apply(mid)});
    pick_  = Pick::Point;
    index_ = at;
    ++entry.version;
}

void BagFitEditor::RemovePoint(BagWears::Entry& entry) {
    BagWear& wear = entry.wear;
    if (pick_ != Pick::Point || index_ < 0 || index_ >= static_cast<int>(wear.strap.size())) return;
    wear.strap.erase(wear.strap.begin() + index_);
    index_ = std::max(0, index_ - 1);
    if (wear.strap.empty()) pick_ = Pick::Bag;
    ++entry.version;
}

void BagFitEditor::MovePoint(BagWears::Entry& entry, int by) {
    BagWear&  wear = entry.wear;
    const int to   = index_ + by;
    if (pick_ != Pick::Point || index_ < 0 || to < 0 || to >= static_cast<int>(wear.strap.size())) return;
    std::swap(wear.strap[static_cast<size_t>(index_)], wear.strap[static_cast<size_t>(to)]);
    index_ = to;
    ++entry.version;
}

void BagFitEditor::Focus(Simulation& sim) {
    pivot_ = Pivot(sim);
    eye_   = pivot_ - Forward() * 0.9f;
}

void BagFitEditor::PutOnNearest(Simulation& sim) {
    // The nearest free bag: the player put by it, and it on the back.
    int   best  = -1;
    float bestD = 1e9f;
    for (size_t i = 0; i < sim.Props().size(); ++i) {
        const Prop& p = sim.Props()[i];
        if (p.def.bag <= 0 || p.heldBy >= 0 || p.inBag || p.body < 0) continue;
        const float d = glm::distance(sim.Physics().GetPose(p.body).pos, sim.Player().Position());
        if (d < bestD) best = static_cast<int>(i), bestD = d;
    }
    if (best < 0) {
        status_ = "no free bag in the level";
        return;
    }
    const glm::vec3 at = sim.Physics().GetPose(sim.Props()[static_cast<size_t>(best)].body).pos;
    glm::vec3       to = sim.Player().Position() - at;
    to.y               = 0.0f;
    to                 = SafeNormalize(to, glm::vec3(0, 0, 1));
    sim.TeleportPlayer({at.x + to.x * 0.8f, at.y - 0.5f, at.z + to.z * 0.8f}, std::atan2(-to.x, -to.z));
    sim.Player().WearBag(best);
    if (BagWears::Entry* e = Entry(sim)) e->still = true;
    status_ = "put on";
}

// The menu bar along the top of the screen: everything the editor does, with its key.
void BagFitEditor::Menu(Simulation& sim, BagWears::Entry* entry, const std::string& model) {
    if (!ImGui::BeginMainMenuBar()) return;
    const bool wearing = entry != nullptr;
    if (ImGui::BeginMenu("File")) {
        if (ImGui::MenuItem("Save", "Ctrl+S", false, wearing)) Save(*entry, model);
        if (ImGui::MenuItem("Reload from file", nullptr, false, wearing)) ReloadFile(sim, *entry, model);
        if (ImGui::MenuItem("Default layout", nullptr, false, wearing)) Default(sim, *entry);
        if (wearing) ImGui::TextDisabled("%s", BagWears::Path(model).c_str());
        ImGui::Separator();
        if (ImGui::MenuItem("Close editor", "F8")) Toggle(sim, eye_, Forward());
        ImGui::EndMenu();
    }
    if (!open_) {
        ImGui::EndMainMenuBar();
        return;
    }
    if (ImGui::BeginMenu("Edit", wearing)) {
        if (ImGui::MenuItem("Undo", "Ctrl+Z", false, !undo_.empty())) Undo(*entry);
        if (ImGui::MenuItem("Redo", "Ctrl+Y", false, !redo_.empty())) Redo(*entry);
        ImGui::Separator();
        const bool onPoint = pick_ == Pick::Point && !entry->wear.strap.empty();
        if (ImGui::MenuItem("Add strap point after the picked one")) AddPoint(sim, *entry);
        if (ImGui::MenuItem("Remove picked point", nullptr, false, onPoint)) RemovePoint(*entry);
        if (ImGui::MenuItem("Move point earlier", nullptr, false, onPoint && index_ > 0)) MovePoint(*entry, -1);
        if (ImGui::MenuItem("Move point later", nullptr, false, onPoint && index_ + 1 < static_cast<int>(entry->wear.strap.size()))) MovePoint(*entry, +1);
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Pick", wearing)) {
        if (ImGui::MenuItem("Bag", nullptr, pick_ == Pick::Bag)) pick_ = Pick::Bag;
        if (ImGui::MenuItem("End 1 (sewn on the bag)", nullptr, pick_ == Pick::End0)) pick_ = Pick::End0;
        for (size_t i = 0; i < entry->wear.strap.size(); ++i) {
            char label[64];
            std::snprintf(label, sizeof(label), "Point %zu (%s)", i + 1, WearBoneName(entry->wear.strap[i].bone));
            if (ImGui::MenuItem(label, nullptr, pick_ == Pick::Point && index_ == static_cast<int>(i))) pick_ = Pick::Point, index_ = static_cast<int>(i);
        }
        if (ImGui::MenuItem("End 2 (sewn on the bag)", nullptr, pick_ == Pick::End1)) pick_ = Pick::End1;
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Gizmo", wearing)) {
        if (ImGui::MenuItem("Move", "W", !turn_)) turn_ = false;
        if (ImGui::MenuItem("Turn (strap: about its run)", "E", turn_)) turn_ = true;
        ImGui::Separator();
        ImGui::MenuItem("Local axes", nullptr, &local_);
        ImGui::MenuItem("Snap", "hold Ctrl", &snap_);
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("View")) {
        ImGui::MenuItem("Panel", nullptr, &showPanel_);
        ImGui::MenuItem("Free camera", nullptr, &freeCam_);
        ImGui::MenuItem("Body stopped", "P", &pause_);
        if (ImGui::MenuItem("Focus the picked thing", "F", false, wearing && freeCam_)) Focus(sim);
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Bag")) {
        if (wearing) {
            ImGui::MenuItem("No swing (held at its place)", nullptr, &entry->still);
            if (ImGui::MenuItem("Kept off the body", nullptr, &entry->wear.collide)) ++entry->version;
            ImGui::Separator();
            if (ImGui::MenuItem("Take the bag off")) wantDrop_ = true;
        } else if (ImGui::MenuItem("Put on the nearest bag")) {
            PutOnNearest(sim);
        }
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Help")) {
        ImGui::TextDisabled("Right mouse held: look round; W A S D fly, Q E down / up");
        ImGui::TextDisabled("  Shift faster; wheel while held: flying speed");
        ImGui::TextDisabled("Wheel: towards the picked thing   Middle mouse: pan");
        ImGui::TextDisabled("Alt + left mouse: orbit   F: focus the picked thing");
        ImGui::TextDisabled("Left mouse on a marker: pick it   W move   E turn   Ctrl snap");
        ImGui::TextDisabled("P stop / start the body");
        ImGui::TextDisabled("Ctrl+S save   Ctrl+Z undo   Ctrl+Y redo   F8 close (saves)");
        ImGui::EndMenu();
    }
    if (!status_.empty()) {
        ImGui::Separator();
        ImGui::TextDisabled("%s", status_.c_str());
    }
    ImGui::EndMainMenuBar();
}

}  // namespace loco
