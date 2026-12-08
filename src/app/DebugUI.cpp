#include "app/DebugUI.h"

#include <filesystem>
#include <string>

#include <imgui.h>

#include "engine/Application.h"
#include "engine/Renderer.h"
#include "engine/renderer/SceneRenderer.h"
#include "world/Weapons.h"

namespace loco {

namespace {

const char* WeaponName(WeaponKind k) { return k == WeaponKind::Pistol ? "Pistol" : k == WeaponKind::Rifle ? "Rifle" : "None"; }

void Bar(const char* label, float value, float maxValue, const ImVec4& color) {
    ImGui::PushStyleColor(ImGuiCol_PlotHistogram, color);
    char overlay[48];
    std::snprintf(overlay, sizeof(overlay), "%.2f", value);
    ImGui::ProgressBar(maxValue > 0.0f ? Saturate(value / maxValue) : 0.0f, ImVec2(160.0f, 0.0f), overlay);
    ImGui::PopStyleColor();
    ImGui::SameLine();
    ImGui::TextUnformatted(label);
}

std::string ShortPath(const std::string& p) {
    std::filesystem::path path(p);
    return path.filename().string();
}

}  // namespace

float DebugUI::Plot::Max() const {
    float m = 0.0f;
    for (float x : v) m = std::max(m, x);
    return m;
}

void DebugUI::PlotLine(const char* label, const Plot& plot, float scaleMax, const char* unit) {
    if (plot.v.empty()) return;
    char overlay[64];
    std::snprintf(overlay, sizeof(overlay), "max %.3f %s", plot.Max(), unit);
    ImGui::PlotLines(label, plot.v.data(), static_cast<int>(plot.v.size()), plot.head, overlay, 0.0f, scaleMax, ImVec2(230.0f, 44.0f));
}

void DebugUI::PushFrame(Simulation& sim, const GameState& state) {
    const auto& m = sim.Player().Metrics();
    slide_.Push(std::max(m.footSlide[0], m.footSlide[1]));
    accel_.Push(m.poseAccel);
    aimError_.Push(m.aimErrorDeg);
    stretch_.Push(std::max(m.legStretch[0], m.legStretch[1]));
    footError_.Push(std::max(std::abs(m.footError[0]), std::abs(m.footError[1])));
    pelvis_.Push(-m.pelvisOffset);
    energy_.Push(m.inertialEnergy);
    speed_.Push(glm::length(Flatten(sim.Player().Velocity())));
    frameMs_.Push(state.frameMs);
    simMs_.Push(state.simMs);
}

void DebugUI::Draw(Simulation& sim, RenderWorld& render, GameState& state) {
    ImGui::SetNextWindowPos(ImVec2(16.0f, 96.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(250.0f, 0.0f), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Locomotion Lab (F1)")) {
        ImGui::Text("%.0f FPS  (%.2f ms, sim %.2f ms)", ImGui::GetIO().Framerate, state.frameMs, state.simMs);
        ImGui::Checkbox("Character", &showCharacter_);
        ImGui::Checkbox("Animation", &showAnimation_);
        ImGui::Checkbox("Animation Set", &showAnimSet_);
        ImGui::Checkbox("Physics", &showPhysics_);
        ImGui::Checkbox("Camera / Render", &showCamera_);
        ImGui::Checkbox("Light bake", &showBake_);
        ImGui::Checkbox("Sound field", &showSound_);
        ImGui::Checkbox("Performance", &showPerf_);
        ImGui::Separator();
        ImGui::SliderFloat("Time scale", &state.timeScale, 0.05f, 2.0f, "%.2f");
        if (ImGui::Button(state.paused ? "Resume (P)" : "Pause (P)")) state.paused = !state.paused;
        ImGui::SameLine();
        if (ImGui::Button("Step")) {
            state.paused   = true;
            state.stepOnce = true;
        }
        ImGui::SameLine();
        if (ImGui::Button("Reset (F5)")) state.resetRequested = true;
        ImGui::TextDisabled("Tab frees the mouse for the panels");
    }
    ImGui::End();
    if (showCharacter_) Character(sim, state);
    if (showAnimation_) Animation(sim);
    if (showAnimSet_) AnimSetPanel(sim, state);
    if (showPhysics_) Physics(sim, state);
    if (showCamera_) CameraRender(sim, render, state);
    if (showBake_) LightBake(sim, render);
    if (showSound_) SoundFieldPanel(sim, state);
    if (showPerf_) Performance(sim, render, state);
}

// ------------------------------------------------------------------------------------------
void DebugUI::Character(Simulation& sim, GameState& state) {
    (void)state;
    loco::Character& p = sim.Player();
    ImGui::SetNextWindowPos(ImVec2(16.0f, 330.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(330.0f, 420.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Character", &showCharacter_)) {
        ImGui::End();
        return;
    }
    ImGui::Text("State: %s   action: %s", ToString(p.State()), ToString(p.Action()));
    ImGui::Text("Speed %.2f m/s   vertical %.2f   grounded %s", glm::length(Flatten(p.Velocity())), p.Mover().VerticalSpeed(), p.Mover().Grounded() ? "yes" : "no");
    ImGui::Text("Yaw %.0f deg   crouched %s   health %.0f", Degrees(p.Yaw()), p.Crouched() ? "yes" : "no", p.Health());
    ImGui::Text("Weapon %s (ammo %d)   L item %d   R item %d   carry %d", WeaponName(p.Equipped()), p.Ammo(), p.ItemInHand(kLeft), p.ItemInHand(kRight), p.TwoHandItem());
    CharacterTuning& t = p.tuning;
    if (ImGui::CollapsingHeader("Speeds", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::SliderFloat("Walk", &t.walkSpeed, 0.6f, 2.5f, "%.2f m/s");
        ImGui::SliderFloat("Jog", &t.jogSpeed, 1.5f, 4.5f, "%.2f m/s");
        ImGui::SliderFloat("Sprint", &t.sprintSpeed, 3.5f, 8.0f, "%.2f m/s");
        ImGui::SliderFloat("Crouch", &t.crouchSpeed, 0.5f, 2.0f, "%.2f m/s");
        ImGui::SliderFloat("Crouch run", &t.crouchRunSpeed, 1.5f, 3.2f, "%.2f m/s");
        ImGui::SliderFloat("Aim walk", &t.aimSpeed, 0.8f, 2.5f, "%.2f m/s");
        ImGui::SliderFloat("Aim jog", &t.aimJogSpeed, 1.5f, 4.0f, "%.2f m/s");
        ImGui::SliderFloat("Carry", &t.carrySpeed, 0.8f, 2.5f, "%.2f m/s");
    }
    if (ImGui::CollapsingHeader("Response")) {
        ImGui::SliderFloat("Accel halflife", &t.accelHalflife, 0.03f, 0.5f, "%.3f s");
        ImGui::SliderFloat("Decel halflife", &t.decelHalflife, 0.03f, 0.5f, "%.3f s");
        ImGui::SliderFloat("Turn halflife", &t.turnHalflife, 0.02f, 0.4f, "%.3f s");
        ImGui::SliderFloat("Aim turn halflife", &t.aimTurnHalflife, 0.02f, 0.3f, "%.3f s");
        ImGui::SliderFloat("Transition halflife", &t.transitionHalflife, 0.02f, 0.3f, "%.3f s");
        ImGui::SliderFloat("Jump height", &t.jumpHeight, 0.4f, 2.0f, "%.2f m");
        ImGui::SliderFloat("Jump delay", &t.jumpDelay, 0.0f, 0.3f, "%.2f s");
        ImGui::SliderFloat("Air control", &t.airControl, 0.0f, 1.0f);
    }
    if (ImGui::CollapsingHeader("Procedural layers", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::Checkbox("Foot IK", &t.footIK);
        ImGui::SameLine();
        ImGui::Checkbox("Foot lock", &t.footLock);
        ImGui::SameLine();
        ImGui::Checkbox("Lean", &t.lean);
        ImGui::Checkbox("Look-at", &t.lookAt);
        ImGui::SameLine();
        ImGui::Checkbox("Aim IK", &t.aimIK);
        ImGui::SameLine();
        ImGui::Checkbox("Hand IK", &t.handIK);
        ImGui::Checkbox("Orientation warp", &t.orientationWarp);
        ImGui::SameLine();
        ImGui::Checkbox("Hit springs", &t.hitSprings);
        ImGui::SliderFloat("Lean amount", &t.leanAmount, 0.0f, 2.5f);
        ImGui::SliderFloat("Pelvis halflife", &t.pelvisHalflife, 0.02f, 0.3f, "%.3f s");
        ImGui::SliderFloat("Foot lock max dist", &t.footLockMaxDist, 0.05f, 0.5f, "%.2f m");
    }
    ImGui::Checkbox("God mode (F3): nothing hurts the player", &t.god);
    ImGui::Checkbox("Endless rounds (F4): a shot takes none from the magazine", &t.endlessAmmo);
    ImGui::Checkbox("Launchers: arc worked out to land on the crosshair (off: straight along the aim)", &t.lobAssist);
    if (ImGui::Button("Copy tuning to NPCs")) {
        for (size_t i = 1; i < sim.Characters().size(); ++i) {
            const bool immortal               = sim.Characters()[i]->tuning.immortal;  // who they are, not a tuning
            sim.Characters()[i]->tuning          = t;
            sim.Characters()[i]->tuning.immortal = immortal;
            sim.Characters()[i]->tuning.god      = false;  // (the player's alone)
            sim.Characters()[i]->tuning.endlessAmmo = false;
            sim.Characters()[i]->tuning.lobAssist   = true;
        }
    }
    ImGui::End();
}

// ------------------------------------------------------------------------------------------
void DebugUI::Animation(Simulation& sim) {
    loco::Character& p = sim.Player();
    const auto&      d = p.Debug();
    const auto&      m = p.Metrics();
    ImGui::SetNextWindowPos(ImVec2(360.0f, 96.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(340.0f, 620.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Animation", &showAnimation_)) {
        ImGui::End();
        return;
    }
    if (!d.clipName.empty()) ImGui::Text("Clip: %s", d.clipName.c_str());
    if (!d.blend.empty()) {
        ImGui::TextDisabled("Locomotion blend");
        for (const auto& b : d.blend) Bar(b.first.c_str(), b.second, 1.0f, ImVec4(0.25f, 0.6f, 0.95f, 1.0f));
    }
    Bar("gait phase", d.phase, 1.0f, ImVec4(0.6f, 0.6f, 0.6f, 1.0f));
    ImGui::Text("Play rate %.2f   stride %.2f s   warp %.0f deg", d.playRate, d.strideTime, d.warpDeg);
    ImGui::Separator();
    // Motion matching: what plays, how near it is to what was asked, group by group, and the last
    // switches (newest first).
    ImGui::Checkbox("Motion matching (F7; F6 draws it)", &p.tuning.motionMatching);
    if (d.match.on) {
        const auto&   mm       = d.match;
        const ImVec4  cols[5]  = {ImVec4(0.2f, 0.8f, 1.0f, 1.0f), ImVec4(0.3f, 0.55f, 1.0f, 1.0f), ImVec4(0.3f, 0.9f, 0.4f, 1.0f), ImVec4(0.95f, 0.85f, 0.2f, 1.0f), ImVec4(0.9f, 0.45f, 0.8f, 1.0f)};
        ImGui::Text("%s", mm.clip.c_str());
        ImGui::Text("t %.2f s  x%.2f   cost %.2f (best %.2f)", mm.time, mm.rate, mm.cost, mm.best);
        ImGui::Text("curve %+.0f deg/s, the way asked turning %+.0f deg/s", Degrees(mm.bend), Degrees(mm.turnRate));
        for (int g = 0; g < MotionDatabase::kGroups; ++g) Bar(MotionDatabase::GroupName(g), mm.group[g], std::max(mm.cost, 0.5f), cols[g]);
        ImGui::TextDisabled("%d searches, %d frames; switched %.2f s ago", mm.searches, mm.frames, mm.sinceSwitch);
        for (auto it = mm.history.rbegin(); it != mm.history.rend(); ++it)
            ImGui::TextDisabled("%6.1f s  %.2f < %.2f%s  %s @%.2f", it->at, it->cost, it->was, it->forced ? " forced" : "", it->clip.c_str(), it->time);
    }
    if (ImGui::TreeNode("Matching weights")) {
        for (int g = 0; g < MotionDatabase::kGroups; ++g) ImGui::SliderFloat(MotionDatabase::GroupName(g), &p.tuning.mmWeights[g], 0.0f, 3.0f, "%.2f");
        ImGui::SliderFloat("Search every", &p.tuning.mmSearchEvery, 0.03f, 0.4f, "%.2f s");
        ImGui::SliderFloat("Switch blend", &p.tuning.mmBlend, 0.03f, 0.3f, "%.2f s");
        ImGui::SliderFloat("Keep margin", &p.tuning.mmKeep, 0.0f, 1.0f, "%.2f");
        ImGui::TreePop();
    }
    ImGui::Separator();
    ImGui::TextDisabled("Feet (green = planted and locked)");
    for (int s = 0; s < 2; ++s) {
        ImVec4 col = d.locked[s] ? ImVec4(0.2f, 0.9f, 0.3f, 1.0f) : d.contact[s] > 0.5f ? ImVec4(0.95f, 0.85f, 0.2f, 1.0f) : ImVec4(0.45f, 0.45f, 0.45f, 1.0f);
        Bar(s == kLeft ? "left contact" : "right contact", d.contact[s], 1.0f, col);
    }
    ImGui::Text("Slide L %.3f R %.3f m/s   stretch L %.2f R %.2f", m.footSlide[0], m.footSlide[1], m.legStretch[0], m.legStretch[1]);
    ImGui::Text("Ground gap L %+.3f R %+.3f m   pelvis %+.3f m", m.footError[0], m.footError[1], m.pelvisOffset);
    ImGui::Separator();
    ImGui::TextDisabled("Layers");
    Bar("weapon", d.weaponAlpha, 1.0f, ImVec4(0.9f, 0.5f, 0.2f, 1.0f));
    Bar("aim", d.aimAlpha, 1.0f, ImVec4(0.9f, 0.3f, 0.3f, 1.0f));
    Bar("carry", d.carryAlpha, 1.0f, ImVec4(0.6f, 0.45f, 0.25f, 1.0f));
    Bar("crouch", d.crouchAlpha, 1.0f, ImVec4(0.5f, 0.7f, 0.4f, 1.0f));
    if (p.State() == BodyState::Ragdoll || p.State() == BodyState::Dead) Bar("muscle", d.muscle, 1.0f, ImVec4(0.8f, 0.3f, 0.8f, 1.0f));
    ImGui::Text("Aim error %.2f deg   hand error L %.3f R %.3f m", m.aimErrorDeg, m.handError[0], m.handError[1]);
    ImGui::Separator();
    ImGui::TextDisabled("Quality metrics (last 4 s)");
    PlotLine("foot slide", slide_, 0.6f, "m/s");
    PlotLine("ground gap", footError_, 0.1f, "m");
    PlotLine("leg stretch", stretch_, 1.2f, "");
    PlotLine("pose accel", accel_, 1500.0f, "rad/s2");
    PlotLine("transition", energy_, 2.0f, "rad");
    PlotLine("pelvis drop", pelvis_, 0.4f, "m");
    PlotLine("aim error", aimError_, 5.0f, "deg");
    PlotLine("speed", speed_, 8.0f, "m/s");
    ImGui::End();
}

// ------------------------------------------------------------------------------------------
void DebugUI::AnimSetPanel(Simulation& sim, GameState& state) {
    AnimSet& set = sim.Anims();
    ImGui::SetNextWindowPos(ImVec2(710.0f, 96.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(640.0f, 560.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Animation Set", &showAnimSet_)) {
        ImGui::End();
        return;
    }
    ImGui::TextWrapped("%s", set.Path().c_str());
    if (ImGui::Button("Reload from disk")) {
        std::string err;
        status_ = set.Load(set.Path(), sim.Skel(), &err) ? "reloaded" : "reload failed: " + err;
        state.previewClip = nullptr;
    }
    ImGui::SameLine();
    if (ImGui::Button("Save")) status_ = set.Save() ? "saved" : "save failed";
    ImGui::SameLine();
    ImGui::TextDisabled("%d slots, %d failed  %s", static_cast<int>(set.Slots().size()), set.FailedCount(), status_.c_str());
    // The file is also watched: editing the JSON while the game runs swaps the clips live.
    reloadTimer_ += ImGui::GetIO().DeltaTime;
    if (reloadTimer_ > 1.0f) {
        reloadTimer_ = 0.0f;
        if (set.ReloadIfChanged(sim.Skel())) {
            status_           = "file changed: reloaded";
            state.previewClip = nullptr;
        }
    }

    if (ImGui::BeginTable("slots", 6, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Resizable, ImVec2(0.0f, 280.0f))) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("slot");
        ImGui::TableSetupColumn("file");
        ImGui::TableSetupColumn("take");
        ImGui::TableSetupColumn("dur");
        ImGui::TableSetupColumn("m/s");
        ImGui::TableSetupColumn("status");
        ImGui::TableHeadersRow();
        for (int i = 0; i < static_cast<int>(set.Slots().size()); ++i) {
            const AnimSlot& s = set.Slots()[i];
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            if (ImGui::Selectable(s.name.c_str(), selectedSlot_ == i, ImGuiSelectableFlags_SpanAllColumns)) {
                selectedSlot_ = i;
                std::snprintf(fileBuffer_, sizeof(fileBuffer_), "%s", s.file.c_str());
            }
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(ShortPath(s.file).c_str());
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(s.take.c_str());
            ImGui::TableNextColumn();
            if (s.clip) ImGui::Text("%.2f", s.clip->duration);
            ImGui::TableNextColumn();
            if (s.clip) ImGui::Text("%.2f", s.clip->speed);
            ImGui::TableNextColumn();
            if (s.clip) ImGui::TextColored(ImVec4(0.3f, 0.9f, 0.4f, 1.0f), s.clip->inPlace ? "ok (in place)" : "ok");
            else ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.3f, 1.0f), "%s", s.error.c_str());
        }
        ImGui::EndTable();
    }

    if (selectedSlot_ >= 0 && selectedSlot_ < static_cast<int>(set.Slots().size())) {
        AnimSlot slot = set.Slots()[selectedSlot_];  // copy: Assign() may reallocate
        ImGui::SeparatorText(slot.name.c_str());
        ImGui::InputText("File (relative to assets/)", fileBuffer_, sizeof(fileBuffer_));
        ClipImportSettings settings = slot.settings;
        std::string        take     = slot.take;
        bool               apply    = false;
        if (auto file = AnimFile::Open(AssetPath(fileBuffer_))) {
            if (file->Takes().size() > 1 && ImGui::BeginCombo("Take", take.c_str())) {
                for (const auto& t : file->Takes()) {
                    char label[160];
                    std::snprintf(label, sizeof(label), "%s  (%.2f s)", t.name.c_str(), t.duration);
                    if (ImGui::Selectable(label, t.name == take)) {
                        take  = t.name;
                        apply = true;
                    }
                }
                ImGui::EndCombo();
            }
        } else {
            ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.3f, 1.0f), "file not found or not readable");
        }
        if (ImGui::Checkbox("Loop", &settings.loop)) apply = true;
        ImGui::SameLine();
        int root = static_cast<int>(settings.rootMotion);
        ImGui::SetNextItemWidth(120.0f);
        if (ImGui::Combo("Root motion", &root, "auto\0linear\0smooth\0none\0")) {
            settings.rootMotion = static_cast<RootMotionMode>(root);
            apply               = true;
        }
        ImGui::SameLine();
        if (ImGui::Button("Apply file")) apply = true;
        if (apply) {
            bool ok = set.Assign(slot.name, fileBuffer_, take, settings, sim.Skel());
            status_ = ok ? "slot '" + slot.name + "' swapped" : "import failed: " + set.Slots()[selectedSlot_].error;
            if (state.previewSlot == slot.name) state.previewClip = set.Get(slot.name);
        }
        const Clip* clip = set.Get(slot.name);
        if (clip) {
            ImGui::Text("%.2f s, %d frames, speed %.2f m/s, stride %.2f s, turn %.0f deg/s, clip foot slide %.3f m/s", clip->duration, clip->frames, clip->speed,
                        clip->strideTime, Degrees(clip->turnRate), clip->maxFootSlide);
            bool previewing = state.previewClip == clip;
            if (ImGui::Button(previewing ? "Stop preview" : "Preview on player")) {
                state.previewClip = previewing ? nullptr : clip;
                state.previewSlot = slot.name;
                state.previewTime = 0.0f;
            }
            if (previewing) {
                ImGui::SameLine();
                ImGui::Checkbox("Playing", &state.previewPlaying);
                ImGui::SliderFloat("Time", &state.previewTime, 0.0f, clip->duration, "%.2f s");
            }
        }
    }
    ImGui::End();
}

// ------------------------------------------------------------------------------------------
// The light's bake, asked for by hand: how finely, a button, how it is going, what is kept.
void DebugUI::LightBake(Simulation& sim, RenderWorld& render) {
    ImGui::SetNextWindowPos(ImVec2(290.0f, 96.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(460.0f, 0.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Light bake", &showBake_)) {
        ImGui::End();
        return;
    }
    if (bakeQuality_ < 0) bakeQuality_ = render.settings.bakeQuality;
    const char* names[4] = {"Draft", "Normal", "High", "Ultra"};
    const char* what[4]  = {"half the probes' rays, 16 rays a texel, texels 1.5 times as wide: seconds, to see a change",
                            "128 rays a probe, 48 rays a texel: the everyday one",
                            "twice the probes' rays, 160 rays a texel: less grain",
                            "four times the probes' rays, 512 rays a texel, texels three quarters as wide: the finest, the slowest"};
    ImGui::Combo("Quality", &bakeQuality_, names, 4);
    ImGui::TextWrapped("%s", what[bakeQuality_]);
    ImGui::Separator();
    const bool busy = render.BakeBusy();
    ImGui::BeginDisabled(busy);
    if (ImGui::Button("Bake the light now", ImVec2(200.0f, 0.0f))) render.StartBake(sim, bakeQuality_);
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
        ImGui::SetTooltip("%s", "Works the light out again on another thread (the game goes on, slower), keeps it in its file\nand draws the level from it. The file is used again at every start, by every build, until the\nlevel or the sun changes.");
    }
    ImGui::SameLine();
    if (busy) ImGui::Text("baking... %.0f s", render.BakeElapsed());
    else if (render.BakeElapsed() > 0.0f) ImGui::Text("done in %.1f s", render.BakeElapsed());
    ImGui::Separator();
    const Lightmap& lm = render.BakedLightmap();
    ImGui::Text("In use: %s", names[std::clamp(render.settings.bakeQuality, 0, 3)]);
    ImGui::Text("File: %s", render.BakeFile().empty() ? "(none)" : render.BakeFile().c_str());
    ImGui::Text("Lightmap: %d x %d, %d texels (%d unseen)", lm.width, lm.height, lm.texels, lm.unseen);
    int probes = 0, open = 0;
    for (const ProbeVolume& v : render.BakedProbes()) probes += static_cast<int>(v.Count()), open += v.open;
    ImGui::Text("Probes: %d (%d in the open)", probes, open);
    ImGui::TextDisabled("%s", "LOCO_BAKE_QUALITY=draft|normal|high|ultra at the start, or scripts\\bake.ps1 -Quality ultra.");
    ImGui::End();
}

// ------------------------------------------------------------------------------------------
void DebugUI::SoundFieldPanel(Simulation& sim, GameState& state) {
    ImGui::SetNextWindowPos(ImVec2(290.0f, 380.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(440.0f, 0.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Sound field", &showSound_)) {
        ImGui::End();
        return;
    }
    SoundField* field = state.soundField;
    SoundCloud* cloud = state.soundCloud;
    if (!field || !cloud) {
        ImGui::TextDisabled("No sound field in this run.");
        ImGui::End();
        return;
    }
    namespace ac         = se::acoustics;
    const ac::Field& F   = field->Field();
    if (field->Ready()) {
        ImGui::Text("%zu probes, %zu links, %.1f m apart, %d rays a probe", F.Probes().size(), F.Links().size() / 2, F.Settings().spacing, F.Settings().rays);
        ImGui::Text("File: %s", SoundField::CachePath(field->Key()).c_str());
    } else {
        ImGui::TextDisabled("Not baked (LOCO_ACOUSTICS=0, or nothing to stand on).");
    }
    if (state.acousticsReport && !state.acousticsReport->empty()) ImGui::TextWrapped("%s", state.acousticsReport->c_str());
    if (ImGui::Button("Bake again now", ImVec2(160.0f, 0.0f))) {
        std::string report;
        field->Build(sim, SoundField::SettingsFor(sim), false, &report);
        if (state.acousticsReport) *state.acousticsReport = report;
    }
    if (ImGui::IsItemHovered()) {
        ImGui::SetTooltip("%s", "Works the acoustics out again from the level as it stands (the game waits meanwhile, a second or so)\nand keeps them in cache/ for the next start.");
    }

    ImGui::SeparatorText("Cloud");
    using Mode = SoundCloud::Mode;
    int mode   = static_cast<int>(cloud->settings.mode);
    if (ImGui::Combo(
            "Draw", &mode, [](void*, int i) { return SoundCloud::Name(static_cast<Mode>(i)); }, nullptr, static_cast<int>(Mode::Count)))
        cloud->SetMode(static_cast<Mode>(mode));
    const Mode m = cloud->settings.mode;
    if (m != Mode::Off) {
        const char* bands[3] = {"Low (250 Hz)", "Middle (1 kHz)", "High (5 kHz)"};
        if (m != Mode::Closed) ImGui::Combo("Band", &cloud->settings.band, bands, 3);
        const float step = m == Mode::Decay ? 0.02f : m == Mode::Closed ? 0.01f : 0.5f;
        ImGui::DragFloatRange2("Range", &cloud->settings.lo, &cloud->settings.hi, step, -120.0f, 20.0f, "%.2f", "%.2f");
        ImGui::SliderFloat("Thickness", &cloud->settings.density, 0.2f, 3.0f, "%.2f");
        ImGui::SliderFloat("Radius", &cloud->settings.radius, 10.0f, 150.0f, "%.0f m");
        if (m == Mode::Source) {
            bool pinned = cloud->settings.pinned;
            if (ImGui::Checkbox("Keep the sound where it is now", &pinned)) {
                cloud->settings.pinned = pinned;
                cloud->settings.pin    = cloud->GetStats().from;
            }
        }
        // The colours, from the thinnest to the thickest.
        for (int k = 0; k < 9; ++k) {
            const glm::vec3 c = SoundCloud::Heat(static_cast<float>(k) / 8.0f);
            ImGui::ColorButton(("##heat" + std::to_string(k)).c_str(), ImVec4(c.r, c.g, c.b, 1.0f), ImGuiColorEditFlags_NoTooltip, ImVec2(18.0f, 12.0f));
            ImGui::SameLine(0.0f, 2.0f);
        }
        ImGui::Text(" %.1f .. %.1f %s", cloud->settings.lo, cloud->settings.hi, SoundCloud::Unit(m));
        const SoundCloud::Stats& st = cloud->GetStats();
        ImGui::Text("Drawn: %d probes, %d puffs; here from %.1f to %.1f %s", st.probes, st.puffs, st.min, st.max, SoundCloud::Unit(m));
        if (m == Mode::Source) ImGui::Text("Spread: %.1f ms, %d probes reached round, from %.1f %.1f %.1f", st.spreadMs, st.reached, st.from.x, st.from.y, st.from.z);
    }

    // The probe nearest the player.
    if (field->Ready()) {
        ImGui::SeparatorText("Where the player is");
        const glm::vec3 at   = sim.Player().Position() + glm::vec3(0.0f, 1.6f, 0.0f);
        int             best = -1;
        float           d    = 1e9f;
        for (size_t i = 0; i < F.Probes().size(); ++i)
            if (glm::distance(F.Probes()[i].pos, at) < d) d = glm::distance(F.Probes()[i].pos, at), best = static_cast<int>(i);
        if (best >= 0) {
            const ac::Probe& p  = F.Probes()[static_cast<size_t>(best)];
            auto             db = [](float e) { return 10.0f * std::log10(std::max(e, 1e-12f)); };
            ImGui::Text("Probe %d, %.1f m off", best, d);
            ImGui::Text("T60       %.2f / %.2f / %.2f s", p.t60[0], p.t60[1], p.t60[2]);
            ImGui::Text("Early     %.1f / %.1f / %.1f dB", db(p.early[0]), db(p.early[1]), db(p.early[2]));
            ImGui::Text("Late      %.1f / %.1f / %.1f dB", db(p.late[0]), db(p.late[1]), db(p.late[2]));
            ImGui::Text("Open sky  %.2f   first reflection %.0f ms   mean free way %.1f m", p.open, p.firstDelay * 1000.0f, p.meanFree);
            if (p.echoDelay > 0.0f) ImGui::Text("Echo      %.0f ms, %.1f dB", p.echoDelay * 1000.0f, db(p.echoLevel));
            ImGui::Text("Links     %u", p.links);
        }
    }
    ImGui::TextDisabled("%s", "LOCO_SOUND_CLOUD=source|reverb|decay|closed at the start; LOCO_ACOUSTICS=0, no bake.");
    ImGui::End();
}

// ------------------------------------------------------------------------------------------
void DebugUI::Physics(Simulation& sim, GameState& state) {
    (void)state;
    loco::Character& p = sim.Player();
    ImGui::SetNextWindowPos(ImVec2(710.0f, 420.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(420.0f, 400.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Physics", &showPhysics_)) {
        ImGui::End();
        return;
    }
    if (ImGui::Button("Knock the player down (K)")) p.ForceRagdoll(-p.Forward() * 150.0f + kUp * 40.0f);
    ImGui::SameLine();
    if (ImGui::Button("Shove from the side")) p.ForceRagdoll(glm::cross(kUp, p.Forward()) * 140.0f);
    CharacterTuning& t = p.tuning;
    // What each does, under the mouse.
    const auto tip = [](const char* text) {
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", text);
    };
    ImGui::SliderFloat("Knock-down impulse", &t.ragdollImpulse, 10.0f, 200.0f, "%.0f N s");
    tip("How hard a hit must be to take the body off its animation.\nA bullet needs this much; a shove or a car, 42%% of it.\nLower: knocked over by less.");
    ImGui::SliderFloat("Flinch scale", &t.flinchScale, 0.0f, 3.0f);
    tip("How far a hit that does NOT knock the body over pushes it:\nthe jerk of the chest and the hips, the twist. 0: no flinch at all.");
    ImGui::SliderFloat("Muscle strength", &t.muscleStrength, 0.0f, 2.0f, "x %.2f");
    tip("Every muscle's strongest pull once the body is off its animation\n(keeping its feet after a shove, falling, getting up).\n1: as tuned. 0.3: gives way and goes down. 0: limp, a rag doll.\nNo effect while walking normally: only after a hit. Try it: set 0.2, press K.");
    ImGui::SliderFloat("Get-up delay", &t.getUpDelay, 0.2f, 4.0f, "%.1f s");
    tip("How long the body lies still on the ground before it starts to get up.");
    if (ImGui::Button("Apply to everyone")) {
        for (size_t i = 1; i < sim.Characters().size(); ++i) {
            auto& n          = sim.Characters()[i]->tuning;
            n.ragdollImpulse = t.ragdollImpulse;
            n.flinchScale    = t.flinchScale;
            n.muscleStrength = t.muscleStrength;
            n.getUpDelay     = t.getUpDelay;
        }
    }
    ImGui::SeparatorText("People");
    for (size_t i = 1; i < sim.Characters().size(); ++i) {
        loco::Character& c = *sim.Characters()[i];
        ImGui::PushID(static_cast<int>(i));
        ImGui::Text("#%zu  %-10s hp %3.0f%s", i, ToString(c.State()), c.Health(), c.tuning.immortal ? "  imortal" : "");
        ImGui::SameLine(210.0f);
        if (ImGui::SmallButton("push")) c.ForceRagdoll(SafeNormalize(c.Position() - p.Position(), p.Forward()) * 120.0f + kUp * 30.0f);
        ImGui::SameLine();
        if (ImGui::SmallButton("go to")) sim.TeleportPlayer(c.Position() - c.Forward() * 2.5f, c.Yaw());
        ImGui::PopID();
    }
    ImGui::SeparatorText("Spawn a prop in front of the player");
    // The things, then every weapon model.
    static const std::string kSpawnNames = [] {
        std::string s = std::string("ball\0can\0bottle\0brick\0small box\0crate\0big crate\0barrel\0", 55);
        for (WeaponModel m : Weapons::All()) s += std::string(Weapons::Name(m)) + '\0';
        return s + '\0';
    }();
    ImGui::Combo("Type", &spawnType_, kSpawnNames.c_str());
    if (ImGui::Button("Spawn")) {
        PropDef def;
        switch (spawnType_) {
            case 0: def = PropLibrary::Ball(); break;
            case 1: def = PropLibrary::Can(); break;
            case 2: def = PropLibrary::Bottle(); break;
            case 3: def = PropLibrary::Brick(); break;
            case 4: def = PropLibrary::SmallBox(); break;
            case 5: def = PropLibrary::Crate(); break;
            case 6: def = PropLibrary::BigCrate(); break;
            case 7: def = PropLibrary::Barrel(); break;
            default: {
                const auto&  all = Weapons::All();
                const size_t w   = static_cast<size_t>(spawnType_ - 8);
                def              = PropLibrary::Weapon(w < all.size() ? all[w] : all.front());
                break;
            }
        }
        sim.AddProp(def, {p.Position() + p.Forward() * 1.0f + kUp * 1.0f, kQuatIdentity});
    }
    ImGui::Text("Bodies %d   props %zu", sim.Physics().BodyCount(), sim.Props().size());
    ImGui::End();
}

// ------------------------------------------------------------------------------------------
void DebugUI::CameraRender(Simulation& sim, RenderWorld& render, GameState& state) {
    ImGui::SetNextWindowPos(ImVec2(1140.0f, 96.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(330.0f, 520.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Camera / Render", &showCamera_)) {
        ImGui::End();
        return;
    }
    CameraTuning& c = sim.Camera().tuning;
    if (ImGui::CollapsingHeader("Camera", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::SliderFloat("Distance", &c.distance, 1.5f, 7.0f);
        ImGui::SliderFloat("Aim distance", &c.aimDistance, 0.8f, 4.0f);
        ImGui::SliderFloat("Shoulder", &c.shoulder, 0.0f, 1.0f);
        ImGui::SliderFloat("Pivot height", &c.pivotHeight, 1.0f, 2.0f);
        ImGui::SliderFloat("FOV", &c.fov, 40.0f, 90.0f);
        ImGui::SliderFloat("Aim FOV", &c.aimFov, 25.0f, 70.0f);
        ImGui::SliderFloat("Follow halflife", &c.followHalflife, 0.0f, 0.3f, "%.3f s");
        ImGui::SliderFloat("Mouse sensitivity", &state.mouseSensitivity, 0.0005f, 0.006f, "%.4f");
    }
    if (ImGui::CollapsingHeader("Lighting", ImGuiTreeNodeFlags_DefaultOpen)) {
        RenderSettings& r       = render.settings;
        bool            changed = false;
        changed |= ImGui::SliderFloat("Exposure", &r.exposure, 0.2f, 2.5f);
        changed |= ImGui::SliderFloat("Sun intensity", &r.sunIntensity, 0.0f, 8.0f);
        changed |= ImGui::SliderFloat("Sun pitch", &r.sunAngles.x, 5.0f, 89.0f);
        changed |= ImGui::SliderFloat("Sun yaw", &r.sunAngles.y, -180.0f, 180.0f);
        changed |= ImGui::ColorEdit3("Sun colour", &r.sunColor.x);
        changed |= ImGui::Checkbox("Shadows", &r.shadows);
        ImGui::SameLine();
        changed |= ImGui::Checkbox("Post-process", &r.postProcess);
        ImGui::SameLine();
        changed |= ImGui::Checkbox("SSGI", &r.ssgi);
        changed |= ImGui::Checkbox("Show stair walkways", &r.showWalkways);
        if (changed) render.ApplySettings();
    }
    if (ImGui::CollapsingHeader("Debug drawing", ImGuiTreeNodeFlags_DefaultOpen)) {
        DebugDrawFlags& d = state.draw;
        ImGui::Checkbox("Skeleton (F2)", &d.skeleton);
        ImGui::SameLine();
        ImGui::Checkbox("Feet", &d.feet);
        ImGui::SameLine();
        ImGui::Checkbox("Foot plan", &d.footPlan);
        ImGui::SameLine();
        ImGui::Checkbox("Matching (F6)", &d.motionMatch);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Magenta: where each swinging foot will be put down (the clips' next plant) and in how long.\n"
                              "Green ring: how far the animated foot may get from a planted one before it steps again (Foot lock max dist).\n"
                              "Orange ring: how far from the hip a planted foot may stay while moving (80%% of the leg).");
        ImGui::SameLine();
        ImGui::Checkbox("Capsule", &d.capsule);
        ImGui::Checkbox("Velocity", &d.velocity);
        ImGui::SameLine();
        ImGui::Checkbox("Aim", &d.aim);
        ImGui::SameLine();
        ImGui::Checkbox("Ragdoll bodies", &d.ragdoll);
        ImGui::Checkbox("Labels", &d.labels);
        ImGui::SameLine();
        ImGui::Checkbox("Also for NPCs", &d.npcs);
        ImGui::SameLine();
        ImGui::Checkbox("Camera pivot", &d.camera);
    }
    if (ImGui::CollapsingHeader("Teleport")) {
        // A list that drops down, typed into to narrow it: the level has dozens of places.
        const auto& markers = sim.GetLevel().markers;
        const int   count   = static_cast<int>(markers.size());
        if (teleportPick_ >= count) teleportPick_ = -1;
        ImGui::SetNextItemWidth(-ImGui::CalcTextSize("Go").x - ImGui::GetStyle().FramePadding.x * 2.0f - ImGui::GetStyle().ItemSpacing.x);
        if (ImGui::BeginCombo("##place", teleportPick_ >= 0 ? markers[static_cast<size_t>(teleportPick_)].name.c_str() : "place", ImGuiComboFlags_HeightLarge)) {
            if (ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
            ImGui::SetNextItemWidth(-1.0f);
            ImGui::InputTextWithHint("##filter", "type to filter", teleportFilter_, sizeof(teleportFilter_));
            for (int i = 0; i < count; ++i) {
                const std::string& name = markers[static_cast<size_t>(i)].name;
                if (teleportFilter_[0] && name.find(teleportFilter_) == std::string::npos) continue;
                if (ImGui::Selectable(name.c_str(), i == teleportPick_)) {
                    teleportPick_ = i;
                    sim.TeleportPlayer(markers[static_cast<size_t>(i)].pos, markers[static_cast<size_t>(i)].yaw);
                }
            }
            ImGui::EndCombo();
        }
        ImGui::SameLine();
        if (ImGui::Button("Go") && teleportPick_ >= 0) sim.TeleportPlayer(markers[static_cast<size_t>(teleportPick_)].pos, markers[static_cast<size_t>(teleportPick_)].yaw);
    }
    ImGui::End();
}

// ------------------------------------------------------------------------------------------
void DebugUI::Performance(Simulation& sim, RenderWorld& render, const GameState& state) {
    (void)render;
    ImGui::SetNextWindowPos(ImVec2(16.0f, 770.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(330.0f, 0.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Performance", &showPerf_)) {
        ImGui::End();
        return;
    }
    PlotLine("frame", frameMs_, 20.0f, "ms");
    PlotLine("simulation", simMs_, 2.0f, "ms");
    auto stats = se::Application::Get().GetRenderer().GetSceneRenderer().GetStats();
    ImGui::Text("Draw calls %u   triangles %u   objects %u", stats.DrawCalls, stats.TriangleCount, stats.VisibleObjects);
    ImGui::Text("Characters %zu   bodies %d   sim %.2f ms", sim.Characters().size(), sim.Physics().BodyCount(), state.simMs);
    ImGui::End();
}

}  // namespace loco
