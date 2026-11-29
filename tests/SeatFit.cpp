//   loco_tests seat [model] [-seat N] [-t seconds]
//       seats a character in each car and prints two cuts through the car's own mesh with the
//       body drawn over it: from the side (the plane through the hips) and from the front.
//       '#' is the car, ':' glass, 'w' the steering wheel; letters are the body (O head, C chest,
//       B belly, a upper arm, f forearm, h hand, T thigh, s shin, F foot); '@' is the seat's hip
//       point.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "TestKit.h"
#include "anim/PoseAudit.h"

using namespace kit;

namespace {

struct Canvas {
    int               w, h;
    float             u0, v0, du, dv;  // origin (left, bottom) and cell size
    std::vector<char> c;
    Canvas(float u0_, float u1, float v0_, float v1, float du_, float dv_) : u0(u0_), v0(v0_), du(du_), dv(dv_) {
        w = static_cast<int>((u1 - u0) / du) + 1;
        h = static_cast<int>((v1 - v0) / dv) + 1;
        c.assign(static_cast<size_t>(w * h), ' ');
    }
    void Dot(float u, float v, char ch, bool over) {
        int x = static_cast<int>(std::floor((u - u0) / du)), y = static_cast<int>(std::floor((v - v0) / dv));
        if (x < 0 || y < 0 || x >= w || y >= h) return;
        char& at = c[static_cast<size_t>(y * w + x)];
        if (over || at == ' ') at = ch;
    }
    void Line(float ua, float va, float ub, float vb, char ch, bool over) {
        int n = static_cast<int>(std::max(std::abs(ub - ua) / du, std::abs(vb - va) / dv) * 2.0f) + 1;
        for (int i = 0; i <= n; ++i) {
            float f = static_cast<float>(i) / static_cast<float>(n);
            Dot(ua + (ub - ua) * f, va + (vb - va) * f, ch, over);
        }
    }
    char At(float u, float v) const {
        int x = static_cast<int>(std::floor((u - u0) / du)), y = static_cast<int>(std::floor((v - v0) / dv));
        return x < 0 || y < 0 || x >= w || y >= h ? ' ' : c[static_cast<size_t>(y * w + x)];
    }
    // Walks from (u, v) in steps of (su, sv) until it meets the car; returns the distance, -1 if none within `limit`.
    float Probe(float u, float v, float su, float sv, float limit) const {
        float step = std::sqrt(su * su + sv * sv);
        for (float d = 0.0f; d <= limit; d += step, u += su, v += sv) {
            if (At(u, v) != ' ') return d;
        }
        return -1.0f;
    }
    void Print(const char* uName, bool flipU) const {
        for (int y = h - 1; y >= 0; --y) {
            std::printf("#S %5.2f |", v0 + (static_cast<float>(y) + 0.5f) * dv);
            int last = -1;
            for (int x = 0; x < w; ++x) {
                if (c[static_cast<size_t>(y * w + (flipU ? w - 1 - x : x))] != ' ') last = x;
            }
            for (int x = 0; x <= last; ++x) std::putchar(c[static_cast<size_t>(y * w + (flipU ? w - 1 - x : x))]);
            std::putchar('\n');
        }
        std::printf("#S        ");
        for (int x = 0; x < w; ++x) std::putchar(x % 10 == 0 ? static_cast<char>('0' + (x / 10) % 10) : (x % 5 == 0 ? '+' : '.'));
        std::putchar('\n');
        float a = u0, b = u0 + static_cast<float>(w) * du;
        std::printf("#S        %s from %.2f (left edge) to %.2f, %.3f m per column\n", uName, flipU ? b : a, flipU ? a : b, du);
    }
};

}  // namespace

int RunSeatFit(int argc, char** argv) {
    std::string filter;
    int         seatArg = -1;
    float       settle  = 1.0f;
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "-seat" && i + 1 < argc) seatArg = std::atoi(argv[++i]);
        else if (a == "-t" && i + 1 < argc) settle = static_cast<float>(std::atof(argv[++i]));
        else filter = a;
    }
    Simulation  sim;
    SimOptions  opt;
    std::string err;
    if (!sim.Init(opt, &err)) {
        std::fprintf(stderr, "## FAIL simulation init: %s\n", err.c_str());
        return 1;
    }
    BodyModel body;
    body.Build(sim.Skel());
    std::vector<std::string> done;
    for (size_t ci = 0; ci < sim.Cars().size(); ++ci) {
        sim.Reset();
        Car& car = *sim.Cars()[ci];
        if (!filter.empty() && car.def.model.find(filter) == std::string::npos) continue;
        bool seen = false;
        for (const auto& d : done) seen = seen || d == car.def.model;
        if (seen) continue;
        done.push_back(car.def.model);
        int seat = 0;
        for (int s = 0; s < car.SeatCount(); ++s) {
            if (car.model->seats[static_cast<size_t>(s)].driver) seat = s;
        }
        if (seatArg >= 0 && seatArg < car.SeatCount()) seat = seatArg;
        Character& p = sim.Player();
        p.EnterCarNow(car.index, seat);
        Run(sim, settle, nullptr);
        const glm::vec3 hip   = car.model->seats[static_cast<size_t>(seat)].hip;
        const Xform     toCar = car.vehicle.Origin().Inverse() * p.World();
        Canvas          side(hip.z - 0.9f, hip.z + 1.2f, 0.05f, 1.6f, 0.03f, 0.06f);     // u = z, v = y
        Canvas          fine(hip.z - 0.9f, hip.z + 1.2f, 0.05f, 1.6f, 0.01f, 0.01f);      // the side cut again, to measure on
        Canvas          front(hip.x - 0.75f, hip.x + 0.75f, 0.05f, 1.6f, 0.025f, 0.06f);  // u = x, v = y
        const glm::mat4 worldToCar = glm::inverse(car.vehicle.Origin().ToMat4());
        // Front cut a hand ahead of the hips: through the thighs' roots and the belly.
        const float cutZ = hip.z + 0.12f;
        for (size_t pi = 0; pi < car.model->parts.size(); ++pi) {
            PartKind k = car.model->parts[pi].kind;
            if (k == PartKind::Wheel) continue;
            glm::mat4 m = worldToCar * car.PartMatrix(static_cast<int>(pi));
            for (const LiveMesh& mesh : car.body.Parts()[pi].meshes) {
                for (size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
                    glm::vec3 v[3];
                    for (int j = 0; j < 3; ++j) v[j] = glm::vec3(m * glm::vec4(mesh.positions[mesh.indices[t + static_cast<size_t>(j)]], 1.0f));
                    for (int view = 0; view < 2; ++view) {
                        int       ax = view == 0 ? 0 : 2;
                        float     at = view == 0 ? hip.x : cutZ;
                        glm::vec3 hit[3];
                        int       n = 0;
                        for (int j = 0; j < 3; ++j) {
                            const glm::vec3 &a = v[j], &b = v[(j + 1) % 3];
                            float           da = a[ax] - at, db = b[ax] - at;
                            if ((da < 0.0f) == (db < 0.0f)) continue;
                            hit[n++] = glm::mix(a, b, da / (da - db));
                        }
                        if (n < 2) continue;
                        char ch = mesh.glass ? ':' : (k == PartKind::SteeringWheel ? 'w' : '#');
                        if (view == 0 && k != PartKind::SteeringWheel) fine.Line(hit[0].z, hit[0].y, hit[1].z, hit[1].y, ch, false);
                        if (view == 0) side.Line(hit[0].z, hit[0].y, hit[1].z, hit[1].y, ch, false);
                        else front.Line(hit[0].x, hit[0].y, hit[1].x, hit[1].y, ch, false);
                    }
                }
            }
        }
        struct Named {
            int  cap;
            char ch;
        };
        const Named caps[] = {{body.thigh[0], 'T'},   {body.thigh[1], 'T'},   {body.shin[0], 's'}, {body.shin[1], 's'},     {body.foot[0], 'F'},
                              {body.foot[1], 'F'},    {body.trunk[0], 'B'},   {body.trunk[1], 'C'}, {body.upperArm[0], 'a'}, {body.upperArm[1], 'a'},
                              {body.foreArm[0], 'f'}, {body.foreArm[1], 'f'}, {body.hand[0], 'h'}, {body.hand[1], 'h'},     {body.head, 'O'}};
        for (const Named& nc : caps) {
            if (nc.cap < 0) continue;
            glm::vec3 a, b;
            body.Ends(nc.cap, p.Globals(), a, b);
            a = toCar.Apply(a);
            b = toCar.Apply(b);
            side.Line(a.z, a.y, b.z, b.y, nc.ch, true);
            front.Line(a.x, a.y, b.x, b.y, nc.ch, true);
        }
        side.Dot(hip.z, hip.y, '@', true);
        front.Dot(hip.x, hip.y, '@', true);
        std::printf("#S ==== %s seat %d: hip %.2f %.2f %.2f; side cut at x=%.2f, front of the car to the right\n", car.def.model.c_str(), seat, hip.x,
                    hip.y, hip.z, hip.x);
        {
            const HumanoidMap& hm = sim.Skel().Map();
            auto               at = [&](int bone) { return toCar.Apply(p.Globals()[static_cast<size_t>(bone)].pos); };
            glm::vec3          kn = at(hm.calf[0]), an = at(hm.foot[0]), sh = at(hm.upperArm[0]), hl = at(hm.hand[0]), hr = at(hm.hand[1]), hd = at(hm.head);
            std::printf("#S car xyz: knee_l %.2f %.2f %.2f | ankle_l %.2f %.2f %.2f | shoulder_l %.2f %.2f %.2f | head %.2f %.2f %.2f\n", kn.x, kn.y, kn.z,
                        an.x, an.y, an.z, sh.x, sh.y, sh.z, hd.x, hd.y, hd.z);
            std::printf("#S          hand_l %.2f %.2f %.2f | hand_r %.2f %.2f %.2f | errors: seat %.3f wheel %.3f m\n", hl.x, hl.y, hl.z, hr.x, hr.y, hr.z,
                        p.Metrics().carSeatError, p.Metrics().carWheelError);
        }
        {
            // The seat as the mesh has it, measured on the side cut (1 cm cells).
            std::printf("#S seat mesh: cushion top y");
            for (float dz : {0.0f, 0.15f, 0.3f}) {
                float d = fine.Probe(hip.z + dz, hip.y + 0.1f, 0.0f, -0.01f, 0.8f);
                std::printf("  %.2f@z%+.2f", d < 0.0f ? -1.0f : hip.y + 0.1f - d, dz);
            }
            std::printf(" | backrest front z");
            for (float dy : {0.1f, 0.3f, 0.5f}) {
                float d = fine.Probe(hip.z + 0.1f, hip.y + dy, -0.01f, 0.0f, 0.9f);
                std::printf("  %.2f@y%+.2f", d < 0.0f ? -9.0f : hip.z + 0.1f - d, dy);
            }
            std::printf("\n#S floor top y / first thing ahead z (0.12 above it), by z:");
            for (float dz = 0.3f; dz <= 1.01f; dz += 0.1f) {
                float d  = fine.Probe(hip.z + dz, hip.y, 0.0f, -0.01f, 0.9f);
                float fy = d < 0.0f ? -1.0f : hip.y - d;
                float a  = d < 0.0f ? -1.0f : fine.Probe(hip.z + dz, fy + 0.12f, 0.01f, 0.0f, 0.9f);
                std::printf("  z%.2f: %.2f/%.2f", hip.z + dz, fy, a < 0.0f ? 9.0f : hip.z + dz + a);
            }
            std::printf("\n");
        }
        side.Print("z", false);
        std::printf("#S ---- front cut at z=%.2f, seen from the front bumper (the car's left side, +x, is on the left)\n", cutZ);
        front.Print("x", true);
    }
    return 0;
}
