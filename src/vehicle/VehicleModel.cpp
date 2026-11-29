#include "vehicle/VehicleModel.h"

#include <cstdio>
#include <fstream>

#include "core/Json.h"

namespace loco {

namespace {

const char* kKindNames[] = {"body", "door", "hood", "trunk", "wheel", "steering"};

Json V3(const glm::vec3& v) {
    Json a = Json::Array();
    a.Push(Json(static_cast<double>(v.x)));
    a.Push(Json(static_cast<double>(v.y)));
    a.Push(Json(static_cast<double>(v.z)));
    return a;
}
glm::vec3 V3(const Json& j, const glm::vec3& fallback = glm::vec3(0.0f)) {
    if (!j.IsArray() || j.Items().size() < 3) return fallback;
    return {j.Items()[0].Float(), j.Items()[1].Float(), j.Items()[2].Float()};
}
Json Num(float v) { return Json(static_cast<double>(v)); }

}  // namespace

int VehicleModel::FindPart(PartKind kind, int index) const {
    for (size_t i = 0; i < parts.size(); ++i) {
        if (parts[i].kind == kind && parts[i].index == index) return static_cast<int>(i);
    }
    return -1;
}

int VehicleModel::TriangleCount() const {
    size_t n = 0;
    for (const auto& p : parts) {
        for (const auto& m : p.meshes) n += m.indices.size() / 3;
    }
    return static_cast<int>(n);
}

bool VehicleModel::Save(const std::string& folder, std::string* error) const {
    Json root = Json::Object();
    root.Set("name", Json(name));
    root.Set("credit", Json(credit));
    root.Set("triangles", Json(static_cast<double>(TriangleCount())));
    root.Set("sourceTriangles", Json(static_cast<double>(sourceTriangles)));
    root.Set("boundsMin", V3(boundsMin));
    root.Set("boundsMax", V3(boundsMax));
    Json wheels = Json::Array();
    for (int i = 0; i < 4; ++i) wheels.Push(V3(wheelCentre[i]));
    root.Set("wheels", wheels);
    root.Set("wheelRadiusFront", Num(wheelRadius[0]));
    root.Set("wheelRadiusRear", Num(wheelRadius[1]));
    root.Set("wheelWidthFront", Num(wheelWidth[0]));
    root.Set("wheelWidthRear", Num(wheelWidth[1]));
    root.Set("steeringCentre", V3(steeringCentre));
    root.Set("steeringRadius", Num(steeringRadius));
    Json mats = Json::Array();
    for (const auto& m : materials) {
        Json j = Json::Object();
        j.Set("name", Json(m.name));
        j.Set("color", V3(m.color));
        j.Set("metallic", Num(m.metallic));
        j.Set("roughness", Num(m.roughness));
        j.Set("emissive", V3(m.emissive));
        j.Set("albedo", Json(m.albedo));
        j.Set("glass", Json(m.glass));
        j.Set("paint", Json(m.paint));
        j.Set("paint2", Json(m.paint2));
        mats.Push(j);
    }
    root.Set("materials", mats);
    Json seatsJ = Json::Array();
    for (const auto& s : seats) {
        Json j = Json::Object();
        j.Set("hip", V3(s.hip));
        j.Set("door", Json(static_cast<double>(s.door)));
        j.Set("driver", Json(s.driver));
        j.Set("recline", Num(s.recline));
        j.Set("feet", V3(s.feet));
        seatsJ.Push(j);
    }
    root.Set("seats", seatsJ);
    Json doorsJ = Json::Array();
    for (int i = 0; i < doorCount; ++i) {
        Json j = Json::Object();
        j.Set("part", Json(static_cast<double>(doors[i].part)));
        j.Set("handleOut", V3(doors[i].handleOut));
        j.Set("handleIn", V3(doors[i].handleIn));
        j.Set("stand", V3(doors[i].stand));
        doorsJ.Push(j);
    }
    root.Set("doors", doorsJ);
    Json hullJ = Json::Array();
    for (const auto& p : hull) hullJ.Push(V3(p));
    root.Set("hull", hullJ);

    std::ofstream bin(folder + "/car.bin", std::ios::binary);
    if (!bin) {
        if (error) *error = "cannot write " + folder + "/car.bin";
        return false;
    }
    Json partsJ = Json::Array();
    for (const auto& p : parts) {
        Json j = Json::Object();
        j.Set("name", Json(p.name));
        j.Set("kind", Json(std::string(kKindNames[static_cast<int>(p.kind)])));
        j.Set("index", Json(static_cast<double>(p.index)));
        j.Set("pivot", V3(p.pivot));
        j.Set("axis", V3(p.axis));
        j.Set("openAngle", Num(p.openAngle));
        j.Set("deformable", Json(p.deformable));
        j.Set("centre", V3(p.centre));
        j.Set("half", V3(p.half));
        j.Set("mass", Num(p.mass));
        j.Set("spins", Json(p.spins));
        Json meshesJ = Json::Array();
        for (const auto& m : p.meshes) {
            Json mj = Json::Object();
            mj.Set("material", Json(static_cast<double>(m.material)));
            mj.Set("vertices", Json(static_cast<double>(m.vertices.size())));
            mj.Set("indices", Json(static_cast<double>(m.indices.size())));
            meshesJ.Push(mj);
            bin.write(reinterpret_cast<const char*>(m.vertices.data()), static_cast<std::streamsize>(m.vertices.size() * sizeof(CarVertex)));
            bin.write(reinterpret_cast<const char*>(m.indices.data()), static_cast<std::streamsize>(m.indices.size() * sizeof(uint32_t)));
        }
        j.Set("meshes", meshesJ);
        partsJ.Push(j);
    }
    root.Set("parts", partsJ);
    std::ofstream out(folder + "/car.json", std::ios::binary);
    if (!out) {
        if (error) *error = "cannot write " + folder + "/car.json";
        return false;
    }
    out << root.Dump(1);
    return true;
}

bool VehicleModel::Load(const std::string& folder, std::string* error) {
    *this = VehicleModel{};
    Json root;
    if (!Json::ParseFile(folder + "/car.json", root, error)) return false;
    std::ifstream bin(folder + "/car.bin", std::ios::binary);
    if (!bin) {
        if (error) *error = "missing " + folder + "/car.bin";
        return false;
    }
    name            = root["name"].Str();
    credit          = root["credit"].Str();
    sourceTriangles = root["sourceTriangles"].Int();
    boundsMin       = V3(root["boundsMin"]);
    boundsMax       = V3(root["boundsMax"]);
    for (int i = 0; i < 4 && i < static_cast<int>(root["wheels"].Items().size()); ++i) wheelCentre[i] = V3(root["wheels"].Items()[static_cast<size_t>(i)]);
    wheelRadius[0] = root["wheelRadiusFront"].Float(0.3f);
    wheelRadius[1] = root["wheelRadiusRear"].Float(0.3f);
    wheelWidth[0]  = root["wheelWidthFront"].Float(0.2f);
    wheelWidth[1]  = root["wheelWidthRear"].Float(0.2f);
    steeringCentre = V3(root["steeringCentre"]);
    steeringRadius = root["steeringRadius"].Float(0.18f);
    for (const auto& j : root["materials"].Items()) {
        CarMaterial m;
        m.name      = j["name"].Str();
        m.color     = V3(j["color"], glm::vec3(0.8f));
        m.metallic  = j["metallic"].Float();
        m.roughness = j["roughness"].Float(0.5f);
        m.emissive  = V3(j["emissive"]);
        m.albedo    = j["albedo"].Str();
        m.glass     = j["glass"].Bool();
        m.paint     = j["paint"].Bool();
        m.paint2    = j["paint2"].Bool();
        materials.push_back(m);
    }
    for (const auto& j : root["seats"].Items()) {
        CarSeat s;
        s.hip    = V3(j["hip"]);
        s.door   = j["door"].Int(-1);
        s.driver = j["driver"].Bool();
        s.recline = j["recline"].Float(0.0f);
        if (j.Has("feet")) s.feet = V3(j["feet"]);
        seats.push_back(s);
    }
    for (const auto& j : root["doors"].Items()) {
        if (doorCount >= 4) break;
        CarDoorInfo& d = doors[doorCount++];
        d.part         = j["part"].Int(-1);
        d.handleOut    = V3(j["handleOut"]);
        d.handleIn     = V3(j["handleIn"]);
        d.stand        = V3(j["stand"]);
    }
    for (const auto& j : root["hull"].Items()) hull.push_back(V3(j));
    for (const auto& j : root["parts"].Items()) {
        CarPart p;
        p.name = j["name"].Str();
        std::string kind = j["kind"].Str("body");
        for (int k = 0; k < 6; ++k) {
            if (kind == kKindNames[k]) p.kind = static_cast<PartKind>(k);
        }
        p.index      = j["index"].Int();
        p.pivot      = V3(j["pivot"]);
        p.axis       = V3(j["axis"], kUp);
        p.openAngle  = j["openAngle"].Float();
        p.deformable = j["deformable"].Bool(true);
        p.centre     = V3(j["centre"]);
        p.half       = V3(j["half"]);
        p.mass       = j["mass"].Float(15.0f);
        p.spins      = j["spins"].Bool(true);
        for (const auto& mj : j["meshes"].Items()) {
            CarMesh m;
            m.material = mj["material"].Int();
            m.vertices.resize(static_cast<size_t>(mj["vertices"].Int()));
            m.indices.resize(static_cast<size_t>(mj["indices"].Int()));
            bin.read(reinterpret_cast<char*>(m.vertices.data()), static_cast<std::streamsize>(m.vertices.size() * sizeof(CarVertex)));
            bin.read(reinterpret_cast<char*>(m.indices.data()), static_cast<std::streamsize>(m.indices.size() * sizeof(uint32_t)));
            if (!bin) {
                if (error) *error = "car.bin is shorter than car.json says: " + folder;
                return false;
            }
            p.meshes.push_back(std::move(m));
        }
        parts.push_back(std::move(p));
    }
    triangles = TriangleCount();
    return true;
}

}  // namespace loco
