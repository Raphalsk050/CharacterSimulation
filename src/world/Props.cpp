#include "world/Props.h"

namespace loco::PropLibrary {

namespace {
ShapeDesc BoxShape(float x, float y, float z) {
    ShapeDesc s;
    s.type = ShapeDesc::Box;
    s.half = {x, y, z};
    return s;
}
ShapeDesc CylinderShape(float radius, float halfHeight) {
    ShapeDesc s;
    s.type = ShapeDesc::Cylinder;
    s.half = {radius, halfHeight, radius};
    return s;
}
}  // namespace

PropDef Ball() {
    PropDef d;
    d.name         = "ball";
    d.shape.type   = ShapeDesc::Sphere;
    d.shape.radius = 0.11f;
    d.mass         = 0.45f;
    d.carry        = CarryKind::OneHand;
    d.color        = {0.90f, 0.35f, 0.10f};
    d.roughness    = 0.55f;
    d.restitution  = 0.65f;
    return d;
}

PropDef Can() {
    PropDef d;
    d.name      = "can";
    d.shape     = CylinderShape(0.033f, 0.06f);
    d.mass      = 0.35f;
    d.carry     = CarryKind::OneHand;
    d.color     = {0.75f, 0.10f, 0.12f};
    d.metallic  = 0.9f;
    d.roughness = 0.3f;
    return d;
}

PropDef Mug() {
    PropDef d;
    d.name      = "mug";
    d.shape     = CylinderShape(0.040f, 0.048f);
    d.mass      = 0.30f;
    d.carry     = CarryKind::OneHand;
    d.color     = {0.86f, 0.85f, 0.82f};
    d.roughness = 0.25f;
    d.sips      = 3;
    return d;
}

namespace {
// The bag pack's models as baked (scriptsake-props.ps1): the box round the body of each (the
// sling of the back duffels reaches past it toward the wearer) and the colour drawn without it.
struct BagModel {
    const char* model;
    glm::vec3   half;
    glm::vec3   color;
};
const BagModel kBagModels[] = {
    {"duffel_heavy_black", {0.31f, 0.20f, 0.145f}, {0.10f, 0.13f, 0.10f}},
    {"duffel_closed_black", {0.31f, 0.19f, 0.15f}, {0.10f, 0.10f, 0.11f}},
    {"duffel_open_black", {0.31f, 0.18f, 0.15f}, {0.10f, 0.10f, 0.11f}},
    {"duffel_closed_olive", {0.30f, 0.22f, 0.15f}, {0.33f, 0.36f, 0.22f}},
    {"duffel_open_olive", {0.30f, 0.21f, 0.15f}, {0.33f, 0.36f, 0.22f}},
    {"duffel_tactical_black", {0.31f, 0.21f, 0.145f}, {0.10f, 0.10f, 0.11f}},
    {"duffel_tactical_camo", {0.31f, 0.21f, 0.145f}, {0.35f, 0.37f, 0.27f}},
    {"duffel_tactical_green", {0.31f, 0.20f, 0.145f}, {0.18f, 0.30f, 0.18f}},
    {"duffel_tactical_red", {0.31f, 0.21f, 0.145f}, {0.45f, 0.10f, 0.08f}},
    {"holdall_closed_olive", {0.30f, 0.20f, 0.18f}, {0.33f, 0.36f, 0.22f}},
    {"holdall_open_olive", {0.31f, 0.18f, 0.165f}, {0.33f, 0.36f, 0.22f}},
    {"backpack_navy", {0.17f, 0.24f, 0.21f}, {0.10f, 0.14f, 0.30f}},
};
}  // namespace

const std::vector<std::string>& BagModels() {
    static const std::vector<std::string> names = [] {
        std::vector<std::string> v;
        for (const BagModel& b : kBagModels) v.emplace_back(b.model);
        return v;
    }();
    return names;
}

PropDef LootBag() {
    return LootBag(kBagModels[0].model);
}

PropDef LootBag(const std::string& model) {
    const BagModel* m = &kBagModels[0];
    for (const BagModel& b : kBagModels) {
        if (model == b.model) m = &b;
    }
    PropDef d;
    d.name      = "loot_bag";
    d.model     = m->model;
    d.shape     = BoxShape(m->half.x, m->half.y, m->half.z);
    d.mass      = 2.0f;
    d.carry     = CarryKind::OneHand;
    d.color     = m->color;
    d.roughness = 0.9f;
    d.harm      = 0.0f;
    d.bag       = 8;
    d.soft      = true;
    return d;
}

PropDef GoldBar() {
    PropDef d;
    d.name      = "gold_bar";
    d.shape     = BoxShape(0.085f, 0.022f, 0.04f);
    d.mass      = 2.0f;
    d.carry     = CarryKind::OneHand;
    d.color     = {0.83f, 0.62f, 0.18f};
    d.metallic  = 0.95f;
    d.roughness = 0.28f;
    d.value     = 5000;
    return d;
}

PropDef CashStack() {
    PropDef d;
    d.name      = "cash";
    d.shape     = BoxShape(0.078f, 0.02f, 0.035f);
    d.mass      = 0.2f;
    d.carry     = CarryKind::OneHand;
    d.color     = {0.36f, 0.50f, 0.34f};
    d.roughness = 0.8f;
    d.harm      = 0.0f;
    d.value     = 1000;
    return d;
}

PropDef Watch() {
    PropDef d;
    d.name      = "watch";
    d.shape     = CylinderShape(0.026f, 0.008f);
    d.mass      = 0.15f;
    d.carry     = CarryKind::OneHand;
    d.color     = {0.78f, 0.78f, 0.80f};
    d.metallic  = 0.9f;
    d.roughness = 0.2f;
    d.value     = 2500;
    return d;
}

PropDef Bottle() {
    PropDef d;
    d.name      = "bottle";
    d.shape     = CylinderShape(0.038f, 0.13f);
    d.mass      = 0.6f;
    d.carry     = CarryKind::OneHand;
    d.color     = {0.12f, 0.45f, 0.22f};
    d.roughness = 0.15f;
    return d;
}

PropDef Brick() {
    PropDef d;
    d.name      = "brick";
    d.shape     = BoxShape(0.10f, 0.03f, 0.05f);
    d.mass      = 2.2f;
    d.carry     = CarryKind::OneHand;
    d.color     = {0.62f, 0.25f, 0.18f};
    d.roughness = 0.9f;
    return d;
}

PropDef SmallBox() {
    PropDef d;
    d.name  = "small_box";
    d.shape = BoxShape(0.09f, 0.09f, 0.09f);
    d.mass  = 1.2f;
    d.carry = CarryKind::OneHand;
    d.color = {0.72f, 0.58f, 0.38f};
    return d;
}

PropDef Crate() {
    PropDef d;
    d.name  = "crate";
    d.shape = BoxShape(0.22f, 0.18f, 0.18f);
    d.mass  = 9.0f;
    d.carry = CarryKind::TwoHand;
    d.color = {0.55f, 0.40f, 0.22f};
    return d;
}

PropDef BigCrate() {
    PropDef d;
    d.name  = "big_crate";
    d.shape = BoxShape(0.45f, 0.45f, 0.45f);
    d.mass  = 55.0f;
    d.carry = CarryKind::None;
    d.color = {0.42f, 0.33f, 0.20f};
    return d;
}

const std::vector<GunLoad>& GunLoads() {
    static const std::vector<GunLoad> all = {{"Bola", Ball()},     {"Tijolo", Brick()},        {"Caixa pequena", SmallBox()},
                                             {"Caixa", Crate()},   {"Caixa pesada", BigCrate()}, {"Barril", Barrel()}};
    return all;
}

PropDef Barrel() {
    PropDef d;
    d.name      = "barrel";
    d.shape     = CylinderShape(0.29f, 0.44f);
    d.mass      = 28.0f;
    d.carry     = CarryKind::None;
    d.color     = {0.15f, 0.30f, 0.55f};
    d.metallic  = 0.8f;
    d.roughness = 0.45f;
    return d;
}

PropDef Cone() {
    PropDef d;
    d.name        = "cone";
    d.shape.type  = ShapeDesc::Box;
    d.shape.half  = {0.16f, 0.25f, 0.16f};
    d.mass        = 1.6f;
    d.color       = {0.95f, 0.38f, 0.05f};
    d.roughness   = 0.7f;
    d.friction    = 0.7f;
    d.restitution = 0.2f;
    return d;
}

PropDef Pistol() { return Weapon(WeaponModel::Pistol); }
PropDef Rifle() { return Weapon(WeaponModel::Rifle); }

}  // namespace loco::PropLibrary
