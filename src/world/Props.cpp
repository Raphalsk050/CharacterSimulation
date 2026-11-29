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

PropDef Pistol() {
    PropDef d;
    d.name                = "pistol";
    d.shape               = BoxShape(0.016f, 0.07f, 0.095f);
    d.mass                = 0.9f;
    d.carry               = CarryKind::Weapon;
    d.color               = {0.08f, 0.08f, 0.09f};
    d.metallic            = 0.85f;
    d.roughness           = 0.35f;
    d.weapon.kind         = WeaponKind::Pistol;
    d.weapon.automatic    = false;
    d.weapon.fireInterval = 0.17f;
    d.weapon.damage       = 24.0f;
    d.weapon.impulse      = 16.0f;
    d.weapon.spreadDeg    = 0.5f;
    d.weapon.recoilKick   = 0.07f;
    d.weapon.recoilBack   = 0.025f;
    d.weapon.magazine     = 15;
    d.grip                = {0.0f, -0.030f, -0.045f};  // where the closed hand is
    d.weapon.trigger      = {0.0f, -0.004f, -0.0045f};
    d.weapon.muzzle       = {0.0f, 0.045f, 0.095f};
    return d;
}

PropDef Rifle() {
    PropDef d;
    d.name                = "rifle";
    d.shape               = BoxShape(0.022f, 0.075f, 0.42f);
    d.mass                = 3.4f;
    d.carry               = CarryKind::Weapon;
    d.color               = {0.10f, 0.10f, 0.11f};
    d.metallic            = 0.8f;
    d.roughness           = 0.4f;
    d.weapon.kind         = WeaponKind::Rifle;
    d.weapon.automatic    = true;
    d.weapon.fireInterval = 0.095f;
    d.weapon.damage       = 30.0f;
    d.weapon.impulse      = 26.0f;
    d.weapon.spreadDeg    = 0.8f;
    d.weapon.recoilKick   = 0.03f;
    d.weapon.recoilBack   = 0.018f;
    d.weapon.magazine     = 30;
    d.grip                = {0.0f, -0.068f, -0.14f};  // where the closed hand is
    d.weapon.muzzle       = {0.0f, 0.02f, 0.42f};
    d.weapon.foregrip     = {0.0f, -0.035f, 0.17f};
    d.weapon.trigger      = {0.0f, -0.027f, -0.0845f};
    d.weapon.sight        = 0.095f;
    d.weapon.butt         = {0.0f, 0.0f, -0.41f};
    return d;
}

const std::vector<WeaponPart>& Parts(WeaponKind kind) {
    static const std::vector<WeaponPart> pistol = {
        {{0.0f, -0.0427f, -0.0514f}, {0.015f, 0.0519f, 0.017f}, 15.0f},   // grip, its foot back (fitted to the hand)
        {{0.0f, 0.045f, 0.0f}, {0.013f, 0.019f, 0.095f}},               // slide
        {{0.0f, 0.015f, -0.01f}, {0.012f, 0.014f, 0.07f}},              // frame
    };
    static const std::vector<WeaponPart> rifle = {
        {{0.002f, -0.0651f, -0.1412f}, {0.015f, 0.0654f, 0.020f}, 22.0f},    // grip, its foot back (fitted to the hand)
        {{0.0f, 0.02f, -0.05f}, {0.020f, 0.034f, 0.16f}},               // receiver
        {{0.0f, 0.016f, 0.19f}, {0.021f, 0.027f, 0.10f}},               // handguard
        {{0.0f, -0.067f, -0.0205f}, {0.012f, 0.061f, 0.028f}, -10.0f},     // magazine, curving ahead
        {{0.0f, -0.005f, -0.31f}, {0.017f, 0.042f, 0.10f}, 5.0f},       // stock
    };
    static const std::vector<WeaponPart> none;
    return kind == WeaponKind::Rifle ? rifle : kind == WeaponKind::Pistol ? pistol : none;
}

}  // namespace loco::PropLibrary
