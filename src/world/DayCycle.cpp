#include "world/DayCycle.h"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "world/LightBake.h"

namespace loco {

namespace {


float Rad(float deg) { return deg * (kPi / 180.0f); }
float Deg(float rad) { return rad * (180.0f / kPi); }
float Luma(const glm::vec3& c) { return 0.2126f * c.r + 0.7152f * c.g + 0.0722f * c.b; }

// Light on level ground from the sky, against noon's, by how high the sun is (both in degrees):
// most of it while the sun is a few degrees up, then a fast fall through the twilight (at 6
// degrees down a few lux are left of the ten thousand and more of a clear noon's sky).
float SkyShare(float elevation, float noonElevation) {
    const float noon = std::max(std::sin(Rad(std::max(noonElevation, 1.0f))), 0.02f);
    if (elevation >= 0.0f) return 0.035f + 0.965f * std::pow(std::clamp(std::sin(Rad(elevation)) / noon, 0.0f, 1.0f), 0.7f);
    return 0.035f * std::exp(elevation / 1.6f);
}

}  // namespace

glm::vec3 ToSunFromAngles(const glm::vec2& angles) {
    const float h = Rad(angles.x), b = Rad(angles.y);
    return {-std::cos(h) * std::sin(b), std::sin(h), -std::cos(h) * std::cos(b)};
}

glm::vec2 AnglesFromToSun(const glm::vec3& toSun) {
    const glm::vec3 d = glm::normalize(toSun);
    return {Deg(std::asin(std::clamp(d.y, -1.0f, 1.0f))), Deg(std::atan2(-d.x, -d.z))};
}

glm::vec3 AirTransmittance(float elevation) {
    // Air mass: 1 straight up, about 38 along the horizon (Kasten and Young, 1989). Under the
    // horizon the light comes through no less air than along it.
    const float h    = std::max(elevation, -0.5f);
    const float mass = 1.0f / (std::sin(Rad(std::max(h, 0.0f))) + 0.50572f * std::pow(h + 6.07995f, -1.6364f));
    // Optical depths straight up at 680, 550 and 440 nm: molecules (Rayleigh), a clear day's haze
    // (Angstrom 0.05, exponent 1.3) and ozone's Chappuis band.
    const glm::vec3 depth(0.041f + 0.083f + 0.020f, 0.097f + 0.109f + 0.030f, 0.243f + 0.146f + 0.001f);
    return glm::exp(-depth * mass);
}

DayLight DayAt(float hour, const glm::vec2& noon) {
    DayLight d;
    // The sun's way: a circle through the horizon a quarter turn either side of noon's bearing,
    // highest at noon's height. angle 0 at 6:00 (rising), pi at 18:00 (setting).
    const float     angle   = (hour - 6.0f) / 12.0f * kPi;
    const glm::vec3 noonDir = ToSunFromAngles(noon);
    const glm::vec3 level   = glm::normalize(glm::vec3(noonDir.x, 0.0f, noonDir.z) + glm::vec3(1e-6f, 0.0f, 0.0f));
    // (Rising on the left of one facing noon's bearing, as the sun does north of the tropics.)
    const glm::vec3 east = glm::normalize(glm::cross(glm::vec3(0.0f, 1.0f, 0.0f), level));
    d.toSun              = glm::normalize(std::cos(angle) * east + std::sin(angle) * noonDir);
    d.toMoon             = -d.toSun;
    d.sunElevation       = Deg(std::asin(std::clamp(d.toSun.y, -1.0f, 1.0f)));
    d.moonElevation      = -d.sunElevation;
    const float noonUp   = std::max(noon.x, 1.0f);
    // The sun's disc goes under in about two degrees (half a degree wide, lifted by the air).
    d.sunUp   = glm::smoothstep(-1.0f, 1.0f, d.sunElevation);
    d.sunTint = AirTransmittance(d.sunElevation) / AirTransmittance(noonUp);
    // Night falls as the sun goes from 2 degrees up to 12 down (nautical twilight's end).
    d.night    = glm::smoothstep(2.0f, -12.0f, d.sunElevation);
    d.skyLight = std::max(SkyShare(d.sunElevation, noonUp), 0.0f);
    // The moon takes the light over once the sun is down, from nothing (no step where they swap).
    d.moonUp   = glm::smoothstep(-1.5f, -8.0f, d.sunElevation) * glm::smoothstep(-1.0f, 1.0f, d.moonElevation);
    d.moonTint = AirTransmittance(d.moonElevation) / AirTransmittance(noonUp);
    d.moon     = d.sunElevation < -1.5f;
    if (d.moon) {
        d.toLight = d.toMoon;
        d.light   = d.moonTint * d.moonUp;
    } else {
        d.toLight = d.toSun;
        d.light   = d.sunTint * d.sunUp;
    }
    // (The light's way kept a little over the horizon: a shadow cast from under the ground would
    // be drawn upwards. It is all but out by then.)
    if (d.toLight.y < 0.01f) {
        glm::vec3 flat = glm::vec3(d.toLight.x, 0.0f, d.toLight.z);
        flat           = glm::length(flat) > 1e-5f ? glm::normalize(flat) : glm::vec3(1.0f, 0.0f, 0.0f);
        d.toLight      = glm::normalize(flat + glm::vec3(0.0f, 0.01f, 0.0f));
    }
    return d;
}

DayLight StillDay(const glm::vec2& angles) {
    DayLight d;
    d.toSun        = ToSunFromAngles(angles);
    d.toMoon       = -d.toSun;
    d.sunElevation = angles.x, d.moonElevation = -angles.x;
    d.toLight      = d.toSun;
    return d;
}

float AdvanceHour(float hour, float seconds, float dayMinutes) {
    const float h = hour + seconds * 24.0f / (std::max(dayMinutes, 0.01f) * 60.0f);
    return h - 24.0f * std::floor(h / 24.0f);
}

DaySkyPicture MakeDaySky(const DayLight& day, float gain, float moonShare, const glm::vec3& below, int width, int height, int threads) {
    const auto    started = std::chrono::steady_clock::now();
    DaySkyPicture out;
    out.width = std::max(width, 8), out.height = std::max(height, 4);
    out.rgb.assign(static_cast<size_t>(out.width) * out.height * 3, 0.0f);
    // The sun's sky, while any of the air over the eye still sees it (at 18 degrees down none does).
    BakeSky sun, moon;
    sun.scale = moon.scale = 1.0f;
    const bool sunSky  = day.sunElevation > -18.0f;
    const bool moonSky = day.moonUp > 0.0f && moonShare > 0.0f;
    if (sunSky) {
        sun.PhysicalAt(day.toSun, gain, threads);
        sun.below = below * day.skyLight;
    }
    if (moonSky) {
        moon.PhysicalAt(day.toMoon, gain * moonShare * day.moonUp, threads);
        moon.below = below * (moonShare * day.moonUp);
    }
    for (int y = 0; y < out.height; ++y) {
        for (int x = 0; x < out.width; ++x) {
            const glm::vec3 dir = PanoramaDirection(x, y, out.width, out.height);
            glm::vec3       c(0.0f);
            if (sunSky) c += sun.Radiance(dir);
            if (moonSky) {
                // (By moonlight the eye sees little colour: half of it taken out.)
                const glm::vec3 m = moon.Radiance(dir);
                c += glm::mix(m, glm::vec3(Luma(m)), 0.5f);
            }
            float* o = &out.rgb[(static_cast<size_t>(y) * out.width + x) * 3];
            o[0] = c.r, o[1] = c.g, o[2] = c.b;
        }
    }
    SkyIrradiance(out.rgb.data(), out.width, out.height, 3, 2, 8.0f, out.nine);
    glm::vec3 up(0.0f);
    if (sunSky) up += sun.Radiance({0.0f, 1.0f, 0.0f});
    if (moonSky) up += moon.Radiance({0.0f, 1.0f, 0.0f});
    out.zenith  = Luma(up);
    out.seconds = std::chrono::duration<float>(std::chrono::steady_clock::now() - started).count();
    return out;
}

float DaySkyGain(const glm::vec2& noon, float groundLight, int threads) {
    DayLight d = StillDay(noon);
    d.skyLight = 1.0f;
    const DaySkyPicture p = MakeDaySky(d, 1.0f, 0.0f, glm::vec3(0.0f), 128, 64, threads);
    const float         is = Luma(SkyIrradianceAt(p.nine, {0.0f, 1.0f, 0.0f}));
    return is > 1e-9f && groundLight > 0.0f ? groundLight / is : 1.0f;
}

}  // namespace loco
