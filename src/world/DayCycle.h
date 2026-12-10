#pragma once
/**
 * DayCycle - the hour of the day and what it makes of the light: where the sun and the moon
 * are, the colour and strength each comes down with, how much of the sky's light is left, and
 * the sky itself as a picture. The renderer (RenderWorld) applies it; loco_tests checks it.
 */

#include "core/Math.h"
#include <vector>

namespace loco {

// The way to the sun for the renderer's angles (x: height above the horizon, y: bearing, in
// degrees), as the engine turns its light: (-cos h sin b, sin h, -cos h cos b). And back.
glm::vec3 ToSunFromAngles(const glm::vec2& angles);
glm::vec2 AnglesFromToSun(const glm::vec3& toSun);

// What the air lets through of a light `elevation` degrees over the horizon, red, green, blue
// (air mass after Kasten and Young; molecules, haze and ozone at a clear day's depths).
glm::vec3 AirTransmittance(float elevation);

struct DayCycleSettings {
    bool  on         = false;  // the clock runs and the light follows it
    float hour       = 12.0f;  // 0 .. 24
    float dayMinutes = 24.0f;  // real minutes a whole day takes (24: an hour of the day a minute)
};

struct DayLight {
    glm::vec3 toSun{0.0f, 1.0f, 0.0f}, toMoon{0.0f, -1.0f, 0.0f};
    float     sunElevation = 90.0f, moonElevation = -90.0f;  // degrees
    float     sunUp  = 1.0f;     // how much of the sun is over the horizon (0 .. 1)
    glm::vec3 sunTint{1.0f};     // what the air leaves of its light, against its noon's
    float     moonUp = 0.0f;     // the moon's light there is (0 by day, 1 up in a dark night)
    glm::vec3 moonTint{1.0f};
    float     night    = 0.0f;   // 0 day .. 1 night (the sun 12 degrees down and more)
    float     skyLight = 1.0f;   // the light the sky gives level ground, against noon's
    // The one light the renderer has from afar: the sun while it is up, the moon once it is
    // down. `light` is its colour and strength against the sun's at noon (the moon's: against the
    // moon's own settings), `toLight` the way to it, never below the horizon.
    bool      moon = false;
    glm::vec3 toLight{0.0f, 1.0f, 0.0f};
    glm::vec3 light{1.0f};
};

// The light at `hour` for a sun whose noon is `noon` (height, bearing, degrees): it rises a
// quarter turn round from that bearing at 6:00, passes through it at 12:00 and sets at 18:00
// on the other side; the moon is opposite (at noon's place at midnight).
DayLight DayAt(float hour, const glm::vec2& noon);
// A sun that stands still at `angles` (no clock): daylight as at noon.
DayLight StillDay(const glm::vec2& angles);

// The hour `seconds` real seconds later at that pace (round past 24).
float AdvanceHour(float hour, float seconds, float dayMinutes);

// The sky at one moment as a panorama (rows from the lowest, each texel looking along
// PanoramaDirection), and its nine numbers of light (SkyIrradiance).
struct DaySkyPicture {
    int                width = 0, height = 0;
    std::vector<float> rgb;
    glm::vec3          nine[9]{};
    float              zenith = 0.0f;  // its luma straight up
    float              seconds = 0.0f; // to make
};
// The air's sky for the sun and the moon of `day`: the sun's scattered light times `gain`
// (DaySkyGain: noon's sky as bright as the level's own), the moon's the same shape `moonShare`
// as bright, under the horizon `below` times what the sky gives then. Over `threads` threads.
DaySkyPicture MakeDaySky(const DayLight& day, float gain, float moonShare, const glm::vec3& below, int width, int height, int threads);
// The gain that makes the air's noon sky (sun at `noon`) give level ground `groundLight`
// (SkyIrradianceAt up, as the level's own sky gives it).
float DaySkyGain(const glm::vec2& noon, float groundLight, int threads);

}  // namespace loco
