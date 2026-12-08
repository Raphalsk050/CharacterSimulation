# PBR lab: test-scene research notes (2026-12-07)

Tags used on every claim that matters:

- **[src]** read this session at the URL given (page text, not a PDF unless said).
- **[snip]** seen only in a search-result snippet, not the page body.
- **[mem]** from memory of the named source, not re-read this session. Check before relying on the exact number.
- **[inf]** my own derivation or design. Derivations marked "MC-checked" were checked with a 400k-ray cosine-weighted Monte Carlo script (`python -I`, numbers below).

Pages that could not be reached: Cornell box page on graphics.cornell.edu (now redirects; the data was read from the Bowers mirror), web.archive.org (blocked), JCGT article pages (empty body), McGuire archive (empty body), Unity HDRP Look Dev details, Khronos Render Fidelity methodology page (404). No PDFs or datasets were downloaded.

---

## 0. Capture protocol shared by all rooms [inf]

| Item | Setting |
|---|---|
| Light sources | Only the room's own. IBL, sun, GI, AO, SSR off unless that room tests them. No fog, bloom, vignette, grain, lens flare. |
| Exposure | Fixed. Use Filament's definition `exposure = 1 / (1.2 * 2^EV100)` [src Filament]. "Exposure 1" = EV100 = log2(1/1.2) = -0.263. Analytic rooms pick light values so expected pixels land in 0.05-0.9 linear. |
| Tone mapping | "Linear" (clamp + sRGB OETF) for absolute checks. Tone mappers get their own room (section 10). |
| Decode | PNG code -> sRGB EOTF -> linear. |
| Quantization | At 0.18 linear one 8-bit code = 0.0033 (1.8 %). Near code 20 one code is about 7 %. Average at least 400 px per region; dark targets get a second capture at +4 EV. A float readback of the HDR target (PFM/EXR) would remove the OETF and quantization from every check; worth adding once. |
| TAA / jitter | Off for still captures, or average N jittered frames. Temporal rooms (section 7) keep their normal AA and measure it. |
| Masks | Project known world points with the same camera matrix in the script, or capture one "ID" frame per room (unlit flat colour per object) and reuse it as the mask. |
| Reference renderer | Blender Cycles is already on this machine (blender-checks). Use it for rooms without a closed form. Cycles light units differ from engine photometric units [mem: Blender uses W with a 683 lm/W style conversion], so compare ratios inside one image (test region / reference patch) unless units are matched by a calibration patch rendered in both. |
| Whole-image metric | Region mean ratios first; NVIDIA FLIP [mem] or per-pixel relative error only where geometry matches exactly. |

---

## 1. Energy conservation / white furnace

### What sources do

- Filament: a purely reflective metal (F0 = 1) in a white furnace "should be indistinguishable from the background" at any roughness. Fix used: `energyCompensation = 1.0 + f0 * (1.0 / dfg.y - 1.0)` (Lagarde/Turquin form of Kulla-Conty) [src https://google.github.io/filament/Filament.md.html].
- Self Shadow "Multi-faceted part 1": GGX conductor with reflectance 1, spheres roughness 0.125 to 1 (alpha = roughness^2), uniform environment. Without multiple scattering "close to 60%" of the light is gone at roughness 1 [src https://blog.selfshadow.com/2018/05/13/multi-faceted-part-1/].
- Turquin 2019 (ILM): GGX loss reaches about 60 % at alpha = 1 [snip https://blog.selfshadow.com/publications/turquin/ms_comp_final.pdf]. Kulla & Conty 2017: idealised metal loses close to half at roughness 1 [snip https://blog.selfshadow.com/publications/s2017-shading-course/imageworks/s2017_pbs_imageworks_slides.pdf]. The 50 vs 60 % gap is probably the roughness parameterisation [inf].
- Khronos PBR Neutral write-up: furnace = "exactly uniform [1, 1, 1] white everywhere"; base colour then reproduces almost exactly; expected deviations: multi-scattering makes dark matte spheres slightly darker, Fresnel gives white rims on shiny spheres, colour is exact at the sphere centre (normal reflection) [src https://modelviewer.dev/examples/tone-mapping].
- Szirmay-Kalos, Kovacs, Abbas 2001: test scenes with analytic answers; radiance is constant in an arbitrary closed scene that meets a criterion, and the inside of a sphere is solvable for diffuse and mirror reflection [snip https://dspace5.zcu.cz/handle/11025/15757?mode=full]. Used in section 4.

### Room: furnace (extend the existing one)

| Item | Value |
|---|---|
| Environment | Uniform radiance 1.0 in every cubemap texel and in SH (only L00 non-zero: L00 = 4*pi*0.282095 = 3.545 for radiance 1 [inf]). No sun, shadows, AO, SSR. |
| Spheres | r = 0.25 m, 0.75 m spacing, 11 per row, roughness 0, 0.1 ... 1.0. |
| Row A | Metal, base colour 1.0 (F0 = 1). |
| Row B | Dielectric, base colour 1.0, F0 0.04. |
| Row C | Dielectric, base colour 0.18, F0 0.04. |
| Row D | Clear coat 1.0 (IOR 1.5) over row B. |
| Row E | Sheen colour 1.0 over black base. |
| Camera | Orthographic, or 20-30 deg FOV at 8 m. Exposure 1, linear tone map. |
| Expected | A: sphere / background = 1.00 at every roughness with compensation. Without it, rim darkening and about 0.4-0.5 at roughness 1 (sources above). B: must not exceed 1.00. A diffuse lobe not reduced by (1 - F) gives > 1 at the rim [inf]. C: centre about 0.18*(1 - Es) + Es where Es is the specular directional albedo; through PBR Neutral the centre should read about 0.17-0.18 (section 10) [inf]. D/E: no closed form; compare with Cycles. |
| Measure | Per sphere: mean over the inner disk (radius 0.8 r, keeps silhouette AA out) divided by mean of a background ring. Also the centre-to-rim profile: max deviation from 1. Pass (suggested) row A abs(ratio - 1) <= 0.02 at every roughness [inf]. |

---

## 2. BRDF response

### What sources do

- glTF EnvironmentTest: three rows of spheres, top white metal, middle white dielectric, bottom black dielectric, roughness 0 to 1, "useful for testing environment lighting" [src https://github.com/KhronosGroup/glTF-Sample-Assets/tree/main/Models/EnvironmentTest]. MetalRoughSpheres: grid metallic x roughness [mem].
- Khronos Render Fidelity: compares real-time web renderers with path tracers; side by side, slider, or difference image; "Compare*" models change one feature at a time: Base Color, Metallic, Roughness, Normal, Ambient Occlusion, Alpha Coverage, Clearcoat, Sheen, Specular, IOR, Volume, Dispersion, Emissive Strength [src https://github.khronos.org/glTF-Render-Fidelity/].
- Filament validation against Mitsuba: 2048x1440; Mitsuba path integrator, ldsampler, 256 spp, exposure -15.23 "computed from log2(filamentExposure)"; Filament side: IBL multiplier 35,000, directional light 120,000 lux, f/16, 1/125 s, ISO 100. Differences attributed to RGBM probes, Lambert diffuse, split-sum, analytic DFG [src Filament.md.html].
- Disney BRDF Explorer: loads MERL measured BRDFs and analytic `.brdf` GLSL files; views: polar/cartesian plots, image slice (theta_h vs theta_d, 0-90 deg each), lit sphere, lit object under a directional light or a ptex environment probe with importance sampling up to 4096 samples, albedo plot [src https://github.com/wdas/brdf]. Burley 2012 used these views to compare the Disney model with the 100 MERL materials [mem https://blog.selfshadow.com/publications/s2012-shading-course/]. Each MERL file is about 33 MB [mem]: do not download on the data cap.
- Frostbite 2014 course notes, section 2 "Reference": 2.1 validating models and hypotheses, 2.2 validating in-engine approximations, 2.3 validating in-engine reference mode [src table of contents, https://seblagarde.wordpress.com/2015/07/14/siggraph-2014-moving-frostbite-to-physically-based-rendering/]. Content [mem]: an in-engine brute-force importance-sampled reference for area lights and IBL; real-time approximations are compared against it, and the reference itself against Mitsuba with an exporter.

### Closed-form checks [inf]

| Check | Setup | Expected |
|---|---|---|
| Lambert profile | Sphere base rho, F0 = 0 (specular off), directional light E (lux) along the camera axis, orthographic camera. | L(x) = rho * E * sqrt(1 - (x/r)^2) / pi along a line through the centre. E = pi lux, rho = 1: centre 1.0, x = 0.866 r gives 0.5. |
| GGX peak height | Black dielectric (rho = 0, F0 = 0.04), light along the camera axis. | Centre radiance = F0 * E / (4 * pi * alpha^2), alpha = roughness^2. D(n) = 1/(pi alpha^2), height-correlated Smith V = 1/4 at N.L = N.V = 1. Per unit E: roughness 0.3 -> 0.393, 0.5 -> 0.0509, 0.7 -> 0.01326, 1.0 -> 0.00318. Ratio between two spheres = (r2/r1)^4. |
| Metal tint | Metals with Filament F0 table (below), furnace. | Centre colour = F0 (normal incidence), rim tends to white. |

Notes: skip roughness < 0.3 for the peak check; Filament clamps roughness to 0.089 (fp16) and Frostbite to 0.045 for analytic lights [src Filament], and the peak becomes sub-pixel. Take the max of a 3x3 block around the projected centre.

Filament reference values [src Filament.md.html]:

| Item | Value |
|---|---|
| Non-metal base colour | sRGB 50-240 strict, 30-240 tolerant |
| Metal base colour | sRGB 170-255 (67-100 % luminosity) |
| Dielectric F0 | 0.16 * reflectance^2; default reflectance 0.5 (F0 4 %); never below 0.35 (2 %) |
| Water / fabric / plastic-glass / gems | F0 2 % / 4-5.6 % / 4-5 % / 5-16 % |
| Metal F0 (sRGB) | silver 0.97 0.96 0.91; aluminium 0.91 0.92 0.92; titanium 0.76 0.73 0.69; iron 0.77 0.78 0.78; platinum 0.83 0.81 0.78; gold 1.00 0.85 0.57; brass 0.98 0.90 0.59; copper 0.97 0.74 0.62 |

### IBL / SH case with an exact answer [inf]

Environment: radiance L above the horizon, 0 below ("horizon split"). The step function has Legendre terms 1/2 + (3/4) z + odd terms of order >= 3, and the clamped cosine kernel removes all odd orders >= 3. So the L2 SH irradiance is exact:

E(z) = pi * L * (1 + z) / 2, with z = n . up

A Lambert sphere (F0 = 0) of albedo rho shows L_out = rho * L * (1 + z) / 2: top rho*L, equator rho*L/2, bottom 0. Any deviation means wrong SH constants, a missing pi, or a windowing step. Viewed from the side with an orthographic camera, z = (y - y_centre) / r along the vertical line through the centre. A mirror sphere (F0 = 1, roughness 0) must show radiance L above the reflected horizon and 0 below, with the horizon at the correct height. Ramamoorthi & Hanrahan 2001 report 9 SH coefficients give average irradiance error of only 1 % for general lighting [src https://cseweb.ucsd.edu/~ravir/papers/envmap/index.html].

### Room: BRDF bench

| Item | Value |
|---|---|
| Layout | Rows of spheres r = 0.25 m, 0.75 m spacing; rows as in EnvironmentTest (white metal, white dielectric, black dielectric) plus a Lambert row (F0 = 0) and the named-material row. |
| Lighting states | (1) directional light along camera axis, E = pi lux; (2) uniform env 1.0; (3) horizon split env L = 1. One capture each. |
| Camera | Orthographic, exposure 1, linear tone map. |
| Expected | Table above for (1) and (3); section 1 for (2); all three vs a Cycles render of the same scene. |
| Measure | Per-sphere mean and one horizontal and one vertical profile through the centre; report ratio to closed form or to Cycles. |

---

## 3. Colour and exposure calibration

### ColorChecker Classic (pre-November-2014 pigments)

Source: Wikipedia table [src https://en.wikipedia.org/wiki/ColorChecker]: sRGB from X-Rite's ColorData sheet (archived 2012), D65; Munsell and xyY from McCamy et al. (CIE 1931 2 deg, Illuminant C). The page says the pigments changed in November 2014, so current cards do not match. Linear values and Y below are computed from the sRGB codes [inf]. Y from McCamy (last column) is the measured luminance factor; it agrees with the computed linear Y for the neutrals (e.g. N5: 19.8 % vs 0.195).

| # | Name | sRGB 8-bit | linear R, G, B | linear Y (Rec.709) | McCamy Y % |
|---|---|---|---|---|---|
| 1 | dark skin | 115,82,68 | 0.171, 0.084, 0.058 | 0.101 | 10.1 |
| 2 | light skin | 194,150,130 | 0.539, 0.305, 0.223 | 0.349 | 35.8 |
| 3 | blue sky | 98,122,157 | 0.122, 0.195, 0.337 | 0.190 | 19.3 |
| 4 | foliage | 87,108,67 | 0.095, 0.150, 0.056 | 0.132 | 13.3 |
| 5 | blue flower | 133,128,177 | 0.235, 0.216, 0.440 | 0.236 | 24.3 |
| 6 | bluish green | 103,189,170 | 0.136, 0.509, 0.402 | 0.422 | 43.1 |
| 7 | orange | 214,126,44 | 0.672, 0.209, 0.025 | 0.294 | 30.1 |
| 8 | purplish blue | 80,91,166 | 0.080, 0.105, 0.381 | 0.119 | 12.0 |
| 9 | moderate red | 193,90,99 | 0.533, 0.102, 0.125 | 0.196 | 19.8 |
| 10 | purple | 94,60,108 | 0.112, 0.045, 0.150 | 0.067 | 6.6 |
| 11 | yellow green | 157,188,64 | 0.337, 0.503, 0.051 | 0.435 | 44.3 |
| 12 | orange yellow | 224,163,46 | 0.745, 0.366, 0.027 | 0.422 | 43.1 |
| 13 | blue | 56,61,150 | 0.040, 0.047, 0.305 | 0.064 | 6.1 |
| 14 | green | 70,148,73 | 0.061, 0.296, 0.067 | 0.230 | 23.4 |
| 15 | red | 175,54,60 | 0.429, 0.037, 0.045 | 0.121 | 12.0 |
| 16 | yellow | 231,199,31 | 0.799, 0.571, 0.014 | 0.579 | 59.1 |
| 17 | magenta | 187,86,149 | 0.497, 0.093, 0.301 | 0.194 | 19.8 |
| 18 | cyan | 8,133,161 | 0.002, 0.235, 0.356 | 0.194 | 19.8 |
| 19 | white 9.5 | 243,243,243 | 0.896 | 0.896 | 90.0 |
| 20 | neutral 8 | 200,200,200 | 0.578 | 0.578 | 59.1 |
| 21 | neutral 6.5 | 160,160,160 | 0.352 | 0.352 | 36.2 |
| 22 | neutral 5 | 122,122,122 | 0.195 | 0.195 | 19.8 |
| 23 | neutral 3.5 | 85,85,85 | 0.091 | 0.091 | 9.0 |
| 24 | black 2 | 52,52,52 | 0.034 | 0.034 | 3.1 |

Layout on the physical card: 6 columns x 4 rows in the order above (row 1 = patches 1-6, row 4 = neutrals 19-24), card about 279 x 216 mm [mem].

### Grey card, chrome ball, grey ball

- 18 % grey: linear 0.18 = sRGB code 117.6 [inf]. A UE4 guide states neutral grey is 0.18 linear in Unreal, not 128 [snip https://3dreference.notion.site/Neutral-Lighting-Scene-in-UE4-4ec6831e51b1400cbfbc86d12e5074fe].
- On-set practice: 18 % grey ball to match exposure, chrome ball for light positions; with a Macbeth chart these calibrate HDRIs against plates [snip, caveacademy / fxiation guides]. Painted grey balls are often slightly off-neutral [snip caveacademy].
- Unreal ships `SM_ColorCalibrator` (drop in, aim at the directional light, colour-pick surfaces) and a texture `T_ColorGrid` with X-Rite 2012 values; a studio devkit lists a ReferenceSpheres asset with chrome, 18 % grey and white spheres [snip https://forums.unrealengine.com/t/correct-scene-colors/152842, https://devkit.studiowildcard.com/systems-tools/lighting-atmosphere/lighting-exposure-and-emission-debug].
- Real chromium F0 is about 0.55 [mem, Real-Time Rendering metal table]. For an engine check use an ideal mirror (F0 = 1, roughness 0): Schlick then gives F = 1 at all angles, so the reflected radiance must equal the environment radiance pixel for pixel [inf].

### Exposure and light units

Filament formulas [src Filament.md.html]:

| Quantity | Formula / value |
|---|---|
| EV | log2(N^2 / t); EV100 = log2(N^2/t) - log2(S/100) |
| Average-luminance meter | EV = log2(L * S / K), K = 12.5 (Canon/Nikon/Sekonic; 14 Pentax/Minolta). Validation form: L = 2^(EV100 - 3). |
| Incident meter | E = 2^EV100 * 2.5 (flat, C = 250) or * 3.4 (hemispherical, C = 340) |
| Saturation-based | Lmax = (N^2 / (q t)) * 78/S = 1.2 * 2^EV100, q = 0.65; normalised L' = L / Lmax |
| Exposure compensation | EV100' = EV100 - EC |
| Scene range | about 1e-5 (starlight) to 1e9 cd/m^2 (sun) |

Natural light, illuminance in lux:

| Source | Value |
|---|---|
| Filament (clear March day, California) [src] | sky+sun perpendicular 120,000 (10 am) / 130,000 (noon) / 90,000 (5:30 pm); sky only 20,000 / 25,000 / 9,000; sun only 100,000 / 105,000 / 81,000; full moon 1 lx |
| Unity HDRP [src https://docs.unity3d.com/Packages/com.unity.render-pipelines.high-definition@17.0/manual/Physical-Light-Units.html] | very bright sun 120,000; bright sun 110,000; blue sky midday 20,000; overcast midday 1,000-2,000; moonlight < 1; starry night 0.002. Lamps (lumens): candle 12.57, decorative < 100, room ceiling lamp 400-800, large room 800-1,200, street light 1,000-40,000. EV cheat sheet image (from its description): moonless -2, moonlit 1, interior 4, low sun 7, cloudy 10, sunlit 14 [src alt text only]. |
| Sun disc | angular diameter about 0.533 deg (solid angle 6.8e-5 sr), so 100,000 lx means about 1.47e9 cd/m^2 [inf from standard astronomical value; agrees with Filament's 1e9]. |
| Frostbite | uses the Sunny 16 rule (EV100 = 15 in sun) to check exposure has not gone wrong [src author reply on the Frostbite blog post]. |

Light units per type:

| Engine | Units |
|---|---|
| Filament [src] | directional lux; point and spot lumens; photometric (IES) candela; area lumens; IBL cd/m^2. Point I = Phi / (4 pi). Spot I = Phi / (2 pi (1 - cos(theta_outer/2))) coupled, or I = Phi / pi decoupled (Filament's choice). Attenuation E = I / max(d^2, 0.01^2) * saturate(1 - d^4/r^4)^2. |
| Unreal [src https://dev.epicgames.com/documentation/en-us/unreal-engine/using-physical-lighting-units-in-unreal-engine] | directional lux; sky light and static emissive cd/m^2; point/spot/rect candela by default (lumen, EV, nits options; need inverse-squared falloff). "A 1000 cd light measures 1000 lux at one meter." Point 1 cd = 12.6 lm; default spot (44 deg half-angle, 1.76 sr) 1 cd = 1.76 lm; rect 1 cd = 3.14 lm. Sky light 1000 cd/m^2 with HDR pixel 1.0 = 1000 cd/m^2. |
| glTF KHR_lights_punctual | point and spot candela, directional lux [mem]. |

Derived expected values [inf]:

| Case | Expected |
|---|---|
| Grey card rho 0.18 facing sun 100,000 lx, EV100 15 | L = 0.18 * 1e5 / pi = 5730 cd/m^2; pre-tone-map value 5730 / (1.2 * 2^15) = 0.146 |
| Same with sun + sky 120,000 lx | L = 6875 cd/m^2; value 0.175 |
| Any metered region with auto exposure at K = 12.5 | value = 12.5 / (100 * 1.2) = 0.104 (sRGB code 91) before tone mapping. Checks the auto-exposure target. |
| Lambert card rho, directional light E = pi lux normal to it, exposure 1 | value = rho exactly. With rho = ColorChecker linear, the 8-bit output equals the published sRGB code. |

### Inverse square

- Khronos PointLightIntensityTest: every light intensity 1.0, colours red, green, blue, three co-located R+G+B lights, white, grey 0.5; all surfaces 0.8. Expected: R+G+B equals white; each single-colour test matches the white test in its channel; grey is dimmer with a smaller over-exposed radius. Check per channel with tone mapping off or linear [src https://github.com/KhronosGroup/glTF-Sample-Assets/tree/main/Models/PointLightIntensityTest].
- Unreal: 1000 cd gives 1000 lux at 1 m [src].

### Room: calibration wall [inf]

| Item | Value |
|---|---|
| Space | Black void (or room with walls rho = 0.03) so nothing bounces back. GI off. |
| Board | 24 ColorChecker patches 0.10 m square, 0.02 m gaps, 6 x 4, plus a 0.30 m grey card (0.18), white (0.90) and black (0.03) patches. Each patch has an unlit twin beside it (emissive = linear base colour). |
| Material | Version A: roughness 1, metallic 0, F0 = 0. Version B: default F0 0.04, roughness 0.6. |
| Light | State 1: directional E = pi lux normal to the board, exposure 1. State 2: sun 100,000 lx, EV100 15. State 3: uniform env radiance 1. |
| Camera | Orthographic or 30 deg FOV at 2 m, normal to the board. |
| Expected | State 1/3, version A: linear = patch value, 8-bit = published code; lit patch = unlit twin. State 2: grey card 0.146. Version B: lit minus unlit = specular share, must be >= 0; compare with Cycles. In state 1 put the light 30 deg off the camera axis for version B, otherwise the GGX peak lands on the patches (roughness 0.6 gives about 0.077 extra at the peak for E = pi lux) [inf]. |
| Measure | Mean over the inner 70 % of each patch; error in 8-bit codes and in linear %. Suggested pass: +-2 codes, linear +-2 %. |

### Room: inverse-square ruler [inf]

| Item | Value |
|---|---|
| Layout | Floor strip 0.5 x 8 m, rho 0.5, F0 0. Point light I = 100 cd at h = 1.0 m above x = 0; source radius 0 or 1 cm; influence radius >= 50 m (window at 8 m = 0.9987). Vertical cards (0.2 m, rho 0.5) at the light's height, facing it, at d = 1, 2, 4 m. |
| Expected | Floor: L(x) = rho * I * h / (pi * (h^2 + x^2)^1.5); ratio to x = 0: x 0.5 -> 0.7155, 1 -> 0.3536, 2 -> 0.0894, 4 -> 0.0143, 8 -> 0.0019. Cards: L = rho * I / (pi d^2), ratios 1 : 0.25 : 0.0625. A spot with the same candela must equal the point on its axis (candela convention) or follow the engine's own lumen rule (Filament Phi/pi). |
| Camera | Above and to the side; two captures 4 EV apart to cover the range. |
| Measure | Region means at each marker; ratio error. Suggested pass 3 %. |

---

## 4. Diffuse GI / colour bleeding

### Cornell box data [src https://bowers.cornell.edu/computer-graphics/data]

Measured from the physical box, so faces are not exactly perpendicular. Coordinates in mm (divide by 1000 for metres). y up, camera looks +z.

| Surface | Vertices (x y z) |
|---|---|
| Floor (white) | 552.8 0 0; 0 0 0; 0 0 559.2; 549.6 0 559.2 |
| Ceiling (white) | 556.0 548.8 0; 556.0 548.8 559.2; 0 548.8 559.2; 0 548.8 0 |
| Light | 343.0 548.8 227.0; 343.0 548.8 332.0; 213.0 548.8 332.0; 213.0 548.8 227.0 (130 x 105 mm) |
| Back wall (white) | 549.6 0 559.2; 0 0 559.2; 0 548.8 559.2; 556.0 548.8 559.2 |
| Right wall (green), x = 0 | 0 0 559.2; 0 0 0; 0 548.8 0; 0 548.8 559.2 |
| Left wall (red), x ~ 552-556 | 552.8 0 0; 549.6 0 559.2; 556.0 548.8 559.2; 556.0 548.8 0 |
| Short block (white), height 165 | top 130 165 65; 82 165 225; 240 165 272; 290 165 114 |
| Tall block (white), height 330 | top 423 330 247; 265 330 296; 314 330 456; 472 330 406 |
| Camera | position 278 273 -800; direction 0 0 1; up 0 1 0; focal length 0.035; film 0.025 x 0.025 (so vertical FOV = 39.31 deg [inf]) |
| Light | "constant reflectance 0.78"; emission 400 nm 0.0, 500 nm 8.0, 600 nm 15.6, 700 nm 18.4 (units not stated) |
| Surfaces | Lambertian |

Reflectance spectra (sampled 400-700 nm every 4 nm; selected values):

| nm | white | green | red |
|---|---|---|---|
| 400 | 0.343 | 0.092 | 0.040 |
| 450 | ~0.75 | ~0.10 | ~0.06 |
| 500 | 0.747 | 0.285 | 0.058 |
| 528 | 0.733 | 0.481 | 0.059 |
| 550 | ~0.74 | ~0.39 | ~0.06 |
| 600 | 0.740 | 0.160 | 0.287 |
| 650 | ~0.73 | ~0.117 | ~0.61 |
| 700 | 0.737 | 0.159 | 0.642 |

RGB values commonly used for this box (Bitterli's pbrt/Mitsuba "cornell-box" scene) [mem]: red (0.63, 0.065, 0.05), green (0.14, 0.45, 0.091), white (0.725, 0.71, 0.68), light radiance (17, 12, 4). They agree with the band averages of the spectra above [inf].

Form factor from the floor point under the light centre to the light: 0.0142 [inf, rectangle formula in section 9].

### How to compare [inf]

- Build the box at 1:1 in metres, use the RGB values above, light as an emissive quad (or a matching rect light), camera as given. Render the same in Cycles (Lambert, same RGB, enough bounces).
- The ceiling gets no direct light (the light faces down and sits in the ceiling plane), so ceiling luminance is pure indirect. Ratio ceiling / floor-centre is the cleanest single GI number to compare with the reference.
- Other regions: floor strip next to the red wall (R/G ratio), left face of the short block (red tint), back wall top corners, shadow under the tall block. Report test/reference per region.
- The original Cornell work compared simulations against radiometric measurements of the physical box [mem; the comparison page refused connections].

### Room: GI furnace enclosure (lightmap / probe check) [inf, after Szirmay-Kalos 2001]

In any closed enclosure where every surface emits Le and has albedo rho, uniform radiance L = Le + rho * L is a solution, so L = Le / (1 - rho). With N bounces: L_N = Le * (1 - rho^(N+1)) / (1 - rho).

| rho | 0 bounces | 1 | 2 | 4 | 8 | infinite |
|---|---|---|---|---|---|---|
| 0.5 | 1.0 | 1.5 | 1.75 | 1.938 | 1.996 | 2.0 |
| 0.8 | 1.0 | 1.8 | 2.44 | 3.362 | 4.329 | 5.0 |

| Item | Value |
|---|---|
| Layout | Two closed boxes 3 x 3 x 3 m (rho 0.5 and 0.8), all six faces emissive Le = 0.1 (so 0.2 / 0.5 expected), camera inside each. A sphere r = 0.3 m, albedo 1, lit only by probes, floats in the centre. |
| Expected | Every wall pixel = Le / (1 - rho) (or the N-bounce value the baker is set to); the probe-lit sphere = the same value; zero variance. |
| Measure | Frame mean / expected (gives the bounce count and energy), coefficient of variation (lightmap noise), max deviation near edges and corners (seams, leaks, texel bleeding). |

---

## 5. Ambient occlusion

### What sources do

- XeGTAO README [src https://github.com/GameTechDev/XeGTAO]: ground truth from a ray tracer in the same codebase, "cosine-weighted hemisphere Monte Carlo sampling" with near-field bounded visibility rays; figure labelled "Reference diffuse-only raytracer, 512spp" vs the High preset. Parameters were auto-tuned by running all setting permutations over pre-defined locations in several scenes and minimising mean MSE against the ray-traced output (multi-pass, narrowing ranges). Results: sample distribution power ~2.1 (rounded to 2), depth MIP sampling offset 3.15; High = 3 slices x 6 steps (3 per side), lower = 2 x 4; 5x5 depth-aware spatial denoise; thin-occluder compensation default 0. Known issues: thin features at depth discontinuities over-occlude, worse with larger radius; haloing; depth buffer treated as a view-space height field; thin-occluder compensation over-compensates on deep shelves; 16-bit depth precision. Bent normals (v1.30) cost about 25 %.
- Jimenez et al. 2016 GTAO (Activision ATVI-TR-16-01) [mem]: cosine-weighted horizon-based visibility, results "close to the ray-traced ground truth" [snip], compared against a Monte Carlo ray-traced AO with the same radius; multi-bounce fit from ray-traced near-field interreflection data for several albedos; GTSO specular occlusion.
- Multi-bounce fit, as shipped in Unity SRP Core `GTAOMultiBounce` citing the paper [src https://raw.githubusercontent.com/Unity-Technologies/Graphics/master/Packages/com.unity.render-pipelines.core/ShaderLibrary/CommonLighting.hlsl]:
  `a = 2.0404*albedo - 0.3324; b = -4.7951*albedo + 0.6417; c = 2.7552*albedo + 0.6903; return max(x, ((x*a + b)*x + c)*x);`
  Values [inf]: albedo 0.2: v 0.25/0.5/0.75 -> 0.292/0.551/0.784; albedo 0.5 -> 0.418/0.681/0.853; albedo 0.8 -> 0.544/0.811/0.922.
- Same file: specular occlusion from AO, `saturate(pow(NdotV + ao, exp2(-16*roughness - 1)) - 1 + ao)` citing "Moving Frostbite to PBR - Gotanda 2011", and a cone-cone bent-normal version citing GTAO p.129 [src].
- Filament: `multiBounceAmbientOcclusion` (on by default on desktop) applies the multi-bounce term to IBL AO; `specularAmbientOcclusion` simple or bentNormals [src https://google.github.io/filament/Materials.md.html].

### Closed forms for the AO room [inf, all MC-checked]

Visibility V = cosine-weighted fraction of the hemisphere not blocked (what GTAO estimates without falloff).

| Case | Formula | Values |
|---|---|---|
| Sphere radius r fully above the point's horizon, centre at distance D, angle theta between normal and centre direction | V = 1 - cos(theta) * (r/D)^2 (form factor of a sphere; Howell catalogue B-43 family [src page https://thermalradiation.net/sectionb/B-43.html, formula is an image there]) | |
| Sphere resting on the floor, ground point at horizontal distance s from the contact point | V = 1 - (r / sqrt(s^2 + r^2))^3 | r = 0.1 m: s 0.05 -> 0.284, 0.1 -> 0.646, 0.2 -> 0.911, 0.3 -> 0.968, 0.5 -> 0.993 (MC: 0.286 / 0.645 / 0.911 at s/r = 0.5/1/2) |
| Floating sphere, point straight below, centre height h | V = 1 - (r/h)^2 | r 0.1, h 0.3 -> 0.889 |
| Floor point at distance x from a wall at least R tall, AO radius R (hard cut-off) | a = x/R; V = 1 - (acos(a) - a*sqrt(1 - a^2)) / pi for a < 1, else 1 | a 0 -> 0.5, 0.1 -> 0.564, 0.25 -> 0.657, 0.5 -> 0.804, 0.75 -> 0.928 (MC 0.657 / 0.804) |
| Inner corner of floor + two walls, at the corner | V = 0.25 | |
| Infinite radius, any point at the foot of a wall | V = 0.5 | |

The sphere formulas assume an AO radius larger than D + r for every tested point (use r = 0.1 m and AO radius 1 m, test s <= 0.8 m). If the engine uses a falloff, either set it to a hard cut-off for the test or apply the same falloff weight in the expected value.

### Room: AO lab [inf]

| Item | Value |
|---|---|
| Floor | 6 x 6 m, rho 0.5, F0 0. |
| Objects | (1) sphere r 0.1 m resting; (2) sphere r 0.1 m floating, centre 0.3 m; (3) wall 2 m tall, 3 m long; (4) inner corner (two walls 2 m); (5) cube 0.5 m on the floor (crease, no closed form: Cycles AO pass with distance = AO radius as reference [mem: Cycles AO pass has a distance setting]); (6) pole 1 cm x 1 m, 2 m in front of a wall (halo and thin occluder); (7) shelf 0.4 m deep (the over-compensation case named in the README). |
| Lighting | Uniform sky radiance 1, no sun; AO applied to ambient only. Expected lit value = rho * V (with irradiance pi * 1). Also capture the raw AO buffer (before blur and multi-bounce) if a debug view exists: that is V directly. |
| Camera | 45 deg down at 3 m for objects 1-5; level view for 6 so the wall is far behind the pole. Exposure 1. |
| Expected | Table above at marked distances; V = 1 on the wall behind the pole (no halo). |
| Measure | Mean in 5 x 5 px patches at the projected marker points; halo = ring mask around the pole silhouette vs the far wall mean (the existing ring tool). Suggested pass abs(V_meas - V_true) <= 0.05; report per marker so falloff/radius errors show as a curve. |

---

## 6. Shadows

### What sources do

Microsoft "Common Techniques to Improve Shadow Depth Maps" [src https://learn.microsoft.com/en-us/windows/win32/dxtecharts/common-techniques-to-improve-shadow-depth-maps]:

- Acne: depth quantised over a texel, plus precision mismatch between rasterised depth and shader depth; projective aliasing makes it worse. Cures: tight near/far, slope-scaled bias.
- Peter panning: depth offset too large makes the test pass wrongly; shadow detaches. Tight near/far planes help. Front-face culling in the shadow pass makes gaps at the base of walls more likely.
- Projective aliasing: surface tangent nearly parallel to the light.
- Shimmering edges: the light projection is recomputed every frame; fix: round the orthographic min/max to texel-size increments (world units per texel = cascade bound / buffer size), keep the projection size constant (bound the view frustum), texture 1 px larger.
- Geometry: thin walls should have backs; hard edges lose shadows with even a small offset.
- Cascades: companion article https://learn.microsoft.com/en-us/windows/win32/dxtecharts/cascaded-shadow-maps.

PCSS (Fernando 2005, NVIDIA) [mem]: penumbra width w = (d_receiver - d_blocker) * w_light / d_blocker.

Physical sun penumbra [inf]: sun angular diameter 0.533 deg -> lateral penumbra width = 0.0093 * d, where d is the distance along the light ray from the occluding edge to the receiver. For a vertical post with sun elevation beta, an edge at height z gives d = z / sin(beta). A post of width w keeps an umbra only while 0.0093 * d < w (1 cm: d < 1.07 m; 2 cm: 2.15 m; 4 cm: 4.30 m; 8 cm: 8.6 m; 16 cm: 17.2 m). Beyond that the darkest point blocks only part of the disc: fraction = (2/pi) * (asin(x) + x*sqrt(1 - x^2)), x = (w/d) / 0.0093. For 1 cm: d 2 m -> 0.65 of the sun blocked, 4 m -> 0.34.

This gives expected numbers for the existing thin-post area: the shadow core contrast of each post vs distance along the ray, if the engine models the sun disc (PCSS or similar). With a fixed PCF kernel the measured curve shows the kernel instead; the test then documents it.

### Room additions [inf]

| Test | Setup | Expected | Measure |
|---|---|---|---|
| Acne sweep | 10 plates 1 x 1 m, rho 0.5, fully lit, at sun incidence 0, 10 ... 85 deg (also repeat at 3 sun elevations) | Each plate uniform, L = rho * E * cos(i) / pi | Coefficient of variation per plate (suggested < 0.5 %); mean vs cos law |
| Peter panning | 0.5 m cube and 2 cm slab resting on the floor; 2 cm wall standing; sun at 30 deg | Shadow starts at the contact line, no lit gap under the slab | Pixels of lit floor between object base line and shadow start (expect 0); max luma in a 2 cm band under the slab edge |
| Contact hardening | Pole 4 m tall, 4 cm wide, sun elevation 45 deg | Full lateral penumbra (0-100 %) = 0.0093 * d, d = z / sin(beta); for a uniform disc the 10-90 % width is 0.687 of that, 0.0064 * d (from the disc-coverage curve (acos t - t sqrt(1-t^2))/pi). Heights z = 0.5, 1, 2, 4 m | Edge profile across the shadow at each z, converted to metres with the known ground scale; width ratio between z values = ratio of z (if physical) |
| Cascade seams | Row of identical 0.1 m posts every 2 m out to 150 m, flat ground, sun 35 deg | Edge width and shadow darkness change smoothly with distance; no step at split distances; no double shadow in blend bands | Per-post edge width and core darkness vs distance; flag jumps > 1 shadow texel at known split distances |
| Stability | Camera looking straight down at the ground (planar scene at constant depth), translated by exact whole-pixel ground footprints per frame (footprint = 2 h tan(fov/2) / H_px), 60 frames | The ground image shifts by exactly k px; shadow edges shift identically | Diff of the overlapping region after shifting by k px; expect 0 (texel-snapped cascades) |
| Omni seams | Pole near an omni light, sphere room around it | No discontinuity at cube-face boundaries | Luma along a circle crossing face boundaries |

---

## 7. Specular aliasing and temporal stability

### What sources do

- Kaplanyan, Hill, Patney, Lefohn 2016 (HPG), "Filtering Distributions of Normals for Shading Antialiasing": filter the NDF over the pixel footprint in the slope (parallel-plane half-vector) domain; GPU friendly, temporally stable, deferred compatible, works with normal maps and normal-map filtering [src https://research.nvidia.com/publication/2016-06_filtering-distributions-normals-shading-antialiasing]. Paper PDF 3.47 MB (not downloaded).
- Tokuyoshi & Kaplanyan 2019 (I3D), "Improved Geometric Specular Antialiasing": derivatives in projected half-vector space instead of slope space; 2021 JCGT follow-up "Stable Geometric Specular Antialiasing with Projected-Space NDF Filtering" [snip https://www.jcgt.org/published/0010/02/02/paper-lowres.pdf].
- Filament: `specularAntiAliasingVariance` default 0.15 (screen-space variance of the filter kernel), `specularAntiAliasingThreshold` default 0.2 (clamp to suppress estimation errors; 0 disables); purpose stated as preserving "the shape of specular highlights as an object moves away from the camera" [src Materials.md.html].
- Unity HDRP Geometric Specular AA: Screen Space Variance 0-1 and Threshold; reduces smoothness by an offset from the geometry curvature, aimed at dense meshes with high smoothness [src https://docs.unity3d.com/Packages/com.unity.render-pipelines.high-definition@16.0/manual/Geometric-Specular-Anti-Aliasing.html].
- Roughness floor: 0.089 for fp16 (Filament), 0.045 (Frostbite) [src Filament].
- Toksvig 2004 / LEAN mapping (Olano & Baker 2010) for normal-map variance [mem].

### Room: specular aliasing [inf]

| Item | Value |
|---|---|
| Objects | (1) sphere r 0.5 m with a high-frequency normal map (bumps of 1-2 px at the test distance, tilt 10-20 deg), metal F0 0.9, roughness 0.1; (2) disc 0.6 m with 0.5 mm concentric grooves (geometric normals); (3) cluster of 2 mm wires, metal, roughness 0.05; (4) copies of (1) at 2, 8 and 32 m. |
| Light | One small bright light: sun at 20 deg elevation or a point light. Dark background. |
| Camera | Dolly 0.05 m per frame or orbit 0.5 deg per frame, fixed time step, 120 frames. Normal AA on. |
| Reference | Same frames rendered at 4x resolution and box-downsampled, or 16 jittered sub-pixel frames averaged [inf]. |
| Expected | Region mean equal to reference (filtering must keep energy; Toksvig-style roughening keeps the mean while removing sparkle); smooth mean-luma time series; the far copies keep the same highlight mean as the near one. |
| Measure | (a) Flicker: per object, mean-luma time series; energy of its second difference (removes smooth trend). (b) Sparkle count: pixels > 4x their 5x5 median per frame. (c) Energy: region mean / reference mean. (d) Distance: highlight mean at 2, 8, 32 m. |

---

## 8. Reflections

### What sources do

- Lagarde & Zanuttini 2012, parallax-corrected cubemaps [src https://seblagarde.wordpress.com/2012/09/29/image-based-lighting-approaches-and-parallax-corrected-cubemap/]: box (AABB/OBB) proxy; per pixel intersect R with the box at P, look up with (P - C), C = capture point; cheaper offset form R' = EnvMapOffset * (P - C) + R is not exact. Failures: glossy normal perturbation can move the reflected camera outside the box; distortion grows with the angle between the reflection plane normal and the perturbed normal (correct only for normals perpendicular to the plane); simpler proxy = less accurate; negative distances when the start point is outside the box; seams between objects, popping when the K nearest cubemaps change, blended cubemaps add parallax error. Sizes: specular 64^2 or 128^2 per face, mirrors 256^2-512^2, irradiance 8^2-16^2. No test scene in the post.
- McGuire & Mara 2014 (JCGT), "Efficient GPU Screen-Space Ray Tracing" [mem, page body empty when fetched https://jcgt.org/published/0003/04/04/]: SSR fails off screen, behind visible surfaces (needs a thickness guess), and for anything behind the camera; needs a fallback and edge fade.

### Room: reflection box [inf]

| Item | Value |
|---|---|
| Room | 6 x 4 x 3 m; walls checker 0.5 m squares, rho 0.2 / 0.8; one wall with vertical coloured stripes every 0.5 m. |
| Floor | Centre 2 x 2 m mirror (F0 1, roughness 0); strips of the same floor at roughness 0.1, 0.2, 0.4, 0.6. |
| Reflection box | Exactly the room's walls; capture point off-centre at (1.5, 1.5, 1.2) m from one corner. |
| Objects | Coloured pillars 0.3 m, one taller than the screen top; a 1 cm pole; an object behind the camera. |
| Captures | (a) SSR off, local box on; (b) SSR on; (c) SSR on, camera tilted so pillars leave the top of the screen; (d) planar-mirror reference if the engine can render a mirrored camera, else Cycles. |
| Expected | (a) At the wall-floor edge, each reflected stripe meets its real stripe (offset 0 px); without parallax correction the offset grows with distance from the capture point. (b) Inside the screen, mirror region = planar reference. (c) Reflection of the part off screen comes from the box with no hard seam. Roughness strips: reflected bar widens monotonically with roughness. |
| Measure | Stripe offsets along the wall-floor line; mean abs diff vs planar reference in the mirror region; luma gradient across the SSR-to-cubemap transition (max step); continuity of the pole's reflection (gaps count). |

---

## 9. Area lights, emissive surfaces, LTC

### What sources do

- Heitz, Dupuy, Hill, Neubelt 2016, LTC [src https://eheitzresearch.wordpress.com/415-2/]: an LTC is a clamped cosine under a 3x3 linear transform; integrating it over a polygon equals integrating the clamped cosine over the inverse-transformed polygon, which has a closed form. The GGX fit "is not perfect". Demo and WebGL sandbox: blog.selfshadow.com/publications/ltc/ltc_demo.zip, blog.selfshadow.com/sandbox/ltc.html. The demo includes a Monte Carlo ground-truth mode [mem].
- Veach & Guibas 1995 MIS scene, as rebuilt in Cornell CS667 `plates.py` [src https://www.cs.cornell.edu/courses/cs667/2007fa/asgn/hw4/plates.py]: four sphere lights radii 0.0333, 0.1, 0.3, 0.9 at x = -3.75, -1.25, 1.25, 3.75 (spacing 2.5), y = z = 0; radiance 1/r^2 (about 902, 100, 11.1, 1.23), so equal power; extra light radius 0.5 at (10, 10, 4), radiance 800. Plates 8 x 1 (half-length 4, half-width 0.5) along an ellipse, microfacet alpha 0.005, 0.02, 0.05, 0.1 (GGX roughness about 0.071, 0.141, 0.224, 0.316 if alpha maps 1:1 [inf]). Camera eye (0, 2, 15), target (0, -2, 2.5), up y, vertical FOV 28 deg, 360 x 240.
- Howell's catalogue of configuration factors (B-3 parallel rectangle, B-43 sphere) [src index https://thermalradiation.net/sectionb/B-43.html].

### Closed forms [inf, MC-checked]

Irradiance E = pi * Le * F for a Lambertian emitter of radiance Le; outgoing L = rho * E / pi = rho * Le * F.

| Emitter | F at a floor point facing it | Check |
|---|---|---|
| Disc radius R, point on the axis at h | R^2 / (h^2 + R^2) | R 0.4, h 0.8: 0.200 (MC 0.2005) |
| Rectangle a x b centred above at h | (2/pi) [X/sqrt(1+X^2) atan(Y/sqrt(1+X^2)) + Y/sqrt(1+Y^2) atan(X/sqrt(1+Y^2))], X = a/(2h), Y = b/(2h) | 1 x 0.5 at 0.8: 0.1895 (MC 0.1906) |
| Sphere radius r, centre at distance d, fully above horizon | cos(theta) * (r/d)^2 | same as a point light of I = pi r^2 Le |
| General polygon | Lambert's formula: F = (1/2pi) * sum_i acos(v_i . v_i+1) * (n . normalize(v_i x v_i+1)), v_i unit vectors to vertices [mem, standard] | exact reference for LTC's diffuse case |

### Room: analytic area lights [inf]

| Item | Value |
|---|---|
| Space | Dark void, floor 4 x 4 m rho 0.5, F0 0, GI off. |
| Emitters | Disc R 0.5 m at h 1 m, Le 1000 cd/m^2 -> floor below centre L = 0.5 * 1000 * 0.2 = 100 cd/m^2. Rect 1 x 0.5 m at 0.8 m -> L = 94.8. Sphere light r 0.1 at d 1 m -> L = 0.5 * Le * 0.01. One emitter per bay, bays separated by black walls. Also a 45-deg tilted rect, to test horizon clipping when part of the emitter goes below the point's horizon. |
| Glossy part | Veach plates: four plates 4 x 0.5 m, GGX roughness 0.07 / 0.14 / 0.22 / 0.32, metal F0 1; four sphere lights radius 0.033 / 0.1 / 0.3 / 0.9 m, radiance 1/r^2 relative (equal power). Camera as plates.py scaled to metres. |
| Expected | Diffuse bays: closed form at the marker under each emitter and along a line (use the general polygon formula for off-axis points). Plates: where the lobe is wider than the light, the four highlights on a plate have equal integrated energy; on the smoothest plate each highlight is an image of its sphere with peak ratio 902 : 100 : 11.1 : 1.23. Exact numbers vs Cycles. |
| Measure | Region means at markers; per highlight, summed luma over a blob mask (energy) and peak. |

---

## 10. Tone mapping and colour

### What sources do

Khronos PBR Neutral [src https://github.com/KhronosGroup/ToneMapping/blob/main/PBR_Neutral/README.md, https://modelviewer.dev/examples/tone-mapping]:

- Constants: F90 = 0.04, Ks = 0.8 - F90 = 0.76 (compression start), Kd = 0.15 (desaturation speed).
- Algorithm: x = min(R,G,B); f = x - x^2/(4*0.04) if x <= 0.08 else 0.04; p = max(R,G,B) - f; pn = 1 - (1-Ks)^2/(p + 1 - 2Ks); g = 1/(Kd*(p - pn) + 1); if p <= Ks: out = in - f; else out = (in - f) * (pn/p) * g + pn * (1 - g).
- Guarantees: for channels in 0.08-0.8 output = input - 0.04, so a shiny dielectric facing the camera under unit white light reproduces its base colour exactly; changes only in the plane of the colour and [1,1,1] (no hue shift); continuous derivatives; analytically invertible.
- Numbers: linear 0.8 = sRGB 231, so base colours below 231 are reproduced under even white light; highlight compression maps 255 to 243; avoiding tone mapping by lowering exposure would need more than 50x.
- Test models: six spheres (white and yellow; shiny metal, shiny plastic, matte plastic); Macbeth model with a matte, a shiny dielectric and an unlit reference sphere per patch. Linear/clamped shows "extreme hue skews" of highlights; ACES makes canary yellow, bright greens and blues unreachable.

ACES in engines is usually a fitted curve (Narkowicz 2015 or the Hill fit of the RRT+ODT) [mem]; the engine's formula is the reference for a formula-match check.

### Room: tone-map chart [inf]

| Item | Value |
|---|---|
| Hue x exposure matrix | Unlit emissive tiles 0.2 m: 12 hues (HSV hue steps 30 deg) at S = 1 and S = 0.5, plus grey; 12 exposures, radiance 2^k * 0.18, k = -4 ... +7. Unlit, so pre-tone-map values are known exactly. |
| Ramps | Emissive strip 0-1 linear over 1024 px; dark strip 0-0.05; one per tone mapper. |
| Saturated lights | Pure red (1,0,0) spot and pure blue (0,0,1) point light on white walls, intensities 1x, 4x, 16x, 64x. |
| Base-colour check | The calibration wall (section 3) under uniform white env 1 through PBR Neutral. |
| Expected | Formula match: every tile's output = script's own implementation of the active curve (PBR Neutral above; ACES fit) within 1 code. Monotonic output luminance per hue as k rises. PBR Neutral: hue angle constant until white; tiles with p = max(c) - f <= 0.76 come out as c - f (f = 0.04 when min(c) > 0.08). Base colour on the calibration wall: shiny dielectric patch centre = base colour. Ramps: no step larger than 1 code; with dithering, a 16-px box-filtered profile within 0.5 code of the ideal ramp. Saturated lights: output hue stays within a set angle of the source hue as intensity rises (the hue skew is the measured number). |
| Measure | Tile means; hue in a perceptual space (Oklab or CIELAB) per tile; distinct-code count and max step on ramps; counts of clipped (255) pixels. |

---

## 11. Other validation material in common use

| Source | What it offers | Tag |
|---|---|---|
| Khronos Render Fidelity | Real-time renderers vs path tracers; slider and difference views; test models: Triangle, Box Textured, Normal-Tangent and Mirror Test, Orientation Test, Texture Coordinate/Settings/Linear Interpolation Tests, Vertex Color, MultiUV, Negative Scale, Compare* set (Base Color, Metallic, Roughness, Normal, AO, Alpha Coverage), Anisotropy Disc/Rotation/Strength, Clearcoat Test, SheenTestGrid, Specular Test, Iridescence spheres, IORTestGrid, Transmission/Roughness/Order/Thinwall tests, Attenuation Test, Dispersion Test, DiffuseTransmissionTest, Emissive Strength Test, Unlit Test, Directional Light, Point Light Intensity Test, Lamp with Punctual Lights, PlaysetLightTest | [src https://github.khronos.org/glTF-Render-Fidelity/] |
| Unity Material Validator (built-in pipeline) | Albedo luminance ranges from Unity material charts: non-metal sRGB 50-243, metal 186-255; red = too dark, blue = too bright, yellow = metal with non-zero albedo ("Check Pure Metals") | [snip https://docs.unity3d.com/Manual/MaterialValidator.html] |
| Filament debug view | Luminance stops: v = log2(luminance / 0.18), 16-colour palette indexed by clamp(v + 5, 0, 15); cyan = middle grey, blue 1 stop darker, green 1 stop brighter | [src Filament.md.html] |
| Unreal | Physical units page (above); `HDR (Eye Adaptation)` visualiser; SM_ColorCalibrator / T_ColorGrid | [src / snip] |
| Unity HDRP Look Dev | Image-based lighting tool to view assets under several lighting conditions (details on the SRP Core page, not read) | [src minimal] |
| Brugger et al. 2020, "Test Scene Design for Physically Based Rendering" | 20 offline scenes tagged by effect (specular and glossy refraction, reflection, caustics, soft shadows, colour bleeding, media, complex geometry, SSS); reference PSSMLT 1024 spp; equal-time comparison, judged visually; states it is not about analytic correctness, unlike Szirmay-Kalos | [src https://arxiv.org/html/2008.11657v2] |
| McGuire Computer Graphics Archive | Cornell box variants (Original, Sphere, Glossy, Mirror, Water, Empty-*), Sponza, Breakfast Room, San Miguel, Bistro | [mem https://casual-effects.com/data/] |
| Mitsuba / pbrt scene sets | Material preview ("matpreview") shader-ball scene; Bitterli's rendering resources (Cornell box, Veach MIS, Veach bidir) | [mem] |
| Ramamoorthi & Hanrahan 2001 | 9 SH coefficients, average irradiance error 1 % | [src] |

Material-extension checks worth copying from the glTF set into the engine [inf]:

| Feature | Check |
|---|---|
| Clear coat | coat factor 0 must equal no-coat bit for bit; under furnace, coat adds about 0.04 at the centre and attenuates the base by (1 - Fc) |
| Anisotropy | anisotropy 0 equals isotropic bit for bit; highlight principal axis (second image moments of the highlight blob) follows the tangent direction; rotating the direction by 90 deg rotates the axis by 90 deg |
| Glass slab (n = 1.5, no absorption) | normal-incidence R0 = 0.04; two surfaces with inter-reflection: T = (1 - R)/(1 + R) = 0.923, R = 2R0/(1 + R0) = 0.077. A pane in front of an emissive panel Le shows 0.923 Le through it |
| Normal map convention | NormalTangentMirrorTest idea: a mirrored-UV patch lit from the left must show lit bumps on the same side in both halves |
| Albedo range | debug view flags pixels outside Filament / Unity ranges; the whole level should pass |

---

## 12. Recommended new rooms

| Room | Purpose | Measurable check |
|---|---|---|
| Calibration wall | Light units, exposure, colour pipeline | ColorChecker + grey card, directional E = pi lux, exposure 1, linear tone map: each patch = published sRGB code (+-2), lit patch = unlit twin; sun 100,000 lx at EV100 15 puts the 18 % card at 0.146 |
| Inverse-square ruler | Point and spot falloff | Floor L(x)/L(0) = (1 + x^2/h^2)^-1.5 (0.354 at x = h, 0.089 at 2h); cards at 1/2/4 m in ratio 1 : 0.25 : 0.0625 |
| Analytic area lights | Disc/rect/sphere emitters, LTC, emissive panels | Floor under disc R 0.5 at 1 m, Le 1000, rho 0.5 = 100 cd/m^2; rect and polygon form factors; Veach plates equal-power highlight energies |
| BRDF bench | D, G, F normalisation and IBL | GGX peak F0 E / (4 pi alpha^2) (ratio (r2/r1)^4 between spheres); Lambert cos profile; horizon-split sky gives rho L (1+z)/2 exactly for SH L2 |
| Furnace rows (extend existing) | Multi-scattering, layered materials | F0 = 1 metals roughness 0-1: sphere/background = 1.00 +-0.02; white dielectric never > 1 |
| GI furnace enclosure | Lightmap and probe energy, bounce count | Closed box, all faces Le with albedo rho: L = Le/(1 - rho) (2x at 0.5, 5x at 0.8), zero variance; N-bounce partial sums identify the bounce count |
| Cornell box 1:1 | Colour bleeding vs reference | Published geometry and camera; ceiling (indirect only) / floor ratio and red-tint regions vs Cycles |
| AO lab | GTAO accuracy and artefacts | Sphere on floor V = 1 - (r/sqrt(s^2+r^2))^3 (0.646 at s = r); wall V(x/R) (0.5 at the foot); corner 0.25; no halo ring behind a 1 cm pole |
| Shadow lab additions | Acne, peter panning, penumbra, cascades, stability | Lit plates uniform (CV < 0.5 %) at all incidences; zero lit gap at contact; penumbra 0.0093 d; no width jump at splits; whole-pixel top-down pan gives zero aligned diff |
| Specular aliasing room | Normal-map and geometric specular AA, temporal stability | Flicker energy of region mean luma over 120 frames; sparkle count; region mean within a few % of a 4x supersampled reference; highlight mean constant at 2/8/32 m |
| Reflection box | Parallax-corrected boxes and SSR limits | Reflected stripes meet real stripes at the wall-floor edge (0 px); SSR matches planar reference on screen; no seam where SSR hands over to the box |
| Tone-map chart | Curves, hue, banding | Emissive hue x EV tiles match the script's own curve within 1 code; PBR Neutral identity below 0.76; monotonic per hue; ramps max step 1 code |
| Material-extension lineup | Clear coat, sheen, anisotropy, glass | Off-state equals base material bit for bit; glass pane passes 0.923 and reflects 0.077; anisotropy axis follows tangent |

---

## Sources (read or snippet this session)

- Filament PBR doc: https://google.github.io/filament/Filament.md.html
- Filament materials doc: https://google.github.io/filament/Materials.md.html
- Self Shadow, Multi-faceted part 1: https://blog.selfshadow.com/2018/05/13/multi-faceted-part-1/
- Turquin 2019 (snippet): https://blog.selfshadow.com/publications/turquin/ms_comp_final.pdf
- Kulla & Conty 2017 slides (snippet): https://blog.selfshadow.com/publications/s2017-shading-course/imageworks/s2017_pbs_imageworks_slides.pdf
- Khronos PBR Neutral: https://github.com/KhronosGroup/ToneMapping/blob/main/PBR_Neutral/README.md
- Model-viewer tone-mapping write-up: https://modelviewer.dev/examples/tone-mapping
- glTF Render Fidelity: https://github.khronos.org/glTF-Render-Fidelity/ and https://github.com/KhronosGroup/glTF-Render-Fidelity
- glTF PointLightIntensityTest: https://github.com/KhronosGroup/glTF-Sample-Assets/tree/main/Models/PointLightIntensityTest
- glTF EnvironmentTest: https://github.com/KhronosGroup/glTF-Sample-Assets/tree/main/Models/EnvironmentTest
- Cornell box data (Bowers mirror): https://bowers.cornell.edu/computer-graphics/data
- ColorChecker: https://en.wikipedia.org/wiki/ColorChecker
- Unity HDRP physical light units: https://docs.unity3d.com/Packages/com.unity.render-pipelines.high-definition@17.0/manual/Physical-Light-Units.html
- Unity HDRP geometric specular AA: https://docs.unity3d.com/Packages/com.unity.render-pipelines.high-definition@16.0/manual/Geometric-Specular-Anti-Aliasing.html
- Unity material validator (snippet): https://docs.unity3d.com/Manual/MaterialValidator.html
- Unity SRP Core CommonLighting.hlsl: https://raw.githubusercontent.com/Unity-Technologies/Graphics/master/Packages/com.unity.render-pipelines.core/ShaderLibrary/CommonLighting.hlsl
- Unreal physical lighting units: https://dev.epicgames.com/documentation/en-us/unreal-engine/using-physical-lighting-units-in-unreal-engine
- Microsoft shadow depth maps: https://learn.microsoft.com/en-us/windows/win32/dxtecharts/common-techniques-to-improve-shadow-depth-maps
- XeGTAO: https://github.com/GameTechDev/XeGTAO
- GTAO paper landing page: https://research.activision.com/publications/archives/practical-real-time-strategies-for-accurate-indirect-occlusion
- Kaplanyan et al. 2016: https://research.nvidia.com/publication/2016-06_filtering-distributions-normals-shading-antialiasing
- Lagarde parallax-corrected cubemaps: https://seblagarde.wordpress.com/2012/09/29/image-based-lighting-approaches-and-parallax-corrected-cubemap/
- Frostbite 2014 notes (post and TOC): https://seblagarde.wordpress.com/2015/07/14/siggraph-2014-moving-frostbite-to-physically-based-rendering/
- LTC: https://eheitzresearch.wordpress.com/415-2/
- Veach MIS plates script: https://www.cs.cornell.edu/courses/cs667/2007fa/asgn/hw4/plates.py
- Disney BRDF Explorer: https://github.com/wdas/brdf
- Configuration factor catalogue: https://thermalradiation.net/sectionb/B-43.html
- Szirmay-Kalos et al. 2001 (record): https://dspace5.zcu.cz/handle/11025/15757?mode=full
- Brugger et al. 2020: https://arxiv.org/html/2008.11657v2
- Ramamoorthi & Hanrahan 2001: https://cseweb.ucsd.edu/~ravir/papers/envmap/index.html
