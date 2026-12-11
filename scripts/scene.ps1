# Looks at fixed views of the level without anybody at the keyboard: for each view, the frame
# time and what the picture measures (mean brightness, dark and burnt-out share), and a PNG.
# The window opens on the second monitor (main.cpp does that for scripted runs).
#   scripts\scene.ps1                      # every view
#   scripts\scene.ps1 -Only apartment      # views whose name matches
#   scripts\scene.ps1 -Out C:\dev\_build\gta-loco\cap\after -Scale 2
param(
    [string]$Only = "",
    [string]$Out = "C:\dev\_build\gta-loco\cap\scenes",
    [string]$Scale = "2",
    [string]$Seconds = "4",
    [switch]$NoNightVision,   # the night as it is lit, without the goggles
    [string]$Next = "",       # a second picture this many seconds after the first, <view>_next.png (what flickers)
    [string]$Config = "RelWithDebInfo",
    [string]$BuildDir = "C:\dev\_build\gta-loco"
)
# name = marker ; eye x,y,z ; target x,y,z (metres from the marker's place: see the origins below)
# [; level (LOCO_LEVEL) when it is not the test level's]
$apartment = @(-140.0, 30.0, 0.0)
$yard      = @(-320.0, 0.0, -80.0)
$gym       = @(0.0, 0.0, 0.0)
$lab       = @(-140.0, 0.0, -300.0)   # the validation lab (Level.cpp, AddPbrLab)
$furnace   = @(-140.0, 0.0, -240.0)
$bake      = @(-140.0, 0.0, -340.0)   # the bake's test rooms (Level.cpp, AddBakeLab)
$labrow    = @(-140.0, 0.0, -200.0)   # the lab's rooms with a known answer (Level.cpp, AddLabAo..., docs/lab_pbr.md)
$water     = @(0.0, 0.0, 0.0)         # the water lab (LOCO_LEVEL=water, WaterLab.cpp)
$gi        = @(0.0, 0.0, 0.0)         # the torch's lab (LOCO_LEVEL=gi, GiLab.cpp)
$clusters  = @(0.0, 0.0, 0.0)         # the cluster geometry's lab (LOCO_LEVEL=clusters, ClusterLab.cpp)
$crowd     = @(0.0, 0.0, 0.0)         # the crowd's lab (LOCO_LEVEL=crowd, CrowdLab.cpp; LOCO_CROWD figures)
$views = [ordered]@{
    "gym_spawn"          = @("",            $gym,       @(-6.0, 2.2, -5.0),  @(4.0, 1.0, 8.0))
    "apartment_kitchen"  = @("apartment",   $apartment, @(4.3, 1.6, 4.5),    @(0.6, 1.0, 2.6))
    "apartment_living"   = @("apartment",   $apartment, @(1.2, 1.6, 4.9),    @(6.6, 0.8, 5.0))
    "apartment_dining"   = @("apartment",   $apartment, @(3.1, 1.6, 3.95),   @(5.4, 0.9, 1.2))
    "apartment_hall"     = @("apartment",   $apartment, @(6.3, 1.6, 1.2),    @(6.3, 1.0, -3.6))
    "apartment_window"   = @("apartment",   $apartment, @(5.9, 1.6, 0.9),    @(2.6, 1.1, 8.0))
    "yard_pipe"          = @("night_yard",  $yard,      @(0.4, 1.2, -2.6),   @(0.0, 0.7, 6.0))
    "yard_containers"    = @("night_yard_out", $yard,   @(2.5, 1.7, 13.6),   @(-8.0, 1.6, 26.0))
    "yard_hangar"        = @("night_hangar", $yard,     @(-4.0, 1.7, 30.0),  @(1.0, 2.5, 44.0))
    # The torch (LOCO_FLASHLIGHT=1) seen as it is played: the game's own camera behind the player.
    "torch_pipe"         = @("night_yard",  $yard,      @(0.0, 0.0, 0.0),    @(0.0, 0.0, 0.0))
    "torch_yard"         = @("night_yard_out", $yard,   @(0.0, 0.0, 0.0),    @(0.0, 0.0, 0.0))
    "torch_hangar"       = @("night_hangar", $yard,     @(0.0, 0.0, 0.0),    @(0.0, 0.0, 0.0))
    "lab_spheres"        = @("pbr_spheres",  $lab,      @(2.7, 1.55, -2.5),  @(2.7, 0.85, 0.2))
    "lab_cornell"        = @("pbr_cornell",  $lab,      @(12.0, 2.0, -1.88), @(12.0, 1.9, 2.0))
    "lab_cornell_ball"   = @("pbr_cornell",  $lab,      @(11.9, 1.85, -1.0), @(13.0, 1.55, -0.3))
    "lab_emissive"       = @("pbr_emissive", $lab,      @(23.0, 1.6, -1.88), @(23.0, 1.3, 2.0))
    "lab_materials"      = @("pbr_materials", $lab,     @(36.5, 1.45, -2.4), @(36.5, 1.35, 1.0))
    "lab_shadows"        = @("pbr_shadows",  $lab,      @(50.0, 2.4, -5.5),  @(50.4, 0.8, 0.4))
    "lab_marks"          = @("pbr_shadows",  $lab,      @(50.3, 1.0, -3.6),  @(50.3, 0.0, -2.1))
    "lab_player"         = @("pbr_shadows",  $lab,      @(51.6, 1.35, -5.6), @(50.0, 1.05, -4.5))
    "lab_spin"           = @("pbr_shadows",  $lab,      @(0.0, 0.0, 0.0),    @(0.0, 0.0, 0.0))   # the player's own camera (for LOCO_SPIN: it swings)
    "gym_player"         = @("",            $gym,       @(0.3, 0.45, -3.4),  @(0.0, 2.1, 0.6))    # from low behind the player at the spawn, against the sky
    "gym_track"          = @("track",       $gym,       @(0.0, 0.0, 0.0),    @(0.0, 0.0, 0.0))   # behind the player on the running track
    "gym_walk"           = @("",            $gym,       @(0.0, 0.0, 0.0),    @(0.0, 0.0, 0.0))   # the game's own camera at the spawn (with LOCO_WALK_AT: walking away)
    "sky_horizon"        = @("",            $gym,       @(0.0, 1.7, 0.0),    @(0.0, 12.3, -100.0), "scene:maps/test/scene.json")  # the edited map's sky layer from eye height, 6 degrees up, down to the horizon
    "sea_sky"            = @("water_beach",     $water,  @(0.0, 2.0, 46.0),   @(0.0, 12.0, 146.0),  "water")  # the open sea's sky from just over the water, 6 degrees up: the clouds' undersides to the horizon
    "lab_furnace"        = @("pbr_furnace",  $furnace,  @(0.0, 4.9, -4.6),   @(0.0, 4.9, 0.0))
    # The occlusion room: a ball on the floor, a wall, an inside corner, a far wall behind a box and a pole.
    "ao_ball"            = @("lab_ao",         $labrow, @(0.0, 0.9, 1.2),    @(0.0, 0.0, 0.0))
    "ao_wall"            = @("lab_ao",         $labrow, @(6.0, 1.1, 1.9),    @(6.0, 0.35, 0.0))
    "ao_corner"          = @("lab_ao",         $labrow, @(10.4, 1.2, 1.8),   @(11.6, 0.3, 0.2))
    "ao_halo"            = @("lab_ao",         $labrow, @(18.0, 1.0, 3.0),   @(18.0, 0.7, -2.0))   # (the eye AddLabAo puts the halo readings by)
    # The calibration boards: a ColorChecker under the sun alone, and one under an even sky alone.
    "calib_sun"          = @("lab_calib_sun",  $labrow, @(40.0, 1.75, 0.75), @(40.0, 0.8, -0.05))
    "calib_sky"          = @("lab_calib_sky",  $labrow, @(40.0, 1.75, 20.75), @(40.0, 0.8, 19.95))
    # The lamp ruler: the strip under the lamp, and the cards behind it facing it.
    "lamp_floor"         = @("lab_lamp",       $labrow, @(84.0, 4.5, 4.5),   @(84.0, 0.0, 0.0))
    "lamp_cards"         = @("lab_lamp",       $labrow, @(80.6, 1.6, 2.6),   @(77.5, 1.0, 0.0))
    # The torch room (AddLabGi): the same room from two eyes, the dark chamber behind its thin wall, and the player in it.
    # The torch's lab (LOCO_LEVEL=gi, GiLab.cpp, render_checks torch_gi): world coordinates. The colour
    # room (x 0), the wall alone (x 30), the tunnel (x 60), the room in rough concrete (x 90), the
    # shadow room (x 150, render_checks torch_ref).
    "gi_room_a"          = @("gi_color",       $gi, @(1.8, 2.6, -1.0),   @(-1.0, 0.0, -0.2),  "gi")
    "gi_room_b"          = @("gi_color",       $gi, @(-1.9, 2.7, -1.9),  @(0.6, 0.0, 0.3),    "gi")
    "gi_leak"            = @("gi_color",       $gi, @(4.6, 1.6, -1.6),   @(2.6, 0.6, 0.6),    "gi")
    "gi_player"          = @("gi_color_in",    $gi, @(0.1, 1.3, -1.85),  @(-1.3, 0.9, -1.0),  "gi")
    "gi_spin"            = @("gi_color_in",    $gi, @(0.0, 0.0, 0.0),    @(0.0, 0.0, 0.0),    "gi")   # the player's own camera (for LOCO_SPIN)
    "gi_wall_a"          = @("gi_wall",        $gi, @(32.3, 2.5, -0.3),  @(29.5, 1.0, -2.5),  "gi")
    "gi_wall_b"          = @("gi_wall",        $gi, @(27.7, 2.5, -0.3),  @(30.5, 1.0, -2.5),  "gi")
    "gi_tunnel_back"     = @("gi_tunnel",      $gi, @(60.6, 1.9, 0.3),   @(59.8, 1.0, 8.0),   "gi")
    "gi_tunnel_end"      = @("gi_tunnel",      $gi, @(59.4, 1.9, 13.7),  @(60.2, 1.0, 3.0),   "gi")
    "gi_tunnel_branch"   = @("gi_tunnel",      $gi, @(62.4, 2.2, 6.2),   @(63.4, 0.6, 9.0) ,  "gi")
    "gi_tunnel_spin"     = @("gi_tunnel_in",   $gi, @(0.0, 0.0, 0.0),    @(0.0, 0.0, 0.0),    "gi")   # the player's own camera (for LOCO_SPIN)
    "gi_tex_a"           = @("gi_textured",    $gi, @(91.8, 2.6, -1.0),  @(89.0, 0.0, -0.2),  "gi")
    "gi_tex_b"           = @("gi_textured",    $gi, @(88.1, 2.7, -1.9),  @(90.6, 0.0, 0.3),   "gi")
    "gi_cubes_a"         = @("gi_cubes",       $gi, @(118.0, 2.2, -2.4), @(120.6, 0.7, 2.6),  "gi")
    # The shadow room (x 150): the pillar and the floor and wall behind it, the player out on the
    # pad; the player standing at gi_shadow_in and the floor and wall behind.
    "gi_shadow_a"        = @("gi_shadow",      $gi, @(150.2, 2.6, 0.9),  @(152.2, 0.4, -1.4), "gi")
    "gi_shadow_b"        = @("gi_shadow_in",   $gi, @(150.2, 2.6, -0.9), @(152.2, 0.4, 1.4),  "gi")
    "bake_noise"         = @("bake_noise",     $bake,   @(0.45, 2.5, -1.55),  @(3.0, 0.9, 1.4))
    "bake_dark"          = @("bake_dark",      $bake,   @(7.45, 2.5, -1.55),  @(10.0, 0.9, 1.4))
    "bake_window"        = @("bake_window",    $bake,   @(14.45, 2.5, -1.55), @(17.0, 0.9, 1.4))
    "bake_partition_lit" = @("bake_partition_lit", $bake, @(21.45, 2.5, -1.55), @(22.6, 0.9, 1.4))
    "bake_partition"     = @("bake_partition", $bake,   @(23.45, 2.5, -1.55), @(24.6, 0.9, 1.4))
    "bake_lamps"         = @("bake_lamps",     $bake,   @(28.45, 2.5, -1.55), @(31.0, 0.9, 1.4))
    "bake_ladder"        = @("bake_ladder",    $bake,   @(35.45, 2.5, -1.55), @(38.0, 1.2, 1.8))
    "bake_mirror"        = @("bake_mirror",    $bake,   @(42.45, 2.2, -1.55), @(45.0, 0.5, 1.4))
    # The water lab: the beach going down from ankle deep to 4.5 m, and the 11 m pit from its edge.
    "water_slope"        = @("water_beach",     $water,  @(0.0, 3.2, -23.0),  @(0.0, -2.5, -4.0),  "water")
    "water_pit"          = @("water_beach",     $water,  @(-20.0, 5.0, 19.0), @(-20.0, -7.0, 31.0), "water")
    # The water lab's ground (its layered material): dry sand, wet sand, the water's edge, the sand under it.
    "ground_shore"       = @("water_beach",     $water,  @(5.0, 2.2, -36.0),  @(0.0, -0.3, -24.0),  "water")
    # ... and the east bank from above, where sand, rock on its slope and grass on its top meet.
    "ground_bank"        = @("water_beach",     $water,  @(34.0, 9.0, -36.0), @(44.0, 0.0, -24.0),  "water")
    # ... and the top of the beach from above, flat: sand turning to grass by height alone (no crease, no water).
    "ground_top"         = @("water_beach",     $water,  @(6.0, 8.0, -36.0),  @(6.0, 0.6, -45.0),   "water")
    "sea_crate"          = @("water_beach",     $water,  @(-6.0, 2.6, 27.0),  @(-6.0, 0.2, 34.0),   "water")
    "sea_open"           = @("water_beach",     $water,  @(0.0, 14.0, 46.0),  @(0.0, 0.0, 112.0),   "water")
    # The archipelago's ground, from the game's own camera behind the player: the big island's forest, a beach.
    "islands_forest"     = @("ilhas_mata",     $gym,    @(0.0, 0.0, 0.0),    @(0.0, 0.0, 0.0),    "islands")
    "islands_beach"      = @("ilhas_praia",    $gym,    @(0.0, 0.0, 0.0),    @(0.0, 0.0, 0.0),    "islands")
    # The forest (LOCO_LEVEL=forest, ForestLevel.cpp), from the game's camera behind the player at
    # each of its places: the start, the puddle on the trail, the clearing and its tree, the fallen
    # trunk, the pool among the rocks, the climb to the boulders, the crest over the valley.
    "forest_spawn"       = @("spawn",              $gym, @(0.0, 0.0, 0.0), @(0.0, 0.0, 0.0), "forest")
    "forest_puddle"      = @("floresta_poca",      $gym, @(0.0, 0.0, 0.0), @(0.0, 0.0, 0.0), "forest")
    "forest_puddle_small" = @("floresta_poca_pequena", $gym, @(0.0, 0.0, 0.0), @(0.0, 0.0, 0.0), "forest")
    "forest_clearing"    = @("floresta_clareira",  $gym, @(0.0, 0.0, 0.0), @(0.0, 0.0, 0.0), "forest")
    "forest_trunk"       = @("floresta_tronco",    $gym, @(0.0, 0.0, 0.0), @(0.0, 0.0, 0.0), "forest")
    "forest_rocks"       = @("floresta_rochas",    $gym, @(0.0, 0.0, 0.0), @(0.0, 0.0, 0.0), "forest")
    "forest_gate"        = @("floresta_portao",    $gym, @(0.0, 0.0, 0.0), @(0.0, 0.0, 0.0), "forest")
    "forest_exit"        = @("floresta_saida",     $gym, @(0.0, 0.0, 0.0), @(0.0, 0.0, 0.0), "forest")
    # ... the floor close, down the trail to its puddle (the blends: trail, leaves, mud, the wet rim).
    "forest_ground"      = @("floresta_poca",      $gym, @(-3.6, 2.6, -17.0), @(-6.4, 0.0, -12.0), "forest")
    # ... and from above, the whole wood (its layout, the trail, the canopy's cover).
    "forest_above"       = @("spawn",              $gym, @(1.0, 62.0, 2.0), @(0.0, 0.0, 26.0), "forest")
    # The city's shop fronts under their awnings (LOCO_LEVEL=city): the world volume's light, render_checks world_gi.
    "city_awnings"       = @("spawn",              $gym, @(-3.2, 1.7, 21.0), @(-7.6, 1.4, 2.0), "city")
    # Down the city's middle street, its far end some 120 m off (what the sun's last cascade covers).
    "city_street_long"   = @("spawn",              $gym, @(3.0, 1.7, 58.0), @(3.0, 1.0, -60.0), "city")
    # The cluster geometry's lab (LOCO_LEVEL=clusters, render_checks cluster_*): its row of rocks
    # and logs close by, and its field of them out to 400 m.
    "clusters_near"      = @("spawn",              $clusters, @(0.0, 1.7, 2.0), @(0.0, 0.8, 12.0), "clusters")
    "clusters_field"     = @("spawn",              $clusters, @(0.0, 4.0, 16.0), @(0.0, 1.0, 140.0), "clusters")
    # ... and from inside the boulder at x 40 (twice its size): the near plane cuts its clusters.
    "clusters_inside"    = @("spawn",              $clusters, @(40.0, 0.5, 0.0), @(40.0, 0.5, 12.0), "clusters")
    # The crowd's lab (LOCO_LEVEL=crowd): its first rows close, the whole of it from above.
    "crowd_close"        = @("spawn",              $crowd,    @(-1.0, 1.6, 1.5), @(1.0, 1.0, 8.0), "crowd")
    "crowd_wide"         = @("spawn",              $crowd,    @(0.0, 9.0, -6.0), @(0.0, 0.0, 22.0), "crowd")
}
$exe = "$BuildDir\$Config\loco_lab.exe"
$inv = [System.Globalization.CultureInfo]::InvariantCulture
New-Item -ItemType Directory -Force $Out | Out-Null
$vars = "LOCO_LEVEL", "LOCO_UI", "LOCO_HUD", "LOCO_TELEPORT", "LOCO_CAMERA", "LOCO_CAPTURE", "LOCO_CAPTURE_TIMES", "LOCO_CAPTURE_SCALE", "LOCO_QUIT_AT", "LOCO_NIGHT_VISION", "LOCO_STATS", "LOCO_VSYNC"
foreach ($name in $views.Keys) {
    if ($Only -and $name -notmatch $Only) { continue }
    $marker, $o, $eye, $at, $level = $views[$name]
    foreach ($v in $vars) { Remove-Item "env:$v" -ErrorAction SilentlyContinue }
    if ($level) { $env:LOCO_LEVEL = $level }
    $env:LOCO_UI = "0"
    $env:LOCO_HUD = "0"     # the picture alone: the crosshair's dot would read as a burnt-out pixel
    $env:LOCO_STATS = "1"
    if ($NoNightVision) { $env:LOCO_NIGHT_VISION = "0" }
    $env:LOCO_VSYNC = "0"   # the frame time is then what the frame costs, not the monitor's rate
    if ($marker) { $env:LOCO_TELEPORT = $marker }
    if ($eye[0] -ne 0 -or $eye[1] -ne 0 -or $eye[2] -ne 0) {
        $env:LOCO_CAMERA = [string]::Format($inv, "look:{0},{1},{2},{3},{4},{5}", ($o[0] + $eye[0]), ($o[1] + $eye[1]), ($o[2] + $eye[2]), ($o[0] + $at[0]), ($o[1] + $at[1]), ($o[2] + $at[2]))
    }
    $dir = Join-Path $Out "_$name"
    New-Item -ItemType Directory -Force $dir | Out-Null
    Get-ChildItem $dir -Filter *.png | Remove-Item -Force
    $env:LOCO_CAPTURE = "$dir\"
    $env:LOCO_CAPTURE_TIMES = [string]::Format($inv, "{0}", ([double]$Seconds - 0.5))
    if ($Next) { $env:LOCO_CAPTURE_TIMES += [string]::Format($inv, ",{0}", ([double]$Seconds - 0.5 + [double]$Next)) }
    $env:LOCO_CAPTURE_SCALE = $Scale
    $env:LOCO_QUIT_AT = $Seconds
    Push-Location "$BuildDir\run"
    try { $log = & $exe 2>&1 | ForEach-Object { "$_" } } finally { Pop-Location }
    $log | Set-Content (Join-Path $dir "log.txt")
    $frames = ($log | Where-Object { $_ -match '^## frames=' } | Select-Object -Last 1)
    $image  = ($log | Where-Object { $_ -match '^## image ' } | Select-Object -Last 1)
    $sun    = ($log | Where-Object { $_ -match '^## sun shadows gpu ' } | Select-Object -Last 1)
    $nature = ($log | Where-Object { $_ -match '^## nature: drawn' } | Select-Object -Last 1)
    $pngs = @(Get-ChildItem $dir -Filter *.png | Sort-Object Name)
    if ($pngs.Count -ge 1) { Copy-Item $pngs[0].FullName (Join-Path $Out "$name.png") -Force }
    if ($Next -and $pngs.Count -ge 2) { Copy-Item $pngs[1].FullName (Join-Path $Out "$name`_next.png") -Force }
    $ms = if ($frames -match 'avg_ms=([\d\.]+).*p99_ms=([\d\.]+)') { "avg {0} ms, p99 {1} ms" -f $Matches[1], $Matches[2] } else { "no frame line" }
    $im = if ($image -match 'luma_mean=([\d\.]+).*luma_std=([\d\.]+).*dark=([\d\.]+).*bright=([\d\.]+)') { "luma {0} +-{1}, dark {2}, burnt {3}" -f $Matches[1], $Matches[2], $Matches[3], $Matches[4] } else { "no image line" }
    # (The GPU's own time for the sun's shadow maps: the frame's time is a poor measure of one pass.)
    $sunMs = if ($sun -match 'avg_ms=([\d\.]+).*casters (\d+), left out (\d+), wide map (\d+)') { " | sun shadows gpu {0} ms, casters {1}, left out {2}, wide map {3}" -f $Matches[1], $Matches[2], $Matches[3], $Matches[4] } else { "" }
    if ($nature) { $sunMs += " | " + $nature.Substring(3) }
    "{0,-20} {1} | {2}{3}" -f $name, $ms, $im, $sunMs
    # (Which models cost the triangles, as the nature drawing sums them.)
    $heavy = ($log | Where-Object { $_ -match '^## nature: heaviest' } | Select-Object -Last 1)
    if ($heavy) { "    " + $heavy.Substring(3) }
    # (The ground cover, se::GroundCover: how many of its copies drawn, in how many draws.)
    $cover = ($log | Where-Object { $_ -match '^## nature: cover drawn' } | Select-Object -Last 1)
    if ($cover) { "    " + $cover.Substring(3) }
    # (Cluster geometry, se::ClusterRenderer: what the GPU chose, and what the CPU says it should have.)
    $clu = ($log | Where-Object { $_ -match '^## clusters: ' } | Select-Object -Last 1)
    if ($clu) { "    " + $clu.Substring(3) }
    # (Every static mesh as cluster geometry, se::AutoClusters: made, building, refused and why.)
    $auto = ($log | Where-Object { $_ -match '^## auto clusters: ' } | Select-Object -Last 1)
    if ($auto) { "    " + $auto.Substring(3) }
    # (The crowd's lab: how many figures, and what posing them costs the CPU.)
    $crowdLine = ($log | Where-Object { $_ -match '^## crowd: ' } | Select-Object -Last 1)
    if ($crowdLine) { "    " + $crowdLine.Substring(3) }
    $passes = ($log | Where-Object { $_ -match '^## passes gpu' } | Select-Object -Last 1)
    if ($passes) { "    " + $passes.Substring(3) }
    $vk = ($log | Where-Object { $_ -match '^## vk frame' } | Select-Object -Last 1)
    if ($vk) { "    " + $vk.Substring(3) }
    $draws = ($log | Where-Object { $_ -match '^## draws avg' } | Select-Object -Last 1)
    if ($draws) { "    " + $draws.Substring(3) }
    # The level's reading points in view (the lab's rooms): radiance before the post, occlusion; the sun.
    # ... and, with the torch's bounce on, its patches summed by the game at each reading ("## torch": light falling there).
    $log | Where-Object { $_ -match '^## (reading|sun|torch) ' } | ForEach-Object { "    " + $_.Substring(3) }
    # (Keys pressed by hand in the window while it ran: the picture is not the scripted one.)
    $log | Where-Object { $_ -match '^## input: ' } | ForEach-Object { "    " + $_.Substring(3) }
    # A shader that does not compile, a texture that does not load: said here, not left in the log.
    $log | Where-Object { $_ -match '\[error\]|\[critical\]|ERROR' -and $_ -notmatch 'GLFW library is not initialized' } | Select-Object -First 6 | ForEach-Object { "    $_" }
}
foreach ($v in $vars) { Remove-Item "env:$v" -ErrorAction SilentlyContinue }
