# Fills assets\sounds\<group>\<cue>\NN.wav from the two packs of recordings (Epic's Lyra sample and the
# foley pack of footsteps), taking only what sounds like the thing itself.
#
#   scripts\sounds.ps1                      from Documentos\animations\sounds and sounds_2
#   scripts\sounds.ps1 -From D:\somewhere   from another copy of the two folders
#
# What is taken, and what is left out (measured with a spectrum, not by ear: see the README):
#   - shots: the sfx_Weapon_* main layers and tails. They rise in 3 to 7 ms and are broad noise, as
#     a recorded shot is. Lyra's own "Punch" and "Sweetener" layers are left out: low synthetic
#     thumps and tones (four fifths of their energy under 250 Hz, in a handful of frequencies).
#   - steps: all from the foley pack (a sneaker on concrete: walk, run, sideways, backwards, scuff,
#     pivot, jump, land), none of Lyra's.
#   - impacts: plaster and its debris, glass and its debris, the body. Lyra's "EnemyKilled" and
#     "EnemyDestroyed" (kill confirmations) are left out.
#   - passing rounds: the sfx_AR_Whizbys set, by distance. Lyra's own "BulletIn/Out" are left out.
#   - blasts: the bang, the outdoor noise, the body; the distant noise for far off. The designed
#     "SFX" and "sizzle" layers are left out.
#   - nothing of music, interface, pickups or emotes.
# The files are other people's (Epic's content licence): they are not put in the repository.
param(
    [string]$From = "C:\Users\rapha\OneDrive\Documentos\animations",
    [string]$To = "$PSScriptRoot\..\assets\sounds"
)
$lyra  = Join-Path $From "sounds\Game\Audio"
$foley = Join-Path $From "sounds_2\Game\Audio\Foley\SoundWaves"
$feet  = Join-Path $foley "Sneaker\Concrete"
# cue folder, where from, which files (a pattern on the name without its number), how many at most
$take = @(
    @("passos\tenis_concreto\step_walk",      $feet, '^Foley_fs_1p_sneaker_concrete_walk$', 12),
    @("passos\tenis_concreto\step_run",       $feet, '^Foley_fs_1p_sneaker_concrete_run$', 12),
    @("passos\tenis_concreto\step_strafe",    $feet, '^Foley_fs_1p_sneaker_concrete_strafe$', 10),
    @("passos\tenis_concreto\step_back",      $feet, '^Foley_fs_1p_sneaker_concrete_walkBackwds$', 10),
    @("passos\tenis_concreto\step_run_back",  $feet, '^Foley_fs_1p_sneaker_concrete_runBackwds$', 10),
    @("passos\tenis_concreto\scuff",          $feet, '^Foley_fs_1p_sneaker_concrete_scuff$', 10),
    @("passos\tenis_concreto\pivot",          $feet, '^Foley_fs_1p_sneaker_concrete_scuffPivot$', 8),
    @("passos\tenis_concreto\jump",           $feet, '^Foley_fs_1p_sneaker_concrete_jump$', 8),
    @("passos\tenis_concreto\land",           $feet, '^Foley_fs_1p_sneaker_concrete_land$', 10),
    @("corpo\hand",           (Join-Path $foley "Hand\Concrete"), '^Foley_hs_1p_barehand_concrete_plant$', 8),
    @("corpo\body_fall",      (Join-Path $foley "Body"), '^Foley_bs_1p_body_concrete_tumble$', 9),
    @("corpo\cloth",          (Join-Path $lyra "Sounds\Movement"), '^Movement_Foley-Step$', 9),
    @("armas\lyra\shot_pistol",    (Join-Path $lyra "SoundWaves\Weapons"), '^sfx_Weapon_Pistol_MainLayer_nl$', 7),
    @("armas\lyra\tail_pistol",    (Join-Path $lyra "SoundWaves\Weapons"), '^sfx_Weapon_Pistol_SecondaryLayer_nl$', 4),
    @("armas\lyra\shot_rifle",     (Join-Path $lyra "SoundWaves\Weapons"), '^sfx_Weapon_AutoRifle_MainLayer$', 4),
    @("armas\lyra\tail_rifle",     (Join-Path $lyra "SoundWaves\Weapons"), '^sfx_Weapon_AutoRifle_MainTail$', 4),
    @("armas\lyra\shot_shotgun",   (Join-Path $lyra "SoundWaves\Weapons"), '^sfx_Weapon_Shotgun_MainLayer_nl$', 6),
    @("armas\lyra\tail_shotgun",   (Join-Path $lyra "SoundWaves\Weapons"), '^sfx_Weapon_Shotgun_SecondaryLayer_nl$', 5),
    @("armas\lyra\tail_far",       (Join-Path $lyra "Sounds\Weapons\Rifle"), '^Weapons_Rifle_Noise-Exterior-Distant$', 6),
    @("armas\lyra\mech_pistol",    (Join-Path $lyra "Sounds\Weapons\Pistol"), '^Weapons_Pistol_Mech$', 3),
    @("armas\lyra\mech_rifle",     (Join-Path $lyra "Sounds\Weapons\Rifle"), '^Weapons_Rifle_Mech$', 7),
    @("armas\lyra\mech_shotgun",   (Join-Path $lyra "SoundWaves\Weapons"), '^sfx_Weapon_Shotgun_AutoLoad_nl$', 5),
    @("armas\lyra\launcher",       (Join-Path $lyra "Sounds\Explosions"), '^Explosions_Grenade_Punch-Distant$', 4),
    @("armas\lyra\dry_fire",       (Join-Path $lyra "SoundWaves\Weapons"), '^sfx_Weapon_Pistol_DryClick_nl$', 5),
    @("armas\lyra\clip_out",       (Join-Path $lyra "Sounds\Weapons"), '^Weapons_(Pistol|Rifle)_ClipOut$', 2),
    @("armas\lyra\clip_in",        (Join-Path $lyra "Sounds\Weapons"), '^Weapons_(Pistol|Rifle)_ClipIn$', 2),
    @("armas\lyra\slide",          (Join-Path $lyra "Sounds\Weapons"), '^Weapons_(Pistol_Slide|Rifle_Bolt)$', 2),
    @("armas\lyra\draw",           (Join-Path $lyra "Sounds\Foley_Misc"), '^Lyra_WeaponSwap$', 3),
    @("impactos\impact_wall",    (Join-Path $lyra "Sounds\Impacts"), '^Lyra_ImpactPlaster$', 10),
    @("impactos\impact_debris",  (Join-Path $lyra "Sounds\Impacts"), '^Lyra_ImpactPlasterDebris$', 7),
    @("impactos\impact_glass",   (Join-Path $lyra "Sounds\Impacts"), '^Lyra_ImpactGlass$', 7),
    @("impactos\glass_debris",   (Join-Path $lyra "Sounds\Impacts"), '^Lyra_ImpactGlassDebris$', 7),
    @("impactos\impact_body",    (Join-Path $lyra "Sounds\Impacts"), '^Lyra_Plyr_BulletImpact$', 6),
    @("impactos\impact_head",    (Join-Path $lyra "Sounds\Impacts"), '^Lyra_ImpactHeadshot$', 6),
    @("impactos\impact_thud",    (Join-Path $lyra "SoundWaves\Weapons"), '^SFX_BulletImpact$', 8),
    @("impactos\whiz",           (Join-Path $lyra "Sounds\WhizBys"), '^sfx_AR_Whizbys_(Oncoming|Receding)_Close$', 8),
    @("impactos\whiz_far",       (Join-Path $lyra "Sounds\WhizBys"), '^sfx_AR_Whizbys_(Oncoming|Receding)_(Mid|Far)$', 12),
    @("explosoes\boom",           (Join-Path $lyra "Sounds\Explosions"), '^Explosions_Grenade_Punch-Close$', 6),
    @("explosoes\blast_noise",    (Join-Path $lyra "Sounds\Explosions"), '^Explosions_Grenade_Noise-Exterior$', 4),
    @("explosoes\blast_body",     (Join-Path $lyra "Sounds\Grenade"), '^grenade_explode_body$', 3),
    @("explosoes\blast_far",      (Join-Path $lyra "Sounds\Explosions"), '^Explosions_Grenade_Noise-Exterior-Distant$', 8),
    @("explosoes\shrapnel",       (Join-Path $lyra "Sounds\Explosions"), '^Explosions_Grenade_Ricochet$', 8),
    @("explosoes\grenade_bounce", (Join-Path $lyra "Sounds\Grenade"), '^grenade_bounce$', 5)
)
if (-not (Test-Path $lyra) -or -not (Test-Path $foley)) {
    Write-Host "the packs are not at $From (sounds\Game\Audio and sounds_2\Game\Audio\Foley\SoundWaves)"
    exit 1
}
$files = 0
$bytes = 0
$empty = @()
foreach ($t in $take) {
    $name, $where, $pattern, $most = $t
    $dir = Join-Path $To $name
    if (Test-Path $dir) { Remove-Item "$dir\*.wav" -ErrorAction SilentlyContinue } else { New-Item -ItemType Directory -Force $dir | Out-Null }
    $found = @(Get-ChildItem $where -Recurse -File -Filter *.wav | Where-Object { ($_.BaseName -replace '_?\d+$', '') -match $pattern } | Sort-Object FullName | Select-Object -First $most)
    if ($found.Count -eq 0) { $empty += $name }
    $n = 0
    foreach ($f in $found) {
        $n++
        Copy-Item $f.FullName (Join-Path $dir ("{0:D2}.wav" -f $n)) -Force
        $files++
        $bytes += $f.Length
    }
    "{0,-16} {1,2} files" -f $name, $found.Count
}
"{0} files, {1:N1} MB, in {2}" -f $files, ($bytes / 1MB), (Resolve-Path $To)
if ($empty.Count -gt 0) { "NOTHING FOUND FOR: " + ($empty -join ", "); exit 1 }
