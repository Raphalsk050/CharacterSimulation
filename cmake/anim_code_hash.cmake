# Writes OUT, a header with one number: a hash of the source files the animation import is made
# of (FILES, separated by commas). The disk cache of imported clips (src/anim/AnimSetCache.cpp) puts it
# in its key, so a build whose import code changed never reads the clips an older one baked.
string(REPLACE "," ";" files "${FILES}")
set(all "")
foreach (f IN LISTS files)
    file(SHA256 "${f}" h)
    get_filename_component(name "${f}" NAME)
    string(APPEND all "${name}=${h};")
endforeach ()
string(SHA256 total "${all}")
string(SUBSTRING "${total}" 0 16 total)
file(WRITE "${OUT}" "#pragma once\n// Written by cmake/anim_code_hash.cmake: do not edit.\n#define LOCO_ANIM_CODE_HASH 0x${total}ULL\n")
