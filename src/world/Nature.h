#pragma once
/**
 * Nature - where the game finds its nature assets (tree and plant models, ground and bark
 * textures, the water's foam), by role.
 *
 * assets/nature.json names a root folder (outside the repository: the set is large) and, for each
 * role the game asks for ("water.foam", "tree.broadleaf.1", ...), a file under it. Swapping what is
 * drawn is changing a path there; LOCO_NATURE_DIR overrides the root. The set itself, where each
 * piece came from and its licence: <root>/manifest.json and <root>/README.md.
 *
 * A role whose file is missing (the set not downloaded, a path wrong) comes back empty: the game
 * falls back to what it makes itself (procedural plants, foam from noise).
 */
#include <string>
#include <vector>

namespace loco {

// A surface's maps, found in a role's folder by their names (Poly Haven's *_diff_*, *_disp_*,
// *_nor_gl_*, *_arm_*; ambientCG's *_Color, *_Displacement, *_NormalGL). Empty where not there.
struct NatureTextures {
    std::string colour, height, normal, arm;
    bool        Found() const { return !colour.empty(); }
};

class Nature {
   public:
    static const Nature& Get();  // read once, from assets/nature.json

    // The file for a role, absolute; empty when the role is unknown or its file is not there.
    std::string Path(const std::string& role) const;
    // The maps in the folder a role names (nothing found: none of them).
    NatureTextures Textures(const std::string& role) const;
    // Every role starting with `prefix` ("tree." gives all the trees), in the file's order.
    std::vector<std::string> Roles(const std::string& prefix) const;
    const std::string& Root() const { return root_; }

    // Reads a nature.json (for the tests: any file); false if it cannot be read.
    bool Load(const std::string& file);

   private:
    std::string                                      root_;
    std::vector<std::pair<std::string, std::string>> roles_;
};

}  // namespace loco
