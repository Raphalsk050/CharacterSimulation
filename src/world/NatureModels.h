#pragma once
/**
 * NatureModels - what the game knows of the nature set's models (glTF files, assets/nature.json's
 * model.* roles) without drawing them: their variants and the box each fills.
 *
 * A Poly Haven model file is often a set: several plants (or rocks) side by side, each a node of
 * its own ("fern_02_a", "fern_02_b", ...; bark and leaves of one plant are two nodes with the same
 * letter, "pachira_aquatica_01_bark_a" and "..._leaves_a"). A variant is one of them, put back at
 * its own origin (the node's offset in the file left out; its turn and scale kept). Nodes named *_LOD1, *_LOD2 ... are the
 * file's own coarser levels: left out (the engine makes its own).
 *
 * Only the file's text is read (the boxes are in it), so the simulation can lay a level out and
 * give its trees and rocks something to collide with before anything is drawn. The geometry is
 * read by app/NatureRender.
 */
#include <memory>
#include <string>
#include <vector>

#include <glm.hpp>

namespace loco {

struct NatureVariant {
    std::string      name;          // the shared part of its nodes' names ("fern_02_a")
    std::vector<int> nodes;         // the file's nodes that make it
    std::vector<glm::mat3> basis;   // each node's turn and scale (its offset left out)
    glm::vec3        min{0.0f}, max{0.0f};  // the box it fills, at its own origin
};

struct NatureModel {
    std::string                file;  // absolute
    std::vector<NatureVariant> variants;
    bool                       Empty() const { return variants.empty(); }
};

// The model a role names (cached; empty when the role or its file is not there).
const NatureModel& NatureModelFor(const std::string& role);
// Reads a model file (no cache).
NatureModel ReadNatureModel(const std::string& file);

}  // namespace loco
