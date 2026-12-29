#include "aether/scene/CommandHistory.hpp"

#include <algorithm>
#include <cstddef>
#include <utility>

namespace aether::scene {

CommandHistory::CommandHistory(std::size_t maxDepth) : maxDepth_(maxDepth) {}

bool CommandHistory::execute(Scene& scene, std::unique_ptr<ISceneCommand> command) {
    if (!command || !command->execute(scene)) return false;
    redoStack_.clear();
    if (!undoStack_.empty() && undoStack_.back()->tryMerge(*command)) return true;
    if (maxDepth_ == 0) return true;
    undoStack_.push_back(std::move(command));
    while (undoStack_.size() > maxDepth_) undoStack_.pop_front();
    return true;
}

bool CommandHistory::undo(Scene& scene) {
    if (undoStack_.empty() || !undoStack_.back()->undo(scene)) return false;
    redoStack_.push_back(std::move(undoStack_.back()));
    undoStack_.pop_back();
    return true;
}

bool CommandHistory::redo(Scene& scene) {
    if (redoStack_.empty() || !redoStack_.back()->execute(scene)) return false;
    undoStack_.push_back(std::move(redoStack_.back()));
    redoStack_.pop_back();
    while (undoStack_.size() > maxDepth_) undoStack_.pop_front();
    return true;
}

bool CommandHistory::canUndo() const { return !undoStack_.empty(); }
bool CommandHistory::canRedo() const { return !redoStack_.empty(); }
std::size_t CommandHistory::undoDepth() const { return undoStack_.size(); }
std::size_t CommandHistory::redoDepth() const { return redoStack_.size(); }
void CommandHistory::clear() { undoStack_.clear(); redoStack_.clear(); }
std::size_t CommandHistory::maxDepth() const { return maxDepth_; }
std::string CommandHistory::nextUndoName() const { return canUndo() ? undoStack_.back()->name() : std::string{}; }
std::string CommandHistory::nextRedoName() const { return canRedo() ? redoStack_.back()->name() : std::string{}; }

SetTransformCommand::SetTransformCommand(NodeHandle node, const Transform& before,
                                         const Transform& after, std::uint64_t mergeGroupId)
    : node_(node), before_(before), after_(after), mergeGroupId_(mergeGroupId) {}
std::string SetTransformCommand::name() const { return "Set Transform"; }
bool SetTransformCommand::execute(Scene& scene) { return scene.setLocalTransform(node_, after_); }
bool SetTransformCommand::undo(Scene& scene) { return scene.setLocalTransform(node_, before_); }
bool SetTransformCommand::tryMerge(const ISceneCommand& next) {
    const auto* other = dynamic_cast<const SetTransformCommand*>(&next);
    if (other == nullptr || mergeGroupId_ == 0 || mergeGroupId_ != other->mergeGroupId_ ||
        node_ != other->node_) return false;
    after_ = other->after_;
    return true;
}

SetParentCommand::SetParentCommand(NodeHandle child, NodeHandle newParent, bool keepWorldTransform)
    : child_(child), newParent_(newParent), keepWorldTransform_(keepWorldTransform) {}
std::string SetParentCommand::name() const { return "Set Parent"; }
bool SetParentCommand::execute(Scene& scene) {
    SceneNodeData* node = scene.getNode(child_);
    if (node == nullptr) return false;
    if (!captured_) { oldParent_ = node->parent; oldLocal_ = node->localTransform; captured_ = true; }
    return scene.setParent(child_, newParent_, keepWorldTransform_);
}
bool SetParentCommand::undo(Scene& scene) {
    if (!captured_ || !scene.setParent(child_, oldParent_, false)) return false;
    return scene.setLocalTransform(child_, oldLocal_);
}

AddModifierCommand::AddModifierCommand(NodeHandle node, std::string modName,
                                       ModifierParams params, bool enabled) : node_(node) {
    entry_.name = std::move(modName); entry_.params = std::move(params); entry_.enabled = enabled;
}
std::string AddModifierCommand::name() const { return "Add Modifier"; }
bool AddModifierCommand::execute(Scene& scene) {
    if (!created_) {
        const std::uint64_t id = scene.addModifier(node_, entry_.name, entry_.params, entry_.enabled);
        if (id == 0) return false;
        SceneNodeData* node = scene.getNode(node_);
        if (node == nullptr) return false;
        const auto it = std::find_if(node->modifierStack.begin(), node->modifierStack.end(),
            [id](const ModifierEntry& item) { return item.id == id; });
        if (it == node->modifierStack.end()) return false;
        entry_.id = id;
        index_ = static_cast<std::size_t>(std::distance(node->modifierStack.begin(), it));
        created_ = true;
        return true;
    }
    return scene.restoreModifierAt(node_, index_, entry_);
}
bool AddModifierCommand::undo(Scene& scene) { return created_ && scene.removeModifier(node_, entry_.id); }
std::uint64_t AddModifierCommand::modifierId() const noexcept { return entry_.id; }

RemoveModifierCommand::RemoveModifierCommand(NodeHandle node, std::uint64_t modifierId)
    : node_(node), modifierId_(modifierId) {}
std::string RemoveModifierCommand::name() const { return "Remove Modifier"; }
bool RemoveModifierCommand::execute(Scene& scene) {
    SceneNodeData* node = scene.getNode(node_);
    if (node == nullptr) return false;
    if (!captured_) {
        const auto it = std::find_if(node->modifierStack.begin(), node->modifierStack.end(),
            [this](const ModifierEntry& item) { return item.id == modifierId_; });
        if (it == node->modifierStack.end()) return false;
        index_ = static_cast<std::size_t>(std::distance(node->modifierStack.begin(), it));
        snapshot_ = *it;
        captured_ = true;
    }
    return scene.removeModifier(node_, modifierId_);
}
bool RemoveModifierCommand::undo(Scene& scene) {
    return captured_ && scene.restoreModifierAt(node_, index_, snapshot_);
}

UpdateModifierParamsCommand::UpdateModifierParamsCommand(NodeHandle node, std::uint64_t modifierId,
    ModifierParams before, ModifierParams after, std::uint64_t mergeGroupId)
    : node_(node), modifierId_(modifierId), before_(std::move(before)), after_(std::move(after)),
      mergeGroupId_(mergeGroupId) {}
std::string UpdateModifierParamsCommand::name() const { return "Update Modifier Parameters"; }
bool UpdateModifierParamsCommand::execute(Scene& scene) { return scene.updateModifierParams(node_, modifierId_, after_); }
bool UpdateModifierParamsCommand::undo(Scene& scene) { return scene.updateModifierParams(node_, modifierId_, before_); }
bool UpdateModifierParamsCommand::tryMerge(const ISceneCommand& next) {
    const auto* other = dynamic_cast<const UpdateModifierParamsCommand*>(&next);
    if (other == nullptr || mergeGroupId_ == 0 || mergeGroupId_ != other->mergeGroupId_ ||
        node_ != other->node_ || modifierId_ != other->modifierId_) return false;
    after_ = other->after_;
    return true;
}

SetModifierEnabledCommand::SetModifierEnabledCommand(NodeHandle node, std::uint64_t modifierId, bool enabled)
    : node_(node), modifierId_(modifierId), after_(enabled) {}
std::string SetModifierEnabledCommand::name() const { return "Set Modifier Enabled"; }
bool SetModifierEnabledCommand::execute(Scene& scene) {
    SceneNodeData* node = scene.getNode(node_);
    if (node == nullptr) return false;
    if (!captured_) {
        const auto it = std::find_if(node->modifierStack.begin(), node->modifierStack.end(),
            [this](const ModifierEntry& item) { return item.id == modifierId_; });
        if (it == node->modifierStack.end()) return false;
        before_ = it->enabled; captured_ = true;
    }
    return scene.setModifierEnabled(node_, modifierId_, after_);
}
bool SetModifierEnabledCommand::undo(Scene& scene) {
    return captured_ && scene.setModifierEnabled(node_, modifierId_, before_);
}

MoveModifierCommand::MoveModifierCommand(NodeHandle node, std::uint64_t modifierId, std::size_t newIndex)
    : node_(node), modifierId_(modifierId), newIndex_(newIndex) {}
std::string MoveModifierCommand::name() const { return "Move Modifier"; }
bool MoveModifierCommand::execute(Scene& scene) {
    SceneNodeData* node = scene.getNode(node_);
    if (node == nullptr) return false;
    if (!captured_) {
        const auto it = std::find_if(node->modifierStack.begin(), node->modifierStack.end(),
            [this](const ModifierEntry& item) { return item.id == modifierId_; });
        if (it == node->modifierStack.end()) return false;
        oldIndex_ = static_cast<std::size_t>(std::distance(node->modifierStack.begin(), it));
        captured_ = true;
    }
    return scene.moveModifier(node_, modifierId_, newIndex_);
}
bool MoveModifierCommand::undo(Scene& scene) { return captured_ && scene.moveModifier(node_, modifierId_, oldIndex_); }

ApplyModifiersCommand::ApplyModifiersCommand(NodeHandle node, bool applyAll)
    : node_(node), applyAll_(applyAll) {}
std::string ApplyModifiersCommand::name() const { return "Apply Modifiers"; }
bool ApplyModifiersCommand::execute(Scene& scene) {
    SceneNodeData* node = scene.getNode(node_);
    if (node == nullptr || !node->baseMesh) return false;
    if (!captured_) {
        beforeBaseMesh_ = std::make_unique<geometry::BMesh>(node->baseMesh->clone());
        beforeModifiers_ = node->modifierStack;
        captured_ = true;
    }
    return applyAll_ ? scene.applyAllModifiers(node_) : scene.applyTopModifier(node_);
}
bool ApplyModifiersCommand::undo(Scene& scene) {
    if (!captured_ || !beforeBaseMesh_) return false;
    if (!scene.replaceBaseMesh(node_, beforeBaseMesh_->clone())) return false;
    return scene.replaceModifierStack(node_, beforeModifiers_);
}

EditMeshSnapshotCommand::EditMeshSnapshotCommand(NodeHandle node, std::string label,
    geometry::BMesh&& beforeMesh, geometry::BMesh&& afterMesh)
    : node_(node), label_(std::move(label)),
      beforeMesh_(std::make_unique<geometry::BMesh>(std::move(beforeMesh))),
      afterMesh_(std::make_unique<geometry::BMesh>(std::move(afterMesh))) {}
std::string EditMeshSnapshotCommand::name() const { return label_.empty() ? "Edit Mesh" : label_; }
bool EditMeshSnapshotCommand::execute(Scene& scene) {
    return afterMesh_ && scene.replaceBaseMesh(node_, afterMesh_->clone());
}
bool EditMeshSnapshotCommand::undo(Scene& scene) {
    return beforeMesh_ && scene.replaceBaseMesh(node_, beforeMesh_->clone());
}

CompositeCommand::CompositeCommand(std::string label, std::vector<std::unique_ptr<ISceneCommand>> steps)
    : label_(std::move(label)), steps_(std::move(steps)) {}
std::string CompositeCommand::name() const { return label_.empty() ? "Composite Command" : label_; }
bool CompositeCommand::execute(Scene& scene) {
    executed_ = 0;
    for (const auto& step : steps_) {
        if (!step || !step->execute(scene)) {
            while (executed_ > 0) {
                --executed_;
                (void)steps_[executed_]->undo(scene);
            }
            return false;
        }
        ++executed_;
    }
    return true;
}
bool CompositeCommand::undo(Scene& scene) {
    std::size_t undone = 0;
    while (undone < executed_) {
        const std::size_t index = executed_ - 1U - undone;
        if (!steps_[index]->undo(scene)) {
            const std::size_t firstRedo = index + 1U;
            for (std::size_t redoIndex = firstRedo; redoIndex < executed_; ++redoIndex)
                (void)steps_[redoIndex]->execute(scene);
            return false;
        }
        ++undone;
    }
    executed_ = 0;
    return true;
}

}  // namespace aether::scene
