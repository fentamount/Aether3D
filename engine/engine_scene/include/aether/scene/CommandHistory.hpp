#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "aether/scene/SceneGraph.hpp"

namespace aether::scene {

class ISceneCommand {
public:
    virtual ~ISceneCommand() = default;
    virtual std::string name() const = 0;
    virtual bool execute(Scene& scene) = 0;
    virtual bool undo(Scene& scene) = 0;
    virtual bool tryMerge(const ISceneCommand& next) { (void)next; return false; }
};

class CommandHistory {
public:
    explicit CommandHistory(std::size_t maxDepth = 100);
    bool execute(Scene& scene, std::unique_ptr<ISceneCommand> command);
    bool undo(Scene& scene);
    bool redo(Scene& scene);
    bool canUndo() const;
    bool canRedo() const;
    std::size_t undoDepth() const;
    std::size_t redoDepth() const;
    void clear();
    std::size_t maxDepth() const;
    std::string nextUndoName() const;
    std::string nextRedoName() const;
private:
    std::size_t maxDepth_;
    std::deque<std::unique_ptr<ISceneCommand>> undoStack_;
    std::deque<std::unique_ptr<ISceneCommand>> redoStack_;
};

class SetTransformCommand final : public ISceneCommand {
public:
    SetTransformCommand(NodeHandle node, const Transform& before, const Transform& after,
                        std::uint64_t mergeGroupId = 0);
    std::string name() const override;
    bool execute(Scene& scene) override;
    bool undo(Scene& scene) override;
    bool tryMerge(const ISceneCommand& next) override;
private:
    NodeHandle node_;
    Transform before_;
    Transform after_;
    std::uint64_t mergeGroupId_;
};

class SetParentCommand final : public ISceneCommand {
public:
    SetParentCommand(NodeHandle child, NodeHandle newParent, bool keepWorldTransform = true);
    std::string name() const override;
    bool execute(Scene& scene) override;
    bool undo(Scene& scene) override;
private:
    NodeHandle child_;
    NodeHandle newParent_;
    NodeHandle oldParent_{};
    Transform oldLocal_{};
    bool keepWorldTransform_;
    bool captured_ = false;
};

class AddModifierCommand final : public ISceneCommand {
public:
    AddModifierCommand(NodeHandle node, std::string modName, ModifierParams params, bool enabled = true);
    std::string name() const override;
    bool execute(Scene& scene) override;
    bool undo(Scene& scene) override;
    std::uint64_t modifierId() const noexcept;
private:
    NodeHandle node_;
    ModifierEntry entry_{};
    std::size_t index_ = 0;
    bool created_ = false;
};

class RemoveModifierCommand final : public ISceneCommand {
public:
    RemoveModifierCommand(NodeHandle node, std::uint64_t modifierId);
    std::string name() const override;
    bool execute(Scene& scene) override;
    bool undo(Scene& scene) override;
private:
    NodeHandle node_;
    std::uint64_t modifierId_;
    ModifierEntry snapshot_{};
    std::size_t index_ = 0;
    bool captured_ = false;
};

class UpdateModifierParamsCommand final : public ISceneCommand {
public:
    UpdateModifierParamsCommand(NodeHandle node, std::uint64_t modifierId,
                                ModifierParams before, ModifierParams after,
                                std::uint64_t mergeGroupId = 0);
    std::string name() const override;
    bool execute(Scene& scene) override;
    bool undo(Scene& scene) override;
    bool tryMerge(const ISceneCommand& next) override;
private:
    NodeHandle node_;
    std::uint64_t modifierId_;
    ModifierParams before_;
    ModifierParams after_;
    std::uint64_t mergeGroupId_;
};

class SetModifierEnabledCommand final : public ISceneCommand {
public:
    SetModifierEnabledCommand(NodeHandle node, std::uint64_t modifierId, bool enabled);
    std::string name() const override;
    bool execute(Scene& scene) override;
    bool undo(Scene& scene) override;
private:
    NodeHandle node_;
    std::uint64_t modifierId_;
    bool after_;
    bool before_ = false;
    bool captured_ = false;
};

class MoveModifierCommand final : public ISceneCommand {
public:
    MoveModifierCommand(NodeHandle node, std::uint64_t modifierId, std::size_t newIndex);
    std::string name() const override;
    bool execute(Scene& scene) override;
    bool undo(Scene& scene) override;
private:
    NodeHandle node_;
    std::uint64_t modifierId_;
    std::size_t newIndex_;
    std::size_t oldIndex_ = 0;
    bool captured_ = false;
};

class ApplyModifiersCommand final : public ISceneCommand {
public:
    explicit ApplyModifiersCommand(NodeHandle node, bool applyAll = true);
    std::string name() const override;
    bool execute(Scene& scene) override;
    bool undo(Scene& scene) override;
private:
    NodeHandle node_;
    bool applyAll_;
    std::unique_ptr<geometry::BMesh> beforeBaseMesh_;
    std::vector<ModifierEntry> beforeModifiers_;
    bool captured_ = false;
};

class EditMeshSnapshotCommand final : public ISceneCommand {
public:
    EditMeshSnapshotCommand(NodeHandle node, std::string label,
                            geometry::BMesh&& beforeMesh, geometry::BMesh&& afterMesh);
    std::string name() const override;
    bool execute(Scene& scene) override;
    bool undo(Scene& scene) override;
private:
    NodeHandle node_;
    std::string label_;
    std::unique_ptr<geometry::BMesh> beforeMesh_;
    std::unique_ptr<geometry::BMesh> afterMesh_;
};

class CompositeCommand final : public ISceneCommand {
public:
    CompositeCommand(std::string label, std::vector<std::unique_ptr<ISceneCommand>> steps);
    std::string name() const override;
    bool execute(Scene& scene) override;
    bool undo(Scene& scene) override;
private:
    std::string label_;
    std::vector<std::unique_ptr<ISceneCommand>> steps_;
    std::size_t executed_ = 0;
};

}  // namespace aether::scene
