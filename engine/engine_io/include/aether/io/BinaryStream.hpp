#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include "aether/scene/Transform.hpp"

namespace aether::io {

std::uint32_t computeCrc32(const std::uint8_t* data, std::size_t size) noexcept;

class BinaryWriter {
public:
    void writeU8(std::uint8_t value);
    void writeU16(std::uint16_t value);
    void writeU32(std::uint32_t value);
    void writeU64(std::uint64_t value);
    void writeI32(std::int32_t value);
    void writeBool(bool value);
    void writeF32(float value);
    void writeF64(double value);
    void writeVec2(const glm::vec2& value);
    void writeVec3(const glm::vec3& value);
    void writeQuat(const scene::Quat& value);
    bool writeString(const std::string& value, std::uint32_t maxLength = 16U * 1024U * 1024U);
    void writeBytes(const std::uint8_t* data, std::size_t size);
    void writeBytes(const std::vector<std::uint8_t>& data);
    void padTo4(std::uint8_t padByte = 0U);

    const std::vector<std::uint8_t>& bytes() const noexcept { return bytes_; }
    std::vector<std::uint8_t> takeBytes() noexcept { return std::move(bytes_); }
    bool ok() const noexcept { return ok_; }

private:
    std::vector<std::uint8_t> bytes_;
    bool ok_ = true;
};

class BinaryReader {
public:
    BinaryReader(const std::uint8_t* data, std::size_t size) noexcept;
    explicit BinaryReader(const std::vector<std::uint8_t>& data) noexcept;

    bool readU8(std::uint8_t& value) noexcept;
    bool readU16(std::uint16_t& value) noexcept;
    bool readU32(std::uint32_t& value) noexcept;
    bool readU64(std::uint64_t& value) noexcept;
    bool readI32(std::int32_t& value) noexcept;
    bool readBool(bool& value) noexcept;
    bool readF32(float& value, bool rejectNonFinite = true) noexcept;
    bool readF64(double& value, bool rejectNonFinite = true) noexcept;
    bool readVec2(glm::vec2& value, bool rejectNonFinite = true) noexcept;
    bool readVec3(glm::vec3& value, bool rejectNonFinite = true) noexcept;
    bool readQuat(scene::Quat& value, bool rejectNonFinite = true) noexcept;
    bool readString(std::string& value, std::uint32_t maxLength = 16U * 1024U * 1024U);
    bool readBytes(std::uint8_t* output, std::size_t size) noexcept;

    std::size_t offset() const noexcept { return offset_; }
    std::size_t remaining() const noexcept { return offset_ <= size_ ? size_ - offset_ : 0U; }
    bool ok() const noexcept { return ok_; }

private:
    const std::uint8_t* data_ = nullptr;
    std::size_t size_ = 0U;
    std::size_t offset_ = 0U;
    bool ok_ = true;
    bool require(std::size_t count) noexcept;
};

}  // namespace aether::io
