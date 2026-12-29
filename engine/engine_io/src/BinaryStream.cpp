#include "aether/io/BinaryStream.hpp"

#include <cmath>
#include <cstring>
#include <limits>
#include <utility>

namespace aether::io {

std::uint32_t computeCrc32(const std::uint8_t* data, std::size_t size) noexcept {
    std::uint32_t crc = 0xFFFFFFFFU;
    if (data == nullptr && size != 0U) return 0U;
    for (std::size_t i = 0U; i < size; ++i) {
        crc ^= static_cast<std::uint32_t>(data[i]);
        for (unsigned bit = 0U; bit < 8U; ++bit) {
            const std::uint32_t mask = 0U - (crc & 1U);
            crc = (crc >> 1U) ^ (0xEDB88320U & mask);
        }
    }
    return crc ^ 0xFFFFFFFFU;
}

void BinaryWriter::writeU8(std::uint8_t value) { bytes_.push_back(value); }
void BinaryWriter::writeU16(std::uint16_t value) {
    writeU8(static_cast<std::uint8_t>(value & 0xFFU));
    writeU8(static_cast<std::uint8_t>((value >> 8U) & 0xFFU));
}
void BinaryWriter::writeU32(std::uint32_t value) {
    for (unsigned shift = 0U; shift < 32U; shift += 8U)
        writeU8(static_cast<std::uint8_t>((value >> shift) & 0xFFU));
}
void BinaryWriter::writeU64(std::uint64_t value) {
    for (unsigned shift = 0U; shift < 64U; shift += 8U)
        writeU8(static_cast<std::uint8_t>((value >> shift) & 0xFFU));
}
void BinaryWriter::writeI32(std::int32_t value) { writeU32(static_cast<std::uint32_t>(value)); }
void BinaryWriter::writeBool(bool value) { writeU8(value ? 1U : 0U); }
void BinaryWriter::writeF32(float value) {
    std::uint32_t bits = 0U;
    static_assert(sizeof(bits) == sizeof(value));
    std::memcpy(&bits, &value, sizeof(bits));
    writeU32(bits);
}
void BinaryWriter::writeF64(double value) {
    std::uint64_t bits = 0U;
    static_assert(sizeof(bits) == sizeof(value));
    std::memcpy(&bits, &value, sizeof(bits));
    writeU64(bits);
}
void BinaryWriter::writeVec2(const glm::vec2& value) { writeF32(value.x); writeF32(value.y); }
void BinaryWriter::writeVec3(const glm::vec3& value) { writeF32(value.x); writeF32(value.y); writeF32(value.z); }
void BinaryWriter::writeQuat(const scene::Quat& value) {
    writeF32(value.x); writeF32(value.y); writeF32(value.z); writeF32(value.w);
}
bool BinaryWriter::writeString(const std::string& value, std::uint32_t maxLength) {
    if (value.size() > maxLength || value.size() > std::numeric_limits<std::uint32_t>::max()) {
        ok_ = false;
        return false;
    }
    writeU32(static_cast<std::uint32_t>(value.size()));
    if (!value.empty()) writeBytes(reinterpret_cast<const std::uint8_t*>(value.data()), value.size());
    return true;
}
void BinaryWriter::writeBytes(const std::uint8_t* data, std::size_t size) {
    if (size == 0U) return;
    if (data == nullptr || size > bytes_.max_size() - bytes_.size()) {
        ok_ = false;
        return;
    }
    bytes_.insert(bytes_.end(), data, data + size);
}
void BinaryWriter::writeBytes(const std::vector<std::uint8_t>& data) {
    writeBytes(data.data(), data.size());
}
void BinaryWriter::padTo4(std::uint8_t padByte) {
    while ((bytes_.size() & 3U) != 0U) writeU8(padByte);
}

BinaryReader::BinaryReader(const std::uint8_t* data, std::size_t size) noexcept
    : data_(data), size_(size), ok_(data != nullptr || size == 0U) {}
BinaryReader::BinaryReader(const std::vector<std::uint8_t>& data) noexcept
    : BinaryReader(data.data(), data.size()) {}

bool BinaryReader::require(std::size_t count) noexcept {
    if (!ok_ || count > remaining() || (count != 0U && data_ == nullptr)) {
        ok_ = false;
        return false;
    }
    return true;
}
bool BinaryReader::readU8(std::uint8_t& value) noexcept {
    if (!require(1U)) return false;
    value = data_[offset_++];
    return true;
}
bool BinaryReader::readU16(std::uint16_t& value) noexcept {
    std::uint8_t b0 = 0U, b1 = 0U;
    if (!readU8(b0) || !readU8(b1)) return false;
    value = static_cast<std::uint16_t>(b0) |
            static_cast<std::uint16_t>(static_cast<std::uint16_t>(b1) << 8U);
    return true;
}
bool BinaryReader::readU32(std::uint32_t& value) noexcept {
    if (!require(4U)) return false;
    value = static_cast<std::uint32_t>(data_[offset_]) |
            (static_cast<std::uint32_t>(data_[offset_ + 1U]) << 8U) |
            (static_cast<std::uint32_t>(data_[offset_ + 2U]) << 16U) |
            (static_cast<std::uint32_t>(data_[offset_ + 3U]) << 24U);
    offset_ += 4U;
    return true;
}
bool BinaryReader::readU64(std::uint64_t& value) noexcept {
    if (!require(8U)) return false;
    value = 0U;
    for (unsigned i = 0U; i < 8U; ++i)
        value |= static_cast<std::uint64_t>(data_[offset_ + i]) << (i * 8U);
    offset_ += 8U;
    return true;
}
bool BinaryReader::readI32(std::int32_t& value) noexcept {
    std::uint32_t bits = 0U;
    if (!readU32(bits)) return false;
    value = static_cast<std::int32_t>(bits);
    return true;
}
bool BinaryReader::readBool(bool& value) noexcept {
    std::uint8_t raw = 0U;
    if (!readU8(raw)) return false;
    if (raw > 1U) { ok_ = false; return false; }
    value = raw != 0U;
    return true;
}
bool BinaryReader::readF32(float& value, bool rejectNonFinite) noexcept {
    std::uint32_t bits = 0U;
    if (!readU32(bits)) return false;
    std::memcpy(&value, &bits, sizeof(value));
    if (rejectNonFinite && !std::isfinite(value)) { ok_ = false; return false; }
    return true;
}
bool BinaryReader::readF64(double& value, bool rejectNonFinite) noexcept {
    std::uint64_t bits = 0U;
    if (!readU64(bits)) return false;
    std::memcpy(&value, &bits, sizeof(value));
    if (rejectNonFinite && !std::isfinite(value)) { ok_ = false; return false; }
    return true;
}
bool BinaryReader::readVec2(glm::vec2& value, bool rejectNonFinite) noexcept {
    return readF32(value.x, rejectNonFinite) && readF32(value.y, rejectNonFinite);
}
bool BinaryReader::readVec3(glm::vec3& value, bool rejectNonFinite) noexcept {
    return readF32(value.x, rejectNonFinite) && readF32(value.y, rejectNonFinite) &&
           readF32(value.z, rejectNonFinite);
}
bool BinaryReader::readQuat(scene::Quat& value, bool rejectNonFinite) noexcept {
    return readF32(value.x, rejectNonFinite) && readF32(value.y, rejectNonFinite) &&
           readF32(value.z, rejectNonFinite) && readF32(value.w, rejectNonFinite);
}
bool BinaryReader::readString(std::string& value, std::uint32_t maxLength) {
    std::uint32_t length = 0U;
    if (!readU32(length)) return false;
    if (length > maxLength || static_cast<std::size_t>(length) > remaining()) {
        ok_ = false;
        return false;
    }
    if (length == 0U) { value.clear(); return true; }
    value.assign(reinterpret_cast<const char*>(data_ + offset_), static_cast<std::size_t>(length));
    offset_ += static_cast<std::size_t>(length);
    return true;
}
bool BinaryReader::readBytes(std::uint8_t* output, std::size_t size) noexcept {
    if (!require(size) || (size != 0U && output == nullptr)) { ok_ = false; return false; }
    if (size != 0U) std::memcpy(output, data_ + offset_, size);
    offset_ += size;
    return true;
}

}  // namespace aether::io
