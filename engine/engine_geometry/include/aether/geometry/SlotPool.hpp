#pragma once
#include <cstdint>
#include <memory>
#include <vector>
#include <limits>
#include <type_traits>
#include <optional>
#include <stdexcept>
#include <utility>

namespace aether::geometry {
template<class Tag> struct Handle {
    uint32_t index{invalid_index()}, generation{0};
    static constexpr uint32_t invalid_index() noexcept { return std::numeric_limits<uint32_t>::max(); }
    static constexpr Handle invalid() noexcept { return {}; }
    constexpr explicit operator bool() const noexcept { return index != invalid_index(); }
    friend constexpr bool operator==(Handle, Handle) = default;
};
struct VertTag; struct EdgeTag; struct LoopTag; struct FaceTag;
using VertHandle=Handle<VertTag>; using EdgeHandle=Handle<EdgeTag>;
using LoopHandle=Handle<LoopTag>; using FaceHandle=Handle<FaceTag>;

template<class T> class SlotPool {
    struct Slot { alignas(T) unsigned char storage[sizeof(T)]; uint32_t generation{1}; uint32_t next{Handle<VertTag>::invalid_index()}; bool live{false}; T* ptr() noexcept { return std::launder(reinterpret_cast<T*>(storage)); } const T* ptr() const noexcept { return std::launder(reinterpret_cast<const T*>(storage)); } };
    static constexpr uint32_t none=Handle<VertTag>::invalid_index();
    static constexpr uint32_t chunk_size=256;
    std::vector<std::unique_ptr<Slot[]>> chunks_; uint32_t capacity_{0}, free_head_{none}, live_{0};
    Slot* slot(uint32_t i) noexcept { return i<capacity_?&chunks_[i/chunk_size][i%chunk_size]:nullptr; }
    const Slot* slot(uint32_t i) const noexcept { return i<capacity_?&chunks_[i/chunk_size][i%chunk_size]:nullptr; }
    void grow(){ auto p=std::make_unique<Slot[]>(chunk_size); uint32_t base=capacity_; chunks_.push_back(std::move(p)); capacity_+=chunk_size; for(uint32_t i=base;i<capacity_;++i){auto*s=slot(i);s->next=free_head_;free_head_=i;} }
public:
    struct SnapshotSlot { uint32_t generation{1}; uint32_t next{none}; bool live{false}; std::optional<T> value; };
    struct Snapshot { uint32_t capacity{0}, free_head{none}, live{0}; std::vector<SnapshotSlot> slots; };
    SlotPool()=default;
    SlotPool(const SlotPool&)=delete;
    SlotPool& operator=(const SlotPool&)=delete;
    SlotPool(SlotPool&& other) noexcept
        : chunks_(std::move(other.chunks_)), capacity_(std::exchange(other.capacity_, 0)),
          free_head_(std::exchange(other.free_head_, none)), live_(std::exchange(other.live_, 0)) {}
    SlotPool& operator=(SlotPool&& other) noexcept {
        if (this == &other) return *this;
        clear();
        chunks_ = std::move(other.chunks_);
        capacity_ = std::exchange(other.capacity_, 0);
        free_head_ = std::exchange(other.free_head_, none);
        live_ = std::exchange(other.live_, 0);
        return *this;
    }
    ~SlotPool(){ clear(); }
    template<class... A> std::pair<T*,uint32_t> emplace(A&&... a){if(free_head_==none)grow();uint32_t i=free_head_;auto*s=slot(i);free_head_=s->next;std::construct_at(s->ptr(),std::forward<A>(a)...);s->live=true;s->next=none;++live_;return {s->ptr(),i};}
    bool erase(uint32_t i){auto*s=slot(i);if(!s||!s->live)return false;std::destroy_at(s->ptr());s->live=false;++s->generation;if(s->generation==0)++s->generation;s->next=free_head_;free_head_=i;--live_;return true;}
    T* get(uint32_t i,uint32_t g) noexcept {auto*s=slot(i);return s&&s->live&&s->generation==g?s->ptr():nullptr;}
    const T* get(uint32_t i,uint32_t g) const noexcept {auto*s=slot(i);return s&&s->live&&s->generation==g?s->ptr():nullptr;}
    uint32_t generation(uint32_t i)const noexcept{auto*s=slot(i);return s?s->generation:0;}
    Snapshot captureSnapshot() const {
        Snapshot out; out.capacity=capacity_; out.free_head=free_head_; out.live=live_; out.slots.reserve(capacity_);
        for(uint32_t i=0;i<capacity_;++i){ const auto* s=slot(i); SnapshotSlot v; v.generation=s->generation; v.next=s->next; v.live=s->live; if(s->live) v.value.emplace(*s->ptr()); out.slots.push_back(std::move(v)); }
        return out;
    }
    void restoreSnapshot(const Snapshot& snap) {
        const uint32_t needed=(snap.capacity+chunk_size-1)/chunk_size;
        while(chunks_.size()<needed) chunks_.push_back(std::make_unique<Slot[]>(chunk_size));
        for(uint32_t i=0;i<snap.capacity;++i){ auto* s=slot(i); const auto& v=snap.slots[i];
            if(s->live) std::destroy_at(s->ptr());
            s->generation=v.generation; s->next=v.next; s->live=v.live;
            if(v.live){ if(!v.value) throw std::logic_error("invalid pool snapshot"); std::construct_at(s->ptr(),*v.value); }
        }
        for(uint32_t i=snap.capacity;i<capacity_;++i){ auto* s=slot(i); if(s->live) std::destroy_at(s->ptr()); }
        chunks_.resize(needed); capacity_=snap.capacity; free_head_=snap.free_head; live_=snap.live;
    }
    uint32_t capacity()const noexcept{return capacity_;} uint32_t size()const noexcept{return live_;}
    void clear() noexcept {for(uint32_t i=0;i<capacity_;++i){auto*s=slot(i);if(s&&s->live){std::destroy_at(s->ptr());s->live=false;}}chunks_.clear();capacity_=live_=0;free_head_=none;}
};
}
