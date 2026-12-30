// Memory for large tables that comes from the system by whole pages, where
// the system maps memory, and goes straight back to it. An allocator can keep
// a hundred megabytes of freed blocks: what is unpacked next would take its
// memory beside them, and CompressOptions::memory_allowed would not hold.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <memory>
#include <new>
#include <vector>

#if __has_include(<sys/mman.h>)
#include <sys/mman.h>
#define FLZ_MAPS_MEMORY 1
#else
#define FLZ_MAPS_MEMORY 0
#endif

namespace flz::detail {

#if FLZ_MAPS_MEMORY
// `size` bytes of zeros, more than none, which cost no memory until they are written.
inline void* map_pages(std::size_t size)
{
    void* const block = ::mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0);
    if (block == MAP_FAILED)
        throw std::bad_alloc();
    return block;
}
inline void unmap_pages(void* block, std::size_t size) noexcept { ::munmap(block, size); }
#endif

// Small blocks come from the allocator, as with std::allocator.
template <class T> class PageAllocator {
public:
    using value_type = T;

    PageAllocator() = default;
    template <class U> PageAllocator(const PageAllocator<U>&) noexcept {}

    T* allocate(std::size_t n)
    {
#if FLZ_MAPS_MEMORY
        if (n >= kLeast)
            return static_cast<T*>(map_pages(n * sizeof(T)));
#endif
        return std::allocator<T>().allocate(n);
    }
    void deallocate(T* block, std::size_t n) noexcept
    {
#if FLZ_MAPS_MEMORY
        if (n >= kLeast) {
            unmap_pages(block, n * sizeof(T));
            return;
        }
#endif
        std::allocator<T>().deallocate(block, n);
    }
    template <class U> bool operator==(const PageAllocator<U>&) const noexcept { return true; }

private:
    static constexpr std::size_t kLeast = (std::size_t{1} << 17) / sizeof(T);  // from 128 KiB on
};

// A vector for a table that may be large.
template <class T> using PageVector = std::vector<T, PageAllocator<T>>;

// Memory for many small lists that grow, all given back at once with the pool:
// freed one by one, they would leave an allocator with pages that are nearly
// empty. A block that a list gives back is used again for lists of its size;
// sizes are powers of two. Blocks from kPage on come from the system alone.
class PagePool {
public:
    PagePool() = default;
    PagePool(const PagePool&) = delete;
    PagePool& operator=(const PagePool&) = delete;

    void* take(std::size_t bytes)
    {
        const std::size_t size = std::bit_ceil(std::max(bytes, sizeof(Free)));
        if (size >= kPage)
            return large_.allocate(size);
        Free*& first = free_[static_cast<std::size_t>(std::countr_zero(size))];
        if (first != nullptr) {
            Free* const block = first;
            first = block->next;
            return block;
        }
        if (pages_.empty() || used_ + size > kPage) {
            pages_.emplace_back(kPage);
            used_ = 0;
        }
        void* const block = pages_.back().data() + used_;
        used_ += size;
        return block;
    }
    void give(void* block, std::size_t bytes) noexcept
    {
        const std::size_t size = std::bit_ceil(std::max(bytes, sizeof(Free)));
        if (size >= kPage) {
            large_.deallocate(static_cast<std::byte*>(block), size);
            return;
        }
        Free*& first = free_[static_cast<std::size_t>(std::countr_zero(size))];
        first = new (block) Free{first};
    }

private:
    struct Free {
        Free* next;
    };
    static constexpr std::size_t kPage = std::size_t{1} << 20;

    PageAllocator<std::byte> large_;
    std::vector<PageVector<std::byte>> pages_;
    std::size_t used_ = 0;                                           // bytes of the last page
    std::array<Free*, std::size_t{std::countr_zero(kPage)}> free_{};  // by the logarithm of the size
};

template <class T> class PoolAllocator {
public:
    using value_type = T;

    explicit PoolAllocator(PagePool& pool) : pool_(&pool) {}
    template <class U> PoolAllocator(const PoolAllocator<U>& other) noexcept : pool_(other.pool_) {}

    T* allocate(std::size_t n) { return static_cast<T*>(pool_->take(n * sizeof(T))); }
    void deallocate(T* block, std::size_t n) noexcept { pool_->give(block, n * sizeof(T)); }
    template <class U> bool operator==(const PoolAllocator<U>& other) const noexcept { return pool_ == other.pool_; }

private:
    template <class U> friend class PoolAllocator;

    PagePool* pool_;
};

// A list that takes its memory from a pool, which must outlive it.
template <class T> using PoolVector = std::vector<T, PoolAllocator<T>>;

}  // namespace flz::detail
