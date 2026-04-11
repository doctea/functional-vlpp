// vlpp_arena.h — bump-pointer arena allocator for functional-vlpp vl::Object allocations
//
// ---------------------------------------------------------------------------
// Problem
// ---------------------------------------------------------------------------
// Every `Func<R(TArgs...)>` construction allocates heap objects via `new`:
//   1. A StaticInvoker / MemberInvoker / ObjectInvoker   (the callable itself)
//   2. A reference counter `vint`                        (Ptr<> bookkeeping)
//
// On Teensy 4.x with EXTMEM, each individual `new` traverses the EXTMEM
// heap free-list over slow PSRAM — badly painful when hundreds of Func<>
// objects are built at startup (e.g. menu / settings callbacks).
//
// ---------------------------------------------------------------------------
// Solution: two optimisations combined
// ---------------------------------------------------------------------------
// 1. ARENA ALLOCATION — a global bump-pointer arena is registered with
//    vlpp_set_arena().  vl::Object overrides operator new / operator delete,
//    so every Invoker allocation is a fast pointer-bump instead of a
//    free-list walk.  When no arena is registered the override falls back to
//    ::operator new, so the library works unchanged on any platform.
//
// 2. EMBEDDED REFERENCE COUNTER — vl::Object gains a `_refCounter` member
//    (4 bytes).  A partial specialisation of ReferenceCounterOperator<T>
//    for Object-derived types returns &reference->_refCounter instead of
//    allocating a separate `new vint(0)`.  This eliminates the second heap
//    allocation entirely.
//
// Net result: each Func<> construction → exactly ONE arena bump instead of
// two heap traversals.
//
// ---------------------------------------------------------------------------
// Platform-specific patterns
// ---------------------------------------------------------------------------
//
// ── RP2040/RP2350 / desktop (fast heap) ─────────────────────────────────────
//
//   // Optional — reduces fragmentation even on fast heaps:
//   static VLPP_Arena<4096> vlpp_arena;
//   vlpp_set_arena(&vlpp_arena);
//
// ── Teensy 4.x with EXTMEM (slow PSRAM heap) ────────────────────────────────
//
//   Keep the arena *metadata* (buf + capacity + used, ~12 bytes) in fast DTCM
//   while the actual Invoker objects live in EXTMEM.
//
//   EXTMEM static char vlpp_pool[4096];              // buffer in EXTMEM
//   static VLPP_ArenaBase vlpp_arena(vlpp_pool, sizeof(vlpp_pool)); // meta in DTCM
//   // Then before creating any Func<> objects:
//   vlpp_set_arena(&vlpp_arena);
//
//   Result: N heap traversals → 1 EXTMEM allocation + N fast pointer bumps.
//
// ── If DTCM is also scarce ───────────────────────────────────────────────────
//
//   EXTMEM static VLPP_Arena<4096> vlpp_arena;       // everything in EXTMEM
//   vlpp_set_arena(&vlpp_arena);
//
//   Even here: one slow heap scan instead of N, because bump-pointer
//   bookkeeping accesses vlpp_arena.used over PSRAM for N small reads/writes
//   versus N full free-list traversals.
//
// ---------------------------------------------------------------------------
// Sizing
// ---------------------------------------------------------------------------
//   vlpp_arena_size_for<T>(N) — constexpr bytes for N objects of type T,
//   accounting for alignment padding.  Add together for a mixed pool:
//
//   EXTMEM static char vlpp_pool[
//       vlpp_arena_size_for<vl::internal_invokers::StaticInvoker<void()>>(100) +
//       vlpp_arena_size_for<vl::internal_invokers::ObjectInvoker<MyLambda,void>>(200)];
//
//   In practice, estimating generously (e.g. 64 bytes × number of Func<>
//   objects) is simpler and wastes little EXTMEM.
//
//   Print actual usage after setup to tune:
//   Serial.printf("vlpp arena: %u / %u bytes used\n",
//                 vlpp_arena.bytes_used(), vlpp_arena.capacity);
//
// ---------------------------------------------------------------------------
// Notes
// ---------------------------------------------------------------------------
// * Because the counter is NOW embedded in Object, there is ZERO separate
//   counter allocation — this is transparent to existing code.
// * operator delete is a no-op for arena-owned pointers (verified by address
//   range); heap-allocated pointers continue to call ::operator delete.
// * The arena is NOT thread-safe.  Call vlpp_set_arena() and construct all
//   Func<> objects from a single thread / setup() only.
// * VLPP_ArenaBase::make<T>() uses placement `::new(mem) T(...)`.  Do NOT
//   combine it with the VCZH_CHECK_MEMORY_LEAKS debug-new macro, which
//   alters the `new` keyword in ways incompatible with placement new.
//   The automatic Object::operator new path is not affected.

#pragma once
#include <stddef.h>

// ---------------------------------------------------------------------------
// Compile-time size helper
// ---------------------------------------------------------------------------
template<typename T>
constexpr size_t vlpp_arena_size_for(size_t n) {
    constexpr size_t align  = alignof(T);
    constexpr size_t padded = (sizeof(T) + align - 1u) & ~(align - 1u);
    return padded * n;
}

// ---------------------------------------------------------------------------
// VLPP_ArenaBase — type-erased bump allocator over an external byte buffer
// ---------------------------------------------------------------------------
// Construct with a pointer to any buffer (DTCM, EXTMEM, BSS …) and its size.
// The struct itself is only ~12 bytes; keep it in fast RAM on Teensy.
struct VLPP_ArenaBase {
    char*  buf;
    size_t capacity;
    size_t used;

    // Construct over an externally-owned buffer (e.g. EXTMEM char pool[]).
    VLPP_ArenaBase(char* b, size_t cap) : buf(b), capacity(cap), used(0) {}

    // Low-level aligned allocation.  Returns nullptr if out of space.
    void* allocate(size_t sz, size_t align_req = sizeof(void*)) {
        size_t aligned = (used + align_req - 1u) & ~(align_req - 1u);
        if (aligned + sz > capacity) return nullptr;
        void* p = buf + aligned;
        used = aligned + sz;
        return p;
    }

    // Returns true when p was allocated from this arena (checked by range).
    bool owns(const void* p) const {
        return p >= static_cast<const void*>(buf) &&
               p <  static_cast<const void*>(buf + used);
    }

    // Explicit typed allocation — useful outside of the operator new path.
    // Prefer the automatic Object::operator new path for vl::Object-derived types.
    // WARNING: do NOT use when VCZH_CHECK_MEMORY_LEAKS is defined (see header).
    template<typename T, typename... Args>
    T* make(Args&&... args) {
        void* mem = allocate(sizeof(T), alignof(T));
        if (!mem) {
#if defined(Serial)
            if (Serial)
                Serial.printf(
                    "VLPP_Arena: out of space allocating %u bytes (%u/%u used)\n",
                    (unsigned)sizeof(T), (unsigned)used, (unsigned)capacity);
#endif
            return nullptr;
        }
        // Use global-scope placement new to avoid any `#define new` override.
        return ::new (mem) T(static_cast<Args&&>(args)...);
    }

    // Discard all allocations (objects are NOT destructed).
    void reset() { used = 0; }

    size_t bytes_used() const { return used; }
    size_t bytes_free() const { return capacity > used ? capacity - used : 0u; }
};

// ---------------------------------------------------------------------------
// VLPP_Arena<N> — owns its backing storage inline
// ---------------------------------------------------------------------------
// For platforms where inline storage is fine (RP2350, desktop, etc.).
// On Teensy, declaring EXTMEM puts the struct AND its storage in PSRAM.
// Prefer the separate buffer + VLPP_ArenaBase pattern for DTCM metadata.
template<size_t N>
struct VLPP_Arena : VLPP_ArenaBase {
    char _storage[N];
    VLPP_Arena() : VLPP_ArenaBase(_storage, N) {}
    static constexpr size_t CAPACITY = N;
};

// ---------------------------------------------------------------------------
// Global arena registration — used by vl::Object::operator new / delete
// ---------------------------------------------------------------------------
// Uses the "static member of a template" trick for a header-only global that
// works in C++11/14 without requiring C++17 inline variables.
// The template parameter is unused (defaulted to void); it forces the compiler
// to emit exactly one definition across all translation units.
template<typename = void>
struct _VlppArenaHolder {
    static VLPP_ArenaBase* ptr;
};
template<typename T>
VLPP_ArenaBase* _VlppArenaHolder<T>::ptr = nullptr;

// Convenience macro so existing code can write _vlpp_arena without changes.
#define _vlpp_arena (_VlppArenaHolder<>::ptr)

// Register the arena to use for all vl::Object allocations.
// Pass nullptr to disable and fall back to ::operator new.
// Call this BEFORE constructing any vl::Func<> objects.
inline void vlpp_set_arena(VLPP_ArenaBase* arena) {
    _vlpp_arena = arena;
}
