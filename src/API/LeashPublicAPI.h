#pragma once

#include <cstdint>
#include <memory>
#include <vector>

namespace LeashFramework::API {
    // What one live leash looks like to another plugin. Deliberately flat: everything crossing
    // the DLL boundary below is a C scalar, so a consumer built against a different toolchain
    // still reads the same bytes.
    struct LeashRecord {
        std::uint32_t holderFormID{};   // 0 when the leash is tied to a point in the world
        std::uint32_t leashedFormID{};
        std::uint8_t anchorKind{};      // 0 hand, 1 bone, 2 world position
        float minLength{};
        float maxLength{};
    };

    // Runtime leash state is main-thread owned, so readers on other threads cannot walk it.
    // LeashManager publishes a copy here whenever the set changes; Snapshot() hands out that
    // copy, which is immutable and lives as long as its shared_ptr does.
    void Publish(std::vector<LeashRecord> a_records);
    [[nodiscard]] std::shared_ptr<const std::vector<LeashRecord>> Snapshot();
}
