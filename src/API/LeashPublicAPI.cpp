#include "LeashPublicAPI.h"

#include <atomic>
#include <string>

#include "../Leash/LeashManager.h"
#include "../PCH.h"

namespace LeashFramework::API {
    namespace {
        using Records = std::vector<LeashRecord>;

        std::atomic<std::shared_ptr<const Records>>& Published() {
            static std::atomic<std::shared_ptr<const Records>> published{std::make_shared<const Records>()};
            return published;
        }

        [[nodiscard]] const char* AnchorName(std::uint8_t a_anchorKind) {
            switch (a_anchorKind) {
                case 0:
                    return "hand";
                case 1:
                    return "bone";
                default:
                    return "world";
            }
        }

        [[nodiscard]] std::string SnapshotJSON() {
            const auto records = Snapshot();
            std::string json{"["};
            for (std::size_t index = 0; index < records->size(); ++index) {
                const auto& record = (*records)[index];
                if (index > 0) {
                    json += ',';
                }
                json += std::format(R"({{"holder":{},"leashed":{},"anchor":"{}","min":{:.1f},"max":{:.1f}}})", record.holderFormID, record.leashedFormID, AnchorName(record.anchorKind),
                    record.minLength, record.maxLength);
            }
            json += ']';
            return json;
        }
    }  // namespace

    void Publish(std::vector<LeashRecord> a_records) { Published().store(std::make_shared<const Records>(std::move(a_records)), std::memory_order_release); }

    std::shared_ptr<const std::vector<LeashRecord>> Snapshot() { return Published().load(std::memory_order_acquire); }
}  // namespace LeashFramework::API

extern "C" {
// Bumped whenever an export is added or its signature changes. Consumers resolve this first
// and refuse to bind anything they were not compiled to understand.
__declspec(dllexport) int LeashPublicGetVersion() { return 1; }

// Writes the published snapshot as JSON into a_buffer and returns the length written, or the
// length that would have been needed when a_buffer is too small (nothing is written then).
// Returns -1 on bad arguments. Safe from any thread.
//
// [{"holder":<formID>,"leashed":<formID>,"anchor":"hand"|"bone"|"world","min":<f>,"max":<f>}]
// A holder of 0 with anchor "world" is a leash tied to a fixed point rather than to an actor.
__declspec(dllexport) int LeashPublicGetLeashesJSON(char* a_buffer, int a_size) {
    if (!a_buffer || a_size <= 0) {
        return -1;
    }

    try {
        const auto json = LeashFramework::API::SnapshotJSON();
        const auto needed = static_cast<int>(json.size());
        if (needed >= a_size) {
            return needed;
        }
        std::memcpy(a_buffer, json.data(), json.size());
        a_buffer[json.size()] = '\0';
        return needed;
    } catch (...) {
        return -1;
    }
}

// Runs a leash from one of a_holderFormID's hands to leash bones on a_leashedFormID. The leashed
// actor must already be wearing a mesh carrying those bones — this applies the leash, it does not
// equip anything. Game thread only, like every other way into LeashManager.
__declspec(dllexport) bool LeashPublicApplyLeashToHand(std::uint32_t a_holderFormID, std::uint32_t a_leashedFormID, const char* a_parentBone, const char* a_leashBoneMatch, float a_minLength,
    float a_maxLength, bool a_rightHand, bool a_persistent) {
    auto* holder = RE::TESForm::LookupByID<RE::Actor>(a_holderFormID);
    auto* leashed = RE::TESForm::LookupByID<RE::Actor>(a_leashedFormID);
    if (!holder || !leashed || !a_parentBone || !a_leashBoneMatch) {
        return false;
    }
    return LeashFramework::LeashManager::GetSingleton().ApplyToHand(holder, leashed, a_parentBone, a_leashBoneMatch, a_minLength, a_maxLength, a_persistent, a_rightHand);
}

// Cuts every leash this actor is on either end of, including one tied to a world position.
// Game thread only.
__declspec(dllexport) bool LeashPublicUnleashAll(std::uint32_t a_actorFormID) {
    auto* actor = RE::TESForm::LookupByID<RE::Actor>(a_actorFormID);
    return actor && LeashFramework::LeashManager::GetSingleton().UnleashAll(actor);
}
}  // extern "C"
