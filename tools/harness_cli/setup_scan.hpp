#ifndef HARNESS_CLI_SETUP_SCAN_HPP
#define HARNESS_CLI_SETUP_SCAN_HPP

#include <algorithm>
#include <set>
#include <nlohmann/json.hpp>

namespace harness::cli {

inline bool has_setup_sample(const nlohmann::json& domain) {
    if (!domain.contains("topics") || !domain["topics"].is_array()) return false;
    for (const auto& topic : domain["topics"]) {
        const auto name = topic.value("name", "");
        // Every ROS node can advertise these without publishing robot data.
        // Even a CLI daemon log message must not win domain selection.
        if (name == "/rosout" || name == "/parameter_events") continue;
        if (topic.contains("sample") && topic["sample"].is_object() &&
            topic["sample"].value("status", "") == "captured") return true;
    }
    return false;
}

// Scan the complete supported range unless an isolated confirmation captures
// application data. The scan callback supplies DDS discovery; keeping this
// orchestration independent of ROS also permits deterministic regression tests.
template <class Scan, class Progress>
void discover_setup_domains(nlohmann::json& inventory, int parallelism,
                            Scan&& scan, Progress&& progress) {
    using Json = nlohmann::json;
    inventory["scan"]["rejected_domain_ids"] = Json::array();
    for (int first = 0; first <= 232; first += parallelism) {
        const int last = std::min(232, first + parallelism - 1);
        const auto batch = scan(first, last, parallelism, false);
        if (inventory["ros"].is_null()) inventory["ros"] = batch["ros"];
        if (inventory["device"].is_null()) inventory["device"] = batch["device"];
        inventory["scan"]["searched_through_domain_id"] = last;
        progress(batch, first, last);

        std::set<int> candidates;
        for (const auto& id : batch["available_domain_ids"])
            if (id.is_number_integer()) candidates.insert(id.template get<int>());
        for (const int domain_id : candidates) {
            const auto confirmation = scan(domain_id, domain_id, 1, true);
            if (!confirmation.contains("domains") || confirmation["domains"].empty())
                continue;
            const auto& domain = confirmation["domains"].front();
            if (!has_setup_sample(domain)) {
                inventory["scan"]["rejected_domain_ids"].push_back(domain_id);
                // Preserve per-topic errors if the entire sweep fails. On
                // success only the selected domain enters the setup profile.
                inventory["available_domain_ids"].push_back(domain_id);
                inventory["domains"].push_back(domain);
                continue;
            }
            inventory["ros"] = confirmation["ros"];
            inventory["device"] = confirmation["device"];
            inventory["available_domain_ids"] = Json::array({domain_id});
            inventory["domains"] = Json::array({domain});
            inventory["scan"]["selected_domain_id"] = domain_id;
            return;
        }
    }
}

} // namespace harness::cli

#endif
