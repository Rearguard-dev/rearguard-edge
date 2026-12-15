#include "setup_scan.hpp"
#include <iostream>
#include <map>
#include <stdexcept>
#include <tuple>
#include <vector>

using Json = nlohmann::json;
using harness::cli::discover_setup_domains;

namespace {
void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

Json topic(const char* name, const char* status, const char* error = "") {
    return {{"name", name}, {"sample", {{"status", status}, {"error", error}}}};
}

Json domain(int id, Json topics) {
    return {{"domain_id", id}, {"topics", topics}};
}

struct Fixture {
    Json inventory{{"scan", Json::object()}, {"domains", Json::array()},
                   {"available_domain_ids", Json::array()},
                   {"ros", nullptr}, {"device", nullptr}};
    std::map<int, Json> graphs;
    std::map<int, Json> confirmations;
    std::vector<std::tuple<int, int, int, bool>> calls;
    std::vector<std::pair<int, int>> progress;

    void run(int parallelism = 16) {
        discover_setup_domains(inventory, parallelism,
            [&](int first, int last, int count, bool confirmation) {
                check(first >= 0 && last <= 232, "scan left supported domain range");
                calls.emplace_back(first, last, count, confirmation);
                const auto& source = confirmation ? confirmations : graphs;
                Json result{{"domains", Json::array()},
                            {"available_domain_ids", Json::array()},
                            {"ros", {{"distro", "jazzy"}}}, {"device", {{"test", true}}}};
                for (const auto& [id, snapshot] : source) {
                    if (id < first || id > last) continue;
                    result["available_domain_ids"].push_back(id);
                    result["domains"].push_back(snapshot);
                }
                return result;
            },
            [&](const Json&, int first, int last) { progress.emplace_back(first, last); });
    }
};

void daemon_before_robot() {
    // Reproduce the reported domain-0 daemon, then a robot in a later batch.
    // Exercise captured infrastructure messages too: logs are not robot data.
    for (const auto* status : {"timeout", "captured"}) {
        Fixture f;
        f.graphs[0] = domain(0, {topic("/rosout", status), topic("/parameter_events", status)});
        f.graphs[71] = domain(71, {topic("/joint_states", "captured")});
        f.confirmations = f.graphs;
        f.run();
        check(f.inventory["scan"]["selected_domain_id"] == 71, "daemon blocked robot discovery");
        check(f.inventory["scan"]["rejected_domain_ids"] == Json::array({0}), "missing daemon diagnostic");
        check(f.inventory["domains"].size() == 1 && f.inventory["domains"][0]["domain_id"] == 71,
              "rejected domain leaked into selected inventory");
        check(f.inventory["available_domain_ids"] == Json::array({71}), "incorrect selected domain IDs");
        check(f.progress.size() == 5 && f.progress.back().second == 79, "search did not reach robot batch");
    }
}

void confirmation_must_capture() {
    Fixture f;
    f.graphs[2] = domain(2, {topic("/joint_states", "captured")});
    f.graphs[3] = domain(3, {topic("/camera/image/compressed", "captured")});
    f.confirmations = f.graphs;
    f.confirmations[2] = domain(2, {topic("/joint_states", "timeout")});
    f.run();
    check(f.inventory["scan"]["selected_domain_id"] == 3, "stale locator sample selected a silent graph");
    check(f.progress.size() == 1, "did not stop after confirmed data in the same batch");
    check(f.calls.size() == 3 && std::get<2>(f.calls.back()) == 1 && std::get<3>(f.calls.back()),
          "confirmation was not isolated");
}

void upper_bound_and_disappearing_graph() {
    for (const int parallelism : {16, 32}) {
        Fixture f;
        f.graphs[0] = domain(0, {topic("/joint_states", "captured")});
        // Domain 0 disappears between the locator and isolated confirmation.
        f.graphs[232] = domain(232, {topic("/joint_states", "captured")});
        f.confirmations[232] = f.graphs[232];
        f.run(parallelism);
        check(f.inventory["scan"]["selected_domain_id"] == 232, "last supported domain was skipped");
        check(f.progress.size() == (parallelism == 16 ? 15U : 8U) &&
              f.progress.back() == std::pair{224, 232}, "incorrect final batch");
    }
}

void robot_on_domain_zero() {
    Fixture f;
    f.graphs[0] = domain(0, {topic("/joint_states", "captured")});
    f.confirmations = f.graphs;
    f.run();
    check(f.inventory["scan"]["selected_domain_id"] == 0 && f.progress.size() == 1,
          "real application data on domain zero was rejected");
}

void failed_sweep_preserves_errors() {
    Fixture f;
    f.graphs[0] = domain(0, {topic("/rosout", "timeout")});
    f.graphs[71] = domain(71, {topic("/joint_states", "unavailable", "typesupport missing")});
    f.confirmations = f.graphs;
    f.run();
    check(!f.inventory["scan"].contains("selected_domain_id"), "silent graphs marked successful");
    check(f.inventory["scan"]["searched_through_domain_id"] == 232, "failed sweep stopped early");
    check(f.inventory["domains"][1]["topics"][0]["sample"]["error"] == "typesupport missing",
          "failed sweep lost capture diagnostics");
}

void empty_sweep() {
    Fixture f;
    f.run(1);
    check(f.calls.size() == 233 && f.progress.size() == 233, "serial sweep missed domains");
    check(f.inventory["domains"].empty() && !f.inventory["scan"].contains("selected_domain_id"),
          "empty sweep fabricated a domain");
}

void malformed_samples_do_not_select_a_domain() {
    using harness::cli::has_setup_sample;
    check(!has_setup_sample(Json::object()), "missing topics selected a domain");
    check(!has_setup_sample({{"topics", Json::object()}}), "non-array topics selected a domain");
    const Json malformed = Json::array({nullptr, 42, "topic",
        {{"sample", {{"status", "captured"}}}},
        {{"name", nullptr}, {"sample", {{"status", "captured"}}}},
        {{"name", 42}, {"sample", {{"status", "captured"}}}},
        topic("", "captured"), {{"name", "/joint_states"}},
        {{"name", "/joint_states"}, {"sample", nullptr}},
        {{"name", "/joint_states"}, {"sample", Json::object()}},
        {{"name", "/joint_states"}, {"sample", {{"status", true}}}}});
    check(!has_setup_sample({{"topics", malformed}}), "malformed sample selected a domain");
    auto mixed = malformed;
    mixed.push_back(topic("/joint_states", "captured"));
    check(has_setup_sample({{"topics", mixed}}), "malformed entries hid valid robot data");
}
} // namespace

int main() {
    try {
        daemon_before_robot();
        confirmation_must_capture();
        upper_bound_and_disappearing_graph();
        robot_on_domain_zero();
        failed_sweep_preserves_errors();
        empty_sweep();
        malformed_samples_do_not_select_a_domain();
        std::cout << "setup scan tests passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
