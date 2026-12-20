#include "capture_context.hpp"
#include "control_topology.hpp"
#include "common.hpp"
#include "critic_features.hpp"
#include "evidence.hpp"
#include "recording.hpp"
#include "execution_sampling.hpp"
#include "observer_queue.hpp"
#include "ros_recovery.hpp"
#ifdef HARNESS_WITH_RECOVERY_ROS
#include "ros_library_recovery.hpp"
#endif
#include "runtime.hpp"
#include "recovery_installation.hpp"
#include "events.hpp"
#include "service.hpp"
#include <algorithm>
#include <array>
#include <bit>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <exception>
#include <fcntl.h>
#include <fstream>
#include <future>
#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rcutils/error_handling.h>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <set>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <sys/file.h>
#include <sys/wait.h>
#include <sys/utsname.h>
#include <thread>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <unistd.h>

namespace harness::observation {
namespace {
using String = std_msgs::msg::String;
struct RosContext {
  rclcpp::Context::SharedPtr value = std::make_shared<rclcpp::Context>();
  explicit RosContext(Ns domain) {
    require(domain >= 0 && domain <= 232, "domain-id must be within 0..232");
    rclcpp::InitOptions init;
    init.set_domain_id(static_cast<std::size_t>(domain));
    value->init(0, nullptr, init);
  }
  ~RosContext() {
    if (rclcpp::ok(value))
      value->shutdown("scan/session complete");
  }
};
struct SessionLock {
  int fd;
  explicit SessionLock(const fs::path &session)
      : fd(::open((session / "observer.lock").c_str(), O_CREAT | O_WRONLY,
                  0600)) {
    require(fd >= 0, "cannot open observer lock");
    if (::flock(fd, LOCK_EX | LOCK_NB) != 0) {
      ::close(fd);
      throw std::runtime_error("observer already running in this session");
    }
  }
  ~SessionLock() { ::close(fd); }
};
template <class T> T decode(const rclcpp::SerializedMessage &data) {
  T message;
  rclcpp::Serialization<T> codec;
  codec.deserialize_message(&data, &message);
  return message;
}
std::shared_ptr<rclcpp::SerializedMessage> serialize(const String &message) {
  auto data = std::make_shared<rclcpp::SerializedMessage>();
  rclcpp::Serialization<String> codec;
  codec.serialize_message(&message, data.get());
  return data;
}
String string_message(const Json &value) {
  String message;
  message.data = value.dump();
  return message;
}
Ns stamp(const builtin_interfaces::msg::Time &value) {
  return static_cast<Ns>(value.sec) * 1000000000LL + value.nanosec;
}
bool finite(const std::vector<double> &values) {
  return std::all_of(values.begin(), values.end(),
                     [](double v) { return std::isfinite(v); });
}
Json json_numbers(const std::vector<double> &values) {
  Json result = Json::array();
  for (const auto value : values)
    result.push_back(std::isfinite(value) ? Json(value) : Json(nullptr));
  return result;
}
template <class T> T decode_bytes(const std::vector<std::uint8_t> &bytes) {
  rclcpp::SerializedMessage serialized(bytes.size());
  auto &raw = serialized.get_rcl_serialized_message();
  require(raw.buffer_capacity >= bytes.size(), "serialized message allocation failed");
  std::memcpy(raw.buffer, bytes.data(), bytes.size());
  raw.buffer_length = bytes.size();
  return decode<T>(serialized);
}
std::vector<double> ordered(const std::vector<std::string> &names,
                            const std::vector<double> &values,
                            const std::vector<std::string> &order) {
  if (values.empty()) return {};
  require(names.size() == values.size(), "JointState field size mismatch");
  std::map<std::string, std::size_t> indexes;
  for (std::size_t i = 0; i < names.size(); ++i)
    require(indexes.emplace(names[i], i).second, "duplicate JointState name");
  std::vector<double> result;
  result.reserve(order.size());
  for (const auto &name : order) {
    require(indexes.contains(name), "JointState is missing bound joint: " + name);
    result.push_back(values[indexes.at(name)]);
  }
  return result;
}
void add_joint(CriticFeatureAccumulator &features,
               const sensor_msgs::msg::JointState &message,
               const std::vector<std::string> &joints) {
  features.joint(ordered(message.name, message.position, joints),
                 ordered(message.name, message.velocity, joints),
                 ordered(message.name, message.effort, joints));
}
void add_image(CriticFeatureAccumulator &features,
               const sensor_msgs::msg::Image &message) {
  const auto channels = message.encoding == "mono8" ? 1U :
      (message.encoding == "rgb8" || message.encoding == "bgr8") ? 3U :
      (message.encoding == "rgba8" || message.encoding == "bgra8") ? 4U : 0U;
  require(channels != 0, "unsupported critic image encoding: " + message.encoding);
  features.image(message.data, message.width, message.height, message.step,
                 channels, message.encoding == "bgr8" ||
                               message.encoding == "bgra8");
}

class ProfileCritic final : public CriticAdapter {
  Json deployment_;
  std::vector<Ns> last_evaluation_;
  std::vector<std::uint64_t> missed_deadlines_;
  Ns epoch_ = -1;
  Json telemetry_ = {{"score_kind", "uncalibrated_cosine_similarity"},
                     {"probability_calibrated", false},
                     {"scores", Json::object()}};

public:
  explicit ProfileCritic(Json deployment) : deployment_(std::move(deployment)) {
    require(deployment_.value("runtime", "") == "proposition_bank_v1" &&
                deployment_.value("encoder", "") == critic_feature_encoder &&
                deployment_.value("executable", false) &&
                deployment_.contains("heads") && deployment_["heads"].is_array(),
            "invalid executable proposition deployment");
    last_evaluation_.assign(deployment_["heads"].size(), -1);
    missed_deadlines_.assign(deployment_["heads"].size(), 0);
  }
  bool ready() const override { return true; }
  bool load(const fs::path &, const Json &, const Json &) override { return false; }
  Json telemetry() const override { return telemetry_; }
  std::optional<Detection> evaluate(const Observations &observations) override {
    if (observations.epoch != epoch_) {
      epoch_ = observations.epoch;
      std::fill(last_evaluation_.begin(), last_evaluation_.end(), -1);
    }
    std::vector<bool> due(deployment_["heads"].size(), false);
    std::uint32_t due_roles = 0;
    const auto evaluation_started = monotonic_ns();
    for (std::size_t i = 0; i < deployment_["heads"].size(); ++i) {
      const auto &head = deployment_["heads"][i];
      if (!head.value("capture_enabled", false)) {
        telemetry_["scores"][head["proposition_id"].get<std::string>()] =
            {{"status", "inactive"}, {"probability", nullptr},
             {"reason", "approved_recovery_required"}};
        continue;
      }
      if (head["centers"].empty()) {
        telemetry_["scores"][head["proposition_id"].get<std::string>()] =
            {{"status", "unknown"}, {"probability", nullptr},
             {"reason", "no_usable_examples"}};
        continue;
      }
      const auto period = static_cast<Ns>(std::llround(
          1e9 / head["scope"]["required_hz"].get<double>()));
      if (last_evaluation_[i] < 0 ||
          observations.receipt_ros_ns - last_evaluation_[i] >= period) {
        if (last_evaluation_[i] >= 0 &&
            observations.receipt_ros_ns - last_evaluation_[i] >
                period + period / 2)
          ++missed_deadlines_[i];
        due[i] = true;
        due_roles |= head["required_roles_mask"].get<std::uint32_t>();
        last_evaluation_[i] = observations.receipt_ros_ns;
      }
    }
    if (due_roles == 0) return std::nullopt;
    CriticFeatureAccumulator features;
    std::map<std::string, Json> topics;
    for (const auto &topic : observations.config["topics"])
      topics[topic["name"].get<std::string>()] = topic;
    std::map<std::string, const ObservationMessage *> latest_images;
    std::array<Ns, 5> role_times{};
    role_times.fill(-1);
    const auto joints =
        observations.config["joint_order"].get<std::vector<std::string>>();
    const auto start = std::max<Ns>(0, observations.receipt_ros_ns - 1000000000LL);
    for (const auto &packet : observations.messages) {
      if (packet.receipt_ros_ns < start || !topics.contains(packet.topic)) continue;
      const auto role = topics.at(packet.topic).value("role", "");
      const auto bit = critic_role_bit(role);
      if ((due_roles & bit) == 0) continue;
      if (bit != 0)
        role_times[static_cast<std::size_t>(std::countr_zero(bit))] =
            packet.receipt_ros_ns;
      if (role == "joint_state")
        add_joint(features,
                  decode_bytes<sensor_msgs::msg::JointState>(*packet.cdr), joints);
      else if (role == "action")
        features.action(
            decode_bytes<std_msgs::msg::Float64MultiArray>(*packet.cdr).data);
      else if (role == "camera")
        latest_images[packet.topic] = &packet;
    }
    for (const auto &[name, packet] : latest_images) {
      (void)name;
      add_image(features, decode_bytes<sensor_msgs::msg::Image>(*packet->cdr));
    }
    std::optional<Detection> best;
    std::map<std::uint32_t,
             std::array<float, critic_embedding_dimensions>> embeddings;
    for (std::size_t i = 0; i < deployment_["heads"].size(); ++i) {
      if (!due[i]) continue;
      const auto &head = deployment_["heads"][i];
      const auto mask = head["required_roles_mask"].get<std::uint32_t>();
      const auto age = static_cast<Ns>(std::llround(
          head["scope"]["max_input_age_ms"].get<double>() * 1e6));
      bool fresh = true;
      for (std::size_t role = 0; role < role_times.size(); ++role)
        if ((mask & (1U << role)) != 0)
          fresh = fresh && role_times[role] >= 0 &&
                  observations.receipt_ros_ns - role_times[role] <= age;
      if (!fresh) {
        telemetry_["scores"][head["proposition_id"].get<std::string>()] =
            {{"status", "insufficient_evidence"}, {"probability", nullptr},
             {"missed_deadlines", missed_deadlines_[i]}};
        continue;
      }
      if (!embeddings.contains(mask)) embeddings[mask] = features.embedding(mask);
      const auto &embedding = embeddings.at(mask);
      float similarity = -1;
      for (const auto &center : head["centers"]) {
        require(center.is_array() && center.size() == embedding.size(),
                "invalid proposition center");
        float dot = 0;
        for (std::size_t d = 0; d < embedding.size(); ++d)
          dot += embedding[d] * center[d].get<float>();
        similarity = std::max(similarity, std::clamp(dot, -1.F, 1.F));
      }
      const auto confidence = (static_cast<double>(similarity) + 1.0) / 2.0;
      telemetry_["scores"][head["proposition_id"].get<std::string>()] =
          {{"status", "score"}, {"similarity", similarity},
           {"confidence_proxy", confidence}, {"probability", nullptr},
           {"threshold", head.value("candidate_threshold", 0.95)},
           {"missed_deadlines", missed_deadlines_[i]},
           {"receipt_ros_ns", observations.receipt_ros_ns}};
      if (confidence < head.value("candidate_threshold", 0.9)) continue;
      if (!best || confidence > best->confidence) {
        best = Detection{deployment_["id"], head["proposition_id"], confidence,
                         10, 5, "trained_critic", deployment_["id"],
                         deployment_.value("deployment_validated", false)};
        best->proposition_id = head["proposition_id"].get<std::string>();
      }
    }
    telemetry_["last_evaluation_us"] =
        static_cast<double>(monotonic_ns() - evaluation_started) / 1000.0;
    telemetry_["deployment_id"] = deployment_["id"];
    return best;
  }
};
std::pair<bool, Json> validate(const Json &topic, const Json &config,
                               const rclcpp::SerializedMessage &data,
                               std::vector<double> *activity_values = nullptr) {
  const auto type = topic["type"].get<std::string>();
  const auto joints = config["joint_order"].get<std::vector<std::string>>();
  if (type == "sensor_msgs/msg/JointState") {
    const auto m = decode<sensor_msgs::msg::JointState>(data);
    bool valid = m.name.size() == m.position.size();
    std::map<std::string, double> positions;
    for (std::size_t i = 0; i < std::min(m.name.size(), m.position.size());
         ++i) {
      if (positions.contains(m.name[i]))
        valid = false;
      positions[m.name[i]] = m.position[i];
    }
    for (const auto &joint : joints)
      valid =
          valid && positions.contains(joint) && std::isfinite(positions[joint]);
    if (valid && activity_values)
      for (const auto &joint:joints) activity_values->push_back(positions.at(joint));
    return {valid, stamp(m.header.stamp)};
  }
  if (type == "std_msgs/msg/Float64MultiArray") {
    const auto m = decode<std_msgs::msg::Float64MultiArray>(data);
    if (activity_values) *activity_values=m.data;
    return {m.data.size() == joints.size() && finite(m.data), nullptr};
  }
  if (type == "trajectory_msgs/msg/JointTrajectory") {
    const auto m = decode<trajectory_msgs::msg::JointTrajectory>(data);
    bool valid = m.joint_names == joints && !m.points.empty();
    for (const auto &point : m.points)
      valid = valid && point.positions.size() == joints.size() &&
              finite(point.positions) && finite(point.velocities) &&
              finite(point.accelerations) && finite(point.effort);
    if (valid && activity_values) *activity_values=m.points.back().positions;
    return {valid, stamp(m.header.stamp)};
  }
  if (type == "sensor_msgs/msg/CompressedImage") {
    // Generic ROS subscriptions have already matched this payload against the
    // configured CompressedImage type. Some rmw/type-support combinations can
    // still reject a second typed C++ deserialization even while the same CDR
    // stream is readable by rosbag2 and the render worker. Capture liveness is
    // therefore based on a non-empty serialized message and its receipt time;
    // the recording/index/render pipeline remains responsible for full image
    // decoding and will surface a modality-specific error if the payload is bad.
    const auto &bytes = data.get_rcl_serialized_message();
    return {bytes.buffer != nullptr && bytes.buffer_length > 4, nullptr};
  }
  const auto m = decode<sensor_msgs::msg::Image>(data);
  return {m.width > 0 && m.height > 0 &&
              m.data.size() == static_cast<std::size_t>(m.height) * m.step,
          stamp(m.header.stamp)};
}
// Each preloaded route owns its executor state. ProfileRuntime alone arbitrates
// acquisition, so independent recipes never publish competing robot commands.
class RosRecoveryRoute final : public ControllerAdapter {
  RosControllerAuthority authority_;
  std::unique_ptr<ControllerAdapter> executor_;
  SwitchingRecoveryController controller_;
  static std::unique_ptr<ControllerAdapter> executor(const std::shared_ptr<rclcpp::Context> &context) {
#ifdef HARNESS_WITH_RECOVERY_ROS
    return make_ros_recovery_executor(context);
#else
    return std::make_unique<RosTrajectoryRecovery>(context);
#endif
  }
public:
  explicit RosRecoveryRoute(const std::shared_ptr<rclcpp::Context> &context)
      : authority_(context), executor_(executor(context)), controller_(authority_, *executor_) {}
  bool ready() const override { return controller_.ready(); }
  bool prepare(const fs::path &path, const Json &binding, const Json &contract) override { return controller_.prepare(path, binding, contract); }
  bool begin() override { return controller_.begin(); }
  bool can_begin() const override { return controller_.can_begin(); }
  std::string poll() override { return controller_.poll(); }
  bool resume() override { return controller_.resume(); }
  bool hold(const std::string &reason) override { return controller_.hold(reason); }
  void observe(const Observations &v, double now) override { controller_.observe(v, now); }
  Handback prepare_handback(const Json &v) override { return controller_.prepare_handback(v); }
  Json telemetry() const override { return controller_.telemetry(); }
};
class Observer {
  Options options_;
  fs::path session_;
  Json config_;
  SessionLock lock_;
  std::string id_ = unique_id(), prefix_ = "/rearguard/observation/s_" + id_;
  Evidence evidence_;
  std::unique_ptr<Store> store_;
  CriticInferencePlaceholder no_inference_, runtime_critic_;
  CriticAdapter *inference_ = &no_inference_;
  std::unique_ptr<ProfileCritic> profile_critic_;
  std::unique_ptr<CriticAdapter> learned_critic_;
  bool physical_critic_=false;
  Json physical_definitions_=Json::object();
  Ns physical_status_written_=-1;
  Ns coverage_started_monotonic_=0, coverage_started_wall_=0;
  Json learned_context_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Context::SharedPtr context_;
  std::unique_ptr<ControlTopologyMonitor> control_topology_;
  std::unique_ptr<ProfileRuntime> runtime_;
  std::unique_ptr<Recording> writer_;
  std::unique_ptr<ExecutionSampler> sampler_;
  rclcpp::Publisher<String>::SharedPtr events_, replies_, profiles_;
  rclcpp::Publisher<String>::SharedPtr enforcement_leases_;
  Json lease_installation_;
  Ns lease_revision_ = -1;
  std::vector<rclcpp::GenericSubscription::SharedPtr> subscriptions_;
  rclcpp::Subscription<String>::SharedPtr requests_;
  rclcpp::TimerBase::SharedPtr critic_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  ObserverQueue inbox_;
  std::optional<Ns> dispatch_ros_, dispatch_monotonic_;
  std::map<std::string, Ns> counts_, last_wall_, detection_marks_;
  std::map<std::string, std::pair<std::string, Json>> responses_;
  std::deque<std::string> response_order_;
  std::set<std::string> announced_;
  std::deque<ObservationMessage> history_;
  std::size_t raw_bytes_ = 0;
  Json published_revision_ = nullptr;
  std::ofstream journal_;

  void publish_coverage() {
    if (!store_ || !coverage_started_monotonic_) return;
    try {
      const auto directory=store_->root/"observation-coverage";
      fs::create_directories(directory);
      // Each observer owns its journal; simultaneous sessions never overwrite one another.
      // Only persisted elapsed time counts, so a crashed observer cannot accrue uptime.
      atomic_json(directory/(id_+".json"),
                  {{"profile_id",store_->snapshot_shared()->at("profile_id")},
                   {"start_ms",coverage_started_wall_/1000000},
                   {"end_ms",(coverage_started_wall_+monotonic_ns()-coverage_started_monotonic_)/1000000}});
    } catch (const std::exception &) {
      // Optional uptime telemetry must not interrupt observation or deactivation.
    }
  }

  void event(const std::string &kind, Json value) {
    const auto receipt=dispatch_ros_.value_or(node_->now().nanoseconds());
    value.update({{"kind", kind},
                  {"receipt_ros_ns", receipt},
                  {"wall_ns", wall_ns()}});
    journal_ << value.dump() << '\n';
    journal_.flush();
    require(journal_.good(), "event journal write failed");
    const int journal_fd =
        ::open((session_ / "events.jsonl").c_str(), O_RDONLY);
    require(journal_fd >= 0, "cannot synchronize event journal");
    const int sync_result = ::fsync(journal_fd);
    ::close(journal_fd);
    require(sync_result == 0, "event journal fsync failed");
    auto message = string_message(value);
    writer_->write(prefix_ + "/events", "std_msgs/msg/String",
                   serialize(message), receipt,
                   evidence_.state["epoch"].get<Ns>());
    events_->publish(message);
    const bool failed = kind.find("failed") != std::string::npos ||
                        kind.find("skipped") != std::string::npos ||
                        (value.contains("ok") && value["ok"] == false);
    record_event("observer", kind, failed ? "failure" : "success", value);
    std::cout << value.dump(2) << std::endl;
  }
  void tick() {
    const auto old_epoch = evidence_.state["epoch"];
    evidence_.tick(dispatch_ros_.value_or(node_->now().nanoseconds()));
    if (old_epoch != evidence_.state["epoch"]) {
      if (sampler_) sampler_->reset();
      history_.clear();
      raw_bytes_ = 0;
      detection_marks_.clear();
      if (runtime_ &&
          (runtime_->status == "nominal" || runtime_->status == "recovering"))
        event("runtime",
              {{"transition", runtime_->fallback("ROS clock reset")}});
    }
  }
  void receive(const Json &topic,
               const std::shared_ptr<rclcpp::SerializedMessage> &data) {
    tick();
    const auto now = *evidence_.now;
    const auto name = topic["name"].get<std::string>();
    const auto type = topic["type"].get<std::string>();
    if (type != "rosgraph_msgs/msg/Clock") {
      const auto &bytes = data->get_rcl_serialized_message();
      history_.push_back({name, type,
                          std::make_shared<const std::vector<std::uint8_t>>(
                              bytes.buffer, bytes.buffer + bytes.buffer_length),
                          now});
      raw_bytes_ += bytes.buffer_length;
      while (!history_.empty() &&
             (raw_bytes_ > 16 * 1024 * 1024 ||
              now - history_.front().receipt_ros_ns > 20000000000LL)) {
        raw_bytes_ -= history_.front().cdr->size();
        history_.pop_front();
      }
      bool valid = false;
      Json source = nullptr;
      std::vector<double> activity_values;
      try {
        auto result = validate(topic, config_, *data, sampler_?&activity_values:nullptr);
        valid = result.first;
        source = result.second;
      } catch (const std::exception &) {
      }
      const auto received=dispatch_monotonic_.value_or(monotonic_ns());
      evidence_.sample(name, now, source, received, valid);
      if (sampler_ && valid) {
        try {
          const auto monotonic=received;
          if (topic.value("role","")=="joint_state" && !source.is_null() && source.get<Ns>()>0 &&
              now-source.get<Ns>()>=-100000000LL && now-source.get<Ns>()<=1000000000LL) {
            sampler_->joints(activity_values,monotonic);
          } else if (topic.value("role","")=="action") {
            sampler_->command(activity_values,monotonic);
          }
        } catch (const std::exception &) { /* Sampling must not interrupt observation. */ }
      }
      ++counts_[name];
      last_wall_[name] = received;
    }
    writer_->write(name, type, data, now, evidence_.state["epoch"].get<Ns>());
  }
  Json candidate(const Json &detection) {
    require(store_ != nullptr, "candidate workflow requires --store");
    evidence_.check_live();
    const auto confidence = detection.at("confidence").get<double>();
    require(std::isfinite(confidence) && confidence >= 0 && confidence <= 1,
            "confidence must be between zero and one");
    for (const auto *key : {"detector_id", "evidence_class", "source"})
      required_text(detection.at(key), key);
    const auto key = encoded(
        Json::array({detection["detector_id"], detection["evidence_class"]}));
    const auto cooldown_ms = detection.value("candidate_cooldown_ms", 10000.0);
    require(std::isfinite(cooldown_ms) && cooldown_ms >= 0 && cooldown_ms <= 60000,
            "invalid candidate cooldown");
    require(!detection_marks_.contains(key) ||
                *evidence_.now - detection_marks_[key] >= static_cast<Ns>(cooldown_ms * 1e6),
            "candidate detector is in its ROS cooldown");
    auto canonical_detection = detection;
    canonical_detection["before_s"] = 10.0;
    canonical_detection["after_s"] = 5.0;
    const auto profile = store_->snapshot_shared();
    const auto id = detection.value("proposition_id", detection.value("evidence_class", ""));
    require(!profile->contains("profile_configuration") || profile->at("propositions").contains(id),
            "proposition was removed from the selected profile");
    if (physical_critic_ && profile->contains("profile_configuration")) {
      const auto &proposition=profile->at("propositions").at(id);
      const auto definition=physical_definitions_.value(id,Json::object());
      require(definition.value("definition",std::string{})==proposition.at("description").get<std::string>() &&
        definition.value("context",std::string{})==proposition.at("configuration").value("context",std::string{}),
        "published model definition differs from the selected proposition");
    }
    canonical_detection["execution_mode"] = profile->value("proposition_modes", Json::object()).value(id, profile->contains("proposition_modes") ? "shadow" : "online");
    const auto capture_context = freeze_capture_context(*profile);
    auto &w = evidence_.capture(10.0, 5.0, detection.at("evidence_class"));
    w["capture_context"] = capture_context;
    w.update({{"trigger", "critic_candidate"}, {"detection", canonical_detection}});
    detection_marks_[key] = *evidence_.now;
    return w;
  }
  void request(const String &message) {
    Json id = nullptr, response;
    std::string hash;
    try {
      require(message.data.size() <= 262144, "request too large");
      const auto data = Json::parse(message.data);
      require(data.is_object() && data.value("schema_version", 0) == 1,
              "request requires schema_version 1");
      id = data.at("request_id");
      require(id.is_string() && !id.get<std::string>().empty() &&
                  id.get<std::string>().size() <= 64,
              "invalid request_id");
      hash = digest(data);
      const auto key = id.get<std::string>();
      if (responses_.contains(key)) {
        require(responses_[key].first == hash,
                "request_id already used for different content");
        replies_->publish(string_message(responses_[key].second));
        return;
      }
      tick();
      Json result;
      const auto op = data.at("operation").get<std::string>();
      if (op == "capture" || op == "incident_capture") {
        evidence_.check_live();
        // Workflow incidents have one canonical evidence contract. Keep the
        // T-10s/T+5s window authoritative at the observer boundary so an
        // intermediary cannot silently coerce the numeric request fields.
        const auto before = op == "incident_capture"
                                ? 10.0
                                : data.at("before").get<double>();
        const auto after = op == "incident_capture"
                               ? 5.0
                               : data.at("after").get<double>();
        const auto capture_context = store_
            ? freeze_capture_context(*store_->snapshot_shared(), data.value("capture_context", Json(nullptr)))
            : Json{{"schema_version", 1}, {"status", "partial"},
                   {"missing_fields", Json::array({"profile"})}, {"binding_hash", digest(config_)},
                   {"binding", config_}, {"critic_context", nullptr}};
        auto &window = evidence_.capture(
            before, after,
            required_text(data.at("label"), "label").substr(0, 2000),
            data.value("trigger", Json(nullptr)));
        window["capture_context"] = capture_context;
        window["capture_request_id"] = key;
        result = window;
      } else if (op == "candidate")
        result = candidate({{"detector_id", data.at("detector_id")},
                            {"evidence_class", data.at("evidence_class")},
                            {"confidence", data.at("confidence")},
                            {"before_s", data.at("before")},
                            {"after_s", data.at("after")},
                            {"source", "test_injection"}});
      else if (op == "activate") {
        require(runtime_ != nullptr, "activation requires --store");
        result = runtime_->activate();
      } else if (op == "workflow") {
        require(store_ != nullptr, "workflow requests require --store");
        result = store_->apply(data.at("workflow_request"));
      } else if (op == "promote")
        result = evidence_.promote(data.at("window_id"), data.at("description"),
                                   data.at("operator"));
      else
        throw std::runtime_error("unknown operation");
      atomic_json(session_ / "state.json", evidence_.state);
      event(op, {{"request_id", id}, {"result", result}});
      response = {{"schema_version", 1},
                  {"request_id", id},
                  {"ok", true},
                  {"result", result}};
    } catch (const std::exception &error) {
      response = {{"schema_version", 1},
                  {"request_id", id},
                  {"ok", false},
                  {"error", error.what()}};
    }
    if (id.is_string() && !hash.empty() &&
        !responses_.contains(id.get<std::string>())) {
      const auto key = id.get<std::string>();
      responses_[key] = {hash, response};
      response_order_.push_back(key);
      if (response_order_.size() > 1000) {
        responses_.erase(response_order_.front());
        response_order_.pop_front();
      }
    }
    replies_->publish(string_message(response));
  }
  void status() {
    tick();
    evidence_.expire();
    if (sampler_ && store_) {
      try {
        require(evidence_.last_clock_advance && monotonic_ns()-*evidence_.last_clock_advance<=1000000000LL,
                "execution sampling requires an advancing ROS clock");
        const auto profile_snapshot=store_->snapshot_shared();
        const auto &profile=*profile_snapshot;
        if (const auto selected=sampler_->select(*evidence_.now,dispatch_monotonic_.value_or(monotonic_ns()),wall_ns(),profile,evidence_.state)) {
          auto &window=evidence_.capture(15.,0.,"Unlabeled execution sample");
          window["execution_sample"]=*selected;
          window["trigger"]="activity_sample";
          window["capture_context"]=freeze_capture_context(profile);
        }
        evidence_.state["execution_sampling"]=sampler_->status();
      } catch (const std::exception &error) {
        evidence_.state["execution_sampling"]={{"status","skipped"},{"reason",error.what()}};
      }
    }
    for (const auto &window : evidence_.state["windows"])
      if (window["status"] == "ready" &&
          !announced_.contains(window["id"].get<std::string>())) {
        writer_->close();
        event("window_ready", {{"window_id", window["id"]}});
        if (store_ && !window.contains("execution_sample")) {
          const auto detection = window.value(
              "detection", Json{{"detector_id", "operator"},
                                {"evidence_class", window["label"]},
                                {"confidence", 1.0},
                                {"source", "operator_mark"}});
          try {
            const auto result = store_->apply(
                {{"schema_version", 1},
                 {"request_id",
                  "candidate-" + id_ + "-" + window["id"].get<std::string>()},
                 {"actor", "edge_observer"},
                 {"expected_revision", store_->snapshot_shared()->at("revision")},
                 {"operation", "candidate"},
                 {"payload",
                  {{"window", window},
                   {"detection", detection},
                   {"session_id", id_},
                   {"binding_hash", digest(config_)}}}});
            event("candidate_pending", result);
          } catch (const std::exception &e) {
            event("candidate_registration_failed",
                  {{"window_id", window["id"]}, {"error", e.what()}});
            continue;
          }
        }
        announced_.insert(window["id"].get<std::string>());
      }
    if (store_) {
      const auto profile_snapshot=store_->snapshot_shared();
      const auto &profile=*profile_snapshot;
      if (profile["revision"] != published_revision_) {
        const auto message = string_message(profile);
        profiles_->publish(message);
        writer_->write(prefix_ + "/profile", "std_msgs/msg/String",
                       serialize(message), *evidence_.now,
                       evidence_.state["epoch"].get<Ns>());
        published_revision_ = profile["revision"];
      }
    }
    Json topics = Json::object();
    for (const auto &[name, count] : counts_)
      topics[name] = {
          {"count", count},
          {"last_receipt_age_wall_s",
           last_wall_.contains(name)
               ? Json(static_cast<double>(monotonic_ns() - last_wall_[name]) /
                      1e9)
               : Json(nullptr)},
          {"publishers", node_->count_publishers(name)}};
    evidence_.state.update({{"heartbeat_wall_ns", wall_ns()},
                            {"receipt_ros_ns", *evidence_.now},
                            {"topics", topics}});
    evidence_.state["receive_queue"]=inbox_.status();
    evidence_.state["receive_queue"]["processing_lag_s"]=
        dispatch_monotonic_?static_cast<double>(monotonic_ns()-*dispatch_monotonic_)/1e9:0.;
    // Passive observers have no critic timer. Publish their actual authority
    // state too, so the supervisor can safely adopt the first trained model.
    if (runtime_) evidence_.state["runtime"] = runtime_->snapshot();
    publish_coverage();
    atomic_json(session_ / "state.json", evidence_.state);
    require(fs::space(session_).available >= 250000000,
            "recording stopped: less than 250 MB free space");
  }
  void critic_tick() {
    tick();
    if (!evidence_.now || !store_) return;
    bool fresh = true;
    try { evidence_.check_live(); }
    catch (const std::exception &) { fresh = false; }
    Observations observations;
    observations.config = config_;
    observations.epoch = evidence_.state["epoch"].get<Ns>();
    observations.receipt_ros_ns = *evidence_.now;
    observations.messages.assign(history_.begin(), history_.end());
    if (learned_critic_ && !physical_critic_ && store_->snapshot_shared()->at("critic_context") != learned_context_) {
      evidence_.state["critic"] = {{"status", "context_mismatch"}, {"scores", Json::object()}};
      return;
    }
    if ((!runtime_ || !runtime_->decisions_suspended()) && (fresh || physical_critic_))
      if (const auto detection = inference_->evaluate(observations)) {
        try { event("candidate_marked", {{"window", candidate(detection->json())}}); }
        catch (const std::exception &error) {
          event("candidate_skipped", {{"reason", error.what()}});
        }
      }
    if (runtime_) {
      // Capture and detection retain the queue's receipt clock. A live control
      // decision can use already-received workcell facts up to its actual start.
      // Otherwise a delayed tick pairs old facts with a current watchdog check.
      if (config_.at("clock") == "ros_system" && dispatch_monotonic_) {
        const auto control_time = node_->now().nanoseconds();
        const auto lag = monotonic_ns() - *dispatch_monotonic_;
        fresh = fresh && lag <= kEnforcementWorkcellAgeNs &&
          control_time >= observations.receipt_ros_ns &&
          control_time-observations.receipt_ros_ns <= kEnforcementWorkcellAgeNs;
        if (fresh) observations.receipt_ros_ns = control_time;
      }
      const auto result = runtime_->step(
          observations, static_cast<double>(monotonic_ns()) / 1e9, fresh);
      if (!result.is_null()) event("runtime", {{"transition", result}});
      evidence_.state["runtime"] = runtime_->snapshot();
      const auto profile = store_->snapshot_shared();
      if (profile->at("revision") != lease_revision_) {
        lease_installation_ = recovery_installation(*profile);
        lease_revision_ = profile->at("revision").get<Ns>();
      }
      enforcement_leases_->publish(string_message(enforcement_lease(
        lease_installation_,evidence_.state.at("runtime"),fresh,observations.receipt_ros_ns,id_,
        node_->now().nanoseconds())));
    }
    evidence_.state["critic"] = inference_->telemetry();
    if (runtime_ && runtime_->decisions_suspended()) {
      evidence_.state["critic"]["status"]="suspended_recovery";
      evidence_.state["critic"]["scores"]=Json::object();
    }
    if(physical_critic_ && (physical_status_written_<0 || monotonic_ns()-physical_status_written_>=1000000000LL)) {
      auto status=evidence_.state["critic"];status["observed_wall_ns"]=wall_ns();
      const auto state=status.value("status","");status["running"]=state=="valid" || state=="insufficient_evidence";
      atomic_json(store_->root/"models"/"runtime.json",status);physical_status_written_=monotonic_ns();
    }
  }

public:
  Observer(const Options &options, fs::path session, Json config,
           rclcpp::Context::SharedPtr context)
      : options_(options), session_(std::move(session)),
        config_(std::move(config)), lock_(session_), evidence_(config_, id_),
        context_(std::move(context)) {
    require(!fs::exists(session_ / "session.json"),
            "session already exists; use a new directory (evidence is never "
            "overwritten)");
    require(fs::space(session_).available >= 1000000000,
            "at least 1 GB free space required");
    if (options_.values.contains("--store")) {
      store_ = std::make_unique<Store>(options_.path("--store"));
      const auto profile_snapshot=store_->snapshot_shared();
      const auto &profile=*profile_snapshot;
      require(profile["binding_hash"] == digest(config_),
              "observer config differs from workflow binding");
      try {sampler_=std::make_unique<ExecutionSampler>(store_->root);}
      catch (const std::exception &error) {
        evidence_.state["execution_sampling"]={{"status","disabled"},{"reason",error.what()}};
      }
      const auto deployment = profile.value("critic_deployment", Json(nullptr));
      if (deployment.is_object() && deployment.value("executable", false)) {
        profile_critic_ = std::make_unique<ProfileCritic>(deployment);
        inference_ = profile_critic_.get();
      }
    }
    if (options_.values.contains("--physical-critic-bundle")) {
      require(store_!=nullptr,"physical model requires a bound profile store");
      const auto selection=read_json(options_.path("--physical-critic-selection"));
      const auto profile_snapshot=store_->snapshot_shared();
      const auto &profile=*profile_snapshot;
      require(selection.at("profile_id")==profile.at("profile_id") && selection.at("binding_hash")==digest(config_),"physical model selection changed profile binding");
      learned_critic_=make_physical_critic(options_.path("--physical-critic-bundle"),config_,selection);
      for (const auto &definition : selection.at("metadata").at("propositions"))
        physical_definitions_[definition.at("id").get<std::string>()]=definition;
      learned_context_=profile.at("critic_context");physical_critic_=true;inference_=learned_critic_.get();
    } else if (options_.values.contains("--critic-bundle")) {
      require(store_ != nullptr, "learned shadow critic requires --store for setup identity");
      const auto bundle = options_.path("--critic-bundle");
      const auto manifest = read_json(bundle / "manifest.json");
      const auto profile_snapshot=store_->snapshot_shared();
      const auto &profile=*profile_snapshot;
      require(manifest.at("profile") == profile.at("critic_context"), "learned critic context differs from profile");
      require(manifest.at("profile_id") == profile.at("profile_id"), "learned critic belongs to another profile");
      require(manifest.at("client") == options_.need("--critic-client"), "learned critic client differs");
      learned_critic_ = make_learned_critic(bundle, config_);
      learned_context_ = manifest.at("profile");
      inference_ = learned_critic_.get();
    }
    rclcpp::NodeOptions node_options;
    node_options.context(context_);
    node_options.parameter_overrides(
        {rclcpp::Parameter("use_sim_time", config_["clock"] == "ros_sim")});
    node_ = std::make_shared<rclcpp::Node>(
        "rearguard_observer_" + id_.substr(0, 8), node_options);
    enforcement_leases_ = node_->create_publisher<String>("/rearguard/enforcement/lease",rclcpp::QoS(1));
    control_topology_ = std::make_unique<ControlTopologyMonitor>(
        context_,session_/"control-topology.json",options_.integer("--domain-id",71));
    if (store_) {
      runtime_ = std::make_unique<ProfileRuntime>(*store_, learned_critic_ ? *learned_critic_ : runtime_critic_,
        [context = context_]() { return std::make_unique<RosRecoveryRoute>(context); });
    }
    const auto *rmw = std::getenv("RMW_IMPLEMENTATION");
    Json meta = {{"schema_version", 1},
                 {"session_id", id_},
                 {"domain_id", options_.integer("--domain-id", 71)},
                 {"prefix", prefix_},
                 {"config", config_},
                 {"started_wall_ns", wall_ns()},
                 {"rmw", rmw ? rmw : "default"},
                 {"timestamp_contract", "bag timestamps are receipt ROS time; "
                                        "message headers retain source time"},
                 {"workflow_store",
                  store_ ? Json(store_->root.string()) : Json(nullptr)}};
    meta["recorded_topics"]=observation_topics(config_);
    atomic_json(session_ / "session.json", meta);
    atomic_json(session_ / "state.json", evidence_.state);
    auto topics = observation_topics(config_);
    topics.push_back(
        {{"name", prefix_ + "/events"}, {"type", "std_msgs/msg/String"}});
    if (store_)
      topics.push_back(
          {{"name", prefix_ + "/profile"}, {"type", "std_msgs/msg/String"}});
    if (config_["clock"] == "ros_sim")
      topics.push_back(
          {{"name", "/clock"}, {"type", "rosgraph_msgs/msg/Clock"}});
    fs::create_directories(session_ / "rosbag2");
    writer_ = std::make_unique<Recording>(session_, topics,
                                          options_.get("--storage", "mcap"));
    journal_.open(session_ / "events.jsonl", std::ios::app);
    require(journal_.good(), "cannot open events journal");
    events_ = node_->create_publisher<String>(prefix_ + "/events", 10);
    replies_ = node_->create_publisher<String>(prefix_ + "/responses", 10);
    if (store_)
      profiles_ = node_->create_publisher<String>(
          prefix_ + "/profile", rclcpp::QoS(1).transient_local().reliable());
    for (const auto &topic : topics) {
      const auto name = topic["name"].get<std::string>();
      if (name.starts_with(prefix_))
        continue;
      if (name != "/clock")
        counts_[name] = 0;
      subscriptions_.push_back(node_->create_generic_subscription(
          name, topic["type"], rclcpp::SensorDataQoS(),
          [this, topic](std::shared_ptr<rclcpp::SerializedMessage> data) {
            inbox_.push(data->size(),[this]{return node_->now().nanoseconds();},
                        [this,topic,data]{receive(topic,data);});
          }));
    }
    requests_ = node_->create_subscription<String>(
        prefix_ + "/requests", 10, [this](const String &m) {
          inbox_.push(m.data.size(),[this]{return node_->now().nanoseconds();},
                      [this,m]{request(m);});
        });
    status_timer_=node_->create_wall_timer(std::chrono::seconds(1),[this]{
      inbox_.push(0,[this]{return node_->now().nanoseconds();},[this]{status();},"status");
    });
    if (profile_critic_ || learned_critic_) {
      double rate = 1;
      if (learned_critic_) rate = physical_critic_?30:10;
      for (const auto &head : store_->snapshot()["critic_deployment"]["heads"])
        rate = std::max(rate, head["scope"]["required_hz"].get<double>());
      const auto period = std::chrono::nanoseconds(
          static_cast<Ns>(std::llround(1e9 / std::min(rate, 2000.0))));
      critic_timer_ = node_->create_wall_timer(period, [this] {
        inbox_.push(0,[this]{return node_->now().nanoseconds();},[this]{critic_tick();},"critic");
      });
    }
  }
  void run() {
    const auto started = monotonic_ns();
    coverage_started_monotonic_=started;
    coverage_started_wall_=wall_ns();
    std::string termination = "wall_timeout";
    evidence_.state["status"] = "observing";
    try {
      Json critics = Json::array();
      if (profile_critic_)
        critics.push_back(store_->snapshot()["critic_deployment"]);
      event("observer_started", {{"session", session_.string()},
                                 {"critics", critics},
                                 {"recoveries", Json::array()}});
      rclcpp::ExecutorOptions executor_options;
      executor_options.context = context_;
      rclcpp::executors::SingleThreadedExecutor executor(executor_options);
      executor.add_node(node_);
      // Only enqueue on the ROS thread. In particular, segment finalization,
      // fsync, profile transactions and candidate registration cannot block DDS.
      std::exception_ptr receiver_error;
      std::mutex receiver_error_mutex;
      std::jthread receiver([&](std::stop_token stop){
        try {
          while (!stop.stop_requested() && rclcpp::ok(context_))
            executor.spin_once(std::chrono::milliseconds(10));
        } catch (...) {
          std::lock_guard guard(receiver_error_mutex);
          receiver_error=std::current_exception();
        }
      });
      // Join before executor/node destruction, including exceptions and timeout.
      struct StopReceiver {
        std::jthread &thread;
        ~StopReceiver(){thread.request_stop();thread.join();}
      } stop_receiver{receiver};
      while (rclcpp::ok(context_) &&
             static_cast<double>(monotonic_ns() - started) / 1e9 <
                 options_.number("--wall-timeout", 1800)) {
        {
          std::lock_guard guard(receiver_error_mutex);
          if(receiver_error) std::rethrow_exception(receiver_error);
        }
        if (auto task=inbox_.pop()) {
          // Never replay overdue inference ticks in a catch-up burst. Raw
          // observations still retain every received packet and original time.
          if(task->periodic=="critic" && monotonic_ns()-task->monotonic>100000000LL) continue;
          dispatch_ros_=task->ros;dispatch_monotonic_=task->monotonic;
          task->run();
          dispatch_ros_.reset();dispatch_monotonic_.reset();
        }
      }
      if (!rclcpp::ok(context_))
        termination = "interrupted";
    } catch (...) {
      finish("error");
      throw;
    }
    finish(termination);
  }
  void finish(const std::string &reason) {
    if (runtime_)
      runtime_->deactivate();
    publish_coverage();
    evidence_.state.update(
        {{"status", reason == "error" ? "failed" : "stopped"},
         {"termination_reason", reason}});
    for (auto &window : evidence_.state["windows"])
      if (window["status"] == "collecting")
        window["status"] = "incomplete";
    atomic_json(session_ / "state.json", evidence_.state);
    writer_->close();
    journal_.close();
  }
};
} // namespace
Json compile_snapshot_embedding(const fs::path &artifact, const Json &binding,
                                const Json &window,
                                std::uint32_t required_roles) {
  constexpr auto supported = critic_joint_state | critic_action | critic_camera;
  if ((required_roles & ~supported) != 0)
    return {{"status", "unsupported_modalities"},
            {"error", "first-deploy encoder supports joint_state, action and camera roles"}};
  require(fs::is_regular_file(artifact), "accepted MCAP artifact is missing");
  std::map<std::string, Json> topics;
  for (const auto &topic : binding["topics"])
    topics[topic["name"].get<std::string>()] = topic;
  const auto joints = binding["joint_order"].get<std::vector<std::string>>();
  const auto end = window.contains("mark_ns")
                       ? window["mark_ns"].get<Ns>()
                       : window.at("end_ns").get<Ns>();
  const auto begin = std::max<Ns>(window.at("start_ns").get<Ns>(),
                                  end - Ns{1000000000});
  rosbag2_cpp::Reader reader;
  rosbag2_storage::StorageOptions storage;
  storage.uri = artifact.string();
  storage.storage_id = "mcap";
  reader.open(storage, {"cdr", "cdr"});
  std::map<std::string, std::string> types;
  for (const auto &topic : reader.get_all_topics_and_types())
    types[topic.name] = topic.type;
  CriticFeatureAccumulator features;
  std::map<std::string, std::vector<std::uint8_t>> latest_images;
  while (reader.has_next()) {
    const auto message = reader.read_next();
    if (message->recv_timestamp < begin || message->recv_timestamp > end ||
        !topics.contains(message->topic_name))
      continue;
    const auto &topic = topics.at(message->topic_name);
    const auto role = topic.value("role", "");
    if ((required_roles & critic_role_bit(role)) == 0) continue;
    require(types.at(message->topic_name) ==
                topic.at("type").get<std::string>(),
            "accepted MCAP schema differs from profile binding");
    const auto &raw = *message->serialized_data;
    require(raw.buffer_length <= 64 * 1024 * 1024,
            "accepted MCAP packet exceeds size limit");
    std::vector<std::uint8_t> bytes(raw.buffer, raw.buffer + raw.buffer_length);
    if (role == "joint_state")
      add_joint(features, decode_bytes<sensor_msgs::msg::JointState>(bytes), joints);
    else if (role == "action")
      features.action(
          decode_bytes<std_msgs::msg::Float64MultiArray>(bytes).data);
    else if (role == "camera")
      latest_images[message->topic_name] = std::move(bytes);
  }
  for (const auto &[name, bytes] : latest_images) {
    (void)name;
    add_image(features, decode_bytes<sensor_msgs::msg::Image>(bytes));
  }
  if ((features.roles() & required_roles) != required_roles)
    return {{"status", "insufficient_evidence"},
            {"available_roles_mask", features.roles()},
            {"required_roles_mask", required_roles}};
  const auto vector = features.embedding(required_roles);
  Json values = Json::array();
  for (const auto value : vector) values.push_back(value);
  Json result = Json::object();
  result["status"] = "ready";
  result["encoder"] = critic_feature_encoder;
  result["roles_mask"] = features.roles();
  result["window"] = Json{{"start_ns", begin}, {"end_ns", end}};
  result["vector"] = std::move(values);
  return result;
}
bool snapshot_compiler_available() { return true; }

Json ros_start(const Options &options) {
  const auto config = load_config(options.need("--config"));
  const auto session = options.path("--session");
  require(options.number("--wall-timeout", 1800) > 0,
          "wall-timeout must be positive");
  const auto storage = options.get("--storage", "mcap");
  require(storage == "mcap" || storage == "sqlite3",
          "storage must be mcap or sqlite3");
  RosContext context(options.integer("--domain-id", 71));
  fs::create_directories(session);
  Observer observer(options, session, config, context.value);
  observer.run();
  return nullptr;
}
Json discover_domain(Ns domain, Ns settle_ms) {
  // Each setup domain runs in its own worker process. ROS logging and dynamic
  // typesupport own process-global state, so domain contexts must not initialize
  // them concurrently in one process.
  RosContext context(domain);
  const auto scanner_name = "rearguard_setup_scan_" + unique_id().substr(0, 8);
  rclcpp::NodeOptions node_options;
  node_options.context(context.value);
  auto node = std::make_shared<rclcpp::Node>(scanner_name, node_options);

  // DDS discovery is asynchronous. This is a single bounded wait, never a
  // ros2 CLI subprocess per artifact. The graph is then copied in one pass.
  const auto deadline = monotonic_ns() + settle_ms * 1000000LL;
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context.value;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(node);
  while (rclcpp::ok(context.value) && monotonic_ns() < deadline)
    executor.spin_once(std::chrono::milliseconds(25));

  auto fq_name = [](const std::string &name, const std::string &space) {
    if (space.empty() || space == "/")
      return "/" + name;
    return space + (space.ends_with('/') ? "" : "/") + name;
  };
  auto endpoint = [&](const rclcpp::TopicEndpointInfo &info) {
    return Json{{"node", fq_name(info.node_name(), info.node_namespace())},
                {"type", info.topic_type()}};
  };

  Json nodes = Json::array();
  std::set<std::string> controller_nodes;
  std::map<std::string, std::set<std::string>> service_servers;
  const auto graph_nodes =
      node->get_node_graph_interface()->get_node_names_and_namespaces();
  for (const auto &[name, space] : graph_nodes) {
    if (name == scanner_name)
      continue;
    const auto full = fq_name(name, space);
    nodes.push_back({{"name", name}, {"namespace", space}, {"fq_name", full}});
    if (name.find("controller") != std::string::npos ||
        space.find("controller") != std::string::npos)
      controller_nodes.insert(full);
    for (const auto &[service, types] :
         node->get_service_names_and_types_by_node(name, space)) {
      (void)types;
      service_servers[service].insert(full);
    }
  }
  std::sort(nodes.begin(), nodes.end(), [](const Json &a, const Json &b) {
    return a.at("fq_name") < b.at("fq_name");
  });

  Json topics = Json::array();
  for (const auto &[name, types] : node->get_topic_names_and_types()) {
    Json publishers = Json::array(), subscribers = Json::array();
    for (const auto &info : node->get_publishers_info_by_topic(name))
      if (info.node_name() != scanner_name)
        publishers.push_back(endpoint(info));
    for (const auto &info : node->get_subscriptions_info_by_topic(name))
      if (info.node_name() != scanner_name)
        subscribers.push_back(endpoint(info));
    if (publishers.empty() && subscribers.empty())
      continue;
    const auto by_endpoint = [](const Json &a, const Json &b) {
      const auto &a_node = a.at("node").get_ref<const std::string &>();
      const auto &b_node = b.at("node").get_ref<const std::string &>();
      if (a_node != b_node)
        return a_node < b_node;
      return a.at("type").get_ref<const std::string &>() <
             b.at("type").get_ref<const std::string &>();
    };
    std::sort(publishers.begin(), publishers.end(), by_endpoint);
    std::sort(subscribers.begin(), subscribers.end(), by_endpoint);
    auto sorted_types = types;
    std::sort(sorted_types.begin(), sorted_types.end());
    topics.push_back({{"name", name},
                      {"types", sorted_types},
                      {"publisher_count", publishers.size()},
                      {"subscription_count", subscribers.size()},
                      {"publishers", publishers},
                      {"subscribers", subscribers}});
  }
  std::sort(topics.begin(), topics.end(), [](const Json &a, const Json &b) {
    return a.at("name") < b.at("name");
  });

  // One bounded, passive capture per topic. Never call services or send goals.
  // Keep previews small enough for the setup inventory transport.
  std::vector<rclcpp::GenericSubscription::SharedPtr> sample_subscriptions;
  std::size_t sample_budget = 2 * 1024 * 1024;
  std::size_t camera_sample_budget = 16 * 1024 * 1024;
  std::vector<Ns> last_camera_capture_ns(topics.size(), 0);
  std::vector<Ns> last_series_capture_ns(topics.size(), 0);
  // Twenty-four source-quality frames distributed over the whole 15-second
  // window. This is deliberately independent of the camera publisher rate.
  constexpr Ns camera_preview_interval_ns = 625000000LL;
  constexpr Ns numeric_preview_interval_ns = 234375000LL;
  const auto hex = [](const std::uint8_t *bytes, std::size_t length) {
    constexpr char digits[] = "0123456789abcdef";
    std::string result;
    result.reserve(length * 2);
    for (std::size_t i = 0; i < length; ++i) {
      result.push_back(digits[bytes[i] >> 4]);
      result.push_back(digits[bytes[i] & 15]);
    }
    return result;
  };
  for (std::size_t index = 0; index < topics.size(); ++index) {
    auto &topic = topics[index];
    topic["sample"] = {{"status", "timeout"}};
    if (topic["types"].size() != 1 || topic["publishers"].empty()) {
      topic["sample"] = {{"status", "unavailable"},
                         {"error", "Requires one unambiguous type and a publisher."}};
      continue;
    }
    const auto type = topic["types"][0].get<std::string>();
    const auto topic_name = topic["name"].get<std::string>();
    std::string lower_topic_name = topic_name;
    std::transform(lower_topic_name.begin(), lower_topic_name.end(),
                   lower_topic_name.begin(), [](unsigned char value) {
                     return static_cast<char>(std::tolower(value));
                   });
    // image_transport advertises raw, compressed, and compressedDepth
    // endpoints. Subscribing to compressedDepth for an RGB stream makes the
    // publisher log an error on every frame. Setup previews consume only the
    // source-quality CompressedImage stream and never subscribe to the other
    // camera transports.
    if (type == "sensor_msgs/msg/Image" ||
        (type == "sensor_msgs/msg/CompressedImage" &&
         lower_topic_name.find("/compresseddepth") != std::string::npos)) {
      topic["sample"] = {{"status", "unavailable"},
                         {"error", "Ignored: setup camera capture uses the compressed image transport."}};
      continue;
    }
    try {
      sample_subscriptions.push_back(node->create_generic_subscription(
          topic["name"].get<std::string>(), type,
          rclcpp::QoS(1).best_effort().durability_volatile(),
          [&, index, type](std::shared_ptr<rclcpp::SerializedMessage> message) {
            auto &sample = topics[index]["sample"];
            if (sample["status"] != "timeout") {
              // Preserve a short, bounded history for synchronized setup
              // previews. The first message remains the canonical sample;
              // these frames and numeric values are only the real messages
              // observed during the same 15 second discovery window.
              if (sample["status"] == "captured" &&
                  type == "sensor_msgs/msg/CompressedImage" &&
                  sample.contains("frames") && sample["frames"].size() < 23) {
                try {
                  const auto captured_wall_ns = wall_ns();
                  if (captured_wall_ns - last_camera_capture_ns[index] <
                      camera_preview_interval_ns)
                    return;
                  const auto frame = decode<sensor_msgs::msg::CompressedImage>(*message);
                  Json frame_entry{{"captured_wall_ns", captured_wall_ns}};
                  if (frame.data.size() <= 256 * 1024)
                    frame_entry["compressed_image"] = {
                        {"format", frame.format},
                        {"data_hex", hex(frame.data.data(), frame.data.size())}};
                  if (frame_entry.size() > 1) {
                    const auto size = frame_entry.dump().size();
                    if (size <= camera_sample_budget) {
                      sample["frames"].push_back(std::move(frame_entry));
                      camera_sample_budget -= size;
                      last_camera_capture_ns[index] = captured_wall_ns;
                    }
                  }
                } catch (const std::exception &error) {
                  sample["frames_error"] = error.what();
                }
              } else if (sample["status"] == "captured" && sample.contains("series") &&
                         sample["series"].size() < 64) {
                try {
                  const auto captured_wall_ns = wall_ns();
                  if (captured_wall_ns - last_series_capture_ns[index] <
                      numeric_preview_interval_ns)
                    return;
                  if (type == "sensor_msgs/msg/JointState") {
                    const auto state = decode<sensor_msgs::msg::JointState>(*message);
                    sample["series"].push_back({{"captured_wall_ns", captured_wall_ns},
                                                 {"name", state.name},
                                                 {"value", json_numbers(state.position)}});
                    last_series_capture_ns[index] = captured_wall_ns;
                  } else if (type == "std_msgs/msg/Float64MultiArray") {
                    const auto values = decode<std_msgs::msg::Float64MultiArray>(*message);
                    sample["series"].push_back({{"captured_wall_ns", captured_wall_ns},
                                                 {"value", json_numbers(values.data)}});
                    last_series_capture_ns[index] = captured_wall_ns;
                  }
                } catch (const std::exception &error) {
                  sample["series_error"] = error.what();
                }
              }
              return;
            }
            const auto &bytes = message->get_rcl_serialized_message();
            auto &budget = type == "sensor_msgs/msg/CompressedImage"
                               ? camera_sample_budget
                               : sample_budget;
            if (budget < 1024 || bytes.buffer_length > 32 * 1024 * 1024) {
              sample = {{"status", "unavailable"}, {"error", "Setup sample size limit reached."}};
              return;
            }
            sample = {{"status", "captured"}, {"captured_wall_ns", wall_ns()},
                      {"byte_length", bytes.buffer_length}};
            try {
              if (type == "sensor_msgs/msg/Image") {
                const auto frame = decode<sensor_msgs::msg::Image>(*message);
                sample["data"] = {{"width", frame.width}, {"height", frame.height},
                                  {"encoding", frame.encoding}, {"step", frame.step},
                                  {"frame_id", frame.header.frame_id}};
                const bool mono = frame.encoding == "mono8";
                const bool bgr = frame.encoding == "bgr8" || frame.encoding == "bgra8";
                const std::size_t channels = mono ? 1 :
                    (frame.encoding == "rgba8" || frame.encoding == "bgra8" ? 4 : 3);
                const bool supported = mono || bgr || frame.encoding == "rgb8" || frame.encoding == "rgba8";
                constexpr std::uint32_t preview_width = 160;
                constexpr std::uint32_t preview_height = 120;
                if (supported && frame.width && frame.height &&
                    frame.step >= static_cast<std::size_t>(frame.width) * channels &&
                    frame.data.size() >= static_cast<std::size_t>(frame.step) * frame.height &&
                    budget >= preview_width * preview_height * 6 + 1024) {
                  const auto scale = std::max(
                      {1U, (frame.width + preview_width - 1) / preview_width,
                       (frame.height + preview_height - 1) / preview_height});
                  const auto width = (frame.width + scale - 1) / scale;
                  const auto height = (frame.height + scale - 1) / scale;
                  std::vector<std::uint8_t> rgb;
                  rgb.reserve(width * height * 3);
                  for (std::uint32_t y = 0; y < height; ++y)
                    for (std::uint32_t x = 0; x < width; ++x) {
                      const auto offset = static_cast<std::size_t>(y * scale) * frame.step + x * scale * channels;
                      rgb.push_back(frame.data[offset + (mono ? 0 : bgr ? 2 : 0)]);
                      rgb.push_back(frame.data[offset + (mono ? 0 : 1)]);
                      rgb.push_back(frame.data[offset + (mono ? 0 : bgr ? 0 : 2)]);
                    }
                  sample["image"] = {{"width", width}, {"height", height},
                                     {"rgb_hex", hex(rgb.data(), rgb.size())}};
                  sample["frames"] = Json::array();
                }
              } else if (type == "sensor_msgs/msg/CompressedImage") {
                const auto frame = decode<sensor_msgs::msg::CompressedImage>(*message);
                sample["data"] = {{"format", frame.format},
                                  {"frame_id", frame.header.frame_id}};
                // Keep the database-backed setup inventory bounded. Larger
                // compressed frames still prove that the topic is live, but
                // omit the inline visual preview rather than duplicating
                // multi-megabyte payloads through Postgres and Realtime.
                if (frame.data.size() <= 256 * 1024 &&
                    budget >= frame.data.size() * 2 + 1024) {
                  sample["compressed_image"] = {
                      {"format", frame.format},
                      {"data_hex", hex(frame.data.data(), frame.data.size())}};
                  sample["frames"] = Json::array();
                  last_camera_capture_ns[index] = sample["captured_wall_ns"].get<Ns>();
                }
              } else if (type == "sensor_msgs/msg/JointState") {
                const auto state = decode<sensor_msgs::msg::JointState>(*message);
                sample["data"] = {{"name", state.name},
                                  {"position", json_numbers(state.position)},
                                  {"velocity", json_numbers(state.velocity)},
                                  {"effort", json_numbers(state.effort)}};
                sample["series"] = Json::array();
                sample["series"].push_back({{"captured_wall_ns", sample["captured_wall_ns"]},
                                              {"name", state.name},
                                              {"value", json_numbers(state.position)}});
                last_series_capture_ns[index] = sample["captured_wall_ns"].get<Ns>();
              } else if (type == "std_msgs/msg/Float64MultiArray") {
                const auto values = decode<std_msgs::msg::Float64MultiArray>(*message);
                sample["data"] = {{"value", json_numbers(values.data)}};
                sample["series"] = Json::array();
                sample["series"].push_back({{"captured_wall_ns", sample["captured_wall_ns"]},
                                              {"value", json_numbers(values.data)}});
                last_series_capture_ns[index] = sample["captured_wall_ns"].get<Ns>();
              } else if (type == "std_msgs/msg/String") {
                const auto value = decode<String>(*message).data;
                sample["data"] = value.substr(0, 4096);
                sample["truncated"] = value.size() > 4096;
              }
            } catch (const std::exception &error) {
              sample["error"] = error.what();
            }
            if (!sample.contains("data")) {
              const auto length = std::min<std::size_t>(bytes.buffer_length, 4096);
              sample["cdr_hex"] = hex(bytes.buffer, length);
              sample["truncated"] = length < bytes.buffer_length;
            }
            const auto size = sample.dump().size();
            if (size > budget) {
              sample = {{"status", "unavailable"}, {"error", "Setup sample size limit reached."}};
            } else {
              budget -= size;
            }
          }));
    } catch (const std::exception &error) {
      const std::string message = error.what();
      if (rcutils_error_is_set())
        rcutils_reset_error();
      topic["sample"] = {{"status", "unavailable"}, {"error", message}};
    }
  }
  // All setup modalities share this one wall-clock capture interval. Each
  // sample/frame carries a timestamp from the same clock so camera and numeric
  // previews can use one synchronized cursor.
  constexpr Ns setup_sample_duration_ns = 15000000000LL;
  const auto sample_start_wall_ns = wall_ns();
  const auto sample_deadline = monotonic_ns() + setup_sample_duration_ns;
  while (!sample_subscriptions.empty() && rclcpp::ok(context.value) &&
         monotonic_ns() < sample_deadline) {
    executor.spin_once(std::chrono::milliseconds(25));
  }
  const auto sample_end_wall_ns = wall_ns();
  sample_subscriptions.clear();

  Json services = Json::array();
  std::map<std::string, Json> action_services;
  std::set<std::string> controller_managers;
  const std::array<std::string, 5> action_suffixes = {
      "/_action/send_goal", "/_action/get_result", "/_action/cancel_goal",
      "/_action/feedback", "/_action/status"};
  for (const auto &[name, types] : node->get_service_names_and_types()) {
    if (!service_servers.contains(name) || service_servers[name].empty())
      continue;
    auto sorted_types = types;
    std::sort(sorted_types.begin(), sorted_types.end());
    Json servers = Json::array();
    for (const auto &server : service_servers[name])
      servers.push_back(server);
    services.push_back({{"name", name},
                        {"types", sorted_types},
                        {"server_count", servers.size()},
                        {"servers", servers}});
    for (const auto &suffix : action_suffixes) {
      if (name.ends_with(suffix)) {
        const auto base = name.substr(0, name.size() - suffix.size());
        auto &entry = action_services[base];
        if (entry.is_null())
          entry = {{"name", base}, {"endpoints", Json::array()}};
        entry["endpoints"].push_back(name.substr(base.size() + 1));
      }
    }
    constexpr auto list_controllers_suffix = "/list_controllers";
    if (name.ends_with(list_controllers_suffix) &&
        std::find(sorted_types.begin(), sorted_types.end(),
                  "controller_manager_msgs/srv/ListControllers") !=
            sorted_types.end())
      controller_managers.insert(
          name.substr(0, name.size() - std::strlen(list_controllers_suffix)));
  }
  std::sort(services.begin(), services.end(), [](const Json &a, const Json &b) {
    return a.at("name") < b.at("name");
  });
  Json actions = Json::array();
  for (auto &[name, action] : action_services) {
    (void)name;
    auto &endpoints = action["endpoints"];
    std::sort(endpoints.begin(), endpoints.end());
    actions.push_back(std::move(action));
  }

  struct utsname system {};
  const bool have_uname = ::uname(&system) == 0;
  char hostname[256]{};
  const bool have_hostname = ::gethostname(hostname, sizeof(hostname) - 1) == 0;
  const auto env = [](const char *name) -> Json {
    const auto *value = std::getenv(name);
    return value && *value ? Json(value) : Json(nullptr);
  };
  const long pages = ::sysconf(_SC_PHYS_PAGES);
  const long page_size = ::sysconf(_SC_PAGE_SIZE);
  Json device = {
      {"hostname", have_hostname ? Json(hostname) : Json(nullptr)},
      {"os", have_uname ? Json(system.sysname) : Json(nullptr)},
      {"kernel", have_uname ? Json(system.release) : Json(nullptr)},
      {"architecture", have_uname ? Json(system.machine) : Json(nullptr)},
      {"cpu_threads", std::thread::hardware_concurrency()},
      {"memory_bytes", pages > 0 && page_size > 0
                           ? Json(static_cast<std::uint64_t>(pages) *
                                  static_cast<std::uint64_t>(page_size))
                           : Json(nullptr)}};
  Json managers = Json::array();
  for (const auto &manager : controller_managers)
    managers.push_back(manager);
  Json controller_node_list = Json::array();
  for (const auto &controller : controller_nodes)
    controller_node_list.push_back(controller);

  Json result = {
      {"schema", "rearguard.ros_setup_inventory"},
      {"schema_version", 1},
      {"captured_wall_ns", wall_ns()},
      {"sample_window", {{"clock", "system_wall_ns"},
                           {"start_ns", sample_start_wall_ns},
                           {"end_ns", sample_end_wall_ns},
                           {"duration_ns", sample_end_wall_ns - sample_start_wall_ns}}},
      {"domain_id", domain},
      {"settle_ms", settle_ms},
      {"ros", {{"distro", env("ROS_DISTRO")},
               {"rmw", env("RMW_IMPLEMENTATION")},
               {"localhost_only", env("ROS_LOCALHOST_ONLY")}}},
      {"device", device},
      {"nodes", nodes},
      {"topics", topics},
      {"services", services},
      {"actions", actions},
      {"controllers", {{"manager_surfaces", managers},
                        {"controller_named_nodes", controller_node_list},
                        {"note", "Controller identities and states require a "
                                 "controller_manager service query; this graph "
                                 "snapshot records the discovered surfaces."}}}};
  result["inventory_hash"] = digest(result);
  return result;
}

struct DiscoveryWorker {
  Ns domain;
  pid_t pid;
  int output;
};

DiscoveryWorker start_discovery_worker(Ns domain, Ns settle_ms) {
  const auto &executable = service_executable();
  require(!executable.empty(), "rearguard executable path is unavailable");

  int output[2] = {-1, -1};
  require(::pipe(output) == 0, "could not create ROS discovery worker pipe");
  const pid_t pid = ::fork();
  if (pid < 0) {
    ::close(output[0]);
    ::close(output[1]);
    throw std::runtime_error("could not start ROS discovery worker");
  }
  if (pid == 0) {
    ::close(output[0]);
    if (::dup2(output[1], STDOUT_FILENO) < 0)
      _exit(126);
    ::close(output[1]);
    if (::setenv("REARGUARD_DISCOVERY_WORKER", "1", 1) != 0)
      _exit(126);
    std::vector<std::string> args{
        executable.string(), "scan", "setup",
        "--domain-min", std::to_string(domain),
        "--domain-max", std::to_string(domain),
        "--settle-ms", std::to_string(settle_ms),
        "--parallelism", "1"};
    std::vector<char *> pointers;
    pointers.reserve(args.size() + 1);
    for (auto &arg : args)
      pointers.push_back(arg.data());
    pointers.push_back(nullptr);
    ::execv(executable.c_str(), pointers.data());
    _exit(127);
  }

  ::close(output[1]);
  return {domain, pid, output[0]};
}

Json finish_discovery_worker(const DiscoveryWorker &worker) {
  std::string body;
  std::array<char, 65536> buffer{};
  for (;;) {
    const auto count = ::read(worker.output, buffer.data(), buffer.size());
    if (count > 0) {
      body.append(buffer.data(), static_cast<std::size_t>(count));
      continue;
    }
    if (count < 0 && errno == EINTR)
      continue;
    require(count == 0, "could not read ROS discovery worker output");
    break;
  }
  ::close(worker.output);

  int status = 0;
  while (::waitpid(worker.pid, &status, 0) < 0) {
    if (errno == EINTR)
      continue;
    throw std::runtime_error("could not wait for ROS discovery worker");
  }
  const auto domain = std::to_string(worker.domain);
  if (WIFSIGNALED(status))
    throw std::runtime_error("ROS discovery worker crashed with signal " +
                             std::to_string(WTERMSIG(status)) +
                             " while scanning domain " + domain);
  require(WIFEXITED(status) && WEXITSTATUS(status) == 0,
          "ROS discovery worker failed while scanning domain " + domain);
  try {
    return Json::parse(body);
  } catch (const Json::exception &error) {
    throw std::runtime_error("invalid ROS discovery worker output for domain " +
                             domain + ": " + error.what());
  }
}

Json ros_discover(const Options &options) {
  const auto first = options.integer("--domain-min", 0);
  const auto last = options.integer("--domain-max", 232);
  const auto settle_ms = options.integer("--settle-ms", 750);
  const auto parallelism = options.integer("--parallelism", 16);
  require(first >= 0 && last <= 232 && first <= last,
          "domain range must be within 0..232 and nonempty");
  require(parallelism >= 1 && parallelism <= 32,
          "parallelism must be between 1 and 32");

  Json domains = Json::array(), ids = Json::array(), first_snapshot = nullptr;
  const auto *worker = std::getenv("REARGUARD_DISCOVERY_WORKER");
  const bool isolate_batches = !service_executable().empty() &&
                               !(worker && std::string(worker) == "1");
  for (Ns batch = first; batch <= last; batch += parallelism) {
    const auto end = std::min(last + 1, batch + parallelism);
    if (isolate_batches) {
      std::vector<DiscoveryWorker> workers;
      workers.reserve(static_cast<std::size_t>(end - batch));
      for (Ns domain = batch; domain < end; ++domain)
        workers.push_back(start_discovery_worker(domain, settle_ms));
      std::exception_ptr worker_failure;
      for (const auto &worker_process : workers) {
        try {
          const auto result = finish_discovery_worker(worker_process);
          if (first_snapshot.is_null())
            first_snapshot = result;
          for (const auto &id : result.at("available_domain_ids"))
            ids.push_back(id);
          for (const auto &domain : result.at("domains"))
            domains.push_back(domain);
        } catch (...) {
          if (!worker_failure)
            worker_failure = std::current_exception();
        }
      }
      if (worker_failure)
        std::rethrow_exception(worker_failure);
      continue;
    }

    std::vector<std::future<Json>> pending;
    for (Ns domain = batch; domain < end; ++domain)
      pending.push_back(std::async(std::launch::async, [domain, settle_ms] {
        return discover_domain(domain, settle_ms);
      }));
    for (auto &future : pending) {
      auto snapshot = future.get();
      if (first_snapshot.is_null())
        first_snapshot = snapshot;
      if (snapshot["nodes"].empty() && snapshot["topics"].empty() &&
          snapshot["services"].empty())
        continue;
      ids.push_back(snapshot["domain_id"]);
      snapshot.erase("schema");
      snapshot.erase("schema_version");
      snapshot.erase("ros");
      snapshot.erase("device");
      snapshot.erase("inventory_hash");
      domains.push_back(std::move(snapshot));
    }
  }
  Json result = {
      {"schema", "rearguard.ros_setup_inventory"},
      {"schema_version", 2},
      {"captured_wall_ns", wall_ns()},
      {"scan", {{"domain_min", first},
                {"domain_max", last},
                {"settle_ms", settle_ms},
                {"parallelism", parallelism}}},
      {"available_domain_ids", ids},
      {"domains", domains},
      {"ros", first_snapshot["ros"]},
      {"device", first_snapshot["device"]}};
  result["inventory_hash"] = digest(result);
  return result;
}
Json ros_request_payload(const Json &data, const Json &meta) {
  require(data.is_object() && data.value("schema_version", 0) == 1,
          "ROS request requires schema_version 1");
  required_text(data.at("request_id"), "request_id");
  required_text(data.at("operation"), "operation");
  RosContext context(meta.at("domain_id").get<Ns>());
  rclcpp::NodeOptions node_options;
  node_options.context(context.value);
  auto node = std::make_shared<rclcpp::Node>(
      "rearguard_observation_cli_" + unique_id().substr(0, 8), node_options);
  const auto prefix = meta.at("prefix").get<std::string>();
  Json response = nullptr;
  auto subscription = node->create_subscription<String>(
      prefix + "/responses", 10, [&](const String &message) {
        try {
          auto value = Json::parse(message.data);
          if (value.is_object() && value.value("schema_version", 0) == 1 &&
              value.value("request_id", Json()) == data["request_id"])
            response = value;
        } catch (const std::exception &) {
        }
      });
  auto publisher = node->create_publisher<String>(prefix + "/requests", 10);
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context.value;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(node);
  const auto deadline = monotonic_ns() + 15000000000LL;
  Ns next_send = 0;
  while (rclcpp::ok(context.value) && response.is_null() &&
         monotonic_ns() < deadline) {
    executor.spin_once(std::chrono::milliseconds(100));
    if (publisher->get_subscription_count() && monotonic_ns() >= next_send) {
      publisher->publish(string_message(data));
      next_send = monotonic_ns() + 1000000000LL;
    }
  }
  require(!response.is_null(), "no observer acknowledgement in 15 seconds; "
                               "inspect state before retrying");
  require(response.value("ok", false),
          response.value("error", "observer rejected incident capture"));
  return response.at("result");
}

Json ros_request(const Options &options, const Json &meta) {
  Json data = {{"schema_version", 1},
               {"request_id", unique_id()},
               {"operation", options.command}};
  if (options.command == "capture" || options.command == "candidate") {
    data.update({{"before", options.number("--before", 5)},
                 {"after", options.number("--after", 3)},
                 {"label", options.get("--label", "critic candidate")}});
    if (options.command == "candidate")
      data.update(
          {{"detector_id", options.get("--detector-id", "manual-adapter-test")},
           {"evidence_class", options.need("--evidence-class")},
           {"confidence", options.number("--confidence", -1)}});
  } else if (options.command == "promote")
    data.update({{"window_id", options.need("--window")},
                 {"description", options.need("--description")},
                 {"operator", options.need("--operator")}});
  return {{"schema_version", 1}, {"request_id", data["request_id"]},
          {"ok", true}, {"result", ros_request_payload(data, meta)}};
}
} // namespace harness::observation
