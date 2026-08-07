// Copyright 2026 Farhad
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "multi_lidar_cam_association/msg/association_entry.hpp"
#include "multi_lidar_cam_association/msg/association_group.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rosbag2_cpp/reader.hpp"
#include "rosbag2_cpp/writer.hpp"
#include "rosbag2_storage/message_definition.hpp"
#include "rosbag2_storage/qos.hpp"
#include "rosbag2_storage/storage_interfaces/base_read_interface.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "yaml-cpp/yaml.h"

namespace fs = std::filesystem;

namespace
{

constexpr int64_t kNanosecondsPerMillisecond = 1'000'000;
constexpr int64_t kNanosecondsPerSecond = 1'000'000'000;

enum class SensorType { PointCloud2, Image, CompressedImage };

struct SensorConfig
{
  std::string topic;
  std::string name;
  SensorType type;
  int64_t timestamp_offset_ms = 0;
};

struct Configuration
{
  std::string storage_id = "mcap";
  std::string association_topic = "/multi_lidar_cam_association/groups";
  std::vector<SensorConfig> sensors;
};

struct Options
{
  fs::path input;
  fs::path output;
  fs::path config;
  bool validate_only = false;
};

struct IndexedRecord
{
  builtin_interfaces::msg::Time stamp;
  std::string frame_id;
  int64_t stamp_ns = 0;
  uint64_t source_record_index = 0;
  uint64_t source_topic_index = 0;
  int64_t recv_timestamp_ns = 0;
  int64_t send_timestamp_ns = 0;
};

struct MatchStatistics
{
  explicit MatchStatistics(SensorConfig sensor_config)
  : config(std::move(sensor_config)) {}

  SensorConfig config;
  uint64_t matches = 0;
  std::set<uint64_t> unique_topic_indices;
  int64_t min_delta_ns = std::numeric_limits<int64_t>::max();
  int64_t max_delta_ns = std::numeric_limits<int64_t>::min();
  long double sum_delta_ns = 0.0L;
  int64_t min_residual_ns = std::numeric_limits<int64_t>::max();
  int64_t max_residual_ns = std::numeric_limits<int64_t>::min();
  long double sum_residual_ns = 0.0L;
  uint64_t previous_index_matches = 0;
  uint64_t same_index_matches = 0;
  uint64_t next_index_matches = 0;
  uint64_t different_from_zero_offset = 0;
};

using AssociationEntry = multi_lidar_cam_association::msg::AssociationEntry;
using AssociationGroup = multi_lidar_cam_association::msg::AssociationGroup;

std::string usage()
{
  return "Usage: associate_bag --input INPUT_BAG --output OUTPUT_BAG [--config "
         "CONFIG_YAML]\n"
         "\n"
         "The output directory must not already exist unless --validate-only "
         "is used.";
}

Options parse_arguments(int argc, char **argv)
{
  Options options;
  options.config = fs::path(ament_index_cpp::get_package_share_directory(
                       "multi_lidar_cam_association")) /
    "config" / "association_config.yaml";

  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--help" || argument == "-h") {
      std::cout << usage() << std::endl;
      std::exit(0);
    }
    if (argument == "--validate-only") {
      options.validate_only = true;
      continue;
    }
    if (index + 1 >= argc) {
      throw std::runtime_error("missing value for argument: " + argument);
    }
    const fs::path value = argv[++index];
    if (argument == "--input") {
      options.input = value;
    } else if (argument == "--output") {
      options.output = value;
    } else if (argument == "--config") {
      options.config = value;
    } else {
      throw std::runtime_error("unknown argument: " + argument);
    }
  }

  if (options.input.empty() || options.output.empty()) {
    throw std::runtime_error("--input and --output are required\n" + usage());
  }
  return options;
}

SensorType parse_sensor_type(const std::string & value)
{
  if (value == "PointCloud2") {
    return SensorType::PointCloud2;
  }
  if (value == "Image") {
    return SensorType::Image;
  }
  if (value == "CompressedImage") {
    return SensorType::CompressedImage;
  }
  throw std::runtime_error("unsupported configured sensor type: " + value);
}

std::string sensor_type_name(SensorType type)
{
  switch (type) {
    case SensorType::PointCloud2:
      return "PointCloud2";
    case SensorType::Image:
      return "Image";
    case SensorType::CompressedImage:
      return "CompressedImage";
  }
  throw std::runtime_error("invalid sensor type");
}

std::string ros_message_type(SensorType type)
{
  switch (type) {
    case SensorType::PointCloud2:
      return "sensor_msgs/msg/PointCloud2";
    case SensorType::Image:
      return "sensor_msgs/msg/Image";
    case SensorType::CompressedImage:
      return "sensor_msgs/msg/CompressedImage";
  }
  throw std::runtime_error("invalid sensor type");
}

Configuration load_configuration(const fs::path & path)
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(path.string());
  } catch (const YAML::Exception & error) {
    throw std::runtime_error("could not load configuration '" + path.string() +
                             "': " + error.what());
  }

  Configuration config;
  if (root["storage_id"]) {
    config.storage_id = root["storage_id"].as<std::string>();
  }
  if (root["association_topic"]) {
    config.association_topic = root["association_topic"].as<std::string>();
  }
  if (!root["topics"] || !root["topics"].IsSequence() ||
    root["topics"].size() < 2U)
  {
    throw std::runtime_error("configuration must contain a topics sequence "
                             "with a reference and associated sensors");
  }

  std::unordered_set<std::string> seen_topics;
  for (const auto & node : root["topics"]) {
    SensorConfig sensor;
    sensor.topic = node["name"].as<std::string>();
    sensor.name = node["sensor_name"] ? node["sensor_name"].as<std::string>() :
      sensor.topic;
    sensor.type = parse_sensor_type(node["type"].as<std::string>());
    sensor.timestamp_offset_ms = node["timestamp_offset_ms"] ?
      node["timestamp_offset_ms"].as<int64_t>() :
      0;
    if (sensor.topic.empty() || !seen_topics.emplace(sensor.topic).second) {
      throw std::runtime_error(
          "configured topics must be nonempty and unique: " + sensor.topic);
    }
    config.sensors.push_back(std::move(sensor));
  }

  if (config.sensors.front().type != SensorType::PointCloud2) {
    throw std::runtime_error(
        "the first configured topic must be the PointCloud2 reference");
  }
  if (config.sensors.front().timestamp_offset_ms != 0) {
    throw std::runtime_error(
        "the reference topic cannot have a timestamp offset");
  }
  if (seen_topics.count(config.association_topic) != 0U ||
    config.association_topic.empty())
  {
    throw std::runtime_error(
        "association_topic must be nonempty and distinct from sensor topics");
  }
  return config;
}

fs::path normalized_path(const fs::path & path)
{
  std::error_code error;
  auto result = fs::weakly_canonical(path, error);
  if (error) {
    return fs::absolute(path).lexically_normal();
  }
  return result;
}

void validate_paths(const Options & options)
{
  std::error_code error;
  if (!fs::is_directory(options.input, error) || error) {
    throw std::runtime_error("input bag directory does not exist: " +
                             options.input.string());
  }
  if (!fs::is_regular_file(options.config, error) || error) {
    throw std::runtime_error("configuration file does not exist: " +
                             options.config.string());
  }
  if (options.validate_only) {
    if (!fs::is_directory(options.output, error) || error) {
      throw std::runtime_error("output bag directory does not exist: " +
                               options.output.string());
    }
  } else {
    const auto output_status = fs::symlink_status(options.output, error);
    if (error && error != std::errc::no_such_file_or_directory) {
      throw std::runtime_error("could not inspect output path: " +
                               error.message());
    }
    if (!error && output_status.type() != fs::file_type::not_found) {
      throw std::runtime_error("output path already exists: " +
                               options.output.string());
    }
  }
  if (normalized_path(options.input) == normalized_path(options.output)) {
    throw std::runtime_error("input and output paths must be different");
  }
  error.clear();
  const fs::path parent = normalized_path(options.output).parent_path();
  if (!fs::is_directory(parent, error) || error) {
    throw std::runtime_error("output parent directory does not exist: " +
                             parent.string());
  }
}

int64_t to_nanoseconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * kNanosecondsPerSecond +
         static_cast<int64_t>(stamp.nanosec);
}

int64_t checked_offset_ns(int64_t offset_ms)
{
  if (offset_ms >
    std::numeric_limits<int64_t>::max() / kNanosecondsPerMillisecond ||
    offset_ms <
    std::numeric_limits<int64_t>::min() / kNanosecondsPerMillisecond)
  {
    throw std::runtime_error(
        "timestamp_offset_ms is outside the supported range");
  }
  return offset_ms * kNanosecondsPerMillisecond;
}

int64_t checked_add(int64_t left, int64_t right)
{
  if ((right > 0 && left > std::numeric_limits<int64_t>::max() - right) ||
    (right < 0 && left < std::numeric_limits<int64_t>::min() - right))
  {
    throw std::runtime_error("timestamp arithmetic overflow");
  }
  return left + right;
}

int64_t checked_subtract(int64_t left, int64_t right)
{
  if ((right < 0 && left > std::numeric_limits<int64_t>::max() + right) ||
    (right > 0 && left < std::numeric_limits<int64_t>::min() + right))
  {
    throw std::runtime_error("timestamp arithmetic overflow");
  }
  return left - right;
}

uint64_t absolute_difference(int64_t left, int64_t right)
{
  if (left >= right) {
    return static_cast<uint64_t>(left) - static_cast<uint64_t>(right);
  }
  return static_cast<uint64_t>(right) - static_cast<uint64_t>(left);
}

template<typename MessageT>
std::unique_ptr<MessageT>
deserialize(const rosbag2_storage::SerializedBagMessage & source)
{
  if (!source.serialized_data) {
    throw std::runtime_error("record on '" + source.topic_name +
                             "' has no serialized payload");
  }
  rclcpp::SerializedMessage serialized(*source.serialized_data);
  auto message = std::make_unique<MessageT>();
  rclcpp::Serialization<MessageT> serialization;
  try {
    serialization.deserialize_message(&serialized, message.get());
  } catch (const std::exception & error) {
    throw std::runtime_error("could not deserialize '" + source.topic_name +
                             "' at receive timestamp " +
                             std::to_string(source.recv_timestamp) + ": " +
                             error.what());
  }
  return message;
}

template<typename MessageT>
IndexedRecord
make_indexed_record(
  const MessageT & message,
  const rosbag2_storage::SerializedBagMessage & source,
  uint64_t source_record_index, uint64_t source_topic_index)
{
  IndexedRecord record;
  record.stamp = message.header.stamp;
  record.frame_id = message.header.frame_id;
  record.stamp_ns = to_nanoseconds(message.header.stamp);
  record.source_record_index = source_record_index;
  record.source_topic_index = source_topic_index;
  record.recv_timestamp_ns = source.recv_timestamp;
  record.send_timestamp_ns = source.send_timestamp;
  return record;
}

IndexedRecord
extract_record(
  const SensorConfig & config,
  const rosbag2_storage::SerializedBagMessage & source,
  uint64_t source_record_index, uint64_t source_topic_index)
{
  switch (config.type) {
    case SensorType::PointCloud2:
      return make_indexed_record(
        *deserialize<sensor_msgs::msg::PointCloud2>(source), source,
        source_record_index, source_topic_index);
    case SensorType::Image:
      return make_indexed_record(*deserialize<sensor_msgs::msg::Image>(source),
                               source, source_record_index, source_topic_index);
    case SensorType::CompressedImage:
      return make_indexed_record(
        *deserialize<sensor_msgs::msg::CompressedImage>(source), source,
        source_record_index, source_topic_index);
  }
  throw std::runtime_error("invalid sensor type");
}

rosbag2_storage::StorageOptions storage_options(
  const fs::path & uri,
  const std::string & storage_id)
{
  rosbag2_storage::StorageOptions options;
  options.uri = uri.string();
  options.storage_id = storage_id;
  options.max_cache_size = 0;
  return options;
}

void require_file_order(rosbag2_cpp::Reader & reader)
{
  const rosbag2_storage::ReadOrder order(rosbag2_storage::ReadOrder::File,
    false);
  if (!reader.set_read_order(order)) {
    throw std::runtime_error(
        "the storage plugin does not support deterministic file-order reading");
  }
}

std::vector<rosbag2_storage::TopicMetadata>
collect_topics(
  rosbag2_cpp::Reader & reader,
  const rosbag2_storage::BagMetadata & metadata)
{
  auto topics = reader.get_all_topics_and_types();
  std::unordered_map<std::string, std::size_t> indices;
  for (std::size_t index = 0; index < topics.size(); ++index) {
    const auto inserted = indices.emplace(topics[index].name, index);
    if (!inserted.second &&
      topics[inserted.first->second].type != topics[index].type)
    {
      throw std::runtime_error("input bag has conflicting types for topic: " +
                               topics[index].name);
    }
  }
  for (const auto & information : metadata.topics_with_message_count) {
    const auto & topic = information.topic_metadata;
    if (indices.emplace(topic.name, topics.size()).second) {
      topics.push_back(topic);
    }
  }
  return topics;
}

void validate_configured_topics(
  const Configuration & config,
  const std::vector<rosbag2_storage::TopicMetadata> & topics)
{
  std::unordered_map<std::string, std::string> types;
  for (const auto & topic : topics) {
    types.emplace(topic.name, topic.type);
  }
  if (types.count(config.association_topic) != 0U) {
    throw std::runtime_error(
        "input already contains the configured association topic: " +
        config.association_topic);
  }
  for (const auto & sensor : config.sensors) {
    const auto found = types.find(sensor.topic);
    if (found == types.end()) {
      throw std::runtime_error(
          "configured sensor topic is absent from input: " + sensor.topic);
    }
    const std::string expected = ros_message_type(sensor.type);
    if (found->second != expected) {
      throw std::runtime_error("configured sensor topic '" + sensor.topic +
                               "' has type '" + found->second +
                               "', expected '" + expected + "'");
    }
  }
}

std::vector<std::vector<IndexedRecord>> index_sensor_records(
  const Options & options, const Configuration & config,
  rosbag2_storage::BagMetadata & input_metadata,
  std::vector<rosbag2_storage::TopicMetadata> & input_topics,
  std::vector<rosbag2_storage::MessageDefinition> & input_definitions)
{
  rosbag2_cpp::Reader reader;
  reader.open(storage_options(options.input, config.storage_id),
              rosbag2_cpp::ConverterOptions{});
  require_file_order(reader);
  input_metadata = reader.get_metadata();
  input_topics = collect_topics(reader, input_metadata);
  reader.get_all_message_definitions(input_definitions);
  validate_configured_topics(config, input_topics);

  std::unordered_map<std::string, std::size_t> config_index;
  for (std::size_t index = 0; index < config.sensors.size(); ++index) {
    config_index.emplace(config.sensors[index].topic, index);
  }

  std::vector<std::vector<IndexedRecord>> records(config.sensors.size());
  std::vector<uint64_t> topic_indices(config.sensors.size(), 0U);
  uint64_t source_record_index = 0;
  while (reader.has_next()) {
    auto source = reader.read_next();
    const auto found = config_index.find(source->topic_name);
    if (found != config_index.end()) {
      const std::size_t sensor_index = found->second;
      records[sensor_index].push_back(
          extract_record(config.sensors[sensor_index], *source,
                         source_record_index, topic_indices[sensor_index]++));
    }
    ++source_record_index;
    if (source_record_index % 10000U == 0U) {
      std::cout << "Indexed " << source_record_index << " / "
                << input_metadata.message_count << " input records\r"
                << std::flush;
    }
  }
  std::cout << "Indexed " << source_record_index << " / "
            << input_metadata.message_count << " input records" << std::endl;
  reader.close();

  if (source_record_index != input_metadata.message_count) {
    throw std::runtime_error("input metadata reports " +
                             std::to_string(input_metadata.message_count) +
                             " records, but the reader returned " +
                             std::to_string(source_record_index));
  }
  for (std::size_t index = 0; index < records.size(); ++index) {
    if (records[index].empty()) {
      throw std::runtime_error("configured sensor topic contains no records: " +
                               config.sensors[index].topic);
    }
    std::stable_sort(records[index].begin(), records[index].end(),
      [](const IndexedRecord & left, const IndexedRecord & right) {
        if (left.stamp_ns != right.stamp_ns) {
          return left.stamp_ns < right.stamp_ns;
        }
        return left.source_topic_index <
               right.source_topic_index;
                     });
  }
  return records;
}

std::size_t nearest_index(
  const std::vector<IndexedRecord> & records,
  int64_t target_ns, std::size_t & cursor)
{
  if (cursor >= records.size()) {
    throw std::runtime_error(
        "nearest-search cursor is outside the sensor index");
  }
  while (cursor + 1U < records.size() &&
    absolute_difference(records[cursor + 1U].stamp_ns, target_ns) <
    absolute_difference(records[cursor].stamp_ns, target_ns))
  {
    ++cursor;
  }
  return cursor;
}

AssociationEntry make_entry(
  const SensorConfig & config,
  const IndexedRecord & record,
  int64_t reference_stamp_ns,
  int64_t target_stamp_ns)
{
  AssociationEntry entry;
  entry.name = config.name;
  entry.topic = config.topic;
  entry.message_type = sensor_type_name(config.type);
  entry.stamp = record.stamp;
  entry.timestamp_offset_ms = config.timestamp_offset_ms;
  entry.delta_from_reference_ns =
    checked_subtract(record.stamp_ns, reference_stamp_ns);
  entry.residual_ns = checked_subtract(record.stamp_ns, target_stamp_ns);
  entry.source_record_index = record.source_record_index;
  entry.source_topic_index = record.source_topic_index;
  entry.source_recv_timestamp_ns = record.recv_timestamp_ns;
  entry.source_send_timestamp_ns = record.send_timestamp_ns;
  return entry;
}

void update_statistics(
  MatchStatistics & statistics,
  const AssociationEntry & entry,
  std::size_t reference_position,
  std::size_t match_position)
{
  ++statistics.matches;
  statistics.unique_topic_indices.emplace(entry.source_topic_index);
  statistics.min_delta_ns =
    std::min(statistics.min_delta_ns, entry.delta_from_reference_ns);
  statistics.max_delta_ns =
    std::max(statistics.max_delta_ns, entry.delta_from_reference_ns);
  statistics.sum_delta_ns +=
    static_cast<long double>(entry.delta_from_reference_ns);
  statistics.min_residual_ns =
    std::min(statistics.min_residual_ns, entry.residual_ns);
  statistics.max_residual_ns =
    std::max(statistics.max_residual_ns, entry.residual_ns);
  statistics.sum_residual_ns += static_cast<long double>(entry.residual_ns);
  if (match_position < reference_position) {
    ++statistics.previous_index_matches;
  } else if (match_position == reference_position) {
    ++statistics.same_index_matches;
  } else {
    ++statistics.next_index_matches;
  }
}

std::vector<AssociationGroup>
build_associations(
  const Configuration & config,
  const std::vector<std::vector<IndexedRecord>> & records,
  std::vector<MatchStatistics> & statistics)
{
  const auto & references = records.front();
  std::vector<std::size_t> cursors(records.size(), 0U);
  std::vector<std::size_t> zero_offset_cursors(records.size(), 0U);
  statistics.clear();
  for (std::size_t sensor_index = 1; sensor_index < config.sensors.size();
    ++sensor_index)
  {
    statistics.emplace_back(config.sensors[sensor_index]);
  }

  std::vector<AssociationGroup> groups;
  groups.reserve(references.size());
  for (std::size_t reference_index = 0; reference_index < references.size();
    ++reference_index)
  {
    const auto & reference = references[reference_index];
    AssociationGroup group;
    group.header.stamp = reference.stamp;
    group.header.frame_id = reference.frame_id;
    group.id = reference_index;
    group.reference_lidar = make_entry(config.sensors.front(), reference,
                                       reference.stamp_ns, reference.stamp_ns);

    for (std::size_t sensor_index = 1; sensor_index < config.sensors.size();
      ++sensor_index)
    {
      const int64_t target_stamp_ns = checked_add(
          reference.stamp_ns,
          checked_offset_ns(config.sensors[sensor_index].timestamp_offset_ms));
      const std::size_t match_index = nearest_index(
          records[sensor_index], target_stamp_ns, cursors[sensor_index]);
      const auto & match = records[sensor_index][match_index];
      auto entry = make_entry(config.sensors[sensor_index], match,
                              reference.stamp_ns, target_stamp_ns);

      const std::size_t zero_offset_index =
        nearest_index(records[sensor_index], reference.stamp_ns,
                        zero_offset_cursors[sensor_index]);
      auto & sensor_statistics = statistics[sensor_index - 1U];
      update_statistics(sensor_statistics, entry, reference_index, match_index);
      if (records[sensor_index][zero_offset_index].source_record_index !=
        match.source_record_index)
      {
        ++sensor_statistics.different_from_zero_offset;
      }

      if (config.sensors[sensor_index].type == SensorType::PointCloud2) {
        group.associated_lidars.push_back(std::move(entry));
      } else {
        group.cameras.push_back(std::move(entry));
      }
    }
    groups.push_back(std::move(group));
  }
  return groups;
}

rosbag2_storage::TopicMetadata
association_topic_metadata(const std::string & topic_name)
{
  rosbag2_storage::TopicMetadata metadata;
  metadata.name = topic_name;
  metadata.type = "multi_lidar_cam_association/msg/AssociationGroup";
  metadata.serialization_format = "cdr";
  rclcpp::QoS qos(rclcpp::KeepLast(10));
  qos.reliable().durability_volatile();
  metadata.offered_qos_profiles.push_back(qos);
  return metadata;
}

void create_input_topics(
  rosbag2_cpp::Writer & writer,
  const std::vector<rosbag2_storage::TopicMetadata> & topics,
  const std::vector<rosbag2_storage::MessageDefinition> & definitions)
{
  std::unordered_map<std::string, rosbag2_storage::MessageDefinition>
  definitions_by_type;
  for (const auto & definition : definitions) {
    definitions_by_type.try_emplace(definition.topic_type, definition);
  }
  for (const auto & topic : topics) {
    const auto definition = definitions_by_type.find(topic.type);
    if (definition == definitions_by_type.end()) {
      writer.create_topic(
          topic,
          rosbag2_storage::MessageDefinition::empty_message_definition_for(
              topic.type));
    } else {
      writer.create_topic(topic, definition->second);
    }
  }
}

void write_association_group(
  rosbag2_cpp::Writer & writer,
  const AssociationGroup & group,
  const std::string & topic_name)
{
  auto serialized = std::make_shared<rclcpp::SerializedMessage>();
  rclcpp::Serialization<AssociationGroup> serialization;
  serialization.serialize_message(&group, serialized.get());
  writer.write(serialized, topic_name,
               "multi_lidar_cam_association/msg/AssociationGroup",
               group.reference_lidar.source_recv_timestamp_ns,
               group.reference_lidar.source_send_timestamp_ns);
}

void copy_bag_and_add_groups(
  const Options & options, const Configuration & config,
  const rosbag2_storage::BagMetadata & input_metadata,
  const std::vector<rosbag2_storage::TopicMetadata> & input_topics,
  const std::vector<rosbag2_storage::MessageDefinition> & input_definitions,
  const std::vector<AssociationGroup> & groups)
{
  std::unordered_map<uint64_t, std::size_t> group_by_source_record;
  for (std::size_t index = 0; index < groups.size(); ++index) {
    const auto inserted = group_by_source_record.emplace(
        groups[index].reference_lidar.source_record_index, index);
    if (!inserted.second) {
      throw std::runtime_error(
          "multiple association groups refer to one top-LiDAR record");
    }
  }

  rosbag2_cpp::Reader reader;
  reader.open(storage_options(options.input, config.storage_id),
              rosbag2_cpp::ConverterOptions{});
  require_file_order(reader);

  rosbag2_cpp::Writer writer;
  writer.open(storage_options(options.output, config.storage_id),
              rosbag2_cpp::ConverterOptions{});
  create_input_topics(writer, input_topics, input_definitions);
  writer.create_topic(association_topic_metadata(config.association_topic));

  uint64_t copied_records = 0;
  uint64_t association_records = 0;
  while (reader.has_next()) {
    auto source = reader.read_next();
    writer.write(source);

    const auto group = group_by_source_record.find(copied_records);
    if (group != group_by_source_record.end()) {
      write_association_group(writer, groups[group->second],
                              config.association_topic);
      ++association_records;
    }
    ++copied_records;
    if (copied_records % 5000U == 0U) {
      std::cout << "Copied " << copied_records << " / "
                << input_metadata.message_count << " original records\r"
                << std::flush;
    }
  }
  reader.close();
  writer.close();
  std::cout << "Copied " << copied_records << " / "
            << input_metadata.message_count << " original records and wrote "
            << association_records << " association groups" << std::endl;

  if (copied_records != input_metadata.message_count) {
    throw std::runtime_error("not every input record was copied");
  }
  if (association_records != groups.size()) {
    throw std::runtime_error("not every association group was written");
  }
}

std::map<std::string, std::pair<rosbag2_storage::TopicMetadata, uint64_t>>
topic_counts(const rosbag2_storage::BagMetadata & metadata)
{
  std::map<std::string, std::pair<rosbag2_storage::TopicMetadata, uint64_t>>
  result;
  for (const auto & information : metadata.topics_with_message_count) {
    const auto inserted = result.emplace(
        information.topic_metadata.name,
        std::make_pair(information.topic_metadata, information.message_count));
    if (!inserted.second) {
      inserted.first->second.second += information.message_count;
    }
  }
  return result;
}

bool equal_topic_metadata(
  const rosbag2_storage::TopicMetadata & left,
  const rosbag2_storage::TopicMetadata & right)
{
  return left.name == right.name && left.type == right.type &&
         left.serialization_format == right.serialization_format &&
         left.type_description_hash == right.type_description_hash &&
         rosbag2_storage::serialize_rclcpp_qos_vector(
             left.offered_qos_profiles) ==
         rosbag2_storage::serialize_rclcpp_qos_vector(
                 right.offered_qos_profiles);
}

std::map<std::string, rosbag2_storage::MessageDefinition> definitions_by_type(
  const std::vector<rosbag2_storage::MessageDefinition> & definitions)
{
  std::map<std::string, rosbag2_storage::MessageDefinition> result;
  for (const auto & definition : definitions) {
    const auto inserted = result.emplace(definition.topic_type, definition);
    if (!inserted.second && !(inserted.first->second == definition)) {
      throw std::runtime_error(
          "bag contains conflicting message definitions for type: " +
          definition.topic_type);
    }
  }
  return result;
}

bool equal_serialized_payload(
  const rosbag2_storage::SerializedBagMessage & left,
  const rosbag2_storage::SerializedBagMessage & right)
{
  if (!left.serialized_data || !right.serialized_data) {
    return left.serialized_data == right.serialized_data;
  }
  if (left.serialized_data->buffer_length !=
    right.serialized_data->buffer_length)
  {
    return false;
  }
  return std::memcmp(left.serialized_data->buffer,
                     right.serialized_data->buffer,
                     left.serialized_data->buffer_length) == 0;
}

void validate_group_record(
  const rosbag2_storage::SerializedBagMessage & source,
  const std::vector<AssociationGroup> & expected_groups,
  std::vector<bool> & seen_groups)
{
  const auto group = deserialize<AssociationGroup>(source);
  if (group->id >= expected_groups.size()) {
    throw std::runtime_error(
        "output contains an association group with an invalid id");
  }
  if (seen_groups[group->id]) {
    throw std::runtime_error(
        "output contains a duplicate association group id");
  }
  if (!(*group == expected_groups[group->id])) {
    throw std::runtime_error("output association group differs from "
                             "independently recomputed group " +
                             std::to_string(group->id));
  }
  if (source.recv_timestamp !=
    group->reference_lidar.source_recv_timestamp_ns ||
    source.send_timestamp !=
    group->reference_lidar.source_send_timestamp_ns)
  {
    throw std::runtime_error(
        "association group bag timestamps differ from its top-LiDAR reference");
  }
  seen_groups[group->id] = true;
}

void validate_output(
  const Options & options, const Configuration & config,
  const rosbag2_storage::BagMetadata & expected_input_metadata,
  const std::vector<rosbag2_storage::MessageDefinition>
  & expected_input_definitions,
  const std::vector<AssociationGroup> & expected_groups)
{
  rosbag2_cpp::Reader input_reader;
  input_reader.open(storage_options(options.input, config.storage_id),
                    rosbag2_cpp::ConverterOptions{});
  require_file_order(input_reader);
  rosbag2_cpp::Reader output_reader;
  output_reader.open(storage_options(options.output, config.storage_id),
                     rosbag2_cpp::ConverterOptions{});
  require_file_order(output_reader);

  const auto output_metadata = output_reader.get_metadata();
  const auto input_counts = topic_counts(expected_input_metadata);
  const auto output_counts = topic_counts(output_metadata);
  if (output_counts.size() != input_counts.size() + 1U) {
    throw std::runtime_error("output topic count is not input topic count plus "
                             "the association topic");
  }
  for (const auto & expected : input_counts) {
    const auto actual = output_counts.find(expected.first);
    if (actual == output_counts.end()) {
      throw std::runtime_error("output is missing input topic: " +
                               expected.first);
    }
    if (actual->second.second != expected.second.second) {
      throw std::runtime_error(
          "output message count differs for input topic: " + expected.first);
    }
    if (!equal_topic_metadata(actual->second.first, expected.second.first)) {
      throw std::runtime_error("output metadata differs for input topic: " +
                               expected.first);
    }
  }
  const auto association_count = output_counts.find(config.association_topic);
  if (association_count == output_counts.end() ||
    association_count->second.second != expected_groups.size())
  {
    throw std::runtime_error(
        "output association topic has the wrong message count");
  }
  if (output_metadata.message_count !=
    expected_input_metadata.message_count + expected_groups.size())
  {
    throw std::runtime_error("output total record count is incorrect");
  }

  std::vector<rosbag2_storage::MessageDefinition> output_definitions;
  output_reader.get_all_message_definitions(output_definitions);
  const auto expected_definitions =
    definitions_by_type(expected_input_definitions);
  const auto actual_definitions = definitions_by_type(output_definitions);
  for (const auto & expected : expected_definitions) {
    const auto actual = actual_definitions.find(expected.first);
    if (actual == actual_definitions.end() ||
      !(actual->second == expected.second))
    {
      throw std::runtime_error(
          "output did not preserve the message definition for: " +
          expected.first);
    }
  }

  std::vector<bool> seen_groups(expected_groups.size(), false);
  uint64_t compared_original_records = 0;
  uint64_t compared_association_records = 0;
  while (input_reader.has_next()) {
    const auto expected = input_reader.read_next();
    std::shared_ptr<rosbag2_storage::SerializedBagMessage> actual;
    while (true) {
      if (!output_reader.has_next()) {
        throw std::runtime_error(
            "output ended before every input record was found");
      }
      actual = output_reader.read_next();
      if (actual->topic_name != config.association_topic) {
        break;
      }
      validate_group_record(*actual, expected_groups, seen_groups);
      ++compared_association_records;
    }

    if (expected->topic_name != actual->topic_name ||
      expected->recv_timestamp != actual->recv_timestamp ||
      expected->send_timestamp != actual->send_timestamp ||
      !equal_serialized_payload(*expected, *actual))
    {
      throw std::runtime_error(
          "output original record differs at input record index " +
          std::to_string(compared_original_records));
    }
    ++compared_original_records;
    if (compared_original_records % 10000U == 0U) {
      std::cout << "Verified " << compared_original_records << " / "
                << expected_input_metadata.message_count
                << " original records\r" << std::flush;
    }
  }

  while (output_reader.has_next()) {
    const auto actual = output_reader.read_next();
    if (actual->topic_name != config.association_topic) {
      throw std::runtime_error(
          "output contains an original record not present in the input");
    }
    validate_group_record(*actual, expected_groups, seen_groups);
    ++compared_association_records;
  }
  input_reader.close();
  output_reader.close();

  if (compared_original_records != expected_input_metadata.message_count ||
    compared_association_records != expected_groups.size() ||
    std::find(seen_groups.begin(), seen_groups.end(), false) !=
    seen_groups.end())
  {
    throw std::runtime_error("output record validation totals are incorrect");
  }
  std::cout << "Verified " << compared_original_records
            << " byte-identical original records, " << input_counts.size()
            << " preserved input topics, and " << compared_association_records
            << " association groups" << std::endl;
}

double milliseconds(int64_t nanoseconds)
{
  return static_cast<double>(nanoseconds) / 1'000'000.0;
}

void write_summary(
  const Options & options, const Configuration & config,
  const rosbag2_storage::BagMetadata & input_metadata,
  const std::vector<AssociationGroup> & groups,
  const std::vector<MatchStatistics> & statistics)
{
  YAML::Node root;
  root["input_bag"] = normalized_path(options.input).string();
  root["output_bag"] = normalized_path(options.output).string();
  root["reference_topic"] = config.sensors.front().topic;
  root["association_topic"] = config.association_topic;
  root["input_records"] = input_metadata.message_count;
  root["copied_input_records"] = input_metadata.message_count;
  root["association_groups"] = groups.size();
  root["output_records"] = input_metadata.message_count + groups.size();
  root["original_records_modified"] = 0;
  root["validation"]["input_topics_preserved"] = true;
  root["validation"]["input_records_byte_identical"] = true;
  root["validation"]["receive_and_send_timestamps_preserved"] = true;
  root["validation"]["message_definitions_preserved"] = true;
  root["validation"]["association_groups_recomputed"] = true;

  for (const auto & value : statistics) {
    YAML::Node sensor;
    sensor["name"] = value.config.name;
    sensor["topic"] = value.config.topic;
    sensor["type"] = sensor_type_name(value.config.type);
    sensor["timestamp_offset_ms"] = value.config.timestamp_offset_ms;
    sensor["matches"] = value.matches;
    sensor["unique_source_messages"] = value.unique_topic_indices.size();
    sensor["reused_matches"] =
      value.matches - value.unique_topic_indices.size();
    sensor["previous_index_matches"] = value.previous_index_matches;
    sensor["same_index_matches"] = value.same_index_matches;
    sensor["next_index_matches"] = value.next_index_matches;
    sensor["different_from_zero_offset"] = value.different_from_zero_offset;
    sensor["delta_from_reference_ms"]["min"] = milliseconds(value.min_delta_ns);
    sensor["delta_from_reference_ms"]["mean"] =
      static_cast<double>(value.sum_delta_ns / value.matches / 1'000'000.0L);
    sensor["delta_from_reference_ms"]["max"] = milliseconds(value.max_delta_ns);
    sensor["residual_from_target_ms"]["min"] =
      milliseconds(value.min_residual_ns);
    sensor["residual_from_target_ms"]["mean"] = static_cast<double>(
      value.sum_residual_ns / value.matches / 1'000'000.0L);
    sensor["residual_from_target_ms"]["max"] =
      milliseconds(value.max_residual_ns);
    root["sensors"].push_back(sensor);
  }

  const fs::path summary_path = options.output / "association_summary.yaml";
  std::ofstream stream(summary_path);
  if (!stream) {
    throw std::runtime_error("could not create association summary: " +
                             summary_path.string());
  }
  stream << std::setprecision(12) << root;
  if (!stream) {
    throw std::runtime_error("could not write association summary: " +
                             summary_path.string());
  }
  std::cout << "Association summary: " << summary_path << std::endl;
}

void run(const Options & options)
{
  validate_paths(options);
  const Configuration config = load_configuration(options.config);
  std::cout << "Reference topic: " << config.sensors.front().topic << std::endl;
  std::cout << "Indexing configured sensor header timestamps..." << std::endl;

  rosbag2_storage::BagMetadata input_metadata;
  std::vector<rosbag2_storage::TopicMetadata> input_topics;
  std::vector<rosbag2_storage::MessageDefinition> input_definitions;
  auto records = index_sensor_records(options, config, input_metadata,
                                      input_topics, input_definitions);

  std::vector<MatchStatistics> statistics;
  const auto groups = build_associations(config, records, statistics);
  std::cout << "Built " << groups.size()
            << " association groups in memory from compact indices"
            << std::endl;

  if (!options.validate_only) {
    copy_bag_and_add_groups(options, config, input_metadata, input_topics,
                            input_definitions, groups);
  }
  std::cout << "Validating output against the input record by record..."
            << std::endl;
  validate_output(options, config, input_metadata, input_definitions, groups);
  write_summary(options, config, input_metadata, groups, statistics);
}

}  // namespace

int main(int argc, char **argv)
{
  try {
    rclcpp::init(argc, argv);
    const Options options = parse_arguments(argc, argv);
    run(options);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    std::cerr << "associate_bag failed: " << error.what() << std::endl;
    return 1;
  }
}
