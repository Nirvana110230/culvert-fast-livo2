#pragma once

#include "LIVMapper.h"
#include <rosbag2_cpp/reader.hpp>
#include <map>
#include <chrono>
#include <thread>
#include <fstream>
#include <limits>
#include <cmath>

// Deliver the recorded CDR messages to the production callbacks in bag order.
// The caller drains every ready estimator update before asking for more input.
class BagInput {
public:
  BagInput(LIVMapper& mapper, const char* path) : mapper_(mapper) {
    reader_.open(path);
    start_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(reader_.get_metadata().starting_time.time_since_epoch()).count();
    if (const char* limit=std::getenv("STUDY_PREFIX_SECONDS")) prefix_=std::stod(limit);
    unpaced_ = std::getenv("FAST_LIVO2_OFFLINE_UNPACED") != nullptr;
    first_measurement_ns_ = minimumStamp("FAST_LIVO2_OFFLINE_START_STAMP");
    first_imu_ns_ = std::max(first_measurement_ns_, minimumStamp("FAST_LIVO2_OFFLINE_IMU_START_STAMP"));
    rosbag2_storage::StorageFilter filter;
    filter.topics = {mapper.lid_topic, mapper.imu_topic};
    if (mapper.img_en) filter.topics.push_back(mapper.img_topic);
    const std::map<std::string, std::string> types = {
      {mapper.lid_topic, "livox_ros_driver2/msg/CustomMsg"},
      {mapper.imu_topic, "sensor_msgs/msg/Imu"}, {mapper.img_topic, "sensor_msgs/msg/Image"}};
    for (const auto& name : filter.topics) {
      for (const auto& topic : reader_.get_metadata().topics_with_message_count) {
        if (topic.topic_metadata.name == name && topic.topic_metadata.type == types.at(name))
          expected_[name] = topic.message_count;
      }
      if (!expected_.count(name) || expected_.at(name) == 0)
        throw std::runtime_error("Missing or incompatible bag topic " + name);
    }
    reader_.set_filter(filter);
  }

  bool next() {
    if (!reader_.has_next()) return false;
    const auto message = reader_.read_next();
    double offset=(message->time_stamp-start_ns_)*1e-9;
    if (prefix_>0 && offset>prefix_) { prefix_done_=true; return false; }
    if (!started_) { first_=std::chrono::steady_clock::now(); started_=true; }
    auto due=first_+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(offset));
    if (!unpaced_) std::this_thread::sleep_until(due);
    double late=std::chrono::duration<double>(std::chrono::steady_clock::now()-due).count();
    max_late_=std::max(max_late_,late); last_offset_=offset;
    if (offset>=next_report_) {
      pace_<<std::fixed<<std::setprecision(6)<<offset<<','<<late<<','<<max_late_<<std::endl;
      next_report_=offset+1; max_late_=0;
    }
    const auto& name = message->topic_name;
    if (name == mapper_.imu_topic)
      deliver<sensor_msgs::msg::Imu>(*message, &LIVMapper::imu_cbk, first_imu_ns_);
    else if (name == mapper_.lid_topic)
      deliver<livox_ros_driver2::msg::CustomMsg>(*message, &LIVMapper::livox_pcl_cbk, first_measurement_ns_);
    else if (name == mapper_.img_topic)
      deliver<sensor_msgs::msg::Image>(*message, &LIVMapper::img_cbk, first_measurement_ns_);
    else throw std::runtime_error("Unexpected unfiltered bag topic " + name);
    ++counts_[name];
    return true;
  }

  void verify() const {
    if (!prefix_done_ && counts_ != expected_)
      throw std::runtime_error("Bag did not read the expected topic counts");
    for (const auto& topic : expected_) {
      if (!offered_.count(topic.first))
        throw std::runtime_error("Replay selected no records for " + topic.first);
    }
  }

private:
  static int64_t minimumStamp(const char* setting) {
    const char* stamp = std::getenv(setting);
    if (!stamp) return std::numeric_limits<int64_t>::min();
    const double start = std::stod(stamp);
    if (!std::isfinite(start) || start < 0 || start >= 2147483648.0)
      throw std::runtime_error(std::string("Invalid replay start measurement stamp: ") + setting);
    return std::llround(start * 1e9);
  }

  template<class T, class Callback>
  void deliver(const rosbag2_storage::SerializedBagMessage& record, Callback callback, int64_t first_stamp) {
    auto message = decode<T>(record);
    const auto& stamp = message->header.stamp;
    const int64_t ns = int64_t{stamp.sec} * 1000000000 + stamp.nanosec;
    if (ns < first_stamp) return;
    (mapper_.*callback)(message);
    ++offered_[record.topic_name];
  }

  template<class T> static std::shared_ptr<T> decode(const rosbag2_storage::SerializedBagMessage& record) {
    auto output = std::make_shared<T>();
    rclcpp::SerializedMessage serialized(*record.serialized_data);
    rclcpp::Serialization<T>().deserialize_message(&serialized, output.get());
    return output;
  }
  std::chrono::steady_clock::time_point first_;
  int64_t start_ns_=0, first_measurement_ns_=0, first_imu_ns_=0;
  bool started_=false, prefix_done_=false, unpaced_=false;
  double prefix_=0, next_report_=0, max_late_=0, last_offset_=0;
  std::ofstream pace_{"pace.csv"};
  LIVMapper& mapper_;
  rosbag2_cpp::Reader reader_;
  std::map<std::string, size_t> expected_, counts_, offered_;
};
