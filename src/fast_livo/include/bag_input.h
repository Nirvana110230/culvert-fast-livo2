#pragma once

#include "LIVMapper.h"
#include <rosbag2_cpp/reader.hpp>
#include <map>
#include <chrono>
#include <thread>
#include <fstream>

// Deliver the recorded CDR messages to the production callbacks in bag order.
// The caller drains every ready estimator update before asking for more input.
class BagInput {
public:
  BagInput(LIVMapper& mapper, const char* path) : mapper_(mapper) {
    reader_.open(path);
    start_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(reader_.get_metadata().starting_time.time_since_epoch()).count();
    if (const char* limit=std::getenv("STUDY_PREFIX_SECONDS")) prefix_=std::stod(limit);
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
    std::this_thread::sleep_until(due);
    double late=std::chrono::duration<double>(std::chrono::steady_clock::now()-due).count();
    max_late_=std::max(max_late_,late); last_offset_=offset;
    if (offset>=next_report_) {
      pace_<<std::fixed<<std::setprecision(6)<<offset<<','<<late<<','<<max_late_<<std::endl;
      next_report_=offset+1; max_late_=0;
    }
    const auto& name = message->topic_name;
    if (name == mapper_.imu_topic) mapper_.imu_cbk(decode<sensor_msgs::msg::Imu>(*message));
    else if (name == mapper_.lid_topic)
      mapper_.livox_pcl_cbk(decode<livox_ros_driver2::msg::CustomMsg>(*message));
    else if (name == mapper_.img_topic) mapper_.img_cbk(decode<sensor_msgs::msg::Image>(*message));
    else throw std::runtime_error("Unexpected unfiltered bag topic " + name);
    ++counts_[name];
    return true;
  }

  void verify() const {
    if (prefix_done_) return;
    if (counts_ != expected_) throw std::runtime_error("Bag did not deliver the expected topic counts");
  }

private:
  template<class T> static std::shared_ptr<T> decode(const rosbag2_storage::SerializedBagMessage& record) {
    auto output = std::make_shared<T>();
    rclcpp::SerializedMessage serialized(*record.serialized_data);
    rclcpp::Serialization<T>().deserialize_message(&serialized, output.get());
    return output;
  }
  std::chrono::steady_clock::time_point first_;
  int64_t start_ns_=0;
  bool started_=false, prefix_done_=false;
  double prefix_=0, next_report_=0, max_late_=0, last_offset_=0;
  std::ofstream pace_{"pace.csv"};
  LIVMapper& mapper_;
  rosbag2_cpp::Reader reader_;
  std::map<std::string, size_t> expected_, counts_;
};
