// Copyright (c) 2024, D-Robotics.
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

#include "hb_audio_capture.h"

#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include "speech_engine.h"
#include <json/json.h>

namespace hobot {
namespace audio {

HBAudioCapture::HBAudioCapture(const std::string &node_name,
                               const rclcpp::NodeOptions &options)
    : rclcpp::Node(node_name, options) {
  
  std::string tros_distro
      = std::string(std::getenv("TROS_DISTRO")? std::getenv("TROS_DISTRO") : "");
  // asr_model_path_ = "/opt/tros/" + tros_distro + "/lib/sensevoice_ros2_audio/model/";
  // cmd_word_path_ = "/opt/tros/" + tros_distro + "/lib/sensevoice_ros2_audio/config/cmd_word.json";
  asr_model_path_ = "/home/sunrise/data/model/";
  cmd_word_path_ = "/home/sunrise/data/config/cmd_word.json";

  // 声明并获取参数
  this->declare_parameter<std::string>("audio_sub_topic_name", audio_sub_topic_name_);
  this->declare_parameter<std::string>("audio_pub_topic_name", audio_pub_topic_name_);
  this->declare_parameter<std::string>("asr_pub_topic_name", asr_pub_topic_name_);
  this->declare_parameter<std::string>("asr_model", asr_model_);
  this->declare_parameter<int>("push_wakeup", push_wakeup_);
  this->declare_parameter<std::string>("wakeup_name", wakeup_name_);

  this->get_parameter<std::string>("audio_sub_topic_name", audio_sub_topic_name_);
  this->get_parameter<std::string>("audio_pub_topic_name", audio_pub_topic_name_);
  this->get_parameter<std::string>("asr_pub_topic_name", asr_pub_topic_name_);
  this->get_parameter<std::string>("asr_model", asr_model_);
  this->get_parameter<int>("push_wakeup", push_wakeup_);
  this->get_parameter<std::string>("wakeup_name", wakeup_name_);
  
  if (wakeup_name_.length() > 0) {
    wakeup_name_1_ = wakeup_name_ + ",";
  }

  asr_model_path_ += asr_model_;
  std::stringstream ss;
  ss << "Parameter:"
     << "\n audio_sub_topic_name: " << audio_sub_topic_name_
     << "\n audio_pub_topic_name: " << audio_pub_topic_name_
     << "\n asr_pub_topic_name: " << asr_pub_topic_name_
     << "\n asr_model_path_: " << asr_model_path_
     << "\n push_wakeup: " << push_wakeup_;
  RCLCPP_WARN(rclcpp::get_logger("sensevoice_ros2_audio"), "%s", ss.str().c_str());

  // 为订阅者定义一个兼容的 QoS 策略
  auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
  // 使用新的 QoS 策略创建音频话题的订阅
  audio_subscription_ = this->create_subscription<audio_common_msgs::msg::AudioStamped>(
      audio_sub_topic_name_, qos, std::bind(&HBAudioCapture::AudioTopicCallback, this, std::placeholders::_1));
}

HBAudioCapture::~HBAudioCapture() { DeInit(); }

int HBAudioCapture::Init() {
  v_cmd_word_ = std::make_shared<std::vector<std::string>>();
  std::ifstream cmd_word(cmd_word_path_);
  if (cmd_word.is_open()) {
    Json::Value root;
    cmd_word >> root;
    if (root.isMember("cmd_word") && root["cmd_word"].isArray()) {
      const Json::Value& cmdWords = root["cmd_word"];
      for (const auto& word : cmdWords) {
        std::cout << "命令词: " << word.asString() << std::endl;
        v_cmd_word_->push_back(word.asString());
      }
    }
    cmd_word.close();
  }  

  RCLCPP_INFO(rclcpp::get_logger("sensevoice_ros2_audio"), "Initializing speech engine...");
  RCLCPP_WARN_STREAM(rclcpp::get_logger("sensevoice_ros2_audio"),
    "asr_model_path_ is [" << asr_model_path_ << "]");
   speech_engine::Instance()->Init(asr_model_path_, wakeup_name_, v_cmd_word_,
       std::bind(&HBAudioCapture::AudioASRFunc, this, std::placeholders::_1),
       std::bind(&HBAudioCapture::AudioCmdDataFunc, this, std::placeholders::_1));

  RCLCPP_WARN(rclcpp::get_logger("sensevoice_ros2_audio"), "init success");

  // 创建发布器
  msg_publisher_ = this->create_publisher<audio_msg::msg::SmartAudioData>(
      audio_pub_topic_name_, 10);
  asr_msg_publisher_ = this->create_publisher<std_msgs::msg::String>(asr_pub_topic_name_, 10);
  is_init_ = true;
  return 0;
}

int HBAudioCapture::DeInit() {
  RCLCPP_INFO(rclcpp::get_logger("sensevoice_ros2_audio"), "deinit");
  if (!is_init_) return 0;
  speech_engine::Instance()->Stop();
  speech_engine::Instance()->DeInit();
  is_init_ = false;
  return 0;
}

int HBAudioCapture::Run() {
  if (!is_init_) {
    RCLCPP_ERROR(rclcpp::get_logger("sensevoice_ros2_audio"), "HBAudioCapture not init.");
    return -1;
  }
  RCLCPP_INFO(rclcpp::get_logger("sensevoice_ros2_audio"), "Starting speech engine and spinning node.");
  speech_engine::Instance()->Start();
  rclcpp::spin(this->get_node_base_interface());
  return 0;
}

void HBAudioCapture::AudioTopicCallback(const audio_common_msgs::msg::AudioStamped::SharedPtr msg) {
    if (!is_init_) {
        return;
    }
    
    // 根据消息定义，音频数据在 `int16_data` 字段中。
    // 我们检查此字段以获取传入的音频。
    if (msg->audio.audio_data.int16_data.empty()) {
        RCLCPP_DEBUG(rclcpp::get_logger("sensevoice_ros2_audio"), "Received empty audio data.");
        return;
    }
    
    auto vec_ptr = std::make_shared<std::vector<double>>();
    vec_ptr->reserve(msg->audio.audio_data.int16_data.size());
    for (const auto& sample : msg->audio.audio_data.int16_data) {
        // 将 int16_t 转换为 double 以供 speech engine 使用。
        // speech engine 内部会处理归一化。
        vec_ptr->push_back(static_cast<double>(sample));
    }

    if (!vec_ptr->empty()) {
        speech_engine::Instance()->send_data(vec_ptr);
    }
}

void HBAudioCapture::AudioCmdDataFunc(std::string cmd_word) {
  RCLCPP_WARN(rclcpp::get_logger("sensevoice_ros2_audio"), "recv cmd word:%s", cmd_word.c_str());
  audio_msg::msg::SmartAudioData::UniquePtr frame(new audio_msg::msg::SmartAudioData());
  frame->frame_type.value = frame->frame_type.SMART_AUDIO_TYPE_CMD_WORD;
  frame->cmd_word = cmd_word;
  msg_publisher_->publish(std::move(frame));
}

void HBAudioCapture::AudioASRFunc(std::string asr) {
  if (asr.length() > 0) {
    RCLCPP_WARN(rclcpp::get_logger("sensevoice_ros2_audio"), "asr msg:%s", asr.c_str());
    if ((push_wakeup_) && (asr == wakeup_name_)) {
      auto message = std::make_unique<std_msgs::msg::String>();
      message->data = asr;
      RCLCPP_WARN(rclcpp::get_logger("sensevoice_ros2_audio"), "asr publish:%s", asr.c_str());
      asr_msg_publisher_->publish(std::move(message));
    }
    size_t pos = asr.find(wakeup_name_, 0);  
    size_t pos1 = asr.find(wakeup_name_1_, 0);      
    if (pos1 != std::string::npos) {
      if (pos1 < (asr.length() - wakeup_name_1_.length())) {
        std::string asr_msg;
        asr_msg.append(asr, pos1 + wakeup_name_1_.length(), asr.length() - pos1 - wakeup_name_1_.length());
        auto message = std::make_unique<std_msgs::msg::String>();
        message->data = asr_msg;
        RCLCPP_WARN(rclcpp::get_logger("sensevoice_ros2_audio"), "asr publish:%s", asr_msg.c_str());
        asr_msg_publisher_->publish(std::move(message));
      }
    } else if (pos != std::string::npos) {
      if (pos < (asr.length() - wakeup_name_.length())) {
        std::string asr_msg;
        asr_msg.append(asr, pos + wakeup_name_.length(), asr.length() - pos - wakeup_name_.length());
        auto message = std::make_unique<std_msgs::msg::String>();
        message->data = asr_msg;
        RCLCPP_WARN(rclcpp::get_logger("sensevoice_ros2_audio"), "asr publish:%s", asr_msg.c_str());
        asr_msg_publisher_->publish(std::move(message));
      }
    }
  }
}

}  // namespace audio
}  // namespace hobot


