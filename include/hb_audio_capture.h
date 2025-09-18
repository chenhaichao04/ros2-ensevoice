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

#ifndef HB_AUDIO_CAPTURE_H_
#define HB_AUDIO_CAPTURE_H_

#include <string>
#include <vector>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "audio_msg/msg/smart_audio_data.hpp"
#include "audio_common_msgs/msg/audio_stamped.hpp"

namespace hobot {
namespace audio {

class HBAudioCapture : public rclcpp::Node {
 public:
  HBAudioCapture(const std::string &node_name,
                 const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  ~HBAudioCapture();

  int Init();
  int DeInit();
  int Run();

 private:
  // 回调函数，用于处理订阅到的音频数据
  void AudioTopicCallback(const audio_common_msgs::msg::AudioStamped::SharedPtr msg);
  
  // ASR结果的回调函数
  void AudioASRFunc(std::string asr);
  
  // 命令词识别结果的回调函数
  void AudioCmdDataFunc(std::string cmd_word);

  // 发布处理后的智能音频数据
  rclcpp::Publisher<audio_msg::msg::SmartAudioData>::SharedPtr msg_publisher_;
  
  // 发布ASR识别结果
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr asr_msg_publisher_;
  
  // 订阅来自audio_common的音频流
  rclcpp::Subscription<audio_common_msgs::msg::AudioStamped>::SharedPtr audio_subscription_;

  bool is_init_ = false;
  std::string audio_pub_topic_name_ = "hb_audio_smart";
  std::string asr_pub_topic_name_ = "hb_asr_result";
  std::string audio_sub_topic_name_ = "/audio";
  std::string asr_model_path_ = "";
  std::string asr_model_ = "sense-voice-small-q4_k.gguf";
  std::string wakeup_name_ = "你好";
  std::string wakeup_name_1_ = "";
  int push_wakeup_ = 0;
  std::string cmd_word_path_ = "";
  std::shared_ptr<std::vector<std::string>> v_cmd_word_;
};

}  // namespace audio
}  // namespace hobot

#endif  // HB_AUDIO_CAPTURE_H_

