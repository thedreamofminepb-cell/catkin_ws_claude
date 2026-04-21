#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
避障语音提醒节点：订阅轨迹跟踪的障碍物反馈，在检测到障碍物时播放语音提醒。
默认订阅 /ros_end_control/feedback（action feedback），无需修改 C++。
也可订阅 /obstacle_voice_alert（Bool），需在控制节点中发布该话题。
"""

import rospy
import subprocess
import os
from std_msgs.msg import Bool

try:
    from scan_icp_matcher.msg import action1Feedback
    HAS_ACTION_FEEDBACK = True
except ImportError:
    HAS_ACTION_FEEDBACK = False

COOLDOWN_SEC = 5.0  # 两次播放最小间隔（秒）
LAST_PLAY_TIME = [0.0]  # 用列表以便在回调里修改
LAST_OBSTACLE = [False]  # 仅障碍从无到有时播放


def get_package_path():
    try:
        return rospy.get_param("obstacle_voice_alert/sound_file", "")
    except Exception:
        pass
    try:
        import rospkg
        rp = rospkg.RosPack()
        pkg_path = rp.get_path("ros_robot_control_mqtt")
        return os.path.join(pkg_path, "sounds", "obstacle_alert.wav")
    except Exception:
        return ""


def play_sound():
    """播放语音：优先 wav 文件，否则尝试 espeak 中文 TTS。"""
    now = rospy.get_time()
    if now - LAST_PLAY_TIME[0] < COOLDOWN_SEC:
        return
    LAST_PLAY_TIME[0] = now

    wav_path = get_package_path()
    if wav_path and os.path.isfile(wav_path):
        try:
            subprocess.Popen(
                ["aplay", "-q", wav_path],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            rospy.loginfo("避障语音: 播放 wav %s", wav_path)
            return
        except Exception as e:
            rospy.logwarn("aplay 播放失败: %s", e)

    # 使用 espeak 中文 TTS（需安装: sudo apt install espeak）
    try:
        subprocess.Popen(
            ["espeak", "-v", "zh", "检测到障碍物，正在避障"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        rospy.loginfo("避障语音: espeak 中文 TTS")
    except FileNotFoundError:
        rospy.logwarn_throttle(60, "未找到 espeak，请安装: sudo apt install espeak")
    except Exception as e:
        rospy.logwarn("espeak 播放失败: %s", e)


def callback_bool(msg):
    if msg.data:
        play_sound()


def callback_action_feedback(msg):
    """从 action feedback 检测障碍：仅在从无到有时播放，避免重复。"""
    if getattr(msg, "obstacle", False):
        if not LAST_OBSTACLE[0]:
            play_sound()
        LAST_OBSTACLE[0] = True
    else:
        LAST_OBSTACLE[0] = False


def main():
    rospy.init_node("obstacle_voice_alert", anonymous=False)
    cooldown = rospy.get_param("~cooldown_sec", COOLDOWN_SEC)
    global COOLDOWN_SEC
    COOLDOWN_SEC = float(cooldown)
    use_action_feedback = rospy.get_param("~use_action_feedback", True)

    if use_action_feedback and HAS_ACTION_FEEDBACK:
        rospy.Subscriber("/ros_end_control/feedback", action1Feedback, callback_action_feedback)
        rospy.loginfo("避障语音提醒节点已启动，订阅 /ros_end_control/feedback（action）")
    else:
        if use_action_feedback and not HAS_ACTION_FEEDBACK:
            rospy.logwarn("未找到 scan_icp_matcher，改用 /obstacle_voice_alert 话题")
        rospy.Subscriber("/obstacle_voice_alert", Bool, callback_bool)
        rospy.loginfo("避障语音提醒节点已启动，订阅 /obstacle_voice_alert")
    rospy.spin()


if __name__ == "__main__":
    main()
