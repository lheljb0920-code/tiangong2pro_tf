#!/usr/bin/env python3
"""
IK 시뮬레이션 뷰어 — 실물 로봇에 명령을 보내지 않고 RViz에서만 확인
  python3 sim_view.py

- RViz를 띄우고, ik_sim_state.json(ik_go.py --sim 이 쓰는 파일)의 자세를 30Hz로 표시
- 빨간 공: 마지막 IK 목표 위치(검지 끝)
- 실물 RViz GUI와 같이 띄워도 됨 (이 화면의 TF는 sim/ 접두어라 서로 섞이지 않음)
"""
import json, os, subprocess, sys, tempfile, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
STATE = HERE / "ik_sim_state.json"
_GUI = Path.home() / "tiangong2pro_tf/src/tiangong2pro_urdf/urdf/tiangong2.0_pro_with_hands.urdf"
URDF = Path(os.environ.get("IK_URDF", _GUI))

ARM_J = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch", "elbow_yaw", "wrist_pitch", "wrist_roll"]
# 인스파이어 손 값 순서: 새끼, 약지, 중지, 검지, 엄지 굽힘, 엄지 회전 (1=폄, 0=접음)
FINGER = [("little_1", 1.333), ("ring_1", 1.333), ("middle_1", 1.333), ("index_1", 1.333),
          ("thumb_2", 0.48), ("thumb_1", 1.246)]

RVIZ = """Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Displays:
    - Class: rviz_default_plugins/Grid
      Name: Grid
      Enabled: true
      Reference Frame: sim/pelvis
    - Class: rviz_default_plugins/RobotModel
      Name: SimRobot
      Enabled: true
      Description Source: Topic
      Description Topic:
        Value: /ik_sim/robot_description
      TF Prefix: sim
    - Class: rviz_default_plugins/Marker
      Name: Target
      Enabled: true
      Topic:
        Value: /ik_sim/target
  Global Options:
    Fixed Frame: sim/pelvis
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: 2.2
      Focal Point: {X: 0.3, Y: 0, Z: 0.1}
      Pitch: 0.35
      Yaw: 0.6
Window Geometry:
  Width: 1100
  Height: 800
"""


def main():
    if not URDF.exists():
        sys.exit(f"[오류] URDF가 없습니다: {URDF}")
    import rclpy
    from sensor_msgs.msg import JointState
    from visualization_msgs.msg import Marker

    tmp = Path(tempfile.mkdtemp(prefix="ik_sim_"))
    (tmp / "sim.rviz").write_text(RVIZ)
    procs = [
        subprocess.Popen(["ros2", "run", "robot_state_publisher", "robot_state_publisher", "--ros-args",
                          "-r", "__node:=ik_sim_rsp",
                          "-p", f"robot_description:={URDF.read_text()}", "-p", "frame_prefix:=sim/",
                          "-r", "joint_states:=/ik_sim/joint_states",
                          "-r", "robot_description:=/ik_sim/robot_description"]),
        subprocess.Popen(["rviz2", "-d", str(tmp / "sim.rviz")]),
    ]
    rclpy.init()
    node = rclpy.create_node("ik_sim_view")
    js_pub = node.create_publisher(JointState, "/ik_sim/joint_states", 10)
    mk_pub = node.create_publisher(Marker, "/ik_sim/target", 10)
    print("시뮬레이션 뷰어 실행 중 (Ctrl+C 종료). 상태 파일:", STATE)

    names_other = ["hip_roll", "hip_pitch", "hip_yaw", "knee_pitch", "ankle_pitch", "ankle_roll"]
    try:
        while rclpy.ok() and all(p.poll() is None for p in procs[1:]):
            try:
                st = json.loads(STATE.read_text()) if STATE.exists() else {}
            except Exception:
                st = {}
            q = st.get("q", {})
            hand = st.get("hand", {})
            m = JointState()
            m.header.stamp = node.get_clock().now().to_msg()
            for side, base in (("l", 11), ("r", 21)):
                for i, j in enumerate(ARM_J):
                    m.name.append(f"{j}_{side}_joint"); m.position.append(float(q.get(str(base + i), 0.0)))
                for j in names_other:
                    m.name.append(f"{j}_{side}_joint"); m.position.append(0.0)
            for j in ("body_yaw_joint", "head_yaw_joint", "head_pitch_joint", "head_roll_joint"):
                m.name.append(j); m.position.append(0.0)
            for side in ("left", "right"):
                vals = hand.get(side, [1, 1, 1, 1, 1, 1])
                for (f, upper), v in zip(FINGER, vals):
                    m.name.append(f"{side}_{f}_joint"); m.position.append(float((1.0 - min(max(v, 0), 1)) * upper))
            js_pub.publish(m)

            t = st.get("target")
            mk = Marker()
            mk.header.frame_id = "sim/pelvis"; mk.header.stamp = m.header.stamp
            mk.ns, mk.id, mk.type = "target", 0, Marker.SPHERE
            if t:
                mk.action = Marker.ADD
                mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = t
                mk.pose.orientation.w = 1.0
                mk.scale.x = mk.scale.y = mk.scale.z = 0.015
                mk.color.r, mk.color.a = 1.0, 0.9
            else:
                mk.action = Marker.DELETE
            mk_pub.publish(mk)
            rclpy.spin_once(node, timeout_sec=0)
            time.sleep(1 / 30)
    except KeyboardInterrupt:
        pass
    finally:
        for p in procs:
            p.terminate()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
