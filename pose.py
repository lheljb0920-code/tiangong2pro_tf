#!/usr/bin/env python3
"""
자세 저장·불러오기 (천공 2.0 Pro / 무강)

  python3 pose.py save 이름     # 지금 실물 자세(팔 14개 + 양손)를 poses.json에 저장
  python3 pose.py go 이름       # 저장한 자세로 서서히 이동
  python3 pose.py list          # 저장된 자세 목록
  python3 pose.py show 이름     # 저장된 값 보기
  python3 pose.py delete 이름   # 삭제
  python3 pose.py hand open     # 손가락만 모두 펴기 (팔은 그대로, close = 모두 접기)
  python3 pose.py go home --sim # 실물 대신 시뮬레이션(sim_view.py 화면)에서 천천히 이동

옵션
  --file poses.json   저장 파일 (기본: 이 스크립트와 같은 폴더의 poses.json)
  --speed 0.15        이동 속도 [rad/s] (가장 많이 움직이는 관절 기준)
  --min-time 2.0      최소 이동 시간 [s]
  --no-hand           손은 저장·이동하지 않음
  --dry               명령은 보내지 않고 이동 계획만 출력
  --arm left          왼팔(11~17)과 왼손만 이동 (right / both)
  --skip 26           특정 모터는 명령 제외 (쉼표로 여러 개)

명령 형식은 SDK 문서와 tiangong2pro_tf 저장소 기준
  팔  : /arm/status (bodyctrl_msgs/MotorStatusMsg) → /arm/cmd_pos (bodyctrl_msgs/CmdSetMotorPosition)
  손  : /inspire_hand/state/{left,right}_hand → /inspire_hand/ctrl/{left,right}_hand (sensor_msgs/JointState, 0=접음 1=폄)
"""
import argparse, json, math, sys, time
from pathlib import Path

ARM_IDS = [11, 12, 13, 14, 15, 16, 17, 21, 22, 23, 24, 25, 26, 27]
NAMES = {11: "왼 어깨 pitch", 12: "왼 어깨 roll", 13: "왼 어깨 yaw", 14: "왼 팔꿈치 pitch",
         15: "왼 팔꿈치 yaw", 16: "왼 손목 pitch", 17: "왼 손목 roll",
         21: "오른 어깨 pitch", 22: "오른 어깨 roll", 23: "오른 어깨 yaw", 24: "오른 팔꿈치 pitch",
         25: "오른 팔꿈치 yaw", 26: "오른 손목 pitch", 27: "오른 손목 roll"}
RATE = 50.0


def load(path):
    return json.loads(path.read_text()) if path.exists() else {}


SIM_STATE = Path(__file__).with_name("ik_sim_state.json")


def run_sim(a, poses):
    """시뮬레이션: ik_sim_state.json 을 천천히 바꿔 sim_view.py 화면에서 움직임 (실물 명령 없음)"""
    import os
    if SIM_STATE.exists():
        st = json.loads(SIM_STATE.read_text())
    elif "home" in poses:
        st = {"q": dict(poses["home"]["arm"]), "hand": dict(poses["home"].get("hand", {}))}
    else:
        st = {"q": {str(k): 0.0 for k in ARM_IDS}, "hand": {}}
    st.setdefault("hand", {})

    def save():
        tmp = SIM_STATE.with_suffix(".tmp")
        tmp.write_text(json.dumps(st))
        os.replace(tmp, SIM_STATE)

    sides = ["left", "right"] if a.arm == "both" else [a.arm]
    print("[시뮬레이션] 실물 로봇에는 명령을 보내지 않습니다.")
    if a.cmd == "save":
        sys.exit("시뮬레이션에서는 save를 쓰지 않습니다. (실물 자세만 저장)")
    if a.cmd == "hand":
        v = {"open": 1.0, "close": 0.0}.get(a.name)
        if v is None:
            sys.exit("사용법: python3 pose.py hand open|close --sim")
        for sd in sides:
            st["hand"][sd] = [v] * 6
        save(); print("완료 (시뮬레이션)")
        return
    p = poses.get(a.name) or sys.exit(f"'{a.name}' 자세가 없습니다. (python3 pose.py list)")
    skip = {int(x) for x in a.skip.split(",") if x.strip()}
    use = [k for k in ARM_IDS if k not in skip and
           (a.arm == "both" or (a.arm == "left" and k < 20) or (a.arm == "right" and k > 20))]
    start = {k: float(st["q"].get(str(k), 0.0)) for k in use}
    target = {k: float(p["arm"][str(k)]) for k in use}
    dmax = max(abs(target[k] - start[k]) for k in use)
    dur = max(a.min_time, dmax / a.speed)
    print(f"'{a.name}' 자세로 이동: 최대 {math.degrees(dmax):.1f}°, {dur:.1f}초")
    if a.dry:
        return
    if not a.no_hand and "hand" in p:
        for sd in sides:
            if sd in p["hand"]:
                st["hand"][sd] = p["hand"][sd]
    steps = max(1, int(dur * 25))
    for s_ in range(1, steps + 1):
        al = 0.5 * (1 - math.cos(math.pi * s_ / steps))
        for k in use:
            st["q"][str(k)] = round(start[k] + (target[k] - start[k]) * al, 5)
        save()
        time.sleep(1 / 25)
    print("완료 (시뮬레이션)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["save", "go", "list", "show", "delete", "hand"])
    ap.add_argument("name", nargs="?")
    ap.add_argument("--file", default=str(Path(__file__).with_name("poses.json")))
    ap.add_argument("--speed", type=float, default=0.15)
    ap.add_argument("--min-time", type=float, default=2.0)
    ap.add_argument("--no-hand", action="store_true")
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--arm", choices=["left", "right", "both"], default="both",
                    help="이동할 팔 (기본 both)")
    ap.add_argument("--skip", default="", help="명령을 보내지 않을 모터 번호, 예: 26")
    ap.add_argument("--sim", action="store_true", help="실물 대신 시뮬레이션(sim_view.py)에서 천천히 실행")
    a = ap.parse_args()
    path = Path(a.file)
    poses = load(path)

    if a.cmd == "list":
        if not poses:
            print("저장된 자세가 없습니다.")
        for k, v in poses.items():
            print(f"  {k:<20} 저장 {v.get('time','')}  손 {'포함' if 'hand' in v else '없음'}")
        return
    if not a.name:
        sys.exit("자세 이름을 넣어 주세요. 예) python3 pose.py save carry")
    if a.cmd == "show":
        p = poses.get(a.name) or sys.exit(f"'{a.name}' 자세가 없습니다.")
        for k in ARM_IDS:
            v = p["arm"][str(k)]
            print(f"  {k} {NAMES[k]:<14} {v:+.3f} rad ({math.degrees(v):+6.1f}°)")
        if "hand" in p:
            print("  왼손 ", p["hand"]["left"])
            print("  오른손", p["hand"]["right"])
        return
    if a.cmd == "delete":
        poses.pop(a.name, None) or sys.exit(f"'{a.name}' 자세가 없습니다.")
        path.write_text(json.dumps(poses, indent=2, ensure_ascii=False))
        print(f"삭제: {a.name}")
        return

    if a.sim:
        return run_sim(a, poses)

    import rclpy
    from sensor_msgs.msg import JointState
    from bodyctrl_msgs.msg import MotorStatusMsg, CmdSetMotorPosition, SetMotorPosition

    rclpy.init()
    node = rclpy.create_node("pose_tool")
    arm, hand = {}, {}
    node.create_subscription(MotorStatusMsg, "/arm/status",
                             lambda m: arm.update({s.name: s.pos for s in m.status}), 10)
    node.create_subscription(JointState, "/inspire_hand/state/left_hand",
                             lambda m: hand.__setitem__("left", list(m.position)[:6]), 10)
    node.create_subscription(JointState, "/inspire_hand/state/right_hand",
                             lambda m: hand.__setitem__("right", list(m.position)[:6]), 10)
    arm_pub = node.create_publisher(CmdSetMotorPosition, "/arm/cmd_pos", 10)
    lh_pub = node.create_publisher(JointState, "/inspire_hand/ctrl/left_hand", 10)
    rh_pub = node.create_publisher(JointState, "/inspire_hand/ctrl/right_hand", 10)

    if a.cmd == "hand":
        vals = {"open": 1.0, "close": 0.0}.get(a.name)
        if vals is None:
            sys.exit("사용법: python3 pose.py hand open|close [--arm left|right|both]")
        pubs = [pub for side, pub in (("left", lh_pub), ("right", rh_pub)) if a.arm in ("both", side)]
        t0 = time.time()
        while time.time() - t0 < 2.0 and any(pb.get_subscription_count() == 0 for pb in pubs):
            rclpy.spin_once(node, timeout_sec=0.05)
        m = JointState(); m.name = ["1", "2", "3", "4", "5", "6"]; m.position = [vals] * 6
        for _ in range(15):                      # 1.5초 동안 10Hz 반복 전송
            m.header.stamp = node.get_clock().now().to_msg()
            for pb in pubs:
                pb.publish(m)
            time.sleep(0.1)
        print(f"손 {'펴기' if vals else '접기'} 완료 ({a.arm})")
        rclpy.shutdown()
        return

    # 현재 상태 읽기
    t0 = time.time()
    need_hand = not a.no_hand
    while time.time() - t0 < 5:
        rclpy.spin_once(node, timeout_sec=0.05)
        if all(k in arm for k in ARM_IDS) and (not need_hand or len(hand) == 2):
            break
    if not all(k in arm for k in ARM_IDS):
        sys.exit("[오류] /arm/status에서 팔 14개 값을 못 받았습니다. (로봇 연결·source 확인)")
    if need_hand and len(hand) < 2:
        print("[경고] 손 상태를 못 받았습니다. 손은 제외합니다.")
        need_hand = False

    if a.cmd == "save":
        poses[a.name] = {"time": time.strftime("%Y-%m-%d %H:%M"),
                         "arm": {str(k): round(float(arm[k]), 4) for k in ARM_IDS}}
        if need_hand:
            poses[a.name]["hand"] = {s: [round(float(x), 3) for x in hand[s]] for s in ("left", "right")}
        path.write_text(json.dumps(poses, indent=2, ensure_ascii=False))
        print(f"저장: {a.name}  →  {path}")
        rclpy.shutdown()
        return

    # go
    skip = {int(x) for x in a.skip.split(",") if x.strip()}
    use = [k for k in ARM_IDS if k not in skip and
           (a.arm == "both" or (a.arm == "left" and k < 20) or (a.arm == "right" and k > 20))]
    if skip or a.arm != "both":
        print(f"보낼 모터: {use}")
    p = poses.get(a.name) or sys.exit(f"'{a.name}' 자세가 없습니다. (python3 pose.py list)")
    start = {k: float(arm[k]) for k in use}
    target = {k: float(p["arm"][str(k)]) for k in use}
    dmax = max(abs(target[k] - start[k]) for k in use)
    dur = max(a.min_time, dmax / a.speed)
    print(f"'{a.name}' 자세로 이동: 최대 {math.degrees(dmax):.1f}° ({NAMES[max(use, key=lambda k: abs(target[k]-start[k]))]}), {dur:.1f}초")
    if a.dry:
        for k in use:
            print(f"  {k} {NAMES[k]:<14} {start[k]:+.3f} → {target[k]:+.3f}  ({math.degrees(target[k]-start[k]):+6.1f}°)")
        rclpy.shutdown()
        return

    hand_msgs = []
    if need_hand and "hand" in p:
        for side, pub in (("left", lh_pub), ("right", rh_pub)):
            if a.arm != "both" and side != a.arm:
                continue
            m = JointState()
            m.name = ["1", "2", "3", "4", "5", "6"]
            m.position = [float(x) for x in p["hand"][side]]
            hand_msgs.append((pub, m))
        # 손 명령을 받는 쪽과 연결될 때까지 최대 2초 대기 (안 기다리면 첫 메시지가 사라질 수 있음)
        t0 = time.time()
        while time.time() - t0 < 2.0 and any(pub.get_subscription_count() == 0 for pub, _ in hand_msgs):
            rclpy.spin_once(node, timeout_sec=0.05)

    def send_hand():
        for pub, m in hand_msgs:
            m.header.stamp = node.get_clock().now().to_msg()
            pub.publish(m)

    steps = max(1, int(dur * RATE))
    try:
        for s in range(1, steps + 1):
            al = 0.5 * (1 - math.cos(math.pi * s / steps))
            msg = CmdSetMotorPosition()
            msg.header.stamp = node.get_clock().now().to_msg()
            for k in use:
                c = SetMotorPosition()
                c.name = k
                c.pos = start[k] + (target[k] - start[k]) * al
                c.spd = 0.3
                c.cur = 8.0
                msg.cmds.append(c)
            arm_pub.publish(msg)
            if s % 5 == 1:
                send_hand()                         # 손 명령을 이동 중 10Hz로 반복 전송
            rclpy.spin_once(node, timeout_sec=0)   # 실물 현재값 계속 갱신 (중단 시 사용)
            time.sleep(1.0 / RATE)
        print("완료")
    except KeyboardInterrupt:
        msg = CmdSetMotorPosition()
        for k in use:                           # 현재 위치에서 정지
            c = SetMotorPosition(); c.name = k; c.pos = float(arm[k]); c.spd = 0.3; c.cur = 8.0
            msg.cmds.append(c)
        arm_pub.publish(msg)
        print("\n중단: 현재 위치에서 정지")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
