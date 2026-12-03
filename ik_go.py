#!/usr/bin/env python3
"""
IK로 손끝(검지 끝) 위치를 지정해 팔 이동 (천공 2.0 Pro / TK-IK 모델 사용)

  python3 ik_go.py where                        # 지금 검지 끝 위치 출력 (mm, 골반 기준)
  python3 ik_go.py teach button --hand right     # 지금 검지 끝 위치·방향을 'button'으로 저장
  python3 ik_go.py go button --off -30           # 버튼 기준 검지 방향으로 30mm 뒤 (press_ready)
  python3 ik_go.py go button --off 2 --speed 0.05  # 2mm 안쪽 (누름)
  python3 ik_go.py go button --dy 10             # 버튼 기준 좌(+y)로 10mm
  python3 ik_go.py list

시뮬레이션 (실물에 명령 안 보냄, RViz에서 확인 — 먼저 python3 sim_view.py 실행)
  python3 ik_go.py simset press_on               # 시뮬 자세를 pose.py 저장 자세로 맞춤
  python3 ik_go.py teach button --hand right --sim
  python3 ik_go.py go button --off -30 --sim

좌표 (골반 pelvis 기준, URDF와 같음): x 앞(+), y 왼쪽(+), z 위(+)
--off  : 저장할 때의 검지 방향으로 이동 (+ 밀기 / - 빼기) [mm]
--dx/--dy/--dz : 골반 기준 평행이동 [mm]

이동은 손끝이 직선으로 가도록 5mm 간격 경유점마다 IK를 풀고, 관절 경로를 부드럽게 재생합니다.
팔 명령: /arm/status → /arm/cmd_pos (bodyctrl_msgs), 손: /inspire_hand/ctrl/{left,right}_hand
"""
import argparse, json, math, os, sys, time
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
# 기본: RViz GUI(tiangong2pro_tf)와 같은 URDF. 없으면 TK-IK URDF
_GUI_URDF = Path.home() / "tiangong2pro_tf/src/tiangong2pro_urdf/urdf/tiangong2.0_pro_with_hands.urdf"
_TKIK_URDF = Path.home() / "TK-IK/tienkung2pro_ik_v0.3/tienkung2_pro/urdf/tiangong2.0_pro.urdf"
DEF_URDF = _GUI_URDF if _GUI_URDF.exists() else _TKIK_URDF
ARM_J = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch", "elbow_yaw", "wrist_pitch", "wrist_roll"]
BASE_ID = {"l": 11, "r": 21}
# 검지 끝 패드 위치 (index_2 링크 기준, 메시에서 측정) [m]
TIP = {"l": np.array([0.0130, 0.0420, 0.0050]), "r": np.array([0.0130, 0.0420, -0.0045])}
RATE = 50.0
SIM_STATE = HERE / "ik_sim_state.json"
ALL_IDS = list(range(11, 18)) + list(range(21, 28))


def sim_load():
    if SIM_STATE.exists():
        return json.loads(SIM_STATE.read_text())
    poses = HERE / "poses.json"
    if poses.exists():
        p = json.loads(poses.read_text()).get("home")
        if p:
            return {"q": p["arm"], "hand": p.get("hand", {})}
    return {"q": {str(k): 0.0 for k in ALL_IDS}, "hand": {}}


def sim_save(st):
    tmp = SIM_STATE.with_suffix(".tmp")
    tmp.write_text(json.dumps(st))
    os.replace(tmp, SIM_STATE)


# ---------------------------------------------------------------- 운동학
class ArmKin:
    def __init__(self, urdf, side):
        import pinocchio as pin
        self.pin, self.side = pin, side
        full = pin.buildModelFromUrdf(str(urdf))
        keep = [f"{j}_{side}_joint" for j in ARM_J]
        lock = [full.getJointId(n) for n in full.names[1:] if n not in keep]
        self.model = pin.buildReducedModel(full, lock, pin.neutral(full))   # 다리·허리·머리·손가락 = 0 (검지 펴짐)
        self.data = self.model.createData()
        self.idx = [self.model.joints[self.model.getJointId(n)].idx_q for n in keep]
        self.fid = self.model.getFrameId(f"{'left' if side == 'l' else 'right'}_index_2")
        self.fid1 = self.model.getFrameId(f"{'left' if side == 'l' else 'right'}_index_1")
        self.lo = self.model.lowerPositionLimit[self.idx]
        self.hi = self.model.upperPositionLimit[self.idx]
        self.tip = TIP[side]

    def _q(self, q7):
        q = self.pin.neutral(self.model)
        q[self.idx] = q7
        return q

    def fk(self, q7):
        """검지 끝 위치(3), 회전(3x3), 검지 방향(3)"""
        pin = self.pin
        q = self._q(q7)
        pin.framesForwardKinematics(self.model, self.data, q)
        M = self.data.oMf[self.fid]
        p = M.translation + M.rotation @ self.tip
        base = self.data.oMf[self.fid1].translation
        d = p - base
        return p.copy(), M.rotation.copy(), d / np.linalg.norm(d)

    def ik(self, p_t, R_t, q0, w_rot=0.3, iters=300):
        pin = self.pin
        q7 = np.array(q0, float)
        for _ in range(iters):
            q = self._q(q7)
            pin.framesForwardKinematics(self.model, self.data, q)
            M = self.data.oMf[self.fid]
            r = M.rotation @ self.tip
            p = M.translation + r
            e = np.concatenate([p_t - p, w_rot * pin.log3(R_t @ M.rotation.T)])
            if np.linalg.norm(e[:3]) < 3e-4 and np.linalg.norm(e[3:]) / w_rot < 5e-3:
                break
            J = pin.computeFrameJacobian(self.model, self.data, q, self.fid,
                                         pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)[:, self.idx]
            S = np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])
            Jp = np.vstack([J[:3] - S @ J[3:], w_rot * J[3:]])
            lam = 1e-3
            dq = Jp.T @ np.linalg.solve(Jp @ Jp.T + lam * np.eye(6), e)
            q7 = np.clip(q7 + np.clip(dq, -0.2, 0.2), self.lo, self.hi)
        p, R, _ = self.fk(q7)
        perr = np.linalg.norm(p_t - p)
        rerr = np.linalg.norm(pin.log3(R_t @ R.T))
        return q7, perr, rerr


def slerp(R0, R1, a, pin):
    return R0 @ pin.exp3(a * pin.log3(R0.T @ R1))


# ---------------------------------------------------------------- ROS
def ros_read(need_hand):
    import rclpy
    from sensor_msgs.msg import JointState
    from bodyctrl_msgs.msg import MotorStatusMsg
    rclpy.init()
    node = rclpy.create_node("ik_go")
    arm, hand = {}, {}
    node.create_subscription(MotorStatusMsg, "/arm/status",
                             lambda m: arm.update({s.name: s.pos for s in m.status}), 10)
    for s in ("left", "right"):
        node.create_subscription(JointState, f"/inspire_hand/state/{s}_hand",
                                 lambda m, s=s: hand.__setitem__(s, list(m.position)[:6]), 10)
    t0 = time.time()
    ids = list(range(11, 18)) + list(range(21, 28))
    while time.time() - t0 < 5:
        rclpy.spin_once(node, timeout_sec=0.05)
        if all(k in arm for k in ids) and (not need_hand or len(hand) == 2):
            break
    if not all(k in arm for k in ids):
        sys.exit("[오류] /arm/status에서 팔 값을 못 받았습니다. (로봇 연결·source 확인)")
    return rclpy, node, arm, hand


def arm_q(arm, side):
    return np.array([arm[BASE_ID[side] + i] for i in range(7)], float)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["where", "teach", "go", "list", "show", "delete", "simset"])
    ap.add_argument("name", nargs="?")
    ap.add_argument("--hand", choices=["left", "right"], default="right", help="where/teach에 쓸 손 (기본 right)")
    ap.add_argument("--urdf", default=str(DEF_URDF))
    ap.add_argument("--file", default=str(HERE / "ik_targets.json"))
    ap.add_argument("--off", type=float, default=0.0, help="검지 방향 이동 [mm] (+밀기 -빼기)")
    ap.add_argument("--dx", type=float, default=0.0)
    ap.add_argument("--dy", type=float, default=0.0)
    ap.add_argument("--dz", type=float, default=0.0)
    ap.add_argument("--speed", type=float, default=0.15, help="관절 최대 속도 [rad/s]")
    ap.add_argument("--min-time", type=float, default=2.0)
    ap.add_argument("--max-deg", type=float, default=60.0, help="이보다 크게 도는 관절이 있으면 중지 (--force로 무시)")
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--no-hand", action="store_true")
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--sim", action="store_true", help="실물 대신 시뮬레이션(sim_view.py)에서 실행")
    a = ap.parse_args()
    path = Path(a.file)
    db = json.loads(path.read_text()) if path.exists() else {}

    if a.cmd == "simset":
        poses = json.loads((HERE / "poses.json").read_text()) if (HERE / "poses.json").exists() else {}
        if a.name == "zero":
            st = {"q": {str(k): 0.0 for k in ALL_IDS}, "hand": {}}
        elif a.name in poses:
            st = {"q": poses[a.name]["arm"], "hand": poses[a.name].get("hand", {})}
        else:
            sys.exit(f"pose.py에 '{a.name}' 자세가 없습니다. (zero 또는 python3 pose.py list 의 이름)")
        sim_save(st)
        print(f"시뮬 자세 = {a.name}")
        return
    if a.cmd == "list":
        for k, v in db.items():
            print(f"  {k:<16} {v['hand']:<5} 위치(mm) {np.round(np.array(v['p']) * 1000, 1).tolist()}  {v['time']}")
        return
    if a.cmd in ("show", "delete", "teach", "go") and not a.name:
        sys.exit("이름을 넣어 주세요. 예) python3 ik_go.py teach button")
    if a.cmd == "show":
        print(json.dumps(db.get(a.name) or sys.exit("없는 이름"), indent=1, ensure_ascii=False)); return
    if a.cmd == "delete":
        db.pop(a.name, None) or sys.exit("없는 이름")
        path.write_text(json.dumps(db, indent=2, ensure_ascii=False)); print("삭제:", a.name); return

    if a.cmd == "go":
        t = db.get(a.name) or sys.exit(f"'{a.name}'이 없습니다. (python3 ik_go.py list)")
        side_name = t["hand"]
    else:
        side_name = a.hand
    side = side_name[0]
    kin = ArmKin(a.urdf, side)
    if a.sim:
        rclpy, node = None, None
        st = sim_load()
        arm = {int(k): float(v) for k, v in st["q"].items()}
        hand = st.get("hand", {})
        print("[시뮬레이션] 실물 로봇에는 명령을 보내지 않습니다.")
    else:
        rclpy, node, arm, hand = ros_read(need_hand=not a.no_hand)

    def bye():
        if rclpy is not None:
            rclpy.shutdown()
    q_now = arm_q(arm, side)
    p_now, R_now, d_now = kin.fk(q_now)

    if a.cmd == "where":
        print(f"{side_name} 검지 끝 (골반 기준, mm): x {p_now[0]*1000:+.1f}  y {p_now[1]*1000:+.1f}  z {p_now[2]*1000:+.1f}")
        print(f"검지 방향: {np.round(d_now, 3).tolist()}")
        bye(); return

    if a.cmd == "teach":
        db[a.name] = {"time": time.strftime("%Y-%m-%d %H:%M"), "hand": side_name,
                      "p": p_now.round(5).tolist(), "R": R_now.round(6).tolist(), "dir": d_now.round(5).tolist(),
                      "q": q_now.round(4).tolist()}
        if side_name in hand:
            db[a.name]["hand_state"] = [round(float(x), 3) for x in hand[side_name]]
        path.write_text(json.dumps(db, indent=2, ensure_ascii=False))
        print(f"저장: {a.name} ({side_name})  검지 끝 mm {np.round(p_now*1000, 1).tolist()}  →  {path}")
        bye(); return

    # ---------------- go
    pin = kin.pin
    p_t = np.array(t["p"]) + np.array(t["dir"]) * a.off / 1000 + np.array([a.dx, a.dy, a.dz]) / 1000
    R_t = np.array(t["R"])
    dist = np.linalg.norm(p_t - p_now)
    n = max(1, int(math.ceil(dist / 0.005)))           # 5mm 간격 경유점
    path_q, q = [q_now], q_now
    for k in range(1, n + 1):
        al = k / n
        q, perr, rerr = kin.ik(p_now + (p_t - p_now) * al, slerp(R_now, R_t, al, pin), q)
        if perr > 0.005 or rerr > 0.1:
            bye()
            sys.exit(f"[중지] IK 실패: 경유점 {k}/{n}에서 위치 오차 {perr*1000:.1f}mm, 방향 오차 {math.degrees(rerr):.1f}° "
                     "(손이 닿지 않는 위치일 수 있음)")
        path_q.append(q)
    path_q = np.array(path_q)
    dq = path_q[-1] - q_now
    seg = np.abs(np.diff(path_q, axis=0)).sum(axis=0)     # 관절별 경로 길이
    dur = max(a.min_time, seg.max() / a.speed)
    ids = [BASE_ID[side] + i for i in range(7)]
    print(f"'{a.name}' {side_name}  목표 mm {np.round(p_t*1000, 1).tolist()}  이동 {dist*1000:.1f}mm, {dur:.1f}초, 경유점 {n}")
    for i, k in enumerate(ids):
        print(f"  {k} {ARM_J[i]:<15} {q_now[i]:+.3f} → {path_q[-1][i]:+.3f}  ({math.degrees(dq[i]):+6.1f}°)")
    big = np.degrees(np.abs(dq)).max()
    if big > a.max_deg and not a.force:
        bye()
        sys.exit(f"[중지] {big:.0f}° 넘게 도는 관절이 있습니다. 확인 후 --force (또는 pose.py로 가까이 이동 후 실행)")
    if a.dry:
        bye(); return

    if a.sim:
        st = sim_load()
        st["target"] = p_t.round(5).tolist()
        if not a.no_hand and "hand_state" in t:
            st.setdefault("hand", {})[side_name] = t["hand_state"]
        steps = max(1, int(dur * 25))
        for s_ in range(1, steps + 1):
            u = 0.5 * (1 - math.cos(math.pi * s_ / steps)) * n
            i0 = min(int(u), n - 1); f = u - i0
            qv = path_q[i0] + (path_q[i0 + 1] - path_q[i0]) * f
            for i, k in enumerate(ids):
                st["q"][str(k)] = round(float(qv[i]), 5)
            sim_save(st)
            time.sleep(1 / 25)
        print("완료 (시뮬레이션)")
        return

    from sensor_msgs.msg import JointState
    from bodyctrl_msgs.msg import CmdSetMotorPosition, SetMotorPosition
    arm_pub = node.create_publisher(CmdSetMotorPosition, "/arm/cmd_pos", 10)
    hand_pub = node.create_publisher(JointState, f"/inspire_hand/ctrl/{side_name}_hand", 10)
    time.sleep(0.3)
    if not a.no_hand and "hand_state" in t:
        m = JointState(); m.header.stamp = node.get_clock().now().to_msg()
        m.name = ["1", "2", "3", "4", "5", "6"]; m.position = [float(x) for x in t["hand_state"]]
        hand_pub.publish(m)

    def send(qv):
        msg = CmdSetMotorPosition(); msg.header.stamp = node.get_clock().now().to_msg()
        for i, k in enumerate(ids):
            c = SetMotorPosition(); c.name = k; c.pos = float(qv[i]); c.spd = 0.3; c.cur = 8.0
            msg.cmds.append(c)
        arm_pub.publish(msg)

    steps = max(1, int(dur * RATE))
    try:
        for s in range(1, steps + 1):
            u = 0.5 * (1 - math.cos(math.pi * s / steps)) * n      # 0..n 경로 위치
            i0 = min(int(u), n - 1); f = u - i0
            send(path_q[i0] + (path_q[i0 + 1] - path_q[i0]) * f)
            rclpy.spin_once(node, timeout_sec=0)
            time.sleep(1.0 / RATE)
        print("완료")
    except KeyboardInterrupt:
        send(arm_q(arm, side))
        print("\n중단: 현재 위치에서 정지")
        sys.exit(1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
