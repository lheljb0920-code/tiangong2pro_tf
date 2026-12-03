#!/usr/bin/env python3
"""
버튼 누르기 GUI (pose.py 실행기)
  python3 pose_gui.py

- [▶ 버튼 누르기 실행] : point → press_ready → press_on(천천히) → 유지 → press_ready(천천히) → retreat → home
- [■ 정지]             : 지금 동작을 그 자리에서 멈추고 순서 중단
- 자세 버튼             : 저장된 자세(poses.json)로 바로 이동
- 자세 저장             : 지금 실물 자세를 이름 붙여 저장
pose.py와 같은 폴더에 두고 실행합니다.
"""
import json, os, signal, sys
from pathlib import Path
from PyQt5.QtCore import QProcess, QTimer, Qt
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (QApplication, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox,
                             QPushButton, QComboBox, QLabel, QLineEdit, QPlainTextEdit, QDoubleSpinBox,
                             QMessageBox, QListWidget, QListWidgetItem)

HERE = Path(__file__).resolve().parent
POSE = HERE / "pose.py"
POSES = HERE / "poses.json"


class Gui(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("펌프 버튼 누르기")
        self.proc = None
        self.queue = []
        self.stopped = False
        self.cur_step = -1

        v = QVBoxLayout(self)

        # 설정
        g = QGroupBox("설정")
        h = QHBoxLayout(g)
        h.addWidget(QLabel("움직일 팔"))
        self.arm = QComboBox()
        self.arm.addItems(["왼팔만 (시험 로봇)", "오른팔만", "양팔 (시연 로봇)"])
        h.addWidget(self.arm)
        h.addSpacing(20)
        h.addWidget(QLabel("누를 때 속도 [rad/s]"))
        self.slow = QDoubleSpinBox(); self.slow.setRange(0.02, 0.3); self.slow.setSingleStep(0.01); self.slow.setValue(0.05)
        h.addWidget(self.slow)
        h.addSpacing(20)
        h.addWidget(QLabel("누른 채 유지 [초]"))
        self.hold = QDoubleSpinBox(); self.hold.setRange(0.0, 5.0); self.hold.setSingleStep(0.1); self.hold.setValue(0.5)
        h.addWidget(self.hold)
        h.addStretch()
        v.addWidget(g)

        # 시나리오
        g = QGroupBox("시나리오")
        h = QHBoxLayout(g)
        self.steps = QListWidget(); self.steps.setMinimumHeight(165); self.steps.setMaximumHeight(175)
        h.addWidget(self.steps, 2)
        col = QVBoxLayout()
        self.run_btn = QPushButton("▶  버튼 누르기 실행")
        self.run_btn.setMinimumHeight(60)
        self.run_btn.setStyleSheet("background:#2f9e44;color:white;font-weight:bold;font-size:15px;")
        self.run_btn.clicked.connect(self.run_scenario)
        self.stop_btn = QPushButton("■  정지")
        self.stop_btn.setMinimumHeight(60)
        self.stop_btn.setStyleSheet("background:#e03131;color:white;font-weight:bold;font-size:15px;")
        self.stop_btn.clicked.connect(self.stop)
        col.addWidget(self.run_btn); col.addWidget(self.stop_btn)
        h.addLayout(col, 1)
        v.addWidget(g)
        self.fill_steps()

        # 자세 이동
        self.pose_box = QGroupBox("자세로 이동")
        self.pose_grid = QGridLayout(self.pose_box)
        v.addWidget(self.pose_box)

        # 자세 저장
        g = QGroupBox("지금 자세 저장 (GUI로 Execute 한 뒤)")
        h = QHBoxLayout(g)
        self.name = QLineEdit(); self.name.setPlaceholderText("자세 이름 (예: press_ready)")
        b = QPushButton("저장"); b.clicked.connect(self.save_pose)
        r = QPushButton("목록 새로고침"); r.clicked.connect(self.load_poses)
        h.addWidget(self.name); h.addWidget(b); h.addWidget(r)
        v.addWidget(g)

        # 로그
        self.log = QPlainTextEdit(); self.log.setReadOnly(True)
        self.log.setFont(QFont("Monospace", 9))
        v.addWidget(self.log, 1)

        self.load_poses()
        self.set_busy(False)
        self.resize(760, 680)
        if not POSE.exists():
            self.say(f"[오류] {POSE} 가 없습니다. pose_gui.py를 pose.py와 같은 폴더에 두세요.")

    # ---------- 화면 ----------
    def scenario(self):
        s = f"{self.slow.value():.2f}"
        return [("go", "point", []),
                ("go", "press_ready", []),
                ("go", "press_on", ["--speed", s, "--min-time", "1.5"]),
                ("wait", self.hold.value(), []),
                ("go", "press_ready", ["--speed", s, "--min-time", "1.5"]),
                ("go", "retreat", []),
                ("go", "home", [])]

    def fill_steps(self):
        self.steps.clear()
        names = {"point": "검지 펴기", "press_ready": "버튼 앞", "retreat": "더 뒤로 빼기", "home": "원래 자세"}
        for i, (kind, arg, extra) in enumerate(self.scenario()):
            if kind == "wait":
                t = f"{i+1}. 누른 채 유지"
            elif arg == "press_on":
                t = f"{i+1}. press_on (천천히 누름)"
            elif arg == "press_ready" and extra:
                t = f"{i+1}. press_ready (천천히 뗌)"
            else:
                t = f"{i+1}. {arg} ({names.get(arg, '')})"
            self.steps.addItem(QListWidgetItem("   " + t))

    def mark(self, idx, state):
        for i in range(self.steps.count()):
            it = self.steps.item(i)
            txt = it.text()[3:]
            if i < idx:
                it.setText("✔  " + txt)
            elif i == idx:
                it.setText(("▶  " if state == "run" else "✖  ") + txt)
            else:
                it.setText("   " + txt)

    def load_poses(self):
        while self.pose_grid.count():
            w = self.pose_grid.takeAt(0).widget()
            if w:
                w.deleteLater()
        try:
            poses = json.loads(POSES.read_text()) if POSES.exists() else {}
        except Exception as e:
            poses = {}
            self.say(f"[오류] poses.json 읽기 실패: {e}")
        if not poses:
            self.pose_grid.addWidget(QLabel("저장된 자세가 없습니다."), 0, 0)
        for i, name in enumerate(poses):
            b = QPushButton(name)
            b.setMinimumHeight(36)
            b.clicked.connect(lambda _, n=name: self.run_queue([("go", n, [])]))
            self.pose_grid.addWidget(b, i // 4, i % 4)
        self.set_busy(self.proc is not None)

    def say(self, t):
        self.log.appendPlainText(t)
        self.log.verticalScrollBar().setValue(self.log.verticalScrollBar().maximum())

    def set_busy(self, busy):
        self.run_btn.setEnabled(not busy)
        self.stop_btn.setEnabled(busy)
        self.pose_box.setEnabled(not busy)

    def arm_args(self):
        return [[ "--arm", "left"], ["--arm", "right"], []][self.arm.currentIndex()]

    # ---------- 실행 ----------
    def run_scenario(self):
        missing = [n for n in ("point", "press_ready", "press_on", "retreat", "home")
                   if n not in (json.loads(POSES.read_text()) if POSES.exists() else {})]
        if missing:
            QMessageBox.warning(self, "자세 없음", "저장되지 않은 자세: " + ", ".join(missing))
            return
        self.fill_steps()
        self.run_queue(self.scenario(), scenario=True)

    def run_queue(self, steps, scenario=False):
        if self.proc is not None:
            return
        self.queue = list(steps)
        self.stopped = False
        self.is_scenario = scenario
        self.cur_step = -1
        self.set_busy(True)
        self.say("=" * 50)
        self.next_step()

    def next_step(self):
        if self.stopped:
            return self.finish(False)
        if not self.queue:
            return self.finish(True)
        kind, arg, extra = self.queue.pop(0)
        self.cur_step += 1
        if self.is_scenario:
            self.mark(self.cur_step, "run")
        if kind == "wait":
            self.say(f"[대기] {arg:.1f}초")
            self.proc = "wait"
            QTimer.singleShot(int(arg * 1000), self._wait_done)
            return
        self.start(["go", arg] + extra + self.arm_args())

    def _wait_done(self):
        if self.proc == "wait":
            self.proc = None
            self.next_step()

    def start(self, args, on_done=None):
        p = QProcess(self)
        p.setWorkingDirectory(str(HERE))
        p.setProcessChannelMode(QProcess.MergedChannels)
        p.readyReadStandardOutput.connect(lambda: self.say(bytes(p.readAllStandardOutput()).decode(errors="replace").rstrip()))
        p.finished.connect(lambda code, _st: self._done(code, on_done))
        self.say("$ python3 pose.py " + " ".join(args))
        self.proc = p
        p.start(sys.executable, ["-u", str(POSE)] + args)

    def _done(self, code, on_done):
        self.proc = None
        if on_done:
            on_done(code)
            return
        if code != 0 and not self.stopped:
            self.say(f"[오류] 종료 코드 {code} — 순서를 중단합니다.")
            self.stopped = True
        self.next_step()

    def finish(self, ok):
        self.proc = None
        if self.is_scenario:
            if ok:
                self.mark(self.steps.count(), "done")
            else:
                self.mark(self.cur_step, "fail")
        self.say("완료" if ok else "중단됨")
        self.set_busy(False)

    def stop(self):
        self.stopped = True
        self.queue = []
        if isinstance(self.proc, QProcess) and self.proc.state() != QProcess.NotRunning:
            os.kill(int(self.proc.processId()), signal.SIGINT)   # pose.py: 그 자리에서 정지
            self.say("[정지] 현재 위치에서 멈춤")
        elif self.proc == "wait":
            self.proc = None
            self.finish(False)

    def save_pose(self):
        n = self.name.text().strip()
        if not n or not n.replace("_", "").isalnum():
            QMessageBox.warning(self, "이름", "영문·숫자·밑줄(_)로 된 이름을 넣어 주세요.")
            return
        poses = json.loads(POSES.read_text()) if POSES.exists() else {}
        if n in poses and QMessageBox.question(self, "덮어쓰기", f"'{n}'이 이미 있습니다. 덮어쓸까요?") != QMessageBox.Yes:
            return
        if self.proc is not None:
            return
        self.set_busy(True)

        def done(code):
            self.set_busy(False)
            self.load_poses()
        self.start(["save", n], on_done=done)

    def closeEvent(self, e):
        if isinstance(self.proc, QProcess) and self.proc.state() != QProcess.NotRunning:
            self.stop()
            self.proc.waitForFinished(3000)
        e.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    w = Gui()
    w.show()
    sys.exit(app.exec_())
