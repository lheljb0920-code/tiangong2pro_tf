# Walker TienKung 2.0 Pro — 자세 티칭 · IK 손끝 제어 · 버튼 누르기 시연

UBTECH **Walker TienKung(천공) 2.0 Pro** 휴머노이드의 팔·손을 **PC에서 ROS 2로 원격 제어**하는 작업 공간입니다.
실물 자세를 저장·재생하는 티칭 도구, 검지 끝 위치를 지정하는 IK 제어, 실물 없이 확인하는 RViz 시뮬레이터, 그리고 이를 묶은 **펌프 버튼 누르기 시연**(와이파이 무선, 오른손)을 담고 있습니다.

> 이 저장소는 [liuqingxiang2020/tiangong2pro_tf](https://github.com/liuqingxiang2020/tiangong2pro_tf)(Apache-2.0)를 기반으로 합니다.
> URDF·메시·launch 파일과 `bodyctrl_msgs` 패키지는 원작자 것이며, 원문 README는 [`readme_zh.md`](readme_zh.md)에 있습니다.
> 이 저장소에서 추가한 것은 아래 **추가한 도구** 표의 파일들입니다.

> ⚠ 이 프로젝트는 **제어용 PC**에서 실행합니다. 로봇 컴퓨터에서 직접 실행하는 것이 아닙니다.

---

## 추가한 도구

| 파일 | 역할 |
|---|---|
| `pose.py` | 실물 자세(팔 14축 + 양손 인스파이어 핸드)를 이름으로 저장하고, 저장한 자세로 서서히 이동 |
| `pose_gui.py` / `pose_gui.sh` | PyQt5 "펌프 버튼 누르기" GUI — 시연 순서 실행, 정지, 자세 버튼, 자세 저장 |
| `ik_go.py` | 검지 끝 위치를 티칭하고, 골반 기준 mm 단위 오프셋으로 이동 (Pinocchio IK, 5 mm 간격 직선 경유점) |
| `sim_view.py` | 실물에 명령을 보내지 않고 RViz에서 IK·자세 이동을 확인하는 시뮬레이션 뷰어 |
| `poses.json` | 저장된 자세 (`home`, `point`, `press_on`, `press_ready`, `retreat`, `hand_open` 등) |
| `ik_targets.json` | 티칭한 IK 목표 (`button` 등) |

### 제어 인터페이스

| 대상 | 상태 토픽 | 명령 토픽 | 메시지 |
|---|---|---|---|
| 팔 (모터 11~17 왼팔, 21~27 오른팔) | `/arm/status` | `/arm/cmd_pos` | `bodyctrl_msgs/MotorStatusMsg` → `CmdSetMotorPosition` |
| 손 (인스파이어) | `/inspire_hand/state/{left,right}_hand` | `/inspire_hand/ctrl/{left,right}_hand` | `sensor_msgs/JointState` (0 = 접음, 1 = 폄) |

---

## 프로젝트 구조

```text
.
├── src/tiangong2pro_urdf/      # URDF/Xacro, 메시, launch, RViz 설정 (원작자)
├── ros-humble-bodyctrl-msgs_*.deb  # bodyctrl_msgs 설치 패키지 (amd64 / arm64)
├── pose.py  pose_gui.py  pose_gui.sh
├── ik_go.py  sim_view.py
├── poses.json  ik_targets.json
└── readme_zh.md                # 원작자 README (중국어)
```

---

## 설치

**ROS 2 Humble** (Ubuntu 22.04) 기준입니다.

```bash
# ROS 의존성
sudo apt update
sudo apt install -y \
  ros-humble-joint-state-publisher ros-humble-joint-state-publisher-gui \
  ros-humble-robot-state-publisher ros-humble-rviz2 ros-humble-xacro \
  ros-humble-pinocchio python3-pyqt5 python3-numpy

# 로봇 제어 메시지 (PC가 x86_64면 amd64)
sudo dpkg -i ros-humble-bodyctrl-msgs_0.0.1-1_amd64.deb

# 빌드
cd ~/tiangong2pro_tf
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

> conda를 쓰는 PC라면 ROS 명령 전에 항상 `conda deactivate`를 먼저 실행합니다. conda의 Python이 ROS 패키지를 가립니다.

스크립트는 `~/tiangong2pro_tf` 경로를 기준으로 작성되어 있습니다. 다른 위치에 받았다면 `pose_gui.sh`, `sim_view.py`, `ik_go.py`의 경로를 맞춰 주세요.

---

## 시연 준비 — 새 로봇 · 새 장소

PC 터미널은 `jmrobotics@...:~$`, 로봇 터미널은 PC에서 `ssh ubuntu@192.168.41.1`로 접속한 `ubuntu@ubuntu:~$`입니다.

| 단계 | 내용 | 터미널 | 빈도 |
|---|---|---|---|
| 1 | 유선 연결 확인 | PC | 매번 |
| 2 | 로봇을 현장 와이파이에 연결 | PC → 로봇 | 장소마다 |
| 3 | 로봇 무선 설정 (부팅 때 와이파이 IP 자동 반영) | 로봇 | 로봇마다 1회 |
| 4 | 로봇 서비스 재시작 | 로봇 | 3번 이후 |
| 5 | PC 무선 설정 (로봇 IP 지정) | PC | 로봇 IP가 바뀔 때 |
| 6 | 무선 연결 확인 → 랜선 분리 | PC | 매번 |
| 7 | 현장 배치 | — | 장소마다 |
| 8 | 티칭 (자세 5개 다시 저장) | PC | 로봇·장소마다 |
| 9 | 실행 | PC | 시연 |

### 1. 유선 연결 확인

랜선을 연결한 상태에서 실행합니다.

```bash
# PC
conda deactivate
source /opt/ros/humble/setup.bash
ping -c 3 192.168.41.1
ros2 daemon stop
ros2 topic echo /arm/status --once
```

팔 값(name 11~27)이 나오고, `error`가 0이 아닌 모터가 없는지 확인합니다.

### 2. 로봇을 와이파이에 연결

```bash
# PC
ssh ubuntu@192.168.41.1
```

```bash
# 로봇 — 와이파이 이름·비밀번호를 바꿔서 입력
nmcli dev wifi list
sudo nmcli dev wifi connect "와이파이이름" password "비밀번호"
ip -4 addr show wlp2s0 | grep inet
```

`inet 192.168.x.x`가 로봇 IP입니다. 메모해 둡니다. 같은 와이파이에는 다음 부팅부터 자동으로 연결됩니다. 공유기에서 로봇 IP를 DHCP 예약(고정)해 두면 5번을 다시 할 필요가 없습니다.

### 3. 로봇 무선 설정 (로봇마다 한 번)

로봇의 DDS 설정(`/opt/dds_profile.xml`)은 기본적으로 유선 주소만 사용합니다. 아래 설정은 부팅할 때 와이파이 IP를 찾아 이 파일에 자동으로 넣습니다. 블록 전체를 한 번에 붙여넣으면 되고, 같은 로봇에서 다시 실행해도 문제없습니다.

```bash
# 로봇
sudo cp -n /opt/dds_profile.xml /opt/dds_profile.xml.orig
sudo tee /usr/local/bin/dds_wifi_ip.sh > /dev/null << 'EOS'
#!/bin/sh
F=/opt/dds_profile.xml
IP=""
for i in $(seq 1 40); do
  for d in /sys/class/net/*/wireless; do
    [ -e "$d" ] || continue
    IF=$(basename "$(dirname "$d")")
    IP=$(ip -4 -o addr show dev "$IF" | awk '{print $4}' | cut -d/ -f1 | head -1)
    [ -n "$IP" ] && break
  done
  [ -n "$IP" ] && break
  sleep 1
done
sed -i '/<address>/{/192\.168\.41\.\|127\.0\.0\.1/!d}' "$F"
[ -n "$IP" ] && sed -i "\#<address>127.0.0.1</address>#a <address>$IP</address>" "$F"
exit 0
EOS
sudo chmod +x /usr/local/bin/dds_wifi_ip.sh
sudo mkdir -p /etc/systemd/system/proc_manager.service.d
D=/etc/systemd/system/proc_manager.service.d/dds-wifi.conf
printf '[Service]\nExecStartPre=-/usr/local/bin/dds_wifi_ip.sh\n' | sudo tee $D
sudo systemctl daemon-reload
sudo /usr/local/bin/dds_wifi_ip.sh
grep "<address>" /opt/dds_profile.xml
```

마지막 출력에 주소 3개(`192.168.41.1` / `127.0.0.1` / 로봇 IP)가 나오면 정상입니다.

### 4. 로봇 서비스 재시작

> ⚠ 재시작하는 동안 로봇 제어가 잠깐 꺼집니다. 서 있는 상태라면 넘어지므로 **반드시 호이스트에 매단 상태에서** 합니다.

```bash
# 로봇
sudo systemctl restart proc_manager.service
```

1~2분 뒤 확인합니다. `192.168.0.16` 자리에 로봇 IP를 넣으세요.

```bash
# 로봇
ss -ulnp | grep 192.168.0.16 | head -3
```

줄이 나오면 정상입니다. 이어서 리모컨으로 자가점검(A)을 한 뒤 상체 제어 모드로 전환합니다(G 가운데 + E 가운데 + F 아래 → A 길게).

### 5. PC 무선 설정

PC를 로봇과 같은 와이파이에 연결합니다. 첫 줄의 IP만 로봇 IP로 바꿔서 붙여넣습니다. 기존 파일은 덮어씁니다.

```bash
# PC
ROBOT_IP=192.168.0.16
cat > ~/wifi_dds.xml << EOF
<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>udp_robot</transport_id>
      <type>UDPv4</type>
      <maxInitialPeersRange>100</maxInitialPeersRange>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="robot_peer" is_default_profile="true">
    <rtps>
      <useBuiltinTransports>false</useBuiltinTransports>
      <userTransports>
        <transport_id>udp_robot</transport_id>
      </userTransports>
      <builtin>
        <initialPeersList>
          <locator><udpv4><address>$ROBOT_IP</address></udpv4></locator>
          <locator><udpv4><address>192.168.41.1</address></udpv4></locator>
          <locator><udpv4><address>127.0.0.1</address></udpv4></locator>
        </initialPeersList>
      </builtin>
    </rtps>
  </participant>
</profiles>
EOF
grep address ~/wifi_dds.xml
```

`~/wifi_dds.xml`이 있으면 `pose_gui.sh`가 `FASTRTPS_DEFAULT_PROFILES_FILE`로 자동 지정합니다. 터미널에서 직접 실행할 때는 `~/.bashrc`에 아래 내용을 추가해 두세요.

```bash
[ -f ~/wifi_dds.xml ] && export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/wifi_dds.xml
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

### 6. 무선 연결 확인

PC 터미널을 **새로** 열고 실행합니다.

```bash
# PC (새 창)
conda deactivate
source /opt/ros/humble/setup.bash
echo $FASTRTPS_DEFAULT_PROFILES_FILE
ros2 daemon stop
ros2 topic echo /arm/status --once
ros2 topic list | grep inspire
```

첫 출력이 `/home/.../wifi_dds.xml`이고 팔 값과 손 토픽이 나오면 랜선을 뽑습니다.

### 7. 현장 배치

- 버튼이 로봇의 **오른쪽 어깨 정면**에 오도록 놓습니다. 펌프 중심은 로봇 중심선에서 오른쪽으로 15~20 cm 떨어뜨립니다.
- 펌프 앞면은 책상 앞선에서 20~25 cm 안쪽에 둡니다.
- 로봇 발끝은 책상 앞선에서 3~5 cm 띄웁니다.
- 펌프는 미끄럼방지 패드로 고정하고, 바닥과 책상에 테이프로 위치를 표시해 둡니다.

### 8. 티칭 (자세 5개 다시 저장)

배치가 바뀌면 자세 5개를 **모두 다시 저장**해야 합니다. 같은 이름으로 저장하면 덮어씁니다.

**터미널 1 — RViz 인터랙티브 제어**

```bash
conda deactivate
cd ~/tiangong2pro_tf
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch tiangong2pro_urdf interactive_control.launch.py
```

버튼 누르기 GUI(`bash pose_gui.sh`)를 열고, 설정에서 움직일 팔을 **양팔**로 바꿉니다.
자세마다 RViz에서 **Sync to Real → 슬라이더 조정 → Execute**로 실물을 움직인 다음 저장합니다.

**터미널 2 — 자세 저장**

```bash
cd ~/tiangong2pro_tf
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 pose.py save home         # 1) 원래 자세
python3 pose.py save point        # 2) 검지만 펴기
python3 pose.py save press_on     # 3) 검지가 버튼에 닿는 자세
python3 pose.py save press_ready  # 4) 버튼 앞 2~3 cm
python3 pose.py save retreat      # 5) 버튼 앞 10 cm (펌프 헤드를 피함)
python3 pose.py list              # 확인
```

GUI의 저장 칸에 이름을 넣어 저장해도 됩니다. "덮어쓸까요?"가 뜨면 **Yes**를 누릅니다.

> `press_ready`와 `retreat`은 `press_on`에서 손을 곧게 뒤로 뺀 자세입니다. 팔꿈치만 움직이면 손 높이가 바뀌므로 어깨 pitch와 함께 조정합니다.
> 손 위치를 mm 단위로 맞추고 싶다면 아래 [IK 손끝 제어](#ik-손끝-제어-ik_gopy)를 쓰면 됩니다.

### 9. 실행

**GUI:** `bash pose_gui.sh` → **▶ 버튼 누르기 실행**

동작 순서는 다음과 같습니다.
`point → press_ready → press_on(천천히) → 유지 → press_ready(천천히) → retreat → 손가락 펴기 → home`

- **호이스트에 매단 상태에서 5회 연속 성공**하는지 먼저 확인합니다.
- 이상하면 GUI의 **■ 정지** 또는 리모컨 **C**를 누릅니다.
- 무선 연결에서는 카메라 토픽이 오지 않습니다. 이 시연에는 카메라가 필요 없습니다.

---

## 도구별 사용법

### 자세 저장·재생 (`pose.py`)

```bash
python3 pose.py save 이름        # 지금 실물 자세(팔 14축 + 양손)를 poses.json에 저장
python3 pose.py go 이름          # 저장한 자세로 서서히 이동
python3 pose.py list             # 저장된 자세 목록
python3 pose.py show 이름        # 저장된 값 보기
python3 pose.py delete 이름      # 삭제
python3 pose.py hand open        # 손가락만 모두 펴기 (close = 모두 접기)
python3 pose.py go home --sim    # 실물 대신 시뮬레이션(sim_view.py)에서 이동
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--speed` | `0.15` | 가장 많이 움직이는 관절의 속도 [rad/s] |
| `--min-time` | `2.0` | 최소 이동 시간 [s] |
| `--arm` | `both` | `left`(모터 11~17 + 왼손) / `right`(모터 21~27 + 오른손) / `both` |
| `--skip` | — | 명령에서 제외할 모터 번호 (쉼표로 구분, 예: `26`) |
| `--no-hand` | — | 손은 저장·이동하지 않음 |
| `--dry` | — | 명령은 보내지 않고 이동 계획만 출력 |
| `--file` | `poses.json` | 자세 저장 파일 |

### IK 손끝 제어 (`ik_go.py`)

검지 끝의 위치와 방향을 목표로 저장한 뒤, 그 목표를 기준으로 mm 단위로 이동합니다.
이동할 때는 손끝이 직선으로 움직이도록 5 mm 간격 경유점마다 IK를 풀고, 관절 경로를 부드럽게 재생합니다.

```bash
python3 ik_go.py where                          # 지금 검지 끝 위치 (mm, 골반 기준)
python3 ik_go.py teach button --hand right      # 지금 검지 끝 위치·방향을 'button'으로 저장
python3 ik_go.py go button --off -30            # 검지 방향으로 30 mm 뒤 (press_ready)
python3 ik_go.py go button --off 2 --speed 0.05 # 2 mm 안쪽으로 천천히 (누르기)
python3 ik_go.py go button --dy 10              # 왼쪽(+y)으로 10 mm
python3 ik_go.py list
```

- 좌표는 골반(pelvis) 기준이며 URDF와 같습니다: **x 앞(+), y 왼쪽(+), z 위(+)**
- `--off`: 저장할 때의 검지 방향으로 이동 [mm] (+ 밀기 / − 빼기)
- `--dx` `--dy` `--dz`: 골반 기준 평행이동 [mm]
- `--max-deg 60`: 이보다 크게 도는 관절이 있으면 이동을 중지합니다 (`--force`로 무시)
- URDF는 이 저장소의 `tiangong2.0_pro_with_hands.urdf`를 기본으로 쓰고, 없으면 `~/TK-IK/...` 모델을 씁니다. `--urdf`로 직접 지정할 수 있습니다.

### 시뮬레이션 (`sim_view.py`)

실물 로봇에 명령을 보내지 않고 RViz에서만 동작을 확인합니다.

```bash
python3 sim_view.py                              # 터미널 1: 시뮬레이션 RViz
python3 ik_go.py simset press_on                 # 터미널 2: 시뮬 자세를 저장된 자세로 맞춤
python3 ik_go.py teach button --hand right --sim
python3 ik_go.py go button --off -30 --sim
python3 pose.py go home --sim
```

- 빨간 공은 마지막 IK 목표 위치(검지 끝)입니다.
- 시뮬레이션 TF에는 `sim/` 접두어가 붙어 있어서 실물 RViz와 같이 띄워도 섞이지 않습니다.
- 시뮬레이션 상태는 `ik_sim_state.json`에 저장되며, git에는 올리지 않습니다.

---

## 원작자 기능

로봇 모델 표시(`display.launch.py`, `display_with_hands.launch.py`), 잡기 포인트 표시(`grasp_pose.launch.py`), 인터랙티브 관절 제어(`interactive_control.launch.py`)는 원작자 README([`readme_zh.md`](readme_zh.md))를 참고하세요.

---

## 참고: 로봇 무선 설정 되돌리기

```bash
# 로봇
sudo rm -f /etc/systemd/system/proc_manager.service.d/dds-wifi.conf
sudo rm -f /usr/local/bin/dds_wifi_ip.sh
sudo systemctl daemon-reload
sudo cp /opt/dds_profile.xml.orig /opt/dds_profile.xml
sudo reboot
```

---

## 라이선스

[Apache License 2.0](LICENSE) — 원작자 저장소의 라이선스를 그대로 따릅니다.
