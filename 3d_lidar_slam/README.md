# 3D LiDAR Mapping · A-LOAM

모든 명령은 workspace 루트에서 실행한다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch 3d_lidar_slam mapping.launch.py robot:=husky
ros2 launch 3d_lidar_slam mapping.launch.py robot:=g1
```

한 번에 하나씩 실행하고 별도 터미널의 teleop Python 파일로 조종한다.
launch 하나가 환경·로봇·센서·TF·A-LOAM 3단계·지도 저장·RViz를 모두 기동한다.
MuJoCo 창·RViz가 기본으로 열린다. 별도 터미널에서 `python3 src/mapping_lab/scripts/teleop.py --robot g1`을 실행하고 WASD/IJKL/방향키로 조종한다. Space/X/K로 정지한다. `rviz:=false`, `view:=false`, `simulation:=false`, `output_dir:=...`는 2D 실습과 같다.

| 단계 | 학습 내용 | 출력 |
|---|---|---|
| `scanRegistration` | ring별 곡률, sharp edge / flat plane 특징점 | `/laser_cloud_sharp`, `/laser_cloud_flat` |
| `laserOdometry` | 이전 스캔의 선·평면과 Ceres residual matching | `/laser_odom_to_init`, `/laser_odom_path` |
| `laserMapping` | 누적 지도와 edge/plane matching | `/laser_cloud_map`, `/aft_mapped_to_init`, `/aft_mapped_path` |

RViz는 추정 지도와 경로, 현재 edge/plane 특징점을 표시한다. 지도 좌표계는 첫 LiDAR 기준의
`camera_init`이고 추정 센서 TF는 `aft_mapped`다. 원본 A-LOAM 명칭을 유지한 것이며 RGB camera 좌표계가 아니다.
센서의 실제 `/odom`과 TF는 알고리즘 입력으로 사용하지 않는다. 이 구현은 A-LOAM의
odometry+mapping이며 별도의 pose-graph loop closure는 없다.

실습 센서는 OS1-32, 32 rings × 1024 columns, 10Hz다. 원본 Velodyne 각도 공식으로 Ouster ring을
추정하면 틀리므로 native `ring` 필드를 사용한다. 시뮬레이터의 모든 ray는 같은 시각의 즉시 스캔이므로
가짜 point time을 추가하지 않고 원본의 motion distortion 보정도 끈 상태를 유지한다.

`scripts/port_aloam.py`가 고정한 원본에서 `build/3d_lidar_slam/ported/*.cpp`를 생성한다. 원본 체크아웃은 그대로 둔다.
ROS 2 transport/QoS/time, timestamp별 그룹 정렬, thread 종료·동기화, Ouster ring 입력만 적응한다.
곡률 계산, 특징점 선별, scan/map correspondence와 `lidarFactor.hpp`의 Ceres 최적화는 원본을 사용한다.
생성 파일을 직접 고치지 말고 `scripts/port_aloam.py`를 수정한 뒤 `colcon build --symlink-install --packages-up-to 3d_lidar_slam`로 빌드한다.

지도는 `results/3d_lidar_slam/<robot>/map.pcd`에 주기적으로 저장된다. 자동 검증은 `trajectory.json`,
`map_topdown.png`, `verification.json`도 남긴다.

```bash
python3 src/mapping_lab/scripts/verify_mapping.py --kind 3d_lidar_slam --robot both
```

평가기는 실제 `/cmd_vel` 주행 후 비어 있지 않은 누적 지도, edge/plane 특징점, 추정 센서 이동,
TF로 구한 ground-truth sensor trajectory와의 일치를 확인한다. 첫 sensor pose로 한 번만 강체 정렬하며
scale fitting은 하지 않는다. 짧은 시뮬레이션 경로의 기능 검증이며 장거리 drift/loop closure 성능 검증은 아니다.

출처: [HKUST A-LOAM](https://github.com/HKUST-Aerial-Robotics/A-LOAM),
`e51f88c12b483ce42dfa219783712c7234dc8c08`. 원본 BSD 저작권·라이선스는 `../A-LOAM`에 보존한다.
