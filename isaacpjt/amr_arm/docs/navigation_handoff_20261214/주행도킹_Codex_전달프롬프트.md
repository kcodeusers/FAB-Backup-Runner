# 주행·도킹 Codex 전달 프롬프트 v5 — 전 단계 작업 고정 / 통합 PR 하나

**v1~v4.1을 이 버전으로 대체한다.** 최신 main과 적용 지침/현재 Git 변경을 먼저 확인하고 타인의 작업을 보존한다. 패치기준main은manifest.json을따른다(현재8a80a1c,PR34포함). 닫힌PR33의7016885에는최신수정이없다. 에셋담당자는이번에도commit/push/PR을하지않았다. 기존CAD/메시/USD/라이선스/장비배치/팔계획을재사용한다.

## 사용자 요구

주행 중에는 현가 허용. 모든 파지·인출·이송·적재·해제와 작업 중 대기/수납에서는 팀이 정한 station별 AMR root X/Y/Z·방향·기울기를 같은 기준으로 유지한다. FOUP1개/4개·하중 변화에 따라 목표 높이를 바꾸지 않는다. 장비나 팔 계획 좌표를 이동해 보상하지 않는다.

## LOCKING 원인과 선택한 작업 모드

실제진단에서차체만이상적으로고정된동안현가속도가5mm/s를넘어물리클램프닫힘이차단됐다. 좌표전용fixture와물리클램프허가를동시에요구한혼합모드문제다.

v5의 `work_pose_hold.work_support_model=ideal_station_fixture`는 **명시적인 이상적 시뮬레이션 좌표 모드**다. 기준pose/readback/정착확인이허가근거이며물리클램프닫힘을주장하지않는다. 클램프는open그대로표시하고물리접촉/현가관측은진단으로유지한다. 닫힘피드백/타이머/기준을가짜로통과시키지않았다.

`physical_clamps`모드는기존닫힘/접지/유지력/timeout게이트를유지한다. 이모드의실물안정성은해결/승인된것이아니다. 좌표fixture결과를하중·진동·웨이퍼보호성능증거로쓰지않는다. 주행중에는fixture가pose/현가를강제로고정하지않는다.

## 패치와 PR 범위

- asset_combined.patch는manifest.json의main기준(현재8a80a1c)부터v5에셋변경전체다.
- asset_incremental_from_7016885.patch는7016885가이미있는경우추가분이다. 두개를연달아적용하지않는다.
- check_asset_patch.py로해시와git apply --check를먼저확인한다. 다른v3/v4나로컬변경이섞였으면수동통합하고전체사본덮어쓰기를하지않는다.
- v5snapshot/manifest의최종SHA가기준이다. 기존원격7016885만가져오면부족하다.
- 에셋+자신의주행/도킹변경을한브랜치에합치고README와실제검사결과를작성한다. 전체내용을사용자에게먼저보여준뒤확인받아PR하나로제출한다. 닫힌PR33재개/에셋별도PR/승인전push·브랜치삭제금지. 병합은리뷰어가진행한다.

## 팀 기준 pose와 작업 주기 연결

1. 기존팀station정의의AMRroot body world xyz/wxyz와출처를확인한다. `SingleArticulation.get_world_pose()`기준이며arm_base나USDwrapper좌표를그대로넣지않는다. 필요한장착변환은기존자료로계산하고기록한다. Z가미확정이면임의추정하지않는다.
2. `unit.set_work_reference(station_id,position_m,orientation_wxyz,source)`와`request_mode('work')`를사용한다. 현재pose를캡처하거나적재량별Z보정을하지않는다. 기준없음은대기한다.
3. 정지/팔수납/진입범위확인뒤기준으로시뮬레이션정렬하고0.5초정착/readback확인후 `READY_WORK_FIXTURE`허가를받는다. xy25mm/z5mm/tilt atan2(10mm,740mm)≈.774deg/yaw.04rad는초기정렬진입범위이고,최종readback1e-6m/rad와구분한다. 진입범위밖은재도킹대기다.
4. 작업job을시작할때허가후 `begin_work_cycle(now)`를호출한다. 계획/비전대기·중간idle도주기안에포함한다.
5. 모든팔갱신을 `execute_arm_step(phase,callback,now)`로감싼다. 관찰/다가가기/넣기/잡기/들기/빼기/옮기기/선반넣기/내리기/놓기/손빼기/수납/기타새단계도같다. 일부상태에서만고정하거나별도root쓰기경로를남기지않는다.
6. 모든동작후수납·팔정지·공구/FOUP지지피드백이확인됐을때 `payload_supported=True`, `complete_work_cycle(now)`로명시완료한다. 그전travel요청은False로거부되며fixture를유지한다. 30초idle/timeout으로풀지않는다.
7. 완료뒤travel요청→기존안전출발조건/클램프열림확인→fixture/reference/휠제동해제→주행현가허용순서다. 모드변경후fresh command를보낸다.

## 기존 루프에 들어갈 순서

한articulation에runtime하나만사용하고World.reset후유효한physics handles에서만생성한다. reset뒤재생성한다. ROS I/O/heartbeat는허가대기중에도항상처리한다. 팔계획전체를사용자담당으로확장하지않는다.

```python
# 현재 프레임에서 I/O 처리: mode 변경 먼저, fresh cmd_vel 나중
now = float(world.current_time)
unit.enforce_work_pose()
state = unit.step(now, apply_action=False)
robot.apply_action(unit.last_action)  # exactly once
if job_ready and unit.io.arm:
    if not unit.work_cycle_active:
        unit.begin_work_cycle(now)
    unit.execute_arm_step(job_phase, existing_arm_step, now)
    # 기존 팔 담당자의 완료/수납/지지 상태가 모두 확인될 때만:
    if all_work_finished_and_stowed_and_supported:
        unit.payload_supported = True
        unit.complete_work_cycle(now)
# 팔 갱신·physics 뒤에, 센서/TF/render 전 적용
unit.enforce_work_pose()
world.step(render=False)
unit.enforce_work_pose()
# 이제 관측/TF/odom/센서 처리/world.render()
```

execute_arm_step의now는현재step프레임과같아야한다. callback오류/기준유실은허가차단·FAULT와고정유지다. 이전nonzero action을재사용하거나오류를무시해팔을계속움직이지않는다. 모드변경거부False를실제출발허가로쓰지않는다.

기존 `integrated_main.py`의 `ArmHook.__call__`에서 I/O/heartbeat와 실제팔 `step()`을분리하고,후자만공통guard로실행한다. apply()/plan_move/play/attach·detach관련팔이동이별도루프로빠지지않게대조한다. 초기수납도팀이합의한travel pose를사용해정지상태에서처리하고,작업시수납은guard안에서한다. carry_rack/FOUP갱신도최종차체기준으로같은프레임에맞춘다.

기존hold_base()와brake_pose의현재pose캡처는새경로에서끄고root pose소유자를work_pose.py하나로통일한다. 기존idle30초brake해제를새경로에서사용하지않는다. 장비/팔계획을바꾸지않고,주행팔자세가다르면사전에팔담당자와합의해set_travel_posture로허가기준을정한다. 작업중이기준을변경할수없다.

## 주행 코드의 기존 불일치 수정


- navigation_base.py의 import KeyError: 현재 base에 없는 command_smoothing/cmd_vel_limits_proposal을 구형치수와함께복원하지않는다. config adapter를 만들거나runtime.limits를읽는다.
- 실제 휠 순서FL/FR/RL/RR, r=.1016m, wheelbase=.740m, track=.490m,k=.615m. `DriveModel(cfg['base']).wheel_rates((vx,vy,wz))`/body_twist를재사용한다. ArticulationAction은rad/s,USD angular target은deg/s.
- bridge→Executor→Isaac까지Twist.linear.y를보존한다. 최종 cmd_vel 발행자는기존1개를유지한다.
- 실제 Nav2는 DWB다. max_vel_y/acc_lim_y/decel_lim_y/vy_samples와입력threshold를수정하고,yaw와vy를혼동하지않는다.
- 런타임 병진합성.5m/s,.3m/s²,.3m/s³,yaw.35rad/s,.2rad/s²,.4rad/s³,휠20rad/s·22.9Nm,physics1/240s. 현재x/y별1/√2보수예산으로단독축속도도약.3536m/s이다. 프로파일은한계를낮출수있으나옛1.5m/s/40deg/s로올리지않는다. 이중 shaping을하지않는다.
- mode가바뀌면이전command를폐기한다. 정상정지는신선한0명령으로jerk shaping,통신/입력오류정지는필터를우회할수있다. step예외는FAULT로유지되므로이전action재사용/루프계속을금지한다. apply_action=False이면외부루프도유효한handle에서안전last_action처리후중단한다.
- 접지 view는reset전에단일regex `robot_path+'/links/.*_roller_.*'`를등록한다. 실제팹로봇은/World/FABMOVER_01,바닥collider는/World/Floor/Slab이다. 단독장면경로와구분한다.
- 기존cylinder_mesh_d500은차동용이므로메카넘에적용하지않는다. peer별runtime/접지/fixture/reference를분리하고clock은1개만발행한다.
- dock_obstacle_guard는요청/실측vy와측면·대각선제동swept footprint를포함한다. speed_guard는이동방향회랑과병진norm을사용한다. 기존예약·취소·정지·재계획대기를보존한다.
- src/dispatch/fbr_nav/robot_model.py의구형config접근과임의2.5배각가속도검토·수정한다. 배차정책자체는유지한다.
- 센서RGB/깊이/LiDAR,TF,clock,odom은기존발행주체를유지한다. unit의wheel estimate와기존GT개발용pose를구분한다. fixture정렬량을숨기거나이를실제위치추정/도킹정밀도검증으로보고하지않는다.


## 최소 확인 결과와 남는 범위

실제Isaac에서초기FOUP1개5kg/4개20kg가정으로각11단계33개대표자세를실행했다. 모두허가/readback정상,고정후최대XYZ오차약0.000060mm,회전0deg,중간출발차단·완료뒤해제를확인했다. 물리클램프를닫혔다고표시하지않았다.43개소프트웨어검사도통과했다.

대표자세실행은기존경로의전체시간재생·실제FOUP파지/attach/detach·운반성공시험이아니다. solver직후보정전순간Z변위는4개조건최대약0.0147mm였으며,고정후센서/TF/render기준으로복원됐다. solver내부까지변위0이라고주장하지않는다. 팀실제stationZ/모든장비·slot·전체운영경로는추가연결/확인이필요하다.

담당자는모든팔갱신경로가guard를통과하고모든sensor/render가post hold뒤에오는지정적/짧은실행으로확인한다. 긴주행/파지동역학/급정지/진동/4대성능시험은임의로시작하지않는다. 공통ROS메시지는기존것을유지하고변경이꼭필요하면저장소협업규칙을따른다.

최종보고에는실제변경파일,station별기준pose출처와프레임변환,모든phase guard매핑,job완료/수납/지지확인,출발거부처리,단일cmd/TF/clock/odom소유자,실제확인/미검증범위를포함한다. 사용자확인후에셋+주행을PR하나로제출한다.

## 최신 main 보존

PR34의dual-map장면/지도/이름좌표를보존한다. 실제사용하는지도·장비·station정의와root/floor prim을확인한다. 이전단일장면시험경로를다른맵에무조건하드코딩하지않는다. 에셋19파일패치는자신의주행/도킹브랜치에합쳐하나의PR로제출한다.
