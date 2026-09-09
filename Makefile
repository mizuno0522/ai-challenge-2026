# make file inspired by https://roborovsky-racers.github.io/RoborovskyNote/
SHELL := /bin/bash

.PHONY: autoware-build autoware-vehicle autoware-simulator autoware-request-initialpose autoware-request-control  awsim-request-start awsim-request-reset autoware-driver-zenoh autoware-driver-zenoh-rosbag \
	simulator dev dev2 dev3 dev4 qualify overtake overtake-qualify overtake-ab driver zenoh download rviz2 down down_all ps autoware-attach autoware-bash eval

# Used by docker-compose.yml for build/eval artifact ownership.
HOST_UID ?= $(shell id -u)
HOST_GID ?= $(shell id -g)
export HOST_UID HOST_GID
# Stop host shell's ROS_DOMAIN_ID from overriding .env via compose interpolation,
# but still honor an explicit `make foo ROS_DOMAIN_ID=N` command-line override.
unexport ROS_DOMAIN_ID
ifeq ($(origin ROS_DOMAIN_ID),command line)
export ROS_DOMAIN_ID
endif

TIMESTAMP := $(shell date +%Y%m%d-%H%M%S)
LOG_DIR := /output/$(TIMESTAMP)

# make simulator-<mode>: <mode> は simulator_scripts/*.sh のファイル名
SIM_MODES := $(notdir $(basename $(wildcard aichallenge/simulator_scripts/*.sh)))
# dev<N>（車両数）/ gate<N>（テスト番号）は run_simulator.bash が展開するエイリアス
SIM_MODES += dev2 dev3 dev4 gate1 gate2 gate3
.PHONY: $(addprefix simulator-,$(SIM_MODES))
$(addprefix simulator-,$(SIM_MODES)): simulator-%:
	@$(MAKE) simulator SIM_MODE=$*

# autowareのbuildのみ
autoware-build:
	docker compose run -T --rm --no-deps autoware-build

# run autoware for vehicle
autoware-vehicle:
	@echo "Start Autoware for Vehicle"
	@echo "Log dir: .$(LOG_DIR)"
	LOG_DIR=$(LOG_DIR) RUN_MODE=vehicle docker compose up -d autoware

# run autoware for simulator
autoware-simulator:
	@echo "Start Autoware for AWSIM"
	@echo "Log dir: .$(LOG_DIR)"
	LOG_DIR=$(LOG_DIR) RUN_MODE=awsim docker compose up -d autoware

# autoware command service use ROS_DOMAIN_ID from .env
autoware-request-initialpose:
	CMD="ros2 service call /set_initial_pose std_srvs/srv/Trigger '{}'" docker compose run --rm --no-deps autoware-command

autoware-request-control:
	CMD="ros2 topic pub -1 /awsim/control_mode_request_topic std_msgs/msg/Bool '{data: true}'" docker compose run --rm --no-deps autoware-command

# awsim admin service use ROS_DOMAIN_ID 0
awsim-request-start:
	CMD="env ROS_DOMAIN_ID=0 ros2 topic pub -1 /admin/awsim/start std_msgs/msg/Bool '{data: true}'" docker compose run --rm --no-deps autoware-command

awsim-request-reset:
	CMD="env ROS_DOMAIN_ID=0 ros2 topic pub -1 /admin/awsim/reset std_msgs/msg/Empty '{}'" docker compose run --rm --no-deps autoware-command

# run simulator (docker compose up -d simulator)
simulator:
	@echo "Start AWSIM (SIM_MODE=$(SIM_MODE))"
	@echo "Log dir: .$(LOG_DIR)"
	LOG_DIR=$(LOG_DIR) SIM_MODE="$(SIM_MODE)" ROS_DOMAIN_ID=0 docker compose up -d simulator

# racing kart (docker compose up -d driver)
driver:
	docker compose up -d driver

# zenoh (docker compose up -d zenoh)
zenoh:
	docker compose up -d zenoh

dev: SIM_MODE := dev
dev: simulator autoware-simulator
	@echo "Start dev simulation (AWSIM + Autoware)"
	@echo "To stop: make down  (docker compose down --remove-orphans)"

dev2: SIM_MODE := dev2
dev3: SIM_MODE := dev3
dev4: SIM_MODE := dev4
dev2 dev3 dev4: simulator
	@N=$(@:dev%=%); \
	echo "Start $$N-vehicle dev (autoware on ROS_DOMAIN_ID 1..$$N via docker compose -p)"; \
	for p in $$(seq 1 $$N); do LOG_DIR=$(LOG_DIR) ROS_DOMAIN_ID=$$p docker compose -p $$p up -d autoware; done; \
	echo "To Stop: make down"

# 追い越し検証: 自車1台(ROS_DOMAIN_ID=1) + AWSIM内蔵のNPCゴーカート3台。
# dev2..dev4 は同じMPCのクローンを並べるだけで全車が等速になり、前を塞がれる状況が
# 発生しない（実測でFollowVehicleActionの作動0回）。NPCは自車より遅いので毎周確実に
# 追いつき、追従→機会を待つ→抜く の経路を実際に踏ませられる。
overtake: SIM_MODE := overtake
overtake: simulator
	@echo "Start overtake test (AWSIM + NPC karts, our vehicle on ROS_DOMAIN_ID 1)"
	LOG_DIR=$(LOG_DIR) ROS_DOMAIN_ID=1 docker compose -p 1 up -d autoware
	@echo "To Stop: make down"

# クラウド予選の再現: 3台 + collisions/handicap/wall-recovery すべて on。
# 順位・追い越し・接触を見るときは make eval ではなくこちらを使う（eval は1台走行なので
# 接触も追い越しも構造的に起こらない）。差分の根拠は simulator_scripts/qualify.sh 冒頭。
CARS ?= 3
NPCS ?= 3
qualify: SIM_MODE := qualify $(CARS)
qualify: simulator
	@echo "Start qualifying-parity race ($(CARS) vehicles, collisions/handicap/wall-recovery ON)"
	@# 【rviz を切る・2026-07-31】3台ぶんの Autoware + AWSIM を1台のPCで回すと CPU が飽和し、
	@# mpc_controller の制御周期が 40Hz -> 13.6Hz に落ちる（実測 run 20260731-003129）。
	@# クラウドは1台1マシンなので 39.7Hz 出ており、この状態で取ったペナルティ数は
	@# クラウドの予測にならない。rviz2 が最も重いので no-viz で回す。
	@# 走行後は必ず `python3 aichallenge/utils/race_report.py <log_dir>` で
	@# 制御周期が 30Hz 以上あったことを確認してから結果を比較すること。
	@for p in $$(seq 1 $(CARS)); do LOG_DIR=$(LOG_DIR) ROS_DOMAIN_ID=$$p RECORD_ROSBAG=true RUN_MODE=awsim-no-viz docker compose -p $$p up -d autoware; done
	$(MAKE) awsim-request-start
	@echo "To stop: make down"

# 追い越しの A/B（自車 d1 + わざと遅くした d2、ペナルティ条件はクラウドと同じ）。
#
# 【なぜ NPC ではだめか・2026-07-31】AWSIM の --npcs で出る NPC カートは
# /v2x/vehicle_positions に一切載らない（実測: overtake-qualify 実行時の rosbag で
# v2x メッセージ 0件）。bt_navigator は V2X しか見ないので NPC は完全に不可視で、
# 追い越しロジックが1度も起動しないまま詰まるだけだった（ラップ 121s/293s/463s、
# 追い越し tick 0回）。
# 【なぜ qualify CARS=2 単体でもだめか】両車が同じ MPC のクローンなので等速になり、
# 追いつく状況が生まれない（実測 run 20260731-010711 の d1 は追い越し tick 0回）。
# そこで d2 の v_max を実行時に下げて「V2X に載っている遅い前走車」を作る。
# v_max は mpc_controller の動的 ROS パラメータで、実効上限は min(ref_vel, v_max)。
RIVAL_VMAX ?= 22.0
overtake-ab: CARS := 2
overtake-ab: SIM_MODE := qualify 2
overtake-ab: simulator
	@echo "Start overtake A/B (d1 = code under test, d2 = rolling roadblock at v_max=$(RIVAL_VMAX) km/h)"
	@# 【相手を決定論的にする・2026-08-02】d2 は従来こちらと同じフルスタックを
	@# v_max だけ絞って走らせていた。つまり相手も追い越しを試み、スタック復帰し、
	@# 封鎖判定をしており、**ばらつきの源が相手側にも同じだけあった**。実測では
	@# 同じ設定・同じ腕でペナルティが 3/3/9 と 7/10/10 の間で動き（1時間半の差）、
	@# 追いかけている効果量より測定ノイズのほうが大きい状態だった。
	@# ⚠️HYBRID_PP / USE_STUCK_RECOVERY / USE_MPPI も明示的に false にすること。
	@# これらは両コンテナに渡る環境変数で、reference.launch.xml の条件が
	@#   pure_pursuit群: control_method==pure_pursuit **または** hybrid_pp==true
	@# となっているため、HYBRID_PP=true のままだと CONTROL_METHOD に関わらず
	@# d2 でも MPC と PP の両方が起動し、**相手も同じハイブリッドで走る**。
	@# 実測（run 20260802-155402）では d2 が平均2.12m/s・1.54周しか走れておらず、
	@# こちらが105秒つっかえていたのはその相手を追っていたため。
	@# 【相手役は判断層を積まない・2026-08-06 実測で修正】
	@# USE_BT_NAVIGATOR=false で bt_navigator を積まない純粋な追従車にする。積んでいると
	@# ゴースト経路を与えても相手が自分でスタック判定して後退を始め、経路をなぞらなくなる
	@# （実測: 経路は全点走路内・最小1.02mと健全なのに、スタック検知15回・脱出1339tickで0周）。
	@# ⚠️ このとき PP_TRAJECTORY は planned にすること。bt_navigator が居ないと
	@# raw_trajectory を出す者が居なくなり、Pure Pursuit が "trajectory is not available"
	@# のまま一歩も動かない（実測）。軌道生成は bt_navigator の有無で publish 先を
	@# 変える作りになっている（reference.launch.xml の if/unless）。
	@# 【USE_STUCK_RECOVERY は true でなければならない・2026-08-04 実測で修正】
	@# ここは長らく false だった。相手役は Pure Pursuit のみで MPC を積まないので、
	@# bt_navigator が後退を要求しても **実行する者が居ない**（後退は mpc_controller が
	@# 担う。docker-compose.yml の「PP 構成では必須」コメント参照）。
	@# 実測: 相手が s=116m(T3) で自力スタックし、スタック検知23回・脱出1461tick を
	@# 費やしても永久に抜けられず、そのまま障害物として居座った。こちらの周回だけが
	@# 進み、ブロック検証の試行が3本とも成立しなかった。
	@# RIVAL_SIMPLE=true で d2 を「一定速度でラインをなぞるだけの Pure Pursuit」に
	@# する（bt_navigator も MPC も積まない）。再現性が上がるぶん、相手の追い越しは
	@# 起きなくなるので、レース性を見たいときは false に戻すこと。
	@for p in 1 2; do 	  if [ "$$p" = "2" ] && [ "$(RIVAL_SIMPLE)" = "true" ]; then 	    LOG_DIR=$(LOG_DIR) ROS_DOMAIN_ID=$$p RECORD_ROSBAG=true RUN_MODE=awsim-no-viz 	      CONTROL_METHOD=pure_pursuit PP_TRAJECTORY=planned HYBRID_PP=false USE_STUCK_RECOVERY=true USE_BT_NAVIGATOR=false USE_MPPI=false GHOST_RACELINE=$(RIVAL_GHOST) 	      PP_HARD_SPEED_LIMIT=$$(python3 -c "print($(RIVAL_VMAX)/3.6)") 	      docker compose -p $$p up -d autoware; 	  else 	    LOG_DIR=$(LOG_DIR) ROS_DOMAIN_ID=$$p RECORD_ROSBAG=true RUN_MODE=awsim-no-viz env -u GHOST_RACELINE docker compose -p $$p up -d autoware; 	  fi; 	done
	@echo "waiting for d2's controller to come up..."
	@# 【必ずタイムアウトさせる・2026-08-01】ここは d2 の追従器にライバル速度を設定する
	@# 手順だが、until ループに上限が無かった。CONTROL_METHOD=pure_pursuit にすると
	@# d2 も PP で起動して /mpc_controller が存在せず、ループが永久に回って
	@# awsim-request-start へ到達しない。AWSIM は "Waiting for start flag" のまま
	@# 止まり、車は1mmも動かない（autoware 側のログには何も出ないので原因が見えない）。
	@# 設定に失敗しても走行自体は始められるようにする。
	@CMD="for i in 1 2 3 4 5 6 7 8 9 10; do env ROS_DOMAIN_ID=2 ros2 param set /mpc_controller v_max $(RIVAL_VMAX) && break; sleep 3; done; true" \
	  timeout 120 docker compose run --rm --no-deps autoware-command || true
	$(MAKE) awsim-request-start
	@echo "To stop: make down"

gate1: SIM_MODE := gate1
gate2: SIM_MODE := gate2
gate3: SIM_MODE := gate3
gate1 gate2 gate3: simulator autoware-simulator
	@echo "Start safety gate simulation (AWSIM + Autoware)"
	@echo "To stop: make down  (docker compose down --remove-orphans)"

eval:
	@echo "Start evaluation simulation (AWSIM + Autoware)"
	@echo "Log dir: .$(LOG_DIR)"
	LOG_DIR=$(LOG_DIR) docker compose up -d autoware-simulator-evaluation
	$(MAKE) awsim-request-start
	@echo "To stop: make down  (docker compose down --remove-orphans)"

# remote operation (docker compose up -d rviz2)
rviz2:
	docker compose stop rviz2
	docker compose up -d rviz2

# driver + autoware + zenoh
autoware-driver-zenoh:
	LOG_DIR=$(LOG_DIR) RUN_MODE=vehicle docker compose up -d driver autoware
	sleep 15
	LOG_DIR=$(LOG_DIR) docker compose up -d zenoh

# driver + autoware + all-topic rosbag + zenoh
autoware-driver-zenoh-rosbag:
	LOG_DIR=$(LOG_DIR) RUN_MODE=vehicle docker compose up -d driver autoware rosbag
	sleep 15
	LOG_DIR=$(LOG_DIR) docker compose up -d zenoh

down:
	@for p in 1 2 3 4; do docker compose -p $$p down --remove-orphans; done
	@docker compose down --remove-orphans

down_all:
	sudo docker ps -aq | xargs -r sudo docker rm -f

ps:
	@docker compose ps
	@for p in 1 2 3 4; do \
		out=$$(docker compose -p $$p ps --format '{{.Name}}\t{{.Service}}\t{{.Status}}' 2>/dev/null); \
		if [ -n "$$out" ]; then \
			echo "--- project=$$p ---"; \
			echo "$$out"; \
		fi; \
	done

autoware-attach:
	@./docker_exec.sh

autoware-bash:
	CMD="bash --rcfile /etc/skel/.bashrc -i" docker compose run --rm --no-deps autoware-command

# Download submission data by asking for credentials interactively
# Usage:
#   make download [SUBMISSION_ID=<id>]
# Usage (Only Admins):
#   make download [USER_ID=<id>] [SUBMISSION_ID=<id>]
download:
	@if [ -n "$(USER_ID)" ]; then \
		if [ -n "$(SUBMISSION_ID)" ]; then \
			vehicle/download_submission.sh --output aichallenge/workspace/src/ --user-id $(USER_ID) --submission-id $(SUBMISSION_ID); \
		else \
			vehicle/download_submission.sh --output aichallenge/workspace/src/ --user-id $(USER_ID); \
		fi; \
	else \
		if [ -n "$(SUBMISSION_ID)" ]; then \
			vehicle/download_submission.sh --output aichallenge/workspace/src/ --submission-id $(SUBMISSION_ID); \
		else \
			vehicle/download_submission.sh --output aichallenge/workspace/src/; \
		fi; \
	fi
