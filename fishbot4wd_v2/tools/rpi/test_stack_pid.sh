#!/usr/bin/env bash
# fishbot_stack.sh 的 pid 记录单测（不需要 ROS，不启动任何节点）：bash test_stack_pid.sh
set -u
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export XDG_RUNTIME_DIR; XDG_RUNTIME_DIR=$(mktemp -d)
source "$HERE/fishbot_stack.sh"
fail=0; ok() { echo "  [OK]   $1"; }; bad() { echo "  [FAIL] $1"; fail=1; }

[[ $RUN == "$XDG_RUNTIME_DIR/fishbot" ]] && ok "pid 目录在运行时目录" || bad "pid 目录 $RUN"
mkdir -p "$RUN"
start dummy sleep 30 >/dev/null
alive dummy && ok "刚启动的进程判为存活" || bad "刚启动的进程未判为存活"
p=$(pid_of dummy)
# 模拟“重启后 pid 被无关进程复用”：记录的启动时刻对不上
echo "$p 1" >"$RUN/dummy.pid"
alive dummy && bad "启动时刻不符仍判为存活（会误杀）" || ok "启动时刻不符判为不存活"
# 旧格式（只有 pid）也不能判为存活
echo "$p" >"$RUN/dummy.pid"
alive dummy && bad "旧格式 pid 文件被当成存活" || ok "旧格式 pid 文件不当成存活"
echo "$p $(proc_start "$p")" >"$RUN/dummy.pid"
stop_one dummy >/dev/null
sleep 0.5; kill -0 "$p" 2>/dev/null && bad "stop_one 未结束进程" || ok "stop_one 按进程组结束进程"
[[ -f $RUN/dummy.pid ]] && bad "pid 文件未删除" || ok "pid 文件已删除"
start mapping sleep 5 >/dev/null
[[ -s $RUN/mapping.started ]] && ok "记录了 SLAM 会话开始时刻" || bad "未记录 mapping.started"
stop_one mapping >/dev/null
# 禁行带激活失败 → 必须停掉导航栈并以非零退出（不能带病放行）
start nav sleep 30 >/dev/null; np=$(pid_of nav)
( ensure_active() { return 1; }; keepout_or_abort >/dev/null ); rc=$?
(( rc != 0 )) && ok "禁行带失败时中止（退出码 $rc）" || bad "禁行带失败未中止"
sleep 0.5; kill -0 "$np" 2>/dev/null && { bad "禁行带失败后导航栈仍在运行"; kill "$np"; } || ok "禁行带失败后导航栈已停"
( ensure_active() { return 0; }; keepout_or_abort >/dev/null ) && ok "禁行带正常时放行" || bad "禁行带正常却被中止"
rm -rf "$XDG_RUNTIME_DIR"
echo "== 结果：$([[ $fail == 0 ]] && echo 全部通过 || echo 有失败)"; exit $fail
