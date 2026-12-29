"use strict";

const TelemetryView = (() => {
    const stages = {
        SYNC: "同步", WAIT: "等待启动", NAVIGATE: "导航", DRIBBLE: "双拍", LOAD: "装球",
        AIM: "瞄准", SHOOT: "投篮", DONE: "完成", STOPPED: "已停止", MONITOR: "只读监视",
    };
    const modes = { SAFE: "安全", MANUAL: "手动", AUTO: "自动", FAULT: "故障" };
    const phases = {
        IDLE: "空闲", RETRACT: "收回", EXTEND: "伸出", SETTLE: "等待稳定", PUSH: "推球",
        CATCH: "接球", GAP: "拍球间隔", RELEASE: "松球", CLEAR: "让位", OUTWARD: "发射去程",
        BRAKE: "等候换向", RETURN: "发射回程", STOPPING: "等待停稳", AIR_CHECK: "气路点检",
    };
    const results = {
        NONE: "暂无", RUNNING: "执行中", DONE: "已完成", REJECTED: "已拒绝", ABORTED: "已中止",
    };
    const faults = {
        NONE: "无故障", DISARMED: "未授权", LINK_LOST: "指令中断", RC_LOST: "遥控失联",
        MOTOR_OFFLINE: "电机离线", LIMITS: "限位异常", TIMEOUT: "动作超时", TRAVEL: "行程异常",
        AIR: "气路异常", AIM: "瞄准异常", NOT_READY: "未就绪", DESYNC: "双电机失步",
        CAN_TX: "CAN 发送失败", DISABLED: "未启用", BUSY: "机构忙", DIRECTION: "方向异常",
        CONTROL_LATE: "控制超时",
    };
    const conditions = [
        "双电机停稳", "发射机构归位", "伸缩已让位", "车身静止",
        "瞄准稳定", "有球确认", "投篮参数合格", "本地许可",
    ];
    const $ = id => document.getElementById("tm-" + id);
    const hex = (value, digits = 2) => "0x" + value.toString(16).toUpperCase().padStart(digits, "0");

    function show(id, text, tone = "") {
        const node = $(id);
        if (node.textContent !== String(text)) node.textContent = text;
        node.classList.toggle("ok", tone === "ok");
        node.classList.toggle("warn", tone === "warn");
    }

    function notice(message, hint = null) {
        $("dashboard").hidden = true;
        $("notice").hidden = false;
        $("offline").hidden = hint !== "offline";
        $("empty").hidden = hint !== "empty";
        show("message", message);
    }

    function renderStatus(state, t) {
        show("stage", stages[state.stage] ?? state.stage);
        show("phase", phases[t.phase] ?? t.phase);
        const number = t.action_id ? "#" + t.action_id + " " : "";
        const failed = ["REJECTED", "ABORTED"].includes(t.result);
        show("result", number + (results[t.result] ?? t.result), failed ? "warn" : "");
        show("bounces", t.bounces);
        show("mode", modes[t.mode] ?? t.mode, t.mode === "FAULT" ? "warn" : "");
        show("fault", faults[t.fault] ?? t.fault, t.fault === "NONE" ? "ok" : "warn");
        show("reason", state.reason);
        $("reason").hidden = !state.reason;
        const cmd = state.command;
        $("command").hidden = !cmd;
        if (!cmd) return;
        const action = ["心跳", "收回", "伸出", "单拍", "双拍", "装球", "投篮", "传球"][cmd.action];
        const intent = cmd.action_id ? "#" + cmd.action_id + " " + action : (cmd.flags & 1 ? "速度" : "全停");
        const velocity = "前 " + cmd.vx.toFixed(2) + "，左 " + cmd.vy.toFixed(2) + " m/s，转 " + cmd.wz.toFixed(2) + " rad/s";
        const target = cmd.observation_id ? "　篮筐 " + cmd.range_m.toFixed(2) + " m，偏角 " +
            (cmd.yaw_error_rad * 180 / Math.PI).toFixed(2) + "°，图像 " + cmd.age_ms +
            " ms，查表 " + cmd.launch_rpm.toFixed(0) + " rpm" : "";
        show("command", "本帧指令　" + intent + "　" + velocity + target);
    }

    function renderChassis(t) {
        let count = 0;
        ["front", "left", "right"].forEach((id, i) => {
            const online = t.online & (1 << i);
            if (online) count++;
            show("rpm" + i, online ? t.wheels[i].toFixed(1) : "离线", online ? "" : "warn");
            $(id).setAttribute("class", online ? "ok" : "warn");
        });
        show("wheels", count + " / 3", count === 3 ? "ok" : "warn");
        const imu = t.online & 128;
        show("yaw", imu ? (t.yaw * 180 / Math.PI).toFixed(1) : "IMU 离线");
        show("gyro", imu ? t.gyro.toFixed(3) : "—");
    }

    conditions.forEach(name => {
        const item = document.createElement("li");
        item.textContent = name;
        $("conditions").append(item);
    });

    function renderMechanics(t) {
        show("target", t.target_rpm.toFixed(0));
        show("motorA", t.online & 16 ? t.launch[0].toFixed(0) : "离线");
        show("motorB", t.online & 32 ? t.launch[1].toFixed(0) : "离线");
        show("travel", t.online & 64 ? (t.travel_m * 1000).toFixed(1) : "离线");
        const gates = t.limits & 32;
        show("gateOut", gates ? (t.limits & 4 ? "高电平" : "低电平") : "未配置");
        show("gateHome", gates ? (t.limits & 8 ? "高电平" : "低电平") : "未配置");
        show("outCount", gates ? "累计 " + t.gate_out_count + " 次" : "—");
        show("homeCount", gates ? "累计 " + t.gate_home_count + " 次" : "—");
        // 新一球去程会清空过门转速，累计触发数可能仍是上一球的。
        const passed = gates && t.gate_out_count && t.phase !== "OUTWARD";
        show("gateA", passed ? t.gate_rpm[0].toFixed(0) : "—");
        show("gateB", passed ? t.gate_rpm[1].toFixed(0) : "—");
        show("ready", "主板回报 " + hex(t.ready));
        conditions.forEach((name, i) => {
            const ok = Boolean(t.ready & (1 << i));
            const item = $("conditions").children[i];
            item.classList.toggle("ok", ok);
            item.title = hex(1 << i) + " " + name + (ok ? " · 满足" : " · 未满足");
        });

        show("reach", t.online & 8 ? t.reach_rad.toFixed(2) : "离线");
        const limits = t.limits & 16;
        show("inner", limits ? (t.limits & 1 ? "触发" : "未触发") : "未配置");
        show("outer", limits ? (t.limits & 2 ? "触发" : "未触发") : "未配置");
        const airReady = t.flags & 64;
        show("air", airReady ? "气控就绪" : "气控未就绪", airReady ? "ok" : "");
        show("request", hex(t.air_requested, 3));
        show("actual", airReady ? hex(t.air_actual, 3) : "—");
        show("airFault", t.air_faults || airReady ? hex(t.air_faults, 3) : "—", t.air_faults ? "warn" : "");
    }

    function renderDiagnostics(t) {
        const outputs = ["底盘", "伸缩", "气路", "发射"].filter((_, i) => t.power & (1 << i));
        const rc = (bit, on, off) => {
            if (!(t.flags & 1)) return "—";
            return t.flags & bit ? on : off;
        };
        const fields = {
            "会话": t.session, "主板发包序号": t.tx_seq, "电脑指令回显": t.rx_seq,
            "运行时间 · ms": t.uptime_ms, "设备在线位": hex(t.online), "输入位": hex(t.limits),
            "遥控器": t.flags & 1 ? "在线" : "离线", "SE": rc(2, "自动", "手动"),
            "SA": rc(4, "暂停", "释放"), "SD": rc(8, "按下", "释放"),
            "摇杆接管": t.flags & 16 ? "是" : "否", "上位机指令": t.flags & 32 ? "有效" : "无效",
            "输出配置": outputs.join("、") || "全关", "状态位": hex(t.flags, 3),
            "固定台架": t.flags & 128 ? "是" : "否", "气路点检": t.flags & 256 ? "是" : "否",
            "气控状态码": t.air_state, "气控超时 · ms": t.air_timeout_ms,
        };
        const list = $("diagnostics");
        if (!list.children.length) {
            for (const label of Object.keys(fields)) {
                const div = document.createElement("div");
                const dt = document.createElement("dt");
                dt.textContent = label;
                div.append(dt, document.createElement("dd"));
                list.append(div);
            }
        }
        Object.values(fields).forEach((value, i) => {
            list.children[i].lastChild.textContent = value;
        });
    }

    function render(state) {
        const t = state.telemetry;
        renderStatus(state, t);
        renderChassis(t);
        renderMechanics(t);
        renderDiagnostics(t);
        $("notice").hidden = true;
        $("dashboard").hidden = false;
    }

    // 回放使用录制时刻，跳转和单步只改变浏览器中的帧号。
    function replay(frames) {
        $("stages").replaceChildren();
        const seek = $("seek");
        const play = $("play");
        const end = frames.length - 1;
        const chapters = [];
        let index = 0;
        let timer = null;
        let position = 0;
        let previous = 0;

        function draw(i) {
            index = i;
            const frame = frames[i];
            render(frame);
            seek.value = frame.ms;
            $("prev").disabled = i === 0;
            $("next").disabled = i === end;
            const seconds = ms => (ms / 1000).toFixed(3);
            show("clock", seconds(frame.ms) + " / " + seconds(frames[end].ms) + " s");
            chapters.forEach(({start, button}, n) => {
                const active = start <= i && i < (chapters[n + 1]?.start ?? frames.length);
                button.setAttribute("aria-current", active ? "step" : "false");
            });
        }

        function pause() {
            cancelAnimationFrame(timer);
            timer = null;
            play.title = play.ariaLabel = index === end ? "从头播放" : "播放";
            play.querySelector("path").setAttribute("d", "M6 3L21 12L6 21Z");
        }

        function jump(i) {
            draw(i);
            pause();
        }

        function advance(now) {
            position += Math.max(0, now - previous) * Number($("speed").value);
            previous = now;
            let next = index;
            while (next < end && frames[next + 1].ms <= position) next++;
            if (next !== index) draw(next);
            if (index === end) pause();
            else timer = requestAnimationFrame(advance);
        }

        frames.forEach(({stage}, i) => {
            if (stage === frames[i - 1]?.stage) return;
            const button = document.createElement("button");
            button.textContent = stages[stage] ?? stage;
            button.onclick = () => jump(i);
            $("stages").append(button);
            chapters.push({start: i, button});
        });
        seek.min = frames[0].ms;
        seek.max = frames[end].ms;
        seek.oninput = () => {
            const time = Number(seek.value);
            jump(frames.findLastIndex(frame => frame.ms <= time));
        };
        $("prev").onclick = () => jump(Math.max(0, index - 1));
        $("next").onclick = () => jump(Math.min(end, index + 1));
        play.onclick = () => {
            if (timer !== null) return pause();
            if (index === end) draw(0);
            position = frames[index].ms;
            previous = performance.now();
            play.title = play.ariaLabel = "暂停";
            play.querySelector("path").setAttribute("d", "M5 4H10V20H5ZM14 4H19V20H14Z");
            timer = requestAnimationFrame(advance);
        };
        play.disabled = seek.disabled = end === 0;
        return { pause, resume: () => jump(index) };
    }

    // 文件和内置记录走同一条检查路径。只接受 R3 录制帧，不读取外部资源。
    const known = (names, key) => typeof key === "string" && Object.hasOwn(names, key);
    const numbers = (data, keys) => keys.every(k => Number.isFinite(data[k]));
    const vector = (v, size) => Array.isArray(v) && v.length === size && v.every(Number.isFinite);

    function validState(state) {
        if (!known(stages, state?.stage) || typeof state.reason !== "string") return false;
        const t = state.telemetry;
        if (!t || !known(modes, t.mode) || !known(phases, t.phase)
            || !known(results, t.result) || !known(faults, t.fault)) return false;
        if (!vector(t.wheels, 3) || !vector(t.launch, 2) || !vector(t.gate_rpm, 2)
            || !numbers(t, ["power", "session", "tx_seq", "rx_seq", "uptime_ms", "action_id",
                "flags", "ready", "online", "limits", "bounces", "air_state", "air_requested",
                "air_actual", "air_faults", "air_timeout_ms", "gate_out_count", "gate_home_count",
                "target_rpm", "travel_m", "reach_rad", "yaw", "gyro"])) return false;
        const cmd = state.command;
        return cmd === null || (Number.isInteger(cmd?.action) && cmd.action >= 0 && cmd.action <= 7
            && numbers(cmd, ["action_id", "flags", "observation_id", "age_ms",
                "vx", "vy", "wz", "range_m", "yaw_error_rad", "launch_rpm"]));
    }

    function parseFrames(raw) {
        const frames = JSON.parse(raw);
        if (!Array.isArray(frames) || !frames.length || !frames.every((frame, i) =>
            Number.isSafeInteger(frame?.ms) && frame.ms >= 0 && (!i || frame.ms > frames[i-1].ms)
            && validState(frame))) throw Error("回放帧无效");
        return frames;
    }

    let clip = null;
    let clipName = "";
    let current = null;
    let revision = 0;
    let request = null;
    let retry = null;
    const embedded = document.getElementById("frames");
    const source = document.body.dataset.source;

    function showClip() {
        $("player").hidden = false;
        $("original").hidden = !clipName || !embedded || embedded.textContent.trim() === "[]";
        show("source", clipName ? "文件回放" : "仿真回放");
        show("link", clipName ? clipName + " · 仅本地" : "内置记录 · 只读");
        clip.resume();
    }

    function loadClip(raw, name = "") {
        const frames = parseFrames(raw);
        clip?.pause();
        clip = replay(frames);
        clipName = name;
        $("error").hidden = true;
        showClip();
    }

    function original() {
        revision++;
        try {
            loadClip(embedded.textContent);
        } catch {
            if (!clip) {
                show("source", "任务回放");
                show("link", "没有可用的内置记录");
                notice("从本机导入一份任务记录", "empty");
            } else {
                show("error", "内置记录无法读取，已保留当前回放。");
                $("error").hidden = false;
            }
        }
    }

    $("original").onclick = original;
    $("import").onclick = () => $("file").click();
    $("file").onchange = async e => {
        const file = e.target.files[0];
        e.target.value = "";
        if (!file || current !== "replay") return;
        const token = ++revision;
        clip?.pause();
        try {
            if (file.size > 16 * 1024 * 1024) throw Error();
            const raw = await file.text();
            if (token === revision) loadClip(raw, file.name);
        } catch {
            if (token !== revision) return;
            show("error", "没有载入。请选择不超过 16 MB、时间递增且包含整车遥测的 mission.json。");
            $("error").hidden = false;
        }
    };

    // 一次只发一条只读请求。切换视图时中断请求并作废已经排队的回调。
    async function poll(token) {
        if (token !== revision) return;
        const controller = new AbortController();
        request = controller;
        const timeout = setTimeout(() => controller.abort(), 600);
        try {
            const response = await fetch("/api/state", { cache: "no-store", signal: controller.signal });
            if (!response.ok) throw Error("HTTP " + response.status);
            const state = await response.json();
            if (token !== revision) return;
            if (state.source !== source) {
                show("link", "服务已切换", "warn");
                notice("上位机模式已更改，请刷新工作台。");
                return;
            }
            if (!state.telemetry) {
                show("link", "等待主板");
                notice("尚未收到遥测，请检查网线、网卡地址和 UDP 9002 端口。");
            } else if (state.fresh !== true) {
                show("link", "已过期", "warn");
                notice("回传超时，已隐藏上一帧数据。" + (state.reason || ""));
            } else {
                if (!validState(state)) throw Error("无效遥测");
                show("link", "只读 · " + state.age_ms + " ms 前", "ok");
                render(state);
            }
        } catch {
            if (token !== revision) return;
            show("link", "连接中断", "warn");
            notice("无法读取遥测，请检查本机服务。正在重试…");
        } finally {
            clearTimeout(timeout);
            if (request === controller) request = null;
        }
        retry = setTimeout(() => poll(token), 150);
    }

    function close() {
        current = null;
        revision++;
        clearTimeout(retry);
        request?.abort();
        clip?.pause();
    }

    function open(mode) {
        if (current === mode) return;
        if (current) close();
        current = mode;
        $("dashboard").hidden = $("player").hidden = $("error").hidden = true;
        $("files").hidden = mode !== "replay";
        $("source").dataset.source = mode;
        if (mode === "replay") {
            if (clip) showClip();
            else original();
            return;
        }

        show("source", source === "ros" ? "ROS 2 监视" : "实车监视");
        if (source !== "monitor" && source !== "ros") {
            $("switch").hidden = source !== "replay";
            show("link", "未连接");
            notice("当前工作台没有接入实车", "offline");
            return;
        }
        show("link", "连接中");
        notice("正在读取主板遥测…");
        poll(revision);
    }

    return { open, close };
})();
