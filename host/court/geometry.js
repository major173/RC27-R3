"use strict";
// 与 rc_mission/court.py 的静态计算一致。只做规划，不生成实车观测或命令。
const Court = (() => {
    const rad = value => value * Math.PI / 180;
    const deg = angle => angle * 180 / Math.PI;
    const norm = angle => Math.atan2(Math.sin(angle), Math.cos(angle));
    const length = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);
    const side = cfg => cfg.attack === "right" ? 1 : -1;

    // 外部 JSON 只能提供尺寸和姿态。先检查完整模型，再替换正在编辑的数据。
    function validModel(cfg, base) {
        const inRange = (v, lo, hi) => Number.isFinite(v) && lo <= v && v <= hi;
        const f = cfg?.field, r = cfg?.robot, p = cfg?.pose;
        if (!f || !r || !p) return false;
        // 这些尺寸在导出时写入固定顶点，改了它们需要重新生成工作台。
        const fixed = ["length", "width", "fence", "fence_height", "line", "paint",
                       "board_offset", "board_width", "board_height"];
        return fixed.every(key => f[key] === base[key]) &&
            cfg.units === "m, deg" && ["left","right"].includes(cfg.attack) &&
            inRange(cfg.margin, 0, .5) && inRange(cfg.station_radius, .5, 8) &&
            inRange(p.x, 0, 15) && inRange(p.y, 0, 8) && inRange(p.yaw_deg, -180, 180) &&
            inRange(f.arc, 2.9, 3.3) &&
            inRange(f.rim_offset, .83, 1.25) && inRange(f.rim_height, .5, 5) &&
            inRange(f.rim_diameter, .45, .459) && inRange(f.ball_diameter, .239, .2451) &&
            Number.isFinite(f.board_bottom) && f.board_bottom > 0 && f.board_bottom < f.rim_height &&
            inRange(r.guard, .15, .4) && inRange(r.envelope, r.guard, .9) &&
            inRange(r.height, .5, 2.4) && inRange(r.wheel_radius, .02, .2) && inRange(r.wheel_arm, .1, .4) &&
            inRange(r.release_height, .2, 2.8) && inRange(r.release_forward, -.8, .8) &&
            inRange(r.release_left, -.8, .8) && inRange(r.pitch_deg, 5, 85) && inRange(r.mount_deg, -180, 180);
    }

    function basket(cfg) {
        const f = cfg.field;
        return {x: side(cfg) > 0 ? f.length - f.rim_offset : f.rim_offset, y: f.width / 2};
    }

    function placement(cfg, p) {
        const {field: f, robot: r} = cfg;
        const b = basket(cfg), dx = b.x - p.x, dy = b.y - p.y;
        const arc = Math.hypot(Math.max(0, side(cfg) * dx), dy) - f.arc - f.line / 2 - r.guard;
        const half = side(cfg) * (p.x - f.length / 2) - f.line / 2 - r.envelope;
        const wall = Math.min(p.x, p.y, f.length - p.x, f.width - p.y) - r.envelope;
        const yaw = rad(p.yaw_deg), m = rad(r.mount_deg);
        const u = r.release_forward, v = r.release_left;
        const release = {x: p.x + u * Math.cos(yaw) - v * Math.sin(yaw),
                         y: p.y + u * Math.sin(yaw) + v * Math.cos(yaw)};
        const d = length(b, release);
        const error = d < 1e-9 ? null : norm(Math.atan2(b.y - release.y, b.x - release.x) - yaw - m);
        const offset = v * Math.cos(m) - u * Math.sin(m);
        const forward = u * Math.cos(m) + v * Math.sin(m);
        const radius = Math.hypot(dx, dy);
        let goal = null;
        if (radius > Math.abs(offset) && Math.sqrt(radius ** 2 - offset ** 2) > forward) {
            goal = norm(Math.atan2(dy, dx) - Math.asin(offset / radius) - m);
        }
        return {arc, half, wall, release, d, error, goal, radius,
                candidate: Math.min(arc, half, wall) > cfg.margin + 1e-9 && goal !== null};
    }

    function stations(cfg) {
        const b = basket(cfg), radius = cfg.station_radius;
        const poses = [];
        for (const angle of [-55, -30, 0, 30, 55]) {
            const p = {x: b.x - side(cfg) * radius * Math.cos(rad(angle)),
                       y: b.y + radius * Math.sin(rad(angle)), yaw_deg: 0, angle};
            const m = placement(cfg, p);
            if (m.candidate) poses.push({...p, yaw_deg: deg(m.goal)});
        }
        return poses;
    }

    function flight(cfg, d) {
        const f = cfg.field, r = cfg.robot, a = rad(r.pitch_deg);
        const delta = f.rim_height - r.release_height;
        const drop = d * Math.tan(a) - delta;
        if (d < 1e-9 || drop <= 0) return null;
        const speed = d / Math.cos(a) * Math.sqrt(9.80665 / (2 * drop));
        const descent = Math.atan(Math.tan(a) - 2 * delta / d);
        const z = x => r.release_height + x * Math.tan(a) - drop * (x / d) ** 2;
        const peakX = Math.min(d, Math.tan(a) * d ** 2 / (2 * drop));
        return {speed, descent, z, peak: z(peakX), opening: f.rim_diameter * Math.sin(descent) - f.ball_diameter};
    }

    // 取下降过程穿过篮圈水平面的时刻，正数表示投长和偏左。
    function crossing(cfg, m, speed) {
        const a = rad(cfg.robot.pitch_deg);
        const vz = speed * Math.sin(a);
        const disc = vz ** 2 - 2 * 9.80665 * (cfg.field.rim_height - cfg.robot.release_height);
        if (!Number.isFinite(speed) || speed <= 0 || disc <= 0 || m.error === null) return null;
        const time = (vz + Math.sqrt(disc)) / 9.80665;
        const range = time * speed * Math.cos(a);
        return {time, depth: range * Math.cos(m.error) - m.d, left: -range * Math.sin(m.error)};
    }

    function skills(f) {
        const x = f.length - f.paint, mid = f.width / 2;
        const a = f.paint - f.rim_offset, b = f.paint / 2;
        const step = (Math.sqrt(2 * f.arc ** 2 - (a - b) ** 2) - a - b) / 2;
        const west = f.length - 5;
        const north = [{x, y: mid + b}, {x: x - step, y: mid + b + step}, {x: west, y: mid + b + step}];
        return [...north, {x: west, y: mid}, ...[...north].reverse().map(p => ({x: p.x, y: f.width - p.y})), north[0]];
    }

    // 到整段的最短距离，用于圆形车体扫过路径时检查静态障碍。
    function toSegment(pt, a, b) {
        const dx = b.x - a.x, dy = b.y - a.y;
        const t = ((pt.x - a.x) * dx + (pt.y - a.y) * dy) / (dx * dx + dy * dy || 1);
        const u = Math.max(0, Math.min(1, t));
        return length(pt, {x: a.x + u * dx, y: a.y + u * dy});
    }

    // 与 court_map.py 的高车底图一致，篮圈管厚暂留一格，矩形向外取整。
    function basketZones(f) {
        const cell = 0.025;
        const rim = f.rim_offset + f.rim_diameter / 2 + cell;
        const w = Math.ceil(Math.max(f.board_offset, rim) / cell - 1e-9) * cell;
        const y = Math.floor((f.width - f.board_width) / (2 * cell) + 1e-9) * cell;
        return [0, f.length - w].map(x => ({x, y, w, h: f.width - 2 * y}));
    }

    function toZone(a, b, {x, y, w, h}) {
        // 线段在两个轴上穿入矩形的时间区间有交集，车心就经过了禁区。
        let enter = 0, exit = 1;
        function overlaps(start, end, low, high) {
            if (start === end) return low <= start && start <= high;
            const t0 = (low - start) / (end - start), t1 = (high - start) / (end - start);
            enter = Math.max(enter, Math.min(t0, t1));
            exit = Math.min(exit, Math.max(t0, t1));
            return enter <= exit;
        }
        const right = x + w, top = y + h;
        if (overlaps(a.x, b.x, x, right) && overlaps(a.y, b.y, y, top)) return 0;

        // 不相交时，最近点至少有一个是线段端点或矩形顶点，拐角处用欧氏距离。
        const toBox = p => Math.hypot(Math.max(0, x - p.x, p.x - right), Math.max(0, y - p.y, p.y - top));
        const corners = [{x, y}, {x: right, y}, {x, y: top}, {x: right, y: top}];
        return Math.min(toBox(a), toBox(b), ...corners.map(c => toSegment(c, a, b)));
    }

    function route(cfg, points, blockers, zones = []) {
        const r = cfg.robot.envelope;
        const parts = [];
        for (let i = 1; i < points.length; i++) {
            const a = points[i - 1], b = points[i];
            const gap = Math.min(placement(cfg, {...a, yaw_deg: 0}).wall,
                                 placement(cfg, {...b, yaw_deg: 0}).wall,
                                 ...blockers.map(o => toSegment(o, a, b) - r - o.radius),
                                 ...zones.map(zone => toZone(a, b, zone) - r));
            parts.push({a, b, gap, distance: length(a, b)});
        }
        return {parts, distance: parts.reduce((s, p) => s + p.distance, 0),
                gap: parts.length ? Math.min(...parts.map(p => p.gap)) : null};
    }

    function lookup(table, hoop, distance) {
        if (!table || table.hoop_mm !== Math.round(hoop * 1000)) return null;
        for (let i = 1; i < table.points.length; i++) {
            const [x, y] = table.points[i - 1], [x1, y1] = table.points[i];
            // 只吸收坐标旋转产生的浮点尾差，端点外不延长斜率。
            if (Math.abs(distance-x) < 1e-9) return y;
            if (Math.abs(distance-x1) < 1e-9) return y1;
            if (x < distance && distance < x1) return y + (y1 - y) * (distance - x) / (x1 - x);
        }
        return null;
    }

    return {rad, deg, length, side, validModel, basket, placement, stations, skills, flight, crossing, basketZones, route, lookup};
})();
if (typeof module !== "undefined") module.exports = Court;
