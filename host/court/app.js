"use strict";

const CourtView = (() => {
    const $ = id => document.getElementById(id);
    const source = JSON.parse($("model").textContent);
    const {placement, rad, deg, basket, side, stations} = Court;
    let cfg, f, r, pose, tab, table, beforeSkills;
    const historySteps=[];
    let placingBlock=false;
    const fmt = (v, n = 2) => v == null ? "—" : v.toFixed(n);
    const signed = v => (v > 0 ? "+" : "") + fmt(v * 100, 1);
    const yawDeg = v => ((v + 540) % 360) - 180;
    const px = p => `${p.x * 100},${(f.width - p.y) * 100}`;
    const line = (a,b,style) => `<polyline points="${px(a)} ${px(b)}" fill="none" ${style}/>`;
    const marker = (p, radius, style) => `<circle cx="${p.x*100}" cy="${(f.width-p.y)*100}" r="${radius}" ${style}/>`;
    const label = (p, text, color="#133c41", size=23) =>
        `<text x="${p.x*100}" y="${(f.width-p.y)*100}" font-size="${size}" font-weight="600" text-anchor="middle" dominant-baseline="central" fill="${color}">${text}</text>`;
    const number = (title, value, bad=false) => `<div class="${bad?"bad":""}">${title}<strong>${value}</strong></div>`;

    function pitchBase() {
        const w = f.length*100, h = f.width*100, mid = h/2, b = f.rim_offset*100, a = f.arc*100;
        const pen = f.line*100, paint = f.paint*100, limit = (f.arc + f.line/2 + r.guard + cfg.margin)*100;
        const half = (f.line/2 + r.envelope + cfg.margin)*100, edge = (r.envelope + cfg.margin)*100;
        const court = `<defs><pattern id="grid" width="100" height="100" patternUnits="userSpaceOnUse">
            <path d="M100 0H0V100" fill="none" stroke="#608e8e" stroke-opacity=".27" stroke-width="2"/></pattern>
            <marker id="arrow" markerWidth="9" markerHeight="9" refX="7" refY="3" orient="auto">
            <path d="M0 0L8 3L0 6Z" fill="#bf4614"/></marker></defs>
            <rect width="${w}" height="${h}" fill="#dbe9e9"/>
            <path d="M0 0H${w/2}V${h}H0Z" fill="#dce8f3"/>
            <path d="M${w/2} 0H${w}V${h}H${w/2}Z" fill="#f4e8de"/>`;
        let shapes = "", marks = "";
        for (const mirror of [false,true]) {
            const transform = mirror ? `translate(${w},0) scale(-1 1)` : "";
            const arc = radius => `M0 ${mid-radius}H${b}a${radius} ${radius} 0 0 1 0 ${2*radius}H0`;
            const shadow = mirror ? "#e1c5b7" : "#b7d0e5";
            const color = mirror ? "#ac5140" : "#3f6898";
            shapes += `<g transform="${transform}"><path d="${arc(a)}" fill="${shadow}" stroke="white" stroke-width="${pen}"/>
                <path d="M0 ${mid-paint/2}h${paint}v${paint}H0" fill="${color}" fill-opacity=".12" stroke="white" stroke-width="${pen}"/></g>`;
            marks += `<g transform="${transform}">
              <path d="M${f.board_offset*100} ${mid-f.board_width*50}v${f.board_width*100}" stroke="#29434c" stroke-width="10"/>
              <circle cx="${b}" cy="${mid}" r="${f.rim_diameter*50}" fill="#fff" stroke="#d24c18" stroke-width="6"/>
              <path d="M${b-12} ${mid}h24M${b} ${mid-12}v24" stroke="#d24c18" stroke-width="3"/></g>`;
            if (mirror === (cfg.attack==="right") && tab==="shoot") {
                shapes += `<g transform="${transform}"><path d="${arc(limit)}" fill="none" stroke="#117569" stroke-width="5" stroke-dasharray="14 9"/>
                    <path d="M${w/2-half} ${edge}V${h-edge}" stroke="#117569" stroke-width="4" stroke-dasharray="10 9"/></g>`;
            }
        }
        let ticks = "";
        for (let i=0;i<=f.length;i++) ticks += label({x:i,y:-.28},i,"#586e75",21);
        for (let i=1;i<=f.width;i++) ticks += label({x:-.29,y:i},i,"#586e75",21);
        return court + shapes + `<rect width="${w}" height="${h}" fill="url(#grid)"/>
            <path d="M${w/2} 0V${h}" stroke="white" stroke-width="${pen}"/>
            <rect x="-3" y="-3" width="${w+6}" height="${h+6}" fill="none" stroke="#37525a" stroke-width="6"/>` +
            label({x:1.5,y:f.width+.28},"蓝方底线","#38618d") + label({x:f.length-1.5,y:f.width+.28},"红方底线","#a04b39") +
            label({x:f.length/2,y:f.width+.28},"中线","#586e75") + ticks + marks;
    }

    function drawCar() {
        const m = placement(cfg,pose), yaw = rad(pose.yaw_deg+r.mount_deg), b = basket(cfg);
        const axis = {x:m.release.x+Math.cos(yaw)*m.d,y:m.release.y+Math.sin(yaw)*m.d};
        const wheels = [0,-120,120].map(angle => `<g transform="rotate(${angle}) translate(${100*r.wheel_arm},0)">
            <rect x="-7" y="-10" width="14" height="20" rx="4" fill="#143239" stroke="#fff" stroke-width="2"/></g>`).join("");
        let svg = `<g transform="translate(${px(pose)}) rotate(${-pose.yaw_deg})">
            <circle r="${100*r.envelope}" stroke="#213d45" stroke-dasharray="7 6" stroke-width="3" fill="#fff" fill-opacity=".28"/>
            <circle r="${100*r.guard}" stroke="white" stroke-width="4" fill="#f66b2d"/>
            ${wheels}<path d="M-16 -13L17 0L-16 13L-9 0Z" fill="white"/></g>`;
        if (tab==="shoot") {
            svg += line(m.release, b, 'stroke="#bf4614" stroke-width="4" stroke-dasharray="8 6"');
            if (Math.abs(m.error)>.002) svg += line(m.release, axis, 'stroke="#bf4614" stroke-width="4" marker-end="url(#arrow)"');
            svg += marker(m.release,6,'fill="#812d12" stroke="#fff" stroke-width="2"');
        }
        return svg;
    }

    function showLanding(m, ideal) {
        const input=$("speed");
        const speed=input.value ? input.valueAsNumber : ideal?.speed;
        const hit=Court.crossing(cfg,m,speed);
        let text;
        if(!input.validity.valid) text="请填 0.01 到 50 m/s 之间的球速。";
        else if(m.error===null) text="出手点在篮圈正下方，无法判断方向。";
        else if(!speed) text="当前角度无理想解，可填入实测球速试算。";
        else if(!hit) text="按这个球速，篮球无法从上方落到篮圈高度。";
        else {
            const cm=(d,pos,neg)=>Math.abs(d)<.0005 ? "居中" : (d>0?pos:neg)+fmt(Math.abs(d)*100,1)+" cm";
            const kind=input.value ? "输入球速" : "理想球速";
            text=`按${kind}和当前朝向，${fmt(hit.time)} s 后球心向下穿过篮圈高度。前后${cm(hit.depth,"偏长","偏短")}，横向${cm(hit.left,"偏左","偏右")}。未计算碰撞。`;
        }
        $("landing").textContent=text;
    }

    function drawFlight(m) {
        const a = Court.flight(cfg,m.d);
        showLanding(m,a);
        const low = !a || a.descent <= 0 || a.opening <= 0;
        $("arcNote").className = low ? "bad" : "";
        $("arcNote").textContent = !a ? "当前仰角和距离无法到达筐心。" :
            a.descent <= 0 ? "球到筐心高度时还在上升，不能按这个角度直落入筐。" :
            a.opening <= 0 ? "入射偏平，按入射切线估算，篮圈投影小于球径。" :
            "曲线假设已对正筐心。过圈余量按入射切线和薄圈估计，不计碰板、球旋转或出手误差。";
        $("ballistics").innerHTML = number("理想球速 · m/s",fmt(a?.speed)) +
            number("入筐下倾角",a ? fmt(deg(a.descent),1)+"°" : "—",low) +
            number("球心最高点 · m",fmt(a?.peak)) + number("过圈余量 · mm",a && a.descent>0 ? fmt(a.opening*1000,0) : "—",low);
        if (!a) { $("curve").innerHTML="";return; }
        const zmax = Math.max(a.peak+.24, f.rim_height+.85);
        const X = x=> 58+628*x/m.d, Y = z=>196-172*z/zmax;
        let lines = "";
        for(let i=0;i<zmax;i+=zmax>6?2:1)
            lines += `<path stroke="#dce6e6" d="M40 ${Y(i)}H742"/><text x="2" y="${Y(i)+5}" fill="#688086">${i} m</text>`;
        const samples = Array.from({length:81},(_,i)=>m.d*i/80);
        const arc = samples.map(x=>X(x)+","+Y(a.z(x))).join(" ");
        const cy = Y(f.rim_height);
        $("curve").innerHTML = lines + `<polyline fill="none" points="${arc}" stroke="#197975" stroke-width="3.5"/>
            <path d="M58 ${Y(r.release_height)}V196M686 ${cy}V196" stroke="#60757a" stroke-dasharray="5 4"/>
            <path d="M664 ${cy}h44M708 ${cy}h18" stroke="#e5571c" stroke-width="4"/>
            <path d="M726 ${cy-37}v50" stroke="#334952" stroke-width="6"/>
            <circle cx="58" cy="${Y(r.release_height)}" r="9" fill="#eb5922"/>
            <circle cx="686" cy="${cy}" r="5" fill="#e5571c"/>
            <g fill="#334952" font-weight="600"><text x="58" y="${Y(r.release_height)-29}">出手 ${fmt(r.release_height)} m</text>
            <text x="706" text-anchor="end" y="${cy-28}">篮高 ${fmt(f.rim_height)} m</text>
            <text x="372" y="215" text-anchor="middle">水平距离 ${fmt(m.d)} m</text></g>`;
    }

    function choose(p) {
        pose.x=p.x; pose.y=p.y; $("lock").checked=true; draw();
    }

    function drawShot(m) {
        const why = m.wall <= 1e-9 ? "车体包络碰到围栏" : m.half <= 1e-9 ? "整机未进入进攻区" :
            m.arc <= 1e-9 ? "护身压线或在两分区" : m.goal === null ? "发射轴无法正对篮筐" : "尚未留足预设余量";
        $("verdict").className = m.candidate ? "" : "bad";
        $("verdict").innerHTML = `<b>${m.candidate ? "三分站位候选点" : why}</b>${m.candidate ? "三处间隙均大于" : "设定的额外余量为"} ${fmt(cfg.margin*100,1)} cm · 只判断位置`;
        $("gaps").innerHTML = [["护身离线",m.arc],["整机离中线",m.half],["整机离围栏",m.wall]]
            .map(([name,gap])=>number(name+" · cm",signed(gap),gap<=cfg.margin+1e-9)).join("");
        $("range").textContent = fmt(m.d,3)+" m";
        const error = m.error === null ? "无方向" : "偏角 "+fmt(deg(m.error),2)+"°";
        $("distanceNote").textContent = `车心距筐 ${fmt(m.radius,3)} m，${error}。偏航 1° 时，筐心处横向偏差约 ${fmt(m.d*Math.sin(rad(1))*100,1)} cm。`;
        const rpm = Court.lookup(table, f.rim_height, m.d);
        $("rpm").textContent = !table ? "未选标定表。初速与电机转速需分别标定。" :
            rpm === null ? "篮高不匹配或距离超出标定范围，不外推。" : `按实测表插值 ${fmt(rpm,0)} rpm，仅供复核。`;
        const choices = stations(cfg).reverse();
        $("stations").replaceChildren();
        let marks = "";
        for (const p of choices) {
            const btn = document.createElement("button");
            btn.textContent = p.angle===0 ? "正面" : (p.angle>0 ? "上" : "下")+Math.abs(p.angle)+"°";
            const selected = Court.length(p,pose)<.005;
            btn.setAttribute("aria-pressed",String(selected));
            btn.onclick = ()=>choose(p);
            $("stations").append(btn);
            if(!selected) marks += marker(p,13,'fill="#0a7972" stroke="white" stroke-width="4"');
        }
        if(!choices.length) $("stations").textContent = "当前几何条件没有合适点位";
        $("exportShots").disabled = !choices.length;
        drawFlight(m);
        return marks;
    }

    function pathData() {
        const skill=tab==="skills";
        const points=skill ? Court.skills(f) : historySteps.filter(p=>!p.radius);
        const blockers=skill ? [] : historySteps.filter(p=>p.radius);
        const zones=$("tall").checked ? Court.basketZones(f) : [];
        return {points, blockers, zones, ...Court.route(cfg,points,blockers,zones)};
    }

    function drawRoute() {
        const skill = tab==="skills";
        const route=pathData(), {points,blockers,zones}=route;
        let overlay = skill ? `<rect width="${(f.length-6)*100}" height="${f.width*100}" fill="#f4f7f8" opacity=".86"/>` : "";
        const names = i=>skill && (i===0||i===points.length-1) ? "S" : String(i+(skill?0:1));
        $("routeTitle").textContent = skill ? "七段运球 · 右筐侧 6 m" : "分段测距";
        $("pathOps").hidden = skill;
        $("undo").disabled = !historySteps.length;
        $("exportPath").disabled = !points.length;
        $("totals").innerHTML = number("路线 · m",fmt(route.distance)) +
            number("匀速下限 · s",fmt(route.distance/.5,1)) + number("最小间隙 · cm",route.gap===null?"—":signed(route.gap),route.gap!==null && route.gap<=cfg.margin+1e-9);
        $("pathNote").textContent = "按 0.5 m/s 匀速估算，未计加减速、转向和机构用时。检查围栏、图中障碍车"+(zones.length?"和篮架下方红框。":"，忽略篮架。");
        for(const zone of zones){
            overlay+=`<rect x="${zone.x*100}" y="${(f.width-zone.y-zone.h)*100}" width="${zone.w*100}" height="${zone.h*100}" fill="#bd4121" fill-opacity=".2" stroke="#ad3416" stroke-width="4" stroke-dasharray="9 4"/>`;
        }
        $("routeRules").textContent = skill ?
            "图上符号放大。S 为起终点，依次覆盖 6 个必达点，再返回 S。每段最多两次运球。投篮赛标记由现场随机布置。" :
            "国赛运球推进时，护身完全过中线前要在防区完成一次真实运球。双拍计数不能代替落地回收证明。";
        $("segments").replaceChildren();
        const width=200*(r.envelope+cfg.margin);
        for (const part of route.parts) overlay+=line(part.a,part.b,`stroke="#2d8781" stroke-width="${width}" stroke-linecap="round" opacity=".12"`);
        for (const part of route.parts) {
            const color=part.gap>cfg.margin+1e-9?"#006f6c":"#c33117";
            overlay+=line(part.a,part.b,`stroke="${color}" stroke-width="6"`);
        }
        for (const b of blockers) overlay+=marker(b,b.radius*100,'fill="#bd4121" fill-opacity=".76" stroke="#fff" stroke-width="3"') + label(b,"×","#fff",40);
        points.forEach((p,i)=>{
            if(!skill || i+1<points.length) overlay+=marker(p,22,'fill="#065957" stroke="#fff" stroke-width="3"')+label(p,names(i),"#fff",22);
            const btn=document.createElement("button");
            const last=route.parts[i-1];
            btn.className=last && last.gap<=cfg.margin+1e-9?"bad":"";
            btn.innerHTML=`<b>${names(i)}</b><small>(${fmt(p.x)}, ${fmt(p.y)})</small><span>${i?fmt(last.distance)+" m":"起点"}</span>`;
            btn.onclick=()=>choose(p);
            $("segments").append(btn);
        });
        return overlay;
    }

    function draw(){
        const auto=$("lock").checked;
        const goal=placement(cfg,pose).goal;
        if(auto && goal!==null) pose.yaw_deg=yawDeg(deg(goal));
        const shooting=tab==="shoot", skill=tab==="skills";
        $("shot").hidden=$("sideView").hidden=$("lineKey").hidden=!shooting;
        $("planner").hidden=shooting;
        $("attack").disabled=skill;
        $("x").value=fmt(pose.x,3); $("y").value=fmt(pose.y,3); $("yaw").value=fmt(pose.yaw_deg,2);
        $("align").disabled=goal===null;
        if(!$("sceneView").hidden){
            Scene.open(cfg);
            return;
        }
        $("mapTitle").textContent=skill ? "技能挑战 · 运球路线" : `飞身上篮 · ${f.length} × ${f.width} m`;
        $("hint").textContent=shooting?"点场地或拖动车心 · 深色小点为出手位置":skill?"点击右侧坐标查看必达点":"点击场地"+(placingBlock?"放障碍车":"添加途经点");
        const body=shooting?drawShot(placement(cfg,pose)):drawRoute();
        $("pitch").innerHTML=pitchBase()+body+drawCar();
    }

    function setTab(next) {
        if(tab!=="skills" && next==="skills"){
            beforeSkills={attack:cfg.attack,pose:{...pose},lock:$("lock").checked};
            cfg.attack=$("attack").value="right";
            const start=Court.skills(f)[0];
            pose.x=start.x;pose.y=start.y;
        }else if(tab==="skills" && next!=="skills"){
            cfg.attack=$("attack").value=beforeSkills.attack;
            Object.assign(pose,beforeSkills.pose);
            $("lock").checked=beforeSkills.lock;
        }
        tab=next;
        draw();
    }

    function download(name,content,type) {
        const a=document.createElement("a");
        const url=URL.createObjectURL(new Blob([content],{type}));
        a.href=url;a.download=name;a.click();
        setTimeout(()=>URL.revokeObjectURL(url),1000);
    }

    function csv(name,rows){
        download(name,"\ufeff"+rows.map(row=>row.join(",")).join("\r\n"),"text/csv;charset=utf-8");
    }

    $("save").onclick=()=>download("model.local.json",JSON.stringify(cfg,null,2),"application/json");
    $("exportShots").onclick=()=>{
        const columns=JSON.parse($("columns").textContent);
        const rows=[columns];
        for(const p of stations(cfg)){
            const m=placement(cfg,p);
            const row=[p.angle,fmt(p.x,4),fmt(p.y,4),fmt(p.yaw_deg,3),fmt(m.release.x,4),fmt(m.release.y,4),
                       fmt(m.d,4),Math.round(f.rim_height*1000),fmt(m.arc,4),r.release_height,r.pitch_deg,
                       Court.lookup(table,f.rim_height,m.d)?.toFixed(1)??""];
            rows.push(row.concat(Array(columns.length-row.length).fill("")));
        }
        csv("shot_points.csv",rows);
    };
    $("exportPath").onclick=()=>{
        const {points,parts}=pathData();
        const rows=[["点号","X_m","Y_m","上一段长度_m","上一段间隙_m"]];
        points.forEach((p,i)=>{
            const no=tab==="skills" ? (i===0||i===points.length-1?"S":i) : i+1;
            rows.push([no,fmt(p.x,4),fmt(p.y,4),i?fmt(parts[i-1].distance,4):"",i?fmt(parts[i-1].gap,4):""]);
        });
        csv("path.csv",rows);
    };
    $("tableBtn").onclick=()=>$("table").click();
    $("table").onchange=async e=>{
        const file=e.target.files[0];if(!file)return;
        e.target.value="";
        try{
            if(file.size>1000000)throw Error();
            const t=JSON.parse(await file.text());
            if(!Number.isInteger(t.hoop_mm)||t.hoop_mm<=0||t.hoop_mm>65535||!Array.isArray(t.points)||t.points.length<2||
               !t.points.every((v,i)=>Array.isArray(v)&&v.length===2&&v.every(Number.isFinite)&&v[0]>(i?t.points[i-1][0]:0)&&v[0]<=30&&v[1]>0&&v[1]<=2800))throw Error();
            table=t;draw();
        }catch{
            table=null;$("rpm").textContent="文件无效，请按 shots.example.json 填写至少两组有效实测点。";
        }
    };

    function fieldInputs(){
        $("params").replaceChildren(); $("extra").replaceChildren();
        const fields=[
            [r,"release_height","球心高度 · m",.2,2.8,.001],
            [r,"pitch_deg","出手仰角 · °",5,85,.1],
            [r,"release_forward","球心前移 · m",-.8,.8,.001],
            [r,"release_left","球心左移 · m",-.8,.8,.001],
            [r,"mount_deg","发射轴左偏 · °",-180,180,.1],
            [cfg,"margin","额外余量 · m",0,.5,.01],
            [r,"guard","护身半径 · m",.15,.4,.001],
            [r,"envelope","整机半径 · m",.15,.9,.001],
            [f,"rim_offset","篮心距端线 · m",.83,1.25,.001],
            [f,"arc","三分弧半径 · m",2.9,3.3,.001],
            [r,"wheel_radius","轮半径 · m",.02,.2,.001],
            [r,"wheel_arm","轮心距车心 · m",.1,.4,.001],
            [r,"height","车高 · m",.5,2.4,.01],
            [f,"rim_diameter","篮圈内径 · m",.45,.459,.001],
            [f,"ball_diameter","篮球直径 · m",.239,.2451,.0001]
        ];
        fields.forEach(([obj,key,caption,min,max,step],i)=>{
            const label=document.createElement("label"),input=document.createElement("input");
            label.textContent=caption;
            Object.assign(input,{type:"number",min,max,step,value:obj[key],id:key});
            input.onchange=()=>{
                if(!input.value||!input.validity.valid){input.value=obj[key];return;}
                obj[key]=Number(input.value);
                r.envelope=Math.max(r.envelope,r.guard);
                $("envelope").value=r.envelope;
                draw();
            };
            label.append(input);
            $(i<6?"params":"extra").append(label);
        });
    }
    function blockMode(value){
        placingBlock=value;
        $("addPath").setAttribute("aria-pressed",String(!value));
        $("addBlock").setAttribute("aria-pressed",String(value));
        draw();
    }
    function reset(model=source){
        const next=$("sceneView").hidden ? tab??"shoot" : "shoot";
        tab=undefined;
        cfg=structuredClone(model);f=cfg.field;r=cfg.robot;pose=cfg.pose;
        table=null;
        $("speed").value="";
        $("tall").checked=true;
        $("stationRadius").value=cfg.station_radius;
        const goal=placement(cfg,pose).goal;
        $("lock").checked=goal!==null && Math.abs(yawDeg(pose.yaw_deg-deg(goal)))<1e-6;
        $("attack").value=cfg.attack;
        if(!Array.from($("hoop").options).some(opt=>Number(opt.value)===f.rim_height)){
            $("hoop").add(new Option("自定 "+f.rim_height+" m",String(f.rim_height)));
        }
        $("hoop").value=String(f.rim_height);
        $("x").max=f.length; $("y").max=f.width;
        fieldInputs();setTab(next);
    }
    $("attack").onchange=()=>{
        cfg.attack=$("attack").value;pose.x=f.length-pose.x;pose.yaw_deg=yawDeg(180-pose.yaw_deg);draw();
    };
    $("hoop").onchange=()=>{
        const height=Number($("hoop").value);
        f.board_bottom=Number((f.board_bottom+height-f.rim_height).toFixed(4));
        f.rim_height=height;draw();
    };
    for(const id of ["x","y","yaw"]) $(id).onchange=e=>{
        if(e.target.value){
            const value=Math.max(+e.target.min,Math.min(+e.target.max,+e.target.value));
            if(id==="yaw"){pose.yaw_deg=value;$("lock").checked=false;}
            else pose[id]=value;
        }
        draw();
    };
    $("lock").onchange=draw;
    $("tall").onchange=draw;
    $("speed").oninput=()=>drawFlight(placement(cfg,pose));
    $("stationRadius").onchange=e=>{
        const value=e.target.valueAsNumber;
        if(value>=.5&&value<=8) cfg.station_radius=value;
        e.target.value=cfg.station_radius;
        draw();
    };
    $("align").onclick=()=>{const a=placement(cfg,pose).goal;if(a!==null)pose.yaw_deg=deg(a);draw();};
    $("addPath").onclick=()=>blockMode(false);
    $("addPose").onclick=()=>{
        historySteps.push({x:pose.x,y:pose.y});
        blockMode(false);
    };
    $("addBlock").onclick=()=>blockMode(true);
    $("undo").onclick=()=>{historySteps.pop();draw();};
    $("clear").onclick=()=>{historySteps.length=0;draw();};

    function locate(e){
        const svg=$("pitch");
        const q=new DOMPoint(e.clientX,e.clientY).matrixTransform(svg.getScreenCTM().inverse());
        return {x:Math.max(0,Math.min(q.x/100,f.length)),y:Math.max(0,Math.min(f.width-q.y/100,f.width))};
    }
    $("pitch").onpointerdown=e=>{
        if(e.button!==0 || !e.isPrimary)return;
        const p=locate(e);
        if(tab==="skills"){
            choose(Court.skills(f).reduce((a,b)=>Court.length(a,p)<Court.length(b,p)?a:b));
            return;
        }
        if(tab==="route"){
            if(placingBlock)historySteps.push({...p,radius:.4});
            else {historySteps.push(p);Object.assign(pose,p);}
        }else{
            const snap=stations(cfg).find(s=>Court.length(s,p)<.16);
            Object.assign(pose,{x:snap?.x??p.x,y:snap?.y??p.y});
            $("pitch").setPointerCapture(e.pointerId);
        }
        draw();
    };
    $("pitch").onpointermove=e=>{
        if(tab!=="shoot"||!$("pitch").hasPointerCapture(e.pointerId))return;
        Object.assign(pose,locate(e));draw();
    };
    reset();
    return {open:setTab, reset, get model(){return cfg;}};
})();
