"use strict";
const Scene = (() => {
    const {sin, cos} = Math;
    const dot = (a,b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
    const wheelNames = ["R3_Wheel_Front", "R3_Wheel_Left", "R3_Wheel_Right"];

    function unpack(data) {
        const bytes = value => Uint8Array.from(atob(value), c => c.charCodeAt(0)).buffer;
        const groups = Object.entries(data.groups).map(([name,[points,faces]]) => ({
            name, points: new Float32Array(bytes(points)), faces: new Uint16Array(bytes(faces))
        }));
        return {...data, groups};
    }

    // OBJ 顶点已转到各自的局部坐标。每次从原模型计算，避免重复缩放导致尺寸漂移。
    function transform(mesh, cfg) {
        const {field:f0, robot:r0} = mesh;
        const {field:f, robot:r, pose:p} = cfg;
        const yaw = Court.rad(p.yaw_deg), c = cos(yaw), s = sin(yaw);
        const mount = Court.rad(r.mount_deg), pitch = Court.rad(r.pitch_deg);
        const guard = r.guard / r0.guard, wheel = r.wheel_radius / r0.wheel_radius;
        const ball = f.ball_diameter / f0.ball_diameter;
        const deck = 2*r.wheel_radius + .045, deck0 = 2*r0.wheel_radius + .045;
        const wheels = wheelNames.map((_, i) => {
            const t = i*2*Math.PI/3, delta = r.wheel_arm - wheel*r0.wheel_arm;
            return [delta*cos(t), delta*sin(t)];
        });

        function court(group, x, y, z) {
            const side = group.endsWith("_West") ? 1 : -1;
            const u = side === 1 ? x : f.length-x;
            if (group.startsWith("Rim_")) {
                const scale = (f.rim_diameter+.02) / (f0.rim_diameter+.02);
                const center = f.rim_offset + (u-f0.rim_offset)*scale;
                // 与篮板固定的连接片端点不随圈心平移。
                const fixed = Math.abs(u-f.board_offset)<1e-5 && Math.abs(y-f.width/2)<.04;
                return [fixed ? x : x+side*(center-u), f.width/2+(y-f.width/2)*scale,
                        z+f.rim_height-f0.rim_height];
            }
            if (group.startsWith("Support_")) {
                return [x, y, z > 0 ? z+f.board_bottom-f0.board_bottom : 0];
            }
            if (group.startsWith("Lines_")) {
                const dx = u-f0.rim_offset, dy = y-f.width/2;
                const radius = Math.hypot(dx,dy), delta = f.arc-f0.arc;
                if (u < 1e-5 && Math.abs(Math.abs(dy)-f0.arc) <= f0.line/2+1e-5)
                    return [x, y+Math.sign(dy)*delta, z];
                if (Math.abs(radius-f0.arc) <= f0.line/2+1e-5)
                    return [x+side*(f.rim_offset-f0.rim_offset+dx*delta/radius), y+dy*delta/radius, z];
            }
            return [x,y,z];
        }

        return (group,x,y,z) => {
            if (!group.startsWith("R3_")) return court(group,x,y,z);
            const i = wheelNames.indexOf(group);
            if (i >= 0) {
                x = x*wheel + wheels[i][0];
                y = y*wheel + wheels[i][1];
                z = z > 2*r0.wheel_radius+1e-5 ? z+deck-deck0 : z*wheel;
            } else if (group === "R3_Ball") {
                x = r.release_forward + (x-r0.release_forward)*ball;
                y = r.release_left + (y-r0.release_left)*ball;
                z = r.release_height + (z-r0.release_height)*ball;
            } else if (group === "R3_Launcher") {
                const along = x*guard*cos(pitch) - z*sin(pitch);
                z = r.release_height + x*guard*sin(pitch) + z*cos(pitch);
                x = r.release_forward + along*cos(mount) - y*ball*sin(mount);
                y = r.release_left + along*sin(mount) + y*ball*cos(mount);
            } else if (group === "R3_Pickup") {
                if (x > .025) x += r.envelope-r0.envelope;
                z += r.height-r0.height;
            } else {
                x *= guard;
                y *= guard;
                if (group === "R3_Chassis") z += deck-deck0;
                if (group === "R3_Frame") z = deck + (z-deck0)*(r.height-deck)/(r0.height-deck0);
            }
            return [p.x + x*c - y*s, p.y + x*s + y*c, z];
        };
    }

    // 用穿过筐心的理想抛物线绘制一条细管，与车架、篮球和篮板共用深度缓冲。
    function trajectory(m, goal, flight, triangle) {
        const dx = (goal.x-m.release.x)/m.d, dy = (goal.y-m.release.y)/m.d;
        const ink = [15,104,101,0];
        let prev;
        for (let i=0; i<=64; i++) {
            const d = m.d*i/64, z = flight.z(d);
            const slope = (flight.z(d+.001)-flight.z(d-.001))/.002;
            const ring = [];
            for (let j=0; j<8; j++) {
                const a = j*Math.PI/4;
                const h = .018*cos(a)/Math.hypot(1,slope), side = .018*sin(a);
                ring.push([m.release.x+(d-slope*h)*dx-side*dy,
                           m.release.y+(d-slope*h)*dy+side*dx, z+h]);
            }
            if (prev) {
                for (let j=0; j<8; j++) {
                    const k = (j+1)%8;
                    triangle(prev[j],ring[j],ring[k],ink);
                    triangle(prev[j],ring[k],prev[k],ink);
                }
            }
            prev = ring;
        }
    }

    function bake(mesh, cfg) {
        const convert = transform(mesh,cfg);
        const paint = Object.entries(mesh.colors).map(([name, color]) => [...color, +(name==="Maple")]);
        const guard = [...mesh.colors[cfg.attack==="right" ? "Blue" : "Red"],0];
        const body = [];
        function triangle(a,b,c,color) {
            const u=b[0]-a[0], v=b[1]-a[1], w=b[2]-a[2];
            const x=c[0]-a[0], y=c[1]-a[1], z=c[2]-a[2];
            const normal = [v*z-w*y, w*x-u*z, u*y-v*x];
            for (const p of [a,b,c]) body.push(...p,...normal,...color);
        }
        for (const {name,points,faces} of mesh.groups) {
            const vertices = [];
            for (let i=0; i<points.length; i+=3)
                vertices.push(convert(name,points[i],points[i+1],points[i+2]));
            for (let i=0; i<faces.length; i+=4)
                triangle(vertices[faces[i]],vertices[faces[i+1]],vertices[faces[i+2]],
                         name==="R3_Guard" ? guard : paint[faces[i+3]]);
        }
        const solid = body.length/10;
        const goal = Court.basket(cfg), m = Court.placement(cfg,cfg.pose);
        const flight = Court.flight(cfg,m.d);
        let warning = "";
        if (!flight) warning = "当前仰角和距离无法到达筐心。";
        else if (Math.abs(m.error) > Court.rad(.05)) warning = "车头尚未对筐，请回到二维场地对准发射轴。";
        else if (flight.descent<=0) warning = "到筐心时球还没有开始下落，请调整仰角或距离。";
        else {
            trajectory(m,goal,flight,triangle);
            if (flight.opening<=0) warning = "入射角偏平，篮圈投影小于球径。";
        }
        return {data:new Float32Array(body), solid, goal, m, flight, warning};
    }

    function renderer(canvas) {
        const gl = canvas.getContext("webgl",{antialias:true, alpha:true, depth:true});
        if (!gl) throw Error("WebGL unavailable");
        const program = gl.createProgram();
        function shader(kind,source) {
            const obj = gl.createShader(kind);
            gl.shaderSource(obj,source);
            gl.compileShader(obj);
            if (!gl.getShaderParameter(obj,gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(obj));
            gl.attachShader(program,obj);
        }
        shader(gl.VERTEX_SHADER, `
            attribute vec3 position, normal;
            attribute vec4 paint;
            uniform vec3 center, right, up, eye;
            uniform vec2 scale;
            varying mediump vec3 rgb, world;
            varying mediump float floorTag;
            void main(){
                vec3 q = position-center;
                gl_Position = vec4(dot(q,right)*scale.x, dot(q,up)*scale.y, -dot(q,eye)/32., 1.);
                vec3 n = normalize(normal);
                float diffuse = max(0., dot(n,normalize(vec3(-.5,-.3,1.))));
                float fill = max(0., dot(n,eye));
                rgb = paint.rgb * ((.62 + .39*diffuse + .09*fill)/255.);
                world = position;
                floorTag = paint.a;
            }`);
        shader(gl.FRAGMENT_SHADER, `
            precision mediump float;
            varying mediump vec3 rgb, world;
            varying mediump float floorTag;
            uniform vec2 robot;
            void main(){
                vec3 color = rgb;
                if (floorTag > 0.) {
                    vec2 d = world.xy - robot;
                    color *= 1. - .26*exp(-4.*dot(d,d));
                    color *= .989 + .011*sin(43.*world.y);
                }
                gl_FragColor = vec4(color,1.);
            }`);
        gl.linkProgram(program);
        if (!gl.getProgramParameter(program,gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(program));
        gl.useProgram(program);
        gl.enable(gl.DEPTH_TEST);
        gl.bindBuffer(gl.ARRAY_BUFFER,gl.createBuffer());
        for (const [name,n,offset] of [["position",3,0],["normal",3,12],["paint",4,24]]) {
            const id = gl.getAttribLocation(program,name);
            gl.enableVertexAttribArray(id);
            gl.vertexAttribPointer(id,n,gl.FLOAT,false,40,offset);
        }
        const loc = name => gl.getUniformLocation(program,name);
        const uniforms = ["center","right","up","eye","scale","robot"].map(loc);
        return {
            load(vertices,p) {
                gl.bufferData(gl.ARRAY_BUFFER,vertices,gl.STATIC_DRAW);
                gl.uniform2f(uniforms[5],p.x,p.y);
            },
            draw(count,center,right,up,eye,scale) {
                const w=canvas.clientWidth, h=canvas.clientHeight;
                const dpr = Math.min(devicePixelRatio,2);
                const width = Math.round(w*dpr), height = Math.round(h*dpr);
                if (canvas.width!==width || canvas.height!==height) {
                    canvas.width=width;
                    canvas.height=height;
                }
                gl.viewport(0,0,width,height);
                gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
                [center,right,up,eye].forEach((v,i) => gl.uniform3fv(uniforms[i],v));
                gl.uniform2f(uniforms[4],2*scale/w,2*scale/h);
                gl.drawArrays(gl.TRIANGLES,0,count);
            }
        };
    }

    function cameras({field:f,pose:p,robot:r,attack}, {goal,m,flight}) {
        const dir = Court.deg(Math.atan2(goal.y-m.release.y,goal.x-m.release.x));
        const top = Math.max(f.board_bottom+f.board_height, r.height, flight?.peak ?? 0);
        return [
            [[f.length/2,f.width/2,.66], -110, 37, f.length+4.3, f.width+2.6],
            [[p.x,p.y,r.height/2], p.yaw_deg-53, 19, 2*r.envelope+.8, r.height+.82],
            [[goal.x,goal.y,f.rim_height+.1], attack==="right" ? -145 : -35, 23,
             f.board_width+1.75, f.board_height+1.8],
            [[f.length/2,f.width/2,0], -90, 90, f.length+2, f.width+1.5],
            [[(m.release.x+goal.x)/2,(m.release.y+goal.y)/2,top/2],dir-90,6,m.d+3.4,top+1.25],
        ];
    }

    function setup(root) {
        const find = selector => root.querySelector(selector);
        const canvas = find("canvas"), drawGL = renderer(canvas);
        const mark = find(".scene-marker"), arrow = mark.querySelector("span");
        const toggle = find(".scene-switch input"), note = find("[role=status]");
        const mesh = unpack(JSON.parse(document.getElementById("mesh").textContent));
        const presets = root.querySelectorAll(".scene-views button");
        let cfg, model, views, drag, previous = "";
        let active=false, view=0, yawOffset=0, pitchOffset=0, zoom=1;

        function draw() {
            const w=canvas.clientWidth, h=canvas.clientHeight;
            if (!active || !w || !h) return;
            const [center,yaw,pitch,spanX,spanY] = views[view];
            const s = zoom*Math.min(w/spanX,h/spanY);
            const a = Court.rad(yaw+yawOffset), b = Court.rad(pitch+pitchOffset);
            const right = [-sin(a),cos(a),0];
            const up = [-cos(a)*sin(b),-sin(a)*sin(b),cos(b)];
            const eye = [cos(a)*cos(b),sin(a)*cos(b),sin(b)];
            drawGL.draw(toggle.checked ? model.data.length/10 : model.solid,center,right,up,eye,s);

            // 车头箭头与车体使用同一投影。出手侧视保留完整的抛物线。
            const p=cfg.pose, yawRad=Court.rad(p.yaw_deg);
            const q=[p.x-center[0],p.y-center[1],cfg.robot.height-center[2]];
            const x=w/2+s*dot(q,right), y=h/2-s*dot(q,up)-12;
            const forward=[cos(yawRad),sin(yawRad),0];
            mark.hidden=view===2 || view===4 || x<44 || x>w-44 || y<34 || y>h;
            mark.style.left=x+"px";
            mark.style.top=y+"px";
            arrow.style.transform="rotate("+Math.atan2(-dot(forward,up),dot(forward,right))+"rad)";
        }

        function describe() {
            const {m,flight,warning}=model;
            const {field:f,pose:p,robot:r,attack}=cfg;
            const info=[p.x.toFixed(2)+", "+p.y.toFixed(2), p.yaw_deg.toFixed(1)+"°",
                        r.height.toFixed(2)+" m",r.release_height.toFixed(3)+" m",m.d.toFixed(3)+" m",
                        (attack==="right" ? "右 " : "左 ")+f.rim_height.toFixed(2)+" m"];
            root.querySelectorAll(".scene-stats dd").forEach((el,i)=>el.textContent=info[i]);
            note.classList.toggle("caution",toggle.checked && !!warning);
            if (!toggle.checked) note.textContent="已隐藏理想轨迹。";
            else if (warning) note.textContent=warning;
            else note.textContent=`理想球速 ${flight.speed.toFixed(2)} m/s · 下降角 ${Court.deg(flight.descent).toFixed(1)}° · 不计旋转和风阻`;
        }

        function preset(index) {
            view=index;
            yawOffset=pitchOffset=0;
            zoom=1;
            presets.forEach((btn,i)=>btn.setAttribute("aria-pressed",String(i===index)));
            draw();
        }
        function magnify(ratio) {
            zoom=Math.max(.4,Math.min(8,zoom*ratio));
            draw();
        }
        presets.forEach((btn,i)=>btn.onclick=()=>preset(i));
        const [minus,reset,plus] = root.querySelectorAll(".scene-zoom button");
        minus.onclick=()=>magnify(1/1.25);
        plus.onclick=()=>magnify(1.25);
        reset.onclick=canvas.ondblclick=()=>preset(view);
        toggle.onchange=()=>{describe(); draw();};
        canvas.addEventListener("wheel", e=>{
            e.preventDefault();
            magnify(Math.exp(-Math.sign(e.deltaY)*.13));
        },{passive:false});
        canvas.onpointerdown=e=>{
            if (!e.isPrimary || e.button!==0) return;
            canvas.setPointerCapture(e.pointerId);
            drag={id:e.pointerId,x:e.clientX,y:e.clientY,yawOffset,pitchOffset};
        };
        canvas.onpointermove=e=>{
            if (!drag || drag.id!==e.pointerId) return;
            yawOffset=drag.yawOffset-(e.clientX-drag.x)*.4;
            const base=views[view][2];
            pitchOffset=Math.max(4-base,Math.min(90-base,drag.pitchOffset+(e.clientY-drag.y)*.35));
            draw();
        };
        canvas.onlostpointercapture=()=>{drag=null;};
        new ResizeObserver(draw).observe(canvas);
        preset(0);
        return {
            open(next) {
                const key=JSON.stringify([next.pose,next.robot,next.field,next.attack]);
                if (key!==previous) {
                    cfg=next;
                    model=bake(mesh,cfg);
                    views=cameras(cfg,model);
                    drawGL.load(model.data,cfg.pose);
                    previous=key;
                }
                active=true;
                describe();
                draw();
            },
            close() { active=false; drag=null; }
        };
    }

    if (typeof module!=="undefined") module.exports={unpack,transform,bake};
    let viewer;
    return {
        open(cfg) {
            const root=document.getElementById("sceneView");
            try {
                viewer ??= setup(root);
                viewer.open(cfg);
            } catch (error) {
                root.querySelector(".scene-error").hidden=false;
                root.querySelector(".scene-marker").hidden=true;
                root.querySelectorAll("button,input").forEach(el=>el.disabled=true);
                console.error(error);
            }
        },
        close() { viewer?.close(); }
    };
})();
