"use strict";

(() => {
    const $ = id => document.getElementById(id);
    const links = [...$("workspaceNav").querySelectorAll("a")];
    const source = document.body.dataset.source;
    const live = source === "monitor" || source === "ros";
    const first = live ? "#monitor" : "#shoot";
    $("runtime").textContent = ({
        offline: "离线工作台", replay: "本机回放", monitor: "只读监视", ros: "ROS 2 · 网页只读"
    })[source];

    function navigate() {
        const current = links.find(link => link.hash === location.hash)
                     ?? links.find(link => link.hash === first);
        const key = current.hash.slice(1);
        const telemetry = key === "replay" || key === "monitor";
        const scene = key === "scene";
        Scene.close();
        TelemetryView.close();
        $("courtView").hidden = telemetry || scene;
        $("sceneView").hidden = !scene;
        $("telemetryView").hidden = !telemetry;
        $("modelBar").hidden = telemetry;
        $("modelNotice").hidden = true;
        for (const link of links) {
            if (link === current) link.setAttribute("aria-current", "page");
            else link.removeAttribute("aria-current");
        }
        document.title = current.textContent + " · R3 篮球车工作台";
        if (scene) Scene.open(CourtView.model);
        else if (telemetry) TelemetryView.open(key);
        else CourtView.open(key);
        window.scrollTo(0, 0);
    }

    $("helpBtn").onclick = () => $("helpDialog").showModal();
    $("settings").onclick = () => {
        // 两个视图直接复用同一组输入，避免把不同版本的尺寸写回模型。
        $("settingsContent").append($("settingsPanel"));
        $("settingsDialog").showModal();
    };
    $("settingsDialog").onclose = () => $("settingsHome").append($("settingsPanel"));
    $("reset").onclick = () => {
        CourtView.reset();
        $("modelNotice").hidden = true;
    };

    function notice(message, failed = false) {
        const node = $("modelNotice");
        node.textContent = message;
        node.classList.toggle("bad", failed);
        node.hidden = false;
    }

    $("readModel").onclick = () => $("modelFile").click();
    $("modelFile").onchange = async e => {
        const file = e.target.files[0];
        e.target.value = "";
        if (!file) return;
        try {
            if (file.size > 100000) throw Error();
            const cfg = JSON.parse(await file.text());
            if (!Court.validModel(cfg, CourtView.model.field)) throw Error();
            CourtView.reset(cfg);
            notice("已导入 " + file.name + "。仅更新工作台模型，实测投篮表请重新选择。");
        } catch {
            notice("模型没有载入。请选择“保存模型”导出的 JSON。若改过场地线宽、篮板等固定尺寸，请用 field.py 重新生成。", true);
        }
    };

    window.addEventListener("hashchange", navigate);
    navigate();
})();
