"use strict";

const $ = selector => document.querySelector(selector);
const $$ = selector => [...document.querySelectorAll(selector)];
const translate = (zh, en) => document.documentElement.lang === "en" ? en : zh;

// The browser only selects local renders. It never talks to a ROS graph.
function setupTurntable() {
  const stage = $("#turntable");
  const arm = $("#arm");
  const frames = 36;
  const loaded = new Map([[0, arm.src]]);
  let index = 0;
  let drag = null;

  function frame(n) {
    if (loaded.has(n)) return loaded.get(n);
    const img = new Image();
    img.src = "./assets/arm/" + String(n).padStart(2, "0") + ".webp";
    // Leave the last complete frame on screen while a requested image loads.
    const ready = img.decode().then(() => img.src).catch(() => {
      loaded.delete(n);
      return null;
    });
    loaded.set(n, ready);
    return ready;
  }

  async function rotate(requested) {
    const n = (requested % frames + frames) % frames;
    index = n;
    const url = await frame(n);
    if (!url || index !== n) return;
    arm.src = url;
    stage.setAttribute("aria-valuenow", n * 10);
    stage.setAttribute("aria-valuetext", n * 10 + "°");
    frame((n + 1) % frames);
    frame((n + frames - 1) % frames);
  }

  stage.addEventListener("pointerdown", event => {
    if (!event.isPrimary || event.button !== 0) return;
    stage.setPointerCapture(event.pointerId);
    drag = { start: event.clientX, from: index };
    rotate(index);
  });
  stage.addEventListener("pointermove", event => {
    if (!drag || !event.isPrimary) return;
    const delta = (event.clientX - drag.start) / stage.clientWidth;
    const requested = drag.from + Math.round(delta * frames);
    if ((requested % frames + frames) % frames !== index) rotate(requested);
  });
  stage.addEventListener("lostpointercapture", () => { drag = null; });
  stage.addEventListener("keydown", event => {
    const keys = { ArrowRight: index + 1, ArrowLeft: index - 1, Home: 0, End: frames - 1 };
    if (!Object.hasOwn(keys, event.key)) return;
    event.preventDefault();
    rotate(keys[event.key]);
  });
  $("#previous").onclick = () => rotate(index - 1);
  $("#next").onclick = () => rotate(index + 1);
  $("#reset").onclick = () => rotate(0);
}

const scenePicker = $("#scene-picker");
const itemPicker = $("#item-picker");
const items = {
  s0: ["red_cube", "blue_block", "yellow_cylinder"],
  g: ["red_cube"],
  t1: ["egg", "cup"],
  t2: ["cup"]
};
let step = 0;
let copyTimeout;

function setScene(name, item) {
  scenePicker.value = name;
  itemPicker.replaceChildren(...items[name].map(value => new Option(value, value)));
  if (item && items[name].includes(item)) itemPicker.value = item;
  itemPicker.disabled = items[name].length === 1;
  updateCommand();
}

function updateCommand() {
  const scene = scenePicker.value;
  const config = [
    "scene:=" + scene, "item:=" + itemPicker.value,
    "open_viewer:=" + !$("#headless").checked, "use_rviz:=false",
    "use_joint_gui:=false", "use_camera:=" + $("#camera").checked
  ];
  const env = [
    "cd reBotArm_ros2_DM",
    "source scripts/source_rebotarm_env.sh",
    "export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=73"
  ];
  const commands = [
    [
      "git clone -b develop " + "\\",
      "  https://github.com/guilinmini/ReBot_Arm_DigitalTwin_DM.git",
      "cd ReBot_Arm_DigitalTwin_DM",
      "./setup.sh"
    ],
    [
      ...env, "ros2 launch rebotarm_mujoco simulation.launch.py " + "\\",
      "  " + config.slice(0, 2).join(" ") + " " + "\\",
      "  " + config.slice(2).join(" ")
    ],
    [
      ...env,
      "ros2 topic pub --once /rebotarm/mujoco/joint_targets " + "\\",
      '  sensor_msgs/msg/JointState "{name: [joint1, finger_left], position: [0.15, 0.03]}"',
      "ros2 topic echo --once --qos-reliability best_effort " + "\\",
      "  /rebotarm/mujoco/physics_joint_states sensor_msgs/msg/JointState"
    ]
  ];
  const notes = [
    translate("首次安装适用 Ubuntu 22.04 或 24.04。脚本会安装依赖并构建工作空间，可能请求 sudo 权限。",
              "For Ubuntu 22.04 or 24.04. The setup script installs dependencies and builds the workspace. It may prompt for sudo."),
    translate("从仓库根目录运行。选用独立的空闲 ROS 域，示例为 73。启动后机械臂会等待指令，监测对象只用于评估。用 Ctrl+C 退出。",
              "Run from the repository root in an unused ROS domain (73 here). The arm waits for commands. The monitored object is for evaluation. Stop with Ctrl+C."),
    translate("在另一个终端从仓库根目录运行，使用相同的仿真域。预期底座转动 0.15 rad，单指行程达到 30 mm。",
              "Use a second terminal at the repository root in the same simulation domain. Expect 0.15 rad at the base and 30 mm of travel per finger.")
  ];
  $("#command").textContent = commands[step].join("\n");
  $("#note").textContent = notes[step];
  $("#term-name").textContent = step === 0 ? "Bash" : step === 1 ? "ROS 2 · " + scene.toUpperCase() : "ROS 2 · JointState";
  $$(".steps-nav button").forEach((button, i) => button.setAttribute("aria-pressed", i === step));
  clearTimeout(copyTimeout);
  $("#copy span").textContent = translate("复制", "Copy");
}

function launchScene() {
  step = 1;
  updateCommand();
}

function setupCommands() {
  $$(".scene").forEach(card => {
    card.addEventListener("click", () => {
      step = 1;
      setScene(card.dataset.scene);
      if (location.hash === "#start") $("#start").scrollIntoView();
    });
  });
  scenePicker.onchange = () => {
    step = 1;
    setScene(scenePicker.value);
  };
  for (const field of [itemPicker, $("#camera"), $("#headless")]) field.onchange = launchScene;
  $$(".steps-nav button").forEach(button => {
    button.onclick = () => {
      step = Number(button.dataset.step);
      updateCommand();
    };
  });
  $("#copy").onclick = async () => {
    const label = $("#copy span");
    clearTimeout(copyTimeout);
    try {
      await navigator.clipboard.writeText($("#command").textContent);
      label.textContent = translate("已复制", "Copied");
    } catch {
      const selection = window.getSelection();
      selection.selectAllChildren($("#command"));
      label.textContent = translate("已选中，请手动复制", "Selected, copy manually");
    }
    copyTimeout = setTimeout(() => { label.textContent = translate("复制", "Copy"); }, 2200);
  };
}

function setupLanguage() {
  const button = $("#language");
  const title = document.title;
  const labels = $$("[data-en]").map(node => [node, node.textContent]);
  const accessible = $$("[data-label]").map(node => [node, node.getAttribute("aria-label")]);

  function change(lang) {
    document.documentElement.lang = lang;
    document.title = translate(title, "ReBot Arm · B601-DM Digital Twin");
    button.querySelector("span").textContent = translate("EN", "中文");
    button.setAttribute("aria-label", translate("Switch to English", "切换为中文"));
    for (const [node, original] of labels) node.textContent = translate(original, node.dataset.en);
    for (const [node, original] of accessible) node.setAttribute("aria-label", translate(original, node.dataset.label));
    $("#manual").href = "https://github.com/guilinmini/ReBot_Arm_DigitalTwin_DM/blob/develop/" + translate("README_zh.md", "README.md");
    const current = scenePicker.value || "g";
    const options = $$(".scene").map(card => {
      const id = card.dataset.scene;
      return new Option(id.toUpperCase() + " · " + card.querySelector("h3").textContent, id);
    });
    scenePicker.replaceChildren(...options);
    setScene(current, itemPicker.value);
  }
  const url = new URL(location.href);
  change(url.searchParams.get("lang") === "en" ? "en" : "zh-CN");
  button.onclick = () => {
    change(translate("en", "zh-CN"));
    const current = new URL(location.href);
    if (document.documentElement.lang === "en") current.searchParams.set("lang", "en");
    else current.searchParams.delete("lang");
    history.replaceState(null, "", current);
  };
}

function setupNav() {
  const menu = $("#menu-button");
  const nav = $("#nav");
  const links = $$("#nav a");
  function toggle(open) {
    nav.classList.toggle("open", open);
    menu.setAttribute("aria-expanded", open);
  }
  menu.onclick = () => toggle(!nav.classList.contains("open"));
  document.addEventListener("click", e => { if (!menu.contains(e.target)) toggle(false); });
  document.addEventListener("keydown", e => {
    if (e.key === "Escape" && nav.classList.contains("open")) {
      toggle(false);
      menu.focus();
    }
  });
  function track() {
    const last = window.innerHeight + scrollY >= document.documentElement.scrollHeight - 2;
    let active = links[0];
    for (const link of links) {
      if ($(link.hash).getBoundingClientRect().top <= 105) active = link;
    }
    if (last) {
      const showStart = location.hash === "#start" && $("#start").getBoundingClientRect().top >= 0;
      active = showStart ? links[2] : links[3];
    }
    for (const link of links) {
      if (link === active) link.setAttribute("aria-current", "location");
      else link.removeAttribute("aria-current");
    }
  }
  window.addEventListener("scroll", track, { passive: true });
  window.addEventListener("resize", track);
  window.addEventListener("hashchange", track);
  track();
}

setupLanguage();
setupNav();
setupTurntable();
setupCommands();
