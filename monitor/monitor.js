"use strict";

// Shared trace format from tools/replay.cpp and server.py:
// [elapsed ms, controller state, linear, angular, ADC, IR low fraction, event].
const byId = id => document.getElementById(id);
const seconds = ms => (ms / 1000).toFixed(1) + " s";
const signed = value => value === null ? "—" : (value > 0 ? "+" : "") + value.toFixed(2);
const wheel = value => Math.max(-1, Math.min(1, value));
const label = state => state.toLowerCase().split("_").map(word =>
  word === "ir" ? "IR" : word.charAt(0).toUpperCase() + word.slice(1)).join(" ");

function graph(samples, channel, maxGap) {
  const first = samples[0][0];
  const duration = Math.max(1, samples[samples.length - 1][0] - first);
  let path = "", previousTime = null;
  for (const row of samples) {
    const value = row[channel];
    if (value === null) {
      previousTime = null;
      continue;
    }
    const x = ((row[0] - first) * 800 / duration).toFixed(2);
    const y = (100 - 100 * wheel(value)).toFixed(2);
    const connected = previousTime !== null && row[0] - previousTime < maxGap;
    path += connected ? "H" + x + "V" + y : "M" + x + " " + y;
    previousTime = row[0];
  }
  return path;
}

function draw(samples, maxGap = Infinity) {
  byId("cursor").setAttribute("visibility", "visible");
  byId("forward").setAttribute("d", graph(samples, 2, maxGap));
  byId("turn").setAttribute("d", graph(samples, 3, maxGap));
}

function display(mode, row) {
  const [time, state, linear, angular, adc, ir] = row;
  byId("state").textContent = label(state);
  byId("state").classList.toggle("warn", /FAULT|TIMEOUT|HELD|NO_SIGNAL/.test(state));
  byId("linear").textContent = signed(linear);
  byId("angular").textContent = signed(angular);
  if (mode === "photo") {
    const valid = linear !== null && angular !== null;
    byId("third").textContent = "Left target";
    byId("fourth").textContent = "Right target";
    byId("value3").textContent = valid ? signed(wheel(linear - angular)) : "—";
    byId("value4").textContent = valid ? signed(wheel(linear + angular)) : "—";
  } else {
    byId("third").textContent = "Light · ADC";
    byId("fourth").textContent = "IR · low time";
    byId("value3").textContent = adc ?? "—";
    byId("value4").textContent = ir === null ? "—" : (ir * 100).toFixed(1) + "%";
  }
  byId("time").textContent = seconds(time);
}

function logEntry(time, text, jump) {
  const item = document.createElement("li");
  const content = document.createElement(jump ? "button" : "div");
  const stamp = document.createElement("span");
  stamp.textContent = seconds(time);
  content.append(stamp, text);
  if (jump) content.onclick = jump;
  item.append(content);
  return item;
}

function replay() {
  const play = byId("play"), seek = byId("seek"), log = byId("log");
  byId("modes").hidden = seek.hidden = play.hidden = false;
  byId("source").textContent = "Simulated replay";
  byId("source").classList.toggle("warn", false);
  byId("topic").textContent = "Synthetic inputs · C++ controller output";
  byId("logTitle").textContent = "Jump to event";
  let timer, mode, rows, events, current;

  function stop() {
    clearInterval(timer);
    timer = undefined;
    play.textContent = "Play";
  }

  function show(i) {
    seek.value = i;
    display(mode, rows[i]);
    byId("time").textContent += " / " + seconds(rows[rows.length - 1][0]);
    byId("cursor").setAttribute("transform", "translate(" + (800 * i / (rows.length - 1)) + ")");
    const active = events.filter(event => event.i <= i).pop();
    if (active !== current) {
      current = active;
      for (const event of events) {
        event.item.className = event === active ? "current" : event.i > i ? "future" : "";
      }
      if (active) {
        const offset = active.item.getBoundingClientRect().top - log.getBoundingClientRect().top;
        if (offset < 0 || offset + active.item.offsetHeight > log.clientHeight) log.scrollTop += offset;
      }
    }
    if (i === rows.length - 1) {
      stop();
      play.textContent = "Restart";
    }
  }

  function select(next) {
    stop();
    mode = next;
    rows = window.roverTraces[mode];
    seek.max = rows.length - 1;
    for (const key of ["navigation", "photo"]) {
      byId(key).setAttribute("aria-pressed", String(mode === key));
    }
    events = [];
    log.replaceChildren();
    rows.forEach(([ms, , , , , , text], i) => {
      if (!text) return;
      const item = logEntry(ms, text, () => { stop(); show(i); });
      events.push({item, i});
      log.append(item);
    });
    draw(rows);
    show(0);
  }

  play.onclick = () => {
    if (timer) return stop();
    if (+seek.value === rows.length - 1) show(0);
    play.textContent = "Pause";
    timer = setInterval(() => show(+seek.value + 1), 100);
  };
  seek.oninput = () => { stop(); show(+seek.value); };
  byId("navigation").onclick = () => select("navigation");
  byId("photo").onclick = () => select("photo");
  select("navigation");
}

let historyRows = [], previous;
function resetHistory() {
  previous = undefined;
  historyRows = [];
  byId("log").replaceChildren();
}

function live(snapshot) {
  const {mode, topic, sample, session, command_ttl_ms: maxGap = 500} = snapshot;
  const log = byId("log");
  // Elapsed time can still increase across a bridge restart while a tab sleeps.
  if (previous && (session !== previous.session || mode !== previous.mode ||
      topic !== previous.topic || sample[0] < previous.sample[0])) {
    resetHistory();
  }
  if (!previous || sample[1] !== previous.sample[1]) {
    log.prepend(logEntry(sample[0], label(sample[1])));
    if (log.children.length > 50) log.lastChild.remove();
  }
  // An expired or invalid command may already have been replaced at this poll.
  // Break both traces without resetting the controller's event history.
  if (previous && previous.command_segment !== snapshot.command_segment) {
    historyRows.push([sample[0], null, null, null]);
  }
  previous = snapshot;
  historyRows.push(sample);
  historyRows = historyRows.filter(row => row[0] >= sample[0] - 20000);
  byId("cursor").setAttribute("transform", "translate(800)");
  byId("source").textContent = sample[1] === "NO_SIGNAL" ? "No state signal" : "ROS · " + label(mode);
  byId("source").classList.toggle("warn", sample[1] === "NO_SIGNAL");
  byId("topic").textContent = topic + " · Last 20 s";
  draw(historyRows, maxGap);
  display(mode, sample);
}

async function poll() {
  const abort = new AbortController();
  const deadline = setTimeout(() => abort.abort(), 1500);
  try {
    const response = await fetch("/api/snapshot", {signal: abort.signal});
    if (!response.ok) throw Error("Snapshot unavailable");
    const snapshot = await response.json();
    if (snapshot.mode === "replay") return replay();
    live(snapshot);
  } catch {
    byId("source").textContent = "Disconnected";
    byId("source").classList.add("warn");
    for (const key of ["state", "linear", "angular", "value3", "value4", "time"]) {
      byId(key).textContent = "—";
    }
    resetHistory();
    byId("topic").textContent = "";
    byId("cursor").setAttribute("visibility", "hidden");
    for (const key of ["forward", "turn"]) byId(key).setAttribute("d", "");
  } finally {
    clearTimeout(deadline);
  }
  setTimeout(poll, 150);
}

if (location.protocol === "file:") replay();
else poll();
