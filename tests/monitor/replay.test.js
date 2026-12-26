// Exercise file and HTTP entry points without a browser or ROS.
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");

class Element {
  children = [];
  classes = new Set();
  classList = {
    toggle: (value, enabled) => enabled ? this.classes.add(value) : this.classes.delete(value),
    add: value => this.classes.add(value),
  };
  setAttribute(key, value) { this[key] = value; }
  append(...children) { this.children.push(...children); }
  prepend(child) { this.children.unshift(child); }
  replaceChildren() { this.children = []; }
  getBoundingClientRect() { return {top: 0}; }
}
const read = name => fs.readFileSync("monitor/" + name, "utf8");
function load(protocol, globals) {
  const nodes = {};
  for (const [, id] of read("index.html").matchAll(/ id="([^"]+)"/g)) nodes[id] = new Element();
  const scope = vm.createContext({
    document: {getElementById: id => nodes[id], createElement: () => new Element()},
    location: {protocol},
    window: {},
    ...globals,
  });
  vm.runInContext(read("traces.js"), scope);
  return {nodes, initial: vm.runInContext(read("monitor.js"), scope)};
}

let tick;
const {nodes} = load("file:", {
  setInterval(callback) { tick = callback; return 1; },
  clearInterval() { tick = null; },
});
assert.equal(nodes.state.textContent, "Wait Start");
assert.match(nodes.forward.d, /^M/);
assert.ok(!nodes.forward.d.includes("NaN"));
nodes.play.onclick();
for (let i = 0; i < 205; ++i) tick();
assert.equal(nodes.state.textContent, "Sensor Fault");
assert.equal(nodes.linear.textContent, "0.00");
assert.equal(nodes.value3.textContent, "—");
assert.equal(tick, null);
nodes.play.onclick();
assert.equal(nodes.state.textContent, "Wait Start");
nodes.photo.onclick();
assert.equal(tick, null);
nodes.seek.value = 62;
nodes.seek.oninput();
assert.equal(nodes.state.textContent, "Cooldown");
assert.equal(nodes.third.textContent, "Left target");
nodes.log.children[0].children[0].onclick();
assert.equal(nodes.state.textContent, "Wait Hand");

async function checkLive() {
  const feed = {mode: "navigation", topic: "/cmd_vel", session: "A", command_ttl_ms: 500, command_segment: 7};
  let retry, snapshot = {...feed, sample: [0, "NO_SIGNAL", null, null, null, null]};
  const {nodes, initial} = load("http:", {
    AbortController,
    fetch: async () => ({ok: Boolean(snapshot), json: async () => snapshot}),
    setTimeout(fn) { retry = fn; },
    clearTimeout() { retry = undefined; },
  });
  function send(ms, linear = 0.9, angular = -0.05) {
    snapshot = {...feed, sample: [ms, "CRUISE", linear, angular, 550, 0.295]};
    return retry();
  }
  const segments = field => (nodes[field].d.match(/M/g) || []).length;
  await initial;
  assert.equal(nodes.linear.textContent, "—");
  await send(150);
  assert.equal(nodes.linear.textContent, "+0.90");
  assert.equal(nodes.value4.textContent, "29.5%");
  assert.ok(!nodes.turn.d.includes("NaN"));

  // The trace must not imply a continuous command during a pause in polling.
  await send(649);
  assert.equal(segments("forward"), 1);
  await send(1149);
  await send(1299);
  assert.equal(segments("forward"), 2);
  assert.equal(segments("turn"), 2);
  assert.equal(nodes.log.children.length, 2);
  await send(1400, null, null);
  await send(1500);
  assert.equal(segments("forward"), 3);
  // A stop and recovery may happen between snapshots while polling is healthy.
  await send(1650);
  await send(1800);
  feed.command_segment = 8;
  await send(1950);
  assert.equal(segments("forward"), 4);
  assert.equal(segments("turn"), 4);
  assert.equal(nodes.log.children.length, 2);
  assert.equal(nodes.linear.textContent, "+0.90");
  await send(22000);
  assert.equal(segments("forward"), 1);
  feed.command_ttl_ms = 75;
  await send(22075, 0, 0);
  assert.equal(segments("forward"), 2);
  assert.equal(nodes.linear.textContent, "0.00");

  // A restarted bridge can have a larger elapsed time when the tab wakes up.
  for (const [ms, change] of [[22100, {session: "B"}], [22200, {mode: "photo"}],
      [22300, {topic: "/smile_photo_node/cmd_vel_preview"}], [5, {}]]) {
    Object.assign(feed, change);
    await send(ms);
    assert.equal(nodes.log.children.length, 1);
    const [timestamp] = nodes.log.children[0].children[0].children;
    assert.equal(timestamp.textContent, (ms / 1000).toFixed(1) + " s");
    assert.doesNotMatch(nodes.forward.d, /H/);
  }

  snapshot = null;
  await retry();
  assert.equal(nodes.source.textContent, "Disconnected");
  assert.equal(nodes.log.children.length, 0);
  assert.equal(nodes.topic.textContent, "");
  assert.equal(nodes.cursor.visibility, "hidden");
  assert.equal(nodes.forward.d, "");
  assert.equal(nodes.linear.textContent, "—");
  await send(155);
  assert.equal(nodes.cursor.visibility, "visible");
  assert.equal(nodes.source.textContent, "ROS · Photo");
  assert.equal(nodes.source.classes.has("warn"), false);
  assert.equal(nodes.log.children.length, 1);
  assert.equal(nodes.linear.textContent, "+0.90");
}

checkLive().then(() => console.log("Monitor replay, continuity and reconnect checks passed")).catch(error => {
  console.error(error);
  process.exitCode = 1;
});
