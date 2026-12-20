// Check the file:// entry point without a browser or a dependency install.
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");

class Element {
  children = [];
  classList = {toggle() {}, add() {}};
  setAttribute(key, value) { this[key] = value; }
  append(...children) { this.children.push(...children); }
  prepend(child) { this.children.unshift(child); }
  replaceChildren() { this.children = []; }
  getBoundingClientRect() { return {top: 0}; }
}
const read = name => fs.readFileSync("monitor/" + name, "utf8");
const nodes = {};
for (const [, id] of read("index.html").matchAll(/ id="([^"]+)"/g)) nodes[id] = new Element();
let tick;
const scope = vm.createContext({
  document: {getElementById: id => nodes[id], createElement: () => new Element()},
  location: {protocol: "file:"},
  window: {},
  setInterval(callback) { tick = callback; return 1; },
  clearInterval() { tick = null; },
});
vm.runInContext(read("traces.js"), scope);
vm.runInContext(read("monitor.js"), scope);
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
scope.live({mode: "navigation", topic: "/cmd_vel", sample: [0, "NO_SIGNAL", null, null, null, null]});
assert.equal(nodes.linear.textContent, "—");
scope.live({mode: "navigation", topic: "/cmd_vel", sample: [150, "CRUISE", 0.9, -0.05, 550, 0.295]});
assert.equal(nodes.linear.textContent, "+0.90");
assert.equal(nodes.value4.textContent, "29.5%");
assert.ok(!nodes.turn.d.includes("NaN"));
console.log("Monitor replay and live display checks passed");
